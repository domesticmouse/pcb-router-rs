//! Native platform layer for `pcb-ui-egui`: fixture loading and persistent background routing
//! worker (`std` + workspace crates only; zero `egui` deps).
//!
//! Isolating filesystem I/O and background thread execution here keeps `state.rs`, `scene.rs`,
//! `canvas.rs`, and `pcb-trace` free of OS-specific calls.

use std::ffi::OsStr;
use std::ops::ControlFlow;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, RwLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use pcb_core::{
    Board, FilledZone, RouteError, RouteEvent, RouteObserver, RoutePhase, RoutingSolution,
};
use pcb_harness::{
    FixtureSummary, default_fixtures_dir, list_manifest_fixtures, load_fixture_board,
};
use pcb_pour::PourPipeline;
use pcb_router_grid::GridRouter;
use pcb_router_shape::ShapeRouter;
use pcb_trace::TimelineStore;

use crate::state::{EngineMode, RunStatus};

/// Default bounded wait duration when shutting down the background worker on app exit.
pub const SHUTDOWN_WAIT_LIMIT: Duration = Duration::from_millis(200);

/// Resolve the KiCad fixtures directory, honoring an explicit `PCB_FIXTURES_DIR` override
/// or falling back to `pcb_harness::default_fixtures_dir()`.
pub fn resolve_fixtures_dir(env_override: Option<&OsStr>) -> PathBuf {
    if let Some(dir) = env_override
        && !dir.is_empty()
    {
        return PathBuf::from(dir);
    }
    default_fixtures_dir()
}

/// Return the effective fixtures directory for this process (respects `PCB_FIXTURES_DIR`).
pub fn fixtures_dir() -> PathBuf {
    resolve_fixtures_dir(std::env::var_os("PCB_FIXTURES_DIR").as_deref())
}

/// List all KiCad fixtures declared in `<dir>/manifest.json`, sorted alphabetically by `id`.
pub fn list_fixtures_in(dir: &Path) -> Result<Vec<FixtureSummary>, String> {
    list_manifest_fixtures(dir).map_err(|err| {
        format!("{err} (set PCB_FIXTURES_DIR to a directory containing manifest.json)")
    })
}

/// List all KiCad fixtures from the configured fixtures directory.
pub fn list_fixtures() -> Result<Vec<FixtureSummary>, String> {
    list_fixtures_in(&fixtures_dir())
}

/// Load a KiCad fixture board and its reference routing solution from `dir` without running DRC.
pub fn load_fixture_in(dir: &Path, id: &str) -> Result<(Board, RoutingSolution), String> {
    load_fixture_board(dir, id)
}

/// Load a KiCad fixture board and its reference routing solution from the configured fixtures dir.
pub fn load_fixture(id: &str) -> Result<(Board, RoutingSolution), String> {
    load_fixture_in(&fixtures_dir(), id)
}

/// Shared handle returned to the UI thread for observing an active or completed background run.
#[derive(Clone)]
pub struct RunHandle {
    /// Monotonically increasing run identifier.
    pub run_id: u64,
    /// Shared indexed timeline populated by the worker thread.
    pub store: Arc<RwLock<TimelineStore>>,
    /// Lock-free event-count watermark bumped after each `TimelineStore` write.
    pub event_count: Arc<AtomicUsize>,
    /// Current lifecycle status of this run.
    pub status: Arc<Mutex<RunStatus>>,
    /// Most recent active [`RoutePhase`] emitted by this run.
    pub current_phase: Arc<Mutex<Option<RoutePhase>>>,
    /// Wall-clock start instant of this run.
    pub started_at: Instant,
    /// Final elapsed duration once the run reaches a terminal status.
    pub finished_elapsed: Arc<Mutex<Option<Duration>>>,
    /// Cooperative cancellation flag polled by the worker's [`RouteObserver`].
    cancel_flag: Arc<AtomicBool>,
}

impl RunHandle {
    /// Read the current event count without locking [`TimelineStore`].
    pub fn event_count(&self) -> usize {
        self.event_count.load(Ordering::Acquire)
    }

    /// Read a snapshot of the current [`RunStatus`].
    pub fn status(&self) -> RunStatus {
        self.status
            .lock()
            .map(|g| g.clone())
            .unwrap_or_else(|e| e.into_inner().clone())
    }

    /// Read the latest [`RoutePhase`], if any has been emitted.
    pub fn current_phase(&self) -> Option<RoutePhase> {
        self.current_phase
            .lock()
            .map(|g| *g)
            .unwrap_or_else(|e| *e.into_inner())
    }

    /// Elapsed wall-clock duration (frozen once the run reaches a terminal state).
    pub fn elapsed(&self) -> Duration {
        if let Some(done) = self
            .finished_elapsed
            .lock()
            .map(|g| *g)
            .unwrap_or_else(|e| *e.into_inner())
        {
            done
        } else {
            self.started_at.elapsed()
        }
    }

    /// Request cooperative cancellation of this run.
    pub fn cancel(&self) {
        self.cancel_flag.store(true, Ordering::Release);
    }
}

struct RunRequest {
    board: Arc<Board>,
    mode: EngineMode,
    store: Arc<RwLock<TimelineStore>>,
    event_count: Arc<AtomicUsize>,
    status: Arc<Mutex<RunStatus>>,
    current_phase: Arc<Mutex<Option<RoutePhase>>>,
    started_at: Instant,
    finished_elapsed: Arc<Mutex<Option<Duration>>>,
    cancel_flag: Arc<AtomicBool>,
}

struct MailboxState {
    pending: Option<RunRequest>,
    shutdown: bool,
    worker_exited: bool,
    worker_busy: bool,
}

/// Controller owning a single persistent background worker thread backed by a 1-slot mailbox.
///
/// Submitting a new run cancels any active run and overwrites any unstarted queued run so only
/// one routing heap exists in memory at a time.
pub struct RunController {
    next_run_id: AtomicU64,
    mailbox: Arc<(Mutex<MailboxState>, Condvar)>,
    shutdown_flag: Arc<AtomicBool>,
    shutdown_attempted: AtomicBool,
    active_cancel: Mutex<Option<Arc<AtomicBool>>>,
    worker: Mutex<Option<JoinHandle<()>>>,
    on_update: Option<Arc<dyn Fn() + Send + Sync>>,
}

impl Default for RunController {
    fn default() -> Self {
        Self::new()
    }
}

impl RunController {
    /// Spawn the persistent background routing worker thread with no update callback.
    pub fn new() -> Self {
        Self::spawn(None)
    }

    /// Spawn the persistent background routing worker thread with an `on_update` push callback.
    ///
    /// `on_update` is invoked after each recorded [`RouteEvent`] and on every terminal
    /// [`RunStatus`] transition (`Finished`, `Cancelled`, `Error`).
    pub fn with_on_update(on_update: Arc<dyn Fn() + Send + Sync>) -> Self {
        Self::spawn(Some(on_update))
    }

    fn spawn(on_update: Option<Arc<dyn Fn() + Send + Sync>>) -> Self {
        let mailbox = Arc::new((
            Mutex::new(MailboxState {
                pending: None,
                shutdown: false,
                worker_exited: false,
                worker_busy: false,
            }),
            Condvar::new(),
        ));
        let shutdown_flag = Arc::new(AtomicBool::new(false));

        let worker_mailbox = Arc::clone(&mailbox);
        let worker_shutdown = Arc::clone(&shutdown_flag);
        let worker_on_update = on_update.as_ref().map(Arc::clone);

        let handle = thread::Builder::new()
            .name("pcb-ui-egui-worker".into())
            .spawn(move || worker_loop(worker_mailbox, worker_shutdown, worker_on_update))
            .expect("failed to spawn pcb-ui-egui routing worker thread");

        Self {
            next_run_id: AtomicU64::new(1),
            mailbox,
            shutdown_flag,
            shutdown_attempted: AtomicBool::new(false),
            active_cancel: Mutex::new(None),
            worker: Mutex::new(Some(handle)),
            on_update,
        }
    }

    /// Allocate the next monotonic run ID (also used for static `KiCadReference` loads so
    /// canvas caches invalidate cleanly on every mode or fixture switch).
    pub fn next_run_id(&self) -> u64 {
        self.next_run_id.fetch_add(1, Ordering::Relaxed)
    }

    /// Cancel any active or queued run without starting a replacement.
    pub fn cancel_active(&self) {
        if let Some(flag) = self
            .active_cancel
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .as_ref()
        {
            flag.store(true, Ordering::Release);
        }

        let dropped = {
            let (lock, _cv) = &*self.mailbox;
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.pending.take()
        };
        if let Some(dropped) = dropped {
            mark_terminal(
                &dropped.status,
                &dropped.finished_elapsed,
                dropped.started_at,
                RunStatus::Cancelled,
                self.on_update.as_deref(),
            );
        }
    }

    /// Cancel any active run and enqueue `board` under `mode` in the 1-slot mailbox.
    ///
    /// Any previously queued unstarted request is superseded and marked [`RunStatus::Cancelled`].
    pub fn start_run(&self, board: Arc<Board>, mode: EngineMode) -> RunHandle {
        let run_id = self.next_run_id();
        let store = Arc::new(RwLock::new(TimelineStore::new(&board)));
        let event_count = Arc::new(AtomicUsize::new(0));
        let current_phase = Arc::new(Mutex::new(None));
        let started_at = Instant::now();
        let finished_elapsed = Arc::new(Mutex::new(None));
        let cancel_flag = Arc::new(AtomicBool::new(false));

        // Cancel the previous run (if any) and register this run's cancel flag as active.
        {
            let mut active = self.active_cancel.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(prev) = active.replace(Arc::clone(&cancel_flag)) {
                prev.store(true, Ordering::Release);
            }
        }

        let (superseded, status) = {
            let (lock, cv) = &*self.mailbox;
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            let superseded = guard.pending.take();

            let initial_status = if guard.worker_busy {
                RunStatus::Stopping
            } else {
                RunStatus::Running
            };
            let status = Arc::new(Mutex::new(initial_status));

            guard.pending = Some(RunRequest {
                board,
                mode,
                store: Arc::clone(&store),
                event_count: Arc::clone(&event_count),
                status: Arc::clone(&status),
                current_phase: Arc::clone(&current_phase),
                started_at,
                finished_elapsed: Arc::clone(&finished_elapsed),
                cancel_flag: Arc::clone(&cancel_flag),
            });
            cv.notify_one();
            (superseded, status)
        };

        if let Some(superseded) = superseded {
            mark_terminal(
                &superseded.status,
                &superseded.finished_elapsed,
                superseded.started_at,
                RunStatus::Cancelled,
                self.on_update.as_deref(),
            );
        }

        RunHandle {
            run_id,
            store,
            event_count,
            status,
            current_phase,
            started_at,
            finished_elapsed,
            cancel_flag,
        }
    }

    /// Signal worker shutdown, cancel any active run, and wait at most `timeout` for exit.
    ///
    /// Idempotent across `on_exit` and [`Drop`]: only the first call waits up to `timeout`;
    /// subsequent calls immediately return the current `worker_exited` state without waiting.
    ///
    /// Returns `true` if the worker has exited, or `false` if it is still unwinding.
    pub fn shutdown(&self, timeout: Duration) -> bool {
        let first_attempt = !self.shutdown_attempted.swap(true, Ordering::AcqRel);
        if !first_attempt {
            let (lock, _cv) = &*self.mailbox;
            let exited = lock.lock().unwrap_or_else(|e| e.into_inner()).worker_exited;
            if exited
                && let Some(handle) = self.worker.lock().unwrap_or_else(|e| e.into_inner()).take()
            {
                let _ = handle.join();
            }
            return exited;
        }

        self.shutdown_flag.store(true, Ordering::Release);
        self.cancel_active();

        let (lock, cv) = &*self.mailbox;
        let deadline = Instant::now() + timeout;
        let (exited, dropped) = {
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.shutdown = true;
            let dropped = guard.pending.take();
            cv.notify_all();

            while !guard.worker_exited {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    break;
                }
                let (next_guard, wait_res) = cv
                    .wait_timeout(guard, remaining)
                    .unwrap_or_else(|e| e.into_inner());
                guard = next_guard;
                if wait_res.timed_out() {
                    break;
                }
            }
            (guard.worker_exited, dropped)
        };

        if let Some(dropped) = dropped {
            mark_terminal(
                &dropped.status,
                &dropped.finished_elapsed,
                dropped.started_at,
                RunStatus::Cancelled,
                self.on_update.as_deref(),
            );
        }

        if exited && let Some(handle) = self.worker.lock().unwrap_or_else(|e| e.into_inner()).take()
        {
            let _ = handle.join();
        }
        exited
    }
}

impl Drop for RunController {
    fn drop(&mut self) {
        let _ = self.shutdown(SHUTDOWN_WAIT_LIMIT);
    }
}

fn mark_terminal(
    status: &Mutex<RunStatus>,
    finished_elapsed: &Mutex<Option<Duration>>,
    started_at: Instant,
    final_status: RunStatus,
    on_update: Option<&(dyn Fn() + Send + Sync)>,
) {
    {
        let mut elapsed = finished_elapsed.lock().unwrap_or_else(|e| e.into_inner());
        if elapsed.is_none() {
            *elapsed = Some(started_at.elapsed());
        }
    }
    {
        let mut st = status.lock().unwrap_or_else(|e| e.into_inner());
        *st = final_status;
    }
    if let Some(notify) = on_update {
        notify();
    }
}

fn panic_payload_message(payload: Box<dyn std::any::Any + Send>) -> String {
    if let Some(s) = payload.downcast_ref::<&str>() {
        (*s).to_string()
    } else if let Some(s) = payload.downcast_ref::<String>() {
        s.clone()
    } else {
        "routing worker panicked".to_string()
    }
}

struct WorkerObserver {
    store: Arc<RwLock<TimelineStore>>,
    event_count: Arc<AtomicUsize>,
    current_phase: Arc<Mutex<Option<RoutePhase>>>,
    cancel_flag: Arc<AtomicBool>,
    shutdown_flag: Arc<AtomicBool>,
    on_update: Option<Arc<dyn Fn() + Send + Sync>>,
    last_pours: Vec<Arc<FilledZone>>,
}

impl WorkerObserver {
    fn dedup_pours(&mut self, zones: Vec<FilledZone>) -> Vec<Arc<FilledZone>> {
        let deduped: Vec<Arc<FilledZone>> = zones
            .into_iter()
            .map(|zone| {
                if let Some(existing) = self.last_pours.iter().find(|p| p.as_ref() == &zone) {
                    Arc::clone(existing)
                } else {
                    Arc::new(zone)
                }
            })
            .collect();
        self.last_pours = deduped.clone();
        deduped
    }
}

impl RouteObserver for WorkerObserver {
    fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
        if self.is_cancelled() {
            return ControlFlow::Break(());
        }

        if let RouteEvent::PhaseStarted { phase } = &event {
            let mut p = self.current_phase.lock().unwrap_or_else(|e| e.into_inner());
            *p = Some(*phase);
        }

        let new_len = match event {
            RouteEvent::PoursUpdated { zones } => {
                // Deduplicate unchanged FilledZones on the worker thread *before* acquiring the
                // TimelineStore write lock.
                let deduped = self.dedup_pours(zones);
                let mut store = self.store.write().unwrap_or_else(|e| e.into_inner());
                store.push_deduped_pours(deduped);
                store.len()
            }
            other => {
                let mut store = self.store.write().unwrap_or_else(|e| e.into_inner());
                store.push(other);
                store.len()
            }
        };

        self.event_count.store(new_len, Ordering::Release);
        if let Some(notify) = &self.on_update {
            notify();
        }

        if self.is_cancelled() {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    }

    fn is_cancelled(&self) -> bool {
        self.cancel_flag.load(Ordering::Acquire) || self.shutdown_flag.load(Ordering::Acquire)
    }
}

fn worker_loop(
    mailbox: Arc<(Mutex<MailboxState>, Condvar)>,
    shutdown_flag: Arc<AtomicBool>,
    on_update: Option<Arc<dyn Fn() + Send + Sync>>,
) {
    let (lock, cv) = &*mailbox;
    loop {
        let req = {
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.worker_busy = false;
            while !guard.shutdown && guard.pending.is_none() {
                guard = cv.wait(guard).unwrap_or_else(|e| e.into_inner());
            }
            if guard.shutdown {
                guard.worker_exited = true;
                cv.notify_all();
                return;
            }
            let req = guard.pending.take();
            guard.worker_busy = req.is_some();
            req
        };

        let Some(req) = req else {
            continue;
        };

        if req.cancel_flag.load(Ordering::Acquire) {
            mark_terminal(
                &req.status,
                &req.finished_elapsed,
                req.started_at,
                RunStatus::Cancelled,
                on_update.as_deref(),
            );
            continue;
        }

        {
            let mut st = req.status.lock().unwrap_or_else(|e| e.into_inner());
            *st = RunStatus::Running;
        }

        let mut observer = WorkerObserver {
            store: Arc::clone(&req.store),
            event_count: Arc::clone(&req.event_count),
            current_phase: Arc::clone(&req.current_phase),
            cancel_flag: Arc::clone(&req.cancel_flag),
            shutdown_flag: Arc::clone(&shutdown_flag),
            on_update: on_update.as_ref().map(Arc::clone),
            last_pours: Vec::new(),
        };

        let outcome = catch_unwind(AssertUnwindSafe(|| match req.mode {
            EngineMode::GridRouter => {
                let pipeline = PourPipeline::new(GridRouter::default());
                pipeline.route_observed(&req.board, Some(&mut observer))
            }
            EngineMode::ShapeRouter => {
                let pipeline = PourPipeline::new(ShapeRouter::default());
                pipeline.route_observed(&req.board, Some(&mut observer))
            }
            EngineMode::KiCadReference => Err(RouteError::Cancelled),
        }));

        let final_status = match outcome {
            Ok(Ok(_output)) => RunStatus::Finished,
            Ok(Err(RouteError::Cancelled)) => RunStatus::Cancelled,
            Ok(Err(err)) => RunStatus::Error(err.to_string()),
            Err(payload) => RunStatus::Error(format!(
                "router panicked: {}",
                panic_payload_message(payload)
            )),
        };

        mark_terminal(
            &req.status,
            &req.finished_elapsed,
            req.started_at,
            final_status,
            on_update.as_deref(),
        );
    }
}

#[cfg(test)]
mod tests {
    use std::ffi::OsStr;

    use pcb_core::{Board, LayerId, Nm, Point, Rect};

    use super::*;

    fn tiny_two_pad_board(name: &str) -> Arc<Board> {
        let mut b = Board::builder(name, Rect::from_mm(0.0, 0.0, 12.0, 8.0));
        let n1 = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 4.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 4.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        Arc::new(b.build())
    }

    fn wait_for_terminal(handle: &RunHandle, timeout: Duration) -> RunStatus {
        let deadline = Instant::now() + timeout;
        loop {
            let st = handle.status();
            if !st.is_active() {
                return st;
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for run {} to finish (status={st:?})",
                handle.run_id
            );
            thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn resolve_fixtures_dir_honors_env_override() {
        let custom = resolve_fixtures_dir(Some(OsStr::new("/tmp/custom-fixtures")));
        assert_eq!(custom, PathBuf::from("/tmp/custom-fixtures"));

        // Empty override falls back to default_fixtures_dir().
        let fallback = resolve_fixtures_dir(Some(OsStr::new("")));
        assert_eq!(fallback, default_fixtures_dir());
        assert_eq!(resolve_fixtures_dir(None), default_fixtures_dir());
    }

    #[test]
    fn list_fixtures_in_errors_when_manifest_missing() {
        let dir = tempfile::TempDir::new().expect("tempdir");
        let err = list_fixtures_in(dir.path()).unwrap_err();
        assert!(
            err.contains("manifest.json"),
            "expected missing manifest error, got: {err}"
        );
        assert!(
            err.contains("PCB_FIXTURES_DIR"),
            "expected PCB_FIXTURES_DIR hint in error, got: {err}"
        );
    }

    #[test]
    fn list_fixtures_discovers_repo_fixtures_sorted() {
        let list = list_fixtures().expect("repo fixtures should load");
        assert!(!list.is_empty());
        assert!(list.iter().any(|f| f.id == "sample_breakout"));
        let mut sorted = list.clone();
        sorted.sort_by(|a, b| a.id.cmp(&b.id));
        assert_eq!(list, sorted);
    }

    #[test]
    fn run_controller_runs_tiny_board_and_records_events() {
        let controller = RunController::new();
        let board = tiny_two_pad_board("tiny_grid");
        let handle = controller.start_run(board, EngineMode::GridRouter);

        let status = wait_for_terminal(&handle, Duration::from_secs(5));
        assert_eq!(status, RunStatus::Finished);
        assert!(handle.event_count() > 0);
        assert_eq!(handle.store.read().unwrap().len(), handle.event_count());
        assert_eq!(handle.current_phase(), Some(RoutePhase::SignalRouting));
        assert!(handle.elapsed() > Duration::ZERO);
        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
        assert!(controller.shutdown_flag.load(Ordering::Acquire));
        assert!(controller.worker.lock().unwrap().is_none());
    }

    #[test]
    fn run_handle_and_controller_cancel_and_drop_signal_flags() {
        let controller = RunController::new();
        let board = tiny_two_pad_board("cancel_flags");
        let handle = controller.start_run(board, EngineMode::GridRouter);
        let _ = wait_for_terminal(&handle, Duration::from_secs(5));

        assert!(!handle.cancel_flag.load(Ordering::Acquire));
        handle.cancel();
        assert!(handle.cancel_flag.load(Ordering::Acquire));

        let board2 = tiny_two_pad_board("cancel_active_flag");
        let handle2 = controller.start_run(board2, EngineMode::GridRouter);
        let _ = wait_for_terminal(&handle2, Duration::from_secs(5));
        assert!(!handle2.cancel_flag.load(Ordering::Acquire));
        controller.cancel_active();
        assert!(handle2.cancel_flag.load(Ordering::Acquire));

        let shutdown_flag = Arc::clone(&controller.shutdown_flag);
        assert!(!shutdown_flag.load(Ordering::Acquire));
        drop(controller);
        assert!(shutdown_flag.load(Ordering::Acquire));
    }

    #[test]
    fn panic_payload_message_extracts_str_string_and_fallback() {
        assert_eq!(panic_payload_message(Box::new("boom")), "boom");
        assert_eq!(
            panic_payload_message(Box::new(String::from("owned panic"))),
            "owned panic"
        );
        assert_eq!(
            panic_payload_message(Box::new(42_u32)),
            "routing worker panicked"
        );
    }

    #[test]
    fn worker_observer_dedups_pours_and_honors_both_cancel_and_shutdown_flags() {
        use pcb_core::{FilledPolygon, FilledZoneKind, NetId, Polygon};

        let board = tiny_two_pad_board("obs_test");
        let store = Arc::new(RwLock::new(TimelineStore::new(&board)));
        let event_count = Arc::new(AtomicUsize::new(0));
        let current_phase = Arc::new(Mutex::new(None));
        let cancel_flag = Arc::new(AtomicBool::new(false));
        let shutdown_flag = Arc::new(AtomicBool::new(false));
        let update_calls = Arc::new(AtomicUsize::new(0));
        let on_update_counter = Arc::clone(&update_calls);

        let mut obs = WorkerObserver {
            store: Arc::clone(&store),
            event_count: Arc::clone(&event_count),
            current_phase: Arc::clone(&current_phase),
            cancel_flag: Arc::clone(&cancel_flag),
            shutdown_flag: Arc::clone(&shutdown_flag),
            on_update: Some(Arc::new(move || {
                on_update_counter.fetch_add(1, Ordering::Relaxed);
            })),
            last_pours: Vec::new(),
        };

        let make_zone = |x_max: f64| FilledZone {
            net: NetId(1),
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(x_max, 0.0),
                Point::mm(x_max, 4.0),
                Point::mm(0.0, 4.0),
            ]))],
        };

        let z_same = make_zone(5.0);
        let z_v1 = make_zone(6.0);
        let z_v2 = make_zone(8.0);

        assert!(!obs.is_cancelled());
        assert_eq!(
            obs.on_event(RouteEvent::PoursUpdated {
                zones: vec![z_same.clone(), z_v1],
            }),
            ControlFlow::Continue(())
        );
        assert_eq!(
            obs.on_event(RouteEvent::PoursUpdated {
                zones: vec![z_same, z_v2.clone()],
            }),
            ControlFlow::Continue(())
        );
        assert_eq!(event_count.load(Ordering::Acquire), 2);
        assert_eq!(update_calls.load(Ordering::Acquire), 2);

        let guard = store.read().unwrap();
        let f0 = guard.frame_at(0);
        let f1 = guard.frame_at(1);
        assert_eq!(f0.pours.len(), 2);
        assert_eq!(f1.pours.len(), 2);
        assert!(Arc::ptr_eq(&f0.pours[0], &f1.pours[0]));
        assert!(!Arc::ptr_eq(&f0.pours[1], &f1.pours[1]));
        assert_eq!(f1.pours[1].as_ref(), &z_v2);
        drop(guard);

        // Cancel flag alone triggers cancellation without firing on_update.
        cancel_flag.store(true, Ordering::Release);
        assert!(obs.is_cancelled());
        assert_eq!(
            obs.on_event(RouteEvent::PhaseStarted {
                phase: RoutePhase::PostOpt,
            }),
            ControlFlow::Break(())
        );
        assert_eq!(update_calls.load(Ordering::Acquire), 2);

        // Shutdown flag alone also triggers cancellation.
        cancel_flag.store(false, Ordering::Release);
        shutdown_flag.store(true, Ordering::Release);
        assert!(obs.is_cancelled());
        assert_eq!(
            obs.on_event(RouteEvent::PhaseStarted {
                phase: RoutePhase::PostOpt,
            }),
            ControlFlow::Break(())
        );
        assert_eq!(update_calls.load(Ordering::Acquire), 2);
    }

    #[test]
    fn run_controller_coalesces_mailbox_and_cancels_superseded_runs() {
        let controller = RunController::new();
        let board = tiny_two_pad_board("coalesce_test");

        let h1 = controller.start_run(Arc::clone(&board), EngineMode::GridRouter);
        let h2 = controller.start_run(Arc::clone(&board), EngineMode::ShapeRouter);
        let h3 = controller.start_run(board, EngineMode::GridRouter);

        assert!(h1.run_id < h2.run_id && h2.run_id < h3.run_id);

        // Wait for the latest run to finish; earlier runs must terminate (either cancelled or
        // finished before cancellation was observed) and never remain active.
        let s3 = wait_for_terminal(&h3, Duration::from_secs(5));
        assert_eq!(s3, RunStatus::Finished);

        let s1 = wait_for_terminal(&h1, Duration::from_secs(5));
        let s2 = wait_for_terminal(&h2, Duration::from_secs(5));
        assert!(!s1.is_active());
        assert!(!s2.is_active());
        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn run_controller_cancel_active_and_bounded_shutdown() {
        let controller = RunController::new();
        controller.cancel_active();
        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn on_update_fires_on_events_and_terminal_transitions() {
        let calls = Arc::new(AtomicUsize::new(0));
        let cb_calls = Arc::clone(&calls);
        let controller = RunController::with_on_update(Arc::new(move || {
            cb_calls.fetch_add(1, Ordering::Release);
        }));

        // 1. Finished run: fires once per recorded event plus once on terminal Finished.
        let board = tiny_two_pad_board("on_update_finished");
        let handle = controller.start_run(Arc::clone(&board), EngineMode::GridRouter);
        assert_eq!(
            wait_for_terminal(&handle, Duration::from_secs(5)),
            RunStatus::Finished
        );
        let events = handle.event_count();
        assert!(events > 0);
        // Wait briefly for the post-status on_update() invocation in mark_terminal to complete.
        let deadline = Instant::now() + Duration::from_secs(1);
        while calls.load(Ordering::Acquire) < events + 1 {
            assert!(
                Instant::now() < deadline,
                "expected at least {} on_update calls, got {}",
                events + 1,
                calls.load(Ordering::Acquire)
            );
            thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(calls.load(Ordering::Acquire), events + 1);

        // 2. Cancelled run with 0 events: mark_terminal still fires on_update.
        let before_cancel = calls.load(Ordering::Acquire);
        let cancelled = controller.start_run(board, EngineMode::KiCadReference);
        assert_eq!(
            wait_for_terminal(&cancelled, Duration::from_secs(5)),
            RunStatus::Cancelled
        );
        let deadline = Instant::now() + Duration::from_secs(1);
        while calls.load(Ordering::Acquire) <= before_cancel {
            assert!(
                Instant::now() < deadline,
                "expected on_update call for Cancelled terminal transition"
            );
            thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(calls.load(Ordering::Acquire), before_cancel + 1);

        // 3. Error terminal transition directly via mark_terminal fires on_update.
        let err_calls = Arc::new(AtomicUsize::new(0));
        let err_counter = Arc::clone(&err_calls);
        let err_cb: Arc<dyn Fn() + Send + Sync> = Arc::new(move || {
            err_counter.fetch_add(1, Ordering::Release);
        });
        let status = Mutex::new(RunStatus::Running);
        let elapsed = Mutex::new(None);
        mark_terminal(
            &status,
            &elapsed,
            Instant::now(),
            RunStatus::Error("synthetic failure".into()),
            Some(err_cb.as_ref()),
        );
        assert_eq!(
            *status.lock().unwrap(),
            RunStatus::Error("synthetic failure".into())
        );
        assert_eq!(err_calls.load(Ordering::Acquire), 1);

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn shutdown_waits_at_most_once_and_returns_current_worker_exited_immediately() {
        let mailbox = Arc::new((
            Mutex::new(MailboxState {
                pending: None,
                shutdown: false,
                worker_exited: false,
                worker_busy: true,
            }),
            Condvar::new(),
        ));
        let shutdown_flag = Arc::new(AtomicBool::new(false));
        let started = Arc::new((Mutex::new(false), Condvar::new()));
        let release = Arc::new((Mutex::new(false), Condvar::new()));

        let w_mailbox = Arc::clone(&mailbox);
        let w_started = Arc::clone(&started);
        let w_release = Arc::clone(&release);
        let handle = thread::Builder::new()
            .name("pcb-ui-egui-worker-test".into())
            .spawn(move || {
                {
                    let (lock, cv) = &*w_started;
                    let mut flag = lock.lock().unwrap();
                    *flag = true;
                    cv.notify_all();
                }
                {
                    let (lock, cv) = &*w_release;
                    let mut released = lock.lock().unwrap();
                    while !*released {
                        released = cv.wait(released).unwrap();
                    }
                }
                let (lock, cv) = &*w_mailbox;
                let mut guard = lock.lock().unwrap();
                guard.worker_busy = false;
                guard.worker_exited = true;
                cv.notify_all();
            })
            .expect("spawn blocked test worker");

        // Wait until the blocked worker is running.
        {
            let (lock, cv) = &*started;
            let mut flag = lock.lock().unwrap();
            while !*flag {
                flag = cv.wait(flag).unwrap();
            }
        }

        let controller = RunController {
            next_run_id: AtomicU64::new(1),
            mailbox: Arc::clone(&mailbox),
            shutdown_flag,
            shutdown_attempted: AtomicBool::new(false),
            active_cancel: Mutex::new(None),
            worker: Mutex::new(Some(handle)),
            on_update: None,
        };

        // First shutdown waits up to its timeout and returns false while worker is still blocked.
        let first_start = Instant::now();
        assert!(!controller.shutdown(Duration::from_millis(25)));
        assert!(first_start.elapsed() >= Duration::from_millis(20));
        assert!(controller.shutdown_flag.load(Ordering::Acquire));

        // Second shutdown with a 200ms budget must NOT wait again; returns false in < 10ms.
        let second_start = Instant::now();
        assert!(!controller.shutdown(Duration::from_millis(200)));
        assert!(
            second_start.elapsed() < Duration::from_millis(10),
            "second shutdown waited {:?}, expected < 10ms",
            second_start.elapsed()
        );

        // Release the blocked worker and wait until it marks worker_exited = true.
        {
            let (lock, cv) = &*release;
            let mut released = lock.lock().unwrap();
            *released = true;
            cv.notify_all();
        }
        {
            let (lock, cv) = &*mailbox;
            let mut guard = lock.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(1);
            while !guard.worker_exited {
                let rem = deadline.saturating_duration_since(Instant::now());
                assert!(!rem.is_zero(), "test worker failed to exit after release");
                let (next_guard, _) = cv.wait_timeout(guard, rem).unwrap();
                guard = next_guard;
            }
        }

        // Subsequent shutdown returns true immediately and joins the exited worker.
        let third_start = Instant::now();
        assert!(controller.shutdown(Duration::from_millis(200)));
        assert!(
            third_start.elapsed() < Duration::from_millis(10),
            "post-exit shutdown waited {:?}, expected < 10ms",
            third_start.elapsed()
        );
        assert!(controller.worker.lock().unwrap().is_none());
    }
}
