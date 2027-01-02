//! Native platform layer: fixture loading, local `.kicad_pcb` loading, and persistent background
//! routing worker.
//!
//! Isolating filesystem I/O and background thread execution here keeps `state.rs`, `camera.rs`,
//! `palette.rs`, and `pcb-trace` free of OS-specific calls.

use std::collections::HashSet;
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
pub use pcb_harness::FixtureSummary;
use pcb_harness::{default_fixtures_dir, list_manifest_fixtures, load_fixture_board};
use pcb_io::{KicadLoadOptions, load_kicad_pcb_file};
use pcb_trace::{TimelineLimits, TimelineStore};

use crate::state::{EngineMode, RunStatus};

/// Default bounded wait duration when shutting down the background worker on app exit.
pub const SHUTDOWN_WAIT_LIMIT: Duration = Duration::from_millis(200);

/// Result of loading a standalone local `.kicad_pcb` file (with optional companion `.kicad_pro`).
#[derive(Clone, Debug)]
pub struct LoadedBoard {
    /// Parsed and validated unrouted board input.
    pub board: Board,
    /// Pre-existing copper tracks, vias, and filled zones extracted from the `.kicad_pcb` file.
    pub reference: RoutingSolution,
    /// Non-fatal load warnings (for example, an unapplied sibling `.kicad_dru` file).
    pub warnings: Vec<String>,
}

/// Load an arbitrary local `.kicad_pcb` file from disk, automatically picking up a sibling
/// `.kicad_pro` for design rules when present and surfacing any non-fatal warnings.
pub fn load_kicad_file(path: &Path) -> Result<LoadedBoard, String> {
    let loaded =
        load_kicad_pcb_file(path, &KicadLoadOptions::default()).map_err(|e| e.to_string())?;
    Ok(LoadedBoard {
        board: loaded.board,
        reference: loaded.reference,
        warnings: loaded.warnings,
    })
}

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
    list_manifest_fixtures(dir)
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

/// Request specifying which board source to parse off the main UI/TUI thread.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BoardLoadRequest {
    /// Load a named fixture from `fixtures_dir`.
    Fixture {
        /// Directory containing `manifest.json` and fixture `.kicad_pcb` files.
        fixtures_dir: PathBuf,
        /// Fixture identifier from `manifest.json`.
        id: String,
    },
    /// Load a standalone local `.kicad_pcb` file (automatically picking up sibling `.kicad_pro`).
    LocalFile(PathBuf),
}

impl BoardLoadRequest {
    /// Human-readable display label for loading indicators and error messages.
    #[must_use]
    pub fn display_label(&self) -> String {
        match self {
            Self::Fixture { id, .. } => id.clone(),
            Self::LocalFile(path) => path
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_else(|| path.display().to_string()),
        }
    }
}

/// Result produced by [`BoardLoader`] once background parsing finishes.
#[derive(Clone, Debug)]
pub struct BoardLoadCompletion {
    /// Monotonic generation assigned when this load was initiated.
    pub generation: u64,
    /// Original request that produced this completion.
    pub request: BoardLoadRequest,
    /// Parsed board, reference solution, and warnings — or a human-readable error message.
    pub result: Result<LoadedBoard, String>,
}

/// Execute a [`BoardLoadRequest`] synchronously.
pub fn load_board_request(request: &BoardLoadRequest) -> Result<LoadedBoard, String> {
    match request {
        BoardLoadRequest::Fixture { fixtures_dir, id } => {
            let (board, reference) = load_fixture_in(fixtures_dir, id)?;
            Ok(LoadedBoard {
                board,
                reference,
                warnings: Vec::new(),
            })
        }
        BoardLoadRequest::LocalFile(path) => load_kicad_file(path),
    }
}

/// Generation-tracked background board loader for non-blocking in-app board and fixture switches.
///
/// Each [`BoardLoader::start_load`] call increments a monotonic generation counter and parses
/// `.kicad_pcb` / `.kicad_pro` off the UI thread. Stale completions from superseded requests are
/// discarded automatically.
pub struct BoardLoader {
    current_generation: Arc<AtomicU64>,
    completed: Arc<Mutex<Option<BoardLoadCompletion>>>,
    in_flight: Option<(u64, BoardLoadRequest)>,
}

impl Default for BoardLoader {
    fn default() -> Self {
        Self::new()
    }
}

impl BoardLoader {
    /// Create an idle [`BoardLoader`].
    #[must_use]
    pub fn new() -> Self {
        Self {
            current_generation: Arc::new(AtomicU64::new(0)),
            completed: Arc::new(Mutex::new(None)),
            in_flight: None,
        }
    }

    /// Returns `true` while a board load request is currently executing in the background.
    #[must_use]
    pub const fn is_loading(&self) -> bool {
        self.in_flight.is_some()
    }

    /// Return the currently in-flight [`BoardLoadRequest`], if any.
    #[must_use]
    pub fn pending_request(&self) -> Option<&BoardLoadRequest> {
        self.in_flight.as_ref().map(|(_, req)| req)
    }

    /// Return the latest generation counter.
    #[must_use]
    pub fn current_generation(&self) -> u64 {
        self.current_generation.load(Ordering::Acquire)
    }

    /// Cancel any in-flight load by advancing the generation counter so its completion is discarded.
    pub fn cancel(&mut self) {
        self.current_generation.fetch_add(1, Ordering::AcqRel);
        self.in_flight = None;
        *self.completed.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }

    /// Start loading `request` on a background thread, superseding any earlier in-flight load.
    ///
    /// Returns the monotonic generation assigned to this request.
    pub fn start_load(&mut self, request: BoardLoadRequest) -> u64 {
        self.start_load_with(request, load_board_request)
    }

    fn start_load_with<F>(&mut self, request: BoardLoadRequest, loader: F) -> u64
    where
        F: FnOnce(&BoardLoadRequest) -> Result<LoadedBoard, String> + Send + 'static,
    {
        let generation = self.current_generation.fetch_add(1, Ordering::AcqRel) + 1;
        self.in_flight = Some((generation, request.clone()));
        *self.completed.lock().unwrap_or_else(|e| e.into_inner()) = None;

        let current_gen = Arc::clone(&self.current_generation);
        let completed = Arc::clone(&self.completed);

        let spawn_res = thread::Builder::new()
            .name("pcb-board-loader".into())
            .spawn(move || {
                let result = match catch_unwind(AssertUnwindSafe(|| loader(&request))) {
                    Ok(res) => res,
                    Err(payload) => Err(format!(
                        "board loader panicked: {}",
                        panic_payload_message(payload)
                    )),
                };
                if current_gen.load(Ordering::Acquire) == generation {
                    let mut slot = completed.lock().unwrap_or_else(|e| e.into_inner());
                    if current_gen.load(Ordering::Acquire) == generation {
                        *slot = Some(BoardLoadCompletion {
                            generation,
                            request,
                            result,
                        });
                    }
                }
            });

        if let Err(err) = spawn_res {
            let mut slot = self.completed.lock().unwrap_or_else(|e| e.into_inner());
            *slot = Some(BoardLoadCompletion {
                generation,
                request: self
                    .in_flight
                    .as_ref()
                    .map(|(_, r)| r.clone())
                    .expect("in_flight just set"),
                result: Err(format!("failed to spawn board loader thread: {err}")),
            });
        }

        generation
    }

    /// Poll for a completed load matching the current generation, discarding stale completions.
    pub fn poll(&mut self) -> Option<BoardLoadCompletion> {
        let comp = self
            .completed
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take()?;
        let expected = self.current_generation.load(Ordering::Acquire);
        if comp.generation == expected {
            self.in_flight = None;
            Some(comp)
        } else {
            None
        }
    }
}

/// Shared handle returned to the UI thread for observing an active or completed background run.
#[derive(Clone)]
pub struct RunHandle {
    /// Monotonically increasing run identifier.
    pub run_id: u64,
    /// Shared indexed timeline populated by the worker thread.
    pub store: Arc<RwLock<TimelineStore>>,
    /// Lock-free retained window event count bumped after each `TimelineStore` write.
    pub event_count: Arc<AtomicUsize>,
    /// Lock-free cumulative evicted event count bumped on rolling-window compaction.
    pub evicted_count: Arc<AtomicUsize>,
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
    /// Read the current retained window event count without locking [`TimelineStore`].
    pub fn event_count(&self) -> usize {
        self.event_count.load(Ordering::Acquire)
    }

    /// Read the cumulative evicted event count without locking [`TimelineStore`].
    pub fn evicted_count(&self) -> usize {
        self.evicted_count.load(Ordering::Acquire)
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

    /// Request cooperative cancellation of this run, transitioning [`RunStatus::Running`] to
    /// [`RunStatus::Stopping`] without ever overwriting a terminal status.
    pub fn cancel(&self) {
        request_cancel(&self.cancel_flag, &self.status);
    }
}

struct RunRequest {
    board: Arc<Board>,
    mode: EngineMode,
    store: Arc<RwLock<TimelineStore>>,
    event_count: Arc<AtomicUsize>,
    evicted_count: Arc<AtomicUsize>,
    status: Arc<Mutex<RunStatus>>,
    current_phase: Arc<Mutex<Option<RoutePhase>>>,
    started_at: Instant,
    finished_elapsed: Arc<Mutex<Option<Duration>>>,
    cancel_flag: Arc<AtomicBool>,
}

impl RunRequest {
    fn cancel(self) {
        self.cancel_flag.store(true, Ordering::Release);
        mark_terminal(
            &self.status,
            &self.finished_elapsed,
            self.started_at,
            RunStatus::Cancelled,
        );
    }
}

#[derive(Clone)]
struct ActiveRunControl {
    cancel_flag: Arc<AtomicBool>,
    status: Arc<Mutex<RunStatus>>,
}

struct MailboxState {
    pending: Option<RunRequest>,
    active: Option<ActiveRunControl>,
    shutdown: bool,
    shutdown_attempted: bool,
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
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl Default for RunController {
    fn default() -> Self {
        Self::new()
    }
}

impl RunController {
    /// Spawn the persistent background routing worker thread (`"pcb-router-worker"`).
    pub fn new() -> Self {
        let mailbox = Arc::new((
            Mutex::new(MailboxState {
                pending: None,
                active: None,
                shutdown: false,
                shutdown_attempted: false,
                worker_exited: false,
                worker_busy: false,
            }),
            Condvar::new(),
        ));
        let shutdown_flag = Arc::new(AtomicBool::new(false));

        let worker_mailbox = Arc::clone(&mailbox);
        let worker_shutdown = Arc::clone(&shutdown_flag);

        let handle = thread::Builder::new()
            .name("pcb-router-worker".into())
            .spawn(move || worker_loop(worker_mailbox, worker_shutdown))
            .expect("failed to spawn pcb-router-worker thread");

        Self {
            next_run_id: AtomicU64::new(1),
            mailbox,
            shutdown_flag,
            worker: Mutex::new(Some(handle)),
        }
    }

    /// Allocate the next monotonic run ID (also used for static `KiCadReference` loads so
    /// canvas caches invalidate cleanly on every mode or fixture switch).
    pub fn next_run_id(&self) -> u64 {
        self.next_run_id.fetch_add(1, Ordering::Relaxed)
    }

    /// Cancel any active or queued run without starting a replacement.
    ///
    /// Transitions an active [`RunStatus::Running`] run to [`RunStatus::Stopping`] without
    /// overwriting terminal statuses, and marks any unstarted pending run [`RunStatus::Cancelled`].
    pub fn cancel_active(&self) {
        let (active, dropped) = {
            let (lock, _cv) = &*self.mailbox;
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            (guard.active.clone(), guard.pending.take())
        };

        if let Some(dropped) = dropped {
            dropped.cancel();
        }
        if let Some(active) = active {
            request_cancel(&active.cancel_flag, &active.status);
        }
    }

    /// Cancel any active run and enqueue `board` under `mode` in the 1-slot mailbox using
    /// [`TimelineLimits::DESKTOP`].
    ///
    /// Returns `None` once shutdown has been requested or the worker has exited rather than
    /// enqueuing work onto a dead worker. Any previously queued unstarted request is superseded
    /// and marked [`RunStatus::Cancelled`].
    pub fn start_run(&self, board: Arc<Board>, mode: EngineMode) -> Option<RunHandle> {
        self.start_run_with_limits(board, mode, TimelineLimits::DESKTOP)
    }

    /// Cancel any active run and enqueue `board` under `mode` in the 1-slot mailbox using custom
    /// [`TimelineLimits`].
    ///
    /// Returns `None` once shutdown has been requested or the worker has exited rather than
    /// enqueuing work onto a dead worker. Any previously queued unstarted request is superseded
    /// and marked [`RunStatus::Cancelled`].
    pub fn start_run_with_limits(
        &self,
        board: Arc<Board>,
        mode: EngineMode,
        limits: TimelineLimits,
    ) -> Option<RunHandle> {
        let (lock, cv) = &*self.mailbox;
        let (prev_active, superseded, handle) = {
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            if guard.shutdown || guard.worker_exited {
                return None;
            }

            let run_id = self.next_run_id();
            let store = Arc::new(RwLock::new(TimelineStore::with_limits(&board, limits)));
            let event_count = Arc::new(AtomicUsize::new(0));
            let evicted_count = Arc::new(AtomicUsize::new(0));
            let current_phase = Arc::new(Mutex::new(None));
            let started_at = Instant::now();
            let finished_elapsed = Arc::new(Mutex::new(None));
            let cancel_flag = Arc::new(AtomicBool::new(false));

            let initial_status = if guard.worker_busy {
                RunStatus::Stopping
            } else {
                RunStatus::Running
            };
            let status = Arc::new(Mutex::new(initial_status));

            let prev_active = guard.active.replace(ActiveRunControl {
                cancel_flag: Arc::clone(&cancel_flag),
                status: Arc::clone(&status),
            });
            let superseded = guard.pending.replace(RunRequest {
                board,
                mode,
                store: Arc::clone(&store),
                event_count: Arc::clone(&event_count),
                evicted_count: Arc::clone(&evicted_count),
                status: Arc::clone(&status),
                current_phase: Arc::clone(&current_phase),
                started_at,
                finished_elapsed: Arc::clone(&finished_elapsed),
                cancel_flag: Arc::clone(&cancel_flag),
            });
            cv.notify_one();

            let handle = RunHandle {
                run_id,
                store,
                event_count,
                evicted_count,
                status,
                current_phase,
                started_at,
                finished_elapsed,
                cancel_flag,
            };
            (prev_active, superseded, handle)
        };

        if let Some(superseded) = superseded {
            superseded.cancel();
        }
        if let Some(prev) = prev_active {
            request_cancel(&prev.cancel_flag, &prev.status);
        }

        Some(handle)
    }

    /// Signal worker shutdown, cancel any active run, and wait at most `timeout` for exit.
    ///
    /// Repeated calls (e.g. `Quit` -> `on_window_closed` -> `Drop`) still signal shutdown and
    /// cancel active/pending runs, but wait on the condvar at most once (`shutdown_attempted`).
    ///
    /// Returns `true` if the worker has exited, or `false` if it has not yet exited.
    pub fn shutdown(&self, timeout: Duration) -> bool {
        self.shutdown_flag.store(true, Ordering::Release);
        self.cancel_active();

        let (lock, cv) = &*self.mailbox;
        let (dropped, exited) = {
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.shutdown = true;
            let dropped = guard.pending.take();
            if let Some(ref dropped) = dropped {
                dropped.cancel_flag.store(true, Ordering::Release);
            }
            cv.notify_all();

            if !guard.shutdown_attempted {
                guard.shutdown_attempted = true;
                let deadline = Instant::now() + timeout;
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
            }
            (dropped, guard.worker_exited)
        };

        if let Some(dropped) = dropped {
            dropped.cancel();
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

fn request_cancel(cancel_flag: &AtomicBool, status: &Mutex<RunStatus>) {
    cancel_flag.store(true, Ordering::Release);
    let mut st = status.lock().unwrap_or_else(|e| e.into_inner());
    if matches!(*st, RunStatus::Running) {
        *st = RunStatus::Stopping;
    }
}

fn mark_terminal(
    status: &Mutex<RunStatus>,
    finished_elapsed: &Mutex<Option<Duration>>,
    started_at: Instant,
    final_status: RunStatus,
) {
    {
        let mut elapsed = finished_elapsed.lock().unwrap_or_else(|e| e.into_inner());
        if elapsed.is_none() {
            *elapsed = Some(started_at.elapsed());
        }
    }
    let mut st = status.lock().unwrap_or_else(|e| e.into_inner());
    *st = final_status;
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
    evicted_count: Arc<AtomicUsize>,
    current_phase: Arc<Mutex<Option<RoutePhase>>>,
    cancel_flag: Arc<AtomicBool>,
    shutdown_flag: Arc<AtomicBool>,
    last_pours: HashSet<Arc<FilledZone>>,
}

impl WorkerObserver {
    fn dedup_pours(&mut self, zones: Vec<FilledZone>) -> Vec<Arc<FilledZone>> {
        let mut next_pours = HashSet::with_capacity(zones.len());
        let deduped: Vec<Arc<FilledZone>> = zones
            .into_iter()
            .map(|zone| {
                let arc = if let Some(existing) = self.last_pours.get(&zone) {
                    Arc::clone(existing)
                } else {
                    Arc::new(zone)
                };
                next_pours.insert(Arc::clone(&arc));
                arc
            })
            .collect();
        self.last_pours = next_pours;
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

        let (new_len, new_evicted) = match event {
            RouteEvent::PoursUpdated { zones } => {
                // Deduplicate unchanged FilledZones on the worker thread *before* acquiring the
                // TimelineStore write lock.
                let deduped = self.dedup_pours(zones);
                let mut store = self.store.write().unwrap_or_else(|e| e.into_inner());
                store.push_deduped_pours(deduped);
                (store.len(), store.evicted_count())
            }
            other => {
                let mut store = self.store.write().unwrap_or_else(|e| e.into_inner());
                store.push(other);
                (store.len(), store.evicted_count())
            }
        };

        self.evicted_count.store(new_evicted, Ordering::Release);
        self.event_count.store(new_len, Ordering::Release);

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

fn worker_loop(mailbox: Arc<(Mutex<MailboxState>, Condvar)>, shutdown_flag: Arc<AtomicBool>) {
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

        let already_cancelled = {
            let mut st = req.status.lock().unwrap_or_else(|e| e.into_inner());
            if req.cancel_flag.load(Ordering::Acquire) || shutdown_flag.load(Ordering::Acquire) {
                true
            } else {
                *st = RunStatus::Running;
                false
            }
        };
        if already_cancelled {
            mark_terminal(
                &req.status,
                &req.finished_elapsed,
                req.started_at,
                RunStatus::Cancelled,
            );
            continue;
        }

        let mut observer = WorkerObserver {
            store: Arc::clone(&req.store),
            event_count: Arc::clone(&req.event_count),
            evicted_count: Arc::clone(&req.evicted_count),
            current_phase: Arc::clone(&req.current_phase),
            cancel_flag: Arc::clone(&req.cancel_flag),
            shutdown_flag: Arc::clone(&shutdown_flag),
            last_pours: HashSet::new(),
        };

        let outcome = catch_unwind(AssertUnwindSafe(|| {
            crate::route_observed(req.mode, &req.board, Some(&mut observer))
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
        );
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;
    use std::ffi::OsStr;
    use std::fs;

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
    fn load_kicad_file_loads_valid_board_with_and_without_sibling_pro() {
        let fixture_dir = default_fixtures_dir();
        let src_pcb = fixture_dir.join("sample_breakout.kicad_pcb");
        assert!(src_pcb.exists(), "sample_breakout.kicad_pcb must exist");

        // 1. Valid .kicad_pcb + sibling .kicad_pro (distinct min_clearance = 0.33 mm)
        let with_pro = tempfile::TempDir::new().expect("tempdir");
        let pcb_with_pro = with_pro.path().join("board.kicad_pcb");
        fs::copy(&src_pcb, &pcb_with_pro).expect("copy kicad_pcb");
        fs::write(
            with_pro.path().join("board.kicad_pro"),
            r#"{"board":{"design_settings":{"rules":{"min_clearance":0.33,"min_track_width":0.25}}}}"#,
        )
        .expect("write kicad_pro");

        let loaded_with_pro = load_kicad_file(&pcb_with_pro).expect("load with sibling .kicad_pro");
        assert!(!loaded_with_pro.board.pads.is_empty());
        assert!(
            !loaded_with_pro.reference.tracks.is_empty()
                || !loaded_with_pro.reference.zones.is_empty()
        );
        assert_eq!(
            loaded_with_pro.board.rules.min_clearance,
            Some(Nm::from_um(330)),
            "sibling .kicad_pro min_clearance must be applied"
        );
        assert!(
            loaded_with_pro
                .warnings
                .iter()
                .all(|w| !w.contains(".kicad_dru")),
            "no .kicad_dru warning expected without sibling .kicad_dru"
        );

        // 2. Valid .kicad_pcb without sibling .kicad_pro
        let without_pro = tempfile::TempDir::new().expect("tempdir");
        let pcb_without_pro = without_pro.path().join("solo.kicad_pcb");
        fs::copy(&src_pcb, &pcb_without_pro).expect("copy kicad_pcb");

        let loaded_without_pro =
            load_kicad_file(&pcb_without_pro).expect("load without sibling .kicad_pro");
        assert_eq!(
            loaded_without_pro.board.pads.len(),
            loaded_with_pro.board.pads.len()
        );
        assert_eq!(
            loaded_without_pro.reference.tracks.len(),
            loaded_with_pro.reference.tracks.len()
        );
        assert_ne!(
            loaded_without_pro.board.rules.min_clearance,
            Some(Nm::from_um(330)),
            "without sibling .kicad_pro, custom min_clearance must not be present"
        );
    }

    #[test]
    fn load_kicad_file_propagates_non_fatal_dru_warning() {
        let src_pcb = default_fixtures_dir().join("sample_breakout.kicad_pcb");
        let dir = tempfile::TempDir::new().expect("tempdir");
        let pcb_path = dir.path().join("custom.kicad_pcb");
        let dru_path = dir.path().join("custom.kicad_dru");
        fs::copy(&src_pcb, &pcb_path).expect("copy kicad_pcb");
        fs::write(
            &dru_path,
            "(version 1)\n(rule \"Unsupported\" (constraint clearance (min 0.2mm)))\n",
        )
        .expect("write kicad_dru");

        let loaded = load_kicad_file(&pcb_path).expect("load with sibling .kicad_dru");
        assert!(
            loaded.warnings.iter().any(|w| w.contains(".kicad_dru")),
            "expected .kicad_dru warning, got: {:?}",
            loaded.warnings
        );
    }

    #[test]
    fn load_kicad_file_errors_on_missing_or_invalid_path() {
        let dir = tempfile::TempDir::new().expect("tempdir");
        let missing = dir.path().join("does_not_exist.kicad_pcb");
        let err = load_kicad_file(&missing).expect_err("missing file must error");
        assert!(
            err.contains("does_not_exist.kicad_pcb"),
            "expected path in error message, got: {err}"
        );

        let invalid = dir.path().join("corrupt.kicad_pcb");
        fs::write(&invalid, "(not_a_kicad_pcb 123)").expect("write corrupt file");
        let err = load_kicad_file(&invalid).expect_err("invalid file must error");
        assert!(!err.is_empty());
    }

    #[test]
    fn run_controller_runs_tiny_board_and_records_events() {
        let controller = RunController::new();
        let board = tiny_two_pad_board("tiny_grid");
        let handle = controller
            .start_run(board, EngineMode::GridRouter)
            .expect("active controller should accept runs");

        assert_eq!(
            handle.store.read().unwrap().limits(),
            TimelineLimits::DESKTOP
        );

        let status = wait_for_terminal(&handle, Duration::from_secs(5));
        assert_eq!(status, RunStatus::Finished);
        assert!(handle.event_count() > 0);
        assert_eq!(handle.store.read().unwrap().len(), handle.event_count());
        assert_eq!(handle.evicted_count(), 0);
        assert_eq!(handle.current_phase(), Some(RoutePhase::SignalRouting));
        assert!(handle.elapsed() > Duration::ZERO);
        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
        assert!(controller.shutdown_flag.load(Ordering::Acquire));
        assert!(controller.worker.lock().unwrap().is_none());
    }

    #[test]
    fn run_controller_start_run_with_limits_applies_custom_limits() {
        let controller = RunController::new();
        let board = tiny_two_pad_board("custom_limits");
        let custom = TimelineLimits { max_events: 64 };
        let handle = controller
            .start_run_with_limits(board, EngineMode::GridRouter, custom)
            .expect("active controller should accept runs");

        assert_eq!(handle.store.read().unwrap().limits(), custom);
        let status = wait_for_terminal(&handle, Duration::from_secs(5));
        assert_eq!(status, RunStatus::Finished);
        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn run_handle_and_controller_cancel_and_drop_signal_flags() {
        let controller = RunController::new();
        let board = tiny_two_pad_board("cancel_flags");
        let handle = controller
            .start_run(board, EngineMode::GridRouter)
            .expect("start_run");
        let _ = wait_for_terminal(&handle, Duration::from_secs(5));

        assert!(!handle.cancel_flag.load(Ordering::Acquire));
        handle.cancel();
        assert!(handle.cancel_flag.load(Ordering::Acquire));
        assert_eq!(handle.status(), RunStatus::Finished);

        let board2 = tiny_two_pad_board("cancel_active_flag");
        let handle2 = controller
            .start_run(board2, EngineMode::GridRouter)
            .expect("start_run");
        let _ = wait_for_terminal(&handle2, Duration::from_secs(5));
        assert!(!handle2.cancel_flag.load(Ordering::Acquire));
        controller.cancel_active();
        assert!(handle2.cancel_flag.load(Ordering::Acquire));
        assert_eq!(handle2.status(), RunStatus::Finished);

        let shutdown_flag = Arc::clone(&controller.shutdown_flag);
        assert!(!shutdown_flag.load(Ordering::Acquire));
        drop(controller);
        assert!(shutdown_flag.load(Ordering::Acquire));
    }

    #[test]
    fn request_cancel_transitions_only_running_and_preserves_terminal_statuses() {
        let board = tiny_two_pad_board("cancel_transition");
        let make_handle = |initial: RunStatus| RunHandle {
            run_id: 1,
            store: Arc::new(RwLock::new(TimelineStore::with_limits(
                &board,
                TimelineLimits::DESKTOP,
            ))),
            event_count: Arc::new(AtomicUsize::new(0)),
            evicted_count: Arc::new(AtomicUsize::new(0)),
            status: Arc::new(Mutex::new(initial)),
            current_phase: Arc::new(Mutex::new(None)),
            started_at: Instant::now(),
            finished_elapsed: Arc::new(Mutex::new(None)),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        };

        let running_handle = make_handle(RunStatus::Running);
        running_handle.cancel();
        assert!(running_handle.cancel_flag.load(Ordering::Acquire));
        assert_eq!(running_handle.status(), RunStatus::Stopping);

        for terminal in [
            RunStatus::Finished,
            RunStatus::Cancelled,
            RunStatus::Error("router failed".into()),
            RunStatus::Idle,
            RunStatus::Stopping,
        ] {
            let handle = make_handle(terminal.clone());
            handle.cancel();
            assert!(handle.cancel_flag.load(Ordering::Acquire));
            assert_eq!(handle.status(), terminal);
        }

        // RunController::cancel_active also transitions an active Running run to Stopping without
        // overwriting terminal runs.
        let active_status = Arc::new(Mutex::new(RunStatus::Running));
        let active_flag = Arc::new(AtomicBool::new(false));
        let mailbox = Arc::new((
            Mutex::new(MailboxState {
                pending: None,
                active: Some(ActiveRunControl {
                    cancel_flag: Arc::clone(&active_flag),
                    status: Arc::clone(&active_status),
                }),
                shutdown: false,
                shutdown_attempted: true,
                worker_exited: true,
                worker_busy: true,
            }),
            Condvar::new(),
        ));
        let controller = RunController {
            next_run_id: AtomicU64::new(1),
            mailbox,
            shutdown_flag: Arc::new(AtomicBool::new(false)),
            worker: Mutex::new(None),
        };
        controller.cancel_active();
        assert!(active_flag.load(Ordering::Acquire));
        assert_eq!(*active_status.lock().unwrap(), RunStatus::Stopping);

        *active_status.lock().unwrap() = RunStatus::Error("fatal".into());
        controller.cancel_active();
        assert_eq!(
            *active_status.lock().unwrap(),
            RunStatus::Error("fatal".into())
        );
    }

    #[test]
    fn start_run_returns_none_after_shutdown_or_worker_exit() {
        let controller = RunController::new();
        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));

        let board = tiny_two_pad_board("after_shutdown");
        assert!(
            controller
                .start_run(Arc::clone(&board), EngineMode::GridRouter)
                .is_none()
        );

        // Even if shutdown were somehow false while worker_exited is true, start_run rejects it.
        {
            let (lock, _) = &*controller.mailbox;
            let mut guard = lock.lock().unwrap();
            guard.shutdown = false;
            guard.worker_exited = true;
        }
        assert!(
            controller
                .start_run(board, EngineMode::ShapeRouter)
                .is_none()
        );
    }

    #[test]
    fn shutdown_waits_at_most_once_across_repeated_calls() {
        // Construct a RunController whose worker never sets `worker_exited` so the first
        // shutdown hits the timeout, and subsequent calls (Quit -> on_window_closed -> Drop)
        // must return immediately without waiting again.
        let mailbox = Arc::new((
            Mutex::new(MailboxState {
                pending: None,
                active: None,
                shutdown: false,
                shutdown_attempted: false,
                worker_exited: false,
                worker_busy: true,
            }),
            Condvar::new(),
        ));
        let controller = RunController {
            next_run_id: AtomicU64::new(1),
            mailbox,
            shutdown_flag: Arc::new(AtomicBool::new(false)),
            worker: Mutex::new(None),
        };

        let first_wait = Duration::from_millis(35);
        let t0 = Instant::now();
        assert!(!controller.shutdown(first_wait));
        let first_elapsed = t0.elapsed();
        assert!(
            first_elapsed >= Duration::from_millis(25),
            "first shutdown should wait for timeout, got {first_elapsed:?}"
        );

        let t1 = Instant::now();
        assert!(!controller.shutdown(Duration::from_millis(200)));
        assert!(!controller.shutdown(Duration::from_millis(200)));
        let repeat_elapsed = t1.elapsed();
        assert!(
            repeat_elapsed < Duration::from_millis(50),
            "repeated shutdown calls should not wait again, got {repeat_elapsed:?}"
        );
    }

    #[test]
    fn worker_observer_updates_evicted_count_on_bounded_compaction() {
        let board = tiny_two_pad_board("bounded_obs");
        let store = Arc::new(RwLock::new(TimelineStore::with_limits(
            &board,
            TimelineLimits { max_events: 4 },
        )));
        let event_count = Arc::new(AtomicUsize::new(0));
        let evicted_count = Arc::new(AtomicUsize::new(0));
        let mut obs = WorkerObserver {
            store: Arc::clone(&store),
            event_count: Arc::clone(&event_count),
            evicted_count: Arc::clone(&evicted_count),
            current_phase: Arc::new(Mutex::new(None)),
            cancel_flag: Arc::new(AtomicBool::new(false)),
            shutdown_flag: Arc::new(AtomicBool::new(false)),
            last_pours: HashSet::new(),
        };

        for _ in 0..6 {
            assert_eq!(
                obs.on_event(RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                }),
                ControlFlow::Continue(())
            );
        }

        let guard = store.read().unwrap();
        assert!(guard.evicted_count() > 0);
        assert_eq!(evicted_count.load(Ordering::Acquire), guard.evicted_count());
        assert_eq!(event_count.load(Ordering::Acquire), guard.len());
        assert_eq!(guard.total_events(), 6);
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

        let mut obs = WorkerObserver {
            store: Arc::clone(&store),
            event_count: Arc::clone(&event_count),
            evicted_count: Arc::new(AtomicUsize::new(0)),
            current_phase: Arc::clone(&current_phase),
            cancel_flag: Arc::clone(&cancel_flag),
            shutdown_flag: Arc::clone(&shutdown_flag),
            last_pours: HashSet::new(),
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

        let guard = store.read().unwrap();
        let f0 = guard.frame_at(0);
        let f1 = guard.frame_at(1);
        assert_eq!(f0.pours.len(), 2);
        assert_eq!(f1.pours.len(), 2);
        assert!(Arc::ptr_eq(&f0.pours[0], &f1.pours[0]));
        assert!(!Arc::ptr_eq(&f0.pours[1], &f1.pours[1]));
        assert_eq!(f1.pours[1].as_ref(), &z_v2);
        drop(guard);

        // Cancel flag alone triggers cancellation.
        cancel_flag.store(true, Ordering::Release);
        assert!(obs.is_cancelled());
        assert_eq!(
            obs.on_event(RouteEvent::PhaseStarted {
                phase: RoutePhase::PostOpt,
            }),
            ControlFlow::Break(())
        );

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
    }

    #[test]
    fn run_controller_coalesces_mailbox_and_cancels_superseded_runs() {
        let controller = RunController::new();
        let board = tiny_two_pad_board("coalesce_test");

        let h1 = controller
            .start_run(Arc::clone(&board), EngineMode::GridRouter)
            .expect("h1");
        let h2 = controller
            .start_run(Arc::clone(&board), EngineMode::ShapeRouter)
            .expect("h2");
        let h3 = controller
            .start_run(board, EngineMode::GridRouter)
            .expect("h3");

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
    fn board_loader_loads_fixture_and_local_file_off_main_thread() {
        let mut loader = BoardLoader::new();
        assert!(!loader.is_loading());

        let gen1 = loader.start_load(BoardLoadRequest::Fixture {
            fixtures_dir: default_fixtures_dir(),
            id: crate::state::DEFAULT_FIXTURE_ID.to_string(),
        });
        assert!(loader.is_loading());
        assert_eq!(loader.current_generation(), gen1);

        let deadline = Instant::now() + Duration::from_secs(5);
        let comp = loop {
            if let Some(c) = loader.poll() {
                break c;
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for board load"
            );
            thread::sleep(Duration::from_millis(5));
        };
        assert!(!loader.is_loading());
        assert_eq!(comp.generation, gen1);
        let loaded = comp.result.expect("fixture should load");
        assert!(!loaded.board.pads.is_empty());

        // Missing local file returns Err without panicking.
        let missing = tempfile::TempDir::new()
            .expect("tempdir")
            .path()
            .join("missing.kicad_pcb");
        let gen2 = loader.start_load(BoardLoadRequest::LocalFile(missing));
        assert!(gen2 > gen1);
        let deadline = Instant::now() + Duration::from_secs(5);
        let comp2 = loop {
            if let Some(c) = loader.poll() {
                break c;
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for error load"
            );
            thread::sleep(Duration::from_millis(5));
        };
        assert!(!loader.is_loading());
        assert_eq!(comp2.generation, gen2);
        assert!(comp2.result.is_err());
    }

    #[test]
    fn board_loader_discards_stale_completion_when_superseded() {
        use std::sync::Barrier;

        let mut loader = BoardLoader::new();
        let release_old = Arc::new(Barrier::new(2));
        let release_old_worker = Arc::clone(&release_old);

        let gen1 = loader.start_load_with(
            BoardLoadRequest::Fixture {
                fixtures_dir: default_fixtures_dir(),
                id: "stale_one".to_string(),
            },
            move |_| {
                release_old_worker.wait();
                Ok(LoadedBoard {
                    board: Board::builder("stale", Rect::from_mm(0.0, 0.0, 5.0, 5.0)).build(),
                    reference: RoutingSolution::default(),
                    warnings: Vec::new(),
                })
            },
        );

        // Supersede immediately with a fast load.
        let gen2 = loader.start_load_with(
            BoardLoadRequest::Fixture {
                fixtures_dir: default_fixtures_dir(),
                id: "fresh_two".to_string(),
            },
            |_| {
                Ok(LoadedBoard {
                    board: Board::builder("fresh", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build(),
                    reference: RoutingSolution::default(),
                    warnings: Vec::new(),
                })
            },
        );
        assert!(gen2 > gen1);

        // Wait for gen2 to complete.
        let deadline = Instant::now() + Duration::from_secs(5);
        let comp = loop {
            if let Some(c) = loader.poll() {
                break c;
            }
            assert!(Instant::now() < deadline, "timed out waiting for gen2");
            thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(comp.generation, gen2);
        assert_eq!(comp.result.unwrap().board.name, "fresh");
        assert!(!loader.is_loading());

        // Now release the stale gen1 worker; it must never surface via poll().
        release_old.wait();
        thread::sleep(Duration::from_millis(20));
        assert!(loader.poll().is_none());
    }
}
