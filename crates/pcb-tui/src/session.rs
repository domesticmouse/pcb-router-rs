//! Pure clock-injected routing session manager for `pcb-tui`.
//!
//! Coordinates `pcb_workbench::RunHandle` watermark polling, `(run_id, evicted_count, frame_index)`
//! `Arc<FrameSnapshot>` memoization, rolling-window compaction eviction adjustments, two-flag
//! `board_dirty`/`chrome_dirty` pacing, and transport-aware `App::next(deadline)` scheduling.

use std::sync::Arc;
use std::time::{Duration, Instant};

use pcb_core::RoutePhase;
use pcb_trace::{EventMeta, FrameSnapshot};
use pcb_workbench::platform::RunHandle;
use pcb_workbench::state::{RunStatus, ScrubMode};

use crate::workbench::WorkbenchState;

/// Local (`SharedMemory` / `TempFile`) live-routing poll cadence (~60 Hz).
pub const LOCAL_LIVE_POLL_INTERVAL: Duration = Duration::from_millis(16);
/// Remote / `Inline` (SSH, non-SHM `tmux`) live-routing poll cadence (10 Hz).
pub const INLINE_LIVE_POLL_INTERVAL: Duration = Duration::from_millis(100);
/// Chrome-only poll cadence while `Pinned` or `Stopping` (4 Hz).
pub const PINNED_POLL_INTERVAL: Duration = Duration::from_millis(250);
/// Elapsed-time display quantization bucket (4 Hz).
pub const ELAPSED_BUCKET_MS: u64 = 250;

/// Cache key for memoizing [`FrameSnapshot`]s across pan, zoom, and layer toggles without
/// re-acquiring [`pcb_trace::TimelineStore`]'s `RwLock`.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct SnapshotKey {
    /// Monotonic run identifier from [`RunHandle::run_id`].
    pub run_id: u64,
    /// Cumulative rolling-window compaction eviction count.
    pub evicted_count: usize,
    /// Zero-based frame index within the currently retained window.
    pub frame_index: usize,
}

/// Result of resolving the active frame for rendering.
#[derive(Clone, Debug)]
pub struct ResolvedFrame {
    /// Cache key when resolved from a non-empty routed timeline.
    pub key: Option<SnapshotKey>,
    /// Owned frame snapshot to pass to `BoardRenderer::set_frame`.
    pub snapshot: Option<Arc<FrameSnapshot>>,
    /// Event metadata for the bottom timeline bar, if available.
    pub meta: Option<EventMeta>,
    /// `true` when served directly from the memoized snapshot cache without locking `TimelineStore`.
    pub cache_hit: bool,
}

/// Dirty-state transitions reported by [`RoutingSession::poll`].
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct PollOutcome {
    /// Board canvas pixels need to be re-rendered via `BoardRenderer`.
    pub board_dirty: bool,
    /// `TextLayer` chrome needs to be repainted.
    pub chrome_dirty: bool,
    /// The active run transitioned to a terminal state (`Finished`, `Cancelled`, `Error`).
    pub reached_terminal: bool,
    /// Number of newly evicted events applied to `ScrubMode::Pinned` on this poll.
    pub delta_evicted: usize,
}

/// Compute the active polling interval for the given run status, scrub mode, and transport.
///
/// - Idle (`!status.is_active()`): `None` (`0%` idle CPU).
/// - `Pinned` or `Stopping`: `250 ms` (4 Hz chrome-only poll).
/// - `Running` + `FollowLive` + `Inline` (SSH / non-SHM `tmux`): `100 ms` (10 Hz).
/// - `Running` + `FollowLive` + local (`SharedMemory` / `TempFile`): `16 ms` (~60 Hz).
#[must_use]
pub const fn poll_interval(
    status: &RunStatus,
    scrub_mode: ScrubMode,
    is_inline: bool,
) -> Option<Duration> {
    if !status.is_active() {
        return None;
    }
    if !scrub_mode.is_live() || matches!(status, RunStatus::Stopping) {
        return Some(PINNED_POLL_INTERVAL);
    }
    if is_inline {
        Some(INLINE_LIVE_POLL_INTERVAL)
    } else {
        Some(LOCAL_LIVE_POLL_INTERVAL)
    }
}

/// Compute the next `App::next(deadline)` wakeup instant from `now`.
#[must_use]
pub fn compute_next_deadline(
    now: Instant,
    status: &RunStatus,
    scrub_mode: ScrubMode,
    is_inline: bool,
) -> Option<Instant> {
    poll_interval(status, scrub_mode, is_inline).map(|interval| now + interval)
}

/// Pure, clock-injected session state tracking the active routing run, snapshot memoization,
/// and two-flag `board_dirty` / `chrome_dirty` scheduling.
pub struct RoutingSession {
    active_run: Option<RunHandle>,
    reference_frame: Option<Arc<FrameSnapshot>>,
    cached_snapshot: Option<(SnapshotKey, Arc<FrameSnapshot>, Option<EventMeta>)>,
    last_seen_events: usize,
    last_seen_evicted: usize,
    last_seen_status: RunStatus,
    last_seen_phase: Option<RoutePhase>,
    last_elapsed_bucket: u64,
    last_poll_at: Option<Instant>,
    board_dirty: bool,
    chrome_dirty: bool,
}

impl Default for RoutingSession {
    fn default() -> Self {
        Self::new()
    }
}

impl RoutingSession {
    /// Create a fresh session with both dirty flags set for the initial render.
    #[must_use]
    pub fn new() -> Self {
        Self {
            active_run: None,
            reference_frame: None,
            cached_snapshot: None,
            last_seen_events: 0,
            last_seen_evicted: 0,
            last_seen_status: RunStatus::Idle,
            last_seen_phase: None,
            last_elapsed_bucket: 0,
            last_poll_at: None,
            board_dirty: true,
            chrome_dirty: true,
        }
    }

    /// Store the current board's pre-existing `KiCadReference` snapshot.
    pub fn set_reference_frame(&mut self, frame: Option<Arc<FrameSnapshot>>) {
        self.reference_frame = frame;
    }

    /// Return the current board's `KiCadReference` snapshot, if loaded.
    #[must_use]
    pub fn reference_frame(&self) -> Option<Arc<FrameSnapshot>> {
        self.reference_frame.as_ref().map(Arc::clone)
    }

    /// Attach a newly started background [`RunHandle`], resetting snapshot cache and workbench
    /// timeline counters to follow the new run live.
    pub fn attach_run(&mut self, handle: RunHandle, workbench: &mut WorkbenchState, now: Instant) {
        let events = handle.event_count();
        let evicted = handle.evicted_count();
        let status = handle.status();
        let phase = handle.current_phase();
        let elapsed = handle.elapsed();
        let elapsed_bucket = (elapsed.as_millis() as u64) / ELAPSED_BUCKET_MS;

        self.active_run = Some(handle);
        self.cached_snapshot = None;
        self.last_seen_events = events;
        self.last_seen_evicted = evicted;
        self.last_seen_status = status.clone();
        self.last_seen_phase = phase;
        self.last_elapsed_bucket = elapsed_bucket;
        self.last_poll_at = Some(now);
        self.board_dirty = true;
        self.chrome_dirty = true;

        workbench.scrub_mode = ScrubMode::FollowLive;
        workbench.status = status;
        workbench.current_phase = phase;
        workbench.elapsed = elapsed;
        workbench.total_events = events;
        workbench.current_event_label = None;
        if workbench.error_banner.take().is_some() {
            workbench.recompute_layout();
        }
    }

    /// Detach any active routing run and clear the memoized snapshot cache.
    pub fn clear_run(&mut self) {
        self.active_run = None;
        self.cached_snapshot = None;
        self.last_seen_events = 0;
        self.last_seen_evicted = 0;
        self.last_seen_status = RunStatus::Idle;
        self.last_seen_phase = None;
        self.last_elapsed_bucket = 0;
        self.last_poll_at = None;
    }

    /// Borrow the currently attached [`RunHandle`], if any.
    #[must_use]
    pub fn active_run(&self) -> Option<&RunHandle> {
        self.active_run.as_ref()
    }

    /// Return the currently memoized [`SnapshotKey`], if any.
    #[must_use]
    pub fn cached_key(&self) -> Option<SnapshotKey> {
        self.cached_snapshot.as_ref().map(|(key, _, _)| *key)
    }

    /// Returns `true` when the board canvas needs a `BoardRenderer::render` pass.
    #[must_use]
    pub const fn board_dirty(&self) -> bool {
        self.board_dirty
    }

    /// Returns `true` when `TextLayer` chrome needs repainting.
    #[must_use]
    pub const fn chrome_dirty(&self) -> bool {
        self.chrome_dirty
    }

    /// Mark the board canvas dirty.
    pub fn mark_board_dirty(&mut self) {
        self.board_dirty = true;
    }

    /// Mark `TextLayer` chrome dirty.
    pub fn mark_chrome_dirty(&mut self) {
        self.chrome_dirty = true;
    }

    /// Clear `board_dirty` after `BoardRenderer::render` + `App::present` succeeds.
    pub fn clear_board_dirty(&mut self) {
        self.board_dirty = false;
    }

    /// Clear `chrome_dirty` after `WorkbenchState::paint_chrome` runs.
    pub fn clear_chrome_dirty(&mut self) {
        self.chrome_dirty = false;
    }

    /// Poll the attached [`RunHandle`]'s lock-free watermark and status without locking
    /// [`pcb_trace::TimelineStore`].
    ///
    /// Adjusts `ScrubMode::Pinned` on rolling-window compaction and suppresses board repaints
    /// on background watermark ticks while `Pinned` (repainting only on `FollowLive`, first
    /// event arrival, or compaction).
    pub fn poll(&mut self, workbench: &mut WorkbenchState, now: Instant) -> PollOutcome {
        let Some(handle) = self.active_run.as_ref() else {
            return PollOutcome::default();
        };
        if !workbench.mode.is_routed() {
            return PollOutcome::default();
        }

        // Read event_count (Acquire) before evicted_count (Acquire) to pair with WorkerObserver's
        // Release stores (evicted_count then event_count).
        let events = handle.event_count();
        let evicted = handle.evicted_count();
        let status = handle.status();
        let phase = handle.current_phase();
        let elapsed = handle.elapsed();
        let elapsed_bucket = (elapsed.as_millis() as u64) / ELAPSED_BUCKET_MS;

        let delta_evicted = evicted.saturating_sub(self.last_seen_evicted);
        if delta_evicted > 0 {
            workbench.scrub_mode.adjust_for_eviction(delta_evicted);
        }

        let events_changed = events != self.last_seen_events || delta_evicted > 0;
        let first_event_arrived = self.last_seen_events == 0 && events > 0;
        let mut board_dirty = delta_evicted > 0
            || first_event_arrived
            || (workbench.scrub_mode.is_live() && events_changed);

        let reached_terminal = self.last_seen_status.is_active() && !status.is_active();
        let status_changed = status != self.last_seen_status;
        let phase_changed = phase != self.last_seen_phase;
        let elapsed_changed = elapsed_bucket != self.last_elapsed_bucket || reached_terminal;
        let chrome_dirty = events_changed || status_changed || phase_changed || elapsed_changed;

        if status_changed {
            if let RunStatus::Error(msg) = &status {
                let prev_rect = workbench.layout.board_rect;
                workbench.error_banner = Some(msg.clone());
                workbench.recompute_layout();
                if workbench.layout.board_rect != prev_rect {
                    board_dirty = true;
                }
            }
            workbench.status = status.clone();
        }
        workbench.current_phase = phase;
        workbench.elapsed = elapsed;
        workbench.total_events = events;

        self.last_seen_events = events;
        self.last_seen_evicted = evicted;
        self.last_seen_status = status;
        self.last_seen_phase = phase;
        self.last_elapsed_bucket = elapsed_bucket;
        self.last_poll_at = Some(now);

        self.board_dirty |= board_dirty;
        self.chrome_dirty |= chrome_dirty;

        PollOutcome {
            board_dirty,
            chrome_dirty,
            reached_terminal,
            delta_evicted,
        }
    }

    /// Resolve the frame snapshot for the current mode and `scrub_mode`.
    ///
    /// Memoizes `(run_id, evicted_count, frame_index) -> Arc<FrameSnapshot>` so pan, zoom, and
    /// layer toggles never acquire `TimelineStore`'s `RwLock`. Never memoizes empty frame `0`.
    pub fn resolve_frame(&mut self, scrub_mode: ScrubMode) -> ResolvedFrame {
        let Some(handle) = self.active_run.as_ref() else {
            return ResolvedFrame {
                key: None,
                snapshot: self.reference_frame.as_ref().map(Arc::clone),
                meta: None,
                cache_hit: false,
            };
        };

        let events = handle.event_count();
        let evicted = handle.evicted_count();
        if events == 0 {
            return ResolvedFrame {
                key: None,
                snapshot: None,
                meta: None,
                cache_hit: false,
            };
        }

        let frame_index = scrub_mode.effective_frame(events);
        let key = SnapshotKey {
            run_id: handle.run_id,
            evicted_count: evicted,
            frame_index,
        };

        if let Some((cached_key, snap, meta)) = &self.cached_snapshot
            && *cached_key == key
        {
            return ResolvedFrame {
                key: Some(key),
                snapshot: Some(Arc::clone(snap)),
                meta: *meta,
                cache_hit: true,
            };
        }

        let guard = handle.store.read().unwrap_or_else(|e| e.into_inner());
        let store_len = guard.len();
        let store_evicted = guard.evicted_count();
        if store_len == 0 {
            return ResolvedFrame {
                key: None,
                snapshot: None,
                meta: None,
                cache_hit: false,
            };
        }

        let actual_idx = scrub_mode.effective_frame(store_len);
        let actual_key = SnapshotKey {
            run_id: handle.run_id,
            evicted_count: store_evicted,
            frame_index: actual_idx,
        };
        let snap = Arc::new(guard.frame_at(actual_idx));
        let meta = guard.event_meta(actual_idx);
        drop(guard);

        self.cached_snapshot = Some((actual_key, Arc::clone(&snap), meta));

        ResolvedFrame {
            key: Some(actual_key),
            snapshot: Some(snap),
            meta,
            cache_hit: false,
        }
    }

    /// Compute the next `App::next(deadline)` wakeup instant using the injected clock `now`.
    ///
    /// Anchors to `last_poll_at` when active so frequent interactive events (e.g., mouse motion)
    /// do not starve the active routing poll deadline.
    #[must_use]
    pub fn next_deadline(
        &self,
        now: Instant,
        status: &RunStatus,
        scrub_mode: ScrubMode,
        is_inline: bool,
    ) -> Option<Instant> {
        let interval = poll_interval(status, scrub_mode, is_inline)?;
        let target = match self.last_poll_at {
            Some(last) => (last + interval).max(now),
            None => now + interval,
        };
        Some(target)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::Ordering;
    use std::thread;

    use pcb_core::{Board, LayerId, Nm, Point, Rect, RouteEvent, RoutePhase};
    use pcb_trace::TimelineLimits;
    use pcb_workbench::platform::{RunController, SHUTDOWN_WAIT_LIMIT};
    use pcb_workbench::state::EngineMode;
    use tgk::{CellSize, GridSize};

    use super::*;

    fn tiny_board() -> Arc<Board> {
        let mut b = Board::builder("session_test", Rect::from_mm(0.0, 0.0, 12.0, 8.0));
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

    fn test_workbench(mode: EngineMode) -> WorkbenchState {
        let mut wb = WorkbenchState::new(
            GridSize::new(120, 30),
            CellSize::new(8, 16),
            mode,
            Vec::new(),
            false,
            None,
        );
        let board = tiny_board();
        let _ = wb.apply_board_load(
            crate::workbench::BoardSource::Fixture("session_test".into()),
            Ok(board),
        );
        wb
    }

    fn wait_for_terminal(handle: &RunHandle) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while handle.status().is_active() {
            assert!(Instant::now() < deadline, "timed out waiting for test run");
            thread::sleep(Duration::from_millis(5));
        }
    }

    fn push_synthetic_event(handle: &RunHandle, event: RouteEvent) {
        let (len, evicted) = {
            let mut store = handle.store.write().unwrap();
            store.push(event);
            (store.len(), store.evicted_count())
        };
        handle.evicted_count.store(evicted, Ordering::Release);
        handle.event_count.store(len, Ordering::Release);
    }

    #[test]
    fn clock_injected_deadlines_match_spec_cadences() {
        let t0 = Instant::now();

        // Idle -> None (0% idle CPU)
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Idle, ScrubMode::FollowLive, false),
            None
        );
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Finished, ScrubMode::FollowLive, true),
            None
        );
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Cancelled, ScrubMode::Pinned(0), false),
            None
        );
        assert_eq!(
            compute_next_deadline(
                t0,
                &RunStatus::Error("x".into()),
                ScrubMode::FollowLive,
                false
            ),
            None
        );

        // Local + FollowLive -> 16 ms
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Running, ScrubMode::FollowLive, false),
            Some(t0 + Duration::from_millis(16))
        );

        // Inline/SSH + FollowLive -> 100 ms
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Running, ScrubMode::FollowLive, true),
            Some(t0 + Duration::from_millis(100))
        );

        // Pinned (local or Inline) -> 250 ms
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Running, ScrubMode::Pinned(3), false),
            Some(t0 + Duration::from_millis(250))
        );
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Running, ScrubMode::Pinned(3), true),
            Some(t0 + Duration::from_millis(250))
        );

        // Stopping -> 250 ms
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Stopping, ScrubMode::FollowLive, false),
            Some(t0 + Duration::from_millis(250))
        );
        assert_eq!(
            compute_next_deadline(t0, &RunStatus::Stopping, ScrubMode::FollowLive, true),
            Some(t0 + Duration::from_millis(250))
        );
    }

    #[test]
    fn snapshot_memoization_never_memoizes_empty_frame_zero_and_hits_cache_without_locking() {
        let controller = RunController::new();
        let mut wb = test_workbench(EngineMode::GridRouter);
        let board = Arc::clone(wb.board.as_ref().unwrap());
        // Cancel immediately after starting so we can test empty frame 0 deterministically,
        // or use a finished run and inspect memoization.
        let handle = controller
            .start_run_with_limits(board, EngineMode::GridRouter, TimelineLimits::DESKTOP)
            .expect("start run");
        wait_for_terminal(&handle);

        // First test empty frame 0 on a synthetic empty handle by resetting event_count temporarily
        // on a fresh controller run that is cancelled before running.
        let mut session = RoutingSession::new();
        let t0 = Instant::now();

        // Create a second run with a tiny board and manually verify empty-frame-0 guard via
        // a pre-cancelled handle (0 events).
        let cancelled_board = tiny_board();
        let empty_handle = controller
            .start_run_with_limits(
                cancelled_board,
                EngineMode::KiCadReference,
                TimelineLimits::DESKTOP,
            )
            .expect("start cancelled run");
        wait_for_terminal(&empty_handle);
        assert_eq!(empty_handle.event_count(), 0);

        session.attach_run(empty_handle, &mut wb, t0);
        let empty_resolved = session.resolve_frame(ScrubMode::FollowLive);
        assert!(empty_resolved.snapshot.is_none());
        assert!(empty_resolved.key.is_none());
        assert!(!empty_resolved.cache_hit);
        assert_eq!(
            session.cached_key(),
            None,
            "empty frame 0 must never be memoized"
        );

        // Now attach the completed run with real events.
        let total = handle.event_count();
        assert!(total >= 2, "expected multiple events, got {total}");
        session.attach_run(handle.clone(), &mut wb, t0);

        // First resolve populates cache (cache miss).
        let first = session.resolve_frame(ScrubMode::Pinned(0));
        assert!(!first.cache_hit);
        assert!(first.snapshot.is_some());
        assert_eq!(
            first.key,
            Some(SnapshotKey {
                run_id: handle.run_id,
                evicted_count: 0,
                frame_index: 0,
            })
        );

        // Hold an exclusive write lock on TimelineStore to prove the cache hit does NOT lock it!
        let _write_guard = handle.store.write().unwrap();
        let second = session.resolve_frame(ScrubMode::Pinned(0));
        assert!(
            second.cache_hit,
            "repeated resolve of same (run_id, evicted_count, frame_index) must hit cache"
        );
        assert!(Arc::ptr_eq(
            first.snapshot.as_ref().unwrap(),
            second.snapshot.as_ref().unwrap()
        ));
        drop(_write_guard);

        // Scrubbing to a different frame misses cache and updates the key.
        let third = session.resolve_frame(ScrubMode::Pinned(total - 1));
        assert!(!third.cache_hit);
        assert_eq!(
            third.key,
            Some(SnapshotKey {
                run_id: handle.run_id,
                evicted_count: 0,
                frame_index: total - 1,
            })
        );

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn pinned_suppresses_board_repaint_on_watermark_ticks_but_repaints_on_first_event_and_compaction()
     {
        let controller = RunController::new();
        let mut wb = test_workbench(EngineMode::GridRouter);
        let board = Arc::clone(wb.board.as_ref().unwrap());
        // Bounded store of 4 events so pushing a 5th triggers compaction.
        let handle = controller
            .start_run_with_limits(
                board,
                EngineMode::KiCadReference,
                TimelineLimits { max_events: 4 },
            )
            .expect("start synthetic handle");
        wait_for_terminal(&handle);
        assert_eq!(handle.event_count(), 0);

        let mut session = RoutingSession::new();
        let t0 = Instant::now();
        session.attach_run(handle.clone(), &mut wb, t0);
        session.clear_board_dirty();
        session.clear_chrome_dirty();

        // Pin at frame 0 while still at 0 events; first event arrival MUST repaint board.
        wb.scrub_mode = ScrubMode::Pinned(0);
        push_synthetic_event(
            &handle,
            RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            },
        );
        let out1 = session.poll(&mut wb, t0 + Duration::from_millis(16));
        assert!(out1.board_dirty, "first event arrival must repaint board");
        assert!(out1.chrome_dirty);
        session.clear_board_dirty();
        session.clear_chrome_dirty();

        // Push events 2, 3, 4 while Pinned(0) -> NO board repaint, chrome-only dirty!
        for iter in 1..=3 {
            push_synthetic_event(
                &handle,
                RouteEvent::IterationStarted {
                    iteration: iter,
                    conflicting_nets: 0,
                    unrouted_nets: 0,
                },
            );
            let out = session.poll(&mut wb, t0 + Duration::from_millis(50 * u64::from(iter)));
            assert!(
                !out.board_dirty,
                "Pinned mode must suppress board repaint on background watermark ticks"
            );
            assert!(
                out.chrome_dirty,
                "toolbar/timeline counter must still repaint"
            );
            assert!(!session.board_dirty());
            assert!(session.chrome_dirty());
            session.clear_chrome_dirty();
        }

        // Pin at frame 2, then push event 5 to trigger rolling-window compaction (evicting >= 1).
        wb.scrub_mode = ScrubMode::Pinned(2);
        push_synthetic_event(
            &handle,
            RouteEvent::IterationStarted {
                iteration: 4,
                conflicting_nets: 0,
                unrouted_nets: 0,
            },
        );
        let out_compact = session.poll(&mut wb, t0 + Duration::from_millis(300));
        assert!(
            out_compact.delta_evicted > 0,
            "expected compaction eviction when exceeding max_events=4"
        );
        assert_eq!(
            wb.scrub_mode,
            ScrubMode::Pinned(2usize.saturating_sub(out_compact.delta_evicted)),
            "Pinned index must adjust by delta_evicted on compaction"
        );
        assert!(
            out_compact.board_dirty,
            "compaction must mark board_dirty to refresh under new evicted_count"
        );
        assert!(session.board_dirty());

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn follow_live_marks_board_dirty_and_session_next_deadline_anchors_to_last_poll() {
        let controller = RunController::new();
        let mut wb = test_workbench(EngineMode::GridRouter);
        let board = Arc::clone(wb.board.as_ref().unwrap());
        let handle = controller
            .start_run_with_limits(board, EngineMode::KiCadReference, TimelineLimits::DESKTOP)
            .expect("start synthetic handle");
        wait_for_terminal(&handle);

        let mut session = RoutingSession::new();
        let t0 = Instant::now();
        session.attach_run(handle.clone(), &mut wb, t0);
        session.clear_board_dirty();
        session.clear_chrome_dirty();

        // In FollowLive, every new event marks both board_dirty and chrome_dirty.
        push_synthetic_event(
            &handle,
            RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            },
        );
        let out = session.poll(&mut wb, t0 + Duration::from_millis(20));
        assert!(out.board_dirty);
        assert!(out.chrome_dirty);

        // Next deadline anchors to last_poll_at (t0 + 20ms) rather than drifting on input events.
        let dl_inline = session.next_deadline(
            t0 + Duration::from_millis(50),
            &RunStatus::Running,
            ScrubMode::FollowLive,
            true,
        );
        assert_eq!(dl_inline, Some(t0 + Duration::from_millis(120)));

        // If now is already past last_poll_at + interval, deadline clamps to now for immediate poll.
        let dl_overdue = session.next_deadline(
            t0 + Duration::from_millis(200),
            &RunStatus::Running,
            ScrubMode::FollowLive,
            true,
        );
        assert_eq!(dl_overdue, Some(t0 + Duration::from_millis(200)));

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn terminal_status_error_surfaces_banner_and_compaction_invalidates_snapshot_cache() {
        let controller = RunController::new();
        let mut wb = test_workbench(EngineMode::GridRouter);
        let board = Arc::clone(wb.board.as_ref().unwrap());
        let handle = controller
            .start_run_with_limits(
                board,
                EngineMode::KiCadReference,
                TimelineLimits { max_events: 4 },
            )
            .expect("start synthetic handle");
        wait_for_terminal(&handle);

        // Seed status as Running so we can observe an active -> Error transition.
        *handle.status.lock().unwrap() = RunStatus::Running;
        for iter in 1..=4 {
            push_synthetic_event(
                &handle,
                RouteEvent::IterationStarted {
                    iteration: iter,
                    conflicting_nets: 0,
                    unrouted_nets: 0,
                },
            );
        }

        let mut session = RoutingSession::new();
        let t0 = Instant::now();
        session.attach_run(handle.clone(), &mut wb, t0);
        let before = session.resolve_frame(ScrubMode::Pinned(2));
        assert!(!before.cache_hit);
        assert_eq!(before.key.unwrap().evicted_count, 0);

        // Trigger compaction and transition to Error.
        push_synthetic_event(
            &handle,
            RouteEvent::IterationStarted {
                iteration: 5,
                conflicting_nets: 0,
                unrouted_nets: 0,
            },
        );
        *handle.status.lock().unwrap() = RunStatus::Error("synthetic router failure".into());

        let outcome = session.poll(&mut wb, t0 + Duration::from_millis(100));
        assert!(outcome.reached_terminal);
        assert!(outcome.delta_evicted > 0);
        assert!(outcome.chrome_dirty);
        assert_eq!(wb.error_banner.as_deref(), Some("synthetic router failure"));

        // Resolving after compaction must miss the old evicted_count=0 cache entry.
        let after = session.resolve_frame(wb.scrub_mode);
        assert!(!after.cache_hit);
        assert!(after.key.unwrap().evicted_count > 0);

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }
}
