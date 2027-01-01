//! Frontend-agnostic, clock-injected routing session manager.
//!
//! Coordinates [`RunHandle`] Acquire/Release watermark polling,
//! `(run_id, evicted_count, frame_index)` `Arc<FrameSnapshot>` memoization, rolling-window
//! compaction eviction adjustments, two-flag `board_dirty`/`chrome_dirty` pacing, and
//! transport-aware polling deadlines.

use std::sync::Arc;
use std::time::{Duration, Instant};

use pcb_core::RoutePhase;
use pcb_trace::{EventMeta, FrameSnapshot};

use crate::platform::RunHandle;
use crate::state::{RunStatus, ScrubMode};

/// Local (`SharedMemory` / `TempFile` / desktop) live-routing poll cadence (~60 Hz).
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
    /// Owned frame snapshot to pass to the frontend renderer.
    pub snapshot: Option<Arc<FrameSnapshot>>,
    /// Event metadata for the timeline bar, if available.
    pub meta: Option<EventMeta>,
    /// `true` when served directly from the memoized snapshot cache without locking `TimelineStore`.
    pub cache_hit: bool,
}

/// Initial watermark snapshot returned by [`RoutingSession::attach_run`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AttachOutcome {
    /// Initial lifecycle status of the attached run.
    pub status: RunStatus,
    /// Latest active phase already recorded on the handle, if any.
    pub current_phase: Option<RoutePhase>,
    /// Initial elapsed wall-clock duration.
    pub elapsed: Duration,
    /// Number of retained events currently visible in the window.
    pub total_events: usize,
    /// Cumulative evicted event count at attach time.
    pub evicted_count: usize,
}

/// Dirty-state transitions and sampled watermark returned by [`RoutingSession::poll`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PollOutcome {
    /// Board canvas pixels need to be re-rendered.
    pub board_dirty: bool,
    /// Chrome / toolbar / timeline bar needs to be repainted.
    pub chrome_dirty: bool,
    /// The active run transitioned from an active status to a terminal state
    /// (`Finished`, `Cancelled`, `Error`).
    pub reached_terminal: bool,
    /// The run's [`RunStatus`] changed on this poll.
    pub status_changed: bool,
    /// Number of newly evicted events applied to `ScrubMode::Pinned` on this poll.
    pub delta_evicted: usize,
    /// Number of retained events in the rolling window after this poll.
    pub total_events: usize,
    /// Cumulative number of evicted events after this poll.
    pub evicted_count: usize,
    /// Current lifecycle status of the active run.
    pub status: RunStatus,
    /// Most recent active [`RoutePhase`] emitted by this run.
    pub current_phase: Option<RoutePhase>,
    /// Current elapsed wall-clock duration (frozen once terminal).
    pub elapsed: Duration,
}

/// Compute the active polling interval for the given run status, scrub mode, and transport.
///
/// - Idle (`!status.is_active()`): `None` (`0%` idle CPU).
/// - `Pinned` or `Stopping`: `250 ms` (4 Hz chrome-only poll).
/// - `Running` + `FollowLive` + `Inline` (SSH / non-SHM `tmux`): `100 ms` (10 Hz).
/// - `Running` + `FollowLive` + local (`SharedMemory` / `TempFile` / desktop): `16 ms` (~60 Hz).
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

struct RunWatermark {
    events: usize,
    evicted: usize,
    status: RunStatus,
    phase: Option<RoutePhase>,
    elapsed: Duration,
    elapsed_bucket: u64,
}

impl RunWatermark {
    fn sample(handle: &RunHandle) -> Self {
        // Read event_count (Acquire) before evicted_count (Acquire) to pair with WorkerObserver's
        // Release stores (evicted_count then event_count).
        let events = handle.event_count();
        let evicted = handle.evicted_count();
        let status = handle.status();
        let phase = handle.current_phase();
        let elapsed = handle.elapsed();
        let elapsed_bucket = (elapsed.as_millis() as u64) / ELAPSED_BUCKET_MS;
        Self {
            events,
            evicted,
            status,
            phase,
            elapsed,
            elapsed_bucket,
        }
    }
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

    /// Attach a newly started background [`RunHandle`], resetting snapshot cache and returning
    /// the initial watermark snapshot.
    pub fn attach_run(&mut self, handle: RunHandle, now: Instant) -> AttachOutcome {
        let wm = RunWatermark::sample(&handle);

        self.active_run = Some(handle);
        self.cached_snapshot = None;
        self.last_seen_events = wm.events;
        self.last_seen_evicted = wm.evicted;
        self.last_seen_status = wm.status.clone();
        self.last_seen_phase = wm.phase;
        self.last_elapsed_bucket = wm.elapsed_bucket;
        self.last_poll_at = Some(now);
        self.board_dirty = true;
        self.chrome_dirty = true;

        AttachOutcome {
            status: wm.status,
            current_phase: wm.phase,
            elapsed: wm.elapsed,
            total_events: wm.events,
            evicted_count: wm.evicted,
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

    /// Return the last sampled retained event count.
    #[must_use]
    pub const fn last_seen_events(&self) -> usize {
        self.last_seen_events
    }

    /// Return the last sampled cumulative evicted event count.
    #[must_use]
    pub const fn last_seen_evicted(&self) -> usize {
        self.last_seen_evicted
    }

    /// Return the last sampled [`RunStatus`].
    #[must_use]
    pub const fn last_seen_status(&self) -> &RunStatus {
        &self.last_seen_status
    }

    /// Return the last sampled [`RoutePhase`], if any.
    #[must_use]
    pub const fn last_seen_phase(&self) -> Option<RoutePhase> {
        self.last_seen_phase
    }

    /// Returns `true` when the board canvas needs a render pass.
    #[must_use]
    pub const fn board_dirty(&self) -> bool {
        self.board_dirty
    }

    /// Returns `true` when chrome / toolbar / timeline UI needs repainting.
    #[must_use]
    pub const fn chrome_dirty(&self) -> bool {
        self.chrome_dirty
    }

    /// Mark the board canvas dirty.
    pub fn mark_board_dirty(&mut self) {
        self.board_dirty = true;
    }

    /// Mark chrome dirty.
    pub fn mark_chrome_dirty(&mut self) {
        self.chrome_dirty = true;
    }

    /// Clear `board_dirty` after rendering completes.
    pub fn clear_board_dirty(&mut self) {
        self.board_dirty = false;
    }

    /// Clear `chrome_dirty` after chrome repainting completes.
    pub fn clear_chrome_dirty(&mut self) {
        self.chrome_dirty = false;
    }

    /// Poll the attached [`RunHandle`]'s lock-free watermark and status without locking
    /// [`pcb_trace::TimelineStore`].
    ///
    /// Adjusts `ScrubMode::Pinned` on rolling-window compaction and suppresses board repaints
    /// on background watermark ticks while `Pinned` (repainting only on `FollowLive`, first
    /// event arrival, or compaction).
    pub fn poll(&mut self, scrub_mode: &mut ScrubMode, now: Instant) -> PollOutcome {
        let Some(handle) = self.active_run.as_ref() else {
            return PollOutcome::default();
        };

        let wm = RunWatermark::sample(handle);

        let delta_evicted = wm.evicted.saturating_sub(self.last_seen_evicted);
        if delta_evicted > 0 {
            scrub_mode.adjust_for_eviction(delta_evicted);
        }

        let events_changed = wm.events != self.last_seen_events || delta_evicted > 0;
        let first_event_arrived = self.last_seen_events == 0 && wm.events > 0;
        let board_dirty =
            delta_evicted > 0 || first_event_arrived || (scrub_mode.is_live() && events_changed);

        let reached_terminal = self.last_seen_status.is_active() && !wm.status.is_active();
        let status_changed = wm.status != self.last_seen_status;
        let phase_changed = wm.phase != self.last_seen_phase;
        let elapsed_changed = wm.elapsed_bucket != self.last_elapsed_bucket || reached_terminal;
        let chrome_dirty = events_changed || status_changed || phase_changed || elapsed_changed;

        self.last_seen_events = wm.events;
        self.last_seen_evicted = wm.evicted;
        self.last_seen_status = wm.status.clone();
        self.last_seen_phase = wm.phase;
        self.last_elapsed_bucket = wm.elapsed_bucket;
        self.last_poll_at = Some(now);

        self.board_dirty |= board_dirty;
        self.chrome_dirty |= chrome_dirty;

        PollOutcome {
            board_dirty,
            chrome_dirty,
            reached_terminal,
            status_changed,
            delta_evicted,
            total_events: wm.events,
            evicted_count: wm.evicted,
            status: wm.status,
            current_phase: wm.phase,
            elapsed: wm.elapsed,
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

    /// Compute the next wakeup deadline using the injected clock `now`.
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

    use super::*;
    use crate::platform::{RunController, SHUTDOWN_WAIT_LIMIT};
    use crate::state::EngineMode;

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
        let session = RoutingSession::new();
        let t0 = Instant::now();

        assert_eq!(
            session.next_deadline(t0, &RunStatus::Idle, ScrubMode::FollowLive, false),
            None
        );
        assert_eq!(
            session.next_deadline(t0, &RunStatus::Finished, ScrubMode::FollowLive, true),
            None
        );
        assert_eq!(
            session.next_deadline(t0, &RunStatus::Cancelled, ScrubMode::Pinned(0), false),
            None
        );
        assert_eq!(
            session.next_deadline(
                t0,
                &RunStatus::Error("x".into()),
                ScrubMode::FollowLive,
                false
            ),
            None
        );

        assert_eq!(
            session.next_deadline(t0, &RunStatus::Running, ScrubMode::FollowLive, false),
            Some(t0 + Duration::from_millis(16))
        );
        assert_eq!(
            session.next_deadline(t0, &RunStatus::Running, ScrubMode::FollowLive, true),
            Some(t0 + Duration::from_millis(100))
        );
        assert_eq!(
            session.next_deadline(t0, &RunStatus::Running, ScrubMode::Pinned(3), false),
            Some(t0 + Duration::from_millis(250))
        );
        assert_eq!(
            session.next_deadline(t0, &RunStatus::Running, ScrubMode::Pinned(3), true),
            Some(t0 + Duration::from_millis(250))
        );
        assert_eq!(
            session.next_deadline(t0, &RunStatus::Stopping, ScrubMode::FollowLive, false),
            Some(t0 + Duration::from_millis(250))
        );
        assert_eq!(
            session.next_deadline(t0, &RunStatus::Stopping, ScrubMode::FollowLive, true),
            Some(t0 + Duration::from_millis(250))
        );
    }

    #[test]
    fn snapshot_memoization_never_memoizes_empty_frame_zero_and_hits_cache_without_locking() {
        let controller = RunController::new();
        let board = tiny_board();
        let handle = controller
            .start_run_with_limits(
                Arc::clone(&board),
                EngineMode::GridRouter,
                TimelineLimits::DESKTOP,
            )
            .expect("start run");
        wait_for_terminal(&handle);

        let mut session = RoutingSession::new();
        let t0 = Instant::now();

        let empty_handle = controller
            .start_run_with_limits(board, EngineMode::KiCadReference, TimelineLimits::DESKTOP)
            .expect("start zero-event run");
        wait_for_terminal(&empty_handle);
        assert_eq!(empty_handle.event_count(), 0);

        session.attach_run(empty_handle, t0);
        let empty_resolved = session.resolve_frame(ScrubMode::FollowLive);
        assert!(empty_resolved.snapshot.is_none());
        assert!(empty_resolved.key.is_none());
        assert!(!empty_resolved.cache_hit);
        assert_eq!(
            session.cached_key(),
            None,
            "empty frame 0 must never be memoized"
        );

        let total = handle.event_count();
        assert!(total >= 2, "expected multiple events, got {total}");
        session.attach_run(handle.clone(), t0);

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

        // Hold an exclusive write lock on TimelineStore to prove the cache hit does NOT lock it.
        let _write_guard = handle.store.write().unwrap();
        let second = session.resolve_frame(ScrubMode::Pinned(0));
        assert!(second.cache_hit);
        assert!(Arc::ptr_eq(
            first.snapshot.as_ref().unwrap(),
            second.snapshot.as_ref().unwrap()
        ));
        drop(_write_guard);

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
        let board = tiny_board();
        let handle = controller
            .start_run_with_limits(
                board,
                EngineMode::KiCadReference,
                TimelineLimits { max_events: 4 },
            )
            .expect("start synthetic handle");
        wait_for_terminal(&handle);

        let mut session = RoutingSession::new();
        let t0 = Instant::now();
        session.attach_run(handle.clone(), t0);
        session.clear_board_dirty();
        session.clear_chrome_dirty();

        let mut scrub = ScrubMode::Pinned(0);
        push_synthetic_event(
            &handle,
            RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            },
        );
        let out1 = session.poll(&mut scrub, t0 + Duration::from_millis(16));
        assert!(out1.board_dirty, "first event arrival must repaint board");
        assert!(out1.chrome_dirty);
        session.clear_board_dirty();
        session.clear_chrome_dirty();

        for iter in 1..=3 {
            push_synthetic_event(
                &handle,
                RouteEvent::IterationStarted {
                    iteration: iter,
                    conflicting_nets: 0,
                    unrouted_nets: 0,
                },
            );
            let out = session.poll(&mut scrub, t0 + Duration::from_millis(50 * u64::from(iter)));
            assert!(!out.board_dirty);
            assert!(out.chrome_dirty);
            assert!(!session.board_dirty());
            assert!(session.chrome_dirty());
            session.clear_chrome_dirty();
        }

        scrub = ScrubMode::Pinned(2);
        push_synthetic_event(
            &handle,
            RouteEvent::IterationStarted {
                iteration: 4,
                conflicting_nets: 0,
                unrouted_nets: 0,
            },
        );
        let out_compact = session.poll(&mut scrub, t0 + Duration::from_millis(300));
        assert!(out_compact.delta_evicted > 0);
        assert_eq!(
            scrub,
            ScrubMode::Pinned(2usize.saturating_sub(out_compact.delta_evicted))
        );
        assert!(out_compact.board_dirty);
        assert!(session.board_dirty());

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }

    #[test]
    fn follow_live_marks_board_dirty_and_next_deadline_anchors_to_last_poll() {
        let controller = RunController::new();
        let board = tiny_board();
        let handle = controller
            .start_run_with_limits(board, EngineMode::KiCadReference, TimelineLimits::DESKTOP)
            .expect("start synthetic handle");
        wait_for_terminal(&handle);

        let mut session = RoutingSession::new();
        let t0 = Instant::now();
        session.attach_run(handle.clone(), t0);
        session.clear_board_dirty();
        session.clear_chrome_dirty();

        let mut scrub = ScrubMode::FollowLive;
        push_synthetic_event(
            &handle,
            RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            },
        );
        let out = session.poll(&mut scrub, t0 + Duration::from_millis(20));
        assert!(out.board_dirty);
        assert!(out.chrome_dirty);
        assert_eq!(out.total_events, 1);

        let dl_inline = session.next_deadline(
            t0 + Duration::from_millis(50),
            &RunStatus::Running,
            ScrubMode::FollowLive,
            true,
        );
        assert_eq!(dl_inline, Some(t0 + Duration::from_millis(120)));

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
    fn terminal_status_error_and_compaction_invalidate_snapshot_cache() {
        let controller = RunController::new();
        let board = tiny_board();
        let handle = controller
            .start_run_with_limits(
                board,
                EngineMode::KiCadReference,
                TimelineLimits { max_events: 4 },
            )
            .expect("start synthetic handle");
        wait_for_terminal(&handle);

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
        session.attach_run(handle.clone(), t0);
        let before = session.resolve_frame(ScrubMode::Pinned(2));
        assert!(!before.cache_hit);

        // Trigger compaction and terminal Error status.
        push_synthetic_event(
            &handle,
            RouteEvent::IterationStarted {
                iteration: 5,
                conflicting_nets: 0,
                unrouted_nets: 0,
            },
        );
        *handle.status.lock().unwrap() = RunStatus::Error("router failed".into());

        let mut scrub = ScrubMode::Pinned(2);
        let out = session.poll(&mut scrub, t0 + Duration::from_millis(50));
        assert!(out.reached_terminal);
        assert!(out.status_changed);
        assert_eq!(out.status, RunStatus::Error("router failed".into()));
        assert!(out.delta_evicted > 0);

        let after = session.resolve_frame(scrub);
        assert!(
            !after.cache_hit,
            "compaction must invalidate memoized snapshot key"
        );
        assert_ne!(before.key, after.key);

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }
}
