//! Thin `pcb-tui` adapter over [`pcb_workbench::session::RoutingSession`].
//!
//! Bridges value-returning session updates into [`WorkbenchState`] (including error-banner
//! layout recomputation).

use std::sync::Arc;
use std::time::Instant;

use pcb_trace::FrameSnapshot;
use pcb_workbench::platform::RunHandle;
pub use pcb_workbench::session::{
    ELAPSED_BUCKET_MS, INLINE_LIVE_POLL_INTERVAL, LOCAL_LIVE_POLL_INTERVAL, PINNED_POLL_INTERVAL,
    PollOutcome, ResolvedFrame, SnapshotKey, poll_interval,
};
use pcb_workbench::state::{RunStatus, ScrubMode};

use crate::workbench::WorkbenchState;

/// Thin `pcb-tui` wrapper around [`pcb_workbench::session::RoutingSession`].
#[derive(Default)]
pub struct RoutingSession {
    inner: pcb_workbench::session::RoutingSession,
}

impl RoutingSession {
    /// Create a fresh session with both dirty flags set for the initial render.
    #[must_use]
    pub fn new() -> Self {
        Self {
            inner: pcb_workbench::session::RoutingSession::new(),
        }
    }

    /// Store the current board's pre-existing `KiCadReference` snapshot.
    pub fn set_reference_frame(&mut self, frame: Option<Arc<FrameSnapshot>>) {
        self.inner.set_reference_frame(frame);
    }

    /// Return the current board's `KiCadReference` snapshot, if loaded.
    #[must_use]
    pub fn reference_frame(&self) -> Option<Arc<FrameSnapshot>> {
        self.inner.reference_frame()
    }

    /// Attach a newly started background [`RunHandle`], syncing initial watermark state into
    /// `workbench`.
    pub fn attach_run(&mut self, handle: RunHandle, workbench: &mut WorkbenchState, now: Instant) {
        let initial = self.inner.attach_run(handle, now);

        workbench.scrub_mode = ScrubMode::FollowLive;
        workbench.status = initial.status;
        workbench.current_phase = initial.current_phase;
        workbench.elapsed = initial.elapsed;
        workbench.total_events = initial.total_events;
        workbench.current_event_label = None;
        if workbench.error_banner.take().is_some() {
            workbench.recompute_layout();
        }
    }

    /// Detach any active routing run and clear the memoized snapshot cache.
    pub fn clear_run(&mut self) {
        self.inner.clear_run();
    }

    /// Borrow the currently attached [`RunHandle`], if any.
    #[must_use]
    pub fn active_run(&self) -> Option<&RunHandle> {
        self.inner.active_run()
    }

    /// Returns `true` when the board canvas needs a `BoardRenderer::render` pass.
    #[must_use]
    pub const fn board_dirty(&self) -> bool {
        self.inner.board_dirty()
    }

    /// Returns `true` when `TextLayer` chrome needs repainting.
    #[must_use]
    pub const fn chrome_dirty(&self) -> bool {
        self.inner.chrome_dirty()
    }

    /// Mark the board canvas dirty.
    pub fn mark_board_dirty(&mut self) {
        self.inner.mark_board_dirty();
    }

    /// Mark `TextLayer` chrome dirty.
    pub fn mark_chrome_dirty(&mut self) {
        self.inner.mark_chrome_dirty();
    }

    /// Clear `board_dirty` after `BoardRenderer::render` + `App::present` succeeds.
    pub fn clear_board_dirty(&mut self) {
        self.inner.clear_board_dirty();
    }

    /// Clear `chrome_dirty` after `WorkbenchState::paint_chrome` runs.
    pub fn clear_chrome_dirty(&mut self) {
        self.inner.clear_chrome_dirty();
    }

    /// Poll the attached [`RunHandle`] lock-free and sync watermark/error-banner updates into
    /// `workbench`.
    pub fn poll(&mut self, workbench: &mut WorkbenchState, now: Instant) -> PollOutcome {
        if !workbench.mode.is_routed() {
            return PollOutcome::default();
        }

        let mut outcome = self.inner.poll(&mut workbench.scrub_mode, now);

        if outcome.status_changed {
            if let RunStatus::Error(msg) = &outcome.status {
                let prev_rect = workbench.layout.board_rect;
                workbench.error_banner = Some(msg.clone());
                workbench.recompute_layout();
                if workbench.layout.board_rect != prev_rect {
                    outcome.board_dirty = true;
                    self.inner.mark_board_dirty();
                }
            }
            workbench.status = outcome.status.clone();
        }
        workbench.current_phase = outcome.current_phase;
        workbench.elapsed = outcome.elapsed;
        workbench.total_events = outcome.total_events;

        outcome
    }

    /// Resolve the frame snapshot for the current mode and `scrub_mode`.
    pub fn resolve_frame(&mut self, scrub_mode: ScrubMode) -> ResolvedFrame {
        self.inner.resolve_frame(scrub_mode)
    }

    /// Compute the next `App::next(deadline)` wakeup instant using the injected clock `now`.
    #[must_use]
    pub fn next_deadline(
        &self,
        now: Instant,
        status: &RunStatus,
        scrub_mode: ScrubMode,
        is_inline: bool,
    ) -> Option<Instant> {
        self.inner.next_deadline(now, status, scrub_mode, is_inline)
    }
}

#[cfg(test)]
mod tests {
    use std::thread;
    use std::time::Duration;

    use pcb_core::{Board, LayerId, Nm, Point, Rect};
    use pcb_trace::TimelineLimits;
    use pcb_workbench::platform::{RunController, SHUTDOWN_WAIT_LIMIT};
    use pcb_workbench::state::EngineMode;
    use tgk::{CellSize, GridSize};

    use super::*;

    fn tiny_board() -> Arc<Board> {
        let mut b = Board::builder("session_adapter_test", Rect::from_mm(0.0, 0.0, 12.0, 8.0));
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

    #[test]
    fn adapter_surfaces_terminal_error_banner_and_recomputes_layout() {
        let controller = RunController::new();
        let mut wb = WorkbenchState::new(
            GridSize::new(120, 30),
            CellSize::new(8, 16),
            EngineMode::GridRouter,
            Vec::new(),
            false,
            None,
        );
        let board = tiny_board();
        let _ = wb.apply_board_load(
            crate::workbench::BoardSource::Fixture("session_adapter_test".into()),
            Ok(Arc::clone(&board)),
        );

        let handle = controller
            .start_run_with_limits(board, EngineMode::KiCadReference, TimelineLimits::DESKTOP)
            .expect("start synthetic handle");
        let deadline = Instant::now() + Duration::from_secs(5);
        while handle.status().is_active() {
            assert!(Instant::now() < deadline);
            thread::sleep(Duration::from_millis(5));
        }

        *handle.status.lock().unwrap() = RunStatus::Running;
        let mut session = RoutingSession::new();
        let t0 = Instant::now();
        session.attach_run(handle.clone(), &mut wb, t0);
        session.clear_board_dirty();
        session.clear_chrome_dirty();

        let prev_rect = wb.layout.board_rect;
        *handle.status.lock().unwrap() = RunStatus::Error("router boom".into());
        let outcome = session.poll(&mut wb, t0 + Duration::from_millis(20));

        assert!(outcome.reached_terminal);
        assert_eq!(wb.error_banner.as_deref(), Some("router boom"));
        assert_eq!(wb.status, RunStatus::Error("router boom".into()));
        assert_ne!(wb.layout.board_rect, prev_rect);
        assert!(outcome.board_dirty);
        assert!(session.board_dirty());

        assert!(controller.shutdown(SHUTDOWN_WAIT_LIMIT));
    }
}
