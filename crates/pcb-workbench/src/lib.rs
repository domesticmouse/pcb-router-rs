//! Shared frontend-agnostic PCB workbench state, camera math, dark-theme palette,
//! routing dispatch, fixture/file loaders, background routing worker, and session state.
//!
//! Used by `pcb-ui` (GPUI desktop), `pcb-tui` (terminal workbench), and `pcb-wasm` (browser
//! worker with `default-features = false`).

#![warn(missing_docs)]

use pcb_core::{Board, RouteError, RouteObserver, RouteOutput, RoutePhase, RoutingSolution};
use pcb_pour::PourPipeline;
use pcb_router_grid::GridRouter;
use pcb_router_shape::ShapeRouter;
use pcb_trace::{FrameSnapshot, TimelineStore};

use crate::state::EngineMode;

/// Pure-math 2D orthographic camera, world-space AABB culling, and `i128`-safe nanometer-to-mm
/// conversion helpers.
pub mod camera;
/// Shared dark-theme RGB/alpha palette and legibility clamping constants.
pub mod palette;
/// Native fixture/file loading, background board loader, and persistent routing worker controller.
#[cfg(feature = "native")]
pub mod platform;
/// Pure, clock-injected routing session manager (watermark polling and frame memoization).
#[cfg(feature = "native")]
pub mod session;
/// Headless workbench state model (modes, scrubbing, visibility, status, selection).
pub mod state;

/// Build a static reference [`FrameSnapshot`] from a pre-routed [`RoutingSolution`].
#[must_use]
pub fn reference_snapshot(board: &Board, solution: &RoutingSolution) -> FrameSnapshot {
    TimelineStore::from_static_solution(board, solution, RoutePhase::SignalRouting).frame_at(0)
}

/// Execute `PourPipeline::route_observed` for the given [`EngineMode`].
///
/// Returns `Err(RouteError::Cancelled)` for [`EngineMode::KiCadReference`] (which is read-only).
pub fn route_observed(
    mode: EngineMode,
    board: &Board,
    observer: Option<&mut (dyn RouteObserver + '_)>,
) -> Result<RouteOutput, RouteError> {
    match mode {
        EngineMode::GridRouter => {
            let pipeline = PourPipeline::new(GridRouter::default());
            pipeline.route_observed(board, observer)
        }
        EngineMode::ShapeRouter => {
            let pipeline = PourPipeline::new(ShapeRouter::default());
            pipeline.route_observed(board, observer)
        }
        EngineMode::KiCadReference => Err(RouteError::Cancelled),
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, LayerId, Nm, Point, Rect, RouteError};

    use super::*;

    fn tiny_board() -> Board {
        let mut b = Board::builder("dispatch_test", Rect::from_mm(0.0, 0.0, 12.0, 8.0));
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
        b.build()
    }

    #[test]
    fn route_observed_dispatches_grid_shape_and_rejects_reference() {
        let board = tiny_board();
        assert_eq!(
            route_observed(EngineMode::KiCadReference, &board, None).unwrap_err(),
            RouteError::Cancelled
        );
        let grid_out = route_observed(EngineMode::GridRouter, &board, None).unwrap();
        assert!(!grid_out.solution.tracks.is_empty());
        let shape_out = route_observed(EngineMode::ShapeRouter, &board, None).unwrap();
        assert!(!shape_out.solution.tracks.is_empty());
    }
}
