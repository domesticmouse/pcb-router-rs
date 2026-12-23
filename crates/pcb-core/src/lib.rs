pub mod board;
pub mod geom;
pub mod ids;
pub mod router;
pub mod solution;
pub mod units;

pub use board::{
    Board, BoardBuilder, BoardValidationError, DesignRules, Keepout, Layer, LayerSet, Net, Pad,
    PadShape,
};
pub use geom::{Point, Rect, Segment};
pub use ids::{LayerId, NetId, PadId};
pub use router::{RouteError, Router};
pub use solution::{
    DebugLayer, DebugOverlay, DebugPrimitive, RouteOutput, RouteStats, RoutingSolution, Track, Via,
};
pub use units::Nm;
