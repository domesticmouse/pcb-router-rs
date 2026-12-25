pub mod board;
pub mod distance;
pub mod geom;
pub mod ids;
pub mod router;
pub mod solution;
pub mod spatial;
pub mod units;

pub use board::{
    Board, BoardBuilder, BoardValidationError, DesignRules, Keepout, KeepoutRestrictions, Layer,
    LayerSet, Net, Pad, PadShape, ZoneOutline,
};
pub use geom::{Point, Polygon, Rect, Segment};
pub use ids::{LayerId, NetId, PadId};
pub use router::{RouteError, Router};
pub use solution::{
    DebugLayer, DebugOverlay, DebugPrimitive, FilledZone, FilledZoneKind, RouteOutput, RouteStats,
    RoutingSolution, Track, Via,
};
pub use units::Nm;
