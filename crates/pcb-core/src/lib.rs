//! Core PCB domain model, exact integer geometry, distance queries, and router traits.

#![warn(missing_docs)]

/// Board representation, stackup layers, pads, keepouts, design rules, and validation.
pub mod board;
pub mod distance;
/// 2D integer geometry primitives (`Point`, `Rect`, `Segment`, `Polygon`).
pub mod geom;
/// Strongly typed board identifiers (`LayerId`, `NetId`, `PadId`).
pub mod ids;
/// Common [`Router`] trait and error type implemented by routing engines.
pub mod router;
/// Routed copper output types (`Track`, `Via`, `FilledZone`, `RoutingSolution`) and debug overlays.
pub mod solution;
pub mod spatial;
/// Canonical fixed-point nanometer length unit ([`Nm`]).
pub mod units;

pub use board::{
    Board, BoardBuilder, BoardValidationError, DesignRules, IslandRemoval, Keepout,
    KeepoutRestrictions, Layer, LayerRole, LayerSet, Net, Pad, PadConnection, PadShape,
    ZoneOutline,
};
pub use geom::{Point, Polygon, Rect, Segment};
pub use ids::{LayerId, NetId, PadId};
pub use router::{PlaneTrunk, RouteError, RouteSeed, Router, SeededRouter};
pub use solution::{
    DebugLayer, DebugOverlay, DebugPrimitive, FilledPolygon, FilledZone, FilledZoneKind,
    RouteOutput, RouteStats, RoutingSolution, Track, Via,
};
pub use units::Nm;
