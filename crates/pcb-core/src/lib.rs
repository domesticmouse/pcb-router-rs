//! Core PCB domain model, exact integer geometry, distance queries, and router traits.

#![warn(missing_docs)]

/// Board representation, stackup layers, pads, keepouts, design rules, and validation.
pub mod board;
/// Canonical KiCad-inspired copper stackup layer color palette.
pub mod color;
/// Canonical single-net **Electrical Contact** engine, disjoint-set union (`UnionFind`),
/// and minimum spanning tree (`Prim`) graph primitives.
pub mod connectivity;
/// Shared **Differential Pair** corridor geometry, exact integer octilinear dual-track expansion,
/// multi-pad clustering, and parallel coupled-run matching kernel (ADR 0025, ADR 0026, ADR 0027).
pub mod diff_pair;
pub mod distance;
/// 2D integer geometry primitives (`Point`, `Rect`, `Segment`, `Polygon`).
pub mod geom;
/// Strongly typed board identifiers (`LayerId`, `NetId`, `PadId`).
pub mod ids;
/// Shared pairwise geometric legality predicates and `O(1)` net-clearance index.
pub mod legality;
/// Shared pure **Effective Net Length** calculation (with pad/via chord clipping and **Via Transition Height**).
pub mod length;
/// Opt-in routing observation events and cooperative cancellation traits.
pub mod observe;
/// Analytic shape polygonization and safe coordinate bounds for integer polygon engines.
pub mod polygonize;
/// Common [`Router`] trait and error type implemented by routing engines.
pub mod router;
/// Shared [`RouteSeed`], [`FilledPolygon`], and pour-aware routing helpers.
pub mod seed;
/// Routed copper output types (`Track`, `Via`, `FilledZone`, `RoutingSolution`) and debug overlays.
pub mod solution;
pub mod spatial;
/// Zero-dependency monotonic telemetry timer for native and `wasm32` targets.
pub mod time;
/// Canonical fixed-point nanometer length unit ([`Nm`]).
pub mod units;

pub use board::{
    Board, BoardBuilder, BoardValidationError, CopperGraphic, CopperGraphicShape, DesignRules,
    DiffPair, DiffPairGapRule, DiffPairUncoupledRule, DrillShape, IslandRemoval, Keepout,
    KeepoutRestrictions, Layer, LayerRole, LayerSet, LengthRule, MeanderCornerStyle,
    MeanderProfile, Net, Pad, PadConnection, PadIdentity, PadMaskSides, PadProperty, PadShape,
    RuleSeverity, SkewRule, SkewScope, TuningSettings, ViaInPadPolicy, ViaProtection, ZoneOutline,
};
pub use color::{
    LAYER_COLOR_BOTTOM, LAYER_COLOR_INNER, LAYER_COLOR_TOP, LAYER_COLOR_UNKNOWN, layer_color,
    stackup_layer_color,
};
pub use connectivity::{
    CONTACT_EPS_NM, NetConnectivityGraph, UnionFind, build_net_connectivity, ordered_routable_nets,
    pad_connectivity_bbox, pad_touches_pad, pad_touches_track, pad_touches_via,
    pad_touches_zone_poly, prim_mst_edges, prim_mst_order, track_connectivity_bbox,
    track_touches_track, track_touches_via, track_touches_zone_poly, via_connectivity_bbox,
    via_touches_via, via_touches_zone_poly,
};
pub use geom::{Point, Polygon, Rect, Segment, is_octilinear};
pub use ids::{DiffPairId, LayerId, NetId, PadId};
pub use observe::{RouteEvent, RouteObserver, RoutePhase};
pub use router::{PlaneTrunk, RouteError, RouteSeed, Router, SeededRouter};
pub use seed::{
    IndexedPlaneTrunk, IndexedTrack, IndexedVia, PourZonePenaltyKind, SeededComponent,
    build_net_components, case3_layer_prefer_horiz, pad_contacts_filled_polygon,
    penalized_pour_zone_flags, pour_zone_penalty_kinds, resolve_layer_index,
    resolve_via_span_indices, track_contacts_filled_polygon, via_contacts_filled_polygon,
};
pub use solution::{
    DebugLayer, DebugOverlay, DebugPrimitive, FilledPolygon, FilledZone, FilledZoneKind,
    PhaseTiming, RouteOutput, RouteStats, RoutingSolution, Track, Via, ViaKind,
};
pub use units::{Nm, ceil_half_i64};
