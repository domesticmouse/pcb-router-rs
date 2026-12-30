//! Gridless shape-based continuous octilinear PCB routing engine (`pcb-router-shape`).
//!
//! Built on **Hybrid C2** (ADR-0015):
//! - ADR-0013 Tier 1 spatial indices (`pcb_core::spatial::AabbTree` for immutable board
//!   geometry and a `3 mm` [`CoarseBinGrid`] behind [`DynamicSpatialIndex`] for dynamic
//!   copper).
//! - Exact integer `Nm(i64)` octilinear obstacle inflation ([`OctEnvelope`] and per-edge
//!   polygonal offset synthesis for non-rectangular outlines, cutouts, and concave
//!   **Keepouts**).
//! - Strict zero-slack (`actual >= required`) `pcb_core::distance` narrowphase legality
//!   verification across pads, **Keepouts**, **Signed Board Margin**, **Drill Overlap**,
//!   via-in-pad gating, and locked seeded copper.
//! - Hybrid C2 continuous strictly-octilinear A\* ([`run_hybrid_c2_astar`], [`AstarScratch`]),
//!   sparse obstacle-derived [`EscapeRails`], static-triggered **Neckdown** escapes
//!   ([`compute_pad_escapes`]), and stateless `Send + Sync` [`ShapeRouter`].

#![warn(missing_docs)]

/// Hybrid C2 continuous strictly-octilinear A\* search and reusable [`AstarScratch`].
pub mod astar;
#[doc(hidden)]
pub mod bench_support;
/// Decoupled PathFinder negotiated congestion, sparse history map, and exact conflict detection.
pub mod congestion;
/// Stateless `Send + Sync` [`ShapeRouter`] and [`ShapeConfig`].
pub mod engine;
/// Static-triggered, cross-layer width-first stub-only **Neckdown** pad escape solver.
pub mod escape;
/// Octilinear obstacle inflation (`OctEnvelope`) and per-edge polygonal offset synthesis.
pub mod inflation;
/// Exact zero-slack `pcb_core::distance` static narrowphase legality checks.
pub mod narrowphase;
/// Post-PathFinder optimization and geometry cleanup pipeline (local cleanup, via
/// minimization, trace spreading, and canonical emission).
pub mod post_opt;
/// Continuous ADR-0011 pour-aware routing penalties (pour crossing + antipad web).
pub mod pour_penalties;
/// Sparse per-layer obstacle-derived escape rails for Hybrid C2 A\*.
pub mod rails;
/// Static (`AabbTree`) and dynamic (`DynamicSpatialIndex` / `CoarseBinGrid`) spatial indices.
pub mod spatial;

pub use astar::{
    ASTAR_SCRATCH_SOFT_SHRINK_CAP, AstarCounters, AstarEndpoint, AstarFailReason, AstarParams,
    AstarPath, AstarQuery, AstarScratch, DynamicCostHook, DynamicEval, HeapItem, SearchNode,
    StateKey, StrictDynamicEvaluator, TrunkTarget, octilinear_dist_to_rect_nm, run_hybrid_c2_astar,
    run_hybrid_c2_astar_with_trunks, run_hybrid_c2_astar_with_trunks_observed,
};
pub use congestion::{
    CROSSING_BASE_NM, ConflictReport, DynamicConflict, HISTORY_CELL_PITCH_NM, HISTORY_INC_BASE_NM,
    HISTORY_INC_STEP_NM, PathFinderDynamicEvaluator, STAGNATION_NEIGHBOR_RADIUS_NM,
    SparseHistoryMap, VIA_CONFLICT_BASE_NM, detect_dynamic_conflicts,
    find_stagnation_neighbor_nets, history_cell_coord, history_cell_rect, history_increment_nm,
    scale_present_cost, track_track_overlap_span_nm, track_via_overlap_span_nm,
};
pub use engine::{ShapeConfig, ShapeRouter, ShapeRouterConfig};
pub use escape::{PadEscape, PadEscapeSet, compute_necked_fallback, compute_pad_escapes};
pub use inflation::{
    DIRS8, OctEnvelope, OffsetSide, inflate_polygon_edges, is_octilinear, is_polygon_convex,
    octilinear_distance_nm, octilinear_doglegs, polygon_signed_area_2x,
    polygon_walkaround_vertices,
};
pub use narrowphase::{
    NarrowphaseCounters, StaticBlocker, check_segment_static, check_segment_static_counted,
    check_via_static, check_via_static_counted, has_same_net_tht_pad,
    has_same_net_tht_pad_covering_layers, is_segment_statically_legal, is_via_statically_legal,
};
pub use post_opt::{
    NetRouteBundle, PostOptConfig, PostOptContext, PostOptStats, TRACE_SPREAD_MAX_CAP_NM,
    TRACE_SPREAD_MIN_MOVE_NM, VIA_PROMOTION_ASTAR_MAX_POPS, are_collinear_same_direction,
    canonicalize_solution_with_verbatim, normalize_track_endpoints, optimize_net,
};
pub use pour_penalties::{
    DEFAULT_ANTIPAD_WEB_COST_NM, DEFAULT_POUR_CROSS_COST_FACTOR, PourCrossScratch, PourPenalties,
    clip_segment_to_polygon, clip_segment_to_polygon_into,
};
pub use rails::{EscapeRails, LayerRails};
pub use spatial::{
    CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynTrack, DynTrackId, DynVia, DynViaId,
    DynamicSpatialIndex, LockedZoneEntry, MAX_COARSE_BINS, StaticIndex,
};
