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

#![warn(missing_docs)]

/// Octilinear obstacle inflation (`OctEnvelope`) and per-edge polygonal offset synthesis.
pub mod inflation;
/// Exact zero-slack `pcb_core::distance` static narrowphase legality checks.
pub mod narrowphase;
/// Static (`AabbTree`) and dynamic (`DynamicSpatialIndex` / `CoarseBinGrid`) spatial indices.
pub mod spatial;

pub use inflation::{
    DIRS8, OctEnvelope, OffsetSide, inflate_polygon_edges, is_octilinear, is_polygon_convex,
    octilinear_distance_nm, octilinear_doglegs, polygon_signed_area_2x,
    polygon_walkaround_vertices,
};
pub use narrowphase::{
    NarrowphaseCounters, StaticBlocker, check_segment_static, check_segment_static_counted,
    check_via_static, check_via_static_counted, has_same_net_tht_pad, is_segment_statically_legal,
    is_via_statically_legal,
};
pub use spatial::{
    CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynTrack, DynTrackId, DynVia, DynViaId,
    DynamicSpatialIndex, LockedZoneEntry, StaticIndex,
};
