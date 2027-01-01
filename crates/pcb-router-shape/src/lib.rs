//! Gridless shape-based continuous octilinear PCB routing engine (`pcb-router-shape`).
//!
//! Built on **Hybrid C2** (ADR-0015):
//! - ADR-0013 Tier 1 spatial indices (`pcb_core::spatial::AabbTree` for immutable board
//!   geometry and a `3 mm` `CoarseBinGrid` behind `DynamicSpatialIndex` for dynamic
//!   copper).
//! - Exact integer `Nm(i64)` octilinear obstacle inflation (`OctEnvelope` and per-edge
//!   polygonal offset synthesis for non-rectangular outlines, cutouts, and concave
//!   **Keepouts**).
//! - Strict zero-slack (`actual >= required`) `pcb_core::distance` narrowphase legality
//!   verification across pads, **Keepouts**, **Signed Board Margin**, **Drill Overlap**,
//!   via-in-pad gating, and locked seeded copper.
//! - Hybrid C2 continuous strictly-octilinear A\* search, sparse obstacle-derived escape
//!   rails, static-triggered **Neckdown** escapes, and stateless `Send + Sync`
//!   [`ShapeRouter`].

#![warn(missing_docs)]

mod astar;
#[doc(hidden)]
pub mod bench_support;
mod congestion;
mod engine;
mod escape;
mod inflation;
mod narrowphase;
mod post_opt;
mod pour_penalties;
mod rails;
mod spatial;

pub use engine::{ShapeConfig, ShapeRouter};
