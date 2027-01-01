//! Hybrid C2 continuous strictly-octilinear A\* search engine and reusable [`AstarScratch`]
//! (ADR-0015 / #169, #174, #179).
//!
//! Key invariants validated by `prototype/hybrid-c2` (`d3b0568`):
//! - Exact `Nm(i64)` strictly octilinear segments (`dx == 0 || dy == 0 || dx.abs() == dy.abs()`).
//! - Deterministic `BinaryHeap` tie-breaking: `(min f, max g, min node_idx)`.
//! - Reusable [`AstarScratch`] with `StateKey = (x_nm, y_nm, layer_idx)` and `64_000`-entry
//!   soft high-water shrink cap in [`AstarScratch::clear_for_next_search`].
//! - Complete 2-segment dogleg verification to targets with pre-query `best_g` pruning.
//! - Lattice-aligned coarse/local Steiner steps + sparse obstacle-derived escape rails +
//!   dynamic clearance-hugging walkaround (`OctEnvelope` / per-edge polygonal offsets).
//! - Pluggable [`DynamicCostHook`] so Slice 4 PathFinder negotiated congestion + sparse
//!   history can plug directly into A\* without modifying search logic.

mod evaluator;
mod expand;
mod search;
#[cfg(test)]
mod tests;

pub use self::evaluator::{DynamicCostHook, DynamicEval, StrictDynamicEvaluator};

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::mem::size_of;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{NetId, Nm, Point, Rect, RouteObserver};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::inflation::octilinear_distance_nm;
use crate::narrowphase::NarrowphaseCounters;
use crate::rails::EscapeRails;
use crate::spatial::StaticIndex;

/// Compact A\* state key: `(x_nm, y_nm, layer_idx)` (ADR-0015 / #179).
pub type StateKey = (i64, i64, u8);

/// Soft high-water capacity cap for [`AstarScratch`] buffers after outlier searches
/// (ADR-0015 / #179).
pub const ASTAR_SCRATCH_SOFT_SHRINK_CAP: usize = 64_000;

/// Deterministic priority-queue entry ordered by `(min f, max g, min node_idx)` (ADR-0015 / #179).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct HeapItem {
    /// Total estimated path cost `g + h` in exact `u64` nm-equivalent units.
    pub f: u64,
    /// Exact path cost from source in `u64` nm-equivalent units.
    pub g: u64,
    /// Monotonically assigned index into [`AstarScratch::nodes`].
    pub node_idx: u32,
}

impl Ord for HeapItem {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        // BinaryHeap is a max-heap: invert `f` (min f), keep `g` (max g), invert `node_idx` (min idx).
        other
            .f
            .cmp(&self.f)
            .then_with(|| self.g.cmp(&other.g))
            .then_with(|| other.node_idx.cmp(&self.node_idx))
    }
}

impl PartialOrd for HeapItem {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// A single search tree node stored in [`AstarScratch`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SearchNode {
    /// Exact nanometer position of this node.
    pub pos: Point,
    /// Stackup layer index in `board.layers`.
    pub layer_idx: u8,
    /// Parent node index, or `u32::MAX` for root source nodes.
    pub parent: u32,
    /// Exact `g`-cost from source in nm-equivalent units.
    pub g: u64,
    /// Incoming direction index in `0..8` (`DIRS8`), or `8` for root / via transitions.
    pub dir: u8,
}

/// Reusable A\* search scratch buffers owned by `ShapeEngine` (ADR-0015 / #179).
///
/// Cleared between searches via [`Self::clear_for_next_search`], retaining capacities up to
/// [`ASTAR_SCRATCH_SOFT_SHRINK_CAP`] (`64_000` entries) and shrinking back after outlier
/// searches so a single dense connection does not permanently bloat memory.
#[derive(Clone, Debug, Default)]
pub struct AstarScratch {
    pub(super) open: BinaryHeap<HeapItem>,
    pub(super) nodes: Vec<SearchNode>,
    pub(super) best_g: FxHashMap<StateKey, u64>,
    pub(super) candidates: Vec<(Point, u8, u8)>,
    pub(super) walkaround_points: Vec<(Point, u8)>,
    pub(super) seen_walkaround: FxHashSet<(i64, i64)>,
    pub(super) target_set: FxHashMap<StateKey, usize>,
}

impl AstarScratch {
    /// Create a new empty [`AstarScratch`].
    pub fn new() -> Self {
        Self::default()
    }

    /// Clear all scratch buffers for the next A\* search, applying the
    /// [`ASTAR_SCRATCH_SOFT_SHRINK_CAP`] (`64_000`) soft high-water shrink policy.
    pub fn clear_for_next_search(&mut self) {
        self.open.clear();
        self.nodes.clear();
        self.best_g.clear();
        self.candidates.clear();
        self.walkaround_points.clear();
        self.seen_walkaround.clear();
        self.target_set.clear();

        self.open.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        self.nodes.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        self.best_g.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        self.candidates.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        self.walkaround_points
            .shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        self.seen_walkaround
            .shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        self.target_set.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
    }

    /// Exact allocated heap memory owned by these scratch buffers in bytes, including
    /// 1-byte SwissTable control tags per `FxHashMap` / `FxHashSet` capacity slot.
    pub fn heap_bytes(&self) -> usize {
        self.open.capacity() * size_of::<HeapItem>()
            + self.nodes.capacity() * size_of::<SearchNode>()
            + self.best_g.capacity() * (size_of::<(StateKey, u64)>() + 1)
            + self.candidates.capacity() * size_of::<(Point, u8, u8)>()
            + self.walkaround_points.capacity() * size_of::<(Point, u8)>()
            + self.seen_walkaround.capacity() * (size_of::<(i64, i64)>() + 1)
            + self.target_set.capacity() * (size_of::<(StateKey, usize)>() + 1)
    }

    /// Current capacity of the node arena (exposed for shrink-cap testing).
    #[cfg(test)]
    #[inline]
    pub fn nodes_capacity(&self) -> usize {
        self.nodes.capacity()
    }

    /// Current capacity of the open-set heap (exposed for shrink-cap testing).
    #[cfg(test)]
    #[inline]
    pub fn open_capacity(&self) -> usize {
        self.open.capacity()
    }

    /// Current capacity of the `best_g` state table (exposed for shrink-cap testing).
    #[cfg(test)]
    #[inline]
    pub fn best_g_capacity(&self) -> usize {
        self.best_g.capacity()
    }

    #[inline]
    pub(super) fn push_open(&mut self, item: HeapItem, counters: &mut AstarCounters) {
        self.open.push(item);
        counters.pushes += 1;
    }
}

/// Source or target endpoint for multi-source / multi-target Hybrid C2 A\*.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct AstarEndpoint {
    /// Exact nanometer position of the endpoint.
    pub pos: Point,
    /// Stackup layer index in `board.layers`.
    pub layer_idx: u8,
    /// Caller-defined tag (e.g. index into a pad's escape list).
    pub tag: usize,
}

/// Tunable parameters for a single Hybrid C2 A\* search.
#[derive(Copy, Clone, Debug)]
pub struct AstarParams {
    /// Coarse open-space Steiner lattice pitch in nanometers (default `2.0 mm`).
    pub steiner_pitch_nm: i64,
    /// Local Steiner lattice pitch within `3.0 mm` of target in nanometers (default `0.5 mm`).
    pub local_steiner_pitch_nm: i64,
    /// Exact nm-equivalent cost of placing a **Through-Via** (default `2.25 mm`).
    pub via_cost_nm: u64,
    /// Exact nm-equivalent cost of changing direction (default `0.05 mm`).
    pub bend_cost_nm: u64,
    /// Fractional surcharge (`0.15` = +15%) for moving orthogonal to a layer's preferred
    /// direction on multi-layer boards.
    pub layer_bias_factor: f64,
    /// Fractional soft length surcharge (`2.0` = `+2.0x` => `3x` total) for tracks routed on
    /// `LayerRole::Power` layers when enabled (ADR-0015 / #171).
    pub power_layer_surcharge_factor: f64,
    /// Heuristic inflation weight (`1.15` for weighted A\*, `1.0` for exact A\*).
    pub heuristic_weight: f64,
    /// Maximum A\* node pops before terminating with [`AstarFailReason::PopCap`].
    pub max_pops: u64,
}

/// Immutable per-connection search query inputs for Hybrid C2 A\*.
#[derive(Copy, Clone)]
pub struct AstarQuery<'a> {
    /// Immutable board & locked-copper spatial index.
    pub static_idx: &'a StaticIndex<'a>,
    /// Precomputed per-layer sparse obstacle-derived escape rails.
    pub rails: &'a EscapeRails,
    /// Electrical net being routed.
    pub net: NetId,
    /// Active trace width for this search.
    pub active_w: Nm,
    /// Routable stackup layer indices in order.
    pub routable_layers: &'a [u8],
    /// Per-layer mask indicating `LayerRole::Power` layers.
    pub power_layer_mask: &'a [bool],
    /// Multi-source start endpoints.
    pub sources: &'a [AstarEndpoint],
    /// Multi-target goal endpoints.
    pub targets: &'a [AstarEndpoint],
    /// Tunable search pitches, penalties, heuristic weight, and pop budget.
    pub params: &'a AstarParams,
}

/// Target **Plane Trunk** polygon set for continuous direct same-layer or cross-layer
/// drop-via termination in Hybrid C2 A\* (ADR-0015 / #171).
pub struct TrunkTarget<'a> {
    /// Stackup layer index of this **Plane Trunk**.
    pub layer_idx: u8,
    /// Whether same-layer tracks are permitted to enter this trunk directly (`true` for
    /// `Signal`/`Mixed` layers, or `Power` when `allow_power_layer_tracks == true`).
    pub allow_same_layer_entry: bool,
    /// Combined bounding box of all polygons in `polys` (for admissible A\* heuristic).
    pub bbox: Rect,
    /// Spatially indexed hole-aware filled polygons comprising this trunk.
    pub polys: &'a [IndexedFilledPolygon<'a>],
}

impl TrunkTarget<'_> {
    /// Returns `true` if `p` lies inside any polygon of this trunk (excluding interior holes).
    #[inline]
    pub fn contains_point(&self, p: Point) -> bool {
        if !self.bbox.contains_point(p) {
            return false;
        }
        self.polys.iter().any(|fp| fp.contains_point(p))
    }
}

/// Minimum octilinear distance from `p` to axis-aligned rectangle `r` (`0.0` if inside).
#[inline]
pub fn octilinear_dist_to_rect_nm(p: Point, r: Rect) -> f64 {
    let cx = p.x.0.clamp(r.min.x.0, r.max.x.0);
    let cy = p.y.0.clamp(r.min.y.0, r.max.y.0);
    octilinear_distance_nm(p, Point::nm(cx, cy))
}

/// Always-on search telemetry counters accumulated during A\*.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct AstarCounters {
    /// Total A\* nodes popped from the open set.
    pub pops: u64,
    /// Total A\* nodes pushed onto the open set.
    pub pushes: u64,
    /// Static narrowphase broadphase + distance telemetry.
    pub narrowphase: NarrowphaseCounters,
}

/// Reason a Hybrid C2 A\* search failed to find a path.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AstarFailReason {
    /// Empty source or target set.
    NoEndpoints,
    /// Search exceeded `params.max_pops`.
    PopCap,
    /// Open set exhausted with no legal path.
    Exhausted,
    /// Search was cooperatively cancelled by a [`RouteObserver`].
    Cancelled,
}

/// Successful path returned by [`run_hybrid_c2_astar`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AstarPath {
    /// Ordered `(point, layer_idx)` chain from chosen source to chosen target.
    pub chain: Vec<(Point, u8)>,
    /// Caller `tag` of the chosen source endpoint.
    pub source_tag: usize,
    /// Caller `tag` of the chosen target endpoint.
    pub target_tag: usize,
    /// Synthesized **Through-Via** center positions along `chain` (excluding free THT transitions).
    pub vias: Vec<Point>,
    /// Total exact `g`-cost of the path in nm-equivalent units.
    pub total_cost_nm: u64,
}

/// Run Hybrid C2 continuous strictly-octilinear multi-source/multi-target A\*.
///
/// Reuses `scratch` (clearing and soft-shrinking it on entry) and queries `dynamic_hook`
/// for dynamic copper cost/legality so Slice 3 and Slice 4 share the exact same search core.
pub fn run_hybrid_c2_astar<H: DynamicCostHook>(
    query: &AstarQuery<'_>,
    scratch: &mut AstarScratch,
    dynamic_hook: &mut H,
    counters: &mut AstarCounters,
) -> Result<AstarPath, AstarFailReason> {
    run_hybrid_c2_astar_with_trunks(query, &[], scratch, dynamic_hook, counters)
}

/// Run Hybrid C2 continuous strictly-octilinear multi-source/multi-target A\* with optional
/// continuous [`TrunkTarget`] polygons for direct same-layer or cross-layer drop-via entry
/// (ADR-0015 / #171).
pub fn run_hybrid_c2_astar_with_trunks<H: DynamicCostHook>(
    query: &AstarQuery<'_>,
    trunk_targets: &[TrunkTarget<'_>],
    scratch: &mut AstarScratch,
    dynamic_hook: &mut H,
    counters: &mut AstarCounters,
) -> Result<AstarPath, AstarFailReason> {
    run_hybrid_c2_astar_with_trunks_observed(
        query,
        trunk_targets,
        scratch,
        dynamic_hook,
        counters,
        None,
    )
}

/// Run Hybrid C2 continuous strictly-octilinear multi-source/multi-target A\* with optional
/// continuous [`TrunkTarget`] polygons and cooperative [`RouteObserver`] cancellation polling
/// every `1,024` pops (`local_pops & 0x3FF == 0`).
pub fn run_hybrid_c2_astar_with_trunks_observed<H: DynamicCostHook>(
    query: &AstarQuery<'_>,
    trunk_targets: &[TrunkTarget<'_>],
    scratch: &mut AstarScratch,
    dynamic_hook: &mut H,
    counters: &mut AstarCounters,
    observer: Option<&dyn RouteObserver>,
) -> Result<AstarPath, AstarFailReason> {
    search::run_search(
        query,
        trunk_targets,
        scratch,
        dynamic_hook,
        counters,
        observer,
    )
}
