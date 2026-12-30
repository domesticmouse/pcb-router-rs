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

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::mem::size_of;

use pcb_core::distance::{point_to_segment_distance_nm, segment_to_segment_distance_nm};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{LayerSet, NetId, Nm, Point, Rect, RouteObserver, Segment};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::inflation::{
    DIRS8, OctEnvelope, OffsetSide, is_octilinear, is_polygon_convex, octilinear_distance_nm,
    octilinear_doglegs, polygon_walkaround_vertices,
};
use crate::narrowphase::{
    NarrowphaseCounters, StaticBlocker, check_segment_static_counted, check_via_static_counted,
};
use crate::rails::{EscapeRails, emit_corridor_rail_hops};
use crate::spatial::{DynamicSpatialIndex, StaticIndex};

/// Compact A\* state key: `(x_nm, y_nm, layer_idx)` (ADR-0015 / #179).
pub type StateKey = (i64, i64, u8);

/// Soft high-water capacity cap for [`AstarScratch`] buffers after outlier searches
/// (ADR-0015 / #179).
pub const ASTAR_SCRATCH_SOFT_SHRINK_CAP: usize = 64_000;

/// Distance threshold (`3.0 mm`) below which Steiner steps tighten to `local_steiner_pitch`.
const LOCAL_STEP_THRESHOLD_NM: f64 = 3_000_000.0;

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
    open: BinaryHeap<HeapItem>,
    nodes: Vec<SearchNode>,
    best_g: FxHashMap<StateKey, u64>,
    candidates: Vec<(Point, u8, u8)>,
    walkaround_points: Vec<(Point, u8)>,
    seen_walkaround: FxHashSet<(i64, i64)>,
    target_set: FxHashMap<StateKey, usize>,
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
    #[inline]
    pub fn nodes_capacity(&self) -> usize {
        self.nodes.capacity()
    }

    /// Current capacity of the open-set heap (exposed for shrink-cap testing).
    #[inline]
    pub fn open_capacity(&self) -> usize {
        self.open.capacity()
    }

    /// Current capacity of the `best_g` state table (exposed for shrink-cap testing).
    #[inline]
    pub fn best_g_capacity(&self) -> usize {
        self.best_g.capacity()
    }

    #[inline]
    fn push_open(&mut self, item: HeapItem, counters: &mut AstarCounters) {
        self.open.push(item);
        counters.pushes += 1;
    }
}

/// Outcome of evaluating dynamic (non-static) cost and legality for a candidate A\* move.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DynamicEval {
    /// Move is allowed with `extra_cost_nm` added to `g` (e.g., PathFinder present + history
    /// congestion, pour-crossing penalty, antipad-web penalty).
    Allow {
        /// Additional exact nm-equivalent cost charged to this move.
        extra_cost_nm: u64,
    },
    /// Move is hard-blocked by dynamic copper (used in Slice 3 single-pass mode and for
    /// hard same-net **Drill Overlap**). Optionally supplies an inflated [`OctEnvelope`]
    /// around the blocking dynamic primitive for clearance-hugging walkaround.
    Block(Option<OctEnvelope>),
}

/// Pluggable dynamic-cost and dynamic-clearance callback for Hybrid C2 A\*.
///
/// Slice 3 supplies [`StrictDynamicEvaluator`] (hard-blocking any dynamic conflict and
/// returning the blocking primitive's inflated [`OctEnvelope`]).
/// Slice 4 plugs in a PathFinder evaluator returning `DynamicEval::Allow { extra_cost_nm }`
/// from live present congestion + `SparseHistoryMap` without modifying A\*.
pub trait DynamicCostHook {
    /// Evaluate dynamic cost or blocking for a candidate track segment on `layer_idx`.
    fn eval_segment(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynamicEval;

    /// Evaluate dynamic cost or blocking for a candidate via at `pos` spanning
    /// `lo_layer..=hi_layer`.
    fn eval_via(
        &mut self,
        pos: Point,
        diameter: Nm,
        drill: Nm,
        lo_layer: u8,
        hi_layer: u8,
        net: NetId,
    ) -> DynamicEval;
}

/// Strict single-pass [`DynamicCostHook`] that hard-blocks any dynamic copper clearance or
/// **Drill Overlap** violation against `dyn_idx` and synthesizes an [`OctEnvelope`] around
/// the blocking track or via for Hybrid C2 walkaround.
pub struct StrictDynamicEvaluator<'a, D: DynamicSpatialIndex> {
    static_idx: &'a StaticIndex<'a>,
    dyn_idx: &'a mut D,
    /// Number of dynamic broadphase candidates inspected.
    pub dyn_candidates: u64,
    /// Number of exact `pcb_core::distance` calls executed against dynamic copper.
    pub dist_calls: u64,
}

impl<'a, D: DynamicSpatialIndex> StrictDynamicEvaluator<'a, D> {
    /// Create a new strict dynamic evaluator over `static_idx` and `dyn_idx`.
    pub fn new(static_idx: &'a StaticIndex<'a>, dyn_idx: &'a mut D) -> Self {
        Self {
            static_idx,
            dyn_idx,
            dyn_candidates: 0,
            dist_calls: 0,
        }
    }
}

#[inline]
fn can_improve(best_g: &FxHashMap<StateKey, u64>, key: StateKey, cand_g: u64) -> bool {
    cand_g < best_g.get(&key).copied().unwrap_or(u64::MAX)
}

#[inline]
fn weighted_heuristic(dist_nm: f64, weight: f64) -> u64 {
    (dist_nm * weight).round() as u64
}

impl<D: DynamicSpatialIndex> DynamicCostHook for StrictDynamicEvaluator<'_, D> {
    fn eval_segment(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynamicEval {
        if self.dyn_idx.live_track_count() == 0 && self.dyn_idx.live_via_count() == 0 {
            return DynamicEval::Allow { extra_cost_nm: 0 };
        }
        let half_w = width.half_f64();
        let half_w_ceil = width.half_ceil().0.max(0);
        let max_clr = self.static_idx.max_board_clearance_nm();
        let sbb = seg.bbox();
        let q = sbb.expand_saturating(Nm(half_w_ceil.saturating_add(max_clr).saturating_add(2)));

        // 1. Dynamic tracks on layer_idx.
        if self.dyn_idx.live_track_count() != 0 {
            let mut blocked_env: Option<OctEnvelope> = None;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_tracks(layer_idx, q, |_, dt| {
                cands += 1;
                if blocked_env.is_some() || dt.net == net {
                    return;
                }
                dcalls += 1;
                let clr = self
                    .static_idx
                    .effective_clearance_nm(Some(net), Some(dt.net));
                let actual =
                    segment_to_segment_distance_nm(seg, dt.seg) - half_w - dt.width.half_f64();
                if actual < clr as f64 {
                    let dt_hw = dt.width.half_ceil().0.max(0);
                    blocked_env = Some(OctEnvelope::from_segment(
                        dt.seg,
                        Nm(dt_hw),
                        Nm(half_w_ceil.saturating_add(clr)),
                    ));
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
            if blocked_env.is_some() {
                return DynamicEval::Block(blocked_env);
            }
        }

        // 2. Dynamic vias spanning layer_idx.
        if self.dyn_idx.live_via_count() != 0 {
            let mut blocked_env: Option<OctEnvelope> = None;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                if blocked_env.is_some() || dv.net == net || !dv.spans_layer(layer_idx) {
                    return;
                }
                dcalls += 1;
                let clr = self
                    .static_idx
                    .effective_clearance_nm(Some(net), Some(dv.net));
                let actual =
                    point_to_segment_distance_nm(dv.pos, seg) - half_w - dv.diameter.half_f64();
                if actual < clr as f64 {
                    let dv_r = dv.diameter.half_ceil().0.max(0);
                    blocked_env = Some(OctEnvelope::from_circle(
                        dv.pos,
                        Nm(dv_r),
                        Nm(half_w_ceil.saturating_add(clr)),
                    ));
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
            if blocked_env.is_some() {
                return DynamicEval::Block(blocked_env);
            }
        }

        DynamicEval::Allow { extra_cost_nm: 0 }
    }

    fn eval_via(
        &mut self,
        pos: Point,
        diameter: Nm,
        drill: Nm,
        lo_layer: u8,
        hi_layer: u8,
        net: NetId,
    ) -> DynamicEval {
        if self.dyn_idx.live_track_count() == 0 && self.dyn_idx.live_via_count() == 0 {
            return DynamicEval::Allow { extra_cost_nm: 0 };
        }
        let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
        let via_r = diameter.half_f64();
        let via_r_ceil = diameter.max(drill).half_ceil().0.max(0);
        let via_drill_r = drill.half_f64();
        let max_clr = self.static_idx.max_board_clearance_nm();
        let pbb = Rect::new(pos, pos);
        let q = pbb.expand_saturating(Nm(via_r_ceil.saturating_add(max_clr).saturating_add(2)));

        // 1. Dynamic vias with overlapping Via Spans (drill overlap for ANY net + foreign clearance).
        if self.dyn_idx.live_via_count() != 0 {
            let mut blocked = false;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                if blocked || !dv.spans_overlap(lo, hi) {
                    return;
                }
                dcalls += 1;
                let center_dist = pos.distance_nm(dv.pos);
                if center_dist < via_drill_r + dv.drill.half_f64() {
                    blocked = true;
                    return;
                }
                if dv.net != net {
                    let clr = self
                        .static_idx
                        .effective_clearance_nm(Some(net), Some(dv.net))
                        as f64;
                    if center_dist - via_r - dv.diameter.half_f64() < clr {
                        blocked = true;
                    }
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
            if blocked {
                return DynamicEval::Block(None);
            }
        }

        // 2. Dynamic foreign tracks on every spanned layer.
        if self.dyn_idx.live_track_count() != 0 {
            for li in lo..=hi {
                let mut blocked = false;
                let mut cands = 0u64;
                let mut dcalls = 0u64;
                self.dyn_idx.query_tracks(li, q, |_, dt| {
                    cands += 1;
                    if blocked || dt.net == net {
                        return;
                    }
                    dcalls += 1;
                    let clr = self
                        .static_idx
                        .effective_clearance_nm(Some(net), Some(dt.net))
                        as f64;
                    let actual =
                        point_to_segment_distance_nm(pos, dt.seg) - via_r - dt.width.half_f64();
                    if actual < clr {
                        blocked = true;
                    }
                });
                self.dyn_candidates += cands;
                self.dist_calls += dcalls;
                if blocked {
                    return DynamicEval::Block(None);
                }
            }
        }

        DynamicEval::Allow { extra_cost_nm: 0 }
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
#[expect(clippy::too_many_arguments)]
pub fn run_hybrid_c2_astar<H: DynamicCostHook>(
    static_idx: &StaticIndex<'_>,
    rails: &EscapeRails,
    scratch: &mut AstarScratch,
    dynamic_hook: &mut H,
    net: NetId,
    active_w: Nm,
    routable_layers: &[u8],
    power_layer_mask: &[bool],
    sources: &[AstarEndpoint],
    targets: &[AstarEndpoint],
    params: &AstarParams,
    counters: &mut AstarCounters,
) -> Result<AstarPath, AstarFailReason> {
    run_hybrid_c2_astar_with_trunks(
        static_idx,
        rails,
        scratch,
        dynamic_hook,
        net,
        active_w,
        routable_layers,
        power_layer_mask,
        sources,
        targets,
        &[],
        params,
        counters,
    )
}

/// Run Hybrid C2 continuous strictly-octilinear multi-source/multi-target A\* with optional
/// continuous [`TrunkTarget`] polygons for direct same-layer or cross-layer drop-via entry
/// (ADR-0015 / #171).
#[expect(clippy::too_many_arguments)]
pub fn run_hybrid_c2_astar_with_trunks<H: DynamicCostHook>(
    static_idx: &StaticIndex<'_>,
    rails: &EscapeRails,
    scratch: &mut AstarScratch,
    dynamic_hook: &mut H,
    net: NetId,
    active_w: Nm,
    routable_layers: &[u8],
    power_layer_mask: &[bool],
    sources: &[AstarEndpoint],
    targets: &[AstarEndpoint],
    trunk_targets: &[TrunkTarget<'_>],
    params: &AstarParams,
    counters: &mut AstarCounters,
) -> Result<AstarPath, AstarFailReason> {
    run_hybrid_c2_astar_with_trunks_observed(
        static_idx,
        rails,
        scratch,
        dynamic_hook,
        net,
        active_w,
        routable_layers,
        power_layer_mask,
        sources,
        targets,
        trunk_targets,
        params,
        counters,
        None,
    )
}

/// Run Hybrid C2 continuous strictly-octilinear multi-source/multi-target A\* with optional
/// continuous [`TrunkTarget`] polygons and cooperative [`RouteObserver`] cancellation polling
/// every `1,024` pops (`local_pops & 0x3FF == 0`).
#[expect(clippy::too_many_arguments)]
pub fn run_hybrid_c2_astar_with_trunks_observed<H: DynamicCostHook>(
    static_idx: &StaticIndex<'_>,
    rails: &EscapeRails,
    scratch: &mut AstarScratch,
    dynamic_hook: &mut H,
    net: NetId,
    active_w: Nm,
    routable_layers: &[u8],
    power_layer_mask: &[bool],
    sources: &[AstarEndpoint],
    targets: &[AstarEndpoint],
    trunk_targets: &[TrunkTarget<'_>],
    params: &AstarParams,
    counters: &mut AstarCounters,
    observer: Option<&dyn RouteObserver>,
) -> Result<AstarPath, AstarFailReason> {
    if sources.is_empty() || (targets.is_empty() && trunk_targets.is_empty()) {
        return Err(AstarFailReason::NoEndpoints);
    }

    let board = static_idx.board();
    let num_layers = board.layers.len();
    let last_layer = (num_layers.saturating_sub(1)) as u8;
    let via_diam = board.rules.via_diameter;
    let via_drill = board.rules.via_drill;
    let multi_layer = routable_layers.len() > 1;

    scratch.clear_for_next_search();

    // Index target states for O(1) goal detection.
    for (ti, t) in targets.iter().enumerate() {
        scratch
            .target_set
            .entry((t.pos.x.0, t.pos.y.0, t.layer_idx))
            .or_insert(ti);
    }

    // Precompute same-net THT pad positions and their layer sets for free inter-layer transitions.
    let mut tht_layers: FxHashMap<(i64, i64), LayerSet> = FxHashMap::default();
    for pad in board.pads_on_net(net) {
        if pad.drill.is_some() {
            tht_layers.insert((pad.position.x.0, pad.position.y.0), pad.layers.clone());
        }
    }

    // Precompute per-layer preferred direction on multi-layer boards:
    // even index in routable_layers -> prefer horizontal; odd -> prefer vertical.
    let mut layer_prefer_horiz = vec![true; num_layers];
    for (rank, &li) in routable_layers.iter().enumerate() {
        layer_prefer_horiz[li as usize] = rank % 2 == 0;
    }

    let has_explicit_targets = !targets.is_empty();
    let min_dist_to_targets = |p: Point| -> f64 {
        let mut best = f64::INFINITY;
        for t in targets {
            best = best.min(octilinear_distance_nm(p, t.pos));
        }
        for tr in trunk_targets {
            if let Some(d) = trunk_bbox_dist_if_applicable(p, tr.bbox, has_explicit_targets) {
                best = best.min(d);
            }
        }
        best
    };

    let h_fn = |p: Point, layer_idx: u8| -> u64 {
        let on_tht = tht_layers.contains_key(&(p.x.0, p.y.0));
        let mut best = u64::MAX;
        for t in targets {
            let base =
                weighted_heuristic(octilinear_distance_nm(p, t.pos), params.heuristic_weight);
            let layer_pen = if t.layer_idx == layer_idx || on_tht {
                0
            } else {
                params.via_cost_nm
            };
            best = best.min(base.saturating_add(layer_pen));
        }
        for tr in trunk_targets {
            if let Some(d) = trunk_bbox_dist_if_applicable(p, tr.bbox, has_explicit_targets) {
                let base = weighted_heuristic(d, params.heuristic_weight);
                let layer_pen = trunk_heuristic_layer_penalty(
                    tr.layer_idx,
                    layer_idx,
                    tr.allow_same_layer_entry,
                    on_tht,
                    params.via_cost_nm,
                );
                best = best.min(base.saturating_add(layer_pen));
            }
        }
        best
    };

    // Seed all source endpoints.
    let mut source_tags: FxHashMap<StateKey, usize> = FxHashMap::default();
    for src in sources {
        let key = (src.pos.x.0, src.pos.y.0, src.layer_idx);
        if scratch.best_g.contains_key(&key) {
            continue;
        }
        source_tags.insert(key, src.tag);
        let idx = scratch.nodes.len() as u32;
        scratch.best_g.insert(key, 0);
        scratch.nodes.push(SearchNode {
            pos: src.pos,
            layer_idx: src.layer_idx,
            parent: u32::MAX,
            g: 0,
            dir: 8,
        });
        scratch.push_open(
            HeapItem {
                f: h_fn(src.pos, src.layer_idx),
                g: 0,
                node_idx: idx,
            },
            counters,
        );
    }

    let mut local_pops = 0u64;
    let mut goal: Option<(u32, Option<usize>)> = None;

    while let Some(item) = scratch.open.pop() {
        let cur = scratch.nodes[item.node_idx as usize];
        let cur_key = (cur.pos.x.0, cur.pos.y.0, cur.layer_idx);
        if scratch.best_g.get(&cur_key).copied().unwrap_or(u64::MAX) < item.g {
            continue;
        }
        counters.pops += 1;
        local_pops += 1;
        if local_pops & 0x3FF == 0 && observer.is_some_and(RouteObserver::is_cancelled) {
            return Err(AstarFailReason::Cancelled);
        }

        if let Some(&target_idx) = scratch.target_set.get(&cur_key) {
            goal = Some((item.node_idx, Some(target_idx)));
            break;
        }
        if trunk_targets
            .iter()
            .any(|tr| tr.layer_idx == cur.layer_idx && tr.contains_point(cur.pos))
        {
            goal = Some((item.node_idx, None));
            break;
        }
        if local_pops >= params.max_pops {
            break;
        }

        scratch.candidates.clear();
        scratch.walkaround_points.clear();
        scratch.seen_walkaround.clear();

        // 1. Direct goal-directed 1- or 2-segment octilinear doglegs to targets,
        //    with complete 2-segment verification and pre-query `best_g` pruning.
        //    Skip long-range (>12 mm) doglegs after pop 1 so huge diagonal AABBs do not
        //    scan the entire CoarseBinGrid on every pop; Steiner steps close the gap first.
        for t in targets {
            let tp = t.pos;
            if skip_direct_dogleg(local_pops, cur.pos, tp) {
                continue;
            }
            if is_octilinear(cur.pos, tp) {
                if tp != cur.pos {
                    scratch
                        .candidates
                        .push((tp, cur.layer_idx, dir_of(cur.pos, tp)));
                }
            } else {
                for mid_opt in octilinear_doglegs(cur.pos, tp) {
                    let Some(mid) = mid_opt else { continue };
                    let target_on_non_routable = !routable_layers.contains(&t.layer_idx);
                    if t.layer_idx == cur.layer_idx || target_on_non_routable {
                        let d1 = dir_of(cur.pos, mid);
                        let d2 = dir_of(mid, tp);
                        let cost1 = segment_base_cost(
                            cur.pos,
                            mid,
                            cur.layer_idx,
                            cur.dir,
                            d1,
                            multi_layer,
                            layer_prefer_horiz[cur.layer_idx as usize],
                            power_layer_mask[cur.layer_idx as usize],
                            params,
                        );
                        let cost2 = segment_base_cost(
                            mid,
                            tp,
                            cur.layer_idx,
                            d1,
                            d2,
                            multi_layer,
                            layer_prefer_horiz[cur.layer_idx as usize],
                            power_layer_mask[cur.layer_idx as usize],
                            params,
                        );
                        let g_lb = cur.g.saturating_add(cost1).saturating_add(cost2);
                        let tkey = (tp.x.0, tp.y.0, cur.layer_idx);
                        if !can_improve(&scratch.best_g, tkey, g_lb) {
                            continue;
                        }

                        let s1 = Segment::new(cur.pos, mid);
                        match check_segment_static_counted(
                            static_idx,
                            s1,
                            active_w,
                            cur.layer_idx,
                            net,
                            &mut counters.narrowphase,
                        ) {
                            Ok(()) => {
                                let dyn1 =
                                    dynamic_hook.eval_segment(s1, active_w, cur.layer_idx, net);
                                let extra1 = match dyn1 {
                                    DynamicEval::Allow { extra_cost_nm } => extra_cost_nm,
                                    DynamicEval::Block(env_opt) => {
                                        if let Some(env) = env_opt {
                                            push_envelope_walkaround(
                                                &env,
                                                cur.layer_idx,
                                                &mut scratch.seen_walkaround,
                                                &mut scratch.walkaround_points,
                                            );
                                        }
                                        continue;
                                    }
                                };
                                let ng1 = cur.g.saturating_add(cost1).saturating_add(extra1);
                                if !can_improve(&scratch.best_g, tkey, ng1.saturating_add(cost2)) {
                                    continue;
                                }

                                let s2 = Segment::new(mid, tp);
                                match check_segment_static_counted(
                                    static_idx,
                                    s2,
                                    active_w,
                                    cur.layer_idx,
                                    net,
                                    &mut counters.narrowphase,
                                ) {
                                    Ok(()) => {
                                        let dyn2 = dynamic_hook.eval_segment(
                                            s2,
                                            active_w,
                                            cur.layer_idx,
                                            net,
                                        );
                                        let extra2 = match dyn2 {
                                            DynamicEval::Allow { extra_cost_nm } => extra_cost_nm,
                                            DynamicEval::Block(env_opt) => {
                                                if let Some(env) = env_opt {
                                                    push_envelope_walkaround(
                                                        &env,
                                                        cur.layer_idx,
                                                        &mut scratch.seen_walkaround,
                                                        &mut scratch.walkaround_points,
                                                    );
                                                }
                                                continue;
                                            }
                                        };
                                        let ng2 = ng1.saturating_add(cost2).saturating_add(extra2);
                                        if can_improve(&scratch.best_g, tkey, ng2) {
                                            scratch.best_g.insert(tkey, ng2);
                                            let mid_idx = scratch.nodes.len() as u32;
                                            scratch.nodes.push(SearchNode {
                                                pos: mid,
                                                layer_idx: cur.layer_idx,
                                                parent: item.node_idx,
                                                g: ng1,
                                                dir: d1,
                                            });
                                            let tp_idx = scratch.nodes.len() as u32;
                                            scratch.nodes.push(SearchNode {
                                                pos: tp,
                                                layer_idx: cur.layer_idx,
                                                parent: mid_idx,
                                                g: ng2,
                                                dir: d2,
                                            });
                                            scratch.push_open(
                                                HeapItem {
                                                    f: ng2.saturating_add(h_fn(tp, cur.layer_idx)),
                                                    g: ng2,
                                                    node_idx: tp_idx,
                                                },
                                                counters,
                                            );
                                        }
                                    }
                                    Err(blk) => {
                                        push_static_blocker_walkaround(
                                            static_idx,
                                            blk,
                                            active_w,
                                            net,
                                            cur.layer_idx,
                                            &mut scratch.seen_walkaround,
                                            &mut scratch.walkaround_points,
                                        );
                                    }
                                }
                            }
                            Err(blk) => {
                                push_static_blocker_walkaround(
                                    static_idx,
                                    blk,
                                    active_w,
                                    net,
                                    cur.layer_idx,
                                    &mut scratch.seen_walkaround,
                                    &mut scratch.walkaround_points,
                                );
                            }
                        }
                    } else {
                        // Cross-layer alignment: only emit `mid` from root/via/lattice nodes
                        // (preventing exponential off-lattice `mid -> mid'` chaining when there
                        // are many multi-target endpoints) and only when a via at `mid` and
                        // `mid -> tp` on `t.layer_idx` are both statically legal.
                        let d1 = dir_of(cur.pos, mid);
                        let cost1 = segment_base_cost(
                            cur.pos,
                            mid,
                            cur.layer_idx,
                            cur.dir,
                            d1,
                            multi_layer,
                            layer_prefer_horiz[cur.layer_idx as usize],
                            power_layer_mask[cur.layer_idx as usize],
                            params,
                        );
                        let mkey = (mid.x.0, mid.y.0, cur.layer_idx);
                        let has_tht_transition_at_mid = tht_covers_layer_pair(
                            board,
                            &tht_layers,
                            mid,
                            cur.layer_idx,
                            t.layer_idx,
                        );
                        let allow_mid = allow_cross_layer_dogleg_mid(
                            targets.len(),
                            local_pops,
                            cur.dir,
                            cur.pos,
                            params.local_steiner_pitch_nm,
                            has_tht_transition_at_mid
                                || check_via_static_counted(
                                    static_idx,
                                    mid,
                                    via_diam,
                                    via_drill,
                                    0,
                                    last_layer,
                                    net,
                                    &mut counters.narrowphase,
                                )
                                .is_ok(),
                        );
                        if allow_mid
                            && can_improve(&scratch.best_g, mkey, cur.g.saturating_add(cost1))
                            && check_segment_static_counted(
                                static_idx,
                                Segment::new(mid, tp),
                                active_w,
                                t.layer_idx,
                                net,
                                &mut counters.narrowphase,
                            )
                            .is_ok()
                        {
                            scratch.candidates.push((mid, cur.layer_idx, d1));
                        }
                    }
                }
            }
        }

        // 2. Lattice-aligned coarse/local open-space Steiner steps in 8 directions.
        let local_step = steiner_step_for_dist(min_dist_to_targets(cur.pos), params);
        emit_steiner_candidates(cur.pos, cur.layer_idx, local_step, &mut scratch.candidates);

        // 3. Sparse obstacle-derived corridor escape rails (keepouts, cutouts, board margins).
        //    Only hop to corridor rails from lattice-aligned or root nodes to avoid a Cartesian
        //    product between off-grid walkaround corners and corridor rails.
        if local_pops == 1
            || (cur.pos.x.0.rem_euclid(local_step) == 0 && cur.pos.y.0.rem_euclid(local_step) == 0)
        {
            let layer_rails = rails.layer(cur.layer_idx);
            emit_corridor_rail_hops(
                layer_rails,
                cur.pos,
                local_step.saturating_mul(2),
                |p, d| {
                    scratch.candidates.push((p, cur.layer_idx, d));
                },
            );
        }

        // Evaluate all planar candidates with pre-query `best_g` pruning.
        let num_cands = scratch.candidates.len();
        for ci in 0..num_cands {
            let (cand_p, cand_layer, cand_dir) = scratch.candidates[ci];
            let base_cost = segment_base_cost(
                cur.pos,
                cand_p,
                cand_layer,
                cur.dir,
                cand_dir,
                multi_layer,
                layer_prefer_horiz[cand_layer as usize],
                power_layer_mask[cand_layer as usize],
                params,
            );
            let g_lb = cur.g.saturating_add(base_cost);
            let nkey = (cand_p.x.0, cand_p.y.0, cand_layer);
            if !can_improve(&scratch.best_g, nkey, g_lb) {
                continue;
            }

            let seg = Segment::new(cur.pos, cand_p);
            match check_segment_static_counted(
                static_idx,
                seg,
                active_w,
                cand_layer,
                net,
                &mut counters.narrowphase,
            ) {
                Ok(()) => match dynamic_hook.eval_segment(seg, active_w, cand_layer, net) {
                    DynamicEval::Allow { extra_cost_nm } => {
                        let ng = g_lb.saturating_add(extra_cost_nm);
                        if can_improve(&scratch.best_g, nkey, ng) {
                            scratch.best_g.insert(nkey, ng);
                            let nidx = scratch.nodes.len() as u32;
                            scratch.nodes.push(SearchNode {
                                pos: cand_p,
                                layer_idx: cand_layer,
                                parent: item.node_idx,
                                g: ng,
                                dir: cand_dir,
                            });
                            scratch.push_open(
                                HeapItem {
                                    f: ng.saturating_add(h_fn(cand_p, cand_layer)),
                                    g: ng,
                                    node_idx: nidx,
                                },
                                counters,
                            );
                        }
                    }
                    DynamicEval::Block(env_opt) => {
                        if let Some(env) = env_opt {
                            push_envelope_walkaround(
                                &env,
                                cand_layer,
                                &mut scratch.seen_walkaround,
                                &mut scratch.walkaround_points,
                            );
                        }
                    }
                },
                Err(blk) => {
                    push_static_blocker_walkaround(
                        static_idx,
                        blk,
                        active_w,
                        net,
                        cand_layer,
                        &mut scratch.seen_walkaround,
                        &mut scratch.walkaround_points,
                    );
                }
            }
        }

        // 4. Dynamic clearance-hugging walkaround corners (deterministically sorted by (x, y)).
        if !scratch.walkaround_points.is_empty() {
            scratch
                .walkaround_points
                .sort_unstable_by_key(|&(p, l)| (p.x.0, p.y.0, l));
            let num_wp = scratch.walkaround_points.len();
            for wi in 0..num_wp {
                let (wp, wl) = scratch.walkaround_points[wi];
                if wp == cur.pos {
                    continue;
                }
                let wkey = (wp.x.0, wp.y.0, wl);
                if is_octilinear(cur.pos, wp) {
                    let d = dir_of(cur.pos, wp);
                    let base_cost = segment_base_cost(
                        cur.pos,
                        wp,
                        wl,
                        cur.dir,
                        d,
                        multi_layer,
                        layer_prefer_horiz[wl as usize],
                        power_layer_mask[wl as usize],
                        params,
                    );
                    let g_lb = cur.g.saturating_add(base_cost);
                    if !can_improve(&scratch.best_g, wkey, g_lb) {
                        continue;
                    }
                    let seg = Segment::new(cur.pos, wp);
                    if check_segment_static_counted(
                        static_idx,
                        seg,
                        active_w,
                        wl,
                        net,
                        &mut counters.narrowphase,
                    )
                    .is_ok()
                        && let DynamicEval::Allow { extra_cost_nm } =
                            dynamic_hook.eval_segment(seg, active_w, wl, net)
                    {
                        let ng = g_lb.saturating_add(extra_cost_nm);
                        if can_improve(&scratch.best_g, wkey, ng) {
                            scratch.best_g.insert(wkey, ng);
                            let nidx = scratch.nodes.len() as u32;
                            scratch.nodes.push(SearchNode {
                                pos: wp,
                                layer_idx: wl,
                                parent: item.node_idx,
                                g: ng,
                                dir: d,
                            });
                            scratch.push_open(
                                HeapItem {
                                    f: ng.saturating_add(h_fn(wp, wl)),
                                    g: ng,
                                    node_idx: nidx,
                                },
                                counters,
                            );
                        }
                    }
                } else {
                    for mid_opt in octilinear_doglegs(cur.pos, wp) {
                        let Some(mid) = mid_opt else { continue };
                        let d1 = dir_of(cur.pos, mid);
                        let d2 = dir_of(mid, wp);
                        let cost1 = segment_base_cost(
                            cur.pos,
                            mid,
                            wl,
                            cur.dir,
                            d1,
                            multi_layer,
                            layer_prefer_horiz[wl as usize],
                            power_layer_mask[wl as usize],
                            params,
                        );
                        let cost2 = segment_base_cost(
                            mid,
                            wp,
                            wl,
                            d1,
                            d2,
                            multi_layer,
                            layer_prefer_horiz[wl as usize],
                            power_layer_mask[wl as usize],
                            params,
                        );
                        let g_lb = cur.g.saturating_add(cost1).saturating_add(cost2);
                        if !can_improve(&scratch.best_g, wkey, g_lb) {
                            continue;
                        }
                        let s1 = Segment::new(cur.pos, mid);
                        let s2 = Segment::new(mid, wp);
                        if check_segment_static_counted(
                            static_idx,
                            s1,
                            active_w,
                            wl,
                            net,
                            &mut counters.narrowphase,
                        )
                        .is_err()
                            || check_segment_static_counted(
                                static_idx,
                                s2,
                                active_w,
                                wl,
                                net,
                                &mut counters.narrowphase,
                            )
                            .is_err()
                        {
                            continue;
                        }
                        let DynamicEval::Allow {
                            extra_cost_nm: extra1,
                        } = dynamic_hook.eval_segment(s1, active_w, wl, net)
                        else {
                            continue;
                        };
                        let DynamicEval::Allow {
                            extra_cost_nm: extra2,
                        } = dynamic_hook.eval_segment(s2, active_w, wl, net)
                        else {
                            continue;
                        };
                        let ng1 = cur.g.saturating_add(cost1).saturating_add(extra1);
                        let ng2 = ng1.saturating_add(cost2).saturating_add(extra2);
                        if can_improve(&scratch.best_g, wkey, ng2) {
                            scratch.best_g.insert(wkey, ng2);
                            let mid_idx = scratch.nodes.len() as u32;
                            scratch.nodes.push(SearchNode {
                                pos: mid,
                                layer_idx: wl,
                                parent: item.node_idx,
                                g: ng1,
                                dir: d1,
                            });
                            let wp_idx = scratch.nodes.len() as u32;
                            scratch.nodes.push(SearchNode {
                                pos: wp,
                                layer_idx: wl,
                                parent: mid_idx,
                                g: ng2,
                                dir: d2,
                            });
                            scratch.push_open(
                                HeapItem {
                                    f: ng2.saturating_add(h_fn(wp, wl)),
                                    g: ng2,
                                    node_idx: wp_idx,
                                },
                                counters,
                            );
                        }
                    }
                }
            }
        }

        // 5. Layer transitions (free same-net THT pad transition or legal Through-Via),
        //    including cross-layer drop-via transitions into any matching `TrunkTarget`.
        let has_cross_layer_trunk = trunk_targets.iter().any(|tr| {
            is_cross_layer_non_routable_trunk(tr, cur.layer_idx, cur.pos, routable_layers)
        });
        if multi_layer || has_cross_layer_trunk {
            let cur_layer_id = board.layers[cur.layer_idx as usize].id;
            if let Some(pad_layers) = tht_layers.get(&(cur.pos.x.0, cur.pos.y.0))
                && pad_layers.contains(cur_layer_id)
            {
                for &other_l in routable_layers {
                    if other_l == cur.layer_idx
                        || !pad_layers.contains(board.layers[other_l as usize].id)
                    {
                        continue;
                    }
                    let nkey = (cur.pos.x.0, cur.pos.y.0, other_l);
                    if can_improve(&scratch.best_g, nkey, cur.g) {
                        scratch.best_g.insert(nkey, cur.g);
                        let nidx = scratch.nodes.len() as u32;
                        scratch.nodes.push(SearchNode {
                            pos: cur.pos,
                            layer_idx: other_l,
                            parent: item.node_idx,
                            g: cur.g,
                            dir: 8,
                        });
                        scratch.push_open(
                            HeapItem {
                                f: cur.g.saturating_add(h_fn(cur.pos, other_l)),
                                g: cur.g,
                                node_idx: nidx,
                            },
                            counters,
                        );
                    }
                }
                if has_cross_layer_trunk {
                    for tr in trunk_targets {
                        if !is_cross_layer_non_routable_trunk(
                            tr,
                            cur.layer_idx,
                            cur.pos,
                            routable_layers,
                        ) {
                            continue;
                        }
                        let nkey = (cur.pos.x.0, cur.pos.y.0, tr.layer_idx);
                        if can_improve(&scratch.best_g, nkey, cur.g) {
                            scratch.best_g.insert(nkey, cur.g);
                            let nidx = scratch.nodes.len() as u32;
                            scratch.nodes.push(SearchNode {
                                pos: cur.pos,
                                layer_idx: tr.layer_idx,
                                parent: item.node_idx,
                                g: cur.g,
                                dir: 8,
                            });
                            scratch.push_open(
                                HeapItem {
                                    f: cur.g,
                                    g: cur.g,
                                    node_idx: nidx,
                                },
                                counters,
                            );
                        }
                    }
                }
            } else {
                // Check if any layer transition could improve best_g before running via narrowphase.
                let min_ng = cur.g.saturating_add(params.via_cost_nm);
                let any_routable_beneficial = routable_layers.iter().any(|&other_l| {
                    other_l != cur.layer_idx
                        && can_improve(&scratch.best_g, (cur.pos.x.0, cur.pos.y.0, other_l), min_ng)
                });
                let any_trunk_beneficial = trunk_targets.iter().any(|tr| {
                    is_cross_layer_non_routable_trunk(tr, cur.layer_idx, cur.pos, routable_layers)
                        && can_improve(
                            &scratch.best_g,
                            (cur.pos.x.0, cur.pos.y.0, tr.layer_idx),
                            min_ng,
                        )
                });
                if any_routable_beneficial || any_trunk_beneficial {
                    match check_via_static_counted(
                        static_idx,
                        cur.pos,
                        via_diam,
                        via_drill,
                        0,
                        last_layer,
                        net,
                        &mut counters.narrowphase,
                    ) {
                        Ok(()) => {
                            if let DynamicEval::Allow { extra_cost_nm } = dynamic_hook
                                .eval_via(cur.pos, via_diam, via_drill, 0, last_layer, net)
                            {
                                let ng = min_ng.saturating_add(extra_cost_nm);
                                for &other_l in routable_layers {
                                    if other_l == cur.layer_idx {
                                        continue;
                                    }
                                    let nkey = (cur.pos.x.0, cur.pos.y.0, other_l);
                                    if can_improve(&scratch.best_g, nkey, ng) {
                                        scratch.best_g.insert(nkey, ng);
                                        let nidx = scratch.nodes.len() as u32;
                                        scratch.nodes.push(SearchNode {
                                            pos: cur.pos,
                                            layer_idx: other_l,
                                            parent: item.node_idx,
                                            g: ng,
                                            dir: 8,
                                        });
                                        scratch.push_open(
                                            HeapItem {
                                                f: ng.saturating_add(h_fn(cur.pos, other_l)),
                                                g: ng,
                                                node_idx: nidx,
                                            },
                                            counters,
                                        );
                                    }
                                }
                                if any_trunk_beneficial {
                                    for tr in trunk_targets {
                                        if !is_cross_layer_non_routable_trunk(
                                            tr,
                                            cur.layer_idx,
                                            cur.pos,
                                            routable_layers,
                                        ) {
                                            continue;
                                        }
                                        let nkey = (cur.pos.x.0, cur.pos.y.0, tr.layer_idx);
                                        if can_improve(&scratch.best_g, nkey, ng) {
                                            scratch.best_g.insert(nkey, ng);
                                            let nidx = scratch.nodes.len() as u32;
                                            scratch.nodes.push(SearchNode {
                                                pos: cur.pos,
                                                layer_idx: tr.layer_idx,
                                                parent: item.node_idx,
                                                g: ng,
                                                dir: 8,
                                            });
                                            scratch.push_open(
                                                HeapItem {
                                                    f: ng,
                                                    g: ng,
                                                    node_idx: nidx,
                                                },
                                                counters,
                                            );
                                        }
                                    }
                                }
                            }
                        }
                        Err(StaticBlocker::ViaInPad(pi)) => {
                            // If via-in-pad blocked a needed layer drop right at the pad center,
                            // offer the 8 strictly octilinear ray exits onto the SMD pad's
                            // via-clearance envelope (e.g. diagonal BGA dog-bone interstitial via
                            // sites). Guard on `cur.pos == pad.position` so boundary points never
                            // re-trigger infinite ray bounces around the same pad envelope.
                            let pad = &board.pads[pi];
                            if !allow_via_in_pad_escape(cur.pos, pad.position) {
                                continue;
                            }
                            let via_r_ceil = via_diam.half_ceil().0.max(0);
                            let env = OctEnvelope::from_pad(pad, Nm(via_r_ceil));
                            let mut via_escape_points = via_in_pad_escape_points(cur.pos, &env);
                            via_escape_points.sort_unstable_by_key(|p| (p.x.0, p.y.0));
                            for vp in via_escape_points {
                                if vp == cur.pos {
                                    continue;
                                }
                                let d = dir_of(cur.pos, vp);
                                let base_cost = segment_base_cost(
                                    cur.pos,
                                    vp,
                                    cur.layer_idx,
                                    cur.dir,
                                    d,
                                    multi_layer,
                                    layer_prefer_horiz[cur.layer_idx as usize],
                                    power_layer_mask[cur.layer_idx as usize],
                                    params,
                                );
                                let g_lb = cur.g.saturating_add(base_cost);
                                let vkey = (vp.x.0, vp.y.0, cur.layer_idx);
                                if !can_improve(&scratch.best_g, vkey, g_lb) {
                                    continue;
                                }
                                let seg = Segment::new(cur.pos, vp);
                                if check_segment_static_counted(
                                    static_idx,
                                    seg,
                                    active_w,
                                    cur.layer_idx,
                                    net,
                                    &mut counters.narrowphase,
                                )
                                .is_ok()
                                    && let DynamicEval::Allow { extra_cost_nm } =
                                        dynamic_hook.eval_segment(seg, active_w, cur.layer_idx, net)
                                {
                                    let ng = g_lb.saturating_add(extra_cost_nm);
                                    if can_improve(&scratch.best_g, vkey, ng) {
                                        scratch.best_g.insert(vkey, ng);
                                        let nidx = scratch.nodes.len() as u32;
                                        scratch.nodes.push(SearchNode {
                                            pos: vp,
                                            layer_idx: cur.layer_idx,
                                            parent: item.node_idx,
                                            g: ng,
                                            dir: d,
                                        });
                                        scratch.push_open(
                                            HeapItem {
                                                f: ng.saturating_add(h_fn(vp, cur.layer_idx)),
                                                g: ng,
                                                node_idx: nidx,
                                            },
                                            counters,
                                        );
                                    }
                                }
                            }
                        }
                        Err(_) => {}
                    }
                }
            }
        }
    }

    let Some((mut cur_idx, target_idx)) = goal else {
        return if local_pops >= params.max_pops {
            Err(AstarFailReason::PopCap)
        } else {
            Err(AstarFailReason::Exhausted)
        };
    };

    let total_cost_nm = scratch.nodes[cur_idx as usize].g;
    let mut chain: Vec<(Point, u8)> = Vec::new();
    while cur_idx != u32::MAX {
        let n = scratch.nodes[cur_idx as usize];
        chain.push((n.pos, n.layer_idx));
        cur_idx = n.parent;
    }
    chain.reverse();

    let source_tag = chain
        .first()
        .and_then(|&(p, l)| source_tags.get(&(p.x.0, p.y.0, l)).copied())
        .unwrap_or(0);
    let target_tag = target_idx.map_or(usize::MAX, |ti| targets[ti].tag);

    let mut vias = Vec::new();
    for pair in chain.windows(2) {
        let (p0, l0) = pair[0];
        let (_, l1) = pair[1];
        if l0 != l1
            && !should_suppress_via_at_tht(
                board,
                &tht_layers,
                trunk_targets,
                routable_layers,
                p0,
                l0,
                l1,
            )
        {
            vias.push(p0);
        }
    }

    Ok(AstarPath {
        chain,
        source_tag,
        target_tag,
        vias,
        total_cost_nm,
    })
}

#[inline]
fn tht_covers_layer_pair(
    board: &pcb_core::Board,
    tht_layers: &FxHashMap<(i64, i64), LayerSet>,
    pos: Point,
    from_layer: u8,
    to_layer: u8,
) -> bool {
    let from_id = board.layers[from_layer as usize].id;
    let to_id = board.layers[to_layer as usize].id;
    tht_layers
        .get(&(pos.x.0, pos.y.0))
        .is_some_and(|ls| ls.contains(from_id) && ls.contains(to_id))
}

#[inline]
fn should_suppress_via_at_tht(
    board: &pcb_core::Board,
    tht_layers: &FxHashMap<(i64, i64), LayerSet>,
    trunk_targets: &[TrunkTarget<'_>],
    routable_layers: &[u8],
    pos: Point,
    from_layer: u8,
    to_layer: u8,
) -> bool {
    tht_layers.get(&(pos.x.0, pos.y.0)).is_some_and(|ls| {
        let id0 = board.layers[from_layer as usize].id;
        let id1 = board.layers[to_layer as usize].id;
        ls.contains(id0)
            && (ls.contains(id1)
                || trunk_targets.iter().any(|tr| {
                    is_cross_layer_non_routable_trunk(tr, from_layer, pos, routable_layers)
                        && tr.layer_idx == to_layer
                }))
    })
}

#[inline]
fn skip_direct_dogleg(local_pops: u64, cur: Point, target: Point) -> bool {
    const DIRECT_DOGLEG_MAX_DIST_NM: f64 = 12_000_000.0;
    local_pops > 1 && octilinear_distance_nm(cur, target) > DIRECT_DOGLEG_MAX_DIST_NM
}

#[inline]
fn allow_via_in_pad_escape(cur_pos: Point, pad_pos: Point) -> bool {
    cur_pos == pad_pos
}

#[inline]
fn trunk_bbox_dist_if_applicable(p: Point, bbox: Rect, has_explicit_targets: bool) -> Option<f64> {
    let d = octilinear_dist_to_rect_nm(p, bbox);
    if !has_explicit_targets || d > 0.0 {
        Some(d)
    } else {
        None
    }
}

#[inline]
const fn trunk_heuristic_layer_penalty(
    trunk_layer: u8,
    cur_layer: u8,
    allow_same_layer_entry: bool,
    on_tht: bool,
    via_cost_nm: u64,
) -> u64 {
    if (trunk_layer == cur_layer && allow_same_layer_entry) || on_tht {
        0
    } else {
        via_cost_nm
    }
}

#[inline]
fn is_cross_layer_non_routable_trunk(
    tr: &TrunkTarget<'_>,
    cur_layer: u8,
    cur_pos: Point,
    routable_layers: &[u8],
) -> bool {
    tr.layer_idx != cur_layer
        && !routable_layers.contains(&tr.layer_idx)
        && tr.contains_point(cur_pos)
}

#[inline]
fn allow_cross_layer_dogleg_mid(
    targets_len: usize,
    local_pops: u64,
    cur_dir: u8,
    cur_pos: Point,
    local_pitch: i64,
    mid_can_transition: bool,
) -> bool {
    targets_len <= 4
        || ((local_pops == 1
            || cur_dir == 8
            || (cur_pos.x.0.rem_euclid(local_pitch) == 0
                && cur_pos.y.0.rem_euclid(local_pitch) == 0))
            && mid_can_transition)
}

#[inline]
fn steiner_step_for_dist(dist_to_dst: f64, params: &AstarParams) -> i64 {
    if dist_to_dst < LOCAL_STEP_THRESHOLD_NM {
        params.local_steiner_pitch_nm
    } else {
        params.steiner_pitch_nm
    }
}

fn emit_steiner_candidates(
    cur_pos: Point,
    layer_idx: u8,
    local_step: i64,
    out: &mut Vec<(Point, u8, u8)>,
) {
    let next_pos_grid = |v: i64, s: i64| -> i64 { (v.div_euclid(s) + 1) * s };
    let prev_pos_grid = |v: i64, s: i64| -> i64 { (v - 1).div_euclid(s) * s };

    let on_x = cur_pos.x.0.rem_euclid(local_step) == 0;
    let on_y = cur_pos.y.0.rem_euclid(local_step) == 0;
    for (di, &(dx, dy)) in DIRS8.iter().enumerate() {
        let next_p = if dx != 0 && dy == 0 {
            // If X is already lattice-aligned while Y is off-lattice, only emit Y-snapping
            // steps so off-lattice walkaround coordinates merge onto the lattice in 1 hop
            // instead of spawning parallel off-lattice shadow grids across the board.
            if on_x && !on_y {
                continue;
            }
            let tx = if dx == 1 {
                next_pos_grid(cur_pos.x.0, local_step)
            } else {
                prev_pos_grid(cur_pos.x.0, local_step)
            };
            Point::nm(tx, cur_pos.y.0)
        } else if dx == 0 && dy != 0 {
            if !on_x && on_y {
                continue;
            }
            let ty = if dy == 1 {
                next_pos_grid(cur_pos.y.0, local_step)
            } else {
                prev_pos_grid(cur_pos.y.0, local_step)
            };
            Point::nm(cur_pos.x.0, ty)
        } else {
            // Only emit 45° diagonal Steiner steps to exact lattice intersections
            // (when cur_pos is already on the lattice, or when step_x == step_y) so
            // off-lattice walkaround/pad nodes merge cleanly onto the lattice instead of
            // spawning shifted off-lattice sub-grids.
            if on_x && on_y {
                Point::nm(cur_pos.x.0 + dx * local_step, cur_pos.y.0 + dy * local_step)
            } else {
                let step_x = if dx == 1 {
                    next_pos_grid(cur_pos.x.0, local_step) - cur_pos.x.0
                } else {
                    cur_pos.x.0 - prev_pos_grid(cur_pos.x.0, local_step)
                };
                let step_y = if dy == 1 {
                    next_pos_grid(cur_pos.y.0, local_step) - cur_pos.y.0
                } else {
                    cur_pos.y.0 - prev_pos_grid(cur_pos.y.0, local_step)
                };
                if step_x == step_y {
                    Point::nm(cur_pos.x.0 + dx * step_x, cur_pos.y.0 + dy * step_y)
                } else {
                    continue;
                }
            }
        };
        out.push((next_p, layer_idx, di as u8));
    }
}

fn via_in_pad_escape_points(cur_pos: Point, env: &OctEnvelope) -> [Point; 8] {
    let cx = cur_pos.x.0;
    let cy = cur_pos.y.0;
    let d_ne = Nm(env.u_max - (cx + cy)).half_ceil().0.max(0);
    let d_sw = Nm((cx + cy) - env.u_min).half_ceil().0.max(0);
    let d_se = Nm(env.v_max - (cx - cy)).half_ceil().0.max(0);
    let d_nw = Nm((cx - cy) - env.v_min).half_ceil().0.max(0);
    [
        Point::nm(env.x_max, cy),
        Point::nm(env.x_min, cy),
        Point::nm(cx, env.y_max),
        Point::nm(cx, env.y_min),
        Point::nm(cx + d_ne, cy + d_ne),
        Point::nm(cx - d_sw, cy - d_sw),
        Point::nm(cx + d_se, cy - d_se),
        Point::nm(cx - d_nw, cy + d_nw),
    ]
}

#[inline]
#[expect(clippy::too_many_arguments)]
fn segment_base_cost(
    a: Point,
    b: Point,
    _layer_idx: u8,
    prev_dir: u8,
    next_dir: u8,
    multi_layer: bool,
    prefer_horiz: bool,
    is_power_layer: bool,
    params: &AstarParams,
) -> u64 {
    let mut dist = octilinear_distance_nm(a, b);
    if multi_layer {
        let is_horiz = a.y.0 == b.y.0;
        let is_vert = a.x.0 == b.x.0;
        if (prefer_horiz && is_vert) || (!prefer_horiz && is_horiz) {
            dist *= 1.0 + params.layer_bias_factor.max(0.0);
        }
    }
    let mut cost = dist.round() as u64;
    if is_power_layer {
        // ADR-0015 / #171: configurable +2.0x default soft length surcharge (3x total).
        let mult = 1.0 + params.power_layer_surcharge_factor.max(0.0);
        cost = ((cost as f64) * mult).round() as u64;
    }
    if prev_dir < 8 && prev_dir != next_dir {
        cost = cost.saturating_add(params.bend_cost_nm);
    }
    cost
}

#[inline]
fn dir_of(a: Point, b: Point) -> u8 {
    let sx = (b.x.0 - a.x.0).signum();
    let sy = (b.y.0 - a.y.0).signum();
    for (i, &(dx, dy)) in DIRS8.iter().enumerate() {
        if dx == sx && dy == sy {
            return i as u8;
        }
    }
    8
}

/// Maximum walkaround corners queued per A\* pop from `LockedTrack` / `LockedVia` blockers
/// (prevents O(locked_tracks) walkaround blowup in dense Tier 2/3 seeded recovery without
/// restricting pad/keepout/cutout walkaround).
const MAX_LOCKED_WALKAROUND_POINTS_PER_POP: usize = 32;

fn push_envelope_walkaround(
    env: &OctEnvelope,
    layer_idx: u8,
    seen: &mut FxHashSet<(i64, i64)>,
    out: &mut Vec<(Point, u8)>,
) {
    for corner in env.unique_corners() {
        if seen.insert((corner.x.0, corner.y.0)) {
            out.push((corner, layer_idx));
        }
    }
}

fn push_static_blocker_walkaround(
    static_idx: &StaticIndex<'_>,
    blocker: StaticBlocker,
    width: Nm,
    net: NetId,
    layer_idx: u8,
    seen: &mut FxHashSet<(i64, i64)>,
    out: &mut Vec<(Point, u8)>,
) {
    let board = static_idx.board();
    let half_w_ceil = width.half_ceil().0.max(0);
    let edge_clr = board.rules.edge_clearance.0;

    match blocker {
        StaticBlocker::Pad(pi) => {
            let pad = &board.pads[pi];
            let clr = static_idx.effective_clearance_nm(Some(net), pad.net);
            let layer_id = board.layers[layer_idx as usize].id;
            if let Some(env) =
                OctEnvelope::from_pad_on_layer(pad, layer_id, Nm(half_w_ceil.saturating_add(clr)))
            {
                push_envelope_walkaround(&env, layer_idx, seen, out);
            }
        }
        StaticBlocker::Keepout(ki) => {
            let ko = &board.keepouts[ki];
            if let Some(poly) = &ko.polygon {
                if is_polygon_convex(poly) {
                    if let Some(env) = OctEnvelope::from_convex_polygon(poly, Nm(half_w_ceil)) {
                        push_envelope_walkaround(&env, layer_idx, seen, out);
                    }
                } else {
                    for v in polygon_walkaround_vertices(poly, Nm(half_w_ceil), OffsetSide::Outward)
                    {
                        if seen.insert((v.x.0, v.y.0)) {
                            out.push((v, layer_idx));
                        }
                    }
                }
            } else {
                let env = OctEnvelope::from_rect(ko.rect, Nm(half_w_ceil));
                push_envelope_walkaround(&env, layer_idx, seen, out);
            }
        }
        StaticBlocker::Cutout(ci) => {
            let poly = &board.cutouts[ci];
            let offset = Nm(edge_clr.saturating_add(half_w_ceil));
            if is_polygon_convex(poly) {
                if let Some(env) = OctEnvelope::from_convex_polygon(poly, offset) {
                    push_envelope_walkaround(&env, layer_idx, seen, out);
                }
            } else {
                for v in polygon_walkaround_vertices(poly, offset, OffsetSide::Outward) {
                    if seen.insert((v.x.0, v.y.0)) {
                        out.push((v, layer_idx));
                    }
                }
            }
        }
        StaticBlocker::BoardEdge => {
            if let Some(poly) = &board.outline_polygon {
                let offset = Nm(edge_clr.saturating_add(half_w_ceil));
                for v in polygon_walkaround_vertices(poly, offset, OffsetSide::Inward) {
                    if seen.insert((v.x.0, v.y.0)) {
                        out.push((v, layer_idx));
                    }
                }
            }
        }
        StaticBlocker::LockedTrack(ti) => {
            if out.len() >= MAX_LOCKED_WALKAROUND_POINTS_PER_POP {
                return;
            }
            let lt = &static_idx.locked_tracks()[ti];
            let clr = static_idx.effective_clearance_nm(Some(net), Some(lt.track.net));
            let lt_hw = lt.track.width.half_ceil().0.max(0);
            let env = OctEnvelope::from_segment(
                lt.track.segment(),
                Nm(lt_hw),
                Nm(half_w_ceil.saturating_add(clr)),
            );
            push_envelope_walkaround(&env, layer_idx, seen, out);
        }
        StaticBlocker::LockedVia(vi) => {
            if out.len() >= MAX_LOCKED_WALKAROUND_POINTS_PER_POP {
                return;
            }
            let lv = &static_idx.locked_vias()[vi];
            let clr = static_idx.effective_clearance_nm(Some(net), Some(lv.via.net));
            let lv_r = lv.via.diameter.half_ceil().0.max(0);
            let env = OctEnvelope::from_circle(
                lv.via.position,
                Nm(lv_r),
                Nm(half_w_ceil.saturating_add(clr)),
            );
            push_envelope_walkaround(&env, layer_idx, seen, out);
        }
        StaticBlocker::DrillOverlapPad(_)
        | StaticBlocker::ViaInPad(_)
        | StaticBlocker::DrillOverlapLockedVia(_)
        | StaticBlocker::LockedZone(_) => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spatial::{CoarseBinGrid, DEFAULT_BIN_SIZE_NM};
    use pcb_core::{Board, DesignRules, LayerId, PadShape, Polygon, RouteSeed, Track, Via};

    fn default_params() -> AstarParams {
        AstarParams {
            steiner_pitch_nm: 2_000_000,
            local_steiner_pitch_nm: 500_000,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 2.0,
            heuristic_weight: 1.15,
            max_pops: 20_000,
        }
    }

    fn two_layer_board() -> (Board, NetId, NetId) {
        let mut b =
            Board::builder("astar_unit", Rect::from_mm(0.0, 0.0, 40.0, 40.0)).rules(DesignRules {
                clearance: Nm(150_000),
                trace_width: Nm(200_000),
                via_diameter: Nm(600_000),
                via_drill: Nm(300_000),
                edge_clearance: Nm(250_000),
                ..DesignRules::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        (b.build(), n1, n2)
    }

    fn three_layer_board() -> (Board, NetId, NetId) {
        let mut b = Board::builder("astar_3l", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
            .layers(3)
            .rules(DesignRules {
                clearance: Nm(150_000),
                trace_width: Nm(200_000),
                via_diameter: Nm(600_000),
                via_drill: Nm(300_000),
                edge_clearance: Nm(250_000),
                ..DesignRules::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        (b.build(), n1, n2)
    }

    #[test]
    fn heap_item_deterministic_tie_breaking_min_f_max_g_min_node_idx() {
        let mut heap = BinaryHeap::new();
        // Same f=100: higher g should pop first; for equal (f, g), lower node_idx pops first.
        heap.push(HeapItem {
            f: 100,
            g: 40,
            node_idx: 2,
        });
        heap.push(HeapItem {
            f: 100,
            g: 60,
            node_idx: 5,
        });
        heap.push(HeapItem {
            f: 100,
            g: 60,
            node_idx: 1,
        });
        heap.push(HeapItem {
            f: 90,
            g: 10,
            node_idx: 9,
        });
        heap.push(HeapItem {
            f: 110,
            g: 100,
            node_idx: 0,
        });

        let popped: Vec<HeapItem> = std::iter::from_fn(|| heap.pop()).collect();
        assert_eq!(
            popped,
            vec![
                HeapItem {
                    f: 90,
                    g: 10,
                    node_idx: 9
                },
                HeapItem {
                    f: 100,
                    g: 60,
                    node_idx: 1
                },
                HeapItem {
                    f: 100,
                    g: 60,
                    node_idx: 5
                },
                HeapItem {
                    f: 100,
                    g: 40,
                    node_idx: 2
                },
                HeapItem {
                    f: 110,
                    g: 100,
                    node_idx: 0
                },
            ]
        );
    }

    #[test]
    fn astar_scratch_soft_shrink_cap_64k_and_heap_bytes_accounting() {
        let mut scratch = AstarScratch::new();
        assert_eq!(scratch.heap_bytes(), 0);

        // Grow beyond the 64_000 soft shrink cap (simulating an outlier 100k-pop search).
        let outlier_n = 80_000usize;
        for i in 0..outlier_n {
            scratch.nodes.push(SearchNode {
                pos: Point::nm(i as i64, 0),
                layer_idx: 0,
                parent: u32::MAX,
                g: i as u64,
                dir: 0,
            });
            scratch.open.push(HeapItem {
                f: i as u64,
                g: i as u64,
                node_idx: i as u32,
            });
            scratch.best_g.insert((i as i64, 0, 0), i as u64);
        }

        let peak_bytes = scratch.heap_bytes();
        assert!(peak_bytes > 0);
        assert!(scratch.nodes_capacity() >= outlier_n);
        assert!(scratch.open_capacity() >= outlier_n);
        assert!(scratch.best_g_capacity() >= outlier_n);

        // Soft shrink brings outlier capacities back down toward 64_000 without dropping to 0.
        scratch.clear_for_next_search();
        assert!(scratch.nodes_capacity() <= ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        assert!(scratch.open_capacity() <= ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        // HashMap::shrink_to(64_000) rounds up to the next power-of-two bucket table,
        // which is strictly less than the 80_000-entry peak table.
        assert!(scratch.heap_bytes() < peak_bytes);
        assert!(
            scratch.heap_bytes() > 0,
            "soft shrink retains reusable capacity"
        );
    }

    #[test]
    fn helpers_can_improve_weighted_heuristic_and_dir_of() {
        let mut best_g: FxHashMap<StateKey, u64> = FxHashMap::default();
        let k = (10, 20, 0);
        assert!(can_improve(&best_g, k, 500));
        best_g.insert(k, 500);
        assert!(can_improve(&best_g, k, 499));
        assert!(!can_improve(&best_g, k, 500));
        assert!(!can_improve(&best_g, k, 501));

        assert_eq!(weighted_heuristic(1_000.0, 2.5), 2_500);
        assert_eq!(weighted_heuristic(1_000.0, 0.0), 0);

        let origin = Point::nm(100, 200);
        for (i, &(dx, dy)) in DIRS8.iter().enumerate() {
            let dst = Point::nm(origin.x.0 + dx * 50, origin.y.0 + dy * 50);
            assert_eq!(dir_of(origin, dst), i as u8);
        }
        assert_eq!(dir_of(origin, origin), 8);
    }

    #[test]
    fn segment_base_cost_bias_power_and_bend_boundaries() {
        let mut params = default_params();
        params.layer_bias_factor = 0.25;
        params.bend_cost_nm = 75_000;

        let a = Point::nm(1_000_000, 1_000_000);
        let h_dst = Point::nm(2_000_000, 1_000_000);
        let v_dst = Point::nm(1_000_000, 2_000_000);
        let d_dst = Point::nm(2_000_000, 2_000_000);

        // Single-layer: no layer bias regardless of prefer_horiz.
        assert_eq!(
            segment_base_cost(a, v_dst, 0, 8, 2, false, true, false, &params),
            1_000_000
        );
        assert_eq!(
            segment_base_cost(a, h_dst, 0, 8, 0, false, false, false, &params),
            1_000_000
        );

        // Multi-layer with prefer_horiz=true: vertical gets +25%, horizontal & diagonal get 0%.
        assert_eq!(
            segment_base_cost(a, h_dst, 0, 8, 0, true, true, false, &params),
            1_000_000
        );
        assert_eq!(
            segment_base_cost(a, v_dst, 0, 8, 2, true, true, false, &params),
            1_250_000
        );
        let diag_len = octilinear_distance_nm(a, d_dst).round() as u64;
        assert_eq!(
            segment_base_cost(a, d_dst, 0, 8, 4, true, true, false, &params),
            diag_len
        );

        // Multi-layer with prefer_horiz=false: horizontal gets +25%, vertical & diagonal get 0%.
        assert_eq!(
            segment_base_cost(a, h_dst, 1, 8, 0, true, false, false, &params),
            1_250_000
        );
        assert_eq!(
            segment_base_cost(a, v_dst, 1, 8, 2, true, false, false, &params),
            1_000_000
        );
        assert_eq!(
            segment_base_cost(a, d_dst, 1, 8, 4, true, false, false, &params),
            diag_len
        );

        // Power layer applies 3x multiplier.
        assert_eq!(
            segment_base_cost(a, h_dst, 0, 8, 0, true, true, true, &params),
            3_000_000
        );

        // Bend cost: prev_dir == 8 (root/via) -> no bend; same dir -> no bend; diff dir -> +bend.
        assert_eq!(
            segment_base_cost(a, h_dst, 0, 8, 0, false, true, false, &params),
            1_000_000
        );
        assert_eq!(
            segment_base_cost(a, h_dst, 0, 0, 0, false, true, false, &params),
            1_000_000
        );
        assert_eq!(
            segment_base_cost(a, h_dst, 0, 2, 0, false, true, false, &params),
            1_075_000
        );
    }

    #[test]
    fn steiner_step_and_candidate_emission_exact_lattice_behavior() {
        let params = default_params();
        assert_eq!(
            steiner_step_for_dist(LOCAL_STEP_THRESHOLD_NM - 1.0, &params),
            params.local_steiner_pitch_nm
        );
        assert_eq!(
            steiner_step_for_dist(LOCAL_STEP_THRESHOLD_NM, &params),
            params.steiner_pitch_nm
        );
        assert_eq!(
            steiner_step_for_dist(LOCAL_STEP_THRESHOLD_NM + 1.0, &params),
            params.steiner_pitch_nm
        );

        let step = 500_000;

        // 1. On-lattice point emits all 8 lattice neighbors with exact direction indices.
        let mut out = Vec::new();
        emit_steiner_candidates(Point::nm(1_000_000, 1_500_000), 1, step, &mut out);
        assert_eq!(out.len(), 8);
        for (di, &(dx, dy)) in DIRS8.iter().enumerate() {
            let expected = (
                Point::nm(1_000_000 + dx * step, 1_500_000 + dy * step),
                1u8,
                di as u8,
            );
            assert!(
                out.contains(&expected),
                "missing on-lattice neighbor {expected:?} in {out:?}"
            );
        }

        // 2. Off-lattice point with step_x == step_y along NE/SW: (1.1mm, 1.1mm) on 0.5mm grid.
        out.clear();
        let p_off1 = Point::nm(1_100_000, 1_100_000);
        emit_steiner_candidates(p_off1, 0, step, &mut out);
        assert_eq!(out.len(), 6);
        for dst in [
            Point::nm(1_500_000, 1_100_000), // E
            Point::nm(1_000_000, 1_100_000), // W
            Point::nm(1_100_000, 1_500_000), // N
            Point::nm(1_100_000, 1_000_000), // S
            Point::nm(1_500_000, 1_500_000), // NE
            Point::nm(1_000_000, 1_000_000), // SW
        ] {
            assert!(out.contains(&(dst, 0, dir_of(p_off1, dst))));
        }

        // 3. Off-lattice point with step_x == step_y along SE/NW: (1.1mm, 1.4mm) on 0.5mm grid.
        out.clear();
        let p_off2 = Point::nm(1_100_000, 1_400_000);
        emit_steiner_candidates(p_off2, 0, step, &mut out);
        assert_eq!(out.len(), 6);
        for dst in [
            Point::nm(1_500_000, 1_000_000), // SE
            Point::nm(1_000_000, 1_500_000), // NW
        ] {
            assert!(out.contains(&(dst, 0, dir_of(p_off2, dst))));
        }

        // 4. Half-on-lattice (both on_x && !on_y and !on_x && on_y): only 2 snapping cardinal steps.
        out.clear();
        emit_steiner_candidates(Point::nm(1_000_000, 1_200_000), 0, step, &mut out);
        assert_eq!(out.len(), 2);
        assert!(out.contains(&(Point::nm(1_000_000, 1_500_000), 0, 2)));
        assert!(out.contains(&(Point::nm(1_000_000, 1_000_000), 0, 6)));
        out.clear();
        emit_steiner_candidates(Point::nm(1_200_000, 1_000_000), 0, step, &mut out);
        assert_eq!(out.len(), 2);
        assert!(out.contains(&(Point::nm(1_500_000, 1_000_000), 0, 0)));
        assert!(out.contains(&(Point::nm(1_000_000, 1_000_000), 0, 4)));
    }

    #[test]
    fn via_in_pad_escape_points_exact_eight_rays() {
        let cur = Point::nm(1_000_000, 2_500_000);
        let env = OctEnvelope {
            x_min: 600_000,
            x_max: 1_700_000,
            y_min: 1_900_000,
            y_max: 3_300_000,
            u_min: 2_800_000, // cx+cy = 3_500_000 -> d_sw = ceil(700_000/2) = 350_000
            u_max: 4_400_001, // d_ne = ceil(900_001/2) = 450_001
            v_min: -2_200_001, // cx-cy = -1_500_000 -> d_nw = ceil(700_001/2) = 350_001
            v_max: -700_000,  // d_se = ceil(800_000/2) = 400_000
        };
        let pts = via_in_pad_escape_points(cur, &env);
        assert_eq!(
            pts,
            [
                Point::nm(1_700_000, 2_500_000),
                Point::nm(600_000, 2_500_000),
                Point::nm(1_000_000, 3_300_000),
                Point::nm(1_000_000, 1_900_000),
                Point::nm(1_450_001, 2_950_001),
                Point::nm(650_000, 2_150_000),
                Point::nm(1_400_000, 2_100_000),
                Point::nm(649_999, 2_850_001),
            ]
        );
    }

    #[test]
    fn strict_dynamic_evaluator_tracks_vias_boundaries_and_counters() {
        let (board, n1, n2) = two_layer_board();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);

        // 1. Empty index -> Allow, 0 candidates.
        {
            let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let res = eval.eval_segment(
                Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
                Nm(200_000),
                0,
                n1,
            );
            assert_eq!(res, DynamicEval::Allow { extra_cost_nm: 0 });
            let res_v = eval.eval_via(Point::mm(5.0, 5.0), Nm(600_000), Nm(300_000), 0, 1, n1);
            assert_eq!(res_v, DynamicEval::Allow { extra_cost_nm: 0 });
            assert_eq!(eval.dyn_candidates, 0);
            assert_eq!(eval.dist_calls, 0);
        }

        // 2. Dynamic tracks only (0 vias): same-net allowed, foreign boundary exact, 2-blocker short-circuit.
        let same_t = dyn_idx.insert_track(
            Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
            Nm(200_000),
            0,
            n1,
        );
        {
            let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let res = eval.eval_segment(
                Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
                Nm(200_000),
                0,
                n1,
            );
            assert_eq!(res, DynamicEval::Allow { extra_cost_nm: 0 });
            assert_eq!(eval.dyn_candidates, 1);
            assert_eq!(eval.dist_calls, 0);
        }
        assert!(dyn_idx.remove_track(same_t));

        // Foreign track at y = 2.0mm, width = 300_000 (hw = 150_000).
        // Query width = 200_000 (hw = 100_000), clr = 150_000 -> required center dist = 400_000.
        let t1 = dyn_idx.insert_track(
            Segment::new(
                Point::nm(2_000_000, 2_000_000),
                Point::nm(8_000_000, 2_000_000),
            ),
            Nm(300_000),
            0,
            n2,
        );
        {
            let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            // Exact clearance boundary (400_000 nm): Allowed!
            assert_eq!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(2_000_000, 2_400_000),
                        Point::nm(8_000_000, 2_400_000)
                    ),
                    Nm(200_000),
                    0,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 1);
            assert_eq!(eval.dist_calls, 1);

            // 1 nm inside clearance (399_999 nm): Blocked with exact envelope!
            let res = eval.eval_segment(
                Segment::new(
                    Point::nm(2_000_000, 2_399_999),
                    Point::nm(8_000_000, 2_399_999),
                ),
                Nm(200_000),
                0,
                n1,
            );
            assert!(matches!(res, DynamicEval::Block(Some(_))));
            assert_eq!(eval.dyn_candidates, 2);
            assert_eq!(eval.dist_calls, 2);

            // Via vs foreign track boundary: via_r = 300_000, track_hw = 150_000, clr = 150_000 -> req = 600_000.
            assert_eq!(
                eval.eval_via(
                    Point::nm(5_000_000, 2_600_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval.eval_via(
                    Point::nm(5_000_000, 2_599_999),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Block(None)
            );
            assert_eq!(eval.dyn_candidates, 4);
            assert_eq!(eval.dist_calls, 4);
        }

        // Two overlapping foreign tracks: second track skipped once blocked_env is set.
        let t2 = dyn_idx.insert_track(
            Segment::new(
                Point::nm(2_000_000, 2_050_000),
                Point::nm(8_000_000, 2_050_000),
            ),
            Nm(300_000),
            0,
            n2,
        );
        {
            let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            assert!(matches!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(2_000_000, 2_100_000),
                        Point::nm(8_000_000, 2_100_000)
                    ),
                    Nm(200_000),
                    0,
                    n1,
                ),
                DynamicEval::Block(Some(_))
            ));
            assert_eq!(eval.dyn_candidates, 2);
            assert_eq!(eval.dist_calls, 1);

            assert_eq!(
                eval.eval_via(
                    Point::nm(5_000_000, 2_100_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Block(None)
            );
            assert_eq!(eval.dyn_candidates, 4);
            assert_eq!(eval.dist_calls, 2);
        }
        assert!(dyn_idx.remove_track(t1));
        assert!(dyn_idx.remove_track(t2));

        // 3. Dynamic vias only (0 tracks): same-net, non-spanning, drill-overlap, foreign clearance, 2-blocker.
        let same_v = dyn_idx.insert_via(
            Point::nm(10_000_000, 10_000_000),
            Nm(600_000),
            Nm(300_000),
            0,
            1,
            n1,
        );
        {
            let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            // Same-net via ignored by eval_segment.
            assert_eq!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(9_000_000, 10_000_000),
                        Point::nm(11_000_000, 10_000_000)
                    ),
                    Nm(200_000),
                    0,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 1);
            assert_eq!(eval.dist_calls, 0);

            // Same-net via drill-overlap boundary: drill_r + drill_r = 150_000 + 150_000 = 300_000.
            // At 300_000 (copper overlaps, drills touch): ALLOWED for same-net!
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_300_000, 10_000_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            // At 299_999 (drills overlap): BLOCKED even for same-net!
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_299_999, 10_000_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Block(None)
            );
            assert_eq!(eval.dyn_candidates, 3);
            assert_eq!(eval.dist_calls, 2);
        }
        assert!(dyn_idx.remove_via(same_v));

        // Foreign blind via on layer 1..=1 only: non-spanning for layer 0 segment & layer 0..=0 via!
        let blind_v = dyn_idx.insert_via(
            Point::nm(10_000_000, 10_000_000),
            Nm(600_000),
            Nm(300_000),
            1,
            1,
            n2,
        );
        {
            let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            assert_eq!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(9_000_000, 10_000_000),
                        Point::nm(11_000_000, 10_000_000)
                    ),
                    Nm(200_000),
                    0,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_000_000, 10_000_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    0,
                    n1
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 2);
            assert_eq!(eval.dist_calls, 0);

            // On layer 1: segment vs foreign via exact boundary:
            // seg hw = 100_000, via_r = 300_000, clr = 150_000 -> req = 550_000.
            assert_eq!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(9_000_000, 10_550_000),
                        Point::nm(11_000_000, 10_550_000)
                    ),
                    Nm(200_000),
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert!(matches!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(9_000_000, 10_549_999),
                        Point::nm(11_000_000, 10_549_999)
                    ),
                    Nm(200_000),
                    1,
                    n1,
                ),
                DynamicEval::Block(Some(_))
            ));

            // Foreign via vs via clearance boundary: via_r + dv_r + clr = 300_000 + 300_000 + 150_000 = 750_000.
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_750_000, 10_000_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_749_999, 10_000_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Block(None)
            );
            assert_eq!(eval.dyn_candidates, 6);
            assert_eq!(eval.dist_calls, 4);
        }

        // Second overlapping foreign via on layer 1..=1: verify blocked short-circuit.
        let blind_v2 = dyn_idx.insert_via(
            Point::nm(10_050_000, 10_000_000),
            Nm(600_000),
            Nm(300_000),
            1,
            1,
            n2,
        );
        {
            let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            assert!(matches!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(9_000_000, 10_000_000),
                        Point::nm(11_000_000, 10_000_000)
                    ),
                    Nm(200_000),
                    1,
                    n1,
                ),
                DynamicEval::Block(Some(_))
            ));
            assert_eq!(eval.dyn_candidates, 2);
            assert_eq!(eval.dist_calls, 1);

            assert_eq!(
                eval.eval_via(
                    Point::nm(10_000_000, 10_000_000),
                    Nm(600_000),
                    Nm(300_000),
                    0,
                    1,
                    n1
                ),
                DynamicEval::Block(None)
            );
            assert_eq!(eval.dyn_candidates, 4);
            assert_eq!(eval.dist_calls, 2);
        }
        assert!(dyn_idx.remove_via(blind_v));
        assert!(dyn_idx.remove_via(blind_v2));
    }

    #[test]
    fn walkaround_push_helpers_cover_all_blocker_types_and_deduplicate() {
        let mut b = Board::builder("walkaround_unit", Rect::from_mm(0.0, 0.0, 30.0, 30.0))
            .outline_polygon(Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(30.0, 0.0),
                Point::mm(30.0, 30.0),
                Point::mm(0.0, 30.0),
            ]));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n2),
        );
        b.add_keepout(
            "KO_RECT",
            Rect::from_mm(8.0, 8.0, 10.0, 10.0),
            LayerSet::All,
        );
        b.add_polygon_keepout(
            "KO_CONVEX",
            Polygon::new(vec![
                Point::mm(12.0, 8.0),
                Point::mm(14.0, 8.0),
                Point::mm(13.0, 10.0),
            ]),
            LayerSet::All,
        );
        b.add_polygon_keepout(
            "KO_CONCAVE",
            Polygon::new(vec![
                Point::mm(16.0, 8.0),
                Point::mm(20.0, 8.0),
                Point::mm(20.0, 12.0),
                Point::mm(18.0, 12.0),
                Point::mm(18.0, 10.0),
                Point::mm(16.0, 10.0),
            ]),
            LayerSet::All,
        );
        b.add_cutout(Polygon::new(vec![
            Point::mm(8.0, 14.0),
            Point::mm(10.0, 14.0),
            Point::mm(10.0, 16.0),
            Point::mm(8.0, 16.0),
        ]));
        b.add_cutout(Polygon::new(vec![
            Point::mm(12.0, 14.0),
            Point::mm(16.0, 14.0),
            Point::mm(16.0, 18.0),
            Point::mm(14.0, 18.0),
            Point::mm(14.0, 16.0),
            Point::mm(12.0, 16.0),
        ]));
        let board = b.build();
        let seed = RouteSeed {
            locked_tracks: vec![Track {
                start: Point::mm(5.0, 20.0),
                end: Point::mm(10.0, 20.0),
                width: Nm(201_001),
                layer: LayerId::TOP,
                net: n2,
            }],
            locked_vias: vec![Via {
                position: Point::mm(15.0, 20.0),
                diameter: Nm(601_001),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                net: n2,
            }],
            ..RouteSeed::default()
        };
        let static_idx = StaticIndex::build(&board, &seed).unwrap();

        let env = OctEnvelope::from_rect(Rect::from_mm(1.0, 1.0, 2.0, 2.0), Nm(100_000));
        let mut seen = FxHashSet::default();
        let mut out = Vec::new();
        push_envelope_walkaround(&env, 0, &mut seen, &mut out);
        let first_len = out.len();
        assert!(first_len > 0);
        // Pushing the same envelope again must deduplicate.
        push_envelope_walkaround(&env, 0, &mut seen, &mut out);
        assert_eq!(out.len(), first_len);

        for blocker in [
            StaticBlocker::Pad(0),
            StaticBlocker::Keepout(0),
            StaticBlocker::Keepout(1),
            StaticBlocker::Keepout(2),
            StaticBlocker::Cutout(0),
            StaticBlocker::Cutout(1),
            StaticBlocker::BoardEdge,
            StaticBlocker::LockedTrack(0),
            StaticBlocker::LockedVia(0),
        ] {
            let mut s = FxHashSet::default();
            let mut pts = Vec::new();
            push_static_blocker_walkaround(
                &static_idx,
                blocker,
                Nm(201_001),
                n1,
                0,
                &mut s,
                &mut pts,
            );
            assert!(
                !pts.is_empty(),
                "expected walkaround points for {blocker:?}"
            );
        }
    }

    #[test]
    fn astar_no_endpoints_pop_cap_single_layer_and_three_layer_bias() {
        let (board, n1, _) = three_layer_board();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
        let mut params = default_params();
        params.layer_bias_factor = 0.25;
        let power_mask = [false, false, false];
        let mut counters = AstarCounters::default();

        let src = AstarEndpoint {
            pos: Point::nm(2_000_000, 2_000_000),
            layer_idx: 0,
            tag: 7,
        };
        let dst = AstarEndpoint {
            pos: Point::nm(2_000_000, 7_000_000),
            layer_idx: 0,
            tag: 11,
        };

        // 1. Empty sources or empty targets -> NoEndpoints.
        {
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            assert_eq!(
                run_hybrid_c2_astar(
                    &static_idx,
                    &rails,
                    &mut scratch,
                    &mut hook,
                    n1,
                    Nm(200_000),
                    &[0, 1, 2],
                    &power_mask,
                    &[],
                    &[dst],
                    &params,
                    &mut counters,
                ),
                Err(AstarFailReason::NoEndpoints)
            );
            assert_eq!(
                run_hybrid_c2_astar(
                    &static_idx,
                    &rails,
                    &mut scratch,
                    &mut hook,
                    n1,
                    Nm(200_000),
                    &[0, 1, 2],
                    &power_mask,
                    &[src],
                    &[],
                    &params,
                    &mut counters,
                ),
                Err(AstarFailReason::NoEndpoints)
            );
        }

        // 2. Single routable layer: vertical segment has NO layer bias (cost == 5_000_000) and
        //    direct octilinear target completes in 2 pops with non-lattice endpoint!
        {
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let mut c = AstarCounters::default();
            let mut p2 = params;
            p2.max_pops = 2;
            let dst_non_lattice = AstarEndpoint {
                pos: Point::nm(2_000_000, 7_123_000),
                layer_idx: 0,
                tag: 11,
            };
            let path = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0],
                &power_mask,
                &[src],
                &[dst_non_lattice],
                &p2,
                &mut c,
            )
            .unwrap();
            assert_eq!(path.total_cost_nm, 5_123_000);
            assert_eq!(c.pops, 2);
            assert!(c.pushes >= 2);
        }

        // 3. Three routable layers [0, 1, 2]:
        //    rank 0 (layer 0) prefers horiz -> vertical costs 1.25x
        //    rank 1 (layer 1) prefers vert  -> horizontal costs 1.25x
        //    rank 2 (layer 2) prefers horiz -> vertical costs 1.25x
        for (layer_idx, start, end, expected_cost) in [
            (
                0u8,
                Point::nm(2_000_000, 2_000_000),
                Point::nm(2_000_000, 4_000_000),
                2_500_000u64,
            ),
            (
                1u8,
                Point::nm(2_000_000, 2_000_000),
                Point::nm(4_000_000, 2_000_000),
                2_500_000u64,
            ),
            (
                2u8,
                Point::nm(2_000_000, 2_000_000),
                Point::nm(2_000_000, 4_000_000),
                2_500_000u64,
            ),
        ] {
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let mut c = AstarCounters::default();
            let s = AstarEndpoint {
                pos: start,
                layer_idx,
                tag: 0,
            };
            let t = AstarEndpoint {
                pos: end,
                layer_idx,
                tag: 1,
            };
            let path = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0, 1, 2],
                &power_mask,
                &[s],
                &[t],
                &params,
                &mut c,
            )
            .unwrap();
            assert_eq!(
                path.total_cost_nm, expected_cost,
                "layer {layer_idx} bias mismatch"
            );
        }

        // 4. Same-layer 2-segment dogleg completes in exactly 2 pops (kills t.layer_idx == cur.layer_idx).
        {
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let mut c = AstarCounters::default();
            let mut p2 = params;
            p2.max_pops = 2;
            let s = AstarEndpoint {
                pos: Point::nm(2_000_000, 2_000_000),
                layer_idx: 0,
                tag: 0,
            };
            let t = AstarEndpoint {
                pos: Point::nm(3_500_000, 2_300_000),
                layer_idx: 0,
                tag: 1,
            };
            let path = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0],
                &power_mask,
                &[s],
                &[t],
                &p2,
                &mut c,
            )
            .unwrap();
            assert_eq!(path.chain.len(), 3);
            assert_eq!(c.pops, 2);
            assert!(c.pushes >= 2);
        }

        // 5. PopCap returns Err(PopCap) when max_pops == 1 and target != source.
        {
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let mut c = AstarCounters::default();
            let mut p1 = params;
            p1.max_pops = 1;
            let res = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0],
                &power_mask,
                &[src],
                &[dst],
                &p1,
                &mut c,
            );
            assert_eq!(res, Err(AstarFailReason::PopCap));
            assert_eq!(c.pops, 1);
        }
    }

    #[test]
    fn astar_walkaround_cross_layer_dogleg_tht_and_via_in_pad_paths() {
        // 1. Static foreign pad blocking direct path forces BOTH dogleg and octilinear walkaround
        //    (pads do not emit corridor rails, and steiner_pitch=50mm disables lattice detours).
        {
            let mut b = Board::builder("walkaround_astar", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
                .rules(DesignRules {
                    clearance: Nm(150_000),
                    trace_width: Nm(200_000),
                    via_diameter: Nm(600_000),
                    via_drill: Nm(300_000),
                    edge_clearance: Nm(250_000),
                    ..DesignRules::default()
                });
            let n1 = b.add_net("N1");
            let n2 = b.add_net("N2");
            b.add_smd_rect_pad(
                "BLK_PAD",
                Point::mm(10.0, 10.0),
                Nm::from_mm(4.0),
                Nm::from_mm(4.0),
                LayerId::TOP,
                Some(n2),
            );
            let board = b.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let rails = EscapeRails::build(&board);
            let mut scratch = AstarScratch::new();
            let mut dyn_idx =
                CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let mut params = default_params();
            params.steiner_pitch_nm = 50_000_000;
            params.local_steiner_pitch_nm = 50_000_000;

            // 1a. Dogleg walkaround: (4, 10) -> (16, 10) around pad at (10, 10).
            //     Hugging pad costs < 16mm; detouring to board edge costs > 25mm.
            let mut c = AstarCounters::default();
            let path = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0],
                &[false, false],
                &[AstarEndpoint {
                    pos: Point::mm(4.0, 10.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                &[AstarEndpoint {
                    pos: Point::mm(16.0, 10.0),
                    layer_idx: 0,
                    tag: 1,
                }],
                &params,
                &mut c,
            )
            .unwrap();
            assert!(
                path.total_cost_nm < 16_000_000,
                "expected pad-hugging dogleg walkaround, got cost {}",
                path.total_cost_nm
            );

            // 1b. Octilinear walkaround: source aligned with a corner's exact `x`,
            //     so with max_pops = 1 the vertical segment to that corner MUST be pushed
            //     by the octilinear walkaround branch!
            let pad_env =
                OctEnvelope::from_pad(&board.pads[0], Nm(Nm(200_000).half_ceil().0 + 150_000));
            let oct_corner = pad_env
                .unique_corners()
                .into_iter()
                .find(|p| p.x.0 == pad_env.x_min && p.y.0 < 10_000_000)
                .expect("expected bottom-left corner on pad_env.x_min");
            let mut c2 = AstarCounters::default();
            let mut p_two = params;
            p_two.max_pops = 2;
            let _ = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0],
                &[false, false],
                &[AstarEndpoint {
                    pos: Point::nm(oct_corner.x.0, 7_000_000),
                    layer_idx: 0,
                    tag: 0,
                }],
                &[AstarEndpoint {
                    pos: Point::nm(pad_env.x_max, 13_000_000),
                    layer_idx: 0,
                    tag: 1,
                }],
                &p_two,
                &mut c2,
            );
            assert!(
                scratch
                    .best_g
                    .contains_key(&(oct_corner.x.0, oct_corner.y.0, 0)),
                "expected octilinear walkaround to push {oct_corner:?}"
            );
        }

        // 2. Cross-layer dogleg where one mid->tp segment is blocked on target layer:
        //    blocked mid must NOT be pushed onto `open`.
        {
            let mut b = Board::builder("cross_layer_dogleg", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
            let n1 = b.add_net("N1");
            let n2 = b.add_net("N2");
            // Block ALL dogleg mid->tp legs on layer 1 (BOTTOM) by placing a foreign pad on (6, 4) -> (10, 6)
            // and (8, 6) -> (10, 6) -> wait: block just one mid (8, 4) -> (10, 6) by placing pad at (9, 5).
            b.add_smd_circle_pad(
                "BLK",
                Point::mm(9.0, 5.0),
                Nm::from_mm(1.0),
                LayerId::BOTTOM,
                Some(n2),
            );
            let board = b.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let rails = EscapeRails::build(&board);
            let mut scratch = AstarScratch::new();
            let mut dyn_idx =
                CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let mut params = default_params();
            params.steiner_pitch_nm = 50_000_000;
            params.local_steiner_pitch_nm = 50_000_000;
            // With max_pops = 1, only the source (4, 4, L0) is expanded.
            // Dogleg mids from (4, 4) to (10, 6) are:
            //   mid0 = (8, 4): (8, 4)->(10, 6) passes through (9, 5) -> BLOCKED on L1!
            //   mid1 = (6, 6): (6, 6)->(10, 6) is CLEAR on L1!
            // Unmutated (`&&`): only mid1 is pushed (plus via + 4 board-edge rails).
            // Mutated (`||`): BOTH mid0 and mid1 are pushed (+1 extra push)!
            let mut c = AstarCounters::default();
            params.max_pops = 2;
            let _ = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0, 1],
                &[false, false],
                &[AstarEndpoint {
                    pos: Point::mm(4.0, 4.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                &[AstarEndpoint {
                    pos: Point::mm(10.0, 6.0),
                    layer_idx: 1,
                    tag: 1,
                }],
                &params,
                &mut c,
            );
            assert!(
                !scratch.best_g.contains_key(&(8_000_000, 4_000_000, 0)),
                "blocked cross-layer dogleg mid (8, 4) should not be emitted"
            );
            assert!(
                scratch.best_g.contains_key(&(6_000_000, 6_000_000, 0)),
                "clear cross-layer dogleg mid (6, 6) should be emitted"
            );
        }

        // 3. THT pad spanning only [TOP, INNER1] on 3-layer board must NOT allow free transition to BOTTOM.
        {
            let mut b =
                Board::builder("tht_partial_span", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(3);
            let n1 = b.add_net("N1");
            b.add_pad(
                "THT1",
                Point::mm(5.0, 5.0),
                PadShape::Circle {
                    diameter: Nm::from_mm(1.2),
                },
                0,
                LayerSet::Some(vec![LayerId::TOP, LayerId(1)]),
                Some(n1),
                Some(Nm::from_mm(0.6)),
            );
            let board = b.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let rails = EscapeRails::build(&board);
            let mut scratch = AstarScratch::new();
            let mut dyn_idx =
                CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let params = default_params();

            // Free transition TOP -> INNER1 at THT pad: 0 vias, 0 cost!
            let mut c = AstarCounters::default();
            let path_free = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0, 1, 2],
                &[false, false, false],
                &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 1,
                    tag: 1,
                }],
                &params,
                &mut c,
            )
            .unwrap();
            assert!(path_free.vias.is_empty());
            assert_eq!(path_free.total_cost_nm, 0);
            assert!(c.pushes >= 2);

            // Transition TOP -> BOTTOM from same THT pad MUST synthesize a via off-pad (cost >= via_cost_nm)!
            let mut c2 = AstarCounters::default();
            let path_via = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0, 1, 2],
                &[false, false, false],
                &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                &[AstarEndpoint {
                    pos: Point::mm(8.0, 5.0),
                    layer_idx: 2,
                    tag: 1,
                }],
                &params,
                &mut c2,
            )
            .unwrap();
            assert!(!path_via.vias.is_empty());
            assert!(path_via.total_cost_nm >= params.via_cost_nm);
        }

        // 4. ViaInPad escape: SMD pad with allow_via_in_pad=false must step off pad before dropping via.
        {
            let mut b = Board::builder("via_in_pad_escape", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
                .rules(DesignRules {
                    allow_via_in_pad: false,
                    clearance: Nm(150_000),
                    trace_width: Nm(200_000),
                    via_diameter: Nm(600_000),
                    via_drill: Nm(300_000),
                    ..DesignRules::default()
                });
            let n1 = b.add_net("N1");
            b.add_smd_circle_pad(
                "SMD1",
                Point::mm(5.0, 5.0),
                Nm::from_mm(1.0),
                LayerId::TOP,
                Some(n1),
            );
            let board = b.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let rails = EscapeRails::build(&board);
            let mut scratch = AstarScratch::new();
            let mut dyn_idx =
                CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
            let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
            let mut params = default_params();
            params.steiner_pitch_nm = 10_000_000;
            params.local_steiner_pitch_nm = 10_000_000;
            let mut c = AstarCounters::default();
            let path = run_hybrid_c2_astar(
                &static_idx,
                &rails,
                &mut scratch,
                &mut hook,
                n1,
                Nm(200_000),
                &[0, 1],
                &[false, false],
                &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 1,
                    tag: 1,
                }],
                &params,
                &mut c,
            )
            .unwrap();
            assert_eq!(path.vias.len(), 1);
            assert_ne!(path.vias[0], Point::mm(5.0, 5.0));
            assert!(c.pushes >= 4);
        }
    }

    #[test]
    fn astar_skips_stale_heap_entries_and_avoids_redundant_via_checks() {
        // 1. Stale heap entry: push (4, 2) with g=7mm (f=11mm), then improve (4, 2) via (4, 4)
        //    to g~4.88mm (f~8.88mm), and penalize reaching (8, 2) so the stale (4, 2) entry
        //    is popped BEFORE (8, 2). With `<`, the stale entry is skipped without incrementing
        //    `counters.pops`.
        struct StaleEntryHook;
        impl DynamicCostHook for StaleEntryHook {
            fn eval_segment(&mut self, seg: Segment, _w: Nm, _l: u8, _net: NetId) -> DynamicEval {
                if seg.start == Point::mm(2.0, 2.0) && seg.end == Point::mm(4.0, 2.0) {
                    DynamicEval::Allow {
                        extra_cost_nm: 5_000_000,
                    }
                } else if seg.end == Point::mm(8.0, 2.0) {
                    DynamicEval::Allow {
                        extra_cost_nm: 10_000_000,
                    }
                } else {
                    DynamicEval::Allow { extra_cost_nm: 0 }
                }
            }
            fn eval_via(
                &mut self,
                _p: Point,
                _d: Nm,
                _dr: Nm,
                _lo: u8,
                _hi: u8,
                _n: NetId,
            ) -> DynamicEval {
                DynamicEval::Allow { extra_cost_nm: 0 }
            }
        }

        let (board, n1, _) = two_layer_board();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut hook = StaleEntryHook;
        let mut params = default_params();
        params.heuristic_weight = 1.0;
        params.steiner_pitch_nm = 2_000_000;
        params.local_steiner_pitch_nm = 2_000_000;
        let mut c = AstarCounters::default();
        let path = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook,
            n1,
            Nm(200_000),
            &[0],
            &[false, false],
            &[AstarEndpoint {
                pos: Point::mm(2.0, 2.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(8.0, 2.0),
                layer_idx: 0,
                tag: 1,
            }],
            &params,
            &mut c,
        )
        .unwrap();
        assert_eq!(path.chain.last().copied(), Some((Point::mm(8.0, 2.0), 0)));
        // Every popped state must be unique (stale heap entries skipped), so pops <= best_g.len().
        assert!(
            (c.pops as usize) <= scratch.best_g.len(),
            "stale heap entry was counted as a pop"
        );
        // Tight exact pop count: mutating `<` to `>` pops stale (4, 2) and increments `c.pops`.
        assert_eq!(c.pops, 29);

        // 2. Redundant via check avoidance: block all layer-0 segments so A* MUST drop a via
        //    at (5, 5) to layer 1 and then pop (5, 5, layer 1). Popping (5, 5, layer 1) must
        //    NOT re-invoke `eval_via` at (5, 5) because layer 0 already has lower best_g.
        struct ViaCountHook {
            via_calls_at_src: usize,
        }
        impl DynamicCostHook for ViaCountHook {
            fn eval_segment(
                &mut self,
                _seg: Segment,
                _w: Nm,
                layer_idx: u8,
                _net: NetId,
            ) -> DynamicEval {
                if layer_idx == 0 {
                    DynamicEval::Block(None)
                } else {
                    DynamicEval::Allow { extra_cost_nm: 0 }
                }
            }
            fn eval_via(
                &mut self,
                pos: Point,
                _d: Nm,
                _dr: Nm,
                _lo: u8,
                _hi: u8,
                _n: NetId,
            ) -> DynamicEval {
                if pos == Point::mm(5.0, 5.0) {
                    self.via_calls_at_src += 1;
                }
                DynamicEval::Allow { extra_cost_nm: 0 }
            }
        }

        let mut via_hook = ViaCountHook {
            via_calls_at_src: 0,
        };
        let mut p_via = default_params();
        p_via.steiner_pitch_nm = 50_000_000;
        p_via.local_steiner_pitch_nm = 50_000_000;
        let mut c2 = AstarCounters::default();
        let path_v = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut via_hook,
            n1,
            Nm(200_000),
            &[0, 1],
            &[false, false],
            &[AstarEndpoint {
                pos: Point::mm(5.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(7.0, 5.0),
                layer_idx: 1,
                tag: 1,
            }],
            &p_via,
            &mut c2,
        )
        .unwrap();
        assert_eq!(path_v.vias.len(), 1);
        assert_eq!(via_hook.via_calls_at_src, 1);
    }

    #[test]
    fn layer_aware_heuristic_long_range_dogleg_guard_and_via_in_pad_center_guard() {
        use pcb_core::{DesignRules, LayerId, Rect, RouteSeed};

        // 1. Layer-aware heuristic: 2-layer board with sources on L0 & L1 at (2, 5) and target on
        //    L1 at (6, 5). L1 must be popped first (0 vias, 2 pops total).
        let mut b =
            Board::builder("h_layer", Rect::from_mm(0.0, 0.0, 30.0, 15.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                allow_via_in_pad: false,
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n_blk = b.add_net("BLK");
        // Put a THT pad at (2, 10) for free-transition heuristic check.
        b.add_tht_pad(
            "T1",
            Point::mm(2.0, 10.0),
            Nm::from_um(1000),
            Nm::from_um(500),
            Some(n1),
        );
        // Put an SMD pad on L0 at (15, 10) for ViaInPad center-guard check.
        b.add_smd_rect_pad(
            "S1",
            Point::mm(15.0, 10.0),
            Nm::from_mm(2.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(n1),
        );
        // Put a blocking pad at (10, 5) on L0 for long-range dogleg pop>1 check.
        b.add_smd_rect_pad(
            "B1",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n_blk),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let params = AstarParams {
            steiner_pitch_nm: 2_000_000,
            local_steiner_pitch_nm: 500_000,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 2.0,
            heuristic_weight: 1.15,
            max_pops: 5_000,
        };

        // 1a. Same-layer target on L1 with sources on L0 & L1: pops L1 first -> 0 vias, 2 pops.
        let mut c1 = AstarCounters::default();
        let mut hook1 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p1 = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook1,
            n1,
            Nm(200_000),
            &[0, 1],
            &[false, false],
            &[
                AstarEndpoint {
                    pos: Point::mm(2.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                },
                AstarEndpoint {
                    pos: Point::mm(2.0, 5.0),
                    layer_idx: 1,
                    tag: 1,
                },
            ],
            &[AstarEndpoint {
                pos: Point::mm(6.0, 5.0),
                layer_idx: 1,
                tag: 0,
            }],
            &params,
            &mut c1,
        )
        .unwrap();
        assert!(p1.vias.is_empty());
        assert_eq!(c1.pops, 2);

        // 1b. THT pad at (2, 10) on L0 -> target on L1 at (6, 10): on_tht gives 0 layer penalty
        //     at root, so it transitions immediately at (2, 10) -> 3 pops, 0 vias.
        let mut c1b = AstarCounters::default();
        let mut hook1b = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p1b = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook1b,
            n1,
            Nm(200_000),
            &[0, 1],
            &[false, false],
            &[
                AstarEndpoint {
                    pos: Point::mm(2.0, 10.0),
                    layer_idx: 0,
                    tag: 0,
                },
                AstarEndpoint {
                    pos: Point::mm(2.0, 8.0),
                    layer_idx: 0,
                    tag: 1,
                },
            ],
            &[AstarEndpoint {
                pos: Point::mm(6.0, 10.0),
                layer_idx: 1,
                tag: 0,
            }],
            &params,
            &mut c1b,
        )
        .unwrap();
        assert!(p1b.vias.is_empty());
        assert_eq!(p1b.source_tag, 0);
        assert_eq!(c1b.pops, 3);

        // 2. Long-range (>12 mm) direct dogleg works on pop 1 (2 pops for 20 mm open shot),
        //    and at exact 12.0 mm on pop > 1 is allowed (not skipped by `>`).
        let mut c2 = AstarCounters::default();
        let mut hook2 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p2 = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook2,
            n1,
            Nm(200_000),
            &[1],
            &[false, false],
            &[AstarEndpoint {
                pos: Point::mm(2.0, 5.0),
                layer_idx: 1,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(22.0, 5.0),
                layer_idx: 1,
                tag: 0,
            }],
            &params,
            &mut c2,
        )
        .unwrap();
        assert_eq!(p2.chain.len(), 2);
        assert_eq!(c2.pops, 2);

        // Pop 1 blocked at (4, 5) -> (20, 5) (dist 16mm > 12mm); pop 2 at (6, 5) is at 14mm > 12mm
        // so `local_pops > 1` skips long-range dogleg on pop 2 (kills `> -> <` and `> -> ==`).
        let mut c2b = AstarCounters::default();
        let mut hook2b = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p2b = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook2b,
            n1,
            Nm(200_000),
            &[0],
            &[false, false],
            &[AstarEndpoint {
                pos: Point::mm(4.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(20.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            &params,
            &mut c2b,
        )
        .unwrap();
        assert!(!p2b.chain.is_empty());
        assert_eq!(c2b.pops, 3);

        // Exact 12.0 mm boundary on pop 2: source (4, 3) -> target (18, 5) (dist = 14.828mm > 12mm).
        // Put a single-layer board with a blocker on (4, 3)->(18, 5) doglegs so pop 2 reaches
        // (6, 5) at exact 12.0 mm from (18, 5): `>` allows direct dogleg (3 pops), `>=` skips it!
        let mut b_eq12 =
            Board::builder("eq12", Rect::from_mm(0.0, 0.0, 25.0, 12.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let neq = b_eq12.add_net("NEQ");
        let nblk2 = b_eq12.add_net("BLK2");
        // Block both doglegs from (4, 3) to (18, 5): dogleg 1 mid=(16, 3), dogleg 2 mid=(6, 5)
        // Put blocker at (10, 3) (blocks (4,3)->(16,3)) and (5, 4) (blocks (4,3)->(6,5)), leaving
        // (4,3)->(4,5)->(6,5) open so (6,5) is at exact 12.0 mm from (18,5)!
        b_eq12.add_smd_rect_pad(
            "X1",
            Point::mm(10.0, 3.0),
            Nm::from_mm(1.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(nblk2),
        );
        b_eq12.add_smd_rect_pad(
            "X2",
            Point::mm(5.0, 4.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(nblk2),
        );
        let board_eq12 = b_eq12.build();
        let sidx_eq12 = StaticIndex::build(&board_eq12, &RouteSeed::default()).unwrap();
        let rails_eq12 = EscapeRails::build(&board_eq12);
        let mut didx_eq12 = CoarseBinGrid::with_default_bin_size(board_eq12.outline, 2);
        let mut ceq = AstarCounters::default();
        let mut hook_eq = StrictDynamicEvaluator::new(&sidx_eq12, &mut didx_eq12);
        let peq = run_hybrid_c2_astar(
            &sidx_eq12,
            &rails_eq12,
            &mut scratch,
            &mut hook_eq,
            neq,
            Nm(200_000),
            &[0],
            &[false, false],
            &[AstarEndpoint {
                pos: Point::mm(4.0, 3.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(18.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            &params,
            &mut ceq,
        )
        .unwrap();
        assert_eq!(peq.chain.last().copied(), Some((Point::mm(18.0, 5.0), 0)));
        assert_eq!(ceq.pops, 3);

        // 3. ViaInPad center guard: starting at SMD pad S1 center (15.0, 10.0) on L0 with target
        //    directly below at (15.0, 10.0) on L1 uses `via_in_pad_escape_points` in 4 pops;
        //    mutating `!=` to `==` skips `via_in_pad_escape_points` at center and changes pops.
        let mut c3_center = AstarCounters::default();
        let mut hook3c = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let vip_params = AstarParams {
            steiner_pitch_nm: 10_000_000,
            local_steiner_pitch_nm: 10_000_000,
            ..params
        };
        let p3c = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook3c,
            n1,
            Nm(200_000),
            &[0, 1],
            &[false, false],
            &[AstarEndpoint {
                pos: Point::mm(15.0, 10.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(15.0, 10.0),
                layer_idx: 1,
                tag: 0,
            }],
            &vip_params,
            &mut c3_center,
        )
        .unwrap();
        assert_eq!(p3c.vias.len(), 1);
        // Via-in-pad escape from center puts the via at pad_half(1.0) + via_r(0.3) + 1nm outward snap.
        assert_eq!(
            p3c.vias[0].distance_nm(Point::mm(15.0, 10.0)).round() as i64,
            1_300_001
        );

        // Direct unit checks on dogleg skip & via-in-pad center-escape predicates.
        assert!(!skip_direct_dogleg(
            0,
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0)
        ));
        assert!(!skip_direct_dogleg(
            1,
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0)
        ));
        assert!(!skip_direct_dogleg(
            2,
            Point::mm(0.0, 0.0),
            Point::mm(12.0, 0.0)
        ));
        assert!(skip_direct_dogleg(
            2,
            Point::nm(0, 0),
            Point::nm(12_000_001, 0)
        ));
        assert!(allow_via_in_pad_escape(
            Point::mm(5.0, 5.0),
            Point::mm(5.0, 5.0)
        ));
        assert!(!allow_via_in_pad_escape(
            Point::mm(5.1, 5.0),
            Point::mm(5.0, 5.0)
        ));
    }

    #[test]
    fn trunk_target_helpers_and_astar_plane_trunk_same_layer_and_cross_layer_entry() {
        use pcb_core::{FilledPolygon, Layer, LayerRole};

        // 1. Direct tests for TrunkTarget::contains_point, octilinear_dist_to_rect_nm,
        //    and allow_cross_layer_dogleg_mid.
        let fp = FilledPolygon {
            outer: Polygon::from_rect(Rect::from_mm(10.0, 10.0, 20.0, 20.0)),
            holes: vec![Polygon::from_rect(Rect::from_mm(13.0, 13.0, 17.0, 17.0))],
        };
        let ip = IndexedFilledPolygon::new(&fp);
        let tt = TrunkTarget {
            layer_idx: 1,
            allow_same_layer_entry: false,
            bbox: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
            polys: std::slice::from_ref(&ip),
        };
        assert!(tt.contains_point(Point::mm(11.0, 11.0)));
        assert!(!tt.contains_point(Point::mm(15.0, 15.0))); // inside hole
        assert!(!tt.contains_point(Point::mm(5.0, 5.0))); // outside bbox

        let r = Rect::from_mm(10.0, 10.0, 20.0, 20.0);
        assert_eq!(octilinear_dist_to_rect_nm(Point::mm(15.0, 15.0), r), 0.0);
        assert!((octilinear_dist_to_rect_nm(Point::mm(5.0, 15.0), r) - 5_000_000.0).abs() < 1.0);
        assert!(
            (octilinear_dist_to_rect_nm(Point::mm(5.0, 5.0), r)
                - 5_000_000.0 * std::f64::consts::SQRT_2)
                .abs()
                < 10.0
        );

        assert_eq!(
            trunk_bbox_dist_if_applicable(Point::mm(15.0, 15.0), r, false),
            Some(0.0)
        );
        assert_eq!(
            trunk_bbox_dist_if_applicable(Point::mm(15.0, 15.0), r, true),
            None
        );
        assert!(
            trunk_bbox_dist_if_applicable(Point::mm(5.0, 15.0), r, true).is_some_and(|d| d > 0.0)
        );
        assert_eq!(
            trunk_heuristic_layer_penalty(1, 1, true, false, 2_250_000),
            0
        );
        assert_eq!(
            trunk_heuristic_layer_penalty(1, 1, false, false, 2_250_000),
            2_250_000
        );
        assert_eq!(
            trunk_heuristic_layer_penalty(1, 0, true, false, 2_250_000),
            2_250_000
        );
        assert_eq!(
            trunk_heuristic_layer_penalty(1, 0, false, true, 2_250_000),
            0
        );

        assert!(is_cross_layer_non_routable_trunk(
            &tt,
            0,
            Point::mm(11.0, 11.0),
            &[0, 2]
        ));
        assert!(!is_cross_layer_non_routable_trunk(
            &tt,
            1,
            Point::mm(11.0, 11.0),
            &[0, 2]
        ));
        assert!(!is_cross_layer_non_routable_trunk(
            &tt,
            0,
            Point::mm(11.0, 11.0),
            &[0, 1, 2]
        ));
        assert!(!is_cross_layer_non_routable_trunk(
            &tt,
            0,
            Point::mm(15.0, 15.0),
            &[0, 2]
        ));

        assert!(allow_cross_layer_dogleg_mid(
            4,
            2,
            0,
            Point::nm(1, 1),
            500_000,
            false
        ));
        assert!(allow_cross_layer_dogleg_mid(
            5,
            1,
            0,
            Point::nm(1, 1),
            500_000,
            true
        ));
        assert!(!allow_cross_layer_dogleg_mid(
            5,
            1,
            0,
            Point::nm(1, 1),
            500_000,
            false
        ));
        assert!(allow_cross_layer_dogleg_mid(
            5,
            2,
            8,
            Point::nm(1, 1),
            500_000,
            true
        ));
        assert!(allow_cross_layer_dogleg_mid(
            5,
            2,
            0,
            Point::nm(500_000, 1_000_000),
            500_000,
            true
        ));
        assert!(!allow_cross_layer_dogleg_mid(
            5,
            2,
            0,
            Point::nm(500_001, 1_000_000),
            500_000,
            true
        ));
        assert!(!allow_cross_layer_dogleg_mid(
            5,
            2,
            0,
            Point::nm(500_000, 1_000_001),
            500_000,
            true
        ));

        // 2. 3-layer board: F.Cu (0, Signal), In1.Cu (1, Power), B.Cu (2, Signal).
        let mut b = Board::builder("astar_trunks", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                clearance: Nm(150_000),
                trace_width: Nm(200_000),
                via_diameter: Nm(600_000),
                via_drill: Nm(300_000),
                edge_clearance: Nm(250_000),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        b.add_tht_pad(
            "T1",
            Point::mm(12.0, 12.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(n1),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut dyn_idx = CoarseBinGrid::new(board.outline, 3, DEFAULT_BIN_SIZE_NM);
        let mut scratch = AstarScratch::new();
        let params = default_params();

        // 2a. Cross-layer drop-via into Power PlaneTrunk with empty explicit targets.
        let mut c_drop = AstarCounters::default();
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p_drop = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook,
            n1,
            Nm(200_000),
            &[0],
            &[false, true, false],
            &[AstarEndpoint {
                pos: Point::mm(4.0, 11.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[],
            std::slice::from_ref(&tt),
            &params,
            &mut c_drop,
        )
        .unwrap();
        assert_eq!(p_drop.target_tag, usize::MAX);
        assert_eq!(p_drop.vias.len(), 1);
        assert!(tt.contains_point(p_drop.vias[0]));
        assert_eq!(p_drop.chain.last().unwrap().1, 1);
        // Must not waste via narrowphase checks on nodes outside the trunk (kills `&&` -> `||`
        // in `any_trunk_beneficial`).
        assert!(
            c_drop.narrowphase.aabb_queries < 40,
            "unexpected extra via queries outside trunk: {}",
            c_drop.narrowphase.aabb_queries
        );

        // 2a-ii. Source inside the hole of `tt` (dist to bbox == 0) with an explicit target
        //        just outside the hole: `has_explicit_targets = !targets.is_empty()` must keep
        //        h_fn guided toward the explicit target (kills `delete !` on `has_explicit_targets`).
        let mut c_hole = AstarCounters::default();
        let mut hook_h = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p_hole = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook_h,
            n1,
            Nm(200_000),
            &[0],
            &[false, true, false],
            &[AstarEndpoint {
                pos: Point::mm(15.0, 15.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(18.0, 15.0),
                layer_idx: 1,
                tag: 0,
            }],
            std::slice::from_ref(&tt),
            &params,
            &mut c_hole,
        )
        .unwrap();
        assert_eq!(p_hole.vias.len(), 1);
        assert!(
            c_hole.pops <= 4,
            "expected guided search out of hole in <= 4 pops, got {}",
            c_hole.pops
        );

        // 2a-iii. 5-target cross-layer dogleg where `mid` is a legal non-THT via site
        //         (kills `||` -> `&&` between `tht_layers.contains_key` and `check_via_static`).
        let five_targets = [
            AstarEndpoint {
                pos: Point::mm(9.0, 14.0),
                layer_idx: 2,
                tag: 0,
            },
            AstarEndpoint {
                pos: Point::mm(25.0, 18.0),
                layer_idx: 2,
                tag: 1,
            },
            AstarEndpoint {
                pos: Point::mm(26.0, 18.0),
                layer_idx: 2,
                tag: 2,
            },
            AstarEndpoint {
                pos: Point::mm(27.0, 18.0),
                layer_idx: 2,
                tag: 3,
            },
            AstarEndpoint {
                pos: Point::mm(28.0, 18.0),
                layer_idx: 2,
                tag: 4,
            },
        ];
        let mut c_five = AstarCounters::default();
        let mut hook_5 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p_five = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook_5,
            n1,
            Nm(200_000),
            &[0, 2],
            &[false, true, false],
            &[AstarEndpoint {
                pos: Point::mm(4.0, 11.0),
                layer_idx: 0,
                tag: 0,
            }],
            &five_targets,
            &[],
            &params,
            &mut c_five,
        )
        .unwrap();
        assert_eq!(p_five.vias.len(), 1);
        assert!(
            c_five.pops <= 4,
            "expected direct cross-layer dogleg mid in <= 4 pops, got {}",
            c_five.pops
        );

        // 2b. Cross-layer non-octilinear dogleg to explicit target on non-routable Power layer 1.
        let mut c_dog = AstarCounters::default();
        let mut hook2 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p_dog = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook2,
            n1,
            Nm(200_000),
            &[0],
            &[false, true, false],
            &[AstarEndpoint {
                pos: Point::mm(4.0, 10.5),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(11.0, 12.0),
                layer_idx: 1,
                tag: 7,
            }],
            std::slice::from_ref(&tt),
            &params,
            &mut c_dog,
        )
        .unwrap();
        assert_eq!(p_dog.vias.len(), 1);
        assert!(tt.contains_point(p_dog.vias[0]));

        // 2c. Free THT transition from L0 directly into Power PlaneTrunk on L1 (0 vias, 0 cost).
        let mut c_tht = AstarCounters::default();
        let mut hook3 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p_tht = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook3,
            n1,
            Nm(200_000),
            &[0],
            &[false, true, false],
            &[AstarEndpoint {
                pos: Point::mm(12.0, 12.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[],
            std::slice::from_ref(&tt),
            &params,
            &mut c_tht,
        )
        .unwrap();
        assert!(p_tht.vias.is_empty());
        assert_eq!(p_tht.total_cost_nm, 0);
        assert_eq!(p_tht.chain.last().unwrap().1, 1);

        // 2d. Same-layer direct entry into Signal PlaneTrunk on L0 (0 vias).
        let tt_sig = TrunkTarget {
            layer_idx: 0,
            allow_same_layer_entry: true,
            bbox: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
            polys: std::slice::from_ref(&ip),
        };
        let mut c_same = AstarCounters::default();
        let mut hook4 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p_same = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook4,
            n1,
            Nm(200_000),
            &[0, 2],
            &[false, true, false],
            &[AstarEndpoint {
                pos: Point::mm(4.0, 11.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[],
            &[tt_sig],
            &params,
            &mut c_same,
        )
        .unwrap();
        assert!(p_same.vias.is_empty());
        assert_eq!(p_same.chain.last().unwrap().1, 0);
        assert!(ip.contains_point(p_same.chain.last().unwrap().0));

        // 2e. Multi-layer (`&[0, 2]`) with both L0 and L2 seeded at (4,4) (so `any_routable_beneficial`
        //     is false) and Power PlaneTrunk `tt` outside (4,4) must NOT run via narrowphase
        //     (kills `is_cross_layer_non_routable_trunk && can_improve` -> `||`).
        let both_src = [
            AstarEndpoint {
                pos: Point::mm(4.0, 4.0),
                layer_idx: 0,
                tag: 0,
            },
            AstarEndpoint {
                pos: Point::mm(4.0, 4.0),
                layer_idx: 2,
                tag: 1,
            },
        ];
        let mut c_no_via = AstarCounters::default();
        let mut hook5 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let p_no_via = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook5,
            n1,
            Nm(200_000),
            &[0, 2],
            &[false, true, false],
            &both_src,
            &[AstarEndpoint {
                pos: Point::mm(6.0, 4.0),
                layer_idx: 0,
                tag: 0,
            }],
            std::slice::from_ref(&tt),
            &params,
            &mut c_no_via,
        )
        .unwrap();
        assert!(p_no_via.vias.is_empty());
        let mut c_base = AstarCounters::default();
        let mut hook5b = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let _ = run_hybrid_c2_astar_with_trunks(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook5b,
            n1,
            Nm(200_000),
            &[0, 2],
            &[false, true, false],
            &both_src,
            &[AstarEndpoint {
                pos: Point::mm(6.0, 4.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[],
            &params,
            &mut c_base,
        )
        .unwrap();
        assert_eq!(
            c_no_via.narrowphase.aabb_queries,
            c_base.narrowphase.aabb_queries
        );

        // 2f. Multi-target (> 4) cross-layer dogleg mid-point where mid is non-THT but via-legal
        //     (kills `tht_layers.contains_key || check_via_static_counted.is_ok()` -> `&&`).
        let mut bk = Board::builder("dogleg_mid_via", Rect::from_mm(0.0, 0.0, 24.0, 24.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            },
        );
        let nk = bk.add_net("K");
        let nb = bk.add_net("BLK");
        // B.Cu pad blocks vias at (2.123, 2.0) while leaving F.Cu clear for dogleg to mid.
        bk.add_smd_rect_pad(
            "BLK_VIA",
            Point::mm(2.123, 2.0),
            Nm::from_um(800),
            Nm::from_um(800),
            LayerId(1),
            Some(nb),
        );
        let board_k = bk.build();
        let si_k = StaticIndex::build(&board_k, &RouteSeed::default()).unwrap();
        let rails_k = EscapeRails::build(&board_k);
        let mut dyn_k = CoarseBinGrid::new(board_k.outline, 2, 1_000_000);
        let mut hook_k = StrictDynamicEvaluator::new(&si_k, &mut dyn_k);
        let mut c_k = AstarCounters::default();
        let params_k = AstarParams {
            max_pops: 5,
            ..params
        };
        let targets_5 = [
            AstarEndpoint {
                pos: Point::mm(6.123, 5.123),
                layer_idx: 1,
                tag: 0,
            },
            AstarEndpoint {
                pos: Point::mm(20.0, 20.0),
                layer_idx: 1,
                tag: 1,
            },
            AstarEndpoint {
                pos: Point::mm(20.0, 21.0),
                layer_idx: 1,
                tag: 2,
            },
            AstarEndpoint {
                pos: Point::mm(21.0, 20.0),
                layer_idx: 1,
                tag: 3,
            },
            AstarEndpoint {
                pos: Point::mm(21.0, 21.0),
                layer_idx: 1,
                tag: 4,
            },
        ];
        let p_k = run_hybrid_c2_astar_with_trunks(
            &si_k,
            &rails_k,
            &mut scratch,
            &mut hook_k,
            nk,
            Nm(200_000),
            &[0, 1],
            &[false, false],
            &[AstarEndpoint {
                pos: Point::mm(2.123, 2.0),
                layer_idx: 0,
                tag: 0,
            }],
            &targets_5,
            &[],
            &params_k,
            &mut c_k,
        )
        .unwrap();
        assert_eq!(p_k.vias.len(), 1);
    }

    #[test]
    fn partial_layer_tht_walkaround_via_suppression_and_plane_trunk_retention() {
        // 4-layer board: L0(Signal), L1(Power), L2(Signal), L3(Signal)
        let mut b = Board::builder("shape_tht_astar", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
            .custom_layers(vec![
                pcb_core::Layer::with_role(LayerId(0), "F.Cu", pcb_core::LayerRole::Signal),
                pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Power),
                pcb_core::Layer::with_role(LayerId(2), "In2.Cu", pcb_core::LayerRole::Signal),
                pcb_core::Layer::with_role(LayerId(3), "B.Cu", pcb_core::LayerRole::Signal),
            ])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");

        // Same-net partial-layer THT pad on N1 flashed on L0 & L3 only (unflashed on L1 & L2).
        b.add_pad(
            "SELF_THT",
            Point::mm(8.0, 7.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n1),
            Some(Nm::from_mm(0.6)),
        );
        // Foreign partial-layer THT pad on N2 flashed on L0 & L3 only (shape=2.0mm, drill=0.8mm)
        // placed at (14.0, 7.0) right on an In2.Cu (L2) path!
        b.add_pad(
            "FOREIGN_THT",
            Point::mm(14.0, 7.0),
            PadShape::Circle {
                diameter: Nm::from_mm(2.0),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n2),
            Some(Nm::from_mm(0.8)),
        );
        let board = b.build();
        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut dyn_grid = CoarseBinGrid::new(board.outline, 4, DEFAULT_BIN_SIZE_NM);
        let params = default_params();

        // 1. Walkaround of FOREIGN_THT on unflashed L2 uses barrel envelope (r=0.4mm + 0.1 + 0.2 = 0.7mm),
        //    succeeds, and never violates narrowphase!
        let mut hook = StrictDynamicEvaluator::new(&si, &mut dyn_grid);
        let mut c1 = AstarCounters::default();
        let p_walk = run_hybrid_c2_astar_with_trunks(
            &si,
            &rails,
            &mut scratch,
            &mut hook,
            n1,
            Nm::from_um(200),
            &[0, 2, 3],
            &[false, true, false, false],
            &[AstarEndpoint {
                pos: Point::mm(11.0, 7.0),
                layer_idx: 2,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(17.0, 7.0),
                layer_idx: 2,
                tag: 1,
            }],
            &[],
            &params,
            &mut c1,
        )
        .expect("must walk around foreign unflashed THT barrel on L2");
        assert!(p_walk.vias.is_empty());
        for w in p_walk.chain.windows(2) {
            if w[0].1 == w[1].1 {
                assert!(
                    crate::check_segment_static(
                        &si,
                        Segment::new(w[0].0, w[1].0),
                        Nm::from_um(200),
                        w[0].1,
                        n1
                    )
                    .is_ok(),
                    "walkaround segment must clear barrel: {w:?}"
                );
            }
        }

        // 2. Same-net SELF_THT ([L0, L3]): L0 -> L3 transition at SELF_THT is free (0 vias),
        //    whereas L0 -> L2 MUST synthesize a real via (not at SELF_THT)!
        let mut c2 = AstarCounters::default();
        let p_l0_l3 = run_hybrid_c2_astar_with_trunks(
            &si,
            &rails,
            &mut scratch,
            &mut hook,
            n1,
            Nm::from_um(200),
            &[0, 2, 3],
            &[false, true, false, false],
            &[AstarEndpoint {
                pos: Point::mm(8.0, 7.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(8.0, 10.0),
                layer_idx: 3,
                tag: 1,
            }],
            &[],
            &params,
            &mut c2,
        )
        .expect("L0 -> L3 through SELF_THT");
        assert!(
            p_l0_l3.vias.is_empty(),
            "flashed L0 -> L3 through SELF_THT must emit 0 vias: {:?}",
            p_l0_l3
        );

        let mut c3 = AstarCounters::default();
        let p_l0_l2 = run_hybrid_c2_astar_with_trunks(
            &si,
            &rails,
            &mut scratch,
            &mut hook,
            n1,
            Nm::from_um(200),
            &[0, 2, 3],
            &[false, true, false, false],
            &[AstarEndpoint {
                pos: Point::mm(6.0, 7.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: Point::mm(8.0, 10.0),
                layer_idx: 2,
                tag: 1,
            }],
            &[],
            &params,
            &mut c3,
        )
        .expect("L0 -> L2 must route around SELF_THT via real via");
        assert_eq!(
            p_l0_l2.vias.len(),
            1,
            "unflashed L2 cannot transition freely through SELF_THT: {:?}",
            p_l0_l2
        );
        assert_ne!(
            p_l0_l2.vias[0],
            Point::mm(8.0, 7.0),
            "synthesized via must not collide with SELF_THT barrel"
        );

        // 3. Cross-layer PlaneTrunk transition on non-routable Power layer L1 (unflashed on SELF_THT)
        //    is RETAINED: routing from L0 into SELF_THT transitions freely into L1 trunk with 0 vias!
        let trunk_fp =
            pcb_core::FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(4.0, 4.0, 12.0, 10.0)));
        let trunk_ips = [pcb_core::spatial::IndexedFilledPolygon::new(&trunk_fp)];
        let trunk_target = TrunkTarget {
            layer_idx: 1,
            polys: &trunk_ips,
            bbox: Rect::from_mm(4.0, 4.0, 12.0, 10.0),
            allow_same_layer_entry: false,
        };
        let mut c4 = AstarCounters::default();
        let p_trunk = run_hybrid_c2_astar_with_trunks(
            &si,
            &rails,
            &mut scratch,
            &mut hook,
            n1,
            Nm::from_um(200),
            &[0, 2, 3],
            &[false, true, false, false],
            &[AstarEndpoint {
                pos: Point::mm(8.0, 7.0),
                layer_idx: 0,
                tag: 0,
            }],
            &[],
            &[trunk_target],
            &params,
            &mut c4,
        )
        .expect("flashed L0 -> unflashed Power PlaneTrunk L1 via SELF_THT barrel");
        assert!(
            p_trunk.vias.is_empty(),
            "cross-layer PlaneTrunk transition via SELF_THT must suppress via: {:?}",
            p_trunk
        );
        assert_eq!(p_trunk.chain.last().unwrap().1, 1);

        // 4. Direct truth-table verification of tht_covers_layer_pair & should_suppress_via_at_tht
        //    so unflashed source/target layers and mismatched trunk layers never suppress vias.
        let mut tht_map: FxHashMap<(i64, i64), LayerSet> = FxHashMap::default();
        tht_map.insert(
            (8_000_000, 7_000_000),
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        );
        let p_tht = Point::mm(8.0, 7.0);
        let routable = [0u8, 2u8, 3u8];
        // tht_covers_layer_pair requires BOTH layers flashed:
        assert!(tht_covers_layer_pair(&board, &tht_map, p_tht, 0, 3));
        assert!(!tht_covers_layer_pair(&board, &tht_map, p_tht, 0, 2));
        assert!(!tht_covers_layer_pair(&board, &tht_map, p_tht, 2, 0));
        // should_suppress_via_at_tht:
        let trunk_l1 = TrunkTarget {
            layer_idx: 1,
            polys: &trunk_ips,
            bbox: Rect::from_mm(4.0, 4.0, 12.0, 10.0),
            allow_same_layer_entry: false,
        };
        assert!(should_suppress_via_at_tht(
            &board,
            &tht_map,
            &[trunk_l1],
            &routable,
            p_tht,
            0,
            1
        ));
        // Unflashed from_layer (L2) -> flashed to_layer (L0) must NOT suppress via:
        assert!(!should_suppress_via_at_tht(
            &board,
            &tht_map,
            &[],
            &routable,
            p_tht,
            2,
            0
        ));
        // Flashed from_layer (L0) -> unflashed to_layer (L2) when trunk is on L1 (not L2) must NOT suppress:
        let trunk_l1_b = TrunkTarget {
            layer_idx: 1,
            polys: &trunk_ips,
            bbox: Rect::from_mm(4.0, 4.0, 12.0, 10.0),
            allow_same_layer_entry: false,
        };
        assert!(!should_suppress_via_at_tht(
            &board,
            &tht_map,
            &[trunk_l1_b],
            &routable,
            p_tht,
            0,
            2
        ));
    }

    #[test]
    fn astar_inner_pop_loop_polls_cancellation_every_1024_pops() {
        use pcb_core::RouteEvent;
        use std::cell::Cell;
        use std::ops::ControlFlow;

        struct PollCountdownObserver {
            cancel_on_poll: usize,
            polls: Cell<usize>,
        }
        impl RouteObserver for PollCountdownObserver {
            fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
                ControlFlow::Continue(())
            }
            fn wants_events(&self) -> bool {
                false
            }
            fn is_cancelled(&self) -> bool {
                let n = self.polls.get() + 1;
                self.polls.set(n);
                n >= self.cancel_on_poll
            }
        }

        // Single-layer board with target walled inside a closed keepout ring so A* explores > 2,048 pops.
        let mut b =
            Board::builder("cancel_1024", Rect::from_mm(0.0, 0.0, 60.0, 60.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(300),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 30.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(55.0, 30.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Full-height wall blocking layer 0 completely so search cannot reach P2 on single layer.
        b.add_keepout(
            "WALL",
            Rect::from_mm(30.0, 0.0, 32.0, 60.0),
            LayerSet::Single(LayerId::TOP),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
        let mut scratch = AstarScratch::new();
        let sources = [AstarEndpoint {
            pos: Point::mm(5.0, 30.0),
            layer_idx: 0,
            tag: 0,
        }];
        let targets = [AstarEndpoint {
            pos: Point::mm(55.0, 30.0),
            layer_idx: 0,
            tag: 0,
        }];
        let params = AstarParams {
            steiner_pitch_nm: 500_000,
            local_steiner_pitch_nm: 250_000,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 2.0,
            heuristic_weight: 1.0,
            max_pops: 3_000,
        };

        // 1. Cancelling on the 1st poll triggers at exactly pop 1,024.
        let obs1 = PollCountdownObserver {
            cancel_on_poll: 1,
            polls: Cell::new(0),
        };
        let mut counters1 = AstarCounters::default();
        let mut hook1 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let res1 = run_hybrid_c2_astar_with_trunks_observed(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook1,
            n1,
            Nm::from_um(200),
            &[0],
            &[false, false],
            &sources,
            &targets,
            &[],
            &params,
            &mut counters1,
            Some(&obs1),
        );
        assert_eq!(res1, Err(AstarFailReason::Cancelled));
        assert_eq!(counters1.pops, 1_024);
        assert_eq!(obs1.polls.get(), 1);

        // 2. Cancelling on the 2nd poll triggers at exactly pop 2,048.
        let obs2 = PollCountdownObserver {
            cancel_on_poll: 2,
            polls: Cell::new(0),
        };
        let mut counters2 = AstarCounters::default();
        let mut hook2 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let res2 = run_hybrid_c2_astar_with_trunks_observed(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook2,
            n1,
            Nm::from_um(200),
            &[0],
            &[false, false],
            &sources,
            &targets,
            &[],
            &params,
            &mut counters2,
            Some(&obs2),
        );
        assert_eq!(res2, Err(AstarFailReason::Cancelled));
        assert_eq!(counters2.pops, 2_048);
        assert_eq!(obs2.polls.get(), 2);

        // 3. Uncancelled observer reaches PopCap (3,000) after 2 polls (1,024 & 2,048).
        let obs_never = PollCountdownObserver {
            cancel_on_poll: usize::MAX,
            polls: Cell::new(0),
        };
        let mut counters3 = AstarCounters::default();
        let mut hook3 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let res3 = run_hybrid_c2_astar_with_trunks_observed(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook3,
            n1,
            Nm::from_um(200),
            &[0],
            &[false, false],
            &sources,
            &targets,
            &[],
            &params,
            &mut counters3,
            Some(&obs_never),
        );
        assert_eq!(res3, Err(AstarFailReason::PopCap));
        assert_eq!(counters3.pops, 3_000);
        assert_eq!(obs_never.polls.get(), 2);
    }

    #[test]
    fn walkaround_doglegs_evaluate_both_and_select_cheaper_second_dogleg() {
        // Construct a single-layer board where a static keepout blocks the direct start -> target
        // segment and spawns non-octilinear walkaround corners `wp`. For every walkaround corner,
        // penalize the first `octilinear_doglegs(start, wp)[0]` midpoint heavily while keeping
        // the second midpoint free. Without the early `break;` removed, A* stops after pushing
        // the penalized first dogleg and never evaluates the cheaper second dogleg.
        struct PenalizeFirstDoglegHook {
            start: Point,
            penalized_mids: FxHashSet<Point>,
            penalty_nm: u64,
        }

        impl DynamicCostHook for PenalizeFirstDoglegHook {
            fn eval_segment(
                &mut self,
                seg: Segment,
                _width: Nm,
                _layer_idx: u8,
                _net: NetId,
            ) -> DynamicEval {
                let extra_cost_nm = if (seg.start == self.start
                    && self.penalized_mids.contains(&seg.end))
                    || self.penalized_mids.contains(&seg.start)
                {
                    self.penalty_nm
                } else {
                    0
                };
                DynamicEval::Allow { extra_cost_nm }
            }

            fn eval_via(
                &mut self,
                _pos: Point,
                _diameter: Nm,
                _drill: Nm,
                _lo_layer: u8,
                _hi_layer: u8,
                _net: NetId,
            ) -> DynamicEval {
                DynamicEval::Allow { extra_cost_nm: 0 }
            }
        }

        let mut b = Board::builder("both_doglegs", Rect::from_mm(0.0, 0.0, 24.0, 20.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let start = Point::mm(2.0, 10.0);
        let target = Point::mm(20.0, 10.0);
        b.add_smd_circle_pad("P1", start, Nm::from_um(400), LayerId::TOP, Some(n1));
        b.add_smd_circle_pad("P2", target, Nm::from_um(400), LayerId::TOP, Some(n1));
        b.add_keepout(
            "KO",
            Rect::from_mm(9.0, 8.0, 13.0, 12.0),
            LayerSet::Single(LayerId::TOP),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);

        // Precompute the exact walkaround corners emitted for the keepout and collect every
        // first-dogleg midpoint `octilinear_doglegs(start, wp)[0]` so it incurs a huge surcharge.
        let mut seen = FxHashSet::default();
        let mut walkarounds = Vec::new();
        push_static_blocker_walkaround(
            &static_idx,
            StaticBlocker::Keepout(0),
            Nm::from_um(200),
            n1,
            0,
            &mut seen,
            &mut walkarounds,
        );
        let mut penalized_mids = FxHashSet::default();
        let mut cheap_mids = FxHashSet::default();
        for &(wp, _) in &walkarounds {
            let [m0, m1] = octilinear_doglegs(start, wp);
            if let (Some(first), Some(second)) = (m0, m1) {
                penalized_mids.insert(first);
                cheap_mids.insert(second);
            }
        }
        assert!(
            !penalized_mids.is_empty(),
            "keepout walkaround corners must produce non-octilinear dogleg pairs from start"
        );
        // Ensure the two midpoint sets are disjoint so penalizing first never penalizes second.
        assert!(penalized_mids.is_disjoint(&cheap_mids));

        let penalty_nm = 50_000_000;
        let mut hook = PenalizeFirstDoglegHook {
            start,
            penalized_mids: penalized_mids.clone(),
            penalty_nm,
        };
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let params = AstarParams {
            steiner_pitch_nm: 50_000_000,
            local_steiner_pitch_nm: 50_000_000,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.0,
            power_layer_surcharge_factor: 0.0,
            heuristic_weight: 1.0,
            max_pops: 2_000,
        };
        let path = run_hybrid_c2_astar(
            &static_idx,
            &rails,
            &mut scratch,
            &mut hook,
            n1,
            Nm::from_um(200),
            &[0],
            &[false],
            &[AstarEndpoint {
                pos: start,
                layer_idx: 0,
                tag: 0,
            }],
            &[AstarEndpoint {
                pos: target,
                layer_idx: 0,
                tag: 0,
            }],
            &params,
            &mut counters,
        )
        .expect("walkaround route around keepout must succeed");

        assert!(
            path.total_cost_nm < penalty_nm,
            "A* must pick the unpenalized second walkaround dogleg (cost {} >= penalty {})",
            path.total_cost_nm,
            penalty_nm
        );
        assert!(
            path.chain
                .iter()
                .all(|&(p, _)| !penalized_mids.contains(&p)),
            "winning path must avoid penalized first-dogleg midpoints: {:?}",
            path.chain
        );
        assert!(
            path.chain.iter().any(|&(p, _)| cheap_mids.contains(&p)),
            "winning path should traverse one of the cheaper second-dogleg midpoints: {:?}",
            path.chain
        );
    }
}
