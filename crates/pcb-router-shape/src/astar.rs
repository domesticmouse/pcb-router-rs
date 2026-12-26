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
use pcb_core::{LayerSet, NetId, Nm, Point, Rect, Segment};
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

        if self.open.capacity() > ASTAR_SCRATCH_SOFT_SHRINK_CAP {
            self.open.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        }
        if self.nodes.capacity() > ASTAR_SCRATCH_SOFT_SHRINK_CAP {
            self.nodes.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        }
        if self.best_g.capacity() > ASTAR_SCRATCH_SOFT_SHRINK_CAP {
            self.best_g.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        }
        if self.candidates.capacity() > ASTAR_SCRATCH_SOFT_SHRINK_CAP {
            self.candidates.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        }
        if self.walkaround_points.capacity() > ASTAR_SCRATCH_SOFT_SHRINK_CAP {
            self.walkaround_points
                .shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        }
        if self.seen_walkaround.capacity() > ASTAR_SCRATCH_SOFT_SHRINK_CAP {
            self.seen_walkaround
                .shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        }
        if self.target_set.capacity() > ASTAR_SCRATCH_SOFT_SHRINK_CAP {
            self.target_set.shrink_to(ASTAR_SCRATCH_SOFT_SHRINK_CAP);
        }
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
fn expand_rect_saturating(r: Rect, pad: i64) -> Rect {
    Rect {
        min: Point::nm(r.min.x.0.saturating_sub(pad), r.min.y.0.saturating_sub(pad)),
        max: Point::nm(r.max.x.0.saturating_add(pad), r.max.y.0.saturating_add(pad)),
    }
}

impl<D: DynamicSpatialIndex> DynamicCostHook for StrictDynamicEvaluator<'_, D> {
    fn eval_segment(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynamicEval {
        if self.dyn_idx.live_track_count() == 0 && self.dyn_idx.live_via_count() == 0 {
            return DynamicEval::Allow { extra_cost_nm: 0 };
        }
        let board = self.static_idx.board();
        let half_w = width.half_f64();
        let half_w_ceil = (width.0.max(0) + 1) / 2;
        let max_clr = self.static_idx.max_board_clearance_nm();
        let sbb = seg.bbox();

        // 1. Dynamic tracks on layer_idx.
        if self.dyn_idx.live_track_count() > 0 {
            let expand = half_w_ceil
                .saturating_add(self.dyn_idx.max_track_half_w_nm())
                .saturating_add(max_clr)
                .saturating_add(1);
            let q = expand_rect_saturating(sbb, expand);
            let mut blocked_env: Option<OctEnvelope> = None;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_tracks(layer_idx, q, |_, dt| {
                cands += 1;
                if blocked_env.is_some() || dt.net == net {
                    return;
                }
                dcalls += 1;
                let clr = board.effective_clearance(Some(net), Some(dt.net)).0;
                let actual =
                    segment_to_segment_distance_nm(seg, dt.seg) - half_w - dt.width.half_f64();
                if actual < clr as f64 {
                    let dt_hw = (dt.width.0.max(0) + 1) / 2;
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
        if self.dyn_idx.live_via_count() > 0 {
            let expand = half_w_ceil
                .saturating_add(self.dyn_idx.max_via_radius_nm())
                .saturating_add(max_clr)
                .saturating_add(1);
            let q = expand_rect_saturating(sbb, expand);
            let mut blocked_env: Option<OctEnvelope> = None;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                if blocked_env.is_some() || dv.net == net || !dv.spans_layer(layer_idx) {
                    return;
                }
                dcalls += 1;
                let clr = board.effective_clearance(Some(net), Some(dv.net)).0;
                let actual =
                    point_to_segment_distance_nm(dv.pos, seg) - half_w - dv.diameter.half_f64();
                if actual < clr as f64 {
                    let dv_r = (dv.diameter.0.max(0) + 1) / 2;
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
        let board = self.static_idx.board();
        let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
        let via_r = diameter.half_f64();
        let via_r_ceil = (diameter.0.max(0) + 1) / 2;
        let via_drill_r = drill.half_f64();
        let max_clr = self.static_idx.max_board_clearance_nm();
        let pbb = Rect::new(pos, pos);

        // 1. Dynamic vias with overlapping Via Spans (drill overlap for ANY net + foreign clearance).
        if self.dyn_idx.live_via_count() > 0 {
            let expand = via_r_ceil
                .saturating_add(self.dyn_idx.max_via_radius_nm())
                .saturating_add(max_clr)
                .saturating_add(1);
            let q = expand_rect_saturating(pbb, expand);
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
                    let clr = board.effective_clearance(Some(net), Some(dv.net)).0 as f64;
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
        if self.dyn_idx.live_track_count() > 0 {
            let expand = via_r_ceil
                .saturating_add(self.dyn_idx.max_track_half_w_nm())
                .saturating_add(max_clr)
                .saturating_add(1);
            let q = expand_rect_saturating(pbb, expand);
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
                    let clr = board.effective_clearance(Some(net), Some(dt.net)).0 as f64;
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
    /// Heuristic inflation weight (`1.15` for weighted A\*, `1.0` for exact A\*).
    pub heuristic_weight: f64,
    /// Maximum A\* node pops before terminating with [`AstarFailReason::PopCap`].
    pub max_pops: u64,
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
    if sources.is_empty() || targets.is_empty() {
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

    let min_dist_to_targets = |p: Point| -> f64 {
        let mut best = f64::INFINITY;
        for t in targets {
            let d = octilinear_distance_nm(p, t.pos);
            if d < best {
                best = d;
            }
        }
        best
    };

    let h_fn = |p: Point| -> u64 {
        let d = min_dist_to_targets(p);
        (d * params.heuristic_weight).round() as u64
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
        scratch.open.push(HeapItem {
            f: h_fn(src.pos),
            g: 0,
            node_idx: idx,
        });
        counters.pushes += 1;
    }

    let mut local_pops = 0u64;
    let mut goal: Option<(u32, usize)> = None;

    while let Some(item) = scratch.open.pop() {
        let cur = scratch.nodes[item.node_idx as usize];
        let cur_key = (cur.pos.x.0, cur.pos.y.0, cur.layer_idx);
        if scratch.best_g.get(&cur_key).copied().unwrap_or(u64::MAX) < item.g {
            continue;
        }
        counters.pops += 1;
        local_pops += 1;

        if let Some(&target_idx) = scratch.target_set.get(&cur_key) {
            goal = Some((item.node_idx, target_idx));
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
        for t in targets {
            let tp = t.pos;
            if is_octilinear(cur.pos, tp) {
                if tp != cur.pos {
                    scratch
                        .candidates
                        .push((tp, cur.layer_idx, dir_of(cur.pos, tp)));
                }
            } else {
                for mid_opt in octilinear_doglegs(cur.pos, tp) {
                    let Some(mid) = mid_opt else { continue };
                    if t.layer_idx == cur.layer_idx {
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
                        if g_lb >= scratch.best_g.get(&tkey).copied().unwrap_or(u64::MAX) {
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
                                if ng1.saturating_add(cost2)
                                    >= scratch.best_g.get(&tkey).copied().unwrap_or(u64::MAX)
                                {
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
                                        if ng2
                                            < scratch.best_g.get(&tkey).copied().unwrap_or(u64::MAX)
                                        {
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
                                            scratch.open.push(HeapItem {
                                                f: ng2,
                                                g: ng2,
                                                node_idx: tp_idx,
                                            });
                                            counters.pushes += 1;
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
                        // Cross-layer alignment: only emit `mid` if `mid -> tp` is statically
                        // legal on `t.layer_idx` so a via at `mid` can complete the route.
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
                        if cur.g.saturating_add(cost1)
                            < scratch.best_g.get(&mkey).copied().unwrap_or(u64::MAX)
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
        let dist_to_dst = min_dist_to_targets(cur.pos);
        let local_step = if dist_to_dst < LOCAL_STEP_THRESHOLD_NM {
            params.local_steiner_pitch_nm
        } else {
            params.steiner_pitch_nm
        };
        let next_pos_grid = |v: i64, s: i64| -> i64 { (v.div_euclid(s) + 1) * s };
        let prev_pos_grid = |v: i64, s: i64| -> i64 { (v - 1).div_euclid(s) * s };

        for (di, &(dx, dy)) in DIRS8.iter().enumerate() {
            let next_p = if dx != 0 && dy == 0 {
                let tx = if dx > 0 {
                    next_pos_grid(cur.pos.x.0, local_step)
                } else {
                    prev_pos_grid(cur.pos.x.0, local_step)
                };
                Point::nm(tx, cur.pos.y.0)
            } else if dx == 0 && dy != 0 {
                let ty = if dy > 0 {
                    next_pos_grid(cur.pos.y.0, local_step)
                } else {
                    prev_pos_grid(cur.pos.y.0, local_step)
                };
                Point::nm(cur.pos.x.0, ty)
            } else {
                // Only emit 45° diagonal Steiner steps to exact lattice intersections
                // (when cur.pos is already on the lattice, or when step_x == step_y) so
                // off-lattice walkaround/pad nodes merge cleanly onto the lattice instead of
                // spawning shifted off-lattice sub-grids.
                let on_x = cur.pos.x.0.rem_euclid(local_step) == 0;
                let on_y = cur.pos.y.0.rem_euclid(local_step) == 0;
                if on_x && on_y {
                    Point::nm(cur.pos.x.0 + dx * local_step, cur.pos.y.0 + dy * local_step)
                } else {
                    let step_x = if dx > 0 {
                        next_pos_grid(cur.pos.x.0, local_step) - cur.pos.x.0
                    } else {
                        cur.pos.x.0 - prev_pos_grid(cur.pos.x.0, local_step)
                    };
                    let step_y = if dy > 0 {
                        next_pos_grid(cur.pos.y.0, local_step) - cur.pos.y.0
                    } else {
                        cur.pos.y.0 - prev_pos_grid(cur.pos.y.0, local_step)
                    };
                    if step_x == step_y {
                        Point::nm(cur.pos.x.0 + dx * step_x, cur.pos.y.0 + dy * step_y)
                    } else {
                        continue;
                    }
                }
            };
            if next_p != cur.pos {
                scratch.candidates.push((next_p, cur.layer_idx, di as u8));
            }
        }

        // 3. Sparse obstacle-derived corridor escape rails (keepouts, cutouts, board margins).
        let layer_rails = rails.layer(cur.layer_idx);
        emit_corridor_rail_hops(
            layer_rails,
            cur.pos,
            local_step.saturating_mul(2),
            |p, d| {
                scratch.candidates.push((p, cur.layer_idx, d));
            },
        );

        // Evaluate all planar candidates with pre-query `best_g` pruning.
        let num_cands = scratch.candidates.len();
        for ci in 0..num_cands {
            let (cand_p, cand_layer, cand_dir) = scratch.candidates[ci];
            if cand_p == cur.pos || !is_octilinear(cur.pos, cand_p) {
                continue;
            }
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
            if g_lb >= scratch.best_g.get(&nkey).copied().unwrap_or(u64::MAX) {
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
                        if ng < scratch.best_g.get(&nkey).copied().unwrap_or(u64::MAX) {
                            scratch.best_g.insert(nkey, ng);
                            let nidx = scratch.nodes.len() as u32;
                            scratch.nodes.push(SearchNode {
                                pos: cand_p,
                                layer_idx: cand_layer,
                                parent: item.node_idx,
                                g: ng,
                                dir: cand_dir,
                            });
                            scratch.open.push(HeapItem {
                                f: ng.saturating_add(h_fn(cand_p)),
                                g: ng,
                                node_idx: nidx,
                            });
                            counters.pushes += 1;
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
                    if g_lb >= scratch.best_g.get(&wkey).copied().unwrap_or(u64::MAX) {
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
                        if ng < scratch.best_g.get(&wkey).copied().unwrap_or(u64::MAX) {
                            scratch.best_g.insert(wkey, ng);
                            let nidx = scratch.nodes.len() as u32;
                            scratch.nodes.push(SearchNode {
                                pos: wp,
                                layer_idx: wl,
                                parent: item.node_idx,
                                g: ng,
                                dir: d,
                            });
                            scratch.open.push(HeapItem {
                                f: ng.saturating_add(h_fn(wp)),
                                g: ng,
                                node_idx: nidx,
                            });
                            counters.pushes += 1;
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
                        if g_lb >= scratch.best_g.get(&wkey).copied().unwrap_or(u64::MAX) {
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
                        if ng2 < scratch.best_g.get(&wkey).copied().unwrap_or(u64::MAX) {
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
                            scratch.open.push(HeapItem {
                                f: ng2.saturating_add(h_fn(wp)),
                                g: ng2,
                                node_idx: wp_idx,
                            });
                            counters.pushes += 1;
                            break;
                        }
                    }
                }
            }
        }

        // 5. Layer transitions (free same-net THT pad transition or legal Through-Via).
        if multi_layer {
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
                    if cur.g < scratch.best_g.get(&nkey).copied().unwrap_or(u64::MAX) {
                        scratch.best_g.insert(nkey, cur.g);
                        let nidx = scratch.nodes.len() as u32;
                        scratch.nodes.push(SearchNode {
                            pos: cur.pos,
                            layer_idx: other_l,
                            parent: item.node_idx,
                            g: cur.g,
                            dir: 8,
                        });
                        scratch.open.push(HeapItem {
                            f: cur.g.saturating_add(h_fn(cur.pos)),
                            g: cur.g,
                            node_idx: nidx,
                        });
                        counters.pushes += 1;
                    }
                }
            } else {
                // Check if any layer transition could improve best_g before running via narrowphase.
                let min_ng = cur.g.saturating_add(params.via_cost_nm);
                let any_beneficial = routable_layers.iter().any(|&other_l| {
                    other_l != cur.layer_idx
                        && min_ng
                            < scratch
                                .best_g
                                .get(&(cur.pos.x.0, cur.pos.y.0, other_l))
                                .copied()
                                .unwrap_or(u64::MAX)
                });
                if any_beneficial {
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
                                    if ng < scratch.best_g.get(&nkey).copied().unwrap_or(u64::MAX) {
                                        scratch.best_g.insert(nkey, ng);
                                        let nidx = scratch.nodes.len() as u32;
                                        scratch.nodes.push(SearchNode {
                                            pos: cur.pos,
                                            layer_idx: other_l,
                                            parent: item.node_idx,
                                            g: ng,
                                            dir: 8,
                                        });
                                        scratch.open.push(HeapItem {
                                            f: ng.saturating_add(h_fn(cur.pos)),
                                            g: ng,
                                            node_idx: nidx,
                                        });
                                        counters.pushes += 1;
                                    }
                                }
                            }
                        }
                        Err(StaticBlocker::ViaInPad(pi)) => {
                            // If via-in-pad blocked a needed layer drop, offer the 8 strictly
                            // octilinear ray exits onto the SMD pad's via-clearance envelope
                            // (e.g. diagonal BGA dog-bone interstitial via sites).
                            let pad = &board.pads[pi];
                            let via_r_ceil = (via_diam.0.max(0) + 1) / 2;
                            let env = OctEnvelope::from_pad(pad, Nm(via_r_ceil));
                            let cx = cur.pos.x.0;
                            let cy = cur.pos.y.0;
                            let d_ne = ((env.u_max - (cx + cy)).max(0) + 1) / 2;
                            let d_sw = (((cx + cy) - env.u_min).max(0) + 1) / 2;
                            let d_se = ((env.v_max - (cx - cy)).max(0) + 1) / 2;
                            let d_nw = (((cx - cy) - env.v_min).max(0) + 1) / 2;
                            let mut via_escape_points = [
                                Point::nm(env.x_max, cy),
                                Point::nm(env.x_min, cy),
                                Point::nm(cx, env.y_max),
                                Point::nm(cx, env.y_min),
                                Point::nm(cx + d_ne, cy + d_ne),
                                Point::nm(cx - d_sw, cy - d_sw),
                                Point::nm(cx + d_se, cy - d_se),
                                Point::nm(cx - d_nw, cy + d_nw),
                            ];
                            via_escape_points.sort_unstable_by_key(|p| (p.x.0, p.y.0));
                            for vp in via_escape_points {
                                if vp == cur.pos || !is_octilinear(cur.pos, vp) {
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
                                if g_lb >= scratch.best_g.get(&vkey).copied().unwrap_or(u64::MAX) {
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
                                    if ng < scratch.best_g.get(&vkey).copied().unwrap_or(u64::MAX) {
                                        scratch.best_g.insert(vkey, ng);
                                        let nidx = scratch.nodes.len() as u32;
                                        scratch.nodes.push(SearchNode {
                                            pos: vp,
                                            layer_idx: cur.layer_idx,
                                            parent: item.node_idx,
                                            g: ng,
                                            dir: d,
                                        });
                                        scratch.open.push(HeapItem {
                                            f: ng.saturating_add(h_fn(vp)),
                                            g: ng,
                                            node_idx: nidx,
                                        });
                                        counters.pushes += 1;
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
    let target_tag = targets[target_idx].tag;

    let mut vias = Vec::new();
    for pair in chain.windows(2) {
        let (p0, l0) = pair[0];
        let (_, l1) = pair[1];
        if l0 != l1 {
            let is_free_tht = tht_layers.get(&(p0.x.0, p0.y.0)).is_some_and(|ls| {
                ls.contains(board.layers[l0 as usize].id)
                    && ls.contains(board.layers[l1 as usize].id)
            });
            if !is_free_tht {
                vias.push(p0);
            }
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
    if multi_layer && params.layer_bias_factor > 0.0 {
        let is_horiz = a.y.0 == b.y.0 && a.x.0 != b.x.0;
        let is_vert = a.x.0 == b.x.0 && a.y.0 != b.y.0;
        if (prefer_horiz && is_vert) || (!prefer_horiz && is_horiz) {
            dist *= 1.0 + params.layer_bias_factor;
        }
    }
    let mut cost = dist.round() as u64;
    if is_power_layer {
        // ADR-0015: +2.0x soft length surcharge (3x total) when power-layer tracks are enabled.
        cost = cost.saturating_mul(3);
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
    let half_w_ceil = (width.0.max(0) + 1) / 2;
    let edge_clr = board.rules.edge_clearance.0;

    match blocker {
        StaticBlocker::Pad(pi) => {
            let pad = &board.pads[pi];
            let clr = board.effective_clearance(Some(net), pad.net).0;
            let env = OctEnvelope::from_pad(pad, Nm(half_w_ceil.saturating_add(clr)));
            push_envelope_walkaround(&env, layer_idx, seen, out);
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
            let lt = &static_idx.locked_tracks()[ti];
            let clr = board.effective_clearance(Some(net), Some(lt.track.net)).0;
            let lt_hw = (lt.track.width.0.max(0) + 1) / 2;
            let env = OctEnvelope::from_segment(
                lt.track.segment(),
                Nm(lt_hw),
                Nm(half_w_ceil.saturating_add(clr)),
            );
            push_envelope_walkaround(&env, layer_idx, seen, out);
        }
        StaticBlocker::LockedVia(vi) => {
            let lv = &static_idx.locked_vias()[vi];
            let clr = board.effective_clearance(Some(net), Some(lv.via.net)).0;
            let lv_r = (lv.via.diameter.0.max(0) + 1) / 2;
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
}
