//! Post-PathFinder optimization and geometry cleanup pipeline for `pcb-router-shape`
//! (ADR-0015 / #178, #187).
//!
//! Runs **once** after PathFinder terminates, iterating nets in deterministic ascending
//! [`NetId`] order while skipping `RouteSeed::locked_*`, untouched verbatim
//! `seeded_geometry`, **Neckdown** stubs (`track.width != target_width`), and nets with
//! residual dynamic conflicts:
//!
//! 1. **Local Geometry Cleanup (always-on):** zero-length & duplicate-edge removal, exact
//!    integer collinear merge preserving anchors & width boundaries, iterative dangling-spur
//!    pruning, farthest-first 1- and 2-segment exact octilinear shortcutting along unanchored
//!    degree-2 chains (respecting ADR-0011 non-regression), and final collinear merge.
//! 2. **Via Minimization (`enable_via_minimization`, default `true`):** duplicate coaxial and
//!    dangling synthesized via removal, plus local via-pair promotion (direct 1-/2-segment
//!    octilinear shortcut or `500`-pop single-layer A\* fallback) with re-cleanup on accepted
//!    promotions.
//! 3. **Trace Spreading (`enable_trace_spreading`, default `true`):** up to `2` passes of
//!    exact integer octilinear slides via `8`-step 3-segment binary search capped at
//!    `min(2 * clearance, 1.0 mm)`, accepting moves `>= 10 µm` (`10_000 nm`) that improve
//!    corridor centering without regressing ADR-0011 pour-crossing penalty, followed by
//!    zero-length removal and collinear merge only.
//!
//! Every mutating edit is strictly gated by exact `actual >= required` `pcb_core::distance`
//! narrowphase legality (static `AabbTree` + live [`CoarseBinGrid`]) and incrementally
//! updates [`CoarseBinGrid`].

use std::cmp::Ordering;
use std::collections::VecDeque;
use std::f64::consts::SQRT_2;
use std::ops::ControlFlow;

use pcb_core::distance::{point_to_pad_distance_nm, point_to_segment_distance_nm};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, CONTACT_EPS_NM, LayerId, NetId, Nm, Point, Rect, Segment, Track, Via,
    resolve_layer_index, resolve_via_span_indices,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::astar::{
    AstarCounters, AstarEndpoint, AstarParams, AstarQuery, AstarScratch, DynamicCostHook,
    DynamicEval, StrictDynamicEvaluator, run_hybrid_c2_astar,
};
use crate::inflation::{is_octilinear, octilinear_doglegs};
use crate::narrowphase::{
    NarrowphaseCounters, check_segment_static_counted, has_same_net_tht_pad_covering_layers,
};
use crate::pour_penalties::{PourCrossScratch, PourPenalties};
use crate::rails::EscapeRails;
use crate::spatial::{CoarseBinGrid, DynTrackId, DynViaId, DynamicSpatialIndex, StaticIndex};

/// Maximum A\* node pops for local via-pair promotion fallback (ADR-0015 / #178).
pub const VIA_PROMOTION_ASTAR_MAX_POPS: u64 = 500;

/// Maximum perpendicular trace-spreading slide cap (`1.0 mm` = `1_000_000 nm`, ADR-0015 / #178).
pub const TRACE_SPREAD_MAX_CAP_NM: i64 = 1_000_000;

/// Minimum trace-spreading shift magnitude required to accept a move (`10 µm` = `10_000 nm`).
pub const TRACE_SPREAD_MIN_MOVE_NM: i64 = 10_000;

/// Number of binary search steps per side during trace spreading (`7–8` steps per #178).
const TRACE_SPREAD_BSEARCH_STEPS: usize = 8;

/// Maximum trace-spreading passes per net (ADR-0015 / #178).
const TRACE_SPREAD_MAX_PASSES: usize = 2;

/// Summary counters returned by the post-routing optimization pipeline.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct PostOptStats {
    /// Number of collinear segment pairs merged.
    pub collinear_merges: u64,
    /// Number of dangling unanchored spurs pruned.
    pub spurs_pruned: u64,
    /// Number of 1-/2-segment chain shortcuts accepted.
    pub shortcuts_accepted: u64,
    /// Number of dangling or duplicate vias removed.
    pub dangling_vias_removed: u64,
    /// Number of via pairs eliminated via layer promotion.
    pub via_pairs_promoted: u64,
    /// Number of trace-spreading slides accepted.
    pub spread_moves: u64,
}

/// Read-only board & cost configuration passed into post-routing optimization.
pub struct PostOptConfig<'a> {
    /// Enable Pass 2 via minimization (dangling/duplicate removal + local via-pair promotion).
    pub enable_via_minimization: bool,
    /// Enable Pass 3 trace spreading / corridor centering.
    pub enable_trace_spreading: bool,
    /// Exact nm-equivalent cost of a **Through-Via**.
    pub via_cost_nm: u64,
    /// Exact nm-equivalent cost of a direction bend.
    pub bend_cost_nm: u64,
    /// Fractional surcharge for moving orthogonal to a layer's preferred direction.
    pub layer_bias_factor: f64,
    /// Fractional soft length surcharge for `LayerRole::Power` tracks when enabled.
    pub power_layer_surcharge_factor: f64,
    /// Coarse Steiner pitch for via-promotion A\* fallback.
    pub steiner_pitch_nm: i64,
    /// Local Steiner pitch for via-promotion A\* fallback.
    pub local_steiner_pitch_nm: i64,
    /// Routable stackup layer indices in order.
    pub routable_layers: &'a [u8],
    /// Per-layer mask indicating `LayerRole::Power` layers.
    pub power_layer_mask: &'a [bool],
}

/// Per-net mutable copper bundle synchronized with [`CoarseBinGrid`].
pub struct NetRouteBundle<'a> {
    /// Electrical net ID.
    pub net: NetId,
    /// Routed tracks of this net (1-to-1 with `track_ids`).
    pub tracks: &'a mut Vec<Track>,
    /// Live [`DynTrackId`] handles corresponding to `tracks`.
    pub track_ids: &'a mut Vec<DynTrackId>,
    /// Synthesized vias of this net (1-to-1 with `via_ids`).
    pub vias: &'a mut Vec<Via>,
    /// Live [`DynViaId`] handles corresponding to `vias`.
    pub via_ids: &'a mut Vec<DynViaId>,
    /// Same-net **Plane Trunk** polygons `(layer_idx, polys)` that anchor zone-entry contacts.
    pub trunks: &'a [(u8, &'a [IndexedFilledPolygon<'a>])],
}

/// Shared mutable engine context for post-routing optimization.
pub struct PostOptContext<'a, 'b> {
    /// Static board & locked-copper index.
    pub static_idx: &'a StaticIndex<'a>,
    /// Continuous ADR-0011 pour-aware penalty evaluator.
    pub pour_penalties: &'a PourPenalties<'a>,
    /// Escape rails for via-promotion A\* fallback.
    pub rails: &'a EscapeRails,
    /// Live dynamic copper index (updated incrementally on every accepted edit).
    pub dyn_idx: &'b mut CoarseBinGrid,
    /// Reusable A\* scratch buffers.
    pub scratch: &'b mut AstarScratch,
    /// Post-optimization configuration & cost weights.
    pub cfg: &'a PostOptConfig<'a>,
    /// A\* & static narrowphase telemetry counters.
    pub counters: &'b mut AstarCounters,
    /// Dynamic broadphase candidate counter.
    pub dyn_candidates: &'b mut u64,
    /// Dynamic narrowphase distance-call counter.
    pub dyn_dist_calls: &'b mut u64,
}

/// Internal per-edge record pairing a [`Track`] with its resolved layer index and optional
/// live [`DynTrackId`] (`None` when marked dead / collapsed).
#[derive(Clone, Debug)]
struct OptEdge {
    track: Track,
    layer_idx: u8,
    tid: Option<DynTrackId>,
}

/// Internal per-via record pairing a [`Via`] with its resolved span and optional live
/// [`DynViaId`].
#[derive(Clone, Debug)]
struct OptVia {
    via: Via,
    lo_layer: u8,
    hi_layer: u8,
    vid: Option<DynViaId>,
}

/// Strict dynamic evaluator for Pass 2 via-promotion A\* that enforces zero dynamic
/// conflicts AND charges continuous ADR-0011 pour-crossing penalties.
struct StrictPourDynamicEvaluator<'a> {
    strict: StrictDynamicEvaluator<'a, CoarseBinGrid>,
    pour_penalties: &'a PourPenalties<'a>,
    pour_scratch: PourCrossScratch,
}

impl<'a> StrictPourDynamicEvaluator<'a> {
    fn new(
        static_idx: &'a StaticIndex<'a>,
        dyn_idx: &'a mut CoarseBinGrid,
        pour_penalties: &'a PourPenalties<'a>,
    ) -> Self {
        Self {
            strict: StrictDynamicEvaluator::new(static_idx, dyn_idx),
            pour_penalties,
            pour_scratch: PourCrossScratch::new(),
        }
    }
}

impl DynamicCostHook for StrictPourDynamicEvaluator<'_> {
    fn eval_segment(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynamicEval {
        match self.strict.eval_segment(seg, width, layer_idx, net) {
            DynamicEval::Allow { extra_cost_nm } => {
                let pour = self.pour_penalties.pour_cross_penalty_nm_with_scratch(
                    seg,
                    layer_idx,
                    net,
                    &mut self.pour_scratch,
                );
                DynamicEval::Allow {
                    extra_cost_nm: extra_cost_nm.saturating_add(pour),
                }
            }
            block => block,
        }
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
        self.strict
            .eval_via(pos, diameter, drill, lo_layer, hi_layer, net)
    }
}

/// Run the full 3-stage post-routing optimization pipeline on a single eligible net.
///
/// Caller is responsible for iterating nets in ascending [`NetId`] order and skipping
/// untouched `seeded_geometry` and residual-conflict nets.
pub fn optimize_net(
    ctx: &mut PostOptContext<'_, '_>,
    bundle: &mut NetRouteBundle<'_>,
) -> PostOptStats {
    let mut stats = PostOptStats::default();
    if bundle.tracks.is_empty() && bundle.vias.is_empty() {
        return stats;
    }

    let board = ctx.static_idx.board();
    let net = bundle.net;
    let target_width = board.effective_trace_width(net);

    let mut edges: Vec<OptEdge> = Vec::with_capacity(bundle.tracks.len());
    for (tr, &tid) in bundle.tracks.iter().zip(bundle.track_ids.iter()) {
        if let Ok(li) = resolve_layer_index(board, tr.layer) {
            edges.push(OptEdge {
                track: tr.clone(),
                layer_idx: li,
                tid: Some(tid),
            });
        }
    }
    let mut vias: Vec<OptVia> = Vec::with_capacity(bundle.vias.len());
    for (v, &vid) in bundle.vias.iter().zip(bundle.via_ids.iter()) {
        if let Ok((lo, hi)) = resolve_via_span_indices(board, v) {
            vias.push(OptVia {
                via: v.clone(),
                lo_layer: lo,
                hi_layer: hi,
                vid: Some(vid),
            });
        }
    }

    // Stage 1: Always-on Local Geometry Cleanup.
    run_local_cleanup(
        ctx,
        net,
        target_width,
        bundle.trunks,
        &mut edges,
        &vias,
        &mut stats,
    );

    // Stage 2: Toggleable Via Minimization.
    if ctx.cfg.enable_via_minimization {
        let changed = run_via_minimization(
            ctx,
            net,
            target_width,
            bundle.trunks,
            &mut edges,
            &mut vias,
            &mut stats,
        );
        if changed {
            run_local_cleanup(
                ctx,
                net,
                target_width,
                bundle.trunks,
                &mut edges,
                &vias,
                &mut stats,
            );
        }
    }

    // Stage 3: Toggleable Trace Spreading / Corridor Centering.
    if ctx.cfg.enable_trace_spreading {
        run_trace_spreading(
            ctx,
            net,
            target_width,
            bundle.trunks,
            &mut edges,
            &vias,
            &mut stats,
        );
    }

    // Sync compacted live edges and vias back into the bundle.
    bundle.tracks.clear();
    bundle.track_ids.clear();
    for e in edges {
        if let Some(tid) = e.tid {
            bundle.tracks.push(e.track);
            bundle.track_ids.push(tid);
        }
    }
    bundle.vias.clear();
    bundle.via_ids.clear();
    for v in vias {
        if let Some(vid) = v.vid {
            bundle.vias.push(v.via);
            bundle.via_ids.push(vid);
        }
    }

    stats
}

/// Normalize a newly routed track's endpoints so `start <= end` lexicographically by `(x, y)`.
#[inline]
pub fn normalize_track_endpoints(tr: &mut Track) {
    if (tr.start.x.0, tr.start.y.0).cmp(&(tr.end.x.0, tr.end.y.0)) == Ordering::Greater {
        std::mem::swap(&mut tr.start, &mut tr.end);
    }
}

/// Exact zero-slack legality check for a candidate track segment against BOTH static
/// (`StaticIndex`) and dynamic (`CoarseBinGrid`) obstacles.
#[expect(clippy::too_many_arguments)]
fn is_segment_fully_legal(
    static_idx: &StaticIndex<'_>,
    dyn_idx: &mut CoarseBinGrid,
    seg: Segment,
    width: Nm,
    layer_idx: u8,
    net: NetId,
    counters: &mut NarrowphaseCounters,
    dyn_candidates: &mut u64,
    dyn_dist_calls: &mut u64,
) -> bool {
    if seg.start == seg.end {
        return true;
    }
    if check_segment_static_counted(static_idx, seg, width, layer_idx, net, counters).is_err() {
        return false;
    }
    let mut strict = StrictDynamicEvaluator::new(static_idx, dyn_idx);
    let ok = matches!(
        strict.eval_segment(seg, width, layer_idx, net),
        DynamicEval::Allow { .. }
    );
    *dyn_candidates += strict.dyn_candidates;
    *dyn_dist_calls += strict.dist_calls;
    ok
}

/// Compute the set of immutable anchored `(Point, layer_idx)` vertices for `net`.
///
/// Anchors include:
/// - All same-net pad centers on each copper layer the pad occupies (including THT pads).
/// - All live synthesized vias and same-net locked vias across their **Via Span**.
/// - Both endpoints of all same-net locked tracks.
/// - Both endpoints of every **Neckdown** stub (`track.width != target_width`) and any
///   width-change boundary.
/// - Any track endpoint lying inside a same-net **Plane Trunk** polygon on that layer.
fn compute_net_anchors(
    static_idx: &StaticIndex<'_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &[OptEdge],
    vias: &[OptVia],
) -> FxHashSet<(Point, u8)> {
    let board = static_idx.board();
    let mut anchors = FxHashSet::default();

    // 1. Same-net pad centers (SMD & THT) on every occupied layer.
    for pad in board.pads_on_net(net) {
        for (li, layer) in board.layers.iter().enumerate() {
            if pad.layers.contains(layer.id) {
                anchors.insert((pad.position, li as u8));
            }
        }
    }

    // 2. Live synthesized vias across their spans.
    for v in vias {
        if v.vid.is_some() {
            for li in v.lo_layer..=v.hi_layer {
                anchors.insert((v.via.position, li));
            }
        }
    }

    // 3. Same-net locked vias across their spans.
    for lv in static_idx.locked_vias() {
        if lv.via.net == net {
            for li in lv.lo..=lv.hi {
                anchors.insert((lv.via.position, li));
            }
        }
    }

    // 4. Same-net locked track endpoints.
    for lt in static_idx.locked_tracks() {
        if lt.track.net == net {
            anchors.insert((lt.track.start, lt.layer_idx));
            anchors.insert((lt.track.end, lt.layer_idx));
        }
    }

    // 5. Neckdown stubs (`width != target_width`) and PlaneTrunk contact endpoints.
    for e in edges {
        if e.tid.is_none() {
            continue;
        }
        if e.track.width != target_width {
            anchors.insert((e.track.start, e.layer_idx));
            anchors.insert((e.track.end, e.layer_idx));
        }
        for &(t_layer, polys) in trunks {
            if t_layer == e.layer_idx {
                if polys.iter().any(|ip| ip.contains_point(e.track.start)) {
                    anchors.insert((e.track.start, e.layer_idx));
                }
                if polys.iter().any(|ip| ip.contains_point(e.track.end)) {
                    anchors.insert((e.track.end, e.layer_idx));
                }
            }
        }
    }

    anchors
}

/// Remove zero-length and duplicate undirected tracks from `edges` and `dyn_idx`.
fn remove_zero_and_duplicate_edges(dyn_idx: &mut CoarseBinGrid, edges: &mut Vec<OptEdge>) {
    let mut seen: FxHashSet<(u8, i64, i64, i64, i64, i64)> = FxHashSet::default();
    for e in edges.iter_mut() {
        let Some(tid) = e.tid else {
            continue;
        };
        if e.track.start == e.track.end {
            dyn_idx.remove_track(tid);
            e.tid = None;
            continue;
        }
        let mut norm = e.track.clone();
        normalize_track_endpoints(&mut norm);
        let key = (
            e.layer_idx,
            norm.start.x.0,
            norm.start.y.0,
            norm.end.x.0,
            norm.end.y.0,
            e.track.width.0,
        );
        if !seen.insert(key) {
            dyn_idx.remove_track(tid);
            e.tid = None;
        }
    }
    edges.retain(|e| e.tid.is_some());
}

/// Build per-layer vertex -> incident edge index adjacency map over all live `edges`.
fn build_adjacency(edges: &[OptEdge]) -> FxHashMap<(Point, u8), Vec<usize>> {
    let mut adj: FxHashMap<(Point, u8), Vec<usize>> = FxHashMap::default();
    for (idx, e) in edges.iter().enumerate() {
        if e.tid.is_some() {
            adj.entry((e.track.start, e.layer_idx))
                .or_default()
                .push(idx);
            adj.entry((e.track.end, e.layer_idx)).or_default().push(idx);
        }
    }
    adj
}

#[inline]
fn other_endpoint(tr: &Track, p: Point) -> Point {
    if tr.start == p { tr.end } else { tr.start }
}

/// Returns `true` if `a -> p` and `p -> b` are strictly collinear in the exact same direction.
#[inline]
pub fn are_collinear_same_direction(a: Point, p: Point, b: Point) -> bool {
    let dx1 = (p.x.0 - a.x.0) as i128;
    let dy1 = (p.y.0 - a.y.0) as i128;
    let dx2 = (b.x.0 - p.x.0) as i128;
    let dy2 = (b.y.0 - p.y.0) as i128;
    dx1 * dy2 == dy1 * dx2 && dx1 * dx2 + dy1 * dy2 > 0
}

/// Stage 1: Always-on local geometry cleanup.
fn run_local_cleanup(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &[OptVia],
    stats: &mut PostOptStats,
) {
    remove_zero_and_duplicate_edges(ctx.dyn_idx, edges);
    if edges.is_empty() {
        return;
    }

    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);

    // 1a. Exact integer collinear merge.
    merge_collinear_edges(ctx.dyn_idx, net, target_width, &anchors, edges, stats);

    // 1b. Iterative dangling-spur pruning.
    prune_dangling_spurs(ctx.dyn_idx, target_width, &anchors, edges, stats);

    // 1c. Farthest-first 1- and 2-segment exact octilinear shortcutting.
    shortcut_unanchored_chains(ctx, net, target_width, &anchors, edges, stats);

    // 1d. Final zero-length/duplicate cleanup + collinear merge.
    remove_zero_and_duplicate_edges(ctx.dyn_idx, edges);
    merge_collinear_edges(ctx.dyn_idx, net, target_width, &anchors, edges, stats);
}

/// Exact integer collinear merge across unanchored degree-2 vertices of uniform `target_width`.
///
/// Builds mutable vertex adjacency once and sweeps sorted degree-2 candidate vertices in a single
/// pass (`O(E log E)`), deferring `dyn_idx` re-insertion of merged surviving edges until the end
/// of the pass.
fn merge_collinear_edges(
    dyn_idx: &mut CoarseBinGrid,
    net: NetId,
    target_width: Nm,
    anchors: &FxHashSet<(Point, u8)>,
    edges: &mut Vec<OptEdge>,
    stats: &mut PostOptStats,
) {
    let mut adj = build_adjacency(edges);
    let mut candidates: Vec<(Point, u8)> = adj
        .iter()
        .filter(|&(key, inc)| inc.len() == 2 && !anchors.contains(key))
        .map(|(&key, _)| key)
        .collect();
    candidates.sort_unstable_by_key(|&(p, li)| (li, p.x.0, p.y.0));

    let mut dirty = vec![false; edges.len()];
    let mut merged_any = false;

    for key in candidates {
        let Some(inc) = adj.get(&key) else {
            continue;
        };
        if inc.len() != 2 {
            continue;
        }
        let (e1_idx, e2_idx) = (inc[0].min(inc[1]), inc[0].max(inc[1]));
        let w = edges[e1_idx].track.width;
        if w != target_width || edges[e2_idx].track.width != target_width {
            continue;
        }
        let (p, li) = key;
        let a = other_endpoint(&edges[e1_idx].track, p);
        let b = other_endpoint(&edges[e2_idx].track, p);
        if !are_collinear_same_direction(a, p, b) {
            continue;
        }

        if let Some(tid2) = edges[e2_idx].tid.take() {
            dyn_idx.remove_track(tid2);
        }
        edges[e1_idx].track.start = a;
        edges[e1_idx].track.end = b;
        dirty[e1_idx] = true;

        adj.remove(&key);
        if let Some(inc_b) = adj.get_mut(&(b, li))
            && let Some(slot) = inc_b.iter_mut().find(|slot| **slot == e2_idx)
        {
            *slot = e1_idx;
        }

        stats.collinear_merges += 1;
        merged_any = true;
    }

    if merged_any {
        for (idx, e) in edges.iter_mut().enumerate() {
            if dirty[idx]
                && let Some(old_tid) = e.tid
            {
                dyn_idx.remove_track(old_tid);
                let new_tid =
                    dyn_idx.insert_track(e.track.segment(), e.track.width, e.layer_idx, net);
                e.tid = Some(new_tid);
            }
        }
        edges.retain(|e| e.tid.is_some());
    }
}

/// Iteratively prune unanchored degree-1 leaf edges (dangling spurs) via topological leaf peeling
/// (`O(E)`).
fn prune_dangling_spurs(
    dyn_idx: &mut CoarseBinGrid,
    target_width: Nm,
    anchors: &FxHashSet<(Point, u8)>,
    edges: &mut Vec<OptEdge>,
    stats: &mut PostOptStats,
) {
    let mut adj = build_adjacency(edges);
    let mut queue: VecDeque<(Point, u8)> = VecDeque::new();
    for e in edges.iter() {
        let Some(_) = e.tid else {
            continue;
        };
        if e.track.width != target_width {
            continue;
        }
        for p in [e.track.start, e.track.end] {
            let key = (p, e.layer_idx);
            if !anchors.contains(&key) && adj.get(&key).is_some_and(|inc| inc.len() == 1) {
                queue.push_back(key);
            }
        }
    }

    let mut pruned_any = false;
    while let Some(key) = queue.pop_front() {
        let Some(inc) = adj.get(&key) else {
            continue;
        };
        if inc.len() != 1 {
            continue;
        }
        let ei = inc[0];
        if edges[ei].track.width != target_width {
            continue;
        }
        let Some(tid) = edges[ei].tid.take() else {
            continue;
        };
        dyn_idx.remove_track(tid);
        stats.spurs_pruned += 1;
        pruned_any = true;

        let (p, li) = key;
        let other = other_endpoint(&edges[ei].track, p);
        adj.remove(&key);
        let other_key = (other, li);
        if !anchors.contains(&other_key)
            && let Some(inc_other) = adj.get_mut(&other_key)
        {
            if let Some(pos) = inc_other.iter().position(|&x| x == ei) {
                inc_other.swap_remove(pos);
            }
            if inc_other.len() == 1 {
                queue.push_back(other_key);
            }
        }
    }

    if pruned_any {
        edges.retain(|e| e.tid.is_some());
    }
}

/// Decompose the graph into maximal unanchored degree-2 chains of uniform `target_width`
/// and apply farthest-first 1- and 2-segment exact octilinear shortcutting.
fn shortcut_unanchored_chains(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    anchors: &FxHashSet<(Point, u8)>,
    edges: &mut Vec<OptEdge>,
    stats: &mut PostOptStats,
) {
    let adj = build_adjacency(edges);
    let is_interior = |v: (Point, u8)| -> bool {
        !anchors.contains(&v) && adj.get(&v).is_some_and(|inc| inc.len() == 2)
    };

    let mut visited_edge = vec![false; edges.len()];
    let mut endpoints: Vec<(Point, u8)> =
        adj.keys().copied().filter(|&v| !is_interior(v)).collect();
    endpoints.sort_unstable_by_key(|&(p, li)| (li, p.x.0, p.y.0));

    // Extract maximal chains `(layer_idx, points, edge_indices)`.
    let mut chains: Vec<(u8, Vec<Point>, Vec<usize>)> = Vec::new();
    for start_v in endpoints {
        let Some(inc) = adj.get(&start_v) else {
            continue;
        };
        let mut sorted_inc = inc.clone();
        sorted_inc.sort_unstable();
        for first_ei in sorted_inc {
            if visited_edge[first_ei] {
                continue;
            }
            visited_edge[first_ei] = true;
            let li = start_v.1;
            let mut pts = vec![start_v.0];
            let mut chain_edges = vec![first_ei];
            let mut cur_p = other_endpoint(&edges[first_ei].track, start_v.0);
            pts.push(cur_p);

            while is_interior((cur_p, li)) {
                let inc_cur = &adj[&(cur_p, li)];
                let next_ei = if inc_cur[0] == *chain_edges.last().unwrap() {
                    inc_cur[1]
                } else {
                    inc_cur[0]
                };
                if visited_edge[next_ei] {
                    break;
                }
                visited_edge[next_ei] = true;
                chain_edges.push(next_ei);
                cur_p = other_endpoint(&edges[next_ei].track, cur_p);
                pts.push(cur_p);
            }

            if chain_edges.len() >= 2 {
                chains.push((li, pts, chain_edges));
            }
        }
    }

    let board = ctx.static_idx.board();
    let mut pour_scratch = PourCrossScratch::new();
    for (li, mut pts, mut chain_edges) in chains {
        let layer_id = board.layers[li as usize].id;
        let max_steps = pts.len();
        let mut i = 0usize;
        for _ in 0..max_steps {
            if i + 2 >= pts.len() {
                break;
            }
            for j in (i + 2..pts.len()).rev() {
                let a = pts[i];
                let b = pts[j];
                let old_segs = pts[i..=j].windows(2).len();
                let mut old_len_nm = 0u64;
                let mut old_pour_pen = 0u64;
                for w in pts[i..=j].windows(2) {
                    let seg = Segment::new(w[0], w[1]);
                    old_len_nm = old_len_nm.saturating_add(seg.length_nm().round() as u64);
                    old_pour_pen = old_pour_pen.saturating_add(
                        ctx.pour_penalties.pour_cross_penalty_nm_with_scratch(
                            seg,
                            li,
                            net,
                            &mut pour_scratch,
                        ),
                    );
                }

                // Build candidate 1-seg or 2-seg exact octilinear shortcuts.
                let mut candidates: Vec<Vec<Point>> = Vec::with_capacity(2);
                if a == b {
                    candidates.push(vec![a]);
                } else if is_octilinear(a, b) {
                    candidates.push(vec![a, b]);
                } else {
                    for mid in octilinear_doglegs(a, b).into_iter().flatten() {
                        candidates.push(vec![a, mid, b]);
                    }
                }

                let mut best_cand: Option<(u64, u64, usize, Vec<Point>)> = None;
                for cand in candidates {
                    let new_segs = cand.windows(2).len();
                    let mut new_len_nm = 0u64;
                    let mut new_pour_pen = 0u64;
                    for w in cand.windows(2) {
                        let seg = Segment::new(w[0], w[1]);
                        new_len_nm = new_len_nm.saturating_add(seg.length_nm().round() as u64);
                        new_pour_pen = new_pour_pen.saturating_add(
                            ctx.pour_penalties.pour_cross_penalty_nm_with_scratch(
                                seg,
                                li,
                                net,
                                &mut pour_scratch,
                            ),
                        );
                    }
                    // Strictly fewer segments or strictly shorter wirelength, without
                    // regressing wirelength or ADR-0011 pour-crossing penalty.
                    let improved = new_segs < old_segs || new_len_nm < old_len_nm;
                    if !improved || new_pour_pen > old_pour_pen {
                        continue;
                    }
                    let all_legal = cand.windows(2).all(|w| {
                        is_segment_fully_legal(
                            ctx.static_idx,
                            ctx.dyn_idx,
                            Segment::new(w[0], w[1]),
                            target_width,
                            li,
                            net,
                            &mut ctx.counters.narrowphase,
                            ctx.dyn_candidates,
                            ctx.dyn_dist_calls,
                        )
                    });
                    if !all_legal {
                        continue;
                    }
                    let key = (new_pour_pen, new_len_nm, new_segs);
                    if best_cand.as_ref().is_none_or(|b| key < (b.0, b.1, b.2)) {
                        best_cand = Some((new_pour_pen, new_len_nm, new_segs, cand));
                    }
                }

                if let Some((_, _, new_segs, cand)) = best_cand {
                    // Remove old edges in i..j from dyn_idx and mark dead.
                    for &ei in &chain_edges[i..j] {
                        if let Some(tid) = edges[ei].tid.take() {
                            ctx.dyn_idx.remove_track(tid);
                        }
                    }
                    // Insert replacement edges into dyn_idx and edges vec.
                    let mut new_edge_indices = Vec::with_capacity(new_segs);
                    for w in cand.windows(2) {
                        let seg = Segment::new(w[0], w[1]);
                        let tid = ctx.dyn_idx.insert_track(seg, target_width, li, net);
                        let new_ei = edges.len();
                        edges.push(OptEdge {
                            track: Track {
                                net,
                                layer: layer_id,
                                start: w[0],
                                end: w[1],
                                width: target_width,
                            },
                            layer_idx: li,
                            tid: Some(tid),
                        });
                        new_edge_indices.push(new_ei);
                    }
                    pts.splice(i..=j, cand);
                    chain_edges.splice(i..j, new_edge_indices);
                    stats.shortcuts_accepted += 1;
                    break;
                }
            }
            i += 1;
        }
    }

    edges.retain(|e| e.tid.is_some());
}

// ============================================================================
// Stage 2: Toggleable Via Minimization
// ============================================================================

/// Returns `true` if `pos` lies inside any same-net **Plane Trunk** polygon on any layer
/// within `lo_layer..=hi_layer`.
fn via_contacts_plane_trunk(
    pos: Point,
    lo_layer: u8,
    hi_layer: u8,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
) -> bool {
    trunks.iter().any(|&(t_layer, polys)| {
        t_layer >= lo_layer && t_layer <= hi_layer && polys.iter().any(|ip| ip.contains_point(pos))
    })
}

/// Compute the sorted set of distinct copper layers within `v.lo_layer..=v.hi_layer` where
/// same-net live routed tracks, locked tracks, or flashed pads make copper **Electrical Contact**
/// with `v.via.position` (queried via `dyn_idx` and `static_idx`).
fn via_touched_layers(
    static_idx: &StaticIndex<'_>,
    dyn_idx: &mut CoarseBinGrid,
    net: NetId,
    v: &OptVia,
) -> Vec<u8> {
    let board = static_idx.board();
    let pos = v.via.position;
    let via_r = v.via.diameter.half_f64();
    let via_r_ceil = v.via.diameter.half_ceil().0.max(0);
    let eps_ceil = CONTACT_EPS_NM.ceil() as i64;
    let q = Rect::new(pos, pos)
        .expand_saturating(Nm(via_r_ceil.saturating_add(eps_ceil).saturating_add(1)));
    let mut layers: Vec<u8> = Vec::new();

    for li in v.lo_layer..=v.hi_layer {
        let layer_id = board.layers[li as usize].id;

        let mut touched_routed = false;
        if dyn_idx.live_track_count() != 0 {
            dyn_idx.query_tracks(li, q, |_, dt| {
                if !touched_routed
                    && dt.net == net
                    && point_to_segment_distance_nm(pos, dt.seg)
                        <= dt.width.half_f64() + via_r + CONTACT_EPS_NM
                {
                    touched_routed = true;
                }
            });
        }
        if touched_routed {
            layers.push(li);
            continue;
        }

        let mut touched_locked = false;
        let lt_tree = &static_idx.locked_track_trees()[li as usize];
        if !lt_tree.is_empty() {
            let _ = lt_tree.query_while(q, |ti_u32| {
                let lt = &static_idx.locked_tracks()[ti_u32 as usize];
                if lt.track.net == net
                    && point_to_segment_distance_nm(pos, lt.track.segment())
                        <= lt.track.width.half_f64() + via_r + CONTACT_EPS_NM
                {
                    touched_locked = true;
                    return ControlFlow::Break(());
                }
                ControlFlow::Continue(())
            });
        }
        if touched_locked {
            layers.push(li);
            continue;
        }

        let mut touched_pad = false;
        let pad_tree = &static_idx.pad_trees()[li as usize];
        if !pad_tree.is_empty() {
            let _ = pad_tree.query_while(q, |pi_u32| {
                let pad = &board.pads[pi_u32 as usize];
                if pad.net == Some(net)
                    && pad.layers.contains(layer_id)
                    && point_to_pad_distance_nm(pos, pad) <= via_r + CONTACT_EPS_NM
                {
                    touched_pad = true;
                    return ControlFlow::Break(());
                }
                ControlFlow::Continue(())
            });
        }
        if touched_pad {
            layers.push(li);
        }
    }
    layers
}

/// Returns `true` if `pos` touches any same-net pad, locked track, locked via, or PlaneTrunk.
fn via_has_fixed_contact(
    static_idx: &StaticIndex<'_>,
    net: NetId,
    v: &OptVia,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
) -> bool {
    if via_contacts_plane_trunk(v.via.position, v.lo_layer, v.hi_layer, trunks) {
        return true;
    }
    let board = static_idx.board();
    let pos = v.via.position;
    let via_r = v.via.diameter.half_f64();
    if board.pads_on_net(net).any(|pad| {
        (v.lo_layer..=v.hi_layer).any(|li| pad.layers.contains(board.layers[li as usize].id))
            && point_to_pad_distance_nm(pos, pad) <= via_r
    }) {
        return true;
    }
    if static_idx.locked_tracks().iter().any(|lt| {
        lt.track.net == net
            && lt.layer_idx >= v.lo_layer
            && lt.layer_idx <= v.hi_layer
            && point_to_segment_distance_nm(pos, lt.track.segment())
                <= lt.track.width.half_f64() + via_r
    }) {
        return true;
    }
    static_idx.locked_vias().iter().any(|lv| {
        lv.via.net == net
            && lv.lo <= v.hi_layer
            && v.lo_layer <= lv.hi
            && pos.distance_nm(lv.via.position) <= lv.via.diameter.half_f64() + via_r
    })
}

/// Exact `u64` cost of a single-layer polyline `pts` on `layer_idx` matching Hybrid C2 A\*'s
/// cost model (length, preferred-direction bias, `Power`-layer surcharge, bend cost, and
/// ADR-0011 pour-crossing penalty).
fn evaluate_chain_cost_nm(
    cfg: &PostOptConfig<'_>,
    pour_penalties: &PourPenalties<'_>,
    pts: &[Point],
    layer_idx: u8,
    net: NetId,
) -> u64 {
    if pts.len() < 2 {
        return 0;
    }
    let multi_layer = cfg.routable_layers.len() > 1;
    let prefer_horiz = cfg
        .routable_layers
        .iter()
        .position(|&l| l == layer_idx)
        .is_none_or(|rank| rank % 2 == 0);
    let on_power = cfg
        .power_layer_mask
        .get(layer_idx as usize)
        .copied()
        .unwrap_or(false);

    let mut total = 0u64;
    let mut prev_dir: Option<(i64, i64)> = None;
    let mut pour_scratch = PourCrossScratch::new();
    for w in pts.windows(2) {
        let seg = Segment::new(w[0], w[1]);
        let len_f = seg.length_nm();
        let mut cost = len_f.round() as u64;

        let dx = w[1].x.0 - w[0].x.0;
        let dy = w[1].y.0 - w[0].y.0;
        let dir = (dx.signum(), dy.signum());

        if multi_layer {
            let wrong_dir =
                (prefer_horiz && dx == 0 && dy != 0) || (!prefer_horiz && dy == 0 && dx != 0);
            if wrong_dir {
                cost = cost.saturating_add((len_f * cfg.layer_bias_factor).round() as u64);
            }
        }
        if on_power {
            cost = cost.saturating_add((len_f * cfg.power_layer_surcharge_factor).round() as u64);
        }
        if let Some(pd) = prev_dir
            && pd != dir
        {
            cost = cost.saturating_add(cfg.bend_cost_nm);
        }
        cost = cost.saturating_add(pour_penalties.pour_cross_penalty_nm_with_scratch(
            seg,
            layer_idx,
            net,
            &mut pour_scratch,
        ));
        total = total.saturating_add(cost);
        prev_dir = Some(dir);
    }
    total
}

/// Stage 2: Toggleable via minimization (dangling/duplicate removal + local via-pair promotion).
/// Returns `true` if any via was removed or promoted (triggering re-cleanup).
fn run_via_minimization(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &mut Vec<OptVia>,
    stats: &mut PostOptStats,
) -> bool {
    let mut any_changed = false;

    // 2a. Remove duplicate coaxial vias.
    let mut seen_vias: FxHashSet<(i64, i64, u8, u8)> = FxHashSet::default();
    for v in vias.iter_mut() {
        let Some(vid) = v.vid else {
            continue;
        };
        let key = (
            v.via.position.x.0,
            v.via.position.y.0,
            v.lo_layer,
            v.hi_layer,
        );
        if !seen_vias.insert(key) {
            ctx.dyn_idx.remove_via(vid);
            v.vid = None;
            stats.dangling_vias_removed += 1;
            any_changed = true;
        }
    }
    vias.retain(|v| v.vid.is_some());

    // 2b. Remove dangling / unused vias (touched on <= 1 layer and not PlaneTrunk drop vias,
    //     or redundant with a same-net THT pad at the exact same position).
    for v in vias.iter_mut() {
        let Some(vid) = v.vid else {
            continue;
        };
        if via_contacts_plane_trunk(v.via.position, v.lo_layer, v.hi_layer, trunks) {
            continue;
        }
        let touched = via_touched_layers(ctx.static_idx, ctx.dyn_idx, net, v);
        let redundant_tht =
            has_same_net_tht_pad_covering_layers(ctx.static_idx, v.via.position, net, &touched);
        if touched.len() <= 1 || redundant_tht {
            ctx.dyn_idx.remove_via(vid);
            v.vid = None;
            stats.dangling_vias_removed += 1;
            any_changed = true;
        }
    }
    vias.retain(|v| v.vid.is_some());

    // 2c. Local via-pair promotion.
    let max_promotions = vias.len();
    for _ in 0..max_promotions {
        let promoted = try_promote_one_via_pair(ctx, net, target_width, trunks, edges, vias, stats);
        if !promoted {
            break;
        }
        any_changed = true;
    }

    any_changed
}

/// Attempt to promote a single via-pair bridge `(v_a, v_b)` on `L_b` onto shared outer layer
/// `L_a`, eliminating both vias if strictly cheaper and legally routable on `L_a`.
fn try_promote_one_via_pair(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &mut Vec<OptVia>,
    stats: &mut PostOptStats,
) -> bool {
    let adj = build_adjacency(edges);
    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);

    // Precompute removable via metadata: (via_idx, pos, layer_0, layer_1).
    let mut via_meta: Vec<(usize, Point, u8, u8)> = Vec::new();
    let mut via_by_pos: FxHashMap<Point, usize> = FxHashMap::default();
    for (vi, v) in vias.iter().enumerate() {
        if via_has_fixed_contact(ctx.static_idx, net, v, trunks) {
            continue;
        }
        let touched = via_touched_layers(ctx.static_idx, ctx.dyn_idx, net, v);
        if touched.len() == 2 {
            via_meta.push((vi, v.via.position, touched[0], touched[1]));
            via_by_pos.insert(v.via.position, vi);
        }
    }
    via_meta.sort_unstable_by_key(|&(_, p, l0, l1)| (p.x.0, p.y.0, l0, l1));

    let board = ctx.static_idx.board();

    for &(vi_a, p_a, l0, l1) in &via_meta {
        for (layer_b, layer_a) in [(l0, l1), (l1, l0)] {
            if !ctx.cfg.routable_layers.contains(&layer_a) {
                continue;
            }
            let Some(inc_b) = adj.get(&(p_a, layer_b)) else {
                continue;
            };
            if inc_b.len() != 1 {
                continue;
            }
            let first_ei = inc_b[0];
            if edges[first_ei].track.width != target_width {
                continue;
            }

            // Walk the degree-2 chain on `layer_b` from `(p_a, layer_b)`.
            let mut bridge_pts = vec![p_a];
            let mut bridge_edges = vec![first_ei];
            let mut cur = other_endpoint(&edges[first_ei].track, p_a);
            bridge_pts.push(cur);

            loop {
                if let Some(&vi_b) = via_by_pos.get(&cur)
                    && vi_b != vi_a
                {
                    // Check `v_b` touches the exact same layer pair `{layer_a, layer_b}` and
                    // has degree 1 on `layer_b`.
                    let b_touches =
                        via_touched_layers(ctx.static_idx, ctx.dyn_idx, net, &vias[vi_b]);
                    let b_deg_b = adj.get(&(cur, layer_b)).map_or(0, Vec::len);
                    if !b_touches.contains(&layer_a) || b_deg_b != 1 {
                        break;
                    }

                    // Found candidate via pair `(vi_a, vi_b)`! Exclude both live candidate vias
                    // so `antipad_web_penalty_nm` does not self-count them in `dyn_idx`.
                    let mut exclude = [DynViaId(0); 2];
                    let mut excl_len = 0;
                    if let Some(vid_a) = vias[vi_a].vid {
                        exclude[excl_len] = vid_a;
                        excl_len += 1;
                    }
                    if let Some(vid_b) = vias[vi_b].vid {
                        exclude[excl_len] = vid_b;
                        excl_len += 1;
                    }
                    let exclude_vias = &exclude[..excl_len];
                    let p_b = cur;
                    let antipad_a = ctx.pour_penalties.antipad_web_penalty_nm(
                        ctx.static_idx,
                        ctx.dyn_idx,
                        p_a,
                        vias[vi_a].via.diameter,
                        vias[vi_a].lo_layer,
                        vias[vi_a].hi_layer,
                        net,
                        exclude_vias,
                    );
                    let antipad_b = ctx.pour_penalties.antipad_web_penalty_nm(
                        ctx.static_idx,
                        ctx.dyn_idx,
                        p_b,
                        vias[vi_b].via.diameter,
                        vias[vi_b].lo_layer,
                        vias[vi_b].hi_layer,
                        net,
                        exclude_vias,
                    );
                    let old_bridge_cost = evaluate_chain_cost_nm(
                        ctx.cfg,
                        ctx.pour_penalties,
                        &bridge_pts,
                        layer_b,
                        net,
                    );
                    let old_cost = ctx
                        .cfg
                        .via_cost_nm
                        .saturating_mul(2)
                        .saturating_add(antipad_a)
                        .saturating_add(antipad_b)
                        .saturating_add(old_bridge_cost);

                    if let Some((new_pts, new_cost)) =
                        find_promoted_bridge_on_layer(ctx, net, target_width, p_a, p_b, layer_a)
                        && new_cost < old_cost
                    {
                        // Accept promotion! Remove old `layer_b` bridge tracks and both vias.
                        for &ei in &bridge_edges {
                            if let Some(tid) = edges[ei].tid.take() {
                                ctx.dyn_idx.remove_track(tid);
                            }
                        }
                        if let Some(vid_a) = vias[vi_a].vid.take() {
                            ctx.dyn_idx.remove_via(vid_a);
                        }
                        if let Some(vid_b) = vias[vi_b].vid.take() {
                            ctx.dyn_idx.remove_via(vid_b);
                        }

                        // Insert new `layer_a` tracks.
                        let layer_a_id = board.layers[layer_a as usize].id;
                        for w in new_pts.windows(2) {
                            if w[0] != w[1] {
                                let seg = Segment::new(w[0], w[1]);
                                let tid = ctx.dyn_idx.insert_track(seg, target_width, layer_a, net);
                                edges.push(OptEdge {
                                    track: Track {
                                        net,
                                        layer: layer_a_id,
                                        start: w[0],
                                        end: w[1],
                                        width: target_width,
                                    },
                                    layer_idx: layer_a,
                                    tid: Some(tid),
                                });
                            }
                        }

                        edges.retain(|e| e.tid.is_some());
                        vias.retain(|v| v.vid.is_some());
                        stats.via_pairs_promoted += 1;
                        return true;
                    }
                    break;
                }

                // Continue walking only through unanchored degree-2 vertices of `target_width`.
                if anchors.contains(&(cur, layer_b)) {
                    break;
                }
                let Some(inc_cur) = adj.get(&(cur, layer_b)) else {
                    break;
                };
                if inc_cur.len() != 2 {
                    break;
                }
                let prev_ei = *bridge_edges.last().unwrap();
                let next_ei = if inc_cur[0] == prev_ei {
                    inc_cur[1]
                } else {
                    inc_cur[0]
                };
                if bridge_edges.contains(&next_ei) {
                    break;
                }
                bridge_edges.push(next_ei);
                cur = other_endpoint(&edges[next_ei].track, cur);
                bridge_pts.push(cur);
            }
        }
    }

    false
}

/// Try to route a 0-via bridge from `p_a` to `p_b` strictly on `layer_a`:
/// 1. Direct 1- or 2-segment exact octilinear dogleg (fast path).
/// 2. Bounded `500`-pop single-layer Hybrid C2 A\* fallback.
fn find_promoted_bridge_on_layer(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    p_a: Point,
    p_b: Point,
    layer_a: u8,
) -> Option<(Vec<Point>, u64)> {
    // 1. Direct 1- or 2-segment octilinear shortcut.
    let mut direct_cands: Vec<Vec<Point>> = Vec::with_capacity(2);
    if p_a == p_b {
        return Some((vec![p_a], 0));
    }
    if is_octilinear(p_a, p_b) {
        direct_cands.push(vec![p_a, p_b]);
    } else {
        for mid in octilinear_doglegs(p_a, p_b).into_iter().flatten() {
            direct_cands.push(vec![p_a, mid, p_b]);
        }
    }

    let mut best_direct: Option<(Vec<Point>, u64)> = None;
    for cand in direct_cands {
        let legal = cand.windows(2).all(|w| {
            is_segment_fully_legal(
                ctx.static_idx,
                ctx.dyn_idx,
                Segment::new(w[0], w[1]),
                target_width,
                layer_a,
                net,
                &mut ctx.counters.narrowphase,
                ctx.dyn_candidates,
                ctx.dyn_dist_calls,
            )
        });
        if legal {
            let cost = evaluate_chain_cost_nm(ctx.cfg, ctx.pour_penalties, &cand, layer_a, net);
            if best_direct.as_ref().is_none_or(|b| cost < b.1) {
                best_direct = Some((cand, cost));
            }
        }
    }
    if best_direct.is_some() {
        return best_direct;
    }

    // 2. Bounded 500-pop single-layer A* fallback.
    let params = AstarParams {
        steiner_pitch_nm: ctx.cfg.steiner_pitch_nm.max(100_000),
        local_steiner_pitch_nm: ctx.cfg.local_steiner_pitch_nm.max(50_000),
        via_cost_nm: ctx.cfg.via_cost_nm,
        bend_cost_nm: ctx.cfg.bend_cost_nm,
        layer_bias_factor: ctx.cfg.layer_bias_factor,
        power_layer_surcharge_factor: ctx.cfg.power_layer_surcharge_factor,
        heuristic_weight: 1.0,
        max_pops: VIA_PROMOTION_ASTAR_MAX_POPS,
    };
    let sources = [AstarEndpoint {
        pos: p_a,
        layer_idx: layer_a,
        tag: 0,
    }];
    let targets = [AstarEndpoint {
        pos: p_b,
        layer_idx: layer_a,
        tag: 0,
    }];
    let single_layer = [layer_a];

    let mut evaluator =
        StrictPourDynamicEvaluator::new(ctx.static_idx, ctx.dyn_idx, ctx.pour_penalties);
    let query = AstarQuery {
        static_idx: ctx.static_idx,
        rails: ctx.rails,
        net,
        active_w: target_width,
        routable_layers: &single_layer,
        power_layer_mask: ctx.cfg.power_layer_mask,
        sources: &sources,
        targets: &targets,
        params: &params,
    };
    let res = run_hybrid_c2_astar(&query, ctx.scratch, &mut evaluator, ctx.counters);
    *ctx.dyn_candidates += evaluator.strict.dyn_candidates;
    *ctx.dyn_dist_calls += evaluator.strict.dist_calls;

    if let Ok(path) = res
        && path.vias.is_empty()
        && path.chain.iter().all(|&(_, l)| l == layer_a)
    {
        let pts: Vec<Point> = path.chain.into_iter().map(|(p, _)| p).collect();
        let cost = evaluate_chain_cost_nm(ctx.cfg, ctx.pour_penalties, &pts, layer_a, net);
        return Some((pts, cost));
    }
    None
}

// ============================================================================
// Stage 3: Toggleable Trace Spreading / Corridor Centering
// ============================================================================

/// Exact integer parameterization for sliding an octilinear segment `A -> B` perpendicularly
/// along its adjacent octilinear neighbors `P -> A` and `B -> Q`.
#[derive(Copy, Clone, Debug)]
struct SlideGeometry {
    a: Point,
    b: Point,
    /// Change in `a` per unit `k`: `a'(k) = a + k * (da_x, da_y)`.
    da_x: i64,
    da_y: i64,
    /// Change in `b` per unit `k`: `b'(k) = b + k * (db_x, db_y)`.
    db_x: i64,
    db_y: i64,
    /// `true` if `A -> B` is a 45° diagonal (Euclidean shift per unit `k` is `sqrt(2)`).
    is_diagonal: bool,
    /// Maximum legal positive `k` (`>= 0`, clamped by neighbor non-reversal and cap).
    k_pos_max: i64,
    /// Maximum legal negative `k` magnitude (`>= 0`, so `k in [-k_neg_max, +k_pos_max]`).
    k_neg_max: i64,
}

impl SlideGeometry {
    /// Compute exact octilinear slide geometry for `P -> A -> B -> Q`, capped at `cap_nm`.
    /// Returns `None` if `A -> B` or either neighbor cannot slide cleanly without breaking
    /// octilinearity.
    fn new(p: Point, a: Point, b: Point, q: Point, cap_nm: i64) -> Option<Self> {
        if cap_nm <= 0 || a == b || p == a || b == q || p == q {
            return None;
        }
        if !is_octilinear(p, a) || !is_octilinear(a, b) || !is_octilinear(b, q) {
            return None;
        }

        let dx = b.x.0 - a.x.0;
        let dy = b.y.0 - a.y.0;
        let ux_p = (a.x.0 - p.x.0).signum();
        let uy_p = (a.y.0 - p.y.0).signum();
        let ux_q = (b.x.0 - q.x.0).signum();
        let uy_q = (b.y.0 - q.y.0).signum();

        let (da_x, da_y, db_x, db_y, is_diagonal, k_cap) = if dy == 0 {
            // Horizontal A -> B: slide in Y by k.
            if uy_p == 0 || uy_q == 0 {
                return None;
            }
            (ux_p * uy_p, 1, ux_q * uy_q, 1, false, cap_nm)
        } else if dx == 0 {
            // Vertical A -> B: slide in X by k.
            if ux_p == 0 || ux_q == 0 {
                return None;
            }
            (1, ux_p * uy_p, 1, ux_q * uy_q, false, cap_nm)
        } else {
            // 45° diagonal A -> B: normal (nx, ny) = (-sy, sx), slide by k * (nx, ny).
            let sx = dx.signum();
            let sy = dy.signum();
            let nx = -sy;
            let ny = sx;

            // Neighbor P -> A slide per unit k.
            let (da_x, da_y) = if uy_p == 0 {
                // Horizontal P -> A: slides by 2*k*nx in X.
                (2 * nx, 0)
            } else if ux_p == 0 {
                // Vertical P -> A: slides by 2*k*ny in Y.
                (0, 2 * ny)
            } else if ux_p * sx + uy_p * sy == 0 {
                // Perpendicular 45° P -> A: slides by k*(nx, ny).
                (nx, ny)
            } else {
                // Collinear 45° P -> A.
                return None;
            };

            // Neighbor Q -> B slide per unit k.
            let (db_x, db_y) = if uy_q == 0 {
                (2 * nx, 0)
            } else if ux_q == 0 {
                (0, 2 * ny)
            } else if ux_q * sx + uy_q * sy == 0 {
                (nx, ny)
            } else {
                return None;
            };

            let k_cap = ((cap_nm as f64) / SQRT_2).floor() as i64;
            (da_x, da_y, db_x, db_y, true, k_cap)
        };

        if k_cap <= 0 {
            return None;
        }

        // Compute non-reversal bounds on k for P->A', B'->Q, and A'->B'.
        let mut k_min = -k_cap;
        let mut k_max = k_cap;

        // Helper: enforce `init_len + k * rate >= 0` (where `init_len >= 0`).
        let mut clamp_non_neg = |init_len: i64, rate: i64| {
            if rate > 0 {
                // k >= -floor(init_len / rate)
                k_min = k_min.max(-(init_len / rate));
            } else if rate < 0 {
                // k <= floor(init_len / (-rate))
                k_max = k_max.min(init_len / (-rate));
            }
        };

        // 1. Non-reversal of P -> A': project onto unit-like direction (ux_p, uy_p).
        if ux_p != 0 {
            clamp_non_neg((a.x.0 - p.x.0).abs(), da_x * ux_p);
        } else {
            clamp_non_neg((a.y.0 - p.y.0).abs(), da_y * uy_p);
        }

        // 2. Non-reversal of Q -> B': project onto (ux_q, uy_q).
        if ux_q != 0 {
            clamp_non_neg((b.x.0 - q.x.0).abs(), db_x * ux_q);
        } else {
            clamp_non_neg((b.y.0 - q.y.0).abs(), db_y * uy_q);
        }

        // 3. Non-reversal of A' -> B': project onto (dx.signum(), dy.signum()).
        if dx != 0 {
            let sx = dx.signum();
            clamp_non_neg(dx.abs(), (db_x - da_x) * sx);
        } else {
            let sy = dy.signum();
            clamp_non_neg(dy.abs(), (db_y - da_y) * sy);
        }

        let k_pos_max = k_max.max(0);
        let k_neg_max = (-k_min).max(0);
        if k_pos_max == 0 && k_neg_max == 0 {
            return None;
        }

        Some(Self {
            a,
            b,
            da_x,
            da_y,
            db_x,
            db_y,
            is_diagonal,
            k_pos_max,
            k_neg_max,
        })
    }

    #[inline]
    fn shifted_points(&self, k: i64) -> (Point, Point) {
        let a_p = Point::nm(
            self.a.x.0.saturating_add(k.saturating_mul(self.da_x)),
            self.a.y.0.saturating_add(k.saturating_mul(self.da_y)),
        );
        let b_p = Point::nm(
            self.b.x.0.saturating_add(k.saturating_mul(self.db_x)),
            self.b.y.0.saturating_add(k.saturating_mul(self.db_y)),
        );
        (a_p, b_p)
    }

    #[inline]
    fn shift_magnitude_nm(&self, k: i64) -> i64 {
        let ak = k.abs();
        if self.is_diagonal {
            (ak as f64 * SQRT_2).round() as i64
        } else {
            ak
        }
    }
}

/// Check legality of the 3-segment shifted triplet `(P -> A', A' -> B', B' -> Q)`.
#[expect(clippy::too_many_arguments)]
fn is_triplet_legal(
    ctx: &mut PostOptContext<'_, '_>,
    p: Point,
    a_p: Point,
    b_p: Point,
    q: Point,
    width: Nm,
    layer_idx: u8,
    net: NetId,
) -> bool {
    for (u, v) in [(p, a_p), (a_p, b_p), (b_p, q)] {
        if u != v
            && !is_segment_fully_legal(
                ctx.static_idx,
                ctx.dyn_idx,
                Segment::new(u, v),
                width,
                layer_idx,
                net,
                &mut ctx.counters.narrowphase,
                ctx.dyn_candidates,
                ctx.dyn_dist_calls,
            )
        {
            return false;
        }
    }
    true
}

#[inline]
fn triplet_length_nm(p: Point, a: Point, b: Point, q: Point) -> u64 {
    let mut total = 0u64;
    for (u, v) in [(p, a), (a, b), (b, q)] {
        if u != v {
            total = total.saturating_add(Segment::new(u, v).length_nm().round() as u64);
        }
    }
    total
}

#[inline]
#[expect(clippy::too_many_arguments)]
fn triplet_pour_penalty(
    pour_penalties: &PourPenalties<'_>,
    pour_scratch: &mut PourCrossScratch,
    p: Point,
    a: Point,
    b: Point,
    q: Point,
    layer_idx: u8,
    net: NetId,
) -> u64 {
    let mut total = 0u64;
    for (u, v) in [(p, a), (a, b), (b, q)] {
        if u != v {
            total = total.saturating_add(pour_penalties.pour_cross_penalty_nm_with_scratch(
                Segment::new(u, v),
                layer_idx,
                net,
                pour_scratch,
            ));
        }
    }
    total
}

/// Bounded 8-step binary search for the maximum legal slide magnitude in `[0, max_k]`.
fn bsearch_slide_limit(max_k: i64, mut is_legal: impl FnMut(i64) -> bool) -> i64 {
    let mut lo = 0i64;
    let mut hi = max_k;
    for _ in 0..TRACE_SPREAD_BSEARCH_STEPS {
        if lo >= hi {
            break;
        }
        let mid = lo + (hi - lo + 1) / 2;
        if is_legal(mid) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }
    lo
}

/// Stage 3: Toggleable trace spreading / corridor centering.
///
/// Builds vertex adjacency once per pass and updates moved/collapsed endpoints in place (`O(E)`
/// per pass).
fn run_trace_spreading(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &[OptVia],
    stats: &mut PostOptStats,
) {
    let board = ctx.static_idx.board();
    let cap_nm = (board.rules.clearance.0.saturating_mul(2)).clamp(0, TRACE_SPREAD_MAX_CAP_NM);
    let mut pour_scratch = PourCrossScratch::new();

    for _pass in 0..TRACE_SPREAD_MAX_PASSES {
        let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);
        let mut adj = build_adjacency(edges);
        let mut moves_this_pass = 0u64;

        // Deterministic edge order by (layer_idx, min_x, min_y, max_x, max_y).
        let mut edge_order: Vec<usize> = (0..edges.len())
            .filter(|&i| edges[i].track.width == target_width)
            .collect();
        edge_order.sort_unstable_by_key(|&i| {
            let e = &edges[i];
            let s = e.track.start;
            let t = e.track.end;
            (
                e.layer_idx,
                s.x.0.min(t.x.0),
                s.y.0.min(t.y.0),
                s.x.0.max(t.x.0),
                s.y.0.max(t.y.0),
            )
        });

        for ei in edge_order {
            if edges[ei].tid.is_none() {
                continue;
            }
            let li = edges[ei].layer_idx;
            let a = edges[ei].track.start;
            let b = edges[ei].track.end;
            if anchors.contains(&(a, li)) || anchors.contains(&(b, li)) {
                continue;
            }

            // O(1) lookup of unique adjacent edges at `a` and `b` on `li` (must both be degree 2).
            let (Some(inc_a), Some(inc_b)) = (adj.get(&(a, li)), adj.get(&(b, li))) else {
                continue;
            };
            if inc_a.len() != 2 || inc_b.len() != 2 {
                continue;
            }
            let e_prev = if inc_a[0] == ei { inc_a[1] } else { inc_a[0] };
            let e_next = if inc_b[0] == ei { inc_b[1] } else { inc_b[0] };

            let p = other_endpoint(&edges[e_prev].track, a);
            let q = other_endpoint(&edges[e_next].track, b);
            let Some(geom) = SlideGeometry::new(p, a, b, q, cap_nm) else {
                continue;
            };

            let d_pos = bsearch_slide_limit(geom.k_pos_max, |mid| {
                let (a_p, b_p) = geom.shifted_points(mid);
                is_triplet_legal(ctx, p, a_p, b_p, q, target_width, li, net)
            });
            let d_neg = bsearch_slide_limit(geom.k_neg_max, |mid| {
                let (a_p, b_p) = geom.shifted_points(-mid);
                is_triplet_legal(ctx, p, a_p, b_p, q, target_width, li, net)
            });

            let k_mid = (d_pos - d_neg) / 2;
            if geom.shift_magnitude_nm(k_mid) < TRACE_SPREAD_MIN_MOVE_NM {
                continue;
            }

            let (a_new, b_new) = geom.shifted_points(k_mid);
            if !is_triplet_legal(ctx, p, a_new, b_new, q, target_width, li, net) {
                continue;
            }

            let old_len = triplet_length_nm(p, a, b, q);
            let new_len = triplet_length_nm(p, a_new, b_new, q);
            if new_len > old_len {
                continue;
            }

            let old_pour =
                triplet_pour_penalty(ctx.pour_penalties, &mut pour_scratch, p, a, b, q, li, net);
            let new_pour = triplet_pour_penalty(
                ctx.pour_penalties,
                &mut pour_scratch,
                p,
                a_new,
                b_new,
                q,
                li,
                net,
            );
            if new_pour > old_pour {
                continue;
            }

            // Apply slide in place and update both CoarseBinGrid and vertex adjacency incrementally.
            update_edge_endpoints_with_adj(ctx.dyn_idx, &mut adj, edges, e_prev, p, a_new, net);
            update_edge_endpoints_with_adj(ctx.dyn_idx, &mut adj, edges, ei, a_new, b_new, net);
            update_edge_endpoints_with_adj(ctx.dyn_idx, &mut adj, edges, e_next, b_new, q, net);

            moves_this_pass += 1;
            stats.spread_moves += 1;
        }

        // Finalize any collapsed zero-length segments before next pass or exit.
        remove_zero_and_duplicate_edges(ctx.dyn_idx, edges);
        if moves_this_pass == 0 {
            break;
        }
    }

    // Final collinear merge ONLY (no re-shortcutting, preserving centering).
    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);
    merge_collinear_edges(ctx.dyn_idx, net, target_width, &anchors, edges, stats);
}

#[inline]
fn adj_remove_edge(adj: &mut FxHashMap<(Point, u8), Vec<usize>>, p: Point, li: u8, ei: usize) {
    if let Some(inc) = adj.get_mut(&(p, li)) {
        if let Some(pos) = inc.iter().position(|&x| x == ei) {
            inc.swap_remove(pos);
        }
        if inc.is_empty() {
            adj.remove(&(p, li));
        }
    }
}

/// Update an edge's endpoints, synchronize its [`DynTrackId`] in `dyn_idx`, and keep the
/// mutable vertex adjacency map `adj` in exact lockstep (`O(1)` per moved edge).
fn update_edge_endpoints_with_adj(
    dyn_idx: &mut CoarseBinGrid,
    adj: &mut FxHashMap<(Point, u8), Vec<usize>>,
    edges: &mut [OptEdge],
    ei: usize,
    new_start: Point,
    new_end: Point,
    net: NetId,
) {
    let li = edges[ei].layer_idx;
    if edges[ei].tid.is_some() {
        let old_start = edges[ei].track.start;
        let old_end = edges[ei].track.end;
        adj_remove_edge(adj, old_start, li, ei);
        adj_remove_edge(adj, old_end, li, ei);
    }
    update_edge_endpoints(dyn_idx, &mut edges[ei], new_start, new_end, net);
    if edges[ei].tid.is_some() {
        adj.entry((new_start, li)).or_default().push(ei);
        adj.entry((new_end, li)).or_default().push(ei);
    }
}

/// Update an edge's endpoints and synchronize its [`DynTrackId`] in `dyn_idx`.
/// If `new_start == new_end`, removes the track from `dyn_idx` and clears `edge.tid`.
fn update_edge_endpoints(
    dyn_idx: &mut CoarseBinGrid,
    edge: &mut OptEdge,
    new_start: Point,
    new_end: Point,
    net: NetId,
) {
    if let Some(old_tid) = edge.tid.take() {
        dyn_idx.remove_track(old_tid);
    }
    edge.track.start = new_start;
    edge.track.end = new_end;
    if new_start != new_end {
        let new_tid = dyn_idx.insert_track(
            Segment::new(new_start, new_end),
            edge.track.width,
            edge.layer_idx,
            net,
        );
        edge.tid = Some(new_tid);
    }
}

/// Canonically normalize newly routed tracks, combine with verbatim locked / seeded copper,
/// and sort + deduplicate into a deterministic `(tracks, vias)` pair (ADR-0015 / #178).
pub fn canonicalize_solution_with_verbatim(
    newly_routed_tracks: &mut [Track],
    verbatim_tracks: &[Track],
    all_vias: &mut Vec<Via>,
) -> Vec<Track> {
    let mut tracks = Vec::with_capacity(newly_routed_tracks.len() + verbatim_tracks.len());
    for tr in newly_routed_tracks.iter_mut() {
        if tr.start != tr.end {
            normalize_track_endpoints(tr);
            tracks.push(tr.clone());
        }
    }
    for tr in verbatim_tracks {
        if tr.start != tr.end {
            tracks.push(tr.clone());
        }
    }

    tracks.sort_unstable_by_key(|t| {
        (
            t.net,
            t.layer,
            t.start.x.0,
            t.start.y.0,
            t.end.x.0,
            t.end.y.0,
            t.width.0,
        )
    });
    tracks.dedup();

    all_vias.sort_unstable_by_key(|v| {
        (
            v.net,
            v.position.x.0,
            v.position.y.0,
            v.start_layer,
            v.end_layer,
            v.diameter.0,
            v.drill.0,
        )
    });
    all_vias.dedup();

    tracks
}

/// Helper to build a [`Track`] on `layer` for unit tests and internal callers.
#[inline]
pub fn make_track(net: NetId, layer: LayerId, start: Point, end: Point, width: Nm) -> Track {
    Track {
        net,
        layer,
        start,
        end,
        width,
    }
}

/// Helper to build a through [`Via`] spanning `board.layers[0]`..`board.layers[last]`.
#[inline]
pub fn make_through_via(board: &Board, net: NetId, position: Point) -> Via {
    Via {
        net,
        position,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: board.layers[0].id,
        end_layer: board.layers[board.layers.len() - 1].id,
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::spatial::IndexedFilledPolygon;
    use pcb_core::{
        Board, DesignRules, FilledPolygon, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect,
        RouteSeed, Via,
    };
    use pcb_drc::check_drc;

    use super::*;

    fn test_rules() -> DesignRules {
        DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(200),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            edge_clearance: Nm::from_um(500),
            allow_via_in_pad: false,
            ..Default::default()
        }
    }

    fn default_opt_cfg<'a>(routable: &'a [u8], power_mask: &'a [bool]) -> PostOptConfig<'a> {
        PostOptConfig {
            enable_via_minimization: true,
            enable_trace_spreading: true,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 2.0,
            steiner_pitch_nm: 2_000_000,
            local_steiner_pitch_nm: 500_000,
            routable_layers: routable,
            power_layer_mask: power_mask,
        }
    }

    fn insert_tracks_into_grid(
        board: &Board,
        grid: &mut CoarseBinGrid,
        tracks: &[Track],
    ) -> Vec<DynTrackId> {
        tracks
            .iter()
            .map(|t| {
                let li = resolve_layer_index(board, t.layer).unwrap();
                grid.insert_track(t.segment(), t.width, li, t.net)
            })
            .collect()
    }

    fn insert_vias_into_grid(
        board: &Board,
        grid: &mut CoarseBinGrid,
        vias: &[Via],
    ) -> Vec<DynViaId> {
        vias.iter()
            .map(|v| {
                let (lo, hi) = resolve_via_span_indices(board, v).unwrap();
                grid.insert_via(v.position, v.diameter, v.drill, lo, hi, v.net)
            })
            .collect()
    }

    #[test]
    fn collinear_direction_and_merge_preserves_anchors_and_width_boundaries() {
        // Exact collinear same-direction checks across H, V, 45°, fold-back, and bends.
        assert!(are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(2.0, 0.0),
            Point::mm(5.0, 0.0)
        ));
        assert!(are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(2.0, 2.0),
            Point::mm(5.0, 5.0)
        ));
        assert!(!are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(5.0, 0.0),
            Point::mm(2.0, 0.0)
        ));
        assert!(!are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(2.0, 0.0),
            Point::mm(2.0, 3.0)
        ));
        assert!(!are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(2.0, 0.0),
            Point::mm(4.0, 2.0)
        ));

        let mut b =
            Board::builder("collinear", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P3",
            Point::mm(22.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();

        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let mut dyn_cands = 0u64;
        let mut dyn_dist = 0u64;

        let w = Nm::from_um(200);
        let w_neck = Nm::from_um(120);
        // P1(2,10) --neck(120um)--> (4,10) --200um--> (7,10) --200um--> P2(10,10)
        // --200um--> (14,10) --200um--> (18,10) --200um--> P3(22,10)
        // Plus a zero-length track and an exact duplicate track.
        let mut tracks = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(2.0, 10.0),
                Point::mm(4.0, 10.0),
                w_neck,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 10.0),
                Point::mm(7.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(7.0, 10.0),
                Point::mm(10.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(10.0, 10.0),
                Point::mm(14.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(14.0, 10.0),
                Point::mm(18.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(18.0, 10.0),
                Point::mm(22.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(14.0, 10.0),
                Point::mm(14.0, 10.0),
                w,
            ), // zero-len
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(18.0, 10.0),
                Point::mm(14.0, 10.0),
                w,
            ), // dup reversed
        ];
        let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = PostOptConfig {
            enable_via_minimization: false,
            enable_trace_spreading: false,
            ..default_opt_cfg(&routable, &power_mask)
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dyn_cands,
            dyn_dist_calls: &mut dyn_dist,
        };
        let mut bundle = NetRouteBundle {
            net: n1,
            tracks: &mut tracks,
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net(&mut ctx, &mut bundle);

        // Expect: (2,10)->(4,10) neckdown preserved, (4,10)->(10,10) merged (stopped at P2 anchor),
        // (10,10)->(22,10) merged (2 merges). Total 3 tracks, 3 merges.
        assert_eq!(stats.collinear_merges, 3);
        assert_eq!(tracks.len(), 3);
        assert_eq!(grid.live_track_count(), 3);
        assert!(tracks.iter().any(|t| t.width == w_neck));
        // P2(10,10) anchor must NOT be merged across.
        assert!(
            tracks
                .iter()
                .any(|t| t.start == Point::mm(10.0, 10.0) || t.end == Point::mm(10.0, 10.0))
        );
    }

    #[test]
    fn spur_pruning_removes_unanchored_dead_ends_but_preserves_anchors_and_neckdown() {
        let mut b =
            Board::builder("spurs", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(20.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();

        // PlaneTrunk polygon on TOP covering (12, 14) to anchor a zone-entry stub.
        let trunk_fp = FilledPolygon::new(
            Polygon::new(vec![
                Point::mm(11.0, 13.0),
                Point::mm(13.0, 13.0),
                Point::mm(13.0, 15.0),
                Point::mm(11.0, 15.0),
            ]),
            Vec::new(),
        );
        let indexed_fp = [IndexedFilledPolygon::new(&trunk_fp)];
        let trunks = [(0u8, indexed_fp.as_slice())];

        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let mut dyn_cands = 0u64;
        let mut dyn_dist = 0u64;

        let w = Nm::from_um(200);
        let w_neck = Nm::from_um(120);
        let mut tracks = vec![
            // Main path P1 -> (12,10) -> P2
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 10.0),
                Point::mm(12.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(12.0, 10.0),
                Point::mm(20.0, 10.0),
                w,
            ),
            // 2-segment unanchored dangling spur from (12,10) -> (12,6) -> (15,6)
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(12.0, 10.0),
                Point::mm(12.0, 6.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(12.0, 6.0),
                Point::mm(15.0, 6.0),
                w,
            ),
            // Anchored PlaneTrunk stub (12,10) -> (12,14) inside trunk_fp
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(12.0, 10.0),
                Point::mm(12.0, 14.0),
                w,
            ),
            // Neckdown stub (4,10) -> (4,8) with narrower width (must not be pruned)
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 10.0),
                Point::mm(4.0, 8.0),
                w_neck,
            ),
        ];
        let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = PostOptConfig {
            enable_via_minimization: false,
            enable_trace_spreading: false,
            ..default_opt_cfg(&routable, &power_mask)
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dyn_cands,
            dyn_dist_calls: &mut dyn_dist,
        };
        let mut bundle = NetRouteBundle {
            net: n1,
            tracks: &mut tracks,
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &trunks,
        };
        let stats = optimize_net(&mut ctx, &mut bundle);

        assert_eq!(stats.spurs_pruned, 2);
        // Remaining: P1->(12,10), (12,10)->P2, (12,10)->(12,14) trunk stub, (4,10)->(4,8) neckdown.
        assert_eq!(tracks.len(), 4);
        assert_eq!(grid.live_track_count(), 4);
        assert!(
            tracks
                .iter()
                .any(|t| t.end == Point::mm(12.0, 14.0) || t.start == Point::mm(12.0, 14.0))
        );
        assert!(tracks.iter().any(|t| t.width == w_neck));
    }

    #[test]
    fn shortcutting_1seg_2seg_respects_obstacles_and_adr0011_non_regression() {
        // 1. Unobstructed staircase between P1(4,4) and P2(12,12) collapses to a single 45° segment.
        let mut b = Board::builder("shortcut_clear", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 4.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(12.0, 12.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Foreign zone on TOP covering the direct diagonal (7..9, 7..9) for ADR-0011 test.
        let mut b_pour = b.clone();
        b_pour.add_zone(
            n2,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(6.0, 6.0),
                Point::mm(10.0, 6.0),
                Point::mm(10.0, 10.0),
                Point::mm(6.0, 10.0),
            ]),
            Nm::from_um(200),
        );
        let board_clear = b.build();
        let board_pour = b_pour.build();

        let w = Nm::from_um(200);
        let staircase = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 4.0),
                Point::mm(4.0, 12.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 12.0),
                Point::mm(8.0, 12.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(8.0, 12.0),
                Point::mm(8.0, 14.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(8.0, 14.0),
                Point::mm(12.0, 14.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(12.0, 14.0),
                Point::mm(12.0, 12.0),
                w,
            ),
        ];

        // Case A: Clear board -> collapses to 1 exact 45° segment (4,4)->(12,12).
        {
            let static_idx = StaticIndex::build(&board_clear, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board_clear, &static_idx, 0.40, Nm::from_um(375));
            let rails = EscapeRails::build(&board_clear);
            let mut grid =
                CoarseBinGrid::with_default_bin_size(board_clear.outline, board_clear.layers.len());
            let mut tracks = staircase.clone();
            let mut track_ids = insert_tracks_into_grid(&board_clear, &mut grid, &tracks);
            let mut vias = Vec::new();
            let mut via_ids = Vec::new();
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let routable = [0u8, 1u8];
            let power_mask = [false, false];
            let cfg = PostOptConfig {
                enable_via_minimization: false,
                enable_trace_spreading: false,
                ..default_opt_cfg(&routable, &power_mask)
            };
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
            };
            let mut bundle = NetRouteBundle {
                net: n1,
                tracks: &mut tracks,
                track_ids: &mut track_ids,
                vias: &mut vias,
                via_ids: &mut via_ids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle);
            assert!(stats.shortcuts_accepted >= 1);
            assert_eq!(tracks.len(), 1);
            assert_eq!(tracks[0].start, Point::mm(4.0, 4.0));
            assert_eq!(tracks[0].end, Point::mm(12.0, 12.0));
        }

        // Case B: Penalized pour zone blocks direct diagonal -> must NOT cut through pour;
        // still simplifies the outer detour (8,12)->(8,14)->(12,14)->(12,12) to (8,12)->(12,12)
        // and merges (4,12)->(8,12)->(12,12) into (4,12)->(12,12)!
        {
            let static_idx = StaticIndex::build(&board_pour, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board_pour, &static_idx, 0.40, Nm::from_um(375));
            assert!(pp.is_pour_cross_active());
            let rails = EscapeRails::build(&board_pour);
            let mut grid =
                CoarseBinGrid::with_default_bin_size(board_pour.outline, board_pour.layers.len());
            let mut tracks = staircase;
            let mut track_ids = insert_tracks_into_grid(&board_pour, &mut grid, &tracks);
            let mut vias = Vec::new();
            let mut via_ids = Vec::new();
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let routable = [0u8, 1u8];
            let power_mask = [false, false];
            let cfg = PostOptConfig {
                enable_via_minimization: false,
                enable_trace_spreading: false,
                ..default_opt_cfg(&routable, &power_mask)
            };
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
            };
            let mut bundle = NetRouteBundle {
                net: n1,
                tracks: &mut tracks,
                track_ids: &mut track_ids,
                vias: &mut vias,
                via_ids: &mut via_ids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle);
            assert!(stats.shortcuts_accepted >= 1);
            // Total pour penalty across resulting tracks must remain 0, and wirelength must
            // strictly decrease from the original 20.0 mm staircase.
            let total_pour: u64 = tracks
                .iter()
                .map(|t| pp.pour_cross_penalty_nm(t.segment(), 0, n1))
                .sum();
            let total_wl: f64 = tracks.iter().map(|t| t.length_nm()).sum();
            assert_eq!(total_pour, 0);
            assert!(total_wl < 20_000_000.0);
            assert!(tracks.len() < 5);
        }
    }

    #[test]
    fn via_minimization_dangling_coaxial_tht_and_pair_promotion_direct_and_astar() {
        let mut b =
            Board::builder("via_min", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(25.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_tht_pad(
            "THT1",
            Point::mm(25.0, 15.0),
            Nm::from_um(1000),
            Nm::from_um(500),
            Some(n1),
        );
        // Foreign obstacle pad at (14, 10) on TOP to test 500-pop A* fallback during promotion!
        b.add_smd_circle_pad(
            "OBS",
            Point::mm(14.0, 10.0),
            Nm::from_um(1200),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let w = Nm::from_um(200);
        // Route:
        // P1(3,10) --TOP--> (8,10) [via_a] --BOT--> (20,10) [via_b] --TOP--> P2(25,10)
        // Plus:
        // - Duplicate coaxial via at (8,10)
        // - Dangling via at (5,5) touched on 0 layers
        // - Redundant via on THT1 at (25,15)
        let mut tracks = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(3.0, 10.0),
                Point::mm(8.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::BOTTOM,
                Point::mm(8.0, 10.0),
                Point::mm(20.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(20.0, 10.0),
                Point::mm(25.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(25.0, 10.0),
                Point::mm(25.0, 15.0),
                w,
            ),
        ];
        let mut vias = vec![
            make_through_via(&board, n1, Point::mm(8.0, 10.0)),
            make_through_via(&board, n1, Point::mm(8.0, 10.0)), // duplicate coaxial
            make_through_via(&board, n1, Point::mm(20.0, 10.0)),
            make_through_via(&board, n1, Point::mm(5.0, 5.0)), // dangling
            make_through_via(&board, n1, Point::mm(25.0, 15.0)), // redundant on THT pad
        ];
        let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
        let mut via_ids = insert_vias_into_grid(&board, &mut grid, &vias);

        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = PostOptConfig {
            enable_via_minimization: true,
            enable_trace_spreading: false,
            ..default_opt_cfg(&routable, &power_mask)
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
        };
        let mut bundle = NetRouteBundle {
            net: n1,
            tracks: &mut tracks,
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net(&mut ctx, &mut bundle);

        // Expect: 3 dangling/coaxial/THT vias removed AND via pair (8,10)-(20,10) promoted via
        // 500-pop single-layer A* detouring around OBS(14,10) on TOP!
        assert_eq!(stats.dangling_vias_removed, 3);
        assert_eq!(stats.via_pairs_promoted, 1);
        assert!(vias.is_empty());
        assert_eq!(grid.live_via_count(), 0);
        assert!(tracks.iter().all(|t| t.layer == LayerId::TOP));

        let drc = check_drc(
            &board,
            &pcb_core::RoutingSolution {
                tracks,
                vias,
                zones: Vec::new(),
            },
        );
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
        assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
    }

    #[test]
    fn trace_spreading_centers_z_bend_and_45deg_and_respects_threshold_and_pour() {
        // 1. SlideGeometry unit checks for H, V, and 45° diagonal with H/V/perp-45° neighbors.
        let g_h = SlideGeometry::new(
            Point::mm(2.0, 2.0),
            Point::mm(2.0, 5.0),
            Point::mm(10.0, 5.0),
            Point::mm(10.0, 10.0),
            400_000,
        )
        .unwrap();
        let (a1, b1) = g_h.shifted_points(200_000);
        assert_eq!(a1, Point::nm(2_000_000, 5_200_000));
        assert_eq!(b1, Point::nm(10_000_000, 5_200_000));
        assert_eq!(g_h.shift_magnitude_nm(200_000), 200_000);

        let g_v = SlideGeometry::new(
            Point::mm(2.0, 2.0),
            Point::mm(5.0, 2.0),
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            400_000,
        )
        .unwrap();
        let (av, bv) = g_v.shifted_points(-150_000);
        assert_eq!(av, Point::nm(4_850_000, 2_000_000));
        assert_eq!(bv, Point::nm(4_850_000, 10_000_000));

        // 45° diagonal A(5,5)->B(10,10) with H neighbor P(2,5)->A(5,5) and V neighbor B(10,10)->Q(10,14).
        let g_d = SlideGeometry::new(
            Point::mm(2.0, 5.0),
            Point::mm(5.0, 5.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 14.0),
            400_000,
        )
        .unwrap();
        let (ad, bd) = g_d.shifted_points(100_000);
        assert!(is_octilinear(Point::mm(2.0, 5.0), ad));
        assert!(is_octilinear(ad, bd));
        assert!(is_octilinear(bd, Point::mm(10.0, 14.0)));
        assert_eq!(
            g_d.shift_magnitude_nm(100_000),
            (100_000.0 * SQRT_2).round() as i64
        );

        // 2. End-to-end corridor centering: Z-bend horizontal segment at y = 5.0mm sits right
        //    next to a foreign dynamic track at y = 4.6mm (exact 200um clearance on bottom,
        //    wide open on top -> should slide UP toward +cap/2, strictly increasing clearance!).
        let mut b =
            Board::builder("spread", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 2.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(16.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Unconnected obstacle pads forming a corridor [4.9mm, 6.2mm] around the horizontal
        // segment at y = 5.0mm, and blocking any diagonal shortcut across the Z-bend:
        // - OBS1 at (10, 4.1) (radius 0.5mm -> min legal trace y = 4.9mm)
        // - OBS2 at (10, 7.0) (radius 0.5mm -> max legal trace y = 6.2mm)
        // - OBS3 at (6, 8.0) and OBS4 at (14, 2.5) to prevent Stage 1 from collapsing the Z-bend.
        b.add_smd_circle_pad(
            "OBS1",
            Point::mm(10.0, 4.1),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        b.add_smd_circle_pad(
            "OBS2",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        b.add_smd_circle_pad(
            "OBS3",
            Point::mm(6.0, 8.0),
            Nm::from_mm(1.6),
            LayerId::TOP,
            None,
        );
        b.add_smd_circle_pad(
            "OBS4",
            Point::mm(14.0, 2.5),
            Nm::from_mm(1.6),
            LayerId::TOP,
            None,
        );
        let board = b.build();

        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let w = Nm::from_um(200);
        let mut tracks = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 2.0),
                Point::mm(4.0, 5.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 5.0),
                Point::mm(16.0, 5.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(16.0, 5.0),
                Point::mm(16.0, 10.0),
                w,
            ),
        ];
        let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = PostOptConfig {
            enable_via_minimization: false,
            enable_trace_spreading: true,
            ..default_opt_cfg(&routable, &power_mask)
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
        };
        let mut bundle = NetRouteBundle {
            net: n1,
            tracks: &mut tracks,
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net(&mut ctx, &mut bundle);
        assert!(stats.spread_moves >= 1);

        // Horizontal segment should have moved upward from y = 5.0mm (more headroom from OBS).
        let horiz = tracks
            .iter()
            .find(|t| t.start.y == t.end.y)
            .expect("horizontal segment");
        assert!(
            horiz.start.y.0 > Nm::from_mm(5.1).0,
            "expected trace to spread upward > 5.1mm, got {}nm",
            horiz.start.y.0
        );
        let drc = check_drc(
            &board,
            &pcb_core::RoutingSolution {
                tracks,
                vias,
                zones: Vec::new(),
            },
        );
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
    }

    #[test]
    fn canonicalize_solution_normalizes_newly_routed_and_preserves_verbatim() {
        let n1 = NetId(1);
        let w = Nm::from_um(200);
        let mut newly = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(10.0, 5.0),
                Point::mm(2.0, 5.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(2.0, 5.0),
                Point::mm(10.0, 5.0),
                w,
            ), // dup after norm
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(3.0, 3.0),
                Point::mm(3.0, 3.0),
                w,
            ), // zero-len
        ];
        // Verbatim track with start > end must NOT be flipped!
        let verbatim = vec![make_track(
            NetId(2),
            LayerId::TOP,
            Point::mm(9.0, 7.0),
            Point::mm(4.0, 6.0),
            w,
        )];
        let mut vias = vec![
            Via {
                net: n1,
                position: Point::mm(5.0, 5.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            Via {
                net: n1,
                position: Point::mm(5.0, 5.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
        ];

        let tracks = canonicalize_solution_with_verbatim(&mut newly, &verbatim, &mut vias);
        assert_eq!(tracks.len(), 2);
        assert_eq!(tracks[0].start, Point::mm(2.0, 5.0));
        assert_eq!(tracks[0].end, Point::mm(10.0, 5.0));
        assert_eq!(tracks[1].start, Point::mm(9.0, 7.0));
        assert_eq!(tracks[1].end, Point::mm(4.0, 6.0));
        assert_eq!(vias.len(), 1);
    }

    #[test]
    fn evaluate_chain_cost_accounts_for_bias_power_bends_and_pour() {
        let mut b = Board::builder("cost_eval", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(vec![
                Layer::new(LayerId(0), "F.Cu"),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            ])
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_zone(
            n2,
            LayerId(0),
            Polygon::new(vec![
                Point::mm(2.0, 2.0),
                Point::mm(8.0, 2.0),
                Point::mm(8.0, 8.0),
                Point::mm(2.0, 8.0),
            ]),
            Nm::from_um(200),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);

        let routable = [0u8, 1u8];
        let power_mask = [false, true];
        let cfg = default_opt_cfg(&routable, &power_mask);

        // Layer 0 (even rank -> prefer horiz): 2mm vertical + bend + 2mm horizontal inside pour.
        let pts = [
            Point::mm(4.0, 4.0),
            Point::mm(4.0, 6.0),
            Point::mm(6.0, 6.0),
        ];
        let c0 = evaluate_chain_cost_nm(&cfg, &pp, &pts, 0, n1);
        // Expected: 2mm*(1 + 0.15 + 0.40) + 0.05mm bend + 2mm*(1 + 0.40)
        // = 3_100_000 + 50_000 + 2_800_000 = 5_950_000 nm
        assert_eq!(c0, 5_950_000);

        // Layer 1 (Power, odd rank -> prefer vert): 2mm vertical (power +2x) + bend + 2mm horiz (bias +0.15x + power +2x).
        let c1 = evaluate_chain_cost_nm(&cfg, &pp, &pts, 1, n1);
        // 2mm*(1 + 2.0) + 0.05mm + 2mm*(1 + 0.15 + 2.0) = 6_000_000 + 50_000 + 6_300_000 = 12_350_000
        assert_eq!(c1, 12_350_000);
        assert_eq!(
            evaluate_chain_cost_nm(&cfg, &pp, &[Point::mm(1.0, 1.0)], 0, n1),
            0
        );
    }
}

#[cfg(test)]
mod mutation_tests {
    use pcb_core::spatial::IndexedFilledPolygon;
    use pcb_core::{
        Board, DesignRules, FilledPolygon, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect,
        RouteSeed, Via,
    };

    use super::*;

    fn test_rules() -> DesignRules {
        DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(200),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            edge_clearance: Nm::from_um(500),
            allow_via_in_pad: false,
            ..Default::default()
        }
    }

    fn opt_cfg<'a>(routable: &'a [u8], power_mask: &'a [bool]) -> PostOptConfig<'a> {
        PostOptConfig {
            enable_via_minimization: true,
            enable_trace_spreading: true,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 2.0,
            steiner_pitch_nm: 2_000_000,
            local_steiner_pitch_nm: 500_000,
            routable_layers: routable,
            power_layer_mask: power_mask,
        }
    }

    #[test]
    fn collinear_negative_coords_and_zero_dot_product() {
        assert!(are_collinear_same_direction(
            Point::mm(5.0, 5.0),
            Point::mm(3.0, 3.0),
            Point::mm(1.0, 1.0)
        ));
        assert!(are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(0.0, 2.0),
            Point::mm(0.0, 5.0)
        ));
        // Zero dot product (p == b) must return false (kills > 0 -> >= 0).
        assert!(!are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(2.0, 0.0),
            Point::mm(2.0, 0.0)
        ));
        // Negative cross / dot check with (a=(1,0), p=(2,0), b=(1,0)).
        assert!(!are_collinear_same_direction(
            Point::mm(1.0, 0.0),
            Point::mm(2.0, 0.0),
            Point::mm(1.0, 0.0)
        ));
    }

    #[test]
    fn bsearch_slide_limit_and_triplet_helpers_exact() {
        // Exact binary search verification (8 steps on 400_000 -> 398_438 when always true).
        let lim = bsearch_slide_limit(400_000, |k| k <= 123_456);
        assert!((121_000..=123_456).contains(&lim), "got {lim}");
        assert_eq!(bsearch_slide_limit(400_000, |_| true), 398_438);
        assert_eq!(bsearch_slide_limit(400_000, |_| false), 0);
        assert_eq!(bsearch_slide_limit(0, |_| true), 0);
        assert_eq!(bsearch_slide_limit(1, |k| k <= 1), 1);

        // triplet_length_nm & triplet_pour_penalty exact sums including zero-length legs.
        let p = Point::mm(2.0, 2.0);
        let a = Point::mm(2.0, 5.0);
        let b = Point::mm(8.0, 5.0);
        let q = Point::mm(8.0, 9.0);
        assert_eq!(triplet_length_nm(p, a, b, q), 13_000_000);
        assert_eq!(triplet_length_nm(a, a, b, b), 6_000_000);

        let mut bb = Board::builder("tp", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_zone(
            n2,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(1.0, 1.0),
                Point::mm(10.0, 1.0),
                Point::mm(10.0, 10.0),
                Point::mm(1.0, 10.0),
            ]),
            Nm::from_um(200),
        );
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
        let mut pour_scratch = PourCrossScratch::new();
        // 13mm * 0.40 = 5.2mm = 5_200_000 nm
        assert_eq!(
            triplet_pour_penalty(&pp, &mut pour_scratch, p, a, b, q, 0, n1),
            5_200_000
        );
        assert_eq!(
            triplet_pour_penalty(&pp, &mut pour_scratch, a, a, b, b, 0, n1),
            2_400_000
        );
    }

    #[test]
    fn via_plane_trunk_touched_layers_and_fixed_contact_boundaries() {
        let mut bb = Board::builder("via_fixed", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .layers(3)
            .rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 10.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(20.0, 10.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        let board = bb.build();

        let seed = RouteSeed {
            locked_tracks: vec![
                make_track(
                    n1,
                    LayerId(1),
                    Point::mm(10.0, 10.0),
                    Point::mm(14.0, 10.0),
                    Nm::from_um(200),
                ),
                make_track(
                    n2,
                    LayerId(1),
                    Point::mm(10.0, 5.0),
                    Point::mm(14.0, 5.0),
                    Nm::from_um(200),
                ),
            ],
            locked_vias: vec![
                Via {
                    net: n1,
                    position: Point::mm(16.0, 10.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(1),
                    end_layer: LayerId(2),
                },
                Via {
                    net: n2,
                    position: Point::mm(16.0, 5.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(2),
                },
            ],
            ..Default::default()
        };
        let static_idx = StaticIndex::build(&board, &seed).unwrap();

        let trunk_fp = FilledPolygon::new(
            Polygon::new(vec![
                Point::mm(7.0, 7.0),
                Point::mm(9.0, 7.0),
                Point::mm(9.0, 9.0),
                Point::mm(7.0, 9.0),
            ]),
            Vec::new(),
        );
        let indexed_fp = [IndexedFilledPolygon::new(&trunk_fp)];
        let trunks = [(1u8, indexed_fp.as_slice())];

        // 1. via_contacts_plane_trunk span & containment boundaries.
        assert!(via_contacts_plane_trunk(Point::mm(8.0, 8.0), 0, 2, &trunks));
        assert!(via_contacts_plane_trunk(Point::mm(8.0, 8.0), 1, 1, &trunks));
        assert!(!via_contacts_plane_trunk(
            Point::mm(8.0, 8.0),
            0,
            0,
            &trunks
        ));
        assert!(!via_contacts_plane_trunk(
            Point::mm(8.0, 8.0),
            2,
            2,
            &trunks
        ));
        assert!(!via_contacts_plane_trunk(
            Point::mm(2.0, 2.0),
            0,
            2,
            &trunks
        ));

        // 2. via_touched_layers with locked tracks (same-net vs foreign-net, boundary distance).
        let mk_via = |pos: Point, lo: u8, hi: u8| OptVia {
            via: Via {
                net: n1,
                position: pos,
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(lo),
                end_layer: LayerId(hi),
            },
            lo_layer: lo,
            hi_layer: hi,
            vid: Some(DynViaId(0)),
        };
        let mut empty_dyn = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        // At (12, 10) touching same-net locked track on layer 1 (dist = 0 <= 0.4mm).
        let v_lt = mk_via(Point::mm(12.0, 10.0), 0, 2);
        assert_eq!(
            via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_lt),
            vec![1]
        );
        assert!(via_has_fixed_contact(&static_idx, n1, &v_lt, &[]));
        // At (12, 10.39) -> dist = 0.39mm <= 0.1 + 0.3 = 0.4mm -> touches locked track!
        let v_lt_edge = mk_via(Point::mm(12.0, 10.39), 0, 2);
        assert_eq!(
            via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_lt_edge),
            vec![1]
        );
        assert!(via_has_fixed_contact(&static_idx, n1, &v_lt_edge, &[]));
        // At (12, 10.45) -> dist = 0.45mm > 0.4mm -> does NOT touch locked track.
        let v_lt_far = mk_via(Point::mm(12.0, 10.45), 0, 2);
        assert!(via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_lt_far).is_empty());
        assert!(!via_has_fixed_contact(&static_idx, n1, &v_lt_far, &[]));
        // Foreign locked track at (12, 5) -> NOT counted.
        let v_foreign_lt = mk_via(Point::mm(12.0, 5.0), 0, 2);
        assert!(via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_foreign_lt).is_empty());
        assert!(!via_has_fixed_contact(&static_idx, n1, &v_foreign_lt, &[]));
        // Locked track on layer 1 but via span is 0..=0 -> does NOT touch.
        let v_lt_wrong_span = mk_via(Point::mm(12.0, 10.0), 0, 0);
        assert!(!via_has_fixed_contact(
            &static_idx,
            n1,
            &v_lt_wrong_span,
            &[]
        ));
        let v_lt_wrong_span_hi = mk_via(Point::mm(12.0, 10.0), 2, 2);
        assert!(!via_has_fixed_contact(
            &static_idx,
            n1,
            &v_lt_wrong_span_hi,
            &[]
        ));

        // 3. via_has_fixed_contact with same-net pad, PlaneTrunk, and locked via.
        let v_pad = mk_via(Point::mm(4.0, 10.0), 0, 2);
        assert_eq!(
            via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_pad),
            vec![0]
        );
        assert!(via_has_fixed_contact(&static_idx, n1, &v_pad, &[]));

        let v_trunk = mk_via(Point::mm(8.0, 8.0), 0, 2);
        assert!(via_has_fixed_contact(&static_idx, n1, &v_trunk, &trunks));

        // Same-net locked via at (16, 10) spanning 1..=2.
        let v_lv_hit = mk_via(Point::mm(16.5, 10.0), 0, 1); // dist 0.5 <= 0.6, span overlaps at 1
        assert!(via_has_fixed_contact(&static_idx, n1, &v_lv_hit, &[]));
        let v_lv_no_span = mk_via(Point::mm(16.5, 10.0), 0, 0); // span 0..=0 doesn't overlap 1..=2
        assert!(!via_has_fixed_contact(&static_idx, n1, &v_lv_no_span, &[]));
        let v_lv_far = mk_via(Point::mm(16.7, 10.0), 0, 2); // dist 0.7 > 0.6
        assert!(!via_has_fixed_contact(&static_idx, n1, &v_lv_far, &[]));
        // Foreign locked via at (16, 5) -> false.
        let v_lv_foreign = mk_via(Point::mm(16.0, 5.0), 0, 2);
        assert!(!via_has_fixed_contact(&static_idx, n1, &v_lv_foreign, &[]));
    }

    #[test]
    fn shortcutting_dogleg_length_tiebreak_and_multi_segment_via_promotion() {
        // Test:
        // 1) Two-segment L-bend (4,4)->(4,8)->(10,8) has 2 segments; dogleg (4,4)->(8,8)->(10,8)
        //    also has 2 segments (new_segs == old_segs) but strictly shorter wirelength!
        //    A pour zone covers the first dogleg (diag-first vs ortho-first) so the cheaper
        //    second dogleg must win.
        let mut bb =
            Board::builder("dogleg_opt", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 4.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(14.0, 8.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Foreign pour covering the ortho-first dogleg (4,4)->(10,4)->(14,8) so diag-first
        // (4,4)->(8,8)->(14,8) has 0 pour penalty while ortho-first has > 0 pour penalty.
        bb.add_zone(
            n2,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(6.0, 3.0),
                Point::mm(12.0, 3.0),
                Point::mm(12.0, 5.5),
                Point::mm(6.0, 5.5),
            ]),
            Nm::from_um(200),
        );
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        // Insert a foreign dynamic track inside the diagonal shortcut's AABB `[4..8, 4..8]`
        // while staying cleanly clear of `(4,4)->(8,8)->(14,8)` so dyn_candidates & dyn_dist_calls increment.
        let _foreign_tid = grid.insert_track(
            Segment::new(Point::mm(5.0, 7.2), Point::mm(6.0, 7.2)),
            Nm::from_um(200),
            0,
            n2,
        );

        let w = Nm::from_um(200);
        // 2-segment L-bend (4,4)->(4,8)->(14,8): length = 14mm, 0 pour penalty.
        // Diag-first dogleg (4,4)->(8,8)->(14,8): length = 4*sqrt(2)+6 = 11.66mm, 0 pour penalty!
        let mut tracks = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 4.0),
                Point::mm(4.0, 8.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 8.0),
                Point::mm(14.0, 8.0),
                w,
            ),
        ];
        let mut track_ids: Vec<DynTrackId> = tracks
            .iter()
            .map(|t| grid.insert_track(t.segment(), t.width, 0, n1))
            .collect();
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);
        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = PostOptConfig {
            enable_via_minimization: false,
            enable_trace_spreading: false,
            ..opt_cfg(&routable, &power_mask)
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
        };
        let mut bundle = NetRouteBundle {
            net: n1,
            tracks: &mut tracks,
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net(&mut ctx, &mut bundle);
        assert_eq!(stats.shortcuts_accepted, 1);
        assert_eq!(tracks.len(), 2);
        let wl: f64 = tracks.iter().map(|t| t.length_nm()).sum();
        assert!(
            wl < 12_000_000.0,
            "expected shortened 2-seg dogleg, got {wl}"
        );
        assert!(dc > 0 && dd > 0, "expected dynamic telemetry counters > 0");

        // Now test multi-segment via-pair promotion (bridge on BOT with intermediate vertex)
        // AND direct 2-segment dogleg tie-break in find_promoted_bridge_on_layer, PLUS
        // rejecting promotion when via_cost_nm == 0 and new_cost == old_cost.
        let mut tracks2 = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 4.0),
                Point::mm(4.0, 6.0),
                w,
            ),
            // 2-segment bridge on BOT: (4,6) -> (8,6) -> (14,8) ... make (14,6) -> (14,8)
            make_track(
                n1,
                LayerId::BOTTOM,
                Point::mm(4.0, 6.0),
                Point::mm(10.0, 6.0),
                w,
            ),
            make_track(
                n1,
                LayerId::BOTTOM,
                Point::mm(10.0, 6.0),
                Point::mm(14.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(14.0, 10.0),
                Point::mm(14.0, 8.0),
                w,
            ),
        ];
        let mut vias2 = vec![
            make_through_via(&board, n1, Point::mm(4.0, 6.0)),
            make_through_via(&board, n1, Point::mm(14.0, 10.0)),
        ];
        let mut grid2 = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut tids2: Vec<DynTrackId> = tracks2
            .iter()
            .map(|t| {
                let li = resolve_layer_index(&board, t.layer).unwrap();
                grid2.insert_track(t.segment(), t.width, li, n1)
            })
            .collect();
        let mut vids2: Vec<DynViaId> = vias2
            .iter()
            .map(|v| grid2.insert_via(v.position, v.diameter, v.drill, 0, 1, n1))
            .collect();
        let cfg2 = PostOptConfig {
            enable_via_minimization: true,
            enable_trace_spreading: false,
            ..opt_cfg(&routable, &power_mask)
        };
        let mut ctx2 = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid2,
            scratch: &mut scratch,
            cfg: &cfg2,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
        };
        let mut bundle2 = NetRouteBundle {
            net: n1,
            tracks: &mut tracks2,
            track_ids: &mut tids2,
            vias: &mut vias2,
            via_ids: &mut vids2,
            trunks: &[],
        };
        let stats2 = optimize_net(&mut ctx2, &mut bundle2);
        assert_eq!(stats2.via_pairs_promoted, 1);
        assert!(vias2.is_empty());
    }

    #[test]
    fn trace_spreading_negative_direction_ubend_rejection_pour_rejection_and_threshold() {
        let w = Nm::from_um(200);
        let routable = [0u8, 1u8];
        let power_mask = [false, false];

        // 1. Negative-direction spreading: obstacle on TOP at y = 5.9mm (min edge 5.4 -> max
        //    legal trace y = 5.1mm), open on BOTTOM down to 4.0mm -> horizontal segment at y = 5.0mm
        //    must slide DOWN to exact midpoint ~4.85mm (d_pos = 100um, d_neg = 400um -> k_mid = -150um).
        {
            let mut bb = Board::builder("spread_neg", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
                .rules(test_rules());
            let n1 = bb.add_net("N1");
            bb.add_smd_circle_pad(
                "P1",
                Point::mm(4.0, 2.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "P2",
                Point::mm(16.0, 10.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            // Top obstacle wall at y = 5.9mm (radius 0.5 -> bottom edge 5.4 -> max trace y = 5.1mm)
            bb.add_smd_circle_pad(
                "OBS_T",
                Point::mm(10.0, 5.9),
                Nm::from_mm(1.0),
                LayerId::TOP,
                None,
            );
            // Block diagonal shortcuts so Stage 1 keeps the Z-bend.
            bb.add_smd_circle_pad(
                "OBS_B1",
                Point::mm(6.0, 8.0),
                Nm::from_mm(1.6),
                LayerId::TOP,
                None,
            );
            bb.add_smd_circle_pad(
                "OBS_B2",
                Point::mm(14.0, 2.5),
                Nm::from_mm(1.6),
                LayerId::TOP,
                None,
            );
            let board = bb.build();

            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            let mut edges = vec![
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 2.0),
                        Point::mm(4.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(16.0, 5.0),
                        Point::mm(16.0, 10.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                        w,
                        0,
                        n1,
                    )),
                },
            ];
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = PostOptConfig {
                enable_via_minimization: false,
                enable_trace_spreading: true,
                ..opt_cfg(&routable, &power_mask)
            };
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
            };
            let mut stats = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
            assert_eq!(stats.spread_moves, 2);
            let horiz = edges
                .iter()
                .find(|e| e.track.start.y == e.track.end.y)
                .unwrap();
            assert!(
                horiz.track.start.y.0 < 4_800_000,
                "expected downward spread < 4_800_000nm across 2 passes, got {}",
                horiz.track.start.y.0
            );
        }

        // 2. Outward U-bend rejection (new_len > old_len) AND pour-penalty regression rejection.
        {
            let mut bb = Board::builder("spread_reject", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
                .rules(test_rules());
            let n1 = bb.add_net("N1");
            let n2 = bb.add_net("N2");
            bb.add_smd_circle_pad(
                "P1",
                Point::mm(4.0, 2.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "P2",
                Point::mm(16.0, 2.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            // Obstacle inside the U-bend at (10, 4.1) -> min legal y = 4.9mm; open above ->
            // would want to slide UP, but sliding UP lengthens both vertical legs (U-bend)!
            bb.add_smd_circle_pad(
                "OBS_IN",
                Point::mm(10.0, 4.1),
                Nm::from_mm(1.0),
                LayerId::TOP,
                None,
            );
            // Also add a pour zone just below y = 4.95mm for a second pour-rejection check.
            bb.add_zone(
                n2,
                LayerId::TOP,
                Polygon::new(vec![
                    Point::mm(5.0, 5.05),
                    Point::mm(15.0, 5.05),
                    Point::mm(15.0, 9.0),
                    Point::mm(5.0, 9.0),
                ]),
                Nm::from_um(200),
            );
            let board = bb.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            let mut edges = vec![
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 2.0),
                        Point::mm(4.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(16.0, 5.0),
                        Point::mm(16.0, 2.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 2.0)),
                        w,
                        0,
                        n1,
                    )),
                },
            ];
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = opt_cfg(&routable, &power_mask);
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
            };
            let mut stats = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
            assert_eq!(stats.spread_moves, 0, "outward U-bend must not spread");
        }

        // 3. Z-bend blocked from sliding UP purely by ADR-0011 pour-crossing regression.
        {
            let mut bb = Board::builder("spread_pour", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
                .rules(test_rules());
            let n1 = bb.add_net("N1");
            let n2 = bb.add_net("N2");
            bb.add_smd_circle_pad(
                "P1",
                Point::mm(4.0, 2.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "P2",
                Point::mm(16.0, 10.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "OBS1",
                Point::mm(10.0, 4.1),
                Nm::from_mm(1.0),
                LayerId::TOP,
                None,
            );
            // Penalized pour zone just above y = 5.05mm so sliding UP enters the pour!
            bb.add_zone(
                n2,
                LayerId::TOP,
                Polygon::new(vec![
                    Point::mm(5.0, 5.05),
                    Point::mm(15.0, 5.05),
                    Point::mm(15.0, 9.0),
                    Point::mm(5.0, 9.0),
                ]),
                Nm::from_um(200),
            );
            let board = bb.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            let mut edges = vec![
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 2.0),
                        Point::mm(4.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(16.0, 5.0),
                        Point::mm(16.0, 10.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                        w,
                        0,
                        n1,
                    )),
                },
            ];
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = opt_cfg(&routable, &power_mask);
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
            };
            let mut stats = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
            assert_eq!(
                stats.spread_moves, 0,
                "pour-regressing slide must be rejected"
            );
        }

        // 4. Tiny clearance (< 5um => cap_nm < 10um) early return.
        {
            let mut rules = test_rules();
            rules.clearance = Nm::from_um(4); // cap_nm = 8um < 10um
            let mut bb =
                Board::builder("tiny_clr", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(rules);
            let n1 = bb.add_net("N1");
            let board = bb.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            let mut edges = vec![
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 2.0),
                        Point::mm(4.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(16.0, 5.0),
                        Point::mm(16.0, 10.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                        w,
                        0,
                        n1,
                    )),
                },
            ];
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = opt_cfg(&routable, &power_mask);
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
            };
            let mut stats = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
            assert_eq!(stats.spread_moves, 0);
        }
    }

    #[test]
    fn evaluate_chain_cost_single_layer_and_three_layer_rank_parity() {
        let mut bb = Board::builder("cost_3l", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(vec![
                Layer::new(LayerId(0), "F.Cu"),
                Layer::new(LayerId(1), "In1.Cu"),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Power),
            ])
            .rules(test_rules());
        let n1 = bb.add_net("N1");
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);

        // Single-layer: no layer bias surcharge even on vertical segment.
        let r1 = [0u8];
        let p1 = [false];
        let cfg1 = opt_cfg(&r1, &p1);
        let vert = [Point::mm(4.0, 4.0), Point::mm(4.0, 6.0)];
        assert_eq!(evaluate_chain_cost_nm(&cfg1, &pp, &vert, 0, n1), 2_000_000);

        // 3-layer: layer 2 has rank 2 (even -> prefer horiz), so vertical gets +15% bias + 200% power.
        let r3 = [0u8, 1u8, 2u8];
        let p3 = [false, false, true];
        let cfg3 = opt_cfg(&r3, &p3);
        // 2mm * (1 + 0.15 + 2.0) = 6_300_000
        assert_eq!(evaluate_chain_cost_nm(&cfg3, &pp, &vert, 2, n1), 6_300_000);
        // Zero bias & zero power surcharge -> pure 2_000_000.
        let cfg_zero = PostOptConfig {
            layer_bias_factor: 0.0,
            power_layer_surcharge_factor: 0.0,
            ..cfg3
        };
        assert_eq!(
            evaluate_chain_cost_nm(&cfg_zero, &pp, &vert, 2, n1),
            2_000_000
        );

        // Layer 1 (rank 1 = odd -> prefer vertical): horizontal segment gets +15% bias.
        let horiz = [Point::mm(4.0, 4.0), Point::mm(6.0, 4.0)];
        assert_eq!(evaluate_chain_cost_nm(&cfg3, &pp, &horiz, 1, n1), 2_300_000);
    }

    #[test]
    fn mutation_kill_remaining_boundaries() {
        let w = Nm::from_um(200);
        let w_neck = Nm::from_um(120);

        // 1. are_collinear_same_direction: vertical opposite direction kills dy1*dy2 -> dy1+dy2!
        assert!(!are_collinear_same_direction(
            Point::mm(0.0, 0.0),
            Point::mm(0.0, 5.0),
            Point::mm(0.0, 2.0)
        ));

        // 2. bsearch_slide_limit: k <= 4 on max_k = 10 kills hi = mid - 1 -> mid + 1;
        //    k <= 1 on max_k = 257 kills hi = mid - 1 -> mid / 1!
        assert_eq!(bsearch_slide_limit(10, |k| k <= 4), 4);
        assert_eq!(bsearch_slide_limit(257, |k| k <= 1), 1);

        // 2b. compute_net_anchors locked track net filter (kills lt.track.net == net -> !=).
        {
            let mut bb =
                Board::builder("lt_anch", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
            let n1 = bb.add_net("N1");
            let n2 = bb.add_net("N2");
            let board = bb.build();
            let seed = RouteSeed {
                locked_tracks: vec![
                    make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(2.0, 2.0),
                        Point::mm(4.0, 2.0),
                        w,
                    ),
                    make_track(
                        n2,
                        LayerId::TOP,
                        Point::mm(6.0, 6.0),
                        Point::mm(8.0, 6.0),
                        w,
                    ),
                ],
                ..Default::default()
            };
            let si = StaticIndex::build(&board, &seed).unwrap();
            let anchors = compute_net_anchors(&si, n1, w, &[], &[], &[]);
            assert!(anchors.contains(&(Point::mm(2.0, 2.0), 0)));
            assert!(!anchors.contains(&(Point::mm(6.0, 6.0), 0)));
        }

        // 3. compute_net_anchors: PlaneTrunk on layer 1 does NOT anchor an endpoint on layer 0.
        {
            let mut bb = Board::builder("trunk_layer", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
                .rules(test_rules());
            let n1 = bb.add_net("N1");
            let board = bb.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let trunk_fp = FilledPolygon::new(
                Polygon::new(vec![
                    Point::mm(4.0, 4.0),
                    Point::mm(8.0, 4.0),
                    Point::mm(8.0, 8.0),
                    Point::mm(4.0, 8.0),
                ]),
                Vec::new(),
            );
            let indexed_fp = [IndexedFilledPolygon::new(&trunk_fp)];
            let trunks = [(1u8, indexed_fp.as_slice())]; // layer 1!
            let mut dyn_idx =
                CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            let tid = dyn_idx.insert_track(
                Segment::new(Point::mm(2.0, 6.0), Point::mm(6.0, 6.0)),
                w,
                0,
                n1,
            );
            let edges = vec![OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(2.0, 6.0),
                    Point::mm(6.0, 6.0),
                    w,
                ),
                layer_idx: 0, // layer 0!
                tid: Some(tid),
            }];
            let anchors = compute_net_anchors(&static_idx, n1, w, &trunks, &edges, &[]);
            assert!(!anchors.contains(&(Point::mm(6.0, 6.0), 0)));
            // Also verify via_touched_layers only returns layer 0 for this edge (kills == -> !=).
            let v = OptVia {
                via: make_through_via(&board, n1, Point::mm(6.0, 6.0)),
                lo_layer: 0,
                hi_layer: 1,
                vid: Some(DynViaId(0)),
            };
            assert_eq!(
                via_touched_layers(&static_idx, &mut dyn_idx, n1, &v),
                vec![0]
            );
        }

        // 4. shortcut_unanchored_chains:
        //    - Already-optimal 2-seg dogleg -> shortcuts_accepted == 0 (kills < -> <= / ==).
        //    - 3-seg same-length chain (4,4)->(4,6)->(8,10)->(12,10) -> 2 segs (kills new_segs < old_segs -> >).
        //    - Chain with blocked i==0, then 2-seg shortcut at i==1, then 2nd shortcut at i==3
        //      (kills i+2 -> i*2, !accepted -> accepted, i += new_segs -> *=, i += 1 -> *=).
        //    - Neckdown stub attached to same pad as chain (kills visited || width != target_width).
        //    - 2-dogleg pour tiebreak where 2nd dogleg beats 1st dogleg (kills key < best -> > / == / <=).
        {
            let mut bb =
                Board::builder("sc_mut", Rect::from_mm(0.0, 0.0, 30.0, 25.0)).rules(test_rules());
            let n1 = bb.add_net("N1");
            let n2 = bb.add_net("N2");
            bb.add_smd_circle_pad(
                "P1",
                Point::mm(4.0, 4.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "P2",
                Point::mm(12.0, 10.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "P3",
                Point::mm(24.0, 16.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            // Pour zone covering diag-first dogleg (4,4)->(10,10)->(12,10) at (6..8, 6..8)
            // while ortho-first dogleg (4,4)->(4,10)->(12,10) misses it.
            // Wait: octilinear_doglegs((4,4), (12,10)):
            //   diag_first = (10, 10) -> (4,4)->(10,10)->(12,10)
            //   ortho_first = (6, 4) -> (4,4)->(6,4)->(12,10)
            // Put pour covering (8..10, 8..10) so diag_first has pour > 0 and ortho_first has pour == 0!
            bb.add_zone(
                n2,
                LayerId::TOP,
                Polygon::new(vec![
                    Point::mm(7.0, 8.0),
                    Point::mm(10.0, 8.0),
                    Point::mm(10.0, 10.5),
                    Point::mm(7.0, 10.5),
                ]),
                Nm::from_um(200),
            );
            let board = bb.build();
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let routable = [0u8, 1u8];
            let power_mask = [false, false];
            let cfg = PostOptConfig {
                enable_via_minimization: false,
                enable_trace_spreading: false,
                ..opt_cfg(&routable, &power_mask)
            };

            // 4a. Already-optimal 2-seg dogleg (4,4)->(6,4)->(12,10): 0 shortcuts accepted!
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let mut tracks = vec![
                    make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 4.0),
                        Point::mm(6.0, 4.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(6.0, 4.0),
                        Point::mm(12.0, 10.0),
                        w,
                    ),
                    // Neckdown stub at P1 (exercises visited || width != target_width).
                    make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 4.0),
                        Point::mm(3.0, 4.0),
                        w_neck,
                    ),
                ];
                let mut tids: Vec<DynTrackId> = tracks
                    .iter()
                    .map(|t| grid.insert_track(t.segment(), t.width, 0, n1))
                    .collect();
                let (mut vias, mut vids) = (Vec::new(), Vec::new());
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let mut ctx = PostOptContext {
                    static_idx: &static_idx,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut bundle = NetRouteBundle {
                    net: n1,
                    tracks: &mut tracks,
                    track_ids: &mut tids,
                    vias: &mut vias,
                    via_ids: &mut vids,
                    trunks: &[],
                };
                let stats = optimize_net(&mut ctx, &mut bundle);
                assert_eq!(stats.shortcuts_accepted, 0);
            }

            // 4b-exact: 3-seg EXACT same-length chain (4,4)->(6,4)->(10,8)->(12,8) -> 2-seg
            //           diag_first (4,4)->(8,8)->(12,8) (kills new_segs < old_segs -> > AND
            //           equal-cost tiebreak key < best -> <=!).
            {
                let mut bb_eq = Board::builder("sc_eq", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
                    .rules(test_rules());
                let eq1 = bb_eq.add_net("EQ1");
                bb_eq.add_smd_circle_pad(
                    "P1",
                    Point::mm(4.0, 4.0),
                    Nm::from_um(500),
                    LayerId::TOP,
                    Some(eq1),
                );
                bb_eq.add_smd_circle_pad(
                    "P2",
                    Point::mm(12.0, 8.0),
                    Nm::from_um(500),
                    LayerId::TOP,
                    Some(eq1),
                );
                let b_eq = bb_eq.build();
                let si_eq = StaticIndex::build(&b_eq, &RouteSeed::default()).unwrap();
                let pp_eq = PourPenalties::new(&b_eq, &si_eq, 0.0, Nm::ZERO);
                let rails_eq = EscapeRails::build(&b_eq);
                let mut grid = CoarseBinGrid::with_default_bin_size(b_eq.outline, 2);
                let mut tracks = vec![
                    make_track(
                        eq1,
                        LayerId::TOP,
                        Point::mm(4.0, 4.0),
                        Point::mm(6.0, 4.0),
                        w,
                    ),
                    make_track(
                        eq1,
                        LayerId::TOP,
                        Point::mm(6.0, 4.0),
                        Point::mm(10.0, 8.0),
                        w,
                    ),
                    make_track(
                        eq1,
                        LayerId::TOP,
                        Point::mm(10.0, 8.0),
                        Point::mm(12.0, 8.0),
                        w,
                    ),
                ];
                let mut tids: Vec<DynTrackId> = tracks
                    .iter()
                    .map(|t| grid.insert_track(t.segment(), t.width, 0, eq1))
                    .collect();
                let (mut vias, mut vids) = (Vec::new(), Vec::new());
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let mut ctx = PostOptContext {
                    static_idx: &si_eq,
                    pour_penalties: &pp_eq,
                    rails: &rails_eq,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut bundle = NetRouteBundle {
                    net: eq1,
                    tracks: &mut tracks,
                    track_ids: &mut tids,
                    vias: &mut vias,
                    via_ids: &mut vids,
                    trunks: &[],
                };
                let stats = optimize_net(&mut ctx, &mut bundle);
                assert_eq!(stats.shortcuts_accepted, 1);
                assert_eq!(tracks.len(), 2);
                // Equal-cost tie-break must pick diag_first midpoint (8,8), NOT ortho_first (8,4)!
                assert!(
                    tracks
                        .iter()
                        .any(|t| t.end == Point::mm(8.0, 8.0) || t.start == Point::mm(8.0, 8.0)),
                    "expected diag_first midpoint (8,8), got {tracks:?}"
                );
            }

            // 4b. 3-seg same-length chain (4,4)->(4,6)->(8,10)->(12,10) crossing pour on (8,10)->(12,10):
            //     Both doglegs have new_segs=2 < old_segs=3, same length, diag_first has pour > 0
            //     (still <= old_pour), ortho_first (4,4)->(6,4)->(12,10) has pour == 0 -> ortho_first MUST win!
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let mut tracks = vec![
                    make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 4.0),
                        Point::mm(4.0, 6.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 6.0),
                        Point::mm(8.0, 10.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(8.0, 10.0),
                        Point::mm(12.0, 10.0),
                        w,
                    ),
                ];
                let mut tids: Vec<DynTrackId> = tracks
                    .iter()
                    .map(|t| grid.insert_track(t.segment(), t.width, 0, n1))
                    .collect();
                let (mut vias, mut vids) = (Vec::new(), Vec::new());
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let mut ctx = PostOptContext {
                    static_idx: &static_idx,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut bundle = NetRouteBundle {
                    net: n1,
                    tracks: &mut tracks,
                    track_ids: &mut tids,
                    vias: &mut vias,
                    via_ids: &mut vids,
                    trunks: &[],
                };
                let stats = optimize_net(&mut ctx, &mut bundle);
                assert_eq!(stats.shortcuts_accepted, 1);
                assert_eq!(tracks.len(), 2);
                let total_pour: u64 = tracks
                    .iter()
                    .map(|t| pp.pour_cross_penalty_nm(t.segment(), 0, n1))
                    .sum();
                assert_eq!(total_pour, 0, "ortho_first (0 pour) must beat diag_first");
            }

            // 4c. Blocked at i==0, then 2-seg shortcut at i==1 (new_segs=2 -> i becomes 3),
            //     then 2nd shortcut at i==3 (exercises !accepted, i+=1, i+=new_segs, i+2).
            {
                let mut bb2 = Board::builder("sc_multi", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
                    .rules(test_rules());
                let m1 = bb2.add_net("M1");
                bb2.add_smd_circle_pad(
                    "A",
                    Point::mm(2.0, 2.0),
                    Nm::from_um(500),
                    LayerId::TOP,
                    Some(m1),
                );
                bb2.add_smd_circle_pad(
                    "B",
                    Point::mm(24.0, 14.0),
                    Nm::from_um(500),
                    LayerId::TOP,
                    Some(m1),
                );
                // Obstacle wall blocking ALL shortcuts starting from A(2,2) to pts[2..]!
                bb2.add_smd_circle_pad(
                    "W1",
                    Point::mm(4.5, 4.5),
                    Nm::from_mm(2.0),
                    LayerId::TOP,
                    None,
                );
                bb2.add_smd_circle_pad(
                    "W2",
                    Point::mm(4.5, 2.0),
                    Nm::from_mm(2.0),
                    LayerId::TOP,
                    None,
                );
                bb2.add_smd_circle_pad(
                    "W3",
                    Point::mm(7.0, 5.5),
                    Nm::from_mm(2.0),
                    LayerId::TOP,
                    None,
                );
                // Block shortcuts from (2,8) past (12,8) via W4(15,8) & W5(8,14), while allowing
                // i=1: (2,8)->(12,8) (1 seg), then i=2: (12,8)->(18,14)->(24,14) (2 segs)!
                bb2.add_smd_circle_pad(
                    "W4",
                    Point::mm(8.0, 14.0),
                    Nm::from_mm(1.5),
                    LayerId::TOP,
                    None,
                );
                bb2.add_smd_circle_pad(
                    "W5",
                    Point::mm(15.0, 8.0),
                    Nm::from_mm(1.5),
                    LayerId::TOP,
                    None,
                );
                let b2 = bb2.build();
                let si2 = StaticIndex::build(&b2, &RouteSeed::default()).unwrap();
                let pp2 = PourPenalties::new(&b2, &si2, 0.0, Nm::ZERO);
                let rails2 = EscapeRails::build(&b2);
                let mut grid = CoarseBinGrid::with_default_bin_size(b2.outline, 2);
                let mut tracks = vec![
                    make_track(
                        m1,
                        LayerId::TOP,
                        Point::mm(2.0, 2.0),
                        Point::mm(2.0, 8.0),
                        w,
                    ),
                    make_track(
                        m1,
                        LayerId::TOP,
                        Point::mm(2.0, 8.0),
                        Point::mm(6.0, 12.0),
                        w,
                    ),
                    make_track(
                        m1,
                        LayerId::TOP,
                        Point::mm(6.0, 12.0),
                        Point::mm(12.0, 12.0),
                        w,
                    ),
                    make_track(
                        m1,
                        LayerId::TOP,
                        Point::mm(12.0, 12.0),
                        Point::mm(12.0, 8.0),
                        w,
                    ),
                    make_track(
                        m1,
                        LayerId::TOP,
                        Point::mm(12.0, 8.0),
                        Point::mm(16.0, 4.0),
                        w,
                    ),
                    make_track(
                        m1,
                        LayerId::TOP,
                        Point::mm(16.0, 4.0),
                        Point::mm(24.0, 4.0),
                        w,
                    ),
                    make_track(
                        m1,
                        LayerId::TOP,
                        Point::mm(24.0, 4.0),
                        Point::mm(24.0, 14.0),
                        w,
                    ),
                ];
                let mut tids: Vec<DynTrackId> = tracks
                    .iter()
                    .map(|t| grid.insert_track(t.segment(), t.width, 0, m1))
                    .collect();
                let (mut vias, mut vids) = (Vec::new(), Vec::new());
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let mut ctx = PostOptContext {
                    static_idx: &si2,
                    pour_penalties: &pp2,
                    rails: &rails2,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut bundle = NetRouteBundle {
                    net: m1,
                    tracks: &mut tracks,
                    track_ids: &mut tids,
                    vias: &mut vias,
                    via_ids: &mut vids,
                    trunks: &[],
                };
                let stats = optimize_net(&mut ctx, &mut bundle);
                assert!(
                    stats.shortcuts_accepted >= 2,
                    "expected >=2 shortcuts, got {}",
                    stats.shortcuts_accepted
                );
            }

            // 4d. Exact i == 3, pts.len() == 6 test: i=0,1,2 are blocked, i=3 shortcuts
            //     (12,12)->(18,12)->(18,18) into 1-seg (12,12)->(18,18).
            //     Since 3+2=5 < 6 while 3*2=6 >= 6, this kills BOTH `i+2 -> i*2` mutants!
            {
                let mut bb3 = Board::builder("sc_i3", Rect::from_mm(0.0, 0.0, 30.0, 25.0))
                    .rules(test_rules());
                let k1 = bb3.add_net("K1");
                bb3.add_smd_circle_pad(
                    "P1",
                    Point::mm(2.0, 2.0),
                    Nm::from_um(500),
                    LayerId::TOP,
                    Some(k1),
                );
                bb3.add_smd_circle_pad(
                    "P2",
                    Point::mm(18.0, 18.0),
                    Nm::from_um(500),
                    LayerId::TOP,
                    Some(k1),
                );
                // Block shortcuts from i=0 (2,2) and i=1 (2,10).
                bb3.add_smd_circle_pad(
                    "B0A",
                    Point::mm(5.0, 5.0),
                    Nm::from_mm(2.0),
                    LayerId::TOP,
                    None,
                );
                bb3.add_smd_circle_pad(
                    "B0B",
                    Point::mm(5.0, 2.0),
                    Nm::from_mm(2.0),
                    LayerId::TOP,
                    None,
                );
                bb3.add_smd_circle_pad(
                    "B1A",
                    Point::mm(8.0, 10.0),
                    Nm::from_mm(2.0),
                    LayerId::TOP,
                    None,
                );
                bb3.add_smd_circle_pad(
                    "B1B",
                    Point::mm(6.0, 12.0),
                    Nm::from_mm(1.2),
                    LayerId::TOP,
                    None,
                );
                bb3.add_smd_circle_pad(
                    "B1C",
                    Point::mm(4.0, 16.0),
                    Nm::from_mm(1.2),
                    LayerId::TOP,
                    None,
                );
                // Block shortcuts from i=2 (8,16) to (18,12) and (18,18), leaving (12,12)->(18,18) clear!
                bb3.add_smd_circle_pad(
                    "B2A",
                    Point::mm(12.0, 18.0),
                    Nm::from_mm(1.0),
                    LayerId::TOP,
                    None,
                );
                bb3.add_smd_circle_pad(
                    "B2B",
                    Point::mm(13.5, 16.5),
                    Nm::from_mm(1.0),
                    LayerId::TOP,
                    None,
                );
                let b3 = bb3.build();
                let si3 = StaticIndex::build(&b3, &RouteSeed::default()).unwrap();
                let pp3 = PourPenalties::new(&b3, &si3, 0.0, Nm::ZERO);
                let rails3 = EscapeRails::build(&b3);
                let mut grid = CoarseBinGrid::with_default_bin_size(b3.outline, 2);
                let mut tracks = vec![
                    make_track(
                        k1,
                        LayerId::TOP,
                        Point::mm(2.0, 2.0),
                        Point::mm(2.0, 10.0),
                        w,
                    ),
                    make_track(
                        k1,
                        LayerId::TOP,
                        Point::mm(2.0, 10.0),
                        Point::mm(8.0, 16.0),
                        w,
                    ),
                    make_track(
                        k1,
                        LayerId::TOP,
                        Point::mm(8.0, 16.0),
                        Point::mm(12.0, 12.0),
                        w,
                    ),
                    make_track(
                        k1,
                        LayerId::TOP,
                        Point::mm(12.0, 12.0),
                        Point::mm(18.0, 12.0),
                        w,
                    ),
                    make_track(
                        k1,
                        LayerId::TOP,
                        Point::mm(18.0, 12.0),
                        Point::mm(18.0, 18.0),
                        w,
                    ),
                ];
                let mut tids: Vec<DynTrackId> = tracks
                    .iter()
                    .map(|t| grid.insert_track(t.segment(), t.width, 0, k1))
                    .collect();
                let (mut vias, mut vids) = (Vec::new(), Vec::new());
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let mut ctx = PostOptContext {
                    static_idx: &si3,
                    pour_penalties: &pp3,
                    rails: &rails3,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut bundle = NetRouteBundle {
                    net: k1,
                    tracks: &mut tracks,
                    track_ids: &mut tids,
                    vias: &mut vias,
                    via_ids: &mut vids,
                    trunks: &[],
                };
                let stats = optimize_net(&mut ctx, &mut bundle);
                assert_eq!(stats.shortcuts_accepted, 1);
                assert!(
                    tracks.iter().any(|t| (t.start == Point::mm(12.0, 12.0)
                        && t.end == Point::mm(18.0, 18.0))
                        || (t.start == Point::mm(18.0, 18.0) && t.end == Point::mm(12.0, 12.0))),
                    "expected i=3 shortcut (12,12)->(18,18), got {tracks:?}"
                );
            }
        }

        // 5. Via minimization:
        //    - 2 via pairs (4 vias) -> both promoted (kills delete ! in run_via_minimization).
        //    - Equal cost (via_cost_nm == 0, layer_bias == 0) -> NOT promoted (kills < -> <=).
        //    - 2-dogleg direct promotion pour tiebreak (kills < -> ==/<=/> in find_promoted_bridge_on_layer).
        //    - A* fallback promotion with nearby dynamic track -> dc > 0 && dd > 0 (kills += -> *=/-=).
        //    - Non-matching layer pair / b_deg_b == 2 -> NOT promoted (kills || -> && in try_promote_one_via_pair).
        {
            let mut bb = Board::builder("via_mut", Rect::from_mm(0.0, 0.0, 40.0, 20.0))
                .layers(3)
                .rules(test_rules());
            let n1 = bb.add_net("N1");
            let n2 = bb.add_net("N2");
            bb.add_smd_circle_pad(
                "P1",
                Point::mm(2.0, 10.0),
                Nm::from_um(500),
                LayerId(0),
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "P2",
                Point::mm(36.0, 10.0),
                Nm::from_um(500),
                LayerId(0),
                Some(n1),
            );
            // Pour covering diag-first dogleg of (4,4)->(12,10) so ortho-first wins in direct promotion.
            bb.add_zone(
                n2,
                LayerId(0),
                Polygon::new(vec![
                    Point::mm(7.0, 8.0),
                    Point::mm(10.0, 8.0),
                    Point::mm(10.0, 10.5),
                    Point::mm(7.0, 10.5),
                ]),
                Nm::from_um(200),
            );
            let board = bb.build();
            let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &si, 0.40, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let routable = [0u8, 1u8, 2u8];
            let power_mask = [false, false, false];

            // 5a. Two via pairs promoted in sequence (4 vias -> 0 vias).
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
                let mut tracks = vec![
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(2.0, 10.0),
                        Point::mm(6.0, 10.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(1),
                        Point::mm(6.0, 10.0),
                        Point::mm(12.0, 10.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(12.0, 10.0),
                        Point::mm(20.0, 10.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(1),
                        Point::mm(20.0, 10.0),
                        Point::mm(28.0, 10.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(28.0, 10.0),
                        Point::mm(36.0, 10.0),
                        w,
                    ),
                ];
                let mut vias = vec![
                    make_through_via(&board, n1, Point::mm(6.0, 10.0)),
                    make_through_via(&board, n1, Point::mm(12.0, 10.0)),
                    make_through_via(&board, n1, Point::mm(20.0, 10.0)),
                    make_through_via(&board, n1, Point::mm(28.0, 10.0)),
                ];
                let mut tids: Vec<DynTrackId> = tracks
                    .iter()
                    .map(|t| {
                        grid.insert_track(
                            t.segment(),
                            t.width,
                            resolve_layer_index(&board, t.layer).unwrap(),
                            n1,
                        )
                    })
                    .collect();
                let mut vids: Vec<DynViaId> = vias
                    .iter()
                    .map(|v| grid.insert_via(v.position, v.diameter, v.drill, 0, 2, n1))
                    .collect();
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let cfg = PostOptConfig {
                    enable_via_minimization: true,
                    enable_trace_spreading: false,
                    ..opt_cfg(&routable, &power_mask)
                };
                let mut ctx = PostOptContext {
                    static_idx: &si,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut bundle = NetRouteBundle {
                    net: n1,
                    tracks: &mut tracks,
                    track_ids: &mut tids,
                    vias: &mut vias,
                    via_ids: &mut vids,
                    trunks: &[],
                };
                let stats = optimize_net(&mut ctx, &mut bundle);
                assert_eq!(stats.via_pairs_promoted, 2);
                assert!(vias.is_empty());
            }

            // 5b. Equal cost (via_cost_nm == 0, layer_bias == 0, y = 14mm outside pour) -> NOT promoted (strict <).
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
                let mut tracks = vec![
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(2.0, 10.0),
                        Point::mm(2.0, 14.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(2.0, 14.0),
                        Point::mm(6.0, 14.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(1),
                        Point::mm(6.0, 14.0),
                        Point::mm(12.0, 14.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(12.0, 14.0),
                        Point::mm(36.0, 14.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(36.0, 14.0),
                        Point::mm(36.0, 10.0),
                        w,
                    ),
                ];
                let mut vias = vec![
                    make_through_via(&board, n1, Point::mm(6.0, 14.0)),
                    make_through_via(&board, n1, Point::mm(12.0, 14.0)),
                ];
                let mut tids: Vec<DynTrackId> = tracks
                    .iter()
                    .map(|t| {
                        grid.insert_track(
                            t.segment(),
                            t.width,
                            resolve_layer_index(&board, t.layer).unwrap(),
                            n1,
                        )
                    })
                    .collect();
                let mut vids: Vec<DynViaId> = vias
                    .iter()
                    .map(|v| grid.insert_via(v.position, v.diameter, v.drill, 0, 2, n1))
                    .collect();
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let cfg = PostOptConfig {
                    enable_via_minimization: true,
                    enable_trace_spreading: false,
                    via_cost_nm: 0,
                    layer_bias_factor: 0.0,
                    ..opt_cfg(&routable, &power_mask)
                };
                let mut ctx = PostOptContext {
                    static_idx: &si,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut bundle = NetRouteBundle {
                    net: n1,
                    tracks: &mut tracks,
                    track_ids: &mut tids,
                    vias: &mut vias,
                    via_ids: &mut vids,
                    trunks: &[],
                };
                let stats = optimize_net(&mut ctx, &mut bundle);
                assert_eq!(stats.via_pairs_promoted, 0);
                assert_eq!(vias.len(), 2);
            }

            // 5c. Direct 2-dogleg promotion pour tie-break: (4,4)->(12,10) on Layer 0 picks
            //     ortho-first (0 pour) over diag-first (>0 pour), AND mismatched layer pair
            //     v_b on {1,2} is NOT promoted!
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let cfg = opt_cfg(&routable, &power_mask);
                let mut ctx = PostOptContext {
                    static_idx: &si,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let (pts, _cost) = find_promoted_bridge_on_layer(
                    &mut ctx,
                    n1,
                    w,
                    Point::mm(4.0, 4.0),
                    Point::mm(12.0, 10.0),
                    0,
                )
                .expect("direct dogleg");
                let pour: u64 = pts
                    .windows(2)
                    .map(|seg| pp.pour_cross_penalty_nm(Segment::new(seg[0], seg[1]), 0, n1))
                    .sum();
                assert_eq!(pour, 0, "second dogleg with 0 pour must beat first dogleg");

                // Equal-cost direct 2-dogleg tiebreak (no pour at y=14..18) picks diag_first (22,18).
                let (pts_eq, _) = find_promoted_bridge_on_layer(
                    &mut ctx,
                    n1,
                    w,
                    Point::mm(18.0, 14.0),
                    Point::mm(26.0, 18.0),
                    0,
                )
                .expect("equal-cost direct dogleg");
                assert_eq!(pts_eq[1], Point::mm(22.0, 18.0));

                // A* fallback with a static pad blocking the direct segment (so direct check
                // fails statically with dc=0, dd=0) AND a nearby dynamic track hit by A* so
                // 0 *= x stays 0 while 0 += x becomes > 0!
                let mut bb_af = Board::builder("af_cnt", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
                    .rules(test_rules());
                let af1 = bb_af.add_net("AF1");
                let af2 = bb_af.add_net("AF2");
                bb_af.add_smd_circle_pad(
                    "BLK",
                    Point::mm(18.0, 10.0),
                    Nm::from_mm(1.2),
                    LayerId::TOP,
                    None,
                );
                let b_af = bb_af.build();
                let si_af = StaticIndex::build(&b_af, &RouteSeed::default()).unwrap();
                let pp_af = PourPenalties::new(&b_af, &si_af, 0.0, Nm::ZERO);
                let rails_af = EscapeRails::build(&b_af);
                let mut grid_af = CoarseBinGrid::with_default_bin_size(b_af.outline, 2);
                let _dyn_near = grid_af.insert_track(
                    Segment::new(Point::mm(15.0, 11.5), Point::mm(21.0, 11.5)),
                    w,
                    0,
                    af2,
                );
                let (mut dc_af, mut dd_af) = (0u64, 0u64);
                let r_af = [0u8, 1u8];
                let p_af = [false, false];
                let cfg_af = opt_cfg(&r_af, &p_af);
                let mut ctx_af = PostOptContext {
                    static_idx: &si_af,
                    pour_penalties: &pp_af,
                    rails: &rails_af,
                    dyn_idx: &mut grid_af,
                    scratch: &mut scratch,
                    cfg: &cfg_af,
                    counters: &mut counters,
                    dyn_candidates: &mut dc_af,
                    dyn_dist_calls: &mut dd_af,
                };
                let res_astar = find_promoted_bridge_on_layer(
                    &mut ctx_af,
                    af1,
                    w,
                    Point::mm(15.0, 10.0),
                    Point::mm(21.0, 10.0),
                    0,
                );
                assert!(res_astar.is_some());
                assert!(dc_af > 0 && dd_af > 0, "expected A* dynamic counters > 0");
            }

            // 5d. Mismatched layer pair: v_a touches {0,1}, v_b touches {1,2} -> NOT promoted!
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
                let mut tracks = vec![
                    make_track(
                        n1,
                        LayerId(0),
                        Point::mm(2.0, 10.0),
                        Point::mm(6.0, 10.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(1),
                        Point::mm(6.0, 10.0),
                        Point::mm(12.0, 10.0),
                        w,
                    ),
                    make_track(
                        n1,
                        LayerId(2),
                        Point::mm(12.0, 10.0),
                        Point::mm(20.0, 10.0),
                        w,
                    ),
                ];
                let mut vias = vec![
                    make_through_via(&board, n1, Point::mm(6.0, 10.0)),
                    make_through_via(&board, n1, Point::mm(12.0, 10.0)),
                ];
                let mut edges: Vec<OptEdge> = tracks
                    .drain(..)
                    .map(|t| {
                        let li = resolve_layer_index(&board, t.layer).unwrap();
                        let tid = grid.insert_track(t.segment(), t.width, li, n1);
                        OptEdge {
                            track: t,
                            layer_idx: li,
                            tid: Some(tid),
                        }
                    })
                    .collect();
                let mut ovias: Vec<OptVia> = vias
                    .drain(..)
                    .map(|v| {
                        let vid = grid.insert_via(v.position, v.diameter, v.drill, 0, 2, n1);
                        OptVia {
                            via: v,
                            lo_layer: 0,
                            hi_layer: 2,
                            vid: Some(vid),
                        }
                    })
                    .collect();
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let cfg = opt_cfg(&routable, &power_mask);
                let mut ctx = PostOptContext {
                    static_idx: &si,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut stats = PostOptStats::default();
                assert!(!try_promote_one_via_pair(
                    &mut ctx,
                    n1,
                    w,
                    &[],
                    &mut edges,
                    &mut ovias,
                    &mut stats
                ));
            }
        }

        // 6. Trace spreading boundary tests:
        //    - Exact TRACE_SPREAD_MIN_MOVE_NM (10_000nm) accepted vs 5_000nm rejected.
        //    - T-junction at `a` (deg_a == 3) skipped; anchored `a` or anchored `b` skipped.
        {
            let mut rules128 = test_rules();
            rules128.clearance = Nm(128_000); // cap_nm = 256_000 => exact 1_000nm bsearch step!
            let mut bb =
                Board::builder("spread_bnd", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(rules128);
            let n1 = bb.add_net("N1");
            bb.add_smd_circle_pad(
                "P1",
                Point::mm(4.0, 2.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            bb.add_smd_circle_pad(
                "P2",
                Point::mm(16.0, 10.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(n1),
            );
            // Bottom wall exact at y = 5_000_000nm (d_neg = 0).
            // Top wall exact at y = 5_020_000nm (d_pos = 20_000).
            // Midpoint k_mid = (20_000 - 0) / 2 = 10_000nm == TRACE_SPREAD_MIN_MOVE_NM EXACT!
            bb.add_smd_circle_pad(
                "OBS_B",
                Point::nm(10_000_000, 4_272_000),
                Nm::from_mm(1.0),
                LayerId::TOP,
                None,
            );
            bb.add_smd_circle_pad(
                "OBS_T",
                Point::nm(10_000_000, 5_748_000),
                Nm::from_mm(1.0),
                LayerId::TOP,
                None,
            );
            let board = bb.build();
            let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let routable = [0u8, 1u8];
            let power_mask = [false, false];
            let cfg = opt_cfg(&routable, &power_mask);

            // 6a. Exact 10_000nm shift accepted (kills < -> <=), with an extra track on layer 1
            //     at (16,5) so mutating `oe.tid.is_none() || oe.layer_idx != li` to `&&` would
            //     falsely increment deg_b to 3 and break spread_moves == 1!
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let mut edges = vec![
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(4.0, 2.0),
                            Point::mm(4.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(4.0, 5.0),
                            Point::mm(16.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    OptEdge {
                        // Oriented (16,10) -> (16,5) so `oe.track.end == b` is the ONLY match for `b`
                        // (kills `oe.track.end == b` -> `!=`!).
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(16.0, 10.0),
                            Point::mm(16.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(16.0, 10.0), Point::mm(16.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::BOTTOM,
                            Point::mm(16.0, 5.0),
                            Point::mm(18.0, 5.0),
                            w,
                        ),
                        layer_idx: 1,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(16.0, 5.0), Point::mm(18.0, 5.0)),
                            w,
                            1,
                            n1,
                        )),
                    },
                ];
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let mut ctx = PostOptContext {
                    static_idx: &si,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut stats = PostOptStats::default();
                run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
                assert_eq!(stats.spread_moves, 1);

                // 6b. Now it's centered (k_mid < 10_000nm) -> running again makes 0 moves (kills < -> ==)!
                let mut stats2 = PostOptStats::default();
                run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats2);
                assert_eq!(stats2.spread_moves, 0);
            }

            // 6c. T-junction at `a` with vertical branch (4,5)->(4,8) (NOT collinear!) so
            //     deg_a == 3, deg_b == 2 is the ONLY guard blocking slide (kills || -> &&).
            //     Also test a segment where ONLY `a` is anchored (pad at (4,5) with deg_a == 2)
            //     so `anchors.contains(a) || anchors.contains(b)` is the ONLY guard (kills || -> &&).
            {
                let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let mut edges = vec![
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(4.0, 2.0),
                            Point::mm(4.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(4.0, 5.0),
                            Point::mm(16.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    OptEdge {
                        // Oriented (16,10) -> (16,5) so `oe.track.end == b` is the ONLY match for `b`
                        // (kills `oe.track.end == b` -> `!=`!).
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(16.0, 10.0),
                            Point::mm(16.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(16.0, 10.0), Point::mm(16.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    // Vertical T-branch at (4,5) -> deg_a == 3, deg_b == 2, non-collinear!
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(4.0, 5.0),
                            Point::mm(4.0, 8.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid.insert_track(
                            Segment::new(Point::mm(4.0, 5.0), Point::mm(4.0, 8.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                ];
                let mut scratch = AstarScratch::new();
                let mut counters = AstarCounters::default();
                let (mut dc, mut dd) = (0, 0);
                let mut ctx = PostOptContext {
                    static_idx: &si,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut stats = PostOptStats::default();
                run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
                assert_eq!(stats.spread_moves, 0);

                // Anchored `a` only (via at (4,5) with deg_a == 2, deg_b == 2) -> must NOT slide!
                let mut grid_a = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let mut edges_a = vec![
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(4.0, 2.0),
                            Point::mm(4.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid_a.insert_track(
                            Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(4.0, 5.0),
                            Point::mm(16.0, 5.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid_a.insert_track(
                            Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                    OptEdge {
                        track: make_track(
                            n1,
                            LayerId::TOP,
                            Point::mm(16.0, 5.0),
                            Point::mm(16.0, 10.0),
                            w,
                        ),
                        layer_idx: 0,
                        tid: Some(grid_a.insert_track(
                            Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                            w,
                            0,
                            n1,
                        )),
                    },
                ];
                let anchor_via = vec![OptVia {
                    via: make_through_via(&board, n1, Point::mm(4.0, 5.0)),
                    lo_layer: 0,
                    hi_layer: 1,
                    vid: Some(grid_a.insert_via(
                        Point::mm(4.0, 5.0),
                        Nm::from_um(600),
                        Nm::from_um(300),
                        0,
                        1,
                        n1,
                    )),
                }];
                let mut ctx_a = PostOptContext {
                    static_idx: &si,
                    pour_penalties: &pp,
                    rails: &rails,
                    dyn_idx: &mut grid_a,
                    scratch: &mut scratch,
                    cfg: &cfg,
                    counters: &mut counters,
                    dyn_candidates: &mut dc,
                    dyn_dist_calls: &mut dd,
                };
                let mut stats_a = PostOptStats::default();
                run_trace_spreading(
                    &mut ctx_a,
                    n1,
                    w,
                    &[],
                    &mut edges_a,
                    &anchor_via,
                    &mut stats_a,
                );
                assert_eq!(stats_a.spread_moves, 0);
            }
        }
    }

    #[test]
    fn via_minimization_requires_tht_pad_layers_coverage_and_fixed_contact_shared_layer() {
        let mut b = Board::builder("post_opt_partial_tht", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .layers(4)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        // Pad 0: Partial-layer THT flashed on L0 & L3 only.
        b.add_pad(
            "THT_PARTIAL",
            Point::mm(10.0, 10.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            pcb_core::LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n1),
            Some(Nm::from_mm(0.6)),
        );
        // Pad 1: Full-layer THT flashed on all layers.
        b.add_tht_pad(
            "THT_FULL",
            Point::mm(20.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(n1),
        );
        let board = b.build();

        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 4);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);
        let w = Nm::from_um(200);

        // Two tracks meeting at THT_PARTIAL on L0 and L1 (L1 is UNFLASHED on THT_PARTIAL!),
        // and two tracks meeting at THT_FULL on L0 and L1 (both FLASHED on THT_FULL).
        let tracks = vec![
            make_track(
                n1,
                LayerId(0),
                Point::mm(4.0, 10.0),
                Point::mm(10.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId(1),
                Point::mm(10.0, 10.0),
                Point::mm(15.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId(0),
                Point::mm(15.0, 10.0),
                Point::mm(20.0, 10.0),
                w,
            ),
            make_track(
                n1,
                LayerId(1),
                Point::mm(20.0, 10.0),
                Point::mm(26.0, 10.0),
                w,
            ),
        ];
        let vias_raw = vec![
            make_through_via(&board, n1, Point::mm(10.0, 10.0)),
            make_through_via(&board, n1, Point::mm(20.0, 10.0)),
        ];
        let mut edges: Vec<OptEdge> = tracks
            .into_iter()
            .map(|track| {
                let layer_idx = track.layer.0;
                let tid = grid.insert_track(track.segment(), track.width, layer_idx, track.net);
                OptEdge {
                    track,
                    layer_idx,
                    tid: Some(tid),
                }
            })
            .collect();
        let mut vias: Vec<OptVia> = vias_raw
            .into_iter()
            .map(|via| {
                let vid = grid.insert_via(via.position, via.diameter, via.drill, 0, 3, via.net);
                OptVia {
                    via,
                    lo_layer: 0,
                    hi_layer: 3,
                    vid: Some(vid),
                }
            })
            .collect();

        let routable = [0u8, 1, 2, 3];
        let power_mask = [false, false, false, false];
        let cfg = PostOptConfig {
            routable_layers: &routable,
            power_layer_mask: &power_mask,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 0.5,
            steiner_pitch_nm: 2_000_000,
            local_steiner_pitch_nm: 500_000,
            enable_via_minimization: true,
            enable_trace_spreading: false,
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
        };
        let mut stats = PostOptStats::default();
        run_via_minimization(&mut ctx, n1, w, &[], &mut edges, &mut vias, &mut stats);

        // Via at THT_FULL MUST be removed (pad covers L0 & L1), while via at THT_PARTIAL MUST stay
        // because THT_PARTIAL is NOT flashed on L1!
        assert_eq!(
            vias.len(),
            1,
            "expected only THT_PARTIAL via to remain: {vias:?}"
        );
        assert_eq!(vias[0].via.position, Point::mm(10.0, 10.0));

        // via_has_fixed_contact must require a shared flashed layer with same-net pads:
        let buried_unflashed = OptVia {
            via: Via {
                net: n1,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
            },
            lo_layer: 1,
            hi_layer: 2,
            vid: None,
        };
        assert!(
            !via_has_fixed_contact(&static_idx, n1, &buried_unflashed, &[]),
            "buried via on unflashed L1..=L2 has no fixed pad contact with THT_PARTIAL ([L0, L3])"
        );
        let blind_flashed = OptVia {
            via: Via {
                net: n1,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            },
            lo_layer: 0,
            hi_layer: 1,
            vid: None,
        };
        assert!(via_has_fixed_contact(&static_idx, n1, &blind_flashed, &[]));
    }

    #[test]
    fn via_touched_layers_uses_copper_contact_radii_and_live_spatial_indices() {
        use pcb_core::{Layer, LayerRole, LayerSet, RouteSeed};

        let mut b = Board::builder("vtl_copper", Rect::from_mm(0.0, 0.0, 30.0, 30.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ])
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // Flashed circular SMD pad on F.Cu (r = 250_000 nm) at (5, 5).
        b.add_smd_circle_pad(
            "P_SMD",
            Point::mm(5.0, 5.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        // Partial-layer THT pad flashed on F.Cu + B.Cu only (NOT In1.Cu) at (15, 5).
        b.add_pad(
            "P_THT",
            Point::mm(15.0, 5.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_um(1_000),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(2)]),
            Some(n1),
            Some(Nm::from_um(500)),
        );
        let board = b.build();

        // Locked same-net track on In1.Cu (layer 1): width = 200_000 nm (half = 100_000).
        let locked_tr = make_track(
            n1,
            LayerId(1),
            Point::mm(20.0, 10.0),
            Point::mm(26.0, 10.0),
            Nm::from_um(200),
        );
        let seed = RouteSeed {
            locked_tracks: vec![locked_tr],
            ..Default::default()
        };
        let static_idx = StaticIndex::build(&board, &seed).unwrap();
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());

        // Dynamic same-net track on B.Cu (layer 2): y = 20 mm, width = 200_000 nm (half = 100_000).
        let live_tid = dyn_idx.insert_track(
            Segment::new(Point::mm(5.0, 20.0), Point::mm(12.0, 20.0)),
            Nm::from_um(200),
            2,
            n1,
        );
        // Dynamic foreign-net track on layer 2 at y = 24 mm -> must never count for n1.
        dyn_idx.insert_track(
            Segment::new(Point::mm(5.0, 24.0), Point::mm(12.0, 24.0)),
            Nm::from_um(200),
            2,
            n2,
        );
        // Dynamic same-net track on layer 0 that is subsequently removed -> dead edge must NOT count.
        let dead_tid = dyn_idx.insert_track(
            Segment::new(Point::mm(5.0, 26.0), Point::mm(12.0, 26.0)),
            Nm::from_um(200),
            0,
            n1,
        );
        dyn_idx.remove_track(dead_tid);

        let mk_via = |pos: Point, lo: u8, hi: u8| OptVia {
            via: Via {
                net: n1,
                position: pos,
                diameter: Nm::from_um(600), // via_r = 300_000 nm
                drill: Nm::from_um(300),
                start_layer: LayerId(lo),
                end_layer: LayerId(hi),
            },
            lo_layer: lo,
            hi_layer: hi,
            vid: Some(DynViaId(0)),
        };

        // 1. Dynamic track copper contact radius = 100_000 + 300_000 + 10 = 400_010 nm.
        assert_eq!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(8_000_000, 20_400_010), 0, 2),
            ),
            vec![2]
        );
        // Inside broadphase `q` (`dx = 300_000, dy = 300_000 <= 400_011`) but outside exact
        // Euclidean radius (`hypot(300_000, 300_000) = 424_264 > 400_010`) -> kills `+ -> *`.
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(12_300_000, 20_300_000), 0, 2),
            )
            .is_empty()
        );
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(8_000_000, 20_400_012), 0, 2),
            )
            .is_empty()
        );
        // Foreign dynamic track at dist 0 -> empty.
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::mm(8.0, 24.0), 0, 2),
            )
            .is_empty()
        );
        // Removed dynamic track (e.tid == None) at dist 0 -> empty.
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::mm(8.0, 26.0), 0, 2),
            )
            .is_empty()
        );

        // 2. Locked track copper contact radius = 100_000 + 300_000 + 10 = 400_010 nm.
        assert_eq!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(23_000_000, 10_400_010), 0, 2),
            ),
            vec![1]
        );
        // Inside broadphase `q` (`dx = 300_000, dy = 300_000`) but outside Euclidean 400_010 nm.
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(26_300_000, 10_300_000), 0, 2),
            )
            .is_empty()
        );
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(23_000_000, 10_400_012), 0, 2),
            )
            .is_empty()
        );

        // 3. Flashed SMD pad copper contact radius: pad r (250_000) + via_r (300_000) + eps (10) = 550_010 nm.
        assert_eq!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(5_550_010, 5_000_000), 0, 2),
            ),
            vec![0]
        );
        // Inside broadphase `q` (`dx = 400_000, dy = 400_000 <= 550_011`) but `point_to_pad =
        // hypot(400_000, 400_000) - 250_000 = 315_685 > 300_010` -> kills `+ -> *`.
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(5_400_000, 5_400_000), 0, 2),
            )
            .is_empty()
        );
        assert!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::nm(5_550_012, 5_000_000), 0, 2),
            )
            .is_empty()
        );
        // Unflashed inner layer (layer 1) of partial-layer THT pad must NOT count.
        assert_eq!(
            via_touched_layers(
                &static_idx,
                &mut dyn_idx,
                n1,
                &mk_via(Point::mm(15.0, 5.0), 0, 2),
            ),
            vec![0, 2]
        );

        // 4. End-to-end run_via_minimization preserves a via that relies on copper-overlap
        //    contact (offset > 1 nm from both pad and routed track centerlines).
        let overlap_pos = Point::nm(5_400_000, 5_000_000); // 150 um outside pad edge (<= 300 um via_r)
        let b_track_tid = dyn_idx.insert_track(
            Segment::new(
                Point::nm(5_400_000, 5_200_000),
                Point::nm(10_000_000, 5_200_000),
            ),
            Nm::from_um(200),
            2,
            n1,
        );
        let overlap_vid =
            dyn_idx.insert_via(overlap_pos, Nm::from_um(600), Nm::from_um(300), 0, 2, n1);
        let mut edges = vec![
            OptEdge {
                track: make_track(
                    n1,
                    LayerId(2),
                    Point::mm(5.0, 20.0),
                    Point::mm(12.0, 20.0),
                    Nm::from_um(200),
                ),
                layer_idx: 2,
                tid: Some(live_tid),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId(2),
                    Point::nm(5_400_000, 5_200_000),
                    Point::nm(10_000_000, 5_200_000),
                    Nm::from_um(200),
                ),
                layer_idx: 2,
                tid: Some(b_track_tid),
            },
        ];
        let mut vias = vec![OptVia {
            via: Via {
                net: n1,
                position: overlap_pos,
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
            },
            lo_layer: 0,
            hi_layer: 2,
            vid: Some(overlap_vid),
        }];
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let mut dc = 0u64;
        let mut dd = 0u64;
        let routable = [0u8, 1u8, 2u8];
        let power_mask = [false, false, false];
        let cfg = PostOptConfig {
            routable_layers: &routable,
            power_layer_mask: &power_mask,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 0.0,
            steiner_pitch_nm: 2_000_000,
            local_steiner_pitch_nm: 500_000,
            enable_via_minimization: true,
            enable_trace_spreading: false,
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut dyn_idx,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
        };
        let mut stats = PostOptStats::default();
        run_via_minimization(
            &mut ctx,
            n1,
            Nm::from_um(200),
            &[],
            &mut edges,
            &mut vias,
            &mut stats,
        );
        assert_eq!(
            vias.len(),
            1,
            "copper-overlap via touching pad on L0 and track on L2 must be preserved"
        );
        assert_eq!(stats.dangling_vias_removed, 0);
    }

    #[test]
    fn try_promote_one_via_pair_excludes_live_candidate_vias_from_antipad_penalty() {
        use crate::pour_penalties::DEFAULT_ANTIPAD_WEB_COST_NM;
        use pcb_core::{Layer, LayerRole, LayerSet, Polygon, RouteSeed, ZoneOutline};

        // 4-layer board with a Power plane on In1.Cu so antipad_web_penalty_nm is active.
        let mut b = Board::builder("promo_no_self_count", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ])
            .rules(test_rules());
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 10.0),
            Nm::from_um(600),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 10.0),
            Nm::from_um(600),
            LayerId(0),
            Some(sig),
        );
        let mut z = ZoneOutline::new(
            gnd,
            LayerId(1),
            Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(30.0, 0.0),
                Point::mm(30.0, 20.0),
                Point::mm(0.0, 20.0),
            ]),
            Nm::from_um(300),
        );
        z.min_thickness = Nm::from_um(250);
        b.add_zone_outline(z);
        // Keepout on F.Cu forcing any promoted F.Cu bridge between (6, 10) and (14, 10) to detour
        // by +2.0 mm in Y (2 * 0.6 mm + extra), costing ~9.2 mm instead of 8.0 mm.
        b.add_keepout(
            "KO_DETOUR",
            Rect::from_mm(9.0, 9.2, 11.0, 10.8),
            LayerSet::Single(LayerId(0)),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm(DEFAULT_ANTIPAD_WEB_COST_NM));
        assert!(pp.is_antipad_active());

        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let w = Nm::from_um(200);
        let seg_left = Segment::new(Point::mm(2.0, 10.0), Point::mm(6.0, 10.0));
        let seg_bridge = Segment::new(Point::mm(6.0, 10.0), Point::mm(14.0, 10.0));
        let seg_right = Segment::new(Point::mm(14.0, 10.0), Point::mm(18.0, 10.0));
        let tid_l = dyn_idx.insert_track(seg_left, w, 0, sig);
        let tid_b = dyn_idx.insert_track(seg_bridge, w, 3, sig);
        let tid_r = dyn_idx.insert_track(seg_right, w, 0, sig);
        let vid_a = dyn_idx.insert_via(
            Point::mm(6.0, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            3,
            sig,
        );
        let vid_b = dyn_idx.insert_via(
            Point::mm(14.0, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            3,
            sig,
        );

        let mut edges = vec![
            OptEdge {
                track: make_track(sig, LayerId(0), seg_left.start, seg_left.end, w),
                layer_idx: 0,
                tid: Some(tid_l),
            },
            OptEdge {
                track: make_track(sig, LayerId(3), seg_bridge.start, seg_bridge.end, w),
                layer_idx: 3,
                tid: Some(tid_b),
            },
            OptEdge {
                track: make_track(sig, LayerId(0), seg_right.start, seg_right.end, w),
                layer_idx: 0,
                tid: Some(tid_r),
            },
        ];
        let mut vias = vec![
            OptVia {
                via: Via {
                    net: sig,
                    position: Point::mm(6.0, 10.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(3),
                },
                lo_layer: 0,
                hi_layer: 3,
                vid: Some(vid_a),
            },
            OptVia {
                via: Via {
                    net: sig,
                    position: Point::mm(14.0, 10.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(3),
                },
                lo_layer: 0,
                hi_layer: 3,
                vid: Some(vid_b),
            },
        ];

        // Choose via_cost_nm so that:
        // - old_bridge_cost = 8_000_000 (on B.Cu, preferred horizontal)
        // - 2 * via_cost_nm = 600_000 => true old_cost = 8_600_000 nm (with 0 antipad neighbors)
        // - promoted F.Cu detour around keepout [9..11, 9.2..10.8] costs ~9_050_000 nm
        // - false self-counted old_cost would be 8_600_000 + 2 * 375_000 = 9_350_000 > 9_050_000!
        // Thus without `exclude_vias`, promotion would falsely fire; with `exclude_vias`, it MUST NOT.
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let mut dc = 0u64;
        let mut dd = 0u64;
        let routable = [0u8, 2u8, 3u8];
        let power_mask = [false, true, false, false];
        let cfg = PostOptConfig {
            routable_layers: &routable,
            power_layer_mask: &power_mask,
            via_cost_nm: 300_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.0,
            power_layer_surcharge_factor: 0.0,
            steiner_pitch_nm: 1_000_000,
            local_steiner_pitch_nm: 500_000,
            enable_via_minimization: true,
            enable_trace_spreading: false,
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut dyn_idx,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
        };

        // First verify the promoted F.Cu detour exists and sits strictly in (8_600_000, 9_350_000).
        let (detour_pts, detour_cost) = find_promoted_bridge_on_layer(
            &mut ctx,
            sig,
            w,
            Point::mm(6.0, 10.0),
            Point::mm(14.0, 10.0),
            0,
        )
        .expect("F.Cu detour around keepout should exist");
        assert!(detour_pts.len() >= 3);
        let true_old_cost = 8_000_000 + 2 * 300_000;
        let self_counted_old_cost = true_old_cost + 2 * (DEFAULT_ANTIPAD_WEB_COST_NM as u64);
        assert!(
            detour_cost > true_old_cost && detour_cost < self_counted_old_cost,
            "detour_cost ({detour_cost}) must sit between true ({true_old_cost}) and self-counted ({self_counted_old_cost})"
        );

        let mut stats = PostOptStats::default();
        let promoted =
            try_promote_one_via_pair(&mut ctx, sig, w, &[], &mut edges, &mut vias, &mut stats);
        assert!(
            !promoted,
            "promotion must be rejected when live candidate vias are not self-counted"
        );
        assert_eq!(stats.via_pairs_promoted, 0);
        assert_eq!(vias.len(), 2);
    }

    #[test]
    fn post_opt_linear_passes_parity_collinear_spurs_and_multi_edge_spreading() {
        let mut bb = Board::builder(
            "post_opt_linear_parity",
            Rect::from_mm(0.0, 0.0, 40.0, 30.0),
        )
        .layers(2)
        .rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 10.0),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(26.0, 10.0),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n1),
        );
        // Obstacle pad near the first Z-bend horizontal run so spreading pushes it cleanly.
        bb.add_smd_circle_pad(
            "OBS1",
            Point::mm(8.0, 12.6),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n2),
        );
        // Obstacle pad near the second Z-bend horizontal run on the opposite side.
        bb.add_smd_circle_pad(
            "OBS2",
            Point::mm(18.0, 7.4),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n2),
        );
        let board = bb.build();
        let w = board.rules.trace_width;
        let neck_w = Nm::from_um(150);

        // 1. merge_collinear_edges: out-of-order 5-segment collinear chain merges in a single
        //    O(E log E) pass into 1 edge synchronized with CoarseBinGrid, while mixed-width
        //    pairs do NOT merge even when anchors are empty.
        {
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let pts = [
                Point::mm(2.0, 5.0),
                Point::mm(6.0, 5.0),
                Point::mm(10.0, 5.0),
                Point::mm(14.0, 5.0),
                Point::mm(18.0, 5.0),
                Point::mm(22.0, 5.0),
            ];
            // Deliberately scrambled edge order so rebinding `e2_idx -> e1_idx` updates arbitrary
            // slots in `adj[b]`.
            let scrambled = [
                (pts[2], pts[3]),
                (pts[0], pts[1]),
                (pts[4], pts[5]),
                (pts[1], pts[2]),
                (pts[3], pts[4]),
            ];
            let mut edges: Vec<OptEdge> = scrambled
                .iter()
                .map(|&(a, b)| {
                    let tid = dyn_idx.insert_track(Segment::new(a, b), w, 0, n1);
                    OptEdge {
                        track: make_track(n1, LayerId::TOP, a, b, w),
                        layer_idx: 0,
                        tid: Some(tid),
                    }
                })
                .collect();
            let anchors = FxHashSet::default();
            let mut stats = PostOptStats::default();
            merge_collinear_edges(&mut dyn_idx, n1, w, &anchors, &mut edges, &mut stats);

            assert_eq!(stats.collinear_merges, 4);
            assert_eq!(edges.len(), 1);
            let mut merged = edges[0].track.clone();
            normalize_track_endpoints(&mut merged);
            assert_eq!(merged.start, pts[0]);
            assert_eq!(merged.end, pts[5]);
            assert_eq!(dyn_idx.live_track_count(), 1);
            let live_tid = edges[0].tid.expect("surviving edge must have live tid");
            let dt = dyn_idx.track(live_tid).expect("tid must exist in dyn_idx");
            assert_eq!(dt.seg, edges[0].track.segment());

            // Mixed widths (both orders: [target, neck] and [neck, target]) with empty anchors
            // must not merge.
            for (w1, w2) in [(w, neck_w), (neck_w, w)] {
                let mut g = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let t1 = g.insert_track(Segment::new(pts[0], pts[1]), w1, 0, n1);
                let t2 = g.insert_track(Segment::new(pts[1], pts[2]), w2, 0, n1);
                let mut mw_edges = vec![
                    OptEdge {
                        track: make_track(n1, LayerId::TOP, pts[0], pts[1], w1),
                        layer_idx: 0,
                        tid: Some(t1),
                    },
                    OptEdge {
                        track: make_track(n1, LayerId::TOP, pts[1], pts[2], w2),
                        layer_idx: 0,
                        tid: Some(t2),
                    },
                ];
                let mut mw_stats = PostOptStats::default();
                merge_collinear_edges(&mut g, n1, w, &anchors, &mut mw_edges, &mut mw_stats);
                assert_eq!(mw_stats.collinear_merges, 0);
                assert_eq!(mw_edges.len(), 2);
                assert_eq!(g.live_track_count(), 2);
            }
        }

        // 2. prune_dangling_spurs: topological leaf peeling removes a cascading Y-shaped spur,
        //    a floating unanchored 2-edge chain, and a target-width tail off a necked stub, while
        //    preserving anchor-to-anchor backbone and the necked stub itself.
        {
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let a0 = Point::mm(2.0, 10.0);
            let a1 = Point::mm(26.0, 10.0);
            let v1 = Point::mm(6.0, 10.0);
            let v2 = Point::mm(6.0, 14.0);
            let v3 = Point::mm(6.0, 18.0);
            let v4 = Point::mm(10.0, 14.0);
            let v5 = Point::mm(14.0, 14.0);
            let u0 = Point::mm(20.0, 20.0);
            let u1 = Point::mm(22.0, 20.0);
            let u2 = Point::mm(24.0, 20.0);
            let w0 = Point::mm(2.0, 20.0);
            let w1 = Point::mm(4.0, 20.0);
            let w2 = Point::mm(6.0, 20.0);

            let specs = [
                (a0, a1, w),      // backbone (anchored at both ends -> keep)
                (a0, v1, w),      // Y-spur stem
                (v1, v2, w),      // Y-spur branch 1a
                (v2, v3, w),      // Y-spur branch 1b
                (v2, v4, w),      // Y-spur branch 2a
                (v4, v5, w),      // Y-spur branch 2b
                (u0, u1, w),      // floating chain 1
                (u1, u2, w),      // floating chain 2
                (w0, w1, neck_w), // necked edge (not target_width -> keep)
                (w1, w2, w),      // target-width tail off necked edge -> prune
            ];
            let mut edges: Vec<OptEdge> = specs
                .iter()
                .map(|&(s, t, ew)| {
                    let tid = dyn_idx.insert_track(Segment::new(s, t), ew, 0, n1);
                    OptEdge {
                        track: make_track(n1, LayerId::TOP, s, t, ew),
                        layer_idx: 0,
                        tid: Some(tid),
                    }
                })
                .collect();
            let mut anchors = FxHashSet::default();
            anchors.insert((a0, 0));
            anchors.insert((a1, 0));
            anchors.insert((w0, 0));
            let mut stats = PostOptStats::default();
            prune_dangling_spurs(&mut dyn_idx, w, &anchors, &mut edges, &mut stats);

            assert_eq!(stats.spurs_pruned, 8);
            assert_eq!(edges.len(), 2);
            assert_eq!(dyn_idx.live_track_count(), 2);
            assert!(
                edges
                    .iter()
                    .any(|e| e.track.start == a0 && e.track.end == a1)
            );
            assert!(
                edges
                    .iter()
                    .any(|e| e.track.start == w0 && e.track.end == w1)
            );
        }

        // 3. run_trace_spreading: double Z-bend chain where two horizontal segments share a
        //    vertical riser and both slide in the same pass, verifying in-place adjacency updates
        //    and CoarseBinGrid synchronization across passes.
        {
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
            let rails = EscapeRails::build(&board);
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let mut dc = 0u64;
            let mut dd = 0u64;
            let routable = [0u8, 1u8];
            let power_mask = [false, false];
            let cfg = PostOptConfig {
                routable_layers: &routable,
                power_layer_mask: &power_mask,
                via_cost_nm: 2_250_000,
                bend_cost_nm: 50_000,
                layer_bias_factor: 0.15,
                power_layer_surcharge_factor: 0.0,
                steiner_pitch_nm: 2_000_000,
                local_steiner_pitch_nm: 500_000,
                enable_via_minimization: false,
                enable_trace_spreading: true,
            };

            // Chain: P1(2,10) -> (2,12) -> (12,12) [near OBS1@(8,12.6)]
            //        -> (12,8) -> (26,8) [near OBS2@(18,7.4)] -> P2(26,10)
            let chain_pts = [
                Point::mm(2.0, 10.0),
                Point::mm(2.0, 12.0),
                Point::mm(12.0, 12.0),
                Point::mm(12.0, 8.0),
                Point::mm(26.0, 8.0),
                Point::mm(26.0, 10.0),
            ];
            let mut edges: Vec<OptEdge> = chain_pts
                .windows(2)
                .map(|pair| {
                    let tid = dyn_idx.insert_track(Segment::new(pair[0], pair[1]), w, 0, n1);
                    OptEdge {
                        track: make_track(n1, LayerId::TOP, pair[0], pair[1], w),
                        layer_idx: 0,
                        tid: Some(tid),
                    }
                })
                .collect();

            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut dyn_idx,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
            };
            let mut stats = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);

            assert!(
                stats.spread_moves >= 2,
                "both horizontal runs around OBS1/OBS2 must spread (got {} moves)",
                stats.spread_moves
            );
            assert_eq!(ctx.dyn_idx.live_track_count(), edges.len());
            for e in &edges {
                let tid = e.tid.expect("all surviving spread edges must be live");
                let dt = ctx
                    .dyn_idx
                    .track(tid)
                    .expect("each surviving edge tid must match dyn_idx");
                assert_eq!(dt.seg, e.track.segment());
            }
            // Verify horizontal segment 1 moved south away from OBS1 (y < 12.0) and
            // horizontal segment 2 moved north away from OBS2 (y > 8.0).
            let h1 = edges
                .iter()
                .find(|e| {
                    e.track.start.y == e.track.end.y && e.track.start.x < Point::mm(10.0, 0.0).x
                })
                .expect("first horizontal run should survive");
            let h2 = edges
                .iter()
                .find(|e| {
                    e.track.start.y == e.track.end.y && e.track.end.x > Point::mm(14.0, 0.0).x
                })
                .expect("second horizontal run should survive");
            assert!(
                h1.track.start.y < Nm::from_mm(12.0),
                "first horizontal run should slide south away from OBS1, got {:?}",
                h1.track.start.y
            );
            assert!(
                h2.track.start.y > Nm::from_mm(8.0),
                "second horizontal run should slide north away from OBS2, got {:?}",
                h2.track.start.y
            );
        }

        // 4. Direct verification of `update_edge_endpoints_with_adj` exact adjacency removal
        //    at a shared vertex (and collapse-to-zero cleanup).
        {
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let p0 = Point::mm(4.0, 4.0);
            let p1 = Point::mm(8.0, 4.0);
            let p2 = Point::mm(12.0, 4.0);
            let p3 = Point::mm(8.0, 8.0);
            let t0 = dyn_idx.insert_track(Segment::new(p0, p1), w, 0, n1);
            let t1 = dyn_idx.insert_track(Segment::new(p1, p2), w, 0, n1);
            let mut edges = vec![
                OptEdge {
                    track: make_track(n1, LayerId::TOP, p0, p1, w),
                    layer_idx: 0,
                    tid: Some(t0),
                },
                OptEdge {
                    track: make_track(n1, LayerId::TOP, p1, p2, w),
                    layer_idx: 0,
                    tid: Some(t1),
                },
            ];
            let mut adj = build_adjacency(&edges);
            assert_eq!(adj[&(p1, 0)], vec![0, 1]);

            // Moving edge 0 off shared vertex `p1` must remove ONLY `0` from `adj[&(p1, 0)]`.
            update_edge_endpoints_with_adj(&mut dyn_idx, &mut adj, &mut edges, 0, p0, p3, n1);
            assert_eq!(adj[&(p1, 0)], vec![1]);
            assert_eq!(adj[&(p3, 0)], vec![0]);

            // Collapsing edge 1 to zero length must clear both endpoints from `adj`.
            update_edge_endpoints_with_adj(&mut dyn_idx, &mut adj, &mut edges, 1, p2, p2, n1);
            assert!(edges[1].tid.is_none());
            assert!(!adj.contains_key(&(p1, 0)));
            assert!(!adj.contains_key(&(p2, 0)));
        }
    }
}
