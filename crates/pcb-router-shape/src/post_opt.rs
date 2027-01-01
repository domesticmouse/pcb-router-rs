//! Post-PathFinder optimization and geometry cleanup pipeline for `pcb-router-shape`
//! (ADR-0015 / #178, #187, #418).
//!
//! Runs **once** after PathFinder terminates in a two-phase global pipeline over eligible nets
//! in deterministic ascending [`NetId`] order while skipping `RouteSeed::locked_*`, untouched
//! verbatim `seeded_geometry`, **Neckdown** stubs (`track.width != target_width`), and nets
//! with residual dynamic conflicts:
//!
//! - **Phase A (all eligible nets):**
//!   1. **Local Geometry Cleanup (always-on):** zero-length & duplicate-edge removal, exact
//!      integer collinear merge preserving anchors & width boundaries, iterative dangling-spur
//!      pruning, farthest-first 1- and 2-segment exact octilinear shortcutting along unanchored
//!      degree-2 chains (respecting ADR-0011 non-regression), and final collinear merge.
//!   2. **Via Minimization (`enable_via_minimization`, default `true`):** duplicate coaxial and
//!      dangling synthesized via removal, plus local via-pair promotion (direct 1-/2-segment
//!      octilinear shortcut or `500`-pop single-layer A\* fallback) guarded by strict monotonic
//!      ADR-0011 pour-penalty non-regression (`new_pour_pen <= old_pour_pen`), with re-cleanup
//!      on accepted promotions.
//! - **Phase B (`2` global passes across all eligible nets when `enable_trace_spreading`):**
//!   - **Trace Spreading (`enable_trace_spreading`, default `true`):** exact integer octilinear
//!     corridor centering (`new_len <= old_len`, `new_pour <= old_pour`) plus purely geometric
//!     targeted crosstalk-relief spreading and octilinear local jog insertion for `target_width`
//!     segments with close parallel non-poured foreign tracks, followed by zero-length removal
//!     and collinear merge only.
//!
//! Every mutating edit is strictly gated by exact `actual >= required` `pcb_core::distance`
//! narrowphase legality (static `AabbTree` + live [`CoarseBinGrid`]) and incrementally
//! updates [`CoarseBinGrid`].

mod cleanup;
#[cfg(test)]
mod mutation_tests;
mod spread;
#[cfg(test)]
mod tests;
mod via_min;

use std::cmp::Ordering;

use pcb_core::spatial::IndexedFilledPolygon;
#[cfg(test)]
use pcb_core::{Board, LayerId};
use pcb_core::{
    NetId, Nm, Point, RouteError, RouteObserver, Segment, Track, Via, resolve_layer_index,
    resolve_via_span_indices,
};
use rustc_hash::{FxHashMap, FxHashSet};

use self::cleanup::run_local_cleanup;
use self::spread::{TRACE_SPREAD_MAX_PASSES, run_trace_spreading_pass};
use self::via_min::run_via_minimization;
use crate::astar::{
    AstarCounters, AstarScratch, DynamicCostHook, DynamicEval, StrictDynamicEvaluator,
};
use crate::narrowphase::check_segment_static_counted;
use crate::pour_penalties::{PourCrossScratch, PourPenalties};
use crate::rails::EscapeRails;
use crate::spatial::{CoarseBinGrid, DynTrackId, DynViaId, DynamicSpatialIndex, StaticIndex};

/// Maximum A\* node pops for local via-pair promotion fallback (ADR-0015 / #178).
pub const VIA_PROMOTION_ASTAR_MAX_POPS: u64 = 500;

/// Maximum perpendicular trace-spreading slide cap (`1.0 mm` = `1_000_000 nm`, ADR-0015 / #178).
pub const TRACE_SPREAD_MAX_CAP_NM: i64 = 1_000_000;

/// Minimum trace-spreading shift magnitude required to accept a move (`10 µm` = `10_000 nm`).
pub const TRACE_SPREAD_MIN_MOVE_NM: i64 = 10_000;

/// Number of global Stage 3 trace-spreading passes run in Phase B of post-optimization.
pub const TRACE_SPREAD_GLOBAL_PASSES: usize = TRACE_SPREAD_MAX_PASSES;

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
    /// Enable Pass 3 trace spreading / corridor centering (used by single-net `optimize_net` in tests).
    #[cfg(test)]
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
    /// Optional cooperative cancellation observer.
    pub observer: Option<&'b dyn RouteObserver>,
}

impl PostOptContext<'_, '_> {
    /// Return `Err(RouteError::Cancelled)` when the observer has requested cooperative cancellation.
    #[inline]
    pub(super) fn check_cancelled(&self) -> Result<(), RouteError> {
        if self.observer.is_some_and(RouteObserver::is_cancelled) {
            return Err(RouteError::Cancelled);
        }
        Ok(())
    }

    /// Exact zero-slack legality check for a candidate track segment against BOTH static
    /// (`StaticIndex`) and dynamic (`CoarseBinGrid`) obstacles.
    fn is_segment_fully_legal(
        &mut self,
        seg: Segment,
        width: Nm,
        layer_idx: u8,
        net: NetId,
    ) -> bool {
        if seg.start == seg.end {
            return true;
        }
        if check_segment_static_counted(
            self.static_idx,
            seg,
            width,
            layer_idx,
            net,
            &mut self.counters.narrowphase,
        )
        .is_err()
        {
            return false;
        }
        let mut strict = StrictDynamicEvaluator::new(self.static_idx, self.dyn_idx);
        let ok = matches!(
            strict.eval_segment(seg, width, layer_idx, net),
            DynamicEval::Allow { .. }
        );
        *self.dyn_candidates += strict.dyn_candidates;
        *self.dyn_dist_calls += strict.dist_calls;
        ok
    }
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

fn load_bundle_edges_and_vias(
    board: &pcb_core::Board,
    bundle: &NetRouteBundle<'_>,
) -> (Vec<OptEdge>, Vec<OptVia>) {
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
    (edges, vias)
}

fn sync_bundle_edges_and_vias(
    bundle: &mut NetRouteBundle<'_>,
    edges: Vec<OptEdge>,
    vias: Vec<OptVia>,
) {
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
}

/// Phase A of global post-routing optimization: run Stage 1 (local cleanup) and toggleable
/// Stage 2 (via minimization + re-cleanup) on a single eligible net.
pub fn optimize_net_cleanup_and_vias(
    ctx: &mut PostOptContext<'_, '_>,
    bundle: &mut NetRouteBundle<'_>,
) -> Result<PostOptStats, RouteError> {
    ctx.check_cancelled()?;
    let mut stats = PostOptStats::default();
    if bundle.tracks.is_empty() && bundle.vias.is_empty() {
        return Ok(stats);
    }

    let board = ctx.static_idx.board();
    let net = bundle.net;
    let target_width = board.effective_trace_width(net);
    let (mut edges, mut vias) = load_bundle_edges_and_vias(board, bundle);

    // Stage 1: Always-on Local Geometry Cleanup.
    ctx.check_cancelled()?;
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
        ctx.check_cancelled()?;
        let changed = run_via_minimization(
            ctx,
            net,
            target_width,
            bundle.trunks,
            &mut edges,
            &mut vias,
            &mut stats,
        )?;
        if changed {
            ctx.check_cancelled()?;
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

    sync_bundle_edges_and_vias(bundle, edges, vias);
    Ok(stats)
}

/// Phase B (single global pass) of post-routing optimization: run one pass of Stage 3
/// (trace spreading / crosstalk-relief spreading & jogging) on a single eligible net.
pub fn optimize_net_spread_pass(
    ctx: &mut PostOptContext<'_, '_>,
    bundle: &mut NetRouteBundle<'_>,
) -> Result<PostOptStats, RouteError> {
    ctx.check_cancelled()?;
    let mut stats = PostOptStats::default();
    if bundle.tracks.is_empty() {
        return Ok(stats);
    }

    let board = ctx.static_idx.board();
    let net = bundle.net;
    let target_width = board.effective_trace_width(net);
    let (mut edges, vias) = load_bundle_edges_and_vias(board, bundle);

    run_trace_spreading_pass(
        ctx,
        net,
        target_width,
        bundle.trunks,
        &mut edges,
        &vias,
        &mut stats,
    );

    sync_bundle_edges_and_vias(bundle, edges, vias);
    Ok(stats)
}

/// Run the full 3-stage post-routing optimization pipeline on a single eligible net.
///
/// Preserved for single-net unit tests; full-board routing in `ShapeEngine::run_post_optimization`
/// runs Phase A ([`optimize_net_cleanup_and_vias`]) across all nets before `2` global passes of
/// Phase B ([`optimize_net_spread_pass`]).
#[cfg(test)]
pub fn optimize_net(
    ctx: &mut PostOptContext<'_, '_>,
    bundle: &mut NetRouteBundle<'_>,
) -> Result<PostOptStats, RouteError> {
    let mut stats = optimize_net_cleanup_and_vias(ctx, bundle)?;
    if ctx.cfg.enable_trace_spreading {
        for _pass in 0..TRACE_SPREAD_GLOBAL_PASSES {
            let pass_stats = optimize_net_spread_pass(ctx, bundle)?;
            stats.collinear_merges += pass_stats.collinear_merges;
            stats.spread_moves += pass_stats.spread_moves;
            if pass_stats.spread_moves == 0 {
                break;
            }
        }
    }
    Ok(stats)
}

/// Normalize a newly routed track's endpoints so `start <= end` lexicographically by `(x, y)`.
#[inline]
pub fn normalize_track_endpoints(tr: &mut Track) {
    if (tr.start.x.0, tr.start.y.0).cmp(&(tr.end.x.0, tr.end.y.0)) == Ordering::Greater {
        std::mem::swap(&mut tr.start, &mut tr.end);
    }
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
        let c = pad.copper_center();
        for (li, layer) in board.layers.iter().enumerate() {
            if pad.layers.contains(layer.id) {
                anchors.insert((c, li as u8));
                if c != pad.position {
                    anchors.insert((pad.position, li as u8));
                }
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
#[cfg(test)]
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
#[cfg(test)]
#[inline]
pub fn make_through_via(board: &Board, net: NetId, position: Point) -> Via {
    Via {
        net,
        position,
        diameter: board.effective_via_diameter(net),
        drill: board.effective_via_drill(net),
        start_layer: board.layers[0].id,
        end_layer: board.layers[board.layers.len() - 1].id,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    }
}
