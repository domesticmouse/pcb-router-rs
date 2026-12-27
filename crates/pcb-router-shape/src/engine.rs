//! Stateless `Send + Sync` [`ShapeRouter`] and per-call [`ShapeEngine`] implementing
//! single-pass Hybrid C2 continuous octilinear routing (ADR-0015 / #184).

use std::mem::size_of;
use std::time::Instant;

use pcb_core::{
    Board, DebugOverlay, LayerRole, NetId, Nm, Point, RouteError, RouteOutput, RouteSeed,
    RouteStats, Router, RoutingSolution, Segment, Track, Via,
};

use crate::astar::{
    AstarCounters, AstarEndpoint, AstarParams, AstarPath, AstarScratch, DynamicCostHook,
    DynamicEval, StrictDynamicEvaluator, run_hybrid_c2_astar,
};
use crate::escape::{PadEscape, PadEscapeSet, compute_necked_fallback, compute_pad_escapes};
use crate::inflation::octilinear_distance_nm;
use crate::rails::EscapeRails;
use crate::spatial::{CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynamicSpatialIndex, StaticIndex};

/// Configuration parameters for [`ShapeRouter`] (ADR-0015).
#[derive(Clone, Debug)]
pub struct ShapeConfig {
    /// Spatial bin pitch for [`CoarseBinGrid`] in nanometers (default `3.0 mm`).
    pub bin_size_nm: i64,
    /// Coarse open-space Steiner lattice pitch (default `2.0 mm`).
    pub steiner_pitch: Nm,
    /// Local Steiner lattice pitch within `3.0 mm` of target (default `0.5 mm`).
    pub local_steiner_pitch: Nm,
    /// Exact nm-equivalent cost of placing a **Through-Via** (default `2.25 mm`).
    pub via_cost: Nm,
    /// Exact nm-equivalent cost of changing direction (default `0.05 mm`).
    pub bend_cost: Nm,
    /// Fractional surcharge (`0.15` = +15%) for moving orthogonal to a layer's preferred
    /// direction on multi-layer boards.
    pub layer_bias_factor: f64,
    /// Heuristic inflation weight (`1.15` for weighted A\*, `1.0` for exact A\*).
    pub heuristic_weight: f64,
    /// Maximum A\* node pops per 2-pin / multi-target connection.
    pub max_pops_per_connection: u64,
    /// Maximum continuous length of a pad-entry **Neckdown** stub (default `2.0 mm`).
    pub max_neckdown_length: Nm,
    /// Emit debug overlay primitives in `RouteOutput::debug`.
    pub emit_debug_overlay: bool,
}

impl Default for ShapeConfig {
    fn default() -> Self {
        Self {
            bin_size_nm: DEFAULT_BIN_SIZE_NM,
            steiner_pitch: Nm::from_mm(2.0),
            local_steiner_pitch: Nm::from_um(500),
            via_cost: Nm::from_um(2250),
            bend_cost: Nm::from_um(50),
            layer_bias_factor: 0.15,
            heuristic_weight: 1.15,
            max_pops_per_connection: 50_000,
            max_neckdown_length: Nm::from_mm(2.0),
            emit_debug_overlay: true,
        }
    }
}

/// Alias for [`ShapeConfig`] matching [`ShapeRouter`] naming.
pub type ShapeRouterConfig = ShapeConfig;

/// Stateless, deterministic, `Send + Sync` Hybrid C2 shape-based PCB router
/// (registered as `"shape-pathfinder"`, ADR-0015).
#[derive(Clone, Debug, Default)]
pub struct ShapeRouter {
    /// Routing cost weights, Steiner pitches, and **Neckdown** limits.
    pub config: ShapeConfig,
}

impl ShapeRouter {
    /// Create a new [`ShapeRouter`] with default [`ShapeConfig`].
    pub fn new() -> Self {
        Self::default()
    }

    /// Create a new [`ShapeRouter`] with the supplied [`ShapeConfig`].
    pub fn with_config(config: ShapeConfig) -> Self {
        Self { config }
    }
}

impl Router for ShapeRouter {
    fn name(&self) -> &str {
        "shape-pathfinder"
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        let start = Instant::now();
        board.validate()?;

        let mut engine = ShapeEngine::new(board, &self.config, &RouteSeed::default())?;
        let solution = engine.run_single_pass();
        let peak_heap = engine.peak_heap_bytes();
        let c = engine.counters;

        let (elapsed_ms, ns_per_pop) = route_timing_metrics(start.elapsed(), c.pops);

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms,
                iterations: 1,
                estimated_heap_bytes: Some(peak_heap as u64),
                notes: vec![format!(
                    "pops={} pushes={} dist_calls={} dyn_cands={} ns/pop={:.0} peak_heap={}B",
                    c.pops,
                    c.pushes,
                    c.narrowphase.dist_calls + engine.dyn_dist_calls,
                    engine.dyn_candidates,
                    ns_per_pop,
                    peak_heap,
                )],
            },
            debug: DebugOverlay::default(),
        })
    }
}

struct ShapeEngine<'a> {
    board: &'a Board,
    config: &'a ShapeConfig,
    static_idx: StaticIndex<'a>,
    dyn_idx: CoarseBinGrid,
    rails: EscapeRails,
    scratch: AstarScratch,
    routable_layers: Vec<u8>,
    power_layer_mask: Vec<bool>,
    counters: AstarCounters,
    dyn_candidates: u64,
    dyn_dist_calls: u64,
    peak_heap_bytes: usize,
}

impl<'a> ShapeEngine<'a> {
    fn new(
        board: &'a Board,
        config: &'a ShapeConfig,
        seed: &RouteSeed,
    ) -> Result<Self, RouteError> {
        let static_idx = StaticIndex::build(board, seed)?;
        let dyn_idx = CoarseBinGrid::new(board.outline, board.layers.len(), config.bin_size_nm);
        let rails = EscapeRails::build(board);
        let scratch = AstarScratch::new();

        let mut routable_layers = Vec::with_capacity(board.layers.len());
        let mut power_layer_mask = vec![false; board.layers.len()];
        for (li, layer) in board.layers.iter().enumerate() {
            match layer.role {
                LayerRole::Jumper => {}
                LayerRole::Power => {
                    power_layer_mask[li] = true;
                    if seed.allow_power_layer_tracks {
                        routable_layers.push(li as u8);
                    }
                }
                LayerRole::Signal | LayerRole::Mixed => {
                    routable_layers.push(li as u8);
                }
            }
        }

        let mut engine = Self {
            board,
            config,
            static_idx,
            dyn_idx,
            rails,
            scratch,
            routable_layers,
            power_layer_mask,
            counters: AstarCounters::default(),
            dyn_candidates: 0,
            dyn_dist_calls: 0,
            peak_heap_bytes: 0,
        };
        engine.sample_heap(0);
        Ok(engine)
    }

    fn sample_heap(&mut self, extra_route_bytes: usize) {
        let bytes = self.static_idx.heap_bytes()
            + self.dyn_idx.heap_bytes()
            + self.rails.heap_bytes()
            + self.scratch.heap_bytes()
            + extra_route_bytes;
        self.peak_heap_bytes = self.peak_heap_bytes.max(bytes);
    }

    const fn peak_heap_bytes(&self) -> usize {
        self.peak_heap_bytes
    }

    fn astar_params(&self) -> AstarParams {
        AstarParams {
            steiner_pitch_nm: self.config.steiner_pitch.0.max(100_000),
            local_steiner_pitch_nm: self.config.local_steiner_pitch.0.max(50_000),
            via_cost_nm: self.config.via_cost.0.max(0) as u64,
            bend_cost_nm: self.config.bend_cost.0.max(0) as u64,
            layer_bias_factor: self.config.layer_bias_factor.max(0.0),
            heuristic_weight: self.config.heuristic_weight.max(1.0),
            max_pops: self.config.max_pops_per_connection.max(1),
        }
    }

    fn run_single_pass(&mut self) -> RoutingSolution {
        if self.routable_layers.is_empty() {
            return RoutingSolution::new();
        }

        let net_order = ordered_routable_nets(self.board);
        let mut tracks: Vec<Track> = Vec::new();
        let mut vias: Vec<Via> = Vec::new();

        for net in net_order {
            self.route_net_single_pass(net, &mut tracks, &mut vias);
            let route_bytes = route_storage_bytes(tracks.capacity(), vias.capacity());
            self.sample_heap(route_bytes);
        }

        canonicalize_solution(&mut tracks, &mut vias);
        RoutingSolution {
            tracks,
            vias,
            zones: Vec::new(),
        }
    }

    fn route_net_single_pass(&mut self, net: NetId, tracks: &mut Vec<Track>, vias: &mut Vec<Via>) {
        let pad_indices = build_net_prim_order(self.board, net);
        if pad_indices.len() < 2 {
            return;
        }

        let active_w = self.board.effective_trace_width(net);
        let via_diam = self.board.rules.via_diameter;
        let via_drill = self.board.rules.via_drill;
        let top_layer = self.board.layers[0].id;
        let bottom_layer = self.board.layers[self.board.layers.len() - 1].id;
        let last_layer_idx = (self.board.layers.len() - 1) as u8;

        // Precompute cross-layer width-first escapes for every pad of this net.
        let mut pad_escapes: Vec<PadEscapeSet> = Vec::with_capacity(pad_indices.len());
        for &pi in &pad_indices {
            let esc = compute_pad_escapes(
                &self.static_idx,
                &self.board.pads[pi],
                net,
                &self.routable_layers,
                self.config.max_neckdown_length,
                &mut self.counters.narrowphase,
            );
            pad_escapes.push(esc);
        }

        // Track full-width vertices belonging to the already-routed tree of `net`.
        let mut tree_vertices: Vec<(Point, u8)> = Vec::new();

        // First connection: pad_indices[0] -> pad_indices[1].
        let (first_slice, rest_slice) = pad_escapes.split_at_mut(1);
        let first_ok = self.connect_two_pad_escapes(
            net,
            active_w,
            pad_indices[0],
            &mut first_slice[0],
            pad_indices[1],
            &mut rest_slice[0],
            &mut tree_vertices,
            tracks,
            vias,
            via_diam,
            via_drill,
            top_layer,
            bottom_layer,
            last_layer_idx,
        );

        if !first_ok {
            // Even if the first pair failed, seed tree_vertices with pad 0's handoffs so
            // subsequent pins on a multi-pin net still attempt to connect.
            for e in pad_escapes[0]
                .full_width
                .iter()
                .chain(pad_escapes[0].necked.iter())
            {
                tree_vertices.push((e.handoff, e.layer_idx));
            }
        }

        // Remaining pins in Prim order: connect each pad to the growing net tree.
        for idx in 2..pad_indices.len() {
            let pi = pad_indices[idx];
            self.connect_pad_to_tree(
                net,
                active_w,
                pi,
                &mut pad_escapes[idx],
                &mut tree_vertices,
                tracks,
                vias,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
        }
    }

    #[expect(clippy::too_many_arguments)]
    fn connect_two_pad_escapes(
        &mut self,
        net: NetId,
        active_w: Nm,
        src_pad_idx: usize,
        src_set: &mut PadEscapeSet,
        dst_pad_idx: usize,
        dst_set: &mut PadEscapeSet,
        tree_vertices: &mut Vec<(Point, u8)>,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
    ) -> bool {
        // Cross-layer width-first priority: try full-width escapes on both pads first.
        let src_eps = escapes_to_endpoints(&src_set.full_width);
        let dst_eps = escapes_to_endpoints(&dst_set.full_width);
        if let Ok(path) = self.run_astar_strict(net, active_w, &src_eps, &dst_eps) {
            self.commit_path(
                net,
                active_w,
                &path,
                &src_set.full_width[path.source_tag],
                Some(&dst_set.full_width[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return true;
        }

        // Lazy fallback: ensure necked escapes are populated for both pads if needed.
        self.ensure_necked_fallback(src_pad_idx, net, src_set);
        self.ensure_necked_fallback(dst_pad_idx, net, dst_set);

        let src_all = self.filter_dynamically_clear_escapes(net, src_set);
        let dst_all = self.filter_dynamically_clear_escapes(net, dst_set);
        let src_eps = escapes_to_endpoints(&src_all);
        let dst_eps = escapes_to_endpoints(&dst_all);

        if let Ok(path) = self.run_astar_strict(net, active_w, &src_eps, &dst_eps) {
            self.commit_path(
                net,
                active_w,
                &path,
                &src_all[path.source_tag],
                Some(&dst_all[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return true;
        }
        false
    }

    #[expect(clippy::too_many_arguments)]
    fn connect_pad_to_tree(
        &mut self,
        net: NetId,
        active_w: Nm,
        pad_idx: usize,
        pad_set: &mut PadEscapeSet,
        tree_vertices: &mut Vec<(Point, u8)>,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
    ) -> bool {
        if tree_vertices.is_empty() {
            return false;
        }
        let target_eps: Vec<AstarEndpoint> = tree_vertices
            .iter()
            .enumerate()
            .map(|(i, &(pos, layer_idx))| AstarEndpoint {
                pos,
                layer_idx,
                tag: i,
            })
            .collect();

        // Try full-width escapes first.
        let src_eps = escapes_to_endpoints(&pad_set.full_width);
        if let Ok(path) = self.run_astar_strict(net, active_w, &src_eps, &target_eps) {
            self.commit_path(
                net,
                active_w,
                &path,
                &pad_set.full_width[path.source_tag],
                None,
                tree_vertices,
                tracks,
                vias,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return true;
        }

        // Lazy fallback to necked escapes.
        self.ensure_necked_fallback(pad_idx, net, pad_set);
        let src_all = self.filter_dynamically_clear_escapes(net, pad_set);
        let src_eps = escapes_to_endpoints(&src_all);
        if let Ok(path) = self.run_astar_strict(net, active_w, &src_eps, &target_eps) {
            self.commit_path(
                net,
                active_w,
                &path,
                &src_all[path.source_tag],
                None,
                tree_vertices,
                tracks,
                vias,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return true;
        }
        false
    }

    fn ensure_necked_fallback(&mut self, pad_idx: usize, net: NetId, set: &mut PadEscapeSet) {
        if set.necked.is_empty() {
            set.necked = compute_necked_fallback(
                &self.static_idx,
                &self.board.pads[pad_idx],
                net,
                &self.routable_layers,
                self.config.max_neckdown_length,
                &mut self.counters.narrowphase,
            );
        }
    }

    fn filter_dynamically_clear_escapes(
        &mut self,
        net: NetId,
        set: &PadEscapeSet,
    ) -> Vec<PadEscape> {
        let mut evaluator = StrictDynamicEvaluator::new(&self.static_idx, &mut self.dyn_idx);
        let mut out = Vec::new();
        for esc in set.full_width.iter().chain(set.necked.iter()) {
            let all_clear = esc.stubs.iter().all(|&(seg, w)| {
                matches!(
                    evaluator.eval_segment(seg, w, esc.layer_idx, net),
                    DynamicEval::Allow { .. }
                )
            });
            if all_clear {
                out.push(esc.clone());
            }
        }
        self.dyn_candidates += evaluator.dyn_candidates;
        self.dyn_dist_calls += evaluator.dist_calls;
        out
    }

    fn run_astar_strict(
        &mut self,
        net: NetId,
        active_w: Nm,
        sources: &[AstarEndpoint],
        targets: &[AstarEndpoint],
    ) -> Result<AstarPath, crate::astar::AstarFailReason> {
        let params = self.astar_params();
        let mut evaluator = StrictDynamicEvaluator::new(&self.static_idx, &mut self.dyn_idx);
        let res = run_hybrid_c2_astar(
            &self.static_idx,
            &self.rails,
            &mut self.scratch,
            &mut evaluator,
            net,
            active_w,
            &self.routable_layers,
            &self.power_layer_mask,
            sources,
            targets,
            &params,
            &mut self.counters,
        );
        self.dyn_candidates += evaluator.dyn_candidates;
        self.dyn_dist_calls += evaluator.dist_calls;
        res
    }

    #[expect(clippy::too_many_arguments)]
    fn commit_path(
        &mut self,
        net: NetId,
        active_w: Nm,
        path: &AstarPath,
        src_escape: &PadEscape,
        dst_escape: Option<&PadEscape>,
        tree_vertices: &mut Vec<(Point, u8)>,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
    ) {
        // 1. Source neckdown stubs (indexed at actual stub width).
        for &(seg, w) in &src_escape.stubs {
            if seg.start != seg.end {
                self.dyn_idx.insert_track(seg, w, src_escape.layer_idx, net);
                tracks.push(Track {
                    net,
                    layer: self.board.layers[src_escape.layer_idx as usize].id,
                    start: seg.start,
                    end: seg.end,
                    width: w,
                });
            }
        }

        // 2. Main full-width trunk segments from A* chain.
        for &(pos, li) in &path.chain {
            if !tree_vertices.contains(&(pos, li)) {
                tree_vertices.push((pos, li));
            }
        }
        for pair in path.chain.windows(2) {
            let (p0, l0) = pair[0];
            let (p1, l1) = pair[1];
            if l0 == l1 && p0 != p1 {
                let seg = Segment::new(p0, p1);
                self.dyn_idx.insert_track(seg, active_w, l0, net);
                tracks.push(Track {
                    net,
                    layer: self.board.layers[l0 as usize].id,
                    start: p0,
                    end: p1,
                    width: active_w,
                });
            }
        }

        // 3. Synthesized Through-Vias.
        for &vp in &path.vias {
            self.dyn_idx
                .insert_via(vp, via_diam, via_drill, 0, last_layer_idx, net);
            vias.push(Via {
                net,
                position: vp,
                diameter: via_diam,
                drill: via_drill,
                start_layer: top_layer,
                end_layer: bottom_layer,
            });
        }

        // 4. Destination neckdown stubs (reversed toward destination pad).
        if let Some(de) = dst_escape {
            for &(seg, w) in de.stubs.iter().rev() {
                if seg.start != seg.end {
                    let rev = Segment::new(seg.end, seg.start);
                    self.dyn_idx.insert_track(rev, w, de.layer_idx, net);
                    tracks.push(Track {
                        net,
                        layer: self.board.layers[de.layer_idx as usize].id,
                        start: rev.start,
                        end: rev.end,
                        width: w,
                    });
                }
            }
        }
    }
}

fn route_timing_metrics(elapsed: std::time::Duration, pops: u64) -> (f64, f64) {
    let elapsed_ms = elapsed.as_secs_f64() * 1000.0;
    let ns_per_pop = if pops > 0 {
        (elapsed.as_nanos() as f64) / (pops as f64)
    } else {
        0.0
    };
    (elapsed_ms, ns_per_pop)
}

const fn route_storage_bytes(track_cap: usize, via_cap: usize) -> usize {
    track_cap * size_of::<Track>() + via_cap * size_of::<Via>()
}

fn escapes_to_endpoints(escapes: &[PadEscape]) -> Vec<AstarEndpoint> {
    escapes
        .iter()
        .enumerate()
        .map(|(i, e)| AstarEndpoint {
            pos: e.handoff,
            layer_idx: e.layer_idx,
            tag: i,
        })
        .collect()
}

/// Return routable nets (`>= 2` pads) ordered deterministically by ascending pad bounding-box
/// perimeter, tie-breaking by ascending [`NetId`] (ADR-0015).
fn ordered_routable_nets(board: &Board) -> Vec<NetId> {
    let mut ranked: Vec<(i128, NetId)> = Vec::new();
    for net in &board.nets {
        let mut min_x = i64::MAX;
        let mut max_x = i64::MIN;
        let mut min_y = i64::MAX;
        let mut max_y = i64::MIN;
        let mut count = 0usize;
        for pad in board.pads_on_net(net.id) {
            min_x = min_x.min(pad.position.x.0);
            max_x = max_x.max(pad.position.x.0);
            min_y = min_y.min(pad.position.y.0);
            max_y = max_y.max(pad.position.y.0);
            count += 1;
        }
        if count >= 2 {
            let half_perim = (max_x as i128 - min_x as i128) + (max_y as i128 - min_y as i128);
            ranked.push((half_perim, net.id));
        }
    }
    ranked.sort_unstable_by_key(|&(half_perim, id)| (half_perim, id));
    ranked.into_iter().map(|(_, id)| id).collect()
}

/// Order the pads of `net` in deterministic Prim MST visitation order (starting from the
/// first pad index on `net`, tie-breaking by ascending pad index).
fn build_net_prim_order(board: &Board, net: NetId) -> Vec<usize> {
    let pads: Vec<usize> = board
        .pads
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net == Some(net))
        .map(|(i, _)| i)
        .collect();
    if pads.len() <= 2 {
        return pads;
    }

    let n = pads.len();
    let mut in_tree = vec![false; n];
    let mut order = Vec::with_capacity(n);
    in_tree[0] = true;
    order.push(pads[0]);

    for _ in 1..n {
        let mut best_d = f64::INFINITY;
        let mut best_j = 0usize;
        for i in 0..n {
            if !in_tree[i] {
                continue;
            }
            let pi = board.pads[pads[i]].position;
            for j in 0..n {
                if in_tree[j] {
                    continue;
                }
                let pj = board.pads[pads[j]].position;
                let d = octilinear_distance_nm(pi, pj);
                if d < best_d {
                    best_d = d;
                    best_j = j;
                }
            }
        }
        in_tree[best_j] = true;
        order.push(pads[best_j]);
    }
    order
}

/// Canonically sort and deduplicate emitted tracks and vias for 100% deterministic output.
fn canonicalize_solution(tracks: &mut Vec<Track>, vias: &mut Vec<Via>) {
    tracks.retain(|t| t.start != t.end);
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

    vias.sort_unstable_by_key(|v| {
        (
            v.net,
            v.position.x.0,
            v.position.y.0,
            v.diameter.0,
            v.drill.0,
            v.start_layer,
            v.end_layer,
        )
    });
    vias.dedup();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn shape_router_is_stateless_send_sync_and_named() {
        assert_send_sync::<ShapeRouter>();
        assert_send_sync::<ShapeConfig>();
        let router = ShapeRouter::new();
        assert_eq!(router.name(), "shape-pathfinder");

        let cfg = ShapeRouterConfig {
            max_pops_per_connection: 10_000,
            ..Default::default()
        };
        let router2 = ShapeRouter::with_config(cfg);
        assert_eq!(router2.config.max_pops_per_connection, 10_000);
    }

    #[test]
    fn route_timing_metrics_computes_elapsed_ms_and_ns_per_pop() {
        let dur = std::time::Duration::from_millis(5);
        let (elapsed_ms, ns_per_pop) = route_timing_metrics(dur, 10);
        assert!((elapsed_ms - 5.0).abs() < 1e-9);
        assert!((ns_per_pop - 500_000.0).abs() < 1e-6);

        let (elapsed_ms_zero, ns_per_pop_zero) = route_timing_metrics(dur, 0);
        assert!((elapsed_ms_zero - 5.0).abs() < 1e-9);
        assert_eq!(ns_per_pop_zero, 0.0);
    }

    #[test]
    fn route_storage_bytes_sums_track_and_via_capacities() {
        let expected = 3 * size_of::<Track>() + 5 * size_of::<Via>();
        assert_eq!(route_storage_bytes(3, 5), expected);
    }

    #[test]
    fn sample_heap_and_peak_heap_bytes_sum_all_components() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("heap_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(3.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "U1.2",
            Point::mm(15.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        let cfg = ShapeConfig::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &RouteSeed::default()).unwrap();
        let sol = engine.run_single_pass();
        assert!(!sol.tracks.is_empty());

        // Ensure every summand is > 1 so + -> - and + -> * are distinguishable.
        assert!(engine.static_idx.heap_bytes() > 1);
        assert!(engine.dyn_idx.heap_bytes() > 1);
        assert!(engine.rails.heap_bytes() > 1);
        assert!(engine.scratch.heap_bytes() > 1);

        engine.peak_heap_bytes = 0;
        let extra = 1234;
        engine.sample_heap(extra);
        let expected = engine.static_idx.heap_bytes()
            + engine.dyn_idx.heap_bytes()
            + engine.rails.heap_bytes()
            + engine.scratch.heap_bytes()
            + extra;
        assert_eq!(engine.peak_heap_bytes(), expected);
    }

    #[test]
    fn ordered_routable_nets_sorts_by_ascending_half_perimeter_and_net_id() {
        use pcb_core::{LayerId, Rect};

        let mut b = Board::builder("order_test", Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        let n_f = b.add_net("F"); // dx=1, dy=7 -> sum=8, prod=7
        let n_e = b.add_net("E"); // dx=3, dy=3 -> sum=6, prod=9
        let n_d = b.add_net("D"); // (0,0)-(0,5) -> dx=0, dy=5 -> sum=5
        let n_c = b.add_net("C"); // (10,10)-(10,14) -> dx=0, dy=4 -> sum=4
        let n_b = b.add_net("B"); // (0,0)-(3,0) -> dx=3, dy=0 -> sum=3
        let n_a = b.add_net("A"); // (10,10)-(12,10) -> dx=2, dy=0 -> sum=2

        let mut add_pair = |net: NetId, p0: Point, p1: Point| {
            b.add_smd_rect_pad(
                "P0",
                p0,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(net),
            );
            b.add_smd_rect_pad(
                "P1",
                p1,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(net),
            );
        };
        add_pair(n_f, Point::mm(0.0, 0.0), Point::mm(1.0, 7.0));
        add_pair(n_e, Point::mm(0.0, 0.0), Point::mm(3.0, 3.0));
        add_pair(n_d, Point::mm(0.0, 0.0), Point::mm(0.0, 5.0));
        add_pair(n_c, Point::mm(10.0, 10.0), Point::mm(10.0, 14.0));
        add_pair(n_b, Point::mm(0.0, 0.0), Point::mm(3.0, 0.0));
        add_pair(n_a, Point::mm(10.0, 10.0), Point::mm(12.0, 10.0));

        let board = b.build();
        assert_eq!(
            ordered_routable_nets(&board),
            vec![n_a, n_b, n_c, n_d, n_e, n_f]
        );
    }

    #[test]
    fn build_net_prim_order_uses_octilinear_mst_and_ascending_tie_break() {
        use pcb_core::{LayerId, Rect};

        // Case 1: 4 pads where pad 2 is closest to pad 0, then pad 1, then pad 3.
        let mut b = Board::builder("prim_order", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let n1 = b.add_net("N1");
        for (name, pt) in [
            ("P0", Point::mm(0.0, 0.0)),
            ("P1", Point::mm(10.0, 0.0)),
            ("P2", Point::mm(1.0, 0.0)),
            ("P3", Point::mm(10.5, 0.0)),
        ] {
            b.add_smd_rect_pad(
                name,
                pt,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(n1),
            );
        }
        let board = b.build();
        assert_eq!(build_net_prim_order(&board, n1), vec![0, 2, 1, 3]);

        // Case 2: exact tie between pad 1 and pad 2 from pad 0 must tie-break by ascending index.
        let mut b2 = Board::builder("prim_tie", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let n2 = b2.add_net("N2");
        for (name, pt) in [
            ("P0", Point::mm(10.0, 10.0)),
            ("P1", Point::mm(15.0, 10.0)),
            ("P2", Point::mm(5.0, 10.0)),
        ] {
            b2.add_smd_rect_pad(
                name,
                pt,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(n2),
            );
        }
        let board2 = b2.build();
        assert_eq!(build_net_prim_order(&board2, n2), vec![0, 1, 2]);
    }

    #[test]
    fn canonicalize_solution_drops_zero_length_tracks_and_sorts_dedups() {
        use pcb_core::LayerId;

        let n1 = NetId(1);
        let t_a = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(1.0, 1.0),
            end: Point::mm(2.0, 1.0),
            width: Nm::from_um(200),
        };
        let t_b = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(3.0, 1.0),
            end: Point::mm(4.0, 1.0),
            width: Nm::from_um(200),
        };
        let t_zero = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(5.0, 5.0),
            end: Point::mm(5.0, 5.0),
            width: Nm::from_um(200),
        };
        let v_a = Via {
            net: n1,
            position: Point::mm(2.0, 2.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        let v_b = Via {
            net: n1,
            position: Point::mm(4.0, 2.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };

        let mut tracks = vec![t_b.clone(), t_zero, t_a.clone(), t_a.clone()];
        let mut vias = vec![v_b.clone(), v_a.clone(), v_a.clone()];
        canonicalize_solution(&mut tracks, &mut vias);
        assert_eq!(tracks, vec![t_a, t_b]);
        assert_eq!(vias, vec![v_a, v_b]);
    }

    #[test]
    fn commit_path_emits_stubs_and_skips_degenerate_segments() {
        use pcb_core::{LayerId, Rect};

        let mut b = Board::builder("commit_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        let board = b.build();
        let cfg = ShapeConfig::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &RouteSeed::default()).unwrap();

        let p0 = Point::mm(2.0, 5.0);
        let p1 = Point::mm(3.0, 5.0);
        let p2 = Point::mm(10.0, 5.0);
        let p3 = Point::mm(11.0, 5.0);
        let stub_w = Nm::from_um(150);
        let active_w = Nm::from_um(250);

        let src_esc = PadEscape {
            layer_idx: 0,
            handoff: p1,
            stubs: vec![
                (Segment::new(p0, p0), stub_w),
                (Segment::new(p0, p1), stub_w),
            ],
        };
        let dst_esc = PadEscape {
            layer_idx: 0,
            handoff: p2,
            stubs: vec![
                (Segment::new(p3, p3), stub_w),
                (Segment::new(p3, p2), stub_w),
            ],
        };
        // Include a duplicate same-layer point (p1, 0), (p1, 0) to verify `l0 == l1 && p0 != p1`.
        let path = AstarPath {
            chain: vec![(p1, 0), (p1, 0), (p2, 0)],
            source_tag: 0,
            target_tag: 0,
            vias: Vec::new(),
            total_cost_nm: 7_000_000,
        };

        let mut tree_vertices = Vec::new();
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        engine.commit_path(
            n1,
            active_w,
            &path,
            &src_esc,
            Some(&dst_esc),
            &mut tree_vertices,
            &mut tracks,
            &mut vias,
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId::TOP,
            LayerId::BOTTOM,
            1,
        );

        // Exactly 3 non-degenerate tracks: src stub, trunk, reversed dst stub.
        assert_eq!(tracks.len(), 3);
        assert!(tracks.iter().all(|t| t.start != t.end));
        assert_eq!(tracks[0].start, p0);
        assert_eq!(tracks[0].end, p1);
        assert_eq!(tracks[0].width, stub_w);
        assert_eq!(tracks[1].start, p1);
        assert_eq!(tracks[1].end, p2);
        assert_eq!(tracks[1].width, active_w);
        assert_eq!(tracks[2].start, p2);
        assert_eq!(tracks[2].end, p3);
        assert_eq!(tracks[2].width, stub_w);
    }

    #[test]
    fn dynamic_telemetry_accumulates_in_filter_and_astar() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("dyn_tel", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_rect_pad(
            "A1",
            Point::mm(4.0, 3.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "A2",
            Point::mm(16.0, 3.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "B1",
            Point::mm(4.0, 4.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_rect_pad(
            "B2",
            Point::mm(16.0, 4.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();
        let cfg = ShapeConfig::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &RouteSeed::default()).unwrap();

        // Insert a dynamic track on N1 close enough to enter N2's broadphase query bbox
        // while still leaving legal clearance at y = 4.0 mm.
        engine.dyn_idx.insert_track(
            Segment::new(Point::mm(4.0, 3.65), Point::mm(16.0, 3.65)),
            Nm::from_um(200),
            0,
            n1,
        );
        let src = [AstarEndpoint {
            pos: Point::mm(4.0, 4.0),
            layer_idx: 0,
            tag: 0,
        }];
        let dst = [AstarEndpoint {
            pos: Point::mm(16.0, 4.0),
            layer_idx: 0,
            tag: 0,
        }];
        assert!(
            engine
                .run_astar_strict(n2, Nm::from_um(200), &src, &dst)
                .is_ok()
        );
        assert!(engine.dyn_candidates > 0);
        assert!(engine.dyn_dist_calls > 0);

        // Reset counters and verify filter_dynamically_clear_escapes also accumulates telemetry.
        engine.dyn_candidates = 0;
        engine.dyn_dist_calls = 0;
        let esc_set = PadEscapeSet {
            full_width: Vec::new(),
            necked: vec![PadEscape {
                layer_idx: 0,
                handoff: Point::mm(6.0, 4.0),
                stubs: vec![(
                    Segment::new(Point::mm(4.0, 4.0), Point::mm(6.0, 4.0)),
                    Nm::from_um(150),
                )],
            }],
        };
        let clear = engine.filter_dynamically_clear_escapes(n2, &esc_set);
        assert_eq!(clear.len(), 1);
        assert!(engine.dyn_candidates > 0);
        assert!(engine.dyn_dist_calls > 0);
    }

    #[test]
    fn ensure_necked_fallback_populates_necked_escapes() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("neck_fb", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_um(600)), None);
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_um(300),
            Nm::from_um(600),
            LayerId::TOP,
            Some(n_pwr),
        );
        let board = b.build();
        let cfg = ShapeConfig::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &RouteSeed::default()).unwrap();
        let mut set = PadEscapeSet::default();
        engine.ensure_necked_fallback(0, n_pwr, &mut set);
        assert!(!set.necked.is_empty());
    }

    #[test]
    fn route_net_single_pass_seeds_pad_zero_when_first_pair_fails() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("seed_pad0", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        // Pad 0 in open space; pad 1 closer to pad 0 (4.9 mm) but inside edge_clearance so
        // pad 0 -> pad 1 fails; pad 2 farther (10 mm) in open space should still connect to pad 0.
        b.add_smd_rect_pad(
            "P0",
            Point::mm(5.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "P1",
            Point::mm(5.0, 0.1),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "P2",
            Point::mm(15.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        let router = ShapeRouter::with_config(ShapeConfig {
            max_neckdown_length: Nm::ZERO,
            ..Default::default()
        });
        let out = router.route(&board).unwrap();
        assert!(
            !out.solution.tracks.is_empty(),
            "pad 2 should still connect to pad 0 even when pad 0 -> pad 1 fails"
        );
    }
}
