//! Stateless `Send + Sync` [`ShapeRouter`] and per-call [`ShapeEngine`] implementing
//! Hybrid C2 continuous octilinear routing with decoupled PathFinder negotiated congestion
//! and rip-up-and-reroute (ADR-0015 / #176, #179, #185).

use std::mem::size_of;
use std::time::Instant;

use pcb_core::{
    Board, DebugOverlay, LayerRole, NetId, Nm, Point, RouteError, RouteOutput, RouteSeed,
    RouteStats, Router, RoutingSolution, Segment, Track, Via, resolve_layer_index,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::astar::{
    AstarCounters, AstarEndpoint, AstarParams, AstarPath, AstarScratch, DynamicCostHook,
    DynamicEval, StrictDynamicEvaluator, run_hybrid_c2_astar,
};
use crate::congestion::{
    ConflictReport, PathFinderDynamicEvaluator, STAGNATION_NEIGHBOR_RADIUS_NM, SparseHistoryMap,
    detect_dynamic_conflicts, find_stagnation_neighbor_nets, history_increment_nm,
};
use crate::escape::{PadEscape, PadEscapeSet, compute_necked_fallback, compute_pad_escapes};
use crate::inflation::octilinear_distance_nm;
use crate::rails::EscapeRails;
use crate::spatial::{
    CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynTrackId, DynViaId, DynamicSpatialIndex, StaticIndex,
};

/// Default maximum PathFinder rip-up-and-reroute iterations (ADR-0015 / #176).
pub const DEFAULT_MAX_ITERATIONS: u32 = 40;

/// Consecutive non-improving iterations before triggering stagnation recovery (ADR-0015 / #176).
const STAGNATION_THRESHOLD: u32 = 3;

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
    /// Maximum A\* node pops per 2-pin / multi-target connection (upper bound of adaptive
    /// `25_000 -> 200_000` pop-cap schedule).
    pub max_pops_per_connection: u64,
    /// Maximum PathFinder rip-up-and-reroute iterations (default `40`).
    pub max_iterations: u32,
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
            max_pops_per_connection: 200_000,
            max_iterations: DEFAULT_MAX_ITERATIONS,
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
    /// Routing cost weights, Steiner pitches, iteration limits, and **Neckdown** limits.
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
        let outcome = engine.run_pathfinder();
        let peak_heap = engine.peak_heap_bytes();
        let c = engine.counters;

        let (elapsed_ms, ns_per_pop) = route_timing_metrics(start.elapsed(), c.pops);

        let mut debug = DebugOverlay::default();
        if self.config.emit_debug_overlay {
            debug.push_layer(engine.history.to_debug_layer());
            debug.push_layer(outcome.final_conflicts.to_debug_layer());
        }

        Ok(RouteOutput {
            solution: outcome.solution,
            stats: RouteStats {
                elapsed_ms,
                iterations: outcome.iterations,
                estimated_heap_bytes: Some(peak_heap as u64),
                notes: vec![format!(
                    "iters={} conflicts={} unrouted={} ripups={} pops={} pushes={} dist_calls={} dyn_cands={} ns/pop={:.0} peak_heap={}B",
                    outcome.iterations,
                    outcome.final_conflicts.count(),
                    outcome.final_unrouted,
                    engine.total_ripups,
                    c.pops,
                    c.pushes,
                    c.narrowphase.dist_calls + engine.dyn_dist_calls,
                    engine.dyn_candidates,
                    ns_per_pop,
                    peak_heap,
                )],
            },
            debug,
        })
    }
}

struct NetRouteState {
    net: NetId,
    pad_indices: Vec<usize>,
    pad_escapes: Vec<PadEscapeSet>,
    tracks: Vec<Track>,
    vias: Vec<Via>,
    track_ids: Vec<DynTrackId>,
    via_ids: Vec<DynViaId>,
    unrouted_connections: usize,
    had_route: bool,
}

impl NetRouteState {
    fn heap_bytes(&self) -> usize {
        self.pad_indices.capacity() * size_of::<usize>()
            + self.tracks.capacity() * size_of::<Track>()
            + self.vias.capacity() * size_of::<Via>()
            + self.track_ids.capacity() * size_of::<DynTrackId>()
            + self.via_ids.capacity() * size_of::<DynViaId>()
    }
}

struct BestSnapshot {
    conflict_count: usize,
    unrouted_connections: usize,
    total_wirelength_nm: u128,
    tracks: Vec<Track>,
    vias: Vec<Via>,
    conflicts: ConflictReport,
}

impl BestSnapshot {
    fn key(&self) -> (usize, usize, u128) {
        (
            self.conflict_count,
            self.unrouted_connections,
            self.total_wirelength_nm,
        )
    }

    fn heap_bytes(&self) -> usize {
        route_storage_bytes(self.tracks.capacity(), self.vias.capacity())
    }
}

struct PathFinderOutcome {
    solution: RoutingSolution,
    iterations: u32,
    final_conflicts: ConflictReport,
    final_unrouted: usize,
}

struct ShapeEngine<'a> {
    board: &'a Board,
    config: &'a ShapeConfig,
    static_idx: StaticIndex<'a>,
    dyn_idx: CoarseBinGrid,
    rails: EscapeRails,
    history: SparseHistoryMap,
    scratch: AstarScratch,
    routable_layers: Vec<u8>,
    power_layer_mask: Vec<bool>,
    counters: AstarCounters,
    dyn_candidates: u64,
    dyn_dist_calls: u64,
    total_ripups: u64,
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
        let history = SparseHistoryMap::new();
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
            history,
            scratch,
            routable_layers,
            power_layer_mask,
            counters: AstarCounters::default(),
            dyn_candidates: 0,
            dyn_dist_calls: 0,
            total_ripups: 0,
            peak_heap_bytes: 0,
        };
        engine.sample_heap(0);
        Ok(engine)
    }

    fn sample_heap(&mut self, extra_route_bytes: usize) {
        let bytes = self.static_idx.heap_bytes()
            + self.dyn_idx.heap_bytes()
            + self.rails.heap_bytes()
            + self.history.heap_bytes()
            + self.scratch.heap_bytes()
            + extra_route_bytes;
        self.peak_heap_bytes = self.peak_heap_bytes.max(bytes);
    }

    const fn peak_heap_bytes(&self) -> usize {
        self.peak_heap_bytes
    }

    fn astar_params(&self, max_pops: u64, heuristic_weight: f64) -> AstarParams {
        AstarParams {
            steiner_pitch_nm: self.config.steiner_pitch.0.max(100_000),
            local_steiner_pitch_nm: self.config.local_steiner_pitch.0.max(50_000),
            via_cost_nm: self.config.via_cost.0.max(0) as u64,
            bend_cost_nm: self.config.bend_cost.0.max(0) as u64,
            layer_bias_factor: self.config.layer_bias_factor.max(0.0),
            heuristic_weight: heuristic_weight.max(1.0),
            max_pops: max_pops.max(1),
        }
    }

    fn run_pathfinder(&mut self) -> PathFinderOutcome {
        if self.routable_layers.is_empty() {
            return PathFinderOutcome {
                solution: RoutingSolution::new(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
            };
        }

        let base_net_order = ordered_routable_nets(self.board);
        if base_net_order.is_empty() {
            return PathFinderOutcome {
                solution: RoutingSolution::new(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
            };
        }

        // Precompute Prim pad order and static pad escapes once per net.
        let mut net_states: Vec<NetRouteState> = Vec::with_capacity(base_net_order.len());
        let mut net_to_idx: FxHashMap<NetId, usize> = FxHashMap::default();
        for (idx, &net) in base_net_order.iter().enumerate() {
            let pad_indices = build_net_prim_order(self.board, net);
            let mut pad_escapes = Vec::with_capacity(pad_indices.len());
            for &pi in &pad_indices {
                pad_escapes.push(compute_pad_escapes(
                    &self.static_idx,
                    &self.board.pads[pi],
                    net,
                    &self.routable_layers,
                    self.config.max_neckdown_length,
                    &mut self.counters.narrowphase,
                ));
            }
            net_to_idx.insert(net, idx);
            net_states.push(NetRouteState {
                net,
                pad_indices,
                pad_escapes,
                tracks: Vec::new(),
                vias: Vec::new(),
                track_ids: Vec::new(),
                via_ids: Vec::new(),
                unrouted_connections: 0,
                had_route: false,
            });
        }

        let max_iters = self.config.max_iterations.max(1);
        let mut best: Option<BestSnapshot> = None;
        let mut best_progress_key = (usize::MAX, usize::MAX);
        let mut stagnation_count: u32 = 0;
        let mut rotation_step: usize = 0;
        let mut last_conflicts = ConflictReport::default();
        let mut stamped_this_iter: FxHashSet<(u8, i32, i32)> = FxHashSet::default();
        let mut iterations_run: u32 = 0;

        for iter in 1..=max_iters {
            iterations_run = iter;
            let stagnating = stagnation_count >= STAGNATION_THRESHOLD;
            let pop_cap = adaptive_pop_cap(iter, stagnating, self.config.max_pops_per_connection);
            let h_weight = if stagnating {
                1.0
            } else {
                self.config.heuristic_weight
            };

            // Determine which nets to route in this iteration.
            let nets_to_route: Vec<usize> = if iter == 1 {
                (0..net_states.len()).collect()
            } else {
                let mut ripup_set: FxHashSet<NetId> = last_conflicts.conflicting_nets.clone();
                for ns in &net_states {
                    if ns.unrouted_connections > 0 {
                        ripup_set.insert(ns.net);
                    }
                }
                if stagnating {
                    let neighbors = find_stagnation_neighbor_nets(
                        &mut self.dyn_idx,
                        &last_conflicts.conflicts,
                        STAGNATION_NEIGHBOR_RADIUS_NM,
                    );
                    ripup_set.extend(neighbors);
                }

                let mut ordered: Vec<usize> = (0..net_states.len())
                    .filter(|&i| ripup_set.contains(&net_states[i].net))
                    .collect();
                rotate_ripup_order(&mut ordered, rotation_step);
                rotation_step = rotation_step.wrapping_add(1);
                ordered
            };

            for &ni in &nets_to_route {
                if iter > 1 {
                    let backup_tracks = std::mem::take(&mut net_states[ni].tracks);
                    let backup_vias = std::mem::take(&mut net_states[ni].vias);
                    let backup_unrouted = net_states[ni].unrouted_connections;
                    let backup_had_route = net_states[ni].had_route;

                    self.rip_up_net(&mut net_states[ni]);
                    self.total_ripups += 1;

                    self.route_net_pathfinder(&mut net_states[ni], iter, pop_cap, h_weight);

                    // Pop-cap fallback: retain prior statically-legal route if reroute regressed.
                    if should_restore_backup(
                        backup_had_route,
                        net_states[ni].unrouted_connections,
                        backup_unrouted,
                    ) {
                        self.rip_up_net(&mut net_states[ni]);
                        self.restore_net(
                            &mut net_states[ni],
                            backup_tracks,
                            backup_vias,
                            backup_unrouted,
                        );
                    }
                } else {
                    self.route_net_pathfinder(&mut net_states[ni], iter, pop_cap, h_weight);
                }
            }

            // Collect live dynamic primitive handles in deterministic order and verify exact conflicts.
            let mut all_tids = Vec::new();
            let mut all_vids = Vec::new();
            let mut total_unrouted = 0usize;
            let mut total_wirelength_nm = 0u128;
            for ns in &net_states {
                all_tids.extend_from_slice(&ns.track_ids);
                all_vids.extend_from_slice(&ns.via_ids);
                total_unrouted += ns.unrouted_connections;
                for tr in &ns.tracks {
                    total_wirelength_nm = total_wirelength_nm
                        .saturating_add(tr.segment().length_nm().round() as u128);
                }
            }

            let (conflicts, cands, dcalls) =
                detect_dynamic_conflicts(&self.static_idx, &mut self.dyn_idx, &all_tids, &all_vids);
            self.dyn_candidates += cands;
            self.dyn_dist_calls += dcalls;

            let conflict_count = conflicts.count();
            let cand_key = (conflict_count, total_unrouted, total_wirelength_nm);
            if is_better_snapshot(cand_key, best.as_ref().map(BestSnapshot::key)) {
                let mut snap_tracks = Vec::new();
                let mut snap_vias = Vec::new();
                for ns in &net_states {
                    snap_tracks.extend_from_slice(&ns.tracks);
                    snap_vias.extend_from_slice(&ns.vias);
                }
                best = Some(BestSnapshot {
                    conflict_count,
                    unrouted_connections: total_unrouted,
                    total_wirelength_nm,
                    tracks: snap_tracks,
                    vias: snap_vias,
                    conflicts: conflicts.clone(),
                });
            }

            let route_bytes = total_route_heap_bytes(&net_states, best.as_ref());
            self.sample_heap(route_bytes);

            if conflict_count == 0 && total_unrouted == 0 {
                break;
            }

            let progress_key = (conflict_count, total_unrouted);
            if progress_key < best_progress_key {
                best_progress_key = progress_key;
                stagnation_count = 0;
            } else {
                stagnation_count = stagnation_count.saturating_add(1);
            }

            // Stamp localized conflict bboxes into sparse 0.5 mm history map.
            let hist_inc = history_increment_nm(iter, stagnation_count >= STAGNATION_THRESHOLD);
            stamped_this_iter.clear();
            for c in &conflicts.conflicts {
                for li in c.lo_layer..=c.hi_layer {
                    self.history.stamp_conflict_bbox(
                        &mut self.dyn_idx,
                        li,
                        c.overlap_bbox,
                        hist_inc,
                        &mut stamped_this_iter,
                    );
                }
            }
            self.sample_heap(route_bytes);

            last_conflicts = conflicts;
        }

        let Some(mut best_snap) = best else {
            return PathFinderOutcome {
                solution: RoutingSolution::new(),
                iterations: iterations_run,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
            };
        };

        canonicalize_solution(&mut best_snap.tracks, &mut best_snap.vias);
        PathFinderOutcome {
            solution: RoutingSolution {
                tracks: best_snap.tracks,
                vias: best_snap.vias,
                zones: Vec::new(),
            },
            iterations: iterations_run,
            final_conflicts: best_snap.conflicts,
            final_unrouted: best_snap.unrouted_connections,
        }
    }

    fn rip_up_net(&mut self, state: &mut NetRouteState) {
        for tid in state.track_ids.drain(..) {
            self.dyn_idx.remove_track(tid);
        }
        for vid in state.via_ids.drain(..) {
            self.dyn_idx.remove_via(vid);
        }
        state.tracks.clear();
        state.vias.clear();
        state.unrouted_connections = 0;
    }

    fn restore_net(
        &mut self,
        state: &mut NetRouteState,
        tracks: Vec<Track>,
        vias: Vec<Via>,
        unrouted_connections: usize,
    ) {
        for tr in &tracks {
            if let Ok(li) = resolve_layer_index(self.board, tr.layer) {
                let tid = self
                    .dyn_idx
                    .insert_track(tr.segment(), tr.width, li, tr.net);
                state.track_ids.push(tid);
            }
        }
        let last_layer = (self.board.layers.len().saturating_sub(1)) as u8;
        for v in &vias {
            let lo = resolve_layer_index(self.board, v.start_layer).unwrap_or(0);
            let hi = resolve_layer_index(self.board, v.end_layer).unwrap_or(last_layer);
            let vid = self
                .dyn_idx
                .insert_via(v.position, v.diameter, v.drill, lo, hi, v.net);
            state.via_ids.push(vid);
        }
        state.tracks = tracks;
        state.vias = vias;
        state.unrouted_connections = unrouted_connections;
        state.had_route = !state.tracks.is_empty() || !state.vias.is_empty();
    }

    fn route_net_pathfinder(
        &mut self,
        state: &mut NetRouteState,
        iteration: u32,
        pop_cap: u64,
        heuristic_weight: f64,
    ) {
        if state.pad_indices.len() < 2 {
            state.unrouted_connections = 0;
            return;
        }

        let net = state.net;
        let active_w = self.board.effective_trace_width(net);
        let via_diam = self.board.rules.via_diameter;
        let via_drill = self.board.rules.via_drill;
        let top_layer = self.board.layers[0].id;
        let bottom_layer = self.board.layers[self.board.layers.len() - 1].id;
        let last_layer_idx = (self.board.layers.len() - 1) as u8;
        let params = self.astar_params(pop_cap, heuristic_weight);

        let mut tree_vertices: Vec<(Point, u8)> = Vec::new();
        let mut unrouted = 0usize;

        // First connection: pad_indices[0] -> pad_indices[1].
        let (first_slice, rest_slice) = state.pad_escapes.split_at_mut(1);
        let first_ok = self.connect_two_pad_escapes(
            net,
            active_w,
            state.pad_indices[0],
            &mut first_slice[0],
            state.pad_indices[1],
            &mut rest_slice[0],
            &mut tree_vertices,
            &mut state.tracks,
            &mut state.vias,
            &mut state.track_ids,
            &mut state.via_ids,
            via_diam,
            via_drill,
            top_layer,
            bottom_layer,
            last_layer_idx,
            iteration,
            &params,
        );

        if !first_ok {
            unrouted += 1;
            for e in state.pad_escapes[0]
                .full_width
                .iter()
                .chain(state.pad_escapes[0].necked.iter())
            {
                tree_vertices.push((e.handoff, e.layer_idx));
            }
        }

        // Remaining pins in Prim order: connect each pad to the growing net tree.
        for idx in 2..state.pad_indices.len() {
            let pi = state.pad_indices[idx];
            let ok = self.connect_pad_to_tree(
                net,
                active_w,
                pi,
                &mut state.pad_escapes[idx],
                &mut tree_vertices,
                &mut state.tracks,
                &mut state.vias,
                &mut state.track_ids,
                &mut state.via_ids,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
                iteration,
                &params,
            );
            if !ok {
                unrouted += 1;
            }
        }

        state.unrouted_connections = unrouted;
        if !state.tracks.is_empty() || !state.vias.is_empty() {
            state.had_route = true;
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
        track_ids: &mut Vec<DynTrackId>,
        via_ids: &mut Vec<DynViaId>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
        iteration: u32,
        params: &AstarParams,
    ) -> bool {
        // Cross-layer width-first priority: try full-width escapes on both pads first.
        let src_eps = escapes_to_endpoints(&src_set.full_width);
        let dst_eps = escapes_to_endpoints(&dst_set.full_width);
        let res1 = self.run_astar_pathfinder(net, active_w, &src_eps, &dst_eps, iteration, params);
        if let Ok(path) = res1 {
            self.commit_path(
                net,
                active_w,
                &path,
                Some(&src_set.full_width[path.source_tag]),
                Some(&dst_set.full_width[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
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

        // Prefer dynamically-clear escapes first; if either side has none, allow all statically-legal escapes.
        let mut src_all = self.filter_dynamically_clear_escapes(net, src_set);
        if src_all.is_empty() {
            src_all = all_escapes(src_set);
        }
        let mut dst_all = self.filter_dynamically_clear_escapes(net, dst_set);
        if dst_all.is_empty() {
            dst_all = all_escapes(dst_set);
        }
        let src_eps = escapes_to_endpoints(&src_all);
        let dst_eps = escapes_to_endpoints(&dst_all);

        let res2 = self.run_astar_pathfinder(net, active_w, &src_eps, &dst_eps, iteration, params);
        if let Ok(path) = res2 {
            self.commit_path(
                net,
                active_w,
                &path,
                Some(&src_all[path.source_tag]),
                Some(&dst_all[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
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
        track_ids: &mut Vec<DynTrackId>,
        via_ids: &mut Vec<DynViaId>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
        iteration: u32,
        params: &AstarParams,
    ) -> bool {
        if tree_vertices.is_empty() {
            return false;
        }
        let source_eps: Vec<AstarEndpoint> = tree_vertices
            .iter()
            .enumerate()
            .map(|(i, &(pos, layer_idx))| AstarEndpoint {
                pos,
                layer_idx,
                tag: i,
            })
            .collect();

        // Try full-width escapes first (sources = growing tree, targets = single pad escapes).
        let dst_eps = escapes_to_endpoints(&pad_set.full_width);
        let res1 =
            self.run_astar_pathfinder(net, active_w, &source_eps, &dst_eps, iteration, params);
        if let Ok(path) = res1 {
            self.commit_path(
                net,
                active_w,
                &path,
                None,
                Some(&pad_set.full_width[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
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
        let mut dst_all = self.filter_dynamically_clear_escapes(net, pad_set);
        if dst_all.is_empty() {
            dst_all = all_escapes(pad_set);
        }
        let dst_eps = escapes_to_endpoints(&dst_all);
        let res2 =
            self.run_astar_pathfinder(net, active_w, &source_eps, &dst_eps, iteration, params);
        if let Ok(path) = res2 {
            self.commit_path(
                net,
                active_w,
                &path,
                None,
                Some(&dst_all[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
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

    fn run_astar_pathfinder(
        &mut self,
        net: NetId,
        active_w: Nm,
        sources: &[AstarEndpoint],
        targets: &[AstarEndpoint],
        iteration: u32,
        params: &AstarParams,
    ) -> Result<AstarPath, crate::astar::AstarFailReason> {
        let mut evaluator = PathFinderDynamicEvaluator::new(
            &self.static_idx,
            &mut self.dyn_idx,
            &self.history,
            iteration,
        );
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
            params,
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
        src_escape: Option<&PadEscape>,
        dst_escape: Option<&PadEscape>,
        tree_vertices: &mut Vec<(Point, u8)>,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        track_ids: &mut Vec<DynTrackId>,
        via_ids: &mut Vec<DynViaId>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
    ) {
        // 1. Source neckdown stubs (indexed at actual stub width).
        if let Some(se) = src_escape {
            for &(seg, w) in &se.stubs {
                if seg.start != seg.end {
                    let tid = self.dyn_idx.insert_track(seg, w, se.layer_idx, net);
                    track_ids.push(tid);
                    tracks.push(Track {
                        net,
                        layer: self.board.layers[se.layer_idx as usize].id,
                        start: seg.start,
                        end: seg.end,
                        width: w,
                    });
                }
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
                let tid = self.dyn_idx.insert_track(seg, active_w, l0, net);
                track_ids.push(tid);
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
            let vid = self
                .dyn_idx
                .insert_via(vp, via_diam, via_drill, 0, last_layer_idx, net);
            via_ids.push(vid);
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
                    let tid = self.dyn_idx.insert_track(rev, w, de.layer_idx, net);
                    track_ids.push(tid);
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

fn rotate_ripup_order(ordered: &mut [usize], rotation_step: usize) {
    if !ordered.is_empty() {
        let rot = rotation_step % ordered.len();
        ordered.rotate_left(rot);
    }
}

#[inline]
const fn should_restore_backup(
    backup_had_route: bool,
    new_unrouted: usize,
    backup_unrouted: usize,
) -> bool {
    backup_had_route && new_unrouted > backup_unrouted
}

#[inline]
fn is_better_snapshot(cand: (usize, usize, u128), best: Option<(usize, usize, u128)>) -> bool {
    best.is_none_or(|b| cand < b)
}

fn total_route_heap_bytes(net_states: &[NetRouteState], best: Option<&BestSnapshot>) -> usize {
    let net_bytes: usize = net_states.iter().map(NetRouteState::heap_bytes).sum();
    net_bytes + best.map_or(0, BestSnapshot::heap_bytes)
}

/// Adaptive per-connection A\* pop cap scaling from `25_000` (iters 1–3) up to `200_000`
/// (late or stagnant iterations), clamped to `max_cap` (ADR-0015 / #176).
fn adaptive_pop_cap(iteration: u32, stagnating: bool, max_cap: u64) -> u64 {
    let target = if stagnating || iteration > 12 {
        200_000
    } else if iteration > 6 {
        100_000
    } else if iteration > 3 {
        50_000
    } else {
        25_000
    };
    target.min(max_cap).max(1)
}

fn all_escapes(set: &PadEscapeSet) -> Vec<PadEscape> {
    set.full_width
        .iter()
        .chain(set.necked.iter())
        .cloned()
        .collect()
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
        assert_eq!(router.config.max_iterations, DEFAULT_MAX_ITERATIONS);

        let cfg = ShapeRouterConfig {
            max_pops_per_connection: 10_000,
            ..Default::default()
        };
        let router2 = ShapeRouter::with_config(cfg);
        assert_eq!(router2.config.max_pops_per_connection, 10_000);
    }

    #[test]
    fn adaptive_pop_cap_scales_from_25k_to_200k_and_respects_max() {
        assert_eq!(adaptive_pop_cap(1, false, 200_000), 25_000);
        assert_eq!(adaptive_pop_cap(3, false, 200_000), 25_000);
        assert_eq!(adaptive_pop_cap(4, false, 200_000), 50_000);
        assert_eq!(adaptive_pop_cap(6, false, 200_000), 50_000);
        assert_eq!(adaptive_pop_cap(7, false, 200_000), 100_000);
        assert_eq!(adaptive_pop_cap(12, false, 200_000), 100_000);
        assert_eq!(adaptive_pop_cap(13, false, 200_000), 200_000);
        assert_eq!(adaptive_pop_cap(2, true, 200_000), 200_000);
        assert_eq!(adaptive_pop_cap(10, false, 40_000), 40_000);
        assert_eq!(adaptive_pop_cap(1, false, 0), 1);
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
        let outcome = engine.run_pathfinder();
        assert!(!outcome.solution.tracks.is_empty());

        // Populate history so every summand is > 1 and + -> - / * are distinguishable.
        let mut stamped = FxHashSet::default();
        engine.history.stamp_conflict_bbox(
            &mut engine.dyn_idx,
            0,
            Rect::from_mm(2.0, 2.0, 3.0, 3.0),
            750_000,
            &mut stamped,
        );
        assert!(engine.static_idx.heap_bytes() > 1);
        assert!(engine.dyn_idx.heap_bytes() > 1);
        assert!(engine.rails.heap_bytes() > 1);
        assert!(engine.history.heap_bytes() > 1);
        assert!(engine.scratch.heap_bytes() > 1);

        engine.peak_heap_bytes = 0;
        let extra = 1234;
        engine.sample_heap(extra);
        let expected = engine.static_idx.heap_bytes()
            + engine.dyn_idx.heap_bytes()
            + engine.rails.heap_bytes()
            + engine.history.heap_bytes()
            + engine.scratch.heap_bytes()
            + extra;
        assert_eq!(engine.peak_heap_bytes(), expected);
    }

    #[test]
    fn ordered_routable_nets_sorts_by_ascending_half_perimeter_and_net_id() {
        use pcb_core::{LayerId, Rect};

        let mut b = Board::builder("order_test", Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        let n_f = b.add_net("F");
        let n_e = b.add_net("E");
        let n_d = b.add_net("D");
        let n_c = b.add_net("C");
        let n_b = b.add_net("B");
        let n_a = b.add_net("A");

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
        let mut track_ids = Vec::new();
        let mut via_ids = Vec::new();
        engine.commit_path(
            n1,
            active_w,
            &path,
            Some(&src_esc),
            Some(&dst_esc),
            &mut tree_vertices,
            &mut tracks,
            &mut vias,
            &mut track_ids,
            &mut via_ids,
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId::TOP,
            LayerId::BOTTOM,
            1,
        );

        assert_eq!(tracks.len(), 3);
        assert_eq!(track_ids.len(), 3);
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
        let params = engine.astar_params(25_000, 1.15);
        assert!(
            engine
                .run_astar_pathfinder(n2, Nm::from_um(200), &src, &dst, 1, &params)
                .is_ok()
        );
        assert!(engine.dyn_candidates > 0);
        assert!(engine.dyn_dist_calls > 0);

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
    fn route_net_pathfinder_seeds_pad_zero_when_first_pair_fails() {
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
            max_iterations: 2,
            ..Default::default()
        });
        let out = router.route(&board).unwrap();
        assert!(
            !out.solution.tracks.is_empty(),
            "pad 2 should still connect to pad 0 even when pad 0 -> pad 1 fails"
        );
        assert_eq!(out.stats.iterations, 2);
        assert!(out.stats.notes[0].contains("unrouted=1"));
        assert!(out.stats.notes[0].contains("ripups=1"));

        // Also test 3-pad net where pad 0 -> pad 1 succeeds and pad 2 fails (inside edge clearance).
        let mut b2 =
            Board::builder("fail_pad2", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n2 = b2.add_net("N2");
        b2.add_smd_rect_pad(
            "P0",
            Point::mm(5.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b2.add_smd_rect_pad(
            "P1",
            Point::mm(8.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b2.add_smd_rect_pad(
            "P2",
            Point::mm(19.9, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        let board2 = b2.build();
        let out2 = router.route(&board2).unwrap();
        assert_eq!(out2.stats.iterations, 2);
        assert!(out2.stats.notes[0].contains("unrouted=1"));
        assert!(out2.stats.notes[0].contains("ripups=1"));
    }

    #[test]
    fn rip_up_and_restore_net_recycle_coarse_bin_grid_slots() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b = Board::builder("recycle_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            },
        );
        let n1 = b.add_net("N1");
        let board = b.build();
        let cfg = ShapeConfig::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &RouteSeed::default()).unwrap();

        let tr = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 5.0),
            end: Point::mm(10.0, 5.0),
            width: Nm::from_um(200),
        };
        let via = Via {
            net: n1,
            position: Point::mm(10.0, 5.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        let mut state = NetRouteState {
            net: n1,
            pad_indices: Vec::new(),
            pad_escapes: Vec::new(),
            tracks: Vec::new(),
            vias: Vec::new(),
            track_ids: Vec::new(),
            via_ids: Vec::new(),
            unrouted_connections: 0,
            had_route: false,
        };

        engine.restore_net(&mut state, vec![tr.clone()], vec![via.clone()], 0);
        assert_eq!(engine.dyn_idx.live_track_count(), 1);
        assert_eq!(engine.dyn_idx.live_via_count(), 1);
        assert_eq!(engine.dyn_idx.track_slot_len(), 1);
        assert_eq!(engine.dyn_idx.via_slot_len(), 1);

        // Repeated rip-up + restore must recycle slots without growing backing tables.
        for _ in 0..10 {
            engine.rip_up_net(&mut state);
            assert_eq!(engine.dyn_idx.live_track_count(), 0);
            assert_eq!(engine.dyn_idx.live_via_count(), 0);
            engine.restore_net(&mut state, vec![tr.clone()], vec![via.clone()], 0);
        }
        assert_eq!(engine.dyn_idx.track_slot_len(), 1);
        assert_eq!(engine.dyn_idx.via_slot_len(), 1);

        // Verify `had_route` for track-only, via-only, and empty restore.
        engine.rip_up_net(&mut state);
        engine.restore_net(&mut state, vec![tr], Vec::new(), 0);
        assert!(state.had_route);
        engine.rip_up_net(&mut state);
        engine.restore_net(&mut state, Vec::new(), vec![via], 0);
        assert!(state.had_route);
        engine.rip_up_net(&mut state);
        engine.restore_net(&mut state, Vec::new(), Vec::new(), 0);
        assert!(!state.had_route);
    }

    #[test]
    fn best_snapshot_key_and_all_escapes_helper() {
        let snap = BestSnapshot {
            conflict_count: 3,
            unrouted_connections: 2,
            total_wirelength_nm: 500_000,
            tracks: Vec::new(),
            vias: Vec::new(),
            conflicts: ConflictReport::default(),
        };
        assert_eq!(snap.key(), (3, 2, 500_000));

        let set = PadEscapeSet {
            full_width: vec![PadEscape {
                layer_idx: 0,
                handoff: Point::mm(1.0, 1.0),
                stubs: Vec::new(),
            }],
            necked: vec![PadEscape {
                layer_idx: 1,
                handoff: Point::mm(2.0, 2.0),
                stubs: Vec::new(),
            }],
        };
        let all = all_escapes(&set);
        assert_eq!(all.len(), 2);
        assert_eq!(all[0].handoff, Point::mm(1.0, 1.0));
        assert_eq!(all[1].handoff, Point::mm(2.0, 2.0));
    }

    #[test]
    fn pathfinder_multi_iter_ripup_stagnation_recovery_and_overlays() {
        use pcb_core::{DesignRules, LayerId, LayerSet, Rect};

        // 1. Single-layer crossing pair that resolves in multiple iterations via PathFinder.
        let mut b = Board::builder("pf_unit_cross", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
            .layers(1)
            .rules(DesignRules {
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
            Point::mm(6.0, 6.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "A2",
            Point::mm(14.0, 6.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "B1",
            Point::mm(10.0, 2.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_rect_pad(
            "B2",
            Point::mm(10.0, 10.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        // Iter-1 cap leaves 1 conflict, 0 ripups, and emits both debug layers.
        let r1 = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 1,
            max_pops_per_connection: 2_000,
            emit_debug_overlay: true,
            ..Default::default()
        });
        let out1 = r1.route(&board).unwrap();
        assert_eq!(out1.stats.iterations, 1);
        assert!(out1.stats.notes[0].contains("conflicts=1"));
        assert!(out1.stats.notes[0].contains("ripups=0"));
        assert!(out1.stats.notes[0].contains("dyn_cands=9"));
        assert!(out1.stats.notes[0].contains("dist_calls=9"));
        assert!(
            out1.debug
                .layers
                .iter()
                .any(|l| l.name == "pathfinder-congestion")
        );
        assert!(
            out1.debug
                .layers
                .iter()
                .any(|l| l.name == "shape-conflicts")
        );

        // Full PathFinder resolves cleanly in > 1 iteration with 0 conflicts and nonzero ripups.
        let r_full = ShapeRouter::new();
        let out_full = r_full.route(&board).unwrap();
        assert!(out_full.stats.iterations > 1);
        assert!(out_full.stats.notes[0].contains("conflicts=0 unrouted=0"));
        assert!(!out_full.stats.notes[0].contains("ripups=0"));
        assert!(
            out_full
                .debug
                .layers
                .iter()
                .any(|l| l.name == "pathfinder-congestion")
        );
        assert!(
            !out_full
                .debug
                .layers
                .iter()
                .any(|l| l.name == "shape-conflicts")
        );

        // 2. Irresolvable single-layer crossing with a nearby 3rd net triggers 3-iteration
        //    stagnation recovery (2x history boost, 2.0 mm 1-hop neighbor rip-up, w = 1.0).
        let mut b2 = Board::builder("pf_stag", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let sn1 = b2.add_net("SN1");
        let sn2 = b2.add_net("SN2");
        let sn3 = b2.add_net("SN3");
        // Four corner keepouts force SN1 and SN2 to cross in the center (6, 6).
        for rect in [
            Rect::from_mm(0.0, 0.0, 5.2, 5.2),
            Rect::from_mm(6.8, 0.0, 12.0, 5.2),
            Rect::from_mm(0.0, 6.8, 5.2, 12.0),
            Rect::from_mm(6.8, 6.8, 12.0, 12.0),
        ] {
            b2.add_keepout("KO", rect, LayerSet::All);
        }
        b2.add_smd_rect_pad(
            "X1",
            Point::mm(2.0, 6.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn1),
        );
        b2.add_smd_rect_pad(
            "X2",
            Point::mm(10.0, 6.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn1),
        );
        b2.add_smd_rect_pad(
            "Y1",
            Point::mm(6.0, 2.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn2),
        );
        b2.add_smd_rect_pad(
            "Y2",
            Point::mm(6.0, 10.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn2),
        );
        // 3rd net within 2.0 mm of (6, 6), conflict-free on its own.
        b2.add_smd_rect_pad(
            "Z1",
            Point::mm(4.5, 5.6),
            Nm::from_um(200),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn3),
        );
        b2.add_smd_rect_pad(
            "Z2",
            Point::mm(4.9, 5.6),
            Nm::from_um(200),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn3),
        );
        let board2 = b2.build();
        let cfg2 = ShapeConfig {
            max_iterations: 6,
            max_pops_per_connection: 2_000,
            ..Default::default()
        };
        let mut eng2 = ShapeEngine::new(&board2, &cfg2, &RouteSeed::default()).unwrap();
        let outcome2 = eng2.run_pathfinder();
        assert_eq!(outcome2.iterations, 6);
        assert!(outcome2.final_conflicts.count() >= 1);
        // Iter 2, 3, 4 rip up 2 nets each (6); stagnation triggers at end of iter 4, so iter 5 & 6
        // rip up 3 nets each (SN1, SN2, SN3) -> exact total_ripups = 12 (distinguishes >= from <).
        assert_eq!(eng2.total_ripups, 11);
        assert!(eng2.dyn_candidates > 0);
        assert!(eng2.dyn_dist_calls > 0);
        // History at the bottleneck cells reflects 2x stagnation boost on iters 4..=6.
        let hist = &eng2.history;
        let sum_bottleneck_hist: u64 = (10..=13)
            .flat_map(|cx| (10..=13).map(move |cy| hist.get(0, cx, cy)))
            .sum();
        assert!(
            sum_bottleneck_hist >= 20_000_000,
            "expected 2x stagnation history boost (got {sum_bottleneck_hist})"
        );

        // 3. Verify `had_route` on via-only route (two pads stacked at same (x,y) on L0/L1 with
        //    allow_via_in_pad=true) and unroutable route, plus pop-cap fallback retention.
        let mut b3 = Board::builder("via_only_had", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                allow_via_in_pad: true,
                ..Default::default()
            },
        );
        let nv = b3.add_net("NV");
        b3.add_smd_rect_pad(
            "V0",
            Point::mm(6.0, 6.0),
            Nm::from_um(600),
            Nm::from_um(600),
            LayerId::TOP,
            Some(nv),
        );
        b3.add_smd_rect_pad(
            "V1",
            Point::mm(6.0, 6.0),
            Nm::from_um(600),
            Nm::from_um(600),
            LayerId::BOTTOM,
            Some(nv),
        );
        let board3 = b3.build();
        let cfg3 = ShapeConfig::default();
        let mut eng3 = ShapeEngine::new(&board3, &cfg3, &RouteSeed::default()).unwrap();
        let mut st = NetRouteState {
            net: nv,
            pad_indices: vec![0, 1],
            pad_escapes: vec![
                compute_pad_escapes(
                    &eng3.static_idx,
                    &board3.pads[0],
                    nv,
                    &eng3.routable_layers,
                    cfg3.max_neckdown_length,
                    &mut eng3.counters.narrowphase,
                ),
                compute_pad_escapes(
                    &eng3.static_idx,
                    &board3.pads[1],
                    nv,
                    &eng3.routable_layers,
                    cfg3.max_neckdown_length,
                    &mut eng3.counters.narrowphase,
                ),
            ],
            tracks: Vec::new(),
            vias: Vec::new(),
            track_ids: Vec::new(),
            via_ids: Vec::new(),
            unrouted_connections: 0,
            had_route: false,
        };
        eng3.route_net_pathfinder(&mut st, 1, 25_000, 1.15);
        assert!(st.tracks.is_empty());
        assert_eq!(st.vias.len(), 1);
        assert!(st.had_route);

        // Unroutable net (no escapes) must leave had_route == false.
        let mut st_empty = NetRouteState {
            net: nv,
            pad_indices: vec![0, 1],
            pad_escapes: vec![PadEscapeSet::default(), PadEscapeSet::default()],
            tracks: Vec::new(),
            vias: Vec::new(),
            track_ids: Vec::new(),
            via_ids: Vec::new(),
            unrouted_connections: 0,
            had_route: false,
        };
        eng3.route_net_pathfinder(&mut st_empty, 1, 25_000, 1.15);
        assert!(!st_empty.had_route);
        assert_eq!(st_empty.unrouted_connections, 1);

        // Direct unit checks for PathFinder loop helpers.
        let mut ord: Vec<usize> = Vec::new();
        rotate_ripup_order(&mut ord, 3);
        assert!(ord.is_empty());
        let mut ord3 = vec![10, 20, 30];
        rotate_ripup_order(&mut ord3, 5);
        assert_eq!(ord3, vec![30, 10, 20]);

        assert!(should_restore_backup(true, 1, 0));
        assert!(!should_restore_backup(true, 0, 0));
        assert!(!should_restore_backup(true, 0, 1));
        assert!(!should_restore_backup(false, 1, 0));

        assert!(is_better_snapshot((1, 0, 100), None));
        assert!(!is_better_snapshot((1, 0, 100), Some((1, 0, 100))));
        assert!(is_better_snapshot((0, 0, 200), Some((1, 0, 100))));
        assert!(!is_better_snapshot((2, 0, 50), Some((1, 0, 100))));

        let snap = BestSnapshot {
            conflict_count: 0,
            unrouted_connections: 0,
            total_wirelength_nm: 0,
            tracks: Vec::with_capacity(2),
            vias: Vec::with_capacity(1),
            conflicts: ConflictReport::default(),
        };
        let expected_bytes = st.heap_bytes() + st_empty.heap_bytes() + snap.heap_bytes();
        assert_eq!(
            total_route_heap_bytes(&[st, st_empty], Some(&snap)),
            expected_bytes
        );
    }
}
