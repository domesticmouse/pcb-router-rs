//! Per-net PathFinder connection routing, pad-escape fallback, A\* dispatch, and path
//! commitment for [`ShapeEngine`] (ADR-0015 / #176, #179, #185).

use pcb_core::{
    LayerId, NetId, Nm, Point, RouteError, RouteObserver, SeededComponent, Segment, Track, Via,
};

use super::ShapeEngine;
use super::pathfinder::NetRouteState;
use super::trunks::{
    TrunkEntryConfig, cap_nearest_endpoints, is_plain_pad_components,
    synthesize_trunk_entry_points, via_spans_layer_idx,
};
use crate::astar::{
    AstarEndpoint, AstarFailReason, AstarParams, AstarPath, AstarQuery, DynamicCostHook,
    DynamicEval, StrictDynamicEvaluator, TrunkTarget, run_hybrid_c2_astar_with_trunks_observed,
};
use crate::congestion::PathFinderDynamicEvaluator;
use crate::escape::{PadEscape, PadEscapeSet, compute_necked_fallback};
use crate::spatial::{DynTrackId, DynViaId, DynamicSpatialIndex};

/// Per-net routing accumulator and invariant search settings shared across a single
/// [`ShapeEngine::route_net_pathfinder`] invocation.
pub(super) struct NetRouteSession<'a> {
    pub(super) net: NetId,
    pub(super) active_w: Nm,
    pub(super) tree_vertices: Vec<(Point, u8)>,
    pub(super) tree_local_pads: Vec<usize>,
    pub(super) tree_trunk_indices: Vec<usize>,
    pub(super) tracks: &'a mut Vec<Track>,
    pub(super) vias: &'a mut Vec<Via>,
    pub(super) track_ids: &'a mut Vec<DynTrackId>,
    pub(super) via_ids: &'a mut Vec<DynViaId>,
    pub(super) via_diam: Nm,
    pub(super) via_drill: Nm,
    pub(super) top_layer: LayerId,
    pub(super) bottom_layer: LayerId,
    pub(super) last_layer_idx: u8,
    pub(super) iteration: u32,
    pub(super) params: AstarParams,
    pub(super) observer: Option<&'a dyn RouteObserver>,
}

impl ShapeEngine<'_> {
    pub(super) fn route_net_pathfinder(
        &mut self,
        state: &mut NetRouteState,
        iteration: u32,
        pop_cap: u64,
        heuristic_weight: f64,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<(), RouteError> {
        if state.components.len() < 2 {
            state.unrouted_connections = 0;
            return Ok(());
        }

        let net = state.net;
        let active_w = self.board.effective_trace_width(net);
        let via_diam = self.board.effective_via_diameter(net);
        let via_drill = self.board.effective_via_drill(net);
        let top_layer = self.board.layers[0].id;
        let bottom_layer = self.board.layers[self.board.layers.len() - 1].id;
        let last_layer_idx = (self.board.layers.len() - 1) as u8;
        let params = self.astar_params(pop_cap, heuristic_weight);

        let mut session = NetRouteSession {
            net,
            active_w,
            tree_vertices: Vec::new(),
            tree_local_pads: Vec::new(),
            tree_trunk_indices: Vec::new(),
            tracks: &mut state.tracks,
            vias: &mut state.vias,
            track_ids: &mut state.track_ids,
            via_ids: &mut state.via_ids,
            via_diam,
            via_drill,
            top_layer,
            bottom_layer,
            last_layer_idx,
            iteration,
            params,
            observer,
        };

        // Fast unseeded path: all components are single isolated pads with no fixed copper/trunks.
        if is_plain_pad_components(&state.components) {
            let mut unrouted = 0usize;

            let (first_slice, rest_slice) = state.pad_escapes.split_at_mut(1);
            let first_ok = self.connect_two_pad_escapes(
                &mut session,
                state.pad_indices[0],
                &mut first_slice[0],
                state.pad_indices[1],
                &mut rest_slice[0],
            )?;

            let mut pad0_uncommitted = !first_ok;
            if !first_ok {
                unrouted += 1;
            }

            for idx in 2..state.pad_indices.len() {
                let pi = state.pad_indices[idx];
                let (head, tail) = state.pad_escapes.split_at_mut(idx);
                let uncommitted_pad0 =
                    pad0_uncommitted.then(|| (state.pad_indices[0], &mut head[0]));
                let (ok, committed_pad0) =
                    self.connect_pad_to_tree(&mut session, pi, &mut tail[0], uncommitted_pad0)?;
                if committed_pad0 {
                    pad0_uncommitted = false;
                }
                if !ok {
                    unrouted += 1;
                }
            }

            state.unrouted_connections = unrouted;
            if !state.tracks.is_empty() || !state.vias.is_empty() {
                state.had_route = true;
            }
            return Ok(());
        }

        // General seeded-component path (supports pre-connected pad clusters, same-net locked
        // tracks/vias, and continuous PlaneTrunk direct same-layer & cross-layer drop-via entry).
        let mut unrouted = 0usize;

        let comp0_idx = state.component_order[0];
        self.absorb_component_into_tree(&state.components[comp0_idx], &mut session);

        let order_len = state.component_order.len();
        for oi in 1..order_len {
            let comp_idx = state.component_order[oi];
            let comp = state.components[comp_idx].clone();
            let ok = self.connect_component_to_tree(
                &mut session,
                &comp,
                &state.pad_indices,
                &mut state.pad_escapes,
            )?;
            if !ok {
                unrouted += 1;
            }
            self.absorb_component_into_tree(&comp, &mut session);
        }

        state.unrouted_connections = unrouted;
        if !state.tracks.is_empty() || !state.vias.is_empty() {
            state.had_route = true;
        }
        Ok(())
    }

    pub(super) fn absorb_component_into_tree(
        &self,
        comp: &SeededComponent,
        session: &mut NetRouteSession<'_>,
    ) {
        for &lpi in &comp.local_pads {
            if !session.tree_local_pads.contains(&lpi) {
                session.tree_local_pads.push(lpi);
            }
        }
        for &fti in &comp.fixed_track_indices {
            let it = &self.static_idx.locked_tracks()[fti];
            if self.routable_layers.contains(&it.layer_idx) {
                for p in [it.track.start, it.track.end] {
                    if !session.tree_vertices.contains(&(p, it.layer_idx)) {
                        session.tree_vertices.push((p, it.layer_idx));
                    }
                }
            }
        }
        for &fvi in &comp.fixed_via_indices {
            let iv = &self.static_idx.locked_vias()[fvi];
            for &li in &self.routable_layers {
                if via_spans_layer_idx(iv.lo, iv.hi, li)
                    && !session.tree_vertices.contains(&(iv.via.position, li))
                {
                    session.tree_vertices.push((iv.via.position, li));
                }
            }
        }
        for &ti in &comp.trunk_indices {
            if !session.tree_trunk_indices.contains(&ti) {
                session.tree_trunk_indices.push(ti);
            }
        }
    }

    fn connect_component_to_tree(
        &mut self,
        session: &mut NetRouteSession<'_>,
        comp: &SeededComponent,
        pad_indices: &[usize],
        pad_escapes: &mut [PadEscapeSet],
    ) -> Result<bool, RouteError> {
        // Synthesize sparse PlaneTrunk candidate entry points for any trunks in `comp` (sources)
        // when `comp` itself owns an isolated pour island (e.g. stranded pad inside a small
        // pour island during Tier 2/3 recovery).
        let mut tree_ref_points: Vec<Point> = Vec::new();
        for &lpi in session.tree_local_pads.iter().take(8) {
            tree_ref_points.push(self.board.pads[pad_indices[lpi]].position);
        }
        for &(pos, _) in session.tree_vertices.iter().take(8) {
            tree_ref_points.push(pos);
        }
        let mut comp_trunk_eps: Vec<AstarEndpoint> = Vec::new();
        for &ti in &comp.trunk_indices {
            let accel = &self.trunk_accels[ti];
            let allow_same_layer = self.routable_layers.contains(&accel.layer_idx);
            if !allow_same_layer {
                continue;
            }
            let entry_cfg = TrunkEntryConfig {
                net: session.net,
                via_diam: session.via_diam,
                via_drill: session.via_drill,
                last_layer_idx: session.last_layer_idx,
                allow_same_layer_entry: true,
            };
            let pts = synthesize_trunk_entry_points(
                &self.static_idx,
                accel,
                &tree_ref_points,
                &entry_cfg,
                &mut self.counters.narrowphase,
            );
            for pos in pts {
                comp_trunk_eps.push(AstarEndpoint {
                    pos,
                    layer_idx: accel.layer_idx,
                    tag: usize::MAX,
                });
            }
        }
        cap_nearest_endpoints(&mut comp_trunk_eps, &tree_ref_points, 8);

        // Synthesize sparse PlaneTrunk candidate entry points for any trunks in the growing tree.
        let mut comp_pad_positions: Vec<Point> = Vec::with_capacity(comp.local_pads.len());
        for &lpi in &comp.local_pads {
            comp_pad_positions.push(self.board.pads[pad_indices[lpi]].position);
        }
        let mut trunk_entry_eps: Vec<AstarEndpoint> = Vec::new();
        for &ti in &session.tree_trunk_indices {
            let accel = &self.trunk_accels[ti];
            let allow_same_layer = self.routable_layers.contains(&accel.layer_idx);
            let entry_cfg = TrunkEntryConfig {
                net: session.net,
                via_diam: session.via_diam,
                via_drill: session.via_drill,
                last_layer_idx: session.last_layer_idx,
                allow_same_layer_entry: allow_same_layer,
            };
            let pts = synthesize_trunk_entry_points(
                &self.static_idx,
                accel,
                &comp_pad_positions,
                &entry_cfg,
                &mut self.counters.narrowphase,
            );
            for pos in pts {
                trunk_entry_eps.push(AstarEndpoint {
                    pos,
                    layer_idx: accel.layer_idx,
                    tag: usize::MAX,
                });
            }
        }
        // Keep only the nearest sparse PlaneTrunk entry attractors so large multi-island
        // pours (e.g. 20+ islands) do not bloat per-pop A* dogleg loops; exact polygon
        // termination still checks every `TrunkTarget`.
        cap_nearest_endpoints(&mut trunk_entry_eps, &comp_pad_positions, 8);

        // Helper to build source/target endpoint lists and escape lookup tables.
        for use_necked in [false, true] {
            if use_necked {
                let mut added_any = false;
                for &lpi in comp.local_pads.iter().chain(session.tree_local_pads.iter()) {
                    self.ensure_necked_fallback(
                        pad_indices[lpi],
                        session.net,
                        &mut pad_escapes[lpi],
                    );
                    if !pad_escapes[lpi].necked.is_empty() {
                        added_any = true;
                    }
                }
                if !added_any {
                    break;
                }
            }

            let mut src_escapes_table: Vec<PadEscape> = Vec::new();
            let mut src_eps: Vec<AstarEndpoint> = Vec::new();
            for &lpi in &comp.local_pads {
                let list = if !use_necked {
                    pad_escapes[lpi].full_width.clone()
                } else {
                    let mut clear =
                        self.filter_dynamically_clear_escapes(session.net, &pad_escapes[lpi]);
                    if clear.is_empty() {
                        clear = all_escapes(&pad_escapes[lpi]);
                    }
                    clear
                };
                for esc in list {
                    let tag = src_escapes_table.len();
                    src_eps.push(AstarEndpoint {
                        pos: esc.handoff,
                        layer_idx: esc.layer_idx,
                        tag,
                    });
                    src_escapes_table.push(esc);
                }
            }
            for &fti in &comp.fixed_track_indices {
                let it = &self.static_idx.locked_tracks()[fti];
                if self.routable_layers.contains(&it.layer_idx) {
                    for p in [it.track.start, it.track.end] {
                        src_eps.push(AstarEndpoint {
                            pos: p,
                            layer_idx: it.layer_idx,
                            tag: usize::MAX,
                        });
                    }
                }
            }
            for &fvi in &comp.fixed_via_indices {
                let iv = &self.static_idx.locked_vias()[fvi];
                for &li in &self.routable_layers {
                    if via_spans_layer_idx(iv.lo, iv.hi, li) {
                        src_eps.push(AstarEndpoint {
                            pos: iv.via.position,
                            layer_idx: li,
                            tag: usize::MAX,
                        });
                    }
                }
            }
            src_eps.extend_from_slice(&comp_trunk_eps);

            let mut dst_escapes_table: Vec<PadEscape> = Vec::new();
            let mut dst_eps: Vec<AstarEndpoint> = Vec::new();
            for &(pos, layer_idx) in &session.tree_vertices {
                dst_eps.push(AstarEndpoint {
                    pos,
                    layer_idx,
                    tag: usize::MAX,
                });
            }
            for &lpi in &session.tree_local_pads {
                let list = if !use_necked {
                    pad_escapes[lpi].full_width.clone()
                } else {
                    let mut clear =
                        self.filter_dynamically_clear_escapes(session.net, &pad_escapes[lpi]);
                    if clear.is_empty() {
                        clear = all_escapes(&pad_escapes[lpi]);
                    }
                    clear
                };
                for esc in list {
                    let tag = dst_escapes_table.len();
                    dst_eps.push(AstarEndpoint {
                        pos: esc.handoff,
                        layer_idx: esc.layer_idx,
                        tag,
                    });
                    dst_escapes_table.push(esc);
                }
            }
            // Cap explicit tree targets to the nearest attractors when connecting to a large
            // pre-connected component (e.g. 40+ GND pads) to keep per-pop A* dogleg loops fast.
            cap_nearest_endpoints(&mut dst_eps, &comp_pad_positions, 16);
            dst_eps.extend_from_slice(&trunk_entry_eps);

            if let Some(path) = self.run_astar_pathfinder_with_trunks(
                session,
                &src_eps,
                &dst_eps,
                &session.tree_trunk_indices,
            )? {
                let src_esc =
                    (path.source_tag != usize::MAX).then(|| &src_escapes_table[path.source_tag]);
                let dst_esc =
                    (path.target_tag != usize::MAX).then(|| &dst_escapes_table[path.target_tag]);
                self.commit_path(session, &path, src_esc, dst_esc);
                return Ok(true);
            }
        }
        Ok(false)
    }

    fn connect_two_pad_escapes(
        &mut self,
        session: &mut NetRouteSession<'_>,
        src_pad_idx: usize,
        src_set: &mut PadEscapeSet,
        dst_pad_idx: usize,
        dst_set: &mut PadEscapeSet,
    ) -> Result<bool, RouteError> {
        // Cross-layer width-first priority: try full-width escapes on both pads first.
        let src_eps = escapes_to_endpoints(&src_set.full_width);
        let dst_eps = escapes_to_endpoints(&dst_set.full_width);
        if let Some(path) = self.run_astar_pathfinder(session, &src_eps, &dst_eps)? {
            self.commit_path(
                session,
                &path,
                Some(&src_set.full_width[path.source_tag]),
                Some(&dst_set.full_width[path.target_tag]),
            );
            return Ok(true);
        }

        // Lazy fallback: ensure necked escapes are populated for both pads if needed.
        self.ensure_necked_fallback(src_pad_idx, session.net, src_set);
        self.ensure_necked_fallback(dst_pad_idx, session.net, dst_set);

        // Prefer dynamically-clear escapes first; if either side has none, allow all statically-legal escapes.
        let mut src_all = self.filter_dynamically_clear_escapes(session.net, src_set);
        if src_all.is_empty() {
            src_all = all_escapes(src_set);
        }
        let mut dst_all = self.filter_dynamically_clear_escapes(session.net, dst_set);
        if dst_all.is_empty() {
            dst_all = all_escapes(dst_set);
        }
        let src_eps = escapes_to_endpoints(&src_all);
        let dst_eps = escapes_to_endpoints(&dst_all);

        if let Some(path) = self.run_astar_pathfinder(session, &src_eps, &dst_eps)? {
            self.commit_path(
                session,
                &path,
                Some(&src_all[path.source_tag]),
                Some(&dst_all[path.target_tag]),
            );
            return Ok(true);
        }
        Ok(false)
    }

    fn connect_pad_to_tree(
        &mut self,
        session: &mut NetRouteSession<'_>,
        pad_idx: usize,
        pad_set: &mut PadEscapeSet,
        uncommitted_pad0: Option<(usize, &mut PadEscapeSet)>,
    ) -> Result<(bool, bool), RouteError> {
        if session.tree_vertices.is_empty() && uncommitted_pad0.is_none() {
            return Ok((false, false));
        }

        // Try full-width escapes first (sources = growing tree OR uncommitted pad 0,
        // which are mutually exclusive; targets = single pad escapes).
        let src_eps_fw: Vec<AstarEndpoint> = match uncommitted_pad0 {
            Some((_, ref pad0_set)) => escapes_to_endpoints(&pad0_set.full_width),
            None => session
                .tree_vertices
                .iter()
                .map(|&(pos, layer_idx)| AstarEndpoint {
                    pos,
                    layer_idx,
                    tag: 0,
                })
                .collect(),
        };
        let dst_eps = escapes_to_endpoints(&pad_set.full_width);
        if let Some(path) = self.run_astar_pathfinder(session, &src_eps_fw, &dst_eps)? {
            let src_esc = uncommitted_pad0
                .as_ref()
                .map(|(_, s)| &s.full_width[path.source_tag]);
            let committed_pad0 = src_esc.is_some();
            self.commit_path(
                session,
                &path,
                src_esc,
                Some(&pad_set.full_width[path.target_tag]),
            );
            return Ok((true, committed_pad0));
        }

        // Lazy fallback to necked escapes (on both `pad_set` and optional uncommitted pad 0).
        self.ensure_necked_fallback(pad_idx, session.net, pad_set);
        let mut src_escapes_table: Vec<PadEscape> = Vec::new();
        let src_eps_all: Vec<AstarEndpoint> = match uncommitted_pad0 {
            Some((pad0_idx, pad0_set)) => {
                self.ensure_necked_fallback(pad0_idx, session.net, pad0_set);
                src_escapes_table = self.filter_dynamically_clear_escapes(session.net, pad0_set);
                if src_escapes_table.is_empty() {
                    src_escapes_table = all_escapes(pad0_set);
                }
                escapes_to_endpoints(&src_escapes_table)
            }
            None => session
                .tree_vertices
                .iter()
                .map(|&(pos, layer_idx)| AstarEndpoint {
                    pos,
                    layer_idx,
                    tag: 0,
                })
                .collect(),
        };
        let mut dst_all = self.filter_dynamically_clear_escapes(session.net, pad_set);
        if dst_all.is_empty() {
            dst_all = all_escapes(pad_set);
        }
        let dst_eps = escapes_to_endpoints(&dst_all);
        if let Some(path) = self.run_astar_pathfinder(session, &src_eps_all, &dst_eps)? {
            let src_esc =
                (!src_escapes_table.is_empty()).then(|| &src_escapes_table[path.source_tag]);
            let committed_pad0 = src_esc.is_some();
            self.commit_path(session, &path, src_esc, Some(&dst_all[path.target_tag]));
            return Ok((true, committed_pad0));
        }
        Ok((false, false))
    }

    pub(super) fn ensure_necked_fallback(
        &mut self,
        pad_idx: usize,
        net: NetId,
        set: &mut PadEscapeSet,
    ) {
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

    pub(super) fn filter_dynamically_clear_escapes(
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

    pub(super) fn run_astar_pathfinder(
        &mut self,
        session: &NetRouteSession<'_>,
        sources: &[AstarEndpoint],
        targets: &[AstarEndpoint],
    ) -> Result<Option<AstarPath>, RouteError> {
        self.run_astar_pathfinder_with_trunks(session, sources, targets, &[])
    }

    pub(super) fn run_astar_pathfinder_with_trunks(
        &mut self,
        session: &NetRouteSession<'_>,
        sources: &[AstarEndpoint],
        targets: &[AstarEndpoint],
        tree_trunk_indices: &[usize],
    ) -> Result<Option<AstarPath>, RouteError> {
        let mut trunk_targets: Vec<TrunkTarget<'_>> = Vec::with_capacity(tree_trunk_indices.len());
        for &ti in tree_trunk_indices {
            let accel = &self.trunk_accels[ti];
            if let Some(bbox) = accel.bbox {
                trunk_targets.push(TrunkTarget {
                    layer_idx: accel.layer_idx,
                    allow_same_layer_entry: self.routable_layers.contains(&accel.layer_idx),
                    bbox,
                    polys: &accel.polys,
                });
            }
        }
        let mut evaluator = PathFinderDynamicEvaluator::with_pour_penalties(
            &self.static_idx,
            &mut self.dyn_idx,
            &self.history,
            Some(&self.pour_penalties),
            session.iteration,
        );
        let query = AstarQuery {
            static_idx: &self.static_idx,
            rails: &self.rails,
            net: session.net,
            active_w: session.active_w,
            routable_layers: &self.routable_layers,
            power_layer_mask: &self.power_layer_mask,
            sources,
            targets,
            params: &session.params,
        };
        let res = run_hybrid_c2_astar_with_trunks_observed(
            &query,
            &trunk_targets,
            &mut self.scratch,
            &mut evaluator,
            &mut self.counters,
            session.observer,
        );
        self.dyn_candidates += evaluator.dyn_candidates;
        self.dyn_dist_calls += evaluator.dist_calls;
        match res {
            Ok(path) => Ok(Some(path)),
            Err(AstarFailReason::Cancelled) => Err(RouteError::Cancelled),
            Err(
                AstarFailReason::NoEndpoints | AstarFailReason::PopCap | AstarFailReason::Exhausted,
            ) => Ok(None),
        }
    }

    pub(super) fn commit_path(
        &mut self,
        session: &mut NetRouteSession<'_>,
        path: &AstarPath,
        src_escape: Option<&PadEscape>,
        dst_escape: Option<&PadEscape>,
    ) {
        // 1. Source neckdown stubs (indexed at actual stub width).
        if let Some(se) = src_escape {
            for &(seg, w) in &se.stubs {
                if seg.start != seg.end {
                    let tid = self.dyn_idx.insert_track(seg, w, se.layer_idx, session.net);
                    session.track_ids.push(tid);
                    session.tracks.push(Track {
                        net: session.net,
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
            if self.routable_layers.contains(&li) && !session.tree_vertices.contains(&(pos, li)) {
                session.tree_vertices.push((pos, li));
            }
        }
        for pair in path.chain.windows(2) {
            let (p0, l0) = pair[0];
            let (p1, l1) = pair[1];
            if l0 == l1 && p0 != p1 {
                let seg = Segment::new(p0, p1);
                let tid = self
                    .dyn_idx
                    .insert_track(seg, session.active_w, l0, session.net);
                session.track_ids.push(tid);
                session.tracks.push(Track {
                    net: session.net,
                    layer: self.board.layers[l0 as usize].id,
                    start: p0,
                    end: p1,
                    width: session.active_w,
                });
            }
        }

        // 3. Synthesized Through-Vias.
        for &vp in &path.vias {
            let vid = self.dyn_idx.insert_via(
                vp,
                session.via_diam,
                session.via_drill,
                0,
                session.last_layer_idx,
                session.net,
            );
            session.via_ids.push(vid);
            session.vias.push(Via {
                net: session.net,
                position: vp,
                diameter: session.via_diam,
                drill: session.via_drill,
                start_layer: session.top_layer,
                end_layer: session.bottom_layer,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
        }

        // 4. Destination neckdown stubs (reversed toward destination pad).
        if let Some(de) = dst_escape {
            for &(seg, w) in de.stubs.iter().rev() {
                if seg.start != seg.end {
                    let rev = Segment::new(seg.end, seg.start);
                    let tid = self.dyn_idx.insert_track(rev, w, de.layer_idx, session.net);
                    session.track_ids.push(tid);
                    session.tracks.push(Track {
                        net: session.net,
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

pub(super) fn all_escapes(set: &PadEscapeSet) -> Vec<PadEscape> {
    set.full_width
        .iter()
        .chain(set.necked.iter())
        .cloned()
        .collect()
}

pub(super) fn escapes_to_endpoints(escapes: &[PadEscape]) -> Vec<AstarEndpoint> {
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
