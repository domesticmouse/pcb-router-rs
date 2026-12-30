use std::cmp::Ordering;
use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_pad_distance_nm, point_to_segment_distance_nm, segment_to_keepout_distance_nm,
    segment_to_pad_distance_nm,
};
use pcb_core::observe::{check_cancelled, emit_event, wants_events};
use pcb_core::time::ElapsedTimer;
use pcb_core::{
    CONTACT_EPS_NM, DebugOverlay, NetId, Nm, Pad, Point, Rect, RouteError, RouteEvent,
    RouteObserver, RoutePhase, RoutingSolution, SeededComponent, Segment, Track, Via,
    build_net_components, prim_mst_order, resolve_layer_index, resolve_via_span_indices,
};

use crate::grid::{
    Cell, FIXED_EDGE_NEARBY, GridEngine, GridGeom, NeckedStubCheck, NetRoute, PAD_EDGE_NEARBY,
    ResolvedPadEntry, StubSegment, net_bbox_perimeter,
};

// 8 planar octilinear directions: E, NE, N, NW, W, SW, S, SE
const DIRS: [(i32, i32); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

#[derive(Copy, Clone, Eq, PartialEq)]
pub(crate) struct HeapItem {
    pub(crate) f: u32,
    pub(crate) g: u32,
    pub(crate) idx: u32,
    pub(crate) dir: u8, // 0..8 for planar direction, 8 for start/via
}

const _: () = assert!(std::mem::size_of::<HeapItem>() == 16);

impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .cmp(&self.f)
            .then_with(|| other.g.cmp(&self.g))
            .then_with(|| other.idx.cmp(&self.idx))
    }
}

impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Per-layer grid-coordinate bounding box of the accumulated multi-pin net tree
/// (`0 B/cell` permanent memory; enables an `O(nl)` admissible octile heuristic).
#[derive(Copy, Clone, Debug)]
struct LayerBbox {
    min_x: u32,
    max_x: u32,
    min_y: u32,
    max_y: u32,
    populated: bool,
}

impl LayerBbox {
    const EMPTY: Self = Self {
        min_x: u32::MAX,
        max_x: 0,
        min_y: u32::MAX,
        max_y: 0,
        populated: false,
    };

    #[inline]
    fn include(&mut self, x: u32, y: u32) {
        if !self.populated {
            self.min_x = x;
            self.max_x = x;
            self.min_y = y;
            self.max_y = y;
            self.populated = true;
        } else {
            self.min_x = self.min_x.min(x);
            self.max_x = self.max_x.max(x);
            self.min_y = self.min_y.min(y);
            self.max_y = self.max_y.max(y);
        }
    }
}

#[inline]
fn octile_dist_to_tree(
    c: Cell,
    tree_bboxes: &[LayerBbox],
    ortho_cost: u32,
    diag_cost: u32,
    via_cost: u32,
) -> u32 {
    let mut best = u32::MAX;
    for (l_idx, bb) in tree_bboxes.iter().enumerate() {
        if !bb.populated {
            continue;
        }
        let dx = if c.x < bb.min_x {
            bb.min_x - c.x
        } else {
            c.x.saturating_sub(bb.max_x)
        };
        let dy = if c.y < bb.min_y {
            bb.min_y - c.y
        } else {
            c.y.saturating_sub(bb.max_y)
        };
        let dmin = dx.min(dy);
        let dmax = dx.max(dy);
        let planar = dmin
            .saturating_mul(diag_cost)
            .saturating_add((dmax - dmin).saturating_mul(ortho_cost));
        let layer_pen = if c.l as usize == l_idx { 0 } else { via_cost };
        best = best.min(planar.saturating_add(layer_pen));
    }
    best
}

/// Standard `O(C^2)` Prim's MST ordering of disconnected pad components via
/// [`pcb_core::prim_mst_order`], starting at `start_comp`.
fn prim_mst_component_order(
    pads: &[&Pad],
    components: &[SeededComponent],
    start_comp: usize,
) -> Vec<usize> {
    prim_mst_order(components.len(), start_comp, |ci, cj| {
        let mut best = f64::INFINITY;
        for &pi in &components[ci].local_pads {
            for &pj in &components[cj].local_pads {
                best = best.min(pads[pi].position.distance_nm(pads[pj].position));
            }
        }
        best
    })
}

#[inline]
fn history_increment(iter: u32) -> u32 {
    250u32.saturating_add(iter.saturating_mul(100))
}

pub(crate) struct GridRunOutcome {
    pub(crate) solution: RoutingSolution,
    pub(crate) iterations: u32,
    pub(crate) debug: DebugOverlay,
    pub(crate) pathfinder_ms: f64,
    pub(crate) emit_ms: f64,
    pub(crate) debug_overlay_ms: f64,
    pub(crate) pops: u64,
    pub(crate) pushes: u64,
    pub(crate) ripups: u64,
}

impl<'a> GridEngine<'a> {
    #[expect(clippy::too_many_arguments)]
    fn collect_route_conflicts(
        geom: GridGeom,
        occ_track: &[u16],
        occ_via: &[u16],
        occ_diag_slash: &[u16],
        occ_diag_bslash: &[u16],
        route: &NetRoute,
        congested_cells: &mut Vec<u32>,
        congested_diag: &mut Vec<u32>,
    ) {
        for &idx in &route.track_cells {
            if occ_track[idx] > 1 {
                congested_cells.push(idx as u32);
            }
        }
        for &idx in &route.stub_check_cells {
            if occ_track[idx] > 1 {
                congested_cells.push(idx as u32);
            }
        }
        for &sq in &route.diag_slash_cells {
            if occ_diag_slash[sq] > 1 {
                congested_diag.push(sq as u32);
            }
        }
        for &sq in &route.diag_bslash_cells {
            if occ_diag_bslash[sq] > 1 {
                congested_diag.push(sq as u32);
            }
        }
        for &(vx, vy, l_lo, l_hi) in &route.vias {
            for l in l_lo..=l_hi {
                let id = geom.idx(vx, vy, l);
                if occ_via[id] > 1 {
                    congested_cells.push(id as u32);
                }
            }
        }
        for &(pos, _, l_lo, l_hi) in &route.seeded_vias {
            let (vx, vy) = geom.snap_point(pos);
            for l in l_lo..=l_hi {
                let id = geom.idx(vx, vy, l);
                if occ_via[id] > 1 {
                    congested_cells.push(id as u32);
                }
            }
        }
    }

    fn collect_necked_stub_conflicts(
        &self,
        route: &NetRoute,
        routes: &[Option<NetRoute>],
        self_slot: usize,
        congested_cells: &mut Vec<u32>,
    ) {
        for check in &route.necked_stub_checks {
            let start = congested_cells.len();
            for &idx in &check.cells {
                if self.occ_track[idx] > 1 {
                    congested_cells.push(idx as u32);
                }
            }
            if congested_cells.len() != start
                && !self.necked_stub_conflicts_with_routes(
                    route.net_id,
                    &route.stub_segments[check.stub_idx],
                    routes,
                    self_slot,
                )
            {
                congested_cells.truncate(start);
            }
        }
    }

    /// Build an initial ripupable [`NetRoute`] from `existing_tracks`/`existing_vias` for `net_id`
    /// when `seed.allow_ripup == true` and the net is already fully connected.
    fn build_initial_ripup_route(&self, net_id: NetId) -> Result<Option<NetRoute>, RouteError> {
        let net_tracks: Vec<Track> = self
            .ripup_tracks
            .iter()
            .filter(|t| t.net == net_id)
            .cloned()
            .collect();
        let net_vias: Vec<Via> = self
            .ripup_vias
            .iter()
            .filter(|v| v.net == net_id)
            .cloned()
            .collect();
        if net_tracks.is_empty() && net_vias.is_empty() {
            return Ok(None);
        }

        let pad_indices = self.pad_obstacles.pad_indices(net_id);
        let pads: Vec<&Pad> = pad_indices
            .iter()
            .map(|&idx| &self.board.pads[idx])
            .collect();
        let components = build_net_components(
            self.board,
            net_id,
            &pads,
            &self.fixed_copper.tracks,
            &self.fixed_copper.vias,
            &self.plane_trunks,
            &net_tracks,
            &net_vias,
        );
        if components.len() > 1 {
            // Incomplete existing route: rip up immediately and route cleanly on iteration 1.
            return Ok(None);
        }

        let rule_idx = self.rule_index_for_net(net_id);
        let active_w = self.rule_halos[rule_idx].trace_width;
        let mut stub_segments: Vec<StubSegment> = Vec::with_capacity(net_tracks.len());
        let mut stub_check_cells: Vec<usize> = Vec::new();
        let mut necked_stub_checks: Vec<NeckedStubCheck> = Vec::new();
        for tr in &net_tracks {
            let l = resolve_layer_index(self.board, tr.layer)?;
            let stub_seg = StubSegment {
                seg: tr.segment(),
                layer: l,
                width: tr.width,
            };
            let stub_idx = stub_segments.len();
            stub_segments.push(stub_seg);
            self.record_stub_check_cells(
                &stub_seg,
                stub_idx,
                active_w,
                &mut stub_check_cells,
                &mut necked_stub_checks,
            );
        }
        stub_check_cells.sort_unstable();
        stub_check_cells.dedup();

        let mut seeded_vias: Vec<(Point, Nm, u8, u8)> = Vec::with_capacity(net_vias.len());
        for v in &net_vias {
            let (lo, hi) = resolve_via_span_indices(self.board, v)?;
            seeded_vias.push((v.position, v.diameter, lo, hi));
        }

        Ok(Some(NetRoute {
            net_id,
            rule_idx,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments,
            stub_check_cells,
            necked_stub_checks,
            seeded_vias,
            seeded_geometry: Some((net_tracks, net_vias)),
        }))
    }

    pub(crate) fn run(
        &mut self,
        mut observer: Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<GridRunOutcome, RouteError> {
        let pf_start = ElapsedTimer::start();
        check_cancelled(&observer)?;
        if wants_events(&observer) {
            emit_event(
                &mut observer,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                },
            )?;
        }

        // Order nets by ascending bounding-box span (shorter nets first, longer nets adapt),
        // skipping any net listed in `RouteSeed::skip_nets`.
        let mut net_order: Vec<NetId> = self
            .board
            .nets
            .iter()
            .filter(|n| {
                self.skip_nets.binary_search(&n.id).is_err()
                    && self.pad_obstacles.pad_indices(n.id).len() >= 2
            })
            .map(|n| n.id)
            .collect();
        net_order
            .sort_by_key(|&id| net_bbox_perimeter(self.board, self.pad_obstacles.pad_indices(id)));

        let mut routes: Vec<Option<NetRoute>> = vec![None; net_order.len()];
        if !self.ripup_tracks.is_empty() || !self.ripup_vias.is_empty() {
            for (ni, &net_id) in net_order.iter().enumerate() {
                check_cancelled(&observer)?;
                if let Some(seeded_route) = self.build_initial_ripup_route(net_id)? {
                    if wants_events(&observer)
                        && let Some((ref tracks, ref vias)) = seeded_route.seeded_geometry
                    {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRouted {
                                net: net_id,
                                tracks: tracks.clone(),
                                vias: vias.clone(),
                            },
                        )?;
                    }
                    self.stamp_net(&seeded_route, 1);
                    routes[ni] = Some(seeded_route);
                }
            }
        }
        let mut best_key: Option<(usize, usize)> = None;
        let mut best_routes: Option<Vec<Option<NetRoute>>> = None;
        let mut converged = false;
        let mut iterations = 0u32;

        for iter in 1..=self.cfg.max_iterations {
            check_cancelled(&observer)?;
            iterations = iter;
            if wants_events(&observer) {
                let mut conflicting_nets = 0usize;
                let mut unrouted_nets = 0usize;
                for (ni, &net_id) in net_order.iter().enumerate() {
                    match &routes[ni] {
                        None => unrouted_nets += 1,
                        Some(existing) => {
                            let rule_idx = self.rule_index_for_net(net_id);
                            let needs_delta = self.needs_pairwise_delta(rule_idx);
                            if needs_delta {
                                self.apply_annular_net_deltas(&routes, ni, rule_idx);
                            }
                            if self.has_conflict(existing, &routes, ni) {
                                conflicting_nets += 1;
                            }
                            if needs_delta {
                                self.rollback_annular_net_deltas();
                            }
                        }
                    }
                }
                emit_event(
                    &mut observer,
                    RouteEvent::IterationStarted {
                        iteration: iter,
                        conflicting_nets,
                        unrouted_nets,
                    },
                )?;
            }

            // Escalate present-congestion penalty each PathFinder iteration.
            let present_penalty: u32 = 400u32.saturating_add((iter - 1).saturating_mul(350));
            let mut any_rerouted = false;

            for (ni, &net_id) in net_order.iter().enumerate() {
                check_cancelled(&observer)?;
                let rule_idx = self.rule_index_for_net(net_id);
                let needs_delta = self.needs_pairwise_delta(rule_idx);
                if needs_delta {
                    self.apply_annular_net_deltas(&routes, ni, rule_idx);
                }

                let needs_route = match &routes[ni] {
                    None => true,
                    Some(existing) => self.has_conflict(existing, &routes, ni),
                };
                if !needs_route {
                    if needs_delta {
                        self.rollback_annular_net_deltas();
                    }
                    continue;
                }
                any_rerouted = true;

                if let Some(old) = routes[ni].take() {
                    self.ripups += 1;
                    self.stamp_net(&old, -1);
                    if wants_events(&observer)
                        && let Err(err) =
                            emit_event(&mut observer, RouteEvent::NetRippedUp { net: net_id })
                    {
                        if needs_delta {
                            self.rollback_annular_net_deltas();
                        }
                        return Err(err);
                    }
                }

                let routed_res = self.route_net(net_id, present_penalty, observer.as_deref());
                if needs_delta {
                    self.rollback_annular_net_deltas();
                }
                let routed = routed_res?;
                self.stamp_net(&routed, 1);
                if wants_events(&observer) {
                    let mut tmp = RoutingSolution::new();
                    self.emit_net_geometry(&routed, &mut tmp);
                    emit_event(
                        &mut observer,
                        RouteEvent::NetRouted {
                            net: net_id,
                            tracks: tmp.tracks,
                            vias: tmp.vias,
                        },
                    )?;
                }
                routes[ni] = Some(routed);
            }

            // Check convergence across all nets (cells, stubs, and diagonal edges), temporarily
            // applying outer annular deltas for nets exceeding the base rule so all conflicts
            // are detected and escalate PathFinder history symmetrically.
            let mut congested_cells = std::mem::take(&mut self.congested_cells);
            let mut congested_diag = std::mem::take(&mut self.congested_diag);
            congested_cells.clear();
            congested_diag.clear();
            let geom = self.geom;
            for slot in 0..routes.len() {
                let Some(rule_idx) = routes[slot].as_ref().map(|r| r.rule_idx) else {
                    continue;
                };
                let needs_delta = self.needs_pairwise_delta(rule_idx);
                if needs_delta {
                    self.apply_annular_net_deltas(&routes, slot, rule_idx);
                }
                if let Some(route) = &routes[slot] {
                    Self::collect_route_conflicts(
                        geom,
                        &self.occ_track,
                        &self.occ_via,
                        &self.occ_diag_slash,
                        &self.occ_diag_bslash,
                        route,
                        &mut congested_cells,
                        &mut congested_diag,
                    );
                    self.collect_necked_stub_conflicts(route, &routes, slot, &mut congested_cells);
                }
                if needs_delta {
                    self.rollback_annular_net_deltas();
                }
            }
            self.congested_cells = congested_cells;
            self.congested_diag = congested_diag;

            if (self.congested_cells.is_empty() && self.congested_diag.is_empty()) || !any_rerouted
            {
                converged = true;
                break;
            }

            let hist_inc = history_increment(iter);
            self.congested_cells.sort_unstable();
            self.congested_cells.dedup();
            for &idx in &self.congested_cells {
                self.history[idx as usize] = self.history[idx as usize].saturating_add(hist_inc);
            }
            self.congested_diag.sort_unstable();
            self.congested_diag.dedup();
            for &sq in &self.congested_diag {
                self.history_diag[sq as usize] =
                    self.history_diag[sq as usize].saturating_add(hist_inc);
            }

            // Retain the lowest-conflict non-converged iteration snapshot so `max_iterations`
            // expiry emits the best observed state (zero clone overhead on converged runs).
            let conflict_score = self
                .congested_cells
                .len()
                .saturating_add(self.congested_diag.len());
            let size_score: usize = routes
                .iter()
                .flatten()
                .map(|r| r.track_cells.len().saturating_add(r.vias.len()))
                .sum();
            let key = (conflict_score, size_score);
            if best_key.is_none_or(|prev| key < prev) {
                best_key = Some(key);
                best_routes = Some(routes.clone());
            }
        }

        if !converged && let Some(retained) = best_routes {
            routes = retained;
        }
        let pathfinder_ms = pf_start.elapsed_ms();

        // Convert grid routes into simplified continuous geometry (`Track` + `Via`),
        // preserving all locked/fixed seeded copper verbatim.
        let emit_start = ElapsedTimer::start();
        let mut solution = RoutingSolution::new();
        for it in &self.fixed_copper.tracks {
            solution.tracks.push(it.track.clone());
        }
        for iv in &self.fixed_copper.vias {
            solution.vias.push(iv.via.clone());
        }
        for route in routes.into_iter().flatten() {
            if let Some((tracks, vias)) = route.seeded_geometry {
                solution.tracks.extend(tracks);
                solution.vias.extend(vias);
            } else {
                self.emit_net_geometry(&route, &mut solution);
            }
        }
        let emit_ms = emit_start.elapsed_ms();

        let (debug, debug_overlay_ms) = if self.cfg.emit_debug_overlay {
            let dbg_start = ElapsedTimer::start();
            let overlay = self.build_debug_overlay();
            (overlay, dbg_start.elapsed_ms())
        } else {
            (DebugOverlay::new(), 0.0)
        };

        Ok(GridRunOutcome {
            solution,
            iterations,
            debug,
            pathfinder_ms,
            emit_ms,
            debug_overlay_ms,
            pops: self.pops,
            pushes: self.pushes,
            ripups: self.ripups,
        })
    }

    pub(crate) fn route_net(
        &mut self,
        net_id: NetId,
        present_penalty: u32,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<NetRoute, RouteError> {
        let rule_idx = self.rule_index_for_net(net_id);
        let empty_route = || NetRoute {
            net_id,
            rule_idx,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        let pad_indices: Vec<usize> = self.pad_obstacles.pad_indices(net_id).to_vec();
        let pads: Vec<&'a Pad> = pad_indices
            .iter()
            .map(|&idx| &self.board.pads[idx])
            .collect();
        if pads.len() < 2 {
            return Ok(empty_route());
        }

        // Pre-group directly touching same-net pads, fixed tracks/vias, and Plane Trunks into
        // initial connected components under the exact 10 nm Electrical Contact rule.
        let components = build_net_components(
            self.board,
            net_id,
            &pads,
            &self.fixed_copper.tracks,
            &self.fixed_copper.vias,
            &self.plane_trunks,
            &[],
            &[],
        );
        if components.len() < 2 {
            return Ok(empty_route());
        }

        self.pad_obstacles
            .begin_net(self.geom, self.board, net_id)?;
        self.fixed_copper.begin_net(self.geom, self.board, net_id);
        let res = self.route_net_components(
            net_id,
            rule_idx,
            &pad_indices,
            &pads,
            &components,
            present_penalty,
            observer,
        );
        self.antipad_grid.rollback_temp_vias();
        self.fixed_copper.end_net(self.geom, self.board, net_id);
        self.pad_obstacles.end_net(self.geom, self.board, net_id);
        res
    }

    #[inline]
    fn stamp_tree_cell(&mut self, id: usize, epoch: u32, tree_bboxes: &mut [LayerBbox]) {
        if self.tree_gen[id] != epoch {
            self.tree_gen[id] = epoch;
            let c = self.geom.cell_of(id);
            tree_bboxes[c.l as usize].include(c.x, c.y);
        }
    }

    #[expect(clippy::too_many_arguments)]
    fn route_net_components(
        &mut self,
        net_id: NetId,
        rule_idx: usize,
        pad_indices: &[usize],
        pads: &[&Pad],
        components: &[SeededComponent],
        present_penalty: u32,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<NetRoute, RouteError> {
        let active_w = self.rule_halos[rule_idx].trace_width;
        let active_clr = self.rule_halos[rule_idx].clearance;

        // Start the tree from a component carrying a PlaneTrunk (if any) so large trunk regions
        // are stamped into `tree_gen` (O(1) target check) rather than pushed into the A* heap.
        let start_comp = components
            .iter()
            .position(|c| !c.trunk_indices.is_empty())
            .unwrap_or(0);
        let order = prim_mst_component_order(pads, components, start_comp);

        let tree_epoch = self.next_tree_epoch();
        let mut tree_bboxes = [LayerBbox::EMPTY; 256];
        let nl_usize = self.geom.nl as usize;
        let mut tier3_tree_cells: Vec<u32> = Vec::new();
        let mut pad_entries: Vec<ResolvedPadEntry> = Vec::new();

        // Stamp starting component's resolved entry cells, fixed copper, and Plane Trunks.
        let (start_cells, start_tier3) = self.resolve_component_entries(
            net_id,
            active_w,
            active_clr,
            pad_indices,
            &components[order[0]],
            &mut pad_entries,
        );
        for &id in &start_cells {
            self.stamp_tree_cell(id, tree_epoch, &mut tree_bboxes[..nl_usize]);
        }
        self.stamp_component_seeded_targets(
            &components[order[0]],
            net_id,
            active_w,
            active_clr,
            tree_epoch,
            &mut tree_bboxes[..nl_usize],
        );
        for &t3 in &start_tier3 {
            tier3_tree_cells.push(t3 as u32);
        }

        let mut paths: Vec<Vec<Cell>> = Vec::new();
        let mut track_cells: Vec<usize> = Vec::new();
        let mut diag_slash_cells: Vec<usize> = Vec::new();
        let mut diag_bslash_cells: Vec<usize> = Vec::new();
        let mut vias: Vec<(u32, u32, u8, u8)> = Vec::new();

        for &comp_idx in &order[1..] {
            let (comp_cells, comp_tier3) = self.resolve_component_entries(
                net_id,
                active_w,
                active_clr,
                pad_indices,
                &components[comp_idx],
                &mut pad_entries,
            );
            // Reversed A*: seed heap only with `comp_cells` (~1–12 cells) and stop in `O(1)`
            // upon hitting any cell stamped in `tree_gen == tree_epoch`.
            let comp_tier3_u32: Vec<u32> = comp_tier3.iter().map(|&id| id as u32).collect();
            let path = self.astar_search_to_tree(
                net_id,
                &comp_cells,
                &comp_tier3_u32,
                tree_epoch,
                &tree_bboxes[..nl_usize],
                &tier3_tree_cells,
                active_w,
                active_clr,
                present_penalty,
                observer,
            )?;

            for w in path.windows(2) {
                let a = w[0];
                let b = w[1];
                if a.l != b.l {
                    let span = if self.board.rules.allow_blind_buried_vias {
                        (a.l.min(b.l), a.l.max(b.l))
                    } else {
                        (0, self.geom.nl - 1)
                    };
                    let (merged_lo, merged_hi, already_stamped) =
                        merge_coaxial_via(&mut vias, a.x, a.y, span);

                    // Stamp every track-unblocked spanned cell `(a.x, a.y, sl)` in
                    // `merged_lo..=merged_hi` into `tree_gen` so subsequent inner-layer pins
                    // can tap this via barrel at `g = 0` with zero extra vias.
                    for sl in merged_lo..=merged_hi {
                        let sidx = self.idx(a.x, a.y, sl);
                        if !self.is_track_cell_statically_blocked(a.x, a.y, sl, sidx, active_w)
                            && !self.pad_obstacles.is_track_blocked(
                                self.geom,
                                self.board,
                                &self.pad_trees,
                                self.max_clr,
                                sidx,
                                net_id,
                                active_w,
                                active_clr,
                            )
                            && !self.fixed_copper.is_track_blocked(
                                self.geom, self.board, sidx, net_id, active_w, active_clr,
                            )
                        {
                            self.stamp_tree_cell(sidx, tree_epoch, &mut tree_bboxes[..nl_usize]);
                        }
                    }

                    // Block adjacent cells within drill diameter on the newly covered layers in
                    // `merged_lo..=merged_hi` so subsequent components cannot place an
                    // overlapping-span drill hole while still allowing disjoint blind/buried vias.
                    self.pad_obstacles.stamp_temp_via_halo(
                        self.geom,
                        &self.halo_via_drill,
                        (a.x, a.y),
                        (merged_lo, merged_hi),
                        &already_stamped,
                    )?;
                    self.antipad_grid.stamp_temp_via(
                        self.geom,
                        self.board,
                        a.x,
                        a.y,
                        merged_lo,
                        merged_hi,
                        &already_stamped,
                        net_id,
                    );
                } else if a.x != b.x && a.y != b.y {
                    let sx = a.x.min(b.x);
                    let sy = a.y.min(b.y);
                    let sq = self.idx(sx, sy, a.l);
                    if (a.x < b.x) == (a.y < b.y) {
                        diag_slash_cells.push(sq);
                    } else {
                        diag_bslash_cells.push(sq);
                    }
                }
            }
            for &cell in &path {
                let id = self.idx(cell.x, cell.y, cell.l);
                if !self.layer_track_disallowed[cell.l as usize] {
                    self.stamp_tree_cell(id, tree_epoch, &mut tree_bboxes[..nl_usize]);
                    track_cells.push(id);
                }
            }
            for &id in &comp_cells {
                self.stamp_tree_cell(id, tree_epoch, &mut tree_bboxes[..nl_usize]);
            }
            self.stamp_component_seeded_targets(
                &components[comp_idx],
                net_id,
                active_w,
                active_clr,
                tree_epoch,
                &mut tree_bboxes[..nl_usize],
            );
            for &t3 in &comp_tier3 {
                tier3_tree_cells.push(t3 as u32);
            }
            paths.push(path);
        }

        track_cells.sort_unstable();
        track_cells.dedup();
        diag_slash_cells.sort_unstable();
        diag_slash_cells.dedup();
        diag_bslash_cells.sort_unstable();
        diag_bslash_cells.dedup();
        vias.sort_unstable();
        vias.dedup();

        let computed =
            self.compute_contact_only_stubs(net_id, active_w, &paths, &vias, &pad_entries);

        Ok(NetRoute {
            net_id,
            rule_idx,
            paths,
            track_cells,
            diag_slash_cells,
            diag_bslash_cells,
            vias,
            stub_segments: computed.stub_segments,
            stub_check_cells: computed.stub_check_cells,
            necked_stub_checks: computed.necked_stub_checks,
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        })
    }

    /// Stamp unblocked grid cells contacting a component's fixed tracks, fixed vias, and
    /// legal drop-via cells inside its **Plane Trunks** into `tree_gen` / `tree_bboxes`.
    fn stamp_component_seeded_targets(
        &mut self,
        comp: &SeededComponent,
        active_net: NetId,
        active_w: Nm,
        active_clr: Nm,
        tree_epoch: u32,
        tree_bboxes: &mut [LayerBbox],
    ) {
        let active_half_t = active_w.half_f64();

        // 1. Same-net fixed tracks (tap any track-unblocked grid cell in direct copper contact).
        for &fti in &comp.fixed_track_indices {
            let l = self.fixed_copper.tracks[fti].layer_idx;
            if self.layer_track_disallowed[l as usize] {
                continue;
            }
            let seg = self.fixed_copper.tracks[fti].track.segment();
            let reach = self.fixed_copper.tracks[fti].track.width.half_f64() + active_half_t;
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(seg.bbox(), reach);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = self.cell_point(x, y);
                    if point_to_segment_distance_nm(pt, seg) <= reach + CONTACT_EPS_NM {
                        let id = self.idx(x, y, l);
                        if !self.is_track_cell_statically_blocked(x, y, l, id, active_w)
                            && !self.pad_obstacles.is_track_blocked(
                                self.geom,
                                self.board,
                                &self.pad_trees,
                                self.max_clr,
                                id,
                                active_net,
                                active_w,
                                active_clr,
                            )
                            && !self.fixed_copper.is_track_blocked(
                                self.geom, self.board, id, active_net, active_w, active_clr,
                            )
                        {
                            self.stamp_tree_cell(id, tree_epoch, tree_bboxes);
                        }
                    }
                }
            }
        }

        // 2. Same-net fixed vias (tap on any routable spanned layer in direct copper contact).
        for &fvi in &comp.fixed_via_indices {
            let pos = self.fixed_copper.vias[fvi].via.position;
            let lo = self.fixed_copper.vias[fvi].lo;
            let hi = self.fixed_copper.vias[fvi].hi;
            let reach = self.fixed_copper.vias[fvi].via.diameter.half_f64() + active_half_t;
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(Rect::new(pos, pos), reach);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    if self.cell_point(x, y).distance_nm(pos) <= reach + CONTACT_EPS_NM {
                        for l in lo..=hi {
                            if self.layer_track_disallowed[l as usize] {
                                continue;
                            }
                            let id = self.idx(x, y, l);
                            if !self.is_track_cell_statically_blocked(x, y, l, id, active_w)
                                && !self.pad_obstacles.is_track_blocked(
                                    self.geom,
                                    self.board,
                                    &self.pad_trees,
                                    self.max_clr,
                                    id,
                                    active_net,
                                    active_w,
                                    active_clr,
                                )
                                && !self.fixed_copper.is_track_blocked(
                                    self.geom, self.board, id, active_net, active_w, active_clr,
                                )
                            {
                                self.stamp_tree_cell(id, tree_epoch, tree_bboxes);
                            }
                        }
                    }
                }
            }
        }

        // 3. Plane Trunks (stamp legal drop-via cells, plus track-reachable cells on non-Power
        //    layers, `(x, y, trunk_l)` inside `trunk.polygons`).
        let allow_bb = self.board.rules.allow_blind_buried_vias;
        let nl = self.geom.nl;
        let mut trunk_cells: Vec<usize> = Vec::new();
        for &ti in &comp.trunk_indices {
            let trunk_l = self.plane_trunks[ti].layer_idx;
            let trunk_track_allowed = !self.layer_track_disallowed[trunk_l as usize];
            for poly in &self.plane_trunks[ti].trunk.polygons {
                if !poly.is_valid() {
                    continue;
                }
                let indexed = pcb_core::spatial::IndexedFilledPolygon::new(poly);
                let Some(bbox) = indexed.bbox() else {
                    continue;
                };
                let (x0, x1, y0, y1) = self.geom.bbox_cell_range(bbox, 0.0);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let id = self.idx(x, y, trunk_l);
                        let via_ok = if allow_bb {
                            !self.is_static_via_blocked(id)
                                && !self.pad_obstacles.is_via_blocked(
                                    self.geom,
                                    self.board,
                                    &self.pad_trees,
                                    self.max_clr,
                                    id,
                                    active_net,
                                    active_clr,
                                )
                                && !self.fixed_copper.is_via_blocked(
                                    self.geom, self.board, id, active_net, active_clr,
                                )
                        } else {
                            (0..nl).all(|sl| {
                                let sid = self.idx(x, y, sl);
                                !self.is_static_via_blocked(sid)
                                    && !self.pad_obstacles.is_via_blocked(
                                        self.geom,
                                        self.board,
                                        &self.pad_trees,
                                        self.max_clr,
                                        sid,
                                        active_net,
                                        active_clr,
                                    )
                                    && !self.fixed_copper.is_via_blocked(
                                        self.geom, self.board, sid, active_net, active_clr,
                                    )
                            })
                        };
                        let track_ok = trunk_track_allowed
                            && !self.is_track_cell_statically_blocked(x, y, trunk_l, id, active_w)
                            && !self.pad_obstacles.is_track_blocked(
                                self.geom,
                                self.board,
                                &self.pad_trees,
                                self.max_clr,
                                id,
                                active_net,
                                active_w,
                                active_clr,
                            )
                            && !self.fixed_copper.is_track_blocked(
                                self.geom, self.board, id, active_net, active_w, active_clr,
                            );
                        if !via_ok && !track_ok {
                            continue;
                        }
                        let pt = self.cell_point(x, y);
                        if indexed.outer().contains_point(pt)
                            && !indexed.holes().iter().any(|h| h.contains_point(pt))
                        {
                            trunk_cells.push(id);
                        }
                    }
                }
            }
        }
        for id in trunk_cells {
            self.stamp_tree_cell(id, tree_epoch, tree_bboxes);
        }
    }

    fn resolve_component_entries(
        &self,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
        pad_indices: &[usize],
        component: &SeededComponent,
        all_entries: &mut Vec<ResolvedPadEntry>,
    ) -> (Vec<usize>, Vec<usize>) {
        let start = all_entries.len();
        for &local_idx in &component.local_pads {
            let pad_idx = pad_indices[local_idx];
            self.resolve_pad_entries_for_pad(net_id, active_w, active_clr, pad_idx, all_entries);
        }
        let mut cells: Vec<usize> = all_entries[start..].iter().map(|e| e.cell_idx).collect();
        cells.sort_unstable();
        cells.dedup();

        let mut tier3: Vec<usize> = all_entries[start..]
            .iter()
            .filter(|e| e.is_tier3)
            .map(|e| e.cell_idx)
            .collect();
        tier3.sort_unstable();
        tier3.dedup();
        (cells, tier3)
    }

    /// Three-tier legal pad entry resolver for a single pad with cross-layer width-first
    /// **Neckdown** (ADR-0014):
    /// 1. **Tier 1 (full `active_w`):** Unblocked grid cells directly achieving **Electrical Contact**
    ///    with the pad copper (preferring cells strictly on/inside the pad copper before track-endcap
    ///    reach).
    /// 2. **Tier 2 (cross-layer width-first down `Board::neckdown_width_ladder`):** Nearest clear
    ///    full-`active_w`-legal handoff cells within the per-pad dynamic search radius and
    ///    `cfg.max_neckdown_length` whose straight stub `pt -> pad.position` passes exact clearance
    ///    checks at `candidate_w` against board edges, `tracks`-blocking **Keepouts**, fixed copper,
    ///    and foreign pads. Full `active_w` (Tier 1, then Tier 2) is evaluated across all routable
    ///    layers of the pad before stepping down the width ladder.
    /// 3. **Tier 3 (only if even `floor` finds no full-`active_w`-legal handoff cell across all
    ///    routable layers):** Nearest snapped cell `(gx, gy, l)` marked `is_tier3 = true` with
    ///    `stub_width = floor` to preserve routability on pinched or overhanging pads (ADR-0001).
    fn resolve_pad_entries_for_pad(
        &self,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
        pad_idx: usize,
        out: &mut Vec<ResolvedPadEntry>,
    ) {
        let pad = &self.board.pads[pad_idx];
        let active_half_t = active_w.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + active_half_t;
        let pitch_f = self.geom.pitch as f64;
        let max_neck_f = self.cfg.max_neckdown_length.0.max(0) as f64;
        let req_r = ((active_w.0 + active_clr.0) as f64 / pitch_f).ceil() as i32 + 1;
        let cap_r = (max_neck_f / pitch_f).floor() as i32;
        let tier2_radius = req_r.max(2).min(cap_r.max(2));

        let (gx, gy) = self.snap_point(pad.position);
        let (t1_x0, t1_x1, t1_y0, t1_y1) = self.geom.bbox_cell_range(pad.bbox(), active_half_t);

        let ladder = self.board.neckdown_width_ladder(net_id, pad);
        let floor = *ladder.last().unwrap_or(&active_w);

        let start_len = out.len();
        let mut tier1_endcap_entries: Vec<ResolvedPadEntry> = Vec::new();
        let mut tier2_candidates: Vec<(f64, usize)> = Vec::new();

        // Pass 1: Evaluate full `active_w` (Tier 1, then Tier 2) across ALL routable layers
        // before considering any neckdown step.
        for l in 0..self.geom.nl {
            let lid = self.board.layers[l as usize].id;
            if !pad.layers.contains(lid) || self.layer_track_disallowed[l as usize] {
                continue;
            }
            let layer_start = out.len();
            tier1_endcap_entries.clear();

            for y in t1_y0..=t1_y1 {
                for x in t1_x0..=t1_x1 {
                    let cell_idx = self.idx(x, y, l);
                    if self.is_track_cell_statically_blocked(x, y, l, cell_idx, active_w)
                        || self.pad_obstacles.is_track_blocked(
                            self.geom,
                            self.board,
                            &self.pad_trees,
                            self.max_clr,
                            cell_idx,
                            net_id,
                            active_w,
                            active_clr,
                        )
                        || self.fixed_copper.is_track_blocked(
                            self.geom, self.board, cell_idx, net_id, active_w, active_clr,
                        )
                    {
                        continue;
                    }
                    let pt = self.cell_point(x, y);
                    let d = point_to_pad_distance_nm(pt, pad);
                    if d <= CONTACT_EPS_NM {
                        out.push(ResolvedPadEntry {
                            pad_idx,
                            cell_idx,
                            is_tier3: false,
                            stub_width: active_w,
                        });
                    } else if d <= active_half_t
                        && self.is_stub_clear(
                            Segment::new(pt, pad.position),
                            l,
                            net_id,
                            active_w,
                            active_clr,
                            edge_t,
                        )
                    {
                        tier1_endcap_entries.push(ResolvedPadEntry {
                            pad_idx,
                            cell_idx,
                            is_tier3: false,
                            stub_width: active_w,
                        });
                    }
                }
            }
            if out.len() == layer_start && !tier1_endcap_entries.is_empty() {
                out.extend_from_slice(&tier1_endcap_entries);
            }
            if out.len() > layer_start {
                continue;
            }

            // Tier 2 at full `active_w`: unblocked full-`active_w`-legal handoff cells within
            // `tier2_radius` pitches and `max_neckdown_length`, restricted to the nearest clear
            // ring (`<= min_dist + 0.5 * pitch`).
            self.collect_tier2_entries_on_layer(
                net_id,
                active_w,
                active_clr,
                active_w,
                edge_t,
                pad_idx,
                Cell { x: gx, y: gy, l },
                tier2_radius,
                max_neck_f,
                &mut tier2_candidates,
                out,
            );
        }

        // Pass 2 (Neckdown): Only when full `active_w` found no legal Tier-1 or Tier-2 entry on
        // any routable layer, step strictly widest-first down `ladder` across all routable layers.
        // Every candidate handoff cell must still pass full-`active_w` legality; only the stub
        // segment `pt -> pad.position` is checked at `candidate_w`.
        if out.len() == start_len {
            for &candidate_w in &ladder[1..] {
                let cand_edge_t = self.board.rules.edge_clearance.0 as f64 + candidate_w.half_f64();
                for l in 0..self.geom.nl {
                    let lid = self.board.layers[l as usize].id;
                    if !pad.layers.contains(lid) || self.layer_track_disallowed[l as usize] {
                        continue;
                    }
                    self.collect_tier2_entries_on_layer(
                        net_id,
                        active_w,
                        active_clr,
                        candidate_w,
                        cand_edge_t,
                        pad_idx,
                        Cell { x: gx, y: gy, l },
                        tier2_radius,
                        max_neck_f,
                        &mut tier2_candidates,
                        out,
                    );
                }
                if out.len() > start_len {
                    break;
                }
            }
        }

        // Tier 3 unverified fallback only when even `floor` found no full-`active_w`-legal handoff
        // cell within `max_neckdown_length` across all routable layers.
        if out.len() == start_len {
            for l in 0..self.geom.nl {
                let lid = self.board.layers[l as usize].id;
                if pad.layers.contains(lid) && !self.layer_track_disallowed[l as usize] {
                    out.push(ResolvedPadEntry {
                        pad_idx,
                        cell_idx: self.idx(gx, gy, l),
                        is_tier3: true,
                        stub_width: floor,
                    });
                }
            }
            if out.len() == start_len {
                for l in 0..self.geom.nl {
                    let lid = self.board.layers[l as usize].id;
                    if pad.layers.contains(lid) {
                        out.push(ResolvedPadEntry {
                            pad_idx,
                            cell_idx: self.idx(gx, gy, l),
                            is_tier3: true,
                            stub_width: floor,
                        });
                    }
                }
            }
        }
    }

    /// Scan full-`active_w`-legal Tier-2 handoff cells on `center.l` around `(center.x, center.y)`
    /// within `tier2_radius` pitches and `max_neck_f` nm, verifying stub clearance at `candidate_w`
    /// and emitting the nearest clear ring (`<= min_dist + 0.5 * pitch`).
    #[expect(clippy::too_many_arguments)]
    fn collect_tier2_entries_on_layer(
        &self,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
        candidate_w: Nm,
        edge_t: f64,
        pad_idx: usize,
        center: Cell,
        tier2_radius: i32,
        max_neck_f: f64,
        candidates: &mut Vec<(f64, usize)>,
        out: &mut Vec<ResolvedPadEntry>,
    ) {
        let pad = &self.board.pads[pad_idx];
        let pitch_f = self.geom.pitch as f64;
        candidates.clear();
        let mut min_dist = f64::INFINITY;
        for dy in -tier2_radius..=tier2_radius {
            for dx in -tier2_radius..=tier2_radius {
                let Some((nx, ny)) = self.offset_xy(center.x, center.y, dx, dy) else {
                    continue;
                };
                let cell_idx = self.idx(nx, ny, center.l);
                if self.is_track_cell_statically_blocked(nx, ny, center.l, cell_idx, active_w)
                    || self.pad_obstacles.is_track_blocked(
                        self.geom,
                        self.board,
                        &self.pad_trees,
                        self.max_clr,
                        cell_idx,
                        net_id,
                        active_w,
                        active_clr,
                    )
                    || self.fixed_copper.is_track_blocked(
                        self.geom, self.board, cell_idx, net_id, active_w, active_clr,
                    )
                {
                    continue;
                }
                let pt = self.cell_point(nx, ny);
                let d = pt.distance_nm(pad.position);
                if d > max_neck_f {
                    continue;
                }
                let seg = Segment::new(pt, pad.position);
                if self.is_stub_clear(seg, center.l, net_id, candidate_w, active_clr, edge_t) {
                    min_dist = min_dist.min(d);
                    candidates.push((d, cell_idx));
                }
            }
        }
        let dist_cutoff = min_dist + 0.5 * pitch_f;
        for &(d, cell_idx) in candidates.iter() {
            if d <= dist_cutoff {
                out.push(ResolvedPadEntry {
                    pad_idx,
                    cell_idx,
                    is_tier3: false,
                    stub_width: candidate_w,
                });
            }
        }
    }

    /// Exact clearance check for a planar segment against all foreign pads (including unflashed
    /// Through-Hole Pad (THT) barrels) on layer `l` via `pad_trees[l]`.
    #[inline]
    fn is_segment_blocked_by_foreign_pad(
        &self,
        seg: Segment,
        l: u8,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
    ) -> bool {
        let active_half_t = active_w.half_f64();
        let lid = self.board.layers[l as usize].id;
        let pad_q = seg.bbox().expand_saturating(Nm(active_w
            .half_ceil()
            .0
            .saturating_add(active_clr.max(self.max_clr).0)
            .saturating_add(4)));
        self.pad_trees[l as usize]
            .query_while(pad_q, |pi| {
                let other = &self.board.pads[pi as usize];
                if other.net == Some(net_id) {
                    return ControlFlow::Continue(());
                }
                let req_clr = self.board.effective_clearance(Some(net_id), other.net).0 as f64;
                let dist = if other.layers.contains(lid) {
                    let shape_d = segment_to_pad_distance_nm(seg, other);
                    if let Some(drill) = other.drill {
                        let drill_d = (point_to_segment_distance_nm(other.position, seg)
                            - drill.half_f64())
                        .max(0.0);
                        shape_d.min(drill_d)
                    } else {
                        shape_d
                    }
                } else if let Some(drill) = other.drill {
                    (point_to_segment_distance_nm(other.position, seg) - drill.half_f64()).max(0.0)
                } else {
                    return ControlFlow::Continue(());
                };
                if dist < active_half_t + req_clr {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// Exact clearance check for a straight Tier-2 off-grid pad stub against board edges,
    /// `tracks`-blocking **Keepouts**, fixed copper, and foreign pads on layer `l`.
    fn is_stub_clear(
        &self,
        seg: Segment,
        l: u8,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
        edge_t: f64,
    ) -> bool {
        if !self.is_segment_board_margin_at_least(seg, edge_t) {
            return false;
        }
        let active_half_t = active_w.half_f64();
        let ko_q = seg
            .bbox()
            .expand_saturating(Nm(active_w.half_ceil().0.saturating_add(4)));
        if self.track_keepout_trees[l as usize]
            .query_while(ko_q, |ki| {
                let ko = &self.board.keepouts[ki as usize];
                if segment_to_keepout_distance_nm(seg, ko) < active_half_t {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }
        if !self
            .fixed_copper
            .is_stub_clear_of_fixed(seg, l, net_id, active_w, self.board)
        {
            return false;
        }
        !self.is_segment_blocked_by_foreign_pad(seg, l, net_id, active_w, active_clr)
    }

    #[expect(clippy::too_many_arguments)]
    fn astar_search_to_tree(
        &mut self,
        active_net: NetId,
        sources: &[usize],
        tier3_source_cells: &[u32],
        tree_epoch: u32,
        tree_bboxes: &[LayerBbox],
        tier3_tree_cells: &[u32],
        active_w: Nm,
        active_clr: Nm,
        present_penalty: u32,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<Vec<Cell>, RouteError> {
        // Immediate 0-step short-circuit if any source cell is already stamped in `tree_gen`.
        for &src in sources {
            if self.tree_gen[src] == tree_epoch {
                return Ok(vec![self.cell_of(src)]);
            }
        }

        self.cur_gen = self.cur_gen.wrapping_add(1);
        if self.cur_gen == 0 {
            self.seen_gen.fill(0);
            self.cur_gen = 1;
        }
        let epoch = self.cur_gen;

        let ortho_cost = self.cfg.ortho_cost;
        let diag_cost = self.cfg.diag_cost;
        let via_cost = self.cfg.via_cost;

        self.heap.clear();
        for &src in sources {
            if self.seen_gen[src] == epoch {
                continue;
            }
            // Charge present occupancy and PathFinder history on the starting entry cell so
            // reversed A* steers away from congested pad-entry cells onto adjacent free cells.
            let occ = self.occ_track[src] as u32;
            let src_g = if occ > 0 {
                occ.saturating_mul(present_penalty)
                    .saturating_add(self.history[src])
            } else {
                self.history[src] / 4
            };
            self.seen_gen[src] = epoch;
            self.g_score[src] = src_g;
            self.parent[src] = u32::MAX;
            let c = self.cell_of(src);
            let h = octile_dist_to_tree(c, tree_bboxes, ortho_cost, diag_cost, via_cost);
            self.heap.push(HeapItem {
                f: src_g.saturating_add(h),
                g: src_g,
                idx: src as u32,
                dir: 8,
            });
            self.pushes += 1;
            #[cfg(test)]
            {
                self.total_astar_heap_seeds += 1;
            }
        }

        while let Some(item) = self.heap.pop() {
            let item_idx = item.idx as usize;
            if item.g != self.g_score[item_idx] {
                continue;
            }
            self.pops += 1;
            if (self.pops & 0x3FF) == 0 && observer.is_some_and(RouteObserver::is_cancelled) {
                return Err(RouteError::Cancelled);
            }
            if self.tree_gen[item_idx] == tree_epoch {
                // Reconstruct path from goal back to source.
                let mut rev = Vec::new();
                let mut cur = item.idx;
                while cur != u32::MAX {
                    let cur_usize = cur as usize;
                    rev.push(self.cell_of(cur_usize));
                    cur = self.parent[cur_usize];
                }
                rev.reverse();
                return Ok(rev);
            }

            let c = self.cell_of(item_idx);

            // 1. Planar octilinear moves on current layer `c.l` (skipped on track-disallowed layers).
            if !self.layer_track_disallowed[c.l as usize] {
                let pwr_ortho = self.layer_power_penalty_ortho[c.l as usize];
                let pwr_diag = self.layer_power_penalty_diag[c.l as usize];
                let c_flags = self.static_flags[item_idx];
                let is_tier3_source = tier3_source_cells.contains(&(item_idx as u32));
                for (dir_i, &(dx, dy)) in DIRS.iter().enumerate() {
                    let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) else {
                        continue;
                    };
                    let nidx = self.idx(nx, ny, c.l);

                    let is_tier3_target = self.tree_gen[nidx] == tree_epoch
                        && tier3_tree_cells.contains(&(nidx as u32));
                    let blocked = self
                        .is_track_cell_statically_blocked(nx, ny, c.l, nidx, active_w)
                        || self.pad_obstacles.is_track_blocked(
                            self.geom,
                            self.board,
                            &self.pad_trees,
                            self.max_clr,
                            nidx,
                            active_net,
                            active_w,
                            active_clr,
                        )
                        || self.fixed_copper.is_track_blocked(
                            self.geom, self.board, nidx, active_net, active_w, active_clr,
                        );
                    if blocked && !is_tier3_target {
                        continue;
                    }

                    let is_diag = dx != 0 && dy != 0;
                    let mut diag_sq = 0usize;
                    let mut diag_is_slash = false;
                    let skip_tier3_edge = is_tier3_target || is_tier3_source;

                    // Enforce exact per-net static diagonal and orthogonal edge clearance
                    // (board substrate/cutouts & keepouts).
                    if is_diag {
                        let sx = c.x.min(nx);
                        let sy = c.y.min(ny);
                        diag_sq = self.idx(sx, sy, c.l);
                        diag_is_slash = dx == dy;
                        if self.is_diag_statically_blocked(
                            sx,
                            sy,
                            c.l,
                            diag_sq,
                            diag_is_slash,
                            active_w,
                        ) {
                            continue;
                        }
                    } else if !skip_tier3_edge {
                        let is_east = dy == 0;
                        let ex = c.x.min(nx);
                        let ey = c.y.min(ny);
                        let edge_idx = self.idx(ex, ey, c.l);
                        if self
                            .is_ortho_statically_blocked(ex, ey, c.l, edge_idx, is_east, active_w)
                        {
                            continue;
                        }
                    }

                    // Lazy exact BVH segment verification for foreign pads (incl. unflashed THT
                    // barrels) and fixed copper on both orthogonal and diagonal moves, gated by
                    // single-ALU proximity bit checks in `static_flags`.
                    if is_diag || !skip_tier3_edge {
                        let edge_flags = c_flags | self.static_flags[nidx];
                        if (edge_flags & PAD_EDGE_NEARBY) != 0 {
                            let seg =
                                Segment::new(self.cell_point(c.x, c.y), self.cell_point(nx, ny));
                            if self.is_segment_blocked_by_foreign_pad(
                                seg, c.l, active_net, active_w, active_clr,
                            ) {
                                continue;
                            }
                        }
                        if (edge_flags & FIXED_EDGE_NEARBY) != 0 {
                            let seg =
                                Segment::new(self.cell_point(c.x, c.y), self.cell_point(nx, ny));
                            if !self
                                .fixed_copper
                                .is_stub_clear_of_fixed(seg, c.l, active_net, active_w, self.board)
                            {
                                continue;
                            }
                        }
                    }

                    let mut step_cost = if is_diag { diag_cost } else { ortho_cost };

                    // Opt-in Power-layer fallback soft penalty (ADR-0009).
                    step_cost =
                        step_cost.saturating_add(if is_diag { pwr_diag } else { pwr_ortho });

                    // Pour-aware foreign-net crossing soft penalty (ADR-0011).
                    step_cost = step_cost.saturating_add(
                        self.pour_penalties
                            .step_penalty(nidx, active_net, is_diag, self.board),
                    );

                    // Bend penalty encourages clean, low-jog routes.
                    if item.dir < 8 && item.dir != dir_i as u8 {
                        step_cost = step_cost.saturating_add(self.cfg.bend_cost);
                    }

                    // Subtle preferred routing direction per layer (H on even, V on odd).
                    let wrong_dir = (dx == 0 && dy != 0 && c.l.is_multiple_of(2))
                        || (dy == 0 && dx != 0 && !c.l.is_multiple_of(2));
                    if wrong_dir {
                        step_cost = step_cost.saturating_add(self.cfg.layer_bias_cost);
                    }

                    // PathFinder congestion cost (present overuse + accumulated history).
                    let occ = self.occ_track[nidx] as u32;
                    if occ > 0 {
                        step_cost = step_cost
                            .saturating_add(occ.saturating_mul(present_penalty))
                            .saturating_add(self.history[nidx]);
                    } else {
                        step_cost = step_cost.saturating_add(self.history[nidx] / 4);
                    }

                    // Directional diagonal congestion cost (parallel 45° clearance + X-crossing).
                    if is_diag {
                        let diag_occ = if diag_is_slash {
                            self.occ_diag_slash[diag_sq] as u32
                        } else {
                            self.occ_diag_bslash[diag_sq] as u32
                        };
                        if diag_occ > 0 {
                            step_cost = step_cost
                                .saturating_add(diag_occ.saturating_mul(present_penalty))
                                .saturating_add(self.history_diag[diag_sq]);
                        } else {
                            step_cost = step_cost.saturating_add(self.history_diag[diag_sq] / 4);
                        }
                    }

                    let ng = item.g.saturating_add(step_cost);
                    let prev_g = if self.seen_gen[nidx] == epoch {
                        self.g_score[nidx]
                    } else {
                        u32::MAX
                    };

                    if ng < prev_g {
                        debug_assert!(self.seen_gen[nidx] != epoch || ng < self.g_score[nidx]);
                        self.seen_gen[nidx] = epoch;
                        self.g_score[nidx] = ng;
                        self.parent[nidx] = item.idx;
                        let nc = Cell {
                            x: nx,
                            y: ny,
                            l: c.l,
                        };
                        let h =
                            octile_dist_to_tree(nc, tree_bboxes, ortho_cost, diag_cost, via_cost);
                        self.heap.push(HeapItem {
                            f: ng.saturating_add(h),
                            g: ng,
                            idx: nidx as u32,
                            dir: dir_i as u8,
                        });
                        self.pushes += 1;
                    }
                }
            }

            // 2. Layer transitions (vias) from `(c.x, c.y, c.l)` to another layer `next_l`.
            // Via legality (board edges, keepouts, THT drill barrels, `!allow_via_in_pad` SMD
            // zones, foreign pad/fixed-copper clearances, and same-net `temp_via_stamps` drill
            // halos) is enforced uniformly by `evaluate_via_span`.
            if self.geom.nl >= 2 {
                enum ViaMode {
                    Through(u32),
                    BlindBuried,
                }
                let via_mode = if self.board.rules.allow_blind_buried_vias {
                    Some(ViaMode::BlindBuried)
                } else {
                    self.evaluate_via_span(
                        c.x,
                        c.y,
                        0,
                        self.geom.nl - 1,
                        active_net,
                        active_clr,
                        present_penalty,
                    )
                    .map(ViaMode::Through)
                };

                if let Some(via_mode) = via_mode {
                    for next_l in 0..self.geom.nl {
                        if next_l == c.l {
                            continue;
                        }
                        let nidx = self.idx(c.x, c.y, next_l);
                        // A non-target via landing on `next_l` must also be track-legal at
                        // `active_w` because A* will emit a planar track starting at `nidx`.
                        // Via legality alone is insufficient when `active_w > via_diameter`
                        // (wider track endcap than via barrel) or inside a tracks-only keepout.
                        if self.tree_gen[nidx] != tree_epoch
                            && (self
                                .is_track_cell_statically_blocked(c.x, c.y, next_l, nidx, active_w)
                                || self.pad_obstacles.is_track_blocked(
                                    self.geom,
                                    self.board,
                                    &self.pad_trees,
                                    self.max_clr,
                                    nidx,
                                    active_net,
                                    active_w,
                                    active_clr,
                                )
                                || self.fixed_copper.is_track_blocked(
                                    self.geom, self.board, nidx, active_net, active_w, active_clr,
                                ))
                        {
                            continue;
                        }
                        let via_congestion = match via_mode {
                            ViaMode::Through(cong) => cong,
                            ViaMode::BlindBuried => {
                                let lo = c.l.min(next_l);
                                let hi = c.l.max(next_l);
                                let Some(cong) = self.evaluate_via_span(
                                    c.x,
                                    c.y,
                                    lo,
                                    hi,
                                    active_net,
                                    active_clr,
                                    present_penalty,
                                ) else {
                                    continue;
                                };
                                cong
                            }
                        };

                        let ng = item
                            .g
                            .saturating_add(via_cost)
                            .saturating_add(via_congestion);
                        let prev_g = if self.seen_gen[nidx] == epoch {
                            self.g_score[nidx]
                        } else {
                            u32::MAX
                        };

                        if ng < prev_g {
                            self.seen_gen[nidx] = epoch;
                            self.g_score[nidx] = ng;
                            self.parent[nidx] = item.idx;
                            let nc = Cell {
                                x: c.x,
                                y: c.y,
                                l: next_l,
                            };
                            let h = octile_dist_to_tree(
                                nc,
                                tree_bboxes,
                                ortho_cost,
                                diag_cost,
                                via_cost,
                            );
                            self.heap.push(HeapItem {
                                f: ng.saturating_add(h),
                                g: ng,
                                idx: nidx as u32,
                                dir: 8,
                            });
                            self.pushes += 1;
                        }
                    }
                }
            }
        }

        Err(RouteError::RoutingFailed(format!(
            "A* found no path from {} source(s) to target tree",
            sources.len(),
        )))
    }

    #[cfg(test)]
    fn astar_search(
        &mut self,
        active_net: NetId,
        sources: &[usize],
        targets: &[usize],
        tier3_targets: &[usize],
        active_w: Nm,
        present_penalty: u32,
    ) -> Result<Vec<Cell>, RouteError> {
        let tree_epoch = self.next_tree_epoch();
        let mut tree_bboxes = [LayerBbox::EMPTY; 256];
        let nl_usize = self.geom.nl as usize;
        for &t in targets {
            self.stamp_tree_cell(t, tree_epoch, &mut tree_bboxes[..nl_usize]);
        }
        let tier3_u32: Vec<u32> = tier3_targets.iter().map(|&id| id as u32).collect();
        let active_clr = self
            .board
            .effective_clearance(Some(active_net), Some(active_net));
        self.astar_search_to_tree(
            active_net,
            sources,
            &[],
            tree_epoch,
            &tree_bboxes[..nl_usize],
            &tier3_u32,
            active_w,
            active_clr,
            present_penalty,
            None,
        )
    }

    /// Evaluate via legality (`static_flags` / `pad_occ_via` / `fixed_copper`), PathFinder
    /// congestion, and inner-plane **Anti-Pad** web proximity penalty across layers `lo..=hi`
    /// at grid column `(x, y)`.
    /// Returns `None` if any spanned layer is blocked for vias.
    #[inline]
    #[expect(clippy::too_many_arguments)]
    fn evaluate_via_span(
        &self,
        x: u32,
        y: u32,
        lo: u8,
        hi: u8,
        active_net: NetId,
        active_clr: Nm,
        present_penalty: u32,
    ) -> Option<u32> {
        let mut via_congestion = 0u32;
        for sl in lo..=hi {
            let sidx = self.idx(x, y, sl);
            if self.is_static_via_blocked(sidx)
                || self.pad_obstacles.is_via_blocked(
                    self.geom,
                    self.board,
                    &self.pad_trees,
                    self.max_clr,
                    sidx,
                    active_net,
                    active_clr,
                )
                || self
                    .fixed_copper
                    .is_via_blocked(self.geom, self.board, sidx, active_net, active_clr)
            {
                return None;
            }
            let occ = self.occ_via[sidx] as u32;
            if occ > 0 {
                via_congestion = via_congestion
                    .saturating_add(occ.saturating_mul(present_penalty))
                    .saturating_add(self.history[sidx]);
            }
        }
        let antipad_pen = self
            .antipad_grid
            .via_penalty(self.geom, x, y, lo, hi, active_net, self.board);
        Some(via_congestion.saturating_add(antipad_pen))
    }
}

/// Merge a new coaxial via at `(x, y)` spanning `span` into `vias` only where existing coaxial
/// spans overlap (`existing_lo <= merged_hi && merged_lo <= existing_hi`), cascading if the new
/// span bridges two previously disjoint spans. Returns `(merged_lo, merged_hi, already_stamped)`.
fn merge_coaxial_via(
    vias: &mut Vec<(u32, u32, u8, u8)>,
    x: u32,
    y: u32,
    span: (u8, u8),
) -> (u8, u8, [bool; 256]) {
    let (mut merged_lo, mut merged_hi) = span;
    let mut already_stamped = [false; 256];
    loop {
        let mut changed = false;
        let mut i = 0;
        while i < vias.len() {
            let v = vias[i];
            if v.0 == x && v.1 == y && v.2 <= merged_hi && merged_lo <= v.3 {
                for l in v.2..=v.3 {
                    already_stamped[l as usize] = true;
                }
                merged_lo = merged_lo.min(v.2);
                merged_hi = merged_hi.max(v.3);
                vias.swap_remove(i);
                changed = true;
            } else {
                i += 1;
            }
        }
        if !changed {
            break;
        }
    }
    vias.push((x, y, merged_lo, merged_hi));
    (merged_lo, merged_hi, already_stamped)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::GridConfig;
    use pcb_core::{Board, LayerId, LayerSet, PadShape, Point};

    #[test]
    fn via_legality_refuses_tht_disallowed_smd_foreign_pad_and_same_net_halo() {
        // Isolate a single source cell on L0 by blocking its 8 planar neighbors in
        // `static_flags` (`STATIC_TRACK_BLOCKED`) so the ONLY possible A* transition to
        // `(x, y, L1)` is an in-place vertical via directly from `sources`.
        let isolate_l0_cell = |engine: &mut GridEngine<'_>, x: u32, y: u32| {
            for &(dx, dy) in &DIRS {
                if let Some((nx, ny)) = engine.offset_xy(x, y, dx, dy) {
                    let id = engine.idx(nx, ny, 0);
                    engine.static_flags[id] |= crate::grid::STATIC_TRACK_BLOCKED;
                }
            }
        };

        let cfg = GridConfig::default();

        // 0. Positive control + (1) same-net THT drill + (3) foreign pad + (4) same-net via halo
        //    under `allow_via_in_pad = true`.
        let mut b = Board::builder("via_legality_a", Rect::from_mm(0.0, 0.0, 20.0, 14.0)).layers(2);
        b = b.rules(pcb_core::DesignRules {
            allow_via_in_pad: true,
            ..Default::default()
        });
        let sig = b.add_net("SIG");
        let foreign = b.add_net("FOREIGN");
        b.add_pad(
            "THT_SELF",
            Point::mm(4.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(sig),
            Some(Nm::from_mm(0.8)),
        );
        b.add_smd_circle_pad(
            "FOREIGN_L1",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(foreign),
        );
        let board_a = b.build();

        let mut engine_a = GridEngine::new(&board_a, &cfg).expect("engine_a");
        engine_a
            .pad_obstacles
            .begin_net(engine_a.geom, &board_a, sig)
            .expect("begin_net");

        let base_w = board_a.rules.trace_width;

        // Positive control: open cell at (16.0, 5.0) permits direct vertical via from `sources`.
        let (ox, oy) = engine_a.snap_point(Point::mm(16.0, 5.0));
        isolate_l0_cell(&mut engine_a, ox, oy);
        let ok_path = engine_a
            .astar_search(
                sig,
                &[engine_a.idx(ox, oy, 0)],
                &[engine_a.idx(ox, oy, 1)],
                &[],
                base_w,
                400,
            )
            .expect("open source cell must allow vertical via");
        assert_eq!(
            ok_path,
            vec![Cell { x: ox, y: oy, l: 0 }, Cell { x: ox, y: oy, l: 1 }]
        );

        // (1) Same-net THT drill barrel must refuse via even with allow_via_in_pad = true.
        let (tx, ty) = engine_a.snap_point(Point::mm(4.0, 5.0));
        isolate_l0_cell(&mut engine_a, tx, ty);
        assert!(
            matches!(
                engine_a.astar_search(
                    sig,
                    &[engine_a.idx(tx, ty, 0)],
                    &[engine_a.idx(tx, ty, 1)],
                    &[],
                    base_w,
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "same-net THT drill must refuse in-place via"
        );

        // (3) Foreign pad clearance on L1 must refuse via from L0 source cell.
        let (fx, fy) = engine_a.snap_point(Point::mm(10.0, 5.0));
        isolate_l0_cell(&mut engine_a, fx, fy);
        assert!(
            matches!(
                engine_a.astar_search(
                    sig,
                    &[engine_a.idx(fx, fy, 0)],
                    &[engine_a.idx(fx, fy, 1)],
                    &[],
                    base_w,
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "foreign pad clearance must refuse in-place via"
        );

        // (4) Same-net via drill halo (`temp_via_stamps`) must refuse adjacent via within drill.
        let (vx, vy) = engine_a.snap_point(Point::mm(16.0, 10.0));
        let already = [false; 256];
        engine_a
            .pad_obstacles
            .stamp_temp_via_halo(
                engine_a.geom,
                &engine_a.halo_via_drill,
                (vx, vy),
                (0, 1),
                &already,
            )
            .expect("stamp_temp_via_halo");
        let (dx, dy) = engine_a.halo_via_drill[0];
        let (hx, hy) = engine_a
            .offset_xy(vx, vy, dx, dy)
            .expect("halo cell in bounds");
        isolate_l0_cell(&mut engine_a, hx, hy);
        assert!(
            matches!(
                engine_a.astar_search(
                    sig,
                    &[engine_a.idx(hx, hy, 0)],
                    &[engine_a.idx(hx, hy, 1)],
                    &[],
                    base_w,
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "same-net via drill halo must refuse adjacent via"
        );
        engine_a.pad_obstacles.end_net(engine_a.geom, &board_a, sig);

        // (2) Same-net SMD pad under `!allow_via_in_pad` must refuse via.
        let mut b2 =
            Board::builder("via_legality_smd", Rect::from_mm(0.0, 0.0, 14.0, 10.0)).layers(2);
        let sig2 = b2.add_net("SIG");
        b2.add_smd_circle_pad(
            "SMD_SELF",
            Point::mm(7.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(sig2),
        );
        let board_b = b2.build();
        assert!(!board_b.rules.allow_via_in_pad);
        let mut engine_b = GridEngine::new(&board_b, &cfg).expect("engine_b");
        engine_b
            .pad_obstacles
            .begin_net(engine_b.geom, &board_b, sig2)
            .expect("begin_net");
        let (sx, sy) = engine_b.snap_point(Point::mm(7.0, 5.0));
        isolate_l0_cell(&mut engine_b, sx, sy);
        assert!(
            matches!(
                engine_b.astar_search(
                    sig2,
                    &[engine_b.idx(sx, sy, 0)],
                    &[engine_b.idx(sx, sy, 1)],
                    &[],
                    board_b.rules.trace_width,
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "!allow_via_in_pad SMD pad must refuse in-place via"
        );
        engine_b
            .pad_obstacles
            .end_net(engine_b.geom, &board_b, sig2);
    }

    #[test]
    fn tree_cells_dedup_defensive_seen_gen_and_cascading_coaxial_via_merge() {
        // 1. Overlapping pad entries deduplicate cleanly in `resolve_component_entries`,
        //    `astar_search` handles duplicate entries in `sources`/`targets` via `seen_gen`,
        //    and target obstacle bypass triggers ONLY for Tier-3 cells.
        let mut b = Board::builder("dedup_test", Rect::from_mm(0.0, 0.0, 14.0, 10.0)).layers(2);
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "A1",
            Point::mm(3.02, 5.00),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(2.98, 5.00),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "B",
            Point::mm(10.0, 5.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(sig),
        );
        let board = b.build();

        let cfg = GridConfig::default();
        let mut engine = GridEngine::new(&board, &cfg).expect("engine init");
        let pad_indices = engine.pad_obstacles.pad_indices(sig).to_vec();
        engine
            .pad_obstacles
            .begin_net(engine.geom, &board, sig)
            .expect("begin_net");
        let mut all_entries = Vec::new();
        let comp0 = SeededComponent {
            local_pads: vec![0, 1],
            fixed_track_indices: vec![],
            fixed_via_indices: vec![],
            trunk_indices: vec![],
        };
        let (comp0_cells, comp0_tier3) = engine.resolve_component_entries(
            sig,
            board.rules.trace_width,
            board.rules.clearance,
            &pad_indices,
            &comp0,
            &mut all_entries,
        );
        assert!(comp0_tier3.is_empty(), "open pads must resolve in Tier 1");
        assert!(
            comp0_cells.windows(2).all(|w| w[0] < w[1]),
            "overlapping pad entries must sort and deduplicate strictly: {comp0_cells:?}"
        );
        let (ax, ay) = engine.snap_point(Point::mm(3.0, 5.0));
        let src = engine.idx(ax, ay, 0);
        assert!(comp0_cells.contains(&src));

        let (bx, by) = engine.snap_point(Point::mm(10.0, 5.0));
        let dst = engine.idx(bx, by, 0);
        let path = engine
            .astar_search(
                sig,
                &[src, src, src],
                &[dst, dst],
                &[],
                board.rules.trace_width,
                400,
            )
            .expect("duplicate sources/targets must still route cleanly");
        assert_eq!(path.first().copied(), Some(engine.cell_of(src)));
        assert_eq!(path.last().copied(), Some(engine.cell_of(dst)));
        assert_eq!(
            path.len(),
            (bx - engine.cell_of(src).x) as usize + 1,
            "expected direct horizontal shortest path"
        );

        // Scoped Tier-3 target bypass: blocking `dst` statically refuses entry when
        // `tier3_targets` is empty, and permits entry ONLY when `dst` is in `tier3_targets`.
        engine.static_flags[dst] |= crate::grid::STATIC_TRACK_BLOCKED;
        assert!(
            matches!(
                engine.astar_search(sig, &[src], &[dst], &[], board.rules.trace_width, 400),
                Err(RouteError::RoutingFailed(_))
            ),
            "non-Tier-3 blocked target must NOT bypass static obstacles"
        );
        let tier3_path = engine
            .astar_search(sig, &[src], &[dst], &[dst], board.rules.trace_width, 400)
            .expect("Tier-3 target cell must allow scoped obstacle bypass");
        assert_eq!(tier3_path.last().copied(), Some(engine.cell_of(dst)));
        engine.pad_obstacles.end_net(engine.geom, &board, sig);

        // 2. Overlap-only & cascading coaxial via merging on a 5-layer stackup (L0..=L4):
        //    disjoint spans [0..=1] and [3..=4] at (10, 10) stay separate, non-coaxial (11, 10)
        //    stays untouched, and a bridging [1..=3] cascades both into [0..=4] with accurate
        //    `already_stamped` layer flags.
        let mut vias: Vec<(u32, u32, u8, u8)> = Vec::new();
        let (lo1, hi1, st1) = merge_coaxial_via(&mut vias, 10, 10, (0, 1));
        assert_eq!((lo1, hi1), (0, 1));
        assert!(st1[..5].iter().all(|&s| !s));

        let (lo2, hi2, st2) = merge_coaxial_via(&mut vias, 10, 10, (3, 4));
        assert_eq!((lo2, hi2), (3, 4));
        assert!(st2[..5].iter().all(|&s| !s));
        assert_eq!(vias.len(), 2, "disjoint coaxial spans must remain separate");

        let _ = merge_coaxial_via(&mut vias, 11, 10, (0, 4));
        assert_eq!(vias.len(), 3);

        let (lo3, hi3, st3) = merge_coaxial_via(&mut vias, 10, 10, (1, 3));
        assert_eq!((lo3, hi3), (0, 4));
        assert_eq!(
            &st3[..5],
            &[true, true, false, true, true],
            "only newly bridged intermediate layer L2 should be unstamped"
        );
        vias.sort_unstable();
        assert_eq!(vias, vec![(10, 10, 0, 4), (11, 10, 0, 4)]);
    }

    #[test]
    fn reversed_astar_seeds_linear_in_pins_on_100_pin_net_and_handles_tree_gen_wraparound() {
        // 1. Synthetic 100-pin net on a 10x10 grid of 0.25mm SMD pads spaced 1.25mm apart:
        //    each pad resolves to exactly 1 Tier-1 cell, so reversed A* must push exactly 99
        //    initial heap seeds (`O(P)` = `sum(|comp_cells|)`) instead of `O(P * K)` tree re-seeding.
        let mut b = Board::builder("hundred_pin", Rect::from_mm(0.0, 0.0, 16.0, 16.0)).layers(2);
        let gnd = b.add_net("GND");
        for row in 0..10usize {
            for col in 0..10usize {
                b.add_smd_circle_pad(
                    format!("P_{row}_{col}"),
                    Point::mm(2.0 + col as f64 * 1.25, 2.0 + row as f64 * 1.25),
                    Nm::from_mm(0.25),
                    LayerId(0),
                    Some(gnd),
                );
            }
        }
        let board = b.build();
        board.validate().expect("100-pin board must validate");

        let cfg = GridConfig::default(); // 0.25 mm pitch
        let mut engine = GridEngine::new(&board, &cfg).expect("engine init");
        assert_eq!(std::mem::size_of::<HeapItem>(), 16);

        let route = engine
            .route_net(gnd, 400, None)
            .expect("100-pin net must route");
        assert_eq!(route.paths.len(), 99, "100 pins must connect via 99 paths");
        assert_eq!(
            engine.total_astar_heap_seeds, 99,
            "reversed A* must seed exactly sum(|comp_cells|) = 99 heap entries on 100 1-cell pins, got {}",
            engine.total_astar_heap_seeds
        );

        // 2. Verify 0-step short-circuit when a source cell is already stamped in `tree_gen`
        //    (must return a 1-cell path with 0 additional heap pushes).
        let seeds_before = engine.total_astar_heap_seeds;
        let tree_epoch = engine.next_tree_epoch();
        let mut bboxes = [LayerBbox::EMPTY; 256];
        let nl = engine.geom.nl as usize;
        let overlap_cell = engine.idx(12, 12, 0);
        engine.stamp_tree_cell(overlap_cell, tree_epoch, &mut bboxes[..nl]);
        let short_path = engine
            .astar_search_to_tree(
                gnd,
                &[overlap_cell],
                &[],
                tree_epoch,
                &bboxes[..nl],
                &[],
                board.rules.trace_width,
                board.rules.clearance,
                400,
                None,
            )
            .expect("already-in-tree source must short-circuit cleanly");
        assert_eq!(short_path, vec![engine.cell_of(overlap_cell)]);
        assert_eq!(
            engine.total_astar_heap_seeds, seeds_before,
            "0-step short-circuit must not push any heap items"
        );

        // 3. Verify `tree_gen` epoch wraparound (`u32::MAX -> 0 -> fill(0) -> 1`):
        //    stale `u32::MAX` entries must be cleared so they cannot trigger false goal hits.
        let decoy = engine.idx(16, 16, 0);
        let real_goal = engine.idx(24, 16, 0);
        let start = engine.idx(8, 16, 0);
        engine.tree_epoch = u32::MAX;
        engine.tree_gen[decoy] = u32::MAX;
        engine.tree_gen[real_goal] = 1; // stale epoch-1 entry from before wraparound
        let wrapped = engine.next_tree_epoch();
        assert_eq!(wrapped, 1, "u32::MAX must wrap to epoch 1 after clearing");
        assert_eq!(engine.tree_gen[decoy], 0, "stale u32::MAX must be zeroed");
        assert_eq!(
            engine.tree_gen[real_goal], 0,
            "stale epoch-1 entry must be zeroed on wraparound"
        );

        let mut wrap_bboxes = [LayerBbox::EMPTY; 256];
        engine.stamp_tree_cell(real_goal, wrapped, &mut wrap_bboxes[..nl]);
        engine
            .pad_obstacles
            .begin_net(engine.geom, &board, gnd)
            .expect("begin_net");
        let path = engine
            .astar_search_to_tree(
                gnd,
                &[start],
                &[],
                wrapped,
                &wrap_bboxes[..nl],
                &[],
                board.rules.trace_width,
                board.rules.clearance,
                400,
                None,
            )
            .expect("search after wraparound must reach real_goal");
        engine.pad_obstacles.end_net(engine.geom, &board, gnd);
        assert_eq!(
            path.last().copied(),
            Some(engine.cell_of(real_goal)),
            "must reach real_goal and ignore cleared decoy"
        );

        // 4. Reversed A* must charge `occ_track[src]` / `history[src]` on initial `sources`
        //    so PathFinder steers away from a congested closer entry cell (`c_near`) onto an
        //    uncongested adjacent entry cell (`c_free`) of the same pad.
        let c_near = engine.idx(12, 16, 0);
        let c_free = engine.idx(11, 16, 0);
        engine.occ_track[c_near] = 1;
        engine.history[c_near] = 500;
        engine
            .pad_obstacles
            .begin_net(engine.geom, &board, gnd)
            .expect("begin_net");
        let steered = engine
            .astar_search_to_tree(
                gnd,
                &[c_near, c_free],
                &[],
                wrapped,
                &wrap_bboxes[..nl],
                &[],
                board.rules.trace_width,
                board.rules.clearance,
                400,
                None,
            )
            .expect("steered search must succeed");
        engine.pad_obstacles.end_net(engine.geom, &board, gnd);
        engine.occ_track[c_near] = 0;
        engine.history[c_near] = 0;
        assert_eq!(
            steered.first().copied(),
            Some(engine.cell_of(c_free)),
            "reversed A* must depart from uncongested c_free instead of congested closer c_near"
        );
    }

    #[test]
    fn layer_bbox_octile_heuristic_prim_mst_and_conflict_helpers() {
        // 1. LayerBbox::include
        let mut bb = LayerBbox::EMPTY;
        assert!(!bb.populated);
        bb.include(10, 20);
        assert!(bb.populated);
        assert_eq!((bb.min_x, bb.max_x, bb.min_y, bb.max_y), (10, 10, 20, 20));
        bb.include(5, 25);
        bb.include(15, 10);
        assert_eq!((bb.min_x, bb.max_x, bb.min_y, bb.max_y), (5, 15, 10, 25));

        // 2. octile_dist_to_tree: below/left, above/right, inside, same-layer vs other-layer
        let mut bb1 = LayerBbox::EMPTY;
        bb1.include(20, 30);
        let bboxes = [bb, bb1];
        // dx = 5 - 2 = 3, dy = 10 - 5 = 5 -> dmin = 3, dmax = 5 -> 3*141 + 2*100 = 623 (same layer)
        assert_eq!(
            octile_dist_to_tree(Cell { x: 2, y: 5, l: 0 }, &bboxes, 100, 141, 500),
            623
        );
        // Same point on layer 1: to bb0 = 623 + 500 = 1123; to bb1: dx=18, dy=25 -> much larger
        assert_eq!(
            octile_dist_to_tree(Cell { x: 2, y: 5, l: 1 }, &bboxes, 100, 141, 500),
            1123
        );
        // Strictly inside bb0 -> 0 on layer 0, via_cost=500 on layer 1
        assert_eq!(
            octile_dist_to_tree(Cell { x: 5, y: 10, l: 0 }, &bboxes, 100, 141, 500),
            0
        );
        // Above/right of bb0: x=18 (dx=3), y=26 (dy=1) -> 1*141 + 2*100 = 341
        assert_eq!(
            octile_dist_to_tree(Cell { x: 18, y: 26, l: 0 }, &bboxes, 100, 141, 500),
            341
        );

        // 3. prim_mst_component_order: c=0, c=1, equidistant tie, and 4-component chain
        let mk_pad = |id: u32, x: f64, y: f64| Pad {
            id: pcb_core::PadId(id),
            name: format!("P{id}"),
            position: Point::mm(x, y),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(0.5),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(0)),
            net: None,
            drill: None,
            zone_connect: None,
        };
        let p0 = mk_pad(0, 0.0, 0.0);
        let p1 = mk_pad(1, 10.0, 0.0);
        let p2 = mk_pad(2, 1.0, 0.0);
        let p3 = mk_pad(3, 2.0, 0.0);
        let p4 = mk_pad(4, 3.0, 0.0);
        let pads_chain = [&p0, &p1, &p2, &p3, &p4];
        let mk_comp = |idx: usize| SeededComponent {
            local_pads: vec![idx],
            fixed_track_indices: vec![],
            fixed_via_indices: vec![],
            trunk_indices: vec![],
        };
        assert_eq!(
            prim_mst_component_order(&pads_chain, &[], 0),
            Vec::<usize>::new()
        );
        assert_eq!(
            prim_mst_component_order(&pads_chain, &[mk_comp(0)], 0),
            vec![0]
        );
        // Chain: comp 0=(0,0), comp 1=(10,0) far, comp 2=(1,0), comp 3=(2,0), comp 4=(3,0) -> [0,2,3,4,1]
        assert_eq!(
            prim_mst_component_order(
                &pads_chain,
                &[mk_comp(0), mk_comp(1), mk_comp(2), mk_comp(3), mk_comp(4)],
                0,
            ),
            vec![0, 2, 3, 4, 1]
        );
        // Equidistant tie: comp 1 and comp 2 both at 5mm from comp 0 -> strict `<` picks 1 before 2
        let q0 = mk_pad(0, 0.0, 0.0);
        let q1 = mk_pad(1, 5.0, 0.0);
        let q2 = mk_pad(2, -5.0, 0.0);
        let pads_tie = [&q0, &q1, &q2];
        assert_eq!(
            prim_mst_component_order(&pads_tie, &[mk_comp(0), mk_comp(1), mk_comp(2)], 0),
            vec![0, 1, 2]
        );

        // 4. history_increment & collect_route_conflicts
        assert_eq!(history_increment(2), 450);
        assert_eq!(history_increment(3), 550);

        let geom = GridGeom {
            nx: 6,
            ny: 6,
            nl: 2,
            origin_x: 0,
            origin_y: 0,
            pitch: 500_000,
        };
        let total = geom.total_cells();
        let mut occ_t = vec![0u16; total];
        let mut occ_v = vec![0u16; total];
        let mut occ_s = vec![0u16; total];
        let mut occ_b = vec![0u16; total];
        let tc = geom.idx(1, 1, 0);
        let sc = geom.idx(2, 2, 0);
        let ds = geom.idx(3, 3, 0);
        let db = geom.idx(4, 4, 0);
        let vc0 = geom.idx(1, 4, 0);
        let vc1 = geom.idx(1, 4, 1);
        let route = NetRoute {
            net_id: NetId(1),
            rule_idx: 0,
            paths: vec![],
            track_cells: vec![tc],
            diag_slash_cells: vec![ds],
            diag_bslash_cells: vec![db],
            vias: vec![(1, 4, 0, 1)],
            stub_segments: vec![],
            stub_check_cells: vec![sc],
            necked_stub_checks: vec![],
            seeded_vias: vec![],
            seeded_geometry: None,
        };
        // All occ == 1 -> ZERO conflicts
        occ_t[tc] = 1;
        occ_t[sc] = 1;
        occ_s[ds] = 1;
        occ_b[db] = 1;
        occ_v[vc0] = 1;
        occ_v[vc1] = 1;
        let (mut cc, mut cd) = (vec![], vec![]);
        GridEngine::collect_route_conflicts(
            geom, &occ_t, &occ_v, &occ_s, &occ_b, &route, &mut cc, &mut cd,
        );
        assert!(cc.is_empty() && cd.is_empty());

        // Each resource raised to 2 individually pushes its exact index
        occ_t[tc] = 2;
        occ_t[sc] = 2;
        occ_s[ds] = 2;
        occ_b[db] = 2;
        occ_v[vc1] = 2;
        GridEngine::collect_route_conflicts(
            geom, &occ_t, &occ_v, &occ_s, &occ_b, &route, &mut cc, &mut cd,
        );
        assert_eq!(cc, vec![tc as u32, sc as u32, vc1 as u32]);
        assert_eq!(cd, vec![ds as u32, db as u32]);
    }

    #[test]
    fn pad_entry_tiers_stub_clear_and_astar_diag_and_seed_costs() {
        use pcb_core::{DesignRules, KeepoutRestrictions};

        // 1. Clean 1-net route breaks on iteration 1 (kills run() line 279 `|| !any_rerouted -> &&`)
        let mut b1 = Board::builder("clean_iter1", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
        let n1 = b1.add_net("N1");
        b1.add_pad(
            "A",
            Point::mm(2.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.8),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            None,
        );
        b1.add_pad(
            "B",
            Point::mm(8.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.8),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            None,
        );
        let board1 = b1.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let mut eng1 = GridEngine::new(&board1, &cfg).expect("eng1");
        let out1 = eng1.run(None).expect("run");
        assert_eq!(
            out1.iterations, 1,
            "conflict-free board must break on iteration 1"
        );

        // 2. Test resolve_pad_entries_for_pad & is_stub_clear boundaries:
        //    - Tier-1b endcap entry (no Tier-1a), one blocked & one clear
        //    - Tier-2 in (-1, -1) quadrant only + nearest-ring cutoff (min_dist + 0.5 * pitch)
        //    - is_stub_clear keepout exact half_t boundary and foreign-pad exact half_t + req_clr boundary
        let mut b2 = Board::builder("entry_tiers", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2), // half_t = 0.1mm
                clearance: Nm::from_mm(0.2),
                via_diameter: Nm::from_mm(0.6),
                via_drill: Nm::from_mm(0.3),
                edge_clearance: Nm::from_mm(0.4), // edge_t = 0.5mm
                ..Default::default()
            });
        let na = b2.add_net("NA");
        let nb = b2.add_net_with_rules("NB", None, Some(Nm::from_mm(0.4))); // elevates max_clr=0.4mm
        // Pad 0 (NA): tiny 0.04mm circle at (3.25mm, 3.0mm), between x=3.0 and x=3.5:
        //   cell (6,6)=(3.0,3.0) has d=0.23mm > half_t=0.1mm (Tier-2), NOT Tier-1!
        //   Put keepout blocking x >= 3.0 & y >= 3.0 except (-1,-1) cell (5,5)=(2.5,2.5)!
        // Pad 1 (NA): 0.24mm circle at (6.15mm, 6.0mm): r=0.12mm -> cell (12,12)=(6.0,6.0) has d=0.03mm <= half_t=0.1mm (Tier-1b!)
        //   No cell inside pad (center at 6.15, r=0.12 -> [6.03..6.27]), so Tier-1a is empty and Tier-1b wins!
        // Pad 2 (NB): foreign pad at (8.0mm, 6.0mm), circle d=0.4mm (r=0.2mm)
        b2.add_pad(
            "P_T2",
            Point::mm(3.05, 3.05),
            PadShape::Circle {
                diameter: Nm::from_mm(0.04),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(na),
            None,
        );
        b2.add_pad(
            "P_T1B",
            Point::mm(6.15, 6.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.24),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(na),
            None,
        );
        b2.add_pad(
            "P_FOREIGN",
            Point::mm(8.0, 6.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.4),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(nb),
            None,
        );
        // Pad 3 (NA): Tier-1b cell (12, 6)=(6.0, 3.0) is statically clear (d=0.12mm >= 0.10mm from KO_T1B_BLK),
        //   and within endcap reach (d=0.03mm <= 0.10mm), but its stub to (6.15, 3.0) intersects KO_T1B_BLK!
        b2.add_pad(
            "P_T1B_BLK",
            Point::mm(6.15, 3.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.24),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(na),
            None,
        );
        b2.add_keepout_with_restrictions(
            "KO_T1B_BLK",
            Rect::from_mm(6.12, 2.95, 6.20, 3.05),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        // Tracks keepout [3.2..4.6, 1.8..4.6] blocks +x side of P_T2; [1.8..4.6, 3.2..4.6] blocks +y side.
        b2.add_keepout_with_restrictions(
            "KO_RIGHT",
            Rect::from_mm(3.2, 1.8, 4.6, 4.6),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        b2.add_keepout_with_restrictions(
            "KO_TOP",
            Rect::from_mm(1.8, 3.2, 4.6, 4.6),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        // Keepout for is_stub_clear boundary test: [9.0..10.0, 9.0..10.0]
        b2.add_keepout_with_restrictions(
            "KO_STUB",
            Rect::from_mm(9.0, 9.0, 10.0, 10.0),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        let board2 = b2.build();
        let mut eng2 = GridEngine::new(&board2, &cfg).expect("eng2");
        let w = board2.rules.trace_width; // 0.2mm (half_t = 0.1mm)
        let clr = board2.rules.clearance; // 0.2mm
        let edge_t = board2.rules.edge_clearance.0 as f64 + w.half_f64(); // 0.5mm

        // Tier-1b test on P_T1B (pad_idx=1): only cell (12, 12) = (6.0, 6.0) is Tier-1b; no Tier-1a!
        eng2.pad_obstacles
            .begin_net(eng2.geom, &board2, na)
            .unwrap();
        let mut entries = Vec::new();
        eng2.resolve_pad_entries_for_pad(na, w, clr, 1, &mut entries);
        assert_eq!(entries.len(), 1);
        assert_eq!(entries[0].cell_idx, eng2.idx(12, 12, 0));
        assert!(!entries[0].is_tier3);

        // Tier-1b stub-blocked test on P_T1B_BLK (pad_idx=3): cell (12, 6) has d <= half_t,
        // is statically unblocked, yet is_stub_clear is false -> must NOT be accepted as non-tier3!
        entries.clear();
        eng2.resolve_pad_entries_for_pad(na, w, clr, 3, &mut entries);
        let c12_6 = eng2.idx(12, 6, 0);
        assert!(
            !entries.iter().any(|e| e.cell_idx == c12_6 && !e.is_tier3),
            "Tier-1b cell with blocked stub must not be accepted as legal Tier-1b entry"
        );

        // Tier-2 test on P_T2 (pad_idx=0): block (6,6)=(3.0,3.0) statically so only (-x, -y) cells
        // like (5,6), (6,5), (5,5) are clear! (5,6) and (6,5) are ~0.55mm; (4,4) is ~1.48mm > min_dist + 0.25mm -> excluded!
        let c66 = eng2.idx(6, 6, 0);
        eng2.static_flags[c66] |= crate::grid::STATIC_TRACK_BLOCKED;
        // Also pad-block (6,5) via pad_occ_track to test pad_obstacles check in Tier-2 (`||` vs `&&`)
        let c65 = eng2.idx(6, 5, 0);
        eng2.pad_obstacles.adjust_test_track_occ(c65, true);
        entries.clear();
        eng2.resolve_pad_entries_for_pad(na, w, clr, 0, &mut entries);
        eng2.pad_obstacles.adjust_test_track_occ(c65, false);
        eng2.static_flags[c66] &= !crate::grid::STATIC_TRACK_BLOCKED;
        let resolved_cells: Vec<usize> = entries.iter().map(|e| e.cell_idx).collect();
        assert!(resolved_cells.contains(&eng2.idx(5, 6, 0)));
        assert!(!resolved_cells.contains(&c66));
        assert!(!resolved_cells.contains(&c65));
        assert!(
            !resolved_cells.contains(&eng2.idx(4, 4, 0)),
            "far 2-pitch corner must be excluded by nearest-ring cutoff"
        );
        eng2.pad_obstacles.end_net(eng2.geom, &board2, na);

        // is_stub_clear exact boundaries:
        // - Keepout KO_STUB [9..10, 9..10], active_half_t = 0.1mm:
        //   seg at x=8.9 (d == 0.1mm == half_t) -> clear; seg at x=8.95 (d=0.05 < 0.1mm) -> blocked!
        assert!(eng2.is_stub_clear(
            Segment::new(Point::mm(8.9, 9.2), Point::mm(8.9, 9.8)),
            0,
            na,
            w,
            clr,
            edge_t
        ));
        assert!(!eng2.is_stub_clear(
            Segment::new(Point::mm(8.95, 9.2), Point::mm(8.95, 9.8)),
            0,
            na,
            w,
            clr,
            edge_t
        ));
        // - Foreign pad P_FOREIGN (NB, clr=0.4mm) at (8.0, 6.0), r=0.2mm:
        //   req_clr(NA, NB) = 0.4mm, active_half_t = 0.1mm -> threshold = 0.5mm from pad copper (x = 8.7mm).
        assert!(eng2.is_stub_clear(
            Segment::new(Point::mm(8.7, 5.8), Point::mm(8.7, 6.2)),
            0,
            na,
            w,
            clr,
            edge_t
        ));
        assert!(!eng2.is_stub_clear(
            Segment::new(Point::mm(8.65, 5.8), Point::mm(8.65, 6.2)),
            0,
            na,
            w,
            clr,
            edge_t
        ));
        // - Edge clearance check (`edge_t = edge_clearance + active_half_t = 0.5mm`):
        //   seg at x = 0.45mm (< 0.5mm, > 0.3mm = edge_clearance - half_t) -> blocked!
        assert!(!eng2.is_stub_clear(
            Segment::new(Point::mm(0.45, 5.0), Point::mm(0.45, 6.0)),
            0,
            na,
            w,
            clr,
            edge_t
        ));

        // 3. A* reversed seed cost (`occ == 0` with `history[src] / 4`) + diagonal congestion
        //    (`occ_diag_slash` / `history_diag / 4` / `diag_is_slash`) + diagonal side-cell `s2` guard!
        //    Use a fresh GridEngine so all occ_track / occ_diag_* / history start at 0.
        let mut eng_clean = GridEngine::new(&board1, &cfg).expect("eng_clean");
        let nl = eng_clean.geom.nl as usize;
        let epoch = eng_clean.next_tree_epoch();
        let goal = eng_clean.idx(10, 10, 0);
        let mut bboxes = [LayerBbox::EMPTY; 256];
        eng_clean.stamp_tree_cell(goal, epoch, &mut bboxes[..nl]);

        // Seed cost: c_near = (9,10) (left of goal, 1 step = 100), c_far = (12,10) (right of goal, 2 steps = 200).
        // Give c_near occ=0, history=200 -> src_g = 200/4 = 50 -> total 150 < 200 -> picks c_near!
        // (If `occ > 0` mutates to `occ >= 0`, src_g=200 -> total 300 > 200 -> picks c_far!
        //  If `/ 4` mutates to `* 4`, src_g=800 -> picks c_far!)
        let c_near = eng_clean.idx(9, 10, 0);
        let c_far = eng_clean.idx(12, 10, 0);
        eng_clean.history[c_near] = 200;
        let p_low_h = eng_clean
            .astar_search_to_tree(
                n1,
                &[c_near, c_far],
                &[],
                epoch,
                &bboxes[..nl],
                &[],
                w,
                clr,
                400,
                None,
            )
            .expect("search");
        assert_eq!(p_low_h.first().copied(), Some(eng_clean.cell_of(c_near)));
        // Raise c_near history to 800 -> src_g = 800/4 = 200 -> total 300 > 200 -> picks c_far!
        // (If `/ 4` mutates to `% 4`, 800 % 4 = 0 -> total 100 < 200 -> picks c_near -> CAUGHT!)
        eng_clean.history[c_near] = 800;
        let p_hi_h = eng_clean
            .astar_search_to_tree(
                n1,
                &[c_near, c_far],
                &[],
                epoch,
                &bboxes[..nl],
                &[],
                w,
                clr,
                400,
                None,
            )
            .expect("search");
        assert_eq!(p_hi_h.first().copied(), Some(eng_clean.cell_of(c_far)));
        eng_clean.history[c_near] = 0;

        // Diagonal congestion & `diag_is_slash` & `history_diag / 4`:
        // Start at (9, 9) -> goal (10, 10) is 1 `/` diagonal step (sq = (9,9), cost = 141) vs 2 ortho steps (200 + bend 20 + bias 15 = 235).
        // Case A: occ_diag_slash[sq] = 0, history_diag[sq] = 200 -> diag cost = 141 + 50 = 191 < 235 -> takes diagonal!
        //   (If `diag_occ > 0 -> >=`, adds 200 -> 341 > 235 -> avoids diagonal! If `/ 4 -> * 4`, adds 800 -> avoids!)
        let sq99 = eng_clean.idx(9, 9, 0);
        eng_clean.history_diag[sq99] = 200;
        let p_diag_ok = eng_clean
            .astar_search_to_tree(
                n1,
                &[sq99],
                &[],
                epoch,
                &bboxes[..nl],
                &[],
                w,
                clr,
                400,
                None,
            )
            .expect("diag ok");
        assert_eq!(
            p_diag_ok.len(),
            2,
            "low history_diag should keep diagonal step"
        );
        // Case B: history_diag[sq] = 800 -> diag cost = 141 + 200 = 341 > 235 -> takes 2 ortho steps!
        //   (If `/ 4 -> % 4`, 800 % 4 = 0 -> takes diagonal -> CAUGHT!)
        eng_clean.history_diag[sq99] = 800;
        let p_diag_avoid = eng_clean
            .astar_search_to_tree(
                n1,
                &[sq99],
                &[],
                epoch,
                &bboxes[..nl],
                &[],
                w,
                clr,
                400,
                None,
            )
            .expect("diag avoid");
        assert_eq!(
            p_diag_avoid.len(),
            3,
            "high history_diag should detour around diagonal"
        );
        eng_clean.history_diag[sq99] = 0;
        // Case C: occ_diag_slash[sq99] = 1 (and occ_diag_bslash[sq99] = 0) -> detours around `/`!
        //   (Kills `diag_is_slash: == -> !=` and `diag_occ > 0 -> ==, <`!)
        eng_clean.occ_diag_slash[sq99] = 1;
        let p_diag_occ = eng_clean
            .astar_search_to_tree(
                n1,
                &[sq99],
                &[],
                epoch,
                &bboxes[..nl],
                &[],
                w,
                clr,
                400,
                None,
            )
            .expect("diag occ");
        assert_eq!(
            p_diag_occ.len(),
            3,
            "occ_diag_slash must deter `/` diagonal"
        );
        eng_clean.occ_diag_slash[sq99] = 0;
        // Case D: static `STATIC_DIAG_SLASH_BLOCKED` on (9,9) blocks `/` diagonal from (9,9) to (10,10)
        //   at `board1.rules.trace_width`, forcing 2-step orthogonal detour.
        eng_clean.static_flags[sq99] |= crate::grid::STATIC_DIAG_SLASH_BLOCKED;
        let p_side_block = eng_clean
            .astar_search_to_tree(
                n1,
                &[sq99],
                &[],
                epoch,
                &bboxes[..nl],
                &[],
                board1.rules.trace_width,
                clr,
                400,
                None,
            )
            .expect("static diag block");
        eng_clean.static_flags[sq99] &= !crate::grid::STATIC_DIAG_SLASH_BLOCKED;
        assert_eq!(
            p_side_block.len(),
            3,
            "STATIC_DIAG_SLASH_BLOCKED must forbid `/` diagonal"
        );
    }

    #[test]
    fn route_net_records_directional_diagonals_and_respects_pad_blocked_via_barrel() {
        use pcb_core::DesignRules;

        // 1. Verify diag_slash_cells vs diag_bslash_cells across ALL FOUR diagonal directions
        //    (SW, NE for `/`, SE, NW for `\`) so `(a.x < b.x) == (a.y < b.y)` kills every `<`/`==` mutant.
        let mut b = Board::builder("diag_dirs", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(3);
        let n_slash_sw = b.add_net("SLASH_SW");
        let n_slash_ne = b.add_net("SLASH_NE");
        let n_bslash_se = b.add_net("BSLASH_SE");
        let n_bslash_nw = b.add_net("BSLASH_NW");
        let pad_circle = PadShape::Circle {
            diameter: Nm::from_mm(0.4),
        };
        // SW: comp0=(2,2) tree, comp1=(4,4) source -> path steps have a.x > b.x && a.y > b.y
        b.add_pad(
            "SW0",
            Point::mm(2.0, 2.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_slash_sw),
            None,
        );
        b.add_pad(
            "SW1",
            Point::mm(4.0, 4.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_slash_sw),
            None,
        );
        // NE: comp0=(4,8) tree, comp1=(2,6) source -> path steps have a.x < b.x && a.y < b.y
        b.add_pad(
            "NE0",
            Point::mm(4.0, 8.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_slash_ne),
            None,
        );
        b.add_pad(
            "NE1",
            Point::mm(2.0, 6.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_slash_ne),
            None,
        );
        // SE: comp0=(8,2) tree, comp1=(6,4) source -> path steps have a.x < b.x && a.y > b.y
        b.add_pad(
            "SE0",
            Point::mm(8.0, 2.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_bslash_se),
            None,
        );
        b.add_pad(
            "SE1",
            Point::mm(6.0, 4.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_bslash_se),
            None,
        );
        // NW: comp0=(6,8) tree, comp1=(8,6) source -> path steps have a.x > b.x && a.y < b.y
        b.add_pad(
            "NW0",
            Point::mm(6.0, 8.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_bslash_nw),
            None,
        );
        b.add_pad(
            "NW1",
            Point::mm(8.0, 6.0),
            pad_circle,
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_bslash_nw),
            None,
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).expect("engine");
        for net in [n_slash_sw, n_slash_ne] {
            let r = engine.route_net(net, 400, None).expect("route slash");
            assert!(!r.diag_slash_cells.is_empty());
            assert!(r.diag_bslash_cells.is_empty());
        }
        for net in [n_bslash_se, n_bslash_nw] {
            let r = engine.route_net(net, 400, None).expect("route bslash");
            assert!(!r.diag_bslash_cells.is_empty());
            assert!(r.diag_slash_cells.is_empty());
        }

        // 2. Wide-trace net (active_w = 1.0mm > via_diameter = 0.4mm) with allow_via_in_pad=true
        //    and M0/M2 co-located at (3.0, 6.0) on L0/L2, plus a foreign pad on L1 at (3.0, 5.2):
        //    via at (6,12) is legal (needs 0.2 + 0.2 = 0.4mm <= 0.6mm), while L1 track is
        //    pad-blocked (needs 0.5 + 0.2 = 0.7mm > 0.6mm) and NOT statically blocked.
        //    Asserting `tree_gen[barrel_l1] != tree_epoch` kills `&& -> ||` and `!` deletion!
        let mut b3 = Board::builder("via_barrel_pad", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(3)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2),
                clearance: Nm::from_mm(0.2),
                via_diameter: Nm::from_mm(0.4),
                via_drill: Nm::from_mm(0.2),
                edge_clearance: Nm::from_mm(0.3),
                allow_via_in_pad: true,
                ..Default::default()
            });
        let n_main = b3.add_net_with_rules("MAIN", Some(Nm::from_mm(1.0)), None);
        let n_for = b3.add_net("FOR");
        b3.add_pad(
            "M0",
            Point::mm(3.0, 6.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.5),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_main),
            None,
        );
        b3.add_pad(
            "M2",
            Point::mm(3.0, 6.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.5),
            },
            0,
            LayerSet::Single(LayerId(2)),
            Some(n_main),
            None,
        );
        // Foreign SMD pad on L1 below (3.0, 6.0) at (3.0, 5.2), r=0.2mm -> edge at y=5.4mm
        // (0.6mm below via column x=3.0, y=6.0: via-clear, track-pad-blocked!)
        b3.add_pad(
            "F0",
            Point::mm(3.0, 5.2),
            PadShape::Circle {
                diameter: Nm::from_mm(0.4),
            },
            0,
            LayerSet::Single(LayerId(1)),
            Some(n_for),
            None,
        );
        let board3 = b3.build();
        let mut eng3 = GridEngine::new(&board3, &cfg).expect("eng3");
        let route_main = eng3.route_net(n_main, 400, None).expect("route_main");
        assert_eq!(route_main.vias, vec![(6, 12, 0, 2)]);
        eng3.pad_obstacles
            .begin_net(eng3.geom, &board3, n_main)
            .expect("begin_net");
        let (vx, vy, _, _) = route_main.vias[0];
        let barrel_l1 = eng3.idx(vx, vy, 1);
        let main_w = Nm::from_mm(1.0);
        let main_clr = board3.effective_clearance(Some(n_main), Some(n_main));
        assert!(
            !eng3.is_track_cell_statically_blocked(vx, vy, 1, barrel_l1, main_w),
            "barrel L1 cell must be statically unblocked"
        );
        assert!(
            eng3.pad_obstacles.is_track_blocked(
                eng3.geom,
                &board3,
                &eng3.pad_trees,
                eng3.max_clr,
                barrel_l1,
                n_main,
                main_w,
                main_clr,
            ),
            "barrel L1 cell must be pad-blocked for wide trace"
        );
        assert_ne!(
            eng3.tree_gen[barrel_l1], eng3.tree_epoch,
            "pad-blocked L1 via barrel cell must NOT be stamped into tree_gen"
        );
        eng3.pad_obstacles.end_net(eng3.geom, &board3, n_main);
    }

    #[test]
    fn collect_route_conflicts_and_initial_ripup_route_and_run_preservation() {
        use pcb_core::{RouteSeed, Track, Via};

        let mut b = Board::builder("ripup_unit", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(2);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let n3 = b.add_net("N3");
        let n4 = b.add_net("N4");
        b.add_smd_circle_pad(
            "A1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(4.0, 4.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "B1",
            Point::mm(2.0, 8.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(n2),
        );
        b.add_smd_circle_pad(
            "B2",
            Point::mm(8.0, 8.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(n2),
        );
        b.add_smd_circle_pad(
            "C1",
            Point::mm(8.0, 2.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(n3),
        );
        b.add_smd_circle_pad(
            "C2",
            Point::mm(8.0, 2.0),
            Nm::from_mm(0.6),
            LayerId(1),
            Some(n3),
        );
        b.add_smd_circle_pad(
            "D1",
            Point::mm(2.0, 10.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(n4),
        );
        b.add_smd_circle_pad(
            "D2",
            Point::mm(4.0, 10.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(n4),
        );
        let board = b.build();

        let tr_n1 = Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(2.0, 2.0),
            end: Point::mm(4.0, 4.0),
            width: Nm::from_um(250),
        };
        let tr_n2_partial = Track {
            net: n2,
            layer: LayerId(0),
            start: Point::mm(2.0, 8.0),
            end: Point::mm(4.0, 8.0),
            width: Nm::from_um(250),
        };
        let via_n3 = Via {
            net: n3,
            position: Point::mm(8.0, 2.0),
            diameter: Nm::from_um(800),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let seed = RouteSeed {
            allow_ripup: true,
            existing_tracks: vec![tr_n1.clone(), tr_n2_partial],
            existing_vias: vec![via_n3.clone()],
            ..Default::default()
        };
        let cfg = GridConfig::default();
        let mut eng = GridEngine::new_seeded(&board, &cfg, &seed).unwrap();

        // 1. build_initial_ripup_route: complete track-only net, incomplete net, via-only net, empty net.
        let r1 = eng
            .build_initial_ripup_route(n1)
            .unwrap()
            .expect("complete track-only net");
        let (mx, my) = eng.snap_point(Point::mm(3.0, 3.0));
        let (sx, sy) = eng.snap_point(Point::mm(2.0, 2.0));
        let (ex, ey) = eng.snap_point(Point::mm(4.0, 4.0));
        assert!(r1.stub_check_cells.contains(&eng.idx(sx, sy, 0)));
        assert!(r1.stub_check_cells.contains(&eng.idx(mx, my, 0)));
        assert!(r1.stub_check_cells.contains(&eng.idx(ex, ey, 0)));
        // Off-diagonal point (2.0, 4.0) must NOT be in stub_check_cells.
        let (ox, oy) = eng.snap_point(Point::mm(2.0, 4.0));
        assert!(!r1.stub_check_cells.contains(&eng.idx(ox, oy, 0)));

        assert!(eng.build_initial_ripup_route(n2).unwrap().is_none());
        let r3 = eng
            .build_initial_ripup_route(n3)
            .unwrap()
            .expect("complete via-only net");
        assert_eq!(r3.seeded_vias.len(), 1);
        assert_eq!(r3.seeded_vias[0].0, Point::mm(8.0, 2.0));
        assert!(eng.build_initial_ripup_route(n4).unwrap().is_none());

        // 2. collect_route_conflicts on seeded_vias for occ_via = 0, 1, 2.
        let p0 = Point::mm(2.0, 5.0);
        let p1 = Point::mm(4.0, 5.0);
        let p2 = Point::mm(6.0, 5.0);
        let (x0, y0) = eng.snap_point(p0);
        let (x1, y1) = eng.snap_point(p1);
        let (x2, y2) = eng.snap_point(p2);
        let id0 = eng.idx(x0, y0, 0);
        let id1 = eng.idx(x1, y1, 0);
        let id2 = eng.idx(x2, y2, 0);
        eng.occ_via[id0] = 0;
        eng.occ_via[id1] = 1;
        eng.occ_via[id2] = 2;
        let test_route = NetRoute {
            net_id: n3,
            rule_idx: 0,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: vec![
                (p0, Nm::from_um(600), 0, 0),
                (p1, Nm::from_um(600), 0, 0),
                (p2, Nm::from_um(600), 0, 0),
            ],
            seeded_geometry: None,
        };
        let mut cc = Vec::new();
        let mut cd = Vec::new();
        GridEngine::collect_route_conflicts(
            eng.geom,
            &eng.occ_track,
            &eng.occ_via,
            &eng.occ_diag_slash,
            &eng.occ_diag_bslash,
            &test_route,
            &mut cc,
            &mut cd,
        );
        assert_eq!(cc, vec![id2 as u32]);

        // 3. GridEngine::run preserves non-conflicting track-only and via-only ripup seeds.
        let mut bt =
            Board::builder("run_track_seed", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(1);
        let nt = bt.add_net("NT");
        bt.add_smd_circle_pad(
            "T1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(nt),
        );
        bt.add_smd_circle_pad(
            "T2",
            Point::mm(8.0, 2.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(nt),
        );
        let board_t = bt.build();
        let detour = vec![
            Track {
                net: nt,
                layer: LayerId(0),
                start: Point::mm(2.0, 2.0),
                end: Point::mm(5.0, 6.0),
                width: Nm::from_um(250),
            },
            Track {
                net: nt,
                layer: LayerId(0),
                start: Point::mm(5.0, 6.0),
                end: Point::mm(8.0, 2.0),
                width: Nm::from_um(250),
            },
        ];
        let seed_t = RouteSeed {
            allow_ripup: true,
            existing_tracks: detour.clone(),
            ..Default::default()
        };
        let mut eng_t = GridEngine::new_seeded(&board_t, &cfg, &seed_t).unwrap();
        let out_t = eng_t.run(None).unwrap();
        assert_eq!(out_t.solution.tracks, detour);

        let mut bv = Board::builder("run_via_seed", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
        let nv = bv.add_net("NV");
        bv.add_smd_circle_pad(
            "V1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(nv),
        );
        bv.add_smd_circle_pad(
            "V2",
            Point::mm(5.0, 5.0),
            Nm::from_mm(0.6),
            LayerId(1),
            Some(nv),
        );
        let board_v = bv.build();
        let custom_via = Via {
            net: nv,
            position: Point::mm(5.0, 5.0),
            diameter: Nm::from_um(800),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let seed_v = RouteSeed {
            allow_ripup: true,
            existing_vias: vec![custom_via.clone()],
            ..Default::default()
        };
        let mut eng_v = GridEngine::new_seeded(&board_v, &cfg, &seed_v).unwrap();
        let out_v = eng_v.run(None).unwrap();
        assert_eq!(out_v.solution.vias, vec![custom_via]);
    }

    #[test]
    fn stamp_component_seeded_targets_and_resolve_pad_entries_edge_cases() {
        use pcb_core::{
            DesignRules, FilledPolygon, Layer, LayerRole, PlaneTrunk, Polygon, RouteSeed, Track,
            Via,
        };

        let rect_poly =
            |x0: f64, y0: f64, x1: f64, y1: f64| Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1));

        // 3-layer board: F.Cu (Signal, 0), In1.Cu (Power, 1), B.Cu (Signal, 2).
        let build_board = |allow_bb: bool| {
            let mut b = Board::builder("seeded_targets", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
                .custom_layers(vec![
                    Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                    Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                    Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
                ])
                .rules(DesignRules {
                    trace_width: Nm::from_um(250),
                    clearance: Nm::from_um(200),
                    via_diameter: Nm::from_um(600),
                    via_drill: Nm::from_um(300),
                    edge_clearance: Nm::from_um(300),
                    allow_blind_buried_vias: allow_bb,
                    ..Default::default()
                });
            let n1 = b.add_net("N1");
            let n_for = b.add_net("FOR");
            // Foreign pads for blocking tests:
            // - on F.Cu at (4.0, 2.0) blocking fixed track of n1 at y=2.0
            b.add_smd_circle_pad(
                "FP_TR",
                Point::mm(4.0, 2.0),
                Nm::from_mm(0.5),
                LayerId(0),
                Some(n_for),
            );
            // - on F.Cu at (6.0, 6.0) blocking fixed via of n1 at (6.0, 6.0)
            b.add_smd_circle_pad(
                "FP_VIA",
                Point::mm(6.0, 6.0),
                Nm::from_mm(0.5),
                LayerId(0),
                Some(n_for),
            );
            // - on F.Cu at (12.0, 12.0) blocking via on F.Cu inside Power trunk
            b.add_smd_circle_pad(
                "FP_TRUNK_F",
                Point::mm(12.0, 12.0),
                Nm::from_mm(0.5),
                LayerId(0),
                Some(n_for),
            );
            // - on In1.Cu at (14.0, 12.0) blocking via on In1.Cu inside Power trunk
            b.add_smd_circle_pad(
                "FP_TRUNK_P",
                Point::mm(14.0, 12.0),
                Nm::from_mm(0.5),
                LayerId(1),
                Some(n_for),
            );
            // - on B.Cu at (12.0, 16.0) blocking track on B.Cu inside Signal trunk
            b.add_smd_circle_pad(
                "FP_TRUNK_B",
                Point::mm(12.0, 16.0),
                Nm::from_mm(0.5),
                LayerId(2),
                Some(n_for),
            );

            // Keepouts:
            // - F.Cu keepout at [2.75..3.25, 1.75..2.25] blocking fixed track statically
            b.add_keepout(
                "KO_TR",
                Rect::from_mm(2.75, 1.75, 3.25, 2.25),
                LayerSet::Single(LayerId(0)),
            );
            // - F.Cu keepout at [3.75..4.25, 5.75..6.25] blocking fixed via statically
            b.add_keepout(
                "KO_VIA",
                Rect::from_mm(3.75, 5.75, 4.25, 6.25),
                LayerSet::Single(LayerId(0)),
            );
            // - F.Cu keepout at [10.0..11.5, 11.5..17.5] blocking vias on F.Cu across trunks
            b.add_keepout(
                "KO_TRUNK_F",
                Rect::from_mm(10.0, 11.5, 11.5, 17.5),
                LayerSet::Single(LayerId(0)),
            );
            // - In1.Cu keepout at [15.5..16.5, 11.5..12.5] blocking via on In1.Cu
            b.add_keepout(
                "KO_TRUNK_P",
                Rect::from_mm(15.5, 11.5, 16.5, 12.5),
                LayerSet::Single(LayerId(1)),
            );
            // - B.Cu keepout at [10.5..11.25, 15.5..16.5] blocking track on B.Cu
            b.add_keepout(
                "KO_TRUNK_B",
                Rect::from_mm(10.5, 15.5, 11.25, 16.5),
                LayerSet::Single(LayerId(2)),
            );

            // Pads for resolve_pad_entries_for_pad tests:
            // - Clear THT pad at (18.0, 2.0)
            b.add_pad(
                "THT_CLEAR",
                Point::mm(18.0, 2.0),
                PadShape::Circle {
                    diameter: Nm::from_mm(0.8),
                },
                0,
                LayerSet::All,
                Some(n1),
                Some(Nm::from_mm(0.4)),
            );
            // - Keepout-covered THT pad at (18.0, 6.0) (keepout on F.Cu and B.Cu -> Tier 3)
            b.add_pad(
                "THT_T3",
                Point::mm(18.0, 6.0),
                PadShape::Circle {
                    diameter: Nm::from_mm(0.8),
                },
                0,
                LayerSet::All,
                Some(n1),
                Some(Nm::from_mm(0.4)),
            );
            b.add_keepout("KO_T3", Rect::from_mm(16.5, 4.5, 19.5, 7.5), LayerSet::All);
            // - SMD pad ONLY on In1.Cu (Power layer) at (18.0, 9.0)
            b.add_smd_circle_pad(
                "SMD_PWR",
                Point::mm(18.0, 9.0),
                Nm::from_mm(0.8),
                LayerId(1),
                Some(n1),
            );
            // - SMD pad on F.Cu at (18.0, 12.0) adjacent to a foreign fixed track blocking its
            //   right-side Tier-1 cell (18.25, 12.0), while statically & pad unblocked.
            b.add_smd_circle_pad(
                "SMD_FIX_BLK",
                Point::mm(18.0, 12.0),
                Nm::from_mm(0.8),
                LayerId(0),
                Some(n1),
            );

            (b.build(), n1, n_for)
        };

        let make_seed = |n1: NetId, n_for: NetId| RouteSeed {
            locked_tracks: vec![
                // Fixed track of n1 shifted by -1 nm in y so y=2.25mm is at exact reach + 1nm (250_001 nm).
                Track {
                    net: n1,
                    layer: LayerId(0),
                    start: Point::nm(Nm::from_mm(2.0).0, Nm::from_mm(2.0).0 - 1),
                    end: Point::nm(Nm::from_mm(8.0).0, Nm::from_mm(2.0).0 - 1),
                    width: Nm::from_um(250),
                },
                // Foreign fixed track blocking n1 fixed track at (5.0, 2.0)
                Track {
                    net: n_for,
                    layer: LayerId(0),
                    start: Point::mm(5.0, 1.5),
                    end: Point::mm(5.0, 2.5),
                    width: Nm::from_um(250),
                },
                // Foreign fixed track blocking n1 fixed via at (8.0, 6.0)
                Track {
                    net: n_for,
                    layer: LayerId(0),
                    start: Point::mm(8.0, 5.5),
                    end: Point::mm(8.0, 6.5),
                    width: Nm::from_um(250),
                },
                // Foreign fixed track blocking Signal trunk on B.Cu at (14.0, 16.0)
                Track {
                    net: n_for,
                    layer: LayerId(2),
                    start: Point::mm(14.0, 15.5),
                    end: Point::mm(14.0, 16.5),
                    width: Nm::from_um(250),
                },
                // Foreign fixed track blocking right-side Tier-1 cell (18.25, 12.0) of SMD_FIX_BLK
                Track {
                    net: n_for,
                    layer: LayerId(0),
                    start: Point::mm(18.6, 11.5),
                    end: Point::mm(18.6, 12.5),
                    width: Nm::from_um(250),
                },
            ],
            locked_vias: vec![
                // Clear fixed via of n1 at (2.0, 6.0 - 1nm), diam=0.75mm (reach = 0.5mm = 500_000nm -> y=6.5mm is 500_001nm)
                Via {
                    net: n1,
                    position: Point::nm(Nm::from_mm(2.0).0, Nm::from_mm(6.0).0 - 1),
                    diameter: Nm::from_um(750),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(2),
                },
                // Fixed via of n1 at (4.0, 6.0) inside KO_VIA
                Via {
                    net: n1,
                    position: Point::mm(4.0, 6.0),
                    diameter: Nm::from_um(750),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(2),
                },
                // Fixed via of n1 at (6.0, 6.0) on FP_VIA
                Via {
                    net: n1,
                    position: Point::mm(6.0, 6.0),
                    diameter: Nm::from_um(750),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(2),
                },
                // Fixed via of n1 at (8.0, 6.0) on foreign fixed track
                Via {
                    net: n1,
                    position: Point::mm(8.0, 6.0),
                    diameter: Nm::from_um(750),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(2),
                },
                // Foreign fixed via blocking Power trunk at (13.0, 12.0) on F.Cu..B.Cu
                Via {
                    net: n_for,
                    position: Point::mm(13.0, 12.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(2),
                },
                // Foreign fixed via blocking Power trunk at (17.0, 12.0) on In1.Cu..B.Cu
                Via {
                    net: n_for,
                    position: Point::mm(17.0, 12.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(1),
                    end_layer: LayerId(2),
                },
            ],
            plane_trunks: vec![
                // Trunk 0: Power layer (In1.Cu) covering [10..18, 10..14]
                PlaneTrunk {
                    net: n1,
                    layer: LayerId(1),
                    polygons: vec![FilledPolygon::new(
                        rect_poly(10.0, 10.0, 18.0, 14.0),
                        vec![],
                    )],
                },
                // Trunk 1: Signal layer (B.Cu) covering [10..18, 15..18]
                PlaneTrunk {
                    net: n1,
                    layer: LayerId(2),
                    polygons: vec![FilledPolygon::new(
                        rect_poly(10.0, 15.0, 18.0, 18.0),
                        vec![],
                    )],
                },
            ],
            ..Default::default()
        };

        // --- Pass A: allow_blind_buried_vias = false ---
        let (board, n1, n_for) = build_board(false);
        let seed = make_seed(n1, n_for);
        let cfg = GridConfig::default();
        let mut eng = GridEngine::new_seeded(&board, &cfg, &seed).unwrap();
        let active_w = board.effective_trace_width(n1);
        let active_clr = board.effective_clearance(Some(n1), Some(n1));
        eng.pad_obstacles.begin_net(eng.geom, &board, n1).unwrap();
        eng.fixed_copper.begin_net(eng.geom, &board, n1);

        let comp = SeededComponent {
            local_pads: Vec::new(),
            fixed_track_indices: vec![0],
            fixed_via_indices: vec![0, 1, 2, 3],
            trunk_indices: vec![0, 1],
        };
        let mut bboxes = vec![LayerBbox::EMPTY; eng.geom.nl as usize];
        eng.tree_epoch += 1;
        let ep = eng.tree_epoch;
        eng.stamp_component_seeded_targets(&comp, n1, active_w, active_clr, ep, &mut bboxes);

        let is_stamped = |eng: &GridEngine, x: f64, y: f64, l: u8| {
            let (gx, gy) = eng.snap_point(Point::mm(x, y));
            eng.tree_gen[eng.idx(gx, gy, l)] == ep
        };

        // Fixed track assertions:
        assert!(is_stamped(&eng, 2.0, 2.0, 0), "clear cell on fixed track");
        assert!(
            is_stamped(&eng, 2.0, 2.25, 0),
            "exact reach + CONTACT_EPS_NM boundary cell on fixed track"
        );
        assert!(
            !is_stamped(&eng, 2.0, 2.5, 0),
            "outside reach of fixed track"
        );
        assert!(
            !is_stamped(&eng, 3.0, 2.0, 0),
            "statically blocked on fixed track"
        );
        assert!(!is_stamped(&eng, 4.0, 2.0, 0), "pad-blocked on fixed track");
        assert!(
            !is_stamped(&eng, 5.0, 2.0, 0),
            "fixed-copper-blocked on fixed track"
        );

        // Fixed via assertions:
        assert!(is_stamped(&eng, 2.0, 6.0, 0), "clear cell on fixed via");
        assert!(
            is_stamped(&eng, 2.0, 6.5, 0),
            "exact reach + CONTACT_EPS_NM boundary cell on fixed via"
        );
        assert!(
            !is_stamped(&eng, 2.0, 6.75, 0),
            "outside reach of fixed via"
        );
        assert!(
            !is_stamped(&eng, 4.0, 6.0, 0),
            "statically blocked on fixed via"
        );
        assert!(!is_stamped(&eng, 6.0, 6.0, 0), "pad-blocked on fixed via");
        assert!(
            !is_stamped(&eng, 8.0, 6.0, 0),
            "fixed-copper-blocked on fixed via"
        );

        // Power trunk (In1.Cu, allow_bb=false):
        assert!(
            is_stamped(&eng, 15.0, 10.5, 1),
            "clear cell inside Power trunk"
        );
        assert!(
            !is_stamped(&eng, 10.75, 12.0, 1),
            "F.Cu keepout blocks via on Power trunk"
        );
        assert!(
            !is_stamped(&eng, 12.0, 12.0, 1),
            "F.Cu foreign pad blocks via on Power trunk"
        );
        assert!(
            !is_stamped(&eng, 13.0, 12.0, 1),
            "F.Cu foreign fixed via blocks via on Power trunk"
        );

        // Signal trunk (B.Cu, allow_bb=false):
        assert!(
            is_stamped(&eng, 10.25, 16.0, 2),
            "F.Cu keepout blocks via, but Signal trunk allows track_ok on B.Cu"
        );
        assert!(
            !is_stamped(&eng, 10.75, 16.0, 2),
            "F.Cu keepout + B.Cu keepout blocks both via and track on Signal trunk"
        );
        assert!(
            !is_stamped(&eng, 12.0, 16.0, 2),
            "B.Cu foreign pad blocks both via and track on Signal trunk"
        );
        assert!(
            !is_stamped(&eng, 14.0, 16.0, 2),
            "B.Cu foreign fixed track blocks track (and via clearance) on Signal trunk"
        );

        // resolve_pad_entries_for_pad assertions:
        let idx_tht_clear = board
            .pads
            .iter()
            .position(|p| p.name == "THT_CLEAR")
            .unwrap();
        let idx_tht_t3 = board.pads.iter().position(|p| p.name == "THT_T3").unwrap();
        let idx_smd_pwr = board.pads.iter().position(|p| p.name == "SMD_PWR").unwrap();

        let mut entries = Vec::new();
        eng.resolve_pad_entries_for_pad(n1, active_w, active_clr, idx_tht_clear, &mut entries);
        assert!(!entries.is_empty());
        assert!(
            entries.iter().all(|e| eng.cell_of(e.cell_idx).l != 1),
            "Power layer must be skipped for clear THT pad entries"
        );

        entries.clear();
        eng.resolve_pad_entries_for_pad(n1, active_w, active_clr, idx_tht_t3, &mut entries);
        assert!(!entries.is_empty());
        assert!(entries.iter().all(|e| e.is_tier3));
        assert!(
            entries.iter().all(|e| eng.cell_of(e.cell_idx).l != 1),
            "Tier-3 fallback must prefer track-allowed layers over Power layer"
        );

        entries.clear();
        eng.resolve_pad_entries_for_pad(n1, active_w, active_clr, idx_smd_pwr, &mut entries);
        assert_eq!(entries.len(), 1);
        assert!(entries[0].is_tier3);
        assert_eq!(eng.cell_of(entries[0].cell_idx).l, 1);

        // SMD_FIX_BLK: right-side Tier-1 cell (18.25, 12.0) is blocked ONLY by foreign fixed track
        // (statically & pad unblocked), so it must be excluded from Tier-1 entries.
        let idx_smd_fix = board
            .pads
            .iter()
            .position(|p| p.name == "SMD_FIX_BLK")
            .unwrap();
        let (fx, fy) = eng.snap_point(Point::mm(18.25, 12.0));
        let fixed_blk_cell = eng.idx(fx, fy, 0);
        assert!(!eng.is_track_cell_statically_blocked(fx, fy, 0, fixed_blk_cell, active_w));
        assert!(!eng.pad_obstacles.is_track_blocked(
            eng.geom,
            &board,
            &eng.pad_trees,
            eng.max_clr,
            fixed_blk_cell,
            n1,
            active_w,
            active_clr,
        ));
        assert!(eng.fixed_copper.is_track_blocked(
            eng.geom,
            &board,
            fixed_blk_cell,
            n1,
            active_w,
            active_clr,
        ));
        entries.clear();
        eng.resolve_pad_entries_for_pad(n1, active_w, active_clr, idx_smd_fix, &mut entries);
        assert!(!entries.is_empty());
        assert!(
            entries.iter().all(|e| e.cell_idx != fixed_blk_cell),
            "fixed-copper-blocked Tier-1 cell must be skipped"
        );

        eng.fixed_copper.end_net(eng.geom, &board, n1);
        eng.pad_obstacles.end_net(eng.geom, &board, n1);

        // --- Pass B: allow_blind_buried_vias = true ---
        let (board_bb, n1_bb, n_for_bb) = build_board(true);
        let seed_bb = make_seed(n1_bb, n_for_bb);
        let mut eng_bb = GridEngine::new_seeded(&board_bb, &cfg, &seed_bb).unwrap();
        eng_bb
            .pad_obstacles
            .begin_net(eng_bb.geom, &board_bb, n1_bb)
            .unwrap();
        eng_bb.fixed_copper.begin_net(eng_bb.geom, &board_bb, n1_bb);
        let comp_bb = SeededComponent {
            local_pads: Vec::new(),
            fixed_track_indices: Vec::new(),
            fixed_via_indices: Vec::new(),
            trunk_indices: vec![0],
        };
        let mut bboxes_bb = vec![LayerBbox::EMPTY; eng_bb.geom.nl as usize];
        eng_bb.tree_epoch += 1;
        let ep_bb = eng_bb.tree_epoch;
        eng_bb.stamp_component_seeded_targets(
            &comp_bb,
            n1_bb,
            active_w,
            active_clr,
            ep_bb,
            &mut bboxes_bb,
        );
        let is_stamped_bb = |x: f64, y: f64, l: u8| {
            let (gx, gy) = eng_bb.snap_point(Point::mm(x, y));
            eng_bb.tree_gen[eng_bb.idx(gx, gy, l)] == ep_bb
        };
        assert!(
            is_stamped_bb(10.75, 12.0, 1),
            "with allow_bb=true, F.Cu keepout must NOT block In1.Cu trunk"
        );
        assert!(
            !is_stamped_bb(16.0, 12.0, 1),
            "with allow_bb=true, In1.Cu keepout blocks via on In1.Cu trunk"
        );
        assert!(
            !is_stamped_bb(14.0, 12.0, 1),
            "with allow_bb=true, In1.Cu foreign pad blocks via on In1.Cu trunk"
        );
        assert!(
            !is_stamped_bb(17.0, 12.0, 1),
            "with allow_bb=true, In1.Cu foreign fixed via blocks via on In1.Cu trunk"
        );
        eng_bb.fixed_copper.end_net(eng_bb.geom, &board_bb, n1_bb);
        eng_bb.pad_obstacles.end_net(eng_bb.geom, &board_bb, n1_bb);
    }

    #[test]
    fn astar_search_diag_side_guard_bend_layer_bias_and_history_costs() {
        let mut b = Board::builder("astar_costs", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
        let n1 = b.add_net("N1");
        let n_for = b.add_net("FOR");
        // Foreign pad placed at (5.55, 4.95) with diameter 0.4mm (r=0.2mm):
        //   endpoints (5.0, 5.0) and (5.5, 5.5) are clear (dist >= 0.35mm > 0.325mm),
        //   while the diagonal segment (5.0, 5.0) -> (5.5, 5.5) passes at edge distance
        //   ~0.224mm < 0.325mm, so PAD_EDGE_NEARBY + pad_trees BVH blocks the direct diagonal!
        b.add_smd_circle_pad(
            "FP_SIDE",
            Point::mm(5.55, 4.95),
            Nm::from_mm(0.4),
            LayerId(0),
            Some(n_for),
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ortho_cost: 100,
            diag_cost: 141,
            bend_cost: 50,
            layer_bias_cost: 20,
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).unwrap();
        let active_w = board.effective_trace_width(n1);
        eng.pad_obstacles.begin_net(eng.geom, &board, n1).unwrap();

        // 1. Diagonal exact pad BVH check via `PAD_EDGE_NEARBY`:
        //    From (5.0, 5.0) to (5.5, 5.5) on L0: both endpoints are clear, yet the diagonal
        //    violates FP_SIDE, so A* must NOT take the direct diagonal (takes 2 ortho steps -> len == 3).
        let (sx, sy) = eng.snap_point(Point::mm(5.0, 5.0));
        let (tx, ty) = eng.snap_point(Point::mm(5.5, 5.5));
        let path_diag = eng
            .astar_search(
                n1,
                &[eng.idx(sx, sy, 0)],
                &[eng.idx(tx, ty, 0)],
                &[],
                active_w,
                400,
            )
            .unwrap();
        assert_eq!(
            path_diag.len(),
            3,
            "exact diagonal pad BVH check must prevent violating direct diagonal"
        );

        // 2. Straight east on L0 (2 ortho steps): no bend cost (dir==8 on first step, same dir on second).
        let (bx, by) = eng.snap_point(Point::mm(2.0, 2.0));
        let src_b = eng.idx(bx, by, 0);
        let dst_straight = eng.idx(bx + 2, by, 0);
        eng.astar_search(n1, &[src_b], &[dst_straight], &[], active_w, 400)
            .unwrap();
        assert_eq!(eng.g_score[dst_straight], 200);

        // 3. Forced bend on L0: from (2.0, 2.0) to (2.5, 2.5) with high diag_cost so it takes
        //    1 east + 1 north (1 bend = +50, 1 wrong-dir vertical on even L0 = +20) => 270.
        let cfg_bend = GridConfig {
            diag_cost: 10_000,
            ..cfg
        };
        let mut eng_bend = GridEngine::new(&board, &cfg_bend).unwrap();
        eng_bend
            .pad_obstacles
            .begin_net(eng_bend.geom, &board, n1)
            .unwrap();
        let dst_bend = eng_bend.idx(bx + 1, by + 1, 0);
        eng_bend
            .astar_search(n1, &[src_b], &[dst_bend], &[], active_w, 400)
            .unwrap();
        assert_eq!(eng_bend.g_score[dst_bend], 270);
        eng_bend.pad_obstacles.end_net(eng_bend.geom, &board, n1);

        // 4. Vertical move on odd layer L1 (preferred direction -> NO layer_bias_cost):
        let src_l1 = eng.idx(bx, by, 1);
        let dst_l1_v = eng.idx(bx, by + 1, 1);
        eng.astar_search(n1, &[src_l1], &[dst_l1_v], &[], active_w, 400)
            .unwrap();
        assert_eq!(eng.g_score[dst_l1_v], 100);

        // 5. History / 4 cost when occ == 0 (history = 12 -> +3, killing > -> >=, / -> %, / -> *):
        let dst_hist = eng.idx(bx + 1, by, 0);
        eng.occ_track[dst_hist] = 0;
        eng.history[dst_hist] = 12;
        eng.astar_search(n1, &[src_b], &[dst_hist], &[], active_w, 400)
            .unwrap();
        assert_eq!(eng.g_score[dst_hist], 103);

        eng.pad_obstacles.end_net(eng.geom, &board, n1);
    }

    #[test]
    fn wide_trace_via_does_not_land_on_track_blocked_non_target_cell() {
        // Regression test for combined_unit CI failure: when active_w (0.80mm) > via_diameter
        // (0.60mm), a cell on L1 can be via-legal (d = 0.525mm >= 0.30 + 0.20 = 0.50mm) yet
        // track-blocked (d = 0.525mm < 0.40 + 0.20 = 0.60mm) by a foreign SMD pad on L1.
        // A* must not drop a via onto that non-target cell and emit a 0.80mm track from it.
        let mut b = Board::builder("wide_via_landing", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.20),
                via_diameter: Nm::from_mm(0.60),
                via_drill: Nm::from_mm(0.30),
                edge_clearance: Nm::from_mm(0.30),
                ..pcb_core::DesignRules::default()
            });
        let n_wide = b.add_net("PWR");
        let n_foreign = b.add_net("SIG");

        // Foreign SMD pad on L1 at (5.0, 5.75), height 0.45mm (half-height 0.225mm).
        // Distance from cell (5.0, 5.0) to pad edge is 0.75 - 0.225 = 0.525mm:
        //   via-legal:     0.525 >= 0.30 + 0.20 = 0.500mm
        //   track-blocked: 0.525 <  0.40 + 0.20 = 0.600mm
        b.add_smd_rect_pad(
            "FOREIGN.1",
            Point::mm(5.0, 5.75),
            Nm::from_mm(0.60),
            Nm::from_mm(0.45),
            LayerId(1),
            Some(n_foreign),
        );
        let mut board = b.build();
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_wide)
            .unwrap()
            .trace_width = Some(Nm::from_mm(0.80));

        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            ..GridConfig::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).unwrap();
        let active_w = board.effective_trace_width(n_wide);
        let active_clr = board.effective_clearance(Some(n_wide), Some(n_wide));
        eng.pad_obstacles
            .begin_net(eng.geom, &board, n_wide)
            .unwrap();

        let (cx, cy) = eng.snap_point(Point::mm(5.0, 5.0));
        let src_l0 = eng.idx(cx, cy, 0);
        let landing_l1 = eng.idx(cx, cy, 1);
        let dst_l1 = eng.idx(cx, cy - 4, 1); // (5.0, 4.0) on L1

        assert!(
            !eng.pad_obstacles.is_via_blocked(
                eng.geom,
                &board,
                &eng.pad_trees,
                eng.max_clr,
                landing_l1,
                n_wide,
                active_clr,
            ),
            "landing cell must be via-legal to exercise the wide-trace via-landing bug"
        );
        assert!(
            eng.pad_obstacles.is_track_blocked(
                eng.geom,
                &board,
                &eng.pad_trees,
                eng.max_clr,
                landing_l1,
                n_wide,
                active_w,
                active_clr,
            ),
            "landing cell must be track-blocked at active_w = 0.80mm"
        );

        let path = eng
            .astar_search(n_wide, &[src_l0], &[dst_l1], &[], active_w, 400)
            .unwrap();
        assert!(
            !path.contains(&Cell { x: cx, y: cy, l: 1 }),
            "A* must not drop a via onto a track-blocked non-target cell on L1; got path={path:?}"
        );
        eng.pad_obstacles.end_net(eng.geom, &board, n_wide);

        // Isolate L0 source `(cx, cy, 0)` so the ONLY path to L1 is an in-place via at `(cx, cy)`:
        // 1. Landing cell blocked ONLY by foreign pad (statically & fixed clear) -> MUST fail!
        //    (Kills `|| -> &&` on `static || pad_obstacles` at via landing!)
        let mut eng_pad_iso = GridEngine::new(&board, &cfg).unwrap();
        for &(dx, dy) in &DIRS {
            if let Some((nx, ny)) = eng_pad_iso.offset_xy(cx, cy, dx, dy) {
                let id = eng_pad_iso.idx(nx, ny, 0);
                eng_pad_iso.static_flags[id] |= crate::grid::STATIC_TRACK_BLOCKED;
            }
        }
        eng_pad_iso
            .pad_obstacles
            .begin_net(eng_pad_iso.geom, &board, n_wide)
            .unwrap();
        assert!(
            matches!(
                eng_pad_iso.astar_search(n_wide, &[src_l0], &[dst_l1], &[], active_w, 400),
                Err(RouteError::RoutingFailed(_))
            ),
            "isolated L0 source must refuse via landing on pad-track-blocked non-target cell"
        );
        assert_ne!(
            eng_pad_iso.seen_gen[landing_l1], eng_pad_iso.cur_gen,
            "pad-track-blocked via landing cell must be pruned before A* expansion"
        );
        eng_pad_iso
            .pad_obstacles
            .end_net(eng_pad_iso.geom, &board, n_wide);

        // 2. Landing cell blocked ONLY by foreign fixed track (statically & pad clear, via-legal) -> MUST fail!
        //    (Kills `|| -> &&` on `... || fixed_copper` at via landing!)
        let mut b_fix = Board::builder("wide_via_fix", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.20),
                via_diameter: Nm::from_mm(0.60),
                via_drill: Nm::from_mm(0.30),
                edge_clearance: Nm::from_mm(0.30),
                ..pcb_core::DesignRules::default()
            });
        let n_wf = b_fix.add_net_with_rules("PWR", Some(Nm::from_mm(0.80)), None);
        let n_ff = b_fix.add_net("SIG");
        let board_fix = b_fix.build();
        // Foreign fixed track on L1 along y = 5.65 (w=0.20 -> hw=0.10):
        // Distance to (5.0, 5.0) is 0.65mm:
        //   via req = 0.10 + 0.30 + 0.20 = 0.60mm -> VIA LEGAL!
        //   track req = 0.10 + 0.40 + 0.20 = 0.70mm -> TRACK BLOCKED!
        let seed_fix = pcb_core::RouteSeed {
            locked_tracks: vec![Track {
                start: Point::mm(4.5, 5.65),
                end: Point::mm(5.5, 5.65),
                width: Nm::from_mm(0.20),
                layer: LayerId(1),
                net: n_ff,
            }],
            ..Default::default()
        };
        let mut eng_fix = GridEngine::new_seeded(&board_fix, &cfg, &seed_fix).unwrap();
        for &(dx, dy) in &DIRS {
            if let Some((nx, ny)) = eng_fix.offset_xy(cx, cy, dx, dy) {
                let id = eng_fix.idx(nx, ny, 0);
                eng_fix.static_flags[id] |= crate::grid::STATIC_TRACK_BLOCKED;
            }
        }
        eng_fix
            .fixed_copper
            .begin_net(eng_fix.geom, &board_fix, n_wf);
        assert!(
            matches!(
                eng_fix.astar_search(n_wf, &[src_l0], &[dst_l1], &[], active_w, 400),
                Err(RouteError::RoutingFailed(_))
            ),
            "isolated L0 source must refuse via landing on fixed-copper-track-blocked non-target cell"
        );
        assert_ne!(
            eng_fix.seen_gen[landing_l1], eng_fix.cur_gen,
            "fixed-copper-track-blocked via landing cell must be pruned before A* expansion"
        );
        eng_fix.fixed_copper.end_net(eng_fix.geom, &board_fix, n_wf);
    }

    #[test]
    fn collect_necked_stub_conflicts_filters_occupancy_and_exact_geometry() {
        use pcb_core::DesignRules;

        let mut b = Board::builder("collect_necked", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2),
                clearance: Nm::from_mm(0.2),
                ..Default::default()
            });
        let n_sig = b.add_net("SIG");
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.8)), None);
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).unwrap();
        let sig_rule = eng.rule_index_for_net(n_sig);
        let pwr_rule = eng.rule_index_for_net(n_pwr);

        let c_a = eng.idx(16, 20, 0);
        let c_b = eng.idx(18, 20, 0);
        let c_c = eng.idx(20, 20, 0);
        let r_pwr = NetRoute {
            net_id: n_pwr,
            rule_idx: pwr_rule,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: vec![StubSegment {
                seg: Segment::new(Point::mm(4.0, 5.0), Point::mm(5.0, 5.0)),
                layer: 0,
                width: Nm::from_mm(0.25),
            }],
            stub_check_cells: Vec::new(),
            necked_stub_checks: vec![NeckedStubCheck {
                stub_idx: 0,
                cells: vec![c_a, c_b, c_c],
            }],
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        let r_sig_clear = NetRoute {
            net_id: n_sig,
            rule_idx: sig_rule,
            paths: vec![vec![
                Cell { x: 16, y: 22, l: 0 },
                Cell { x: 20, y: 22, l: 0 },
            ]],
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        let r_sig_close = NetRoute {
            paths: vec![vec![
                Cell { x: 16, y: 21, l: 0 },
                Cell { x: 20, y: 21, l: 0 },
            ]],
            ..r_sig_clear.clone()
        };

        let routes_clear = vec![Some(r_sig_clear), Some(r_pwr.clone())];
        let routes_close = vec![Some(r_sig_close), Some(r_pwr.clone())];
        let mut cc = Vec::new();

        // 1. All cells occ == 0 with close foreign route -> empty (kills `> -> <` and `&& -> ||`).
        eng.collect_necked_stub_conflicts(&r_pwr, &routes_close, 1, &mut cc);
        assert!(cc.is_empty());

        // 2. All cells occ == 1 with close foreign route -> empty (kills `> -> >=` and `> -> ==`).
        eng.occ_track[c_a] = 1;
        eng.occ_track[c_b] = 1;
        eng.occ_track[c_c] = 1;
        eng.collect_necked_stub_conflicts(&r_pwr, &routes_close, 1, &mut cc);
        assert!(cc.is_empty());

        // 3. occ == 2 with geometrically clear foreign route -> empty (kills `&& -> ||`).
        eng.occ_track[c_a] = 2;
        eng.collect_necked_stub_conflicts(&r_pwr, &routes_clear, 1, &mut cc);
        assert!(cc.is_empty());

        // 4. Mixed occ (c_a=2, c_b=1, c_c=3) with close foreign route -> pushes exactly [c_a, c_c]
        //    (kills replace with (), and `> -> == / < / >=` on both checks).
        eng.occ_track[c_a] = 2;
        eng.occ_track[c_b] = 1;
        eng.occ_track[c_c] = 3;
        eng.collect_necked_stub_conflicts(&r_pwr, &routes_close, 1, &mut cc);
        assert_eq!(cc, vec![c_a as u32, c_c as u32]);
    }

    #[test]
    fn resolve_pad_entries_neckdown_radius_caps_edge_clearance_layers_and_ladder_break() {
        use pcb_core::DesignRules;

        // 1. Dynamic tier2_radius formula & max_neckdown_length exact boundary:
        //    pitch = 0.25mm, active_w = 0.60mm, active_clr = 0.15mm
        //    -> (0.60 + 0.15) / 0.25 = 3.0 -> ceil = 3 -> + 1 = 4 pitches (1.00mm).
        //    max_neckdown_length = 1.50mm -> cap_r = floor(1.50 / 0.25) = 6 pitches.
        let mut b = Board::builder("neck_radius", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.20),
                min_trace_width: Some(Nm::from_mm(0.15)),
                clearance: Nm::from_mm(0.15),
                edge_clearance: Nm::from_mm(0.20),
                ..Default::default()
            });
        let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.60)), None);
        b.add_smd_circle_pad(
            "P_CENTER",
            Point::mm(5.0, 5.0),
            Nm::from_mm(0.20),
            LayerId(0),
            Some(pwr),
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            max_neckdown_length: Nm::from_mm(1.50),
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).unwrap();
        let active_w = Nm::from_mm(0.60);
        let active_clr = Nm::from_mm(0.15);

        // Block all cells on L0 except (gx + 4, gy) = (6.0mm, 5.0mm), 4 pitches (1.00mm) away.
        // Real req_r = 4 finds it as Tier-2; `-`, `+ 1 -> * 1`, and `/ -> %` all give radius <= 3 -> Tier-3!
        let (gx, gy) = eng.snap_point(Point::mm(5.0, 5.0));
        let c4 = eng.idx(gx + 4, gy, 0);
        let c5 = eng.idx(gx + 5, gy, 0);
        let saved_flags = eng.static_flags.clone();
        for f in &mut eng.static_flags {
            *f |= crate::grid::STATIC_TRACK_BLOCKED;
        }
        eng.static_flags[c4] = saved_flags[c4];
        let mut entries = Vec::new();
        eng.resolve_pad_entries_for_pad(pwr, active_w, active_clr, 0, &mut entries);
        assert_eq!(entries.len(), 1);
        assert!(!entries[0].is_tier3);
        assert_eq!(entries[0].cell_idx, c4);

        // Now unblock ONLY (gx + 5, gy) = 5 pitches (1.25mm <= 1.50mm max_neckdown_length):
        // Real req_r = 4 must NOT reach 5 pitches -> Tier-3! (`+ -> *` gives cap_r = 6 -> finds Tier-2!)
        eng.static_flags[c4] |= crate::grid::STATIC_TRACK_BLOCKED;
        eng.static_flags[c5] = saved_flags[c5];
        entries.clear();
        eng.resolve_pad_entries_for_pad(pwr, active_w, active_clr, 0, &mut entries);
        assert!(
            entries.iter().all(|e| e.is_tier3),
            "5-pitch cell exceeds req_r=4 and must fall back to Tier-3"
        );

        // Exact max_neckdown_length boundary (`d == max_neck_f` allowed -> kills `> -> >=` and `> -> ==`):
        // Set max_neckdown_length = 1.00mm (exact distance to gx + 4).
        let cfg_exact = GridConfig {
            pitch: Nm::from_mm(0.25),
            max_neckdown_length: Nm::from_mm(1.00),
            ..Default::default()
        };
        let mut eng_exact = GridEngine::new(&board, &cfg_exact).unwrap();
        let c4_exact = eng_exact.idx(gx + 4, gy, 0);
        let saved_exact = eng_exact.static_flags.clone();
        for f in &mut eng_exact.static_flags {
            *f |= crate::grid::STATIC_TRACK_BLOCKED;
        }
        eng_exact.static_flags[c4_exact] = saved_exact[c4_exact];
        entries.clear();
        eng_exact.resolve_pad_entries_for_pad(pwr, active_w, active_clr, 0, &mut entries);
        assert_eq!(entries.len(), 1);
        assert!(
            !entries[0].is_tier3,
            "cell at exact d == max_neckdown_length must be accepted"
        );

        // 2. cap_r `/ -> *` check: off-grid pad at x = 5.10mm (gx=20 at 5.0mm, +0.4*pitch),
        //    max_neckdown_length = 0.70mm -> cap_r = floor(0.70 / 0.25) = 2.
        //    Cell gx + 3 = 5.75mm has d = 0.65mm <= 0.70mm, but dx = 3 > cap_r = 2 so it is
        //    outside tier2_radius = min(req_r=4, cap_r=2) = 2 (while `*` gives huge cap_r -> finds it!).
        let mut b_cap = Board::builder("cap_r", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.20),
                clearance: Nm::from_mm(0.15),
                ..Default::default()
            });
        let p_cap = b_cap.add_net_with_rules("PWR", Some(Nm::from_mm(0.60)), None);
        b_cap.add_smd_circle_pad(
            "P_OFF",
            Point::mm(5.10, 5.0),
            Nm::from_mm(0.10),
            LayerId(0),
            Some(p_cap),
        );
        let board_cap = b_cap.build();
        let cfg_cap = GridConfig {
            pitch: Nm::from_mm(0.25),
            max_neckdown_length: Nm::from_mm(0.70),
            ..Default::default()
        };
        let mut eng_cap = GridEngine::new(&board_cap, &cfg_cap).unwrap();
        let (cgx, cgy) = eng_cap.snap_point(Point::mm(5.10, 5.0));
        let c_cap = eng_cap.idx(cgx + 3, cgy, 0);
        let saved_cap = eng_cap.static_flags.clone();
        for f in &mut eng_cap.static_flags {
            *f |= crate::grid::STATIC_TRACK_BLOCKED;
        }
        eng_cap.static_flags[c_cap] = saved_cap[c_cap];
        entries.clear();
        eng_cap.resolve_pad_entries_for_pad(p_cap, active_w, active_clr, 0, &mut entries);
        assert!(
            entries.iter().all(|e| e.is_tier3),
            "dx=3 must be outside cap_r=2"
        );

        // 3. dist_cutoff = min_dist + 0.5 * pitch_f (`* -> +` and `* -> /` in collect_tier2_entries_on_layer):
        //    pitch = 0.50mm (half pitch = 0.25mm). Pad at (5.10, 5.0).
        //    Unblock cells at:
        //      (gx+1, gy) = (5.5, 5.0) -> d = 0.40mm (min_dist = 0.40mm, cutoff = 0.65mm)
        //      (gx-1, gy) = (4.5, 5.0) -> d = 0.60mm <= 0.65mm (included by `*`, excluded by `/`)
        //      (gx+2, gy) = (6.0, 5.0) -> d = 0.90mm > 0.65mm, <= 0.40 + 0.50mm (excluded by `*`, included by `+`)
        let cfg_cut = GridConfig {
            pitch: Nm::from_mm(0.50),
            max_neckdown_length: Nm::from_mm(2.0),
            ..Default::default()
        };
        let mut eng_cut = GridEngine::new(&board_cap, &cfg_cut).unwrap();
        let (kgx, kgy) = eng_cut.snap_point(Point::mm(5.10, 5.0));
        let saved_cut = eng_cut.static_flags.clone();
        for f in &mut eng_cut.static_flags {
            *f |= crate::grid::STATIC_TRACK_BLOCKED;
        }
        let c_min = eng_cut.idx(kgx + 1, kgy, 0);
        let c_mid = eng_cut.idx(kgx - 1, kgy, 0);
        let c_far = eng_cut.idx(kgx + 2, kgy, 0);
        eng_cut.static_flags[c_min] = saved_cut[c_min];
        eng_cut.static_flags[c_mid] = saved_cut[c_mid];
        eng_cut.static_flags[c_far] = saved_cut[c_far];
        entries.clear();
        eng_cut.resolve_pad_entries_for_pad(
            p_cap,
            Nm::from_mm(0.20),
            Nm::from_mm(0.15),
            0,
            &mut entries,
        );
        let got_cells: Vec<usize> = entries.iter().map(|e| e.cell_idx).collect();
        assert!(got_cells.contains(&c_min));
        assert!(
            got_cells.contains(&c_mid),
            "cell at min_dist + 0.20mm <= min_dist + 0.5*pitch must be included"
        );
        assert!(
            !got_cells.contains(&c_far),
            "cell at min_dist + 0.50mm > min_dist + 0.5*pitch must be excluded"
        );

        // 4. Pass 2 neckdown checks:
        //    - L0-only pad on 2-layer Signal board: Pass 2 must NOT emit L1 entries (`|| -> &&`).
        //    - 3-step ladder [0.80, 0.40, 0.20]:
        //      (a) When 0.40 succeeds and 0.20 would also succeed, Pass 2 MUST break after 0.40
        //          (`> -> ==` and `> -> <`).
        //      (b) When 0.40 fails and 0.20 succeeds, Pass 2 MUST continue to 0.20 (`> -> >=`).
        //    - Edge clearance `cand_edge_t = edge_clearance + candidate_w/2` (`+ -> -`):
        //      Pad near board edge at x = 0.45mm with edge_clearance = 0.30mm:
        //      at candidate_w = 0.40mm (edge_t = 0.50mm > 0.45mm -> blocked!),
        //      at candidate_w = 0.20mm (edge_t = 0.40mm <= 0.45mm -> passes!).
        let mut b_p2 = Board::builder("pass2_checks", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.20),
                min_trace_width: Some(Nm::from_mm(0.20)),
                clearance: Nm::from_mm(0.15),
                edge_clearance: Nm::from_mm(0.30),
                ..Default::default()
            });
        let p2_net = b_p2.add_net_with_rules("PWR", Some(Nm::from_mm(0.80)), None);
        let f_net = b_p2.add_net("F");
        // Pad 0: 0.40mm circle at (5.0, 5.0) on L0 only; flanking foreign pads at x=4.40, 5.60 (d=0.60mm):
        //   0.80mm stub needs 0.40 + 0.10 + 0.15 = 0.65mm > 0.60mm -> FAILS Pass 1!
        //   0.40mm stub needs 0.20 + 0.10 + 0.15 = 0.45mm <= 0.60mm -> SUCCEEDS at 0.40mm!
        b_p2.add_smd_circle_pad(
            "P_MID_STEP",
            Point::mm(5.0, 5.0),
            Nm::from_mm(0.40),
            LayerId(0),
            Some(p2_net),
        );
        b_p2.add_smd_circle_pad(
            "F_L",
            Point::mm(4.40, 5.0),
            Nm::from_mm(0.20),
            LayerId(0),
            Some(f_net),
        );
        b_p2.add_smd_circle_pad(
            "F_R",
            Point::mm(5.60, 5.0),
            Nm::from_mm(0.20),
            LayerId(0),
            Some(f_net),
        );
        // Pad 3: 0.40mm circle at (0.45, 8.0) near left board edge (margin = 0.45mm, edge_clr = 0.30mm):
        //   0.80mm fails (edge_t = 0.70mm > 0.45mm);
        //   0.40mm fails (edge_t = 0.50mm > 0.45mm; `+ -> -` would give 0.10mm <= 0.45mm -> falsely passes!);
        //   0.20mm passes (edge_t = 0.40mm <= 0.45mm; `> -> >=` would break after 0.40mm -> Tier-3!).
        b_p2.add_smd_circle_pad(
            "P_EDGE_STEP",
            Point::mm(0.45, 8.0),
            Nm::from_mm(0.40),
            LayerId(0),
            Some(p2_net),
        );
        let board_p2 = b_p2.build();
        let cfg_p2 = GridConfig::default();
        let mut eng_p2 = GridEngine::new(&board_p2, &cfg_p2).unwrap();
        eng_p2
            .pad_obstacles
            .begin_net(eng_p2.geom, &board_p2, p2_net)
            .unwrap();

        // Check Pad 0: must stop at 0.40mm and stay on L0 only.
        entries.clear();
        eng_p2.resolve_pad_entries_for_pad(
            p2_net,
            Nm::from_mm(0.80),
            Nm::from_mm(0.15),
            0,
            &mut entries,
        );
        assert!(!entries.is_empty());
        assert!(
            entries.iter().all(|e| !e.is_tier3
                && e.stub_width == Nm::from_mm(0.40)
                && eng_p2.cell_of(e.cell_idx).l == 0),
            "Pass 2 must stop at 0.40mm on L0 only; got {entries:?}"
        );

        // Check Pad 3 (edge pad): must reject 0.40mm via cand_edge_t and succeed at 0.20mm.
        entries.clear();
        eng_p2.resolve_pad_entries_for_pad(
            p2_net,
            Nm::from_mm(0.80),
            Nm::from_mm(0.15),
            3,
            &mut entries,
        );
        assert!(!entries.is_empty());
        assert!(
            entries
                .iter()
                .all(|e| !e.is_tier3 && e.stub_width == Nm::from_mm(0.20)),
            "edge pad must skip 0.40mm (edge_t=0.50 > 0.45) and succeed at 0.20mm; got {entries:?}"
        );
        eng_p2.pad_obstacles.end_net(eng_p2.geom, &board_p2, p2_net);
    }

    #[test]
    fn is_stub_clear_enforces_unflashed_barrel_and_entries_remain_flashed_only() {
        let mut b =
            Board::builder("grid_unflashed_stub", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(4);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");

        // Same-net partial-layer THT pad on N1 (flashed on L0 & L3 only).
        b.add_pad(
            "SELF_THT",
            Point::mm(3.0, 6.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            pcb_core::LayerSet::Some(vec![pcb_core::LayerId(0), pcb_core::LayerId(3)]),
            Some(n1),
            Some(Nm::from_mm(0.6)),
        );
        b.add_smd_circle_pad(
            "N1_END",
            Point::mm(17.0, 6.0),
            Nm::from_mm(0.8),
            pcb_core::LayerId(1),
            Some(n1),
        );
        // Foreign partial-layer THT pad on N2 directly on the midline (flashed on L0 & L3 only,
        // shape = 1.4 mm, drill = 0.8 mm).
        b.add_pad(
            "FOREIGN_THT",
            Point::mm(10.0, 6.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            0,
            pcb_core::LayerSet::Some(vec![pcb_core::LayerId(0), pcb_core::LayerId(3)]),
            Some(n2),
            Some(Nm::from_mm(0.8)),
        );
        // Foreign flashed THT pad with drill (1.0 mm) > shape (0.6 mm) at (14.0, 6.0).
        b.add_pad(
            "FOREIGN_DRILL_GT",
            Point::mm(14.0, 6.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(0.6),
            },
            0,
            pcb_core::LayerSet::All,
            Some(n2),
            Some(Nm::from_mm(1.0)),
        );
        let board = b.build();
        let cfg = crate::GridConfig::default();
        let mut eng = GridEngine::new(&board, &cfg).unwrap();

        let w = board.rules.trace_width;
        let clr = board.rules.clearance;
        let edge_t = board.rules.edge_clearance.0 as f64 + w.half_f64();

        // 1. Stub on unflashed L1 piercing FOREIGN_THT's 0.8 mm barrel -> BLOCKED!
        assert!(
            !eng.is_stub_clear(
                Segment::new(Point::mm(8.0, 6.0), Point::mm(12.0, 6.0)),
                1,
                n1,
                w,
                clr,
                edge_t
            ),
            "stub on unflashed L1 through foreign THT barrel must be rejected"
        );
        // Stub on unflashed L1 at y = 6.0 + 0.4 + 0.125 + 0.2 = 6.725 mm (inside outer shape 7.025 mm!) -> CLEAR!
        assert!(
            eng.is_stub_clear(
                Segment::new(Point::mm(8.0, 6.725), Point::mm(12.0, 6.725)),
                1,
                n1,
                w,
                clr,
                edge_t
            ),
            "stub on unflashed L1 at exact barrel clearance must be accepted"
        );
        // 2. Stub on flashed L0 near FOREIGN_DRILL_GT at y = 6.75 mm (outside shape clr 6.625,
        //    inside drill clr 6.825) -> BLOCKED; at exact y = 6.825 mm (hits BVH, clear of drill) -> CLEAR!
        assert!(
            !eng.is_stub_clear(
                Segment::new(Point::mm(12.5, 6.75), Point::mm(15.5, 6.75)),
                0,
                n1,
                w,
                clr,
                edge_t
            ),
            "stub on flashed L0 violating drill > shape clearance must be rejected"
        );
        assert!(
            eng.is_stub_clear(
                Segment::new(Point::mm(12.5, 6.825), Point::mm(15.5, 6.825)),
                0,
                n1,
                w,
                clr,
                edge_t
            ),
            "stub on flashed L0 at exact drill > shape clearance must be accepted"
        );

        // 3. resolve_pad_entries_for_pad on SELF_THT (flashed on L0 & L3 only) stays flashed-only!
        eng.pad_obstacles.begin_net(eng.geom, &board, n1).unwrap();
        let mut entries = Vec::new();
        eng.resolve_pad_entries_for_pad(n1, w, clr, 0, &mut entries);
        assert!(!entries.is_empty());
        assert!(
            entries.iter().all(|e| {
                let l = eng.cell_of(e.cell_idx).l;
                l == 0 || l == 3
            }),
            "resolve_pad_entries_for_pad must remain flashed-only: {entries:?}"
        );
        eng.pad_obstacles.end_net(eng.geom, &board, n1);

        // 4. End-to-end GridRouter route on N1 routes cleanly around FOREIGN_THT barrel with clean DRC!
        let router = crate::GridRouter::new(cfg);
        let scenario = pcb_harness::Scenario {
            id: "grid_unflashed_stub",
            description: "grid router clears unflashed THT barrel",
            board,
        };
        let outcome = pcb_harness::run_scenario(
            &router,
            &scenario,
            &pcb_harness::HarnessConfig {
                output_dir: None,
                ..Default::default()
            },
        );
        assert!(
            outcome.passed(),
            "GridRouter must clear unflashed THT barrels: {:?}",
            outcome.drc
        );
    }

    #[test]
    fn astar_polls_cancellation_every_1024_pops_and_rolls_back_cleanly() {
        use std::cell::Cell as StdCell;

        // U-shaped keepout maze forcing > 2,500 A* pops on a single net.
        let mut b = Board::builder("cancel_maze", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).layers(1);
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P_IN",
            Point::mm(10.0, 15.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P_OUT",
            Point::mm(22.0, 15.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n1),
        );
        // Pocket enclosing P_IN on East, North, and South so A* must fill the pocket before
        // escaping out the West opening around x = 4.0 mm.
        b.add_keepout(
            "WALL_E",
            Rect::from_mm(14.0, 4.0, 15.0, 26.0),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "WALL_N",
            Rect::from_mm(4.0, 25.0, 15.0, 26.0),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "WALL_S",
            Rect::from_mm(4.0, 4.0, 15.0, 5.0),
            LayerSet::Single(LayerId(0)),
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            ..Default::default()
        };

        struct CountingCancelObserver {
            cancel_on_poll: usize,
            polls: StdCell<usize>,
        }
        impl RouteObserver for CountingCancelObserver {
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

        // 1. Uncancelled run succeeds and polls exactly once per 1,024 pops inside A*.
        let mut eng_ok = GridEngine::new(&board, &cfg).expect("eng_ok");
        let obs_ok = CountingCancelObserver {
            cancel_on_poll: usize::MAX,
            polls: StdCell::new(0),
        };
        eng_ok
            .route_net(n1, 400, Some(&obs_ok))
            .expect("uncancelled maze must route");
        assert!(
            eng_ok.pops >= 2048,
            "expected maze to exceed 2,048 pops, got {}",
            eng_ok.pops
        );
        assert_eq!(
            obs_ok.polls.get(),
            (eng_ok.pops / 1024) as usize,
            "A* must poll is_cancelled() exactly once every 1,024 pops"
        );

        // 2. Cancelling on the 1st in-A* poll aborts immediately at pop 1,024 and rolls back cleanly.
        let mut eng_cancel = GridEngine::new(&board, &cfg).expect("eng_cancel");
        let snap_track = eng_cancel.pad_obstacles.heap_bytes();
        let obs_cancel = CountingCancelObserver {
            cancel_on_poll: 1,
            polls: StdCell::new(0),
        };
        let err = eng_cancel
            .route_net(n1, 400, Some(&obs_cancel))
            .expect_err("must unwind as Cancelled");
        assert_eq!(err, RouteError::Cancelled);
        assert_eq!(
            eng_cancel.pops, 1024,
            "cancellation must fire immediately at pop 1,024"
        );
        assert_eq!(obs_cancel.polls.get(), 1);
        assert_eq!(eng_cancel.pad_obstacles.heap_bytes(), snap_track);

        // 3. Full GridRouter::route_seeded_observed cancels inside A* after the 4 boundary polls
        //    (lib.rs, run start, iter 1 start, net 0 start -> poll #5 is pop 1,024 inside A*).
        let router = crate::GridRouter::new(cfg);
        let mut obs_e2e = CountingCancelObserver {
            cancel_on_poll: 5,
            polls: StdCell::new(0),
        };
        let err_e2e = pcb_core::SeededRouter::route_seeded_observed(
            &router,
            &board,
            &pcb_core::RouteSeed::default(),
            Some(&mut obs_e2e),
        )
        .expect_err("end-to-end route must cancel inside A* pop loop");
        assert_eq!(err_e2e, RouteError::Cancelled);
        assert_eq!(obs_e2e.polls.get(), 5);
    }

    #[test]
    fn astar_cost_arithmetic_saturates_without_overflow() {
        let mut bboxes = [LayerBbox::EMPTY; 2];
        bboxes[0].include(100, 100);
        bboxes[1].include(100, 100);
        let h_same = octile_dist_to_tree(
            Cell { x: 0, y: 0, l: 0 },
            &bboxes,
            u32::MAX / 2,
            u32::MAX / 2,
            u32::MAX / 2,
        );
        assert_eq!(h_same, u32::MAX);
        let h_via = octile_dist_to_tree(
            Cell {
                x: 100,
                y: 100,
                l: 0,
            },
            &[LayerBbox::EMPTY, bboxes[1]],
            100,
            141,
            u32::MAX,
        );
        assert_eq!(h_via, u32::MAX);
        assert_eq!(history_increment(u32::MAX), u32::MAX);
        assert_eq!(history_increment(u32::MAX / 10), u32::MAX);

        // Extreme bend_cost & layer_bias_cost saturate cleanly inside A* without overflow/panic.
        let mut b = Board::builder("sat_cost", Rect::from_mm(0.0, 0.0, 6.0, 6.0)).layers(1);
        let n1 = b.add_net("N1");
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ortho_cost: 1_000_000_000,
            diag_cost: u32::MAX,
            bend_cost: 1_500_000_000,
            layer_bias_cost: 1_500_000_000,
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).expect("eng");
        let src = eng.idx(4, 4, 0);
        let dst_one = eng.idx(4, 5, 0); // wrong-dir vertical on even L0: ortho + layer_bias = 2.5B
        let path = eng
            .astar_search(n1, &[src], &[dst_one], &[], board.rules.trace_width, 400)
            .expect("saturating A* must not overflow");
        assert_eq!(path.last().copied(), Some(Cell { x: 4, y: 5, l: 0 }));
        assert_eq!(eng.g_score[dst_one], 2_500_000_000);

        // Overflowing bend_cost + layer_bias_cost saturates to u32::MAX without panicking.
        let cfg_max = GridConfig {
            pitch: Nm::from_mm(0.5),
            ortho_cost: u32::MAX - 10,
            diag_cost: u32::MAX,
            bend_cost: u32::MAX,
            layer_bias_cost: u32::MAX,
            ..Default::default()
        };
        let mut eng_max = GridEngine::new(&board, &cfg_max).expect("eng_max");
        let _ = eng_max.astar_search(
            n1,
            &[eng_max.idx(4, 4, 0)],
            &[eng_max.idx(5, 5, 0)],
            &[],
            board.rules.trace_width,
            u32::MAX,
        );
    }

    #[test]
    fn plane_trunk_target_stamping_forwards_track_and_fixed_overrides() {
        use pcb_core::{DesignRules, Layer, LayerRole, PlaneTrunk, Polygon, RouteSeed};

        // 2-layer Signal board with base trace_width = 0.40 mm, clearance = 0.20 mm:
        // - N_NARROW: trace_width = 0.15 mm (< 0.40 mm) -> uses track_override & fixed_override
        // - N_HV:     trace_width = 0.40 mm, clearance = 0.40 mm -> annular override
        // - N_OTHER:  owns foreign pad + foreign fixed track
        let mut b = Board::builder("trunk_ov", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.40),
                clearance: Nm::from_mm(0.20),
                via_diameter: Nm::from_mm(0.60),
                via_drill: Nm::from_mm(0.30),
                edge_clearance: Nm::from_mm(0.30),
                ..Default::default()
            });
        let n_narrow = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.15)), None);
        let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.40)));
        let n_other = b.add_net("OTHER");

        // Foreign SMD pad on L0 at (4.0, 4.0), d=0.40mm (r=0.20mm).
        // Cell (8, 9) = (4.0, 4.5) is 0.50 - 0.20 = 0.30mm from pad edge:
        //   - Base (0.40mm, c=0.20): req = 0.40mm -> BLOCKED (0.30 < 0.40)
        //   - Narrow (0.15mm, c=0.20): req = 0.275mm -> CLEAR (0.30 >= 0.275)!
        //   - Via (d=0.60mm, c=0.20): req = 0.50mm -> BLOCKED (so via_ok == false, isolating track_ok!)
        b.add_smd_circle_pad(
            "F_PAD",
            Point::mm(4.0, 4.0),
            Nm::from_mm(0.40),
            LayerId(0),
            Some(n_other),
        );
        // Foreign SMD pad on L0 at (8.0, 8.0), d=0.40mm (r=0.20mm):
        // Cell (16, 17) = (8.0, 8.5) is 0.30mm from pad edge (blocked at base),
        // Cell (16, 18) = (8.0, 9.0) is 0.80mm from pad edge; let's use pitch 0.25mm so
        // cell at (8.0, 8.75) is 0.55mm from pad edge:
        //   - Base (0.40, c=0.20): req = 0.40mm -> CLEAR
        //   - Via (0.60, c=0.20): req = 0.50mm -> wait, for N_HV via req = 0.30 + 0.40 = 0.70mm -> BLOCKED!
        //   - N_HV track (0.40, c=0.40): req = 0.60mm -> BLOCKED (0.55 < 0.60)!
        b.add_smd_circle_pad(
            "F_PAD_HV",
            Point::mm(8.0, 8.0),
            Nm::from_mm(0.40),
            LayerId(0),
            Some(n_other),
        );
        let board = b.build();

        // Foreign fixed track on L0 for N_OTHER along y = 4.0, x in [7.5, 8.5], w = 0.20mm (hw = 0.10mm).
        // Cell (32, 18) = (8.0, 4.5) is dy=0.50mm from centerline:
        //   - Base (0.40, c=0.20): req = 0.10 + 0.20 + 0.20 = 0.50mm -> let's place track at y = 4.05:
        //     dy = 0.45mm: Base req = 0.50mm -> BLOCKED; Narrow req = 0.10 + 0.075 + 0.20 = 0.375mm -> CLEAR!
        //     Via req = 0.10 + 0.30 + 0.20 = 0.60mm -> BLOCKED (isolating track_ok)!
        let fixed_tr = Track {
            start: Point::mm(7.5, 4.05),
            end: Point::mm(8.5, 4.05),
            width: Nm::from_mm(0.20),
            layer: LayerId(0),
            net: n_other,
        };
        let trunk_poly = pcb_core::FilledPolygon::solid(Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(10.0, 10.0),
            Point::mm(2.0, 10.0),
        ]));
        let seed = RouteSeed {
            locked_tracks: vec![fixed_tr],
            plane_trunks: vec![
                PlaneTrunk {
                    net: n_narrow,
                    layer: LayerId(0),
                    polygons: vec![trunk_poly.clone()],
                },
                PlaneTrunk {
                    net: n_hv,
                    layer: LayerId(0),
                    polygons: vec![trunk_poly],
                },
            ],
            ..Default::default()
        };
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            ..Default::default()
        };
        let mut eng = GridEngine::new_seeded(&board, &cfg, &seed).expect("eng");
        let nl = eng.geom.nl as usize;

        // 1. Narrow net: both pad-adjacent (16, 18) = (4.0, 4.5) and fixed-track-adjacent
        //    (32, 18) = (8.0, 4.5) MUST be stamped into tree_gen via lazy exact BVH queries.
        eng.pad_obstacles
            .begin_net(eng.geom, &board, n_narrow)
            .unwrap();
        eng.fixed_copper.begin_net(eng.geom, &board, n_narrow);
        let ep1 = eng.next_tree_epoch();
        let mut bb1 = [LayerBbox::EMPTY; 256];
        let comp_narrow = SeededComponent {
            local_pads: Vec::new(),
            fixed_track_indices: Vec::new(),
            fixed_via_indices: Vec::new(),
            trunk_indices: vec![0],
        };
        eng.stamp_component_seeded_targets(
            &comp_narrow,
            n_narrow,
            Nm::from_mm(0.15),
            board.effective_clearance(Some(n_narrow), Some(n_narrow)),
            ep1,
            &mut bb1[..nl],
        );
        assert_eq!(
            eng.tree_gen[eng.idx(16, 18, 0)],
            ep1,
            "narrow PlaneTrunk cell clear under pad lazy BVH must be stamped"
        );
        assert_eq!(
            eng.tree_gen[eng.idx(32, 18, 0)],
            ep1,
            "narrow PlaneTrunk cell clear under fixed lazy BVH must be stamped"
        );
        eng.fixed_copper.end_net(eng.geom, &board, n_narrow);
        eng.pad_obstacles.end_net(eng.geom, &board, n_narrow);

        // 2. Elevated-clearance HV net: cell (32, 35) = (8.0, 8.75) (0.55mm from F_PAD_HV)
        //    must NOT be stamped into tree_gen (blocked at HV req 0.60mm).
        eng.pad_obstacles.begin_net(eng.geom, &board, n_hv).unwrap();
        eng.fixed_copper.begin_net(eng.geom, &board, n_hv);
        let ep2 = eng.next_tree_epoch();
        let mut bb2 = [LayerBbox::EMPTY; 256];
        let comp_hv = SeededComponent {
            local_pads: Vec::new(),
            fixed_track_indices: Vec::new(),
            fixed_via_indices: Vec::new(),
            trunk_indices: vec![1],
        };
        eng.stamp_component_seeded_targets(
            &comp_hv,
            n_hv,
            Nm::from_mm(0.40),
            board.effective_clearance(Some(n_hv), Some(n_hv)),
            ep2,
            &mut bb2[..nl],
        );
        assert_ne!(
            eng.tree_gen[eng.idx(32, 35, 0)],
            ep2,
            "HV PlaneTrunk cell violating elevated clearance must NOT be stamped"
        );
        eng.fixed_copper.end_net(eng.geom, &board, n_hv);
        eng.pad_obstacles.end_net(eng.geom, &board, n_hv);
    }

    #[test]
    fn best_iteration_retention_emits_lowest_conflict_snapshot_on_max_iterations_expiry() {
        use pcb_core::{RouteSeed, Router, SeededRouter};

        // Case 1 (later iteration strictly worsens):
        // 1-layer board with a horizontal rail M across y=5.0, a vertical net V crossing M at x=5.0,
        // and a parallel horizontal rail T at y=7.0. Keepouts force V to cross M; on iter 1 V crosses
        // M straight across (compact, fewest conflicts); on iter 2, history at (5.0, 5.0) pushes V
        // onto a wider/longer detour that strictly worsens `(conflicts, size)`.
        // Using an observer to capture the final iteration's live routes proves iter 2 actually
        // diverged from iter 1 while `out_2.solution` restored iter 1's snapshot!
        // Pin all 4 pads (1.0 mm diameter) 1.0 mm from the 4 edges of a 1-layer board with
        // edge_clearance=0.5 mm so NO track can pass behind any pad (Jordan curve theorem:
        // M and V MUST cross on every iteration). Iter 1 produces straight shortest paths
        // (1 congested cell, minimal wirelength); later iterations detour around history
        // while still crossing, so max_iterations expiry must restore iter 1's snapshot!
        let mut b = Board::builder("best_iter_worse", Rect::from_mm(0.0, 0.0, 12.0, 10.0))
            .layers(1)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.20),
                edge_clearance: Nm::from_mm(0.50),
                ..Default::default()
            });
        let n_m = b.add_net("M");
        let n_v = b.add_net("V");
        b.add_smd_circle_pad(
            "M1",
            Point::mm(1.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_m),
        );
        b.add_smd_circle_pad(
            "M2",
            Point::mm(11.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_m),
        );
        b.add_smd_circle_pad(
            "V1",
            Point::mm(6.0, 1.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_v),
        );
        b.add_smd_circle_pad(
            "V2",
            Point::mm(6.0, 9.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_v),
        );
        let board = b.build();

        struct LastIterTracker {
            by_net: std::collections::BTreeMap<NetId, Vec<Track>>,
        }
        impl RouteObserver for LastIterTracker {
            fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
                if let RouteEvent::NetRouted { net, tracks, .. } = event {
                    self.by_net.insert(net, tracks);
                }
                ControlFlow::Continue(())
            }
        }

        let cfg_1 = GridConfig {
            pitch: Nm::from_mm(0.5),
            max_iterations: 1,
            emit_debug_overlay: false,
            ..Default::default()
        };
        let cfg_4 = GridConfig {
            max_iterations: 4,
            ..cfg_1.clone()
        };
        let out_1 = crate::GridRouter::new(cfg_1.clone())
            .route(&board)
            .expect("iter 1");
        let mut tracker = LastIterTracker {
            by_net: std::collections::BTreeMap::new(),
        };
        let out_4 = crate::GridRouter::new(cfg_4)
            .route_seeded_observed(&board, &RouteSeed::default(), Some(&mut tracker))
            .expect("iter 4");
        assert_eq!(out_4.stats.iterations, 4);
        let live_iter4_tracks: Vec<Track> = tracker.by_net.into_values().flatten().collect();
        // Verify later iteration actually diverged (oscillated/detoured) while best-iteration
        // retention restored iter 1's strictly better snapshot!
        assert_ne!(
            live_iter4_tracks, out_1.solution.tracks,
            "iter 4 live routes must diverge from iter 1 to test best-snapshot restoration"
        );
        assert_eq!(
            out_4.solution.tracks, out_1.solution.tracks,
            "max_iterations expiry must restore iter 1's lower-(conflicts, size) snapshot"
        );

        // Case 2 (later iteration strictly improves while still non-converged):
        // Separate Left room [0..10] (unresolvable Jordan-pinned Pair 1) from Right room
        // [12..22] (resolvable Pair 2 in open space) with a full-height keepout wall at
        // x=[10..11]. Iter 1 crosses in both rooms; iter 2 resolves Right room while Left
        // stays unresolvable (still non-converged!), proving `key < prev` adopts strictly
        // improved later snapshots.
        let mut b_imp = Board::builder("best_iter_improve", Rect::from_mm(0.0, 0.0, 22.0, 10.0))
            .layers(1)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.20),
                edge_clearance: Nm::from_mm(0.50),
                ..Default::default()
            });
        let nm = b_imp.add_net("M");
        let nv = b_imp.add_net("V");
        let na = b_imp.add_net("A");
        let nb = b_imp.add_net("B");
        b_imp.add_keepout(
            "WALL",
            Rect::from_mm(10.0, 0.0, 11.0, 10.0),
            LayerSet::Single(LayerId(0)),
        );
        // Unresolvable Pair 1 in left room [0..10]
        b_imp.add_smd_circle_pad(
            "M1",
            Point::mm(1.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(nm),
        );
        b_imp.add_smd_circle_pad(
            "M2",
            Point::mm(9.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(nm),
        );
        b_imp.add_smd_circle_pad(
            "V1",
            Point::mm(5.0, 1.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(nv),
        );
        b_imp.add_smd_circle_pad(
            "V2",
            Point::mm(5.0, 9.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(nv),
        );
        // Resolvable Pair 2 in right room [12..22]: crosses on iter 1, resolves cleanly on iter 2.
        b_imp.add_smd_circle_pad(
            "A1",
            Point::mm(15.0, 5.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(na),
        );
        b_imp.add_smd_circle_pad(
            "A2",
            Point::mm(19.0, 5.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(na),
        );
        b_imp.add_smd_circle_pad(
            "B1",
            Point::mm(17.0, 3.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(nb),
        );
        b_imp.add_smd_circle_pad(
            "B2",
            Point::mm(17.0, 7.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(nb),
        );
        let board_imp = b_imp.build();
        let out_imp_1 = pcb_harness::run_scenario(
            &crate::GridRouter::new(GridConfig {
                pitch: Nm::from_mm(0.5),
                max_iterations: 1,
                emit_debug_overlay: false,
                ..Default::default()
            }),
            &pcb_harness::Scenario {
                id: "best_imp_1",
                description: "iter 1 has 2 crossings",
                board: board_imp.clone(),
            },
            &pcb_harness::HarnessConfig {
                output_dir: None,
                ..Default::default()
            },
        );
        let out_imp_3 = pcb_harness::run_scenario(
            &crate::GridRouter::new(GridConfig {
                pitch: Nm::from_mm(0.5),
                max_iterations: 3,
                emit_debug_overlay: false,
                ..Default::default()
            }),
            &pcb_harness::Scenario {
                id: "best_imp_3",
                description: "iter 3 resolves Pair 2 while Pair 1 stays unresolvable",
                board: board_imp,
            },
            &pcb_harness::HarnessConfig {
                output_dir: None,
                ..Default::default()
            },
        );
        assert_eq!(out_imp_3.stats.iterations, 3);
        assert!(
            out_imp_3.drc.violations.len() < out_imp_1.drc.violations.len(),
            "best-iteration retention must adopt strictly lower-conflict later iteration: iter3={} vs iter1={}",
            out_imp_3.drc.violations.len(),
            out_imp_1.drc.violations.len()
        );

        // Case 3 (exact tie on `(conflict_score, size_score)` with distinct geometry):
        // M connects (1.0, 4.0) -> (11.0, 6.0) across V (6.0, 1.0) -> (6.0, 9.0).
        // On iter 1 and iter 2, M shifts its 45-deg transition to cross V at a different
        // cell with identical `(conflict_score, size_score)` (same cell count, 1 crossing).
        // Strict `<` preserves iter 1's snapshot instead of replacing it on a tie.
        let mut b_tie = Board::builder("best_iter_tie", Rect::from_mm(0.0, 0.0, 12.0, 10.0))
            .layers(1)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.20),
                edge_clearance: Nm::from_mm(0.50),
                ..Default::default()
            });
        let tm = b_tie.add_net("M");
        let tv = b_tie.add_net("V");
        b_tie.add_smd_circle_pad(
            "M1",
            Point::mm(1.0, 4.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(tm),
        );
        b_tie.add_smd_circle_pad(
            "M2",
            Point::mm(11.0, 6.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(tm),
        );
        b_tie.add_smd_circle_pad(
            "V1",
            Point::mm(6.0, 1.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(tv),
        );
        b_tie.add_smd_circle_pad(
            "V2",
            Point::mm(6.0, 9.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(tv),
        );
        let board_tie = b_tie.build();
        let tie_1 = crate::GridRouter::new(cfg_1.clone())
            .route(&board_tie)
            .expect("tie iter 1");
        let mut tie_tracker = LastIterTracker {
            by_net: std::collections::BTreeMap::new(),
        };
        let tie_2 = crate::GridRouter::new(GridConfig {
            max_iterations: 2,
            ..cfg_1
        })
        .route_seeded_observed(&board_tie, &RouteSeed::default(), Some(&mut tie_tracker))
        .expect("tie iter 2");
        assert_eq!(tie_2.stats.iterations, 2);
        let live_tie2_tracks: Vec<Track> = tie_tracker.by_net.into_values().flatten().collect();
        assert_ne!(
            live_tie2_tracks, tie_1.solution.tracks,
            "iter 2 must shift the crossing symmetrically so tie-breaking is exercised"
        );
        assert_eq!(
            tie_2.solution.tracks, tie_1.solution.tracks,
            "strict `<` must keep the earlier snapshot on an exact (conflicts, size) tie"
        );
    }

    #[test]
    fn astar_edge_nearby_bit_guards_and_tier3_source_fixed_copper_boundary() {
        use pcb_core::{DesignRules, RouteSeed};

        let mut b = Board::builder("edge_guards", Rect::from_mm(0.0, 0.0, 12.0, 10.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.20),
                edge_clearance: Nm::from_mm(0.30),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n_for = b.add_net("FOR");

        // Foreign SMD circle pad (d=0.40mm, r=0.20mm) at (5.25, 4.50):
        // East edge (10,10)->(11,10) = (5.0,5.0)->(5.5,5.0) has both endpoints clear (0.359mm >= 0.325mm)
        // yet midpoint edge distance 0.30mm < 0.325mm (violating!).
        b.add_smd_circle_pad(
            "F_PAD",
            Point::mm(5.25, 4.50),
            Nm::from_mm(0.40),
            LayerId(0),
            Some(n_for),
        );
        // Keepout for Tier-3 source test at (2.25, 2.0): East edge (4,4)->(5,4) = (2.0,2.0)->(2.5,2.0)
        // has STATIC_ORTHO_E_BLOCKED on (4,4), while (5,4) is clear!
        b.add_keepout(
            "KO_T3",
            Rect::from_mm(2.20, 1.95, 2.30, 2.05),
            LayerSet::Single(LayerId(0)),
        );
        let board = b.build();

        // Locked foreign tracks:
        // 1. Sagitta track at (8.25, 3.50)->(8.25, 4.58) (w=0.25mm): East edge (16,10)->(17,10) =
        //    (8.0,5.0)->(8.5,5.0) has both endpoints clear yet midpoint violates (0.42 < 0.45mm)!
        // 2. Parallel corridor tracks at y=7.40 and y=8.60 spanning x in [3.0..7.0]:
        //    y=8.0 (row 16) is 0.60mm from both tracks (CLEAR since req=0.45mm!), yet within
        //    FIXED_EDGE_NEARBY (0.45 + 0.3536 = 0.8036mm), so EVERY cell in row 16 has
        //    FIXED_EDGE_NEARBY set and MUST remain passable (kills `delete !` and `&& -> ||`!).
        // 3. Fixed track directly covering cell (3, 4) = (1.5, 2.0) next to Tier-3 source (4, 4)
        //    so stepping West from Tier-3 source (4, 4) to (3, 4) tests `fixed_copper.is_track_blocked`
        //    even when `skip_tier3_edge == true` (kills `|| -> &&` on fixed_copper node check!).
        let seed = RouteSeed {
            locked_tracks: vec![
                Track {
                    start: Point::mm(8.25, 3.50),
                    end: Point::mm(8.25, 4.58),
                    width: Nm::from_mm(0.25),
                    layer: LayerId(0),
                    net: n_for,
                },
                Track {
                    start: Point::mm(3.0, 7.40),
                    end: Point::mm(7.0, 7.40),
                    width: Nm::from_mm(0.25),
                    layer: LayerId(0),
                    net: n_for,
                },
                Track {
                    start: Point::mm(3.0, 8.60),
                    end: Point::mm(7.0, 8.60),
                    width: Nm::from_mm(0.25),
                    layer: LayerId(0),
                    net: n_for,
                },
                Track {
                    start: Point::mm(1.5, 1.8),
                    end: Point::mm(1.5, 2.2),
                    width: Nm::from_mm(0.25),
                    layer: LayerId(0),
                    net: n_for,
                },
            ],
            ..Default::default()
        };
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.50),
            ..Default::default()
        };
        let mut eng = GridEngine::new_seeded(&board, &cfg, &seed).expect("eng");
        let w = board.rules.trace_width;
        let clr = board.rules.clearance;
        let nl = eng.geom.nl as usize;

        // 1. PAD_EDGE_NEARBY single-endpoint OR (`| -> &`) and skip (`& -> |`):
        let c10 = eng.idx(10, 10, 0);
        let c11 = eng.idx(11, 10, 0);
        let saved_c10 = eng.static_flags[c10];
        let saved_c11 = eng.static_flags[c11];
        assert_ne!(saved_c10 & PAD_EDGE_NEARBY, 0);
        assert_ne!(saved_c11 & PAD_EDGE_NEARBY, 0);

        // 1a. Set PAD_EDGE_NEARBY ONLY on c10 (clear on c11): OR must still run BVH and detour!
        eng.static_flags[c11] &= !PAD_EDGE_NEARBY;
        let p_one_end = eng
            .astar_search(n1, &[c10], &[c11], &[], w, 400)
            .expect("detour");
        assert!(
            p_one_end.len() > 2,
            "single-endpoint PAD_EDGE_NEARBY must trigger pad BVH and prevent direct step"
        );

        // 1b. Clear PAD_EDGE_NEARBY on BOTH c10 & c11: fast-path must skip pad BVH -> direct 2-cell step!
        eng.static_flags[c10] &= !PAD_EDGE_NEARBY;
        let p_pad_skip = eng
            .astar_search(n1, &[c10], &[c11], &[], w, 400)
            .expect("direct skip");
        assert_eq!(
            p_pad_skip.len(),
            2,
            "clearing PAD_EDGE_NEARBY on both endpoints must skip pad BVH in O(1)"
        );
        eng.static_flags[c10] = saved_c10;
        eng.static_flags[c11] = saved_c11;

        // 2. FIXED_EDGE_NEARBY skip (`& -> |`) and legal pass-through corridor (`delete !`, `&& -> ||`):
        let c16 = eng.idx(16, 10, 0);
        let c17 = eng.idx(17, 10, 0);
        let saved_c16 = eng.static_flags[c16];
        let saved_c17 = eng.static_flags[c17];
        assert_ne!(saved_c16 & FIXED_EDGE_NEARBY, 0);
        // With FIXED_EDGE_NEARBY intact -> detours (> 2 cells).
        let p_fix_detour = eng
            .astar_search(n1, &[c16], &[c17], &[], w, 400)
            .expect("fixed detour");
        assert!(p_fix_detour.len() > 2);
        // Clearing FIXED_EDGE_NEARBY on both endpoints skips fixed BVH -> direct 2-cell step!
        eng.static_flags[c16] &= !FIXED_EDGE_NEARBY;
        eng.static_flags[c17] &= !FIXED_EDGE_NEARBY;
        let p_fix_skip = eng
            .astar_search(n1, &[c16], &[c17], &[], w, 400)
            .expect("fixed skip");
        assert_eq!(
            p_fix_skip.len(),
            2,
            "clearing FIXED_EDGE_NEARBY on both endpoints must skip fixed BVH in O(1)"
        );
        eng.static_flags[c16] = saved_c16;
        eng.static_flags[c17] = saved_c17;

        // Corridor along y=8.0 (row 16, x=8..=12): every cell has FIXED_EDGE_NEARBY set and is CLEAR!
        let corr_src = eng.idx(8, 16, 0);
        let corr_dst = eng.idx(12, 16, 0);
        assert_ne!(eng.static_flags[corr_src] & FIXED_EDGE_NEARBY, 0);
        assert_ne!(eng.static_flags[corr_dst] & FIXED_EDGE_NEARBY, 0);
        let p_corr = eng
            .astar_search(n1, &[corr_src], &[corr_dst], &[], w, 400)
            .expect("legal FIXED_EDGE_NEARBY corridor must remain passable");
        assert_eq!(
            p_corr.len(),
            5,
            "straight 4-step legal corridor through FIXED_EDGE_NEARBY cells must not be blocked"
        );

        // 3. Tier-3 source cell (4, 4) with STATIC_ORTHO_E_BLOCKED on East edge (4,4)->(5,4)
        //    and fixed-copper blocked West neighbor (3, 4):
        let t3_src = eng.idx(4, 4, 0);
        let t3_east = eng.idx(5, 4, 0);
        let t3_west = eng.idx(3, 4, 0);
        assert!(eng.is_static_ortho_blocked(t3_src, true));
        assert!(
            eng.fixed_copper
                .is_track_blocked(eng.geom, &board, t3_west, n1, w, clr)
        );
        assert!(!eng.is_static_track_blocked(t3_west));
        assert!(!eng.pad_obstacles.is_track_blocked(
            eng.geom,
            &board,
            &eng.pad_trees,
            eng.max_clr,
            t3_west,
            n1,
            w,
            clr,
        ));

        // Without Tier-3 source: direct East step (4,4)->(5,4) is blocked by STATIC_ORTHO_E_BLOCKED (> 2 cells).
        let p_no_t3 = eng
            .astar_search(n1, &[t3_src], &[t3_east], &[], w, 400)
            .expect("detour around KO_T3");
        assert!(p_no_t3.len() > 2);

        // With Tier-3 source: direct East step (4,4)->(5,4) is permitted (2 cells)!
        let ep_e = eng.next_tree_epoch();
        let mut bb_e = [LayerBbox::EMPTY; 256];
        eng.stamp_tree_cell(t3_east, ep_e, &mut bb_e[..nl]);
        let p_with_t3 = eng
            .astar_search_to_tree(
                n1,
                &[t3_src],
                &[t3_src as u32],
                ep_e,
                &bb_e[..nl],
                &[],
                w,
                clr,
                400,
                None,
            )
            .expect("Tier-3 source must permit orthogonal escape across STATIC_ORTHO_E_BLOCKED");
        assert_eq!(p_with_t3.len(), 2);

        // Even with Tier-3 source, non-Tier-3 target `t3_west` blocked ONLY by fixed_copper must be REFUSED!
        let ep_w = eng.next_tree_epoch();
        let mut bb_w = [LayerBbox::EMPTY; 256];
        eng.stamp_tree_cell(t3_west, ep_w, &mut bb_w[..nl]);
        let res_west = eng.astar_search_to_tree(
            n1,
            &[t3_src],
            &[t3_src as u32],
            ep_w,
            &bb_w[..nl],
            &[],
            w,
            clr,
            400,
            None,
        );
        assert!(
            matches!(res_west, Err(RouteError::RoutingFailed(_))),
            "fixed_copper-blocked non-Tier-3 target must be refused even from a Tier-3 source: {res_west:?}"
        );
    }
}
