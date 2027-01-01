mod entries;
mod net_route;
mod search;
#[cfg(test)]
mod tests;

use std::cmp::Ordering;

use pcb_core::observe::{check_cancelled, emit_event, wants_events};
use pcb_core::time::ElapsedTimer;
use pcb_core::{
    DebugOverlay, NetId, Nm, Pad, Point, RouteError, RouteEvent, RouteObserver, RoutePhase,
    RoutingSolution, Track, Via, build_net_components, ordered_routable_nets, resolve_layer_index,
    resolve_via_span_indices,
};

use crate::grid::{GridEngine, GridGeom, NeckedStubCheck, NetRoute, StubSegment};

/// Base present-congestion penalty on PathFinder iteration 1.
const PRESENT_PENALTY_BASE: u32 = 400;
/// Linear present-congestion penalty step added per PathFinder iteration after iteration 1.
const PRESENT_PENALTY_STEP: u32 = 350;
/// Base history-congestion increment added per PathFinder iteration.
const HISTORY_INC_BASE: u32 = 250;
/// Linear history-congestion increment step multiplied by the 1-based iteration number.
const HISTORY_INC_STEP: u32 = 100;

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
            .then_with(|| other.dir.cmp(&self.dir))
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
fn history_increment(iter: u32) -> u32 {
    HISTORY_INC_BASE.saturating_add(iter.saturating_mul(HISTORY_INC_STEP))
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

/// Borrowed view of the occupancy grids required by [`GridEngine::collect_route_conflicts`].
#[derive(Copy, Clone)]
struct ConflictGridView<'a> {
    geom: GridGeom,
    occ_track: &'a [u16],
    occ_via: &'a [u16],
    occ_diag_slash: &'a [u16],
    occ_diag_bslash: &'a [u16],
}

impl<'a> GridEngine<'a> {
    #[inline]
    fn conflict_grid_view(&self) -> ConflictGridView<'_> {
        ConflictGridView {
            geom: self.geom,
            occ_track: &self.occ_track,
            occ_via: &self.occ_via,
            occ_diag_slash: &self.occ_diag_slash,
            occ_diag_bslash: &self.occ_diag_bslash,
        }
    }

    fn collect_route_conflicts(
        grid: ConflictGridView<'_>,
        route: &NetRoute,
        congested_cells: &mut Vec<u32>,
        congested_diag: &mut Vec<u32>,
    ) {
        let ConflictGridView {
            geom,
            occ_track,
            occ_via,
            occ_diag_slash,
            occ_diag_bslash,
        } = grid;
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

        // Order nets by ascending bounding-box half-perimeter (shorter nets first, longer nets
        // adapt), skipping any net listed in `RouteSeed::skip_nets`.
        let net_order: Vec<NetId> = ordered_routable_nets(self.board)
            .into_iter()
            .filter(|id| self.skip_nets.binary_search(id).is_err())
            .collect();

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
            let present_penalty: u32 = PRESENT_PENALTY_BASE
                .saturating_add((iter - 1).saturating_mul(PRESENT_PENALTY_STEP));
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
                        self.conflict_grid_view(),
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

            if self.congested_cells.is_empty() && self.congested_diag.is_empty() {
                converged = true;
                break;
            }
            if !any_rerouted {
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
}
