use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashSet};

use pcb_core::distance::pad_to_pad_distance_nm;
use pcb_core::{DebugOverlay, Layer, NetId, Nm, Pad, Rect, RouteError, RoutingSolution};

use crate::grid::{Cell, GridEngine, NetRoute, net_bbox_perimeter};

/// Contact tolerance (10 nm) matching `pcb_drc::connectivity::CONTACT_EPS_NM` for
/// direct same-net pad-to-pad **Electrical Contact** (zero-track component grouping).
const CONTACT_EPS_NM: f64 = 10.0;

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
struct HeapItem {
    f: u32,
    g: u32,
    idx: usize,
    dir: u8, // 0..8 for planar direction, 8 for start/via
}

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

impl<'a> GridEngine<'a> {
    pub(crate) fn run(&mut self) -> Result<(RoutingSolution, u32, DebugOverlay), RouteError> {
        // Order nets by ascending bounding-box span (shorter nets first, longer nets adapt).
        let mut net_order: Vec<NetId> = self
            .board
            .nets
            .iter()
            .filter(|n| self.pad_obstacles.pad_indices(n.id).len() >= 2)
            .map(|n| n.id)
            .collect();
        net_order
            .sort_by_key(|&id| net_bbox_perimeter(self.board, self.pad_obstacles.pad_indices(id)));

        let mut routes: Vec<Option<NetRoute>> = vec![None; net_order.len()];
        let mut iterations = 0u32;

        for iter in 1..=self.cfg.max_iterations {
            iterations = iter;
            // Escalate present-congestion penalty each PathFinder iteration.
            let present_penalty: u32 = 400 + (iter - 1) * 350;
            let mut any_rerouted = false;

            for (ni, &net_id) in net_order.iter().enumerate() {
                let needs_route = match &routes[ni] {
                    None => true,
                    Some(existing) => self.has_conflict(existing),
                };
                if !needs_route {
                    continue;
                }
                any_rerouted = true;

                if let Some(old) = routes[ni].take() {
                    self.stamp_net(&old, -1);
                }

                let routed = self.route_net(net_id, present_penalty)?;
                self.stamp_net(&routed, 1);
                routes[ni] = Some(routed);
            }

            // Check convergence across all nets (cells and diagonal edges).
            let mut congested_cells = Vec::new();
            let mut congested_diag = Vec::new();
            for route in routes.iter().flatten() {
                for &idx in &route.track_cells {
                    if self.occ_track[idx] > 1 {
                        congested_cells.push(idx);
                    }
                }
                for &sq in &route.diag_slash_cells {
                    if self.occ_diag_slash[sq] > 1 {
                        congested_diag.push(sq);
                    }
                }
                for &sq in &route.diag_bslash_cells {
                    if self.occ_diag_bslash[sq] > 1 {
                        congested_diag.push(sq);
                    }
                }
                for &(vx, vy, l_lo, l_hi) in &route.vias {
                    for l in l_lo..=l_hi {
                        let id = self.idx(vx, vy, l);
                        if self.occ_via[id] > 1 {
                            congested_cells.push(id);
                        }
                    }
                }
            }

            if (congested_cells.is_empty() && congested_diag.is_empty()) || !any_rerouted {
                break;
            }

            let hist_inc = 250 + iter * 100;
            congested_cells.sort_unstable();
            congested_cells.dedup();
            for idx in congested_cells {
                self.history[idx] = self.history[idx].saturating_add(hist_inc);
            }
            congested_diag.sort_unstable();
            congested_diag.dedup();
            for sq in congested_diag {
                self.history_diag[sq] = self.history_diag[sq].saturating_add(hist_inc);
            }
        }

        // Convert grid routes into simplified continuous geometry (`Track` + `Via`).
        let mut solution = RoutingSolution::new();
        for route in routes.into_iter().flatten() {
            self.emit_net_geometry(&route, &mut solution);
        }

        let debug = if self.cfg.emit_debug_overlay {
            self.build_debug_overlay()
        } else {
            DebugOverlay::new()
        };

        Ok((solution, iterations, debug))
    }

    pub(crate) fn route_net(
        &mut self,
        net_id: NetId,
        present_penalty: u32,
    ) -> Result<NetRoute, RouteError> {
        let pads: Vec<&'a Pad> = self
            .pad_obstacles
            .pad_indices(net_id)
            .iter()
            .map(|&idx| &self.board.pads[idx])
            .collect();
        if pads.len() < 2 {
            return Ok(NetRoute {
                net_id,
                paths: Vec::new(),
                track_cells: Vec::new(),
                diag_slash_cells: Vec::new(),
                diag_bslash_cells: Vec::new(),
                vias: Vec::new(),
            });
        }

        // Pre-group directly touching same-net pads into initial connected components
        // using the exact same shared-layer + 10 nm contact rule as `pcb_drc::connectivity`.
        let components = group_touching_pads(&pads, &self.board.layers);
        if components.len() < 2 {
            return Ok(NetRoute {
                net_id,
                paths: Vec::new(),
                track_cells: Vec::new(),
                diag_slash_cells: Vec::new(),
                diag_bslash_cells: Vec::new(),
                vias: Vec::new(),
            });
        }

        let neckdown_track_mask = self
            .pad_obstacles
            .begin_net(self.geom, self.board, net_id)?;
        let res = self.route_net_components(
            net_id,
            &pads,
            &components,
            neckdown_track_mask.as_deref(),
            present_penalty,
        );
        self.pad_obstacles.end_net(self.geom, self.board, net_id);
        res
    }

    fn route_net_components(
        &mut self,
        net_id: NetId,
        pads: &[&Pad],
        components: &[Vec<usize>],
        track_override: Option<&[bool]>,
        present_penalty: u32,
    ) -> Result<NetRoute, RouteError> {
        // Build Prim's MST order of disconnected pad components so multi-pin nets connect cleanly.
        let mut connected = vec![false; components.len()];
        connected[0] = true;
        let mut order: Vec<usize> = vec![0];
        for _ in 1..components.len() {
            let mut best_d = f64::INFINITY;
            let mut best_j = 0;
            for (ci, comp_i) in components.iter().enumerate() {
                if !connected[ci] {
                    continue;
                }
                for (cj, comp_j) in components.iter().enumerate() {
                    if connected[cj] {
                        continue;
                    }
                    for &pi in comp_i {
                        for &pj in comp_j {
                            let d = pads[pi].position.distance_nm(pads[pj].position);
                            if d < best_d {
                                best_d = d;
                                best_j = cj;
                            }
                        }
                    }
                }
            }
            connected[best_j] = true;
            order.push(best_j);
        }

        // Seed tree with the entire starting component's grid cells across valid copper layers.
        let mut tree_cells: Vec<usize> = self.component_cells(pads, &components[order[0]]);
        let mut tree_set: HashSet<usize> = tree_cells.iter().copied().collect();
        let mut paths: Vec<Vec<Cell>> = Vec::new();
        let mut track_cells: Vec<usize> = Vec::new();
        let mut diag_slash_cells: Vec<usize> = Vec::new();
        let mut diag_bslash_cells: Vec<usize> = Vec::new();
        let mut vias: Vec<(u32, u32, u8, u8)> = Vec::new();

        for (step, &comp_idx) in order[1..].iter().enumerate() {
            let targets = self.component_cells(pads, &components[comp_idx]);
            let has_more_components = step + 2 < order.len();
            let path = self.astar_search(&tree_cells, &targets, track_override, present_penalty)?;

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

                    // Seed every track-unblocked spanned cell `(a.x, a.y, sl)` in
                    // `merged_lo..=merged_hi` into `tree_cells` so subsequent inner-layer pins
                    // can tap this via barrel at `g = 0` with zero extra vias.
                    for sl in merged_lo..=merged_hi {
                        let sidx = self.idx(a.x, a.y, sl);
                        if !self.is_static_track_blocked(sidx)
                            && !self.pad_obstacles.is_track_blocked(sidx, track_override)
                            && tree_set.insert(sidx)
                        {
                            tree_cells.push(sidx);
                        }
                    }

                    // Block adjacent cells within drill diameter on the newly covered layers in
                    // `merged_lo..=merged_hi` so subsequent components cannot place an
                    // overlapping-span drill hole while still allowing disjoint blind/buried vias.
                    if has_more_components {
                        self.pad_obstacles.stamp_temp_via_halo(
                            self.geom,
                            &self.halo_via_drill,
                            (a.x, a.y),
                            (merged_lo, merged_hi),
                            &already_stamped,
                        )?;
                    }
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
                if tree_set.insert(id) {
                    tree_cells.push(id);
                }
                track_cells.push(id);
            }
            for &id in &targets {
                if tree_set.insert(id) {
                    tree_cells.push(id);
                }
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

        Ok(NetRoute {
            net_id,
            paths,
            track_cells,
            diag_slash_cells,
            diag_bslash_cells,
            vias,
        })
    }

    fn component_cells(&self, pads: &[&Pad], component: &[usize]) -> Vec<usize> {
        let mut cells = Vec::new();
        for &pad_idx in component {
            cells.extend(self.pad_cells(pads[pad_idx]));
        }
        cells.sort_unstable();
        cells.dedup();
        cells
    }

    fn pad_cells(&self, pad: &Pad) -> Vec<usize> {
        let (gx, gy) = self.snap_point(pad.position);
        let mut cells = Vec::new();
        for l in 0..self.geom.nl {
            let lid = self.board.layers[l as usize].id;
            if pad.layers.contains(lid) {
                cells.push(self.idx(gx, gy, l));
            }
        }
        cells
    }

    fn astar_search(
        &mut self,
        sources: &[usize],
        targets: &[usize],
        track_override: Option<&[bool]>,
        present_penalty: u32,
    ) -> Result<Vec<Cell>, RouteError> {
        self.cur_gen = self.cur_gen.wrapping_add(1);
        if self.cur_gen == 0 {
            self.seen_gen.fill(0);
            self.cur_gen = 1;
        }
        let epoch = self.cur_gen;

        let target_coords: Vec<Cell> = targets.iter().map(|&id| self.cell_of(id)).collect();
        let heuristic = |c: Cell| -> u32 {
            let mut best = u32::MAX;
            for tc in &target_coords {
                let dx = c.x.abs_diff(tc.x);
                let dy = c.y.abs_diff(tc.y);
                let dmin = dx.min(dy);
                let dmax = dx.max(dy);
                let planar = dmin * self.cfg.diag_cost + (dmax - dmin) * self.cfg.ortho_cost;
                let layer_pen = if c.l == tc.l { 0 } else { self.cfg.via_cost };
                best = best.min(planar + layer_pen);
            }
            best
        };

        let mut heap = BinaryHeap::new();
        for &src in sources {
            if self.seen_gen[src] == epoch {
                continue;
            }
            self.seen_gen[src] = epoch;
            self.g_score[src] = 0;
            self.parent[src] = u32::MAX;
            let c = self.cell_of(src);
            heap.push(HeapItem {
                f: heuristic(c),
                g: 0,
                idx: src,
                dir: 8,
            });
        }

        while let Some(item) = heap.pop() {
            if item.g > self.g_score[item.idx] {
                continue;
            }
            if targets.contains(&item.idx) {
                // Reconstruct path from target back to source.
                let mut rev = Vec::new();
                let mut cur = item.idx as u32;
                while cur != u32::MAX {
                    let cur_usize = cur as usize;
                    rev.push(self.cell_of(cur_usize));
                    cur = self.parent[cur_usize];
                }
                rev.reverse();
                return Ok(rev);
            }

            let c = self.cell_of(item.idx);

            // 1. Planar octilinear moves on current layer `c.l`.
            for (dir_i, &(dx, dy)) in DIRS.iter().enumerate() {
                let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) else {
                    continue;
                };
                let nidx = self.idx(nx, ny, c.l);
                let is_target = targets.contains(&nidx);

                if !is_target
                    && (self.is_static_track_blocked(nidx)
                        || self.pad_obstacles.is_track_blocked(nidx, track_override))
                {
                    continue;
                }

                let is_diag = dx != 0 && dy != 0;
                let mut diag_sq = 0usize;
                let mut diag_is_slash = false;

                // Enforce exact static diagonal clearance (board substrate/cutouts & keepouts)
                // and keep the orthogonal side-cell (`s1`/`s2`) guard for foreign pads.
                if is_diag {
                    let sx = c.x.min(nx);
                    let sy = c.y.min(ny);
                    diag_sq = self.idx(sx, sy, c.l);
                    diag_is_slash = dx == dy;
                    if self.is_static_diag_blocked(diag_sq, diag_is_slash) {
                        continue;
                    }
                    let s1 = self.idx((c.x as i32 + dx) as u32, c.y, c.l);
                    let s2 = self.idx(c.x, (c.y as i32 + dy) as u32, c.l);
                    if self.pad_obstacles.is_track_blocked(s1, track_override)
                        || self.pad_obstacles.is_track_blocked(s2, track_override)
                    {
                        continue;
                    }
                }

                let mut step_cost = if is_diag {
                    self.cfg.diag_cost
                } else {
                    self.cfg.ortho_cost
                };

                // Bend penalty encourages clean, low-jog routes.
                if item.dir < 8 && item.dir != dir_i as u8 {
                    step_cost += self.cfg.bend_cost;
                }

                // Subtle preferred routing direction per layer (H on even, V on odd).
                let wrong_dir = (dx == 0 && dy != 0 && c.l.is_multiple_of(2))
                    || (dy == 0 && dx != 0 && !c.l.is_multiple_of(2));
                if wrong_dir {
                    step_cost += self.cfg.layer_bias_cost;
                }

                // PathFinder congestion cost (present overuse + accumulated history).
                let occ = self.occ_track[nidx] as u32;
                if occ > 0 {
                    step_cost = step_cost
                        .saturating_add(occ.saturating_mul(present_penalty))
                        .saturating_add(self.history[nidx]);
                } else if self.history[nidx] > 0 {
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
                    } else if self.history_diag[diag_sq] > 0 {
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
                    self.seen_gen[nidx] = epoch;
                    self.g_score[nidx] = ng;
                    self.parent[nidx] = item.idx as u32;
                    let nc = Cell {
                        x: nx,
                        y: ny,
                        l: c.l,
                    };
                    heap.push(HeapItem {
                        f: ng.saturating_add(heuristic(nc)),
                        g: ng,
                        idx: nidx,
                        dir: dir_i as u8,
                    });
                }
            }

            // 2. Layer transitions (vias) from `(c.x, c.y, c.l)` to another layer `next_l`.
            // Via legality (board edges, keepouts, THT drill barrels, `!allow_via_in_pad` SMD
            // zones, foreign pad clearances, and same-net `temp_via_stamps` drill halos) is
            // enforced uniformly by `evaluate_via_span` via `static_flags` + `pad_occ_via`.
            if self.geom.nl >= 2 {
                enum ViaMode {
                    Through(u32),
                    BlindBuried,
                }
                let via_mode = if self.board.rules.allow_blind_buried_vias {
                    Some(ViaMode::BlindBuried)
                } else {
                    self.evaluate_via_span(c.x, c.y, 0, self.geom.nl - 1, present_penalty)
                        .map(ViaMode::Through)
                };

                if let Some(via_mode) = via_mode {
                    for next_l in 0..self.geom.nl {
                        if next_l == c.l {
                            continue;
                        }
                        let via_congestion = match via_mode {
                            ViaMode::Through(cong) => cong,
                            ViaMode::BlindBuried => {
                                let lo = c.l.min(next_l);
                                let hi = c.l.max(next_l);
                                let Some(cong) =
                                    self.evaluate_via_span(c.x, c.y, lo, hi, present_penalty)
                                else {
                                    continue;
                                };
                                cong
                            }
                        };

                        let nidx = self.idx(c.x, c.y, next_l);
                        let ng = item
                            .g
                            .saturating_add(self.cfg.via_cost)
                            .saturating_add(via_congestion);
                        let prev_g = if self.seen_gen[nidx] == epoch {
                            self.g_score[nidx]
                        } else {
                            u32::MAX
                        };

                        if ng < prev_g {
                            self.seen_gen[nidx] = epoch;
                            self.g_score[nidx] = ng;
                            self.parent[nidx] = item.idx as u32;
                            let nc = Cell {
                                x: c.x,
                                y: c.y,
                                l: next_l,
                            };
                            heap.push(HeapItem {
                                f: ng.saturating_add(heuristic(nc)),
                                g: ng,
                                idx: nidx,
                                dir: 8,
                            });
                        }
                    }
                }
            }
        }

        Err(RouteError::RoutingFailed(format!(
            "A* found no path between {} source(s) and {} target(s)",
            sources.len(),
            targets.len()
        )))
    }

    /// Evaluate via legality (`static_flags` / `pad_occ_via`) and PathFinder congestion
    /// across layers `lo..=hi` at grid column `(x, y)`.
    /// Returns `None` if any spanned layer is blocked for vias.
    #[inline]
    fn evaluate_via_span(
        &self,
        x: u32,
        y: u32,
        lo: u8,
        hi: u8,
        present_penalty: u32,
    ) -> Option<u32> {
        let mut via_congestion = 0u32;
        for sl in lo..=hi {
            let sidx = self.idx(x, y, sl);
            if self.is_static_via_blocked(sidx) || self.pad_obstacles.is_via_blocked(sidx) {
                return None;
            }
            let occ = self.occ_via[sidx] as u32;
            if occ > 0 {
                via_congestion = via_congestion
                    .saturating_add(occ.saturating_mul(present_penalty))
                    .saturating_add(self.history[sidx]);
            }
        }
        Some(via_congestion)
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

/// Group same-net pads into connected components under the exact same direct-contact
/// predicate as `pcb_drc::connectivity`: shared valid copper layer + expanded AABB
/// intersection + `pad_to_pad_distance_nm(a, b) <= CONTACT_EPS_NM`.
fn group_touching_pads(pads: &[&Pad], layers: &[Layer]) -> Vec<Vec<usize>> {
    let n = pads.len();
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let bboxes: Vec<Rect> = pads.iter().map(|p| p.bbox().expand(eps)).collect();

    let mut parent: Vec<usize> = (0..n).collect();
    let find = |parent: &mut [usize], mut x: usize| -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };

    for i in 0..n {
        for j in (i + 1)..n {
            if bboxes[i].intersects(bboxes[j])
                && pads[i].layers.intersects(&pads[j].layers, layers)
                && pad_to_pad_distance_nm(pads[i], pads[j]) <= CONTACT_EPS_NM
            {
                let ra = find(&mut parent, i);
                let rb = find(&mut parent, j);
                if ra != rb {
                    parent[rb] = ra;
                }
            }
        }
    }

    let mut root_to_comp: Vec<(usize, Vec<usize>)> = Vec::new();
    for i in 0..n {
        let r = find(&mut parent, i);
        if let Some((_, members)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            members.push(i);
        } else {
            root_to_comp.push((r, vec![i]));
        }
    }
    root_to_comp
        .into_iter()
        .map(|(_, members)| members)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::GridConfig;
    use pcb_core::{Board, LayerId, LayerSet, PadShape, Point};

    #[test]
    fn via_legality_refuses_tht_disallowed_smd_foreign_pad_and_same_net_halo() {
        // Isolate a single source cell on L0 by blocking its 8 planar neighbors in
        // `static_track_blocked` so the ONLY possible A* transition to `(x, y, L1)` is an
        // in-place vertical via directly from `sources`.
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
        let track_override = engine_a
            .pad_obstacles
            .begin_net(engine_a.geom, &board_a, sig)
            .expect("begin_net");

        // Positive control: open cell at (16.0, 5.0) permits direct vertical via from `sources`.
        let (ox, oy) = engine_a.snap_point(Point::mm(16.0, 5.0));
        isolate_l0_cell(&mut engine_a, ox, oy);
        let ok_path = engine_a
            .astar_search(
                &[engine_a.idx(ox, oy, 0)],
                &[engine_a.idx(ox, oy, 1)],
                track_override.as_deref(),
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
                    &[engine_a.idx(tx, ty, 0)],
                    &[engine_a.idx(tx, ty, 1)],
                    track_override.as_deref(),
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
                    &[engine_a.idx(fx, fy, 0)],
                    &[engine_a.idx(fx, fy, 1)],
                    track_override.as_deref(),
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
                    &[engine_a.idx(hx, hy, 0)],
                    &[engine_a.idx(hx, hy, 1)],
                    track_override.as_deref(),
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
        let track_override_b = engine_b
            .pad_obstacles
            .begin_net(engine_b.geom, &board_b, sig2)
            .expect("begin_net");
        let (sx, sy) = engine_b.snap_point(Point::mm(7.0, 5.0));
        isolate_l0_cell(&mut engine_b, sx, sy);
        assert!(
            matches!(
                engine_b.astar_search(
                    &[engine_b.idx(sx, sy, 0)],
                    &[engine_b.idx(sx, sy, 1)],
                    track_override_b.as_deref(),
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
        // 1. Overlapping pad snaps deduplicate cleanly in `component_cells` and `astar_search`
        //    handles duplicate entries in `sources` / `targets` via its defensive `seen_gen` guard.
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
        let pads: Vec<&Pad> = engine
            .pad_obstacles
            .pad_indices(sig)
            .iter()
            .map(|&i| &board.pads[i])
            .collect();
        let comp0_cells = engine.component_cells(&pads, &[0, 1]);
        assert_eq!(
            comp0_cells.len(),
            1,
            "overlapping pad snaps must deduplicate to 1 cell, got: {comp0_cells:?}"
        );

        let src = comp0_cells[0];
        let (bx, by) = engine.snap_point(Point::mm(10.0, 5.0));
        let dst = engine.idx(bx, by, 0);
        let track_override = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, sig)
            .expect("begin_net");
        let path = engine
            .astar_search(
                &[src, src, src],
                &[dst, dst],
                track_override.as_deref(),
                400,
            )
            .expect("duplicate sources/targets must still route cleanly");
        engine.pad_obstacles.end_net(engine.geom, &board, sig);
        assert_eq!(path.first().copied(), Some(engine.cell_of(src)));
        assert_eq!(path.last().copied(), Some(engine.cell_of(dst)));
        assert_eq!(
            path.len(),
            (bx - engine.cell_of(src).x) as usize + 1,
            "expected direct horizontal shortest path"
        );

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
}
