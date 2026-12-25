use std::cmp::Ordering;
use std::ops::ControlFlow;

use pcb_core::distance::{
    pad_to_pad_distance_nm, point_to_pad_distance_nm, segment_to_keepout_distance_nm,
    segment_to_pad_distance_nm,
};
use pcb_core::{DebugOverlay, Layer, NetId, Nm, Pad, Rect, RouteError, RoutingSolution, Segment};

use crate::grid::{Cell, GridEngine, NetRoute, ResolvedPadEntry, net_bbox_perimeter};

/// Contact tolerance (10 nm) matching `pcb_drc::connectivity::CONTACT_EPS_NM` for
/// direct same-net pad-to-pad **Electrical Contact** and contact-only stub emission.
pub(crate) const CONTACT_EPS_NM: f64 = 10.0;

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
        let planar = dmin * diag_cost + (dmax - dmin) * ortho_cost;
        let layer_pen = if c.l as usize == l_idx { 0 } else { via_cost };
        best = best.min(planar + layer_pen);
    }
    best
}

/// Standard `O(C^2)` Prim's MST ordering of disconnected pad components using incremental
/// `min_dist_to_tree` updates.
fn prim_mst_component_order(pads: &[&Pad], components: &[Vec<usize>]) -> Vec<usize> {
    let c = components.len();
    if c <= 1 {
        return (0..c).collect();
    }
    let comp_dist = |ci: usize, cj: usize| -> f64 {
        let mut best = f64::INFINITY;
        for &pi in &components[ci] {
            for &pj in &components[cj] {
                let d = pads[pi].position.distance_nm(pads[pj].position);
                if d < best {
                    best = d;
                }
            }
        }
        best
    };

    let mut in_tree = vec![false; c];
    let mut min_dist = vec![f64::INFINITY; c];
    in_tree[0] = true;
    let mut order = Vec::with_capacity(c);
    order.push(0);

    for (j, slot) in min_dist.iter_mut().enumerate().skip(1) {
        *slot = comp_dist(0, j);
    }

    for _ in 1..c {
        let mut best_j = 0usize;
        let mut best_d = f64::INFINITY;
        for j in 1..c {
            if !in_tree[j] && min_dist[j] < best_d {
                best_d = min_dist[j];
                best_j = j;
            }
        }
        in_tree[best_j] = true;
        order.push(best_j);
        for j in 1..c {
            if !in_tree[j] {
                let d = comp_dist(best_j, j);
                if d < min_dist[j] {
                    min_dist[j] = d;
                }
            }
        }
    }
    order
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
                let rule_idx = self.rule_index_for_net(net_id);
                let exceeds_base = self.exceeds_base_rule(rule_idx);
                if exceeds_base {
                    self.apply_annular_net_deltas(&routes, ni, rule_idx);
                }

                let needs_route = match &routes[ni] {
                    None => true,
                    Some(existing) => self.has_conflict(existing),
                };
                if !needs_route {
                    if exceeds_base {
                        self.rollback_annular_net_deltas();
                    }
                    continue;
                }
                any_rerouted = true;

                if let Some(old) = routes[ni].take() {
                    self.stamp_net(&old, -1);
                }

                let routed_res = self.route_net(net_id, present_penalty);
                if exceeds_base {
                    self.rollback_annular_net_deltas();
                }
                let routed = routed_res?;
                self.stamp_net(&routed, 1);
                routes[ni] = Some(routed);
            }

            // Check convergence across all nets (cells, stubs, and diagonal edges), temporarily
            // applying outer annular deltas for nets exceeding the base rule so all conflicts
            // are detected and escalate PathFinder history symmetrically.
            self.congested_cells.clear();
            self.congested_diag.clear();
            let geom = self.geom;
            for slot in 0..routes.len() {
                let Some(rule_idx) = routes[slot].as_ref().map(|r| r.rule_idx) else {
                    continue;
                };
                let exceeds_base = self.exceeds_base_rule(rule_idx);
                if exceeds_base {
                    self.apply_annular_net_deltas(&routes, slot, rule_idx);
                }
                if let Some(route) = &routes[slot] {
                    for &idx in &route.track_cells {
                        if self.occ_track[idx] > 1 {
                            self.congested_cells.push(idx as u32);
                        }
                    }
                    for &idx in &route.stub_check_cells {
                        if self.occ_track[idx] > 1 {
                            self.congested_cells.push(idx as u32);
                        }
                    }
                    for &sq in &route.diag_slash_cells {
                        if self.occ_diag_slash[sq] > 1 {
                            self.congested_diag.push(sq as u32);
                        }
                    }
                    for &sq in &route.diag_bslash_cells {
                        if self.occ_diag_bslash[sq] > 1 {
                            self.congested_diag.push(sq as u32);
                        }
                    }
                    for &(vx, vy, l_lo, l_hi) in &route.vias {
                        for l in l_lo..=l_hi {
                            let id = geom.idx(vx, vy, l);
                            if self.occ_via[id] > 1 {
                                self.congested_cells.push(id as u32);
                            }
                        }
                    }
                }
                if exceeds_base {
                    self.rollback_annular_net_deltas();
                }
            }

            if (self.congested_cells.is_empty() && self.congested_diag.is_empty()) || !any_rerouted
            {
                break;
            }

            let hist_inc = 250 + iter * 100;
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
        };
        let pad_indices: Vec<usize> = self.pad_obstacles.pad_indices(net_id).to_vec();
        let pads: Vec<&'a Pad> = pad_indices
            .iter()
            .map(|&idx| &self.board.pads[idx])
            .collect();
        if pads.len() < 2 {
            return Ok(empty_route());
        }

        // Pre-group directly touching same-net pads into initial connected components
        // using the exact same shared-layer + 10 nm contact rule as `pcb_drc::connectivity`.
        let components = group_touching_pads(&pads, &self.board.layers);
        if components.len() < 2 {
            return Ok(empty_route());
        }

        let neckdown_track_mask = self
            .pad_obstacles
            .begin_net(self.geom, self.board, net_id)?;
        let res = self.route_net_components(
            net_id,
            rule_idx,
            &pad_indices,
            &pads,
            &components,
            neckdown_track_mask.as_deref(),
            present_penalty,
        );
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

    #[allow(clippy::too_many_arguments)]
    fn route_net_components(
        &mut self,
        net_id: NetId,
        rule_idx: usize,
        pad_indices: &[usize],
        pads: &[&Pad],
        components: &[Vec<usize>],
        track_override: Option<&[bool]>,
        present_penalty: u32,
    ) -> Result<NetRoute, RouteError> {
        let active_w = self.rule_halos[rule_idx].trace_width;
        let active_clr = self.rule_halos[rule_idx].clearance;

        let order = prim_mst_component_order(pads, components);

        let tree_epoch = self.next_tree_epoch();
        let mut tree_bboxes = [LayerBbox::EMPTY; 256];
        let nl_usize = self.geom.nl as usize;
        let mut tier3_tree_cells: Vec<u32> = Vec::new();
        let mut pad_entries: Vec<ResolvedPadEntry> = Vec::new();

        // Stamp starting component's resolved entry cells into `tree_gen` and `tree_bboxes`.
        let (start_cells, start_tier3) = self.resolve_component_entries(
            net_id,
            active_w,
            active_clr,
            pad_indices,
            &components[order[0]],
            track_override,
            &mut pad_entries,
        );
        for &id in &start_cells {
            self.stamp_tree_cell(id, tree_epoch, &mut tree_bboxes[..nl_usize]);
        }
        for &t3 in &start_tier3 {
            tier3_tree_cells.push(t3 as u32);
        }

        let mut paths: Vec<Vec<Cell>> = Vec::new();
        let mut track_cells: Vec<usize> = Vec::new();
        let mut diag_slash_cells: Vec<usize> = Vec::new();
        let mut diag_bslash_cells: Vec<usize> = Vec::new();
        let mut vias: Vec<(u32, u32, u8, u8)> = Vec::new();

        for (step, &comp_idx) in order[1..].iter().enumerate() {
            let (comp_cells, comp_tier3) = self.resolve_component_entries(
                net_id,
                active_w,
                active_clr,
                pad_indices,
                &components[comp_idx],
                track_override,
                &mut pad_entries,
            );
            let has_more_components = step + 2 < order.len();
            // Reversed A*: seed heap only with `comp_cells` (~1–12 cells) and stop in `O(1)`
            // upon hitting any cell stamped in `tree_gen == tree_epoch`.
            let path = self.astar_search_to_tree(
                &comp_cells,
                tree_epoch,
                &tree_bboxes[..nl_usize],
                &tier3_tree_cells,
                active_w,
                track_override,
                present_penalty,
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
                            && !self.pad_obstacles.is_track_blocked(sidx, track_override)
                        {
                            self.stamp_tree_cell(sidx, tree_epoch, &mut tree_bboxes[..nl_usize]);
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
                self.stamp_tree_cell(id, tree_epoch, &mut tree_bboxes[..nl_usize]);
                track_cells.push(id);
            }
            for &id in &comp_cells {
                self.stamp_tree_cell(id, tree_epoch, &mut tree_bboxes[..nl_usize]);
            }
            for &t3 in &comp_tier3 {
                let t3_u32 = t3 as u32;
                if !tier3_tree_cells.contains(&t3_u32) {
                    tier3_tree_cells.push(t3_u32);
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

        let (stub_segments, stub_check_cells) =
            self.compute_contact_only_stubs(net_id, active_w, &paths, &vias, &pad_entries);

        Ok(NetRoute {
            net_id,
            rule_idx,
            paths,
            track_cells,
            diag_slash_cells,
            diag_bslash_cells,
            vias,
            stub_segments,
            stub_check_cells,
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn resolve_component_entries(
        &self,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
        pad_indices: &[usize],
        component: &[usize],
        track_override: Option<&[bool]>,
        all_entries: &mut Vec<ResolvedPadEntry>,
    ) -> (Vec<usize>, Vec<usize>) {
        let start = all_entries.len();
        for &local_idx in component {
            let pad_idx = pad_indices[local_idx];
            self.resolve_pad_entries_for_pad(
                net_id,
                active_w,
                active_clr,
                pad_idx,
                track_override,
                all_entries,
            );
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

    /// Three-tier legal pad entry resolver for a single pad:
    /// 1. **Tier 1:** Unblocked grid cells directly achieving **Electrical Contact** with the pad
    ///    copper (preferring cells strictly on/inside the pad copper before track-endcap reach).
    /// 2. **Tier 2 (only if Tier 1 is empty on that layer):** Nearest clear unblocked grid cells
    ///    within 2 grid pitches whose straight stub `pt -> pad.position` passes exact clearance
    ///    checks against board edges, `tracks`-blocking **Keepouts**, and foreign pads.
    /// 3. **Tier 3 (only if Tiers 1 & 2 are empty across all layers of the pad):** Nearest snapped
    ///    cell `(gx, gy, l)` marked `is_tier3 = true` to preserve routability on pinched or
    ///    overhanging pads (ADR-0001).
    fn resolve_pad_entries_for_pad(
        &self,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
        pad_idx: usize,
        track_override: Option<&[bool]>,
        out: &mut Vec<ResolvedPadEntry>,
    ) {
        let pad = &self.board.pads[pad_idx];
        let active_half_t = active_w.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + active_half_t;
        let pitch_f = self.geom.pitch as f64;
        let (gx, gy) = self.snap_point(pad.position);
        let (t1_x0, t1_x1, t1_y0, t1_y1) = self.geom.bbox_cell_range(pad.bbox(), active_half_t);

        let start_len = out.len();
        let mut tier1_endcap_entries: Vec<ResolvedPadEntry> = Vec::new();
        let mut tier2_candidates: Vec<(f64, usize)> = Vec::new();

        for l in 0..self.geom.nl {
            let lid = self.board.layers[l as usize].id;
            if !pad.layers.contains(lid) {
                continue;
            }
            let layer_start = out.len();
            tier1_endcap_entries.clear();

            for y in t1_y0..=t1_y1 {
                for x in t1_x0..=t1_x1 {
                    let cell_idx = self.idx(x, y, l);
                    if self.is_track_cell_statically_blocked(x, y, l, cell_idx, active_w)
                        || self
                            .pad_obstacles
                            .is_track_blocked(cell_idx, track_override)
                    {
                        continue;
                    }
                    let pt = self.cell_point(x, y);
                    let d = point_to_pad_distance_nm(pt, pad);
                    if d <= CONTACT_EPS_NM {
                        out.push(ResolvedPadEntry {
                            pad_idx,
                            cell_idx,
                            is_tier1a: true,
                            is_tier3: false,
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
                            is_tier1a: false,
                            is_tier3: false,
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

            // Tier 2: unblocked grid cells within 2 grid pitches with verified clear straight
            // stub, restricted to the nearest clear ring (`<= min_dist + 0.5 * pitch`) so A*
            // never picks a far 2-pitch corner when a shorter legal stub exists.
            tier2_candidates.clear();
            let mut min_dist = f64::INFINITY;
            for dy in -2..=2 {
                for dx in -2..=2 {
                    let Some((nx, ny)) = self.offset_xy(gx, gy, dx, dy) else {
                        continue;
                    };
                    let cell_idx = self.idx(nx, ny, l);
                    if self.is_track_cell_statically_blocked(nx, ny, l, cell_idx, active_w)
                        || self
                            .pad_obstacles
                            .is_track_blocked(cell_idx, track_override)
                    {
                        continue;
                    }
                    let pt = self.cell_point(nx, ny);
                    let seg = Segment::new(pt, pad.position);
                    if self.is_stub_clear(seg, l, net_id, active_w, active_clr, edge_t) {
                        let d = pt.distance_nm(pad.position);
                        min_dist = min_dist.min(d);
                        tier2_candidates.push((d, cell_idx));
                    }
                }
            }
            let dist_cutoff = min_dist + 0.5 * pitch_f;
            for &(d, cell_idx) in &tier2_candidates {
                if d <= dist_cutoff {
                    out.push(ResolvedPadEntry {
                        pad_idx,
                        cell_idx,
                        is_tier1a: false,
                        is_tier3: false,
                    });
                }
            }
        }

        // Tier 3 fallback only when no layer had any legal Tier-1 or Tier-2 entry.
        if out.len() == start_len {
            for l in 0..self.geom.nl {
                let lid = self.board.layers[l as usize].id;
                if pad.layers.contains(lid) {
                    out.push(ResolvedPadEntry {
                        pad_idx,
                        cell_idx: self.idx(gx, gy, l),
                        is_tier1a: false,
                        is_tier3: true,
                    });
                }
            }
        }
    }

    /// Exact clearance check for a straight Tier-2 off-grid pad stub against board edges,
    /// `tracks`-blocking **Keepouts**, and foreign pads on layer `l`.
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
        let ko_q = seg.bbox().expand(Nm(active_w.half().0 + 4));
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
        let pad_q = seg
            .bbox()
            .expand(Nm(active_w.half().0 + active_clr.max(self.max_clr).0 + 4));
        !self.pad_trees[l as usize]
            .query_while(pad_q, |pi| {
                let other = &self.board.pads[pi as usize];
                if other.net == Some(net_id) {
                    return ControlFlow::Continue(());
                }
                let req_clr = self.board.effective_clearance(Some(net_id), other.net).0 as f64;
                if segment_to_pad_distance_nm(seg, other) < active_half_t + req_clr {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    #[allow(clippy::too_many_arguments)]
    fn astar_search_to_tree(
        &mut self,
        sources: &[usize],
        tree_epoch: u32,
        tree_bboxes: &[LayerBbox],
        tier3_tree_cells: &[u32],
        active_w: Nm,
        track_override: Option<&[bool]>,
        present_penalty: u32,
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
            } else if self.history[src] > 0 {
                self.history[src] / 4
            } else {
                0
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
            #[cfg(test)]
            {
                self.total_astar_heap_seeds += 1;
            }
        }

        while let Some(item) = self.heap.pop() {
            let item_idx = item.idx as usize;
            if item.g > self.g_score[item_idx] {
                continue;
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

            // 1. Planar octilinear moves on current layer `c.l`.
            for (dir_i, &(dx, dy)) in DIRS.iter().enumerate() {
                let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) else {
                    continue;
                };
                let nidx = self.idx(nx, ny, c.l);

                let blocked = self.is_track_cell_statically_blocked(nx, ny, c.l, nidx, active_w)
                    || self.pad_obstacles.is_track_blocked(nidx, track_override);
                if blocked
                    && !(self.tree_gen[nidx] == tree_epoch
                        && !tier3_tree_cells.is_empty()
                        && tier3_tree_cells.contains(&(nidx as u32)))
                {
                    continue;
                }

                let is_diag = dx != 0 && dy != 0;
                let mut diag_sq = 0usize;
                let mut diag_is_slash = false;

                // Enforce exact per-net static diagonal clearance (board substrate/cutouts &
                // keepouts) and keep the orthogonal side-cell (`s1`/`s2`) guard for foreign pads.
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
                    let s1 = self.idx((c.x as i32 + dx) as u32, c.y, c.l);
                    let s2 = self.idx(c.x, (c.y as i32 + dy) as u32, c.l);
                    if self.pad_obstacles.is_track_blocked(s1, track_override)
                        || self.pad_obstacles.is_track_blocked(s2, track_override)
                    {
                        continue;
                    }
                }

                let mut step_cost = if is_diag { diag_cost } else { ortho_cost };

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
                    self.parent[nidx] = item.idx;
                    let nc = Cell {
                        x: nx,
                        y: ny,
                        l: c.l,
                    };
                    let h = octile_dist_to_tree(nc, tree_bboxes, ortho_cost, diag_cost, via_cost);
                    self.heap.push(HeapItem {
                        f: ng.saturating_add(h),
                        g: ng,
                        idx: nidx as u32,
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
        sources: &[usize],
        targets: &[usize],
        tier3_targets: &[usize],
        active_w: Nm,
        track_override: Option<&[bool]>,
        present_penalty: u32,
    ) -> Result<Vec<Cell>, RouteError> {
        let tree_epoch = self.next_tree_epoch();
        let mut tree_bboxes = [LayerBbox::EMPTY; 256];
        let nl_usize = self.geom.nl as usize;
        for &t in targets {
            self.stamp_tree_cell(t, tree_epoch, &mut tree_bboxes[..nl_usize]);
        }
        let tier3_u32: Vec<u32> = tier3_targets.iter().map(|&id| id as u32).collect();
        self.astar_search_to_tree(
            sources,
            tree_epoch,
            &tree_bboxes[..nl_usize],
            &tier3_u32,
            active_w,
            track_override,
            present_penalty,
        )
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
        let track_override = engine_a
            .pad_obstacles
            .begin_net(engine_a.geom, &board_a, sig)
            .expect("begin_net");

        let base_w = board_a.rules.trace_width;

        // Positive control: open cell at (16.0, 5.0) permits direct vertical via from `sources`.
        let (ox, oy) = engine_a.snap_point(Point::mm(16.0, 5.0));
        isolate_l0_cell(&mut engine_a, ox, oy);
        let ok_path = engine_a
            .astar_search(
                &[engine_a.idx(ox, oy, 0)],
                &[engine_a.idx(ox, oy, 1)],
                &[],
                base_w,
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
                    &[],
                    base_w,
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
                    &[],
                    base_w,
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
                    &[],
                    base_w,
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
                    &[],
                    board_b.rules.trace_width,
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
        let track_override = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, sig)
            .expect("begin_net");
        let mut all_entries = Vec::new();
        let (comp0_cells, comp0_tier3) = engine.resolve_component_entries(
            sig,
            board.rules.trace_width,
            board.rules.clearance,
            &pad_indices,
            &[0, 1],
            track_override.as_deref(),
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
                &[src, src, src],
                &[dst, dst],
                &[],
                board.rules.trace_width,
                track_override.as_deref(),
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
                engine.astar_search(
                    &[src],
                    &[dst],
                    &[],
                    board.rules.trace_width,
                    track_override.as_deref(),
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "non-Tier-3 blocked target must NOT bypass static obstacles"
        );
        let tier3_path = engine
            .astar_search(
                &[src],
                &[dst],
                &[dst],
                board.rules.trace_width,
                track_override.as_deref(),
                400,
            )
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

        let route = engine.route_net(gnd, 400).expect("100-pin net must route");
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
                &[overlap_cell],
                tree_epoch,
                &bboxes[..nl],
                &[],
                board.rules.trace_width,
                None,
                400,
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
        let track_override = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, gnd)
            .expect("begin_net");
        let path = engine
            .astar_search_to_tree(
                &[start],
                wrapped,
                &wrap_bboxes[..nl],
                &[],
                board.rules.trace_width,
                track_override.as_deref(),
                400,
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
        let track_override = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, gnd)
            .expect("begin_net");
        let steered = engine
            .astar_search_to_tree(
                &[c_near, c_free],
                wrapped,
                &wrap_bboxes[..nl],
                &[],
                board.rules.trace_width,
                track_override.as_deref(),
                400,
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
}
