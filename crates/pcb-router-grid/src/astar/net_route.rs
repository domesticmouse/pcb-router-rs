use pcb_core::{
    NetId, Nm, Pad, RouteError, RouteObserver, SeededComponent, build_net_components,
    prim_mst_order,
};

use crate::grid::{Cell, GridEngine, NetRoute, ResolvedPadEntry};

use super::LayerBbox;

/// Bundled per-net search parameters forwarded across component routing, A* search, and via
/// evaluation.
#[derive(Copy, Clone)]
pub(super) struct NetSearchContext<'a> {
    pub(super) net_id: NetId,
    pub(super) active_w: Nm,
    pub(super) active_clr: Nm,
    pub(super) active_via_d: Nm,
    pub(super) active_via_drill: Nm,
    pub(super) present_penalty: u32,
    pub(super) observer: Option<&'a dyn RouteObserver>,
}

/// Standard `O(C^2)` Prim's MST ordering of disconnected pad components via
/// [`pcb_core::prim_mst_order`], starting at `start_comp`.
pub(super) fn prim_mst_component_order(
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

impl<'a> GridEngine<'a> {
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
        let ctx = NetSearchContext {
            net_id,
            active_w: self.rule_halos[rule_idx].trace_width,
            active_clr: self.rule_halos[rule_idx].clearance,
            active_via_d: self.rule_halos[rule_idx].via_diameter,
            active_via_drill: self.rule_halos[rule_idx].via_drill,
            present_penalty,
            observer,
        };
        let res = self.route_net_components(ctx, rule_idx, &pad_indices, &pads, &components);
        self.antipad_grid.rollback_temp_vias();
        self.fixed_copper.end_net(self.geom, self.board, net_id);
        self.pad_obstacles.end_net(self.geom, self.board, net_id);
        res
    }

    #[inline]
    pub(super) fn stamp_tree_cell(&mut self, id: usize, epoch: u32, tree_bboxes: &mut [LayerBbox]) {
        if self.tree_gen[id] != epoch {
            self.tree_gen[id] = epoch;
            let c = self.geom.cell_of(id);
            tree_bboxes[c.l as usize].include(c.x, c.y);
        }
    }

    fn route_net_components(
        &mut self,
        ctx: NetSearchContext<'_>,
        rule_idx: usize,
        pad_indices: &[usize],
        pads: &[&Pad],
        components: &[SeededComponent],
    ) -> Result<NetRoute, RouteError> {
        let net_id = ctx.net_id;
        let active_w = ctx.active_w;
        let active_clr = ctx.active_clr;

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
                ctx,
                &comp_cells,
                &comp_tier3_u32,
                tree_epoch,
                &tree_bboxes[..nl_usize],
                &tier3_tree_cells,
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
                        &self.rule_halos[rule_idx].halo_via_drill,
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
}

/// Merge a new coaxial via at `(x, y)` spanning `span` into `vias` only where existing coaxial
/// spans overlap (`existing_lo <= merged_hi && merged_lo <= existing_hi`), cascading if the new
/// span bridges two previously disjoint spans. Returns `(merged_lo, merged_hi, already_stamped)`.
pub(super) fn merge_coaxial_via(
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
