use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_pad_distance_nm, point_to_segment_distance_nm, segment_to_copper_graphic_distance_nm,
    segment_to_keepout_distance_nm, segment_to_pad_distance_nm,
};
use pcb_core::{CONTACT_EPS_NM, NetId, Nm, Rect, SeededComponent, Segment};

use crate::grid::{Cell, GridEngine, ResolvedPadEntry};

use super::LayerBbox;

/// Bundled per-layer probe parameters for Tier-2 pad-entry scanning.
#[derive(Copy, Clone)]
struct Tier2ProbeParams {
    net_id: NetId,
    active_w: Nm,
    active_clr: Nm,
    candidate_w: Nm,
    edge_t: f64,
    pad_idx: usize,
    center: Cell,
    tier2_radius: i32,
    max_neck_f: f64,
}

impl<'a> GridEngine<'a> {
    /// Stamp unblocked grid cells contacting a component's fixed tracks, fixed vias, and
    /// legal drop-via cells inside its **Plane Trunks** into `tree_gen` / `tree_bboxes`.
    pub(super) fn stamp_component_seeded_targets(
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
        let active_via_d = self.board.effective_via_diameter(active_net);
        let active_via_drill = self.board.effective_via_drill(active_net);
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
                            !self.is_via_cell_blocked(
                                x,
                                y,
                                trunk_l,
                                id,
                                active_net,
                                active_via_d,
                                active_via_drill,
                                active_clr,
                            )
                        } else {
                            (0..nl).all(|sl| {
                                let sid = self.idx(x, y, sl);
                                !self.is_via_cell_blocked(
                                    x,
                                    y,
                                    sl,
                                    sid,
                                    active_net,
                                    active_via_d,
                                    active_via_drill,
                                    active_clr,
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

    pub(super) fn resolve_component_entries(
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
    pub(super) fn resolve_pad_entries_for_pad(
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

        let pad_center = pad.copper_center();
        let (gx, gy) = self.snap_point(pad_center);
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
                            Segment::new(pt, pad_center),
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
                Tier2ProbeParams {
                    net_id,
                    active_w,
                    active_clr,
                    candidate_w: active_w,
                    edge_t,
                    pad_idx,
                    center: Cell { x: gx, y: gy, l },
                    tier2_radius,
                    max_neck_f,
                },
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
                        Tier2ProbeParams {
                            net_id,
                            active_w,
                            active_clr,
                            candidate_w,
                            edge_t: cand_edge_t,
                            pad_idx,
                            center: Cell { x: gx, y: gy, l },
                            tier2_radius,
                            max_neck_f,
                        },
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
    fn collect_tier2_entries_on_layer(
        &self,
        params: Tier2ProbeParams,
        candidates: &mut Vec<(f64, usize)>,
        out: &mut Vec<ResolvedPadEntry>,
    ) {
        let Tier2ProbeParams {
            net_id,
            active_w,
            active_clr,
            candidate_w,
            edge_t,
            pad_idx,
            center,
            tier2_radius,
            max_neck_f,
        } = params;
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
                let d = pt.distance_nm(pad.copper_center());
                if d > max_neck_f {
                    continue;
                }
                let seg = Segment::new(pt, pad.copper_center());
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
    pub(super) fn is_segment_blocked_by_foreign_pad(
        &self,
        seg: Segment,
        l: u8,
        net_id: NetId,
        active_w: Nm,
        active_clr: Nm,
    ) -> bool {
        let active_half_t = active_w.half_f64();
        let min_hole_clr = self.board.rules.effective_min_hole_clearance().0.max(0) as f64;
        let lid = self.board.layers[l as usize].id;
        let pad_q = seg.bbox().expand_saturating(Nm(active_w
            .half_ceil()
            .0
            .saturating_add(active_clr.max(self.max_clr).0)
            .saturating_add(4)));
        if self.pad_trees[l as usize]
            .query_while(pad_q, |pi| {
                let other = &self.board.pads[pi as usize];
                if other.net == Some(net_id) {
                    return ControlFlow::Continue(());
                }
                let req_clr = self.board.effective_pad_clearance(other, Some(net_id)).0 as f64;
                if other.layers.contains(lid)
                    && segment_to_pad_distance_nm(seg, other) < active_half_t + req_clr
                {
                    return ControlFlow::Break(());
                }
                if let Some(drill_d) =
                    pcb_core::distance::segment_to_pad_drill_distance_nm(seg, other)
                    && drill_d < active_half_t + req_clr.max(min_hole_clr)
                {
                    return ControlFlow::Break(());
                }
                ControlFlow::Continue(())
            })
            .is_break()
        {
            return true;
        }

        let cg_tree = &self.pad_obstacles.copper_graphic_trees()[l as usize];
        if !cg_tree.is_empty() {
            let req_clr = self.board.effective_clearance(Some(net_id), None).0 as f64;
            let req = active_half_t + req_clr;
            if cg_tree
                .query_while(pad_q, |cgi| {
                    let cg = &self.board.copper_graphics[cgi as usize];
                    if segment_to_copper_graphic_distance_nm(seg, cg) < req {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break()
            {
                return true;
            }
        }

        false
    }

    /// Exact clearance check for a straight Tier-2 off-grid pad stub against board edges,
    /// `tracks`-blocking **Keepouts**, fixed copper, and foreign pads on layer `l`.
    pub(super) fn is_stub_clear(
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
}
