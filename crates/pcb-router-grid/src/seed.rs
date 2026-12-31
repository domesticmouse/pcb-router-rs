use std::ops::ControlFlow;

use pcb_core::distance::{point_to_segment_distance_nm, segment_to_segment_distance_nm};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{
    Board, IndexedTrack, IndexedVia, NetId, Nm, Point, Rect, RouteError, Segment, Track, Via,
    resolve_layer_index, resolve_via_span_indices,
};

use crate::grid::{
    FIXED_EDGE_NEARBY, GridGeom, STATIC_VIA_BLOCKED, can_expand_any_clearance,
    can_shrink_track_clearance, edge_nearby_reach_nm,
};

/// Reference-counted obstacle grid and per-layer BVH index for fixed copper (`locked_tracks`,
/// `locked_vias`, and non-ripupable `existing_tracks`/`existing_vias`) supporting per-net
/// unstamping, positive outer-ring overrides, and monotonicity-filtered lazy exact BVH queries.
///
/// Allocates `0` bytes when there are no fixed tracks or vias (zero overhead on un-seeded boards).
pub(crate) struct FixedCopperObstacles {
    pub(crate) tracks: Vec<IndexedTrack>,
    pub(crate) vias: Vec<IndexedVia>,
    track_trees: Vec<AabbTree>,
    via_trees: Vec<AabbTree>,
    max_fixed_clr: Nm,
    occ_track: Vec<u16>,
    occ_via: Vec<u16>,
    temp_track: Vec<u32>,
    temp_via: Vec<u32>,
}

impl FixedCopperObstacles {
    pub(crate) fn new(
        geom: GridGeom,
        board: &Board,
        raw_tracks: Vec<Track>,
        raw_vias: Vec<Via>,
    ) -> Result<Self, RouteError> {
        let mut tracks = Vec::with_capacity(raw_tracks.len());
        for track in raw_tracks {
            let layer_idx = resolve_layer_index(board, track.layer)?;
            tracks.push(IndexedTrack { track, layer_idx });
        }
        let mut vias = Vec::with_capacity(raw_vias.len());
        for via in raw_vias {
            let (lo, hi) = resolve_via_span_indices(board, &via)?;
            vias.push(IndexedVia { via, lo, hi });
        }

        if tracks.is_empty() && vias.is_empty() {
            return Ok(Self {
                tracks,
                vias,
                track_trees: Vec::new(),
                via_trees: Vec::new(),
                max_fixed_clr: board.rules.clearance,
                occ_track: Vec::new(),
                occ_via: Vec::new(),
                temp_track: Vec::new(),
                temp_via: Vec::new(),
            });
        }

        let nl = geom.nl as usize;
        let mut track_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl];
        let mut via_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl];
        let mut max_fixed_clr = board.rules.clearance;
        for (i, it) in tracks.iter().enumerate() {
            max_fixed_clr = max_fixed_clr.max(board.effective_clearance(Some(it.track.net), None));
            let bbox = it
                .track
                .segment()
                .bbox()
                .expand_saturating(it.track.width.half_ceil());
            track_entries_by_layer[it.layer_idx as usize].push(AabbEntry {
                bbox,
                index: i as u32,
            });
        }
        for (i, iv) in vias.iter().enumerate() {
            max_fixed_clr = max_fixed_clr.max(board.effective_clearance(Some(iv.via.net), None));
            let bbox = Rect::new(iv.via.position, iv.via.position)
                .expand_saturating(iv.via.diameter.half_ceil());
            let entry = AabbEntry {
                bbox,
                index: i as u32,
            };
            for layer_entries in &mut via_entries_by_layer[iv.lo as usize..=iv.hi as usize] {
                layer_entries.push(entry);
            }
        }
        let min_hole_clr = board.rules.effective_min_hole_clearance();
        let min_hole_to_hole = board.rules.effective_min_hole_to_hole();
        max_fixed_clr = max_fixed_clr.max(min_hole_clr).max(min_hole_to_hole);
        let track_trees: Vec<AabbTree> = track_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();
        let via_trees: Vec<AabbTree> = via_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();

        let total = geom.total_cells();
        let mut obs = Self {
            tracks,
            vias,
            track_trees,
            via_trees,
            max_fixed_clr,
            occ_track: vec![0; total],
            occ_via: vec![0; total],
            temp_track: Vec::new(),
            temp_via: Vec::new(),
        };

        let base_w = board.rules.trace_width;
        let base_v = board.rules.via_diameter;
        let base_v_drill = board.rules.via_drill;
        for i in 0..obs.tracks.len() {
            let t_net = obs.tracks[i].track.net;
            let clr = board.effective_clearance(Some(t_net), None);
            let seg = obs.tracks[i].track.segment();
            let hw = obs.tracks[i].track.width.half_f64();
            let l = obs.tracks[i].layer_idx;
            obs.stamp_track_feature(
                geom,
                seg,
                hw,
                l,
                base_w,
                base_v,
                base_v_drill,
                clr,
                min_hole_clr,
                true,
            );
        }
        for i in 0..obs.vias.len() {
            let v_net = obs.vias[i].via.net;
            let clr = board.effective_clearance(Some(v_net), None);
            let pos = obs.vias[i].via.position;
            let hv = obs.vias[i].via.diameter.half_f64();
            let hv_drill = obs.vias[i].via.drill.half_f64();
            let lo = obs.vias[i].lo;
            let hi = obs.vias[i].hi;
            obs.stamp_via_feature(
                geom,
                pos,
                hv,
                hv_drill,
                lo,
                hi,
                base_w,
                base_v,
                base_v_drill,
                clr,
                min_hole_clr,
                true,
            );
        }

        Ok(obs)
    }

    #[inline]
    pub(crate) fn is_empty(&self) -> bool {
        self.occ_track.is_empty()
    }

    /// Permanently block candidate vias overlapping any fixed via's drill barrel across `lo..=hi`
    /// (applies to ALL nets, including same-net, matching THT drill overlap rules).
    pub(crate) fn stamp_drill_overlap_static_flags(
        &self,
        geom: GridGeom,
        board: &Board,
        static_flags: &mut [u8],
    ) {
        if self.vias.is_empty() {
            return;
        }
        let half_via_drill = board.rules.via_drill.half_f64();
        let min_hole_to_hole = board.rules.effective_min_hole_to_hole().0.max(0) as f64;
        for iv in &self.vias {
            let block_dist = half_via_drill + iv.via.drill.half_f64() + min_hole_to_hole + 1.0;
            let (x0, x1, y0, y1) =
                geom.bbox_cell_range(Rect::new(iv.via.position, iv.via.position), block_dist);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    if geom.cell_point(x, y).distance_nm(iv.via.position) < block_dist {
                        for l in iv.lo..=iv.hi {
                            static_flags[geom.idx(x, y, l)] |= STATIC_VIA_BLOCKED;
                        }
                    }
                }
            }
        }
    }

    /// Stamp [`FIXED_EDGE_NEARBY`] on every cell within `(max_trace_w / 2 + max_clr) + ceil(pitch / sqrt(2))`
    /// of any fixed track or via copper edge, gating lazy exact BVH edge checks in A*.
    pub(crate) fn stamp_edge_nearby_static_flags(
        &self,
        geom: GridGeom,
        max_trace_w: Nm,
        max_clr: Nm,
        static_flags: &mut [u8],
    ) {
        if self.is_empty() {
            return;
        }
        let edge_reach = edge_nearby_reach_nm(max_trace_w, max_clr, geom.pitch);
        for it in &self.tracks {
            let seg = it.track.segment();
            let reach = it.track.width.half_f64() + edge_reach;
            let (x0, x1, y0, y1) = geom.bbox_cell_range(seg.bbox(), reach);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    if point_to_segment_distance_nm(geom.cell_point(x, y), seg) < reach {
                        static_flags[geom.idx(x, y, it.layer_idx)] |= FIXED_EDGE_NEARBY;
                    }
                }
            }
        }
        for iv in &self.vias {
            let pos = iv.via.position;
            let reach = iv.via.diameter.half_f64() + edge_reach;
            let (x0, x1, y0, y1) = geom.bbox_cell_range(Rect::new(pos, pos), reach);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    if geom.cell_point(x, y).distance_nm(pos) < reach {
                        for l in iv.lo..=iv.hi {
                            static_flags[geom.idx(x, y, l)] |= FIXED_EDGE_NEARBY;
                        }
                    }
                }
            }
        }
    }

    /// Monotonicity-filtered track blocking check against foreign fixed copper (`0 B/cell` transient).
    #[inline]
    pub(crate) fn is_track_blocked(
        &self,
        geom: GridGeom,
        board: &Board,
        idx: usize,
        active_net: NetId,
        active_w: Nm,
        active_clr: Nm,
    ) -> bool {
        if self.is_empty() || self.occ_track[idx] == 0 {
            return false;
        }
        if !can_shrink_track_clearance(
            active_w,
            active_clr,
            board.rules.trace_width,
            board.rules.clearance,
        ) {
            return true;
        }
        self.is_point_blocked_by_fixed(geom, board, idx, active_net, active_w, None, active_clr)
    }

    /// Check whether a candidate via with `active_via_drill` at `(pt, l)` would overlap any
    /// fixed via's drill barrel on layer `l` (same-net or foreign).
    pub(crate) fn has_drill_overlap(&self, pt: Point, l: u8, active_via_drill: Nm) -> bool {
        if self.vias.is_empty() {
            return false;
        }
        let half_via_drill = active_via_drill.half_f64();
        let q = Rect::new(pt, pt)
            .expand_saturating(Nm(active_via_drill.half_ceil().0.saturating_add(4)));
        self.via_trees[l as usize]
            .query_while(q, |vi| {
                let iv = &self.vias[vi as usize];
                if pt.distance_nm(iv.via.position) < half_via_drill + iv.via.drill.half_f64() + 1.0
                {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// Monotonicity-filtered via blocking check against foreign fixed copper (`0 B/cell` transient).
    #[inline]
    pub(crate) fn is_via_blocked(
        &self,
        geom: GridGeom,
        board: &Board,
        idx: usize,
        active_net: NetId,
        active_via_d: Nm,
        active_clr: Nm,
    ) -> bool {
        if self.is_empty() || self.occ_via[idx] == 0 {
            return false;
        }
        let active_via_drill = board.effective_via_drill(active_net);
        if active_clr >= board.rules.clearance
            && active_via_d >= board.rules.via_diameter
            && active_via_drill >= board.rules.via_drill
        {
            return true;
        }
        self.is_point_blocked_by_fixed(
            geom,
            board,
            idx,
            active_net,
            active_via_d,
            Some(active_via_drill),
            active_clr,
        )
    }

    #[expect(clippy::too_many_arguments)]
    fn is_point_blocked_by_fixed(
        &self,
        geom: GridGeom,
        board: &Board,
        idx: usize,
        active_net: NetId,
        probe_w: Nm,
        probe_drill: Option<Nm>,
        active_clr: Nm,
    ) -> bool {
        let c = geom.cell_of(idx);
        let pt = geom.cell_point(c.x, c.y);
        let half_p = probe_w.half_f64();
        let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
        let query_clr = active_clr.max(self.max_fixed_clr);
        let q = Rect::new(pt, pt).expand_saturating(Nm(probe_w
            .half_ceil()
            .0
            .saturating_add(query_clr.0)
            .saturating_add(4)));
        let l = c.l as usize;
        if self.track_trees[l]
            .query_while(q, |ti| {
                let it = &self.tracks[ti as usize];
                if it.track.net == active_net {
                    return ControlFlow::Continue(());
                }
                let tr_hw = it.track.width.half_f64();
                let req = half_p
                    + tr_hw
                    + board
                        .effective_clearance(Some(active_net), Some(it.track.net))
                        .0 as f64;
                let hole_req =
                    probe_drill.map_or(0.0, |p_drill| p_drill.half_f64() + tr_hw + min_hole_clr);
                if point_to_segment_distance_nm(pt, it.track.segment()) < req.max(hole_req) {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return true;
        }
        self.via_trees[l]
            .query_while(q, |vi| {
                let iv = &self.vias[vi as usize];
                if iv.via.net == active_net {
                    return ControlFlow::Continue(());
                }
                let req = half_p
                    + iv.via.diameter.half_f64()
                    + board
                        .effective_clearance(Some(active_net), Some(iv.via.net))
                        .0 as f64;
                let r1 = half_p + iv.via.drill.half_f64() + min_hole_clr;
                let r2 = probe_drill.map_or(0.0, |d| {
                    d.half_f64() + iv.via.diameter.half_f64() + min_hole_clr
                });
                let hole_req = r1.max(r2);
                if pt.distance_nm(iv.via.position) < req.max(hole_req) {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// `O(log |fixed|)` BVH-accelerated exact clearance check for an A* planar edge or Tier-2
    /// off-grid pad stub against foreign fixed tracks and vias on `layer_idx`.
    pub(crate) fn is_stub_clear_of_fixed(
        &self,
        seg: Segment,
        layer_idx: u8,
        net_id: NetId,
        active_w: Nm,
        board: &Board,
    ) -> bool {
        if self.is_empty() {
            return true;
        }
        let half_t = active_w.half_f64();
        let query_clr = board
            .effective_clearance(Some(net_id), None)
            .max(self.max_fixed_clr);
        let q = seg.bbox().expand_saturating(Nm(active_w
            .half_ceil()
            .0
            .saturating_add(query_clr.0)
            .saturating_add(4)));
        let l = layer_idx as usize;
        if self.track_trees[l]
            .query_while(q, |ti| {
                let it = &self.tracks[ti as usize];
                if it.track.net == net_id {
                    return ControlFlow::Continue(());
                }
                let req = half_t
                    + it.track.width.half_f64()
                    + board
                        .effective_clearance(Some(net_id), Some(it.track.net))
                        .0 as f64;
                if segment_to_segment_distance_nm(seg, it.track.segment()) < req {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }
        !self.via_trees[l]
            .query_while(q, |vi| {
                let iv = &self.vias[vi as usize];
                if iv.via.net == net_id {
                    return ControlFlow::Continue(());
                }
                let req = half_t
                    + iv.via.diameter.half_f64()
                    + board.effective_clearance(Some(net_id), Some(iv.via.net)).0 as f64;
                let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
                let hole_req = half_t + iv.via.drill.half_f64() + min_hole_clr;
                if point_to_segment_distance_nm(iv.via.position, seg) < req.max(hole_req) {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// Unstamp `net_id`'s own fixed copper and apply any positive outer annular rings
    /// (`req > base_req`). Narrower / tighter-clearance shrinking is handled lazily via BVH.
    pub(crate) fn begin_net(&mut self, geom: GridGeom, board: &Board, net_id: NetId) {
        if self.is_empty() {
            return;
        }
        debug_assert!(self.temp_track.is_empty());
        debug_assert!(self.temp_via.is_empty());

        let base_w = board.rules.trace_width;
        let base_v = board.rules.via_diameter;
        let base_v_drill = board.rules.via_drill;
        let base_clr = board.rules.clearance;
        let min_hole_clr = board.rules.effective_min_hole_clearance();
        let hole_c = min_hole_clr.0.max(0) as f64;

        // 1. Unstamp active net's own fixed tracks and vias (at default-anchored clearance).
        for i in 0..self.tracks.len() {
            if self.tracks[i].track.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let seg = self.tracks[i].track.segment();
                let hw = self.tracks[i].track.width.half_f64();
                let l = self.tracks[i].layer_idx;
                self.stamp_track_feature(
                    geom,
                    seg,
                    hw,
                    l,
                    base_w,
                    base_v,
                    base_v_drill,
                    clr,
                    min_hole_clr,
                    false,
                );
            }
        }
        for i in 0..self.vias.len() {
            if self.vias[i].via.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let pos = self.vias[i].via.position;
                let hv = self.vias[i].via.diameter.half_f64();
                let hv_drill = self.vias[i].via.drill.half_f64();
                let lo = self.vias[i].lo;
                let hi = self.vias[i].hi;
                self.stamp_via_feature(
                    geom,
                    pos,
                    hv,
                    hv_drill,
                    lo,
                    hi,
                    base_w,
                    base_v,
                    base_v_drill,
                    clr,
                    min_hole_clr,
                    false,
                );
            }
        }

        let active_w = board.effective_trace_width(net_id);
        let active_v = board.effective_via_diameter(net_id);
        let active_v_drill = board.effective_via_drill(net_id);
        let active_clr = board.effective_clearance(Some(net_id), Some(net_id));
        if !can_expand_any_clearance(active_w, active_clr, base_w, base_clr)
            && active_v <= base_v
            && active_v_drill <= base_v_drill
        {
            return;
        }

        // Stamp only positive outer annular rings `[base_r, req_r)`.
        for i in 0..self.tracks.len() {
            if self.tracks[i].track.net == net_id {
                continue;
            }
            let f_net = self.tracks[i].track.net;
            let base_c = board.effective_clearance(Some(f_net), None);
            let eff_c = board.effective_clearance(Some(net_id), Some(f_net));
            let seg = self.tracks[i].track.segment();
            let hw = self.tracks[i].track.width.half_f64();
            let l = self.tracks[i].layer_idx;
            let base_rt = hw + base_w.half_f64() + base_c.0 as f64;
            let req_rt = hw + active_w.half_f64() + eff_c.0 as f64;
            let base_rv = (hw + base_v.half_f64() + base_c.0 as f64)
                .max(hw + base_v_drill.half_f64() + hole_c);
            let req_rv = (hw + active_v.half_f64() + eff_c.0 as f64)
                .max(hw + active_v_drill.half_f64() + hole_c);
            if req_rt <= base_rt && req_rv <= base_rv {
                continue;
            }
            self.stamp_annular_feature(
                geom,
                seg.bbox(),
                l,
                l,
                base_rt,
                req_rt,
                base_rv,
                req_rv,
                |pt| point_to_segment_distance_nm(pt, seg),
            );
        }
        for i in 0..self.vias.len() {
            if self.vias[i].via.net == net_id {
                continue;
            }
            let f_net = self.vias[i].via.net;
            let base_c = board.effective_clearance(Some(f_net), None);
            let eff_c = board.effective_clearance(Some(net_id), Some(f_net));
            let pos = self.vias[i].via.position;
            let hv = self.vias[i].via.diameter.half_f64();
            let hv_drill = self.vias[i].via.drill.half_f64();
            let lo = self.vias[i].lo;
            let hi = self.vias[i].hi;
            let base_rt = (hv + base_w.half_f64() + base_c.0 as f64)
                .max(hv_drill + base_w.half_f64() + hole_c);
            let req_rt = (hv + active_w.half_f64() + eff_c.0 as f64)
                .max(hv_drill + active_w.half_f64() + hole_c);
            let base_rv = (hv + base_v.half_f64() + base_c.0 as f64)
                .max((hv + base_v_drill.half_f64()).max(hv_drill + base_v.half_f64()) + hole_c);
            let req_rv = (hv + active_v.half_f64() + eff_c.0 as f64)
                .max((hv + active_v_drill.half_f64()).max(hv_drill + active_v.half_f64()) + hole_c);
            if req_rt <= base_rt && req_rv <= base_rv {
                continue;
            }
            self.stamp_annular_feature(
                geom,
                Rect::new(pos, pos),
                lo,
                hi,
                base_rt,
                req_rt,
                base_rv,
                req_rv,
                |pt| pt.distance_nm(pos),
            );
        }
    }

    /// Undo temporary overrides and restamp `net_id`'s own fixed copper.
    pub(crate) fn end_net(&mut self, geom: GridGeom, board: &Board, net_id: NetId) {
        if self.is_empty() {
            return;
        }
        for id in self.temp_track.drain(..) {
            self.occ_track[id as usize] = self.occ_track[id as usize].saturating_sub(1);
        }
        for id in self.temp_via.drain(..) {
            self.occ_via[id as usize] = self.occ_via[id as usize].saturating_sub(1);
        }

        let base_w = board.rules.trace_width;
        let base_v = board.rules.via_diameter;
        let base_v_drill = board.rules.via_drill;
        let min_hole_clr = board.rules.effective_min_hole_clearance();
        for i in 0..self.tracks.len() {
            if self.tracks[i].track.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let seg = self.tracks[i].track.segment();
                let hw = self.tracks[i].track.width.half_f64();
                let l = self.tracks[i].layer_idx;
                self.stamp_track_feature(
                    geom,
                    seg,
                    hw,
                    l,
                    base_w,
                    base_v,
                    base_v_drill,
                    clr,
                    min_hole_clr,
                    true,
                );
            }
        }
        for i in 0..self.vias.len() {
            if self.vias[i].via.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let pos = self.vias[i].via.position;
                let hv = self.vias[i].via.diameter.half_f64();
                let hv_drill = self.vias[i].via.drill.half_f64();
                let lo = self.vias[i].lo;
                let hi = self.vias[i].hi;
                self.stamp_via_feature(
                    geom,
                    pos,
                    hv,
                    hv_drill,
                    lo,
                    hi,
                    base_w,
                    base_v,
                    base_v_drill,
                    clr,
                    min_hole_clr,
                    true,
                );
            }
        }
    }

    #[expect(clippy::too_many_arguments)]
    fn stamp_track_feature(
        &mut self,
        geom: GridGeom,
        seg: Segment,
        half_w: f64,
        l: u8,
        base_w: Nm,
        base_v: Nm,
        base_v_drill: Nm,
        clr: Nm,
        min_hole_clr: Nm,
        add: bool,
    ) {
        let hole_c = min_hole_clr.0.max(0) as f64;
        let req_t = half_w + base_w.half_f64() + clr.0 as f64;
        let req_v = (half_w + base_v.half_f64() + clr.0 as f64)
            .max(half_w + base_v_drill.half_f64() + hole_c);
        self.stamp_feature(geom, seg.bbox(), l, l, req_t, req_v, add, |pt| {
            point_to_segment_distance_nm(pt, seg)
        });
    }

    #[expect(clippy::too_many_arguments)]
    fn stamp_via_feature(
        &mut self,
        geom: GridGeom,
        pos: Point,
        half_v: f64,
        half_v_drill: f64,
        lo: u8,
        hi: u8,
        base_w: Nm,
        base_v: Nm,
        base_v_drill: Nm,
        clr: Nm,
        min_hole_clr: Nm,
        add: bool,
    ) {
        let hole_c = min_hole_clr.0.max(0) as f64;
        let req_t = (half_v + base_w.half_f64() + clr.0 as f64)
            .max(half_v_drill + base_w.half_f64() + hole_c);
        let req_v = (half_v + base_v.half_f64() + clr.0 as f64)
            .max((half_v + base_v_drill.half_f64()).max(half_v_drill + base_v.half_f64()) + hole_c);
        self.stamp_feature(geom, Rect::new(pos, pos), lo, hi, req_t, req_v, add, |pt| {
            pt.distance_nm(pos)
        });
    }

    #[expect(clippy::too_many_arguments)]
    fn stamp_feature(
        &mut self,
        geom: GridGeom,
        bbox: Rect,
        lo: u8,
        hi: u8,
        req_t: f64,
        req_v: f64,
        add: bool,
        dist_pt: impl Fn(Point) -> f64,
    ) {
        let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, req_t.max(req_v));
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = dist_pt(pt);
                let bt = d < req_t;
                let bv = d < req_v;
                if bt || bv {
                    for l in lo..=hi {
                        let id = geom.idx(x, y, l);
                        if bt {
                            apply_u16(&mut self.occ_track[id], add);
                        }
                        if bv {
                            apply_u16(&mut self.occ_via[id], add);
                        }
                    }
                }
            }
        }
    }

    #[expect(clippy::too_many_arguments)]
    fn stamp_annular_feature(
        &mut self,
        geom: GridGeom,
        bbox: Rect,
        lo: u8,
        hi: u8,
        base_rt: f64,
        req_rt: f64,
        base_rv: f64,
        req_rv: f64,
        dist_pt: impl Fn(Point) -> f64,
    ) {
        let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, req_rt.max(req_rv));
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = dist_pt(pt);
                let ring_t = d >= base_rt && d < req_rt;
                let ring_v = d >= base_rv && d < req_rv;
                if ring_t || ring_v {
                    for l in lo..=hi {
                        let id = geom.idx(x, y, l);
                        if ring_t {
                            self.occ_track[id] = self.occ_track[id].saturating_add(1);
                            self.temp_track.push(id as u32);
                        }
                        if ring_v {
                            self.occ_via[id] = self.occ_via[id].saturating_add(1);
                            self.temp_via.push(id as u32);
                        }
                    }
                }
            }
        }
    }

    pub(crate) fn heap_bytes(&self) -> usize {
        let track_trees_bytes: usize = self.track_trees.capacity()
            * std::mem::size_of::<AabbTree>()
            + self
                .track_trees
                .iter()
                .map(AabbTree::heap_bytes)
                .sum::<usize>();
        let via_trees_bytes: usize = self.via_trees.capacity() * std::mem::size_of::<AabbTree>()
            + self
                .via_trees
                .iter()
                .map(AabbTree::heap_bytes)
                .sum::<usize>();
        self.tracks.capacity() * std::mem::size_of::<IndexedTrack>()
            + self.vias.capacity() * std::mem::size_of::<IndexedVia>()
            + track_trees_bytes
            + via_trees_bytes
            + self.occ_track.capacity() * std::mem::size_of::<u16>()
            + self.occ_via.capacity() * std::mem::size_of::<u16>()
            + self.temp_track.capacity() * std::mem::size_of::<u32>()
            + self.temp_via.capacity() * std::mem::size_of::<u32>()
    }
}

#[inline]
fn apply_u16(slot: &mut u16, add: bool) {
    if add {
        *slot = slot.saturating_add(1);
    } else {
        *slot = slot.saturating_sub(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::STATIC_TRACK_BLOCKED;
    use pcb_core::{DesignRules, Layer, LayerId, LayerRole, Net};

    const F_CU: LayerId = LayerId(0);
    const IN1_CU: LayerId = LayerId(1);
    const IN2_CU: LayerId = LayerId(2);
    const B_CU: LayerId = LayerId(3);

    fn make_4layer_board() -> Board {
        let mut board = Board::builder("seed_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(F_CU, "F.Cu", LayerRole::Signal),
                Layer::with_role(IN1_CU, "In1.Cu", LayerRole::Signal),
                Layer::with_role(IN2_CU, "In2.Cu", LayerRole::Power),
                Layer::with_role(B_CU, "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2),
                clearance: Nm::from_mm(0.2),
                via_diameter: Nm::from_mm(0.6),
                via_drill: Nm::from_mm(0.3),
                edge_clearance: Nm::from_mm(0.3),
                ..DesignRules::default()
            })
            .build();
        board.nets.push(Net::new(NetId(1), "N1"));
        board.nets.push(Net::new(NetId(2), "N2"));
        board.nets.push(Net::new(NetId(3), "N3"));
        board.nets.push(Net::new(NetId(4), "N4"));
        board
    }

    fn make_track(start: Point, end: Point, width: Nm, layer: LayerId, net: NetId) -> Track {
        Track {
            start,
            end,
            width,
            layer,
            net,
        }
    }

    fn make_via(pos: Point, diam: Nm, drill: Nm, lo: LayerId, hi: LayerId, net: NetId) -> Via {
        Via::standard(net, pos, diam, drill, lo, hi)
    }

    fn make_geom(nx: u32, ny: u32, nl: u8, pitch: i64) -> GridGeom {
        GridGeom {
            origin_x: 0,
            origin_y: 0,
            pitch,
            nx,
            ny,
            nl,
        }
    }

    #[test]
    fn fixed_copper_empty_and_invalid_layer() {
        let board = make_4layer_board();
        let geom = make_geom(5, 5, 4, 200_000);

        let mut obs = FixedCopperObstacles::new(geom, &board, Vec::new(), Vec::new()).unwrap();
        assert!(obs.is_empty());
        assert!(!obs.is_track_blocked(geom, &board, 0, NetId(1), Nm(200_000), Nm(200_000)));
        assert!(!obs.is_via_blocked(
            geom,
            &board,
            0,
            NetId(1),
            board.rules.via_diameter,
            Nm(200_000)
        ));
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(0, 0), Point::nm(100_000, 0)),
            0,
            NetId(1),
            Nm(200_000),
            &board
        ));
        obs.begin_net(geom, &board, NetId(1));
        obs.end_net(geom, &board, NetId(1));

        let mut flags = vec![0u8; geom.total_cells()];
        obs.stamp_drill_overlap_static_flags(geom, &board, &mut flags);
        obs.stamp_edge_nearby_static_flags(geom, Nm(200_000), Nm(200_000), &mut flags);
        assert!(flags.iter().all(|&f| f == 0));

        let bad_tr = make_track(
            Point::nm(0, 0),
            Point::nm(100_000, 0),
            Nm(200_000),
            LayerId(99),
            NetId(1),
        );
        assert!(FixedCopperObstacles::new(geom, &board, vec![bad_tr], Vec::new()).is_err());

        let bad_via = make_via(
            Point::nm(0, 0),
            Nm(600_000),
            Nm(300_000),
            F_CU,
            LayerId(99),
            NetId(1),
        );
        assert!(FixedCopperObstacles::new(geom, &board, Vec::new(), vec![bad_via]).is_err());
    }

    #[test]
    fn fixed_copper_base_stamping_boundaries_and_drill_overlap() {
        let board = make_4layer_board();
        let geom = make_geom(15, 15, 4, 100_000);

        // Fixed track on F.Cu (layer 0), Net 1: req_t = 400k (4 cells), req_v = 600k (6 cells).
        let tr = make_track(
            Point::nm(500_000, 500_000),
            Point::nm(700_000, 500_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        // Border track at (14, 14) to verify x+1 < nx && y+1 < ny.
        let tr_border = make_track(
            Point::nm(1_400_000, 1_400_000),
            Point::nm(1_400_000, 1_400_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        // Fixed via on In1.Cu..In2.Cu (layers 1..=2), Net 1: req_t = 500k (5 cells), req_v = 700k (7 cells).
        let via = make_via(
            Point::nm(700_000, 700_000),
            Nm(400_000),
            Nm(300_000),
            IN1_CU,
            IN2_CU,
            NetId(1),
        );

        let mut obs =
            FixedCopperObstacles::new(geom, &board, vec![tr, tr_border], vec![via]).unwrap();
        assert!(!obs.is_empty());

        let w = board.rules.trace_width;
        let c = board.rules.clearance;
        // Track exact boundaries
        assert!(obs.is_track_blocked(geom, &board, geom.idx(6, 2, 0), NetId(2), w, c)); // 300k < 400k
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(6, 1, 0), NetId(2), w, c)); // 400k == 400k
        let vd = board.rules.via_diameter;
        assert!(obs.is_via_blocked(geom, &board, geom.idx(6, 10, 0), NetId(2), vd, c)); // 500k < 600k
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(6, 11, 0), NetId(2), vd, c)); // 600k == 600k
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(6, 5, 3), NetId(2), w, c));

        // Exact BVH diagonal & orthogonal segment clearance for foreign Net 2 against tr (Net 1)
        let diag_seg_hit = Segment::new(geom.cell_point(10, 7), geom.cell_point(11, 8));
        let diag_seg_clear = Segment::new(geom.cell_point(11, 7), geom.cell_point(10, 8));
        assert!(!obs.is_stub_clear_of_fixed(diag_seg_hit, 0, NetId(2), Nm(200_000), &board));
        assert!(obs.is_stub_clear_of_fixed(diag_seg_clear, 0, NetId(2), Nm(200_000), &board));
        // Same-net Net 1 is never blocked by its own fixed track
        assert!(obs.is_stub_clear_of_fixed(diag_seg_hit, 0, NetId(1), Nm(200_000), &board));

        // Fixed via exact boundaries on layers 1..=2
        for l in 1..=2 {
            assert!(obs.is_track_blocked(geom, &board, geom.idx(11, 7, l), NetId(2), w, c));
            assert!(!obs.is_track_blocked(geom, &board, geom.idx(12, 7, l), NetId(2), w, c));
            assert!(obs.is_via_blocked(geom, &board, geom.idx(13, 7, l), NetId(2), vd, c));
            assert!(!obs.is_via_blocked(geom, &board, geom.idx(14, 7, l), NetId(2), vd, c));
        }
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(7, 7, 3), NetId(2), w, c));
        let via_diag_hit = Segment::new(geom.cell_point(11, 9), geom.cell_point(12, 10));
        let via_diag_clear = Segment::new(geom.cell_point(12, 9), geom.cell_point(11, 10));
        assert!(!obs.is_stub_clear_of_fixed(via_diag_hit, 1, NetId(2), Nm(200_000), &board));
        assert!(obs.is_stub_clear_of_fixed(via_diag_clear, 1, NetId(2), Nm(200_000), &board));

        // FIXED_EDGE_NEARBY static flag stamping: reach = hw + 300k + 100k/sqrt(2) = hw + 370.71k
        // For tr (hw=100k, y=500k on L0): reach = 470.71k -> (6, 9) dy=400k stamped, (6, 10) dy=500k clear!
        // For via (hv=200k, (700k, 700k) on L1..=L2): reach = 570.71k -> (12, 7) dx=500k stamped, (13, 7) dx=600k clear!
        let mut nearby_flags = vec![0u8; geom.total_cells()];
        obs.stamp_edge_nearby_static_flags(geom, Nm(200_000), Nm(200_000), &mut nearby_flags);
        assert_ne!(nearby_flags[geom.idx(6, 9, 0)] & FIXED_EDGE_NEARBY, 0);
        assert_eq!(nearby_flags[geom.idx(6, 10, 0)] & FIXED_EDGE_NEARBY, 0);
        assert_eq!(nearby_flags[geom.idx(6, 5, 3)] & FIXED_EDGE_NEARBY, 0);
        for l in 1..=2 {
            assert_ne!(nearby_flags[geom.idx(12, 7, l)] & FIXED_EDGE_NEARBY, 0);
            assert_eq!(nearby_flags[geom.idx(13, 7, l)] & FIXED_EDGE_NEARBY, 0);
        }
        assert_eq!(nearby_flags[geom.idx(7, 7, 3)] & FIXED_EDGE_NEARBY, 0);

        // Drill overlap static flags
        let mut static_flags = vec![STATIC_TRACK_BLOCKED; geom.total_cells()];
        obs.stamp_drill_overlap_static_flags(geom, &board, &mut static_flags);
        for l in 1..=2 {
            assert_eq!(
                static_flags[geom.idx(10, 7, l)],
                STATIC_TRACK_BLOCKED | STATIC_VIA_BLOCKED
            );
            assert_eq!(static_flags[geom.idx(11, 7, l)], STATIC_TRACK_BLOCKED);
        }
        assert_eq!(static_flags[geom.idx(10, 7, 0)], STATIC_TRACK_BLOCKED);
        assert_eq!(static_flags[geom.idx(10, 7, 3)], STATIC_TRACK_BLOCKED);

        // Exact `<` vs `<=` boundary for drill overlap
        let via_exact = make_via(
            Point::nm(699_999, 700_000),
            Nm(400_000),
            Nm(300_000),
            IN1_CU,
            IN1_CU,
            NetId(1),
        );
        let obs_exact =
            FixedCopperObstacles::new(geom, &board, Vec::new(), vec![via_exact]).unwrap();
        let mut flags_exact = vec![0u8; geom.total_cells()];
        obs_exact.stamp_drill_overlap_static_flags(geom, &board, &mut flags_exact);
        assert_eq!(flags_exact[geom.idx(10, 7, 1)] & STATIC_VIA_BLOCKED, 0);
        assert_ne!(flags_exact[geom.idx(9, 7, 1)] & STATIC_VIA_BLOCKED, 0);

        // Exact `<` vs `<=` boundary for FIXED_EDGE_NEARBY on both tracks and vias:
        // edge_reach = 100k + 200k + ceil(100k / sqrt(2)) = 370_711 nm.
        // Track (hw=100k): reach = 470_711 nm; place at y = 1_000_000 - 470_711 -> cell (5, 10) has d == reach!
        // Via (hv=200k): reach = 570_711 nm; place at x = 1_000_000 - 570_711 -> cell (10, 5) has d == reach!
        let tr_eq = make_track(
            Point::nm(400_000, 1_000_000 - 470_711),
            Point::nm(600_000, 1_000_000 - 470_711),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        let via_eq = make_via(
            Point::nm(1_000_000 - 570_711, 500_000),
            Nm(400_000),
            Nm(300_000),
            IN1_CU,
            IN1_CU,
            NetId(1),
        );
        let obs_eq = FixedCopperObstacles::new(geom, &board, vec![tr_eq], vec![via_eq]).unwrap();
        let mut eq_flags = vec![0u8; geom.total_cells()];
        obs_eq.stamp_edge_nearby_static_flags(geom, Nm(200_000), Nm(200_000), &mut eq_flags);
        assert_eq!(eq_flags[geom.idx(5, 10, 0)] & FIXED_EDGE_NEARBY, 0);
        assert_ne!(eq_flags[geom.idx(5, 9, 0)] & FIXED_EDGE_NEARBY, 0);
        assert_eq!(eq_flags[geom.idx(10, 5, 1)] & FIXED_EDGE_NEARBY, 0);
        assert_ne!(eq_flags[geom.idx(9, 5, 1)] & FIXED_EDGE_NEARBY, 0);

        // begin_net / end_net for default-rule net 1
        let snap_t = obs.occ_track.clone();
        let snap_v = obs.occ_via.clone();
        obs.begin_net(geom, &board, NetId(1));
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(6, 5, 0), NetId(1), w, c));
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(6, 5, 0), NetId(1), vd, c));
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(7, 7, 1), NetId(1), w, c));
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(7, 7, 1), NetId(1), vd, c));
        obs.end_net(geom, &board, NetId(1));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);
    }

    #[test]
    fn fixed_copper_is_stub_clear_of_fixed_exact_boundaries() {
        let board = make_4layer_board();
        let geom = make_geom(10, 10, 4, 200_000);

        let tr = make_track(
            Point::nm(0, 0),
            Point::nm(1_000_000, 0),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        let via = make_via(
            Point::nm(500_000, 500_000),
            Nm(400_000),
            Nm(200_000),
            IN1_CU,
            IN2_CU,
            NetId(1),
        );
        let obs = FixedCopperObstacles::new(geom, &board, vec![tr], vec![via]).unwrap();
        let active_w = Nm(200_000);

        // Track checks
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(0, 0), Point::nm(1_000_000, 0)),
            0,
            NetId(1),
            active_w,
            &board
        ));
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(0, 0), Point::nm(1_000_000, 0)),
            1,
            NetId(2),
            active_w,
            &board
        ));
        assert!(!obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(0, 399_999), Point::nm(1_000_000, 399_999)),
            0,
            NetId(2),
            active_w,
            &board
        ));
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(0, 400_000), Point::nm(1_000_000, 400_000)),
            0,
            NetId(2),
            active_w,
            &board
        ));

        // Via checks
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(500_000, 500_000), Point::nm(600_000, 500_000)),
            1,
            NetId(1),
            active_w,
            &board
        ));
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(500_000, 500_000), Point::nm(600_000, 500_000)),
            0,
            NetId(2),
            active_w,
            &board
        ));
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(500_000, 500_000), Point::nm(600_000, 500_000)),
            3,
            NetId(2),
            active_w,
            &board
        ));
        for l in 1..=2 {
            assert!(!obs.is_stub_clear_of_fixed(
                Segment::new(Point::nm(0, 999_999), Point::nm(1_000_000, 999_999)),
                l,
                NetId(2),
                active_w,
                &board
            ));
            assert!(obs.is_stub_clear_of_fixed(
                Segment::new(Point::nm(0, 1_000_000), Point::nm(1_000_000, 1_000_000)),
                l,
                NetId(2),
                active_w,
                &board
            ));
        }
    }

    #[test]
    fn fixed_copper_begin_net_neckdown_and_annular_overrides_and_rollback() {
        let mut board = make_4layer_board();
        // Use base trace_width = 0.4mm so neckdown active_w = 0.2mm yields exact integer grid multiples for req_t!
        board.rules.trace_width = Nm::from_mm(0.4);
        // Net 2: neckdown width (0.2mm < 0.4mm) + higher clearance (0.4mm > 0.2mm)
        board.nets[1].trace_width = Some(Nm::from_mm(0.2));
        board.nets[1].clearance = Some(Nm::from_mm(0.4));
        // Net 3: wider trace width (0.6mm > 0.4mm), default clearance
        board.nets[2].trace_width = Some(Nm::from_mm(0.6));
        // Net 4: default trace width (0.4mm), higher clearance (0.4mm > 0.2mm)
        board.nets[3].clearance = Some(Nm::from_mm(0.4));

        let geom = make_geom(24, 24, 4, 100_000);

        // tr1 (Net 1, F.Cu, w=200k => hw=100k):
        //   base_rt = 100k + 200k + 200k = 500k; base_rv = 100k + 300k + 200k = 600k
        //   Net 2 (neckdown w=200k, c=400k): req_t = 100k + 100k + 400k = 600k (exact 6 cells!), req_v = 800k
        //   Net 3 (wide w=600k, c=200k):     req_rt = 100k + 300k + 200k = 600k (ring [500k, 600k))
        //   Net 4 (HV w=400k, c=400k):       req_rt = 100k + 200k + 400k = 700k (ring [500k, 700k)), req_rv = 800k
        let tr1 = make_track(
            Point::nm(800_000, 800_000),
            Point::nm(900_000, 800_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        // Foreign border track (Net 1) at (23, 23) to exercise `x+1 < nx && y+1 < ny` in BOTH neckdown & annular!
        let tr1_border = make_track(
            Point::nm(2_300_000, 2_300_000),
            Point::nm(2_300_000, 2_300_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        // via1 (Net 1, In1..In2, d=400k => hv=200k):
        //   base_rt = 200k + 200k + 200k = 600k; base_rv = 200k + 300k + 200k = 700k
        //   Net 2: req_t = 200k + 100k + 400k = 700k (exact 7 cells!), req_v = 900k
        //   Net 3: req_rt = 200k + 300k + 200k = 700k (ring [600k, 700k))
        //   Net 4: req_rt = 200k + 200k + 400k = 800k (ring [600k, 800k)), req_rv = 900k
        let via1 = make_via(
            Point::nm(800_000, 800_000),
            Nm(400_000),
            Nm(300_000),
            IN1_CU,
            IN2_CU,
            NetId(1),
        );
        let tr2_own = make_track(
            Point::nm(2_300_000, 0),
            Point::nm(2_300_000, 0),
            Nm(200_000),
            F_CU,
            NetId(2),
        );
        let via2_own = make_via(
            Point::nm(2_300_000, 0),
            Nm(400_000),
            Nm(300_000),
            IN1_CU,
            IN2_CU,
            NetId(2),
        );
        let tr3_own = make_track(
            Point::nm(0, 2_300_000),
            Point::nm(0, 2_300_000),
            Nm(200_000),
            F_CU,
            NetId(3),
        );
        let via3_own = make_via(
            Point::nm(0, 2_300_000),
            Nm(400_000),
            Nm(300_000),
            IN1_CU,
            IN2_CU,
            NetId(3),
        );

        let mut obs = FixedCopperObstacles::new(
            geom,
            &board,
            vec![tr1, tr1_border, tr2_own, tr3_own],
            vec![via1, via2_own, via3_own],
        )
        .unwrap();

        let snap_t = obs.occ_track.clone();
        let snap_v = obs.occ_via.clone();

        // --- 1. Neckdown + HV (Net 2) ---
        let w2 = Nm::from_mm(0.2);
        let c2 = Nm::from_mm(0.4);
        obs.begin_net(geom, &board, NetId(2));

        // Own copper at (23, 0) must NOT be blocked
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(23, 0, 0), NetId(2), w2, c2));
        let vd = board.rules.via_diameter;
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(23, 0, 0), NetId(2), vd, c2));
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(23, 0, 1), NetId(2), w2, c2));
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(23, 0, 1), NetId(2), vd, c2));

        // Foreign track tr1 in neckdown + HV lazy BVH: req_t = 600k (exact 6 cells!)
        assert!(obs.is_track_blocked(geom, &board, geom.idx(8, 3, 0), NetId(2), w2, c2)); // dy=5 (500k < 600k)
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(8, 2, 0), NetId(2), w2, c2)); // dy=6 (600k == 600k, kills `< -> <=`)
        assert_eq!(obs.occ_via[geom.idx(8, 13, 0)], 1);
        assert!(obs.is_via_blocked(geom, &board, geom.idx(8, 14, 0), NetId(2), vd, c2));
        assert!(obs.is_via_blocked(geom, &board, geom.idx(8, 15, 0), NetId(2), vd, c2));
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(8, 16, 0), NetId(2), vd, c2));

        // Foreign via1 in neckdown + HV lazy BVH: req_t = 700k (exact 7 cells!)
        assert!(obs.is_track_blocked(geom, &board, geom.idx(14, 8, 1), NetId(2), w2, c2)); // dx=6 (600k < 700k)
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(15, 8, 1), NetId(2), w2, c2)); // dx=7 (700k == 700k)
        assert_eq!(obs.occ_via[geom.idx(14, 8, 1)], 1);
        assert!(obs.is_via_blocked(geom, &board, geom.idx(15, 8, 1), NetId(2), vd, c2));
        assert!(obs.is_via_blocked(geom, &board, geom.idx(16, 8, 1), NetId(2), vd, c2));
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(17, 8, 1), NetId(2), vd, c2));

        obs.end_net(geom, &board, NetId(2));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);

        // --- 2. Wide trace (Net 3) ---
        let w3 = Nm::from_mm(0.6);
        let c3 = Nm::from_mm(0.2);
        obs.begin_net(geom, &board, NetId(3));
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(0, 23, 0), NetId(3), w3, c3));
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(0, 23, 1), NetId(3), w3, c3));
        // tr1 ring [500k, 600k)
        assert_eq!(obs.occ_track[geom.idx(8, 12, 0)], 1); // dy=4 < 500k
        assert!(obs.is_track_blocked(geom, &board, geom.idx(8, 13, 0), NetId(3), w3, c3)); // dy=5 == 500k
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(8, 14, 0), NetId(3), w3, c3)); // dy=6 == 600k
        // via1 ring [600k, 700k)
        assert!(obs.is_track_blocked(geom, &board, geom.idx(14, 8, 1), NetId(3), w3, c3)); // dx=6 == 600k
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(15, 8, 1), NetId(3), w3, c3)); // dx=7 == 700k

        obs.end_net(geom, &board, NetId(3));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);

        // --- 3. HV clearance only (Net 4) ---
        let w4 = Nm::from_mm(0.4);
        let c4 = Nm::from_mm(0.4);
        obs.begin_net(geom, &board, NetId(4));
        // tr1: base_rt=500k, req_rt=700k; base_rv=600k, req_rv=800k
        assert_eq!(obs.occ_track[geom.idx(8, 12, 0)], 1); // dy=4 < 500k
        assert!(obs.is_track_blocked(geom, &board, geom.idx(8, 13, 0), NetId(4), w4, c4)); // dy=5 == 500k
        assert!(obs.is_track_blocked(geom, &board, geom.idx(8, 14, 0), NetId(4), w4, c4)); // dy=6 == 600k
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(8, 15, 0), NetId(4), w4, c4)); // dy=7 == 700k
        assert_eq!(obs.occ_via[geom.idx(8, 13, 0)], 1); // dy=5 < 600k
        assert!(obs.is_via_blocked(geom, &board, geom.idx(8, 14, 0), NetId(4), vd, c4)); // dy=6 == 600k
        assert!(obs.is_via_blocked(geom, &board, geom.idx(8, 15, 0), NetId(4), vd, c4)); // dy=7 == 700k
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(8, 16, 0), NetId(4), vd, c4)); // dy=8 == 800k

        // via1: base_rt=600k, req_rt=800k; base_rv=700k, req_rv=900k
        assert_eq!(obs.occ_track[geom.idx(13, 8, 1)], 1); // dx=5 < 600k
        assert!(obs.is_track_blocked(geom, &board, geom.idx(14, 8, 1), NetId(4), w4, c4)); // dx=6 == 600k
        assert!(obs.is_track_blocked(geom, &board, geom.idx(15, 8, 1), NetId(4), w4, c4)); // dx=7 == 700k
        assert!(!obs.is_track_blocked(geom, &board, geom.idx(16, 8, 1), NetId(4), w4, c4)); // dx=8 == 800k
        assert_eq!(obs.occ_via[geom.idx(14, 8, 1)], 1); // dx=6 < 700k
        assert!(obs.is_via_blocked(geom, &board, geom.idx(15, 8, 1), NetId(4), vd, c4)); // dx=7 == 700k
        assert!(obs.is_via_blocked(geom, &board, geom.idx(16, 8, 1), NetId(4), vd, c4)); // dx=8 == 800k
        assert!(!obs.is_via_blocked(geom, &board, geom.idx(17, 8, 1), NetId(4), vd, c4)); // dx=9 == 900k

        obs.end_net(geom, &board, NetId(4));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);
    }

    #[test]
    fn fixed_copper_zero_mask_lazy_bvh_matches_brute_force_across_all_rule_quadrants() {
        let mut board = make_4layer_board();
        board.rules.trace_width = Nm::from_um(400);
        board.rules.min_trace_width = Some(Nm::from_um(100));
        board.rules.clearance = Nm::from_um(300);
        board.rules.min_clearance = Some(Nm::from_um(100));
        board.rules.via_diameter = Nm::from_um(600);
        board.rules.via_drill = Nm::from_um(300);
        board.nets.clear();

        let add = |board: &mut Board, id: u32, name: &str, w: Option<Nm>, c: Option<Nm>| {
            let mut n = Net::new(NetId(id), name);
            n.trace_width = w;
            n.clearance = c;
            board.nets.push(n);
            NetId(id)
        };
        let n_def = add(&mut board, 1, "DEF", None, None);
        let n_narrow = add(&mut board, 2, "NARROW", Some(Nm::from_um(100)), None);
        let n_tight = add(&mut board, 3, "TIGHT", None, Some(Nm::from_um(100)));
        let n_nt = add(
            &mut board,
            4,
            "NT",
            Some(Nm::from_um(100)),
            Some(Nm::from_um(100)),
        );
        // Narrow + moderately elevated clearance where active_half + active_clr (450) <= base (500):
        // zero temp_track stamps, only temp_via stamps (req_rv = 950um > 901.4um captures grid cells)!
        let n_nmod = add(
            &mut board,
            5,
            "NMOD",
            Some(Nm::from_um(100)),
            Some(Nm::from_um(400)),
        );
        // Narrow + high clearance where active_half + active_clr (650) > base (500):
        let n_nhv = add(
            &mut board,
            6,
            "NHV",
            Some(Nm::from_um(100)),
            Some(Nm::from_um(600)),
        );
        // Wide + tighter clearance:
        let n_wt = add(
            &mut board,
            7,
            "WT",
            Some(Nm::from_um(700)),
            Some(Nm::from_um(100)),
        );
        let n_wide = add(&mut board, 8, "WIDE", Some(Nm::from_um(700)), None);
        let n_hv = add(&mut board, 9, "HV", None, Some(Nm::from_um(550)));
        let all_nets = [
            n_def, n_narrow, n_tight, n_nt, n_nmod, n_nhv, n_wt, n_wide, n_hv,
        ];

        let tracks = vec![
            make_track(
                Point::mm(1.0, 1.0),
                Point::mm(2.0, 1.0),
                Nm::from_um(200),
                F_CU,
                n_def,
            ),
            make_track(
                Point::mm(1.0, 2.5),
                Point::mm(2.0, 2.5),
                Nm::from_um(200),
                F_CU,
                n_tight,
            ),
            make_track(
                Point::mm(1.0, 4.0),
                Point::mm(2.0, 4.0),
                Nm::from_um(200),
                IN1_CU,
                n_hv,
            ),
        ];
        let vias = vec![
            make_via(
                Point::mm(3.5, 1.5),
                Nm::from_um(500),
                Nm::from_um(250),
                F_CU,
                IN1_CU,
                n_tight,
            ),
            make_via(
                Point::mm(3.5, 3.5),
                Nm::from_um(500),
                Nm::from_um(250),
                IN1_CU,
                B_CU,
                n_def,
            ),
            // Exact-boundary via on F.Cu..In1.Cu for n_narrow (w=100 -> half=50, clr=300) and
            // n_nt (w=100 -> half=50, clr=100): diam=700 (hv=350) => n_nt track req = 350+50+100 = 500um
            // (exact 2*pitch at (1.5, 4.75) vs (1.0, 4.75)), killing `< -> <=` in via_trees BVH!
            make_via(
                Point::mm(1.5, 4.75),
                Nm::from_um(700),
                Nm::from_um(250),
                F_CU,
                IN1_CU,
                n_tight,
            ),
        ];

        let geom = make_geom(22, 22, 4, 250_000);
        let mut obs = FixedCopperObstacles::new(geom, &board, tracks, vias).unwrap();
        let snap_t = obs.occ_track.clone();
        let snap_v = obs.occ_via.clone();

        for &net_id in &all_nets {
            let active_w = board.effective_trace_width(net_id);
            let active_clr = board.effective_clearance(Some(net_id), Some(net_id));
            obs.begin_net(geom, &board, net_id);

            if matches!(net_id, n if n == n_narrow || n == n_tight || n == n_nt) {
                assert!(
                    obs.temp_track.is_empty() && obs.temp_via.is_empty(),
                    "pure shrink net {net_id} must do zero override stamping"
                );
            }
            if net_id == n_nmod {
                assert!(
                    obs.temp_track.is_empty(),
                    "narrow net with active_half + active_clr <= base must stamp zero track rings"
                );
            }

            for id in 0..geom.total_cells() {
                let c = geom.cell_of(id);
                let pt = geom.cell_point(c.x, c.y);
                let mut exp_t = false;
                let mut exp_v = false;
                for it in &obs.tracks {
                    if it.track.net == net_id || it.layer_idx != c.l {
                        continue;
                    }
                    let clr = board
                        .effective_clearance(Some(net_id), Some(it.track.net))
                        .0 as f64;
                    let d = point_to_segment_distance_nm(pt, it.track.segment());
                    if d < it.track.width.half_f64() + active_w.half_f64() + clr {
                        exp_t = true;
                    }
                    if d < it.track.width.half_f64() + board.rules.via_diameter.half_f64() + clr {
                        exp_v = true;
                    }
                }
                for iv in &obs.vias {
                    if iv.via.net == net_id || c.l < iv.lo || c.l > iv.hi {
                        continue;
                    }
                    let clr = board.effective_clearance(Some(net_id), Some(iv.via.net)).0 as f64;
                    let d = pt.distance_nm(iv.via.position);
                    if d < iv.via.diameter.half_f64() + active_w.half_f64() + clr {
                        exp_t = true;
                    }
                    if d < iv.via.diameter.half_f64() + board.rules.via_diameter.half_f64() + clr {
                        exp_v = true;
                    }
                }

                assert_eq!(
                    obs.is_track_blocked(geom, &board, id, net_id, active_w, active_clr),
                    exp_t,
                    "fixed track mismatch net={net_id} at {c:?}"
                );
                assert_eq!(
                    obs.is_via_blocked(
                        geom,
                        &board,
                        id,
                        net_id,
                        board.effective_via_diameter(net_id),
                        active_clr,
                    ),
                    exp_v,
                    "fixed via mismatch net={net_id} at {c:?}"
                );
            }

            obs.end_net(geom, &board, net_id);
            assert_eq!(obs.occ_track, snap_t);
            assert_eq!(obs.occ_via, snap_v);
            assert!(obs.temp_track.is_empty());
            assert!(obs.temp_via.is_empty());
        }
    }

    #[test]
    fn fixed_copper_drill_overlap_hole_clearance_and_custom_via_overrides() {
        use pcb_core::{LayerId, Track, Via};

        let mut b = Board::builder("seed_hole_clr", Rect::from_mm(0.0, 0.0, 14.0, 14.0)).layers(2);
        let n_fixed = b.add_net("FIXED");
        let n_base = b.add_net("BASE");
        let n_shrink_v = b.add_net("SHRINK_V");
        let n_shrink_dr = b.add_net("SHRINK_DR");
        let n_expand_v = b.add_net("EXPAND_V");
        let n_expand_dr = b.add_net("EXPAND_DR");
        let n_expand_all = b.add_net_with_rules("EXPAND_ALL", Some(Nm::from_um(600)), None);

        let mut board = b.build();
        board.rules.trace_width = Nm::from_um(200); // half = 100um
        board.rules.clearance = Nm::from_um(100);
        board.rules.via_diameter = Nm::from_um(600); // half = 300um
        board.rules.via_drill = Nm::from_um(400); // half = 200um
        board.rules.min_hole_clearance = Some(Nm::from_um(800));
        board.rules.min_hole_to_hole = Some(Nm::from_um(400));

        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_shrink_v)
            .unwrap()
            .via_diameter = Some(Nm::from_um(300));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_shrink_dr)
            .unwrap()
            .via_drill = Some(Nm::from_um(100));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_expand_v)
            .unwrap()
            .via_diameter = Some(Nm::from_um(1600));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_expand_dr)
            .unwrap()
            .via_drill = Some(Nm::from_um(800));
        {
            let na = board
                .nets
                .iter_mut()
                .find(|n| n.id == n_expand_all)
                .unwrap();
            na.via_diameter = Some(Nm::from_um(1000));
            na.via_drill = Some(Nm::from_um(600));
        }

        // Fixed track on F.Cu along y = 3.0mm, width = 400um (half_w = 200um).
        let fixed_track = Track {
            net: n_fixed,
            layer: LayerId(0),
            start: Point::mm(2.0, 3.0),
            end: Point::mm(12.0, 3.0),
            width: Nm::from_um(400),
        };
        // Fixed via 1 at (4.0, 8.0): diameter = 800um (hv=400), drill = 400um (hv_drill=200).
        let fixed_via_1 = Via::standard(
            n_fixed,
            Point::mm(4.0, 8.0),
            Nm::from_um(800),
            Nm::from_um(400),
            LayerId(0),
            LayerId(1),
        );
        // Fixed via 2 at (10.0, 8.0): diameter = 500um (hv=250), drill = 400um (hv_drill=200).
        // With base_v = 800um (400) and base_v_drill = 300um (150), hv_drill+base_v/2 = 600 > hv+base_v_drill/2 = 400!
        let fixed_via_2 = Via::standard(
            n_fixed,
            Point::mm(10.0, 8.0),
            Nm::from_um(500),
            Nm::from_um(400),
            LayerId(0),
            LayerId(1),
        );

        let geom = GridGeom::try_new(board.outline, board.layers.len(), Nm::from_um(250)).unwrap();
        let mut obs = FixedCopperObstacles::new(
            geom,
            &board,
            vec![fixed_track.clone()],
            vec![fixed_via_1.clone(), fixed_via_2.clone()],
        )
        .unwrap();

        // 1. stamp_drill_overlap_static_flags with min_hole_to_hole = 400um:
        // half_via_drill(200) + fixed_via_1.drill/2(200) + min_hole_to_hole(400) + 1 = 800_001 nm.
        let mut flags = vec![0u8; geom.total_cells()];
        obs.stamp_drill_overlap_static_flags(geom, &board, &mut flags);
        let (dx, dy) = geom.snap_point(Point::mm(4.75, 8.0)); // d = 750_000 < 800_001
        assert_ne!(flags[geom.idx(dx, dy, 0)] & STATIC_VIA_BLOCKED, 0);

        // 2. has_drill_overlap exact boundary:
        // fixed_via_1 at (4.0, 8.0), drill = 400um (r=200um), active_via_drill = 400um (r=200um):
        // threshold = 400_001 nm.
        assert!(obs.has_drill_overlap(
            Point::nm(Nm::from_mm(4.0).0 + 400_000, Nm::from_mm(8.0).0),
            0,
            Nm::from_um(400)
        ));
        assert!(!obs.has_drill_overlap(
            Point::nm(Nm::from_mm(4.0).0 + 400_001, Nm::from_mm(8.0).0),
            0,
            Nm::from_um(400)
        ));

        // 3. stamp_track_feature hole_c:
        // fixed_track y=3.0 (hw=200), base_v_drill/2=200, hole_c=800 => req_v = 1200um (cu_v = 600um).
        let (tx, ty_1000) = geom.snap_point(Point::mm(5.0, 4.0)); // d = 1000um < 1200um
        let (_, ty_1250) = geom.snap_point(Point::mm(5.0, 4.25)); // d = 1250um >= 1200um
        assert!(obs.occ_via[geom.idx(tx, ty_1000, 0)] > 0);
        assert_eq!(obs.occ_via[geom.idx(tx, ty_1250, 0)], 0);

        // 4. stamp_via_feature hole_c:
        // fixed_via_1 (4.0, 8.0): hv=400, hv_drill=200, base_w/2=100, base_v/2=300, base_v_drill/2=200, hole_c=800:
        // req_t = max(600, 200+100+800=1100) = 1100um; req_v = max(800, max(400+200, 200+300)+800=1400) = 1400um.
        let (v1x_1000, v1y) = geom.snap_point(Point::mm(5.0, 8.0)); // d=1000um < 1100um
        let (v1x_1250, _) = geom.snap_point(Point::mm(5.25, 8.0)); // d=1250um in [1100, 1400)
        let (v1x_1500, _) = geom.snap_point(Point::mm(5.50, 8.0)); // d=1500um >= 1400um
        assert!(obs.occ_track[geom.idx(v1x_1000, v1y, 0)] > 0);
        assert_eq!(obs.occ_track[geom.idx(v1x_1250, v1y, 0)], 0);
        assert!(obs.occ_via[geom.idx(v1x_1250, v1y, 0)] > 0);
        assert_eq!(obs.occ_via[geom.idx(v1x_1500, v1y, 0)], 0);

        // Also test stamp_via_feature where hv_drill + base_v/2 > hv + base_v_drill/2 (on fixed_via_2):
        let mut board_v2 = board.clone();
        board_v2.rules.via_diameter = Nm::from_um(800); // half=400
        board_v2.rules.via_drill = Nm::from_um(300); // half=150
        let obs_v2 =
            FixedCopperObstacles::new(geom, &board_v2, vec![], vec![fixed_via_2.clone()]).unwrap();
        // req_v = max(250+400+100=750, max(250+150=400, 200+400=600)+800=1400) = 1400um!
        let (v2x_1250, v2y) = geom.snap_point(Point::mm(11.25, 8.0));
        let (v2x_1500, _) = geom.snap_point(Point::mm(11.50, 8.0));
        assert!(obs_v2.occ_via[geom.idx(v2x_1250, v2y, 0)] > 0);
        assert_eq!(obs_v2.occ_via[geom.idx(v2x_1500, v2y, 0)], 0);

        // 5. is_stub_clear_of_fixed with min_hole_clr:
        // fixed_via_1 (4.0, 8.0) hv_drill=200, active_w=200 (half_t=100), hole_req = 1100um (cu_req=600um).
        assert!(!obs.is_stub_clear_of_fixed(
            Segment::new(Point::mm(3.0, 9.0), Point::mm(5.0, 9.0)), // d=1000um < 1100um
            0,
            n_base,
            Nm::from_um(200),
            &board,
        ));
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::mm(3.0, 9.25), Point::mm(5.0, 9.25)), // d=1250um >= 1100um
            0,
            n_base,
            Nm::from_um(200),
            &board,
        ));

        // 6. is_via_blocked & is_point_blocked_by_fixed:
        // 6a. Shrink via_d (with min_hole_clr=None) unblocks cell blocked by fixed_track:
        let mut board_nh = board.clone();
        board_nh.rules.min_hole_clearance = None;
        board_nh.rules.via_diameter = Nm::from_um(1000); // half=500, cu_v = 200+500+100 = 800um
        let obs_nh =
            FixedCopperObstacles::new(geom, &board_nh, vec![fixed_track.clone()], vec![]).unwrap();
        let (_, ty_750) = geom.snap_point(Point::mm(5.0, 3.75)); // d=750 < 800 base, >= 200+150+100=450 shrink_v
        assert!(obs_nh.occ_via[geom.idx(tx, ty_750, 0)] > 0);
        assert!(!obs_nh.is_via_blocked(
            geom,
            &board_nh,
            geom.idx(tx, ty_750, 0),
            n_shrink_v,
            Nm::from_um(300),
            Nm::from_um(100),
        ));

        // 6b. Shrink via_drill unblocks cell blocked by fixed_track hole_req (1200um base vs 200+50+800=1050um shrink):
        assert!(obs.occ_via[geom.idx(tx, ty_1000, 0)] > 0);
        // At d=1000um: shrink_dr hole_req = 50+200+800 = 1050um (still blocked!) -> kills `+` -> `-` on line 357!
        assert!(obs.is_via_blocked(
            geom,
            &board,
            geom.idx(tx, ty_1000, 0),
            n_shrink_dr,
            Nm::from_um(600),
            Nm::from_um(100),
        ));
        // With larger base_v_drill=600 (hole_req=1300um), cell at d=1250um is blocked at base, unblocked for shrink_dr (1050um):
        let mut board_bdr = board.clone();
        board_bdr.rules.via_drill = Nm::from_um(600);
        let obs_bdr = FixedCopperObstacles::new(
            geom,
            &board_bdr,
            vec![fixed_track.clone()],
            vec![fixed_via_1.clone()],
        )
        .unwrap();
        assert!(obs_bdr.occ_via[geom.idx(tx, ty_1250, 0)] > 0);
        assert!(!obs_bdr.is_via_blocked(
            geom,
            &board_bdr,
            geom.idx(tx, ty_1250, 0),
            n_shrink_dr,
            Nm::from_um(600),
            Nm::from_um(100),
        ));

        // 6c. is_point_blocked_by_fixed against fixed_via_1 (hv=400, hv_drill=200):
        // Track probe (probe_w=200um half=100um, probe_drill=None): r1 = 100+200+800 = 1100um.
        assert!(obs.is_point_blocked_by_fixed(
            geom,
            &board,
            geom.idx(v1x_1000, v1y, 0),
            n_base,
            Nm::from_um(200),
            None,
            Nm::from_um(100),
        ));
        assert!(!obs.is_point_blocked_by_fixed(
            geom,
            &board,
            geom.idx(v1x_1250, v1y, 0),
            n_base,
            Nm::from_um(200),
            None,
            Nm::from_um(100),
        ));
        // Via probe (probe_w=600um half=300um, probe_drill=400um half=200um) vs fixed_via_1 (hv=400, hv_drill=200):
        // q reach = 300 + 800 + 400 = 1500um (so d=1500um IS visited by via_trees!).
        // r1 = 300+200+800 = 1300um; r2 = 200+400+800 = 1400um (> r1!).
        assert!(obs.is_point_blocked_by_fixed(
            geom,
            &board,
            geom.idx(v1x_1250, v1y, 0),
            n_base,
            Nm::from_um(600),
            Some(Nm::from_um(400)),
            Nm::from_um(100),
        ));
        assert!(!obs.is_point_blocked_by_fixed(
            geom,
            &board,
            geom.idx(v1x_1500, v1y, 0),
            n_base,
            Nm::from_um(600),
            Some(Nm::from_um(400)),
            Nm::from_um(100),
        ));

        // 7. begin_net annular expansions for custom via_d, via_drill, and trace_w with min_hole_clr:
        // 7a. n_expand_v (ONLY via_d expands 600 -> 1600um):
        // On fixed_via_1 (hv=400, hv_drill=200): base_rv = 1400um, req_rv = max(400+800+100=1300, max(400+200, 200+800)+800=1800) = 1800um.
        let (v1x_1750, _) = geom.snap_point(Point::mm(5.75, 8.0));
        let (v1x_2000, _) = geom.snap_point(Point::mm(6.00, 8.0));
        obs.begin_net(geom, &board, n_expand_v);
        assert_eq!(obs.occ_via[geom.idx(v1x_1750, v1y, 0)], 1);
        assert_eq!(obs.occ_via[geom.idx(v1x_2000, v1y, 0)], 0);
        // Inner cell at d=1250 (< base_rv=1400) must NOT be double-stamped (stays 1)!
        assert_eq!(obs.occ_via[geom.idx(v1x_1250, v1y, 0)], 1);
        obs.end_net(geom, &board, n_expand_v);

        // 7b. n_expand_dr (ONLY via_drill expands 400 -> 800um):
        // On fixed_track (hw=200): base_rv = 1200um, req_rv = 200+400+800 = 1400um.
        // On fixed_via_1 (hv=400, hv_drill=200): base_rv = 1400um, req_rv = max(400+400, 200+300)+800 = 1600um.
        let (_, ty_1500) = geom.snap_point(Point::mm(5.0, 4.50));
        obs.begin_net(geom, &board, n_expand_dr);
        assert_eq!(obs.occ_via[geom.idx(tx, ty_1250, 0)], 1); // in [1200, 1400)
        assert_eq!(obs.occ_via[geom.idx(tx, ty_1500, 0)], 0); // >= 1400
        assert_eq!(obs.occ_via[geom.idx(tx, ty_1000, 0)], 1); // inner (< 1200), not double-stamped
        assert_eq!(obs.occ_via[geom.idx(v1x_1500, v1y, 0)], 1); // in [1400, 1600)
        assert_eq!(obs.occ_via[geom.idx(v1x_1750, v1y, 0)], 0); // >= 1600
        assert_eq!(obs.occ_via[geom.idx(v1x_1250, v1y, 0)], 1); // inner (< 1400), not double-stamped
        obs.end_net(geom, &board, n_expand_dr);

        // 7c. n_expand_all (trace_w=600 half=300, via_d=1000 half=500, via_drill=600 half=300):
        // On fixed_via_1: base_rt = 1100um, req_rt = 200+300+800 = 1300um!
        // At d=1250: occ_track becomes 1! At d=1000 (< base_rt=1100): stays 1 (not 2)! At d=1500 (>= 1300): 0!
        obs.begin_net(geom, &board, n_expand_all);
        assert_eq!(obs.occ_track[geom.idx(v1x_1000, v1y, 0)], 1);
        assert_eq!(obs.occ_track[geom.idx(v1x_1250, v1y, 0)], 1);
        assert_eq!(obs.occ_track[geom.idx(v1x_1500, v1y, 0)], 0);
        obs.end_net(geom, &board, n_expand_all);

        // 7d. Also verify begin_net on fixed_via_2 where base_rv uses hv_drill + base_v/2 > hv + base_v_drill/2:
        let mut obs_v2_mut =
            FixedCopperObstacles::new(geom, &board_v2, vec![], vec![fixed_via_2]).unwrap();
        // board_v2: base_v=800 (400), base_v_drill=300 (150); n_expand_v: active_v=1600 (800), active_v_drill=300 (150).
        // base_rv = max(250+150, 200+400)+800 = 1400um; req_rv = max(250+150, 200+800)+800 = 1800um.
        let (v2x_1750, _) = geom.snap_point(Point::mm(11.75, 8.0));
        let (v2x_2000, _) = geom.snap_point(Point::mm(12.00, 8.0));
        obs_v2_mut.begin_net(geom, &board_v2, n_expand_v);
        assert_eq!(obs_v2_mut.occ_via[geom.idx(v2x_1250, v2y, 0)], 1); // inner (< 1400), not 2!
        assert_eq!(obs_v2_mut.occ_via[geom.idx(v2x_1750, v2y, 0)], 1); // in [1400, 1800)
        assert_eq!(obs_v2_mut.occ_via[geom.idx(v2x_2000, v2y, 0)], 0); // >= 1800
        obs_v2_mut.end_net(geom, &board_v2, n_expand_v);

        // 7e. Verify `hv + base_v_drill/2` (`+` -> `-`) in both stamp_via_feature and begin_net:
        // fixed_via_wide: hv=500, hv_drill=200; base_v=600 (300), base_v_drill=600 (300), hole_c=800.
        // hv + base_v_drill/2 = 800 > hv_drill + base_v/2 = 500 -> base_rv = 1600um (mutated `+`->`-` gives 1300um!).
        // With n_expand_dr (via_drill=1000um -> 500): req_rv = 500+500+800 = 1800um.
        let mut board_wide = board.clone();
        board_wide.rules.via_drill = Nm::from_um(600);
        board_wide
            .nets
            .iter_mut()
            .find(|n| n.id == n_expand_dr)
            .unwrap()
            .via_drill = Some(Nm::from_um(1000));
        let fixed_via_wide = Via::standard(
            n_fixed,
            Point::mm(4.0, 8.0),
            Nm::from_um(1000),
            Nm::from_um(400),
            LayerId(0),
            LayerId(1),
        );
        let mut obs_w =
            FixedCopperObstacles::new(geom, &board_wide, vec![], vec![fixed_via_wide]).unwrap();
        // d = 1500um is in (1300, 1600): stamped in base (kills stamp_via_feature `+` -> `-`).
        assert_eq!(obs_w.occ_via[geom.idx(v1x_1500, v1y, 0)], 1);
        // Also verify is_point_blocked_by_fixed r2 (`d/2 + hv + min_hole_clr` `+` -> `-` and `*`):
        // fixed_via_wide has hv=500, hv_drill=200; probe_w=600 (half_p=300) => r1 = 300+200+800 = 1300um.
        // At d=1500um (v1x_1500, within q=300+800+500=1600um):
        // - probe_drill=500 (d/2=250) => r2 = 250+500+800 = 1550um > 1500um -> blocked (kills both `+` -> `-`)!
        // - probe_drill=400 (d/2=200) => r2 = 200+500+800 = 1500um == 1500um -> NOT blocked (kills both `+` -> `*`)!
        assert!(obs_w.is_point_blocked_by_fixed(
            geom,
            &board_wide,
            geom.idx(v1x_1500, v1y, 0),
            n_base,
            Nm::from_um(600),
            Some(Nm::from_um(500)),
            Nm::from_um(100),
        ));
        assert!(!obs_w.is_point_blocked_by_fixed(
            geom,
            &board_wide,
            geom.idx(v1x_1500, v1y, 0),
            n_base,
            Nm::from_um(600),
            Some(Nm::from_um(400)),
            Nm::from_um(100),
        ));
        obs_w.begin_net(geom, &board_wide, n_expand_dr);
        // Inner cell d=1500 (< 1600) must NOT be double-stamped (kills begin_net `+` -> `-`).
        assert_eq!(obs_w.occ_via[geom.idx(v1x_1500, v1y, 0)], 1);
        assert_eq!(obs_w.occ_via[geom.idx(v1x_1750, v1y, 0)], 1); // in [1600, 1800)
        obs_w.end_net(geom, &board_wide, n_expand_dr);
    }
}
