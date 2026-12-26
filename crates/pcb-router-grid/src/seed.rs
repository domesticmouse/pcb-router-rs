use pcb_core::distance::{point_to_segment_distance_nm, segment_to_segment_distance_nm};
use pcb_core::{
    Board, IndexedTrack, IndexedVia, NetId, Nm, Point, Rect, RouteError, Segment, Track, Via,
    resolve_layer_index, resolve_via_span_indices,
};

use crate::grid::{GridGeom, STATIC_VIA_BLOCKED};

/// Reference-counted obstacle grid for fixed copper (`locked_tracks`, `locked_vias`, and
/// non-ripupable `existing_tracks`/`existing_vias`) supporting per-net unstamping and overrides.
///
/// Allocates `0` bytes when there are no fixed tracks or vias (zero overhead on un-seeded boards).
pub(crate) struct FixedCopperObstacles {
    pub(crate) tracks: Vec<IndexedTrack>,
    pub(crate) vias: Vec<IndexedVia>,
    occ_track: Vec<u16>,
    occ_via: Vec<u16>,
    occ_slash: Vec<u16>,
    occ_bslash: Vec<u16>,
    temp_track: Vec<u32>,
    temp_via: Vec<u32>,
    temp_slash: Vec<u32>,
    temp_bslash: Vec<u32>,
}

/// Transient exact masks used when routing a neckdown net (`active_w < board.rules.trace_width`)
/// against fixed copper.
pub(crate) struct FixedTrackOverride {
    pub(crate) track: Vec<bool>,
    pub(crate) slash: Vec<bool>,
    pub(crate) bslash: Vec<bool>,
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
                occ_track: Vec::new(),
                occ_via: Vec::new(),
                occ_slash: Vec::new(),
                occ_bslash: Vec::new(),
                temp_track: Vec::new(),
                temp_via: Vec::new(),
                temp_slash: Vec::new(),
                temp_bslash: Vec::new(),
            });
        }

        let total = geom.total_cells();
        let mut obs = Self {
            tracks,
            vias,
            occ_track: vec![0; total],
            occ_via: vec![0; total],
            occ_slash: vec![0; total],
            occ_bslash: vec![0; total],
            temp_track: Vec::new(),
            temp_via: Vec::new(),
            temp_slash: Vec::new(),
            temp_bslash: Vec::new(),
        };

        let base_w = board.rules.trace_width;
        let base_v = board.rules.via_diameter;
        for i in 0..obs.tracks.len() {
            let t_net = obs.tracks[i].track.net;
            let clr = board.effective_clearance(Some(t_net), None);
            let seg = obs.tracks[i].track.segment();
            let hw = obs.tracks[i].track.width.half_f64();
            let l = obs.tracks[i].layer_idx;
            obs.stamp_track_feature(geom, seg, hw, l, base_w, base_v, clr, true);
        }
        for i in 0..obs.vias.len() {
            let v_net = obs.vias[i].via.net;
            let clr = board.effective_clearance(Some(v_net), None);
            let pos = obs.vias[i].via.position;
            let hv = obs.vias[i].via.diameter.half_f64();
            let lo = obs.vias[i].lo;
            let hi = obs.vias[i].hi;
            obs.stamp_via_feature(geom, pos, hv, lo, hi, base_w, base_v, clr, true);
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
        for iv in &self.vias {
            let block_dist = half_via_drill + iv.via.drill.half_f64() + 1.0;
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

    #[inline]
    pub(crate) fn is_track_blocked(
        &self,
        idx: usize,
        override_mask: Option<&FixedTrackOverride>,
    ) -> bool {
        if self.is_empty() {
            return false;
        }
        match override_mask {
            Some(m) => m.track[idx],
            None => self.occ_track[idx] > 0,
        }
    }

    #[inline]
    pub(crate) fn is_via_blocked(&self, idx: usize) -> bool {
        !self.is_empty() && self.occ_via[idx] > 0
    }

    #[inline]
    pub(crate) fn is_diag_blocked(
        &self,
        sq: usize,
        is_slash: bool,
        override_mask: Option<&FixedTrackOverride>,
    ) -> bool {
        if self.is_empty() {
            return false;
        }
        match override_mask {
            Some(m) => {
                if is_slash {
                    m.slash[sq]
                } else {
                    m.bslash[sq]
                }
            }
            None => {
                if is_slash {
                    self.occ_slash[sq] > 0
                } else {
                    self.occ_bslash[sq] > 0
                }
            }
        }
    }

    /// Exact clearance check for a Tier-2 off-grid pad stub against foreign fixed tracks and vias.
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
        for it in &self.tracks {
            if it.layer_idx != layer_idx || it.track.net == net_id {
                continue;
            }
            let req = half_t
                + it.track.width.half_f64()
                + board
                    .effective_clearance(Some(net_id), Some(it.track.net))
                    .0 as f64;
            if segment_to_segment_distance_nm(seg, it.track.segment()) < req {
                return false;
            }
        }
        for iv in &self.vias {
            if layer_idx < iv.lo || layer_idx > iv.hi || iv.via.net == net_id {
                continue;
            }
            let req = half_t
                + iv.via.diameter.half_f64()
                + board.effective_clearance(Some(net_id), Some(iv.via.net)).0 as f64;
            if point_to_segment_distance_nm(iv.via.position, seg) < req {
                return false;
            }
        }
        true
    }

    /// Unstamp `net_id`'s own fixed copper and apply per-net width/clearance overrides.
    pub(crate) fn begin_net(
        &mut self,
        geom: GridGeom,
        board: &Board,
        net_id: NetId,
    ) -> Option<FixedTrackOverride> {
        if self.is_empty() {
            return None;
        }
        debug_assert!(self.temp_track.is_empty());
        debug_assert!(self.temp_via.is_empty());
        debug_assert!(self.temp_slash.is_empty());
        debug_assert!(self.temp_bslash.is_empty());

        let base_w = board.rules.trace_width;
        let base_v = board.rules.via_diameter;

        // 1. Unstamp active net's own fixed tracks and vias.
        for i in 0..self.tracks.len() {
            if self.tracks[i].track.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let seg = self.tracks[i].track.segment();
                let hw = self.tracks[i].track.width.half_f64();
                let l = self.tracks[i].layer_idx;
                self.stamp_track_feature(geom, seg, hw, l, base_w, base_v, clr, false);
            }
        }
        for i in 0..self.vias.len() {
            if self.vias[i].via.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let pos = self.vias[i].via.position;
                let hv = self.vias[i].via.diameter.half_f64();
                let lo = self.vias[i].lo;
                let hi = self.vias[i].hi;
                self.stamp_via_feature(geom, pos, hv, lo, hi, base_w, base_v, clr, false);
            }
        }

        let active_w = board.effective_trace_width(net_id);
        let active_clr = board.effective_clearance(Some(net_id), None);
        let base_clr = board.rules.clearance;
        if active_w == base_w && active_clr <= base_clr {
            return None;
        }

        if active_w < base_w {
            let total = geom.total_cells();
            let mut ov = FixedTrackOverride {
                track: vec![false; total],
                slash: vec![false; total],
                bslash: vec![false; total],
            };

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
                let req_t = hw + active_w.half_f64() + eff_c.0 as f64;
                let base_rv = hw + base_v.half_f64() + base_c.0 as f64;
                let req_v = hw + base_v.half_f64() + eff_c.0 as f64;
                self.stamp_neckdown_feature(
                    geom,
                    &mut ov,
                    seg.bbox(),
                    l,
                    l,
                    req_t,
                    base_rv,
                    req_v,
                    |pt| point_to_segment_distance_nm(pt, seg),
                    |s| segment_to_segment_distance_nm(s, seg),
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
                let lo = self.vias[i].lo;
                let hi = self.vias[i].hi;
                let req_t = hv + active_w.half_f64() + eff_c.0 as f64;
                let base_rv = hv + base_v.half_f64() + base_c.0 as f64;
                let req_v = hv + base_v.half_f64() + eff_c.0 as f64;
                self.stamp_neckdown_feature(
                    geom,
                    &mut ov,
                    Rect::new(pos, pos),
                    lo,
                    hi,
                    req_t,
                    base_rv,
                    req_v,
                    |pt| pt.distance_nm(pos),
                    |s| point_to_segment_distance_nm(pos, s),
                );
            }
            return Some(ov);
        }

        // Wider trace_width and/or higher clearance: stamp positive outer annular rings.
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
            let base_rv = hw + base_v.half_f64() + base_c.0 as f64;
            let req_rv = hw + base_v.half_f64() + eff_c.0 as f64;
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
                |s| segment_to_segment_distance_nm(s, seg),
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
            let lo = self.vias[i].lo;
            let hi = self.vias[i].hi;
            let base_rt = hv + base_w.half_f64() + base_c.0 as f64;
            let req_rt = hv + active_w.half_f64() + eff_c.0 as f64;
            let base_rv = hv + base_v.half_f64() + base_c.0 as f64;
            let req_rv = hv + base_v.half_f64() + eff_c.0 as f64;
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
                |s| point_to_segment_distance_nm(pos, s),
            );
        }

        None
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
        for id in self.temp_slash.drain(..) {
            self.occ_slash[id as usize] = self.occ_slash[id as usize].saturating_sub(1);
        }
        for id in self.temp_bslash.drain(..) {
            self.occ_bslash[id as usize] = self.occ_bslash[id as usize].saturating_sub(1);
        }

        let base_w = board.rules.trace_width;
        let base_v = board.rules.via_diameter;
        for i in 0..self.tracks.len() {
            if self.tracks[i].track.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let seg = self.tracks[i].track.segment();
                let hw = self.tracks[i].track.width.half_f64();
                let l = self.tracks[i].layer_idx;
                self.stamp_track_feature(geom, seg, hw, l, base_w, base_v, clr, true);
            }
        }
        for i in 0..self.vias.len() {
            if self.vias[i].via.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let pos = self.vias[i].via.position;
                let hv = self.vias[i].via.diameter.half_f64();
                let lo = self.vias[i].lo;
                let hi = self.vias[i].hi;
                self.stamp_via_feature(geom, pos, hv, lo, hi, base_w, base_v, clr, true);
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
        clr: Nm,
        add: bool,
    ) {
        let req_t = half_w + base_w.half_f64() + clr.0 as f64;
        let req_v = half_w + base_v.half_f64() + clr.0 as f64;
        self.stamp_feature(
            geom,
            seg.bbox(),
            l,
            l,
            req_t,
            req_v,
            add,
            |pt| point_to_segment_distance_nm(pt, seg),
            |s| segment_to_segment_distance_nm(s, seg),
        );
    }

    #[expect(clippy::too_many_arguments)]
    fn stamp_via_feature(
        &mut self,
        geom: GridGeom,
        pos: Point,
        half_v: f64,
        lo: u8,
        hi: u8,
        base_w: Nm,
        base_v: Nm,
        clr: Nm,
        add: bool,
    ) {
        let req_t = half_v + base_w.half_f64() + clr.0 as f64;
        let req_v = half_v + base_v.half_f64() + clr.0 as f64;
        self.stamp_feature(
            geom,
            Rect::new(pos, pos),
            lo,
            hi,
            req_t,
            req_v,
            add,
            |pt| pt.distance_nm(pos),
            |s| point_to_segment_distance_nm(pos, s),
        );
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
        dist_seg: impl Fn(Segment) -> f64,
    ) {
        let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, req_t.max(req_v));
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = dist_pt(pt);
                let bt = d < req_t;
                let bv = d < req_v;
                let (bs, bb) = if x + 1 < geom.nx && y + 1 < geom.ny {
                    let p11 = geom.cell_point(x + 1, y + 1);
                    let p10 = geom.cell_point(x + 1, y);
                    let p01 = geom.cell_point(x, y + 1);
                    (
                        dist_seg(Segment::new(pt, p11)) < req_t,
                        dist_seg(Segment::new(p10, p01)) < req_t,
                    )
                } else {
                    (false, false)
                };
                for l in lo..=hi {
                    let id = geom.idx(x, y, l);
                    if bt {
                        apply_u16(&mut self.occ_track[id], add);
                    }
                    if bv {
                        apply_u16(&mut self.occ_via[id], add);
                    }
                    if bs {
                        apply_u16(&mut self.occ_slash[id], add);
                    }
                    if bb {
                        apply_u16(&mut self.occ_bslash[id], add);
                    }
                }
            }
        }
    }

    #[expect(clippy::too_many_arguments)]
    fn stamp_neckdown_feature(
        &mut self,
        geom: GridGeom,
        ov: &mut FixedTrackOverride,
        bbox: Rect,
        lo: u8,
        hi: u8,
        req_t: f64,
        base_rv: f64,
        req_v: f64,
        dist_pt: impl Fn(Point) -> f64,
        dist_seg: impl Fn(Segment) -> f64,
    ) {
        let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, req_t.max(req_v));
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = dist_pt(pt);
                let block_t = d < req_t;
                let ring_v = d >= base_rv && d < req_v;
                let (bs, bb) = if x + 1 < geom.nx && y + 1 < geom.ny {
                    let p11 = geom.cell_point(x + 1, y + 1);
                    let p10 = geom.cell_point(x + 1, y);
                    let p01 = geom.cell_point(x, y + 1);
                    (
                        dist_seg(Segment::new(pt, p11)) < req_t,
                        dist_seg(Segment::new(p10, p01)) < req_t,
                    )
                } else {
                    (false, false)
                };
                for l in lo..=hi {
                    let id = geom.idx(x, y, l);
                    if block_t {
                        ov.track[id] = true;
                    }
                    if ring_v {
                        self.occ_via[id] = self.occ_via[id].saturating_add(1);
                        self.temp_via.push(id as u32);
                    }
                    if bs {
                        ov.slash[id] = true;
                    }
                    if bb {
                        ov.bslash[id] = true;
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
        dist_seg: impl Fn(Segment) -> f64,
    ) {
        let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, req_rt.max(req_rv));
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = dist_pt(pt);
                let ring_t = d >= base_rt && d < req_rt;
                let ring_v = d >= base_rv && d < req_rv;
                let (rs, rb) = if x + 1 < geom.nx && y + 1 < geom.ny {
                    let p11 = geom.cell_point(x + 1, y + 1);
                    let p10 = geom.cell_point(x + 1, y);
                    let p01 = geom.cell_point(x, y + 1);
                    let ds = dist_seg(Segment::new(pt, p11));
                    let db = dist_seg(Segment::new(p10, p01));
                    (ds >= base_rt && ds < req_rt, db >= base_rt && db < req_rt)
                } else {
                    (false, false)
                };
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
                    if rs {
                        self.occ_slash[id] = self.occ_slash[id].saturating_add(1);
                        self.temp_slash.push(id as u32);
                    }
                    if rb {
                        self.occ_bslash[id] = self.occ_bslash[id].saturating_add(1);
                        self.temp_bslash.push(id as u32);
                    }
                }
            }
        }
    }

    pub(crate) fn heap_bytes(&self) -> usize {
        self.tracks.capacity() * std::mem::size_of::<IndexedTrack>()
            + self.vias.capacity() * std::mem::size_of::<IndexedVia>()
            + self.occ_track.capacity() * std::mem::size_of::<u16>()
            + self.occ_via.capacity() * std::mem::size_of::<u16>()
            + self.occ_slash.capacity() * std::mem::size_of::<u16>()
            + self.occ_bslash.capacity() * std::mem::size_of::<u16>()
            + self.temp_track.capacity() * std::mem::size_of::<u32>()
            + self.temp_via.capacity() * std::mem::size_of::<u32>()
            + self.temp_slash.capacity() * std::mem::size_of::<u32>()
            + self.temp_bslash.capacity() * std::mem::size_of::<u32>()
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
        Via {
            position: pos,
            diameter: diam,
            drill,
            start_layer: lo,
            end_layer: hi,
            net,
        }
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
        assert!(!obs.is_track_blocked(0, None));
        assert!(!obs.is_via_blocked(0));
        assert!(!obs.is_diag_blocked(0, true, None));
        assert!(!obs.is_diag_blocked(0, false, None));
        assert!(obs.is_stub_clear_of_fixed(
            Segment::new(Point::nm(0, 0), Point::nm(100_000, 0)),
            0,
            NetId(1),
            Nm(200_000),
            &board
        ));
        assert!(obs.begin_net(geom, &board, NetId(1)).is_none());
        obs.end_net(geom, &board, NetId(1));

        let mut flags = vec![0u8; geom.total_cells()];
        obs.stamp_drill_overlap_static_flags(geom, &board, &mut flags);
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

        // Track exact boundaries
        assert!(obs.is_track_blocked(geom.idx(6, 2, 0), None)); // 300k < 400k
        assert!(!obs.is_track_blocked(geom.idx(6, 1, 0), None)); // 400k == 400k
        assert!(obs.is_via_blocked(geom.idx(6, 10, 0))); // 500k < 600k
        assert!(!obs.is_via_blocked(geom.idx(6, 11, 0))); // 600k == 600k
        assert!(!obs.is_track_blocked(geom.idx(6, 5, 3), None));

        // Diagonal asymmetry for track (including left-side square where only p11=(x+1,y+1) is < req_t)
        assert!(obs.is_diag_blocked(geom.idx(10, 7, 0), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(10, 7, 0), false, None));
        assert!(!obs.is_diag_blocked(geom.idx(1, 7, 0), true, None));
        assert!(obs.is_diag_blocked(geom.idx(1, 7, 0), false, None));
        assert!(obs.is_diag_blocked(geom.idx(1, 4, 0), true, None));

        // Border cells must never be diag-blocked
        assert!(!obs.is_diag_blocked(geom.idx(14, 14, 0), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(14, 14, 0), false, None));
        assert!(!obs.is_diag_blocked(geom.idx(14, 13, 0), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(13, 14, 0), true, None));

        // Fixed via exact boundaries on layers 1..=2
        for l in 1..=2 {
            assert!(obs.is_track_blocked(geom.idx(11, 7, l), None));
            assert!(!obs.is_track_blocked(geom.idx(12, 7, l), None));
            assert!(obs.is_via_blocked(geom.idx(13, 7, l)));
            assert!(!obs.is_via_blocked(geom.idx(14, 7, l)));
        }
        assert!(!obs.is_track_blocked(geom.idx(7, 7, 3), None));
        assert!(obs.is_diag_blocked(geom.idx(11, 9, 1), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(11, 9, 1), false, None));
        assert!(!obs.is_diag_blocked(geom.idx(2, 9, 1), true, None));
        assert!(obs.is_diag_blocked(geom.idx(2, 9, 1), false, None));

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

        // begin_net / end_net for default-rule net 1
        let snap_t = obs.occ_track.clone();
        let snap_v = obs.occ_via.clone();
        let snap_s = obs.occ_slash.clone();
        let snap_b = obs.occ_bslash.clone();
        assert!(obs.begin_net(geom, &board, NetId(1)).is_none());
        assert!(!obs.is_track_blocked(geom.idx(6, 5, 0), None));
        assert!(!obs.is_via_blocked(geom.idx(6, 5, 0)));
        assert!(!obs.is_diag_blocked(geom.idx(10, 7, 0), true, None));
        assert!(!obs.is_track_blocked(geom.idx(7, 7, 1), None));
        assert!(!obs.is_via_blocked(geom.idx(7, 7, 1)));
        obs.end_net(geom, &board, NetId(1));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);
        assert_eq!(obs.occ_slash, snap_s);
        assert_eq!(obs.occ_bslash, snap_b);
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
        let snap_s = obs.occ_slash.clone();
        let snap_b = obs.occ_bslash.clone();

        // --- 1. Neckdown + HV (Net 2) ---
        let ov = obs
            .begin_net(geom, &board, NetId(2))
            .expect("neckdown net must return FixedTrackOverride");

        // Own copper at (23, 0) must NOT be blocked
        assert!(!obs.is_track_blocked(geom.idx(23, 0, 0), Some(&ov)));
        assert!(!obs.is_via_blocked(geom.idx(23, 0, 0)));
        assert!(!obs.is_track_blocked(geom.idx(23, 0, 1), Some(&ov)));
        assert!(!obs.is_via_blocked(geom.idx(23, 0, 1)));
        // Border cells around foreign tr1_border at (23, 23) must NEVER be diag-blocked
        assert!(!obs.is_diag_blocked(geom.idx(23, 23, 0), true, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(23, 23, 0), false, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(23, 22, 0), true, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(22, 23, 0), true, Some(&ov)));

        // Foreign track tr1 in neckdown override: req_t = 600k (exact 6 cells!)
        assert!(obs.is_track_blocked(geom.idx(8, 3, 0), Some(&ov))); // dy=5 (500k < 600k)
        assert!(!obs.is_track_blocked(geom.idx(8, 2, 0), Some(&ov))); // dy=6 (600k == 600k, kills `< -> <=`)
        assert_eq!(obs.occ_via[geom.idx(8, 13, 0)], 1);
        assert!(obs.is_via_blocked(geom.idx(8, 14, 0)));
        assert!(obs.is_via_blocked(geom.idx(8, 15, 0)));
        assert!(!obs.is_via_blocked(geom.idx(8, 16, 0)));
        // Exact `< -> <=` for both slash and bslash at dy=6 (square (8, 14): p00=(800k,1400k) & p10=(900k,1400k), dist=600k == 600k!)
        assert!(!obs.is_diag_blocked(geom.idx(8, 14, 0), true, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(8, 14, 0), false, Some(&ov)));
        // Left-side square (2, 7): p00=(200k,700k) dist=608k, p01=(200k,800k) dist=600k >= 600k, p11=(300k,800k) dist=500k < 600k -> kills p11 `x + 1 -> x * 1`!
        assert!(obs.is_diag_blocked(geom.idx(2, 7, 0), true, Some(&ov)));
        // Diagonal asymmetry for tr1 (req_t=600k): square (14, 11) slash p00=(1400k,1100k) dist=583.1k < 600k, bslash p01=(1400k,1200k) dist=640.3k >= 600k
        assert!(obs.is_diag_blocked(geom.idx(14, 11, 0), true, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(14, 11, 0), false, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(2, 11, 0), true, Some(&ov)));
        assert!(obs.is_diag_blocked(geom.idx(2, 11, 0), false, Some(&ov)));

        // Foreign via1 in neckdown override: req_t = 700k (exact 7 cells!)
        assert!(obs.is_track_blocked(geom.idx(14, 8, 1), Some(&ov))); // dx=6 (600k < 700k)
        assert!(!obs.is_track_blocked(geom.idx(15, 8, 1), Some(&ov))); // dx=7 (700k == 700k)
        assert_eq!(obs.occ_via[geom.idx(14, 8, 1)], 1);
        assert!(obs.is_via_blocked(geom.idx(15, 8, 1)));
        assert!(obs.is_via_blocked(geom.idx(16, 8, 1)));
        assert!(!obs.is_via_blocked(geom.idx(17, 8, 1)));
        assert!(obs.is_diag_blocked(geom.idx(13, 12, 1), true, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(13, 12, 1), false, Some(&ov)));
        assert!(!obs.is_diag_blocked(geom.idx(2, 12, 1), true, Some(&ov)));
        assert!(obs.is_diag_blocked(geom.idx(2, 12, 1), false, Some(&ov)));

        obs.end_net(geom, &board, NetId(2));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);
        assert_eq!(obs.occ_slash, snap_s);
        assert_eq!(obs.occ_bslash, snap_b);

        // --- 2. Wide trace (Net 3) ---
        assert!(obs.begin_net(geom, &board, NetId(3)).is_none());
        assert!(!obs.is_track_blocked(geom.idx(0, 23, 0), None));
        assert!(!obs.is_track_blocked(geom.idx(0, 23, 1), None));
        // tr1 ring [500k, 600k)
        assert_eq!(obs.occ_track[geom.idx(8, 12, 0)], 1); // dy=4 < 500k
        assert!(obs.is_track_blocked(geom.idx(8, 13, 0), None)); // dy=5 == 500k
        assert!(!obs.is_track_blocked(geom.idx(8, 14, 0), None)); // dy=6 == 600k
        // via1 ring [600k, 700k)
        assert!(obs.is_track_blocked(geom.idx(14, 8, 1), None)); // dx=6 == 600k
        assert!(!obs.is_track_blocked(geom.idx(15, 8, 1), None)); // dx=7 == 700k

        obs.end_net(geom, &board, NetId(3));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);
        assert_eq!(obs.occ_slash, snap_s);
        assert_eq!(obs.occ_bslash, snap_b);

        // --- 3. HV clearance only (Net 4) ---
        assert!(obs.begin_net(geom, &board, NetId(4)).is_none());
        // tr1: base_rt=500k, req_rt=700k; base_rv=600k, req_rv=800k
        assert_eq!(obs.occ_track[geom.idx(8, 12, 0)], 1); // dy=4 < 500k
        assert!(obs.is_track_blocked(geom.idx(8, 13, 0), None)); // dy=5 == 500k
        assert!(obs.is_track_blocked(geom.idx(8, 14, 0), None)); // dy=6 == 600k
        assert!(!obs.is_track_blocked(geom.idx(8, 15, 0), None)); // dy=7 == 700k
        assert_eq!(obs.occ_via[geom.idx(8, 13, 0)], 1); // dy=5 < 600k
        assert!(obs.is_via_blocked(geom.idx(8, 14, 0))); // dy=6 == 600k
        assert!(obs.is_via_blocked(geom.idx(8, 15, 0))); // dy=7 == 700k
        assert!(!obs.is_via_blocked(geom.idx(8, 16, 0))); // dy=8 == 800k
        // Exact `< -> <=` for both slash and bslash at dy=7 (square (8, 15): ds=700k, db=700k == req_rt!)
        assert!(!obs.is_diag_blocked(geom.idx(8, 15, 0), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(8, 15, 0), false, None));
        // Left-side square (1, 7): p00=(100k,700k) dist=707k, p01=(100k,800k) dist=700k >= 700k, p11=(200k,800k) dist=600k in [500k,700k) -> kills p11 `x + 1 -> x * 1`!
        assert!(obs.is_diag_blocked(geom.idx(1, 7, 0), true, None));
        // Diagonal asymmetry for tr1 [500k, 700k): square (14, 12) slash p00=(1400k,1200k) dist=640.3k < 700k, bslash p01=(1400k,1300k) dist=707.1k >= 700k
        assert!(obs.is_diag_blocked(geom.idx(14, 12, 0), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(14, 12, 0), false, None));
        assert!(!obs.is_diag_blocked(geom.idx(2, 12, 0), true, None));
        assert!(obs.is_diag_blocked(geom.idx(2, 12, 0), false, None));
        // Border cells around foreign tr1_border at (23, 23) must NEVER be diag-blocked
        // (including at distance 600k in the annular ring [500k, 700k) along both x=nx-1 and y=ny-1!)
        assert!(!obs.is_diag_blocked(geom.idx(23, 23, 0), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(23, 23, 0), false, None));
        assert!(!obs.is_diag_blocked(geom.idx(23, 17, 0), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(17, 23, 0), true, None));

        // via1: base_rt=600k, req_rt=800k; base_rv=700k, req_rv=900k
        assert_eq!(obs.occ_track[geom.idx(13, 8, 1)], 1); // dx=5 < 600k
        assert!(obs.is_track_blocked(geom.idx(14, 8, 1), None)); // dx=6 == 600k
        assert!(obs.is_track_blocked(geom.idx(15, 8, 1), None)); // dx=7 == 700k
        assert!(!obs.is_track_blocked(geom.idx(16, 8, 1), None)); // dx=8 == 800k
        assert_eq!(obs.occ_via[geom.idx(14, 8, 1)], 1); // dx=6 < 700k
        assert!(obs.is_via_blocked(geom.idx(15, 8, 1))); // dx=7 == 700k
        assert!(obs.is_via_blocked(geom.idx(16, 8, 1))); // dx=8 == 800k
        assert!(!obs.is_via_blocked(geom.idx(17, 8, 1))); // dx=9 == 900k
        // Diagonal asymmetry for via1 [600k, 800k): square (14, 13) slash p00=(1400k,1300k) dist=781.0k < 800k, bslash p01=(1400k,1400k) dist=848.5k >= 800k
        assert!(obs.is_diag_blocked(geom.idx(14, 13, 1), true, None));
        assert!(!obs.is_diag_blocked(geom.idx(14, 13, 1), false, None));
        assert!(!obs.is_diag_blocked(geom.idx(1, 13, 1), true, None));
        assert!(obs.is_diag_blocked(geom.idx(1, 13, 1), false, None));

        obs.end_net(geom, &board, NetId(4));
        assert_eq!(obs.occ_track, snap_t);
        assert_eq!(obs.occ_via, snap_v);
        assert_eq!(obs.occ_slash, snap_s);
        assert_eq!(obs.occ_bslash, snap_b);
    }
}
