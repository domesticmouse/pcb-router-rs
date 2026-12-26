use pcb_core::distance::{
    pad_to_pad_distance_nm, pad_to_polygon_distance_nm, point_to_pad_distance_nm,
    point_to_polygon_boundary_distance_nm, point_to_polygon_distance_nm,
    point_to_segment_distance_nm, segment_to_pad_distance_nm, segment_to_polygon_distance_nm,
    segment_to_segment_distance_nm,
};
use pcb_core::{
    Board, FilledPolygon, LayerId, NetId, Nm, Pad, PadConnection, PlaneTrunk, Point, Rect,
    RouteError, Segment, Track, Via,
};

use crate::astar::CONTACT_EPS_NM;
use crate::grid::{GridGeom, STATIC_VIA_BLOCKED};

/// Resolve a `LayerId` to its stackup index in `board.layers`.
pub(crate) fn resolve_layer_index(board: &Board, layer_id: LayerId) -> Result<u8, RouteError> {
    board
        .layers
        .iter()
        .position(|l| l.id == layer_id)
        .map(|idx| idx as u8)
        .ok_or_else(|| {
            RouteError::InvalidBoard(format!(
                "RouteSeed references unknown copper layer {layer_id}"
            ))
        })
}

/// Resolve a via's inclusive stackup layer index range `(lo, hi)`.
pub(crate) fn resolve_via_span_indices(board: &Board, via: &Via) -> Result<(u8, u8), RouteError> {
    let a = resolve_layer_index(board, via.start_layer)?;
    let b = resolve_layer_index(board, via.end_layer)?;
    Ok((a.min(b), a.max(b)))
}

/// Returns `true` when `pt` lies inside `fp.outer` and outside every interior hole of `fp`.
#[inline]
pub(crate) fn filled_polygon_contains_point(fp: &FilledPolygon, pt: Point) -> bool {
    fp.outer.contains_point(pt) && !fp.holes.iter().any(|h| h.contains_point(pt))
}

/// Filled-region distance in nm from `pt` to a hole-aware [`FilledPolygon`].
pub(crate) fn point_to_filled_polygon_distance_nm(pt: Point, fp: &FilledPolygon) -> f64 {
    if !fp.outer.contains_point(pt) {
        return point_to_polygon_distance_nm(pt, &fp.outer);
    }
    for hole in &fp.holes {
        if hole.contains_point(pt) {
            return point_to_polygon_boundary_distance_nm(pt, hole);
        }
    }
    0.0
}

/// Returns `true` if a pad achieves **Electrical Contact** (`<= CONTACT_EPS_NM`) with `fp`.
pub(crate) fn pad_contacts_filled_polygon(pad: &Pad, fp: &FilledPolygon) -> bool {
    if filled_polygon_contains_point(fp, pad.position) {
        return true;
    }
    if let Some(hole) = fp.holes.iter().find(|h| h.contains_point(pad.position)) {
        // Center is inside an interior hole: contact if pad copper reaches the hole perimeter.
        let best = hole
            .edges()
            .map(|edge| segment_to_pad_distance_nm(edge, pad))
            .fold(f64::INFINITY, f64::min);
        return best <= CONTACT_EPS_NM;
    }
    pad_to_polygon_distance_nm(pad, &fp.outer) <= CONTACT_EPS_NM
}

/// Returns `true` if a track achieves **Electrical Contact** (`<= CONTACT_EPS_NM`) with `fp`.
pub(crate) fn track_contacts_filled_polygon(track: &Track, fp: &FilledPolygon) -> bool {
    let seg = track.segment();
    let half_w = track.width.half_f64();
    if let Some(hole) = fp.holes.iter().find(|h| h.contains_point(seg.start)) {
        let best = hole
            .edges()
            .map(|edge| segment_to_segment_distance_nm(seg, edge))
            .fold(f64::INFINITY, f64::min);
        return best - half_w <= CONTACT_EPS_NM;
    }
    segment_to_polygon_distance_nm(seg, &fp.outer) - half_w <= CONTACT_EPS_NM
}

/// Returns `true` if a via achieves **Electrical Contact** (`<= CONTACT_EPS_NM`) with `fp`.
pub(crate) fn via_contacts_filled_polygon(via: &Via, fp: &FilledPolygon) -> bool {
    point_to_filled_polygon_distance_nm(via.position, fp) - via.diameter.half_f64()
        <= CONTACT_EPS_NM
}

/// Fixed track with its resolved stackup layer index.
#[derive(Clone, Debug)]
pub(crate) struct IndexedTrack {
    pub(crate) track: Track,
    pub(crate) layer_idx: u8,
}

/// Fixed via with its resolved inclusive stackup layer span `(lo, hi)`.
#[derive(Clone, Debug)]
pub(crate) struct IndexedVia {
    pub(crate) via: Via,
    pub(crate) lo: u8,
    pub(crate) hi: u8,
}

/// Validated **Plane Trunk** with its resolved stackup layer index.
#[derive(Clone, Debug)]
pub(crate) struct IndexedPlaneTrunk {
    pub(crate) trunk: PlaneTrunk,
    pub(crate) layer_idx: u8,
}

/// A connected component of a net prior to routing, aggregating pads, same-net fixed copper,
/// and any contacted **Plane Trunks**.
#[derive(Clone, Debug)]
pub(crate) struct SeededComponent {
    /// Local indices into the net's `pad_indices` slice.
    pub(crate) local_pads: Vec<usize>,
    /// Indices into `FixedCopperObstacles::tracks` belonging to this component.
    pub(crate) fixed_track_indices: Vec<usize>,
    /// Indices into `FixedCopperObstacles::vias` belonging to this component.
    pub(crate) fixed_via_indices: Vec<usize>,
    /// Indices into `GridEngine::plane_trunks` belonging to this component.
    pub(crate) trunk_indices: Vec<usize>,
}

/// Group all pads, same-net fixed tracks/vias, and same-net **Plane Trunks** of `net_id` into
/// electrically connected components (keeping only components that contain at least one pad).
#[expect(clippy::too_many_arguments)]
pub(crate) fn build_net_components(
    board: &Board,
    net_id: NetId,
    pads: &[&Pad],
    fixed_tracks: &[IndexedTrack],
    fixed_vias: &[IndexedVia],
    plane_trunks: &[IndexedPlaneTrunk],
    extra_tracks: &[Track],
    extra_vias: &[Via],
) -> Vec<SeededComponent> {
    let p_count = pads.len();
    let net_ft: Vec<usize> = fixed_tracks
        .iter()
        .enumerate()
        .filter(|(_, it)| it.track.net == net_id)
        .map(|(i, _)| i)
        .collect();
    let net_fv: Vec<usize> = fixed_vias
        .iter()
        .enumerate()
        .filter(|(_, iv)| iv.via.net == net_id)
        .map(|(i, _)| i)
        .collect();
    let net_trunks: Vec<usize> = plane_trunks
        .iter()
        .enumerate()
        .filter(|(_, pt)| pt.trunk.net == net_id)
        .map(|(i, _)| i)
        .collect();

    let ft_count = net_ft.len();
    let fv_count = net_fv.len();
    let tr_count = net_trunks.len();
    let et_count = extra_tracks.len();
    let ev_count = extra_vias.len();

    let ft_off = p_count;
    let fv_off = ft_off + ft_count;
    let tr_off = fv_off + fv_count;
    let et_off = tr_off + tr_count;
    let ev_off = et_off + et_count;
    let total_nodes = ev_off + ev_count;

    let mut parent: Vec<usize> = (0..total_nodes).collect();
    let find = |parent: &mut [usize], mut x: usize| -> usize {
        for _ in 0..parent.len() {
            let p = parent[x];
            if p == x {
                return x;
            }
            parent[x] = parent[p];
            x = p;
        }
        x
    };
    let union = |parent: &mut [usize], a: usize, b: usize| {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            parent[rb] = ra;
        }
    };

    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let pad_bboxes: Vec<Rect> = pads.iter().map(|p| p.bbox().expand(eps)).collect();

    // 1. Pad <-> Pad
    for i in 0..p_count {
        for j in 0..i {
            if pad_bboxes[i].intersects(pad_bboxes[j])
                && pads[i].layers.intersects(&pads[j].layers, &board.layers)
                && pad_to_pad_distance_nm(pads[i], pads[j]) <= CONTACT_EPS_NM
            {
                union(&mut parent, i, j);
            }
        }
    }

    // Collect all tracks (fixed + extra) and all vias (fixed + extra) with their DSU node ids.
    let mut all_tracks: Vec<(&Track, usize)> = Vec::with_capacity(ft_count + et_count);
    for (local_i, &global_i) in net_ft.iter().enumerate() {
        all_tracks.push((&fixed_tracks[global_i].track, ft_off + local_i));
    }
    for (local_i, tr) in extra_tracks.iter().enumerate() {
        all_tracks.push((tr, et_off + local_i));
    }
    let mut all_vias: Vec<(&Via, usize)> = Vec::with_capacity(fv_count + ev_count);
    for (local_i, &global_i) in net_fv.iter().enumerate() {
        all_vias.push((&fixed_vias[global_i].via, fv_off + local_i));
    }
    for (local_i, v) in extra_vias.iter().enumerate() {
        all_vias.push((v, ev_off + local_i));
    }

    // 2. Pad <-> Track
    for &(tr, tn) in &all_tracks {
        let seg = tr.segment();
        let half_w = tr.width.half_f64();
        let tbox = seg.bbox().expand(tr.width.half() + eps);
        for pi in 0..p_count {
            if pad_bboxes[pi].intersects(tbox)
                && pads[pi].layers.contains(tr.layer)
                && segment_to_pad_distance_nm(seg, pads[pi]) - half_w <= CONTACT_EPS_NM
            {
                union(&mut parent, pi, tn);
            }
        }
    }

    // 3. Pad <-> Via
    for &(v, vn) in &all_vias {
        let half_v = v.diameter.half_f64();
        let vbox = Rect::from_center_size(v.position, v.diameter, v.diameter).expand(eps);
        for pi in 0..p_count {
            let shared_layer = pads[pi].drill.is_some()
                || board
                    .layers
                    .iter()
                    .any(|l| pads[pi].layers.contains(l.id) && v.spans_layer(l.id));
            if shared_layer
                && pad_bboxes[pi].intersects(vbox)
                && point_to_pad_distance_nm(v.position, pads[pi]) - half_v <= CONTACT_EPS_NM
            {
                union(&mut parent, pi, vn);
            }
        }
    }

    // 4. Track <-> Track
    for i in 0..all_tracks.len() {
        let (ta, na) = all_tracks[i];
        let sa = ta.segment();
        let ha = ta.width.half_f64();
        for &(tb, nb) in &all_tracks[..i] {
            if ta.layer != tb.layer {
                continue;
            }
            let sb = tb.segment();
            if segment_to_segment_distance_nm(sa, sb) - ha - tb.width.half_f64() <= CONTACT_EPS_NM {
                union(&mut parent, na, nb);
            }
        }
    }

    // 5. Track <-> Via
    for &(tr, tn) in &all_tracks {
        let seg = tr.segment();
        let hw = tr.width.half_f64();
        for &(v, vn) in &all_vias {
            if !v.spans_layer(tr.layer) {
                continue;
            }
            if point_to_segment_distance_nm(v.position, seg) - hw - v.diameter.half_f64()
                <= CONTACT_EPS_NM
            {
                union(&mut parent, tn, vn);
            }
        }
    }

    // 6. Via <-> Via
    for i in 0..all_vias.len() {
        let (va, na) = all_vias[i];
        for &(vb, nb) in &all_vias[..i] {
            if va.spans_overlap(vb)
                && va.position.distance_nm(vb.position)
                    - va.diameter.half_f64()
                    - vb.diameter.half_f64()
                    <= CONTACT_EPS_NM
            {
                union(&mut parent, na, nb);
            }
        }
    }

    // 7. PlaneTrunk contacts (Pad, Track, Via)
    for (local_ti, &trunk_idx) in net_trunks.iter().enumerate() {
        let trunk = &plane_trunks[trunk_idx].trunk;
        let tn = tr_off + local_ti;

        for (pi, &pad) in pads.iter().enumerate() {
            if pad.zone_connect == Some(PadConnection::None) {
                continue;
            }
            if !(pad.layers.contains(trunk.layer) || pad.drill.is_some()) {
                continue;
            }
            if trunk
                .polygons
                .iter()
                .any(|fp| pad_contacts_filled_polygon(pad, fp))
            {
                union(&mut parent, pi, tn);
            }
        }
        for &(tr, tr_node) in &all_tracks {
            if tr.layer == trunk.layer
                && trunk
                    .polygons
                    .iter()
                    .any(|fp| track_contacts_filled_polygon(tr, fp))
            {
                union(&mut parent, tr_node, tn);
            }
        }
        for &(v, v_node) in &all_vias {
            if v.spans_layer(trunk.layer)
                && trunk
                    .polygons
                    .iter()
                    .any(|fp| via_contacts_filled_polygon(v, fp))
            {
                union(&mut parent, v_node, tn);
            }
        }
    }

    // Group into components containing at least one pad.
    let mut root_to_comp: Vec<(usize, SeededComponent)> = Vec::new();
    for pi in 0..p_count {
        let r = find(&mut parent, pi);
        if let Some((_, comp)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            comp.local_pads.push(pi);
        } else {
            root_to_comp.push((
                r,
                SeededComponent {
                    local_pads: vec![pi],
                    fixed_track_indices: Vec::new(),
                    fixed_via_indices: Vec::new(),
                    trunk_indices: Vec::new(),
                },
            ));
        }
    }

    for (local_i, &global_i) in net_ft.iter().enumerate() {
        let r = find(&mut parent, ft_off + local_i);
        if let Some((_, comp)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            comp.fixed_track_indices.push(global_i);
        }
    }
    for (local_i, &global_i) in net_fv.iter().enumerate() {
        let r = find(&mut parent, fv_off + local_i);
        if let Some((_, comp)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            comp.fixed_via_indices.push(global_i);
        }
    }
    for (local_i, &global_i) in net_trunks.iter().enumerate() {
        let r = find(&mut parent, tr_off + local_i);
        if let Some((_, comp)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            comp.trunk_indices.push(global_i);
        }
    }

    root_to_comp.into_iter().map(|(_, comp)| comp).collect()
}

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
    use pcb_core::{DesignRules, Layer, LayerRole, LayerSet, Net, PadId, PadShape, Polygon};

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

    fn make_rect_poly(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
        Polygon::from_rect(Rect::new(Point::nm(x0, y0), Point::nm(x1, y1)))
    }

    fn make_smd_pad(pos: Point, diam: Nm, layer: LayerId, net: NetId) -> Pad {
        Pad {
            id: PadId(0),
            name: "P".into(),
            position: pos,
            shape: PadShape::Circle { diameter: diam },
            rotation_mdeg: 0,
            layers: LayerSet::Single(layer),
            drill: None,
            net: Some(net),
            zone_connect: None,
        }
    }

    fn make_tht_pad(pos: Point, diam: Nm, net: NetId) -> Pad {
        Pad {
            id: PadId(0),
            name: "P".into(),
            position: pos,
            shape: PadShape::Circle { diameter: diam },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            drill: Some(Nm::from_mm(0.3)),
            net: Some(net),
            zone_connect: None,
        }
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
    fn resolve_layer_and_via_span_indices_cover_ordering_and_errors() {
        let board = make_4layer_board();
        assert_eq!(resolve_layer_index(&board, F_CU).unwrap(), 0);
        assert_eq!(resolve_layer_index(&board, IN1_CU).unwrap(), 1);
        assert_eq!(resolve_layer_index(&board, IN2_CU).unwrap(), 2);
        assert_eq!(resolve_layer_index(&board, B_CU).unwrap(), 3);
        assert!(resolve_layer_index(&board, LayerId(99)).is_err());

        let v_fwd = make_via(
            Point::nm(0, 0),
            Nm(600_000),
            Nm(300_000),
            IN1_CU,
            B_CU,
            NetId(1),
        );
        assert_eq!(resolve_via_span_indices(&board, &v_fwd).unwrap(), (1, 3));

        let v_rev = make_via(
            Point::nm(0, 0),
            Nm(600_000),
            Nm(300_000),
            B_CU,
            IN2_CU,
            NetId(1),
        );
        assert_eq!(resolve_via_span_indices(&board, &v_rev).unwrap(), (2, 3));

        let v_same = make_via(
            Point::nm(0, 0),
            Nm(600_000),
            Nm(300_000),
            IN1_CU,
            IN1_CU,
            NetId(1),
        );
        assert_eq!(resolve_via_span_indices(&board, &v_same).unwrap(), (1, 1));

        let v_bad_start = make_via(
            Point::nm(0, 0),
            Nm(600_000),
            Nm(300_000),
            LayerId(99),
            B_CU,
            NetId(1),
        );
        assert!(resolve_via_span_indices(&board, &v_bad_start).is_err());

        let v_bad_end = make_via(
            Point::nm(0, 0),
            Nm(600_000),
            Nm(300_000),
            F_CU,
            LayerId(99),
            NetId(1),
        );
        assert!(resolve_via_span_indices(&board, &v_bad_end).is_err());
    }

    #[test]
    fn filled_polygon_geometry_and_contact_helpers() {
        let fp = FilledPolygon {
            outer: make_rect_poly(0, 0, 10_000_000, 10_000_000),
            holes: vec![make_rect_poly(2_000_000, 2_000_000, 4_000_000, 4_000_000)],
        };

        // filled_polygon_contains_point
        assert!(filled_polygon_contains_point(
            &fp,
            Point::nm(1_000_000, 1_000_000)
        ));
        assert!(!filled_polygon_contains_point(
            &fp,
            Point::nm(3_000_000, 3_000_000)
        ));
        assert!(!filled_polygon_contains_point(
            &fp,
            Point::nm(-1_000_000, 5_000_000)
        ));

        // point_to_filled_polygon_distance_nm
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::nm(1_000_000, 1_000_000), &fp),
            0.0
        );
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::nm(-500_000, 5_000_000), &fp),
            500_000.0
        );
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::nm(3_000_000, 3_000_000), &fp),
            1_000_000.0
        );

        // pad_contacts_filled_polygon
        let pad_inside = make_smd_pad(Point::nm(1_000_000, 1_000_000), Nm(200_000), F_CU, NetId(1));
        assert!(pad_contacts_filled_polygon(&pad_inside, &fp));

        let pad_hole_touch = make_smd_pad(
            Point::nm(3_000_000, 3_000_000),
            Nm(2_000_000),
            F_CU,
            NetId(1),
        );
        assert!(pad_contacts_filled_polygon(&pad_hole_touch, &fp));

        let pad_hole_miss = make_smd_pad(
            Point::nm(3_000_000, 3_000_000),
            Nm(1_000_000),
            F_CU,
            NetId(1),
        );
        assert!(!pad_contacts_filled_polygon(&pad_hole_miss, &fp));

        let pad_outer_touch = make_smd_pad(
            Point::nm(-500_000, 5_000_000),
            Nm(1_000_000),
            F_CU,
            NetId(1),
        );
        assert!(pad_contacts_filled_polygon(&pad_outer_touch, &fp));

        let pad_outer_miss = make_smd_pad(
            Point::nm(-1_000_000, 5_000_000),
            Nm(1_000_000),
            F_CU,
            NetId(1),
        );
        assert!(!pad_contacts_filled_polygon(&pad_outer_miss, &fp));

        // track_contacts_filled_polygon
        let tr_start_in = make_track(
            Point::nm(1_000_000, 1_000_000),
            Point::nm(-2_000_000, 1_000_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        assert!(track_contacts_filled_polygon(&tr_start_in, &fp));

        let tr_end_in = make_track(
            Point::nm(-2_000_000, 1_000_000),
            Point::nm(1_000_000, 1_000_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        assert!(track_contacts_filled_polygon(&tr_end_in, &fp));

        // Inside hole: dist to hole edge is 500_001 nm, half_w = 500_000 nm -> diff = 1.0 <= 1.0
        // (while 500_001 / 500_000 = 1.000002 > 1.0, killing `-` -> `/` and `+`).
        let tr_hole_touch = make_track(
            Point::nm(2_500_001, 2_600_000),
            Point::nm(2_500_001, 3_400_000),
            Nm(1_000_000),
            F_CU,
            NetId(1),
        );
        assert!(track_contacts_filled_polygon(&tr_hole_touch, &fp));

        let tr_hole_miss = make_track(
            Point::nm(2_900_000, 3_000_000),
            Point::nm(3_100_000, 3_000_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        assert!(!track_contacts_filled_polygon(&tr_hole_miss, &fp));

        // Outside outer: dist = 11 nm, half_w = 1 nm -> diff = 10.0 <= 10.0
        // (while 11.0 / 1.0 = 11.0 > 10.0, killing `-` -> `/` and `+`).
        let tr_outer_touch = make_track(
            Point::nm(-11, 2_000_000),
            Point::nm(-11, 8_000_000),
            Nm(2),
            F_CU,
            NetId(1),
        );
        assert!(track_contacts_filled_polygon(&tr_outer_touch, &fp));

        let tr_outer_miss = make_track(
            Point::nm(-2_000_000, 2_000_000),
            Point::nm(-2_000_000, 8_000_000),
            Nm(200_000),
            F_CU,
            NetId(1),
        );
        assert!(!track_contacts_filled_polygon(&tr_outer_miss, &fp));

        // via_contacts_filled_polygon: dist = 500_001 nm, half_v = 500_000 nm
        let via_touch = make_via(
            Point::nm(-500_001, 5_000_000),
            Nm(1_000_000),
            Nm(300_000),
            F_CU,
            B_CU,
            NetId(1),
        );
        assert!(via_contacts_filled_polygon(&via_touch, &fp));

        let via_miss = make_via(
            Point::nm(-2_000_000, 5_000_000),
            Nm(600_000),
            Nm(300_000),
            F_CU,
            B_CU,
            NetId(1),
        );
        assert!(!via_contacts_filled_polygon(&via_miss, &fp));
    }

    #[test]
    fn build_net_components_all_contact_paths_and_boundaries() {
        let board = make_4layer_board();
        let net = NetId(1);
        let foreign = NetId(2);

        let pad0 = make_smd_pad(Point::nm(0, 0), Nm(1_000_000), F_CU, net);
        let pad1 = make_smd_pad(Point::nm(1_000_000, 0), Nm(1_000_000), F_CU, net);
        // THT pad on F.Cu only (not In2.Cu in LayerSet, so drill.is_some() bridges to In2.Cu trunk).
        let mut pad2 = make_tht_pad(Point::nm(10_000_000, 10_000_000), Nm(800_000), net);
        pad2.layers = LayerSet::Single(F_CU);
        // SMD pad on In2.Cu contacting FixedVia2 at exact eps=1nm:
        let pad3 = make_smd_pad(
            Point::nm(14_000_000, 10_000_000),
            Nm(1_000_000),
            IN2_CU,
            net,
        );

        // Component B: Pad4 on F.Cu with zone_connect = None inside a PlaneTrunk on F.Cu
        let mut pad4 = make_smd_pad(Point::nm(18_000_000, 18_000_000), Nm(800_000), F_CU, net);
        pad4.zone_connect = Some(PadConnection::None);

        // Component C: Pad5 on F.Cu at (0, 10mm), radius 500_000.
        let pad5 = make_smd_pad(Point::nm(0, 10_000_000), Nm(1_000_000), F_CU, net);

        // Foreign fixed track at index 0 so global_i != local_i.
        let ft_foreign = IndexedTrack {
            track: make_track(
                Point::nm(0, 0),
                Point::nm(10_000_000, 10_000_000),
                Nm(400_000),
                F_CU,
                foreign,
            ),
            layer_idx: 0,
        };
        // FixedTrack1 (net 1, F.Cu): touches pad1 at exact eps=1nm!
        let ft1 = IndexedTrack {
            track: make_track(
                Point::nm(1_600_001, 0),
                Point::nm(3_000_000, 0),
                Nm(200_000),
                F_CU,
                net,
            ),
            layer_idx: 0,
        };
        // FixedTrack2 (net 1, In2.Cu): touches PlaneTrunk1 (In2.Cu)
        let ft2 = IndexedTrack {
            track: make_track(
                Point::nm(10_000_000, 11_000_000),
                Point::nm(12_000_000, 11_000_000),
                Nm(200_000),
                IN2_CU,
                net,
            ),
            layer_idx: 2,
        };
        // Unattached fixed track on net 1, wrong layer (B.Cu) right over pad4 and pad5.
        let ft_wrong_layer = IndexedTrack {
            track: make_track(
                Point::nm(0, 10_000_000),
                Point::nm(10_000_000, 10_000_000),
                Nm(200_000),
                B_CU,
                net,
            ),
            layer_idx: 3,
        };
        // Unattached fixed track on net 1, F.Cu, bbox intersects pad5 but Euclidean dist > half_w + eps.
        let ft_bbox_miss = IndexedTrack {
            track: make_track(
                Point::nm(460_000, 10_460_000),
                Point::nm(900_000, 10_460_000),
                Nm(100_000),
                F_CU,
                net,
            ),
            layer_idx: 0,
        };
        // Unattached fixed track on net 1, F.Cu, over PlaneTrunk1 (In2.Cu) — wrong layer for trunk.
        let ft_trunk_wrong_layer = IndexedTrack {
            track: make_track(
                Point::nm(9_500_000, 9_500_000),
                Point::nm(9_600_000, 9_500_000),
                Nm(100_000),
                F_CU,
                net,
            ),
            layer_idx: 0,
        };

        // ExtraTrack0 (net 1, F.Cu): touches ft1 at exact eps=1nm!
        let et0 = make_track(
            Point::nm(3_200_001, 0),
            Point::nm(5_000_000, 0),
            Nm(200_000),
            F_CU,
            net,
        );

        // Foreign fixed via at index 0 so global_i != local_i.
        let fv_foreign = IndexedVia {
            via: make_via(
                Point::nm(0, 0),
                Nm(400_000),
                Nm(200_000),
                F_CU,
                B_CU,
                foreign,
            ),
            lo: 0,
            hi: 3,
        };
        // FixedVia1 (net 1, F.Cu..In1.Cu): touches et0 at exact eps=1nm!
        let fv1 = IndexedVia {
            via: make_via(
                Point::nm(5_300_001, 0),
                Nm(400_000),
                Nm(200_000),
                F_CU,
                IN1_CU,
                net,
            ),
            lo: 0,
            hi: 1,
        };
        // FixedVia2 (net 1, In2.Cu..B.Cu): contacts pad3 at exact eps=1nm and PlaneTrunk1.
        let fv2 = IndexedVia {
            via: make_via(
                Point::nm(13_299_999, 10_000_000),
                Nm(400_000),
                Nm(200_000),
                IN2_CU,
                B_CU,
                net,
            ),
            lo: 2,
            hi: 3,
        };
        // Unattached fixed via on net 1, wrong span (In1.Cu..In2.Cu) over pad5 (F.Cu).
        let fv_wrong_span = IndexedVia {
            via: make_via(
                Point::nm(0, 10_000_000),
                Nm(400_000),
                Nm(200_000),
                IN1_CU,
                IN2_CU,
                net,
            ),
            lo: 1,
            hi: 2,
        };
        // Unattached fixed via on net 1, F.Cu..In1.Cu, over PlaneTrunk1 (In2.Cu) — wrong span for trunk.
        let fv_trunk_wrong_span = IndexedVia {
            via: make_via(
                Point::nm(9_500_000, 10_500_000),
                Nm(400_000),
                Nm(200_000),
                F_CU,
                IN1_CU,
                net,
            ),
            lo: 0,
            hi: 1,
        };
        // Unattached fixed via on net 1, F.Cu..F.Cu, bbox intersects pad5 but Euclidean dist > half_v + eps.
        let fv_bbox_miss = IndexedVia {
            via: make_via(
                Point::nm(460_000, 9_540_000),
                Nm(100_000),
                Nm(50_000),
                F_CU,
                F_CU,
                net,
            ),
            lo: 0,
            hi: 0,
        };
        // Unattached fixed via at exact same XY as fv1, but disjoint span (B.Cu..B.Cu vs F.Cu..In1.Cu and In1.Cu..In2.Cu).
        let fv_disjoint_span = IndexedVia {
            via: make_via(
                Point::nm(5_300_001, 0),
                Nm(400_000),
                Nm(200_000),
                B_CU,
                B_CU,
                net,
            ),
            lo: 3,
            hi: 3,
        };

        // ExtraVia0 (net 1, In1.Cu..In2.Cu): touches fv1 at exact eps=1nm and lies inside PlaneTrunk1.
        let ev0 = make_via(
            Point::nm(5_700_002, 0),
            Nm(400_000),
            Nm(200_000),
            IN1_CU,
            IN2_CU,
            net,
        );

        // Foreign trunk at index 0 so global_i != local_i.
        let trunk_foreign = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net: foreign,
                layer: F_CU,
                polygons: vec![FilledPolygon {
                    outer: make_rect_poly(-5_000_000, -5_000_000, 20_000_000, 20_000_000),
                    holes: Vec::new(),
                }],
            },
            layer_idx: 0,
        };
        // PlaneTrunk1 (net 1, In2.Cu): covers ev0, pad2 (THT via drill), ft2, fv2.
        let trunk1 = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net,
                layer: IN2_CU,
                polygons: vec![FilledPolygon {
                    outer: make_rect_poly(5_600_000, -1_000_000, 13_400_000, 12_000_000),
                    holes: Vec::new(),
                }],
            },
            layer_idx: 2,
        };
        // PlaneTrunk2 (net 1, F.Cu): covers pad4, which has zone_connect = None -> does not merge pad4.
        let trunk2_unattached = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net,
                layer: F_CU,
                polygons: vec![FilledPolygon {
                    outer: make_rect_poly(17_500_000, 17_500_000, 18_500_000, 18_500_000),
                    holes: Vec::new(),
                }],
            },
            layer_idx: 0,
        };

        // ExtraVia1 (net 1, F.Cu..F.Cu): bridges Pad5 (Component C) to PlaneTrunk3 (local_ti = 2)
        // without touching ft_wrong_layer (B.Cu) or fv_wrong_span (In1..In2), so both
        // `ev_off + local_i` (local_i = 1) and `tr_off + local_ti` (local_ti > 0) are required!
        let ev1 = make_via(
            Point::nm(0, 9_600_000),
            Nm(400_000),
            Nm(200_000),
            F_CU,
            F_CU,
            net,
        );
        let trunk3_comp_c = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net,
                layer: F_CU,
                polygons: vec![FilledPolygon {
                    outer: make_rect_poly(-200_000, 9_200_000, 200_000, 9_450_000),
                    holes: Vec::new(),
                }],
            },
            layer_idx: 0,
        };

        let pads = [&pad0, &pad1, &pad2, &pad3, &pad4, &pad5];
        let fixed_tracks = vec![
            ft_foreign,
            ft1,
            ft2,
            ft_wrong_layer,
            ft_bbox_miss,
            ft_trunk_wrong_layer,
        ];
        let fixed_vias = vec![
            fv_foreign,
            fv1,
            fv2,
            fv_wrong_span,
            fv_trunk_wrong_span,
            fv_bbox_miss,
            fv_disjoint_span,
        ];
        let plane_trunks = vec![trunk_foreign, trunk1, trunk2_unattached, trunk3_comp_c];
        // ExtraVia2 (net 1, F.Cu..F.Cu) on Component C at local_i = 1 so `ev_off - 1`
        // collides with `et0` (Component A) while `ev_off * 0` collides `ev1` (Component C) with Pad0!
        let ev2 = make_via(
            Point::nm(0, 9_600_000),
            Nm(400_000),
            Nm(200_000),
            F_CU,
            F_CU,
            net,
        );
        let extra_tracks = vec![et0];
        let extra_vias = vec![ev1, ev2, ev0];

        let comps = build_net_components(
            &board,
            net,
            &pads,
            &fixed_tracks,
            &fixed_vias,
            &plane_trunks,
            &extra_tracks,
            &extra_vias,
        );

        assert_eq!(comps.len(), 3, "expected 3 components, got {comps:?}");
        assert_eq!(comps[0].local_pads, vec![0, 1, 2, 3]);
        assert_eq!(comps[0].fixed_track_indices, vec![1, 2]);
        assert_eq!(comps[0].fixed_via_indices, vec![1, 2]);
        assert_eq!(comps[0].trunk_indices, vec![1]);

        assert_eq!(comps[1].local_pads, vec![4]);
        assert!(comps[1].fixed_track_indices.is_empty());
        assert!(comps[1].fixed_via_indices.is_empty());
        assert!(comps[1].trunk_indices.is_empty());

        assert_eq!(comps[2].local_pads, vec![5]);
        assert!(comps[2].fixed_track_indices.is_empty());
        assert!(comps[2].fixed_via_indices.is_empty());
        assert_eq!(comps[2].trunk_indices, vec![3]);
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
