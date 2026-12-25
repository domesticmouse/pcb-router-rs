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
    if fp.outer.contains_point(pad.position) {
        // Center is inside an interior hole: contact if pad copper reaches the hole perimeter.
        for hole in &fp.holes {
            if hole.contains_point(pad.position) {
                let mut best = f64::INFINITY;
                for edge in hole.edges() {
                    best = best.min(segment_to_pad_distance_nm(edge, pad));
                }
                return best <= CONTACT_EPS_NM;
            }
        }
    }
    pad_to_polygon_distance_nm(pad, &fp.outer) <= CONTACT_EPS_NM
}

/// Returns `true` if a track achieves **Electrical Contact** (`<= CONTACT_EPS_NM`) with `fp`.
pub(crate) fn track_contacts_filled_polygon(track: &Track, fp: &FilledPolygon) -> bool {
    let seg = track.segment();
    if filled_polygon_contains_point(fp, seg.start) || filled_polygon_contains_point(fp, seg.end) {
        return true;
    }
    let half_w = track.width.half_f64();
    if fp.outer.contains_point(seg.start) && fp.outer.contains_point(seg.end) {
        for hole in &fp.holes {
            if hole.contains_point(seg.start) && hole.contains_point(seg.end) {
                let mut best = f64::INFINITY;
                for edge in hole.edges() {
                    best = best.min(segment_to_segment_distance_nm(seg, edge));
                }
                return best - half_w <= CONTACT_EPS_NM;
            }
        }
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
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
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
        for j in (i + 1)..p_count {
            if pad_bboxes[i].intersects(pad_bboxes[j])
                && pads[i].layers.intersects(&pads[j].layers, &board.layers)
                && pad_to_pad_distance_nm(pads[i], pads[j]) <= CONTACT_EPS_NM
            {
                union(&mut parent, i, j);
            }
        }
    }

    // Helper closures for all tracks (fixed + extra) and all vias (fixed + extra).
    let get_track = |idx: usize| -> &Track {
        if idx < ft_count {
            &fixed_tracks[net_ft[idx]].track
        } else {
            &extra_tracks[idx - ft_count]
        }
    };
    let track_node = |idx: usize| -> usize {
        if idx < ft_count {
            ft_off + idx
        } else {
            et_off + (idx - ft_count)
        }
    };
    let get_via = |idx: usize| -> &Via {
        if idx < fv_count {
            &fixed_vias[net_fv[idx]].via
        } else {
            &extra_vias[idx - fv_count]
        }
    };
    let via_node = |idx: usize| -> usize {
        if idx < fv_count {
            fv_off + idx
        } else {
            ev_off + (idx - fv_count)
        }
    };

    let all_tracks = ft_count + et_count;
    let all_vias = fv_count + ev_count;

    // 2. Pad <-> Track
    for ti in 0..all_tracks {
        let tr = get_track(ti);
        let tn = track_node(ti);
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
    for vi in 0..all_vias {
        let v = get_via(vi);
        let vn = via_node(vi);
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
    for i in 0..all_tracks {
        let ta = get_track(i);
        let sa = ta.segment();
        let ha = ta.width.half_f64();
        for j in (i + 1)..all_tracks {
            let tb = get_track(j);
            if ta.layer != tb.layer {
                continue;
            }
            let sb = tb.segment();
            if segment_to_segment_distance_nm(sa, sb) - ha - tb.width.half_f64() <= CONTACT_EPS_NM {
                union(&mut parent, track_node(i), track_node(j));
            }
        }
    }

    // 5. Track <-> Via
    for ti in 0..all_tracks {
        let tr = get_track(ti);
        let seg = tr.segment();
        let hw = tr.width.half_f64();
        for vi in 0..all_vias {
            let v = get_via(vi);
            if !v.spans_layer(tr.layer) {
                continue;
            }
            if point_to_segment_distance_nm(v.position, seg) - hw - v.diameter.half_f64()
                <= CONTACT_EPS_NM
            {
                union(&mut parent, track_node(ti), via_node(vi));
            }
        }
    }

    // 6. Via <-> Via
    for i in 0..all_vias {
        let va = get_via(i);
        for j in (i + 1)..all_vias {
            let vb = get_via(j);
            if va.spans_overlap(vb)
                && va.position.distance_nm(vb.position)
                    - va.diameter.half_f64()
                    - vb.diameter.half_f64()
                    <= CONTACT_EPS_NM
            {
                union(&mut parent, via_node(i), via_node(j));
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
        for ti in 0..all_tracks {
            let tr = get_track(ti);
            if tr.layer == trunk.layer
                && trunk
                    .polygons
                    .iter()
                    .any(|fp| track_contacts_filled_polygon(tr, fp))
            {
                union(&mut parent, track_node(ti), tn);
            }
        }
        for vi in 0..all_vias {
            let v = get_via(vi);
            if v.spans_layer(trunk.layer)
                && trunk
                    .polygons
                    .iter()
                    .any(|fp| via_contacts_filled_polygon(v, fp))
            {
                union(&mut parent, via_node(vi), tn);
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
            obs.stamp_track_feature(geom, seg, hw, l, base_w, base_v, clr, 1);
        }
        for i in 0..obs.vias.len() {
            let v_net = obs.vias[i].via.net;
            let clr = board.effective_clearance(Some(v_net), None);
            let pos = obs.vias[i].via.position;
            let hv = obs.vias[i].via.diameter.half_f64();
            let lo = obs.vias[i].lo;
            let hi = obs.vias[i].hi;
            obs.stamp_via_feature(geom, pos, hv, lo, hi, base_w, base_v, clr, 1);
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
                self.stamp_track_feature(geom, seg, hw, l, base_w, base_v, clr, -1);
            }
        }
        for i in 0..self.vias.len() {
            if self.vias[i].via.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let pos = self.vias[i].via.position;
                let hv = self.vias[i].via.diameter.half_f64();
                let lo = self.vias[i].lo;
                let hi = self.vias[i].hi;
                self.stamp_via_feature(geom, pos, hv, lo, hi, base_w, base_v, clr, -1);
            }
        }

        let active_w = board.effective_trace_width(net_id);
        let active_clr = board.effective_clearance(Some(net_id), None);
        let base_clr = board.rules.clearance;
        if active_w == base_w && active_clr <= base_clr {
            return None;
        }

        let is_neckdown = active_w < base_w;
        if is_neckdown {
            let total = geom.total_cells();
            let mut ov = FixedTrackOverride {
                track: vec![false; total],
                slash: vec![false; total],
                bslash: vec![false; total],
            };
            let diag_pad = (geom.pitch as f64) * std::f64::consts::SQRT_2;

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
                let (x0, x1, y0, y1) =
                    geom.bbox_cell_range(seg.bbox(), req_t.max(req_v) + diag_pad);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = geom.cell_point(x, y);
                        let d = point_to_segment_distance_nm(pt, seg);
                        let id = geom.idx(x, y, l);
                        if d < req_t {
                            ov.track[id] = true;
                        }
                        if req_v > base_rv && d >= base_rv && d < req_v {
                            self.occ_via[id] = self.occ_via[id].saturating_add(1);
                            self.temp_via.push(id as u32);
                        }
                        if x + 1 < geom.nx && y + 1 < geom.ny && d < req_t + diag_pad {
                            let p11 = geom.cell_point(x + 1, y + 1);
                            let p10 = geom.cell_point(x + 1, y);
                            let p01 = geom.cell_point(x, y + 1);
                            if segment_to_segment_distance_nm(Segment::new(pt, p11), seg) < req_t {
                                ov.slash[id] = true;
                            }
                            if segment_to_segment_distance_nm(Segment::new(p10, p01), seg) < req_t {
                                ov.bslash[id] = true;
                            }
                        }
                    }
                }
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
                let (x0, x1, y0, y1) =
                    geom.bbox_cell_range(Rect::new(pos, pos), req_t.max(req_v) + diag_pad);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = geom.cell_point(x, y);
                        let d = pt.distance_nm(pos);
                        let block_t = d < req_t;
                        let ring_v = req_v > base_rv && d >= base_rv && d < req_v;
                        let diag_check = x + 1 < geom.nx && y + 1 < geom.ny && d < req_t + diag_pad;
                        let (bs, bb) = if diag_check {
                            let p11 = geom.cell_point(x + 1, y + 1);
                            let p10 = geom.cell_point(x + 1, y);
                            let p01 = geom.cell_point(x, y + 1);
                            (
                                point_to_segment_distance_nm(pos, Segment::new(pt, p11)) < req_t,
                                point_to_segment_distance_nm(pos, Segment::new(p10, p01)) < req_t,
                            )
                        } else {
                            (false, false)
                        };
                        if block_t || ring_v || bs || bb {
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
            }
            return Some(ov);
        }

        // Wider trace_width and/or higher clearance: stamp positive outer annular rings.
        let diag_pad = (geom.pitch as f64) * std::f64::consts::SQRT_2;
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
            if req_rt <= base_rt && req_rv <= base_rv {
                continue;
            }
            let (x0, x1, y0, y1) = geom.bbox_cell_range(seg.bbox(), req_rt.max(req_rv) + diag_pad);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = geom.cell_point(x, y);
                    let d = point_to_segment_distance_nm(pt, seg);
                    let id = geom.idx(x, y, l);
                    if req_rt > base_rt && d >= base_rt && d < req_rt {
                        self.occ_track[id] = self.occ_track[id].saturating_add(1);
                        self.temp_track.push(id as u32);
                    }
                    if req_rv > base_rv && d >= base_rv && d < req_rv {
                        self.occ_via[id] = self.occ_via[id].saturating_add(1);
                        self.temp_via.push(id as u32);
                    }
                    if req_rt > base_rt
                        && x + 1 < geom.nx
                        && y + 1 < geom.ny
                        && d < req_rt + diag_pad
                    {
                        let p11 = geom.cell_point(x + 1, y + 1);
                        let p10 = geom.cell_point(x + 1, y);
                        let p01 = geom.cell_point(x, y + 1);
                        let ds = segment_to_segment_distance_nm(Segment::new(pt, p11), seg);
                        if ds >= base_rt && ds < req_rt {
                            self.occ_slash[id] = self.occ_slash[id].saturating_add(1);
                            self.temp_slash.push(id as u32);
                        }
                        let db = segment_to_segment_distance_nm(Segment::new(p10, p01), seg);
                        if db >= base_rt && db < req_rt {
                            self.occ_bslash[id] = self.occ_bslash[id].saturating_add(1);
                            self.temp_bslash.push(id as u32);
                        }
                    }
                }
            }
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
            if req_rt <= base_rt && req_rv <= base_rv {
                continue;
            }
            let (x0, x1, y0, y1) =
                geom.bbox_cell_range(Rect::new(pos, pos), req_rt.max(req_rv) + diag_pad);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = geom.cell_point(x, y);
                    let d = pt.distance_nm(pos);
                    let ring_t = req_rt > base_rt && d >= base_rt && d < req_rt;
                    let ring_v = req_rv > base_rv && d >= base_rv && d < req_rv;
                    let (rs, rb) = if req_rt > base_rt
                        && x + 1 < geom.nx
                        && y + 1 < geom.ny
                        && d < req_rt + diag_pad
                    {
                        let p11 = geom.cell_point(x + 1, y + 1);
                        let p10 = geom.cell_point(x + 1, y);
                        let p01 = geom.cell_point(x, y + 1);
                        let ds = point_to_segment_distance_nm(pos, Segment::new(pt, p11));
                        let db = point_to_segment_distance_nm(pos, Segment::new(p10, p01));
                        (ds >= base_rt && ds < req_rt, db >= base_rt && db < req_rt)
                    } else {
                        (false, false)
                    };
                    if ring_t || ring_v || rs || rb {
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
                self.stamp_track_feature(geom, seg, hw, l, base_w, base_v, clr, 1);
            }
        }
        for i in 0..self.vias.len() {
            if self.vias[i].via.net == net_id {
                let clr = board.effective_clearance(Some(net_id), None);
                let pos = self.vias[i].via.position;
                let hv = self.vias[i].via.diameter.half_f64();
                let lo = self.vias[i].lo;
                let hi = self.vias[i].hi;
                self.stamp_via_feature(geom, pos, hv, lo, hi, base_w, base_v, clr, 1);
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
        delta: i32,
    ) {
        let req_t = half_w + base_w.half_f64() + clr.0 as f64;
        let req_v = half_w + base_v.half_f64() + clr.0 as f64;
        let diag_pad = (geom.pitch as f64) * std::f64::consts::SQRT_2;
        let (x0, x1, y0, y1) = geom.bbox_cell_range(seg.bbox(), req_t.max(req_v) + diag_pad);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = point_to_segment_distance_nm(pt, seg);
                let id = geom.idx(x, y, l);
                if d < req_t {
                    apply_u16(&mut self.occ_track[id], delta);
                }
                if d < req_v {
                    apply_u16(&mut self.occ_via[id], delta);
                }
                if x + 1 < geom.nx && y + 1 < geom.ny && d < req_t + diag_pad {
                    let p11 = geom.cell_point(x + 1, y + 1);
                    let p10 = geom.cell_point(x + 1, y);
                    let p01 = geom.cell_point(x, y + 1);
                    if segment_to_segment_distance_nm(Segment::new(pt, p11), seg) < req_t {
                        apply_u16(&mut self.occ_slash[id], delta);
                    }
                    if segment_to_segment_distance_nm(Segment::new(p10, p01), seg) < req_t {
                        apply_u16(&mut self.occ_bslash[id], delta);
                    }
                }
            }
        }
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
        delta: i32,
    ) {
        let req_t = half_v + base_w.half_f64() + clr.0 as f64;
        let req_v = half_v + base_v.half_f64() + clr.0 as f64;
        let diag_pad = (geom.pitch as f64) * std::f64::consts::SQRT_2;
        let (x0, x1, y0, y1) =
            geom.bbox_cell_range(Rect::new(pos, pos), req_t.max(req_v) + diag_pad);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = pt.distance_nm(pos);
                let bt = d < req_t;
                let bv = d < req_v;
                let (bs, bb) = if x + 1 < geom.nx && y + 1 < geom.ny && d < req_t + diag_pad {
                    let p11 = geom.cell_point(x + 1, y + 1);
                    let p10 = geom.cell_point(x + 1, y);
                    let p01 = geom.cell_point(x, y + 1);
                    (
                        point_to_segment_distance_nm(pos, Segment::new(pt, p11)) < req_t,
                        point_to_segment_distance_nm(pos, Segment::new(p10, p01)) < req_t,
                    )
                } else {
                    (false, false)
                };
                if bt || bv || bs || bb {
                    for l in lo..=hi {
                        let id = geom.idx(x, y, l);
                        if bt {
                            apply_u16(&mut self.occ_track[id], delta);
                        }
                        if bv {
                            apply_u16(&mut self.occ_via[id], delta);
                        }
                        if bs {
                            apply_u16(&mut self.occ_slash[id], delta);
                        }
                        if bb {
                            apply_u16(&mut self.occ_bslash[id], delta);
                        }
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
fn apply_u16(slot: &mut u16, delta: i32) {
    if delta > 0 {
        *slot = slot.saturating_add(1);
    } else {
        *slot = slot.saturating_sub(1);
    }
}
