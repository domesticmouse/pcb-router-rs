//! Shared [`RouteSeed`](crate::RouteSeed), [`FilledPolygon`], and pour-aware routing helpers
//! consumed by routing engines (e.g., `pcb-router-grid`, `pcb-router-shape`).

use std::cmp::Reverse;

use crate::board::{Board, LayerRole, Pad, PadConnection};
pub use crate::connectivity::CONTACT_EPS_NM;
use crate::connectivity::{
    UnionFind, pad_connectivity_bbox, pad_touches_pad, pad_touches_track, pad_touches_via,
    track_connectivity_bbox, track_touches_track, track_touches_via, via_connectivity_bbox,
    via_touches_via,
};
use crate::distance::{
    pad_drill_to_filled_polygon_distance_nm, pad_to_polygon_distance_nm,
    point_to_filled_polygon_distance_nm, segment_to_pad_distance_nm,
    segment_to_polygon_distance_nm, segment_to_segment_distance_nm,
};
use crate::geom::Rect;
use crate::ids::{LayerId, NetId};
use crate::router::{PlaneTrunk, RouteError};
use crate::solution::{FilledPolygon, Track, Via};
use crate::units::Nm;

/// Resolve a [`LayerId`] to its stackup index in `board.layers`.
pub fn resolve_layer_index(board: &Board, layer_id: LayerId) -> Result<u8, RouteError> {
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

/// Resolve a [`Via`]'s inclusive stackup layer index range `(lo, hi)`.
pub fn resolve_via_span_indices(board: &Board, via: &Via) -> Result<(u8, u8), RouteError> {
    let a = resolve_layer_index(board, via.start_layer)?;
    let b = resolve_layer_index(board, via.end_layer)?;
    Ok((a.min(b), a.max(b)))
}

/// Returns `true` if `pad` achieves **Electrical Contact** (`<= CONTACT_EPS_NM`) with `fp`.
pub fn pad_contacts_filled_polygon(pad: &Pad, fp: &FilledPolygon) -> bool {
    let center = pad.copper_center();
    if let Some(hole) = fp.holes.iter().find(|h| h.contains_point(center)) {
        // Center is inside an interior hole: contact if pad copper reaches the hole perimeter.
        let best = hole
            .edges()
            .map(|edge| segment_to_pad_distance_nm(edge, pad))
            .fold(f64::INFINITY, f64::min);
        return best <= CONTACT_EPS_NM;
    }
    pad_to_polygon_distance_nm(pad, &fp.outer) <= CONTACT_EPS_NM
}

/// Returns `true` if `track` achieves **Electrical Contact** (`<= CONTACT_EPS_NM`) with `fp`.
pub fn track_contacts_filled_polygon(track: &Track, fp: &FilledPolygon) -> bool {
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

/// Returns `true` if `via` achieves **Electrical Contact** (`<= CONTACT_EPS_NM`) with `fp`.
pub fn via_contacts_filled_polygon(via: &Via, fp: &FilledPolygon) -> bool {
    point_to_filled_polygon_distance_nm(via.position, fp) - via.diameter.half_f64()
        <= CONTACT_EPS_NM
}

/// Fixed track paired with its resolved stackup layer index.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IndexedTrack {
    /// Underlying copper track segment.
    pub track: Track,
    /// Stackup index of `track.layer` in `board.layers`.
    pub layer_idx: u8,
}

/// Fixed via paired with its resolved inclusive stackup layer span `(lo, hi)`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IndexedVia {
    /// Underlying plated via.
    pub via: Via,
    /// Lowest stackup index in the via's **Via Span**.
    pub lo: u8,
    /// Highest stackup index in the via's **Via Span**.
    pub hi: u8,
}

/// Validated [`PlaneTrunk`] paired with its resolved stackup layer index.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IndexedPlaneTrunk {
    /// Underlying plane trunk definition.
    pub trunk: PlaneTrunk,
    /// Stackup index of `trunk.layer` in `board.layers`.
    pub layer_idx: u8,
}

/// A connected component of a net prior to routing, aggregating pads, same-net fixed copper,
/// and any contacted **Plane Trunks**.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SeededComponent {
    /// Local indices into the caller's `pads` slice.
    pub local_pads: Vec<usize>,
    /// Indices into the caller's `fixed_tracks` slice belonging to this component.
    pub fixed_track_indices: Vec<usize>,
    /// Indices into the caller's `fixed_vias` slice belonging to this component.
    pub fixed_via_indices: Vec<usize>,
    /// Indices into the caller's `plane_trunks` slice belonging to this component.
    pub trunk_indices: Vec<usize>,
}

/// Group all pads, same-net fixed tracks/vias, and same-net **Plane Trunks** of `net_id` into
/// electrically connected components (keeping only components that contain at least one pad).
///
/// `extra_tracks` and `extra_vias` participate in transitive **Electrical Contact** unification
/// (for example, warm-started ripupable routes) without appearing in `fixed_*_indices`.
#[expect(clippy::too_many_arguments)]
pub fn build_net_components(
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

    let mut uf = UnionFind::new(total_nodes);
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let pad_bboxes: Vec<Rect> = pads.iter().map(|p| pad_connectivity_bbox(p, eps)).collect();

    // 1. Pad <-> Pad
    for i in 0..p_count {
        for j in 0..i {
            if pad_bboxes[i].intersects(pad_bboxes[j])
                && pad_touches_pad(pads[i], pads[j], &layer_ids)
            {
                uf.union(i, j);
            }
        }
    }

    // Collect all tracks (fixed + extra) and all vias (fixed + extra) with their DSU node ids.
    let all_tracks: Vec<(&Track, usize)> = net_ft
        .iter()
        .enumerate()
        .map(|(local_i, &global_i)| (&fixed_tracks[global_i].track, ft_off + local_i))
        .chain(
            extra_tracks
                .iter()
                .enumerate()
                .map(|(local_i, tr)| (tr, et_off + local_i)),
        )
        .collect();
    let all_vias: Vec<(&Via, usize)> = net_fv
        .iter()
        .enumerate()
        .map(|(local_i, &global_i)| (&fixed_vias[global_i].via, fv_off + local_i))
        .chain(
            extra_vias
                .iter()
                .enumerate()
                .map(|(local_i, v)| (v, ev_off + local_i)),
        )
        .collect();

    // 2. Pad <-> Track
    for &(tr, tn) in &all_tracks {
        let tbox = track_connectivity_bbox(tr, eps);
        for pi in 0..p_count {
            if pad_bboxes[pi].intersects(tbox) && pad_touches_track(pads[pi], tr) {
                uf.union(pi, tn);
            }
        }
    }

    // 3. Pad <-> Via (requires a flashed shared copper layer, matching `pcb-core::connectivity`)
    for &(v, vn) in &all_vias {
        let vbox = via_connectivity_bbox(v, eps);
        for pi in 0..p_count {
            if pad_bboxes[pi].intersects(vbox) && pad_touches_via(pads[pi], v, &layer_ids) {
                uf.union(pi, vn);
            }
        }
    }

    // 4. Track <-> Track
    for i in 0..all_tracks.len() {
        let (ta, na) = all_tracks[i];
        for &(tb, nb) in &all_tracks[..i] {
            if track_touches_track(ta, tb) {
                uf.union(na, nb);
            }
        }
    }

    // 5. Track <-> Via
    for &(tr, tn) in &all_tracks {
        for &(v, vn) in &all_vias {
            if track_touches_via(tr, v) {
                uf.union(tn, vn);
            }
        }
    }

    // 6. Via <-> Via
    for i in 0..all_vias.len() {
        let (va, na) = all_vias[i];
        for &(vb, nb) in &all_vias[..i] {
            if via_touches_via(va, vb, &layer_ids) {
                uf.union(na, nb);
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
            let touches = if pad.layers.contains(trunk.layer) {
                trunk
                    .polygons
                    .iter()
                    .any(|fp| pad_contacts_filled_polygon(pad, fp))
            } else if pad.drill.is_some() {
                trunk.polygons.iter().any(|fp| {
                    pad_drill_to_filled_polygon_distance_nm(pad, fp)
                        .is_some_and(|d| d <= CONTACT_EPS_NM)
                })
            } else {
                false
            };
            if touches {
                uf.union(pi, tn);
            }
        }
        for &(tr, tr_node) in &all_tracks {
            if tr.layer == trunk.layer
                && trunk
                    .polygons
                    .iter()
                    .any(|fp| track_contacts_filled_polygon(tr, fp))
            {
                uf.union(tr_node, tn);
            }
        }
        for &(v, v_node) in &all_vias {
            if v.spans_layer(trunk.layer) {
                let via_r = v.copper_diameter_on(trunk.layer).half_f64();
                if trunk.polygons.iter().any(|fp| {
                    point_to_filled_polygon_distance_nm(v.position, fp) - via_r <= CONTACT_EPS_NM
                }) {
                    uf.union(v_node, tn);
                }
            }
        }
    }

    // Group into components containing at least one pad.
    let mut root_to_comp: Vec<(usize, SeededComponent)> = Vec::new();
    for pi in 0..p_count {
        let r = uf.find(pi);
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
        let r = uf.find(ft_off + local_i);
        if let Some((_, comp)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            comp.fixed_track_indices.push(global_i);
        }
    }
    for (local_i, &global_i) in net_fv.iter().enumerate() {
        let r = uf.find(fv_off + local_i);
        if let Some((_, comp)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            comp.fixed_via_indices.push(global_i);
        }
    }
    for (local_i, &global_i) in net_trunks.iter().enumerate() {
        let r = uf.find(tr_off + local_i);
        if let Some((_, comp)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            comp.trunk_indices.push(global_i);
        }
    }

    root_to_comp.into_iter().map(|(_, comp)| comp).collect()
}

/// Classification of a **Zone Outline** under ADR-0011's three-case reference-layer policy.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PourZonePenaltyKind {
    /// Unpenalized zone (Case 1 net with a `LayerRole::Power` **Zone Outline**, non-routable
    /// layer, or the unpenalized component side of a Case-3 all-layer pour).
    None,
    /// Case-2 partial-layer pour on a `Signal`/`Mixed` layer (full pour-crossing penalty).
    PartialLayer,
    /// Case-3 all-layer pour on the single fewest-SMD **Reference Plane** layer
    /// (rebalanced dual-pour crossing penalty).
    AllLayerReference,
}

/// Three-case asymmetric reference-layer classification (ADR-0011) for pour-aware routing
/// penalties.
///
/// Returns a `Vec<PourZonePenaltyKind>` aligned with `board.zones`:
/// 1. If a net has any **Zone Outline** on a `LayerRole::Power` layer -> [`PourZonePenaltyKind::None`]
///    for all zones of that net.
/// 2. Else if its `Signal`/`Mixed` **Zone Outlines** do not cover every `Signal`/`Mixed` layer ->
///    [`PourZonePenaltyKind::PartialLayer`] for all of its `Signal`/`Mixed` **Zone Outlines**.
/// 3. Else (covers all `Signal`/`Mixed` layers) -> [`PourZonePenaltyKind::AllLayerReference`]
///    solely for its **Zone Outlines** on the single `Signal`/`Mixed` layer with the fewest
///    **Surface-Mount Pads (SMD)** (tie-breaking toward `B.Cu`, then bottom-most stackup index).
pub fn pour_zone_penalty_kinds(board: &Board) -> Vec<PourZonePenaltyKind> {
    let mut kinds = vec![PourZonePenaltyKind::None; board.zones.len()];
    if board.zones.is_empty() {
        return kinds;
    }

    // Identify all routable (`Signal` / `Mixed`) stackup layers and count SMD pads per layer.
    let mut routable_layers: Vec<(usize, LayerId, usize, bool)> = Vec::new();
    for (li, layer) in board.layers.iter().enumerate() {
        if matches!(layer.role, LayerRole::Signal | LayerRole::Mixed) {
            let smd_count = board
                .pads
                .iter()
                .filter(|p| p.is_smd() && p.layers.contains(layer.id))
                .count();
            let is_b_cu = layer.name == "B.Cu";
            routable_layers.push((li, layer.id, smd_count, is_b_cu));
        }
    }
    if routable_layers.is_empty() {
        return kinds;
    }

    // Best single reference layer for Case 3 (fewest SMDs, tie-break `B.Cu`, then bottom-most).
    let best_ref_layer_id = routable_layers
        .iter()
        .min_by_key(|&&(li, _lid, smd_count, is_b_cu)| (smd_count, !is_b_cu, Reverse(li)))
        .map(|&(_, lid, _, _)| lid);

    // Collect distinct nets that own at least one zone.
    let mut zone_nets: Vec<NetId> = board.zones.iter().map(|z| z.net).collect();
    zone_nets.sort_unstable();
    zone_nets.dedup();

    for net_id in zone_nets {
        let has_power_zone = board.zones.iter().any(|z| {
            z.net == net_id
                && board
                    .layers
                    .iter()
                    .find(|l| l.id == z.layer)
                    .is_some_and(|l| l.role == LayerRole::Power)
        });
        if has_power_zone {
            // Case 1: dedicated Power-layer plane exists for this net.
            continue;
        }

        let covers_all_routable = routable_layers.iter().all(|&(_, lid, _, _)| {
            board
                .zones
                .iter()
                .any(|z| z.net == net_id && z.layer == lid)
        });

        if covers_all_routable {
            // Case 3: penalize only the single fewest-SMD reference layer.
            if let Some(ref_lid) = best_ref_layer_id {
                for (zi, z) in board.zones.iter().enumerate() {
                    if z.net == net_id && z.layer == ref_lid {
                        kinds[zi] = PourZonePenaltyKind::AllLayerReference;
                    }
                }
            }
        } else {
            // Case 2: partial-layer pour -> penalize all Signal/Mixed layers carrying this net's zones.
            for (zi, z) in board.zones.iter().enumerate() {
                if z.net == net_id && routable_layers.iter().any(|&(_, lid, _, _)| lid == z.layer) {
                    kinds[zi] = PourZonePenaltyKind::PartialLayer;
                }
            }
        }
    }

    kinds
}

/// Three-case asymmetric reference-layer selection (ADR-0011) for pour-aware routing penalties.
///
/// Returns a `Vec<bool>` aligned with `board.zones` where `true` marks any **Zone Outline**
/// classified as [`PourZonePenaltyKind::PartialLayer`] or
/// [`PourZonePenaltyKind::AllLayerReference`] by [`pour_zone_penalty_kinds`].
pub fn penalized_pour_zone_flags(board: &Board) -> Vec<bool> {
    pour_zone_penalty_kinds(board)
        .into_iter()
        .map(|k| k != PourZonePenaltyKind::None)
        .collect()
}

/// Compute per-layer preferred horizontal-routing flags for ADR-0011 Case-3 all-layer dual-pour
/// boards.
///
/// When `board` contains at least one [`PourZonePenaltyKind::AllLayerReference`] **Zone Outline**,
/// aligns that single penalized **Reference Plane** layer with the **Board Outline**'s long axis
/// (`outline.width() >= outline.height()` -> horizontal `true`; `outline.height() > outline.width()`
/// -> vertical `false`) and aligns all other layers with the short axis (`!long_axis_is_horiz`).
///
/// Returns `None` for non-Case-3 boards (unpoured, Case-2 partial pours, or Case-1 boards with a
/// `LayerRole::Power` **Copper Plane**), leaving the router's default alternating H/V convention
/// unchanged.
pub fn case3_layer_prefer_horiz(board: &Board) -> Option<Vec<bool>> {
    let kinds = pour_zone_penalty_kinds(board);
    let ref_layer_id = kinds.iter().enumerate().find_map(|(zi, &k)| {
        (k == PourZonePenaltyKind::AllLayerReference).then(|| board.zones[zi].layer)
    })?;
    let long_axis_is_horiz = board.outline.width() >= board.outline.height();
    Some(
        board
            .layers
            .iter()
            .map(|l| {
                if l.id == ref_layer_id {
                    long_axis_is_horiz
                } else {
                    !long_axis_is_horiz
                }
            })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{Layer, LayerSet, PadShape, ZoneOutline};
    use crate::geom::{Point, Polygon};
    use crate::ids::PadId;

    const F_CU: LayerId = LayerId(0);
    const IN1_CU: LayerId = LayerId(1);
    const IN2_CU: LayerId = LayerId(2);
    const B_CU: LayerId = LayerId(3);

    fn make_4layer_board() -> Board {
        let mut b =
            Board::builder("seed_4l", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(F_CU, "F.Cu", LayerRole::Signal),
                Layer::with_role(IN1_CU, "In1.Cu", LayerRole::Power),
                Layer::with_role(IN2_CU, "In2.Cu", LayerRole::Power),
                Layer::with_role(B_CU, "B.Cu", LayerRole::Signal),
            ]);
        b.add_net("N1");
        b.add_net("N2");
        b.build()
    }

    fn make_rect_poly(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
        Polygon::from_rect(Rect::new(Point::nm(x0, y0), Point::nm(x1, y1)))
    }

    fn make_smd_pad(pos: Point, diam: Nm, layer: LayerId, net: NetId) -> Pad {
        Pad {
            id: PadId(0),
            name: String::from("P"),
            identity: None,
            property: crate::board::PadProperty::None,
            mask_layers: crate::board::PadMaskSides::default(),
            position: pos,
            copper_offset: Point::ORIGIN,
            shape: PadShape::Circle { diameter: diam },
            rotation_mdeg: 0,
            layers: LayerSet::Single(layer),
            net: Some(net),
            drill: None,
            zone_connect: None,
            clearance: None,
            die_length: Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    fn make_tht_pad(pos: Point, diam: Nm, net: NetId) -> Pad {
        Pad {
            id: PadId(0),
            name: String::from("T"),
            identity: None,
            property: crate::board::PadProperty::None,
            mask_layers: crate::board::PadMaskSides::default(),
            position: pos,
            copper_offset: Point::ORIGIN,
            shape: PadShape::Circle { diameter: diam },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net: Some(net),
            drill: Some(crate::board::DrillShape::Circle(Nm(diam.0 / 2))),
            zone_connect: None,
            clearance: None,
            die_length: Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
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
        Via::standard(net, pos, diam, drill, lo, hi)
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
    fn filled_polygon_contact_helpers_cover_boundaries_and_holes() {
        let fp = FilledPolygon {
            outer: make_rect_poly(0, 0, 10_000_000, 10_000_000),
            holes: vec![make_rect_poly(2_000_000, 2_000_000, 4_000_000, 4_000_000)],
        };

        // pad_contacts_filled_polygon: inside solid copper, hole exact boundary & miss, outer exact boundary & miss.
        let pad_inside = make_smd_pad(Point::nm(1_000_000, 1_000_000), Nm(200_000), F_CU, NetId(1));
        assert!(pad_contacts_filled_polygon(&pad_inside, &fp));

        // Center (3_000_000, 3_000_000) is 1_000_000 nm from hole edge.
        // Radius 999_990 -> edge distance == 10 nm == CONTACT_EPS_NM -> true (kills `<=` -> `<`).
        let pad_hole_exact = make_smd_pad(
            Point::nm(3_000_000, 3_000_000),
            Nm(1_999_980),
            F_CU,
            NetId(1),
        );
        assert!(pad_contacts_filled_polygon(&pad_hole_exact, &fp));

        // Radius 999_989 -> edge distance == 11 nm > CONTACT_EPS_NM -> false.
        let pad_hole_miss = make_smd_pad(
            Point::nm(3_000_000, 3_000_000),
            Nm(1_999_978),
            F_CU,
            NetId(1),
        );
        assert!(!pad_contacts_filled_polygon(&pad_hole_miss, &fp));

        // Outside outer: center at x = -500_010, radius = 500_000 -> edge distance == 10 nm -> true.
        let pad_outer_exact = make_smd_pad(
            Point::nm(-500_010, 5_000_000),
            Nm(1_000_000),
            F_CU,
            NetId(1),
        );
        assert!(pad_contacts_filled_polygon(&pad_outer_exact, &fp));

        // Outside outer: center at x = -500_011, radius = 500_000 -> edge distance == 11 nm -> false.
        let pad_outer_miss = make_smd_pad(
            Point::nm(-500_011, 5_000_000),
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

        // Inside hole: dist to hole edge (x=2_000_000) is 11 nm, half_w = 1 nm -> diff = 10.0 <= 10.0
        // (kills `<=` -> `<`, `-` -> `/`, and `-` -> `+`).
        let tr_hole_exact = make_track(
            Point::nm(2_000_011, 2_600_000),
            Point::nm(2_000_011, 3_400_000),
            Nm(2),
            F_CU,
            NetId(1),
        );
        assert!(track_contacts_filled_polygon(&tr_hole_exact, &fp));

        let tr_hole_miss = make_track(
            Point::nm(2_000_012, 2_600_000),
            Point::nm(2_000_012, 3_400_000),
            Nm(2),
            F_CU,
            NetId(1),
        );
        assert!(!track_contacts_filled_polygon(&tr_hole_miss, &fp));

        // Outside outer: dist = 11 nm, half_w = 1 nm -> diff = 10.0 <= 10.0
        // (kills `<=` -> `<`, `-` -> `/`, and `-` -> `+`).
        let tr_outer_exact = make_track(
            Point::nm(-11, 2_000_000),
            Point::nm(-11, 8_000_000),
            Nm(2),
            F_CU,
            NetId(1),
        );
        assert!(track_contacts_filled_polygon(&tr_outer_exact, &fp));

        let tr_outer_miss = make_track(
            Point::nm(-12, 2_000_000),
            Point::nm(-12, 8_000_000),
            Nm(2),
            F_CU,
            NetId(1),
        );
        assert!(!track_contacts_filled_polygon(&tr_outer_miss, &fp));

        // via_contacts_filled_polygon: dist = 11 nm, half_v = 1 nm -> diff = 10.0 <= 10.0
        // (kills `<=` -> `<`, `-` -> `/`, and `-` -> `+`).
        let via_outer_exact = make_via(
            Point::nm(-11, 5_000_000),
            Nm(2),
            Nm(1),
            F_CU,
            B_CU,
            NetId(1),
        );
        assert!(via_contacts_filled_polygon(&via_outer_exact, &fp));

        let via_outer_miss = make_via(
            Point::nm(-12, 5_000_000),
            Nm(2),
            Nm(1),
            F_CU,
            B_CU,
            NetId(1),
        );
        assert!(!via_contacts_filled_polygon(&via_outer_miss, &fp));

        let via_hole_miss = make_via(
            Point::nm(3_000_000, 3_000_000),
            Nm(600_000),
            Nm(300_000),
            F_CU,
            B_CU,
            NetId(1),
        );
        assert!(!via_contacts_filled_polygon(&via_hole_miss, &fp));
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
        // Unattached fixed via at exact same XY as fv1, but disjoint span (B.Cu..B.Cu).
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

        // ExtraVia1 (net 1, F.Cu..F.Cu): bridges Pad5 (Component C) to PlaneTrunk3 (local_ti = 2).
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

        // Pad <-> Pad boundary cases:
        // 1. Overlapping XY on different layers (F.Cu vs B.Cu) must NOT merge.
        // 2. Same layer with overlapping bboxes but Euclidean circle distance > CONTACT_EPS_NM must NOT merge.
        let p_fcu = make_smd_pad(Point::nm(0, 0), Nm(1_000_000), F_CU, net);
        let p_bcu = make_smd_pad(Point::nm(0, 0), Nm(1_000_000), B_CU, net);
        let p_diag = make_smd_pad(Point::nm(800_000, 800_000), Nm(1_000_000), F_CU, net);
        let pad_sep = build_net_components(
            &board,
            net,
            &[&p_fcu, &p_bcu, &p_diag],
            &[],
            &[],
            &[],
            &[],
            &[],
        );
        assert_eq!(pad_sep.len(), 3);

        // Zero-count offset edge cases (kills `+` -> `*` on fv_off, tr_off, et_off, total_nodes).
        let p_a = make_smd_pad(Point::nm(0, 0), Nm(500_000), F_CU, net);
        let p_b = make_smd_pad(Point::nm(5_000_000, 0), Nm(500_000), F_CU, net);
        let fv_on_b = IndexedVia {
            via: make_via(
                Point::nm(5_000_000, 0),
                Nm(400_000),
                Nm(200_000),
                F_CU,
                B_CU,
                net,
            ),
            lo: 0,
            hi: 3,
        };
        // local_i = 0 touches p_b (kills `et_off * 0 == 0` colliding with p_a);
        // local_i = 1 touches p_a (kills `et_off - 1 == 2` colliding with fv_on_b on p_b).
        let et_on_b = make_track(
            Point::nm(5_000_000, 0),
            Point::nm(6_000_000, 0),
            Nm(200_000),
            F_CU,
            net,
        );
        let et_on_a = make_track(
            Point::nm(0, 0),
            Point::nm(1_000_000, 0),
            Nm(200_000),
            F_CU,
            net,
        );
        let c_zero_ft_tr_ev = build_net_components(
            &board,
            net,
            &[&p_a, &p_b],
            &[],
            &[fv_on_b],
            &[],
            &[et_on_b, et_on_a],
            &[],
        );
        assert_eq!(c_zero_ft_tr_ev.len(), 2);
        assert_eq!(c_zero_ft_tr_ev[0].local_pads, vec![0]);
        assert!(c_zero_ft_tr_ev[0].fixed_via_indices.is_empty());
        assert_eq!(c_zero_ft_tr_ev[1].local_pads, vec![1]);
        assert_eq!(c_zero_ft_tr_ev[1].fixed_via_indices, vec![0]);

        // ft_count = 0, fv_count = 0, tr_count = 1 (touching p_b only)
        let trunk_on_b = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net,
                layer: F_CU,
                polygons: vec![FilledPolygon::solid(make_rect_poly(
                    4_500_000, -500_000, 5_500_000, 500_000,
                ))],
            },
            layer_idx: 0,
        };
        let c_zero_fv = build_net_components(
            &board,
            net,
            &[&p_a, &p_b],
            &[],
            &[],
            &[trunk_on_b],
            &[],
            &[],
        );
        assert_eq!(c_zero_fv.len(), 2);
        assert!(c_zero_fv[0].trunk_indices.is_empty());
        assert_eq!(c_zero_fv[1].trunk_indices, vec![0]);
    }

    #[test]
    fn penalized_pour_zone_flags_covers_all_three_cases_and_tiebreakers() {
        let rect =
            |x0: f64, y0: f64, x1: f64, y1: f64| Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1));

        // Empty zones -> empty flags.
        let b_empty = Board::builder("empty", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
        assert!(penalized_pour_zone_flags(&b_empty).is_empty());

        // No routable layers (only Power/Jumper) -> all false.
        let mut b_no_sig = Board::builder("no_sig", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(1), "In2.Cu", LayerRole::Jumper),
            ]);
        let n_no_sig = b_no_sig.add_net("GND");
        b_no_sig.add_zone_outline(ZoneOutline::new(
            n_no_sig,
            LayerId(0),
            rect(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(500),
        ));
        assert_eq!(penalized_pour_zone_flags(&b_no_sig.build()), vec![false]);

        // Case 1 + Case 2 together on a board with a Power layer at index 0:
        // - GND has zones on Power(0) + Signal(1) -> Case 1 (neither penalized).
        // - SIG has a zone only on Signal(1) (no Power zone) -> Case 2 (penalized, must NOT leak to GND).
        let mut b1 =
            Board::builder("case1", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(1), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd1 = b1.add_net("GND");
        let sig1 = b1.add_net("SIG");
        b1.add_zone_outline(ZoneOutline::new(
            gnd1,
            LayerId(0),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b1.add_zone_outline(ZoneOutline::new(
            gnd1,
            LayerId(1),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b1.add_zone_outline(ZoneOutline::new(
            gnd1,
            LayerId(2),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b1.add_zone_outline(ZoneOutline::new(
            sig1,
            LayerId(1),
            rect(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(500),
        ));
        assert_eq!(
            penalized_pour_zone_flags(&b1.build()),
            vec![false, false, false, true]
        );

        // Case 2: Partial routable coverage + non-routable Jumper layer + Mixed layer.
        let mut b2 =
            Board::builder("case2", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Mixed),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Jumper),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let net_a = b2.add_net("A");
        let net_b = b2.add_net("B");
        b2.add_zone_outline(ZoneOutline::new(
            net_a,
            LayerId(0),
            rect(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(250),
        ));
        b2.add_zone_outline(ZoneOutline::new(
            net_a,
            LayerId(1),
            rect(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(250),
        ));
        b2.add_zone_outline(ZoneOutline::new(
            net_b,
            LayerId(2),
            rect(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(250),
        ));
        assert_eq!(
            penalized_pour_zone_flags(&b2.build()),
            vec![true, false, true]
        );

        // Case 3a: Equal SMDs with B.Cu at index 0 -> B.Cu tie-breaker beats bottom-most index 1.
        let mut b3a =
            Board::builder("case3a", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "B.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "F.Cu", LayerRole::Signal),
            ]);
        let gnd3a = b3a.add_net("GND");
        b3a.add_zone_outline(ZoneOutline::new(
            gnd3a,
            LayerId(0),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b3a.add_zone_outline(ZoneOutline::new(
            gnd3a,
            LayerId(1),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        assert_eq!(penalized_pour_zone_flags(&b3a.build()), vec![true, false]);

        // Case 3b: Equal SMDs with neither named B.Cu -> bottom-most stackup index wins.
        let mut b3b =
            Board::builder("case3b", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "L1", LayerRole::Signal),
                Layer::with_role(LayerId(1), "L2", LayerRole::Signal),
            ]);
        let gnd3b = b3b.add_net("GND");
        b3b.add_zone_outline(ZoneOutline::new(
            gnd3b,
            LayerId(0),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b3b.add_zone_outline(ZoneOutline::new(
            gnd3b,
            LayerId(1),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        assert_eq!(penalized_pour_zone_flags(&b3b.build()), vec![false, true]);

        // Case 3c: Fewer SMDs wins over B.Cu; THT pads do not count as SMDs.
        let mut b3c = Board::builder("case3c", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd3c = b3c.add_net("GND");
        // Two THT pads on F.Cu only (must NOT count as SMD!).
        b3c.add_pad(
            "T1",
            Point::mm(2.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(gnd3c),
            Some(crate::board::DrillShape::Circle(Nm::from_mm(0.5))),
        );
        b3c.add_pad(
            "T2",
            Point::mm(4.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(gnd3c),
            Some(crate::board::DrillShape::Circle(Nm::from_mm(0.5))),
        );
        // One SMD pad on B.Cu -> F.Cu has 0 SMDs < B.Cu's 1 SMD -> F.Cu wins!
        b3c.add_smd_circle_pad(
            "S1",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(gnd3c),
        );
        b3c.add_zone_outline(ZoneOutline::new(
            gnd3c,
            LayerId(0),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b3c.add_zone_outline(ZoneOutline::new(
            gnd3c,
            LayerId(1),
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        assert_eq!(penalized_pour_zone_flags(&b3c.build()), vec![true, false]);
    }

    #[test]
    fn pour_zone_penalty_kinds_distinguishes_case1_case2_and_case3() {
        let rect =
            |x0: f64, y0: f64, x1: f64, y1: f64| Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1));

        // 2-layer board with both a Case-3 net (GND on F.Cu + B.Cu) and a Case-2 net (VCC on B.Cu only),
        // with an SMD pad on B.Cu so F.Cu is the Case-3 Reference Plane.
        let mut b = Board::builder("mixed_c2_c3", Rect::from_mm(0.0, 0.0, 20.0, 40.0)).layers(2);
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        b.add_smd_circle_pad(
            "S1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(vcc),
        );
        b.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId(0),
            rect(0.0, 0.0, 20.0, 40.0),
            Nm::from_um(400),
        ));
        b.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId(1),
            rect(0.0, 0.0, 20.0, 40.0),
            Nm::from_um(400),
        ));
        b.add_zone_outline(ZoneOutline::new(
            vcc,
            LayerId(1),
            rect(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(400),
        ));
        let board = b.build();
        assert_eq!(
            pour_zone_penalty_kinds(&board),
            vec![
                PourZonePenaltyKind::AllLayerReference,
                PourZonePenaltyKind::None,
                PourZonePenaltyKind::PartialLayer,
            ]
        );

        // Case-1 4-layer board -> all None.
        let mut b4 = make_4layer_board();
        b4.zones.push(ZoneOutline::new(
            NetId(1),
            F_CU,
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(400),
        ));
        b4.zones.push(ZoneOutline::new(
            NetId(1),
            IN1_CU,
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(400),
        ));
        b4.zones.push(ZoneOutline::new(
            NetId(1),
            B_CU,
            rect(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(400),
        ));
        assert_eq!(
            pour_zone_penalty_kinds(&b4),
            vec![
                PourZonePenaltyKind::None,
                PourZonePenaltyKind::None,
                PourZonePenaltyKind::None,
            ]
        );
    }

    #[test]
    fn case3_layer_prefer_horiz_handles_tall_wide_square_and_smd_symmetry() {
        let make_2l_dual = |w: f64, h: f64, smd_layer: LayerId| -> Board {
            let mut b = Board::builder("c3_axis", Rect::from_mm(0.0, 0.0, w, h)).layers(2);
            let gnd = b.add_net("GND");
            b.add_smd_circle_pad(
                "S1",
                Point::mm(2.0, 2.0),
                Nm::from_mm(1.0),
                smd_layer,
                Some(gnd),
            );
            let poly = Polygon::from_rect(Rect::from_mm(0.0, 0.0, w, h));
            b.add_zone_outline(ZoneOutline::new(
                gnd,
                LayerId(0),
                poly.clone(),
                Nm::from_um(400),
            ));
            b.add_zone_outline(ZoneOutline::new(gnd, LayerId(1), poly, Nm::from_um(400)));
            b.build()
        };

        // Tall bottom-SMD (e.g., envelope_follower): F.Cu is penalized -> F.Cu = V (false), B.Cu = H (true).
        assert_eq!(
            case3_layer_prefer_horiz(&make_2l_dual(30.0, 108.0, LayerId(1))),
            Some(vec![false, true])
        );
        // Tall top-SMD: B.Cu is penalized -> B.Cu = V (false), F.Cu = H (true).
        assert_eq!(
            case3_layer_prefer_horiz(&make_2l_dual(30.0, 108.0, LayerId(0))),
            Some(vec![true, false])
        );
        // Wide bottom-SMD (e.g., drum_sequencer): F.Cu is penalized -> F.Cu = H (true), B.Cu = V (false).
        assert_eq!(
            case3_layer_prefer_horiz(&make_2l_dual(170.0, 108.0, LayerId(1))),
            Some(vec![true, false])
        );
        // Wide top-SMD: B.Cu is penalized -> B.Cu = H (true), F.Cu = V (false).
        assert_eq!(
            case3_layer_prefer_horiz(&make_2l_dual(170.0, 108.0, LayerId(0))),
            Some(vec![false, true])
        );
        // Square boundary (width == height -> horizontal on penalized layer).
        assert_eq!(
            case3_layer_prefer_horiz(&make_2l_dual(50.0, 50.0, LayerId(1))),
            Some(vec![true, false])
        );

        // Non-Case-3 boards return None:
        // 1. Unpoured board.
        let b_unpoured = Board::builder("unpoured", Rect::from_mm(0.0, 0.0, 30.0, 108.0))
            .layers(2)
            .build();
        assert_eq!(case3_layer_prefer_horiz(&b_unpoured), None);

        // 2. Case-2 partial single-layer pour (e.g., sample_breakout).
        let mut b_case2 = Board::builder("case2", Rect::from_mm(0.0, 0.0, 30.0, 108.0)).layers(2);
        let gnd2 = b_case2.add_net("GND");
        b_case2.add_zone_outline(ZoneOutline::new(
            gnd2,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.0, 0.0, 30.0, 108.0)),
            Nm::from_um(400),
        ));
        assert_eq!(case3_layer_prefer_horiz(&b_case2.build()), None);

        // 3. Case-1 4-layer board with dedicated Power plane (e.g., combined_unit).
        let mut b_case1 = make_4layer_board();
        let poly20 = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b_case1.zones.push(ZoneOutline::new(
            NetId(1),
            F_CU,
            poly20.clone(),
            Nm::from_um(400),
        ));
        b_case1.zones.push(ZoneOutline::new(
            NetId(1),
            IN1_CU,
            poly20.clone(),
            Nm::from_um(400),
        ));
        b_case1
            .zones
            .push(ZoneOutline::new(NetId(1), B_CU, poly20, Nm::from_um(400)));
        assert_eq!(case3_layer_prefer_horiz(&b_case1), None);
    }

    #[test]
    fn build_net_components_unflashed_tht_via_flashed_only_and_trunk_uses_drill_radius() {
        let board = make_4layer_board();
        let net = NetId(1);

        // Partial-layer THT pad: flashed on F.Cu & B.Cu only, shape diameter 1.6 mm (r=0.8 mm),
        // drill diameter 0.6 mm (r=0.3 mm).
        let mut pad_tht = make_tht_pad(Point::mm(10.0, 10.0), Nm::from_mm(1.6), net);
        pad_tht.drill = Some(crate::board::DrillShape::Circle(Nm::from_mm(0.6)));
        pad_tht.layers = LayerSet::Some(vec![F_CU, B_CU]);

        let pad_remote = make_smd_pad(Point::mm(16.0, 10.0), Nm::from_mm(0.8), IN1_CU, net);

        // 1. Same-net buried via on In1.Cu..=In2.Cu overlapping pad_tht's outer ring (and even its
        //    drill center) shares NO flashed layer with pad_tht -> must NOT merge pad_tht and pad_remote.
        let buried_via = IndexedVia {
            via: make_via(
                Point::mm(10.5, 10.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                IN1_CU,
                IN2_CU,
                net,
            ),
            lo: 1,
            hi: 2,
        };
        let track_to_remote = IndexedTrack {
            track: make_track(
                Point::mm(10.5, 10.0),
                Point::mm(16.0, 10.0),
                Nm::from_mm(0.2),
                IN1_CU,
                net,
            ),
            layer_idx: 1,
        };
        let comps_buried = build_net_components(
            &board,
            net,
            &[&pad_tht, &pad_remote],
            &[track_to_remote],
            &[buried_via],
            &[],
            &[],
            &[],
        );
        assert_eq!(
            comps_buried.len(),
            2,
            "buried via on unflashed inner layers must NOT connect to partial-layer THT: {comps_buried:?}"
        );

        // 2. PlaneTrunk on unflashed In1.Cu with a square hole [9.5..10.5, 9.5..10.5] (half-side 0.5 mm):
        //    pad.shape (r=0.8 mm) overlaps the copper rim, but pad.drill (r=0.3 mm) stays strictly
        //    inside the hole (0.2 mm gap > 10 nm) -> must NOT merge!
        let trunk_hole_miss = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net,
                layer: IN1_CU,
                polygons: vec![FilledPolygon::new(
                    make_rect_poly(5_000_000, 5_000_000, 18_000_000, 15_000_000),
                    vec![make_rect_poly(9_500_000, 9_500_000, 10_500_000, 10_500_000)],
                )],
            },
            layer_idx: 1,
        };
        let comps_hole_miss = build_net_components(
            &board,
            net,
            &[&pad_tht, &pad_remote],
            &[],
            &[],
            &[trunk_hole_miss],
            &[],
            &[],
        );
        assert_eq!(
            comps_hole_miss.len(),
            2,
            "unflashed THT must measure PlaneTrunk contact against drill/2, not pad.shape: {comps_hole_miss:?}"
        );

        // 3. PlaneTrunk on unflashed In1.Cu whose hole edge is at exact drill/2 + 10 nm (0.300010 mm) ->
        //    DOES merge; at drill/2 + 11 nm (0.300011 mm) -> does NOT merge.
        let trunk_barrel_exact = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net,
                layer: IN1_CU,
                polygons: vec![FilledPolygon::new(
                    make_rect_poly(5_000_000, 5_000_000, 18_000_000, 15_000_000),
                    vec![make_rect_poly(
                        10_000_000 - 300_010,
                        10_000_000 - 300_010,
                        10_000_000 + 300_010,
                        10_000_000 + 300_010,
                    )],
                )],
            },
            layer_idx: 1,
        };
        let comps_exact = build_net_components(
            &board,
            net,
            &[&pad_tht, &pad_remote],
            &[],
            &[],
            &[trunk_barrel_exact],
            &[],
            &[],
        );
        assert_eq!(
            comps_exact.len(),
            1,
            "expected drill/2 + 10nm contact to merge"
        );

        let trunk_barrel_just_out = IndexedPlaneTrunk {
            trunk: PlaneTrunk {
                net,
                layer: IN1_CU,
                polygons: vec![FilledPolygon::new(
                    make_rect_poly(5_000_000, 5_000_000, 18_000_000, 15_000_000),
                    vec![make_rect_poly(
                        10_000_000 - 300_011,
                        10_000_000 - 300_011,
                        10_000_000 + 300_011,
                        10_000_000 + 300_011,
                    )],
                )],
            },
            layer_idx: 1,
        };
        let comps_just_out = build_net_components(
            &board,
            net,
            &[&pad_tht, &pad_remote],
            &[],
            &[],
            &[trunk_barrel_just_out],
            &[],
            &[],
        );
        assert_eq!(
            comps_just_out.len(),
            2,
            "expected drill/2 + 11nm gap not to merge"
        );
    }
}
