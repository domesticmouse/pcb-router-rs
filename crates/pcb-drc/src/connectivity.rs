use std::ops::ControlFlow;

use pcb_core::distance::{
    indexed_filled_polygon_within_polygon_nm, indexed_filled_polygons_within_distance_nm,
    pad_to_pad_distance_nm, point_to_pad_distance_nm, point_to_segment_distance_nm,
    segment_to_pad_distance_nm, segment_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon};
use pcb_core::{
    Board, FilledZoneKind, IslandRemoval, LayerId, NetId, Nm, Pad, Point, Rect, RoutingSolution,
    Track, Via,
};

use crate::Severity;
use crate::spatial::{IndexedZonePoly, NetIndex};

/// Contact tolerance (10 nm = 0.00001 mm) for electrical connectivity checks.
const CONTACT_EPS_NM: f64 = 10.0;

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[ra] = rb;
        }
    }
}

/// Result of checking connectivity for a single net.
#[derive(Clone, Debug)]
pub struct NetConnectivity {
    /// Identifier of the checked net.
    pub net: NetId,
    /// Name of the checked net.
    pub net_name: String,
    /// Total number of pads assigned to this net.
    pub total_pads: usize,
    /// Number of electrically connected pad components (`1` when fully connected).
    pub component_count: usize,
    /// Unrouted ratsnest links connecting disconnected pad components (via MST).
    pub missing_links: Vec<(Point, Point)>,
}

impl NetConnectivity {
    /// Returns `true` when all pads on this net belong to a single connected component.
    pub fn is_connected(&self) -> bool {
        self.missing_links.is_empty()
    }
}

fn pad_touches_pad(a: &Pad, a_bbox: Rect, b: &Pad, b_bbox: Rect, layers: &[LayerId]) -> bool {
    if !a_bbox.intersects(b_bbox) {
        return false;
    }
    if !layers
        .iter()
        .any(|&l| a.layers.contains(l) && b.layers.contains(l))
    {
        return false;
    }
    pad_to_pad_distance_nm(a, b) <= CONTACT_EPS_NM
}

fn pad_touches_track(pad: &Pad, pad_bbox: Rect, track: &Track, track_bbox: Rect) -> bool {
    if !pad.layers.contains(track.layer) || !pad_bbox.intersects(track_bbox) {
        return false;
    }
    let d = segment_to_pad_distance_nm(track.segment(), pad);
    d <= track.width.half_f64() + CONTACT_EPS_NM
}

fn pad_touches_via(
    pad: &Pad,
    pad_bbox: Rect,
    via: &Via,
    via_bbox: Rect,
    layers: &[LayerId],
) -> bool {
    if !pad_bbox.intersects(via_bbox) {
        return false;
    }
    if !layers
        .iter()
        .any(|&l| pad.layers.contains(l) && via.spans_layer(l))
    {
        return false;
    }
    let d = point_to_pad_distance_nm(via.position, pad);
    d <= via.diameter.half_f64() + CONTACT_EPS_NM
}

fn track_touches_track(a: &Track, a_bbox: Rect, b: &Track, b_bbox: Rect) -> bool {
    if a.layer != b.layer || !a_bbox.intersects(b_bbox) {
        return false;
    }
    let d = segment_to_segment_distance_nm(a.segment(), b.segment());
    d <= a.width.half_f64() + b.width.half_f64() + CONTACT_EPS_NM
}

fn track_touches_via(track: &Track, track_bbox: Rect, via: &Via, via_bbox: Rect) -> bool {
    if !via.spans_layer(track.layer) || !track_bbox.intersects(via_bbox) {
        return false;
    }
    let d = point_to_segment_distance_nm(via.position, track.segment());
    d <= track.width.half_f64() + via.diameter.half_f64() + CONTACT_EPS_NM
}

fn via_touches_via(a: &Via, a_bbox: Rect, b: &Via, b_bbox: Rect, layers: &[LayerId]) -> bool {
    if !a_bbox.intersects(b_bbox) {
        return false;
    }
    if !layers.iter().any(|&l| a.spans_layer(l) && b.spans_layer(l)) {
        return false;
    }
    a.position.distance_nm(b.position)
        <= a.diameter.half_f64() + b.diameter.half_f64() + CONTACT_EPS_NM
}

fn pad_touches_zone_poly(
    pad: &Pad,
    pad_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    poly_bbox: Rect,
) -> bool {
    if !pad_bbox.intersects(poly_bbox) {
        return false;
    }
    if pad.layers.contains(layer) {
        // Check if pad center lies inside the filled copper island, or if any outer/hole edge
        // reaches the pad copper (covers thermal-relief spokes and edge touches).
        if poly.contains_point(pad.position) {
            return true;
        }
        let edge_query = pad_bbox.expand(Nm(1));
        return poly
            .query_all_edges_while(edge_query, |edge| {
                if segment_to_pad_distance_nm(edge, pad) <= CONTACT_EPS_NM {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break();
    }
    // Solid-flooded unflashed Through-Hole Pad (THT) plated barrel pierces all layers.
    if let Some(drill) = pad.drill {
        if poly.contains_point(pad.position) {
            return true;
        }
        let threshold = drill.half_f64() + CONTACT_EPS_NM;
        let edge_query = pad_bbox.expand(Nm(1));
        return poly
            .query_all_edges_while(edge_query, |edge| {
                if point_to_segment_distance_nm(pad.position, edge) <= threshold {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break();
    }
    false
}

fn track_touches_zone_poly(
    track: &Track,
    track_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    poly_bbox: Rect,
) -> bool {
    if track.layer != layer || !track_bbox.intersects(poly_bbox) {
        return false;
    }
    let seg = track.segment();
    if poly.contains_point(seg.start) || poly.contains_point(seg.end) {
        return true;
    }
    let threshold = track.width.half_f64() + CONTACT_EPS_NM;
    poly.query_all_edges_while(track_bbox, |edge| {
        if segment_to_segment_distance_nm(seg, edge) <= threshold {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

fn via_touches_zone_poly(
    via: &Via,
    via_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    poly_bbox: Rect,
) -> bool {
    if !via.spans_layer(layer) || !via_bbox.intersects(poly_bbox) {
        return false;
    }
    if poly.contains_point(via.position) {
        return true;
    }
    let threshold = via.diameter.half_f64() + CONTACT_EPS_NM;
    let edge_query = via_bbox.expand(Nm(1));
    poly.query_all_edges_while(edge_query, |edge| {
        if point_to_segment_distance_nm(via.position, edge) <= threshold {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

fn pad_connectivity_bbox(pad: &Pad, eps: Nm) -> Rect {
    let mut bb = pad.bbox();
    if let Some(drill) = pad.drill {
        let drill_bb = Rect::from_center_size(pad.position, drill, drill);
        bb = Rect {
            min: Point::new(bb.min.x.min(drill_bb.min.x), bb.min.y.min(drill_bb.min.y)),
            max: Point::new(bb.max.x.max(drill_bb.max.x), bb.max.y.max(drill_bb.max.y)),
        };
    }
    bb.expand(eps)
}

/// Detected isolated **Dead Copper** island with its resolved severity and witness point.
pub(crate) struct DeadCopperIslandInfo {
    pub(crate) zone_idx: usize,
    pub(crate) poly_idx: usize,
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) area_nm2: u128,
    pub(crate) location: Point,
    pub(crate) severity: Severity,
}

fn classify_dead_island_severity(
    board: &Board,
    net: NetId,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    area_nm2: u128,
) -> Severity {
    for zo in &board.zones {
        if zo.layer != layer || zo.net != net {
            continue;
        }
        if !indexed_filled_polygon_within_polygon_nm(poly, &zo.outline, CONTACT_EPS_NM) {
            continue;
        }
        let permitted = match zo.island_removal {
            IslandRemoval::Always => false,
            IslandRemoval::Never => true,
            IslandRemoval::MinArea(min_area_nm2) => area_nm2 >= min_area_nm2,
        };
        if permitted {
            return Severity::Warning;
        }
    }
    Severity::Error
}

fn island_witness_point(poly: &IndexedFilledPolygon<'_>, bbox: Rect) -> Point {
    let center = bbox.center();
    if poly.contains_point(center) {
        center
    } else {
        poly.outer()
            .polygon()
            .vertices
            .first()
            .copied()
            .unwrap_or(center)
    }
}

fn build_bbox_tree(bboxes: &[Rect]) -> AabbTree {
    let entries = bboxes
        .iter()
        .enumerate()
        .map(|(i, &bbox)| AabbEntry {
            bbox,
            index: i as u32,
        })
        .collect();
    AabbTree::build(entries)
}

/// Verify electrical connectivity for every multi-pin net on `board`.
pub fn check_connectivity(board: &Board, solution: &RoutingSolution) -> Vec<NetConnectivity> {
    let net_index = NetIndex::new(board);
    check_connectivity_and_dead_copper_with_index(board, solution, &net_index, None).0
}

#[derive(Copy, Clone)]
struct ZonePolyRef<'a> {
    zone_idx: usize,
    poly_idx: usize,
    layer: LayerId,
    kind: FilledZoneKind,
    poly: &'a IndexedFilledPolygon<'a>,
    bbox: Rect,
    raw_bbox: Rect,
}

pub(crate) fn check_connectivity_and_dead_copper_with_index(
    board: &Board,
    solution: &RoutingSolution,
    net_index: &NetIndex,
    preindexed_zones: Option<&[IndexedZonePoly<'_>]>,
) -> (Vec<NetConnectivity>, Vec<DeadCopperIslandInfo>) {
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let num_nets = board.nets.len();

    // Single-pass per-net bucketing eliminates O(N_nets * (P + T + V + Z)) rescans.
    let mut pads_by_net: Vec<Vec<&Pad>> = vec![Vec::new(); num_nets];
    for pad in &board.pads {
        if let Some(net_id) = pad.net
            && let Some(slot) = net_index.slot(net_id)
        {
            pads_by_net[slot].push(pad);
        }
    }

    // Track which 1-pad nets have at least one poured FilledZone so Dead Copper detection
    // covers 1-pad nets while skipping 0-pad nets.
    let mut net_has_pour: Vec<bool> = vec![false; num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if z.kind == FilledZoneKind::Pour
                && let Some(slot) = net_index.slot(z.net)
            {
                net_has_pour[slot] = true;
            }
        }
    } else {
        for fz in &solution.zones {
            if fz.kind == FilledZoneKind::Pour
                && layer_ids.contains(&fz.layer)
                && let Some(slot) = net_index.slot(fz.net)
            {
                net_has_pour[slot] = true;
            }
        }
    }

    let should_analyze_net = |slot: usize| -> bool {
        pads_by_net[slot].len() >= 2 || (pads_by_net[slot].len() == 1 && net_has_pour[slot])
    };

    let mut tracks_by_net: Vec<Vec<&Track>> = vec![Vec::new(); num_nets];
    for track in &solution.tracks {
        if let Some(slot) = net_index.slot(track.net)
            && should_analyze_net(slot)
        {
            tracks_by_net[slot].push(track);
        }
    }

    let mut vias_by_net: Vec<Vec<&Via>> = vec![Vec::new(); num_nets];
    for via in &solution.vias {
        if let Some(slot) = net_index.slot(via.net)
            && should_analyze_net(slot)
        {
            vias_by_net[slot].push(via);
        }
    }

    // Build owned IndexedFilledPolygons only when called standalone (outside `check_drc`).
    let owned_zones: Vec<(
        usize,
        usize,
        LayerId,
        NetId,
        FilledZoneKind,
        IndexedFilledPolygon<'_>,
        Rect,
    )> = if preindexed_zones.is_some() {
        Vec::new()
    } else {
        let mut out = Vec::new();
        for (zi, fz) in solution.zones.iter().enumerate() {
            if !layer_ids.contains(&fz.layer) {
                continue;
            }
            if let Some(slot) = net_index.slot(fz.net)
                && should_analyze_net(slot)
            {
                for (pi, poly) in fz.polygons.iter().enumerate() {
                    if poly.is_valid() {
                        let ipoly = IndexedFilledPolygon::new(poly);
                        if let Some(zbb) = ipoly.bbox() {
                            out.push((zi, pi, fz.layer, fz.net, fz.kind, ipoly, zbb));
                        }
                    }
                }
            }
        }
        out
    };

    let mut zones_by_net: Vec<Vec<ZonePolyRef<'_>>> = vec![Vec::new(); num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if let Some(slot) = net_index.slot(z.net)
                && should_analyze_net(slot)
            {
                zones_by_net[slot].push(ZonePolyRef {
                    zone_idx: z.zone_idx,
                    poly_idx: z.poly_idx,
                    layer: z.layer,
                    kind: z.kind,
                    poly: &z.indexed,
                    bbox: z.bbox.expand(eps),
                    raw_bbox: z.bbox,
                });
            }
        }
    } else {
        for (zi, pi, layer, net, kind, ipoly, raw_bb) in &owned_zones {
            if let Some(slot) = net_index.slot(*net)
                && should_analyze_net(slot)
            {
                zones_by_net[slot].push(ZonePolyRef {
                    zone_idx: *zi,
                    poly_idx: *pi,
                    layer: *layer,
                    kind: *kind,
                    poly: ipoly,
                    bbox: raw_bb.expand(eps),
                    raw_bbox: *raw_bb,
                });
            }
        }
    }

    let mut results = Vec::new();
    let mut dead_islands = Vec::new();

    for (slot, net) in board.nets.iter().enumerate() {
        if !should_analyze_net(slot) {
            continue;
        }
        let pads = &pads_by_net[slot];
        let tracks = &tracks_by_net[slot];
        let vias = &vias_by_net[slot];
        let zone_polys = &zones_by_net[slot];

        let pad_bboxes: Vec<Rect> = pads
            .iter()
            .map(|p| pad_connectivity_bbox(p, eps))
            .collect();
        let track_bboxes: Vec<Rect> = tracks
            .iter()
            .map(|t| Rect::new(t.start, t.end).expand(t.width.half()).expand(eps))
            .collect();
        let via_bboxes: Vec<Rect> = vias
            .iter()
            .map(|v| Rect::from_center_size(v.position, v.diameter, v.diameter).expand(eps))
            .collect();
        let zone_entries: Vec<AabbEntry> = zone_polys
            .iter()
            .enumerate()
            .map(|(i, z)| AabbEntry {
                bbox: z.bbox,
                index: i as u32,
            })
            .collect();

        let pad_tree = build_bbox_tree(&pad_bboxes);
        let track_tree = build_bbox_tree(&track_bboxes);
        let via_tree = build_bbox_tree(&via_bboxes);
        let zone_tree = AabbTree::build(zone_entries);

        let p_off = 0;
        let t_off = pads.len();
        let v_off = t_off + tracks.len();
        let z_off = v_off + vias.len();
        let total = z_off + zone_polys.len();
        let mut uf = UnionFind::new(total);

        // Pad <-> Pad, Track, Via, Zone
        for (pi, pad) in pads.iter().enumerate() {
            let pbb = pad_bboxes[pi];
            pad_tree.query(pbb, |pj_u32| {
                let pj = pj_u32 as usize;
                if pj > pi
                    && uf.find(p_off + pi) != uf.find(p_off + pj)
                    && pad_touches_pad(pad, pbb, pads[pj], pad_bboxes[pj], &layer_ids)
                {
                    uf.union(p_off + pi, p_off + pj);
                }
            });
            track_tree.query(pbb, |ti_u32| {
                let ti = ti_u32 as usize;
                if uf.find(p_off + pi) != uf.find(t_off + ti)
                    && pad_touches_track(pad, pbb, tracks[ti], track_bboxes[ti])
                {
                    uf.union(p_off + pi, t_off + ti);
                }
            });
            via_tree.query(pbb, |vi_u32| {
                let vi = vi_u32 as usize;
                if uf.find(p_off + pi) != uf.find(v_off + vi)
                    && pad_touches_via(pad, pbb, vias[vi], via_bboxes[vi], &layer_ids)
                {
                    uf.union(p_off + pi, v_off + vi);
                }
            });
            zone_tree.query(pbb, |zi_u32| {
                let zi = zi_u32 as usize;
                if uf.find(p_off + pi) != uf.find(z_off + zi) {
                    let zp = &zone_polys[zi];
                    if pad_touches_zone_poly(pad, pbb, zp.layer, zp.poly, zp.bbox) {
                        uf.union(p_off + pi, z_off + zi);
                    }
                }
            });
        }

        // Track <-> Track, Via, Zone
        for (i, ta) in tracks.iter().enumerate() {
            let abb = track_bboxes[i];
            track_tree.query(abb, |j_u32| {
                let j = j_u32 as usize;
                if j > i
                    && uf.find(t_off + i) != uf.find(t_off + j)
                    && track_touches_track(ta, abb, tracks[j], track_bboxes[j])
                {
                    uf.union(t_off + i, t_off + j);
                }
            });
            via_tree.query(abb, |vi_u32| {
                let vi = vi_u32 as usize;
                if uf.find(t_off + i) != uf.find(v_off + vi)
                    && track_touches_via(ta, abb, vias[vi], via_bboxes[vi])
                {
                    uf.union(t_off + i, v_off + vi);
                }
            });
            zone_tree.query(abb, |zi_u32| {
                let zi = zi_u32 as usize;
                if uf.find(t_off + i) != uf.find(z_off + zi) {
                    let zp = &zone_polys[zi];
                    if track_touches_zone_poly(ta, abb, zp.layer, zp.poly, zp.bbox) {
                        uf.union(t_off + i, z_off + zi);
                    }
                }
            });
        }

        // Via <-> Via, Zone
        for (i, va) in vias.iter().enumerate() {
            let abb = via_bboxes[i];
            via_tree.query(abb, |j_u32| {
                let j = j_u32 as usize;
                if j > i
                    && uf.find(v_off + i) != uf.find(v_off + j)
                    && via_touches_via(va, abb, vias[j], via_bboxes[j], &layer_ids)
                {
                    uf.union(v_off + i, v_off + j);
                }
            });
            zone_tree.query(abb, |zi_u32| {
                let zi = zi_u32 as usize;
                if uf.find(v_off + i) != uf.find(z_off + zi) {
                    let zp = &zone_polys[zi];
                    if via_touches_zone_poly(va, abb, zp.layer, zp.poly, zp.bbox) {
                        uf.union(v_off + i, z_off + zi);
                    }
                }
            });
        }

        // Zone <-> Zone (same-net, same-layer Electrical Contact within CONTACT_EPS_NM)
        for (zi, za) in zone_polys.iter().enumerate() {
            let na = z_off + zi;
            zone_tree.query(za.bbox, |zj_u32| {
                let zj = zj_u32 as usize;
                let nb = z_off + zj;
                if uf.find(na) != uf.find(nb) {
                    let zb = &zone_polys[zj];
                    if za.layer == zb.layer
                        && za.bbox.intersects(zb.bbox)
                        && indexed_filled_polygons_within_distance_nm(
                            za.poly,
                            zb.poly,
                            CONTACT_EPS_NM,
                        )
                    {
                        uf.union(na, nb);
                    }
                }
            });
        }

        // Group pads by connected component using an O(1) root-to-component map.
        let mut root_to_comp = vec![usize::MAX; total];
        let mut comp_count = 0usize;
        let mut pad_comp: Vec<usize> = Vec::with_capacity(pads.len());
        for pi in 0..pads.len() {
            let root = uf.find(p_off + pi);
            let cid = if root_to_comp[root] == usize::MAX {
                let id = comp_count;
                root_to_comp[root] = id;
                comp_count += 1;
                id
            } else {
                root_to_comp[root]
            };
            pad_comp.push(cid);
        }

        // Dead Copper island detection: poured zone islands whose multi-layer component
        // contains no same-net pad (excludes Teardrops; 0-pad nets already skipped).
        for (zi, zp) in zone_polys.iter().enumerate() {
            if zp.kind != FilledZoneKind::Pour {
                continue;
            }
            let root = uf.find(z_off + zi);
            if root_to_comp[root] == usize::MAX {
                let area_nm2 = zp.poly.filled_polygon().area_nm2();
                let severity =
                    classify_dead_island_severity(board, net.id, zp.layer, zp.poly, area_nm2);
                let location = island_witness_point(zp.poly, zp.raw_bbox);
                dead_islands.push(DeadCopperIslandInfo {
                    zone_idx: zp.zone_idx,
                    poly_idx: zp.poly_idx,
                    net: net.id,
                    layer: zp.layer,
                    area_nm2,
                    location,
                    severity,
                });
            }
        }

        if pads.len() < 2 {
            continue;
        }

        let mut missing_links = Vec::new();

        if comp_count > 1 {
            // Prim's MST over components to generate clean visual ratsnest edges.
            let mut in_tree = vec![false; comp_count];
            in_tree[0] = true;
            for _ in 1..comp_count {
                let mut best_d = f64::INFINITY;
                let mut best_pair = (Point::default(), Point::default());
                let mut best_comp = 0;

                for (i, pad_a) in pads.iter().enumerate() {
                    if !in_tree[pad_comp[i]] {
                        continue;
                    }
                    for (j, pad_b) in pads.iter().enumerate() {
                        if in_tree[pad_comp[j]] {
                            continue;
                        }
                        let d = pad_a.position.distance_nm(pad_b.position);
                        if d < best_d {
                            best_d = d;
                            best_pair = (pad_a.position, pad_b.position);
                            best_comp = pad_comp[j];
                        }
                    }
                }
                in_tree[best_comp] = true;
                missing_links.push(best_pair);
            }
        }

        results.push(NetConnectivity {
            net: net.id,
            net_name: net.name.clone(),
            total_pads: pads.len(),
            component_count: comp_count,
            missing_links,
        });
    }

    dead_islands.sort_unstable_by_key(|d| (d.zone_idx, d.poly_idx));
    (results, dead_islands)
}

/// Classify each via in `solution.vias` as a **Stitching Via** (`true`) or signal/fanout via
/// (`false`).
///
/// A via is classified as a **Stitching Via** when:
/// 1. It belongs to a poured net (has a same-net poured **Filled Copper Zone**),
/// 2. It makes no **Electrical Contact** with any same-net track or pad on any valid layer, and
/// 3. It makes **Electrical Contact** with same-net poured **Filled Copper Zones**
///    (`FilledZoneKind::Pour`) on at least two distinct valid copper layers.
///
/// Returns a `Vec<bool>` parallel to `solution.vias`.
pub fn classify_stitching_vias(board: &Board, solution: &RoutingSolution) -> Vec<bool> {
    if solution.vias.is_empty() {
        return Vec::new();
    }
    if solution.zones.is_empty() {
        return vec![false; solution.vias.len()];
    }
    let net_index = NetIndex::new(board);
    classify_stitching_vias_with_index(board, solution, &net_index, None)
}

pub(crate) fn classify_stitching_vias_with_index(
    board: &Board,
    solution: &RoutingSolution,
    net_index: &NetIndex,
    preindexed_zones: Option<&[IndexedZonePoly<'_>]>,
) -> Vec<bool> {
    let mut is_stitching = vec![false; solution.vias.len()];
    if solution.vias.is_empty() {
        return is_stitching;
    }
    if solution.zones.is_empty() {
        return is_stitching;
    }

    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let num_nets = board.nets.len();

    // Determine which nets have poured zones on >= 2 distinct valid layers AND at least one via.
    let mut pour_layers_by_net: Vec<Vec<LayerId>> = vec![Vec::new(); num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if z.kind == FilledZoneKind::Pour
                && let Some(slot) = net_index.slot(z.net)
                && !pour_layers_by_net[slot].contains(&z.layer)
            {
                pour_layers_by_net[slot].push(z.layer);
            }
        }
    } else {
        for fz in &solution.zones {
            if fz.kind == FilledZoneKind::Pour
                && layer_ids.contains(&fz.layer)
                && !fz.polygons.is_empty()
                && let Some(slot) = net_index.slot(fz.net)
                && !pour_layers_by_net[slot].contains(&fz.layer)
            {
                pour_layers_by_net[slot].push(fz.layer);
            }
        }
    }

    let mut vias_by_net: Vec<Vec<usize>> = vec![Vec::new(); num_nets];
    let mut any_candidate = false;
    for (vi, via) in solution.vias.iter().enumerate() {
        if !layer_ids.contains(&via.start_layer) || !layer_ids.contains(&via.end_layer) {
            continue;
        }
        if let Some(slot) = net_index.slot(via.net)
            && pour_layers_by_net[slot].len() >= 2
        {
            vias_by_net[slot].push(vi);
            any_candidate = true;
        }
    }
    if !any_candidate {
        return is_stitching;
    }

    let active_net = |slot: usize| -> bool { !vias_by_net[slot].is_empty() };

    let mut pads_by_net: Vec<Vec<&Pad>> = vec![Vec::new(); num_nets];
    for pad in &board.pads {
        if let Some(net_id) = pad.net
            && let Some(slot) = net_index.slot(net_id)
            && active_net(slot)
        {
            pads_by_net[slot].push(pad);
        }
    }

    let mut tracks_by_net: Vec<Vec<&Track>> = vec![Vec::new(); num_nets];
    for track in &solution.tracks {
        if layer_ids.contains(&track.layer)
            && let Some(slot) = net_index.slot(track.net)
            && active_net(slot)
        {
            tracks_by_net[slot].push(track);
        }
    }

    let owned_pours: Vec<(LayerId, NetId, IndexedFilledPolygon<'_>, Rect)> =
        if preindexed_zones.is_some() {
            Vec::new()
        } else {
            let mut out = Vec::new();
            for fz in &solution.zones {
                if fz.kind != FilledZoneKind::Pour || !layer_ids.contains(&fz.layer) {
                    continue;
                }
                if let Some(slot) = net_index.slot(fz.net)
                    && active_net(slot)
                {
                    for poly in &fz.polygons {
                        if poly.is_valid() {
                            let ipoly = IndexedFilledPolygon::new(poly);
                            if let Some(zbb) = ipoly.bbox() {
                                out.push((fz.layer, fz.net, ipoly, zbb.expand(eps)));
                            }
                        }
                    }
                }
            }
            out
        };

    let mut pours_by_net: Vec<Vec<(LayerId, &IndexedFilledPolygon<'_>, Rect)>> =
        vec![Vec::new(); num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if z.kind == FilledZoneKind::Pour
                && let Some(slot) = net_index.slot(z.net)
                && active_net(slot)
            {
                pours_by_net[slot].push((z.layer, &z.indexed, z.bbox.expand(eps)));
            }
        }
    } else {
        for (layer, net, ipoly, zbb) in &owned_pours {
            if let Some(slot) = net_index.slot(*net)
                && active_net(slot)
            {
                pours_by_net[slot].push((*layer, ipoly, *zbb));
            }
        }
    }

    for slot in 0..num_nets {
        if vias_by_net[slot].is_empty() {
            continue;
        }
        let pads = &pads_by_net[slot];
        let tracks = &tracks_by_net[slot];
        let pours = &pours_by_net[slot];

        let pad_bboxes: Vec<Rect> = pads
            .iter()
            .map(|p| pad_connectivity_bbox(p, eps))
            .collect();
        let track_bboxes: Vec<Rect> = tracks
            .iter()
            .map(|t| Rect::new(t.start, t.end).expand(t.width.half()).expand(eps))
            .collect();
        let pour_entries: Vec<AabbEntry> = pours
            .iter()
            .enumerate()
            .map(|(i, &(_, _, bbox))| AabbEntry {
                bbox,
                index: i as u32,
            })
            .collect();

        let pad_tree = build_bbox_tree(&pad_bboxes);
        let track_tree = build_bbox_tree(&track_bboxes);
        let pour_tree = AabbTree::build(pour_entries);

        for &vi in &vias_by_net[slot] {
            let via = &solution.vias[vi];
            let vbb = Rect::from_center_size(via.position, via.diameter, via.diameter).expand(eps);

            // Must not touch any same-net pad on any valid layer.
            let touches_pad = pad_tree
                .query_while(vbb, |pi_u32| {
                    let pi = pi_u32 as usize;
                    if pad_touches_via(pads[pi], pad_bboxes[pi], via, vbb, &layer_ids) {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if touches_pad {
                continue;
            }

            // Must not touch any same-net track on any valid layer.
            let touches_track = track_tree
                .query_while(vbb, |ti_u32| {
                    let ti = ti_u32 as usize;
                    if track_touches_via(tracks[ti], track_bboxes[ti], via, vbb) {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if touches_track {
                continue;
            }

            // Must form Electrical Contact with same-net poured zones on >= 2 distinct layers.
            let mut first_layer: Option<LayerId> = None;
            let touches_two_layers = pour_tree
                .query_while(vbb, |zi_u32| {
                    let (zlayer, zpoly, zbb) = pours[zi_u32 as usize];
                    if first_layer == Some(zlayer) {
                        return ControlFlow::Continue(());
                    }
                    if via_touches_zone_poly(via, vbb, zlayer, zpoly, zbb) {
                        if first_layer.is_some() {
                            return ControlFlow::Break(());
                        }
                        first_layer = Some(zlayer);
                    }
                    ControlFlow::Continue(())
                })
                .is_break();
            if touches_two_layers {
                is_stitching[vi] = true;
            }
        }
    }

    is_stitching
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{Board, FilledPolygon, FilledZone, Polygon};

    #[test]
    fn contact_predicates_enforce_layer_bbox_and_distance() {
        let layers = [LayerId(0), LayerId(1), LayerId(2)];
        let mut b = Board::builder("conn_pred", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(3);
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        let board = b.build();
        let pad = &board.pads[0];
        let pad_bbox = pad.bbox();

        // pad_touches_track: same layer touching vs wrong layer vs too far
        let tr_touch = Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(5.6, 5.0),
            end: Point::mm(9.0, 5.0),
            width: Nm::from_mm(0.3), // half = 0.15; pad edge at 5.5, gap = 0.1 <= 0.15
        };
        let tr_wrong_layer = Track {
            layer: LayerId(1),
            ..tr_touch.clone()
        };
        let tr_far = Track {
            start: Point::mm(6.0, 5.0), // gap = 0.5 > 0.15
            ..tr_touch.clone()
        };
        let t_bbox = |t: &Track| t.segment().bbox().expand(t.width.half() + Nm(100));
        assert!(pad_touches_track(
            pad,
            pad_bbox,
            &tr_touch,
            t_bbox(&tr_touch)
        ));
        assert!(!pad_touches_track(
            pad,
            pad_bbox,
            &tr_wrong_layer,
            t_bbox(&tr_wrong_layer)
        ));
        assert!(!pad_touches_track(pad, pad_bbox, &tr_far, t_bbox(&tr_far)));

        // pad_touches_via: touching, wrong layer span, too far
        let v_touch = Via {
            net: n1,
            position: Point::mm(5.7, 5.0),
            diameter: Nm::from_mm(0.5), // r = 0.25; pad edge at 5.5, gap = 0.2 <= 0.25
            drill: Nm::from_mm(0.2),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let v_wrong_span = Via {
            start_layer: LayerId(1),
            end_layer: LayerId(2),
            ..v_touch.clone()
        };
        let v_far = Via {
            position: Point::mm(6.0, 5.0),
            ..v_touch.clone()
        };
        let v_bbox =
            |v: &Via| Rect::from_center_size(v.position, v.diameter, v.diameter).expand(Nm(100));
        assert!(pad_touches_via(
            pad,
            pad_bbox,
            &v_touch,
            v_bbox(&v_touch),
            &layers
        ));
        assert!(!pad_touches_via(
            pad,
            pad_bbox,
            &v_wrong_span,
            v_bbox(&v_wrong_span),
            &layers
        ));
        assert!(!pad_touches_via(
            pad,
            pad_bbox,
            &v_far,
            v_bbox(&v_far),
            &layers
        ));

        // track_touches_track: touching, wrong layer, too far
        let tr_b = Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(9.2, 5.0), // gap 0.2 <= 0.15 + 0.15 = 0.30
            end: Point::mm(12.0, 5.0),
            width: Nm::from_mm(0.3),
        };
        let tr_b_far = Track {
            start: Point::mm(9.5, 5.0), // gap 0.5 > 0.30
            ..tr_b.clone()
        };
        assert!(track_touches_track(
            &tr_touch,
            t_bbox(&tr_touch),
            &tr_b,
            t_bbox(&tr_b)
        ));
        assert!(!track_touches_track(
            &tr_wrong_layer,
            t_bbox(&tr_wrong_layer),
            &tr_b,
            t_bbox(&tr_b)
        ));
        assert!(!track_touches_track(
            &tr_touch,
            t_bbox(&tr_touch),
            &tr_b_far,
            t_bbox(&tr_b_far)
        ));

        // track_touches_via: touching, wrong span, too far
        assert!(track_touches_via(
            &tr_touch,
            t_bbox(&tr_touch),
            &v_touch,
            v_bbox(&v_touch)
        ));
        assert!(!track_touches_via(
            &tr_touch,
            t_bbox(&tr_touch),
            &v_wrong_span,
            v_bbox(&v_wrong_span)
        ));
        let v_far_tr = Via {
            position: Point::mm(5.7, 6.0),
            ..v_touch.clone()
        };
        assert!(!track_touches_via(
            &tr_touch,
            t_bbox(&tr_touch),
            &v_far_tr,
            v_bbox(&v_far_tr)
        ));

        // via_touches_via: touching, disjoint span, too far
        let v2 = Via {
            net: n1,
            position: Point::mm(6.1, 5.0), // dist = 0.4 <= 0.25 + 0.25 = 0.5
            diameter: Nm::from_mm(0.5),
            drill: Nm::from_mm(0.2),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let v2_disjoint = Via {
            start_layer: LayerId(2),
            end_layer: LayerId(2),
            ..v2.clone()
        };
        let v2_far = Via {
            position: Point::mm(6.5, 5.0), // dist = 0.8 > 0.5
            ..v2.clone()
        };
        assert!(via_touches_via(
            &v_touch,
            v_bbox(&v_touch),
            &v2,
            v_bbox(&v2),
            &layers
        ));
        assert!(!via_touches_via(
            &v_touch,
            v_bbox(&v_touch),
            &v2_disjoint,
            v_bbox(&v2_disjoint),
            &layers
        ));
        assert!(!via_touches_via(
            &v_touch,
            v_bbox(&v_touch),
            &v2_far,
            v_bbox(&v2_far),
            &layers
        ));

        // zone poly contact predicates (edge touch + outside + wrong layer)
        let poly = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(10.0, 4.0, 15.0, 6.0)));
        let ipoly = IndexedFilledPolygon::new(&poly);
        let poly_bbox = poly.bbox().unwrap();
        let tr_zone_edge = Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(8.0, 5.0),
            end: Point::mm(9.9, 5.0), // gap 0.1 <= 0.15
            width: Nm::from_mm(0.3),
        };
        let tr_zone_far = Track {
            end: Point::mm(9.5, 5.0), // gap 0.5 > 0.15
            ..tr_zone_edge.clone()
        };
        assert!(track_touches_zone_poly(
            &tr_zone_edge,
            t_bbox(&tr_zone_edge),
            LayerId(0),
            &ipoly,
            poly_bbox
        ));
        assert!(!track_touches_zone_poly(
            &tr_zone_edge,
            t_bbox(&tr_zone_edge),
            LayerId(1),
            &ipoly,
            poly_bbox
        ));
        assert!(!track_touches_zone_poly(
            &tr_zone_far,
            t_bbox(&tr_zone_far),
            LayerId(0),
            &ipoly,
            poly_bbox
        ));

        let v_zone_edge = Via {
            net: n1,
            position: Point::mm(9.8, 5.0), // gap 0.2 <= 0.25
            diameter: Nm::from_mm(0.5),
            drill: Nm::from_mm(0.2),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let v_zone_far = Via {
            position: Point::mm(9.5, 5.0),
            ..v_zone_edge.clone()
        };
        assert!(via_touches_zone_poly(
            &v_zone_edge,
            v_bbox(&v_zone_edge),
            LayerId(0),
            &ipoly,
            poly_bbox
        ));
        assert!(!via_touches_zone_poly(
            &v_zone_edge,
            v_bbox(&v_zone_edge),
            LayerId(2),
            &ipoly,
            poly_bbox
        ));
        assert!(!via_touches_zone_poly(
            &v_zone_far,
            v_bbox(&v_zone_far),
            LayerId(0),
            &ipoly,
            poly_bbox
        ));
    }

    #[test]
    fn check_connectivity_chains_tracks_vias_and_zones() {
        let mut b = Board::builder("chain", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let n1 = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(25.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(n1),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId(0),
                    start: Point::mm(2.0, 5.0),
                    end: Point::mm(8.0, 5.0),
                    width: Nm::from_mm(0.3),
                },
                Track {
                    net: n1,
                    layer: LayerId(0),
                    start: Point::mm(8.0, 5.0),
                    end: Point::mm(12.0, 5.0),
                    width: Nm::from_mm(0.3),
                },
            ],
            vias: vec![
                Via {
                    net: n1,
                    position: Point::mm(12.0, 5.0),
                    diameter: Nm::from_mm(0.6),
                    drill: Nm::from_mm(0.3),
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
                Via {
                    net: n1,
                    position: Point::mm(12.5, 5.0),
                    diameter: Nm::from_mm(0.6),
                    drill: Nm::from_mm(0.3),
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
            ],
            zones: vec![FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    12.4, 3.0, 26.0, 7.0,
                )))],
            }],
        };
        let res = check_connectivity(&board, &sol);
        assert_eq!(res.len(), 1);
        assert_eq!(res[0].component_count, 1);
        assert!(res[0].missing_links.is_empty());
    }

    #[test]
    fn check_connectivity_and_dead_copper_standalone_detects_single_pad_pour_dead_island() {
        let mut b = Board::builder("single_pad_dead_island", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(2);
        let n1 = b.add_net("SINGLE");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    12.0, 12.0, 16.0, 16.0,
                )))],
            }],
        };
        let net_index = NetIndex::new(&board);
        let (conn, dead) =
            check_connectivity_and_dead_copper_with_index(&board, &sol, &net_index, None);
        assert!(conn.is_empty(), "1-pad net is not reported in NetConnectivity");
        assert_eq!(
            dead.len(),
            1,
            "standalone dead-copper check must detect isolated Pour island on 1-pad net"
        );
    }
}
