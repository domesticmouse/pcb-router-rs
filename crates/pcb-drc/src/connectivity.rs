use std::ops::ControlFlow;

use pcb_core::distance::{
    pad_to_pad_distance_nm, point_to_pad_distance_nm, point_to_segment_distance_nm,
    segment_to_pad_distance_nm, segment_to_segment_distance_nm,
};
use pcb_core::{Board, LayerId, NetId, Nm, Pad, Point, Rect, RoutingSolution, Track, Via};

use crate::spatial::{AabbEntry, AabbTree, IndexedPolygon, IndexedZonePoly, NetIndex};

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
    pub net: NetId,
    pub net_name: String,
    pub total_pads: usize,
    pub component_count: usize,
    /// Unrouted ratsnest links connecting disconnected pad components (via MST).
    pub missing_links: Vec<(Point, Point)>,
}

impl NetConnectivity {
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
    poly: &IndexedPolygon<'_>,
    poly_bbox: Rect,
) -> bool {
    if !pad.layers.contains(layer) || !pad_bbox.intersects(poly_bbox) {
        return false;
    }
    // Check if pad center lies inside the filled copper island, or if any polygon edge
    // reaches the pad copper (covers thermal-relief spokes and edge touches).
    if poly.contains_point(pad.position) {
        return true;
    }
    let edge_query = pad_bbox.expand(Nm(1));
    poly.query_edges_while(edge_query, |edge| {
        if segment_to_pad_distance_nm(edge, pad) <= CONTACT_EPS_NM {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

fn track_touches_zone_poly(
    track: &Track,
    track_bbox: Rect,
    layer: LayerId,
    poly: &IndexedPolygon<'_>,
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
    poly.query_edges_while(track_bbox, |edge| {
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
    poly: &IndexedPolygon<'_>,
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
    poly.query_edges_while(edge_query, |edge| {
        if point_to_segment_distance_nm(via.position, edge) <= threshold {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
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
    check_connectivity_with_index(board, solution, &net_index, None)
}

pub(crate) fn check_connectivity_with_index(
    board: &Board,
    solution: &RoutingSolution,
    net_index: &NetIndex,
    preindexed_zones: Option<&[IndexedZonePoly<'_>]>,
) -> Vec<NetConnectivity> {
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

    let mut tracks_by_net: Vec<Vec<&Track>> = vec![Vec::new(); num_nets];
    for track in &solution.tracks {
        if let Some(slot) = net_index.slot(track.net)
            && pads_by_net[slot].len() >= 2
        {
            tracks_by_net[slot].push(track);
        }
    }

    let mut vias_by_net: Vec<Vec<&Via>> = vec![Vec::new(); num_nets];
    for via in &solution.vias {
        if let Some(slot) = net_index.slot(via.net)
            && pads_by_net[slot].len() >= 2
        {
            vias_by_net[slot].push(via);
        }
    }

    // Build owned IndexedPolygons only when called standalone (outside `check_drc`).
    let owned_zones: Vec<(LayerId, NetId, IndexedPolygon<'_>, Rect)> = if preindexed_zones.is_some()
    {
        Vec::new()
    } else {
        let mut out = Vec::new();
        for fz in &solution.zones {
            if !layer_ids.contains(&fz.layer) {
                continue;
            }
            if let Some(slot) = net_index.slot(fz.net)
                && pads_by_net[slot].len() >= 2
            {
                for poly in &fz.polygons {
                    if poly.is_valid() {
                        let ipoly = IndexedPolygon::new(poly);
                        if let Some(zbb) = ipoly.bbox() {
                            out.push((fz.layer, fz.net, ipoly, zbb.expand(eps)));
                        }
                    }
                }
            }
        }
        out
    };

    let mut zones_by_net: Vec<Vec<(LayerId, &IndexedPolygon<'_>, Rect)>> =
        vec![Vec::new(); num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if let Some(slot) = net_index.slot(z.net)
                && pads_by_net[slot].len() >= 2
            {
                zones_by_net[slot].push((z.layer, &z.indexed, z.bbox.expand(eps)));
            }
        }
    } else {
        for (layer, net, ipoly, zbb) in &owned_zones {
            if let Some(slot) = net_index.slot(*net)
                && pads_by_net[slot].len() >= 2
            {
                zones_by_net[slot].push((*layer, ipoly, *zbb));
            }
        }
    }

    let mut results = Vec::new();

    for (slot, net) in board.nets.iter().enumerate() {
        let pads = &pads_by_net[slot];
        if pads.len() < 2 {
            continue;
        }
        let tracks = &tracks_by_net[slot];
        let vias = &vias_by_net[slot];
        let zone_polys = &zones_by_net[slot];

        let pad_bboxes: Vec<Rect> = pads.iter().map(|p| p.bbox().expand(eps)).collect();
        let track_bboxes: Vec<Rect> = tracks
            .iter()
            .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + eps.0 + 1)))
            .collect();
        let via_bboxes: Vec<Rect> = vias
            .iter()
            .map(|v| Rect::from_center_size(v.position, v.diameter, v.diameter).expand(eps))
            .collect();
        let zone_entries: Vec<AabbEntry> = zone_polys
            .iter()
            .enumerate()
            .map(|(i, &(_, _, bbox))| AabbEntry {
                bbox,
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
                    let (zlayer, zpoly, zbb) = zone_polys[zi];
                    if pad_touches_zone_poly(pad, pbb, zlayer, zpoly, zbb) {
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
                    let (zlayer, zpoly, zbb) = zone_polys[zi];
                    if track_touches_zone_poly(ta, abb, zlayer, zpoly, zbb) {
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
                    let (zlayer, zpoly, zbb) = zone_polys[zi];
                    if via_touches_zone_poly(va, abb, zlayer, zpoly, zbb) {
                        uf.union(v_off + i, z_off + zi);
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

    results
}
