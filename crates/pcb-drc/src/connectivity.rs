use pcb_core::distance::{
    pad_to_pad_distance_nm, point_to_pad_distance_nm, point_to_polygon_distance_nm,
    point_to_segment_distance_nm, segment_to_pad_distance_nm, segment_to_polygon_distance_nm,
    segment_to_segment_distance_nm,
};
use pcb_core::{Board, LayerId, NetId, Nm, Pad, Point, Polygon, Rect, RoutingSolution, Track, Via};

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
    poly: &Polygon,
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
    // Also check if any polygon vertex is inside/touching the pad, or pad touches an edge.
    for edge in poly.edges() {
        let d = segment_to_pad_distance_nm(edge, pad);
        if d <= CONTACT_EPS_NM {
            return true;
        }
    }
    false
}

fn track_touches_zone_poly(
    track: &Track,
    track_bbox: Rect,
    layer: LayerId,
    poly: &Polygon,
    poly_bbox: Rect,
) -> bool {
    if track.layer != layer || !track_bbox.intersects(poly_bbox) {
        return false;
    }
    let d = segment_to_polygon_distance_nm(track.segment(), poly);
    d <= track.width.half_f64() + CONTACT_EPS_NM
}

fn via_touches_zone_poly(
    via: &Via,
    via_bbox: Rect,
    layer: LayerId,
    poly: &Polygon,
    poly_bbox: Rect,
) -> bool {
    if !via.spans_layer(layer) || !via_bbox.intersects(poly_bbox) {
        return false;
    }
    let d = point_to_polygon_distance_nm(via.position, poly);
    d <= via.diameter.half_f64() + CONTACT_EPS_NM
}

/// Verify electrical connectivity for every multi-pin net on `board`.
pub fn check_connectivity(board: &Board, solution: &RoutingSolution) -> Vec<NetConnectivity> {
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let mut results = Vec::new();

    for net in &board.nets {
        let pads: Vec<&Pad> = board.pads_on_net(net.id).collect();
        if pads.len() < 2 {
            continue;
        }
        let tracks: Vec<&Track> = solution.tracks.iter().filter(|t| t.net == net.id).collect();
        let vias: Vec<&Via> = solution.vias.iter().filter(|v| v.net == net.id).collect();

        // Collect all filled copper zone polygons on this net.
        let mut zone_polys: Vec<(LayerId, &Polygon, Rect)> = Vec::new();
        for fz in &solution.zones {
            if fz.net == net.id {
                for poly in &fz.polygons {
                    if let Some(bb) = poly.bbox() {
                        zone_polys.push((fz.layer, poly, bb.expand(eps)));
                    }
                }
            }
        }

        let pad_bboxes: Vec<Rect> = pads.iter().map(|p| p.bbox().expand(eps)).collect();
        let track_bboxes: Vec<Rect> = tracks
            .iter()
            .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + eps.0 + 1)))
            .collect();
        let via_bboxes: Vec<Rect> = vias
            .iter()
            .map(|v| Rect::from_center_size(v.position, v.diameter, v.diameter).expand(eps))
            .collect();

        let p_off = 0;
        let t_off = pads.len();
        let v_off = t_off + tracks.len();
        let z_off = v_off + vias.len();
        let total = z_off + zone_polys.len();
        let mut uf = UnionFind::new(total);

        // Pad <-> Pad, Track, Via, Zone
        for (pi, pad) in pads.iter().enumerate() {
            let pbb = pad_bboxes[pi];
            for (pj, other) in pads.iter().enumerate().skip(pi + 1) {
                if pad_touches_pad(pad, pbb, other, pad_bboxes[pj], &layer_ids) {
                    uf.union(p_off + pi, p_off + pj);
                }
            }
            for (ti, track) in tracks.iter().enumerate() {
                if pad_touches_track(pad, pbb, track, track_bboxes[ti]) {
                    uf.union(p_off + pi, t_off + ti);
                }
            }
            for (vi, via) in vias.iter().enumerate() {
                if pad_touches_via(pad, pbb, via, via_bboxes[vi], &layer_ids) {
                    uf.union(p_off + pi, v_off + vi);
                }
            }
            for (zi, &(zlayer, zpoly, zbb)) in zone_polys.iter().enumerate() {
                if pad_touches_zone_poly(pad, pbb, zlayer, zpoly, zbb) {
                    uf.union(p_off + pi, z_off + zi);
                }
            }
        }

        // Track <-> Track, Via, Zone
        for (i, ta) in tracks.iter().enumerate() {
            let abb = track_bboxes[i];
            for (j, tb) in tracks.iter().enumerate().skip(i + 1) {
                if track_touches_track(ta, abb, tb, track_bboxes[j]) {
                    uf.union(t_off + i, t_off + j);
                }
            }
            for (vi, via) in vias.iter().enumerate() {
                if track_touches_via(ta, abb, via, via_bboxes[vi]) {
                    uf.union(t_off + i, v_off + vi);
                }
            }
            for (zi, &(zlayer, zpoly, zbb)) in zone_polys.iter().enumerate() {
                if track_touches_zone_poly(ta, abb, zlayer, zpoly, zbb) {
                    uf.union(t_off + i, z_off + zi);
                }
            }
        }

        // Via <-> Via, Zone
        for (i, va) in vias.iter().enumerate() {
            let abb = via_bboxes[i];
            for (j, vb) in vias.iter().enumerate().skip(i + 1) {
                if via_touches_via(va, abb, vb, via_bboxes[j], &layer_ids) {
                    uf.union(v_off + i, v_off + j);
                }
            }
            for (zi, &(zlayer, zpoly, zbb)) in zone_polys.iter().enumerate() {
                if via_touches_zone_poly(va, abb, zlayer, zpoly, zbb) {
                    uf.union(v_off + i, z_off + zi);
                }
            }
        }

        // Group pads by connected component.
        let mut comp_roots: Vec<usize> = Vec::new();
        let mut pad_comp: Vec<usize> = Vec::with_capacity(pads.len());
        for pi in 0..pads.len() {
            let root = uf.find(p_off + pi);
            let cid = match comp_roots.iter().position(|&r| r == root) {
                Some(idx) => idx,
                None => {
                    comp_roots.push(root);
                    comp_roots.len() - 1
                }
            };
            pad_comp.push(cid);
        }

        let comp_count = comp_roots.len();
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
