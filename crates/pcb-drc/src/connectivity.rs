use pcb_core::{Board, LayerId, NetId, Pad, Point, RoutingSolution, Track, Via};

use crate::distance::{
    half_nm, pad_to_point_distance_nm, pad_to_segment_distance_nm, point_to_segment_distance_nm,
    segment_to_segment_distance_nm,
};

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

fn pad_touches_track(pad: &Pad, track: &Track) -> bool {
    if !pad.layers.contains(track.layer) {
        return false;
    }
    let (d, _) = pad_to_segment_distance_nm(pad, track.start, track.end);
    d <= half_nm(track.width) + CONTACT_EPS_NM
}

fn pad_touches_via(pad: &Pad, via: &Via, layers: &[LayerId]) -> bool {
    if !layers
        .iter()
        .any(|&l| pad.layers.contains(l) && via.spans_layer(l))
    {
        return false;
    }
    let (d, _) = pad_to_point_distance_nm(pad, via.position);
    d <= half_nm(via.diameter) + CONTACT_EPS_NM
}

fn track_touches_track(a: &Track, b: &Track) -> bool {
    if a.layer != b.layer {
        return false;
    }
    let (d, _) = segment_to_segment_distance_nm(a.start, a.end, b.start, b.end);
    d <= half_nm(a.width) + half_nm(b.width) + CONTACT_EPS_NM
}

fn track_touches_via(track: &Track, via: &Via) -> bool {
    if !via.spans_layer(track.layer) {
        return false;
    }
    let (d, _) = point_to_segment_distance_nm(via.position, track.start, track.end);
    d <= half_nm(track.width) + half_nm(via.diameter) + CONTACT_EPS_NM
}

fn via_touches_via(a: &Via, b: &Via, layers: &[LayerId]) -> bool {
    if !layers
        .iter()
        .any(|&l| a.spans_layer(l) && b.spans_layer(l))
    {
        return false;
    }
    a.position.distance_nm(b.position)
        <= half_nm(a.diameter) + half_nm(b.diameter) + CONTACT_EPS_NM
}

/// Verify electrical connectivity for every multi-pin net on `board`.
pub fn check_connectivity(board: &Board, solution: &RoutingSolution) -> Vec<NetConnectivity> {
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut results = Vec::new();

    for net in &board.nets {
        let pads: Vec<&Pad> = board.pads_on_net(net.id).collect();
        if pads.len() < 2 {
            continue;
        }
        let tracks: Vec<&Track> = solution
            .tracks
            .iter()
            .filter(|t| t.net == net.id)
            .collect();
        let vias: Vec<&Via> = solution.vias.iter().filter(|v| v.net == net.id).collect();

        let p_off = 0;
        let t_off = pads.len();
        let v_off = t_off + tracks.len();
        let total = v_off + vias.len();
        let mut uf = UnionFind::new(total);

        // Pad <-> Track
        for (pi, pad) in pads.iter().enumerate() {
            for (ti, track) in tracks.iter().enumerate() {
                if pad_touches_track(pad, track) {
                    uf.union(p_off + pi, t_off + ti);
                }
            }
            for (vi, via) in vias.iter().enumerate() {
                if pad_touches_via(pad, via, &layer_ids) {
                    uf.union(p_off + pi, v_off + vi);
                }
            }
        }

        // Track <-> Track & Track <-> Via
        for (i, ta) in tracks.iter().enumerate() {
            for (j, tb) in tracks.iter().enumerate().skip(i + 1) {
                if track_touches_track(ta, tb) {
                    uf.union(t_off + i, t_off + j);
                }
            }
            for (vi, via) in vias.iter().enumerate() {
                if track_touches_via(ta, via) {
                    uf.union(t_off + i, v_off + vi);
                }
            }
        }

        // Via <-> Via
        for (i, va) in vias.iter().enumerate() {
            for (j, vb) in vias.iter().enumerate().skip(i + 1) {
                if via_touches_via(va, vb, &layer_ids) {
                    uf.union(v_off + i, v_off + j);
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
