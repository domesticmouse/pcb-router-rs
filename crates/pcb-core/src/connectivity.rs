//! Canonical single-net multi-layer **Electrical Contact** engine, disjoint-set union
//! ([`UnionFind`]), and minimum spanning tree (`Prim`) graph primitives.

use std::ops::ControlFlow;

use crate::board::{Board, Pad};
use crate::distance::{
    indexed_filled_polygons_within_distance_nm, pad_to_pad_distance_nm, point_to_pad_distance_nm,
    point_to_segment_distance_nm, segment_to_pad_distance_nm, segment_to_pad_drill_distance_nm,
    segment_to_segment_distance_nm,
};
use crate::geom::Rect;
use crate::ids::{LayerId, NetId};
use crate::solution::{Track, Via};
use crate::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon};
use crate::units::Nm;

/// Canonical **Electrical Contact** tolerance (`10 nm` = `0.00001 mm`) shared across routers,
/// copper pour connectivity, and DRC for same-net copper-to-copper touch checks.
pub const CONTACT_EPS_NM: f64 = 10.0;

/// Disjoint-set union (union-find) over `0..n` with iterative path halving.
#[derive(Clone, Debug)]
pub struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    /// Create a disjoint-set forest with `n` singleton elements `0..n`.
    pub fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    /// Number of elements tracked by this disjoint-set forest.
    #[inline]
    pub fn len(&self) -> usize {
        self.parent.len()
    }

    /// Returns `true` when the disjoint-set forest contains no elements.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.parent.is_empty()
    }

    /// Find the canonical root of `x`, applying iterative path halving.
    #[inline]
    pub fn find(&mut self, mut x: usize) -> usize {
        for _ in 0..self.parent.len() {
            let p = self.parent[x];
            if p == x {
                return x;
            }
            let grand = self.parent[p];
            self.parent[x] = grand;
            x = grand;
        }
        x
    }

    /// Merge the sets containing `a` and `b`.
    ///
    /// Returns `Some((kept_root, absorbed_root))` when `a` and `b` belonged to
    /// distinct sets (setting `parent[absorbed_root] = kept_root` so `kept_root`
    /// remains the representative), or `None` when they were already connected.
    #[inline]
    pub fn union(&mut self, a: usize, b: usize) -> Option<(usize, usize)> {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return None;
        }
        self.parent[rb] = ra;
        Some((ra, rb))
    }

    /// Returns `true` if `a` and `b` belong to the same set.
    #[inline]
    pub fn connected(&mut self, a: usize, b: usize) -> bool {
        self.find(a) == self.find(b)
    }
}

/// Compute a minimum spanning tree over `0..n` starting from `start` using `O(n²)`
/// Prim's algorithm with deterministic tie-breaking.
///
/// Returns `n.saturating_sub(1)` directed edges `(tree_node, added_node)` in Prim
/// visitation order, where `tree_node` is already in the MST and `added_node` is the
/// newly attached vertex.
///
/// Tie-breaking uses [`f64::total_cmp`] on edge weight, breaking equal weights by
/// smallest target index `added_node` (and smallest `tree_node` when multiple tree
/// vertices achieve the same minimum distance to a candidate vertex).
///
/// # Panics
///
/// Panics if `n > 0` and `start >= n`.
pub fn prim_mst_edges<F>(n: usize, start: usize, mut weight: F) -> Vec<(usize, usize)>
where
    F: FnMut(usize, usize) -> f64,
{
    if n == 0 {
        return Vec::new();
    }
    assert!(start < n, "start index {start} out of bounds for {n} nodes");
    if n == 1 {
        return Vec::new();
    }

    let mut in_tree = vec![false; n];
    let mut min_dist = vec![f64::INFINITY; n];
    let mut min_parent = vec![start; n];
    in_tree[start] = true;

    for j in 0..n {
        if j != start {
            min_dist[j] = weight(start, j);
            min_parent[j] = start;
        }
    }

    let mut edges = Vec::with_capacity(n - 1);
    for _ in 1..n {
        let mut best: Option<(usize, f64)> = None;
        for j in 0..n {
            if in_tree[j] {
                continue;
            }
            let d = min_dist[j];
            let better =
                best.is_none_or(|(bj, bd)| d.total_cmp(&bd).then_with(|| j.cmp(&bj)).is_lt());
            if better {
                best = Some((j, d));
            }
        }
        let Some((best_j, _)) = best else {
            break;
        };
        in_tree[best_j] = true;
        edges.push((min_parent[best_j], best_j));

        for j in 0..n {
            if in_tree[j] {
                continue;
            }
            let d = weight(best_j, j);
            let better = d
                .total_cmp(&min_dist[j])
                .then_with(|| best_j.cmp(&min_parent[j]))
                .is_lt();
            if better {
                min_dist[j] = d;
                min_parent[j] = best_j;
            }
        }
    }

    edges
}

/// Return the deterministic `O(n²)` Prim MST vertex visitation order over `0..n`
/// starting from `start`.
///
/// Equivalent to `[start]` followed by the `added_node` endpoints of
/// [`prim_mst_edges`]. Returns an empty `Vec` when `n == 0`.
///
/// # Panics
///
/// Panics if `n > 0` and `start >= n`.
pub fn prim_mst_order<F>(n: usize, start: usize, weight: F) -> Vec<usize>
where
    F: FnMut(usize, usize) -> f64,
{
    if n == 0 {
        return Vec::new();
    }
    assert!(start < n, "start index {start} out of bounds for {n} nodes");
    let edges = prim_mst_edges(n, start, weight);
    let mut order = Vec::with_capacity(n);
    order.push(start);
    order.extend(edges.into_iter().map(|(_, v)| v));
    order
}

/// Return routable nets (`>= 2` pads) ordered deterministically by ascending pad
/// bounding-box half-perimeter (exact `i128`), tie-breaking by ascending [`NetId`].
pub fn ordered_routable_nets(board: &Board) -> Vec<NetId> {
    let mut ranked: Vec<(i128, NetId)> = Vec::new();
    for net in &board.nets {
        let mut min_x = i64::MAX;
        let mut max_x = i64::MIN;
        let mut min_y = i64::MAX;
        let mut max_y = i64::MIN;
        let mut count = 0usize;
        for pad in board.pads_on_net(net.id) {
            min_x = min_x.min(pad.position.x.0);
            max_x = max_x.max(pad.position.x.0);
            min_y = min_y.min(pad.position.y.0);
            max_y = max_y.max(pad.position.y.0);
            count += 1;
        }
        if count >= 2 {
            let half_perim = (max_x as i128 - min_x as i128) + (max_y as i128 - min_y as i128);
            ranked.push((half_perim, net.id));
        }
    }
    ranked.sort_unstable_by_key(|&(half_perim, id)| (half_perim, id));
    ranked.into_iter().map(|(_, id)| id).collect()
}

/// Conservative contact-query bounding box for a [`Pad`] expanded by `eps`,
/// including its drilled barrel (`pad.drill`) when present.
#[inline]
pub fn pad_connectivity_bbox(pad: &Pad, eps: Nm) -> Rect {
    pad.total_bbox().expand(eps)
}

/// Conservative contact-query bounding box for a [`Track`] expanded by
/// `track.width.half_ceil() + eps`.
///
/// Uses [`Nm::half_ceil`] so odd-width tracks never suffer a `0.5 nm` truncation blind spot.
#[inline]
pub fn track_connectivity_bbox(track: &Track, eps: Nm) -> Rect {
    Rect::new(track.start, track.end).expand(track.width.half_ceil() + eps)
}

/// Conservative contact-query bounding box for a [`Via`] expanded by `eps`,
/// sizing from `via.diameter.max(via.drill)`.
#[inline]
pub fn via_connectivity_bbox(via: &Via, eps: Nm) -> Rect {
    let size = via.diameter.max(via.drill);
    Rect::from_center_size(via.position, size, size).expand(eps)
}

/// Returns `true` if same-net pads `a` and `b` make **Electrical Contact**
/// (`<= CONTACT_EPS_NM`) on at least one shared copper layer in `layers`.
pub fn pad_touches_pad(a: &Pad, b: &Pad, layers: &[LayerId]) -> bool {
    layers
        .iter()
        .any(|&l| a.layers.contains(l) && b.layers.contains(l))
        && pad_to_pad_distance_nm(a, b) <= CONTACT_EPS_NM
}

/// Returns `true` if same-net `pad` and `track` make **Electrical Contact**
/// (`<= CONTACT_EPS_NM`) on `track.layer`.
pub fn pad_touches_track(pad: &Pad, track: &Track) -> bool {
    pad.layers.contains(track.layer)
        && segment_to_pad_distance_nm(track.segment(), pad)
            <= track.width.half_f64() + CONTACT_EPS_NM
}

/// Returns `true` if same-net `pad` and `via` make **Electrical Contact**
/// (`<= CONTACT_EPS_NM`) on at least one shared copper layer in `layers`.
pub fn pad_touches_via(pad: &Pad, via: &Via, layers: &[LayerId]) -> bool {
    let mut best_r: Option<f64> = None;
    for &l in layers {
        if pad.layers.contains(l) && via.spans_layer(l) {
            let r = via.copper_diameter_on(l).half_f64();
            best_r = Some(best_r.map_or(r, |prev| prev.max(r)));
        }
    }
    best_r.is_some_and(|r| point_to_pad_distance_nm(via.position, pad) <= r + CONTACT_EPS_NM)
}

/// Returns `true` if same-net tracks `a` and `b` make **Electrical Contact**
/// (`<= CONTACT_EPS_NM`) on the same copper layer.
pub fn track_touches_track(a: &Track, b: &Track) -> bool {
    a.layer == b.layer
        && segment_to_segment_distance_nm(a.segment(), b.segment())
            <= a.width.half_f64() + b.width.half_f64() + CONTACT_EPS_NM
}

/// Returns `true` if same-net `track` and `via` make **Electrical Contact**
/// (`<= CONTACT_EPS_NM`) on `track.layer`.
pub fn track_touches_via(track: &Track, via: &Via) -> bool {
    via.spans_layer(track.layer)
        && point_to_segment_distance_nm(via.position, track.segment())
            <= track.width.half_f64()
                + via.copper_diameter_on(track.layer).half_f64()
                + CONTACT_EPS_NM
}

/// Returns `true` if same-net vias `a` and `b` make **Electrical Contact**
/// (`<= CONTACT_EPS_NM`) on at least one shared copper layer in `layers`.
pub fn via_touches_via(a: &Via, b: &Via, layers: &[LayerId]) -> bool {
    let mut best_r_sum: Option<f64> = None;
    for &l in layers {
        if a.spans_layer(l) && b.spans_layer(l) {
            let r_sum = a.copper_diameter_on(l).half_f64() + b.copper_diameter_on(l).half_f64();
            best_r_sum = Some(best_r_sum.map_or(r_sum, |prev| prev.max(r_sum)));
        }
    }
    best_r_sum.is_some_and(|r_sum| a.position.distance_nm(b.position) <= r_sum + CONTACT_EPS_NM)
}

/// Returns `true` if same-net `pad` makes **Electrical Contact** (`<= CONTACT_EPS_NM`)
/// with filled copper polygon `poly` on `layer`.
///
/// `pad_bbox` must conservatively cover `pad` (including `pad.drill` when present) expanded
/// by at least `CONTACT_EPS_NM` (see [`pad_connectivity_bbox`]). On unflashed layers of a
/// **Through-Hole Pad (THT)**, solid-flooded copper contacting the plated drill barrel
/// (`drill / 2 + CONTACT_EPS_NM`) also establishes contact.
pub fn pad_touches_zone_poly(
    pad: &Pad,
    pad_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
) -> bool {
    if pad.layers.contains(layer) {
        if poly.contains_point(pad.copper_center()) {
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
    if pad.drill.is_some() {
        if poly.contains_point(pad.position) {
            return true;
        }
        let edge_query = pad_bbox.expand(Nm(1));
        return poly
            .query_all_edges_while(edge_query, |edge| {
                if segment_to_pad_drill_distance_nm(edge, pad).is_some_and(|d| d <= CONTACT_EPS_NM)
                {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break();
    }
    false
}

/// Returns `true` if same-net `track` makes **Electrical Contact** (`<= CONTACT_EPS_NM`)
/// with filled copper polygon `poly` on `layer`.
///
/// `track_bbox` must conservatively cover `track` expanded by at least
/// `track.width.half_ceil() + CONTACT_EPS_NM` (see [`track_connectivity_bbox`]).
pub fn track_touches_zone_poly(
    track: &Track,
    track_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
) -> bool {
    if track.layer != layer {
        return false;
    }
    let seg = track.segment();
    if poly.contains_point(seg.start) {
        return true;
    }
    if poly.contains_point(seg.end) {
        return true;
    }
    let threshold = track.width.half_f64() + CONTACT_EPS_NM;
    let edge_query = track_bbox.expand(Nm(1));
    poly.query_all_edges_while(edge_query, |edge| {
        if segment_to_segment_distance_nm(seg, edge) <= threshold {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

/// Returns `true` if same-net `via` makes **Electrical Contact** (`<= CONTACT_EPS_NM`)
/// with filled copper polygon `poly` on `layer`.
///
/// `via_bbox` must conservatively cover `via` expanded by at least `CONTACT_EPS_NM`
/// (see [`via_connectivity_bbox`]).
pub fn via_touches_zone_poly(
    via: &Via,
    via_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
) -> bool {
    if !via.spans_layer(layer) {
        return false;
    }
    if poly.contains_point(via.position) {
        return true;
    }
    let threshold = via.copper_diameter_on(layer).half_f64() + CONTACT_EPS_NM;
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

/// Result of single-net multi-layer **Electrical Contact** graph construction via
/// [`build_net_connectivity`].
///
/// Node layout inside [`Self::uf`]:
/// - `0..track_offset` — pads
/// - `track_offset..via_offset` — tracks
/// - `via_offset..zone_offset` — vias
/// - `zone_offset..total_nodes` — zone polygons
#[derive(Clone, Debug)]
pub struct NetConnectivityGraph {
    /// Disjoint-set union over all single-net elements (`0..total_nodes`).
    pub uf: UnionFind,
    /// Starting node index of tracks (`== pads.len()`).
    pub track_offset: usize,
    /// Starting node index of vias (`== track_offset + tracks.len()`).
    pub via_offset: usize,
    /// Starting node index of zone polygons (`== via_offset + vias.len()`).
    pub zone_offset: usize,
    /// Total node count (`== zone_offset + zones.len()`).
    pub total_nodes: usize,
}

/// Returns `true` iff `(i, j)` lies in the strict upper triangle (`j > i`) of a
/// symmetric pair loop, avoiding self-checks and duplicate reverse-order work.
#[inline]
fn is_upper_triangle_pair(i: usize, j: usize) -> bool {
    j > i
}

fn build_opt_bbox_tree(bboxes: &[Option<Rect>]) -> AabbTree {
    let entries = bboxes
        .iter()
        .enumerate()
        .filter_map(|(i, bb)| {
            bb.map(|bbox| AabbEntry {
                bbox,
                index: i as u32,
            })
        })
        .collect();
    AabbTree::build(entries)
}

/// Build the canonical single-net multi-layer **Electrical Contact** [`NetConnectivityGraph`]
/// over `pads`, `tracks`, `vias`, and indexed `zones` using four static [`AabbTree`] spatial
/// indices.
///
/// Tracks, vias, and zone polygons whose layers are not present in `layer_ids` (for vias,
/// requiring both `start_layer` and `end_layer` in `layer_ids`) are excluded from all contact
/// edges while keeping their 1:1 node slot indices stable in the returned [`UnionFind`].
pub fn build_net_connectivity(
    pads: &[&Pad],
    tracks: &[&Track],
    vias: &[&Via],
    zones: &[(LayerId, Option<&IndexedFilledPolygon<'_>>)],
    layer_ids: &[LayerId],
) -> NetConnectivityGraph {
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);

    let pad_bboxes: Vec<Rect> = pads.iter().map(|p| pad_connectivity_bbox(p, eps)).collect();
    let track_bboxes: Vec<Option<Rect>> = tracks
        .iter()
        .map(|t| {
            layer_ids
                .contains(&t.layer)
                .then(|| track_connectivity_bbox(t, eps))
        })
        .collect();
    let via_bboxes: Vec<Option<Rect>> = vias
        .iter()
        .map(|v| {
            (layer_ids.contains(&v.start_layer) && layer_ids.contains(&v.end_layer))
                .then(|| via_connectivity_bbox(v, eps))
        })
        .collect();
    let zone_bboxes: Vec<Option<Rect>> = zones
        .iter()
        .map(|&(layer, poly)| {
            if !layer_ids.contains(&layer) {
                return None;
            }
            poly?.bbox().map(|bb| bb.expand(eps))
        })
        .collect();

    let pad_tree = AabbTree::build(
        pad_bboxes
            .iter()
            .enumerate()
            .map(|(i, &bbox)| AabbEntry {
                bbox,
                index: i as u32,
            })
            .collect(),
    );
    let track_tree = build_opt_bbox_tree(&track_bboxes);
    let via_tree = build_opt_bbox_tree(&via_bboxes);
    let zone_tree = build_opt_bbox_tree(&zone_bboxes);

    let track_offset = pads.len();
    let via_offset = track_offset + tracks.len();
    let zone_offset = via_offset + vias.len();
    let total_nodes = zone_offset + zones.len();
    let mut uf = UnionFind::new(total_nodes);

    // Pad <-> Pad, Track, Via, Zone
    for (i, &pa) in pads.iter().enumerate() {
        let abb = pad_bboxes[i];
        pad_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            if !is_upper_triangle_pair(i, j) {
                return;
            }
            if !uf.connected(i, j) && pad_touches_pad(pa, pads[j], layer_ids) {
                uf.union(i, j);
            }
        });
        track_tree.query(abb, |ti_u32| {
            let ti = ti_u32 as usize;
            let t_node = track_offset + ti;
            if !uf.connected(i, t_node) && pad_touches_track(pa, tracks[ti]) {
                uf.union(i, t_node);
            }
        });
        via_tree.query(abb, |vi_u32| {
            let vi = vi_u32 as usize;
            let v_node = via_offset + vi;
            if !uf.connected(i, v_node) && pad_touches_via(pa, vias[vi], layer_ids) {
                uf.union(i, v_node);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            let z_node = zone_offset + zi;
            if !uf.connected(i, z_node)
                && let (layer, Some(poly)) = zones[zi]
                && pad_touches_zone_poly(pa, abb, layer, poly)
            {
                uf.union(i, z_node);
            }
        });
    }

    // Track <-> Track, Via, Zone
    for (i, &ta) in tracks.iter().enumerate() {
        let Some(abb) = track_bboxes[i] else {
            continue;
        };
        let ta_node = track_offset + i;
        track_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            if !is_upper_triangle_pair(i, j) {
                return;
            }
            let tb_node = track_offset + j;
            if !uf.connected(ta_node, tb_node) && track_touches_track(ta, tracks[j]) {
                uf.union(ta_node, tb_node);
            }
        });
        via_tree.query(abb, |vi_u32| {
            let vi = vi_u32 as usize;
            let v_node = via_offset + vi;
            if !uf.connected(ta_node, v_node) && track_touches_via(ta, vias[vi]) {
                uf.union(ta_node, v_node);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            let z_node = zone_offset + zi;
            if !uf.connected(ta_node, z_node)
                && let (layer, Some(poly)) = zones[zi]
                && track_touches_zone_poly(ta, abb, layer, poly)
            {
                uf.union(ta_node, z_node);
            }
        });
    }

    // Via <-> Via, Zone
    for (i, &va) in vias.iter().enumerate() {
        let Some(abb) = via_bboxes[i] else {
            continue;
        };
        let va_node = via_offset + i;
        via_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            if !is_upper_triangle_pair(i, j) {
                return;
            }
            let vb_node = via_offset + j;
            if !uf.connected(va_node, vb_node) && via_touches_via(va, vias[j], layer_ids) {
                uf.union(va_node, vb_node);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            let z_node = zone_offset + zi;
            if !uf.connected(va_node, z_node)
                && let (layer, Some(poly)) = zones[zi]
                && via_touches_zone_poly(va, abb, layer, poly)
            {
                uf.union(va_node, z_node);
            }
        });
    }

    // Zone <-> Zone (same-layer Electrical Contact within CONTACT_EPS_NM)
    for (i, &(layer_a, poly_a)) in zones.iter().enumerate() {
        let (Some(idx_a), Some(bb_a)) = (poly_a, zone_bboxes[i]) else {
            continue;
        };
        let za_node = zone_offset + i;
        zone_tree.query(bb_a, |j_u32| {
            let j = j_u32 as usize;
            if !is_upper_triangle_pair(i, j) {
                return;
            }
            let zb_node = zone_offset + j;
            if !uf.connected(za_node, zb_node)
                && let (layer_b, Some(idx_b)) = zones[j]
                && layer_a == layer_b
                && indexed_filled_polygons_within_distance_nm(idx_a, idx_b, CONTACT_EPS_NM)
            {
                uf.union(za_node, zb_node);
            }
        });
    }

    NetConnectivityGraph {
        uf,
        track_offset,
        via_offset,
        zone_offset,
        total_nodes,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Point;

    #[test]
    fn union_find_merges_tracks_roots_and_halves_paths() {
        let mut uf = UnionFind::new(6);
        assert_eq!(uf.len(), 6);
        assert!(!uf.is_empty());
        assert!(UnionFind::new(0).is_empty());

        for i in 0..6 {
            assert_eq!(uf.find(i), i);
        }

        // First union returns (kept_root, absorbed_root) with kept_root surviving.
        assert_eq!(uf.union(0, 1), Some((0, 1)));
        assert_eq!(uf.union(0, 1), None);
        assert!(uf.connected(0, 1));
        assert!(!uf.connected(0, 2));

        // Build a chain 5 -> 4 -> 3 -> 2 -> 0 and merge auxiliary state cleanly.
        let mut live = [false, false, false, false, false, true];
        for (a, b) in [(4, 5), (3, 4), (2, 3), (0, 2)] {
            if let Some((kept, absorbed)) = uf.union(a, b) {
                live[kept] |= live[absorbed];
            }
        }
        let root = uf.find(5);
        assert_eq!(root, 0);
        assert!(live[root]);
        for i in 0..6 {
            assert_eq!(uf.find(i), root);
        }
    }

    #[test]
    fn prim_mst_handles_empty_singleton_and_weighted_graphs() {
        assert_eq!(prim_mst_edges(0, 0, |_, _| 0.0), Vec::new());
        assert_eq!(prim_mst_order(0, 0, |_, _| 0.0), Vec::new());
        assert_eq!(prim_mst_edges(1, 0, |_, _| 0.0), Vec::new());
        assert_eq!(prim_mst_order(1, 0, |_, _| 0.0), vec![0]);

        // 4 points on a 2D line/rectangle: (0,0), (10,0), (2,0), (2,1)
        let pts = [(0.0_f64, 0.0), (10.0, 0.0), (2.0, 0.0), (2.0, 1.0)];
        let mut calls = 0usize;
        let edges = prim_mst_edges(pts.len(), 0, |u, v| {
            calls += 1;
            (pts[u].0 - pts[v].0).hypot(pts[u].1 - pts[v].1)
        });
        // O(n²) Prim invokes weight exactly n*(n-1)/2 times.
        assert_eq!(calls, pts.len() * (pts.len() - 1) / 2);
        // Expected MST from 0: 0->2 (2.0), 2->3 (1.0), 2->1 (8.0) [since dist(2,1)=8 < dist(3,1)=sqrt(65)]
        assert_eq!(edges, vec![(0, 2), (2, 3), (2, 1)]);

        let order = prim_mst_order(pts.len(), 0, |u, v| {
            (pts[u].0 - pts[v].0).hypot(pts[u].1 - pts[v].1)
        });
        assert_eq!(order, vec![0, 2, 3, 1]);
    }

    #[test]
    fn prim_mst_breaks_ties_and_handles_infinite_weights_deterministically() {
        // Complete graph with identical weights: smallest unvisited target index wins,
        // and smallest tree parent index wins on equal distance.
        let edges = prim_mst_edges(4, 2, |_, _| 5.0);
        assert_eq!(edges, vec![(2, 0), (0, 1), (0, 3)]);
        let order = prim_mst_order(4, 2, |_, _| 5.0);
        assert_eq!(order, vec![2, 0, 1, 3]);

        // Disconnected graph (all infinite weights) still visits every node once deterministically.
        let inf_edges = prim_mst_edges(4, 1, |_, _| f64::INFINITY);
        assert_eq!(inf_edges, vec![(1, 0), (0, 2), (0, 3)]);
        let inf_order = prim_mst_order(4, 1, |_, _| f64::INFINITY);
        assert_eq!(inf_order, vec![1, 0, 2, 3]);
    }

    fn mk_pad(
        id: u32,
        x: i64,
        y: i64,
        size: i64,
        layers: crate::board::LayerSet,
        drill: Option<i64>,
    ) -> Pad {
        Pad {
            id: crate::ids::PadId(id),
            name: format!("P{id}"),
            identity: None,
            property: crate::board::PadProperty::None,
            mask_layers: crate::board::PadMaskSides::default(),
            position: Point::nm(x, y),
            copper_offset: Point::ORIGIN,
            shape: crate::board::PadShape::Circle { diameter: Nm(size) },
            rotation_mdeg: 0,
            drill: drill.map(|d| crate::board::DrillShape::Circle(Nm(d))),
            layers,
            net: Some(crate::ids::NetId(1)),
            zone_connect: None,
            clearance: None,
            die_length: Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    fn mk_track(x0: i64, y0: i64, x1: i64, y1: i64, width: i64, layer: LayerId) -> Track {
        Track {
            start: Point::nm(x0, y0),
            end: Point::nm(x1, y1),
            width: Nm(width),
            layer,
            net: crate::ids::NetId(1),
        }
    }

    fn mk_via(x: i64, y: i64, diameter: i64, drill: i64, start: LayerId, end: LayerId) -> Via {
        Via::standard(
            crate::ids::NetId(1),
            Point::nm(x, y),
            Nm(diameter),
            Nm(drill),
            start,
            end,
        )
    }

    fn mk_square(x0: i64, y0: i64, x1: i64, y1: i64) -> crate::solution::FilledPolygon {
        crate::solution::FilledPolygon::solid(crate::geom::Polygon::from_rect(Rect::new(
            Point::nm(x0, y0),
            Point::nm(x1, y1),
        )))
    }

    #[test]
    fn connectivity_bbox_helpers_cover_half_ceil_and_drill_max() {
        use crate::board::LayerSet;

        let eps = Nm(10);
        // pad_connectivity_bbox: no drill, drill < shape, drill > shape.
        let p_smd = mk_pad(0, 100, 200, 40, LayerSet::Single(LayerId::TOP), None);
        assert_eq!(
            pad_connectivity_bbox(&p_smd, eps),
            Rect::new(Point::nm(70, 170), Point::nm(130, 230))
        );
        let p_tht_small_drill = mk_pad(1, 100, 200, 40, LayerSet::All, Some(20));
        assert_eq!(
            pad_connectivity_bbox(&p_tht_small_drill, eps),
            Rect::new(Point::nm(70, 170), Point::nm(130, 230))
        );
        let p_tht_large_drill = mk_pad(2, 100, 200, 40, LayerSet::All, Some(100));
        assert_eq!(
            pad_connectivity_bbox(&p_tht_large_drill, eps),
            Rect::new(Point::nm(40, 140), Point::nm(160, 260))
        );

        // track_connectivity_bbox: even width vs odd width (half_ceil rounds 101 -> 51).
        let t_even = mk_track(0, 0, 100, 0, 100, LayerId::TOP);
        assert_eq!(
            track_connectivity_bbox(&t_even, eps),
            Rect::new(Point::nm(-60, -60), Point::nm(160, 60))
        );
        let t_odd = mk_track(0, 0, 100, 0, 101, LayerId::TOP);
        assert_eq!(
            track_connectivity_bbox(&t_odd, eps),
            Rect::new(Point::nm(-61, -61), Point::nm(161, 61))
        );

        // via_connectivity_bbox: diameter > drill vs drill > diameter.
        let v_norm = mk_via(100, 200, 60, 30, LayerId::TOP, LayerId::BOTTOM);
        assert_eq!(
            via_connectivity_bbox(&v_norm, eps),
            Rect::new(Point::nm(60, 160), Point::nm(140, 240))
        );
        let v_wide_drill = mk_via(100, 200, 40, 100, LayerId::TOP, LayerId::BOTTOM);
        assert_eq!(
            via_connectivity_bbox(&v_wide_drill, eps),
            Rect::new(Point::nm(40, 140), Point::nm(160, 260))
        );

        // Symmetric upper-triangle guard helper.
        assert!(!is_upper_triangle_pair(0, 0));
        assert!(!is_upper_triangle_pair(2, 1));
        assert!(is_upper_triangle_pair(0, 1));
    }

    #[test]
    fn contact_predicates_enforce_layers_and_exact_thresholds() {
        use crate::board::LayerSet;

        let l0 = LayerId(0);
        let l1 = LayerId(1);
        let l2 = LayerId(2);
        let layers = [l0, l1, l2];
        let eps = Nm(CONTACT_EPS_NM.ceil() as i64);

        // 1. pad_touches_pad: exact 10 nm (true), 11 nm (false), different layers (false).
        let p0 = mk_pad(0, 0, 0, 100, LayerSet::Single(l0), None);
        let p_exact = mk_pad(1, 110, 0, 100, LayerSet::Single(l0), None); // gap == 10.0
        let p_miss = mk_pad(2, 111, 0, 100, LayerSet::Single(l0), None); // gap == 11.0
        let p_other = mk_pad(3, 0, 0, 100, LayerSet::Single(l1), None);
        assert!(pad_touches_pad(&p0, &p_exact, &layers));
        assert!(!pad_touches_pad(&p0, &p_miss, &layers));
        assert!(!pad_touches_pad(&p0, &p_other, &layers));

        // 2. pad_touches_track: pad r=50, track width=100 (half=50) -> center at 110 => gap 10.0.
        let t_exact = mk_track(110, 0, 200, 0, 100, l0);
        let t_miss = mk_track(111, 0, 200, 0, 100, l0);
        let t_other = mk_track(0, 0, 100, 0, 100, l1);
        assert!(pad_touches_track(&p0, &t_exact));
        assert!(!pad_touches_track(&p0, &t_miss));
        assert!(!pad_touches_track(&p0, &t_other));
        // Diagonal miss where edge dist = 70.71 > 60 (kills `+ -> *` in threshold).
        let t_diag_miss = mk_track(100, 100, 200, 100, 100, l0);
        assert!(!pad_touches_track(&p0, &t_diag_miss));

        // 3. pad_touches_via: pad r=50, via diam=100 (half=50) -> center at 110 => gap 10.0.
        let v_exact = mk_via(110, 0, 100, 50, l0, l1);
        let v_miss = mk_via(111, 0, 100, 50, l0, l1);
        let v_other = mk_via(0, 0, 100, 50, l1, l2);
        let v_diag_miss = mk_via(100, 100, 100, 50, l0, l1);
        assert!(pad_touches_via(&p0, &v_exact, &layers));
        assert!(!pad_touches_via(&p0, &v_miss, &layers));
        assert!(!pad_touches_via(&p0, &v_other, &layers));
        assert!(!pad_touches_via(&p0, &v_diag_miss, &layers));

        // 4. track_touches_track: widths 100 + 100 -> threshold 110.0.
        let ta = mk_track(0, 0, 100, 0, 100, l0);
        let tb_exact = mk_track(0, 110, 100, 110, 100, l0);
        let tb_miss = mk_track(0, 111, 100, 111, 100, l0);
        let tb_other = mk_track(0, 0, 100, 0, 100, l1);
        assert!(track_touches_track(&ta, &tb_exact));
        assert!(!track_touches_track(&ta, &tb_miss));
        assert!(!track_touches_track(&ta, &tb_other));

        // 5. track_touches_via: track width 100 + via diam 100 -> threshold 110.0.
        let vt_exact = mk_via(50, 110, 100, 50, l0, l1);
        let vt_miss = mk_via(50, 111, 100, 50, l0, l1);
        let vt_other = mk_via(50, 0, 100, 50, l1, l2);
        assert!(track_touches_via(&ta, &vt_exact));
        assert!(!track_touches_via(&ta, &vt_miss));
        assert!(!track_touches_via(&ta, &vt_other));

        // 6. via_touches_via: diam 100 + diam 100 -> threshold 110.0.
        let va = mk_via(0, 0, 100, 50, l0, l0);
        let vb_exact = mk_via(110, 0, 100, 50, l0, l1);
        let vb_miss = mk_via(111, 0, 100, 50, l0, l1);
        let vb_other = mk_via(0, 0, 100, 50, l1, l2);
        assert!(via_touches_via(&va, &vb_exact, &layers));
        assert!(!via_touches_via(&va, &vb_miss, &layers));
        assert!(!via_touches_via(&va, &vb_other, &layers));

        // Zone square [0..10_000, 0..10_000] on l0.
        let poly = mk_square(0, 0, 10_000, 10_000);
        let idx = IndexedFilledPolygon::new(&poly);

        // 7. pad_touches_zone_poly:
        //    - Flashed pad strictly inside (far from edges -> proves contains_point path).
        let pf_in = mk_pad(4, 5_000, 5_000, 100, LayerSet::Single(l0), None);
        assert!(pad_touches_zone_poly(
            &pf_in,
            pad_connectivity_bbox(&pf_in, eps),
            l0,
            &idx
        ));
        //    - Flashed pad outside edge at exact 10 nm vs 11 nm.
        let pf_exact = mk_pad(5, 10_060, 5_000, 100, LayerSet::Single(l0), None); // dist 10.0
        let pf_miss = mk_pad(6, 10_061, 5_000, 100, LayerSet::Single(l0), None); // dist 11.0
        assert!(pad_touches_zone_poly(
            &pf_exact,
            pad_connectivity_bbox(&pf_exact, eps),
            l0,
            &idx
        ));
        assert!(!pad_touches_zone_poly(
            &pf_miss,
            pad_connectivity_bbox(&pf_miss, eps),
            l0,
            &idx
        ));
        //    - Unflashed SMD pad (no drill) inside poly -> false.
        let p_smd_other = mk_pad(7, 5_000, 5_000, 100, LayerSet::Single(l1), None);
        assert!(!pad_touches_zone_poly(
            &p_smd_other,
            pad_connectivity_bbox(&p_smd_other, eps),
            l0,
            &idx
        ));
        //    - Unflashed THT barrel strictly inside (far from edges -> proves contains_point path).
        let pd_in = mk_pad(8, 5_000, 5_000, 40, LayerSet::Single(l1), Some(100));
        assert!(pad_touches_zone_poly(
            &pd_in,
            pad_connectivity_bbox(&pd_in, eps),
            l0,
            &idx
        ));
        //    - Unflashed THT barrel outside edge at exact drill/2 + 10 = 60.0 vs 61.0 and diagonal.
        let pd_exact = mk_pad(9, 10_060, 5_000, 40, LayerSet::Single(l1), Some(100));
        let pd_miss = mk_pad(10, 10_061, 5_000, 40, LayerSet::Single(l1), Some(100));
        let pd_diag_miss = mk_pad(11, 10_050, 10_050, 40, LayerSet::Single(l1), Some(100));
        assert!(pad_touches_zone_poly(
            &pd_exact,
            pad_connectivity_bbox(&pd_exact, eps),
            l0,
            &idx
        ));
        assert!(!pad_touches_zone_poly(
            &pd_miss,
            pad_connectivity_bbox(&pd_miss, eps),
            l0,
            &idx
        ));
        assert!(!pad_touches_zone_poly(
            &pd_diag_miss,
            pad_connectivity_bbox(&pd_diag_miss, eps),
            l0,
            &idx
        ));

        // 8. track_touches_zone_poly:
        //    - Even width 100 -> exact threshold 60.0 (60 true, 61 false, diagonal miss, wrong layer).
        let tz_exact = mk_track(10_060, 2_000, 10_060, 8_000, 100, l0);
        let tz_miss = mk_track(10_061, 2_000, 10_061, 8_000, 100, l0);
        let tz_diag_miss = mk_track(10_050, 10_050, 10_200, 10_050, 100, l0);
        let tz_other = mk_track(5_000, 2_000, 5_000, 8_000, 100, l1);
        assert!(track_touches_zone_poly(
            &tz_exact,
            track_connectivity_bbox(&tz_exact, eps),
            l0,
            &idx
        ));
        assert!(!track_touches_zone_poly(
            &tz_miss,
            track_connectivity_bbox(&tz_miss, eps),
            l0,
            &idx
        ));
        assert!(!track_touches_zone_poly(
            &tz_diag_miss,
            track_connectivity_bbox(&tz_diag_miss, eps),
            l0,
            &idx
        ));
        assert!(!track_touches_zone_poly(
            &tz_other,
            track_connectivity_bbox(&tz_other, eps),
            l0,
            &idx
        ));

        //    - Odd-width (101 nm -> half_f64 = 50.5, threshold = 60.5 nm) at exact boundary:
        //      corner (10_000, 10_000) to (10_060, 10_007): dist = sqrt(3649) ≈ 60.407 <= 60.5 -> true.
        //      corner (10_000, 10_000) to (10_060, 10_008): dist = sqrt(3664) ≈ 60.531 > 60.5 -> false.
        let tz_odd_touch = mk_track(10_060, 10_007, 10_500, 10_007, 101, l0);
        let tz_odd_miss = mk_track(10_060, 10_008, 10_500, 10_008, 101, l0);
        assert!(track_touches_zone_poly(
            &tz_odd_touch,
            track_connectivity_bbox(&tz_odd_touch, eps),
            l0,
            &idx
        ));
        assert!(!track_touches_zone_poly(
            &tz_odd_miss,
            track_connectivity_bbox(&tz_odd_miss, eps),
            l0,
            &idx
        ));
        //    - Bbox 1 nm shy of edge (simulating float/integer boundary) still hits via `.expand(Nm(1))`.
        let shy_bbox = Rect::new(tz_exact.start, tz_exact.end).expand(Nm(59));
        assert!(track_touches_zone_poly(&tz_exact, shy_bbox, l0, &idx));

        //    - seg.start strictly inside (far from edges) and seg.end contact (seg.start outside,
        //      seg.end strictly inside — including with a tight bbox around seg.end missing all edges).
        let tz_both_in = mk_track(4_000, 4_000, 6_000, 6_000, 100, l0);
        assert!(track_touches_zone_poly(
            &tz_both_in,
            track_connectivity_bbox(&tz_both_in, eps),
            l0,
            &idx
        ));
        let tz_end_in = mk_track(15_000, 5_000, 5_000, 5_000, 100, l0);
        assert!(track_touches_zone_poly(
            &tz_end_in,
            track_connectivity_bbox(&tz_end_in, eps),
            l0,
            &idx
        ));
        let tight_end_bbox = Rect::new(tz_end_in.end, tz_end_in.end);
        assert!(
            track_touches_zone_poly(&tz_end_in, tight_end_bbox, l0, &idx),
            "seg.end inside polygon must short-circuit via contains_point(seg.end)"
        );

        // 9. via_touches_zone_poly: strictly inside, exact 60.0 vs 61.0, diagonal miss, wrong span.
        let vz_in = mk_via(5_000, 5_000, 100, 50, l0, l1);
        let vz_exact = mk_via(10_060, 5_000, 100, 50, l0, l1);
        let vz_miss = mk_via(10_061, 5_000, 100, 50, l0, l1);
        let vz_diag_miss = mk_via(10_050, 10_050, 100, 50, l0, l1);
        let vz_other = mk_via(5_000, 5_000, 100, 50, l1, l2);
        assert!(via_touches_zone_poly(
            &vz_in,
            via_connectivity_bbox(&vz_in, eps),
            l0,
            &idx
        ));
        assert!(via_touches_zone_poly(
            &vz_exact,
            via_connectivity_bbox(&vz_exact, eps),
            l0,
            &idx
        ));
        assert!(!via_touches_zone_poly(
            &vz_miss,
            via_connectivity_bbox(&vz_miss, eps),
            l0,
            &idx
        ));
        assert!(!via_touches_zone_poly(
            &vz_diag_miss,
            via_connectivity_bbox(&vz_diag_miss, eps),
            l0,
            &idx
        ));
        assert!(!via_touches_zone_poly(
            &vz_other,
            via_connectivity_bbox(&vz_other, eps),
            l0,
            &idx
        ));
    }

    #[test]
    fn build_net_connectivity_enforces_symmetry_and_all_chains() {
        use crate::board::LayerSet;

        let l0 = LayerId(0);
        let l1 = LayerId(1);
        let layers = [l0, l1];

        // Pad 0 <-> Pad 1 (same layer, upper-triangle root stays 0), Pad 2 decoy on l1.
        let p0 = mk_pad(0, 1_000, 1_000, 200, LayerSet::Single(l0), None);
        let p1 = mk_pad(1, 1_150, 1_000, 200, LayerSet::Single(l0), None);
        let p2 = mk_pad(2, 1_000, 1_000, 200, LayerSet::Single(l1), None);
        // Pad 3 -> Track 1 -> Track 2 -> Via 1 -> Via 2 -> Zone 1 -> Zone 2.
        let p3 = mk_pad(3, 10_000, 1_000, 200, LayerSet::Single(l0), None);
        // Pad 4 -> Via 3 -> Zone 3 (l1).
        let p4 = mk_pad(4, 30_000, 1_000, 200, LayerSet::Single(l0), None);
        // Pad 5 -> Track 3 (odd width 101) -> Zone 4 (l0).
        let p5 = mk_pad(5, 50_000, 1_000, 200, LayerSet::Single(l0), None);
        // Pad 6 -> Zone 5 (l0) directly.
        let p6 = mk_pad(6, 70_000, 1_000, 200, LayerSet::Single(l0), None);
        // Independent symmetric pairs to verify kept root is always the smaller index (j > i):
        // Track 4 <-> Track 5 (isolated from pads), Via 4 <-> Via 5 (isolated from pads),
        // Zone 6 <-> Zone 7 (isolated from pads).
        let t0_dummy = mk_track(90_000, 90_000, 91_000, 90_000, 200, l0);
        let t1 = mk_track(10_000, 1_000, 12_000, 1_000, 200, l0);
        let t2 = mk_track(12_000, 1_000, 13_900, 1_000, 200, l0);
        let t3 = mk_track(50_000, 1_000, 52_000, 1_000, 101, l0);
        let t4_sym = mk_track(80_000, 1_000, 81_000, 1_000, 200, l0);
        let t5_sym = mk_track(81_000, 1_000, 82_000, 1_000, 200, l0);
        // Overlapping-bbox different-layer decoy track (l1) over p3 & t1 (l0):
        // must NOT connect to p3 or t1 (kills `&& -> ||` on Pad<->Track and Track<->Track).
        let t6_decoy_l1 = mk_track(10_000, 1_000, 12_000, 1_000, 200, l1);

        let v0_dummy = mk_via(95_000, 95_000, 400, 200, l0, l0);
        let v1 = mk_via(14_000, 1_000, 200, 100, l0, l0);
        let v2 = mk_via(14_180, 1_000, 200, 100, l0, l1);
        let v3 = mk_via(30_180, 1_000, 200, 100, l0, l1);
        let v4_sym = mk_via(80_000, 5_000, 200, 100, l0, l1);
        let v5_sym = mk_via(80_150, 5_000, 200, 100, l0, l1);
        // Overlapping-bbox different-layer decoy vias (l1..l1):
        // - v6_decoy_l1 overlaps p4 (l0) while clear of v3 (30_180) and z3 (30_250) (kills `&& -> ||` on Pad<->Via)
        // - v7_decoy_l1 overlaps t2 (12_000..13_900, l0) and v1 (14_000, l0..l0) while clear of v2 (14_180)
        //   (kills `&& -> ||` on Track<->Via and Via<->Via)
        let v6_decoy_l1 = mk_via(29_820, 1_000, 200, 100, l1, l1);
        let v7_decoy_l1 = mk_via(13_820, 1_000, 200, 100, l1, l1);

        let z1_fp = mk_square(14_250, 800, 16_000, 1_200);
        let z2_fp = mk_square(16_005, 800, 18_000, 1_200);
        let z3_fp = mk_square(30_250, 800, 31_000, 1_200);
        let z4_fp = mk_square(52_060, 800, 54_000, 1_200); // dist 60 <= 50.5 + 10 = 60.5
        let z5_fp = mk_square(69_800, 800, 71_000, 1_200);
        let z6_sym_fp = mk_square(80_000, 9_000, 81_000, 10_000);
        let z7_sym_fp = mk_square(81_008, 9_000, 82_000, 10_000);
        let z8_other_layer_fp = mk_square(81_008, 9_000, 82_000, 10_000);

        let z1 = IndexedFilledPolygon::new(&z1_fp);
        let z2 = IndexedFilledPolygon::new(&z2_fp);
        let z3 = IndexedFilledPolygon::new(&z3_fp);
        let z4 = IndexedFilledPolygon::new(&z4_fp);
        let z5 = IndexedFilledPolygon::new(&z5_fp);
        let z6 = IndexedFilledPolygon::new(&z6_sym_fp);
        let z7 = IndexedFilledPolygon::new(&z7_sym_fp);
        let z8 = IndexedFilledPolygon::new(&z8_other_layer_fp);

        let pads = [&p0, &p1, &p2, &p3, &p4, &p5, &p6];
        let tracks = [&t0_dummy, &t1, &t2, &t3, &t4_sym, &t5_sym, &t6_decoy_l1];
        let vias = [
            &v0_dummy,
            &v1,
            &v2,
            &v3,
            &v4_sym,
            &v5_sym,
            &v6_decoy_l1,
            &v7_decoy_l1,
        ];
        // Include a `None` entry at index 0 so zone offsets exercise non-zero indices and None skipping.
        let zones = [
            (l0, None),
            (l1, Some(&z1)),
            (l1, Some(&z2)),
            (l1, Some(&z3)),
            (l0, Some(&z4)),
            (l0, Some(&z5)),
            (l0, Some(&z6)),
            (l0, Some(&z7)),
            (l1, Some(&z8)),
        ];

        let mut g = build_net_connectivity(&pads, &tracks, &vias, &zones, &layers);
        assert_eq!(g.track_offset, pads.len());
        assert_eq!(g.via_offset, pads.len() + tracks.len());
        assert_eq!(g.zone_offset, pads.len() + tracks.len() + vias.len());
        assert_eq!(g.total_nodes, g.zone_offset + zones.len());

        // Pad <-> Pad upper-triangle symmetry: root is 0 (smaller index).
        assert_eq!(g.uf.find(0), 0);
        assert_eq!(g.uf.find(1), 0);
        assert!(!g.uf.connected(0, 2));

        // Track <-> Track upper-triangle symmetry: root is track_offset + 4.
        assert_eq!(g.uf.find(g.track_offset + 4), g.track_offset + 4);
        assert_eq!(g.uf.find(g.track_offset + 5), g.track_offset + 4);

        // Via <-> Via upper-triangle symmetry: root is via_offset + 4.
        assert_eq!(g.uf.find(g.via_offset + 4), g.via_offset + 4);
        assert_eq!(g.uf.find(g.via_offset + 5), g.via_offset + 4);

        // Overlapping-bbox different-layer decoys must remain disconnected.
        assert!(!g.uf.connected(3, g.track_offset + 6));
        assert!(!g.uf.connected(g.track_offset + 1, g.track_offset + 6));
        assert!(!g.uf.connected(4, g.via_offset + 6));
        assert!(!g.uf.connected(g.track_offset + 2, g.via_offset + 7));
        assert!(!g.uf.connected(g.via_offset + 1, g.via_offset + 7));

        // Zone <-> Zone symmetry (forward & reverse order): root is zone_offset + 6,
        // and different-layer overlapping z8 stays disconnected.
        assert_eq!(g.uf.find(g.zone_offset + 6), g.zone_offset + 6);
        assert_eq!(g.uf.find(g.zone_offset + 7), g.zone_offset + 6);
        assert!(!g.uf.connected(g.zone_offset + 7, g.zone_offset + 8));

        // Reverse Zone <-> Zone order also connects symmetrically.
        let zones_rev = [(l0, Some(&z7)), (l0, Some(&z6))];
        let mut g_rev = build_net_connectivity(&[], &[], &[], &zones_rev, &layers);
        assert_eq!(g_rev.uf.find(0), 0);
        assert_eq!(g_rev.uf.find(1), 0);

        // End-to-end chains across all element pairs.
        assert!(g.uf.connected(3, g.zone_offset + 1));
        assert!(g.uf.connected(3, g.zone_offset + 2));
        assert!(g.uf.connected(4, g.zone_offset + 3));
        assert!(g.uf.connected(5, g.zone_offset + 4));
        assert!(g.uf.connected(6, g.zone_offset + 5));
        assert!(!g.uf.connected(3, 4));
        assert!(!g.uf.connected(4, 5));
        assert!(!g.uf.connected(5, 6));
    }

    #[test]
    fn build_net_connectivity_filters_invalid_layers_for_tracks_vias_and_zones() {
        use crate::board::LayerSet;

        // Non-contiguous valid layers [0, 2] so LayerId(1) is invalid even though 0 < 1 < 2.
        let l0 = LayerId(0);
        let l_gap = LayerId(1);
        let l2 = LayerId(2);
        let l_bad = LayerId(99);
        let layers = [l0, l2];

        // 1. Invalid-layer track on LayerId(99) must NOT bridge two LayerSet::All THT pads.
        let p_tht_a = mk_pad(0, 0, 0, 1_000, LayerSet::All, Some(500));
        let p_tht_b = mk_pad(1, 5_000, 0, 1_000, LayerSet::All, Some(500));
        let t_bad = mk_track(0, 0, 5_000, 0, 300, l_bad);

        // 2. Invalid-layer track on LayerId(1) (between valid 0 and 2) must NOT bridge two valid
        //    vias spanning 0..=2 (kills omitting track filter in Track loop).
        let v_ok_a = mk_via(20_000, 0, 400, 200, l0, l2);
        let v_ok_b = mk_via(25_000, 0, 400, 200, l0, l2);
        let t_gap = mk_track(20_000, 0, 25_000, 0, 300, l_gap);

        // 3. Invalid vias (valid start + invalid end; invalid start + valid end) must NOT bridge
        //    pads or zones on valid layers l0 and l2.
        let p_l0 = mk_pad(2, 40_000, 0, 1_000, LayerSet::Single(l0), None);
        let p_l2 = mk_pad(3, 40_000, 0, 1_000, LayerSet::Single(l2), None);
        let v_bad_end = mk_via(40_000, 0, 400, 200, l0, l_bad);

        let p_l0_rev = mk_pad(4, 60_000, 0, 1_000, LayerSet::Single(l0), None);
        let p_l2_rev = mk_pad(5, 60_000, 0, 1_000, LayerSet::Single(l2), None);
        let v_bad_start = mk_via(60_000, 0, 400, 200, l_bad, l0);

        // 4. Invalid-layer zones on LayerId(99) must NOT bridge two LayerSet::All THT pads
        //    or merge with each other.
        let p_tht_c = mk_pad(6, 80_000, 0, 1_000, LayerSet::All, Some(500));
        let p_tht_d = mk_pad(7, 85_000, 0, 1_000, LayerSet::All, Some(500));
        let z_bad_a_fp = mk_square(79_000, -1_000, 86_000, 1_000);
        let z_bad_b_fp = mk_square(79_000, -1_000, 86_000, 1_000);
        let z_bad_a = IndexedFilledPolygon::new(&z_bad_a_fp);
        let z_bad_b = IndexedFilledPolygon::new(&z_bad_b_fp);

        // 5. Invalid via overlapping two valid zones on l0 and l2 must NOT bridge them.
        let z_ok_l0_fp = mk_square(99_000, -1_000, 101_000, 1_000);
        let z_ok_l2_fp = mk_square(99_000, -1_000, 101_000, 1_000);
        let z_ok_l0 = IndexedFilledPolygon::new(&z_ok_l0_fp);
        let z_ok_l2 = IndexedFilledPolygon::new(&z_ok_l2_fp);
        let v_bad_zones = mk_via(100_000, 0, 400, 200, l0, l_bad);

        let pads = [
            &p_tht_a, &p_tht_b, &p_l0, &p_l2, &p_l0_rev, &p_l2_rev, &p_tht_c, &p_tht_d,
        ];
        let tracks = [&t_bad, &t_gap];
        let vias = [&v_ok_a, &v_ok_b, &v_bad_end, &v_bad_start, &v_bad_zones];
        let zones = [
            (l_bad, Some(&z_bad_a)),
            (l_bad, Some(&z_bad_b)),
            (l0, Some(&z_ok_l0)),
            (l2, Some(&z_ok_l2)),
        ];

        let mut g = build_net_connectivity(&pads, &tracks, &vias, &zones, &layers);
        assert!(
            !g.uf.connected(0, 1),
            "invalid-layer track must not bridge THT pads"
        );
        assert!(
            !g.uf.connected(g.via_offset, g.via_offset + 1),
            "invalid-layer track must not bridge valid vias"
        );
        assert!(
            !g.uf.connected(2, 3),
            "via with invalid end_layer must not bridge valid layers"
        );
        assert!(
            !g.uf.connected(4, 5),
            "via with invalid start_layer must not bridge valid layers"
        );
        assert!(
            !g.uf.connected(6, 7),
            "invalid-layer zone must not bridge THT pads"
        );
        assert!(
            !g.uf.connected(g.zone_offset, g.zone_offset + 1),
            "invalid-layer zones must not merge with each other"
        );
        assert!(
            !g.uf.connected(g.zone_offset + 2, g.zone_offset + 3),
            "invalid-layer via must not bridge valid zones"
        );
    }

    #[test]
    fn ordered_routable_nets_sorts_by_i128_half_perimeter_then_net_id() {
        use crate::board::Board;

        let mut b = Board::builder("net_order", Rect::from_mm(0.0, 0.0, 100.0, 100.0)).layers(2);
        let n_single = b.add_net("SINGLE");
        let n_long = b.add_net("LONG");
        let n_tie_b = b.add_net("TIE_B");
        let n_tie_a = b.add_net("TIE_A");
        let n_short = b.add_net("SHORT");

        // SINGLE has only 1 pad -> excluded.
        b.add_smd_rect_pad(
            "S1",
            Point::mm(1.0, 1.0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_single),
        );

        // LONG spans extreme i64 coordinates so i64 half-perimeter would overflow.
        let half = i64::MAX / 2 + 1000;
        b.add_smd_rect_pad(
            "L1",
            Point::nm(-half, 0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_long),
        );
        b.add_smd_rect_pad(
            "L2",
            Point::nm(half, 0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_long),
        );

        // TIE_B (lower NetId than TIE_A) and TIE_A both have half-perimeter = 10mm.
        b.add_smd_rect_pad(
            "TB1",
            Point::mm(0.0, 0.0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_tie_b),
        );
        b.add_smd_rect_pad(
            "TB2",
            Point::mm(10.0, 0.0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_tie_b),
        );
        b.add_smd_rect_pad(
            "TA1",
            Point::mm(0.0, 0.0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_tie_a),
        );
        b.add_smd_rect_pad(
            "TA2",
            Point::mm(6.0, 4.0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_tie_a),
        );

        // SHORT has half-perimeter = 3mm, placed at high Y (20..21mm) so `max_y + min_y`
        // (41mm) would mis-sort it after the 10mm tie nets.
        b.add_smd_rect_pad(
            "SH1",
            Point::mm(1.0, 20.0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_short),
        );
        b.add_smd_rect_pad(
            "SH2",
            Point::mm(3.0, 21.0),
            Nm(100),
            Nm(100),
            LayerId::TOP,
            Some(n_short),
        );

        let board = b.build();
        assert_eq!(
            ordered_routable_nets(&board),
            vec![n_short, n_tie_b, n_tie_a, n_long]
        );
    }
}
