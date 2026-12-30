//! **Plane Trunk** acceleration, net/component ordering, and sparse trunk entry-point
//! synthesis helpers for [`ShapeEngine`](super::ShapeEngine) (ADR-0015 / #171).

use std::mem::size_of;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{Board, NetId, Nm, Pad, Point, Rect, SeededComponent, Segment, prim_mst_order};

use crate::astar::AstarEndpoint;
use crate::inflation::octilinear_distance_nm;
use crate::narrowphase::{NarrowphaseCounters, check_via_static_counted};
use crate::spatial::StaticIndex;

pub(super) struct IndexedTrunkAccel<'a> {
    pub(super) layer_idx: u8,
    pub(super) bbox: Option<Rect>,
    pub(super) polys: Vec<IndexedFilledPolygon<'a>>,
}

impl IndexedTrunkAccel<'_> {
    pub(super) fn heap_bytes(&self) -> usize {
        self.polys.capacity() * size_of::<IndexedFilledPolygon<'_>>()
            + self
                .polys
                .iter()
                .map(IndexedFilledPolygon::heap_bytes)
                .sum::<usize>()
    }
}

/// Parameters controlling candidate **Plane Trunk** entry-point synthesis and static
/// Through-Via legality filtering.
pub(super) struct TrunkEntryConfig {
    pub(super) net: NetId,
    pub(super) via_diam: Nm,
    pub(super) via_drill: Nm,
    pub(super) last_layer_idx: u8,
    pub(super) allow_same_layer_entry: bool,
}

/// Return routable nets (`>= 2` pads) ordered deterministically by ascending pad bounding-box
/// perimeter, tie-breaking by ascending [`NetId`] (ADR-0015).
pub(super) fn ordered_routable_nets(board: &Board) -> Vec<NetId> {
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

/// Order the pads of `net` in deterministic `O(n²)` Prim MST visitation order (starting from
/// the first pad index on `net`, tie-breaking by ascending pad index).
pub(super) fn build_net_prim_order(board: &Board, net: NetId) -> Vec<usize> {
    let pads: Vec<usize> = board
        .pads
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net == Some(net))
        .map(|(i, _)| i)
        .collect();
    prim_mst_order(pads.len(), 0, |i, j| {
        octilinear_distance_nm(board.pads[pads[i]].position, board.pads[pads[j]].position)
    })
    .into_iter()
    .map(|idx| pads[idx])
    .collect()
}

/// Order [`SeededComponent`]s in deterministic `O(n²)` Prim MST visitation order starting from
/// `start_comp` (typically a component carrying a **Plane Trunk**, else `0`).
pub(super) fn prim_mst_component_order(
    pads: &[&Pad],
    components: &[SeededComponent],
    trunk_accels: &[IndexedTrunkAccel<'_>],
    start_comp: usize,
) -> Vec<usize> {
    prim_mst_order(components.len(), start_comp, |i, j| {
        let a = &components[i];
        let b = &components[j];
        let mut best = f64::INFINITY;
        for &pa in &a.local_pads {
            let p_a = pads[pa].position;
            for &pb in &b.local_pads {
                best = best.min(octilinear_distance_nm(p_a, pads[pb].position));
            }
            for &ti in &b.trunk_indices {
                if let Some(bb) = trunk_accels[ti].bbox {
                    best = best.min(crate::astar::octilinear_dist_to_rect_nm(p_a, bb));
                }
            }
        }
        for &pb in &b.local_pads {
            let p_b = pads[pb].position;
            for &ti in &a.trunk_indices {
                if let Some(bb) = trunk_accels[ti].bbox {
                    best = best.min(crate::astar::octilinear_dist_to_rect_nm(p_b, bb));
                }
            }
        }
        best
    })
}

#[inline]
pub(super) fn select_start_component(components: &[SeededComponent]) -> usize {
    components
        .iter()
        .position(|c| !c.trunk_indices.is_empty())
        .unwrap_or(0)
}

#[inline]
pub(super) const fn via_spans_layer_idx(lo: u8, hi: u8, layer_idx: u8) -> bool {
    layer_idx >= lo && layer_idx <= hi
}

#[inline]
pub(super) fn is_plain_pad_components(components: &[SeededComponent]) -> bool {
    components.iter().all(|c| {
        c.local_pads.len() == 1
            && c.fixed_track_indices.is_empty()
            && c.fixed_via_indices.is_empty()
            && c.trunk_indices.is_empty()
    })
}

pub(super) fn cap_nearest_endpoints(
    eps: &mut Vec<AstarEndpoint>,
    ref_pts: &[Point],
    max_len: usize,
) {
    if eps.len() > max_len && !ref_pts.is_empty() {
        eps.sort_by(|a, b| {
            let da = min_octilinear_to_points(a.pos, ref_pts);
            let db = min_octilinear_to_points(b.pos, ref_pts);
            da.total_cmp(&db).then_with(|| {
                (a.pos.x.0, a.pos.y.0, a.layer_idx).cmp(&(b.pos.x.0, b.pos.y.0, b.layer_idx))
            })
        });
        eps.truncate(max_len);
    }
}

#[inline]
pub(super) const fn segment_midpoint(edge: Segment) -> Point {
    Point::nm(
        edge.start.x.0 + (edge.end.x.0 - edge.start.x.0) / 2,
        edge.start.y.0 + (edge.end.y.0 - edge.start.y.0) / 2,
    )
}

/// Synthesize sparse candidate landing points inside a **Plane Trunk** for direct same-layer
/// entry or cross-layer drop-via entry (ADR-0015 / #171):
/// 1. Nearest interior point from each stranded pad (offset inward by `via_diameter / 2`,
///    falling back to half-steps / strictly interior point on narrow strips).
/// 2. Sparse inward-offset perimeter points along outer edges.
pub(super) fn synthesize_trunk_entry_points(
    static_idx: &StaticIndex<'_>,
    accel: &IndexedTrunkAccel<'_>,
    stranded_pads: &[Point],
    cfg: &TrunkEntryConfig,
    counters: &mut NarrowphaseCounters,
) -> Vec<Point> {
    let via_r_i64 = cfg.via_diam.half_ceil().0.max(0);
    let via_r = via_r_i64.max(1) as f64;
    let mut raw_pts: Vec<Point> = Vec::new();

    for ip in &accel.polys {
        let outer = ip.outer().polygon();

        // 1. Nearest interior point from each stranded pad (up to 4 pads), checking both
        //    outer boundary and interior hole boundaries (for pads stranded inside a pour void).
        for &pad_pos in stranded_pads.iter().take(4) {
            if ip.contains_point(pad_pos) {
                // Only emit `pad_pos` directly if a Through-Via is statically legal there
                // (avoids creating a zero-distance ViaInPad gravity well on cross-layer trunks).
                if check_via_static_counted(
                    static_idx,
                    pad_pos,
                    cfg.via_diam,
                    cfg.via_drill,
                    0,
                    cfg.last_layer_idx,
                    cfg.net,
                    counters,
                )
                .is_ok()
                {
                    raw_pts.push(pad_pos);
                } else {
                    // Offer nearby octilinear offsets around `pad_pos` that lie inside `ip` and
                    // are statically legal via sites.
                    let step = via_r_i64.saturating_add(500_000);
                    for &(dx, dy) in &crate::inflation::DIRS8 {
                        let cand = Point::nm(
                            pad_pos.x.0.saturating_add(dx * step),
                            pad_pos.y.0.saturating_add(dy * step),
                        );
                        if ip.contains_point(cand)
                            && check_via_static_counted(
                                static_idx,
                                cand,
                                cfg.via_diam,
                                cfg.via_drill,
                                0,
                                cfg.last_layer_idx,
                                cfg.net,
                                counters,
                            )
                            .is_ok()
                        {
                            raw_pts.push(cand);
                        }
                    }
                }
                continue;
            }
            if let Some((closest, edge)) = closest_point_on_filled_perimeter(pad_pos, ip) {
                if let Some(inward) = offset_point_inward_into_filled(closest, edge, via_r, ip) {
                    raw_pts.push(inward);
                } else if ip.contains_point(closest) {
                    raw_pts.push(closest);
                }
            }
        }

        // 2. Sparse inward-offset edge midpoints around the outer perimeter (up to 8 edges).
        let n_edges = outer.vertices.len();
        let stride = (n_edges / 8).max(1);
        for ei in (0..n_edges).step_by(stride).take(8) {
            let edge = ip.outer().edge(ei);
            let mid = segment_midpoint(edge);
            if let Some(inward) = offset_point_inward_into_filled(mid, edge, via_r, ip) {
                raw_pts.push(inward);
            }
        }
    }

    raw_pts.sort_unstable_by_key(|p| (p.x.0, p.y.0));
    raw_pts.dedup();

    if cfg.allow_same_layer_entry {
        return raw_pts;
    }

    // For cross-layer drop-via trunks, prefer statically legal Through-Via sites.
    let mut legal_pts: Vec<Point> = Vec::with_capacity(raw_pts.len());
    for &pt in &raw_pts {
        if check_via_static_counted(
            static_idx,
            pt,
            cfg.via_diam,
            cfg.via_drill,
            0,
            cfg.last_layer_idx,
            cfg.net,
            counters,
        )
        .is_ok()
        {
            legal_pts.push(pt);
        }
    }
    if legal_pts.is_empty() {
        raw_pts
    } else {
        legal_pts
    }
}

pub(super) fn closest_point_on_filled_perimeter(
    p: Point,
    ip: &IndexedFilledPolygon<'_>,
) -> Option<(Point, Segment)> {
    let mut best_d2 = f64::INFINITY;
    let mut best: Option<(Point, Segment)> = None;
    let mut check_ring = |poly: &pcb_core::Polygon| {
        for edge in poly.edges() {
            let ax = edge.start.x.0 as f64;
            let ay = edge.start.y.0 as f64;
            let dx = (edge.end.x.0 - edge.start.x.0) as f64;
            let dy = (edge.end.y.0 - edge.start.y.0) as f64;
            let len2 = dx * dx + dy * dy;
            let t = if len2 != 0.0 {
                (((p.x.0 as f64 - ax) * dx + (p.y.0 as f64 - ay) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let qx = ax + t * dx;
            let qy = ay + t * dy;
            let ex = p.x.0 as f64 - qx;
            let ey = p.y.0 as f64 - qy;
            let d2 = ex * ex + ey * ey;
            if d2 < best_d2 {
                best_d2 = d2;
                best = Some((Point::nm(qx.round() as i64, qy.round() as i64), edge));
            }
        }
    };
    check_ring(ip.outer().polygon());
    for hole in ip.holes() {
        check_ring(hole.polygon());
    }
    best
}

pub(super) fn offset_point_inward_into_filled(
    pt: Point,
    edge: Segment,
    inward_dist: f64,
    ip: &IndexedFilledPolygon<'_>,
) -> Option<Point> {
    let dx = (edge.end.x.0 - edge.start.x.0) as f64;
    let dy = (edge.end.y.0 - edge.start.y.0) as f64;
    let len = dx.hypot(dy);
    if len <= 0.0 {
        return None;
    }
    let nx = -dy / len;
    let ny = dx / len;
    for scale in [1.0, 0.5, 0.25, 0.05] {
        let dist = (inward_dist * scale).max(1.0);
        for sign in [1.0, -1.0] {
            let cand = Point::nm(
                pt.x.0.saturating_add((sign * nx * dist).round() as i64),
                pt.y.0.saturating_add((sign * ny * dist).round() as i64),
            );
            if ip.contains_point(cand) {
                return Some(cand);
            }
        }
    }
    None
}

pub(super) fn min_octilinear_to_points(p: Point, pts: &[Point]) -> f64 {
    pts.iter()
        .map(|&q| octilinear_distance_nm(p, q))
        .fold(f64::INFINITY, f64::min)
}
