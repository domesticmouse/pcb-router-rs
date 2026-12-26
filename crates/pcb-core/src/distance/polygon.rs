use std::ops::ControlFlow;

use crate::board::{Keepout, Pad};
use crate::geom::{Point, Polygon, Rect, Segment};
use crate::solution::FilledPolygon;
use crate::spatial::{IndexedFilledPolygon, IndexedPolygon};
use crate::units::Nm;

use super::pad::{segment_to_pad_closest_nm, segment_to_pad_distance_nm};
use super::segment::{
    point_to_rect_closest_nm, point_to_rect_distance_nm, point_to_segment_closest_nm,
    point_to_segment_distance_nm, segment_to_rect_closest_nm, segment_to_rect_distance_nm,
    segment_to_segment_closest_nm, segment_to_segment_distance_nm, segments_intersect,
};
use super::{ClosestPoints, Vec2};

/// Maximum finite expansion distance (in nm) that can be safely converted to `i64` without overflow.
pub(super) const MAX_SAFE_EXPAND_NM: f64 = 1e18;
const CLAMP_MIN_NM: i64 = -4_000_000_000_000_000_000;
const CLAMP_MAX_NM: i64 = 4_000_000_000_000_000_000;

/// Expand `rect` by `max_dist_nm` (with a 2 nm rounding safety pad), clamping cleanly on
/// infinite or overflow-prone bounds.
#[inline]
pub(super) fn expand_rect_by_nm(rect: Rect, max_dist_nm: f64) -> Rect {
    if max_dist_nm <= MAX_SAFE_EXPAND_NM {
        let pad = Nm((max_dist_nm.ceil() as i64).max(0).saturating_add(2));
        rect.expand(pad)
    } else {
        Rect {
            min: Point::nm(CLAMP_MIN_NM, CLAMP_MIN_NM),
            max: Point::nm(CLAMP_MAX_NM, CLAMP_MAX_NM),
        }
    }
}

// ---------------------------------------------------------------------------
// Point / Segment <-> Polygon
// ---------------------------------------------------------------------------

/// Minimum distance in nanometers from point `p` to a closed polygon's perimeter edges
/// (remains strictly positive when `p` lies strictly inside the polygon).
pub fn point_to_polygon_boundary_distance_nm(p: Point, poly: &Polygon) -> f64 {
    let mut best = f64::INFINITY;
    for edge in poly.edges() {
        let d = point_to_segment_distance_nm(p, edge);
        if d < best {
            best = d;
            if d == 0.0 {
                break;
            }
        }
    }
    best
}

/// Closest points between point `p` (`point_a`) and polygon `poly`'s perimeter (`point_b`).
pub fn point_to_polygon_boundary_closest_nm(p: Point, poly: &Polygon) -> ClosestPoints {
    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: p,
        point_b: p,
    };
    for edge in poly.edges() {
        let cand = point_to_segment_closest_nm(p, edge);
        if cand.distance_nm < best.distance_nm {
            best = cand;
            if cand.distance_nm == 0.0 {
                break;
            }
        }
    }
    best
}

/// Filled-region distance in nanometers from point `p` to polygon `poly` (0 if inside or on boundary).
pub fn point_to_polygon_distance_nm(p: Point, poly: &Polygon) -> f64 {
    if poly.contains_point(p) {
        return 0.0;
    }
    point_to_polygon_boundary_distance_nm(p, poly)
}

/// Closest points between point `p` (`point_a`) and filled polygon `poly` (`point_b`).
pub fn point_to_polygon_closest_nm(p: Point, poly: &Polygon) -> ClosestPoints {
    if poly.contains_point(p) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: p,
            point_b: p,
        };
    }
    point_to_polygon_boundary_closest_nm(p, poly)
}

/// Filled-region distance in nanometers from segment `seg` to polygon `poly` (0 if inside or crossing).
pub fn segment_to_polygon_distance_nm(seg: Segment, poly: &Polygon) -> f64 {
    if poly.contains_point(seg.start) || poly.contains_point(seg.end) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for edge in poly.edges() {
        let d = segment_to_segment_distance_nm(seg, edge);
        if d < best {
            best = d;
            if d == 0.0 {
                break;
            }
        }
    }
    best
}

/// Closest points between segment `seg` (`point_a`) and filled polygon `poly` (`point_b`).
pub fn segment_to_polygon_closest_nm(seg: Segment, poly: &Polygon) -> ClosestPoints {
    if poly.contains_point(seg.start) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.start,
            point_b: seg.start,
        };
    }
    if poly.contains_point(seg.end) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.end,
            point_b: seg.end,
        };
    }
    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: seg.start,
        point_b: seg.start,
    };
    for edge in poly.edges() {
        let cand = segment_to_segment_closest_nm(seg, edge);
        if cand.distance_nm < best.distance_nm {
            best = cand;
            if cand.distance_nm == 0.0 {
                break;
            }
        }
    }
    best
}

// ---------------------------------------------------------------------------
// Pad <-> Polygon
// ---------------------------------------------------------------------------

/// Filled-region edge-to-edge distance in nanometers from `pad`'s copper shape
/// to polygon `poly` (`0.0` if overlapping or touching).
///
/// Keyhole-seam safe: containment is tested via `poly.contains_point(pad.position)`
/// and perimeter distances are measured to `poly`'s edges.
pub fn pad_to_polygon_distance_nm(pad: &Pad, poly: &Polygon) -> f64 {
    if poly.vertices.is_empty() {
        return f64::INFINITY;
    }
    if poly.contains_point(pad.position) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for edge in poly.edges() {
        let d = segment_to_pad_distance_nm(edge, pad);
        if d < best {
            best = d;
            if d == 0.0 {
                break;
            }
        }
    }
    best
}

/// Closest points between `pad`'s copper boundary (`point_a`) and filled polygon
/// `poly` (`point_b`).
pub fn pad_to_polygon_closest_nm(pad: &Pad, poly: &Polygon) -> ClosestPoints {
    if poly.vertices.is_empty() {
        return ClosestPoints {
            distance_nm: f64::INFINITY,
            point_a: pad.position,
            point_b: pad.position,
        };
    }
    if poly.contains_point(pad.position) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: pad.position,
            point_b: pad.position,
        };
    }
    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: pad.position,
        point_b: poly.vertices[0],
    };
    for edge in poly.edges() {
        let cand = segment_to_pad_closest_nm(edge, pad);
        if cand.distance_nm < best.distance_nm {
            best = ClosestPoints {
                distance_nm: cand.distance_nm,
                point_a: cand.point_b,
                point_b: cand.point_a,
            };
            if cand.distance_nm == 0.0 {
                break;
            }
        }
    }
    best
}

// ---------------------------------------------------------------------------
// Polygon <-> Polygon
// ---------------------------------------------------------------------------

/// Filled-region distance in nanometers between polygons `a` and `b`
/// (`0.0` if touching, intersecting, or one contains the other).
///
/// Keyhole-seam safe via even-odd containment plus edge-to-edge minimum distance.
pub fn polygon_to_polygon_distance_nm(a: &Polygon, b: &Polygon) -> f64 {
    let (Some(&a0), Some(&b0)) = (a.vertices.first(), b.vertices.first()) else {
        return f64::INFINITY;
    };
    if b.contains_point(a0) || a.contains_point(b0) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for ea in a.edges() {
        for eb in b.edges() {
            let d = segment_to_segment_distance_nm(ea, eb);
            if d < best {
                best = d;
                if d == 0.0 {
                    return 0.0;
                }
            }
        }
    }
    best
}

/// Closest points between filled polygon `a` (`point_a`) and filled polygon `b` (`point_b`).
pub fn polygon_to_polygon_closest_nm(a: &Polygon, b: &Polygon) -> ClosestPoints {
    let (Some(&a0), Some(&b0)) = (a.vertices.first(), b.vertices.first()) else {
        return ClosestPoints {
            distance_nm: f64::INFINITY,
            point_a: Point::default(),
            point_b: Point::default(),
        };
    };
    if b.contains_point(a0) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: a0,
            point_b: a0,
        };
    }
    if a.contains_point(b0) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: b0,
            point_b: b0,
        };
    }
    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: a0,
        point_b: b0,
    };
    for ea in a.edges() {
        for eb in b.edges() {
            let cand = segment_to_segment_closest_nm(ea, eb);
            if cand.distance_nm < best.distance_nm {
                best = cand;
                if cand.distance_nm == 0.0 {
                    return best;
                }
            }
        }
    }
    best
}

// ---------------------------------------------------------------------------
// Point / Segment <-> Keepout
// ---------------------------------------------------------------------------

/// Distance in nanometers from point `p` to keepout `ko` (0 if inside).
#[inline]
pub fn point_to_keepout_distance_nm(p: Point, ko: &Keepout) -> f64 {
    if let Some(poly) = &ko.polygon {
        point_to_polygon_distance_nm(p, poly)
    } else {
        point_to_rect_distance_nm(p, ko.rect)
    }
}

/// Closest points between point `p` (`point_a`) and keepout `ko` (`point_b`).
#[inline]
pub fn point_to_keepout_closest_nm(p: Point, ko: &Keepout) -> ClosestPoints {
    if let Some(poly) = &ko.polygon {
        point_to_polygon_closest_nm(p, poly)
    } else {
        point_to_rect_closest_nm(p, ko.rect)
    }
}

/// Distance in nanometers from segment `seg` to keepout `ko` (0 if inside or crossing).
#[inline]
pub fn segment_to_keepout_distance_nm(seg: Segment, ko: &Keepout) -> f64 {
    if let Some(poly) = &ko.polygon {
        segment_to_polygon_distance_nm(seg, poly)
    } else {
        segment_to_rect_distance_nm(seg, ko.rect)
    }
}

/// Closest points between segment `seg` (`point_a`) and keepout `ko` (`point_b`).
#[inline]
pub fn segment_to_keepout_closest_nm(seg: Segment, ko: &Keepout) -> ClosestPoints {
    if let Some(poly) = &ko.polygon {
        segment_to_polygon_closest_nm(seg, poly)
    } else {
        segment_to_rect_closest_nm(seg, ko.rect)
    }
}

/// Filled-region distance in nanometers from polygon `poly` to keepout `ko` (`0.0` if touching/overlapping).
pub fn polygon_to_keepout_distance_nm(poly: &Polygon, ko: &Keepout) -> f64 {
    if let Some(kpoly) = &ko.polygon {
        return polygon_to_polygon_distance_nm(poly, kpoly);
    }
    let Some(&v0) = poly.vertices.first() else {
        return f64::INFINITY;
    };
    if ko.rect.contains_point(v0) || poly.contains_point(ko.rect.min) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for edge in poly.edges() {
        let d = segment_to_rect_distance_nm(edge, ko.rect);
        if d < best {
            best = d;
            if d == 0.0 {
                break;
            }
        }
    }
    best
}

/// Closest points between filled polygon `poly` (`point_a`) and keepout `ko` (`point_b`).
pub fn polygon_to_keepout_closest_nm(poly: &Polygon, ko: &Keepout) -> ClosestPoints {
    if let Some(kpoly) = &ko.polygon {
        return polygon_to_polygon_closest_nm(poly, kpoly);
    }
    let Some(&v0) = poly.vertices.first() else {
        return ClosestPoints {
            distance_nm: f64::INFINITY,
            point_a: Point::default(),
            point_b: ko.rect.min,
        };
    };
    if ko.rect.contains_point(v0) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: v0,
            point_b: v0,
        };
    }
    if poly.contains_point(ko.rect.min) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: ko.rect.min,
            point_b: ko.rect.min,
        };
    }
    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: v0,
        point_b: ko.rect.min,
    };
    for edge in poly.edges() {
        let cand = segment_to_rect_closest_nm(edge, ko.rect);
        if cand.distance_nm < best.distance_nm {
            best = cand;
            if cand.distance_nm == 0.0 {
                break;
            }
        }
    }
    best
}

/// Test whether filled copper polygon `poly` enters the eroded strict interior of keepout `ko`,
/// `{ p in K : dist(p, dK) > min_penetration_nm }`, returning a witness point inside the overlap.
///
/// Per ADR-0002, boundary distance is queried exclusively against `ko` and never against `poly`,
/// so **Keyhole Seams** inside `poly` cannot cause false positives, while flush `0 nm` keepout
/// cutouts and `+-1 nm` circular quantization jitter remain permitted.
pub fn polygon_overlaps_keepout_nm(
    poly: &Polygon,
    ko: &Keepout,
    min_penetration_nm: f64,
) -> Option<Point> {
    indexed_polygon_overlaps_keepout_nm(&IndexedPolygon::unindexed(poly), ko, min_penetration_nm)
}

/// BVH-accelerated [`polygon_overlaps_keepout_nm`] operating on an [`IndexedPolygon`].
///
/// Sorts candidate BVH edge indices in ascending order before testing vertices and
/// crossing chord midpoints so the returned witness `Point` is bit-for-bit identical
/// to [`polygon_overlaps_keepout_nm`] while avoiding any `O(V)` fallback rescan.
pub fn indexed_polygon_overlaps_keepout_nm(
    ipoly: &IndexedPolygon<'_>,
    ko: &Keepout,
    min_penetration_nm: f64,
) -> Option<Point> {
    let poly = ipoly.polygon();
    if !poly.is_valid() {
        return None;
    }
    let poly_bbox = ipoly.bbox()?;
    if !poly_bbox.intersects(ko.rect) {
        return None;
    }
    let eps = min_penetration_nm.max(0.0);

    // Rectangular keepout: exact inset rectangle `{ p in rect : dist(p, d_rect) > eps }`.
    let Some(kpoly) = &ko.polygon else {
        let inset_nm = eps.floor() as i64 + 1;
        let inner = ko.rect.inset(Nm(inset_nm))?;
        if !poly_bbox.intersects(inner) {
            return None;
        }
        let center = inner.center();
        if ipoly.contains_point(center) {
            return Some(center);
        }
        let mut cand_indices = Vec::new();
        let _ = ipoly.query_edge_indices_while(inner, |idx, _| {
            cand_indices.push(idx);
            ControlFlow::Continue(())
        });
        cand_indices.sort_unstable();
        for &idx in &cand_indices {
            let v = poly.vertices[idx];
            if inner.contains_point(v) {
                return Some(v);
            }
        }
        for &idx in &cand_indices {
            let edge = ipoly.edge(idx);
            let cp = segment_to_rect_closest_nm(edge, inner);
            if cp.distance_nm == 0.0 {
                return Some(cp.point_a);
            }
        }
        return None;
    };

    if !kpoly.is_valid() {
        return None;
    }

    let mut cand_indices = Vec::new();
    let _ = ipoly.query_edge_indices_while(ko.rect, |idx, _| {
        cand_indices.push(idx);
        ControlFlow::Continue(())
    });
    cand_indices.sort_unstable();

    // 1. Zone vertices strictly inside the eroded keepout interior.
    for &idx in &cand_indices {
        let v = poly.vertices[idx];
        if ko.rect.contains_point(v)
            && kpoly.contains_point(v)
            && point_to_polygon_boundary_distance_nm(v, kpoly) > eps
        {
            return Some(v);
        }
    }

    // 2. Crossing chord midpoints of zone edges entering the keepout.
    let mut ts = Vec::new();
    for &idx in &cand_indices {
        let edge = ipoly.edge(idx);
        ts.clear();
        if kpoly.contains_point(edge.start) {
            ts.push(0.0);
        }
        if kpoly.contains_point(edge.end) {
            ts.push(1.0);
        }
        let da = Vec2::from_point(edge.end).sub(Vec2::from_point(edge.start));
        let len_sq = da.len_sq();
        for ke in kpoly.edges() {
            if !edge.bbox().intersects(ke.bbox()) {
                continue;
            }
            if let Some(hit) = segments_intersect(edge, ke) {
                let t = if len_sq > 0.0 {
                    (Vec2::from_point(hit)
                        .sub(Vec2::from_point(edge.start))
                        .dot(da)
                        / len_sq)
                        .clamp(0.0, 1.0)
                } else {
                    0.0
                };
                ts.push(t);
            }
        }
        if ts.len() >= 2 {
            ts.sort_by(f64::total_cmp);
            for w in ts.windows(2) {
                if w[1] - w[0] <= 1e-12 {
                    continue;
                }
                let tm = 0.5 * (w[0] + w[1]);
                let mid = Point::nm(
                    (edge.start.x.0 as f64 + tm * da.x).round() as i64,
                    (edge.start.y.0 as f64 + tm * da.y).round() as i64,
                );
                if kpoly.contains_point(mid)
                    && point_to_polygon_boundary_distance_nm(mid, kpoly) > eps
                {
                    return Some(mid);
                }
            }
        }
    }

    // 3. Inward-offset keepout edge samples (catches enclosing pours and corner overlaps).
    let ccw = kpoly.twice_signed_area_i128() >= 0;
    let offset = eps + 2.0;
    for ke in kpoly.edges() {
        let dx = (ke.end.x.0 - ke.start.x.0) as f64;
        let dy = (ke.end.y.0 - ke.start.y.0) as f64;
        let len = dx.hypot(dy);
        if len <= 0.0 {
            continue;
        }
        let (nx, ny) = if ccw {
            (-dy / len, dx / len)
        } else {
            (dy / len, -dx / len)
        };
        let mx = 0.5 * (ke.start.x.0 as f64 + ke.end.x.0 as f64);
        let my = 0.5 * (ke.start.y.0 as f64 + ke.end.y.0 as f64);
        let sample = Point::nm(
            (mx + nx * offset).round() as i64,
            (my + ny * offset).round() as i64,
        );
        if poly_bbox.contains_point(sample)
            && kpoly.contains_point(sample)
            && point_to_polygon_boundary_distance_nm(sample, kpoly) > eps
            && ipoly.contains_point(sample)
        {
            return Some(sample);
        }
    }

    // 4. Keepout centroid fallback (covers narrow or small polygons where edge samples overshoot).
    let n = kpoly.vertices.len() as f64;
    let sum_x: f64 = kpoly.vertices.iter().map(|v| v.x.0 as f64).sum();
    let sum_y: f64 = kpoly.vertices.iter().map(|v| v.y.0 as f64).sum();
    let centroid = Point::nm((sum_x / n).round() as i64, (sum_y / n).round() as i64);
    if poly_bbox.contains_point(centroid)
        && kpoly.contains_point(centroid)
        && point_to_polygon_boundary_distance_nm(centroid, kpoly) > eps
        && ipoly.contains_point(centroid)
    {
        return Some(centroid);
    }

    None
}

// ---------------------------------------------------------------------------
// IndexedPolygon Bounded Queries (BVH-accelerated with deterministic tie-breaking)
// ---------------------------------------------------------------------------

/// Closest points between point `p` (`point_a`) and `ipoly`'s perimeter (`point_b`),
/// using BVH pruning when `ipoly` is indexed and lowest-edge-index tie-breaking.
pub fn point_to_indexed_polygon_boundary_closest_nm(
    p: Point,
    ipoly: &IndexedPolygon<'_>,
) -> ClosestPoints {
    let poly = ipoly.polygon();
    if poly.vertices.is_empty() {
        return ClosestPoints {
            distance_nm: f64::INFINITY,
            point_a: p,
            point_b: p,
        };
    }
    let seed = point_to_segment_closest_nm(p, ipoly.edge(0));
    let mut best = (seed, 0usize);
    let q = expand_rect_by_nm(Rect::new(p, p), seed.distance_nm);
    let _ = ipoly.query_edge_indices_while(q, |idx, edge| {
        let cand = point_to_segment_closest_nm(p, edge);
        if cand.distance_nm < best.0.distance_nm
            || (cand.distance_nm == best.0.distance_nm && idx < best.1)
        {
            best = (cand, idx);
        }
        ControlFlow::Continue(())
    });
    best.0
}

/// Closest points between point `p` (`point_a`) and filled [`IndexedPolygon`] `ipoly`
/// (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
///
/// Uses deterministic lowest-edge-index tie-breaking for bit-for-bit parity with
/// [`point_to_polygon_closest_nm`].
pub fn point_to_indexed_polygon_closest_within_nm(
    p: Point,
    ipoly: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if ipoly.polygon().vertices.is_empty() || max_dist_nm < 0.0 {
        return None;
    }
    let poly_bbox = ipoly.bbox()?;
    let q = expand_rect_by_nm(Rect::new(p, p), max_dist_nm);
    if !poly_bbox.intersects(q) {
        return None;
    }
    if ipoly.contains_point(p) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: p,
            point_b: p,
        });
    }
    let mut best: Option<(ClosestPoints, usize)> = None;
    let _ = ipoly.query_edge_indices_while(q, |idx, edge| {
        let cand = point_to_segment_closest_nm(p, edge);
        if cand.distance_nm <= max_dist_nm {
            let better = match best {
                None => true,
                Some((b, bi)) => {
                    cand.distance_nm < b.distance_nm
                        || (cand.distance_nm == b.distance_nm && idx < bi)
                }
            };
            if better {
                best = Some((cand, idx));
            }
        }
        ControlFlow::Continue(())
    });
    best.map(|(cp, _)| cp)
}

/// Closest points between segment `seg` (`point_a`) and filled [`IndexedPolygon`] `ipoly`
/// (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
///
/// Uses deterministic lowest-edge-index tie-breaking for bit-for-bit parity with
/// [`segment_to_polygon_closest_nm`].
pub fn segment_to_indexed_polygon_closest_within_nm(
    seg: Segment,
    ipoly: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if ipoly.polygon().vertices.is_empty() || max_dist_nm < 0.0 {
        return None;
    }
    let poly_bbox = ipoly.bbox()?;
    let q = expand_rect_by_nm(seg.bbox(), max_dist_nm);
    if !poly_bbox.intersects(q) {
        return None;
    }
    if ipoly.contains_point(seg.start) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.start,
            point_b: seg.start,
        });
    }
    if ipoly.contains_point(seg.end) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.end,
            point_b: seg.end,
        });
    }
    let mut best: Option<(ClosestPoints, usize)> = None;
    let _ = ipoly.query_edge_indices_while(q, |idx, edge| {
        let cand = segment_to_segment_closest_nm(seg, edge);
        if cand.distance_nm <= max_dist_nm {
            let better = match best {
                None => true,
                Some((b, bi)) => {
                    cand.distance_nm < b.distance_nm
                        || (cand.distance_nm == b.distance_nm && idx < bi)
                }
            };
            if better {
                best = Some((cand, idx));
            }
        }
        ControlFlow::Continue(())
    });
    best.map(|(cp, _)| cp)
}

/// Closest points between `pad`'s copper boundary (`point_a`) and filled [`IndexedPolygon`]
/// `ipoly` (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
///
/// Uses deterministic lowest-edge-index tie-breaking for bit-for-bit parity with
/// [`pad_to_polygon_closest_nm`].
pub fn pad_to_indexed_polygon_closest_within_nm(
    pad: &Pad,
    ipoly: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if ipoly.polygon().vertices.is_empty() || max_dist_nm < 0.0 {
        return None;
    }
    let poly_bbox = ipoly.bbox()?;
    let q = expand_rect_by_nm(pad.bbox(), max_dist_nm);
    if !poly_bbox.intersects(q) {
        return None;
    }
    if ipoly.contains_point(pad.position) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: pad.position,
            point_b: pad.position,
        });
    }
    let mut best: Option<(ClosestPoints, usize)> = None;
    let _ = ipoly.query_edge_indices_while(q, |idx, edge| {
        let cand = segment_to_pad_closest_nm(edge, pad);
        if cand.distance_nm <= max_dist_nm {
            let better = match best {
                None => true,
                Some((b, bi)) => {
                    cand.distance_nm < b.distance_nm
                        || (cand.distance_nm == b.distance_nm && idx < bi)
                }
            };
            if better {
                best = Some((
                    ClosestPoints {
                        distance_nm: cand.distance_nm,
                        point_a: cand.point_b,
                        point_b: cand.point_a,
                    },
                    idx,
                ));
            }
        }
        ControlFlow::Continue(())
    });
    best.map(|(cp, _)| cp)
}

/// Closest points between filled [`IndexedPolygon`] `a` (`point_a`) and `b` (`point_b`),
/// returning `Some` iff their filled-region distance is `<= max_dist_nm`.
///
/// Uses dual-BVH overlap-window pruning (smaller polygon driving larger) and deterministic
/// lexicographical `(edge_a_idx, edge_b_idx)` tie-breaking for bit-for-bit parity with
/// [`polygon_to_polygon_closest_nm`].
pub fn indexed_polygon_to_indexed_polygon_closest_within_nm(
    a: &IndexedPolygon<'_>,
    b: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    let (Some(&a0), Some(&b0)) = (a.polygon().vertices.first(), b.polygon().vertices.first())
    else {
        return None;
    };
    if max_dist_nm < 0.0 {
        return None;
    }
    let (Some(a_bb), Some(b_bb)) = (a.bbox(), b.bbox()) else {
        return None;
    };
    let a_exp = expand_rect_by_nm(a_bb, max_dist_nm);
    if !a_exp.intersects(b_bb) {
        return None;
    }
    if b.contains_point(a0) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: a0,
            point_b: a0,
        });
    }
    if a.contains_point(b0) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: b0,
            point_b: b0,
        });
    }

    let b_exp = expand_rect_by_nm(b_bb, max_dist_nm);
    let overlap = Rect {
        min: Point::new(a_exp.min.x.max(b_exp.min.x), a_exp.min.y.max(b_exp.min.y)),
        max: Point::new(a_exp.max.x.min(b_exp.max.x), a_exp.max.y.min(b_exp.max.y)),
    };

    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let a_drives = a
        .polygon()
        .vertices
        .len()
        .cmp(&b.polygon().vertices.len())
        .is_le();

    let mut consider = |ia: usize, ea: Segment, ib: usize, eb: Segment| -> ControlFlow<()> {
        let cand = segment_to_segment_closest_nm(ea, eb);
        if cand.distance_nm <= max_dist_nm {
            let better = match best {
                None => true,
                Some((cur, cur_ia, cur_ib)) => {
                    cand.distance_nm < cur.distance_nm
                        || (cand.distance_nm == cur.distance_nm && (ia, ib) < (cur_ia, cur_ib))
                }
            };
            if better {
                best = Some((cand, ia, ib));
            }
        }
        ControlFlow::Continue(())
    };

    if a_drives {
        let _ = a.query_edge_indices_while(overlap, |ia, ea| {
            let q = expand_rect_by_nm(ea.bbox(), max_dist_nm);
            b.query_edge_indices_while(q, |ib, eb| consider(ia, ea, ib, eb))
        });
    } else {
        let _ = b.query_edge_indices_while(overlap, |ib, eb| {
            let q = expand_rect_by_nm(eb.bbox(), max_dist_nm);
            a.query_edge_indices_while(q, |ia, ea| consider(ia, ea, ib, eb))
        });
    }

    best.map(|(cp, _, _)| cp)
}

/// Returns `true` iff filled [`IndexedPolygon`]s `a` and `b` lie within `max_dist_nm`
/// (filled-region distance `<= max_dist_nm`), breaking immediately on the first contact.
///
/// Keyhole-seam safe via [`IndexedPolygon::contains_point`] plus dual-BVH edge proximity.
pub fn indexed_polygons_within_distance_nm(
    a: &IndexedPolygon<'_>,
    b: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> bool {
    let (Some(&a0), Some(&b0)) = (a.polygon().vertices.first(), b.polygon().vertices.first())
    else {
        return false;
    };
    if max_dist_nm < 0.0 {
        return false;
    }
    let (Some(a_bb), Some(b_bb)) = (a.bbox(), b.bbox()) else {
        return false;
    };
    let a_exp = expand_rect_by_nm(a_bb, max_dist_nm);
    if !a_exp.intersects(b_bb) {
        return false;
    }
    if b.contains_point(a0) || a.contains_point(b0) {
        return true;
    }

    let b_exp = expand_rect_by_nm(b_bb, max_dist_nm);
    let overlap = Rect {
        min: Point::new(a_exp.min.x.max(b_exp.min.x), a_exp.min.y.max(b_exp.min.y)),
        max: Point::new(a_exp.max.x.min(b_exp.max.x), a_exp.max.y.min(b_exp.max.y)),
    };
    let (small, large) = if a
        .polygon()
        .vertices
        .len()
        .cmp(&b.polygon().vertices.len())
        .is_le()
    {
        (a, b)
    } else {
        (b, a)
    };
    small
        .query_edges_while(overlap, |es| {
            let q = expand_rect_by_nm(es.bbox(), max_dist_nm);
            large.query_edges_while(q, |el| {
                if segment_to_segment_distance_nm(es, el) <= max_dist_nm {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
        })
        .is_break()
}

// ---------------------------------------------------------------------------
// IndexedFilledPolygon (Hole-Aware) Queries
// ---------------------------------------------------------------------------

/// Hole-aware [`indexed_polygon_overlaps_keepout_nm`] operating on an [`IndexedFilledPolygon`]
/// (`outer \ union(holes)`).
///
/// Delegates directly to [`indexed_polygon_overlaps_keepout_nm`] when `fp.holes()` is empty
/// (preserving legacy **Keyhole Seam** behavior).
pub fn indexed_filled_polygon_overlaps_keepout_nm(
    fp: &IndexedFilledPolygon<'_>,
    ko: &Keepout,
    min_penetration_nm: f64,
) -> Option<Point> {
    if fp.holes().is_empty() {
        return indexed_polygon_overlaps_keepout_nm(fp.outer(), ko, min_penetration_nm);
    }
    if !fp.filled_polygon().is_valid() {
        return None;
    }
    let poly_bbox = fp.bbox()?;
    if !poly_bbox.intersects(ko.rect) {
        return None;
    }
    let eps = min_penetration_nm.max(0.0);

    // Rectangular keepout: exact inset rectangle `{ p in rect : dist(p, d_rect) > eps }`.
    let Some(kpoly) = &ko.polygon else {
        let inset_nm = eps.floor() as i64 + 1;
        let inner = ko.rect.inset(Nm(inset_nm))?;
        if !poly_bbox.intersects(inner) {
            return None;
        }
        let center = inner.center();
        if fp.contains_point(center) {
            return Some(center);
        }
        let mut cands: Vec<(usize, usize, Segment)> = Vec::new();
        let _ = fp.query_all_ring_edges_while(inner, |ring_idx, edge_idx, seg| {
            cands.push((ring_idx, edge_idx, seg));
            ControlFlow::Continue(())
        });
        cands.sort_unstable_by_key(|&(r, e, _)| (r, e));
        for &(_, _, edge) in &cands {
            if inner.contains_point(edge.start) {
                return Some(edge.start);
            }
        }
        for &(_, _, edge) in &cands {
            let cp = segment_to_rect_closest_nm(edge, inner);
            if cp.distance_nm == 0.0 {
                return Some(cp.point_a);
            }
        }
        return None;
    };

    if !kpoly.is_valid() {
        return None;
    }

    let mut cands: Vec<(usize, usize, Segment)> = Vec::new();
    let _ = fp.query_all_ring_edges_while(ko.rect, |ring_idx, edge_idx, seg| {
        cands.push((ring_idx, edge_idx, seg));
        ControlFlow::Continue(())
    });
    cands.sort_unstable_by_key(|&(r, e, _)| (r, e));

    // 1. Outer or hole vertices strictly inside the eroded keepout interior.
    for &(_, _, edge) in &cands {
        let v = edge.start;
        if ko.rect.contains_point(v)
            && kpoly.contains_point(v)
            && point_to_polygon_boundary_distance_nm(v, kpoly) > eps
        {
            return Some(v);
        }
    }

    // 2. Crossing chord midpoints of outer or hole edges entering the keepout.
    let mut ts = Vec::new();
    for &(_, _, edge) in &cands {
        ts.clear();
        if kpoly.contains_point(edge.start) {
            ts.push(0.0);
        }
        if kpoly.contains_point(edge.end) {
            ts.push(1.0);
        }
        let da = Vec2::from_point(edge.end).sub(Vec2::from_point(edge.start));
        let len_sq = da.len_sq();
        if len_sq == 0.0 {
            continue;
        }
        for ke in kpoly.edges() {
            if !edge.bbox().intersects(ke.bbox()) {
                continue;
            }
            if let Some(hit) = segments_intersect(edge, ke) {
                let t = (Vec2::from_point(hit)
                    .sub(Vec2::from_point(edge.start))
                    .dot(da)
                    / len_sq)
                    .clamp(0.0, 1.0);
                ts.push(t);
            }
        }
        if ts.len() >= 2 {
            ts.sort_by(f64::total_cmp);
            for w in ts.windows(2) {
                let tm = 0.5 * (w[0] + w[1]);
                let mid = Point::nm(
                    (edge.start.x.0 as f64 + tm * da.x).round() as i64,
                    (edge.start.y.0 as f64 + tm * da.y).round() as i64,
                );
                if kpoly.contains_point(mid)
                    && point_to_polygon_boundary_distance_nm(mid, kpoly) > eps
                {
                    return Some(mid);
                }
            }
        }
    }

    // 3. Inward-offset keepout edge samples tested against hole-aware `fp.contains_point`.
    let ccw = kpoly.twice_signed_area_i128() >= 0;
    let offset = eps + 2.0;
    for ke in kpoly.edges() {
        let dx = (ke.end.x.0 - ke.start.x.0) as f64;
        let dy = (ke.end.y.0 - ke.start.y.0) as f64;
        let len = dx.hypot(dy);
        if len <= 0.0 {
            continue;
        }
        let (nx, ny) = if ccw {
            (-dy / len, dx / len)
        } else {
            (dy / len, -dx / len)
        };
        let mx = 0.5 * (ke.start.x.0 as f64 + ke.end.x.0 as f64);
        let my = 0.5 * (ke.start.y.0 as f64 + ke.end.y.0 as f64);
        let sample = Point::nm(
            (mx + nx * offset).round() as i64,
            (my + ny * offset).round() as i64,
        );
        if poly_bbox.contains_point(sample)
            && kpoly.contains_point(sample)
            && point_to_polygon_boundary_distance_nm(sample, kpoly) > eps
            && fp.contains_point(sample)
        {
            return Some(sample);
        }
    }

    // 4. Keepout centroid fallback tested against hole-aware `fp.contains_point`.
    let n = kpoly.vertices.len() as f64;
    let sum_x: f64 = kpoly.vertices.iter().map(|v| v.x.0 as f64).sum();
    let sum_y: f64 = kpoly.vertices.iter().map(|v| v.y.0 as f64).sum();
    let centroid = Point::nm((sum_x / n).round() as i64, (sum_y / n).round() as i64);
    if poly_bbox.contains_point(centroid)
        && kpoly.contains_point(centroid)
        && point_to_polygon_boundary_distance_nm(centroid, kpoly) > eps
        && fp.contains_point(centroid)
    {
        return Some(centroid);
    }

    None
}

/// Hole-aware closest points between point `p` (`point_a`) and [`IndexedFilledPolygon`] `fp`
/// (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
pub fn point_to_indexed_filled_polygon_closest_within_nm(
    p: Point,
    fp: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if fp.holes().is_empty() {
        return point_to_indexed_polygon_closest_within_nm(p, fp.outer(), max_dist_nm);
    }
    if max_dist_nm < 0.0 {
        return None;
    }
    let poly_bbox = fp.bbox()?;
    let q = expand_rect_by_nm(Rect::new(p, p), max_dist_nm);
    if !poly_bbox.intersects(q) {
        return None;
    }
    if fp.contains_point(p) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: p,
            point_b: p,
        });
    }
    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let _ = fp.query_all_ring_edges_while(q, |ring_idx, edge_idx, edge| {
        let cand = point_to_segment_closest_nm(p, edge);
        if cand.distance_nm <= max_dist_nm {
            let better = best.is_none_or(|(b, br, bi)| {
                cand.distance_nm
                    .total_cmp(&b.distance_nm)
                    .then_with(|| (ring_idx, edge_idx).cmp(&(br, bi)))
                    .is_lt()
            });
            if better {
                best = Some((cand, ring_idx, edge_idx));
            }
        }
        ControlFlow::Continue(())
    });
    best.map(|(cp, _, _)| cp)
}

/// Hole-aware closest points between segment `seg` (`point_a`) and [`IndexedFilledPolygon`] `fp`
/// (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
pub fn segment_to_indexed_filled_polygon_closest_within_nm(
    seg: Segment,
    fp: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if fp.holes().is_empty() {
        return segment_to_indexed_polygon_closest_within_nm(seg, fp.outer(), max_dist_nm);
    }
    if max_dist_nm < 0.0 {
        return None;
    }
    let poly_bbox = fp.bbox()?;
    let q = expand_rect_by_nm(seg.bbox(), max_dist_nm);
    if !poly_bbox.intersects(q) {
        return None;
    }
    if fp.contains_point(seg.start) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.start,
            point_b: seg.start,
        });
    }
    if fp.contains_point(seg.end) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.end,
            point_b: seg.end,
        });
    }
    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let _ = fp.query_all_ring_edges_while(q, |ring_idx, edge_idx, edge| {
        let cand = segment_to_segment_closest_nm(seg, edge);
        if cand.distance_nm <= max_dist_nm {
            let better = best.is_none_or(|(b, br, bi)| {
                cand.distance_nm
                    .total_cmp(&b.distance_nm)
                    .then_with(|| (ring_idx, edge_idx).cmp(&(br, bi)))
                    .is_lt()
            });
            if better {
                best = Some((cand, ring_idx, edge_idx));
            }
        }
        ControlFlow::Continue(())
    });
    best.map(|(cp, _, _)| cp)
}

/// Hole-aware closest points between `pad`'s copper boundary (`point_a`) and
/// [`IndexedFilledPolygon`] `fp` (`point_b`), returning `Some` iff the filled-region
/// distance is `<= max_dist_nm`.
pub fn pad_to_indexed_filled_polygon_closest_within_nm(
    pad: &Pad,
    fp: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if fp.holes().is_empty() {
        return pad_to_indexed_polygon_closest_within_nm(pad, fp.outer(), max_dist_nm);
    }
    if max_dist_nm < 0.0 {
        return None;
    }
    let poly_bbox = fp.bbox()?;
    let q = expand_rect_by_nm(pad.bbox(), max_dist_nm);
    if !poly_bbox.intersects(q) {
        return None;
    }
    if fp.contains_point(pad.position) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: pad.position,
            point_b: pad.position,
        });
    }
    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let _ = fp.query_all_ring_edges_while(q, |ring_idx, edge_idx, edge| {
        let cand = segment_to_pad_closest_nm(edge, pad);
        if cand.distance_nm <= max_dist_nm {
            let better = best.is_none_or(|(b, br, bi)| {
                cand.distance_nm
                    .total_cmp(&b.distance_nm)
                    .then_with(|| (ring_idx, edge_idx).cmp(&(br, bi)))
                    .is_lt()
            });
            if better {
                best = Some((
                    ClosestPoints {
                        distance_nm: cand.distance_nm,
                        point_a: cand.point_b,
                        point_b: cand.point_a,
                    },
                    ring_idx,
                    edge_idx,
                ));
            }
        }
        ControlFlow::Continue(())
    });
    best.map(|(cp, _, _)| cp)
}

/// Hole-aware closest points between two [`IndexedFilledPolygon`]s `a` (`point_a`) and `b`
/// (`point_b`), returning `Some` iff their filled-region distance is `<= max_dist_nm`.
pub fn indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm(
    a: &IndexedFilledPolygon<'_>,
    b: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if a.holes().is_empty() && b.holes().is_empty() {
        return indexed_polygon_to_indexed_polygon_closest_within_nm(
            a.outer(),
            b.outer(),
            max_dist_nm,
        );
    }
    let (Some(&a0), Some(&b0)) = (
        a.outer().polygon().vertices.first(),
        b.outer().polygon().vertices.first(),
    ) else {
        return None;
    };
    if max_dist_nm < 0.0 {
        return None;
    }
    let (Some(a_bb), Some(b_bb)) = (a.bbox(), b.bbox()) else {
        return None;
    };
    let a_exp = expand_rect_by_nm(a_bb, max_dist_nm);
    if !a_exp.intersects(b_bb) {
        return None;
    }
    if b.contains_point(a0) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: a0,
            point_b: a0,
        });
    }
    if a.contains_point(b0) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: b0,
            point_b: b0,
        });
    }

    let b_exp = expand_rect_by_nm(b_bb, max_dist_nm);
    let overlap = Rect {
        min: Point::new(a_exp.min.x.max(b_exp.min.x), a_exp.min.y.max(b_exp.min.y)),
        max: Point::new(a_exp.max.x.min(b_exp.max.x), a_exp.max.y.min(b_exp.max.y)),
    };

    let mut best: Option<(ClosestPoints, usize, usize, usize, usize)> = None;
    let a_drives = a.total_edge_count().cmp(&b.total_edge_count()).is_le();

    let mut consider =
        |ra: usize, ia: usize, ea: Segment, rb: usize, ib: usize, eb: Segment| -> ControlFlow<()> {
            let cand = segment_to_segment_closest_nm(ea, eb);
            if cand.distance_nm <= max_dist_nm {
                let better = best.is_none_or(|(cur, cur_ra, cur_ia, cur_rb, cur_ib)| {
                    cand.distance_nm
                        .total_cmp(&cur.distance_nm)
                        .then_with(|| (ra, ia, rb, ib).cmp(&(cur_ra, cur_ia, cur_rb, cur_ib)))
                        .is_lt()
                });
                if better {
                    best = Some((cand, ra, ia, rb, ib));
                }
            }
            ControlFlow::Continue(())
        };

    if a_drives {
        let _ = a.query_all_ring_edges_while(overlap, |ra, ia, ea| {
            let q = expand_rect_by_nm(ea.bbox(), max_dist_nm);
            b.query_all_ring_edges_while(q, |rb, ib, eb| consider(ra, ia, ea, rb, ib, eb))
        });
    } else {
        let _ = b.query_all_ring_edges_while(overlap, |rb, ib, eb| {
            let q = expand_rect_by_nm(eb.bbox(), max_dist_nm);
            a.query_all_ring_edges_while(q, |ra, ia, ea| consider(ra, ia, ea, rb, ib, eb))
        });
    }

    best.map(|(cp, _, _, _, _)| cp)
}

/// Hole-aware proximity predicate returning `true` iff [`IndexedFilledPolygon`]s `a` and `b`
/// lie within `max_dist_nm` (filled-region distance `<= max_dist_nm`).
pub fn indexed_filled_polygons_within_distance_nm(
    a: &IndexedFilledPolygon<'_>,
    b: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> bool {
    if a.holes().is_empty() && b.holes().is_empty() {
        return indexed_polygons_within_distance_nm(a.outer(), b.outer(), max_dist_nm);
    }
    let (Some(&a0), Some(&b0)) = (
        a.outer().polygon().vertices.first(),
        b.outer().polygon().vertices.first(),
    ) else {
        return false;
    };
    if max_dist_nm < 0.0 {
        return false;
    }
    let (Some(a_bb), Some(b_bb)) = (a.bbox(), b.bbox()) else {
        return false;
    };
    let a_exp = expand_rect_by_nm(a_bb, max_dist_nm);
    if !a_exp.intersects(b_bb) {
        return false;
    }
    if b.contains_point(a0) || a.contains_point(b0) {
        return true;
    }

    let b_exp = expand_rect_by_nm(b_bb, max_dist_nm);
    let overlap = Rect {
        min: Point::new(a_exp.min.x.max(b_exp.min.x), a_exp.min.y.max(b_exp.min.y)),
        max: Point::new(a_exp.max.x.min(b_exp.max.x), a_exp.max.y.min(b_exp.max.y)),
    };
    let (small, large) = if a.total_edge_count().cmp(&b.total_edge_count()).is_le() {
        (a, b)
    } else {
        (b, a)
    };
    small
        .query_all_edges_while(overlap, |es| {
            let q = expand_rect_by_nm(es.bbox(), max_dist_nm);
            large.query_all_edges_while(q, |el| {
                if segment_to_segment_distance_nm(es, el) <= max_dist_nm {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
        })
        .is_break()
}

/// Returns `true` iff hole-aware [`IndexedFilledPolygon`] `fp` overlaps or lies within
/// `max_dist_nm` of solid polygon `poly`.
pub fn indexed_filled_polygon_within_polygon_nm(
    fp: &IndexedFilledPolygon<'_>,
    poly: &Polygon,
    max_dist_nm: f64,
) -> bool {
    let ipoly = IndexedPolygon::unindexed(poly);
    if fp.holes().is_empty() {
        return indexed_polygons_within_distance_nm(fp.outer(), &ipoly, max_dist_nm);
    }
    let (Some(&a0), Some(&b0)) = (fp.outer().polygon().vertices.first(), poly.vertices.first())
    else {
        return false;
    };
    if max_dist_nm < 0.0 {
        return false;
    }
    let (Some(a_bb), Some(b_bb)) = (fp.bbox(), ipoly.bbox()) else {
        return false;
    };
    let a_exp = expand_rect_by_nm(a_bb, max_dist_nm);
    if !a_exp.intersects(b_bb) {
        return false;
    }
    if poly.contains_point(a0) || fp.contains_point(b0) {
        return true;
    }
    let b_exp = expand_rect_by_nm(b_bb, max_dist_nm);
    let overlap = Rect {
        min: Point::new(a_exp.min.x.max(b_exp.min.x), a_exp.min.y.max(b_exp.min.y)),
        max: Point::new(a_exp.max.x.min(b_exp.max.x), a_exp.max.y.min(b_exp.max.y)),
    };
    fp.query_all_edges_while(overlap, |ea| {
        let q = expand_rect_by_nm(ea.bbox(), max_dist_nm);
        ipoly.query_edges_while(q, |eb| {
            if segment_to_segment_distance_nm(ea, eb) <= max_dist_nm {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        })
    })
    .is_break()
}

/// Filled-region distance in nanometers from point `p` to a hole-aware [`FilledPolygon`]
/// (`0.0` when `p` lies inside `fp.outer` and outside all interior `fp.holes`, or on a boundary).
pub fn point_to_filled_polygon_distance_nm(p: Point, fp: &FilledPolygon) -> f64 {
    if !fp.outer.contains_point(p) {
        return point_to_polygon_distance_nm(p, &fp.outer);
    }
    for hole in &fp.holes {
        if hole.contains_point(p) {
            return point_to_polygon_boundary_distance_nm(p, hole);
        }
    }
    0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_to_filled_polygon_distance_covers_copper_outer_and_holes() {
        let fp = FilledPolygon::new(
            Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 10.0)),
            vec![
                Polygon::from_rect(Rect::from_mm(2.0, 2.0, 4.0, 4.0)),
                Polygon::from_rect(Rect::from_mm(6.0, 6.0, 8.0, 8.0)),
            ],
        );

        // Inside solid copper -> 0.0.
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::mm(1.0, 1.0), &fp),
            0.0
        );
        // On hole boundary -> 0.0.
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::mm(2.0, 3.0), &fp),
            0.0
        );
        // Outside outer boundary -> distance to outer.
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::mm(-0.5, 5.0), &fp),
            500_000.0
        );
        // Inside first hole -> distance to first hole perimeter.
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::mm(3.0, 3.0), &fp),
            1_000_000.0
        );
        // Inside second hole -> distance to second hole perimeter.
        assert_eq!(
            point_to_filled_polygon_distance_nm(Point::mm(6.25, 7.0), &fp),
            250_000.0
        );
    }

    #[test]
    fn expand_rect_by_nm_handles_finite_negative_and_non_finite_bounds() {
        let r = Rect::from_mm(1.0, 2.0, 3.0, 4.0);
        let finite = expand_rect_by_nm(r, 500_000.0);
        assert_eq!(finite, r.expand(Nm(500_002)));

        let neg = expand_rect_by_nm(r, -50.0);
        assert_eq!(neg, r.expand(Nm(2)));

        let clamped = Rect {
            min: Point::nm(CLAMP_MIN_NM, CLAMP_MIN_NM),
            max: Point::nm(CLAMP_MAX_NM, CLAMP_MAX_NM),
        };
        assert_eq!(expand_rect_by_nm(r, f64::INFINITY), clamped);
        assert_eq!(expand_rect_by_nm(r, f64::NAN), clamped);
        assert_eq!(expand_rect_by_nm(r, MAX_SAFE_EXPAND_NM * 2.0), clamped);
    }
}
