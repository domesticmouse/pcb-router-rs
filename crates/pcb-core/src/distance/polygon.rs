use crate::board::{Keepout, Pad};
use crate::geom::{Point, Polygon, Segment};
use crate::units::Nm;

use super::pad::{segment_to_pad_closest_nm, segment_to_pad_distance_nm};
use super::segment::{
    point_to_rect_closest_nm, point_to_rect_distance_nm, point_to_segment_closest_nm,
    point_to_segment_distance_nm, segment_to_rect_closest_nm, segment_to_rect_distance_nm,
    segment_to_segment_closest_nm, segment_to_segment_distance_nm, segments_intersect,
};
use super::{ClosestPoints, Vec2};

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
    if !poly.is_valid() {
        return None;
    }
    let poly_bbox = poly.bbox()?;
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
        if poly.contains_point(center) {
            return Some(center);
        }
        for &v in &poly.vertices {
            if inner.contains_point(v) {
                return Some(v);
            }
        }
        for edge in poly.edges() {
            if edge.bbox().intersects(inner) {
                let cp = segment_to_rect_closest_nm(edge, inner);
                if cp.distance_nm == 0.0 {
                    return Some(cp.point_a);
                }
            }
        }
        return None;
    };

    if !kpoly.is_valid() {
        return None;
    }

    // 1. Zone vertices strictly inside the eroded keepout interior.
    for &v in &poly.vertices {
        if ko.rect.contains_point(v)
            && kpoly.contains_point(v)
            && point_to_polygon_boundary_distance_nm(v, kpoly) > eps
        {
            return Some(v);
        }
    }

    // 2. Crossing chord midpoints of zone edges entering the keepout.
    let mut ts = Vec::new();
    for edge in poly.edges() {
        if !edge.bbox().intersects(ko.rect) {
            continue;
        }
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
            && poly.contains_point(sample)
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
        && poly.contains_point(centroid)
    {
        return Some(centroid);
    }

    None
}
