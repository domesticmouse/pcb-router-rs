use crate::geom::{Point, Rect, Segment, orient2d};

use super::{ClosestPoints, Vec2};

#[inline]
pub(super) fn point_to_segment_f64(p: Vec2, a: Vec2, b: Vec2) -> (f64, Vec2) {
    let ab = b.sub(a);
    let len_sq = ab.len_sq();
    if len_sq == 0.0 {
        return (p.sub(a).len(), a);
    }
    let t = (p.sub(a).dot(ab) / len_sq).clamp(0.0, 1.0);
    let closest = a.add(ab.scale(t));
    (p.sub(closest).len(), closest)
}

pub(super) fn segment_to_segment_f64(a1: Vec2, a2: Vec2, b1: Vec2, b2: Vec2) -> (f64, Vec2, Vec2) {
    let da = a2.sub(a1);
    let db = b2.sub(b1);
    let denom = da.cross(db);
    if denom.abs() > 1e-12 {
        let diff = b1.sub(a1);
        let t = diff.cross(db) / denom;
        let u = diff.cross(da) / denom;
        if (-1e-12..=1.0 + 1e-12).contains(&t) && (-1e-12..=1.0 + 1e-12).contains(&u) {
            let hit = a1.add(da.scale(t.clamp(0.0, 1.0)));
            return (0.0, hit, hit);
        }
    }

    let (d1, q1) = point_to_segment_f64(a1, b1, b2);
    let mut best = (d1, a1, q1);

    let (d2, q2) = point_to_segment_f64(a2, b1, b2);
    if d2 < best.0 {
        best = (d2, a2, q2);
    }

    let (d3, q3) = point_to_segment_f64(b1, a1, a2);
    if d3 < best.0 {
        best = (d3, q3, b1);
    }

    let (d4, q4) = point_to_segment_f64(b2, a1, a2);
    if d4 < best.0 {
        best = (d4, q4, b2);
    }

    best
}

/// Exact `f64` distance from segment `a-b` to axis-aligned box `[-hx, hx] x [-hy, hy]`.
pub(super) fn segment_to_local_box_f64(a: Vec2, b: Vec2, hx: f64, hy: f64) -> (f64, Vec2, Vec2) {
    if a.x.abs() <= hx && a.y.abs() <= hy {
        return (0.0, a, a);
    }
    if b.x.abs() <= hx && b.y.abs() <= hy {
        return (0.0, b, b);
    }
    let corners = [
        Vec2::new(-hx, -hy),
        Vec2::new(hx, -hy),
        Vec2::new(hx, hy),
        Vec2::new(-hx, hy),
    ];
    let mut best = (f64::INFINITY, a, corners[0]);
    for i in 0..4 {
        let c1 = corners[i];
        let c2 = corners[(i + 1) % 4];
        let cand = segment_to_segment_f64(a, b, c1, c2);
        if cand.0 < best.0 {
            best = cand;
            if cand.0 == 0.0 {
                break;
            }
        }
    }
    best
}

/// Exact integer predicate testing whether closed segments `a` and `b`
/// intersect, returning an approximate intersection point when they do.
pub fn segments_intersect(a: Segment, b: Segment) -> Option<Point> {
    let o1 = orient2d(a.start, a.end, b.start);
    let o2 = orient2d(a.start, a.end, b.end);
    let o3 = orient2d(b.start, b.end, a.start);
    let o4 = orient2d(b.start, b.end, a.end);

    if o1.signum() == -o2.signum() && o1 != 0 && o3.signum() == -o4.signum() && o3 != 0 {
        let ax = (a.end.x.0 as i128 - a.start.x.0 as i128) as f64;
        let ay = (a.end.y.0 as i128 - a.start.y.0 as i128) as f64;
        let bx = (b.end.x.0 as i128 - b.start.x.0 as i128) as f64;
        let by = (b.end.y.0 as i128 - b.start.y.0 as i128) as f64;
        let denom = ax * by - ay * bx;
        if denom != 0.0 {
            let t = (((b.start.x.0 as i128 - a.start.x.0 as i128) as f64) * by
                - ((b.start.y.0 as i128 - a.start.y.0 as i128) as f64) * bx)
                / denom;
            let ix = (a.start.x.0 as f64 + t * ax).round() as i64;
            let iy = (a.start.y.0 as f64 + t * ay).round() as i64;
            return Some(Point::nm(ix, iy));
        }
        return Some(a.start);
    }

    if o1 == 0 && a.bbox().contains_point(b.start) {
        return Some(b.start);
    }
    if o2 == 0 && a.bbox().contains_point(b.end) {
        return Some(b.end);
    }
    if o3 == 0 && b.bbox().contains_point(a.start) {
        return Some(a.start);
    }
    if o4 == 0 && b.bbox().contains_point(a.end) {
        return Some(a.end);
    }
    None
}

// ---------------------------------------------------------------------------
// Point <-> Segment
// ---------------------------------------------------------------------------

/// Euclidean distance in nanometers from point `p` to segment `seg`.
#[inline]
pub fn point_to_segment_distance_nm(p: Point, seg: Segment) -> f64 {
    point_to_segment_f64(
        Vec2::from_point(p),
        Vec2::from_point(seg.start),
        Vec2::from_point(seg.end),
    )
    .0
}

/// Closest points between point `p` (`point_a`) and segment `seg` (`point_b`).
#[inline]
pub fn point_to_segment_closest_nm(p: Point, seg: Segment) -> ClosestPoints {
    let (distance_nm, closest) = point_to_segment_f64(
        Vec2::from_point(p),
        Vec2::from_point(seg.start),
        Vec2::from_point(seg.end),
    );
    ClosestPoints {
        distance_nm,
        point_a: p,
        point_b: closest.to_point(),
    }
}

// ---------------------------------------------------------------------------
// Segment <-> Segment
// ---------------------------------------------------------------------------

/// Euclidean distance in nanometers between segments `a` and `b`.
pub fn segment_to_segment_distance_nm(a: Segment, b: Segment) -> f64 {
    if segments_intersect(a, b).is_some() {
        return 0.0;
    }
    point_to_segment_distance_nm(a.start, b)
        .min(point_to_segment_distance_nm(a.end, b))
        .min(point_to_segment_distance_nm(b.start, a))
        .min(point_to_segment_distance_nm(b.end, a))
}

/// Closest points between segment `a` (`point_a`) and segment `b` (`point_b`).
pub fn segment_to_segment_closest_nm(a: Segment, b: Segment) -> ClosestPoints {
    if let Some(hit) = segments_intersect(a, b) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: hit,
            point_b: hit,
        };
    }

    let mut best = point_to_segment_closest_nm(a.start, b);

    let c2 = point_to_segment_closest_nm(a.end, b);
    if c2.distance_nm < best.distance_nm {
        best = c2;
    }

    let c3 = point_to_segment_closest_nm(b.start, a);
    if c3.distance_nm < best.distance_nm {
        best = ClosestPoints {
            distance_nm: c3.distance_nm,
            point_a: c3.point_b,
            point_b: c3.point_a,
        };
    }

    let c4 = point_to_segment_closest_nm(b.end, a);
    if c4.distance_nm < best.distance_nm {
        best = ClosestPoints {
            distance_nm: c4.distance_nm,
            point_a: c4.point_b,
            point_b: c4.point_a,
        };
    }

    best
}

// ---------------------------------------------------------------------------
// Point <-> Rect
// ---------------------------------------------------------------------------

/// Euclidean distance in nanometers from point `p` to axis-aligned rectangle `r` (0 if inside).
#[inline]
pub fn point_to_rect_distance_nm(p: Point, r: Rect) -> f64 {
    point_to_rect_closest_nm(p, r).distance_nm
}

/// Closest points between point `p` (`point_a`) and axis-aligned rectangle `r` (`point_b`).
#[inline]
pub fn point_to_rect_closest_nm(p: Point, r: Rect) -> ClosestPoints {
    let cx = p.x.0.clamp(r.min.x.0, r.max.x.0);
    let cy = p.y.0.clamp(r.min.y.0, r.max.y.0);
    let closest = Point::nm(cx, cy);
    ClosestPoints {
        distance_nm: p.distance_nm(closest),
        point_a: p,
        point_b: closest,
    }
}

// ---------------------------------------------------------------------------
// Segment <-> Rect
// ---------------------------------------------------------------------------

#[inline]
fn rect_edges(r: Rect) -> [Segment; 4] {
    let br = Point::new(r.max.x, r.min.y);
    let tl = Point::new(r.min.x, r.max.y);
    [
        Segment::new(r.min, br),
        Segment::new(br, r.max),
        Segment::new(r.max, tl),
        Segment::new(tl, r.min),
    ]
}

/// Euclidean distance in nanometers from segment `seg` to axis-aligned rectangle `r` (0 if inside/crossing).
pub fn segment_to_rect_distance_nm(seg: Segment, r: Rect) -> f64 {
    if r.contains_point(seg.start) || r.contains_point(seg.end) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for edge in rect_edges(r) {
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

/// Closest points between segment `seg` (`point_a`) and axis-aligned rectangle `r` (`point_b`).
pub fn segment_to_rect_closest_nm(seg: Segment, r: Rect) -> ClosestPoints {
    if r.contains_point(seg.start) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.start,
            point_b: seg.start,
        };
    }
    if r.contains_point(seg.end) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.end,
            point_b: seg.end,
        };
    }

    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: seg.start,
        point_b: r.min,
    };
    for edge in rect_edges(r) {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segments_intersect_handles_extreme_i64_coordinates_without_overflow() {
        let span = i64::MAX / 2 + 1000;
        let a = Segment::new(Point::nm(-span, -span), Point::nm(span, span));
        let b = Segment::new(Point::nm(-span, span), Point::nm(span, -span));
        let hit = segments_intersect(a, b).expect("diagonals cross at origin");
        assert_eq!(hit, Point::nm(0, 0));

        // Disjoint collinear segments must return None.
        let c1 = Segment::new(Point::nm(0, 0), Point::nm(10, 0));
        let c2 = Segment::new(Point::nm(20, 0), Point::nm(30, 0));
        assert!(segments_intersect(c1, c2).is_none());

        // T-junction (endpoint of b lies on interior of a) returns exact endpoint.
        let t_base = Segment::new(Point::nm(0, 0), Point::nm(10, 0));
        let t_stem = Segment::new(Point::nm(5, 0), Point::nm(5, 10));
        assert_eq!(segments_intersect(t_base, t_stem), Some(Point::nm(5, 0)));

        // Non-intersecting T-extended (endpoint collinear with line of a, outside segment).
        let t_miss = Segment::new(Point::nm(15, 0), Point::nm(15, 10));
        assert!(segments_intersect(t_base, t_miss).is_none());
    }
}
