use pcb_core::{Nm, Pad, PadShape, Point, Rect};

/// Compute Euclidean distance in nanometers from point `p` to segment `a-b`,
/// returning `(distance_nm, closest_point_on_segment)`.
pub fn point_to_segment_distance_nm(p: Point, a: Point, b: Point) -> (f64, Point) {
    let abx = (b.x.0 - a.x.0) as f64;
    let aby = (b.y.0 - a.y.0) as f64;
    let len_sq = abx * abx + aby * aby;
    if len_sq == 0.0 {
        return (p.distance_nm(a), a);
    }
    let apx = (p.x.0 - a.x.0) as f64;
    let apy = (p.y.0 - a.y.0) as f64;
    let t = ((apx * abx + apy * aby) / len_sq).clamp(0.0, 1.0);
    let cx = a.x.0 as f64 + t * abx;
    let cy = a.y.0 as f64 + t * aby;
    let dx = p.x.0 as f64 - cx;
    let dy = p.y.0 as f64 - cy;
    let closest = Point::nm(cx.round() as i64, cy.round() as i64);
    ((dx * dx + dy * dy).sqrt(), closest)
}

#[inline]
fn orient2d(a: Point, b: Point, c: Point) -> i128 {
    let abx = (b.x.0 - a.x.0) as i128;
    let aby = (b.y.0 - a.y.0) as i128;
    let acx = (c.x.0 - a.x.0) as i128;
    let acy = (c.y.0 - a.y.0) as i128;
    abx * acy - aby * acx
}

#[inline]
fn on_segment_bbox(p: Point, a: Point, b: Point) -> bool {
    let min_x = a.x.0.min(b.x.0);
    let max_x = a.x.0.max(b.x.0);
    let min_y = a.y.0.min(b.y.0);
    let max_y = a.y.0.max(b.y.0);
    p.x.0 >= min_x && p.x.0 <= max_x && p.y.0 >= min_y && p.y.0 <= max_y
}

/// Exact integer predicate testing whether closed segments `a1-a2` and `b1-b2`
/// intersect, returning an approximate intersection point when they do.
pub fn segments_intersect(a1: Point, a2: Point, b1: Point, b2: Point) -> Option<Point> {
    let o1 = orient2d(a1, a2, b1);
    let o2 = orient2d(a1, a2, b2);
    let o3 = orient2d(b1, b2, a1);
    let o4 = orient2d(b1, b2, a2);

    if ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)) {
        // Proper intersection: solve parameter t along a1->a2.
        let ax = (a2.x.0 - a1.x.0) as f64;
        let ay = (a2.y.0 - a1.y.0) as f64;
        let bx = (b2.x.0 - b1.x.0) as f64;
        let by = (b2.y.0 - b1.y.0) as f64;
        let denom = ax * by - ay * bx;
        if denom.abs() > 0.0 {
            let t = (((b1.x.0 - a1.x.0) as f64) * by - ((b1.y.0 - a1.y.0) as f64) * bx) / denom;
            let ix = (a1.x.0 as f64 + t * ax).round() as i64;
            let iy = (a1.y.0 as f64 + t * ay).round() as i64;
            return Some(Point::nm(ix, iy));
        }
        return Some(a1);
    }

    if o1 == 0 && on_segment_bbox(b1, a1, a2) {
        return Some(b1);
    }
    if o2 == 0 && on_segment_bbox(b2, a1, a2) {
        return Some(b2);
    }
    if o3 == 0 && on_segment_bbox(a1, b1, b2) {
        return Some(a1);
    }
    if o4 == 0 && on_segment_bbox(a2, b1, b2) {
        return Some(a2);
    }
    None
}

/// Euclidean distance in nanometers between two segments, returning
/// `(distance_nm, representative_midpoint_between_closest_features)`.
pub fn segment_to_segment_distance_nm(a1: Point, a2: Point, b1: Point, b2: Point) -> (f64, Point) {
    if let Some(hit) = segments_intersect(a1, a2, b1, b2) {
        return (0.0, hit);
    }

    let candidates = [
        (a1, point_to_segment_distance_nm(a1, b1, b2)),
        (a2, point_to_segment_distance_nm(a2, b1, b2)),
        (b1, point_to_segment_distance_nm(b1, a1, a2)),
        (b2, point_to_segment_distance_nm(b2, a1, a2)),
    ];

    let mut best_dist = f64::INFINITY;
    let mut best_mid = a1;
    for (p, (d, q)) in candidates {
        if d < best_dist {
            best_dist = d;
            best_mid = Point::nm(
                p.x.0 + (q.x.0 - p.x.0) / 2,
                p.y.0 + (q.y.0 - p.y.0) / 2,
            );
        }
    }
    (best_dist, best_mid)
}

/// Distance from a point to an axis-aligned rectangle (0 if inside).
pub fn point_to_rect_distance_nm(p: Point, r: Rect) -> (f64, Point) {
    let cx = p.x.0.clamp(r.min.x.0, r.max.x.0);
    let cy = p.y.0.clamp(r.min.y.0, r.max.y.0);
    let closest = Point::nm(cx, cy);
    (p.distance_nm(closest), closest)
}

/// Distance from a segment to an axis-aligned rectangle (0 if intersecting/inside).
pub fn segment_to_rect_distance_nm(a: Point, b: Point, r: Rect) -> (f64, Point) {
    if r.contains_point(a) {
        return (0.0, a);
    }
    if r.contains_point(b) {
        return (0.0, b);
    }

    let corners = [
        r.min,
        Point::new(r.max.x, r.min.y),
        r.max,
        Point::new(r.min.x, r.max.y),
    ];

    let mut best_dist = f64::INFINITY;
    let mut best_pt = a;
    for i in 0..4 {
        let c1 = corners[i];
        let c2 = corners[(i + 1) % 4];
        let (d, pt) = segment_to_segment_distance_nm(a, b, c1, c2);
        if d < best_dist {
            best_dist = d;
            best_pt = pt;
            if d == 0.0 {
                break;
            }
        }
    }
    (best_dist, best_pt)
}

/// Edge-to-point distance from a pad's copper shape to point `p` (0 if inside pad).
pub fn pad_to_point_distance_nm(pad: &Pad, p: Point) -> (f64, Point) {
    match pad.shape {
        PadShape::Circle { diameter } => {
            let center_dist = pad.position.distance_nm(p);
            let radius = diameter.0 as f64 / 2.0;
            let edge_dist = (center_dist - radius).max(0.0);
            let mid = Point::nm(
                pad.position.x.0 + (p.x.0 - pad.position.x.0) / 2,
                pad.position.y.0 + (p.y.0 - pad.position.y.0) / 2,
            );
            (edge_dist, mid)
        }
        PadShape::Rect { .. } => {
            let rect = pad.shape.bbox(pad.position);
            let (d, closest) = point_to_rect_distance_nm(p, rect);
            let mid = Point::nm(
                p.x.0 + (closest.x.0 - p.x.0) / 2,
                p.y.0 + (closest.y.0 - p.y.0) / 2,
            );
            (d, mid)
        }
    }
}

/// Edge-to-segment centerline distance from a pad's copper shape to segment `a-b`
/// (subtract the track's half-width to obtain edge-to-edge clearance).
pub fn pad_to_segment_distance_nm(pad: &Pad, a: Point, b: Point) -> (f64, Point) {
    match pad.shape {
        PadShape::Circle { diameter } => {
            let (center_dist, closest) = point_to_segment_distance_nm(pad.position, a, b);
            let radius = diameter.0 as f64 / 2.0;
            ((center_dist - radius).max(0.0), closest)
        }
        PadShape::Rect { .. } => {
            let rect = pad.shape.bbox(pad.position);
            segment_to_rect_distance_nm(a, b, rect)
        }
    }
}

/// Minimum distance from a point to the boundary of `outline` (negative if outside).
pub fn point_to_outline_margin_nm(p: Point, outline: Rect) -> (i64, Point) {
    let left = p.x.0 - outline.min.x.0;
    let right = outline.max.x.0 - p.x.0;
    let bottom = p.y.0 - outline.min.y.0;
    let top = outline.max.y.0 - p.y.0;

    let min_margin = left.min(right).min(bottom).min(top);
    let edge_pt = if min_margin == left {
        Point::new(outline.min.x, p.y)
    } else if min_margin == right {
        Point::new(outline.max.x, p.y)
    } else if min_margin == bottom {
        Point::new(p.x, outline.min.y)
    } else {
        Point::new(p.x, outline.max.y)
    };
    (min_margin, edge_pt)
}

/// Minimum distance from a segment to the board outline (negative if outside).
pub fn segment_to_outline_margin_nm(a: Point, b: Point, outline: Rect) -> (i64, Point) {
    let (ma, pa) = point_to_outline_margin_nm(a, outline);
    let (mb, pb) = point_to_outline_margin_nm(b, outline);
    if ma <= mb { (ma, pa) } else { (mb, pb) }
}

/// Helper converting half-width of a width `Nm` to `f64` nm.
#[inline]
pub fn half_nm(width: Nm) -> f64 {
    width.0 as f64 / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_segments_have_zero_distance() {
        let (d, pt) = segment_to_segment_distance_nm(
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(0.0, 10.0),
            Point::mm(10.0, 0.0),
        );
        assert_eq!(d, 0.0);
        assert_eq!(pt, Point::mm(5.0, 5.0));
    }

    #[test]
    fn parallel_segments_have_exact_separation() {
        let (d, _) = segment_to_segment_distance_nm(
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(0.0, 2.5),
            Point::mm(10.0, 2.5),
        );
        assert!((d - 2_500_000.0).abs() < 1e-6);
    }

    #[test]
    fn segment_to_rect_handles_inside_crossing_and_outside() {
        let r = Rect::from_mm(4.0, 4.0, 6.0, 6.0);
        // Crossing through rect
        let (d1, _) = segment_to_rect_distance_nm(Point::mm(0.0, 5.0), Point::mm(10.0, 5.0), r);
        assert_eq!(d1, 0.0);
        // Parallel 1 mm above rect
        let (d2, _) = segment_to_rect_distance_nm(Point::mm(0.0, 7.0), Point::mm(10.0, 7.0), r);
        assert!((d2 - 1_000_000.0).abs() < 1e-6);
    }
}
