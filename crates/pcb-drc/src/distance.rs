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

/// Rotate point `p` around `center` by `angle_rad` (CCW in +Y up coords).
fn rotate_point_around(p: Point, center: Point, angle_rad: f64) -> Point {
    let dx = (p.x.0 - center.x.0) as f64;
    let dy = (p.y.0 - center.y.0) as f64;
    let c = angle_rad.cos();
    let s = angle_rad.sin();
    let rx = center.x.0 as f64 + dx * c - dy * s;
    let ry = center.y.0 as f64 + dx * s + dy * c;
    Point::nm(rx.round() as i64, ry.round() as i64)
}

/// Core line segment and radius for an unrotated `Oval` (capsule) centered at `center`.
fn oval_capsule_local(center: Point, width: Nm, height: Nm) -> (Point, Point, f64) {
    let w = width.0;
    let h = height.0;
    if w >= h {
        let r = h as f64 / 2.0;
        let half_span = (w - h) / 2;
        (
            Point::nm(center.x.0 - half_span, center.y.0),
            Point::nm(center.x.0 + half_span, center.y.0),
            r,
        )
    } else {
        let r = w as f64 / 2.0;
        let half_span = (h - w) / 2;
        (
            Point::nm(center.x.0, center.y.0 - half_span),
            Point::nm(center.x.0, center.y.0 + half_span),
            r,
        )
    }
}

/// Edge-to-point distance from a pad's copper shape (including rotation) to point `p` (0 if inside pad).
pub fn pad_to_point_distance_nm(pad: &Pad, p: Point) -> (f64, Point) {
    let rot = pad.rotation_mdeg % 360_000;
    let local_p = if rot == 0 || matches!(pad.shape, PadShape::Circle { .. }) {
        p
    } else {
        rotate_point_around(p, pad.position, -pad.rotation_rad())
    };

    let (dist, local_closest) = match pad.shape {
        PadShape::Circle { diameter } => {
            let center_dist = pad.position.distance_nm(p);
            let radius = diameter.0 as f64 / 2.0;
            let edge_dist = (center_dist - radius).max(0.0);
            let mid = Point::nm(
                pad.position.x.0 + (p.x.0 - pad.position.x.0) / 2,
                pad.position.y.0 + (p.y.0 - pad.position.y.0) / 2,
            );
            return (edge_dist, mid);
        }
        PadShape::Rect { width, height } => {
            let rect = Rect::from_center_size(pad.position, width, height);
            point_to_rect_distance_nm(local_p, rect)
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => {
            let r = corner_radius.0.clamp(0, width.0.min(height.0) / 2);
            let inner = Rect::from_center_size(
                pad.position,
                Nm((width.0 - 2 * r).max(0)),
                Nm((height.0 - 2 * r).max(0)),
            );
            let (d, closest) = point_to_rect_distance_nm(local_p, inner);
            ((d - r as f64).max(0.0), closest)
        }
        PadShape::Oval { width, height } => {
            let (c1, c2, r) = oval_capsule_local(pad.position, width, height);
            let (d, closest) = point_to_segment_distance_nm(local_p, c1, c2);
            ((d - r).max(0.0), closest)
        }
    };

    let world_closest = if rot == 0 {
        local_closest
    } else {
        rotate_point_around(local_closest, pad.position, pad.rotation_rad())
    };
    let mid = Point::nm(
        p.x.0 + (world_closest.x.0 - p.x.0) / 2,
        p.y.0 + (world_closest.y.0 - p.y.0) / 2,
    );
    (dist, mid)
}

/// Edge-to-segment centerline distance from a pad's copper shape (including rotation) to segment `a-b`
/// (subtract the track's half-width to obtain edge-to-edge clearance).
pub fn pad_to_segment_distance_nm(pad: &Pad, a: Point, b: Point) -> (f64, Point) {
    let rot = pad.rotation_mdeg % 360_000;
    let (la, lb) = if rot == 0 || matches!(pad.shape, PadShape::Circle { .. }) {
        (a, b)
    } else {
        let ang = -pad.rotation_rad();
        (
            rotate_point_around(a, pad.position, ang),
            rotate_point_around(b, pad.position, ang),
        )
    };

    let (dist, local_pt) = match pad.shape {
        PadShape::Circle { diameter } => {
            let (center_dist, closest) = point_to_segment_distance_nm(pad.position, a, b);
            let radius = diameter.0 as f64 / 2.0;
            return ((center_dist - radius).max(0.0), closest);
        }
        PadShape::Rect { width, height } => {
            let rect = Rect::from_center_size(pad.position, width, height);
            segment_to_rect_distance_nm(la, lb, rect)
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => {
            let r = corner_radius.0.clamp(0, width.0.min(height.0) / 2);
            let inner = Rect::from_center_size(
                pad.position,
                Nm((width.0 - 2 * r).max(0)),
                Nm((height.0 - 2 * r).max(0)),
            );
            let (d, pt) = segment_to_rect_distance_nm(la, lb, inner);
            ((d - r as f64).max(0.0), pt)
        }
        PadShape::Oval { width, height } => {
            let (c1, c2, r) = oval_capsule_local(pad.position, width, height);
            let (d, pt) = segment_to_segment_distance_nm(la, lb, c1, c2);
            ((d - r).max(0.0), pt)
        }
    };

    let world_pt = if rot == 0 {
        local_pt
    } else {
        rotate_point_around(local_pt, pad.position, pad.rotation_rad())
    };
    (dist, world_pt)
}

/// Minimum distance from point `p` to a closed polygon's boundary edges.
pub fn point_to_polygon_boundary_distance_nm(p: Point, poly: &pcb_core::Polygon) -> (f64, Point) {
    let mut best_d = f64::INFINITY;
    let mut best_pt = p;
    for (a, b) in poly.edges() {
        let (d, pt) = point_to_segment_distance_nm(p, a, b);
        if d < best_d {
            best_d = d;
            best_pt = pt;
            if d == 0.0 {
                break;
            }
        }
    }
    (best_d, best_pt)
}

/// Distance from point `p` to filled polygon `poly` (0 if inside or on boundary).
pub fn point_to_polygon_distance_nm(p: Point, poly: &pcb_core::Polygon) -> (f64, Point) {
    if poly.contains_point(p) {
        return (0.0, p);
    }
    point_to_polygon_boundary_distance_nm(p, poly)
}

/// Distance from segment `a-b` to filled polygon `poly` (0 if intersecting or inside).
pub fn segment_to_polygon_distance_nm(
    a: Point,
    b: Point,
    poly: &pcb_core::Polygon,
) -> (f64, Point) {
    if poly.contains_point(a) {
        return (0.0, a);
    }
    if poly.contains_point(b) {
        return (0.0, b);
    }
    let mut best_d = f64::INFINITY;
    let mut best_pt = a;
    for (e1, e2) in poly.edges() {
        let (d, pt) = segment_to_segment_distance_nm(a, b, e1, e2);
        if d < best_d {
            best_d = d;
            best_pt = pt;
            if d == 0.0 {
                break;
            }
        }
    }
    (best_d, best_pt)
}

/// Distance from a keepout (rectangular or polygonal) to a point (0 if inside).
pub fn point_to_keepout_distance_nm(p: Point, ko: &pcb_core::Keepout) -> (f64, Point) {
    if let Some(poly) = &ko.polygon {
        point_to_polygon_distance_nm(p, poly)
    } else {
        point_to_rect_distance_nm(p, ko.rect)
    }
}

/// Distance from a keepout (rectangular or polygonal) to segment `a-b` (0 if inside/crossing).
pub fn segment_to_keepout_distance_nm(a: Point, b: Point, ko: &pcb_core::Keepout) -> (f64, Point) {
    if let Some(poly) = &ko.polygon {
        segment_to_polygon_distance_nm(a, b, poly)
    } else {
        segment_to_rect_distance_nm(a, b, ko.rect)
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

/// Minimum distance from a segment to the rectangular board outline (negative if outside).
pub fn segment_to_outline_margin_nm(a: Point, b: Point, outline: Rect) -> (i64, Point) {
    let (ma, pa) = point_to_outline_margin_nm(a, outline);
    let (mb, pb) = point_to_outline_margin_nm(b, outline);
    if ma <= mb { (ma, pa) } else { (mb, pb) }
}

/// Signed margin from point `p` to a `Board`'s full outline (supports `outline_polygon` and `cutouts`).
/// Positive when inside the board substrate, negative when outside or inside a cutout.
pub fn point_to_board_margin_nm(p: Point, board: &pcb_core::Board) -> (i64, Point) {
    let (mut margin, mut edge_pt) = if let Some(poly) = &board.outline_polygon {
        let (d, pt) = point_to_polygon_boundary_distance_nm(p, poly);
        let signed = if poly.contains_point(p) {
            d.round() as i64
        } else {
            -(d.round() as i64)
        };
        (signed, pt)
    } else {
        point_to_outline_margin_nm(p, board.outline)
    };

    for cutout in &board.cutouts {
        let (d, pt) = point_to_polygon_boundary_distance_nm(p, cutout);
        let signed = if cutout.contains_point(p) {
            -(d.round() as i64)
        } else {
            d.round() as i64
        };
        if signed < margin {
            margin = signed;
            edge_pt = pt;
        }
    }
    (margin, edge_pt)
}

/// Signed margin from segment `a-b` to a `Board`'s full outline (supports `outline_polygon` and `cutouts`).
pub fn segment_to_board_margin_nm(a: Point, b: Point, board: &pcb_core::Board) -> (i64, Point) {
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        return segment_to_outline_margin_nm(a, b, board.outline);
    }

    let (ma, pa) = point_to_board_margin_nm(a, board);
    let (mb, pb) = point_to_board_margin_nm(b, board);
    let (mut margin, mut edge_pt) = if ma <= mb { (ma, pa) } else { (mb, pb) };

    if let Some(poly) = &board.outline_polygon {
        for (e1, e2) in poly.edges() {
            let (d, pt) = segment_to_segment_distance_nm(a, b, e1, e2);
            let di = d.round() as i64;
            if di < margin {
                margin = di;
                edge_pt = pt;
            }
        }
    }
    for cutout in &board.cutouts {
        for (e1, e2) in cutout.edges() {
            let (d, pt) = segment_to_segment_distance_nm(a, b, e1, e2);
            let di = d.round() as i64;
            if di < margin {
                margin = di;
                edge_pt = pt;
            }
        }
    }
    (margin, edge_pt)
}

/// Helper converting half-width of a width `Nm` to `f64` nm.
#[inline]
pub fn half_nm(width: Nm) -> f64 {
    width.0 as f64 / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{LayerId, LayerSet, PadId, Polygon};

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

    #[test]
    fn rotated_rect_oval_and_roundrect_pad_distances() {
        // 4mm x 1mm rect rotated 90 degrees -> becomes 1mm wide x 4mm tall
        let pad = Pad {
            id: PadId(1),
            name: "P1".into(),
            position: Point::mm(5.0, 5.0),
            shape: PadShape::Rect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(1.0),
            },
            rotation_mdeg: 90_000,
            layers: LayerSet::Single(LayerId::TOP),
            net: None,
            drill: None,
        };
        // Point at (5.0, 7.0) is on top edge -> distance 0
        let (d_top, _) = pad_to_point_distance_nm(&pad, Point::mm(5.0, 7.0));
        assert!(d_top < 2.0);
        // Point at (6.5, 5.0) is 1.0mm from right edge (x = 5.5)
        let (d_right, _) = pad_to_point_distance_nm(&pad, Point::mm(6.5, 5.0));
        assert!((d_right - 1_000_000.0).abs() < 5.0);

        // Oval pad 4mm x 2mm unrotated: semicircular ends at x = 3.0 and x = 7.0
        let oval = Pad {
            shape: PadShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
            rotation_mdeg: 0,
            ..pad.clone()
        };
        let (d_oval, _) = pad_to_point_distance_nm(&oval, Point::mm(8.0, 5.0));
        assert!((d_oval - 1_000_000.0).abs() < 5.0);

        // RoundRect pad 2mm x 2mm with 0.5mm corner radius: corner at (6.0, 6.0) is outside!
        let rr = Pad {
            shape: PadShape::RoundRect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(0.5),
            },
            rotation_mdeg: 0,
            ..pad
        };
        let (d_corner, _) = pad_to_point_distance_nm(&rr, Point::mm(6.0, 6.0));
        let expected = (500_000.0_f64 * 2.0_f64.sqrt()) - 500_000.0;
        assert!((d_corner - expected).abs() < 10.0);
    }

    #[test]
    fn polygon_and_cutout_board_margins() {
        let mut b = pcb_core::Board::builder("poly", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b = b.outline_polygon(Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 20.0),
            Point::mm(0.0, 20.0),
        ]));
        b.add_cutout(Polygon::from_rect(Rect::from_mm(3.0, 3.0, 5.0, 5.0)));
        let board = b.build();

        // Point inside cutout has negative margin
        let (m_cutout, _) = point_to_board_margin_nm(Point::mm(4.0, 4.0), &board);
        assert!(m_cutout < 0);

        // Point in L-notch outside board has negative margin
        let (m_outside, _) = point_to_board_margin_nm(Point::mm(15.0, 15.0), &board);
        assert!(m_outside < 0);

        // Point well inside substrate has positive margin
        let (m_in, _) = point_to_board_margin_nm(Point::mm(8.0, 8.0), &board);
        assert!(m_in > 1_000_000);
    }
}
