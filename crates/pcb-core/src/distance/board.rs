use crate::board::Board;
use crate::geom::{Point, Polygon, Rect, Segment};
use crate::units::Nm;

use super::SignedMargin;
use super::polygon::{point_to_polygon_boundary_closest_nm, point_to_polygon_boundary_distance_nm};
use super::segment::{
    point_to_rect_closest_nm, point_to_rect_distance_nm, segment_to_segment_closest_nm,
    segment_to_segment_distance_nm,
};

// ---------------------------------------------------------------------------
// Signed Outline & Board Margins
// ---------------------------------------------------------------------------

/// Signed distance in nanometers from point `p` to the boundary of rectangular `outline`
/// (`> 0.0` strictly inside, `== 0.0` on boundary, `< 0.0` outside).
#[inline]
pub fn point_to_outline_margin_nm(p: Point, outline: Rect) -> f64 {
    if outline.contains_point(p) {
        let left = (p.x.0 - outline.min.x.0) as f64;
        let right = (outline.max.x.0 - p.x.0) as f64;
        let bottom = (p.y.0 - outline.min.y.0) as f64;
        let top = (outline.max.y.0 - p.y.0) as f64;
        left.min(right).min(bottom).min(top)
    } else {
        -point_to_rect_distance_nm(p, outline)
    }
}

/// Signed margin from point `p` to rectangular `outline` with closest boundary point.
pub fn point_to_outline_margin_closest_nm(p: Point, outline: Rect) -> SignedMargin {
    if !outline.contains_point(p) {
        let cp = point_to_rect_closest_nm(p, outline);
        return SignedMargin {
            margin_nm: -cp.distance_nm,
            feature_point: p,
            boundary_point: cp.point_b,
        };
    }

    let left = p.x.0 - outline.min.x.0;
    let right = outline.max.x.0 - p.x.0;
    let bottom = p.y.0 - outline.min.y.0;
    let top = outline.max.y.0 - p.y.0;

    let min_margin = left.min(right).min(bottom).min(top);
    let boundary_point = if min_margin == left {
        Point::new(outline.min.x, p.y)
    } else if min_margin == right {
        Point::new(outline.max.x, p.y)
    } else if min_margin == bottom {
        Point::new(p.x, outline.min.y)
    } else {
        Point::new(p.x, outline.max.y)
    };
    SignedMargin {
        margin_nm: min_margin as f64,
        feature_point: p,
        boundary_point,
    }
}

/// Signed distance in nanometers from segment `seg` to rectangular `outline`
/// (minimum over the segment, attained at its endpoints by convexity).
#[inline]
pub fn segment_to_outline_margin_nm(seg: Segment, outline: Rect) -> f64 {
    point_to_outline_margin_nm(seg.start, outline).min(point_to_outline_margin_nm(seg.end, outline))
}

/// Signed margin from segment `seg` to rectangular `outline` with feature and boundary witnesses.
#[inline]
pub fn segment_to_outline_margin_closest_nm(seg: Segment, outline: Rect) -> SignedMargin {
    let ma = point_to_outline_margin_closest_nm(seg.start, outline);
    let mb = point_to_outline_margin_closest_nm(seg.end, outline);
    if ma.margin_nm <= mb.margin_nm { ma } else { mb }
}

/// Signed margin in nanometers from point `p` to `board`'s substrate
/// (`outline_polygon` or `outline`, plus all `cutouts`).
///
/// Positive strictly inside the board substrate, zero on a boundary edge,
/// and negative outside the outline or inside a cutout.
pub fn point_to_board_margin_nm(p: Point, board: &Board) -> f64 {
    let mut margin = if let Some(poly) = &board.outline_polygon {
        let d = point_to_polygon_boundary_distance_nm(p, poly);
        if poly.contains_point(p) { d } else { -d }
    } else {
        point_to_outline_margin_nm(p, board.outline)
    };

    for cutout in &board.cutouts {
        let d = point_to_polygon_boundary_distance_nm(p, cutout);
        let signed = if cutout.contains_point(p) { -d } else { d };
        if signed < margin {
            margin = signed;
        }
    }
    margin
}

/// Signed margin from point `p` to `board`'s substrate with boundary witness point.
pub fn point_to_board_margin_closest_nm(p: Point, board: &Board) -> SignedMargin {
    let mut best = if let Some(poly) = &board.outline_polygon {
        let cp = point_to_polygon_boundary_closest_nm(p, poly);
        let margin_nm = if poly.contains_point(p) {
            cp.distance_nm
        } else {
            -cp.distance_nm
        };
        SignedMargin {
            margin_nm,
            feature_point: p,
            boundary_point: cp.point_b,
        }
    } else {
        point_to_outline_margin_closest_nm(p, board.outline)
    };

    for cutout in &board.cutouts {
        let cp = point_to_polygon_boundary_closest_nm(p, cutout);
        let signed = if cutout.contains_point(p) {
            -cp.distance_nm
        } else {
            cp.distance_nm
        };
        if signed < best.margin_nm {
            best = SignedMargin {
                margin_nm: signed,
                feature_point: p,
                boundary_point: cp.point_b,
            };
        }
    }
    best
}

/// Signed margin in nanometers from segment `seg` to `board`'s substrate
/// (`outline_polygon` or `outline`, plus all `cutouts`).
///
/// Contract:
/// - `> 0.0` when the entire segment lies strictly inside the board substrate,
/// - `== 0.0` when touching or crossing an outline/cutout boundary with both endpoints inside,
/// - `< 0.0` when at least one endpoint lies outside the outline or inside a cutout.
pub fn segment_to_board_margin_nm(seg: Segment, board: &Board) -> f64 {
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        return segment_to_outline_margin_nm(seg, board.outline);
    }

    let mut margin =
        point_to_board_margin_nm(seg.start, board).min(point_to_board_margin_nm(seg.end, board));

    for poly in board.outline_polygon.iter().chain(&board.cutouts) {
        for edge in poly.edges() {
            let d = segment_to_segment_distance_nm(seg, edge);
            if d < margin {
                margin = d;
            }
        }
    }
    margin
}

/// Signed margin from segment `seg` to `board`'s substrate with feature and boundary witnesses.
///
/// Preserves the exact same sign contract as [`segment_to_board_margin_nm`].
pub fn segment_to_board_margin_closest_nm(seg: Segment, board: &Board) -> SignedMargin {
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        return segment_to_outline_margin_closest_nm(seg, board.outline);
    }

    let ma = point_to_board_margin_closest_nm(seg.start, board);
    let mb = point_to_board_margin_closest_nm(seg.end, board);
    let mut best = if ma.margin_nm <= mb.margin_nm { ma } else { mb };

    for poly in board.outline_polygon.iter().chain(&board.cutouts) {
        for edge in poly.edges() {
            let cp = segment_to_segment_closest_nm(seg, edge);
            if cp.distance_nm < best.margin_nm {
                best = SignedMargin {
                    margin_nm: cp.distance_nm,
                    feature_point: cp.point_a,
                    boundary_point: cp.point_b,
                };
            }
        }
    }
    best
}

/// Jordan-complete signed margin in nanometers from filled polygon `poly` to `board`'s
/// substrate (`outline_polygon` or `outline`, plus all `cutouts`).
///
/// Contract:
/// - `> 0.0` when the entire polygon lies strictly inside the board substrate and outside all cutouts,
/// - `== 0.0` when touching/crossing a boundary edge or enclosing a cutout with all vertices inside,
/// - `< 0.0` when at least one vertex lies outside the outline or inside a cutout.
pub fn polygon_to_board_margin_nm(poly: &Polygon, board: &Board) -> f64 {
    if poly.vertices.is_empty() {
        return f64::INFINITY;
    }
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        let mut margin = f64::INFINITY;
        for &v in &poly.vertices {
            let m = point_to_outline_margin_nm(v, board.outline);
            if m < margin {
                margin = m;
            }
        }
        return margin;
    }

    let mut margin = f64::INFINITY;
    for &v in &poly.vertices {
        let m = point_to_board_margin_nm(v, board);
        if m < margin {
            margin = m;
        }
    }

    // Jordan-complete check: a pour enclosing a cutout has all vertices outside the cutout
    // yet covers the cutout boundary.
    if margin > 0.0 {
        for cutout in &board.cutouts {
            if let Some(&cv) = cutout.vertices.first()
                && poly.contains_point(cv)
            {
                return 0.0;
            }
        }
    }

    if margin <= 0.0 {
        return margin;
    }

    let poly_bbox = poly.bbox().unwrap_or_default();
    for bpoly in board.outline_polygon.iter().chain(&board.cutouts) {
        if let Some(bb) = bpoly.bbox() {
            let pad = Nm(margin.ceil() as i64 + 2);
            if !poly_bbox.expand(pad).intersects(bb) {
                continue;
            }
        }
        for pe in poly.edges() {
            let pad = Nm(margin.ceil() as i64 + 2);
            let pe_bb = pe.bbox().expand(pad);
            for be in bpoly.edges() {
                if !pe_bb.intersects(be.bbox()) {
                    continue;
                }
                let d = segment_to_segment_distance_nm(pe, be);
                if d < margin {
                    margin = d;
                    if margin == 0.0 {
                        return 0.0;
                    }
                }
            }
        }
    }
    margin
}

/// Jordan-complete signed margin from filled polygon `poly` to `board`'s substrate
/// with feature and boundary witness points.
///
/// Preserves the exact same sign contract as [`polygon_to_board_margin_nm`].
pub fn polygon_to_board_margin_closest_nm(poly: &Polygon, board: &Board) -> SignedMargin {
    if poly.vertices.is_empty() {
        return SignedMargin {
            margin_nm: f64::INFINITY,
            feature_point: Point::default(),
            boundary_point: Point::default(),
        };
    }
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        let mut best = point_to_outline_margin_closest_nm(poly.vertices[0], board.outline);
        for &v in &poly.vertices[1..] {
            let cand = point_to_outline_margin_closest_nm(v, board.outline);
            if cand.margin_nm < best.margin_nm {
                best = cand;
            }
        }
        return best;
    }

    let mut best = point_to_board_margin_closest_nm(poly.vertices[0], board);
    for &v in &poly.vertices[1..] {
        let cand = point_to_board_margin_closest_nm(v, board);
        if cand.margin_nm < best.margin_nm {
            best = cand;
        }
    }

    // Jordan-complete check: a pour enclosing a cutout covers the cutout boundary (`margin == 0.0`).
    if best.margin_nm > 0.0 {
        for cutout in &board.cutouts {
            if let Some(&cv) = cutout.vertices.first()
                && poly.contains_point(cv)
            {
                return SignedMargin {
                    margin_nm: 0.0,
                    feature_point: cv,
                    boundary_point: cv,
                };
            }
        }
    }

    if best.margin_nm <= 0.0 {
        return best;
    }

    let poly_bbox = poly.bbox().unwrap_or_default();
    for bpoly in board.outline_polygon.iter().chain(&board.cutouts) {
        if let Some(bb) = bpoly.bbox() {
            let pad = Nm(best.margin_nm.ceil() as i64 + 2);
            if !poly_bbox.expand(pad).intersects(bb) {
                continue;
            }
        }
        for pe in poly.edges() {
            let pad = Nm(best.margin_nm.ceil() as i64 + 2);
            let pe_bb = pe.bbox().expand(pad);
            for be in bpoly.edges() {
                if !pe_bb.intersects(be.bbox()) {
                    continue;
                }
                let cp = segment_to_segment_closest_nm(pe, be);
                if cp.distance_nm < best.margin_nm {
                    best = SignedMargin {
                        margin_nm: cp.distance_nm,
                        feature_point: cp.point_a,
                        boundary_point: cp.point_b,
                    };
                    if best.margin_nm == 0.0 {
                        return best;
                    }
                }
            }
        }
    }
    best
}
