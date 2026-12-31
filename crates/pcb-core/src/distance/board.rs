use std::ops::ControlFlow;

use crate::board::{Board, Pad};
use crate::geom::{Point, Polygon, Rect, Segment};
use crate::spatial::{IndexedFilledPolygon, IndexedPolygon};
use crate::units::Nm;

use super::pad::{
    point_to_pad_drill_signed_margin_closest_nm, point_to_pad_drill_signed_margin_nm,
    segment_to_pad_drill_closest_nm, segment_to_pad_drill_distance_nm,
};

use super::polygon::{
    IndexedPolygonLike, expand_rect_by_nm, inset_rect_strict_nm,
    point_to_indexed_polygon_boundary_closest_nm, point_to_polygon_boundary_closest_nm,
    point_to_polygon_boundary_distance_nm, prefer_lhs_driver,
};
use super::segment::{
    point_to_rect_closest_nm, point_to_rect_distance_nm, segment_to_segment_closest_nm,
    segment_to_segment_distance_nm,
};
use super::{ClosestPoints, SignedMargin};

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
    for pad in &board.pads {
        if pad.is_npth_oval_slot()
            && let Some(signed) = point_to_pad_drill_signed_margin_nm(p, pad)
            && signed < margin
        {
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
    for pad in &board.pads {
        if pad.is_npth_oval_slot()
            && let Some(cand) = point_to_pad_drill_signed_margin_closest_nm(p, pad)
            && cand.margin_nm < best.margin_nm
        {
            best = cand;
        }
    }
    best
}

/// Signed margin in nanometers from segment `seg` to `board`'s substrate
/// (`outline_polygon` or `outline`, plus all `cutouts` and NPTH oval slots).
///
/// Contract:
/// - `> 0.0` when the entire segment lies strictly inside the board substrate,
/// - `== 0.0` when touching or crossing an outline/cutout boundary with both endpoints inside,
/// - `< 0.0` when at least one endpoint lies outside the outline or inside a cutout.
pub fn segment_to_board_margin_nm(seg: Segment, board: &Board) -> f64 {
    let has_npth_slots = board.pads.iter().any(Pad::is_npth_oval_slot);
    if board.outline_polygon.is_none() && board.cutouts.is_empty() && !has_npth_slots {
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
    if has_npth_slots && margin > 0.0 {
        for pad in &board.pads {
            if pad.is_npth_oval_slot()
                && let Some(d) = segment_to_pad_drill_distance_nm(seg, pad)
                && d < margin
            {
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
    let has_npth_slots = board.pads.iter().any(Pad::is_npth_oval_slot);
    if board.outline_polygon.is_none() && board.cutouts.is_empty() && !has_npth_slots {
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
    if has_npth_slots && best.margin_nm > 0.0 {
        for pad in &board.pads {
            if pad.is_npth_oval_slot()
                && let Some(cp) = segment_to_pad_drill_closest_nm(seg, pad)
                && cp.distance_nm < best.margin_nm
            {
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
/// substrate (`outline_polygon` or `outline`, plus all `cutouts` and NPTH oval slots).
///
/// Contract:
/// - `> 0.0` when the entire polygon lies strictly inside the board substrate and outside all cutouts,
/// - `== 0.0` when touching/crossing a boundary edge or enclosing a cutout with all vertices inside,
/// - `< 0.0` when at least one vertex lies outside the outline or inside a cutout.
pub fn polygon_to_board_margin_nm(poly: &Polygon, board: &Board) -> f64 {
    if poly.vertices.is_empty() {
        return f64::INFINITY;
    }
    let has_npth_slots = board.pads.iter().any(Pad::is_npth_oval_slot);
    if board.outline_polygon.is_none() && board.cutouts.is_empty() && !has_npth_slots {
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

    // Jordan-complete check: a pour enclosing a cutout or NPTH oval slot has all vertices
    // outside yet covers the boundary.
    if margin > 0.0 {
        for cutout in &board.cutouts {
            if let Some(&cv) = cutout.vertices.first()
                && poly.contains_point(cv)
            {
                return 0.0;
            }
        }
        if has_npth_slots {
            for pad in &board.pads {
                if pad.is_npth_oval_slot() && poly.contains_point(pad.position) {
                    return 0.0;
                }
            }
        }
    }

    if margin <= 0.0 {
        return margin;
    }

    let poly_bbox = poly.bbox().unwrap_or_default();
    for bpoly in board.outline_polygon.iter().chain(&board.cutouts) {
        if let Some(bb) = bpoly.bbox()
            && !expand_rect_by_nm(poly_bbox, margin).intersects(bb)
        {
            continue;
        }
        for pe in poly.edges() {
            let pe_bb = expand_rect_by_nm(pe.bbox(), margin);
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
    if has_npth_slots {
        for pad in &board.pads {
            if !pad.is_npth_oval_slot() {
                continue;
            }
            let Some(slot_bb) = pad.drill_bbox() else {
                continue;
            };
            if !expand_rect_by_nm(poly_bbox, margin).intersects(slot_bb) {
                continue;
            }
            for pe in poly.edges() {
                if !expand_rect_by_nm(pe.bbox(), margin).intersects(slot_bb) {
                    continue;
                }
                if let Some(d) = segment_to_pad_drill_distance_nm(pe, pad)
                    && d < margin
                {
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
    let has_npth_slots = board.pads.iter().any(Pad::is_npth_oval_slot);
    if board.outline_polygon.is_none() && board.cutouts.is_empty() && !has_npth_slots {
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

    // Jordan-complete check: a pour enclosing a cutout or NPTH oval slot covers the boundary (`margin == 0.0`).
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
        if has_npth_slots {
            for pad in &board.pads {
                if pad.is_npth_oval_slot() && poly.contains_point(pad.position) {
                    return SignedMargin {
                        margin_nm: 0.0,
                        feature_point: pad.position,
                        boundary_point: pad.position,
                    };
                }
            }
        }
    }

    if best.margin_nm <= 0.0 {
        return best;
    }

    let poly_bbox = poly.bbox().unwrap_or_default();
    for bpoly in board.outline_polygon.iter().chain(&board.cutouts) {
        if let Some(bb) = bpoly.bbox()
            && !expand_rect_by_nm(poly_bbox, best.margin_nm).intersects(bb)
        {
            continue;
        }
        for pe in poly.edges() {
            let pe_bb = expand_rect_by_nm(pe.bbox(), best.margin_nm);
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
    if has_npth_slots {
        for pad in &board.pads {
            if !pad.is_npth_oval_slot() {
                continue;
            }
            let Some(slot_bb) = pad.drill_bbox() else {
                continue;
            };
            if !expand_rect_by_nm(poly_bbox, best.margin_nm).intersects(slot_bb) {
                continue;
            }
            for pe in poly.edges() {
                if !expand_rect_by_nm(pe.bbox(), best.margin_nm).intersects(slot_bb) {
                    continue;
                }
                if let Some(cp) = segment_to_pad_drill_closest_nm(pe, pad)
                    && cp.distance_nm < best.margin_nm
                {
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

/// Signed margin from point `p` to `board`'s substrate using pre-indexed outline/cutout polygons.
///
/// Bit-for-bit equivalent to [`point_to_board_margin_closest_nm`].
pub fn point_to_indexed_board_margin_closest_nm(
    p: Point,
    board: &Board,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutouts_indexed: &[IndexedPolygon<'_>],
) -> SignedMargin {
    let mut best = if let Some(oi) = outline_indexed {
        let cp = point_to_indexed_polygon_boundary_closest_nm(p, oi);
        let margin_nm = if oi.contains_point(p) {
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

    for ci in cutouts_indexed {
        if ci.polygon().vertices.is_empty() {
            continue;
        }
        let cp = point_to_indexed_polygon_boundary_closest_nm(p, ci);
        let signed = if ci.contains_point(p) {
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
    for pad in &board.pads {
        if pad.is_npth_oval_slot()
            && let Some(cand) = point_to_pad_drill_signed_margin_closest_nm(p, pad)
            && cand.margin_nm < best.margin_nm
        {
            best = cand;
        }
    }
    best
}

/// Signed margin from segment `seg` to `board`'s substrate using pre-indexed outline/cutout polygons.
///
/// Bit-for-bit equivalent to [`segment_to_board_margin_closest_nm`].
pub fn segment_to_indexed_board_margin_closest_nm(
    seg: Segment,
    board: &Board,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutouts_indexed: &[IndexedPolygon<'_>],
) -> SignedMargin {
    let has_npth_slots = board.pads.iter().any(Pad::is_npth_oval_slot);
    if outline_indexed.is_none() && cutouts_indexed.is_empty() && !has_npth_slots {
        return segment_to_outline_margin_closest_nm(seg, board.outline);
    }

    let ma = point_to_indexed_board_margin_closest_nm(
        seg.start,
        board,
        outline_indexed,
        cutouts_indexed,
    );
    let mb =
        point_to_indexed_board_margin_closest_nm(seg.end, board, outline_indexed, cutouts_indexed);
    let mut best = if ma.margin_nm <= mb.margin_nm { ma } else { mb };

    // Boundary segment distances are always >= 0.0, so they can never strictly improve a <= 0.0 margin.
    if best.margin_nm <= 0.0 {
        return best;
    }

    let seg_bb = seg.bbox();
    let mut best_edge_key: Option<(usize, usize)> = None;
    for (bpoly_idx, bpoly) in outline_indexed
        .into_iter()
        .chain(cutouts_indexed.iter())
        .enumerate()
    {
        let q = expand_rect_by_nm(seg_bb, best.margin_nm);
        let _ = bpoly.query_edge_indices_while(q, |edge_idx, edge| {
            let cp = segment_to_segment_closest_nm(seg, edge);
            let better = match best_edge_key {
                None => cp.distance_nm < best.margin_nm,
                Some(cur_key) => cp
                    .distance_nm
                    .total_cmp(&best.margin_nm)
                    .then_with(|| (bpoly_idx, edge_idx).cmp(&cur_key))
                    .is_lt(),
            };
            if better {
                best = SignedMargin {
                    margin_nm: cp.distance_nm,
                    feature_point: cp.point_a,
                    boundary_point: cp.point_b,
                };
                best_edge_key = Some((bpoly_idx, edge_idx));
            }
            ControlFlow::Continue(())
        });
    }
    if has_npth_slots && best.margin_nm > 0.0 {
        for pad in &board.pads {
            if pad.is_npth_oval_slot()
                && let Some(cp) = segment_to_pad_drill_closest_nm(seg, pad)
                && cp.distance_nm < best.margin_nm
            {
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

/// Collect indices of vertices of `ipoly` that lie outside `inner` (`!inner.contains_point(v)`),
/// using BVH strip queries when `ipoly` is indexed.
fn collect_outside_inner_vertex_indices(
    ipoly: &IndexedPolygon<'_>,
    poly_bbox: Rect,
    inner: Rect,
    out: &mut Vec<usize>,
) {
    let verts = &ipoly.polygon().vertices;
    let left_edge = Nm(inner.min.x.0.saturating_sub(1));
    let right_edge = Nm(inner.max.x.0.saturating_add(1));
    let bottom_edge = Nm(inner.min.y.0.saturating_sub(1));
    let top_edge = Nm(inner.max.y.0.saturating_add(1));

    let strips = [
        (poly_bbox.min.x <= left_edge).then_some(Rect {
            min: poly_bbox.min,
            max: Point::new(inner.min.x, poly_bbox.max.y),
        }),
        (poly_bbox.max.x >= right_edge).then_some(Rect {
            min: Point::new(inner.max.x, poly_bbox.min.y),
            max: poly_bbox.max,
        }),
        (poly_bbox.min.y <= bottom_edge).then_some(Rect {
            min: poly_bbox.min,
            max: Point::new(poly_bbox.max.x, inner.min.y),
        }),
        (poly_bbox.max.y >= top_edge).then_some(Rect {
            min: Point::new(poly_bbox.min.x, inner.max.y),
            max: poly_bbox.max,
        }),
    ];
    for strip in strips.into_iter().flatten() {
        let _ = ipoly.query_edge_indices_while(strip, |idx, _| {
            if !inner.contains_point(verts[idx]) {
                out.push(idx);
            }
            ControlFlow::Continue(())
        });
    }
    out.sort_unstable();
    out.dedup();
}

#[inline]
fn board_inner_rect(outline: Rect, margin_nm: f64) -> Option<Rect> {
    inset_rect_strict_nm(outline, margin_nm)
}

#[inline]
fn push_edge_endpoints(
    out: &mut Vec<(usize, usize)>,
    ring_idx: usize,
    edge_idx: usize,
    ring_len: usize,
) {
    out.push((ring_idx, edge_idx));
    let next = if edge_idx + 1 == ring_len {
        0
    } else {
        edge_idx + 1
    };
    out.push((ring_idx, next));
}

/// Monomorphized Jordan-complete **Signed Board Margin** kernel shared by [`IndexedPolygon`]
/// and [`IndexedFilledPolygon`].
fn indexed_to_board_margin_closest_within_impl<P: IndexedPolygonLike>(
    ipoly: &P,
    board: &Board,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutouts_indexed: &[IndexedPolygon<'_>],
    max_margin_nm: f64,
) -> Option<SignedMargin> {
    ipoly.first_vertex()?;
    let poly_bbox = ipoly.bbox()?;

    // Fast path: rectangular board with no cutouts and no NPTH oval slots.
    let has_npth_slots = board.pads.iter().any(Pad::is_npth_oval_slot);
    if board.outline_polygon.is_none() && board.cutouts.is_empty() && !has_npth_slots {
        let inner = board_inner_rect(board.outline, max_margin_nm);
        if let Some(inner_rect) = inner
            && (0..ipoly.ring_count()).all(|ri| {
                ipoly
                    .ring(ri)
                    .bbox()
                    .is_none_or(|r_bb| inner_rect.contains_rect(r_bb))
            })
        {
            return None;
        }
        let mut best: Option<SignedMargin> = None;
        let mut cand_verts = Vec::new();
        for ring_idx in 0..ipoly.ring_count() {
            let ring = ipoly.ring(ring_idx);
            let verts = &ring.polygon().vertices;
            if verts.is_empty() {
                continue;
            }
            if let Some(inner_rect) = inner
                && ring.is_indexed()
            {
                let Some(r_bb) = ring.bbox() else {
                    continue;
                };
                if inner_rect.contains_rect(r_bb) {
                    continue;
                }
                cand_verts.clear();
                collect_outside_inner_vertex_indices(ring, r_bb, inner_rect, &mut cand_verts);
                for &idx in &cand_verts {
                    let cand = point_to_outline_margin_closest_nm(verts[idx], board.outline);
                    if best.is_none_or(|b| cand.margin_nm < b.margin_nm) {
                        best = Some(cand);
                    }
                }
            } else {
                for &v in verts {
                    let cand = point_to_outline_margin_closest_nm(v, board.outline);
                    if best.is_none_or(|b| cand.margin_nm < b.margin_nm) {
                        best = Some(cand);
                    }
                }
            }
        }
        return best.filter(|b| b.margin_nm <= max_margin_nm);
    }

    let search_dist = max_margin_nm.max(0.0);

    // Check ring seed vertices (outer + every hole) against board outline and cutouts.
    let mut all_seeds_inside_substrate = true;
    for ring_idx in 0..ipoly.ring_count() {
        let Some(&v0) = ipoly.ring(ring_idx).polygon().vertices.first() else {
            continue;
        };
        let in_outline = match outline_indexed {
            Some(oi) => oi.contains_point(v0),
            None => board.outline.contains_point(v0),
        };
        let in_cutout = cutouts_indexed.iter().any(|ci| ci.contains_point(v0))
            || (has_npth_slots
                && board.pads.iter().any(|pad| {
                    pad.is_npth_oval_slot()
                        && point_to_pad_drill_signed_margin_nm(v0, pad).is_some_and(|m| m <= 0.0)
                }));
        if !in_outline || in_cutout {
            all_seeds_inside_substrate = false;
            break;
        }
    }

    // Hole-aware Jordan check: a cutout or NPTH oval slot sitting inside a hole of `ipoly` is NOT enclosed by copper.
    let enclosed_cutout_pt = cutouts_indexed
        .iter()
        .find_map(|ci| {
            let &cv = ci.polygon().vertices.first()?;
            if !poly_bbox.contains_point(cv) {
                return None;
            }
            ipoly.contains_point(cv).then_some(cv)
        })
        .or_else(|| {
            if !has_npth_slots {
                return None;
            }
            board.pads.iter().find_map(|pad| {
                if !pad.is_npth_oval_slot() || !poly_bbox.contains_point(pad.position) {
                    return None;
                }
                ipoly.contains_point(pad.position).then_some(pad.position)
            })
        });

    // If outer boundary is rectangular (`outline_indexed` is `None`), collect vertices near/outside it.
    let mut rect_cand_verts: Vec<(usize, usize)> = Vec::new();
    let mut rect_all_verts = false;
    if outline_indexed.is_none() {
        let inner = board_inner_rect(board.outline, search_dist);
        match inner {
            Some(inner_rect) => {
                let mut ring_cands = Vec::new();
                for ring_idx in 0..ipoly.ring_count() {
                    let ring = ipoly.ring(ring_idx);
                    let Some(r_bb) = ring.bbox() else {
                        continue;
                    };
                    if !inner_rect.contains_rect(r_bb) {
                        ring_cands.clear();
                        collect_outside_inner_vertex_indices(
                            ring,
                            r_bb,
                            inner_rect,
                            &mut ring_cands,
                        );
                        rect_cand_verts.extend(ring_cands.iter().map(|&idx| (ring_idx, idx)));
                    }
                }
            }
            None => {
                rect_all_verts = true;
            }
        }
    }

    // Collect boundary edge-to-edge pairs within `search_dist` across outline_polygon + cutouts.
    struct EdgeHit {
        bpoly_idx: usize,
        ring_idx: usize,
        pe_idx: usize,
        be_idx: usize,
        cp: ClosestPoints,
    }
    let mut edge_hits: Vec<EdgeHit> = Vec::new();
    let poly_exp = expand_rect_by_nm(poly_bbox, search_dist);
    let poly_edge_count = ipoly.total_edge_count();

    let mut collect_bpoly_hits = |bpoly_idx: usize, bpoly: &IndexedPolygon<'_>| {
        let Some(b_bb) = bpoly.bbox() else {
            return;
        };
        if !poly_exp.intersects(b_bb) {
            return;
        }
        let b_exp = expand_rect_by_nm(b_bb, search_dist);
        let overlap = Rect {
            min: Point::new(
                poly_exp.min.x.max(b_exp.min.x),
                poly_exp.min.y.max(b_exp.min.y),
            ),
            max: Point::new(
                poly_exp.max.x.min(b_exp.max.x),
                poly_exp.max.y.min(b_exp.max.y),
            ),
        };
        if prefer_lhs_driver(poly_edge_count, bpoly.polygon().vertices.len()) {
            let _ = ipoly.query_ring_edges_while(overlap, |ring_idx, pe_idx, pe| {
                let q = expand_rect_by_nm(pe.bbox(), search_dist);
                let _ = bpoly.query_edge_indices_while(q, |be_idx, be| {
                    let cp = segment_to_segment_closest_nm(pe, be);
                    if cp.distance_nm <= search_dist {
                        edge_hits.push(EdgeHit {
                            bpoly_idx,
                            ring_idx,
                            pe_idx,
                            be_idx,
                            cp,
                        });
                    }
                    ControlFlow::Continue(())
                });
                ControlFlow::Continue(())
            });
        } else {
            let _ = bpoly.query_edge_indices_while(overlap, |be_idx, be| {
                let q = expand_rect_by_nm(be.bbox(), search_dist);
                let _ = ipoly.query_ring_edges_while(q, |ring_idx, pe_idx, pe| {
                    let cp = segment_to_segment_closest_nm(pe, be);
                    if cp.distance_nm <= search_dist {
                        edge_hits.push(EdgeHit {
                            bpoly_idx,
                            ring_idx,
                            pe_idx,
                            be_idx,
                            cp,
                        });
                    }
                    ControlFlow::Continue(())
                });
                ControlFlow::Continue(())
            });
        }
    };

    let mut bpoly_idx = 0usize;
    if let Some(oi) = outline_indexed {
        collect_bpoly_hits(bpoly_idx, oi);
        bpoly_idx += 1;
    }
    for ci in cutouts_indexed {
        collect_bpoly_hits(bpoly_idx, ci);
        bpoly_idx += 1;
    }
    if has_npth_slots {
        for pad in &board.pads {
            if !pad.is_npth_oval_slot() {
                continue;
            }
            let Some(slot_bb) = pad.drill_bbox() else {
                continue;
            };
            if !poly_exp.intersects(slot_bb) {
                bpoly_idx += 1;
                continue;
            }
            let slot_exp = expand_rect_by_nm(slot_bb, search_dist);
            let _ = ipoly.query_ring_edges_while(slot_exp, |ring_idx, pe_idx, pe| {
                if let Some(cp) = segment_to_pad_drill_closest_nm(pe, pad)
                    && cp.distance_nm <= search_dist
                {
                    edge_hits.push(EdgeHit {
                        bpoly_idx,
                        ring_idx,
                        pe_idx,
                        be_idx: 0,
                        cp,
                    });
                }
                ControlFlow::Continue(())
            });
            bpoly_idx += 1;
        }
    }

    // Fast exit: all ring seeds strictly inside substrate, no enclosed cutout, no near/crossing edges.
    if all_seeds_inside_substrate
        && enclosed_cutout_pt.is_none()
        && !rect_all_verts
        && rect_cand_verts.is_empty()
        && edge_hits.is_empty()
    {
        return None;
    }

    let may_have_outside_vertex = !all_seeds_inside_substrate
        || rect_all_verts
        || edge_hits.iter().any(|h| h.cp.distance_nm == 0.0);

    let mut best: Option<SignedMargin> = None;

    if !may_have_outside_vertex {
        // All vertices lie strictly inside the substrate; only endpoints of candidate edges
        // or vertices near the rectangular outline can attain margin <= search_dist.
        let mut cand_verts = rect_cand_verts;
        for h in &edge_hits {
            let n = ipoly.ring(h.ring_idx).polygon().vertices.len();
            push_edge_endpoints(&mut cand_verts, h.ring_idx, h.pe_idx, n);
        }
        cand_verts.sort_unstable();
        cand_verts.dedup();
        for (ring_idx, v_idx) in cand_verts {
            let v = ipoly.ring(ring_idx).polygon().vertices[v_idx];
            let cand = point_to_indexed_board_margin_closest_nm(
                v,
                board,
                outline_indexed,
                cutouts_indexed,
            );
            if best.is_none_or(|b| cand.margin_nm < b.margin_nm) {
                best = Some(cand);
            }
        }
    } else {
        for ring_idx in 0..ipoly.ring_count() {
            for &v in &ipoly.ring(ring_idx).polygon().vertices {
                let cand = point_to_indexed_board_margin_closest_nm(
                    v,
                    board,
                    outline_indexed,
                    cutouts_indexed,
                );
                if best.is_none_or(|b| cand.margin_nm < b.margin_nm) {
                    best = Some(cand);
                }
            }
        }
    }

    // Jordan-complete check: a pour enclosing a cutout covers the cutout boundary (`margin == 0.0`).
    if best.is_none_or(|b| b.margin_nm > 0.0)
        && let Some(cv) = enclosed_cutout_pt
    {
        let zero = SignedMargin {
            margin_nm: 0.0,
            feature_point: cv,
            boundary_point: cv,
        };
        return (0.0 <= max_margin_nm).then_some(zero);
    }

    if let Some(b) = best
        && b.margin_nm <= 0.0
    {
        return (b.margin_nm <= max_margin_nm).then_some(b);
    }

    edge_hits.sort_unstable_by_key(|h| (h.bpoly_idx, h.ring_idx, h.pe_idx, h.be_idx));
    for h in edge_hits {
        if best.is_none_or(|b| h.cp.distance_nm < b.margin_nm) {
            best = Some(SignedMargin {
                margin_nm: h.cp.distance_nm,
                feature_point: h.cp.point_a,
                boundary_point: h.cp.point_b,
            });
        }
    }

    best.filter(|b| b.margin_nm <= max_margin_nm)
}

/// Compute the **Signed Board Margin** from an indexed polygon `ipoly` to `board`
/// (outer boundary and cutouts), returning `Some(SignedMargin)` only when the margin
/// is `<= max_margin_nm` (or `None` when safely farther inside the **Board Substrate**).
#[inline]
pub fn indexed_polygon_to_board_margin_closest_within_nm(
    ipoly: &IndexedPolygon<'_>,
    board: &Board,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutouts_indexed: &[IndexedPolygon<'_>],
    max_margin_nm: f64,
) -> Option<SignedMargin> {
    indexed_to_board_margin_closest_within_impl(
        ipoly,
        board,
        outline_indexed,
        cutouts_indexed,
        max_margin_nm,
    )
}

/// Hole-aware **Signed Board Margin** from [`IndexedFilledPolygon`] `fp` (`outer \ union(holes)`)
/// to `board` (outer boundary and cutouts), returning `Some(SignedMargin)` only when the margin
/// is `<= max_margin_nm`.
///
/// Delegates directly to [`indexed_polygon_to_board_margin_closest_within_nm`] when `fp.holes()`
/// is empty (preserving legacy **Keyhole Seam** behavior).
#[inline]
pub fn indexed_filled_polygon_to_board_margin_closest_within_nm(
    fp: &IndexedFilledPolygon<'_>,
    board: &Board,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutouts_indexed: &[IndexedPolygon<'_>],
    max_margin_nm: f64,
) -> Option<SignedMargin> {
    if fp.holes().is_empty() {
        indexed_to_board_margin_closest_within_impl(
            fp.outer(),
            board,
            outline_indexed,
            cutouts_indexed,
            max_margin_nm,
        )
    } else {
        indexed_to_board_margin_closest_within_impl(
            fp,
            board,
            outline_indexed,
            cutouts_indexed,
            max_margin_nm,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::polygon::MAX_SAFE_EXPAND_NM;
    use super::*;
    use crate::board::BoardBuilder;
    use crate::solution::FilledPolygon;

    #[test]
    fn board_inner_rect_handles_finite_negative_and_non_finite_margins() {
        let outline = Rect::from_mm(0.0, 0.0, 20.0, 20.0);
        assert_eq!(
            board_inner_rect(outline, 1_000_000.5),
            outline.inset(Nm(1_000_001))
        );
        assert_eq!(board_inner_rect(outline, -50.0), outline.inset(Nm(1)));
        assert_eq!(board_inner_rect(outline, f64::INFINITY), None);
        assert_eq!(board_inner_rect(outline, f64::NAN), None);
        assert_eq!(board_inner_rect(outline, MAX_SAFE_EXPAND_NM * 2.0), None);
    }

    #[test]
    fn segment_to_indexed_board_margin_matches_unindexed_parity() {
        // High-vertex circular board outline (> 64 vertices so BVH is active) + rectangular cutout.
        let mut outline_verts = Vec::with_capacity(96);
        for i in 0..96 {
            let theta = std::f64::consts::TAU * (i as f64) / 96.0;
            outline_verts.push(Point::mm(
                20.0 + 18.0 * theta.cos(),
                20.0 + 18.0 * theta.sin(),
            ));
        }
        let cutout = Polygon::from_rect(Rect::from_mm(16.0, 16.0, 24.0, 24.0));
        let mut builder = BoardBuilder::new("circular", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
            .outline_polygon(Polygon::new(outline_verts));
        builder.add_cutout(cutout);
        let board = builder.build();

        let outline_indexed = board.outline_polygon.as_ref().map(IndexedPolygon::new);
        let cutouts_indexed: Vec<IndexedPolygon<'_>> =
            board.cutouts.iter().map(IndexedPolygon::new).collect();

        let test_segments = [
            // Strictly inside substrate near outer edge
            Segment::new(Point::mm(10.0, 20.0), Point::mm(10.0, 25.0)),
            // Strictly inside substrate grazing the cutout corner via interior of segment
            Segment::new(Point::mm(14.0, 26.0), Point::mm(26.0, 26.0)),
            // Crossing the cutout with both endpoints inside substrate (margin == 0.0)
            Segment::new(Point::mm(12.0, 20.0), Point::mm(28.0, 20.0)),
            // One endpoint inside the cutout (margin < 0.0)
            Segment::new(Point::mm(12.0, 20.0), Point::mm(20.0, 20.0)),
            // Outside the circular outline (margin < 0.0)
            Segment::new(Point::mm(1.0, 1.0), Point::mm(5.0, 1.0)),
        ];

        for seg in test_segments {
            let unindexed = segment_to_board_margin_closest_nm(seg, &board);
            let indexed = segment_to_indexed_board_margin_closest_nm(
                seg,
                &board,
                outline_indexed.as_ref(),
                &cutouts_indexed,
            );
            assert_eq!(indexed, unindexed, "mismatch for segment {seg:?}");
        }

        // Rectangular board with no cutouts fast path parity.
        let rect_board = BoardBuilder::new("rect", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
        let seg = Segment::new(Point::mm(2.0, 5.0), Point::mm(18.0, 19.0));
        assert_eq!(
            segment_to_indexed_board_margin_closest_nm(seg, &rect_board, None, &[]),
            segment_to_board_margin_closest_nm(seg, &rect_board)
        );
    }

    #[test]
    fn indexed_filled_polygon_board_margin_checks_both_edge_endpoints_and_rect_fast_path() {
        // 1. Rectangular board fast path with holes: strictly inside vs near edge.
        let rect_board = BoardBuilder::new("rect", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
        let fp = FilledPolygon::new(
            Polygon::from_rect(Rect::from_mm(3.0, 3.0, 17.0, 17.0)),
            vec![Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0))],
        );
        let ifp = IndexedFilledPolygon::new(&fp);
        assert!(
            indexed_filled_polygon_to_board_margin_closest_within_nm(
                &ifp,
                &rect_board,
                None,
                &[],
                2_000_000.0
            )
            .is_none()
        );
        let hit = indexed_filled_polygon_to_board_margin_closest_within_nm(
            &ifp,
            &rect_board,
            None,
            &[],
            3_500_000.0,
        )
        .expect("should hit at 3.0 mm margin");
        assert!((hit.margin_nm - 3_000_000.0).abs() < 1e-6);

        // 2. Non-rectangular cutout where the end vertex `(pe_idx + 1) % n` of a hole edge is
        //    closer to the cutout than `pe_idx` itself (reconciled behavior #3).
        let cutout = Polygon::from_rect(Rect::from_mm(9.0, 9.0, 11.0, 11.0));
        let mut builder = BoardBuilder::new("cutout", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        builder.add_cutout(cutout);
        let board = builder.build();
        let cutouts_indexed: Vec<IndexedPolygon<'_>> =
            board.cutouts.iter().map(IndexedPolygon::new).collect();
        let margin = indexed_filled_polygon_to_board_margin_closest_within_nm(
            &ifp,
            &board,
            None,
            &cutouts_indexed,
            1_500_000.0,
        )
        .expect("hole boundary is 1.0 mm from cutout");
        assert!((margin.margin_nm - 1_000_000.0).abs() < 1e-6);
    }

    #[test]
    fn polygon_to_board_margin_nm_finds_interior_edge_approach_to_cutout() {
        // Square polygon [2, 2]..[18, 18] has all 4 vertices >= 2 mm from the outer board and
        // far from the thin centered cutout [9, 1.5]..[11, 1.8] below its bottom edge; wait:
        // place the cutout at [9, 1.5]..[11, 1.8] so its top edge y = 1.8 is only 0.2 mm from
        // the interior of the polygon's bottom edge y = 2.0, while every polygon vertex is
        // >= 2.0 mm away from all board edges and cutouts.
        let mut builder = BoardBuilder::new("cutout_edge", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        builder.add_cutout(Polygon::from_rect(Rect::from_mm(9.0, 1.5, 11.0, 1.8)));
        let board = builder.build();
        let poly = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 18.0, 18.0));

        let m = polygon_to_board_margin_nm(&poly, &board);
        assert!((m - 200_000.0).abs() < 1e-6, "got {m}");
        let mc = polygon_to_board_margin_closest_nm(&poly, &board);
        assert!(
            (mc.margin_nm - 200_000.0).abs() < 1e-6,
            "got {}",
            mc.margin_nm
        );
    }

    #[test]
    fn segment_to_indexed_board_margin_covers_single_boundary_kinds_and_edge_ties() {
        // 1. Rectangular outline + single cutout (`outline_indexed: None`, `cutouts_indexed` non-empty).
        let mut b1 = BoardBuilder::new("rect_cutout", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b1.add_cutout(Polygon::from_rect(Rect::from_mm(9.0, 11.0, 11.0, 13.0)));
        let board1 = b1.build();
        let cutouts1: Vec<IndexedPolygon<'_>> =
            board1.cutouts.iter().map(IndexedPolygon::new).collect();
        let seg1 = Segment::new(Point::mm(4.0, 10.0), Point::mm(16.0, 10.0));
        assert_eq!(
            segment_to_indexed_board_margin_closest_nm(seg1, &board1, None, &cutouts1),
            segment_to_board_margin_closest_nm(seg1, &board1)
        );
        assert!(
            (segment_to_indexed_board_margin_closest_nm(seg1, &board1, None, &cutouts1).margin_nm
                - 1_000_000.0)
                .abs()
                < 1e-6
        );

        // 2. Non-rectangular outline + no cutouts (`outline_indexed: Some`, `cutouts_indexed` empty).
        let outline_poly = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 20.0),
            Point::mm(10.0, 11.0), // inward V-notch at (10, 11)
            Point::mm(0.0, 20.0),
        ]);
        let board2 = BoardBuilder::new("notch", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .outline_polygon(outline_poly)
            .build();
        let oi2 = board2.outline_polygon.as_ref().map(IndexedPolygon::new);
        assert_eq!(
            segment_to_indexed_board_margin_closest_nm(seg1, &board2, oi2.as_ref(), &[]),
            segment_to_board_margin_closest_nm(seg1, &board2)
        );

        // 3. Two cutouts at decreasing distances (2 mm then 1 mm) + symmetric 1 mm tie:
        //    verifies strict improvement after `Some(cur_key)` and lowest `(bpoly_idx, edge_idx)` tie-breaking.
        let mut b3 = BoardBuilder::new("multi_cutout", Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        b3.add_cutout(Polygon::from_rect(Rect::from_mm(14.0, 17.0, 16.0, 19.0))); // 2 mm above y=15
        b3.add_cutout(Polygon::from_rect(Rect::from_mm(14.0, 16.0, 16.0, 16.5))); // 1 mm above y=15
        b3.add_cutout(Polygon::from_rect(Rect::from_mm(14.0, 13.5, 16.0, 14.0))); // 1 mm below y=15 (tie with cutout 1)
        let board3 = b3.build();
        let cutouts3: Vec<IndexedPolygon<'_>> =
            board3.cutouts.iter().map(IndexedPolygon::new).collect();
        let seg3 = Segment::new(Point::mm(5.0, 15.0), Point::mm(25.0, 15.0));
        let got3 = segment_to_indexed_board_margin_closest_nm(seg3, &board3, None, &cutouts3);
        let expected3 = segment_to_board_margin_closest_nm(seg3, &board3);
        assert_eq!(got3, expected3);
        assert!((got3.margin_nm - 1_000_000.0).abs() < 1e-6);

        // 4. Endpoint tied with interior edge: endpoint witness must win (strict `<` when `best_edge_key` is `None`).
        let mut b4 = BoardBuilder::new("endpoint_tie", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b4.add_cutout(Polygon::from_rect(Rect::from_mm(9.0, 12.0, 11.0, 14.0))); // 2 mm from seg y=10
        let board4 = b4.build();
        let cutouts4: Vec<IndexedPolygon<'_>> =
            board4.cutouts.iter().map(IndexedPolygon::new).collect();
        let seg4 = Segment::new(Point::mm(2.0, 10.0), Point::mm(18.0, 10.0)); // start at x=2 -> 2 mm from left wall
        let got4 = segment_to_indexed_board_margin_closest_nm(seg4, &board4, None, &cutouts4);
        assert_eq!(got4, segment_to_board_margin_closest_nm(seg4, &board4));
        assert_eq!(got4.feature_point, Point::mm(2.0, 10.0));
    }

    #[test]
    fn indexed_rect_fast_path_preserves_lowest_vertex_tie_break_and_push_edge_endpoints() {
        // Build a 68-vertex (>= 64 so BVH is active) rectangular polygon with multiple vertices
        // tied at exact 1.0 mm margin from the left board edge (x = 1.0 mm).
        let mut verts = Vec::with_capacity(68);
        for i in 0..17 {
            verts.push(Point::mm(1.0 + i as f64, 2.0));
        }
        for i in 0..17 {
            verts.push(Point::mm(18.0, 2.0 + i as f64));
        }
        for i in 0..17 {
            verts.push(Point::mm(18.0 - i as f64, 18.0));
        }
        for i in 0..17 {
            verts.push(Point::mm(1.0, 18.0 - i as f64));
        }
        let poly = Polygon::new(verts);
        let ipoly = IndexedPolygon::new(&poly);
        assert!(ipoly.is_indexed());

        let board = BoardBuilder::new("rect_tie", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
        let indexed = indexed_polygon_to_board_margin_closest_within_nm(
            &ipoly,
            &board,
            None,
            &[],
            2_000_000.0,
        )
        .expect("margin 1.0 mm <= 2.0 mm");
        let unindexed = polygon_to_board_margin_closest_nm(&poly, &board);
        assert_eq!(indexed, unindexed);
        assert_eq!(indexed.feature_point, Point::mm(1.0, 2.0));

        // Direct check on `push_edge_endpoints` for non-wrap and wrap-around indices.
        let mut out = Vec::new();
        push_edge_endpoints(&mut out, 0, 0, 4);
        assert_eq!(out, vec![(0, 0), (0, 1)]);
        out.clear();
        push_edge_endpoints(&mut out, 1, 2, 4);
        assert_eq!(out, vec![(1, 2), (1, 3)]);
        out.clear();
        push_edge_endpoints(&mut out, 1, 3, 4);
        assert_eq!(out, vec![(1, 3), (1, 0)]);
    }
}
