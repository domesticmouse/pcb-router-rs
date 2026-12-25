use std::ops::ControlFlow;

use crate::board::Board;
use crate::geom::{Point, Polygon, Rect, Segment};
use crate::spatial::{IndexedFilledPolygon, IndexedPolygon};
use crate::units::Nm;

use super::polygon::{
    MAX_SAFE_EXPAND_NM, expand_rect_by_nm, point_to_indexed_polygon_boundary_closest_nm,
    point_to_polygon_boundary_closest_nm, point_to_polygon_boundary_distance_nm,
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

/// Jordan-complete signed margin from filled [`IndexedPolygon`] `ipoly` to `board`'s
/// substrate, returning `Some` iff `margin_nm <= max_margin_nm`.
///
/// Uses BVH acceleration over `ipoly`, `outline_indexed`, and `cutouts_indexed` with
/// deterministic tie-breaking for bit-for-bit parity with
/// [`polygon_to_board_margin_closest_nm`] and zero `O(V)` scan on passing zones.
#[inline]
fn board_inner_rect(outline: Rect, margin_nm: f64) -> Option<Rect> {
    if margin_nm <= MAX_SAFE_EXPAND_NM {
        let inset_nm = (margin_nm.floor() as i64).max(0).saturating_add(1);
        outline.inset(Nm(inset_nm))
    } else {
        None
    }
}

/// Compute the **Signed Board Margin** from an indexed polygon `ipoly` to `board`
/// (outer boundary and cutouts), returning `Some(SignedMargin)` only when the margin
/// is strictly within `max_margin_nm` (or `None` when safely farther inside the **Board Substrate**).
pub fn indexed_polygon_to_board_margin_closest_within_nm(
    ipoly: &IndexedPolygon<'_>,
    board: &Board,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutouts_indexed: &[IndexedPolygon<'_>],
    max_margin_nm: f64,
) -> Option<SignedMargin> {
    let poly = ipoly.polygon();
    if poly.vertices.is_empty() {
        return None;
    }
    let poly_bbox = ipoly.bbox()?;

    // Fast path: rectangular board with no cutouts.
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        let inner = board_inner_rect(board.outline, max_margin_nm);
        if let Some(inner_rect) = inner
            && inner_rect.contains_rect(poly_bbox)
        {
            return None;
        }
        let best = if let Some(inner_rect) = inner
            && ipoly.is_indexed()
        {
            let mut cand_verts = Vec::new();
            collect_outside_inner_vertex_indices(ipoly, poly_bbox, inner_rect, &mut cand_verts);
            let mut best: Option<SignedMargin> = None;
            for idx in cand_verts {
                let cand = point_to_outline_margin_closest_nm(poly.vertices[idx], board.outline);
                if best.is_none_or(|b| cand.margin_nm < b.margin_nm) {
                    best = Some(cand);
                }
            }
            best?
        } else {
            let mut best = point_to_outline_margin_closest_nm(poly.vertices[0], board.outline);
            for &v in &poly.vertices[1..] {
                let cand = point_to_outline_margin_closest_nm(v, board.outline);
                if cand.margin_nm < best.margin_nm {
                    best = cand;
                }
            }
            best
        };
        return (best.margin_nm <= max_margin_nm).then_some(best);
    }

    let search_dist = max_margin_nm.max(0.0);
    let v0 = poly.vertices[0];
    let v0_in_outline = match outline_indexed {
        Some(oi) => oi.contains_point(v0),
        None => board.outline.contains_point(v0),
    };
    let v0_in_cutout = cutouts_indexed.iter().any(|ci| ci.contains_point(v0));

    let enclosed_cutout_pt = cutouts_indexed.iter().find_map(|ci| {
        let &cv = ci.polygon().vertices.first()?;
        if !poly_bbox.contains_point(cv) {
            return None;
        }
        ipoly.contains_point(cv).then_some(cv)
    });

    // If outer boundary is rectangular (outline_polygon is None), collect vertices near/outside it.
    let mut rect_cand_verts = Vec::new();
    let mut rect_all_verts = false;
    if outline_indexed.is_none() {
        let inner = board_inner_rect(board.outline, search_dist);
        match inner {
            Some(inner_rect) => {
                if !inner_rect.contains_rect(poly_bbox) {
                    collect_outside_inner_vertex_indices(
                        ipoly,
                        poly_bbox,
                        inner_rect,
                        &mut rect_cand_verts,
                    );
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
        pe_idx: usize,
        be_idx: usize,
        cp: ClosestPoints,
    }
    let mut edge_hits: Vec<EdgeHit> = Vec::new();
    let poly_exp = expand_rect_by_nm(poly_bbox, search_dist);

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
        if poly
            .vertices
            .len()
            .cmp(&bpoly.polygon().vertices.len())
            .is_le()
        {
            let _ = ipoly.query_edge_indices_while(overlap, |pe_idx, pe| {
                let q = expand_rect_by_nm(pe.bbox(), search_dist);
                let _ = bpoly.query_edge_indices_while(q, |be_idx, be| {
                    let cp = segment_to_segment_closest_nm(pe, be);
                    if cp.distance_nm <= search_dist {
                        edge_hits.push(EdgeHit {
                            bpoly_idx,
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
                let _ = ipoly.query_edge_indices_while(q, |pe_idx, pe| {
                    let cp = segment_to_segment_closest_nm(pe, be);
                    if cp.distance_nm <= search_dist {
                        edge_hits.push(EdgeHit {
                            bpoly_idx,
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

    // Fast exit: v0 strictly inside substrate, no enclosed cutout, no near/crossing boundary edges.
    if v0_in_outline
        && !v0_in_cutout
        && enclosed_cutout_pt.is_none()
        && !rect_all_verts
        && rect_cand_verts.is_empty()
        && edge_hits.is_empty()
    {
        return None;
    }

    let may_have_outside_vertex = !v0_in_outline
        || v0_in_cutout
        || rect_all_verts
        || edge_hits.iter().any(|h| h.cp.distance_nm == 0.0);

    let mut best: Option<SignedMargin> = None;

    if !may_have_outside_vertex {
        // All vertices lie strictly inside the substrate; only endpoints of candidate edges
        // or vertices near the rectangular outline can attain margin <= search_dist.
        let n = poly.vertices.len();
        let mut cand_verts = rect_cand_verts;
        for h in &edge_hits {
            cand_verts.push(h.pe_idx);
            let next = if h.pe_idx + 1 == n { 0 } else { h.pe_idx + 1 };
            cand_verts.push(next);
        }
        cand_verts.sort_unstable();
        cand_verts.dedup();
        for idx in cand_verts {
            let cand = point_to_indexed_board_margin_closest_nm(
                poly.vertices[idx],
                board,
                outline_indexed,
                cutouts_indexed,
            );
            if best.is_none_or(|b| cand.margin_nm < b.margin_nm) {
                best = Some(cand);
            }
        }
    } else {
        let mut b = point_to_indexed_board_margin_closest_nm(
            poly.vertices[0],
            board,
            outline_indexed,
            cutouts_indexed,
        );
        for &v in &poly.vertices[1..] {
            let cand = point_to_indexed_board_margin_closest_nm(
                v,
                board,
                outline_indexed,
                cutouts_indexed,
            );
            if cand.margin_nm < b.margin_nm {
                b = cand;
            }
        }
        best = Some(b);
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

    edge_hits.sort_unstable_by_key(|h| (h.bpoly_idx, h.pe_idx, h.be_idx));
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

/// Hole-aware **Signed Board Margin** from [`IndexedFilledPolygon`] `fp` (`outer \ union(holes)`)
/// to `board` (outer boundary and cutouts), returning `Some(SignedMargin)` only when the margin
/// is `<= max_margin_nm`.
///
/// Delegates directly to [`indexed_polygon_to_board_margin_closest_within_nm`] when `fp.holes()`
/// is empty (preserving legacy **Keyhole Seam** behavior).
pub fn indexed_filled_polygon_to_board_margin_closest_within_nm(
    fp: &IndexedFilledPolygon<'_>,
    board: &Board,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutouts_indexed: &[IndexedPolygon<'_>],
    max_margin_nm: f64,
) -> Option<SignedMargin> {
    if fp.holes().is_empty() || (board.outline_polygon.is_none() && board.cutouts.is_empty()) {
        return indexed_polygon_to_board_margin_closest_within_nm(
            fp.outer(),
            board,
            outline_indexed,
            cutouts_indexed,
            max_margin_nm,
        );
    }

    let poly_bbox = fp.bbox()?;
    let search_dist = max_margin_nm.max(0.0);

    // Check ring seed vertices (outer + every hole) against board outline and cutouts.
    let mut all_seeds_inside_substrate = true;
    for ring in std::iter::once(fp.outer()).chain(fp.holes().iter()) {
        let Some(&v0) = ring.polygon().vertices.first() else {
            continue;
        };
        let in_outline = match outline_indexed {
            Some(oi) => oi.contains_point(v0),
            None => board.outline.contains_point(v0),
        };
        let in_cutout = cutouts_indexed.iter().any(|ci| ci.contains_point(v0));
        if !in_outline || in_cutout {
            all_seeds_inside_substrate = false;
            break;
        }
    }

    // Hole-aware Jordan check: a cutout sitting inside a hole of `fp` is NOT enclosed by copper.
    let enclosed_cutout_pt = cutouts_indexed.iter().find_map(|ci| {
        let &cv = ci.polygon().vertices.first()?;
        if !poly_bbox.contains_point(cv) {
            return None;
        }
        fp.contains_point(cv).then_some(cv)
    });

    let mut rect_cand_verts: Vec<(usize, usize)> = Vec::new();
    let mut rect_all_verts = false;
    if outline_indexed.is_none() {
        let inner = board_inner_rect(board.outline, search_dist);
        match inner {
            Some(inner_rect) => {
                if !inner_rect.contains_rect(poly_bbox) {
                    let mut outer_cands = Vec::new();
                    collect_outside_inner_vertex_indices(
                        fp.outer(),
                        poly_bbox,
                        inner_rect,
                        &mut outer_cands,
                    );
                    rect_cand_verts.extend(outer_cands.into_iter().map(|idx| (0usize, idx)));
                }
            }
            None => {
                rect_all_verts = true;
            }
        }
    }

    struct EdgeHit {
        bpoly_idx: usize,
        ring_idx: usize,
        pe_idx: usize,
        be_idx: usize,
        cp: ClosestPoints,
    }
    let mut edge_hits: Vec<EdgeHit> = Vec::new();
    let poly_exp = expand_rect_by_nm(poly_bbox, search_dist);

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
        let _ = fp.query_all_ring_edges_while(overlap, |ring_idx, pe_idx, pe| {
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

    let ring_poly = |ring_idx: usize| -> &Polygon {
        if ring_idx == 0 {
            fp.outer().polygon()
        } else {
            fp.holes()[ring_idx - 1].polygon()
        }
    };

    let mut best: Option<SignedMargin> = None;

    if !may_have_outside_vertex {
        let mut cand_verts = rect_cand_verts;
        for h in &edge_hits {
            let n = ring_poly(h.ring_idx).vertices.len();
            cand_verts.push((h.ring_idx, h.pe_idx));
            let next = if h.pe_idx + 1 == n { 0 } else { h.pe_idx + 1 };
            cand_verts.push((h.ring_idx, next));
        }
        cand_verts.sort_unstable();
        cand_verts.dedup();
        for (ring_idx, v_idx) in cand_verts {
            let v = ring_poly(ring_idx).vertices[v_idx];
            let cand =
                point_to_indexed_board_margin_closest_nm(v, board, outline_indexed, cutouts_indexed);
            if best.is_none_or(|b| cand.margin_nm < b.margin_nm) {
                best = Some(cand);
            }
        }
    } else {
        for ring in std::iter::once(fp.outer()).chain(fp.holes().iter()) {
            for &v in &ring.polygon().vertices {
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

#[cfg(test)]
mod tests {
    use super::*;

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
}
