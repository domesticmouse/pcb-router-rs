//! Deterministic Polylabel-style maximum-margin interior point search over exact `i64` shapes.

use i_overlay::i_shape::int::shape::{IntShape, IntShapes};
use pcb_core::{Point, Rect};

use super::int_shape_to_filled_polygon;

/// Signed Euclidean distance (in nm) from `pt` to an indexed [`FilledPolygon`]'s boundary:
/// positive when strictly inside `outer \ union(holes)`, zero on boundary, negative outside.
///
/// Uses `IndexedFilledPolygon`'s AABB tree with an expanding search window (`O(log V)`).
pub(super) fn signed_distance_to_indexed_poly(
    pt: Point,
    indexed: &pcb_core::spatial::IndexedFilledPolygon<'_>,
    initial_radius_nm: i64,
    bbox_diag_nm: i64,
) -> f64 {
    use pcb_core::distance::point_to_segment_distance_nm;
    use std::ops::ControlFlow;

    let inside = indexed.contains_point(pt);

    let mut min_dist = f64::INFINITY;
    let mut radius = initial_radius_nm.max(250_000);
    let max_radius = bbox_diag_nm.max(radius).saturating_add(1);

    for _ in 0..64 {
        let query = Rect::new(
            Point::nm(pt.x.0.saturating_sub(radius), pt.y.0.saturating_sub(radius)),
            Point::nm(pt.x.0.saturating_add(radius), pt.y.0.saturating_add(radius)),
        );
        let _ = indexed.query_all_edges_while(query, |edge| {
            min_dist = min_dist.min(point_to_segment_distance_nm(pt, edge));
            ControlFlow::<()>::Continue(())
        });
        if min_dist <= (radius as f64) {
            break;
        }
        if radius == max_radius {
            break;
        }
        radius = radius.saturating_mul(2).min(max_radius);
    }

    if inside { min_dist } else { -min_dist }
}

/// Find the approximate maximum-margin interior point (pole of inaccessibility) across all
/// shapes in `shapes`, returning `(point, margin_nm)` with `margin_nm >= 0.0`, or `None` if
/// `shapes` has no interior.
///
/// Uses a deterministic Polylabel-style quadtree search over exact `i64` coordinates backed
/// by [`IndexedFilledPolygon`](pcb_core::spatial::IndexedFilledPolygon) with `50 µm`
/// convergence precision.
pub fn max_margin_interior_point(shapes: &IntShapes<i64>) -> Option<(Point, f64)> {
    let mut best: Option<(Point, f64)> = None;
    for shape in shapes {
        if let Some((pt, margin)) = max_margin_interior_point_for_shape(shape) {
            let is_better = match best {
                None => true,
                Some((bp, bm)) => {
                    margin > bm + 1.0 || ((margin - bm).abs() <= 1.0 && (pt.x, pt.y) < (bp.x, bp.y))
                }
            };
            if is_better {
                best = Some((pt, margin));
            }
        }
    }
    best
}

pub(super) fn max_margin_interior_point_for_shape(shape: &IntShape<i64>) -> Option<(Point, f64)> {
    max_margin_interior_point_for_shape_with_stats(shape).0
}

pub(super) fn max_margin_interior_point_for_shape_with_stats(
    shape: &IntShape<i64>,
) -> (Option<(Point, f64)>, usize, usize, usize) {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;

    let Some(filled) = int_shape_to_filled_polygon(shape) else {
        return (None, 0, 0, 0);
    };
    let indexed = pcb_core::spatial::IndexedFilledPolygon::new(&filled);
    let Some(bb) = indexed.bbox() else {
        return (None, 0, 0, 0);
    };
    let min_x = bb.min.x.0;
    let min_y = bb.min.y.0;
    let max_x = bb.max.x.0;
    let max_y = bb.max.y.0;

    let width = max_x.saturating_sub(min_x);
    let height = max_y.saturating_sub(min_y);
    if width <= 0 {
        return (None, 0, 0, 0);
    }
    if height <= 0 {
        return (None, 0, 0, 0);
    }
    let bbox_diag = ((width as f64).hypot(height as f64).ceil() as i64).max(1);

    #[derive(Copy, Clone, PartialEq, Eq, PartialOrd, Ord)]
    struct Cell {
        max_dist_nm: i64,
        cx: Reverse<i64>,
        cy: Reverse<i64>,
        h: i64,
    }

    let eval_cell = |cx: i64, cy: i64, h: i64, hint_r: i64| -> (Cell, f64) {
        let dist = signed_distance_to_indexed_poly(
            Point::nm(cx, cy),
            &indexed,
            hint_r.max(h.saturating_mul(2)),
            bbox_diag,
        );
        let max_dist_nm = (dist + (h as f64) * std::f64::consts::SQRT_2).ceil() as i64;
        (
            Cell {
                max_dist_nm,
                cx: Reverse(cx),
                cy: Reverse(cy),
                h,
            },
            dist,
        )
    };

    let side = width.max(height).max(2);
    let cell_size = width.min(height).max(side / 16).max(2);
    let init_h = cell_size / 2;

    let mut best_pt = Point::nm(min_x, min_y);
    let mut best_dist = f64::NEG_INFINITY;
    let mut heap = BinaryHeap::new();

    let nx = (width as u64).div_ceil(cell_size as u64) as i64;
    let ny = (height as u64).div_ceil(cell_size as u64) as i64;
    for ix in 0..nx {
        let cx = min_x
            .saturating_add(ix.saturating_mul(cell_size))
            .saturating_add(init_h);
        for iy in 0..ny {
            let cy = min_y
                .saturating_add(iy.saturating_mul(cell_size))
                .saturating_add(init_h);
            let (cell, dist) = eval_cell(cx, cy, init_h, init_h);
            if dist > best_dist {
                best_dist = dist;
                best_pt = Point::nm(cx, cy);
            }
            heap.push(cell);
        }
    }
    let seed_cells = heap.len();

    const PRECISION_NM: f64 = 50_000.0;
    const MAX_DISCOVERY_POPS: usize = 4_000;
    const MAX_REFINEMENT_POPS: usize = 400;

    let mut discovery_pops = 0usize;
    let mut refinement_pops = 0usize;

    while let Some(cell) = heap.pop() {
        if best_dist > 0.0 {
            if (cell.max_dist_nm as f64) <= best_dist + PRECISION_NM {
                break;
            }
            if refinement_pops == MAX_REFINEMENT_POPS {
                break;
            }
            refinement_pops += 1;
        } else {
            if (cell.max_dist_nm as f64) <= 0.0 {
                break;
            }
            if discovery_pops == MAX_DISCOVERY_POPS {
                break;
            }
            discovery_pops += 1;
        }

        let nh = cell.h / 2;
        if nh == 0 {
            continue;
        }
        let hint_r = (best_dist.max(0.0) as i64).max(nh.saturating_mul(2));
        for &(dx, dy) in &[(-nh, -nh), (nh, -nh), (-nh, nh), (nh, nh)] {
            let (child, child_dist) = eval_cell(
                cell.cx.0.saturating_add(dx),
                cell.cy.0.saturating_add(dy),
                nh,
                hint_r,
            );
            if child_dist > best_dist {
                best_dist = child_dist;
                best_pt = Point::nm(child.cx.0, child.cy.0);
            }
            heap.push(child);
        }
    }

    let result = if best_dist > 0.0 {
        Some((best_pt, best_dist))
    } else {
        None
    };
    (result, seed_cells, discovery_pops, refinement_pops)
}
