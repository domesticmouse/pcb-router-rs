//! Property-based tests for `pcb-core` exact integer geometry (`Point`, `Rect`,
//! `Segment`, `Polygon`, `orient2d`), distance invariants, and `AabbTree` /
//! `IndexedPolygon` spatial query parity against brute-force scans.

use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_polygon_distance_nm, point_to_rect_distance_nm, point_to_segment_distance_nm,
    segment_to_segment_closest_nm, segment_to_segment_distance_nm, segments_intersect,
};
use pcb_core::geom::orient2d;
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedPolygon};
use pcb_core::{Nm, Point, Polygon, Rect, Segment};
use proptest::prelude::*;

/// Moderate coordinate range (±10 m in nm) that avoids `i64` subtraction overflow
/// while still exercising large `i64` and `i128` intermediate products.
const COORD_RANGE: std::ops::RangeInclusive<i64> = -10_000_000_000..=10_000_000_000;

/// Compact coordinate range (±2 mm in nm) that increases collision/intersection density.
const DENSE_RANGE: std::ops::RangeInclusive<i64> = -2_000_000..=2_000_000;

fn arb_point() -> impl Strategy<Value = Point> {
    (COORD_RANGE, COORD_RANGE).prop_map(|(x, y)| Point::nm(x, y))
}

fn arb_dense_point() -> impl Strategy<Value = Point> {
    (DENSE_RANGE, DENSE_RANGE).prop_map(|(x, y)| Point::nm(x, y))
}

fn arb_rect() -> impl Strategy<Value = Rect> {
    (arb_point(), arb_point()).prop_map(|(a, b)| Rect::new(a, b))
}

fn arb_dense_rect() -> impl Strategy<Value = Rect> {
    (arb_dense_point(), arb_dense_point()).prop_map(|(a, b)| Rect::new(a, b))
}

fn arb_dense_segment() -> impl Strategy<Value = Segment> {
    (arb_dense_point(), arb_dense_point()).prop_map(|(a, b)| Segment::new(a, b))
}

/// Generate a simple star-shaped polygon around a random center with `n` vertices
/// ordered strictly by angle so edges never self-intersect.
fn arb_star_polygon(min_verts: usize, max_verts: usize) -> impl Strategy<Value = Polygon> {
    (
        -500_000i64..=500_000i64,
        -500_000i64..=500_000i64,
        proptest::collection::vec(100_000i64..=1_000_000i64, min_verts..=max_verts),
    )
        .prop_map(|(cx, cy, radii)| {
            let n = radii.len();
            let vertices = radii
                .into_iter()
                .enumerate()
                .map(|(i, r)| {
                    let theta = std::f64::consts::TAU * (i as f64) / (n as f64);
                    let x = cx + (r as f64 * theta.cos()).round() as i64;
                    let y = cy + (r as f64 * theta.sin()).round() as i64;
                    Point::nm(x, y)
                })
                .collect();
            Polygon::new(vertices)
        })
}

proptest! {
    #[test]
    fn prop_point_distance_symmetry_and_bounds(a in arb_point(), b in arb_point(), c in arb_point()) {
        let d_ab_sq = a.distance_sq_i128(b);
        let d_ba_sq = b.distance_sq_i128(a);
        prop_assert_eq!(d_ab_sq, d_ba_sq);
        prop_assert!(d_ab_sq >= 0);
        prop_assert_eq!(a.distance_sq_i128(a), 0);

        let m_ab = a.manhattan_distance(b);
        let m_ba = b.manhattan_distance(a);
        prop_assert_eq!(m_ab, m_ba);
        prop_assert!(m_ab.0 >= 0);
        prop_assert!(d_ab_sq <= (m_ab.0 as i128) * (m_ab.0 as i128));

        let d_ab = a.distance_nm(b);
        let d_bc = b.distance_nm(c);
        let d_ac = a.distance_nm(c);
        let tol = 1e-6 * (1.0 + d_ab + d_bc + d_ac);
        prop_assert!(d_ac <= d_ab + d_bc + tol);
    }

    #[test]
    fn prop_orient2d_antisymmetry_cyclic_and_translation_invariance(
        a in arb_point(),
        b in arb_point(),
        c in arb_point(),
        tx in -1_000_000_000_000_000i64..=1_000_000_000_000_000i64,
        ty in -1_000_000_000_000_000i64..=1_000_000_000_000_000i64,
    ) {
        let o = orient2d(a, b, c);
        prop_assert_eq!(orient2d(b, a, c), -o);
        prop_assert_eq!(orient2d(a, c, b), -o);
        prop_assert_eq!(orient2d(b, c, a), o);
        prop_assert_eq!(orient2d(c, a, b), o);
        prop_assert_eq!(orient2d(a, a, c), 0);
        prop_assert_eq!(orient2d(a, b, a), 0);

        // Translation invariance holds exactly in i128 even past f64's 53-bit precision limit.
        let at = Point::nm(a.x.0 + tx, a.y.0 + ty);
        let bt = Point::nm(b.x.0 + tx, b.y.0 + ty);
        let ct = Point::nm(c.x.0 + tx, c.y.0 + ty);
        prop_assert_eq!(orient2d(at, bt, ct), o);
    }

    #[test]
    fn prop_rect_normalization_containment_and_intersection_symmetry(
        a in arb_point(),
        b in arb_point(),
        r2 in arb_rect(),
        p in arb_point(),
        margin in 0i64..=1_000_000_000i64,
    ) {
        let r1 = Rect::new(a, b);
        prop_assert!(r1.min.x <= r1.max.x);
        prop_assert!(r1.min.y <= r1.max.y);
        prop_assert!(r1.width() >= Nm::ZERO);
        prop_assert!(r1.height() >= Nm::ZERO);
        prop_assert!(r1.contains_point(a));
        prop_assert!(r1.contains_point(b));
        prop_assert!(r1.contains_point(r1.center()));
        prop_assert!(r1.contains_rect(r1));

        prop_assert_eq!(r1.intersects(r2), r2.intersects(r1));
        if r1.contains_rect(r2) && r2.contains_point(p) {
            prop_assert!(r1.contains_point(p));
        }

        let m = Nm(margin);
        let expanded = r1.expand(m);
        prop_assert!(expanded.contains_rect(r1));
        if let Some(inset) = r1.inset(m) {
            prop_assert!(r1.contains_rect(inset));
            prop_assert_eq!(inset.expand(m), r1);
        }
    }

    #[test]
    fn prop_segments_intersect_symmetry_and_distance_consistency(
        a in arb_dense_segment(),
        b in arb_dense_segment(),
    ) {
        let a_rev = Segment::new(a.end, a.start);
        let b_rev = Segment::new(b.end, b.start);

        let hit_ab = segments_intersect(a, b).is_some();
        let hit_ba = segments_intersect(b, a).is_some();
        prop_assert_eq!(hit_ab, hit_ba);
        prop_assert_eq!(hit_ab, segments_intersect(a_rev, b).is_some());
        prop_assert_eq!(hit_ab, segments_intersect(a, b_rev).is_some());

        let d_ab = segment_to_segment_distance_nm(a, b);
        let d_ba = segment_to_segment_distance_nm(b, a);
        let tol = 1e-6 * (1.0 + d_ab + d_ba);
        prop_assert!(d_ab >= 0.0);
        prop_assert!((d_ab - d_ba).abs() <= tol);
        prop_assert_eq!(d_ab == 0.0, hit_ab);

        let closest = segment_to_segment_closest_nm(a, b);
        prop_assert!((closest.distance_nm - d_ab).abs() <= tol);
    }

    #[test]
    fn prop_point_to_segment_symmetry_and_triangle_inequality(
        p in arb_dense_point(),
        q in arb_dense_point(),
        seg in arb_dense_segment(),
    ) {
        let seg_rev = Segment::new(seg.end, seg.start);
        let d_p = point_to_segment_distance_nm(p, seg);
        let d_p_rev = point_to_segment_distance_nm(p, seg_rev);
        let d_q = point_to_segment_distance_nm(q, seg);
        let d_pq = p.distance_nm(q);

        let tol = 1e-6 * (1.0 + d_p + d_q + d_pq);
        prop_assert!(d_p >= 0.0);
        prop_assert!((d_p - d_p_rev).abs() <= tol);
        prop_assert!(d_p <= p.distance_nm(seg.start) + tol);
        prop_assert!(d_p <= p.distance_nm(seg.end) + tol);
        prop_assert!(d_p <= d_pq + d_q + tol);
    }

    #[test]
    fn prop_polygon_from_rect_area_winding_and_containment(
        r in arb_dense_rect(),
        p in arb_dense_point(),
    ) {
        let poly = Polygon::from_rect(r);
        prop_assert_eq!(poly.bbox(), Some(r));

        let expected_twice_area = 2i128 * (r.width().0 as i128) * (r.height().0 as i128);
        prop_assert_eq!(poly.twice_signed_area_i128(), expected_twice_area);

        // Reversing vertices negates exact signed area; rotating vertices preserves it.
        let mut rev_verts = poly.vertices.clone();
        rev_verts.reverse();
        prop_assert_eq!(Polygon::new(rev_verts).twice_signed_area_i128(), -expected_twice_area);

        let mut rot_verts = poly.vertices.clone();
        rot_verts.rotate_left(1);
        prop_assert_eq!(Polygon::new(rot_verts).twice_signed_area_i128(), expected_twice_area);

        // Point containment and distance agree with Rect.
        prop_assert_eq!(poly.contains_point(p), r.contains_point(p));
        if poly.contains_point_strictly(p) {
            prop_assert!(poly.contains_point(p));
        }

        let d_poly = point_to_polygon_distance_nm(p, &poly);
        let d_rect = point_to_rect_distance_nm(p, r);
        let tol = 1e-6 * (1.0 + d_poly + d_rect);
        prop_assert!((d_poly - d_rect).abs() <= tol);
    }

    #[test]
    fn prop_indexed_polygon_matches_unindexed_polygon_containment(
        poly in arb_star_polygon(64, 96),
        probes in proptest::collection::vec(arb_dense_point(), 1..=24),
    ) {
        let indexed = IndexedPolygon::new(&poly);
        prop_assert!(indexed.is_indexed());
        let bbox = poly.bbox().expect("star polygon has >= 64 vertices");
        prop_assert_eq!(indexed.bbox(), Some(bbox));

        // Every vertex lies inside bbox, on the boundary (contained, not strictly contained).
        for &v in &poly.vertices {
            prop_assert!(bbox.contains_point(v));
            prop_assert!(poly.contains_point(v));
            prop_assert!(!poly.contains_point_strictly(v));
            prop_assert!(indexed.contains_point(v));
            prop_assert!(!indexed.contains_point_strictly(v));
        }

        for p in probes {
            if !bbox.contains_point(p) {
                prop_assert!(!poly.contains_point(p));
            }
            prop_assert_eq!(indexed.contains_point(p), poly.contains_point(p));
            prop_assert_eq!(
                indexed.contains_point_strictly(p),
                poly.contains_point_strictly(p)
            );
        }
    }

    #[test]
    fn prop_aabb_tree_query_matches_brute_force(
        rects in proptest::collection::vec(arb_dense_rect(), 0..=120),
        queries in proptest::collection::vec(arb_dense_rect(), 1..=16),
        early_stop_k in 1usize..=8usize,
    ) {
        let entries: Vec<AabbEntry> = rects
            .into_iter()
            .enumerate()
            .map(|(i, bbox)| AabbEntry {
                bbox,
                index: i as u32,
            })
            .collect();

        let tree = AabbTree::build(entries.clone());
        prop_assert_eq!(tree.is_empty(), entries.is_empty());

        for q in queries {
            let mut got = Vec::new();
            tree.query(q, |idx| got.push(idx));
            got.sort_unstable();

            let expected: Vec<u32> = entries
                .iter()
                .filter(|e| e.bbox.intersects(q))
                .map(|e| e.index)
                .collect();
            prop_assert_eq!(&got, &expected);

            // Verify query_while early termination stops after at most `early_stop_k` hits.
            let mut seen = 0usize;
            let flow = tree.query_while(q, |_| {
                seen += 1;
                if seen >= early_stop_k {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            });
            prop_assert_eq!(seen, expected.len().min(early_stop_k));
            prop_assert_eq!(flow.is_break(), expected.len() >= early_stop_k);
        }
    }
}
