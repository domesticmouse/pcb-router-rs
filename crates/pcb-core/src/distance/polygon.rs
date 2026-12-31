use std::ops::ControlFlow;

use crate::board::{Keepout, Pad, PadShape};
use crate::geom::{Point, Polygon, Rect, Segment};
use crate::solution::FilledPolygon;
use crate::spatial::{IndexedFilledPolygon, IndexedPolygon};
use crate::units::Nm;

use super::pad::{
    segment_to_pad_closest_nm, segment_to_pad_distance_nm, segment_to_pad_drill_closest_nm,
    segment_to_pad_drill_distance_nm,
};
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
        rect.expand_saturating(pad)
    } else {
        Rect {
            min: Point::nm(CLAMP_MIN_NM, CLAMP_MIN_NM),
            max: Point::nm(CLAMP_MAX_NM, CLAMP_MAX_NM),
        }
    }
}

/// Prefer driving dual-BVH edge queries from the left-hand polygon when it has no more
/// boundary edges than the right-hand polygon.
#[inline]
pub(super) fn prefer_lhs_driver(lhs_edges: usize, rhs_edges: usize) -> bool {
    lhs_edges <= rhs_edges
}

/// Strictly inset `rect` by `floor(margin_nm.max(0.0)) + 1` nm, returning `None` when
/// `margin_nm` is non-finite, exceeds [`MAX_SAFE_EXPAND_NM`], overflows, or inverts `rect`.
#[inline]
pub(super) fn inset_rect_strict_nm(rect: Rect, margin_nm: f64) -> Option<Rect> {
    if margin_nm <= MAX_SAFE_EXPAND_NM {
        let inset_nm = (margin_nm.floor() as i64).max(0).saturating_add(1);
        let min_x = rect.min.x.0.checked_add(inset_nm)?;
        let min_y = rect.min.y.0.checked_add(inset_nm)?;
        let max_x = rect.max.x.0.checked_sub(inset_nm)?;
        let max_y = rect.max.y.0.checked_sub(inset_nm)?;
        if min_x > max_x || min_y > max_y {
            None
        } else {
            Some(Rect {
                min: Point::nm(min_x, min_y),
                max: Point::nm(max_x, max_y),
            })
        }
    } else {
        None
    }
}

/// Crate-private abstraction over [`IndexedPolygon`] and [`IndexedFilledPolygon`]
/// enabling zero-cost monomorphized distance, keepout-overlap, and board-margin kernels.
pub(super) trait IndexedPolygonLike {
    fn is_valid(&self) -> bool;
    fn first_vertex(&self) -> Option<Point>;
    fn bbox(&self) -> Option<Rect>;
    fn total_edge_count(&self) -> usize;
    fn ring_count(&self) -> usize;
    fn ring(&self, ring_idx: usize) -> &IndexedPolygon<'_>;
    fn contains_point(&self, p: Point) -> bool;
    fn query_ring_edges_while(
        &self,
        rect: Rect,
        visit: impl FnMut(usize, usize, Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()>;
    fn query_edges_while(
        &self,
        rect: Rect,
        visit: impl FnMut(Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()>;
}

impl IndexedPolygonLike for IndexedPolygon<'_> {
    #[inline]
    fn is_valid(&self) -> bool {
        self.polygon().is_valid()
    }

    #[inline]
    fn first_vertex(&self) -> Option<Point> {
        self.polygon().vertices.first().copied()
    }

    #[inline]
    fn bbox(&self) -> Option<Rect> {
        IndexedPolygon::bbox(self)
    }

    #[inline]
    fn total_edge_count(&self) -> usize {
        self.polygon().vertices.len()
    }

    #[inline]
    fn ring_count(&self) -> usize {
        1
    }

    #[inline]
    fn ring(&self, ring_idx: usize) -> &IndexedPolygon<'_> {
        debug_assert_eq!(ring_idx, 0);
        self
    }

    #[inline]
    fn contains_point(&self, p: Point) -> bool {
        IndexedPolygon::contains_point(self, p)
    }

    #[inline]
    fn query_ring_edges_while(
        &self,
        rect: Rect,
        mut visit: impl FnMut(usize, usize, Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.query_edge_indices_while(rect, |idx, seg| visit(0, idx, seg))
    }

    #[inline]
    fn query_edges_while(
        &self,
        rect: Rect,
        visit: impl FnMut(Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        IndexedPolygon::query_edges_while(self, rect, visit)
    }
}

impl IndexedPolygonLike for IndexedFilledPolygon<'_> {
    #[inline]
    fn is_valid(&self) -> bool {
        self.filled_polygon().is_valid()
    }

    #[inline]
    fn first_vertex(&self) -> Option<Point> {
        self.outer().polygon().vertices.first().copied()
    }

    #[inline]
    fn bbox(&self) -> Option<Rect> {
        IndexedFilledPolygon::bbox(self)
    }

    #[inline]
    fn total_edge_count(&self) -> usize {
        IndexedFilledPolygon::total_edge_count(self)
    }

    #[inline]
    fn ring_count(&self) -> usize {
        1 + self.holes().len()
    }

    #[inline]
    fn ring(&self, ring_idx: usize) -> &IndexedPolygon<'_> {
        if ring_idx == 0 {
            self.outer()
        } else {
            &self.holes()[ring_idx - 1]
        }
    }

    #[inline]
    fn contains_point(&self, p: Point) -> bool {
        IndexedFilledPolygon::contains_point(self, p)
    }

    #[inline]
    fn query_ring_edges_while(
        &self,
        rect: Rect,
        visit: impl FnMut(usize, usize, Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.query_all_ring_edges_while(rect, visit)
    }

    #[inline]
    fn query_edges_while(
        &self,
        rect: Rect,
        visit: impl FnMut(Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.query_all_edges_while(rect, visit)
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

/// Returns an interior/boundary witness point of `pad` that lies inside `contains`, if any.
///
/// For analytic centered shapes (`Circle`, `Rect`, `Oval`, `RoundRect`), `pad.copper_center()`
/// always lies inside the pad copper. For [`PadShape::Polygons`], `pad.copper_center()` may lie
/// outside concave or offset primitives, so we test the first vertex of each component polygon
/// in world coordinates instead.
#[inline]
fn pad_containment_witness(pad: &Pad, contains: impl Fn(Point) -> bool) -> Option<Point> {
    match &pad.shape {
        PadShape::Polygons(polys) => {
            for poly in polys {
                if let Some(&v0) = poly.vertices.first() {
                    let w = pad.transform_local_point(v0);
                    if contains(w) {
                        return Some(w);
                    }
                }
            }
            None
        }
        _ => {
            let c = pad.copper_center();
            contains(c).then_some(c)
        }
    }
}

/// Filled-region edge-to-edge distance in nanometers from `pad`'s copper shape
/// to polygon `poly` (`0.0` if overlapping or touching).
///
/// Keyhole-seam safe: containment is tested via `poly.contains_point(...)` on a copper witness
/// point and perimeter distances are measured to `poly`'s edges.
pub fn pad_to_polygon_distance_nm(pad: &Pad, poly: &Polygon) -> f64 {
    if poly.vertices.is_empty() {
        return f64::INFINITY;
    }
    if pad_containment_witness(pad, |p| poly.contains_point(p)).is_some() {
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
    let center = pad.copper_center();
    if poly.vertices.is_empty() {
        return ClosestPoints {
            distance_nm: f64::INFINITY,
            point_a: center,
            point_b: center,
        };
    }
    if let Some(hit) = pad_containment_witness(pad, |p| poly.contains_point(p)) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: hit,
            point_b: hit,
        };
    }
    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: center,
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

/// Filled-region edge-to-edge distance in nanometers from `pad`'s drill barrel
/// to hole-aware [`FilledPolygon`] `fp` (`0.0` if overlapping or touching), or `None` when
/// `pad.drill` is `None`.
pub fn pad_drill_to_filled_polygon_distance_nm(pad: &Pad, fp: &FilledPolygon) -> Option<f64> {
    pad.drill?;
    if fp.outer.vertices.is_empty() {
        return Some(f64::INFINITY);
    }
    if fp.contains_point(pad.position) {
        return Some(0.0);
    }
    let mut best = f64::INFINITY;
    for edge in fp
        .outer
        .edges()
        .chain(fp.holes.iter().flat_map(Polygon::edges))
    {
        let d = segment_to_pad_drill_distance_nm(edge, pad)?;
        if d < best {
            best = d;
            if d == 0.0 {
                break;
            }
        }
    }
    Some(best)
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

/// Monomorphized keepout overlap kernel shared by [`IndexedPolygon`] and [`IndexedFilledPolygon`].
fn overlaps_keepout_impl<P: IndexedPolygonLike>(
    ipoly: &P,
    ko: &Keepout,
    min_penetration_nm: f64,
) -> Option<Point> {
    if !ipoly.is_valid() {
        return None;
    }
    if min_penetration_nm.is_infinite() && min_penetration_nm.is_sign_positive() {
        return None;
    }
    let poly_bbox = ipoly.bbox()?;
    if !poly_bbox.intersects(ko.rect) {
        return None;
    }
    let eps = min_penetration_nm.max(0.0);

    // Rectangular keepout: exact inset rectangle `{ p in rect : dist(p, d_rect) > eps }`.
    let Some(kpoly) = &ko.polygon else {
        let inner = inset_rect_strict_nm(ko.rect, eps)?;
        if !poly_bbox.intersects(inner) {
            return None;
        }
        let center = inner.center();
        if ipoly.contains_point(center) {
            return Some(center);
        }
        let mut cands: Vec<(usize, usize)> = Vec::new();
        let _ = ipoly.query_ring_edges_while(inner, |ring_idx, edge_idx, _| {
            cands.push((ring_idx, edge_idx));
            ControlFlow::Continue(())
        });
        cands.sort_unstable();
        for &(ring_idx, edge_idx) in &cands {
            let v = ipoly.ring(ring_idx).polygon().vertices[edge_idx];
            if inner.contains_point(v) {
                return Some(v);
            }
        }
        for &(ring_idx, edge_idx) in &cands {
            let edge = ipoly.ring(ring_idx).edge(edge_idx);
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

    let mut cands: Vec<(usize, usize)> = Vec::new();
    let _ = ipoly.query_ring_edges_while(ko.rect, |ring_idx, edge_idx, _| {
        cands.push((ring_idx, edge_idx));
        ControlFlow::Continue(())
    });
    cands.sort_unstable();

    // 1. Outer or hole vertices strictly inside the eroded keepout interior.
    for &(ring_idx, edge_idx) in &cands {
        let v = ipoly.ring(ring_idx).polygon().vertices[edge_idx];
        if ko.rect.contains_point(v)
            && kpoly.contains_point(v)
            && point_to_polygon_boundary_distance_nm(v, kpoly) > eps
        {
            return Some(v);
        }
    }

    // 2. Crossing chord midpoints of outer or hole edges entering the keepout.
    let mut ts = Vec::new();
    for &(ring_idx, edge_idx) in &cands {
        let edge = ipoly.ring(ring_idx).edge(edge_idx);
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

fn point_to_indexed_closest_within_impl<P: IndexedPolygonLike>(
    p: Point,
    ipoly: &P,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if max_dist_nm.is_nan() || max_dist_nm < 0.0 {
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
    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let _ = ipoly.query_ring_edges_while(q, |ring_idx, edge_idx, edge| {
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

fn segment_to_indexed_closest_within_impl<P: IndexedPolygonLike>(
    seg: Segment,
    ipoly: &P,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if max_dist_nm.is_nan() || max_dist_nm < 0.0 {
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
    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let _ = ipoly.query_ring_edges_while(q, |ring_idx, edge_idx, edge| {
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

fn pad_to_indexed_closest_within_impl<P: IndexedPolygonLike>(
    pad: &Pad,
    ipoly: &P,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if max_dist_nm.is_nan() || max_dist_nm < 0.0 {
        return None;
    }
    let poly_bbox = ipoly.bbox()?;
    let q = expand_rect_by_nm(pad.bbox(), max_dist_nm);
    if !poly_bbox.intersects(q) {
        return None;
    }
    if let Some(hit) = pad_containment_witness(pad, |p| ipoly.contains_point(p)) {
        return Some(ClosestPoints {
            distance_nm: 0.0,
            point_a: hit,
            point_b: hit,
        });
    }
    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let _ = ipoly.query_ring_edges_while(q, |ring_idx, edge_idx, edge| {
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

fn indexed_to_indexed_closest_within_impl<A: IndexedPolygonLike, B: IndexedPolygonLike>(
    a: &A,
    b: &B,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    let (Some(a0), Some(b0)) = (a.first_vertex(), b.first_vertex()) else {
        return None;
    };
    if max_dist_nm.is_nan() || max_dist_nm < 0.0 {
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
    let a_drives = prefer_lhs_driver(a.total_edge_count(), b.total_edge_count());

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
        let _ = a.query_ring_edges_while(overlap, |ra, ia, ea| {
            let q = expand_rect_by_nm(ea.bbox(), max_dist_nm);
            b.query_ring_edges_while(q, |rb, ib, eb| consider(ra, ia, ea, rb, ib, eb))
        });
    } else {
        let _ = b.query_ring_edges_while(overlap, |rb, ib, eb| {
            let q = expand_rect_by_nm(eb.bbox(), max_dist_nm);
            a.query_ring_edges_while(q, |ra, ia, ea| consider(ra, ia, ea, rb, ib, eb))
        });
    }

    best.map(|(cp, _, _, _, _)| cp)
}

fn indexed_within_distance_impl<A: IndexedPolygonLike, B: IndexedPolygonLike>(
    a: &A,
    b: &B,
    max_dist_nm: f64,
) -> bool {
    let (Some(a0), Some(b0)) = (a.first_vertex(), b.first_vertex()) else {
        return false;
    };
    if max_dist_nm.is_nan() || max_dist_nm < 0.0 {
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
    if prefer_lhs_driver(a.total_edge_count(), b.total_edge_count()) {
        a.query_edges_while(overlap, |es| {
            let q = expand_rect_by_nm(es.bbox(), max_dist_nm);
            b.query_edges_while(q, |el| {
                if segment_to_segment_distance_nm(es, el) <= max_dist_nm {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
        })
        .is_break()
    } else {
        b.query_edges_while(overlap, |es| {
            let q = expand_rect_by_nm(es.bbox(), max_dist_nm);
            a.query_edges_while(q, |el| {
                if segment_to_segment_distance_nm(es, el) <= max_dist_nm {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
        })
        .is_break()
    }
}

/// BVH-accelerated [`polygon_overlaps_keepout_nm`] operating on an [`IndexedPolygon`].
///
/// Sorts candidate BVH edge indices in ascending order before testing vertices and
/// crossing chord midpoints so the returned witness `Point` is bit-for-bit identical
/// to [`polygon_overlaps_keepout_nm`] while avoiding any `O(V)` fallback rescan.
#[inline]
pub fn indexed_polygon_overlaps_keepout_nm(
    ipoly: &IndexedPolygon<'_>,
    ko: &Keepout,
    min_penetration_nm: f64,
) -> Option<Point> {
    overlaps_keepout_impl(ipoly, ko, min_penetration_nm)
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
        if cand
            .distance_nm
            .total_cmp(&best.0.distance_nm)
            .then_with(|| idx.cmp(&best.1))
            .is_lt()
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
#[inline]
pub fn point_to_indexed_polygon_closest_within_nm(
    p: Point,
    ipoly: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    point_to_indexed_closest_within_impl(p, ipoly, max_dist_nm)
}

/// Closest points between segment `seg` (`point_a`) and filled [`IndexedPolygon`] `ipoly`
/// (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
///
/// Uses deterministic lowest-edge-index tie-breaking for bit-for-bit parity with
/// [`segment_to_polygon_closest_nm`].
#[inline]
pub fn segment_to_indexed_polygon_closest_within_nm(
    seg: Segment,
    ipoly: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    segment_to_indexed_closest_within_impl(seg, ipoly, max_dist_nm)
}

/// Closest points between `pad`'s copper boundary (`point_a`) and filled [`IndexedPolygon`]
/// `ipoly` (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
///
/// Uses deterministic lowest-edge-index tie-breaking for bit-for-bit parity with
/// [`pad_to_polygon_closest_nm`].
#[inline]
pub fn pad_to_indexed_polygon_closest_within_nm(
    pad: &Pad,
    ipoly: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    pad_to_indexed_closest_within_impl(pad, ipoly, max_dist_nm)
}

/// Closest points between filled [`IndexedPolygon`] `a` (`point_a`) and `b` (`point_b`),
/// returning `Some` iff their filled-region distance is `<= max_dist_nm`.
///
/// Uses dual-BVH overlap-window pruning (smaller polygon driving larger) and deterministic
/// lexicographical `(edge_a_idx, edge_b_idx)` tie-breaking for bit-for-bit parity with
/// [`polygon_to_polygon_closest_nm`].
#[inline]
pub fn indexed_polygon_to_indexed_polygon_closest_within_nm(
    a: &IndexedPolygon<'_>,
    b: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    indexed_to_indexed_closest_within_impl(a, b, max_dist_nm)
}

/// Returns `true` iff filled [`IndexedPolygon`]s `a` and `b` lie within `max_dist_nm`
/// (filled-region distance `<= max_dist_nm`), breaking immediately on the first contact.
///
/// Keyhole-seam safe via [`IndexedPolygon::contains_point`] plus dual-BVH edge proximity.
#[inline]
pub fn indexed_polygons_within_distance_nm(
    a: &IndexedPolygon<'_>,
    b: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> bool {
    indexed_within_distance_impl(a, b, max_dist_nm)
}

// ---------------------------------------------------------------------------
// IndexedFilledPolygon (Hole-Aware) Queries
// ---------------------------------------------------------------------------

/// Hole-aware [`indexed_polygon_overlaps_keepout_nm`] operating on an [`IndexedFilledPolygon`]
/// (`outer \ union(holes)`).
///
/// Delegates directly to [`indexed_polygon_overlaps_keepout_nm`] when `fp.holes()` is empty
/// (preserving legacy **Keyhole Seam** behavior).
#[inline]
pub fn indexed_filled_polygon_overlaps_keepout_nm(
    fp: &IndexedFilledPolygon<'_>,
    ko: &Keepout,
    min_penetration_nm: f64,
) -> Option<Point> {
    if fp.holes().is_empty() {
        overlaps_keepout_impl(fp.outer(), ko, min_penetration_nm)
    } else {
        overlaps_keepout_impl(fp, ko, min_penetration_nm)
    }
}

/// Hole-aware closest points between point `p` (`point_a`) and [`IndexedFilledPolygon`] `fp`
/// (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
#[inline]
pub fn point_to_indexed_filled_polygon_closest_within_nm(
    p: Point,
    fp: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if fp.holes().is_empty() {
        point_to_indexed_closest_within_impl(p, fp.outer(), max_dist_nm)
    } else {
        point_to_indexed_closest_within_impl(p, fp, max_dist_nm)
    }
}

/// Hole-aware closest points between segment `seg` (`point_a`) and [`IndexedFilledPolygon`] `fp`
/// (`point_b`), returning `Some` iff the filled-region distance is `<= max_dist_nm`.
#[inline]
pub fn segment_to_indexed_filled_polygon_closest_within_nm(
    seg: Segment,
    fp: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if fp.holes().is_empty() {
        segment_to_indexed_closest_within_impl(seg, fp.outer(), max_dist_nm)
    } else {
        segment_to_indexed_closest_within_impl(seg, fp, max_dist_nm)
    }
}

/// Hole-aware closest points between `pad`'s copper boundary (`point_a`) and
/// [`IndexedFilledPolygon`] `fp` (`point_b`), returning `Some` iff the filled-region
/// distance is `<= max_dist_nm`.
#[inline]
pub fn pad_to_indexed_filled_polygon_closest_within_nm(
    pad: &Pad,
    fp: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if fp.holes().is_empty() {
        pad_to_indexed_closest_within_impl(pad, fp.outer(), max_dist_nm)
    } else {
        pad_to_indexed_closest_within_impl(pad, fp, max_dist_nm)
    }
}

fn pad_drill_to_indexed_closest_within_impl<P: IndexedPolygonLike>(
    pad: &Pad,
    ipoly: &P,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if max_dist_nm.is_nan() || max_dist_nm < 0.0 {
        return None;
    }
    let drill_bb = pad.drill_bbox()?;
    let poly_bbox = ipoly.bbox()?;
    let q = expand_rect_by_nm(drill_bb, max_dist_nm);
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
    let mut best: Option<(ClosestPoints, usize, usize)> = None;
    let _ = ipoly.query_ring_edges_while(q, |ring_idx, edge_idx, edge| {
        if let Some(cand) = segment_to_pad_drill_closest_nm(edge, pad)
            && cand.distance_nm <= max_dist_nm
        {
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

/// Closest points between `pad`'s drill barrel boundary (`point_a`) and [`IndexedPolygon`] `ipoly`
/// (`point_b`), returning `Some` iff `pad.drill` is `Some` and the filled-region distance is
/// `<= max_dist_nm`.
#[inline]
pub fn pad_drill_to_indexed_polygon_closest_within_nm(
    pad: &Pad,
    ipoly: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    pad_drill_to_indexed_closest_within_impl(pad, ipoly, max_dist_nm)
}

/// Hole-aware closest points between `pad`'s drill barrel boundary (`point_a`) and
/// [`IndexedFilledPolygon`] `fp` (`point_b`), returning `Some` iff `pad.drill` is `Some` and the
/// filled-region distance is `<= max_dist_nm`.
#[inline]
pub fn pad_drill_to_indexed_filled_polygon_closest_within_nm(
    pad: &Pad,
    fp: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if fp.holes().is_empty() {
        pad_drill_to_indexed_closest_within_impl(pad, fp.outer(), max_dist_nm)
    } else {
        pad_drill_to_indexed_closest_within_impl(pad, fp, max_dist_nm)
    }
}

/// Hole-aware closest points between two [`IndexedFilledPolygon`]s `a` (`point_a`) and `b`
/// (`point_b`), returning `Some` iff their filled-region distance is `<= max_dist_nm`.
#[inline]
pub fn indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm(
    a: &IndexedFilledPolygon<'_>,
    b: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if a.holes().is_empty() && b.holes().is_empty() {
        indexed_to_indexed_closest_within_impl(a.outer(), b.outer(), max_dist_nm)
    } else {
        indexed_to_indexed_closest_within_impl(a, b, max_dist_nm)
    }
}

/// Hole-aware closest points between an [`IndexedFilledPolygon`] `a` (`point_a`) and a solid
/// [`IndexedPolygon`] `b` (`point_b`), returning `Some` iff their filled-region distance is
/// `<= max_dist_nm`.
#[inline]
pub fn indexed_filled_polygon_to_indexed_polygon_closest_within_nm(
    a: &IndexedFilledPolygon<'_>,
    b: &IndexedPolygon<'_>,
    max_dist_nm: f64,
) -> Option<ClosestPoints> {
    if a.holes().is_empty() {
        indexed_to_indexed_closest_within_impl(a.outer(), b, max_dist_nm)
    } else {
        indexed_to_indexed_closest_within_impl(a, b, max_dist_nm)
    }
}

/// Hole-aware proximity predicate returning `true` iff [`IndexedFilledPolygon`]s `a` and `b`
/// lie within `max_dist_nm` (filled-region distance `<= max_dist_nm`).
#[inline]
pub fn indexed_filled_polygons_within_distance_nm(
    a: &IndexedFilledPolygon<'_>,
    b: &IndexedFilledPolygon<'_>,
    max_dist_nm: f64,
) -> bool {
    if a.holes().is_empty() && b.holes().is_empty() {
        indexed_within_distance_impl(a.outer(), b.outer(), max_dist_nm)
    } else {
        indexed_within_distance_impl(a, b, max_dist_nm)
    }
}

/// Returns `true` iff hole-aware [`IndexedFilledPolygon`] `fp` overlaps or lies within
/// `max_dist_nm` of solid polygon `poly`.
#[inline]
pub fn indexed_filled_polygon_within_polygon_nm(
    fp: &IndexedFilledPolygon<'_>,
    poly: &Polygon,
    max_dist_nm: f64,
) -> bool {
    let ipoly = IndexedPolygon::unindexed(poly);
    if fp.holes().is_empty() {
        indexed_within_distance_impl(fp.outer(), &ipoly, max_dist_nm)
    } else {
        indexed_within_distance_impl(fp, &ipoly, max_dist_nm)
    }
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

    #[test]
    fn keepout_overlap_guards_infinite_and_huge_penetration_margins() {
        let poly = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let fp = FilledPolygon::new(
            poly.clone(),
            vec![Polygon::from_rect(Rect::from_mm(1.0, 1.0, 2.0, 2.0))],
        );
        let ipoly = IndexedPolygon::new(&poly);
        let ifp = IndexedFilledPolygon::new(&fp);

        let rect_ko = Keepout {
            name: String::new(),
            rect: Rect::from_mm(3.0, 3.0, 7.0, 7.0),
            polygon: None,
            layers: crate::board::LayerSet::All,
            restrictions: crate::board::KeepoutRestrictions::ALL,
        };
        let poly_ko = Keepout {
            name: String::new(),
            rect: Rect::from_mm(3.0, 3.0, 7.0, 7.0),
            polygon: Some(Polygon::from_rect(Rect::from_mm(3.0, 3.0, 7.0, 7.0))),
            layers: crate::board::LayerSet::All,
            restrictions: crate::board::KeepoutRestrictions::ALL,
        };

        for bad in [f64::INFINITY, MAX_SAFE_EXPAND_NM * 2.0] {
            assert_eq!(
                indexed_polygon_overlaps_keepout_nm(&ipoly, &rect_ko, bad),
                None
            );
            assert_eq!(
                indexed_filled_polygon_overlaps_keepout_nm(&ifp, &rect_ko, bad),
                None
            );
            assert_eq!(
                indexed_polygon_overlaps_keepout_nm(&ipoly, &poly_ko, bad),
                None
            );
            assert_eq!(
                indexed_filled_polygon_overlaps_keepout_nm(&ifp, &poly_ko, bad),
                None
            );
        }
    }

    #[test]
    fn inset_rect_strict_nm_checks_axis_collapse_and_inversion() {
        // Exact X collapse (min_x == max_x) is still valid; 1 nm further inverts X only -> None.
        let wide = Rect::new(Point::nm(0, 0), Point::nm(10, 20));
        assert_eq!(
            inset_rect_strict_nm(wide, 4.0),
            Some(Rect::new(Point::nm(5, 5), Point::nm(5, 15)))
        );
        assert_eq!(inset_rect_strict_nm(wide, 5.0), None);

        // Exact Y collapse (min_y == max_y) is still valid; 1 nm further inverts Y only -> None.
        let tall = Rect::new(Point::nm(0, 0), Point::nm(20, 10));
        assert_eq!(
            inset_rect_strict_nm(tall, 4.0),
            Some(Rect::new(Point::nm(5, 5), Point::nm(15, 5)))
        );
        assert_eq!(inset_rect_strict_nm(tall, 5.0), None);

        // Overflowing min_x + inset_nm returns None cleanly.
        let near_max = Rect::new(Point::nm(i64::MAX - 2, 0), Point::nm(i64::MAX, 10));
        assert_eq!(inset_rect_strict_nm(near_max, 5.0), None);
    }

    #[test]
    fn indexed_polygon_like_trait_methods_and_driver_heuristic() {
        assert!(prefer_lhs_driver(4, 10));
        assert!(prefer_lhs_driver(4, 4));
        assert!(!prefer_lhs_driver(10, 4));

        // Degenerate (< 3 vertices) polygon inside keepout must return None via is_valid() == false.
        let rect_ko = Keepout {
            name: String::new(),
            rect: Rect::from_mm(0.0, 0.0, 10.0, 10.0),
            polygon: None,
            layers: crate::board::LayerSet::All,
            restrictions: crate::board::KeepoutRestrictions::ALL,
        };
        let degen_outer = Polygon::new(vec![Point::mm(2.0, 2.0), Point::mm(8.0, 8.0)]);
        let ipoly_degen = IndexedPolygon::new(&degen_outer);
        assert!(!IndexedPolygonLike::is_valid(&ipoly_degen));
        assert_eq!(
            indexed_polygon_overlaps_keepout_nm(&ipoly_degen, &rect_ko, 0.0),
            None
        );

        let hole_a = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 3.0, 3.0));
        let hole_b = Polygon::from_rect(Rect::from_mm(6.0, 6.0, 7.0, 7.0));
        let degen_fp = FilledPolygon::new(degen_outer, vec![hole_a.clone()]);
        let ifp_degen = IndexedFilledPolygon::new(&degen_fp);
        assert!(!IndexedPolygonLike::is_valid(&ifp_degen));
        assert_eq!(
            indexed_filled_polygon_overlaps_keepout_nm(&ifp_degen, &rect_ko, 0.0),
            None
        );

        // Valid polygons report exact edge and ring counts.
        let outer = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let ipoly = IndexedPolygon::new(&outer);
        assert!(IndexedPolygonLike::is_valid(&ipoly));
        assert_eq!(IndexedPolygonLike::total_edge_count(&ipoly), 4);
        assert_eq!(IndexedPolygonLike::ring_count(&ipoly), 1);

        let fp_one_hole = FilledPolygon::new(outer.clone(), vec![hole_a.clone()]);
        let ifp_one = IndexedFilledPolygon::new(&fp_one_hole);
        assert_eq!(IndexedPolygonLike::total_edge_count(&ifp_one), 8);
        assert_eq!(IndexedPolygonLike::ring_count(&ifp_one), 2);

        let fp_two_holes = FilledPolygon::new(outer, vec![hole_a, hole_b]);
        let ifp_two = IndexedFilledPolygon::new(&fp_two_holes);
        assert!(IndexedPolygonLike::is_valid(&ifp_two));
        assert_eq!(IndexedPolygonLike::total_edge_count(&ifp_two), 12);
        assert_eq!(IndexedPolygonLike::ring_count(&ifp_two), 3);
    }
}
