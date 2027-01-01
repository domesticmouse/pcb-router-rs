//! Analytic shape polygonization and safe coordinate bounds for integer polygon engines.
//!
//! Provides zero-dependency discretization of circles, capsules, rounded rectangles, ovals,
//! analytic pads, and polygon winding normalization into `Vec<Point>`, parameterized by
//! [`PolygonizeMode`] to support both:
//! - outward-conservative half-step circumscribed halos (`pcb-pour`, 32 sides), and
//! - tangent-aligned exact-radius contours (`pcb-drc` copper sliver detection, 16 sides).

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use crate::board::{Pad, PadShape};
use crate::geom::{Point, Polygon};
use crate::units::ceil_half_i64;

/// Inclusive minimum safe coordinate for 64-bit integer polygon engines (`-2^62 nm`).
pub const MIN_SAFE_COORD_NM: i64 = -(1_i64 << 62);

/// Inclusive maximum safe coordinate for 64-bit integer polygon engines (`2^62 - 1 nm`).
pub const MAX_SAFE_COORD_NM: i64 = (1_i64 << 62) - 1;

/// Default polygon side count for outward-conservative circumscribed halos (`pcb-pour`).
///
/// With 32 sides (`1 / cos(π/32) ≈ 1.00484`), chord midpoints stay strictly outside
/// the exact Euclidean clearance circle with `< 0.5%` radial over-approximation.
pub const CIRCUMSCRIBED_CIRCLE_SIDES: usize = 32;

/// Default curve segment count for exact-radius tangent-aligned sliver contours (`pcb-drc`),
/// matching KiCad 10's `ARC_LOW_DEF` (`22.5°` per step).
pub const SLIVER_ARC_SEGMENTS: usize = 16;

/// Extra integer rounding safety margin (in nanometers) added to circumscribed radii
/// so rounding each vertex to `i64` (`<= sqrt(2)/2 ≈ 0.71 nm` radial shift) never
/// undercuts exact Euclidean clearance.
pub const CIRCUMSCRIBED_ROUNDING_MARGIN_NM: i64 = 16;

/// Discretization mode controlling vertex placement and radial conservatism.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PolygonizeMode {
    /// Outward-conservative half-step circumscribed polygonization (`pcb-pour` halos).
    ///
    /// Vertices are placed at half-step angles `(k + 0.5) * step` at radius
    /// [`circumscribed_radius`], guaranteeing every chord stays at Euclidean distance
    /// `>= radius` from the source feature.
    Circumscribed {
        /// Number of polygon sides for a full circle (clamped to at least 4).
        sides: usize,
    },
    /// Exact-radius tangent-aligned polygonization (`pcb-drc` sliver contours).
    ///
    /// Vertices are placed at exact tangent angles `k * step` (inclusive of arc endpoints)
    /// at the exact Euclidean radius.
    ExactTangent {
        /// Number of arc segments for a full circle (clamped to at least 4).
        sides: usize,
    },
}

impl PolygonizeMode {
    /// Canonical `pcb-pour` 32-sided half-step circumscribed halo mode.
    pub const POUR_HALO: Self = Self::Circumscribed {
        sides: CIRCUMSCRIBED_CIRCLE_SIDES,
    };

    /// Canonical `pcb-drc` 16-sided tangent-aligned exact-radius sliver mode.
    pub const DRC_SLIVER: Self = Self::ExactTangent {
        sides: SLIVER_ARC_SEGMENTS,
    };
}

/// Returns `true` when `coord` lies within `[MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM]`.
#[inline]
pub const fn is_safe_coord(coord: i64) -> bool {
    coord >= MIN_SAFE_COORD_NM && coord <= MAX_SAFE_COORD_NM
}

/// Returns `true` when both coordinates of `p` lie within `[MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM]`.
#[inline]
pub const fn point_in_safe_range(p: Point) -> bool {
    is_safe_coord(p.x.0) && is_safe_coord(p.y.0)
}

/// Returns `true` when every vertex of `contour` lies within `[MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM]`.
#[inline]
pub fn contour_in_safe_range(contour: &[Point]) -> bool {
    contour.iter().copied().all(point_in_safe_range)
}

/// Outward-conservative circumscribed vertex radius for an exact Euclidean radius `radius_nm`
/// approximated by a regular `sides`-gon (`sides >= 4`).
///
/// Guarantees that every point on every chord of the rounded integer polygon lies at
/// Euclidean distance `>= radius_nm` from the center.
pub fn circumscribed_radius(radius_nm: i64, sides: usize) -> i64 {
    if radius_nm <= 0 {
        return 0;
    }
    let half_step = PI / (sides.max(4) as f64);
    let r_circ = (radius_nm as f64 / half_step.cos()).ceil() as i64;
    r_circ.saturating_add(CIRCUMSCRIBED_ROUNDING_MARGIN_NM)
}

#[inline]
fn push_dedup_point(pts: &mut Vec<Point>, pt: Point) {
    if pts.last().copied() != Some(pt) {
        pts.push(pt);
    }
}

fn finalize_contour(mut pts: Vec<Point>) -> Option<Vec<Point>> {
    if let Some(&first) = pts.first() {
        while pts.last() == Some(&first) {
            pts.pop();
        }
    }
    if pts.len() < 3 || !contour_in_safe_range(&pts) {
        return None;
    }
    Some(pts)
}

#[inline]
fn half_dim_plus_clearance(dim: i64, clearance_nm: i64, mode: PolygonizeMode) -> f64 {
    let c = clearance_nm.max(0);
    match mode {
        PolygonizeMode::Circumscribed { .. } => ceil_half_i64(dim).saturating_add(c) as f64,
        PolygonizeMode::ExactTangent { .. } => {
            if dim <= 0 {
                0.0
            } else {
                (dim as f64) * 0.5 + (c as f64)
            }
        }
    }
}

/// Discretize a circle centered at `center` with radius `radius_nm` into a CCW contour.
///
/// Returns `None` when `radius_nm` is non-finite or non-positive, when fewer than 3 distinct
/// vertices are produced, or when any vertex falls outside `[MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM]`.
pub fn polygonize_circle(
    center: Point,
    radius_nm: f64,
    mode: PolygonizeMode,
) -> Option<Vec<Point>> {
    if !radius_nm.is_finite() || radius_nm <= 0.0 {
        return None;
    }
    let (sides, r_v, half_step_offset) = match mode {
        PolygonizeMode::Circumscribed { sides } => {
            let n = sides.max(4);
            let r_i64 = radius_nm.ceil() as i64;
            (n, circumscribed_radius(r_i64, n) as f64, 0.5)
        }
        PolygonizeMode::ExactTangent { sides } => (sides.max(4), radius_nm, 0.0),
    };
    let step = TAU / (sides as f64);
    let mut pts = Vec::with_capacity(sides);
    for k in 0..sides {
        let angle = (k as f64 + half_step_offset) * step;
        let x = center
            .x
            .0
            .saturating_add((r_v * angle.cos()).round() as i64);
        let y = center
            .y
            .0
            .saturating_add((r_v * angle.sin()).round() as i64);
        push_dedup_point(&mut pts, Point::nm(x, y));
    }
    finalize_contour(pts)
}

/// Discretize a capsule around line segment `a -> b` with radius `radius_nm` into a CCW contour.
///
/// When `a == b`, delegates to [`polygonize_circle`]. Returns `None` when `radius_nm` is
/// non-finite or non-positive, when fewer than 3 distinct vertices are produced, or when any
/// vertex falls outside `[MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM]`.
pub fn polygonize_capsule(
    a: Point,
    b: Point,
    radius_nm: f64,
    mode: PolygonizeMode,
) -> Option<Vec<Point>> {
    if !radius_nm.is_finite() || radius_nm <= 0.0 {
        return None;
    }
    let dx = (b.x.0 as f64) - (a.x.0 as f64);
    let dy = (b.y.0 as f64) - (a.y.0 as f64);
    let len = dx.hypot(dy);
    if len == 0.0 {
        return polygonize_circle(a, radius_nm, mode);
    }
    let ux = dx / len;
    let uy = dy / len;
    let nx = -uy;
    let ny = ux;

    match mode {
        PolygonizeMode::Circumscribed { sides } => {
            let half_n = sides.max(4) / 2;
            let eff_n = half_n * 2;
            let step = TAU / (eff_n as f64);
            let r_v = circumscribed_radius(radius_nm.ceil() as i64, eff_n) as f64;
            let mut pts = Vec::with_capacity(eff_n);
            for (center, base_angle) in [(b, -FRAC_PI_2), (a, FRAC_PI_2)] {
                for k in 0..half_n {
                    let alpha = base_angle + (k as f64 + 0.5) * step;
                    let ca = alpha.cos();
                    let sa = alpha.sin();
                    let ox = r_v * (ca * ux + sa * nx);
                    let oy = r_v * (ca * uy + sa * ny);
                    push_dedup_point(
                        &mut pts,
                        Point::nm(
                            center.x.0.saturating_add(ox.round() as i64),
                            center.y.0.saturating_add(oy.round() as i64),
                        ),
                    );
                }
            }
            finalize_contour(pts)
        }
        PolygonizeMode::ExactTangent { sides } => {
            let n = sides.max(4);
            let half_n = n / 2;
            let step = PI / (half_n as f64);
            let mut pts = Vec::with_capacity(n + 2);
            for (center, base_angle) in [(b, -FRAC_PI_2), (a, FRAC_PI_2)] {
                for k in 0..=half_n {
                    let alpha = base_angle + (k as f64) * step;
                    let ca = alpha.cos();
                    let sa = alpha.sin();
                    let ox = radius_nm * (ca * ux + sa * nx);
                    let oy = radius_nm * (ca * uy + sa * ny);
                    push_dedup_point(
                        &mut pts,
                        Point::nm(
                            center.x.0.saturating_add(ox.round() as i64),
                            center.y.0.saturating_add(oy.round() as i64),
                        ),
                    );
                }
            }
            finalize_contour(pts)
        }
    }
}

/// Discretize a rotated rectangle or rounded rectangle centered at `center` with dimensions
/// `width x height`, `corner_radius`, and outward inflation `clearance_nm` into a CCW contour.
///
/// Returns `None` when dimensions are non-positive (unless inflated by positive `clearance_nm`
/// in [`PolygonizeMode::Circumscribed`]), when fewer than 3 distinct vertices are produced, or
/// when any vertex falls outside `[MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM]`.
pub fn polygonize_round_rect(
    center: Point,
    rotation_rad: f64,
    width: i64,
    height: i64,
    corner_radius: i64,
    clearance_nm: i64,
    mode: PolygonizeMode,
) -> Option<Vec<Point>> {
    let c = clearance_nm.max(0);
    if matches!(mode, PolygonizeMode::ExactTangent { .. }) && (width <= 0 || height <= 0) {
        return None;
    }

    let cos_r = rotation_rad.cos();
    let sin_r = rotation_rad.sin();
    let to_world = |lx: f64, ly: f64| -> Point {
        let wx = lx * cos_r - ly * sin_r;
        let wy = lx * sin_r + ly * cos_r;
        Point::nm(
            center.x.0.saturating_add(wx.round() as i64),
            center.y.0.saturating_add(wy.round() as i64),
        )
    };

    let hw = (width.max(0) as f64) * 0.5;
    let hh = (height.max(0) as f64) * 0.5;
    let rc = (corner_radius as f64).clamp(0.0, hw.min(hh));
    let total_r = rc + (c as f64);

    if total_r <= 0.0 {
        if width <= 0 || height <= 0 {
            return None;
        }
        let m = match mode {
            PolygonizeMode::Circumscribed { .. } => CIRCUMSCRIBED_ROUNDING_MARGIN_NM as f64,
            PolygonizeMode::ExactTangent { .. } => 0.0,
        };
        let mut pts = Vec::with_capacity(4);
        for (lx, ly) in [
            (hw + m, -hh - m),
            (hw + m, hh + m),
            (-hw - m, hh + m),
            (-hw - m, -hh - m),
        ] {
            push_dedup_point(&mut pts, to_world(lx, ly));
        }
        return finalize_contour(pts);
    }

    let core_hx = (hw - rc).max(0.0);
    let core_hy = (hh - rc).max(0.0);
    let corners = [
        (core_hx, core_hy, 0.0),
        (-core_hx, core_hy, FRAC_PI_2),
        (-core_hx, -core_hy, PI),
        (core_hx, -core_hy, 1.5 * PI),
    ];

    match mode {
        PolygonizeMode::Circumscribed { sides } => {
            let quarter_n = (sides.max(4) / 4).max(1);
            let eff_n = quarter_n * 4;
            let step = TAU / (eff_n as f64);
            let r_v = circumscribed_radius(total_r.ceil() as i64, eff_n) as f64;
            let mut pts = Vec::with_capacity(eff_n);
            for (cx, cy, base_angle) in corners {
                for k in 0..quarter_n {
                    let alpha = base_angle + (k as f64 + 0.5) * step;
                    let lx = cx + r_v * alpha.cos();
                    let ly = cy + r_v * alpha.sin();
                    push_dedup_point(&mut pts, to_world(lx, ly));
                }
            }
            finalize_contour(pts)
        }
        PolygonizeMode::ExactTangent { sides } => {
            let n = sides.max(4);
            let quarter_n = (n / 4).max(1);
            let step = FRAC_PI_2 / (quarter_n as f64);
            let mut pts = Vec::with_capacity(n + 4);
            for (cx, cy, base_angle) in corners {
                for k in 0..=quarter_n {
                    let alpha = base_angle + (k as f64) * step;
                    let lx = cx + total_r * alpha.cos();
                    let ly = cy + total_r * alpha.sin();
                    push_dedup_point(&mut pts, to_world(lx, ly));
                }
            }
            finalize_contour(pts)
        }
    }
}

/// Discretize a rotated stadium/oval centered at `center` with dimensions `width x height`
/// and outward inflation `clearance_nm` into a CCW contour.
pub fn polygonize_oval(
    center: Point,
    rotation_rad: f64,
    width: i64,
    height: i64,
    clearance_nm: i64,
    mode: PolygonizeMode,
) -> Option<Vec<Point>> {
    if matches!(mode, PolygonizeMode::ExactTangent { .. }) && (width <= 0 || height <= 0) {
        return None;
    }
    let w = width.max(0);
    let h = height.max(0);
    let cos_r = rotation_rad.cos();
    let sin_r = rotation_rad.sin();
    let (half_span_x, half_span_y, minor) = match w.cmp(&h) {
        Ordering::Equal => {
            let r = half_dim_plus_clearance(w, clearance_nm, mode);
            return polygonize_circle(center, r, mode);
        }
        Ordering::Greater => (((w as f64) - (h as f64)) * 0.5, 0.0, h),
        Ordering::Less => (0.0, ((h as f64) - (w as f64)) * 0.5, w),
    };
    let rx = half_span_x * cos_r - half_span_y * sin_r;
    let ry = half_span_x * sin_r + half_span_y * cos_r;
    let a = Point::nm(
        center.x.0.saturating_sub(rx.round() as i64),
        center.y.0.saturating_sub(ry.round() as i64),
    );
    let b = Point::nm(
        center.x.0.saturating_add(rx.round() as i64),
        center.y.0.saturating_add(ry.round() as i64),
    );
    let r = half_dim_plus_clearance(minor, clearance_nm, mode);
    polygonize_capsule(a, b, r, mode)
}

/// Discretize an analytic [`Pad`] shape (`Circle`, `Rect`, `RoundRect`, `Oval`) centered on
/// [`Pad::copper_center`] and inflated by `clearance_nm`.
///
/// Returns `None` for [`PadShape::Polygons`] (which must be handled via polygon union/offset)
/// or when the resulting contour is degenerate or outside safe coordinate bounds.
pub fn polygonize_analytic_pad(
    pad: &Pad,
    clearance_nm: i64,
    mode: PolygonizeMode,
) -> Option<Vec<Point>> {
    let c = clearance_nm.max(0);
    let center = pad.copper_center();
    match &pad.shape {
        PadShape::Circle { diameter } => {
            let r = half_dim_plus_clearance(diameter.0, c, mode);
            polygonize_circle(center, r, mode)
        }
        PadShape::Rect { width, height } => {
            polygonize_round_rect(center, pad.rotation_rad(), width.0, height.0, 0, c, mode)
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => polygonize_round_rect(
            center,
            pad.rotation_rad(),
            width.0,
            height.0,
            corner_radius.0,
            c,
            mode,
        ),
        PadShape::Oval { width, height } => {
            polygonize_oval(center, pad.rotation_rad(), width.0, height.0, c, mode)
        }
        PadShape::Polygons(_) => None,
    }
}

/// Normalize a [`Polygon`]'s vertex winding to CCW (`want_ccw == true`) or CW (`want_ccw == false`),
/// returning `None` for degenerate (`< 3` vertices or zero area) polygons or coordinates outside
/// `[MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM]`.
pub fn normalize_polygon_winding(poly: &Polygon, want_ccw: bool) -> Option<Vec<Point>> {
    let is_ccw = match poly.twice_signed_area_i128().cmp(&0) {
        Ordering::Greater => true,
        Ordering::Less => false,
        Ordering::Equal => return None,
    };
    let pts: Vec<Point> = if is_ccw == want_ccw {
        poly.vertices.clone()
    } else {
        poly.vertices.iter().rev().copied().collect()
    };
    if !contour_in_safe_range(&pts) {
        return None;
    }
    Some(pts)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_6;

    use crate::board::{LayerSet, PadMaskSides, PadProperty};
    use crate::ids::{LayerId, PadId};
    use crate::units::Nm;

    use super::*;

    fn make_pad(pos: Point, shape: PadShape, rotation_mdeg: i32) -> Pad {
        Pad {
            id: PadId(0),
            name: "P1".to_string(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: pos,
            copper_offset: Point::ORIGIN,
            shape,
            rotation_mdeg,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: None,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    #[test]
    fn safe_coord_bounds_and_circumscribed_radius() {
        assert_eq!(MIN_SAFE_COORD_NM, -(1_i64 << 62));
        assert_eq!(MAX_SAFE_COORD_NM, (1_i64 << 62) - 1);

        assert!(is_safe_coord(MIN_SAFE_COORD_NM));
        assert!(is_safe_coord(MAX_SAFE_COORD_NM));
        assert!(!is_safe_coord(MIN_SAFE_COORD_NM - 1));
        assert!(!is_safe_coord(MAX_SAFE_COORD_NM + 1));

        assert!(point_in_safe_range(Point::nm(
            MIN_SAFE_COORD_NM,
            MAX_SAFE_COORD_NM
        )));
        assert!(!point_in_safe_range(Point::nm(MIN_SAFE_COORD_NM - 1, 0)));
        assert!(!point_in_safe_range(Point::nm(MAX_SAFE_COORD_NM + 1, 0)));
        assert!(!point_in_safe_range(Point::nm(0, MIN_SAFE_COORD_NM - 1)));
        assert!(!point_in_safe_range(Point::nm(0, MAX_SAFE_COORD_NM + 1)));

        // finalize_contour: strips trailing duplicate equal to first, rejects < 3 or out-of-range.
        let p0 = Point::nm(0, 0);
        let p1 = Point::nm(100, 0);
        let p2 = Point::nm(0, 100);
        assert_eq!(
            finalize_contour(vec![p0, p1, p2, p0]),
            Some(vec![p0, p1, p2])
        );
        assert_eq!(finalize_contour(vec![p0, p1, p0]), None);
        assert_eq!(finalize_contour(vec![p0]), None);
        assert_eq!(finalize_contour(vec![]), None);
        assert_eq!(
            finalize_contour(vec![p0, p1, Point::nm(MAX_SAFE_COORD_NM + 1, 0)]),
            None
        );

        assert_eq!(circumscribed_radius(-10, 32), 0);
        assert_eq!(circumscribed_radius(0, 32), 0);
        let r = circumscribed_radius(100_000, 32);
        let expected = (100_000_f64 / (PI / 32.0).cos()).ceil() as i64 + 16;
        assert_eq!(r, expected);
        // Saturates cleanly without panicking on i64::MAX.
        assert_eq!(circumscribed_radius(i64::MAX, 32), i64::MAX);
    }

    #[test]
    fn circle_and_capsule_both_modes_and_overflow_bounds() {
        // Invalid / non-positive radii return None in both modes.
        for mode in [PolygonizeMode::POUR_HALO, PolygonizeMode::DRC_SLIVER] {
            assert_eq!(polygonize_circle(Point::ORIGIN, f64::NAN, mode), None);
            assert_eq!(polygonize_circle(Point::ORIGIN, f64::INFINITY, mode), None);
            assert_eq!(polygonize_circle(Point::ORIGIN, 0.0, mode), None);
            assert_eq!(polygonize_circle(Point::ORIGIN, -10.0, mode), None);
            assert_eq!(
                polygonize_capsule(Point::ORIGIN, Point::nm(1000, 0), 0.0, mode),
                None
            );
            assert_eq!(
                polygonize_capsule(Point::ORIGIN, Point::nm(1000, 0), -50.0, mode),
                None
            );
        }

        // Circumscribed circle: 32 vertices, half-step angle puts vertex 0 in Q1.
        let c_pour =
            polygonize_circle(Point::ORIGIN, 100_000.0, PolygonizeMode::POUR_HALO).unwrap();
        assert_eq!(c_pour.len(), CIRCUMSCRIBED_CIRCLE_SIDES);
        assert!(c_pour[0].x.0 > 0 && c_pour[0].y.0 > 0);
        assert!(Polygon::new(c_pour).twice_signed_area_i128() > 0);

        // ExactTangent circle: 16 vertices, vertex 0 at (center.x + r, center.y).
        let c_drc =
            polygonize_circle(Point::nm(1000, 2000), 500.0, PolygonizeMode::DRC_SLIVER).unwrap();
        assert_eq!(c_drc.len(), SLIVER_ARC_SEGMENTS);
        assert_eq!(c_drc[0], Point::nm(1500, 2000));
        assert!(Polygon::new(c_drc).twice_signed_area_i128() > 0);

        // Degenerate capsule (a == b) matches circle.
        assert_eq!(
            polygonize_capsule(
                Point::nm(1000, 2000),
                Point::nm(1000, 2000),
                500.0,
                PolygonizeMode::DRC_SLIVER
            ),
            polygonize_circle(Point::nm(1000, 2000), 500.0, PolygonizeMode::DRC_SLIVER)
        );

        // Diagonal capsule in both modes.
        let cap_pour = polygonize_capsule(
            Point::nm(0, 0),
            Point::nm(3000, 4000),
            1000.0,
            PolygonizeMode::POUR_HALO,
        )
        .unwrap();
        assert_eq!(cap_pour.len(), CIRCUMSCRIBED_CIRCLE_SIDES);
        assert!(Polygon::new(cap_pour).twice_signed_area_i128() > 0);

        let cap_drc = polygonize_capsule(
            Point::nm(0, 0),
            Point::nm(3000, 4000),
            1000.0,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(cap_drc.len(), SLIVER_ARC_SEGMENTS + 2);
        assert!(Polygon::new(cap_drc).twice_signed_area_i128() > 0);

        // Extreme / overflow coordinates return None cleanly without panicking.
        assert_eq!(
            polygonize_circle(
                Point::nm(MAX_SAFE_COORD_NM, 0),
                1000.0,
                PolygonizeMode::POUR_HALO
            ),
            None
        );
        assert_eq!(
            polygonize_circle(
                Point::nm(MIN_SAFE_COORD_NM, 0),
                1000.0,
                PolygonizeMode::DRC_SLIVER
            ),
            None
        );
        assert_eq!(
            polygonize_circle(
                Point::nm(i64::MAX, i64::MIN),
                i64::MAX as f64,
                PolygonizeMode::POUR_HALO
            ),
            None
        );
        assert_eq!(
            polygonize_capsule(
                Point::nm(MIN_SAFE_COORD_NM, 0),
                Point::nm(MAX_SAFE_COORD_NM, 0),
                1000.0,
                PolygonizeMode::POUR_HALO
            ),
            None
        );
    }

    #[test]
    fn round_rect_oval_and_pad_dispatch_cover_all_shapes_and_extremes() {
        // ExactTangent rejects non-positive dimensions.
        assert_eq!(
            polygonize_round_rect(Point::ORIGIN, 0.0, 0, 100, 0, 0, PolygonizeMode::DRC_SLIVER),
            None
        );
        assert_eq!(
            polygonize_round_rect(Point::ORIGIN, 0.0, 100, 0, 0, 0, PolygonizeMode::DRC_SLIVER),
            None
        );
        assert_eq!(
            polygonize_round_rect(Point::ORIGIN, 0.0, 0, 100, 0, 0, PolygonizeMode::POUR_HALO),
            None
        );

        // Rotated sharp rect vs rounded rect in both modes.
        let rect_drc = polygonize_round_rect(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            2000,
            1000,
            0,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(rect_drc.len(), 4);
        assert!(Polygon::new(rect_drc).twice_signed_area_i128() > 0);

        let rect_pour = polygonize_round_rect(
            Point::nm(1000, 2000),
            0.0,
            2000,
            1000,
            0,
            0,
            PolygonizeMode::POUR_HALO,
        )
        .unwrap();
        assert_eq!(rect_pour.len(), 4);
        // Sharp rect in Circumscribed mode expands by CIRCUMSCRIBED_ROUNDING_MARGIN_NM (16 nm).
        assert_eq!(rect_pour[0], Point::nm(2016, 1484));

        let rr_drc = polygonize_round_rect(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            2000,
            1000,
            200,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(rr_drc.len(), SLIVER_ARC_SEGMENTS + 4);
        assert!(Polygon::new(rr_drc).twice_signed_area_i128() > 0);

        // Oval: equal, wide, tall, and overflow dimensions.
        assert_eq!(
            polygonize_oval(Point::ORIGIN, 0.0, 0, 100, 0, PolygonizeMode::DRC_SLIVER),
            None
        );
        assert_eq!(
            polygonize_oval(
                Point::ORIGIN,
                FRAC_PI_6,
                1000,
                1000,
                0,
                PolygonizeMode::DRC_SLIVER
            ),
            polygonize_circle(Point::ORIGIN, 500.0, PolygonizeMode::DRC_SLIVER)
        );
        let wide_oval = polygonize_oval(
            Point::ORIGIN,
            FRAC_PI_6,
            3000,
            1000,
            0,
            PolygonizeMode::POUR_HALO,
        )
        .unwrap();
        assert_eq!(wide_oval.len(), CIRCUMSCRIBED_CIRCLE_SIDES);
        let tall_oval = polygonize_oval(
            Point::ORIGIN,
            FRAC_PI_6,
            1000,
            3000,
            0,
            PolygonizeMode::POUR_HALO,
        )
        .unwrap();
        assert_eq!(tall_oval.len(), CIRCUMSCRIBED_CIRCLE_SIDES);
        // Extreme i64::MAX oval width/clearance must not panic and returns None.
        assert_eq!(
            polygonize_oval(
                Point::ORIGIN,
                0.0,
                i64::MAX,
                i64::MAX,
                i64::MAX,
                PolygonizeMode::POUR_HALO
            ),
            None
        );

        // Pad dispatch for all variants (including Rect, RoundRect, Oval, Polygons, and copper_offset).
        let mut cpad = make_pad(
            Point::nm(1000, 2000),
            PadShape::Circle {
                diameter: Nm(100_001),
            },
            0,
        );
        cpad.copper_offset = Point::nm(500, -500);
        assert_eq!(
            polygonize_analytic_pad(&cpad, 50_000, PolygonizeMode::POUR_HALO),
            polygonize_circle(Point::nm(1500, 1500), 100_001.0, PolygonizeMode::POUR_HALO)
        );
        assert_eq!(
            polygonize_analytic_pad(&cpad, 0, PolygonizeMode::DRC_SLIVER),
            polygonize_circle(Point::nm(1500, 1500), 50_000.5, PolygonizeMode::DRC_SLIVER)
        );
        let rpad = make_pad(
            Point::ORIGIN,
            PadShape::Rect {
                width: Nm(2000),
                height: Nm(1000),
            },
            30_000,
        );
        assert_eq!(
            polygonize_analytic_pad(&rpad, 0, PolygonizeMode::DRC_SLIVER).map(|v| v.len()),
            Some(4)
        );
        assert_eq!(
            polygonize_analytic_pad(&rpad, 100, PolygonizeMode::POUR_HALO).map(|v| v.len()),
            Some(CIRCUMSCRIBED_CIRCLE_SIDES)
        );
        let rrpad = make_pad(
            Point::ORIGIN,
            PadShape::RoundRect {
                width: Nm(2000),
                height: Nm(1000),
                corner_radius: Nm(200),
            },
            0,
        );
        assert_eq!(
            polygonize_analytic_pad(&rrpad, 100, PolygonizeMode::POUR_HALO).map(|v| v.len()),
            Some(CIRCUMSCRIBED_CIRCLE_SIDES)
        );
        let opad = make_pad(
            Point::ORIGIN,
            PadShape::Oval {
                width: Nm(3000),
                height: Nm(1000),
            },
            45_000,
        );
        assert_eq!(
            polygonize_analytic_pad(&opad, 100, PolygonizeMode::POUR_HALO).map(|v| v.len()),
            Some(CIRCUMSCRIBED_CIRCLE_SIDES)
        );
        let poly_pad = make_pad(
            Point::ORIGIN,
            PadShape::Polygons(vec![Polygon::new(vec![
                Point::nm(0, 0),
                Point::nm(100, 0),
                Point::nm(0, 100),
            ])]),
            0,
        );
        assert_eq!(
            polygonize_analytic_pad(&poly_pad, 0, PolygonizeMode::POUR_HALO),
            None
        );
        // Non-divisible `sides` in Circumscribed mode still circumscribe cleanly (effective 2*half_n / 4*quarter_n).
        let cap_odd = polygonize_capsule(
            Point::nm(0, 0),
            Point::nm(2000, 0),
            500.0,
            PolygonizeMode::Circumscribed { sides: 5 },
        )
        .unwrap();
        assert_eq!(cap_odd.len(), 4);
        assert!(Polygon::new(cap_odd).twice_signed_area_i128() > 0);

        let rr_non4 = polygonize_round_rect(
            Point::ORIGIN,
            0.0,
            2000,
            1000,
            200,
            100,
            PolygonizeMode::Circumscribed { sides: 6 },
        )
        .unwrap();
        assert_eq!(rr_non4.len(), 4);
        // With quarter_n = 1 (eff_n = 4), every corner vertex lies at 45° and distance >= total_r from core corner.
        let expected_r = circumscribed_radius(300, 4);
        assert_eq!(
            rr_non4[0],
            Point::nm(
                800 + (expected_r as f64 * std::f64::consts::FRAC_1_SQRT_2).round() as i64,
                300 + (expected_r as f64 * std::f64::consts::FRAC_1_SQRT_2).round() as i64,
            )
        );

        // Negative oval dimensions clamp cleanly to 0 rather than inflating the spine.
        assert_eq!(
            polygonize_oval(
                Point::ORIGIN,
                0.0,
                -100,
                -200,
                50,
                PolygonizeMode::POUR_HALO
            ),
            polygonize_circle(Point::ORIGIN, 50.0, PolygonizeMode::POUR_HALO)
        );
        assert_eq!(
            polygonize_oval(
                Point::ORIGIN,
                0.0,
                -100,
                200,
                50,
                PolygonizeMode::DRC_SLIVER
            ),
            None
        );

        // Out-of-range round rect returns None without panicking.
        assert_eq!(
            polygonize_round_rect(
                Point::nm(MAX_SAFE_COORD_NM, 0),
                0.0,
                2000,
                1000,
                0,
                0,
                PolygonizeMode::POUR_HALO
            ),
            None
        );
        assert_eq!(
            polygonize_round_rect(
                Point::nm(MAX_SAFE_COORD_NM, 0),
                0.0,
                2000,
                1000,
                200,
                100,
                PolygonizeMode::POUR_HALO
            ),
            None
        );
    }

    #[test]
    fn normalize_polygon_winding_enforces_orientation_and_safe_bounds() {
        let ccw = Polygon::new(vec![Point::nm(0, 0), Point::nm(100, 0), Point::nm(0, 100)]);
        let got_ccw = normalize_polygon_winding(&ccw, true).unwrap();
        assert!(Polygon::new(got_ccw).twice_signed_area_i128() > 0);
        let got_cw = normalize_polygon_winding(&ccw, false).unwrap();
        assert!(Polygon::new(got_cw).twice_signed_area_i128() < 0);

        let collinear = Polygon::new(vec![Point::nm(0, 0), Point::nm(50, 0), Point::nm(100, 0)]);
        assert_eq!(normalize_polygon_winding(&collinear, true), None);

        let oob = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(MAX_SAFE_COORD_NM + 1, 0),
            Point::nm(0, 100),
        ]);
        assert_eq!(normalize_polygon_winding(&oob, true), None);
    }

    #[test]
    fn exact_vertex_coordinates_for_capsule_round_rect_and_oval_kill_trig_mutants() {
        // 1. half_dim_plus_clearance ExactTangent with positive clearance.
        let circ_clr = polygonize_oval(
            Point::ORIGIN,
            0.0,
            1000,
            1000,
            200,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(circ_clr[0], Point::nm(700, 0));

        // 2. Non-origin diagonal capsule (len=5000, u=(0.6,0.8), n=(-0.8,0.6), r=1000) in both modes.
        let a = Point::nm(1000, 2000);
        let b = Point::nm(4000, 6000);
        let cap_drc = polygonize_capsule(a, b, 1000.0, PolygonizeMode::DRC_SLIVER).unwrap();
        assert_eq!(cap_drc.len(), SLIVER_ARC_SEGMENTS + 2);
        // b cap: k=0 (alpha=-pi/2), k=2 (-pi/4), k=4 (0), k=8 (+pi/2)
        assert_eq!(cap_drc[0], Point::nm(4800, 5400));
        let frac = std::f64::consts::FRAC_1_SQRT_2;
        assert_eq!(
            cap_drc[2],
            Point::nm(
                4000 + (1000.0 * (frac * 0.6 - frac * (-0.8))).round() as i64,
                6000 + (1000.0 * (frac * 0.8 - frac * 0.6)).round() as i64,
            )
        );
        assert_eq!(cap_drc[4], Point::nm(4600, 6800));
        assert_eq!(cap_drc[8], Point::nm(3200, 6600));
        // a cap: k=0 (+pi/2), k=2 (+3pi/4), k=4 (pi), k=8 (3pi/2)
        assert_eq!(cap_drc[9], Point::nm(200, 2600));
        assert_eq!(
            cap_drc[11],
            Point::nm(
                1000 + (1000.0 * (-frac * 0.6 + frac * (-0.8))).round() as i64,
                2000 + (1000.0 * (-frac * 0.8 + frac * 0.6)).round() as i64,
            )
        );
        assert_eq!(cap_drc[13], Point::nm(400, 1200));
        assert_eq!(cap_drc[17], Point::nm(1800, 1400));

        // Circumscribed capsule exact vertex check + sides=8 (kills half_n * 2 -> half_n + 2).
        let cap_pour = polygonize_capsule(a, b, 1000.0, PolygonizeMode::POUR_HALO).unwrap();
        assert_eq!(cap_pour.len(), CIRCUMSCRIBED_CIRCLE_SIDES);
        let r_v = circumscribed_radius(1000, CIRCUMSCRIBED_CIRCLE_SIDES) as f64;
        let step = TAU / (CIRCUMSCRIBED_CIRCLE_SIDES as f64);
        for (idx, center, base, k) in [
            (0usize, b, -FRAC_PI_2, 0usize),
            (3, b, -FRAC_PI_2, 3),
            (15, b, -FRAC_PI_2, 15),
            (16, a, FRAC_PI_2, 0),
            (20, a, FRAC_PI_2, 4),
        ] {
            let alpha = base + (k as f64 + 0.5) * step;
            let (sa, ca) = alpha.sin_cos();
            let ox = r_v * (ca * 0.6 + sa * (-0.8));
            let oy = r_v * (ca * 0.8 + sa * 0.6);
            assert_eq!(
                cap_pour[idx],
                Point::nm(
                    center.x.0 + ox.round() as i64,
                    center.y.0 + oy.round() as i64
                )
            );
        }
        let cap_8 =
            polygonize_capsule(a, b, 1000.0, PolygonizeMode::Circumscribed { sides: 8 }).unwrap();
        assert_eq!(cap_8.len(), 8);

        // 3. Round-rect: ExactTangent rejects zero dim even with positive clearance (line 266).
        assert_eq!(
            polygonize_round_rect(
                Point::ORIGIN,
                0.0,
                0,
                100,
                0,
                50,
                PolygonizeMode::DRC_SLIVER
            ),
            None
        );
        assert_eq!(
            polygonize_round_rect(
                Point::ORIGIN,
                0.0,
                100,
                0,
                0,
                50,
                PolygonizeMode::DRC_SLIVER
            ),
            None
        );

        // All 4 corners of unrotated POUR_HALO sharp rect (kills +m/-m sign/op mutants).
        let sharp_pour = polygonize_round_rect(
            Point::nm(1000, 2000),
            0.0,
            2000,
            1000,
            0,
            0,
            PolygonizeMode::POUR_HALO,
        )
        .unwrap();
        assert_eq!(
            sharp_pour,
            vec![
                Point::nm(2016, 1484),
                Point::nm(2016, 2516),
                Point::nm(-16, 2516),
                Point::nm(-16, 1484),
            ]
        );

        // All 4 corners of rotated DRC_SLIVER sharp rect and rounded rect.
        let (sin30, cos30) = FRAC_PI_6.sin_cos();
        let expect_pt = |lx: f64, ly: f64| {
            Point::nm(
                1000 + (lx * cos30 - ly * sin30).round() as i64,
                2000 + (lx * sin30 + ly * cos30).round() as i64,
            )
        };
        let sharp_rot = polygonize_round_rect(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            2000,
            1000,
            0,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(
            sharp_rot,
            vec![
                expect_pt(1000.0, -500.0),
                expect_pt(1000.0, 500.0),
                expect_pt(-1000.0, 500.0),
                expect_pt(-1000.0, -500.0),
            ]
        );

        let rr_rot = polygonize_round_rect(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            2000,
            1000,
            200,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(rr_rot.len(), SLIVER_ARC_SEGMENTS + 4);
        let q_step = FRAC_PI_2 / 4.0;
        let corner_specs = [
            (0usize, 800.0, 300.0, 0.0),
            (5, -800.0, 300.0, FRAC_PI_2),
            (10, -800.0, -300.0, PI),
            (15, 800.0, -300.0, 1.5 * PI),
        ];
        for (base_idx, cx, cy, base_ang) in corner_specs {
            for k in [0usize, 1, 2, 4] {
                let ang = base_ang + (k as f64) * q_step;
                assert_eq!(
                    rr_rot[base_idx + k],
                    expect_pt(cx + 200.0 * ang.cos(), cy + 200.0 * ang.sin())
                );
            }
        }

        // 4. Oval: ExactTangent zero-dim with positive clearance + rotated wide/tall exact tips.
        assert_eq!(
            polygonize_oval(Point::ORIGIN, 0.0, 0, 100, 50, PolygonizeMode::DRC_SLIVER),
            None
        );
        assert_eq!(
            polygonize_oval(Point::ORIGIN, 0.0, 100, 0, 50, PolygonizeMode::DRC_SLIVER),
            None
        );
        let wide_rot = polygonize_oval(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            3000,
            1000,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(wide_rot[4], expect_pt(1500.0, 0.0));
        assert_eq!(wide_rot[13], expect_pt(-1500.0, 0.0));

        let tall_rot = polygonize_oval(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            1000,
            3000,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .unwrap();
        assert_eq!(tall_rot[4], expect_pt(0.0, 1500.0));
        assert_eq!(tall_rot[13], expect_pt(0.0, -1500.0));
    }
}
