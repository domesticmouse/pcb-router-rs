//! Outward-conservative circumscribed obstacle and clearance halo generators.

use std::f64::consts::PI;

use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::{DrillShape, Pad, PadShape, Point, Track, Via};

use crate::PourError;

use super::boolean::union_contours;
use super::offset::offset_shapes_outward_conservative;
use super::{CIRCLE_SIDES, ROUNDING_MARGIN_NM, circumscribed_radius, polygon_to_ccw_contour};

/// Outward-conservative circumscribed regular `CIRCLE_SIDES`-gon centered at `center`
/// with exact Euclidean clearance radius `radius_nm`.
pub fn circumscribed_circle(center: Point, radius_nm: i64) -> IntContour<i64> {
    let r = circumscribed_radius(radius_nm, CIRCLE_SIDES);
    debug_assert!(
        radius_nm <= 0 || r >= radius_nm,
        "circumscribed radius {r} must be >= {radius_nm}"
    );
    let r_v = r as f64;
    let step = 2.0 * PI / (CIRCLE_SIDES as f64);
    let mut pts = Vec::with_capacity(CIRCLE_SIDES);
    for k in 0..CIRCLE_SIDES {
        let angle = (k as f64 + 0.5) * step;
        let x = center.x.0 + (r_v * angle.cos()).round() as i64;
        let y = center.y.0 + (r_v * angle.sin()).round() as i64;
        pts.push(IntPoint::new(x, y));
    }
    pts
}

/// Outward-conservative circumscribed capsule around line segment `a -> b` with exact
/// Euclidean radius `radius_nm`.
///
/// Every edge of the returned convex CCW polygon lies at Euclidean distance `>= radius_nm`
/// from the segment `a -> b`.
pub fn circumscribed_capsule(a: Point, b: Point, radius_nm: i64) -> IntContour<i64> {
    let dx = (b.x.0 - a.x.0) as f64;
    let dy = (b.y.0 - a.y.0) as f64;
    let len = dx.hypot(dy);
    if len == 0.0 {
        return circumscribed_circle(a, radius_nm);
    }
    let ux = dx / len;
    let uy = dy / len;
    // Left unit normal (-uy, ux).
    let nx = -uy;
    let ny = ux;

    let r_v = circumscribed_radius(radius_nm, CIRCLE_SIDES) as f64;
    let half_n = CIRCLE_SIDES / 2;
    let step = 2.0 * PI / (CIRCLE_SIDES as f64);
    let mut pts = Vec::with_capacity(CIRCLE_SIDES);

    // Semicircle cap around `b`: angles from -pi/2 to +pi/2 in (u, n) basis.
    for k in 0..half_n {
        let alpha = -0.5 * PI + (k as f64 + 0.5) * step;
        let ca = alpha.cos();
        let sa = alpha.sin();
        let ox = r_v * (ca * ux + sa * nx);
        let oy = r_v * (ca * uy + sa * ny);
        pts.push(IntPoint::new(
            b.x.0 + ox.round() as i64,
            b.y.0 + oy.round() as i64,
        ));
    }
    // Semicircle cap around `a`: angles from +pi/2 to +3*pi/2 in (u, n) basis.
    for k in 0..half_n {
        let alpha = 0.5 * PI + (k as f64 + 0.5) * step;
        let ca = alpha.cos();
        let sa = alpha.sin();
        let ox = r_v * (ca * ux + sa * nx);
        let oy = r_v * (ca * uy + sa * ny);
        pts.push(IntPoint::new(
            a.x.0 + ox.round() as i64,
            a.y.0 + oy.round() as i64,
        ));
    }
    pts
}

/// Outward-conservative circumscribed rounded-rectangle (or rectangle) halo centered at `center`
/// with rotation `rotation_rad`, overall un-inflated dimensions `width x height`,
/// `corner_radius`, and outward inflation `clearance_nm`.
fn circumscribed_round_rect(
    center: Point,
    rotation_rad: f64,
    width: i64,
    height: i64,
    corner_radius: i64,
    clearance_nm: i64,
) -> IntContour<i64> {
    let cos_r = rotation_rad.cos();
    let sin_r = rotation_rad.sin();
    let to_world = |lx: f64, ly: f64| -> IntPoint<i64> {
        let wx = lx * cos_r - ly * sin_r;
        let wy = lx * sin_r + ly * cos_r;
        IntPoint::new(
            center.x.0 + wx.round() as i64,
            center.y.0 + wy.round() as i64,
        )
    };

    let hw = (width as f64) * 0.5;
    let hh = (height as f64) * 0.5;
    let rc = (corner_radius as f64).clamp(0.0, hw.min(hh));
    let total_r = rc + (clearance_nm.max(0) as f64);

    if total_r <= 0.0 {
        // Exact rotated rectangle with tiny outward rounding margin.
        let m = ROUNDING_MARGIN_NM as f64;
        return vec![
            to_world(hw + m, -hh - m),
            to_world(hw + m, hh + m),
            to_world(-hw - m, hh + m),
            to_world(-hw - m, -hh - m),
        ];
    }

    let core_hx = (hw - rc).max(0.0);
    let core_hy = (hh - rc).max(0.0);
    let r_v = circumscribed_radius(total_r.ceil() as i64, CIRCLE_SIDES) as f64;
    let quarter_n = CIRCLE_SIDES / 4;
    let step = 2.0 * PI / (CIRCLE_SIDES as f64);

    let corners = [
        (core_hx, core_hy, 0.0),
        (-core_hx, core_hy, 0.5 * PI),
        (-core_hx, -core_hy, PI),
        (core_hx, -core_hy, 1.5 * PI),
    ];

    let mut pts = Vec::with_capacity(CIRCLE_SIDES);
    for (cx, cy, base_angle) in corners {
        for k in 0..quarter_n {
            let alpha = base_angle + (k as f64 + 0.5) * step;
            let lx = cx + r_v * alpha.cos();
            let ly = cy + r_v * alpha.sin();
            pts.push(to_world(lx, ly));
        }
    }
    pts
}

fn circumscribed_oval(
    center: Point,
    rotation_rad: f64,
    width: i64,
    height: i64,
    clearance_nm: i64,
) -> IntContour<i64> {
    let c = clearance_nm.max(0);
    let cos_r = rotation_rad.cos();
    let sin_r = rotation_rad.sin();
    let (half_span_x, half_span_y, minor) = match width.cmp(&height) {
        std::cmp::Ordering::Equal => {
            let r = (width + 1) / 2 + c;
            return circumscribed_circle(center, r);
        }
        std::cmp::Ordering::Greater => (((width - height) as f64) * 0.5, 0.0, height),
        std::cmp::Ordering::Less => (0.0, ((height - width) as f64) * 0.5, width),
    };
    let rx = half_span_x * cos_r - half_span_y * sin_r;
    let ry = half_span_x * sin_r + half_span_y * cos_r;
    let a = Point::nm(
        center.x.0 - rx.round() as i64,
        center.y.0 - ry.round() as i64,
    );
    let b = Point::nm(
        center.x.0 + rx.round() as i64,
        center.y.0 + ry.round() as i64,
    );
    let r = (minor + 1) / 2 + c;
    circumscribed_capsule(a, b, r)
}

/// Outward-conservative circumscribed clearance halo for an analytic [`Pad`] shape.
fn circumscribed_analytic_pad_halo(pad: &Pad, clearance_nm: i64) -> Option<IntContour<i64>> {
    let c = clearance_nm.max(0);
    let center = pad.copper_center();
    match &pad.shape {
        PadShape::Circle { diameter } => {
            let r = (diameter.0 + 1) / 2 + c;
            Some(circumscribed_circle(center, r))
        }
        PadShape::Rect { width, height } => Some(circumscribed_round_rect(
            center,
            pad.rotation_rad(),
            width.0,
            height.0,
            0,
            c,
        )),
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => Some(circumscribed_round_rect(
            center,
            pad.rotation_rad(),
            width.0,
            height.0,
            corner_radius.0,
            c,
        )),
        PadShape::Oval { width, height } => Some(circumscribed_oval(
            center,
            pad.rotation_rad(),
            width.0,
            height.0,
            c,
        )),
        PadShape::Polygons(_) => None,
    }
}

/// Outward-conservative circumscribed clearance halo shapes for a [`Pad`]'s copper geometry
/// (centered on [`Pad::copper_center`]) inflated by `clearance_nm`.
///
/// For [`PadShape::Polygons`], unions all component polygons in world coordinates via `i_overlay`
/// and offsets outward conservatively by `clearance_nm`.
pub fn circumscribed_pad_halo_shapes(
    pad: &Pad,
    clearance_nm: i64,
) -> Result<IntShapes<i64>, PourError> {
    let c = clearance_nm.max(0);
    if let Some(contour) = circumscribed_analytic_pad_halo(pad, c) {
        return Ok(vec![vec![contour]]);
    }
    let Some(world_polys) = pad.world_polygons() else {
        return Ok(Vec::new());
    };
    let contours: Vec<IntContour<i64>> = world_polys
        .iter()
        .filter_map(polygon_to_ccw_contour)
        .collect();
    if contours.is_empty() {
        return Ok(Vec::new());
    }
    let unioned = union_contours(&contours);
    if c == 0 {
        Ok(unioned)
    } else {
        offset_shapes_outward_conservative(&unioned, c)
    }
}

/// Push the clearance halo for `pad` into either `contours` (analytic shapes) or `poly_shapes`
/// ([`PadShape::Polygons`], unioned via `i_overlay` and offset conservatively).
pub(crate) fn push_pad_halo(
    pad: &Pad,
    clearance_nm: i64,
    contours: &mut Vec<IntContour<i64>>,
    poly_shapes: &mut Vec<IntShapes<i64>>,
) -> Result<(), PourError> {
    if matches!(pad.shape, PadShape::Polygons(_)) {
        let halo = circumscribed_pad_halo_shapes(pad, clearance_nm)?;
        if !halo.is_empty() {
            poly_shapes.push(halo);
        }
    } else {
        contours.push(circumscribed_pad_halo(pad, clearance_nm));
    }
    Ok(())
}

/// Outward-conservative circumscribed clearance halo contour for a [`Pad`]'s copper geometry
/// (centered on [`Pad::copper_center`]) inflated by `clearance_nm`.
///
/// Handles all [`PadShape`] variants and arbitrary `rotation_mdeg`. For multi-component
/// [`PadShape::Polygons`], prefer [`circumscribed_pad_halo_shapes`] to preserve all disjoint
/// components and interior holes.
pub fn circumscribed_pad_halo(pad: &Pad, clearance_nm: i64) -> IntContour<i64> {
    let c = clearance_nm.max(0);
    if let Some(contour) = circumscribed_analytic_pad_halo(pad, c) {
        return contour;
    }
    if let Ok(shapes) = circumscribed_pad_halo_shapes(pad, c)
        && let Some(outer) = shapes
            .into_iter()
            .filter_map(|s| s.into_iter().next())
            .next()
    {
        return outer;
    }
    let bb = pad.bbox();
    circumscribed_round_rect(bb.center(), 0.0, bb.width().0, bb.height().0, 0, c)
}

/// Outward-conservative circumscribed clearance halo for a [`Pad`]'s drilled barrel
/// (centered on `pad.position`, rotated by `pad.rotation_rad()` for [`DrillShape::Oval`])
/// inflated by `clearance_nm`.
pub fn circumscribed_pad_drill_halo(
    pad: &Pad,
    drill: DrillShape,
    clearance_nm: i64,
) -> IntContour<i64> {
    let c = clearance_nm.max(0);
    match drill {
        DrillShape::Circle(d) => {
            let r = ((d.0 + 1) / 2).saturating_add(c);
            circumscribed_circle(pad.position, r)
        }
        DrillShape::Oval { width, height } => {
            circumscribed_oval(pad.position, pad.rotation_rad(), width.0, height.0, c)
        }
    }
}

/// Outward-conservative clearance halo for a [`Track`] inflated by `clearance_nm`.
pub fn circumscribed_track_halo(track: &Track, clearance_nm: i64) -> IntContour<i64> {
    let r = (track.width.0 + 1) / 2 + clearance_nm.max(0);
    circumscribed_capsule(track.start, track.end, r)
}

/// Outward-conservative clearance halo for a [`Via`] (covering `max(diameter, drill)`)
/// inflated by `clearance_nm`.
pub fn circumscribed_via_halo(via: &Via, clearance_nm: i64) -> IntContour<i64> {
    let d = via.diameter.max(via.drill).0;
    let r = (d + 1) / 2 + clearance_nm.max(0);
    circumscribed_circle(via.position, r)
}
