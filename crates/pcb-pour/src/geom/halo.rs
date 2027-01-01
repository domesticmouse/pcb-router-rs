//! Outward-conservative circumscribed obstacle and clearance halo generators.
//!
//! Thin `Point -> IntPoint<i64>` adapters over [`pcb_core::polygonize`] (`PolygonizeMode::POUR_HALO`)
//! paired with `i_overlay` boolean union/offset for [`PadShape::Polygons`].

use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::polygonize::{
    PolygonizeMode, polygonize_analytic_pad, polygonize_capsule, polygonize_circle,
    polygonize_oval, polygonize_round_rect,
};
use pcb_core::{DrillShape, Pad, PadShape, Point, Track, Via, ceil_half_i64};

use crate::PourError;

use super::boolean::union_contours;
use super::offset::offset_shapes_outward_conservative;
use super::{polygon_to_ccw_contour, to_int_point};

#[inline]
fn points_to_int_contour(pts: Vec<Point>) -> IntContour<i64> {
    pts.into_iter().map(to_int_point).collect()
}

/// Outward-conservative circumscribed regular `CIRCLE_SIDES`-gon centered at `center`
/// with exact Euclidean clearance radius `radius_nm`.
///
/// Returns an empty contour when `radius_nm <= 0` or any vertex falls outside `±2^62 nm`.
pub fn circumscribed_circle(center: Point, radius_nm: i64) -> IntContour<i64> {
    polygonize_circle(center, radius_nm as f64, PolygonizeMode::POUR_HALO)
        .map(points_to_int_contour)
        .unwrap_or_default()
}

/// Outward-conservative circumscribed capsule around line segment `a -> b` with exact
/// Euclidean radius `radius_nm`.
///
/// Every edge of the returned convex CCW polygon lies at Euclidean distance `>= radius_nm`
/// from the segment `a -> b`. Returns an empty contour when `radius_nm <= 0` or any vertex
/// falls outside `±2^62 nm`.
pub fn circumscribed_capsule(a: Point, b: Point, radius_nm: i64) -> IntContour<i64> {
    polygonize_capsule(a, b, radius_nm as f64, PolygonizeMode::POUR_HALO)
        .map(points_to_int_contour)
        .unwrap_or_default()
}

/// Outward-conservative circumscribed clearance halo for an analytic [`Pad`] shape.
fn circumscribed_analytic_pad_halo(pad: &Pad, clearance_nm: i64) -> Option<IntContour<i64>> {
    polygonize_analytic_pad(pad, clearance_nm, PolygonizeMode::POUR_HALO).map(points_to_int_contour)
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
    if !matches!(pad.shape, PadShape::Polygons(_)) {
        return Ok(circumscribed_analytic_pad_halo(pad, c)
            .map(|contour| vec![vec![contour]])
            .unwrap_or_default());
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
    } else if let Some(contour) = circumscribed_analytic_pad_halo(pad, clearance_nm) {
        contours.push(contour);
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
    if matches!(pad.shape, PadShape::Polygons(_)) {
        if let Ok(shapes) = circumscribed_pad_halo_shapes(pad, c)
            && let Some(outer) = shapes
                .into_iter()
                .filter_map(|s| s.into_iter().next())
                .next()
        {
            return outer;
        }
        let bb = pad.bbox();
        return polygonize_round_rect(
            bb.center(),
            0.0,
            bb.width().0,
            bb.height().0,
            0,
            c,
            PolygonizeMode::POUR_HALO,
        )
        .map(points_to_int_contour)
        .unwrap_or_default();
    }
    Vec::new()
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
            let r = ceil_half_i64(d.0).saturating_add(c);
            circumscribed_circle(pad.position, r)
        }
        DrillShape::Oval { width, height } => polygonize_oval(
            pad.position,
            pad.rotation_rad(),
            width.0,
            height.0,
            c,
            PolygonizeMode::POUR_HALO,
        )
        .map(points_to_int_contour)
        .unwrap_or_default(),
    }
}

/// Outward-conservative clearance halo for a [`Track`] inflated by `clearance_nm`.
pub fn circumscribed_track_halo(track: &Track, clearance_nm: i64) -> IntContour<i64> {
    let r = ceil_half_i64(track.width.0).saturating_add(clearance_nm.max(0));
    circumscribed_capsule(track.start, track.end, r)
}

/// Outward-conservative clearance halo for a [`Via`] (covering `max(diameter, drill)`)
/// inflated by `clearance_nm`.
pub fn circumscribed_via_halo(via: &Via, clearance_nm: i64) -> IntContour<i64> {
    let d = via.diameter.max(via.drill).0;
    let r = ceil_half_i64(d).saturating_add(clearance_nm.max(0));
    circumscribed_circle(via.position, r)
}
