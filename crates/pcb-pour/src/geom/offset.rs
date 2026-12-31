//! Conservative integer polygon offsetting, board substrate insets, morphological opening,
//! and pad-aligned thermal-relief spokes.

use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use i_overlay::mesh::int::outline::offset::IntOutlineOffset;
use i_overlay::mesh::int::style::{IntLineJoin, IntOutlineStyle};
use i_overlay::mesh::math::MathMode;
use pcb_core::{Board, Nm, Pad, PadShape, Point, Rect};

use super::{
    CIRCLE_SIDES, arc_options, ceil_half_i64, circumscribed_radius, difference_shapes,
    intersect_shapes, overlay_options, polygon_to_ccw_contour, rect_to_ccw_contour,
};
use crate::PourError;

/// Outward-conservative offset of `shapes` by exact Euclidean distance `dist_nm >= 0`,
/// using `i_overlay`'s deterministic `MathMode::Integer` engine and circumscribed arc scaling.
pub fn offset_shapes_outward_conservative(
    shapes: &IntShapes<i64>,
    dist_nm: i64,
) -> Result<IntShapes<i64>, PourError> {
    if shapes.is_empty() {
        return Ok(Vec::new());
    }
    if dist_nm <= 0 {
        return Ok(shapes.clone());
    }
    let offset = circumscribed_radius(dist_nm, CIRCLE_SIDES);
    let style = IntOutlineStyle::new(offset)
        .line_join(IntLineJoin::Round(arc_options()))
        .math(MathMode::Integer);
    shapes
        .validate_outline(&style)
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("outward outline offset by {offset} nm"),
        })?;
    shapes
        .outline_custom(&style, overlay_options())
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("outward outline offset by {offset} nm"),
        })
}

/// Inward-conservative erosion of `shapes` by exact Euclidean distance `dist_nm >= 0`,
/// using `i_overlay`'s deterministic `MathMode::Integer` engine and circumscribed arc scaling
/// so reflex corners stay at Euclidean distance `>= dist_nm` from the original boundary.
pub fn offset_shapes_inward_conservative(
    shapes: &IntShapes<i64>,
    dist_nm: i64,
) -> Result<IntShapes<i64>, PourError> {
    if shapes.is_empty() {
        return Ok(Vec::new());
    }
    if dist_nm <= 0 {
        return Ok(shapes.clone());
    }
    let offset = circumscribed_radius(dist_nm, CIRCLE_SIDES);
    let style = IntOutlineStyle::new(-offset)
        .line_join(IntLineJoin::Round(arc_options()))
        .math(MathMode::Integer);
    shapes
        .validate_outline(&style)
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("inward outline offset by -{offset} nm"),
        })?;
    shapes
        .outline_custom(&style, overlay_options())
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("inward outline offset by -{offset} nm"),
        })
}

/// Compute the inward-conservative legal copper region inside the board's **Board Substrate**
/// (outer boundary inset by `board.rules.edge_clearance`, minus all interior cutouts
/// inflated outward by `board.rules.edge_clearance`).
pub fn board_substrate_inset(board: &Board) -> Result<IntShapes<i64>, PourError> {
    board_substrate_inset_by(board, board.rules.edge_clearance.0.max(0))
}

/// Compute the inward-conservative region inside the board's **Board Substrate** inset by an
/// arbitrary non-negative Euclidean `margin_nm` (outer boundary eroded by `margin_nm`, minus
/// all interior cutouts inflated outward by `margin_nm`).
pub fn board_substrate_inset_by(
    board: &Board,
    margin_nm: i64,
) -> Result<IntShapes<i64>, PourError> {
    let edge_clr = margin_nm.max(0);

    let outer_inset: IntShapes<i64> = if let Some(ref poly) = board.outline_polygon {
        let Some(contour) = polygon_to_ccw_contour(poly) else {
            return Ok(Vec::new());
        };
        let outer_shapes: IntShapes<i64> = vec![vec![contour]];
        offset_shapes_inward_conservative(&outer_shapes, edge_clr)?
    } else {
        let shrunk = Rect {
            min: Point::nm(
                board.outline.min.x.0.saturating_add(edge_clr),
                board.outline.min.y.0.saturating_add(edge_clr),
            ),
            max: Point::nm(
                board.outline.max.x.0.saturating_sub(edge_clr),
                board.outline.max.y.0.saturating_sub(edge_clr),
            ),
        };
        match rect_to_ccw_contour(shrunk) {
            Some(c) => vec![vec![c]],
            None => return Ok(Vec::new()),
        }
    };

    if outer_inset.is_empty() {
        return Ok(Vec::new());
    }
    if board.cutouts.is_empty() {
        return Ok(outer_inset);
    }

    let mut cutout_shapes: IntShapes<i64> = Vec::with_capacity(board.cutouts.len());
    for cutout in &board.cutouts {
        if let Some(c) = polygon_to_ccw_contour(cutout) {
            cutout_shapes.push(vec![c]);
        }
    }
    if cutout_shapes.is_empty() {
        return Ok(outer_inset);
    }

    let expanded_cutouts = offset_shapes_outward_conservative(&cutout_shapes, edge_clr)?;
    Ok(difference_shapes(&outer_inset, &expanded_cutouts))
}

/// Morphological opening (`erode(min_thickness/2)` -> `dilate(min_thickness/2)` ->
/// `intersect(original)`) using `i_overlay`'s deterministic `MathMode::Integer` engine.
///
/// Prunes copper necks and slivers narrower than `min_thickness` while guaranteeing
/// the opened result remains a strict subset of `shapes` (never encroaching on any
/// clearance halo, keepout, or board-edge margin).
pub fn morphological_opening(
    shapes: &IntShapes<i64>,
    min_thickness: Nm,
) -> Result<IntShapes<i64>, PourError> {
    if shapes.is_empty() {
        return Ok(Vec::new());
    }
    let half = min_thickness.0 / 2;
    if half <= 1 {
        return Ok(shapes.clone());
    }

    let erode_style = IntOutlineStyle::new(-half)
        .line_join(IntLineJoin::Round(arc_options()))
        .math(MathMode::Integer);
    shapes
        .validate_outline(&erode_style)
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("morphological opening erosion by -{half} nm"),
        })?;
    let eroded = shapes
        .outline_custom(&erode_style, overlay_options())
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("morphological opening erosion by -{half} nm"),
        })?;

    if eroded.is_empty() {
        return Ok(Vec::new());
    }

    let dilate_style = IntOutlineStyle::new(half)
        .line_join(IntLineJoin::Round(arc_options()))
        .math(MathMode::Integer);
    eroded
        .validate_outline(&dilate_style)
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("morphological opening dilation by {half} nm"),
        })?;
    let dilated = eroded
        .outline_custom(&dilate_style, overlay_options())
        .map_err(|_| PourError::CoordinateOutOfRange {
            context: format!("morphological opening dilation by {half} nm"),
        })?;

    // Discrete integer opening safeguard: ensure result stays strictly inside `shapes`.
    Ok(intersect_shapes(&dilated, shapes))
}

/// Default base **Thermal Relief** spoke angle in radians (45° for [`PadShape::Circle`]
/// matching KiCad 10; 0° for all other pad shapes).
#[inline]
pub(crate) const fn default_thermal_spoke_angle_rad(shape: &PadShape) -> f64 {
    match shape {
        PadShape::Circle { .. } => std::f64::consts::FRAC_PI_4,
        PadShape::Rect { .. }
        | PadShape::Oval { .. }
        | PadShape::RoundRect { .. }
        | PadShape::Polygons(_) => 0.0,
    }
}

/// Construct the 4 **Thermal Relief** spoke rectangles for `pad` (45°/135°/225°/315°
/// for [`PadShape::Circle`] matching KiCad 10; 0°/90°/180°/270° in pad-local coordinates
/// for all other shapes, rotated by `pad.rotation_mdeg`).
///
/// Spoke width is floored by `min_thickness`. Each spoke extends from the pad center
/// across the thermal relief air gap (`thermal_gap`) and into the surrounding pour.
pub fn thermal_spokes_for_pad(
    pad: &Pad,
    thermal_gap: Nm,
    thermal_bridge_width: Nm,
    min_thickness: Nm,
) -> [IntContour<i64>; 4] {
    let spoke_w = thermal_bridge_width.max(min_thickness).0.max(2);
    let half_w = (spoke_w as f64) * 0.5;

    let (neg_x, pos_x, neg_y, pos_y) = match &pad.shape {
        PadShape::Circle { diameter } => {
            let r = (diameter.0 as f64) * 0.5;
            (r, r, r, r)
        }
        PadShape::Rect { width, height }
        | PadShape::Oval { width, height }
        | PadShape::RoundRect { width, height, .. } => {
            let hx = (width.0 as f64) * 0.5;
            let hy = (height.0 as f64) * 0.5;
            (hx, hx, hy, hy)
        }
        PadShape::Polygons(_) => {
            let bb = pad.shape.bbox(Point::ORIGIN);
            (
                (-bb.min.x.0 as f64).max(0.0),
                (bb.max.x.0 as f64).max(0.0),
                (-bb.min.y.0 as f64).max(0.0),
                (bb.max.y.0 as f64).max(0.0),
            )
        }
    };
    let (drill_hx, drill_hy) = match pad.drill {
        Some(pcb_core::DrillShape::Circle(d)) => {
            let r = ceil_half_i64(d.0) as f64;
            (r, r)
        }
        Some(pcb_core::DrillShape::Oval { width, height }) => (
            ceil_half_i64(width.0) as f64,
            ceil_half_i64(height.0) as f64,
        ),
        None => (0.0, 0.0),
    };
    let gap_circ = circumscribed_radius(thermal_gap.0.max(0), CIRCLE_SIDES) as f64;
    // Extend past the thermal void by at least half the min_thickness + 50 um so the spoke
    // bridges cleanly into the surrounding opened pour even near rounded erosion corners.
    let overlap = ((min_thickness.0 / 2).max(50_000)) as f64;
    let reach_pos_x = pos_x.max(drill_hx) + gap_circ + overlap;
    let reach_neg_x = neg_x.max(drill_hx) + gap_circ + overlap;
    let reach_pos_y = pos_y.max(drill_hy) + gap_circ + overlap;
    let reach_neg_y = neg_y.max(drill_hy) + gap_circ + overlap;

    let center = pad.copper_center();
    let rad = pad.rotation_rad() + default_thermal_spoke_angle_rad(&pad.shape);
    let cos_r = rad.cos();
    let sin_r = rad.sin();
    let to_world = |lx: f64, ly: f64| -> IntPoint<i64> {
        let wx = lx * cos_r - ly * sin_r;
        let wy = lx * sin_r + ly * cos_r;
        IntPoint::new(
            center.x.0 + wx.round() as i64,
            center.y.0 + wy.round() as i64,
        )
    };

    let make_rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> IntContour<i64> {
        vec![
            to_world(x0, y0),
            to_world(x1, y0),
            to_world(x1, y1),
            to_world(x0, y1),
        ]
    };

    [
        // +X spoke (from -half_w to +reach_pos_x so spokes meet cleanly at pad center)
        make_rect(-half_w, -half_w, reach_pos_x, half_w),
        // -X spoke
        make_rect(-reach_neg_x, -half_w, half_w, half_w),
        // +Y spoke
        make_rect(-half_w, -half_w, half_w, reach_pos_y),
        // -Y spoke
        make_rect(-half_w, -reach_neg_y, half_w, half_w),
    ]
}
