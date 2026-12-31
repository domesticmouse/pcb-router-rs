//! Exact-integer (`i64`) polygon boolean, offsetting, and conservative halo primitives
//! backed by `i_overlay` (`MathMode::Integer`).

mod boolean;
mod halo;
mod offset;
mod polylabel;
#[cfg(test)]
mod tests;

use std::f64::consts::PI;

use i_overlay::core::overlay::{ContourDirection, IntOverlayOptions};
use i_overlay::i_float::int::angle::Angle;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShape, IntShapes};
use i_overlay::mesh::int::arc::ArcOptions;
use pcb_core::{Board, FilledPolygon, Point, Polygon, Rect, Track, Via};

use crate::PourError;

pub(crate) use boolean::{IntBbox, union_all_shapes};
pub use boolean::{
    difference_shapes, difference_with_contours, intersect_shapes, union_contours, union_shapes,
    union_shapes_and_contours,
};
pub(crate) use halo::push_pad_halo;
pub use halo::{
    circumscribed_capsule, circumscribed_circle, circumscribed_pad_drill_halo,
    circumscribed_pad_halo, circumscribed_pad_halo_shapes, circumscribed_track_halo,
    circumscribed_via_halo,
};
pub(crate) use offset::default_thermal_spoke_angle_rad;
pub use offset::{
    board_substrate_inset, board_substrate_inset_by, morphological_opening,
    offset_shapes_inward_conservative, offset_shapes_outward_conservative, thermal_spokes_for_pad,
};
pub use polylabel::max_margin_interior_point;

/// Inclusive minimum safe coordinate for `i_overlay`'s `i64` engine (`-2^62 nm`).
pub const MIN_SAFE_COORD_NM: i64 = -(1_i64 << 62);

/// Inclusive maximum safe coordinate for `i_overlay`'s `i64` engine (`2^62 - 1 nm`).
pub const MAX_SAFE_COORD_NM: i64 = (1_i64 << 62) - 1;

/// Number of polygon sides used for circumscribed circular halos and capsule end-caps.
///
/// With 32 sides (`1 / cos(π/32) ≈ 1.00484`), chord midpoints stay strictly outside
/// the exact Euclidean clearance circle with `< 0.5%` radial over-approximation.
pub const CIRCLE_SIDES: usize = 32;

/// Extra integer rounding safety margin (in nanometers) added to circumscribed radii
/// so rounding each vertex to `i64` (`<= sqrt(2)/2 ≈ 0.71 nm` radial shift) never
/// undercuts exact Euclidean clearance.
const ROUNDING_MARGIN_NM: i64 = 16;

/// Canonical `i_overlay` extraction options per ADR-0006 (`ogc: true`, `min_output_area: 1`,
/// CCW outer boundaries, CW interior holes).
#[inline]
pub fn overlay_options() -> IntOverlayOptions<u128> {
    IntOverlayOptions {
        preserve_input_collinear: false,
        output_direction: ContourDirection::CounterClockwise,
        preserve_output_collinear: false,
        min_output_area: 1,
        ogc: true,
    }
}

/// Deterministic integer arc options matching `CIRCLE_SIDES` (`1/32` turn = `11.25°`).
#[inline]
fn arc_options() -> ArcOptions {
    ArcOptions {
        // 1 << 27 = 1/32 of a full 2^32 turn (11.25°), matching CIRCLE_SIDES.
        max_step: Angle::from_bits(0x0800_0000),
        rotation_precision: 16,
    }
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
    r_circ.saturating_add(ROUNDING_MARGIN_NM)
}

/// Safe `ceil(v / 2)` for non-negative nanometer dimensions (`0` for `v <= 0`), without
/// overflowing `i64::MAX`.
#[inline]
pub(crate) const fn ceil_half_i64(v: i64) -> i64 {
    if v <= 0 { 0 } else { v / 2 + (v % 2) }
}

/// Conservative outer copper radius in nm for a via emitted on `net_id`.
#[inline]
pub(crate) fn effective_via_copper_radius_nm(board: &Board, net_id: pcb_core::NetId) -> i64 {
    ceil_half_i64(
        board
            .effective_via_diameter(net_id)
            .max(board.effective_via_drill(net_id))
            .0,
    )
}

/// Convert a [`Point`] to an `i_overlay` [`IntPoint<i64>`].
#[inline]
pub const fn to_int_point(p: Point) -> IntPoint<i64> {
    IntPoint { x: p.x.0, y: p.y.0 }
}

/// Convert an `i_overlay` [`IntPoint<i64>`] to a [`Point`].
#[inline]
pub const fn from_int_point(p: IntPoint<i64>) -> Point {
    Point::nm(p.x, p.y)
}

/// Convert a [`Rect`] to a CCW 4-vertex `IntContour<i64>`, returning `None` if degenerate.
pub fn rect_to_ccw_contour(r: Rect) -> Option<IntContour<i64>> {
    if r.min.x >= r.max.x || r.min.y >= r.max.y {
        return None;
    }
    Some(vec![
        IntPoint::new(r.min.x.0, r.min.y.0),
        IntPoint::new(r.max.x.0, r.min.y.0),
        IntPoint::new(r.max.x.0, r.max.y.0),
        IntPoint::new(r.min.x.0, r.max.y.0),
    ])
}

/// Convert a [`Polygon`] to a CCW `IntContour<i64>`, normalizing winding and skipping
/// degenerate (`< 3` vertices or zero area) polygons.
pub fn polygon_to_ccw_contour(poly: &Polygon) -> Option<IntContour<i64>> {
    match poly.twice_signed_area_i128().cmp(&0) {
        std::cmp::Ordering::Equal => None,
        std::cmp::Ordering::Greater => {
            Some(poly.vertices.iter().copied().map(to_int_point).collect())
        }
        std::cmp::Ordering::Less => Some(
            poly.vertices
                .iter()
                .rev()
                .copied()
                .map(to_int_point)
                .collect(),
        ),
    }
}

/// Convert an `IntShape<i64>` (index 0 = CCW outer, indices `1..` = CW holes) to a
/// hole-aware [`FilledPolygon`].
pub fn int_shape_to_filled_polygon(shape: &IntShape<i64>) -> Option<FilledPolygon> {
    let outer_ring = shape.first()?;
    if outer_ring.len() < 3 {
        return None;
    }
    let outer = Polygon::new(outer_ring.iter().copied().map(from_int_point).collect());
    let holes = shape[1..]
        .iter()
        .filter(|h| h.len() >= 3)
        .map(|h| Polygon::new(h.iter().copied().map(from_int_point).collect()))
        .collect();
    Some(FilledPolygon::new(outer, holes))
}

/// Convert `IntShapes<i64>` into a `Vec<FilledPolygon>`.
pub fn int_shapes_to_filled_polygons(shapes: &IntShapes<i64>) -> Vec<FilledPolygon> {
    shapes
        .iter()
        .filter_map(int_shape_to_filled_polygon)
        .collect()
}

/// Convert a [`FilledPolygon`] into an `i_overlay` `IntShape<i64>` (index 0 = CCW outer,
/// indices `1..` = CW interior holes).
pub fn filled_polygon_to_int_shape(poly: &FilledPolygon) -> Option<IntShape<i64>> {
    let outer = polygon_to_ccw_contour(&poly.outer)?;
    let mut shape = Vec::with_capacity(1 + poly.holes.len());
    shape.push(outer);
    for hole in &poly.holes {
        if let Some(mut cw) = polygon_to_ccw_contour(hole) {
            cw.reverse();
            shape.push(cw);
        }
    }
    Some(shape)
}

/// Validate that all board, zone, track, and via coordinates — including their worst-case
/// clearance/offset expansions — stay strictly inside `i_overlay`'s `[-2^62, 2^62 - 1]` range.
pub fn validate_board_coordinates(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
) -> Result<(), PourError> {
    let mut max_expand: i128 = i128::from(board.rules.clearance.0)
        .abs()
        .max(i128::from(board.rules.effective_min_clearance().0).abs())
        .max(i128::from(board.rules.edge_clearance.0).abs());

    for net in &board.nets {
        if let Some(c) = net.clearance {
            max_expand = max_expand.max(i128::from(c.0).abs());
        }
        if let Some(vd) = net.via_diameter {
            max_expand = max_expand.max(i128::from(vd.0).abs());
        }
        if let Some(vdr) = net.via_drill {
            max_expand = max_expand.max(i128::from(vdr.0).abs());
        }
    }
    for zone in &board.zones {
        max_expand = max_expand
            .max(i128::from(zone.clearance.0).abs())
            .max(i128::from(zone.min_thickness.0).abs())
            .max(i128::from(zone.thermal_gap.0).abs())
            .max(i128::from(zone.thermal_bridge_width.0).abs());
    }

    let mut max_feature_radius: i128 = 0;
    for pad in &board.pads {
        max_feature_radius = max_feature_radius.max(i128::from(pad.shape.max_extent().0).abs());
        if let Some(d) = pad.drill {
            max_feature_radius = max_feature_radius.max(i128::from(d.max_extent().0).abs());
        }
    }
    for cg in &board.copper_graphics {
        if let pcb_core::CopperGraphicShape::Segment { width, .. } = cg.shape {
            max_feature_radius = max_feature_radius.max(i128::from(width.0).abs());
        }
    }
    for track in tracks {
        max_feature_radius = max_feature_radius.max(i128::from(track.width.0).abs());
    }
    for via in vias {
        max_feature_radius = max_feature_radius
            .max(i128::from(via.diameter.0).abs())
            .max(i128::from(via.drill.0).abs());
    }

    // Conservative expansion budget (2x for circumscribed factor + rounding + spoke reach).
    let margin: i128 = max_expand
        .saturating_add(max_feature_radius)
        .saturating_mul(2)
        .saturating_add(1_000_000);

    let check_pt = |p: Point, ctx: &str| -> Result<(), PourError> {
        let min_safe = i128::from(MIN_SAFE_COORD_NM);
        let max_safe = i128::from(MAX_SAFE_COORD_NM);
        let x = i128::from(p.x.0);
        let y = i128::from(p.y.0);
        if x.saturating_sub(margin) < min_safe
            || x.saturating_add(margin) > max_safe
            || y.saturating_sub(margin) < min_safe
            || y.saturating_add(margin) > max_safe
        {
            return Err(PourError::CoordinateOutOfRange {
                context: format!("{ctx} at ({}, {}) with margin {margin}", p.x.0, p.y.0),
            });
        }
        Ok(())
    };

    check_pt(board.outline.min, "board.outline.min")?;
    check_pt(board.outline.max, "board.outline.max")?;
    if let Some(ref poly) = board.outline_polygon {
        for &p in &poly.vertices {
            check_pt(p, "board.outline_polygon")?;
        }
    }
    for (ci, cutout) in board.cutouts.iter().enumerate() {
        for &p in &cutout.vertices {
            check_pt(p, &format!("board.cutouts[{ci}]"))?;
        }
    }
    for ko in &board.keepouts {
        check_pt(ko.rect.min, &format!("keepout '{}'", ko.name))?;
        check_pt(ko.rect.max, &format!("keepout '{}'", ko.name))?;
        if let Some(ref poly) = ko.polygon {
            for &p in &poly.vertices {
                check_pt(p, &format!("keepout '{}'", ko.name))?;
            }
        }
    }
    for pad in &board.pads {
        check_pt(pad.position, &format!("pad '{}'", pad.name))?;
    }
    for (cgi, cg) in board.copper_graphics.iter().enumerate() {
        match &cg.shape {
            pcb_core::CopperGraphicShape::Segment { start, end, .. } => {
                check_pt(*start, &format!("board.copper_graphics[{cgi}].start"))?;
                check_pt(*end, &format!("board.copper_graphics[{cgi}].end"))?;
            }
            pcb_core::CopperGraphicShape::Polygon(poly) => {
                for &p in &poly.vertices {
                    check_pt(p, &format!("board.copper_graphics[{cgi}]"))?;
                }
            }
        }
    }
    for (zi, zone) in board.zones.iter().enumerate() {
        for &p in &zone.outline.vertices {
            check_pt(p, &format!("board.zones[{zi}]"))?;
        }
    }
    for (ti, track) in tracks.iter().enumerate() {
        check_pt(track.start, &format!("track#{ti}.start"))?;
        check_pt(track.end, &format!("track#{ti}.end"))?;
    }
    for (vi, via) in vias.iter().enumerate() {
        check_pt(via.position, &format!("via#{vi}"))?;
    }

    Ok(())
}

/// Pad-local half-extents `(neg_x, pos_x, neg_y, pos_y)` in nanometers for a [`pcb_core::PadShape`].
pub(crate) fn pad_local_half_extents(shape: &pcb_core::PadShape) -> (f64, f64, f64, f64) {
    match shape {
        pcb_core::PadShape::Circle { diameter } => {
            let r = (diameter.0 as f64) * 0.5;
            (r, r, r, r)
        }
        pcb_core::PadShape::Rect { width, height }
        | pcb_core::PadShape::Oval { width, height }
        | pcb_core::PadShape::RoundRect { width, height, .. } => {
            let hx = (width.0 as f64) * 0.5;
            let hy = (height.0 as f64) * 0.5;
            (hx, hx, hy, hy)
        }
        pcb_core::PadShape::Polygons(_) => {
            let bb = shape.bbox(Point::ORIGIN);
            (
                (-bb.min.x.0 as f64).max(0.0),
                (bb.max.x.0 as f64).max(0.0),
                (-bb.min.y.0 as f64).max(0.0),
                (bb.max.y.0 as f64).max(0.0),
            )
        }
    }
}

/// Exact-integer (`i128`) even-odd ray-casting point-in-contour test (includes boundary).
fn contour_contains_point(contour: &[IntPoint<i64>], pt: IntPoint<i64>) -> bool {
    let n = contour.len();
    if n < 3 {
        return false;
    }
    let px = i128::from(pt.x);
    let py = i128::from(pt.y);
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let a = contour[i];
        let b = contour[j];
        let ax = i128::from(a.x);
        let ay = i128::from(a.y);
        let bx = i128::from(b.x);
        let by = i128::from(b.y);
        let cross = (bx - ax) * (py - ay) - (by - ay) * (px - ax);
        if cross == 0
            && px >= ax.min(bx)
            && px <= ax.max(bx)
            && py >= ay.min(by)
            && py <= ay.max(by)
        {
            return true;
        }
        if (ay > py) != (by > py) {
            let dy = by - ay;
            let lhs = (px - ax) * dy;
            let rhs = (py - ay) * (bx - ax);
            let crosses = if dy > 0 { lhs < rhs } else { lhs > rhs };
            if crosses {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Exact-integer point containment test against hole-aware `IntShape<i64>` polygons.
pub(crate) fn int_shapes_contains_point(shapes: &[IntShape<i64>], pt: IntPoint<i64>) -> bool {
    for shape in shapes {
        if let Some(outer) = shape.first()
            && contour_contains_point(outer, pt)
            && !shape[1..]
                .iter()
                .any(|hole| contour_contains_point(hole, pt))
        {
            return true;
        }
    }
    false
}
