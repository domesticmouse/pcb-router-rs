//! Exact-integer (`i64`) polygon boolean, offsetting, and conservative halo primitives
//! backed by `i_overlay` (`MathMode::Integer`).

use std::f64::consts::PI;

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{ContourDirection, IntOverlayOptions, Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::angle::Angle;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShape, IntShapes};
use i_overlay::mesh::int::arc::ArcOptions;
use i_overlay::mesh::int::outline::offset::IntOutlineOffset;
use i_overlay::mesh::int::style::{IntLineJoin, IntOutlineStyle};
use i_overlay::mesh::math::MathMode;
use pcb_core::{Board, FilledPolygon, Nm, Pad, PadShape, Point, Polygon, Rect, Track, Via};

use crate::PourError;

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
        max_step: Angle::from_bits(1 << 27),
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
    if poly.vertices.len() < 3 {
        return None;
    }
    let area2 = poly.twice_signed_area_i128();
    if area2 == 0 {
        return None;
    }
    let mut pts: IntContour<i64> = poly.vertices.iter().copied().map(to_int_point).collect();
    if area2 < 0 {
        pts.reverse();
    }
    Some(pts)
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

/// Validate that all board, zone, track, and via coordinates — including their worst-case
/// clearance/offset expansions — stay strictly inside `i_overlay`'s `[-2^62, 2^62 - 1]` range.
pub fn validate_board_coordinates(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
) -> Result<(), PourError> {
    let mut max_expand: i128 = i128::from(board.rules.clearance.0.abs())
        .max(i128::from(board.rules.effective_min_clearance().0.abs()))
        .max(i128::from(board.rules.edge_clearance.0.abs()));

    for net in &board.nets {
        if let Some(c) = net.clearance {
            max_expand = max_expand.max(i128::from(c.0.abs()));
        }
    }
    for zone in &board.zones {
        max_expand = max_expand
            .max(i128::from(zone.clearance.0.abs()))
            .max(i128::from(zone.min_thickness.0.abs()))
            .max(i128::from(zone.thermal_gap.0.abs()))
            .max(i128::from(zone.thermal_bridge_width.0.abs()));
    }

    let mut max_feature_radius: i128 = 0;
    for pad in &board.pads {
        max_feature_radius = max_feature_radius.max(i128::from(pad.shape.max_extent().0.abs()));
        if let Some(d) = pad.drill {
            max_feature_radius = max_feature_radius.max(i128::from(d.0.abs()));
        }
    }
    for track in tracks {
        max_feature_radius = max_feature_radius.max(i128::from(track.width.0.abs()));
    }
    for via in vias {
        max_feature_radius = max_feature_radius
            .max(i128::from(via.diameter.0.abs()))
            .max(i128::from(via.drill.0.abs()));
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

/// Union a list of CCW contours into clean hole-aware `IntShapes<i64>`.
pub fn union_contours(contours: &[IntContour<i64>]) -> IntShapes<i64> {
    if contours.is_empty() {
        return Vec::new();
    }
    let cap: usize = contours.iter().map(Vec::len).sum();
    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    for c in contours {
        overlay.add_contour(c, ShapeType::Subject);
    }
    overlay.overlay(OverlayRule::Subject, FillRule::NonZero)
}

/// Boolean union of two `IntShapes<i64>` sets.
pub fn union_shapes(a: &IntShapes<i64>, b: &IntShapes<i64>) -> IntShapes<i64> {
    if a.is_empty() {
        return b.clone();
    }
    if b.is_empty() {
        return a.clone();
    }
    let mut overlay =
        Overlay::from_subj_and_clip_custom(a, b, overlay_options(), Default::default());
    overlay.overlay(OverlayRule::Union, FillRule::NonZero)
}

/// Boolean union of an `IntShapes<i64>` set and a list of CCW contours.
pub fn union_shapes_and_contours(
    subj: &IntShapes<i64>,
    contours: &[IntContour<i64>],
) -> IntShapes<i64> {
    if contours.is_empty() {
        return subj.clone();
    }
    if subj.is_empty() {
        return union_contours(contours);
    }
    let cap: usize = subj.iter().flatten().map(Vec::len).sum::<usize>()
        + contours.iter().map(Vec::len).sum::<usize>();
    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    overlay.add_source(subj, ShapeType::Subject);
    for c in contours {
        overlay.add_contour(c, ShapeType::Clip);
    }
    overlay.overlay(OverlayRule::Union, FillRule::NonZero)
}

/// Boolean intersection of two `IntShapes<i64>` sets.
pub fn intersect_shapes(a: &IntShapes<i64>, b: &IntShapes<i64>) -> IntShapes<i64> {
    if a.is_empty() || b.is_empty() {
        return Vec::new();
    }
    let mut overlay =
        Overlay::from_subj_and_clip_custom(a, b, overlay_options(), Default::default());
    overlay.overlay(OverlayRule::Intersect, FillRule::NonZero)
}

/// Boolean difference `subj \ clip` of two `IntShapes<i64>` sets.
pub fn difference_shapes(subj: &IntShapes<i64>, clip: &IntShapes<i64>) -> IntShapes<i64> {
    if subj.is_empty() || clip.is_empty() {
        return subj.clone();
    }
    let mut overlay =
        Overlay::from_subj_and_clip_custom(subj, clip, overlay_options(), Default::default());
    overlay.overlay(OverlayRule::Difference, FillRule::NonZero)
}

/// Boolean difference `subj \ union(clip_contours)` in a single sweep.
pub fn difference_with_contours(
    subj: &IntShapes<i64>,
    clip_contours: &[IntContour<i64>],
) -> IntShapes<i64> {
    if subj.is_empty() || clip_contours.is_empty() {
        return subj.clone();
    }
    let cap: usize = subj.iter().flatten().map(Vec::len).sum::<usize>()
        + clip_contours.iter().map(Vec::len).sum::<usize>();
    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    overlay.add_source(subj, ShapeType::Subject);
    for c in clip_contours {
        overlay.add_contour(c, ShapeType::Clip);
    }
    overlay.overlay(OverlayRule::Difference, FillRule::NonZero)
}

/// Outward-conservative circumscribed regular `CIRCLE_SIDES`-gon centered at `center`
/// with exact Euclidean clearance radius `radius_nm`.
pub fn circumscribed_circle(center: Point, radius_nm: i64) -> IntContour<i64> {
    let r_v = circumscribed_radius(radius_nm, CIRCLE_SIDES) as f64;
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
        IntPoint::new(center.x.0 + wx.round() as i64, center.y.0 + wy.round() as i64)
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

/// Outward-conservative circumscribed clearance halo for a [`Pad`] inflated by `clearance_nm`.
///
/// Handles all four [`PadShape`] variants and arbitrary `rotation_mdeg`.
pub fn circumscribed_pad_halo(pad: &Pad, clearance_nm: i64) -> IntContour<i64> {
    let c = clearance_nm.max(0);
    match pad.shape {
        PadShape::Circle { diameter } => {
            let r = (diameter.0 + 1) / 2 + c;
            circumscribed_circle(pad.position, r)
        }
        PadShape::Rect { width, height } => {
            circumscribed_round_rect(pad.position, pad.rotation_rad(), width.0, height.0, 0, c)
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => circumscribed_round_rect(
            pad.position,
            pad.rotation_rad(),
            width.0,
            height.0,
            corner_radius.0,
            c,
        ),
        PadShape::Oval { width, height } => {
            let rad = pad.rotation_rad();
            let cos_r = rad.cos();
            let sin_r = rad.sin();
            if width == height {
                let r = (width.0 + 1) / 2 + c;
                return circumscribed_circle(pad.position, r);
            }
            let (half_span_x, half_span_y, minor) = if width > height {
                (((width.0 - height.0) as f64) * 0.5, 0.0, height.0)
            } else {
                (0.0, ((height.0 - width.0) as f64) * 0.5, width.0)
            };
            let rx = half_span_x * cos_r - half_span_y * sin_r;
            let ry = half_span_x * sin_r + half_span_y * cos_r;
            let a = Point::nm(
                pad.position.x.0 - rx.round() as i64,
                pad.position.y.0 - ry.round() as i64,
            );
            let b = Point::nm(
                pad.position.x.0 + rx.round() as i64,
                pad.position.y.0 + ry.round() as i64,
            );
            let r = (minor + 1) / 2 + c;
            circumscribed_capsule(a, b, r)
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

/// Outward-conservative offset of `shapes` by exact Euclidean distance `dist_nm >= 0`,
/// using `i_overlay`'s deterministic `MathMode::Integer` engine and circumscribed arc scaling.
pub fn offset_shapes_outward_conservative(
    shapes: &IntShapes<i64>,
    dist_nm: i64,
) -> Result<IntShapes<i64>, PourError> {
    if shapes.is_empty() || dist_nm <= 0 {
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
    if shapes.is_empty() || dist_nm <= 0 {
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
    let edge_clr = board.rules.edge_clearance.0.max(0);

    let outer_inset: IntShapes<i64> = if let Some(ref poly) = board.outline_polygon {
        let Some(contour) = polygon_to_ccw_contour(poly) else {
            return Ok(Vec::new());
        };
        let outer_shapes: IntShapes<i64> = vec![vec![contour]];
        offset_shapes_inward_conservative(&outer_shapes, edge_clr)?
    } else {
        let shrunk = Rect {
            min: Point::nm(board.outline.min.x.0 + edge_clr, board.outline.min.y.0 + edge_clr),
            max: Point::nm(board.outline.max.x.0 - edge_clr, board.outline.max.y.0 - edge_clr),
        };
        match rect_to_ccw_contour(shrunk) {
            Some(c) => vec![vec![c]],
            None => return Ok(Vec::new()),
        }
    };

    if outer_inset.is_empty() || board.cutouts.is_empty() {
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

/// Construct the 4 pad-axis **Thermal Relief** spoke rectangles (`+X`, `-X`, `+Y`, `-Y`
/// in pad-local coordinates, rotated by `pad.rotation_mdeg`).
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

    let (pad_hx, pad_hy) = match pad.shape {
        PadShape::Circle { diameter } => {
            let r = (diameter.0 as f64) * 0.5;
            (r, r)
        }
        PadShape::Rect { width, height }
        | PadShape::Oval { width, height }
        | PadShape::RoundRect { width, height, .. } => {
            ((width.0 as f64) * 0.5, (height.0 as f64) * 0.5)
        }
    };

    let gap_circ = circumscribed_radius(thermal_gap.0.max(0), CIRCLE_SIDES) as f64;
    // Extend past the thermal void by at least half the min_thickness + 50 um so the spoke
    // bridges cleanly into the surrounding opened pour even near rounded erosion corners.
    let overlap = ((min_thickness.0 / 2).max(50_000)) as f64;
    let reach_x = pad_hx + gap_circ + overlap;
    let reach_y = pad_hy + gap_circ + overlap;

    let rad = pad.rotation_rad();
    let cos_r = rad.cos();
    let sin_r = rad.sin();
    let to_world = |lx: f64, ly: f64| -> IntPoint<i64> {
        let wx = lx * cos_r - ly * sin_r;
        let wy = lx * sin_r + ly * cos_r;
        IntPoint::new(
            pad.position.x.0 + wx.round() as i64,
            pad.position.y.0 + wy.round() as i64,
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
        // +X spoke (from -half_w to +reach_x so spokes meet cleanly at pad center)
        make_rect(-half_w, -half_w, reach_x, half_w),
        // -X spoke
        make_rect(-reach_x, -half_w, half_w, half_w),
        // +Y spoke
        make_rect(-half_w, -half_w, half_w, reach_y),
        // -Y spoke
        make_rect(-half_w, -reach_y, half_w, half_w),
    ]
}
