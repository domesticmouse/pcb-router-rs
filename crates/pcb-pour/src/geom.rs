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

/// Batch boolean union of multiple normalized `IntShapes<i64>` sets in a single `i_overlay`
/// sweep (`OverlayRule::Subject` / `FillRule::NonZero`).
pub(crate) fn union_all_shapes(shapes: &[IntShapes<i64>]) -> IntShapes<i64> {
    let mut first_non_empty: Option<&IntShapes<i64>> = None;
    let mut non_empty_count = 0usize;
    let mut cap = 0usize;
    for s in shapes {
        if s.is_empty() {
            continue;
        }
        if first_non_empty.is_none() {
            first_non_empty = Some(s);
        }
        non_empty_count += 1;
        for shape in s {
            for contour in shape {
                cap = cap.saturating_add(contour.len());
            }
        }
    }
    if non_empty_count == 0 {
        return Vec::new();
    }
    if non_empty_count == 1 {
        return first_non_empty.unwrap().clone();
    }
    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    for s in shapes {
        for shape in s {
            for contour in shape {
                overlay.add_contour(contour, ShapeType::Subject);
            }
        }
    }
    overlay.overlay(OverlayRule::Subject, FillRule::NonZero)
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
    let cap: usize = subj
        .iter()
        .flatten()
        .map(Vec::len)
        .sum::<usize>()
        .saturating_add(contours.iter().map(Vec::len).sum::<usize>());
    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    overlay.add_source(subj, ShapeType::Subject);
    for c in contours {
        overlay.add_contour(c, ShapeType::Clip);
    }
    overlay.overlay(OverlayRule::Union, FillRule::NonZero)
}

/// Axis-aligned integer bounding box for exact conservative broadphase culling of `i_overlay`
/// contours and shapes.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct IntBbox {
    pub(crate) min_x: i64,
    pub(crate) min_y: i64,
    pub(crate) max_x: i64,
    pub(crate) max_y: i64,
}

impl IntBbox {
    /// Compute the tight AABB of a contour, returning `None` if empty.
    #[inline]
    pub(crate) fn from_contour(contour: &IntContour<i64>) -> Option<Self> {
        let first = *contour.first()?;
        let mut min_x = first.x;
        let mut min_y = first.y;
        let mut max_x = first.x;
        let mut max_y = first.y;
        for &p in &contour[1..] {
            min_x = min_x.min(p.x);
            min_y = min_y.min(p.y);
            max_x = max_x.max(p.x);
            max_y = max_y.max(p.y);
        }
        Some(Self {
            min_x,
            min_y,
            max_x,
            max_y,
        })
    }

    /// Compute the AABB of a valid `IntShape` (using its outer contour `shape[0]`).
    #[inline]
    pub(crate) fn from_shape(shape: &IntShape<i64>) -> Option<Self> {
        shape.first().and_then(Self::from_contour)
    }

    /// Compute the union AABB of all outer contours in `shapes`.
    pub(crate) fn from_shapes(shapes: &IntShapes<i64>) -> Option<Self> {
        let mut acc: Option<Self> = None;
        for shape in shapes {
            if let Some(bb) = Self::from_shape(shape) {
                acc = Some(match acc {
                    Some(cur) => cur.union(bb),
                    None => bb,
                });
            }
        }
        acc
    }

    /// Union of two bounding boxes.
    #[inline]
    pub(crate) fn union(self, other: Self) -> Self {
        Self {
            min_x: self.min_x.min(other.min_x),
            min_y: self.min_y.min(other.min_y),
            max_x: self.max_x.max(other.max_x),
            max_y: self.max_y.max(other.max_y),
        }
    }

    /// Inclusive AABB overlap test (returns `true` even on boundary contact).
    #[inline]
    pub(crate) fn intersects(self, other: Self) -> bool {
        self.min_x <= other.max_x
            && self.max_x >= other.min_x
            && self.min_y <= other.max_y
            && self.max_y >= other.min_y
    }

    /// Expand each side outward by `margin >= 0` with saturation.
    #[inline]
    pub(crate) fn expand(self, margin: i64) -> Self {
        let m = margin.max(0);
        Self {
            min_x: self.min_x.saturating_sub(m),
            min_y: self.min_y.saturating_sub(m),
            max_x: self.max_x.saturating_add(m),
            max_y: self.max_y.saturating_add(m),
        }
    }

    /// Convert to a CCW 4-vertex contour, returning `None` if degenerate.
    #[inline]
    pub(crate) fn to_ccw_contour(self) -> Option<IntContour<i64>> {
        if self.min_x >= self.max_x || self.min_y >= self.max_y {
            return None;
        }
        Some(vec![
            IntPoint::new(self.min_x, self.min_y),
            IntPoint::new(self.max_x, self.min_y),
            IntPoint::new(self.max_x, self.max_y),
            IntPoint::new(self.min_x, self.max_y),
        ])
    }
}

/// Boolean intersection of two `IntShapes<i64>` sets.
///
/// Uses exact inclusive AABB culling to skip shapes and interior holes that cannot overlap the
/// opposing operand's bounding box, preserving bit-identical intersection geometry.
pub fn intersect_shapes(a: &IntShapes<i64>, b: &IntShapes<i64>) -> IntShapes<i64> {
    let (Some(bb_a), Some(bb_b)) = (IntBbox::from_shapes(a), IntBbox::from_shapes(b)) else {
        return Vec::new();
    };
    if !bb_a.intersects(bb_b) {
        return Vec::new();
    }

    let mut subj_contours: Vec<&IntContour<i64>> = Vec::new();
    let mut cap = 0usize;
    for shape in a {
        let Some(outer) = shape.first() else {
            continue;
        };
        let Some(outer_bb) = IntBbox::from_contour(outer) else {
            continue;
        };
        if !outer_bb.intersects(bb_b) {
            continue;
        }
        subj_contours.push(outer);
        cap = cap.saturating_add(outer.len());
        for hole in &shape[1..] {
            if IntBbox::from_contour(hole).is_some_and(|hbb| hbb.intersects(bb_b)) {
                subj_contours.push(hole);
                cap = cap.saturating_add(hole.len());
            }
        }
    }
    if subj_contours.is_empty() {
        return Vec::new();
    }

    let mut clip_contours: Vec<&IntContour<i64>> = Vec::new();
    for shape in b {
        let Some(outer) = shape.first() else {
            continue;
        };
        let Some(outer_bb) = IntBbox::from_contour(outer) else {
            continue;
        };
        if !outer_bb.intersects(bb_a) {
            continue;
        }
        clip_contours.push(outer);
        cap = cap.saturating_add(outer.len());
        for hole in &shape[1..] {
            if IntBbox::from_contour(hole).is_some_and(|hbb| hbb.intersects(bb_a)) {
                clip_contours.push(hole);
                cap = cap.saturating_add(hole.len());
            }
        }
    }
    if clip_contours.is_empty() {
        return Vec::new();
    }

    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    for c in subj_contours {
        overlay.add_contour(c, ShapeType::Subject);
    }
    for c in clip_contours {
        overlay.add_contour(c, ShapeType::Clip);
    }
    overlay.overlay(OverlayRule::Intersect, FillRule::NonZero)
}

/// Boolean difference `subj \ clip` of two `IntShapes<i64>` sets.
///
/// Uses exact inclusive AABB pre-filtering so subject shapes disjoint from every clip shape
/// pass through untouched without entering the sweep.
pub fn difference_shapes(subj: &IntShapes<i64>, clip: &IntShapes<i64>) -> IntShapes<i64> {
    if subj.is_empty() {
        return Vec::new();
    }
    if clip.is_empty() {
        return subj.clone();
    }

    let mut clip_bboxes: Vec<(&IntShape<i64>, IntBbox)> = Vec::with_capacity(clip.len());
    let mut clip_bb: Option<IntBbox> = None;
    for shape in clip {
        if let Some(bb) = IntBbox::from_shape(shape) {
            clip_bb = Some(match clip_bb {
                Some(cur) => cur.union(bb),
                None => bb,
            });
            clip_bboxes.push((shape, bb));
        }
    }
    let Some(clip_bb) = clip_bb else {
        return subj.clone();
    };

    let mut untouched: IntShapes<i64> = Vec::new();
    let mut active_subj: Vec<&IntShape<i64>> = Vec::new();
    let mut active_subj_bb: Option<IntBbox> = None;
    let mut cap = 0usize;

    for shape in subj {
        let Some(sbb) = IntBbox::from_shape(shape) else {
            continue;
        };
        let hits_any_clip =
            sbb.intersects(clip_bb) && clip_bboxes.iter().any(|&(_, cbb)| sbb.intersects(cbb));
        if !hits_any_clip {
            untouched.push(shape.clone());
        } else {
            active_subj.push(shape);
            active_subj_bb = Some(match active_subj_bb {
                Some(cur) => cur.union(sbb),
                None => sbb,
            });
            for c in shape {
                cap = cap.saturating_add(c.len());
            }
        }
    }
    let Some(active_subj_bb) = active_subj_bb else {
        return untouched;
    };

    let mut active_clips: Vec<&IntShape<i64>> = Vec::new();
    for &(shape, cbb) in &clip_bboxes {
        if cbb.intersects(active_subj_bb) {
            active_clips.push(shape);
            for c in shape {
                cap = cap.saturating_add(c.len());
            }
        }
    }

    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    for shape in active_subj {
        for c in shape {
            overlay.add_contour(c, ShapeType::Subject);
        }
    }
    for shape in active_clips {
        for c in shape {
            overlay.add_contour(c, ShapeType::Clip);
        }
    }
    let mut out = overlay.overlay(OverlayRule::Difference, FillRule::NonZero);
    out.extend(untouched);
    out
}

/// Boolean difference `subj \ union(clip_contours)` in a single sweep.
///
/// Shapes in `subj` whose outer bounding box is disjoint from all `clip_contours` pass through
/// untouched without entering the sweep.
pub fn difference_with_contours(
    subj: &IntShapes<i64>,
    clip_contours: &[IntContour<i64>],
) -> IntShapes<i64> {
    if subj.is_empty() {
        return Vec::new();
    }
    if clip_contours.is_empty() {
        return subj.clone();
    }

    let mut clip_bb: Option<IntBbox> = None;
    for c in clip_contours {
        if let Some(bb) = IntBbox::from_contour(c) {
            clip_bb = Some(match clip_bb {
                Some(cur) => cur.union(bb),
                None => bb,
            });
        }
    }
    let Some(clip_bb) = clip_bb else {
        return subj.clone();
    };

    let mut untouched: IntShapes<i64> = Vec::new();
    let mut active_subj: Vec<&IntShape<i64>> = Vec::new();
    let mut active_subj_bb: Option<IntBbox> = None;
    let mut cap = 0usize;

    for shape in subj {
        let Some(sbb) = IntBbox::from_shape(shape) else {
            continue;
        };
        if !sbb.intersects(clip_bb) {
            untouched.push(shape.clone());
        } else {
            active_subj.push(shape);
            active_subj_bb = Some(match active_subj_bb {
                Some(cur) => cur.union(sbb),
                None => sbb,
            });
            for c in shape {
                cap = cap.saturating_add(c.len());
            }
        }
    }
    let Some(active_subj_bb) = active_subj_bb else {
        return untouched;
    };

    let mut active_clips: Vec<&IntContour<i64>> = Vec::new();
    for c in clip_contours {
        if IntBbox::from_contour(c).is_some_and(|bb| bb.intersects(active_subj_bb)) {
            active_clips.push(c);
            cap = cap.saturating_add(c.len());
        }
    }
    if active_clips.is_empty() {
        return subj.clone();
    }

    let mut overlay = Overlay::new_custom(cap, overlay_options(), Default::default());
    for shape in active_subj {
        for c in shape {
            overlay.add_contour(c, ShapeType::Subject);
        }
    }
    for c in active_clips {
        overlay.add_contour(c, ShapeType::Clip);
    }
    let mut out = overlay.overlay(OverlayRule::Difference, FillRule::NonZero);
    out.extend(untouched);
    out
}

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
            let (half_span_x, half_span_y, minor) = match width.cmp(&height) {
                std::cmp::Ordering::Equal => {
                    let r = (width.0 + 1) / 2 + c;
                    return circumscribed_circle(pad.position, r);
                }
                std::cmp::Ordering::Greater => (((width.0 - height.0) as f64) * 0.5, 0.0, height.0),
                std::cmp::Ordering::Less => (0.0, ((height.0 - width.0) as f64) * 0.5, width.0),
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
                board.outline.min.x.0 + edge_clr,
                board.outline.min.y.0 + edge_clr,
            ),
            max: Point::nm(
                board.outline.max.x.0 - edge_clr,
                board.outline.max.y.0 - edge_clr,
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

/// Signed Euclidean distance (in nm) from `pt` to an indexed [`FilledPolygon`]'s boundary:
/// positive when strictly inside `outer \ union(holes)`, zero on boundary, negative outside.
///
/// Uses `IndexedFilledPolygon`'s AABB tree with an expanding search window (`O(log V)`).
fn signed_distance_to_indexed_poly(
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

fn max_margin_interior_point_for_shape(shape: &IntShape<i64>) -> Option<(Point, f64)> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;

    let filled = int_shape_to_filled_polygon(shape)?;
    let indexed = pcb_core::spatial::IndexedFilledPolygon::new(&filled);
    let bb = indexed.bbox()?;
    let min_x = bb.min.x.0;
    let min_y = bb.min.y.0;
    let max_x = bb.max.x.0;
    let max_y = bb.max.y.0;

    let width = max_x.saturating_sub(min_x);
    let height = max_y.saturating_sub(min_y);
    if width <= 0 {
        return None;
    }
    if height <= 0 {
        return None;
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
    let root_h = (side / 2).max(1);
    let (root, root_dist) = eval_cell(
        min_x.saturating_add(root_h),
        min_y.saturating_add(root_h),
        root_h,
        root_h,
    );
    let mut best_pt = Point::nm(root.cx.0, root.cy.0);
    let mut best_dist = root_dist;

    let mut heap = BinaryHeap::new();
    heap.push(root);

    const MAX_POPS: usize = 400;
    for _ in 0..MAX_POPS {
        let Some(cell) = heap.pop() else {
            break;
        };
        if (cell.max_dist_nm as f64) <= best_dist {
            break;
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

    if best_dist > 0.0 {
        Some((best_pt, best_dist))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{DesignRules, Layer, LayerId, LayerRole, LayerSet, NetId, PadId};

    fn minimal_board(outline: Rect) -> Board {
        Board {
            name: "test".into(),
            outline,
            outline_polygon: None,
            cutouts: Vec::new(),
            layers: vec![Layer {
                id: LayerId(0),
                name: "F.Cu".into(),
                role: LayerRole::Signal,
            }],
            nets: Vec::new(),
            pads: Vec::new(),
            keepouts: Vec::new(),
            zones: Vec::new(),
            rules: DesignRules {
                clearance: Nm(0),
                min_clearance: Some(Nm(0)),
                edge_clearance: Nm(0),
                ..DesignRules::default()
            },
        }
    }

    fn make_pad(pos: Point, shape: PadShape, rotation_mdeg: i32) -> Pad {
        Pad {
            id: PadId(0),
            name: "P1".into(),
            net: Some(NetId(0)),
            position: pos,
            shape,
            layers: LayerSet::Single(LayerId(0)),
            drill: None,
            rotation_mdeg,
            zone_connect: None,
        }
    }

    fn contour_bbox(pts: &[IntPoint<i64>]) -> (i64, i64, i64, i64) {
        let mut min_x = i64::MAX;
        let mut max_x = i64::MIN;
        let mut min_y = i64::MAX;
        let mut max_y = i64::MIN;
        for p in pts {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
        (min_x, min_y, max_x, max_y)
    }

    fn square_shape(min_x: i64, min_y: i64, max_x: i64, max_y: i64) -> IntShape<i64> {
        vec![vec![
            IntPoint::new(min_x, min_y),
            IntPoint::new(max_x, min_y),
            IntPoint::new(max_x, max_y),
            IntPoint::new(min_x, max_y),
        ]]
    }

    fn square_with_hole(outer: (i64, i64, i64, i64), hole: (i64, i64, i64, i64)) -> IntShape<i64> {
        vec![
            vec![
                IntPoint::new(outer.0, outer.1),
                IntPoint::new(outer.2, outer.1),
                IntPoint::new(outer.2, outer.3),
                IntPoint::new(outer.0, outer.3),
            ],
            // CW hole
            vec![
                IntPoint::new(hole.0, hole.1),
                IntPoint::new(hole.0, hole.3),
                IntPoint::new(hole.2, hole.3),
                IntPoint::new(hole.2, hole.1),
            ],
        ]
    }

    #[test]
    fn constants_and_arc_options() {
        assert_eq!(MAX_SAFE_COORD_NM, 4_611_686_018_427_387_903);
        assert_eq!(MIN_SAFE_COORD_NM, -4_611_686_018_427_387_904);
        assert_eq!(arc_options().max_step, Angle::from_bits(1 << 27));
        assert_eq!(arc_options().rotation_precision, 16);
    }

    #[test]
    fn rect_polygon_and_shape_conversions() {
        // Degenerate rects: only x invalid, or only y invalid.
        assert!(rect_to_ccw_contour(Rect::new(Point::nm(10, 0), Point::nm(10, 20))).is_none());
        assert!(rect_to_ccw_contour(Rect::new(Point::nm(0, 20), Point::nm(10, 20))).is_none());
        assert!(rect_to_ccw_contour(Rect::new(Point::nm(0, 0), Point::nm(10, 20))).is_some());

        // Polygon conversions: < 3 vertices, collinear, CCW triangle, CW triangle.
        assert!(
            polygon_to_ccw_contour(&Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0)]))
                .is_none()
        );
        let ccw_tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0), Point::nm(0, 10)]);
        let ccw = polygon_to_ccw_contour(&ccw_tri).unwrap();
        assert_eq!(ccw.len(), 3);
        assert_eq!(ccw[0], IntPoint::new(0, 0));
        assert_eq!(ccw[1], IntPoint::new(10, 0));

        let cw_tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(0, 10), Point::nm(10, 0)]);
        let normalized = polygon_to_ccw_contour(&cw_tri).unwrap();
        assert_eq!(
            normalized,
            vec![
                IntPoint::new(10, 0),
                IntPoint::new(0, 10),
                IntPoint::new(0, 0),
            ]
        );

        // int_shape_to_filled_polygon: 2-vertex outer rejected, 3-vertex outer accepted.
        assert!(
            int_shape_to_filled_polygon(&vec![vec![IntPoint::new(0, 0), IntPoint::new(10, 0)]])
                .is_none()
        );
        let filled = int_shape_to_filled_polygon(&vec![ccw]).unwrap();
        assert_eq!(filled.outer.vertices.len(), 3);
    }

    #[test]
    fn validate_board_coordinates_exact_boundaries() {
        // With all clearances 0 and no pads/tracks/vias, margin == 1_000_000.
        let margin: i64 = 1_000_000;
        let min_ok = MIN_SAFE_COORD_NM + margin;
        let max_ok = MAX_SAFE_COORD_NM - margin;

        let ok_board = minimal_board(Rect::new(
            Point::nm(min_ok, min_ok),
            Point::nm(max_ok, max_ok),
        ));
        assert!(validate_board_coordinates(&ok_board, &[], &[]).is_ok());

        // Each coordinate 1 nm past safe bound must fail independently.
        let bad_min_x = minimal_board(Rect::new(Point::nm(min_ok - 1, 0), Point::nm(100, 100)));
        assert!(validate_board_coordinates(&bad_min_x, &[], &[]).is_err());

        let bad_max_x = minimal_board(Rect::new(Point::nm(0, 0), Point::nm(max_ok + 1, 100)));
        assert!(validate_board_coordinates(&bad_max_x, &[], &[]).is_err());

        let bad_min_y = minimal_board(Rect::new(Point::nm(0, min_ok - 1), Point::nm(100, 100)));
        assert!(validate_board_coordinates(&bad_min_y, &[], &[]).is_err());

        let bad_max_y = minimal_board(Rect::new(Point::nm(0, 0), Point::nm(100, max_ok + 1)));
        assert!(validate_board_coordinates(&bad_max_y, &[], &[]).is_err());
    }

    #[test]
    fn circumscribed_circle_and_halos_exact_geometry() {
        // First vertex of circumscribed_circle is at angle +0.5 * step (quadrant 1: x > 0, y > 0).
        let circle = circumscribed_circle(Point::nm(0, 0), 100_000);
        assert_eq!(circle.len(), CIRCLE_SIDES);
        assert!(circle[0].x > 0 && circle[0].y > 0);

        // Circle pad with odd diameter to distinguish (d + 1) / 2 from (d - 1) / 2 and (d * 1) / 2.
        let cpad = make_pad(
            Point::nm(0, 0),
            PadShape::Circle {
                diameter: Nm(100_001),
            },
            0,
        );
        assert_eq!(
            circumscribed_pad_halo(&cpad, 50_000),
            circumscribed_circle(Point::nm(0, 0), 100_001)
        );

        // RoundRect pad with distinct width, height, corner_radius, and clearance.
        let rr_pad = make_pad(
            Point::nm(1_000_000, 2_000_000),
            PadShape::RoundRect {
                width: Nm(800_000),
                height: Nm(400_000),
                corner_radius: Nm(100_000),
            },
            0,
        );
        let rr_halo = circumscribed_pad_halo(&rr_pad, 200_000);
        let (min_x, min_y, max_x, max_y) = contour_bbox(&rr_halo);
        // Expected half-extents: core_hx = 300_000, core_hy = 100_000, r_v = circumscribed_radius(300_000, 32)
        let r_v = circumscribed_radius(300_000, CIRCLE_SIDES);
        assert!((max_x - 1_000_000 - (300_000 + r_v)).abs() < 2_000);
        assert!((1_000_000 - min_x - (300_000 + r_v)).abs() < 2_000);
        assert!((max_y - 2_000_000 - (100_000 + r_v)).abs() < 2_000);
        assert!((2_000_000 - min_y - (100_000 + r_v)).abs() < 2_000);

        // Square oval pad (width == height, odd width).
        let sq_oval = make_pad(
            Point::nm(0, 0),
            PadShape::Oval {
                width: Nm(100_001),
                height: Nm(100_001),
            },
            0,
        );
        assert_eq!(
            circumscribed_pad_halo(&sq_oval, 50_000),
            circumscribed_circle(Point::nm(0, 0), 100_001)
        );

        // Horizontal rotated oval (width > height, 45 deg, odd minor).
        let h_oval = make_pad(
            Point::nm(0, 0),
            PadShape::Oval {
                width: Nm(1_000_001),
                height: Nm(200_001),
            },
            45_000,
        );
        let h_halo = circumscribed_pad_halo(&h_oval, 100_000);
        let half_span = 400_000.0 * std::f64::consts::FRAC_1_SQRT_2;
        let expected_h = circumscribed_capsule(
            Point::nm(-(half_span.round() as i64), -(half_span.round() as i64)),
            Point::nm(half_span.round() as i64, half_span.round() as i64),
            200_001,
        );
        assert_eq!(h_halo, expected_h);

        // Vertical rotated oval (height > width, 30 deg, odd minor).
        let v_oval = make_pad(
            Point::nm(0, 0),
            PadShape::Oval {
                width: Nm(200_001),
                height: Nm(1_000_001),
            },
            30_000,
        );
        let v_halo = circumscribed_pad_halo(&v_oval, 100_000);
        let rad = 30_000_f64.to_radians() / 1000.0;
        let rx = -400_000.0 * rad.sin();
        let ry = 400_000.0 * rad.cos();
        let expected_v = circumscribed_capsule(
            Point::nm(-(rx.round() as i64), -(ry.round() as i64)),
            Point::nm(rx.round() as i64, ry.round() as i64),
            200_001,
        );
        assert_eq!(v_halo, expected_v);

        // Track halo with odd width.
        let tr = Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(0, 0),
            end: Point::nm(500_000, 0),
            width: Nm(100_001),
        };
        assert_eq!(
            circumscribed_track_halo(&tr, 50_000),
            circumscribed_capsule(tr.start, tr.end, 100_001)
        );

        // Via halo with odd diameter.
        let via = Via {
            net: NetId(0),
            position: Point::nm(0, 0),
            diameter: Nm(300_001),
            drill: Nm(150_000),
            start_layer: LayerId(0),
            end_layer: LayerId(0),
        };
        assert_eq!(
            circumscribed_via_halo(&via, 50_000),
            circumscribed_circle(via.position, 200_001)
        );
    }

    #[test]
    fn morphological_opening_preserves_wide_region() {
        let wide = vec![square_shape(0, 0, 1_000_000, 1_000_000)];
        let opened = morphological_opening(&wide, Nm(600_000)).unwrap();
        assert!(!opened.is_empty());
    }

    #[test]
    fn thermal_spokes_unrotated_circle_and_rotated_rect() {
        let cpad = make_pad(
            Point::nm(0, 0),
            PadShape::Circle {
                diameter: Nm(600_000),
            },
            0,
        );
        let spokes = thermal_spokes_for_pad(&cpad, Nm(200_000), Nm(300_000), Nm(200_000));
        let gap_circ = circumscribed_radius(200_000, CIRCLE_SIDES);
        // pad_hx = 300_000, overlap = max(100_000, 50_000) = 100_000, reach = 400_000 + gap_circ
        let reach = 400_000 + gap_circ;
        let half_w = 150_000;
        assert_eq!(contour_bbox(&spokes[0]), (-half_w, -half_w, reach, half_w));
        assert_eq!(contour_bbox(&spokes[1]), (-reach, -half_w, half_w, half_w));
        assert_eq!(contour_bbox(&spokes[2]), (-half_w, -half_w, half_w, reach));
        assert_eq!(contour_bbox(&spokes[3]), (-half_w, -reach, half_w, half_w));

        // Rotated non-square rect pad (45 deg): verify distinct reach_x and reach_y.
        let rpad = make_pad(
            Point::nm(0, 0),
            PadShape::Rect {
                width: Nm(1_000_000),
                height: Nm(400_000),
            },
            45_000,
        );
        let rspokes = thermal_spokes_for_pad(&rpad, Nm(100_000), Nm(200_000), Nm(150_000));
        let gap_r = circumscribed_radius(100_000, CIRCLE_SIDES) as f64;
        let rx = 500_000.0 + gap_r + 75_000.0;
        let ry = 200_000.0 + gap_r + 75_000.0;
        let c45 = std::f64::consts::FRAC_1_SQRT_2;
        // +X spoke tip midpoint is at (rx * c45, rx * c45)
        let max_px = rspokes[0].iter().map(|p| p.x).max().unwrap();
        let max_py = rspokes[0].iter().map(|p| p.y).max().unwrap();
        assert!(((max_px as f64) - (rx + 100_000.0) * c45).abs() <= 2.0);
        assert!(((max_py as f64) - (rx + 100_000.0) * c45).abs() <= 2.0);
        // +Y spoke tip has lx in [-100_000, 100_000], ly = ry -> wx = lx*c45 - ry*c45, wy = lx*c45 + ry*c45
        let min_yx = rspokes[2].iter().map(|p| p.x).min().unwrap();
        let max_yy = rspokes[2].iter().map(|p| p.y).max().unwrap();
        assert!(((min_yx as f64) - (-100_000.0 - ry) * c45).abs() <= 2.0);
        assert!(((max_yy as f64) - (100_000.0 + ry) * c45).abs() <= 2.0);
    }

    #[test]
    fn signed_distance_expanding_window_and_sign() {
        let shape = square_shape(0, 0, 2_000_000, 2_000_000);
        let filled = int_shape_to_filled_polygon(&shape).unwrap();
        let indexed = pcb_core::spatial::IndexedFilledPolygon::new(&filled);

        // Center is 1_000_000 nm from all edges; initial_radius = 250_000 forces window expansion.
        let d_in = signed_distance_to_indexed_poly(
            Point::nm(1_000_000, 1_000_000),
            &indexed,
            250_000,
            3_000_000,
        );
        assert!((d_in - 1_000_000.0).abs() < 1e-6);

        // Outside point must have negative signed distance.
        let d_out = signed_distance_to_indexed_poly(
            Point::nm(-500_000, 1_000_000),
            &indexed,
            250_000,
            3_000_000,
        );
        assert!((d_out + 500_000.0).abs() < 1e-6);
    }

    #[test]
    fn max_margin_interior_point_refinement_and_tie_breaking() {
        // Degenerate / empty shapes return None, including when best_dist == 0.0 exactly.
        assert!(max_margin_interior_point(&Vec::new()).is_none());
        let split_holed = vec![
            vec![
                IntPoint::new(0, 0),
                IntPoint::new(4, 0),
                IntPoint::new(4, 4),
                IntPoint::new(0, 4),
            ],
            // Two CW holes meeting at x = 2 so root (2, 2) lies on boundary with exact dist == 0.0.
            vec![
                IntPoint::new(0, 0),
                IntPoint::new(0, 4),
                IntPoint::new(2, 4),
                IntPoint::new(2, 0),
            ],
            vec![
                IntPoint::new(2, 0),
                IntPoint::new(2, 4),
                IntPoint::new(4, 4),
                IntPoint::new(4, 0),
            ],
        ];
        assert!(max_margin_interior_point_for_shape(&split_holed).is_none());

        // Odd tiny 3x3 square verifies root_h = side / 2 (returns (1, 1), not (2, 2) from side * 2).
        let tiny = square_shape(0, 0, 3, 3);
        assert_eq!(
            max_margin_interior_point_for_shape(&tiny),
            Some((Point::nm(1, 1), 1.0))
        );

        // Connected shape in [0, 4M]^2 where SE child (3M, 1M) sets best_dist = 180k while SW child (1M, 1M)
        // has dist = -848.5k and h = 1M: only `h * SQRT_2` (not `h + SQRT_2` or `h / SQRT_2`) keeps SW unpruned
        // so the larger 200k pocket at [0, 400k]^2 is discovered!
        let corner_pocket = vec![vec![
            IntPoint::new(0, 0),
            IntPoint::new(4_000_000, 0),
            IntPoint::new(4_000_000, 4_000_000),
            IntPoint::new(3_950_000, 4_000_000),
            IntPoint::new(3_950_000, 50_000),
            IntPoint::new(3_180_000, 50_000),
            IntPoint::new(3_180_000, 1_180_000),
            IntPoint::new(2_820_000, 1_180_000),
            IntPoint::new(2_820_000, 820_000),
            IntPoint::new(3_130_000, 820_000),
            IntPoint::new(3_130_000, 50_000),
            IntPoint::new(400_000, 50_000),
            IntPoint::new(400_000, 400_000),
            IntPoint::new(0, 400_000),
        ]];
        let (cp_pt, cp_m) = max_margin_interior_point_for_shape(&corner_pocket).unwrap();
        assert!(
            cp_m > 195_000.0,
            "expected SW 200k pocket, got {cp_m} at {cp_pt:?}"
        );
        assert!(cp_pt.x.0 < 500_000 && cp_pt.y.0 < 500_000);

        // Symmetric holed square: root center is inside the hole, all 4 quadrants tie -> picks (-nh, -nh).
        let sym_holed = square_with_hole(
            (0, 0, 4_000_000, 4_000_000),
            (1_000_000, 1_000_000, 3_000_000, 3_000_000),
        );
        let (pt, margin) = max_margin_interior_point_for_shape(&sym_holed).unwrap();
        let expected_corner_margin = 1_000_000.0 / (1.0 + std::f64::consts::FRAC_1_SQRT_2);
        assert!((margin - expected_corner_margin).abs() < 5_000.0);
        assert!(pt.x.0 < 1_000_000 && pt.y.0 < 1_000_000);

        // Asymmetrically shifted holes forcing the unique maximum into each of the 4 quadrants.
        let cases = [
            // Open pocket in SW (x < 2M, y < 2M)
            ((1_600_000, 1_600_000, 3_800_000, 3_800_000), (true, true)),
            // Open pocket in SE (x > 2M, y < 2M)
            ((200_000, 1_600_000, 2_400_000, 3_800_000), (false, true)),
            // Open pocket in NW (x < 2M, y > 2M)
            ((1_600_000, 200_000, 3_800_000, 2_400_000), (true, false)),
            // Open pocket in NE (x > 2M, y > 2M)
            ((200_000, 200_000, 2_400_000, 2_400_000), (false, false)),
        ];
        for (hole, (expect_low_x, expect_low_y)) in cases {
            let s = square_with_hole((0, 0, 4_000_000, 4_000_000), hole);
            let (p, m) = max_margin_interior_point_for_shape(&s).unwrap();
            assert!(m > 650_000.0, "expected margin > 650um, got {m}");
            assert_eq!(p.x.0 < 2_000_000, expect_low_x);
            assert_eq!(p.y.0 < 2_000_000, expect_low_y);
        }

        // Multi-shape selection: larger margin wins regardless of order.
        let small = square_shape(0, 0, 1_000_000, 1_000_000);
        let big = square_shape(5_000_000, 0, 7_000_000, 2_000_000);
        let (p1, m1) = max_margin_interior_point(&vec![small.clone(), big.clone()]).unwrap();
        assert_eq!(p1, Point::nm(6_000_000, 1_000_000));
        assert!((m1 - 1_000_000.0).abs() < 1.0);
        let (p2, _) = max_margin_interior_point(&vec![big, small.clone()]).unwrap();
        assert_eq!(p2, Point::nm(6_000_000, 1_000_000));

        // Tie-breaking within 1.0 nm: smaller (x, y) wins.
        let right = square_shape(2_000_000, 0, 3_000_000, 1_000_000);
        let (pt_tie, _) = max_margin_interior_point(&vec![right, small.clone()]).unwrap();
        assert_eq!(pt_tie, Point::nm(500_000, 500_000));

        // Margin difference of exactly 1.0 nm: NOT > bm + 1.0, so smaller (x, y) still wins.
        let right_plus_1 = square_shape(2_000_000, 0, 3_000_002, 1_000_002);
        let (pt_exact_1, m_exact_1) =
            max_margin_interior_point(&vec![small.clone(), right_plus_1]).unwrap();
        assert_eq!(pt_exact_1, Point::nm(500_000, 500_000));
        assert!((m_exact_1 - 500_000.0).abs() < 1e-6);

        // Same center point (500k, 500k), diamond margin = 707_107 / sqrt(2) ≈ 500_000.256 (within 1.0 nm):
        // `<` keeps first shape (margin 500_000.0), whereas `<=` would replace it with 500_000.256!
        let d = 707_107;
        let same_center_diamond = vec![vec![
            IntPoint::new(500_000 + d, 500_000),
            IntPoint::new(500_000, 500_000 + d),
            IntPoint::new(500_000 - d, 500_000),
            IntPoint::new(500_000, 500_000 - d),
        ]];
        let (pt_same, m_same) =
            max_margin_interior_point(&vec![small, same_center_diamond]).unwrap();
        assert_eq!(pt_same, Point::nm(500_000, 500_000));
        assert!((m_same - 500_000.0).abs() < 0.05);
    }

    #[test]
    fn int_bbox_and_aabb_culled_booleans_preserve_exact_geometry() {
        let b1 = IntBbox {
            min_x: 0,
            min_y: 0,
            max_x: 100,
            max_y: 200,
        };
        let b2 = IntBbox {
            min_x: 100,
            min_y: 200,
            max_x: 300,
            max_y: 400,
        };
        // Inclusive touching boundary intersects; 1 nm gap on any axis does not.
        assert!(b1.intersects(b2));
        assert!(!b1.intersects(IntBbox {
            min_x: 101,
            min_y: 0,
            max_x: 200,
            max_y: 200,
        }));
        assert!(!b1.intersects(IntBbox {
            min_x: -50,
            min_y: 0,
            max_x: -1,
            max_y: 200,
        }));
        assert!(!b1.intersects(IntBbox {
            min_x: 0,
            min_y: 201,
            max_x: 100,
            max_y: 300,
        }));
        assert!(!b1.intersects(IntBbox {
            min_x: 0,
            min_y: -50,
            max_x: 100,
            max_y: -1,
        }));

        let expanded = b1.expand(10);
        assert_eq!(
            expanded,
            IntBbox {
                min_x: -10,
                min_y: -10,
                max_x: 110,
                max_y: 210,
            }
        );
        assert_eq!(b1.expand(-5), b1);
        assert_eq!(expanded.to_ccw_contour().unwrap().len(), 4);
        assert!(
            IntBbox {
                min_x: 5,
                min_y: 0,
                max_x: 5,
                max_y: 10,
            }
            .to_ccw_contour()
            .is_none()
        );
        assert!(
            IntBbox {
                min_x: 0,
                min_y: 5,
                max_x: 10,
                max_y: 5,
            }
            .to_ccw_contour()
            .is_none()
        );
        assert!(IntBbox::from_contour(&Vec::new()).is_none());

        // `intersect_shapes` with overlapping and non-overlapping holes and disjoint shapes.
        let big_outer = vec![
            IntPoint::new(0, 0),
            IntPoint::new(10_000, 0),
            IntPoint::new(10_000, 10_000),
            IntPoint::new(0, 10_000),
        ];
        let hole_near = vec![
            IntPoint::new(1_000, 1_000),
            IntPoint::new(1_000, 2_000),
            IntPoint::new(2_000, 2_000),
            IntPoint::new(2_000, 1_000),
        ];
        let hole_far = vec![
            IntPoint::new(8_000, 8_000),
            IntPoint::new(8_000, 9_000),
            IntPoint::new(9_000, 9_000),
            IntPoint::new(9_000, 8_000),
        ];
        let far_shape = vec![vec![
            IntPoint::new(20_000, 0),
            IntPoint::new(22_000, 0),
            IntPoint::new(22_000, 2_000),
            IntPoint::new(20_000, 2_000),
        ]];
        let subj = vec![vec![big_outer, hole_near, hole_far], far_shape];
        let clip_near = vec![vec![vec![
            IntPoint::new(500, 500),
            IntPoint::new(3_000, 500),
            IntPoint::new(3_000, 3_000),
            IntPoint::new(500, 3_000),
        ]]];
        let inter = intersect_shapes(&subj, &clip_near);
        assert_eq!(inter.len(), 1);
        // Overlapping `hole_near` must be preserved while `hole_far` and `far_shape` are culled.
        assert_eq!(inter[0].len(), 2);
        let inter_area: u128 = int_shapes_to_filled_polygons(&inter)
            .iter()
            .map(|p| p.area_nm2())
            .sum();
        assert_eq!(inter_area, 2_500 * 2_500 - 1_000 * 1_000);

        // Symmetric operand order produces identical area.
        let inter_rev = intersect_shapes(&clip_near, &subj);
        let inter_rev_area: u128 = int_shapes_to_filled_polygons(&inter_rev)
            .iter()
            .map(|p| p.area_nm2())
            .sum();
        assert_eq!(inter_rev_area, inter_area);

        // Completely disjoint intersection returns empty immediately.
        let clip_disjoint = vec![vec![vec![
            IntPoint::new(50_000, 50_000),
            IntPoint::new(51_000, 50_000),
            IntPoint::new(51_000, 51_000),
            IntPoint::new(50_000, 51_000),
        ]]];
        assert!(intersect_shapes(&subj, &clip_disjoint).is_empty());

        // `difference_with_contours` preserves untouched shapes and skips disjoint clips.
        let s_left = vec![
            IntPoint::new(0, 0),
            IntPoint::new(1_000, 0),
            IntPoint::new(1_000, 1_000),
            IntPoint::new(0, 1_000),
        ];
        let s_right = vec![
            IntPoint::new(5_000, 0),
            IntPoint::new(6_000, 0),
            IntPoint::new(6_000, 1_000),
            IntPoint::new(5_000, 1_000),
        ];
        let cut_left = vec![
            IntPoint::new(0, 0),
            IntPoint::new(500, 0),
            IntPoint::new(500, 1_000),
            IntPoint::new(0, 1_000),
        ];
        let cut_far = vec![
            IntPoint::new(9_000, 0),
            IntPoint::new(9_500, 0),
            IntPoint::new(9_500, 1_000),
            IntPoint::new(9_000, 1_000),
        ];
        let diff = difference_with_contours(
            &vec![vec![s_left.clone()], vec![s_right.clone()]],
            &[cut_left, cut_far.clone()],
        );
        let diff_area: u128 = int_shapes_to_filled_polygons(&diff)
            .iter()
            .map(|p| p.area_nm2())
            .sum();
        assert_eq!(diff_area, 500 * 1_000 + 1_000 * 1_000);

        // Clip wholly disjoint from all subject shapes returns subject unchanged.
        let diff_none = difference_with_contours(&vec![vec![s_left]], &[cut_far]);
        let diff_none_area: u128 = int_shapes_to_filled_polygons(&diff_none)
            .iter()
            .map(|p| p.area_nm2())
            .sum();
        assert_eq!(diff_none_area, 1_000 * 1_000);
    }

    #[test]
    fn difference_shapes_aabb_culling_and_union_all_shapes_equivalence() {
        let mk_sq = |x0: i64, y0: i64, x1: i64, y1: i64| -> IntContour<i64> {
            vec![
                IntPoint::new(x0, y0),
                IntPoint::new(x1, y0),
                IntPoint::new(x1, y1),
                IntPoint::new(x0, y1),
            ]
        };

        // 1. difference_shapes: empty subject / empty clip / wholly disjoint clip / partial overlap.
        let s_left = vec![mk_sq(0, 0, 2_000, 2_000)];
        let s_right = vec![mk_sq(10_000, 0, 12_000, 2_000)];
        let subj = vec![s_left.clone(), s_right.clone()];
        let clip_overlap = vec![vec![mk_sq(1_000, 0, 2_000, 2_000)]];
        let clip_far = vec![vec![mk_sq(50_000, 50_000, 51_000, 51_000)]];

        assert!(difference_shapes(&Vec::new(), &clip_overlap).is_empty());
        assert_eq!(difference_shapes(&subj, &Vec::new()), subj);
        assert_eq!(difference_shapes(&subj, &clip_far), subj);

        // Mixed overlapping + untouched shapes: untouched `s_right` preserved verbatim, `s_left` cut in half.
        let clip_mixed = vec![clip_overlap[0].clone(), clip_far[0].clone()];
        let diff_mixed = difference_shapes(&subj, &clip_mixed);
        let diff_area: u128 = int_shapes_to_filled_polygons(&diff_mixed)
            .iter()
            .map(|p| p.area_nm2())
            .sum();
        assert_eq!(diff_area, 1_000 * 2_000 + 2_000 * 2_000);
        assert!(
            diff_mixed.contains(&s_right),
            "disjoint subject shape must be forwarded untouched"
        );

        // 2. union_all_shapes: 0, 1, and multiple overlapping/hole-bearing shapes match iterative union_shapes.
        assert!(union_all_shapes(&[]).is_empty());
        assert_eq!(
            union_all_shapes(&[vec![s_left.clone()]]),
            vec![s_left.clone()]
        );

        let hole_cw = vec![
            IntPoint::new(500, 500),
            IntPoint::new(500, 1_500),
            IntPoint::new(1_500, 1_500),
            IntPoint::new(1_500, 500),
        ];
        let shape_with_hole = vec![vec![mk_sq(0, 0, 4_000, 4_000), hole_cw]];
        let shape_overlap = vec![vec![mk_sq(3_000, 0, 6_000, 4_000)]];
        let shape_disjoint = vec![vec![mk_sq(10_000, 0, 12_000, 2_000)]];

        let inputs = vec![
            shape_with_hole.clone(),
            shape_overlap.clone(),
            shape_disjoint.clone(),
        ];
        let batched = union_all_shapes(&inputs);
        let mut iterative = union_shapes(&shape_with_hole, &shape_overlap);
        iterative = union_shapes(&iterative, &shape_disjoint);

        let batched_polys = int_shapes_to_filled_polygons(&batched);
        let iterative_polys = int_shapes_to_filled_polygons(&iterative);
        assert_eq!(batched_polys, iterative_polys);
        let total_area: u128 = batched_polys.iter().map(|p| p.area_nm2()).sum();
        assert_eq!(total_area, 6_000 * 4_000 - 1_000 * 1_000 + 2_000 * 2_000);
    }
}
