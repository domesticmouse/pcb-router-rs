//! Exact-integer (`i64`) polygon boolean operations and conservative AABB culling.

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShape, IntShapes};

use super::overlay_options;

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
    pub(crate) fn from_shapes(shapes: &[IntShape<i64>]) -> Option<Self> {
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
pub fn intersect_shapes(a: &[IntShape<i64>], b: &[IntShape<i64>]) -> IntShapes<i64> {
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
