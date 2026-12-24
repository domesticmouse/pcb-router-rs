//! Canonical geometric distance, intersection, and signed board-margin primitives.
//!
//! Every primitive is exposed as a paired scalar/located API backed by shared
//! internal local-space geometry so routers and DRC never drift:
//!
//! - Scalar fast-path (`*_distance_nm` / `*_margin_nm`) returns unrounded `f64`
//!   nanometers, skipping inverse rotation and witness construction for hot loops.
//! - Located queries (`*_closest_nm` / `*_margin_closest_nm`) return
//!   [`ClosestPoints`] (unsigned) or [`SignedMargin`] (signed) with world-space
//!   witness points.
//!
//! Naming follows strict operand ordering:
//! `point < segment < rect < pad < polygon < keepout < outline / board`.

use std::f64::consts::PI;

use crate::board::{Board, Keepout, Pad, PadShape};
use crate::geom::{Point, Polygon, Rect, Segment, orient2d};

/// Result of an unsigned located distance query between `<lhs>` and `<rhs>`.
///
/// `point_a` lies on `<lhs>` and `point_b` lies on `<rhs>`. When
/// `distance_nm == 0.0`, both equal a shared contact, intersection, or interior point.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ClosestPoints {
    /// Non-negative Euclidean distance in nanometers.
    pub distance_nm: f64,
    /// Closest point on `<lhs>`.
    pub point_a: Point,
    /// Closest point on `<rhs>`.
    pub point_b: Point,
}

impl ClosestPoints {
    /// Overflow-safe midpoint between `point_a` and `point_b`.
    #[inline]
    pub const fn midpoint(self) -> Point {
        Point::nm(
            self.point_a.x.0.midpoint(self.point_b.x.0),
            self.point_a.y.0.midpoint(self.point_b.y.0),
        )
    }
}

/// Result of a signed margin query from a copper feature to a board boundary.
///
/// `margin_nm > 0.0` strictly inside the board substrate, `margin_nm == 0.0`
/// when touching or crossing a boundary edge, and `margin_nm < 0.0` when outside
/// the outline or inside a cutout.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SignedMargin {
    /// Signed distance in nanometers.
    pub margin_nm: f64,
    /// Point on the queried feature attaining `margin_nm`.
    pub feature_point: Point,
    /// Closest point on the board outline or cutout boundary.
    pub boundary_point: Point,
}

#[derive(Copy, Clone, Debug)]
struct Vec2 {
    x: f64,
    y: f64,
}

impl Vec2 {
    #[inline]
    const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    #[inline]
    fn from_point(p: Point) -> Self {
        Self {
            x: p.x.0 as f64,
            y: p.y.0 as f64,
        }
    }

    #[inline]
    fn to_point(self) -> Point {
        Point::nm(self.x.round() as i64, self.y.round() as i64)
    }

    #[inline]
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y)
    }

    #[inline]
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y)
    }

    #[inline]
    fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s)
    }

    #[inline]
    fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y
    }

    #[inline]
    fn cross(self, other: Self) -> f64 {
        self.x * other.y - self.y * other.x
    }

    #[inline]
    fn len_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    fn len(self) -> f64 {
        self.len_sq().sqrt()
    }
}

#[derive(Copy, Clone, Debug)]
enum PadRotation {
    Rot0,
    Rot90,
    Rot180,
    Rot270,
    Arbitrary { cos: f64, sin: f64 },
}

/// Local coordinate frame of a pad (origin + rotation), using an exact integer
/// axis-swap fast path for cardinal angles (`0°`, `90°`, `180°`, `270°`) and a
/// single `(sin, cos)` pair for arbitrary rotations.
#[derive(Copy, Clone, Debug)]
struct PadFrame {
    origin: Point,
    rot: PadRotation,
}

impl PadFrame {
    #[inline]
    fn for_pad(pad: &Pad) -> Self {
        let rot = if matches!(pad.shape, PadShape::Circle { .. }) {
            PadRotation::Rot0
        } else {
            match pad.rotation_mdeg.rem_euclid(360_000) {
                0 => PadRotation::Rot0,
                90_000 => PadRotation::Rot90,
                180_000 => PadRotation::Rot180,
                270_000 => PadRotation::Rot270,
                mdeg => {
                    let rad = (mdeg as f64) * PI / 180_000.0;
                    let (sin, cos) = rad.sin_cos();
                    PadRotation::Arbitrary { cos, sin }
                }
            }
        };
        Self {
            origin: pad.position,
            rot,
        }
    }

    /// Transform world point `p` into unrounded pad-local coordinates centered at `origin`.
    #[inline]
    fn world_to_local(self, p: Point) -> Vec2 {
        let dx = p.x.0 - self.origin.x.0;
        let dy = p.y.0 - self.origin.y.0;
        match self.rot {
            PadRotation::Rot0 => Vec2::new(dx as f64, dy as f64),
            PadRotation::Rot90 => Vec2::new(dy as f64, -dx as f64),
            PadRotation::Rot180 => Vec2::new(-dx as f64, -dy as f64),
            PadRotation::Rot270 => Vec2::new(-dy as f64, dx as f64),
            PadRotation::Arbitrary { cos, sin } => {
                let fx = dx as f64;
                let fy = dy as f64;
                Vec2::new(fx * cos + fy * sin, -fx * sin + fy * cos)
            }
        }
    }

    /// Transform pad-local coordinates back to a rounded world `Point`.
    #[inline]
    fn local_to_world(self, local: Vec2) -> Point {
        let world_offset = match self.rot {
            PadRotation::Rot0 => local,
            PadRotation::Rot90 => Vec2::new(-local.y, local.x),
            PadRotation::Rot180 => Vec2::new(-local.x, -local.y),
            PadRotation::Rot270 => Vec2::new(local.y, -local.x),
            PadRotation::Arbitrary { cos, sin } => {
                Vec2::new(local.x * cos - local.y * sin, local.x * sin + local.y * cos)
            }
        };
        Point::nm(
            (self.origin.x.0 as f64 + world_offset.x).round() as i64,
            (self.origin.y.0 as f64 + world_offset.y).round() as i64,
        )
    }
}

/// Unified Minkowski-sum decomposition of a [`PadShape`] centered at `(0, 0)` in pad-local space.
#[derive(Copy, Clone, Debug)]
enum PadCore {
    /// Center point expanded by `radius` (`Circle`).
    Point { radius: f64 },
    /// Axis-aligned box `[-hx, hx] x [-hy, hy]` expanded by `radius` (`Rect`, `RoundRect`).
    Box { hx: f64, hy: f64, radius: f64 },
    /// Capsule core segment `a -> b` expanded by `radius` (`Oval`).
    Capsule { a: Vec2, b: Vec2, radius: f64 },
}

impl PadCore {
    #[inline]
    fn from_shape(shape: PadShape) -> Self {
        match shape {
            PadShape::Circle { diameter } => Self::Point {
                radius: diameter.abs().half_f64(),
            },
            PadShape::Rect { width, height } => Self::Box {
                hx: width.abs().half_f64(),
                hy: height.abs().half_f64(),
                radius: 0.0,
            },
            PadShape::RoundRect {
                width,
                height,
                corner_radius,
            } => {
                let hx = width.abs().half_f64();
                let hy = height.abs().half_f64();
                let radius = (corner_radius.0 as f64).clamp(0.0, hx.min(hy));
                Self::Box {
                    hx: hx - radius,
                    hy: hy - radius,
                    radius,
                }
            }
            PadShape::Oval { width, height } => {
                let w = width.abs().0 as f64;
                let h = height.abs().0 as f64;
                if w >= h {
                    let radius = h * 0.5;
                    let half_span = (w - h) * 0.5;
                    Self::Capsule {
                        a: Vec2::new(-half_span, 0.0),
                        b: Vec2::new(half_span, 0.0),
                        radius,
                    }
                } else {
                    let radius = w * 0.5;
                    let half_span = (h - w) * 0.5;
                    Self::Capsule {
                        a: Vec2::new(0.0, -half_span),
                        b: Vec2::new(0.0, half_span),
                        radius,
                    }
                }
            }
        }
    }

    #[inline]
    fn radius(self) -> f64 {
        match self {
            Self::Point { radius } | Self::Box { radius, .. } | Self::Capsule { radius, .. } => {
                radius
            }
        }
    }

    #[inline]
    fn closest_to_point(self, local_p: Vec2) -> CoreClosest {
        match self {
            Self::Point { .. } => CoreClosest {
                core_dist: local_p.len(),
                local_a: local_p,
                local_core: Vec2::new(0.0, 0.0),
            },
            Self::Box { hx, hy, .. } => {
                let local_core = Vec2::new(local_p.x.clamp(-hx, hx), local_p.y.clamp(-hy, hy));
                CoreClosest {
                    core_dist: local_p.sub(local_core).len(),
                    local_a: local_p,
                    local_core,
                }
            }
            Self::Capsule { a, b, .. } => {
                let (core_dist, local_core) = point_to_segment_f64(local_p, a, b);
                CoreClosest {
                    core_dist,
                    local_a: local_p,
                    local_core,
                }
            }
        }
    }

    #[inline]
    fn closest_to_segment(self, la: Vec2, lb: Vec2) -> CoreClosest {
        match self {
            Self::Point { .. } => {
                let origin = Vec2::new(0.0, 0.0);
                let (core_dist, local_a) = point_to_segment_f64(origin, la, lb);
                CoreClosest {
                    core_dist,
                    local_a,
                    local_core: origin,
                }
            }
            Self::Box { hx, hy, .. } => {
                let (core_dist, local_a, local_core) = segment_to_local_box_f64(la, lb, hx, hy);
                CoreClosest {
                    core_dist,
                    local_a,
                    local_core,
                }
            }
            Self::Capsule { a, b, .. } => {
                let (core_dist, local_a, local_core) = segment_to_segment_f64(la, lb, a, b);
                CoreClosest {
                    core_dist,
                    local_a,
                    local_core,
                }
            }
        }
    }
}

/// Intermediate closest-point witness in pad-local `f64` coordinates before radial expansion.
#[derive(Copy, Clone, Debug)]
struct CoreClosest {
    core_dist: f64,
    local_a: Vec2,
    local_core: Vec2,
}

impl CoreClosest {
    /// Expand the core witness outward by `radius` toward `local_a` and project into world space.
    #[inline]
    fn expand_to_world(self, frame: PadFrame, world_a: Point, radius: f64) -> ClosestPoints {
        if self.core_dist <= radius {
            return ClosestPoints {
                distance_nm: 0.0,
                point_a: world_a,
                point_b: world_a,
            };
        }
        let local_edge = if radius > 0.0 {
            self.local_core.add(
                self.local_a
                    .sub(self.local_core)
                    .scale(radius / self.core_dist),
            )
        } else {
            self.local_core
        };
        ClosestPoints {
            distance_nm: self.core_dist - radius,
            point_a: world_a,
            point_b: frame.local_to_world(local_edge),
        }
    }
}

#[inline]
fn point_to_segment_f64(p: Vec2, a: Vec2, b: Vec2) -> (f64, Vec2) {
    let ab = b.sub(a);
    let len_sq = ab.len_sq();
    if len_sq == 0.0 {
        return (p.sub(a).len(), a);
    }
    let t = (p.sub(a).dot(ab) / len_sq).clamp(0.0, 1.0);
    let closest = a.add(ab.scale(t));
    (p.sub(closest).len(), closest)
}

fn segment_to_segment_f64(a1: Vec2, a2: Vec2, b1: Vec2, b2: Vec2) -> (f64, Vec2, Vec2) {
    let da = a2.sub(a1);
    let db = b2.sub(b1);
    let denom = da.cross(db);
    if denom.abs() > 1e-12 {
        let diff = b1.sub(a1);
        let t = diff.cross(db) / denom;
        let u = diff.cross(da) / denom;
        if (-1e-12..=1.0 + 1e-12).contains(&t) && (-1e-12..=1.0 + 1e-12).contains(&u) {
            let hit = a1.add(da.scale(t.clamp(0.0, 1.0)));
            return (0.0, hit, hit);
        }
    }

    let (d1, q1) = point_to_segment_f64(a1, b1, b2);
    let mut best = (d1, a1, q1);

    let (d2, q2) = point_to_segment_f64(a2, b1, b2);
    if d2 < best.0 {
        best = (d2, a2, q2);
    }

    let (d3, q3) = point_to_segment_f64(b1, a1, a2);
    if d3 < best.0 {
        best = (d3, q3, b1);
    }

    let (d4, q4) = point_to_segment_f64(b2, a1, a2);
    if d4 < best.0 {
        best = (d4, q4, b2);
    }

    best
}

/// Exact `f64` distance from segment `a-b` to axis-aligned box `[-hx, hx] x [-hy, hy]`.
fn segment_to_local_box_f64(a: Vec2, b: Vec2, hx: f64, hy: f64) -> (f64, Vec2, Vec2) {
    if a.x.abs() <= hx && a.y.abs() <= hy {
        return (0.0, a, a);
    }
    if b.x.abs() <= hx && b.y.abs() <= hy {
        return (0.0, b, b);
    }
    let corners = [
        Vec2::new(-hx, -hy),
        Vec2::new(hx, -hy),
        Vec2::new(hx, hy),
        Vec2::new(-hx, hy),
    ];
    let mut best = (f64::INFINITY, a, corners[0]);
    for i in 0..4 {
        let c1 = corners[i];
        let c2 = corners[(i + 1) % 4];
        let cand = segment_to_segment_f64(a, b, c1, c2);
        if cand.0 < best.0 {
            best = cand;
            if cand.0 == 0.0 {
                break;
            }
        }
    }
    best
}

/// Exact integer predicate testing whether closed segments `a` and `b`
/// intersect, returning an approximate intersection point when they do.
pub fn segments_intersect(a: Segment, b: Segment) -> Option<Point> {
    let o1 = orient2d(a.start, a.end, b.start);
    let o2 = orient2d(a.start, a.end, b.end);
    let o3 = orient2d(b.start, b.end, a.start);
    let o4 = orient2d(b.start, b.end, a.end);

    if ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)) {
        let ax = (a.end.x.0 - a.start.x.0) as f64;
        let ay = (a.end.y.0 - a.start.y.0) as f64;
        let bx = (b.end.x.0 - b.start.x.0) as f64;
        let by = (b.end.y.0 - b.start.y.0) as f64;
        let denom = ax * by - ay * bx;
        if denom.abs() > 0.0 {
            let t = (((b.start.x.0 - a.start.x.0) as f64) * by
                - ((b.start.y.0 - a.start.y.0) as f64) * bx)
                / denom;
            let ix = (a.start.x.0 as f64 + t * ax).round() as i64;
            let iy = (a.start.y.0 as f64 + t * ay).round() as i64;
            return Some(Point::nm(ix, iy));
        }
        return Some(a.start);
    }

    if o1 == 0 && a.bbox().contains_point(b.start) {
        return Some(b.start);
    }
    if o2 == 0 && a.bbox().contains_point(b.end) {
        return Some(b.end);
    }
    if o3 == 0 && b.bbox().contains_point(a.start) {
        return Some(a.start);
    }
    if o4 == 0 && b.bbox().contains_point(a.end) {
        return Some(a.end);
    }
    None
}

// ---------------------------------------------------------------------------
// Point <-> Segment
// ---------------------------------------------------------------------------

/// Euclidean distance in nanometers from point `p` to segment `seg`.
#[inline]
pub fn point_to_segment_distance_nm(p: Point, seg: Segment) -> f64 {
    point_to_segment_f64(
        Vec2::from_point(p),
        Vec2::from_point(seg.start),
        Vec2::from_point(seg.end),
    )
    .0
}

/// Closest points between point `p` (`point_a`) and segment `seg` (`point_b`).
#[inline]
pub fn point_to_segment_closest_nm(p: Point, seg: Segment) -> ClosestPoints {
    let (distance_nm, closest) = point_to_segment_f64(
        Vec2::from_point(p),
        Vec2::from_point(seg.start),
        Vec2::from_point(seg.end),
    );
    ClosestPoints {
        distance_nm,
        point_a: p,
        point_b: closest.to_point(),
    }
}

// ---------------------------------------------------------------------------
// Segment <-> Segment
// ---------------------------------------------------------------------------

/// Euclidean distance in nanometers between segments `a` and `b`.
pub fn segment_to_segment_distance_nm(a: Segment, b: Segment) -> f64 {
    if segments_intersect(a, b).is_some() {
        return 0.0;
    }
    point_to_segment_distance_nm(a.start, b)
        .min(point_to_segment_distance_nm(a.end, b))
        .min(point_to_segment_distance_nm(b.start, a))
        .min(point_to_segment_distance_nm(b.end, a))
}

/// Closest points between segment `a` (`point_a`) and segment `b` (`point_b`).
pub fn segment_to_segment_closest_nm(a: Segment, b: Segment) -> ClosestPoints {
    if let Some(hit) = segments_intersect(a, b) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: hit,
            point_b: hit,
        };
    }

    let mut best = point_to_segment_closest_nm(a.start, b);

    let c2 = point_to_segment_closest_nm(a.end, b);
    if c2.distance_nm < best.distance_nm {
        best = c2;
    }

    let c3 = point_to_segment_closest_nm(b.start, a);
    if c3.distance_nm < best.distance_nm {
        best = ClosestPoints {
            distance_nm: c3.distance_nm,
            point_a: c3.point_b,
            point_b: c3.point_a,
        };
    }

    let c4 = point_to_segment_closest_nm(b.end, a);
    if c4.distance_nm < best.distance_nm {
        best = ClosestPoints {
            distance_nm: c4.distance_nm,
            point_a: c4.point_b,
            point_b: c4.point_a,
        };
    }

    best
}

// ---------------------------------------------------------------------------
// Point <-> Rect
// ---------------------------------------------------------------------------

/// Euclidean distance in nanometers from point `p` to axis-aligned rectangle `r` (0 if inside).
#[inline]
pub fn point_to_rect_distance_nm(p: Point, r: Rect) -> f64 {
    point_to_rect_closest_nm(p, r).distance_nm
}

/// Closest points between point `p` (`point_a`) and axis-aligned rectangle `r` (`point_b`).
#[inline]
pub fn point_to_rect_closest_nm(p: Point, r: Rect) -> ClosestPoints {
    let cx = p.x.0.clamp(r.min.x.0, r.max.x.0);
    let cy = p.y.0.clamp(r.min.y.0, r.max.y.0);
    let closest = Point::nm(cx, cy);
    ClosestPoints {
        distance_nm: p.distance_nm(closest),
        point_a: p,
        point_b: closest,
    }
}

// ---------------------------------------------------------------------------
// Segment <-> Rect
// ---------------------------------------------------------------------------

#[inline]
fn rect_edges(r: Rect) -> [Segment; 4] {
    let br = Point::new(r.max.x, r.min.y);
    let tl = Point::new(r.min.x, r.max.y);
    [
        Segment::new(r.min, br),
        Segment::new(br, r.max),
        Segment::new(r.max, tl),
        Segment::new(tl, r.min),
    ]
}

/// Euclidean distance in nanometers from segment `seg` to axis-aligned rectangle `r` (0 if inside/crossing).
pub fn segment_to_rect_distance_nm(seg: Segment, r: Rect) -> f64 {
    if r.contains_point(seg.start) || r.contains_point(seg.end) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for edge in rect_edges(r) {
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

/// Closest points between segment `seg` (`point_a`) and axis-aligned rectangle `r` (`point_b`).
pub fn segment_to_rect_closest_nm(seg: Segment, r: Rect) -> ClosestPoints {
    if r.contains_point(seg.start) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.start,
            point_b: seg.start,
        };
    }
    if r.contains_point(seg.end) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: seg.end,
            point_b: seg.end,
        };
    }

    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: seg.start,
        point_b: r.min,
    };
    for edge in rect_edges(r) {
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
// Point <-> Pad
// ---------------------------------------------------------------------------

/// Edge distance in nanometers from point `p` to `pad`'s copper shape (0 if inside or touching).
pub fn point_to_pad_distance_nm(p: Point, pad: &Pad) -> f64 {
    let frame = PadFrame::for_pad(pad);
    let core = PadCore::from_shape(pad.shape);
    let hit = core.closest_to_point(frame.world_to_local(p));
    (hit.core_dist - core.radius()).max(0.0)
}

/// Closest points between point `p` (`point_a`) and `pad`'s copper boundary (`point_b`).
pub fn point_to_pad_closest_nm(p: Point, pad: &Pad) -> ClosestPoints {
    let frame = PadFrame::for_pad(pad);
    let core = PadCore::from_shape(pad.shape);
    let hit = core.closest_to_point(frame.world_to_local(p));
    hit.expand_to_world(frame, p, core.radius())
}

// ---------------------------------------------------------------------------
// Segment <-> Pad
// ---------------------------------------------------------------------------

/// Centerline-to-pad-edge distance in nanometers from segment `seg` to `pad`'s copper shape
/// (subtract the track's half-width to obtain edge-to-edge clearance).
pub fn segment_to_pad_distance_nm(seg: Segment, pad: &Pad) -> f64 {
    let frame = PadFrame::for_pad(pad);
    let core = PadCore::from_shape(pad.shape);
    let hit = core.closest_to_segment(
        frame.world_to_local(seg.start),
        frame.world_to_local(seg.end),
    );
    (hit.core_dist - core.radius()).max(0.0)
}

/// Closest points between segment `seg` (`point_a`) and `pad`'s copper boundary (`point_b`).
pub fn segment_to_pad_closest_nm(seg: Segment, pad: &Pad) -> ClosestPoints {
    let frame = PadFrame::for_pad(pad);
    let core = PadCore::from_shape(pad.shape);
    let hit = core.closest_to_segment(
        frame.world_to_local(seg.start),
        frame.world_to_local(seg.end),
    );
    let world_a = frame.local_to_world(hit.local_a);
    hit.expand_to_world(frame, world_a, core.radius())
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

// ---------------------------------------------------------------------------
// Signed Outline & Board Margins
// ---------------------------------------------------------------------------

/// Signed distance in nanometers from point `p` to the boundary of rectangular `outline`
/// (`> 0.0` strictly inside, `== 0.0` on boundary, `< 0.0` outside).
#[inline]
pub fn point_to_outline_margin_nm(p: Point, outline: Rect) -> f64 {
    if outline.contains_point(p) {
        let left = (p.x.0 - outline.min.x.0) as f64;
        let right = (outline.max.x.0 - p.x.0) as f64;
        let bottom = (p.y.0 - outline.min.y.0) as f64;
        let top = (outline.max.y.0 - p.y.0) as f64;
        left.min(right).min(bottom).min(top)
    } else {
        -point_to_rect_distance_nm(p, outline)
    }
}

/// Signed margin from point `p` to rectangular `outline` with closest boundary point.
pub fn point_to_outline_margin_closest_nm(p: Point, outline: Rect) -> SignedMargin {
    if !outline.contains_point(p) {
        let cp = point_to_rect_closest_nm(p, outline);
        return SignedMargin {
            margin_nm: -cp.distance_nm,
            feature_point: p,
            boundary_point: cp.point_b,
        };
    }

    let left = p.x.0 - outline.min.x.0;
    let right = outline.max.x.0 - p.x.0;
    let bottom = p.y.0 - outline.min.y.0;
    let top = outline.max.y.0 - p.y.0;

    let min_margin = left.min(right).min(bottom).min(top);
    let boundary_point = if min_margin == left {
        Point::new(outline.min.x, p.y)
    } else if min_margin == right {
        Point::new(outline.max.x, p.y)
    } else if min_margin == bottom {
        Point::new(p.x, outline.min.y)
    } else {
        Point::new(p.x, outline.max.y)
    };
    SignedMargin {
        margin_nm: min_margin as f64,
        feature_point: p,
        boundary_point,
    }
}

/// Signed distance in nanometers from segment `seg` to rectangular `outline`
/// (minimum over the segment, attained at its endpoints by convexity).
#[inline]
pub fn segment_to_outline_margin_nm(seg: Segment, outline: Rect) -> f64 {
    point_to_outline_margin_nm(seg.start, outline).min(point_to_outline_margin_nm(seg.end, outline))
}

/// Signed margin from segment `seg` to rectangular `outline` with feature and boundary witnesses.
#[inline]
pub fn segment_to_outline_margin_closest_nm(seg: Segment, outline: Rect) -> SignedMargin {
    let ma = point_to_outline_margin_closest_nm(seg.start, outline);
    let mb = point_to_outline_margin_closest_nm(seg.end, outline);
    if ma.margin_nm <= mb.margin_nm { ma } else { mb }
}

/// Signed margin in nanometers from point `p` to `board`'s substrate
/// (`outline_polygon` or `outline`, plus all `cutouts`).
///
/// Positive strictly inside the board substrate, zero on a boundary edge,
/// and negative outside the outline or inside a cutout.
pub fn point_to_board_margin_nm(p: Point, board: &Board) -> f64 {
    let mut margin = if let Some(poly) = &board.outline_polygon {
        let d = point_to_polygon_boundary_distance_nm(p, poly);
        if poly.contains_point(p) { d } else { -d }
    } else {
        point_to_outline_margin_nm(p, board.outline)
    };

    for cutout in &board.cutouts {
        let d = point_to_polygon_boundary_distance_nm(p, cutout);
        let signed = if cutout.contains_point(p) { -d } else { d };
        if signed < margin {
            margin = signed;
        }
    }
    margin
}

/// Signed margin from point `p` to `board`'s substrate with boundary witness point.
pub fn point_to_board_margin_closest_nm(p: Point, board: &Board) -> SignedMargin {
    let mut best = if let Some(poly) = &board.outline_polygon {
        let cp = point_to_polygon_boundary_closest_nm(p, poly);
        let margin_nm = if poly.contains_point(p) {
            cp.distance_nm
        } else {
            -cp.distance_nm
        };
        SignedMargin {
            margin_nm,
            feature_point: p,
            boundary_point: cp.point_b,
        }
    } else {
        point_to_outline_margin_closest_nm(p, board.outline)
    };

    for cutout in &board.cutouts {
        let cp = point_to_polygon_boundary_closest_nm(p, cutout);
        let signed = if cutout.contains_point(p) {
            -cp.distance_nm
        } else {
            cp.distance_nm
        };
        if signed < best.margin_nm {
            best = SignedMargin {
                margin_nm: signed,
                feature_point: p,
                boundary_point: cp.point_b,
            };
        }
    }
    best
}

/// Signed margin in nanometers from segment `seg` to `board`'s substrate
/// (`outline_polygon` or `outline`, plus all `cutouts`).
///
/// Contract:
/// - `> 0.0` when the entire segment lies strictly inside the board substrate,
/// - `== 0.0` when touching or crossing an outline/cutout boundary with both endpoints inside,
/// - `< 0.0` when at least one endpoint lies outside the outline or inside a cutout.
pub fn segment_to_board_margin_nm(seg: Segment, board: &Board) -> f64 {
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        return segment_to_outline_margin_nm(seg, board.outline);
    }

    let mut margin =
        point_to_board_margin_nm(seg.start, board).min(point_to_board_margin_nm(seg.end, board));

    for poly in board.outline_polygon.iter().chain(&board.cutouts) {
        for edge in poly.edges() {
            let d = segment_to_segment_distance_nm(seg, edge);
            if d < margin {
                margin = d;
            }
        }
    }
    margin
}

/// Signed margin from segment `seg` to `board`'s substrate with feature and boundary witnesses.
///
/// Preserves the exact same sign contract as [`segment_to_board_margin_nm`].
pub fn segment_to_board_margin_closest_nm(seg: Segment, board: &Board) -> SignedMargin {
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        return segment_to_outline_margin_closest_nm(seg, board.outline);
    }

    let ma = point_to_board_margin_closest_nm(seg.start, board);
    let mb = point_to_board_margin_closest_nm(seg.end, board);
    let mut best = if ma.margin_nm <= mb.margin_nm { ma } else { mb };

    for poly in board.outline_polygon.iter().chain(&board.cutouts) {
        for edge in poly.edges() {
            let cp = segment_to_segment_closest_nm(seg, edge);
            if cp.distance_nm < best.margin_nm {
                best = SignedMargin {
                    margin_nm: cp.distance_nm,
                    feature_point: cp.point_a,
                    boundary_point: cp.point_b,
                };
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{LayerSet, Pad, PadShape};
    use crate::ids::{LayerId, PadId};
    use crate::units::Nm;

    fn make_pad(position: Point, shape: PadShape, rotation_mdeg: i32) -> Pad {
        Pad {
            id: PadId(1),
            name: "P1".into(),
            position,
            shape,
            rotation_mdeg,
            layers: LayerSet::Single(LayerId::TOP),
            net: None,
            drill: None,
        }
    }

    fn assert_parity(scalar: f64, located: ClosestPoints) {
        assert!(
            (scalar - located.distance_nm).abs() < 1e-9,
            "scalar ({scalar}) != located ({})",
            located.distance_nm
        );
        let witness_dist = located.point_a.distance_nm(located.point_b);
        assert!(
            (witness_dist - located.distance_nm).abs() <= 2.0,
            "witness distance ({witness_dist}) disagrees with distance_nm ({})",
            located.distance_nm
        );
    }

    #[test]
    fn point_to_segment_interior_and_endpoint_clamping() {
        let seg = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0));

        // Interior projection onto midpoint
        let p_mid = Point::mm(5.0, 3.0);
        let cp_mid = point_to_segment_closest_nm(p_mid, seg);
        assert_parity(point_to_segment_distance_nm(p_mid, seg), cp_mid);
        assert!((cp_mid.distance_nm - 3_000_000.0).abs() < 1e-6);
        assert_eq!(cp_mid.point_a, p_mid);
        assert_eq!(cp_mid.point_b, Point::mm(5.0, 0.0));

        // Clamped before start
        let p_left = Point::mm(-3.0, 4.0);
        let cp_left = point_to_segment_closest_nm(p_left, seg);
        assert_parity(point_to_segment_distance_nm(p_left, seg), cp_left);
        assert!((cp_left.distance_nm - 5_000_000.0).abs() < 1e-6);
        assert_eq!(cp_left.point_b, Point::mm(0.0, 0.0));

        // Clamped past end
        let p_right = Point::mm(13.0, -4.0);
        let cp_right = point_to_segment_closest_nm(p_right, seg);
        assert_parity(point_to_segment_distance_nm(p_right, seg), cp_right);
        assert!((cp_right.distance_nm - 5_000_000.0).abs() < 1e-6);
        assert_eq!(cp_right.point_b, Point::mm(10.0, 0.0));
    }

    #[test]
    fn crossing_and_parallel_segments_with_parity() {
        let s1 = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 10.0));
        let s2 = Segment::new(Point::mm(0.0, 10.0), Point::mm(10.0, 0.0));
        assert_eq!(segments_intersect(s1, s2), Some(Point::mm(5.0, 5.0)));
        let cp = segment_to_segment_closest_nm(s1, s2);
        assert_parity(segment_to_segment_distance_nm(s1, s2), cp);
        assert_eq!(cp.distance_nm, 0.0);
        assert_eq!(cp.point_a, Point::mm(5.0, 5.0));
        assert_eq!(cp.point_b, Point::mm(5.0, 5.0));
        assert_eq!(cp.midpoint(), Point::mm(5.0, 5.0));

        // Collinear overlapping and disjoint segments
        let c1 = Segment::new(Point::mm(0.0, 0.0), Point::mm(6.0, 0.0));
        let c2 = Segment::new(Point::mm(4.0, 0.0), Point::mm(10.0, 0.0));
        assert!(segments_intersect(c1, c2).is_some());
        assert_eq!(segment_to_segment_distance_nm(c1, c2), 0.0);

        let p1 = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0));
        let p2 = Segment::new(Point::mm(0.0, 2.5), Point::mm(10.0, 2.5));
        assert!(segments_intersect(p1, p2).is_none());
        let cp_par = segment_to_segment_closest_nm(p1, p2);
        assert_parity(segment_to_segment_distance_nm(p1, p2), cp_par);
        assert!((cp_par.distance_nm - 2_500_000.0).abs() < 1e-6);
        assert_eq!(cp_par.point_a.y, Nm::from_mm(0.0));
        assert_eq!(cp_par.point_b.y, Nm::from_mm(2.5));
        assert_eq!(cp_par.midpoint().y, Nm::from_mm(1.25));
    }

    #[test]
    fn point_and_segment_to_rect_parity() {
        let r = Rect::from_mm(4.0, 4.0, 6.0, 6.0);
        // Inside point
        let cp_in = point_to_rect_closest_nm(Point::mm(5.0, 5.0), r);
        assert_parity(point_to_rect_distance_nm(Point::mm(5.0, 5.0), r), cp_in);
        assert_eq!(cp_in.distance_nm, 0.0);
        // Outside corner
        let cp_out = point_to_rect_closest_nm(Point::mm(9.0, 10.0), r);
        assert_parity(point_to_rect_distance_nm(Point::mm(9.0, 10.0), r), cp_out);
        assert!((cp_out.distance_nm - 5_000_000.0).abs() < 1e-6);
        assert_eq!(cp_out.point_b, Point::mm(6.0, 6.0));

        // Crossing segment
        let s_cross = Segment::new(Point::mm(0.0, 5.0), Point::mm(10.0, 5.0));
        let cp_cross = segment_to_rect_closest_nm(s_cross, r);
        assert_parity(segment_to_rect_distance_nm(s_cross, r), cp_cross);
        assert_eq!(cp_cross.distance_nm, 0.0);

        // Parallel segment 1 mm above rect
        let s_above = Segment::new(Point::mm(0.0, 7.0), Point::mm(10.0, 7.0));
        let cp_above = segment_to_rect_closest_nm(s_above, r);
        assert_parity(segment_to_rect_distance_nm(s_above, r), cp_above);
        assert!((cp_above.distance_nm - 1_000_000.0).abs() < 1e-6);
    }

    #[test]
    fn circle_pad_witness_lies_on_perimeter_not_center() {
        let pad = make_pad(
            Point::mm(10.0, 10.0),
            PadShape::Circle {
                diameter: Nm::from_mm(4.0),
            },
            0,
        );
        // Point 3 mm right of perimeter (x = 15.0; perimeter at x = 12.0)
        let p = Point::mm(15.0, 10.0);
        let cp = point_to_pad_closest_nm(p, &pad);
        assert_parity(point_to_pad_distance_nm(p, &pad), cp);
        assert!((cp.distance_nm - 3_000_000.0).abs() < 1e-6);
        assert_eq!(cp.point_a, p);
        assert_eq!(cp.point_b, Point::mm(12.0, 10.0));
        assert_eq!(cp.midpoint(), Point::mm(13.5, 10.0));

        // Segment 1 mm above top perimeter (y = 13.0; top perimeter at y = 12.0)
        let seg = Segment::new(Point::mm(5.0, 13.0), Point::mm(15.0, 13.0));
        let cps = segment_to_pad_closest_nm(seg, &pad);
        assert_parity(segment_to_pad_distance_nm(seg, &pad), cps);
        assert!((cps.distance_nm - 1_000_000.0).abs() < 1e-6);
        assert_eq!(cps.point_a, Point::mm(10.0, 13.0));
        assert_eq!(cps.point_b, Point::mm(10.0, 12.0));
        assert_eq!(cps.midpoint(), Point::mm(10.0, 12.5));
    }

    #[test]
    fn cardinal_and_arbitrary_rotated_pads_have_exact_f64_precision() {
        // 4mm x 1mm rect rotated 90° -> 1mm wide x 4mm tall
        for rot in [90_000, 270_000, -90_000] {
            let pad = make_pad(
                Point::mm(5.0, 5.0),
                PadShape::Rect {
                    width: Nm::from_mm(4.0),
                    height: Nm::from_mm(1.0),
                },
                rot,
            );
            // Exact top edge at (5.0, 7.0) -> zero distance with zero rounding error
            let cp_top = point_to_pad_closest_nm(Point::mm(5.0, 7.0), &pad);
            assert_parity(point_to_pad_distance_nm(Point::mm(5.0, 7.0), &pad), cp_top);
            assert_eq!(cp_top.distance_nm, 0.0);
            // 1.0mm right of right edge (x = 5.5) -> exact 1_000_000.0 nm
            let cp_right = point_to_pad_closest_nm(Point::mm(6.5, 5.0), &pad);
            assert_parity(
                point_to_pad_distance_nm(Point::mm(6.5, 5.0), &pad),
                cp_right,
            );
            assert_eq!(cp_right.distance_nm, 1_000_000.0);
            assert_eq!(cp_right.point_b, Point::mm(5.5, 5.0));
        }

        // 4mm x 2mm rect rotated 45°: along the +45° diagonal, half-length is 2mm.
        // Point at center + (3mm, 3mm) lies along +45° at distance 3*sqrt(2) mm from center,
        // so exact edge distance is (3*sqrt(2) - 2) mm with unrounded f64 precision.
        let pad45 = make_pad(
            Point::mm(10.0, 10.0),
            PadShape::Rect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
            45_000,
        );
        let p = Point::mm(13.0, 13.0);
        let d_scalar = point_to_pad_distance_nm(p, &pad45);
        let cp = point_to_pad_closest_nm(p, &pad45);
        assert_parity(d_scalar, cp);
        let expected = (3.0 * 2.0_f64.sqrt() - 2.0) * 1_000_000.0;
        assert!(
            (d_scalar - expected).abs() < 1e-6,
            "expected {expected}, got {d_scalar}"
        );

        // Segment passing parallel to a 45°-rotated oval pad
        let oval45 = make_pad(
            Point::mm(10.0, 10.0),
            PadShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
            45_000,
        );
        // Line x - y = -4mm lies 2*sqrt(2) mm perpendicular to the oval's axis (radius = 1mm)
        let seg = Segment::new(Point::mm(6.0, 10.0), Point::mm(10.0, 14.0));
        let ds = segment_to_pad_distance_nm(seg, &oval45);
        let cps = segment_to_pad_closest_nm(seg, &oval45);
        assert_parity(ds, cps);
        let expected_oval = (2.0 * 2.0_f64.sqrt() - 1.0) * 1_000_000.0;
        assert!(
            (ds - expected_oval).abs() < 1e-6,
            "expected {expected_oval}, got {ds}"
        );

        // RoundRect 2mm x 2mm with 0.5mm corner radius (rotated 0°, 180°, and 30°)
        for rot in [0, 180_000, 30_000] {
            let rr = make_pad(
                Point::mm(5.0, 5.0),
                PadShape::RoundRect {
                    width: Nm::from_mm(2.0),
                    height: Nm::from_mm(2.0),
                    corner_radius: Nm::from_mm(0.5),
                },
                rot,
            );
            let test_pt = Point::mm(6.0, 6.0);
            let d = point_to_pad_distance_nm(test_pt, &rr);
            let cp_rr = point_to_pad_closest_nm(test_pt, &rr);
            assert_parity(d, cp_rr);
            if rot == 0 || rot == 180_000 {
                let exp = (500_000.0_f64 * 2.0_f64.sqrt()) - 500_000.0;
                assert!((d - exp).abs() < 1e-6);
            }
            let seg_rr = Segment::new(Point::mm(7.0, 4.0), Point::mm(7.0, 6.0));
            assert_parity(
                segment_to_pad_distance_nm(seg_rr, &rr),
                segment_to_pad_closest_nm(seg_rr, &rr),
            );
        }
    }

    #[test]
    fn polygon_and_keepout_distance_parity() {
        let poly = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 8.0, 8.0));
        // Interior point: boundary distance is strictly positive (2mm), filled-region distance is 0.
        let p_in = Point::mm(4.0, 5.0);
        let cp_b = point_to_polygon_boundary_closest_nm(p_in, &poly);
        assert_parity(point_to_polygon_boundary_distance_nm(p_in, &poly), cp_b);
        assert!((cp_b.distance_nm - 2_000_000.0).abs() < 1e-6);
        assert_eq!(cp_b.point_b, Point::mm(2.0, 5.0));

        let cp_f = point_to_polygon_closest_nm(p_in, &poly);
        assert_parity(point_to_polygon_distance_nm(p_in, &poly), cp_f);
        assert_eq!(cp_f.distance_nm, 0.0);

        // Segment outside polygon
        let s_out = Segment::new(Point::mm(0.0, 0.0), Point::mm(0.0, 10.0));
        let cp_s = segment_to_polygon_closest_nm(s_out, &poly);
        assert_parity(segment_to_polygon_distance_nm(s_out, &poly), cp_s);
        assert!((cp_s.distance_nm - 2_000_000.0).abs() < 1e-6);

        // Keepout (rect and polygon)
        let ko_rect = Keepout {
            name: "K1".into(),
            rect: Rect::from_mm(2.0, 2.0, 8.0, 8.0),
            polygon: None,
            layers: LayerSet::All,
        };
        let ko_poly = Keepout {
            polygon: Some(poly),
            ..ko_rect.clone()
        };
        let p_ext = Point::mm(0.0, 5.0);
        for ko in [&ko_rect, &ko_poly] {
            assert_parity(
                point_to_keepout_distance_nm(p_ext, ko),
                point_to_keepout_closest_nm(p_ext, ko),
            );
            assert_parity(
                segment_to_keepout_distance_nm(s_out, ko),
                segment_to_keepout_closest_nm(s_out, ko),
            );
        }
    }

    #[test]
    fn outline_and_board_margins_preserve_signed_contract() {
        // Rectangular outline vs equivalent outline_polygon agree even outside corners
        let outline = Rect::from_mm(0.0, 0.0, 10.0, 10.0);
        let corner_out = Point::mm(-3.0, -4.0);
        let mo = point_to_outline_margin_closest_nm(corner_out, outline);
        assert_eq!(
            point_to_outline_margin_nm(corner_out, outline),
            mo.margin_nm
        );
        assert!((mo.margin_nm - (-5_000_000.0)).abs() < 1e-6);
        assert_eq!(mo.boundary_point, Point::mm(0.0, 0.0));

        // Direct segment_to_outline_margin_* tests (inside, touching, straddling outside)
        let seg_o_in = Segment::new(Point::mm(2.0, 5.0), Point::mm(9.0, 5.0));
        let smo_in = segment_to_outline_margin_closest_nm(seg_o_in, outline);
        assert_eq!(
            segment_to_outline_margin_nm(seg_o_in, outline),
            smo_in.margin_nm
        );
        assert!((smo_in.margin_nm - 1_000_000.0).abs() < 1e-6);
        assert_eq!(smo_in.feature_point, Point::mm(9.0, 5.0));
        assert_eq!(smo_in.boundary_point, Point::mm(10.0, 5.0));

        let seg_o_out = Segment::new(Point::mm(5.0, 5.0), Point::mm(12.0, 5.0));
        let smo_out = segment_to_outline_margin_closest_nm(seg_o_out, outline);
        assert_eq!(
            segment_to_outline_margin_nm(seg_o_out, outline),
            smo_out.margin_nm
        );
        assert!((smo_out.margin_nm - (-2_000_000.0)).abs() < 1e-6);
        assert_eq!(smo_out.feature_point, Point::mm(12.0, 5.0));
        assert_eq!(smo_out.boundary_point, Point::mm(10.0, 5.0));

        // L-shaped board with interior cutout
        let mut b = Board::builder("poly", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b = b.outline_polygon(Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 20.0),
            Point::mm(0.0, 20.0),
        ]));
        b.add_cutout(Polygon::from_rect(Rect::from_mm(3.0, 3.0, 5.0, 5.0)));
        let board = b.build();

        // Point inside cutout -> negative
        let m_cut = point_to_board_margin_closest_nm(Point::mm(4.0, 4.0), &board);
        assert_eq!(
            point_to_board_margin_nm(Point::mm(4.0, 4.0), &board),
            m_cut.margin_nm
        );
        assert!((m_cut.margin_nm - (-1_000_000.0)).abs() < 1e-6);

        // Point in L-notch outside board -> negative
        let m_out = point_to_board_margin_closest_nm(Point::mm(15.0, 15.0), &board);
        assert_eq!(
            point_to_board_margin_nm(Point::mm(15.0, 15.0), &board),
            m_out.margin_nm
        );
        assert!(m_out.margin_nm < 0.0);

        // Point well inside substrate -> positive
        let m_in = point_to_board_margin_closest_nm(Point::mm(8.0, 8.0), &board);
        assert_eq!(
            point_to_board_margin_nm(Point::mm(8.0, 8.0), &board),
            m_in.margin_nm
        );
        assert!(m_in.margin_nm > 1_000_000.0);

        // Segment strictly inside substrate -> strictly positive
        let seg_in = Segment::new(Point::mm(7.0, 2.0), Point::mm(18.0, 2.0));
        let sm_in = segment_to_board_margin_closest_nm(seg_in, &board);
        assert_eq!(segment_to_board_margin_nm(seg_in, &board), sm_in.margin_nm);
        assert!((sm_in.margin_nm - 2_000_000.0).abs() < 1e-6);

        // Interior segment whose closest point to cutout lies strictly between its endpoints
        // (endpoints at (2, 6) and (6, 6) are >1.41mm from cutout [3,5]x[3,5]; midpoint (4, 6) is 1.0mm)
        let seg_mid_near = Segment::new(Point::mm(2.0, 6.0), Point::mm(6.0, 6.0));
        let sm_mid = segment_to_board_margin_closest_nm(seg_mid_near, &board);
        assert_eq!(
            segment_to_board_margin_nm(seg_mid_near, &board),
            sm_mid.margin_nm
        );
        assert!((sm_mid.margin_nm - 1_000_000.0).abs() < 1e-6);
        assert_eq!(sm_mid.boundary_point.y, Nm::from_mm(5.0));

        // Segment with BOTH endpoints inside substrate but crossing the cutout -> 0.0 (never positive!)
        let seg_cross_cutout = Segment::new(Point::mm(2.0, 4.0), Point::mm(6.0, 4.0));
        let sm_cut = segment_to_board_margin_closest_nm(seg_cross_cutout, &board);
        assert_eq!(
            segment_to_board_margin_nm(seg_cross_cutout, &board),
            sm_cut.margin_nm
        );
        assert_eq!(sm_cut.margin_nm, 0.0);

        // Segment with BOTH endpoints inside substrate but crossing the concave L-notch -> 0.0
        let seg_cross_notch = Segment::new(Point::mm(8.0, 15.0), Point::mm(15.0, 8.0));
        let sm_notch = segment_to_board_margin_closest_nm(seg_cross_notch, &board);
        assert_eq!(
            segment_to_board_margin_nm(seg_cross_notch, &board),
            sm_notch.margin_nm
        );
        assert_eq!(sm_notch.margin_nm, 0.0);

        // Segment with one endpoint inside cutout -> negative
        let seg_in_cutout = Segment::new(Point::mm(4.0, 4.0), Point::mm(8.0, 8.0));
        let sm_neg = segment_to_board_margin_closest_nm(seg_in_cutout, &board);
        assert_eq!(
            segment_to_board_margin_nm(seg_in_cutout, &board),
            sm_neg.margin_nm
        );
        assert!((sm_neg.margin_nm - (-1_000_000.0)).abs() < 1e-6);

        // Rectangular board (outline_polygon == None) with cutout
        let mut b_rc = Board::builder("rect_cutout", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b_rc.add_cutout(Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0)));
        let rect_cutout_board = b_rc.build();
        let seg_rc_cross = Segment::new(Point::mm(6.0, 10.0), Point::mm(14.0, 10.0));
        let sm_rc = segment_to_board_margin_closest_nm(seg_rc_cross, &rect_cutout_board);
        assert_eq!(
            segment_to_board_margin_nm(seg_rc_cross, &rect_cutout_board),
            sm_rc.margin_nm
        );
        assert_eq!(sm_rc.margin_nm, 0.0);

        // Rectangular board fast path & all 4 outline boundary sides
        let rect_board = Board::builder("rect", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
        for (p, exp_margin, exp_edge) in [
            (Point::mm(1.0, 5.0), 1_000_000.0, Point::mm(0.0, 5.0)),
            (Point::mm(9.0, 5.0), 1_000_000.0, Point::mm(10.0, 5.0)),
            (Point::mm(5.0, 1.0), 1_000_000.0, Point::mm(5.0, 0.0)),
            (Point::mm(5.0, 9.0), 1_000_000.0, Point::mm(5.0, 10.0)),
        ] {
            let m = point_to_board_margin_closest_nm(p, &rect_board);
            assert_eq!(point_to_board_margin_nm(p, &rect_board), m.margin_nm);
            assert!((m.margin_nm - exp_margin).abs() < 1e-6);
            assert_eq!(m.boundary_point, exp_edge);
        }
        let seg_rect = Segment::new(Point::mm(3.0, 5.0), Point::mm(9.0, 5.0));
        let sm_rect = segment_to_board_margin_closest_nm(seg_rect, &rect_board);
        assert_eq!(
            segment_to_board_margin_nm(seg_rect, &rect_board),
            sm_rect.margin_nm
        );
        assert!((sm_rect.margin_nm - 1_000_000.0).abs() < 1e-6);
        assert_eq!(sm_rect.feature_point, Point::mm(9.0, 5.0));
        assert_eq!(sm_rect.boundary_point, Point::mm(10.0, 5.0));
    }

    #[test]
    fn degenerate_segments_t_junctions_vertical_oval_and_inside_pads() {
        // Zero-length degenerate segment
        let degen = Segment::new(Point::mm(2.0, 3.0), Point::mm(2.0, 3.0));
        let cp_d = point_to_segment_closest_nm(Point::mm(5.0, 7.0), degen);
        assert_parity(
            point_to_segment_distance_nm(Point::mm(5.0, 7.0), degen),
            cp_d,
        );
        assert!((cp_d.distance_nm - 5_000_000.0).abs() < 1e-6);
        assert_eq!(cp_d.point_b, Point::mm(2.0, 3.0));

        // T-junctions hitting each collinear endpoint case
        let horiz = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0));
        let vert_start = Segment::new(Point::mm(5.0, 0.0), Point::mm(5.0, 5.0));
        let vert_end = Segment::new(Point::mm(5.0, -5.0), Point::mm(5.0, 0.0));
        assert_eq!(
            segments_intersect(horiz, vert_start),
            Some(Point::mm(5.0, 0.0))
        );
        assert_eq!(
            segments_intersect(horiz, vert_end),
            Some(Point::mm(5.0, 0.0))
        );
        assert_eq!(
            segments_intersect(vert_start, horiz),
            Some(Point::mm(5.0, 0.0))
        );
        assert_eq!(
            segments_intersect(vert_end, horiz),
            Some(Point::mm(5.0, 0.0))
        );

        // Vertical Oval (height > width): 2mm wide x 4mm tall centered at (5, 5)
        let v_oval = make_pad(
            Point::mm(5.0, 5.0),
            PadShape::Oval {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(4.0),
            },
            0,
        );
        // 1mm above top cap (y = 7.0 -> test at y = 8.0)
        let cp_vo = point_to_pad_closest_nm(Point::mm(5.0, 8.0), &v_oval);
        assert_parity(
            point_to_pad_distance_nm(Point::mm(5.0, 8.0), &v_oval),
            cp_vo,
        );
        assert!((cp_vo.distance_nm - 1_000_000.0).abs() < 1e-6);
        assert_eq!(cp_vo.point_b, Point::mm(5.0, 7.0));

        // Inside-pad point and intersecting-pad segment return 0.0 for all 4 shapes
        let shapes = [
            PadShape::Circle {
                diameter: Nm::from_mm(2.0),
            },
            PadShape::Rect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
            PadShape::RoundRect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(0.5),
            },
            PadShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
        ];
        let seg_through = Segment::new(Point::mm(0.0, 5.0), Point::mm(10.0, 5.0));
        for shape in shapes {
            let pad = make_pad(Point::mm(5.0, 5.0), shape, 30_000);
            let p_in = Point::mm(5.2, 5.1);
            let cp_p = point_to_pad_closest_nm(p_in, &pad);
            assert_parity(point_to_pad_distance_nm(p_in, &pad), cp_p);
            assert_eq!(cp_p.distance_nm, 0.0);
            assert_eq!(cp_p.point_a, p_in);
            assert_eq!(cp_p.point_b, p_in);

            let cp_s = segment_to_pad_closest_nm(seg_through, &pad);
            assert_parity(segment_to_pad_distance_nm(seg_through, &pad), cp_s);
            assert_eq!(cp_s.distance_nm, 0.0);
            assert_eq!(cp_s.point_a, cp_s.point_b);
        }
    }
}
