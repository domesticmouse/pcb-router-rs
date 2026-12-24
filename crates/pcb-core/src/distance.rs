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
use crate::units::Nm;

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

impl PadRotation {
    #[inline]
    fn from_mdeg(mdeg: i32) -> Self {
        match mdeg.rem_euclid(360_000) {
            0 => Self::Rot0,
            90_000 => Self::Rot90,
            180_000 => Self::Rot180,
            270_000 => Self::Rot270,
            rem => {
                let rad = (rem as f64) * PI / 180_000.0;
                let (sin, cos) = rad.sin_cos();
                Self::Arbitrary { cos, sin }
            }
        }
    }

    /// Rotate vector `v` by `+theta` (local -> world direction).
    #[inline]
    fn rotate(self, v: Vec2) -> Vec2 {
        match self {
            Self::Rot0 => v,
            Self::Rot90 => Vec2::new(-v.y, v.x),
            Self::Rot180 => Vec2::new(-v.x, -v.y),
            Self::Rot270 => Vec2::new(v.y, -v.x),
            Self::Arbitrary { cos, sin } => Vec2::new(v.x * cos - v.y * sin, v.x * sin + v.y * cos),
        }
    }

    /// Rotate vector `v` by `-theta` (world -> local direction).
    #[inline]
    fn unrotate(self, v: Vec2) -> Vec2 {
        match self {
            Self::Rot0 => v,
            Self::Rot90 => Vec2::new(v.y, -v.x),
            Self::Rot180 => Vec2::new(-v.x, -v.y),
            Self::Rot270 => Vec2::new(-v.y, v.x),
            Self::Arbitrary { cos, sin } => {
                Vec2::new(v.x * cos + v.y * sin, -v.x * sin + v.y * cos)
            }
        }
    }
}

#[inline]
fn effective_rotation_mdeg(pad: &Pad) -> i32 {
    if matches!(pad.shape, PadShape::Circle { .. }) {
        0
    } else {
        pad.rotation_mdeg.rem_euclid(360_000)
    }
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
        Self {
            origin: pad.position,
            rot: PadRotation::from_mdeg(effective_rotation_mdeg(pad)),
        }
    }

    /// Transform world point `p` into unrounded pad-local coordinates centered at `origin`.
    #[inline]
    fn world_to_local(self, p: Point) -> Vec2 {
        let dx = p.x.0 - self.origin.x.0;
        let dy = p.y.0 - self.origin.y.0;
        self.rot.unrotate(Vec2::new(dx as f64, dy as f64))
    }

    /// Transform pad-local coordinates back to a rounded world `Point`.
    #[inline]
    fn local_to_world(self, local: Vec2) -> Point {
        let world_offset = self.rot.rotate(local);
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
// Pad <-> Pad
// ---------------------------------------------------------------------------

#[inline]
fn axis_interval_closest(ha: f64, cb: f64, hb: f64) -> (f64, f64) {
    let b_min = cb - hb;
    let b_max = cb + hb;
    if b_min > ha {
        (ha, b_min)
    } else if b_max < -ha {
        (-ha, b_max)
    } else {
        let mid = 0.5 * ((-ha).max(b_min) + ha.min(b_max));
        (mid, mid)
    }
}

/// Exact `f64` distance and closest core points between axis-aligned box
/// `[-hx_a, hx_a] x [-hy_a, hy_a]` and oriented box `(center_b, rel_rot, hx_b, hy_b)`.
fn box_to_box_f64(
    hx_a: f64,
    hy_a: f64,
    center_b: Vec2,
    rel_rot: PadRotation,
    hx_b: f64,
    hy_b: f64,
) -> (f64, Vec2, Vec2) {
    // Exact cardinal fast path when B is axis-aligned in A's local frame.
    match rel_rot {
        PadRotation::Rot0 | PadRotation::Rot180 => {
            let (ax, bx) = axis_interval_closest(hx_a, center_b.x, hx_b);
            let (ay, by) = axis_interval_closest(hy_a, center_b.y, hy_b);
            let pa = Vec2::new(ax, ay);
            let pb = Vec2::new(bx, by);
            return (pa.sub(pb).len(), pa, pb);
        }
        PadRotation::Rot90 | PadRotation::Rot270 => {
            let (ax, bx) = axis_interval_closest(hx_a, center_b.x, hy_b);
            let (ay, by) = axis_interval_closest(hy_a, center_b.y, hx_b);
            let pa = Vec2::new(ax, ay);
            let pb = Vec2::new(bx, by);
            return (pa.sub(pb).len(), pa, pb);
        }
        PadRotation::Arbitrary { .. } => {}
    }

    // Fast containment checks (also handle A strictly inside B or B strictly inside A).
    if center_b.x.abs() <= hx_a && center_b.y.abs() <= hy_a {
        return (0.0, center_b, center_b);
    }
    let orig_in_b = rel_rot.unrotate(Vec2::new(-center_b.x, -center_b.y));
    if orig_in_b.x.abs() <= hx_b && orig_in_b.y.abs() <= hy_b {
        let zero = Vec2::new(0.0, 0.0);
        return (0.0, zero, zero);
    }

    let corners_a = [
        Vec2::new(-hx_a, -hy_a),
        Vec2::new(hx_a, -hy_a),
        Vec2::new(hx_a, hy_a),
        Vec2::new(-hx_a, hy_a),
    ];
    for ca in corners_a {
        let in_b = rel_rot.unrotate(ca.sub(center_b));
        if in_b.x.abs() <= hx_b && in_b.y.abs() <= hy_b {
            return (0.0, ca, ca);
        }
    }

    let corners_b = [
        center_b.add(rel_rot.rotate(Vec2::new(-hx_b, -hy_b))),
        center_b.add(rel_rot.rotate(Vec2::new(hx_b, -hy_b))),
        center_b.add(rel_rot.rotate(Vec2::new(hx_b, hy_b))),
        center_b.add(rel_rot.rotate(Vec2::new(-hx_b, hy_b))),
    ];
    let mut best = (f64::INFINITY, Vec2::new(0.0, 0.0), corners_b[0]);
    for i in 0..4 {
        let b1 = corners_b[i];
        let b2 = corners_b[(i + 1) % 4];
        let (d, pt_on_b, pt_on_a) = segment_to_local_box_f64(b1, b2, hx_a, hy_a);
        if d < best.0 {
            best = (d, pt_on_a, pt_on_b);
            if d == 0.0 {
                break;
            }
        }
    }
    best
}

/// Intermediate closest-point witness between two pad cores expressed in `frame`.
#[derive(Copy, Clone, Debug)]
struct PadCorePairClosest {
    frame: PadFrame,
    core_dist: f64,
    local_a: Vec2,
    local_b: Vec2,
    radius_a: f64,
    radius_b: f64,
}

impl PadCorePairClosest {
    #[inline]
    fn swapped(self) -> Self {
        Self {
            frame: self.frame,
            core_dist: self.core_dist,
            local_a: self.local_b,
            local_b: self.local_a,
            radius_a: self.radius_b,
            radius_b: self.radius_a,
        }
    }

    #[inline]
    fn distance_nm(self) -> f64 {
        (self.core_dist - (self.radius_a + self.radius_b)).max(0.0)
    }

    #[inline]
    fn expand_to_world(self) -> ClosestPoints {
        let r_sum = self.radius_a + self.radius_b;
        if self.core_dist <= r_sum {
            let shared = if self.core_dist > 0.0 {
                let t_lo = (self.core_dist - self.radius_b).max(0.0);
                let t_hi = self.core_dist.min(self.radius_a);
                let t = 0.5 * (t_lo + t_hi);
                self.local_a
                    .add(self.local_b.sub(self.local_a).scale(t / self.core_dist))
            } else {
                self.local_a
            };
            let pt = self.frame.local_to_world(shared);
            return ClosestPoints {
                distance_nm: 0.0,
                point_a: pt,
                point_b: pt,
            };
        }

        let delta = self.local_b.sub(self.local_a);
        let edge_a = if self.radius_a > 0.0 {
            self.local_a
                .add(delta.scale(self.radius_a / self.core_dist))
        } else {
            self.local_a
        };
        let edge_b = if self.radius_b > 0.0 {
            self.local_b
                .sub(delta.scale(self.radius_b / self.core_dist))
        } else {
            self.local_b
        };
        ClosestPoints {
            distance_nm: self.core_dist - r_sum,
            point_a: self.frame.local_to_world(edge_a),
            point_b: self.frame.local_to_world(edge_b),
        }
    }
}

fn pad_to_pad_core_closest(a: &Pad, b: &Pad) -> PadCorePairClosest {
    let core_a = PadCore::from_shape(a.shape);
    let core_b = PadCore::from_shape(b.shape);
    match (core_a, core_b) {
        (PadCore::Point { radius: ra }, PadCore::Point { radius: rb }) => {
            let frame = PadFrame::for_pad(a);
            let cb = frame.world_to_local(b.position);
            PadCorePairClosest {
                frame,
                core_dist: cb.len(),
                local_a: Vec2::new(0.0, 0.0),
                local_b: cb,
                radius_a: ra,
                radius_b: rb,
            }
        }
        (PadCore::Capsule { .. } | PadCore::Box { .. }, PadCore::Point { radius: rb }) => {
            let frame = PadFrame::for_pad(a);
            let cb = frame.world_to_local(b.position);
            let hit = core_a.closest_to_point(cb);
            PadCorePairClosest {
                frame,
                core_dist: hit.core_dist,
                local_a: hit.local_core,
                local_b: cb,
                radius_a: core_a.radius(),
                radius_b: rb,
            }
        }
        (PadCore::Point { .. }, PadCore::Capsule { .. } | PadCore::Box { .. }) => {
            pad_to_pad_core_closest(b, a).swapped()
        }
        (
            PadCore::Capsule {
                a: a1,
                b: a2,
                radius: ra,
            },
            PadCore::Capsule {
                a: b1,
                b: b2,
                radius: rb,
            },
        ) => {
            let frame = PadFrame::for_pad(a);
            let cb = frame.world_to_local(b.position);
            let rel_rot =
                PadRotation::from_mdeg(effective_rotation_mdeg(b) - effective_rotation_mdeg(a));
            let tb1 = cb.add(rel_rot.rotate(b1));
            let tb2 = cb.add(rel_rot.rotate(b2));
            let (core_dist, local_a, local_b) = segment_to_segment_f64(a1, a2, tb1, tb2);
            PadCorePairClosest {
                frame,
                core_dist,
                local_a,
                local_b,
                radius_a: ra,
                radius_b: rb,
            }
        }
        (
            PadCore::Box { hx, hy, radius: ra },
            PadCore::Capsule {
                a: b1,
                b: b2,
                radius: rb,
            },
        ) => {
            let frame = PadFrame::for_pad(a);
            let cb = frame.world_to_local(b.position);
            let rel_rot =
                PadRotation::from_mdeg(effective_rotation_mdeg(b) - effective_rotation_mdeg(a));
            let tb1 = cb.add(rel_rot.rotate(b1));
            let tb2 = cb.add(rel_rot.rotate(b2));
            let (core_dist, local_b, local_a) = segment_to_local_box_f64(tb1, tb2, hx, hy);
            PadCorePairClosest {
                frame,
                core_dist,
                local_a,
                local_b,
                radius_a: ra,
                radius_b: rb,
            }
        }
        (PadCore::Capsule { .. }, PadCore::Box { .. }) => pad_to_pad_core_closest(b, a).swapped(),
        (
            PadCore::Box {
                hx: hx_a,
                hy: hy_a,
                radius: ra,
            },
            PadCore::Box {
                hx: hx_b,
                hy: hy_b,
                radius: rb,
            },
        ) => {
            let frame = PadFrame::for_pad(a);
            let cb = frame.world_to_local(b.position);
            let rel_rot =
                PadRotation::from_mdeg(effective_rotation_mdeg(b) - effective_rotation_mdeg(a));
            let (core_dist, local_a, local_b) = box_to_box_f64(hx_a, hy_a, cb, rel_rot, hx_b, hy_b);
            PadCorePairClosest {
                frame,
                core_dist,
                local_a,
                local_b,
                radius_a: ra,
                radius_b: rb,
            }
        }
    }
}

/// Edge-to-edge copper distance in nanometers between pads `a` and `b`
/// (0.0 if touching or overlapping).
pub fn pad_to_pad_distance_nm(a: &Pad, b: &Pad) -> f64 {
    pad_to_pad_core_closest(a, b).distance_nm()
}

/// Closest points between pad `a`'s copper boundary (`point_a`) and pad `b`'s copper boundary
/// (`point_b`), or a shared contact/interior point when `distance_nm == 0.0`.
pub fn pad_to_pad_closest_nm(a: &Pad, b: &Pad) -> ClosestPoints {
    pad_to_pad_core_closest(a, b).expand_to_world()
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

/// Filled-region edge-to-edge distance in nanometers from `pad`'s copper shape
/// to polygon `poly` (`0.0` if overlapping or touching).
///
/// Keyhole-seam safe: containment is tested via `poly.contains_point(pad.position)`
/// and perimeter distances are measured to `poly`'s edges.
pub fn pad_to_polygon_distance_nm(pad: &Pad, poly: &Polygon) -> f64 {
    if poly.vertices.is_empty() {
        return f64::INFINITY;
    }
    if poly.contains_point(pad.position) {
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
    if poly.vertices.is_empty() {
        return ClosestPoints {
            distance_nm: f64::INFINITY,
            point_a: pad.position,
            point_b: pad.position,
        };
    }
    if poly.contains_point(pad.position) {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: pad.position,
            point_b: pad.position,
        };
    }
    let mut best = ClosestPoints {
        distance_nm: f64::INFINITY,
        point_a: pad.position,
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
    if !poly.is_valid() {
        return None;
    }
    let poly_bbox = poly.bbox()?;
    if !poly_bbox.intersects(ko.rect) {
        return None;
    }
    let eps = min_penetration_nm.max(0.0);

    // Rectangular keepout: exact inset rectangle `{ p in rect : dist(p, d_rect) > eps }`.
    let Some(kpoly) = &ko.polygon else {
        let inset_nm = eps.floor() as i64 + 1;
        let inner = ko.rect.inset(Nm(inset_nm))?;
        if !poly_bbox.intersects(inner) {
            return None;
        }
        let center = inner.center();
        if poly.contains_point(center) {
            return Some(center);
        }
        for &v in &poly.vertices {
            if inner.contains_point(v) {
                return Some(v);
            }
        }
        for edge in poly.edges() {
            if edge.bbox().intersects(inner) {
                let cp = segment_to_rect_closest_nm(edge, inner);
                if cp.distance_nm == 0.0 {
                    return Some(cp.point_a);
                }
            }
        }
        return None;
    };

    if !kpoly.is_valid() {
        return None;
    }

    // 1. Zone vertices strictly inside the eroded keepout interior.
    for &v in &poly.vertices {
        if ko.rect.contains_point(v)
            && kpoly.contains_point(v)
            && point_to_polygon_boundary_distance_nm(v, kpoly) > eps
        {
            return Some(v);
        }
    }

    // 2. Crossing chord midpoints of zone edges entering the keepout.
    let mut ts = Vec::new();
    for edge in poly.edges() {
        if !edge.bbox().intersects(ko.rect) {
            continue;
        }
        ts.clear();
        if kpoly.contains_point(edge.start) {
            ts.push(0.0);
        }
        if kpoly.contains_point(edge.end) {
            ts.push(1.0);
        }
        let da = Vec2::from_point(edge.end).sub(Vec2::from_point(edge.start));
        let len_sq = da.len_sq();
        for ke in kpoly.edges() {
            if !edge.bbox().intersects(ke.bbox()) {
                continue;
            }
            if let Some(hit) = segments_intersect(edge, ke) {
                let t = if len_sq > 0.0 {
                    (Vec2::from_point(hit)
                        .sub(Vec2::from_point(edge.start))
                        .dot(da)
                        / len_sq)
                        .clamp(0.0, 1.0)
                } else {
                    0.0
                };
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
            && poly.contains_point(sample)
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
        && poly.contains_point(centroid)
    {
        return Some(centroid);
    }

    None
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

/// Jordan-complete signed margin in nanometers from filled polygon `poly` to `board`'s
/// substrate (`outline_polygon` or `outline`, plus all `cutouts`).
///
/// Contract:
/// - `> 0.0` when the entire polygon lies strictly inside the board substrate and outside all cutouts,
/// - `== 0.0` when touching/crossing a boundary edge or enclosing a cutout with all vertices inside,
/// - `< 0.0` when at least one vertex lies outside the outline or inside a cutout.
pub fn polygon_to_board_margin_nm(poly: &Polygon, board: &Board) -> f64 {
    if poly.vertices.is_empty() {
        return f64::INFINITY;
    }
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        let mut margin = f64::INFINITY;
        for &v in &poly.vertices {
            let m = point_to_outline_margin_nm(v, board.outline);
            if m < margin {
                margin = m;
            }
        }
        return margin;
    }

    let mut margin = f64::INFINITY;
    for &v in &poly.vertices {
        let m = point_to_board_margin_nm(v, board);
        if m < margin {
            margin = m;
        }
    }

    // Jordan-complete check: a pour enclosing a cutout has all vertices outside the cutout
    // yet covers the cutout boundary.
    if margin > 0.0 {
        for cutout in &board.cutouts {
            if let Some(&cv) = cutout.vertices.first()
                && poly.contains_point(cv)
            {
                return 0.0;
            }
        }
    }

    if margin <= 0.0 {
        return margin;
    }

    let poly_bbox = poly.bbox().unwrap_or_default();
    for bpoly in board.outline_polygon.iter().chain(&board.cutouts) {
        if let Some(bb) = bpoly.bbox() {
            let pad = Nm(margin.ceil() as i64 + 2);
            if !poly_bbox.expand(pad).intersects(bb) {
                continue;
            }
        }
        for pe in poly.edges() {
            let pad = Nm(margin.ceil() as i64 + 2);
            let pe_bb = pe.bbox().expand(pad);
            for be in bpoly.edges() {
                if !pe_bb.intersects(be.bbox()) {
                    continue;
                }
                let d = segment_to_segment_distance_nm(pe, be);
                if d < margin {
                    margin = d;
                    if margin == 0.0 {
                        return 0.0;
                    }
                }
            }
        }
    }
    margin
}

/// Jordan-complete signed margin from filled polygon `poly` to `board`'s substrate
/// with feature and boundary witness points.
///
/// Preserves the exact same sign contract as [`polygon_to_board_margin_nm`].
pub fn polygon_to_board_margin_closest_nm(poly: &Polygon, board: &Board) -> SignedMargin {
    if poly.vertices.is_empty() {
        return SignedMargin {
            margin_nm: f64::INFINITY,
            feature_point: Point::default(),
            boundary_point: Point::default(),
        };
    }
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        let mut best = point_to_outline_margin_closest_nm(poly.vertices[0], board.outline);
        for &v in &poly.vertices[1..] {
            let cand = point_to_outline_margin_closest_nm(v, board.outline);
            if cand.margin_nm < best.margin_nm {
                best = cand;
            }
        }
        return best;
    }

    let mut best = point_to_board_margin_closest_nm(poly.vertices[0], board);
    for &v in &poly.vertices[1..] {
        let cand = point_to_board_margin_closest_nm(v, board);
        if cand.margin_nm < best.margin_nm {
            best = cand;
        }
    }

    // Jordan-complete check: a pour enclosing a cutout covers the cutout boundary (`margin == 0.0`).
    if best.margin_nm > 0.0 {
        for cutout in &board.cutouts {
            if let Some(&cv) = cutout.vertices.first()
                && poly.contains_point(cv)
            {
                return SignedMargin {
                    margin_nm: 0.0,
                    feature_point: cv,
                    boundary_point: cv,
                };
            }
        }
    }

    if best.margin_nm <= 0.0 {
        return best;
    }

    let poly_bbox = poly.bbox().unwrap_or_default();
    for bpoly in board.outline_polygon.iter().chain(&board.cutouts) {
        if let Some(bb) = bpoly.bbox() {
            let pad = Nm(best.margin_nm.ceil() as i64 + 2);
            if !poly_bbox.expand(pad).intersects(bb) {
                continue;
            }
        }
        for pe in poly.edges() {
            let pad = Nm(best.margin_nm.ceil() as i64 + 2);
            let pe_bb = pe.bbox().expand(pad);
            for be in bpoly.edges() {
                if !pe_bb.intersects(be.bbox()) {
                    continue;
                }
                let cp = segment_to_segment_closest_nm(pe, be);
                if cp.distance_nm < best.margin_nm {
                    best = SignedMargin {
                        margin_nm: cp.distance_nm,
                        feature_point: cp.point_a,
                        boundary_point: cp.point_b,
                    };
                    if best.margin_nm == 0.0 {
                        return best;
                    }
                }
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

    fn assert_pad_pair_invariants(a: &Pad, b: &Pad) -> ClosestPoints {
        let d_ab = pad_to_pad_distance_nm(a, b);
        let d_ba = pad_to_pad_distance_nm(b, a);
        assert!(
            (d_ab - d_ba).abs() < 1e-6,
            "asymmetric pad_to_pad_distance_nm: ab={d_ab}, ba={d_ba}"
        );

        let cp_ab = pad_to_pad_closest_nm(a, b);
        assert_parity(d_ab, cp_ab);
        let cp_ba = pad_to_pad_closest_nm(b, a);
        assert_parity(d_ba, cp_ba);

        // Witness points must lie on/inside their respective pads (within 1 nm integer rounding).
        let da = point_to_pad_distance_nm(cp_ab.point_a, a);
        let db = point_to_pad_distance_nm(cp_ab.point_b, b);
        assert!(da <= 1.0, "point_a not on pad a: dist={da}");
        assert!(db <= 1.0, "point_b not on pad b: dist={db}");

        let da_rev = point_to_pad_distance_nm(cp_ba.point_a, b);
        let db_rev = point_to_pad_distance_nm(cp_ba.point_b, a);
        assert!(
            da_rev <= 1.0,
            "reversed point_a not on pad b: dist={da_rev}"
        );
        assert!(
            db_rev <= 1.0,
            "reversed point_b not on pad a: dist={db_rev}"
        );

        if cp_ab.distance_nm == 0.0 {
            assert_eq!(cp_ab.point_a, cp_ab.point_b);
            assert_eq!(cp_ba.point_a, cp_ba.point_b);
        }
        cp_ab
    }

    #[test]
    fn pad_to_pad_all_ten_shape_pairs_cardinal_and_arbitrary_rotations() {
        let shapes = [
            PadShape::Circle {
                diameter: Nm::from_mm(2.0),
            },
            PadShape::Rect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
            PadShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
            PadShape::RoundRect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(0.5),
            },
        ];

        // Cover all 10 unordered shape-pair combinations (and both orderings via invariants helper)
        // across separated, touching, overlapping, cardinal, and arbitrary rotations.
        let rotations = [0, 90_000, 180_000, 270_000, 30_000, 45_000, 135_000];
        let offsets = [
            Point::mm(10.0, 10.0), // concentric overlap
            Point::mm(11.5, 10.4), // partial overlap
            Point::mm(13.0, 10.0), // near/touching/separated depending on shape/rotation
            Point::mm(16.0, 12.5), // strictly separated diagonal
        ];

        for i in 0..shapes.len() {
            for j in i..shapes.len() {
                for &rot_a in &rotations {
                    for &rot_b in &[0, 90_000, 45_000, 120_000] {
                        let a = make_pad(Point::mm(10.0, 10.0), shapes[i], rot_a);
                        for &pos_b in &offsets {
                            let b = make_pad(pos_b, shapes[j], rot_b);
                            let cp = assert_pad_pair_invariants(&a, &b);
                            if pos_b == Point::mm(10.0, 10.0) {
                                assert_eq!(cp.distance_nm, 0.0);
                            }
                            if pos_b == Point::mm(16.0, 12.5) {
                                assert!(cp.distance_nm > 1_000_000.0);
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn pad_to_pad_exact_analytical_distances_and_witnesses() {
        // 1. Circle <-> Circle: separated, tangent, and overlapping
        let c1 = make_pad(
            Point::mm(0.0, 0.0),
            PadShape::Circle {
                diameter: Nm::from_mm(2.0),
            },
            0,
        );
        let c2_sep = make_pad(
            Point::mm(5.0, 0.0),
            PadShape::Circle {
                diameter: Nm::from_mm(4.0),
            },
            0,
        );
        let cp = assert_pad_pair_invariants(&c1, &c2_sep);
        assert_eq!(cp.distance_nm, 2_000_000.0);
        assert_eq!(cp.point_a, Point::mm(1.0, 0.0));
        assert_eq!(cp.point_b, Point::mm(3.0, 0.0));

        let c2_tan = make_pad(
            Point::mm(3.0, 0.0),
            PadShape::Circle {
                diameter: Nm::from_mm(4.0),
            },
            0,
        );
        let cp_tan = assert_pad_pair_invariants(&c1, &c2_tan);
        assert_eq!(cp_tan.distance_nm, 0.0);
        assert_eq!(cp_tan.point_a, Point::mm(1.0, 0.0));
        assert_eq!(cp_tan.point_b, Point::mm(1.0, 0.0));

        // 2. Rotated 45° Rect <-> Rotated 45° Rect (parallel faces separated by 2*sqrt(2) - 2 mm)
        // Each 2mm x 2mm square rotated 45° has half-width 1mm along (+45°).
        // Centers at (0, 0) and (3, 3) are 3*sqrt(2) mm apart along (+45°), so edge gap = 3*sqrt(2) - 2 mm.
        let r1 = make_pad(
            Point::mm(0.0, 0.0),
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            45_000,
        );
        let r2 = make_pad(
            Point::mm(3.0, 3.0),
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            45_000,
        );
        let cp_r = assert_pad_pair_invariants(&r1, &r2);
        let exp_r = (3.0 * 2.0_f64.sqrt() - 2.0) * 1_000_000.0;
        assert!((cp_r.distance_nm - exp_r).abs() < 1e-6);

        // 3. Cross-overlapping rotated rects where NO corner of either lies inside the other
        let cross_a = make_pad(
            Point::mm(5.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(6.0),
                height: Nm::from_mm(1.0),
            },
            20_000,
        );
        let cross_b = make_pad(
            Point::mm(5.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(6.0),
                height: Nm::from_mm(1.0),
            },
            110_000,
        );
        let cp_cross = assert_pad_pair_invariants(&cross_a, &cross_b);
        assert_eq!(cp_cross.distance_nm, 0.0);

        // 4. Small rotated rect strictly inside a large rotated rect (no edge intersections)
        let outer = make_pad(
            Point::mm(10.0, 10.0),
            PadShape::Rect {
                width: Nm::from_mm(10.0),
                height: Nm::from_mm(10.0),
            },
            30_000,
        );
        let inner = make_pad(
            Point::mm(11.0, 10.5),
            PadShape::Rect {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(1.0),
            },
            75_000,
        );
        assert_eq!(assert_pad_pair_invariants(&outer, &inner).distance_nm, 0.0);
        assert_eq!(assert_pad_pair_invariants(&inner, &outer).distance_nm, 0.0);

        // 5. RoundRect corner-to-corner distance (cardinal 0° and 90°)
        // Two 2mm x 2mm RoundRects with 0.5mm corner radius: inner boxes are 1mm x 1mm.
        // Centers at (0, 0) and (3, 3) -> inner corners at (0.5, 0.5) and (2.5, 2.5),
        // core_dist = 2*sqrt(2) mm, minus r_a + r_b = 1.0 mm -> (2*sqrt(2) - 1) mm.
        let rr1 = make_pad(
            Point::mm(0.0, 0.0),
            PadShape::RoundRect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(0.5),
            },
            0,
        );
        let rr2 = make_pad(
            Point::mm(3.0, 3.0),
            PadShape::RoundRect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(0.5),
            },
            90_000,
        );
        let cp_rr = assert_pad_pair_invariants(&rr1, &rr2);
        let exp_rr = (2.0 * 2.0_f64.sqrt() - 1.0) * 1_000_000.0;
        assert!((cp_rr.distance_nm - exp_rr).abs() < 1e-6);

        // 6. Rotated Oval <-> Rotated Oval crossing at 90° and separated parallel
        let ov_a = make_pad(
            Point::mm(0.0, 0.0),
            PadShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(1.0),
            },
            45_000,
        );
        let ov_b = make_pad(
            Point::mm(0.0, 3.0),
            PadShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(1.0),
            },
            45_000,
        );
        // Parallel lines y = x and y = x + 3 are 3/sqrt(2) mm apart; radii sum = 1.0 mm.
        let cp_ov = assert_pad_pair_invariants(&ov_a, &ov_b);
        let exp_ov = (3.0 / 2.0_f64.sqrt() - 1.0) * 1_000_000.0;
        assert!((cp_ov.distance_nm - exp_ov).abs() < 1e-6);

        // 7. Asymmetric CCW rotation check: 4mm x 1mm Rect at (0, 0) rotated +30° CCW
        //    vs Circle (d=1mm) at (2*cos30° + 2*cos30°, 2*sin30° + 2*sin30°) = (2*sqrt(3), 2)mm.
        //    The circle center lies along the +30° long axis at distance 4mm from origin,
        //    so exact edge-to-edge gap is 4.0 - 2.0 (rect half-width) - 0.5 (circle radius) = 1.5mm.
        //    (Flipping +30° to -30° would produce a much larger distance.)
        let rect30 = make_pad(
            Point::mm(0.0, 0.0),
            PadShape::Rect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(1.0),
            },
            30_000,
        );
        let circ_on_30 = make_pad(
            Point::nm(
                (4.0 * (PI / 6.0).cos() * 1e6).round() as i64,
                (4.0 * (PI / 6.0).sin() * 1e6).round() as i64,
            ),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
        );
        let cp30 = assert_pad_pair_invariants(&rect30, &circ_on_30);
        assert!(
            (cp30.distance_nm - 1_500_000.0).abs() < 2.0,
            "expected ~1.5mm along +30° axis, got {}",
            cp30.distance_nm
        );

        // 8. Degenerate RoundRect (corner_radius == width/2 == height/2 => hx=0, hy=0)
        //    behaves identically to a Circle of diameter 2mm.
        let degen_rr = make_pad(
            Point::mm(0.0, 0.0),
            PadShape::RoundRect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(1.0),
            },
            37_000,
        );
        let cp_degen = assert_pad_pair_invariants(&degen_rr, &c2_sep);
        assert!((cp_degen.distance_nm - 2_000_000.0).abs() < 1e-6);
        let degen_rr_inside = make_pad(
            Point::mm(10.5, 10.5),
            PadShape::RoundRect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(1.0),
            },
            37_000,
        );
        let cp_degen_inside = assert_pad_pair_invariants(&degen_rr_inside, &outer);
        assert_eq!(cp_degen_inside.distance_nm, 0.0);
    }

    fn make_keyhole_annulus(outer: Rect, inner: Rect) -> Polygon {
        // Outer CCW square with a Keyhole Seam on y = center.y from outer.max.x -> inner.max.x
        // around CW inner square and back inner.max.x -> outer.max.x.
        let cy = outer.center().y;
        Polygon::new(vec![
            Point::new(outer.max.x, cy),
            Point::new(outer.max.x, outer.max.y),
            Point::new(outer.min.x, outer.max.y),
            Point::new(outer.min.x, outer.min.y),
            Point::new(outer.max.x, outer.min.y),
            Point::new(outer.max.x, cy),
            Point::new(inner.max.x, cy),
            Point::new(inner.max.x, inner.min.y),
            Point::new(inner.min.x, inner.min.y),
            Point::new(inner.min.x, inner.max.y),
            Point::new(inner.max.x, inner.max.y),
            Point::new(inner.max.x, cy),
        ])
    }

    fn make_circle_poly(center: Point, radius_mm: f64, sides: usize) -> Polygon {
        let r_nm = radius_mm * 1_000_000.0;
        let verts = (0..sides)
            .map(|i| {
                let theta = 2.0 * PI * (i as f64) / (sides as f64);
                Point::nm(
                    center.x.0 + (r_nm * theta.cos()).round() as i64,
                    center.y.0 + (r_nm * theta.sin()).round() as i64,
                )
            })
            .collect();
        Polygon::new(verts)
    }

    #[test]
    fn pad_to_polygon_and_polygon_to_polygon_keyhole_seam_safe() {
        let annulus = make_keyhole_annulus(
            Rect::from_mm(0.0, 0.0, 20.0, 20.0),
            Rect::from_mm(6.0, 6.0, 14.0, 14.0),
        );

        // Pad centered inside the hole: 1 mm diameter at (10, 10) -> 3.5 mm from hole wall (6..14).
        let pad_in_hole = make_pad(
            Point::mm(10.0, 10.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
        );
        let cp_hole = pad_to_polygon_closest_nm(&pad_in_hole, &annulus);
        assert_parity(pad_to_polygon_distance_nm(&pad_in_hole, &annulus), cp_hole);
        assert!((cp_hole.distance_nm - 3_500_000.0).abs() < 2.0);

        // Pad centered directly on the Keyhole Seam at (17, 10) -> inside solid copper -> 0.0!
        let pad_on_seam = make_pad(
            Point::mm(17.0, 10.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
        );
        let cp_seam = pad_to_polygon_closest_nm(&pad_on_seam, &annulus);
        assert_parity(pad_to_polygon_distance_nm(&pad_on_seam, &annulus), cp_seam);
        assert_eq!(cp_seam.distance_nm, 0.0);

        // Polygon island strictly inside the hole -> 1.0 mm away from inner wall.
        let island_in_hole = Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0));
        let cp_pp = polygon_to_polygon_closest_nm(&annulus, &island_in_hole);
        assert_parity(
            polygon_to_polygon_distance_nm(&annulus, &island_in_hole),
            cp_pp,
        );
        assert!((cp_pp.distance_nm - 1_000_000.0).abs() < 2.0);

        // Polygon overlapping solid copper without touching outer edges -> 0.0.
        let inside_copper = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 4.0, 4.0));
        let cp_ov = polygon_to_polygon_closest_nm(&annulus, &inside_copper);
        assert_parity(
            polygon_to_polygon_distance_nm(&annulus, &inside_copper),
            cp_ov,
        );
        assert_eq!(cp_ov.distance_nm, 0.0);
    }

    #[test]
    fn polygon_keepout_distance_and_eroded_interior_overlap_rect_and_circle() {
        // Rectangular keepout [6, 14] x [6, 14]
        let rect_ko = Keepout {
            name: "KO_RECT".into(),
            rect: Rect::from_mm(6.0, 6.0, 14.0, 14.0),
            polygon: None,
            layers: LayerSet::All,
        };

        // Legal KiCad flush cutout around rect_ko with a Keyhole Seam:
        // distance is 0.0 (boundary touch), but eroded interior overlap (> 10 nm) is None!
        let flush_annulus = make_keyhole_annulus(
            Rect::from_mm(0.0, 0.0, 20.0, 20.0),
            Rect::from_mm(6.0, 6.0, 14.0, 14.0),
        );
        let cp_flush = polygon_to_keepout_closest_nm(&flush_annulus, &rect_ko);
        assert_parity(
            polygon_to_keepout_distance_nm(&flush_annulus, &rect_ko),
            cp_flush,
        );
        assert_eq!(cp_flush.distance_nm, 0.0);
        assert_eq!(
            polygon_overlaps_keepout_nm(&flush_annulus, &rect_ko, 10.0),
            None
        );

        // Pour penetrating rect_ko by exactly 10 nm -> still permitted (<= 10 nm).
        let pen_10 = Polygon::from_rect(Rect::new(
            Point::mm(0.0, 6.0),
            Point::nm(6_000_010, 14_000_000),
        ));
        assert_eq!(polygon_overlaps_keepout_nm(&pen_10, &rect_ko, 10.0), None);

        // Pour penetrating rect_ko by 15 nm -> flagged!
        let pen_15 = Polygon::from_rect(Rect::new(
            Point::mm(0.0, 6.0),
            Point::nm(6_000_015, 14_000_000),
        ));
        assert!(polygon_overlaps_keepout_nm(&pen_15, &rect_ko, 10.0).is_some());

        // Pour completely enclosing rect_ko -> flagged!
        let enclosing = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        assert!(polygon_overlaps_keepout_nm(&enclosing, &rect_ko, 10.0).is_some());

        // Circular keepout centered at (10, 10), radius 3 mm (32-gon)
        let circ_poly = make_circle_poly(Point::mm(10.0, 10.0), 3.0, 32);
        let circ_ko = Keepout {
            name: "KO_CIRC".into(),
            rect: circ_poly.bbox().unwrap(),
            polygon: Some(circ_poly.clone()),
            layers: LayerSet::All,
        };

        // Build a Keyhole Seam pour whose inner ring matches circ_poly with +-1 nm jitter.
        // Connect right outer edge (20, 10) to rightmost circle vertex (13, 10) so the seam stays outside the hole.
        let mut inner_jitter = circ_poly.vertices.clone();
        // Reverse vertices 1.. so inner_jitter[0] stays at (13, 10) with CW winding.
        inner_jitter[1..].reverse();
        for (idx, pt) in inner_jitter.iter_mut().enumerate() {
            let j = if idx % 2 == 0 { 1 } else { -1 };
            pt.x.0 += j;
            pt.y.0 -= j;
        }
        let mut kh_verts = vec![
            Point::mm(20.0, 10.0),
            Point::mm(20.0, 20.0),
            Point::mm(0.0, 20.0),
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0),
        ];
        kh_verts.extend_from_slice(&inner_jitter);
        kh_verts.push(inner_jitter[0]);
        let flush_circ_pour = Polygon::new(kh_verts);
        assert_eq!(
            polygon_overlaps_keepout_nm(&flush_circ_pour, &circ_ko, 10.0),
            None,
            "flush circular keepout with +-1nm jitter must not trigger >10nm overlap"
        );

        // Chord cutting > 10 nm into circular keepout (both endpoints outside circle) -> flagged!
        let chord_intruder = Polygon::from_rect(Rect::from_mm(7.0, 12.8, 13.0, 15.0));
        assert!(polygon_overlaps_keepout_nm(&chord_intruder, &circ_ko, 10.0).is_some());

        // Enclosing pour over circular keepout -> flagged!
        assert!(polygon_overlaps_keepout_nm(&enclosing, &circ_ko, 10.0).is_some());
    }

    #[test]
    fn polygon_to_board_margin_catches_enclosed_cutouts_and_allows_perforated_pours() {
        let mut b = Board::builder("cutout_board", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b.add_cutout(Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0)));
        let board = b.build();

        // Solid pour [1, 19] x [1, 19] encloses the [8, 12] x [8, 12] cutout -> margin == 0.0!
        let enclosing_pour = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
        let m_enc = polygon_to_board_margin_closest_nm(&enclosing_pour, &board);
        assert_eq!(polygon_to_board_margin_nm(&enclosing_pour, &board), 0.0);
        assert_eq!(m_enc.margin_nm, 0.0);

        // Perforated Keyhole Seam pour with 1.0 mm clearance around both outline and cutout -> margin == 1.0 mm!
        let perforated = make_keyhole_annulus(
            Rect::from_mm(1.0, 1.0, 19.0, 19.0),
            Rect::from_mm(7.0, 7.0, 13.0, 13.0),
        );
        let m_perf = polygon_to_board_margin_closest_nm(&perforated, &board);
        assert!((polygon_to_board_margin_nm(&perforated, &board) - 1_000_000.0).abs() < 2.0);
        assert!((m_perf.margin_nm - 1_000_000.0).abs() < 2.0);

        // Pour protruding 0.5 mm past outer board edge -> negative margin -0.5 mm!
        let protruding = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 20.5, 5.0));
        let m_out = polygon_to_board_margin_closest_nm(&protruding, &board);
        assert!((polygon_to_board_margin_nm(&protruding, &board) + 500_000.0).abs() < 2.0);
        assert!((m_out.margin_nm + 500_000.0).abs() < 2.0);

        // Empty polygon returns infinity.
        let empty = Polygon::new(vec![]);
        assert!(polygon_to_board_margin_nm(&empty, &board).is_infinite());
        assert!(
            polygon_to_board_margin_closest_nm(&empty, &board)
                .margin_nm
                .is_infinite()
        );

        // Non-rectangular (L-shaped) board outline where a pour crosses a re-entrant corner.
        let lb = Board::builder("l_board", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).outline_polygon(
            Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(20.0, 0.0),
                Point::mm(20.0, 10.0),
                Point::mm(10.0, 10.0),
                Point::mm(10.0, 20.0),
                Point::mm(0.0, 20.0),
            ]),
        );
        let l_board = lb.build();
        let inside_l = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 8.0, 8.0));
        assert!((polygon_to_board_margin_nm(&inside_l, &l_board) - 2_000_000.0).abs() < 2.0);
        assert!(
            (polygon_to_board_margin_closest_nm(&inside_l, &l_board).margin_nm - 2_000_000.0).abs()
                < 2.0
        );
        // Pour crossing into the excluded upper-right quadrant (10..20, 10..20).
        let outside_l = Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0));
        assert!(polygon_to_board_margin_nm(&outside_l, &l_board) < 0.0);
        assert!(polygon_to_board_margin_closest_nm(&outside_l, &l_board).margin_nm < 0.0);
    }

    #[test]
    fn polygon_overlaps_keepout_covers_rect_and_poly_branches() {
        // Invalid polygon never overlaps.
        let rect_ko = Keepout {
            name: "RK".to_string(),
            rect: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
            polygon: None,
            layers: LayerSet::All,
        };
        assert!(polygon_overlaps_keepout_nm(&Polygon::new(vec![]), &rect_ko, 10.0).is_none());

        // Disjoint bbox returns None.
        let far = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 5.0, 5.0));
        assert!(polygon_overlaps_keepout_nm(&far, &rect_ko, 10.0).is_none());

        // Flush touching at x == 10.0 mm does not penetrate by 10 nm.
        let flush = Polygon::from_rect(Rect::from_mm(5.0, 10.0, 10.0, 20.0));
        assert!(polygon_overlaps_keepout_nm(&flush, &rect_ko, 10.0).is_none());

        // Rectangular keepout: thin strip crossing middle (no vertex inside, center inside poly).
        let enclosing = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        assert!(polygon_overlaps_keepout_nm(&enclosing, &rect_ko, 10.0).is_some());

        // Rectangular keepout: corner vertex inside inner rect (center outside poly).
        let corner_in = Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0));
        assert!(polygon_overlaps_keepout_nm(&corner_in, &rect_ko, 10.0).is_some());

        // Rectangular keepout: thin vertical strip crossing through x=11..12 without containing center (15,15)
        // and with vertices outside y=10..20.
        let strip = Polygon::from_rect(Rect::from_mm(11.0, 5.0, 12.0, 25.0));
        assert!(polygon_overlaps_keepout_nm(&strip, &rect_ko, 10.0).is_some());

        // Polygonal keepout (CCW triangle) + CW triangle.
        let tri_ccw = Polygon::new(vec![
            Point::mm(10.0, 10.0),
            Point::mm(20.0, 10.0),
            Point::mm(15.0, 20.0),
        ]);
        let poly_ko_ccw = Keepout {
            name: "PK_CCW".to_string(),
            rect: tri_ccw.bbox().unwrap(),
            polygon: Some(tri_ccw.clone()),
            layers: LayerSet::All,
        };
        let tri_cw = Polygon::new(vec![
            Point::mm(10.0, 10.0),
            Point::mm(15.0, 20.0),
            Point::mm(20.0, 10.0),
        ]);
        let poly_ko_cw = Keepout {
            name: "PK_CW".to_string(),
            rect: tri_cw.bbox().unwrap(),
            polygon: Some(tri_cw),
            layers: LayerSet::All,
        };

        // Branch 1: zone vertex strictly inside keepout.
        let v_inside = Polygon::from_rect(Rect::from_mm(14.0, 12.0, 25.0, 15.0));
        assert!(polygon_overlaps_keepout_nm(&v_inside, &poly_ko_ccw, 10.0).is_some());

        // Branch 2: crossing chord (no zone vertex inside keepout).
        let chord = Polygon::from_rect(Rect::from_mm(5.0, 13.0, 25.0, 14.0));
        assert!(polygon_overlaps_keepout_nm(&chord, &poly_ko_ccw, 10.0).is_some());

        // Branch 3: enclosing pour (no zone vertices or edges touch keepout) for both CCW and CW.
        assert!(polygon_overlaps_keepout_nm(&enclosing, &poly_ko_ccw, 10.0).is_some());
        assert!(polygon_overlaps_keepout_nm(&enclosing, &poly_ko_cw, 10.0).is_some());

        // Disjoint from triangle even though inside triangle bbox (upper-left corner of bbox).
        let bbox_only = Polygon::from_rect(Rect::from_mm(10.0, 18.0, 11.0, 20.0));
        assert!(polygon_overlaps_keepout_nm(&bbox_only, &poly_ko_ccw, 10.0).is_none());

        // Branch 4: tiny keepout where inward edge offset overshoots, caught by centroid fallback.
        let tiny_tri = Polygon::new(vec![
            Point::nm(10_000_000, 10_000_000),
            Point::nm(10_000_020, 10_000_000),
            Point::nm(10_000_010, 10_000_020),
        ]);
        let tiny_ko = Keepout {
            name: "TINY".to_string(),
            rect: tiny_tri.bbox().unwrap(),
            polygon: Some(tiny_tri),
            layers: LayerSet::All,
        };
        assert!(polygon_overlaps_keepout_nm(&enclosing, &tiny_ko, 2.0).is_some());
    }

    #[test]
    fn polygon_to_keepout_and_segments_intersect_edge_cases() {
        let rect_ko = Keepout {
            name: "RK".to_string(),
            rect: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
            polygon: None,
            layers: LayerSet::All,
        };
        // Empty polygon -> infinity
        assert!(polygon_to_keepout_distance_nm(&Polygon::new(vec![]), &rect_ko).is_infinite());
        assert!(
            polygon_to_keepout_closest_nm(&Polygon::new(vec![]), &rect_ko)
                .distance_nm
                .is_infinite()
        );
        // Disjoint polygon -> exact 2.0 mm distance
        let left = Polygon::from_rect(Rect::from_mm(4.0, 12.0, 8.0, 18.0));
        assert!((polygon_to_keepout_distance_nm(&left, &rect_ko) - 2_000_000.0).abs() < 1.0);
        let cp = polygon_to_keepout_closest_nm(&left, &rect_ko);
        assert!((cp.distance_nm - 2_000_000.0).abs() < 1.0);
        // Polygon enclosing rect_ko -> 0.0
        let big = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        assert_eq!(polygon_to_keepout_distance_nm(&big, &rect_ko), 0.0);
        assert_eq!(
            polygon_to_keepout_closest_nm(&big, &rect_ko).distance_nm,
            0.0
        );
        // Polygon vertex inside rect_ko -> 0.0
        let inside = Polygon::from_rect(Rect::from_mm(12.0, 12.0, 14.0, 14.0));
        assert_eq!(polygon_to_keepout_distance_nm(&inside, &rect_ko), 0.0);
        assert_eq!(
            polygon_to_keepout_closest_nm(&inside, &rect_ko).distance_nm,
            0.0
        );

        // segments_intersect: proper crossing, T-junction, collinear overlap, collinear disjoint, parallel
        let s1 = Segment::new(Point::nm(0, 0), Point::nm(10, 10));
        let s2 = Segment::new(Point::nm(0, 10), Point::nm(10, 0));
        assert_eq!(segments_intersect(s1, s2), Some(Point::nm(5, 5)));
        // T-junction at (5, 0)
        let h = Segment::new(Point::nm(0, 0), Point::nm(10, 0));
        let v_touch = Segment::new(Point::nm(5, 0), Point::nm(5, 10));
        assert_eq!(segments_intersect(h, v_touch), Some(Point::nm(5, 0)));
        assert_eq!(segments_intersect(v_touch, h), Some(Point::nm(5, 0)));
        // Collinear overlapping vs disjoint
        let h_overlap = Segment::new(Point::nm(6, 0), Point::nm(15, 0));
        assert!(segments_intersect(h, h_overlap).is_some());
        let h_disjoint = Segment::new(Point::nm(12, 0), Point::nm(20, 0));
        assert!(segments_intersect(h, h_disjoint).is_none());
        // Parallel non-collinear
        let h_par = Segment::new(Point::nm(0, 2), Point::nm(10, 2));
        assert!(segments_intersect(h, h_par).is_none());
        // Non-crossing skew segments whose lines intersect outside the segments
        let skew_a = Segment::new(Point::nm(0, 0), Point::nm(4, 0));
        let skew_b = Segment::new(Point::nm(5, 1), Point::nm(5, 5));
        assert!(segments_intersect(skew_a, skew_b).is_none());

        // point_to_outline_margin_closest_nm on all 4 sides + outside
        let outline = Rect::from_mm(0.0, 0.0, 20.0, 10.0);
        assert_eq!(
            point_to_outline_margin_closest_nm(Point::mm(1.0, 5.0), outline).boundary_point,
            Point::mm(0.0, 5.0)
        );
        assert_eq!(
            point_to_outline_margin_closest_nm(Point::mm(19.0, 5.0), outline).boundary_point,
            Point::mm(20.0, 5.0)
        );
        assert_eq!(
            point_to_outline_margin_closest_nm(Point::mm(10.0, 1.0), outline).boundary_point,
            Point::mm(10.0, 0.0)
        );
        assert_eq!(
            point_to_outline_margin_closest_nm(Point::mm(10.0, 9.0), outline).boundary_point,
            Point::mm(10.0, 10.0)
        );
        let m_ext = point_to_outline_margin_closest_nm(Point::mm(-2.0, 5.0), outline);
        assert!((m_ext.margin_nm + 2_000_000.0).abs() < 1.0);
        assert_eq!(m_ext.boundary_point, Point::mm(0.0, 5.0));
    }
}
