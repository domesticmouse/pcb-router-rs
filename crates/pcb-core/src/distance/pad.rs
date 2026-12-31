use std::f64::consts::PI;

use crate::board::{DrillShape, Pad, PadShape};
use crate::geom::{Point, Polygon, Segment};
use crate::units::Nm;

use super::segment::{point_to_segment_f64, segment_to_local_box_f64, segment_to_segment_f64};
use super::{ClosestPoints, SignedMargin, Vec2};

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
            origin: pad.copper_center(),
            rot: PadRotation::from_mdeg(effective_rotation_mdeg(pad)),
        }
    }

    #[inline]
    fn for_pad_drill(pad: &Pad, drill: DrillShape) -> Self {
        let rot_mdeg = match drill {
            DrillShape::Circle(_) => 0,
            DrillShape::Oval { .. } => pad.rotation_mdeg.rem_euclid(360_000),
        };
        Self {
            origin: pad.position,
            rot: PadRotation::from_mdeg(rot_mdeg),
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
    fn from_shape(shape: &PadShape) -> Option<Self> {
        match shape {
            PadShape::Circle { diameter } => Some(Self::Point {
                radius: diameter.abs().half_f64(),
            }),
            PadShape::Rect { width, height } => Some(Self::Box {
                hx: width.abs().half_f64(),
                hy: height.abs().half_f64(),
                radius: 0.0,
            }),
            PadShape::RoundRect {
                width,
                height,
                corner_radius,
            } => {
                let hx = width.abs().half_f64();
                let hy = height.abs().half_f64();
                let radius = (corner_radius.0 as f64).clamp(0.0, hx.min(hy));
                Some(Self::Box {
                    hx: hx - radius,
                    hy: hy - radius,
                    radius,
                })
            }
            PadShape::Oval { width, height } => {
                let w = width.abs().0 as f64;
                let h = height.abs().0 as f64;
                if w >= h {
                    let radius = h * 0.5;
                    let half_span = (w - h) * 0.5;
                    Some(Self::Capsule {
                        a: Vec2::new(-half_span, 0.0),
                        b: Vec2::new(half_span, 0.0),
                        radius,
                    })
                } else {
                    let radius = w * 0.5;
                    let half_span = (h - w) * 0.5;
                    Some(Self::Capsule {
                        a: Vec2::new(0.0, -half_span),
                        b: Vec2::new(0.0, half_span),
                        radius,
                    })
                }
            }
            PadShape::Polygons(_) => None,
        }
    }

    #[inline]
    fn from_drill(drill: DrillShape) -> Self {
        Self::from_shape(&drill.as_pad_shape()).expect("drill shape is always analytic")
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

// ---------------------------------------------------------------------------
// Pad-local f64 polygon helpers (zero-allocation for PadShape::Polygons)
// ---------------------------------------------------------------------------

/// Ray-casting + boundary point-in-polygon test in pad-local `f64` coordinates.
fn point_in_local_polygon_f64(p: Vec2, poly: &Polygon) -> bool {
    let n = poly.vertices.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    for i in 0..n {
        let a = Vec2::from_point(poly.vertices[i]);
        let b = Vec2::from_point(poly.vertices[(i + 1) % n]);
        if point_to_segment_f64(p, a, b).0 <= 1e-9 {
            return true;
        }
        if (a.y > p.y) != (b.y > p.y) {
            let x_int = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if p.x < x_int {
                inside = !inside;
            }
        }
    }
    inside
}

/// Filled-region distance and closest point on `poly` to `p` in pad-local `f64` coordinates.
fn point_to_local_polygon_f64(p: Vec2, poly: &Polygon) -> (f64, Vec2) {
    let n = poly.vertices.len();
    if n == 0 {
        return (f64::INFINITY, p);
    }
    if point_in_local_polygon_f64(p, poly) {
        return (0.0, p);
    }
    let mut best_d = f64::INFINITY;
    let mut best_pt = Vec2::from_point(poly.vertices[0]);
    for i in 0..n {
        let a = Vec2::from_point(poly.vertices[i]);
        let b = Vec2::from_point(poly.vertices[(i + 1) % n]);
        let (d, pt) = point_to_segment_f64(p, a, b);
        if d < best_d {
            best_d = d;
            best_pt = pt;
            if d == 0.0 {
                break;
            }
        }
    }
    (best_d, best_pt)
}

/// Filled-region distance and closest points `(dist, on_seg, on_poly)` between segment `la -> lb`
/// and `poly` in pad-local `f64` coordinates.
fn segment_to_local_polygon_f64(la: Vec2, lb: Vec2, poly: &Polygon) -> (f64, Vec2, Vec2) {
    let n = poly.vertices.len();
    if n == 0 {
        return (f64::INFINITY, la, la);
    }
    if point_in_local_polygon_f64(la, poly) {
        return (0.0, la, la);
    }
    if point_in_local_polygon_f64(lb, poly) {
        return (0.0, lb, lb);
    }
    let mut best = (f64::INFINITY, la, Vec2::from_point(poly.vertices[0]));
    for i in 0..n {
        let va = Vec2::from_point(poly.vertices[i]);
        let vb = Vec2::from_point(poly.vertices[(i + 1) % n]);
        let (d, on_seg, on_edge) = segment_to_segment_f64(la, lb, va, vb);
        if d < best.0 {
            best = (d, on_seg, on_edge);
            if d == 0.0 {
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
    let lp = frame.world_to_local(p);
    if let PadShape::Polygons(polys) = &pad.shape {
        let mut best = f64::INFINITY;
        for poly in polys {
            let (d, _) = point_to_local_polygon_f64(lp, poly);
            best = best.min(d);
            if best == 0.0 {
                break;
            }
        }
        return best;
    }
    let core = PadCore::from_shape(&pad.shape).expect("handled Polygons above");
    let hit = core.closest_to_point(lp);
    (hit.core_dist - core.radius()).max(0.0)
}

/// Closest points between point `p` (`point_a`) and `pad`'s copper boundary (`point_b`).
pub fn point_to_pad_closest_nm(p: Point, pad: &Pad) -> ClosestPoints {
    let frame = PadFrame::for_pad(pad);
    let lp = frame.world_to_local(p);
    if let PadShape::Polygons(polys) = &pad.shape {
        let mut best_d = f64::INFINITY;
        let mut best_pt = lp;
        for poly in polys {
            let (d, pt) = point_to_local_polygon_f64(lp, poly);
            if d < best_d {
                best_d = d;
                best_pt = pt;
                if d == 0.0 {
                    return ClosestPoints {
                        distance_nm: 0.0,
                        point_a: p,
                        point_b: p,
                    };
                }
            }
        }
        return ClosestPoints {
            distance_nm: best_d,
            point_a: p,
            point_b: frame.local_to_world(best_pt),
        };
    }
    let core = PadCore::from_shape(&pad.shape).expect("handled Polygons above");
    let hit = core.closest_to_point(lp);
    hit.expand_to_world(frame, p, core.radius())
}

// ---------------------------------------------------------------------------
// Segment <-> Pad
// ---------------------------------------------------------------------------

/// Centerline-to-pad-edge distance in nanometers from segment `seg` to `pad`'s copper shape
/// (subtract the track's half-width to obtain edge-to-edge clearance).
pub fn segment_to_pad_distance_nm(seg: Segment, pad: &Pad) -> f64 {
    let frame = PadFrame::for_pad(pad);
    let la = frame.world_to_local(seg.start);
    let lb = frame.world_to_local(seg.end);
    if let PadShape::Polygons(polys) = &pad.shape {
        let mut best = f64::INFINITY;
        for poly in polys {
            let (d, _, _) = segment_to_local_polygon_f64(la, lb, poly);
            best = best.min(d);
            if best == 0.0 {
                break;
            }
        }
        return best;
    }
    let core = PadCore::from_shape(&pad.shape).expect("handled Polygons above");
    let hit = core.closest_to_segment(la, lb);
    (hit.core_dist - core.radius()).max(0.0)
}

/// Closest points between segment `seg` (`point_a`) and `pad`'s copper boundary (`point_b`).
pub fn segment_to_pad_closest_nm(seg: Segment, pad: &Pad) -> ClosestPoints {
    let frame = PadFrame::for_pad(pad);
    let la = frame.world_to_local(seg.start);
    let lb = frame.world_to_local(seg.end);
    if let PadShape::Polygons(polys) = &pad.shape {
        let mut best = (f64::INFINITY, la, la);
        for poly in polys {
            let cand = segment_to_local_polygon_f64(la, lb, poly);
            if cand.0 < best.0 {
                best = cand;
                if cand.0 == 0.0 {
                    break;
                }
            }
        }
        return ClosestPoints {
            distance_nm: best.0,
            point_a: frame.local_to_world(best.1),
            point_b: frame.local_to_world(best.2),
        };
    }
    let core = PadCore::from_shape(&pad.shape).expect("handled Polygons above");
    let hit = core.closest_to_segment(la, lb);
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
    let core_a = PadCore::from_shape(&a.shape).expect("analytic shape A");
    let core_b = PadCore::from_shape(&b.shape).expect("analytic shape B");
    let b_center = b.copper_center();
    match (core_a, core_b) {
        (PadCore::Point { radius: ra }, PadCore::Point { radius: rb }) => {
            let frame = PadFrame::for_pad(a);
            let cb = frame.world_to_local(b_center);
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
            let cb = frame.world_to_local(b_center);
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
            let cb = frame.world_to_local(b_center);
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
            let cb = frame.world_to_local(b_center);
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
            let cb = frame.world_to_local(b_center);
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

/// Closest points between a polygonal pad `a` (`point_a`) and an analytic pad `b` (`point_b`).
fn polygons_pad_to_analytic_pad_closest(
    a: &Pad,
    polys_a: &[Polygon],
    b: &Pad,
    core_b: PadCore,
) -> ClosestPoints {
    let frame_a = PadFrame::for_pad(a);
    let b_center = b.copper_center();
    let b_in_a = frame_a.world_to_local(b_center);
    if polys_a
        .iter()
        .any(|poly| point_in_local_polygon_f64(b_in_a, poly))
    {
        return ClosestPoints {
            distance_nm: 0.0,
            point_a: b_center,
            point_b: b_center,
        };
    }

    let frame_b = PadFrame::for_pad(b);
    let a_in_b = frame_b.world_to_local(a.copper_center());
    let rel_rot = PadRotation::from_mdeg(effective_rotation_mdeg(a) - effective_rotation_mdeg(b));
    let radius_b = core_b.radius();
    let mut best: Option<CoreClosest> = None;

    for poly in polys_a {
        let n = poly.vertices.len();
        if n == 0 {
            continue;
        }
        for i in 0..n {
            let va = a_in_b.add(rel_rot.rotate(Vec2::from_point(poly.vertices[i])));
            let vb = a_in_b.add(rel_rot.rotate(Vec2::from_point(poly.vertices[(i + 1) % n])));
            let hit = core_b.closest_to_segment(va, vb);
            if best.is_none_or(|b_hit| hit.core_dist < b_hit.core_dist) {
                best = Some(hit);
                if hit.core_dist <= radius_b {
                    let pt = frame_b.local_to_world(hit.local_a);
                    return ClosestPoints {
                        distance_nm: 0.0,
                        point_a: pt,
                        point_b: pt,
                    };
                }
            }
        }
    }

    match best {
        Some(hit) => {
            let world_a = frame_b.local_to_world(hit.local_a);
            hit.expand_to_world(frame_b, world_a, radius_b)
        }
        None => ClosestPoints {
            distance_nm: f64::INFINITY,
            point_a: a.copper_center(),
            point_b: b_center,
        },
    }
}

/// Closest points between two polygonal pads `a` (`point_a`) and `b` (`point_b`).
fn polygons_pad_to_polygons_pad_closest(
    a: &Pad,
    polys_a: &[Polygon],
    b: &Pad,
    polys_b: &[Polygon],
) -> ClosestPoints {
    let frame_a = PadFrame::for_pad(a);
    let cb = frame_a.world_to_local(b.copper_center());
    let rel_rot = PadRotation::from_mdeg(effective_rotation_mdeg(b) - effective_rotation_mdeg(a));

    let mut best = (f64::INFINITY, Vec2::new(0.0, 0.0), cb);
    for pa in polys_a {
        let na = pa.vertices.len();
        if na == 0 {
            continue;
        }
        let va0 = Vec2::from_point(pa.vertices[0]);
        let va0_in_b = rel_rot.unrotate(va0.sub(cb));
        for pb in polys_b {
            let nb = pb.vertices.len();
            if nb == 0 {
                continue;
            }
            let vb0_in_a = cb.add(rel_rot.rotate(Vec2::from_point(pb.vertices[0])));
            if point_in_local_polygon_f64(vb0_in_a, pa) {
                let pt = frame_a.local_to_world(vb0_in_a);
                return ClosestPoints {
                    distance_nm: 0.0,
                    point_a: pt,
                    point_b: pt,
                };
            }
            if point_in_local_polygon_f64(va0_in_b, pb) {
                let pt = frame_a.local_to_world(va0);
                return ClosestPoints {
                    distance_nm: 0.0,
                    point_a: pt,
                    point_b: pt,
                };
            }
            for ia in 0..na {
                let a0 = Vec2::from_point(pa.vertices[ia]);
                let a1 = Vec2::from_point(pa.vertices[(ia + 1) % na]);
                for ib in 0..nb {
                    let b0 = cb.add(rel_rot.rotate(Vec2::from_point(pb.vertices[ib])));
                    let b1 = cb.add(rel_rot.rotate(Vec2::from_point(pb.vertices[(ib + 1) % nb])));
                    let (d, la, lb) = segment_to_segment_f64(a0, a1, b0, b1);
                    if d < best.0 {
                        best = (d, la, lb);
                        if d == 0.0 {
                            let pt = frame_a.local_to_world(la);
                            return ClosestPoints {
                                distance_nm: 0.0,
                                point_a: pt,
                                point_b: pt,
                            };
                        }
                    }
                }
            }
        }
    }

    ClosestPoints {
        distance_nm: best.0,
        point_a: frame_a.local_to_world(best.1),
        point_b: frame_a.local_to_world(best.2),
    }
}

/// Edge-to-edge copper distance in nanometers between pads `a` and `b`
/// (0.0 if touching or overlapping).
pub fn pad_to_pad_distance_nm(a: &Pad, b: &Pad) -> f64 {
    match (&a.shape, &b.shape) {
        (PadShape::Polygons(_), _) | (_, PadShape::Polygons(_)) => {
            pad_to_pad_closest_nm(a, b).distance_nm
        }
        _ => pad_to_pad_core_closest(a, b).distance_nm(),
    }
}

/// Closest points between pad `a`'s copper boundary (`point_a`) and pad `b`'s copper boundary
/// (`point_b`), or a shared contact/interior point when `distance_nm == 0.0`.
pub fn pad_to_pad_closest_nm(a: &Pad, b: &Pad) -> ClosestPoints {
    match (&a.shape, &b.shape) {
        (PadShape::Polygons(polys_a), PadShape::Polygons(polys_b)) => {
            polygons_pad_to_polygons_pad_closest(a, polys_a, b, polys_b)
        }
        (PadShape::Polygons(polys_a), _) => {
            let core_b = PadCore::from_shape(&b.shape).expect("analytic shape B");
            polygons_pad_to_analytic_pad_closest(a, polys_a, b, core_b)
        }
        (_, PadShape::Polygons(polys_b)) => {
            let core_a = PadCore::from_shape(&a.shape).expect("analytic shape A");
            let cp = polygons_pad_to_analytic_pad_closest(b, polys_b, a, core_a);
            ClosestPoints {
                distance_nm: cp.distance_nm,
                point_a: cp.point_b,
                point_b: cp.point_a,
            }
        }
        _ => pad_to_pad_core_closest(a, b).expand_to_world(),
    }
}

// ---------------------------------------------------------------------------
// Point / Segment / Via <-> Pad Drill (Circle or rotated Oval capsule)
// ---------------------------------------------------------------------------

/// Edge distance in nanometers from point `p` to `pad`'s drill barrel (`0.0` if inside or touching),
/// or `None` when `pad.drill` is `None`.
pub fn point_to_pad_drill_distance_nm(p: Point, pad: &Pad) -> Option<f64> {
    let drill = pad.drill?;
    let frame = PadFrame::for_pad_drill(pad, drill);
    let core = PadCore::from_drill(drill);
    let hit = core.closest_to_point(frame.world_to_local(p));
    Some((hit.core_dist - core.radius()).max(0.0))
}

/// Closest points between point `p` (`point_a`) and `pad`'s drill barrel boundary (`point_b`),
/// or `None` when `pad.drill` is `None`.
pub fn point_to_pad_drill_closest_nm(p: Point, pad: &Pad) -> Option<ClosestPoints> {
    let drill = pad.drill?;
    let frame = PadFrame::for_pad_drill(pad, drill);
    let core = PadCore::from_drill(drill);
    let hit = core.closest_to_point(frame.world_to_local(p));
    Some(hit.expand_to_world(frame, p, core.radius()))
}

/// Signed distance in nanometers from point `p` to `pad`'s drill barrel boundary:
/// `> 0.0` strictly outside the drill barrel, `== 0.0` on its boundary, `< 0.0` strictly inside.
/// Returns `None` when `pad.drill` is `None`.
pub fn point_to_pad_drill_signed_margin_nm(p: Point, pad: &Pad) -> Option<f64> {
    let drill = pad.drill?;
    let frame = PadFrame::for_pad_drill(pad, drill);
    let core = PadCore::from_drill(drill);
    let hit = core.closest_to_point(frame.world_to_local(p));
    Some(hit.core_dist - core.radius())
}

/// Signed margin from point `p` to `pad`'s drill barrel boundary with exact boundary witness,
/// or `None` when `pad.drill` is `None`.
pub fn point_to_pad_drill_signed_margin_closest_nm(p: Point, pad: &Pad) -> Option<SignedMargin> {
    let drill = pad.drill?;
    let frame = PadFrame::for_pad_drill(pad, drill);
    let core = PadCore::from_drill(drill);
    let radius = core.radius();
    let hit = core.closest_to_point(frame.world_to_local(p));
    let margin_nm = hit.core_dist - radius;
    let boundary_point = if hit.core_dist > 0.0 {
        let local_edge = hit.local_core.add(
            hit.local_a
                .sub(hit.local_core)
                .scale(radius / hit.core_dist),
        );
        frame.local_to_world(local_edge)
    } else {
        // Point lies directly on the drill core axis (or center). Project outward along a normal.
        let local_edge = match core {
            PadCore::Capsule { a, .. } if a.x.abs() >= a.y.abs() => {
                Vec2::new(hit.local_core.x, radius)
            }
            _ => Vec2::new(radius, hit.local_core.y),
        };
        frame.local_to_world(local_edge)
    };
    Some(SignedMargin {
        margin_nm,
        feature_point: p,
        boundary_point,
    })
}

/// Centerline-to-drill-barrel-edge distance in nanometers from segment `seg` to `pad`'s drill
/// barrel (`0.0` if touching or crossing), or `None` when `pad.drill` is `None`.
pub fn segment_to_pad_drill_distance_nm(seg: Segment, pad: &Pad) -> Option<f64> {
    let drill = pad.drill?;
    let frame = PadFrame::for_pad_drill(pad, drill);
    let core = PadCore::from_drill(drill);
    let hit = core.closest_to_segment(
        frame.world_to_local(seg.start),
        frame.world_to_local(seg.end),
    );
    Some((hit.core_dist - core.radius()).max(0.0))
}

/// Closest points between segment `seg` (`point_a`) and `pad`'s drill barrel boundary (`point_b`),
/// or `None` when `pad.drill` is `None`.
pub fn segment_to_pad_drill_closest_nm(seg: Segment, pad: &Pad) -> Option<ClosestPoints> {
    let drill = pad.drill?;
    let frame = PadFrame::for_pad_drill(pad, drill);
    let core = PadCore::from_drill(drill);
    let hit = core.closest_to_segment(
        frame.world_to_local(seg.start),
        frame.world_to_local(seg.end),
    );
    let world_a = frame.local_to_world(hit.local_a);
    Some(hit.expand_to_world(frame, world_a, core.radius()))
}

/// Signed barrel-to-barrel separation in nanometers between a circular via drill
/// `(via_pos, via_drill)` and `pad`'s drill barrel (`Circle` or rotated `Oval`), together with
/// a midpoint witness for DRC reporting.
///
/// - `< 0.0`: physical **Drill Overlap** (barrels intersect).
/// - `>= 0.0`: **Hole-to-Hole Clearance** between the two drilled barrels.
/// - Returns `None` when `pad.drill` is `None`.
pub fn via_drill_to_pad_drill_separation_nm(
    via_pos: Point,
    via_drill: Nm,
    pad: &Pad,
) -> Option<(f64, Point)> {
    let drill = pad.drill?;
    let frame = PadFrame::for_pad_drill(pad, drill);
    let core = PadCore::from_drill(drill);
    let hit = core.closest_to_point(frame.world_to_local(via_pos));
    let sep = hit.core_dist - core.radius() - via_drill.half_f64();
    let pad_core_world = frame.local_to_world(hit.local_core);
    let midpoint = Point::nm(
        via_pos.x.0.midpoint(pad_core_world.x.0),
        via_pos.y.0.midpoint(pad_core_world.y.0),
    );
    Some((sep, midpoint))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_in_local_polygon_degenerate_and_slanted() {
        // n < 3 must return false even if point lies on the degenerate segment.
        let deg2 = Polygon::new(vec![Point::mm(0.0, 0.0), Point::mm(4.0, 0.0)]);
        assert!(!point_in_local_polygon_f64(Vec2::new(2e6, 0.0), &deg2));
        let deg1 = Polygon::new(vec![Point::mm(2.0, 0.0)]);
        assert!(!point_in_local_polygon_f64(Vec2::new(2e6, 0.0), &deg1));

        // Slanted triangle with non-zero a.x and non-axis-aligned edges:
        // (1, 1) -> (5, 2) -> (2, 5)
        let tri = Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(5.0, 2.0),
            Point::mm(2.0, 5.0),
        ]);
        // Strictly inside
        assert!(point_in_local_polygon_f64(Vec2::new(2.5e6, 2.5e6), &tri));
        // Strictly outside to the right of slanted edge (5,2)-(2,5) (at y=3.5, x_int=3.5)
        assert!(!point_in_local_polygon_f64(Vec2::new(3.8e6, 3.5e6), &tri));
        // Strictly inside just left of slanted edge (at y=3.5, x_int=3.5)
        assert!(point_in_local_polygon_f64(Vec2::new(3.2e6, 3.5e6), &tri));
        // Strictly outside to the left of slanted edge (1,1)-(2,5) (at y=3.0, x_int=1.5)
        assert!(!point_in_local_polygon_f64(Vec2::new(1.2e6, 3.0e6), &tri));
        // Strictly inside just right of slanted edge (1,1)-(2,5) (at y=3.0, x_int=1.5)
        assert!(point_in_local_polygon_f64(Vec2::new(1.8e6, 3.0e6), &tri));
    }

    #[test]
    fn local_polygon_tie_breaking_keeps_first_edge_witness() {
        // U-shaped / V-shaped or square polygon: point at (0, 2) outside square [0..4]x[0..4]?
        // Better: point at (2, 2) inside a C-notch? No, point_to_local_polygon returns 0 if inside.
        // Use a concave C-shape: outer [0,0]->[6,0]->[6,6]->[0,6]->[0,4]->[4,4]->[4,2]->[0,2].
        // Actually simpler: two parallel facing edges of a concave polygon:
        // (0,0)-(4,0)-(4,1)-(1,1)-(1,3)-(4,3)-(4,4)-(0,4).
        // Point at (3, 2) is strictly outside the C-shape, equidistant (1 mm) from edge (4,1)-(1,1)
        // at (3, 1) and edge (1,3)-(4,3) at (3, 3)!
        let c_poly = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(4.0, 0.0),
            Point::mm(4.0, 1.0),
            Point::mm(1.0, 1.0),
            Point::mm(1.0, 3.0),
            Point::mm(4.0, 3.0),
            Point::mm(4.0, 4.0),
            Point::mm(0.0, 4.0),
        ]);
        let (d, pt) = point_to_local_polygon_f64(Vec2::new(3e6, 2e6), &c_poly);
        assert!((d - 1e6).abs() < 1e-6);
        // Edge 2 is (4,1)-(1,1) (y = 1), which comes before edge 4 (1,3)-(4,3) (y = 3).
        assert!((pt.y - 1e6).abs() < 1e-6, "expected y=1e6, got {}", pt.y);

        let (sd, _, spt) =
            segment_to_local_polygon_f64(Vec2::new(2.5e6, 2e6), Vec2::new(3.5e6, 2e6), &c_poly);
        assert!((sd - 1e6).abs() < 1e-6);
        assert!((spt.y - 1e6).abs() < 1e-6, "expected y=1e6, got {}", spt.y);
    }
}
