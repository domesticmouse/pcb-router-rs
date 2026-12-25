use std::f64::consts::PI;

use crate::board::{Pad, PadShape};
use crate::geom::{Point, Segment};

use super::segment::{point_to_segment_f64, segment_to_local_box_f64, segment_to_segment_f64};
use super::{ClosestPoints, Vec2};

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
