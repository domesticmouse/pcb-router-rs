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

mod board;
mod copper_graphic;
mod pad;
mod polygon;
mod segment;

pub use self::board::*;
pub use self::copper_graphic::*;
pub use self::pad::*;
pub use self::polygon::*;
pub use self::segment::*;

use crate::geom::Point;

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
