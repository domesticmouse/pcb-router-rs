use crate::units::Nm;

/// A 2D point on the PCB plane in canonical nanometer coordinates.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Point {
    pub x: Nm,
    pub y: Nm,
}

impl Point {
    #[inline]
    pub const fn new(x: Nm, y: Nm) -> Self {
        Self { x, y }
    }

    #[inline]
    pub const fn nm(x: i64, y: i64) -> Self {
        Self {
            x: Nm(x),
            y: Nm(y),
        }
    }

    #[inline]
    pub fn mm(x: f64, y: f64) -> Self {
        Self {
            x: Nm::from_mm(x),
            y: Nm::from_mm(y),
        }
    }

    /// Manhattan distance in nanometers.
    #[inline]
    pub const fn manhattan_distance(self, other: Self) -> Nm {
        Nm((self.x.0 - other.x.0).abs() + (self.y.0 - other.y.0).abs())
    }

    /// Exact squared Euclidean distance in `nm²` using `i128` to prevent overflow.
    #[inline]
    pub const fn distance_sq_i128(self, other: Self) -> i128 {
        let dx = (self.x.0 - other.x.0) as i128;
        let dy = (self.y.0 - other.y.0) as i128;
        dx * dx + dy * dy
    }

    /// Euclidean distance in nanometers as `f64`.
    #[inline]
    pub fn distance_nm(self, other: Self) -> f64 {
        (self.distance_sq_i128(other) as f64).sqrt()
    }
}

/// An axis-aligned rectangle normalized so `min.x <= max.x` and `min.y <= max.y`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Rect {
    pub min: Point,
    pub max: Point,
}

impl Rect {
    /// Construct a normalized rectangle from two opposite corners.
    pub fn new(a: Point, b: Point) -> Self {
        Self {
            min: Point::new(a.x.min(b.x), a.y.min(b.y)),
            max: Point::new(a.x.max(b.x), a.y.max(b.y)),
        }
    }

    /// Construct a normalized rectangle from millimeter coordinates.
    pub fn from_mm(x1: f64, y1: f64, x2: f64, y2: f64) -> Self {
        Self::new(Point::mm(x1, y1), Point::mm(x2, y2))
    }

    /// Construct a rectangle centered on `center` with the given `width` and `height`.
    pub fn from_center_size(center: Point, width: Nm, height: Nm) -> Self {
        let hw = width.abs().half();
        let hh = height.abs().half();
        Self {
            min: Point::new(center.x - hw, center.y - hh),
            max: Point::new(center.x + hw, center.y + hh),
        }
    }

    #[inline]
    pub const fn width(&self) -> Nm {
        Nm(self.max.x.0 - self.min.x.0)
    }

    #[inline]
    pub const fn height(&self) -> Nm {
        Nm(self.max.y.0 - self.min.y.0)
    }

    #[inline]
    pub const fn center(&self) -> Point {
        Point::new(
            Nm(self.min.x.0 + (self.max.x.0 - self.min.x.0) / 2),
            Nm(self.min.y.0 + (self.max.y.0 - self.min.y.0) / 2),
        )
    }

    #[inline]
    pub const fn contains_point(&self, p: Point) -> bool {
        p.x.0 >= self.min.x.0
            && p.x.0 <= self.max.x.0
            && p.y.0 >= self.min.y.0
            && p.y.0 <= self.max.y.0
    }

    /// Expand rectangle outward by `margin` on all four sides.
    #[inline]
    pub const fn expand(&self, margin: Nm) -> Self {
        Self {
            min: Point::new(Nm(self.min.x.0 - margin.0), Nm(self.min.y.0 - margin.0)),
            max: Point::new(Nm(self.max.x.0 + margin.0), Nm(self.max.y.0 + margin.0)),
        }
    }

    /// Shrink rectangle inward by `margin` on all four sides.
    /// Returns `None` if the resulting rectangle would be inverted.
    #[inline]
    pub const fn inset(&self, margin: Nm) -> Option<Self> {
        let min_x = self.min.x.0 + margin.0;
        let min_y = self.min.y.0 + margin.0;
        let max_x = self.max.x.0 - margin.0;
        let max_y = self.max.y.0 - margin.0;
        if min_x > max_x || min_y > max_y {
            None
        } else {
            Some(Self {
                min: Point::new(Nm(min_x), Nm(min_y)),
                max: Point::new(Nm(max_x), Nm(max_y)),
            })
        }
    }
}

/// A line segment between two points.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct Segment {
    pub start: Point,
    pub end: Point,
}

impl Segment {
    #[inline]
    pub const fn new(start: Point, end: Point) -> Self {
        Self { start, end }
    }

    #[inline]
    pub fn length_nm(&self) -> f64 {
        self.start.distance_nm(self.end)
    }

    #[inline]
    pub fn bbox(&self) -> Rect {
        Rect::new(self.start, self.end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rect_normalization_and_inset() {
        let r = Rect::from_mm(10.0, 20.0, 0.0, 5.0);
        assert_eq!(r.min, Point::mm(0.0, 5.0));
        assert_eq!(r.max, Point::mm(10.0, 20.0));
        assert_eq!(r.width(), Nm::from_mm(10.0));
        assert_eq!(r.height(), Nm::from_mm(15.0));

        let inset = r.inset(Nm::from_mm(1.0)).unwrap();
        assert_eq!(inset, Rect::from_mm(1.0, 6.0, 9.0, 19.0));
        assert!(r.inset(Nm::from_mm(6.0)).is_none());
    }
}
