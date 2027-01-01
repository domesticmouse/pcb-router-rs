use crate::units::Nm;

/// A 2D point on the PCB plane in canonical nanometer coordinates.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Point {
    /// Horizontal coordinate in nanometers (+X right).
    pub x: Nm,
    /// Vertical coordinate in nanometers (+Y up).
    pub y: Nm,
}

impl Point {
    /// Coordinate origin `(0, 0)`.
    pub const ORIGIN: Self = Self {
        x: Nm::ZERO,
        y: Nm::ZERO,
    };

    /// Construct a point from nanometer coordinates.
    #[inline]
    pub const fn new(x: Nm, y: Nm) -> Self {
        Self { x, y }
    }

    /// Construct a point from raw integer nanometer values.
    #[inline]
    pub const fn nm(x: i64, y: i64) -> Self {
        Self { x: Nm(x), y: Nm(y) }
    }

    /// Construct a point from millimeter coordinates (rounded to the nearest nanometer).
    #[inline]
    pub fn mm(x: f64, y: f64) -> Self {
        Self {
            x: Nm::from_mm(x),
            y: Nm::from_mm(y),
        }
    }

    /// Manhattan distance in nanometers (computed in `u64` / `i128`-equivalent range and clamped to `i64::MAX`).
    #[inline]
    pub const fn manhattan_distance(self, other: Self) -> Nm {
        let dx = self.x.0.abs_diff(other.x.0);
        let dy = self.y.0.abs_diff(other.y.0);
        let sum = dx.saturating_add(dy);
        Nm(match sum.checked_sub(i64::MAX as u64) {
            Some(_) => i64::MAX,
            None => sum as i64,
        })
    }

    /// Exact squared Euclidean distance in `nm²` using `i128` to prevent overflow.
    #[inline]
    pub const fn distance_sq_i128(self, other: Self) -> i128 {
        let dx = self.x.0 as i128 - other.x.0 as i128;
        let dy = self.y.0 as i128 - other.y.0 as i128;
        dx * dx + dy * dy
    }

    /// Euclidean distance in nanometers as `f64`.
    #[inline]
    pub fn distance_nm(self, other: Self) -> f64 {
        (self.distance_sq_i128(other) as f64).sqrt()
    }
}

/// Exact 2D signed orientation determinant `(b - a) x (c - a)` in `nm²`.
///
/// Positive when `c` lies strictly left of directed line `a -> b`,
/// negative when strictly right, and zero when collinear.
#[inline]
pub const fn orient2d(a: Point, b: Point, c: Point) -> i128 {
    let abx = b.x.0 as i128 - a.x.0 as i128;
    let aby = b.y.0 as i128 - a.y.0 as i128;
    let acx = c.x.0 as i128 - a.x.0 as i128;
    let acy = c.y.0 as i128 - a.y.0 as i128;
    abx * acy - aby * acx
}

/// Returns `true` if segment `a -> b` is strictly octilinear (`0°`, `45°`, or `90°`),
/// enforcing the exact overflow-free integer invariant `dx == 0 || dy == 0 || dx == dy`
/// on `u64` absolute coordinate differences.
#[inline]
pub const fn is_octilinear(a: Point, b: Point) -> bool {
    let dx = b.x.0.abs_diff(a.x.0);
    let dy = b.y.0.abs_diff(a.y.0);
    dx == 0 || dy == 0 || dx == dy
}

/// An axis-aligned rectangle normalized so `min.x <= max.x` and `min.y <= max.y`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Rect {
    /// Lower-left corner `(min_x, min_y)`.
    pub min: Point,
    /// Upper-right corner `(max_x, max_y)`.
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
    ///
    /// Odd dimensions round outward symmetrically by `+0.5 nm` per side using overflow-safe
    /// ceiling half-extents (`unsigned_abs().div_ceil(2)`), preserving `rect.center() == center`
    /// while remaining exact for all even dimensions.
    pub fn from_center_size(center: Point, width: Nm, height: Nm) -> Self {
        let hw = Nm(width.0.unsigned_abs().div_ceil(2) as i64);
        let hh = Nm(height.0.unsigned_abs().div_ceil(2) as i64);
        Self {
            min: Point::new(
                Nm(center.x.0.saturating_sub(hw.0)),
                Nm(center.y.0.saturating_sub(hh.0)),
            ),
            max: Point::new(
                Nm(center.x.0.saturating_add(hw.0)),
                Nm(center.y.0.saturating_add(hh.0)),
            ),
        }
    }

    /// Horizontal extent (`max.x - min.x`, saturating on `i64` overflow).
    #[inline]
    pub const fn width(&self) -> Nm {
        Nm(self.max.x.0.saturating_sub(self.min.x.0))
    }

    /// Vertical extent (`max.y - min.y`, saturating on `i64` overflow).
    #[inline]
    pub const fn height(&self) -> Nm {
        Nm(self.max.y.0.saturating_sub(self.min.y.0))
    }

    /// Geometric midpoint of the rectangle.
    #[inline]
    pub const fn center(&self) -> Point {
        Point::new(
            Nm((self.min.x.0 as i128 + (self.max.x.0 as i128 - self.min.x.0 as i128) / 2) as i64),
            Nm((self.min.y.0 as i128 + (self.max.y.0 as i128 - self.min.y.0 as i128) / 2) as i64),
        )
    }

    /// Returns `true` if `p` lies inside or on the boundary of `self`.
    #[inline]
    pub const fn contains_point(&self, p: Point) -> bool {
        p.x.0 >= self.min.x.0
            && p.x.0 <= self.max.x.0
            && p.y.0 >= self.min.y.0
            && p.y.0 <= self.max.y.0
    }

    /// Returns `true` if `other` lies completely inside or on the boundary of `self`.
    #[inline]
    pub const fn contains_rect(&self, other: Self) -> bool {
        other.min.x.0 >= self.min.x.0
            && other.max.x.0 <= self.max.x.0
            && other.min.y.0 >= self.min.y.0
            && other.max.y.0 <= self.max.y.0
    }

    /// Expand rectangle outward by `margin` on all four sides using saturating `i64`
    /// arithmetic. Negative margins are clamped to `0` to preserve `min <= max`.
    #[inline]
    pub const fn expand(&self, margin: Nm) -> Self {
        let m = if margin.0.is_negative() { 0 } else { margin.0 };
        Self {
            min: Point::new(
                Nm(self.min.x.0.saturating_sub(m)),
                Nm(self.min.y.0.saturating_sub(m)),
            ),
            max: Point::new(
                Nm(self.max.x.0.saturating_add(m)),
                Nm(self.max.y.0.saturating_add(m)),
            ),
        }
    }

    /// Shrink rectangle inward by `margin` on all four sides using widened `i128` intermediates.
    /// Returns `None` if the resulting rectangle would be inverted.
    #[inline]
    pub const fn inset(&self, margin: Nm) -> Option<Self> {
        let m = margin.0 as i128;
        let min_x = self.min.x.0 as i128 + m;
        let min_y = self.min.y.0 as i128 + m;
        let max_x = self.max.x.0 as i128 - m;
        let max_y = self.max.y.0 as i128 - m;
        if min_x > max_x || min_y > max_y {
            None
        } else {
            Some(Self {
                min: Point::new(
                    Nm(self.min.x.0.saturating_add(margin.0)),
                    Nm(self.min.y.0.saturating_add(margin.0)),
                ),
                max: Point::new(
                    Nm(self.max.x.0.saturating_sub(margin.0)),
                    Nm(self.max.y.0.saturating_sub(margin.0)),
                ),
            })
        }
    }

    /// Returns `true` if two axis-aligned rectangles overlap or touch.
    #[inline]
    pub const fn intersects(&self, other: Self) -> bool {
        self.min.x.0 <= other.max.x.0
            && self.max.x.0 >= other.min.x.0
            && self.min.y.0 <= other.max.y.0
            && self.max.y.0 >= other.min.y.0
    }
}

/// A line segment between two points.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct Segment {
    /// Segment start endpoint.
    pub start: Point,
    /// Segment end endpoint.
    pub end: Point,
}

impl Segment {
    /// Construct a line segment from `start` to `end`.
    #[inline]
    pub const fn new(start: Point, end: Point) -> Self {
        Self { start, end }
    }

    /// Euclidean length of the segment in nanometers.
    #[inline]
    pub fn length_nm(&self) -> f64 {
        self.start.distance_nm(self.end)
    }

    /// Axis-aligned bounding rectangle of the segment.
    #[inline]
    pub fn bbox(&self) -> Rect {
        Rect::new(self.start, self.end)
    }

    /// Returns `true` if this segment is strictly octilinear (`0°`, `45°`, or `90°`).
    #[inline]
    pub const fn is_octilinear(&self) -> bool {
        is_octilinear(self.start, self.end)
    }
}

/// A closed simple 2D polygon defined by ordered vertices (implicitly closed
/// from the last vertex back to the first).
///
/// # Examples
///
/// ```
/// use pcb_core::{Point, Polygon, Rect};
///
/// let poly = Polygon::new(vec![
///     Point::mm(0.0, 0.0),
///     Point::mm(10.0, 0.0),
///     Point::mm(10.0, 5.0),
///     Point::mm(5.0, 5.0),
///     Point::mm(5.0, 10.0),
///     Point::mm(0.0, 10.0),
/// ]);
///
/// assert_eq!(poly.bbox(), Some(Rect::from_mm(0.0, 0.0, 10.0, 10.0)));
/// assert!(poly.contains_point(Point::mm(2.0, 8.0)));
/// assert!(!poly.contains_point(Point::mm(8.0, 8.0)));
/// ```
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Polygon {
    /// Ordered ring of polygon vertices (implicitly closed from last to first).
    pub vertices: Vec<Point>,
}

impl Polygon {
    /// Construct a polygon, stripping a duplicated closing vertex if present.
    pub fn new(mut vertices: Vec<Point>) -> Self {
        if vertices.len() >= 2 && vertices.first() == vertices.last() {
            vertices.pop();
        }
        Self { vertices }
    }

    /// Construct a 4-vertex CCW polygon matching an axis-aligned rectangle.
    pub fn from_rect(r: Rect) -> Self {
        Self {
            vertices: vec![
                r.min,
                Point::new(r.max.x, r.min.y),
                r.max,
                Point::new(r.min.x, r.max.y),
            ],
        }
    }

    /// Returns `true` when the polygon has at least 3 vertices.
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.vertices.len() >= 3
    }

    /// Returns `true` when the polygon has fewer than 3 vertices or zero exact shoelace area.
    #[inline]
    pub fn is_degenerate(&self) -> bool {
        self.vertices.len() < 3 || self.twice_signed_area_i128() == 0
    }

    /// Axis-aligned bounding rectangle of all vertices, or `None` if empty.
    pub fn bbox(&self) -> Option<Rect> {
        let first = *self.vertices.first()?;
        let mut min_x = first.x.0;
        let mut max_x = first.x.0;
        let mut min_y = first.y.0;
        let mut max_y = first.y.0;
        for p in &self.vertices[1..] {
            min_x = min_x.min(p.x.0);
            max_x = max_x.max(p.x.0);
            min_y = min_y.min(p.y.0);
            max_y = max_y.max(p.y.0);
        }
        Some(Rect {
            min: Point::nm(min_x, min_y),
            max: Point::nm(max_x, max_y),
        })
    }

    /// Exact twice signed area in `nm²` via the shoelace formula (`> 0` for CCW,
    /// `< 0` for CW, `0` for degenerate/collinear polygons).
    ///
    /// Uses exact `i128` arithmetic to avoid floating-point cancellation on
    /// collinear vertices at large coordinates.
    pub fn twice_signed_area_i128(&self) -> i128 {
        let [origin, rest @ ..] = self.vertices.as_slice() else {
            return 0;
        };
        let mut sum: i128 = 0;
        for pair in rest.windows(2) {
            sum += orient2d(*origin, pair[0], pair[1]);
        }
        sum
    }

    /// Signed area in `nm²` via the shoelace formula (positive for CCW winding).
    pub fn signed_area_sq_nm(&self) -> f64 {
        0.5 * self.twice_signed_area_i128() as f64
    }

    /// Unsigned area in `nm²`.
    #[inline]
    pub fn area_sq_nm(&self) -> f64 {
        self.signed_area_sq_nm().abs()
    }

    /// Iterate over closed boundary edges as `Segment`s.
    pub fn edges(&self) -> impl Iterator<Item = Segment> + '_ {
        let n = self.vertices.len();
        (0..n).map(move |i| Segment::new(self.vertices[i], self.vertices[(i + 1) % n]))
    }

    /// Test whether `p` lies inside or on the boundary of this polygon
    /// (even-odd ray casting with exact boundary segment check).
    pub fn contains_point(&self, p: Point) -> bool {
        let (inside, on_boundary) = self.classify_point(p);
        on_boundary || inside
    }

    /// Test whether `p` lies strictly inside this polygon (excluding its boundary edges).
    pub fn contains_point_strictly(&self, p: Point) -> bool {
        let (inside, on_boundary) = self.classify_point(p);
        !on_boundary && inside
    }

    fn classify_point(&self, p: Point) -> (bool, bool) {
        let n = self.vertices.len();
        if n < 3 {
            return (false, false);
        }
        let mut inside = false;
        let px = p.x.0 as i128;
        let py = p.y.0 as i128;

        for edge in self.edges() {
            let a = edge.start;
            let b = edge.end;
            let ax = a.x.0 as i128;
            let ay = a.y.0 as i128;
            let bx = b.x.0 as i128;
            let by = b.y.0 as i128;

            // Boundary check: collinear and within edge bounding box.
            if orient2d(a, b, p) == 0
                && px >= ax.min(bx)
                && px <= ax.max(bx)
                && py >= ay.min(by)
                && py <= ay.max(by)
            {
                return (false, true);
            }

            // Ray cast to +X.
            let straddles = (ay > py) != (by > py);
            if straddles {
                // Compare px < ax + (py - ay) * (bx - ax) / (by - ay) without float rounding.
                let dy = by - ay;
                let lhs = (px - ax) * dy;
                let rhs = (py - ay) * (bx - ax);
                let crosses_right = if dy > 0 { lhs < rhs } else { lhs > rhs };
                if crosses_right {
                    inside = !inside;
                }
            }
        }
        (inside, false)
    }

    /// If this polygon is an axis-aligned rectangle within `tol_nm`, return that `Rect`.
    /// Returns `None` when `tol_nm < 0`.
    pub fn is_axis_aligned_rect(&self, tol_nm: i64) -> Option<Rect> {
        if tol_nm < 0 {
            return None;
        }
        if self.vertices.len() != 4 {
            return None;
        }
        let bbox = self.bbox()?;
        let width = bbox.max.x.0 as i128 - bbox.min.x.0 as i128;
        let height = bbox.max.y.0 as i128 - bbox.min.y.0 as i128;
        if width <= 0 || height <= 0 {
            return None;
        }
        let tol = tol_nm as i128;
        // Every vertex must lie within `tol_nm` of one of the 4 corners, and all edges axis-aligned.
        for edge in self.edges() {
            let dx = (edge.start.x.0 as i128 - edge.end.x.0 as i128).abs();
            let dy = (edge.start.y.0 as i128 - edge.end.y.0 as i128).abs();
            if dx > tol && dy > tol {
                return None;
            }
        }
        let expected_area = (width as f64) * (height as f64);
        let p0 = self.vertices[0];
        let cross_f64 = |a: Point, b: Point| -> f64 {
            let ax = (a.x.0 as i128 - p0.x.0 as i128) as f64;
            let ay = (a.y.0 as i128 - p0.y.0 as i128) as f64;
            let bx = (b.x.0 as i128 - p0.x.0 as i128) as f64;
            let by = (b.y.0 as i128 - p0.y.0 as i128) as f64;
            ax * by - ay * bx
        };
        let actual_area = (0.5
            * (cross_f64(self.vertices[1], self.vertices[2])
                + cross_f64(self.vertices[2], self.vertices[3])))
        .abs();
        if (actual_area - expected_area).abs() <= (tol_nm as f64) * ((width + height) as f64) {
            Some(bbox)
        } else {
            None
        }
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

    #[test]
    fn polygon_containment_and_rect_detection() {
        let rect = Rect::from_mm(0.0, 0.0, 10.0, 6.0);
        let poly = Polygon::from_rect(rect);
        assert_eq!(poly.is_axis_aligned_rect(1_000), Some(rect));
        assert!(poly.contains_point(Point::mm(5.0, 3.0)));
        assert!(poly.contains_point(Point::mm(0.0, 3.0)));
        assert!(!poly.contains_point(Point::mm(10.1, 3.0)));

        // L-shaped polygon
        let l_poly = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 5.0),
            Point::mm(5.0, 5.0),
            Point::mm(5.0, 10.0),
            Point::mm(0.0, 10.0),
        ]);
        assert!(l_poly.is_axis_aligned_rect(1_000).is_none());
        assert!(l_poly.contains_point(Point::mm(2.0, 8.0)));
        assert!(!l_poly.contains_point(Point::mm(8.0, 8.0)));
    }

    #[test]
    fn orient2d_and_polygon_edges() {
        let a = Point::mm(0.0, 0.0);
        let b = Point::mm(10.0, 0.0);
        assert!(orient2d(a, b, Point::mm(5.0, 1.0)) > 0);
        assert!(orient2d(a, b, Point::mm(5.0, -1.0)) < 0);
        assert_eq!(orient2d(a, b, Point::mm(5.0, 0.0)), 0);

        let rect = Rect::from_mm(0.0, 0.0, 4.0, 3.0);
        let edges: Vec<Segment> = Polygon::from_rect(rect).edges().collect();
        assert_eq!(edges.len(), 4);
        assert_eq!(
            edges[0],
            Segment::new(Point::mm(0.0, 0.0), Point::mm(4.0, 0.0))
        );
        assert_eq!(
            edges[3],
            Segment::new(Point::mm(0.0, 3.0), Point::mm(0.0, 0.0))
        );
    }

    #[test]
    fn rect_contains_rect_checks_all_four_edges() {
        let outer = Rect::new(Point::nm(10, 20), Point::nm(100, 200));

        // Identical and strictly interior rectangles are contained.
        assert!(outer.contains_rect(outer));
        assert!(outer.contains_rect(Rect::new(Point::nm(11, 21), Point::nm(99, 199))));

        // Protruding by 1 nm on any single side must fail.
        assert!(!outer.contains_rect(Rect::new(Point::nm(9, 20), Point::nm(100, 200))));
        assert!(!outer.contains_rect(Rect::new(Point::nm(10, 20), Point::nm(101, 200))));
        assert!(!outer.contains_rect(Rect::new(Point::nm(10, 19), Point::nm(100, 200))));
        assert!(!outer.contains_rect(Rect::new(Point::nm(10, 20), Point::nm(100, 201))));
    }

    #[test]
    fn polygon_twice_signed_area_i128_is_exact() {
        // Fewer than 3 vertices have zero area.
        assert_eq!(Polygon::new(vec![]).twice_signed_area_i128(), 0);
        assert_eq!(
            Polygon::new(vec![Point::nm(1, 2)]).twice_signed_area_i128(),
            0
        );
        assert_eq!(
            Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0)]).twice_signed_area_i128(),
            0
        );

        // CCW triangle: area = 1/2 * 4 * 3 = 6 -> twice area = 12.
        let ccw_tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(4, 0), Point::nm(0, 3)]);
        assert_eq!(ccw_tri.twice_signed_area_i128(), 12);
        assert_eq!(ccw_tri.signed_area_sq_nm(), 6.0);

        // CW triangle: twice area = -12.
        let cw_tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(0, 3), Point::nm(4, 0)]);
        assert_eq!(cw_tri.twice_signed_area_i128(), -12);
        assert_eq!(cw_tri.signed_area_sq_nm(), -6.0);

        // Concave L-shape: 10x10 minus 5x5 = 75 -> twice area = 150.
        let l_poly = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(10, 0),
            Point::nm(10, 5),
            Point::nm(5, 5),
            Point::nm(5, 10),
            Point::nm(0, 10),
        ]);
        assert_eq!(l_poly.twice_signed_area_i128(), 150);
        assert_eq!(l_poly.signed_area_sq_nm(), 75.0);

        // Exact i128 collinear check at large coordinates (> 2^53) where f64 shoelace loses precision.
        let base: i64 = 1_000_000_000_000_000;
        let collinear = Polygon::new(vec![
            Point::nm(base, base),
            Point::nm(base + 3, base + 6),
            Point::nm(base + 7, base + 14),
        ]);
        assert_eq!(collinear.twice_signed_area_i128(), 0);

        // Shifting one vertex by 1 nm off the line yields exact non-zero area.
        let thin_tri = Polygon::new(vec![
            Point::nm(base, base),
            Point::nm(base + 3, base + 6),
            Point::nm(base + 7, base + 15),
        ]);
        assert_eq!(thin_tri.twice_signed_area_i128(), 3);
    }

    #[test]
    fn point_and_rect_helpers_cover_boundaries() {
        assert_eq!(
            Point::nm(10, 20).manhattan_distance(Point::nm(4, 35)),
            Nm(21)
        );
        assert_eq!(
            Point::nm(10, 20).manhattan_distance(Point::nm(10, 20)),
            Nm(0)
        );

        let r = Rect::from_center_size(Point::nm(100, 200), Nm(40), Nm(60));
        assert_eq!(r, Rect::new(Point::nm(80, 170), Point::nm(120, 230)));
        assert_eq!(r.center(), Point::nm(100, 200));
        let odd = Rect::new(Point::nm(10, 20), Point::nm(17, 31));
        assert_eq!(odd.center(), Point::nm(13, 25));

        let exp = r.expand(Nm(5));
        assert_eq!(exp, Rect::new(Point::nm(75, 165), Point::nm(125, 235)));

        // Inset exact boundary (collapsing to a line/point is still valid, 1 nm past is None).
        let exact_x = Rect::new(Point::nm(0, 0), Point::nm(10, 20));
        assert_eq!(
            exact_x.inset(Nm(5)),
            Some(Rect::new(Point::nm(5, 5), Point::nm(5, 15)))
        );
        assert!(exact_x.inset(Nm(6)).is_none());
        let exact_y = Rect::new(Point::nm(0, 0), Point::nm(20, 10));
        assert_eq!(
            exact_y.inset(Nm(5)),
            Some(Rect::new(Point::nm(5, 5), Point::nm(15, 5)))
        );
        assert!(exact_y.inset(Nm(6)).is_none());

        // Rect::intersects separates along each of the 4 axes.
        let a = Rect::new(Point::nm(10, 10), Point::nm(20, 20));
        assert!(a.intersects(Rect::new(Point::nm(20, 20), Point::nm(30, 30))));
        assert!(!a.intersects(Rect::new(Point::nm(21, 10), Point::nm(30, 20))));
        assert!(!a.intersects(Rect::new(Point::nm(0, 10), Point::nm(9, 20))));
        assert!(!a.intersects(Rect::new(Point::nm(10, 21), Point::nm(20, 30))));
        assert!(!a.intersects(Rect::new(Point::nm(10, 0), Point::nm(20, 9))));
    }

    #[test]
    fn polygon_validity_containment_and_rect_edge_cases() {
        let two_pts = Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0)]);
        assert!(!two_pts.is_valid());
        assert!(!two_pts.contains_point(Point::nm(5, 0)));

        // Triangle with both upward and downward sloped edges tests ray-cast crossing sign.
        let tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 4), Point::nm(2, 10)]);
        assert!(tri.is_valid());
        assert!(tri.contains_point(Point::nm(4, 4)));
        // Collinear with edge (0,0)->(10,4) but outside edge bbox on both sides.
        assert!(!tri.contains_point(Point::nm(15, 6)));
        assert!(!tri.contains_point(Point::nm(-5, -2)));
        // Point on vertex and on horizontal ray aligned with vertex (y == 4).
        assert!(tri.contains_point(Point::nm(10, 4)));
        assert!(!tri.contains_point(Point::nm(11, 4)));
        assert!(!tri.contains_point(Point::nm(-1, 4)));
        // Point outside to the left of downward edge (2,10)->(0,0).
        assert!(!tri.contains_point(Point::nm(0, 6)));
        // Point outside to the right of upward edge (10,4)->(2,10).
        assert!(!tri.contains_point(Point::nm(9, 8)));

        // Degenerate 4-vertex polygon with zero width or zero height is not a rect.
        let flat_x = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(0, 10),
            Point::nm(0, 10),
            Point::nm(0, 0),
        ]);
        assert!(flat_x.is_axis_aligned_rect(1).is_none());
        let flat_y = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(10, 0),
            Point::nm(10, 0),
            Point::nm(0, 0),
        ]);
        assert!(flat_y.is_axis_aligned_rect(1).is_none());

        // Slightly sheared diamond (4 vertices, diagonal edges > tol) is not an axis-aligned rect.
        let diamond = Polygon::new(vec![
            Point::nm(5, 0),
            Point::nm(10, 5),
            Point::nm(5, 10),
            Point::nm(0, 5),
        ]);
        assert!(diamond.is_axis_aligned_rect(1).is_none());

        // Self-intersecting bowtie with axis-aligned edges and zero/wrong area is not a rect.
        let bowtie = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(10, 0),
            Point::nm(0, 10),
            Point::nm(10, 10),
        ]);
        assert!(bowtie.is_axis_aligned_rect(1).is_none());

        // Tolerance boundary check on slightly perturbed rectangle.
        let perturbed = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(100, 1),
            Point::nm(100, 100),
            Point::nm(0, 100),
        ]);
        assert!(perturbed.is_axis_aligned_rect(0).is_none());
        assert!(perturbed.is_axis_aligned_rect(1).is_some());
    }

    #[test]
    fn distance_sq_i128_widens_operands_before_subtraction() {
        // Difference 10e18 exceeds i64::MAX (~9.22e18), so i64 subtraction would overflow.
        let a = Point::nm(5_000_000_000_000_000_000, -5_000_000_000_000_000_000);
        let b = Point::nm(-5_000_000_000_000_000_000, -5_000_000_000_000_000_000);
        assert_eq!(
            a.distance_sq_i128(b),
            100_000_000_000_000_000_000_000_000_000_000_000_000i128
        );
        assert_eq!(a.distance_sq_i128(b), b.distance_sq_i128(a));

        // Vertical axis widening check as well.
        let c = Point::nm(0, 6_000_000_000_000_000_000);
        let d = Point::nm(0, -6_000_000_000_000_000_000);
        assert_eq!(
            c.distance_sq_i128(d),
            144_000_000_000_000_000_000_000_000_000_000_000_000i128
        );
    }

    #[test]
    fn rect_from_center_size_rounds_odd_dimensions_outward_symmetrically() {
        let center = Point::nm(100, 200);

        // Even sizes remain exact.
        let even = Rect::from_center_size(center, Nm(40), Nm(60));
        assert_eq!(even, Rect::new(Point::nm(80, 170), Point::nm(120, 230)));
        assert_eq!(even.width(), Nm(40));
        assert_eq!(even.height(), Nm(60));
        assert_eq!(even.center(), center);

        // Odd sizes round outward by +0.5 nm/side while preserving center.
        let odd = Rect::from_center_size(center, Nm(41), Nm(1));
        assert_eq!(odd, Rect::new(Point::nm(79, 199), Point::nm(121, 201)));
        assert_eq!(odd.width(), Nm(42));
        assert_eq!(odd.height(), Nm(2));
        assert_eq!(odd.center(), center);

        // Negative odd sizes behave identically via unsigned_abs().
        let neg_odd = Rect::from_center_size(center, Nm(-41), Nm(-1));
        assert_eq!(neg_odd, odd);

        // Zero size produces degenerate point rect at center.
        let zero = Rect::from_center_size(center, Nm::ZERO, Nm::ZERO);
        assert_eq!(zero, Rect::new(center, center));
        assert_eq!(zero.center(), center);

        // i64::MIN size must not panic on abs/div_ceil.
        let extreme = Rect::from_center_size(Point::nm(0, 0), Nm(i64::MIN), Nm(i64::MIN));
        let half_extreme = 4_611_686_018_427_387_904i64;
        assert_eq!(extreme.min, Point::nm(-half_extreme, -half_extreme));
        assert_eq!(extreme.max, Point::nm(half_extreme, half_extreme));
        assert_eq!(extreme.center(), Point::nm(0, 0));
    }

    #[test]
    fn rect_expand_clamps_without_overflow_and_preserves_invariant() {
        let r = Rect::new(Point::nm(10, 20), Point::nm(30, 40));
        assert_eq!(
            r.expand(Nm(5)),
            Rect::new(Point::nm(5, 15), Point::nm(35, 45))
        );
        // Negative margin clamps to 0 so min <= max is always preserved.
        assert_eq!(r.expand(Nm(-50)), r);
        assert_eq!(r.expand(Nm(i64::MIN)), r);

        let edge = Rect::new(
            Point::nm(i64::MIN + 10, i64::MIN + 5),
            Point::nm(i64::MAX - 10, i64::MAX - 5),
        );
        assert_eq!(
            edge.expand(Nm(100)),
            Rect::new(Point::nm(i64::MIN, i64::MIN), Point::nm(i64::MAX, i64::MAX))
        );
    }

    #[test]
    fn point_and_rect_extreme_i64_boundaries_do_not_overflow() {
        let p_min = Point::nm(i64::MIN, i64::MIN);
        let p_max = Point::nm(i64::MAX, i64::MAX);
        assert_eq!(p_min.manhattan_distance(p_max), Nm(i64::MAX));
        assert_eq!(p_max.manhattan_distance(p_min), Nm(i64::MAX));
        assert_eq!(
            Point::nm(i64::MIN, 0).manhattan_distance(Point::nm(0, 0)),
            Nm(i64::MAX)
        );

        let full = Rect::new(p_min, p_max);
        assert_eq!(full.width(), Nm(i64::MAX));
        assert_eq!(full.height(), Nm(i64::MAX));

        // Rect::inset widens intermediates to i128 so large margins never overflow.
        assert_eq!(
            full.inset(Nm(i64::MAX)),
            Some(Rect::new(Point::nm(-1, -1), Point::nm(0, 0)))
        );
        assert!(
            Rect::new(Point::nm(0, 0), Point::nm(10, 10))
                .inset(Nm(i64::MAX))
                .is_none()
        );
        assert_eq!(
            Rect::new(
                Point::nm(i64::MIN + 10, i64::MIN + 10),
                Point::nm(i64::MAX - 10, i64::MAX - 10)
            )
            .inset(Nm(5)),
            Some(Rect::new(
                Point::nm(i64::MIN + 15, i64::MIN + 15),
                Point::nm(i64::MAX - 15, i64::MAX - 15)
            ))
        );
    }

    #[test]
    fn polygon_is_axis_aligned_rect_guards_negative_tol_and_large_coords() {
        let rect = Rect::from_mm(0.0, 0.0, 10.0, 6.0);
        let poly = Polygon::from_rect(rect);
        assert!(poly.is_axis_aligned_rect(-1).is_none());
        assert!(poly.is_axis_aligned_rect(i64::MIN).is_none());
        assert_eq!(poly.is_axis_aligned_rect(0), Some(rect));

        // Large coordinates whose coordinate differences exceed i64::MAX / 2
        // (would overflow i64 subtraction without i128 widening).
        let half = i64::MAX / 2;
        let big = Rect::new(
            Point::nm(-half - 100, -half - 100),
            Point::nm(half + 100, half + 100),
        );
        let big_poly = Polygon::from_rect(big);
        assert_eq!(big_poly.is_axis_aligned_rect(0), Some(big));

        let full = Rect::new(Point::nm(i64::MIN, i64::MIN), Point::nm(i64::MAX, i64::MAX));
        let full_poly = Polygon::from_rect(full);
        assert_eq!(full_poly.is_axis_aligned_rect(0), Some(full));

        // 5-vertex rectangle with a collinear midpoint has rectangular edges and area,
        // so only the `len() != 4` guard rejects it.
        let five_vert_rect = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(5, 0),
            Point::nm(10, 0),
            Point::nm(10, 10),
            Point::nm(0, 10),
        ]);
        assert!(five_vert_rect.is_axis_aligned_rect(0).is_none());

        // Zero-width 4-vertex degenerate polygon (width == 0, height > 0) must return None.
        let zero_width = Polygon::new(vec![
            Point::nm(5, 0),
            Point::nm(5, 5),
            Point::nm(5, 10),
            Point::nm(5, 2),
        ]);
        assert!(zero_width.is_axis_aligned_rect(0).is_none());

        // Slightly perturbed 1000x100 quad within tol_nm=10:
        // expected_area = 100_000, actual_area = 89_100 (diff = 10_900 <= 10 * 1100 = 11_000).
        // Distinguishes cross-product `-` vs `+` (which gives 80_100, diff = 19_900 > 11_000)
        // and tolerance `*` vs `+` (which gives 10 + 1100 = 1110 < 10_900).
        let perturbed = Polygon::new(vec![
            Point::nm(0, 10),
            Point::nm(1000, 0),
            Point::nm(990, 100),
            Point::nm(10, 90),
        ]);
        assert_eq!(
            perturbed.is_axis_aligned_rect(10),
            Some(Rect::new(Point::nm(0, 0), Point::nm(1000, 100)))
        );
    }

    #[test]
    fn is_octilinear_and_segment_method_handle_extremes() {
        assert!(is_octilinear(Point::nm(0, 0), Point::nm(0, 0)));
        assert!(is_octilinear(Point::nm(0, 0), Point::nm(100, 0)));
        assert!(is_octilinear(Point::nm(0, 0), Point::nm(0, -100)));
        assert!(is_octilinear(Point::nm(0, 0), Point::nm(100, -100)));
        assert!(!is_octilinear(Point::nm(0, 0), Point::nm(100, 50)));

        // Extreme i64::MIN to i64::MAX diagonal must not overflow.
        let diag = Segment::new(Point::nm(i64::MIN, i64::MIN), Point::nm(i64::MAX, i64::MAX));
        assert!(is_octilinear(diag.start, diag.end));
        assert!(diag.is_octilinear());

        let horiz = Segment::new(Point::nm(i64::MIN, 0), Point::nm(i64::MAX, 0));
        assert!(horiz.is_octilinear());

        let skewed = Segment::new(Point::nm(i64::MIN, 0), Point::nm(i64::MAX, 1));
        assert!(!skewed.is_octilinear());
    }
}
