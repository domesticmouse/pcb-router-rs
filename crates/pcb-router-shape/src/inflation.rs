//! Octilinear obstacle inflation (`OctEnvelope`) and per-edge polygonal offset synthesis.
//!
//! - Convex obstacles (pads, vias, segments, rectangular/convex **Keepouts**) are inflated
//!   via exact support functions into 8-sided exact integer octilinear envelopes
//!   ([`OctEnvelope`]) with outward integer rounding (`>= inflate_nm` everywhere on the
//!   envelope boundary).
//! - Non-rectangular outer `Edge.Cuts`, interior cutouts, and concave polygonal **Keepouts**
//!   use per-edge offsetting ([`inflate_polygon_edges`], [`polygon_walkaround_vertices`]) so
//!   concave routable bays remain accessible.

use std::f64::consts::{FRAC_1_SQRT_2, SQRT_2};

use pcb_core::geom::orient2d;
use pcb_core::{DrillShape, LayerId, Nm, Pad, PadShape, Point, Polygon, Rect, Segment};

/// Eight canonical octilinear unit direction vectors (E, NE, N, NW, W, SW, S, SE).
pub const DIRS8: [(i64, i64); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

/// Returns `true` if segment `a -> b` is strictly octilinear (`0°`, `45°`, or `90°`),
/// enforcing the exact integer invariant `dx == 0 || dy == 0 || dx.abs() == dy.abs()`.
#[inline]
pub const fn is_octilinear(a: Point, b: Point) -> bool {
    let dx = b.x.0 - a.x.0;
    let dy = b.y.0 - a.y.0;
    dx == 0 || dy == 0 || dx.abs() == dy.abs()
}

/// Exact octilinear distance between `a` and `b` in nanometers (admissible A\* heuristic).
#[inline]
pub fn octilinear_distance_nm(a: Point, b: Point) -> f64 {
    let dx = (b.x.0 - a.x.0).abs() as f64;
    let dy = (b.y.0 - a.y.0).abs() as f64;
    let lo = dx.min(dy);
    let hi = dx.max(dy);
    (hi - lo) + lo * SQRT_2
}

/// Canonical 1- or 2-segment exact octilinear dogleg bend points from `a` to `b`.
///
/// Returns `[None, None]` when `a == b` or `is_octilinear(a, b)` is already `true`;
/// otherwise returns `[Some(diag_first), Some(ortho_first)]`.
pub fn octilinear_doglegs(a: Point, b: Point) -> [Option<Point>; 2] {
    if a == b || is_octilinear(a, b) {
        return [None, None];
    }
    let dx = b.x.0 - a.x.0;
    let dy = b.y.0 - a.y.0;
    let diag = dx.abs().min(dy.abs());
    let sx = dx.signum();
    let sy = dy.signum();
    let mid_diag_first = Point::nm(a.x.0 + sx * diag, a.y.0 + sy * diag);
    let mid_ortho_first = Point::nm(b.x.0 - sx * diag, b.y.0 - sy * diag);
    [Some(mid_diag_first), Some(mid_ortho_first)]
}

/// 8-sided exact integer octilinear convex obstacle envelope:
///
/// - `x_min <= x <= x_max`
/// - `y_min <= y <= y_max`
/// - `u_min <= x + y <= u_max`
/// - `v_min <= x - y <= v_max`
///
/// Every adjacent pair of vertices returned by [`OctEnvelope::corners`] is strictly
/// octilinear and lies at continuous Euclidean distance `>= inflate` from the underlying
/// obstacle.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct OctEnvelope {
    /// Minimum X plane (`x >= x_min`).
    pub x_min: i64,
    /// Maximum X plane (`x <= x_max`).
    pub x_max: i64,
    /// Minimum Y plane (`y >= y_min`).
    pub y_min: i64,
    /// Maximum Y plane (`y <= y_max`).
    pub y_max: i64,
    /// Minimum `x + y` plane (`x + y >= u_min`).
    pub u_min: i64,
    /// Maximum `x + y` plane (`x + y <= u_max`).
    pub u_max: i64,
    /// Minimum `x - y` plane (`x - y >= v_min`).
    pub v_min: i64,
    /// Maximum `x - y` plane (`x - y <= v_max`).
    pub v_max: i64,
}

impl OctEnvelope {
    /// Componentwise union (enclosing envelope) of two octilinear envelopes.
    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self {
            x_min: self.x_min.min(other.x_min),
            x_max: self.x_max.max(other.x_max),
            y_min: self.y_min.min(other.y_min),
            y_max: self.y_max.max(other.y_max),
            u_min: self.u_min.min(other.u_min),
            u_max: self.u_max.max(other.u_max),
            v_min: self.v_min.min(other.v_min),
            v_max: self.v_max.max(other.v_max),
        }
    }

    /// Exact support-function 8-sided octilinear envelope of `shape` centered at `center`
    /// rotated by `theta` radians CCW and inflated outward by `inflate`.
    fn from_shape_at(center: Point, shape: &PadShape, theta: f64, inflate: Nm) -> Self {
        let cx = center.x.0;
        let cy = center.y.0;
        let (sin_t, cos_t) = theta.sin_cos();
        let inf = inflate.0.max(0) as f64;

        if let PadShape::Polygons(polys) = shape {
            let mut x_min = f64::INFINITY;
            let mut x_max = f64::NEG_INFINITY;
            let mut y_min = f64::INFINITY;
            let mut y_max = f64::NEG_INFINITY;
            let mut u_min = f64::INFINITY;
            let mut u_max = f64::NEG_INFINITY;
            let mut v_min = f64::INFINITY;
            let mut v_max = f64::NEG_INFINITY;
            for poly in polys {
                for v in &poly.vertices {
                    let fx = v.x.0 as f64;
                    let fy = v.y.0 as f64;
                    let wx = cx as f64 + fx * cos_t - fy * sin_t;
                    let wy = cy as f64 + fx * sin_t + fy * cos_t;
                    x_min = x_min.min(wx);
                    x_max = x_max.max(wx);
                    y_min = y_min.min(wy);
                    y_max = y_max.max(wy);
                    let u = wx + wy;
                    let wv = wx - wy;
                    u_min = u_min.min(u);
                    u_max = u_max.max(u);
                    v_min = v_min.min(wv);
                    v_max = v_max.max(wv);
                }
            }
            if !x_min.is_finite() {
                return Self::from_circle(center, Nm::ZERO, inflate);
            }
            let inf_d = SQRT_2 * inf;
            return Self {
                x_min: (x_min - inf).floor() as i64 - 1,
                x_max: (x_max + inf).ceil() as i64 + 1,
                y_min: (y_min - inf).floor() as i64 - 1,
                y_max: (y_max + inf).ceil() as i64 + 1,
                u_min: (u_min - inf_d).floor() as i64 - 2,
                u_max: (u_max + inf_d).ceil() as i64 + 2,
                v_min: (v_min - inf_d).floor() as i64 - 2,
                v_max: (v_max + inf_d).ceil() as i64 + 2,
            };
        }

        let support = |nx: f64, ny: f64| -> f64 {
            let lx = (nx * cos_t + ny * sin_t).abs();
            let ly = (-nx * sin_t + ny * cos_t).abs();
            match shape {
                PadShape::Circle { diameter } => diameter.abs().half_f64(),
                PadShape::Rect { width, height } => {
                    lx * width.abs().half_f64() + ly * height.abs().half_f64()
                }
                PadShape::Oval { width, height } => {
                    let w = width.abs().0 as f64;
                    let h = height.abs().0 as f64;
                    let r = w.min(h) * 0.5;
                    let seg_hx = (w - h).max(0.0) * 0.5;
                    let seg_hy = (h - w).max(0.0) * 0.5;
                    lx * seg_hx + ly * seg_hy + r
                }
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius,
                } => {
                    let hw = width.abs().half_f64();
                    let hh = height.abs().half_f64();
                    let r = (corner_radius.0 as f64).clamp(0.0, hw.min(hh));
                    let ihw = (hw - r).max(0.0);
                    let ihh = (hh - r).max(0.0);
                    lx * ihw + ly * ihh + r
                }
                PadShape::Polygons(_) => unreachable!("handled above"),
            }
        };

        let dx_pos = (support(1.0, 0.0) + inf).ceil() as i64 + 1;
        let dy_pos = (support(0.0, 1.0) + inf).ceil() as i64 + 1;
        let du_pos = (SQRT_2 * (support(FRAC_1_SQRT_2, FRAC_1_SQRT_2) + inf)).ceil() as i64 + 2;
        let dv_pos = (SQRT_2 * (support(FRAC_1_SQRT_2, -FRAC_1_SQRT_2) + inf)).ceil() as i64 + 2;

        Self {
            x_min: cx - dx_pos,
            x_max: cx + dx_pos,
            y_min: cy - dy_pos,
            y_max: cy + dy_pos,
            u_min: (cx + cy) - du_pos,
            u_max: (cx + cy) + du_pos,
            v_min: (cx - cy) - dv_pos,
            v_max: (cx - cy) + dv_pos,
        }
    }

    /// Exact support-function 8-sided octilinear envelope of `pad`'s drill barrel (`Circle` or
    /// rotated `Oval`) centered at `pad.position` and inflated outward by `inflate`.
    pub fn from_pad_drill(pad: &Pad, drill: DrillShape, inflate: Nm) -> Self {
        match drill {
            DrillShape::Circle(d) => Self::from_circle(pad.position, d.abs().half_ceil(), inflate),
            DrillShape::Oval { width, height } => Self::from_shape_at(
                pad.position,
                &PadShape::Oval { width, height },
                pad.rotation_rad(),
                inflate,
            ),
        }
    }

    /// Exact support-function 8-sided octilinear envelope of `pad` (`pad.shape` at
    /// `pad.copper_center()` unioned with `pad.drill` at `pad.position`) inflated outward by
    /// `inflate` (`clearance + trace_half_width`), with outward integer rounding (`+1 nm`
    /// cardinal snap, `+2` in `u`/`v` space) so every boundary point satisfies
    /// `point_to_pad_distance_nm >= inflate`.
    pub fn from_pad(pad: &Pad, inflate: Nm) -> Self {
        let cu = Self::from_shape_at(pad.copper_center(), &pad.shape, pad.rotation_rad(), inflate);
        if let Some(drill) = pad.drill {
            cu.union(Self::from_pad_drill(pad, drill, inflate))
        } else {
            cu
        }
    }

    /// Exact 8-sided octilinear envelope of `pad` on copper `layer`, inflated outward by
    /// `inflate`.
    ///
    /// On flashed layers (`pad.layers.contains(layer)`), returns [`Self::from_pad`] covering
    /// `pad.shape ∪ pad.drill`. On unflashed layers of a drilled pad (`pad.drill.is_some()`),
    /// returns [`Self::from_pad_drill`] over the plated drill barrel.
    /// Returns `None` for an undrilled pad absent from `layer`.
    pub fn from_pad_on_layer(pad: &Pad, layer: LayerId, inflate: Nm) -> Option<Self> {
        if pad.layers.contains(layer) {
            Some(Self::from_pad(pad, inflate))
        } else {
            pad.drill
                .map(|drill| Self::from_pad_drill(pad, drill, inflate))
        }
    }

    /// 8-sided octilinear envelope of a circle centered at `center` with `radius`,
    /// inflated outward by `inflate`.
    pub fn from_circle(center: Point, radius: Nm, inflate: Nm) -> Self {
        let total = radius.0.max(0) + inflate.0.max(0);
        let r = total + 1;
        let rd = (SQRT_2 * total as f64).ceil() as i64 + 2;
        let cx = center.x.0;
        let cy = center.y.0;
        Self {
            x_min: cx - r,
            x_max: cx + r,
            y_min: cy - r,
            y_max: cy + r,
            u_min: (cx + cy) - rd,
            u_max: (cx + cy) + rd,
            v_min: (cx - cy) - rd,
            v_max: (cx - cy) + rd,
        }
    }

    /// 8-sided octilinear envelope of an axis-aligned rectangle `rect` inflated outward
    /// by `inflate`.
    pub fn from_rect(rect: Rect, inflate: Nm) -> Self {
        let inf_raw = inflate.0.max(0);
        let inf = inf_raw + 1;
        let diag_inf = (SQRT_2 * inf_raw as f64).ceil() as i64 + 2;
        Self {
            x_min: rect.min.x.0 - inf,
            x_max: rect.max.x.0 + inf,
            y_min: rect.min.y.0 - inf,
            y_max: rect.max.y.0 + inf,
            u_min: (rect.min.x.0 + rect.min.y.0) - diag_inf,
            u_max: (rect.max.x.0 + rect.max.y.0) + diag_inf,
            v_min: (rect.min.x.0 - rect.max.y.0) - diag_inf,
            v_max: (rect.max.x.0 - rect.min.y.0) + diag_inf,
        }
    }

    /// 8-sided octilinear envelope of a capsule segment (`seg` with `half_width`),
    /// inflated outward by `inflate`.
    pub fn from_segment(seg: Segment, half_width: Nm, inflate: Nm) -> Self {
        let total = half_width.0.max(0) + inflate.0.max(0);
        let r = total + 1;
        let rd = (SQRT_2 * total as f64).ceil() as i64 + 2;
        let ax = seg.start.x.0;
        let ay = seg.start.y.0;
        let bx = seg.end.x.0;
        let by = seg.end.y.0;
        Self {
            x_min: ax.min(bx) - r,
            x_max: ax.max(bx) + r,
            y_min: ay.min(by) - r,
            y_max: ay.max(by) + r,
            u_min: (ax + ay).min(bx + by) - rd,
            u_max: (ax + ay).max(bx + by) + rd,
            v_min: (ax - ay).min(bx - by) - rd,
            v_max: (ax - ay).max(bx - by) + rd,
        }
    }

    /// 8-sided octilinear envelope of a non-empty convex polygon inflated outward by
    /// `inflate` using exact vertex support extrema. Returns `None` if `poly` is empty.
    pub fn from_convex_polygon(poly: &Polygon, inflate: Nm) -> Option<Self> {
        let first = *poly.vertices.first()?;
        let mut x_min = first.x.0;
        let mut x_max = first.x.0;
        let mut y_min = first.y.0;
        let mut y_max = first.y.0;
        let mut u_min = first.x.0 + first.y.0;
        let mut u_max = u_min;
        let mut v_min = first.x.0 - first.y.0;
        let mut v_max = v_min;

        for &p in &poly.vertices[1..] {
            let x = p.x.0;
            let y = p.y.0;
            let u = x + y;
            let v = x - y;
            x_min = x_min.min(x);
            x_max = x_max.max(x);
            y_min = y_min.min(y);
            y_max = y_max.max(y);
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }

        let inf_raw = inflate.0.max(0);
        let inf = inf_raw + 1;
        let diag_inf = (SQRT_2 * inf_raw as f64).ceil() as i64 + 2;
        Some(Self {
            x_min: x_min - inf,
            x_max: x_max + inf,
            y_min: y_min - inf,
            y_max: y_max + inf,
            u_min: u_min - diag_inf,
            u_max: u_max + diag_inf,
            v_min: v_min - diag_inf,
            v_max: v_max + diag_inf,
        })
    }

    /// Return the 8 CCW corner vertices of this octilinear envelope.
    ///
    /// Every consecutive pair `(corners[i], corners[(i + 1) % 8])` is strictly octilinear.
    pub fn corners(&self) -> [Point; 8] {
        [
            Point::nm(
                self.x_max,
                (self.x_max - self.v_max).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                self.x_max,
                (self.u_max - self.x_max).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                (self.u_max - self.y_max).clamp(self.x_min, self.x_max),
                self.y_max,
            ),
            Point::nm(
                (self.y_max + self.v_min).clamp(self.x_min, self.x_max),
                self.y_max,
            ),
            Point::nm(
                self.x_min,
                (self.x_min - self.v_min).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                self.x_min,
                (self.u_min - self.x_min).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                (self.u_min - self.y_min).clamp(self.x_min, self.x_max),
                self.y_min,
            ),
            Point::nm(
                (self.y_min + self.v_max).clamp(self.x_min, self.x_max),
                self.y_min,
            ),
        ]
    }

    /// Return deduplicated CCW corner vertices (collapsing consecutive coincident corners).
    pub fn unique_corners(&self) -> Vec<Point> {
        let raw = self.corners();
        let mut out = Vec::with_capacity(8);
        for p in raw {
            if out.last() != Some(&p) {
                out.push(p);
            }
        }
        if out.len() > 1 && out.first() == out.last() {
            out.pop();
        }
        out
    }

    /// Axis-aligned bounding rectangle of the envelope.
    #[inline]
    pub const fn bbox(&self) -> Rect {
        Rect {
            min: Point::nm(self.x_min, self.y_min),
            max: Point::nm(self.x_max, self.y_max),
        }
    }

    /// Returns `true` if `p` lies inside or on the boundary of this envelope.
    #[inline]
    pub const fn contains_point(&self, p: Point) -> bool {
        let x = p.x.0;
        let y = p.y.0;
        let u = x + y;
        let v = x - y;
        x >= self.x_min
            && x <= self.x_max
            && y >= self.y_min
            && y <= self.y_max
            && u >= self.u_min
            && u <= self.u_max
            && v >= self.v_min
            && v <= self.v_max
    }
}

/// Which side of a closed polygon's perimeter to offset edges toward.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum OffsetSide {
    /// Offset toward the polygon's interior (used for outer `Edge.Cuts` outlines).
    Inward,
    /// Offset toward the polygon's exterior (used for interior cutouts and concave **Keepouts**).
    Outward,
}

/// Exact `2x` signed shoelace area of `poly` in `nm²` (`> 0` for CCW, `< 0` for CW).
pub fn polygon_signed_area_2x(poly: &Polygon) -> i128 {
    let n = poly.vertices.len();
    if n < 3 {
        return 0;
    }
    let mut sum = 0i128;
    for i in 0..n {
        let a = poly.vertices[i];
        let b = poly.vertices[(i + 1) % n];
        sum += (a.x.0 as i128) * (b.y.0 as i128) - (b.x.0 as i128) * (a.y.0 as i128);
    }
    sum
}

/// Returns `true` if `poly` has at least 3 vertices and all non-collinear turns have the
/// same sign (convex polygon, either CCW or CW winding).
pub fn is_polygon_convex(poly: &Polygon) -> bool {
    let n = poly.vertices.len();
    if n < 3 {
        return false;
    }
    let mut sign = 0i128;
    for i in 0..n {
        let a = poly.vertices[i];
        let b = poly.vertices[(i + 1) % n];
        let c = poly.vertices[(i + 2) % n];
        let cross = orient2d(a, b, c);
        if cross == 0 {
            continue;
        }
        if sign == 0 {
            sign = cross.signum();
        } else if cross.signum() != sign {
            return false;
        }
    }
    sign != 0
}

#[inline]
fn round_away_from_zero(val: f64) -> i64 {
    if val >= 0.0 {
        val.ceil() as i64
    } else {
        val.floor() as i64
    }
}

/// Offset each non-degenerate edge of `poly` toward `side` by `offset` plus a `1 nm` outward
/// integer snap so every shifted edge lies at exact perpendicular distance `>= offset` from
/// its source edge.
///
/// Works identically for both CCW and CW polygon windings.
pub fn inflate_polygon_edges(poly: &Polygon, offset: Nm, side: OffsetSide) -> Vec<Segment> {
    let area2 = polygon_signed_area_2x(poly);
    if area2 == 0 {
        return Vec::new();
    }
    // For a CCW polygon (area2 > 0):
    //   left normal (-dy, dx) points INWARD; right normal (dy, -dx) points OUTWARD.
    // For a CW polygon (area2 < 0), the directions invert.
    let use_left_normal = area2.is_positive() == (side == OffsetSide::Inward);
    let dist = offset.0.max(0) as f64 + 1.0;

    let mut out = Vec::with_capacity(poly.vertices.len());
    for edge in poly.edges() {
        let dx = (edge.end.x.0 - edge.start.x.0) as f64;
        let dy = (edge.end.y.0 - edge.start.y.0) as f64;
        let len = dx.hypot(dy);
        if len == 0.0 {
            continue;
        }
        let (nx, ny) = if use_left_normal {
            (-dy / len, dx / len)
        } else {
            (dy / len, -dx / len)
        };
        let ox = round_away_from_zero(nx * dist);
        let oy = round_away_from_zero(ny * dist);
        out.push(Segment::new(
            Point::nm(edge.start.x.0 + ox, edge.start.y.0 + oy),
            Point::nm(edge.end.x.0 + ox, edge.end.y.0 + oy),
        ));
    }
    out
}

/// Intersect the infinite lines defined by segments `a` and `b`, returning the rounded
/// intersection point if the lines are not parallel.
fn line_intersection(a: Segment, b: Segment) -> Option<Point> {
    let dax = (a.end.x.0 - a.start.x.0) as f64;
    let day = (a.end.y.0 - a.start.y.0) as f64;
    let dbx = (b.end.x.0 - b.start.x.0) as f64;
    let dby = (b.end.y.0 - b.start.y.0) as f64;
    let denom = dax * dby - day * dbx;
    if denom == 0.0 {
        return None;
    }
    let rx = (b.start.x.0 - a.start.x.0) as f64;
    let ry = (b.start.y.0 - a.start.y.0) as f64;
    let t = (rx * dby - ry * dbx) / denom;
    let ix = (a.start.x.0 as f64 + t * dax).round();
    let iy = (a.start.y.0 as f64 + t * day).round();
    Some(Point::nm(ix as i64, iy as i64))
}

/// Synthesize walkaround / escape vertices around `poly` offset toward `side` by `offset`
/// (with `1 nm` outward integer snap).
///
/// - At reflex corners (concave bays of an outer `Edge.Cuts`, interior cutout, or concave
///   **Keepout**), intersects the two adjacent offset lines so the concave pocket stays
///   accessible.
/// - At convex corners (wrapping around an obstacle corner), emits both offset edge endpoints
///   (and the beveled corner vertex when well-conditioned) so octilinear detours can wrap
///   cleanly around the corner.
pub fn polygon_walkaround_vertices(poly: &Polygon, offset: Nm, side: OffsetSide) -> Vec<Point> {
    let area2 = polygon_signed_area_2x(poly);
    if area2 == 0 {
        return Vec::new();
    }
    let offset_edges = inflate_polygon_edges(poly, offset, side);
    let m = offset_edges.len();
    if m < 3 {
        return Vec::new();
    }

    let ccw = area2.is_positive();
    let max_miter_sq = {
        let lim = (offset.0.max(0) as f64 + 1.0) * 4.0;
        lim * lim
    };
    let mut vertices = Vec::with_capacity(m * 2);

    for i in 0..m {
        let prev = offset_edges[(i + m - 1) % m];
        let curr = offset_edges[i];

        // Determine whether the corner between prev -> curr is concave on `side`:
        // For CCW + Outward, a right turn (cross < 0) is concave on the outside.
        // For CCW + Inward, a left turn (cross > 0) is concave on the inside.
        let cross = orient2d(
            Point::nm(0, 0),
            Point::nm(prev.end.x.0 - prev.start.x.0, prev.end.y.0 - prev.start.y.0),
            Point::nm(curr.end.x.0 - curr.start.x.0, curr.end.y.0 - curr.start.y.0),
        );
        let is_concave_on_side = if ccw == (side == OffsetSide::Inward) {
            cross.is_positive()
        } else {
            cross.is_negative()
        };

        if is_concave_on_side {
            if let Some(hit) = line_intersection(prev, curr) {
                let dx = (hit.x.0 - prev.end.x.0) as f64;
                let dy = (hit.y.0 - prev.end.y.0) as f64;
                let d_sq = dx * dx + dy * dy;
                if d_sq <= max_miter_sq {
                    push_unique(&mut vertices, hit);
                    continue;
                }
            }
            push_unique(&mut vertices, prev.end);
            push_unique(&mut vertices, curr.start);
        } else {
            push_unique(&mut vertices, prev.end);
            push_unique(&mut vertices, curr.start);
        }
    }

    if vertices.len() > 1 && vertices.first() == vertices.last() {
        vertices.pop();
    }
    vertices
}

#[inline]
fn push_unique(out: &mut Vec<Point>, p: Point) {
    if out.last() != Some(&p) {
        out.push(p);
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::distance::{
        point_to_pad_distance_nm, point_to_polygon_distance_nm, point_to_rect_distance_nm,
        point_to_segment_distance_nm, segment_to_pad_distance_nm, segment_to_rect_distance_nm,
        segment_to_segment_distance_nm,
    };
    use pcb_core::{LayerId, LayerSet, NetId, PadId};

    use super::*;

    fn make_pad(shape: PadShape, rotation_mdeg: i32) -> Pad {
        Pad {
            id: PadId(0),
            name: "P1".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape,
            rotation_mdeg,
            layers: LayerSet::Single(LayerId(0)),
            net: Some(NetId(1)),
            drill: None,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    #[test]
    fn oct_envelope_pad_shapes_and_rotations_are_octilinear_and_outward_safe() {
        let inflate = Nm::from_um(325); // e.g. 200 um clearance + 125 um half-width
        let shapes = [
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            PadShape::Rect {
                width: Nm::from_mm(1.6),
                height: Nm::from_mm(0.8),
            },
            PadShape::Oval {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(0.9),
            },
            PadShape::RoundRect {
                width: Nm::from_mm(1.5),
                height: Nm::from_mm(1.0),
                corner_radius: Nm::from_um(250),
            },
            PadShape::Polygons(vec![Polygon::new(vec![
                Point::mm(-1.0, -0.7),
                Point::mm(1.0, -0.3),
                Point::mm(1.0, 0.3),
                Point::mm(-1.0, 0.7),
            ])]),
            PadShape::Polygons(vec![
                Polygon::from_rect(Rect::from_mm(-0.4, -0.4, 0.4, 1.4)),
                Polygon::from_rect(Rect::from_mm(-0.4, -0.4, 1.4, 0.4)),
            ]),
        ];
        let rotations = [0, 30_000, 45_000, 90_000, 135_000, 210_000];

        for shape in shapes {
            for rot in rotations {
                let pad = make_pad(shape.clone(), rot);
                let env = OctEnvelope::from_pad(&pad, inflate);
                let corners = env.corners();

                for i in 0..8 {
                    let a = corners[i];
                    let b = corners[(i + 1) % 8];
                    assert!(
                        is_octilinear(a, b),
                        "edge {i} of {shape:?} rot={rot} is not octilinear: {a:?} -> {b:?}"
                    );
                    assert!(
                        point_to_pad_distance_nm(a, &pad) >= inflate.0 as f64,
                        "corner {i} of {shape:?} rot={rot} violated inflate"
                    );
                    let seg_dist = segment_to_pad_distance_nm(Segment::new(a, b), &pad);
                    assert!(
                        seg_dist >= inflate.0 as f64,
                        "edge {i} of {shape:?} rot={rot} dist={seg_dist} < {}",
                        inflate.0
                    );
                }
            }
        }
    }

    #[test]
    fn oct_envelope_circle_rect_segment_and_convex_polygon_outward_safe() {
        let inflate = Nm::from_um(300);

        // Circle (via).
        let center = Point::mm(5.0, 5.0);
        let radius = Nm::from_um(300);
        let c_env = OctEnvelope::from_circle(center, radius, inflate);
        let c_corners = c_env.corners();
        for i in 0..8 {
            let a = c_corners[i];
            let b = c_corners[(i + 1) % 8];
            assert!(is_octilinear(a, b));
            let d = point_to_segment_distance_nm(center, Segment::new(a, b)) - radius.0 as f64;
            assert!(d >= inflate.0 as f64, "circle edge {i} dist {d} < inflate");
        }

        // Rect.
        let rect = Rect::from_mm(2.0, 3.0, 6.0, 5.0);
        let r_env = OctEnvelope::from_rect(rect, inflate);
        let r_corners = r_env.corners();
        for i in 0..8 {
            let a = r_corners[i];
            let b = r_corners[(i + 1) % 8];
            assert!(is_octilinear(a, b));
            assert!(point_to_rect_distance_nm(a, rect) >= inflate.0 as f64);
            assert!(segment_to_rect_distance_nm(Segment::new(a, b), rect) >= inflate.0 as f64);
        }

        // Segment (45° track).
        let seg = Segment::new(Point::mm(1.0, 1.0), Point::mm(4.0, 4.0));
        let half_w = Nm::from_um(125);
        let s_env = OctEnvelope::from_segment(seg, half_w, inflate);
        let s_corners = s_env.corners();
        for i in 0..8 {
            let a = s_corners[i];
            let b = s_corners[(i + 1) % 8];
            assert!(is_octilinear(a, b));
            let d = segment_to_segment_distance_nm(seg, Segment::new(a, b)) - half_w.0 as f64;
            assert!(d >= inflate.0 as f64, "seg edge {i} dist {d} < inflate");
        }

        // Convex polygon (triangle).
        let tri = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(4.0, 1.0),
            Point::mm(1.0, 5.0),
        ]);
        assert!(is_polygon_convex(&tri));
        let p_env = OctEnvelope::from_convex_polygon(&tri, inflate).expect("non-empty");
        let p_corners = p_env.corners();
        for i in 0..8 {
            let a = p_corners[i];
            let b = p_corners[(i + 1) % 8];
            assert!(is_octilinear(a, b));
            assert!(point_to_polygon_distance_nm(a, &tri) >= inflate.0 as f64);
        }
    }

    #[test]
    fn concave_l_shaped_keepout_per_edge_inflation_preserves_concave_pocket() {
        // L-shaped concave keepout (CCW):
        //   (0,0) -> (10,0) -> (10,4) -> (4,4) -> (4,10) -> (0,10)
        // The upper-right bay [4..10] x [4..10] is a routable concave pocket!
        let l_ccw = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 4.0),
            Point::mm(4.0, 4.0),
            Point::mm(4.0, 10.0),
            Point::mm(0.0, 10.0),
        ]);
        assert!(!is_polygon_convex(&l_ccw));
        assert!(polygon_signed_area_2x(&l_ccw) > 0);

        let offset = Nm::from_um(500);
        let verts_ccw = polygon_walkaround_vertices(&l_ccw, offset, OffsetSide::Outward);
        assert!(!verts_ccw.is_empty());

        // Must synthesize a pocket vertex near (4.5 mm, 4.5 mm) inside the concave bay.
        let has_pocket_vertex = verts_ccw.iter().any(|p| {
            p.x.0 >= Nm::from_mm(4.5).0
                && p.x.0 <= Nm::from_mm(4.6).0
                && p.y.0 >= Nm::from_mm(4.5).0
                && p.y.0 <= Nm::from_mm(4.6).0
        });
        assert!(
            has_pocket_vertex,
            "expected concave pocket vertex near (4.5, 4.5) mm, got {verts_ccw:?}"
        );

        // Every synthesized vertex must lie at exact distance >= offset from the keepout.
        for &v in &verts_ccw {
            let d = point_to_polygon_distance_nm(v, &l_ccw);
            assert!(
                d >= offset.0 as f64,
                "walkaround vertex {v:?} too close to keepout: {d} < {}",
                offset.0
            );
        }

        // CW winding must produce the same geometric clearance and concave pocket.
        let mut cw_pts = l_ccw.vertices.clone();
        cw_pts.reverse();
        let l_cw = Polygon::new(cw_pts);
        assert!(polygon_signed_area_2x(&l_cw) < 0);
        let verts_cw = polygon_walkaround_vertices(&l_cw, offset, OffsetSide::Outward);
        assert!(verts_cw.iter().any(|p| {
            p.x.0 >= Nm::from_mm(4.5).0
                && p.x.0 <= Nm::from_mm(4.6).0
                && p.y.0 >= Nm::from_mm(4.5).0
                && p.y.0 <= Nm::from_mm(4.6).0
        }));
        for &v in &verts_cw {
            assert!(point_to_polygon_distance_nm(v, &l_cw) >= offset.0 as f64);
        }
    }

    #[test]
    fn concave_outer_outline_inward_offset_stays_inside_substrate() {
        // L-shaped board outline: inward offset by 0.5 mm.
        let outline = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 20.0),
            Point::mm(0.0, 20.0),
        ]);
        let margin = Nm::from_um(500);
        let edges = inflate_polygon_edges(&outline, margin, OffsetSide::Inward);
        assert_eq!(edges.len(), 6);

        let verts = polygon_walkaround_vertices(&outline, margin, OffsetSide::Inward);
        assert!(!verts.is_empty());
        for &v in &verts {
            assert!(
                outline.contains_point(v),
                "inward vertex {v:?} fell outside board outline"
            );
        }
    }

    #[test]
    fn octilinear_doglegs_produce_strictly_octilinear_paths() {
        let a = Point::mm(1.0, 2.0);
        let b = Point::mm(6.0, 4.0);
        assert!(!is_octilinear(a, b));
        let [m1, m2] = octilinear_doglegs(a, b);
        let m1 = m1.expect("diag-first midpoint");
        let m2 = m2.expect("ortho-first midpoint");
        assert!(is_octilinear(a, m1) && is_octilinear(m1, b));
        assert!(is_octilinear(a, m2) && is_octilinear(m2, b));

        // Already octilinear => no midpoint needed.
        assert_eq!(octilinear_doglegs(a, Point::mm(4.0, 5.0)), [None, None]);
        assert_eq!(octilinear_doglegs(a, a), [None, None]);

        // Exact coordinates for positive and negative deltas.
        assert_eq!(m1, Point::mm(3.0, 4.0));
        assert_eq!(m2, Point::mm(4.0, 2.0));
        assert_eq!(
            octilinear_doglegs(b, a),
            [Some(Point::mm(4.0, 2.0)), Some(Point::mm(3.0, 4.0))]
        );
    }

    #[test]
    fn dirs8_and_octilinear_distance_exact() {
        assert_eq!(
            DIRS8,
            [
                (1, 0),
                (1, 1),
                (0, 1),
                (-1, 1),
                (-1, 0),
                (-1, -1),
                (0, -1),
                (1, -1),
            ]
        );

        let a = Point::nm(100, 200);
        assert_eq!(octilinear_distance_nm(a, a), 0.0);
        // dx < dy: dx = 400, dy = 800 -> 400 + 400 * SQRT_2
        let d1 = octilinear_distance_nm(a, Point::nm(500, 1000));
        assert!((d1 - (400.0 + 400.0 * SQRT_2)).abs() < 1e-9);
        // Symmetric with negative deltas.
        let d1_rev = octilinear_distance_nm(Point::nm(500, 1000), a);
        assert!((d1_rev - d1).abs() < 1e-9);
        // dx > dy: dx = 800, dy = 300 -> 500 + 300 * SQRT_2
        let d2 = octilinear_distance_nm(a, Point::nm(900, 500));
        assert!((d2 - (500.0 + 300.0 * SQRT_2)).abs() < 1e-9);
        // Pure diagonal: dx == dy == 500
        let d3 = octilinear_distance_nm(a, Point::nm(600, 700));
        assert!((d3 - 500.0 * SQRT_2).abs() < 1e-9);
    }

    #[test]
    fn oct_envelope_exact_planes_for_all_constructors() {
        // Non-symmetric center where cx != cy, cx + cy != 0, cx - cy != 0.
        let cx = 3_000_000i64;
        let cy = 7_000_000i64;
        let pos = Point::nm(cx, cy);

        // 1. Circle envelope.
        let c_env = OctEnvelope::from_circle(pos, Nm(300_000), Nm(200_000));
        let rd_c = (SQRT_2 * 500_000.0).ceil() as i64 + 2;
        assert_eq!(
            c_env,
            OctEnvelope {
                x_min: cx - 500_001,
                x_max: cx + 500_001,
                y_min: cy - 500_001,
                y_max: cy + 500_001,
                u_min: (cx + cy) - rd_c,
                u_max: (cx + cy) + rd_c,
                v_min: (cx - cy) - rd_c,
                v_max: (cx - cy) + rd_c,
            }
        );

        // 2. Rect envelope.
        let rect = Rect {
            min: Point::nm(2_000_000, 3_000_000),
            max: Point::nm(6_000_000, 5_000_000),
        };
        let r_env = OctEnvelope::from_rect(rect, Nm(300_000));
        let rd_r = (SQRT_2 * 300_000.0).ceil() as i64 + 2;
        assert_eq!(
            r_env,
            OctEnvelope {
                x_min: 2_000_000 - 300_001,
                x_max: 6_000_000 + 300_001,
                y_min: 3_000_000 - 300_001,
                y_max: 5_000_000 + 300_001,
                u_min: 5_000_000 - rd_r,
                u_max: 11_000_000 + rd_r,
                v_min: (2_000_000 - 5_000_000) - rd_r,
                v_max: (6_000_000 - 3_000_000) + rd_r,
            }
        );

        // 3. Segment envelope (asymmetric endpoints; reversed segment must match identically).
        let seg = Segment::new(
            Point::nm(1_000_000, 3_000_000),
            Point::nm(4_000_000, 8_000_000),
        );
        let s_env = OctEnvelope::from_segment(seg, Nm(125_000), Nm(300_000));
        let rd_s = (SQRT_2 * 425_000.0).ceil() as i64 + 2;
        assert_eq!(
            s_env,
            OctEnvelope {
                x_min: 1_000_000 - 425_001,
                x_max: 4_000_000 + 425_001,
                y_min: 3_000_000 - 425_001,
                y_max: 8_000_000 + 425_001,
                u_min: 4_000_000 - rd_s,
                u_max: 12_000_000 + rd_s,
                v_min: -4_000_000 - rd_s,
                v_max: -2_000_000 + rd_s,
            }
        );
        let seg_rev = Segment::new(seg.end, seg.start);
        assert_eq!(
            OctEnvelope::from_segment(seg_rev, Nm(125_000), Nm(300_000)),
            s_env
        );

        // 4. Convex polygon envelope (vertex 0 sets u_min and v_max; non-zero coords).
        assert_eq!(
            OctEnvelope::from_convex_polygon(&Polygon::new(vec![]), Nm(100_000)),
            None
        );
        let tri = Polygon::new(vec![
            Point::nm(6_000_000, 2_000_000), // u=8M (min), v=4M (max)
            Point::nm(7_000_000, 5_000_000), // u=12M, v=2M
            Point::nm(5_000_000, 8_000_000), // u=13M (max), v=-3M (min)
        ]);
        let p_env = OctEnvelope::from_convex_polygon(&tri, Nm(300_000)).expect("non-empty");
        assert_eq!(
            p_env,
            OctEnvelope {
                x_min: 5_000_000 - 300_001,
                x_max: 7_000_000 + 300_001,
                y_min: 2_000_000 - 300_001,
                y_max: 8_000_000 + 300_001,
                u_min: 8_000_000 - rd_r,
                u_max: 13_000_000 + rd_r,
                v_min: -3_000_000 - rd_r,
                v_max: 4_000_000 + rd_r,
            }
        );

        // 5. Pad envelopes: Rect, horizontal Oval, vertical Oval, and RoundRect.
        let mut rect_pad = make_pad(
            PadShape::Rect {
                width: Nm(1_600_000),
                height: Nm(800_000),
            },
            0,
        );
        rect_pad.position = pos;
        let rp_env = OctEnvelope::from_pad(&rect_pad, Nm(200_000));
        let rp_diag = (SQRT_2 * (FRAC_1_SQRT_2 * 1_200_000.0 + 200_000.0)).ceil() as i64 + 2;
        assert_eq!(
            rp_env,
            OctEnvelope {
                x_min: cx - 1_000_001,
                x_max: cx + 1_000_001,
                y_min: cy - 600_001,
                y_max: cy + 600_001,
                u_min: (cx + cy) - rp_diag,
                u_max: (cx + cy) + rp_diag,
                v_min: (cx - cy) - rp_diag,
                v_max: (cx - cy) + rp_diag,
            }
        );

        // Horizontal Oval (width > height) and Vertical Oval (height > width) at 0° and 30°.
        let mut h_oval = make_pad(
            PadShape::Oval {
                width: Nm(2_000_000),
                height: Nm(800_000),
            },
            0,
        );
        h_oval.position = pos;
        let ho_env = OctEnvelope::from_pad(&h_oval, Nm(200_000));
        let ho_diag =
            (SQRT_2 * (FRAC_1_SQRT_2 * 600_000.0 + 400_000.0 + 200_000.0)).ceil() as i64 + 2;
        assert_eq!(
            ho_env,
            OctEnvelope {
                x_min: cx - 1_200_001,
                x_max: cx + 1_200_001,
                y_min: cy - 600_001,
                y_max: cy + 600_001,
                u_min: (cx + cy) - ho_diag,
                u_max: (cx + cy) + ho_diag,
                v_min: (cx - cy) - ho_diag,
                v_max: (cx - cy) + ho_diag,
            }
        );

        let mut v_oval = make_pad(
            PadShape::Oval {
                width: Nm(800_000),
                height: Nm(2_000_000),
            },
            0,
        );
        v_oval.position = pos;
        let vo_env = OctEnvelope::from_pad(&v_oval, Nm(200_000));
        assert_eq!(
            vo_env,
            OctEnvelope {
                x_min: cx - 600_001,
                x_max: cx + 600_001,
                y_min: cy - 1_200_001,
                y_max: cy + 1_200_001,
                u_min: (cx + cy) - ho_diag,
                u_max: (cx + cy) + ho_diag,
                v_min: (cx - cy) - ho_diag,
                v_max: (cx - cy) + ho_diag,
            }
        );

        // RoundRect at 0°.
        let mut rr_pad = make_pad(
            PadShape::RoundRect {
                width: Nm(1_600_000),
                height: Nm(1_000_000),
                corner_radius: Nm(200_000),
            },
            0,
        );
        rr_pad.position = pos;
        let rr_env = OctEnvelope::from_pad(&rr_pad, Nm(200_000));
        // ihw = 600k, ihh = 300k, r = 200k => diag support = FRAC_1_SQRT_2 * 900k + 200k
        let rr_diag =
            (SQRT_2 * (FRAC_1_SQRT_2 * 900_000.0 + 200_000.0 + 200_000.0)).ceil() as i64 + 2;
        assert_eq!(
            rr_env,
            OctEnvelope {
                x_min: cx - 1_000_001,
                x_max: cx + 1_000_001,
                y_min: cy - 700_001,
                y_max: cy + 700_001,
                u_min: (cx + cy) - rr_diag,
                u_max: (cx + cy) + rr_diag,
                v_min: (cx - cy) - rr_diag,
                v_max: (cx - cy) + rr_diag,
            }
        );
    }

    #[test]
    fn oct_envelope_corners_unique_corners_and_contains_point() {
        // Non-degenerate octagon centered at (30, 70).
        let env = OctEnvelope {
            x_min: 20,
            x_max: 40,
            y_min: 60,
            y_max: 80,
            u_min: 85,
            u_max: 115,
            v_min: -55,
            v_max: -25,
        };
        assert_eq!(
            env.corners(),
            [
                Point::nm(40, 65),
                Point::nm(40, 75),
                Point::nm(35, 80),
                Point::nm(25, 80),
                Point::nm(20, 75),
                Point::nm(20, 65),
                Point::nm(25, 60),
                Point::nm(35, 60),
            ]
        );
        assert_eq!(env.unique_corners().len(), 8);
        assert_eq!(env.unique_corners(), env.corners().to_vec());

        // Square envelope collapses 8 corners down to 4 unique corners (including first == last).
        let sq = OctEnvelope {
            x_min: 0,
            x_max: 10,
            y_min: 0,
            y_max: 10,
            u_min: 0,
            u_max: 20,
            v_min: -10,
            v_max: 10,
        };
        assert_eq!(
            sq.unique_corners(),
            vec![
                Point::nm(10, 0),
                Point::nm(10, 10),
                Point::nm(0, 10),
                Point::nm(0, 0),
            ]
        );

        // Single-point degenerate envelope retains its 1 corner.
        let pt = OctEnvelope {
            x_min: 5,
            x_max: 5,
            y_min: 5,
            y_max: 5,
            u_min: 10,
            u_max: 10,
            v_min: 0,
            v_max: 0,
        };
        assert_eq!(pt.unique_corners(), vec![Point::nm(5, 5)]);

        // contains_point: interior, on each of the 8 planes, and 1 nm outside each plane.
        assert!(env.contains_point(Point::nm(30, 70)));
        // x_min / x_max
        assert!(env.contains_point(Point::nm(20, 70)));
        assert!(!env.contains_point(Point::nm(19, 70)));
        assert!(env.contains_point(Point::nm(40, 70)));
        assert!(!env.contains_point(Point::nm(41, 70)));
        // y_min / y_max
        assert!(env.contains_point(Point::nm(30, 60)));
        assert!(!env.contains_point(Point::nm(30, 59)));
        assert!(env.contains_point(Point::nm(30, 80)));
        assert!(!env.contains_point(Point::nm(30, 81)));
        // u_min / u_max
        assert!(env.contains_point(Point::nm(22, 63))); // u = 85, v = -41
        assert!(!env.contains_point(Point::nm(21, 63))); // u = 84
        assert!(env.contains_point(Point::nm(38, 77))); // u = 115, v = -39
        assert!(!env.contains_point(Point::nm(39, 77))); // u = 116
        // v_min / v_max
        assert!(env.contains_point(Point::nm(22, 77))); // u = 99, v = -55
        assert!(!env.contains_point(Point::nm(21, 77))); // v = -56
        assert!(env.contains_point(Point::nm(38, 63))); // u = 101, v = -25
        assert!(!env.contains_point(Point::nm(39, 63))); // v = -24
    }

    #[test]
    fn polygon_area_convexity_and_diagonal_edge_inflation() {
        // Degenerate polygons (< 3 vertices).
        assert_eq!(polygon_signed_area_2x(&Polygon::new(vec![])), 0);
        assert_eq!(
            polygon_signed_area_2x(&Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0)])),
            0
        );
        assert!(!is_polygon_convex(&Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(10, 0),
        ])));

        // Triangle (n == 3).
        let tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0), Point::nm(0, 10)]);
        assert_eq!(polygon_signed_area_2x(&tri), 100);
        assert!(is_polygon_convex(&tri));

        // Convex 4-gon (n > 3).
        let sq = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(10, 0),
            Point::nm(10, 10),
            Point::nm(0, 10),
        ]);
        assert!(is_polygon_convex(&sq));

        // Concave 4-gon (arrowhead) with reflex vertex at index 2.
        let dart = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(10, 0),
            Point::nm(3, 3),
            Point::nm(0, 10),
        ]);
        assert!(!is_polygon_convex(&dart));

        // Diagonal edge inflation checks exact +1 nm snap and round_away_from_zero for both signs.
        let edges = inflate_polygon_edges(&tri, Nm(10), OffsetSide::Outward);
        assert_eq!(edges.len(), 3);
        // Bottom edge (0,0)->(10,0): outward normal (0, -1), dist = 11 => oy = -11.
        assert_eq!(
            edges[0],
            Segment::new(Point::nm(0, -11), Point::nm(10, -11))
        );
        // Hypotenuse (10,0)->(0,10): outward normal (+1/sqrt2, +1/sqrt2), dist = 11 => +7.778 -> ceil = +8.
        assert_eq!(edges[1], Segment::new(Point::nm(18, 8), Point::nm(8, 18)));
        // Left edge (0,10)->(0,0): outward normal (-1, 0), dist = 11 => ox = -11.
        assert_eq!(
            edges[2],
            Segment::new(Point::nm(-11, 10), Point::nm(-11, 0))
        );

        // Inward hypotenuse has negative fractional normal (-7.778 -> floor = -8).
        let inward_edges = inflate_polygon_edges(&tri, Nm(10), OffsetSide::Inward);
        assert_eq!(
            inward_edges[1],
            Segment::new(Point::nm(2, -8), Point::nm(-8, 2))
        );
    }

    #[test]
    fn polygon_walkaround_vertices_winding_miter_limit_and_wraparound_dedup() {
        // 1. Triangle walkaround (m == 3): CCW inward emits 3 mitered corners, outward emits 6 beveled corners.
        let tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(100, 0), Point::nm(0, 100)]);
        let tri_in = polygon_walkaround_vertices(&tri, Nm(10), OffsetSide::Inward);
        assert_eq!(tri_in.len(), 3);
        let tri_out = polygon_walkaround_vertices(&tri, Nm(10), OffsetSide::Outward);
        assert_eq!(tri_out.len(), 6);

        // 2. CW inward L-shape verifies CW + Inward branch and exact vertex count.
        let l_cw = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(0.0, 20.0),
            Point::mm(10.0, 20.0),
            Point::mm(10.0, 10.0),
            Point::mm(20.0, 10.0),
            Point::mm(20.0, 0.0),
        ]);
        let l_cw_in = polygon_walkaround_vertices(&l_cw, Nm::from_um(500), OffsetSide::Inward);
        // 5 convex corners (mitered -> 1 vertex each) + 1 reflex corner (beveled -> 2 vertices) = 7 vertices.
        assert_eq!(l_cw_in.len(), 7);
        for &v in &l_cw_in {
            assert!(l_cw.contains_point(v));
        }

        // 3. Miter limit boundary test: offset = 10 nm -> dist = 11 nm -> lim = 44 nm (max_miter_sq = 1936).
        // Wedge with acute corner miter distance d_sq = 35^2 + 21^2 = 1666 (<= 1936, mitered -> 3 vertices).
        let wedge_within = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(1000, 0),
            Point::nm(1000, 600),
        ]);
        let w_verts = polygon_walkaround_vertices(&wedge_within, Nm(10), OffsetSide::Inward);
        assert_eq!(w_verts.len(), 3);
        assert!(w_verts.contains(&Point::nm(41, 11)), "got {w_verts:?}");

        // Sharper wedge with acute corner miter distance d_sq = 42^2 + 21^2 = 2205 (> 1936, beveled -> 4 vertices).
        let wedge_exceeds = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(1000, 0),
            Point::nm(1000, 500),
        ]);
        let w_bevel = polygon_walkaround_vertices(&wedge_exceeds, Nm(10), OffsetSide::Inward);
        assert_eq!(w_bevel.len(), 4);

        // 4. Wraparound dedup when first == last (len > 1) and single-vertex retention (len == 1).
        let thin_rect = Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(10, 0),
            Point::nm(10, 2),
            Point::nm(0, 2),
        ]);
        assert_eq!(
            polygon_walkaround_vertices(&thin_rect, Nm(0), OffsetSide::Inward),
            vec![Point::nm(1, 1), Point::nm(9, 1)]
        );

        let tiny_tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(4, 0), Point::nm(0, 4)]);
        assert_eq!(
            polygon_walkaround_vertices(&tiny_tri, Nm(0), OffsetSide::Inward),
            vec![Point::nm(1, 1)]
        );
    }

    #[test]
    fn oct_envelope_from_pad_drill_gt_shape_and_from_pad_on_layer() {
        let inflate = Nm::from_um(300);

        // 1. Flashed pad with drill (1.0 mm) > shape (0.6 mm): from_pad must cover drill/2 + inflate.
        let drill_gt_pad = Pad {
            id: pcb_core::PadId(1),
            name: "DRILL_GT".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(0.6),
            },
            rotation_mdeg: 0,
            layers: pcb_core::LayerSet::All,
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let env_gt = OctEnvelope::from_pad(&drill_gt_pad, inflate);
        for c in env_gt.corners() {
            let d = c.distance_nm(drill_gt_pad.position);
            assert!(
                d >= 500_000.0 + inflate.0 as f64,
                "corner {c:?} distance {d} < drill_r + inflate"
            );
        }
        assert_eq!(env_gt.x_max, 10_000_000 + 800_000 + 1);

        // 2. Partial-layer THT pad: flashed on L0 & L3 (shape=1.4mm, drill=0.8mm).
        let partial_tht = Pad {
            id: pcb_core::PadId(2),
            name: "PARTIAL".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            rotation_mdeg: 0,
            layers: pcb_core::LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let env_flashed = OctEnvelope::from_pad_on_layer(&partial_tht, LayerId(0), inflate)
            .expect("flashed layer");
        let env_unflashed = OctEnvelope::from_pad_on_layer(&partial_tht, LayerId(1), inflate)
            .expect("unflashed drilled barrel");
        assert_eq!(env_flashed, OctEnvelope::from_pad(&partial_tht, inflate));
        assert_eq!(
            env_unflashed,
            OctEnvelope::from_circle(partial_tht.position, Nm::from_um(400), inflate)
        );
        // Unflashed envelope is strictly tighter than flashed annular-ring envelope.
        assert!(env_unflashed.x_max < env_flashed.x_max);
        for c in env_unflashed.corners() {
            assert!(c.distance_nm(partial_tht.position) >= 400_000.0 + inflate.0 as f64);
        }

        // 3. Undrilled SMD pad absent from L1 returns None.
        let smd = Pad {
            id: pcb_core::PadId(3),
            name: "SMD".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(5.0, 5.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            layers: pcb_core::LayerSet::Single(LayerId(0)),
            net: None,
            drill: None,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        assert!(OctEnvelope::from_pad_on_layer(&smd, LayerId(0), inflate).is_some());
        assert!(OctEnvelope::from_pad_on_layer(&smd, LayerId(1), inflate).is_none());
    }

    #[test]
    fn from_shape_at_polygons_exact_bounds_at_non_origin_center() {
        let poly = Polygon::new(vec![
            Point::nm(-200_000, -100_000),
            Point::nm(300_000, -100_000),
            Point::nm(300_000, 400_000),
            Point::nm(-200_000, 400_000),
        ]);
        let shape = PadShape::Polygons(vec![poly]);
        let center = Point::nm(10_000_000, 20_000_000);
        let inflate = Nm(100_000);
        let env = OctEnvelope::from_shape_at(center, &shape, 0.0, inflate);

        let inf = 100_000.0_f64;
        let inf_d = std::f64::consts::SQRT_2 * inf;
        let x_min = 9_800_000.0_f64;
        let x_max = 10_300_000.0_f64;
        let y_min = 19_900_000.0_f64;
        let y_max = 20_400_000.0_f64;
        let u_min = x_min + y_min;
        let u_max = x_max + y_max;
        let v_min = x_min - y_max;
        let v_max = x_max - y_min;

        assert_eq!(env.x_min, (x_min - inf).floor() as i64 - 1);
        assert_eq!(env.x_max, (x_max + inf).ceil() as i64 + 1);
        assert_eq!(env.y_min, (y_min - inf).floor() as i64 - 1);
        assert_eq!(env.y_max, (y_max + inf).ceil() as i64 + 1);
        assert_eq!(env.u_min, (u_min - inf_d).floor() as i64 - 2);
        assert_eq!(env.u_max, (u_max + inf_d).ceil() as i64 + 2);
        assert_eq!(env.v_min, (v_min - inf_d).floor() as i64 - 2);
        assert_eq!(env.v_max, (v_max + inf_d).ceil() as i64 + 2);
    }
}
