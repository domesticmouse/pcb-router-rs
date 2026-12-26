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
use pcb_core::{Nm, Pad, PadShape, Point, Polygon, Rect, Segment};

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
    let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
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
    /// Exact support-function 8-sided octilinear envelope of `pad` inflated outward by
    /// `inflate` (`clearance + trace_half_width`), with outward integer rounding (`+1 nm`
    /// cardinal snap, `+2` in `u`/`v` space) so every boundary point satisfies
    /// `point_to_pad_distance_nm >= inflate`.
    pub fn from_pad(pad: &Pad, inflate: Nm) -> Self {
        let cx = pad.position.x.0;
        let cy = pad.position.y.0;
        let theta = pad.rotation_rad();
        let (sin_t, cos_t) = theta.sin_cos();

        let support = |nx: f64, ny: f64| -> f64 {
            // Rotate world normal into pad-local coordinates by -theta.
            let lx = (nx * cos_t + ny * sin_t).abs();
            let ly = (-nx * sin_t + ny * cos_t).abs();
            match pad.shape {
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
            }
        };

        let inf = inflate.0.max(0) as f64;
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
    let use_left_normal = (area2 > 0) == (side == OffsetSide::Inward);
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
    if denom.abs() < 1e-6 {
        return None;
    }
    let rx = (b.start.x.0 - a.start.x.0) as f64;
    let ry = (b.start.y.0 - a.start.y.0) as f64;
    let t = (rx * dby - ry * dbx) / denom;
    let ix = (a.start.x.0 as f64 + t * dax).round();
    let iy = (a.start.y.0 as f64 + t * day).round();
    if !ix.is_finite() || !iy.is_finite() {
        return None;
    }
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

    let ccw = area2 > 0;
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
        let is_concave_on_side = if ccw {
            (side == OffsetSide::Inward && cross > 0) || (side == OffsetSide::Outward && cross < 0)
        } else {
            (side == OffsetSide::Inward && cross < 0) || (side == OffsetSide::Outward && cross > 0)
        };

        if is_concave_on_side {
            if let Some(hit) = line_intersection(prev, curr) {
                let d_sq = (hit.x.0 - prev.end.x.0) as f64 * (hit.x.0 - prev.end.x.0) as f64
                    + (hit.y.0 - prev.end.y.0) as f64 * (hit.y.0 - prev.end.y.0) as f64;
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
            position: Point::mm(10.0, 10.0),
            shape,
            rotation_mdeg,
            layers: LayerSet::Single(LayerId(0)),
            net: Some(NetId(1)),
            drill: None,
            zone_connect: None,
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
        ];
        let rotations = [0, 30_000, 45_000, 90_000, 135_000, 210_000];

        for shape in shapes {
            for rot in rotations {
                let pad = make_pad(shape, rot);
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
    }
}
