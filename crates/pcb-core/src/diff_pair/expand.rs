use std::f64::consts::SQRT_2;

use crate::board::DiffPair;
use crate::diff_pair::DiffPairCorridor;
use crate::distance::segments_intersect;
use crate::geom::{Point, Segment, is_octilinear, orient2d};
use crate::ids::LayerId;
use crate::solution::{Track, Via};

/// Which side of the directed centerline carries the positive (`pos`) leg.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum PairPolarity {
    /// Positive leg lies on the left (`+90°` CCW from travel direction); negative on the right.
    PosLeft,
    /// Positive leg lies on the right (`-90°` CW from travel direction); negative on the left.
    PosRight,
}

/// A single-layer octilinear centerline run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CenterlineRun {
    /// Copper layer carrying this centerline run.
    pub layer: LayerId,
    /// Ordered octilinear vertices (`points.len() >= 2`).
    pub points: Vec<Point>,
}

/// Expanded dual-track and **Matched Via Pair** geometry emitted by [`expand_centerline_to_pair`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ExpandedDiffPair {
    /// Expanded octilinear copper tracks for the positive leg (`dp.pos`).
    pub tracks_p: Vec<Track>,
    /// Expanded octilinear copper tracks for the negative leg (`dp.neg`).
    pub tracks_n: Vec<Track>,
    /// Synthesized matched vias for the positive leg (`dp.pos`).
    pub vias_p: Vec<Via>,
    /// Synthesized matched vias for the negative leg (`dp.neg`).
    pub vias_n: Vec<Via>,
}

/// Error returned when a centerline path cannot be expanded into legal octilinear dual tracks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ExpandError {
    /// Input centerline is empty or has fewer than 2 distinct points.
    EmptyCenterline,
    /// Two consecutive centerline points are not strictly octilinear (`0°`, `45°`, or `90°`).
    NonOctilinearSegment {
        /// Start of the non-octilinear segment.
        start: Point,
        /// End of the non-octilinear segment.
        end: Point,
    },
    /// Consecutive centerline runs do not meet at a shared via-transition coordinate.
    DisconnectedViaTransition {
        /// End of the outgoing run.
        from_end: Point,
        /// Start of the incoming run.
        to_start: Point,
    },
    /// Unrecoverable self-intersection (e.g., 180° hairpin or crossing P/N legs).
    SelfIntersection,
}

/// 8-way octilinear direction index (CCW from East: `0=E, 1=NE, 2=N, 3=NW, 4=W, 5=SW, 6=S, 7=SE`).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct Dir8(u8);

impl Dir8 {
    #[inline]
    fn from_points(a: Point, b: Point) -> Option<Self> {
        if !is_octilinear(a, b) {
            return None;
        }
        let dx = (b.x.0 - a.x.0).signum();
        let dy = (b.y.0 - a.y.0).signum();
        let code = match (dx, dy) {
            (1, 0) => 0,
            (1, 1) => 1,
            (0, 1) => 2,
            (-1, 1) => 3,
            (-1, 0) => 4,
            (-1, -1) => 5,
            (0, -1) => 6,
            (1, -1) => 7,
            _ => return None,
        };
        Some(Self(code))
    }

    #[inline]
    const fn unit_step(self) -> (i64, i64) {
        match self.0 {
            0 => (1, 0),
            1 => (1, 1),
            2 => (0, 1),
            3 => (-1, 1),
            4 => (-1, 0),
            5 => (-1, -1),
            6 => (0, -1),
            _ => (1, -1),
        }
    }

    #[inline]
    const fn is_diagonal(self) -> bool {
        (self.0 & 1) == 1
    }

    /// Signed turn in multiples of 45° in `[-3, 4]` (positive = left/CCW, negative = right/CW).
    #[inline]
    const fn turn_steps(self, next: Self) -> i8 {
        let diff = (next.0 + 8 - self.0) & 7;
        if diff <= 4 {
            diff as i8
        } else {
            diff as i8 - 8
        }
    }
}

/// Exact integer equation of an octilinear line.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum OctLine {
    /// Horizontal: `y = c`.
    Horiz(i64),
    /// Vertical: `x = c`.
    Vert(i64),
    /// 45° slash (NE/SW): `y - x = c`.
    Slash(i64),
    /// 135° backslash (NW/SE): `x + y = c`.
    Backslash(i64),
}

impl OctLine {
    /// Build the exact integer offset line for segment starting at `p` in direction `dir`,
    /// shifted to `side` (`+1` = left/CCW, `-1` = right/CW) by `h_ortho` (for H/V) or
    /// even `h_diag` (for 45°/135°).
    #[inline]
    const fn offset_from(p: Point, dir: Dir8, side: i64, h_ortho: i64, h_diag: i64) -> Self {
        match dir.0 {
            // E: left normal is +Y
            0 => Self::Horiz(p.y.0 + side * h_ortho),
            // NE: y - x = c, left normal is (-1, +1)/sqrt(2) -> Δ(y - x) = +h_diag
            1 => Self::Slash((p.y.0 - p.x.0) + side * h_diag),
            // N: left normal is -X
            2 => Self::Vert(p.x.0 - side * h_ortho),
            // NW: x + y = c, left normal is (-1, -1)/sqrt(2) -> Δ(x + y) = -h_diag
            3 => Self::Backslash((p.x.0 + p.y.0) - side * h_diag),
            // W: left normal is -Y
            4 => Self::Horiz(p.y.0 - side * h_ortho),
            // SW: y - x = c, left normal is (+1, -1)/sqrt(2) -> Δ(y - x) = -h_diag
            5 => Self::Slash((p.y.0 - p.x.0) - side * h_diag),
            // S: left normal is +X
            6 => Self::Vert(p.x.0 + side * h_ortho),
            // SE: x + y = c, left normal is (+1, +1)/sqrt(2) -> Δ(x + y) = +h_diag
            _ => Self::Backslash((p.x.0 + p.y.0) + side * h_diag),
        }
    }

    /// Exact integer endpoint offset perpendicular to `dir` at `p`.
    /// Requires `h_diag` to be even so diagonal endpoints are exact integers on `self`.
    #[inline]
    const fn offset_point(p: Point, dir: Dir8, side: i64, h_ortho: i64, h_diag: i64) -> Point {
        let hd = h_diag / 2;
        match dir.0 {
            0 => Point::nm(p.x.0, p.y.0 + side * h_ortho),
            1 => Point::nm(p.x.0 - side * hd, p.y.0 + side * hd),
            2 => Point::nm(p.x.0 - side * h_ortho, p.y.0),
            3 => Point::nm(p.x.0 - side * hd, p.y.0 - side * hd),
            4 => Point::nm(p.x.0, p.y.0 - side * h_ortho),
            5 => Point::nm(p.x.0 + side * hd, p.y.0 - side * hd),
            6 => Point::nm(p.x.0 + side * h_ortho, p.y.0),
            _ => Point::nm(p.x.0 + side * hd, p.y.0 + side * hd),
        }
    }

    /// Intersect two non-parallel octilinear lines. Returns `None` if parallel or if
    /// `Slash ∩ Backslash` has odd parity (handled by [`Self::intersect_adjusting_second`]).
    #[inline]
    fn intersect(self, other: Self) -> Option<Point> {
        match (self, other) {
            (Self::Horiz(cy), Self::Vert(cx)) | (Self::Vert(cx), Self::Horiz(cy)) => {
                Some(Point::nm(cx, cy))
            }
            (Self::Horiz(cy), Self::Slash(cs)) | (Self::Slash(cs), Self::Horiz(cy)) => {
                Some(Point::nm(cy - cs, cy))
            }
            (Self::Horiz(cy), Self::Backslash(cb)) | (Self::Backslash(cb), Self::Horiz(cy)) => {
                Some(Point::nm(cb - cy, cy))
            }
            (Self::Vert(cx), Self::Slash(cs)) | (Self::Slash(cs), Self::Vert(cx)) => {
                Some(Point::nm(cx, cx + cs))
            }
            (Self::Vert(cx), Self::Backslash(cb)) | (Self::Backslash(cb), Self::Vert(cx)) => {
                Some(Point::nm(cx, cb - cx))
            }
            (Self::Slash(cs), Self::Backslash(cb)) | (Self::Backslash(cb), Self::Slash(cs)) => {
                let sum = cb as i128 + cs as i128;
                let diff = cb as i128 - cs as i128;
                if (sum & 1) != 0 {
                    return None;
                }
                Some(Point::nm((diff / 2) as i64, (sum / 2) as i64))
            }
            _ => None,
        }
    }

    /// Intersect `self` with `other`, nudging `other`'s diagonal intercept by `±1 nm` if needed to
    /// preserve exact integer octilinear parity on a trimmed `Slash ∩ Backslash` corner.
    #[inline]
    fn intersect_adjusting_second(self, other: &mut Self) -> Option<Point> {
        if let Some(p) = self.intersect(*other) {
            return Some(p);
        }
        match (self, *other) {
            (Self::Slash(_), Self::Backslash(cb)) => {
                *other = Self::Backslash(cb + 1);
                self.intersect(*other)
            }
            (Self::Backslash(_), Self::Slash(cs)) => {
                *other = Self::Slash(cs + 1);
                self.intersect(*other)
            }
            _ => None,
        }
    }
}

/// Round `val` to the nearest even integer.
#[inline]
fn round_even(val: f64) -> i64 {
    2 * (val * 0.5).round() as i64
}

/// Compute exact even diagonal offset intercepts `(h_diag_p, h_diag_n)` for `(h_p, h_n)` so:
/// - Both `h_diag_p` and `h_diag_n` are even (exact integer endpoints on diagonal segments).
/// - `|(h_diag_p + h_diag_n) / sqrt(2) - (h_p + h_n)| <= 1 / sqrt(2) < 1 nm`.
#[inline]
fn diagonal_offsets(h_p: i64, h_n: i64) -> (i64, i64) {
    let target_total = (h_p + h_n) as f64 * SQRT_2;
    let h_diag_p = round_even(h_p as f64 * SQRT_2);
    let h_diag_n = round_even(target_total - h_diag_p as f64);
    (h_diag_p, h_diag_n)
}

/// Compute exact even diagonal via offsets `(hv_diag_p, hv_diag_n)` with identical flare deltas
/// (`hv_diag_p - h_diag_p == hv_diag_n - h_diag_n`) so diagonal **Matched Via Pairs** introduce
/// exact `0 nm` **Intra-Pair Skew** while guaranteeing `(hv_diag_p + hv_diag_n) / sqrt(2) >= via_pitch`.
#[inline]
fn diagonal_via_offsets(h_diag_p: i64, h_diag_n: i64, via_pitch: i64) -> (i64, i64) {
    let needed_total = (via_pitch as f64 * SQRT_2).ceil() as i64;
    let cur_total = h_diag_p + h_diag_n;
    if needed_total <= cur_total {
        return (h_diag_p, h_diag_n);
    }
    let diff = needed_total - cur_total;
    // Smallest even delta such that 2 * delta >= diff (i.e. delta = 2 * ceil(diff / 4)).
    let delta = ((diff + 3) / 4) * 2;
    (h_diag_p + delta, h_diag_n + delta)
}

/// Validate octilinearity, merge collinear steps, reject 180° foldbacks, and simplify redundant
/// sub-`2h tan(22.5°)` triangular zig-zags on a single-layer centerline polyline.
fn clean_centerline_points(points: &[Point], h_max: i64) -> Result<Vec<Point>, ExpandError> {
    if points.len() < 2 {
        return Err(ExpandError::EmptyCenterline);
    }

    // 1. Validate octilinearity and drop consecutive duplicates.
    let mut dedup: Vec<Point> = Vec::with_capacity(points.len());
    dedup.push(points[0]);
    for &p in &points[1..] {
        let prev = *dedup.last().unwrap();
        if p == prev {
            continue;
        }
        if !is_octilinear(prev, p) {
            return Err(ExpandError::NonOctilinearSegment {
                start: prev,
                end: p,
            });
        }
        dedup.push(p);
    }
    if dedup.len() < 2 {
        return Err(ExpandError::EmptyCenterline);
    }

    // 2. Merge collinear consecutive steps and detect immediate 180° foldbacks.
    let mut merged = merge_collinear(&dedup)?;

    // 3. Simplify redundant sub-2h*tan(22.5°) triangular zig-zags:
    //    pattern `p[i-1] -> p[i] -> p[i+1] -> p[i+2]` where `d0 == d3`, `d1` and `d2` are
    //    symmetric ±45° jogs returning to the line of `d0` (`orient2d(p[i-1], p[i], p[i+2]) == 0`),
    //    and each jog length <= 2 * h_max * tan(22.5°).
    let zigzag_thresh_nm = 2.0 * (h_max as f64) * (SQRT_2 - 1.0);
    let max_passes = merged.len();
    for _ in 0..max_passes {
        let mut changed = false;
        let mut out: Vec<Point> = Vec::with_capacity(merged.len());
        let mut skip_until = 0_usize;
        for i in 0..merged.len() {
            if i < skip_until {
                continue;
            }
            if i >= 1 && i + 2 < merged.len() {
                let p_prev = *out.last().unwrap();
                let p_a = merged[i];
                let p_b = merged[i + 1];
                let p_c = merged[i + 2];
                if let (Some(d0), Some(d1), Some(d2)) = (
                    Dir8::from_points(p_prev, p_a),
                    Dir8::from_points(p_a, p_b),
                    Dir8::from_points(p_b, p_c),
                ) {
                    let t1 = d0.turn_steps(d1);
                    let t2 = d1.turn_steps(d2);
                    let returns_to_line = orient2d(p_prev, p_a, p_c) == 0;
                    let is_symmetric_jog = (t1, t2) == (1, -2) || (t1, t2) == (-1, 2);
                    if returns_to_line
                        && is_symmetric_jog
                        && p_a.distance_nm(p_b) <= zigzag_thresh_nm
                        && p_b.distance_nm(p_c) <= zigzag_thresh_nm
                    {
                        // Skip p_a and p_b; p_c continues straight along d0 from p_prev.
                        changed = true;
                        skip_until = i + 2;
                        continue;
                    }
                }
            }
            out.push(merged[i]);
        }
        if !changed {
            break;
        }
        merged = merge_collinear(&out)?;
    }

    Ok(merged)
}

fn merge_collinear(points: &[Point]) -> Result<Vec<Point>, ExpandError> {
    let mut out: Vec<Point> = Vec::with_capacity(points.len());
    for &p in points {
        if out.len() >= 2 {
            let a = out[out.len() - 2];
            let b = out[out.len() - 1];
            if p == b {
                continue;
            }
            let d_prev = Dir8::from_points(a, b)
                .ok_or(ExpandError::NonOctilinearSegment { start: a, end: b })?;
            let d_next = Dir8::from_points(b, p)
                .ok_or(ExpandError::NonOctilinearSegment { start: b, end: p })?;
            if d_prev == d_next {
                out.pop();
            }
        }
        out.push(p);
    }
    if out.len() < 2 {
        return Err(ExpandError::EmptyCenterline);
    }
    Ok(out)
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct OffsetSeg {
    dir: Dir8,
    line: OctLine,
}

#[inline]
fn forward_dot(a: Point, b: Point, dir: Dir8) -> i128 {
    let (ux, uy) = dir.unit_step();
    (b.x.0 as i128 - a.x.0 as i128) * (ux as i128) + (b.y.0 as i128 - a.y.0 as i128) * (uy as i128)
}

/// Expand a cleaned single-layer centerline into an exact integer octilinear offset polyline
/// for one leg, trimming collapsed inner corners and rejecting unrecoverable hairpins.
fn offset_single_leg(
    center: &[Point],
    side: i64,
    h_ortho: i64,
    h_diag: i64,
) -> Result<Vec<Point>, ExpandError> {
    let mut segs: Vec<OffsetSeg> = Vec::with_capacity(center.len());
    for w in center.windows(2) {
        let dir = Dir8::from_points(w[0], w[1]).ok_or(ExpandError::NonOctilinearSegment {
            start: w[0],
            end: w[1],
        })?;
        let line = OctLine::offset_from(w[0], dir, side, h_ortho, h_diag);
        segs.push(OffsetSeg { dir, line });
    }

    let start_pt = OctLine::offset_point(center[0], segs[0].dir, side, h_ortho, h_diag);
    let mut end_pt = OctLine::offset_point(
        center[center.len() - 1],
        segs[segs.len() - 1].dir,
        side,
        h_ortho,
        h_diag,
    );

    // Iteratively compute corner vertices and trim collapsed inner segments.
    loop {
        if segs.is_empty() {
            return Err(ExpandError::SelfIntersection);
        }

        // Compute vertices for current active segments.
        let mut verts: Vec<Point> = Vec::new();
        verts.push(start_pt);
        let mut parallel_collapse: Option<usize> = None;
        for i in 0..(segs.len() - 1) {
            let next = i + 1;
            let old_next_line = segs[next].line;
            let mut next_line = old_next_line;
            if let Some(corner) = segs[i].line.intersect_adjusting_second(&mut next_line) {
                if next_line != old_next_line {
                    segs[next].line = next_line;
                    if next == segs.len() - 1 {
                        // Keep the terminal endpoint on the nudged diagonal line (+1 nm).
                        end_pt = match next_line {
                            OctLine::Backslash(_) => Point::nm(end_pt.x.0 + 1, end_pt.y.0),
                            OctLine::Slash(_) => Point::nm(end_pt.x.0, end_pt.y.0 + 1),
                            _ => end_pt,
                        };
                    }
                }
                verts.push(corner);
            } else if segs[i] == segs[next] {
                // Collinear segments merged after an intermediate bump collapsed.
                parallel_collapse = Some(next);
                break;
            } else {
                // Opposite (180° hairpin) or non-collinear parallel lines -> unrecoverable.
                return Err(ExpandError::SelfIntersection);
            }
        }
        if let Some(drop_idx) = parallel_collapse {
            segs.remove(drop_idx);
            continue;
        }
        verts.push(end_pt);

        // Check every active segment for forward progress along its direction.
        let mut collapsed_idx: Option<usize> = None;
        for i in 0..segs.len() {
            let dot = forward_dot(verts[i], verts[i + 1], segs[i].dir);
            if dot <= 0 {
                // If an endpoint segment collapsed/reversed, the portal cannot be met cleanly.
                if i == 0 || i + 1 == segs.len() {
                    return Err(ExpandError::SelfIntersection);
                }
                collapsed_idx = Some(i);
                break;
            }
        }

        if let Some(idx) = collapsed_idx {
            segs.remove(idx);
            continue;
        }

        // Verify strict octilinearity and no self-intersection among non-adjacent segments.
        for w in verts.windows(2) {
            if !is_octilinear(w[0], w[1]) {
                return Err(ExpandError::SelfIntersection);
            }
        }
        if has_self_intersection(&verts) {
            return Err(ExpandError::SelfIntersection);
        }
        return Ok(verts);
    }
}

fn has_self_intersection(verts: &[Point]) -> bool {
    let m = verts.len().saturating_sub(1);
    for i in 0..m {
        let si = Segment::new(verts[i], verts[i + 1]);
        for j in (i + 2)..m {
            let sj = Segment::new(verts[j], verts[j + 1]);
            if segments_intersect(si, sj).is_some() {
                return true;
            }
        }
    }
    false
}

fn legs_cross(pts_p: &[Point], pts_n: &[Point]) -> bool {
    for wp in pts_p.windows(2) {
        let sp = Segment::new(wp[0], wp[1]);
        for wn in pts_n.windows(2) {
            let sn = Segment::new(wn[0], wn[1]);
            if segments_intersect(sp, sn).is_some() {
                return true;
            }
        }
    }
    false
}

/// Retreat a polyline's end back along its final segment by `flare_step` in octilinear step
/// units, returning `Err(SelfIntersection)` if the final segment is too short.
fn trim_polyline_end(pts: &mut Vec<Point>, dir: Dir8, flare_step: i64) -> Result<(), ExpandError> {
    if flare_step <= 0 {
        return Ok(());
    }
    let last = *pts.last().ok_or(ExpandError::SelfIntersection)?;
    let prev = pts[pts.len() - 2];
    let (ux, uy) = dir.unit_step();
    let new_end = Point::nm(last.x.0 - ux * flare_step, last.y.0 - uy * flare_step);
    let dot = forward_dot(prev, new_end, dir);
    if dot < 0 {
        return Err(ExpandError::SelfIntersection);
    }
    if dot == 0 {
        // Exact coincidence with `prev` -> drop the zero-length stub.
        pts.pop();
    } else {
        *pts.last_mut().unwrap() = new_end;
    }
    Ok(())
}

/// Advance a polyline's start forward along its initial segment by `flare_step` in step units.
fn trim_polyline_start(
    pts: &mut Vec<Point>,
    dir: Dir8,
    flare_step: i64,
) -> Result<(), ExpandError> {
    if flare_step <= 0 {
        return Ok(());
    }
    let first = pts[0];
    let next = pts[1];
    let (ux, uy) = dir.unit_step();
    let new_start = Point::nm(first.x.0 + ux * flare_step, first.y.0 + uy * flare_step);
    let dot = forward_dot(new_start, next, dir);
    if dot < 0 {
        return Err(ExpandError::SelfIntersection);
    }
    if dot == 0 {
        pts.remove(0);
    } else {
        pts[0] = new_start;
    }
    Ok(())
}

/// Connect `a` to `b` via 1 or 2 strictly octilinear segments (used when a via transition changes
/// travel heading across layers).
fn octilinear_bridge(a: Point, b: Point) -> Vec<Point> {
    if a == b {
        return vec![a];
    }
    if is_octilinear(a, b) {
        return vec![a, b];
    }
    let dx = b.x.0 - a.x.0;
    let dy = b.y.0 - a.y.0;
    let adx = dx.unsigned_abs();
    let ady = dy.unsigned_abs();
    let diag = adx.min(ady) as i64;
    let mid = Point::nm(a.x.0 + dx.signum() * diag, a.y.0 + dy.signum() * diag);
    vec![a, mid, b]
}

/// Advance `run`'s start forward along `d_out` past `via_pos` so the octilinear bridge from
/// `via_pos` into `run` moves strictly forward without a 180° self-overlapping foldback.
fn attach_forward_via_bridge(
    via_pos: Point,
    run: &mut Vec<Point>,
    d_out: Dir8,
) -> Result<(), ExpandError> {
    let start = run[0];
    let (ux, uy) = d_out.unit_step();
    let dx = via_pos.x.0 - start.x.0;
    let dy = via_pos.y.0 - start.y.0;
    let fwd = dx * ux + dy * uy;
    let perp = (dy * ux - dx * uy).abs();
    let raw = (fwd + perp).max(0);
    let step = if d_out.is_diagonal() {
        crate::units::ceil_half_i64(raw)
    } else {
        raw
    };
    trim_polyline_start(run, d_out, step)?;
    let mut bridged = octilinear_bridge(via_pos, run[0]);
    bridged.extend_from_slice(&run[1..]);
    *run = bridged;
    Ok(())
}

fn emit_leg_tracks(
    runs: &[(LayerId, Vec<Point>)],
    net: crate::ids::NetId,
    width: crate::units::Nm,
) -> Result<Vec<Track>, ExpandError> {
    let mut tracks = Vec::new();
    for (layer, pts) in runs {
        for w in pts.windows(2) {
            if w[0] == w[1] {
                continue;
            }
            if !is_octilinear(w[0], w[1]) {
                return Err(ExpandError::SelfIntersection);
            }
            tracks.push(Track {
                net,
                layer: *layer,
                start: w[0],
                end: w[1],
                width,
            });
        }
    }
    Ok(tracks)
}

/// Expand a multi-run octilinear centerline path into exact integer octilinear dual-track
/// geometry and symmetric **Matched Via Pairs** (ADR 0026).
///
/// - Splits half-offset `h_p = (w + g) / 2`, `h_n = (w + g) - h_p`, and even diagonal intercepts
///   `(h_diag_p, h_diag_n)` so every emitted segment satisfies `is_octilinear == true` and
///   `|gap - g| <= 1 nm`.
/// - Merges collinear steps, simplifies redundant sub-$2h\tan(22.5^\circ)$ zig-zags, trims
///   remaining collapsed inner corners, and returns `Err(ExpandError::SelfIntersection)` only on
///   unrecoverable hairpins or crossing legs.
/// - At each layer transition between consecutive runs, emits a perpendicular **Matched Via Pair**
///   at `corridor.via_pitch` with symmetric $\pm 45^\circ$ flare/taper stubs (`0` added
///   **Intra-Pair Skew**).
/// - When `via_span` is `Some((start_layer, end_layer))`, emitted vias use that span (e.g., board
///   top-to-bottom **Through-Vias**); when `None`, each via spans `(run_a.layer, run_b.layer)`.
pub fn expand_centerline_to_pair(
    runs: &[CenterlineRun],
    dp: &DiffPair,
    corridor: &DiffPairCorridor,
    polarity: PairPolarity,
    via_span: Option<(LayerId, LayerId)>,
) -> Result<ExpandedDiffPair, ExpandError> {
    if runs.is_empty() {
        return Err(ExpandError::EmptyCenterline);
    }

    let pitch = corridor.pitch.0;
    let h_p = pitch / 2;
    let h_n = pitch - h_p;
    let (h_diag_p, h_diag_n) = diagonal_offsets(h_p, h_n);

    let (side_p, side_n) = match polarity {
        PairPolarity::PosLeft => (1_i64, -1_i64),
        PairPolarity::PosRight => (-1_i64, 1_i64),
    };

    // Clean and validate every run up front.
    let mut cleaned_runs: Vec<(LayerId, Vec<Point>)> = Vec::with_capacity(runs.len());
    for run in runs {
        let cleaned = clean_centerline_points(&run.points, h_p.max(h_n))?;
        cleaned_runs.push((run.layer, cleaned));
    }

    // Verify continuity across via transitions.
    for w in cleaned_runs.windows(2) {
        let from_end = *w[0].1.last().unwrap();
        let to_start = w[1].1[0];
        if from_end != to_start {
            return Err(ExpandError::DisconnectedViaTransition { from_end, to_start });
        }
    }

    // Expand each single-layer run into P and N polylines.
    let mut leg_p_runs: Vec<(LayerId, Vec<Point>)> = Vec::with_capacity(cleaned_runs.len());
    let mut leg_n_runs: Vec<(LayerId, Vec<Point>)> = Vec::with_capacity(cleaned_runs.len());
    for (layer, center) in &cleaned_runs {
        let pts_p = offset_single_leg(center, side_p, h_p, h_diag_p)?;
        let pts_n = offset_single_leg(center, side_n, h_n, h_diag_n)?;
        if legs_cross(&pts_p, &pts_n) {
            return Err(ExpandError::SelfIntersection);
        }
        leg_p_runs.push((*layer, pts_p));
        leg_n_runs.push((*layer, pts_n));
    }

    // Synthesize Matched Via Pairs at layer transitions with symmetric ±45° flare/taper stubs.
    let hv_p = corridor.via_pitch.0 / 2;
    let hv_n = corridor.via_pitch.0 - hv_p;
    let (hv_diag_p, hv_diag_n) = diagonal_via_offsets(h_diag_p, h_diag_n, corridor.via_pitch.0);

    let mut vias_p: Vec<Via> = Vec::with_capacity(cleaned_runs.len().saturating_sub(1));
    let mut vias_n: Vec<Via> = Vec::with_capacity(cleaned_runs.len().saturating_sub(1));

    for i in 0..(cleaned_runs.len().saturating_sub(1)) {
        let next = i + 1;
        let c_pt = *cleaned_runs[i].1.last().unwrap();
        let c_prev = cleaned_runs[i].1[cleaned_runs[i].1.len() - 2];
        let c_next = cleaned_runs[next].1[1];
        let d_in = Dir8::from_points(c_prev, c_pt).ok_or(ExpandError::SelfIntersection)?;
        let d_out = Dir8::from_points(c_pt, c_next).ok_or(ExpandError::SelfIntersection)?;

        let via_p_pos = OctLine::offset_point(c_pt, d_in, side_p, hv_p, hv_diag_p);
        let via_n_pos = OctLine::offset_point(c_pt, d_in, side_n, hv_n, hv_diag_n);

        // Compute exact symmetric flare step along d_in.
        // Orthogonal d_in: flare moves along d_in by Δ_p = (hv_p - h_p), Δ_n = (hv_n - h_n).
        // Diagonal d_in: flare moves along d_in by Δ = (hv_diag - h_diag) / 2 in (x, y) steps,
        // and the flare segment itself is strictly horizontal or vertical!
        let (flare_p, flare_n) = if d_in.is_diagonal() {
            ((hv_diag_p - h_diag_p) / 2, (hv_diag_n - h_diag_n) / 2)
        } else {
            (hv_p - h_p, hv_n - h_n)
        };

        // Trim outgoing ends of run `i` and attach flare stubs to `(via_p_pos, via_n_pos)`.
        trim_polyline_end(&mut leg_p_runs[i].1, d_in, flare_p)?;
        trim_polyline_end(&mut leg_n_runs[i].1, d_in, flare_n)?;
        if *leg_p_runs[i].1.last().unwrap() != via_p_pos {
            leg_p_runs[i].1.push(via_p_pos);
        }
        if *leg_n_runs[i].1.last().unwrap() != via_n_pos {
            leg_n_runs[i].1.push(via_n_pos);
        }

        // Attach symmetric taper stubs from `(via_p_pos, via_n_pos)` into run `next`.
        if d_out == d_in {
            trim_polyline_start(&mut leg_p_runs[next].1, d_out, flare_p)?;
            trim_polyline_start(&mut leg_n_runs[next].1, d_out, flare_n)?;
            if leg_p_runs[next].1[0] != via_p_pos {
                leg_p_runs[next].1.insert(0, via_p_pos);
            }
            if leg_n_runs[next].1[0] != via_n_pos {
                leg_n_runs[next].1.insert(0, via_n_pos);
            }
        } else {
            // A 180° heading reversal across a via swaps P/N polarity and shorts the legs.
            if d_in.turn_steps(d_out) == 4 {
                return Err(ExpandError::SelfIntersection);
            }
            attach_forward_via_bridge(via_p_pos, &mut leg_p_runs[next].1, d_out)?;
            attach_forward_via_bridge(via_n_pos, &mut leg_n_runs[next].1, d_out)?;
            if legs_cross(&leg_p_runs[next].1, &leg_n_runs[next].1) {
                return Err(ExpandError::SelfIntersection);
            }
        }

        let (start_layer, end_layer) =
            via_span.unwrap_or((cleaned_runs[i].0, cleaned_runs[next].0));
        vias_p.push(Via::standard(
            dp.pos,
            via_p_pos,
            corridor.via_diameter,
            corridor.via_drill,
            start_layer,
            end_layer,
        ));
        vias_n.push(Via::standard(
            dp.neg,
            via_n_pos,
            corridor.via_diameter,
            corridor.via_drill,
            start_layer,
            end_layer,
        ));
    }

    // Emit Track segments for P and N, checking octilinearity on every emitted segment.
    let tracks_p = emit_leg_tracks(&leg_p_runs, dp.pos, corridor.trace_width)?;
    let tracks_n = emit_leg_tracks(&leg_n_runs, dp.neg, corridor.trace_width)?;

    Ok(ExpandedDiffPair {
        tracks_p,
        tracks_n,
        vias_p,
        vias_n,
    })
}
