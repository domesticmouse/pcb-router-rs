use crate::sexpr::{SExpr, children_in, find_child_in};

use super::elements::{RawPad, RawTrack, RawVia};

pub(super) fn parse_xy(expr: Option<&[SExpr<'_>]>) -> Option<(f64, f64)> {
    let list = expr?;
    let x = list.get(1)?.as_f64()?;
    let y = list.get(2)?.as_f64()?;
    Some((x, y))
}

pub(super) fn parse_at_opt_rot(expr: Option<&[SExpr<'_>]>) -> Option<(f64, f64, f64)> {
    let list = expr?;
    let x = list.get(1)?.as_f64()?;
    let y = list.get(2)?.as_f64()?;
    let rot = list.get(3).and_then(SExpr::as_f64).unwrap_or(0.0);
    Some((x, y, rot))
}

/// Transform a footprint-local point `(lx, ly)` into KiCad board coordinates (+Y down,
/// `frot_deg` CCW on screen).
pub(super) fn transform_fp_point(fx: f64, fy: f64, frot_deg: f64, lx: f64, ly: f64) -> (f64, f64) {
    if frot_deg.abs() < 1e-9 {
        return (fx + lx, fy + ly);
    }
    let rad = frot_deg.to_radians();
    let c = rad.cos();
    let s = rad.sin();
    (fx + lx * c + ly * s, fy - lx * s + ly * c)
}

type PtMm = (f64, f64);
type SegMm = (PtMm, PtMm);

pub(super) const DEFAULT_ARC_TOL_MM: f64 = 0.001;
pub(super) const MIN_ARC_TOL_MM: f64 = 0.0001;
pub(super) const MAX_ARC_STEPS: usize = 1024;
const MIN_ARC_STEPS: usize = 4;
const MIN_CIRCLE_STEPS: usize = 16;

/// Sanitize a caller-provided arc sagitta tolerance in millimeters.
///
/// Non-finite or non-positive values fall back to [`DEFAULT_ARC_TOL_MM`] (`0.001 mm`),
/// and finite positive values are clamped to at least [`MIN_ARC_TOL_MM`] (`0.0001 mm`).
pub(super) fn sanitize_arc_tol_mm(tol_mm: f64) -> f64 {
    if !tol_mm.is_finite() || tol_mm <= 0.0 {
        DEFAULT_ARC_TOL_MM
    } else {
        tol_mm.max(MIN_ARC_TOL_MM)
    }
}

/// Compute tessellation step count using the cancellation-free half-angle sagitta formula
/// `max_step_ang = 4 * asin(sqrt(min(tol / (2 * r), 1)))`, bounded by `[min_steps, MAX_ARC_STEPS]`.
///
/// Returns `(steps, cap_hit)` where `cap_hit` is `true` iff the exact tolerance required
/// strictly more than [`MAX_ARC_STEPS`] steps.
fn arc_step_count(sweep_rad: f64, radius: f64, tol_mm: f64, min_steps: usize) -> (usize, bool) {
    let tol = sanitize_arc_tol_mm(tol_mm);
    let max_step_ang = 4.0 * (tol / (2.0 * radius)).min(1.0).sqrt().asin();
    let raw_steps = (sweep_rad.abs() / max_step_ang).ceil();
    if raw_steps > MAX_ARC_STEPS as f64 {
        (MAX_ARC_STEPS, true)
    } else {
        ((raw_steps as usize).max(min_steps), false)
    }
}

pub(super) fn collect_graphic_edge_cuts(
    root: &SExpr<'_>,
    prefix: &str,
    fp_pose: Option<(f64, f64, f64)>,
    arc_tol: f64,
    closed_loops: &mut Vec<Vec<PtMm>>,
    open_segs: &mut Vec<SegMm>,
    arc_cap_hits: &mut usize,
) {
    if let Some(items) = root.as_list() {
        collect_graphic_edge_cuts_slice(
            items,
            prefix,
            fp_pose,
            arc_tol,
            closed_loops,
            open_segs,
            arc_cap_hits,
        );
    }
}

pub(super) fn collect_graphic_edge_cuts_slice(
    items: &[SExpr<'_>],
    prefix: &str,
    fp_pose: Option<(f64, f64, f64)>,
    arc_tol: f64,
    closed_loops: &mut Vec<Vec<PtMm>>,
    open_segs: &mut Vec<SegMm>,
    arc_cap_hits: &mut usize,
) {
    let xform = |pt: (f64, f64)| -> (f64, f64) {
        if let Some((fx, fy, frot)) = fp_pose {
            transform_fp_point(fx, fy, frot, pt.0, pt.1)
        } else {
            pt
        }
    };

    let is_edge_cuts = |node: &[SExpr<'_>]| -> bool {
        find_child_in(node, "layer").and_then(|l| l.get(1)?.as_atom()) == Some("Edge.Cuts")
    };

    let line_tag = format!("{prefix}line");
    for line in children_in(items, &line_tag) {
        if !is_edge_cuts(line) {
            continue;
        }
        if let (Some(a), Some(b)) = (
            parse_xy(find_child_in(line, "start")),
            parse_xy(find_child_in(line, "end")),
        ) {
            open_segs.push((xform(a), xform(b)));
        }
    }

    let arc_tag = format!("{prefix}arc");
    for arc in children_in(items, &arc_tag) {
        if !is_edge_cuts(arc) {
            continue;
        }
        if let (Some(a), Some(m), Some(b)) = (
            parse_xy(find_child_in(arc, "start")),
            parse_xy(find_child_in(arc, "mid")),
            parse_xy(find_child_in(arc, "end")),
        ) {
            let (pts, cap_hit) = tessellate_arc_mm_checked(xform(a), xform(m), xform(b), arc_tol);
            if cap_hit {
                *arc_cap_hits += 1;
            }
            for w in pts.windows(2) {
                open_segs.push((w[0], w[1]));
            }
        }
    }

    let rect_tag = format!("{prefix}rect");
    for rect in children_in(items, &rect_tag) {
        if !is_edge_cuts(rect) {
            continue;
        }
        if let (Some((x1, y1)), Some((x2, y2))) = (
            parse_xy(find_child_in(rect, "start")),
            parse_xy(find_child_in(rect, "end")),
        ) {
            closed_loops.push(vec![
                xform((x1, y1)),
                xform((x2, y1)),
                xform((x2, y2)),
                xform((x1, y2)),
            ]);
        }
    }

    let circle_tag = format!("{prefix}circle");
    for circ in children_in(items, &circle_tag) {
        if !is_edge_cuts(circ) {
            continue;
        }
        if let (Some(c), Some(e)) = (
            parse_xy(find_child_in(circ, "center")),
            parse_xy(find_child_in(circ, "end")),
        ) {
            let tc = xform(c);
            let te = xform(e);
            let r = (te.0 - tc.0).hypot(te.1 - tc.1);
            if r.is_finite() && r > 1e-4 {
                let (steps, cap_hit) =
                    arc_step_count(std::f64::consts::TAU, r, arc_tol, MIN_CIRCLE_STEPS);
                if cap_hit {
                    *arc_cap_hits += 1;
                }
                let mut loop_pts = Vec::with_capacity(steps);
                for i in 0..steps {
                    let ang = (i as f64 / steps as f64) * std::f64::consts::TAU;
                    loop_pts.push((tc.0 + r * ang.cos(), tc.1 + r * ang.sin()));
                }
                closed_loops.push(loop_pts);
            }
        }
    }

    let poly_tag = format!("{prefix}poly");
    for poly in children_in(items, &poly_tag) {
        if !is_edge_cuts(poly) {
            continue;
        }
        if let Some(pts_expr) = find_child_in(poly, "pts") {
            let pts: Vec<(f64, f64)> = parse_pts_mm(pts_expr, arc_tol, arc_cap_hits)
                .into_iter()
                .map(xform)
                .collect();
            if pts.len() >= 3 {
                closed_loops.push(pts);
            }
        }
    }
}

/// Parse a KiCad `(pts (xy x y) ... (arc (start ...) (mid ...) (end ...)) ...)` list.
pub(super) fn parse_pts_mm(
    pts_expr: &[SExpr<'_>],
    arc_tol: f64,
    arc_cap_hits: &mut usize,
) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for item in pts_expr.iter().skip(1) {
        match item.tag() {
            Some("xy") => {
                if let Some(pt) = parse_xy(item.as_list()) {
                    push_dedup_mm(&mut out, pt);
                }
            }
            Some("arc") => {
                if let Some(arc_list) = item.as_list()
                    && let (Some(a), Some(m), Some(b)) = (
                        parse_xy(find_child_in(arc_list, "start")),
                        parse_xy(find_child_in(arc_list, "mid")),
                        parse_xy(find_child_in(arc_list, "end")),
                    )
                {
                    let (arc_pts, cap_hit) = tessellate_arc_mm_checked(a, m, b, arc_tol);
                    if cap_hit {
                        *arc_cap_hits += 1;
                    }
                    for pt in arc_pts {
                        push_dedup_mm(&mut out, pt);
                    }
                }
            }
            _ => {}
        }
    }
    out
}

fn push_dedup_mm(pts: &mut Vec<(f64, f64)>, pt: (f64, f64)) {
    if let Some(&last) = pts.last()
        && (last.0 - pt.0).hypot(last.1 - pt.1) < 1e-5
    {
        return;
    }
    pts.push(pt);
}

/// Tessellate a 3-point circular arc `(start, mid, end)` into a polyline with sagitta
/// error at most `tol_mm` (sanitized to `0.001 mm` when non-finite or `<= 0.0`, and
/// clamped to `>= 0.0001 mm`), capped at `1024` segments.
pub fn tessellate_arc_mm(
    start: (f64, f64),
    mid: (f64, f64),
    end: (f64, f64),
    tol_mm: f64,
) -> Vec<(f64, f64)> {
    tessellate_arc_mm_checked(start, mid, end, tol_mm).0
}

/// Tessellate a 3-point circular arc in a `start`-centered local frame to eliminate
/// absolute-coordinate `x² + y²` cancellation, returning `(points, cap_hit)`.
pub(super) fn tessellate_arc_mm_checked(
    start: (f64, f64),
    mid: (f64, f64),
    end: (f64, f64),
    tol_mm: f64,
) -> (Vec<(f64, f64)>, bool) {
    let (x1, y1) = start;
    let (xm, ym) = mid;
    let (x2, y2) = end;

    let ax = xm - x1;
    let ay = ym - y1;
    let bx = x2 - x1;
    let by = y2 - y1;

    let d = 2.0 * (ax * by - ay * bx);
    if !d.is_finite() || d.abs() < 1e-10 {
        return (vec![start, mid, end], false);
    }

    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let ux = (by * a2 - ay * b2) / d;
    let uy = (ax * b2 - bx * a2) / d;
    let r = ux.hypot(uy);
    if !r.is_finite() || r > 1e5 {
        return (vec![start, mid, end], false);
    }
    let cx = x1 + ux;
    let cy = y1 + uy;

    let tau = std::f64::consts::TAU;
    let a_start = (-uy).atan2(-ux);
    let a_mid = (ay - uy).atan2(ax - ux);
    let a_end = (by - uy).atan2(bx - ux);

    let dm = (a_mid - a_start).rem_euclid(tau);
    let de = (a_end - a_start).rem_euclid(tau);
    let sweep = if dm < de { de } else { -(tau - de) };

    let (steps, cap_hit) = arc_step_count(sweep, r, tol_mm, MIN_ARC_STEPS);

    let mut pts = Vec::with_capacity(steps + 1);
    pts.push(start);
    for i in 1..steps {
        let ang = a_start + sweep * (i as f64 / steps as f64);
        pts.push((cx + r * ang.cos(), cy + r * ang.sin()));
    }
    pts.push(end);
    (pts, cap_hit)
}

/// Chain open `Edge.Cuts` segments into closed polygon loops by endpoint proximity.
pub(super) fn chain_open_segments_mm(segs: &[SegMm], tol_mm: f64) -> Vec<Vec<PtMm>> {
    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();

    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut chain = vec![segs[i].0, segs[i].1];

        loop {
            let head = chain[0];
            let tail = *chain.last().unwrap();
            if chain.len() >= 4 && (head.0 - tail.0).hypot(head.1 - tail.1) <= tol_mm {
                chain.pop();
                loops.push(chain);
                break;
            }

            // Find closest unused segment endpoint to `tail`.
            let mut best: Option<(usize, bool, f64)> = None;
            for (j, &(a, b)) in segs.iter().enumerate() {
                if used[j] {
                    continue;
                }
                let da = (tail.0 - a.0).hypot(tail.1 - a.1);
                if da <= tol_mm && best.is_none_or(|(_, _, bd)| da < bd) {
                    best = Some((j, false, da));
                }
                let db = (tail.0 - b.0).hypot(tail.1 - b.1);
                if db <= tol_mm && best.is_none_or(|(_, _, bd)| db < bd) {
                    best = Some((j, true, db));
                }
            }

            if let Some((j, rev, _)) = best {
                used[j] = true;
                let next_pt = if rev { segs[j].0 } else { segs[j].1 };
                push_dedup_mm(&mut chain, next_pt);
            } else {
                // Close open chain if it ended near head anyway.
                if chain.len() >= 3 && (head.0 - tail.0).hypot(head.1 - tail.1) <= tol_mm * 4.0 {
                    loops.push(chain);
                }
                break;
            }
        }
    }

    loops
}

pub(super) fn compute_edge_bounds_mm(loops: &[Vec<(f64, f64)>]) -> Option<(f64, f64, f64, f64)> {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut any = false;
    for l in loops {
        for &(x, y) in l {
            any = true;
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
    }
    any.then_some((min_x, min_y, max_x, max_y))
}

pub(super) fn compute_fallback_bounds_mm(
    pads: &[RawPad],
    tracks: &[RawTrack],
    vias: &[RawVia],
) -> (f64, f64, f64, f64) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    let mut include = |(x, y): (f64, f64)| {
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
    };

    for p in pads {
        include(p.pos);
    }
    for t in tracks {
        include(t.start);
        include(t.end);
    }
    for v in vias {
        include(v.pos);
    }

    if !min_x.is_finite() {
        return (0.0, 0.0, 20.0, 20.0);
    }
    (min_x - 2.0, min_y - 2.0, max_x + 2.0, max_y + 2.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transform_fp_point_dedup_and_arc_tessellation() {
        // Zero rotation fast path.
        let p0 = transform_fp_point(10.0, 20.0, 0.0, 3.0, 4.0);
        assert!((p0.0 - 13.0).abs() < 1e-9 && (p0.1 - 24.0).abs() < 1e-9);

        // 30-degree rotation exercises both cos and sin terms with distinct signs.
        let p30 = transform_fp_point(10.0, 20.0, 30.0, 4.0, 2.0);
        let rad = 30.0_f64.to_radians();
        let ex = 10.0 + 4.0 * rad.cos() + 2.0 * rad.sin();
        let ey = 20.0 - 4.0 * rad.sin() + 2.0 * rad.cos();
        assert!((p30.0 - ex).abs() < 1e-9);
        assert!((p30.1 - ey).abs() < 1e-9);

        // push_dedup_mm drops near-duplicates (< 1e-5) and keeps distinct points.
        let mut pts = Vec::new();
        push_dedup_mm(&mut pts, (1.0, 2.0));
        push_dedup_mm(&mut pts, (1.0 + 1e-6, 2.0));
        push_dedup_mm(&mut pts, (1.01, 2.0));
        assert_eq!(pts.len(), 2);

        // Collinear arc returns 3-point polyline directly.
        let col = tessellate_arc_mm((0.0, 0.0), (5.0, 0.0), (10.0, 0.0), 0.05);
        assert_eq!(col, vec![(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)]);

        // Quarter-circle arc (both CCW and CW) stays on radius 10.0 within tol_mm.
        let r = 10.0_f64;
        let mid_ccw = (
            r * std::f64::consts::FRAC_PI_4.cos(),
            r * std::f64::consts::FRAC_PI_4.sin(),
        );
        let arc_ccw = tessellate_arc_mm((r, 0.0), mid_ccw, (0.0, r), 0.02);
        assert!(arc_ccw.len() >= 5);
        for &(x, y) in &arc_ccw {
            assert!((x.hypot(y) - r).abs() < 1e-6);
        }
        let arc_cw = tessellate_arc_mm((0.0, r), mid_ccw, (r, 0.0), 0.02);
        assert_eq!(arc_cw.len(), arc_ccw.len());
    }

    #[test]
    fn large_coordinate_small_angle_arc_avoids_origin_cancellation() {
        // Synthetic small-angle arcs far from origin (where absolute x^2 + y^2 cancellation
        // previously caused ~25-33 nm center/radius errors).
        for &(cx, cy, r, sweep_deg) in &[
            (1000.0_f64, 1000.0_f64, 0.05_f64, 1.0_f64),
            (500.0_f64, 500.0_f64, 5.0_f64, 0.05_f64),
            (200.0_f64, 150.0_f64, 0.2_f64, 0.15_f64),
        ] {
            let a0 = 0.3_f64;
            let sweep = sweep_deg.to_radians();
            let pt = |a: f64| (cx + r * a.cos(), cy + r * a.sin());
            let start = pt(a0);
            let mid = pt(a0 + 0.5 * sweep);
            let end = pt(a0 + sweep);

            let (pts, cap_hit) = tessellate_arc_mm_checked(start, mid, end, 0.001);
            assert!(!cap_hit);
            assert_eq!(pts.len(), MIN_ARC_STEPS + 1);
            for &(x, y) in &pts {
                let radial_err = ((x - cx).hypot(y - cy) - r).abs();
                assert!(
                    radial_err < 1e-11,
                    "radial error {radial_err:.3e} mm at ({cx}, {cy}), r={r}, sweep={sweep_deg}deg"
                );
            }
        }
    }

    #[test]
    fn radius_50mm_arcs_and_circle_meet_0_001mm_sagitta_tolerance() {
        let r = 50.0_f64;
        let tol = 0.001_f64;

        // 90-deg and 180-deg arcs of radius 50 mm must stay within 0.001 mm chord sagitta.
        for &(sweep_rad, expected_steps) in &[
            (std::f64::consts::FRAC_PI_2, 125usize),
            (std::f64::consts::PI, 249usize),
        ] {
            let start = (r, 0.0);
            let mid = (r * (0.5 * sweep_rad).cos(), r * (0.5 * sweep_rad).sin());
            let end = (r * sweep_rad.cos(), r * sweep_rad.sin());
            let (pts, cap_hit) = tessellate_arc_mm_checked(start, mid, end, tol);
            assert!(!cap_hit);
            assert_eq!(pts.len(), expected_steps + 1);
            for pair in pts.windows(2) {
                let mx = 0.5 * (pair[0].0 + pair[1].0);
                let my = 0.5 * (pair[0].1 + pair[1].1);
                let sagitta = r - mx.hypot(my);
                assert!(
                    sagitta <= tol,
                    "arc chord sagitta {sagitta} exceeds {tol} mm"
                );
            }
        }

        // Full 360-deg circle of radius 50 mm takes 497 steps (<= 1024) and meets 0.001 mm sagitta.
        let (circle_steps, circle_cap_hit) =
            arc_step_count(std::f64::consts::TAU, r, tol, MIN_CIRCLE_STEPS);
        assert!(!circle_cap_hit);
        assert_eq!(circle_steps, 497);
        let circle_sagitta = r * (1.0 - (std::f64::consts::PI / circle_steps as f64).cos());
        assert!(
            circle_sagitta <= tol,
            "circle sagitta {circle_sagitta} exceeds {tol} mm"
        );
    }

    #[test]
    fn sanitize_arc_tol_and_step_cap_guards() {
        assert_eq!(sanitize_arc_tol_mm(f64::NAN), DEFAULT_ARC_TOL_MM);
        assert_eq!(sanitize_arc_tol_mm(f64::INFINITY), DEFAULT_ARC_TOL_MM);
        assert_eq!(sanitize_arc_tol_mm(f64::NEG_INFINITY), DEFAULT_ARC_TOL_MM);
        assert_eq!(sanitize_arc_tol_mm(-0.01), DEFAULT_ARC_TOL_MM);
        assert_eq!(sanitize_arc_tol_mm(0.0), DEFAULT_ARC_TOL_MM);
        assert_eq!(sanitize_arc_tol_mm(1e-9), MIN_ARC_TOL_MM);
        assert_eq!(sanitize_arc_tol_mm(MIN_ARC_TOL_MM), MIN_ARC_TOL_MM);
        assert_eq!(sanitize_arc_tol_mm(0.02), 0.02);

        // Non-finite coordinates fall back cleanly to the 3-point polyline without cap hit.
        let (nan_pts, nan_cap) =
            tessellate_arc_mm_checked((f64::NAN, 0.0), (1.0, 1.0), (2.0, 0.0), 0.001);
        assert!(!nan_cap);
        assert_eq!(nan_pts.len(), 3);

        // Overflowing determinant (`!d.is_finite()`) falls back cleanly without panicking.
        let (ovf_pts, ovf_cap) =
            tessellate_arc_mm_checked((0.0, 0.0), (1e200, 0.0), (0.0, 1e200), 0.001);
        assert!(!ovf_cap);
        assert_eq!(ovf_pts.len(), 3);

        // Tiny finite determinant (`|d| = 5e-11 < 1e-10`) with finite radius (~0.04 mm) falls back.
        let (tiny_d_pts, tiny_d_cap) =
            tessellate_arc_mm_checked((0.0, 0.0), (1e-4, 0.0), (2e-4, 2.5e-7), 0.001);
        assert!(!tiny_d_cap);
        assert_eq!(tiny_d_pts.len(), 3);

        // Exact boundary `|d| == 1e-10` with valid radius (~4.5e-3 mm) tessellates instead of falling back.
        let ax = 1.0_f64 / 16384.0;
        let (exact_d_pts, exact_d_cap) =
            tessellate_arc_mm_checked((0.0, 0.0), (ax, 0.0), (2.0 * ax, 8.192e-7), 0.001);
        assert!(!exact_d_cap);
        assert!(exact_d_pts.len() > MIN_ARC_STEPS);

        // Radius upper bound: exact r == 1e5 tessellates (hitting cap), r == 1e5 + 1 falls back.
        let (r_exact_pts, r_exact_cap) =
            tessellate_arc_mm_checked((1e5, 0.0), (0.0, 1e5), (-1e5, 0.0), 0.001);
        assert!(r_exact_cap);
        assert_eq!(r_exact_pts.len(), MAX_ARC_STEPS + 1);
        let (r_over_pts, r_over_cap) =
            tessellate_arc_mm_checked((100_001.0, 0.0), (0.0, 100_001.0), (-100_001.0, 0.0), 0.001);
        assert!(!r_over_cap);
        assert_eq!(r_over_pts.len(), 3);

        // Finite determinant (`d == 2.0`) whose circumcenter overflows to `NaN` falls back cleanly.
        let (nan_r_pts, nan_r_cap) =
            tessellate_arc_mm_checked((0.0, 0.0), (1e150, 0.0), (2e150, 1e-150), 0.001);
        assert!(!nan_r_cap);
        assert_eq!(nan_r_pts.len(), 3);

        // Edge.Cuts circle radius boundary: Y-offset circle measures exact dy radius and r == 1e-4 is skipped.
        let circ_tree = crate::sexpr::parse_sexpr(
            r#"(kicad_pcb
              (gr_circle (center 10 20) (end 10 25) (layer "Edge.Cuts"))
              (gr_circle (center 0 0) (end 0 0.0001) (layer "Edge.Cuts"))
            )"#,
        )
        .unwrap();
        let mut closed_loops = Vec::new();
        let mut open_segs = Vec::new();
        let mut cap_hits = 0usize;
        collect_graphic_edge_cuts(
            &circ_tree,
            "gr_",
            None,
            DEFAULT_ARC_TOL_MM,
            &mut closed_loops,
            &mut open_segs,
            &mut cap_hits,
        );
        assert_eq!(cap_hits, 0);
        assert_eq!(closed_loops.len(), 1, "r == 1e-4 circle must be skipped");
        for &(x, y) in &closed_loops[0] {
            assert!(((x - 10.0).hypot(y - 20.0) - 5.0).abs() < 1e-9);
        }

        // Boundary check: exact 1024 steps does NOT report cap_hit, 1025 DOES.
        // At tol = 0.001 and sweep = TAU, 1024 steps holds up to r = 0.001 / (1 - cos(PI/1024)) ~= 212.486 mm.
        let (steps_below, cap_below) =
            arc_step_count(std::f64::consts::TAU, 212.0, 0.001, MIN_CIRCLE_STEPS);
        assert_eq!(steps_below, 1023);
        assert!(!cap_below);
        let (steps_exact, cap_exact) =
            arc_step_count(std::f64::consts::TAU, 212.48, 0.001, MIN_CIRCLE_STEPS);
        assert_eq!(steps_exact, MAX_ARC_STEPS);
        assert!(!cap_exact);
        let (steps_over, cap_over) =
            arc_step_count(std::f64::consts::TAU, 250.0, 0.001, MIN_CIRCLE_STEPS);
        assert_eq!(steps_over, MAX_ARC_STEPS);
        assert!(cap_over);

        // Public tessellate_arc_mm sanitizes invalid tol_mm identically to default 0.001 mm.
        let r = 10.0_f64;
        let mid = (
            r * std::f64::consts::FRAC_PI_4.cos(),
            r * std::f64::consts::FRAC_PI_4.sin(),
        );
        let default_pts = tessellate_arc_mm((r, 0.0), mid, (0.0, r), DEFAULT_ARC_TOL_MM);
        assert_eq!(
            tessellate_arc_mm((r, 0.0), mid, (0.0, r), f64::NAN).len(),
            default_pts.len()
        );
        assert_eq!(
            tessellate_arc_mm((r, 0.0), mid, (0.0, r), -1.0).len(),
            default_pts.len()
        );
        assert_eq!(
            tessellate_arc_mm((r, 0.0), mid, (0.0, r), 0.0).len(),
            default_pts.len()
        );
        let min_tol_pts = tessellate_arc_mm((r, 0.0), mid, (0.0, r), MIN_ARC_TOL_MM);
        assert_eq!(
            tessellate_arc_mm((r, 0.0), mid, (0.0, r), 1e-9).len(),
            min_tol_pts.len()
        );
        assert!(min_tol_pts.len() > default_pts.len());
    }
}
