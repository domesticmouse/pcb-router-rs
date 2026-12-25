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

pub(super) fn collect_graphic_edge_cuts(
    root: &SExpr<'_>,
    prefix: &str,
    fp_pose: Option<(f64, f64, f64)>,
    arc_tol: f64,
    closed_loops: &mut Vec<Vec<PtMm>>,
    open_segs: &mut Vec<SegMm>,
) {
    if let Some(items) = root.as_list() {
        collect_graphic_edge_cuts_slice(items, prefix, fp_pose, arc_tol, closed_loops, open_segs);
    }
}

pub(super) fn collect_graphic_edge_cuts_slice(
    items: &[SExpr<'_>],
    prefix: &str,
    fp_pose: Option<(f64, f64, f64)>,
    arc_tol: f64,
    closed_loops: &mut Vec<Vec<PtMm>>,
    open_segs: &mut Vec<SegMm>,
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
            let pts = tessellate_arc_mm(xform(a), xform(m), xform(b), arc_tol);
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
            if r > 1e-4 {
                let steps = ((std::f64::consts::PI / (1.0 - (arc_tol / r).min(0.5)).acos()).ceil()
                    as usize)
                    .clamp(16, 72);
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
            let pts: Vec<(f64, f64)> = parse_pts_mm(pts_expr, arc_tol)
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
pub(super) fn parse_pts_mm(pts_expr: &[SExpr<'_>], arc_tol: f64) -> Vec<(f64, f64)> {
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
                    for pt in tessellate_arc_mm(a, m, b, arc_tol) {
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
/// error at most `tol_mm`.
pub fn tessellate_arc_mm(
    start: (f64, f64),
    mid: (f64, f64),
    end: (f64, f64),
    tol_mm: f64,
) -> Vec<(f64, f64)> {
    let (x1, y1) = start;
    let (xm, ym) = mid;
    let (x2, y2) = end;

    let d = 2.0 * (x1 * (ym - y2) + xm * (y2 - y1) + x2 * (y1 - ym));
    if d.abs() < 1e-10 {
        return vec![start, mid, end];
    }

    let s1 = x1 * x1 + y1 * y1;
    let sm = xm * xm + ym * ym;
    let s2 = x2 * x2 + y2 * y2;
    let cx = (s1 * (ym - y2) + sm * (y2 - y1) + s2 * (y1 - ym)) / d;
    let cy = (s1 * (x2 - xm) + sm * (x1 - x2) + s2 * (xm - x1)) / d;
    let r = (x1 - cx).hypot(y1 - cy);
    if !r.is_finite() || r > 1e5 || r < 1e-6 {
        return vec![start, mid, end];
    }

    let tau = std::f64::consts::TAU;
    let a_start = (y1 - cy).atan2(x1 - cx);
    let a_mid = (ym - cy).atan2(xm - cx);
    let a_end = (y2 - cy).atan2(x2 - cx);

    let dm = (a_mid - a_start).rem_euclid(tau);
    let de = (a_end - a_start).rem_euclid(tau);
    let sweep = if dm < de { de } else { -(tau - de) };

    let max_step_ang = if tol_mm < r {
        2.0 * (1.0 - tol_mm / r).clamp(-1.0, 1.0).acos()
    } else {
        std::f64::consts::FRAC_PI_4
    };
    let steps = ((sweep.abs() / max_step_ang.max(1e-3)).ceil() as usize).clamp(4, 64);

    let mut pts = Vec::with_capacity(steps + 1);
    pts.push(start);
    for i in 1..steps {
        let ang = a_start + sweep * (i as f64 / steps as f64);
        pts.push((cx + r * ang.cos(), cy + r * ang.sin()));
    }
    pts.push(end);
    pts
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
}
