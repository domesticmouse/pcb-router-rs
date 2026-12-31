use std::collections::HashMap;

use pcb_core::geom::orient2d;
use pcb_core::{LayerId, Nm, Point, Polygon, Rect};

use crate::sexpr::{SExpr, children_in, find_child_in};

use super::elements::{RawPad, RawTrack, RawVia};

pub(super) enum RawCopperGraphic {
    Segment {
        layer: LayerId,
        start: (f64, f64),
        end: (f64, f64),
        width_mm: f64,
    },
    Polygon {
        layer: LayerId,
        pts: Vec<(f64, f64)>,
    },
}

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

fn parse_graphic_copper_layers(
    node: &[SExpr<'_>],
    layer_map: &HashMap<String, LayerId>,
    all_layers: &[pcb_core::Layer],
) -> Vec<LayerId> {
    let mut out = Vec::new();
    let mut push_layer_token = |name: &str| {
        if name == "*.Cu" {
            for l in all_layers {
                if !out.contains(&l.id) {
                    out.push(l.id);
                }
            }
        } else if name == "F&B.Cu" {
            for outer in ["F.Cu", "B.Cu"] {
                if let Some(&lid) = layer_map.get(outer)
                    && !out.contains(&lid)
                {
                    out.push(lid);
                }
            }
        } else if let Some(&lid) = layer_map.get(name)
            && !out.contains(&lid)
        {
            out.push(lid);
        }
    };
    if let Some(layer_expr) = find_child_in(node, "layer")
        && let Some(name) = layer_expr.get(1).and_then(SExpr::as_atom)
    {
        push_layer_token(name);
        return out;
    }
    if let Some(layers_expr) = find_child_in(node, "layers") {
        for item in layers_expr.iter().skip(1) {
            if let Some(name) = item.as_atom() {
                push_layer_token(name);
            }
        }
    }
    out
}

fn is_text_hidden(node: &[SExpr<'_>]) -> bool {
    // KiCad 6/7 uses bare `hide` atom; KiCad 8-10 uses `(hide yes)`.
    if node
        .iter()
        .skip(1)
        .any(|item| item.as_atom() == Some("hide"))
    {
        return true;
    }
    find_child_in(node, "hide")
        .and_then(|h| h.get(1)?.as_atom())
        .is_some_and(|v| v == "yes")
}

fn parse_graphic_stroke_width_mm(node: &[SExpr<'_>]) -> f64 {
    let raw = find_child_in(node, "stroke")
        .and_then(|s| find_child_in(s, "width"))
        .and_then(|w| w.get(1)?.as_f64())
        .or_else(|| find_child_in(node, "width").and_then(|w| w.get(1)?.as_f64()))
        .unwrap_or(0.0);
    if raw.is_finite() && raw > 0.0 {
        raw
    } else {
        0.0
    }
}

fn parse_graphic_filled(node: &[SExpr<'_>], default_filled: bool) -> bool {
    match find_child_in(node, "fill").and_then(|f| f.get(1)?.as_atom()) {
        Some("yes" | "solid") => true,
        Some("no" | "none") => false,
        _ => default_filled,
    }
}

fn tessellate_cubic_bezier_mm(
    p0: PtMm,
    p1: PtMm,
    p2: PtMm,
    p3: PtMm,
    tol_mm: f64,
    cap_hits: &mut usize,
) -> Vec<PtMm> {
    let tol = sanitize_arc_tol_mm(tol_mm);
    let mut out = Vec::with_capacity(16);
    out.push(p0);
    let mut hit_cap = false;

    fn subdivide(pts: [PtMm; 4], tol: f64, depth: u8, out: &mut Vec<PtMm>, hit_cap: &mut bool) {
        let [p0, p1, p2, p3] = pts;
        if out.len() >= MAX_ARC_STEPS {
            *hit_cap = true;
            return;
        }
        let dx = p3.0 - p0.0;
        let dy = p3.1 - p0.1;
        let chord_sq = dx * dx + dy * dy;
        let flat = if chord_sq < 1e-18 {
            let d1 = (p1.0 - p0.0).hypot(p1.1 - p0.1);
            let d2 = (p2.0 - p0.0).hypot(p2.1 - p0.1);
            d1.max(d2) <= tol
        } else {
            let inv_len = chord_sq.sqrt().recip();
            let d1 = ((p1.0 - p0.0) * dy - (p1.1 - p0.1) * dx).abs() * inv_len;
            let d2 = ((p2.0 - p0.0) * dy - (p2.1 - p0.1) * dx).abs() * inv_len;
            d1.max(d2) <= tol
        };
        if flat || depth >= 10 {
            if !flat {
                *hit_cap = true;
            }
            push_dedup_mm(out, p3);
            return;
        }
        let mid = |a: PtMm, b: PtMm| ((a.0 + b.0) * 0.5, (a.1 + b.1) * 0.5);
        let p01 = mid(p0, p1);
        let p12 = mid(p1, p2);
        let p23 = mid(p2, p3);
        let p012 = mid(p01, p12);
        let p123 = mid(p12, p23);
        let p0123 = mid(p012, p123);
        subdivide([p0, p01, p012, p0123], tol, depth + 1, out, hit_cap);
        subdivide([p0123, p123, p23, p3], tol, depth + 1, out, hit_cap);
    }

    subdivide([p0, p1, p2, p3], tol, 0, &mut out, &mut hit_cap);
    if out.last().copied() != Some(p3) {
        out.push(p3);
    }
    if hit_cap {
        *cap_hits += 1;
    }
    out
}

/// Remove consecutive duplicate points (including wrap-around) from a closed polygon ring.
fn clean_closed_ring_mm(pts: &[PtMm]) -> Vec<PtMm> {
    let mut ring: Vec<PtMm> = Vec::with_capacity(pts.len());
    for &p in pts {
        push_dedup_mm(&mut ring, p);
    }
    while ring.len() >= 2 {
        let first = ring[0];
        let last = *ring.last().expect("ring has >= 2 points");
        if (first.0 - last.0).hypot(first.1 - last.1) < 1e-5 {
            ring.pop();
        } else {
            break;
        }
    }
    ring
}

/// Compute twice the signed shoelace area of a closed polygon in mm².
fn twice_signed_area_mm2(ring: &[PtMm]) -> f64 {
    let n = ring.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        sum += a.0 * b.1 - b.0 * a.1;
    }
    sum
}

/// Outwardly inflate a simple convex polygon by `half_w` mm with rounded corner arcs.
///
/// Returns `None` if the polygon is degenerate or non-convex.
fn try_inflate_convex_poly_mm(
    pts: &[PtMm],
    half_w: f64,
    arc_tol: f64,
    arc_cap_hits: &mut usize,
) -> Option<Vec<PtMm>> {
    let mut ring = clean_closed_ring_mm(pts);
    if ring.len() < 3 {
        return None;
    }
    let area2 = twice_signed_area_mm2(&ring);
    if !area2.is_finite() || area2.abs() < 1e-9 {
        return None;
    }
    if area2 < 0.0 {
        ring.reverse();
    }

    let n = ring.len();
    // Verify convexity: every consecutive edge pair has cross >= -eps.
    let mut normals: Vec<PtMm> = Vec::with_capacity(n);
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = dx.hypot(dy);
        // With positive shoelace area, the outward normal is (dy / len, -dx / len).
        normals.push((dy / len, -dx / len));
    }
    for i in 0..n {
        let prev = ring[(i + n - 1) % n];
        let curr = ring[i];
        let next = ring[(i + 1) % n];
        let e1 = (curr.0 - prev.0, curr.1 - prev.1);
        let e2 = (next.0 - curr.0, next.1 - curr.1);
        let cross = e1.0 * e2.1 - e1.1 * e2.0;
        if cross < -1e-9 {
            return None;
        }
    }

    let tau = std::f64::consts::TAU;
    let mut out = Vec::with_capacity(n * 4);
    for i in 0..n {
        let v = ring[i];
        let n_prev = normals[(i + n - 1) % n];
        let n_next = normals[i];
        let a0 = n_prev.1.atan2(n_prev.0);
        let a1 = n_next.1.atan2(n_next.0);
        let sweep = (a1 - a0).rem_euclid(tau);
        if sweep < 1e-6 || (tau - sweep) < 1e-6 {
            push_dedup_mm(&mut out, (v.0 + half_w * n_next.0, v.1 + half_w * n_next.1));
            continue;
        }
        let (steps, cap_hit) = arc_step_count(sweep, half_w, arc_tol, 2);
        if cap_hit {
            *arc_cap_hits += 1;
        }
        for s in 0..=steps {
            let ang = a0 + sweep * (s as f64 / steps as f64);
            push_dedup_mm(
                &mut out,
                (v.0 + half_w * ang.cos(), v.1 + half_w * ang.sin()),
            );
        }
    }
    let cleaned = clean_closed_ring_mm(&out);
    (cleaned.len() >= 3).then_some(cleaned)
}

pub(super) struct CopperGraphicCollector<'a> {
    pub(super) layer_map: &'a HashMap<String, LayerId>,
    pub(super) all_layers: &'a [pcb_core::Layer],
    pub(super) arc_tol: f64,
    pub(super) out: Vec<RawCopperGraphic>,
    pub(super) copper_text_count: usize,
    pub(super) arc_cap_hits: usize,
}

impl<'a> CopperGraphicCollector<'a> {
    pub(super) fn new(
        layer_map: &'a HashMap<String, LayerId>,
        all_layers: &'a [pcb_core::Layer],
        arc_tol: f64,
    ) -> Self {
        Self {
            layer_map,
            all_layers,
            arc_tol,
            out: Vec::new(),
            copper_text_count: 0,
            arc_cap_hits: 0,
        }
    }

    pub(super) fn collect_root(&mut self, root: &SExpr<'_>, prefix: &str) {
        if let Some(items) = root.as_list() {
            self.collect_slice(items, prefix, None);
        }
    }

    pub(super) fn collect_slice(
        &mut self,
        items: &[SExpr<'_>],
        prefix: &str,
        fp_pose: Option<(f64, f64, f64)>,
    ) {
        self.collect_lines(items, prefix, fp_pose);
        self.collect_arcs(items, prefix, fp_pose);
        self.collect_curves(items, prefix, fp_pose);
        self.collect_rects(items, prefix, fp_pose);
        self.collect_circles(items, prefix, fp_pose);
        self.collect_polys(items, prefix, fp_pose);
        self.count_copper_text(items, prefix);
    }

    #[inline]
    fn xform(fp_pose: Option<(f64, f64, f64)>, pt: PtMm) -> PtMm {
        if let Some((fx, fy, frot)) = fp_pose {
            transform_fp_point(fx, fy, frot, pt.0, pt.1)
        } else {
            pt
        }
    }

    fn emit_polyline_segments(&mut self, layers: &[LayerId], pts: &[PtMm], width_mm: f64) {
        for &layer in layers {
            for w in pts.windows(2) {
                self.out.push(RawCopperGraphic::Segment {
                    layer,
                    start: w[0],
                    end: w[1],
                    width_mm,
                });
            }
        }
    }

    fn emit_closed_ring_segments(&mut self, layers: &[LayerId], ring: &[PtMm], width_mm: f64) {
        let n = ring.len();
        for &layer in layers {
            for i in 0..n {
                self.out.push(RawCopperGraphic::Segment {
                    layer,
                    start: ring[i],
                    end: ring[(i + 1) % n],
                    width_mm,
                });
            }
        }
    }

    fn tessellate_circle_mm(&mut self, center: PtMm, radius: f64) -> Vec<PtMm> {
        let (steps, cap_hit) = arc_step_count(
            std::f64::consts::TAU,
            radius,
            self.arc_tol,
            MIN_CIRCLE_STEPS,
        );
        if cap_hit {
            self.arc_cap_hits += 1;
        }
        let mut loop_pts = Vec::with_capacity(steps);
        for i in 0..steps {
            let ang = (i as f64 / steps as f64) * std::f64::consts::TAU;
            loop_pts.push((center.0 + radius * ang.cos(), center.1 + radius * ang.sin()));
        }
        loop_pts
    }

    fn collect_lines(
        &mut self,
        items: &[SExpr<'_>],
        prefix: &str,
        fp_pose: Option<(f64, f64, f64)>,
    ) {
        let tag = format!("{prefix}line");
        for line in children_in(items, &tag) {
            let cu_layers = parse_graphic_copper_layers(line, self.layer_map, self.all_layers);
            if cu_layers.is_empty() {
                continue;
            }
            if let (Some(a), Some(b)) = (
                parse_xy(find_child_in(line, "start")),
                parse_xy(find_child_in(line, "end")),
            ) {
                let width_mm = parse_graphic_stroke_width_mm(line);
                let start = Self::xform(fp_pose, a);
                let end = Self::xform(fp_pose, b);
                for layer in cu_layers {
                    self.out.push(RawCopperGraphic::Segment {
                        layer,
                        start,
                        end,
                        width_mm,
                    });
                }
            }
        }
    }

    fn collect_arcs(
        &mut self,
        items: &[SExpr<'_>],
        prefix: &str,
        fp_pose: Option<(f64, f64, f64)>,
    ) {
        let tag = format!("{prefix}arc");
        for arc in children_in(items, &tag) {
            let cu_layers = parse_graphic_copper_layers(arc, self.layer_map, self.all_layers);
            if cu_layers.is_empty() {
                continue;
            }
            if let (Some(a), Some(m), Some(b)) = (
                parse_xy(find_child_in(arc, "start")),
                parse_xy(find_child_in(arc, "mid")),
                parse_xy(find_child_in(arc, "end")),
            ) {
                let width_mm = parse_graphic_stroke_width_mm(arc);
                let (pts, cap_hit) = tessellate_arc_mm_checked(
                    Self::xform(fp_pose, a),
                    Self::xform(fp_pose, m),
                    Self::xform(fp_pose, b),
                    self.arc_tol,
                );
                if cap_hit {
                    self.arc_cap_hits += 1;
                }
                self.emit_polyline_segments(&cu_layers, &pts, width_mm);
            }
        }
    }

    fn collect_curves(
        &mut self,
        items: &[SExpr<'_>],
        prefix: &str,
        fp_pose: Option<(f64, f64, f64)>,
    ) {
        let tag = format!("{prefix}curve");
        for curve in children_in(items, &tag) {
            let cu_layers = parse_graphic_copper_layers(curve, self.layer_map, self.all_layers);
            if cu_layers.is_empty() {
                continue;
            }
            if let Some(pts_expr) = find_child_in(curve, "pts") {
                let ctrl: Vec<PtMm> = children_in(pts_expr, "xy")
                    .filter_map(|xy| parse_xy(Some(xy)))
                    .map(|p| Self::xform(fp_pose, p))
                    .collect();
                if ctrl.len() >= 4 {
                    let width_mm = parse_graphic_stroke_width_mm(curve);
                    let pts = tessellate_cubic_bezier_mm(
                        ctrl[0],
                        ctrl[1],
                        ctrl[2],
                        ctrl[3],
                        self.arc_tol,
                        &mut self.arc_cap_hits,
                    );
                    self.emit_polyline_segments(&cu_layers, &pts, width_mm);
                }
            }
        }
    }

    fn collect_rects(
        &mut self,
        items: &[SExpr<'_>],
        prefix: &str,
        fp_pose: Option<(f64, f64, f64)>,
    ) {
        let tag = format!("{prefix}rect");
        for rect in children_in(items, &tag) {
            let cu_layers = parse_graphic_copper_layers(rect, self.layer_map, self.all_layers);
            if cu_layers.is_empty() {
                continue;
            }
            if let (Some((x1, y1)), Some((x2, y2))) = (
                parse_xy(find_child_in(rect, "start")),
                parse_xy(find_child_in(rect, "end")),
            ) {
                let width_mm = parse_graphic_stroke_width_mm(rect);
                let filled = parse_graphic_filled(rect, false);
                let corners = [
                    Self::xform(fp_pose, (x1, y1)),
                    Self::xform(fp_pose, (x2, y1)),
                    Self::xform(fp_pose, (x2, y2)),
                    Self::xform(fp_pose, (x1, y2)),
                ];
                if filled {
                    let degenerate = (x1 - x2).abs() < 1e-6 || (y1 - y2).abs() < 1e-6;
                    if degenerate {
                        let a = Self::xform(fp_pose, (x1, y1));
                        let b = Self::xform(fp_pose, (x2, y2));
                        for layer in cu_layers {
                            self.out.push(RawCopperGraphic::Segment {
                                layer,
                                start: a,
                                end: b,
                                width_mm,
                            });
                        }
                    } else {
                        let half_w = width_mm * 0.5;
                        let poly_pts = if half_w > 1e-6 {
                            try_inflate_convex_poly_mm(
                                &corners,
                                half_w,
                                self.arc_tol,
                                &mut self.arc_cap_hits,
                            )
                            .unwrap_or_else(|| corners.to_vec())
                        } else {
                            corners.to_vec()
                        };
                        for layer in cu_layers {
                            self.out.push(RawCopperGraphic::Polygon {
                                layer,
                                pts: poly_pts.clone(),
                            });
                        }
                    }
                } else {
                    self.emit_closed_ring_segments(&cu_layers, &corners, width_mm);
                }
            }
        }
    }

    fn collect_circles(
        &mut self,
        items: &[SExpr<'_>],
        prefix: &str,
        fp_pose: Option<(f64, f64, f64)>,
    ) {
        let tag = format!("{prefix}circle");
        for circ in children_in(items, &tag) {
            let cu_layers = parse_graphic_copper_layers(circ, self.layer_map, self.all_layers);
            if cu_layers.is_empty() {
                continue;
            }
            if let (Some(c), Some(e)) = (
                parse_xy(find_child_in(circ, "center")),
                parse_xy(find_child_in(circ, "end")),
            ) {
                let width_mm = parse_graphic_stroke_width_mm(circ);
                let filled = parse_graphic_filled(circ, false);
                let tc = Self::xform(fp_pose, c);
                let te = Self::xform(fp_pose, e);
                let r = (te.0 - tc.0).hypot(te.1 - tc.1);
                if !r.is_finite() {
                    continue;
                }
                if filled {
                    let r_out = r + width_mm * 0.5;
                    if r_out > 1e-4 {
                        let loop_pts = self.tessellate_circle_mm(tc, r_out);
                        for layer in cu_layers {
                            self.out.push(RawCopperGraphic::Polygon {
                                layer,
                                pts: loop_pts.clone(),
                            });
                        }
                    }
                } else if r > 1e-4 {
                    let loop_pts = self.tessellate_circle_mm(tc, r);
                    self.emit_closed_ring_segments(&cu_layers, &loop_pts, width_mm);
                } else if width_mm > 0.0 {
                    for layer in cu_layers {
                        self.out.push(RawCopperGraphic::Segment {
                            layer,
                            start: tc,
                            end: tc,
                            width_mm,
                        });
                    }
                }
            }
        }
    }

    fn collect_polys(
        &mut self,
        items: &[SExpr<'_>],
        prefix: &str,
        fp_pose: Option<(f64, f64, f64)>,
    ) {
        let tag = format!("{prefix}poly");
        for poly in children_in(items, &tag) {
            let cu_layers = parse_graphic_copper_layers(poly, self.layer_map, self.all_layers);
            if cu_layers.is_empty() {
                continue;
            }
            if let Some(pts_expr) = find_child_in(poly, "pts") {
                let pts: Vec<PtMm> = parse_pts_mm(pts_expr, self.arc_tol, &mut self.arc_cap_hits)
                    .into_iter()
                    .map(|p| Self::xform(fp_pose, p))
                    .collect();
                let ring = clean_closed_ring_mm(&pts);
                if ring.len() < 3 {
                    continue;
                }
                let width_mm = parse_graphic_stroke_width_mm(poly);
                let filled = parse_graphic_filled(poly, true);
                if filled {
                    let half_w = width_mm * 0.5;
                    if half_w > 1e-6 {
                        if let Some(inflated) = try_inflate_convex_poly_mm(
                            &ring,
                            half_w,
                            self.arc_tol,
                            &mut self.arc_cap_hits,
                        ) {
                            for layer in cu_layers {
                                self.out.push(RawCopperGraphic::Polygon {
                                    layer,
                                    pts: inflated.clone(),
                                });
                            }
                        } else {
                            // Concave filled polygon with non-zero stroke: emit exact interior
                            // polygon plus stroked perimeter segments so inflation never
                            // self-intersects.
                            for &layer in &cu_layers {
                                self.out.push(RawCopperGraphic::Polygon {
                                    layer,
                                    pts: ring.clone(),
                                });
                            }
                            self.emit_closed_ring_segments(&cu_layers, &ring, width_mm);
                        }
                    } else {
                        for layer in cu_layers {
                            self.out.push(RawCopperGraphic::Polygon {
                                layer,
                                pts: ring.clone(),
                            });
                        }
                    }
                } else {
                    self.emit_closed_ring_segments(&cu_layers, &ring, width_mm);
                }
            }
        }
    }

    fn count_copper_text(&mut self, items: &[SExpr<'_>], prefix: &str) {
        let text_tags: &[&str] = if prefix == "gr_" {
            &["gr_text", "gr_textbox"]
        } else {
            &["fp_text", "fp_text_box", "gr_text", "gr_textbox"]
        };
        for &tag in text_tags {
            for text_node in children_in(items, tag) {
                if !is_text_hidden(text_node)
                    && !parse_graphic_copper_layers(text_node, self.layer_map, self.all_layers)
                        .is_empty()
                {
                    self.copper_text_count += 1;
                }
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

/// Convert a cleaned millimeter polygon ring in math coordinates (+Y up) into a valid CCW
/// [`Polygon`] in nanometer coordinates, returning `None` if degenerate.
fn ring_mm_to_ccw_polygon(pts_math: &[PtMm]) -> Option<Polygon> {
    let cleaned = clean_closed_ring_mm(pts_math);
    if cleaned.len() < 3 {
        return None;
    }
    let mut verts: Vec<Point> = Vec::with_capacity(cleaned.len());
    for &(x, y) in &cleaned {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let pt = Point::nm(Nm::from_mm(x).0, Nm::from_mm(y).0);
        if verts.last().copied() != Some(pt) {
            verts.push(pt);
        }
    }
    if verts.len() < 3 {
        return None;
    }
    let mut poly = Polygon::new(verts);
    match poly.twice_signed_area_i128().cmp(&0) {
        std::cmp::Ordering::Equal => return None,
        std::cmp::Ordering::Less => poly.vertices.reverse(),
        std::cmp::Ordering::Greater => {}
    }
    Some(poly)
}

/// Tessellate a circle in math coordinates (+Y up) centered at `center` with radius `r_mm`
/// into a CCW [`Polygon`].
fn circle_mm_to_polygon(
    center: PtMm,
    r_mm: f64,
    arc_tol: f64,
    arc_cap_hits: &mut usize,
) -> Option<Polygon> {
    if !r_mm.is_finite() || r_mm <= 1e-6 {
        return None;
    }
    let (steps, cap_hit) = arc_step_count(std::f64::consts::TAU, r_mm, arc_tol, MIN_CIRCLE_STEPS);
    if cap_hit {
        *arc_cap_hits += 1;
    }
    let mut pts = Vec::with_capacity(steps);
    for i in 0..steps {
        let ang = std::f64::consts::TAU * (i as f64) / (steps as f64);
        pts.push((center.0 + r_mm * ang.cos(), center.1 + r_mm * ang.sin()));
    }
    ring_mm_to_ccw_polygon(&pts)
}

/// Tessellate a rounded-end capsule from `a` to `b` with radius `r_mm` in math coordinates
/// (+Y up) into a CCW [`Polygon`].
fn capsule_mm_to_polygon(
    a: PtMm,
    b: PtMm,
    r_mm: f64,
    arc_tol: f64,
    arc_cap_hits: &mut usize,
) -> Option<Polygon> {
    if !r_mm.is_finite() || r_mm <= 1e-6 {
        return None;
    }
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    if dx.hypot(dy) < 1e-7 {
        return circle_mm_to_polygon(a, r_mm, arc_tol, arc_cap_hits);
    }
    let theta = dy.atan2(dx);
    let (steps, cap_hit) = arc_step_count(std::f64::consts::PI, r_mm, arc_tol, MIN_ARC_STEPS);
    if cap_hit {
        *arc_cap_hits += 1;
    }
    let mut pts = Vec::with_capacity(2 * (steps + 1));
    let half_pi = std::f64::consts::FRAC_PI_2;
    for i in 0..=steps {
        let ang = (theta - half_pi) + std::f64::consts::PI * (i as f64) / (steps as f64);
        push_dedup_mm(&mut pts, (b.0 + r_mm * ang.cos(), b.1 + r_mm * ang.sin()));
    }
    for i in 0..=steps {
        let ang = (theta + half_pi) + std::f64::consts::PI * (i as f64) / (steps as f64);
        push_dedup_mm(&mut pts, (a.0 + r_mm * ang.cos(), a.1 + r_mm * ang.sin()));
    }
    ring_mm_to_ccw_polygon(&pts)
}

/// Compute the exact CCW 2D convex hull (Andrew's monotone chain with `i128` `orient2d`)
/// across all vertices of `polys`.
fn convex_hull_polygons(polys: &[Polygon]) -> Option<Polygon> {
    let mut pts: Vec<Point> = polys
        .iter()
        .flat_map(|p| p.vertices.iter().copied())
        .collect();
    if pts.len() < 3 {
        return None;
    }
    pts.sort_unstable_by_key(|p| (p.x.0, p.y.0));
    pts.dedup();
    if pts.len() < 3 {
        return None;
    }

    let mut lower: Vec<Point> = Vec::with_capacity(pts.len());
    for &p in &pts {
        while lower.len() >= 2 && orient2d(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0 {
            lower.pop();
        }
        lower.push(p);
    }

    let mut upper: Vec<Point> = Vec::with_capacity(pts.len());
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && orient2d(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0 {
            upper.pop();
        }
        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);

    if lower.len() < 3 {
        return None;
    }
    let hull = Polygon::new(lower);
    (hull.twice_signed_area_i128() != 0).then_some(hull)
}

/// Build the exact pad-local CCW [`Polygon`] for a KiCad `trapezoid` pad of `(size w_mm h_mm)`
/// and `(rect_delta dx_mm dy_mm)`.
///
/// Matches `kicad-cli 10.0.1` (`PAD::BuildPadPolygon`) mapped from KiCad Y-down into canonical
/// math Y-up coordinates:
/// - positive `dx_mm` expands the left edge height by `+dx/2` and shrinks the right edge by `-dx/2`
/// - positive `dy_mm` expands the bottom edge width (math `-Y`) by `+dy/2` and shrinks the top
///   edge (math `+Y`) by `-dy/2`.
pub(super) fn build_trapezoid_pad_polygon(
    w_mm: f64,
    h_mm: f64,
    dx_mm: f64,
    dy_mm: f64,
) -> Option<Polygon> {
    if !w_mm.is_finite() || !h_mm.is_finite() || w_mm <= 0.0 || h_mm <= 0.0 {
        return None;
    }
    let hx = w_mm * 0.5;
    let hy = h_mm * 0.5;
    let ddx = if dx_mm.is_finite() {
        (dx_mm * 0.5).clamp(-hy, hy)
    } else {
        0.0
    };
    let ddy = if dy_mm.is_finite() {
        (dy_mm * 0.5).clamp(-hx, hx)
    } else {
        0.0
    };
    let pts = [
        (-hx - ddy, -hy - ddx),
        (hx + ddy, -hy + ddx),
        (hx - ddy, hy - ddx),
        (-hx + ddy, hy + ddx),
    ];
    ring_mm_to_ccw_polygon(&pts)
}

/// Build the pad-local CCW [`Polygon`] list for a KiCad `custom` pad from its anchor
/// (`(size w_mm h_mm)` + `(options (clearance outline|convexhull) (anchor rect|circle))`)
/// and `(primitives ...)` children.
///
/// Returns a single convex-hull polygon for `(clearance convexhull)` and the exact
/// `anchor + primitives` polygon list for `(clearance outline)`.
pub(super) fn build_custom_pad_polygons(
    pad: &[SExpr<'_>],
    w_mm: f64,
    h_mm: f64,
    arc_tol: f64,
    arc_cap_hits: &mut usize,
) -> Option<Vec<Polygon>> {
    let options = find_child_in(pad, "options");
    let clearance_convexhull = options
        .and_then(|o| find_child_in(o, "clearance"))
        .and_then(|c| c.get(1)?.as_atom())
        == Some("convexhull");
    let anchor_circle = options
        .and_then(|o| find_child_in(o, "anchor"))
        .and_then(|a| a.get(1)?.as_atom())
        == Some("circle");

    let mut polys: Vec<Polygon> = Vec::new();

    // 1. Anchor pad shape centered at pad-local (0, 0).
    if w_mm.is_finite() && h_mm.is_finite() && w_mm > 0.0 && h_mm > 0.0 {
        if anchor_circle {
            if let Some(p) =
                circle_mm_to_polygon((0.0, 0.0), w_mm.max(h_mm) * 0.5, arc_tol, arc_cap_hits)
            {
                polys.push(p);
            }
        } else {
            let rect = Rect::from_center_size(Point::ORIGIN, Nm::from_mm(w_mm), Nm::from_mm(h_mm));
            let poly = Polygon::from_rect(rect);
            if poly.twice_signed_area_i128() != 0 {
                polys.push(poly);
            }
        }
    }

    // 2. Pad-local graphic primitives (KiCad Y-down -> math Y-up: `(x, -y)`).
    if let Some(prims) = find_child_in(pad, "primitives") {
        let flip_y = |(x, y): PtMm| -> PtMm { (x, -y) };
        let push_polyline_capsules =
            |pts_math: &[PtMm], half_w: f64, out: &mut Vec<Polygon>, cap_hits: &mut usize| {
                for w in pts_math.windows(2) {
                    if let Some(cap) = capsule_mm_to_polygon(w[0], w[1], half_w, arc_tol, cap_hits)
                    {
                        out.push(cap);
                    }
                }
            };
        let push_ring_capsules =
            |ring_math: &[PtMm], half_w: f64, out: &mut Vec<Polygon>, cap_hits: &mut usize| {
                let n = ring_math.len();
                for i in 0..n {
                    if let Some(cap) = capsule_mm_to_polygon(
                        ring_math[i],
                        ring_math[(i + 1) % n],
                        half_w,
                        arc_tol,
                        cap_hits,
                    ) {
                        out.push(cap);
                    }
                }
            };

        for item in prims.iter().skip(1) {
            let Some(node) = item.as_list() else {
                continue;
            };
            let Some(tag) = node.first().and_then(SExpr::as_atom) else {
                continue;
            };
            let stroke_w = parse_graphic_stroke_width_mm(node);
            let half_w = stroke_w * 0.5;
            match tag {
                "gr_line" => {
                    if half_w > 0.0
                        && let (Some(s), Some(e)) = (
                            parse_xy(find_child_in(node, "start")),
                            parse_xy(find_child_in(node, "end")),
                        )
                        && let Some(cap) = capsule_mm_to_polygon(
                            flip_y(s),
                            flip_y(e),
                            half_w,
                            arc_tol,
                            arc_cap_hits,
                        )
                    {
                        polys.push(cap);
                    }
                }
                "gr_arc" => {
                    if half_w > 0.0
                        && let (Some(a), Some(m), Some(b)) = (
                            parse_xy(find_child_in(node, "start")),
                            parse_xy(find_child_in(node, "mid")),
                            parse_xy(find_child_in(node, "end")),
                        )
                    {
                        let (arc_pts, cap_hit) = tessellate_arc_mm_checked(a, m, b, arc_tol);
                        if cap_hit {
                            *arc_cap_hits += 1;
                        }
                        let math_pts: Vec<PtMm> = arc_pts.into_iter().map(flip_y).collect();
                        push_polyline_capsules(&math_pts, half_w, &mut polys, arc_cap_hits);
                    }
                }
                "gr_curve" => {
                    if half_w > 0.0
                        && let Some(pts_node) = find_child_in(node, "pts")
                    {
                        let ctrl: Vec<PtMm> = children_in(pts_node, "xy")
                            .filter_map(|xy| parse_xy(Some(xy)))
                            .collect();
                        if ctrl.len() == 4 {
                            let curve_pts = tessellate_cubic_bezier_mm(
                                ctrl[0],
                                ctrl[1],
                                ctrl[2],
                                ctrl[3],
                                arc_tol,
                                arc_cap_hits,
                            );
                            let math_pts: Vec<PtMm> = curve_pts.into_iter().map(flip_y).collect();
                            push_polyline_capsules(&math_pts, half_w, &mut polys, arc_cap_hits);
                        }
                    }
                }
                "gr_rect" => {
                    if let (Some(s), Some(e)) = (
                        parse_xy(find_child_in(node, "start")),
                        parse_xy(find_child_in(node, "end")),
                    ) {
                        let a = flip_y(s);
                        let b = flip_y(e);
                        let (x0, x1) = (a.0.min(b.0), a.0.max(b.0));
                        let (y0, y1) = (a.1.min(b.1), a.1.max(b.1));
                        let ring = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
                        let filled = parse_graphic_filled(node, true);
                        if filled {
                            if half_w > 0.0 {
                                if let Some(inflated) =
                                    try_inflate_convex_poly_mm(&ring, half_w, arc_tol, arc_cap_hits)
                                    && let Some(p) = ring_mm_to_ccw_polygon(&inflated)
                                {
                                    polys.push(p);
                                }
                            } else if let Some(p) = ring_mm_to_ccw_polygon(&ring) {
                                polys.push(p);
                            }
                        } else if half_w > 0.0 {
                            push_ring_capsules(&ring, half_w, &mut polys, arc_cap_hits);
                        }
                    }
                }
                "gr_circle" => {
                    if let (Some(c), Some(e)) = (
                        parse_xy(find_child_in(node, "center")),
                        parse_xy(find_child_in(node, "end")),
                    ) {
                        let r = (e.0 - c.0).hypot(e.1 - c.1);
                        let center = flip_y(c);
                        let filled = parse_graphic_filled(node, true);
                        if filled {
                            if let Some(p) =
                                circle_mm_to_polygon(center, r + half_w, arc_tol, arc_cap_hits)
                            {
                                polys.push(p);
                            }
                        } else if half_w > 0.0 {
                            if r <= half_w {
                                if let Some(p) =
                                    circle_mm_to_polygon(center, r + half_w, arc_tol, arc_cap_hits)
                                {
                                    polys.push(p);
                                }
                            } else {
                                let (steps, cap_hit) = arc_step_count(
                                    std::f64::consts::TAU,
                                    r,
                                    arc_tol,
                                    MIN_CIRCLE_STEPS,
                                );
                                if cap_hit {
                                    *arc_cap_hits += 1;
                                }
                                let ring: Vec<PtMm> = (0..steps)
                                    .map(|i| {
                                        let ang =
                                            std::f64::consts::TAU * (i as f64) / (steps as f64);
                                        (center.0 + r * ang.cos(), center.1 + r * ang.sin())
                                    })
                                    .collect();
                                push_ring_capsules(&ring, half_w, &mut polys, arc_cap_hits);
                            }
                        }
                    }
                }
                "gr_poly" => {
                    if let Some(pts_node) = find_child_in(node, "pts") {
                        let raw_pts = parse_pts_mm(pts_node, arc_tol, arc_cap_hits);
                        let math_pts: Vec<PtMm> = raw_pts.into_iter().map(flip_y).collect();
                        let ring = clean_closed_ring_mm(&math_pts);
                        let filled = parse_graphic_filled(node, true);
                        if filled {
                            if half_w > 0.0 {
                                if let Some(inflated) =
                                    try_inflate_convex_poly_mm(&ring, half_w, arc_tol, arc_cap_hits)
                                    && let Some(p) = ring_mm_to_ccw_polygon(&inflated)
                                {
                                    polys.push(p);
                                } else {
                                    if let Some(p) = ring_mm_to_ccw_polygon(&ring) {
                                        polys.push(p);
                                    }
                                    push_ring_capsules(&ring, half_w, &mut polys, arc_cap_hits);
                                }
                            } else if let Some(p) = ring_mm_to_ccw_polygon(&ring) {
                                polys.push(p);
                            }
                        } else if half_w > 0.0 && ring.len() >= 2 {
                            push_ring_capsules(&ring, half_w, &mut polys, arc_cap_hits);
                        }
                    }
                }
                _ => {}
            }
        }
    }

    if polys.is_empty() {
        return None;
    }

    if clearance_convexhull {
        convex_hull_polygons(&polys).map(|hull| vec![hull])
    } else {
        Some(polys)
    }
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

    fn with_sexpr_list<T>(src: &str, f: impl FnOnce(&[SExpr<'_>]) -> T) -> T {
        let expr = crate::sexpr::parse_sexpr(src).expect("valid sexpr");
        f(expr.as_list().expect("expected list"))
    }

    #[test]
    fn graphic_helper_parsers_cover_layers_stroke_and_fill() {
        let layers = vec![
            pcb_core::Layer::new(LayerId(0), "F.Cu"),
            pcb_core::Layer::new(LayerId(1), "In1.Cu"),
            pcb_core::Layer::new(LayerId(2), "B.Cu"),
        ];
        let layer_map: HashMap<String, LayerId> =
            layers.iter().map(|l| (l.name.clone(), l.id)).collect();

        // Deduplicated layers, *.Cu, and F&B.Cu.
        let l_dup = with_sexpr_list(r#"(gr_line (layers "F.Cu" "F.Cu" "F.SilkS"))"#, |n| {
            parse_graphic_copper_layers(n, &layer_map, &layers)
        });
        assert_eq!(l_dup, vec![LayerId(0)]);
        let l_wild = with_sexpr_list(r#"(gr_line (layer "*.Cu"))"#, |n| {
            parse_graphic_copper_layers(n, &layer_map, &layers)
        });
        assert_eq!(l_wild, vec![LayerId(0), LayerId(1), LayerId(2)]);
        let l_fb = with_sexpr_list(r#"(gr_line (layer "F&B.Cu"))"#, |n| {
            parse_graphic_copper_layers(n, &layer_map, &layers)
        });
        assert_eq!(l_fb, vec![LayerId(0), LayerId(2)]);

        // Stroke width: positive, zero, negative, non-finite.
        assert_eq!(
            with_sexpr_list(
                "(gr_line (stroke (width 0.25)))",
                parse_graphic_stroke_width_mm
            ),
            0.25
        );
        assert_eq!(
            with_sexpr_list("(gr_line (width 0.0))", parse_graphic_stroke_width_mm),
            0.0
        );
        assert!(
            with_sexpr_list("(gr_line (width -0.0))", parse_graphic_stroke_width_mm)
                .is_sign_positive()
        );
        assert_eq!(
            with_sexpr_list("(gr_line (width -0.5))", parse_graphic_stroke_width_mm),
            0.0
        );
        assert_eq!(
            with_sexpr_list("(gr_line (width inf))", parse_graphic_stroke_width_mm),
            0.0
        );

        // Filled: yes, solid, no, none, default true/false.
        assert!(with_sexpr_list("(gr_rect (fill yes))", |n| {
            parse_graphic_filled(n, false)
        }));
        assert!(with_sexpr_list("(gr_rect (fill solid))", |n| {
            parse_graphic_filled(n, false)
        }));
        assert!(!with_sexpr_list("(gr_rect (fill no))", |n| {
            parse_graphic_filled(n, true)
        }));
        assert!(!with_sexpr_list("(gr_rect (fill none))", |n| {
            parse_graphic_filled(n, true)
        }));
        assert!(!with_sexpr_list("(gr_rect)", |n| parse_graphic_filled(
            n, false
        )));
        assert!(with_sexpr_list("(gr_rect)", |n| parse_graphic_filled(
            n, true
        )));
    }

    #[test]
    fn cubic_bezier_tessellation_accuracy_zero_chord_and_cap() {
        // 1. Flat straight line with non-zero origin and diagonal direction -> 2 points, no cap hit.
        let mut caps = 0;
        let line = tessellate_cubic_bezier_mm(
            (10.0, 20.0),
            (11.0, 22.0),
            (12.0, 24.0),
            (13.0, 26.0),
            0.01,
            &mut caps,
        );
        assert_eq!(line, vec![(10.0, 20.0), (13.0, 26.0)]);
        assert_eq!(caps, 0);

        // 1b. Non-zero origin curves where ONLY p1 or ONLY p2 deviates from a diagonal chord:
        // verifies perpendicular distance formula (d1, d2, dx, dy, chord_sq, inv_len).
        // Negative dx (-1.0, dy=0) kills `dx * dx` -> `dx + dx` (which makes chord_sq = -2 < 1e-18).
        let rev_flat = tessellate_cubic_bezier_mm(
            (10.0, 20.0),
            (9.5, 20.0),
            (9.2, 20.0),
            (9.0, 20.0),
            0.01,
            &mut caps,
        );
        assert_eq!(rev_flat.len(), 2);
        // Negative dy (dx=0, dy=-1.0) kills `dy * dy` -> `dy + dy` (which makes chord_sq = -2 < 1e-18).
        let rev_vert = tessellate_cubic_bezier_mm(
            (10.0, 20.0),
            (10.0, 19.5),
            (10.0, 19.2),
            (10.0, 19.0),
            0.01,
            &mut caps,
        );
        assert_eq!(rev_vert.len(), 2);
        // p2 within tol=0.01 under `* inv_len` (0.008 <= 0.01) but > 0.01 under `/ inv_len` (0.2):
        let only_p2_flat = tessellate_cubic_bezier_mm(
            (10.0, 20.0),
            (11.0, 20.0),
            (12.0, 20.008),
            (15.0, 20.0),
            0.01,
            &mut caps,
        );
        assert_eq!(only_p2_flat.len(), 2);
        let only_p1_flat = tessellate_cubic_bezier_mm(
            (10.0, 20.0),
            (11.0, 21.005),
            (12.0, 22.0),
            (13.0, 23.0),
            0.01,
            &mut caps,
        );
        assert_eq!(only_p1_flat.len(), 2);
        let only_p1_curved = tessellate_cubic_bezier_mm(
            (10.0, 20.0),
            (11.0, 22.0),
            (12.0, 22.0),
            (13.0, 23.0),
            0.01,
            &mut caps,
        );
        assert!(only_p1_curved.len() > 2 && only_p1_curved.len() < 40);
        let only_p2_curved = tessellate_cubic_bezier_mm(
            (10.0, 20.0),
            (11.0, 21.0),
            (12.0, 23.0),
            (13.0, 23.0),
            0.01,
            &mut caps,
        );
        assert!(only_p2_curved.len() > 2 && only_p2_curved.len() < 40);

        // 1c. Exact chord_sq == 1e-18 boundary (dx = 1e-9, dy = 0): falls into `else` branch
        // where collinear p1 has 0 perpendicular distance -> 2 points (not subdivided).
        let boundary_chord = tessellate_cubic_bezier_mm(
            (0.0, 0.0),
            (1.0, 0.0),
            (0.0, 0.0),
            (1e-9, 0.0),
            0.01,
            &mut caps,
        );
        assert_eq!(boundary_chord.len(), 2);

        // 2. Curved Bezier: verify exact midpoint B(0.5) and curve fidelity.
        let p0 = (0.0, 0.0);
        let p1 = (1.0, 4.0);
        let p2 = (3.0, -2.0);
        let p3 = (4.0, 1.0);
        let pts = tessellate_cubic_bezier_mm(p0, p1, p2, p3, 0.01, &mut caps);
        assert_eq!(caps, 0);
        assert_eq!(pts.first(), Some(&p0));
        assert_eq!(pts.last(), Some(&p3));
        assert!(pts.len() >= 10);
        // Analytical B(0.5) = (p0 + 3*p1 + 3*p2 + p3) / 8 = (16/8, 7/8) = (2.0, 0.875).
        let mid_expected = (2.0_f64, 0.875_f64);
        let min_dist_to_mid = pts
            .iter()
            .map(|&(x, y)| (x - mid_expected.0).hypot(y - mid_expected.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_dist_to_mid < 0.02,
            "expected curve to pass near B(0.5)={mid_expected:?}, min_dist={min_dist_to_mid}"
        );
        // Also verify every point lies within 0.02mm of the true curve sampled densely.
        let dense: Vec<PtMm> = (0..=400)
            .map(|k| {
                let t = k as f64 / 400.0;
                let u = 1.0 - t;
                let x = u * u * u * p0.0
                    + 3.0 * u * u * t * p1.0
                    + 3.0 * u * t * t * p2.0
                    + t * t * t * p3.0;
                let y = u * u * u * p0.1
                    + 3.0 * u * u * t * p1.1
                    + 3.0 * u * t * t * p2.1
                    + t * t * t * p3.1;
                (x, y)
            })
            .collect();
        for &(x, y) in &pts {
            let d = dense
                .iter()
                .map(|&(dx, dy)| (x - dx).hypot(y - dy))
                .fold(f64::INFINITY, f64::min);
            assert!(d < 0.02, "point ({x}, {y}) drifted {d}mm from Bezier");
        }

        // 3. Zero-chord loop (p0 == p3): flat when control points within tol, subdivided otherwise.
        let flat_loop = tessellate_cubic_bezier_mm(
            (5.0, 5.0),
            (5.0, 5.005),
            (5.005, 5.0),
            (5.0, 5.0),
            0.01,
            &mut caps,
        );
        assert_eq!(flat_loop, vec![(5.0, 5.0)]);
        assert_eq!(caps, 0);

        let big_loop = tessellate_cubic_bezier_mm(
            (0.0, 0.0),
            (0.0, 4.0),
            (4.0, 0.0),
            (0.0, 0.0),
            0.05,
            &mut caps,
        );
        assert!(big_loop.len() >= 8);
        assert_eq!(big_loop.first(), Some(&(0.0, 0.0)));
        assert_eq!(big_loop.last(), Some(&(0.0, 0.0)));
        assert_eq!(caps, 0);

        // 4. Huge curve with tiny tol hits MAX_ARC_STEPS / depth cap and still ends at p3.
        let huge = tessellate_cubic_bezier_mm(
            (0.0, 0.0),
            (5000.0, 10000.0),
            (10000.0, -10000.0),
            (15000.0, 0.0),
            MIN_ARC_TOL_MM,
            &mut caps,
        );
        assert_eq!(caps, 1);
        assert_eq!(huge.last(), Some(&(15000.0, 0.0)));
        assert!(huge.len() >= MAX_ARC_STEPS);

        // 5. Sharp local kink near start (left recursion hits depth == 10 with << MAX_ARC_STEPS pts)
        //    and near end (right recursion hits depth == 10 with << MAX_ARC_STEPS pts):
        //    kills `depth + 1` -> `depth * 1` on both recursive calls.
        let mut caps_left = 0;
        let kink_left = tessellate_cubic_bezier_mm(
            (0.0, 0.0),
            (0.0, 1e6),
            (0.0, 0.0),
            (1000.0, 0.0),
            0.01,
            &mut caps_left,
        );
        assert_eq!(caps_left, 1);
        assert!(
            kink_left.len() < MAX_ARC_STEPS,
            "left kink should stop at depth==10, len={}",
            kink_left.len()
        );
        let mut caps_right = 0;
        let kink_right = tessellate_cubic_bezier_mm(
            (0.0, 0.0),
            (1000.0, 0.0),
            (1000.0, 1e6),
            (1000.0, 0.0),
            0.01,
            &mut caps_right,
        );
        assert_eq!(caps_right, 1);
        assert!(
            kink_right.len() < MAX_ARC_STEPS,
            "right kink should stop at depth==10, len={}",
            kink_right.len()
        );
    }

    #[test]
    fn clean_ring_signed_area_and_inflate_convex_poly() {
        // clean_closed_ring_mm: removes consecutive and wrap-around duplicates (non-zero coords, 1e-5 boundary).
        assert!(clean_closed_ring_mm(&[]).is_empty());
        assert_eq!(clean_closed_ring_mm(&[(1.0, 2.0)]), vec![(1.0, 2.0)]);
        let cleaned = clean_closed_ring_mm(&[
            (5.0, 6.0),
            (5.0, 6.0),
            (7.0, 6.0),
            (7.0, 9.0),
            (5.0, 9.0),
            (5.0, 6.0 + 1e-6),
        ]);
        assert_eq!(cleaned.len(), 4);
        // Exact 1e-5 distance at wrap-around is NOT popped (< 1e-5, not <= 1e-5).
        let boundary_ring =
            clean_closed_ring_mm(&[(0.0, 6.0), (7.0, 6.0), (7.0, 9.0), (1e-5, 6.0)]);
        assert_eq!(boundary_ring.len(), 4);

        // twice_signed_area_mm2: < 3 -> 0, 3-vertex triangle != 0, CCW positive, CW negative.
        assert_eq!(twice_signed_area_mm2(&[(0.0, 0.0), (1.0, 0.0)]), 0.0);
        let tri = [(0.0, 0.0), (2.0, 0.0), (0.0, 3.0)];
        assert!((twice_signed_area_mm2(&tri) - 6.0).abs() < 1e-9);
        let ccw_rect = [(10.0, 20.0), (12.0, 20.0), (12.0, 23.0), (10.0, 23.0)];
        assert!((twice_signed_area_mm2(&ccw_rect) - 12.0).abs() < 1e-9);
        let mut cw_rect = ccw_rect;
        cw_rect.reverse();
        assert!((twice_signed_area_mm2(&cw_rect) + 12.0).abs() < 1e-9);

        // try_inflate_convex_poly_mm: degenerate & concave return None; 3-vertex triangle & area2==1e-9 succeed.
        let mut caps = 0;
        assert!(
            try_inflate_convex_poly_mm(&[(0.0, 0.0), (1.0, 0.0)], 0.5, 0.01, &mut caps).is_none()
        );
        assert!(
            try_inflate_convex_poly_mm(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], 0.5, 0.01, &mut caps)
                .is_none()
        );
        assert!(try_inflate_convex_poly_mm(&tri, 0.5, 0.01, &mut caps).is_some());
        // Exact area2 == 1e-9 (not < 1e-9) with all edges >= 1e-5 succeeds.
        let tiny_tri = [(0.0, 0.0), (1e-4, 0.0), (0.0, 1e-5)];
        assert!(try_inflate_convex_poly_mm(&tiny_tri, 0.1, 0.01, &mut caps).is_some());
        // Tilted concave polygon (all edge components non-zero) & reflex vertex at index 0.
        let concave_tilted = [(1.0, 1.0), (4.0, 0.5), (3.5, 3.5), (2.0, 2.0), (0.5, 3.5)];
        assert!(try_inflate_convex_poly_mm(&concave_tilted, 0.5, 0.01, &mut caps).is_none());
        // Reflex vertex at index 3 of a 5-gon tests `(i + n - 1) % n` vs `/ n`
        // (with `/`, prev = ring[1] makes every triangle CCW!).
        let concave_idx3 = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (2.5, 3.5), (0.0, 4.0)];
        assert!(try_inflate_convex_poly_mm(&concave_idx3, 0.5, 0.01, &mut caps).is_none());
        // Exact cross == -1e-9 boundary (not < -1e-9) succeeds.
        let exact_cross_eps = [(0.0, 0.0), (1.0, 0.0), (2.0, -1e-9), (2.0, 2.0), (0.0, 2.0)];
        assert!(try_inflate_convex_poly_mm(&exact_cross_eps, 0.5, 0.01, &mut caps).is_some());

        // Inflate CW rectangle [1,4] x [2,6] by half_w = 0.5 -> bbox [0.5,4.5] x [1.5,6.5],
        // area ~= 3*4 + 2*(3+4)*0.5 + pi*0.25 = 19.7854.
        let cw_box = [(1.0, 2.0), (1.0, 6.0), (4.0, 6.0), (4.0, 2.0)];
        let inf = try_inflate_convex_poly_mm(&cw_box, 0.5, 0.005, &mut caps)
            .expect("convex CW rect should inflate");
        assert_eq!(caps, 0);
        let area = twice_signed_area_mm2(&inf) * 0.5;
        let expected_area = 12.0 + 7.0 + std::f64::consts::FRAC_PI_4;
        assert!(
            (area - expected_area).abs() < 0.05,
            "area={area}, expected={expected_area}"
        );
        let min_x = inf.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_x = inf.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let min_y = inf.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let max_y = inf.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        assert!((min_x - 0.5).abs() < 1e-3);
        assert!((max_x - 4.5).abs() < 1e-3);
        assert!((min_y - 1.5).abs() < 1e-3);
        assert!((max_y - 6.5).abs() < 1e-3);

        // Collinear midpoint on a tilted non-unit edge (length 5) exercises sweep < 1e-6 and exact normal scaling.
        // Edge (0,0)->(3,4)->(6,8) has outward normal (4/5, -3/5) = (0.8, -0.6).
        // With half_w = 0.5, vertex (3,4) offsets to (3 + 0.4, 4 - 0.3) = (3.4, 3.7).
        let with_mid = [(0.0, 0.0), (3.0, 4.0), (6.0, 8.0), (0.0, 10.0)];
        let inf_mid =
            try_inflate_convex_poly_mm(&with_mid, 0.5, 0.01, &mut caps).expect("inflate with mid");
        assert!(
            inf_mid
                .iter()
                .any(|&(x, y)| (x - 3.4).abs() < 1e-6 && (y - 3.7).abs() < 1e-6),
            "expected offset midpoint (3.4, 3.7)"
        );

        // Micro-concave midpoint (cross = -1e-10 >= -1e-9) produces sweep = tau - 2e-10 so `(tau - sweep) < 1e-6`
        // fires while `sweep < 1e-6` is false -> must NOT wrap a full 360-degree loop inside the square.
        let micro_concave = [(0.0, 0.0), (1.0, 1e-10), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
        let inf_mc = try_inflate_convex_poly_mm(&micro_concave, 0.5, 0.01, &mut caps)
            .expect("micro-concave within eps should inflate");
        assert!(
            !inf_mc
                .iter()
                .any(|&(x, y)| x > 0.5 && x < 1.5 && y > 0.1 && y < 1.9),
            "micro-concave midpoint must not emit a 360-deg loop into interior"
        );
        // Tiny positive turn sweep = 5e-7 < 1e-6 with large half_w = 50.0 (arc span 2.5e-5 > 1e-5 dedup)
        // takes straight-edge branch (single point) instead of 2-step arc (3 points).
        let small_turn = [(0.0, 0.0), (1.0, 0.0), (2.0, 5e-7), (2.0, 2.0), (0.0, 2.0)];
        let inf_st = try_inflate_convex_poly_mm(&small_turn, 50.0, 0.01, &mut caps).unwrap();
        let near_mid_st = inf_st
            .iter()
            .filter(|&&(x, y)| (x - 1.0).abs() < 0.01 && y < -49.0)
            .count();
        assert_eq!(near_mid_st, 1);

        // Huge half_w triggers arc_cap_hits.
        let _ = try_inflate_convex_poly_mm(&cw_box, 1000.0, MIN_ARC_TOL_MM, &mut caps)
            .expect("huge inflate");
        assert!(caps > 0);
    }

    #[test]
    fn ring_circle_capsule_hull_and_trapezoid_helpers() {
        // ring_mm_to_ccw_polygon: <3, non-finite, collinear, wrap-around, CW reversal.
        assert!(ring_mm_to_ccw_polygon(&[(0.0, 0.0), (1.0, 0.0)]).is_none());
        assert!(ring_mm_to_ccw_polygon(&[(f64::NAN, 0.0), (1.0, 0.0), (0.0, 1.0)]).is_none());
        assert!(ring_mm_to_ccw_polygon(&[(0.0, f64::INFINITY), (1.0, 0.0), (0.0, 1.0)]).is_none());
        assert!(ring_mm_to_ccw_polygon(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]).is_none());
        let cw_tri = [(0.0, 0.0), (0.0, 2.0), (2.0, 0.0)];
        let tri = ring_mm_to_ccw_polygon(&cw_tri).expect("valid triangle");
        assert!(tri.twice_signed_area_i128() > 0);

        // circle_mm_to_polygon: invalid radii (including negative), exact geometry & starting vertex, cap_hit.
        let mut caps = 0;
        assert!(circle_mm_to_polygon((0.0, 0.0), 0.0, 0.01, &mut caps).is_none());
        assert!(circle_mm_to_polygon((0.0, 0.0), -2.0, 0.01, &mut caps).is_none());
        assert!(circle_mm_to_polygon((0.0, 0.0), 1e-6, 0.01, &mut caps).is_none());
        assert!(circle_mm_to_polygon((0.0, 0.0), f64::NAN, 0.01, &mut caps).is_none());
        let circ = circle_mm_to_polygon((3.0, -4.0), 2.0, 0.005, &mut caps).expect("valid circle");
        assert_eq!(caps, 0);
        assert!(circ.twice_signed_area_i128() > 0);
        assert_eq!(circ.vertices[0], Point::mm(5.0, -4.0));
        let q1 = circ.vertices[circ.vertices.len() / 4];
        assert!(q1.y > Nm::from_mm(-4.0));
        for v in &circ.vertices {
            let x = v.x.0 as f64 / 1e6;
            let y = v.y.0 as f64 / 1e6;
            assert!(((x - 3.0).hypot(y + 4.0) - 2.0).abs() < 1e-4);
        }
        let _ = circle_mm_to_polygon((0.0, 0.0), 250.0, 0.001, &mut caps).expect("huge circle");
        assert_eq!(caps, 1);

        // capsule_mm_to_polygon: invalid radii (including negative), zero-length & 1e-7 boundary, diagonal & horizontal, cap_hit.
        caps = 0;
        assert!(capsule_mm_to_polygon((0.0, 0.0), (2.0, 0.0), 0.0, 0.01, &mut caps).is_none());
        assert!(capsule_mm_to_polygon((0.0, 0.0), (2.0, 0.0), -2.0, 0.01, &mut caps).is_none());
        assert!(capsule_mm_to_polygon((0.0, 0.0), (2.0, 0.0), 1e-6, 0.01, &mut caps).is_none());
        assert!(capsule_mm_to_polygon((0.0, 0.0), (2.0, 0.0), f64::NAN, 0.01, &mut caps).is_none());
        // Sub-threshold distance 5e-8 < 1e-7 takes circle path (starts at +X); exact 1e-7 takes capsule path (starts at -Y).
        let sub_cap = capsule_mm_to_polygon((1.0, 2.0), (1.0 + 5e-8, 2.0), 0.5, 0.01, &mut caps)
            .expect("sub");
        assert_eq!(sub_cap.vertices[0], Point::mm(1.5, 2.0));
        let eq_cap =
            capsule_mm_to_polygon((0.0, 2.0), (1e-7, 2.0), 0.5, 0.01, &mut caps).expect("eq");
        assert_eq!(eq_cap.vertices[0], Point::mm(0.0, 1.5));
        let horiz =
            capsule_mm_to_polygon((1.0, 2.0), (5.0, 2.0), 0.5, 0.005, &mut caps).expect("horiz");
        let hb = horiz.bbox().unwrap();
        assert!((hb.min.x.0 - Nm::from_mm(0.5).0).abs() <= 10_000);
        assert!((hb.max.x.0 - Nm::from_mm(5.5).0).abs() <= 10_000);
        assert!((hb.min.y.0 - Nm::from_mm(1.5).0).abs() <= 10_000);
        assert!((hb.max.y.0 - Nm::from_mm(2.5).0).abs() <= 10_000);
        let area_h = horiz.twice_signed_area_i128() as f64 / 2e12;
        let expected_h = 4.0 * 1.0 + std::f64::consts::PI * 0.25;
        assert!((area_h - expected_h).abs() < 0.05);
        let diag =
            capsule_mm_to_polygon((1.0, 1.0), (4.0, 5.0), 1.0, 0.005, &mut caps).expect("diag");
        let area_d = diag.twice_signed_area_i128() as f64 / 2e12;
        let expected_d = 5.0 * 2.0 + std::f64::consts::PI;
        assert!((area_d - expected_d).abs() < 0.08);
        let _ = capsule_mm_to_polygon((0.0, 0.0), (1.0, 0.0), 1000.0, 0.001, &mut caps)
            .expect("huge capsule");
        assert_eq!(caps, 1);

        // convex_hull_polygons: <3, 3-vertex triangle, duplicates, collinear, non-convex L-shape.
        assert!(convex_hull_polygons(&[]).is_none());
        let tri_hull = convex_hull_polygons(&[tri]).expect("3-vertex hull");
        assert_eq!(tri_hull.vertices.len(), 3);
        let dup_poly = Polygon::new(vec![Point::mm(0.0, 0.0); 4]);
        assert!(convex_hull_polygons(&[dup_poly]).is_none());
        let col_poly = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(1.0, 0.0),
            Point::mm(2.0, 0.0),
        ]);
        assert!(convex_hull_polygons(&[col_poly]).is_none());
        let l_poly = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(4.0, 0.0),
            Point::mm(4.0, 1.0),
            Point::mm(1.0, 1.0),
            Point::mm(1.0, 4.0),
            Point::mm(0.0, 4.0),
        ]);
        let hull = convex_hull_polygons(&[l_poly]).expect("hull");
        assert_eq!(hull.vertices.len(), 5);
        assert_eq!(hull.twice_signed_area_i128(), 2 * 11_500_000_000_000_i128);

        // build_trapezoid_pad_polygon: invalid sizes (including negative), NaN delta -> rect, valid delta.
        assert!(build_trapezoid_pad_polygon(0.0, 1.0, 0.0, 0.0).is_none());
        assert!(build_trapezoid_pad_polygon(1.0, 0.0, 0.0, 0.0).is_none());
        assert!(build_trapezoid_pad_polygon(-2.0, 1.0, 0.0, 0.0).is_none());
        assert!(build_trapezoid_pad_polygon(2.0, -1.0, 0.0, 0.0).is_none());
        assert!(build_trapezoid_pad_polygon(f64::NAN, 1.0, 0.0, 0.0).is_none());
        let trap_nan = build_trapezoid_pad_polygon(2.0, 1.0, f64::NAN, f64::NAN).expect("rect");
        assert_eq!(
            trap_nan.twice_signed_area_i128(),
            2 * 2_000_000_000_000_i128
        );
        let trap = build_trapezoid_pad_polygon(2.0, 1.0, 0.4, 0.2).expect("trap");
        assert_eq!(trap.vertices.len(), 4);
    }

    #[test]
    fn copper_graphic_collector_covers_arcs_rects_circles_and_polys() {
        let layers = vec![
            pcb_core::Layer::new(LayerId(0), "F.Cu"),
            pcb_core::Layer::new(LayerId(1), "B.Cu"),
        ];
        let layer_map: HashMap<String, LayerId> =
            layers.iter().map(|l| (l.name.clone(), l.id)).collect();

        let src = r#"(kicad_pcb
            (gr_arc (start 0 0) (mid 100 100) (end 200 0) (width 0.2) (layer "F.Cu"))
            (gr_arc (start 0 0) (mid 1 1) (end 2 0) (width 0.2) (layer "F.SilkS"))
            (gr_rect (start 1 2) (end 1 5) (width 0.2) (fill yes) (layer "F.Cu"))
            (gr_rect (start 1 2) (end 5 2) (width 0.2) (fill yes) (layer "F.Cu"))
            (gr_rect (start 1 2) (end 5 4) (width 0.4) (fill yes) (layer "F.Cu"))
            (gr_rect (start 0 2) (end 0.000001 4) (width 0.0) (fill yes) (layer "F.Cu"))
            (gr_rect (start 1 0) (end 5 0.000001) (width 0.0) (fill yes) (layer "F.Cu"))
            (gr_rect (start 1 2) (end 5 4) (width 0.000002) (fill yes) (layer "F.Cu"))
            (gr_rect (start 10 20) (end 14 22) (width 0.2) (fill no) (layer "F.Cu"))
            (gr_circle (center 5 5) (end 7 5) (width 0.4) (fill yes) (layer "F.Cu"))
            (gr_circle (center 0 5) (end 0.0001 5) (width 0.0) (fill yes) (layer "F.Cu"))
            (gr_circle (center 5 5) (end 7 5) (width 0.2) (fill no) (layer "F.Cu"))
            (gr_circle (center 0 5) (end 0.0001 5) (width 0.3) (fill no) (layer "F.Cu"))
            (gr_circle (center 5 5) (end 5 5) (width 0.0) (fill no) (layer "F.Cu"))
            (gr_poly (pts (xy 0 0) (xy 1 0)) (width 0.2) (fill yes) (layer "F.Cu"))
            (gr_poly (pts (xy 0 0) (xy 4 0) (xy 0 4)) (width 0.4) (fill yes) (layer "F.Cu"))
            (gr_poly (pts (xy 0 0) (xy 4 0) (xy 4 1) (xy 1 1) (xy 1 4) (xy 0 4)) (width 0.4) (fill yes) (layer "F.Cu"))
            (gr_poly (pts (xy 0 0) (xy 4 0) (xy 4 4) (xy 0 4)) (width 0.000002) (fill yes) (layer "F.Cu"))
            (gr_poly (pts (xy 0 0) (xy 4 0) (xy 4 4) (xy 0 4)) (width 0.2) (fill no) (layer "F.Cu"))
        )"#;
        let root = crate::sexpr::parse_sexpr(src).expect("parse");
        let mut coll = CopperGraphicCollector::new(&layer_map, &layers, MIN_ARC_TOL_MM);
        coll.collect_root(&root, "gr_");
        assert!(coll.arc_cap_hits >= 1, "huge gr_arc should trigger cap hit");

        let seg_count = coll
            .out
            .iter()
            .filter(|g| matches!(g, RawCopperGraphic::Segment { .. }))
            .count();
        let poly_count = coll
            .out
            .iter()
            .filter(|g| matches!(g, RawCopperGraphic::Polygon { .. }))
            .count();
        // Polygons: 4 filled rects + 1 filled circle + 3 filled polys = 8 polygons.
        assert_eq!(poly_count, 8);
        assert!(seg_count > 20);
        // No 0-width segments emitted (kills `width_mm > 0.0` -> `>= 0.0` on dot circle).
        assert!(coll.out.iter().all(|g| match g {
            RawCopperGraphic::Segment { width_mm, .. } => *width_mm > 0.0,
            RawCopperGraphic::Polygon { .. } => true,
        }));
        // Exact 4 edges of unfilled gr_rect (10,20)-(14,22) verify emit_closed_ring_segments wrap-around.
        for (a, b) in [
            ((10.0, 20.0), (14.0, 20.0)),
            ((14.0, 20.0), (14.0, 22.0)),
            ((14.0, 22.0), (10.0, 22.0)),
            ((10.0, 22.0), (10.0, 20.0)),
        ] {
            assert!(coll.out.iter().any(|g| matches!(
                g,
                RawCopperGraphic::Segment { start, end, .. } if *start == a && *end == b
            )));
        }
        // Verify dot circle at r==1e-4 emitted a zero-length segment with width 0.3 at (0,5).
        assert!(coll.out.iter().any(|g| matches!(
            g,
            RawCopperGraphic::Segment { start, end, width_mm, .. }
            if *start == (0.0, 5.0) && *end == (0.0, 5.0) && (*width_mm - 0.3).abs() < 1e-9
        )));
        // Verify filled circle with r=2 + width/2=0.2 starts at (7.2, 5.0) and goes CCW (+Y at quarter turn).
        assert!(coll.out.iter().any(|g| match g {
            RawCopperGraphic::Polygon { pts, .. } if pts.len() >= MIN_CIRCLE_STEPS => {
                let starts_east = (pts[0].0 - 7.2).abs() < 1e-6 && (pts[0].1 - 5.0).abs() < 1e-6;
                let quarter_north = pts[pts.len() / 4].1 > 5.0;
                starts_east && quarter_north
            }
            _ => false,
        }));
        // Verify half_w == 1e-6 (width 2e-6) filled rect and poly are NOT inflated (exact 4 vertices).
        assert!(coll.out.iter().any(|g| match g {
            RawCopperGraphic::Polygon { pts, .. } => {
                pts.len() == 4 && pts[0] == (1.0, 2.0) && pts[2] == (5.0, 4.0)
            }
            _ => false,
        }));
        assert!(coll.out.iter().any(|g| match g {
            RawCopperGraphic::Polygon { pts, .. } => {
                pts.len() == 4 && pts[0] == (0.0, 0.0) && pts[2] == (4.0, 4.0)
            }
            _ => false,
        }));
        // Verify filled triangle gr_poly with width 0.4 expanded by half_w = 0.2 (min_x ~= -0.2, not -0.9 or -0.8).
        assert!(coll.out.iter().any(|g| match g {
            RawCopperGraphic::Polygon { pts, .. } if pts.len() > 4 => {
                let min_x = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let max_x = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                (min_x + 0.2).abs() < 1e-3 && (max_x - 4.2).abs() < 1e-3
            }
            _ => false,
        }));
    }

    #[test]
    fn build_custom_pad_polygons_covers_all_primitives_and_options() {
        let eval = |src: &str, w: f64, h: f64, tol: f64| -> (Option<Vec<Polygon>>, usize) {
            let mut caps = 0;
            let res = with_sexpr_list(src, |pad| {
                build_custom_pad_polygons(pad, w, h, tol, &mut caps)
            });
            (res, caps)
        };

        // 1. Anchor options: circle vs rect, zero/negative/NaN dimensions skipped (including with anchor circle).
        let (p_circ, _) = eval(
            r#"(pad "1" smd custom (at 0 0) (size 1 0.6) (layers "F.Cu") (options (anchor circle)))"#,
            1.0,
            0.6,
            0.01,
        );
        let p_circ = p_circ.unwrap();
        assert_eq!(p_circ.len(), 1);
        assert!(p_circ[0].vertices.len() >= MIN_CIRCLE_STEPS);
        assert!((p_circ[0].bbox().unwrap().max.x.0 - Nm::from_mm(0.5).0).abs() <= 10_000);
        let (p_rect, _) = eval(
            r#"(pad "1" smd custom (at 0 0) (size 1 0.6) (layers "F.Cu") (options (anchor rect)))"#,
            1.0,
            0.6,
            0.01,
        );
        assert_eq!(p_rect.unwrap()[0].vertices.len(), 4);
        let circ_opt =
            r#"(pad "1" smd custom (at 0 0) (size 1 1) (layers "F.Cu") (options (anchor circle)))"#;
        assert!(eval(circ_opt, 0.0, 1.0, 0.01).0.is_none());
        assert!(eval(circ_opt, 1.0, 0.0, 0.01).0.is_none());
        assert!(eval(circ_opt, -1.0, 1.0, 0.01).0.is_none());
        assert!(eval(circ_opt, 1.0, -1.0, 0.01).0.is_none());
        assert!(eval(circ_opt, f64::NAN, 1.0, 0.01).0.is_none());
        assert!(eval(circ_opt, 1.0, f64::NAN, 0.01).0.is_none());

        // 2. gr_line & gr_arc & gr_curve individually (stroke > 0 vs stroke == 0).
        assert!(
            eval(
                r#"(pad "1" smd custom (primitives (gr_line (start 0 0) (end 2 0) (width 0))))"#,
                0.0,
                0.0,
                0.01
            )
            .0
            .is_none()
        );
        assert_eq!(
            eval(
                r#"(pad "1" smd custom (primitives (gr_line (start 0 0) (end 2 0) (width 0.2))))"#,
                0.0,
                0.0,
                0.01
            )
            .0
            .unwrap()
            .len(),
            1
        );
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_arc (start 0 0) (mid 1 1) (end 2 0) (width 0))))"#, 0.0, 0.0, 0.01).0.is_none());
        let (arc_p, arc_caps) = eval(
            r#"(pad "1" smd custom (primitives (gr_arc (start 0 0) (mid 100 100) (end 200 0) (width 0.2))))"#,
            0.0,
            0.0,
            MIN_ARC_TOL_MM,
        );
        assert!(arc_p.unwrap().len() >= 10 && arc_caps == 1);
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_curve (pts (xy 0 0) (xy 1 2) (xy 2 -1) (xy 3 0)) (width 0))))"#, 0.0, 0.0, 0.01).0.is_none());
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_curve (pts (xy 0 0) (xy 1 2) (xy 2 -1)) (width 0.2))))"#, 0.0, 0.0, 0.01).0.is_none());
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_curve (pts (xy 0 0) (xy 1 2) (xy 2 -1) (xy 3 0)) (width 0.2))))"#, 0.0, 0.0, 0.01).0.unwrap().len() >= 4);

        // 3. gr_rect: filled+stroke (inflated), filled+0 (exact 4 verts), unfilled+stroke (4 ring capsules with wrap-around), unfilled+0 (None).
        let r_inf = eval(r#"(pad "1" smd custom (primitives (gr_rect (start 0 0) (end 2 1) (width 0.2) (fill yes))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(r_inf.len(), 1);
        assert!(r_inf[0].vertices.len() > 4);
        let r_exact = eval(r#"(pad "1" smd custom (primitives (gr_rect (start 0 0) (end 2 1) (width 0.0) (fill yes))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(r_exact.len(), 1);
        assert_eq!(r_exact[0].vertices.len(), 4);
        let r_unfilled = eval(r#"(pad "1" smd custom (primitives (gr_rect (start 0 0) (end 2 1) (width 0.2) (fill no))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(r_unfilled.len(), 4);
        // 4th capsule closes (0,0) back to (0,-1) -> bbox covers x=-0.1..0.1, y=-1.1..0.1.
        let closing_bb = r_unfilled[3].bbox().unwrap();
        assert!((closing_bb.min.x.0 - Nm::from_mm(-0.1).0).abs() <= 10_000);
        assert!((closing_bb.max.x.0 - Nm::from_mm(0.1).0).abs() <= 10_000);
        assert!((closing_bb.min.y.0 - Nm::from_mm(-1.1).0).abs() <= 10_000);
        assert!((closing_bb.max.y.0 - Nm::from_mm(0.1).0).abs() <= 10_000);
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_rect (start 0 0) (end 2 1) (width 0.0) (fill no))))"#, 0.0, 0.0, 0.01).0.is_none());

        // 4. gr_circle with non-zero center (3, 4) -> math (3, -4):
        //    filled (r + half_w), unfilled r <= half_w (single disk of r + half_w), unfilled r > half_w (ring capsules), unfilled width=0 (None).
        let c_fill = eval(r#"(pad "1" smd custom (primitives (gr_circle (center 3 4) (end 5 4) (width 0.4) (fill yes))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(c_fill.len(), 1);
        let c_fill_bb = c_fill[0].bbox().unwrap();
        assert!((c_fill_bb.max.x.0 - Nm::from_mm(5.2).0).abs() <= 10_000);
        assert!((c_fill_bb.min.y.0 - Nm::from_mm(-6.2).0).abs() <= 10_000);

        let c_small = eval(r#"(pad "1" smd custom (primitives (gr_circle (center 0 4) (end 0.2 4) (width 0.4) (fill no))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(c_small.len(), 1); // r == half_w == 0.2 -> single filled disk of radius 0.4!
        let c_small_bb = c_small[0].bbox().unwrap();
        assert!((c_small_bb.max.x.0 - Nm::from_mm(0.4).0).abs() <= 10_000);

        let (c_ring, c_caps) = eval(
            r#"(pad "1" smd custom (primitives (gr_circle (center 3 4) (end 5 4) (width 0.2) (fill no))))"#,
            0.0,
            0.0,
            0.01,
        );
        let c_ring = c_ring.unwrap();
        assert_eq!(c_caps, 0);
        assert!(c_ring.len() >= MIN_CIRCLE_STEPS);
        // Combined bbox of ring capsules around (3, -4) with r=2, half_w=0.1 is [0.9, 5.1] x [-6.1, -1.9].
        let min_x = c_ring
            .iter()
            .map(|p| p.bbox().unwrap().min.x.0)
            .min()
            .unwrap();
        let max_x = c_ring
            .iter()
            .map(|p| p.bbox().unwrap().max.x.0)
            .max()
            .unwrap();
        let min_y = c_ring
            .iter()
            .map(|p| p.bbox().unwrap().min.y.0)
            .min()
            .unwrap();
        let max_y = c_ring
            .iter()
            .map(|p| p.bbox().unwrap().max.y.0)
            .max()
            .unwrap();
        assert!((min_x - Nm::from_mm(0.9).0).abs() <= 20_000);
        assert!((max_x - Nm::from_mm(5.1).0).abs() <= 20_000);
        assert!((min_y - Nm::from_mm(-6.1).0).abs() <= 20_000);
        assert!((max_y - Nm::from_mm(-1.9).0).abs() <= 20_000);
        // Verify ring starts at +X (5, -4) and goes CCW (+Y at quarter turn) around (3, -4).
        assert!(c_ring[0].bbox().unwrap().max.x > Nm::from_mm(4.5));
        assert!(c_ring[c_ring.len() / 4].bbox().unwrap().max.y > Nm::from_mm(-2.5));
        let (_, c_huge_caps) = eval(
            r#"(pad "1" smd custom (primitives (gr_circle (center 0 0) (end 250 0) (width 0.2) (fill no))))"#,
            0.0,
            0.0,
            MIN_ARC_TOL_MM,
        );
        assert_eq!(c_huge_caps, 1);
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_circle (center 3 4) (end 5 4) (width 0.0) (fill no))))"#, 0.0, 0.0, 0.01).0.is_none());

        // 5. gr_poly: filled+stroke convex (inflated), filled+stroke concave (interior+capsules), filled+0 (exact),
        //    unfilled+stroke >= 2 pts (ring capsules), unfilled+stroke < 2 pts (None), unfilled+0 (None).
        let p_conv = eval(r#"(pad "1" smd custom (primitives (gr_poly (pts (xy 0 0) (xy 2 0) (xy 2 2) (xy 0 2)) (width 0.2) (fill yes))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(p_conv.len(), 1);
        assert!(p_conv[0].vertices.len() > 4);
        let p_conc = eval(r#"(pad "1" smd custom (primitives (gr_poly (pts (xy 0 0) (xy 4 0) (xy 4 1) (xy 1 1) (xy 1 4) (xy 0 4)) (width 0.2) (fill yes))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(p_conc.len(), 7); // 1 interior + 6 perimeter capsules
        let p_zero = eval(r#"(pad "1" smd custom (primitives (gr_poly (pts (xy 0 0) (xy 2 0) (xy 2 2) (xy 0 2)) (width 0.0) (fill yes))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(p_zero.len(), 1);
        assert_eq!(p_zero[0].vertices.len(), 4);
        let p_unf2 = eval(r#"(pad "1" smd custom (primitives (gr_poly (pts (xy 0 0) (xy 2 0)) (width 0.2) (fill no))))"#, 0.0, 0.0, 0.01).0.unwrap();
        assert_eq!(p_unf2.len(), 2);
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_poly (pts (xy 0 0)) (width 0.2) (fill no))))"#, 0.0, 0.0, 0.01).0.is_none());
        assert!(eval(r#"(pad "1" smd custom (primitives (gr_poly (pts (xy 0 0) (xy 2 0)) (width 0.0) (fill no))))"#, 0.0, 0.0, 0.01).0.is_none());

        // 6. Convexhull mode collapses multiple polygons into 1 convex hull.
        let src_hull = r#"(pad "1" smd custom (at 0 0) (size 0 0) (layers "F.Cu")
            (options (clearance convexhull) (anchor rect))
            (primitives
                (gr_rect (start 0 0) (end 2 1) (width 0.0) (fill yes))
                (gr_rect (start 3 2) (end 5 3) (width 0.0) (fill yes))
            )
        )"#;
        let (hull, _) = eval(src_hull, 0.0, 0.0, 0.01);
        let hull = hull.expect("convexhull should succeed");
        assert_eq!(hull.len(), 1);
        let hb = hull[0].bbox().unwrap();
        assert_eq!(hb.min, Point::mm(0.0, -3.0));
        assert_eq!(hb.max, Point::mm(5.0, 0.0));
    }
}
