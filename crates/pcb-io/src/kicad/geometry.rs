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
        if len < 1e-9 {
            return None;
        }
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
    while verts.len() >= 2 && verts.first() == verts.last() {
        verts.pop();
    }
    if verts.len() < 3 {
        return None;
    }
    let mut poly = Polygon::new(verts);
    let area2 = poly.twice_signed_area_i128();
    if area2 == 0 {
        return None;
    }
    if area2 < 0 {
        poly.vertices.reverse();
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
}
