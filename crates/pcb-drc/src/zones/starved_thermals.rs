use std::cmp::Reverse;
use std::f64::consts::{FRAC_PI_2, TAU};

use pcb_core::connectivity::{
    CONTACT_EPS_NM, pad_connectivity_bbox, pad_touches_track, pad_touches_zone_poly,
};
use pcb_core::distance::{
    pad_drill_to_indexed_polygon_closest_within_nm, pad_to_indexed_polygon_closest_within_nm,
};
use pcb_core::spatial::IndexedPolygon;
use pcb_core::{
    DrillShape, FilledZoneKind, NetId, Nm, Pad, PadConnection, PadShape, Point, Rect, ZoneOutline,
};
use rustc_hash::FxHashMap;

use crate::spatial::IndexedZonePoly;
use crate::{
    DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity, ViolationKind,
};

/// Tolerance (in nm) applied to the measured mid-gap spoke chord width against `min_thickness`
/// to absorb discrete polygon vertex rounding and arc tessellation jitter.
const SPOKE_WIDTH_TOL_NM: f64 = 2_000.0;

#[inline]
pub(super) fn offset_along_normal(p: Point, normal: (f64, f64), delta_nm: f64) -> Point {
    Point::nm(
        p.x.0 + (delta_nm * normal.0).round() as i64,
        p.y.0 + (delta_nm * normal.1).round() as i64,
    )
}

#[inline]
pub(super) fn thermal_ring_sample_count(perimeter: f64, min_spoke_width: f64) -> usize {
    let step_nm = (min_spoke_width / 8.0).clamp(5_000.0, 25_000.0);
    ((perimeter / step_nm).ceil() as usize).clamp(128, 1024)
}

#[inline]
pub(super) fn is_spoke_too_narrow(eff_width_nm: f64, min_spoke_width: f64) -> bool {
    eff_width_nm + SPOKE_WIDTH_TOL_NM < min_spoke_width
}

struct IndexedZoneOutline<'a> {
    priority: u32,
    zone_index: usize,
    zone: &'a ZoneOutline,
    indexed: IndexedPolygon<'a>,
    bbox: Rect,
}

pub(super) fn check_starved_thermals(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    violations: &mut Vec<DrcViolation>,
) {
    let board = ctx.board;
    let solution = ctx.solution;

    // Group active poured FilledZone polygons by (net, layer_slot).
    // Only (net, layer) pairs with at least one `FilledZoneKind::Pour` are checked
    // (avoiding false positives on unpoured pre-pour solutions), and `StarvedThermal` is
    // emitted when `0 < resolved_spokes < required` to match `kicad-cli 10.0.1`.
    let mut poured_by_net_layer: FxHashMap<(NetId, u16), Vec<usize>> = FxHashMap::default();
    for (flat_i, za) in indexed_zones.iter().enumerate() {
        if za.kind == FilledZoneKind::Pour {
            poured_by_net_layer
                .entry((za.net, za.layer_slot))
                .or_default()
                .push(flat_i);
        }
    }
    if poured_by_net_layer.is_empty() {
        return;
    }

    // Group declared ZoneOutlines on poured (net, layer_slot) pairs, sorted by
    // `(Reverse(priority), zone_index)` matching `pcb-pour`'s exact precedence.
    let mut outlines_by_net_layer: FxHashMap<(NetId, u16), Vec<IndexedZoneOutline<'_>>> =
        FxHashMap::default();
    for (zi, zo) in board.zones.iter().enumerate() {
        let l_slot = ctx.layer_slot_by_id[zo.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT || !poured_by_net_layer.contains_key(&(zo.net, l_slot)) {
            continue;
        }
        if zo.outline.is_degenerate() {
            continue;
        }
        let indexed = IndexedPolygon::new(&zo.outline);
        let Some(bbox) = indexed.bbox() else {
            continue;
        };
        outlines_by_net_layer
            .entry((zo.net, l_slot))
            .or_default()
            .push(IndexedZoneOutline {
                priority: zo.priority,
                zone_index: zi,
                zone: zo,
                indexed,
                bbox,
            });
    }
    if outlines_by_net_layer.is_empty() {
        return;
    }
    for entries in outlines_by_net_layer.values_mut() {
        entries.sort_by_key(|e| (Reverse(e.priority), e.zone_index));
    }

    let mut contacting: Vec<&IndexedZonePoly<'_>> = Vec::new();
    for (pi, pad) in board.pads.iter().enumerate() {
        let Some(net) = pad.net else {
            continue;
        };
        let pad_bb = ctx.pad_bboxes[pi];

        for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
            if !pad.layers.contains(layer) {
                continue;
            }
            let l_slot = l_idx as u16;
            let Some(outlines) = outlines_by_net_layer.get(&(net, l_slot)) else {
                continue;
            };

            // Find the highest-priority same-net ZoneOutline overlapping this pad.
            let highest = outlines.iter().find(|entry| {
                if !entry.bbox.intersects(pad_bb) {
                    return false;
                }
                if pad_to_indexed_polygon_closest_within_nm(pad, &entry.indexed, 1.0).is_some() {
                    return true;
                }
                pad_drill_to_indexed_polygon_closest_within_nm(pad, &entry.indexed, 1.0).is_some()
            });
            let Some(zone_entry) = highest else {
                continue;
            };
            let zo = zone_entry.zone;

            let required = zo.effective_min_resolved_spokes(&board.rules);
            if required == 0 || zo.thermal_gap <= Nm::ZERO {
                continue;
            }
            if zo.effective_pad_connection(pad) != PadConnection::Thermal {
                continue;
            }

            let pad_contact_bb = pad_connectivity_bbox(pad, Nm(CONTACT_EPS_NM.ceil() as i64));

            // Matching KiCad 10.0.1: a pad with a direct same-net track connection on this layer
            // is not flagged as a starved thermal relief.
            let mut has_direct_track = false;
            let _ = feature_trees.track_trees[l_idx].query_while(pad_contact_bb, |ti_u32| {
                let tr = &solution.tracks[ti_u32 as usize];
                if tr.net == net && pad_touches_track(pad, tr) {
                    has_direct_track = true;
                    return std::ops::ControlFlow::Break(());
                }
                std::ops::ControlFlow::Continue(())
            });
            if has_direct_track {
                continue;
            }

            let poly_indices = &poured_by_net_layer[&(net, l_slot)];
            contacting.clear();
            for &flat_i in poly_indices {
                let za = &indexed_zones[flat_i];
                if za.bbox.intersects(pad_contact_bb)
                    && pad_touches_zone_poly(pad, pad_contact_bb, layer, &za.indexed)
                {
                    contacting.push(za);
                }
            }

            if contacting.is_empty() {
                continue;
            }
            let resolved = count_resolved_thermal_spokes(pad, zo, &contacting);

            // Matching `kicad-cli 10.0.1` parity: emit `StarvedThermal` only when the pad
            // has a partial thermal connection (`0 < resolved < required`). Zero-spoke pads
            // are not connected to this zone (caught by `UnconnectedNet` if isolated, or
            // intentionally connected on another layer such as a solid inner plane).
            if resolved > 0 && resolved < required {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::StarvedThermal {
                        layer,
                        net,
                        pad: pad.name.clone(),
                        resolved_spokes: resolved,
                        required_spokes: required,
                    },
                    location: pad.position,
                    message: format!(
                        "pad '{}' on {} ({}) has {resolved} thermal relief spoke(s) < required {required}",
                        pad.name, layer, net
                    ),
                });
            }
        }
    }
}

/// Parametric rounded-rectangle ring around a pad in board coordinates.
///
/// All four [`PadShape`] variants (`Circle`, `Rect`, `Oval`, `RoundRect`) offset outward by
/// distance `d` form an exact rounded rectangle `(inner_hx, inner_hy, base_r + d)` rotated by
/// `pad.rotation_rad()` and centered at `pad.position`.
pub(super) struct PadOffsetRing {
    pub(super) cx: f64,
    pub(super) cy: f64,
    pub(super) cos_r: f64,
    pub(super) sin_r: f64,
    pub(super) inner_hx: f64,
    pub(super) inner_hy: f64,
    pub(super) base_r: f64,
}

impl PadOffsetRing {
    pub(super) fn from_pad(pad: &Pad) -> Self {
        let (drill_hx, drill_hy) = match pad.drill {
            Some(DrillShape::Circle(d)) => (d.half_f64(), d.half_f64()),
            Some(DrillShape::Oval { width, height }) => (width.half_f64(), height.half_f64()),
            None => (0.0, 0.0),
        };
        let (local_offset, inner_hx, inner_hy, base_r) = match &pad.shape {
            PadShape::Circle { diameter } => {
                let r = diameter.half_f64();
                let eff_hx = r.max(drill_hx);
                let eff_hy = r.max(drill_hy);
                let cr = eff_hx.min(eff_hy);
                (
                    Point::ORIGIN,
                    (eff_hx - cr).max(0.0),
                    (eff_hy - cr).max(0.0),
                    cr,
                )
            }
            PadShape::Rect { width, height } => {
                let hx = width.half_f64();
                let hy = height.half_f64();
                if drill_hx > hx && drill_hy > hy {
                    let cr = drill_hx.min(drill_hy);
                    (
                        Point::ORIGIN,
                        (drill_hx - cr).max(0.0),
                        (drill_hy - cr).max(0.0),
                        cr,
                    )
                } else {
                    (Point::ORIGIN, hx.max(drill_hx), hy.max(drill_hy), 0.0)
                }
            }
            PadShape::Oval { width, height } => {
                let hx = width.half_f64();
                let hy = height.half_f64();
                let eff_hx = hx.max(drill_hx);
                let eff_hy = hy.max(drill_hy);
                let cr = eff_hx.min(eff_hy);
                (
                    Point::ORIGIN,
                    (eff_hx - cr).max(0.0),
                    (eff_hy - cr).max(0.0),
                    cr,
                )
            }
            PadShape::RoundRect {
                width,
                height,
                corner_radius,
            } => {
                let hx = width.half_f64();
                let hy = height.half_f64();
                if drill_hx >= hx && drill_hy >= hy {
                    let cr = drill_hx.min(drill_hy);
                    (
                        Point::ORIGIN,
                        (drill_hx - cr).max(0.0),
                        (drill_hy - cr).max(0.0),
                        cr,
                    )
                } else {
                    let eff_hx = hx.max(drill_hx);
                    let eff_hy = hy.max(drill_hy);
                    let cr = (corner_radius.0.max(0) as f64).min(eff_hx).min(eff_hy);
                    (
                        Point::ORIGIN,
                        (eff_hx - cr).max(0.0),
                        (eff_hy - cr).max(0.0),
                        cr,
                    )
                }
            }
            PadShape::Polygons(_) => {
                let mut bb = pad.shape.bbox(Point::ORIGIN);
                if pad.drill.is_some() {
                    let dhx = drill_hx.ceil() as i64;
                    let dhy = drill_hy.ceil() as i64;
                    bb = Rect::new(
                        Point::nm(bb.min.x.0.min(-dhx), bb.min.y.0.min(-dhy)),
                        Point::nm(bb.max.x.0.max(dhx), bb.max.y.0.max(dhy)),
                    );
                }
                let local_c = bb.center();
                let hx = bb.width().half_f64();
                let hy = bb.height().half_f64();
                (local_c, hx, hy, 0.0)
            }
        };
        let center = if local_offset == Point::ORIGIN {
            pad.copper_center()
        } else {
            pad.transform_local_point(local_offset)
        };
        let rad = pad.rotation_rad();
        Self {
            cx: center.x.0 as f64,
            cy: center.y.0 as f64,
            cos_r: rad.cos(),
            sin_r: rad.sin(),
            inner_hx,
            inner_hy,
            base_r,
        }
    }

    /// Total perimeter length of the ring at outward offset `offset_nm`.
    #[inline]
    pub(super) fn perimeter(&self, offset_nm: f64) -> f64 {
        let r = self.base_r + offset_nm;
        4.0 * self.inner_hx + 4.0 * self.inner_hy + TAU * r
    }

    /// Evaluate the world `(Point, outward_unit_normal)` at normalized parameter `u ∈ [0, 1)`
    /// along the ring at outward offset `offset_nm`.
    pub(super) fn point_and_normal(&self, u: f64, offset_nm: f64) -> (Point, (f64, f64)) {
        let u = u.rem_euclid(1.0);
        let r = self.base_r + offset_nm;
        let top_len = 2.0 * self.inner_hx;
        let side_len = 2.0 * self.inner_hy;
        let arc_len = FRAC_PI_2 * r;
        let total = 2.0 * top_len + 2.0 * side_len + 4.0 * arc_len;
        let s = u * total;
        let b1 = top_len;
        let b2 = b1 + arc_len;
        let b3 = b2 + side_len;
        let b4 = b3 + arc_len;
        let b5 = b4 + top_len;
        let b6 = b5 + arc_len;
        let b7 = b6 + side_len;

        let (lx, ly, lnx, lny) = match [b1, b2, b3, b4, b5, b6, b7].partition_point(|&b| b <= s) {
            0 => {
                // Bottom straight edge: (-inner_hx -> +inner_hx, -(inner_hy + r)), normal (0, -1)
                (-self.inner_hx + s, -(self.inner_hy + r), 0.0, -1.0)
            }
            1 => {
                // Bottom-right corner arc: angle -pi/2 -> 0
                let ang = -FRAC_PI_2 + (s - b1) / r;
                let (sa, ca) = ang.sin_cos();
                (self.inner_hx + r * ca, -self.inner_hy + r * sa, ca, sa)
            }
            2 => {
                // Right straight edge: (+(inner_hx + r), -inner_hy -> +inner_hy), normal (1, 0)
                (self.inner_hx + r, -self.inner_hy + (s - b2), 1.0, 0.0)
            }
            3 => {
                // Top-right corner arc: angle 0 -> pi/2
                let ang = (s - b3) / r;
                let (sa, ca) = ang.sin_cos();
                (self.inner_hx + r * ca, self.inner_hy + r * sa, ca, sa)
            }
            4 => {
                // Top straight edge: (+inner_hx -> -inner_hx, +(inner_hy + r)), normal (0, 1)
                (self.inner_hx - (s - b4), self.inner_hy + r, 0.0, 1.0)
            }
            5 => {
                // Top-left corner arc: angle pi/2 -> pi
                let ang = FRAC_PI_2 + (s - b5) / r;
                let (sa, ca) = ang.sin_cos();
                (-self.inner_hx + r * ca, self.inner_hy + r * sa, ca, sa)
            }
            6 => {
                // Left straight edge: (-(inner_hx + r), +inner_hy -> -inner_hy), normal (-1, 0)
                (-(self.inner_hx + r), self.inner_hy - (s - b6), -1.0, 0.0)
            }
            _ => {
                // Bottom-left corner arc: angle pi -> 3*pi/2
                let ang = std::f64::consts::PI + ((s - b7) / r).min(FRAC_PI_2);
                let (sa, ca) = ang.sin_cos();
                (-self.inner_hx + r * ca, -self.inner_hy + r * sa, ca, sa)
            }
        };

        let wx = self.cx + lx * self.cos_r - ly * self.sin_r;
        let wy = self.cy + lx * self.sin_r + ly * self.cos_r;
        let wnx = lnx * self.cos_r - lny * self.sin_r;
        let wny = lnx * self.sin_r + lny * self.cos_r;
        (Point::nm(wx.round() as i64, wy.round() as i64), (wnx, wny))
    }
}

pub(super) fn count_resolved_thermal_spokes(
    pad: &Pad,
    zone: &ZoneOutline,
    contacting: &[&IndexedZonePoly<'_>],
) -> u8 {
    let ring = PadOffsetRing::from_pad(pad);
    let gap = zone.thermal_gap.0 as f64;
    // Use `min(min_thickness, thermal_bridge_width)` so KiCad-imported zones that declare
    // `thermal_bridge_width < min_thickness` (e.g. `combined_unit`) validate against their
    // actual un-pinched spoke width while still rejecting pinched spokes narrower than both.
    let min_spoke_width = zone.min_thickness.min(zone.thermal_bridge_width).0.max(0) as f64;
    let d_mid = gap * 0.5;
    let d_in = gap * 0.2;
    let d_hi = gap * 0.8;
    let d_out = gap + (min_spoke_width * 0.25).clamp(10_000.0, 50_000.0);

    let perimeter = ring.perimeter(d_mid);
    if perimeter <= 1.0 {
        return u8::MAX;
    }

    let n = thermal_ring_sample_count(perimeter, min_spoke_width);

    let is_polygonal = matches!(pad.shape, PadShape::Polygons(_));
    let in_copper_mid = |u: f64| -> bool {
        let (pt, _) = ring.point_and_normal(u, d_mid);
        contacting.iter().any(|za| za.indexed.contains_point(pt))
            && (!is_polygonal || pcb_core::distance::point_to_pad_distance_nm(pt, pad) < gap * 0.95)
    };

    let mut samples = Vec::with_capacity(n);
    let mut copper_count = 0usize;
    for i in 0..n {
        let hit = in_copper_mid(i as f64 / n as f64);
        if hit {
            copper_count += 1;
        }
        samples.push(hit);
    }

    // Full-loop solid copper around the pad is treated as non-starved (ADR 0021).
    if copper_count == n {
        return u8::MAX;
    }
    if copper_count == 0 {
        return 0;
    }

    // Start scanning at a non-copper sample so no run wraps across the scan boundary.
    let start_gap = samples.iter().position(|&b| !b).unwrap_or(0);
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut current_run: Option<(usize, usize)> = None;
    for step in 0..n {
        let cur = (start_gap + step) % n;
        if samples[cur] {
            match &mut current_run {
                Some((_, len)) => *len += 1,
                None => current_run = Some((cur, 1)),
            }
        } else if let Some(run) = current_run.take() {
            runs.push(run);
        }
    }
    if let Some(run) = current_run {
        runs.push(run);
    }

    let inv_n = 1.0 / n as f64;
    let mut resolved = 0u8;

    for (run_start, run_len) in runs {
        // Binary-search refine run entry and exit boundaries to < 1 um precision.
        let mut lo = (run_start + n - 1) as f64 * inv_n;
        let mut hi = lo + inv_n;
        for _ in 0..6 {
            let mid = 0.5 * (lo + hi);
            if in_copper_mid(mid) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        let u_start = hi;

        let mut lo = (run_start + run_len - 1) as f64 * inv_n;
        let mut hi = lo + inv_n;
        for _ in 0..6 {
            let mid = 0.5 * (lo + hi);
            if in_copper_mid(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let u_end = lo;

        let frac = (u_end - u_start).rem_euclid(1.0);
        let run_arc_nm = frac * perimeter;
        let (p_start, _) = ring.point_and_normal(u_start, d_mid);
        let (p_end, _) = ring.point_and_normal(u_end, d_mid);
        let eff_width_nm = if frac >= 0.5 {
            run_arc_nm
        } else {
            let dx = (p_end.x.0 - p_start.x.0) as f64;
            let dy = (p_end.y.0 - p_start.y.0) as f64;
            dx.hypot(dy)
        };

        if is_spoke_too_narrow(eff_width_nm, min_spoke_width) {
            continue;
        }

        // Verify the run bridges continuously from near-pad (`d_in`) across mid-gap (`d_mid`)
        // and outer gap (`d_hi`) into the surrounding pour (`d_out`) within the same polygon.
        let bridges = [0.5, 0.25, 0.75].iter().any(|&t| {
            let u = u_start + frac * t;
            let (p_mid, normal) = ring.point_and_normal(u, d_mid);
            let p_in = offset_along_normal(p_mid, normal, d_in - d_mid);
            let p_hi = offset_along_normal(p_mid, normal, d_hi - d_mid);
            let p_out = offset_along_normal(p_mid, normal, d_out - d_mid);
            contacting.iter().any(|za| {
                za.indexed.contains_point(p_mid)
                    && za.indexed.contains_point(p_in)
                    && za.indexed.contains_point(p_hi)
                    && za.indexed.contains_point(p_out)
            })
        });

        if bridges {
            resolved = resolved.saturating_add(1);
        }
    }

    resolved
}
