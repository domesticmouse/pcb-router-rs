use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{ContourDirection, IntOverlayOptions, Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::IntContour;
use pcb_core::polygonize::{
    PolygonizeMode, normalize_polygon_winding, polygonize_analytic_pad, polygonize_capsule,
    polygonize_circle,
};
use pcb_core::{CopperGraphicShape, Pad, PadShape, Point};

use crate::spatial::IndexedZonePoly;
use crate::{DrcContext, DrcViolation, INVALID_LAYER_SLOT, Severity, ViolationKind};

/// KiCad 10 `kicad_advanced` default `DRCSliverAngleTolerance` (`20.0°`).
const SLIVER_ANGLE_TOLERANCE_DEG: f64 = 20.0;

/// KiCad 10 `kicad_advanced` default `DRCSliverWidthTolerance` (`0.08 mm` = `80_000 nm`).
const SLIVER_WIDTH_TOLERANCE_NM: f64 = 80_000.0;

/// KiCad 10 `kicad_advanced` default `DRCSliverMinimumLength` (`0.0008 mm` = `800 nm`).
const SLIVER_MIN_LENGTH_NM: i64 = 800;

#[inline]
pub(super) fn points_to_int_contour(pts: Vec<Point>) -> IntContour<i64> {
    pts.into_iter()
        .map(|p| IntPoint::new(p.x.0, p.y.0))
        .collect()
}

#[inline]
pub(super) fn sliver_circle(center: Point, radius_nm: f64) -> Option<IntContour<i64>> {
    polygonize_circle(center, radius_nm, PolygonizeMode::DRC_SLIVER).map(points_to_int_contour)
}

#[inline]
pub(super) fn sliver_capsule(a: Point, b: Point, radius_nm: f64) -> Option<IntContour<i64>> {
    polygonize_capsule(a, b, radius_nm, PolygonizeMode::DRC_SLIVER).map(points_to_int_contour)
}

#[inline]
pub(super) fn polygon_to_sliver_contour(
    poly: &pcb_core::Polygon,
    want_ccw: bool,
) -> Option<IntContour<i64>> {
    normalize_polygon_winding(poly, want_ccw).map(points_to_int_contour)
}

fn push_pad_sliver_contours(pad: &Pad, out: &mut Vec<IntContour<i64>>) {
    if let Some(pts) = polygonize_analytic_pad(pad, 0, PolygonizeMode::DRC_SLIVER) {
        out.push(points_to_int_contour(pts));
    } else if matches!(pad.shape, PadShape::Polygons(_))
        && let Some(world_polys) = pad.world_polygons()
    {
        for poly in &world_polys {
            if let Some(c) = polygon_to_sliver_contour(poly, true) {
                out.push(c);
            }
        }
    }
}

#[inline]
pub(super) fn is_sliver_tip(
    two_cos_ang: f64,
    opp_sq: f64,
    two_cos_threshold: f64,
    width_tol_sq: f64,
    collinear_eps: f64,
) -> bool {
    two_cos_ang > two_cos_threshold && (2.0 - two_cos_ang) > collinear_eps && opp_sq > width_tol_sq
}

#[inline]
fn find_distant_vertex(
    contour: &[IntPoint<i64>],
    start_idx: usize,
    forward: bool,
) -> Option<usize> {
    let n = contour.len();
    let pt = contour[start_idx];
    for step in 1..n {
        let idx = if forward {
            (start_idx + step) % n
        } else {
            (start_idx + n - step) % n
        };
        let dx = (contour[idx].x - pt.x).abs();
        let dy = (contour[idx].y - pt.y).abs();
        if dx.max(dy) >= SLIVER_MIN_LENGTH_NM {
            return Some(idx);
        }
    }
    None
}

/// Full-copper per-layer **Copper Sliver** check using `i_overlay` (ADR-0022, KiCad 10 parity).
///
/// Unions all copper items per valid layer (filled zones, tracks, pads, flashed vias, and
/// **Copper Graphics**) with 16-segment `ARC_LOW_DEF` curve polygonization, then walks each
/// unioned contour (CCW outer boundaries and CW interior holes, excluding **Keyhole Seam**
/// artifacts via `i_overlay`'s OGC decomposition) with `ptCount > 5` and flags outward-pointing
/// convex copper tips matching KiCad 10's `kicad_advanced` defaults (`angle < 20.0°`,
/// chord `> 0.08 mm`, vertex-skip `L_inf >= 0.0008 mm`).
pub(crate) fn check_copper_slivers(
    ctx: &DrcContext<'_>,
    indexed_zones: &[IndexedZonePoly<'_>],
    violations: &mut Vec<DrcViolation>,
) {
    let layer_count = ctx.valid_layers.len();
    if layer_count == 0 {
        return;
    }

    let mut contours_by_layer: Vec<Vec<IntContour<i64>>> = vec![Vec::new(); layer_count];

    // 1. Filled Copper Zones (both Pour and Teardrop): CCW outer + CW holes.
    for za in indexed_zones {
        let l_idx = za.layer_slot as usize;
        let fp = za.indexed.filled_polygon();
        if let Some(outer) = polygon_to_sliver_contour(&fp.outer, true) {
            contours_by_layer[l_idx].push(outer);
            for hole in &fp.holes {
                if let Some(cw_hole) = polygon_to_sliver_contour(hole, false) {
                    contours_by_layer[l_idx].push(cw_hole);
                }
            }
        }
    }

    // 2. Tracks (16-segment round-cap capsules).
    for track in &ctx.solution.tracks {
        let l_slot = ctx.layer_slot_by_id[track.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        if let Some(c) = sliver_capsule(track.start, track.end, track.width.half_f64()) {
            contours_by_layer[l_slot as usize].push(c);
        }
    }

    // 3. Pads (on every valid layer where pad has copper).
    let mut pad_contours = Vec::new();
    for pad in &ctx.board.pads {
        pad_contours.clear();
        let mut built = false;
        for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
            if !pad.layers.contains(layer) {
                continue;
            }
            if !built {
                push_pad_sliver_contours(pad, &mut pad_contours);
                built = true;
            }
            contours_by_layer[l_idx].extend(pad_contours.iter().cloned());
        }
    }

    // 4. Vias (16-segment circles on every valid flashed spanned layer).
    for via in &ctx.solution.vias {
        if ctx.layer_slot_by_id[via.start_layer.0 as usize] == INVALID_LAYER_SLOT
            || ctx.layer_slot_by_id[via.end_layer.0 as usize] == INVALID_LAYER_SLOT
        {
            continue;
        }
        let mut circle: Option<IntContour<i64>> = None;
        for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
            if !via.spans_layer(layer) || !via.is_flashed_on(layer) {
                continue;
            }
            if circle.is_none() {
                circle = sliver_circle(via.position, via.diameter.half_f64());
                if circle.is_none() {
                    break;
                }
            }
            if let Some(ref c) = circle {
                contours_by_layer[l_idx].push(c.clone());
            }
        }
    }

    // 5. Copper Graphics (stroked segments and filled polygons).
    for cg in &ctx.board.copper_graphics {
        let l_slot = ctx.layer_slot_by_id[cg.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        match &cg.shape {
            CopperGraphicShape::Segment { start, end, width } => {
                if let Some(c) = sliver_capsule(*start, *end, width.half_f64()) {
                    contours_by_layer[l_slot as usize].push(c);
                }
            }
            CopperGraphicShape::Polygon(poly) => {
                if let Some(c) = polygon_to_sliver_contour(poly, true) {
                    contours_by_layer[l_slot as usize].push(c);
                }
            }
        }
    }

    let options = IntOverlayOptions {
        preserve_input_collinear: false,
        output_direction: ContourDirection::CounterClockwise,
        preserve_output_collinear: false,
        min_output_area: 1,
        ogc: true,
    };
    let two_cos_threshold = 2.0 * SLIVER_ANGLE_TOLERANCE_DEG.to_radians().cos();
    let width_tol_sq = SLIVER_WIDTH_TOLERANCE_NM * SLIVER_WIDTH_TOLERANCE_NM;
    let collinear_eps = f64::from(f32::EPSILON);

    for (l_idx, contours) in contours_by_layer.iter().enumerate() {
        if contours.is_empty() {
            continue;
        }
        let layer = ctx.valid_layers[l_idx];
        let cap: usize = contours.iter().map(Vec::len).sum();
        let mut overlay = Overlay::new_custom(cap, options, Default::default());
        for c in contours {
            overlay.add_contour(c, ShapeType::Subject);
        }
        let unioned = overlay.overlay(OverlayRule::Subject, FillRule::NonZero);

        for shape in &unioned {
            for contour in shape {
                let n = contour.len();
                if n <= 5 {
                    continue;
                }
                for kk in 0..n {
                    let pt = contour[kk];
                    let Some(prior_i) = find_distant_vertex(contour, kk, false) else {
                        continue;
                    };
                    let Some(after_i) = find_distant_vertex(contour, kk, true) else {
                        continue;
                    };
                    if prior_i == after_i {
                        continue;
                    }

                    let pt_prior = contour[prior_i];
                    let pt_after = contour[after_i];
                    let vp_x = (pt_prior.x - pt.x) as f64;
                    let vp_y = (pt_prior.y - pt.y) as f64;
                    let va_x = (pt_after.x - pt.x) as f64;
                    let va_y = (pt_after.y - pt.y) as f64;

                    // Reject obtuse/right angles (>= 90°).
                    if vp_x * va_x + vp_y * va_y <= 0.0 {
                        continue;
                    }

                    // Require strictly convex outward copper tip (copper lies to the left of both
                    // CCW outer contours and CW interior hole contours):
                    // cross(pt - pt_prior, pt_after - pt) = vp_y * va_x - vp_x * va_y > 0.
                    if vp_y * va_x - vp_x * va_y <= 0.0 {
                        continue;
                    }

                    let arm1 = vp_x * vp_x + vp_y * vp_y;
                    let arm2 = va_x * va_x + va_y * va_y;
                    let denom = arm1.sqrt() * arm2.sqrt();
                    if denom <= 0.0 {
                        continue;
                    }
                    let opp_x = (pt_after.x - pt_prior.x) as f64;
                    let opp_y = (pt_after.y - pt_prior.y) as f64;
                    let opp = opp_x * opp_x + opp_y * opp_y;
                    let two_cos_ang = ((opp - arm1 - arm2) / denom).abs();

                    if is_sliver_tip(
                        two_cos_ang,
                        opp,
                        two_cos_threshold,
                        width_tol_sq,
                        collinear_eps,
                    ) {
                        let angle_deg = (two_cos_ang * 0.5).clamp(-1.0, 1.0).acos().to_degrees();
                        let angle_mdeg = (angle_deg * 1000.0).round() as u32;
                        let chord_nm = opp.sqrt().round() as i64;
                        violations.push(DrcViolation {
                            severity: Severity::Warning,
                            kind: ViolationKind::CopperSliver {
                                layer,
                                angle_mdeg,
                                chord_nm,
                            },
                            location: Point::nm(pt.x, pt.y),
                            message: format!(
                                "copper sliver on {} (angle {:.2}°, chord {:.3}mm)",
                                layer,
                                angle_deg,
                                chord_nm as f64 / 1e6
                            ),
                        });
                    }
                }
            }
        }
    }
}
