use std::cmp::Reverse;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{ContourDirection, IntOverlayOptions, Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::IntContour;
use pcb_core::connectivity::{
    CONTACT_EPS_NM, pad_connectivity_bbox, pad_touches_track, pad_touches_zone_poly,
};
use pcb_core::distance::{
    indexed_filled_polygon_overlaps_keepout_nm,
    indexed_filled_polygon_to_board_margin_closest_within_nm,
    indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm,
    indexed_filled_polygon_to_indexed_polygon_closest_within_nm,
    pad_drill_to_indexed_filled_polygon_closest_within_nm,
    pad_drill_to_indexed_polygon_closest_within_nm,
    pad_to_indexed_filled_polygon_closest_within_nm, pad_to_indexed_polygon_closest_within_nm,
    point_to_indexed_filled_polygon_closest_within_nm,
    segment_to_indexed_filled_polygon_closest_within_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedPolygon};
use pcb_core::{
    CopperGraphicShape, DrillShape, FilledZoneKind, LayerRole, NetId, Nm, Pad, PadConnection,
    PadShape, Point, Rect, Segment, ZoneOutline,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::checks::{
    is_barrel_only_on_layer, push_barrel_only_clearance, push_barrel_only_item_clearance,
    via_has_flashed_ring,
};
use crate::spatial::IndexedZonePoly;
use crate::{
    CLEARANCE_EPS_NM, DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity,
    ViolationKind, ZONE_KEEPOUT_EPS_NM, flush_sorted_violations, is_clearance_violation,
};

#[inline]
fn expand_zone_clearance_bbox(bbox: Rect, clearance_nm: i64) -> Rect {
    bbox.expand(Nm(clearance_nm.max(0) + 2))
}

#[inline]
fn zone_query_threshold(radius_nm: f64, clearance_nm: f64) -> f64 {
    (radius_nm + clearance_nm).max(0.0)
}

#[inline]
fn offset_along_normal(p: Point, normal: (f64, f64), delta_nm: f64) -> Point {
    Point::nm(
        p.x.0 + (delta_nm * normal.0).round() as i64,
        p.y.0 + (delta_nm * normal.1).round() as i64,
    )
}

/// Edge-to-edge clearance and midpoint witness from a filled zone polygon to `pad`'s drill barrel
/// (`Circle` or rotated `Oval`), returning `Some` only when within `max_clearance_nm`.
#[inline]
fn zone_to_pad_drill_clearance(
    pad: &Pad,
    zone: &pcb_core::spatial::IndexedFilledPolygon<'_>,
    max_clearance_nm: f64,
) -> Option<(f64, Point)> {
    match pad.drill? {
        DrillShape::Circle(d) => {
            let drill_r = d.half_f64();
            point_to_indexed_filled_polygon_closest_within_nm(
                pad.position,
                zone,
                (drill_r + max_clearance_nm).max(0.0),
            )
            .map(|cp| (cp.distance_nm - drill_r, cp.midpoint()))
        }
        DrillShape::Oval { .. } => pad_drill_to_indexed_filled_polygon_closest_within_nm(
            pad,
            zone,
            max_clearance_nm.max(0.0),
        )
        .map(|cp| (cp.distance_nm, cp.midpoint())),
    }
}

pub(crate) fn check_filled_zones(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_layer_slots: &[u16],
    zone_poly_ranges: &[(usize, usize)],
    violations: &mut Vec<DrcViolation>,
) -> Vec<AabbTree> {
    let DrcContext {
        board,
        solution,
        net_index,
        valid_layers,
        keepout_trees,
        copper_graphic_trees,
        copper_graphic_indexed,
        outline_indexed,
        cutout_indexed,
        ..
    } = ctx;
    let board = *board;
    let solution = *solution;
    let layer_count = valid_layers.len();
    let LayerFeatureTrees {
        track_trees,
        pad_trees,
        via_trees,
    } = feature_trees;
    let mut hit_indices: Vec<u32> = Vec::new();
    let mut item_violations: Vec<(u32, DrcViolation)> = Vec::new();

    // 7. Filled copper zone checks: InvalidLayer, BoardEdge, Keepout, and foreign clearances.
    if !solution.zones.is_empty() {
        let mut zone_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
        for (flat_i, za) in indexed_zones.iter().enumerate() {
            let excess = net_index.zone_excess_clearance(za.net, za.clearance);
            zone_entries_by_layer[za.layer_slot as usize].push(AabbEntry {
                bbox: za.bbox.expand(excess),
                index: flat_i as u32,
            });
        }
        let zone_trees: Vec<AabbTree> = zone_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();

        let req_edge = board.rules.edge_clearance.0;

        // 7a. Per-zone layer validation + per-island BoardEdge and Keepout checks.
        for (zi, zone) in solution.zones.iter().enumerate() {
            if zone_layer_slots[zi] == INVALID_LAYER_SLOT {
                let label = format!("zone#{zi}({})", zone.net);
                let loc = zone
                    .polygons
                    .iter()
                    .find_map(|p| p.outer.vertices.first().copied())
                    .unwrap_or_default();
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::InvalidLayer {
                        layer: zone.layer,
                        item: label.clone(),
                    },
                    location: loc,
                    message: format!("{label} references non-existent layer {}", zone.layer),
                });
                continue;
            }
            let (start, end) = zone_poly_ranges[zi];
            for za in &indexed_zones[start..end] {
                let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);

                // Board edge & cutout clearance (hole-aware and Jordan-complete).
                if let Some(margin) = indexed_filled_polygon_to_board_margin_closest_within_nm(
                    &za.indexed,
                    board,
                    outline_indexed.as_ref(),
                    cutout_indexed,
                    req_edge as f64,
                ) && margin.margin_nm + CLEARANCE_EPS_NM < req_edge as f64
                {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::BoardEdge {
                            actual_nm: margin.margin_nm.round() as i64,
                            required_nm: req_edge,
                            layer: za.layer,
                            item: label.clone(),
                        },
                        location: margin.boundary_point,
                        message: format!(
                            "{label} edge margin {:.3}mm < required {:.3}mm",
                            margin.margin_nm / 1e6,
                            req_edge as f64 / 1e6
                        ),
                    });
                }

                // Keepout checks via 10 nm eroded-interior overlap (ADR-0002, hole-aware).
                keepout_trees[za.layer_slot as usize].query(za.bbox, |ki| hit_indices.push(ki));
                if hit_indices.len() > 1 {
                    hit_indices.sort_unstable();
                }
                for &ki in &hit_indices {
                    let ko = &board.keepouts[ki as usize];
                    let restricted = match za.kind {
                        pcb_core::FilledZoneKind::Pour => ko.restrictions.copper_pours,
                        pcb_core::FilledZoneKind::Teardrop => ko.restrictions.tracks,
                    };
                    if !restricted || !za.bbox.intersects(ko.rect) {
                        continue;
                    }
                    if let Some(hit_pt) = indexed_filled_polygon_overlaps_keepout_nm(
                        &za.indexed,
                        ko,
                        ZONE_KEEPOUT_EPS_NM,
                    ) {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Keepout {
                                layer: za.layer,
                                keepout: ko.name.clone(),
                                item: label.clone(),
                            },
                            location: hit_pt,
                            message: format!("{label} violates keepout '{}'", ko.name),
                        });
                    }
                }
                hit_indices.clear();
            }
        }

        // 7b. Zone-to-Track clearances (different nets, same layer).
        for za in indexed_zones {
            let z_clr = net_index.zone_clearance(za.net, za.clearance);
            let z_bb = expand_zone_clearance_bbox(za.bbox, z_clr.0);
            let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
            track_trees[za.layer_slot as usize].query(z_bb, |ti_u32| {
                let ti = ti_u32 as usize;
                let track = &solution.tracks[ti];
                if za.net == track.net {
                    return;
                }
                let req = net_index
                    .effective_clearance(Some(za.net), Some(track.net))
                    .max(za.clearance.unwrap_or(Nm::ZERO))
                    .0 as f64;
                let half_w = track.width.half_f64();
                if let Some(cp) = segment_to_indexed_filled_polygon_closest_within_nm(
                    track.segment(),
                    &za.indexed,
                    (half_w + req).max(0.0),
                ) {
                    let actual = cp.distance_nm - half_w;
                    if actual + CLEARANCE_EPS_NM < req {
                        item_violations.push((
                            ti_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::Clearance {
                                    actual_nm: actual.round() as i64,
                                    required_nm: req.round() as i64,
                                    layer: za.layer,
                                    item_a: label.clone(),
                                    item_b: format!("track#{ti}({})", track.net),
                                },
                                location: cp.midpoint(),
                                message: format!(
                                    "{label} / track#{ti}({}) clearance {:.3}mm < {:.3}mm on {}",
                                    track.net,
                                    actual / 1e6,
                                    req / 1e6,
                                    za.layer
                                ),
                            },
                        ));
                    }
                }
            });
            flush_sorted_violations(&mut item_violations, violations);
        }

        // 7c. Zone-to-Pad clearances & Hole-to-Copper clearances (foreign, unconnected, and NPTH pads).
        let min_hole_clr = board.rules.effective_min_hole_clearance();
        let min_hole_clr_f64 = min_hole_clr.0 as f64;
        for za in indexed_zones {
            let z_clr = net_index
                .zone_clearance(za.net, za.clearance)
                .max(min_hole_clr);
            let z_bb = expand_zone_clearance_bbox(za.bbox, z_clr.0);
            let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
            pad_trees[za.layer_slot as usize].query(z_bb, |pi_u32| {
                let pi = pi_u32 as usize;
                let pad = &board.pads[pi];
                if pad.net == Some(za.net) {
                    return;
                }
                let copper_req = board
                    .effective_pad_zone_clearance(pad, za.net, za.clearance)
                    .0 as f64;
                if is_barrel_only_on_layer(pad, za.layer) {
                    let combined_req = copper_req.max(min_hole_clr_f64);
                    if let Some((actual, loc)) =
                        zone_to_pad_drill_clearance(pad, &za.indexed, combined_req)
                    {
                        push_barrel_only_clearance(
                            pi_u32,
                            actual,
                            copper_req,
                            min_hole_clr_f64,
                            za.layer,
                            label.clone(),
                            &pad.name,
                            loc,
                            &mut item_violations,
                        );
                    }
                    return;
                }
                if !pad.layers.contains(za.layer) {
                    return;
                }
                if let Some(cp) = pad_to_indexed_filled_polygon_closest_within_nm(
                    pad,
                    &za.indexed,
                    copper_req.max(0.0),
                ) {
                    let actual_cu = cp.distance_nm;
                    if is_clearance_violation(actual_cu, copper_req) {
                        item_violations.push((
                            pi_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::Clearance {
                                    actual_nm: actual_cu.round() as i64,
                                    required_nm: copper_req.round() as i64,
                                    layer: za.layer,
                                    item_a: label.clone(),
                                    item_b: format!("pad({})", pad.name),
                                },
                                location: cp.midpoint(),
                                message: format!(
                                    "{label} / pad {} clearance {:.3}mm < {:.3}mm on {}",
                                    pad.name,
                                    actual_cu / 1e6,
                                    copper_req / 1e6,
                                    za.layer
                                ),
                            },
                        ));
                    }
                }
                if min_hole_clr_f64 > 0.0
                    && let Some((actual_hole, loc)) =
                        zone_to_pad_drill_clearance(pad, &za.indexed, min_hole_clr_f64)
                    && is_clearance_violation(actual_hole, min_hole_clr_f64)
                {
                    item_violations.push((
                        pi_u32,
                        DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual_hole.round() as i64,
                                required_nm: min_hole_clr.0,
                                layer: za.layer,
                                item_a: label.clone(),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "{label} / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                pad.name,
                                actual_hole / 1e6,
                                min_hole_clr_f64 / 1e6,
                                za.layer
                            ),
                        },
                    ));
                }
            });
            flush_sorted_violations(&mut item_violations, violations);
        }

        // 7d. Zone-to-Via clearances & Hole-to-Copper clearances (different nets, shared layer).
        for za in indexed_zones {
            let z_clr = net_index
                .zone_clearance(za.net, za.clearance)
                .max(min_hole_clr);
            let z_bb = expand_zone_clearance_bbox(za.bbox, z_clr.0);
            let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
            via_trees[za.layer_slot as usize].query(z_bb, |vi_u32| {
                let vi = vi_u32 as usize;
                let via = &solution.vias[vi];
                if za.net == via.net {
                    return;
                }
                let req = net_index
                    .effective_clearance(Some(za.net), Some(via.net))
                    .max(za.clearance.unwrap_or(Nm::ZERO))
                    .0 as f64;
                let drill_r = via.drill.half_f64();
                if !via_has_flashed_ring(via, za.layer) {
                    let max_query_dist =
                        zone_query_threshold(drill_r, req.max(min_hole_clr_f64));
                    if let Some(cp) = point_to_indexed_filled_polygon_closest_within_nm(
                        via.position,
                        &za.indexed,
                        max_query_dist,
                    ) {
                        let actual = cp.distance_nm - drill_r;
                        push_barrel_only_item_clearance(
                            vi_u32,
                            actual,
                            req,
                            min_hole_clr_f64,
                            za.layer,
                            || label.clone(),
                            || format!("via#{vi}({})", via.net),
                            || format!("via#{vi}({})", via.net),
                            cp.midpoint(),
                            &mut item_violations,
                        );
                    }
                    return;
                }
                let half_d = via.diameter.half_f64();
                let max_query_dist = zone_query_threshold(half_d, req)
                    .max(zone_query_threshold(drill_r, min_hole_clr_f64));
                if let Some(cp) = point_to_indexed_filled_polygon_closest_within_nm(
                    via.position,
                    &za.indexed,
                    max_query_dist,
                ) {
                    let actual = cp.distance_nm - half_d;
                    if is_clearance_violation(actual, req) {
                        item_violations.push((
                            vi_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::Clearance {
                                    actual_nm: actual.round() as i64,
                                    required_nm: req.round() as i64,
                                    layer: za.layer,
                                    item_a: label.clone(),
                                    item_b: format!("via#{vi}({})", via.net),
                                },
                                location: cp.midpoint(),
                                message: format!(
                                    "{label} / via#{vi}({}) clearance {:.3}mm < {:.3}mm on {}",
                                    via.net,
                                    actual / 1e6,
                                    req / 1e6,
                                    za.layer
                                ),
                            },
                        ));
                    }
                    if min_hole_clr_f64 > 0.0 {
                        let actual_hole = cp.distance_nm - drill_r;
                        if is_clearance_violation(actual_hole, min_hole_clr_f64) {
                            item_violations.push((
                                vi_u32,
                                DrcViolation {
                                    severity: Severity::Error,
                                    kind: ViolationKind::HoleClearance {
                                        actual_nm: actual_hole.round() as i64,
                                        required_nm: min_hole_clr.0,
                                        layer: za.layer,
                                        item_a: label.clone(),
                                        item_b: format!("via#{vi}({})", via.net),
                                    },
                                    location: cp.midpoint(),
                                    message: format!(
                                        "{label} / via#{vi}({}) hole clearance {:.3}mm < {:.3}mm on {}",
                                        via.net,
                                        actual_hole / 1e6,
                                        min_hole_clr_f64 / 1e6,
                                        za.layer
                                    ),
                                },
                            ));
                        }
                    }
                }
            });
            flush_sorted_violations(&mut item_violations, violations);
        }

        // 7e. Zone-to-Zone clearances (different nets, same layer, flat_a < flat_b).
        for (flat_a, za) in indexed_zones.iter().enumerate() {
            let z_clr = net_index.zone_clearance(za.net, za.clearance);
            let z_bb = expand_zone_clearance_bbox(za.bbox, z_clr.0);
            let label_a = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
            zone_trees[za.layer_slot as usize].query(z_bb, |flat_b_u32| {
                let flat_b = flat_b_u32 as usize;
                if flat_b <= flat_a {
                    return;
                }
                let zb = &indexed_zones[flat_b];
                if za.net == zb.net {
                    return;
                }
                let req = net_index
                    .effective_clearance(Some(za.net), Some(zb.net))
                    .max(za.clearance.unwrap_or(Nm::ZERO))
                    .max(zb.clearance.unwrap_or(Nm::ZERO))
                    .0 as f64;
                if let Some(cp) = indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm(
                    &za.indexed,
                    &zb.indexed,
                    req.max(0.0),
                ) {
                    let actual = cp.distance_nm;
                    if is_clearance_violation(actual, req) {
                        let label_b = format!("zone#{}[{}]({})", zb.zone_idx, zb.poly_idx, zb.net);
                        item_violations.push((
                            flat_b_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::Clearance {
                                    actual_nm: actual.round() as i64,
                                    required_nm: req.round() as i64,
                                    layer: za.layer,
                                    item_a: label_a.clone(),
                                    item_b: label_b.clone(),
                                },
                                location: cp.midpoint(),
                                message: format!(
                                    "{label_a} / {label_b} clearance {:.3}mm < {:.3}mm on {}",
                                    actual / 1e6,
                                    req / 1e6,
                                    za.layer
                                ),
                            },
                        ));
                    }
                }
            });
            flush_sorted_violations(&mut item_violations, violations);
        }

        // 7e2. Zone-to-CopperGraphic clearances (netless foreign copper, same layer).
        if !board.copper_graphics.is_empty() {
            for za in indexed_zones {
                let req_nm = net_index
                    .effective_clearance(Some(za.net), None)
                    .max(za.clearance.unwrap_or(Nm::ZERO));
                let req = req_nm.0 as f64;
                let z_bb = expand_zone_clearance_bbox(za.bbox, req_nm.0);
                let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
                copper_graphic_trees[za.layer_slot as usize].query(z_bb, |cgi_u32| {
                    let cgi = cgi_u32 as usize;
                    let cg = &board.copper_graphics[cgi];
                    let (actual, loc) = match &cg.shape {
                        CopperGraphicShape::Segment { start, end, width } => {
                            let cg_half = width.half_f64();
                            let Some(cp) = segment_to_indexed_filled_polygon_closest_within_nm(
                                Segment::new(*start, *end),
                                &za.indexed,
                                zone_query_threshold(cg_half, req),
                            ) else {
                                return;
                            };
                            (cp.distance_nm - cg_half, cp.midpoint())
                        }
                        CopperGraphicShape::Polygon(_) => {
                            let Some(ipoly) = copper_graphic_indexed[cgi].as_ref() else {
                                return;
                            };
                            let Some(cp) =
                                indexed_filled_polygon_to_indexed_polygon_closest_within_nm(
                                    &za.indexed,
                                    ipoly,
                                    req.max(0.0),
                                )
                            else {
                                return;
                            };
                            (cp.distance_nm, cp.midpoint())
                        }
                    };
                    if is_clearance_violation(actual, req) {
                        item_violations.push((
                            cgi_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::Clearance {
                                    actual_nm: actual.round() as i64,
                                    required_nm: req_nm.0,
                                    layer: za.layer,
                                    item_a: label.clone(),
                                    item_b: format!("copper_graphic#{cgi}"),
                                },
                                location: loc,
                                message: format!(
                                    "{label} / copper_graphic#{cgi} clearance {:.3}mm < {:.3}mm on {}",
                                    actual / 1e6,
                                    req / 1e6,
                                    za.layer
                                ),
                            },
                        ));
                    }
                });
                flush_sorted_violations(&mut item_violations, violations);
            }
        }

        // 7f. Starved Thermal Relief verification (zero-dependency mid-gap ring-crossing).
        if !board.zones.is_empty() {
            check_starved_thermals(ctx, feature_trees, indexed_zones, violations);
        }

        // 7g. Adjacent Reference Plane return-path diagnostics (ADR-0022).
        check_reference_planes(ctx, feature_trees, indexed_zones, violations);

        zone_trees
    } else {
        Vec::new()
    }
}

/// Fixed 16-segment curve approximation matching KiCad 10's `ARC_LOW_DEF` (`22.5°` per step).
const SLIVER_ARC_SEGMENTS: usize = 16;

/// KiCad 10 `kicad_advanced` default `DRCSliverAngleTolerance` (`20.0°`).
const SLIVER_ANGLE_TOLERANCE_DEG: f64 = 20.0;

/// KiCad 10 `kicad_advanced` default `DRCSliverWidthTolerance` (`0.08 mm` = `80_000 nm`).
const SLIVER_WIDTH_TOLERANCE_NM: f64 = 80_000.0;

/// KiCad 10 `kicad_advanced` default `DRCSliverMinimumLength` (`0.0008 mm` = `800 nm`).
const SLIVER_MIN_LENGTH_NM: i64 = 800;

/// Safe inclusive coordinate bounds for `i_overlay`'s `i64` engine (`±2^62 nm`).
const SLIVER_MIN_SAFE_COORD_NM: i64 = -(1_i64 << 62);
const SLIVER_MAX_SAFE_COORD_NM: i64 = (1_i64 << 62) - 1;

#[inline]
fn contour_in_safe_range(contour: &[IntPoint<i64>]) -> bool {
    contour.iter().all(|p| {
        (SLIVER_MIN_SAFE_COORD_NM..=SLIVER_MAX_SAFE_COORD_NM).contains(&p.x)
            && (SLIVER_MIN_SAFE_COORD_NM..=SLIVER_MAX_SAFE_COORD_NM).contains(&p.y)
    })
}

fn push_dedup_point(pts: &mut Vec<IntPoint<i64>>, pt: IntPoint<i64>) {
    if pts.last().copied() != Some(pt) {
        pts.push(pt);
    }
}

fn finalize_contour(mut pts: Vec<IntPoint<i64>>) -> Option<IntContour<i64>> {
    if let Some(&first) = pts.first() {
        while pts.last() == Some(&first) {
            pts.pop();
        }
    }
    if pts.len() < 3 || !contour_in_safe_range(&pts) {
        return None;
    }
    Some(pts)
}

fn sliver_circle(center: Point, radius_nm: f64) -> Option<IntContour<i64>> {
    if !radius_nm.is_finite() || radius_nm <= 0.0 {
        return None;
    }
    let step = TAU / (SLIVER_ARC_SEGMENTS as f64);
    let mut pts = Vec::with_capacity(SLIVER_ARC_SEGMENTS);
    for k in 0..SLIVER_ARC_SEGMENTS {
        let angle = (k as f64) * step;
        let x = center
            .x
            .0
            .saturating_add((radius_nm * angle.cos()).round() as i64);
        let y = center
            .y
            .0
            .saturating_add((radius_nm * angle.sin()).round() as i64);
        push_dedup_point(&mut pts, IntPoint::new(x, y));
    }
    finalize_contour(pts)
}

fn sliver_capsule(a: Point, b: Point, radius_nm: f64) -> Option<IntContour<i64>> {
    if !radius_nm.is_finite() || radius_nm <= 0.0 {
        return None;
    }
    let dx = (b.x.0 - a.x.0) as f64;
    let dy = (b.y.0 - a.y.0) as f64;
    let len = dx.hypot(dy);
    if len == 0.0 {
        return sliver_circle(a, radius_nm);
    }
    let ux = dx / len;
    let uy = dy / len;
    let nx = -uy;
    let ny = ux;

    let half_n = SLIVER_ARC_SEGMENTS / 2;
    let step = PI / (half_n as f64);
    let mut pts = Vec::with_capacity(SLIVER_ARC_SEGMENTS + 2);

    // Semicircle caps around `b` (-pi/2..=+pi/2) and `a` (+pi/2..=+3*pi/2), inclusive of exact
    // tangent points.
    for (center, base_angle) in [(b, -FRAC_PI_2), (a, FRAC_PI_2)] {
        for k in 0..=half_n {
            let alpha = base_angle + (k as f64) * step;
            let ca = alpha.cos();
            let sa = alpha.sin();
            let ox = radius_nm * (ca * ux + sa * nx);
            let oy = radius_nm * (ca * uy + sa * ny);
            push_dedup_point(
                &mut pts,
                IntPoint::new(
                    center.x.0.saturating_add(ox.round() as i64),
                    center.y.0.saturating_add(oy.round() as i64),
                ),
            );
        }
    }
    finalize_contour(pts)
}

fn sliver_round_rect(
    center: Point,
    rotation_rad: f64,
    width: i64,
    height: i64,
    corner_radius: i64,
) -> Option<IntContour<i64>> {
    if width <= 0 || height <= 0 {
        return None;
    }
    let cos_r = rotation_rad.cos();
    let sin_r = rotation_rad.sin();
    let to_world = |lx: f64, ly: f64| -> IntPoint<i64> {
        let wx = lx * cos_r - ly * sin_r;
        let wy = lx * sin_r + ly * cos_r;
        IntPoint::new(
            center.x.0.saturating_add(wx.round() as i64),
            center.y.0.saturating_add(wy.round() as i64),
        )
    };

    let hw = (width as f64) * 0.5;
    let hh = (height as f64) * 0.5;
    let rc = (corner_radius as f64).clamp(0.0, hw.min(hh));

    if rc <= 0.0 {
        return finalize_contour(vec![
            to_world(hw, -hh),
            to_world(hw, hh),
            to_world(-hw, hh),
            to_world(-hw, -hh),
        ]);
    }

    let core_hx = (hw - rc).max(0.0);
    let core_hy = (hh - rc).max(0.0);
    let quarter_n = SLIVER_ARC_SEGMENTS / 4;
    let step = FRAC_PI_2 / (quarter_n as f64);
    let corners = [
        (core_hx, core_hy, 0.0),
        (-core_hx, core_hy, FRAC_PI_2),
        (-core_hx, -core_hy, PI),
        (core_hx, -core_hy, 1.5 * PI),
    ];

    let mut pts = Vec::with_capacity(SLIVER_ARC_SEGMENTS + 4);
    for (cx, cy, base_angle) in corners {
        for k in 0..=quarter_n {
            let alpha = base_angle + (k as f64) * step;
            let lx = cx + rc * alpha.cos();
            let ly = cy + rc * alpha.sin();
            push_dedup_point(&mut pts, to_world(lx, ly));
        }
    }
    finalize_contour(pts)
}

fn sliver_oval(
    center: Point,
    rotation_rad: f64,
    width: i64,
    height: i64,
) -> Option<IntContour<i64>> {
    let cos_r = rotation_rad.cos();
    let sin_r = rotation_rad.sin();
    let (half_span_x, half_span_y, minor) = match width.cmp(&height) {
        std::cmp::Ordering::Equal => return sliver_circle(center, (width as f64) * 0.5),
        std::cmp::Ordering::Greater => (((width - height) as f64) * 0.5, 0.0, height),
        std::cmp::Ordering::Less => (0.0, ((height - width) as f64) * 0.5, width),
    };
    let rx = half_span_x * cos_r - half_span_y * sin_r;
    let ry = half_span_x * sin_r + half_span_y * cos_r;
    let a = Point::nm(
        center.x.0.saturating_sub(rx.round() as i64),
        center.y.0.saturating_sub(ry.round() as i64),
    );
    let b = Point::nm(
        center.x.0.saturating_add(rx.round() as i64),
        center.y.0.saturating_add(ry.round() as i64),
    );
    sliver_capsule(a, b, (minor as f64) * 0.5)
}

fn polygon_to_sliver_contour(poly: &pcb_core::Polygon, want_ccw: bool) -> Option<IntContour<i64>> {
    let is_ccw = match poly.twice_signed_area_i128().cmp(&0) {
        std::cmp::Ordering::Greater => true,
        std::cmp::Ordering::Less => false,
        std::cmp::Ordering::Equal => return None,
    };
    let pts: IntContour<i64> = if is_ccw == want_ccw {
        poly.vertices
            .iter()
            .map(|p| IntPoint::new(p.x.0, p.y.0))
            .collect()
    } else {
        poly.vertices
            .iter()
            .rev()
            .map(|p| IntPoint::new(p.x.0, p.y.0))
            .collect()
    };
    if pts.len() < 3 || !contour_in_safe_range(&pts) {
        return None;
    }
    Some(pts)
}

fn push_pad_sliver_contours(pad: &Pad, out: &mut Vec<IntContour<i64>>) {
    let center = pad.copper_center();
    match &pad.shape {
        PadShape::Circle { diameter } => {
            if let Some(c) = sliver_circle(center, diameter.half_f64()) {
                out.push(c);
            }
        }
        PadShape::Rect { width, height } => {
            if let Some(c) = sliver_round_rect(center, pad.rotation_rad(), width.0, height.0, 0) {
                out.push(c);
            }
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => {
            if let Some(c) = sliver_round_rect(
                center,
                pad.rotation_rad(),
                width.0,
                height.0,
                corner_radius.0,
            ) {
                out.push(c);
            }
        }
        PadShape::Oval { width, height } => {
            if let Some(c) = sliver_oval(center, pad.rotation_rad(), width.0, height.0) {
                out.push(c);
            }
        }
        PadShape::Polygons(_) => {
            if let Some(world_polys) = pad.world_polygons() {
                for poly in &world_polys {
                    if let Some(c) = polygon_to_sliver_contour(poly, true) {
                        out.push(c);
                    }
                }
            }
        }
    }
}

#[inline]
fn is_sliver_tip(
    two_cos_ang: f64,
    opp_sq: f64,
    two_cos_threshold: f64,
    width_tol_sq: f64,
    collinear_eps: f64,
) -> bool {
    two_cos_ang > two_cos_threshold && (2.0 - two_cos_ang) > collinear_eps && opp_sq > width_tol_sq
}

#[inline]
fn thermal_ring_sample_count(perimeter: f64, min_spoke_width: f64) -> usize {
    let step_nm = (min_spoke_width / 8.0).clamp(5_000.0, 25_000.0);
    ((perimeter / step_nm).ceil() as usize).clamp(128, 1024)
}

#[inline]
fn is_spoke_too_narrow(eff_width_nm: f64, min_spoke_width: f64) -> bool {
    eff_width_nm + SPOKE_WIDTH_TOL_NM < min_spoke_width
}

#[inline]
fn antipad_query_expand(margin_nm: i64) -> Nm {
    Nm(margin_nm + 1)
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

/// Tolerance (in nm) applied to the measured mid-gap spoke chord width against `min_thickness`
/// to absorb discrete polygon vertex rounding and arc tessellation jitter.
const SPOKE_WIDTH_TOL_NM: f64 = 2_000.0;

struct IndexedZoneOutline<'a> {
    priority: u32,
    zone_index: usize,
    zone: &'a ZoneOutline,
    indexed: IndexedPolygon<'a>,
    bbox: Rect,
}

fn check_starved_thermals(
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
struct PadOffsetRing {
    cx: f64,
    cy: f64,
    cos_r: f64,
    sin_r: f64,
    inner_hx: f64,
    inner_hy: f64,
    base_r: f64,
}

impl PadOffsetRing {
    fn from_pad(pad: &Pad) -> Self {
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
    fn perimeter(&self, offset_nm: f64) -> f64 {
        let r = self.base_r + offset_nm;
        4.0 * self.inner_hx + 4.0 * self.inner_hy + TAU * r
    }

    /// Evaluate the world `(Point, outward_unit_normal)` at normalized parameter `u ∈ [0, 1)`
    /// along the ring at outward offset `offset_nm`.
    fn point_and_normal(&self, u: f64, offset_nm: f64) -> (Point, (f64, f64)) {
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

        let (lx, ly, lnx, lny) = if s < b1 {
            // Bottom straight edge: (-inner_hx -> +inner_hx, -(inner_hy + r)), normal (0, -1)
            (-self.inner_hx + s, -(self.inner_hy + r), 0.0, -1.0)
        } else if s < b2 {
            // Bottom-right corner arc: angle -pi/2 -> 0
            let ang = -FRAC_PI_2 + (s - b1) / r;
            let (sa, ca) = ang.sin_cos();
            (self.inner_hx + r * ca, -self.inner_hy + r * sa, ca, sa)
        } else if s < b3 {
            // Right straight edge: (+(inner_hx + r), -inner_hy -> +inner_hy), normal (1, 0)
            (self.inner_hx + r, -self.inner_hy + (s - b2), 1.0, 0.0)
        } else if s < b4 {
            // Top-right corner arc: angle 0 -> pi/2
            let ang = (s - b3) / r;
            let (sa, ca) = ang.sin_cos();
            (self.inner_hx + r * ca, self.inner_hy + r * sa, ca, sa)
        } else if s < b5 {
            // Top straight edge: (+inner_hx -> -inner_hx, +(inner_hy + r)), normal (0, 1)
            (self.inner_hx - (s - b4), self.inner_hy + r, 0.0, 1.0)
        } else if s < b6 {
            // Top-left corner arc: angle pi/2 -> pi
            let ang = FRAC_PI_2 + (s - b5) / r;
            let (sa, ca) = ang.sin_cos();
            (-self.inner_hx + r * ca, self.inner_hy + r * sa, ca, sa)
        } else if s < b7 {
            // Left straight edge: (-(inner_hx + r), +inner_hy -> -inner_hy), normal (-1, 0)
            (-(self.inner_hx + r), self.inner_hy - (s - b6), -1.0, 0.0)
        } else {
            // Bottom-left corner arc: angle pi -> 3*pi/2
            let ang = std::f64::consts::PI + ((s - b7) / r).min(FRAC_PI_2);
            let (sa, ca) = ang.sin_cos();
            (-self.inner_hx + r * ca, -self.inner_hy + r * sa, ca, sa)
        };

        let wx = self.cx + lx * self.cos_r - ly * self.sin_r;
        let wy = self.cy + lx * self.sin_r + ly * self.cos_r;
        let wnx = lnx * self.cos_r - lny * self.sin_r;
        let wny = lnx * self.sin_r + lny * self.cos_r;
        (Point::nm(wx.round() as i64, wy.round() as i64), (wnx, wny))
    }
}

fn count_resolved_thermal_spokes(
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

/// Minimum signal track length (0.1 mm) eligible for adjacent **Reference Plane** diagnostics.
const REF_PLANE_MIN_TRACK_LEN_NM: f64 = 100_000.0;
/// Sampling interval (2.0 mm) along signal tracks for adjacent **Reference Plane** checks.
const REF_PLANE_SAMPLE_INTERVAL_NM: f64 = 2_000_000.0;
/// Search radius (0.5 mm) for poured **Reference Plane** copper beneath a signal sample.
const REF_PLANE_SEARCH_RADIUS_NM: f64 = 500_000.0;
/// Minimum via **Anti-Pad** exemption clearance margin (0.2 mm).
const REF_PLANE_MIN_ANTIPAD_MARGIN_NM: i64 = 200_000;
/// Minimum contiguous covered run length (2.0 mm, with 1 nm float tolerance) on each side of a
/// **Split Plane** boundary to emit `ReferencePlaneSplitCrossing`.
const REF_PLANE_MIN_SPLIT_RUN_NM: f64 = 2_000_000.0 - 1.0;
/// Endpoint snapping tolerance (0.001 mm = 1000 nm) for connecting signal segments across junctions.
const REF_PLANE_ENDPOINT_SNAP_NM: i64 = 1_000;

#[derive(Default)]
struct SplitGroup {
    tracks: Vec<SplitTrackSamples>,
    samples: Vec<SplitSample>,
}

struct SplitTrackSamples {
    track_idx: usize,
    step_nm: f64,
    start_sample: usize,
    sample_count: usize,
}

#[derive(Copy, Clone)]
struct SplitSample {
    pt: Point,
    plane_net: Option<NetId>,
}

#[derive(Copy, Clone)]
struct SplitEndpointRef {
    local_track: usize,
    is_end: bool,
    sample_idx: usize,
    pt: Point,
}

struct SplitRunDsu {
    parent: Vec<usize>,
    run_len_nm: Vec<f64>,
}

impl SplitRunDsu {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
            run_len_nm: vec![0.0; n],
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        for _ in 0..self.parent.len() {
            let p = self.parent[x];
            if p == x {
                break;
            }
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union_with_len(&mut self, a: usize, b: usize, edge_len_nm: f64) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            self.run_len_nm[ra] += edge_len_nm;
        } else {
            self.parent[rb] = ra;
            self.run_len_nm[ra] += self.run_len_nm[rb] + edge_len_nm;
        }
    }
}

fn check_reference_planes(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    violations: &mut Vec<DrcViolation>,
) {
    let board = ctx.board;
    let solution = ctx.solution;
    let layer_count = ctx.valid_layers.len();
    if layer_count < 2 {
        return;
    }
    if solution.tracks.is_empty() {
        return;
    }

    // 1. Identify poured reference layers (actual `FilledZoneKind::Pour` coverage, excluding
    //    Teardrops) and build per-layer poured-zone BVHs + max effective zone clearance.
    let mut pour_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut max_zone_clearance_by_layer: Vec<i64> = vec![0; layer_count];
    let mut poured_nets_by_layer: Vec<FxHashSet<NetId>> = vec![FxHashSet::default(); layer_count];
    let mut poured_nets: FxHashSet<NetId> = FxHashSet::default();
    for zo in &board.zones {
        poured_nets.insert(zo.net);
    }
    for (flat_i, za) in indexed_zones.iter().enumerate() {
        if za.kind != FilledZoneKind::Pour {
            continue;
        }
        poured_nets.insert(za.net);
        let l_idx = za.layer_slot as usize;
        poured_nets_by_layer[l_idx].insert(za.net);
        pour_entries_by_layer[l_idx].push(AabbEntry {
            bbox: za.bbox,
            index: flat_i as u32,
        });
        let zc = ctx.net_index.zone_clearance(za.net, za.clearance).0;
        max_zone_clearance_by_layer[l_idx] = max_zone_clearance_by_layer[l_idx].max(zc);
    }

    let poured_layers: Vec<usize> = pour_entries_by_layer
        .iter()
        .enumerate()
        .filter_map(|(idx, entries)| (!entries.is_empty()).then_some(idx))
        .collect();
    if poured_layers.is_empty() {
        return;
    }

    // 2. Map each copper layer to its nearest other poured layer by stackup index adjacency,
    //    breaking ties by `LayerRole::Power` first, then below-layer (`r > s`).
    let mut ref_layer_for: Vec<Option<usize>> = vec![None; layer_count];
    for (s, slot) in ref_layer_for.iter_mut().enumerate() {
        *slot = poured_layers
            .iter()
            .copied()
            .filter(|&r| r != s)
            .min_by_key(|&r| {
                (
                    s.abs_diff(r),
                    board.layers[r].role != LayerRole::Power,
                    Reverse(r),
                )
            });
    }

    let pour_trees: Vec<AabbTree> = pour_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();

    let search_expand = Nm(REF_PLANE_SEARCH_RADIUS_NM.ceil() as i64);

    // Split-plane sample groups keyed by `(signal_net, layer_slot)` — only populated when
    // the mapped reference layer carries >= 2 distinct poured nets.
    let mut split_groups: FxHashMap<(NetId, usize), SplitGroup> = FxHashMap::default();
    let mut split_group_order: Vec<(NetId, usize)> = Vec::new();

    // 3. Sample non-plane signal tracks (length >= 0.1 mm) every <= 2.0 mm.
    for (ti, track) in solution.tracks.iter().enumerate() {
        if poured_nets.contains(&track.net) {
            continue;
        }
        let l_slot = ctx.layer_slot_by_id[track.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let l_idx = l_slot as usize;
        let Some(ref_slot) = ref_layer_for[l_idx] else {
            continue;
        };
        let len_nm = track.length_nm();
        if len_nm < REF_PLANE_MIN_TRACK_LEN_NM {
            continue;
        }

        let n = ((len_nm.ceil() as u64).div_ceil(REF_PLANE_SAMPLE_INTERVAL_NM as u64) as usize + 1)
            .max(2);
        let step_nm = len_nm / (n - 1) as f64;
        let antipad_margin_i64 =
            REF_PLANE_MIN_ANTIPAD_MARGIN_NM.max(max_zone_clearance_by_layer[ref_slot]);
        let antipad_margin_f64 = antipad_margin_i64 as f64;
        let antipad_expand = antipad_query_expand(antipad_margin_i64);
        let is_split_plane = poured_nets_by_layer[ref_slot].len() >= 2;

        let mut void_run_start: Option<Point> = None;
        let mut void_run_end: Point = track.start;
        let mut flush_void_run = |start_pt: Point, end_pt: Point| {
            push_ref_plane_void(
                board,
                ti,
                track.net,
                l_idx,
                ref_slot,
                Point::nm(
                    start_pt.x.0.midpoint(end_pt.x.0),
                    start_pt.y.0.midpoint(end_pt.y.0),
                ),
                violations,
            );
        };

        let (mut split_group, split_start_idx) = if is_split_plane {
            let key = (track.net, l_idx);
            if !split_groups.contains_key(&key) {
                split_group_order.push(key);
            }
            let entry = split_groups.entry(key).or_default();
            let start_idx = entry.samples.len();
            (Some(entry), start_idx)
        } else {
            (None, 0)
        };

        for i in 0..n {
            let t = i as f64 / (n - 1) as f64;
            let pt = Point::nm(
                (track.start.x.0 as f64 + t * (track.end.x.0 - track.start.x.0) as f64).round()
                    as i64,
                (track.start.y.0 as f64 + t * (track.end.y.0 - track.start.y.0) as f64).round()
                    as i64,
            );

            // Check poured reference-plane copper within 0.5 mm (and unique direct net if split plane).
            let mut has_pour = false;
            let mut direct_net: Option<NetId> = None;
            let mut ambiguous_direct = false;
            let query_bb = Rect::new(pt, pt).expand(search_expand);
            let _ = pour_trees[ref_slot].query_while(query_bb, |flat_u32| {
                let za = &indexed_zones[flat_u32 as usize];
                if let Some(cp) = point_to_indexed_filled_polygon_closest_within_nm(
                    pt,
                    &za.indexed,
                    REF_PLANE_SEARCH_RADIUS_NM,
                ) {
                    has_pour = true;
                    if !is_split_plane {
                        return std::ops::ControlFlow::Break(());
                    }
                    if cp.distance_nm <= CLEARANCE_EPS_NM {
                        match direct_net {
                            None => direct_net = Some(za.net),
                            Some(prev) if prev != za.net => ambiguous_direct = true,
                            Some(_) => {}
                        }
                    }
                }
                std::ops::ControlFlow::Continue(())
            });

            if let Some(group) = split_group.as_deref_mut() {
                let plane_net = if ambiguous_direct { None } else { direct_net };
                group.samples.push(SplitSample { pt, plane_net });
            }

            // Via Anti-Pad exemption if no poured copper was found within 0.5 mm.
            let mut antipad_exempt = false;
            if !has_pour {
                let via_query_bb = Rect::new(pt, pt).expand(antipad_expand);
                let _ = feature_trees.via_trees[ref_slot].query_while(via_query_bb, |vi_u32| {
                    let via = &solution.vias[vi_u32 as usize];
                    let via_radius = via.diameter.max(via.drill).half_f64();
                    let thresh = via_radius + antipad_margin_f64;
                    let dx = (pt.x.0 - via.position.x.0) as f64;
                    let dy = (pt.y.0 - via.position.y.0) as f64;
                    if dx * dx + dy * dy <= thresh * thresh {
                        antipad_exempt = true;
                        return std::ops::ControlFlow::Break(());
                    }
                    std::ops::ControlFlow::Continue(())
                });
            }

            let is_void = !has_pour && !antipad_exempt;
            if is_void {
                if void_run_start.is_none() {
                    void_run_start = Some(pt);
                }
                void_run_end = pt;
            } else if let Some(start_pt) = void_run_start.take() {
                flush_void_run(start_pt, void_run_end);
            }
        }
        if let Some(start_pt) = void_run_start {
            flush_void_run(start_pt, void_run_end);
        }

        if let Some(group) = split_group {
            group.tracks.push(SplitTrackSamples {
                track_idx: ti,
                step_nm,
                start_sample: split_start_idx,
                sample_count: n,
            });
        }
    }

    // 4. Detect Split Plane net transitions across contiguous covered runs (>= 2.0 mm on each side).
    for (sig_net, l_idx) in split_group_order {
        let Some(group) = split_groups.get(&(sig_net, l_idx)) else {
            continue;
        };
        let Some(ref_slot) = ref_layer_for[l_idx] else {
            continue;
        };
        detect_split_plane_crossings(board, sig_net, (l_idx, ref_slot), group, violations);
    }
}

fn detect_split_plane_crossings(
    board: &pcb_core::Board,
    sig_net: NetId,
    (l_idx, ref_slot): (usize, usize),
    group: &SplitGroup,
    violations: &mut Vec<DrcViolation>,
) {
    let tracks = &group.tracks;
    let samples = &group.samples;
    let mut dsu = SplitRunDsu::new(samples.len());
    let mut endpoint_buckets: FxHashMap<(i64, i64), Vec<SplitEndpointRef>> = FxHashMap::default();

    for (local_ti, st) in tracks.iter().enumerate() {
        let base = st.start_sample;
        for k in 0..st.sample_count.saturating_sub(1) {
            let u = base + k;
            let v = u + 1;
            if samples[u].plane_net.is_some() && samples[u].plane_net == samples[v].plane_net {
                dsu.union_with_len(u, v, st.step_nm);
            }
        }
        for &(is_end, sample_idx) in &[(false, base), (true, base + st.sample_count - 1)] {
            let pt = samples[sample_idx].pt;
            let cell = (
                pt.x.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
                pt.y.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
            );
            endpoint_buckets
                .entry(cell)
                .or_default()
                .push(SplitEndpointRef {
                    local_track: local_ti,
                    is_end,
                    sample_idx,
                    pt,
                });
        }
    }

    // Connect matching endpoints across tracks within 0.001 mm snap tolerance.
    let mut junctions: Vec<(SplitEndpointRef, SplitEndpointRef)> = Vec::new();
    for (&(cx, cy), bucket) in &endpoint_buckets {
        for &ea in bucket {
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let Some(other_bucket) = endpoint_buckets.get(&(cx + dx, cy + dy)) else {
                        continue;
                    };
                    for &eb in other_bucket {
                        if ea.local_track >= eb.local_track {
                            continue;
                        }
                        if (ea.pt.x.0 - eb.pt.x.0).abs() <= REF_PLANE_ENDPOINT_SNAP_NM
                            && (ea.pt.y.0 - eb.pt.y.0).abs() <= REF_PLANE_ENDPOINT_SNAP_NM
                        {
                            junctions.push((ea, eb));
                            if samples[ea.sample_idx].plane_net.is_some()
                                && samples[ea.sample_idx].plane_net
                                    == samples[eb.sample_idx].plane_net
                            {
                                dsu.union_with_len(ea.sample_idx, eb.sample_idx, 0.0);
                            }
                        }
                    }
                }
            }
        }
    }

    // Evaluate retained samples (contiguous run length >= 2.0 mm) and intra-track crossings.
    let mut track_first_retained: Vec<Option<NetId>> = vec![None; tracks.len()];
    let mut track_last_retained: Vec<Option<NetId>> = vec![None; tracks.len()];

    for (local_ti, st) in tracks.iter().enumerate() {
        let mut prev_retained: Option<(Point, NetId)> = None;
        for k in 0..st.sample_count {
            let u = st.start_sample + k;
            let Some(rnet) = samples[u].plane_net else {
                continue;
            };
            let root = dsu.find(u);
            if dsu.run_len_nm[root] < REF_PLANE_MIN_SPLIT_RUN_NM {
                continue;
            }
            if track_first_retained[local_ti].is_none() {
                track_first_retained[local_ti] = Some(rnet);
            }
            track_last_retained[local_ti] = Some(rnet);
            if let Some((prev_pt, prev_net)) = prev_retained
                && prev_net != rnet
            {
                let loc = Point::nm(
                    prev_pt.x.0.midpoint(samples[u].pt.x.0),
                    prev_pt.y.0.midpoint(samples[u].pt.y.0),
                );
                push_ref_plane_split_crossing(
                    board,
                    st.track_idx,
                    sig_net,
                    (prev_net, rnet),
                    (l_idx, ref_slot),
                    loc,
                    violations,
                );
            }
            prev_retained = Some((samples[u].pt, rnet));
        }
    }

    // Evaluate inter-track junction crossings (e.g. when a vertex lands inside a split gap).
    junctions
        .sort_unstable_by_key(|(ea, eb)| (ea.local_track, eb.local_track, ea.is_end, eb.is_end));
    let mut emitted_junctions: FxHashSet<(i64, i64, NetId, NetId)> = FxHashSet::default();
    let mut adj: Vec<Vec<(usize, bool, Point)>> = vec![Vec::new(); tracks.len()];
    for &(ea, eb) in &junctions {
        let loc = Point::nm(ea.pt.x.0.midpoint(eb.pt.x.0), ea.pt.y.0.midpoint(eb.pt.y.0));
        adj[ea.local_track].push((eb.local_track, eb.is_end, loc));
        adj[eb.local_track].push((ea.local_track, ea.is_end, loc));

        let net_a = if ea.is_end {
            track_last_retained[ea.local_track]
        } else {
            track_first_retained[ea.local_track]
        };
        let net_b = if eb.is_end {
            track_last_retained[eb.local_track]
        } else {
            track_first_retained[eb.local_track]
        };
        let (Some(na), Some(nb)) = (net_a, net_b) else {
            continue;
        };
        if na == nb {
            continue;
        }
        let key = (
            loc.x.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
            loc.y.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
            na.min(nb),
            na.max(nb),
        );
        if emitted_junctions.insert(key) {
            push_ref_plane_split_crossing(
                board,
                tracks[ea.local_track].track_idx,
                sig_net,
                (na, nb),
                (l_idx, ref_slot),
                loc,
                violations,
            );
        }
    }

    // Evaluate crossings bridged by one or more short unretained segments wholly inside a split gap.
    let mut visited_unretained: FxHashSet<usize> = FxHashSet::default();
    let mut queue = std::collections::VecDeque::new();
    for start_ti in 0..tracks.len() {
        if track_first_retained[start_ti].is_some() || !visited_unretained.insert(start_ti) {
            continue;
        }
        queue.clear();
        queue.push_back(start_ti);
        let mut boundary_hits: Vec<(NetId, Point, usize)> = Vec::new();
        while let Some(u) = queue.pop_front() {
            for &(v, v_is_end, j_loc) in &adj[u] {
                if let Some(vnet) = if v_is_end {
                    track_last_retained[v]
                } else {
                    track_first_retained[v]
                } {
                    boundary_hits.push((vnet, j_loc, tracks[u].track_idx));
                } else if visited_unretained.insert(v) {
                    queue.push_back(v);
                }
            }
        }
        if let Some(&(na, pt_a, bridge_ti)) = boundary_hits.first()
            && let Some(&(nb, pt_b, _)) = boundary_hits.iter().find(|&&(net, _, _)| net != na)
        {
            let loc = Point::nm(pt_a.x.0.midpoint(pt_b.x.0), pt_a.y.0.midpoint(pt_b.y.0));
            let key = (
                loc.x.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
                loc.y.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
                na.min(nb),
                na.max(nb),
            );
            if emitted_junctions.insert(key) {
                push_ref_plane_split_crossing(
                    board,
                    bridge_ti,
                    sig_net,
                    (na, nb),
                    (l_idx, ref_slot),
                    loc,
                    violations,
                );
            }
        }
    }
}

fn push_ref_plane_split_crossing(
    board: &pcb_core::Board,
    track_idx: usize,
    net: NetId,
    (ref_net_a, ref_net_b): (NetId, NetId),
    (l_slot, ref_slot): (usize, usize),
    loc: Point,
    violations: &mut Vec<DrcViolation>,
) {
    let label = format!("track#{track_idx}({net})");
    let layer = board.layers[l_slot].id;
    let reference_layer = board.layers[ref_slot].id;
    violations.push(DrcViolation {
        severity: Severity::Warning,
        kind: ViolationKind::ReferencePlaneSplitCrossing {
            layer,
            reference_layer,
            net,
            ref_net_a,
            ref_net_b,
            item: label.clone(),
        },
        location: loc,
        message: format!(
            "{label} on {} crosses split reference plane on {} ({ref_net_a} -> {ref_net_b})",
            board.layers[l_slot].name, board.layers[ref_slot].name
        ),
    });
}

fn push_ref_plane_void(
    board: &pcb_core::Board,
    track_idx: usize,
    net: NetId,
    l_slot: usize,
    ref_slot: usize,
    loc: Point,
    violations: &mut Vec<DrcViolation>,
) {
    let label = format!("track#{track_idx}({net})");
    let layer = board.layers[l_slot].id;
    let reference_layer = board.layers[ref_slot].id;
    violations.push(DrcViolation {
        severity: Severity::Warning,
        kind: ViolationKind::ReferencePlaneVoid {
            layer,
            reference_layer,
            net,
            item: label.clone(),
        },
        location: loc,
        message: format!(
            "{label} on {} lacks adjacent reference plane copper on {} (no pour within 0.500mm)",
            board.layers[l_slot].name, board.layers[ref_slot].name
        ),
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{
        Board, FilledPolygon, FilledZone, FilledZoneKind, LayerId, NetId, Nm, PadConnection, Point,
        Polygon, Rect, RoutingSolution, Track, Via, ZoneOutline,
    };

    use crate::{Severity, ViolationKind, check_drc};

    fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1))
    }

    /// Construct a single `FilledPolygon` covering `[1, 19] x [1, 19]` with a thermal void
    /// `[cx - v, cx + v] x [cy - v, cy + v]` around `(cx, cy)` and a pad copper island
    /// `[cx - p, cx + p] x [cy - p, cy + p]` connected to the outer pour by:
    /// - 1 spoke (`-Y` bridge of width `w_bottom`), and optionally
    /// - a 2nd spoke (`+Y` bridge of width `w_top`, reaching to `top_reach_from_center` where
    ///   `>= v` bridges into the outer pour and `< v` is a non-bridging stub).
    fn make_one_or_two_spoke_poly(
        cx: f64,
        cy: f64,
        pad_half: f64,
        void_half: f64,
        w_bottom: f64,
        second_spoke: Option<(f64, f64)>, // (width, outer_reach_from_center)
    ) -> FilledPolygon {
        let outer = rect_poly(1.0, 1.0, 19.0, 19.0);
        let hw_b = w_bottom * 0.5;
        let x_lo = cx - void_half;
        let x_hi = cx + void_half;
        let y_lo = cy - void_half;
        let y_hi = cy + void_half;
        let px_lo = cx - pad_half;
        let px_hi = cx + pad_half;
        let py_lo = cy - pad_half;
        let py_hi = cy + pad_half;

        match second_spoke {
            None => {
                // Single C-shaped hole wrapping around -X, +Y, +X, and both sides of the -Y spoke.
                let hole = Polygon::new(vec![
                    Point::mm(cx - hw_b, y_lo),
                    Point::mm(x_lo, y_lo),
                    Point::mm(x_lo, y_hi),
                    Point::mm(x_hi, y_hi),
                    Point::mm(x_hi, y_lo),
                    Point::mm(cx + hw_b, y_lo),
                    Point::mm(cx + hw_b, py_lo),
                    Point::mm(px_hi, py_lo),
                    Point::mm(px_hi, py_hi),
                    Point::mm(px_lo, py_hi),
                    Point::mm(px_lo, py_lo),
                    Point::mm(cx - hw_b, py_lo),
                ]);
                FilledPolygon::new(outer, vec![hole])
            }
            Some((w_top, reach_top)) if reach_top >= void_half => {
                // Two separate holes (left and right of the -Y and +Y spokes).
                let hw_t = w_top * 0.5;
                let left_hole = Polygon::new(vec![
                    Point::mm(x_lo, y_lo),
                    Point::mm(cx - hw_b, y_lo),
                    Point::mm(cx - hw_b, py_lo),
                    Point::mm(px_lo, py_lo),
                    Point::mm(px_lo, py_hi),
                    Point::mm(cx - hw_t, py_hi),
                    Point::mm(cx - hw_t, y_hi),
                    Point::mm(x_lo, y_hi),
                ]);
                let right_hole = Polygon::new(vec![
                    Point::mm(cx + hw_b, y_lo),
                    Point::mm(x_hi, y_lo),
                    Point::mm(x_hi, y_hi),
                    Point::mm(cx + hw_t, y_hi),
                    Point::mm(cx + hw_t, py_hi),
                    Point::mm(px_hi, py_hi),
                    Point::mm(px_hi, py_lo),
                    Point::mm(cx + hw_b, py_lo),
                ]);
                FilledPolygon::new(outer, vec![left_hole, right_hole])
            }
            Some((w_top, reach_top)) => {
                // Single C-shaped hole with a non-bridging +Y stub extending from `py_hi` to
                // `cy + reach_top` (< `y_hi`), leaving an open gap before `y_hi`.
                let hw_t = w_top * 0.5;
                let stub_y = cy + reach_top;
                let hole = Polygon::new(vec![
                    Point::mm(cx - hw_b, y_lo),
                    Point::mm(x_lo, y_lo),
                    Point::mm(x_lo, y_hi),
                    Point::mm(x_hi, y_hi),
                    Point::mm(x_hi, y_lo),
                    Point::mm(cx + hw_b, y_lo),
                    Point::mm(cx + hw_b, py_lo),
                    Point::mm(px_hi, py_lo),
                    Point::mm(px_hi, py_hi),
                    Point::mm(cx + hw_t, py_hi),
                    Point::mm(cx + hw_t, stub_y),
                    Point::mm(cx - hw_t, stub_y),
                    Point::mm(cx - hw_t, py_hi),
                    Point::mm(px_lo, py_hi),
                    Point::mm(px_lo, py_lo),
                    Point::mm(cx - hw_b, py_lo),
                ]);
                FilledPolygon::new(outer, vec![hole])
            }
        }
    }

    fn base_thermal_board(min_spokes: Option<u8>) -> (Board, NetId) {
        let mut b = Board::builder("starved_drc_unit", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        b.add_smd_rect_pad(
            "TP1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(1.2),
            LayerId::TOP,
            Some(gnd),
        );
        let mut board = b.build();
        board.rules.min_resolved_spokes = min_spokes;
        let mut zo = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_mm(0.3),
        );
        zo.min_thickness = Nm::from_mm(0.25);
        zo.thermal_gap = Nm::from_mm(0.5);
        zo.thermal_bridge_width = Nm::from_mm(0.4);
        board.zones.push(zo);
        (board, gnd)
    }

    #[test]
    fn starved_thermal_detects_1_spoke_passes_2_spokes_full_loop_unpoured_and_zero_spoke() {
        let (board, gnd) = base_thermal_board(Some(2));

        // 1. Unpoured pre-pour board: 0 false positives.
        let unpoured = check_drc(&board, &RoutingSolution::default());
        assert!(
            !unpoured
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
            "unpoured board must not emit StarvedThermal"
        );

        // 2. 1-spoke thermal connection -> StarvedThermal Error (resolved=1, required=2).
        let sol_1 = RoutingSolution {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![make_one_or_two_spoke_poly(10.0, 10.0, 0.6, 1.1, 0.4, None)],
            }],
            ..RoutingSolution::default()
        };
        let rep_1 = check_drc(&board, &sol_1);
        let st_1: Vec<_> = rep_1
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
            .collect();
        assert_eq!(st_1.len(), 1);
        assert_eq!(st_1[0].severity, Severity::Error);
        assert_eq!(
            st_1[0].kind,
            ViolationKind::StarvedThermal {
                layer: LayerId::TOP,
                net: gnd,
                pad: "TP1".into(),
                resolved_spokes: 1,
                required_spokes: 2,
            }
        );

        // 3. 2-spoke thermal connection -> passes with 0 StarvedThermal violations.
        let sol_2 = RoutingSolution {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![make_one_or_two_spoke_poly(
                    10.0,
                    10.0,
                    0.6,
                    1.1,
                    0.4,
                    Some((0.4, 1.2)),
                )],
            }],
            ..RoutingSolution::default()
        };
        let rep_2 = check_drc(&board, &sol_2);
        assert!(
            !rep_2
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
            "2-spoke thermal must pass: {:?}",
            rep_2.violations
        );

        // 4. Full-loop solid copper around pad -> treated as non-starved.
        let sol_solid = RoutingSolution {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 19.0, 19.0))],
            }],
            ..RoutingSolution::default()
        };
        let rep_solid = check_drc(&board, &sol_solid);
        assert!(
            !rep_solid
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
            "full-loop solid copper must be treated as non-starved"
        );

        // 5. 0-spoke isolated pad -> matches kicad-cli 10.0.1 (no StarvedThermal; caught by UnconnectedNet on multi-pad net).
        let sol_0 = RoutingSolution {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![FilledPolygon::new(
                    rect_poly(1.0, 1.0, 19.0, 19.0),
                    vec![rect_poly(8.9, 8.9, 11.1, 11.1)],
                )],
            }],
            ..RoutingSolution::default()
        };
        let rep_0 = check_drc(&board, &sol_0);
        assert!(
            !rep_0
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
            "0-spoke pad must not emit StarvedThermal (matches kicad-cli 10.0.1)"
        );
    }

    #[test]
    fn starved_thermal_rejects_pinched_spoke_and_non_bridging_stub() {
        let (board, gnd) = base_thermal_board(Some(2));

        // 1. 2nd spoke pinched to 0.12 mm (< min_thickness 0.25 mm) -> only 1 resolved spoke.
        let sol_pinched = RoutingSolution {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![make_one_or_two_spoke_poly(
                    10.0,
                    10.0,
                    0.6,
                    1.1,
                    0.4,
                    Some((0.12, 1.2)),
                )],
            }],
            ..RoutingSolution::default()
        };
        let rep_pinched = check_drc(&board, &sol_pinched);
        assert!(
            rep_pinched.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::StarvedThermal {
                    resolved_spokes: 1,
                    required_spokes: 2,
                    ..
                }
            )),
            "pinched 0.12 mm spoke must be rejected: {:?}",
            rep_pinched.violations
        );

        // 2. 2nd spoke is a 0.40 mm wide dead-end stub stopping at 0.95 mm (< 1.1 mm void edge) -> only 1 resolved spoke.
        let sol_stub = RoutingSolution {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![make_one_or_two_spoke_poly(
                    10.0,
                    10.0,
                    0.6,
                    1.1,
                    0.4,
                    Some((0.4, 0.95)),
                )],
            }],
            ..RoutingSolution::default()
        };
        let rep_stub = check_drc(&board, &sol_stub);
        assert!(
            rep_stub.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::StarvedThermal {
                    resolved_spokes: 1,
                    required_spokes: 2,
                    ..
                }
            )),
            "non-bridging stub must not be counted as a resolved spoke: {:?}",
            rep_stub.violations
        );
    }

    #[test]
    fn starved_thermal_respects_overrides_exemptions_priority_and_direct_track() {
        let (mut board, gnd) = base_thermal_board(None);
        let sol_1 = RoutingSolution {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![make_one_or_two_spoke_poly(10.0, 10.0, 0.6, 1.1, 0.4, None)],
            }],
            ..RoutingSolution::default()
        };

        // 1. min_resolved_spokes == None -> disabled.
        assert!(
            !check_drc(&board, &sol_1)
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
        );

        // 2. Per-zone override enables checking even when board rule is None.
        board.zones[0].min_resolved_spokes = Some(2);
        assert!(
            check_drc(&board, &sol_1)
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
        );

        // 3. Direct same-net track touching pad exempts it (matches kicad-cli 10.0.1).
        let mut sol_with_track = sol_1.clone();
        sol_with_track.tracks.push(Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.0),
            end: Point::mm(10.0, 7.0),
            width: Nm::from_mm(0.25),
        });
        assert!(
            !check_drc(&board, &sol_with_track)
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
        );

        // 4. PadConnection::Solid exemption.
        let mut solid_board = board.clone();
        solid_board.pads[0].zone_connect = Some(PadConnection::Solid);
        assert!(
            !check_drc(&solid_board, &sol_1)
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
        );

        // 5. Higher-priority Solid zone shadows lower-priority Thermal zone.
        let mut prio_board = board.clone();
        let mut hi_zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(8.0, 8.0, 12.0, 12.0),
            Nm::from_mm(0.3),
        );
        hi_zone.priority = 1;
        hi_zone.pad_connection = PadConnection::Solid;
        prio_board.zones.push(hi_zone);
        assert!(
            !check_drc(&prio_board, &sol_1)
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
        );
    }

    #[test]
    fn reference_plane_void_detects_slot_coalesces_to_midpoint_and_keeps_report_clean() {
        let mut b = Board::builder("ref_void", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(27.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 3.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        let board = b.build();

        // Bottom GND pour with a 6 mm wide slot (x = 12..18, y = 4..16).
        // Signal track runs from x = 3 to x = 27 (length 24 mm -> samples at 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27).
        // Samples at x = 13, 15, 17 are >= 1.0 mm from the slot edges (x=12 and x=18) -> 3 consecutive void samples.
        // Coalesced into 1 ReferencePlaneVoid anchored at midpoint x = 15.0 mm, y = 10.0 mm.
        let sol = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 10.0),
                end: Point::mm(27.0, 10.0),
                width: Nm::from_mm(0.25),
            }],
            vias: vec![],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![FilledPolygon::new(
                    rect_poly(1.0, 1.0, 29.0, 19.0),
                    vec![rect_poly(12.0, 4.0, 18.0, 16.0)],
                )],
            }],
        };

        let rep = check_drc(&board, &sol);
        assert!(
            rep.is_clean(),
            "ReferencePlaneVoid must be Severity::Warning and keep is_clean() == true: {:?}",
            rep.violations
        );
        let voids: Vec<_> = rep
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
            .collect();
        assert_eq!(
            voids.len(),
            1,
            "consecutive void samples must coalesce: {voids:?}"
        );
        assert_eq!(voids[0].severity, Severity::Warning);
        assert_eq!(rep.metrics.drc_warnings, 1);
        assert!(
            matches!(
                &voids[0].kind,
                ViolationKind::ReferencePlaneVoid {
                    layer,
                    reference_layer,
                    net,
                    ..
                } if *layer == LayerId::TOP && *reference_layer == LayerId::BOTTOM && *net == sig
            ),
            "unexpected void kind: {:?}",
            voids[0].kind
        );
        assert!(
            (voids[0].location.x.0 - Nm::from_mm(15.0).0).abs() <= 1_000
                && (voids[0].location.y.0 - Nm::from_mm(10.0).0).abs() <= 1_000,
            "expected coalesced void midpoint near (15, 10) mm, got {:?}",
            voids[0].location
        );
    }

    #[test]
    fn reference_plane_selection_tie_breaks_power_then_below_and_excludes_teardrops() {
        use pcb_core::{Layer, LayerRole, Via};

        let in1 = LayerId(1);
        let in2 = LayerId(2);
        let bot = LayerId(3);
        // 4-layer stackup:
        //   0: F.Cu (Signal)
        //   1: In1.Cu (Signal)  <- signal track under test
        //   2: In2.Cu (Power)   <- equidistant below, Power role
        //   3: B.Cu (Signal)
        let mut b = Board::builder("ref_tiebreak", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad("P1", Point::mm(3.0, 10.0), Nm::from_mm(1.0), in1, Some(sig));
        b.add_smd_circle_pad(
            "P2",
            Point::mm(27.0, 10.0),
            Nm::from_mm(1.0),
            in1,
            Some(sig),
        );
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId::TOP, "F.Cu", LayerRole::Signal),
            Layer::with_role(in1, "In1.Cu", LayerRole::Signal),
            Layer::with_role(in2, "In2.Cu", LayerRole::Power),
            Layer::with_role(bot, "B.Cu", LayerRole::Signal),
        ];

        // Both F.Cu (Signal) and In2.Cu (Power) have GND pours at stackup distance 1 from In1.Cu.
        // Put a big slot in In2.Cu (Power) while F.Cu is solid: In2.Cu MUST be chosen by LayerRole::Power.
        let sol_power_wins = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: in1,
                start: Point::mm(3.0, 10.0),
                end: Point::mm(27.0, 10.0),
                width: Nm::from_mm(0.25),
            }],
            vias: vec![],
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: LayerId::TOP,
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.3)),
                    polygons: vec![FilledPolygon::new(rect_poly(1.0, 1.0, 29.0, 19.0), vec![])],
                },
                FilledZone {
                    net: gnd,
                    layer: in2,
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.3)),
                    polygons: vec![FilledPolygon::new(
                        rect_poly(1.0, 1.0, 29.0, 19.0),
                        vec![rect_poly(12.0, 4.0, 18.0, 16.0)],
                    )],
                },
            ],
        };
        let rep = check_drc(&board, &sol_power_wins);
        assert!(
            rep.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::ReferencePlaneVoid {
                    layer,
                    reference_layer,
                    ..
                } if layer == in1 && reference_layer == in2
            )),
            "expected Power layer In2.Cu to win tie-break over Signal F.Cu: {:?}",
            rep.violations
        );

        // Power-before-below precedence: F.Cu (Power, above) MUST beat In2.Cu (Signal, below).
        let mut board_power_above = board.clone();
        board_power_above.layers[0].role = LayerRole::Power;
        board_power_above.layers[2].role = LayerRole::Signal;
        let rep_power_above = check_drc(&board_power_above, &sol_power_wins);
        assert!(
            !rep_power_above
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
            "expected Power layer F.Cu (above) to beat Signal layer In2.Cu (below): {:?}",
            rep_power_above.violations
        );

        // Now make both F.Cu and In2.Cu Signal role -> below-layer (In2.Cu) must win tie-break!
        let mut board_both_signal = board.clone();
        board_both_signal.layers[2].role = LayerRole::Signal;
        let rep_below = check_drc(&board_both_signal, &sol_power_wins);
        assert!(
            rep_below.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::ReferencePlaneVoid {
                    layer,
                    reference_layer,
                    ..
                } if layer == in1 && reference_layer == in2
            )),
            "expected below-layer In2.Cu to win tie-break when roles are equal: {:?}",
            rep_below.violations
        );

        // Teardrop-only zone on In2.Cu must NOT count as a reference plane -> F.Cu (Pour) wins.
        let mut sol_teardrop = sol_power_wins.clone();
        sol_teardrop.zones[1].kind = FilledZoneKind::Teardrop;
        let rep_td = check_drc(&board, &sol_teardrop);
        assert!(
            !rep_td
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
            "Teardrop on In2.Cu must be ignored so solid F.Cu Pour is selected: {:?}",
            rep_td.violations
        );

        // Via Anti-Pad exemption: place a via spanning In2.Cu right at the center of a 1.6 mm
        // circular-sized anti-pad void (13.2..14.8 mm) so sample at x=14 mm is > 0.5 mm from pour
        // but within via_radius (0.4 mm) + max(0.2 mm, 0.5 mm zone clearance) = 0.9 mm.
        let sol_antipad = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: in1,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(18.0, 10.0),
                width: Nm::from_mm(0.25),
            }],
            vias: vec![Via::standard(
                gnd,
                Point::mm(14.0, 10.0),
                Nm::from_mm(0.8),
                Nm::from_mm(0.4),
                LayerId::TOP,
                bot,
            )],
            zones: vec![FilledZone {
                net: gnd,
                layer: in2,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.5)),
                polygons: vec![FilledPolygon::new(
                    rect_poly(1.0, 1.0, 29.0, 19.0),
                    vec![rect_poly(13.2, 9.2, 14.8, 10.8)],
                )],
            }],
        };
        let rep_ap = check_drc(&board, &sol_antipad);
        assert!(
            !rep_ap
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
            "sample inside via Anti-Pad exemption must not emit ReferencePlaneVoid: {:?}",
            rep_ap.violations
        );

        // Removing the via from that same 1.6 mm void MUST trigger ReferencePlaneVoid.
        let mut sol_no_via = sol_antipad;
        sol_no_via.vias.clear();
        let rep_no_via = check_drc(&board, &sol_no_via);
        assert!(
            rep_no_via
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
            "1.6 mm void without a via must emit ReferencePlaneVoid: {:?}",
            rep_no_via.violations
        );
    }

    #[test]
    fn reference_plane_split_crossing_detects_single_and_connected_segments_and_ignores_short_islands()
     {
        let mut b = Board::builder("ref_split", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(27.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 3.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "V1",
            Point::mm(27.0, 3.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(vcc),
        );
        let board = b.build();

        // Split Plane on B.Cu: GND on x=1..14.8, VCC on x=15.2..29 (0.4 mm split at x=15.0).
        let split_zones = vec![
            FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(rect_poly(1.0, 1.0, 14.8, 19.0), vec![])],
            },
            FilledZone {
                net: vcc,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(rect_poly(15.2, 1.0, 29.0, 19.0), vec![])],
            },
        ];

        // 1. Single straight track crossing the 0.4 mm split at x=15.0.
        let sol_single = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 10.0),
                end: Point::mm(27.0, 10.0),
                width: Nm::from_mm(0.25),
            }],
            vias: vec![],
            zones: split_zones.clone(),
        };
        let rep_single = check_drc(&board, &sol_single);
        assert!(
            rep_single.is_clean(),
            "ReferencePlaneSplitCrossing must be Severity::Warning: {:?}",
            rep_single.violations
        );
        assert!(
            !rep_single
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
            "0.4 mm split must not trigger ReferencePlaneVoid (within 0.5 mm search radius): {:?}",
            rep_single.violations
        );
        let splits: Vec<_> = rep_single
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
            .collect();
        assert_eq!(splits.len(), 1, "expected 1 split crossing: {splits:?}");
        assert_eq!(splits[0].severity, Severity::Warning);
        assert_eq!(rep_single.metrics.drc_warnings, 1);
        assert!(
            matches!(
                &splits[0].kind,
                ViolationKind::ReferencePlaneSplitCrossing {
                    layer,
                    reference_layer,
                    net,
                    ref_net_a,
                    ref_net_b,
                    ..
                } if *layer == LayerId::TOP
                    && *reference_layer == LayerId::BOTTOM
                    && *net == sig
                    && ((*ref_net_a == gnd && *ref_net_b == vcc)
                        || (*ref_net_a == vcc && *ref_net_b == gnd))
            ),
            "unexpected split crossing kind: {:?}",
            splits[0].kind
        );
        assert!(
            (splits[0].location.x.0 - Nm::from_mm(15.0).0).abs() <= 1_000_000
                && (splits[0].location.y.0 - Nm::from_mm(10.0).0).abs() <= 1_000,
            "expected split crossing near (15, 10) mm, got {:?}",
            splits[0].location
        );

        // 2. Multi-segment connected chain: each segment < 2.0 mm, meeting right in the split gap
        //    at (15.0, 10.0). Combined GND run = 3.0 mm (>= 2.0 mm), VCC run = 3.0 mm (>= 2.0 mm).
        let sol_multi = RoutingSolution {
            tracks: vec![
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(11.5, 10.0),
                    end: Point::mm(13.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(13.0, 10.0),
                    end: Point::mm(14.5, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(14.5, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(15.0, 10.0),
                    end: Point::mm(15.5, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(15.5, 10.0),
                    end: Point::mm(17.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(17.0, 10.0),
                    end: Point::mm(18.5, 10.0),
                    width: Nm::from_mm(0.25),
                },
            ],
            vias: vec![],
            zones: split_zones,
        };
        let rep_multi = check_drc(&board, &sol_multi);
        let multi_splits: Vec<_> = rep_multi
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
            .collect();
        assert_eq!(
            multi_splits.len(),
            1,
            "connected multi-segment chain across split must emit exactly 1 crossing: {multi_splits:?}"
        );
        assert!(
            (multi_splits[0].location.x.0 - Nm::from_mm(15.0).0).abs() <= 1_000
                && (multi_splits[0].location.y.0 - Nm::from_mm(10.0).0).abs() <= 1_000,
            "expected multi-segment crossing at junction (15, 10) mm, got {:?}",
            multi_splits[0].location
        );

        // 3. Short (< 2.0 mm) VCC island inside GND plane must NOT trigger a split crossing.
        let sol_short_island = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 10.0),
                end: Point::mm(27.0, 10.0),
                width: Nm::from_mm(0.25),
            }],
            vias: vec![],
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.2)),
                    polygons: vec![FilledPolygon::new(
                        rect_poly(1.0, 1.0, 29.0, 19.0),
                        vec![rect_poly(14.3, 8.0, 15.7, 12.0)],
                    )],
                },
                FilledZone {
                    net: vcc,
                    layer: LayerId::BOTTOM,
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.2)),
                    polygons: vec![FilledPolygon::new(rect_poly(14.5, 8.2, 15.5, 11.8), vec![])],
                },
            ],
        };
        let rep_island = check_drc(&board, &sol_short_island);
        assert!(
            !rep_island
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. })),
            "1.0 mm island (< 2.0 mm) must not emit ReferencePlaneSplitCrossing: {:?}",
            rep_island.violations
        );

        // 4. Short 0.3 mm bridging segment wholly inside the 0.4 mm split gap between >= 2.0 mm
        //    GND and VCC runs MUST still emit 1 ReferencePlaneSplitCrossing, and a 3.9 mm track
        //    crossing a 2.5 mm void MUST sample at <= 2.0 mm spacing (ceil) and catch the void.
        let sol_bridged_gap = RoutingSolution {
            tracks: vec![
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(14.85, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(14.85, 10.0),
                    end: Point::mm(15.15, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(15.15, 10.0),
                    end: Point::mm(20.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
            ],
            vias: vec![],
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.2)),
                    polygons: vec![FilledPolygon::new(rect_poly(1.0, 1.0, 14.8, 19.0), vec![])],
                },
                FilledZone {
                    net: vcc,
                    layer: LayerId::BOTTOM,
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.2)),
                    polygons: vec![FilledPolygon::new(rect_poly(15.2, 1.0, 29.0, 19.0), vec![])],
                },
            ],
        };
        let rep_bridge = check_drc(&board, &sol_bridged_gap);
        let bridge_splits: Vec<_> = rep_bridge
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
            .collect();
        assert_eq!(
            bridge_splits.len(),
            1,
            "bridging segment wholly inside split gap must emit 1 crossing: {bridge_splits:?}"
        );

        let sol_3_9mm_void = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(13.9, 10.0),
                width: Nm::from_mm(0.25),
            }],
            vias: vec![],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(
                    rect_poly(1.0, 1.0, 29.0, 19.0),
                    vec![rect_poly(10.7, 4.0, 13.2, 16.0)],
                )],
            }],
        };
        let rep_3_9 = check_drc(&board, &sol_3_9mm_void);
        assert!(
            rep_3_9
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
            "3.9 mm track over 2.5 mm void must sample at <= 2.0 mm spacing and emit ReferencePlaneVoid: {:?}",
            rep_3_9.violations
        );
    }

    /// Build a 7-vertex CCW polygon with a rectangular base on the left and a symmetric
    /// convex wedge pointing right to `(tip_x, tip_y)` with apex angle `angle_deg` and
    /// arm length `arm_mm` (chord = `2 * arm_mm * sin(angle_deg / 2)`).
    fn seven_vertex_wedge(
        tip_x: f64,
        tip_y: f64,
        angle_deg: f64,
        arm_mm: f64,
    ) -> pcb_core::Polygon {
        let half_rad = (angle_deg * 0.5).to_radians();
        let dx = arm_mm * half_rad.cos();
        let dy = arm_mm * half_rad.sin();
        let base_x = tip_x - dx;
        let back_x = base_x - 3.0;
        let back_dy = (dy + 1.0).max(1.5);
        pcb_core::Polygon::new(vec![
            Point::mm(back_x, tip_y - back_dy),
            Point::mm(base_x, tip_y - back_dy),
            Point::mm(base_x, tip_y - dy),
            Point::mm(tip_x, tip_y),
            Point::mm(base_x, tip_y + dy),
            Point::mm(base_x, tip_y + back_dy),
            Point::mm(back_x, tip_y + back_dy),
        ])
    }

    #[test]
    fn copper_sliver_enforces_angle_chord_ptcount_concave_keyhole_and_union_semantics() {
        use crate::check_drc;
        use pcb_core::{
            Board, CopperGraphic, FilledPolygon, FilledZone, Polygon, RoutingSolution, Track,
        };

        // 1. 7-vertex convex wedges: 15° and 19° fire; 21° does NOT fire.
        let mut b = Board::builder("sliver_angles", Rect::from_mm(0.0, 0.0, 40.0, 30.0)).layers(2);
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(6.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(6.0, 15.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P3",
            Point::mm(6.0, 24.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        let board = b.build();

        let wedge_15 = seven_vertex_wedge(12.0, 6.0, 15.0, 4.0);
        let wedge_19 = seven_vertex_wedge(12.0, 15.0, 19.0, 4.0);
        let wedge_21 = seven_vertex_wedge(12.0, 24.0, 21.0, 4.0);

        let sol = RoutingSolution {
            tracks: vec![Track {
                net: gnd,
                layer: LayerId::TOP,
                start: Point::mm(6.0, 6.0),
                end: Point::mm(6.0, 24.0),
                width: Nm::from_mm(0.3),
            }],
            vias: vec![],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![
                    FilledPolygon::solid(wedge_15),
                    FilledPolygon::solid(wedge_19),
                    FilledPolygon::solid(wedge_21),
                ],
            }],
        };

        let rep = check_drc(&board, &sol);
        assert!(
            rep.is_clean(),
            "CopperSliver must be Severity::Warning and keep is_clean() == true: {:?}",
            rep.violations
        );
        let slivers: Vec<_> = rep
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
            .collect();
        assert_eq!(
            slivers.len(),
            2,
            "expected exactly 2 CopperSliver warnings (15° and 19°; 21° must not fire): {:?}",
            rep.violations
        );
        assert!(slivers.iter().all(|v| v.severity == Severity::Warning));
        assert!(slivers.iter().any(|v| v.location == Point::mm(12.0, 6.0)));
        assert!(slivers.iter().any(|v| v.location == Point::mm(12.0, 15.0)));

        // 2. Exclusions: ptCount <= 5 (triangle), chord <= 0.08 mm, acute 15° track V-junction,
        //    and keyhole-seam polygon must NOT fire CopperSliver.
        let mut b2 =
            Board::builder("sliver_exclusions", Rect::from_mm(0.0, 0.0, 40.0, 30.0)).layers(2);
        let n_sig = b2.add_net("SIG");
        b2.add_smd_circle_pad(
            "S1",
            Point::mm(20.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n_sig),
        );
        b2.add_smd_circle_pad(
            "S2",
            Point::mm(30.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n_sig),
        );
        b2.add_smd_circle_pad(
            "S3",
            Point::mm(29.66, 12.59),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n_sig),
        );
        // 7-vertex 15° CopperGraphic polygon -> MUST fire (full-copper union includes CopperGraphics).
        b2.add_copper_graphic(CopperGraphic::polygon(
            LayerId::BOTTOM,
            seven_vertex_wedge(30.0, 22.0, 15.0, 4.0),
        ));
        let board2 = b2.build();

        // 3-vertex triangle with 15° apex (ptCount == 3 <= 5) -> excluded.
        let tri_15 = Polygon::new(vec![
            Point::mm(4.0, 5.0),
            Point::mm(10.0, 5.5),
            Point::mm(4.0, 6.5),
        ]);
        // 7-vertex 15° wedge with tiny arm 0.2 mm -> chord ≈ 0.052 mm <= 0.08 mm -> excluded.
        let tiny_chord = seven_vertex_wedge(12.0, 15.0, 15.0, 0.2);
        // Keyhole seam connecting outer square to inner square hole -> excluded.
        let keyhole = Polygon::new(vec![
            Point::mm(3.0, 20.0),
            Point::mm(11.0, 20.0),
            Point::mm(11.0, 28.0),
            Point::mm(3.0, 28.0),
            Point::mm(3.0, 24.0),
            Point::mm(5.0, 24.0),
            Point::mm(5.0, 26.0),
            Point::mm(9.0, 26.0),
            Point::mm(9.0, 22.0),
            Point::mm(5.0, 22.0),
            Point::mm(5.0, 24.0),
            Point::mm(3.0, 24.0),
        ]);

        let sol2 = RoutingSolution {
            tracks: vec![
                // Acute 15° track-to-track V-junction at S1 -> concave inside, round cap outside -> 0 slivers.
                Track {
                    net: n_sig,
                    layer: LayerId::TOP,
                    start: Point::mm(20.0, 10.0),
                    end: Point::mm(30.0, 10.0),
                    width: Nm::from_mm(0.3),
                },
                Track {
                    net: n_sig,
                    layer: LayerId::TOP,
                    start: Point::mm(20.0, 10.0),
                    end: Point::mm(29.66, 12.59),
                    width: Nm::from_mm(0.3),
                },
            ],
            vias: vec![],
            zones: vec![FilledZone {
                net: n_sig,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![
                    FilledPolygon::solid(tri_15),
                    FilledPolygon::solid(tiny_chord),
                    FilledPolygon::solid(keyhole),
                ],
            }],
        };

        let rep2 = check_drc(&board2, &sol2);
        let slivers2: Vec<_> = rep2
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
            .collect();
        assert_eq!(
            slivers2.len(),
            1,
            "expected only the B.Cu CopperGraphic 15° wedge sliver (triangle, tiny chord, track V-junction, keyhole must not fire): {:?}",
            slivers2
        );
        assert!(matches!(
            slivers2[0].kind,
            ViolationKind::CopperSliver { layer, .. } if layer == LayerId::BOTTOM
        ));

        // 3. Full-copper union absorption: covering the 15° wedge tip with a same-layer pad
        //    eliminates the acute tip from the unioned contour -> 0 slivers.
        let mut b3 =
            Board::builder("sliver_absorbed", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let n3 = b3.add_net("GND");
        b3.add_smd_circle_pad(
            "P_TIP",
            Point::mm(12.0, 10.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(n3),
        );
        let board3 = b3.build();
        let sol3 = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n3,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::solid(seven_vertex_wedge(
                    12.0, 10.0, 15.0, 4.0,
                ))],
            }],
        };
        let rep3 = check_drc(&board3, &sol3);
        assert!(
            !rep3
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::CopperSliver { .. })),
            "wedge tip swallowed by overlapping pad must not fire CopperSliver: {:?}",
            rep3.violations
        );

        // 4. Vertex-skipping filter (L_inf >= 0.0008 mm): a 0.0004 mm micro-chamfer at a 15°
        //    tip must still fire CopperSliver.
        let mut b4 =
            Board::builder("sliver_micro_skip", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let n4 = b4.add_net("GND");
        b4.add_smd_circle_pad(
            "P4",
            Point::mm(5.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n4),
        );
        let board4 = b4.build();
        let half_rad = 7.5_f64.to_radians();
        let dx = 4.0 * half_rad.cos();
        let dy = 4.0 * half_rad.sin();
        let base_x = 12.0 - dx;
        let micro_chamfer_wedge = Polygon::new(vec![
            Point::mm(base_x - 3.0, 8.0),
            Point::mm(base_x, 8.0),
            Point::mm(base_x, 10.0 - dy),
            Point::mm(12.0, 9.9998), // 0.0004 mm vertical chamfer (< 0.0008 mm L_inf skip)
            Point::mm(12.0, 10.0002),
            Point::mm(base_x, 10.0 + dy),
            Point::mm(base_x, 12.0),
            Point::mm(base_x - 3.0, 12.0),
        ]);
        let sol4 = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n4,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::solid(micro_chamfer_wedge)],
            }],
        };
        let rep4 = check_drc(&board4, &sol4);
        assert!(
            rep4.violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::CopperSliver { .. })),
            "micro-chamfered 15° tip (< 0.0008 mm L_inf) must still fire CopperSliver: {:?}",
            rep4.violations
        );

        // 5. Interior hole copper peninsula: a 15° convex copper wedge protruding into an
        //    interior void of a rectangular poured plane must also be detected.
        let mut b5 =
            Board::builder("sliver_interior_hole", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let n5 = b5.add_net("GND");
        b5.add_smd_circle_pad(
            "P5",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n5),
        );
        let board5 = b5.build();
        let hole_with_peninsula = Polygon::new(vec![
            Point::mm(10.0, 6.0),
            Point::mm(20.0, 6.0),
            Point::mm(20.0, 14.0),
            Point::mm(10.0, 14.0),
            Point::mm(10.0, 10.0 + dy),
            Point::mm(10.0 + dx, 10.0), // 15° copper peninsula protruding into the hole
            Point::mm(10.0, 10.0 - dy),
        ]);
        let sol5 = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n5,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(
                    rect_poly(2.0, 2.0, 28.0, 18.0),
                    vec![hole_with_peninsula],
                )],
            }],
        };
        let rep5 = check_drc(&board5, &sol5);
        assert!(
            rep5.violations.iter().any(|v| {
                matches!(v.kind, ViolationKind::CopperSliver { .. })
                    && v.location == Point::mm(10.0 + dx, 10.0)
            }),
            "15° convex copper peninsula protruding into interior zone hole must fire CopperSliver: {:?}",
            rep5.violations
        );
    }

    #[test]
    fn zone_helpers_and_sliver_geometry_builders_exact() {
        use std::f64::consts::FRAC_PI_6;

        // Helper arithmetic boundaries.
        let r = Rect::new(Point::nm(0, 0), Point::nm(10, 10));
        assert_eq!(
            expand_zone_clearance_bbox(r, 100),
            Rect::new(Point::nm(-102, -102), Point::nm(112, 112))
        );
        assert!((zone_query_threshold(200.0, 150.0) - 350.0).abs() < 1e-6);
        assert_eq!(
            offset_along_normal(Point::nm(1_000, 2_000), (0.6, 0.8), 1_000.0),
            Point::nm(1_600, 2_800)
        );
        assert_eq!(
            offset_along_normal(Point::nm(1_000, 2_000), (0.6, 0.8), -500.0),
            Point::nm(700, 1_600)
        );

        // Safe coordinate bounds.
        assert_eq!(SLIVER_MIN_SAFE_COORD_NM, -(1_i64 << 62));
        assert_eq!(SLIVER_MAX_SAFE_COORD_NM, (1_i64 << 62) - 1);
        assert!(contour_in_safe_range(&[
            IntPoint::new(SLIVER_MIN_SAFE_COORD_NM, SLIVER_MAX_SAFE_COORD_NM),
            IntPoint::new(SLIVER_MAX_SAFE_COORD_NM, SLIVER_MIN_SAFE_COORD_NM),
        ]));
        assert!(!contour_in_safe_range(&[IntPoint::new(
            SLIVER_MIN_SAFE_COORD_NM - 1,
            0
        )]));
        assert!(!contour_in_safe_range(&[IntPoint::new(
            0,
            SLIVER_MAX_SAFE_COORD_NM + 1
        )]));

        // finalize_contour: strips duplicate closing point, rejects <3 or out-of-range.
        let p0 = IntPoint::new(0, 0);
        let p1 = IntPoint::new(100, 0);
        let p2 = IntPoint::new(0, 100);
        assert_eq!(
            finalize_contour(vec![p0, p1, p2, p0]),
            Some(vec![p0, p1, p2])
        );
        assert_eq!(finalize_contour(vec![p0, p1, p0]), None);
        assert_eq!(finalize_contour(vec![p0]), None);
        assert_eq!(finalize_contour(vec![]), None);
        assert_eq!(
            finalize_contour(vec![p0, p1, IntPoint::new(SLIVER_MAX_SAFE_COORD_NM + 1, 0)]),
            None
        );

        // sliver_circle.
        assert_eq!(sliver_circle(Point::ORIGIN, f64::NAN), None);
        assert_eq!(sliver_circle(Point::ORIGIN, 0.0), None);
        assert_eq!(sliver_circle(Point::ORIGIN, -10.0), None);
        let circ = sliver_circle(Point::nm(1000, 2000), 500.0).expect("circle");
        assert_eq!(circ.len(), SLIVER_ARC_SEGMENTS);
        assert_eq!(circ[0], IntPoint::new(1500, 2000));
        assert_eq!(circ[4], IntPoint::new(1000, 2500));
        assert_eq!(circ[8], IntPoint::new(500, 2000));

        // sliver_capsule: invalid radius (including negative finite!), degenerate point -> circle, and diagonal capsule.
        assert_eq!(
            sliver_capsule(Point::ORIGIN, Point::nm(1000, 0), f64::INFINITY),
            None
        );
        assert_eq!(sliver_capsule(Point::ORIGIN, Point::nm(1000, 0), 0.0), None);
        assert_eq!(
            sliver_capsule(Point::ORIGIN, Point::nm(1000, 0), -500.0),
            None
        );

        // is_sliver_tip, is_spoke_too_narrow, thermal_ring_sample_count, antipad_query_expand, REF_PLANE_MIN_SPLIT_RUN_NM.
        assert_eq!(REF_PLANE_MIN_SPLIT_RUN_NM, 1_999_999.0);
        assert!(!is_sliver_tip(1.5, 100.0, 1.5, 50.0, 0.125));
        assert!(!is_sliver_tip(1.875, 100.0, 1.5, 50.0, 0.125));
        assert!(!is_sliver_tip(2.0, 100.0, 1.5, 50.0, 0.125));
        assert!(!is_sliver_tip(1.75, 50.0, 1.5, 50.0, 0.125));
        assert!(is_sliver_tip(1.75, 51.0, 1.5, 50.0, 0.125));
        assert!(!is_spoke_too_narrow(198_000.0, 200_000.0));
        assert!(is_spoke_too_narrow(197_999.0, 200_000.0));
        assert_eq!(thermal_ring_sample_count(4_000_000.0, 80_000.0), 400);
        assert_eq!(antipad_query_expand(200_000), Nm(200_001));
        assert_eq!(
            sliver_capsule(Point::nm(1000, 2000), Point::nm(1000, 2000), 500.0),
            Some(circ.clone())
        );
        // Diagonal capsule from (0,0) to (3000, 4000) (len=5000, u=(0.6,0.8), n=(-0.8,0.6)), r=1000.
        let cap = sliver_capsule(Point::nm(0, 0), Point::nm(3000, 4000), 1000.0).expect("capsule");
        assert_eq!(cap.len(), SLIVER_ARC_SEGMENTS + 2);
        // k=0 at b (alpha=-pi/2): offset = r * (-n) = (800, -600) -> (3800, 3400)
        assert_eq!(cap[0], IntPoint::new(3800, 3400));
        // k=4 at b (alpha=0): offset = r * u = (600, 800) -> (3600, 4800)
        assert_eq!(cap[4], IntPoint::new(3600, 4800));
        // k=8 at b (alpha=+pi/2): offset = r * n = (-800, 600) -> (2200, 4600)
        assert_eq!(cap[8], IntPoint::new(2200, 4600));
        // k=4 at a (alpha=pi): offset = r * (-u) = (-600, -800) -> (-600, -800)
        assert_eq!(cap[13], IntPoint::new(-600, -800));

        // sliver_round_rect: invalid dims, sharp rotated rect, rounded rotated rect.
        assert_eq!(sliver_round_rect(Point::ORIGIN, 0.0, 0, 100, 0), None);
        assert_eq!(sliver_round_rect(Point::ORIGIN, 0.0, 100, 0, 0), None);
        let rect_rot = sliver_round_rect(Point::nm(1000, 2000), FRAC_PI_6, 2000, 1000, 0)
            .expect("sharp rotated rect");
        assert_eq!(rect_rot.len(), 4);
        let (sin30, cos30) = FRAC_PI_6.sin_cos();
        let expect_pt = |lx: f64, ly: f64| {
            IntPoint::new(
                1000 + (lx * cos30 - ly * sin30).round() as i64,
                2000 + (lx * sin30 + ly * cos30).round() as i64,
            )
        };
        assert_eq!(rect_rot[0], expect_pt(1000.0, -500.0));
        assert_eq!(rect_rot[1], expect_pt(1000.0, 500.0));
        assert_eq!(rect_rot[2], expect_pt(-1000.0, 500.0));
        assert_eq!(rect_rot[3], expect_pt(-1000.0, -500.0));

        let rr_rot = sliver_round_rect(Point::nm(1000, 2000), FRAC_PI_6, 2000, 1000, 200)
            .expect("rounded rotated rect");
        assert_eq!(rr_rot.len(), SLIVER_ARC_SEGMENTS + 4);
        // First corner (core_hx=800, core_hy=300, base=0): k=0 -> (1000, 300), k=4 -> (800, 500)
        assert_eq!(rr_rot[0], expect_pt(1000.0, 300.0));
        assert_eq!(rr_rot[4], expect_pt(800.0, 500.0));
        // Second corner (-800, 300, base=pi/2): k=0 -> (-800, 500), k=4 -> (-1000, 300)
        assert_eq!(rr_rot[5], expect_pt(-800.0, 500.0));
        assert_eq!(rr_rot[9], expect_pt(-1000.0, 300.0));
        // Third corner (-800, -300, base=pi): k=0 -> (-1000, -300), k=4 -> (-800, -500)
        assert_eq!(rr_rot[10], expect_pt(-1000.0, -300.0));
        assert_eq!(rr_rot[14], expect_pt(-800.0, -500.0));
        // Fourth corner (800, -300, base=1.5*pi): k=0 -> (800, -500), k=4 -> (1000, -300)
        assert_eq!(rr_rot[15], expect_pt(800.0, -500.0));
        assert_eq!(rr_rot[19], expect_pt(1000.0, -300.0));

        // sliver_oval: invalid dims, circle equal case, wide rotated oval, tall rotated oval.
        assert_eq!(sliver_oval(Point::ORIGIN, 0.0, 0, 100), None);
        assert_eq!(sliver_oval(Point::ORIGIN, 0.0, 100, 0), None);
        assert_eq!(
            sliver_oval(Point::nm(1000, 2000), FRAC_PI_6, 1000, 1000),
            Some(circ)
        );
        let wide_oval =
            sliver_oval(Point::nm(1000, 2000), FRAC_PI_6, 3000, 1000).expect("wide oval");
        assert_eq!(wide_oval.len(), SLIVER_ARC_SEGMENTS + 2);
        // Rightmost local tip is at (+1500, 0) rotated by 30 deg:
        assert_eq!(wide_oval[4], expect_pt(1500.0, 0.0));
        assert_eq!(wide_oval[13], expect_pt(-1500.0, 0.0));

        let tall_oval =
            sliver_oval(Point::nm(1000, 2000), FRAC_PI_6, 1000, 3000).expect("tall oval");
        assert_eq!(tall_oval.len(), SLIVER_ARC_SEGMENTS + 2);
        // Topmost local tip is at (0, +1500) rotated by 30 deg:
        assert_eq!(tall_oval[4], expect_pt(0.0, 1500.0));
        assert_eq!(tall_oval[13], expect_pt(0.0, -1500.0));

        // polygon_to_sliver_contour: CCW/CW flipping, degenerate, out-of-range.
        let ccw_tri = pcb_core::Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(1000, 0),
            Point::nm(0, 1000),
        ]);
        let cw_tri = pcb_core::Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(0, 1000),
            Point::nm(1000, 0),
        ]);
        assert_eq!(
            polygon_to_sliver_contour(&ccw_tri, true),
            Some(vec![
                IntPoint::new(0, 0),
                IntPoint::new(1000, 0),
                IntPoint::new(0, 1000),
            ])
        );
        assert_eq!(
            polygon_to_sliver_contour(&ccw_tri, false),
            Some(vec![
                IntPoint::new(0, 1000),
                IntPoint::new(1000, 0),
                IntPoint::new(0, 0),
            ])
        );
        assert_eq!(
            polygon_to_sliver_contour(&cw_tri, true),
            Some(vec![
                IntPoint::new(1000, 0),
                IntPoint::new(0, 1000),
                IntPoint::new(0, 0),
            ])
        );
        let oob_tri = pcb_core::Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(SLIVER_MAX_SAFE_COORD_NM + 1, 0),
            Point::nm(0, 1000),
        ]);
        assert_eq!(polygon_to_sliver_contour(&oob_tri, true), None);
    }

    #[test]
    fn pad_offset_ring_from_pad_perimeter_and_point_and_normal_exact() {
        use std::f64::consts::FRAC_PI_6;

        let make_pad = |shape: PadShape, drill: Option<DrillShape>, rot_mdeg: i32| -> Pad {
            let mut b = Board::builder("ring", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
            let n = b.add_net("N");
            b.add_pad(
                "P",
                Point::nm(1_000_000, 2_000_000),
                shape,
                rot_mdeg,
                pcb_core::LayerSet::All,
                Some(n),
                drill,
            );
            b.build().pads.into_iter().next().unwrap()
        };

        // Circle: no drill, drill_hx > r, drill_hy > r, drill_hx == r.
        let r_c0 = PadOffsetRing::from_pad(&make_pad(
            PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            None,
            0,
        ));
        assert_eq!(
            (r_c0.inner_hx, r_c0.inner_hy, r_c0.base_r),
            (0.0, 0.0, 500_000.0)
        );

        let r_c_eq = PadOffsetRing::from_pad(&make_pad(
            PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            Some(DrillShape::Circle(Nm(1_000_000))),
            0,
        ));
        assert_eq!(
            (r_c_eq.inner_hx, r_c_eq.inner_hy, r_c_eq.base_r),
            (0.0, 0.0, 500_000.0)
        );

        let r_c_wide_drill = PadOffsetRing::from_pad(&make_pad(
            PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            Some(DrillShape::Oval {
                width: Nm(1_600_000),
                height: Nm(800_000),
            }),
            0,
        ));
        assert_eq!(
            (
                r_c_wide_drill.inner_hx,
                r_c_wide_drill.inner_hy,
                r_c_wide_drill.base_r
            ),
            (300_000.0, 0.0, 500_000.0)
        );

        let r_c_tall_drill = PadOffsetRing::from_pad(&make_pad(
            PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            Some(DrillShape::Oval {
                width: Nm(800_000),
                height: Nm(1_600_000),
            }),
            0,
        ));
        assert_eq!(
            (
                r_c_tall_drill.inner_hx,
                r_c_tall_drill.inner_hy,
                r_c_tall_drill.base_r
            ),
            (0.0, 300_000.0, 500_000.0)
        );

        // Rect: no drill, partial drill (only x exceeds), full enclosing drill.
        let r_rect_partial = PadOffsetRing::from_pad(&make_pad(
            PadShape::Rect {
                width: Nm(1_000_000),
                height: Nm(800_000),
            },
            Some(DrillShape::Oval {
                width: Nm(1_400_000),
                height: Nm(800_000),
            }),
            0,
        ));
        assert_eq!(
            (
                r_rect_partial.inner_hx,
                r_rect_partial.inner_hy,
                r_rect_partial.base_r
            ),
            (700_000.0, 400_000.0, 0.0)
        );

        let r_rect_encl = PadOffsetRing::from_pad(&make_pad(
            PadShape::Rect {
                width: Nm(600_000),
                height: Nm(400_000),
            },
            Some(DrillShape::Oval {
                width: Nm(1_400_000),
                height: Nm(1_000_000),
            }),
            0,
        ));
        assert_eq!(
            (
                r_rect_encl.inner_hx,
                r_rect_encl.inner_hy,
                r_rect_encl.base_r
            ),
            (200_000.0, 0.0, 500_000.0)
        );
        // Rect with drill_hx == hx and drill_hy > hy must stay rect (base_r == 0.0), not oval.
        let r_rect_eq_x = PadOffsetRing::from_pad(&make_pad(
            PadShape::Rect {
                width: Nm(1_000_000),
                height: Nm(600_000),
            },
            Some(DrillShape::Oval {
                width: Nm(1_000_000),
                height: Nm(800_000),
            }),
            0,
        ));
        assert_eq!(
            (
                r_rect_eq_x.inner_hx,
                r_rect_eq_x.inner_hy,
                r_rect_eq_x.base_r
            ),
            (500_000.0, 400_000.0, 0.0)
        );

        // Oval: wide and tall.
        let r_oval = PadOffsetRing::from_pad(&make_pad(
            PadShape::Oval {
                width: Nm(1_600_000),
                height: Nm(600_000),
            },
            None,
            0,
        ));
        assert_eq!(
            (r_oval.inner_hx, r_oval.inner_hy, r_oval.base_r),
            (500_000.0, 0.0, 300_000.0)
        );

        // RoundRect: normal, exact boundary drill (drill_hx == hx && drill_hy == hy), and larger drill.
        let r_rr = PadOffsetRing::from_pad(&make_pad(
            PadShape::RoundRect {
                width: Nm(1_600_000),
                height: Nm(1_000_000),
                corner_radius: Nm(200_000),
            },
            None,
            0,
        ));
        assert_eq!(
            (r_rr.inner_hx, r_rr.inner_hy, r_rr.base_r),
            (600_000.0, 300_000.0, 200_000.0)
        );

        let r_rr_eq = PadOffsetRing::from_pad(&make_pad(
            PadShape::RoundRect {
                width: Nm(1_200_000),
                height: Nm(800_000),
                corner_radius: Nm(100_000),
            },
            Some(DrillShape::Oval {
                width: Nm(1_200_000),
                height: Nm(800_000),
            }),
            0,
        ));
        assert_eq!(
            (r_rr_eq.inner_hx, r_rr_eq.inner_hy, r_rr_eq.base_r),
            (200_000.0, 0.0, 400_000.0)
        );

        let r_rr_partial = PadOffsetRing::from_pad(&make_pad(
            PadShape::RoundRect {
                width: Nm(1_200_000),
                height: Nm(800_000),
                corner_radius: Nm(100_000),
            },
            Some(DrillShape::Oval {
                width: Nm(1_400_000),
                height: Nm(600_000),
            }),
            0,
        ));
        assert_eq!(
            (
                r_rr_partial.inner_hx,
                r_rr_partial.inner_hy,
                r_rr_partial.base_r
            ),
            (600_000.0, 300_000.0, 100_000.0)
        );

        // Polygons: off-center rotated polygon with and without drill.
        let off_poly = pcb_core::Polygon::from_rect(Rect::new(
            Point::nm(100_000, 0),
            Point::nm(500_000, 200_000),
        ));
        let r_poly_no_drill = PadOffsetRing::from_pad(&make_pad(
            PadShape::Polygons(vec![off_poly.clone()]),
            None,
            90_000,
        ));
        assert_eq!(
            (
                r_poly_no_drill.inner_hx,
                r_poly_no_drill.inner_hy,
                r_poly_no_drill.base_r
            ),
            (200_000.0, 100_000.0, 0.0)
        );
        // Local center (300_000, 100_000) rotated +90 deg -> (-100_000, +300_000) from (1e6, 2e6).
        assert!((r_poly_no_drill.cx - 900_000.0).abs() < 2.0);
        assert!((r_poly_no_drill.cy - 2_300_000.0).abs() < 2.0);

        let r_poly_drill = PadOffsetRing::from_pad(&make_pad(
            PadShape::Polygons(vec![off_poly]),
            Some(DrillShape::Circle(Nm(800_000))),
            0,
        ));
        // Expanded bbox: x in [-400_000, 500_000] (hx=450_000), y in [-400_000, 400_000] (hy=400_000).
        assert_eq!(
            (
                r_poly_drill.inner_hx,
                r_poly_drill.inner_hy,
                r_poly_drill.base_r
            ),
            (450_000.0, 400_000.0, 0.0)
        );

        // Perimeter + point_and_normal across ALL 8 segments of a 30-degree rotated ring.
        let ring = PadOffsetRing::from_pad(&make_pad(
            PadShape::RoundRect {
                width: Nm(1_000_000),
                height: Nm(600_000),
                corner_radius: Nm(100_000),
            },
            None,
            30_000,
        ));
        // inner_hx = 400_000, inner_hy = 200_000, base_r = 100_000.
        let offset = 50_000.0;
        let r = 150_000.0;
        let expected_perim = 4.0 * 400_000.0 + 4.0 * 200_000.0 + TAU * r;
        assert!((ring.perimeter(offset) - expected_perim).abs() < 1e-3);

        let top_len = 800_000.0;
        let side_len = 400_000.0;
        let arc_len = FRAC_PI_2 * r;
        let total = 2.0 * top_len + 2.0 * side_len + 4.0 * arc_len;
        let (sin30, cos30) = FRAC_PI_6.sin_cos();

        let check_seg = |s: f64, exp_lx: f64, exp_ly: f64, exp_lnx: f64, exp_lny: f64| {
            let (pt, (wnx, wny)) = ring.point_and_normal(s / total, offset);
            let exp_wx = 1_000_000.0 + exp_lx * cos30 - exp_ly * sin30;
            let exp_wy = 2_000_000.0 + exp_lx * sin30 + exp_ly * cos30;
            let exp_wnx = exp_lnx * cos30 - exp_lny * sin30;
            let exp_wny = exp_lnx * sin30 + exp_lny * cos30;
            assert!(
                (pt.x.0 as f64 - exp_wx).abs() <= 2.0 && (pt.y.0 as f64 - exp_wy).abs() <= 2.0,
                "s={s}: got {:?}, expected ({exp_wx}, {exp_wy})",
                pt
            );
            assert!(
                (wnx - exp_wnx).abs() < 1e-5 && (wny - exp_wny).abs() < 1e-5,
                "s={s}: normal got ({wnx}, {wny}), expected ({exp_wnx}, {exp_wny})"
            );
        };

        let b1 = top_len;
        let b2 = b1 + arc_len;
        let b3 = b2 + side_len;
        let b4 = b3 + arc_len;
        let b5 = b4 + top_len;
        let b6 = b5 + arc_len;
        let b7 = b6 + side_len;
        let c45 = std::f64::consts::FRAC_1_SQRT_2;

        // 1. Bottom straight (1/4 along, non-midpoint so -/+ flips are caught)
        check_seg(
            0.25 * top_len,
            -400_000.0 + 0.25 * top_len,
            -(200_000.0 + r),
            0.0,
            -1.0,
        );
        // 2. Bottom-right arc (45 deg)
        check_seg(
            b1 + 0.5 * arc_len,
            400_000.0 + r * c45,
            -200_000.0 - r * c45,
            c45,
            -c45,
        );
        // 3. Right straight (1/4 along)
        check_seg(
            b2 + 0.25 * side_len,
            400_000.0 + r,
            -200_000.0 + 0.25 * side_len,
            1.0,
            0.0,
        );
        // 4. Top-right arc (45 deg)
        check_seg(
            b3 + 0.5 * arc_len,
            400_000.0 + r * c45,
            200_000.0 + r * c45,
            c45,
            c45,
        );
        // 5. Top straight (1/4 along)
        check_seg(
            b4 + 0.25 * top_len,
            400_000.0 - 0.25 * top_len,
            200_000.0 + r,
            0.0,
            1.0,
        );
        // 6. Top-left arc (45 deg)
        check_seg(
            b5 + 0.5 * arc_len,
            -400_000.0 - r * c45,
            200_000.0 + r * c45,
            -c45,
            c45,
        );
        // 7. Left straight (1/4 along)
        check_seg(
            b6 + 0.25 * side_len,
            -(400_000.0 + r),
            200_000.0 - 0.25 * side_len,
            -1.0,
            0.0,
        );
        // 8. Bottom-left arc (45 deg)
        check_seg(
            b7 + 0.5 * arc_len,
            -400_000.0 - r * c45,
            -200_000.0 - r * c45,
            -c45,
            -c45,
        );
    }

    #[test]
    fn split_run_dsu_and_reference_plane_boundaries() {
        // Direct SplitRunDsu::union_with_len test when ra == rb.
        let mut dsu = SplitRunDsu::new(3);
        dsu.union_with_len(0, 1, 1_000.0);
        dsu.union_with_len(0, 1, 500.0);
        let root = dsu.find(1);
        assert!((dsu.run_len_nm[root] - 1_500.0).abs() < 1e-6);

        // Exact 0.1 mm vertical track over void -> fires ReferencePlaneVoid.
        // Via anti-pad exemption with custom zone clearance > 0.2 mm (0.4 mm).
        let mut b =
            Board::builder("ref-plane-bounds", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(gnd),
        );
        let mut board = b.build();
        board.layers[1].role = LayerRole::Power;

        let sol = RoutingSolution {
            tracks: vec![
                // Track 0: exact 0.1 mm vertical track over void at x=15.0, y=5.0..5.1 -> void!
                Track {
                    net: sig,
                    layer: LayerId(0),
                    start: Point::mm(15.0, 5.0),
                    end: Point::mm(15.0, 5.1),
                    width: Nm::from_mm(0.2),
                },
                // Track 1: 1.0 mm vertical track over void at x=22.0, y=5.0..6.0, exempt by via
                // at (22.4, 5.5) with radius 0.3mm + zone clearance 0.4mm = 0.7mm >= sqrt(0.4^2+0.5^2)=0.64mm.
                Track {
                    net: sig,
                    layer: LayerId(0),
                    start: Point::mm(22.0, 5.0),
                    end: Point::mm(22.0, 6.0),
                    width: Nm::from_mm(0.2),
                },
                // Track 2: 0.09 mm track over void -> below REF_PLANE_MIN_TRACK_LEN_NM, exempt.
                Track {
                    net: sig,
                    layer: LayerId(0),
                    start: Point::mm(15.0, 12.0),
                    end: Point::mm(15.0, 12.09),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![Via::standard(
                gnd,
                Point::mm(22.4, 5.5),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                LayerId(0),
                LayerId(1),
            )],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.4)),
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 8.0, 18.0))],
            }],
        };
        let rep = check_drc(&board, &sol);
        let voids: Vec<_> = rep
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
            .collect();
        assert_eq!(
            voids.len(),
            1,
            "only exact 0.1mm track#0 should fire void: {voids:?}"
        );
        assert!(matches!(
            &voids[0].kind,
            ViolationKind::ReferencePlaneVoid { item, .. } if item == "track#0(N2)"
        ));

        // Split-plane crossing bridged by TWO consecutive short unretained segments inside a gap,
        // plus an inter-track junction crossing across a 1000nm snap-grid boundary.
        let mut b2 = Board::builder("split-bridge", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(2);
        let pwr_a = b2.add_net("PWR_A");
        let pwr_b = b2.add_net("PWR_B");
        let sig2 = b2.add_net("SIG2");
        let sig3 = b2.add_net("SIG3");
        let mut board2 = b2.build();
        board2.layers[1].role = LayerRole::Power;

        let sol2 = RoutingSolution {
            tracks: vec![
                // SIG2: track#0 over PWR_A (2.0mm exact) -> two short bridge segments inside gap
                // (10.0..10.5 and 10.5..11.0) -> track#3 over PWR_B (2.0mm exact).
                Track {
                    net: sig2,
                    layer: LayerId(0),
                    start: Point::mm(8.0, 5.0),
                    end: Point::mm(10.0, 5.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: sig2,
                    layer: LayerId(0),
                    start: Point::mm(10.0, 5.0),
                    end: Point::mm(10.5, 5.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: sig2,
                    layer: LayerId(0),
                    start: Point::mm(10.5, 5.0),
                    end: Point::mm(11.0, 5.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: sig2,
                    layer: LayerId(0),
                    start: Point::mm(11.0, 5.0),
                    end: Point::mm(13.0, 5.0),
                    width: Nm::from_mm(0.2),
                },
                // SIG3: junction across snap-grid boundary (x = 9_999_600 vs 10_000_400, diff 800nm <= 1000nm).
                // End track#5 at 15mm so its covered run over PWR_B [11, 20] is >= 2.0 mm.
                Track {
                    net: sig3,
                    layer: LayerId(0),
                    start: Point::nm(7_000_000, 12_000_000),
                    end: Point::nm(9_999_600, 12_000_000),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: sig3,
                    layer: LayerId(0),
                    start: Point::nm(10_000_400, 12_000_000),
                    end: Point::nm(15_000_000, 12_000_000),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![
                FilledZone {
                    net: pwr_a,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.2)),
                    polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 10.0, 18.0))],
                },
                FilledZone {
                    net: pwr_b,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.2)),
                    polygons: vec![FilledPolygon::solid(rect_poly(11.0, 1.0, 20.0, 18.0))],
                },
            ],
        };
        let rep2 = check_drc(&board2, &sol2);
        let splits: Vec<_> = rep2
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
            .collect();
        assert!(
            splits.iter().any(|v| matches!(
                &v.kind,
                ViolationKind::ReferencePlaneSplitCrossing { net, .. } if *net == sig2
            )),
            "two-segment unretained bridge across split gap must fire crossing: {splits:?}"
        );
        assert!(
            splits.iter().any(|v| matches!(
                &v.kind,
                ViolationKind::ReferencePlaneSplitCrossing { net, item, .. }
                    if *net == sig3 && item == "track#4(N4)"
            )),
            "snap-grid-crossing junction must fire crossing on track#4: {splits:?}"
        );
    }

    #[test]
    fn filled_zone_unflashed_via_and_zero_hole_clearance_boundaries() {
        let mut b = Board::builder("zone-edge", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_tht_pad(
            "P_THT",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(sig),
        );
        let mut board = b.build();
        board.rules.min_clearance = Some(Nm::from_mm(0.20));
        board.rules.min_hole_clearance = Some(Nm::from_mm(0.35));

        let mut unflashed = Via::standard(
            sig,
            Point::mm(10.25, 5.0),
            Nm::from_mm(0.6),
            Nm::from_mm(0.2),
            LayerId(0),
            LayerId(1),
        );
        unflashed.flashed_layers = Some(pcb_core::LayerSet::Some(vec![]));

        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![unflashed],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::solid(rect_poly(4.0, 2.0, 10.0, 8.0))],
            }],
        };

        let rep = check_drc(&board, &sol);
        // Unflashed via at x=10.25, drill r=0.10mm, zone right edge at x=10.0 -> actual = 0.15mm (150_000nm).
        assert!(
            rep.violations.iter().any(|v| matches!(
                &v.kind,
                ViolationKind::Clearance { item_b, actual_nm: 150_000, .. }
                    | ViolationKind::HoleClearance { item_b, actual_nm: 150_000, .. }
                    if item_b.starts_with("via#0")
            )),
            "unflashed via near zone must report 150_000nm barrel clearance: {:?}",
            rep.violations
        );

        // Zero min_hole_clearance must not emit HoleClearance even when zone overlaps THT drill.
        board.rules.min_hole_clearance = Some(Nm::ZERO);
        let rep0 = check_drc(&board, &sol);
        assert!(
            !rep0
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::HoleClearance { .. })),
            "zero min_hole_clearance must not emit HoleClearance: {:?}",
            rep0.violations
        );
    }

    #[test]
    fn thermal_spokes_and_copper_sliver_additional_boundaries() {
        // 1. Starved thermal: foreign-net track touching pad must NOT exempt it, and non-contacting
        //    same-net zone with overlapping bbox must NOT count as contacting.
        let mut b = Board::builder("thermal-extra", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        let other = b.add_net("OTHER");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        let mut board = b.build();
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId(0),
            outline: rect_poly(1.0, 1.0, 19.0, 19.0),
            priority: 1,
            clearance: Nm::from_mm(0.2),
            min_thickness: Nm::from_mm(0.25),
            pad_connection: PadConnection::Thermal,
            thermal_gap: Nm::from_mm(0.5),
            thermal_bridge_width: Nm::from_mm(0.5),
            min_resolved_spokes: Some(2),
            island_removal: pcb_core::IslandRemoval::Always,
        });
        // Add an invalid-layer zone outline too (skipped cleanly).
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId(99),
            outline: rect_poly(1.0, 1.0, 19.0, 19.0),
            priority: 10,
            clearance: Nm::from_mm(0.2),
            min_thickness: Nm::from_mm(0.25),
            pad_connection: PadConnection::Thermal,
            thermal_gap: Nm::from_mm(0.5),
            thermal_bridge_width: Nm::from_mm(0.5),
            min_resolved_spokes: Some(2),
            island_removal: pcb_core::IslandRemoval::Always,
        });

        // 1-spoke thermal polygon around (10, 10).
        let poly_1spoke = make_one_or_two_spoke_poly(10.0, 10.0, 0.5, 1.0, 0.5, None);
        let sol = RoutingSolution {
            tracks: vec![
                // Foreign-net track touching P1 -> must NOT exempt P1 from StarvedThermal.
                Track {
                    net: other,
                    layer: LayerId(0),
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(12.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![poly_1spoke],
            }],
        };
        let rep = check_drc(&board, &sol);
        assert!(
            rep.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::StarvedThermal {
                    resolved_spokes: 1,
                    required_spokes: 2,
                    ..
                }
            )),
            "foreign-net track must not exempt StarvedThermal: {:?}",
            rep.violations
        );

        // 2. CopperSliver exact angle_mdeg + chord_nm verification, plus invalid-layer and
        //    unflashed via handling.
        let mut bs = Board::builder("sliver-exact", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let ns = bs.add_net("N1");
        let board_s = bs.build();
        let half_rad = (15.0_f64 / 2.0).to_radians();
        let dx = 4.0;
        let dy = dx * half_rad.tan();
        let wedge = Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(10.0, 10.0 - dy),
            Point::mm(10.0 + dx, 10.0),
            Point::mm(10.0, 10.0 + dy),
            Point::mm(10.0, 18.0),
            Point::mm(2.0, 18.0),
        ]);
        let mut unflashed_via = Via::standard(
            ns,
            Point::mm(5.0, 5.0),
            Nm::from_mm(0.6),
            Nm::from_mm(0.2),
            LayerId(0),
            LayerId(1),
        );
        unflashed_via.flashed_layers = Some(pcb_core::LayerSet::Single(LayerId(1)));
        let sol_s = RoutingSolution {
            tracks: vec![],
            vias: vec![
                // Invalid start_layer and invalid end_layer vias (must be skipped without panic).
                Via::standard(
                    ns,
                    Point::mm(5.0, 5.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.2),
                    LayerId(99),
                    LayerId(1),
                ),
                Via::standard(
                    ns,
                    Point::mm(5.0, 5.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.2),
                    LayerId(0),
                    LayerId(99),
                ),
                unflashed_via,
            ],
            zones: vec![FilledZone {
                net: ns,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::solid(wedge.clone())],
            }],
        };
        let rep_s = check_drc(&board_s, &sol_s);
        let sliver = rep_s
            .violations
            .iter()
            .find(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
            .expect("expected 15 deg CopperSliver");
        if let ViolationKind::CopperSliver {
            angle_mdeg,
            chord_nm,
            ..
        } = sliver.kind
        {
            assert!(
                (angle_mdeg as i64 - 15_000).abs() <= 50,
                "expected ~15000 mdeg, got {angle_mdeg}"
            );
            let expected_chord = (2.0 * dy * 1e6).round() as i64;
            assert!(
                (chord_nm - expected_chord).abs() <= 50,
                "expected ~{expected_chord} nm chord, got {chord_nm}"
            );
        }

        // 3. Flashed via covering the sliver tip eliminates the sliver on L0; unflashed,
        //    non-spanning, or invalid-layer via at the tip does NOT eliminate it.
        let tip = Point::mm(10.0 + dx, 10.0);
        let check_tip_via = |via: Via| -> bool {
            let sol_v = RoutingSolution {
                tracks: vec![],
                vias: vec![via],
                zones: vec![FilledZone {
                    net: ns,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.2)),
                    polygons: vec![FilledPolygon::solid(wedge.clone())],
                }],
            };
            check_drc(&board_s, &sol_v)
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
        };
        // Flashed through-via covering tip eliminates sliver.
        assert!(!check_tip_via(Via::standard(
            ns,
            tip,
            Nm::from_mm(1.2),
            Nm::from_mm(0.3),
            LayerId(0),
            LayerId(1),
        )));
        // Invalid start_layer or end_layer via at tip must be ignored -> sliver remains.
        assert!(check_tip_via(Via::standard(
            ns,
            tip,
            Nm::from_mm(1.2),
            Nm::from_mm(0.3),
            LayerId(99),
            LayerId(0),
        )));
        assert!(check_tip_via(Via::standard(
            ns,
            tip,
            Nm::from_mm(1.2),
            Nm::from_mm(0.3),
            LayerId(0),
            LayerId(99),
        )));
        // Non-spanning via (only L1) at tip -> sliver remains on L0.
        assert!(check_tip_via(Via::standard(
            ns,
            tip,
            Nm::from_mm(1.2),
            Nm::from_mm(0.3),
            LayerId(1),
            LayerId(1),
        )));
        // Spanning L0..L1 but unflashed on L0 -> sliver remains on L0.
        let mut via_unflashed_l0 = Via::standard(
            ns,
            tip,
            Nm::from_mm(1.2),
            Nm::from_mm(0.3),
            LayerId(0),
            LayerId(1),
        );
        via_unflashed_l0.flashed_layers = Some(pcb_core::LayerSet::Single(LayerId(1)));
        assert!(check_tip_via(via_unflashed_l0));
    }

    #[test]
    fn count_resolved_thermal_spokes_direct_precision_and_edge_cases() {
        use crate::spatial::IndexedZonePoly;
        use pcb_core::spatial::IndexedFilledPolygon;

        let make_zone_outline = |gap_mm: f64, min_w_mm: f64| ZoneOutline {
            net: NetId(1),
            layer: LayerId(0),
            outline: rect_poly(0.0, 0.0, 20.0, 20.0),
            priority: 1,
            clearance: Nm::from_mm(0.2),
            min_thickness: Nm::from_mm(min_w_mm),
            pad_connection: PadConnection::Thermal,
            thermal_gap: Nm::from_mm(gap_mm),
            thermal_bridge_width: Nm::from_mm(min_w_mm),
            min_resolved_spokes: Some(2),
            island_removal: pcb_core::IslandRemoval::Always,
        };
        fn wrap_poly(fp: &FilledPolygon) -> IndexedZonePoly<'_> {
            let indexed = IndexedFilledPolygon::new(fp);
            IndexedZonePoly {
                zone_idx: 0,
                poly_idx: 0,
                net: NetId(1),
                layer: LayerId(0),
                layer_slot: 0,
                kind: FilledZoneKind::Pour,
                clearance: None,
                bbox: indexed.bbox().unwrap(),
                indexed,
            }
        }

        // Square pad 1.0x1.0mm at (10, 10), gap = 0.5mm (d_in=0.1, d_mid=0.25, d_hi=0.4, d_out=0.55).
        // Right pad edge is at x=10.5. Spoke along +X has width along Y (exercises dy).
        let mut b = Board::builder("direct-spokes", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let n1 = b.add_net("N1");
        b.add_pad(
            "P_RECT",
            Point::mm(10.0, 10.0),
            PadShape::Rect {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(1.0),
            },
            0,
            pcb_core::LayerSet::Single(LayerId(0)),
            Some(n1),
            None,
        );
        let pad_rect = b.build().pads[0].clone();
        let zo = make_zone_outline(0.5, 0.20); // min_spoke_width = 200_000, d_out = 550_000

        // 1. Exact spoke width boundary: 198_500nm (+ 2_000 tol >= 200_000 -> 1) vs 197_000nm (< -> 0).
        let fp_pass = FilledPolygon::solid(Polygon::from_rect(Rect::new(
            Point::nm(10_500_000, 10_000_000 - 99_250),
            Point::nm(11_100_000, 10_000_000 + 99_250),
        )));
        let zp_pass = wrap_poly(&fp_pass);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_pass]),
            1
        );

        let fp_fail = FilledPolygon::solid(Polygon::from_rect(Rect::new(
            Point::nm(10_500_000, 10_000_000 - 98_000),
            Point::nm(11_100_000, 10_000_000 + 98_000),
        )));
        let zp_fail = wrap_poly(&fp_fail);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_fail]),
            0
        );

        // 2. Missing d_in (starts at x=10.65 > 10.5+0.10): hits d_mid, d_hi, d_out, misses d_in -> 0.
        let fp_no_in = FilledPolygon::solid(rect_poly(10.65, 9.8, 11.2, 10.2));
        let zp_no_in = wrap_poly(&fp_no_in);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_no_in]),
            0
        );

        // 3. Stops short of d_out (ends at x=11.02 < 10.5+0.55=11.05): hits d_in, d_mid, d_hi, misses d_out -> 0.
        let fp_no_out = FilledPolygon::solid(rect_poly(10.5, 9.8, 11.02, 10.2));
        let zp_no_out = wrap_poly(&fp_no_out);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_no_out]),
            0
        );

        // 3b. min_spoke_width = 0.08mm -> min_spoke_width * 0.25 = 0.02mm (unclamped!), d_out = 0.52mm.
        //     Spoke ending at x=11.03 (0.53mm from pad edge) passes `*` (0.52mm) and fails `+`/`/` (clamped 0.55mm).
        let zo_small_w = make_zone_outline(0.5, 0.08);
        let fp_mid_out = FilledPolygon::solid(rect_poly(10.5, 9.9, 11.03, 10.1));
        let zp_mid_out = wrap_poly(&fp_mid_out);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_rect, &zo_small_w, &[&zp_mid_out]),
            1
        );

        // 4. Wide spoke (frac >= 0.5) on small circular pad where chord < min_spoke_width < run_arc_nm.
        // Circle pad r=0.2mm, gap=0.2mm (d_mid=0.1mm, ring r=0.3mm, perimeter=1.885mm).
        // Copper covers y <= 10.25 (leaves tiny arc at top ~70 deg open, so frac ≈ 0.80 >= 0.5,
        // chord ≈ 0.34mm, arc ≈ 1.51mm). With min_spoke_width = 0.60mm: arc > 0.60 > chord!
        let mut b_sm = Board::builder("wide-arc", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let n_sm = b_sm.add_net("N1");
        b_sm.add_smd_circle_pad(
            "P_SM",
            Point::mm(10.0, 10.0),
            Nm::from_mm(0.4),
            LayerId(0),
            Some(n_sm),
        );
        let pad_sm = b_sm.build().pads[0].clone();
        let zo_wide = make_zone_outline(0.2, 0.60);
        let fp_wide = FilledPolygon::solid(rect_poly(5.0, 5.0, 15.0, 10.25));
        let zp_wide = wrap_poly(&fp_wide);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_sm, &zo_wide, &[&zp_wide]),
            1
        );
        // With min_spoke_width = 1.70mm (> run_arc_nm 1.51mm, < frac + perimeter 1.885mm) -> 0.
        let zo_too_wide = make_zone_outline(0.2, 1.70);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_sm, &zo_too_wide, &[&zp_wide]),
            0
        );

        // 5. Polygonal L-shaped pad: copper sitting inside the concave cutout at distance >= gap*0.95
        //    from the actual L-shape (even though it lies on the bbox offset ring!) must NOT count.
        //    Right edge of L-shape top-right indent is at x=9.6, y=9.6. With gap=0.5mm, gap*0.95=0.475mm.
        //    Bbox right edge is at x=11.0 -> offset ring at d_mid=0.25 runs along x=11.25, y in [9.0..11.0].
        //    At (11.25, 10.075), distance to L-shape top-right corner (11.0, 9.6) is
        //    hypot(0.25, 0.475) = 0.537mm; for a notched square indented by 0.225mm (x=10.775, y in [9.5..10.5]),
        //    a point on the ring at (11.25, 10.0) has EXACT distance 11.25 - 10.775 = 0.475mm == gap*0.95!
        let notched_sq = Polygon::new(vec![
            Point::mm(-1.0, -1.0),
            Point::mm(1.0, -1.0),
            Point::mm(1.0, -0.8),
            Point::mm(0.775, -0.8),
            Point::mm(0.775, 0.8),
            Point::mm(1.0, 0.8),
            Point::mm(1.0, 1.0),
            Point::mm(-1.0, 1.0),
        ]);
        let mut b_poly = Board::builder("l-pad", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let n_poly = b_poly.add_net("N1");
        b_poly.add_pad(
            "P_L",
            Point::mm(10.0, 10.0),
            PadShape::Polygons(vec![notched_sq]),
            0,
            pcb_core::LayerSet::Single(LayerId(0)),
            Some(n_poly),
            None,
        );
        let pad_l = b_poly.build().pads[0].clone();
        let zo_l = make_zone_outline(0.5, 0.25);
        // Copper covering [10.8, 12.0] x [9.8, 10.2] right in the center of the 0.225mm notch: on the
        // ring at x=11.25, distance to notch wall x=10.775 is EXACTLY 0.475mm == gap * 0.95 (and
        // distance to notch corners at y=9.2/10.8 is >= 0.65mm) -> rejected (`<` not `<=`, `*` not `+`/`/`).
        let fp_concave = FilledPolygon::solid(rect_poly(10.8, 9.8, 12.0, 10.2));
        let zp_concave = wrap_poly(&fp_concave);
        assert_eq!(
            count_resolved_thermal_spokes(&pad_l, &zo_l, &[&zp_concave]),
            0
        );
        // Copper touching the left arm [8.0, 9.0] x [9.6, 10.4] IS within gap*0.95 (dist=0.25mm) -> 1 spoke.
        let fp_arm = FilledPolygon::solid(rect_poly(8.0, 9.6, 9.0, 10.4));
        let zp_arm = wrap_poly(&fp_arm);
        assert_eq!(count_resolved_thermal_spokes(&pad_l, &zo_l, &[&zp_arm]), 1);
    }

    #[test]
    fn starved_thermal_and_split_plane_remaining_branches() {
        // 1. Starved thermal:
        //    (a) Valid-layer unpoured ZoneOutline on L1 overlapping a pad (kills `|| -> &&` on L1139)
        //    (b) thermal_gap == 0 with min_resolved_spokes == 2 (kills `|| -> &&` on L1199)
        //    (c) Contacting zone with 0 spokes (isolated pad island inside void, kills `> -> >=` on L1243)
        //    (d) Non-contacting zone whose bbox overlaps pad_contact_bb (kills `&& -> ||` on L1228)
        let mut b = Board::builder("st-rem", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "P_L1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P_ZERO_GAP",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P_ISOLATED",
            Point::mm(25.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P_BBOX_ONLY",
            Point::mm(35.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        let mut board = b.build();
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId(1), // NOT poured on L1!
            outline: rect_poly(1.0, 1.0, 9.0, 9.0),
            priority: 1,
            clearance: Nm::from_mm(0.2),
            min_thickness: Nm::from_mm(0.25),
            pad_connection: PadConnection::Thermal,
            thermal_gap: Nm::from_mm(0.5),
            thermal_bridge_width: Nm::from_mm(0.5),
            min_resolved_spokes: Some(2),
            island_removal: pcb_core::IslandRemoval::Always,
        });
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId(0),
            outline: rect_poly(1.0, 1.0, 18.0, 19.0),
            priority: 1,
            clearance: Nm::from_mm(0.2),
            min_thickness: Nm::from_mm(0.25),
            pad_connection: PadConnection::Thermal,
            thermal_gap: Nm::ZERO, // thermal_gap <= 0 -> exempt!
            thermal_bridge_width: Nm::from_mm(0.5),
            min_resolved_spokes: Some(2),
            island_removal: pcb_core::IslandRemoval::Always,
        });
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId(0),
            outline: rect_poly(20.0, 1.0, 39.0, 19.0),
            priority: 1,
            clearance: Nm::from_mm(0.2),
            min_thickness: Nm::from_mm(0.25),
            pad_connection: PadConnection::Thermal,
            thermal_gap: Nm::from_mm(0.5),
            thermal_bridge_width: Nm::from_mm(0.5),
            min_resolved_spokes: Some(2),
            island_removal: pcb_core::IslandRemoval::Always,
        });

        // L-shaped zone around P_BBOX_ONLY at (35, 10) whose bbox [34.5..37.0] x [9.8..11.5]
        // overlaps P_BBOX_ONLY, does NOT touch P_BBOX_ONLY (r=0.5), and passes through d_in..d_out
        // ONLY on the +X side (top arm is at y>=11.2, beyond d_out=11.05), so if falsely added to
        // `contacting` it reports exactly 1 spoke < 2 and fires StarvedThermal!
        let l_non_contact = Polygon::new(vec![
            Point::mm(34.5, 11.2),
            Point::mm(35.55, 11.2),
            Point::mm(35.55, 9.8),
            Point::mm(37.0, 9.8),
            Point::mm(37.0, 11.5),
            Point::mm(34.5, 11.5),
        ]);
        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![
                    // Single spoke touching P_ZERO_GAP only on the +X side (not full-loop), so
                    // bypassing `thermal_gap <= 0` would count 1 spoke < 2 and fire StarvedThermal!
                    FilledPolygon::solid(rect_poly(10.4, 9.7, 13.0, 10.3)),
                    // Isolated island touching P_ISOLATED at (25, 10) with 0 spokes across thermal gap.
                    FilledPolygon::solid(rect_poly(24.7, 9.7, 25.3, 10.3)),
                    FilledPolygon::solid(l_non_contact),
                ],
            }],
        };
        let rep = check_drc(&board, &sol);
        assert!(
            !rep.violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
            "none of P_L1, P_ZERO_GAP, P_ISOLATED, P_BBOX_ONLY should fire StarvedThermal: {:?}",
            rep.violations
        );

        // 2. Reference plane remaining branches:
        //    - Via anti-pad diagonal miss (inside bbox, outside Euclidean radius) -> fires Void.
        //    - Overlapping same-net polygons (not ambiguous) vs different-net polygons (ambiguous).
        //    - Exact 1_999_999 nm run length retained (`<` not `<=`).
        //    - 3.0mm track with 1.5mm over PWR_A (`step_nm = len / (n-1)`, kills `/ -> *`).
        //    - Cross-cell snap on BOTH x and y, plus 1500nm non-snap misses in x and y separately.
        //    - 1.5mm over PWR_A meeting 1.5mm over PWR_B at junction (must NOT union different nets!).
        //    - Genuine 2-segment unretained bridge across gap (PWR_A -> gap -> PWR_B fires,
        //      PWR_A -> gap -> PWR_A does NOT fire).
        let mut br = Board::builder("ref-rem", Rect::from_mm(0.0, 0.0, 60.0, 40.0)).layers(2);
        let pwr_a = br.add_net("PWR_A");
        let pwr_b = br.add_net("PWR_B");
        let s_void = br.add_net("S_VOID");
        let s_ambig = br.add_net("S_AMBIG");
        let s_exact = br.add_net("S_EXACT");
        let s_short_step = br.add_net("S_STEP");
        let s_nosnap_x = br.add_net("S_NOSNAP_X");
        let s_nosnap_y = br.add_net("S_NOSNAP_Y");
        let s_diff_junc = br.add_net("S_DIFF_JUNC");
        let s_bridge_diff = br.add_net("S_BRIDGE_DIFF");
        let s_bridge_same = br.add_net("S_BRIDGE_SAME");
        let mut board_r = br.build();
        board_r.layers[1].role = LayerRole::Power;

        let sol_r = RoutingSolution {
            tracks: vec![
                // S_VOID: over void at (45.0, 5.0..5.2), via at (45.55, 5.65) -> dx=0.55, dy=0.45,
                // r=0.3+0.4=0.70, dist=0.7106 > 0.70 (inside bbox, outside circle -> MUST fire void!).
                Track {
                    net: s_void,
                    layer: LayerId(0),
                    start: Point::mm(45.0, 5.0),
                    end: Point::mm(45.0, 5.2),
                    width: Nm::from_mm(0.2),
                },
                // S_AMBIG: runs from [2, 10] (where BOTH PWR_A and PWR_B overlap -> ambiguous)
                // into [11, 16] (pure PWR_B) -> 0 crossings; if guard->false, [2, 10] becomes PWR_A
                // and falsely fires PWR_A -> PWR_B!
                Track {
                    net: s_ambig,
                    layer: LayerId(0),
                    start: Point::mm(2.0, 35.0),
                    end: Point::mm(16.0, 35.0),
                    width: Nm::from_mm(0.2),
                },
                // S_EXACT: exact 1_999_999 nm over PWR_A (covered by two overlapping PWR_A polys)
                // meeting across BOTH x and y snap-grid boundaries (9_999_600, 11_999_600) to
                // (10_000_400, 12_000_400) -> 3mm over PWR_B -> MUST fire crossing!
                Track {
                    net: s_exact,
                    layer: LayerId(0),
                    start: Point::nm(7_999_601, 11_999_600),
                    end: Point::nm(9_999_600, 11_999_600),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_exact,
                    layer: LayerId(0),
                    start: Point::nm(10_000_400, 12_000_400),
                    end: Point::nm(15_000_000, 12_000_400),
                    width: Nm::from_mm(0.2),
                },
                // S_STEP: 5.0mm track from x=8.3 to x=13.3 (n=4, step_nm=1.667mm, samples at
                // 8.33(A), 9.97(A), 11.63(B), 13.3(B) -> A run=1.667mm < 2.0mm, B run=1.667mm < 2.0mm -> 0 crossings;
                // if step_nm uses `*` instead of `/`, both become 15mm >= 2.0mm and falsely fire!).
                Track {
                    net: s_short_step,
                    layer: LayerId(0),
                    start: Point::mm(8.3, 16.0),
                    end: Point::mm(13.3, 16.0),
                    width: Nm::from_mm(0.2),
                },
                // S_NOSNAP_X: two 3mm tracks separated by 1500nm in x (> 1000nm snap) -> 0 crossings.
                Track {
                    net: s_nosnap_x,
                    layer: LayerId(0),
                    start: Point::nm(7_000_000, 18_000_000),
                    end: Point::nm(9_999_200, 18_000_000),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_nosnap_x,
                    layer: LayerId(0),
                    start: Point::nm(10_000_700, 18_000_000),
                    end: Point::nm(15_000_000, 18_000_000),
                    width: Nm::from_mm(0.2),
                },
                // S_NOSNAP_Y: two 3mm tracks with same x=10_000_000, separated by 1500nm in y -> 0 crossings.
                Track {
                    net: s_nosnap_y,
                    layer: LayerId(0),
                    start: Point::nm(7_000_000, 20_000_000),
                    end: Point::nm(10_000_000, 20_000_000),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_nosnap_y,
                    layer: LayerId(0),
                    start: Point::nm(10_000_000, 20_001_500),
                    end: Point::nm(15_000_000, 20_001_500),
                    width: Nm::from_mm(0.2),
                },
                // S_DIFF_JUNC: 1.5mm over PWR_A [20, 24.9995] meeting 1.5mm over PWR_B [25.0002, 30]
                // across 700nm snap gap -> each run is 1.5mm < 2.0mm -> 0 crossings!
                // If `&&` -> `||` on plane_net equality, they union into 3.0mm >= 2.0mm and falsely fire!
                Track {
                    net: s_diff_junc,
                    layer: LayerId(0),
                    start: Point::nm(23_499_500, 5_000_000),
                    end: Point::nm(24_999_500, 5_000_000),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_diff_junc,
                    layer: LayerId(0),
                    start: Point::nm(25_000_200, 5_000_000),
                    end: Point::nm(26_500_200, 5_000_000),
                    width: Nm::from_mm(0.2),
                },
                // S_BRIDGE_DIFF: genuinely unretained 2-segment bridge inside gap (10.0, 11.0):
                // track over PWR_A [5.0..10.2] -> unretained [10.2..10.5] -> unretained [10.5..10.8]
                // -> track over PWR_B [10.8..16.0] -> MUST fire crossing!
                Track {
                    net: s_bridge_diff,
                    layer: LayerId(0),
                    start: Point::mm(5.0, 24.0),
                    end: Point::mm(10.2, 24.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_bridge_diff,
                    layer: LayerId(0),
                    start: Point::mm(10.2, 24.0),
                    end: Point::mm(10.5, 24.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_bridge_diff,
                    layer: LayerId(0),
                    start: Point::mm(10.5, 24.0),
                    end: Point::mm(10.8, 24.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_bridge_diff,
                    layer: LayerId(0),
                    start: Point::mm(10.8, 24.0),
                    end: Point::mm(16.0, 24.0),
                    width: Nm::from_mm(0.2),
                },
                // S_BRIDGE_SAME: unretained bridge connecting PWR_A back to PWR_A -> MUST NOT fire!
                Track {
                    net: s_bridge_same,
                    layer: LayerId(0),
                    start: Point::mm(5.0, 26.0),
                    end: Point::mm(10.2, 26.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_bridge_same,
                    layer: LayerId(0),
                    start: Point::mm(10.2, 26.0),
                    end: Point::mm(10.5, 26.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_bridge_same,
                    layer: LayerId(0),
                    start: Point::mm(10.5, 26.0),
                    end: Point::mm(10.2, 28.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: s_bridge_same,
                    layer: LayerId(0),
                    start: Point::mm(10.2, 28.0),
                    end: Point::mm(5.0, 28.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![Via::standard(
                pwr_a,
                Point::mm(45.55, 5.65),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                LayerId(0),
                LayerId(1),
            )],
            zones: vec![
                FilledZone {
                    net: pwr_a,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.4)),
                    polygons: vec![
                        FilledPolygon::solid(rect_poly(1.0, 1.0, 10.0, 38.0)),
                        // Second overlapping same-net PWR_A polygon over S_EXACT (tests prev == za.net).
                        FilledPolygon::solid(rect_poly(7.0, 11.0, 10.0, 13.0)),
                        // Adjacent to PWR_B at x=25 for S_DIFF_JUNC (separated by 700nm so endpoints aren't ambiguous).
                        FilledPolygon::solid(Polygon::from_rect(Rect::new(
                            Point::nm(20_000_000, 2_000_000),
                            Point::nm(24_999_500, 8_000_000),
                        ))),
                    ],
                },
                FilledZone {
                    net: pwr_b,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Pour,
                    clearance: Some(Nm::from_mm(0.4)),
                    polygons: vec![
                        FilledPolygon::solid(rect_poly(11.0, 1.0, 18.0, 38.0)),
                        // Overlaps PWR_A over S_AMBIG [1, 10] x [33, 38] (tests prev != za.net).
                        FilledPolygon::solid(rect_poly(1.0, 33.0, 10.0, 38.0)),
                        // Adjacent to PWR_A at x=25 for S_DIFF_JUNC.
                        FilledPolygon::solid(Polygon::from_rect(Rect::new(
                            Point::nm(25_000_200, 2_000_000),
                            Point::nm(30_000_000, 8_000_000),
                        ))),
                    ],
                },
            ],
        };
        let rep_r = check_drc(&board_r, &sol_r);
        assert!(
            rep_r.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::ReferencePlaneVoid { net, .. } if net == s_void
            )),
            "diagonal via miss outside antipad radius must fire ReferencePlaneVoid"
        );
        let split_nets: Vec<NetId> = rep_r
            .violations
            .iter()
            .filter_map(|v| match v.kind {
                ViolationKind::ReferencePlaneSplitCrossing { net, .. } => Some(net),
                _ => None,
            })
            .collect();
        assert!(
            split_nets.contains(&s_exact),
            "S_EXACT must fire crossing: {split_nets:?}"
        );
        assert!(
            split_nets.contains(&s_bridge_diff),
            "S_BRIDGE_DIFF must fire crossing: {split_nets:?}"
        );
        assert!(
            !split_nets.contains(&s_ambig),
            "S_AMBIG must not fire crossing"
        );
        assert!(
            !split_nets.contains(&s_short_step),
            "S_STEP must not fire crossing"
        );
        assert!(
            !split_nets.contains(&s_nosnap_x),
            "S_NOSNAP_X must not fire crossing"
        );
        assert!(
            !split_nets.contains(&s_nosnap_y),
            "S_NOSNAP_Y must not fire crossing"
        );
        assert!(
            !split_nets.contains(&s_diff_junc),
            "S_DIFF_JUNC must not fire crossing"
        );
        assert!(
            !split_nets.contains(&s_bridge_same),
            "S_BRIDGE_SAME must not fire crossing"
        );
    }
}
