mod reference_planes;
mod slivers;
mod starved_thermals;
#[cfg(test)]
mod tests;

pub(crate) use slivers::check_copper_slivers;

use pcb_core::distance::{
    indexed_filled_polygon_overlaps_keepout_nm,
    indexed_filled_polygon_to_board_margin_closest_within_nm,
    indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm,
    indexed_filled_polygon_to_indexed_polygon_closest_within_nm,
    pad_drill_to_indexed_filled_polygon_closest_within_nm,
    pad_to_indexed_filled_polygon_closest_within_nm,
    point_to_indexed_filled_polygon_closest_within_nm,
    segment_to_indexed_filled_polygon_closest_within_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{CopperGraphicShape, DrillShape, Nm, Pad, Point, Rect, Segment};

use crate::checks::{
    BarrelClearanceReport, is_barrel_only_on_layer, push_barrel_only_clearance,
    push_barrel_only_item_clearance, via_has_flashed_ring,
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
    if ctx.solution.zones.is_empty() {
        return Vec::new();
    }

    let layer_count = ctx.valid_layers.len();
    let mut zone_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    for (flat_i, za) in indexed_zones.iter().enumerate() {
        let excess = ctx.net_index.zone_excess_clearance(za.net, za.clearance);
        zone_entries_by_layer[za.layer_slot as usize].push(AabbEntry {
            bbox: za.bbox.expand(excess),
            index: flat_i as u32,
        });
    }
    let zone_trees: Vec<AabbTree> = zone_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();

    let mut hit_indices: Vec<u32> = Vec::new();
    let mut item_violations: Vec<(u32, DrcViolation)> = Vec::new();

    check_zone_substrate_and_keepouts(
        ctx,
        indexed_zones,
        zone_layer_slots,
        zone_poly_ranges,
        &mut hit_indices,
        violations,
    );
    check_zone_track_clearances(
        ctx,
        &feature_trees.track_trees,
        indexed_zones,
        &mut item_violations,
        violations,
    );
    check_zone_pad_clearances(
        ctx,
        &feature_trees.pad_trees,
        indexed_zones,
        &mut item_violations,
        violations,
    );
    check_zone_via_clearances(
        ctx,
        &feature_trees.via_trees,
        indexed_zones,
        &mut item_violations,
        violations,
    );
    check_zone_zone_clearances(
        ctx,
        &zone_trees,
        indexed_zones,
        &mut item_violations,
        violations,
    );
    check_zone_copper_graphic_clearances(ctx, indexed_zones, &mut item_violations, violations);

    // 7f. Starved Thermal Relief verification (zero-dependency mid-gap ring-crossing).
    if !ctx.board.zones.is_empty() {
        starved_thermals::check_starved_thermals(ctx, feature_trees, indexed_zones, violations);
    }

    // 7g. Adjacent Reference Plane return-path diagnostics (ADR-0022).
    reference_planes::check_reference_planes(ctx, feature_trees, indexed_zones, violations);

    zone_trees
}

/// 7a. Per-zone layer validation + per-island BoardEdge and Keepout checks.
fn check_zone_substrate_and_keepouts(
    ctx: &DrcContext<'_>,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_layer_slots: &[u16],
    zone_poly_ranges: &[(usize, usize)],
    hit_indices: &mut Vec<u32>,
    violations: &mut Vec<DrcViolation>,
) {
    let board = ctx.board;
    let req_edge = board.rules.edge_clearance.0;

    for (zi, zone) in ctx.solution.zones.iter().enumerate() {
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
                ctx.outline_indexed.as_ref(),
                &ctx.cutout_indexed,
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
            ctx.keepout_trees[za.layer_slot as usize].query(za.bbox, |ki| hit_indices.push(ki));
            hit_indices.sort_unstable();
            for &ki in hit_indices.iter() {
                let ko = &board.keepouts[ki as usize];
                let restricted = match za.kind {
                    pcb_core::FilledZoneKind::Pour => ko.restrictions.copper_pours,
                    pcb_core::FilledZoneKind::Teardrop => ko.restrictions.tracks,
                };
                if !restricted || !za.bbox.intersects(ko.rect) {
                    continue;
                }
                if let Some(hit_pt) =
                    indexed_filled_polygon_overlaps_keepout_nm(&za.indexed, ko, ZONE_KEEPOUT_EPS_NM)
                {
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
}

/// 7b. Zone-to-Track clearances (different nets, same layer).
fn check_zone_track_clearances(
    ctx: &DrcContext<'_>,
    track_trees: &[AabbTree],
    indexed_zones: &[IndexedZonePoly<'_>],
    item_violations: &mut Vec<(u32, DrcViolation)>,
    violations: &mut Vec<DrcViolation>,
) {
    let net_index = &ctx.net_index;
    for za in indexed_zones {
        let z_clr = net_index.zone_clearance(za.net, za.clearance);
        let z_bb = expand_zone_clearance_bbox(za.bbox, z_clr.0);
        let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
        track_trees[za.layer_slot as usize].query(z_bb, |ti_u32| {
            let ti = ti_u32 as usize;
            let track = &ctx.solution.tracks[ti];
            if za.net == track.net {
                return;
            }
            let req = net_index
                .effective_clearance_on_layer(Some(za.net), Some(track.net), za.layer)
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
        flush_sorted_violations(item_violations, violations);
    }
}

/// 7c. Zone-to-Pad clearances & Hole-to-Copper clearances (foreign, unconnected, and NPTH pads).
fn check_zone_pad_clearances(
    ctx: &DrcContext<'_>,
    pad_trees: &[AabbTree],
    indexed_zones: &[IndexedZonePoly<'_>],
    item_violations: &mut Vec<(u32, DrcViolation)>,
    violations: &mut Vec<DrcViolation>,
) {
    let board = ctx.board;
    let net_index = &ctx.net_index;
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
                .effective_pad_zone_clearance_on_layer(pad, za.net, za.clearance, za.layer)
                .0 as f64;
            if is_barrel_only_on_layer(pad, za.layer) {
                let combined_req = copper_req.max(min_hole_clr_f64);
                if let Some((actual, loc)) =
                    zone_to_pad_drill_clearance(pad, &za.indexed, combined_req)
                {
                    push_barrel_only_clearance(
                        BarrelClearanceReport {
                            key: pi_u32,
                            actual,
                            copper_req,
                            min_hole_clr: min_hole_clr_f64,
                            layer: za.layer,
                            location: loc,
                        },
                        label.clone(),
                        &pad.name,
                        item_violations,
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
        flush_sorted_violations(item_violations, violations);
    }
}

/// 7d. Zone-to-Via clearances & Hole-to-Copper clearances (different nets, shared layer).
fn check_zone_via_clearances(
    ctx: &DrcContext<'_>,
    via_trees: &[AabbTree],
    indexed_zones: &[IndexedZonePoly<'_>],
    item_violations: &mut Vec<(u32, DrcViolation)>,
    violations: &mut Vec<DrcViolation>,
) {
    let net_index = &ctx.net_index;
    let min_hole_clr = ctx.board.rules.effective_min_hole_clearance();
    let min_hole_clr_f64 = min_hole_clr.0 as f64;

    for za in indexed_zones {
        let z_clr = net_index
            .zone_clearance(za.net, za.clearance)
            .max(min_hole_clr);
        let z_bb = expand_zone_clearance_bbox(za.bbox, z_clr.0);
        let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
        via_trees[za.layer_slot as usize].query(z_bb, |vi_u32| {
            let vi = vi_u32 as usize;
            let via = &ctx.solution.vias[vi];
            if za.net == via.net {
                return;
            }
            let req = net_index
                .effective_clearance_on_layer(Some(za.net), Some(via.net), za.layer)
                .max(za.clearance.unwrap_or(Nm::ZERO))
                .0 as f64;
            let drill_r = via.drill.half_f64();
            if !via_has_flashed_ring(via, za.layer) {
                let max_query_dist = zone_query_threshold(drill_r, req.max(min_hole_clr_f64));
                if let Some(cp) = point_to_indexed_filled_polygon_closest_within_nm(
                    via.position,
                    &za.indexed,
                    max_query_dist,
                ) {
                    let actual = cp.distance_nm - drill_r;
                    push_barrel_only_item_clearance(
                        BarrelClearanceReport {
                            key: vi_u32,
                            actual,
                            copper_req: req,
                            min_hole_clr: min_hole_clr_f64,
                            layer: za.layer,
                            location: cp.midpoint(),
                        },
                        || label.clone(),
                        || format!("via#{vi}({})", via.net),
                        || format!("via#{vi}({})", via.net),
                        item_violations,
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
        flush_sorted_violations(item_violations, violations);
    }
}

/// 7e. Zone-to-Zone clearances (different nets, same layer, flat_a < flat_b).
fn check_zone_zone_clearances(
    ctx: &DrcContext<'_>,
    zone_trees: &[AabbTree],
    indexed_zones: &[IndexedZonePoly<'_>],
    item_violations: &mut Vec<(u32, DrcViolation)>,
    violations: &mut Vec<DrcViolation>,
) {
    let net_index = &ctx.net_index;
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
                .effective_clearance_on_layer(Some(za.net), Some(zb.net), za.layer)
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
        flush_sorted_violations(item_violations, violations);
    }
}

/// 7e2. Zone-to-CopperGraphic clearances (netless foreign copper, same layer).
fn check_zone_copper_graphic_clearances(
    ctx: &DrcContext<'_>,
    indexed_zones: &[IndexedZonePoly<'_>],
    item_violations: &mut Vec<(u32, DrcViolation)>,
    violations: &mut Vec<DrcViolation>,
) {
    let board = ctx.board;
    if board.copper_graphics.is_empty() {
        return;
    }
    let net_index = &ctx.net_index;

    for za in indexed_zones {
        let req_nm = net_index
            .effective_clearance(Some(za.net), None)
            .max(za.clearance.unwrap_or(Nm::ZERO));
        let req = req_nm.0 as f64;
        let z_bb = expand_zone_clearance_bbox(za.bbox, req_nm.0);
        let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
        ctx.copper_graphic_trees[za.layer_slot as usize].query(z_bb, |cgi_u32| {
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
                    let Some(ipoly) = ctx.copper_graphic_indexed[cgi].as_ref() else {
                        return;
                    };
                    let Some(cp) = indexed_filled_polygon_to_indexed_polygon_closest_within_nm(
                        &za.indexed,
                        ipoly,
                        req.max(0.0),
                    ) else {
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
        flush_sorted_violations(item_violations, violations);
    }
}
