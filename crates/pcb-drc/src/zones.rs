use pcb_core::Nm;
use pcb_core::distance::{
    indexed_filled_polygon_overlaps_keepout_nm,
    indexed_filled_polygon_to_board_margin_closest_within_nm,
    indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm,
    pad_to_indexed_filled_polygon_closest_within_nm,
    point_to_indexed_filled_polygon_closest_within_nm,
    segment_to_indexed_filled_polygon_closest_within_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};

use crate::spatial::IndexedZonePoly;
use crate::{
    CLEARANCE_EPS_NM, DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity,
    ViolationKind, ZONE_KEEPOUT_EPS_NM, flush_sorted_violations,
};

pub(crate) fn check_filled_zones(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_layer_slots: &[u16],
    zone_poly_ranges: &[(usize, usize)],
    violations: &mut Vec<DrcViolation>,
) {
    let DrcContext {
        board,
        solution,
        net_index,
        valid_layers,
        keepout_trees,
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
            let z_bb = za.bbox.expand(Nm(z_clr.0.max(0) + 2));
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

        // 7c. Zone-to-Pad clearances (foreign, unconnected, and NPTH pads; flashed shape ∪ drill
        //     on flashed layers and drilled barrel on unflashed layers).
        for za in indexed_zones {
            let z_clr = net_index.zone_clearance(za.net, za.clearance);
            let z_bb = za.bbox.expand(Nm(z_clr.0.max(0) + 2));
            let label = format!("zone#{}[{}]({})", za.zone_idx, za.poly_idx, za.net);
            pad_trees[za.layer_slot as usize].query(z_bb, |pi_u32| {
                let pi = pi_u32 as usize;
                let pad = &board.pads[pi];
                if pad.net == Some(za.net) {
                    return;
                }
                let req = net_index
                    .effective_clearance(Some(za.net), pad.net)
                    .max(za.clearance.unwrap_or(Nm::ZERO))
                    .0 as f64;
                let hit = if pad.layers.contains(za.layer) {
                    let mut best = pad_to_indexed_filled_polygon_closest_within_nm(
                        pad,
                        &za.indexed,
                        req.max(0.0),
                    )
                    .map(|cp| (cp.distance_nm, cp.midpoint()));
                    if let Some(drill) = pad.drill {
                        let drill_r = drill.half_f64();
                        if let Some(dcp) = point_to_indexed_filled_polygon_closest_within_nm(
                            pad.position,
                            &za.indexed,
                            (drill_r + req).max(0.0),
                        ) {
                            let drill_edge = (dcp.distance_nm - drill_r).max(0.0);
                            if best.is_none_or(|(shape_d, _)| drill_edge < shape_d) {
                                best = Some((dcp.distance_nm - drill_r, dcp.midpoint()));
                            }
                        }
                    }
                    best
                } else if let Some(drill) = pad.drill {
                    let drill_r = drill.half_f64();
                    point_to_indexed_filled_polygon_closest_within_nm(
                        pad.position,
                        &za.indexed,
                        (drill_r + req).max(0.0),
                    )
                    .map(|cp| (cp.distance_nm - drill_r, cp.midpoint()))
                } else {
                    None
                };
                if let Some((actual, loc)) = hit
                    && actual + CLEARANCE_EPS_NM < req
                {
                    item_violations.push((
                        pi_u32,
                        DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: req.round() as i64,
                                layer: za.layer,
                                item_a: label.clone(),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "{label} / pad {} clearance {:.3}mm < {:.3}mm on {}",
                                pad.name,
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

        // 7d. Zone-to-Via clearances (different nets, shared layer).
        for za in indexed_zones {
            let z_clr = net_index.zone_clearance(za.net, za.clearance);
            let z_bb = za.bbox.expand(Nm(z_clr.0.max(0) + 2));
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
                let half_d = via.diameter.half_f64();
                if let Some(cp) = point_to_indexed_filled_polygon_closest_within_nm(
                    via.position,
                    &za.indexed,
                    (half_d + req).max(0.0),
                ) {
                    let actual = cp.distance_nm - half_d;
                    if actual + CLEARANCE_EPS_NM < req {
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
                }
            });
            flush_sorted_violations(&mut item_violations, violations);
        }

        // 7e. Zone-to-Zone clearances (different nets, same layer, flat_a < flat_b).
        for (flat_a, za) in indexed_zones.iter().enumerate() {
            let z_clr = net_index.zone_clearance(za.net, za.clearance);
            let z_bb = za.bbox.expand(Nm(z_clr.0.max(0) + 2));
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
                    if actual + CLEARANCE_EPS_NM < req {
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
    }
}
