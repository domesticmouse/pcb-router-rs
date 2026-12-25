use std::ops::ControlFlow;

use pcb_core::distance::{
    ClosestPoints, pad_to_polygon_closest_nm, point_to_polygon_boundary_distance_nm,
    point_to_polygon_closest_nm, point_to_segment_distance_nm, polygon_overlaps_keepout_nm,
    polygon_to_board_margin_closest_nm, polygon_to_polygon_closest_nm, segment_to_pad_distance_nm,
    segment_to_polygon_closest_nm, segment_to_rect_distance_nm, segment_to_segment_distance_nm,
    segments_intersect,
};
use pcb_core::{Board, Keepout, Nm, Pad, Point, Rect, Track, Via};

use crate::spatial::{AabbEntry, AabbTree, IndexedPolygon, IndexedZonePoly};
use crate::{
    CLEARANCE_EPS_NM, DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees,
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
        pad_bboxes,
        keepout_trees,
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

        let outline_indexed = board.outline_polygon.as_ref().map(IndexedPolygon::new);
        let cutout_indexed: Vec<(IndexedPolygon<'_>, Rect)> = board
            .cutouts
            .iter()
            .filter_map(|c| {
                let ip = IndexedPolygon::new(c);
                let bb = ip.bbox()?;
                Some((ip, bb))
            })
            .collect();

        let req_edge = board.rules.edge_clearance.0;

        // 7a. Per-zone layer validation + per-island BoardEdge and Keepout checks.
        for (zi, zone) in solution.zones.iter().enumerate() {
            if zone_layer_slots[zi] == INVALID_LAYER_SLOT {
                let label = format!("zone#{zi}({})", zone.net);
                let loc = zone
                    .polygons
                    .iter()
                    .find_map(|p| p.vertices.first().copied())
                    .unwrap_or_default();
                violations.push(DrcViolation {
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

                // Board edge & cutout clearance (Jordan-complete: catches enclosed cutouts).
                if indexed_zone_may_violate_board_edge(
                    za,
                    board,
                    req_edge,
                    outline_indexed.as_ref(),
                    &cutout_indexed,
                ) {
                    let margin = polygon_to_board_margin_closest_nm(za.poly, board);
                    if margin.margin_nm + CLEARANCE_EPS_NM < req_edge as f64 {
                        violations.push(DrcViolation {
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
                }

                // Keepout checks via 10 nm eroded-interior overlap (ADR-0002).
                keepout_trees[za.layer_slot as usize].query(za.bbox, |ki| hit_indices.push(ki));
                if hit_indices.len() > 1 {
                    hit_indices.sort_unstable();
                }
                for &ki in &hit_indices {
                    let ko = &board.keepouts[ki as usize];
                    if !za.bbox.intersects(ko.rect) {
                        continue;
                    }
                    if let Some(hit_pt) = indexed_zone_overlaps_keepout(za, ko) {
                        violations.push(DrcViolation {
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
                if let Some(cp) = indexed_zone_violates_track(za, track, req) {
                    let actual = cp.distance_nm - track.width.half_f64();
                    item_violations.push((
                        ti_u32,
                        DrcViolation {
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
            });
            flush_sorted_violations(&mut item_violations, violations);
        }

        // 7c. Zone-to-Pad clearances (foreign, unconnected, and NPTH pads on same layer).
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
                if let Some(cp) = indexed_zone_violates_pad(za, pad, pad_bboxes[pi], req) {
                    let actual = cp.distance_nm;
                    item_violations.push((
                        pi_u32,
                        DrcViolation {
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: req.round() as i64,
                                layer: za.layer,
                                item_a: label.clone(),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: cp.midpoint(),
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
                if let Some(cp) = indexed_zone_violates_via(za, via, req) {
                    let actual = cp.distance_nm - via.diameter.half_f64();
                    item_violations.push((
                        vi_u32,
                        DrcViolation {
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
                if let Some(cp) = indexed_zone_violates_zone(za, zb, req) {
                    let actual = cp.distance_nm;
                    let label_b = format!("zone#{}[{}]({})", zb.zone_idx, zb.poly_idx, zb.net);
                    item_violations.push((
                        flat_b_u32,
                        DrcViolation {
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
            });
            flush_sorted_violations(&mut item_violations, violations);
        }
    }
}

fn indexed_zone_may_violate_board_edge(
    za: &IndexedZonePoly<'_>,
    board: &Board,
    req_edge: i64,
    outline_indexed: Option<&IndexedPolygon<'_>>,
    cutout_indexed: &[(IndexedPolygon<'_>, Rect)],
) -> bool {
    let pad = Nm(req_edge.max(0) + 2);
    if board.outline_polygon.is_none() && board.cutouts.is_empty() {
        return !board
            .outline
            .inset(Nm(req_edge))
            .is_some_and(|inner| inner.contains_rect(za.bbox));
    }

    let Some(&v0) = za.poly.vertices.first() else {
        return false;
    };

    if let Some(opoly) = &board.outline_polygon {
        let Some(oipoly) = outline_indexed else {
            return true;
        };
        if !oipoly.contains_point(v0) {
            return true;
        }
        for edge in opoly.edges() {
            let hit = za
                .indexed
                .query_edges_while(edge.bbox().expand(pad), |ze| {
                    let d = segment_to_segment_distance_nm(ze, edge);
                    if d == 0.0 || d + CLEARANCE_EPS_NM < req_edge as f64 {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if hit {
                return true;
            }
        }
    } else if !board
        .outline
        .inset(Nm(req_edge))
        .is_some_and(|inner| inner.contains_rect(za.bbox))
    {
        return true;
    }

    let mut cutout_slot = 0usize;
    for cutout in &board.cutouts {
        let Some((cipoly, cbb)) = cutout_indexed.get(cutout_slot) else {
            return true;
        };
        if cutout.bbox().is_some() {
            cutout_slot += 1;
        } else {
            continue;
        }
        if !za.bbox.expand(pad).intersects(*cbb) {
            continue;
        }
        if cipoly.contains_point(v0) {
            return true;
        }
        if let Some(&cv) = cutout.vertices.first()
            && za.indexed.contains_point(cv)
        {
            return true;
        }
        for ce in cutout.edges() {
            let hit = za
                .indexed
                .query_edges_while(ce.bbox().expand(pad), |ze| {
                    let d = segment_to_segment_distance_nm(ze, ce);
                    if d == 0.0 || d + CLEARANCE_EPS_NM < req_edge as f64 {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if hit {
                return true;
            }
        }
    }

    false
}

fn indexed_zone_overlaps_keepout(za: &IndexedZonePoly<'_>, ko: &Keepout) -> Option<Point> {
    if !za.indexed.is_indexed() {
        return polygon_overlaps_keepout_nm(za.poly, ko, ZONE_KEEPOUT_EPS_NM);
    }

    let eps = ZONE_KEEPOUT_EPS_NM;
    let may_overlap = if let Some(kpoly) = &ko.polygon {
        if !kpoly.is_valid() {
            false
        } else {
            let mut ts = Vec::new();
            let edge_hit = za
                .indexed
                .query_edges_while(ko.rect, |edge| {
                    if ko.rect.contains_point(edge.start)
                        && kpoly.contains_point(edge.start)
                        && point_to_polygon_boundary_distance_nm(edge.start, kpoly) > eps
                    {
                        return ControlFlow::Break(());
                    }
                    ts.clear();
                    if kpoly.contains_point(edge.start) {
                        ts.push(0.0);
                    }
                    if kpoly.contains_point(edge.end) {
                        ts.push(1.0);
                    }
                    let dax = (edge.end.x.0 - edge.start.x.0) as f64;
                    let day = (edge.end.y.0 - edge.start.y.0) as f64;
                    let len_sq = dax * dax + day * day;
                    for ke in kpoly.edges() {
                        if !edge.bbox().intersects(ke.bbox()) {
                            continue;
                        }
                        if let Some(hit) = segments_intersect(edge, ke) {
                            let t = if len_sq > 0.0 {
                                (((hit.x.0 - edge.start.x.0) as f64 * dax
                                    + (hit.y.0 - edge.start.y.0) as f64 * day)
                                    / len_sq)
                                    .clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            ts.push(t);
                        }
                    }
                    if ts.len() >= 2 {
                        ts.sort_by(f64::total_cmp);
                        for w in ts.windows(2) {
                            if w[1] - w[0] <= 1e-12 {
                                continue;
                            }
                            let tm = 0.5 * (w[0] + w[1]);
                            let mid = Point::nm(
                                (edge.start.x.0 as f64 + tm * dax).round() as i64,
                                (edge.start.y.0 as f64 + tm * day).round() as i64,
                            );
                            if kpoly.contains_point(mid)
                                && point_to_polygon_boundary_distance_nm(mid, kpoly) > eps
                            {
                                return ControlFlow::Break(());
                            }
                        }
                    }
                    ControlFlow::Continue(())
                })
                .is_break();

            if edge_hit {
                true
            } else {
                let ccw = kpoly.twice_signed_area_i128() >= 0;
                let offset = eps + 2.0;
                let mut sample_hit = false;
                for ke in kpoly.edges() {
                    let dx = (ke.end.x.0 - ke.start.x.0) as f64;
                    let dy = (ke.end.y.0 - ke.start.y.0) as f64;
                    let len = dx.hypot(dy);
                    if len <= 0.0 {
                        continue;
                    }
                    let (nx, ny) = if ccw {
                        (-dy / len, dx / len)
                    } else {
                        (dy / len, -dx / len)
                    };
                    let mx = 0.5 * (ke.start.x.0 as f64 + ke.end.x.0 as f64);
                    let my = 0.5 * (ke.start.y.0 as f64 + ke.end.y.0 as f64);
                    let sample = Point::nm(
                        (mx + nx * offset).round() as i64,
                        (my + ny * offset).round() as i64,
                    );
                    if za.bbox.contains_point(sample)
                        && kpoly.contains_point(sample)
                        && point_to_polygon_boundary_distance_nm(sample, kpoly) > eps
                        && za.indexed.contains_point(sample)
                    {
                        sample_hit = true;
                        break;
                    }
                }
                if !sample_hit {
                    let n = kpoly.vertices.len() as f64;
                    let sum_x: f64 = kpoly.vertices.iter().map(|v| v.x.0 as f64).sum();
                    let sum_y: f64 = kpoly.vertices.iter().map(|v| v.y.0 as f64).sum();
                    let centroid =
                        Point::nm((sum_x / n).round() as i64, (sum_y / n).round() as i64);
                    if za.bbox.contains_point(centroid)
                        && kpoly.contains_point(centroid)
                        && point_to_polygon_boundary_distance_nm(centroid, kpoly) > eps
                        && za.indexed.contains_point(centroid)
                    {
                        sample_hit = true;
                    }
                }
                sample_hit
            }
        }
    } else {
        let inset_nm = eps.floor() as i64 + 1;
        if let Some(inner) = ko.rect.inset(Nm(inset_nm)) {
            if !za.bbox.intersects(inner) {
                false
            } else if za.indexed.contains_point(inner.center()) {
                true
            } else {
                za.indexed
                    .query_edges_while(inner, |edge| {
                        if segment_to_rect_distance_nm(edge, inner) == 0.0 {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break()
            }
        } else {
            false
        }
    };

    if may_overlap {
        polygon_overlaps_keepout_nm(za.poly, ko, ZONE_KEEPOUT_EPS_NM)
    } else {
        None
    }
}

fn indexed_zone_violates_track(
    za: &IndexedZonePoly<'_>,
    track: &Track,
    req: f64,
) -> Option<ClosestPoints> {
    let seg = track.segment();
    let half_w = track.width.half_f64();
    if !za.indexed.is_indexed() {
        let cp = segment_to_polygon_closest_nm(seg, za.poly);
        return (cp.distance_nm - half_w + CLEARANCE_EPS_NM < req).then_some(cp);
    }
    let may_hit = za.indexed.contains_point(seg.start) || za.indexed.contains_point(seg.end) || {
        let thresh = (half_w + req).ceil() as i64 + 2;
        let q = seg.bbox().expand(Nm(thresh));
        za.indexed
            .query_edges_while(q, |edge| {
                if segment_to_segment_distance_nm(seg, edge) - half_w + CLEARANCE_EPS_NM < req {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    };
    if may_hit {
        let cp = segment_to_polygon_closest_nm(seg, za.poly);
        (cp.distance_nm - half_w + CLEARANCE_EPS_NM < req).then_some(cp)
    } else {
        None
    }
}

fn indexed_zone_violates_pad(
    za: &IndexedZonePoly<'_>,
    pad: &Pad,
    pad_bbox: Rect,
    req: f64,
) -> Option<ClosestPoints> {
    if !za.indexed.is_indexed() {
        let cp = pad_to_polygon_closest_nm(pad, za.poly);
        return (cp.distance_nm + CLEARANCE_EPS_NM < req).then_some(cp);
    }
    let may_hit = za.indexed.contains_point(pad.position) || {
        let q = pad_bbox.expand(Nm(req.ceil() as i64 + 2));
        za.indexed
            .query_edges_while(q, |edge| {
                if segment_to_pad_distance_nm(edge, pad) + CLEARANCE_EPS_NM < req {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    };
    if may_hit {
        let cp = pad_to_polygon_closest_nm(pad, za.poly);
        (cp.distance_nm + CLEARANCE_EPS_NM < req).then_some(cp)
    } else {
        None
    }
}

fn indexed_zone_violates_via(
    za: &IndexedZonePoly<'_>,
    via: &Via,
    req: f64,
) -> Option<ClosestPoints> {
    let half_d = via.diameter.half_f64();
    if !za.indexed.is_indexed() {
        let cp = point_to_polygon_closest_nm(via.position, za.poly);
        return (cp.distance_nm - half_d + CLEARANCE_EPS_NM < req).then_some(cp);
    }
    let may_hit = za.indexed.contains_point(via.position) || {
        let thresh = (half_d + req).ceil() as i64 + 2;
        let q = Rect::from_center_size(via.position, Nm(thresh * 2), Nm(thresh * 2));
        za.indexed
            .query_edges_while(q, |edge| {
                if point_to_segment_distance_nm(via.position, edge) - half_d + CLEARANCE_EPS_NM
                    < req
                {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    };
    if may_hit {
        let cp = point_to_polygon_closest_nm(via.position, za.poly);
        (cp.distance_nm - half_d + CLEARANCE_EPS_NM < req).then_some(cp)
    } else {
        None
    }
}

fn indexed_zone_violates_zone(
    za: &IndexedZonePoly<'_>,
    zb: &IndexedZonePoly<'_>,
    req: f64,
) -> Option<ClosestPoints> {
    let pad = Nm(req.ceil() as i64 + 2);
    let za_exp = za.bbox.expand(pad);
    if !za_exp.intersects(zb.bbox) {
        return None;
    }
    if !za.indexed.is_indexed() && !zb.indexed.is_indexed() {
        let cp = polygon_to_polygon_closest_nm(za.poly, zb.poly);
        return (cp.distance_nm + CLEARANCE_EPS_NM < req).then_some(cp);
    }
    let may_hit = zb.indexed.contains_point(za.poly.vertices[0])
        || za.indexed.contains_point(zb.poly.vertices[0])
        || {
            let zb_exp = zb.bbox.expand(pad);
            let overlap = Rect {
                min: Point::new(
                    za_exp.min.x.max(zb_exp.min.x),
                    za_exp.min.y.max(zb_exp.min.y),
                ),
                max: Point::new(
                    za_exp.max.x.min(zb_exp.max.x),
                    za_exp.max.y.min(zb_exp.max.y),
                ),
            };
            let (small, large) = if za.poly.vertices.len() <= zb.poly.vertices.len() {
                (za, zb)
            } else {
                (zb, za)
            };
            small
                .indexed
                .query_edges_while(overlap, |es| {
                    large
                        .indexed
                        .query_edges_while(es.bbox().expand(pad), |el| {
                            if segment_to_segment_distance_nm(es, el) + CLEARANCE_EPS_NM < req {
                                ControlFlow::Break(())
                            } else {
                                ControlFlow::Continue(())
                            }
                        })
                })
                .is_break()
        };
    if may_hit {
        let cp = polygon_to_polygon_closest_nm(za.poly, zb.poly);
        (cp.distance_nm + CLEARANCE_EPS_NM < req).then_some(cp)
    } else {
        None
    }
}
