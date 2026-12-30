use rustc_hash::FxHashSet;

use crate::{
    CLEARANCE_EPS_NM, DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity,
    ViolationKind, flush_sorted_violations,
};
use pcb_core::distance::{
    point_to_indexed_board_margin_closest_nm, point_to_keepout_closest_nm, point_to_pad_closest_nm,
    point_to_segment_closest_nm, segment_to_indexed_board_margin_closest_nm,
    segment_to_keepout_closest_nm, segment_to_pad_closest_nm, segment_to_segment_closest_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{FilledZoneKind, LayerRole, NetId, Nm, Point, Rect};

pub(crate) fn check_tracks_vias_and_pads(
    ctx: &DrcContext<'_>,
    violations: &mut Vec<DrcViolation>,
) -> LayerFeatureTrees {
    let DrcContext {
        board,
        solution,
        net_index,
        valid_layers,
        layer_slot_by_id,
        pad_bboxes,
        track_bboxes,
        via_bboxes,
        keepout_trees,
        keepout_tree_all,
        outline_indexed,
        cutout_indexed,
    } = ctx;
    let board = *board;
    let solution = *solution;
    let layer_count = valid_layers.len();
    let mut hit_indices: Vec<u32> = Vec::new();
    let mut track_layer_slots: Vec<u16> = vec![INVALID_LAYER_SLOT; solution.tracks.len()];

    // Precompute poured nets per power layer for advisory LayerRoleViolation warnings.
    let has_power_layer = board.layers.iter().any(|l| l.role == LayerRole::Power);
    let mut power_layer_poured_nets: Vec<FxHashSet<NetId>> = if has_power_layer {
        vec![FxHashSet::default(); layer_count]
    } else {
        Vec::new()
    };
    if has_power_layer {
        for zo in &board.zones {
            let slot = layer_slot_by_id[zo.layer.0 as usize];
            if slot != INVALID_LAYER_SLOT && board.layers[slot as usize].role == LayerRole::Power {
                power_layer_poured_nets[slot as usize].insert(zo.net);
            }
        }
        for fz in &solution.zones {
            if fz.kind != FilledZoneKind::Pour {
                continue;
            }
            let slot = layer_slot_by_id[fz.layer.0 as usize];
            if slot != INVALID_LAYER_SLOT && board.layers[slot as usize].role == LayerRole::Power {
                power_layer_poured_nets[slot as usize].insert(fz.net);
            }
        }
    }

    // 1. Validate tracks: layer existence, layer role, minimum width, board edge, keepouts.
    for (ti, track) in solution.tracks.iter().enumerate() {
        let label = format!("track#{ti}({})", track.net);
        let l_slot = layer_slot_by_id[track.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::InvalidLayer {
                    layer: track.layer,
                    item: label.clone(),
                },
                location: track.start,
                message: format!("{label} references non-existent layer {}", track.layer),
            });
            continue;
        }
        track_layer_slots[ti] = l_slot;

        if has_power_layer
            && board.layers[l_slot as usize].role == LayerRole::Power
            && !power_layer_poured_nets[l_slot as usize].contains(&track.net)
        {
            violations.push(DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::LayerRoleViolation {
                    layer: track.layer,
                    net: track.net,
                    item: label.clone(),
                },
                location: Point::nm(
                    track.start.x.0.midpoint(track.end.x.0),
                    track.start.y.0.midpoint(track.end.y.0),
                ),
                message: format!(
                    "{label} routed on power layer {} (net {} has no pour on this layer)",
                    board.layers[l_slot as usize].name, track.net
                ),
            });
        }

        let min_width = net_index.trace_width(track.net);
        if track.width <= Nm::ZERO || track.width < min_width {
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::TrackWidthTooSmall {
                    actual_nm: track.width.0,
                    required_nm: min_width.0,
                    layer: track.layer,
                    item: label.clone(),
                },
                location: track.start,
                message: format!("{label} width {} < required {}", track.width, min_width),
            });
        }

        // Board edge & cutout clearance
        let margin = segment_to_indexed_board_margin_closest_nm(
            track.segment(),
            board,
            outline_indexed.as_ref(),
            cutout_indexed,
        );
        let copper_margin = margin.margin_nm - track.width.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            let actual_nm = copper_margin.round() as i64;
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::BoardEdge {
                    actual_nm,
                    required_nm: req_edge,
                    layer: track.layer,
                    item: label.clone(),
                },
                location: margin.boundary_point,
                message: format!(
                    "{label} edge margin {:.3}mm < required {:.3}mm",
                    copper_margin / 1e6,
                    req_edge as f64 / 1e6
                ),
            });
        }

        // Keepout checks (copper must not enter keepout region)
        let tbb = track_bboxes[ti];
        keepout_trees[l_slot as usize].query(tbb, |ki| hit_indices.push(ki));
        if hit_indices.len() > 1 {
            hit_indices.sort_unstable();
        }
        for &ki in &hit_indices {
            let ko = &board.keepouts[ki as usize];
            if !ko.restrictions.tracks || !tbb.intersects(ko.rect) {
                continue;
            }
            let cp = segment_to_keepout_closest_nm(track.segment(), ko);
            if cp.distance_nm + CLEARANCE_EPS_NM < track.width.half_f64() {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Keepout {
                        layer: track.layer,
                        keepout: ko.name.clone(),
                        item: label.clone(),
                    },
                    location: cp.midpoint(),
                    message: format!("{label} violates keepout '{}'", ko.name),
                });
            }
        }
        hit_indices.clear();
    }

    let mut via_valid: Vec<bool> = vec![false; solution.vias.len()];

    // 2. Validate vias: layers, geometry, board edge, keepouts.
    let top_layer = board.top_layer();
    let bottom_layer = board.bottom_layer();

    for (vi, via) in solution.vias.iter().enumerate() {
        let label = format!("via#{vi}({})", via.net);
        let start_invalid = layer_slot_by_id[via.start_layer.0 as usize] == INVALID_LAYER_SLOT;
        let end_invalid = layer_slot_by_id[via.end_layer.0 as usize] == INVALID_LAYER_SLOT;
        if start_invalid || end_invalid {
            let invalid_layer = if start_invalid {
                via.start_layer
            } else {
                via.end_layer
            };
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::InvalidLayer {
                    layer: invalid_layer,
                    item: label.clone(),
                },
                location: via.position,
                message: format!(
                    "{label} spans invalid layers {}..={}",
                    via.start_layer, via.end_layer
                ),
            });
            continue;
        }
        via_valid[vi] = true;

        let min_via_diam = board.rules.effective_min_via_diameter();
        let min_via_drill = board.rules.effective_min_via_drill();
        let min_annular = board.rules.effective_min_via_annular_ring().0;
        let actual_annular = (via.diameter.0 - via.drill.0) / 2;
        if via.diameter < min_via_diam
            || via.drill < min_via_drill
            || via.drill >= via.diameter
            || actual_annular < min_annular
        {
            let reason = format!(
                "diameter {} / drill {} violates rules (min diam {}, min drill {}, min annular {:.3}mm)",
                via.diameter,
                via.drill,
                min_via_diam,
                min_via_drill,
                min_annular as f64 / 1e6
            );
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::ViaGeometry {
                    item: label.clone(),
                    reason: reason.clone(),
                },
                location: via.position,
                message: format!("{label}: {reason}"),
            });
        }

        if let (Some(top), Some(bottom)) = (top_layer, bottom_layer) {
            let lo = via.start_layer.min(via.end_layer);
            let hi = via.start_layer.max(via.end_layer);
            let span_reason = if board.layers.len() >= 2 && via.start_layer == via.end_layer {
                Some(format!(
                    "degenerate same-layer via span {lo}..={hi} on {}-layer board",
                    board.layers.len()
                ))
            } else if !board.rules.allow_blind_buried_vias && !via.is_through(top, bottom) {
                Some(format!(
                    "blind/buried via span {lo}..={hi} requires through-via span {top}..={bottom} (allow_blind_buried_vias=false)"
                ))
            } else {
                None
            };
            if let Some(reason) = span_reason {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::ViaGeometry {
                        item: label.clone(),
                        reason: reason.clone(),
                    },
                    location: via.position,
                    message: format!("{label}: {reason}"),
                });
            }
        }

        let margin = point_to_indexed_board_margin_closest_nm(
            via.position,
            board,
            outline_indexed.as_ref(),
            cutout_indexed,
        );
        let copper_margin = margin.margin_nm - via.diameter.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            let actual_nm = copper_margin.round() as i64;
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::BoardEdge {
                    actual_nm,
                    required_nm: req_edge,
                    layer: via.start_layer,
                    item: label.clone(),
                },
                location: margin.boundary_point,
                message: format!(
                    "{label} edge margin {:.3}mm < required {:.3}mm",
                    copper_margin / 1e6,
                    req_edge as f64 / 1e6
                ),
            });
        }

        let vbb = via_bboxes[vi];
        keepout_tree_all.query(vbb, |ki| hit_indices.push(ki));
        if hit_indices.len() > 1 {
            hit_indices.sort_unstable();
        }
        for &ki in &hit_indices {
            let ko = &board.keepouts[ki as usize];
            if !ko.restrictions.vias {
                continue;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && ko.layers.contains(l))
            {
                let cp = point_to_keepout_closest_nm(via.position, ko);
                if cp.distance_nm + CLEARANCE_EPS_NM < via.diameter.half_f64() {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Keepout {
                            layer: shared_layer,
                            keepout: ko.name.clone(),
                            item: label.clone(),
                        },
                        location: cp.midpoint(),
                        message: format!("{label} violates keepout '{}'", ko.name),
                    });
                }
            }
        }
        hit_indices.clear();
    }

    // Build per-layer BVHs (for Track-bearing checks) and full-board BVHs (for Via-bearing checks)
    // using asymmetric excess-clearance inflation and excluding invalid-layer tracks and vias.
    let mut track_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    for (ti, track) in solution.tracks.iter().enumerate() {
        let l_slot = track_layer_slots[ti];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let excess = net_index.excess_clearance(Some(track.net));
        track_entries_by_layer[l_slot as usize].push(AabbEntry {
            bbox: track_bboxes[ti].expand(excess),
            index: ti as u32,
        });
    }
    let track_trees: Vec<AabbTree> = track_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();

    let mut pad_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut pad_entries_all: Vec<AabbEntry> = Vec::with_capacity(board.pads.len());
    for (pi, pad) in board.pads.iter().enumerate() {
        let excess = net_index.excess_clearance(pad.net);
        let entry = AabbEntry {
            bbox: pad_bboxes[pi].expand(excess),
            index: pi as u32,
        };
        pad_entries_all.push(entry);
        let drill_entry = pad.drill.map(|drill| AabbEntry {
            bbox: Rect::from_center_size(pad.position, drill, drill).expand(excess),
            index: pi as u32,
        });
        for (l_idx, &lid) in valid_layers.iter().enumerate() {
            if pad.layers.contains(lid) {
                pad_entries_by_layer[l_idx].push(entry);
            } else if let Some(de) = drill_entry {
                pad_entries_by_layer[l_idx].push(de);
            }
        }
    }
    let pad_trees: Vec<AabbTree> = pad_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();
    let pad_tree_all = AabbTree::build(pad_entries_all);

    let mut via_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut via_entries_all: Vec<AabbEntry> = Vec::with_capacity(solution.vias.len());
    for (vi, via) in solution.vias.iter().enumerate() {
        if !via_valid[vi] {
            continue;
        }
        let excess = net_index.excess_clearance(Some(via.net));
        let entry = AabbEntry {
            bbox: via_bboxes[vi].expand(excess),
            index: vi as u32,
        };
        via_entries_all.push(entry);
        for (l_idx, &lid) in valid_layers.iter().enumerate() {
            if via.spans_layer(lid) {
                via_entries_by_layer[l_idx].push(entry);
            }
        }
    }
    let via_trees: Vec<AabbTree> = via_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();
    let via_tree_all = AabbTree::build(via_entries_all);

    let mut item_violations: Vec<(u32, DrcViolation)> = Vec::new();

    // 3. Track-to-Track clearances (different nets, same layer).
    for (i, ta) in solution.tracks.iter().enumerate() {
        let l_slot = track_layer_slots[i];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let ta_bb = track_bboxes[i].expand(Nm(net_index.clearance(Some(ta.net)).0.max(0) + 2));
        track_trees[l_slot as usize].query(ta_bb, |j_u32| {
            let j = j_u32 as usize;
            if j <= i {
                return;
            }
            let tb = &solution.tracks[j];
            if ta.net == tb.net {
                return;
            }
            let req = net_index.effective_clearance(Some(ta.net), Some(tb.net)).0 as f64;
            let cp = segment_to_segment_closest_nm(ta.segment(), tb.segment());
            let actual = cp.distance_nm - ta.width.half_f64() - tb.width.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                item_violations.push((
                    j_u32,
                    DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: ta.layer,
                            item_a: format!("track#{i}({})", ta.net),
                            item_b: format!("track#{j}({})", tb.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "track#{i}({}) / track#{j}({}) clearance {:.3}mm < {:.3}mm on {}",
                            ta.net,
                            tb.net,
                            actual / 1e6,
                            req / 1e6,
                            ta.layer
                        ),
                    },
                ));
            }
        });
        flush_sorted_violations(&mut item_violations, violations);
    }

    // 4. Track-to-Pad clearances (different nets or unconnected pads, flashed shape ∪ drill
    //    on flashed layers and drilled barrel on unflashed layers).
    for (ti, track) in solution.tracks.iter().enumerate() {
        let l_slot = track_layer_slots[ti];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let half_w = track.width.half_f64();
        let t_bb = track_bboxes[ti].expand(Nm(net_index.clearance(Some(track.net)).0.max(0) + 2));
        pad_trees[l_slot as usize].query(t_bb, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];
            if pad.net == Some(track.net) {
                return;
            }
            let req = net_index.effective_clearance(Some(track.net), pad.net).0 as f64;
            let (actual, loc) = if pad.layers.contains(track.layer) {
                let cp = segment_to_pad_closest_nm(track.segment(), pad);
                let mut best_actual = cp.distance_nm - half_w;
                let mut best_loc = cp.midpoint();
                if let Some(drill) = pad.drill {
                    let cp_drill = point_to_segment_closest_nm(pad.position, track.segment());
                    let drill_edge = (cp_drill.distance_nm - drill.half_f64()).max(0.0);
                    if drill_edge < cp.distance_nm {
                        best_actual = drill_edge - half_w;
                        best_loc = cp_drill.midpoint();
                    }
                }
                (best_actual, best_loc)
            } else if let Some(drill) = pad.drill {
                let cp_drill = point_to_segment_closest_nm(pad.position, track.segment());
                (
                    cp_drill.distance_nm - half_w - drill.half_f64(),
                    cp_drill.midpoint(),
                )
            } else {
                return;
            };
            if actual + CLEARANCE_EPS_NM < req {
                item_violations.push((
                    pi_u32,
                    DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "track#{ti}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            pad.name,
                            actual / 1e6,
                            req / 1e6,
                            track.layer
                        ),
                    },
                ));
            }
        });
        flush_sorted_violations(&mut item_violations, violations);
    }

    // 5. Track-to-Via clearances (different nets, shared layer).
    for (ti, track) in solution.tracks.iter().enumerate() {
        let l_slot = track_layer_slots[ti];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let t_bb = track_bboxes[ti].expand(Nm(net_index.clearance(Some(track.net)).0.max(0) + 2));
        via_trees[l_slot as usize].query(t_bb, |vi_u32| {
            let vi = vi_u32 as usize;
            let via = &solution.vias[vi];
            if track.net == via.net {
                return;
            }
            let req = net_index
                .effective_clearance(Some(track.net), Some(via.net))
                .0 as f64;
            let cp = point_to_segment_closest_nm(via.position, track.segment());
            let actual = cp.distance_nm - track.width.half_f64() - via.diameter.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                item_violations.push((
                    vi_u32,
                    DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("via#{vi}({})", via.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "track#{ti}({}) / via#{vi}({}) clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            via.net,
                            actual / 1e6,
                            req / 1e6,
                            track.layer
                        ),
                    },
                ));
            }
        });
        flush_sorted_violations(&mut item_violations, violations);
    }

    // 6. Via-to-Pad (drill overlap, foreign clearance, same-net SMD via-in-pad) & Via-to-Via checks.
    for (vi, via) in solution.vias.iter().enumerate() {
        if !via_valid[vi] {
            continue;
        }
        let v_bb = via_bboxes[vi];
        let v_bb_clr = v_bb.expand(Nm(net_index.clearance(Some(via.net)).0.max(0) + 2));

        pad_tree_all.query(v_bb_clr, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];

            if pad.net == Some(via.net) {
                if let Some(pad_drill) = pad.drill {
                    let center_dist = via.position.distance_nm(pad.position);
                    let min_drill_sep = via.drill.half_f64() + pad_drill.half_f64();
                    if center_dist + CLEARANCE_EPS_NM < min_drill_sep {
                        let loc = Point::nm(
                            via.position.x.0.midpoint(pad.position.x.0),
                            via.position.y.0.midpoint(pad.position.y.0),
                        );
                        item_violations.push((
                            pi_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::DrillOverlap {
                                    item_a: format!("via#{vi}({})", via.net),
                                    item_b: format!("pad({})", pad.name),
                                    actual_nm: center_dist.round() as i64,
                                    required_nm: min_drill_sep.round() as i64,
                                },
                                location: loc,
                                message: format!(
                                    "via#{vi}({}) / pad {} drills overlap ({:.3}mm < {:.3}mm)",
                                    via.net,
                                    pad.name,
                                    center_dist / 1e6,
                                    min_drill_sep / 1e6
                                ),
                            },
                        ));
                    }
                } else if !board.rules.allow_via_in_pad
                    && v_bb.intersects(pad_bboxes[pi])
                    && let Some(&shared_layer) = valid_layers
                        .iter()
                        .find(|&&l| via.spans_layer(l) && pad.layers.contains(l))
                {
                    let cp = point_to_pad_closest_nm(via.position, pad);
                    if cp.distance_nm + CLEARANCE_EPS_NM < via.diameter.half_f64() {
                        item_violations.push((
                            pi_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::ViaInPad {
                                    layer: shared_layer,
                                    pad: pad.name.clone(),
                                    via: format!("via#{vi}({})", via.net),
                                },
                                location: cp.midpoint(),
                                message: format!(
                                    "via#{vi}({}) overlaps same-net SMD pad {} on {} (allow_via_in_pad=false)",
                                    via.net, pad.name, shared_layer
                                ),
                            },
                        ));
                    }
                }
                return;
            }
            let via_r = via.diameter.half_f64();
            let req = net_index
                .effective_clearance(Some(via.net), pad.net)
                .0 as f64;
            let (report_layer, actual, loc) = if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && pad.layers.contains(l))
            {
                let cp = point_to_pad_closest_nm(via.position, pad);
                let mut best_actual = cp.distance_nm - via_r;
                let mut best_loc = cp.midpoint();
                if let Some(pad_drill) = pad.drill {
                    let drill_edge =
                        (via.position.distance_nm(pad.position) - pad_drill.half_f64()).max(0.0);
                    if drill_edge < cp.distance_nm {
                        best_actual = drill_edge - via_r;
                        best_loc = Point::nm(
                            via.position.x.0.midpoint(pad.position.x.0),
                            via.position.y.0.midpoint(pad.position.y.0),
                        );
                    }
                }
                (shared_layer, best_actual, best_loc)
            } else if let Some(pad_drill) = pad.drill
                && let Some(&via_layer) = valid_layers.iter().find(|&&l| via.spans_layer(l))
            {
                let center_dist = via.position.distance_nm(pad.position);
                let actual = center_dist - via_r - pad_drill.half_f64();
                let loc = Point::nm(
                    via.position.x.0.midpoint(pad.position.x.0),
                    via.position.y.0.midpoint(pad.position.y.0),
                );
                (via_layer, actual, loc)
            } else {
                return;
            };
            if actual + CLEARANCE_EPS_NM < req {
                item_violations.push((
                    pi_u32,
                    DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: report_layer,
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "via#{vi}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            pad.name,
                            actual / 1e6,
                            req / 1e6,
                            report_layer
                        ),
                    },
                ));
            }
        });
        flush_sorted_violations(&mut item_violations, violations);

        via_tree_all.query(v_bb_clr, |vj_u32| {
            let vj = vj_u32 as usize;
            if vj <= vi {
                return;
            }
            let other = &solution.vias[vj];
            if via.net == other.net {
                if via.spans_overlap(other) {
                    let center_dist = via.position.distance_nm(other.position);
                    let min_drill_sep = via.drill.half_f64() + other.drill.half_f64();
                    if center_dist + CLEARANCE_EPS_NM < min_drill_sep {
                        let loc = Point::nm(
                            via.position.x.0.midpoint(other.position.x.0),
                            via.position.y.0.midpoint(other.position.y.0),
                        );
                        item_violations.push((
                            vj_u32,
                            DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::DrillOverlap {
                                    item_a: format!("via#{vi}({})", via.net),
                                    item_b: format!("via#{vj}({})", other.net),
                                    actual_nm: center_dist.round() as i64,
                                    required_nm: min_drill_sep.round() as i64,
                                },
                                location: loc,
                                message: format!(
                                    "same-net via#{vi}({}) / via#{vj}({}) drills overlap ({:.3}mm < {:.3}mm)",
                                    via.net,
                                    other.net,
                                    center_dist / 1e6,
                                    min_drill_sep / 1e6
                                ),
                            },
                        ));
                    }
                }
                return;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && other.spans_layer(l))
            {
                let req = net_index
                    .effective_clearance(Some(via.net), Some(other.net))
                    .0 as f64;
                let center_dist = via.position.distance_nm(other.position);
                let actual = center_dist - via.diameter.half_f64() - other.diameter.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    let loc = Point::nm(
                        via.position.x.0 + (other.position.x.0 - via.position.x.0) / 2,
                        via.position.y.0 + (other.position.y.0 - via.position.y.0) / 2,
                    );
                    item_violations.push((
                        vj_u32,
                        DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: req.round() as i64,
                                layer: shared_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("via#{vj}({})", other.net),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / via#{vj}({}) clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                other.net,
                                actual / 1e6,
                                req / 1e6,
                                shared_layer
                            ),
                        },
                    ));
                }
            }
        });
        flush_sorted_violations(&mut item_violations, violations);
    }

    LayerFeatureTrees {
        track_trees,
        pad_trees,
        via_trees,
    }
}
