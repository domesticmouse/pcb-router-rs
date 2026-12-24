pub mod connectivity;

use pcb_core::distance::{
    point_to_board_margin_closest_nm, point_to_keepout_closest_nm, point_to_pad_closest_nm,
    point_to_segment_closest_nm, segment_to_board_margin_closest_nm, segment_to_keepout_closest_nm,
    segment_to_pad_closest_nm, segment_to_segment_closest_nm,
};
use pcb_core::{Board, LayerId, NetId, Nm, Point, Rect, RoutingSolution};

use crate::connectivity::check_connectivity;

/// 1 nm geometric rounding tolerance to prevent floating-point sqrt false positives.
const CLEARANCE_EPS_NM: f64 = 1.0;

/// Classification of a single DRC or connectivity failure.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ViolationKind {
    Clearance {
        actual_nm: i64,
        required_nm: i64,
        layer: LayerId,
        item_a: String,
        item_b: String,
    },
    Keepout {
        layer: LayerId,
        keepout: String,
        item: String,
    },
    BoardEdge {
        actual_nm: i64,
        required_nm: i64,
        layer: LayerId,
        item: String,
    },
    TrackWidthTooSmall {
        actual_nm: i64,
        required_nm: i64,
        layer: LayerId,
        item: String,
    },
    InvalidLayer {
        layer: LayerId,
        item: String,
    },
    ViaInPad {
        layer: LayerId,
        pad: String,
        via: String,
    },
    ViaGeometry {
        item: String,
        reason: String,
    },
    DrillOverlap {
        item_a: String,
        item_b: String,
        actual_nm: i64,
        required_nm: i64,
    },
    UnconnectedNet {
        net: NetId,
        net_name: String,
        missing_connections: usize,
    },
}

/// A single DRC violation anchored at a geometric `location` for SVG callouts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DrcViolation {
    pub kind: ViolationKind,
    pub location: Point,
    pub message: String,
}

/// Quantitative routing quality metrics computed independently of any router.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteMetrics {
    pub total_wirelength_mm: f64,
    pub track_count: usize,
    pub via_count: usize,
    pub routed_nets: usize,
    pub total_nets: usize,
}

impl RouteMetrics {
    pub fn completion_ratio(&self) -> f64 {
        if self.total_nets == 0 {
            1.0
        } else {
            self.routed_nets as f64 / self.total_nets as f64
        }
    }
}

/// Complete independent verification report for a `RoutingSolution` on a `Board`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DrcReport {
    pub violations: Vec<DrcViolation>,
    /// Unconnected net links `(net, p1, p2)` suitable for SVG ratsnest display.
    pub ratsnest: Vec<(NetId, Point, Point)>,
    pub metrics: RouteMetrics,
}

impl DrcReport {
    pub fn is_clean(&self) -> bool {
        self.violations.is_empty()
    }
}

/// Run full geometric DRC, board-edge, keepout, width, and electrical connectivity checks.
///
/// # Examples
///
/// ```
/// use pcb_core::{Board, LayerId, Nm, Point, Rect, RoutingSolution, Track};
/// use pcb_drc::check_drc;
///
/// let mut builder = Board::builder("single_net", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
/// let n1 = builder.add_net("SIG1");
/// builder.add_smd_circle_pad(
///     "P1",
///     Point::mm(3.0, 5.0),
///     Nm::from_mm(1.0),
///     LayerId::TOP,
///     Some(n1),
/// );
/// builder.add_smd_circle_pad(
///     "P2",
///     Point::mm(17.0, 5.0),
///     Nm::from_mm(1.0),
///     LayerId::TOP,
///     Some(n1),
/// );
/// let board = builder.build();
///
/// let solution = RoutingSolution {
///     tracks: vec![Track {
///         net: n1,
///         layer: LayerId::TOP,
///         start: Point::mm(3.0, 5.0),
///         end: Point::mm(17.0, 5.0),
///         width: board.rules.trace_width,
///     }],
///     vias: vec![],
///     zones: vec![],
/// };
///
/// let report = check_drc(&board, &solution);
/// assert!(report.is_clean());
/// assert_eq!(report.metrics.routed_nets, 1);
/// ```
pub fn check_drc(board: &Board, solution: &RoutingSolution) -> DrcReport {
    let mut violations = Vec::new();
    let valid_layers: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();

    // Maximum clearance across global + per-net rules, used to inflate AABBs for fast pruning.
    let max_clr_nm = board
        .nets
        .iter()
        .filter_map(|n| n.clearance)
        .fold(board.rules.clearance, Nm::max)
        .0;

    let pad_bboxes: Vec<Rect> = board
        .pads
        .iter()
        .map(|p| {
            let bb = p.bbox();
            if let Some(drill) = p.drill {
                let drill_bb = Rect::from_center_size(p.position, drill, drill);
                Rect {
                    min: Point::new(bb.min.x.min(drill_bb.min.x), bb.min.y.min(drill_bb.min.y)),
                    max: Point::new(bb.max.x.max(drill_bb.max.x), bb.max.y.max(drill_bb.max.y)),
                }
            } else {
                bb
            }
        })
        .collect();
    let track_bboxes: Vec<Rect> = solution
        .tracks
        .iter()
        .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + 1)))
        .collect();
    let via_bboxes: Vec<Rect> = solution
        .vias
        .iter()
        .map(|v| {
            let size = v.diameter.max(v.drill);
            Rect::from_center_size(v.position, size, size)
        })
        .collect();

    // 1. Validate tracks: layer existence, minimum width, board edge, keepouts.
    for (ti, track) in solution.tracks.iter().enumerate() {
        let label = format!("track#{ti}({})", track.net);
        if !valid_layers.contains(&track.layer) {
            violations.push(DrcViolation {
                kind: ViolationKind::InvalidLayer {
                    layer: track.layer,
                    item: label.clone(),
                },
                location: track.start,
                message: format!("{label} references non-existent layer {}", track.layer),
            });
            continue;
        }

        let min_width = board.effective_trace_width(track.net);
        if track.width < min_width {
            violations.push(DrcViolation {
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
        let margin = segment_to_board_margin_closest_nm(track.segment(), board);
        let copper_margin = margin.margin_nm - track.width.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            let actual_nm = copper_margin.round() as i64;
            violations.push(DrcViolation {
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
        for ko in &board.keepouts {
            if !ko.layers.contains(track.layer) || !tbb.intersects(ko.rect) {
                continue;
            }
            let cp = segment_to_keepout_closest_nm(track.segment(), ko);
            if cp.distance_nm + CLEARANCE_EPS_NM < track.width.half_f64() {
                violations.push(DrcViolation {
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
    }

    // 2. Validate vias: layers, geometry, board edge, keepouts.
    for (vi, via) in solution.vias.iter().enumerate() {
        let label = format!("via#{vi}({})", via.net);
        if !valid_layers.contains(&via.start_layer) || !valid_layers.contains(&via.end_layer) {
            violations.push(DrcViolation {
                kind: ViolationKind::InvalidLayer {
                    layer: via.start_layer,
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

        let min_annular = (board.rules.via_diameter.0 - board.rules.via_drill.0) / 2;
        let actual_annular = (via.diameter.0 - via.drill.0) / 2;
        if via.diameter < board.rules.via_diameter
            || via.drill < board.rules.via_drill
            || via.drill >= via.diameter
            || actual_annular < min_annular
        {
            let reason = format!(
                "diameter {} / drill {} violates rules (min diam {}, min drill {}, min annular {:.3}mm)",
                via.diameter,
                via.drill,
                board.rules.via_diameter,
                board.rules.via_drill,
                min_annular as f64 / 1e6
            );
            violations.push(DrcViolation {
                kind: ViolationKind::ViaGeometry {
                    item: label.clone(),
                    reason: reason.clone(),
                },
                location: via.position,
                message: format!("{label}: {reason}"),
            });
        }

        let margin = point_to_board_margin_closest_nm(via.position, board);
        let copper_margin = margin.margin_nm - via.diameter.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            let actual_nm = copper_margin.round() as i64;
            violations.push(DrcViolation {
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
        for ko in &board.keepouts {
            if !vbb.intersects(ko.rect) {
                continue;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && ko.layers.contains(l))
            {
                let cp = point_to_keepout_closest_nm(via.position, ko);
                if cp.distance_nm + CLEARANCE_EPS_NM < via.diameter.half_f64() {
                    violations.push(DrcViolation {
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
    }

    let clr_pad = Nm(max_clr_nm + 2);

    // 3. Track-to-Track clearances (different nets, same layer).
    for (i, ta) in solution.tracks.iter().enumerate() {
        let ta_bb = track_bboxes[i].expand(clr_pad);
        for (j, tb) in solution.tracks.iter().enumerate().skip(i + 1) {
            if ta.net == tb.net || ta.layer != tb.layer || !ta_bb.intersects(track_bboxes[j]) {
                continue;
            }
            let req = board.effective_clearance(Some(ta.net), Some(tb.net)).0 as f64;
            let cp = segment_to_segment_closest_nm(ta.segment(), tb.segment());
            let actual = cp.distance_nm - ta.width.half_f64() - tb.width.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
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
                });
            }
        }
    }

    // 4. Track-to-Pad clearances (different nets or unconnected pads, shared layer).
    for (ti, track) in solution.tracks.iter().enumerate() {
        let t_bb = track_bboxes[ti].expand(clr_pad);
        for (pi, pad) in board.pads.iter().enumerate() {
            if pad.net == Some(track.net)
                || !pad.layers.contains(track.layer)
                || !t_bb.intersects(pad_bboxes[pi])
            {
                continue;
            }
            let req = board.effective_clearance(Some(track.net), pad.net).0 as f64;
            let cp = segment_to_pad_closest_nm(track.segment(), pad);
            let actual = cp.distance_nm - track.width.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
                    kind: ViolationKind::Clearance {
                        actual_nm: actual.round() as i64,
                        required_nm: req.round() as i64,
                        layer: track.layer,
                        item_a: format!("track#{ti}({})", track.net),
                        item_b: format!("pad({})", pad.name),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "track#{ti}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                        track.net,
                        pad.name,
                        actual / 1e6,
                        req / 1e6,
                        track.layer
                    ),
                });
            }
        }
    }

    // 5. Track-to-Via clearances (different nets, shared layer).
    for (ti, track) in solution.tracks.iter().enumerate() {
        let t_bb = track_bboxes[ti].expand(clr_pad);
        for (vi, via) in solution.vias.iter().enumerate() {
            if track.net == via.net
                || !via.spans_layer(track.layer)
                || !t_bb.intersects(via_bboxes[vi])
            {
                continue;
            }
            let req = board.effective_clearance(Some(track.net), Some(via.net)).0 as f64;
            let cp = point_to_segment_closest_nm(via.position, track.segment());
            let actual = cp.distance_nm - track.width.half_f64() - via.diameter.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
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
                });
            }
        }
    }

    // 6. Via-to-Pad (drill overlap, foreign clearance, same-net SMD via-in-pad) & Via-to-Via checks.
    for (vi, via) in solution.vias.iter().enumerate() {
        let v_bb = via_bboxes[vi];
        let v_bb_clr = v_bb.expand(clr_pad);

        for (pi, pad) in board.pads.iter().enumerate() {
            if !v_bb_clr.intersects(pad_bboxes[pi]) {
                continue;
            }
            let mut check_pad_drill_overlap = |pad_drill: Nm| {
                let center_dist = via.position.distance_nm(pad.position);
                let min_drill_sep = via.drill.half_f64() + pad_drill.half_f64();
                if center_dist + CLEARANCE_EPS_NM < min_drill_sep {
                    let loc = Point::nm(
                        via.position.x.0.midpoint(pad.position.x.0),
                        via.position.y.0.midpoint(pad.position.y.0),
                    );
                    violations.push(DrcViolation {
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
                    });
                }
            };

            if pad.net == Some(via.net) {
                if let Some(pad_drill) = pad.drill {
                    check_pad_drill_overlap(pad_drill);
                } else if !board.rules.allow_via_in_pad
                    && v_bb.intersects(pad_bboxes[pi])
                    && let Some(&shared_layer) = valid_layers
                        .iter()
                        .find(|&&l| via.spans_layer(l) && pad.layers.contains(l))
                {
                    let cp = point_to_pad_closest_nm(via.position, pad);
                    if cp.distance_nm + CLEARANCE_EPS_NM < via.diameter.half_f64() {
                        violations.push(DrcViolation {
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
                        });
                    }
                }
                continue;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && pad.layers.contains(l))
            {
                let req = board.effective_clearance(Some(via.net), pad.net).0 as f64;
                let cp = point_to_pad_closest_nm(via.position, pad);
                let actual = cp.distance_nm - via.diameter.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: shared_layer,
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "via#{vi}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            pad.name,
                            actual / 1e6,
                            req / 1e6,
                            shared_layer
                        ),
                    });
                }
            } else if let Some(pad_drill) = pad.drill {
                check_pad_drill_overlap(pad_drill);
            }
        }

        for (vj, other) in solution.vias.iter().enumerate().skip(vi + 1) {
            if !v_bb_clr.intersects(via_bboxes[vj]) {
                continue;
            }
            if via.net == other.net {
                if via.spans_overlap(other) {
                    let center_dist = via.position.distance_nm(other.position);
                    let min_drill_sep = via.drill.half_f64() + other.drill.half_f64();
                    if center_dist + CLEARANCE_EPS_NM < min_drill_sep {
                        let loc = Point::nm(
                            via.position.x.0.midpoint(other.position.x.0),
                            via.position.y.0.midpoint(other.position.y.0),
                        );
                        violations.push(DrcViolation {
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
                        });
                    }
                }
                continue;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && other.spans_layer(l))
            {
                let req = board.effective_clearance(Some(via.net), Some(other.net)).0 as f64;
                let center_dist = via.position.distance_nm(other.position);
                let actual = center_dist - via.diameter.half_f64() - other.diameter.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    let loc = Point::nm(
                        via.position.x.0 + (other.position.x.0 - via.position.x.0) / 2,
                        via.position.y.0 + (other.position.y.0 - via.position.y.0) / 2,
                    );
                    violations.push(DrcViolation {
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
                    });
                }
            }
        }
    }

    // 7. Electrical connectivity check & ratsnest generation.
    let conn = check_connectivity(board, solution);
    let mut ratsnest = Vec::new();
    let mut routed_nets = 0usize;
    let total_nets = conn.len();

    for nc in conn {
        if nc.is_connected() {
            routed_nets += 1;
        } else {
            let missing = nc.missing_links.len();
            let first_pt = nc.missing_links[0].0;
            for (p1, p2) in nc.missing_links {
                ratsnest.push((nc.net, p1, p2));
            }
            violations.push(DrcViolation {
                kind: ViolationKind::UnconnectedNet {
                    net: nc.net,
                    net_name: nc.net_name.clone(),
                    missing_connections: missing,
                },
                location: first_pt,
                message: format!(
                    "net '{}' ({}) has {missing} missing connection(s)",
                    nc.net_name, nc.net
                ),
            });
        }
    }

    let total_wirelength_mm = solution
        .tracks
        .iter()
        .map(|t| t.length_nm() / 1_000_000.0)
        .sum();

    DrcReport {
        violations,
        ratsnest,
        metrics: RouteMetrics {
            total_wirelength_mm,
            track_count: solution.tracks.len(),
            via_count: solution.vias.len(),
            routed_nets,
            total_nets,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{FilledZone, LayerSet, Nm, Polygon, Rect, Track, Via};

    fn simple_two_net_board() -> (Board, NetId, NetId) {
        let mut b = Board::builder("two_net", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "A1",
            Point::mm(2.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(18.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "B1",
            Point::mm(10.0, 2.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "B2",
            Point::mm(10.0, 18.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n2),
        );
        (b.build(), n1, n2)
    }

    #[test]
    fn clean_via_bridge_passes_drc_and_connectivity() {
        let (board, n1, n2) = simple_two_net_board();
        let w = board.rules.trace_width;
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.0),
                    end: Point::mm(18.0, 10.0),
                    width: w,
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 2.0),
                    end: Point::mm(10.0, 6.0),
                    width: w,
                },
                Track {
                    net: n2,
                    layer: LayerId::BOTTOM,
                    start: Point::mm(10.0, 6.0),
                    end: Point::mm(10.0, 14.0),
                    width: w,
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 14.0),
                    end: Point::mm(10.0, 18.0),
                    width: w,
                },
            ],
            vias: vec![
                Via {
                    net: n2,
                    position: Point::mm(10.0, 6.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                Via {
                    net: n2,
                    position: Point::mm(10.0, 14.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
            ],
            zones: vec![],
        };

        let report = check_drc(&board, &sol);
        assert!(
            report.is_clean(),
            "unexpected violations: {:?}",
            report.violations
        );
        assert_eq!(report.metrics.routed_nets, 2);
        assert_eq!(report.metrics.via_count, 2);
        assert!((report.metrics.total_wirelength_mm - 32.0).abs() < 1e-6);
    }

    #[test]
    fn crossing_tracks_on_same_layer_trigger_clearance_violation() {
        let (board, n1, n2) = simple_two_net_board();
        let w = board.rules.trace_width;
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.0),
                    end: Point::mm(18.0, 10.0),
                    width: w,
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 2.0),
                    end: Point::mm(10.0, 18.0),
                    width: w,
                },
            ],
            vias: vec![],
            zones: vec![],
        };

        let report = check_drc(&board, &sol);
        assert!(!report.is_clean());
        assert!(
            report
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
        );
    }

    #[test]
    fn keepout_and_unconnected_net_are_reported() {
        let mut b = Board::builder("ko", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_keepout("HOLE", Rect::from_mm(9.0, 3.0, 11.0, 7.0), LayerSet::All);
        let board = b.build();

        // Empty solution -> unconnected net
        let empty_report = check_drc(&board, &RoutingSolution::new());
        assert_eq!(empty_report.ratsnest.len(), 1);
        assert!(
            empty_report
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::UnconnectedNet { .. }))
        );

        // Straight track right through keepout -> Keepout violation
        let sol = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![],
            zones: vec![],
        };
        let ko_report = check_drc(&board, &sol);
        assert!(
            ko_report
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::Keepout { .. }))
        );
    }

    #[test]
    fn via_in_pad_respects_design_rule_flag() {
        let mut b = Board::builder("vip", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(17.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        let mut board = b.build();

        let sol = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId::BOTTOM,
                start: Point::mm(3.0, 5.0),
                end: Point::mm(17.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![
                Via {
                    net: n1,
                    position: Point::mm(3.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                Via {
                    net: n1,
                    position: Point::mm(17.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
            ],
            zones: vec![],
        };

        // Default allow_via_in_pad = false -> should report 2 ViaInPad violations.
        let strict = check_drc(&board, &sol);
        assert_eq!(
            strict
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::ViaInPad { .. }))
                .count(),
            2
        );

        // Enabling allow_via_in_pad = true -> clean!
        board.rules.allow_via_in_pad = true;
        let relaxed = check_drc(&board, &sol);
        assert!(relaxed.is_clean(), "unexpected: {:?}", relaxed.violations);
    }

    #[test]
    fn via_geometry_and_same_net_drill_overlap_are_reported() {
        let mut b = Board::builder("via_checks", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![
                // Undersized via
                Via {
                    net: n1,
                    position: Point::mm(8.0, 5.0),
                    diameter: Nm::from_um(400),
                    drill: Nm::from_um(300),
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                // Two same-net vias with overlapping drill holes
                Via {
                    net: n1,
                    position: Point::mm(12.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                Via {
                    net: n1,
                    position: Point::mm(12.1, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
            ],
            zones: vec![],
        };

        let report = check_drc(&board, &sol);
        assert!(
            report
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::ViaGeometry { .. }))
        );
        assert!(
            report
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
        );
    }

    #[test]
    fn filled_copper_zone_connects_pads_and_vias() {
        let mut b = Board::builder("gnd_pour", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        b.add_tht_pad(
            "G2",
            Point::mm(17.0, 5.0),
            Nm::from_mm(1.4),
            Nm::from_mm(0.7),
            Some(gnd),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                polygons: vec![Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 9.0))],
            }],
        };

        let report = check_drc(&board, &sol);
        assert!(report.is_clean(), "unexpected: {:?}", report.violations);
        assert_eq!(report.metrics.routed_nets, 1);
    }

    #[test]
    fn same_net_via_to_tht_drill_overlap_ignores_allow_via_in_pad_and_layer_span() {
        let mut b = Board::builder("tht_drill", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let n1 = b.add_net("N1");
        // Partial-layer drilled pad (copper only on L0 with tiny 0.1mm diameter, drill = 2.0mm -> radius 1.0mm).
        // Unexpanded copper AABB + via AABB + max_clr = 0.05 + 0.30 + 0.20 = 0.55mm < 1.0mm center_dist,
        // so removing the drill-expanded AABB union in `check_drc` would falsely skip this collision.
        b.add_pad(
            "THT1",
            Point::mm(5.0, 5.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(0.1),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            Some(Nm::from_mm(2.0)),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        let mut board = b.build();
        board.rules.allow_via_in_pad = true;

        // Blind via on L2..=L3 (disjoint from pad.layers = L0) at center_dist = 1.0mm < 0.15 + 1.0 = 1.15mm.
        let sol_overlap = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(5.0, 5.0),
                end: Point::mm(15.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![Via {
                net: n1,
                position: Point::mm(6.0, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill, // 0.3mm -> radius 0.15mm
                start_layer: LayerId(2),
                end_layer: LayerId(3),
            }],
            zones: vec![],
        };

        let report = check_drc(&board, &sol_overlap);
        let overlaps: Vec<_> = report
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
            .collect();
        assert_eq!(overlaps.len(), 1, "violations: {:?}", report.violations);
        assert_eq!(overlaps[0].location, Point::mm(5.5, 5.0));
        assert_eq!(
            overlaps[0].kind,
            ViolationKind::DrillOverlap {
                item_a: format!("via#0({n1})"),
                item_b: "pad(THT1)".to_string(),
                actual_nm: Nm::from_mm(1.0).0,
                required_nm: Nm::from_mm(1.15).0,
            }
        );

        // Via just outside THT drill radius (0.6mm >= 0.55mm) passes even when allow_via_in_pad=false
        // and even if copper annular ring overlaps a wider THT pad (ViaInPad applies only to SMD).
        let mut b2 = Board::builder("tht_annular_ok", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n2 = b2.add_net("N2");
        b2.add_tht_pad(
            "THT_WIDE",
            Point::mm(5.0, 5.0),
            Nm::from_mm(2.0),
            Nm::from_mm(0.8),
            Some(n2),
        );
        b2.add_smd_circle_pad(
            "P2",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n2),
        );
        let board2 = b2.build();
        assert!(!board2.rules.allow_via_in_pad);
        let sol_clean = RoutingSolution {
            tracks: vec![Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 5.0),
                end: Point::mm(15.0, 5.0),
                width: board2.rules.trace_width,
            }],
            vias: vec![Via {
                net: n2,
                position: Point::mm(5.6, 5.0), // 0.6mm >= 0.55mm drill sep, inside 1.0mm THT copper radius
                diameter: board2.rules.via_diameter,
                drill: board2.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            }],
            zones: vec![],
        };
        let report_clean = check_drc(&board2, &sol_clean);
        assert!(
            report_clean.is_clean(),
            "unexpected: {:?}",
            report_clean.violations
        );
    }

    #[test]
    fn foreign_partial_layer_tht_reports_drill_overlap_without_double_reporting_clearance() {
        let mut b = Board::builder("foreign_tht", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "A1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        // Foreign THT pad whose copper only exists on L0 and L3 (non-functional inner pads omitted).
        b.add_pad(
            "F_THT",
            Point::mm(10.0, 5.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n2),
            Some(Nm::from_mm(0.8)),
        );
        let board = b.build();

        // Case 1: Buried via on L1..=L2 (no shared copper layer with F_THT) piercing F_THT's drill barrel -> DrillOverlap only.
        let sol_buried = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![Via {
                net: n1,
                position: Point::mm(10.2, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(1),
                end_layer: LayerId(2),
            }],
            zones: vec![],
        };
        let rep_buried = check_drc(&board, &sol_buried);
        let via_pad_drill = rep_buried
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
            .count();
        let via_pad_clr = rep_buried
            .violations
            .iter()
            .filter(|v| {
                matches!(
                    &v.kind,
                    ViolationKind::Clearance { item_a, item_b, .. }
                        if item_a.starts_with("via#") && item_b == "pad(F_THT)"
                )
            })
            .count();
        assert_eq!(via_pad_drill, 1, "violations: {:?}", rep_buried.violations);
        assert_eq!(
            via_pad_clr, 0,
            "should not report copper clearance on disjoint layers"
        );

        // Case 2: Through via on L0..=L3 (shares L0 and L3 with F_THT) -> Clearance only, no double-reporting.
        let sol_through = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId(1),
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![Via {
                net: n1,
                position: Point::mm(10.2, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(3),
            }],
            zones: vec![],
        };
        let rep_through = check_drc(&board, &sol_through);
        let through_drill = rep_through
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
            .count();
        let through_clr = rep_through
            .violations
            .iter()
            .filter(|v| {
                matches!(
                    &v.kind,
                    ViolationKind::Clearance { item_a, item_b, .. }
                        if item_a.starts_with("via#") && item_b == "pad(F_THT)"
                )
            })
            .count();
        assert_eq!(through_clr, 1, "violations: {:?}", rep_through.violations);
        assert_eq!(
            through_drill, 0,
            "should not double-report DrillOverlap alongside Clearance"
        );

        // Case 3: Unconnected drilled pad (`net: None`) with no copper layers -> DrillOverlap only.
        let mut b3 = Board::builder("unconnected_npth", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n3 = b3.add_net("N3");
        b3.add_smd_circle_pad(
            "U1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n3),
        );
        b3.add_smd_circle_pad(
            "U2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n3),
        );
        b3.add_pad(
            "NPTH1",
            Point::mm(10.0, 5.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::Some(vec![]),
            None,
            Some(Nm::from_mm(1.0)),
        );
        let board3 = b3.build();
        let sol_npth = RoutingSolution {
            tracks: vec![Track {
                net: n3,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board3.rules.trace_width,
            }],
            vias: vec![Via {
                net: n3,
                position: Point::mm(10.3, 5.0),
                diameter: board3.rules.via_diameter,
                drill: board3.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            }],
            zones: vec![],
        };
        let rep_npth = check_drc(&board3, &sol_npth);
        assert_eq!(
            rep_npth
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
                .count(),
            1,
            "violations: {:?}",
            rep_npth.violations
        );
    }

    #[test]
    fn blind_buried_via_drill_overlap_uses_via_span_overlap() {
        let mut b = Board::builder("blind_vias", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        let board = b.build();

        // Disjoint spans L0..=L1 and L2..=L3 at identical XY -> ALLOWED.
        let sol_disjoint = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![
                Via {
                    net: n1,
                    position: Point::mm(10.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
                Via {
                    net: n1,
                    position: Point::mm(10.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(2),
                    end_layer: LayerId(3),
                },
            ],
            zones: vec![],
        };
        let rep_disjoint = check_drc(&board, &sol_disjoint);
        assert!(
            rep_disjoint.is_clean(),
            "disjoint blind/buried vias should be allowed: {:?}",
            rep_disjoint.violations
        );

        // Boundary-layer sharing L0..=L1 and L1..=L2 at overlapping XY -> DISALLOWED.
        let sol_boundary = RoutingSolution {
            tracks: sol_disjoint.tracks,
            vias: vec![
                Via {
                    net: n1,
                    position: Point::mm(10.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
                Via {
                    net: n1,
                    position: Point::mm(10.1, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(1),
                    end_layer: LayerId(2),
                },
            ],
            zones: vec![],
        };
        let rep_boundary = check_drc(&board, &sol_boundary);
        assert_eq!(
            rep_boundary
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
                .count(),
            1,
            "boundary-sharing vias must trigger DrillOverlap: {:?}",
            rep_boundary.violations
        );
    }

    #[test]
    fn directly_touching_same_net_pads_form_electrical_contact() {
        // 1. Unrotated split thermal pads touching within 10 nm -> connected with 0 tracks.
        let mut b = Board::builder("touching_pads", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("THERM");
        b.add_pad(
            "T1",
            Point::mm(5.0, 5.0),
            pcb_core::PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(n1),
            None,
        );
        // Edge-to-edge gap = 10 nm (x=6.0mm vs x=6.0mm + 10nm)
        b.add_pad(
            "T2",
            Point::nm(Nm::from_mm(7.0).0 + 10, Nm::from_mm(5.0).0),
            pcb_core::PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(n1),
            None,
        );
        let board = b.build();
        let report = check_drc(&board, &RoutingSolution::new());
        assert!(report.is_clean(), "unexpected: {:?}", report.violations);
        assert_eq!(report.metrics.routed_nets, 1);

        // 2. Rotated 45° touching pads -> connected with 0 tracks.
        let mut b_rot = Board::builder("rot_touching", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n_rot = b_rot.add_net("ROT");
        let step = (2.0_f64.sqrt() * 1_000_000.0).round() as i64; // 2mm diagonal spacing along +45°
        b_rot.add_pad(
            "R1",
            Point::mm(5.0, 5.0),
            pcb_core::PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            45_000,
            LayerSet::Single(LayerId::TOP),
            Some(n_rot),
            None,
        );
        b_rot.add_pad(
            "R2",
            Point::nm(Nm::from_mm(5.0).0 + step, Nm::from_mm(5.0).0 + step),
            pcb_core::PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            45_000,
            LayerSet::Single(LayerId::TOP),
            Some(n_rot),
            None,
        );
        let rep_rot = check_drc(&b_rot.build(), &RoutingSolution::new());
        assert!(rep_rot.is_clean(), "unexpected: {:?}", rep_rot.violations);

        // 3. Same XY but different layers (TOP vs BOTTOM) -> NOT connected.
        let mut b_diff = Board::builder("diff_layer_pads", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n_diff = b_diff.add_net("DIFF");
        b_diff.add_smd_circle_pad(
            "D1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(n_diff),
        );
        b_diff.add_smd_circle_pad(
            "D2",
            Point::mm(5.0, 5.0),
            Nm::from_mm(2.0),
            LayerId::BOTTOM,
            Some(n_diff),
        );
        let rep_diff = check_drc(&b_diff.build(), &RoutingSolution::new());
        assert!(
            rep_diff
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::UnconnectedNet { .. }))
        );

        // 4. Gap > 10 nm (15 nm) on same layer -> NOT connected.
        let mut b_gap = Board::builder("gap_pads", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n_gap = b_gap.add_net("GAP");
        b_gap.add_smd_circle_pad(
            "G1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(n_gap),
        );
        b_gap.add_smd_circle_pad(
            "G2",
            Point::nm(Nm::from_mm(7.0).0 + 15, Nm::from_mm(5.0).0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(n_gap),
        );
        let rep_gap = check_drc(&b_gap.build(), &RoutingSolution::new());
        assert!(
            rep_gap
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::UnconnectedNet { .. }))
        );
    }
}
