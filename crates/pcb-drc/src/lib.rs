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
    ViaDrillOverlap {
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

    let pad_bboxes: Vec<Rect> = board.pads.iter().map(|p| p.bbox()).collect();
    let track_bboxes: Vec<Rect> = solution
        .tracks
        .iter()
        .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + 1)))
        .collect();
    let via_bboxes: Vec<Rect> = solution
        .vias
        .iter()
        .map(|v| Rect::from_center_size(v.position, v.diameter, v.diameter))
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

    // 6. Via-to-Pad (foreign clearance + same-net via-in-pad) & Via-to-Via checks.
    for (vi, via) in solution.vias.iter().enumerate() {
        let v_bb = via_bboxes[vi];
        let v_bb_clr = v_bb.expand(clr_pad);

        for (pi, pad) in board.pads.iter().enumerate() {
            if !v_bb_clr.intersects(pad_bboxes[pi]) {
                continue;
            }
            if pad.net == Some(via.net) {
                if !board.rules.allow_via_in_pad
                    && pad.is_smd()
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
            }
        }

        for (vj, other) in solution.vias.iter().enumerate().skip(vi + 1) {
            if !v_bb_clr.intersects(via_bboxes[vj]) {
                continue;
            }
            if via.net == other.net {
                let center_dist = via.position.distance_nm(other.position);
                let min_drill_sep = via.drill.half_f64() + other.drill.half_f64();
                if center_dist + CLEARANCE_EPS_NM < min_drill_sep {
                    let loc = Point::nm(
                        via.position.x.0 + (other.position.x.0 - via.position.x.0) / 2,
                        via.position.y.0 + (other.position.y.0 - via.position.y.0) / 2,
                    );
                    violations.push(DrcViolation {
                        kind: ViolationKind::ViaDrillOverlap {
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
                .any(|v| matches!(v.kind, ViolationKind::ViaDrillOverlap { .. }))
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
}
