pub mod connectivity;
mod spatial;

use std::ops::ControlFlow;

use pcb_core::distance::{
    ClosestPoints, pad_to_polygon_closest_nm, point_to_board_margin_closest_nm,
    point_to_keepout_closest_nm, point_to_pad_closest_nm, point_to_polygon_boundary_distance_nm,
    point_to_polygon_closest_nm, point_to_segment_closest_nm, point_to_segment_distance_nm,
    polygon_overlaps_keepout_nm, polygon_to_board_margin_closest_nm, polygon_to_polygon_closest_nm,
    segment_to_board_margin_closest_nm, segment_to_keepout_closest_nm, segment_to_pad_closest_nm,
    segment_to_pad_distance_nm, segment_to_polygon_closest_nm, segment_to_rect_distance_nm,
    segment_to_segment_closest_nm, segment_to_segment_distance_nm, segments_intersect,
};
use pcb_core::{Board, Keepout, LayerId, NetId, Nm, Pad, Point, Rect, RoutingSolution, Track, Via};

use crate::connectivity::check_connectivity_with_index;
use crate::spatial::{AabbEntry, AabbTree, IndexedPolygon, IndexedZonePoly, NetIndex};

/// 1 nm geometric rounding tolerance to prevent floating-point sqrt false positives.
const CLEARANCE_EPS_NM: f64 = 1.0;

/// 10 nm eroded-interior penetration threshold for filled copper zone keepout checks (ADR-0002).
const ZONE_KEEPOUT_EPS_NM: f64 = 10.0;

/// Sentinel value indicating a `LayerId` is not present on the board.
const INVALID_LAYER_SLOT: u16 = u16::MAX;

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
    let net_index = NetIndex::new(board);
    let valid_layers: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let layer_count = valid_layers.len();

    let mut layer_slot_by_id = [INVALID_LAYER_SLOT; 256];
    for (idx, &lid) in valid_layers.iter().enumerate() {
        let slot = lid.0 as usize;
        if layer_slot_by_id[slot] == INVALID_LAYER_SLOT {
            layer_slot_by_id[slot] = idx as u16;
        }
    }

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

    // Build IndexedPolygons for all valid-layer filled-zone islands (>= 3 vertices) once,
    // shared across zone DRC phases and electrical connectivity.
    let mut zone_layer_slots: Vec<u16> = vec![INVALID_LAYER_SLOT; solution.zones.len()];
    let mut indexed_zones: Vec<IndexedZonePoly<'_>> = Vec::new();
    let mut zone_poly_ranges: Vec<(usize, usize)> = vec![(0, 0); solution.zones.len()];
    for (zi, zone) in solution.zones.iter().enumerate() {
        let l_slot = layer_slot_by_id[zone.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        zone_layer_slots[zi] = l_slot;
        let start = indexed_zones.len();
        for (pi, poly) in zone.polygons.iter().enumerate() {
            if !poly.is_valid() {
                continue;
            }
            let indexed = IndexedPolygon::new(poly);
            let Some(bbox) = indexed.bbox() else {
                continue;
            };
            indexed_zones.push(IndexedZonePoly {
                zone_idx: zi,
                poly_idx: pi,
                net: zone.net,
                layer: zone.layer,
                layer_slot: l_slot,
                clearance: zone.clearance,
                poly,
                indexed,
                bbox,
            });
        }
        zone_poly_ranges[zi] = (start, indexed_zones.len());
    }

    // Keepout BVHs store exact `ko.rect.expand(Nm(1))`, queried with unexpanded track/via copper bboxes.
    let mut keepout_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut keepout_entries_all: Vec<AabbEntry> = Vec::with_capacity(board.keepouts.len());
    for (ki, ko) in board.keepouts.iter().enumerate() {
        let entry = AabbEntry {
            bbox: ko.rect.expand(Nm(1)),
            index: ki as u32,
        };
        keepout_entries_all.push(entry);
        for (l_idx, &lid) in valid_layers.iter().enumerate() {
            if ko.layers.contains(lid) {
                keepout_entries_by_layer[l_idx].push(entry);
            }
        }
    }
    let keepout_trees: Vec<AabbTree> = keepout_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();
    let keepout_tree_all = AabbTree::build(keepout_entries_all);

    let mut hit_indices: Vec<u32> = Vec::new();
    let mut track_layer_slots: Vec<u16> = vec![INVALID_LAYER_SLOT; solution.tracks.len()];

    // 1. Validate tracks: layer existence, minimum width, board edge, keepouts.
    for (ti, track) in solution.tracks.iter().enumerate() {
        let label = format!("track#{ti}({})", track.net);
        let l_slot = layer_slot_by_id[track.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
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
        track_layer_slots[ti] = l_slot;

        let min_width = net_index.trace_width(track.net);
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
        keepout_trees[l_slot as usize].query(tbb, |ki| hit_indices.push(ki));
        if hit_indices.len() > 1 {
            hit_indices.sort_unstable();
        }
        for &ki in &hit_indices {
            let ko = &board.keepouts[ki as usize];
            if !tbb.intersects(ko.rect) {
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
        hit_indices.clear();
    }

    let mut via_valid: Vec<bool> = vec![false; solution.vias.len()];

    // 2. Validate vias: layers, geometry, board edge, keepouts.
    let top_layer = board.layers.first().map(|l| l.id);
    let bottom_layer = board.layers.last().map(|l| l.id);

    for (vi, via) in solution.vias.iter().enumerate() {
        let label = format!("via#{vi}({})", via.net);
        if layer_slot_by_id[via.start_layer.0 as usize] == INVALID_LAYER_SLOT
            || layer_slot_by_id[via.end_layer.0 as usize] == INVALID_LAYER_SLOT
        {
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
        via_valid[vi] = true;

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
                    kind: ViolationKind::ViaGeometry {
                        item: label.clone(),
                        reason: reason.clone(),
                    },
                    location: via.position,
                    message: format!("{label}: {reason}"),
                });
            }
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
        keepout_tree_all.query(vbb, |ki| hit_indices.push(ki));
        if hit_indices.len() > 1 {
            hit_indices.sort_unstable();
        }
        for &ki in &hit_indices {
            let ko = &board.keepouts[ki as usize];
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
        for (l_idx, &lid) in valid_layers.iter().enumerate() {
            if pad.layers.contains(lid) {
                pad_entries_by_layer[l_idx].push(entry);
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
        flush_sorted_violations(&mut item_violations, &mut violations);
    }

    // 4. Track-to-Pad clearances (different nets or unconnected pads, shared layer).
    for (ti, track) in solution.tracks.iter().enumerate() {
        let l_slot = track_layer_slots[ti];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let t_bb = track_bboxes[ti].expand(Nm(net_index.clearance(Some(track.net)).0.max(0) + 2));
        pad_trees[l_slot as usize].query(t_bb, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];
            if pad.net == Some(track.net) {
                return;
            }
            let req = net_index.effective_clearance(Some(track.net), pad.net).0 as f64;
            let cp = segment_to_pad_closest_nm(track.segment(), pad);
            let actual = cp.distance_nm - track.width.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                item_violations.push((
                    pi_u32,
                    DrcViolation {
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
                    },
                ));
            }
        });
        flush_sorted_violations(&mut item_violations, &mut violations);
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
        flush_sorted_violations(&mut item_violations, &mut violations);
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
            let mut check_pad_drill_overlap = |pad_drill: Nm| {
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
                        item_violations.push((
                            pi_u32,
                            DrcViolation {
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
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && pad.layers.contains(l))
            {
                let req = net_index
                    .effective_clearance(Some(via.net), pad.net)
                    .0 as f64;
                let cp = point_to_pad_closest_nm(via.position, pad);
                let actual = cp.distance_nm - via.diameter.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    item_violations.push((
                        pi_u32,
                        DrcViolation {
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
                        },
                    ));
                }
            } else if let Some(pad_drill) = pad.drill {
                check_pad_drill_overlap(pad_drill);
            }
        });
        flush_sorted_violations(&mut item_violations, &mut violations);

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
        flush_sorted_violations(&mut item_violations, &mut violations);
    }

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
        for za in &indexed_zones {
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
            flush_sorted_violations(&mut item_violations, &mut violations);
        }

        // 7c. Zone-to-Pad clearances (foreign, unconnected, and NPTH pads on same layer).
        for za in &indexed_zones {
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
            flush_sorted_violations(&mut item_violations, &mut violations);
        }

        // 7d. Zone-to-Via clearances (different nets, shared layer).
        for za in &indexed_zones {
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
            flush_sorted_violations(&mut item_violations, &mut violations);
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
            flush_sorted_violations(&mut item_violations, &mut violations);
        }
    }

    // 8. Electrical connectivity check & ratsnest generation (reusing pre-indexed zone polygons).
    let conn = check_connectivity_with_index(board, solution, &net_index, Some(&indexed_zones));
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

#[inline]
fn flush_sorted_violations(
    item_violations: &mut Vec<(u32, DrcViolation)>,
    out: &mut Vec<DrcViolation>,
) {
    if item_violations.len() > 1 {
        item_violations.sort_unstable_by_key(|(idx, _)| *idx);
    }
    for (_, v) in item_violations.drain(..) {
        out.push(v);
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
                clearance: None,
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
        board.rules.allow_blind_buried_vias = true;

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
        let mut board = b.build();
        board.rules.allow_blind_buried_vias = true;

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
        let mut board = b.build();
        board.rules.allow_blind_buried_vias = true;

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

    // -----------------------------------------------------------------------
    // Brute-force oracle & 1:1 parity verification suite (#16 / #35)
    // -----------------------------------------------------------------------

    /// Independent unindexed brute-force connectivity oracle (no `NetIndex`,
    /// no `AabbTree`, no `IndexedPolygon`).
    fn brute_force_check_connectivity(
        board: &Board,
        solution: &RoutingSolution,
    ) -> Vec<crate::connectivity::NetConnectivity> {
        use pcb_core::distance::{
            pad_to_pad_distance_nm, point_to_pad_distance_nm, point_to_polygon_distance_nm,
            point_to_segment_distance_nm, segment_to_pad_distance_nm,
            segment_to_polygon_distance_nm, segment_to_segment_distance_nm,
        };

        const CONTACT_EPS_NM: f64 = 10.0;
        let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
        let mut results = Vec::new();

        for net in &board.nets {
            let pads: Vec<&pcb_core::Pad> = board.pads_on_net(net.id).collect();
            if pads.len() < 2 {
                continue;
            }
            let tracks: Vec<&Track> = solution.tracks.iter().filter(|t| t.net == net.id).collect();
            let vias: Vec<&Via> = solution.vias.iter().filter(|v| v.net == net.id).collect();
            let mut zone_polys: Vec<(LayerId, &Polygon)> = Vec::new();
            for fz in &solution.zones {
                if fz.net == net.id && layer_ids.contains(&fz.layer) {
                    for poly in &fz.polygons {
                        if poly.is_valid() {
                            zone_polys.push((fz.layer, poly));
                        }
                    }
                }
            }

            let p_off = 0usize;
            let t_off = pads.len();
            let v_off = t_off + tracks.len();
            let z_off = v_off + vias.len();
            let total = z_off + zone_polys.len();
            let mut parent: Vec<usize> = (0..total).collect();
            let find = |parent: &mut [usize], mut x: usize| -> usize {
                while parent[x] != x {
                    parent[x] = parent[parent[x]];
                    x = parent[x];
                }
                x
            };
            let union = |parent: &mut [usize], a: usize, b: usize| {
                let ra = find(parent, a);
                let rb = find(parent, b);
                if ra != rb {
                    parent[ra] = rb;
                }
            };

            for (pi, pad) in pads.iter().enumerate() {
                for (pj, other) in pads.iter().enumerate().skip(pi + 1) {
                    if layer_ids
                        .iter()
                        .any(|&l| pad.layers.contains(l) && other.layers.contains(l))
                        && pad_to_pad_distance_nm(pad, other) <= CONTACT_EPS_NM
                    {
                        union(&mut parent, p_off + pi, p_off + pj);
                    }
                }
                for (ti, track) in tracks.iter().enumerate() {
                    if pad.layers.contains(track.layer)
                        && segment_to_pad_distance_nm(track.segment(), pad)
                            <= track.width.half_f64() + CONTACT_EPS_NM
                    {
                        union(&mut parent, p_off + pi, t_off + ti);
                    }
                }
                for (vi, via) in vias.iter().enumerate() {
                    if layer_ids
                        .iter()
                        .any(|&l| pad.layers.contains(l) && via.spans_layer(l))
                        && point_to_pad_distance_nm(via.position, pad)
                            <= via.diameter.half_f64() + CONTACT_EPS_NM
                    {
                        union(&mut parent, p_off + pi, v_off + vi);
                    }
                }
                for (zi, &(zlayer, zpoly)) in zone_polys.iter().enumerate() {
                    if pad.layers.contains(zlayer)
                        && (zpoly.contains_point(pad.position)
                            || zpoly
                                .edges()
                                .any(|e| segment_to_pad_distance_nm(e, pad) <= CONTACT_EPS_NM))
                    {
                        union(&mut parent, p_off + pi, z_off + zi);
                    }
                }
            }

            for (i, ta) in tracks.iter().enumerate() {
                for (j, tb) in tracks.iter().enumerate().skip(i + 1) {
                    if ta.layer == tb.layer
                        && segment_to_segment_distance_nm(ta.segment(), tb.segment())
                            <= ta.width.half_f64() + tb.width.half_f64() + CONTACT_EPS_NM
                    {
                        union(&mut parent, t_off + i, t_off + j);
                    }
                }
                for (vi, via) in vias.iter().enumerate() {
                    if via.spans_layer(ta.layer)
                        && point_to_segment_distance_nm(via.position, ta.segment())
                            <= ta.width.half_f64() + via.diameter.half_f64() + CONTACT_EPS_NM
                    {
                        union(&mut parent, t_off + i, v_off + vi);
                    }
                }
                for (zi, &(zlayer, zpoly)) in zone_polys.iter().enumerate() {
                    if ta.layer == zlayer
                        && segment_to_polygon_distance_nm(ta.segment(), zpoly)
                            <= ta.width.half_f64() + CONTACT_EPS_NM
                    {
                        union(&mut parent, t_off + i, z_off + zi);
                    }
                }
            }

            for (i, va) in vias.iter().enumerate() {
                for (j, vb) in vias.iter().enumerate().skip(i + 1) {
                    if layer_ids
                        .iter()
                        .any(|&l| va.spans_layer(l) && vb.spans_layer(l))
                        && va.position.distance_nm(vb.position)
                            <= va.diameter.half_f64() + vb.diameter.half_f64() + CONTACT_EPS_NM
                    {
                        union(&mut parent, v_off + i, v_off + j);
                    }
                }
                for (zi, &(zlayer, zpoly)) in zone_polys.iter().enumerate() {
                    if va.spans_layer(zlayer)
                        && point_to_polygon_distance_nm(va.position, zpoly)
                            <= va.diameter.half_f64() + CONTACT_EPS_NM
                    {
                        union(&mut parent, v_off + i, z_off + zi);
                    }
                }
            }

            let mut comp_roots: Vec<usize> = Vec::new();
            let mut pad_comp: Vec<usize> = Vec::with_capacity(pads.len());
            for pi in 0..pads.len() {
                let root = find(&mut parent, p_off + pi);
                let cid = match comp_roots.iter().position(|&r| r == root) {
                    Some(idx) => idx,
                    None => {
                        comp_roots.push(root);
                        comp_roots.len() - 1
                    }
                };
                pad_comp.push(cid);
            }

            let comp_count = comp_roots.len();
            let mut missing_links = Vec::new();
            if comp_count > 1 {
                let mut in_tree = vec![false; comp_count];
                in_tree[0] = true;
                for _ in 1..comp_count {
                    let mut best_d = f64::INFINITY;
                    let mut best_pair = (Point::default(), Point::default());
                    let mut best_comp = 0;
                    for (i, pad_a) in pads.iter().enumerate() {
                        if !in_tree[pad_comp[i]] {
                            continue;
                        }
                        for (j, pad_b) in pads.iter().enumerate() {
                            if in_tree[pad_comp[j]] {
                                continue;
                            }
                            let d = pad_a.position.distance_nm(pad_b.position);
                            if d < best_d {
                                best_d = d;
                                best_pair = (pad_a.position, pad_b.position);
                                best_comp = pad_comp[j];
                            }
                        }
                    }
                    in_tree[best_comp] = true;
                    missing_links.push(best_pair);
                }
            }

            results.push(crate::connectivity::NetConnectivity {
                net: net.id,
                net_name: net.name.clone(),
                total_pads: pads.len(),
                component_count: comp_count,
                missing_links,
            });
        }
        results
    }

    /// Independent unindexed brute-force DRC oracle (no `NetIndex`, no `AabbTree`,
    /// no `IndexedPolygon`), excluding invalid-layer tracks/vias from phases 3–6.
    fn brute_force_check_drc(board: &Board, solution: &RoutingSolution) -> DrcReport {
        let mut violations = Vec::new();
        let valid_layers: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
        let mut track_valid = vec![false; solution.tracks.len()];
        let mut via_valid = vec![false; solution.vias.len()];

        // 1. Tracks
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
            track_valid[ti] = true;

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

            let margin = segment_to_board_margin_closest_nm(track.segment(), board);
            let copper_margin = margin.margin_nm - track.width.half_f64();
            let req_edge = board.rules.edge_clearance.0;
            if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
                violations.push(DrcViolation {
                    kind: ViolationKind::BoardEdge {
                        actual_nm: copper_margin.round() as i64,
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

            for ko in &board.keepouts {
                if !ko.layers.contains(track.layer) {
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

        // 2. Vias
        let top_layer = board.layers.first().map(|l| l.id);
        let bottom_layer = board.layers.last().map(|l| l.id);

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
            via_valid[vi] = true;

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
                        kind: ViolationKind::ViaGeometry {
                            item: label.clone(),
                            reason: reason.clone(),
                        },
                        location: via.position,
                        message: format!("{label}: {reason}"),
                    });
                }
            }

            let margin = point_to_board_margin_closest_nm(via.position, board);
            let copper_margin = margin.margin_nm - via.diameter.half_f64();
            let req_edge = board.rules.edge_clearance.0;
            if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
                violations.push(DrcViolation {
                    kind: ViolationKind::BoardEdge {
                        actual_nm: copper_margin.round() as i64,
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

            for ko in &board.keepouts {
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

        // 3. Track-to-Track
        for (i, ta) in solution.tracks.iter().enumerate() {
            if !track_valid[i] {
                continue;
            }
            for (j, tb) in solution.tracks.iter().enumerate().skip(i + 1) {
                if !track_valid[j] || ta.net == tb.net || ta.layer != tb.layer {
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

        // 4. Track-to-Pad
        for (ti, track) in solution.tracks.iter().enumerate() {
            if !track_valid[ti] {
                continue;
            }
            for pad in &board.pads {
                if pad.net == Some(track.net) || !pad.layers.contains(track.layer) {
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

        // 5. Track-to-Via
        for (ti, track) in solution.tracks.iter().enumerate() {
            if !track_valid[ti] {
                continue;
            }
            for (vi, via) in solution.vias.iter().enumerate() {
                if !via_valid[vi] || track.net == via.net || !via.spans_layer(track.layer) {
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

        // 6. Via-to-Pad & Via-to-Via
        for (vi, via) in solution.vias.iter().enumerate() {
            if !via_valid[vi] {
                continue;
            }
            for pad in &board.pads {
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
                if !via_valid[vj] {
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

        // 7. Filled Copper Zones (brute-force)
        type OracleZonePoly<'a> = (usize, usize, NetId, LayerId, Option<Nm>, &'a Polygon);
        let mut valid_zone_polys: Vec<OracleZonePoly<'_>> = Vec::new();
        for (zi, zone) in solution.zones.iter().enumerate() {
            if !valid_layers.contains(&zone.layer) {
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
            for (pi, poly) in zone.polygons.iter().enumerate() {
                if !poly.is_valid() {
                    continue;
                }
                valid_zone_polys.push((zi, pi, zone.net, zone.layer, zone.clearance, poly));
                let label = format!("zone#{zi}[{pi}]({})", zone.net);

                // Board edge & cutout clearance
                let margin = polygon_to_board_margin_closest_nm(poly, board);
                let req_edge = board.rules.edge_clearance.0;
                if margin.margin_nm + CLEARANCE_EPS_NM < req_edge as f64 {
                    violations.push(DrcViolation {
                        kind: ViolationKind::BoardEdge {
                            actual_nm: margin.margin_nm.round() as i64,
                            required_nm: req_edge,
                            layer: zone.layer,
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

                // Keepout checks
                for ko in &board.keepouts {
                    if !ko.layers.contains(zone.layer) {
                        continue;
                    }
                    if let Some(hit_pt) = polygon_overlaps_keepout_nm(poly, ko, ZONE_KEEPOUT_EPS_NM)
                    {
                        violations.push(DrcViolation {
                            kind: ViolationKind::Keepout {
                                layer: zone.layer,
                                keepout: ko.name.clone(),
                                item: label.clone(),
                            },
                            location: hit_pt,
                            message: format!("{label} violates keepout '{}'", ko.name),
                        });
                    }
                }
            }
        }

        // 7b. Zone-to-Track
        for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
            let label = format!("zone#{zi}[{pi}]({znet})");
            for (ti, track) in solution.tracks.iter().enumerate() {
                if !track_valid[ti] || znet == track.net || zlayer != track.layer {
                    continue;
                }
                let req = board
                    .effective_clearance(Some(znet), Some(track.net))
                    .max(zclr.unwrap_or(Nm::ZERO))
                    .0 as f64;
                let cp = segment_to_polygon_closest_nm(track.segment(), zpoly);
                let actual = cp.distance_nm - track.width.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("track#{ti}({})", track.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "{label} / track#{ti}({}) clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            actual / 1e6,
                            req / 1e6,
                            zlayer
                        ),
                    });
                }
            }
        }

        // 7c. Zone-to-Pad
        for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
            let label = format!("zone#{zi}[{pi}]({znet})");
            for pad in &board.pads {
                if pad.net == Some(znet) || !pad.layers.contains(zlayer) {
                    continue;
                }
                let req = board
                    .effective_clearance(Some(znet), pad.net)
                    .max(zclr.unwrap_or(Nm::ZERO))
                    .0 as f64;
                let cp = pad_to_polygon_closest_nm(pad, zpoly);
                let actual = cp.distance_nm;
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "{label} / pad {} clearance {:.3}mm < {:.3}mm on {}",
                            pad.name,
                            actual / 1e6,
                            req / 1e6,
                            zlayer
                        ),
                    });
                }
            }
        }

        // 7d. Zone-to-Via
        for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
            let label = format!("zone#{zi}[{pi}]({znet})");
            for (vi, via) in solution.vias.iter().enumerate() {
                if !via_valid[vi] || znet == via.net || !via.spans_layer(zlayer) {
                    continue;
                }
                let req = board
                    .effective_clearance(Some(znet), Some(via.net))
                    .max(zclr.unwrap_or(Nm::ZERO))
                    .0 as f64;
                let cp = point_to_polygon_closest_nm(via.position, zpoly);
                let actual = cp.distance_nm - via.diameter.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("via#{vi}({})", via.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "{label} / via#{vi}({}) clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            actual / 1e6,
                            req / 1e6,
                            zlayer
                        ),
                    });
                }
            }
        }

        // 7e. Zone-to-Zone (flat_a < flat_b)
        for (flat_a, &(zi_a, pi_a, net_a, layer_a, clr_a, poly_a)) in
            valid_zone_polys.iter().enumerate()
        {
            let label_a = format!("zone#{zi_a}[{pi_a}]({net_a})");
            for &(zi_b, pi_b, net_b, layer_b, clr_b, poly_b) in
                valid_zone_polys.iter().skip(flat_a + 1)
            {
                if net_a == net_b || layer_a != layer_b {
                    continue;
                }
                let req = board
                    .effective_clearance(Some(net_a), Some(net_b))
                    .max(clr_a.unwrap_or(Nm::ZERO))
                    .max(clr_b.unwrap_or(Nm::ZERO))
                    .0 as f64;
                let cp = polygon_to_polygon_closest_nm(poly_a, poly_b);
                let actual = cp.distance_nm;
                if actual + CLEARANCE_EPS_NM < req {
                    let label_b = format!("zone#{zi_b}[{pi_b}]({net_b})");
                    violations.push(DrcViolation {
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: layer_a,
                            item_a: label_a.clone(),
                            item_b: label_b.clone(),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "{label_a} / {label_b} clearance {:.3}mm < {:.3}mm on {}",
                            actual / 1e6,
                            req / 1e6,
                            layer_a
                        ),
                    });
                }
            }
        }

        // 8. Connectivity
        let conn = brute_force_check_connectivity(board, solution);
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

    struct Xorshift64(u64);

    impl Xorshift64 {
        fn next_u64(&mut self) -> u64 {
            let mut x = self.0;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.0 = x;
            x
        }

        fn range_usize(&mut self, upper: usize) -> usize {
            (self.next_u64() as usize) % upper
        }

        fn range_mm(&mut self, lo: f64, hi: f64) -> f64 {
            let t = (self.next_u64() & 0xFFFF) as f64 / 65535.0;
            lo + t * (hi - lo)
        }
    }

    #[test]
    fn oracle_parity_on_dense_deterministic_random_board() {
        let mut rng = Xorshift64(0x5EED_CAFE_1234_5678);
        let mut b = Board::builder("dense_rand", Rect::from_mm(0.0, 0.0, 40.0, 40.0)).layers(4);
        let mut nets = Vec::new();
        for i in 0..32 {
            nets.push(b.add_net(format!("N{i}")));
        }

        // 128 pads of varied shapes, rotations, layers, and drills (plus some unconnected pads)
        for p in 0..128 {
            let x = rng.range_mm(2.0, 38.0);
            let y = rng.range_mm(2.0, 38.0);
            let net = if p % 11 == 0 {
                None
            } else {
                Some(nets[p % nets.len()])
            };
            let shape = match p % 4 {
                0 => pcb_core::PadShape::Circle {
                    diameter: Nm::from_mm(0.8),
                },
                1 => pcb_core::PadShape::Rect {
                    width: Nm::from_mm(1.2),
                    height: Nm::from_mm(0.6),
                },
                2 => pcb_core::PadShape::Oval {
                    width: Nm::from_mm(1.4),
                    height: Nm::from_mm(0.7),
                },
                _ => pcb_core::PadShape::RoundRect {
                    width: Nm::from_mm(1.1),
                    height: Nm::from_mm(0.9),
                    corner_radius: Nm::from_mm(0.2),
                },
            };
            let rot = [0, 30_000, 45_000, 90_000, 135_000, 270_000][p % 6];
            let (layers, drill) = match p % 5 {
                0 => (LayerSet::All, Some(Nm::from_mm(0.5))),
                1 => (
                    LayerSet::Some(vec![LayerId(0), LayerId(3)]),
                    Some(Nm::from_mm(0.6)),
                ),
                _ => (LayerSet::Single(LayerId((p % 4) as u8)), None),
            };
            b.add_pad(
                format!("P{p}"),
                Point::mm(x, y),
                shape,
                rot,
                layers,
                net,
                drill,
            );
        }

        // 24 overlapping keepouts across layers
        for k in 0..24 {
            let x = rng.range_mm(4.0, 34.0);
            let y = rng.range_mm(4.0, 34.0);
            let layers = match k % 3 {
                0 => LayerSet::All,
                1 => LayerSet::Single(LayerId((k % 4) as u8)),
                _ => LayerSet::Some(vec![LayerId(1), LayerId(2)]),
            };
            b.add_keepout(
                format!("KO{k}"),
                Rect::from_mm(x, y, x + 2.5, y + 2.5),
                layers,
            );
        }

        let mut board = b.build();
        // Mix per-net HV clearance overrides and neckdown overrides
        board.nets[0].clearance = Some(Nm::from_um(800));
        board.nets[1].clearance = Some(Nm::from_um(600));
        board.nets[2].clearance = Some(Nm::from_um(100));
        board.nets[3].trace_width = Some(Nm::from_um(400));

        // 160 tracks + 80 vias densely packed to trigger every violation kind in unsorted BVH order
        let mut tracks = Vec::with_capacity(160);
        for t in 0..160 {
            let x1 = rng.range_mm(0.2, 39.8);
            let y1 = rng.range_mm(0.2, 39.8);
            let x2 = (x1 + rng.range_mm(-6.0, 6.0)).clamp(0.2, 39.8);
            let y2 = (y1 + rng.range_mm(-6.0, 6.0)).clamp(0.2, 39.8);
            tracks.push(Track {
                net: nets[rng.range_usize(nets.len())],
                layer: LayerId((t % 4) as u8),
                start: Point::mm(x1, y1),
                end: Point::mm(x2, y2),
                width: if t % 17 == 0 {
                    Nm::from_um(150)
                } else {
                    board.rules.trace_width
                },
            });
        }

        let mut vias = Vec::with_capacity(80);
        for v in 0..80 {
            let x = rng.range_mm(0.2, 39.8);
            let y = rng.range_mm(0.2, 39.8);
            let (s, e) = match v % 4 {
                0 => (LayerId(0), LayerId(3)),
                1 => (LayerId(0), LayerId(1)),
                2 => (LayerId(1), LayerId(2)),
                _ => (LayerId(2), LayerId(3)),
            };
            vias.push(Via {
                net: nets[rng.range_usize(nets.len())],
                position: Point::mm(x, y),
                diameter: if v % 19 == 0 {
                    Nm::from_um(450)
                } else {
                    board.rules.via_diameter
                },
                drill: board.rules.via_drill,
                start_layer: s,
                end_layer: e,
            });
        }

        let sol = RoutingSolution {
            tracks,
            vias,
            zones: vec![],
        };

        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert!(
            actual.violations.len() > 50,
            "dense random board should trigger many violations across phases, got {}",
            actual.violations.len()
        );
        assert_eq!(actual, expected);
    }

    #[test]
    fn oracle_parity_on_per_net_hv_overrides_both_directions() {
        let mut b = Board::builder("hv_dir", Rect::from_mm(0.0, 0.0, 40.0, 20.0));
        let norm = b.add_net("NORM"); // default 0.20mm clearance
        let hv = b.add_net("HV"); // 1.00mm clearance override
        let hv2 = b.add_net("HV2"); // 0.80mm clearance override

        // Pads positioned at 0.50mm edge-to-edge gap (violates HV 1.00mm, passes NORM 0.20mm)
        b.add_smd_circle_pad(
            "P_NORM",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(norm),
        );
        b.add_smd_circle_pad(
            "P_HV",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(hv),
        );
        b.add_smd_circle_pad(
            "P_HV2",
            Point::mm(25.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(hv2),
        );

        let mut board = b.build();
        board.nets[1].clearance = Some(Nm::from_mm(1.0));
        board.nets[2].clearance = Some(Nm::from_mm(0.8));

        let w = board.rules.trace_width; // 0.25mm
        // Pair 1: NORM track#0 before HV track#1 at 0.60mm edge-to-edge (tests stored excess on HV)
        // Pair 2: HV track#2 before NORM track#3 at 0.60mm edge-to-edge (tests query expansion on HV)
        // Pair 3: HV track#4 and HV2 track#5 at 0.90mm edge-to-edge (tests HV-vs-HV)
        // Also NORM track#6 near HV pad P_HV (0.50mm gap) and HV track#7 near NORM pad P_NORM (0.50mm gap)
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: norm,
                    layer: LayerId::TOP,
                    start: Point::mm(3.0, 12.0),
                    end: Point::mm(9.0, 12.0),
                    width: w,
                },
                Track {
                    net: hv,
                    layer: LayerId::TOP,
                    start: Point::mm(3.0, 12.85), // gap = 0.85 - 0.25 = 0.60mm < 1.00mm
                    end: Point::mm(9.0, 12.85),
                    width: w,
                },
                Track {
                    net: hv,
                    layer: LayerId::TOP,
                    start: Point::mm(13.0, 12.0),
                    end: Point::mm(19.0, 12.0),
                    width: w,
                },
                Track {
                    net: norm,
                    layer: LayerId::TOP,
                    start: Point::mm(13.0, 12.85),
                    end: Point::mm(19.0, 12.85),
                    width: w,
                },
                Track {
                    net: hv,
                    layer: LayerId::TOP,
                    start: Point::mm(23.0, 12.0),
                    end: Point::mm(29.0, 12.0),
                    width: w,
                },
                Track {
                    net: hv2,
                    layer: LayerId::TOP,
                    start: Point::mm(23.0, 13.15), // gap = 1.15 - 0.25 = 0.90mm < 1.00mm
                    end: Point::mm(29.0, 13.15),
                    width: w,
                },
                Track {
                    net: norm,
                    layer: LayerId::TOP,
                    start: Point::mm(13.0, 6.125), // edge-to-edge to P_HV(15,5,r=0.5) = 1.125 - 0.5 - 0.125 = 0.50mm < 1.00mm
                    end: Point::mm(17.0, 6.125),
                    width: w,
                },
                Track {
                    net: hv,
                    layer: LayerId::TOP,
                    start: Point::mm(3.0, 6.125), // edge-to-edge to P_NORM(5,5,r=0.5) = 0.50mm < 1.00mm
                    end: Point::mm(7.0, 6.125),
                    width: w,
                },
                // Track-to-Via in both directions: NORM track near HV via#1, HV track near NORM via#2
                Track {
                    net: norm,
                    layer: LayerId::TOP,
                    start: Point::mm(31.0, 10.925), // dist to via#1(33,10,r=0.3)=0.925, gap=0.925-0.125-0.3=0.50mm < 1.00mm
                    end: Point::mm(33.2, 10.925),
                    width: w,
                },
                Track {
                    net: hv,
                    layer: LayerId::TOP,
                    start: Point::mm(34.0, 9.075), // dist to via#2(34.2,10,r=0.3)=0.925, gap=0.50mm < 1.00mm
                    end: Point::mm(36.0, 9.075),
                    width: w,
                },
            ],
            vias: vec![
                // NORM via near HV pad (0.50mm gap)
                Via {
                    net: norm,
                    position: Point::mm(15.0, 3.7), // dist=1.3mm, r_pad=0.5, r_via=0.3 -> gap=0.50mm < 1.00mm
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                // HV via before NORM via (tests query expansion on HV)
                Via {
                    net: hv,
                    position: Point::mm(33.0, 10.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                Via {
                    net: norm,
                    position: Point::mm(34.2, 10.0), // gap = 1.2 - 0.6 = 0.60mm < 1.00mm
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                // HV via near NORM pad (0.50mm gap)
                Via {
                    net: hv,
                    position: Point::mm(5.0, 3.7),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                // NORM via before HV via (tests stored excess on HV)
                Via {
                    net: norm,
                    position: Point::mm(33.0, 15.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                Via {
                    net: hv,
                    position: Point::mm(34.2, 15.0), // gap = 0.60mm < 1.00mm
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
            ],
            zones: vec![],
        };

        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert!(
            actual
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
                .count()
                >= 11,
            "expected all directional HV clearance violations across all pairs, got {:?}",
            actual.violations
        );
        assert_eq!(actual, expected);
    }

    #[test]
    fn oracle_parity_on_invalid_layers_excluded_from_pairwise_phases() {
        let mut b = Board::builder("invalid_layers", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // All-layer THT pad right on top of the invalid-layer tracks and vias
        b.add_tht_pad(
            "THT",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.5),
            Nm::from_mm(0.8),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(15.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                // Two crossing tracks on non-existent LayerId(99) directly over THT pad
                Track {
                    net: n1,
                    layer: LayerId(99),
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: board.rules.trace_width,
                },
                Track {
                    net: n2,
                    layer: LayerId(99),
                    start: Point::mm(10.0, 5.0),
                    end: Point::mm(10.0, 15.0),
                    width: board.rules.trace_width,
                },
                // Valid track on TOP
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 5.0),
                    end: Point::mm(15.0, 5.0),
                    width: board.rules.trace_width,
                },
            ],
            vias: vec![
                // Invalid-layer via sitting directly on top of THT pad and valid track
                Via {
                    net: n2,
                    position: Point::mm(10.0, 10.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId(99),
                },
                // Second invalid-layer via overlapping the first
                Via {
                    net: n1,
                    position: Point::mm(10.0, 10.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(99),
                    end_layer: LayerId(99),
                },
            ],
            zones: vec![],
        };

        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert_eq!(actual, expected);
        // Must report 4 InvalidLayer violations and 0 Clearance/DrillOverlap from those invalid items
        assert_eq!(
            actual
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::InvalidLayer { .. }))
                .count(),
            4
        );
        assert_eq!(
            actual
                .violations
                .iter()
                .filter(|v| matches!(
                    v.kind,
                    ViolationKind::Clearance { .. } | ViolationKind::DrillOverlap { .. }
                ))
                .count(),
            0,
            "invalid-layer tracks/vias must be excluded from pairwise DRC phases: {:?}",
            actual.violations
        );
    }

    #[test]
    fn oracle_parity_on_sparse_out_of_order_net_ids_and_unknown_net() {
        let mut board = Board::builder("sparse_nets", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).build();
        let mut net_zero = pcb_core::Net::new(NetId(0), "ZERO");
        net_zero.clearance = Some(Nm::from_um(600));
        let net_42 = pcb_core::Net::new(NetId(42), "FORTY_TWO");
        let mut net_7 = pcb_core::Net::new(NetId(7), "SEVEN");
        net_7.trace_width = Some(Nm::from_um(350));
        board.nets = vec![net_42, net_zero, net_7];

        board.pads = vec![
            pcb_core::Pad {
                id: pcb_core::PadId(1),
                name: "Z1".into(),
                position: Point::mm(4.0, 10.0),
                shape: pcb_core::PadShape::Circle {
                    diameter: Nm::from_mm(1.0),
                },
                rotation_mdeg: 0,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(NetId(0)),
                drill: None,
            },
            pcb_core::Pad {
                id: pcb_core::PadId(2),
                name: "Z2".into(),
                position: Point::mm(20.0, 10.0),
                shape: pcb_core::PadShape::Circle {
                    diameter: Nm::from_mm(1.0),
                },
                rotation_mdeg: 0,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(NetId(0)),
                drill: None,
            },
            pcb_core::Pad {
                id: pcb_core::PadId(3),
                name: "S1".into(),
                position: Point::mm(10.0, 4.0),
                shape: pcb_core::PadShape::Rect {
                    width: Nm::from_mm(1.2),
                    height: Nm::from_mm(0.8),
                },
                rotation_mdeg: 45_000,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(NetId(7)),
                drill: None,
            },
            pcb_core::Pad {
                id: pcb_core::PadId(4),
                name: "S2".into(),
                position: Point::mm(10.0, 16.0),
                shape: pcb_core::PadShape::Rect {
                    width: Nm::from_mm(1.2),
                    height: Nm::from_mm(0.8),
                },
                rotation_mdeg: 45_000,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(NetId(7)),
                drill: None,
            },
        ];

        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: NetId(0),
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 10.0),
                    end: Point::mm(20.0, 10.0),
                    width: board.rules.trace_width,
                },
                // Under-width for NetId(7) (0.25mm < 0.35mm override) and crosses NetId(0)
                Track {
                    net: NetId(7),
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 4.0),
                    end: Point::mm(10.0, 16.0),
                    width: board.rules.trace_width,
                },
                // Unknown NetId(999) falls back to global board rules
                Track {
                    net: NetId(999),
                    layer: LayerId::TOP,
                    start: Point::mm(15.0, 9.5),
                    end: Point::mm(18.0, 9.5),
                    width: board.rules.trace_width,
                },
            ],
            vias: vec![],
            zones: vec![],
        };

        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert_eq!(actual, expected);
        assert!(
            actual
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::TrackWidthTooSmall { .. }))
        );
        assert!(
            actual
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
        );
    }

    #[test]
    fn oracle_parity_on_64_plus_vertex_keyhole_seam_zone_connectivity() {
        use std::f64::consts::TAU;

        let make_ring = |center: Point, r_mm: f64, n: usize| -> Vec<Point> {
            let r_nm = r_mm * 1_000_000.0;
            (0..n)
                .map(|i| {
                    let theta = TAU * (i as f64) / (n as f64);
                    Point::nm(
                        center.x.0 + (r_nm * theta.cos()).round() as i64,
                        center.y.0 + (r_nm * theta.sin()).round() as i64,
                    )
                })
                .collect()
        };

        let outer = make_ring(Point::mm(50.0, 50.0), 40.0, 48);
        let mut inner = make_ring(Point::mm(50.0, 50.0), 15.0, 32);
        inner.reverse();
        let mut verts = Vec::with_capacity(outer.len() + inner.len() + 2);
        verts.extend_from_slice(&outer);
        verts.push(outer[0]);
        verts.extend_from_slice(&inner);
        verts.push(inner[0]);
        let keyhole_poly = Polygon::new(verts);
        assert!(keyhole_poly.vertices.len() >= 64);

        let mut b = Board::builder("keyhole_zone", Rect::from_mm(0.0, 0.0, 100.0, 100.0));
        let gnd = b.add_net("GND");
        // Pad inside copper to the left of the hole (+X ray crosses hole & keyhole seam)
        b.add_smd_circle_pad(
            "G_LEFT",
            Point::mm(20.0, 50.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        // Pad directly ON the keyhole seam (y=50, x=75) -> solid copper!
        b.add_smd_circle_pad(
            "G_SEAM",
            Point::mm(75.0, 50.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        // Pad inside the void (disconnected from the pour)
        b.add_smd_circle_pad(
            "G_VOID",
            Point::mm(50.0, 50.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        // Pad outside the pour, connected via a thermal spoke track touching the outer rim
        b.add_smd_circle_pad(
            "G_OUT",
            Point::mm(50.0, 95.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        // Pad outside the pour whose copper rim touches outer[0] = (90, 50) (exercises pad query_edges_while)
        b.add_smd_circle_pad(
            "G_RIM_PAD",
            Point::mm(90.5, 50.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        // Pad on TOP connected to pour via an edge-touching via at (10 - 0.3, 50) (exercises via query_edges_while)
        b.add_smd_circle_pad(
            "G_VIA_RIM",
            Point::mm(5.0, 50.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    start: Point::mm(50.0, 95.0),
                    end: Point::mm(50.0, 90.0), // touches outer circle rim at (50, 90)
                    width: board.rules.trace_width,
                },
                Track {
                    net: gnd,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 50.0),
                    end: Point::mm(9.7, 50.0),
                    width: board.rules.trace_width,
                },
            ],
            vias: vec![
                Via {
                    net: gnd,
                    position: Point::mm(50.0, 20.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
                // Via center strictly outside pour at x=9.7mm, copper radius 0.3mm touches outer rim at (10, 50)
                Via {
                    net: gnd,
                    position: Point::mm(9.7, 50.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
            ],
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                clearance: None,
                polygons: vec![
                    keyhole_poly,
                    // Small < 64-vertex island exercising linear fallback alongside >= 64 BVH
                    Polygon::from_rect(Rect::from_mm(1.0, 1.0, 4.0, 4.0)),
                ],
            }],
        };

        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert_eq!(actual, expected);
        // G_LEFT, G_SEAM, G_OUT, G_RIM_PAD, and G_VIA_RIM share the pour -> 1 component; G_VOID is separate -> 1 missing link!
        assert_eq!(actual.ratsnest.len(), 1);
    }

    #[test]
    fn oracle_parity_on_rotated_pads_and_multilayer_tht_npth() {
        let mut b = Board::builder("rot_tht", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // Rotated pads on TOP
        b.add_pad(
            "R1",
            Point::mm(6.0, 10.0),
            pcb_core::PadShape::Rect {
                width: Nm::from_mm(2.4),
                height: Nm::from_mm(0.8),
            },
            30_000,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            None,
        );
        b.add_pad(
            "R2",
            Point::mm(10.0, 10.0),
            pcb_core::PadShape::Oval {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(0.8),
            },
            135_000,
            LayerSet::Single(LayerId(0)),
            Some(n2),
            None,
        );
        // Partial-layer THT pad (copper only on L0, drill=1.8mm)
        b.add_pad(
            "THT_PARTIAL",
            Point::mm(18.0, 10.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(0.4),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            Some(Nm::from_mm(1.8)),
        );
        // Unconnected NPTH
        b.add_pad(
            "NPTH",
            Point::mm(24.0, 10.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Some(vec![]),
            None,
            Some(Nm::from_mm(1.2)),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(6.0, 10.0),
                end: Point::mm(18.0, 10.0),
                width: board.rules.trace_width,
            }],
            vias: vec![
                // Blind via on L2..=L3 piercing partial-layer THT drill barrel
                Via {
                    net: n1,
                    position: Point::mm(18.8, 10.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(2),
                    end_layer: LayerId(3),
                },
                // Via piercing NPTH drill barrel
                Via {
                    net: n2,
                    position: Point::mm(24.4, 10.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(0),
                    end_layer: LayerId(3),
                },
            ],
            zones: vec![],
        };

        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert_eq!(actual, expected);
        assert_eq!(
            actual
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
                .count(),
            2
        );
    }

    #[test]
    fn through_via_only_and_degenerate_via_rules_with_oracle_parity() {
        let make_4l_board = |allow_blind_buried_vias: bool| {
            let mut b =
                Board::builder("via_span_rules", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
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
            let mut board = b.build();
            board.rules.allow_blind_buried_vias = allow_blind_buried_vias;
            (board, n1)
        };

        let make_sol = |board: &Board, n1: NetId, vias: Vec<Via>| RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias,
            zones: vec![],
        };

        let make_via = |board: &Board, n1: NetId, x: f64, s: u8, e: u8, diam: Nm| Via {
            net: n1,
            position: Point::mm(x, 5.0),
            diameter: diam,
            drill: board.rules.via_drill,
            start_layer: LayerId(s),
            end_layer: LayerId(e),
        };

        // 1. Through (L0..=L3) and reversed through (L3..=L0) are clean under both false and true.
        for allow in [false, true] {
            let (board, n1) = make_4l_board(allow);
            let sol = make_sol(
                &board,
                n1,
                vec![
                    make_via(&board, n1, 7.0, 0, 3, board.rules.via_diameter),
                    make_via(&board, n1, 13.0, 3, 0, board.rules.via_diameter),
                ],
            );
            let actual = check_drc(&board, &sol);
            let expected = brute_force_check_drc(&board, &sol);
            assert_eq!(actual, expected);
            assert!(
                actual.is_clean(),
                "through vias must be clean when allow_blind_buried_vias={allow}: {:?}",
                actual.violations
            );
        }

        // 2. Blind (L0..=L1, L2..=L3, reversed L1..=L0) and buried (L1..=L2) vias:
        //    flagged when allow_blind_buried_vias=false, clean when true.
        for (label, s, e) in [
            ("top_blind", 0u8, 1u8),
            ("rev_top_blind", 1, 0),
            ("buried", 1, 2),
            ("bot_blind", 2, 3),
        ] {
            let (board_disallowed, n1) = make_4l_board(false);
            let sol_dis = make_sol(
                &board_disallowed,
                n1,
                vec![make_via(
                    &board_disallowed,
                    n1,
                    10.0,
                    s,
                    e,
                    board_disallowed.rules.via_diameter,
                )],
            );
            let actual_dis = check_drc(&board_disallowed, &sol_dis);
            assert_eq!(
                actual_dis,
                brute_force_check_drc(&board_disallowed, &sol_dis)
            );
            assert_eq!(
                actual_dis.violations.len(),
                1,
                "{label} should produce exactly 1 ViaGeometry violation: {:?}",
                actual_dis.violations
            );
            assert!(
                matches!(
                    &actual_dis.violations[0].kind,
                    ViolationKind::ViaGeometry { reason, .. }
                        if reason.contains("blind/buried") && reason.contains("L0..=L3")
                ),
                "unexpected violation for {label}: {:?}",
                actual_dis.violations[0]
            );

            let (board_allowed, n1_a) = make_4l_board(true);
            let sol_ok = make_sol(
                &board_allowed,
                n1_a,
                vec![make_via(
                    &board_allowed,
                    n1_a,
                    10.0,
                    s,
                    e,
                    board_allowed.rules.via_diameter,
                )],
            );
            let actual_ok = check_drc(&board_allowed, &sol_ok);
            assert_eq!(actual_ok, brute_force_check_drc(&board_allowed, &sol_ok));
            assert!(
                actual_ok.is_clean(),
                "{label} should be clean when allow_blind_buried_vias=true: {:?}",
                actual_ok.violations
            );
        }

        // 3. Degenerate same-layer via (L1..=L1) on a 4-layer board:
        //    flagged unconditionally under BOTH false and true, with NO double-reporting.
        for allow in [false, true] {
            let (board, n1) = make_4l_board(allow);
            let sol = make_sol(
                &board,
                n1,
                vec![make_via(&board, n1, 10.0, 1, 1, board.rules.via_diameter)],
            );
            let actual = check_drc(&board, &sol);
            assert_eq!(actual, brute_force_check_drc(&board, &sol));
            assert_eq!(
                actual.violations.len(),
                1,
                "degenerate same-layer via must report exactly 1 violation (allow={allow}): {:?}",
                actual.violations
            );
            assert!(matches!(
                &actual.violations[0].kind,
                ViolationKind::ViaGeometry { reason, .. } if reason.contains("degenerate same-layer")
            ));
        }

        // 4. Independent reporting alongside undersized via diameter (neither masks the other).
        let (board_dis, n1) = make_4l_board(false);
        let undersized_diam = Nm::from_um(450); // < default 600um
        let sol_both = make_sol(
            &board_dis,
            n1,
            vec![
                make_via(&board_dis, n1, 7.0, 0, 1, undersized_diam),
                make_via(&board_dis, n1, 13.0, 1, 1, undersized_diam),
            ],
        );
        let rep_both = check_drc(&board_dis, &sol_both);
        assert_eq!(rep_both, brute_force_check_drc(&board_dis, &sol_both));
        let via0_geom = rep_both
            .violations
            .iter()
            .filter(|v| matches!(&v.kind, ViolationKind::ViaGeometry { item, .. } if item.starts_with("via#0")))
            .count();
        let via1_geom = rep_both
            .violations
            .iter()
            .filter(|v| matches!(&v.kind, ViolationKind::ViaGeometry { item, .. } if item.starts_with("via#1")))
            .count();
        assert_eq!(
            via0_geom, 2,
            "undersized blind via must emit both diameter and span ViaGeometry: {:?}",
            rep_both.violations
        );
        assert_eq!(
            via1_geom, 2,
            "undersized degenerate via must emit both diameter and degenerate ViaGeometry: {:?}",
            rep_both.violations
        );

        // 5. 1-layer board: top == bottom == L0 satisfies is_through and is NOT degenerate.
        let mut b1 = Board::builder("one_layer", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(1);
        let n1l = b1.add_net("N1");
        b1.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1l),
        );
        b1.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1l),
        );
        let board1 = b1.build();
        let sol1 = make_sol(
            &board1,
            n1l,
            vec![make_via(
                &board1,
                n1l,
                10.0,
                0,
                0,
                board1.rules.via_diameter,
            )],
        );
        let rep1 = check_drc(&board1, &sol1);
        assert_eq!(rep1, brute_force_check_drc(&board1, &sol1));
        assert!(
            rep1.is_clean(),
            "1-layer board L0..=L0 via should be clean: {:?}",
            rep1.violations
        );

        // 6. 2-layer board boundary: L0..=L1 / L1..=L0 clean; L0..=L0 degenerate under both false and true.
        for allow in [false, true] {
            let mut b2 = Board::builder("two_layer", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(2);
            let n2l = b2.add_net("N1");
            b2.add_smd_circle_pad(
                "P1",
                Point::mm(2.0, 5.0),
                Nm::from_mm(1.0),
                LayerId(0),
                Some(n2l),
            );
            b2.add_smd_circle_pad(
                "P2",
                Point::mm(18.0, 5.0),
                Nm::from_mm(1.0),
                LayerId(0),
                Some(n2l),
            );
            let mut board2 = b2.build();
            board2.rules.allow_blind_buried_vias = allow;
            let sol2_ok = make_sol(
                &board2,
                n2l,
                vec![
                    make_via(&board2, n2l, 7.0, 0, 1, board2.rules.via_diameter),
                    make_via(&board2, n2l, 13.0, 1, 0, board2.rules.via_diameter),
                ],
            );
            let rep2_ok = check_drc(&board2, &sol2_ok);
            assert_eq!(rep2_ok, brute_force_check_drc(&board2, &sol2_ok));
            assert!(rep2_ok.is_clean(), "unexpected: {:?}", rep2_ok.violations);

            let sol2_deg = make_sol(
                &board2,
                n2l,
                vec![make_via(
                    &board2,
                    n2l,
                    10.0,
                    0,
                    0,
                    board2.rules.via_diameter,
                )],
            );
            let rep2_deg = check_drc(&board2, &sol2_deg);
            assert_eq!(rep2_deg, brute_force_check_drc(&board2, &sol2_deg));
            assert_eq!(
                rep2_deg.violations.len(),
                1,
                "2-layer degenerate via must emit exactly 1 violation (allow={allow}): {:?}",
                rep2_deg.violations
            );
            assert!(matches!(
                &rep2_deg.violations[0].kind,
                ViolationKind::ViaGeometry { reason, .. } if reason.contains("degenerate same-layer")
            ));
        }
    }

    #[test]
    fn filled_zone_drc_and_oracle_parity_across_all_categories() {
        use std::f64::consts::TAU;

        let make_circle = |cx: f64, cy: f64, r_mm: f64, sides: usize| -> Polygon {
            let r_nm = r_mm * 1_000_000.0;
            let cx_nm = (cx * 1_000_000.0).round() as i64;
            let cy_nm = (cy * 1_000_000.0).round() as i64;
            Polygon::new(
                (0..sides)
                    .map(|i| {
                        let theta = TAU * (i as f64) / (sides as f64);
                        Point::nm(
                            cx_nm + (r_nm * theta.cos()).round() as i64,
                            cy_nm + (r_nm * theta.sin()).round() as i64,
                        )
                    })
                    .collect(),
            )
        };

        let mut b = Board::builder("zone_drc_full", Rect::from_mm(0.0, 0.0, 60.0, 40.0)).layers(2);
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let sig = b.add_net("SIG");

        // Board cutout at [42, 46] x [28, 32]
        b.add_cutout(Polygon::from_rect(Rect::from_mm(42.0, 28.0, 46.0, 32.0)));

        // Rectangular keepout at [14, 18] x [14, 18] on BOTTOM (flush cutout should pass; penetrating should fail)
        b.add_keepout(
            "KO_RECT",
            Rect::from_mm(14.0, 14.0, 18.0, 18.0),
            LayerSet::Single(LayerId::BOTTOM),
        );
        // Circular keepout centered at (30, 16), r = 2 mm on BOTTOM
        let circ_ko_poly = make_circle(30.0, 16.0, 2.0, 32);
        b.add_polygon_keepout(
            "KO_CIRC",
            circ_ko_poly.clone(),
            LayerSet::Single(LayerId::BOTTOM),
        );

        // Foreign pad (SIG) near zone#0[0] on BOTTOM (clearance 0.25 mm < zone#0 override 0.50 mm)
        b.add_smd_circle_pad(
            "P_FOREIGN",
            Point::mm(5.0, 20.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(sig),
        );
        // Unconnected NPTH pad on all layers near zone#0[0]
        b.add_tht_pad(
            "MH1",
            Point::mm(5.0, 25.0),
            Nm::from_mm(1.0),
            Nm::from_mm(1.0),
            None,
        );

        let board = b.build();

        // Build >= 64-vertex Keyhole Seam pour on BOTTOM with a flush circular keepout cutout (+-1nm jitter)
        // around KO_CIRC (30, 16, r=2) and a flush rectangular cutout around KO_RECT [14,18]x[14,18] -> Wait:
        // let's make island 0 a >= 64-vertex keyhole pour around KO_CIRC (30,16) that is flush with KO_CIRC (+-1nm)
        // and clean on BoardEdge/Keepout, while island 1 penetrates KO_RECT by 15 nm and island 2 encloses the cutout!
        let mut inner_circ = circ_ko_poly.vertices.clone();
        inner_circ[1..].reverse();
        for (i, pt) in inner_circ.iter_mut().enumerate() {
            let j = if i % 2 == 0 { 1 } else { -1 };
            pt.x.0 += j;
            pt.y.0 -= j;
        }
        let outer_circ = make_circle(30.0, 16.0, 6.0, 48);
        let mut kh_verts = Vec::with_capacity(outer_circ.vertices.len() + inner_circ.len() + 2);
        kh_verts.extend_from_slice(&outer_circ.vertices);
        kh_verts.push(outer_circ.vertices[0]);
        kh_verts.extend_from_slice(&inner_circ);
        kh_verts.push(inner_circ[0]);
        let keyhole_flush_circ = Polygon::new(kh_verts);
        assert!(keyhole_flush_circ.vertices.len() >= 64);

        // Island penetrating KO_RECT by 15 nm on its left edge (x = 14.000015 mm)
        let pen_rect_island = Polygon::from_rect(Rect::new(
            Point::mm(8.0, 14.0),
            Point::nm(14_000_015, 18_000_000),
        ));
        // Island touching P_FOREIGN (at (5, 20), r=0.5 -> right edge 5.5) at x=5.8 -> 0.3 mm < zone clearance 0.5 mm!
        // Also 0.3 mm from MH1 (at (5, 25), r=0.5 -> right edge 5.5) at x=5.8 -> 0.3 mm < 0.5 mm!
        let clr_override_island = Polygon::from_rect(Rect::from_mm(5.8, 19.0, 9.0, 26.0));
        // Island enclosing the [42, 46] x [28, 32] cutout
        let enclosing_cutout_island = Polygon::from_rect(Rect::from_mm(40.0, 26.0, 48.0, 34.0));
        // Degenerate < 3-vertex polygon (must be skipped in geometric checks)
        let degen_poly = Polygon::new(vec![Point::mm(0.0, 0.0), Point::mm(1.0, 0.0)]);

        let sol = RoutingSolution {
            tracks: vec![
                // Foreign SIG track on BOTTOM at x=9.25 (width 0.25 -> left edge 9.125 -> 0.125mm from clr_override_island x=9.0 < 0.5mm)
                Track {
                    net: sig,
                    layer: LayerId::BOTTOM,
                    start: Point::mm(9.25, 20.0),
                    end: Point::mm(9.25, 24.0),
                    width: Nm::from_mm(0.25),
                },
            ],
            vias: vec![
                // Foreign SIG via at (9.4, 25.0), diam 0.6 -> left edge 9.1 -> 0.1mm from clr_override_island x=9.0 < 0.5mm
                Via {
                    net: sig,
                    position: Point::mm(9.4, 25.0),
                    diameter: Nm::from_mm(0.6),
                    drill: Nm::from_mm(0.3),
                    start_layer: LayerId::TOP,
                    end_layer: LayerId::BOTTOM,
                },
            ],
            zones: vec![
                // zone#0: GND on BOTTOM with 0.5 mm per-zone clearance override and multiple islands + degenerate polygon
                FilledZone {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    clearance: Some(Nm::from_mm(0.5)),
                    polygons: vec![
                        keyhole_flush_circ,
                        pen_rect_island,
                        clr_override_island,
                        enclosing_cutout_island,
                        degen_poly,
                    ],
                },
                // zone#1: VCC on BOTTOM with clearance=None, 0.35 mm away from zone#0[2] (x=5.8..9.0 -> x=5.0..5.45)
                // Violates zone#0's 0.5 mm override (0.35 mm < 0.5 mm), even though 0.35 mm > board 0.2 mm!
                FilledZone {
                    net: vcc,
                    layer: LayerId::BOTTOM,
                    clearance: None,
                    polygons: vec![Polygon::from_rect(Rect::from_mm(2.0, 21.5, 5.45, 23.5))],
                },
                // zone#2: invalid layer (must emit InvalidLayer "zone#2(N2)" and be excluded from geometric checks)
                FilledZone {
                    net: vcc,
                    layer: LayerId(99),
                    clearance: None,
                    polygons: vec![Polygon::from_rect(Rect::from_mm(0.0, 0.0, 60.0, 40.0))],
                },
            ],
        };

        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert_eq!(
            actual, expected,
            "indexed DRC must match brute-force oracle 1:1"
        );

        // Verify expected violation categories and labels:
        // 1. InvalidLayer on zone#2(N2) (and NO BoardEdge/Keepout/Clearance from zone#2)
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::InvalidLayer { layer, item }
                if *layer == LayerId(99) && item == "zone#2(N2)"
        )));
        assert!(!actual.violations.iter().any(|v| match &v.kind {
            ViolationKind::BoardEdge { item, .. } | ViolationKind::Keepout { item, .. } => {
                item.starts_with("zone#2")
            }
            ViolationKind::Clearance { item_a, item_b, .. } => {
                item_a.starts_with("zone#2") || item_b.starts_with("zone#2")
            }
            _ => false,
        }));

        // 2. Flush circular keepout on zone#0[0] must NOT trigger Keepout violation
        assert!(!actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Keepout { keepout, item, .. }
                if keepout == "KO_CIRC" && item == "zone#0[0](N1)"
        )));

        // 3. Penetrating rect keepout (15 nm > 10 nm) on zone#0[1] MUST trigger Keepout
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Keepout { keepout, item, .. }
                if keepout == "KO_RECT" && item == "zone#0[1](N1)"
        )));

        // 4. Enclosed cutout on zone#0[3] MUST trigger BoardEdge
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::BoardEdge { item, actual_nm, .. }
                if item == "zone#0[3](N1)" && *actual_nm == 0
        )));

        // 5. Per-zone clearance override (0.5 mm) catches Track, foreign Pad, NPTH Pad, Via, and foreign Zone!
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, required_nm, .. }
                if item_a == "zone#0[2](N1)" && item_b == "track#0(N3)" && *required_nm == 500_000
        )));
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, required_nm, .. }
                if item_a == "zone#0[2](N1)" && item_b == "pad(P_FOREIGN)" && *required_nm == 500_000
        )));
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, required_nm, .. }
                if item_a == "zone#0[2](N1)" && item_b == "pad(MH1)" && *required_nm == 500_000
        )));
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, required_nm, .. }
                if item_a == "zone#0[2](N1)" && item_b == "via#0(N3)" && *required_nm == 500_000
        )));
        assert!(actual.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, required_nm, .. }
                if item_a == "zone#0[2](N1)" && item_b == "zone#1[0](N2)" && *required_nm == 500_000
        )));
    }

    #[test]
    fn route_metrics_completion_ratio_handles_zero_partial_and_full() {
        let mut m = RouteMetrics::default();
        assert_eq!(m.completion_ratio(), 1.0);
        m.total_nets = 5;
        m.routed_nets = 2;
        assert!((m.completion_ratio() - 0.4).abs() < 1e-12);
        m.routed_nets = 5;
        assert_eq!(m.completion_ratio(), 1.0);
    }

    #[test]
    fn indexed_zone_helpers_catch_keepouts_board_edge_and_clearances() {
        // 72-vertex circular copper pour triggers IndexedPolygon BVH fast paths (>= 64 verts).
        let make_circle = |cx: f64, cy: f64, r: f64, n: usize| -> Polygon {
            let verts = (0..n)
                .map(|i| {
                    let a = 2.0 * std::f64::consts::PI * (i as f64) / (n as f64);
                    Point::mm(cx + r * a.cos(), cy + r * a.sin())
                })
                .collect();
            Polygon::new(verts)
        };

        let mut b = Board::builder("indexed_zone_drc", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
        let n1 = b.add_net("GND");
        let n2 = b.add_net("SIG");
        // Foreign pad near the edge of the circle pour at (20, 20), r=8 -> edge at x=28
        b.add_smd_circle_pad(
            "P_NEAR",
            Point::mm(28.5, 20.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n2),
        );
        // Rectangular keepout overlapping the pour
        b.add_keepout(
            "KO_RECT",
            Rect::from_mm(18.0, 18.0, 22.0, 22.0),
            LayerSet::All,
        );
        // Polygonal keepout (CCW triangle) overlapping the pour
        b.add_polygon_keepout(
            "KO_POLY",
            Polygon::new(vec![
                Point::mm(13.0, 19.0),
                Point::mm(16.0, 19.0),
                Point::mm(14.5, 22.0),
            ]),
            LayerSet::All,
        );
        let board = b.build();

        let big_circle = make_circle(20.0, 20.0, 8.0, 72);
        let edge_circle = make_circle(3.0, 20.0, 2.9, 72); // 0.1 mm from left board edge (< 0.3 mm rule)
        let foreign_circle = make_circle(20.0, 31.1, 3.0, 72); // 0.1 mm from big_circle at y=28.0..28.1

        let sol = RoutingSolution {
            tracks: vec![Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(20.0, 11.8), // 0.2 mm from big_circle bottom y=12.0, half-width 0.125 -> 0.075 mm gap
                end: Point::mm(25.0, 11.8),
                width: Nm::from_mm(0.25),
            }],
            vias: vec![Via {
                net: n2,
                position: Point::mm(11.6, 20.0), // 0.4 mm from x=12.0, radius 0.3 -> 0.1 mm gap
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            }],
            zones: vec![
                FilledZone {
                    net: n1,
                    layer: LayerId::TOP,
                    clearance: None,
                    polygons: vec![big_circle, edge_circle],
                },
                FilledZone {
                    net: n2,
                    layer: LayerId::TOP,
                    clearance: None,
                    polygons: vec![foreign_circle],
                },
            ],
        };

        let report = check_drc(&board, &sol);
        assert!(report.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Keepout { keepout, .. } if keepout == "KO_RECT"
        )));
        assert!(report.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Keepout { keepout, .. } if keepout == "KO_POLY"
        )));
        assert!(
            report
                .violations
                .iter()
                .any(|v| matches!(&v.kind, ViolationKind::BoardEdge { .. }))
        );
        assert!(report.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, .. }
                if item_a.starts_with("zone#0") && item_b.contains("track#0")
        )));
        assert!(report.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, .. }
                if item_a.starts_with("zone#0") && item_b.contains("P_NEAR")
        )));
        assert!(report.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, .. }
                if item_a.starts_with("zone#0") && item_b.contains("via#0")
        )));
        assert!(report.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_a, item_b, .. }
                if item_a.starts_with("zone#0") && item_b.starts_with("zone#1")
        )));
    }
}
