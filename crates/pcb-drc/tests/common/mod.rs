//! Shared unindexed brute-force DRC and connectivity oracles used by `pcb-drc` integration
//! and property-based tests.

use pcb_core::connectivity::CONTACT_EPS_NM;
use pcb_core::distance::{
    pad_to_polygon_closest_nm, point_to_board_margin_closest_nm, point_to_keepout_closest_nm,
    point_to_pad_closest_nm, point_to_pad_distance_nm, point_to_polygon_closest_nm,
    point_to_segment_closest_nm, point_to_segment_distance_nm, polygon_overlaps_keepout_nm,
    polygon_to_board_margin_closest_nm, polygon_to_polygon_closest_nm,
    segment_to_board_margin_closest_nm, segment_to_keepout_closest_nm, segment_to_pad_closest_nm,
    segment_to_polygon_closest_nm, segment_to_segment_closest_nm,
};
use pcb_core::{
    Board, FilledPolygon, LayerId, NetId, Nm, Point, Polygon, RoutingSolution, Track, Via,
    ViaInPadPolicy, ViaKind,
};
use pcb_drc::connectivity::NetConnectivity;
use pcb_drc::{
    DrcReport, DrcViolation, RouteMetrics, Severity, ViaInPadReason, ViolationKind,
    classify_stitching_vias,
};

const CLEARANCE_EPS_NM: f64 = 1.0;
const ZONE_KEEPOUT_EPS_NM: f64 = 10.0;

/// Independent unindexed brute-force connectivity oracle (no `NetIndex`,
/// no `AabbTree`, no `IndexedPolygon`).
pub fn brute_force_check_connectivity(
    board: &Board,
    solution: &RoutingSolution,
) -> (Vec<NetConnectivity>, Vec<DrcViolation>) {
    use pcb_core::distance::{
        pad_to_pad_distance_nm, point_to_pad_distance_nm, point_to_polygon_distance_nm,
        point_to_segment_distance_nm, polygon_to_polygon_distance_nm, segment_to_pad_distance_nm,
        segment_to_polygon_distance_nm, segment_to_segment_distance_nm,
    };

    const CONTACT_EPS_NM: f64 = 10.0;
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut results = Vec::new();
    let mut dead_violations: Vec<(usize, usize, DrcViolation)> = Vec::new();

    for net in &board.nets {
        let pads: Vec<&pcb_core::Pad> = board.pads_on_net(net.id).collect();
        let mut zone_polys: Vec<(
            usize,
            usize,
            LayerId,
            pcb_core::FilledZoneKind,
            &FilledPolygon,
        )> = Vec::new();
        for (zi, fz) in solution.zones.iter().enumerate() {
            if fz.net == net.id && layer_ids.contains(&fz.layer) {
                for (pi, poly) in fz.polygons.iter().enumerate() {
                    if poly.is_valid() {
                        zone_polys.push((zi, pi, fz.layer, fz.kind, poly));
                    }
                }
            }
        }
        let has_pour = zone_polys
            .iter()
            .any(|z| z.3 == pcb_core::FilledZoneKind::Pour);
        if pads.len() < 2 && !(pads.len() == 1 && has_pour) {
            continue;
        }
        let tracks: Vec<&Track> = solution.tracks.iter().filter(|t| t.net == net.id).collect();
        let vias: Vec<&Via> = solution.vias.iter().filter(|v| v.net == net.id).collect();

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
            for (zi, &(_, _, zlayer, _, zpoly)) in zone_polys.iter().enumerate() {
                let touches = if pad.layers.contains(zlayer) {
                    zpoly.outer.contains_point(pad.copper_center())
                        || zpoly
                            .outer
                            .edges()
                            .any(|e| segment_to_pad_distance_nm(e, pad) <= CONTACT_EPS_NM)
                } else if pad.drill.is_some() {
                    zpoly.outer.contains_point(pad.position)
                        || zpoly.outer.edges().any(|e| {
                            pcb_core::distance::segment_to_pad_drill_distance_nm(e, pad)
                                .is_some_and(|d| d <= CONTACT_EPS_NM)
                        })
                } else {
                    false
                };
                if touches {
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
            for (zi, &(_, _, zlayer, _, zpoly)) in zone_polys.iter().enumerate() {
                if ta.layer == zlayer
                    && segment_to_polygon_distance_nm(ta.segment(), &zpoly.outer)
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
            for (zi, &(_, _, zlayer, _, zpoly)) in zone_polys.iter().enumerate() {
                if va.spans_layer(zlayer)
                    && point_to_polygon_distance_nm(va.position, &zpoly.outer)
                        <= va.diameter.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, v_off + i, z_off + zi);
                }
            }
        }

        for (zi, &(_, _, layer_a, _, poly_a)) in zone_polys.iter().enumerate() {
            for (zj, &(_, _, layer_b, _, poly_b)) in zone_polys.iter().enumerate().skip(zi + 1) {
                if layer_a == layer_b
                    && polygon_to_polygon_distance_nm(&poly_a.outer, &poly_b.outer)
                        <= CONTACT_EPS_NM
                {
                    union(&mut parent, z_off + zi, z_off + zj);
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

        for (zi, &(zone_idx, poly_idx, zlayer, zkind, zpoly)) in zone_polys.iter().enumerate() {
            if zkind != pcb_core::FilledZoneKind::Pour {
                continue;
            }
            let root = find(&mut parent, z_off + zi);
            if !comp_roots.contains(&root) {
                let area_nm2 = zpoly.area_nm2();
                let mut severity = Severity::Error;
                for zo in &board.zones {
                    if zo.layer == zlayer
                        && zo.net == net.id
                        && polygon_to_polygon_distance_nm(&zpoly.outer, &zo.outline)
                            <= CONTACT_EPS_NM
                    {
                        let permitted = match zo.island_removal {
                            pcb_core::IslandRemoval::Always => false,
                            pcb_core::IslandRemoval::Never => true,
                            pcb_core::IslandRemoval::MinArea(min) => area_nm2 >= min,
                        };
                        if permitted {
                            severity = Severity::Warning;
                            break;
                        }
                    }
                }
                let bbox = zpoly.bbox().unwrap_or_default();
                let center = bbox.center();
                let location = if zpoly.contains_point(center) {
                    center
                } else {
                    zpoly.outer.vertices.first().copied().unwrap_or(center)
                };
                let label = format!("zone#{zone_idx}[{poly_idx}]({})", net.id);
                let area_mm2 = area_nm2 as f64 / 1e12;
                dead_violations.push((
                    zone_idx,
                    poly_idx,
                    DrcViolation {
                        severity,
                        kind: ViolationKind::DeadCopperIsland {
                            net: net.id,
                            layer: zlayer,
                            item: label.clone(),
                            area_nm2,
                        },
                        location,
                        message: format!(
                            "{label} on {zlayer} is dead copper ({area_mm2:.3} mm^2, no path to any same-net pad)"
                        ),
                    },
                ));
            }
        }

        if pads.len() < 2 {
            continue;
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

        results.push(NetConnectivity {
            net: net.id,
            net_name: net.name.clone(),
            total_pads: pads.len(),
            component_count: comp_count,
            missing_links,
        });
    }
    dead_violations.sort_unstable_by_key(|(zi, pi, _)| (*zi, *pi));
    (
        results,
        dead_violations.into_iter().map(|(_, _, v)| v).collect(),
    )
}

/// Independent unindexed brute-force DRC oracle (no `NetIndex`, no `AabbTree`,
/// no `IndexedPolygon`), excluding invalid-layer tracks/vias from phases 3–6.
pub fn brute_force_check_drc(board: &Board, solution: &RoutingSolution) -> DrcReport {
    let mut violations = Vec::new();
    let valid_layers: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut track_valid = vec![false; solution.tracks.len()];
    let mut via_valid = vec![false; solution.vias.len()];

    // 1. Tracks
    for (ti, track) in solution.tracks.iter().enumerate() {
        let label = format!("track#{ti}({})", track.net);
        if !valid_layers.contains(&track.layer) {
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
        track_valid[ti] = true;

        let min_width = board.effective_min_trace_width(track.net);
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

        let margin = segment_to_board_margin_closest_nm(track.segment(), board);
        let copper_margin = margin.margin_nm - track.width.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            violations.push(DrcViolation {
                severity: Severity::Error,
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
            if !ko.restrictions.tracks || !ko.layers.contains(track.layer) {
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
    }

    // 2. Vias
    let top_layer = board.top_layer();
    let bottom_layer = board.bottom_layer();

    for (vi, via) in solution.vias.iter().enumerate() {
        let label = format!("via#{vi}({})", via.net);
        let start_invalid = !valid_layers.contains(&via.start_layer);
        let end_invalid = !valid_layers.contains(&via.end_layer);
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

        let (min_via_diam, min_via_drill) = match via.kind {
            ViaKind::Standard => (
                board.rules.effective_min_via_diameter(),
                board.rules.effective_min_via_drill(),
            ),
            ViaKind::Micro => (
                board.rules.effective_min_microvia_diameter(),
                board.rules.effective_min_microvia_drill(),
            ),
        };
        let min_annular = board.rules.effective_min_via_annular_ring().0;
        let actual_annular = (via.diameter.0 - via.drill.0) / 2;
        if via.diameter < min_via_diam
            || via.drill < min_via_drill
            || via.drill >= via.diameter
            || actual_annular < min_annular
        {
            let kind_prefix = match via.kind {
                ViaKind::Standard => "",
                ViaKind::Micro => "microvia ",
            };
            let reason = format!(
                "{kind_prefix}diameter {} / drill {} violates rules (min diam {}, min drill {}, min annular {:.3}mm)",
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
            let mut push_span_reason = |reason: String| {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::ViaGeometry {
                        item: label.clone(),
                        reason: reason.clone(),
                    },
                    location: via.position,
                    message: format!("{label}: {reason}"),
                });
            };
            match via.kind {
                ViaKind::Standard => {
                    if board.layers.len() >= 2 && via.start_layer == via.end_layer {
                        push_span_reason(format!(
                            "degenerate same-layer via span {lo}..={hi} on {}-layer board",
                            board.layers.len()
                        ));
                    } else if !board.rules.allow_blind_buried_vias && !via.is_through(top, bottom) {
                        push_span_reason(format!(
                            "blind/buried via span {lo}..={hi} requires through-via span {top}..={bottom} (allow_blind_buried_vias=false)"
                        ));
                    }
                }
                ViaKind::Micro => {
                    if !board.rules.allow_microvias {
                        push_span_reason(format!(
                            "microvia span {lo}..={hi} is disallowed (allow_microvias=false)"
                        ));
                    }
                    let start_slot = valid_layers
                        .iter()
                        .position(|&l| l == via.start_layer)
                        .unwrap();
                    let end_slot = valid_layers
                        .iter()
                        .position(|&l| l == via.end_layer)
                        .unwrap();
                    if start_slot.abs_diff(end_slot) != 1 {
                        push_span_reason(format!(
                            "microvia span {lo}..={hi} must connect two adjacent copper layers"
                        ));
                    }
                }
            }
        }

        let margin = point_to_board_margin_closest_nm(via.position, board);
        let copper_margin = margin.margin_nm - via.diameter.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            violations.push(DrcViolation {
                severity: Severity::Error,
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
                });
            }
        }
    }

    // 4. Track-to-Pad
    let min_hole_clr = board.rules.effective_min_hole_clearance();
    let min_hole_clr_f64 = min_hole_clr.0 as f64;
    let min_hole_to_hole = board.rules.effective_min_hole_to_hole();
    let min_hole_to_hole_f64 = min_hole_to_hole.0 as f64;
    let is_barrel_only = |pad: &pcb_core::Pad, layer: LayerId| -> bool {
        let Some(drill) = pad.drill else {
            return false;
        };
        if !pad.layers.contains(layer) {
            return true;
        }
        if pad.copper_offset != Point::ORIGIN {
            return false;
        }
        match (drill, &pad.shape) {
            (pcb_core::DrillShape::Circle(d), pcb_core::PadShape::Circle { diameter }) => {
                *diameter <= d
            }
            (
                pcb_core::DrillShape::Oval {
                    width: dw,
                    height: dh,
                },
                pcb_core::PadShape::Oval {
                    width: sw,
                    height: sh,
                },
            ) => *sw <= dw && *sh <= dh,
            _ => false,
        }
    };

    for (ti, track) in solution.tracks.iter().enumerate() {
        if !track_valid[ti] {
            continue;
        }
        let half_w = track.width.half_f64();
        for pad in &board.pads {
            if pad.net == Some(track.net) {
                continue;
            }
            let copper_req = board.effective_pad_clearance(pad, Some(track.net)).0 as f64;
            if is_barrel_only(pad, track.layer) {
                let Some(drill) = pad.drill else {
                    continue;
                };
                let (actual, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let cp_drill = point_to_segment_closest_nm(pad.position, track.segment());
                        (
                            cp_drill.distance_nm - half_w - d.half_f64(),
                            cp_drill.midpoint(),
                        )
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let Some(cp_drill) = pcb_core::distance::segment_to_pad_drill_closest_nm(
                            track.segment(),
                            pad,
                        ) else {
                            continue;
                        };
                        (cp_drill.distance_nm - half_w, cp_drill.midpoint())
                    }
                };
                let combined_req = copper_req.max(min_hole_clr_f64);
                if actual + CLEARANCE_EPS_NM < combined_req {
                    if min_hole_clr_f64 > 0.0 && min_hole_clr_f64 >= copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: track.layer,
                                item_a: format!("track#{ti}({})", track.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "track#{ti}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                track.net,
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                track.layer
                            ),
                        });
                    } else {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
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
                                combined_req / 1e6,
                                track.layer
                            ),
                        });
                    }
                }
                continue;
            }
            if !pad.layers.contains(track.layer) {
                continue;
            }
            let cp = segment_to_pad_closest_nm(track.segment(), pad);
            let actual_cu = cp.distance_nm - half_w;
            if actual_cu + CLEARANCE_EPS_NM < copper_req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual_cu.round() as i64,
                        required_nm: copper_req.round() as i64,
                        layer: track.layer,
                        item_a: format!("track#{ti}({})", track.net),
                        item_b: format!("pad({})", pad.name),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "track#{ti}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                        track.net,
                        pad.name,
                        actual_cu / 1e6,
                        copper_req / 1e6,
                        track.layer
                    ),
                });
            }
            if min_hole_clr_f64 > 0.0
                && let Some(drill) = pad.drill
            {
                let (actual_hole, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let cp_drill = point_to_segment_closest_nm(pad.position, track.segment());
                        (
                            cp_drill.distance_nm - half_w - d.half_f64(),
                            cp_drill.midpoint(),
                        )
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let Some(cp_drill) = pcb_core::distance::segment_to_pad_drill_closest_nm(
                            track.segment(),
                            pad,
                        ) else {
                            continue;
                        };
                        (cp_drill.distance_nm - half_w, cp_drill.midpoint())
                    }
                };
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "track#{ti}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            pad.name,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            track.layer
                        ),
                    });
                }
            }
        }
    }

    // 4b. Track-to-CopperGraphic (netless foreign copper, same layer)
    if !board.copper_graphics.is_empty() {
        for (ti, track) in solution.tracks.iter().enumerate() {
            if !track_valid[ti] {
                continue;
            }
            let req_nm = board.effective_clearance(Some(track.net), None);
            let req = req_nm.0 as f64;
            let half_w = track.width.half_f64();
            for (cgi, cg) in board.copper_graphics.iter().enumerate() {
                if cg.layer != track.layer {
                    continue;
                }
                let (actual, loc) = match &cg.shape {
                    pcb_core::CopperGraphicShape::Segment { start, end, width } => {
                        let cp = segment_to_segment_closest_nm(
                            track.segment(),
                            pcb_core::Segment::new(*start, *end),
                        );
                        (cp.distance_nm - half_w - width.half_f64(), cp.midpoint())
                    }
                    pcb_core::CopperGraphicShape::Polygon(poly) => {
                        let cp = segment_to_polygon_closest_nm(track.segment(), poly);
                        (cp.distance_nm - half_w, cp.midpoint())
                    }
                };
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req_nm.0,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("copper_graphic#{cgi}"),
                        },
                        location: loc,
                        message: format!(
                            "track#{ti}({}) / copper_graphic#{cgi} clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            actual / 1e6,
                            req / 1e6,
                            track.layer
                        ),
                    });
                }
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
            let half_w = track.width.half_f64();
            let actual = cp.distance_nm - half_w - via.diameter.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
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
                });
            }
            if min_hole_clr_f64 > 0.0 {
                let actual_hole = cp.distance_nm - half_w - via.drill.half_f64();
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("via#{vi}({})", via.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "track#{ti}({}) / via#{vi}({}) hole clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            via.net,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            track.layer
                        ),
                    });
                }
            }
        }
    }

    // 6. Via-to-Pad & Via-to-Via
    for (vi, via) in solution.vias.iter().enumerate() {
        if !via_valid[vi] {
            continue;
        }
        for (pi, pad) in board.pads.iter().enumerate() {
            if let Some(pad_drill) = pad.drill {
                let (center_dist, min_drill_sep, barrel_sep, loc) = match pad_drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let cd = via.position.distance_nm(pad.position);
                        let mds = via.drill.half_f64() + d.half_f64();
                        (
                            cd,
                            mds,
                            cd - mds,
                            Point::nm(
                                via.position.x.0.midpoint(pad.position.x.0),
                                via.position.y.0.midpoint(pad.position.y.0),
                            ),
                        )
                    }
                    pcb_core::DrillShape::Oval { width, height } => {
                        let (sep, loc) = pcb_core::distance::via_drill_to_pad_drill_separation_nm(
                            via.position,
                            via.drill,
                            pad,
                        )
                        .unwrap();
                        let mds = via.drill.half_f64() + width.min(height).half_f64();
                        ((sep + mds).max(0.0), mds, sep, loc)
                    }
                };
                if barrel_sep + CLEARANCE_EPS_NM < 0.0 {
                    violations.push(DrcViolation {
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
                    });
                } else if min_hole_to_hole_f64 > 0.0
                    && barrel_sep + CLEARANCE_EPS_NM < min_hole_to_hole_f64
                {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleToHole {
                            actual_nm: barrel_sep.max(0.0).round() as i64,
                            required_nm: min_hole_to_hole.0,
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "via#{vi}({}) / pad {} hole-to-hole clearance {:.3}mm < {:.3}mm",
                            via.net,
                            pad.name,
                            barrel_sep.max(0.0) / 1e6,
                            min_hole_to_hole_f64 / 1e6
                        ),
                    });
                }
            }

            if pad.net == Some(via.net) {
                if pad.is_smd()
                    && let Some(&shared_layer) = valid_layers
                        .iter()
                        .find(|&&l| via.spans_layer(l) && pad.layers.contains(l))
                {
                    let cp = point_to_pad_closest_nm(via.position, pad);
                    if cp.distance_nm + CLEARANCE_EPS_NM < via.diameter.half_f64() {
                        let exposed = board.exposed_thermal_pad_flags();
                        let is_thermal = exposed[pi];
                        if !board.allows_via_in_pad(pad, is_thermal, Some(via)) {
                            violations.push(DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::ViaInPad {
                                    layer: shared_layer,
                                    pad: pad.name.clone(),
                                    via: format!("via#{vi}({})", via.net),
                                    reason: ViaInPadReason::PolicyDisallowed,
                                },
                                location: cp.midpoint(),
                                message: format!(
                                    "via#{vi}({}) overlaps same-net SMD pad {} on {} (disallowed by {:?})",
                                    via.net, pad.name, shared_layer, board.rules.via_in_pad
                                ),
                            });
                        } else if board.rules.via_in_pad == ViaInPadPolicy::AllowAll && !is_thermal
                        {
                            let prot = via.effective_protection(board.rules.via_protection);
                            let top = board.top_layer();
                            let bot = board.bottom_layer().filter(|&b| Some(b) != top);
                            let reaches_top = top.is_some_and(|l| via.spans_layer(l));
                            let reaches_bot = bot.is_some_and(|l| via.spans_layer(l));
                            let exposed_mask = (reaches_top
                                && top.is_some_and(|l| pad.layers.contains(l))
                                && pad.mask_layers.front)
                                || (reaches_bot
                                    && bot.is_some_and(|l| pad.layers.contains(l))
                                    && pad.mask_layers.back);
                            let untented = (reaches_top && !prot.tented_front)
                                || (reaches_bot && !prot.tented_back);
                            if !prot.is_filled_and_capped()
                                && (reaches_top || reaches_bot)
                                && (exposed_mask || untented)
                            {
                                violations.push(DrcViolation {
                                    severity: Severity::Warning,
                                    kind: ViolationKind::ViaInPad {
                                        layer: shared_layer,
                                        pad: pad.name.clone(),
                                        via: format!("via#{vi}({})", via.net),
                                        reason: ViaInPadReason::SolderWickingRisk,
                                    },
                                    location: cp.midpoint(),
                                    message: format!(
                                        "VP-001: via#{vi}({}) in SMD pad {} on {} risks solder wicking (not filled+capped and exposed on outer layer)",
                                        via.net, pad.name, shared_layer
                                    ),
                                });
                            }
                        }
                    }
                }
                continue;
            }
            let via_r = via.diameter.half_f64();
            let copper_req = board.effective_pad_clearance(pad, Some(via.net)).0 as f64;
            let shared_flashed_layer = valid_layers
                .iter()
                .copied()
                .find(|&l| via.spans_layer(l) && pad.layers.contains(l) && !is_barrel_only(pad, l));

            if let Some(shared_layer) = shared_flashed_layer {
                let cp = point_to_pad_closest_nm(via.position, pad);
                let actual_cu = cp.distance_nm - via_r;
                if actual_cu + CLEARANCE_EPS_NM < copper_req {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual_cu.round() as i64,
                            required_nm: copper_req.round() as i64,
                            layer: shared_layer,
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "via#{vi}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            pad.name,
                            actual_cu / 1e6,
                            copper_req / 1e6,
                            shared_layer
                        ),
                    });
                }
                if min_hole_clr_f64 > 0.0 {
                    let mut best_hole = cp.distance_nm - via.drill.half_f64();
                    let mut best_loc = cp.midpoint();
                    if let Some(pad_drill) = pad.drill {
                        let (sep_pad_drill, drill_loc) = match pad_drill {
                            pcb_core::DrillShape::Circle(d) => (
                                via.position.distance_nm(pad.position) - via_r - d.half_f64(),
                                Point::nm(
                                    via.position.x.0.midpoint(pad.position.x.0),
                                    via.position.y.0.midpoint(pad.position.y.0),
                                ),
                            ),
                            pcb_core::DrillShape::Oval { .. } => {
                                let dcp = pcb_core::distance::point_to_pad_drill_closest_nm(
                                    via.position,
                                    pad,
                                )
                                .unwrap();
                                (dcp.distance_nm - via_r, dcp.midpoint())
                            }
                        };
                        if sep_pad_drill < best_hole {
                            best_hole = sep_pad_drill;
                            best_loc = drill_loc;
                        }
                    }
                    if best_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: best_hole.round() as i64,
                                required_nm: min_hole_clr.0,
                                layer: shared_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: best_loc,
                            message: format!(
                                "via#{vi}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                pad.name,
                                best_hole / 1e6,
                                min_hole_clr_f64 / 1e6,
                                shared_layer
                            ),
                        });
                    }
                }
            } else if let Some(pad_drill) = pad.drill
                && let Some(report_layer) =
                    valid_layers.iter().copied().find(|&l| via.spans_layer(l))
            {
                let (actual, loc) = match pad_drill {
                    pcb_core::DrillShape::Circle(d) => (
                        via.position.distance_nm(pad.position) - via_r - d.half_f64(),
                        Point::nm(
                            via.position.x.0.midpoint(pad.position.x.0),
                            via.position.y.0.midpoint(pad.position.y.0),
                        ),
                    ),
                    pcb_core::DrillShape::Oval { .. } => {
                        let dcp =
                            pcb_core::distance::point_to_pad_drill_closest_nm(via.position, pad)
                                .unwrap();
                        (dcp.distance_nm - via_r, dcp.midpoint())
                    }
                };
                let combined_req = copper_req.max(min_hole_clr_f64);
                if actual + CLEARANCE_EPS_NM < combined_req {
                    if min_hole_clr_f64 > 0.0 && min_hole_clr_f64 >= copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: report_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                report_layer
                            ),
                        });
                    } else {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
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
                                combined_req / 1e6,
                                report_layer
                            ),
                        });
                    }
                }
            }
        }

        for (vj, other) in solution.vias.iter().enumerate().skip(vi + 1) {
            if !via_valid[vj] {
                continue;
            }
            if via.spans_overlap(other) {
                let center_dist = via.position.distance_nm(other.position);
                let min_drill_sep = via.drill.half_f64() + other.drill.half_f64();
                let loc = Point::nm(
                    via.position.x.0.midpoint(other.position.x.0),
                    via.position.y.0.midpoint(other.position.y.0),
                );
                if center_dist + CLEARANCE_EPS_NM < min_drill_sep {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::DrillOverlap {
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("via#{vj}({})", other.net),
                            actual_nm: center_dist.round() as i64,
                            required_nm: min_drill_sep.round() as i64,
                        },
                        location: loc,
                        message: format!(
                            "via#{vi}({}) / via#{vj}({}) drills overlap ({:.3}mm < {:.3}mm)",
                            via.net,
                            other.net,
                            center_dist / 1e6,
                            min_drill_sep / 1e6
                        ),
                    });
                } else if min_hole_to_hole_f64 > 0.0 {
                    let barrel_sep = center_dist - min_drill_sep;
                    if barrel_sep + CLEARANCE_EPS_NM < min_hole_to_hole_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleToHole {
                                actual_nm: barrel_sep.max(0.0).round() as i64,
                                required_nm: min_hole_to_hole.0,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("via#{vj}({})", other.net),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / via#{vj}({}) hole-to-hole clearance {:.3}mm < {:.3}mm",
                                via.net,
                                other.net,
                                barrel_sep.max(0.0) / 1e6,
                                min_hole_to_hole_f64 / 1e6
                            ),
                        });
                    }
                }
            }
            if via.net == other.net {
                continue;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && other.spans_layer(l))
            {
                let req = board.effective_clearance(Some(via.net), Some(other.net)).0 as f64;
                let center_dist = via.position.distance_nm(other.position);
                let loc = Point::nm(
                    via.position.x.0.midpoint(other.position.x.0),
                    via.position.y.0.midpoint(other.position.y.0),
                );
                let actual = center_dist - via.diameter.half_f64() - other.diameter.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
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
                    });
                }
                if min_hole_clr_f64 > 0.0 {
                    let sep_ab = center_dist - via.drill.half_f64() - other.diameter.half_f64();
                    let sep_ba = center_dist - other.drill.half_f64() - via.diameter.half_f64();
                    let actual_hole = sep_ab.min(sep_ba);
                    if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual_hole.round() as i64,
                                required_nm: min_hole_clr.0,
                                layer: shared_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("via#{vj}({})", other.net),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / via#{vj}({}) hole clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                other.net,
                                actual_hole / 1e6,
                                min_hole_clr_f64 / 1e6,
                                shared_layer
                            ),
                        });
                    }
                }
            }
        }
        // 6c. Via-to-CopperGraphic (all spanned layers)
        if !board.copper_graphics.is_empty() {
            let copper_req_nm = board.effective_clearance(Some(via.net), None);
            let copper_req = copper_req_nm.0 as f64;
            let via_r = via.diameter.half_f64();
            let via_drill_r = via.drill.half_f64();
            for &lid in &valid_layers {
                if !via.spans_layer(lid) {
                    continue;
                }
                for (cgi, cg) in board.copper_graphics.iter().enumerate() {
                    if cg.layer != lid {
                        continue;
                    }
                    let (actual_cu, actual_hole, loc) = match &cg.shape {
                        pcb_core::CopperGraphicShape::Segment { start, end, width } => {
                            let cp = point_to_segment_closest_nm(
                                via.position,
                                pcb_core::Segment::new(*start, *end),
                            );
                            let cg_half = width.half_f64();
                            (
                                cp.distance_nm - via_r - cg_half,
                                cp.distance_nm - via_drill_r - cg_half,
                                cp.midpoint(),
                            )
                        }
                        pcb_core::CopperGraphicShape::Polygon(poly) => {
                            let cp = point_to_polygon_closest_nm(via.position, poly);
                            (
                                cp.distance_nm - via_r,
                                cp.distance_nm - via_drill_r,
                                cp.midpoint(),
                            )
                        }
                    };
                    if actual_cu + CLEARANCE_EPS_NM < copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual_cu.round() as i64,
                                required_nm: copper_req_nm.0,
                                layer: lid,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("copper_graphic#{cgi}"),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / copper_graphic#{cgi} clearance {:.3}mm < {:.3}mm on {lid}",
                                via.net,
                                actual_cu / 1e6,
                                copper_req / 1e6,
                            ),
                        });
                    }
                    if min_hole_clr_f64 > 0.0 && actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual_hole.round() as i64,
                                required_nm: min_hole_clr.0,
                                layer: lid,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("copper_graphic#{cgi}"),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / copper_graphic#{cgi} hole clearance {:.3}mm < {:.3}mm on {lid}",
                                via.net,
                                actual_hole / 1e6,
                                min_hole_clr_f64 / 1e6,
                            ),
                        });
                    }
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
        for (pi, poly) in zone.polygons.iter().enumerate() {
            if !poly.is_valid() {
                continue;
            }
            valid_zone_polys.push((zi, pi, zone.net, zone.layer, zone.clearance, &poly.outer));
            let label = format!("zone#{zi}[{pi}]({})", zone.net);

            // Board edge & cutout clearance
            let margin = polygon_to_board_margin_closest_nm(&poly.outer, board);
            let req_edge = board.rules.edge_clearance.0;
            if margin.margin_nm + CLEARANCE_EPS_NM < req_edge as f64 {
                violations.push(DrcViolation {
                    severity: Severity::Error,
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
                let restricted = match zone.kind {
                    pcb_core::FilledZoneKind::Pour => ko.restrictions.copper_pours,
                    pcb_core::FilledZoneKind::Teardrop => ko.restrictions.tracks,
                };
                if !restricted || !ko.layers.contains(zone.layer) {
                    continue;
                }
                if let Some(hit_pt) =
                    polygon_overlaps_keepout_nm(&poly.outer, ko, ZONE_KEEPOUT_EPS_NM)
                {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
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
                    severity: Severity::Error,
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
            if pad.net == Some(znet) {
                continue;
            }
            let copper_req = board.effective_pad_zone_clearance(pad, znet, zclr).0 as f64;
            if is_barrel_only(pad, zlayer) {
                let Some(drill) = pad.drill else {
                    continue;
                };
                let (actual, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let dcp = point_to_polygon_closest_nm(pad.position, zpoly);
                        (dcp.distance_nm - d.half_f64(), dcp.midpoint())
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let iz = pcb_core::spatial::IndexedPolygon::new(zpoly);
                        let dcp =
                            pcb_core::distance::pad_drill_to_indexed_polygon_closest_within_nm(
                                pad,
                                &iz,
                                f64::INFINITY,
                            )
                            .unwrap();
                        (dcp.distance_nm, dcp.midpoint())
                    }
                };
                let combined_req = copper_req.max(min_hole_clr_f64);
                if actual + CLEARANCE_EPS_NM < combined_req {
                    if min_hole_clr_f64 > 0.0 && min_hole_clr_f64 >= copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: zlayer,
                                item_a: label.clone(),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "{label} / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                zlayer
                            ),
                        });
                    } else {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: zlayer,
                                item_a: label.clone(),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "{label} / pad {} clearance {:.3}mm < {:.3}mm on {}",
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                zlayer
                            ),
                        });
                    }
                }
                continue;
            }
            if !pad.layers.contains(zlayer) {
                continue;
            }
            let cp = pad_to_polygon_closest_nm(pad, zpoly);
            let actual_cu = cp.distance_nm;
            if actual_cu + CLEARANCE_EPS_NM < copper_req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual_cu.round() as i64,
                        required_nm: copper_req.round() as i64,
                        layer: zlayer,
                        item_a: label.clone(),
                        item_b: format!("pad({})", pad.name),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "{label} / pad {} clearance {:.3}mm < {:.3}mm on {}",
                        pad.name,
                        actual_cu / 1e6,
                        copper_req / 1e6,
                        zlayer
                    ),
                });
            }
            if min_hole_clr_f64 > 0.0
                && let Some(drill) = pad.drill
            {
                let (actual_hole, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let dcp = point_to_polygon_closest_nm(pad.position, zpoly);
                        (dcp.distance_nm - d.half_f64(), dcp.midpoint())
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let iz = pcb_core::spatial::IndexedPolygon::new(zpoly);
                        let dcp =
                            pcb_core::distance::pad_drill_to_indexed_polygon_closest_within_nm(
                                pad,
                                &iz,
                                f64::INFINITY,
                            )
                            .unwrap();
                        (dcp.distance_nm, dcp.midpoint())
                    }
                };
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "{label} / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                            pad.name,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            zlayer
                        ),
                    });
                }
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
                    severity: Severity::Error,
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
            if min_hole_clr_f64 > 0.0 {
                let actual_hole = cp.distance_nm - via.drill.half_f64();
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("via#{vi}({})", via.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "{label} / via#{vi}({}) hole clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            zlayer
                        ),
                    });
                }
            }
        }
    }

    // 7e. Zone-to-Zone (flat_a < flat_b)
    for (flat_a, &(zi_a, pi_a, net_a, layer_a, clr_a, poly_a)) in
        valid_zone_polys.iter().enumerate()
    {
        let label_a = format!("zone#{zi_a}[{pi_a}]({net_a})");
        for &(zi_b, pi_b, net_b, layer_b, clr_b, poly_b) in valid_zone_polys.iter().skip(flat_a + 1)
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
                    severity: Severity::Error,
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

    // 7e2. Zone-to-CopperGraphic (netless foreign copper, same layer)
    if !board.copper_graphics.is_empty() {
        for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
            let req_nm = board
                .effective_clearance(Some(znet), None)
                .max(zclr.unwrap_or(Nm::ZERO));
            let req = req_nm.0 as f64;
            let label = format!("zone#{zi}[{pi}]({znet})");
            for (cgi, cg) in board.copper_graphics.iter().enumerate() {
                if cg.layer != zlayer {
                    continue;
                }
                let (actual, loc) = match &cg.shape {
                    pcb_core::CopperGraphicShape::Segment { start, end, width } => {
                        let cp = segment_to_polygon_closest_nm(
                            pcb_core::Segment::new(*start, *end),
                            zpoly,
                        );
                        (cp.distance_nm - width.half_f64(), cp.midpoint())
                    }
                    pcb_core::CopperGraphicShape::Polygon(poly) => {
                        let cp = polygon_to_polygon_closest_nm(zpoly, poly);
                        (cp.distance_nm, cp.midpoint())
                    }
                };
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req_nm.0,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("copper_graphic#{cgi}"),
                        },
                        location: loc,
                        message: format!(
                            "{label} / copper_graphic#{cgi} clearance {:.3}mm < {:.3}mm on {zlayer}",
                            actual / 1e6,
                            req / 1e6,
                        ),
                    });
                }
            }
        }
    }

    // 7h. TrackDangling and ViaDangling (unindexed brute-force oracle).
    for (ti, track) in solution.tracks.iter().enumerate() {
        if !track_valid[ti] {
            continue;
        }
        let radius = track.width.half_f64() + CONTACT_EPS_NM;
        let mut start_count = 0usize;
        let mut end_count = 0usize;
        let mut exempt = false;

        for pad in &board.pads {
            if pad.net != Some(track.net) || !pad.layers.contains(track.layer) {
                continue;
            }
            let hit_s = point_to_pad_distance_nm(track.start, pad) <= radius;
            let hit_e = point_to_pad_distance_nm(track.end, pad) <= radius;
            if hit_s && hit_e {
                exempt = true;
                break;
            }
            if hit_s {
                start_count += 1;
            }
            if hit_e {
                end_count += 1;
            }
        }
        if !exempt {
            for (vi, via) in solution.vias.iter().enumerate() {
                if !via_valid[vi] || via.net != track.net || !via.spans_layer(track.layer) {
                    continue;
                }
                let thresh = radius + via.copper_diameter_on(track.layer).half_f64();
                let hit_s = track.start.distance_nm(via.position) <= thresh;
                let hit_e = track.end.distance_nm(via.position) <= thresh;
                if hit_s && hit_e {
                    exempt = true;
                    break;
                }
                if hit_s {
                    start_count += 1;
                }
                if hit_e {
                    end_count += 1;
                }
            }
        }
        if !exempt {
            for &(_, _, znet, zlayer, _, zpoly) in &valid_zone_polys {
                if znet != track.net || zlayer != track.layer {
                    continue;
                }
                let hit_s = point_to_polygon_closest_nm(track.start, zpoly).distance_nm <= radius;
                let hit_e = point_to_polygon_closest_nm(track.end, zpoly).distance_nm <= radius;
                if hit_s && hit_e {
                    exempt = true;
                    break;
                }
                if hit_s {
                    start_count += 1;
                }
                if hit_e {
                    end_count += 1;
                }
            }
        }
        if !exempt {
            for (other_idx, other) in solution.tracks.iter().enumerate() {
                if other_idx == ti
                    || !track_valid[other_idx]
                    || other.net != track.net
                    || other.layer != track.layer
                {
                    continue;
                }
                let thresh = radius + other.width.half_f64();
                let ds = point_to_segment_distance_nm(track.start, other.segment());
                let de = point_to_segment_distance_nm(track.end, other.segment());
                let hit_s = ds <= thresh;
                let hit_e = de <= thresh;
                if hit_s && hit_e {
                    if ds <= de {
                        start_count += 1;
                    } else {
                        end_count += 1;
                    }
                } else if hit_s {
                    start_count += 1;
                } else if hit_e {
                    end_count += 1;
                }
            }
        }
        if !exempt && (start_count == 0 || end_count == 0) {
            let loc = if start_count == 0 {
                track.start
            } else {
                track.end
            };
            let label = format!("track#{ti}({})", track.net);
            violations.push(DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::TrackDangling {
                    layer: track.layer,
                    net: track.net,
                    item: label.clone(),
                },
                location: loc,
                message: format!("{label} on {} has an unconnected end", track.layer),
            });
        }
    }

    for (vi, via) in solution.vias.iter().enumerate() {
        if !via_valid[vi] {
            continue;
        }
        let mut connected_layers = 0usize;
        for &layer in &valid_layers {
            if !via.spans_layer(layer) {
                continue;
            }
            let via_r = via.copper_diameter_on(layer).half_f64();
            let mut layer_connected = false;
            for (ti, track) in solution.tracks.iter().enumerate() {
                if track_valid[ti]
                    && track.net == via.net
                    && track.layer == layer
                    && point_to_segment_distance_nm(via.position, track.segment())
                        <= track.width.half_f64() + via_r + CONTACT_EPS_NM
                {
                    layer_connected = true;
                    break;
                }
            }
            if !layer_connected {
                for pad in &board.pads {
                    if pad.net == Some(via.net)
                        && pad.layers.contains(layer)
                        && point_to_pad_distance_nm(via.position, pad) <= via_r + CONTACT_EPS_NM
                    {
                        layer_connected = true;
                        break;
                    }
                }
            }
            if !layer_connected {
                for &(_, _, znet, zlayer, _, zpoly) in &valid_zone_polys {
                    if znet == via.net
                        && zlayer == layer
                        && point_to_polygon_closest_nm(via.position, zpoly).distance_nm
                            <= via_r + CONTACT_EPS_NM
                    {
                        layer_connected = true;
                        break;
                    }
                }
            }
            if !layer_connected {
                for (other_idx, other) in solution.vias.iter().enumerate() {
                    if other_idx != vi
                        && via_valid[other_idx]
                        && other.net == via.net
                        && other.spans_layer(layer)
                        && via.position.distance_nm(other.position)
                            <= via_r + other.copper_diameter_on(layer).half_f64() + CONTACT_EPS_NM
                    {
                        layer_connected = true;
                        break;
                    }
                }
            }
            if layer_connected {
                connected_layers += 1;
                if connected_layers >= 2 {
                    break;
                }
            }
        }
        if connected_layers <= 1 {
            if connected_layers == 0
                && via.net == NetId(0)
                && !board.nets.iter().any(|n| n.id == NetId(0))
            {
                continue;
            }
            let label = format!("via#{vi}({})", via.net);
            violations.push(DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::ViaDangling {
                    net: via.net,
                    item: label.clone(),
                    connected_layers,
                },
                location: via.position,
                message: format!("{label} is dangling (connected on {connected_layers} layer(s))"),
            });
        }
    }

    // 8. Connectivity & Dead Copper
    let (conn, dead_violations) = brute_force_check_connectivity(board, solution);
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
                severity: Severity::Error,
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
    violations.extend(dead_violations);

    let mut poured_nets = std::collections::HashSet::new();
    for zo in &board.zones {
        poured_nets.insert(zo.net);
    }
    for fz in &solution.zones {
        if fz.kind == pcb_core::FilledZoneKind::Pour {
            poured_nets.insert(fz.net);
        }
    }
    let mut signal_wirelength_mm = 0.0;
    let mut poured_net_wirelength_mm = 0.0;
    let mut under_target_wirelength_mm = 0.0;
    let mut under_target_track_count = 0usize;
    let mut wide_net_total_mm = 0.0;
    let mut wide_net_compliant_mm = 0.0;
    let default_target_width = board.rules.trace_width;
    for t in &solution.tracks {
        let len_mm = t.length_nm() / 1_000_000.0;
        if poured_nets.contains(&t.net) {
            poured_net_wirelength_mm += len_mm;
        } else {
            signal_wirelength_mm += len_mm;
        }
        let target_width = board.effective_trace_width(t.net);
        let is_under_target = t.width < target_width;
        if is_under_target {
            under_target_wirelength_mm += len_mm;
            under_target_track_count += 1;
        }
        if target_width > default_target_width {
            wide_net_total_mm += len_mm;
            if !is_under_target {
                wide_net_compliant_mm += len_mm;
            }
        }
    }
    let total_wirelength_mm = signal_wirelength_mm + poured_net_wirelength_mm;
    let wide_net_target_compliance_pct = (wide_net_total_mm > 0.0)
        .then(|| (100.0 * wide_net_compliant_mm / wide_net_total_mm).clamp(0.0, 100.0));
    let stitching_via_count = classify_stitching_vias(board, solution)
        .into_iter()
        .filter(|&b| b)
        .count();
    let signal_via_count = solution.vias.len().saturating_sub(stitching_via_count);
    let dead_copper_islands = violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::DeadCopperIsland { .. }))
        .count();
    let drc_warnings = violations
        .iter()
        .filter(|v| v.severity == Severity::Warning)
        .count();
    let reference_plane_voids = violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
        .count();

    // Brute-force `min_zone_fill_ratio`
    let min_zone_fill_ratio = {
        let mut outline_twice: std::collections::HashMap<(NetId, LayerId), u128> =
            std::collections::HashMap::new();
        for zo in &board.zones {
            if !valid_layers.contains(&zo.layer) {
                continue;
            }
            let twice = zo.outline.twice_signed_area_i128().unsigned_abs();
            if twice > 0 {
                *outline_twice.entry((zo.net, zo.layer)).or_insert(0) += twice;
            }
        }
        if outline_twice.is_empty() {
            None
        } else {
            let mut filled: std::collections::HashMap<(NetId, LayerId), u128> =
                std::collections::HashMap::new();
            for fz in &solution.zones {
                if fz.kind != pcb_core::FilledZoneKind::Pour {
                    continue;
                }
                let key = (fz.net, fz.layer);
                if outline_twice.contains_key(&key) {
                    let s: u128 = fz
                        .polygons
                        .iter()
                        .filter(|p| p.is_valid())
                        .map(pcb_core::FilledPolygon::area_nm2)
                        .sum();
                    *filled.entry(key).or_insert(0) += s;
                }
            }
            outline_twice
                .into_iter()
                .map(|(k, twice)| {
                    let f = filled.get(&k).copied().unwrap_or(0);
                    ((f as f64) / (twice as f64 * 0.5)).clamp(0.0, 1.0)
                })
                .reduce(f64::min)
        }
    };

    // Brute-force `close_parallel_run_mm`
    let close_parallel_run_mm = {
        let outline_nets: std::collections::HashSet<NetId> =
            board.zones.iter().map(|z| z.net).collect();
        let mut pair_run_nm: std::collections::HashMap<(NetId, NetId, LayerId), f64> =
            std::collections::HashMap::new();
        for a in &solution.tracks {
            if outline_nets.contains(&a.net) {
                continue;
            }
            let Some(layer_obj) = board.layers.iter().find(|l| l.id == a.layer) else {
                continue;
            };
            if !matches!(
                layer_obj.role,
                pcb_core::LayerRole::Signal | pcb_core::LayerRole::Mixed
            ) {
                continue;
            }
            let len_a = a.length_nm();
            if len_a <= 0.0 {
                continue;
            }
            let ux = (a.end.x.0 - a.start.x.0) as f64 / len_a;
            let uy = (a.end.y.0 - a.start.y.0) as f64 / len_a;
            let mut by_net_b: std::collections::HashMap<NetId, Vec<(f64, f64)>> =
                std::collections::HashMap::new();
            for b in &solution.tracks {
                if b.layer != a.layer || b.net <= a.net || outline_nets.contains(&b.net) {
                    continue;
                }
                let len_b = b.length_nm();
                if len_b <= 0.0 {
                    continue;
                }
                let vx = (b.end.x.0 - b.start.x.0) as f64 / len_b;
                let vy = (b.end.y.0 - b.start.y.0) as f64 / len_b;
                if (ux * vx + uy * vy).abs() < 0.999 {
                    continue;
                }
                let t0 = (b.start.x.0 - a.start.x.0) as f64 * ux
                    + (b.start.y.0 - a.start.y.0) as f64 * uy;
                let t1 =
                    (b.end.x.0 - a.start.x.0) as f64 * ux + (b.end.y.0 - a.start.y.0) as f64 * uy;
                let lo = t0.min(t1).max(0.0);
                let hi = t0.max(t1).min(len_a);
                if hi <= lo {
                    continue;
                }
                let pair_clr = board.effective_clearance(Some(a.net), Some(b.net)).0 as f64;
                let edge_clr =
                    pcb_core::distance::segment_to_segment_distance_nm(a.segment(), b.segment())
                        - a.width.half_f64()
                        - b.width.half_f64();
                if edge_clr < 1.25 * pair_clr {
                    by_net_b.entry(b.net).or_default().push((lo, hi));
                }
            }
            for (net_b, mut intervals) in by_net_b {
                intervals.sort_by(|x, y| x.0.total_cmp(&y.0));
                let (mut cur_lo, mut cur_hi) = intervals[0];
                let mut merged = 0.0;
                for &(lo, hi) in &intervals[1..] {
                    if lo <= cur_hi {
                        cur_hi = cur_hi.max(hi);
                    } else {
                        merged += cur_hi - cur_lo;
                        cur_lo = lo;
                        cur_hi = hi;
                    }
                }
                merged += cur_hi - cur_lo;
                *pair_run_nm.entry((a.net, net_b, a.layer)).or_insert(0.0) += merged;
            }
        }
        // Use `.fold(0.0, ...)` rather than `.sum::<f64>()`, which returns `-0.0` on an empty iterator.
        pair_run_nm
            .values()
            .copied()
            .filter(|&r| r >= 4_000_000.0)
            .fold(0.0_f64, |acc, r| acc + r)
            / 1_000_000.0
    };

    DrcReport {
        violations,
        ratsnest,
        metrics: RouteMetrics {
            total_wirelength_mm,
            signal_wirelength_mm,
            poured_net_wirelength_mm,
            under_target_wirelength_mm,
            under_target_track_count,
            wide_net_target_compliance_pct,
            track_count: solution.tracks.len(),
            via_count: solution.vias.len(),
            signal_via_count,
            stitching_via_count,
            zone_count: solution.zones.len(),
            dead_copper_islands,
            drc_warnings,
            reference_plane_voids,
            min_zone_fill_ratio,
            close_parallel_run_mm,
            return_path_coverage_pct: None,
            min_poured_net_stitching_vias: None,
            max_intra_pair_skew_mm: None,
            min_diff_pair_coupling_pct: None,
            max_group_skew_mm: None,
            routed_nets,
            total_nets,
        },
    }
}
