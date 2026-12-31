use rustc_hash::FxHashSet;

use crate::{
    CLEARANCE_EPS_NM, DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity,
    ViaInPadReason, ViolationKind, flush_sorted_violations,
};
use pcb_core::distance::{
    point_to_indexed_board_margin_closest_nm, point_to_indexed_polygon_closest_within_nm,
    point_to_keepout_closest_nm, point_to_pad_closest_nm, point_to_pad_drill_closest_nm,
    point_to_segment_closest_nm, segment_to_indexed_board_margin_closest_nm,
    segment_to_indexed_polygon_closest_within_nm, segment_to_keepout_closest_nm,
    segment_to_pad_closest_nm, segment_to_pad_drill_closest_nm, segment_to_segment_closest_nm,
    via_drill_to_pad_drill_separation_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{
    Board, CopperGraphicShape, DrillShape, FilledZoneKind, LayerId, LayerRole, NetId, Nm, Pad,
    Point, Segment, Via, ViaInPadPolicy, ViaKind,
};

/// Returns `true` when a via inside a regular (non-thermal) SMD pad triggers a `VP-001`
/// solder-wicking warning under [`ViaInPadPolicy::AllowAll`]:
/// not IPC-4761 VII filled-and-capped, and reaches an outer layer where either the pad opens
/// solder mask on that side (gated by outer copper layer presence) or the via is untented.
/// Inner-only buried vias reaching neither outer layer are exempt.
fn is_via_in_pad_solder_wicking_risk(
    board: &Board,
    pad: &Pad,
    via: &Via,
    top_layer: Option<LayerId>,
    bottom_layer: Option<LayerId>,
) -> bool {
    let prot = via.effective_protection(board.rules.via_protection);
    if prot.is_filled_and_capped() {
        return false;
    }
    let reaches_top = top_layer.is_some_and(|l| via.spans_layer(l));
    let reaches_bottom = bottom_layer.is_some_and(|l| via.spans_layer(l));
    if !reaches_top && !reaches_bottom {
        return false;
    }
    let exposed_by_pad_mask =
        (reaches_top && top_layer.is_some_and(|l| pad.layers.contains(l)) && pad.mask_layers.front)
            || (reaches_bottom
                && bottom_layer.is_some_and(|l| pad.layers.contains(l))
                && pad.mask_layers.back);
    let untented_outer =
        (reaches_top && !prot.tented_front) || (reaches_bottom && !prot.tented_back);
    exposed_by_pad_mask || untented_outer
}

/// Returns `true` when `pad` has a drill barrel and no flashed copper extending beyond
/// that barrel on `layer` (unflashed THT barrel, circular NPTH, or oval NPTH slot).
#[inline]
pub(crate) fn is_barrel_only_on_layer(pad: &Pad, layer: LayerId) -> bool {
    pad.drill.is_some() && (!pad.layers.contains(layer) || pad.copper_enclosed_by_drill())
}

/// Edge-to-edge clearance and midpoint witness from a track segment (half-width `half_w`) to
/// `pad`'s drill barrel (`Circle` or rotated `Oval`).
#[inline]
fn segment_to_pad_drill_clearance(
    seg: pcb_core::Segment,
    half_w: f64,
    pad: &Pad,
) -> Option<(f64, Point)> {
    match pad.drill? {
        DrillShape::Circle(d) => {
            let cp = point_to_segment_closest_nm(pad.position, seg);
            Some((cp.distance_nm - half_w - d.half_f64(), cp.midpoint()))
        }
        DrillShape::Oval { .. } => {
            let cp = segment_to_pad_drill_closest_nm(seg, pad)?;
            Some((cp.distance_nm - half_w, cp.midpoint()))
        }
    }
}

/// Edge-to-edge clearance and midpoint witness from a circular via copper (radius `via_r`) to
/// `pad`'s drill barrel (`Circle` or rotated `Oval`).
#[inline]
fn point_to_pad_drill_clearance(via_pos: Point, via_r: f64, pad: &Pad) -> Option<(f64, Point)> {
    match pad.drill? {
        DrillShape::Circle(d) => Some((
            via_pos.distance_nm(pad.position) - via_r - d.half_f64(),
            Point::nm(
                via_pos.x.0.midpoint(pad.position.x.0),
                via_pos.y.0.midpoint(pad.position.y.0),
            ),
        )),
        DrillShape::Oval { .. } => {
            let dcp = point_to_pad_drill_closest_nm(via_pos, pad)?;
            Some((dcp.distance_nm - via_r, dcp.midpoint()))
        }
    }
}

/// Returns `true` when `via` has a flashed annular copper ring extending beyond its drill
/// barrel on `layer`.
#[inline]
pub(crate) fn via_has_flashed_ring(via: &Via, layer: LayerId) -> bool {
    via.is_flashed_on(layer) && via.diameter > via.drill
}

/// Select the layer in `valid_layers` spanned by `via` (and matching `pred`) with the
/// widest copper diameter on `via`, breaking ties in favor of the first (topmost) layer.
#[inline]
fn widest_via_layer(
    via: &Via,
    valid_layers: &[LayerId],
    mut pred: impl FnMut(LayerId) -> bool,
) -> Option<LayerId> {
    valid_layers
        .iter()
        .copied()
        .filter(|&l| via.spans_layer(l) && pred(l))
        .reduce(|best, l| {
            if via.copper_diameter_on(l) > via.copper_diameter_on(best) {
                l
            } else {
                best
            }
        })
}

/// Evaluate a barrel-only feature (NPTH, unflashed THT pad, or unflashed via barrel) once
/// against `copper_req.max(min_hole_clr)` to avoid double-reporting `Clearance` and `HoleClearance`.
///
/// Labels are produced lazily so passing checks perform zero heap allocations.
#[expect(clippy::too_many_arguments)]
pub(crate) fn push_barrel_only_item_clearance(
    key: u32,
    actual: f64,
    copper_req: f64,
    min_hole_clr: f64,
    layer: LayerId,
    item_a: impl FnOnce() -> String,
    item_b: impl FnOnce() -> String,
    label_b: impl FnOnce() -> String,
    location: Point,
    out: &mut Vec<(u32, DrcViolation)>,
) {
    let combined_req = copper_req.max(min_hole_clr);
    if actual + CLEARANCE_EPS_NM >= combined_req {
        return;
    }
    let item_a = item_a();
    let item_b = item_b();
    let label_b = label_b();
    let actual_nm = actual.round() as i64;
    let required_nm = combined_req.round() as i64;
    if min_hole_clr > 0.0 && min_hole_clr >= copper_req {
        out.push((
            key,
            DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::HoleClearance {
                    actual_nm,
                    required_nm,
                    layer,
                    item_a: item_a.clone(),
                    item_b,
                },
                location,
                message: format!(
                    "{item_a} / {label_b} hole clearance {:.3}mm < {:.3}mm on {layer}",
                    actual / 1e6,
                    combined_req / 1e6,
                ),
            },
        ));
    } else {
        out.push((
            key,
            DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::Clearance {
                    actual_nm,
                    required_nm,
                    layer,
                    item_a: item_a.clone(),
                    item_b,
                },
                location,
                message: format!(
                    "{item_a} / {label_b} clearance {:.3}mm < {:.3}mm on {layer}",
                    actual / 1e6,
                    combined_req / 1e6,
                ),
            },
        ));
    }
}

/// Evaluate a barrel-only pad (NPTH or unflashed THT) once against `copper_req.max(min_hole_clr)`
/// to avoid double-reporting `Clearance` and `HoleClearance`.
#[expect(clippy::too_many_arguments)]
pub(crate) fn push_barrel_only_clearance(
    key: u32,
    actual: f64,
    copper_req: f64,
    min_hole_clr: f64,
    layer: LayerId,
    item_a: String,
    pad_name: &str,
    location: Point,
    out: &mut Vec<(u32, DrcViolation)>,
) {
    push_barrel_only_item_clearance(
        key,
        actual,
        copper_req,
        min_hole_clr,
        layer,
        || item_a,
        || format!("pad({pad_name})"),
        || format!("pad {pad_name}"),
        location,
        out,
    );
}

/// Emit `DrillOverlap` (when `barrel_sep < 0`) or `HoleToHole` (when `0 <= barrel_sep < min_hole_to_hole`).
#[expect(clippy::too_many_arguments)]
fn push_drill_pair_violation(
    key: u32,
    actual_center_dist: f64,
    min_drill_sep: f64,
    barrel_sep: f64,
    loc: Point,
    min_hole_to_hole: Nm,
    item_a: String,
    item_b: String,
    label_b: &str,
    out: &mut Vec<(u32, DrcViolation)>,
) {
    if barrel_sep + CLEARANCE_EPS_NM < 0.0 {
        out.push((
            key,
            DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::DrillOverlap {
                    item_a: item_a.clone(),
                    item_b,
                    actual_nm: actual_center_dist.round() as i64,
                    required_nm: min_drill_sep.round() as i64,
                },
                location: loc,
                message: format!(
                    "{item_a} / {label_b} drills overlap ({:.3}mm < {:.3}mm)",
                    actual_center_dist / 1e6,
                    min_drill_sep / 1e6
                ),
            },
        ));
    } else if min_hole_to_hole > Nm::ZERO {
        let req_f64 = min_hole_to_hole.0 as f64;
        if barrel_sep + CLEARANCE_EPS_NM < req_f64 {
            out.push((
                key,
                DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::HoleToHole {
                        actual_nm: barrel_sep.max(0.0).round() as i64,
                        required_nm: min_hole_to_hole.0,
                        item_a: item_a.clone(),
                        item_b,
                    },
                    location: loc,
                    message: format!(
                        "{item_a} / {label_b} hole-to-hole clearance {:.3}mm < {:.3}mm",
                        barrel_sep.max(0.0) / 1e6,
                        req_f64 / 1e6
                    ),
                },
            ));
        }
    }
}

/// Partition an overlapping-span via-to-pad drilled barrel pair into `DrillOverlap`
/// vs. `HoleToHole`, supporting both circular and slotted oval pad drills.
#[expect(clippy::too_many_arguments)]
fn check_via_pad_drill_pair(
    key: u32,
    via_pos: Point,
    via_drill: Nm,
    pad: &Pad,
    min_hole_to_hole: Nm,
    item_a: String,
    item_b: String,
    label_b: &str,
    out: &mut Vec<(u32, DrcViolation)>,
) {
    let Some(pad_drill) = pad.drill else {
        return;
    };
    match pad_drill {
        DrillShape::Circle(d) => check_drill_pair(
            key,
            via_pos,
            via_drill,
            pad.position,
            d,
            min_hole_to_hole,
            item_a,
            item_b,
            label_b,
            out,
        ),
        DrillShape::Oval { width, height } => {
            let Some((sep, loc)) = via_drill_to_pad_drill_separation_nm(via_pos, via_drill, pad)
            else {
                return;
            };
            let min_drill_sep = via_drill.half_f64() + width.min(height).half_f64();
            push_drill_pair_violation(
                key,
                (sep + min_drill_sep).max(0.0),
                min_drill_sep,
                sep,
                loc,
                min_hole_to_hole,
                item_a,
                item_b,
                label_b,
                out,
            );
        }
    }
}

/// Partition an overlapping-span drilled barrel pair into `DrillOverlap` (negative barrel
/// separation) vs. `HoleToHole` (`0 <= actual_nm < min_hole_to_hole`).
#[expect(clippy::too_many_arguments)]
fn check_drill_pair(
    key: u32,
    pos_a: Point,
    drill_a: Nm,
    pos_b: Point,
    drill_b: Nm,
    min_hole_to_hole: Nm,
    item_a: String,
    item_b: String,
    label_b: &str,
    out: &mut Vec<(u32, DrcViolation)>,
) {
    let center_dist = pos_a.distance_nm(pos_b);
    let min_drill_sep = drill_a.half_f64() + drill_b.half_f64();
    let loc = Point::nm(pos_a.x.0.midpoint(pos_b.x.0), pos_a.y.0.midpoint(pos_b.y.0));
    push_drill_pair_violation(
        key,
        center_dist,
        min_drill_sep,
        center_dist - min_drill_sep,
        loc,
        min_hole_to_hole,
        item_a,
        item_b,
        label_b,
        out,
    );
}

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
        copper_graphic_trees,
        copper_graphic_indexed,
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

        let mut push_via_geom = |reason: String| {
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
            push_via_geom(format!(
                "{kind_prefix}diameter {} / drill {} violates rules (min diam {}, min drill {}, min annular {:.3}mm)",
                via.diameter,
                via.drill,
                min_via_diam,
                min_via_drill,
                min_annular as f64 / 1e6
            ));
        }

        if let (Some(top), Some(bottom)) = (top_layer, bottom_layer) {
            let lo = via.start_layer.min(via.end_layer);
            let hi = via.start_layer.max(via.end_layer);
            match via.kind {
                ViaKind::Standard => {
                    if board.layers.len() >= 2 && via.start_layer == via.end_layer {
                        push_via_geom(format!(
                            "degenerate same-layer via span {lo}..={hi} on {}-layer board",
                            board.layers.len()
                        ));
                    } else if !board.rules.allow_blind_buried_vias && !via.is_through(top, bottom) {
                        push_via_geom(format!(
                            "blind/buried via span {lo}..={hi} requires through-via span {top}..={bottom} (allow_blind_buried_vias=false)"
                        ));
                    }
                }
                ViaKind::Micro => {
                    if !board.rules.allow_microvias {
                        push_via_geom(format!(
                            "microvia span {lo}..={hi} is disallowed (allow_microvias=false)"
                        ));
                    }
                    let start_slot = layer_slot_by_id[via.start_layer.0 as usize];
                    let end_slot = layer_slot_by_id[via.end_layer.0 as usize];
                    if start_slot.abs_diff(end_slot) != 1 {
                        push_via_geom(format!(
                            "microvia span {lo}..={hi} must connect two adjacent copper layers"
                        ));
                    }
                }
            }
        }

        let via_max_copper_r = if valid_layers.iter().any(|&l| via.is_flashed_on(l)) {
            via.diameter.half_f64()
        } else {
            via.drill.half_f64()
        };
        let margin = point_to_indexed_board_margin_closest_nm(
            via.position,
            board,
            outline_indexed.as_ref(),
            cutout_indexed,
        );
        let copper_margin = margin.margin_nm - via_max_copper_r;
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
            if let Some(shared_layer) =
                widest_via_layer(via, valid_layers, |l| ko.layers.contains(l))
            {
                let cp = point_to_keepout_closest_nm(via.position, ko);
                if cp.distance_nm + CLEARANCE_EPS_NM
                    < via.copper_diameter_on(shared_layer).half_f64()
                {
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

    let min_hole_clr = board.rules.effective_min_hole_clearance();
    let min_hole_clr_f64 = min_hole_clr.0 as f64;
    let min_hole_to_hole = board.rules.effective_min_hole_to_hole();

    let base_clr = board.rules.effective_min_clearance();
    let mut pad_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut pad_entries_all: Vec<AabbEntry> = Vec::with_capacity(board.pads.len());
    for (pi, pad) in board.pads.iter().enumerate() {
        let pad_clr = board.effective_pad_clearance(pad, pad.net);
        let excess = Nm((pad_clr.0 - base_clr.0).max(0));
        let entry = AabbEntry {
            bbox: pad_bboxes[pi].expand(excess),
            index: pi as u32,
        };
        pad_entries_all.push(entry);
        let drill_entry = pad.drill_bbox().map(|dbb| AabbEntry {
            bbox: dbb.expand(excess),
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

    // 4. Track-to-Pad clearances & Hole-to-Copper clearances (different nets or unconnected pads).
    for (ti, track) in solution.tracks.iter().enumerate() {
        let l_slot = track_layer_slots[ti];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let half_w = track.width.half_f64();
        let query_clr = net_index
            .clearance(Some(track.net))
            .max(min_hole_clr)
            .0
            .max(0);
        let t_bb = track_bboxes[ti].expand(Nm(query_clr + 2));
        pad_trees[l_slot as usize].query(t_bb, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];
            if pad.net == Some(track.net) {
                return;
            }
            let copper_req = board.effective_pad_clearance(pad, Some(track.net)).0 as f64;
            if is_barrel_only_on_layer(pad, track.layer) {
                if let Some((actual, loc)) =
                    segment_to_pad_drill_clearance(track.segment(), half_w, pad)
                {
                    push_barrel_only_clearance(
                        pi_u32,
                        actual,
                        copper_req,
                        min_hole_clr_f64,
                        track.layer,
                        format!("track#{ti}({})", track.net),
                        &pad.name,
                        loc,
                        &mut item_violations,
                    );
                }
                return;
            }
            if !pad.layers.contains(track.layer) {
                return;
            }
            let cp = segment_to_pad_closest_nm(track.segment(), pad);
            let actual_cu = cp.distance_nm - half_w;
            if actual_cu + CLEARANCE_EPS_NM < copper_req {
                item_violations.push((
                    pi_u32,
                    DrcViolation {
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
                    },
                ));
            }
            if min_hole_clr_f64 > 0.0
                && let Some((actual_hole, loc)) =
                    segment_to_pad_drill_clearance(track.segment(), half_w, pad)
                && actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64
            {
                item_violations.push((
                    pi_u32,
                    DrcViolation {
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
                    },
                ));
            }
        });
        flush_sorted_violations(&mut item_violations, violations);
    }

    // 4b. Track-to-CopperGraphic clearances (netless foreign copper, same layer).
    if !board.copper_graphics.is_empty() {
        for (ti, track) in solution.tracks.iter().enumerate() {
            let l_slot = track_layer_slots[ti];
            if l_slot == INVALID_LAYER_SLOT {
                continue;
            }
            let req_nm = net_index.effective_clearance(Some(track.net), None);
            let req = req_nm.0 as f64;
            let half_w = track.width.half_f64();
            let t_bb = track_bboxes[ti].expand(Nm(req_nm.0.max(0) + 2));
            copper_graphic_trees[l_slot as usize].query(t_bb, |cgi_u32| {
                let cgi = cgi_u32 as usize;
                let cg = &board.copper_graphics[cgi];
                let (actual, loc) = match &cg.shape {
                    CopperGraphicShape::Segment { start, end, width } => {
                        let cp = segment_to_segment_closest_nm(
                            track.segment(),
                            Segment::new(*start, *end),
                        );
                        (cp.distance_nm - half_w - width.half_f64(), cp.midpoint())
                    }
                    CopperGraphicShape::Polygon(_) => {
                        let Some(ipoly) = copper_graphic_indexed[cgi].as_ref() else {
                            return;
                        };
                        let Some(cp) = segment_to_indexed_polygon_closest_within_nm(
                            track.segment(),
                            ipoly,
                            (half_w + req).max(0.0),
                        ) else {
                            return;
                        };
                        (cp.distance_nm - half_w, cp.midpoint())
                    }
                };
                if actual + CLEARANCE_EPS_NM < req {
                    item_violations.push((
                        cgi_u32,
                        DrcViolation {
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
                        },
                    ));
                }
            });
            flush_sorted_violations(&mut item_violations, violations);
        }
    }

    // 5. Track-to-Via clearances & Hole-to-Copper clearances (different nets, shared layer).
    for (ti, track) in solution.tracks.iter().enumerate() {
        let l_slot = track_layer_slots[ti];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let query_clr = net_index
            .clearance(Some(track.net))
            .max(min_hole_clr)
            .0
            .max(0);
        let t_bb = track_bboxes[ti].expand(Nm(query_clr + 2));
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
            let half_w = track.width.half_f64();
            if !via_has_flashed_ring(via, track.layer) {
                let actual = cp.distance_nm - half_w - via.drill.half_f64();
                push_barrel_only_item_clearance(
                    vi_u32,
                    actual,
                    req,
                    min_hole_clr_f64,
                    track.layer,
                    || format!("track#{ti}({})", track.net),
                    || format!("via#{vi}({})", via.net),
                    || format!("via#{vi}({})", via.net),
                    cp.midpoint(),
                    &mut item_violations,
                );
                return;
            }
            let actual = cp.distance_nm - half_w - via.diameter.half_f64();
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
            if min_hole_clr_f64 > 0.0 {
                let actual_hole = cp.distance_nm - half_w - via.drill.half_f64();
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    item_violations.push((
                        vi_u32,
                        DrcViolation {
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
                        },
                    ));
                }
            }
        });
        flush_sorted_violations(&mut item_violations, violations);
    }

    // 6. Via-to-Pad (drill overlap, hole-to-hole, foreign clearance, hole-to-copper, same-net SMD via-in-pad)
    //    & Via-to-Via checks.
    let exposed_thermal_pads = board.exposed_thermal_pad_flags();
    let top_layer = board.top_layer();
    let bottom_layer = board.bottom_layer().filter(|&b| Some(b) != top_layer);
    for (vi, via) in solution.vias.iter().enumerate() {
        if !via_valid[vi] {
            continue;
        }
        let v_bb = via_bboxes[vi];
        let query_clr = net_index
            .clearance(Some(via.net))
            .max(min_hole_clr)
            .max(min_hole_to_hole)
            .0
            .max(0);
        let v_bb_clr = v_bb.expand(Nm(query_clr + 2));

        pad_tree_all.query(v_bb_clr, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];

            // 6a. Drill-to-drill check (DrillOverlap / HoleToHole) for ALL drilled pads
            //     (same-net and different-net, THT and NPTH). A drilled pad pierces the full
            //     stackup so every valid via overlaps its vertical span.
            if pad.drill.is_some() {
                check_via_pad_drill_pair(
                    pi_u32,
                    via.position,
                    via.drill,
                    pad,
                    min_hole_to_hole,
                    format!("via#{vi}({})", via.net),
                    format!("pad({})", pad.name),
                    &format!("pad {}", pad.name),
                    &mut item_violations,
                );
            }

            if pad.net == Some(via.net) {
                if pad.is_smd()
                    && v_bb.intersects(pad_bboxes[pi])
                    && let Some(shared_layer) =
                        widest_via_layer(via, valid_layers, |l| pad.layers.contains(l))
                {
                    let cp = point_to_pad_closest_nm(via.position, pad);
                    if cp.distance_nm + CLEARANCE_EPS_NM
                        < via.copper_diameter_on(shared_layer).half_f64()
                    {
                        let is_thermal = exposed_thermal_pads[pi];
                        if !board.allows_via_in_pad(pad, is_thermal, Some(via)) {
                            item_violations.push((
                                pi_u32,
                                DrcViolation {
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
                                },
                            ));
                        } else if board.rules.via_in_pad == ViaInPadPolicy::AllowAll
                            && !is_thermal
                            && is_via_in_pad_solder_wicking_risk(
                                board,
                                pad,
                                via,
                                top_layer,
                                bottom_layer,
                            )
                        {
                            item_violations.push((
                                pi_u32,
                                DrcViolation {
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
                                },
                            ));
                        }
                    }
                }
                return;
            }

            let via_r = via.diameter.half_f64();
            let copper_req = board.effective_pad_clearance(pad, Some(via.net)).0 as f64;
            let both_flashed_layer = valid_layers.iter().copied().find(|&l| {
                via_has_flashed_ring(via, l)
                    && pad.layers.contains(l)
                    && !is_barrel_only_on_layer(pad, l)
            });
            let pad_flashed_via_barrel_layer = valid_layers.iter().copied().find(|&l| {
                via.spans_layer(l)
                    && !via_has_flashed_ring(via, l)
                    && pad.layers.contains(l)
                    && !is_barrel_only_on_layer(pad, l)
            });

            if let Some(shared_layer) = both_flashed_layer {
                // Flashed via and flashed pad with copper ring (SMD or flashed THT).
                let cp = point_to_pad_closest_nm(via.position, pad);
                let actual_cu = cp.distance_nm - via_r;
                if actual_cu + CLEARANCE_EPS_NM < copper_req {
                    item_violations.push((
                        pi_u32,
                        DrcViolation {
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
                        },
                    ));
                }
                if min_hole_clr_f64 > 0.0 {
                    // Check both via.drill <-> pad.copper and (if drilled) via.copper <-> pad.drill.
                    let mut best_hole = cp.distance_nm - via.drill.half_f64();
                    let mut best_loc = cp.midpoint();
                    if let Some((sep_pad_drill, drill_loc)) =
                        point_to_pad_drill_clearance(via.position, via_r, pad)
                        && sep_pad_drill < best_hole
                    {
                        best_hole = sep_pad_drill;
                        best_loc = drill_loc;
                    }
                    if best_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        item_violations.push((
                            pi_u32,
                            DrcViolation {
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
                            },
                        ));
                    }
                }
            } else {
                // Disjoint flashed layers or barrel-only features: check unflashed via barrel vs
                // flashed pad copper, AND (independently) flashed via copper vs pad drill barrel
                // when both occur on distinct layers so neither side is skipped.
                let mut checked_pad_flashed = false;
                if let Some(shared_layer) = pad_flashed_via_barrel_layer {
                    checked_pad_flashed = true;
                    let cp = point_to_pad_closest_nm(via.position, pad);
                    let actual = cp.distance_nm - via.drill.half_f64();
                    push_barrel_only_clearance(
                        pi_u32,
                        actual,
                        copper_req,
                        min_hole_clr_f64,
                        shared_layer,
                        format!("via#{vi}({})", via.net),
                        &pad.name,
                        cp.midpoint(),
                        &mut item_violations,
                    );
                }
                if let Some(report_layer) = widest_via_layer(via, valid_layers, |l| {
                    !checked_pad_flashed || via_has_flashed_ring(via, l)
                }) && let Some((actual, loc)) = point_to_pad_drill_clearance(
                    via.position,
                    via.copper_diameter_on(report_layer).half_f64(),
                    pad,
                ) {
                    push_barrel_only_clearance(
                        pi_u32,
                        actual,
                        copper_req,
                        min_hole_clr_f64,
                        report_layer,
                        format!("via#{vi}({})", via.net),
                        &pad.name,
                        loc,
                        &mut item_violations,
                    );
                }
            }
        });
        flush_sorted_violations(&mut item_violations, violations);

        via_tree_all.query(v_bb_clr, |vj_u32| {
            let vj = vj_u32 as usize;
            if vj <= vi {
                return;
            }
            let other = &solution.vias[vj];
            // 6b. Drill-to-drill check (DrillOverlap / HoleToHole) for ALL overlapping-span vias
            //     (same-net and different-net; disjoint Blind/Buried Via spans exempt).
            if via.spans_overlap(other) {
                let other_label = format!("via#{vj}({})", other.net);
                check_drill_pair(
                    vj_u32,
                    via.position,
                    via.drill,
                    other.position,
                    other.drill,
                    min_hole_to_hole,
                    format!("via#{vi}({})", via.net),
                    other_label.clone(),
                    &other_label,
                    &mut item_violations,
                );
            }

            if via.net == other.net {
                return;
            }
            let mut best_shared: Option<(LayerId, f64, f64)> = None;
            let mut via_flashed_any = false;
            let mut other_flashed_any = false;
            for &l in valid_layers {
                if via.spans_layer(l) && other.spans_layer(l) {
                    let vf = via_has_flashed_ring(via, l);
                    let of = via_has_flashed_ring(other, l);
                    via_flashed_any |= vf;
                    other_flashed_any |= of;
                    let ra = if vf {
                        via.diameter.half_f64()
                    } else {
                        via.drill.half_f64()
                    };
                    let rb = if of {
                        other.diameter.half_f64()
                    } else {
                        other.drill.half_f64()
                    };
                    if best_shared.is_none_or(|(_, ba, bb)| (ra + rb) > (ba + bb)) {
                        best_shared = Some((l, ra, rb));
                    }
                }
            }
            if let Some((shared_layer, best_ra, best_rb)) = best_shared {
                let req = net_index
                    .effective_clearance(Some(via.net), Some(other.net))
                    .0 as f64;
                let center_dist = via.position.distance_nm(other.position);
                let loc = Point::nm(
                    via.position.x.0.midpoint(other.position.x.0),
                    via.position.y.0.midpoint(other.position.y.0),
                );
                if !via_flashed_any || !other_flashed_any {
                    let actual = center_dist - best_ra - best_rb;
                    push_barrel_only_item_clearance(
                        vj_u32,
                        actual,
                        req,
                        min_hole_clr_f64,
                        shared_layer,
                        || format!("via#{vi}({})", via.net),
                        || format!("via#{vj}({})", other.net),
                        || format!("via#{vj}({})", other.net),
                        loc,
                        &mut item_violations,
                    );
                } else {
                    let actual = center_dist - best_ra - best_rb;
                    if actual + CLEARANCE_EPS_NM < req {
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
                    if min_hole_clr_f64 > 0.0 {
                        let sep_ab = center_dist - via.drill.half_f64() - other.diameter.half_f64();
                        let sep_ba = center_dist - other.drill.half_f64() - via.diameter.half_f64();
                        let best_hole = sep_ab.min(sep_ba);
                        if best_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                            item_violations.push((
                                vj_u32,
                                DrcViolation {
                                    severity: Severity::Error,
                                    kind: ViolationKind::HoleClearance {
                                        actual_nm: best_hole.round() as i64,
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
                                        best_hole / 1e6,
                                        min_hole_clr_f64 / 1e6,
                                        shared_layer
                                    ),
                                },
                            ));
                        }
                    }
                }
            }
        });
        flush_sorted_violations(&mut item_violations, violations);

        // 6c. Via-to-CopperGraphic clearances & Hole-to-Copper clearances (all spanned layers).
        if !board.copper_graphics.is_empty() {
            let copper_req_nm = net_index.effective_clearance(Some(via.net), None);
            let copper_req = copper_req_nm.0 as f64;
            let via_r = via.diameter.half_f64();
            let via_drill_r = via.drill.half_f64();
            let max_q = copper_req_nm.max(min_hole_clr).0.max(0);
            let v_bb_cg = via_bboxes[vi].expand(Nm(max_q + 2));
            let poly_thresh = (via_r + copper_req)
                .max(via_drill_r + min_hole_clr_f64)
                .max(0.0);
            for (l_idx, &lid) in valid_layers.iter().enumerate() {
                if !via.spans_layer(lid) {
                    continue;
                }
                copper_graphic_trees[l_idx].query(v_bb_cg, |cgi_u32| {
                    let cgi = cgi_u32 as usize;
                    let cg = &board.copper_graphics[cgi];
                    let (actual_cu, actual_hole, loc) = match &cg.shape {
                        CopperGraphicShape::Segment { start, end, width } => {
                            let cp = point_to_segment_closest_nm(
                                via.position,
                                Segment::new(*start, *end),
                            );
                            let cg_half = width.half_f64();
                            (
                                cp.distance_nm - via_r - cg_half,
                                cp.distance_nm - via_drill_r - cg_half,
                                cp.midpoint(),
                            )
                        }
                        CopperGraphicShape::Polygon(_) => {
                            let Some(ipoly) = copper_graphic_indexed[cgi].as_ref() else {
                                return;
                            };
                            let Some(cp) = point_to_indexed_polygon_closest_within_nm(
                                via.position,
                                ipoly,
                                poly_thresh,
                            ) else {
                                return;
                            };
                            (
                                cp.distance_nm - via_r,
                                cp.distance_nm - via_drill_r,
                                cp.midpoint(),
                            )
                        }
                    };
                    if actual_cu + CLEARANCE_EPS_NM < copper_req {
                        item_violations.push((
                            cgi_u32,
                            DrcViolation {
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
                            },
                        ));
                    }
                    if min_hole_clr_f64 > 0.0 && actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        item_violations.push((
                            cgi_u32,
                            DrcViolation {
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
                            },
                        ));
                    }
                });
                flush_sorted_violations(&mut item_violations, violations);
            }
        }
    }

    LayerFeatureTrees {
        track_trees,
        pad_trees,
        via_trees,
    }
}
