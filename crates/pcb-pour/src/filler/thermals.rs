use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::{FilledPolygon, LayerId, NetId, Nm, Pad};

use super::{FillGroup, LayerFillContext};
use crate::geom::{
    IntBbox, circumscribed_pad_drill_halo, circumscribed_pad_halo_shapes, intersect_shapes,
    morphological_opening, thermal_spokes_for_pad, union_contours, union_shapes,
};
use crate::{IsolatedThermalIsland, PourError, StarvedThermalPad};

/// Shared read-only group geometry passed into thermal spoke resolution.
pub(super) struct ThermalGroupGeometry<'a> {
    pub(super) outline_shapes: &'a IntShapes<i64>,
    pub(super) legal_region: &'a IntShapes<i64>,
    pub(super) higher_priority_outlines: &'a [(NetId, IntShapes<i64>)],
}

/// Output of resolving **Thermal Relief** spokes for a single fill group.
pub(super) struct ThermalSpokeOutcome {
    pub(super) final_shapes: IntShapes<i64>,
    pub(super) starved_thermals: Vec<StarvedThermalPad>,
    pub(super) isolated_thermal_islands: Vec<IsolatedThermalIsland>,
}

/// Resolve 4-spoke **Thermal Relief** connections for `thermal_pads`, clip each spoke to
/// `geom.legal_region`, open for `min_thickness`, detect starved pads and pre-union isolated
/// thermal islands, and union surviving spokes into `main_pour`.
pub(super) fn resolve_thermal_spokes(
    ctx: &LayerFillContext<'_>,
    layer: LayerId,
    group: &FillGroup<'_>,
    geom: &ThermalGroupGeometry<'_>,
    main_pour: IntShapes<i64>,
    thermal_pads: &[&Pad],
) -> Result<ThermalSpokeOutcome, PourError> {
    if thermal_pads.is_empty() {
        return Ok(ThermalSpokeOutcome {
            final_shapes: main_pour,
            starved_thermals: Vec::new(),
            isolated_thermal_islands: Vec::new(),
        });
    }

    let required_spokes = group.outlines[0].effective_min_resolved_spokes(&ctx.board.rules);
    // Subtract 4 nm from `min_thickness` when opening individual clipped spokes so an
    // un-pinched spoke with `thermal_bridge_width == min_thickness` (including ±1 nm
    // integer rounding on 45° rotated spokes) survives erosion cleanly while any spoke
    // pinched below `min_thickness` is severed.
    let spoke_opening_thickness = Nm(group.min_thickness.0.saturating_sub(4));
    let mut group_starved_thermals: Vec<StarvedThermalPad> = Vec::new();

    // Pre-clip `legal_region` and `main_pour` once against the union of all thermal
    // pads' spoke bounding boxes (`pad_window`). Because every spoke lies strictly
    // inside `pad_window`, `spoke ∩ legal_region == spoke ∩ (legal_region ∩ pad_window)`
    // and `piece ∩ main_pour == piece ∩ (main_pour ∩ pad_window)`, reducing O(P * V)
    // full-board sweeps to 2 board sweeps + O(P) local sweeps.
    let mut pad_spokes: Vec<(&Pad, [IntContour<i64>; 4])> = Vec::with_capacity(thermal_pads.len());
    let mut pad_box_contours: Vec<IntContour<i64>> = Vec::with_capacity(thermal_pads.len());
    for &pad in thermal_pads {
        let raw_spokes = thermal_spokes_for_pad(
            pad,
            group.thermal_gap,
            group.thermal_bridge_width,
            group.min_thickness,
        );
        let mut pad_bb: Option<IntBbox> = None;
        for spoke in &raw_spokes {
            if let Some(sbb) = IntBbox::from_contour(spoke) {
                pad_bb = Some(match pad_bb {
                    Some(cur) => cur.union(sbb),
                    None => sbb,
                });
            }
        }
        if let Some(bb) = pad_bb
            && let Some(rect_c) = bb.expand(1_000).to_ccw_contour()
        {
            pad_box_contours.push(rect_c);
            pad_spokes.push((pad, raw_spokes));
        }
    }

    let mut valid_spoke_shapes: IntShapes<i64> = Vec::new();
    let mut pad_valid_spokes: Vec<(&Pad, IntBbox, Vec<IntShapes<i64>>)> = Vec::new();
    if !pad_box_contours.is_empty() {
        let pad_window = union_contours(&pad_box_contours);
        let local_legal = intersect_shapes(geom.legal_region, &pad_window);
        let local_pour = intersect_shapes(&main_pour, &pad_window);

        let local_legal_indexed: Vec<(IntBbox, usize)> = local_legal
            .iter()
            .enumerate()
            .filter_map(|(i, s)| IntBbox::from_shape(s).map(|bb| (bb, i)))
            .collect();
        let local_pour_indexed: Vec<(IntBbox, usize)> = local_pour
            .iter()
            .enumerate()
            .filter_map(|(i, s)| IntBbox::from_shape(s).map(|bb| (bb, i)))
            .collect();

        let mut nearby_legal: IntShapes<i64> = Vec::new();
        let mut nearby_pour: IntShapes<i64> = Vec::new();

        for (pad, raw_spokes) in pad_spokes {
            let mut pad_core: Option<IntShapes<i64>> = None;
            let mut resolved_spokes = 0u8;
            let mut this_pad_spokes: Vec<IntShapes<i64>> = Vec::new();
            let pad_rad =
                pad.rotation_rad() + crate::geom::default_thermal_spoke_angle_rad(&pad.shape);
            let (sin_p, cos_p) = pad_rad.sin_cos();
            let pad_center = pad.copper_center();
            let spoke_tip_r = pad_spoke_tip_radii(pad, group.thermal_gap, group.min_thickness);
            for (spoke_idx, spoke) in raw_spokes.into_iter().enumerate() {
                let Some(spoke_bb) = IntBbox::from_contour(&spoke) else {
                    continue;
                };
                nearby_legal.clear();
                for &(bb, idx) in &local_legal_indexed {
                    if bb.intersects(spoke_bb) {
                        nearby_legal.push(local_legal[idx].clone());
                    }
                }
                if nearby_legal.is_empty() {
                    continue;
                }
                let spoke_shapes: IntShapes<i64> = vec![vec![spoke]];
                let clipped = intersect_shapes(&spoke_shapes, &nearby_legal);
                if clipped.is_empty() {
                    continue;
                }
                let opened = morphological_opening(&clipped, spoke_opening_thickness)?;
                // `thermal_spokes_for_pad` emits spokes in `[+X, -X, +Y, -Y]` order.
                let (sin_d, cos_d, tip_r) = match spoke_idx {
                    0 => (sin_p, cos_p, spoke_tip_r[0]),
                    1 => (-sin_p, -cos_p, spoke_tip_r[1]),
                    2 => (cos_p, -sin_p, spoke_tip_r[2]),
                    _ => (-cos_p, sin_p, spoke_tip_r[3]),
                };
                let perp_x = -sin_d;
                let perp_y = cos_d;
                let spoke_w = group.thermal_bridge_width.max(group.min_thickness).0 as f64;
                let shift = ((spoke_w - (group.min_thickness.0 as f64)) * 0.5).max(0.0);
                let tip_cx = (pad_center.x.0 as f64) + tip_r * cos_d;
                let tip_cy = (pad_center.y.0 as f64) + tip_r * sin_d;
                let tip_in_pour = |pour_shapes: &IntShapes<i64>| -> bool {
                    let c = IntPoint::new(tip_cx.round() as i64, tip_cy.round() as i64);
                    if crate::geom::int_shapes_contains_point(pour_shapes, c) {
                        return true;
                    }
                    let p1 = IntPoint::new(
                        (tip_cx + perp_x * shift).round() as i64,
                        (tip_cy + perp_y * shift).round() as i64,
                    );
                    let p2 = IntPoint::new(
                        (tip_cx - perp_x * shift).round() as i64,
                        (tip_cy - perp_y * shift).round() as i64,
                    );
                    crate::geom::int_shapes_contains_point(pour_shapes, p1)
                        || crate::geom::int_shapes_contains_point(pour_shapes, p2)
                };
                let track_spokes = required_spokes != 0;
                let mut spoke_resolved = false;
                let mut this_spoke_pieces: IntShapes<i64> = Vec::new();
                for piece in opened {
                    let Some(piece_bb) = IntBbox::from_shape(&piece) else {
                        continue;
                    };
                    let single: IntShapes<i64> = vec![piece];
                    let core = pad_core.get_or_insert_with(|| build_pad_core_shapes(pad));
                    if intersect_shapes(&single, core).is_empty() {
                        continue;
                    }
                    nearby_pour.clear();
                    for &(bb, idx) in &local_pour_indexed {
                        if bb.intersects(piece_bb) {
                            nearby_pour.push(local_pour[idx].clone());
                        }
                    }
                    if nearby_pour.is_empty() {
                        continue;
                    }
                    let in_pour = intersect_shapes(&single, &nearby_pour);
                    if !in_pour.is_empty() && tip_in_pour(&nearby_pour) {
                        if track_spokes {
                            this_spoke_pieces.extend(single.iter().cloned());
                        }
                        valid_spoke_shapes.extend(single);
                        spoke_resolved = true;
                    }
                }
                if spoke_resolved {
                    resolved_spokes += 1;
                    if !this_spoke_pieces.is_empty() {
                        this_pad_spokes.push(this_spoke_pieces);
                    }
                }
            }

            if !this_pad_spokes.is_empty() {
                let mut union_bb: Option<IntBbox> = None;
                for sp in &this_pad_spokes {
                    if let Some(bb) = IntBbox::from_shapes(sp) {
                        union_bb = Some(match union_bb {
                            Some(cur) => cur.union(bb),
                            None => bb,
                        });
                    }
                }
                if let Some(sp_bb) = union_bb {
                    pad_valid_spokes.push((pad, sp_bb, this_pad_spokes));
                }
            }

            // Match `pcb-drc` and `kicad-cli 10.0.1` parity: report starved thermal relief only
            // for partially connected pads (`0 < resolved_spokes < required_spokes`). Zero-spoke
            // pads are either intentionally connected on another layer (e.g., an inner plane) or
            // truly isolated (handled by connectivity recovery and `ViolationKind::UnconnectedNet`).
            if resolved_spokes > 0 && resolved_spokes < required_spokes {
                let core = pad_core.get_or_insert_with(|| build_pad_core_shapes(pad));
                let overlaps_outline = !intersect_shapes(core, geom.outline_shapes).is_empty();
                let covered_by_higher_same_net =
                    geom.higher_priority_outlines
                        .iter()
                        .any(|(prev_net, prev_outline)| {
                            *prev_net == group.net
                                && !intersect_shapes(core, prev_outline).is_empty()
                        });
                if overlaps_outline && !covered_by_higher_same_net {
                    group_starved_thermals.push(StarvedThermalPad {
                        pad: pad.id,
                        layer,
                        net: group.net,
                        resolved_spokes,
                        required_spokes,
                    });
                }
            }
        }
    }

    let group_isolated_thermal_islands = if pad_valid_spokes.is_empty() {
        Vec::new()
    } else {
        collect_isolated_thermal_islands(ctx, group, layer, &main_pour, &pad_valid_spokes)
    };

    let final_shapes = if valid_spoke_shapes.is_empty() {
        main_pour
    } else {
        union_shapes(&main_pour, &valid_spoke_shapes)
    };

    Ok(ThermalSpokeOutcome {
        final_shapes,
        starved_thermals: group_starved_thermals,
        isolated_thermal_islands: group_isolated_thermal_islands,
    })
}

/// Detect pre-union `main_pour` islands that connect via thermal relief spokes to **only one**
/// same-net pad on `layer` and touch zero same-net vias, tracks, or other pads on `layer`,
/// **only** when that pad has fewer than `required_spokes` spokes into non-isolated pour shapes.
///
/// Must run *before* `union_shapes(&main_pour, &valid_spoke_shapes)` fuses separate islands
/// together through the pad's spoke cross; mirrors KiCad 10's `starved_thermal`
/// (`N spokes connected to isolated island`) check.
pub(super) fn collect_isolated_thermal_islands(
    ctx: &LayerFillContext<'_>,
    group: &FillGroup<'_>,
    layer: LayerId,
    main_pour: &IntShapes<i64>,
    pad_valid_spokes: &[(&Pad, IntBbox, Vec<IntShapes<i64>>)],
) -> Vec<IsolatedThermalIsland> {
    let board = ctx.board;
    let net_id = group.net;
    let required_spokes = group.outlines[0].effective_min_resolved_spokes(&board.rules);
    let eps = Nm(crate::connectivity::CONTACT_EPS_NM.ceil() as i64);
    let mut is_isolated_shape = vec![false; main_pour.len()];
    let mut isolated_candidates: Vec<(usize, pcb_core::PadId, FilledPolygon)> = Vec::new();

    for (s_idx, shape) in main_pour.iter().enumerate() {
        let Some(sbb) = IntBbox::from_shape(shape) else {
            continue;
        };
        let shape_slice = std::slice::from_ref(shape);
        let mut touching_pad: Option<pcb_core::PadId> = None;
        let mut multi_pad = false;
        for (pad, sp_bb, sp_list) in pad_valid_spokes {
            if !sbb.intersects(*sp_bb) {
                continue;
            }
            if sp_list
                .iter()
                .any(|sp| !intersect_shapes(shape_slice, sp).is_empty())
            {
                if touching_pad.is_some() {
                    multi_pad = true;
                    break;
                }
                touching_pad = Some(pad.id);
            }
        }
        let Some(sole_pad_id) = touching_pad else {
            continue;
        };
        if multi_pad {
            continue;
        }
        // Only THT pads can be electrically live on another layer while sitting in an isolated
        // thermal island on `layer` (SMD pads in isolated islands are disconnected components
        // already handled by Phase A stitching and Tier 1-3 stranded-pad recovery).
        let is_tht = board
            .pads
            .iter()
            .find(|p| p.id == sole_pad_id)
            .is_some_and(|p| p.drill.is_some());
        if !is_tht {
            continue;
        }

        let Some(poly) = crate::geom::int_shape_to_filled_polygon(shape) else {
            continue;
        };
        let Some(poly_bb) = poly.bbox() else {
            continue;
        };
        let indexed = pcb_core::spatial::IndexedFilledPolygon::new(&poly);

        let has_via = ctx.vias.iter().any(|v| {
            let vbb = crate::connectivity::via_connectivity_bbox(v, eps);
            v.net == net_id
                && v.spans_layer(layer)
                && vbb.intersects(poly_bb)
                && crate::connectivity::via_touches_zone_poly(v, vbb, layer, &indexed)
        });
        if has_via {
            continue;
        }

        let has_track = ctx.tracks.iter().any(|t| {
            let tbb = pcb_core::connectivity::track_connectivity_bbox(t, eps);
            t.net == net_id
                && t.layer == layer
                && tbb.intersects(poly_bb)
                && pcb_core::connectivity::track_touches_zone_poly(t, tbb, layer, &indexed)
        });
        if has_track {
            continue;
        }

        let has_other_pad = board.pads.iter().any(|p| {
            if p.id == sole_pad_id || p.net != Some(net_id) || !p.layers.contains(layer) {
                return false;
            }
            let pbb = crate::connectivity::pad_connectivity_bbox(p, eps);
            pbb.intersects(poly_bb)
                && crate::connectivity::pad_touches_zone_poly(p, pbb, layer, &indexed)
        });
        if has_other_pad {
            continue;
        }

        is_isolated_shape[s_idx] = true;
        isolated_candidates.push((s_idx, sole_pad_id, poly));
    }

    if isolated_candidates.is_empty() {
        return Vec::new();
    }

    // Collect bboxes of non-isolated `main_pour` shapes once.
    let non_isolated: Vec<(IntBbox, usize)> = main_pour
        .iter()
        .enumerate()
        .filter(|(idx, _)| !is_isolated_shape[*idx])
        .filter_map(|(idx, s)| IntBbox::from_shape(s).map(|bb| (bb, idx)))
        .collect();

    // Only emit isolated thermal islands for pads that lack `required_spokes` spokes into
    // non-isolated copper (matching KiCad 10's `starved_thermal` gating).
    let mut out = Vec::new();
    for (_s_idx, sole_pad_id, poly) in isolated_candidates {
        let non_isolated_spokes = pad_valid_spokes
            .iter()
            .find(|(p, _, _)| p.id == sole_pad_id)
            .map(|(_, sp_bb, sp_list)| {
                let mut count = 0u8;
                for sp in sp_list {
                    let touches_non_iso = non_isolated.iter().any(|&(nbb, n_idx)| {
                        nbb.intersects(*sp_bb)
                            && !intersect_shapes(std::slice::from_ref(&main_pour[n_idx]), sp)
                                .is_empty()
                    });
                    if touches_non_iso {
                        count += 1;
                    }
                }
                count
            })
            .unwrap_or(0);
        if non_isolated_spokes < required_spokes {
            out.push(IsolatedThermalIsland {
                net: net_id,
                layer,
                pad: sole_pad_id,
                polygon: poly,
            });
        }
    }
    out
}

/// Centerline tip radius `[+X, -X, +Y, -Y]` just outside the thermal relief gap (`gap + overlap/2`).
pub(super) fn pad_spoke_tip_radii(pad: &Pad, thermal_gap: Nm, min_thickness: Nm) -> [f64; 4] {
    let (neg_x, pos_x, neg_y, pos_y) = crate::geom::pad_local_half_extents(&pad.shape);
    let (drill_hx, drill_hy) = match pad.drill {
        Some(pcb_core::DrillShape::Circle(d)) => {
            let r = crate::geom::ceil_half_i64(d.0) as f64;
            (r, r)
        }
        Some(pcb_core::DrillShape::Oval { width, height }) => (
            crate::geom::ceil_half_i64(width.0) as f64,
            crate::geom::ceil_half_i64(height.0) as f64,
        ),
        None => (0.0, 0.0),
    };
    let gap_circ =
        crate::geom::circumscribed_radius(thermal_gap.0.max(0), crate::geom::CIRCLE_SIDES) as f64;
    let tip_overlap = (((min_thickness.0 / 2).max(50_000)) as f64) * 0.95;
    [
        pos_x.max(drill_hx) + gap_circ + tip_overlap,
        neg_x.max(drill_hx) + gap_circ + tip_overlap,
        pos_y.max(drill_hy) + gap_circ + tip_overlap,
        neg_y.max(drill_hy) + gap_circ + tip_overlap,
    ]
}

fn build_pad_core_shapes(pad: &Pad) -> IntShapes<i64> {
    let mut base = circumscribed_pad_halo_shapes(pad, 0).unwrap_or_default();
    if let Some(drill) = pad.drill {
        let drill_shapes = vec![vec![circumscribed_pad_drill_halo(pad, drill, 0)]];
        base = union_shapes(&base, &drill_shapes);
    }
    base
}
