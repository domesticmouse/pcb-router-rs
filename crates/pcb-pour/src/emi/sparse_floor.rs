//! Pass 4 EMI stitching: sparse-board **Stitching Via** floor (ADR-0010).
//!
//! Ensures every eligible multi-layer poured net has at least `min_vias` cross-layer
//! **Through-Vias** whose live-pour **Electrical Contact** spans `>= 2` poured layers
//! (excluding **Through-Hole Pads (THT)**). Dense boards and `--emi-stitch` runs that
//! already meet the floor exit immediately with `0` extra vias and zero polygon work.

use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::{FilledZoneKind, NetId, Point, Rect};
use rustc_hash::FxHashMap;

use super::index::NetPourIndex;
use super::{EmiContext, EmiPassKind, EmiPassState, budget_exhausted};
use crate::config::SparseStitchFloorConfig;
use crate::geom::{
    circumscribed_circle, difference_with_contours, filled_polygon_to_int_shape, intersect_shapes,
    max_margin_interior_point, union_all_shapes,
};
use crate::legality::IndexedCopperView;
use crate::stitch::{legal_via_region_for_area, make_through_via};
use crate::{PourError, PourResult};

/// Cap on per-net candidate rejections (e.g. from `extra_clearance` or foreign **Power Layer**
/// **Anti-Pad** web checks) to guarantee bounded execution.
const MAX_SPARSE_FLOOR_REJECTS: usize = 32;

type LayerShapeList = Vec<(IntShapes<i64>, Rect)>;

/// Compute the ordered list of spacing tiers to try for a net:
/// 1. `Some(min_spacing)` (when `min_spacing > drill_overlap_r`)
/// 2. `Some(min_spacing / 2)` (when `min_spacing / 2 > drill_overlap_r`)
/// 3. `None` (unconstrained legal overlap, bounded only by `drill_overlap_r`)
pub(super) fn spacing_tiers(min_spacing_nm: i64, drill_overlap_r: i64) -> Vec<Option<i64>> {
    let mut tiers = Vec::with_capacity(3);
    if min_spacing_nm > drill_overlap_r {
        tiers.push(Some(min_spacing_nm));
        let half = min_spacing_nm / 2;
        if half > drill_overlap_r {
            tiers.push(Some(half));
        }
    }
    tiers.push(None);
    tiers
}

/// Compute the union of pairwise overlapping poured regions across distinct layers of `net_id`.
pub(super) fn net_pairwise_overlap_area(
    pour: &PourResult,
    pour_index: &NetPourIndex<'_>,
    net_id: NetId,
) -> IntShapes<i64> {
    let mut by_layer_map: FxHashMap<usize, LayerShapeList> = FxHashMap::default();
    for zone in &pour.zones {
        if zone.kind != FilledZoneKind::Pour || zone.net != net_id {
            continue;
        }
        let Some(layer_idx) = pour_index.layer_index(zone.layer) else {
            continue;
        };
        let entry = by_layer_map.entry(layer_idx).or_default();
        for poly in &zone.polygons {
            if let (Some(sh), Some(bb)) = (filled_polygon_to_int_shape(poly), poly.bbox()) {
                entry.push((vec![sh], bb));
            }
        }
    }
    let mut by_layer: Vec<(usize, LayerShapeList)> = by_layer_map.into_iter().collect();
    by_layer.sort_by_key(|(idx, _)| *idx);

    let mut raw_overlaps: Vec<IntShapes<i64>> = Vec::new();
    let mut remaining = by_layer.as_slice();
    while let Some(((_, shapes_a), rest)) = remaining.split_first() {
        remaining = rest;
        for (_, shapes_b) in rest {
            for (sh_a, bb_a) in shapes_a {
                for (sh_b, bb_b) in shapes_b {
                    if !bb_a.intersects(*bb_b) {
                        continue;
                    }
                    let ov = intersect_shapes(sh_a, sh_b);
                    if !ov.is_empty() {
                        raw_overlaps.push(ov);
                    }
                }
            }
        }
    }

    if raw_overlaps.is_empty() {
        return Vec::new();
    }
    union_all_shapes(&raw_overlaps)
}

pub(super) fn run_sparse_floor_pass(
    ctx: &EmiContext<'_>,
    floor_cfg: &SparseStitchFloorConfig,
    pass_state: &mut EmiPassState,
) -> Result<(), PourError> {
    if floor_cfg.min_vias == 0 {
        return Ok(());
    }
    let EmiContext {
        board,
        pour,
        tracks,
        target_nets,
        pour_index,
        power_web_index,
        legality,
        via_substrate,
        config: emi_cfg,
    } = *ctx;

    let (Some(top_layer), Some(bottom_layer)) = (board.top_layer(), board.bottom_layer()) else {
        return Ok(());
    };
    if top_layer == bottom_layer {
        return Ok(());
    }

    let extra = emi_cfg.extra_clearance.0.max(0);

    for &net_id in target_nets {
        if budget_exhausted(pass_state.newly_placed.len(), emi_cfg.max_vias) {
            break;
        }

        // Count existing same-net Through-Vias whose live-pour Electrical Contact spans >= 2
        // poured layers (baseline Phase A/B/C + earlier Stage 3b passes; excludes THT pads).
        let mut occupied_cross_vias: Vec<Point> = pass_state
            .vias
            .iter()
            .enumerate()
            .filter(|&(vi, via)| {
                via.net == net_id
                    && via.is_through(top_layer, bottom_layer)
                    && pass_state.contact_masks.via_masks[vi].count() >= 2
            })
            .map(|(_, via)| via.position)
            .collect();

        if occupied_cross_vias.len() >= floor_cfg.min_vias {
            continue;
        }

        let overlap_area = net_pairwise_overlap_area(pour, pour_index, net_id);
        if overlap_area.is_empty() {
            continue;
        }

        let mut base_legal = legal_via_region_for_area(
            board,
            net_id,
            &overlap_area,
            via_substrate,
            legality,
            &pass_state.dynamic,
            tracks,
            &pass_state.vias,
        )?;
        if base_legal.is_empty() {
            continue;
        }

        let drill_overlap_r = board
            .effective_via_drill(net_id)
            .0
            .saturating_add(board.rules.effective_min_hole_to_hole().0.max(0))
            .max(1);
        let reject_r = board
            .effective_via_diameter(net_id)
            .0
            .saturating_add(extra)
            .max(drill_overlap_r);

        let net_target = match emi_cfg.max_vias {
            Some(cap) => {
                let remaining_global = cap.saturating_sub(pass_state.newly_placed.len());
                floor_cfg
                    .min_vias
                    .min(occupied_cross_vias.len().saturating_add(remaining_global))
            }
            None => floor_cfg.min_vias,
        };

        let tiers = spacing_tiers(floor_cfg.min_spacing.0, drill_overlap_r);
        let mut reject_budget = 0..MAX_SPARSE_FLOOR_REJECTS;

        'tiers: for tier_spacing in tiers {
            let mut tier_region = if let Some(sp) = tier_spacing {
                if occupied_cross_vias.is_empty() {
                    base_legal.clone()
                } else {
                    let discs: Vec<IntContour<i64>> = occupied_cross_vias
                        .iter()
                        .map(|&p| circumscribed_circle(p, sp))
                        .collect();
                    difference_with_contours(&base_legal, &discs)
                }
            } else {
                base_legal.clone()
            };

            while let Some((pt, _margin)) = max_margin_interior_point(&tier_region) {
                let pt_mask = pour_index.covered_layer_mask(net_id, pt);
                let legal = pt_mask.count() >= 2
                    && legality.is_via_legal_indexed(
                        board,
                        net_id,
                        pt,
                        IndexedCopperView {
                            tracks,
                            vias: &pass_state.vias,
                            dynamic: &pass_state.dynamic,
                        },
                        extra,
                    )
                    && power_web_index.is_safe(
                        board,
                        net_id,
                        pt,
                        &pass_state.vias,
                        pass_state.base_vias_len,
                        legality,
                        &pass_state.dynamic,
                    );

                if legal && let Some(via) = make_through_via(board, net_id, pt) {
                    pass_state.record_via(via, pt_mask, EmiPassKind::SparseFloor);
                    occupied_cross_vias.push(pt);
                    if occupied_cross_vias.len() >= net_target {
                        break 'tiers;
                    }

                    let drill_disc = circumscribed_circle(pt, drill_overlap_r);
                    base_legal = difference_with_contours(&base_legal, &[drill_disc]);
                    let step_r = tier_spacing.unwrap_or(drill_overlap_r);
                    let tier_disc = circumscribed_circle(pt, step_r);
                    tier_region = difference_with_contours(&tier_region, &[tier_disc]);
                } else {
                    if reject_budget.next().is_none() {
                        break 'tiers;
                    }
                    let excl = circumscribed_circle(pt, reject_r);
                    base_legal = difference_with_contours(&base_legal, std::slice::from_ref(&excl));
                    tier_region = difference_with_contours(&tier_region, &[excl]);
                }
            }
        }
    }

    Ok(())
}
