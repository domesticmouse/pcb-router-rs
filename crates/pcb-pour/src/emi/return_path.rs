//! Pass 1 EMI stitching: **Return-Path Vias** near layer-transitioning signal **Through-Vias**.

use std::f64::consts::PI;

use pcb_core::distance::point_to_segment_distance_nm;
use pcb_core::{Board, LayerId, NetId, Point, Track};
use rustc_hash::FxHashMap;

use super::index::{LayerMask, NetPourIndex, has_same_net_contact_within};
use super::{EmiContext, EmiPassKind, EmiPassState, budget_exhausted};
use crate::config::ReturnPathStitchConfig;
use crate::legality::LEGAL_SAFETY_EPS_NM;
use crate::stitch::make_through_via;

/// Contact epsilon (in nm) for checking whether a track connects to a signal **Through-Via**.
const TRACK_VIA_CONTACT_EPS_NM: f64 = 16.0;

/// Radial ring step (in nm) used when searching for the closest legal **Return-Path Via** site.
const RETURN_PATH_RING_STEP_NM: i64 = 100_000;

/// Angular samples per concentric ring during **Return-Path Via** placement.
const RETURN_PATH_ANGLE_SAMPLES: usize = 32;

// =============================================================================
// Pass 1: Return-Path Vias
// =============================================================================

/// Compute the adjacent reference pour layer(s) of `ref_net` for signal layer at stackup
/// index `sig_idx` near `pos` (within `search_margin_nm`).
pub(super) fn adjacent_reference_layers(
    board: &Board,
    pour_index: &NetPourIndex<'_>,
    ref_net: NetId,
    sig_idx: usize,
    pos: Point,
    search_margin_nm: i64,
) -> Vec<LayerId> {
    let n = board.layers.len();
    let mut immediate = Vec::new();
    if sig_idx > 0 {
        let l = board.layers[sig_idx - 1].id;
        if pour_index.has_pour_near_on_layer(ref_net, l, pos, search_margin_nm) {
            immediate.push(l);
        }
    }
    if sig_idx + 1 < n {
        let l = board.layers[sig_idx + 1].id;
        if pour_index.has_pour_near_on_layer(ref_net, l, pos, search_margin_nm) {
            immediate.push(l);
        }
    }
    if !immediate.is_empty() {
        return immediate;
    }

    // Coplanar reference pour on the signal layer itself (e.g., B.Cu GND pour when In2.Cu
    // is a foreign power plane).
    let self_layer = board.layers[sig_idx].id;
    if pour_index.has_pour_near_on_layer(ref_net, self_layer, pos, search_margin_nm) {
        return vec![self_layer];
    }

    // Fallback: nearest stackup layer(s) carrying `ref_net` pour near `pos`.
    let mut best_dist = usize::MAX;
    let mut nearest = Vec::new();
    for (idx, layer) in board.layers.iter().enumerate() {
        if idx == sig_idx {
            continue;
        }
        if !pour_index.has_pour_near_on_layer(ref_net, layer.id, pos, search_margin_nm) {
            continue;
        }
        let d = idx.abs_diff(sig_idx);
        if d < best_dist {
            best_dist = d;
            nearest.clear();
            nearest.push(layer.id);
        } else if d == best_dist {
            nearest.push(layer.id);
        }
    }
    nearest
}

pub(super) fn run_return_path_pass(
    ctx: &EmiContext<'_>,
    rp_cfg: &ReturnPathStitchConfig,
    pass_state: &mut EmiPassState,
) {
    let EmiContext {
        board,
        tracks,
        target_nets,
        pour_index,
        power_web_index,
        legality,
        config: emi_cfg,
        ..
    } = *ctx;
    if rp_cfg.max_distance.0 <= 0 {
        return;
    }
    let (Some(top_layer), Some(bottom_layer)) = (board.top_layer(), board.bottom_layer()) else {
        return;
    };

    // Index tracks by net for fast lookup of tracks touching each signal Through-Via.
    let mut tracks_by_net: FxHashMap<NetId, Vec<&Track>> = FxHashMap::default();
    for tr in tracks {
        tracks_by_net.entry(tr.net).or_default().push(tr);
    }

    struct ReturnPathTask {
        sig_pos: Point,
        sig_net: NetId,
        sig_copper_r: i64,
        ref_net: NetId,
        ref_mask_a: LayerMask,
        ref_mask_b: LayerMask,
    }

    let mut tasks: Vec<ReturnPathTask> = Vec::new();
    let max_dist = rp_cfg.max_distance.0;

    // Examine all baseline signal Through-Vias (before EMI vias are added).
    for via in &pass_state.vias[..pass_state.base_vias_len] {
        // Must be a full-stackup Through-Via (normalizing reversed start_layer = bottom spans).
        if !via.is_through(top_layer, bottom_layer) {
            continue;
        }
        let Some(net_tracks) = tracks_by_net.get(&via.net) else {
            continue;
        };

        let via_r = via.diameter.max(via.drill).half_f64();
        let mut connected_layers: Vec<LayerId> = Vec::new();
        for tr in net_tracks {
            if !via.spans_layer(tr.layer) {
                continue;
            }
            let contact_r = via_r + tr.width.half_f64() + TRACK_VIA_CONTACT_EPS_NM;
            if point_to_segment_distance_nm(via.position, tr.segment()) <= contact_r
                && !connected_layers.contains(&tr.layer)
            {
                connected_layers.push(tr.layer);
            }
        }
        let sig_copper_r = (via.diameter.max(via.drill).0 + 1) / 2;

        for &ref_net in target_nets {
            if ref_net == via.net {
                continue;
            }
            // Check whether any pair of connected track layers references disjoint `ref_net`
            // pours/planes (ADR-0010 topological layer-transition filter).
            let mut found_pair: Option<(Vec<LayerId>, Vec<LayerId>)> = None;
            let mut remaining = connected_layers.as_slice();
            'pairs: while let Some((&layer_a, rest)) = remaining.split_first() {
                remaining = rest;
                let Some(idx_a) = pour_index.layer_index(layer_a) else {
                    continue;
                };
                let refs_a = adjacent_reference_layers(
                    board,
                    pour_index,
                    ref_net,
                    idx_a,
                    via.position,
                    max_dist,
                );
                if refs_a.is_empty() {
                    continue;
                }
                for &layer_b in rest {
                    let Some(idx_b) = pour_index.layer_index(layer_b) else {
                        continue;
                    };
                    let refs_b = adjacent_reference_layers(
                        board,
                        pour_index,
                        ref_net,
                        idx_b,
                        via.position,
                        max_dist,
                    );
                    if refs_b.is_empty() {
                        continue;
                    }
                    let disjoint = refs_a.iter().all(|la| !refs_b.contains(la));
                    if disjoint {
                        found_pair = Some((refs_a, refs_b));
                        break 'pairs;
                    }
                }
            }

            if let Some((ref_layers_a, ref_layers_b)) = found_pair {
                let mut ref_mask_a = LayerMask::default();
                for l in ref_layers_a {
                    if let Some(idx) = pour_index.layer_index(l) {
                        ref_mask_a.insert(idx);
                    }
                }
                let mut ref_mask_b = LayerMask::default();
                for l in ref_layers_b {
                    if let Some(idx) = pour_index.layer_index(l) {
                        ref_mask_b.insert(idx);
                    }
                }
                tasks.push(ReturnPathTask {
                    sig_pos: via.position,
                    sig_net: via.net,
                    sig_copper_r,
                    ref_net,
                    ref_mask_a,
                    ref_mask_b,
                });
            }
        }
    }

    // Deterministic `(x, y, net_id)` order (ADR-0010).
    tasks.sort_by_key(|t| (t.sig_pos.x, t.sig_pos.y, t.ref_net, t.sig_net));

    let extra = emi_cfg.extra_clearance.0.max(0);
    let max_dist_f = max_dist as f64;
    let mut placed = 0usize;

    for task in tasks {
        if budget_exhausted(placed, rp_cfg.max_vias)
            || budget_exhausted(pass_state.newly_placed.len(), emi_cfg.max_vias)
        {
            break;
        }

        // Greedy cluster sharing & deduplication: satisfied only if a nearby same-net via or THT
        // pad makes live-pour Electrical Contact with >= 1 layer in `ref_mask_a` AND >= 1 in
        // `ref_mask_b`.
        if has_same_net_contact_within(
            board,
            task.ref_net,
            task.sig_pos,
            &pass_state.vias,
            legality,
            &pass_state.dynamic,
            &pass_state.contact_masks,
            max_dist_f + 1.0,
            |m| m.intersects(&task.ref_mask_a) && m.intersects(&task.ref_mask_b),
        ) {
            continue;
        }

        let cand_copper_r = crate::geom::effective_via_copper_radius_nm(board, task.ref_net);
        let eff_clr = legality
            .net_clearances()
            .effective_clearance(Some(task.ref_net), Some(task.sig_net))
            .0
            .max(0);
        let r_min = cand_copper_r
            .saturating_add(task.sig_copper_r)
            .saturating_add(eff_clr)
            .saturating_add(extra)
            .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64)
            .max(1);

        if r_min > max_dist {
            continue;
        }

        // Concentric ring search from `r_min` to `max_dist` for the closest legal companion via.
        let mut best_pt: Option<(Point, f64, LayerMask)> = None;
        let mut radii: Vec<i64> = (r_min..max_dist)
            .step_by(RETURN_PATH_RING_STEP_NM as usize)
            .collect();
        radii.push(max_dist);
        for r in radii {
            let rf = r as f64;
            for k in 0..RETURN_PATH_ANGLE_SAMPLES {
                let angle = (k as f64) * (2.0 * PI / RETURN_PATH_ANGLE_SAMPLES as f64);
                let pt = Point::nm(
                    task.sig_pos
                        .x
                        .0
                        .saturating_add((rf * angle.cos()).round() as i64),
                    task.sig_pos
                        .y
                        .0
                        .saturating_add((rf * angle.sin()).round() as i64),
                );
                let d = pt.distance_nm(task.sig_pos);
                if d > max_dist_f {
                    continue;
                }

                // Must stitch at least one layer from `ref_layers_a` and one from `ref_layers_b`.
                let pt_mask = pour_index.covered_layer_mask(task.ref_net, pt);
                if !pt_mask.intersects(&task.ref_mask_a) || !pt_mask.intersects(&task.ref_mask_b) {
                    continue;
                }

                if !legality.is_via_legal_indexed(
                    board,
                    task.ref_net,
                    pt,
                    crate::legality::IndexedCopperView {
                        tracks,
                        vias: &pass_state.vias,
                        dynamic: &pass_state.dynamic,
                    },
                    extra,
                ) {
                    continue;
                }
                if !power_web_index.is_safe(
                    board,
                    task.ref_net,
                    pt,
                    &pass_state.vias,
                    pass_state.base_vias_len,
                    legality,
                    &pass_state.dynamic,
                ) {
                    continue;
                }

                let is_better = match best_pt {
                    None => true,
                    Some((bp, bd, _)) => {
                        d.total_cmp(&bd)
                            .then_with(|| (pt.x, pt.y).cmp(&(bp.x, bp.y)))
                            == std::cmp::Ordering::Less
                    }
                };
                if is_better {
                    best_pt = Some((pt, d, pt_mask));
                }
            }

            if best_pt.is_some() {
                break;
            }
        }

        if let Some((pt, _, pt_mask)) = best_pt
            && let Some(via) = make_through_via(board, task.ref_net, pt)
        {
            pass_state.record_via(via, pt_mask, EmiPassKind::ReturnPath);
            placed += 1;
        }
    }
}
