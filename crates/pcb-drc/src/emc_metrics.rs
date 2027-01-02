//! Deterministic in-repo EMC & routing quality metrics computed inside `pcb-drc`
//! without emitting additional `DrcViolation` warnings (ADR-0022).

use std::ops::ControlFlow;

use pcb_core::connectivity::{
    CONTACT_EPS_NM, pad_connectivity_bbox, pad_touches_zone_poly, via_connectivity_bbox,
    via_touches_zone_poly,
};
use pcb_core::distance::{point_to_segment_distance_nm, segment_to_segment_distance_nm};
use pcb_core::{FilledZoneKind, LayerId, LayerRole, NetId, Nm, Point, Track};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::spatial::IndexedZonePoly;
use crate::{DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, ViolationKind};

/// Minimum `|u · v|` cosine threshold for same-layer parallel segment detection (`XT-001`).
const PARALLEL_COS_THRESHOLD: f64 = 0.999;
/// Edge-to-Edge Clearance multiplier below which parallel segments count as close (`XT-001`).
const CLOSE_PARALLEL_CLEARANCE_FACTOR: f64 = 1.25;
/// Minimum cumulative overlap length (4.0 mm) for a `(net_a, net_b, layer)` pair to count (`XT-001`).
const CLOSE_PARALLEL_MIN_RUN_NM: f64 = 4_000_000.0;
/// Maximum Centerline Distance (2.0 mm) for return-path reference pour proximity and coverage (`RP-001`).
const RETURN_PATH_MAX_DIST_NM: i64 = 2_000_000;
/// Contact epsilon (in nm) matching `pcb-pour/src/emi/return_path.rs` for track-to-via contact.
const TRACK_VIA_CONTACT_EPS_NM: f64 = 16.0;

/// Compact copper-layer bitset indexed by board stackup slot (`0..256`).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
struct LayerMask([u64; 4]);

impl LayerMask {
    #[inline]
    fn insert(&mut self, layer_slot: usize) {
        self.0[layer_slot >> 6] |= 1u64 << (layer_slot & 63);
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.0 == [0; 4]
    }

    #[inline]
    fn count(&self) -> usize {
        self.0.iter().map(|w| w.count_ones() as usize).sum()
    }

    #[inline]
    fn intersects(&self, other: &Self) -> bool {
        self.0
            .iter()
            .zip(other.0.iter())
            .any(|(&a, &b)| (a & b) != 0)
    }
}

/// Bundle of the five metric-only EMC & routing quality indicators surfaced on `RouteMetrics`.
pub(crate) struct EmcQualityMetrics {
    pub(crate) reference_plane_voids: usize,
    pub(crate) min_zone_fill_ratio: Option<f64>,
    pub(crate) close_parallel_run_mm: f64,
    pub(crate) return_path_coverage_pct: Option<f64>,
    pub(crate) min_poured_net_stitching_vias: Option<usize>,
}

pub(crate) fn compute_emc_quality_metrics(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    violations: &[DrcViolation],
) -> EmcQualityMetrics {
    let reference_plane_voids = violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
        .count();

    let min_zone_fill_ratio = compute_min_zone_fill_ratio(ctx);
    let close_parallel_run_mm = compute_close_parallel_run_mm(ctx, feature_trees);
    let (return_path_coverage_pct, min_poured_net_stitching_vias) =
        compute_return_path_and_stitching_metrics(ctx, indexed_zones);

    EmcQualityMetrics {
        reference_plane_voids,
        min_zone_fill_ratio,
        close_parallel_run_mm,
        return_path_coverage_pct,
        min_poured_net_stitching_vias,
    }
}

/// `GP-004`: Minimum `(filled_area / outline_area).clamp(0.0, 1.0)` across all `(net, layer)` pairs
/// declaring at least one positive-area **Zone Outline** in `board.zones`, strictly excluding
/// **Teardrops**.
fn compute_min_zone_fill_ratio(ctx: &DrcContext<'_>) -> Option<f64> {
    let mut outline_twice_area: FxHashMap<(NetId, LayerId), u128> = FxHashMap::default();
    for zo in &ctx.board.zones {
        if ctx.layer_slot_by_id[zo.layer.0 as usize] == INVALID_LAYER_SLOT {
            continue;
        }
        let twice = zo.outline.twice_signed_area_i128().unsigned_abs();
        if twice == 0 {
            continue;
        }
        *outline_twice_area.entry((zo.net, zo.layer)).or_insert(0) += twice;
    }
    if outline_twice_area.is_empty() {
        return None;
    }

    let mut filled_area: FxHashMap<(NetId, LayerId), u128> = FxHashMap::default();
    for fz in &ctx.solution.zones {
        if fz.kind != FilledZoneKind::Pour {
            continue;
        }
        let key = (fz.net, fz.layer);
        if !outline_twice_area.contains_key(&key) {
            continue;
        }
        let sum: u128 = fz
            .polygons
            .iter()
            .filter(|p| p.is_valid())
            .map(pcb_core::FilledPolygon::area_nm2)
            .sum();
        *filled_area.entry(key).or_insert(0) += sum;
    }

    let mut min_ratio = 1.0_f64;
    for (key, twice_outline) in outline_twice_area {
        let filled = filled_area.get(&key).copied().unwrap_or(0);
        let ratio = ((filled as f64) / (twice_outline as f64 * 0.5)).clamp(0.0, 1.0);
        min_ratio = min_ratio.min(ratio);
    }
    Some(min_ratio)
}

#[inline]
fn is_parallel_cos(u: (f64, f64), v: (f64, f64)) -> bool {
    (u.0 * v.0 + u.1 * v.1).abs() >= PARALLEL_COS_THRESHOLD
}

/// `XT-001`: Cumulative same-layer parallel run length (in mm) across `Signal` and `Mixed` layers
/// for distinct non-poured net pairs (`net_a < net_b`) with `|u · v| >= 0.999` and
/// **Edge-to-Edge Clearance** `< 1.25 * pair_clearance`, coalescing 1D overlap intervals per
/// `(seg_a, net_b)` and summing `(net_a, net_b, layer)` pairs whose total overlap is `>= 4.0 mm`.
fn compute_close_parallel_run_mm(ctx: &DrcContext<'_>, feature_trees: &LayerFeatureTrees) -> f64 {
    let board = ctx.board;
    let solution = ctx.solution;

    let mut outline_poured_nets: FxHashSet<NetId> = FxHashSet::default();
    for zo in &board.zones {
        outline_poured_nets.insert(zo.net);
    }

    // Exempt complementary `(pos, neg)` legs of declared Differential Pairs from XT-001 (ADR 0025).
    let mut diff_pair_mates: FxHashSet<(NetId, NetId)> = FxHashSet::default();
    if !board.diff_pairs.is_empty() {
        diff_pair_mates.reserve(board.diff_pairs.len());
        for dp in &board.diff_pairs {
            let pair = if dp.pos <= dp.neg {
                (dp.pos, dp.neg)
            } else {
                (dp.neg, dp.pos)
            };
            diff_pair_mates.insert(pair);
        }
    }

    let mut max_net_clr_nm = ctx.net_index.clearance(None).0.max(0);
    for net in &board.nets {
        max_net_clr_nm = max_net_clr_nm.max(ctx.net_index.clearance(Some(net.id)).0.max(0));
    }
    let query_margin = Nm((CLOSE_PARALLEL_CLEARANCE_FACTOR * max_net_clr_nm as f64).ceil() as i64);

    let mut pair_run_nm: FxHashMap<(NetId, NetId, usize), f64> = FxHashMap::default();
    let mut intervals_by_net_b: FxHashMap<NetId, Vec<(f64, f64)>> = FxHashMap::default();

    for (ti, track_a) in solution.tracks.iter().enumerate() {
        if outline_poured_nets.contains(&track_a.net) {
            continue;
        }
        let l_slot = ctx.layer_slot_by_id[track_a.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let l_idx = l_slot as usize;
        if !matches!(
            board.layers[l_idx].role,
            LayerRole::Signal | LayerRole::Mixed
        ) {
            continue;
        }
        let len_a = track_a.length_nm();
        if len_a <= 0.0 {
            continue;
        }
        let ux = (track_a.end.x.0 - track_a.start.x.0) as f64 / len_a;
        let uy = (track_a.end.y.0 - track_a.start.y.0) as f64 / len_a;

        let query_bb = ctx.track_bboxes[ti].expand(query_margin);

        intervals_by_net_b.clear();
        let seg_a = track_a.segment();
        let half_w_a = track_a.width.half_f64();

        let _ = feature_trees.track_trees[l_idx].query_while(query_bb, |tj_u32| {
            let track_b = &solution.tracks[tj_u32 as usize];
            if track_b.net <= track_a.net || outline_poured_nets.contains(&track_b.net) {
                return ControlFlow::Continue(());
            }
            if !diff_pair_mates.is_empty() && diff_pair_mates.contains(&(track_a.net, track_b.net))
            {
                return ControlFlow::Continue(());
            }
            let len_b = track_b.length_nm();
            if len_b <= 0.0 {
                return ControlFlow::Continue(());
            }
            let vx = (track_b.end.x.0 - track_b.start.x.0) as f64 / len_b;
            let vy = (track_b.end.y.0 - track_b.start.y.0) as f64 / len_b;
            if !is_parallel_cos((ux, uy), (vx, vy)) {
                return ControlFlow::Continue(());
            }

            let t0 = (track_b.start.x.0 - track_a.start.x.0) as f64 * ux
                + (track_b.start.y.0 - track_a.start.y.0) as f64 * uy;
            let t1 = (track_b.end.x.0 - track_a.start.x.0) as f64 * ux
                + (track_b.end.y.0 - track_a.start.y.0) as f64 * uy;
            let lo = t0.min(t1).max(0.0);
            let hi = t0.max(t1).min(len_a);
            if hi <= lo {
                return ControlFlow::Continue(());
            }

            let pair_clr = ctx
                .net_index
                .effective_clearance_on_layer(Some(track_a.net), Some(track_b.net), track_a.layer)
                .0 as f64;
            let edge_clr = segment_to_segment_distance_nm(seg_a, track_b.segment())
                - half_w_a
                - track_b.width.half_f64();
            if edge_clr < CLOSE_PARALLEL_CLEARANCE_FACTOR * pair_clr {
                intervals_by_net_b
                    .entry(track_b.net)
                    .or_default()
                    .push((lo, hi));
            }
            ControlFlow::Continue(())
        });

        for (net_b, mut intervals) in intervals_by_net_b.drain() {
            if intervals.is_empty() {
                continue;
            }
            intervals.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            let mut merged_len_nm = 0.0;
            let (mut cur_lo, mut cur_hi) = intervals[0];
            for &(lo, hi) in &intervals[1..] {
                if lo <= cur_hi {
                    cur_hi = cur_hi.max(hi);
                } else {
                    merged_len_nm += cur_hi - cur_lo;
                    cur_lo = lo;
                    cur_hi = hi;
                }
            }
            merged_len_nm += cur_hi - cur_lo;
            *pair_run_nm
                .entry((track_a.net, net_b, l_idx))
                .or_insert(0.0) += merged_len_nm;
        }
    }

    // Use `.fold(0.0, ...)` rather than `.sum::<f64>()`, which returns `-0.0` on an empty iterator.
    let total_nm = pair_run_nm
        .values()
        .copied()
        .filter(|&run_nm| run_nm >= CLOSE_PARALLEL_MIN_RUN_NM)
        .fold(0.0_f64, |acc, run_nm| acc + run_nm);
    total_nm / 1_000_000.0
}

fn has_pour_near_on_slot(
    pours_by_slot: &FxHashMap<usize, Vec<usize>>,
    indexed_zones: &[IndexedZonePoly<'_>],
    layer_slot: usize,
    pos: Point,
    margin: Nm,
) -> bool {
    let Some(indices) = pours_by_slot.get(&layer_slot) else {
        return false;
    };
    indices
        .iter()
        .any(|&idx| indexed_zones[idx].bbox.expand(margin).contains_point(pos))
}

/// Exact 1:1 parity with `pcb-pour/src/emi/return_path.rs::adjacent_reference_layers`.
fn adjacent_reference_mask(
    layer_count: usize,
    pours_by_slot: &FxHashMap<usize, Vec<usize>>,
    indexed_zones: &[IndexedZonePoly<'_>],
    sig_idx: usize,
    pos: Point,
    margin: Nm,
) -> LayerMask {
    let mut immediate = LayerMask::default();
    if sig_idx > 0 && has_pour_near_on_slot(pours_by_slot, indexed_zones, sig_idx - 1, pos, margin)
    {
        immediate.insert(sig_idx - 1);
    }
    if has_pour_near_on_slot(pours_by_slot, indexed_zones, sig_idx + 1, pos, margin) {
        immediate.insert(sig_idx + 1);
    }
    if !immediate.is_empty() {
        return immediate;
    }

    if has_pour_near_on_slot(pours_by_slot, indexed_zones, sig_idx, pos, margin) {
        let mut coplanar = LayerMask::default();
        coplanar.insert(sig_idx);
        return coplanar;
    }

    let mut best_dist = usize::MAX;
    let mut nearest = LayerMask::default();
    for idx in 0..layer_count {
        if idx == sig_idx {
            continue;
        }
        if !has_pour_near_on_slot(pours_by_slot, indexed_zones, idx, pos, margin) {
            continue;
        }
        let d = idx.abs_diff(sig_idx);
        if d < best_dist {
            best_dist = d;
            nearest = LayerMask::default();
            nearest.insert(idx);
        } else if d == best_dist {
            nearest.insert(idx);
        }
    }
    nearest
}

type PoursByNetSlot = FxHashMap<NetId, FxHashMap<usize, Vec<usize>>>;

fn index_poured_zones_by_net_slot(indexed_zones: &[IndexedZonePoly<'_>]) -> PoursByNetSlot {
    let mut pours_by_net_slot: PoursByNetSlot = FxHashMap::default();
    for (idx, za) in indexed_zones.iter().enumerate() {
        if za.kind != FilledZoneKind::Pour {
            continue;
        }
        pours_by_net_slot
            .entry(za.net)
            .or_default()
            .entry(za.layer_slot as usize)
            .or_default()
            .push(idx);
    }
    pours_by_net_slot
}

fn collect_multi_layer_outline_nets(ctx: &DrcContext<'_>) -> FxHashMap<NetId, usize> {
    let mut outline_layers_by_net: FxHashMap<NetId, LayerMask> = FxHashMap::default();
    for zo in &ctx.board.zones {
        let l_slot = ctx.layer_slot_by_id[zo.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        if zo.outline.twice_signed_area_i128().unsigned_abs() > 0 {
            outline_layers_by_net
                .entry(zo.net)
                .or_default()
                .insert(l_slot as usize);
        }
    }
    outline_layers_by_net
        .into_iter()
        .filter_map(|(net, mask)| (mask.count() >= 2).then_some((net, 0)))
        .collect()
}

fn append_tht_pour_contacts(
    ctx: &DrcContext<'_>,
    indexed_zones: &[IndexedZonePoly<'_>],
    pours_by_net_slot: &PoursByNetSlot,
    eligible_ref_set: &FxHashSet<NetId>,
    contact_eps: Nm,
    ref_contacts_by_net: &mut FxHashMap<NetId, Vec<(Point, LayerMask)>>,
) {
    for pad in &ctx.board.pads {
        if pad.drill.is_none() {
            continue;
        }
        let Some(net_id) = pad.net else {
            continue;
        };
        if !eligible_ref_set.contains(&net_id) {
            continue;
        }
        let Some(slots) = pours_by_net_slot.get(&net_id) else {
            continue;
        };
        let pad_bb = pad_connectivity_bbox(pad, contact_eps);
        let mut mask = LayerMask::default();
        for (&l_slot, zone_indices) in slots {
            let layer_id = ctx.valid_layers[l_slot];
            if zone_indices.iter().any(|&zi| {
                let za = &indexed_zones[zi];
                za.bbox.expand(contact_eps).intersects(pad_bb)
                    && pad_touches_zone_poly(pad, pad_bb, layer_id, &za.indexed)
            }) {
                mask.insert(l_slot);
            }
        }
        if !mask.is_empty() {
            ref_contacts_by_net
                .entry(net_id)
                .or_default()
                .push((pad.position, mask));
        }
    }
}

fn evaluate_return_path_coverage(
    ctx: &DrcContext<'_>,
    indexed_zones: &[IndexedZonePoly<'_>],
    pours_by_net_slot: &PoursByNetSlot,
    eligible_ref_nets: &[NetId],
    ref_contacts_by_net: &FxHashMap<NetId, Vec<(Point, LayerMask)>>,
    top_layer: LayerId,
    bottom_layer: LayerId,
) -> Option<f64> {
    let layer_count = ctx.valid_layers.len();
    let mut tracks_by_net: FxHashMap<NetId, Vec<(usize, &Track)>> = FxHashMap::default();
    for tr in &ctx.solution.tracks {
        let l_slot = ctx.layer_slot_by_id[tr.layer.0 as usize];
        if l_slot != INVALID_LAYER_SLOT {
            tracks_by_net
                .entry(tr.net)
                .or_default()
                .push((l_slot as usize, tr));
        }
    }

    let search_margin = Nm(RETURN_PATH_MAX_DIST_NM);
    let max_dist_f64 = RETURN_PATH_MAX_DIST_NM as f64;
    let mut total_transitions = 0usize;
    let mut covered_transitions = 0usize;
    let mut connected_slots: Vec<usize> = Vec::new();

    for via in &ctx.solution.vias {
        if !via.is_through(top_layer, bottom_layer) {
            continue;
        }
        let Some(net_tracks) = tracks_by_net.get(&via.net) else {
            continue;
        };

        let via_r = via.diameter.max(via.drill).half_f64();
        connected_slots.clear();
        for &(l_slot, tr) in net_tracks {
            if !via.spans_layer(tr.layer) {
                continue;
            }
            let contact_r = via_r + tr.width.half_f64() + TRACK_VIA_CONTACT_EPS_NM;
            if point_to_segment_distance_nm(via.position, tr.segment()) <= contact_r
                && !connected_slots.contains(&l_slot)
            {
                connected_slots.push(l_slot);
            }
        }
        if connected_slots.len() < 2 {
            continue;
        }

        for &ref_net in eligible_ref_nets {
            if ref_net == via.net {
                continue;
            }
            let Some(pours_by_slot) = pours_by_net_slot.get(&ref_net) else {
                continue;
            };

            let mut found_pair: Option<(LayerMask, LayerMask)> = None;
            let mut remaining = connected_slots.as_slice();
            'pairs: while let Some((&idx_a, rest)) = remaining.split_first() {
                remaining = rest;
                let refs_a = adjacent_reference_mask(
                    layer_count,
                    pours_by_slot,
                    indexed_zones,
                    idx_a,
                    via.position,
                    search_margin,
                );
                if refs_a.is_empty() {
                    continue;
                }
                for &idx_b in rest {
                    let refs_b = adjacent_reference_mask(
                        layer_count,
                        pours_by_slot,
                        indexed_zones,
                        idx_b,
                        via.position,
                        search_margin,
                    );
                    if refs_b.is_empty() {
                        continue;
                    }
                    if !refs_a.intersects(&refs_b) {
                        found_pair = Some((refs_a, refs_b));
                        break 'pairs;
                    }
                }
            }

            if let Some((ref_mask_a, ref_mask_b)) = found_pair {
                total_transitions += 1;
                let covered = ref_contacts_by_net.get(&ref_net).is_some_and(|contacts| {
                    contacts.iter().any(|(pt, mask)| {
                        pt.distance_nm(via.position) <= max_dist_f64
                            && mask.intersects(&ref_mask_a)
                            && mask.intersects(&ref_mask_b)
                    })
                });
                if covered {
                    covered_transitions += 1;
                }
            }
        }
    }

    (total_transitions > 0)
        .then(|| (100.0 * covered_transitions as f64 / total_transitions as f64).clamp(0.0, 100.0))
}

/// Computes `RP-001` (`return_path_coverage_pct`) and `VS-001` (`min_poured_net_stitching_vias`)
/// sharing a single live-pour index and Through-Via **Electrical Contact** pass.
fn compute_return_path_and_stitching_metrics(
    ctx: &DrcContext<'_>,
    indexed_zones: &[IndexedZonePoly<'_>],
) -> (Option<f64>, Option<usize>) {
    let board = ctx.board;
    let solution = ctx.solution;
    let (Some(top_layer), Some(bottom_layer)) = (board.top_layer(), board.bottom_layer()) else {
        return (None, None);
    };
    if ctx.valid_layers.len() < 2 {
        return (None, None);
    }

    let pours_by_net_slot = index_poured_zones_by_net_slot(indexed_zones);
    let mut stitch_counts = collect_multi_layer_outline_nets(ctx);
    let mut eligible_ref_nets: Vec<NetId> = pours_by_net_slot
        .iter()
        .filter_map(|(&net, slots)| (slots.len() >= 2).then_some(net))
        .collect();
    eligible_ref_nets.sort_unstable();
    let eligible_ref_set: FxHashSet<NetId> = eligible_ref_nets.iter().copied().collect();

    if stitch_counts.is_empty() && eligible_ref_nets.is_empty() {
        return (None, None);
    }

    let contact_eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let mut ref_contacts_by_net: FxHashMap<NetId, Vec<(Point, LayerMask)>> = FxHashMap::default();

    for via in &solution.vias {
        if !via.is_through(top_layer, bottom_layer) {
            continue;
        }
        let need_stitch = stitch_counts.contains_key(&via.net);
        let need_ref = eligible_ref_set.contains(&via.net);
        let Some(slots) = pours_by_net_slot.get(&via.net) else {
            continue;
        };
        let via_bb = via_connectivity_bbox(via, contact_eps);
        let mut mask = LayerMask::default();
        for (&l_slot, zone_indices) in slots {
            let layer_id = ctx.valid_layers[l_slot];
            if zone_indices.iter().any(|&zi| {
                let za = &indexed_zones[zi];
                za.bbox.expand(contact_eps).intersects(via_bb)
                    && via_touches_zone_poly(via, via_bb, layer_id, &za.indexed)
            }) {
                mask.insert(l_slot);
            }
        }
        if need_stitch && mask.count() >= 2 {
            *stitch_counts.entry(via.net).or_insert(0) += 1;
        }
        if need_ref {
            ref_contacts_by_net
                .entry(via.net)
                .or_default()
                .push((via.position, mask));
        }
    }

    let min_poured_net_stitching_vias = stitch_counts.values().copied().min();
    if eligible_ref_nets.is_empty() {
        return (None, min_poured_net_stitching_vias);
    }

    append_tht_pour_contacts(
        ctx,
        indexed_zones,
        &pours_by_net_slot,
        &eligible_ref_set,
        contact_eps,
        &mut ref_contacts_by_net,
    );
    let return_path_coverage_pct = evaluate_return_path_coverage(
        ctx,
        indexed_zones,
        &pours_by_net_slot,
        &eligible_ref_nets,
        &ref_contacts_by_net,
        top_layer,
        bottom_layer,
    );
    (return_path_coverage_pct, min_poured_net_stitching_vias)
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, FilledPolygon, FilledZone, FilledZoneKind, LayerId, LayerRole, Nm, Point, Polygon,
        Rect, RoutingSolution, Track, Via, ZoneOutline,
    };

    use crate::check_drc;

    fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::new(vec![
            Point::mm(x0, y0),
            Point::mm(x1, y0),
            Point::mm(x1, y1),
            Point::mm(x0, y1),
        ])
    }

    #[test]
    fn min_zone_fill_ratio_handles_none_dropped_pour_teardrop_exclusion_and_min_across_pairs() {
        // 1. No Zone Outlines -> None.
        let mut b_empty = Board::builder("no_zones", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let sig = b_empty.add_net("SIG");
        b_empty.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 10.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(sig),
        );
        let board_empty = b_empty.build();
        let rep_empty = check_drc(&board_empty, &RoutingSolution::default());
        assert_eq!(rep_empty.metrics.min_zone_fill_ratio, None);

        // 2. Two Zone Outlines (10x10 mm = 100 mm^2 each) on F.Cu (Signal) and B.Cu (Signal).
        //    Dropped pour on B.Cu + Teardrop on B.Cu -> must still report Some(0.0)!
        let mut b = Board::builder("fill_ratio", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        b.add_tht_pad(
            "G1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let mut board = b.build();
        board.zones.push(ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(2.0, 2.0, 12.0, 12.0),
            Nm::from_mm(0.2),
        ));
        board.zones.push(ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(2.0, 2.0, 12.0, 12.0),
            Nm::from_mm(0.2),
        ));

        let sol_dropped_with_teardrop = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: LayerId::TOP,
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(rect_poly(2.0, 2.0, 10.0, 12.0))], // 80 mm^2 = 0.80
                },
                FilledZone {
                    net: gnd,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Teardrop,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(rect_poly(2.0, 2.0, 12.0, 12.0))], // Teardrop must be ignored!
                },
            ],
        };
        let rep_dropped = check_drc(&board, &sol_dropped_with_teardrop);
        assert_eq!(rep_dropped.metrics.min_zone_fill_ratio, Some(0.0));

        // 3. Both poured: F.Cu 80% (80/100) and B.Cu 50% (50/100) -> min is 0.50.
        let sol_partial = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: LayerId::TOP,
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(rect_poly(2.0, 2.0, 10.0, 12.0))], // 80%
                },
                FilledZone {
                    net: gnd,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(rect_poly(2.0, 2.0, 7.0, 12.0))], // 50%
                },
            ],
        };
        let rep_partial = check_drc(&board, &sol_partial);
        let ratio = rep_partial.metrics.min_zone_fill_ratio.unwrap();
        assert!((ratio - 0.5).abs() < 1e-6, "expected 0.5, got {ratio}");
    }

    #[test]
    fn close_parallel_run_mm_coalesces_collinear_segments_enforces_4mm_and_excludes_poured_nets() {
        let mut b = Board::builder("parallel_run", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let n1 = b.add_net("SIG1");
        let n2 = b.add_net("SIG2");
        let gnd = b.add_net("GND");
        let mut board = b.build();
        // Default clearance is 0.20 mm -> 1.25 * 0.20 = 0.25 mm threshold.
        // Track width 0.20 mm -> centerline separation 0.42 mm => edge-to-edge = 0.22 mm (< 0.25 mm, close).
        // Centerline separation 0.50 mm => edge-to-edge = 0.30 mm (>= 0.25 mm, NOT close).
        board.rules.clearance = Nm::from_mm(0.20);
        board.rules.min_clearance = Some(Nm::from_mm(0.20));
        board.zones.push(ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(1.0, 1.0, 29.0, 19.0),
            Nm::from_mm(0.2),
        ));

        // 1. Sub-threshold 3.9 mm parallel run -> 0.0 mm.
        let sol_short = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.0),
                    end: Point::mm(5.9, 10.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.42),
                    end: Point::mm(5.9, 10.42),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let short_run = check_drc(&board, &sol_short).metrics.close_parallel_run_mm;
        assert_eq!(short_run, 0.0);
        assert!(
            short_run.is_sign_positive(),
            "zero close_parallel_run_mm must be +0.0 (not -0.0)"
        );

        // 2. Collinear overlapping split segments of n2 next to n1 covering [2.0, 7.0] (5.0 mm total):
        //    seg_b1 = [2.0, 5.5] and seg_b2 = [4.0, 7.0] overlap on [4.0, 5.5].
        //    Coalesced overlap must be 5.0 mm (NOT 6.5 mm!).
        //    Also add a parallel GND track (poured net) on [2.0, 12.0] that MUST be excluded.
        let sol_coalesced = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.0),
                    end: Point::mm(10.0, 10.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.42),
                    end: Point::mm(5.5, 10.42),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 10.42),
                    end: Point::mm(7.0, 10.42),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: gnd,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 9.58),
                    end: Point::mm(12.0, 9.58),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let run_mm = check_drc(&board, &sol_coalesced)
            .metrics
            .close_parallel_run_mm;
        assert!(
            (run_mm - 5.0).abs() < 1e-6,
            "expected coalesced 5.0 mm, got {run_mm}"
        );

        // 3. Same 5.0 mm run spaced at 0.30 mm edge-to-edge (>= 1.25 * 0.20 = 0.25 mm) -> 0.0 mm.
        let sol_wide_gap = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.0),
                    end: Point::mm(10.0, 10.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.50),
                    end: Point::mm(10.0, 10.50),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        assert_eq!(
            check_drc(&board, &sol_wide_gap)
                .metrics
                .close_parallel_run_mm,
            0.0
        );
    }

    #[test]
    fn return_path_coverage_pct_handles_none_through_via_and_tht_credit() {
        // 4-layer stackup: F.Cu (0, Signal), In1.Cu (1, Power GND), In2.Cu (2, Power GND), B.Cu (3, Signal).
        let make_4l_board = |with_gnd_tht_at: Option<Point>| {
            let mut b = Board::builder("rp_4l", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
            let gnd = b.add_net("GND");
            let sig = b.add_net("SIG");
            if let Some(pos) = with_gnd_tht_at {
                b.add_tht_pad("G_THT", pos, Nm::from_mm(1.2), Nm::from_mm(0.6), Some(gnd));
            }
            let mut board = b.build();
            board.layers[1].role = LayerRole::Power;
            board.layers[2].role = LayerRole::Power;
            let in1 = board.layers[1].id;
            let in2 = board.layers[2].id;
            let bot = board.layers[3].id;
            (board, in1, in2, bot, gnd, sig)
        };

        // 1. Zero transitions (no signal vias) -> None.
        let (board0, in1, in2, bot, gnd, sig) = make_4l_board(None);
        let pours = vec![
            FilledZone {
                net: gnd,
                layer: in1,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 29.0, 19.0))],
            },
            FilledZone {
                net: gnd,
                layer: in2,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 29.0, 19.0))],
            },
        ];
        let rep0 = check_drc(
            &board0,
            &RoutingSolution {
                tracks: vec![],
                vias: vec![],
                zones: pours.clone(),
            },
        );
        assert_eq!(rep0.metrics.return_path_coverage_pct, None);

        // 2. One qualifying signal Through-Via at (10, 10) transitioning F.Cu -> B.Cu
        //    (adjacent refs: In1.Cu vs In2.Cu, disjoint), no companion -> 0.0%.
        let base_sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 10.0),
                    end: Point::mm(10.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: bot,
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(16.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
            ],
            vias: vec![Via::standard(
                sig,
                Point::mm(10.0, 10.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                LayerId::TOP,
                bot,
            )],
            zones: pours.clone(),
        };
        let rep_uncovered = check_drc(&board0, &base_sol);
        assert_eq!(rep_uncovered.metrics.return_path_coverage_pct, Some(0.0));

        // 3. Add a GND Through-Via at (11.5, 10.0) (1.5 mm <= 2.0 mm) -> 100.0%.
        let mut sol_via_cov = base_sol.clone();
        sol_via_cov.vias.push(Via::standard(
            gnd,
            Point::mm(11.5, 10.0),
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId::TOP,
            bot,
        ));
        let rep_via_cov = check_drc(&board0, &sol_via_cov);
        assert_eq!(rep_via_cov.metrics.return_path_coverage_pct, Some(100.0));

        // 4. Move GND Through-Via outside 2.0 mm to (12.5, 10.0) -> 0.0%.
        let mut sol_via_far = base_sol.clone();
        sol_via_far.vias.push(Via::standard(
            gnd,
            Point::mm(12.5, 10.0),
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId::TOP,
            bot,
        ));
        let rep_via_far = check_drc(&board0, &sol_via_far);
        assert_eq!(rep_via_far.metrics.return_path_coverage_pct, Some(0.0));

        // 5. No GND via, but a GND Through-Hole Pad (THT) at (11.5, 10.0) -> 100.0% (THT credit!).
        let (board_tht, _, _, _, _, _) = make_4l_board(Some(Point::mm(11.5, 10.0)));
        let rep_tht_cov = check_drc(&board_tht, &base_sol);
        assert_eq!(rep_tht_cov.metrics.return_path_coverage_pct, Some(100.0));
    }

    #[test]
    fn min_poured_net_stitching_vias_handles_single_layer_dropped_pour_and_tht_exclusion() {
        // 1. Single-layer pour outline -> None.
        let mut b1 = Board::builder("single_pour", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd1 = b1.add_net("GND");
        let mut board1 = b1.build();
        board1.zones.push(ZoneOutline::new(
            gnd1,
            LayerId(1),
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_mm(0.2),
        ));
        let rep1 = check_drc(&board1, &RoutingSolution::default());
        assert_eq!(rep1.metrics.min_poured_net_stitching_vias, None);

        // 2. Multi-layer pour outline (F.Cu + B.Cu): dropped pours -> Some(0).
        let mut b2 = Board::builder("multi_pour", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b2.add_net("GND");
        b2.add_tht_pad(
            "G_THT",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let mut board2 = b2.build();
        board2.zones.push(ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_mm(0.2),
        ));
        board2.zones.push(ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_mm(0.2),
        ));

        let rep_dropped = check_drc(&board2, &RoutingSolution::default());
        assert_eq!(rep_dropped.metrics.min_poured_net_stitching_vias, Some(0));

        // 3. Both layers poured, THT pad connects both pours, zero Through-Vias -> still Some(0)
        //    because THT pads are excluded from stitching via count!
        let pours = vec![
            FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 19.0, 19.0))],
            },
            FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 19.0, 19.0))],
            },
        ];
        let rep_tht_only = check_drc(
            &board2,
            &RoutingSolution {
                tracks: vec![],
                vias: vec![],
                zones: pours.clone(),
            },
        );
        assert_eq!(rep_tht_only.metrics.min_poured_net_stitching_vias, Some(0));

        // 4. Adding a GND Through-Via touching both pours -> Some(1).
        let rep_one_via = check_drc(
            &board2,
            &RoutingSolution {
                tracks: vec![],
                vias: vec![Via::standard(
                    gnd,
                    Point::mm(10.0, 10.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.3),
                    LayerId::TOP,
                    LayerId(1),
                )],
                zones: pours,
            },
        );
        assert_eq!(rep_one_via.metrics.min_poured_net_stitching_vias, Some(1));
    }

    #[test]
    fn layer_mask_operates_across_all_words() {
        use super::LayerMask;

        let mut a = LayerMask::default();
        assert!(a.is_empty());
        assert_eq!(a.count(), 0);

        a.insert(0);
        a.insert(63);
        a.insert(64);
        a.insert(129);
        assert!(!a.is_empty());
        assert_eq!(a.count(), 4);

        let mut b = LayerMask::default();
        b.insert(65);
        assert!(!a.intersects(&b));
        b.insert(129);
        assert!(a.intersects(&b));
    }

    #[test]
    fn close_parallel_run_mm_covers_diagonal_disjoint_boundary_and_asymmetric_clearance() {
        // 1. Vertical + disjoint intervals + exact 1.25x clearance boundary + asymmetric netclass clearance.
        let mut b = Board::builder("par_extra", Rect::from_mm(0.0, 0.0, 40.0, 30.0));
        let n1 = b.add_net("SIG1");
        let n2 = b.add_net("SIG2");
        let n3 = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.80)));
        let gnd = b.add_net_with_rules("GND", None, Some(Nm::from_mm(2.00)));
        let mut board = b.build();
        board.rules.clearance = Nm::from_mm(0.20);
        board.rules.min_clearance = Some(Nm::from_mm(0.20));
        board.zones.push(ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(1.0, 1.0, 39.0, 29.0),
            Nm::from_mm(0.20),
        ));

        // Vertical parallel tracks with two disjoint intervals [3..5.5] and [6.5..9.0] = 5.0 mm
        // (first interval starts at cur_lo = 1.0 mm > 0 so cur_hi - cur_lo != cur_hi + cur_lo).
        let sol_vert_disjoint = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 2.0),
                    end: Point::mm(10.0, 10.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(10.42, 3.0),
                    end: Point::mm(10.42, 5.5),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(10.42, 6.5),
                    end: Point::mm(10.42, 9.0),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let vert_mm = check_drc(&board, &sol_vert_disjoint)
            .metrics
            .close_parallel_run_mm;
        assert!(
            (vert_mm - 5.0).abs() < 1e-6,
            "expected 5.0 mm, got {vert_mm}"
        );

        // Exact boundary: edge_clr == 1.25 * 0.20 = 0.25 mm (centerline sep 0.45 mm) -> must NOT count!
        let sol_exact_boundary = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.0),
                    end: Point::mm(10.0, 10.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.45),
                    end: Point::mm(10.0, 10.45),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        assert_eq!(
            check_drc(&board, &sol_exact_boundary)
                .metrics
                .close_parallel_run_mm,
            0.0
        );

        // Asymmetric higher-clearance net n3 (0.80 mm -> 1.25x = 1.00 mm) paired with n1 (0.20 mm):
        // centerline sep = 1.15 mm -> edge_clr = 0.95 mm < 1.00 mm over 6.0 mm -> must be found via BVH!
        let sol_asym = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 10.0),
                    end: Point::mm(8.0, 10.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n3,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 11.15),
                    end: Point::mm(8.0, 11.15),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let asym_mm = check_drc(&board, &sol_asym).metrics.close_parallel_run_mm;
        assert!(
            (asym_mm - 6.0).abs() < 1e-6,
            "expected 6.0 mm, got {asym_mm}"
        );

        // 45-degree diagonal parallel tracks (both dx and dy non-zero) over ~5.657 mm.
        let sol_diag = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 5.0),
                    end: Point::mm(9.0, 9.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(5.30, 5.0),
                    end: Point::mm(9.30, 9.0),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let diag_mm = check_drc(&board, &sol_diag).metrics.close_parallel_run_mm;
        assert!(
            diag_mm > 5.0 && diag_mm < 6.0,
            "expected ~5.44 mm, got {diag_mm}"
        );

        // Exact cosine boundary and non-parallel ~8-degree pair on `is_parallel_cos`.
        assert!(super::is_parallel_cos((1.0, 0.0), (0.999, 0.0)));
        assert!(!super::is_parallel_cos(
            (
                std::f64::consts::FRAC_1_SQRT_2,
                std::f64::consts::FRAC_1_SQRT_2
            ),
            (0.6, 0.8),
        ));
    }

    #[test]
    fn adjacent_reference_mask_covers_immediate_coplanar_nearest_and_distant_pours() {
        use super::{LayerMask, adjacent_reference_mask, has_pour_near_on_slot};
        use crate::spatial::IndexedZonePoly;
        use pcb_core::spatial::IndexedFilledPolygon;
        use rustc_hash::FxHashMap;

        let p_near = FilledPolygon::solid(rect_poly(8.0, 8.0, 12.0, 12.0));
        let p_far = FilledPolygon::solid(rect_poly(25.0, 25.0, 29.0, 29.0));
        let indexed = vec![
            IndexedZonePoly {
                zone_idx: 0,
                poly_idx: 0,
                net: pcb_core::NetId(1),
                layer: LayerId(0),
                layer_slot: 0,
                kind: FilledZoneKind::Pour,
                clearance: None,
                indexed: IndexedFilledPolygon::new(&p_near),
                bbox: Rect::from_mm(8.0, 8.0, 12.0, 12.0),
            },
            IndexedZonePoly {
                zone_idx: 1,
                poly_idx: 0,
                net: pcb_core::NetId(1),
                layer: LayerId(2),
                layer_slot: 2,
                kind: FilledZoneKind::Pour,
                clearance: None,
                indexed: IndexedFilledPolygon::new(&p_near),
                bbox: Rect::from_mm(8.0, 8.0, 12.0, 12.0),
            },
            IndexedZonePoly {
                zone_idx: 2,
                poly_idx: 0,
                net: pcb_core::NetId(1),
                layer: LayerId(4),
                layer_slot: 4,
                kind: FilledZoneKind::Pour,
                clearance: None,
                indexed: IndexedFilledPolygon::new(&p_near),
                bbox: Rect::from_mm(8.0, 8.0, 12.0, 12.0),
            },
            IndexedZonePoly {
                zone_idx: 3,
                poly_idx: 0,
                net: pcb_core::NetId(1),
                layer: LayerId(1),
                layer_slot: 1,
                kind: FilledZoneKind::Pour,
                clearance: None,
                indexed: IndexedFilledPolygon::new(&p_far),
                bbox: Rect::from_mm(25.0, 25.0, 29.0, 29.0),
            },
        ];

        let pos = Point::mm(10.0, 10.0);
        let margin = Nm::from_mm(2.0);

        // 1. Distant pour on slot 1 must return false from has_pour_near_on_slot.
        let mut pours: FxHashMap<usize, Vec<usize>> = FxHashMap::default();
        pours.insert(0, vec![0]);
        pours.insert(1, vec![3]);
        pours.insert(2, vec![1]);
        pours.insert(4, vec![2]);
        assert!(!has_pour_near_on_slot(&pours, &indexed, 1, pos, margin));
        assert!(has_pour_near_on_slot(&pours, &indexed, 0, pos, margin));

        // 2. Immediate neighbors for sig_idx=1 are slots 0 and 2 (both present),
        //    and when slot 2 is absent, sig_idx=1 still resolves slot 0 via `sig_idx - 1`.
        let mut exp_02 = LayerMask::default();
        exp_02.insert(0);
        exp_02.insert(2);
        assert_eq!(
            adjacent_reference_mask(5, &pours, &indexed, 1, pos, margin),
            exp_02
        );
        // When slot 2 is absent AND slot 1 has a coplanar near pour, `sig_idx - 1` (slot 0)
        // must still win over coplanar fallback (slot 1).
        let mut pours_below_and_coplanar = pours.clone();
        pours_below_and_coplanar.remove(&2);
        pours_below_and_coplanar.insert(1, vec![0]);
        let mut exp_0 = LayerMask::default();
        exp_0.insert(0);
        assert_eq!(
            adjacent_reference_mask(5, &pours_below_and_coplanar, &indexed, 1, pos, margin),
            exp_0
        );

        // 3. Coplanar fallback: for sig_idx=2, slots 1 (far) and 3 (absent) have no near pour -> slot 2 itself.
        let mut exp_2 = LayerMask::default();
        exp_2.insert(2);
        assert_eq!(
            adjacent_reference_mask(5, &pours, &indexed, 2, pos, margin),
            exp_2
        );

        // 4. Nearest-stackup fallback with equidistant tie: remove slot 2 pour -> for sig_idx=2,
        //    slots 0 and 4 are both distance 2 -> returns {0, 4}.
        pours.remove(&2);
        let mut exp_04 = LayerMask::default();
        exp_04.insert(0);
        exp_04.insert(4);
        assert_eq!(
            adjacent_reference_mask(5, &pours, &indexed, 2, pos, margin),
            exp_04
        );

        // 5. Nearest-stackup fallback single winner: for sig_idx=1 with only slot 4 near -> returns {4}.
        pours.remove(&0);
        let mut exp_4 = LayerMask::default();
        exp_4.insert(4);
        assert_eq!(
            adjacent_reference_mask(5, &pours, &indexed, 1, pos, margin),
            exp_4
        );
    }

    #[test]
    fn return_path_and_stitching_cover_50pct_holes_contact_radius_and_degenerate_outline() {
        // 4-layer stackup with 2 qualifying transitions: 1 covered, 1 uncovered -> 50.0%.
        // Also place a GND THT pad and GND Through-Via inside a cutout hole of In1.Cu pour
        // so bbox intersects while touches_zone_poly is false, plus a 3-layer signal via and
        // a far disconnected track on the same net.
        let mut b = Board::builder("rp_50pct", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(4);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        // GND THT pad at (26.0, 10.0) inside a hole in In1.Cu pour -> must NOT cover transition at (25.0, 10.0)!
        b.add_tht_pad(
            "G_HOLE",
            Point::mm(26.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(gnd),
        );
        let mut board = b.build();
        board.layers[1].role = LayerRole::Power;
        board.layers[2].role = LayerRole::Power;
        let in1 = board.layers[1].id;
        let in2 = board.layers[2].id;
        let bot = board.layers[3].id;

        // Pour on In1.Cu has a hole around (25.5..27.5, 9.0..11.0) containing G_HOLE and a GND via at (26.5, 10.0).
        let pours = vec![
            FilledZone {
                net: gnd,
                layer: in1,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::new(
                    rect_poly(1.0, 1.0, 39.0, 19.0),
                    vec![rect_poly(25.3, 8.8, 27.7, 11.2)],
                )],
            },
            FilledZone {
                net: gnd,
                layer: in2,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 39.0, 19.0))],
            },
        ];

        // Transition 1 at (10, 10): F.Cu + In1.Cu + B.Cu (3 layers) with track endpoint at edge distance
        // via_r (0.30 mm) + track_w/2 (0.125 mm) = 0.425 mm -> connected! Covered by GND via at (11.5, 10.0).
        // Transition 2 at (25, 10): F.Cu -> B.Cu; nearby G_HOLE (26.0, 10.0) and GND via (26.5, 10.0)
        // are inside the In1.Cu hole so neither touches In1.Cu -> uncovered!
        // Plus a disconnected signal via at (35, 10) with a far same-net track at (35, 15).
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 10.0),
                    // Exact contact_r = via_r (300_000) + track_w/2 (125_000) + eps (16) = 425_016 nm.
                    // Place endpoint at 425_010 nm from (10, 10) so +eps is required for contact.
                    end: Point::nm(9_574_990, 10_000_000),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: in1,
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(10.0, 14.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: bot,
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(16.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(20.0, 10.0),
                    end: Point::mm(25.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: bot,
                    start: Point::mm(25.0, 10.0),
                    end: Point::mm(30.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(35.0, 10.0),
                    end: Point::mm(38.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: sig,
                    layer: bot,
                    // 425_100 nm (> 425_016 nm) from via at (35, 10): must NOT connect (kills `+ -> *` on eps).
                    start: Point::nm(35_425_100, 10_000_000),
                    end: Point::mm(38.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
            ],
            vias: vec![
                Via::standard(
                    sig,
                    Point::mm(10.0, 10.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.3),
                    LayerId::TOP,
                    bot,
                ),
                Via::standard(
                    sig,
                    Point::mm(25.0, 10.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.3),
                    LayerId::TOP,
                    bot,
                ),
                Via::standard(
                    sig,
                    Point::mm(35.0, 10.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.3),
                    LayerId::TOP,
                    bot,
                ),
                Via::standard(
                    gnd,
                    Point::mm(11.5, 10.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.3),
                    LayerId::TOP,
                    bot,
                ),
                Via::standard(
                    gnd,
                    Point::mm(26.5, 10.0),
                    Nm::from_mm(0.6),
                    Nm::from_mm(0.3),
                    LayerId::TOP,
                    bot,
                ),
            ],
            zones: pours,
        };

        let rep = check_drc(&board, &sol);
        assert_eq!(rep.metrics.return_path_coverage_pct, Some(50.0));
        // No ZoneOutlines declared on `board.zones` -> min_poured_net_stitching_vias must stay None.
        assert_eq!(rep.metrics.min_poured_net_stitching_vias, None);

        // Degenerate zero-area ZoneOutline on second layer must NOT make a net multi-layer eligible.
        board.zones.push(ZoneOutline::new(
            gnd,
            in1,
            rect_poly(1.0, 1.0, 39.0, 19.0),
            Nm::from_mm(0.2),
        ));
        board.zones.push(ZoneOutline::new(
            gnd,
            in2,
            Polygon::new(vec![
                Point::mm(1.0, 1.0),
                Point::mm(5.0, 1.0),
                Point::mm(1.0, 1.0),
            ]),
            Nm::from_mm(0.2),
        ));
        let rep_degen = check_drc(&board, &sol);
        assert_eq!(rep_degen.metrics.min_poured_net_stitching_vias, None);
    }
}
