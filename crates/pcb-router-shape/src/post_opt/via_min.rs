//! Stage 2: Toggleable via minimization for post-routing optimization.
//!
//! Removes duplicate coaxial and dangling synthesized vias (preserving **Plane Trunk** drop vias
//! and copper **Electrical Contact** connections) and promotes eligible via-pair bridges onto a
//! shared outer layer via direct octilinear shortcuts or a bounded `500`-pop single-layer A\*
//! fallback.

use std::ops::ControlFlow;

use pcb_core::distance::{point_to_pad_distance_nm, point_to_segment_distance_nm};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{CONTACT_EPS_NM, NetId, Nm, Point, Rect, RouteError, Segment, Track, is_octilinear};
use rustc_hash::{FxHashMap, FxHashSet};

use super::{
    OptEdge, OptVia, PostOptConfig, PostOptContext, PostOptStats, StrictPourDynamicEvaluator,
    VIA_PROMOTION_ASTAR_MAX_POPS, build_adjacency, compute_net_anchors, other_endpoint,
};
use crate::astar::{
    AstarEndpoint, AstarParams, AstarQuery, run_hybrid_c2_astar_with_trunks_observed,
};
use crate::inflation::octilinear_doglegs;
use crate::narrowphase::has_same_net_tht_pad_covering_layers;
use crate::pour_penalties::{PourCrossScratch, PourPenalties};
use crate::spatial::{CoarseBinGrid, DynViaId, DynamicSpatialIndex, StaticIndex};

/// Returns `true` if `pos` lies inside any same-net **Plane Trunk** polygon on any layer
/// within `lo_layer..=hi_layer`.
pub(super) fn via_contacts_plane_trunk(
    pos: Point,
    lo_layer: u8,
    hi_layer: u8,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
) -> bool {
    trunks.iter().any(|&(t_layer, polys)| {
        t_layer >= lo_layer && t_layer <= hi_layer && polys.iter().any(|ip| ip.contains_point(pos))
    })
}

/// Compute the sorted set of distinct copper layers within `v.lo_layer..=v.hi_layer` where
/// same-net live routed tracks, locked tracks, or flashed pads make copper **Electrical Contact**
/// with `v.via.position` (queried via `dyn_idx` and `static_idx`).
pub(super) fn via_touched_layers(
    static_idx: &StaticIndex<'_>,
    dyn_idx: &mut CoarseBinGrid,
    net: NetId,
    v: &OptVia,
) -> Vec<u8> {
    let board = static_idx.board();
    let pos = v.via.position;
    let via_r = v.via.diameter.half_f64();
    let via_r_ceil = v.via.diameter.half_ceil().0.max(0);
    let eps_ceil = CONTACT_EPS_NM.ceil() as i64;
    let q = Rect::new(pos, pos).expand(Nm(via_r_ceil.saturating_add(eps_ceil).saturating_add(1)));
    let mut layers: Vec<u8> = Vec::new();

    for li in v.lo_layer..=v.hi_layer {
        let layer_id = board.layers[li as usize].id;

        let mut touched_routed = false;
        if dyn_idx.live_track_count() != 0 {
            dyn_idx.query_tracks(li, q, |_, dt| {
                if !touched_routed
                    && dt.net == net
                    && point_to_segment_distance_nm(pos, dt.seg)
                        <= dt.width.half_f64() + via_r + CONTACT_EPS_NM
                {
                    touched_routed = true;
                }
            });
        }
        if touched_routed {
            layers.push(li);
            continue;
        }

        let mut touched_locked = false;
        let lt_tree = &static_idx.locked_track_trees()[li as usize];
        if !lt_tree.is_empty() {
            let _ = lt_tree.query_while(q, |ti_u32| {
                let lt = &static_idx.locked_tracks()[ti_u32 as usize];
                if lt.track.net == net
                    && point_to_segment_distance_nm(pos, lt.track.segment())
                        <= lt.track.width.half_f64() + via_r + CONTACT_EPS_NM
                {
                    touched_locked = true;
                    return ControlFlow::Break(());
                }
                ControlFlow::Continue(())
            });
        }
        if touched_locked {
            layers.push(li);
            continue;
        }

        let mut touched_pad = false;
        let pad_tree = &static_idx.pad_trees()[li as usize];
        if !pad_tree.is_empty() {
            let _ = pad_tree.query_while(q, |pi_u32| {
                let pad = &board.pads[pi_u32 as usize];
                if pad.net == Some(net)
                    && pad.layers.contains(layer_id)
                    && point_to_pad_distance_nm(pos, pad) <= via_r + CONTACT_EPS_NM
                {
                    touched_pad = true;
                    return ControlFlow::Break(());
                }
                ControlFlow::Continue(())
            });
        }
        if touched_pad {
            layers.push(li);
        }
    }
    layers
}

/// Returns `true` if `pos` touches any same-net pad, locked track, locked via, or PlaneTrunk.
pub(super) fn via_has_fixed_contact(
    static_idx: &StaticIndex<'_>,
    net: NetId,
    v: &OptVia,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
) -> bool {
    if via_contacts_plane_trunk(v.via.position, v.lo_layer, v.hi_layer, trunks) {
        return true;
    }
    let board = static_idx.board();
    let pos = v.via.position;
    let via_r = v.via.diameter.half_f64();
    if board.pads_on_net(net).any(|pad| {
        (v.lo_layer..=v.hi_layer).any(|li| pad.layers.contains(board.layers[li as usize].id))
            && point_to_pad_distance_nm(pos, pad) <= via_r
    }) {
        return true;
    }
    if static_idx.locked_tracks().iter().any(|lt| {
        lt.track.net == net
            && lt.layer_idx >= v.lo_layer
            && lt.layer_idx <= v.hi_layer
            && point_to_segment_distance_nm(pos, lt.track.segment())
                <= lt.track.width.half_f64() + via_r
    }) {
        return true;
    }
    static_idx.locked_vias().iter().any(|lv| {
        lv.via.net == net
            && lv.lo <= v.hi_layer
            && v.lo_layer <= lv.hi
            && pos.distance_nm(lv.via.position) <= lv.via.diameter.half_f64() + via_r
    })
}

/// Exact `u64` cost of a single-layer polyline `pts` on `layer_idx` matching Hybrid C2 A\*'s
/// cost model (length, preferred-direction bias, `Power`-layer surcharge, bend cost, and
/// ADR-0011 pour-crossing penalty), using default alternating H/V preferred directions.
#[cfg(test)]
pub(super) fn evaluate_chain_cost_nm(
    cfg: &PostOptConfig<'_>,
    pour_penalties: &PourPenalties<'_>,
    pts: &[Point],
    layer_idx: u8,
    net: NetId,
) -> u64 {
    evaluate_chain_cost_nm_with_axis(cfg, pour_penalties, None, pts, layer_idx, net)
}

/// Exact `u64` cost of a single-layer polyline `pts` on `layer_idx` matching Hybrid C2 A\*'s
/// cost model (length, preferred-direction bias with optional ADR-0011 Case-3 axis override,
/// `Power`-layer surcharge, bend cost, and ADR-0011 pour-crossing penalty).
#[cfg(test)]
pub(super) fn evaluate_chain_cost_nm_with_axis(
    cfg: &PostOptConfig<'_>,
    pour_penalties: &PourPenalties<'_>,
    case3_layer_prefer_horiz: Option<&[bool]>,
    pts: &[Point],
    layer_idx: u8,
    net: NetId,
) -> u64 {
    evaluate_chain_cost_and_pour_nm_with_axis(
        cfg,
        pour_penalties,
        case3_layer_prefer_horiz,
        pts,
        layer_idx,
        net,
    )
    .0
}

/// Exact `(total_cost_nm, pour_cross_penalty_nm)` of a single-layer polyline `pts` on
/// `layer_idx` matching Hybrid C2 A\*'s cost model (length, preferred-direction bias with
/// optional ADR-0011 Case-3 axis override, `Power`-layer surcharge, bend cost, and ADR-0011
/// pour-crossing penalty).
pub(super) fn evaluate_chain_cost_and_pour_nm_with_axis(
    cfg: &PostOptConfig<'_>,
    pour_penalties: &PourPenalties<'_>,
    case3_layer_prefer_horiz: Option<&[bool]>,
    pts: &[Point],
    layer_idx: u8,
    net: NetId,
) -> (u64, u64) {
    if pts.len() < 2 {
        return (0, 0);
    }
    let multi_layer = cfg.routable_layers.len() > 1;
    let prefer_horiz = case3_layer_prefer_horiz
        .and_then(|flags| flags.get(layer_idx as usize).copied())
        .unwrap_or_else(|| {
            cfg.routable_layers
                .iter()
                .position(|&l| l == layer_idx)
                .is_none_or(|rank| rank % 2 == 0)
        });
    let on_power = cfg
        .power_layer_mask
        .get(layer_idx as usize)
        .copied()
        .unwrap_or(false);

    let mut total = 0u64;
    let mut total_pour = 0u64;
    let mut prev_dir: Option<(i64, i64)> = None;
    let mut pour_scratch = PourCrossScratch::new();
    for w in pts.windows(2) {
        let seg = Segment::new(w[0], w[1]);
        let len_f = seg.length_nm();
        let mut cost = len_f.round() as u64;

        let dx = w[1].x.0 - w[0].x.0;
        let dy = w[1].y.0 - w[0].y.0;
        let dir = (dx.signum(), dy.signum());

        if multi_layer {
            let wrong_dir =
                (prefer_horiz && dx == 0 && dy != 0) || (!prefer_horiz && dy == 0 && dx != 0);
            if wrong_dir {
                cost = cost.saturating_add((len_f * cfg.layer_bias_factor).round() as u64);
            }
        }
        if on_power {
            cost = cost.saturating_add((len_f * cfg.power_layer_surcharge_factor).round() as u64);
        }
        if let Some(pd) = prev_dir
            && pd != dir
        {
            cost = cost.saturating_add(cfg.bend_cost_nm);
        }
        let pour_pen = pour_penalties.pour_cross_penalty_nm_with_scratch(
            seg,
            layer_idx,
            net,
            &mut pour_scratch,
        );
        total_pour = total_pour.saturating_add(pour_pen);
        cost = cost.saturating_add(pour_pen);
        total = total.saturating_add(cost);
        prev_dir = Some(dir);
    }
    (total, total_pour)
}

/// Stage 2: Toggleable via minimization (dangling/duplicate removal + local via-pair promotion).
/// Returns `true` if any via was removed or promoted (triggering re-cleanup).
pub(super) fn run_via_minimization(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &mut Vec<OptVia>,
    stats: &mut PostOptStats,
) -> Result<bool, RouteError> {
    ctx.check_cancelled()?;
    let mut any_changed = false;

    // 2a. Remove duplicate coaxial vias.
    let mut seen_vias: FxHashSet<(i64, i64, u8, u8)> = FxHashSet::default();
    for v in vias.iter_mut() {
        let Some(vid) = v.vid else {
            continue;
        };
        let key = (
            v.via.position.x.0,
            v.via.position.y.0,
            v.lo_layer,
            v.hi_layer,
        );
        if !seen_vias.insert(key) {
            ctx.dyn_idx.remove_via(vid);
            v.vid = None;
            stats.dangling_vias_removed += 1;
            any_changed = true;
        }
    }
    vias.retain(|v| v.vid.is_some());

    // 2b. Remove dangling / unused vias (touched on <= 1 layer and not PlaneTrunk drop vias,
    //     or redundant with a same-net THT pad at the exact same position).
    for v in vias.iter_mut() {
        let Some(vid) = v.vid else {
            continue;
        };
        if via_contacts_plane_trunk(v.via.position, v.lo_layer, v.hi_layer, trunks) {
            continue;
        }
        let touched = via_touched_layers(ctx.static_idx, ctx.dyn_idx, net, v);
        let redundant_tht =
            has_same_net_tht_pad_covering_layers(ctx.static_idx, v.via.position, net, &touched);
        if touched.len() <= 1 || redundant_tht {
            ctx.dyn_idx.remove_via(vid);
            v.vid = None;
            stats.dangling_vias_removed += 1;
            any_changed = true;
        }
    }
    vias.retain(|v| v.vid.is_some());

    // 2c. Local via-pair promotion.
    let max_promotions = vias.len();
    for _ in 0..max_promotions {
        ctx.check_cancelled()?;
        let promoted =
            try_promote_one_via_pair(ctx, net, target_width, trunks, edges, vias, stats)?;
        if !promoted {
            break;
        }
        any_changed = true;
    }

    Ok(any_changed)
}

/// Attempt to promote a single via-pair bridge `(v_a, v_b)` on `L_b` onto shared outer layer
/// `L_a`, eliminating both vias if strictly cheaper and legally routable on `L_a`.
pub(super) fn try_promote_one_via_pair(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &mut Vec<OptVia>,
    stats: &mut PostOptStats,
) -> Result<bool, RouteError> {
    let adj = build_adjacency(edges);
    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);

    // Precompute removable via metadata: (via_idx, pos, layer_0, layer_1).
    let mut via_meta: Vec<(usize, Point, u8, u8)> = Vec::new();
    let mut via_by_pos: FxHashMap<Point, usize> = FxHashMap::default();
    for (vi, v) in vias.iter().enumerate() {
        if via_has_fixed_contact(ctx.static_idx, net, v, trunks) {
            continue;
        }
        let touched = via_touched_layers(ctx.static_idx, ctx.dyn_idx, net, v);
        if touched.len() == 2 {
            via_meta.push((vi, v.via.position, touched[0], touched[1]));
            via_by_pos.insert(v.via.position, vi);
        }
    }
    via_meta.sort_unstable_by_key(|&(_, p, l0, l1)| (p.x.0, p.y.0, l0, l1));

    let board = ctx.static_idx.board();

    for &(vi_a, p_a, l0, l1) in &via_meta {
        ctx.check_cancelled()?;
        for (layer_b, layer_a) in [(l0, l1), (l1, l0)] {
            if !ctx.cfg.routable_layers.contains(&layer_a) {
                continue;
            }
            let Some(inc_b) = adj.get(&(p_a, layer_b)) else {
                continue;
            };
            if inc_b.len() != 1 {
                continue;
            }
            let first_ei = inc_b[0];
            if edges[first_ei].track.width != target_width {
                continue;
            }

            // Walk the degree-2 chain on `layer_b` from `(p_a, layer_b)`.
            let mut bridge_pts = vec![p_a];
            let mut bridge_edges = vec![first_ei];
            let mut cur = other_endpoint(&edges[first_ei].track, p_a);
            bridge_pts.push(cur);

            loop {
                if let Some(&vi_b) = via_by_pos.get(&cur)
                    && vi_b != vi_a
                {
                    // Check `v_b` touches the exact same layer pair `{layer_a, layer_b}` and
                    // has degree 1 on `layer_b`.
                    let b_touches =
                        via_touched_layers(ctx.static_idx, ctx.dyn_idx, net, &vias[vi_b]);
                    let b_deg_b = adj.get(&(cur, layer_b)).map_or(0, Vec::len);
                    if !b_touches.contains(&layer_a) || b_deg_b != 1 {
                        break;
                    }

                    // Found candidate via pair `(vi_a, vi_b)`! Exclude both live candidate vias
                    // so `antipad_web_penalty_nm` does not self-count them in `dyn_idx`.
                    let mut exclude = [DynViaId(0); 2];
                    let mut excl_len = 0;
                    if let Some(vid_a) = vias[vi_a].vid {
                        exclude[excl_len] = vid_a;
                        excl_len += 1;
                    }
                    if let Some(vid_b) = vias[vi_b].vid {
                        exclude[excl_len] = vid_b;
                        excl_len += 1;
                    }
                    let exclude_vias = &exclude[..excl_len];
                    let p_b = cur;
                    let antipad_a = ctx.pour_penalties.antipad_web_penalty_nm(
                        ctx.static_idx,
                        ctx.dyn_idx,
                        p_a,
                        vias[vi_a].via.diameter,
                        vias[vi_a].lo_layer,
                        vias[vi_a].hi_layer,
                        net,
                        exclude_vias,
                    );
                    let antipad_b = ctx.pour_penalties.antipad_web_penalty_nm(
                        ctx.static_idx,
                        ctx.dyn_idx,
                        p_b,
                        vias[vi_b].via.diameter,
                        vias[vi_b].lo_layer,
                        vias[vi_b].hi_layer,
                        net,
                        exclude_vias,
                    );
                    let (old_bridge_cost, old_pour_pen) = evaluate_chain_cost_and_pour_nm_with_axis(
                        ctx.cfg,
                        ctx.pour_penalties,
                        ctx.static_idx.case3_layer_prefer_horiz(),
                        &bridge_pts,
                        layer_b,
                        net,
                    );
                    let old_cost = ctx
                        .cfg
                        .via_cost_nm
                        .saturating_mul(2)
                        .saturating_add(antipad_a)
                        .saturating_add(antipad_b)
                        .saturating_add(old_bridge_cost);

                    if let Some((new_pts, new_cost, new_pour_pen)) =
                        find_promoted_bridge_on_layer(ctx, net, target_width, p_a, p_b, layer_a)?
                        && new_cost < old_cost
                        && new_pour_pen <= old_pour_pen
                    {
                        // Accept promotion! Remove old `layer_b` bridge tracks and both vias.
                        for &ei in &bridge_edges {
                            if let Some(tid) = edges[ei].tid.take() {
                                ctx.dyn_idx.remove_track(tid);
                            }
                        }
                        if let Some(vid_a) = vias[vi_a].vid.take() {
                            ctx.dyn_idx.remove_via(vid_a);
                        }
                        if let Some(vid_b) = vias[vi_b].vid.take() {
                            ctx.dyn_idx.remove_via(vid_b);
                        }

                        // Insert new `layer_a` tracks.
                        let layer_a_id = board.layers[layer_a as usize].id;
                        for w in new_pts.windows(2) {
                            if w[0] != w[1] {
                                let seg = Segment::new(w[0], w[1]);
                                let tid = ctx.dyn_idx.insert_track(seg, target_width, layer_a, net);
                                edges.push(OptEdge {
                                    track: Track {
                                        net,
                                        layer: layer_a_id,
                                        start: w[0],
                                        end: w[1],
                                        width: target_width,
                                    },
                                    layer_idx: layer_a,
                                    tid: Some(tid),
                                });
                            }
                        }

                        edges.retain(|e| e.tid.is_some());
                        vias.retain(|v| v.vid.is_some());
                        stats.via_pairs_promoted += 1;
                        return Ok(true);
                    }
                    break;
                }

                // Continue walking only through unanchored degree-2 vertices of `target_width`.
                if anchors.contains(&(cur, layer_b)) {
                    break;
                }
                let Some(inc_cur) = adj.get(&(cur, layer_b)) else {
                    break;
                };
                if inc_cur.len() != 2 {
                    break;
                }
                let prev_ei = *bridge_edges.last().unwrap();
                let next_ei = if inc_cur[0] == prev_ei {
                    inc_cur[1]
                } else {
                    inc_cur[0]
                };
                if bridge_edges.contains(&next_ei) {
                    break;
                }
                bridge_edges.push(next_ei);
                cur = other_endpoint(&edges[next_ei].track, cur);
                bridge_pts.push(cur);
            }
        }
    }

    Ok(false)
}

/// Try to route a 0-via bridge from `p_a` to `p_b` strictly on `layer_a`:
/// 1. Direct 1- or 2-segment exact octilinear dogleg (fast path).
/// 2. Bounded `500`-pop single-layer Hybrid C2 A\* fallback.
pub(super) fn find_promoted_bridge_on_layer(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    p_a: Point,
    p_b: Point,
    layer_a: u8,
) -> Result<Option<(Vec<Point>, u64, u64)>, RouteError> {
    ctx.check_cancelled()?;
    // 1. Direct 1- or 2-segment octilinear shortcut.
    let mut direct_cands: Vec<Vec<Point>> = Vec::with_capacity(2);
    if p_a == p_b {
        return Ok(Some((vec![p_a], 0, 0)));
    }
    if is_octilinear(p_a, p_b) {
        direct_cands.push(vec![p_a, p_b]);
    } else {
        for mid in octilinear_doglegs(p_a, p_b).into_iter().flatten() {
            direct_cands.push(vec![p_a, mid, p_b]);
        }
    }

    let mut best_direct: Option<(Vec<Point>, u64, u64)> = None;
    for cand in direct_cands {
        let legal = cand.windows(2).all(|w| {
            ctx.is_segment_fully_legal(Segment::new(w[0], w[1]), target_width, layer_a, net)
        });
        if legal {
            let (cost, pour_pen) = evaluate_chain_cost_and_pour_nm_with_axis(
                ctx.cfg,
                ctx.pour_penalties,
                ctx.static_idx.case3_layer_prefer_horiz(),
                &cand,
                layer_a,
                net,
            );
            if best_direct.as_ref().is_none_or(|b| cost < b.1) {
                best_direct = Some((cand, cost, pour_pen));
            }
        }
    }
    if best_direct.is_some() {
        return Ok(best_direct);
    }

    ctx.check_cancelled()?;

    // 2. Bounded 500-pop single-layer A* fallback.
    let params = AstarParams {
        steiner_pitch_nm: ctx.cfg.steiner_pitch_nm.max(100_000),
        local_steiner_pitch_nm: ctx.cfg.local_steiner_pitch_nm.max(50_000),
        via_cost_nm: ctx.cfg.via_cost_nm,
        bend_cost_nm: ctx.cfg.bend_cost_nm,
        layer_bias_factor: ctx.cfg.layer_bias_factor,
        power_layer_surcharge_factor: ctx.cfg.power_layer_surcharge_factor,
        heuristic_weight: 1.0,
        max_pops: VIA_PROMOTION_ASTAR_MAX_POPS,
    };
    let sources = [AstarEndpoint {
        pos: p_a,
        layer_idx: layer_a,
        tag: 0,
    }];
    let targets = [AstarEndpoint {
        pos: p_b,
        layer_idx: layer_a,
        tag: 0,
    }];
    let single_layer = [layer_a];

    let mut evaluator =
        StrictPourDynamicEvaluator::new(ctx.static_idx, ctx.dyn_idx, ctx.pour_penalties);
    let query = AstarQuery {
        static_idx: ctx.static_idx,
        rails: ctx.rails,
        net,
        active_w: target_width,
        routable_layers: &single_layer,
        power_layer_mask: ctx.cfg.power_layer_mask,
        sources: &sources,
        targets: &targets,
        params: &params,
    };
    let res = run_hybrid_c2_astar_with_trunks_observed(
        &query,
        &[],
        ctx.scratch,
        &mut evaluator,
        ctx.counters,
        ctx.observer,
    );
    *ctx.dyn_candidates += evaluator.strict.dyn_candidates;
    *ctx.dyn_dist_calls += evaluator.strict.dist_calls;
    ctx.check_cancelled()?;

    if let Ok(path) = res {
        debug_assert!(
            path.vias.is_empty() && path.chain.iter().all(|&(_, l)| l == layer_a),
            "single-layer A* query must stay on layer {layer_a} with zero vias"
        );
        let pts: Vec<Point> = path.chain.into_iter().map(|(p, _)| p).collect();
        let (cost, pour_pen) = evaluate_chain_cost_and_pour_nm_with_axis(
            ctx.cfg,
            ctx.pour_penalties,
            ctx.static_idx.case3_layer_prefer_horiz(),
            &pts,
            layer_a,
            net,
        );
        return Ok(Some((pts, cost, pour_pen)));
    }
    Ok(None)
}
