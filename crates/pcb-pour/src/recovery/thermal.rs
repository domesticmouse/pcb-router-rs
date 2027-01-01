use pcb_core::observe::{TrackMultiKey, ViaMultiKey, track_multi_key, via_multi_key};
use pcb_core::{
    Board, LayerId, LayerSet, NetId, Pad, Point, Polygon, RouteError, RouteObserver, RouteSeed,
    SeededRouter, Track, Via, ZoneOutline,
};
use rustc_hash::FxHashSet;

use super::{
    CancelOnlyObserver, RecoveryContext, RecoveryState, check_cancelled, has_per_net_regression,
    missing_pad_connections,
};
use crate::pipeline::pour_err_to_route_err;
use crate::{IsolatedThermalIsland, PourResult};

/// Count starved **Thermal Relief** issues on `net_id`: partial spoke resolution
/// (`0 < resolved_spokes < required_spokes`) plus unstitched single-pad isolated thermal islands.
pub(crate) fn count_thermal_relief_issues(pour: &PourResult, net_id: NetId) -> usize {
    let partial = pour
        .starved_thermals
        .iter()
        .filter(|s| {
            s.net == net_id && s.resolved_spokes > 0 && s.resolved_spokes < s.required_spokes
        })
        .count();
    let isolated = pour
        .isolated_thermal_islands
        .iter()
        .filter(|isl| isl.net == net_id)
        .count();
    partial + isolated
}

/// Candidate temporary track/via keepout corridor for unblocking a starved thermal relief pad.
struct ThermalRecoveryCandidate {
    corridor_index: usize,
    polygon: Polygon,
    layers: LayerSet,
    blocking_nets: Vec<NetId>,
}

/// Locked foreign copper sets that thermal recovery must never rip up.
struct ThermalLocks<'a> {
    locked_fanout_tracks: &'a FxHashSet<TrackMultiKey>,
    locked_immutable_vias: &'a FxHashSet<ViaMultiKey>,
    higher_priority_nets: &'a FxHashSet<NetId>,
}

/// Pre-recovery connectivity and starved-thermal baselines used to guard against regressions.
struct ThermalBaselines {
    before_higher_missing: Vec<(NetId, usize)>,
    before_higher_starved: Vec<(NetId, usize)>,
    before_net_missing: usize,
    cur_starved: usize,
}

/// Build the 4 spoke-corridor polygons (`[+X, -X, +Y, -Y]` in pad-local thermal frame) around
/// `pad` for zone `zo`, representing the copper-free keepout footprint needed to unblock a
/// full-width thermal spoke and `min_thickness` pour connection outside `thermal_gap`.
pub(super) fn thermal_spoke_corridors(pad: &Pad, zo: &ZoneOutline) -> [Polygon; 4] {
    let (neg_x, pos_x, neg_y, pos_y) = crate::geom::pad_local_half_extents(&pad.shape);
    let spoke_w = zo.thermal_bridge_width.max(zo.min_thickness).0.max(2) as f64;
    let half_w = spoke_w * 0.5 + (zo.clearance.0.max(0) as f64) + 25_000.0;
    let radial_extra =
        (zo.thermal_gap.0.max(0) + zo.min_thickness.0.max(0) + zo.clearance.0.max(0) + 50_000)
            as f64;
    let center = pad.copper_center();
    let rad = pad.rotation_rad() + crate::geom::default_thermal_spoke_angle_rad(&pad.shape);
    let (sin_r, cos_r) = rad.sin_cos();
    let to_pt = |lx: f64, ly: f64| -> Point {
        let wx = lx * cos_r - ly * sin_r;
        let wy = lx * sin_r + ly * cos_r;
        Point::nm(
            center.x.0 + wx.round() as i64,
            center.y.0 + wy.round() as i64,
        )
    };
    let make_poly = |x0: f64, y0: f64, x1: f64, y1: f64| -> Polygon {
        Polygon::new(vec![
            to_pt(x0, y0),
            to_pt(x1, y0),
            to_pt(x1, y1),
            to_pt(x0, y1),
        ])
    };
    [
        make_poly(pos_x, -half_w, pos_x + radial_extra, half_w),
        make_poly(-(neg_x + radial_extra), -half_w, -neg_x, half_w),
        make_poly(-half_w, pos_y, half_w, pos_y + radial_extra),
        make_poly(-half_w, -(neg_y + radial_extra), half_w, -neg_y),
    ]
}

/// Collect candidate keepout corridors for a starved thermal pad: its 4 spoke corridors on
/// `st_layer`, plus (for any matching unstitched single-pad isolated island) the island's
/// expanded bbox on `st_layer` and own bbox on `LayerSet::All`.
fn collect_thermal_corridors(
    pad: &Pad,
    zo: &ZoneOutline,
    st_layer: LayerId,
    isolated_islands: &[IsolatedThermalIsland],
) -> Vec<(Polygon, LayerSet)> {
    let mut corridor_polys: Vec<(Polygon, LayerSet)> = thermal_spoke_corridors(pad, zo)
        .into_iter()
        .map(|p| (p, LayerSet::Single(st_layer)))
        .collect();
    // For unstitched single-pad isolated islands, also consider:
    // (1) the island's expanded bbox on `st_layer` (to clear tracks fencing it off), and
    // (2) the island's own bbox on `LayerSet::All` (to clear opposite-layer tracks
    //     blocking Phase C from placing a stitching via inside the island).
    let isl_expand = zo.clearance + zo.min_thickness;
    for isl in isolated_islands {
        if isl.net == zo.net
            && isl.layer == st_layer
            && isl.pad == pad.id
            && let Some(ibb) = isl.polygon.bbox()
        {
            let eb = ibb.expand(isl_expand);
            corridor_polys.push((
                Polygon::new(vec![
                    eb.min,
                    Point::new(eb.max.x, eb.min.y),
                    eb.max,
                    Point::new(eb.min.x, eb.max.y),
                ]),
                LayerSet::Single(st_layer),
            ));
            corridor_polys.push((
                Polygon::new(vec![
                    ibb.min,
                    Point::new(ibb.max.x, ibb.min.y),
                    ibb.max,
                    Point::new(ibb.min.x, ibb.max.y),
                ]),
                LayerSet::All,
            ));
        }
    }
    corridor_polys
}

/// Filter `corridor_polys` to those inside the board substrate, clear of fixed foreign pads and
/// locked foreign copper, and blocked by `1..=4` reroutable foreign nets, sorted by fewest
/// blockers then corridor index.
fn find_corridor_blockers(
    board: &Board,
    st_net: NetId,
    st_layer: LayerId,
    corridor_polys: Vec<(Polygon, LayerSet)>,
    rstate: &RecoveryState<'_>,
    locks: &ThermalLocks<'_>,
) -> Vec<ThermalRecoveryCandidate> {
    let mut candidates: Vec<ThermalRecoveryCandidate> = Vec::new();
    for (ci, (poly, ko_layers)) in corridor_polys.into_iter().enumerate() {
        let Some(poly_bb) = poly.bbox() else {
            continue;
        };
        // Skip corridors whose midpoint falls outside the board substrate.
        let mid = Point::nm(
            (poly_bb.min.x.0 + poly_bb.max.x.0) / 2,
            (poly_bb.min.y.0 + poly_bb.max.y.0) / 2,
        );
        if !board.contains_point(mid) {
            continue;
        }
        // Skip single-layer spoke corridors blocked by a fixed foreign pad on `st_layer`.
        if matches!(ko_layers, LayerSet::Single(_)) {
            let hits_foreign_pad = board.pads.iter().any(|fp| {
                fp.net != Some(st_net)
                    && (fp.layers.contains(st_layer) || fp.drill.is_some())
                    && fp.bbox().intersects(poly_bb)
                    && pcb_core::distance::point_to_polygon_distance_nm(fp.copper_center(), &poly)
                        <= (fp.shape.max_extent().0 as f64) * 0.5
            });
            if hits_foreign_pad {
                continue;
            }
        }

        let mut blocking_set: FxHashSet<NetId> = FxHashSet::default();
        let mut hits_locked_foreign = false;
        for tr in rstate.tracks.iter() {
            if !ko_layers.contains(tr.layer) || tr.net == st_net {
                continue;
            }
            let hw = (tr.width.0 as f64) * 0.5;
            let tr_bb = pcb_core::Rect::new(
                Point::nm(tr.start.x.0.min(tr.end.x.0), tr.start.y.0.min(tr.end.y.0)),
                Point::nm(tr.start.x.0.max(tr.end.x.0), tr.start.y.0.max(tr.end.y.0)),
            )
            .expand(tr.width);
            if !tr_bb.intersects(poly_bb) {
                continue;
            }
            if pcb_core::distance::segment_to_polygon_distance_nm(
                pcb_core::Segment::new(tr.start, tr.end),
                &poly,
            ) <= hw + 1.0
            {
                if locks.higher_priority_nets.contains(&tr.net)
                    || locks.locked_fanout_tracks.contains(&track_multi_key(tr))
                {
                    hits_locked_foreign = true;
                    break;
                }
                blocking_set.insert(tr.net);
            }
        }
        if hits_locked_foreign {
            continue;
        }
        for v in rstate.vias.iter() {
            if v.net == st_net
                || !board
                    .layers
                    .iter()
                    .any(|l| ko_layers.contains(l.id) && v.spans_layer(l.id))
            {
                continue;
            }
            let vr = (v.diameter.max(v.drill).0 as f64) * 0.5;
            if pcb_core::distance::point_to_polygon_distance_nm(v.position, &poly) <= vr + 1.0 {
                if locks.higher_priority_nets.contains(&v.net)
                    || locks.locked_immutable_vias.contains(&via_multi_key(v))
                {
                    hits_locked_foreign = true;
                    break;
                }
                blocking_set.insert(v.net);
            }
        }
        if hits_locked_foreign || blocking_set.is_empty() || blocking_set.len() > 4 {
            continue;
        }
        let mut blocking_nets: Vec<NetId> = blocking_set.into_iter().collect();
        blocking_nets.sort_unstable();
        candidates.push(ThermalRecoveryCandidate {
            corridor_index: ci,
            polygon: poly,
            layers: ko_layers,
            blocking_nets,
        });
    }
    candidates.sort_by_key(|c| (c.blocking_nets.len(), c.corridor_index));
    candidates
}

/// Inject a temporary track/via-only keepout for `candidate`, reroute only its blocking foreign
/// nets, refill dirty layers (plus Phase C isolated-island stitching if applicable), and commit
/// into `rstate` iff starved thermal issues strictly decrease with zero regressions.
fn try_reroute_thermal_corridor<R: SeededRouter>(
    inner: &R,
    rcx: &RecoveryContext<'_>,
    rstate: &mut RecoveryState<'_>,
    net_id: NetId,
    pad_name: &str,
    candidate: ThermalRecoveryCandidate,
    baselines: &mut ThermalBaselines,
) -> Result<bool, RouteError> {
    check_cancelled(rcx.observer)?;
    let ThermalRecoveryCandidate {
        polygon: corridor_poly,
        layers: ko_layers,
        blocking_nets,
        ..
    } = candidate;
    let Some(corridor_bb) = corridor_poly.bbox() else {
        return Ok(false);
    };
    let board = rcx.board;
    let state = &mut *rstate.state;
    let tracks = &mut *rstate.tracks;
    let vias = &mut *rstate.vias;
    let stats = &mut *rstate.stats;

    let mut temp_board = board.clone();
    temp_board.keepouts.push(pcb_core::Keepout {
        name: format!("__thermal_spoke_{pad_name}"),
        rect: corridor_bb,
        polygon: Some(corridor_poly),
        layers: ko_layers,
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: true,
            vias: true,
            copper_pours: false,
        },
    });

    let blocking_set: FxHashSet<NetId> = blocking_nets.iter().copied().collect();
    let before_blocker_missing: Vec<(NetId, usize)> = blocking_nets
        .iter()
        .map(|&bn| {
            (
                bn,
                missing_pad_connections(board, bn, tracks, vias, &state.result),
            )
        })
        .collect();

    let mut locked_tracks = Vec::new();
    let mut locked_vias = Vec::new();
    for tr in tracks.iter() {
        if !blocking_set.contains(&tr.net) {
            locked_tracks.push(tr.clone());
        }
    }
    for v in vias.iter() {
        if !blocking_set.contains(&v.net) {
            locked_vias.push(v.clone());
        }
    }
    let skip_nets: Vec<NetId> = board
        .nets
        .iter()
        .map(|n| n.id)
        .filter(|id| !blocking_set.contains(id))
        .collect();

    let seed = RouteSeed {
        locked_tracks,
        locked_vias,
        skip_nets,
        allow_power_layer_tracks: rcx.config.allow_power_layer_tracks,
        ..RouteSeed::default()
    };
    let mut cancel_obs = rcx.observer.map(CancelOnlyObserver);
    let obs_arg = cancel_obs.as_mut().map(|o| o as &mut dyn RouteObserver);
    let routed = match inner.route_seeded_observed(&temp_board, &seed, obs_arg) {
        Ok(out) => out,
        Err(RouteError::Cancelled) => return Err(RouteError::Cancelled),
        Err(_) => return Ok(false),
    };
    stats.tier3_iters += 1;
    stats.inner_iterations = stats
        .inner_iterations
        .saturating_add(routed.stats.iterations);
    stats.record_heap(routed.stats.estimated_heap_bytes);

    let cand_tracks = routed.solution.tracks;
    let mut cand_vias = routed.solution.vias;

    // Only mark layers touched by the rerouted blocking nets (plus `st_layer`) dirty
    // rather than scanning every unchanged track/via on the board.
    let changed_tracks: Vec<Track> = tracks
        .iter()
        .chain(cand_tracks.iter())
        .filter(|t| blocking_set.contains(&t.net))
        .cloned()
        .collect();
    let changed_vias: Vec<Via> = vias
        .iter()
        .chain(cand_vias.iter())
        .filter(|v| blocking_set.contains(&v.net))
        .cloned()
        .collect();
    let dirty = rcx
        .pour
        .dirty_layers_for_copper(board, &changed_tracks, &changed_vias);
    let (mut cand_state, did_fill) = rcx
        .pour
        .refill_for_changes(board, state, &dirty, &cand_tracks, &cand_vias)
        .map_err(pour_err_to_route_err)?;
    if did_fill {
        stats.fill_calls += 1;
    }

    // If rerouting exposed a new isolated thermal island on `net_id`, stitch only
    // isolated thermal islands (Phase C) without re-running Phase B multi-stitching.
    if cand_state
        .result
        .isolated_thermal_islands
        .iter()
        .any(|isl| isl.net == net_id)
    {
        let vias_before = cand_vias.len();
        let placed = crate::stitch::stitch_isolated_thermal_islands(
            board,
            net_id,
            &cand_state.result,
            rcx.pour,
            &cand_tracks,
            &mut cand_vias,
            rcx.config,
        )
        .map_err(pour_err_to_route_err)?;
        if placed != 0 {
            let s_dirty = rcx
                .pour
                .dirty_layers_for_copper(board, &[], &cand_vias[vias_before..]);
            let (next_state, s_fill) = rcx
                .pour
                .refill_for_changes(board, &cand_state, &s_dirty, &cand_tracks, &cand_vias)
                .map_err(pour_err_to_route_err)?;
            cand_state = next_state;
            if s_fill {
                stats.fill_calls += 1;
            }
        }
    }

    if has_per_net_regression(
        board,
        &baselines.before_higher_missing,
        &cand_tracks,
        &cand_vias,
        &cand_state.result,
    ) {
        return Ok(false);
    }
    let higher_starved_regressed = baselines
        .before_higher_starved
        .iter()
        .any(|&(hn, before_s)| count_thermal_relief_issues(&cand_state.result, hn) > before_s);
    if higher_starved_regressed {
        return Ok(false);
    }
    let blocker_regressed = before_blocker_missing.iter().any(|&(bn, before_m)| {
        missing_pad_connections(board, bn, &cand_tracks, &cand_vias, &cand_state.result) > before_m
    });
    if blocker_regressed {
        return Ok(false);
    }
    let after_net_missing =
        missing_pad_connections(board, net_id, &cand_tracks, &cand_vias, &cand_state.result);
    if after_net_missing > baselines.before_net_missing {
        return Ok(false);
    }

    let after_starved = count_thermal_relief_issues(&cand_state.result, net_id);
    if after_starved < baselines.cur_starved {
        baselines.cur_starved = after_starved;
        *tracks = cand_tracks;
        *vias = cand_vias;
        *state = cand_state;
        stats.modified = true;
        return Ok(true);
    }

    Ok(false)
}

/// Targeted rip-up-and-reroute recovery for partially starved **Thermal Relief** pads
/// (`0 < resolved_spokes < required_spokes`).
///
/// For each starved pad of `net_id`, identifies candidate spoke corridors blocked solely by
/// routed foreign tracks/vias (skipping fixed foreign pads and board edges), injects a temporary
/// track/via-only **Keepout** over the best spoke corridor, and re-routes only the blocking
/// foreign net(s) via `inner.route_seeded_observed`. Accepts a candidate iff it strictly reduces
/// the partial starved-thermal count for `net_id` without regressing connectivity for `net_id`,
/// `higher_priority_nets`, or the rerouted blockers.
pub(crate) fn recover_starved_thermals<R: SeededRouter>(
    inner: &R,
    rcx: &RecoveryContext<'_>,
    rstate: &mut RecoveryState<'_>,
    net_id: NetId,
    locked_fanout_tracks: &FxHashSet<TrackMultiKey>,
    locked_immutable_vias: &FxHashSet<ViaMultiKey>,
    higher_priority_nets: &FxHashSet<NetId>,
) -> Result<(), RouteError> {
    let board = rcx.board;
    let cur_starved = count_thermal_relief_issues(&rstate.state.result, net_id);
    if cur_starved == 0 {
        return Ok(());
    }

    let locks = ThermalLocks {
        locked_fanout_tracks,
        locked_immutable_vias,
        higher_priority_nets,
    };
    let mut baselines = ThermalBaselines {
        before_higher_missing: higher_priority_nets
            .iter()
            .map(|&hn| {
                (
                    hn,
                    missing_pad_connections(
                        board,
                        hn,
                        rstate.tracks,
                        rstate.vias,
                        &rstate.state.result,
                    ),
                )
            })
            .collect(),
        before_higher_starved: higher_priority_nets
            .iter()
            .map(|&hn| (hn, count_thermal_relief_issues(&rstate.state.result, hn)))
            .collect(),
        before_net_missing: missing_pad_connections(
            board,
            net_id,
            rstate.tracks,
            rstate.vias,
            &rstate.state.result,
        ),
        cur_starved,
    };

    // Bounded outer rounds (each round resolves at least one starved thermal or stops).
    let max_rounds = cur_starved.clamp(1, 4);
    for _round in 0..max_rounds {
        check_cancelled(rcx.observer)?;
        let mut targets: Vec<(pcb_core::PadId, LayerId, NetId)> = rstate
            .state
            .result
            .starved_thermals
            .iter()
            .filter(|s| {
                s.net == net_id && s.resolved_spokes > 0 && s.resolved_spokes < s.required_spokes
            })
            .map(|s| (s.pad, s.layer, s.net))
            .collect();
        for isl in &rstate.state.result.isolated_thermal_islands {
            if isl.net == net_id && !targets.contains(&(isl.pad, isl.layer, isl.net)) {
                targets.push((isl.pad, isl.layer, isl.net));
            }
        }
        if targets.is_empty() {
            break;
        }

        let mut improved_in_round = false;
        for (st_pad, st_layer, st_net) in targets {
            let Some(pad) = board.pads.iter().find(|p| p.id == st_pad) else {
                continue;
            };
            let Some(zo) = board
                .zones
                .iter()
                .filter(|z| z.net == st_net && z.layer == st_layer)
                .max_by_key(|z| z.priority)
            else {
                continue;
            };

            let corridor_polys = collect_thermal_corridors(
                pad,
                zo,
                st_layer,
                &rstate.state.result.isolated_thermal_islands,
            );
            let candidates =
                find_corridor_blockers(board, st_net, st_layer, corridor_polys, rstate, &locks);

            for candidate in candidates.into_iter().take(4) {
                if try_reroute_thermal_corridor(
                    inner,
                    rcx,
                    rstate,
                    net_id,
                    &pad.name,
                    candidate,
                    &mut baselines,
                )? {
                    improved_in_round = true;
                    break;
                }
            }
            if improved_in_round {
                break;
            }
        }
        if !improved_in_round {
            break;
        }
    }

    Ok(())
}
