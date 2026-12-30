//! Three-tier stranded pad / component recovery ladder (ADR-0008):
//!
//! - **Tier 1**: Off-grid dog-bone fanout (short escape stub + **Through-Via** or direct
//!   same-layer pour tie) for stranded **Surface-Mount Pads (SMD)** or `PadConnection::None` pads.
//! - **Tier 2**: Pour-aware fallback trace via [`SeededRouter::route_seeded`] with live
//!   **Filled Copper Zones** supplied as [`PlaneTrunk`]s (`allow_ripup: false`).
//! - **Tier 3**: Bounded targeted rip-up-and-reroute (`max_recovery_iterations`, default `3`)
//!   that negotiates blocking foreign signal nets alongside the stranded poured net, returning
//!   the best partial solution rather than aborting.

use std::f64::consts::PI;
use std::ops::ControlFlow;

use pcb_core::distance::{point_to_segment_distance_nm, segment_to_pad_distance_nm};
use pcb_core::observe::{TrackMultiKey, ViaMultiKey, track_multi_key, via_multi_key};
use pcb_core::{
    Board, LayerId, LayerRole, NetId, Pad, PlaneTrunk, Point, RouteError, RouteEvent,
    RouteObserver, RouteSeed, SeededRouter, Track, UnionFind, Via,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::PourResult;
use crate::config::{PourPipelineConfig, resolve_escape_max_radius_nm};
use crate::connectivity::{NetIslandRef, analyze_net_components};
use crate::filler::{PourContext, PourState};
use crate::legality::{DynamicCopperIndex, StaticLegalityIndex};
use crate::pipeline::pour_err_to_route_err;
use crate::stitch::{make_through_via, stitch_net_pours};

/// Cancellation-only [`RouteObserver`] wrapper for speculative Tier 2/3 recovery sub-calls.
///
/// Always reports `wants_events() == false` so the inner router skips event construction and
/// geometry cloning while still polling [`RouteObserver::is_cancelled`] at net/iteration bounds.
struct CancelOnlyObserver<'a>(&'a dyn RouteObserver);

impl RouteObserver for CancelOnlyObserver<'_> {
    fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
        if self.0.is_cancelled() {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    }

    fn wants_events(&self) -> bool {
        false
    }

    fn is_cancelled(&self) -> bool {
        self.0.is_cancelled()
    }
}

#[inline]
fn check_cancelled(observer: Option<&dyn RouteObserver>) -> Result<(), RouteError> {
    if observer.is_some_and(RouteObserver::is_cancelled) {
        return Err(RouteError::Cancelled);
    }
    Ok(())
}

/// Telemetry accumulated during Tier 1–3 recovery for a poured net.
#[derive(Clone, Debug, Default)]
pub(crate) struct RecoveryStats {
    pub(crate) tier1_tracks: usize,
    pub(crate) tier1_vias: usize,
    pub(crate) tier2_runs: u32,
    pub(crate) tier3_iters: u32,
    pub(crate) inner_iterations: u32,
    pub(crate) peak_heap_bytes: Option<u64>,
    pub(crate) modified: bool,
    pub(crate) fill_calls: u32,
}

impl RecoveryStats {
    fn record_heap(&mut self, heap: Option<u64>) {
        if let Some(h) = heap {
            self.peak_heap_bytes = Some(self.peak_heap_bytes.map_or(h, |cur| cur.max(h)));
        }
    }
}

/// Collect live poured islands for `net_id` from `pour.zones`.
fn live_islands_for_net<'a>(pour: &'a PourResult, net_id: NetId) -> Vec<NetIslandRef<'a>> {
    let mut islands = Vec::new();
    for zone in &pour.zones {
        if zone.net != net_id {
            continue;
        }
        for poly in &zone.polygons {
            if poly.is_valid() {
                islands.push(NetIslandRef {
                    layer: zone.layer,
                    polygon: poly,
                    area_nm2: poly.area_nm2(),
                });
            }
        }
    }
    islands
}

/// Count how many missing links remain to connect all pad-bearing components of `net_id`.
pub(crate) fn missing_pad_connections(
    board: &Board,
    net_id: NetId,
    tracks: &[Track],
    vias: &[Via],
    pour: &PourResult,
) -> usize {
    let islands = live_islands_for_net(pour, net_id);
    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    analysis.pad_bearing_count.saturating_sub(1)
}

/// Build one [`PlaneTrunk`] per live `FilledPolygon` island of `net_id` so disconnected
/// same-layer islands are never falsely unified into a single trunk component.
fn plane_trunks_for_net(pour: &PourResult, net_id: NetId) -> Vec<PlaneTrunk> {
    let mut trunks = Vec::new();
    for zone in &pour.zones {
        if zone.net != net_id {
            continue;
        }
        for poly in &zone.polygons {
            if poly.is_valid() {
                trunks.push(PlaneTrunk {
                    net: net_id,
                    layer: zone.layer,
                    polygons: vec![poly.clone()],
                });
            }
        }
    }
    trunks
}

/// Snapshot `missing_pad_connections` per net in deterministic `NetId` order.
fn snapshot_missing_by_net(
    board: &Board,
    nets: &FxHashSet<NetId>,
    tracks: &[Track],
    vias: &[Via],
    pour: &PourResult,
) -> Vec<(NetId, usize)> {
    let mut ordered: Vec<NetId> = nets.iter().copied().collect();
    ordered.sort_unstable();
    ordered
        .into_iter()
        .map(|n| (n, missing_pad_connections(board, n, tracks, vias, pour)))
        .collect()
}

/// Returns `true` if any net in `before` regressed (`after_missing > before_missing`).
fn has_per_net_regression(
    board: &Board,
    before: &[(NetId, usize)],
    tracks: &[Track],
    vias: &[Via],
    pour: &PourResult,
) -> bool {
    before
        .iter()
        .any(|&(n, prev)| missing_pad_connections(board, n, tracks, vias, pour) > prev)
}

/// Acceptance ordering for Tier 2/3 recovery candidates: commit only when
/// `(net_missing, sum_blocker_missing)` strictly improves, or matches with strictly shorter
/// wirelength (`cand_wl + 1.0 < best_wl`).
#[inline]
fn is_better_recovery_candidate(
    cand_key: (usize, usize),
    best_key: (usize, usize),
    cand_wl: f64,
    best_wl: f64,
) -> bool {
    cand_key < best_key || (cand_key == best_key && cand_wl + 1.0 < best_wl)
}

/// Collect all routable copper layers on which `pad` is flashed, in deterministic `board.layers`
/// stackup order, respecting the `LayerRole::Power` / `LayerRole::Jumper` track ban (ADR-0009).
fn pad_routable_layers(board: &Board, pad: &Pad, allow_power_layer_tracks: bool) -> Vec<LayerId> {
    board
        .layers
        .iter()
        .filter(|layer| {
            pad.layers.contains(layer.id)
                && match layer.role {
                    LayerRole::Signal | LayerRole::Mixed => true,
                    LayerRole::Power => allow_power_layer_tracks,
                    LayerRole::Jumper => false,
                }
        })
        .map(|layer| layer.id)
        .collect()
}

/// Tier 1: Off-grid dog-bone fanout for stranded pads on `net_id`.
///
/// Shares a single live-island [`NetComponentAnalysis`] between disconnect detection and dog-bone
/// placement, returning the number of missing pad connections observed *before* Tier 1 ran.
///
/// For each pad in a minority pad-bearing component, searches concentric off-grid rings
/// within `dogbone_max_radius_nm` (default `2 * (via_diameter + eff_clearance)`) for the
/// shortest DRC-legal escape stub + **Through-Via** (or direct via-in-pad when permitted,
/// or direct same-layer stub into a live pour) that joins it to another pad-bearing component.
#[expect(clippy::too_many_arguments)]
pub(crate) fn recover_tier1_dogbone(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    legality: &StaticLegalityIndex,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
) -> usize {
    let islands = live_islands_for_net(pour, net_id);
    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    let missing_before = analysis.pad_bearing_count.saturating_sub(1);
    if missing_before == 0 {
        return 0;
    }

    let pads: Vec<&Pad> = board
        .pads
        .iter()
        .filter(|p| p.net == Some(net_id))
        .collect();

    // Track component merges as dog-bones are placed.
    let mut comp_uf = UnionFind::new(analysis.component_count);
    let mut dynamic = DynamicCopperIndex::new(board, tracks, vias);

    // Identify the largest pad-bearing component (preferring most pads, then largest pour area).
    let mut comp_pad_count = vec![0usize; analysis.component_count];
    for &c in &analysis.pad_comp {
        comp_pad_count[c] += 1;
    }
    let mut comp_area = vec![0u128; analysis.component_count];
    for (idx, isl) in islands.iter().enumerate() {
        comp_area[analysis.island_comp[idx]] =
            comp_area[analysis.island_comp[idx]].saturating_add(isl.area_nm2);
    }

    let primary_comp = (0..analysis.component_count)
        .filter(|&c| analysis.comp_has_pad[c])
        .max_by_key(|&c| (comp_pad_count[c], comp_area[c]))
        .unwrap_or(0);

    let eff_clr = board.effective_clearance(Some(net_id), None);
    let via_d = board.rules.via_diameter.0;
    let via_r = (via_d + 1) / 2;
    let track_w = board.effective_trace_width(net_id);
    let board_diag = (board.outline.width().0.max(0) as f64)
        .hypot(board.outline.height().0.max(0) as f64)
        .ceil() as i64;
    let max_radius = resolve_escape_max_radius_nm(
        config.dogbone_max_radius_nm,
        board.rules.via_diameter,
        track_w,
        eff_clr,
    )
    .min(board_diag);

    const RING_STEP_NM: i64 = 125_000; // 0.125 mm
    const NUM_ANGLES: usize = 16; // includes all 8 octilinear directions

    // Try every pad not yet in `primary_comp` (and if primary_comp has no islands, try all).
    for (pi, &pad) in pads.iter().enumerate() {
        if comp_uf.connected(analysis.pad_comp[pi], primary_comp) {
            continue;
        }

        let routable_layers = pad_routable_layers(board, pad, config.allow_power_layer_tracks);
        if routable_layers.is_empty() {
            continue;
        }

        // Helper: find which different pad-bearing component (if any) a via at `pt` reaches.
        let via_hits_other_comp = |pt: Point, comp_uf: &mut UnionFind| -> Option<usize> {
            let cur_my = comp_uf.find(analysis.pad_comp[pi]);
            for (idx, isl) in islands.iter().enumerate() {
                if isl.polygon.contains_point(pt) {
                    let rc = comp_uf.find(analysis.island_comp[idx]);
                    if rc != cur_my && analysis.comp_has_pad[analysis.island_comp[idx]] {
                        return Some(rc);
                    }
                }
            }
            None
        };

        // 1. Direct via-in-pad when permitted.
        if board.rules.allow_via_in_pad
            && pad.drill.is_none()
            && legality.is_via_legal_indexed(board, net_id, pad.position, tracks, vias, &dynamic, 0)
            && let Some(hit_comp) = via_hits_other_comp(pad.position, &mut comp_uf)
            && let Some(via) = make_through_via(board, net_id, pad.position)
        {
            let vi = vias.len();
            vias.push(via);
            dynamic.push_via(vi, &vias[vi]);
            stats.tier1_vias += 1;
            stats.modified = true;
            comp_uf.union(analysis.pad_comp[pi], hit_comp);
            continue;
        }

        // 2. Search concentric off-grid rings width-first down `neckdown_width_ladder` across all
        //    routable flashed layers for the shortest legal dog-bone stub + via (or direct
        //    same-layer stub into a live pour, preferred over a via on the same ring) with
        //    deterministic stackup layer-order tie-breaking (ADR-0014).
        let pad_min_half = pad.shape.min_extent().0 / 2;
        let min_via_r = if board.rules.allow_via_in_pad && pad.drill.is_none() {
            RING_STEP_NM
        } else {
            pad_min_half.saturating_add(via_r).saturating_add(25_000)
        };

        let width_ladder = board.neckdown_width_ladder(net_id, pad);
        for w in width_ladder {
            let mut best_via_candidate: Option<(LayerId, Point, usize)> = None;
            let mut best_stub_only: Option<(LayerId, Point, usize)> = None;

            let mut r = RING_STEP_NM;
            while r <= max_radius {
                for &pad_layer in &routable_layers {
                    for k in 0..NUM_ANGLES {
                        let angle = (k as f64) * (2.0 * PI / (NUM_ANGLES as f64));
                        let cx = pad
                            .position
                            .x
                            .0
                            .saturating_add(((r as f64) * angle.cos()).round() as i64);
                        let cy = pad
                            .position
                            .y
                            .0
                            .saturating_add(((r as f64) * angle.sin()).round() as i64);
                        let pt = Point::nm(cx, cy);

                        // Check direct same-layer stub to live pour (no via needed!).
                        if best_stub_only.is_none() {
                            let cur_my = comp_uf.find(analysis.pad_comp[pi]);
                            let mut same_layer_hit = None;
                            for (idx, isl) in islands.iter().enumerate() {
                                if isl.layer == pad_layer && isl.polygon.contains_point(pt) {
                                    let rc = comp_uf.find(analysis.island_comp[idx]);
                                    if rc != cur_my
                                        && analysis.comp_has_pad[analysis.island_comp[idx]]
                                    {
                                        same_layer_hit = Some(rc);
                                        break;
                                    }
                                }
                            }
                            if let Some(hit_comp) = same_layer_hit
                                && legality.is_track_legal_indexed(
                                    board,
                                    net_id,
                                    pad_layer,
                                    pad.position,
                                    pt,
                                    w,
                                    tracks,
                                    vias,
                                    &dynamic,
                                )
                            {
                                best_stub_only = Some((pad_layer, pt, hit_comp));
                            }
                        }

                        // Check dog-bone stub + Through-Via.
                        if r >= min_via_r
                            && best_via_candidate.is_none()
                            && let Some(hit_comp) = via_hits_other_comp(pt, &mut comp_uf)
                            && legality
                                .is_via_legal_indexed(board, net_id, pt, tracks, vias, &dynamic, 0)
                            && legality.is_track_legal_indexed(
                                board,
                                net_id,
                                pad_layer,
                                pad.position,
                                pt,
                                w,
                                tracks,
                                vias,
                                &dynamic,
                            )
                        {
                            best_via_candidate = Some((pad_layer, pt, hit_comp));
                        }
                    }
                }

                if best_stub_only.is_some() || best_via_candidate.is_some() {
                    break;
                }
                let Some(next_r) = r.checked_add(RING_STEP_NM) else {
                    break;
                };
                r = next_r;
            }

            if let Some((pad_layer, pt, hit_comp)) = best_stub_only {
                let ti = tracks.len();
                tracks.push(Track {
                    net: net_id,
                    layer: pad_layer,
                    start: pad.position,
                    end: pt,
                    width: w,
                });
                dynamic.push_track(ti, &tracks[ti]);
                stats.tier1_tracks += 1;
                stats.modified = true;
                comp_uf.union(analysis.pad_comp[pi], hit_comp);
                break;
            } else if let Some((pad_layer, pt, hit_comp)) = best_via_candidate
                && let Some(via) = make_through_via(board, net_id, pt)
            {
                let ti = tracks.len();
                tracks.push(Track {
                    net: net_id,
                    layer: pad_layer,
                    start: pad.position,
                    end: pt,
                    width: w,
                });
                dynamic.push_track(ti, &tracks[ti]);
                let vi = vias.len();
                vias.push(via);
                dynamic.push_via(vi, &vias[vi]);
                stats.tier1_tracks += 1;
                stats.tier1_vias += 1;
                stats.modified = true;
                comp_uf.union(analysis.pad_comp[pi], hit_comp);
                break;
            }
        }
    }

    missing_before
}

/// Tier 2: Pour-aware fallback trace via `inner.route_seeded_observed` with `PlaneTrunk`s and
/// `allow_ripup: false`.
#[expect(clippy::too_many_arguments)]
pub(crate) fn recover_tier2_pour_aware<R: SeededRouter>(
    inner: &R,
    board: &Board,
    net_id: NetId,
    ctx: &PourContext,
    state: &mut PourState,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    higher_priority_nets: &FxHashSet<NetId>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
    observer: Option<&dyn RouteObserver>,
) -> Result<(), RouteError> {
    check_cancelled(observer)?;
    let before_missing = missing_pad_connections(board, net_id, tracks, vias, &state.result);
    if before_missing == 0 {
        return Ok(());
    }
    let before_wirelength: f64 = tracks.iter().map(Track::length_nm).sum();
    let before_higher_missing =
        snapshot_missing_by_net(board, higher_priority_nets, tracks, vias, &state.result);

    let skip_nets: Vec<NetId> = board
        .nets
        .iter()
        .map(|n| n.id)
        .filter(|&id| id != net_id)
        .collect();
    let plane_trunks = plane_trunks_for_net(&state.result, net_id);

    let seed = RouteSeed {
        locked_tracks: tracks.clone(),
        locked_vias: vias.clone(),
        existing_tracks: Vec::new(),
        existing_vias: Vec::new(),
        skip_nets,
        plane_trunks,
        allow_power_layer_tracks: config.allow_power_layer_tracks,
        allow_ripup: false,
    };

    stats.tier2_runs += 1;
    let mut cancel_obs = observer.map(CancelOnlyObserver);
    let route_res = inner.route_seeded_observed(
        board,
        &seed,
        cancel_obs.as_mut().map(|o| o as &mut dyn RouteObserver),
    );
    let out = match route_res {
        Ok(out) => out,
        Err(RouteError::Cancelled) => return Err(RouteError::Cancelled),
        Err(_) => return Ok(()),
    };
    check_cancelled(observer)?;
    stats.inner_iterations = stats.inner_iterations.saturating_add(out.stats.iterations);
    let pour_live_bytes = ctx.live_heap_bytes(state);
    stats.record_heap(
        out.stats
            .estimated_heap_bytes
            .map(|h| h.saturating_add(pour_live_bytes)),
    );

    // Tier 2 uses `allow_ripup: false` and skips all other nets, so only `net_id` copper changed.
    let mut changed_net_layers: Vec<(NetId, LayerId)> = Vec::new();
    for tr in out.solution.tracks.iter().filter(|t| t.net == net_id) {
        changed_net_layers.push((net_id, tr.layer));
    }
    for v in out.solution.vias.iter().filter(|v| v.net == net_id) {
        for layer in &board.layers {
            if v.spans_layer(layer.id) {
                changed_net_layers.push((net_id, layer.id));
            }
        }
    }
    let dirty_layers = ctx.dirty_layers_for_nets(board, &changed_net_layers);

    let (cand_state, did_fill) = ctx
        .refill_for_changes(
            board,
            state,
            &dirty_layers,
            &out.solution.tracks,
            &out.solution.vias,
        )
        .map_err(pour_err_to_route_err)?;
    if did_fill {
        stats.fill_calls += 1;
    }

    if has_per_net_regression(
        board,
        &before_higher_missing,
        &out.solution.tracks,
        &out.solution.vias,
        &cand_state.result,
    ) {
        return Ok(());
    }

    let after_missing = missing_pad_connections(
        board,
        net_id,
        &out.solution.tracks,
        &out.solution.vias,
        &cand_state.result,
    );
    let cand_wl: f64 = out.solution.tracks.iter().map(Track::length_nm).sum();
    if is_better_recovery_candidate(
        (after_missing, 0),
        (before_missing, 0),
        cand_wl,
        before_wirelength,
    ) {
        *tracks = out.solution.tracks;
        *vias = out.solution.vias;
        *state = cand_state;
        stats.modified = true;
    }

    Ok(())
}

/// Select up to `per_pad_count` closest blocking foreign routed nets for EACH stranded pad
/// of `net_id` (excluding nets in `higher_priority_nets`).
fn select_blocking_foreign_nets_per_pad(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    tracks: &[Track],
    vias: &[Via],
    higher_priority_nets: &FxHashSet<NetId>,
    per_pad_count: usize,
) -> FxHashSet<NetId> {
    let islands = live_islands_for_net(pour, net_id);
    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    if analysis.pad_bearing_count < 2 {
        return FxHashSet::default();
    }

    let pads: Vec<&Pad> = board
        .pads
        .iter()
        .filter(|p| p.net == Some(net_id))
        .collect();

    let mut comp_counts = vec![0usize; analysis.component_count];
    for &c in &analysis.pad_comp {
        comp_counts[c] += 1;
    }
    let primary_comp = (0..analysis.component_count)
        .filter(|&c| analysis.comp_has_pad[c])
        .max_by_key(|&c| comp_counts[c])
        .unwrap_or(0);

    let stranded_pads: Vec<&Pad> = pads
        .iter()
        .enumerate()
        .filter(|&(i, _)| analysis.pad_comp[i] != primary_comp)
        .map(|(_, &p)| p)
        .collect();
    if stranded_pads.is_empty() {
        return FxHashSet::default();
    }

    let mut selected = FxHashSet::default();
    for &pad in &stranded_pads {
        let mut min_dist_by_net: FxHashMap<NetId, f64> = FxHashMap::default();
        for tr in tracks {
            if tr.net == net_id || higher_priority_nets.contains(&tr.net) {
                continue;
            }
            let d = segment_to_pad_distance_nm(tr.segment(), pad);
            min_dist_by_net
                .entry(tr.net)
                .and_modify(|cur| *cur = cur.min(d))
                .or_insert(d);
        }
        for v in vias {
            if v.net == net_id || higher_priority_nets.contains(&v.net) {
                continue;
            }
            let d = point_to_segment_distance_nm(
                v.position,
                pcb_core::Segment::new(pad.position, pad.position),
            );
            min_dist_by_net
                .entry(v.net)
                .and_modify(|cur| *cur = cur.min(d))
                .or_insert(d);
        }

        let mut ranked: Vec<(NetId, f64)> = min_dist_by_net.into_iter().collect();
        ranked.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)));
        for (bn, _) in ranked.into_iter().take(per_pad_count) {
            selected.insert(bn);
        }
    }

    selected
}

/// Tier 3: Bounded targeted rip-up-and-reroute (`config.max_recovery_iterations`, default `3`).
///
/// Rips up the closest blocking foreign signal nets around each stranded pad alongside `net_id`,
/// re-routes them via `inner.route_seeded_observed(..., allow_ripup: true)`, re-pours, re-stitches,
/// and returns the best partial solution seen across iterations without ever aborting (except on
/// cooperative cancellation via `RouteError::Cancelled`).
#[expect(clippy::too_many_arguments)]
pub(crate) fn recover_tier3_bounded_ripup<R: SeededRouter>(
    inner: &R,
    board: &Board,
    net_id: NetId,
    ctx: &PourContext,
    state: &mut PourState,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    locked_fanout_tracks: &FxHashSet<TrackMultiKey>,
    locked_immutable_vias: &FxHashSet<ViaMultiKey>,
    higher_priority_nets: &FxHashSet<NetId>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
    observer: Option<&dyn RouteObserver>,
) -> Result<(), RouteError> {
    check_cancelled(observer)?;
    if config.max_recovery_iterations == 0 {
        return Ok(());
    }

    let initial_missing = missing_pad_connections(board, net_id, tracks, vias, &state.result);
    if initial_missing == 0 {
        return Ok(());
    }

    let mut best_net_missing = initial_missing;
    let mut best_wirelength: f64 = tracks.iter().map(Track::length_nm).sum();

    for iter in 0..config.max_recovery_iterations {
        check_cancelled(observer)?;
        let per_pad_count = ((iter as usize) + 1) * 2;
        let selected_blockers = select_blocking_foreign_nets_per_pad(
            board,
            net_id,
            &state.result,
            tracks,
            vias,
            higher_priority_nets,
            per_pad_count,
        );
        if selected_blockers.is_empty() {
            break;
        }
        stats.tier3_iters += 1;

        let before_higher_missing =
            snapshot_missing_by_net(board, higher_priority_nets, tracks, vias, &state.result);
        let before_blocker_missing =
            snapshot_missing_by_net(board, &selected_blockers, tracks, vias, &state.result);
        let before_blocker_sum: usize = before_blocker_missing.iter().map(|&(_, m)| m).sum();

        let mut locked_tracks = Vec::new();
        let mut existing_tracks = Vec::new();
        for tr in tracks.iter() {
            let is_locked_fanout = locked_fanout_tracks.contains(&track_multi_key(tr));
            if !is_locked_fanout && (selected_blockers.contains(&tr.net) || tr.net == net_id) {
                existing_tracks.push(tr.clone());
            } else {
                locked_tracks.push(tr.clone());
            }
        }

        let mut locked_vias = Vec::new();
        let mut existing_vias = Vec::new();
        for v in vias.iter() {
            let is_immutable = locked_immutable_vias.contains(&via_multi_key(v));
            if !is_immutable && (selected_blockers.contains(&v.net) || v.net == net_id) {
                existing_vias.push(v.clone());
            } else {
                // Keep Stage 0 Plane Fanout vias, Phase A/B Stitching Vias, and all non-ripped
                // nets' vias locked.
                locked_vias.push(v.clone());
            }
        }

        let skip_nets: Vec<NetId> = board
            .nets
            .iter()
            .map(|n| n.id)
            .filter(|id| *id != net_id && !selected_blockers.contains(id))
            .collect();

        // Supply live pours of `net_id` as PlaneTrunks so `net_id` only needs to route its
        // stranded components into the pour while blocking signal nets shift out of the way.
        let plane_trunks = plane_trunks_for_net(&state.result, net_id);

        // Collect `(net, layer)` pairs from ripped-up copper before moving into `seed`.
        let mut changed_net_layers: Vec<(NetId, LayerId)> = Vec::new();
        for tr in &existing_tracks {
            changed_net_layers.push((tr.net, tr.layer));
        }
        for v in &existing_vias {
            for layer in &board.layers {
                if v.spans_layer(layer.id) {
                    changed_net_layers.push((v.net, layer.id));
                }
            }
        }

        let seed = RouteSeed {
            locked_tracks,
            locked_vias,
            existing_tracks,
            existing_vias,
            skip_nets,
            plane_trunks,
            allow_power_layer_tracks: config.allow_power_layer_tracks,
            allow_ripup: true,
        };

        let mut cancel_obs = observer.map(CancelOnlyObserver);
        let route_res = inner.route_seeded_observed(
            board,
            &seed,
            cancel_obs.as_mut().map(|o| o as &mut dyn RouteObserver),
        );
        let out = match route_res {
            Ok(out) => out,
            Err(RouteError::Cancelled) => return Err(RouteError::Cancelled),
            Err(_) => continue,
        };
        check_cancelled(observer)?;
        stats.inner_iterations = stats.inner_iterations.saturating_add(out.stats.iterations);
        let pour_live_bytes = ctx.live_heap_bytes(state);
        stats.record_heap(
            out.stats
                .estimated_heap_bytes
                .map(|h| h.saturating_add(pour_live_bytes)),
        );

        let mut cand_tracks = out.solution.tracks;
        let mut cand_vias = out.solution.vias;

        for tr in &cand_tracks {
            if tr.net == net_id || selected_blockers.contains(&tr.net) {
                changed_net_layers.push((tr.net, tr.layer));
            }
        }
        for v in &cand_vias {
            if v.net == net_id || selected_blockers.contains(&v.net) {
                for layer in &board.layers {
                    if v.spans_layer(layer.id) {
                        changed_net_layers.push((v.net, layer.id));
                    }
                }
            }
        }
        let dirty_layers = ctx.dirty_layers_for_nets(board, &changed_net_layers);

        let (mut cand_state, did_fill) = ctx
            .refill_for_changes(board, state, &dirty_layers, &cand_tracks, &cand_vias)
            .map_err(pour_err_to_route_err)?;
        if did_fill {
            stats.fill_calls += 1;
        }
        check_cancelled(observer)?;

        // Re-stitch and try Tier 1 dog-bone on the newly opened space.
        let vias_before_stitch = cand_vias.len();
        let stitch_out = stitch_net_pours(
            board,
            net_id,
            &cand_state.result,
            ctx,
            &cand_tracks,
            &mut cand_vias,
            config,
        )
        .map_err(pour_err_to_route_err)?;
        if stitch_out.placed_vias != 0 {
            let stitch_dirty =
                ctx.dirty_layers_for_copper(board, &[], &cand_vias[vias_before_stitch..]);
            let (next_state, did_fill) = ctx
                .refill_for_changes(board, &cand_state, &stitch_dirty, &cand_tracks, &cand_vias)
                .map_err(pour_err_to_route_err)?;
            cand_state = next_state;
            if did_fill {
                stats.fill_calls += 1;
            }
        }
        check_cancelled(observer)?;
        let tracks_before_t1 = cand_tracks.len();
        let vias_before_t1 = cand_vias.len();
        let mut tmp_stats = RecoveryStats::default();
        recover_tier1_dogbone(
            board,
            net_id,
            &cand_state.result,
            &ctx.legality,
            &mut cand_tracks,
            &mut cand_vias,
            config,
            &mut tmp_stats,
        );
        if tmp_stats.modified {
            let t1_dirty = ctx.dirty_layers_for_copper(
                board,
                &cand_tracks[tracks_before_t1..],
                &cand_vias[vias_before_t1..],
            );
            let (next_state, did_fill) = ctx
                .refill_for_changes(board, &cand_state, &t1_dirty, &cand_tracks, &cand_vias)
                .map_err(pour_err_to_route_err)?;
            cand_state = next_state;
            if did_fill {
                stats.fill_calls += 1;
            }
        }

        // Hard non-regression gates: reject if any net in `higher_priority_nets` or
        // `selected_blockers` regressed (`after_missing > before_missing`).
        if has_per_net_regression(
            board,
            &before_higher_missing,
            &cand_tracks,
            &cand_vias,
            &cand_state.result,
        ) {
            continue;
        }

        let mut blocker_regressed = false;
        let mut blocker_missing_sum = 0usize;
        for &(bn, before_m) in &before_blocker_missing {
            let after_m =
                missing_pad_connections(board, bn, &cand_tracks, &cand_vias, &cand_state.result);
            if after_m > before_m {
                blocker_regressed = true;
                break;
            }
            blocker_missing_sum += after_m;
        }
        if blocker_regressed {
            continue;
        }

        let net_missing =
            missing_pad_connections(board, net_id, &cand_tracks, &cand_vias, &cand_state.result);
        let cand_wl: f64 = cand_tracks.iter().map(Track::length_nm).sum();

        if is_better_recovery_candidate(
            (net_missing, blocker_missing_sum),
            (best_net_missing, before_blocker_sum),
            cand_wl,
            best_wirelength,
        ) {
            best_net_missing = net_missing;
            best_wirelength = cand_wl;
            *tracks = cand_tracks;
            *vias = cand_vias;
            *state = cand_state;
            stats.modified = true;
            if best_net_missing == 0 {
                break;
            }
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::filler::fill_zones;
    use pcb_core::{
        DesignRules, FilledPolygon, FilledZone, FilledZoneKind, IslandRemoval, Layer, LayerSet,
        Net, Nm, PadConnection, PadId, PadShape, Polygon, Rect, RouteError, RouteOutput,
        RouteStats, Router, RoutingSolution, ZoneOutline,
    };
    use std::sync::atomic::{AtomicUsize, Ordering};

    fn recover_tier1_dogbone(
        board: &Board,
        net_id: NetId,
        pour: &PourResult,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        config: &PourPipelineConfig,
        stats: &mut RecoveryStats,
    ) {
        let legality = StaticLegalityIndex::new(board);
        let _ = super::recover_tier1_dogbone(
            board, net_id, pour, &legality, tracks, vias, config, stats,
        );
    }

    #[expect(clippy::too_many_arguments)]
    fn recover_tier2_pour_aware<R: SeededRouter>(
        inner: &R,
        board: &Board,
        net_id: NetId,
        pour: &mut PourResult,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        config: &PourPipelineConfig,
        stats: &mut RecoveryStats,
    ) -> Result<(), RouteError> {
        let ctx = PourContext::new(board).map_err(pour_err_to_route_err)?;
        let mut state = if board.zones.is_empty() {
            PourState {
                candidates_by_layer: vec![std::sync::Arc::from([]); board.layers.len()],
                result: pour.clone(),
            }
        } else {
            ctx.fill_initial(board, tracks, vias)
                .map_err(pour_err_to_route_err)?
        };
        let empty_higher = FxHashSet::default();
        super::recover_tier2_pour_aware(
            inner,
            board,
            net_id,
            &ctx,
            &mut state,
            tracks,
            vias,
            &empty_higher,
            config,
            stats,
            None,
        )?;
        *pour = state.result;
        Ok(())
    }

    #[expect(clippy::too_many_arguments)]
    fn recover_tier3_bounded_ripup<R: SeededRouter>(
        inner: &R,
        board: &Board,
        net_id: NetId,
        pour: &mut PourResult,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        locked_fanout_tracks: &FxHashSet<TrackMultiKey>,
        higher_priority_nets: &FxHashSet<NetId>,
        config: &PourPipelineConfig,
        stats: &mut RecoveryStats,
    ) -> Result<(), RouteError> {
        let ctx = PourContext::new(board).map_err(pour_err_to_route_err)?;
        let mut state = if board.zones.is_empty() {
            PourState {
                candidates_by_layer: vec![std::sync::Arc::from([]); board.layers.len()],
                result: pour.clone(),
            }
        } else {
            ctx.fill_initial(board, tracks, vias)
                .map_err(pour_err_to_route_err)?
        };
        let empty_locked_vias = FxHashSet::default();
        super::recover_tier3_bounded_ripup(
            inner,
            board,
            net_id,
            &ctx,
            &mut state,
            tracks,
            vias,
            locked_fanout_tracks,
            &empty_locked_vias,
            higher_priority_nets,
            config,
            stats,
            None,
        )?;
        *pour = state.result;
        Ok(())
    }

    fn filled_zone(net: NetId, layer: LayerId, polygons: Vec<FilledPolygon>) -> FilledZone {
        FilledZone {
            net,
            layer,
            kind: FilledZoneKind::default(),
            clearance: None,
            polygons,
        }
    }

    fn rect_poly(x0: i64, y0: i64, x1: i64, y1: i64) -> FilledPolygon {
        FilledPolygon::new(
            Polygon::new(vec![
                Point::nm(x0, y0),
                Point::nm(x1, y0),
                Point::nm(x1, y1),
                Point::nm(x0, y1),
            ]),
            Vec::new(),
        )
    }

    fn make_zone_outline(
        net: NetId,
        layer: LayerId,
        x0: i64,
        y0: i64,
        x1: i64,
        y1: i64,
    ) -> ZoneOutline {
        ZoneOutline {
            net,
            layer,
            outline: Polygon::new(vec![
                Point::nm(x0, y0),
                Point::nm(x1, y0),
                Point::nm(x1, y1),
                Point::nm(x0, y1),
            ]),
            priority: 0,
            clearance: Nm(200_000),
            min_thickness: Nm(200_000),
            pad_connection: PadConnection::Thermal,
            thermal_gap: Nm(200_000),
            thermal_bridge_width: Nm(200_000),
            island_removal: IslandRemoval::Always,
        }
    }

    fn two_layer_board(nets: Vec<Net>, pads: Vec<Pad>) -> Board {
        Board {
            name: "recovery-test".into(),
            outline: Rect::new(Point::nm(0, 0), Point::nm(20_000_000, 20_000_000)),
            outline_polygon: None,
            cutouts: Vec::new(),
            layers: vec![
                Layer {
                    id: LayerId(0),
                    name: "F.Cu".into(),
                    role: LayerRole::Signal,
                },
                Layer {
                    id: LayerId(1),
                    name: "B.Cu".into(),
                    role: LayerRole::Signal,
                },
            ],
            nets,
            pads,
            keepouts: Vec::new(),
            zones: Vec::new(),
            rules: DesignRules {
                trace_width: Nm(200_000),
                clearance: Nm(200_000),
                min_clearance: Some(Nm(200_000)),
                via_diameter: Nm(300_000),
                via_drill: Nm(150_000),
                edge_clearance: Nm(300_000),
                allow_via_in_pad: false,
                ..DesignRules::default()
            },
        }
    }

    fn smd_pad(id: u32, net: NetId, layer: LayerId, x: i64, y: i64, d: i64) -> Pad {
        Pad {
            id: PadId(id),
            name: format!("P{id}"),
            position: Point::nm(x, y),
            shape: PadShape::Circle { diameter: Nm(d) },
            rotation_mdeg: 0,
            layers: LayerSet::Single(layer),
            net: Some(net),
            drill: None,
            zone_connect: None,
        }
    }

    fn tht_pad(id: u32, net: NetId, x: i64, y: i64, d: i64) -> Pad {
        Pad {
            id: PadId(id),
            name: format!("T{id}"),
            position: Point::nm(x, y),
            shape: PadShape::Circle { diameter: Nm(d) },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net: Some(net),
            drill: Some(Nm(d / 2)),
            zone_connect: None,
        }
    }

    fn net(id: u32, name: &str) -> Net {
        Net {
            id: NetId(id),
            name: name.into(),
            trace_width: None,
            min_trace_width: None,
            clearance: None,
        }
    }

    struct MockRouter<F>
    where
        F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
    {
        calls: AtomicUsize,
        handler: F,
    }

    impl<F> MockRouter<F>
    where
        F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
    {
        fn new(handler: F) -> Self {
            Self {
                calls: AtomicUsize::new(0),
                handler,
            }
        }
    }

    impl<F> Router for MockRouter<F>
    where
        F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
    {
        fn name(&self) -> &str {
            "mock"
        }

        fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
            Ok(RouteOutput::default())
        }
    }

    impl<F> SeededRouter for MockRouter<F>
    where
        F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
    {
        fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
            let idx = self.calls.fetch_add(1, Ordering::SeqCst);
            (self.handler)(board, seed, idx)
        }
    }

    fn route_out(
        tracks: Vec<Track>,
        vias: Vec<Via>,
        stats: RouteStats,
    ) -> Result<RouteOutput, RouteError> {
        Ok(RouteOutput {
            solution: RoutingSolution {
                tracks,
                vias,
                zones: Vec::new(),
            },
            stats,
            debug: Default::default(),
        })
    }

    #[test]
    fn recovery_stats_record_heap_tracks_peak() {
        let mut s = RecoveryStats::default();
        s.record_heap(None);
        assert_eq!(s.peak_heap_bytes, None);
        s.record_heap(Some(100));
        assert_eq!(s.peak_heap_bytes, Some(100));
        s.record_heap(Some(250));
        assert_eq!(s.peak_heap_bytes, Some(250));
        s.record_heap(Some(150));
        assert_eq!(s.peak_heap_bytes, Some(250));
    }

    #[test]
    fn plane_trunks_for_net_filters_by_net_id() {
        let pour = PourResult {
            zones: vec![
                filled_zone(
                    NetId(0),
                    LayerId(0),
                    vec![rect_poly(0, 0, 1_000_000, 1_000_000)],
                ),
                filled_zone(
                    NetId(1),
                    LayerId(1),
                    vec![rect_poly(0, 0, 2_000_000, 2_000_000)],
                ),
            ],
            dead_copper: Vec::new(),
        };
        let trunks = plane_trunks_for_net(&pour, NetId(1));
        assert_eq!(trunks.len(), 1);
        assert_eq!(trunks[0].net, NetId(1));
        assert_eq!(trunks[0].layer, LayerId(1));
    }

    #[test]
    fn pad_routable_layers_respects_roles_and_pad_layers() {
        let mut board = two_layer_board(vec![net(0, "GND")], vec![]);
        board.layers = vec![
            Layer {
                id: LayerId(0),
                name: "L0".into(),
                role: LayerRole::Signal,
            },
            Layer {
                id: LayerId(1),
                name: "L1".into(),
                role: LayerRole::Power,
            },
            Layer {
                id: LayerId(2),
                name: "L2".into(),
                role: LayerRole::Jumper,
            },
            Layer {
                id: LayerId(3),
                name: "L3".into(),
                role: LayerRole::Mixed,
            },
        ];
        let p_mixed = smd_pad(0, NetId(0), LayerId(3), 5_000_000, 5_000_000, 400_000);
        assert_eq!(
            pad_routable_layers(&board, &p_mixed, false),
            vec![LayerId(3)]
        );

        let p_power = smd_pad(1, NetId(0), LayerId(1), 5_000_000, 5_000_000, 400_000);
        assert!(pad_routable_layers(&board, &p_power, false).is_empty());
        assert_eq!(
            pad_routable_layers(&board, &p_power, true),
            vec![LayerId(1)]
        );

        let p_jumper = smd_pad(2, NetId(0), LayerId(2), 5_000_000, 5_000_000, 400_000);
        assert!(pad_routable_layers(&board, &p_jumper, true).is_empty());

        let p_all = tht_pad(3, NetId(0), 5_000_000, 5_000_000, 800_000);
        assert_eq!(
            pad_routable_layers(&board, &p_all, false),
            vec![LayerId(0), LayerId(3)]
        );
        assert_eq!(
            pad_routable_layers(&board, &p_all, true),
            vec![LayerId(0), LayerId(1), LayerId(3)]
        );
    }

    #[test]
    fn tier1_via_in_pad_and_already_connected_noop() {
        let mut board = two_layer_board(
            vec![net(0, "GND")],
            vec![
                tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            ],
        );
        board.rules.allow_via_in_pad = true;
        // Bottom pour covers both pads; pad 0 (THT) is in bottom pour, pad 1 (SMD top) is stranded.
        let pour = PourResult {
            zones: vec![filled_zone(
                NetId(0),
                LayerId(1),
                vec![rect_poly(1_000_000, 8_000_000, 12_000_000, 12_000_000)],
            )],
            dead_copper: Vec::new(),
        };
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();
        recover_tier1_dogbone(
            &board,
            NetId(0),
            &pour,
            &mut tracks,
            &mut vias,
            &PourPipelineConfig::default(),
            &mut stats,
        );
        assert_eq!(stats.tier1_vias, 1);
        assert_eq!(stats.tier1_tracks, 0);
        assert!(stats.modified);
        assert_eq!(vias.len(), 1);
        assert_eq!(vias[0].position, Point::nm(10_000_000, 10_000_000));

        // Running again when already connected (pad_bearing_count == 1) must be a no-op.
        let mut stats2 = RecoveryStats::default();
        recover_tier1_dogbone(
            &board,
            NetId(0),
            &pour,
            &mut tracks,
            &mut vias,
            &PourPipelineConfig::default(),
            &mut stats2,
        );
        assert!(!stats2.modified);
        assert_eq!(vias.len(), 1);
    }

    #[test]
    fn tier1_dogbone_ring_radius_angle_union_find_and_primary_comp() {
        // Odd via_diameter = 300_001 with pad_r = 200_000:
        // via_r = (300_001 + 1)/2 = 150_001 -> min_via_r = 375_001 -> skips ring 3 (375_000), uses ring 4 (500_000).
        // Primary comp has 2 pads and SMALLER pour; minority comp has 1 pad (plus a 2nd pad connected to it)
        // or 2 pads? Wait: primary comp has 2 pads (small pour), minority comp has 1 pad (larger pour)
        // so comp_pad_count[c] += 1 is strictly required to choose the 2-pad comp as primary!
        let mut board = two_layer_board(
            vec![net(0, "GND")],
            vec![
                // Comp A: 2 pads on a small L1 pour
                tht_pad(0, NetId(0), 3_000_000, 3_000_000, 400_000),
                tht_pad(1, NetId(0), 4_000_000, 3_000_000, 400_000),
                // Comp B: 1 SMD pad at (10M, 10M) on L0
                smd_pad(2, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                // Comp C: 3rd separate pad-bearing component so pad_bearing_count == 3 (> 2)!
                smd_pad(3, NetId(0), LayerId(0), 18_000_000, 2_000_000, 400_000),
            ],
        );
        board.rules.via_diameter = Nm(300_001);
        board.rules.via_drill = Nm(150_000);
        // L1 pour for Comp A extends up to (9_850_000, 9_850_000) so rings 2 (250k), 3 (375k), and 4 (500k)
        // in the SW quadrant all land inside it; with odd via_d = 300_001 (via_r = 150_001 -> min_via_r = 375_001),
        // rings 2 & 3 MUST be skipped and ring 4 (500k) chosen!
        // Also place a PADLESS island on L1 right at (+500_000, 0) from pad 2 so `comp_has_pad` is tested!
        let pour = PourResult {
            zones: vec![
                filled_zone(
                    NetId(0),
                    LayerId(1),
                    vec![
                        // Comp A pour: touches pads 0 & 1 and reaches SW of pad 2 up to (9_850_000, 9_850_000)
                        rect_poly(2_000_000, 2_000_000, 9_850_000, 9_850_000),
                        // Padless island right at +X of pad 2 (must be ignored!)
                        rect_poly(10_200_000, 9_800_000, 11_000_000, 10_200_000),
                    ],
                ),
                // Give Comp B a larger pour on L0 covering pad 2 so Comp B has larger area than Comp A,
                // testing that comp_pad_count (2 > 1) beats comp_area!
                filled_zone(
                    NetId(0),
                    LayerId(0),
                    vec![rect_poly(9_900_000, 9_900_000, 19_000_000, 19_000_000)],
                ),
            ],
            dead_copper: Vec::new(),
        };

        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            dogbone_max_radius_nm: Some(1_000_000),
            ..PourPipelineConfig::default()
        };
        recover_tier1_dogbone(
            &board,
            NetId(0),
            &pour,
            &mut tracks,
            &mut vias,
            &cfg,
            &mut stats,
        );
        assert_eq!(stats.tier1_tracks, 1);
        assert_eq!(stats.tier1_vias, 1);
        assert_eq!(tracks.len(), 1);
        assert_eq!(vias.len(), 1);
        // Must exit from pad 2 (not pad 0 or 1), toward SW (-X, -Y) at radius 500_000 (ring 4, not ring 3).
        assert_eq!(tracks[0].start, Point::nm(10_000_000, 10_000_000));
        let dx = (vias[0].position.x.0 - 10_000_000) as f64;
        let dy = (vias[0].position.y.0 - 10_000_000) as f64;
        assert!(
            dx < 0.0 && dy < 0.0,
            "expected SW quadrant, got ({dx}, {dy})"
        );
        let dist = dx.hypot(dy);
        assert!(
            (dist - 500_000.0).abs() < 2.0,
            "expected ring 4 (500um), got {dist}"
        );
    }

    #[test]
    fn tier1_same_layer_stub_union_skip_and_early_ring_break() {
        // Test 1: Same-layer stub only (no via), plus a second pad in the SAME minority component
        // that must be skipped after union-find merges the component with primary_comp!
        let board = two_layer_board(
            vec![net(0, "GND")],
            vec![
                // Primary comp: 2 pads on L0 pour [1M..5M, 8M..12M]
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 3_000_000, 10_000_000, 400_000),
                // Minority comp: pads 2 and 3 connected by a track; pad 2 is 250um east of the pour.
                smd_pad(2, NetId(0), LayerId(0), 5_250_000, 10_000_000, 200_000),
                smd_pad(3, NetId(0), LayerId(0), 5_250_000, 11_000_000, 200_000),
            ],
        );
        let pour = PourResult {
            zones: vec![filled_zone(
                NetId(0),
                LayerId(0),
                vec![
                    rect_poly(1_000_000, 8_000_000, 5_000_000, 12_000_000),
                    // Padless island on L0 even closer to pad 2 (+125um east) -> must be ignored!
                    rect_poly(5_350_000, 9_500_000, 6_000_000, 10_500_000),
                ],
            )],
            dead_copper: Vec::new(),
        };
        let mut tracks = vec![Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(5_250_000, 10_000_000),
            end: Point::nm(5_250_000, 11_000_000),
            width: Nm(200_000),
        }];
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();
        recover_tier1_dogbone(
            &board,
            NetId(0),
            &pour,
            &mut tracks,
            &mut vias,
            &PourPipelineConfig::default(),
            &mut stats,
        );
        // Only ONE stub placed (pad 3 skipped because union merged its component with primary_comp!).
        assert_eq!(stats.tier1_tracks, 1);
        assert_eq!(stats.tier1_vias, 0);
        assert_eq!(vias.len(), 0);

        // Test 2: allow_via_in_pad=true on a THT pad must NOT use RING_STEP_NM as min_via_r,
        // and when an inner-layer pour is reachable via dog-bone at ring 3 (375um) while a
        // same-layer pour is only at ring 4 (500um), the loop must break at ring 3 and place a via!
        let mut board2 = two_layer_board(
            vec![net(0, "GND")],
            vec![
                tht_pad(0, NetId(0), 2_000_000, 10_000_000, 400_000),
                tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
            ],
        );
        board2.rules.allow_via_in_pad = true;
        // Mark L1 as a non-routable Power plane so pad 1 must drop a dog-bone via from L0 to L1
        // rather than placing a direct same-layer stub on L1.
        board2.layers[1].role = LayerRole::Power;
        // pad 1 is THT (r=200k), via_r=150k -> min_via_r = 375k (ring 3).
        // L1 pour covers pad 0 and reaches up to x=9_650_000 (350um west of pad 1 -> ring 3 hits it at 9_625_000).
        // L0 pour covers pad 0 and reaches up to x=9_500_000 (500um west of pad 1 -> ring 4 hits it).
        let pour2 = PourResult {
            zones: vec![
                filled_zone(
                    NetId(0),
                    LayerId(1),
                    vec![rect_poly(1_000_000, 8_000_000, 9_650_000, 12_000_000)],
                ),
                filled_zone(
                    NetId(0),
                    LayerId(0),
                    vec![rect_poly(1_000_000, 8_000_000, 9_500_000, 12_000_000)],
                ),
            ],
            dead_copper: Vec::new(),
        };
        let mut tracks2 = Vec::new();
        let mut vias2 = Vec::new();
        let mut stats2 = RecoveryStats::default();
        recover_tier1_dogbone(
            &board2,
            NetId(0),
            &pour2,
            &mut tracks2,
            &mut vias2,
            &PourPipelineConfig::default(),
            &mut stats2,
        );
        // Must break at ring 3 (via) instead of continuing to ring 4 (same-layer stub),
        // and must NOT place via at ring 1 (125um) on THT pad!
        assert_eq!(stats2.tier1_vias, 1);
        assert_eq!(stats2.tier1_tracks, 1);
        let d = ((vias2[0].position.x.0 - 10_000_000) as f64)
            .hypot((vias2[0].position.y.0 - 10_000_000) as f64);
        assert!(
            (d - 375_000.0).abs() < 2.0,
            "expected ring 3 (375um), got {d}"
        );
        assert_eq!(vias2[0].position, Point::nm(9_625_000, 10_000_000));

        // Test 3: allow_via_in_pad=false on an SMD pad with L1 pour directly underneath (10M, 10M)
        // must NOT use RING_STEP_NM (kills `&&` -> `||` on line 240), and when the pour covers
        // y >= 10_100_000 AND y <= 9_900_000 (excluding k=0 at 0°), the very first hitting angle
        // MUST be k=1 (22.5° -> +dx, +dy), killing angle `*` -> `/` and cx/cy `+` -> `-`!
        let board3 = two_layer_board(
            vec![net(0, "GND")],
            vec![
                tht_pad(0, NetId(0), 2_000_000, 15_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            ],
        );
        let pour3 = PourResult {
            zones: vec![filled_zone(
                NetId(0),
                LayerId(1),
                vec![
                    // Covers pad 0 and everything with y >= 10_100_000 (hits k=1 at 22.5 deg on ring 3: y=10_143_506)
                    // plus everything with y <= 9_900_000 (so if cy `+` -> `-`, k=1 still hits!).
                    rect_poly(1_000_000, 10_100_000, 15_000_000, 16_000_000),
                    rect_poly(1_000_000, 5_000_000, 15_000_000, 9_900_000),
                ],
            )],
            dead_copper: Vec::new(),
        };
        // Connect the two L1 pours via a track so both belong to pad 0's component.
        let mut tracks3 = vec![Track {
            net: NetId(0),
            layer: LayerId(1),
            start: Point::nm(2_000_000, 15_000_000),
            end: Point::nm(2_000_000, 8_000_000),
            width: Nm(200_000),
        }];
        let mut vias3 = Vec::new();
        let mut stats3 = RecoveryStats::default();
        recover_tier1_dogbone(
            &board3,
            NetId(0),
            &pour3,
            &mut tracks3,
            &mut vias3,
            &PourPipelineConfig::default(),
            &mut stats3,
        );
        assert_eq!(stats3.tier1_vias, 1);
        let expected_angle = 2.0 * PI / 16.0;
        let exp_x = 10_000_000 + (375_000.0 * expected_angle.cos()).round() as i64;
        let exp_y = 10_000_000 + (375_000.0 * expected_angle.sin()).round() as i64;
        assert_eq!(vias3[0].position, Point::nm(exp_x, exp_y));
    }

    #[test]
    fn tier2_tracks_runs_and_requires_strict_improvement() {
        let board = two_layer_board(
            vec![net(0, "GND")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 8_000_000, 10_000_000, 400_000),
            ],
        );
        let mut pour = PourResult::default();
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();

        // Mock returns a useless track (same missing_pad_connections == 1) -> must NOT modify.
        let noop_router = MockRouter::new(|_, _, _| {
            route_out(
                vec![Track {
                    net: NetId(0),
                    layer: LayerId(0),
                    start: Point::nm(2_000_000, 10_000_000),
                    end: Point::nm(3_000_000, 10_000_000),
                    width: Nm(200_000),
                }],
                Vec::new(),
                RouteStats {
                    iterations: 2,
                    estimated_heap_bytes: Some(512),
                    ..RouteStats::default()
                },
            )
        });
        recover_tier2_pour_aware(
            &noop_router,
            &board,
            NetId(0),
            &mut pour,
            &mut tracks,
            &mut vias,
            &PourPipelineConfig::default(),
            &mut stats,
        )
        .unwrap();
        assert_eq!(stats.tier2_runs, 1);
        assert!(!stats.modified);
        assert!(tracks.is_empty());
        assert!(
            stats.peak_heap_bytes.unwrap_or(0) >= 512,
            "simultaneous Tier 2 peak heap must include inner router heap + live pour bytes, got {:?}",
            stats.peak_heap_bytes
        );
    }

    #[test]
    fn select_blocking_foreign_nets_filters_self_higher_priority_and_ranks_tracks_and_vias() {
        let board = two_layer_board(
            vec![
                net(0, "GND"),
                net(1, "VCC_HI"),
                net(2, "SIG_TRK"),
                net(3, "SIG_VIA"),
                net(4, "SIG_FAR"),
            ],
            vec![
                // Primary comp of GND: 2 pads connected by track
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 3_000_000, 10_000_000, 400_000),
                // Stranded pad of GND at (10M, 10M)
                smd_pad(2, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            ],
        );
        let pour = PourResult::default();
        let tracks = vec![
            // Connects primary comp pads 0 and 1
            Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(3_000_000, 10_000_000),
                width: Nm(200_000),
            },
            // Higher-priority track very close to stranded pad 2 -> must be excluded
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(10_000_000, 10_300_000),
                end: Point::nm(11_000_000, 10_300_000),
                width: Nm(200_000),
            },
            // Foreign track of net 2 close to stranded pad 2 -> selected!
            Track {
                net: NetId(2),
                layer: LayerId(0),
                start: Point::nm(10_000_000, 10_600_000),
                end: Point::nm(11_000_000, 10_600_000),
                width: Nm(200_000),
            },
            // Foreign track of net 4 right next to primary-comp pad 0 (far from stranded pad 2):
            // excluded for pad 2, but WOULD be selected if primary_comp or stranded_pads filter were inverted!
            Track {
                net: NetId(4),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_250_000),
                end: Point::nm(3_000_000, 10_250_000),
                width: Nm(200_000),
            },
        ];
        let vias = vec![
            // Self-net via close to pad 2 -> must be excluded
            Via {
                net: NetId(0),
                position: Point::nm(10_000_000, 9_800_000),
                diameter: Nm(300_000),
                drill: Nm(150_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            },
            // Higher-priority via close to pad 2 -> must be excluded
            Via {
                net: NetId(1),
                position: Point::nm(10_000_000, 9_700_000),
                diameter: Nm(300_000),
                drill: Nm(150_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            },
            // Foreign via of net 3 close to pad 2 -> selected!
            Via {
                net: NetId(3),
                position: Point::nm(10_000_000, 9_200_000),
                diameter: Nm(300_000),
                drill: Nm(150_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            },
        ];
        let higher: FxHashSet<NetId> = [NetId(1)].into_iter().collect();
        let selected = select_blocking_foreign_nets_per_pad(
            &board,
            NetId(0),
            &pour,
            &tracks,
            &vias,
            &higher,
            2,
        );
        assert_eq!(selected, [NetId(2), NetId(3)].into_iter().collect());

        // Connected net (pad_bearing_count == 1) returns empty set.
        let mut connected_tracks = tracks.clone();
        connected_tracks.push(Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(3_000_000, 10_000_000),
            end: Point::nm(10_000_000, 10_000_000),
            width: Nm(200_000),
        });
        assert!(
            select_blocking_foreign_nets_per_pad(
                &board,
                NetId(0),
                &pour,
                &connected_tracks,
                &vias,
                &higher,
                2,
            )
            .is_empty()
        );
    }

    #[test]
    fn tier3_seed_partitioning_blocker_accounting_wirelength_tiebreak_and_stitch_repour() {
        // Board with GND (net 0: 3 pads -> initial_missing = 2) and 3 blocking signal nets (1, 2, 3).
        let mut board = two_layer_board(
            vec![net(0, "GND"), net(1, "S1"), net(2, "S2"), net(3, "S3")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(0), LayerId(0), 15_000_000, 10_000_000, 400_000),
                // Blocker net 1 has 2 pads so disconnecting it increases blocker_missing!
                smd_pad(3, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
                smd_pad(4, NetId(1), LayerId(0), 11_000_000, 12_000_000, 400_000),
            ],
        );
        // Add a foreign zone on L1 for net 3 and two overlapping GND zones on L0/L1 for stitching test.
        board.zones = vec![make_zone_outline(
            NetId(3),
            LayerId(1),
            1_000_000,
            1_000_000,
            5_000_000,
            5_000_000,
        )];

        let locked_fanout = Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(2_000_000, 10_000_000),
            end: Point::nm(2_500_000, 10_000_000),
            width: Nm(200_000),
        };
        let unlocked_gnd = Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 10_000_000),
            end: Point::nm(10_500_000, 10_000_000),
            width: Nm(200_000),
        };
        let s1_track = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 12_000_000),
            end: Point::nm(11_000_000, 12_000_000),
            width: Nm(200_000),
        };
        let s2_track = Track {
            net: NetId(2),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 13_000_000),
            end: Point::nm(11_000_000, 13_000_000),
            width: Nm(200_000),
        };
        let s3_track = Track {
            net: NetId(3),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 18_000_000),
            end: Point::nm(11_000_000, 18_000_000),
            width: Nm(200_000),
        };

        let base_tracks = vec![
            locked_fanout.clone(),
            unlocked_gnd.clone(),
            s1_track.clone(),
            s2_track.clone(),
            s3_track.clone(),
        ];
        let base_pour = fill_zones(&board, &base_tracks, &[]).unwrap();
        let locked_set: FxHashSet<TrackMultiKey> =
            [track_multi_key(&locked_fanout)].into_iter().collect();
        let higher = FxHashSet::default();

        // 1. max_recovery_iterations == 0 must be a no-op.
        {
            let mut tr = base_tracks.clone();
            let mut vs = Vec::new();
            let mut pr = base_pour.clone();
            let mut st = RecoveryStats::default();
            let cfg = PourPipelineConfig {
                max_recovery_iterations: 0,
                ..PourPipelineConfig::default()
            };
            let r = MockRouter::new(|_, _, _| panic!("should not run"));
            recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &locked_set,
                &higher,
                &cfg,
                &mut st,
            )
            .unwrap();
            assert_eq!(st.tier3_iters, 0);
        }

        // 2. initial_missing == 0 must be a no-op.
        {
            let mut tr = base_tracks.clone();
            tr.push(Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(15_000_000, 10_000_000),
                width: Nm(200_000),
            });
            let mut vs = Vec::new();
            let mut pr = base_pour.clone();
            let mut st = RecoveryStats::default();
            let r = MockRouter::new(|_, _, _| panic!("should not run"));
            recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &locked_set,
                &higher,
                &PourPipelineConfig::default(),
                &mut st,
            )
            .unwrap();
            assert_eq!(st.tier3_iters, 0);
        }

        // 3. Verify iter 0 picks 2 blockers (S1, S2), locks fanout + S3, puts S3 in skip_nets,
        //    rejects a solution that connects GND at the cost of disconnecting S1 (net_missing + blocker_missing),
        //    rejects a solution with equal missing and only 1.0 nm shorter wirelength,
        //    and accepts a solution with equal missing and > 1.0 nm shorter wirelength,
        //    then breaks early once best_missing == 0!
        {
            let mut tr = base_tracks.clone();
            let mut vs = Vec::new();
            let mut pr = base_pour.clone();
            let mut st = RecoveryStats::default();
            let cfg = PourPipelineConfig {
                max_recovery_iterations: 4,
                ..PourPipelineConfig::default()
            };

            let r = MockRouter::new(|_, seed, call_idx| {
                if call_idx == 0 {
                    // Iter 0: per_pad_count = (0 + 1) * 2 = 2 -> S1 and S2 selected, S3 skipped!
                    assert!(seed.skip_nets.contains(&NetId(3)));
                    assert!(!seed.skip_nets.contains(&NetId(0)));
                    assert!(!seed.skip_nets.contains(&NetId(1)));
                    assert!(!seed.skip_nets.contains(&NetId(2)));
                    // Locked fanout and S3 must be in locked_tracks; unlocked GND + S1 + S2 in existing_tracks.
                    assert!(seed.locked_tracks.iter().any(|t| t.net == NetId(0) && t.end == Point::nm(2_500_000, 10_000_000)));
                    assert!(seed.locked_tracks.iter().any(|t| t.net == NetId(3)));
                    assert!(
                        seed.existing_tracks
                            .iter()
                            .any(|t| t.net == NetId(0)
                                && t.start == Point::nm(10_000_000, 10_000_000))
                    );
                    assert!(seed.existing_tracks.iter().any(|t| t.net == NetId(1)));
                    assert!(seed.existing_tracks.iter().any(|t| t.net == NetId(2)));

                    // Return a candidate with SAME missing (2) and wirelength shorter by EXACTLY 1.0 nm -> must reject!
                    let mut cand = base_tracks.clone();
                    cand[1].end = Point::nm(10_499_999, 10_000_000);
                    return route_out(cand, Vec::new(), RouteStats::default());
                }
                if call_idx == 1 {
                    let mut cand = base_tracks.clone();
                    cand.retain(|t| t.net != NetId(1)); // drops 1_000_000 nm track -> much shorter WL, but total_missing = 3!
                    return route_out(cand, Vec::new(), RouteStats::default());
                }
                if call_idx == 2 {
                    // Partial improvement: connect pad 0 -> pad 1 (net_missing = 1 < 2) even with LONGER wirelength -> must accept!
                    let mut cand = base_tracks.clone();
                    cand.push(Track {
                        net: NetId(0),
                        layer: LayerId(0),
                        start: Point::nm(2_000_000, 10_000_000),
                        end: Point::nm(10_000_000, 10_000_000),
                        width: Nm(200_000),
                    });
                    return route_out(cand, Vec::new(), RouteStats::default());
                }
                // call_idx == 3: connect pad 1 -> pad 2 as well (net_missing = 0, blocker_missing = 0) -> must accept & break!
                let mut cand = base_tracks.clone();
                cand.push(Track {
                    net: NetId(0),
                    layer: LayerId(0),
                    start: Point::nm(2_000_000, 10_000_000),
                    end: Point::nm(15_000_000, 10_000_000),
                    width: Nm(200_000),
                });
                route_out(cand, Vec::new(), RouteStats::default())
            });

            recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &locked_set,
                &higher,
                &cfg,
                &mut st,
            )
            .unwrap();
            assert_eq!(st.tier3_iters, 4);
            assert!(st.modified);
            assert_eq!(missing_pad_connections(&board, NetId(0), &tr, &vs, &pr), 0);
        }

        // 4a. Standalone 1-iter test: equal missing with wirelength shorter by EXACTLY 1.0 nm MUST be rejected!
        {
            let mut tr = base_tracks.clone();
            let mut vs = Vec::new();
            let mut pr = base_pour.clone();
            let mut st = RecoveryStats::default();
            let cfg = PourPipelineConfig {
                max_recovery_iterations: 1,
                ..PourPipelineConfig::default()
            };
            let r = MockRouter::new(|_, _, _| {
                let mut cand = base_tracks.clone();
                cand[1].end = Point::nm(10_499_999, 10_000_000); // exactly 1.0 nm shorter -> cand_wl + 1.0 == best_wirelength
                route_out(cand, Vec::new(), RouteStats::default())
            });
            recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &locked_set,
                &higher,
                &cfg,
                &mut st,
            )
            .unwrap();
            assert!(
                !st.modified,
                "1.0 nm shorter must NOT satisfy cand_wl + 1.0 < best_wirelength"
            );
        }

        // 4b. Test equal total_missing with > 1.0 nm shorter wirelength IS accepted.
        {
            let mut tr = base_tracks.clone();
            let mut vs = Vec::new();
            let mut pr = base_pour.clone();
            let mut st = RecoveryStats::default();
            let cfg = PourPipelineConfig {
                max_recovery_iterations: 1,
                ..PourPipelineConfig::default()
            };
            let r = MockRouter::new(|_, _, _| {
                let mut cand = base_tracks.clone();
                cand[1].end = Point::nm(10_400_000, 10_000_000); // 100_000 nm shorter, same missing = 2
                route_out(cand, Vec::new(), RouteStats::default())
            });
            recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &locked_set,
                &higher,
                &cfg,
                &mut st,
            )
            .unwrap();
            assert!(st.modified);
            assert_eq!(tr[1].end, Point::nm(10_400_000, 10_000_000));
        }

        {
            // Early break when best_missing == 0 on iter 0, AND test `net_missing + blocker_missing` vs `*`
            // by first testing a candidate where net_missing == 0 and blocker_missing == 1 when initial_missing == 1!
            let board_one = two_layer_board(
                vec![net(0, "GND"), net(1, "S1")],
                vec![
                    smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                    smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                    smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
                    smd_pad(3, NetId(1), LayerId(0), 11_000_000, 12_000_000, 400_000),
                ],
            );
            let mut tr = vec![s1_track.clone()];
            let mut vs = Vec::new();
            let mut pr = PourResult::default();
            let mut st = RecoveryStats::default();
            let cfg = PourPipelineConfig {
                max_recovery_iterations: 3,
                ..PourPipelineConfig::default()
            };
            let r = MockRouter::new(|_, _, call_idx| {
                let gnd_track = Track {
                    net: NetId(0),
                    layer: LayerId(0),
                    start: Point::nm(2_000_000, 10_000_000),
                    end: Point::nm(10_000_000, 10_000_000),
                    width: Nm(200_000),
                };
                if call_idx == 0 {
                    route_out(vec![gnd_track], Vec::new(), RouteStats::default())
                } else {
                    route_out(
                        vec![gnd_track, s1_track.clone()],
                        Vec::new(),
                        RouteStats::default(),
                    )
                }
            });
            recover_tier3_bounded_ripup(
                &r,
                &board_one,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &cfg,
                &mut st,
            )
            .unwrap();
            assert_eq!(st.tier3_iters, 2);
            assert_eq!(st.fill_calls, 0);
            assert!(st.modified);
            assert_eq!(tr.len(), 2);
        }

        // 5. Test stitch_out.placed_vias != 0 triggers re-pour updating cand_pour!
        {
            let mut board_st = two_layer_board(
                vec![net(0, "GND"), net(1, "S1")],
                vec![
                    smd_pad(0, NetId(0), LayerId(0), 3_000_000, 10_000_000, 400_000),
                    smd_pad(1, NetId(0), LayerId(1), 5_000_000, 10_000_000, 400_000),
                ],
            );
            board_st.layers.push(Layer {
                id: LayerId(2),
                name: "In1.Cu".into(),
                role: LayerRole::Signal,
            });
            board_st.pads.push(smd_pad(
                2,
                NetId(1),
                LayerId(2),
                18_000_000,
                18_000_000,
                400_000,
            ));
            board_st.zones = vec![
                make_zone_outline(
                    NetId(0),
                    LayerId(0),
                    2_000_000,
                    8_000_000,
                    8_000_000,
                    12_000_000,
                ),
                make_zone_outline(
                    NetId(0),
                    LayerId(1),
                    2_000_000,
                    8_000_000,
                    8_000_000,
                    12_000_000,
                ),
                make_zone_outline(
                    NetId(1),
                    LayerId(2),
                    1_000_000,
                    1_000_000,
                    19_000_000,
                    19_000_000,
                ),
            ];
            let mut tr = vec![Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(6_000_000, 10_000_000),
                end: Point::nm(7_000_000, 10_000_000),
                width: Nm(200_000),
            }];
            let mut vs = Vec::new();
            let mut pr = fill_zones(&board_st, &tr, &vs).unwrap();
            let s1_holes_before: usize = pr
                .zones
                .iter()
                .filter(|z| z.net == NetId(1))
                .flat_map(|z| &z.polygons)
                .map(|p| p.holes.len())
                .sum();
            let mut st = RecoveryStats::default();
            let r =
                MockRouter::new(|_, _, _| route_out(Vec::new(), Vec::new(), RouteStats::default()));
            recover_tier3_bounded_ripup(
                &r,
                &board_st,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &PourPipelineConfig::default(),
                &mut st,
            )
            .unwrap();
            assert!(
                !vs.is_empty(),
                "stitch_net_pours should place a stitching via"
            );
            let s1_holes_after: usize = pr
                .zones
                .iter()
                .filter(|z| z.net == NetId(1))
                .flat_map(|z| &z.polygons)
                .map(|p| p.holes.len())
                .sum();
            assert!(
                s1_holes_after > s1_holes_before,
                "re-pour after stitching must carve clearance hole in foreign L2 zone"
            );
            assert_eq!(
                st.fill_calls, 2,
                "Tier 3 initial fill + post-stitch re-pour must record 2 fill_calls"
            );
        }

        // 6. Test Tier 3 internal Tier 1 dog-bone modification triggers re-pour and increments fill_calls.
        {
            let mut board_t1 = two_layer_board(
                vec![net(0, "GND"), net(1, "S1")],
                vec![
                    tht_pad(0, NetId(0), 4_000_000, 10_000_000, 1_200_000),
                    smd_pad(1, NetId(0), LayerId(0), 14_000_000, 10_000_000, 1_000_000),
                    smd_pad(2, NetId(1), LayerId(0), 14_000_000, 5_000_000, 600_000),
                    smd_pad(3, NetId(1), LayerId(0), 14_000_000, 15_000_000, 600_000),
                ],
            );
            board_t1.zones = vec![make_zone_outline(
                NetId(0),
                LayerId(1),
                1_500_000,
                1_500_000,
                18_500_000,
                18_500_000,
            )];
            // S1 track runs right across G2 so Tier 3 selects S1 as blocker; MockRouter moves S1
            // out of the way (away from G2), enabling internal Tier 1 dog-bone to connect G2!
            let blocking_s1 = Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(14_000_000, 5_000_000),
                end: Point::nm(14_000_000, 15_000_000),
                width: Nm(200_000),
            };
            let moved_s1 = vec![
                Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::nm(14_000_000, 5_000_000),
                    end: Point::nm(18_000_000, 5_000_000),
                    width: Nm(200_000),
                },
                Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::nm(18_000_000, 5_000_000),
                    end: Point::nm(18_000_000, 15_000_000),
                    width: Nm(200_000),
                },
                Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::nm(18_000_000, 15_000_000),
                    end: Point::nm(14_000_000, 15_000_000),
                    width: Nm(200_000),
                },
            ];
            let mut tr = vec![blocking_s1];
            let mut vs = Vec::new();
            let mut pr = fill_zones(&board_t1, &tr, &vs).unwrap();
            let mut st = RecoveryStats::default();
            let r = MockRouter::new(move |_, _, _| {
                route_out(moved_s1.clone(), Vec::new(), RouteStats::default())
            });
            recover_tier3_bounded_ripup(
                &r,
                &board_t1,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &PourPipelineConfig::default(),
                &mut st,
            )
            .unwrap();
            assert!(st.modified);
            assert!(
                !vs.is_empty(),
                "Tier 3 internal Tier 1 dog-bone must place a via"
            );
            assert_eq!(
                st.fill_calls, 0,
                "same-net GND-only Tier 3 + internal Tier 1 uses re_extract_only (0 i_overlay fills)"
            );
        }

        // 7. Verify Tier 2 uses re_extract_only on same-net-only board (0 i_overlay fills).
        {
            let mut board_t2 = two_layer_board(
                vec![net(0, "GND")],
                vec![
                    smd_pad(0, NetId(0), LayerId(0), 4_000_000, 10_000_000, 1_000_000),
                    smd_pad(1, NetId(0), LayerId(0), 16_000_000, 10_000_000, 1_000_000),
                ],
            );
            board_t2.zones = vec![make_zone_outline(
                NetId(0),
                LayerId(0),
                1_500_000,
                6_000_000,
                8_000_000,
                14_000_000,
            )];
            let mut tr = Vec::new();
            let mut vs = Vec::new();
            let mut pr = fill_zones(&board_t2, &tr, &vs).unwrap();
            let mut st = RecoveryStats::default();
            let r = MockRouter::new(|_, _, _| {
                route_out(
                    vec![Track {
                        net: NetId(0),
                        layer: LayerId(0),
                        start: Point::nm(4_000_000, 10_000_000),
                        end: Point::nm(16_000_000, 10_000_000),
                        width: Nm(200_000),
                    }],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            recover_tier2_pour_aware(
                &r,
                &board_t2,
                NetId(0),
                &mut pr,
                &mut tr,
                &mut vs,
                &PourPipelineConfig::default(),
                &mut st,
            )
            .unwrap();
            assert_eq!(st.tier2_runs, 1);
            assert_eq!(st.fill_calls, 0);
            assert!(st.modified);
        }
    }

    #[test]
    fn tier1_dogbone_necks_down_wide_net_for_flanked_stranded_smd_pad() {
        let pwr = Net {
            id: NetId(0),
            name: "PWR".into(),
            trace_width: Some(Nm::from_mm(0.8)),
            min_trace_width: Some(Nm::from_mm(0.2)),
            clearance: None,
        };
        let sig = net(1, "SIG");

        // Stranded F.Cu narrow rect pad flanked by foreign pads leaving a 1.10 mm gap:
        // 0.8 mm stub needs 1.20 mm gap (fails); 0.3 mm stub needs 0.70 mm gap (succeeds).
        let stranded = Pad {
            id: PadId(0),
            name: "P_STRANDED".into(),
            position: Point::mm(10.0, 10.0),
            shape: PadShape::Rect {
                width: Nm::from_mm(0.3),
                height: Nm::from_mm(0.8),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(0)),
            net: Some(NetId(0)),
            drill: None,
            zone_connect: None,
        };
        let flank_l = Pad {
            id: PadId(1),
            name: "FLANK_L".into(),
            position: Point::mm(9.30, 10.0),
            shape: PadShape::Rect {
                width: Nm::from_mm(0.3),
                height: Nm::from_mm(2.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(0)),
            net: Some(NetId(1)),
            drill: None,
            zone_connect: None,
        };
        let flank_r = Pad {
            id: PadId(2),
            name: "FLANK_R".into(),
            position: Point::mm(10.70, 10.0),
            shape: PadShape::Rect {
                width: Nm::from_mm(0.3),
                height: Nm::from_mm(2.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(0)),
            net: Some(NetId(1)),
            drill: None,
            zone_connect: None,
        };
        // Primary pad connected to B.Cu pour.
        let primary = tht_pad(3, NetId(0), 4_000_000, 10_000_000, 1_200_000);

        let mut board = two_layer_board(vec![pwr, sig], vec![stranded, flank_l, flank_r, primary]);
        board.rules.trace_width = Nm::from_mm(0.25);
        board.rules.clearance = Nm::from_mm(0.2);
        board.rules.min_clearance = Some(Nm::from_mm(0.2));
        board.rules.via_diameter = Nm::from_mm(0.5);
        board.rules.via_drill = Nm::from_mm(0.25);
        board.rules.allow_via_in_pad = false;

        let pour = PourResult {
            zones: vec![filled_zone(
                NetId(0),
                LayerId(1),
                vec![rect_poly(1_000_000, 1_000_000, 19_000_000, 19_000_000)],
            )],
            dead_copper: Vec::new(),
        };

        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();
        recover_tier1_dogbone(
            &board,
            NetId(0),
            &pour,
            &mut tracks,
            &mut vias,
            &PourPipelineConfig::default(),
            &mut stats,
        );

        assert!(
            stats.modified,
            "tier-1 dogbone should recover flanked pad via neckdown"
        );
        assert_eq!(stats.tier1_tracks, 1);
        assert_eq!(stats.tier1_vias, 1);
        assert_eq!(tracks.len(), 1);
        assert_eq!(
            tracks[0].width,
            Nm::from_mm(0.3),
            "tier-1 dogbone should pick pad min_extent 0.3 mm on the width-first ladder"
        );
        assert_eq!(
            missing_pad_connections(&board, NetId(0), &tracks, &vias, &pour),
            0
        );
    }

    #[test]
    fn tier2_and_tier3_speculative_rejection_preserves_committed_state_and_tiebreak() {
        // Board with GND (net 0: 2 pads on F.Cu) and a foreign VCC zone on F.Cu + signal blocker net 1.
        let mut board = two_layer_board(
            vec![net(0, "GND"), net(1, "SIG"), net(2, "VCC")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(1), LayerId(0), 10_000_000, 11_000_000, 400_000),
                smd_pad(3, NetId(1), LayerId(0), 12_000_000, 11_000_000, 400_000),
                smd_pad(4, NetId(2), LayerId(0), 17_000_000, 17_000_000, 600_000),
            ],
        );
        // Foreign VCC zone on F.Cu so any GND track on F.Cu dirties F.Cu (`did_fill == true`).
        board.zones = vec![make_zone_outline(
            NetId(2),
            LayerId(0),
            1_000_000,
            1_000_000,
            19_000_000,
            19_000_000,
        )];

        let ctx = PourContext::new(&board).unwrap();
        let initial_tracks = vec![Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 11_000_000),
            end: Point::nm(12_000_000, 11_000_000),
            width: Nm(200_000),
        }];
        let mut state = ctx.fill_initial(&board, &initial_tracks, &[]).unwrap();
        let committed_result_before = state.result.clone();
        let committed_cands_before = state.candidates_by_layer.clone();

        // 1. Tier 2 speculative rejection: router returns a non-improving GND track on F.Cu.
        //    Must increment `fill_calls` (evaluated on dirty F.Cu) yet leave `tracks` and
        //    committed `state` untouched.
        let mut tracks = initial_tracks.clone();
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();
        let rejecting_t2 = MockRouter::new(|_, _, _| {
            route_out(
                vec![Track {
                    net: NetId(0),
                    layer: LayerId(0),
                    start: Point::nm(2_000_000, 10_000_000),
                    end: Point::nm(4_000_000, 10_000_000),
                    width: Nm(200_000),
                }],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier2_pour_aware(
            &rejecting_t2,
            &board,
            NetId(0),
            &ctx,
            &mut state,
            &mut tracks,
            &mut vias,
            &FxHashSet::default(),
            &PourPipelineConfig::default(),
            &mut stats,
            None,
        )
        .unwrap();
        assert_eq!(stats.tier2_runs, 1);
        assert_eq!(stats.fill_calls, 1);
        assert!(!stats.modified);
        assert_eq!(tracks, initial_tracks);
        assert_eq!(state.result, committed_result_before);
        assert_eq!(state.candidates_by_layer, committed_cands_before);

        // 2. Tier 3 speculative rejection & wirelength tie-break:
        //    - Attempt 1: connects GND with a 10mm track + preserves SIG (total_missing 1 -> 0 -> ACCEPTED!)
        //      Wait: to test rejection BEFORE acceptance, run 3 iterations where:
        //      - Iter 0: breaks SIG (total_missing stays 1, wirelength longer) -> REJECTED, state unchanged!
        //      - Iter 1: connects SIG only (same total_missing = 1, wirelength 2_000_000 vs 2_000_000 -> NOT > 1.0 nm shorter) -> REJECTED!
        //      - Iter 2: connects SIG with a shorter track? Better: start with a 3 mm SIG track (detour),
        //        Iter 0 worsens missing (2 > 1) -> rejected,
        //        Iter 1 ties missing (1 == 1) with 2_999_999.5 nm (within 1.0 nm) -> rejected,
        //        Iter 2 ties missing (1 == 1) with 2_000_000 nm (> 1.0 nm shorter) -> ACCEPTED and state updated!
        let detour_sig = vec![
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(10_000_000, 11_000_000),
                end: Point::nm(11_000_000, 12_000_000),
                width: Nm(200_000),
            },
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(11_000_000, 12_000_000),
                end: Point::nm(12_000_000, 11_000_000),
                width: Nm(200_000),
            },
        ];
        let mut t3_state = ctx.fill_initial(&board, &detour_sig, &[]).unwrap();
        let t3_state_before_res = t3_state.result.clone();
        let t3_state_before_cands = t3_state.candidates_by_layer.clone();
        let mut t3_tracks = detour_sig.clone();
        let mut t3_vias = Vec::new();
        let mut t3_stats = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            max_recovery_iterations: 2,
            ..PourPipelineConfig::default()
        };

        // Case A: Both iterations fail to improve (iter 0 worsens missing; iter 1 ties missing with identical wl).
        let call_a = std::sync::atomic::AtomicUsize::new(0);
        let t3_reject_router = MockRouter::new(move |_, _, _| {
            let idx = call_a.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            if idx == 0 {
                // Drops SIG completely -> total_missing = 2 (worse than 1) -> REJECTED.
                route_out(Vec::new(), Vec::new(), RouteStats::default())
            } else {
                // Returns exact same detour SIG -> total_missing = 1, wl identical -> REJECTED.
                route_out(detour_sig.clone(), Vec::new(), RouteStats::default())
            }
        });
        super::recover_tier3_bounded_ripup(
            &t3_reject_router,
            &board,
            NetId(0),
            &ctx,
            &mut t3_state,
            &mut t3_tracks,
            &mut t3_vias,
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &cfg,
            &mut t3_stats,
            None,
        )
        .unwrap();
        assert_eq!(t3_stats.tier3_iters, 2);
        assert!(t3_stats.fill_calls >= 2);
        assert!(!t3_stats.modified);
        assert_eq!(t3_state.result, t3_state_before_res);
        assert_eq!(t3_state.candidates_by_layer, t3_state_before_cands);

        // Case B: Iter 0 ties missing (1 == 1) with a straight 2 mm SIG track (> 1.0 nm shorter than ~2.828 mm detour)
        // -> ACCEPTED in-place and `t3_state.result` matches uncached `fill_zones`!
        let mut t3_stats_b = RecoveryStats::default();
        let straight_sig = vec![Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 11_000_000),
            end: Point::nm(12_000_000, 11_000_000),
            width: Nm(200_000),
        }];
        let straight_sig_ret = straight_sig.clone();
        let t3_tiebreak_router = MockRouter::new(move |_, _, _| {
            route_out(straight_sig_ret.clone(), Vec::new(), RouteStats::default())
        });
        let cfg_one = PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        };
        super::recover_tier3_bounded_ripup(
            &t3_tiebreak_router,
            &board,
            NetId(0),
            &ctx,
            &mut t3_state,
            &mut t3_tracks,
            &mut t3_vias,
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &cfg_one,
            &mut t3_stats_b,
            None,
        )
        .unwrap();
        assert!(t3_stats_b.modified);
        assert_eq!(t3_tracks, straight_sig);
        assert_eq!(
            t3_state.result,
            crate::fill_zones(&board, &t3_tracks, &t3_vias).unwrap()
        );
    }

    #[test]
    fn tier2_and_tier3_dirty_layer_filtering_and_internal_tier1_fill_calls_are_exact() {
        // Board with GND (0), blocker SIG (1), foreign zone VCC (2), and unrelated locked net AUX (3).
        let mut board = two_layer_board(
            vec![net(0, "GND"), net(1, "SIG"), net(2, "VCC"), net(3, "AUX")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
                smd_pad(3, NetId(1), LayerId(0), 12_000_000, 12_000_000, 400_000),
                smd_pad(4, NetId(2), LayerId(1), 17_000_000, 17_000_000, 600_000),
            ],
        );
        // Foreign VCC zone ONLY on Layer 1 (Layer 0 has NO zones).
        board.zones = vec![make_zone_outline(
            NetId(2),
            LayerId(1),
            1_000_000,
            1_000_000,
            19_000_000,
            19_000_000,
        )];
        let ctx = PourContext::new(&board).unwrap();

        let locked_aux_track = Track {
            net: NetId(3),
            layer: LayerId(1),
            start: Point::nm(3_000_000, 3_000_000),
            end: Point::nm(6_000_000, 3_000_000),
            width: Nm(200_000),
        };
        let locked_aux_via = Via {
            net: NetId(3),
            position: Point::nm(3_000_000, 5_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let sig_l0_track = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 12_000_000),
            end: Point::nm(12_000_000, 12_000_000),
            width: Nm(200_000),
        };

        // 1. Tier 2 with a locked foreign via (AUX) on L1 and no GND vias -> must NOT dirty L1!
        {
            let mut tracks = Vec::new();
            let mut vias = vec![locked_aux_via.clone()];
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let ret_vias = vias.clone();
            let t2_router = MockRouter::new(move |_, _, _| {
                route_out(Vec::new(), ret_vias.clone(), RouteStats::default())
            });
            super::recover_tier2_pour_aware(
                &t2_router,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &PourPipelineConfig::default(),
                &mut stats,
                None,
            )
            .unwrap();
            assert_eq!(stats.fill_calls, 0);
        }

        let cfg1 = PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        };

        // Put AUX in `higher_priority_nets` so `select_blocking_foreign_nets_per_pad` never rips it up.
        let aux_locked: FxHashSet<NetId> = [NetId(3)].into_iter().collect();

        // 2. Tier 3 with locked AUX track on L1 (no AUX via) while SIG only touches L0 -> fill_calls == 0.
        {
            let mut tracks = vec![sig_l0_track.clone(), locked_aux_track.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let ret_tracks = tracks.clone();
            let r = MockRouter::new(move |_, _, _| {
                route_out(ret_tracks.clone(), Vec::new(), RouteStats::default())
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &aux_locked,
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert_eq!(stats.fill_calls, 0);
        }

        // 3. Tier 3 with locked AUX via on L1 (no AUX track) while SIG only touches L0 -> fill_calls == 0.
        {
            let mut tracks = vec![sig_l0_track.clone()];
            let mut vias = vec![locked_aux_via.clone()];
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let ret_tracks = tracks.clone();
            let ret_vias = vias.clone();
            let r = MockRouter::new(move |_, _, _| {
                route_out(ret_tracks.clone(), ret_vias.clone(), RouteStats::default())
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &aux_locked,
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert_eq!(stats.fill_calls, 0);
        }

        // 4. Tier 3 reroutes SIG blocker from L0 onto L1 (foreign VCC zone on L1) -> fill_calls == 1.
        {
            let mut tracks = vec![sig_l0_track.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let rerouted_l1 = vec![Track {
                net: NetId(1),
                layer: LayerId(1),
                start: Point::nm(10_000_000, 12_000_000),
                end: Point::nm(12_000_000, 12_000_000),
                width: Nm(200_000),
            }];
            let r = MockRouter::new(move |_, _, _| {
                route_out(rerouted_l1.clone(), Vec::new(), RouteStats::default())
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &FxHashSet::default(),
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert_eq!(stats.fill_calls, 1);
        }

        // 5. Tier 3 keeps SIG on L0 and places a new GND via spanning L0..L1 (foreign VCC on L1) -> fill_calls == 1.
        {
            let mut tracks = vec![sig_l0_track.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let ret_tracks = tracks.clone();
            let new_gnd_via = vec![Via {
                net: NetId(0),
                position: Point::nm(6_000_000, 10_000_000),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            }];
            let r = MockRouter::new(move |_, _, _| {
                route_out(
                    ret_tracks.clone(),
                    new_gnd_via.clone(),
                    RouteStats::default(),
                )
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &FxHashSet::default(),
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert_eq!(stats.fill_calls, 1);
        }

        // 6. Tier 3 moves a blocking SIG track on L0 (foreign VCC zone on L0, GND zone on L1)
        //    so internal Tier 1 dogbone places a GND stub+via on L0, dirtying L0 a second time
        //    -> `stats.fill_calls == 2` (kills `+=` -> `-=` and `*=` at internal Tier 1 refill!).
        {
            let mut b6 = two_layer_board(
                vec![net(0, "GND"), net(1, "SIG"), net(2, "VCC")],
                vec![
                    tht_pad(0, NetId(0), 4_000_000, 10_000_000, 1_200_000),
                    smd_pad(1, NetId(0), LayerId(0), 12_000_000, 10_000_000, 400_000),
                    smd_pad(2, NetId(1), LayerId(0), 11_000_000, 14_000_000, 400_000),
                    smd_pad(3, NetId(1), LayerId(0), 13_000_000, 14_000_000, 400_000),
                    smd_pad(4, NetId(2), LayerId(0), 17_000_000, 17_000_000, 600_000),
                ],
            );
            // Foreign VCC zone on L0; GND zone on L1.
            b6.zones = vec![
                make_zone_outline(
                    NetId(2),
                    LayerId(0),
                    1_000_000,
                    1_000_000,
                    19_000_000,
                    19_000_000,
                ),
                make_zone_outline(
                    NetId(0),
                    LayerId(1),
                    1_000_000,
                    1_000_000,
                    19_000_000,
                    19_000_000,
                ),
            ];
            let ctx6 = PourContext::new(&b6).unwrap();
            let blocker_near_pad = Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(11_000_000, 10_400_000),
                end: Point::nm(13_000_000, 10_400_000),
                width: Nm(200_000),
            };
            let mut tracks6 = vec![blocker_near_pad];
            let mut vias6 = Vec::new();
            let mut state6 = ctx6.fill_initial(&b6, &tracks6, &vias6).unwrap();
            let mut stats6 = RecoveryStats::default();
            let moved_sig = vec![Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(11_000_000, 14_000_000),
                end: Point::nm(13_000_000, 14_000_000),
                width: Nm(200_000),
            }];
            let r6 = MockRouter::new(move |_, _, _| {
                route_out(moved_sig.clone(), Vec::new(), RouteStats::default())
            });
            super::recover_tier3_bounded_ripup(
                &r6,
                &b6,
                NetId(0),
                &ctx6,
                &mut state6,
                &mut tracks6,
                &mut vias6,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &FxHashSet::default(),
                &cfg1,
                &mut stats6,
                None,
            )
            .unwrap();
            assert!(stats6.modified);
            assert_eq!(stats6.fill_calls, 2);
            assert_eq!(
                missing_pad_connections(&b6, NetId(0), &tracks6, &vias6, &state6.result),
                0
            );
            assert_eq!(
                state6.result,
                crate::fill_zones(&b6, &tracks6, &vias6).unwrap()
            );
        }
    }

    #[test]
    fn recovery_tier2_and_tier3_honor_cancel_only_observer() {
        use std::sync::atomic::{AtomicBool, Ordering};

        struct FlagObserver {
            cancelled: AtomicBool,
            events_seen: AtomicUsize,
        }
        impl RouteObserver for FlagObserver {
            fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
                self.events_seen.fetch_add(1, Ordering::SeqCst);
                ControlFlow::Continue(())
            }
            fn is_cancelled(&self) -> bool {
                self.cancelled.load(Ordering::SeqCst)
            }
        }

        // Router that asserts CancelOnlyObserver::wants_events() == false and flips cancel mid-call.
        struct CancellingInner<'a>(&'a AtomicBool);
        impl Router for CancellingInner<'_> {
            fn name(&self) -> &str {
                "cancelling-inner"
            }
            fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
                unreachable!()
            }
        }
        impl SeededRouter for CancellingInner<'_> {
            fn route_seeded(
                &self,
                _board: &Board,
                _seed: &RouteSeed,
            ) -> Result<RouteOutput, RouteError> {
                unreachable!()
            }
            fn route_seeded_observed(
                &self,
                _board: &Board,
                _seed: &RouteSeed,
                observer: Option<&mut (dyn RouteObserver + '_)>,
            ) -> Result<RouteOutput, RouteError> {
                let obs = observer.expect("CancelOnlyObserver must be passed");
                assert!(
                    !obs.wants_events(),
                    "recovery sub-call must suppress events"
                );
                assert!(!obs.is_cancelled());
                self.0.store(true, Ordering::SeqCst);
                assert!(obs.is_cancelled());
                Err(RouteError::Cancelled)
            }
        }

        let mut board = two_layer_board(
            vec![net(0, "GND"), net(1, "SIG")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
                smd_pad(3, NetId(1), LayerId(0), 12_000_000, 12_000_000, 400_000),
            ],
        );
        board.zones = vec![make_zone_outline(
            NetId(0),
            LayerId(1),
            1_000_000,
            1_000_000,
            19_000_000,
            19_000_000,
        )];
        let ctx = PourContext::new(&board).unwrap();
        let blocker = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 12_000_000),
            end: Point::nm(12_000_000, 12_000_000),
            width: Nm(200_000),
        };
        let mut tracks = vec![blocker];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();

        // Pre-cancelled observer aborts before calling inner router.
        let pre = FlagObserver {
            cancelled: AtomicBool::new(true),
            events_seen: AtomicUsize::new(0),
        };
        let inner_pre = CancellingInner(&pre.cancelled);
        assert_eq!(
            super::recover_tier2_pour_aware(
                &inner_pre,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &PourPipelineConfig::default(),
                &mut stats,
                Some(&pre),
            ),
            Err(RouteError::Cancelled)
        );
        assert_eq!(
            super::recover_tier3_bounded_ripup(
                &inner_pre,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &FxHashSet::default(),
                &PourPipelineConfig::default(),
                &mut stats,
                Some(&pre),
            ),
            Err(RouteError::Cancelled)
        );

        // Mid-call cancellation propagates through CancelOnlyObserver in both Tier 2 and Tier 3.
        let obs2 = FlagObserver {
            cancelled: AtomicBool::new(false),
            events_seen: AtomicUsize::new(0),
        };
        let inner2 = CancellingInner(&obs2.cancelled);
        assert_eq!(
            super::recover_tier2_pour_aware(
                &inner2,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &PourPipelineConfig::default(),
                &mut stats,
                Some(&obs2),
            ),
            Err(RouteError::Cancelled)
        );
        assert_eq!(obs2.events_seen.load(Ordering::SeqCst), 0);

        let obs3 = FlagObserver {
            cancelled: AtomicBool::new(false),
            events_seen: AtomicUsize::new(0),
        };
        let inner3 = CancellingInner(&obs3.cancelled);
        assert_eq!(
            super::recover_tier3_bounded_ripup(
                &inner3,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &FxHashSet::default(),
                &PourPipelineConfig::default(),
                &mut stats,
                Some(&obs3),
            ),
            Err(RouteError::Cancelled)
        );
        assert_eq!(obs3.events_seen.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn tier1_dogbone_terminates_cleanly_on_i64_max_radius() {
        let mut b = Board::builder("tier1_max_radius", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let gnd = b.add_net("GND");
        b.add_pad(
            "G1",
            Point::mm(2.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(0.8),
                height: Nm::from_mm(0.8),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        b.add_pad(
            "G2",
            Point::mm(8.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(0.8),
                height: Nm::from_mm(0.8),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        // Full-board Keepout prevents any dog-bone stub or via from being legal,
        // forcing the ring search loop all the way to its upper bound.
        b.add_keepout(
            "block_all",
            Rect::from_mm(0.0, 0.0, 10.0, 10.0),
            LayerSet::All,
        );
        let board = b.build();

        let pour = PourResult {
            zones: vec![pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                polygons: vec![pcb_core::FilledPolygon::solid(Polygon::from_rect(
                    Rect::from_mm(7.0, 4.0, 9.0, 6.0),
                ))],
                clearance: None,
                kind: pcb_core::FilledZoneKind::Pour,
            }],
            dead_copper: Vec::new(),
        };

        let legality = StaticLegalityIndex::new(&board);
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            dogbone_max_radius_nm: Some(i64::MAX),
            ..PourPipelineConfig::default()
        };

        super::recover_tier1_dogbone(
            &board,
            gnd,
            &pour,
            &legality,
            &mut tracks,
            &mut vias,
            &cfg,
            &mut stats,
        );
        assert!(!stats.modified);
        assert!(tracks.is_empty());
        assert!(vias.is_empty());
    }

    #[test]
    fn tier1_probes_all_routable_flashed_layers_with_shortest_and_layer_order_tiebreak() {
        // Subcase A: Stranded all-layer THT pad blocked on L0 by a track keepout on L0,
        // while L1 has a live GND pour 250um east -> Tier 1 escapes on L1 with a direct stub!
        let mut b_a = two_layer_board(
            vec![net(0, "GND")],
            vec![
                tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
                tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
            ],
        );
        b_a.keepouts.push(pcb_core::Keepout {
            name: "block_l0".into(),
            rect: Rect::new(
                Point::nm(8_000_000, 8_000_000),
                Point::nm(12_000_000, 12_000_000),
            ),
            polygon: None,
            layers: LayerSet::Single(LayerId(0)),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        });
        let pour_a = PourResult {
            zones: vec![filled_zone(
                NetId(0),
                LayerId(1),
                vec![rect_poly(1_000_000, 8_000_000, 9_750_000, 12_000_000)],
            )],
            dead_copper: Vec::new(),
        };
        let mut tracks_a = Vec::new();
        let mut vias_a = Vec::new();
        let mut stats_a = RecoveryStats::default();
        recover_tier1_dogbone(
            &b_a,
            NetId(0),
            &pour_a,
            &mut tracks_a,
            &mut vias_a,
            &PourPipelineConfig::default(),
            &mut stats_a,
        );
        assert_eq!(stats_a.tier1_tracks, 1);
        assert_eq!(stats_a.tier1_vias, 0);
        assert_eq!(tracks_a[0].layer, LayerId(1));

        // Subcase B: Both L0 and L1 are open, L0 pour is 500um west (ring 4), L1 pour is 250um
        // west (ring 2) -> Tier 1 selects the SHORTER stub on L1!
        let b_b = two_layer_board(
            vec![net(0, "GND")],
            vec![
                tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
                tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
            ],
        );
        let pour_b = PourResult {
            zones: vec![
                filled_zone(
                    NetId(0),
                    LayerId(0),
                    vec![rect_poly(1_000_000, 8_000_000, 9_500_000, 12_000_000)],
                ),
                filled_zone(
                    NetId(0),
                    LayerId(1),
                    vec![rect_poly(1_000_000, 8_000_000, 9_750_000, 12_000_000)],
                ),
            ],
            dead_copper: Vec::new(),
        };
        let mut tracks_b = Vec::new();
        let mut vias_b = Vec::new();
        let mut stats_b = RecoveryStats::default();
        recover_tier1_dogbone(
            &b_b,
            NetId(0),
            &pour_b,
            &mut tracks_b,
            &mut vias_b,
            &PourPipelineConfig::default(),
            &mut stats_b,
        );
        assert_eq!(stats_b.tier1_tracks, 1);
        assert_eq!(stats_b.tier1_vias, 0);
        assert_eq!(tracks_b[0].layer, LayerId(1));
        assert_eq!(tracks_b[0].end, Point::nm(9_750_000, 10_000_000));

        // Subcase C: Equal shortest ring (250um) on L0 (to the North, k=4) and L1 (to the East, k=0)
        // -> deterministic stackup layer-order tie-breaking selects L0 over L1!
        let pour_c = PourResult {
            zones: vec![
                filled_zone(
                    NetId(0),
                    LayerId(0),
                    vec![rect_poly(1_000_000, 10_250_000, 12_000_000, 13_000_000)],
                ),
                filled_zone(
                    NetId(0),
                    LayerId(1),
                    vec![rect_poly(10_250_000, 8_000_000, 15_000_000, 12_000_000)],
                ),
            ],
            dead_copper: Vec::new(),
        };
        let b_c = two_layer_board(
            vec![net(0, "GND")],
            vec![
                tht_pad(0, NetId(0), 11_000_000, 11_000_000, 600_000),
                tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
            ],
        );
        let mut tracks_c = Vec::new();
        let mut vias_c = Vec::new();
        let mut stats_c = RecoveryStats::default();
        recover_tier1_dogbone(
            &b_c,
            NetId(0),
            &pour_c,
            &mut tracks_c,
            &mut vias_c,
            &PourPipelineConfig::default(),
            &mut stats_c,
        );
        assert_eq!(stats_c.tier1_tracks, 1);
        assert_eq!(stats_c.tier1_vias, 0);
        assert_eq!(
            tracks_c[0].layer,
            LayerId(0),
            "stackup layer order (L0 before L1) must win ties at equal ring radius"
        );
    }

    #[test]
    fn tier1_elongated_pad_escapes_along_minor_axis_via_min_extent() {
        // Elongated 3.0mm x 0.4mm SMD pad on L0:
        // - Old isotropic `bounding_radius_nm()` = 1.513mm -> old `min_via_r` = 1.738mm > max_radius (0.8mm)!
        // - New `min(width, height) / 2 + via_r + 25_000` = 200_000 + 200_000 + 25_000 = 425_000 nm
        //   (ring 4 = 500_000 nm). Along ±X (major axis), `is_via_legal` rejects via-in-pad;
        //   along ±Y (minor axis), ring 4 (500_000 nm) clears the 200_000 nm half-height + 200_000 nm via_r!
        let mut board = two_layer_board(
            vec![net(0, "GND")],
            vec![
                tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
                Pad {
                    id: PadId(1),
                    name: "ELONG".into(),
                    position: Point::nm(10_000_000, 10_000_000),
                    shape: PadShape::Rect {
                        width: Nm(3_000_000),
                        height: Nm(400_000),
                    },
                    rotation_mdeg: 0,
                    layers: LayerSet::Single(LayerId(0)),
                    net: Some(NetId(0)),
                    drill: None,
                    zone_connect: None,
                },
            ],
        );
        board.rules.via_diameter = Nm(400_000);
        board.rules.via_drill = Nm(200_000);
        board.rules.allow_via_in_pad = false;

        let pour = PourResult {
            zones: vec![filled_zone(
                NetId(0),
                LayerId(1),
                vec![rect_poly(1_000_000, 1_000_000, 19_000_000, 19_000_000)],
            )],
            dead_copper: Vec::new(),
        };
        let cfg = PourPipelineConfig {
            dogbone_max_radius_nm: Some(800_000),
            ..PourPipelineConfig::default()
        };
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut stats = RecoveryStats::default();
        recover_tier1_dogbone(
            &board,
            NetId(0),
            &pour,
            &mut tracks,
            &mut vias,
            &cfg,
            &mut stats,
        );
        assert_eq!(stats.tier1_tracks, 1);
        assert_eq!(stats.tier1_vias, 1);
        assert_eq!(vias.len(), 1);
        // Must escape along the minor axis (|dy| > half-height + via_r = 400um) at ring 4 (500um),
        // well inside the old isotropic bounding_radius min_via_r (1.738 mm)!
        let dist = vias[0]
            .position
            .distance_nm(Point::nm(10_000_000, 10_000_000));
        assert!(
            (dist - 500_000.0).abs() < 2.0,
            "expected ring 4 (500um), got {dist}"
        );
        assert!(
            (vias[0].position.y.0 - 10_000_000).abs() > 400_000,
            "via must clear minor-axis half-height + via_r, got {:?}",
            vias[0].position
        );
        assert!(
            StaticLegalityIndex::new(&board).is_via_legal(
                &board,
                NetId(0),
                vias[0].position,
                &[],
                &[],
                0
            ),
            "placed minor-axis via must satisfy exact DRC legality"
        );
    }

    #[test]
    fn tier2_rejects_higher_priority_net_regression_and_accepts_wirelength_tiebreak() {
        // Higher-priority net H (NetId 0) has a narrow horizontal pour bridge on L0 connecting
        // two pads at (2, 10) and (18, 10) across y in [9.4..10.6].
        // Lower-priority net L (NetId 1) has two disconnected pads at (10, 4) and (10, 16) on L0.
        let mut board = two_layer_board(
            vec![net(0, "HIGH"), net(1, "LOW")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 3_000_000, 10_000_000, 600_000),
                smd_pad(1, NetId(0), LayerId(0), 17_000_000, 10_000_000, 600_000),
                smd_pad(2, NetId(1), LayerId(0), 10_000_000, 4_000_000, 600_000),
                smd_pad(3, NetId(1), LayerId(0), 10_000_000, 16_000_000, 600_000),
            ],
        );
        board.zones = vec![make_zone_outline(
            NetId(0),
            LayerId(0),
            2_000_000,
            9_400_000,
            18_000_000,
            10_600_000,
        )];
        let ctx = PourContext::new(&board).unwrap();
        let higher: FxHashSet<NetId> = [NetId(0)].into_iter().collect();

        // Subcase A: Candidate routes LOW directly through HIGH's narrow L0 pour bridge,
        // connecting LOW (1 -> 0) but severing HIGH (0 -> 1) -> Tier 2 MUST REJECT!
        {
            let mut tracks = Vec::new();
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            assert_eq!(
                missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
                0
            );
            let mut stats = RecoveryStats::default();
            let severing_router = MockRouter::new(|_, _, _| {
                route_out(
                    vec![Track {
                        net: NetId(1),
                        layer: LayerId(0),
                        start: Point::nm(10_000_000, 4_000_000),
                        end: Point::nm(10_000_000, 16_000_000),
                        width: Nm(600_000),
                    }],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier2_pour_aware(
                &severing_router,
                &board,
                NetId(1),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &higher,
                &PourPipelineConfig::default(),
                &mut stats,
                None,
            )
            .unwrap();
            assert!(
                !stats.modified,
                "Tier 2 must reject candidates that regress a higher_priority_net"
            );
            assert!(tracks.is_empty());
            assert_eq!(
                missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
                0
            );
        }

        // Subcase B: Candidate routes LOW on L1 (not touching HIGH's L0 bridge) -> HIGH stays
        // 0 -> 0 (kills `>` -> `>=` in has_per_net_regression) and LOW drops 1 -> 0 -> ACCEPTS!
        {
            let mut tracks = Vec::new();
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let clean_router = MockRouter::new(|_, _, _| {
                route_out(
                    vec![Track {
                        net: NetId(1),
                        layer: LayerId(1),
                        start: Point::nm(10_000_000, 4_000_000),
                        end: Point::nm(10_000_000, 16_000_000),
                        width: Nm(200_000),
                    }],
                    vec![
                        Via {
                            net: NetId(1),
                            position: Point::nm(10_000_000, 4_000_000),
                            diameter: Nm(400_000),
                            drill: Nm(200_000),
                            start_layer: LayerId(0),
                            end_layer: LayerId(1),
                        },
                        Via {
                            net: NetId(1),
                            position: Point::nm(10_000_000, 16_000_000),
                            diameter: Nm(400_000),
                            drill: Nm(200_000),
                            start_layer: LayerId(0),
                            end_layer: LayerId(1),
                        },
                    ],
                    RouteStats::default(),
                )
            });
            super::recover_tier2_pour_aware(
                &clean_router,
                &board,
                NetId(1),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &higher,
                &PourPipelineConfig::default(),
                &mut stats,
                None,
            )
            .unwrap();
            assert!(stats.modified);
            assert_eq!(
                missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
                0
            );
            assert_eq!(
                missing_pad_connections(&board, NetId(1), &tracks, &vias, &state.result),
                0
            );
        }

        // Subcase C: Wirelength tie-break at equal `net_missing` in Tier 2:
        // exactly 1.0 nm shorter rejected, > 1.0 nm shorter accepted.
        {
            let initial_stub = Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(10_000_000, 4_000_000),
                end: Point::nm(10_000_000, 6_000_000),
                width: Nm(200_000),
            };
            let mut tracks = vec![initial_stub.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let eq_1nm = MockRouter::new(|_, _, _| {
                route_out(
                    vec![Track {
                        net: NetId(1),
                        layer: LayerId(0),
                        start: Point::nm(10_000_000, 4_000_000),
                        end: Point::nm(10_000_000, 5_999_999),
                        width: Nm(200_000),
                    }],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier2_pour_aware(
                &eq_1nm,
                &board,
                NetId(1),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &higher,
                &PourPipelineConfig::default(),
                &mut stats,
                None,
            )
            .unwrap();
            assert!(!stats.modified);

            let shorter = MockRouter::new(|_, _, _| {
                route_out(
                    vec![Track {
                        net: NetId(1),
                        layer: LayerId(0),
                        start: Point::nm(10_000_000, 4_000_000),
                        end: Point::nm(10_000_000, 5_000_000),
                        width: Nm(200_000),
                    }],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier2_pour_aware(
                &shorter,
                &board,
                NetId(1),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &higher,
                &PourPipelineConfig::default(),
                &mut stats,
                None,
            )
            .unwrap();
            assert!(stats.modified);
            assert_eq!(tracks[0].end, Point::nm(10_000_000, 5_000_000));
        }
    }

    #[test]
    fn tier3_per_net_non_regression_on_blockers_and_higher_priority_nets_and_tuple_acceptance() {
        // Net 0: GND (3 pads -> 2 missing initially)
        // Net 1: B1 (2 pads -> 0 missing initially)
        // Net 2: B2 (3 pads -> 2 missing initially: pad 5..7)
        // Net 3: HIGH (higher_priority_net with L0 pour bridge at y in [16.4..17.6])
        let mut board = two_layer_board(
            vec![net(0, "GND"), net(1, "B1"), net(2, "B2"), net(3, "HIGH")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 8_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(0), LayerId(0), 14_000_000, 10_000_000, 400_000),
                // B1: connected initially
                smd_pad(3, NetId(1), LayerId(0), 8_000_000, 12_000_000, 400_000),
                smd_pad(4, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
                // B2: 3 pads, initially 1 track connects pad 5 -> pad 6, leaving pad 7 disconnected (before_missing = 1)
                smd_pad(5, NetId(2), LayerId(0), 14_000_000, 12_000_000, 400_000),
                smd_pad(6, NetId(2), LayerId(0), 15_500_000, 12_000_000, 400_000),
                smd_pad(7, NetId(2), LayerId(0), 17_000_000, 12_000_000, 400_000),
                // HIGH: connected by L0 pour bridge
                smd_pad(8, NetId(3), LayerId(0), 3_000_000, 17_000_000, 600_000),
                smd_pad(9, NetId(3), LayerId(0), 17_000_000, 17_000_000, 600_000),
            ],
        );
        board.zones = vec![make_zone_outline(
            NetId(3),
            LayerId(0),
            2_000_000,
            16_400_000,
            18_000_000,
            17_600_000,
        )];
        let ctx = PourContext::new(&board).unwrap();
        let higher: FxHashSet<NetId> = [NetId(3)].into_iter().collect();
        let cfg1 = PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        };

        let b1_ok = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(8_000_000, 12_000_000),
            end: Point::nm(10_000_000, 12_000_000),
            width: Nm(200_000),
        };
        let b2_part1 = Track {
            net: NetId(2),
            layer: LayerId(0),
            start: Point::nm(14_000_000, 12_000_000),
            end: Point::nm(15_500_000, 12_000_000),
            width: Nm(200_000),
        };
        let b2_part2 = Track {
            net: NetId(2),
            layer: LayerId(0),
            start: Point::nm(15_500_000, 12_000_000),
            end: Point::nm(17_000_000, 12_000_000),
            width: Nm(200_000),
        };
        let gnd_full = Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(2_000_000, 10_000_000),
            end: Point::nm(14_000_000, 10_000_000),
            width: Nm(200_000),
        };

        // Case A (Review finding #7): GND drops 2 -> 0 while clean blocker B1 regresses 0 -> 1.
        // Old `total_missing = 1 < 2` would commit; new per-net hard gate MUST REJECT!
        {
            let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let r = MockRouter::new(|_, _, _| {
                // Connects all 3 GND pads and keeps B2 at 1 missing, but drops B1 (0 -> 1)!
                route_out(
                    vec![gnd_full.clone(), b2_part1.clone()],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &higher,
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert!(
                !stats.modified,
                "Tier 3 must reject candidate that disconnects clean blocker B1 even when GND improves 2 -> 0"
            );
        }

        // Case B1 (Review finding #7): Pre-broken blocker B2 stays at 1 -> 1 while GND drops 1 -> 0.
        // Old code had `best_missing = 1`, `total_missing = 0 + 1 = 1` (rejected!);
        // new `(0, 1) < (1, 1)` MUST ACCEPT!
        {
            let gnd_half = Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(8_000_000, 10_000_000),
                width: Nm(200_000),
            };
            let mut tracks = vec![gnd_half, b1_ok.clone(), b2_part1.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let r = MockRouter::new(|_, _, _| {
                route_out(
                    vec![gnd_full.clone(), b1_ok.clone(), b2_part1.clone()],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &higher,
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert!(
                stats.modified,
                "Tier 3 must accept strict GND improvement (1 -> 0) when pre-broken blocker stays 1 -> 1"
            );
            assert_eq!(
                missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
                0
            );
        }

        // Case B2: Pre-broken blocker B2 stays 1 -> 1, GND stays 2 -> 2, wirelength is LONGER ->
        // MUST REJECT (kills `blocker_missing_sum +=` -> `*=` / `-=`).
        {
            let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let r = MockRouter::new(|_, _, _| {
                let extra_stub = Track {
                    net: NetId(0),
                    layer: LayerId(0),
                    start: Point::nm(2_000_000, 10_000_000),
                    end: Point::nm(4_000_000, 10_000_000),
                    width: Nm(200_000),
                };
                route_out(
                    vec![b1_ok.clone(), b2_part1.clone(), extra_stub],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &higher,
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert!(
                !stats.modified,
                "unchanged (net_missing, sum_blocker_missing) with longer WL must be rejected"
            );
        }

        // Case B3: GND stays 2 -> 2, B1 stays 0 -> 0, B2 improves 1 -> 0 -> `(2, 0) < (2, 1)` ACCEPTS!
        {
            let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let r = MockRouter::new(|_, _, _| {
                route_out(
                    vec![b1_ok.clone(), b2_part1.clone(), b2_part2.clone()],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &higher,
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert!(
                stats.modified,
                "strict improvement on sum_blocker_missing with equal net_missing must commit"
            );
            assert_eq!(
                missing_pad_connections(&board, NetId(2), &tracks, &vias, &state.result),
                0
            );
        }

        // Case C: Tier 3 candidate connects GND (2 -> 0) and keeps B1/B2 intact, but cuts across
        // higher_priority_net HIGH's L0 pour bridge (0 -> 1) -> MUST REJECT!
        {
            let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
            let mut vias = Vec::new();
            let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
            let mut stats = RecoveryStats::default();
            let r = MockRouter::new(|_, _, _| {
                let cutter = Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::nm(10_000_000, 12_000_000),
                    end: Point::nm(10_000_000, 19_000_000),
                    width: Nm(600_000),
                };
                route_out(
                    vec![gnd_full.clone(), b1_ok.clone(), b2_part1.clone(), cutter],
                    Vec::new(),
                    RouteStats::default(),
                )
            });
            super::recover_tier3_bounded_ripup(
                &r,
                &board,
                NetId(0),
                &ctx,
                &mut state,
                &mut tracks,
                &mut vias,
                &FxHashSet::default(),
                &FxHashSet::default(),
                &higher,
                &cfg1,
                &mut stats,
                None,
            )
            .unwrap();
            assert!(
                !stats.modified,
                "Tier 3 must reject candidate that regresses a higher_priority_net"
            );
            assert_eq!(
                missing_pad_connections(&board, NetId(3), &tracks, &vias, &state.result),
                0
            );
        }
    }

    #[test]
    fn tier3_locks_stage0_fanout_and_stitch_vias_while_allowing_tier1_dogbone_via_ripup() {
        let board = two_layer_board(
            vec![net(0, "GND"), net(1, "BLK")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
                smd_pad(3, NetId(1), LayerId(0), 12_000_000, 12_000_000, 400_000),
            ],
        );
        let ctx = PourContext::new(&board).unwrap();

        let gnd_fanout_stub = Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(2_000_000, 10_000_000),
            end: Point::nm(2_600_000, 10_000_000),
            width: Nm(200_000),
        };
        let gnd_fanout_via = Via {
            net: NetId(0),
            position: Point::nm(2_600_000, 10_000_000),
            diameter: Nm(400_000),
            drill: Nm(200_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let gnd_stitch_via = Via {
            net: NetId(0),
            position: Point::nm(5_000_000, 10_000_000),
            diameter: Nm(400_000),
            drill: Nm(200_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let gnd_tier1_stub = Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 10_000_000),
            end: Point::nm(10_600_000, 10_000_000),
            width: Nm(200_000),
        };
        let gnd_tier1_via = Via {
            net: NetId(0),
            position: Point::nm(10_600_000, 10_000_000),
            diameter: Nm(400_000),
            drill: Nm(200_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let blk_fanout_stub = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 12_000_000),
            end: Point::nm(10_500_000, 12_000_000),
            width: Nm(200_000),
        };
        let blk_fanout_via = Via {
            net: NetId(1),
            position: Point::nm(10_500_000, 12_000_000),
            diameter: Nm(400_000),
            drill: Nm(200_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let blk_sig_track = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_500_000, 12_000_000),
            end: Point::nm(12_000_000, 12_000_000),
            width: Nm(200_000),
        };
        let blk_sig_via = Via {
            net: NetId(1),
            position: Point::nm(11_500_000, 12_000_000),
            diameter: Nm(400_000),
            drill: Nm(200_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };

        let locked_fanout_tracks: FxHashSet<TrackMultiKey> = [
            track_multi_key(&gnd_fanout_stub),
            track_multi_key(&blk_fanout_stub),
        ]
        .into_iter()
        .collect();
        let locked_immutable_vias: FxHashSet<ViaMultiKey> = [
            via_multi_key(&gnd_fanout_via),
            via_multi_key(&gnd_stitch_via),
            via_multi_key(&blk_fanout_via),
        ]
        .into_iter()
        .collect();

        let mut tracks = vec![
            gnd_fanout_stub.clone(),
            gnd_tier1_stub.clone(),
            blk_fanout_stub.clone(),
            blk_sig_track.clone(),
        ];
        let mut vias = vec![
            gnd_fanout_via.clone(),
            gnd_stitch_via.clone(),
            gnd_tier1_via.clone(),
            blk_fanout_via.clone(),
            blk_sig_via.clone(),
        ];
        let mut state = PourState {
            candidates_by_layer: vec![std::sync::Arc::from([]); board.layers.len()],
            result: PourResult::default(),
        };
        let mut stats = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        };

        let gnd_fanout_via_c = gnd_fanout_via.clone();
        let gnd_stitch_via_c = gnd_stitch_via.clone();
        let gnd_tier1_via_c = gnd_tier1_via.clone();
        let blk_fanout_via_c = blk_fanout_via.clone();
        let blk_sig_via_c = blk_sig_via.clone();
        let gnd_fanout_stub_c = gnd_fanout_stub.clone();
        let gnd_tier1_stub_c = gnd_tier1_stub.clone();
        let blk_fanout_stub_c = blk_fanout_stub.clone();
        let blk_sig_track_c = blk_sig_track.clone();

        let r = MockRouter::new(move |_, seed, _| {
            // Stage 0 fanout stubs of BOTH GND and blocker BLK are locked symmetrically.
            assert!(seed.locked_tracks.contains(&gnd_fanout_stub_c));
            assert!(seed.locked_tracks.contains(&blk_fanout_stub_c));
            // Stage 0 fanout vias of BOTH GND and blocker BLK, plus GND's stitching via, are locked.
            assert!(seed.locked_vias.contains(&gnd_fanout_via_c));
            assert!(seed.locked_vias.contains(&gnd_stitch_via_c));
            assert!(seed.locked_vias.contains(&blk_fanout_via_c));
            // Tier 1 dog-bone track + via of GND and regular track + via of BLK are rip-upable!
            assert!(seed.existing_tracks.contains(&gnd_tier1_stub_c));
            assert!(seed.existing_tracks.contains(&blk_sig_track_c));
            assert!(seed.existing_vias.contains(&gnd_tier1_via_c));
            assert!(seed.existing_vias.contains(&blk_sig_via_c));
            assert!(!seed.locked_vias.contains(&gnd_tier1_via_c));
            assert!(!seed.existing_vias.contains(&blk_fanout_via_c));
            assert!(!seed.existing_vias.contains(&gnd_fanout_via_c));
            assert!(!seed.existing_vias.contains(&gnd_stitch_via_c));

            route_out(
                seed.locked_tracks.clone(),
                seed.locked_vias.clone(),
                RouteStats::default(),
            )
        });

        super::recover_tier3_bounded_ripup(
            &r,
            &board,
            NetId(0),
            &ctx,
            &mut state,
            &mut tracks,
            &mut vias,
            &locked_fanout_tracks,
            &locked_immutable_vias,
            &FxHashSet::default(),
            &cfg,
            &mut stats,
            None,
        )
        .unwrap();
        assert_eq!(stats.tier3_iters, 1);
    }
}
