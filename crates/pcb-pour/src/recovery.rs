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

/// Shared immutable inputs for Tier 1–3 stranded-pad recovery passes.
pub(crate) struct RecoveryContext<'a> {
    pub(crate) board: &'a Board,
    pub(crate) pour: &'a PourContext,
    pub(crate) legality: &'a StaticLegalityIndex,
    pub(crate) config: &'a PourPipelineConfig,
    pub(crate) observer: Option<&'a dyn RouteObserver>,
}

impl<'a> RecoveryContext<'a> {
    /// Construct a [`RecoveryContext`] borrowing `legality` directly from `pour`.
    pub(crate) fn new(
        board: &'a Board,
        pour: &'a PourContext,
        config: &'a PourPipelineConfig,
        observer: Option<&'a dyn RouteObserver>,
    ) -> Self {
        Self {
            board,
            pour,
            legality: &pour.legality,
            config,
            observer,
        }
    }
}

/// Shared mutable pour state, copper vectors, and telemetry updated by recovery passes.
pub(crate) struct RecoveryState<'a> {
    pub(crate) state: &'a mut PourState,
    pub(crate) tracks: &'a mut Vec<Track>,
    pub(crate) vias: &'a mut Vec<Via>,
    pub(crate) stats: &'a mut RecoveryStats,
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
pub(crate) fn recover_tier1_dogbone(
    rcx: &RecoveryContext<'_>,
    net_id: NetId,
    pour: &PourResult,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    stats: &mut RecoveryStats,
) -> usize {
    let board = rcx.board;
    let legality = rcx.legality;
    let config = rcx.config;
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
    let eff_via_d = board.effective_via_diameter(net_id);
    let via_d = eff_via_d.0;
    let via_r = (via_d + 1) / 2;
    let track_w = board.effective_trace_width(net_id);
    let board_diag = (board.outline.width().0.max(0) as f64)
        .hypot(board.outline.height().0.max(0) as f64)
        .ceil() as i64;
    let max_radius =
        resolve_escape_max_radius_nm(config.dogbone_max_radius_nm, eff_via_d, track_w, eff_clr)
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

        // 1. Direct via-in-pad when permitted by `Board::allows_via_in_pad`.
        let pad_allows_vip =
            board.allows_via_in_pad(pad, legality.is_exposed_thermal_pad(pi), None);
        if pad_allows_vip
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
        let min_via_r = if pad_allows_vip {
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
pub(crate) fn recover_tier2_pour_aware<R: SeededRouter>(
    inner: &R,
    rcx: &RecoveryContext<'_>,
    rstate: &mut RecoveryState<'_>,
    net_id: NetId,
    higher_priority_nets: &FxHashSet<NetId>,
) -> Result<(), RouteError> {
    let board = rcx.board;
    let ctx = rcx.pour;
    let config = rcx.config;
    let observer = rcx.observer;
    let state = &mut *rstate.state;
    let tracks = &mut *rstate.tracks;
    let vias = &mut *rstate.vias;
    let stats = &mut *rstate.stats;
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
pub(crate) fn recover_tier3_bounded_ripup<R: SeededRouter>(
    inner: &R,
    rcx: &RecoveryContext<'_>,
    rstate: &mut RecoveryState<'_>,
    net_id: NetId,
    locked_fanout_tracks: &FxHashSet<TrackMultiKey>,
    locked_immutable_vias: &FxHashSet<ViaMultiKey>,
    higher_priority_nets: &FxHashSet<NetId>,
) -> Result<(), RouteError> {
    let board = rcx.board;
    let ctx = rcx.pour;
    let config = rcx.config;
    let observer = rcx.observer;
    let state = &mut *rstate.state;
    let tracks = &mut *rstate.tracks;
    let vias = &mut *rstate.vias;
    let stats = &mut *rstate.stats;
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
            rcx,
            net_id,
            &cand_state.result,
            &mut cand_tracks,
            &mut cand_vias,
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
    polygon: pcb_core::Polygon,
    layers: pcb_core::LayerSet,
    blocking_nets: Vec<NetId>,
}

/// Build the 4 spoke-corridor polygons (`[+X, -X, +Y, -Y]` in pad-local thermal frame) around
/// `pad` for zone `zo`, representing the copper-free keepout footprint needed to unblock a
/// full-width thermal spoke and `min_thickness` pour connection outside `thermal_gap`.
fn thermal_spoke_corridors(pad: &Pad, zo: &pcb_core::ZoneOutline) -> [pcb_core::Polygon; 4] {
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
    let make_poly = |x0: f64, y0: f64, x1: f64, y1: f64| -> pcb_core::Polygon {
        pcb_core::Polygon::new(vec![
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
    let state = &mut *rstate.state;
    let tracks = &mut *rstate.tracks;
    let vias = &mut *rstate.vias;
    let stats = &mut *rstate.stats;

    let mut cur_starved = count_thermal_relief_issues(&state.result, net_id);
    if cur_starved == 0 {
        return Ok(());
    }

    let before_higher_missing: Vec<(NetId, usize)> = higher_priority_nets
        .iter()
        .map(|&hn| {
            (
                hn,
                missing_pad_connections(board, hn, tracks, vias, &state.result),
            )
        })
        .collect();
    let before_higher_starved: Vec<(NetId, usize)> = higher_priority_nets
        .iter()
        .map(|&hn| (hn, count_thermal_relief_issues(&state.result, hn)))
        .collect();
    let before_net_missing = missing_pad_connections(board, net_id, tracks, vias, &state.result);

    // Bounded outer rounds (each round resolves at least one starved thermal or stops).
    let max_rounds = cur_starved.clamp(1, 4);
    for _round in 0..max_rounds {
        check_cancelled(rcx.observer)?;
        let mut targets: Vec<(pcb_core::PadId, LayerId, NetId)> = state
            .result
            .starved_thermals
            .iter()
            .filter(|s| {
                s.net == net_id && s.resolved_spokes > 0 && s.resolved_spokes < s.required_spokes
            })
            .map(|s| (s.pad, s.layer, s.net))
            .collect();
        for isl in &state.result.isolated_thermal_islands {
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

            let mut corridor_polys: Vec<(pcb_core::Polygon, pcb_core::LayerSet)> =
                thermal_spoke_corridors(pad, zo)
                    .into_iter()
                    .map(|p| (p, pcb_core::LayerSet::Single(st_layer)))
                    .collect();
            // For unstitched single-pad isolated islands, also consider:
            // (1) the island's expanded bbox on `st_layer` (to clear tracks fencing it off), and
            // (2) the island's own bbox on `LayerSet::All` (to clear opposite-layer tracks
            //     blocking Phase C from placing a stitching via inside the island).
            let isl_expand = zo.clearance + zo.min_thickness;
            for isl in &state.result.isolated_thermal_islands {
                if isl.net == st_net
                    && isl.layer == st_layer
                    && isl.pad == st_pad
                    && let Some(ibb) = isl.polygon.bbox()
                {
                    let eb = ibb.expand(isl_expand);
                    corridor_polys.push((
                        pcb_core::Polygon::new(vec![
                            eb.min,
                            Point::new(eb.max.x, eb.min.y),
                            eb.max,
                            Point::new(eb.min.x, eb.max.y),
                        ]),
                        pcb_core::LayerSet::Single(st_layer),
                    ));
                    corridor_polys.push((
                        pcb_core::Polygon::new(vec![
                            ibb.min,
                            Point::new(ibb.max.x, ibb.min.y),
                            ibb.max,
                            Point::new(ibb.min.x, ibb.max.y),
                        ]),
                        pcb_core::LayerSet::All,
                    ));
                }
            }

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
                if matches!(ko_layers, pcb_core::LayerSet::Single(_)) {
                    let hits_foreign_pad = board.pads.iter().any(|fp| {
                        fp.id != pad.id
                            && fp.net != Some(st_net)
                            && (fp.layers.contains(st_layer) || fp.drill.is_some())
                            && fp.bbox().intersects(poly_bb)
                            && pcb_core::distance::point_to_polygon_distance_nm(
                                fp.copper_center(),
                                &poly,
                            ) <= (fp.shape.max_extent().0 as f64) * 0.5
                    });
                    if hits_foreign_pad {
                        continue;
                    }
                }

                let mut blocking_set: FxHashSet<NetId> = FxHashSet::default();
                let mut hits_locked_foreign = false;
                for tr in tracks.iter() {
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
                        if higher_priority_nets.contains(&tr.net)
                            || locked_fanout_tracks.contains(&track_multi_key(tr))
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
                for v in vias.iter() {
                    if v.net == st_net
                        || !board
                            .layers
                            .iter()
                            .any(|l| ko_layers.contains(l.id) && v.spans_layer(l.id))
                    {
                        continue;
                    }
                    let vr = (v.diameter.max(v.drill).0 as f64) * 0.5;
                    if pcb_core::distance::point_to_polygon_distance_nm(v.position, &poly)
                        <= vr + 1.0
                    {
                        if higher_priority_nets.contains(&v.net)
                            || locked_immutable_vias.contains(&via_multi_key(v))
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

            for ThermalRecoveryCandidate {
                polygon: corridor_poly,
                layers: ko_layers,
                blocking_nets,
                ..
            } in candidates.into_iter().take(4)
            {
                check_cancelled(rcx.observer)?;
                let Some(corridor_bb) = corridor_poly.bbox() else {
                    continue;
                };
                let mut temp_board = board.clone();
                temp_board.keepouts.push(pcb_core::Keepout {
                    name: format!("__thermal_spoke_{}", pad.name),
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
                    plane_trunks: Vec::new(),
                    allow_ripup: false,
                    allow_power_layer_tracks: rcx.config.allow_power_layer_tracks,
                    ..RouteSeed::default()
                };
                let mut cancel_obs = rcx.observer.map(CancelOnlyObserver);
                let obs_arg = cancel_obs.as_mut().map(|o| o as &mut dyn RouteObserver);
                let routed = match inner.route_seeded_observed(&temp_board, &seed, obs_arg) {
                    Ok(out) => out,
                    Err(RouteError::Cancelled) => return Err(RouteError::Cancelled),
                    Err(_) => continue,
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
                let mut dirty =
                    rcx.pour
                        .dirty_layers_for_copper(board, &changed_tracks, &changed_vias);
                if let Some(li) = board.layers.iter().position(|l| l.id == st_layer) {
                    dirty[li] = true;
                }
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
                        let s_dirty =
                            rcx.pour
                                .dirty_layers_for_copper(board, &[], &cand_vias[vias_before..]);
                        let (next_state, s_fill) = rcx
                            .pour
                            .refill_for_changes(
                                board,
                                &cand_state,
                                &s_dirty,
                                &cand_tracks,
                                &cand_vias,
                            )
                            .map_err(pour_err_to_route_err)?;
                        cand_state = next_state;
                        if s_fill {
                            stats.fill_calls += 1;
                        }
                    }
                }

                if has_per_net_regression(
                    board,
                    &before_higher_missing,
                    &cand_tracks,
                    &cand_vias,
                    &cand_state.result,
                ) {
                    continue;
                }
                let higher_starved_regressed =
                    before_higher_starved.iter().any(|&(hn, before_s)| {
                        count_thermal_relief_issues(&cand_state.result, hn) > before_s
                    });
                if higher_starved_regressed {
                    continue;
                }
                let blocker_regressed = before_blocker_missing.iter().any(|&(bn, before_m)| {
                    missing_pad_connections(board, bn, &cand_tracks, &cand_vias, &cand_state.result)
                        > before_m
                });
                if blocker_regressed {
                    continue;
                }
                let after_net_missing = missing_pad_connections(
                    board,
                    net_id,
                    &cand_tracks,
                    &cand_vias,
                    &cand_state.result,
                );
                if after_net_missing > before_net_missing {
                    continue;
                }

                let after_starved = count_thermal_relief_issues(&cand_state.result, net_id);
                if after_starved < cur_starved {
                    cur_starved = after_starved;
                    *tracks = cand_tracks;
                    *vias = cand_vias;
                    *state = cand_state;
                    stats.modified = true;
                    improved_in_round = true;
                    break;
                }
            }
            if improved_in_round {
                break;
            }
        }
        if !improved_in_round || cur_starved == 0 {
            break;
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests;
