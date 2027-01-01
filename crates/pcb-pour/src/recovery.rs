//! Three-tier stranded pad / component recovery ladder (ADR-0008):
//!
//! - **Tier 1**: Off-grid dog-bone fanout (short escape stub + **Through-Via** or direct
//!   same-layer pour tie) for stranded **Surface-Mount Pads (SMD)** or `PadConnection::None` pads.
//! - **Tier 2**: Pour-aware fallback trace via [`SeededRouter::route_seeded`] with live
//!   **Filled Copper Zones** supplied as [`PlaneTrunk`]s (`allow_ripup: false`).
//! - **Tier 3**: Bounded targeted rip-up-and-reroute (`max_recovery_iterations`, default `3`)
//!   that negotiates blocking foreign signal nets alongside the stranded poured net, returning
//!   the best partial solution rather than aborting.

#[cfg(test)]
mod tests;
mod thermal;

#[cfg(test)]
use thermal::thermal_spoke_corridors;
pub(crate) use thermal::{count_thermal_relief_issues, recover_starved_thermals};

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
pub(super) struct CancelOnlyObserver<'a>(pub(super) &'a dyn RouteObserver);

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
pub(super) fn check_cancelled(observer: Option<&dyn RouteObserver>) -> Result<(), RouteError> {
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
pub(super) fn has_per_net_regression(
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
/// within `dogbone_max_radius` (default `2 * (via_diameter + eff_clearance)`) for the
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
        resolve_escape_max_radius_nm(config.dogbone_max_radius, eff_via_d, track_w, eff_clr)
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
            && legality.is_via_legal_indexed(
                board,
                net_id,
                pad.position,
                crate::legality::IndexedCopperView {
                    tracks,
                    vias,
                    dynamic: &dynamic,
                },
                0,
            )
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
                                    crate::legality::TrackProbe {
                                        net: net_id,
                                        layer: pad_layer,
                                        start: pad.position,
                                        end: pt,
                                        width: w,
                                    },
                                    crate::legality::IndexedCopperView {
                                        tracks,
                                        vias,
                                        dynamic: &dynamic,
                                    },
                                )
                            {
                                best_stub_only = Some((pad_layer, pt, hit_comp));
                            }
                        }

                        // Check dog-bone stub + Through-Via.
                        if r >= min_via_r
                            && best_via_candidate.is_none()
                            && let Some(hit_comp) = via_hits_other_comp(pt, &mut comp_uf)
                            && legality.is_via_legal_indexed(
                                board,
                                net_id,
                                pt,
                                crate::legality::IndexedCopperView {
                                    tracks,
                                    vias,
                                    dynamic: &dynamic,
                                },
                                0,
                            )
                            && legality.is_track_legal_indexed(
                                board,
                                crate::legality::TrackProbe {
                                    net: net_id,
                                    layer: pad_layer,
                                    start: pad.position,
                                    end: pt,
                                    width: w,
                                },
                                crate::legality::IndexedCopperView {
                                    tracks,
                                    vias,
                                    dynamic: &dynamic,
                                },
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
