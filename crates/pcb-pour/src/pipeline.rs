//! Composable [`PourPipeline`] and [`PostPourRouter`] wrappers implementing [`Router`]
//! (ADR-0008, ADR-0012).

use std::cmp::Reverse;

use pcb_core::observe::{
    TrackMultiKey, ViaMultiKey, check_cancelled, emit_event, track_multi_key, via_multi_key,
    wants_events,
};
use pcb_core::time::ElapsedTimer;
use pcb_core::{
    Board, DebugLayer, DebugOverlay, DebugPrimitive, LayerId, NetId, Nm, PadConnection,
    PhaseTiming, RouteError, RouteEvent, RouteObserver, RouteOutput, RoutePhase, RouteSeed,
    RouteStats, Router, SeededRouter, Track, Via, ZoneOutline,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::config::PourPipelineConfig;
use crate::emi::{EmiStitchOutcome, run_emi_stitching};
use crate::fanout::run_plane_fanout;
use crate::filler::PourContext;
use crate::recovery::{
    RecoveryStats, missing_pad_connections, recover_tier1_dogbone, recover_tier2_pour_aware,
    recover_tier3_bounded_ripup,
};
use crate::stitch::stitch_net_pours;
use crate::{PourError, PourResult};

/// Composable poured-board routing pipeline wrapping any [`SeededRouter`] (ADR-0012).
///
/// Short-circuits directly to `inner.route(board)` when `board.zones.is_empty()`.
/// On boards with declared **Zone Outlines**, executes:
/// 1. Poured-net deferral (100% connectable-pad coverage) and initial signal routing.
/// 2. Copper pour filling (`pcb-pour`) + per-net processing in `(Reverse(max_priority), net_id)`
///    order with intermediate re-pours when higher-priority nets add copper.
/// 3. Two-phase stitching (Phase A minimum-via spanning forest + Phase B large **Dead Copper**
///    island rescue/multi-stitching).
/// 4. Tier 1 (off-grid dog-bone) → Tier 2 (pour-aware fallback trace) → Tier 3 (bounded
///    targeted rip-up-and-reroute) stranded-pad recovery.
/// 5. Final `pcb-pour` pass, aggregated [`RouteStats`], and merged [`DebugOverlay`].
#[derive(Clone, Debug)]
pub struct PourPipeline<R> {
    inner: R,
    config: PourPipelineConfig,
    name_override: Option<String>,
}

impl<R> PourPipeline<R> {
    /// Wrap `inner` with default [`PourPipelineConfig`] settings.
    pub fn new(inner: R) -> Self {
        Self {
            inner,
            config: PourPipelineConfig::default(),
            name_override: None,
        }
    }

    /// Wrap `inner` with an explicit [`PourPipelineConfig`].
    pub fn with_config(inner: R, config: PourPipelineConfig) -> Self {
        Self {
            inner,
            config,
            name_override: None,
        }
    }

    /// Override [`Router::name`] (by default delegates to `inner.name()`).
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name_override = Some(name.into());
        self
    }

    /// Access the wrapped inner router.
    pub fn inner(&self) -> &R {
        &self.inner
    }

    /// Access the pipeline configuration.
    pub fn config(&self) -> &PourPipelineConfig {
        &self.config
    }
}

/// Composable post-route pour and stitching wrapper for any plain [`Router`] (ADR-0012).
///
/// Short-circuits directly to `inner.route(board)` when `board.zones.is_empty()`.
/// On boards with declared **Zone Outlines**, routes all nets with `inner.route(board)`,
/// fills pours, runs two-phase stitching (Phase A + Phase B) and Tier 1 off-grid dog-bone
/// recovery in `(Reverse(max_priority), net_id)` order, and emits a final clean pour with
/// aggregated [`RouteStats`] and merged [`DebugOverlay`].
#[derive(Clone, Debug)]
pub struct PostPourRouter<R> {
    inner: R,
    config: PourPipelineConfig,
    name_override: Option<String>,
}

impl<R> PostPourRouter<R> {
    /// Wrap `inner` with default [`PourPipelineConfig`] settings.
    pub fn new(inner: R) -> Self {
        Self {
            inner,
            config: PourPipelineConfig::default(),
            name_override: None,
        }
    }

    /// Wrap `inner` with an explicit [`PourPipelineConfig`].
    pub fn with_config(inner: R, config: PourPipelineConfig) -> Self {
        Self {
            inner,
            config,
            name_override: None,
        }
    }

    /// Override [`Router::name`] (by default delegates to `inner.name()`).
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name_override = Some(name.into());
        self
    }

    /// Access the wrapped inner router.
    pub fn inner(&self) -> &R {
        &self.inner
    }

    /// Access the pipeline configuration.
    pub fn config(&self) -> &PourPipelineConfig {
        &self.config
    }
}

pub(crate) fn pour_err_to_route_err(err: PourError) -> RouteError {
    RouteError::RoutingFailed(format!("pour failed: {err}"))
}

/// Multiset of immutable copper already emitted via [`RouteEvent::LockedCopperAdded`] so
/// Tier 1–3 per-net diffs never double-count locked copper.
#[derive(Default)]
struct EmittedLockedCopper {
    tracks: FxHashMap<TrackMultiKey, usize>,
    vias: FxHashMap<ViaMultiKey, usize>,
}

impl EmittedLockedCopper {
    fn record(&mut self, tracks: &[Track], vias: &[Via]) {
        for tr in tracks {
            *self.tracks.entry(track_multi_key(tr)).or_insert(0) += 1;
        }
        for v in vias {
            *self.vias.entry(via_multi_key(v)).or_insert(0) += 1;
        }
    }

    fn non_locked_by_net(
        &self,
        tracks: &[Track],
        vias: &[Via],
    ) -> FxHashMap<NetId, (Vec<Track>, Vec<Via>)> {
        let mut rem_tracks = self.tracks.clone();
        let mut rem_vias = self.vias.clone();
        let mut by_net: FxHashMap<NetId, (Vec<Track>, Vec<Via>)> = FxHashMap::default();
        for tr in tracks {
            let key = track_multi_key(tr);
            if let Some(cnt) = rem_tracks.get_mut(&key)
                && *cnt > 0
            {
                *cnt -= 1;
                continue;
            }
            by_net.entry(tr.net).or_default().0.push(tr.clone());
        }
        for v in vias {
            let key = via_multi_key(v);
            if let Some(cnt) = rem_vias.get_mut(&key)
                && *cnt > 0
            {
                *cnt -= 1;
                continue;
            }
            by_net.entry(v.net).or_default().1.push(v.clone());
        }
        by_net
    }
}

fn emit_non_locked_net_diffs(
    observer: &mut Option<&mut (dyn RouteObserver + '_)>,
    before: &FxHashMap<NetId, (Vec<Track>, Vec<Via>)>,
    after: &FxHashMap<NetId, (Vec<Track>, Vec<Via>)>,
) -> Result<(), RouteError> {
    let mut nets: Vec<NetId> = before
        .keys()
        .chain(after.keys())
        .copied()
        .collect::<FxHashSet<_>>()
        .into_iter()
        .collect();
    nets.sort_unstable();

    let empty = (Vec::new(), Vec::new());
    for net in nets {
        let prev = before.get(&net).unwrap_or(&empty);
        let cur = after.get(&net).unwrap_or(&empty);
        if prev != cur {
            if cur.0.is_empty() && cur.1.is_empty() {
                emit_event(observer, RouteEvent::NetRippedUp { net })?;
            } else {
                emit_event(
                    observer,
                    RouteEvent::NetRouted {
                        net,
                        tracks: cur.0.clone(),
                        vias: cur.1.clone(),
                    },
                )?;
            }
        }
    }
    Ok(())
}

/// Identify all poured nets sorted by `(Reverse(max_priority), Reverse(track_w), net_id)` and
/// the subset of poured nets whose connectable pads all lie inside or project onto a same-net
/// **Zone Outline** (ADR-0008, ADR-0014).
fn classify_poured_nets(board: &Board) -> (Vec<NetId>, Vec<NetId>) {
    let mut max_priority_by_net: FxHashMap<NetId, u32> = FxHashMap::default();
    for z in &board.zones {
        max_priority_by_net
            .entry(z.net)
            .and_modify(|p| *p = (*p).max(z.priority))
            .or_insert(z.priority);
    }

    let mut ordered_poured: Vec<(u32, Nm, NetId)> = max_priority_by_net
        .into_iter()
        .map(|(net, prio)| (prio, board.effective_trace_width(net), net))
        .collect();
    ordered_poured.sort_by_key(|&(prio, track_w, net)| (Reverse(prio), Reverse(track_w), net));

    let ordered_nets: Vec<NetId> = ordered_poured.iter().map(|&(_, _, net)| net).collect();
    let mut sorted_layer_zones: FxHashMap<LayerId, Vec<&ZoneOutline>> = FxHashMap::default();
    let mut indexed_zones: Vec<(usize, &ZoneOutline)> = board.zones.iter().enumerate().collect();
    indexed_zones.sort_by_key(|&(zi, z)| (Reverse(z.priority), zi));
    for (_, z) in indexed_zones {
        sorted_layer_zones.entry(z.layer).or_default().push(z);
    }
    let mut deferred_nets = Vec::new();

    for &net_id in &ordered_nets {
        let mut total_pads = 0usize;
        let mut connectable_pads = 0usize;
        let mut all_covered = true;

        for pad in &board.pads {
            if pad.net != Some(net_id) {
                continue;
            }
            total_pads += 1;
            if pad.zone_connect == Some(PadConnection::None) {
                continue;
            }
            connectable_pads += 1;
            let covered = board.layers.iter().any(|layer| {
                sorted_layer_zones
                    .get(&layer.id)
                    .and_then(|zones| {
                        zones
                            .iter()
                            .find(|z| z.outline.contains_point(pad.position))
                    })
                    .is_some_and(|win| win.net == net_id)
            });
            if !covered {
                all_covered = false;
                break;
            }
        }

        if total_pads >= 2 && connectable_pads >= 1 && all_covered {
            deferred_nets.push(net_id);
        }
    }

    (ordered_nets, deferred_nets)
}

/// Build the merged [`DebugOverlay`] from inner router layers and pipeline diagnostics
/// (gated by `emit_debug_overlay`).
fn build_merged_overlay(
    inner_debug: DebugOverlay,
    fanout_vias: &[Via],
    final_pour: &PourResult,
    emit_debug_overlay: bool,
) -> DebugOverlay {
    if !emit_debug_overlay {
        return DebugOverlay::new();
    }

    let mut merged = inner_debug;
    if !fanout_vias.is_empty() {
        let mut fanout_layer = DebugLayer::new("plane-fanout");
        for v in fanout_vias {
            let r = Nm(v.diameter.0 / 2 + 120_000);
            fanout_layer.primitives.push(DebugPrimitive::Circle {
                center: v.position,
                radius: r,
                color: "#22d3ee".to_string(),
                opacity: 0.75,
            });
        }
        merged.push_layer(fanout_layer);
    }

    let mut dead_layer = DebugLayer::new("dead-copper");
    for dc in &final_pour.dead_copper {
        if dc.pruned && dc.polygon.is_valid() {
            dead_layer.primitives.push(DebugPrimitive::Polygon {
                outer: dc.polygon.outer.clone(),
                holes: dc.polygon.holes.clone(),
                fill: "none".to_string(),
                stroke: Some("#f59e0b".to_string()),
                dashed: true,
                opacity: 0.8,
            });
        }
    }
    merged.push_layer(dead_layer);
    merged
}

impl<R: SeededRouter> PourPipeline<R> {
    /// Route `board` through the full poured-board pipeline, delivering incremental progress
    /// events and honoring cooperative cancellation via `observer` when present.
    ///
    /// When `board.zones.is_empty()`, short-circuits directly to
    /// `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)`.
    pub fn route_observed(
        &self,
        board: &Board,
        mut observer: Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<RouteOutput, RouteError> {
        if board.zones.is_empty() {
            return if observer.is_some() {
                self.inner
                    .route_seeded_observed(board, &RouteSeed::default(), observer)
            } else {
                self.inner.route(board)
            };
        }

        let started = ElapsedTimer::start();
        board.validate()?;
        check_cancelled(&observer)?;

        let mut emitted_locked = EmittedLockedCopper::default();
        let (ordered_poured, deferred_nets) = classify_poured_nets(board);

        // Stage 0: Pre-route Plane Fanout and effective inner Power-layer PlaneTrunks (ADR-0009).
        if wants_events(&observer) {
            emit_event(
                &mut observer,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::PlaneFanout,
                },
            )?;
        }
        let stage0_start = ElapsedTimer::start();
        let fanout = run_plane_fanout(board, &self.config).map_err(pour_err_to_route_err)?;
        let stage0_ms = stage0_start.elapsed_ms();
        if wants_events(&observer) && (!fanout.tracks.is_empty() || !fanout.vias.is_empty()) {
            emitted_locked.record(&fanout.tracks, &fanout.vias);
            emit_event(
                &mut observer,
                RouteEvent::LockedCopperAdded {
                    tracks: fanout.tracks.clone(),
                    vias: fanout.vias.clone(),
                },
            )?;
        }
        check_cancelled(&observer)?;

        let nets_with_plane_trunks: FxHashSet<NetId> =
            fanout.plane_trunks.iter().map(|t| t.net).collect();
        let locked_fanout_tracks: FxHashSet<TrackMultiKey> =
            fanout.tracks.iter().map(track_multi_key).collect();
        let mut locked_immutable_vias: FxHashSet<ViaMultiKey> =
            fanout.vias.iter().map(via_multi_key).collect();

        // Nets carrying inner Power-layer `plane_trunks` are NOT added to `skip_nets`:
        // locked fanout stubs/vias + THT barrels already unify in-zone pads with the trunk so
        // signal routing does zero work for fully-connected planes while routing only out-of-zone
        // and un-fannable pads on Signal/Mixed layers (ADR-0009).
        let stage1_skip_nets: Vec<NetId> = deferred_nets
            .iter()
            .copied()
            .filter(|id| !nets_with_plane_trunks.contains(id))
            .collect();

        // Stage 1: Initial signal routing with locked Plane Fanout copper, PlaneTrunks, and
        // deferred non-plane poured nets.
        let initial_seed = RouteSeed {
            locked_tracks: fanout.tracks.clone(),
            locked_vias: fanout.vias.clone(),
            skip_nets: stage1_skip_nets.clone(),
            plane_trunks: fanout.plane_trunks,
            allow_power_layer_tracks: self.config.allow_power_layer_tracks,
            ..RouteSeed::default()
        };
        let stage1_start = ElapsedTimer::start();
        let inner_out =
            self.inner
                .route_seeded_observed(board, &initial_seed, observer.as_deref_mut())?;
        let stage1_ms = stage1_start.elapsed_ms();
        check_cancelled(&observer)?;

        let mut total_iterations = inner_out.stats.iterations;
        let mut peak_heap_bytes = inner_out.stats.estimated_heap_bytes;
        let mut notes = inner_out.stats.notes;
        let inner_phases = inner_out.stats.phases;

        let mut tracks = inner_out.solution.tracks;
        let mut vias = inner_out.solution.vias;

        // Stage 2: Initial copper pour fill via reusable `PourContext` + value-typed `PourState`.
        if wants_events(&observer) {
            emit_event(
                &mut observer,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::PourFill,
                },
            )?;
        }
        let stage2_start = ElapsedTimer::start();
        let ctx = PourContext::new(board).map_err(pour_err_to_route_err)?;
        let mut state = ctx
            .fill_initial(board, &tracks, &vias)
            .map_err(pour_err_to_route_err)?;
        let stage2_ms = stage2_start.elapsed_ms();
        let mut fill_calls: u32 = 1;
        if wants_events(&observer) {
            emit_event(
                &mut observer,
                RouteEvent::PoursUpdated {
                    zones: state.result.zones.clone(),
                },
            )?;
        }
        check_cancelled(&observer)?;
        let pour_live_bytes = ctx.live_heap_bytes(&state);
        peak_heap_bytes =
            Some(peak_heap_bytes.map_or(pour_live_bytes, |cur| cur.max(pour_live_bytes)));

        // Stage 3: Process poured nets in descending priority order `(Reverse(max_priority), net_id)`
        // with two-phase stitching, Tier 1–3 recovery, and centralized dirty-layer refills.
        let stage3_start = ElapsedTimer::start();
        let mut total_stitch_vias = 0usize;
        let mut total_rescued_islands = 0usize;
        let mut total_recovery_tracks = 0usize;
        let mut total_recovery_vias = 0usize;
        let mut total_tier2_runs = 0u32;
        let mut total_tier3_iters = 0u32;
        let mut higher_priority_nets: FxHashSet<NetId> = FxHashSet::default();

        for &net_id in &ordered_poured {
            check_cancelled(&observer)?;
            // Phase A + Phase B stitching.
            let vias_before_stitch = vias.len();
            let stitch_out = stitch_net_pours(
                board,
                net_id,
                &state.result,
                &ctx,
                &tracks,
                &mut vias,
                &self.config,
            )
            .map_err(pour_err_to_route_err)?;
            total_stitch_vias += stitch_out.placed_vias;
            total_rescued_islands += stitch_out.rescued_islands;

            if stitch_out.placed_vias != 0 {
                locked_immutable_vias.extend(vias[vias_before_stitch..].iter().map(via_multi_key));
                if wants_events(&observer) {
                    let added_vias = vias[vias_before_stitch..].to_vec();
                    emitted_locked.record(&[], &added_vias);
                    emit_event(
                        &mut observer,
                        RouteEvent::PhaseStarted {
                            phase: RoutePhase::PourStitch,
                        },
                    )?;
                    emit_event(
                        &mut observer,
                        RouteEvent::LockedCopperAdded {
                            tracks: Vec::new(),
                            vias: added_vias,
                        },
                    )?;
                }
                check_cancelled(&observer)?;
                let dirty = ctx.dirty_layers_for_copper(board, &[], &vias[vias_before_stitch..]);
                let (next_state, did_fill) = ctx
                    .refill_for_changes(board, &state, &dirty, &tracks, &vias)
                    .map_err(pour_err_to_route_err)?;
                state = next_state;
                if did_fill {
                    fill_calls += 1;
                }
                if wants_events(&observer) {
                    emit_event(
                        &mut observer,
                        RouteEvent::PoursUpdated {
                            zones: state.result.zones.clone(),
                        },
                    )?;
                }
            }

            check_cancelled(&observer)?;
            // Tier 1 -> Tier 2 -> Tier 3 recovery if pad-bearing components remain disconnected.
            let mut rec_stats = RecoveryStats::default();
            let tracks_before_t1 = tracks.len();
            let vias_before_t1 = vias.len();
            let before_t1 = if wants_events(&observer) {
                Some(emitted_locked.non_locked_by_net(&tracks, &vias))
            } else {
                None
            };
            let mut missing = recover_tier1_dogbone(
                board,
                net_id,
                &state.result,
                &ctx.legality,
                &mut tracks,
                &mut vias,
                &self.config,
                &mut rec_stats,
            );
            if rec_stats.modified {
                if let Some(before) = before_t1 {
                    emit_event(
                        &mut observer,
                        RouteEvent::PhaseStarted {
                            phase: RoutePhase::StrandedRecovery,
                        },
                    )?;
                    let after = emitted_locked.non_locked_by_net(&tracks, &vias);
                    emit_non_locked_net_diffs(&mut observer, &before, &after)?;
                }
                check_cancelled(&observer)?;
                let dirty = ctx.dirty_layers_for_copper(
                    board,
                    &tracks[tracks_before_t1..],
                    &vias[vias_before_t1..],
                );
                let (next_state, did_fill) = ctx
                    .refill_for_changes(board, &state, &dirty, &tracks, &vias)
                    .map_err(pour_err_to_route_err)?;
                state = next_state;
                if did_fill {
                    fill_calls += 1;
                }
                if wants_events(&observer) {
                    emit_event(
                        &mut observer,
                        RouteEvent::PoursUpdated {
                            zones: state.result.zones.clone(),
                        },
                    )?;
                }
                missing = missing_pad_connections(board, net_id, &tracks, &vias, &state.result);
            }

            if missing != 0 {
                check_cancelled(&observer)?;
                rec_stats.modified = false;
                let before_t2 = if wants_events(&observer) {
                    Some(emitted_locked.non_locked_by_net(&tracks, &vias))
                } else {
                    None
                };
                recover_tier2_pour_aware(
                    &self.inner,
                    board,
                    net_id,
                    &ctx,
                    &mut state,
                    &mut tracks,
                    &mut vias,
                    &higher_priority_nets,
                    &self.config,
                    &mut rec_stats,
                    observer.as_deref(),
                )?;
                if rec_stats.modified {
                    if let Some(before) = before_t2 {
                        emit_event(
                            &mut observer,
                            RouteEvent::PhaseStarted {
                                phase: RoutePhase::StrandedRecovery,
                            },
                        )?;
                        let after = emitted_locked.non_locked_by_net(&tracks, &vias);
                        emit_non_locked_net_diffs(&mut observer, &before, &after)?;
                        emit_event(
                            &mut observer,
                            RouteEvent::PoursUpdated {
                                zones: state.result.zones.clone(),
                            },
                        )?;
                    }
                    missing = missing_pad_connections(board, net_id, &tracks, &vias, &state.result);
                }
            }

            if missing != 0 {
                check_cancelled(&observer)?;
                rec_stats.modified = false;
                let before_t3 = if wants_events(&observer) {
                    Some(emitted_locked.non_locked_by_net(&tracks, &vias))
                } else {
                    None
                };
                recover_tier3_bounded_ripup(
                    &self.inner,
                    board,
                    net_id,
                    &ctx,
                    &mut state,
                    &mut tracks,
                    &mut vias,
                    &locked_fanout_tracks,
                    &locked_immutable_vias,
                    &higher_priority_nets,
                    &self.config,
                    &mut rec_stats,
                    observer.as_deref(),
                )?;
                if rec_stats.modified
                    && let Some(before) = before_t3
                {
                    emit_event(
                        &mut observer,
                        RouteEvent::PhaseStarted {
                            phase: RoutePhase::StrandedRecovery,
                        },
                    )?;
                    let after = emitted_locked.non_locked_by_net(&tracks, &vias);
                    emit_non_locked_net_diffs(&mut observer, &before, &after)?;
                    emit_event(
                        &mut observer,
                        RouteEvent::PoursUpdated {
                            zones: state.result.zones.clone(),
                        },
                    )?;
                }
            }

            total_iterations = total_iterations.saturating_add(rec_stats.inner_iterations);
            if let Some(h) = rec_stats.peak_heap_bytes {
                peak_heap_bytes = Some(peak_heap_bytes.map_or(h, |cur| cur.max(h)));
            }
            let cur_pour_bytes = ctx.live_heap_bytes(&state);
            peak_heap_bytes =
                Some(peak_heap_bytes.map_or(cur_pour_bytes, |cur| cur.max(cur_pour_bytes)));
            total_recovery_tracks += rec_stats.tier1_tracks;
            total_recovery_vias += rec_stats.tier1_vias;
            total_tier2_runs += rec_stats.tier2_runs;
            total_tier3_iters += rec_stats.tier3_iters;
            fill_calls += rec_stats.fill_calls;

            higher_priority_nets.insert(net_id);
        }
        let stage3_ms = stage3_start.elapsed_ms();

        // Stage 3b: Optional EMI and return-path Stitching Via policies (ADR-0010).
        // Completely skipped when `config.emi` has all sub-policies disabled (default).
        let mut emi_out = EmiStitchOutcome::default();
        let stage3b_ms = if self.config.emi.is_enabled() {
            check_cancelled(&observer)?;
            let stage3b_start = ElapsedTimer::start();
            let vias_before_emi = vias.len();
            emi_out = run_emi_stitching(
                board,
                &state.result,
                &tracks,
                &mut vias,
                &self.config.emi,
                &ctx.legality,
            )
            .map_err(pour_err_to_route_err)?;
            if emi_out.total_placed() != 0 {
                if wants_events(&observer) {
                    let added_vias = vias[vias_before_emi..].to_vec();
                    emitted_locked.record(&[], &added_vias);
                    emit_event(
                        &mut observer,
                        RouteEvent::PhaseStarted {
                            phase: RoutePhase::PourStitch,
                        },
                    )?;
                    emit_event(
                        &mut observer,
                        RouteEvent::LockedCopperAdded {
                            tracks: Vec::new(),
                            vias: added_vias,
                        },
                    )?;
                }
                check_cancelled(&observer)?;
                let dirty = ctx.dirty_layers_for_copper(board, &[], &vias[vias_before_emi..]);
                let (next_state, did_fill) = ctx
                    .refill_for_changes(board, &state, &dirty, &tracks, &vias)
                    .map_err(pour_err_to_route_err)?;
                state = next_state;
                if did_fill {
                    fill_calls += 1;
                }
                if wants_events(&observer) {
                    emit_event(
                        &mut observer,
                        RouteEvent::PoursUpdated {
                            zones: state.result.zones.clone(),
                        },
                    )?;
                }
            }
            Some(stage3b_start.elapsed_ms())
        } else {
            None
        };

        let cur_pour_bytes = ctx.live_heap_bytes(&state);
        peak_heap_bytes =
            Some(peak_heap_bytes.map_or(cur_pour_bytes, |cur| cur.max(cur_pour_bytes)));

        let pour = state.result;

        let debug = build_merged_overlay(
            inner_out.debug,
            &fanout.vias,
            &pour,
            self.config.emit_debug_overlay,
        );
        let dead_count = pour.dead_copper.len();
        let zone_count = pour.zones.len();

        notes.push(format!(
            "pour-pipeline: fanout_vias={} fanout_stubs={} fanout_shared={} fanout_unfanned={} deferred={} stitch_vias={} rescued_islands={} emi_return={} emi_fence={} emi_grid={} tier1_tracks={} tier1_vias={} tier2_runs={} tier3_iters={} zones={} dead_copper={} fill_calls={} fanout_fill_calls={}",
            fanout.vias.len(),
            fanout.tracks.len(),
            fanout.shared_count,
            fanout.unfanned_count,
            stage1_skip_nets.len(),
            total_stitch_vias,
            total_rescued_islands,
            emi_out.return_path_vias,
            emi_out.fence_vias,
            emi_out.grid_vias,
            total_recovery_tracks,
            total_recovery_vias,
            total_tier2_runs,
            total_tier3_iters,
            zone_count,
            dead_count,
            fill_calls,
            fanout.fill_calls,
        ));

        let mut phases = Vec::new();
        phases.push(PhaseTiming {
            name: "pour.stage0_fanout".to_string(),
            elapsed_ms: stage0_ms,
        });
        phases.push(PhaseTiming {
            name: "pour.stage1_route".to_string(),
            elapsed_ms: stage1_ms,
        });
        for p in inner_phases {
            phases.push(PhaseTiming {
                name: format!("inner.{}", p.name),
                elapsed_ms: p.elapsed_ms,
            });
        }
        phases.push(PhaseTiming {
            name: "pour.stage2_initial_fill".to_string(),
            elapsed_ms: stage2_ms,
        });
        phases.push(PhaseTiming {
            name: "pour.stage3_stitch_and_recovery".to_string(),
            elapsed_ms: stage3_ms,
        });
        if let Some(ms) = stage3b_ms {
            phases.push(PhaseTiming {
                name: "pour.stage3b_emi".to_string(),
                elapsed_ms: ms,
            });
        }

        let mut solution = pcb_core::RoutingSolution::new();
        solution.tracks = tracks;
        solution.vias = vias;
        solution.zones = pour.zones;

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms: started.elapsed_ms(),
                iterations: total_iterations,
                estimated_heap_bytes: peak_heap_bytes,
                notes,
                phases,
            },
            debug,
        })
    }
}

impl<R: SeededRouter> Router for PourPipeline<R> {
    fn name(&self) -> &str {
        self.name_override
            .as_deref()
            .unwrap_or_else(|| self.inner.name())
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        self.route_observed(board, None)
    }
}

impl<R: Router> Router for PostPourRouter<R> {
    fn name(&self) -> &str {
        self.name_override
            .as_deref()
            .unwrap_or_else(|| self.inner.name())
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        if board.zones.is_empty() {
            return self.inner.route(board);
        }

        let started = ElapsedTimer::start();
        board.validate()?;

        let stage1_start = ElapsedTimer::start();
        let inner_out = self.inner.route(board)?;
        let stage1_ms = stage1_start.elapsed_ms();
        let mut tracks = inner_out.solution.tracks;
        let mut vias = inner_out.solution.vias;
        let mut notes = inner_out.stats.notes;
        let inner_phases = inner_out.stats.phases;

        let (ordered_poured, _) = classify_poured_nets(board);
        let stage2_start = ElapsedTimer::start();
        let ctx = PourContext::new(board).map_err(pour_err_to_route_err)?;
        let mut state = ctx
            .fill_initial(board, &tracks, &vias)
            .map_err(pour_err_to_route_err)?;
        let stage2_ms = stage2_start.elapsed_ms();
        let mut fill_calls: u32 = 1;
        let mut peak_heap_bytes = inner_out.stats.estimated_heap_bytes;
        let pour_live_bytes = ctx.live_heap_bytes(&state);
        peak_heap_bytes =
            Some(peak_heap_bytes.map_or(pour_live_bytes, |cur| cur.max(pour_live_bytes)));

        let stage3_start = ElapsedTimer::start();
        let mut total_stitch_vias = 0usize;
        let mut total_rescued_islands = 0usize;
        let mut total_tier1_tracks = 0usize;
        let mut total_tier1_vias = 0usize;

        for &net_id in &ordered_poured {
            let vias_before_stitch = vias.len();
            let stitch_out = stitch_net_pours(
                board,
                net_id,
                &state.result,
                &ctx,
                &tracks,
                &mut vias,
                &self.config,
            )
            .map_err(pour_err_to_route_err)?;
            total_stitch_vias += stitch_out.placed_vias;
            total_rescued_islands += stitch_out.rescued_islands;

            if stitch_out.placed_vias != 0 {
                let dirty = ctx.dirty_layers_for_copper(board, &[], &vias[vias_before_stitch..]);
                let (next_state, did_fill) = ctx
                    .refill_for_changes(board, &state, &dirty, &tracks, &vias)
                    .map_err(pour_err_to_route_err)?;
                state = next_state;
                if did_fill {
                    fill_calls += 1;
                }
            }

            let mut rec_stats = RecoveryStats::default();
            let tracks_before_t1 = tracks.len();
            let vias_before_t1 = vias.len();
            let _ = recover_tier1_dogbone(
                board,
                net_id,
                &state.result,
                &ctx.legality,
                &mut tracks,
                &mut vias,
                &self.config,
                &mut rec_stats,
            );
            total_tier1_tracks += rec_stats.tier1_tracks;
            total_tier1_vias += rec_stats.tier1_vias;
            if rec_stats.modified {
                let dirty = ctx.dirty_layers_for_copper(
                    board,
                    &tracks[tracks_before_t1..],
                    &vias[vias_before_t1..],
                );
                let (next_state, did_fill) = ctx
                    .refill_for_changes(board, &state, &dirty, &tracks, &vias)
                    .map_err(pour_err_to_route_err)?;
                state = next_state;
                if did_fill {
                    fill_calls += 1;
                }
            }
            let cur_pour_bytes = ctx.live_heap_bytes(&state);
            peak_heap_bytes =
                Some(peak_heap_bytes.map_or(cur_pour_bytes, |cur| cur.max(cur_pour_bytes)));
        }
        let stage3_ms = stage3_start.elapsed_ms();

        let mut emi_out = EmiStitchOutcome::default();
        let stage3b_ms = if self.config.emi.is_enabled() {
            let stage3b_start = ElapsedTimer::start();
            let vias_before_emi = vias.len();
            emi_out = run_emi_stitching(
                board,
                &state.result,
                &tracks,
                &mut vias,
                &self.config.emi,
                &ctx.legality,
            )
            .map_err(pour_err_to_route_err)?;
            if emi_out.total_placed() != 0 {
                let dirty = ctx.dirty_layers_for_copper(board, &[], &vias[vias_before_emi..]);
                let (next_state, did_fill) = ctx
                    .refill_for_changes(board, &state, &dirty, &tracks, &vias)
                    .map_err(pour_err_to_route_err)?;
                state = next_state;
                if did_fill {
                    fill_calls += 1;
                }
            }
            Some(stage3b_start.elapsed_ms())
        } else {
            None
        };

        let cur_pour_bytes = ctx.live_heap_bytes(&state);
        peak_heap_bytes =
            Some(peak_heap_bytes.map_or(cur_pour_bytes, |cur| cur.max(cur_pour_bytes)));
        let pour = state.result;

        let debug =
            build_merged_overlay(inner_out.debug, &[], &pour, self.config.emit_debug_overlay);
        let dead_count = pour.dead_copper.len();
        let zone_count = pour.zones.len();

        notes.push(format!(
            "post-pour: stitch_vias={} rescued_islands={} emi_return={} emi_fence={} emi_grid={} tier1_tracks={} tier1_vias={} zones={} dead_copper={} fill_calls={}",
            total_stitch_vias,
            total_rescued_islands,
            emi_out.return_path_vias,
            emi_out.fence_vias,
            emi_out.grid_vias,
            total_tier1_tracks,
            total_tier1_vias,
            zone_count,
            dead_count,
            fill_calls,
        ));

        let mut phases = Vec::new();
        phases.push(PhaseTiming {
            name: "pour.stage1_route".to_string(),
            elapsed_ms: stage1_ms,
        });
        for p in inner_phases {
            phases.push(PhaseTiming {
                name: format!("inner.{}", p.name),
                elapsed_ms: p.elapsed_ms,
            });
        }
        phases.push(PhaseTiming {
            name: "pour.stage2_initial_fill".to_string(),
            elapsed_ms: stage2_ms,
        });
        phases.push(PhaseTiming {
            name: "pour.stage3_stitch_and_recovery".to_string(),
            elapsed_ms: stage3_ms,
        });
        if let Some(ms) = stage3b_ms {
            phases.push(PhaseTiming {
                name: "pour.stage3b_emi".to_string(),
                elapsed_ms: ms,
            });
        }

        let mut solution = pcb_core::RoutingSolution::new();
        solution.tracks = tracks;
        solution.vias = vias;
        solution.zones = pour.zones;

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms: started.elapsed_ms(),
                iterations: inner_out.stats.iterations,
                estimated_heap_bytes: peak_heap_bytes,
                notes,
                phases,
            },
            debug,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use pcb_core::{
        DebugLayer, DebugOverlay, DebugPrimitive, LayerId, Nm, Point, Polygon, Rect, RouteOutput,
        RouteStats, Router, SeededRouter, Track,
    };

    use super::*;

    struct MockRouter {
        name: &'static str,
        route_calls: AtomicUsize,
        seeded_calls: AtomicUsize,
    }

    impl MockRouter {
        fn new(name: &'static str) -> Self {
            Self {
                name,
                route_calls: AtomicUsize::new(0),
                seeded_calls: AtomicUsize::new(0),
            }
        }
    }

    impl Router for MockRouter {
        fn name(&self) -> &str {
            self.name
        }

        fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
            self.route_calls.fetch_add(1, Ordering::SeqCst);
            board.validate()?;
            let mut debug = DebugOverlay::new();
            let mut layer = DebugLayer::new("inner-debug");
            layer.primitives.push(DebugPrimitive::Circle {
                center: Point::mm(5.0, 5.0),
                radius: Nm::from_um(500),
                color: "#00ff00".to_string(),
                opacity: 0.5,
            });
            debug.push_layer(layer);
            Ok(RouteOutput {
                solution: pcb_core::RoutingSolution::new(),
                stats: RouteStats {
                    elapsed_ms: 1.5,
                    iterations: 4,
                    estimated_heap_bytes: Some(2048),
                    notes: vec!["inner-note".to_string()],
                    phases: vec![PhaseTiming {
                        name: "mock.route".to_string(),
                        elapsed_ms: 1.5,
                    }],
                },
                debug,
            })
        }
    }

    impl SeededRouter for MockRouter {
        fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
            self.seeded_calls.fetch_add(1, Ordering::SeqCst);
            board.validate()?;
            let mut out = RouteOutput::default();
            out.solution.tracks = seed.locked_tracks.clone();
            out.solution.vias = seed.locked_vias.clone();
            out.stats.iterations = 3;
            out.stats.estimated_heap_bytes = Some(4096);
            out.stats.notes.push("inner-seeded-note".to_string());
            out.stats.phases.push(PhaseTiming {
                name: "mock.seeded".to_string(),
                elapsed_ms: 0.75,
            });
            let mut layer = DebugLayer::new("inner-seeded");
            layer.primitives.push(DebugPrimitive::Circle {
                center: Point::mm(5.0, 5.0),
                radius: Nm::from_um(250),
                color: "#0000ff".to_string(),
                opacity: 0.4,
            });
            out.debug.push_layer(layer);
            Ok(out)
        }
    }

    #[test]
    fn name_delegation_and_with_name_override() {
        let pipe = PourPipeline::new(MockRouter::new("grid-pathfinder"));
        assert_eq!(pipe.name(), "grid-pathfinder");
        let renamed = pipe.with_name("grid-poured-ab");
        assert_eq!(renamed.name(), "grid-poured-ab");

        let post = PostPourRouter::new(MockRouter::new("naive"));
        assert_eq!(post.name(), "naive");
        let renamed_post = post.with_name("naive-poured");
        assert_eq!(renamed_post.name(), "naive-poured");
    }

    #[test]
    fn short_circuits_to_inner_route_when_board_has_no_zones() {
        let mut b = Board::builder("no_zones", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(8.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        let board = b.build();

        let pipe = PourPipeline::new(MockRouter::new("mock"));
        let out = pipe.route(&board).expect("short-circuit succeeds");
        assert_eq!(pipe.inner().route_calls.load(Ordering::SeqCst), 1);
        assert_eq!(pipe.inner().seeded_calls.load(Ordering::SeqCst), 0);
        assert_eq!(out.stats.iterations, 4);
        assert_eq!(out.stats.estimated_heap_bytes, Some(2048));
        assert_eq!(out.stats.notes, vec!["inner-note"]);
        assert_eq!(
            out.stats
                .phases
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            vec!["mock.route"]
        );
        assert_eq!(out.debug.layers.len(), 1);

        let post = PostPourRouter::new(MockRouter::new("mock-post"));
        let out_post = post.route(&board).expect("post short-circuit succeeds");
        assert_eq!(post.inner().route_calls.load(Ordering::SeqCst), 1);
        assert_eq!(out_post.stats.notes, vec!["inner-note"]);
        assert_eq!(
            out_post
                .stats
                .phases
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            vec!["mock.route"]
        );
    }

    #[test]
    fn stats_aggregation_and_debug_overlay_gating() {
        let mut b = Board::builder("with_zone", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        b.add_tht_pad(
            "G1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.4),
            Nm::from_mm(0.7),
            Some(gnd),
        );
        b.add_tht_pad(
            "G2",
            Point::mm(16.0, 10.0),
            Nm::from_mm(1.4),
            Nm::from_mm(0.7),
            Some(gnd),
        );
        b.add_zone(
            gnd,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
            Nm::from_um(250),
        );
        let board = b.build();

        let pipe_on = PourPipeline::new(MockRouter::new("mock"));
        let out_on = pipe_on.route(&board).expect("poured route succeeds");
        assert_eq!(out_on.stats.iterations, 3);
        assert!(
            out_on.stats.estimated_heap_bytes.unwrap_or(0) >= 4096,
            "peak heap must include max(inner_heap=4096, pour_live_bytes), got {:?}",
            out_on.stats.estimated_heap_bytes
        );
        assert!(out_on.stats.notes.iter().any(|n| n == "inner-seeded-note"));
        assert!(
            out_on
                .stats
                .notes
                .iter()
                .any(|n| n.starts_with("pour-pipeline:")
                    && n.contains("fill_calls=1 fanout_fill_calls=0"))
        );
        assert_eq!(
            out_on
                .stats
                .phases
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            vec![
                "pour.stage0_fanout",
                "pour.stage1_route",
                "inner.mock.seeded",
                "pour.stage2_initial_fill",
                "pour.stage3_stitch_and_recovery",
            ]
        );
        assert!(out_on.stats.phases.iter().all(|p| p.elapsed_ms >= 0.0));
        assert!(!out_on.debug.is_empty());
        assert!(out_on.debug.layers.iter().any(|l| l.name == "inner-seeded"));

        let cfg_off = PourPipelineConfig {
            emit_debug_overlay: false,
            ..PourPipelineConfig::default()
        };
        let pipe_off = PourPipeline::with_config(MockRouter::new("mock"), cfg_off);
        let out_off = pipe_off.route(&board).expect("poured route succeeds");
        assert!(out_off.debug.is_empty());
    }

    #[test]
    fn deferred_classification_and_priority_ordering() {
        let mut b = Board::builder("prio", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let partial = b.add_net("PARTIAL");

        // GND: all pads inside zone (priority 1) -> deferred
        b.add_tht_pad(
            "G1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b.add_tht_pad(
            "G2",
            Point::mm(25.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let mut z_gnd = pcb_core::ZoneOutline::new(
            gnd,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0)),
            Nm::from_um(250),
        );
        z_gnd.priority = 1;
        b.add_zone_outline(z_gnd);

        // VCC: all connectable pads inside zone (priority 5), plus 1 PadConnection::None pad
        // outside the zone -> STILL deferred per ADR-0008!
        b.add_tht_pad(
            "V1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(vcc),
        );
        b.add_tht_pad(
            "V2",
            Point::mm(15.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(vcc),
        );
        b.add_smd_circle_pad(
            "V_NONE",
            Point::mm(28.0, 18.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(vcc),
        );
        b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 15.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(partial),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(26.0, 15.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(partial),
        );
        let mut z_vcc = pcb_core::ZoneOutline::new(
            vcc,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(8.0, 8.0, 18.0, 12.0)),
            Nm::from_um(250),
        );
        z_vcc.priority = 5;
        b.add_zone_outline(z_vcc);
        b.add_zone(
            partial,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(2.0, 13.0, 8.0, 17.0)),
            Nm::from_um(250),
        );
        let mut board = b.build();
        board
            .pads
            .iter_mut()
            .find(|p| p.name == "V_NONE")
            .unwrap()
            .zone_connect = Some(PadConnection::None);

        let (ordered, deferred) = classify_poured_nets(&board);
        // Priority 5 (VCC) comes before priority 1 (GND), which comes before priority 0 (PARTIAL).
        assert_eq!(ordered, vec![vcc, gnd, partial]);
        assert_eq!(deferred, vec![vcc, gnd]);
        assert!(!deferred.contains(&partial));
        let _ = Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(0.0, 0.0),
            end: Point::mm(1.0, 0.0),
            width: Nm::from_um(250),
        };
    }

    #[test]
    fn config_accessors_return_configured_values() {
        let cfg = PourPipelineConfig {
            emit_debug_overlay: false,
            allow_power_layer_tracks: true,
            ..PourPipelineConfig::default()
        };
        let pipe = PourPipeline::with_config(MockRouter::new("m1"), cfg.clone());
        assert!(!pipe.config().emit_debug_overlay);
        assert!(pipe.config().allow_power_layer_tracks);

        let post = PostPourRouter::with_config(MockRouter::new("m2"), cfg);
        assert!(!post.config().emit_debug_overlay);
        assert!(post.config().allow_power_layer_tracks);
    }

    #[test]
    fn build_merged_overlay_emits_fanout_radius_and_filters_unpruned_dead_copper() {
        use crate::DeadCopperIsland;
        use pcb_core::FilledPolygon;

        let fanout_via = Via {
            net: NetId(1),
            position: Point::mm(5.0, 5.0),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        let poly = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(1.0, 1.0, 4.0, 4.0)));
        let pour = PourResult {
            zones: Vec::new(),
            dead_copper: vec![
                DeadCopperIsland {
                    net: NetId(1),
                    layer: LayerId::TOP,
                    area_nm2: poly.area_nm2(),
                    polygon: poly.clone(),
                    pruned: true,
                },
                DeadCopperIsland {
                    net: NetId(1),
                    layer: LayerId::BOTTOM,
                    area_nm2: poly.area_nm2(),
                    polygon: poly,
                    pruned: false,
                },
            ],
        };

        let merged = build_merged_overlay(DebugOverlay::new(), &[fanout_via], &pour, true);
        let fanout_layer = merged
            .layers
            .iter()
            .find(|l| l.name == "plane-fanout")
            .expect("plane-fanout layer present");
        assert_eq!(fanout_layer.primitives.len(), 1);
        match &fanout_layer.primitives[0] {
            DebugPrimitive::Circle { radius, .. } => assert_eq!(*radius, Nm(420_000)),
            other => panic!("expected Circle, got {other:?}"),
        }

        let dead_layer = merged
            .layers
            .iter()
            .find(|l| l.name == "dead-copper")
            .expect("dead-copper layer present");
        assert_eq!(dead_layer.primitives.len(), 1);

        let no_fanout = build_merged_overlay(DebugOverlay::new(), &[], &pour, true);
        assert!(no_fanout.layers.iter().all(|l| l.name != "plane-fanout"));
    }

    #[test]
    fn pour_pipeline_forwards_seed_fields_and_reports_elapsed_ms() {
        use std::sync::Mutex;
        use std::time::Duration;

        struct RecordingRouter {
            seen_seed: Mutex<Option<RouteSeed>>,
            sleep_ms: u64,
        }

        impl Router for RecordingRouter {
            fn name(&self) -> &str {
                "recording"
            }

            fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
                std::thread::sleep(Duration::from_millis(self.sleep_ms));
                Ok(RouteOutput::default())
            }
        }

        impl SeededRouter for RecordingRouter {
            fn route_seeded(
                &self,
                _board: &Board,
                seed: &RouteSeed,
            ) -> Result<RouteOutput, RouteError> {
                std::thread::sleep(Duration::from_millis(self.sleep_ms));
                *self.seen_seed.lock().unwrap() = Some(seed.clone());
                let mut out = RouteOutput::default();
                out.solution.tracks = seed.locked_tracks.clone();
                out.solution.vias = seed.locked_vias.clone();
                Ok(out)
            }
        }

        let mut b = Board::builder("seed_4l", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "G2",
            Point::mm(16.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        // VCC is poured on a Signal layer (BOTTOM), so it is deferred in `skip_nets` while GND
        // has an inner Power-layer plane trunk and is excluded from `skip_nets`.
        b.add_tht_pad(
            "V1",
            Point::mm(4.0, 16.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(vcc),
        );
        b.add_tht_pad(
            "V2",
            Point::mm(16.0, 16.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(vcc),
        );
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
            Nm::from_um(250),
        );
        b.add_zone(
            vcc,
            LayerId(3),
            Polygon::from_rect(Rect::from_mm(1.0, 13.0, 19.0, 19.0)),
            Nm::from_um(250),
        );
        let mut board = b.build();
        board.layers = vec![
            pcb_core::Layer::with_role(LayerId::TOP, "F.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Power),
            pcb_core::Layer::with_role(LayerId(2), "In2.Cu", pcb_core::LayerRole::Power),
            pcb_core::Layer::with_role(LayerId(3), "B.Cu", pcb_core::LayerRole::Signal),
        ];

        let cfg = PourPipelineConfig {
            allow_power_layer_tracks: true,
            ..PourPipelineConfig::default()
        };
        let pipe = PourPipeline::with_config(
            RecordingRouter {
                seen_seed: Mutex::new(None),
                sleep_ms: 5,
            },
            cfg,
        );
        let out = pipe.route(&board).expect("pipeline route");
        assert!(out.stats.elapsed_ms >= 4.0 && out.stats.elapsed_ms < 1000.0);
        let seed = pipe.inner().seen_seed.lock().unwrap().clone().unwrap();
        assert!(!seed.locked_tracks.is_empty());
        assert!(!seed.plane_trunks.is_empty());
        assert!(seed.allow_power_layer_tracks);
        assert_eq!(seed.skip_nets, vec![vcc]);

        let post = PostPourRouter::new(RecordingRouter {
            seen_seed: Mutex::new(None),
            sleep_ms: 5,
        });
        let post_out = post.route(&board).expect("post route");
        assert!(post_out.stats.elapsed_ms >= 4.0 && post_out.stats.elapsed_ms < 1000.0);
    }

    #[test]
    fn pour_pipeline_and_post_pour_stitch_rescue_and_emi_repour() {
        // 3-layer board: TOP = GND, IN1 = VCC (power), BOTTOM = GND.
        // TOP has 1 pad on left, BOTTOM has 1 pad on right, plus a large dead GND zone on TOP
        // overlapping BOTTOM so Phase A stitches and Phase B rescues; EMI grid places vias on GND
        // which MUST trigger re-pour cutting antipad holes in the IN1 VCC zone.
        let mut b = Board::builder("stitch_emi", Rect::from_mm(0.0, 0.0, 24.0, 20.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "G2",
            Point::mm(21.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(2),
            Some(gnd),
        );
        b.add_tht_pad(
            "V1",
            Point::mm(3.0, 17.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(vcc),
        );
        // Two separate TOP GND zones: left (pad-bearing) and right (padless dead island >= 10 mm^2).
        b.add_zone(
            gnd,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(1.5, 6.0, 10.0, 14.0)),
            Nm::from_um(250),
        );
        b.add_zone(
            gnd,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(13.0, 6.0, 22.5, 14.0)),
            Nm::from_um(250),
        );
        // Full BOTTOM GND zone overlapping both TOP zones.
        b.add_zone(
            gnd,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(1.5, 2.0, 22.5, 14.0)),
            Nm::from_um(250),
        );
        // IN1 VCC zone covering the entire board.
        b.add_zone(
            vcc,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.5, 1.5, 22.5, 18.5)),
            Nm::from_um(250),
        );
        let mut board = b.build();
        board.layers = vec![
            pcb_core::Layer::with_role(LayerId::TOP, "F.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(2), "B.Cu", pcb_core::LayerRole::Signal),
        ];

        // First verify stitching alone (EMI disabled) re-pours zones around newly placed
        // stitching vias (kills `stitch_out.placed_vias != 0` -> `== 0`).
        let pipe_no_emi = PourPipeline::new(MockRouter::new("mock"));
        let out_no_emi = pipe_no_emi.route(&board).expect("pipe stitch only");
        let vcc_no_emi = out_no_emi
            .solution
            .zones
            .iter()
            .find(|z| z.net == vcc && z.layer == LayerId(1))
            .unwrap();
        assert!(!out_no_emi.solution.vias.is_empty());
        for v in out_no_emi.solution.vias.iter().filter(|v| v.net == gnd) {
            assert!(
                vcc_no_emi
                    .polygons
                    .iter()
                    .all(|p| !p.contains_point(v.position)),
                "pipe did not re-pour after stitching"
            );
        }

        let post_no_emi = PostPourRouter::new(MockRouter::new("mock"));
        let post_out_no_emi = post_no_emi.route(&board).expect("post stitch only");
        let post_vcc_no_emi = post_out_no_emi
            .solution
            .zones
            .iter()
            .find(|z| z.net == vcc && z.layer == LayerId(1))
            .unwrap();
        assert!(!post_out_no_emi.solution.vias.is_empty());
        for v in post_out_no_emi
            .solution
            .vias
            .iter()
            .filter(|v| v.net == gnd)
        {
            assert!(
                post_vcc_no_emi
                    .polygons
                    .iter()
                    .all(|p| !p.contains_point(v.position)),
                "post-pour did not re-pour after stitching"
            );
        }

        // Single-net PostPourRouter test: ensures `stitch_out.placed_vias != 0` re-pours
        // the rescued dead island into `solution.zones` without a second net masking it.
        let mut b_single = Board::builder("post_single_net", Rect::from_mm(0.0, 0.0, 24.0, 20.0));
        let gnd_s = b_single.add_net("GND");
        b_single.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd_s),
        );
        b_single.add_smd_circle_pad(
            "G2",
            Point::mm(21.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd_s),
        );
        b_single.add_zone(
            gnd_s,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(1.5, 6.0, 10.0, 14.0)),
            Nm::from_um(250),
        );
        b_single.add_zone(
            gnd_s,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(13.0, 6.0, 22.5, 14.0)),
            Nm::from_um(250),
        );
        b_single.add_zone(
            gnd_s,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.5, 2.0, 22.5, 14.0)),
            Nm::from_um(250),
        );
        let board_single = b_single.build();
        let single_out = PostPourRouter::new(MockRouter::new("mock"))
            .route(&board_single)
            .expect("single-net post-pour");
        let top_gnd_polys: usize = single_out
            .solution
            .zones
            .iter()
            .filter(|z| z.net == gnd_s && z.layer == LayerId::TOP)
            .map(|z| z.polygons.len())
            .sum();
        assert_eq!(
            top_gnd_polys, 2,
            "rescued TOP island must be re-poured into zones"
        );

        let mut cfg = PourPipelineConfig::default();
        cfg.emi.grid = Some(crate::config::StitchGridConfig {
            pitch_nm: 4_000_000,
            ..Default::default()
        });

        let pipe = PourPipeline::with_config(MockRouter::new("mock"), cfg.clone());
        let out = pipe.route(&board).expect("pipe stitch+emi");
        let note = out
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("pour-pipeline:"))
            .unwrap();
        assert!(note.contains("stitch_vias="));
        assert!(!note.contains("stitch_vias=0 "), "note={note}");
        assert!(note.contains("rescued_islands=1 "), "note={note}");
        assert!(!note.contains("emi_grid=0 "), "note={note}");
        assert!(
            note.contains("fill_calls=3 fanout_fill_calls=1"),
            "expected stage2 + stitch + emi fills and 1 fanout fill, note={note}"
        );
        assert_eq!(
            out.stats
                .phases
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            vec![
                "pour.stage0_fanout",
                "pour.stage1_route",
                "inner.mock.seeded",
                "pour.stage2_initial_fill",
                "pour.stage3_stitch_and_recovery",
                "pour.stage3b_emi",
            ]
        );
        // Verify re-pour after EMI cut antipads in the IN1 VCC zone around every GND via.
        let vcc_zone = out
            .solution
            .zones
            .iter()
            .find(|z| z.net == vcc && z.layer == LayerId(1))
            .unwrap();
        for v in out.solution.vias.iter().filter(|v| v.net == gnd) {
            assert!(
                vcc_zone
                    .polygons
                    .iter()
                    .all(|p| !p.contains_point(v.position)),
                "VCC zone was not re-poured around GND via at {:?}",
                v.position
            );
        }

        let post = PostPourRouter::with_config(MockRouter::new("mock"), cfg);
        let post_out = post.route(&board).expect("post stitch+emi");
        let post_note = post_out
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("post-pour:"))
            .unwrap();
        assert!(!post_note.contains("stitch_vias=0 "), "note={post_note}");
        assert!(post_note.contains("rescued_islands=1 "), "note={post_note}");
        assert!(!post_note.contains("emi_grid=0 "), "note={post_note}");
        assert!(
            post_note.contains("fill_calls=3"),
            "expected stage2 + stitch + emi fills in post-pour, note={post_note}"
        );
        assert_eq!(
            post_out
                .stats
                .phases
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            vec![
                "pour.stage1_route",
                "inner.mock.route",
                "pour.stage2_initial_fill",
                "pour.stage3_stitch_and_recovery",
                "pour.stage3b_emi",
            ]
        );
        let post_vcc = post_out
            .solution
            .zones
            .iter()
            .find(|z| z.net == vcc && z.layer == LayerId(1))
            .unwrap();
        for v in post_out.solution.vias.iter().filter(|v| v.net == gnd) {
            assert!(
                post_vcc
                    .polygons
                    .iter()
                    .all(|p| !p.contains_point(v.position)),
                "post-pour VCC zone was not re-poured around GND via at {:?}",
                v.position
            );
        }
    }

    #[test]
    fn pour_pipeline_and_post_pour_trigger_tier1_tier2_and_tier3_recovery() {
        // Case A: Tier 1 dog-bone recovery:
        // Two GND SMD pads on TOP, GND zone ONLY on BOTTOM -> no TOP pour, so stitching places 0
        // vias, and Tier 1 places dog-bone stubs + vias to connect both pads to BOTTOM pour!
        let mut b1 = Board::builder("tier1_rec", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd1 = b1.add_net("GND");
        b1.add_tht_pad(
            "G1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd1),
        );
        b1.add_smd_circle_pad(
            "G2",
            Point::mm(16.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd1),
        );
        b1.add_zone(
            gnd1,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.5, 1.5, 18.5, 18.5)),
            Nm::from_um(250),
        );
        let board1 = b1.build();

        let pipe1 = PourPipeline::new(MockRouter::new("mock"));
        let out1 = pipe1.route(&board1).expect("tier1 pipe");
        let n1 = out1
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("pour-pipeline:"))
            .unwrap();
        assert!(!n1.contains("tier1_tracks=0 "), "note={n1}");
        assert!(!n1.contains("tier1_vias=0 "), "note={n1}");
        assert!(n1.contains("tier2_runs=0 "), "note={n1}");
        assert!(n1.contains("tier3_iters=0 "), "note={n1}");
        assert!(
            n1.contains("fill_calls=1 fanout_fill_calls=0"),
            "same-net GND-only Tier 1 uses re_extract_only (only stage2 fill), note={n1}"
        );

        let post1 = PostPourRouter::new(MockRouter::new("mock"));
        let pout1 = post1.route(&board1).expect("tier1 post");
        let pn1 = pout1
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("post-pour:"))
            .unwrap();
        assert!(!pn1.contains("tier1_tracks=0 "), "note={pn1}");
        assert!(!pn1.contains("tier1_vias=0 "), "note={pn1}");
        assert!(
            pn1.contains("fill_calls=1"),
            "same-net GND-only Tier 1 uses re_extract_only in post-pour, note={pn1}"
        );
        assert_eq!(
            pout1
                .stats
                .phases
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            vec![
                "pour.stage1_route",
                "inner.mock.route",
                "pour.stage2_initial_fill",
                "pour.stage3_stitch_and_recovery",
            ]
        );

        // Case B: Tier 2 and Tier 3 recovery:
        // Two GND SMD pads on TOP, BOTTOM zone only covers G1; a foreign SIG track blocks G2
        // so Tier 1 fails, Tier 2 runs (mock returns no improvement), and Tier 3 runs 1 iter.
        let mut b2 = Board::builder("tier2_3_rec", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd2 = b2.add_net("GND");
        let sig2 = b2.add_net("SIG");
        b2.add_smd_circle_pad(
            "G1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd2),
        );
        b2.add_smd_circle_pad(
            "G2",
            Point::mm(16.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd2),
        );
        b2.add_smd_circle_pad(
            "S1",
            Point::mm(16.0, 4.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig2),
        );
        b2.add_smd_circle_pad(
            "S2",
            Point::mm(16.0, 16.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig2),
        );
        b2.add_zone(
            gnd2,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(1.5, 6.0, 8.0, 14.0)),
            Nm::from_um(250),
        );
        let board2 = b2.build();

        struct BlockerMock {
            sig: NetId,
        }
        impl Router for BlockerMock {
            fn name(&self) -> &str {
                "blocker"
            }
            fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
                Ok(RouteOutput::default())
            }
        }
        impl SeededRouter for BlockerMock {
            fn route_seeded(
                &self,
                _board: &Board,
                seed: &RouteSeed,
            ) -> Result<RouteOutput, RouteError> {
                let mut out = RouteOutput::default();
                out.solution.tracks = seed.locked_tracks.clone();
                out.solution.vias = seed.locked_vias.clone();
                if !seed.skip_nets.contains(&self.sig) {
                    out.solution.tracks.push(Track {
                        net: self.sig,
                        layer: LayerId::TOP,
                        start: Point::mm(14.5, 4.0),
                        end: Point::mm(14.5, 16.0),
                        width: Nm::from_um(250),
                    });
                }
                Ok(out)
            }
        }

        let cfg2 = PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        };
        let pipe2 = PourPipeline::with_config(BlockerMock { sig: sig2 }, cfg2);
        let out2 = pipe2.route(&board2).expect("tier2+3 pipe");
        let n2 = out2
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("pour-pipeline:"))
            .unwrap();
        assert!(n2.contains("tier2_runs=1 "), "note={n2}");
        assert!(n2.contains("tier3_iters=1 "), "note={n2}");
        assert!(
            n2.contains("fill_calls=2 fanout_fill_calls=0"),
            "expected stage2 + tier3 fills (same-net tier2 uses re_extract_only), note={n2}"
        );
    }

    #[test]
    fn classify_poured_nets_orders_wider_trace_first_on_equal_priority() {
        let mut b = Board::builder("prio_wide", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let high_narrow = b.add_net("HIGH_NARROW");
        let eq_narrow = b.add_net("EQ_NARROW");
        let eq_wide = b.add_net("EQ_WIDE");
        let low_wide = b.add_net("LOW_WIDE");

        let rect = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0));
        for (net, prio) in [
            (high_narrow, 5),
            (eq_narrow, 1),
            (eq_wide, 1),
            (low_wide, 0),
        ] {
            let mut z =
                pcb_core::ZoneOutline::new(net, LayerId::BOTTOM, rect.clone(), Nm::from_um(250));
            z.priority = prio;
            b.add_zone_outline(z);
        }

        let mut board = b.build();
        board
            .nets
            .iter_mut()
            .find(|n| n.id == high_narrow)
            .unwrap()
            .trace_width = Some(Nm::from_mm(0.2));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == eq_narrow)
            .unwrap()
            .trace_width = Some(Nm::from_mm(0.2));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == eq_wide)
            .unwrap()
            .trace_width = Some(Nm::from_mm(0.8));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == low_wide)
            .unwrap()
            .trace_width = Some(Nm::from_mm(1.0));

        let (ordered, _) = classify_poured_nets(&board);
        assert_eq!(
            ordered,
            vec![high_narrow, eq_wide, eq_narrow, low_wide],
            "higher priority must win first; equal priority must order wider trace_width first"
        );
    }

    #[test]
    fn emitted_locked_copper_and_non_locked_net_diffs_handle_multisets_and_ripped_nets() {
        use std::ops::ControlFlow;

        let t_a = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::mm(0.0, 0.0),
            end: Point::mm(2.0, 0.0),
            width: Nm::from_um(200),
        };
        let t_b = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::mm(2.0, 0.0),
            end: Point::mm(4.0, 0.0),
            width: Nm::from_um(200),
        };
        let v_a = Via {
            net: NetId(1),
            position: Point::mm(2.0, 0.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let v_b = Via {
            net: NetId(2),
            position: Point::mm(5.0, 0.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };

        let mut locked = EmittedLockedCopper::default();
        // Record 2 copies of t_a and 2 copies of v_a.
        locked.record(&[t_a.clone(), t_a.clone()], &[v_a.clone(), v_a.clone()]);

        // Put non-locked `t_b` / `v_b` first so collapsing keys to `Default::default()` would
        // erroneously subtract `t_b` / `v_b` instead of `t_a` / `v_a`.
        let after = locked.non_locked_by_net(
            &[t_b.clone(), t_a.clone(), t_a.clone(), t_a.clone()],
            &[v_b.clone(), v_a.clone(), v_a.clone(), v_a.clone()],
        );
        assert_eq!(
            after.get(&NetId(1)),
            Some(&(vec![t_b, t_a.clone()], vec![v_a]))
        );
        assert_eq!(after.get(&NetId(2)), Some(&(Vec::new(), vec![v_b.clone()])));

        // Emit diffs: NetId(1) changed (tracks+vias), NetId(2) changed (via-only -> non-empty),
        // NetId(3) ripped up (was non-empty, now empty).
        let mut before: FxHashMap<NetId, (Vec<Track>, Vec<Via>)> = FxHashMap::default();
        before.insert(NetId(3), (vec![t_a], Vec::new()));

        struct Collector(Vec<RouteEvent>);
        impl RouteObserver for Collector {
            fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
                self.0.push(event);
                ControlFlow::Continue(())
            }
        }
        let mut col = Collector(Vec::new());
        let mut obs: Option<&mut (dyn RouteObserver + '_)> = Some(&mut col);
        emit_non_locked_net_diffs(&mut obs, &before, &after).unwrap();

        assert_eq!(col.0.len(), 3);
        assert!(
            matches!(&col.0[0], RouteEvent::NetRouted { net: NetId(1), tracks, vias } if tracks.len() == 2 && vias.len() == 1)
        );
        assert!(
            matches!(&col.0[1], RouteEvent::NetRouted { net: NetId(2), tracks, vias } if tracks.is_empty() && vias == &vec![v_b])
        );
        assert_eq!(col.0[2], RouteEvent::NetRippedUp { net: NetId(3) });
    }

    #[test]
    fn route_observed_emits_locked_copper_only_when_fanout_has_copper() {
        use pcb_core::LayerRole;
        use std::ops::ControlFlow;

        struct Collector(Vec<RouteEvent>);
        impl RouteObserver for Collector {
            fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
                self.0.push(event);
                ControlFlow::Continue(())
            }
        }

        // Case 1: 2-layer board with no inner Power plane -> fanout has 0 tracks and 0 vias
        // -> no LockedCopperAdded emitted during PlaneFanout.
        let mut b_no_fanout =
            Board::builder("no_fanout", Rect::from_mm(0.0, 0.0, 14.0, 14.0)).layers(2);
        let gnd = b_no_fanout.add_net("GND");
        b_no_fanout.add_tht_pad(
            "P1",
            Point::mm(4.0, 7.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b_no_fanout.add_tht_pad(
            "P2",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b_no_fanout.add_zone(
            gnd,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 13.0, 13.0)),
            Nm::from_um(250),
        );
        let board1 = b_no_fanout.build();
        let pipe = PourPipeline::new(MockRouter::new("mock"));
        let mut col1 = Collector(Vec::new());
        pipe.route_observed(&board1, Some(&mut col1)).unwrap();
        // First event is PhaseStarted(PlaneFanout), second should NOT be LockedCopperAdded.
        assert_eq!(
            col1.0[0],
            RouteEvent::PhaseStarted {
                phase: RoutePhase::PlaneFanout
            }
        );
        assert!(!matches!(col1.0[1], RouteEvent::LockedCopperAdded { .. }));

        // Case 2: 4-layer board with inner Power plane and via-in-pad SMD pad -> fanout emits
        // a via with 0 tracks (`fanout.tracks.is_empty() && !fanout.vias.is_empty()`).
        let mut b_vip = Board::builder("vip_fanout", Rect::from_mm(0.0, 0.0, 14.0, 14.0)).layers(4);
        let gnd2 = b_vip.add_net("GND");
        b_vip.add_smd_circle_pad(
            "S1",
            Point::mm(4.0, 7.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd2),
        );
        b_vip.add_tht_pad(
            "T1",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd2),
        );
        b_vip.add_zone(
            gnd2,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 13.0, 13.0)),
            Nm::from_um(250),
        );
        let mut board2 = b_vip.build();
        board2.layers[1].role = LayerRole::Power;
        board2.rules.allow_via_in_pad = true;
        let mut col2 = Collector(Vec::new());
        pipe.route_observed(&board2, Some(&mut col2)).unwrap();
        assert!(
            matches!(
                &col2.0[1],
                RouteEvent::LockedCopperAdded { tracks, vias } if tracks.is_empty() && !vias.is_empty()
            ),
            "expected via-only fanout LockedCopperAdded, got {:?}",
            col2.0.get(1)
        );

        // Case 3: MockRouter (which does not check cancellation itself) + pre-cancelled observer
        // verifies PourPipeline's own `check_cancelled` aborts before Stage 0/1.
        struct PreCancelled;
        impl RouteObserver for PreCancelled {
            fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
                panic!("on_event must not be called when wants_events() is false");
            }
            fn wants_events(&self) -> bool {
                false
            }
            fn is_cancelled(&self) -> bool {
                true
            }
        }
        let mut pre = PreCancelled;
        assert_eq!(
            pipe.route_observed(&board1, Some(&mut pre)),
            Err(RouteError::Cancelled)
        );

        // Case 4: Silent observer (`wants_events() == false`, `is_cancelled() == false`) completes
        // without receiving any events.
        struct SilentObserver;
        impl RouteObserver for SilentObserver {
            fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
                panic!("on_event must not be called when wants_events() is false");
            }
            fn wants_events(&self) -> bool {
                false
            }
        }
        let mut silent = SilentObserver;
        pipe.route_observed(&board2, Some(&mut silent))
            .expect("silent observer route succeeds");
    }

    #[test]
    fn classify_poured_nets_respects_winning_zone_shadowing_and_valid_layers() {
        let full = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));

        // Case 1: Higher-priority foreign zone (GND, prio 1) shadows VCC (prio 0) at VCC's pad
        // on the only layer carrying a VCC zone -> VCC must NOT be deferred!
        let mut b1 = Board::builder("shadowed", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd1 = b1.add_net("GND");
        let vcc1 = b1.add_net("VCC");
        b1.add_tht_pad(
            "G1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(gnd1),
        );
        b1.add_tht_pad(
            "G2",
            Point::mm(16.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(gnd1),
        );
        b1.add_tht_pad(
            "V1",
            Point::mm(6.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(vcc1),
        );
        b1.add_tht_pad(
            "V2",
            Point::mm(14.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(vcc1),
        );
        let mut z_vcc1 = ZoneOutline::new(vcc1, LayerId::BOTTOM, full.clone(), Nm::from_um(250));
        z_vcc1.priority = 0;
        let mut z_gnd1 = ZoneOutline::new(
            gnd1,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 10.0, 19.0)),
            Nm::from_um(250),
        );
        z_gnd1.priority = 1;
        b1.add_zone_outline(z_vcc1);
        b1.add_zone_outline(z_gnd1);
        let board1 = b1.build();
        let (_, deferred1) = classify_poured_nets(&board1);
        assert!(
            !deferred1.contains(&vcc1),
            "VCC pad V1 is shadowed by higher-priority GND zone on B.Cu"
        );

        // Case 2: Equal-priority foreign zone with LOWER zone_index shadows VCC on B.Cu -> NOT deferred.
        let mut b2 =
            Board::builder("eq_prio_shadow", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd2 = b2.add_net("GND");
        let vcc2 = b2.add_net("VCC");
        b2.add_tht_pad(
            "V1",
            Point::mm(6.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(vcc2),
        );
        b2.add_tht_pad(
            "V2",
            Point::mm(14.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(vcc2),
        );
        b2.add_zone_outline(ZoneOutline::new(
            gnd2,
            LayerId::BOTTOM,
            full.clone(),
            Nm::from_um(250),
        ));
        b2.add_zone_outline(ZoneOutline::new(
            vcc2,
            LayerId::BOTTOM,
            full.clone(),
            Nm::from_um(250),
        ));
        let (_, deferred2) = classify_poured_nets(&b2.build());
        assert!(
            !deferred2.contains(&vcc2),
            "lower zone_index equal-priority foreign zone shadows VCC"
        );

        // Case 3: Shadowed on B.Cu, but unshadowed winning zone on F.Cu -> IS deferred!
        let mut board3 = board1;
        board3.zones.push(ZoneOutline::new(
            vcc1,
            LayerId::TOP,
            full.clone(),
            Nm::from_um(250),
        ));
        let (_, deferred3) = classify_poured_nets(&board3);
        assert!(
            deferred3.contains(&vcc1),
            "VCC has an unshadowed winning zone on F.Cu so it must be deferred"
        );

        // Case 4: Zone only on an invalid copper layer (LayerId(99) not in board.layers) -> NOT deferred!
        let mut b4 =
            Board::builder("invalid_layer_zone", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let vcc4 = b4.add_net("VCC");
        b4.add_tht_pad(
            "V1",
            Point::mm(6.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(vcc4),
        );
        b4.add_tht_pad(
            "V2",
            Point::mm(14.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(vcc4),
        );
        b4.add_zone_outline(ZoneOutline::new(vcc4, LayerId(99), full, Nm::from_um(250)));
        let (_, deferred4) = classify_poured_nets(&b4.build());
        assert!(
            !deferred4.contains(&vcc4),
            "invalid copper layer zone must not defer a poured net"
        );
    }

    #[test]
    fn tier1_emits_non_locked_net_diffs_and_tier3_rips_up_tier1_via_without_observer_desync() {
        use std::ops::ControlFlow;
        use std::sync::Mutex;

        // 2-layer board:
        // - GND has a B.Cu pour [1..19, 1..19], a THT anchor pad at (3, 10), an SMD pad G1 at
        //   (10, 10) that Tier 1 rescues with a dog-bone stub + via, and an SMD pad G2 at (16, 10)
        //   surrounded by a SIG blocking track so Tier 1 cannot rescue G2 (forcing Tier 3!).
        // - Tier 3's mock router verifies G1's Tier 1 dog-bone track AND Tier 1 dog-bone via are
        //   in `seed.existing_tracks`/`seed.existing_vias` (NOT locked!), rips them up, and routes
        //   a single clean F.Cu track connecting all 3 GND pads while shifting SIG out of the way.
        let mut b =
            Board::builder("t1_t3_observer_sync", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_tht_pad(
            "G0",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "G1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(0.6),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "G2",
            Point::mm(16.0, 10.0),
            Nm::from_mm(0.6),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "S1",
            Point::mm(14.5, 6.0),
            Nm::from_mm(0.6),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "S2",
            Point::mm(14.5, 14.0),
            Nm::from_mm(0.6),
            LayerId::TOP,
            Some(sig),
        );
        // Via-keepout around G2 so Tier 1 cannot drop a dog-bone via near G2.
        b.add_keepout_with_restrictions(
            "NO_VIA_G2",
            Rect::from_mm(14.0, 8.0, 18.5, 12.0),
            pcb_core::LayerSet::All,
            pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        b.add_zone(
            gnd,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
            Nm::from_um(250),
        );
        let board = b.build();

        struct Tier3RipupMock {
            gnd: NetId,
            sig: NetId,
            saw_tier1_via_unlocked: Mutex<bool>,
        }
        impl Router for Tier3RipupMock {
            fn name(&self) -> &str {
                "tier3-ripup-mock"
            }
            fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
                unreachable!()
            }
        }
        impl SeededRouter for Tier3RipupMock {
            fn route_seeded(
                &self,
                board: &Board,
                seed: &RouteSeed,
            ) -> Result<RouteOutput, RouteError> {
                self.route_seeded_observed(board, seed, None)
            }

            fn route_seeded_observed(
                &self,
                _board: &Board,
                seed: &RouteSeed,
                mut observer: Option<&mut (dyn RouteObserver + '_)>,
            ) -> Result<RouteOutput, RouteError> {
                let mut out = RouteOutput::default();
                out.solution.tracks = seed.locked_tracks.clone();
                out.solution.vias = seed.locked_vias.clone();
                if !seed.allow_ripup {
                    // Stage 1: route SIG; Tier 2: no-op.
                    if !seed.skip_nets.contains(&self.sig) {
                        let sig_track = Track {
                            net: self.sig,
                            layer: LayerId::TOP,
                            start: Point::mm(14.5, 6.0),
                            end: Point::mm(14.5, 14.0),
                            width: Nm::from_um(250),
                        };
                        out.solution.tracks.push(sig_track.clone());
                        if wants_events(&observer) {
                            emit_event(
                                &mut observer,
                                RouteEvent::NetRouted {
                                    net: self.sig,
                                    tracks: vec![sig_track],
                                    vias: Vec::new(),
                                },
                            )?;
                        }
                    }
                    return Ok(out);
                }
                // Stage 3 Tier 3: Tier 1 dog-bone track and via of GND MUST be in existing_* (unlocked!).
                assert!(
                    seed.existing_tracks.iter().any(|t| t.net == self.gnd),
                    "Tier 1 dog-bone track must be rip-upable in Tier 3"
                );
                assert!(
                    seed.existing_vias.iter().any(|v| v.net == self.gnd),
                    "Tier 1 dog-bone via must be rip-upable in Tier 3"
                );
                assert!(
                    !seed.locked_vias.iter().any(|v| v.net == self.gnd),
                    "Tier 1 dog-bone via must NOT be locked in Tier 3"
                );
                *self.saw_tier1_via_unlocked.lock().unwrap() = true;

                // Rip up Tier 1 track+via (omit them!) and replace with a clean single-layer route.
                out.solution.tracks.push(Track {
                    net: self.gnd,
                    layer: LayerId::TOP,
                    start: Point::mm(3.0, 10.0),
                    end: Point::mm(16.0, 10.0),
                    width: Nm::from_um(250),
                });
                out.solution.tracks.push(Track {
                    net: self.sig,
                    layer: LayerId::TOP,
                    start: Point::mm(14.5, 6.0),
                    end: Point::mm(14.5, 14.0),
                    width: Nm::from_um(250),
                });
                Ok(out)
            }
        }

        struct EventLog(Vec<RouteEvent>);
        impl RouteObserver for EventLog {
            fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
                self.0.push(event);
                ControlFlow::Continue(())
            }
        }

        let mock = Tier3RipupMock {
            gnd,
            sig,
            saw_tier1_via_unlocked: Mutex::new(false),
        };
        let pipe = PourPipeline::with_config(
            mock,
            PourPipelineConfig {
                max_recovery_iterations: 1,
                ..PourPipelineConfig::default()
            },
        );
        let mut log = EventLog(Vec::new());
        let out = pipe
            .route_observed(&board, Some(&mut log))
            .expect("pipeline succeeds");

        assert!(*pipe.inner().saw_tier1_via_unlocked.lock().unwrap());

        // Tier 1 must NEVER emit RouteEvent::LockedCopperAdded!
        assert!(
            !log.0
                .iter()
                .any(|ev| matches!(ev, RouteEvent::LockedCopperAdded { .. })),
            "Tier 1 dog-bone copper must not emit LockedCopperAdded; events={:?}",
            log.0
        );

        // Reconstruct final observer state from emitted events and verify exact copper multiset
        // parity with `out.solution` (zero ghost Tier 1 tracks or vias!).
        let mut obs_by_net: FxHashMap<NetId, (Vec<Track>, Vec<Via>)> = FxHashMap::default();
        let mut obs_locked_tracks: Vec<Track> = Vec::new();
        let mut obs_locked_vias: Vec<Via> = Vec::new();
        let mut saw_t1_net_routed_with_via = false;
        for ev in &log.0 {
            match ev {
                RouteEvent::NetRouted { net, tracks, vias } => {
                    if *net == gnd && !vias.is_empty() {
                        saw_t1_net_routed_with_via = true;
                    }
                    obs_by_net.insert(*net, (tracks.clone(), vias.clone()));
                }
                RouteEvent::NetRippedUp { net } => {
                    obs_by_net.remove(net);
                }
                RouteEvent::LockedCopperAdded { tracks, vias } => {
                    obs_locked_tracks.extend(tracks.iter().cloned());
                    obs_locked_vias.extend(vias.iter().cloned());
                }
                _ => {}
            }
        }
        assert!(
            saw_t1_net_routed_with_via,
            "Tier 1 must emit NetRouted containing its dog-bone stub + via"
        );

        let mut obs_tracks: Vec<TrackMultiKey> = obs_by_net
            .values()
            .flat_map(|(ts, _)| ts.iter())
            .chain(obs_locked_tracks.iter())
            .map(track_multi_key)
            .collect();
        let mut obs_vias: Vec<ViaMultiKey> = obs_by_net
            .values()
            .flat_map(|(_, vs)| vs.iter())
            .chain(obs_locked_vias.iter())
            .map(via_multi_key)
            .collect();
        let mut sol_tracks: Vec<TrackMultiKey> =
            out.solution.tracks.iter().map(track_multi_key).collect();
        let mut sol_vias: Vec<ViaMultiKey> = out.solution.vias.iter().map(via_multi_key).collect();
        obs_tracks.sort_unstable();
        obs_vias.sort_unstable();
        sol_tracks.sort_unstable();
        sol_vias.sort_unstable();

        assert_eq!(
            obs_tracks, sol_tracks,
            "observer tracks must match solution"
        );
        assert_eq!(obs_vias, sol_vias, "observer vias must match solution");
        assert!(
            sol_vias.is_empty(),
            "ripped-up Tier 1 via must be gone from both solution and observer"
        );
    }
}
