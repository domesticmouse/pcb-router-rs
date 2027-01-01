//! Composable [`PourPipeline`] and [`PostPourRouter`] wrappers implementing [`Router`]
//! (ADR-0008, ADR-0012).

mod emi_gate;
mod post_pour;
#[cfg(test)]
mod tests;

use std::cmp::Reverse;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use pcb_core::connectivity::{CONTACT_EPS_NM, pad_connectivity_bbox, pad_touches_track};
use pcb_core::distance::{
    pad_to_polygon_distance_nm, point_to_polygon_distance_nm,
    segment_to_indexed_filled_polygon_closest_within_nm,
};
use pcb_core::observe::{
    TrackMultiKey, ViaMultiKey, check_cancelled, emit_event, track_multi_key, via_multi_key,
    wants_events,
};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::time::ElapsedTimer;
use pcb_core::{
    Board, DebugLayer, DebugOverlay, DebugPrimitive, LayerId, LayerRole, NetId, Nm, PadConnection,
    PadShape, PhaseTiming, Point, RouteError, RouteEvent, RouteObserver, RouteOutput, RoutePhase,
    RouteSeed, RouteStats, Router, SeededRouter, Segment, Track, Via, ZoneOutline,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::PourResult;
use crate::config::PourPipelineConfig;
use crate::emi::{EmiStitchOutcome, run_emi_stitching_tagged};
use crate::fanout::run_plane_fanout;
use crate::filler::PourContext;
use crate::geom::default_thermal_spoke_angle_rad;
use crate::legality::DynamicCopperIndex;
use crate::recovery::{
    RecoveryContext, RecoveryState, RecoveryStats, count_thermal_relief_issues,
    missing_pad_connections, recover_starved_thermals, recover_tier1_dogbone,
    recover_tier2_pour_aware, recover_tier3_bounded_ripup,
};
use crate::stitch::stitch_net_pours;

pub(crate) use emi_gate::pour_err_to_route_err;
use emi_gate::{EmittedLockedCopper, emit_non_locked_net_diffs, gate_and_commit_emi_vias};
pub use post_pour::PostPourRouter;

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
                            .find(|z| z.outline.contains_point(pad.copper_center()))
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
            let mut missing = {
                let rcx = RecoveryContext::new(board, &ctx, &self.config, observer.as_deref());
                recover_tier1_dogbone(
                    &rcx,
                    net_id,
                    &state.result,
                    &mut tracks,
                    &mut vias,
                    &mut rec_stats,
                )
            };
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
                {
                    let rcx = RecoveryContext::new(board, &ctx, &self.config, observer.as_deref());
                    let mut rstate = RecoveryState {
                        state: &mut state,
                        tracks: &mut tracks,
                        vias: &mut vias,
                        stats: &mut rec_stats,
                    };
                    recover_tier2_pour_aware(
                        &self.inner,
                        &rcx,
                        &mut rstate,
                        net_id,
                        &higher_priority_nets,
                    )?;
                }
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
                {
                    let rcx = RecoveryContext::new(board, &ctx, &self.config, observer.as_deref());
                    let mut rstate = RecoveryState {
                        state: &mut state,
                        tracks: &mut tracks,
                        vias: &mut vias,
                        stats: &mut rec_stats,
                    };
                    recover_tier3_bounded_ripup(
                        &self.inner,
                        &rcx,
                        &mut rstate,
                        net_id,
                        &locked_fanout_tracks,
                        &locked_immutable_vias,
                        &higher_priority_nets,
                    )?;
                }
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

            if count_thermal_relief_issues(&state.result, net_id) != 0 {
                check_cancelled(&observer)?;
                rec_stats.modified = false;
                let before_st = if wants_events(&observer) {
                    Some(emitted_locked.non_locked_by_net(&tracks, &vias))
                } else {
                    None
                };
                {
                    let rcx = RecoveryContext::new(board, &ctx, &self.config, observer.as_deref());
                    let mut rstate = RecoveryState {
                        state: &mut state,
                        tracks: &mut tracks,
                        vias: &mut vias,
                        stats: &mut rec_stats,
                    };
                    recover_starved_thermals(
                        &self.inner,
                        &rcx,
                        &mut rstate,
                        net_id,
                        &locked_fanout_tracks,
                        &locked_immutable_vias,
                        &higher_priority_nets,
                    )?;
                }
                if rec_stats.modified
                    && let Some(before) = before_st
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

        // Stage 3b: EMI and return-path Stitching Via policies (ADR-0010), gated by
        // per-net connectivity non-regression across all poured nets.
        // Completely skipped when `config.emi` has all sub-policies disabled.
        let mut emi_out = EmiStitchOutcome::default();
        let stage3b_ms = if self.config.emi.is_enabled() {
            check_cancelled(&observer)?;
            let stage3b_start = ElapsedTimer::start();
            let placed_tagged = run_emi_stitching_tagged(
                board,
                &state.result,
                &tracks,
                &vias,
                &self.config.emi,
                &ctx.legality,
                &ctx.via_substrate,
            )
            .map_err(pour_err_to_route_err)?;
            emi_out = gate_and_commit_emi_vias(
                board,
                &ctx,
                &ordered_poured,
                &tracks,
                &mut vias,
                &mut state,
                placed_tagged,
                &mut fill_calls,
                Some(&mut emitted_locked),
                &mut observer,
            )?;
            Some(stage3b_start.elapsed_ms())
        } else {
            None
        };

        // Stage 4 (post-pour): Emit legal same-net tie stubs for any partially-connected
        // starved thermal pads (`0 < resolved_spokes < required_spokes`) reported by `pcb-pour`.
        if !state.result.starved_thermals.is_empty() {
            let before_stubs = if wants_events(&observer) {
                Some(emitted_locked.non_locked_by_net(&tracks, &vias))
            } else {
                None
            };
            let added_stubs = recover_starved_thermal_tie_stubs(
                board,
                &ctx,
                &self.config,
                &state.result,
                &mut tracks,
                &vias,
            );
            if added_stubs > 0
                && let Some(before) = before_stubs
            {
                emit_event(
                    &mut observer,
                    RouteEvent::PhaseStarted {
                        phase: RoutePhase::StrandedRecovery,
                    },
                )?;
                let after = emitted_locked.non_locked_by_net(&tracks, &vias);
                emit_non_locked_net_diffs(&mut observer, &before, &after)?;
            }
        }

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
            "pour-pipeline: fanout_vias={} fanout_stubs={} fanout_shared={} fanout_unfanned={} deferred={} stitch_vias={} rescued_islands={} emi_return={} emi_fence={} emi_grid={} emi_sparse={} tier1_tracks={} tier1_vias={} tier2_runs={} tier3_iters={} zones={} dead_copper={} fill_calls={} fanout_fill_calls={}",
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
            emi_out.sparse_floor_vias,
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

/// Emit a single legal same-net tie-stub track from `pad.position` into the surrounding
/// same-net pour along an unobstructed spoke direction for each partially-connected starved
/// **Thermal Relief** pad (`0 < resolved_spokes < required_spokes`).
///
/// Preserves the thermal relief air gap (no silent solid fallback) while satisfying both
/// `pcb-drc` and `kicad-cli 10.0.1` when upstream signal tracks blocked 3 of 4 spoke corridors.
fn recover_starved_thermal_tie_stubs(
    board: &Board,
    ctx: &PourContext,
    config: &PourPipelineConfig,
    pour: &PourResult,
    tracks: &mut Vec<Track>,
    vias: &[Via],
) -> usize {
    let candidates: Vec<_> = pour
        .starved_thermals
        .iter()
        .filter(|st| st.resolved_spokes > 0 && st.resolved_spokes < st.required_spokes)
        .collect();
    if candidates.is_empty() {
        return 0;
    }

    let mut dynamic = DynamicCopperIndex::new(board, tracks, vias);
    let mut seen: FxHashSet<(pcb_core::PadId, LayerId)> = FxHashSet::default();
    let mut added = 0usize;

    for st in candidates {
        if !seen.insert((st.pad, st.layer)) {
            continue;
        }
        // Never emit tracks on Power layers unless explicitly permitted.
        let is_power_layer = board
            .layers
            .iter()
            .any(|l| l.id == st.layer && l.role == LayerRole::Power);
        if is_power_layer && !config.allow_power_layer_tracks {
            continue;
        }

        let Some(pad) = board.pads.iter().find(|p| p.id == st.pad) else {
            continue;
        };

        // Skip if a same-net track already contacts this pad on `st.layer`.
        let pad_bb = pad_connectivity_bbox(pad, Nm(CONTACT_EPS_NM.ceil() as i64));
        let mut has_direct = false;
        let _ = dynamic.query_tracks_on_layer_while(st.layer, pad_bb, |ti| {
            let tr = &tracks[ti as usize];
            if tr.net == st.net && pad_touches_track(pad, tr) {
                has_direct = true;
                return std::ops::ControlFlow::Break(());
            }
            std::ops::ControlFlow::Continue(())
        });
        if has_direct {
            continue;
        }

        // Resolve the highest-priority same-net ZoneOutline overlapping `pad` on `st.layer`.
        let drill_r = pad.drill.map_or(0.0, |d| d.bounding_radius_nm());
        let zo = board
            .zones
            .iter()
            .enumerate()
            .filter(|(_, z)| {
                z.net == st.net
                    && z.layer == st.layer
                    && (pad_to_polygon_distance_nm(pad, &z.outline) <= 1.0
                        || (pad.drill.is_some()
                            && point_to_polygon_distance_nm(pad.position, &z.outline)
                                <= drill_r + 1.0))
            })
            .min_by_key(|(zi, z)| (Reverse(z.priority), *zi))
            .map(|(_, z)| z);

        let thermal_gap = zo.map_or(ZoneOutline::DEFAULT_THERMAL_GAP, |z| z.thermal_gap);
        let min_thickness = zo.map_or(ZoneOutline::DEFAULT_MIN_THICKNESS, |z| z.min_thickness);

        let (pad_hx, pad_hy) = match &pad.shape {
            PadShape::Circle { diameter } => {
                let r = diameter.half_f64();
                (r, r)
            }
            PadShape::Rect { width, height }
            | PadShape::Oval { width, height }
            | PadShape::RoundRect { width, height, .. } => (width.half_f64(), height.half_f64()),
            PadShape::Polygons(_) => {
                let bb = pad.shape.bbox(Point::ORIGIN);
                (
                    bb.max.x.0.abs().max(bb.min.x.0.abs()) as f64,
                    bb.max.y.0.abs().max(bb.min.y.0.abs()) as f64,
                )
            }
        };
        let pad_hx = pad_hx.max(drill_r);
        let pad_hy = pad_hy.max(drill_r);
        let overlap = ((min_thickness.0 / 2).max(50_000)) as f64;

        let target_w = board.effective_trace_width(st.net);
        let floor_w = board.effective_min_trace_width(st.net);
        let primary_w = target_w.max(floor_w);
        let mut widths = vec![primary_w];
        if floor_w != primary_w {
            widths.push(floor_w);
        }

        // Pre-index foreign pour polygons on `st.layer` so the tie stub never violates a foreign zone.
        let foreign_polys: Vec<(NetId, Option<Nm>, IndexedFilledPolygon<'_>)> = pour
            .zones
            .iter()
            .filter(|z| z.layer == st.layer && z.net != st.net)
            .flat_map(|z| {
                z.polygons
                    .iter()
                    .filter(|p| p.is_valid())
                    .map(move |p| (z.net, z.clearance, IndexedFilledPolygon::new(p)))
            })
            .collect();

        // Try the 4 primary spoke angles first, then 4 intermediate 45° angles as fallback.
        let base_angle = default_thermal_spoke_angle_rad(&pad.shape);
        let pad_rot = pad.rotation_rad();
        let angle_offsets = [
            0.0,
            FRAC_PI_2,
            std::f64::consts::PI,
            3.0 * FRAC_PI_2,
            FRAC_PI_4,
            3.0 * FRAC_PI_4,
            5.0 * FRAC_PI_4,
            7.0 * FRAC_PI_4,
        ];

        'search: for w in widths {
            let half_w = w.half_f64();
            for &off in &angle_offsets {
                let local_ang = base_angle + off;
                let world_ang = pad_rot + local_ang;
                let (sl, cl) = local_ang.sin_cos();
                let pad_r_dir = match &pad.shape {
                    PadShape::Circle { .. } => pad_hx,
                    PadShape::Rect { .. } | PadShape::Oval { .. } | PadShape::RoundRect { .. } => {
                        (pad_hx / cl.abs()).min(pad_hy / sl.abs())
                    }
                    PadShape::Polygons(polys) => {
                        let mut proj = drill_r;
                        for poly in polys {
                            for v in &poly.vertices {
                                proj = proj.max((v.x.0 as f64) * cl + (v.y.0 as f64) * sl);
                            }
                        }
                        proj
                    }
                };
                let pad_center = pad.copper_center();
                let reach = pad_r_dir + thermal_gap.0.max(0) as f64 + overlap;
                let (sw, cw) = world_ang.sin_cos();
                let end = Point::nm(
                    pad_center.x.0 + (reach * cw).round() as i64,
                    pad_center.y.0 + (reach * sw).round() as i64,
                );

                // Endpoint must lie inside the same-net poured zone copper.
                let ends_in_same_pour = pour
                    .zones
                    .iter()
                    .filter(|z| z.layer == st.layer && z.net == st.net)
                    .any(|z| z.polygons.iter().any(|p| p.contains_point(end)));
                if !ends_in_same_pour {
                    continue;
                }

                if !ctx.legality.is_track_legal_indexed(
                    board,
                    crate::legality::TrackProbe {
                        net: st.net,
                        layer: st.layer,
                        start: pad_center,
                        end,
                        width: w,
                    },
                    crate::legality::IndexedCopperView {
                        tracks,
                        vias,
                        dynamic: &dynamic,
                    },
                ) {
                    continue;
                }

                // Verify clearance against any foreign poured zones on `st.layer`.
                let seg = Segment::new(pad_center, end);
                let foreign_conflict = foreign_polys.iter().any(|(f_net, f_clr, f_poly)| {
                    let req = ctx
                        .legality
                        .net_clearances()
                        .effective_clearance(Some(st.net), Some(*f_net))
                        .max(f_clr.unwrap_or(Nm::ZERO))
                        .0 as f64;
                    segment_to_indexed_filled_polygon_closest_within_nm(
                        seg,
                        f_poly,
                        (half_w + req).max(0.0),
                    )
                    .is_some_and(|cp| cp.distance_nm - half_w + 1.0 < req)
                });
                if foreign_conflict {
                    continue;
                }

                let track = Track {
                    net: st.net,
                    layer: st.layer,
                    start: pad_center,
                    end,
                    width: w,
                };
                let idx = tracks.len();
                tracks.push(track);
                dynamic.push_track(idx, &tracks[idx]);
                added += 1;
                break 'search;
            }
        }
    }

    added
}
