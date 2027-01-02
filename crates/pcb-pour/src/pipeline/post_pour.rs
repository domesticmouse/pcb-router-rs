//! Post-routing copper pour, stitching, Tier 1 dog-bone recovery, and optional Stage 3b EMI
//! wrapper ([`PostPourRouter`]) for any plain [`Router`].

use pcb_core::time::ElapsedTimer;
use pcb_core::{Board, PhaseTiming, RouteError, RouteObserver, RouteOutput, RouteStats, Router};

use super::emi_gate::{gate_and_commit_emi_vias, pour_err_to_route_err};
use super::{build_merged_overlay, classify_poured_nets};
use crate::config::PourPipelineConfig;
use crate::emi::{EmiStitchOutcome, run_emi_stitching_tagged};
use crate::filler::PourContext;
use crate::recovery::{RecoveryContext, RecoveryStats, recover_tier1_dogbone};
use crate::stitch::stitch_net_pours;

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
            let rcx = RecoveryContext::new(board, &ctx, &self.config, None);
            let _ = recover_tier1_dogbone(
                &rcx,
                net_id,
                &state.result,
                &mut tracks,
                &mut vias,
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
            let mut no_observer: Option<&mut (dyn RouteObserver + '_)> = None;
            emi_out = gate_and_commit_emi_vias(
                board,
                &ctx,
                &ordered_poured,
                &tracks,
                &mut vias,
                &mut state,
                placed_tagged,
                &mut fill_calls,
                None,
                &mut no_observer,
            )?;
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
            "post-pour: stitch_vias={} rescued_islands={} emi_return={} emi_fence={} emi_grid={} emi_sparse={} tier1_tracks={} tier1_vias={} zones={} dead_copper={} fill_calls={}",
            total_stitch_vias,
            total_rescued_islands,
            emi_out.return_path_vias,
            emi_out.fence_vias,
            emi_out.grid_vias,
            emi_out.sparse_floor_vias,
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
