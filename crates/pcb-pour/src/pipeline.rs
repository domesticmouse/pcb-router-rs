//! Composable [`PourPipeline`] and [`PostPourRouter`] wrappers implementing [`Router`]
//! (ADR-0008, ADR-0012).

use std::cmp::Reverse;
use std::collections::{HashMap, HashSet};
use std::time::Instant;

use pcb_core::{
    Board, DebugLayer, DebugOverlay, DebugPrimitive, LayerId, NetId, Nm, PadConnection, Point,
    RouteError, RouteOutput, RouteSeed, RouteStats, Router, SeededRouter, Via,
};

use crate::config::PourPipelineConfig;
use crate::emi::{EmiStitchOutcome, run_emi_stitching};
use crate::fanout::run_plane_fanout;
use crate::filler::fill_zones;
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

fn pour_err_to_route_err(err: PourError) -> RouteError {
    RouteError::RoutingFailed(format!("pour failed: {err}"))
}

/// Identify all poured nets sorted by `(Reverse(max_priority), net_id)` and the subset of
/// poured nets whose connectable pads all lie inside or project onto a same-net **Zone Outline**
/// (ADR-0008).
fn classify_poured_nets(board: &Board) -> (Vec<NetId>, Vec<NetId>) {
    let mut max_priority_by_net: HashMap<NetId, u32> = HashMap::new();
    for z in &board.zones {
        max_priority_by_net
            .entry(z.net)
            .and_modify(|p| *p = (*p).max(z.priority))
            .or_insert(z.priority);
    }

    let mut ordered_poured: Vec<(u32, NetId)> = max_priority_by_net
        .into_iter()
        .map(|(net, prio)| (prio, net))
        .collect();
    ordered_poured.sort_by_key(|&(prio, net)| (Reverse(prio), net));

    let ordered_nets: Vec<NetId> = ordered_poured.iter().map(|&(_, net)| net).collect();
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
            let covered = board
                .zones
                .iter()
                .any(|z| z.net == net_id && z.outline.contains_point(pad.position));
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

impl<R: SeededRouter> Router for PourPipeline<R> {
    fn name(&self) -> &str {
        self.name_override
            .as_deref()
            .unwrap_or_else(|| self.inner.name())
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        if board.zones.is_empty() {
            return self.inner.route(board);
        }

        let started = Instant::now();
        board.validate()?;

        let (ordered_poured, deferred_nets) = classify_poured_nets(board);

        // Stage 0: Pre-route Plane Fanout and effective inner Power-layer PlaneTrunks (ADR-0009).
        let fanout = run_plane_fanout(board, &self.config).map_err(pour_err_to_route_err)?;
        let nets_with_plane_trunks: HashSet<NetId> =
            fanout.plane_trunks.iter().map(|t| t.net).collect();
        let locked_fanout_tracks: HashSet<(NetId, LayerId, Point, Point)> = fanout
            .tracks
            .iter()
            .map(|tr| (tr.net, tr.layer, tr.start, tr.end))
            .collect();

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
        let inner_out = self.inner.route_seeded(board, &initial_seed)?;

        let mut total_iterations = inner_out.stats.iterations;
        let mut peak_heap_bytes = inner_out.stats.estimated_heap_bytes;
        let mut notes = inner_out.stats.notes;

        let mut tracks = inner_out.solution.tracks;
        let mut vias = inner_out.solution.vias;

        // Stage 2: Initial copper pour fill.
        let mut pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;

        // Stage 3: Process poured nets in descending priority order `(Reverse(max_priority), net_id)`
        // with two-phase stitching, Tier 1–3 recovery, and intermediate re-pours.
        let mut total_stitch_vias = 0usize;
        let mut total_rescued_islands = 0usize;
        let mut total_recovery_tracks = 0usize;
        let mut total_recovery_vias = 0usize;
        let mut total_tier2_runs = 0u32;
        let mut total_tier3_iters = 0u32;
        let mut higher_priority_nets: HashSet<NetId> = HashSet::new();
        let mut pour_dirty = false;

        for (idx, &net_id) in ordered_poured.iter().enumerate() {
            let tracks_before = tracks.len();
            let vias_before = vias.len();

            // Phase A + Phase B stitching.
            let stitch_out =
                stitch_net_pours(board, net_id, &pour, &tracks, &mut vias, &self.config)
                    .map_err(pour_err_to_route_err)?;
            total_stitch_vias += stitch_out.placed_vias;
            total_rescued_islands += stitch_out.rescued_islands;

            if stitch_out.placed_vias > 0 {
                pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
                pour_dirty = false;
            }

            // Tier 1 -> Tier 2 -> Tier 3 recovery if pad-bearing components remain disconnected.
            let mut rec_stats = RecoveryStats::default();
            if missing_pad_connections(board, net_id, &tracks, &vias, &pour) > 0 {
                recover_tier1_dogbone(
                    board,
                    net_id,
                    &pour,
                    &mut tracks,
                    &mut vias,
                    &self.config,
                    &mut rec_stats,
                );
                if rec_stats.modified {
                    pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
                    pour_dirty = false;
                }
            }

            if missing_pad_connections(board, net_id, &tracks, &vias, &pour) > 0 {
                recover_tier2_pour_aware(
                    &self.inner,
                    board,
                    net_id,
                    &mut pour,
                    &mut tracks,
                    &mut vias,
                    &self.config,
                    &mut rec_stats,
                )
                .map_err(pour_err_to_route_err)?;
            }

            if missing_pad_connections(board, net_id, &tracks, &vias, &pour) > 0 {
                recover_tier3_bounded_ripup(
                    &self.inner,
                    board,
                    net_id,
                    &mut pour,
                    &mut tracks,
                    &mut vias,
                    &locked_fanout_tracks,
                    &higher_priority_nets,
                    &self.config,
                    &mut rec_stats,
                )
                .map_err(pour_err_to_route_err)?;
            }

            total_iterations = total_iterations.saturating_add(rec_stats.inner_iterations);
            if let Some(h) = rec_stats.peak_heap_bytes {
                peak_heap_bytes = Some(peak_heap_bytes.map_or(h, |cur| cur.max(h)));
            }
            total_recovery_tracks += rec_stats.tier1_tracks;
            total_recovery_vias += rec_stats.tier1_vias;
            total_tier2_runs += rec_stats.tier2_runs;
            total_tier3_iters += rec_stats.tier3_iters;

            let net_added_copper =
                tracks.len() != tracks_before || vias.len() != vias_before || rec_stats.modified;
            if net_added_copper {
                pour_dirty = true;
                // Intermediate re-pour before processing lower-priority poured nets (ADR-0008).
                if idx + 1 < ordered_poured.len() {
                    pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
                    pour_dirty = false;
                }
            }

            higher_priority_nets.insert(net_id);
        }

        // Stage 3b: Optional EMI and return-path Stitching Via policies (ADR-0010).
        // Completely skipped when `config.emi` has all sub-policies disabled (default).
        let mut emi_out = EmiStitchOutcome::default();
        if self.config.emi.is_enabled() {
            if pour_dirty {
                pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
                pour_dirty = false;
            }
            emi_out = run_emi_stitching(board, &pour, &tracks, &mut vias, &self.config.emi)
                .map_err(pour_err_to_route_err)?;
            if emi_out.total_placed() > 0 {
                pour_dirty = true;
            }
        }

        // Stage 4: Final clean `pcb-pour` pass.
        if pour_dirty {
            pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
        }

        let debug = build_merged_overlay(
            inner_out.debug,
            &fanout.vias,
            &pour,
            self.config.emit_debug_overlay,
        );
        let dead_count = pour.dead_copper.len();
        let zone_count = pour.zones.len();

        notes.push(format!(
            "pour-pipeline: fanout_vias={} fanout_stubs={} fanout_shared={} fanout_unfanned={} deferred={} stitch_vias={} rescued_islands={} emi_return={} emi_fence={} emi_grid={} tier1_tracks={} tier1_vias={} tier2_runs={} tier3_iters={} zones={} dead_copper={}",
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
        ));

        let mut solution = pcb_core::RoutingSolution::new();
        solution.tracks = tracks;
        solution.vias = vias;
        solution.zones = pour.zones;

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
                iterations: total_iterations,
                estimated_heap_bytes: peak_heap_bytes,
                notes,
            },
            debug,
        })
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

        let started = Instant::now();
        board.validate()?;

        let inner_out = self.inner.route(board)?;
        let mut tracks = inner_out.solution.tracks;
        let mut vias = inner_out.solution.vias;
        let mut notes = inner_out.stats.notes;

        let (ordered_poured, _) = classify_poured_nets(board);
        let mut pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;

        let mut total_stitch_vias = 0usize;
        let mut total_rescued_islands = 0usize;
        let mut total_tier1_tracks = 0usize;
        let mut total_tier1_vias = 0usize;
        let mut pour_dirty = false;

        for (idx, &net_id) in ordered_poured.iter().enumerate() {
            let stitch_out =
                stitch_net_pours(board, net_id, &pour, &tracks, &mut vias, &self.config)
                    .map_err(pour_err_to_route_err)?;
            total_stitch_vias += stitch_out.placed_vias;
            total_rescued_islands += stitch_out.rescued_islands;

            if stitch_out.placed_vias > 0 {
                pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
                pour_dirty = false;
            }

            let mut rec_stats = RecoveryStats::default();
            if missing_pad_connections(board, net_id, &tracks, &vias, &pour) > 0 {
                recover_tier1_dogbone(
                    board,
                    net_id,
                    &pour,
                    &mut tracks,
                    &mut vias,
                    &self.config,
                    &mut rec_stats,
                );
                total_tier1_tracks += rec_stats.tier1_tracks;
                total_tier1_vias += rec_stats.tier1_vias;
            }

            if stitch_out.placed_vias > 0 || rec_stats.modified {
                pour_dirty = true;
                if idx + 1 < ordered_poured.len() {
                    pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
                    pour_dirty = false;
                }
            }
        }

        let mut emi_out = EmiStitchOutcome::default();
        if self.config.emi.is_enabled() {
            if pour_dirty {
                pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
                pour_dirty = false;
            }
            emi_out = run_emi_stitching(board, &pour, &tracks, &mut vias, &self.config.emi)
                .map_err(pour_err_to_route_err)?;
            if emi_out.total_placed() > 0 {
                pour_dirty = true;
            }
        }

        if pour_dirty {
            pour = fill_zones(board, &tracks, &vias).map_err(pour_err_to_route_err)?;
        }

        let debug = build_merged_overlay(inner_out.debug, &[], &pour, self.config.emit_debug_overlay);
        let dead_count = pour.dead_copper.len();
        let zone_count = pour.zones.len();

        notes.push(format!(
            "post-pour: stitch_vias={} rescued_islands={} emi_return={} emi_fence={} emi_grid={} tier1_tracks={} tier1_vias={} zones={} dead_copper={}",
            total_stitch_vias,
            total_rescued_islands,
            emi_out.return_path_vias,
            emi_out.fence_vias,
            emi_out.grid_vias,
            total_tier1_tracks,
            total_tier1_vias,
            zone_count,
            dead_count,
        ));

        let mut solution = pcb_core::RoutingSolution::new();
        solution.tracks = tracks;
        solution.vias = vias;
        solution.zones = pour.zones;

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
                iterations: inner_out.stats.iterations,
                estimated_heap_bytes: inner_out.stats.estimated_heap_bytes,
                notes,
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
        assert_eq!(out.debug.layers.len(), 1);

        let post = PostPourRouter::new(MockRouter::new("mock-post"));
        let out_post = post.route(&board).expect("post short-circuit succeeds");
        assert_eq!(post.inner().route_calls.load(Ordering::SeqCst), 1);
        assert_eq!(out_post.stats.notes, vec!["inner-note"]);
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
        assert_eq!(out_on.stats.estimated_heap_bytes, Some(4096));
        assert!(out_on.stats.notes.iter().any(|n| n == "inner-seeded-note"));
        assert!(
            out_on
                .stats
                .notes
                .iter()
                .any(|n| n.starts_with("pour-pipeline:"))
        );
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
}
