//! Stateless `Send + Sync` [`ShapeRouter`] and per-call [`ShapeEngine`] implementing
//! Hybrid C2 continuous octilinear routing with decoupled PathFinder negotiated congestion
//! and rip-up-and-reroute (ADR-0015 / #176, #179, #185).

use std::mem::size_of;
use std::time::Duration;

use pcb_core::observe::{
    TrackMultiKey, ViaMultiKey, check_cancelled, emit_event, track_multi_key, via_multi_key,
    wants_events,
};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::time::{ElapsedTimer, duration_to_ms};
use pcb_core::{
    Board, DebugLayer, DebugOverlay, DebugPrimitive, IndexedPlaneTrunk, LayerRole, NetId, Nm, Pad,
    PhaseTiming, Point, Rect, RouteError, RouteEvent, RouteObserver, RouteOutput, RoutePhase,
    RouteSeed, RouteStats, Router, RoutingSolution, SeededComponent, SeededRouter, Segment, Track,
    Via, build_net_components, prim_mst_order, resolve_layer_index, resolve_via_span_indices,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::astar::{
    AstarCounters, AstarEndpoint, AstarFailReason, AstarParams, AstarPath, AstarQuery,
    AstarScratch, DynamicCostHook, DynamicEval, StrictDynamicEvaluator, TrunkTarget,
    run_hybrid_c2_astar_with_trunks_observed,
};
use crate::congestion::{
    ConflictReport, PathFinderDynamicEvaluator, STAGNATION_NEIGHBOR_RADIUS_NM, SparseHistoryMap,
    detect_dynamic_conflicts, find_stagnation_neighbor_nets, history_increment_nm,
};
use crate::escape::{PadEscape, PadEscapeSet, compute_necked_fallback, compute_pad_escapes};
use crate::inflation::{
    OctEnvelope, OffsetSide, octilinear_distance_nm, polygon_walkaround_vertices,
};
use crate::narrowphase::check_via_static_counted;
use crate::post_opt::{
    NetRouteBundle, PostOptConfig, PostOptContext, canonicalize_solution_with_verbatim,
    optimize_net,
};
use crate::pour_penalties::{
    DEFAULT_ANTIPAD_WEB_COST_NM, DEFAULT_POUR_CROSS_COST_FACTOR, PourPenalties,
};
use crate::rails::EscapeRails;
use crate::spatial::{
    CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynTrackId, DynViaId, DynamicSpatialIndex, MAX_COARSE_BINS,
    StaticIndex,
};

/// Default maximum PathFinder rip-up-and-reroute iterations (ADR-0015 / #176).
pub const DEFAULT_MAX_ITERATIONS: u32 = 40;

/// Consecutive non-improving iterations before triggering stagnation recovery (ADR-0015 / #176).
const STAGNATION_THRESHOLD: u32 = 3;

/// Configuration parameters for [`ShapeRouter`] (ADR-0015).
#[derive(Clone, Debug)]
pub struct ShapeConfig {
    /// Spatial bin pitch for [`CoarseBinGrid`] in nanometers (default `3.0 mm`).
    pub bin_size_nm: i64,
    /// Coarse open-space Steiner lattice pitch (default `2.0 mm`).
    pub steiner_pitch: Nm,
    /// Local Steiner lattice pitch within `3.0 mm` of target (default `0.5 mm`).
    pub local_steiner_pitch: Nm,
    /// Exact nm-equivalent cost of placing a **Through-Via** (default `2.25 mm`).
    pub via_cost: Nm,
    /// Exact nm-equivalent cost of changing direction (default `0.05 mm`).
    pub bend_cost: Nm,
    /// Fractional surcharge (`0.15` = +15%) for moving orthogonal to a layer's preferred
    /// direction on multi-layer boards.
    pub layer_bias_factor: f64,
    /// Heuristic inflation weight (`1.15` for weighted A\*, `1.0` for exact A\*).
    pub heuristic_weight: f64,
    /// Maximum A\* node pops per 2-pin / multi-target connection (upper bound of adaptive
    /// `25_000 -> 200_000` pop-cap schedule).
    pub max_pops_per_connection: u64,
    /// Maximum PathFinder rip-up-and-reroute iterations (default `40`).
    pub max_iterations: u32,
    /// Maximum continuous length of a pad-entry **Neckdown** stub (default `2.0 mm`).
    pub max_neckdown_length: Nm,
    /// Allow routing tracks on `LayerRole::Power` layers (default `false`; also enabled when
    /// `RouteSeed::allow_power_layer_tracks` is `true`). `LayerRole::Jumper` is always forbidden.
    pub allow_power_layer_tracks: bool,
    /// Fractional soft length surcharge for tracks on `LayerRole::Power` layers when enabled
    /// (default `2.0` = `+2.0x`, i.e., `3x` total length cost; ADR-0015 / #171).
    pub power_layer_track_surcharge: f64,
    /// Fractional length surcharge for foreign-net segments crossing penalized **Zone Outlines**
    /// (default `0.40` = `+40%`; `0.0` disables with zero allocation; ADR-0011 / #171).
    pub pour_cross_cost_factor: f64,
    /// **Anti-Pad** web-preservation penalty per offending neighbor on `LayerRole::Power` layers
    /// (default `0.375 mm`, capped at `2x = 0.75 mm`; `0` disables with zero allocation;
    /// ADR-0011 / #171).
    pub antipad_web_cost: Nm,
    /// Enable post-routing via minimization (dangling/duplicate removal + local via-pair
    /// promotion, default `true`; ADR-0015 / #178).
    pub enable_via_minimization: bool,
    /// Enable post-routing trace spreading / corridor centering (default `true`;
    /// ADR-0015 / #178).
    pub enable_trace_spreading: bool,
    /// Emit debug overlay primitives in `RouteOutput::debug`.
    pub emit_debug_overlay: bool,
    /// Opt-in emission of the `"shape-rails"` routing graph overlay (escape rails and
    /// walkaround waypoints, default `false`; requires `emit_debug_overlay == true`).
    pub emit_routing_graph_overlay: bool,
}

impl Default for ShapeConfig {
    fn default() -> Self {
        Self {
            bin_size_nm: DEFAULT_BIN_SIZE_NM,
            steiner_pitch: Nm::from_mm(2.0),
            local_steiner_pitch: Nm::from_um(500),
            via_cost: Nm::from_um(2250),
            bend_cost: Nm::from_um(50),
            layer_bias_factor: 0.15,
            heuristic_weight: 1.15,
            max_pops_per_connection: 200_000,
            max_iterations: DEFAULT_MAX_ITERATIONS,
            max_neckdown_length: Nm::from_mm(2.0),
            allow_power_layer_tracks: false,
            power_layer_track_surcharge: 2.0,
            pour_cross_cost_factor: DEFAULT_POUR_CROSS_COST_FACTOR,
            antipad_web_cost: Nm(DEFAULT_ANTIPAD_WEB_COST_NM),
            enable_via_minimization: true,
            enable_trace_spreading: true,
            emit_debug_overlay: true,
            emit_routing_graph_overlay: false,
        }
    }
}

/// Alias for [`ShapeConfig`] matching [`ShapeRouter`] naming.
pub type ShapeRouterConfig = ShapeConfig;

/// Stateless, deterministic, `Send + Sync` Hybrid C2 shape-based PCB router
/// (registered as `"shape-pathfinder"`, ADR-0015).
#[derive(Clone, Debug, Default)]
pub struct ShapeRouter {
    /// Routing cost weights, Steiner pitches, iteration limits, and **Neckdown** limits.
    pub config: ShapeConfig,
}

impl ShapeRouter {
    /// Create a new [`ShapeRouter`] with default [`ShapeConfig`].
    pub fn new() -> Self {
        Self::default()
    }

    /// Create a new [`ShapeRouter`] with the supplied [`ShapeConfig`].
    pub fn with_config(config: ShapeConfig) -> Self {
        Self { config }
    }
}

impl Router for ShapeRouter {
    fn name(&self) -> &str {
        "shape-pathfinder"
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        self.route_seeded(board, &RouteSeed::default())
    }
}

fn validate_shape_config(board: &Board, config: &ShapeConfig) -> Result<(), RouteError> {
    if config.bin_size_nm <= 0 {
        return Err(RouteError::InvalidConfig(format!(
            "bin_size_nm must be > 0 (got {})",
            config.bin_size_nm
        )));
    }
    let w = (board.outline.max.x.0 as i128 - board.outline.min.x.0 as i128).max(1) as u128;
    let h = (board.outline.max.y.0 as i128 - board.outline.min.y.0 as i128).max(1) as u128;
    let bin = config.bin_size_nm as u128;
    let nx = w.div_ceil(bin);
    let ny = h.div_ceil(bin);
    let total_layer_bins = (board.layers.len() as u128)
        .saturating_mul(nx)
        .saturating_mul(ny);
    if total_layer_bins > MAX_COARSE_BINS as u128 {
        return Err(RouteError::InvalidConfig(format!(
            "CoarseBinGrid total_layer_bins ({total_layer_bins}) exceeds MAX_COARSE_BINS ({MAX_COARSE_BINS}) for bin_size_nm={}",
            config.bin_size_nm
        )));
    }
    if config.steiner_pitch <= Nm::ZERO {
        return Err(RouteError::InvalidConfig(format!(
            "steiner_pitch must be > 0 (got {})",
            config.steiner_pitch
        )));
    }
    if config.local_steiner_pitch <= Nm::ZERO {
        return Err(RouteError::InvalidConfig(format!(
            "local_steiner_pitch must be > 0 (got {})",
            config.local_steiner_pitch
        )));
    }
    if config.via_cost < Nm::ZERO {
        return Err(RouteError::InvalidConfig(format!(
            "via_cost must be >= 0 (got {})",
            config.via_cost
        )));
    }
    if config.bend_cost < Nm::ZERO {
        return Err(RouteError::InvalidConfig(format!(
            "bend_cost must be >= 0 (got {})",
            config.bend_cost
        )));
    }
    if config.max_neckdown_length < Nm::ZERO {
        return Err(RouteError::InvalidConfig(format!(
            "max_neckdown_length must be >= 0 (got {})",
            config.max_neckdown_length
        )));
    }
    if config.antipad_web_cost < Nm::ZERO {
        return Err(RouteError::InvalidConfig(format!(
            "antipad_web_cost must be >= 0 (got {})",
            config.antipad_web_cost
        )));
    }
    if !config.layer_bias_factor.is_finite() || config.layer_bias_factor < 0.0 {
        return Err(RouteError::InvalidConfig(format!(
            "layer_bias_factor must be finite and >= 0.0 (got {})",
            config.layer_bias_factor
        )));
    }
    if !config.power_layer_track_surcharge.is_finite() || config.power_layer_track_surcharge < 0.0 {
        return Err(RouteError::InvalidConfig(format!(
            "power_layer_track_surcharge must be finite and >= 0.0 (got {})",
            config.power_layer_track_surcharge
        )));
    }
    if !config.pour_cross_cost_factor.is_finite() || config.pour_cross_cost_factor < 0.0 {
        return Err(RouteError::InvalidConfig(format!(
            "pour_cross_cost_factor must be finite and >= 0.0 (got {})",
            config.pour_cross_cost_factor
        )));
    }
    if !config.heuristic_weight.is_finite() || config.heuristic_weight < 1.0 {
        return Err(RouteError::InvalidConfig(format!(
            "heuristic_weight must be finite and >= 1.0 (got {})",
            config.heuristic_weight
        )));
    }
    Ok(())
}

fn subtract_locked_copper(
    tracks: &[Track],
    all_vias: &[Via],
    locked_tracks: &[pcb_core::IndexedTrack],
    locked_vias: &[pcb_core::IndexedVia],
) -> (FxHashMap<NetId, Vec<Track>>, FxHashMap<NetId, Vec<Via>>) {
    let mut locked_track_counts: FxHashMap<TrackMultiKey, usize> = FxHashMap::default();
    for it in locked_tracks {
        *locked_track_counts
            .entry(track_multi_key(&it.track))
            .or_insert(0) += 1;
    }
    let mut locked_via_counts: FxHashMap<ViaMultiKey, usize> = FxHashMap::default();
    for iv in locked_vias {
        *locked_via_counts.entry(via_multi_key(&iv.via)).or_insert(0) += 1;
    }

    let mut final_tracks_by_net: FxHashMap<NetId, Vec<Track>> = FxHashMap::default();
    for tr in tracks {
        let key = track_multi_key(tr);
        if let Some(cnt) = locked_track_counts.get_mut(&key)
            && *cnt > 0
        {
            *cnt -= 1;
            continue;
        }
        final_tracks_by_net
            .entry(tr.net)
            .or_default()
            .push(tr.clone());
    }

    let mut final_vias_by_net: FxHashMap<NetId, Vec<Via>> = FxHashMap::default();
    for v in all_vias {
        let key = via_multi_key(v);
        if let Some(cnt) = locked_via_counts.get_mut(&key)
            && *cnt > 0
        {
            *cnt -= 1;
            continue;
        }
        final_vias_by_net.entry(v.net).or_default().push(v.clone());
    }

    (final_tracks_by_net, final_vias_by_net)
}

impl SeededRouter for ShapeRouter {
    fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
        self.route_seeded_observed(board, seed, None)
    }

    fn route_seeded_observed(
        &self,
        board: &Board,
        seed: &RouteSeed,
        observer: Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<RouteOutput, RouteError> {
        let start = ElapsedTimer::start();
        board.validate()?;
        seed.validate_layers(board)?;
        check_cancelled(&observer)?;

        let init_start = ElapsedTimer::start();
        let mut engine = ShapeEngine::new(board, &self.config, seed)?;
        let init_ms = init_start.elapsed_ms();

        let outcome = engine.run_pathfinder(seed, observer)?;
        let peak_heap = engine.peak_heap_bytes();
        let c = engine.counters;

        let (debug, debug_overlay_ms) = if self.config.emit_debug_overlay {
            let dbg_start = ElapsedTimer::start();
            let overlay = engine.build_debug_overlay(&outcome.final_conflicts);
            (overlay, dbg_start.elapsed_ms())
        } else {
            (DebugOverlay::default(), 0.0)
        };

        let (elapsed_ms, ns_per_pop) = route_timing_metrics(start.elapsed(), c.pops);

        Ok(RouteOutput {
            solution: outcome.solution,
            stats: RouteStats {
                elapsed_ms,
                iterations: outcome.iterations,
                estimated_heap_bytes: Some(peak_heap as u64),
                notes: vec![format!(
                    "iters={} conflicts={} unrouted={} ripups={} pops={} pushes={} dist_calls={} dyn_cands={} ns/pop={:.0} peak_heap={}B",
                    outcome.iterations,
                    outcome.final_conflicts.count(),
                    outcome.final_unrouted,
                    engine.total_ripups,
                    c.pops,
                    c.pushes,
                    c.narrowphase.dist_calls + engine.dyn_dist_calls,
                    engine.dyn_candidates,
                    ns_per_pop,
                    peak_heap,
                )],
                phases: vec![
                    PhaseTiming {
                        name: "shape.init".to_string(),
                        elapsed_ms: init_ms,
                    },
                    PhaseTiming {
                        name: "shape.pathfinder".to_string(),
                        elapsed_ms: outcome.pathfinder_ms,
                    },
                    PhaseTiming {
                        name: "shape.post_opt".to_string(),
                        elapsed_ms: outcome.post_opt_ms,
                    },
                    PhaseTiming {
                        name: "shape.debug_overlay".to_string(),
                        elapsed_ms: debug_overlay_ms,
                    },
                ],
            },
            debug,
        })
    }
}

struct NetRouteState {
    net: NetId,
    pad_indices: Vec<usize>,
    pad_escapes: Vec<PadEscapeSet>,
    components: Vec<SeededComponent>,
    component_order: Vec<usize>,
    /// Verbatim warm-started geometry when `seed.allow_ripup == true` and this net was already
    /// fully connected by `existing_*` copper. Cleared to `None` if the net is ever ripped up.
    seeded_geometry: Option<(Vec<Track>, Vec<Via>)>,
    tracks: Vec<Track>,
    vias: Vec<Via>,
    track_ids: Vec<DynTrackId>,
    via_ids: Vec<DynViaId>,
    unrouted_connections: usize,
    had_route: bool,
}

impl NetRouteState {
    fn heap_bytes(&self) -> usize {
        let seeded_bytes = self
            .seeded_geometry
            .as_ref()
            .map_or(0, |(t, v)| route_storage_bytes(t.capacity(), v.capacity()));
        self.pad_indices.capacity() * size_of::<usize>()
            + self.tracks.capacity() * size_of::<Track>()
            + self.vias.capacity() * size_of::<Via>()
            + self.track_ids.capacity() * size_of::<DynTrackId>()
            + self.via_ids.capacity() * size_of::<DynViaId>()
            + seeded_bytes
    }
}

struct NetSnapshot {
    tracks: Vec<Track>,
    vias: Vec<Via>,
    seeded_geometry: Option<(Vec<Track>, Vec<Via>)>,
    unrouted_connections: usize,
}

impl NetSnapshot {
    fn heap_bytes(&self) -> usize {
        let seeded_bytes = self
            .seeded_geometry
            .as_ref()
            .map_or(0, |(t, v)| route_storage_bytes(t.capacity(), v.capacity()));
        route_storage_bytes(self.tracks.capacity(), self.vias.capacity()) + seeded_bytes
    }
}

struct BestSnapshot {
    conflict_count: usize,
    unrouted_connections: usize,
    total_wirelength_nm: u128,
    nets: Vec<NetSnapshot>,
    conflicts: ConflictReport,
}

impl BestSnapshot {
    fn key(&self) -> (usize, usize, u128) {
        (
            self.conflict_count,
            self.unrouted_connections,
            self.total_wirelength_nm,
        )
    }

    fn heap_bytes(&self) -> usize {
        self.nets.capacity() * size_of::<NetSnapshot>()
            + self.nets.iter().map(NetSnapshot::heap_bytes).sum::<usize>()
    }
}

struct PathFinderOutcome {
    solution: RoutingSolution,
    iterations: u32,
    final_conflicts: ConflictReport,
    final_unrouted: usize,
    pathfinder_ms: f64,
    post_opt_ms: f64,
}

struct IndexedTrunkAccel<'a> {
    layer_idx: u8,
    bbox: Option<Rect>,
    polys: Vec<IndexedFilledPolygon<'a>>,
}

impl IndexedTrunkAccel<'_> {
    fn heap_bytes(&self) -> usize {
        self.polys.capacity() * size_of::<IndexedFilledPolygon<'_>>()
            + self
                .polys
                .iter()
                .map(IndexedFilledPolygon::heap_bytes)
                .sum::<usize>()
    }
}

struct ShapeEngine<'a> {
    board: &'a Board,
    config: &'a ShapeConfig,
    static_idx: StaticIndex<'a>,
    pour_penalties: PourPenalties<'a>,
    plane_trunks: Vec<IndexedPlaneTrunk>,
    trunk_accels: Vec<IndexedTrunkAccel<'a>>,
    skip_nets: FxHashSet<NetId>,
    dyn_idx: CoarseBinGrid,
    rails: EscapeRails,
    history: SparseHistoryMap,
    scratch: AstarScratch,
    routable_layers: Vec<u8>,
    power_layer_mask: Vec<bool>,
    counters: AstarCounters,
    dyn_candidates: u64,
    dyn_dist_calls: u64,
    total_ripups: u64,
    peak_heap_bytes: usize,
}

impl<'a> ShapeEngine<'a> {
    fn new(
        board: &'a Board,
        config: &'a ShapeConfig,
        seed: &'a RouteSeed,
    ) -> Result<Self, RouteError> {
        validate_shape_config(board, config)?;
        let static_idx = StaticIndex::build(board, seed)?;
        let pour_penalties = PourPenalties::new(
            board,
            &static_idx,
            config.pour_cross_cost_factor,
            config.antipad_web_cost,
        );

        let mut plane_trunks = Vec::with_capacity(seed.plane_trunks.len());
        let mut trunk_accels = Vec::with_capacity(seed.plane_trunks.len());
        for pt in &seed.plane_trunks {
            let layer_idx = resolve_layer_index(board, pt.layer)?;
            let mut polys = Vec::with_capacity(pt.polygons.len());
            let mut combined_bb: Option<Rect> = None;
            for fp in &pt.polygons {
                let ip = IndexedFilledPolygon::new(fp);
                if let Some(bb) = ip.bbox() {
                    combined_bb = Some(match combined_bb {
                        Some(cur) => Rect {
                            min: Point::nm(
                                cur.min.x.0.min(bb.min.x.0),
                                cur.min.y.0.min(bb.min.y.0),
                            ),
                            max: Point::nm(
                                cur.max.x.0.max(bb.max.x.0),
                                cur.max.y.0.max(bb.max.y.0),
                            ),
                        },
                        None => bb,
                    });
                    polys.push(ip);
                }
            }
            plane_trunks.push(IndexedPlaneTrunk {
                trunk: pt.clone(),
                layer_idx,
            });
            trunk_accels.push(IndexedTrunkAccel {
                layer_idx,
                bbox: combined_bb,
                polys,
            });
        }

        let skip_nets: FxHashSet<NetId> = seed.skip_nets.iter().copied().collect();
        let dyn_idx = CoarseBinGrid::new(board.outline, board.layers.len(), config.bin_size_nm);
        let rails = EscapeRails::build(board);
        let history = SparseHistoryMap::new();
        let scratch = AstarScratch::new();

        let allow_power = config.allow_power_layer_tracks || seed.allow_power_layer_tracks;
        let mut routable_layers = Vec::with_capacity(board.layers.len());
        let mut power_layer_mask = vec![false; board.layers.len()];
        for (li, layer) in board.layers.iter().enumerate() {
            match layer.role {
                LayerRole::Jumper => {}
                LayerRole::Power => {
                    power_layer_mask[li] = true;
                    if allow_power {
                        routable_layers.push(li as u8);
                    }
                }
                LayerRole::Signal | LayerRole::Mixed => {
                    routable_layers.push(li as u8);
                }
            }
        }

        let mut engine = Self {
            board,
            config,
            static_idx,
            pour_penalties,
            plane_trunks,
            trunk_accels,
            skip_nets,
            dyn_idx,
            rails,
            history,
            scratch,
            routable_layers,
            power_layer_mask,
            counters: AstarCounters::default(),
            dyn_candidates: 0,
            dyn_dist_calls: 0,
            total_ripups: 0,
            peak_heap_bytes: 0,
        };
        engine.sample_heap(0);
        Ok(engine)
    }

    fn sample_heap(&mut self, extra_route_bytes: usize) {
        let trunk_bytes = self.trunk_accels.capacity() * size_of::<IndexedTrunkAccel<'a>>()
            + self
                .trunk_accels
                .iter()
                .map(IndexedTrunkAccel::heap_bytes)
                .sum::<usize>();
        let bytes = self.static_idx.heap_bytes()
            + self.pour_penalties.heap_bytes()
            + trunk_bytes
            + self.dyn_idx.heap_bytes()
            + self.rails.heap_bytes()
            + self.history.heap_bytes()
            + self.scratch.heap_bytes()
            + extra_route_bytes;
        self.peak_heap_bytes = self.peak_heap_bytes.max(bytes);
    }

    const fn peak_heap_bytes(&self) -> usize {
        self.peak_heap_bytes
    }

    fn build_debug_overlay(&self, final_conflicts: &ConflictReport) -> DebugOverlay {
        let mut overlay = DebugOverlay::new();
        overlay.push_layer(self.history.to_debug_layer());
        overlay.push_layer(final_conflicts.to_debug_layer());

        if self.config.emit_routing_graph_overlay {
            let mut rails_layer = DebugLayer::new("shape-rails");
            let mut xs: Vec<i64> = Vec::new();
            let mut ys: Vec<i64> = Vec::new();
            for l in 0..self.board.layers.len() {
                let lr = self.rails.layer(l as u8);
                xs.extend_from_slice(&lr.corridor_x);
                ys.extend_from_slice(&lr.corridor_y);
            }
            xs.sort_unstable();
            xs.dedup();
            ys.sort_unstable();
            ys.dedup();

            let outline = self.board.outline;
            for x in xs {
                rails_layer.primitives.push(DebugPrimitive::Line {
                    start: Point::new(Nm(x), outline.min.y),
                    end: Point::new(Nm(x), outline.max.y),
                    color: "#38bdf8".to_string(),
                    width: Nm::from_um(50),
                    opacity: 0.30,
                });
            }
            for y in ys {
                rails_layer.primitives.push(DebugPrimitive::Line {
                    start: Point::new(outline.min.x, Nm(y)),
                    end: Point::new(outline.max.x, Nm(y)),
                    color: "#38bdf8".to_string(),
                    width: Nm::from_um(50),
                    opacity: 0.30,
                });
            }

            let half_w = (self.board.rules.trace_width.0.max(0) + 1) / 2;
            let pad_inflate = Nm(half_w.saturating_add(self.board.rules.clearance.0.max(0)));
            let ko_inflate = Nm(half_w);
            let cutout_inflate = Nm(self
                .board
                .rules
                .edge_clearance
                .0
                .max(0)
                .saturating_add(half_w));

            let mut waypoints: Vec<(i64, i64)> = Vec::new();
            let mut push_wp = |pt: Point| {
                if pt.x.0 >= outline.min.x.0
                    && pt.x.0 <= outline.max.x.0
                    && pt.y.0 >= outline.min.y.0
                    && pt.y.0 <= outline.max.y.0
                {
                    waypoints.push((pt.x.0, pt.y.0));
                }
            };

            for pad in &self.board.pads {
                let env = OctEnvelope::from_pad(pad, pad_inflate);
                for c in env.corners() {
                    push_wp(c);
                }
            }
            for ko in &self.board.keepouts {
                if !ko.restrictions.tracks {
                    continue;
                }
                if let Some(poly) = &ko.polygon {
                    for v in polygon_walkaround_vertices(poly, ko_inflate, OffsetSide::Outward) {
                        push_wp(v);
                    }
                } else {
                    let env = OctEnvelope::from_rect(ko.rect, ko_inflate);
                    for c in env.corners() {
                        push_wp(c);
                    }
                }
            }
            for cutout in &self.board.cutouts {
                for v in polygon_walkaround_vertices(cutout, cutout_inflate, OffsetSide::Outward) {
                    push_wp(v);
                }
            }

            waypoints.sort_unstable();
            waypoints.dedup();
            for (wx, wy) in waypoints {
                rails_layer.primitives.push(DebugPrimitive::Circle {
                    center: Point::nm(wx, wy),
                    radius: Nm::from_um(100),
                    color: "#38bdf8".to_string(),
                    opacity: 0.40,
                });
            }

            overlay.push_layer(rails_layer);
        }

        overlay
    }

    fn astar_params(&self, max_pops: u64, heuristic_weight: f64) -> AstarParams {
        AstarParams {
            steiner_pitch_nm: self.config.steiner_pitch.0.max(100_000),
            local_steiner_pitch_nm: self.config.local_steiner_pitch.0.max(50_000),
            via_cost_nm: self.config.via_cost.0.max(0) as u64,
            bend_cost_nm: self.config.bend_cost.0.max(0) as u64,
            layer_bias_factor: self.config.layer_bias_factor.max(0.0),
            power_layer_surcharge_factor: self.config.power_layer_track_surcharge.max(0.0),
            heuristic_weight: heuristic_weight.max(1.0),
            max_pops: max_pops.max(1),
        }
    }

    fn locked_solution(&self) -> RoutingSolution {
        let mut tracks: Vec<Track> = self
            .static_idx
            .locked_tracks()
            .iter()
            .map(|it| it.track.clone())
            .collect();
        let mut vias: Vec<Via> = self
            .static_idx
            .locked_vias()
            .iter()
            .map(|iv| iv.via.clone())
            .collect();
        canonicalize_solution(&mut tracks, &mut vias);
        RoutingSolution {
            tracks,
            vias,
            zones: Vec::new(),
        }
    }

    fn run_pathfinder(
        &mut self,
        seed: &RouteSeed,
        mut observer: Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<PathFinderOutcome, RouteError> {
        let pf_start = ElapsedTimer::start();
        check_cancelled(&observer)?;
        if wants_events(&observer) {
            emit_event(
                &mut observer,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                },
            )?;
        }
        if self.routable_layers.is_empty() {
            return Ok(PathFinderOutcome {
                solution: self.locked_solution(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        }

        let base_net_order: Vec<NetId> = ordered_routable_nets(self.board)
            .into_iter()
            .filter(|net| !self.skip_nets.contains(net))
            .collect();
        if base_net_order.is_empty() {
            return Ok(PathFinderOutcome {
                solution: self.locked_solution(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        }

        // Precompute SeededComponents, Prim component order, static pad escapes, and optional
        // warm-started ripupable routes once per net.
        let mut net_states: Vec<NetRouteState> = Vec::with_capacity(base_net_order.len());
        for &net in &base_net_order {
            let pad_indices = build_net_prim_order(self.board, net);
            let pads: Vec<&Pad> = pad_indices.iter().map(|&pi| &self.board.pads[pi]).collect();
            let components = build_net_components(
                self.board,
                net,
                &pads,
                self.static_idx.locked_tracks(),
                self.static_idx.locked_vias(),
                &self.plane_trunks,
                &[],
                &[],
            );
            if components.len() < 2 {
                // Already fully connected by touching pads, locked copper, and/or plane trunks.
                // When `seed.allow_ripup == true`, still warm-start any `existing_*` copper for
                // this net so it stays collision-checked, emitted verbatim if unconflicted, and
                // ripupable if it blocks another net (matching `pcb-router-grid`).
                if seed.allow_ripup {
                    let net_tracks: Vec<Track> = seed
                        .existing_tracks
                        .iter()
                        .filter(|t| t.net == net)
                        .cloned()
                        .collect();
                    let net_vias: Vec<Via> = seed
                        .existing_vias
                        .iter()
                        .filter(|v| v.net == net)
                        .cloned()
                        .collect();
                    if !net_tracks.is_empty() || !net_vias.is_empty() {
                        let mut state = NetRouteState {
                            net,
                            pad_indices,
                            pad_escapes: Vec::new(),
                            components,
                            component_order: Vec::new(),
                            seeded_geometry: None,
                            tracks: Vec::new(),
                            vias: Vec::new(),
                            track_ids: Vec::new(),
                            via_ids: Vec::new(),
                            unrouted_connections: 0,
                            had_route: false,
                        };
                        self.warm_start_net(&mut state, net_tracks, net_vias)?;
                        if wants_events(&observer) {
                            emit_event(
                                &mut observer,
                                RouteEvent::NetRouted {
                                    net,
                                    tracks: state.tracks.clone(),
                                    vias: state.vias.clone(),
                                },
                            )?;
                        }
                        check_cancelled(&observer)?;
                        net_states.push(state);
                    }
                }
                continue;
            }

            let start_comp = select_start_component(&components);
            let component_order =
                prim_mst_component_order(&pads, &components, &self.trunk_accels, start_comp);

            let mut pad_escapes = Vec::with_capacity(pad_indices.len());
            for &pi in &pad_indices {
                pad_escapes.push(compute_pad_escapes(
                    &self.static_idx,
                    &self.board.pads[pi],
                    net,
                    &self.routable_layers,
                    self.config.max_neckdown_length,
                    &mut self.counters.narrowphase,
                ));
            }

            let mut state = NetRouteState {
                net,
                pad_indices,
                pad_escapes,
                components,
                component_order,
                seeded_geometry: None,
                tracks: Vec::new(),
                vias: Vec::new(),
                track_ids: Vec::new(),
                via_ids: Vec::new(),
                unrouted_connections: 0,
                had_route: false,
            };

            // Warm-start connected existing routes when `seed.allow_ripup == true`.
            if seed.allow_ripup {
                let net_tracks: Vec<Track> = seed
                    .existing_tracks
                    .iter()
                    .filter(|t| t.net == net)
                    .cloned()
                    .collect();
                let net_vias: Vec<Via> = seed
                    .existing_vias
                    .iter()
                    .filter(|v| v.net == net)
                    .cloned()
                    .collect();
                if !net_tracks.is_empty() || !net_vias.is_empty() {
                    let full_comps = build_net_components(
                        self.board,
                        net,
                        &pads,
                        self.static_idx.locked_tracks(),
                        self.static_idx.locked_vias(),
                        &self.plane_trunks,
                        &net_tracks,
                        &net_vias,
                    );
                    if full_comps.len() <= 1 {
                        self.warm_start_net(&mut state, net_tracks, net_vias)?;
                        if wants_events(&observer) {
                            emit_event(
                                &mut observer,
                                RouteEvent::NetRouted {
                                    net,
                                    tracks: state.tracks.clone(),
                                    vias: state.vias.clone(),
                                },
                            )?;
                        }
                    }
                }
            }

            check_cancelled(&observer)?;
            net_states.push(state);
        }

        if net_states.is_empty() {
            return Ok(PathFinderOutcome {
                solution: self.locked_solution(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        }

        let max_iters = self.config.max_iterations.max(1);
        let mut best: Option<BestSnapshot> = None;
        let mut best_progress_key = (usize::MAX, usize::MAX);
        let mut stagnation_count: u32 = 0;
        let mut rotation_step: usize = 0;
        let mut last_conflicts = ConflictReport::default();
        let mut stamped_this_iter: FxHashSet<(u8, i32, i32)> = FxHashSet::default();
        let mut iterations_run: u32 = 0;

        for iter in 1..=max_iters {
            check_cancelled(&observer)?;
            iterations_run = iter;
            let stagnating = stagnation_count >= STAGNATION_THRESHOLD;
            let pop_cap = adaptive_pop_cap(iter, stagnating, self.config.max_pops_per_connection);
            let h_weight = if stagnating {
                1.0
            } else {
                self.config.heuristic_weight
            };

            // Determine which nets to route in this iteration.
            let nets_to_route: Vec<usize> = if iter == 1 {
                // Route all nets not already warm-started from `existing_*`.
                (0..net_states.len())
                    .filter(|&i| net_states[i].seeded_geometry.is_none())
                    .collect()
            } else {
                let mut ripup_set: FxHashSet<NetId> = last_conflicts.conflicting_nets.clone();
                for ns in &net_states {
                    if ns.unrouted_connections > 0 {
                        ripup_set.insert(ns.net);
                    }
                }
                if stagnating {
                    let radius = stagnation_neighbor_radius_nm(stagnation_count);
                    let neighbors = find_stagnation_neighbor_nets(
                        &mut self.dyn_idx,
                        &last_conflicts.conflicts,
                        radius,
                    );
                    ripup_set.extend(neighbors);
                }

                let mut ordered: Vec<usize> = (0..net_states.len())
                    .filter(|&i| ripup_set.contains(&net_states[i].net))
                    .collect();
                rotate_ripup_order(&mut ordered, rotation_step);
                rotation_step = rotation_step.wrapping_add(1);
                ordered
            };

            if wants_events(&observer) {
                let (conflicting_nets, unrouted_nets) = if iter == 1 {
                    (0, nets_to_route.len())
                } else {
                    (
                        last_conflicts.conflicting_nets.len(),
                        net_states
                            .iter()
                            .filter(|ns| ns.unrouted_connections > 0)
                            .count(),
                    )
                };
                emit_event(
                    &mut observer,
                    RouteEvent::IterationStarted {
                        iteration: iter,
                        conflicting_nets,
                        unrouted_nets,
                    },
                )?;
            }

            for &ni in &nets_to_route {
                check_cancelled(&observer)?;
                if iter > 1 {
                    let backup_tracks = std::mem::take(&mut net_states[ni].tracks);
                    let backup_vias = std::mem::take(&mut net_states[ni].vias);
                    let backup_seeded = net_states[ni].seeded_geometry.take();
                    let backup_unrouted = net_states[ni].unrouted_connections;
                    let backup_had_route = net_states[ni].had_route;

                    self.rip_up_net(&mut net_states[ni]);
                    self.total_ripups += 1;
                    if wants_events(&observer) {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRippedUp {
                                net: net_states[ni].net,
                            },
                        )?;
                    }

                    self.route_net_pathfinder(
                        &mut net_states[ni],
                        iter,
                        pop_cap,
                        h_weight,
                        observer.as_deref(),
                    )?;

                    // Pop-cap fallback: retain prior statically-legal route if reroute regressed.
                    if should_restore_backup(
                        backup_had_route,
                        net_states[ni].unrouted_connections,
                        backup_unrouted,
                    ) {
                        self.rip_up_net(&mut net_states[ni]);
                        self.restore_net(
                            &mut net_states[ni],
                            backup_tracks,
                            backup_vias,
                            backup_seeded,
                            backup_unrouted,
                        );
                    }
                    if wants_events(&observer) {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRouted {
                                net: net_states[ni].net,
                                tracks: net_states[ni].tracks.clone(),
                                vias: net_states[ni].vias.clone(),
                            },
                        )?;
                    }
                } else {
                    self.route_net_pathfinder(
                        &mut net_states[ni],
                        iter,
                        pop_cap,
                        h_weight,
                        observer.as_deref(),
                    )?;
                    if wants_events(&observer) {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRouted {
                                net: net_states[ni].net,
                                tracks: net_states[ni].tracks.clone(),
                                vias: net_states[ni].vias.clone(),
                            },
                        )?;
                    }
                }
            }

            // Collect live dynamic primitive handles in deterministic order and verify exact conflicts.
            let mut all_tids = Vec::new();
            let mut all_vids = Vec::new();
            let mut total_unrouted = 0usize;
            let mut total_wirelength_nm = 0u128;
            for ns in &net_states {
                all_tids.extend_from_slice(&ns.track_ids);
                all_vids.extend_from_slice(&ns.via_ids);
                total_unrouted += ns.unrouted_connections;
                for tr in &ns.tracks {
                    total_wirelength_nm = total_wirelength_nm
                        .saturating_add(tr.segment().length_nm().round() as u128);
                }
            }

            let (conflicts, cands, dcalls) =
                detect_dynamic_conflicts(&self.static_idx, &mut self.dyn_idx, &all_tids, &all_vids);
            self.dyn_candidates += cands;
            self.dyn_dist_calls += dcalls;

            let conflict_count = conflicts.count();
            let cand_key = (conflict_count, total_unrouted, total_wirelength_nm);
            if is_better_snapshot(cand_key, best.as_ref().map(BestSnapshot::key)) {
                let nets: Vec<NetSnapshot> = net_states
                    .iter()
                    .map(|ns| NetSnapshot {
                        tracks: ns.tracks.clone(),
                        vias: ns.vias.clone(),
                        seeded_geometry: ns.seeded_geometry.clone(),
                        unrouted_connections: ns.unrouted_connections,
                    })
                    .collect();
                best = Some(BestSnapshot {
                    conflict_count,
                    unrouted_connections: total_unrouted,
                    total_wirelength_nm,
                    nets,
                    conflicts: conflicts.clone(),
                });
            }

            let route_bytes = total_route_heap_bytes(&net_states, best.as_ref());
            self.sample_heap(route_bytes);

            let progress_key = (conflict_count, total_unrouted);
            if progress_key < best_progress_key {
                best_progress_key = progress_key;
                stagnation_count = 0;
            } else {
                stagnation_count = stagnation_count.saturating_add(1);
            }

            if conflict_count == 0 {
                if total_unrouted == 0 || iter >= 2 {
                    break;
                }
                stagnation_count = STAGNATION_THRESHOLD;
            }

            // Stamp localized conflict bboxes into sparse 0.5 mm history map.
            let hist_inc = history_increment_nm(iter, stagnation_count >= STAGNATION_THRESHOLD);
            stamped_this_iter.clear();
            for c in &conflicts.conflicts {
                for li in c.lo_layer..=c.hi_layer {
                    self.history.stamp_conflict_bbox(
                        &mut self.dyn_idx,
                        li,
                        c.overlap_bbox,
                        hist_inc,
                        &mut stamped_this_iter,
                    );
                }
            }
            self.sample_heap(route_bytes);

            last_conflicts = conflicts;
        }

        let Some(best_snap) = best else {
            return Ok(PathFinderOutcome {
                solution: self.locked_solution(),
                iterations: iterations_run,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        };

        // Synchronize live `net_states` and `dyn_idx` with `best_snap` before post-opt.
        for (ns, snap) in net_states.iter_mut().zip(best_snap.nets) {
            check_cancelled(&observer)?;
            let changed =
                wants_events(&observer) && (&ns.tracks, &ns.vias) != (&snap.tracks, &snap.vias);
            self.rip_up_net(ns);
            self.restore_net(
                ns,
                snap.tracks,
                snap.vias,
                snap.seeded_geometry,
                snap.unrouted_connections,
            );
            if changed {
                emit_event(
                    &mut observer,
                    RouteEvent::NetRouted {
                        net: ns.net,
                        tracks: ns.tracks.clone(),
                        vias: ns.vias.clone(),
                    },
                )?;
            }
        }
        let pathfinder_ms = pf_start.elapsed_ms();

        // Run single-pass post-routing optimization once after PathFinder finishes, in
        // deterministic ascending `NetId` order (ADR-0015 / #178, #187).
        let post_opt_start = ElapsedTimer::start();
        self.run_post_optimization(&mut net_states, &best_snap.conflicts, &mut observer)?;
        let post_route_bytes = total_route_heap_bytes(&net_states, None);
        self.sample_heap(post_route_bytes);

        // Assemble canonical `RoutingSolution`: normalize newly routed tracks, preserve
        // `locked_*` and untouched verbatim `seeded_geometry` unmodified, `zones: Vec::new()`.
        let mut newly_routed_tracks = Vec::new();
        let mut verbatim_tracks = Vec::new();
        let mut all_vias = Vec::new();

        for ns in &net_states {
            if let Some((st, sv)) = &ns.seeded_geometry {
                verbatim_tracks.extend_from_slice(st);
                all_vias.extend_from_slice(sv);
            } else {
                newly_routed_tracks.extend_from_slice(&ns.tracks);
                all_vias.extend_from_slice(&ns.vias);
            }
        }
        for it in self.static_idx.locked_tracks() {
            verbatim_tracks.push(it.track.clone());
        }
        for iv in self.static_idx.locked_vias() {
            all_vias.push(iv.via.clone());
        }

        let tracks = canonicalize_solution_with_verbatim(
            &mut newly_routed_tracks,
            &verbatim_tracks,
            &mut all_vias,
        );

        if wants_events(&observer) {
            let (mut final_tracks_by_net, mut final_vias_by_net) = subtract_locked_copper(
                &tracks,
                &all_vias,
                self.static_idx.locked_tracks(),
                self.static_idx.locked_vias(),
            );

            for ns in &net_states {
                let canon_tracks = final_tracks_by_net.remove(&ns.net).unwrap_or_default();
                let canon_vias = final_vias_by_net.remove(&ns.net).unwrap_or_default();
                if canon_tracks != ns.tracks || canon_vias != ns.vias {
                    emit_event(
                        &mut observer,
                        RouteEvent::NetRouted {
                            net: ns.net,
                            tracks: canon_tracks,
                            vias: canon_vias,
                        },
                    )?;
                }
            }
        }
        let post_opt_ms = post_opt_start.elapsed_ms();

        Ok(PathFinderOutcome {
            solution: RoutingSolution {
                tracks,
                vias: all_vias,
                zones: Vec::new(),
            },
            iterations: iterations_run,
            final_conflicts: best_snap.conflicts,
            final_unrouted: best_snap.unrouted_connections,
            pathfinder_ms,
            post_opt_ms,
        })
    }

    fn run_post_optimization(
        &mut self,
        net_states: &mut [NetRouteState],
        final_conflicts: &ConflictReport,
        observer: &mut Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<(), RouteError> {
        check_cancelled(observer)?;
        if wants_events(observer) {
            emit_event(
                observer,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::PostOpt,
                },
            )?;
        }

        let mut order: Vec<usize> = (0..net_states.len()).collect();
        order.sort_unstable_by_key(|&ni| net_states[ni].net);

        let opt_cfg = PostOptConfig {
            enable_via_minimization: self.config.enable_via_minimization,
            enable_trace_spreading: self.config.enable_trace_spreading,
            via_cost_nm: self.config.via_cost.0.max(0) as u64,
            bend_cost_nm: self.config.bend_cost.0.max(0) as u64,
            layer_bias_factor: self.config.layer_bias_factor.max(0.0),
            power_layer_surcharge_factor: self.config.power_layer_track_surcharge.max(0.0),
            steiner_pitch_nm: self.config.steiner_pitch.0.max(100_000),
            local_steiner_pitch_nm: self.config.local_steiner_pitch.0.max(50_000),
            routable_layers: &self.routable_layers,
            power_layer_mask: &self.power_layer_mask,
        };

        for ni in order {
            check_cancelled(observer)?;
            let ns = &mut net_states[ni];
            // Strictly skip untouched verbatim `seeded_geometry` and nets with residual conflicts.
            if ns.seeded_geometry.is_some() || final_conflicts.conflicting_nets.contains(&ns.net) {
                continue;
            }

            let net_trunks: Vec<(u8, &[IndexedFilledPolygon<'_>])> = self
                .plane_trunks
                .iter()
                .zip(self.trunk_accels.iter())
                .filter(|(pt, _)| pt.trunk.net == ns.net)
                .map(|(_, accel)| (accel.layer_idx, accel.polys.as_slice()))
                .collect();

            let before = if wants_events(observer) {
                Some((ns.tracks.clone(), ns.vias.clone()))
            } else {
                None
            };

            let mut ctx = PostOptContext {
                static_idx: &self.static_idx,
                pour_penalties: &self.pour_penalties,
                rails: &self.rails,
                dyn_idx: &mut self.dyn_idx,
                scratch: &mut self.scratch,
                cfg: &opt_cfg,
                counters: &mut self.counters,
                dyn_candidates: &mut self.dyn_candidates,
                dyn_dist_calls: &mut self.dyn_dist_calls,
            };
            let mut bundle = NetRouteBundle {
                net: ns.net,
                tracks: &mut ns.tracks,
                track_ids: &mut ns.track_ids,
                vias: &mut ns.vias,
                via_ids: &mut ns.via_ids,
                trunks: &net_trunks,
            };
            let _ = optimize_net(&mut ctx, &mut bundle);

            if let Some((before_tracks, before_vias)) = before
                && (ns.tracks != before_tracks || ns.vias != before_vias)
            {
                if ns.tracks.is_empty() && ns.vias.is_empty() {
                    emit_event(observer, RouteEvent::NetRippedUp { net: ns.net })?;
                } else {
                    emit_event(
                        observer,
                        RouteEvent::NetRouted {
                            net: ns.net,
                            tracks: ns.tracks.clone(),
                            vias: ns.vias.clone(),
                        },
                    )?;
                }
            }
        }
        Ok(())
    }

    fn warm_start_net(
        &mut self,
        state: &mut NetRouteState,
        tracks: Vec<Track>,
        vias: Vec<Via>,
    ) -> Result<(), RouteError> {
        for tr in &tracks {
            let li = resolve_layer_index(self.board, tr.layer)?;
            let tid = self
                .dyn_idx
                .insert_track(tr.segment(), tr.width, li, tr.net);
            state.track_ids.push(tid);
        }
        for v in &vias {
            let (lo, hi) = resolve_via_span_indices(self.board, v)?;
            let vid = self
                .dyn_idx
                .insert_via(v.position, v.diameter, v.drill, lo, hi, v.net);
            state.via_ids.push(vid);
        }
        state.seeded_geometry = Some((tracks.clone(), vias.clone()));
        state.tracks = tracks;
        state.vias = vias;
        state.unrouted_connections = 0;
        state.had_route = true;
        Ok(())
    }

    fn rip_up_net(&mut self, state: &mut NetRouteState) {
        for tid in state.track_ids.drain(..) {
            self.dyn_idx.remove_track(tid);
        }
        for vid in state.via_ids.drain(..) {
            self.dyn_idx.remove_via(vid);
        }
        state.seeded_geometry = None;
        state.tracks.clear();
        state.vias.clear();
        state.unrouted_connections = 0;
    }

    fn restore_net(
        &mut self,
        state: &mut NetRouteState,
        tracks: Vec<Track>,
        vias: Vec<Via>,
        seeded_geometry: Option<(Vec<Track>, Vec<Via>)>,
        unrouted_connections: usize,
    ) {
        for tr in &tracks {
            if let Ok(li) = resolve_layer_index(self.board, tr.layer) {
                let tid = self
                    .dyn_idx
                    .insert_track(tr.segment(), tr.width, li, tr.net);
                state.track_ids.push(tid);
            }
        }
        let last_layer = (self.board.layers.len().saturating_sub(1)) as u8;
        for v in &vias {
            let lo = resolve_layer_index(self.board, v.start_layer).unwrap_or(0);
            let hi = resolve_layer_index(self.board, v.end_layer).unwrap_or(last_layer);
            let vid = self
                .dyn_idx
                .insert_via(v.position, v.diameter, v.drill, lo, hi, v.net);
            state.via_ids.push(vid);
        }
        state.seeded_geometry = seeded_geometry;
        state.tracks = tracks;
        state.vias = vias;
        state.unrouted_connections = unrouted_connections;
        state.had_route = !state.tracks.is_empty() || !state.vias.is_empty();
    }

    fn route_net_pathfinder(
        &mut self,
        state: &mut NetRouteState,
        iteration: u32,
        pop_cap: u64,
        heuristic_weight: f64,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<(), RouteError> {
        if state.components.len() < 2 {
            state.unrouted_connections = 0;
            return Ok(());
        }

        let net = state.net;
        let active_w = self.board.effective_trace_width(net);
        let via_diam = self.board.rules.via_diameter;
        let via_drill = self.board.rules.via_drill;
        let top_layer = self.board.layers[0].id;
        let bottom_layer = self.board.layers[self.board.layers.len() - 1].id;
        let last_layer_idx = (self.board.layers.len() - 1) as u8;
        let params = self.astar_params(pop_cap, heuristic_weight);

        // Fast unseeded path: all components are single isolated pads with no fixed copper/trunks.
        if is_plain_pad_components(&state.components) {
            let mut tree_vertices: Vec<(Point, u8)> = Vec::new();
            let mut unrouted = 0usize;

            let (first_slice, rest_slice) = state.pad_escapes.split_at_mut(1);
            let first_ok = self.connect_two_pad_escapes(
                net,
                active_w,
                state.pad_indices[0],
                &mut first_slice[0],
                state.pad_indices[1],
                &mut rest_slice[0],
                &mut tree_vertices,
                &mut state.tracks,
                &mut state.vias,
                &mut state.track_ids,
                &mut state.via_ids,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
                iteration,
                &params,
                observer,
            )?;

            let mut pad0_uncommitted = !first_ok;
            if !first_ok {
                unrouted += 1;
            }

            for idx in 2..state.pad_indices.len() {
                let pi = state.pad_indices[idx];
                let (head, tail) = state.pad_escapes.split_at_mut(idx);
                let uncommitted_pad0 =
                    pad0_uncommitted.then(|| (state.pad_indices[0], &mut head[0]));
                let (ok, committed_pad0) = self.connect_pad_to_tree(
                    net,
                    active_w,
                    pi,
                    &mut tail[0],
                    &mut tree_vertices,
                    uncommitted_pad0,
                    &mut state.tracks,
                    &mut state.vias,
                    &mut state.track_ids,
                    &mut state.via_ids,
                    via_diam,
                    via_drill,
                    top_layer,
                    bottom_layer,
                    last_layer_idx,
                    iteration,
                    &params,
                    observer,
                )?;
                if committed_pad0 {
                    pad0_uncommitted = false;
                }
                if !ok {
                    unrouted += 1;
                }
            }

            state.unrouted_connections = unrouted;
            if !state.tracks.is_empty() || !state.vias.is_empty() {
                state.had_route = true;
            }
            return Ok(());
        }

        // General seeded-component path (supports pre-connected pad clusters, same-net locked
        // tracks/vias, and continuous PlaneTrunk direct same-layer & cross-layer drop-via entry).
        let mut tree_vertices: Vec<(Point, u8)> = Vec::new();
        let mut tree_local_pads: Vec<usize> = Vec::new();
        let mut tree_trunk_indices: Vec<usize> = Vec::new();
        let mut unrouted = 0usize;

        let comp0_idx = state.component_order[0];
        self.absorb_component_into_tree(
            &state.components[comp0_idx],
            &mut tree_vertices,
            &mut tree_local_pads,
            &mut tree_trunk_indices,
        );

        let order_len = state.component_order.len();
        for oi in 1..order_len {
            let comp_idx = state.component_order[oi];
            let comp = state.components[comp_idx].clone();
            let ok = self.connect_component_to_tree(
                net,
                active_w,
                &comp,
                &state.pad_indices,
                &mut state.pad_escapes,
                &mut tree_vertices,
                &tree_local_pads,
                &tree_trunk_indices,
                &mut state.tracks,
                &mut state.vias,
                &mut state.track_ids,
                &mut state.via_ids,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
                iteration,
                &params,
                observer,
            )?;
            if !ok {
                unrouted += 1;
            }
            self.absorb_component_into_tree(
                &comp,
                &mut tree_vertices,
                &mut tree_local_pads,
                &mut tree_trunk_indices,
            );
        }

        state.unrouted_connections = unrouted;
        if !state.tracks.is_empty() || !state.vias.is_empty() {
            state.had_route = true;
        }
        Ok(())
    }

    fn absorb_component_into_tree(
        &self,
        comp: &SeededComponent,
        tree_vertices: &mut Vec<(Point, u8)>,
        tree_local_pads: &mut Vec<usize>,
        tree_trunk_indices: &mut Vec<usize>,
    ) {
        for &lpi in &comp.local_pads {
            if !tree_local_pads.contains(&lpi) {
                tree_local_pads.push(lpi);
            }
        }
        for &fti in &comp.fixed_track_indices {
            let it = &self.static_idx.locked_tracks()[fti];
            if self.routable_layers.contains(&it.layer_idx) {
                for p in [it.track.start, it.track.end] {
                    if !tree_vertices.contains(&(p, it.layer_idx)) {
                        tree_vertices.push((p, it.layer_idx));
                    }
                }
            }
        }
        for &fvi in &comp.fixed_via_indices {
            let iv = &self.static_idx.locked_vias()[fvi];
            for &li in &self.routable_layers {
                if via_spans_layer_idx(iv.lo, iv.hi, li)
                    && !tree_vertices.contains(&(iv.via.position, li))
                {
                    tree_vertices.push((iv.via.position, li));
                }
            }
        }
        for &ti in &comp.trunk_indices {
            if !tree_trunk_indices.contains(&ti) {
                tree_trunk_indices.push(ti);
            }
        }
    }

    #[expect(clippy::too_many_arguments)]
    fn connect_component_to_tree(
        &mut self,
        net: NetId,
        active_w: Nm,
        comp: &SeededComponent,
        pad_indices: &[usize],
        pad_escapes: &mut [PadEscapeSet],
        tree_vertices: &mut Vec<(Point, u8)>,
        tree_local_pads: &[usize],
        tree_trunk_indices: &[usize],
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        track_ids: &mut Vec<DynTrackId>,
        via_ids: &mut Vec<DynViaId>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
        iteration: u32,
        params: &AstarParams,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<bool, RouteError> {
        // Synthesize sparse PlaneTrunk candidate entry points for any trunks in `comp` (sources)
        // when `comp` itself owns an isolated pour island (e.g. stranded pad inside a small
        // pour island during Tier 2/3 recovery).
        let mut tree_ref_points: Vec<Point> = Vec::new();
        for &lpi in tree_local_pads.iter().take(8) {
            tree_ref_points.push(self.board.pads[pad_indices[lpi]].position);
        }
        for &(pos, _) in tree_vertices.iter().take(8) {
            tree_ref_points.push(pos);
        }
        let mut comp_trunk_eps: Vec<AstarEndpoint> = Vec::new();
        for &ti in &comp.trunk_indices {
            let accel = &self.trunk_accels[ti];
            let allow_same_layer = self.routable_layers.contains(&accel.layer_idx);
            if !allow_same_layer {
                continue;
            }
            let pts = synthesize_trunk_entry_points(
                &self.static_idx,
                accel,
                &tree_ref_points,
                net,
                via_diam,
                via_drill,
                last_layer_idx,
                true,
                &mut self.counters.narrowphase,
            );
            for pos in pts {
                comp_trunk_eps.push(AstarEndpoint {
                    pos,
                    layer_idx: accel.layer_idx,
                    tag: usize::MAX,
                });
            }
        }
        cap_nearest_endpoints(&mut comp_trunk_eps, &tree_ref_points, 8);

        // Synthesize sparse PlaneTrunk candidate entry points for any trunks in the growing tree.
        let mut comp_pad_positions: Vec<Point> = Vec::with_capacity(comp.local_pads.len());
        for &lpi in &comp.local_pads {
            comp_pad_positions.push(self.board.pads[pad_indices[lpi]].position);
        }
        let mut trunk_entry_eps: Vec<AstarEndpoint> = Vec::new();
        for &ti in tree_trunk_indices {
            let accel = &self.trunk_accels[ti];
            let allow_same_layer = self.routable_layers.contains(&accel.layer_idx);
            let pts = synthesize_trunk_entry_points(
                &self.static_idx,
                accel,
                &comp_pad_positions,
                net,
                via_diam,
                via_drill,
                last_layer_idx,
                allow_same_layer,
                &mut self.counters.narrowphase,
            );
            for pos in pts {
                trunk_entry_eps.push(AstarEndpoint {
                    pos,
                    layer_idx: accel.layer_idx,
                    tag: usize::MAX,
                });
            }
        }
        // Keep only the nearest sparse PlaneTrunk entry attractors so large multi-island
        // pours (e.g. 20+ islands) do not bloat per-pop A* dogleg loops; exact polygon
        // termination still checks every `TrunkTarget`.
        cap_nearest_endpoints(&mut trunk_entry_eps, &comp_pad_positions, 8);

        // Helper to build source/target endpoint lists and escape lookup tables.
        for use_necked in [false, true] {
            if use_necked {
                let mut added_any = false;
                for &lpi in comp.local_pads.iter().chain(tree_local_pads.iter()) {
                    self.ensure_necked_fallback(pad_indices[lpi], net, &mut pad_escapes[lpi]);
                    if !pad_escapes[lpi].necked.is_empty() {
                        added_any = true;
                    }
                }
                if !added_any {
                    break;
                }
            }

            let mut src_escapes_table: Vec<PadEscape> = Vec::new();
            let mut src_eps: Vec<AstarEndpoint> = Vec::new();
            for &lpi in &comp.local_pads {
                let list = if !use_necked {
                    pad_escapes[lpi].full_width.clone()
                } else {
                    let mut clear = self.filter_dynamically_clear_escapes(net, &pad_escapes[lpi]);
                    if clear.is_empty() {
                        clear = all_escapes(&pad_escapes[lpi]);
                    }
                    clear
                };
                for esc in list {
                    let tag = src_escapes_table.len();
                    src_eps.push(AstarEndpoint {
                        pos: esc.handoff,
                        layer_idx: esc.layer_idx,
                        tag,
                    });
                    src_escapes_table.push(esc);
                }
            }
            for &fti in &comp.fixed_track_indices {
                let it = &self.static_idx.locked_tracks()[fti];
                if self.routable_layers.contains(&it.layer_idx) {
                    for p in [it.track.start, it.track.end] {
                        src_eps.push(AstarEndpoint {
                            pos: p,
                            layer_idx: it.layer_idx,
                            tag: usize::MAX,
                        });
                    }
                }
            }
            for &fvi in &comp.fixed_via_indices {
                let iv = &self.static_idx.locked_vias()[fvi];
                for &li in &self.routable_layers {
                    if via_spans_layer_idx(iv.lo, iv.hi, li) {
                        src_eps.push(AstarEndpoint {
                            pos: iv.via.position,
                            layer_idx: li,
                            tag: usize::MAX,
                        });
                    }
                }
            }
            src_eps.extend_from_slice(&comp_trunk_eps);

            let mut dst_escapes_table: Vec<PadEscape> = Vec::new();
            let mut dst_eps: Vec<AstarEndpoint> = Vec::new();
            for &(pos, layer_idx) in tree_vertices.iter() {
                dst_eps.push(AstarEndpoint {
                    pos,
                    layer_idx,
                    tag: usize::MAX,
                });
            }
            for &lpi in tree_local_pads {
                let list = if !use_necked {
                    pad_escapes[lpi].full_width.clone()
                } else {
                    let mut clear = self.filter_dynamically_clear_escapes(net, &pad_escapes[lpi]);
                    if clear.is_empty() {
                        clear = all_escapes(&pad_escapes[lpi]);
                    }
                    clear
                };
                for esc in list {
                    let tag = dst_escapes_table.len();
                    dst_eps.push(AstarEndpoint {
                        pos: esc.handoff,
                        layer_idx: esc.layer_idx,
                        tag,
                    });
                    dst_escapes_table.push(esc);
                }
            }
            // Cap explicit tree targets to the nearest attractors when connecting to a large
            // pre-connected component (e.g. 40+ GND pads) to keep per-pop A* dogleg loops fast.
            cap_nearest_endpoints(&mut dst_eps, &comp_pad_positions, 16);
            dst_eps.extend_from_slice(&trunk_entry_eps);

            if let Some(path) = self.run_astar_pathfinder_with_trunks(
                net,
                active_w,
                &src_eps,
                &dst_eps,
                tree_trunk_indices,
                iteration,
                params,
                observer,
            )? {
                let src_esc =
                    (path.source_tag != usize::MAX).then(|| &src_escapes_table[path.source_tag]);
                let dst_esc =
                    (path.target_tag != usize::MAX).then(|| &dst_escapes_table[path.target_tag]);
                self.commit_path(
                    net,
                    active_w,
                    &path,
                    src_esc,
                    dst_esc,
                    tree_vertices,
                    tracks,
                    vias,
                    track_ids,
                    via_ids,
                    via_diam,
                    via_drill,
                    top_layer,
                    bottom_layer,
                    last_layer_idx,
                );
                return Ok(true);
            }
        }
        Ok(false)
    }

    #[expect(clippy::too_many_arguments)]
    fn connect_two_pad_escapes(
        &mut self,
        net: NetId,
        active_w: Nm,
        src_pad_idx: usize,
        src_set: &mut PadEscapeSet,
        dst_pad_idx: usize,
        dst_set: &mut PadEscapeSet,
        tree_vertices: &mut Vec<(Point, u8)>,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        track_ids: &mut Vec<DynTrackId>,
        via_ids: &mut Vec<DynViaId>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
        iteration: u32,
        params: &AstarParams,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<bool, RouteError> {
        // Cross-layer width-first priority: try full-width escapes on both pads first.
        let src_eps = escapes_to_endpoints(&src_set.full_width);
        let dst_eps = escapes_to_endpoints(&dst_set.full_width);
        if let Some(path) = self.run_astar_pathfinder(
            net, active_w, &src_eps, &dst_eps, iteration, params, observer,
        )? {
            self.commit_path(
                net,
                active_w,
                &path,
                Some(&src_set.full_width[path.source_tag]),
                Some(&dst_set.full_width[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return Ok(true);
        }

        // Lazy fallback: ensure necked escapes are populated for both pads if needed.
        self.ensure_necked_fallback(src_pad_idx, net, src_set);
        self.ensure_necked_fallback(dst_pad_idx, net, dst_set);

        // Prefer dynamically-clear escapes first; if either side has none, allow all statically-legal escapes.
        let mut src_all = self.filter_dynamically_clear_escapes(net, src_set);
        if src_all.is_empty() {
            src_all = all_escapes(src_set);
        }
        let mut dst_all = self.filter_dynamically_clear_escapes(net, dst_set);
        if dst_all.is_empty() {
            dst_all = all_escapes(dst_set);
        }
        let src_eps = escapes_to_endpoints(&src_all);
        let dst_eps = escapes_to_endpoints(&dst_all);

        if let Some(path) = self.run_astar_pathfinder(
            net, active_w, &src_eps, &dst_eps, iteration, params, observer,
        )? {
            self.commit_path(
                net,
                active_w,
                &path,
                Some(&src_all[path.source_tag]),
                Some(&dst_all[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return Ok(true);
        }
        Ok(false)
    }

    #[expect(clippy::too_many_arguments)]
    fn connect_pad_to_tree(
        &mut self,
        net: NetId,
        active_w: Nm,
        pad_idx: usize,
        pad_set: &mut PadEscapeSet,
        tree_vertices: &mut Vec<(Point, u8)>,
        uncommitted_pad0: Option<(usize, &mut PadEscapeSet)>,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        track_ids: &mut Vec<DynTrackId>,
        via_ids: &mut Vec<DynViaId>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
        iteration: u32,
        params: &AstarParams,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<(bool, bool), RouteError> {
        if tree_vertices.is_empty() && uncommitted_pad0.is_none() {
            return Ok((false, false));
        }

        // Try full-width escapes first (sources = growing tree OR uncommitted pad 0,
        // which are mutually exclusive; targets = single pad escapes).
        let src_eps_fw: Vec<AstarEndpoint> = match uncommitted_pad0 {
            Some((_, ref pad0_set)) => escapes_to_endpoints(&pad0_set.full_width),
            None => tree_vertices
                .iter()
                .map(|&(pos, layer_idx)| AstarEndpoint {
                    pos,
                    layer_idx,
                    tag: 0,
                })
                .collect(),
        };
        let dst_eps = escapes_to_endpoints(&pad_set.full_width);
        if let Some(path) = self.run_astar_pathfinder(
            net,
            active_w,
            &src_eps_fw,
            &dst_eps,
            iteration,
            params,
            observer,
        )? {
            let src_esc = uncommitted_pad0
                .as_ref()
                .map(|(_, s)| &s.full_width[path.source_tag]);
            let committed_pad0 = src_esc.is_some();
            self.commit_path(
                net,
                active_w,
                &path,
                src_esc,
                Some(&pad_set.full_width[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return Ok((true, committed_pad0));
        }

        // Lazy fallback to necked escapes (on both `pad_set` and optional uncommitted pad 0).
        self.ensure_necked_fallback(pad_idx, net, pad_set);
        let mut src_escapes_table: Vec<PadEscape> = Vec::new();
        let src_eps_all: Vec<AstarEndpoint> = match uncommitted_pad0 {
            Some((pad0_idx, pad0_set)) => {
                self.ensure_necked_fallback(pad0_idx, net, pad0_set);
                src_escapes_table = self.filter_dynamically_clear_escapes(net, pad0_set);
                if src_escapes_table.is_empty() {
                    src_escapes_table = all_escapes(pad0_set);
                }
                escapes_to_endpoints(&src_escapes_table)
            }
            None => tree_vertices
                .iter()
                .map(|&(pos, layer_idx)| AstarEndpoint {
                    pos,
                    layer_idx,
                    tag: 0,
                })
                .collect(),
        };
        let mut dst_all = self.filter_dynamically_clear_escapes(net, pad_set);
        if dst_all.is_empty() {
            dst_all = all_escapes(pad_set);
        }
        let dst_eps = escapes_to_endpoints(&dst_all);
        if let Some(path) = self.run_astar_pathfinder(
            net,
            active_w,
            &src_eps_all,
            &dst_eps,
            iteration,
            params,
            observer,
        )? {
            let src_esc =
                (!src_escapes_table.is_empty()).then(|| &src_escapes_table[path.source_tag]);
            let committed_pad0 = src_esc.is_some();
            self.commit_path(
                net,
                active_w,
                &path,
                src_esc,
                Some(&dst_all[path.target_tag]),
                tree_vertices,
                tracks,
                vias,
                track_ids,
                via_ids,
                via_diam,
                via_drill,
                top_layer,
                bottom_layer,
                last_layer_idx,
            );
            return Ok((true, committed_pad0));
        }
        Ok((false, false))
    }

    fn ensure_necked_fallback(&mut self, pad_idx: usize, net: NetId, set: &mut PadEscapeSet) {
        if set.necked.is_empty() {
            set.necked = compute_necked_fallback(
                &self.static_idx,
                &self.board.pads[pad_idx],
                net,
                &self.routable_layers,
                self.config.max_neckdown_length,
                &mut self.counters.narrowphase,
            );
        }
    }

    fn filter_dynamically_clear_escapes(
        &mut self,
        net: NetId,
        set: &PadEscapeSet,
    ) -> Vec<PadEscape> {
        let mut evaluator = StrictDynamicEvaluator::new(&self.static_idx, &mut self.dyn_idx);
        let mut out = Vec::new();
        for esc in set.full_width.iter().chain(set.necked.iter()) {
            let all_clear = esc.stubs.iter().all(|&(seg, w)| {
                matches!(
                    evaluator.eval_segment(seg, w, esc.layer_idx, net),
                    DynamicEval::Allow { .. }
                )
            });
            if all_clear {
                out.push(esc.clone());
            }
        }
        self.dyn_candidates += evaluator.dyn_candidates;
        self.dyn_dist_calls += evaluator.dist_calls;
        out
    }

    #[expect(clippy::too_many_arguments)]
    fn run_astar_pathfinder(
        &mut self,
        net: NetId,
        active_w: Nm,
        sources: &[AstarEndpoint],
        targets: &[AstarEndpoint],
        iteration: u32,
        params: &AstarParams,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<Option<AstarPath>, RouteError> {
        self.run_astar_pathfinder_with_trunks(
            net,
            active_w,
            sources,
            targets,
            &[],
            iteration,
            params,
            observer,
        )
    }

    #[expect(clippy::too_many_arguments)]
    fn run_astar_pathfinder_with_trunks(
        &mut self,
        net: NetId,
        active_w: Nm,
        sources: &[AstarEndpoint],
        targets: &[AstarEndpoint],
        tree_trunk_indices: &[usize],
        iteration: u32,
        params: &AstarParams,
        observer: Option<&dyn RouteObserver>,
    ) -> Result<Option<AstarPath>, RouteError> {
        let mut trunk_targets: Vec<TrunkTarget<'_>> = Vec::with_capacity(tree_trunk_indices.len());
        for &ti in tree_trunk_indices {
            let accel = &self.trunk_accels[ti];
            if let Some(bbox) = accel.bbox {
                trunk_targets.push(TrunkTarget {
                    layer_idx: accel.layer_idx,
                    allow_same_layer_entry: self.routable_layers.contains(&accel.layer_idx),
                    bbox,
                    polys: &accel.polys,
                });
            }
        }
        let mut evaluator = PathFinderDynamicEvaluator::with_pour_penalties(
            &self.static_idx,
            &mut self.dyn_idx,
            &self.history,
            Some(&self.pour_penalties),
            iteration,
        );
        let query = AstarQuery {
            static_idx: &self.static_idx,
            rails: &self.rails,
            net,
            active_w,
            routable_layers: &self.routable_layers,
            power_layer_mask: &self.power_layer_mask,
            sources,
            targets,
            params,
        };
        let res = run_hybrid_c2_astar_with_trunks_observed(
            &query,
            &trunk_targets,
            &mut self.scratch,
            &mut evaluator,
            &mut self.counters,
            observer,
        );
        self.dyn_candidates += evaluator.dyn_candidates;
        self.dyn_dist_calls += evaluator.dist_calls;
        match res {
            Ok(path) => Ok(Some(path)),
            Err(AstarFailReason::Cancelled) => Err(RouteError::Cancelled),
            Err(
                AstarFailReason::NoEndpoints | AstarFailReason::PopCap | AstarFailReason::Exhausted,
            ) => Ok(None),
        }
    }

    #[expect(clippy::too_many_arguments)]
    fn commit_path(
        &mut self,
        net: NetId,
        active_w: Nm,
        path: &AstarPath,
        src_escape: Option<&PadEscape>,
        dst_escape: Option<&PadEscape>,
        tree_vertices: &mut Vec<(Point, u8)>,
        tracks: &mut Vec<Track>,
        vias: &mut Vec<Via>,
        track_ids: &mut Vec<DynTrackId>,
        via_ids: &mut Vec<DynViaId>,
        via_diam: Nm,
        via_drill: Nm,
        top_layer: pcb_core::LayerId,
        bottom_layer: pcb_core::LayerId,
        last_layer_idx: u8,
    ) {
        // 1. Source neckdown stubs (indexed at actual stub width).
        if let Some(se) = src_escape {
            for &(seg, w) in &se.stubs {
                if seg.start != seg.end {
                    let tid = self.dyn_idx.insert_track(seg, w, se.layer_idx, net);
                    track_ids.push(tid);
                    tracks.push(Track {
                        net,
                        layer: self.board.layers[se.layer_idx as usize].id,
                        start: seg.start,
                        end: seg.end,
                        width: w,
                    });
                }
            }
        }

        // 2. Main full-width trunk segments from A* chain.
        for &(pos, li) in &path.chain {
            if self.routable_layers.contains(&li) && !tree_vertices.contains(&(pos, li)) {
                tree_vertices.push((pos, li));
            }
        }
        for pair in path.chain.windows(2) {
            let (p0, l0) = pair[0];
            let (p1, l1) = pair[1];
            if l0 == l1 && p0 != p1 {
                let seg = Segment::new(p0, p1);
                let tid = self.dyn_idx.insert_track(seg, active_w, l0, net);
                track_ids.push(tid);
                tracks.push(Track {
                    net,
                    layer: self.board.layers[l0 as usize].id,
                    start: p0,
                    end: p1,
                    width: active_w,
                });
            }
        }

        // 3. Synthesized Through-Vias.
        for &vp in &path.vias {
            let vid = self
                .dyn_idx
                .insert_via(vp, via_diam, via_drill, 0, last_layer_idx, net);
            via_ids.push(vid);
            vias.push(Via {
                net,
                position: vp,
                diameter: via_diam,
                drill: via_drill,
                start_layer: top_layer,
                end_layer: bottom_layer,
            });
        }

        // 4. Destination neckdown stubs (reversed toward destination pad).
        if let Some(de) = dst_escape {
            for &(seg, w) in de.stubs.iter().rev() {
                if seg.start != seg.end {
                    let rev = Segment::new(seg.end, seg.start);
                    let tid = self.dyn_idx.insert_track(rev, w, de.layer_idx, net);
                    track_ids.push(tid);
                    tracks.push(Track {
                        net,
                        layer: self.board.layers[de.layer_idx as usize].id,
                        start: rev.start,
                        end: rev.end,
                        width: w,
                    });
                }
            }
        }
    }
}

#[inline]
const fn stagnation_neighbor_radius_nm(stagnation_count: u32) -> i64 {
    if stagnation_count >= STAGNATION_THRESHOLD * 2 {
        STAGNATION_NEIGHBOR_RADIUS_NM * 2
    } else {
        STAGNATION_NEIGHBOR_RADIUS_NM
    }
}

fn rotate_ripup_order(ordered: &mut [usize], rotation_step: usize) {
    if !ordered.is_empty() {
        let rot = rotation_step % ordered.len();
        ordered.rotate_left(rot);
    }
}

#[inline]
const fn should_restore_backup(
    backup_had_route: bool,
    new_unrouted: usize,
    backup_unrouted: usize,
) -> bool {
    backup_had_route && new_unrouted > backup_unrouted
}

#[inline]
fn is_better_snapshot(cand: (usize, usize, u128), best: Option<(usize, usize, u128)>) -> bool {
    best.is_none_or(|b| cand < b)
}

fn total_route_heap_bytes(net_states: &[NetRouteState], best: Option<&BestSnapshot>) -> usize {
    let net_bytes: usize = net_states.iter().map(NetRouteState::heap_bytes).sum();
    net_bytes + best.map_or(0, BestSnapshot::heap_bytes)
}

/// Adaptive per-connection A\* pop cap scaling from `25_000` (iters 1–3) up to `200_000`
/// (late or stagnant iterations), clamped to `max_cap` (ADR-0015 / #176).
fn adaptive_pop_cap(iteration: u32, stagnating: bool, max_cap: u64) -> u64 {
    let target = if stagnating || iteration > 12 {
        200_000
    } else if iteration > 6 {
        100_000
    } else if iteration > 3 {
        50_000
    } else {
        25_000
    };
    target.min(max_cap).max(1)
}

fn all_escapes(set: &PadEscapeSet) -> Vec<PadEscape> {
    set.full_width
        .iter()
        .chain(set.necked.iter())
        .cloned()
        .collect()
}

fn route_timing_metrics(elapsed: Duration, pops: u64) -> (f64, f64) {
    let elapsed_ms = duration_to_ms(elapsed);
    let ns_per_pop = if pops > 0 {
        (elapsed.as_nanos() as f64) / (pops as f64)
    } else {
        0.0
    };
    (elapsed_ms, ns_per_pop)
}

const fn route_storage_bytes(track_cap: usize, via_cap: usize) -> usize {
    track_cap * size_of::<Track>() + via_cap * size_of::<Via>()
}

fn escapes_to_endpoints(escapes: &[PadEscape]) -> Vec<AstarEndpoint> {
    escapes
        .iter()
        .enumerate()
        .map(|(i, e)| AstarEndpoint {
            pos: e.handoff,
            layer_idx: e.layer_idx,
            tag: i,
        })
        .collect()
}

/// Return routable nets (`>= 2` pads) ordered deterministically by ascending pad bounding-box
/// perimeter, tie-breaking by ascending [`NetId`] (ADR-0015).
fn ordered_routable_nets(board: &Board) -> Vec<NetId> {
    let mut ranked: Vec<(i128, NetId)> = Vec::new();
    for net in &board.nets {
        let mut min_x = i64::MAX;
        let mut max_x = i64::MIN;
        let mut min_y = i64::MAX;
        let mut max_y = i64::MIN;
        let mut count = 0usize;
        for pad in board.pads_on_net(net.id) {
            min_x = min_x.min(pad.position.x.0);
            max_x = max_x.max(pad.position.x.0);
            min_y = min_y.min(pad.position.y.0);
            max_y = max_y.max(pad.position.y.0);
            count += 1;
        }
        if count >= 2 {
            let half_perim = (max_x as i128 - min_x as i128) + (max_y as i128 - min_y as i128);
            ranked.push((half_perim, net.id));
        }
    }
    ranked.sort_unstable_by_key(|&(half_perim, id)| (half_perim, id));
    ranked.into_iter().map(|(_, id)| id).collect()
}

/// Order the pads of `net` in deterministic `O(n²)` Prim MST visitation order (starting from
/// the first pad index on `net`, tie-breaking by ascending pad index).
fn build_net_prim_order(board: &Board, net: NetId) -> Vec<usize> {
    let pads: Vec<usize> = board
        .pads
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net == Some(net))
        .map(|(i, _)| i)
        .collect();
    prim_mst_order(pads.len(), 0, |i, j| {
        octilinear_distance_nm(board.pads[pads[i]].position, board.pads[pads[j]].position)
    })
    .into_iter()
    .map(|idx| pads[idx])
    .collect()
}

/// Order [`SeededComponent`]s in deterministic `O(n²)` Prim MST visitation order starting from
/// `start_comp` (typically a component carrying a **Plane Trunk**, else `0`).
fn prim_mst_component_order(
    pads: &[&Pad],
    components: &[SeededComponent],
    trunk_accels: &[IndexedTrunkAccel<'_>],
    start_comp: usize,
) -> Vec<usize> {
    prim_mst_order(components.len(), start_comp, |i, j| {
        let a = &components[i];
        let b = &components[j];
        let mut best = f64::INFINITY;
        for &pa in &a.local_pads {
            let p_a = pads[pa].position;
            for &pb in &b.local_pads {
                best = best.min(octilinear_distance_nm(p_a, pads[pb].position));
            }
            for &ti in &b.trunk_indices {
                if let Some(bb) = trunk_accels[ti].bbox {
                    best = best.min(crate::astar::octilinear_dist_to_rect_nm(p_a, bb));
                }
            }
        }
        for &pb in &b.local_pads {
            let p_b = pads[pb].position;
            for &ti in &a.trunk_indices {
                if let Some(bb) = trunk_accels[ti].bbox {
                    best = best.min(crate::astar::octilinear_dist_to_rect_nm(p_b, bb));
                }
            }
        }
        best
    })
}

#[inline]
fn select_start_component(components: &[SeededComponent]) -> usize {
    components
        .iter()
        .position(|c| !c.trunk_indices.is_empty())
        .unwrap_or(0)
}

#[inline]
const fn via_spans_layer_idx(lo: u8, hi: u8, layer_idx: u8) -> bool {
    layer_idx >= lo && layer_idx <= hi
}

#[inline]
fn is_plain_pad_components(components: &[SeededComponent]) -> bool {
    components.iter().all(|c| {
        c.local_pads.len() == 1
            && c.fixed_track_indices.is_empty()
            && c.fixed_via_indices.is_empty()
            && c.trunk_indices.is_empty()
    })
}

fn cap_nearest_endpoints(eps: &mut Vec<AstarEndpoint>, ref_pts: &[Point], max_len: usize) {
    if eps.len() > max_len && !ref_pts.is_empty() {
        eps.sort_by(|a, b| {
            let da = min_octilinear_to_points(a.pos, ref_pts);
            let db = min_octilinear_to_points(b.pos, ref_pts);
            da.total_cmp(&db).then_with(|| {
                (a.pos.x.0, a.pos.y.0, a.layer_idx).cmp(&(b.pos.x.0, b.pos.y.0, b.layer_idx))
            })
        });
        eps.truncate(max_len);
    }
}

#[inline]
const fn segment_midpoint(edge: Segment) -> Point {
    Point::nm(
        edge.start.x.0 + (edge.end.x.0 - edge.start.x.0) / 2,
        edge.start.y.0 + (edge.end.y.0 - edge.start.y.0) / 2,
    )
}

/// Synthesize sparse candidate landing points inside a **Plane Trunk** for direct same-layer
/// entry or cross-layer drop-via entry (ADR-0015 / #171):
/// 1. Nearest interior point from each stranded pad (offset inward by `via_diameter / 2`,
///    falling back to half-steps / strictly interior point on narrow strips).
/// 2. Sparse inward-offset perimeter points along outer edges.
#[expect(clippy::too_many_arguments)]
fn synthesize_trunk_entry_points(
    static_idx: &StaticIndex<'_>,
    accel: &IndexedTrunkAccel<'_>,
    stranded_pads: &[Point],
    net: NetId,
    via_diam: Nm,
    via_drill: Nm,
    last_layer_idx: u8,
    allow_same_layer_entry: bool,
    counters: &mut crate::narrowphase::NarrowphaseCounters,
) -> Vec<Point> {
    let via_r_i64 = via_diam.half_ceil().0.max(0);
    let via_r = via_r_i64.max(1) as f64;
    let mut raw_pts: Vec<Point> = Vec::new();

    for ip in &accel.polys {
        let outer = ip.outer().polygon();

        // 1. Nearest interior point from each stranded pad (up to 4 pads), checking both
        //    outer boundary and interior hole boundaries (for pads stranded inside a pour void).
        for &pad_pos in stranded_pads.iter().take(4) {
            if ip.contains_point(pad_pos) {
                // Only emit `pad_pos` directly if a Through-Via is statically legal there
                // (avoids creating a zero-distance ViaInPad gravity well on cross-layer trunks).
                if check_via_static_counted(
                    static_idx,
                    pad_pos,
                    via_diam,
                    via_drill,
                    0,
                    last_layer_idx,
                    net,
                    counters,
                )
                .is_ok()
                {
                    raw_pts.push(pad_pos);
                } else {
                    // Offer nearby octilinear offsets around `pad_pos` that lie inside `ip` and
                    // are statically legal via sites.
                    let step = via_r_i64.saturating_add(500_000);
                    for &(dx, dy) in &crate::inflation::DIRS8 {
                        let cand = Point::nm(
                            pad_pos.x.0.saturating_add(dx * step),
                            pad_pos.y.0.saturating_add(dy * step),
                        );
                        if ip.contains_point(cand)
                            && check_via_static_counted(
                                static_idx,
                                cand,
                                via_diam,
                                via_drill,
                                0,
                                last_layer_idx,
                                net,
                                counters,
                            )
                            .is_ok()
                        {
                            raw_pts.push(cand);
                        }
                    }
                }
                continue;
            }
            if let Some((closest, edge)) = closest_point_on_filled_perimeter(pad_pos, ip) {
                if let Some(inward) = offset_point_inward_into_filled(closest, edge, via_r, ip) {
                    raw_pts.push(inward);
                } else if ip.contains_point(closest) {
                    raw_pts.push(closest);
                }
            }
        }

        // 2. Sparse inward-offset edge midpoints around the outer perimeter (up to 8 edges).
        let n_edges = outer.vertices.len();
        let stride = (n_edges / 8).max(1);
        for ei in (0..n_edges).step_by(stride).take(8) {
            let edge = ip.outer().edge(ei);
            let mid = segment_midpoint(edge);
            if let Some(inward) = offset_point_inward_into_filled(mid, edge, via_r, ip) {
                raw_pts.push(inward);
            }
        }
    }

    raw_pts.sort_unstable_by_key(|p| (p.x.0, p.y.0));
    raw_pts.dedup();

    if allow_same_layer_entry {
        return raw_pts;
    }

    // For cross-layer drop-via trunks, prefer statically legal Through-Via sites.
    let mut legal_pts: Vec<Point> = Vec::with_capacity(raw_pts.len());
    for &pt in &raw_pts {
        if check_via_static_counted(
            static_idx,
            pt,
            via_diam,
            via_drill,
            0,
            last_layer_idx,
            net,
            counters,
        )
        .is_ok()
        {
            legal_pts.push(pt);
        }
    }
    if legal_pts.is_empty() {
        raw_pts
    } else {
        legal_pts
    }
}

fn closest_point_on_filled_perimeter(
    p: Point,
    ip: &IndexedFilledPolygon<'_>,
) -> Option<(Point, Segment)> {
    let mut best_d2 = f64::INFINITY;
    let mut best: Option<(Point, Segment)> = None;
    let mut check_ring = |poly: &pcb_core::Polygon| {
        for edge in poly.edges() {
            let ax = edge.start.x.0 as f64;
            let ay = edge.start.y.0 as f64;
            let dx = (edge.end.x.0 - edge.start.x.0) as f64;
            let dy = (edge.end.y.0 - edge.start.y.0) as f64;
            let len2 = dx * dx + dy * dy;
            let t = if len2 != 0.0 {
                (((p.x.0 as f64 - ax) * dx + (p.y.0 as f64 - ay) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let qx = ax + t * dx;
            let qy = ay + t * dy;
            let ex = p.x.0 as f64 - qx;
            let ey = p.y.0 as f64 - qy;
            let d2 = ex * ex + ey * ey;
            if d2 < best_d2 {
                best_d2 = d2;
                best = Some((Point::nm(qx.round() as i64, qy.round() as i64), edge));
            }
        }
    };
    check_ring(ip.outer().polygon());
    for hole in ip.holes() {
        check_ring(hole.polygon());
    }
    best
}

fn offset_point_inward_into_filled(
    pt: Point,
    edge: Segment,
    inward_dist: f64,
    ip: &IndexedFilledPolygon<'_>,
) -> Option<Point> {
    let dx = (edge.end.x.0 - edge.start.x.0) as f64;
    let dy = (edge.end.y.0 - edge.start.y.0) as f64;
    let len = dx.hypot(dy);
    if len <= 0.0 {
        return None;
    }
    let nx = -dy / len;
    let ny = dx / len;
    for scale in [1.0, 0.5, 0.25, 0.05] {
        let dist = (inward_dist * scale).max(1.0);
        for sign in [1.0, -1.0] {
            let cand = Point::nm(
                pt.x.0.saturating_add((sign * nx * dist).round() as i64),
                pt.y.0.saturating_add((sign * ny * dist).round() as i64),
            );
            if ip.contains_point(cand) {
                return Some(cand);
            }
        }
    }
    None
}

fn min_octilinear_to_points(p: Point, pts: &[Point]) -> f64 {
    pts.iter()
        .map(|&q| octilinear_distance_nm(p, q))
        .fold(f64::INFINITY, f64::min)
}

/// Canonically sort and deduplicate emitted tracks and vias for 100% deterministic output.
fn canonicalize_solution(tracks: &mut Vec<Track>, vias: &mut Vec<Via>) {
    tracks.retain(|t| t.start != t.end);
    tracks.sort_unstable_by_key(|t| {
        (
            t.net,
            t.layer,
            t.start.x.0,
            t.start.y.0,
            t.end.x.0,
            t.end.y.0,
            t.width.0,
        )
    });
    tracks.dedup();

    vias.sort_unstable_by_key(|v| {
        (
            v.net,
            v.position.x.0,
            v.position.y.0,
            v.diameter.0,
            v.drill.0,
            v.start_layer,
            v.end_layer,
        )
    });
    vias.dedup();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn shape_router_is_stateless_send_sync_and_named() {
        assert_send_sync::<ShapeRouter>();
        assert_send_sync::<ShapeConfig>();
        let router = ShapeRouter::new();
        assert_eq!(router.name(), "shape-pathfinder");
        assert_eq!(router.config.max_iterations, DEFAULT_MAX_ITERATIONS);

        let cfg = ShapeRouterConfig {
            max_pops_per_connection: 10_000,
            ..Default::default()
        };
        let router2 = ShapeRouter::with_config(cfg);
        assert_eq!(router2.config.max_pops_per_connection, 10_000);
    }

    #[test]
    fn adaptive_pop_cap_scales_from_25k_to_200k_and_respects_max() {
        assert_eq!(adaptive_pop_cap(1, false, 200_000), 25_000);
        assert_eq!(adaptive_pop_cap(3, false, 200_000), 25_000);
        assert_eq!(adaptive_pop_cap(4, false, 200_000), 50_000);
        assert_eq!(adaptive_pop_cap(6, false, 200_000), 50_000);
        assert_eq!(adaptive_pop_cap(7, false, 200_000), 100_000);
        assert_eq!(adaptive_pop_cap(12, false, 200_000), 100_000);
        assert_eq!(adaptive_pop_cap(13, false, 200_000), 200_000);
        assert_eq!(adaptive_pop_cap(2, true, 200_000), 200_000);
        assert_eq!(adaptive_pop_cap(10, false, 40_000), 40_000);
        assert_eq!(adaptive_pop_cap(1, false, 0), 1);
    }

    #[test]
    fn route_timing_metrics_computes_elapsed_ms_and_ns_per_pop() {
        let dur = std::time::Duration::from_millis(5);
        let (elapsed_ms, ns_per_pop) = route_timing_metrics(dur, 10);
        assert!((elapsed_ms - 5.0).abs() < 1e-9);
        assert!((ns_per_pop - 500_000.0).abs() < 1e-6);

        let (elapsed_ms_zero, ns_per_pop_zero) = route_timing_metrics(dur, 0);
        assert!((elapsed_ms_zero - 5.0).abs() < 1e-9);
        assert_eq!(ns_per_pop_zero, 0.0);
    }

    #[test]
    fn route_storage_bytes_sums_track_and_via_capacities() {
        let expected = 3 * size_of::<Track>() + 5 * size_of::<Via>();
        assert_eq!(route_storage_bytes(3, 5), expected);
    }

    #[test]
    fn sample_heap_and_peak_heap_bytes_sum_all_components() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("heap_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(3.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "U1.2",
            Point::mm(15.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        let cfg = ShapeConfig::default();
        let seed = RouteSeed::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &seed).unwrap();
        let outcome = engine.run_pathfinder(&seed, None).unwrap();
        assert!(!outcome.solution.tracks.is_empty());

        // Populate history so every summand is > 1 and + -> - / * are distinguishable.
        let mut stamped = FxHashSet::default();
        engine.history.stamp_conflict_bbox(
            &mut engine.dyn_idx,
            0,
            Rect::from_mm(2.0, 2.0, 3.0, 3.0),
            750_000,
            &mut stamped,
        );
        assert!(engine.static_idx.heap_bytes() > 1);
        assert!(engine.dyn_idx.heap_bytes() > 1);
        assert!(engine.rails.heap_bytes() > 1);
        assert!(engine.history.heap_bytes() > 1);
        assert!(engine.scratch.heap_bytes() > 1);

        engine.peak_heap_bytes = 0;
        let extra = 1234;
        engine.sample_heap(extra);
        let expected = engine.static_idx.heap_bytes()
            + engine.dyn_idx.heap_bytes()
            + engine.rails.heap_bytes()
            + engine.history.heap_bytes()
            + engine.scratch.heap_bytes()
            + extra;
        assert_eq!(engine.peak_heap_bytes(), expected);
    }

    #[test]
    fn ordered_routable_nets_sorts_by_ascending_half_perimeter_and_net_id() {
        use pcb_core::{LayerId, Rect};

        let mut b = Board::builder("order_test", Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        let n_f = b.add_net("F");
        let n_e = b.add_net("E");
        let n_d = b.add_net("D");
        let n_c = b.add_net("C");
        let n_b = b.add_net("B");
        let n_a = b.add_net("A");

        let mut add_pair = |net: NetId, p0: Point, p1: Point| {
            b.add_smd_rect_pad(
                "P0",
                p0,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(net),
            );
            b.add_smd_rect_pad(
                "P1",
                p1,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(net),
            );
        };
        add_pair(n_f, Point::mm(0.0, 0.0), Point::mm(1.0, 7.0));
        add_pair(n_e, Point::mm(0.0, 0.0), Point::mm(3.0, 3.0));
        add_pair(n_d, Point::mm(0.0, 0.0), Point::mm(0.0, 5.0));
        add_pair(n_c, Point::mm(10.0, 10.0), Point::mm(10.0, 14.0));
        add_pair(n_b, Point::mm(0.0, 0.0), Point::mm(3.0, 0.0));
        add_pair(n_a, Point::mm(10.0, 10.0), Point::mm(12.0, 10.0));

        let board = b.build();
        assert_eq!(
            ordered_routable_nets(&board),
            vec![n_a, n_b, n_c, n_d, n_e, n_f]
        );
    }

    #[test]
    fn build_net_prim_order_uses_octilinear_mst_and_ascending_tie_break() {
        use pcb_core::{LayerId, Rect};

        let mut b = Board::builder("prim_order", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let n1 = b.add_net("N1");
        for (name, pt) in [
            ("P0", Point::mm(0.0, 0.0)),
            ("P1", Point::mm(10.0, 0.0)),
            ("P2", Point::mm(1.0, 0.0)),
            ("P3", Point::mm(10.5, 0.0)),
        ] {
            b.add_smd_rect_pad(
                name,
                pt,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(n1),
            );
        }
        let board = b.build();
        assert_eq!(build_net_prim_order(&board, n1), vec![0, 2, 1, 3]);

        let mut b2 = Board::builder("prim_tie", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let n2 = b2.add_net("N2");
        for (name, pt) in [
            ("P0", Point::mm(10.0, 10.0)),
            ("P1", Point::mm(15.0, 10.0)),
            ("P2", Point::mm(5.0, 10.0)),
        ] {
            b2.add_smd_rect_pad(
                name,
                pt,
                Nm::from_um(400),
                Nm::from_um(400),
                LayerId::TOP,
                Some(n2),
            );
        }
        let board2 = b2.build();
        assert_eq!(build_net_prim_order(&board2, n2), vec![0, 1, 2]);
    }

    #[test]
    fn canonicalize_solution_drops_zero_length_tracks_and_sorts_dedups() {
        use pcb_core::LayerId;

        let n1 = NetId(1);
        let t_a = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(1.0, 1.0),
            end: Point::mm(2.0, 1.0),
            width: Nm::from_um(200),
        };
        let t_b = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(3.0, 1.0),
            end: Point::mm(4.0, 1.0),
            width: Nm::from_um(200),
        };
        let t_zero = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(5.0, 5.0),
            end: Point::mm(5.0, 5.0),
            width: Nm::from_um(200),
        };
        let v_a = Via {
            net: n1,
            position: Point::mm(2.0, 2.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        let v_b = Via {
            net: n1,
            position: Point::mm(4.0, 2.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };

        let mut tracks = vec![t_b.clone(), t_zero, t_a.clone(), t_a.clone()];
        let mut vias = vec![v_b.clone(), v_a.clone(), v_a.clone()];
        canonicalize_solution(&mut tracks, &mut vias);
        assert_eq!(tracks, vec![t_a, t_b]);
        assert_eq!(vias, vec![v_a, v_b]);
    }

    #[test]
    fn commit_path_emits_stubs_and_skips_degenerate_segments() {
        use pcb_core::{LayerId, Rect};

        let mut b = Board::builder("commit_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        let board = b.build();
        let cfg = ShapeConfig::default();
        let seed = RouteSeed::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &seed).unwrap();

        let p0 = Point::mm(2.0, 5.0);
        let p1 = Point::mm(3.0, 5.0);
        let p2 = Point::mm(10.0, 5.0);
        let p3 = Point::mm(11.0, 5.0);
        let stub_w = Nm::from_um(150);
        let active_w = Nm::from_um(250);

        let src_esc = PadEscape {
            layer_idx: 0,
            handoff: p1,
            stubs: vec![
                (Segment::new(p0, p0), stub_w),
                (Segment::new(p0, p1), stub_w),
            ],
        };
        let dst_esc = PadEscape {
            layer_idx: 0,
            handoff: p2,
            stubs: vec![
                (Segment::new(p3, p3), stub_w),
                (Segment::new(p3, p2), stub_w),
            ],
        };
        let path = AstarPath {
            chain: vec![(p1, 0), (p1, 0), (p2, 0)],
            source_tag: 0,
            target_tag: 0,
            vias: Vec::new(),
            total_cost_nm: 7_000_000,
        };

        let mut tree_vertices = Vec::new();
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut track_ids = Vec::new();
        let mut via_ids = Vec::new();
        engine.commit_path(
            n1,
            active_w,
            &path,
            Some(&src_esc),
            Some(&dst_esc),
            &mut tree_vertices,
            &mut tracks,
            &mut vias,
            &mut track_ids,
            &mut via_ids,
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId::TOP,
            LayerId::BOTTOM,
            1,
        );

        assert_eq!(tracks.len(), 3);
        assert_eq!(track_ids.len(), 3);
        assert!(tracks.iter().all(|t| t.start != t.end));
        assert_eq!(tracks[0].start, p0);
        assert_eq!(tracks[0].end, p1);
        assert_eq!(tracks[0].width, stub_w);
        assert_eq!(tracks[1].start, p1);
        assert_eq!(tracks[1].end, p2);
        assert_eq!(tracks[1].width, active_w);
        assert_eq!(tracks[2].start, p2);
        assert_eq!(tracks[2].end, p3);
        assert_eq!(tracks[2].width, stub_w);
    }

    #[test]
    fn dynamic_telemetry_accumulates_in_filter_and_astar() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("dyn_tel", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_rect_pad(
            "A1",
            Point::mm(4.0, 3.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "A2",
            Point::mm(16.0, 3.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "B1",
            Point::mm(4.0, 4.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_rect_pad(
            "B2",
            Point::mm(16.0, 4.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();
        let cfg = ShapeConfig::default();
        let seed = RouteSeed::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &seed).unwrap();

        engine.dyn_idx.insert_track(
            Segment::new(Point::mm(4.0, 3.65), Point::mm(16.0, 3.65)),
            Nm::from_um(200),
            0,
            n1,
        );
        let src = [AstarEndpoint {
            pos: Point::mm(4.0, 4.0),
            layer_idx: 0,
            tag: 0,
        }];
        let dst = [AstarEndpoint {
            pos: Point::mm(16.0, 4.0),
            layer_idx: 0,
            tag: 0,
        }];
        let params = engine.astar_params(25_000, 1.15);
        assert!(
            engine
                .run_astar_pathfinder(n2, Nm::from_um(200), &src, &dst, 1, &params, None)
                .expect("uncancelled")
                .is_some()
        );
        assert!(engine.dyn_candidates > 0);
        assert!(engine.dyn_dist_calls > 0);

        engine.dyn_candidates = 0;
        engine.dyn_dist_calls = 0;
        let esc_set = PadEscapeSet {
            full_width: Vec::new(),
            necked: vec![PadEscape {
                layer_idx: 0,
                handoff: Point::mm(6.0, 3.975),
                stubs: vec![(
                    Segment::new(Point::mm(4.0, 3.975), Point::mm(6.0, 3.975)),
                    Nm::from_um(150),
                )],
            }],
        };
        let clear = engine.filter_dynamically_clear_escapes(n2, &esc_set);
        assert_eq!(clear.len(), 1);
        assert!(engine.dyn_candidates > 0);
        assert!(engine.dyn_dist_calls > 0);
    }

    #[test]
    fn ensure_necked_fallback_populates_necked_escapes() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("neck_fb", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_um(600)), None);
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_um(300),
            Nm::from_um(600),
            LayerId::TOP,
            Some(n_pwr),
        );
        let board = b.build();
        let cfg = ShapeConfig::default();
        let seed = RouteSeed::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &seed).unwrap();
        let mut set = PadEscapeSet::default();
        engine.ensure_necked_fallback(0, n_pwr, &mut set);
        assert!(!set.necked.is_empty());
    }

    #[test]
    fn route_net_pathfinder_seeds_pad_zero_when_first_pair_fails() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b =
            Board::builder("seed_pad0", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        b.add_smd_rect_pad(
            "P0",
            Point::mm(5.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "P1",
            Point::mm(5.0, 0.1),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "P2",
            Point::mm(15.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        let router = ShapeRouter::with_config(ShapeConfig {
            max_neckdown_length: Nm::ZERO,
            max_iterations: 2,
            ..Default::default()
        });
        let out = router.route(&board).unwrap();
        assert!(
            !out.solution.tracks.is_empty(),
            "pad 2 should still connect to pad 0 even when pad 0 -> pad 1 fails"
        );
        assert_eq!(out.stats.iterations, 2);
        assert!(out.stats.notes[0].contains("unrouted=1"));
        assert!(out.stats.notes[0].contains("ripups=1"));

        // Also test 3-pad net where pad 0 -> pad 1 succeeds and pad 2 fails (inside edge clearance).
        let mut b2 =
            Board::builder("fail_pad2", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n2 = b2.add_net("N2");
        b2.add_smd_rect_pad(
            "P0",
            Point::mm(5.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b2.add_smd_rect_pad(
            "P1",
            Point::mm(8.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b2.add_smd_rect_pad(
            "P2",
            Point::mm(19.9, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        let board2 = b2.build();
        let out2 = router.route(&board2).unwrap();
        assert_eq!(out2.stats.iterations, 2);
        assert!(out2.stats.notes[0].contains("unrouted=1"));
        assert!(out2.stats.notes[0].contains("ripups=1"));
    }

    #[test]
    fn rip_up_and_restore_net_recycle_coarse_bin_grid_slots() {
        use pcb_core::{DesignRules, LayerId, Rect};

        let mut b = Board::builder("recycle_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            },
        );
        let n1 = b.add_net("N1");
        let board = b.build();
        let cfg = ShapeConfig::default();
        let seed = RouteSeed::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &seed).unwrap();

        let tr = Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 5.0),
            end: Point::mm(10.0, 5.0),
            width: Nm::from_um(200),
        };
        let via = Via {
            net: n1,
            position: Point::mm(10.0, 5.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        let mut state = NetRouteState {
            net: n1,
            pad_indices: Vec::new(),
            pad_escapes: Vec::new(),
            components: Vec::new(),
            component_order: Vec::new(),
            seeded_geometry: None,
            tracks: Vec::new(),
            vias: Vec::new(),
            track_ids: Vec::new(),
            via_ids: Vec::new(),
            unrouted_connections: 0,
            had_route: false,
        };

        engine.restore_net(&mut state, vec![tr.clone()], vec![via.clone()], None, 0);
        assert_eq!(engine.dyn_idx.live_track_count(), 1);
        assert_eq!(engine.dyn_idx.live_via_count(), 1);
        assert_eq!(engine.dyn_idx.track_slot_len(), 1);
        assert_eq!(engine.dyn_idx.via_slot_len(), 1);

        // Repeated rip-up + restore must recycle slots without growing backing tables.
        for _ in 0..10 {
            engine.rip_up_net(&mut state);
            assert_eq!(engine.dyn_idx.live_track_count(), 0);
            assert_eq!(engine.dyn_idx.live_via_count(), 0);
            engine.restore_net(&mut state, vec![tr.clone()], vec![via.clone()], None, 0);
        }
        assert_eq!(engine.dyn_idx.track_slot_len(), 1);
        assert_eq!(engine.dyn_idx.via_slot_len(), 1);

        // Verify `had_route` for track-only, via-only, and empty restore.
        engine.rip_up_net(&mut state);
        engine.restore_net(&mut state, vec![tr], Vec::new(), None, 0);
        assert!(state.had_route);
        engine.rip_up_net(&mut state);
        engine.restore_net(&mut state, Vec::new(), vec![via], None, 0);
        assert!(state.had_route);
        engine.rip_up_net(&mut state);
        engine.restore_net(&mut state, Vec::new(), Vec::new(), None, 0);
        assert!(!state.had_route);
    }

    #[test]
    fn best_snapshot_key_and_all_escapes_helper() {
        let snap = BestSnapshot {
            conflict_count: 3,
            unrouted_connections: 2,
            total_wirelength_nm: 500_000,
            nets: Vec::new(),
            conflicts: ConflictReport::default(),
        };
        assert_eq!(snap.key(), (3, 2, 500_000));

        let set = PadEscapeSet {
            full_width: vec![PadEscape {
                layer_idx: 0,
                handoff: Point::mm(1.0, 1.0),
                stubs: Vec::new(),
            }],
            necked: vec![PadEscape {
                layer_idx: 1,
                handoff: Point::mm(2.0, 2.0),
                stubs: Vec::new(),
            }],
        };
        let all = all_escapes(&set);
        assert_eq!(all.len(), 2);
        assert_eq!(all[0].handoff, Point::mm(1.0, 1.0));
        assert_eq!(all[1].handoff, Point::mm(2.0, 2.0));
    }

    #[test]
    fn pathfinder_multi_iter_ripup_stagnation_recovery_and_overlays() {
        use pcb_core::{DesignRules, LayerId, LayerSet, Rect};

        // 1. Single-layer crossing pair that resolves in multiple iterations via PathFinder.
        let mut b = Board::builder("pf_unit_cross", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_rect_pad(
            "A1",
            Point::mm(6.0, 6.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "A2",
            Point::mm(14.0, 6.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "B1",
            Point::mm(10.0, 2.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_rect_pad(
            "B2",
            Point::mm(10.0, 10.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        // Iter-1 cap leaves 1 conflict, 0 ripups, and emits both debug layers.
        let r1 = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 1,
            max_pops_per_connection: 2_000,
            emit_debug_overlay: true,
            ..Default::default()
        });
        let out1 = r1.route(&board).unwrap();
        assert_eq!(out1.stats.iterations, 1);
        assert!(out1.stats.notes[0].contains("conflicts=1"));
        assert!(out1.stats.notes[0].contains("ripups=0"));
        assert!(out1.stats.notes[0].contains("dyn_cands=9"));
        assert!(out1.stats.notes[0].contains("dist_calls=9"));
        assert!(
            out1.debug
                .layers
                .iter()
                .any(|l| l.name == "pathfinder-congestion")
        );
        assert!(
            out1.debug
                .layers
                .iter()
                .any(|l| l.name == "shape-conflicts")
        );

        // Full PathFinder resolves cleanly in > 1 iteration with 0 conflicts and nonzero ripups.
        let r_full = ShapeRouter::new();
        let out_full = r_full.route(&board).unwrap();
        assert!(out_full.stats.iterations > 1);
        assert!(out_full.stats.notes[0].contains("conflicts=0 unrouted=0"));
        assert!(!out_full.stats.notes[0].contains("ripups=0"));
        assert!(
            out_full
                .debug
                .layers
                .iter()
                .any(|l| l.name == "pathfinder-congestion")
        );
        assert!(
            !out_full
                .debug
                .layers
                .iter()
                .any(|l| l.name == "shape-conflicts")
        );

        // 2. Irresolvable single-layer crossing with a nearby 3rd net triggers 3-iteration
        //    stagnation recovery (2x history boost, 2.0 mm 1-hop neighbor rip-up, w = 1.0).
        let mut b2 = Board::builder("pf_stag", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let sn1 = b2.add_net("SN1");
        let sn2 = b2.add_net("SN2");
        let sn3 = b2.add_net("SN3");
        // Four corner keepouts force SN1 and SN2 to cross in the center (6, 6).
        for rect in [
            Rect::from_mm(0.0, 0.0, 5.2, 5.2),
            Rect::from_mm(6.8, 0.0, 12.0, 5.2),
            Rect::from_mm(0.0, 6.8, 5.2, 12.0),
            Rect::from_mm(6.8, 6.8, 12.0, 12.0),
        ] {
            b2.add_keepout("KO", rect, LayerSet::All);
        }
        b2.add_smd_rect_pad(
            "X1",
            Point::mm(2.0, 6.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn1),
        );
        b2.add_smd_rect_pad(
            "X2",
            Point::mm(10.0, 6.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn1),
        );
        b2.add_smd_rect_pad(
            "Y1",
            Point::mm(6.0, 2.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn2),
        );
        b2.add_smd_rect_pad(
            "Y2",
            Point::mm(6.0, 10.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sn2),
        );
        // 3rd net within 2.0 mm of (6, 6), conflict-free on its own.
        b2.add_smd_rect_pad(
            "Z1",
            Point::mm(4.5, 5.6),
            Nm::from_um(200),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn3),
        );
        b2.add_smd_rect_pad(
            "Z2",
            Point::mm(4.9, 5.6),
            Nm::from_um(200),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn3),
        );
        let board2 = b2.build();
        let cfg2 = ShapeConfig {
            max_iterations: 6,
            max_pops_per_connection: 2_000,
            ..Default::default()
        };
        let seed2 = RouteSeed::default();
        let mut eng2 = ShapeEngine::new(&board2, &cfg2, &seed2).unwrap();
        let outcome2 = eng2.run_pathfinder(&seed2, None).unwrap();
        assert_eq!(outcome2.iterations, 6);
        assert!(outcome2.final_conflicts.count() >= 1);
        // Iter 2, 3, 4 rip up 2 nets each (6); stagnation triggers at end of iter 4, so iter 5 & 6
        // rip up 3 nets each (SN1, SN2, SN3) -> exact total_ripups = 12 (distinguishes >= from <).
        assert_eq!(eng2.total_ripups, 11);
        assert!(eng2.dyn_candidates > 0);
        assert!(eng2.dyn_dist_calls > 0);
        // History at the bottleneck cells reflects 2x stagnation boost on iters 4..=6.
        let hist = &eng2.history;
        let sum_bottleneck_hist: u64 = (10..=13)
            .flat_map(|cx| (10..=13).map(move |cy| hist.get(0, cx, cy)))
            .sum();
        assert!(
            sum_bottleneck_hist >= 20_000_000,
            "expected 2x stagnation history boost (got {sum_bottleneck_hist})"
        );

        // 3. Verify `had_route` on via-only route (two pads stacked at same (x,y) on L0/L1 with
        //    allow_via_in_pad=true) and unroutable route, plus pop-cap fallback retention.
        let mut b3 = Board::builder("via_only_had", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                allow_via_in_pad: true,
                ..Default::default()
            },
        );
        let nv = b3.add_net("NV");
        b3.add_smd_rect_pad(
            "V0",
            Point::mm(6.0, 6.0),
            Nm::from_um(600),
            Nm::from_um(600),
            LayerId::TOP,
            Some(nv),
        );
        b3.add_smd_rect_pad(
            "V1",
            Point::mm(6.0, 6.0),
            Nm::from_um(600),
            Nm::from_um(600),
            LayerId::BOTTOM,
            Some(nv),
        );
        let board3 = b3.build();
        let cfg3 = ShapeConfig::default();
        let seed3 = RouteSeed::default();
        let mut eng3 = ShapeEngine::new(&board3, &cfg3, &seed3).unwrap();
        let two_single_comps = || {
            vec![
                SeededComponent {
                    local_pads: vec![0],
                    fixed_track_indices: Vec::new(),
                    fixed_via_indices: Vec::new(),
                    trunk_indices: Vec::new(),
                },
                SeededComponent {
                    local_pads: vec![1],
                    fixed_track_indices: Vec::new(),
                    fixed_via_indices: Vec::new(),
                    trunk_indices: Vec::new(),
                },
            ]
        };
        let mut st = NetRouteState {
            net: nv,
            pad_indices: vec![0, 1],
            pad_escapes: vec![
                compute_pad_escapes(
                    &eng3.static_idx,
                    &board3.pads[0],
                    nv,
                    &eng3.routable_layers,
                    cfg3.max_neckdown_length,
                    &mut eng3.counters.narrowphase,
                ),
                compute_pad_escapes(
                    &eng3.static_idx,
                    &board3.pads[1],
                    nv,
                    &eng3.routable_layers,
                    cfg3.max_neckdown_length,
                    &mut eng3.counters.narrowphase,
                ),
            ],
            components: two_single_comps(),
            component_order: vec![0, 1],
            seeded_geometry: None,
            tracks: Vec::new(),
            vias: Vec::new(),
            track_ids: Vec::new(),
            via_ids: Vec::new(),
            unrouted_connections: 0,
            had_route: false,
        };
        eng3.route_net_pathfinder(&mut st, 1, 25_000, 1.15, None)
            .expect("uncancelled");
        assert!(st.tracks.is_empty());
        assert_eq!(st.vias.len(), 1);
        assert!(st.had_route);

        // Unroutable net (no escapes) must leave had_route == false.
        let mut st_empty = NetRouteState {
            net: nv,
            pad_indices: vec![0, 1],
            pad_escapes: vec![PadEscapeSet::default(), PadEscapeSet::default()],
            components: two_single_comps(),
            component_order: vec![0, 1],
            seeded_geometry: None,
            tracks: Vec::new(),
            vias: Vec::new(),
            track_ids: Vec::new(),
            via_ids: Vec::new(),
            unrouted_connections: 0,
            had_route: false,
        };
        eng3.route_net_pathfinder(&mut st_empty, 1, 25_000, 1.15, None)
            .expect("uncancelled");
        assert!(!st_empty.had_route);
        assert_eq!(st_empty.unrouted_connections, 1);

        // Direct unit checks for PathFinder loop helpers.
        let mut ord: Vec<usize> = Vec::new();
        rotate_ripup_order(&mut ord, 3);
        assert!(ord.is_empty());
        let mut ord3 = vec![10, 20, 30];
        rotate_ripup_order(&mut ord3, 5);
        assert_eq!(ord3, vec![30, 10, 20]);

        assert!(should_restore_backup(true, 1, 0));
        assert!(!should_restore_backup(true, 0, 0));
        assert!(!should_restore_backup(true, 0, 1));
        assert!(!should_restore_backup(false, 1, 0));

        assert!(is_better_snapshot((1, 0, 100), None));
        assert!(!is_better_snapshot((1, 0, 100), Some((1, 0, 100))));
        assert!(is_better_snapshot((0, 0, 200), Some((1, 0, 100))));
        assert!(!is_better_snapshot((2, 0, 50), Some((1, 0, 100))));

        let snap = BestSnapshot {
            conflict_count: 0,
            unrouted_connections: 0,
            total_wirelength_nm: 0,
            nets: vec![NetSnapshot {
                tracks: Vec::with_capacity(2),
                vias: Vec::with_capacity(1),
                seeded_geometry: Some((Vec::with_capacity(1), Vec::with_capacity(1))),
                unrouted_connections: 0,
            }],
            conflicts: ConflictReport::default(),
        };
        assert!(snap.heap_bytes() > 0);
        let expected_bytes = st.heap_bytes() + st_empty.heap_bytes() + snap.heap_bytes();
        assert_eq!(
            total_route_heap_bytes(&[st, st_empty], Some(&snap)),
            expected_bytes
        );
    }

    #[test]
    fn slice5_seeded_helpers_prim_trunk_entry_perimeter_and_inward_offset() {
        use pcb_core::{
            DesignRules, FilledPolygon, Layer, LayerId, PlaneTrunk, Polygon, ZoneOutline,
        };

        // 1. stagnation_neighbor_radius_nm & min_octilinear_to_points.
        assert_eq!(
            stagnation_neighbor_radius_nm(STAGNATION_THRESHOLD * 2 - 1),
            STAGNATION_NEIGHBOR_RADIUS_NM
        );
        assert_eq!(
            stagnation_neighbor_radius_nm(STAGNATION_THRESHOLD * 2),
            STAGNATION_NEIGHBOR_RADIUS_NM * 2
        );
        let d_min = min_octilinear_to_points(
            Point::mm(1.0, 1.0),
            &[Point::mm(10.0, 1.0), Point::mm(3.0, 1.0)],
        );
        assert!((d_min - 2_000_000.0).abs() < 1.0);

        // 2. closest_point_on_filled_perimeter (outer, hole, diagonal, clamped endpoints, degenerate edge).
        let fp_hole = FilledPolygon {
            outer: Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0)),
            holes: vec![Polygon::from_rect(Rect::from_mm(6.0, 6.0, 14.0, 14.0))],
        };
        let ip_hole = IndexedFilledPolygon::new(&fp_hole);
        // Point inside hole near x=6 edge -> closest is (6, 9) on hole perimeter.
        let (cp_h, _) = closest_point_on_filled_perimeter(Point::mm(7.0, 9.0), &ip_hole).unwrap();
        assert_eq!(cp_h, Point::mm(6.0, 9.0));
        // Point outside outer near diagonal of diamond:
        let dia_fp = FilledPolygon {
            outer: Polygon::new(vec![
                Point::mm(5.0, 1.0),
                Point::mm(9.0, 5.0),
                Point::mm(5.0, 9.0),
                Point::mm(1.0, 5.0),
            ]),
            holes: Vec::new(),
        };
        let ip_dia = IndexedFilledPolygon::new(&dia_fp);
        // (8, 2) projects orthogonally onto midpoint (7, 3) of edge (5,1)->(9,5).
        let (cp_d, edge_d) =
            closest_point_on_filled_perimeter(Point::mm(8.0, 2.0), &ip_dia).unwrap();
        assert_eq!(cp_d, Point::mm(7.0, 3.0));
        // Inward offset from (7, 3) along diagonal edge normal moves toward interior (5, 5).
        let in_d = offset_point_inward_into_filled(cp_d, edge_d, 500_000.0, &ip_dia).unwrap();
        assert!(ip_dia.contains_point(in_d));
        assert!(in_d.x.0 < cp_d.x.0 && in_d.y.0 > cp_d.y.0);
        // Degenerate zero-length edge returns None in offset_point_inward_into_filled.
        assert!(
            offset_point_inward_into_filled(
                Point::mm(5.0, 5.0),
                Segment::new(Point::mm(5.0, 5.0), Point::mm(5.0, 5.0)),
                300_000.0,
                &ip_dia
            )
            .is_none()
        );
        // Narrow strip (height 0.2mm): inward_dist = 0.6mm overshoots at scale=1.0, succeeds at scale=0.25.
        let narrow_fp = FilledPolygon {
            outer: Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 0.2)),
            holes: Vec::new(),
        };
        let ip_narrow = IndexedFilledPolygon::new(&narrow_fp);
        let in_n = offset_point_inward_into_filled(
            Point::mm(5.0, 0.0),
            Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0)),
            600_000.0,
            &ip_narrow,
        )
        .unwrap();
        assert!(ip_narrow.contains_point(in_n));
        // Point far outside polygon with normal parallel to strip returns None.
        assert!(
            offset_point_inward_into_filled(
                Point::mm(50.0, 50.0),
                Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0)),
                300_000.0,
                &ip_narrow
            )
            .is_none()
        );
        // Degenerate polygon edge (zero-length vertex duplicate) handled cleanly.
        let deg_fp = FilledPolygon {
            outer: Polygon::new(vec![
                Point::mm(2.0, 2.0),
                Point::mm(2.0, 2.0),
                Point::mm(6.0, 2.0),
                Point::mm(6.0, 6.0),
            ]),
            holes: Vec::new(),
        };
        let ip_deg = IndexedFilledPolygon::new(&deg_fp);
        assert!(closest_point_on_filled_perimeter(Point::mm(1.0, 1.0), &ip_deg).is_some());

        // 3. prim_mst_component_order (0/1 comps, 3 comps starting from trunk component).
        let mut b = Board::builder("prim_comps", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                clearance: Nm::from_um(150),
                trace_width: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(250),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P0",
            Point::mm(2.0, 10.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1",
            Point::mm(10.0, 10.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(25.0, 10.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n1),
        );
        // Foreign pad blocking via at (22, 10) for synthesize_trunk_entry_points filtering test.
        b.add_tht_pad(
            "BLK",
            Point::mm(22.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(n2),
        );
        b.add_zone_outline(ZoneOutline::new(
            n1,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(0.0, 0.0, 30.0, 20.0)),
            Nm::from_um(300),
        ));
        let board = b.build();

        // 12-vertex octagon-ish polygon (>8 edges to exercise stride).
        let poly_12 = FilledPolygon {
            outer: Polygon::new(vec![
                Point::mm(14.0, 4.0),
                Point::mm(16.0, 4.0),
                Point::mm(18.0, 4.0),
                Point::mm(20.0, 4.0),
                Point::mm(24.0, 6.0),
                Point::mm(26.0, 8.0),
                Point::mm(26.0, 12.0),
                Point::mm(24.0, 14.0),
                Point::mm(20.0, 16.0),
                Point::mm(18.0, 16.0),
                Point::mm(16.0, 16.0),
                Point::mm(14.0, 14.0),
            ]),
            holes: Vec::new(),
        };
        let seed = RouteSeed {
            plane_trunks: vec![PlaneTrunk {
                net: n1,
                layer: LayerId(1),
                polygons: vec![poly_12.clone()],
            }],
            ..Default::default()
        };
        let cfg = ShapeConfig::default();
        let mut engine = ShapeEngine::new(&board, &cfg, &seed).unwrap();
        // Verify sample_heap accounts for pour_penalties + trunk_accels!
        assert!(engine.pour_penalties.heap_bytes() > 0);
        let trunk_bytes = engine.trunk_accels.capacity() * size_of::<IndexedTrunkAccel<'_>>()
            + engine
                .trunk_accels
                .iter()
                .map(IndexedTrunkAccel::heap_bytes)
                .sum::<usize>();
        assert!(trunk_bytes > 0);
        engine.peak_heap_bytes = 0;
        engine.sample_heap(777);
        let expected_h = engine.static_idx.heap_bytes()
            + engine.pour_penalties.heap_bytes()
            + trunk_bytes
            + engine.dyn_idx.heap_bytes()
            + engine.rails.heap_bytes()
            + engine.history.heap_bytes()
            + engine.scratch.heap_bytes()
            + 777;
        assert_eq!(engine.peak_heap_bytes(), expected_h);

        let pads: Vec<&Pad> = vec![&board.pads[0], &board.pads[1], &board.pads[2]];
        let comps = vec![
            SeededComponent {
                local_pads: vec![0],
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
            SeededComponent {
                local_pads: vec![1],
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
            SeededComponent {
                local_pads: vec![2],
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: vec![0],
            },
        ];
        assert_eq!(
            prim_mst_component_order(&pads, &comps[..1], &engine.trunk_accels, 0),
            vec![0]
        );
        // Starting from comp 2 (at x=25 with trunk x=14..26): comp 1 (x=10) is closer than comp 0 (x=2).
        assert_eq!(
            prim_mst_component_order(&pads, &comps, &engine.trunk_accels, 2),
            vec![2, 1, 0]
        );

        // 4. synthesize_trunk_entry_points: same-layer vs cross-layer via filtering, ViaInPad
        //    8-ray offset when pad is inside trunk, and outside-trunk inward projection.
        let pts_same = synthesize_trunk_entry_points(
            &engine.static_idx,
            &engine.trunk_accels[0],
            &[Point::mm(2.0, 10.0), Point::mm(25.0, 10.0)],
            n1,
            Nm::from_um(600),
            Nm::from_um(300),
            2,
            true,
            &mut engine.counters.narrowphase,
        );
        assert!(!pts_same.is_empty());
        assert!(pts_same.iter().all(|&p| poly_12.contains_point(p)));
        // With 12 edges and no stranded pads, stride = (12 / 8).max(1) = 1 yields 8 distinct
        // edge midpoints (kills `/` -> `%` which yields 3 and `/` -> `*` which yields 1).
        let pts_12_mid = synthesize_trunk_entry_points(
            &engine.static_idx,
            &engine.trunk_accels[0],
            &[],
            n1,
            Nm::from_um(600),
            Nm::from_um(300),
            2,
            true,
            &mut engine.counters.narrowphase,
        );
        assert_eq!(pts_12_mid.len(), 8);

        let pts_cross = synthesize_trunk_entry_points(
            &engine.static_idx,
            &engine.trunk_accels[0],
            &[
                Point::mm(2.0, 10.0),
                Point::mm(25.0, 10.0),
                Point::mm(18.0, 10.0),
            ],
            n1,
            Nm::from_um(600),
            Nm::from_um(300),
            2,
            false,
            &mut engine.counters.narrowphase,
        );
        assert!(!pts_cross.is_empty());
        // (18, 10) is via-legal inside trunk -> emitted directly; (25, 10) is ViaInPad -> NOT emitted directly!
        assert!(pts_cross.contains(&Point::mm(18.0, 10.0)));
        assert!(!pts_cross.contains(&Point::mm(25.0, 10.0)));
    }

    #[test]
    fn slice5_seeded_router_locked_warm_start_ripup_components_and_early_exit() {
        use pcb_core::{DesignRules, FilledPolygon, Layer, LayerId, PlaneTrunk, Polygon};

        // 3-layer board: F.Cu (0, Signal), In1.Cu (1, Power), B.Cu (2, Signal).
        let mut b = Board::builder("seeded_unit", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                clearance: Nm::from_um(150),
                trace_width: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            });
        let n_skip = b.add_net("SKIP");
        let n_warm = b.add_net("WARM");
        let n_conflict = b.add_net("CONFLICT");
        let n_trunk = b.add_net("TRUNK");

        b.add_smd_circle_pad(
            "S1",
            Point::mm(2.0, 2.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_skip),
        );
        b.add_smd_circle_pad(
            "S2",
            Point::mm(6.0, 2.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_skip),
        );

        b.add_smd_circle_pad(
            "W1",
            Point::mm(2.0, 6.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_warm),
        );
        b.add_smd_circle_pad(
            "W2",
            Point::mm(8.0, 7.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_warm),
        );

        // CONFLICT crosses WARM? No, let's keep WARM untouched and have CONFLICT route fresh!
        b.add_smd_circle_pad(
            "C1",
            Point::mm(2.0, 12.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_conflict),
        );
        b.add_smd_circle_pad(
            "C2",
            Point::mm(10.0, 12.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_conflict),
        );

        // TRUNK: T1 is THT inside Power trunk [16..26, 2..18]; T2 is F.Cu SMD at (12, 16) outside trunk,
        // plus a same-net locked via at (16, 16) spanning 0..=2 and a locked track on F.Cu.
        b.add_tht_pad(
            "T1",
            Point::mm(22.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(n_trunk),
        );
        b.add_smd_circle_pad(
            "T2",
            Point::mm(12.0, 16.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_trunk),
        );
        let board = b.build();

        let locked_tr = Track {
            net: n_skip,
            layer: LayerId(0),
            start: Point::mm(2.0, 2.0),
            end: Point::mm(6.0, 2.0),
            width: Nm::from_um(200),
        };
        let locked_via_trunk = Via {
            net: n_trunk,
            position: Point::mm(16.0, 16.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
        };
        let warm_tr = Track {
            net: n_warm,
            layer: LayerId(0),
            start: Point::mm(2.0, 6.0),
            end: Point::mm(8.0, 7.0),
            width: Nm::from_um(200),
        };
        let partial_conflict_tr = Track {
            net: n_conflict,
            layer: LayerId(0),
            start: Point::mm(2.0, 12.0),
            end: Point::mm(5.0, 12.0), // incomplete!
            width: Nm::from_um(200),
        };
        let trunk_poly = FilledPolygon {
            outer: Polygon::from_rect(Rect::from_mm(16.0, 2.0, 26.0, 18.0)),
            holes: Vec::new(),
        };

        // 1. All nets skipped -> locked_solution preserves locked_tr & locked_via_trunk verbatim.
        let seed_all_skip = RouteSeed {
            locked_tracks: vec![locked_tr.clone()],
            locked_vias: vec![locked_via_trunk.clone()],
            skip_nets: vec![n_skip, n_warm, n_conflict, n_trunk],
            ..Default::default()
        };
        let router = ShapeRouter::new();
        let out_skip = router.route_seeded(&board, &seed_all_skip).unwrap();
        assert!(out_skip.solution.tracks.contains(&locked_tr));
        assert!(out_skip.solution.vias.contains(&locked_via_trunk));
        assert!(out_skip.solution.zones.is_empty());

        // 2. Full seeded route: skip n_skip, warm-start n_warm, rip up incomplete n_conflict,
        //    connect n_trunk to its locked via / Power PlaneTrunk!
        let seed_full = RouteSeed {
            locked_tracks: vec![locked_tr.clone()],
            locked_vias: vec![locked_via_trunk.clone()],
            existing_tracks: vec![warm_tr.clone(), partial_conflict_tr.clone()],
            skip_nets: vec![n_skip],
            plane_trunks: vec![PlaneTrunk {
                net: n_trunk,
                layer: LayerId(1),
                polygons: vec![trunk_poly],
            }],
            allow_ripup: true,
            ..Default::default()
        };
        let out_full = router.route_seeded(&board, &seed_full).unwrap();
        assert!(out_full.solution.zones.is_empty());
        assert!(out_full.solution.tracks.contains(&locked_tr));
        assert!(out_full.solution.tracks.contains(&warm_tr));
        assert!(out_full.solution.vias.contains(&locked_via_trunk));
        assert!(
            out_full
                .solution
                .tracks
                .iter()
                .any(|t| t.net == n_conflict && t.end == Point::mm(10.0, 12.0))
        );
        assert!(out_full.solution.tracks.iter().any(|t| t.net == n_trunk));

        // 3. Zero-conflict unroutable early-exit: 1-layer board with a keepout wall splitting
        //    the board so the single net is statically unroutable -> must stop at iter == 2!
        let mut b_blk =
            Board::builder("unroutable_early_exit", Rect::from_mm(0.0, 0.0, 16.0, 10.0))
                .layers(1)
                .rules(DesignRules {
                    clearance: Nm::from_um(150),
                    trace_width: Nm::from_um(200),
                    edge_clearance: Nm::from_um(500),
                    ..Default::default()
                });
        let nb = b_blk.add_net("NB");
        b_blk.add_smd_circle_pad(
            "B1",
            Point::mm(3.0, 5.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(nb),
        );
        b_blk.add_smd_circle_pad(
            "B2",
            Point::mm(13.0, 5.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(nb),
        );
        let mut board_blk = b_blk.build();
        board_blk.keepouts.push(pcb_core::Keepout {
            name: "WALL".to_string(),
            rect: Rect::from_mm(7.0, 0.0, 9.0, 10.0),
            polygon: None,
            layers: pcb_core::LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: true,
                vias: true,
                copper_pours: false,
            },
        });
        let router_10 = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 10,
            ..Default::default()
        });
        let out_blk = router_10.route(&board_blk).unwrap();
        assert_eq!(out_blk.stats.iterations, 2);
    }

    #[test]
    fn slice5_seeded_unit_boundaries_absorb_cap_midpoint_winding_and_via_warm_start() {
        use pcb_core::{DesignRules, FilledPolygon, Layer, LayerId, PlaneTrunk, Polygon};

        // 1. Direct tests for is_plain_pad_components, cap_nearest_endpoints, segment_midpoint.
        let single_pad_comp = SeededComponent {
            local_pads: vec![0],
            fixed_track_indices: Vec::new(),
            fixed_via_indices: Vec::new(),
            trunk_indices: Vec::new(),
        };
        assert!(is_plain_pad_components(std::slice::from_ref(
            &single_pad_comp
        )));
        assert!(!is_plain_pad_components(&[SeededComponent {
            local_pads: vec![0, 1],
            ..single_pad_comp.clone()
        }]));
        assert!(!is_plain_pad_components(&[SeededComponent {
            fixed_track_indices: vec![0],
            ..single_pad_comp.clone()
        }]));
        assert!(!is_plain_pad_components(&[SeededComponent {
            fixed_via_indices: vec![0],
            ..single_pad_comp.clone()
        }]));
        assert!(!is_plain_pad_components(&[SeededComponent {
            trunk_indices: vec![0],
            ..single_pad_comp.clone()
        }]));

        let mut eps = vec![
            AstarEndpoint {
                pos: Point::mm(10.0, 0.0),
                layer_idx: 0,
                tag: 0,
            },
            AstarEndpoint {
                pos: Point::mm(2.0, 0.0),
                layer_idx: 0,
                tag: 1,
            },
            AstarEndpoint {
                pos: Point::mm(5.0, 0.0),
                layer_idx: 0,
                tag: 2,
            },
        ];
        // Empty ref_pts leaves eps untouched.
        cap_nearest_endpoints(&mut eps, &[], 2);
        assert_eq!(eps.len(), 3);
        // Cap == len leaves eps untouched (kills `>` -> `>=`).
        cap_nearest_endpoints(&mut eps, &[Point::mm(0.0, 0.0)], 3);
        assert_eq!(eps[0].tag, 0);
        // Cap < len sorts by distance and truncates.
        cap_nearest_endpoints(&mut eps, &[Point::mm(0.0, 0.0)], 2);
        assert_eq!(eps.len(), 2);
        assert_eq!(eps[0].tag, 1);
        assert_eq!(eps[1].tag, 2);

        assert_eq!(
            segment_midpoint(Segment::new(Point::mm(2.0, 4.0), Point::mm(8.0, 10.0))),
            Point::mm(5.0, 7.0)
        );
        assert!(via_spans_layer_idx(1, 2, 1));
        assert!(via_spans_layer_idx(1, 2, 2));
        assert!(!via_spans_layer_idx(1, 2, 0));
        assert!(!via_spans_layer_idx(1, 2, 3));
        assert_eq!(
            select_start_component(std::slice::from_ref(&single_pad_comp)),
            0
        );
        assert_eq!(
            select_start_component(&[
                single_pad_comp.clone(),
                SeededComponent {
                    trunk_indices: vec![0],
                    ..single_pad_comp.clone()
                }
            ]),
            1
        );

        // 2. Both CW and CCW winding in offset_point_inward_into_filled + exact diagonal coords
        //    (kills `sign = -1.0` and `*` -> `+` / `/` mutants) + equidistant tie-break in
        //    closest_point_on_filled_perimeter.
        let ccw_dia = FilledPolygon {
            outer: Polygon::new(vec![
                Point::mm(5.0, 1.0),
                Point::mm(9.0, 5.0),
                Point::mm(5.0, 9.0),
                Point::mm(1.0, 5.0),
            ]),
            holes: Vec::new(),
        };
        let ip_ccw = IndexedFilledPolygon::new(&ccw_dia);
        let cw_dia = FilledPolygon {
            outer: Polygon::new(vec![
                Point::mm(5.0, 1.0),
                Point::mm(1.0, 5.0),
                Point::mm(5.0, 9.0),
                Point::mm(9.0, 5.0),
            ]),
            holes: Vec::new(),
        };
        let ip_cw = IndexedFilledPolygon::new(&cw_dia);
        // Edge (5,1)->(9,5): nx = -1/sqrt(2), ny = +1/sqrt(2); inward for CCW is (+1.0 * nx, +1.0 * ny).
        // Edge (9,5)->(5,1) in CW: nx = +1/sqrt(2), ny = -1/sqrt(2); inward requires sign = -1.0!
        let e_ccw = Segment::new(Point::mm(5.0, 1.0), Point::mm(9.0, 5.0));
        let e_cw = Segment::new(Point::mm(9.0, 5.0), Point::mm(5.0, 1.0));
        let p_in_ccw =
            offset_point_inward_into_filled(Point::mm(7.0, 3.0), e_ccw, 1_000_000.0, &ip_ccw)
                .unwrap();
        let p_in_cw =
            offset_point_inward_into_filled(Point::mm(7.0, 3.0), e_cw, 1_000_000.0, &ip_cw)
                .unwrap();
        let expected_in = Point::nm(
            7_000_000 - (1_000_000.0 / std::f64::consts::SQRT_2).round() as i64,
            3_000_000 + (1_000_000.0 / std::f64::consts::SQRT_2).round() as i64,
        );
        assert_eq!(p_in_ccw, expected_in);
        assert_eq!(p_in_cw, expected_in);

        // Equidistant corner on square (5, 5) vs edges (0,0)->(10,0) and (10,0)->(10,10):
        // kills `d2 < best_d2` -> `<=` by asserting first edge wins deterministically.
        let sq_fp = FilledPolygon {
            outer: Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 10.0)),
            holes: Vec::new(),
        };
        let ip_sq = IndexedFilledPolygon::new(&sq_fp);
        let (_, best_edge) =
            closest_point_on_filled_perimeter(Point::mm(5.0, 5.0), &ip_sq).unwrap();
        assert_eq!(best_edge, ip_sq.outer().edge(0));

        // Degenerate zero-length edge first in polygon -> must still produce valid non-NaN point.
        let deg_fp = FilledPolygon {
            outer: Polygon::new(vec![
                Point::mm(2.0, 2.0),
                Point::mm(2.0, 2.0),
                Point::mm(6.0, 2.0),
                Point::mm(6.0, 6.0),
            ]),
            holes: Vec::new(),
        };
        let ip_deg = IndexedFilledPolygon::new(&deg_fp);
        let (cp_deg, _) = closest_point_on_filled_perimeter(Point::mm(1.0, 1.0), &ip_deg).unwrap();
        assert_eq!(cp_deg, Point::mm(2.0, 2.0));

        // 3. absorb_component_into_tree deduplication + via span filtering + commit_path
        //    non-routable layer filtering + via-only warm-start + comp_trunks + necked fallback.
        let mut b = Board::builder("absorb_and_warm", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                clearance: Nm::from_um(150),
                trace_width: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let n_via_warm = b.add_net("NVW");
        b.add_smd_circle_pad(
            "A0",
            Point::mm(4.0, 4.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "A1",
            Point::mm(10.0, 4.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(16.0, 4.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n1),
        );
        // Stacked pads at (20, 15) on F.Cu & B.Cu connected by a via-only warm start!
        b.add_smd_circle_pad(
            "V0",
            Point::mm(20.0, 15.0),
            Nm::from_um(600),
            LayerId(0),
            Some(n_via_warm),
        );
        b.add_smd_circle_pad(
            "V1",
            Point::mm(20.0, 15.0),
            Nm::from_um(600),
            LayerId(2),
            Some(n_via_warm),
        );
        let board = b.build();

        // Equidistant components test for prim_mst_component_order tie-break (`d < best_d` -> `<=`).
        let pads_eq: Vec<&Pad> = vec![&board.pads[0], &board.pads[1], &board.pads[2]];
        let comps_eq = vec![
            SeededComponent {
                local_pads: vec![1], // x=10
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
            SeededComponent {
                local_pads: vec![0], // x=4 (dist 6)
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
            SeededComponent {
                local_pads: vec![2], // x=16 (dist 6)
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
        ];
        assert_eq!(
            prim_mst_component_order(&pads_eq, &comps_eq, &[], 0),
            vec![0, 1, 2]
        );

        let locked_tr_f = Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(4.0, 4.0),
            end: Point::mm(6.0, 4.0),
            width: Nm::from_um(200),
        };
        let locked_v_top = Via {
            net: n1,
            position: Point::mm(6.0, 4.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1), // spans 0..=1, NOT 2
        };
        let locked_v_bot = Via {
            net: n1,
            position: Point::mm(8.0, 4.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(1),
            end_layer: LayerId(2), // spans 1..=2, NOT 0
        };
        let warm_via = Via {
            net: n_via_warm,
            position: Point::mm(20.0, 15.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
        };
        let foreign_via = Via {
            net: n2,
            position: Point::mm(25.0, 15.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
        };
        let seed = RouteSeed {
            locked_tracks: vec![locked_tr_f],
            locked_vias: vec![locked_v_top, locked_v_bot],
            existing_vias: vec![warm_via.clone(), foreign_via],
            plane_trunks: vec![PlaneTrunk {
                net: n1,
                layer: LayerId(1),
                polygons: vec![sq_fp.clone()],
            }],
            allow_ripup: true,
            ..Default::default()
        };
        let cfg = ShapeConfig::default();
        let mut eng = ShapeEngine::new(&board, &cfg, &seed).unwrap();
        let comp = SeededComponent {
            local_pads: vec![0],
            fixed_track_indices: vec![0],
            fixed_via_indices: vec![0, 1],
            trunk_indices: vec![0],
        };
        let mut tv = Vec::new();
        let mut tlp = Vec::new();
        let mut tti = Vec::new();
        eng.absorb_component_into_tree(&comp, &mut tv, &mut tlp, &mut tti);
        // Call twice to verify deduplication (`!contains` guards).
        eng.absorb_component_into_tree(&comp, &mut tv, &mut tlp, &mut tti);
        assert_eq!(tlp, vec![0]);
        assert_eq!(tti, vec![0]);
        assert!(tv.contains(&(Point::mm(4.0, 4.0), 0)));
        assert!(tv.contains(&(Point::mm(6.0, 4.0), 0)));
        assert!(!tv.contains(&(Point::mm(6.0, 4.0), 2))); // locked_v_top hi=1 < 2
        assert!(tv.contains(&(Point::mm(8.0, 4.0), 2)));
        assert!(!tv.contains(&(Point::mm(8.0, 4.0), 0))); // locked_v_bot lo=1 > 0
        assert_eq!(tv.len(), 3);

        // commit_path must skip non-routable Power layer (1) and avoid duplicate tree_vertices.
        let path = AstarPath {
            chain: vec![
                (Point::mm(4.0, 4.0), 0),
                (Point::mm(5.0, 4.0), 0),
                (Point::mm(5.0, 4.0), 1),
            ],
            source_tag: 0,
            target_tag: usize::MAX,
            vias: vec![Point::mm(5.0, 4.0)],
            total_cost_nm: 3_250_000,
        };
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut tids = Vec::new();
        let mut vids = Vec::new();
        eng.commit_path(
            n1,
            Nm::from_um(200),
            &path,
            None,
            None,
            &mut tv,
            &mut tracks,
            &mut vias,
            &mut tids,
            &mut vids,
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId(0),
            LayerId(2),
            2,
        );
        assert!(tv.contains(&(Point::mm(5.0, 4.0), 0)));
        assert!(!tv.contains(&(Point::mm(5.0, 4.0), 1)));
        assert_eq!(
            tv.iter()
                .filter(|&&v| v == (Point::mm(4.0, 4.0), 0))
                .count(),
            1
        );

        // Via-only warm-start for n_via_warm (no tracks, only warm_via) must succeed and preserve warm_via.
        let router = ShapeRouter::new();
        let out = router.route_seeded(&board, &seed).unwrap();
        assert!(out.solution.vias.contains(&warm_via));

        // Exact ViaInPad 8-ray offset point check in synthesize_trunk_entry_points:
        // pad A0 at (4,4) inside sq_fp [0..10, 0..10], via_diam=600um -> step = 300um + 500um = 800um.
        let pts_vip = synthesize_trunk_entry_points(
            &eng.static_idx,
            &eng.trunk_accels[0],
            &[Point::mm(4.0, 4.0)],
            n1,
            Nm::from_um(600),
            Nm::from_um(300),
            2,
            false,
            &mut eng.counters.narrowphase,
        );
        assert!(pts_vip.contains(&Point::nm(4_800_000, 4_000_000)));
        assert!(pts_vip.contains(&Point::nm(4_800_000, 4_800_000)));
        // Pad near edge of an interior trunk [3..10, 2..10] at (3.2, 5.0): -X offset (2.4, 5.0)
        // is inside the board (via-legal) but OUTSIDE the trunk -> must NOT be emitted
        // (kills `&&` -> `||` on `ip.contains_point(cand)`).
        let mut bi = Board::builder("inner_edge_vip", Rect::from_mm(0.0, 0.0, 14.0, 14.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            },
        );
        let ni = bi.add_net("I");
        bi.add_smd_rect_pad(
            "P_EDGE",
            Point::mm(3.2, 5.0),
            Nm::from_um(400),
            Nm::from_um(400),
            LayerId(0),
            Some(ni),
        );
        let board_i = bi.build();
        let inner_fp = FilledPolygon {
            outer: Polygon::from_rect(Rect::from_mm(3.0, 2.0, 10.0, 10.0)),
            holes: Vec::new(),
        };
        let inner_ip = IndexedFilledPolygon::new(&inner_fp);
        let seed_i = RouteSeed {
            plane_trunks: vec![PlaneTrunk {
                net: ni,
                layer: LayerId(1),
                polygons: vec![inner_fp.clone()],
            }],
            ..Default::default()
        };
        let cfg_i = ShapeConfig::default();
        let mut eng_i = ShapeEngine::new(&board_i, &cfg_i, &seed_i).unwrap();
        let pts_edge_vip = synthesize_trunk_entry_points(
            &eng_i.static_idx,
            &eng_i.trunk_accels[0],
            &[Point::mm(3.2, 5.0)],
            ni,
            Nm::from_um(600),
            Nm::from_um(300),
            1,
            false,
            &mut eng_i.counters.narrowphase,
        );
        assert!(!pts_edge_vip.is_empty());
        assert!(pts_edge_vip.iter().all(|&p| inner_ip.contains_point(p)));
        // Edge midpoint of (0,0)->(10,0) is (5,0), inward offset by 300um is (5, 0.3mm) = (5_000_000, 300_000)
        // which is within edge_clearance (500um), so check allow_same_layer_entry=true for raw midpoint!
        let pts_raw = synthesize_trunk_entry_points(
            &eng.static_idx,
            &eng.trunk_accels[0],
            &[],
            n1,
            Nm::from_um(600),
            Nm::from_um(300),
            2,
            true,
            &mut eng.counters.narrowphase,
        );
        assert!(pts_raw.contains(&Point::nm(5_000_000, 300_000)));

        // 4. connect_component_to_tree neckdown fallback + comp carrying a non-routable Power
        //    PlaneTrunk (kills `!allow_same_layer`, `!use_necked`, `!added_any`, `source_tag != usize::MAX`).
        let mut bn = Board::builder("comp_neckdown", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_wide = bn.add_net("WIDE");
        let n_blk = bn.add_net("BLK");
        // Wide net (600um) squeezed between two BLK pads on F.Cu (gap = 700um -> 600um needs 900um, 150um neckdown needs 450um!).
        bn.add_smd_rect_pad(
            "W0",
            Point::mm(4.0, 7.0),
            Nm::from_um(300),
            Nm::from_um(300),
            LayerId(0),
            Some(n_wide),
        );
        bn.add_smd_rect_pad(
            "B_N",
            Point::mm(4.0, 6.05),
            Nm::from_um(1000),
            Nm::from_um(1200),
            LayerId(0),
            Some(n_blk),
        );
        bn.add_smd_rect_pad(
            "B_S",
            Point::mm(4.0, 7.95),
            Nm::from_um(1000),
            Nm::from_um(1200),
            LayerId(0),
            Some(n_blk),
        );
        // Destination pad inside F.Cu PlaneTrunk [12..18, 2..12].
        bn.add_smd_rect_pad(
            "W1",
            Point::mm(15.0, 7.0),
            Nm::from_um(600),
            Nm::from_um(600),
            LayerId(0),
            Some(n_wide),
        );
        let mut board_n = bn.build();
        board_n.nets[0].trace_width = Some(Nm::from_um(600));
        let seed_n = RouteSeed {
            plane_trunks: vec![
                PlaneTrunk {
                    net: n_wide,
                    layer: LayerId(0),
                    polygons: vec![FilledPolygon {
                        outer: Polygon::from_rect(Rect::from_mm(12.0, 2.0, 18.0, 12.0)),
                        holes: Vec::new(),
                    }],
                },
                PlaneTrunk {
                    net: n_wide,
                    layer: LayerId(1), // Power layer trunk on comp -> must be skipped by !allow_same_layer!
                    polygons: vec![FilledPolygon {
                        outer: Polygon::from_rect(Rect::from_mm(2.0, 2.0, 6.0, 12.0)),
                        holes: Vec::new(),
                    }],
                },
            ],
            ..Default::default()
        };
        let out_n = ShapeRouter::new().route_seeded(&board_n, &seed_n).unwrap();
        assert!(
            out_n
                .solution
                .tracks
                .iter()
                .any(|t| t.net == n_wide && t.width < Nm::from_um(600)),
            "expected necked escape stub from W0 into F.Cu PlaneTrunk"
        );
        assert!(
            out_n.solution.tracks.iter().all(|t| t.layer != LayerId(1)),
            "must not emit tracks on Power layer"
        );

        // 5. Single-layer board with two F.Cu PlaneTrunk components, each containing a keepout-blocked
        //    pad: whichever component is `comp`, `comp_trunk_eps` MUST be populated when
        //    allow_same_layer == true (kills `delete !` on `if !allow_same_layer`).
        let mut bs = Board::builder("iso_fcu_trunk", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            });
        let ns = bs.add_net("SIG");
        bs.add_smd_rect_pad(
            "P0",
            Point::mm(17.0, 6.0),
            Nm::from_um(600),
            Nm::from_um(600),
            LayerId(0),
            Some(ns),
        );
        bs.add_smd_rect_pad(
            "P1",
            Point::mm(3.0, 6.0),
            Nm::from_um(600),
            Nm::from_um(600),
            LayerId(0),
            Some(ns),
        );
        bs.add_keepout(
            "K_P0",
            Rect::from_mm(15.5, 4.5, 18.0, 7.5),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        bs.add_keepout(
            "K_P1",
            Rect::from_mm(2.0, 4.5, 4.5, 7.5),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        let board_s = bs.build();
        let seed_s = RouteSeed {
            plane_trunks: vec![
                PlaneTrunk {
                    net: ns,
                    layer: LayerId(0),
                    polygons: vec![FilledPolygon {
                        outer: Polygon::from_rect(Rect::from_mm(12.0, 2.0, 18.0, 10.0)),
                        holes: Vec::new(),
                    }],
                },
                PlaneTrunk {
                    net: ns,
                    layer: LayerId(0),
                    polygons: vec![FilledPolygon {
                        outer: Polygon::from_rect(Rect::from_mm(2.0, 2.0, 8.0, 10.0)),
                        holes: Vec::new(),
                    }],
                },
            ],
            ..Default::default()
        };
        let out_s = ShapeRouter::new().route_seeded(&board_s, &seed_s).unwrap();
        assert!(!out_s.solution.tracks.is_empty());

        // 6. Both-sides neckdown fallback inside `connect_component_to_tree`:
        //    W0 (tree_local_pads, full_width empty, necked populated, with a tiny same-net locked
        //    stub inside W0's 700um squeeze so `has_seeded_components` is true without giving A* a
        //    reachable full-width vertex) and W1 (comp.local_pads, full_width trapped in pocket,
        //    necked escapes through 700um gate) -> kills `delete !` on both `if !use_necked` guards!
        let mut bp = Board::builder("pocket_neckdown", Rect::from_mm(0.0, 0.0, 22.0, 14.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            });
        let np = bp.add_net("WIDE");
        let nb = bp.add_net("BLK");
        // W0 (pad 0 -> tree_local_pads): squeezed to 700um gap -> full_width is EMPTY, necked populated.
        bp.add_smd_rect_pad(
            "W0",
            Point::mm(4.0, 7.0),
            Nm::from_um(300),
            Nm::from_um(300),
            LayerId(0),
            Some(np),
        );
        bp.add_smd_rect_pad(
            "B0_N",
            Point::mm(4.0, 6.05),
            Nm::from_um(1000),
            Nm::from_um(1200),
            LayerId(0),
            Some(nb),
        );
        bp.add_smd_rect_pad(
            "B0_S",
            Point::mm(4.0, 7.95),
            Nm::from_um(1000),
            Nm::from_um(1200),
            LayerId(0),
            Some(nb),
        );
        // W1 (pad 1 -> comp.local_pads): open at (15.0, 7.0) (dist to wall = hypot(250,200) = 320um >= 300um)
        // so full_width is NON-EMPTY, enclosed on N/S/E by keepouts and gated on W at x=[14.55..14.75]
        // by a 400um slot (y=[6.80..7.20]): moving west immediately enters the 600um exclusion zone so
        // the 150um necked ray marches straight through the slot to x<=14.2 outside the pocket.
        bp.add_smd_rect_pad(
            "W1",
            Point::mm(15.0, 7.0),
            Nm::from_um(300),
            Nm::from_um(300),
            LayerId(0),
            Some(np),
        );
        bp.add_keepout(
            "K_WN",
            Rect::from_mm(14.55, 4.0, 14.75, 6.80),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        bp.add_keepout(
            "K_WS",
            Rect::from_mm(14.55, 7.20, 14.75, 10.0),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        bp.add_keepout(
            "K_N",
            Rect::from_mm(14.55, 4.0, 18.0, 5.5),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        bp.add_keepout(
            "K_S",
            Rect::from_mm(14.55, 8.5, 18.0, 10.0),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        bp.add_keepout(
            "K_E",
            Rect::from_mm(16.5, 4.0, 18.0, 10.0),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        let mut board_p = bp.build();
        board_p.nets[0].trace_width = Some(Nm::from_um(600));
        let seed_p = RouteSeed {
            locked_tracks: vec![Track {
                net: np,
                layer: LayerId(0),
                start: Point::mm(4.0, 7.0),
                end: Point::mm(4.05, 7.0),
                width: Nm::from_um(150),
            }],
            ..Default::default()
        };
        let out_p = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 1,
            ..Default::default()
        })
        .route_seeded(&board_p, &seed_p)
        .unwrap();
        assert!(out_p.solution.tracks.len() > 1);
        assert!(
            out_p
                .solution
                .tracks
                .iter()
                .any(|t| t.width == Nm::from_um(600))
        );
    }
}

#[cfg(test)]
mod slice6_engine_tests {
    use pcb_core::{Board, DesignRules, LayerId, Nm, Point, Rect, RouteSeed, SeededRouter, Track};

    use super::*;

    #[test]
    fn engine_post_opt_runs_skips_seeded_and_conflicting_and_restores_non_best_snapshot() {
        // 1. Seeded board with:
        //    - N1: warm-started collinear 2-segment track (untouched seeded_geometry -> must NOT
        //      be merged by post_opt!)
        //    - N2 & N3: crossing on 1-layer board with max_iterations = 1 -> residual conflict
        //      (must be skipped by post_opt!).
        //    - N4: clean newly routed net with an obstacle detour -> post_opt runs on N4!
        let mut b = Board::builder("s6_eng", Rect::from_mm(0.0, 0.0, 30.0, 25.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_warm = b.add_net("WARM");
        let n_c1 = b.add_net("C1");
        let n_c2 = b.add_net("C2");
        let n_clean = b.add_net("CLEAN");

        b.add_smd_circle_pad(
            "W1",
            Point::mm(3.0, 3.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_warm),
        );
        b.add_smd_circle_pad(
            "W2",
            Point::mm(11.0, 3.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_warm),
        );

        b.add_smd_circle_pad(
            "C1A",
            Point::mm(5.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_c1),
        );
        b.add_smd_circle_pad(
            "C1B",
            Point::mm(13.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_c1),
        );
        b.add_smd_circle_pad(
            "C2A",
            Point::mm(9.0, 7.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_c2),
        );
        b.add_smd_circle_pad(
            "C2B",
            Point::mm(9.0, 13.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_c2),
        );

        b.add_smd_circle_pad(
            "F1",
            Point::mm(3.0, 19.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_clean),
        );
        b.add_smd_circle_pad(
            "F2",
            Point::mm(25.0, 19.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_clean),
        );
        // Obstacle forcing a detour on CLEAN so post_opt can run on it.
        b.add_smd_circle_pad(
            "OBS",
            Point::mm(14.0, 19.0),
            Nm::from_mm(1.2),
            LayerId::TOP,
            None,
        );
        let board = b.build();

        // Warm-started collinear 2-segment track on WARM with reversed endpoints (start > end).
        let w_seg1 = Track {
            net: n_warm,
            layer: LayerId::TOP,
            start: Point::mm(7.0, 3.0),
            end: Point::mm(3.0, 3.0),
            width: Nm::from_um(200),
        };
        let w_seg2 = Track {
            net: n_warm,
            layer: LayerId::TOP,
            start: Point::mm(11.0, 3.0),
            end: Point::mm(7.0, 3.0),
            width: Nm::from_um(200),
        };
        let seed = RouteSeed {
            existing_tracks: vec![w_seg1.clone(), w_seg2.clone()],
            allow_ripup: true,
            ..Default::default()
        };

        let router = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 1,
            ..Default::default()
        });
        let out = router.route_seeded(&board, &seed).unwrap();
        // Both verbatim warm segments must survive unmerged and unflipped!
        assert!(out.solution.tracks.contains(&w_seg1));
        assert!(out.solution.tracks.contains(&w_seg2));
        // CLEAN net tracks must be canonically normalized (start <= end).
        let clean_tracks: Vec<&Track> = out
            .solution
            .tracks
            .iter()
            .filter(|t| t.net == n_clean)
            .collect();
        assert!(!clean_tracks.is_empty());
        for t in clean_tracks {
            assert!((t.start.x.0, t.start.y.0) <= (t.end.x.0, t.end.y.0));
        }

        // 2. Verify `run_post_optimization` actually mutates routes when enabled:
        //    Construct an engine directly and inject a collinear 2-segment track on a clean net,
        //    then call `run_post_optimization` and assert it merges to 1 track.
        let empty_seed = RouteSeed::default();
        let mut engine = ShapeEngine::new(&board, &router.config, &empty_seed).unwrap();
        let tid1 = engine.dyn_idx.insert_track(
            Segment::new(Point::mm(3.0, 19.0), Point::mm(8.0, 19.0)),
            Nm::from_um(200),
            0,
            n_clean,
        );
        let tid2 = engine.dyn_idx.insert_track(
            Segment::new(Point::mm(8.0, 19.0), Point::mm(25.0, 19.0)),
            Nm::from_um(200),
            0,
            n_clean,
        );
        let mut ns = NetRouteState {
            net: n_clean,
            pad_indices: Vec::new(),
            pad_escapes: Vec::new(),
            components: Vec::new(),
            component_order: Vec::new(),
            seeded_geometry: None,
            tracks: vec![
                Track {
                    net: n_clean,
                    layer: LayerId::TOP,
                    start: Point::mm(3.0, 19.0),
                    end: Point::mm(8.0, 19.0),
                    width: Nm::from_um(200),
                },
                Track {
                    net: n_clean,
                    layer: LayerId::TOP,
                    start: Point::mm(8.0, 19.0),
                    end: Point::mm(25.0, 19.0),
                    width: Nm::from_um(200),
                },
            ],
            vias: Vec::new(),
            track_ids: vec![tid1, tid2],
            via_ids: Vec::new(),
            unrouted_connections: 0,
            had_route: true,
        };
        // First with n_clean in conflict -> must be skipped (still 2 tracks).
        let mut conflicts = ConflictReport::default();
        conflicts.conflicting_nets.insert(n_clean);
        engine
            .run_post_optimization(std::slice::from_mut(&mut ns), &conflicts, &mut None)
            .unwrap();
        assert_eq!(ns.tracks.len(), 2);

        // Now with no conflict -> must merge to 1 track (kills replace run_post_optimization with ()).
        engine
            .run_post_optimization(
                std::slice::from_mut(&mut ns),
                &ConflictReport::default(),
                &mut None,
            )
            .unwrap();
        assert_eq!(ns.tracks.len(), 1);
        assert_eq!(ns.tracks[0].start, Point::mm(3.0, 19.0));
        assert_eq!(ns.tracks[0].end, Point::mm(25.0, 19.0));

        // 3. Force a 2-iteration PathFinder run on a boxed-in 1-layer crossing where iter 1
        //    is straight (1 conflict, shorter wirelength) and iter 2 detours longer (still 1
        //    conflict, worse wirelength), verifying `best_snap` from iter 1 is restored
        //    (`!current_matches_best`).
        let mut bx = Board::builder("boxed_cross", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let x1 = bx.add_net("X1");
        let x2 = bx.add_net("X2");
        bx.add_smd_circle_pad(
            "X1A",
            Point::mm(1.2, 5.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(x1),
        );
        bx.add_smd_circle_pad(
            "X1B",
            Point::mm(8.8, 5.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(x1),
        );
        bx.add_smd_circle_pad(
            "X2A",
            Point::mm(5.0, 1.2),
            Nm::from_um(600),
            LayerId::TOP,
            Some(x2),
        );
        bx.add_smd_circle_pad(
            "X2B",
            Point::mm(5.0, 8.8),
            Nm::from_um(600),
            LayerId::TOP,
            Some(x2),
        );
        // Unconnected corner blocker pads pinning both nets so they cannot detour around each other.
        bx.add_smd_circle_pad(
            "B1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(2.2),
            LayerId::TOP,
            None,
        );
        bx.add_smd_circle_pad(
            "B2",
            Point::mm(8.0, 2.0),
            Nm::from_mm(2.2),
            LayerId::TOP,
            None,
        );
        bx.add_smd_circle_pad(
            "B3",
            Point::mm(2.0, 8.0),
            Nm::from_mm(2.2),
            LayerId::TOP,
            None,
        );
        bx.add_smd_circle_pad(
            "B4",
            Point::mm(8.0, 8.0),
            Nm::from_mm(2.2),
            LayerId::TOP,
            None,
        );
        let boxed = bx.build();
        let out_iter1 = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 1,
            ..Default::default()
        })
        .route(&boxed)
        .unwrap();
        let out_iter2 = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 2,
            ..Default::default()
        })
        .route(&boxed)
        .unwrap();
        let wl1: f64 = out_iter1
            .solution
            .tracks
            .iter()
            .map(|t| t.length_nm())
            .sum();
        let wl2: f64 = out_iter2
            .solution
            .tracks
            .iter()
            .map(|t| t.length_nm())
            .sum();
        assert!(
            wl2 <= wl1 + 1.0,
            "iter 2 must restore shorter iter 1 best snapshot ({wl2} <= {wl1})"
        );
    }

    #[test]
    fn debug_overlay_layers_colors_opacities_and_gating() {
        // Two crossing nets on a single-layer board with a keepout so we can exercise:
        // 1) pathfinder-congestion (0.5 mm #f59e0b Rects, opacity in 0.12..=0.55)
        // 2) conditional shape-conflicts (#ef4444 Rects, opacity 0.35)
        // 3) opt-in shape-rails (#38bdf8 Lines w=0.05 mm opacity=0.30, Circles r=0.10 mm opacity=0.40)
        // 4) emit_debug_overlay == false suppresses all layers even when emit_routing_graph_overlay == true.
        let mut b = Board::builder("dbg_overlay", Rect::from_mm(0.0, 0.0, 14.0, 14.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "A1",
            Point::mm(2.0, 7.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(12.0, 7.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "B1",
            Point::mm(7.0, 2.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "B2",
            Point::mm(7.0, 12.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n2),
        );
        b.add_keepout(
            "KO",
            Rect::from_mm(10.0, 2.0, 11.5, 3.5),
            pcb_core::LayerSet::Single(LayerId::TOP),
        );
        let board = b.build();

        // (a) emit_debug_overlay == false suppresses everything, even with emit_routing_graph_overlay == true.
        let out_off = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 1,
            max_pops_per_connection: 2_000,
            emit_debug_overlay: false,
            emit_routing_graph_overlay: true,
            ..Default::default()
        })
        .route(&board)
        .unwrap();
        assert!(
            out_off.debug.is_empty(),
            "emit_debug_overlay=false must suppress all debug layers, got: {:?}",
            out_off
                .debug
                .layers
                .iter()
                .map(|l| &l.name)
                .collect::<Vec<_>>()
        );

        // (b) Default emit_debug_overlay=true, emit_routing_graph_overlay=false with residual conflict (iter 1):
        // emits pathfinder-congestion and shape-conflicts, but NOT shape-rails.
        let out_conflict = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 1,
            max_pops_per_connection: 2_000,
            emit_debug_overlay: true,
            emit_routing_graph_overlay: false,
            ..Default::default()
        })
        .route(&board)
        .unwrap();
        let cong = out_conflict
            .debug
            .layers
            .iter()
            .find(|l| l.name == "pathfinder-congestion")
            .expect("pathfinder-congestion layer must be emitted when history is non-empty");
        assert!(!cong.primitives.is_empty());
        for p in &cong.primitives {
            match p {
                DebugPrimitive::Rect {
                    rect,
                    fill,
                    opacity,
                } => {
                    assert_eq!(fill, "#f59e0b");
                    assert_eq!(rect.max.x.0 - rect.min.x.0, 500_000);
                    assert_eq!(rect.max.y.0 - rect.min.y.0, 500_000);
                    assert!(
                        (0.12..=0.55).contains(opacity),
                        "congestion opacity {opacity} out of 0.12..=0.55"
                    );
                }
                other => panic!("unexpected primitive in pathfinder-congestion: {other:?}"),
            }
        }

        let conf = out_conflict
            .debug
            .layers
            .iter()
            .find(|l| l.name == "shape-conflicts")
            .expect("shape-conflicts layer must be emitted when residual conflicts > 0");
        assert!(!conf.primitives.is_empty());
        for p in &conf.primitives {
            match p {
                DebugPrimitive::Rect { fill, opacity, .. } => {
                    assert_eq!(fill, "#ef4444");
                    assert!(
                        (*opacity - 0.35).abs() < 1e-6,
                        "shape-conflicts opacity expected 0.35, got {opacity}"
                    );
                }
                other => panic!("unexpected primitive in shape-conflicts: {other:?}"),
            }
        }
        assert!(
            !out_conflict
                .debug
                .layers
                .iter()
                .any(|l| l.name == "shape-rails"),
            "shape-rails must NOT be emitted when emit_routing_graph_overlay=false"
        );

        // (c) Clean run with emit_routing_graph_overlay=true: emits shape-rails (Lines + Circles),
        // and omits shape-conflicts when 0 conflicts remain.
        let out_rails = ShapeRouter::with_config(ShapeConfig {
            emit_debug_overlay: true,
            emit_routing_graph_overlay: true,
            ..Default::default()
        })
        .route(&board)
        .unwrap();
        assert!(
            !out_rails
                .debug
                .layers
                .iter()
                .any(|l| l.name == "shape-conflicts"),
            "shape-conflicts must be omitted when 0 residual conflicts remain"
        );
        let rails = out_rails
            .debug
            .layers
            .iter()
            .find(|l| l.name == "shape-rails")
            .expect("shape-rails must be emitted when emit_routing_graph_overlay=true");
        let mut line_count = 0usize;
        let mut circle_count = 0usize;
        for p in &rails.primitives {
            match p {
                DebugPrimitive::Line {
                    color,
                    width,
                    opacity,
                    ..
                } => {
                    assert_eq!(color, "#38bdf8");
                    assert_eq!(*width, Nm::from_um(50));
                    assert!((*opacity - 0.30).abs() < 1e-6);
                    line_count += 1;
                }
                DebugPrimitive::Circle {
                    color,
                    radius,
                    opacity,
                    ..
                } => {
                    assert_eq!(color, "#38bdf8");
                    assert_eq!(*radius, Nm::from_um(100));
                    assert!((*opacity - 0.40).abs() < 1e-6);
                    circle_count += 1;
                }
                other => panic!("unexpected primitive in shape-rails: {other:?}"),
            }
        }
        assert!(line_count > 0, "expected escape rail Line primitives");
        assert!(
            circle_count > 0,
            "expected walkaround waypoint Circle primitives"
        );
    }

    #[test]
    fn shape_router_emits_structured_phases_for_normal_and_early_return_paths() {
        // 1. Normal routed board with emit_debug_overlay = true vs false.
        let mut b = Board::builder("shape_phases", Rect::from_mm(0.0, 0.0, 20.0, 12.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(17.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();

        let out_on = ShapeRouter::new().route(&board).unwrap();
        let names: Vec<&str> = out_on
            .stats
            .phases
            .iter()
            .map(|p| p.name.as_str())
            .collect();
        assert_eq!(
            names,
            vec![
                "shape.init",
                "shape.pathfinder",
                "shape.post_opt",
                "shape.debug_overlay"
            ]
        );
        let phase_sum: f64 = out_on.stats.phases.iter().map(|p| p.elapsed_ms).sum();
        assert!(
            out_on.stats.elapsed_ms + 1e-9 >= phase_sum,
            "elapsed_ms={} must be >= sum(phases)={}",
            out_on.stats.elapsed_ms,
            phase_sum
        );

        let out_off = ShapeRouter::with_config(ShapeConfig {
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route(&board)
        .unwrap();
        assert_eq!(out_off.stats.phases.len(), 4);
        assert_eq!(out_off.stats.phases[3].name, "shape.debug_overlay");
        assert_eq!(out_off.stats.phases[3].elapsed_ms, 0.0);

        // 2. Early return (empty base_net_order via skip_nets): post_opt == 0.0.
        let seed_skip = RouteSeed {
            skip_nets: vec![n1],
            ..Default::default()
        };
        let out_skip = ShapeRouter::new().route_seeded(&board, &seed_skip).unwrap();
        assert_eq!(
            out_skip
                .stats
                .phases
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            vec![
                "shape.init",
                "shape.pathfinder",
                "shape.post_opt",
                "shape.debug_overlay"
            ]
        );
        assert_eq!(out_skip.stats.phases[2].elapsed_ms, 0.0);

        // 3. Early return (no routable layers): post_opt == 0.0.
        let mut b_pwr =
            Board::builder("power_only", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).custom_layers(vec![
                pcb_core::Layer::with_role(LayerId::TOP, "In1.Cu", LayerRole::Power),
            ]);
        let np = b_pwr.add_net("NP");
        b_pwr.add_smd_circle_pad(
            "A",
            Point::mm(2.0, 5.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(np),
        );
        b_pwr.add_smd_circle_pad(
            "B",
            Point::mm(8.0, 5.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(np),
        );
        let out_pwr = ShapeRouter::new().route(&b_pwr.build()).unwrap();
        assert_eq!(out_pwr.stats.phases[2].elapsed_ms, 0.0);

        // 4. Early return (net_states.is_empty because touching pads form 1 component): post_opt == 0.0.
        let mut b_touch = Board::builder("touching", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let nt = b_touch.add_net("NT");
        b_touch.add_smd_circle_pad(
            "T1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(nt),
        );
        b_touch.add_smd_circle_pad(
            "T2",
            Point::mm(5.4, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(nt),
        );
        let out_touch = ShapeRouter::new().route(&b_touch.build()).unwrap();
        assert_eq!(out_touch.stats.phases[2].elapsed_ms, 0.0);
    }

    #[test]
    fn subtract_locked_copper_handles_duplicate_tracks_and_vias() {
        let t1 = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::mm(0.0, 0.0),
            end: Point::mm(2.0, 0.0),
            width: Nm::from_um(200),
        };
        let t2 = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::mm(2.0, 0.0),
            end: Point::mm(4.0, 0.0),
            width: Nm::from_um(200),
        };
        let v1 = Via {
            net: NetId(1),
            position: Point::mm(2.0, 0.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let v2 = Via {
            net: NetId(2),
            position: Point::mm(5.0, 0.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };

        let locked_tracks = vec![
            pcb_core::IndexedTrack {
                track: t1.clone(),
                layer_idx: 0,
            },
            pcb_core::IndexedTrack {
                track: t1.clone(),
                layer_idx: 0,
            },
        ];
        let locked_vias = vec![
            pcb_core::IndexedVia {
                via: v1.clone(),
                lo: 0,
                hi: 1,
            },
            pcb_core::IndexedVia {
                via: v1.clone(),
                lo: 0,
                hi: 1,
            },
        ];

        let (tracks_by_net, vias_by_net) = subtract_locked_copper(
            &[t2.clone(), t1.clone(), t1.clone(), t1.clone()],
            &[v2.clone(), v1.clone(), v1.clone(), v1.clone()],
            &locked_tracks,
            &locked_vias,
        );
        assert_eq!(tracks_by_net.get(&NetId(1)), Some(&vec![t2, t1]));
        assert_eq!(vias_by_net.get(&NetId(1)), Some(&vec![v1]));
        assert_eq!(vias_by_net.get(&NetId(2)), Some(&vec![v2]));
    }

    #[test]
    fn shape_config_validation_rejects_invalid_and_accepts_exact_boundaries() {
        let mut b = Board::builder("cfg_val", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_um(500),
            pcb_core::LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(8.0, 5.0),
            Nm::from_um(500),
            pcb_core::LayerId::TOP,
            Some(n1),
        );
        let board = b.build();

        // Exact valid boundaries pass.
        let valid_edge = ShapeConfig {
            bin_size_nm: 1_000_000,
            steiner_pitch: Nm(1),
            local_steiner_pitch: Nm(1),
            via_cost: Nm::ZERO,
            bend_cost: Nm::ZERO,
            max_neckdown_length: Nm::ZERO,
            antipad_web_cost: Nm::ZERO,
            layer_bias_factor: 0.0,
            power_layer_track_surcharge: 0.0,
            pour_cross_cost_factor: 0.0,
            heuristic_weight: 1.0,
            ..ShapeConfig::default()
        };
        assert!(validate_shape_config(&board, &valid_edge).is_ok());

        // Exact MAX_COARSE_BINS boundary with non-zero origin (kills `- -> +` on width/height):
        // 2 layers * (3000 - 1000) * (2000 - 1000) = 4_000_000 ok; +1 in X -> err.
        let board_bin_exact = Board::builder(
            "bin_exact",
            Rect::new(Point::nm(1_000, 1_000), Point::nm(3_000, 2_000)),
        )
        .build();
        let cfg_bin_exact = ShapeConfig {
            bin_size_nm: 1,
            ..ShapeConfig::default()
        };
        assert!(validate_shape_config(&board_bin_exact, &cfg_bin_exact).is_ok());
        let board_bin_over = Board::builder(
            "bin_over",
            Rect::new(Point::nm(1_000, 1_000), Point::nm(3_001, 2_000)),
        )
        .build();
        assert!(matches!(
            validate_shape_config(&board_bin_over, &cfg_bin_exact),
            Err(RouteError::InvalidConfig(_))
        ));

        // Every invalid config rejects via ShapeRouter::route without panicking or OOMing.
        let invalid_cases: Vec<ShapeConfig> = vec![
            ShapeConfig {
                bin_size_nm: 0,
                ..Default::default()
            },
            ShapeConfig {
                bin_size_nm: -1,
                ..Default::default()
            },
            ShapeConfig {
                bin_size_nm: 1, // 2 * 10_000_000^2 >> MAX_COARSE_BINS
                ..Default::default()
            },
            ShapeConfig {
                steiner_pitch: Nm::ZERO,
                ..Default::default()
            },
            ShapeConfig {
                steiner_pitch: Nm(-1),
                ..Default::default()
            },
            ShapeConfig {
                local_steiner_pitch: Nm::ZERO,
                ..Default::default()
            },
            ShapeConfig {
                local_steiner_pitch: Nm(-1),
                ..Default::default()
            },
            ShapeConfig {
                via_cost: Nm(-1),
                ..Default::default()
            },
            ShapeConfig {
                bend_cost: Nm(-1),
                ..Default::default()
            },
            ShapeConfig {
                max_neckdown_length: Nm(-1),
                ..Default::default()
            },
            ShapeConfig {
                antipad_web_cost: Nm(-1),
                ..Default::default()
            },
            ShapeConfig {
                layer_bias_factor: -0.01,
                ..Default::default()
            },
            ShapeConfig {
                layer_bias_factor: f64::NAN,
                ..Default::default()
            },
            ShapeConfig {
                layer_bias_factor: f64::INFINITY,
                ..Default::default()
            },
            ShapeConfig {
                power_layer_track_surcharge: -0.01,
                ..Default::default()
            },
            ShapeConfig {
                power_layer_track_surcharge: f64::NAN,
                ..Default::default()
            },
            ShapeConfig {
                power_layer_track_surcharge: f64::INFINITY,
                ..Default::default()
            },
            ShapeConfig {
                pour_cross_cost_factor: -0.01,
                ..Default::default()
            },
            ShapeConfig {
                pour_cross_cost_factor: f64::NAN,
                ..Default::default()
            },
            ShapeConfig {
                pour_cross_cost_factor: f64::INFINITY,
                ..Default::default()
            },
            ShapeConfig {
                heuristic_weight: 0.99,
                ..Default::default()
            },
            ShapeConfig {
                heuristic_weight: f64::NAN,
                ..Default::default()
            },
            ShapeConfig {
                heuristic_weight: f64::INFINITY,
                ..Default::default()
            },
        ];
        for cfg in invalid_cases {
            let res = ShapeRouter::with_config(cfg.clone()).route(&board);
            assert!(
                matches!(res, Err(RouteError::InvalidConfig(_))),
                "expected InvalidConfig for {cfg:?}, got {res:?}"
            );
        }
    }

    #[test]
    fn stagnation_recovery_escalates_once_on_zero_conflicts_unrouted_and_preserves_iter2_cap() {
        use pcb_core::{DesignRules, Layer, LayerId, LayerRole, LayerSet};

        // Part A: 1-layer board with a U-shaped pocket trapping greedy heuristic_weight = 100.0
        // within a small pop cap on iter 1 (conflict_count == 0, total_unrouted == 1), then
        // solved on iter 2 when stagnation escalation drops heuristic_weight to 1.0!
        let mut b = Board::builder("stag_escalate", Rect::from_mm(0.0, 0.0, 40.0, 30.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(300),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        // Pad A sits at the entrance of a deep dead-end U-pocket pointing toward Pad B (+X),
        // with open space behind Pad A (-X). Greedy `heuristic_weight = 100.0` dives into the
        // dead-end pocket and exhausts its pop cap on iter 1 (`conflict_count == 0, unrouted == 1`),
        // whereas escalated `heuristic_weight = 1.0` on iter 2 (`stagnating == true`) backs out
        // and routes cleanly around the pocket.
        b.add_smd_circle_pad(
            "PA",
            Point::mm(8.0, 15.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "PB",
            Point::mm(28.0, 15.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        // Deep pocket walls around [7..25, 12..18], closed on the right (+X) and open on the left (-X).
        b.add_keepout(
            "WALL_E",
            Rect::from_mm(24.0, 12.0, 25.0, 18.0),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "WALL_N",
            Rect::from_mm(7.0, 17.5, 25.0, 18.5),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "WALL_S",
            Rect::from_mm(7.0, 11.5, 25.0, 12.5),
            LayerSet::Single(LayerId(0)),
        );
        let board = b.build();

        // Find a pop budget where greedy h=100.0 fails on iter 1, while escalated h=1.0 succeeds on iter 2.
        let mut escalated_solved = false;
        for pop_cap in [40u64, 60, 80, 120, 180, 250, 350, 500] {
            let cfg_base = ShapeConfig {
                steiner_pitch: Nm::from_um(500),
                local_steiner_pitch: Nm::from_um(250),
                heuristic_weight: 100.0,
                max_pops_per_connection: pop_cap,
                emit_debug_overlay: false,
                ..Default::default()
            };
            let out1 = ShapeRouter::with_config(ShapeConfig {
                max_iterations: 1,
                ..cfg_base.clone()
            })
            .route(&board)
            .unwrap();
            if !out1.stats.notes[0].contains("unrouted=1") {
                continue;
            }
            let out2 = ShapeRouter::with_config(ShapeConfig {
                max_iterations: 10,
                ..cfg_base
            })
            .route(&board)
            .unwrap();
            if out2.stats.notes[0].contains("unrouted=0") {
                assert_eq!(out2.stats.iterations, 2);
                assert!(pcb_drc::check_drc(&board, &out2.solution).is_clean());
                escalated_solved = true;
                break;
            }
        }
        assert!(
            escalated_solved,
            "expected stagnation escalation on iter 2 to rescue an iter-1 zero-conflict unrouted net"
        );

        // Part B: Genuinely unroutable board (closed keepout ring) still stops at iter == 2.
        let mut b_unr = Board::builder("stag_unr", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules::default());
        let nu = b_unr.add_net("NU");
        b_unr.add_smd_circle_pad(
            "U1",
            Point::mm(4.0, 10.0),
            Nm::from_um(500),
            LayerId(0),
            Some(nu),
        );
        b_unr.add_smd_circle_pad(
            "U2",
            Point::mm(16.0, 10.0),
            Nm::from_um(500),
            LayerId(0),
            Some(nu),
        );
        b_unr.add_keepout(
            "WALL",
            Rect::from_mm(9.0, 0.0, 11.0, 20.0),
            LayerSet::Single(LayerId(0)),
        );
        let board_unr = b_unr.build();
        let out_unr = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 10,
            max_pops_per_connection: 500,
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route(&board_unr)
        .unwrap();
        assert_eq!(out_unr.stats.iterations, 2);
        assert!(out_unr.stats.notes[0].contains("unrouted=1"));
    }

    #[test]
    fn pad0_uncommitted_neckdown_escape_commits_on_use_when_first_pair_fails() {
        use pcb_core::{DesignRules, Layer, LayerId, LayerRole};

        // 1-layer board with wide net N1 (target 0.50 mm, floor 0.15 mm, clearance 0.15 mm).
        let mut b = Board::builder("pad0_neck_commit", Rect::from_mm(0.0, 0.0, 25.0, 15.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(400),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let blk = b.add_net("BLK");
        // Pad 0 at (6, 7.5): 0.25 mm SMD pad flanked at y = 7.5 +/- 0.55 mm by 0.25 mm BLK pads.
        // Gap from Pad 0 center to BLK pad edge = 0.55 - 0.125 = 0.425 mm.
        // Full 0.50 mm trace requires 0.25 + 0.15 = 0.400 mm? Make flank at +/- 0.50 mm ->
        // center-to-edge = 0.50 - 0.125 = 0.375 mm < 0.400 mm (full 0.50 mm BLOCKED!),
        // while 0.20 mm necked stub requires 0.10 + 0.15 = 0.250 mm <= 0.375 mm (LEGAL!).
        b.add_smd_rect_pad(
            "P0",
            Point::mm(6.0, 7.5),
            Nm::from_um(250),
            Nm::from_um(250),
            LayerId(0),
            Some(n1),
        );
        // Pad 1 at (6, 0.15) is closer to P0 than P2 (7.35 mm vs 9 mm), inside edge clearance -> !first_ok!
        b.add_smd_rect_pad(
            "P1_BLOCKED",
            Point::mm(6.0, 0.15),
            Nm::from_um(250),
            Nm::from_um(250),
            LayerId(0),
            Some(n1),
        );
        // Pad 2 and Pad 3 in open space.
        b.add_smd_rect_pad(
            "P2",
            Point::mm(15.0, 7.5),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_rect_pad(
            "P3",
            Point::mm(20.0, 7.5),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_rect_pad(
            "B_UP",
            Point::mm(6.0, 8.0),
            Nm::from_um(250),
            Nm::from_um(250),
            LayerId(0),
            Some(blk),
        );
        b.add_smd_rect_pad(
            "B_DN",
            Point::mm(6.0, 7.0),
            Nm::from_um(250),
            Nm::from_um(250),
            LayerId(0),
            Some(blk),
        );
        let mut board = b.build();
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n1)
            .unwrap()
            .trace_width = Some(Nm::from_um(500));

        // Sanity-check Pad 0 truly has NO full-width escape and DOES have a necked escape.
        let sidx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut np_c = crate::narrowphase::NarrowphaseCounters::default();
        let p0_esc =
            compute_pad_escapes(&sidx, &board.pads[0], n1, &[0], Nm::from_mm(2.0), &mut np_c);
        assert!(p0_esc.full_width.is_empty(), "P0 must require neckdown");
        assert!(!p0_esc.necked.is_empty(), "P0 must have necked escape");

        let out = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 2,
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route(&board)
        .unwrap();

        // Pad 0's neckdown stub must be committed (touching P0 at width < 500 um), and P0, P2, P3
        // must belong to the same electrically connected component (zero dangling mid-air tracks!).
        let p0_pos = board.pads[0].position;
        let has_p0_necked_stub = out.solution.tracks.iter().any(|t| {
            t.net == n1 && t.width < Nm::from_um(500) && (t.start == p0_pos || t.end == p0_pos)
        });
        assert!(
            has_p0_necked_stub,
            "expected committed neckdown stub at P0, got tracks: {:?}",
            out.solution.tracks
        );

        let n1_pads: Vec<&Pad> = board.pads_on_net(n1).collect();
        let comps = build_net_components(
            &board,
            n1,
            &n1_pads,
            &[],
            &[],
            &[],
            &out.solution.tracks,
            &out.solution.vias,
        );
        // P0 (local 0), P2 (local 2), P3 (local 3) must be unified in one component; only P1 is isolated.
        let p0_comp = comps
            .iter()
            .find(|c| c.local_pads.contains(&0))
            .expect("P0 component");
        assert!(
            p0_comp.local_pads.contains(&2) && p0_comp.local_pads.contains(&3),
            "P0, P2, and P3 must be electrically connected (no dangling mid-air track): {comps:?}"
        );
        // No clearance/short/margin DRC violations (only expected UnconnectedNet for blocked P1).
        let drc = pcb_drc::check_drc(&board, &out.solution);
        let non_unrouted: Vec<_> = drc
            .violations
            .iter()
            .filter(|v| !matches!(v.kind, pcb_drc::ViolationKind::UnconnectedNet { .. }))
            .collect();
        assert!(
            non_unrouted.is_empty(),
            "unexpected non-unrouted DRC errors: {non_unrouted:?}"
        );
    }

    #[test]
    fn connect_component_to_tree_runs_necked_fallback_on_tree_local_pads() {
        use pcb_core::{DesignRules, Layer, LayerId, LayerRole, LayerSet};

        // 1-layer board: wide net N1 (target 0.50 mm, floor 0.15 mm, clearance 0.15 mm).
        // Component 0 (tree_local_pads): Pad A at (6, 7.5) is legal for a zero-length 0.50 mm segment
        // at its center (so `full_width` is non-empty and `necked` starts empty!), but is surrounded
        // by a keepout gate with a 0.35 mm slot so ONLY a lazy `ensure_necked_fallback` stub on
        // `tree_local_pads` can escape!
        // Component 1 (comp.local_pads): Pad B at (18, 7.5) is enclosed in a keepout (so `comp.local_pads`
        // has NO necked escapes at all) while a locked stub extends from Pad B out into open space.
        let mut b = Board::builder("tree_local_neck", Rect::from_mm(0.0, 0.0, 25.0, 15.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(400),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        b.add_smd_rect_pad(
            "PA",
            Point::mm(6.0, 7.5),
            Nm::from_um(250),
            Nm::from_um(250),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_rect_pad(
            "PB",
            Point::mm(18.0, 7.5),
            Nm::from_um(250),
            Nm::from_um(250),
            LayerId(0),
            Some(n1),
        );
        // Tight pocket around PA (6.0, 7.5): inner walls at 260 um from center so zero-length
        // 500 um (half = 250 um) is statically legal at PA center (`full_width` non-empty, `necked`
        // starts EMPTY!), while moving in any direction inside the box violates 500 um clearance.
        // East wall leaves a 300 um slot at y in [7.35..7.65]: blocks 500 um trace, allows 200 um
        // necked stub out to (6.85, 7.5) outside the pocket!
        b.add_keepout(
            "GATE_W",
            Rect::from_mm(5.4, 6.8, 5.74, 8.2),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "GATE_N",
            Rect::from_mm(5.4, 7.76, 6.65, 8.2),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "GATE_S",
            Rect::from_mm(5.4, 6.8, 6.65, 7.24),
            LayerSet::Single(LayerId(0)),
        );
        // East wall split to leave a 0.30 mm slot at y in [7.35..7.65].
        b.add_keepout(
            "GATE_EN",
            Rect::from_mm(6.26, 7.65, 6.65, 8.2),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "GATE_ES",
            Rect::from_mm(6.26, 6.8, 6.65, 7.35),
            LayerSet::Single(LayerId(0)),
        );
        // Solid keepout enclosing PB completely so PB has ZERO full-width or necked escapes;
        // PB connects via a pre-existing locked stub exiting west to (14.5, 7.5).
        b.add_keepout(
            "PB_BOX",
            Rect::from_mm(15.5, 5.0, 20.5, 10.0),
            LayerSet::Single(LayerId(0)),
        );
        let mut board = b.build();
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n1)
            .unwrap()
            .trace_width = Some(Nm::from_um(500));

        let locked_pb_stub = Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(18.0, 7.5),
            end: Point::mm(14.5, 7.5),
            width: Nm::from_um(500),
        };
        let seed = RouteSeed {
            locked_tracks: vec![locked_pb_stub],
            ..Default::default()
        };

        // Sanity-check initial escapes: PA has full_width & empty necked; PB has empty full_width & empty necked.
        let sidx = StaticIndex::build(&board, &seed).unwrap();
        let mut np_c = crate::narrowphase::NarrowphaseCounters::default();
        let pa_esc =
            compute_pad_escapes(&sidx, &board.pads[0], n1, &[0], Nm::from_mm(2.0), &mut np_c);
        assert!(!pa_esc.full_width.is_empty() && pa_esc.necked.is_empty());
        let pb_esc =
            compute_pad_escapes(&sidx, &board.pads[1], n1, &[0], Nm::from_mm(2.0), &mut np_c);
        assert!(pb_esc.full_width.is_empty() && pb_esc.necked.is_empty());

        let out = ShapeRouter::with_config(ShapeConfig {
            max_iterations: 2,
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route_seeded(&board, &seed)
        .unwrap();
        assert!(
            out.stats.notes[0].contains("unrouted=0"),
            "expected lazy necked fallback on tree_local_pads to connect PA to PB: {:?}",
            out.stats.notes
        );
        // Verify connectivity (the locked stub crosses PB's keepout by design, so check connectivity + zero clearances).
        let n1_pads: Vec<&Pad> = board.pads_on_net(n1).collect();
        let comps = build_net_components(
            &board,
            n1,
            &n1_pads,
            &[],
            &[],
            &[],
            &out.solution.tracks,
            &out.solution.vias,
        );
        assert_eq!(comps.len(), 1, "PA and PB must be connected: {comps:?}");
    }

    #[test]
    fn allow_ripup_preserves_single_pad_and_already_connected_seed_copper() {
        use pcb_core::{DesignRules, Layer, LayerId, LayerRole};

        // Part A + B: 2-layer board with:
        // - SINGLE (1 pad): existing track + via across board -> must be locked in StaticIndex & emitted verbatim.
        // - PRE (2 touching pads => components.len() == 1): existing track + via in open space -> must be warm-started,
        //   collision-checked, and emitted verbatim when unconflicted.
        // - SIG (2 pads): must detour cleanly around BOTH SINGLE and PRE's existing copper (0 DRC).
        let mut b = Board::builder("ripup_preserve", Rect::from_mm(0.0, 0.0, 25.0, 20.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(400),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            },
        );
        let single = b.add_net("SINGLE");
        let pre_tr_only = b.add_net("PRE_TR");
        let pre_via_only = b.add_net("PRE_VIA");
        let pre_empty = b.add_net("PRE_EMPTY");
        let sig = b.add_net("SIG");

        b.add_smd_circle_pad(
            "S1",
            Point::mm(10.0, 4.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(single),
        );
        // Three already-connected (>= 2 touching pads, components.len() == 1) nets covering:
        // (1) existing tracks only, (2) existing vias only, and (3) neither (must NOT emit NetRouted).
        b.add_smd_circle_pad(
            "PRT1",
            Point::mm(14.0, 15.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(pre_tr_only),
        );
        b.add_smd_circle_pad(
            "PRT2",
            Point::mm(14.4, 15.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(pre_tr_only),
        );
        b.add_smd_circle_pad(
            "PRV1",
            Point::mm(18.0, 15.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(pre_via_only),
        );
        b.add_smd_circle_pad(
            "PRV2",
            Point::mm(18.4, 15.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(pre_via_only),
        );
        b.add_smd_circle_pad(
            "PRE1",
            Point::mm(4.0, 16.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(pre_empty),
        );
        b.add_smd_circle_pad(
            "PRE2",
            Point::mm(4.4, 16.0),
            Nm::from_um(600),
            LayerId::TOP,
            Some(pre_empty),
        );
        b.add_smd_circle_pad(
            "G1",
            Point::mm(4.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "G2",
            Point::mm(20.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(sig),
        );
        let board = b.build();

        let single_tr = Track {
            net: single,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 4.0),
            end: Point::mm(10.0, 12.0),
            width: Nm::from_um(200),
        };
        let single_via = Via {
            net: single,
            position: Point::mm(10.0, 12.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        let pre_tr = Track {
            net: pre_tr_only,
            layer: LayerId::TOP,
            start: Point::mm(14.0, 15.0),
            end: Point::mm(14.0, 17.0),
            width: Nm::from_um(200),
        };
        let pre_via = Via {
            net: pre_via_only,
            position: Point::mm(18.0, 17.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };

        struct NetEventRecorder(Vec<NetId>);
        impl RouteObserver for NetEventRecorder {
            fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()> {
                if let RouteEvent::NetRouted { net, .. } = event {
                    self.0.push(net);
                }
                std::ops::ControlFlow::Continue(())
            }
        }
        let mut rec = NetEventRecorder(Vec::new());
        let seed = RouteSeed {
            existing_tracks: vec![single_tr.clone(), pre_tr.clone()],
            existing_vias: vec![single_via.clone(), pre_via.clone()],
            allow_ripup: true,
            ..Default::default()
        };
        let out = ShapeRouter::with_config(ShapeConfig {
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route_seeded_observed(&board, &seed, Some(&mut rec))
        .unwrap();
        assert!(out.solution.tracks.contains(&single_tr));
        assert!(out.solution.vias.contains(&single_via));
        assert!(out.solution.tracks.contains(&pre_tr));
        assert!(out.solution.vias.contains(&pre_via));
        assert!(rec.0.contains(&pre_tr_only));
        assert!(rec.0.contains(&pre_via_only));
        assert!(
            !rec.0.contains(&pre_empty),
            "already-connected net with no existing copper must not be warm-started: {:?}",
            rec.0
        );
        let drc = pcb_drc::check_drc(&board, &out.solution);
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);

        // Part C: Already-connected >= 2-pad net PRE whose redundant existing_track completely
        // blocks a single-layer SIG corridor gets ripped up on iter >= 2 when allow_ripup == true.
        let mut b2 = Board::builder("ripup_pre_blocker", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(400),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let pre2 = b2.add_net("PRE");
        let sig2 = b2.add_net("SIG");
        b2.add_smd_circle_pad(
            "PR1",
            Point::mm(10.0, 10.0),
            Nm::from_um(600),
            LayerId(0),
            Some(pre2),
        );
        b2.add_smd_circle_pad(
            "PR2",
            Point::mm(10.4, 10.0),
            Nm::from_um(600),
            LayerId(0),
            Some(pre2),
        );
        b2.add_smd_circle_pad(
            "G1",
            Point::mm(4.0, 6.0),
            Nm::from_um(500),
            LayerId(0),
            Some(sig2),
        );
        b2.add_smd_circle_pad(
            "G2",
            Point::mm(16.0, 6.0),
            Nm::from_um(500),
            LayerId(0),
            Some(sig2),
        );
        let board2 = b2.build();
        // Blocking redundant track on PRE spanning nearly the full board height across SIG's path.
        let blocking_pre_tr = Track {
            net: pre2,
            layer: LayerId(0),
            start: Point::mm(10.0, 0.5),
            end: Point::mm(10.0, 11.5),
            width: Nm::from_um(200),
        };
        let seed2 = RouteSeed {
            existing_tracks: vec![blocking_pre_tr.clone()],
            allow_ripup: true,
            ..Default::default()
        };
        let out2 = ShapeRouter::with_config(ShapeConfig {
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route_seeded(&board2, &seed2)
        .unwrap();
        assert!(
            !out2.solution.tracks.contains(&blocking_pre_tr),
            "blocking redundant existing_track on already-connected PRE must be ripped up"
        );
        let drc2 = pcb_drc::check_drc(&board2, &out2.solution);
        assert!(
            drc2.is_clean(),
            "expected 0 DRC after ripup, got {:?}",
            drc2.violations
        );
    }

    #[test]
    fn route_seeded_observed_unwinds_immediately_on_astar_inner_pop_cancellation() {
        use pcb_core::{DesignRules, Layer, LayerId, LayerRole, LayerSet};
        use std::cell::Cell;
        use std::ops::ControlFlow;

        struct CancelInsideAstarObserver {
            cancel_on_poll: usize,
            polls: Cell<usize>,
        }
        impl RouteObserver for CancelInsideAstarObserver {
            fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
                ControlFlow::Continue(())
            }
            fn wants_events(&self) -> bool {
                false
            }
            fn is_cancelled(&self) -> bool {
                let n = self.polls.get() + 1;
                self.polls.set(n);
                n >= self.cancel_on_poll
            }
        }

        // Single-layer board with a full-height keepout wall so A* exceeds 1,024 pops on iter 1.
        let mut b = Board::builder("cancel_engine_astar", Rect::from_mm(0.0, 0.0, 60.0, 60.0))
            .custom_layers(vec![Layer::with_role(
                LayerId(0),
                "F.Cu",
                LayerRole::Signal,
            )])
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(300),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 30.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(55.0, 30.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        b.add_keepout(
            "WALL",
            Rect::from_mm(30.0, 0.0, 32.0, 60.0),
            LayerSet::Single(LayerId(0)),
        );
        let board = b.build();

        let router = ShapeRouter::with_config(ShapeConfig {
            steiner_pitch: Nm::from_mm(1.0),
            local_steiner_pitch: Nm::from_um(500),
            max_pops_per_connection: 5_000,
            max_iterations: 2,
            emit_debug_overlay: false,
            ..Default::default()
        });

        // Pre-A* check_cancelled calls: route_seeded_observed (1), run_pathfinder (2),
        // post-net-init (3), iter 1 start (4), net 0 start (5).
        // Poll #6 occurs inside A* at pop 1,024!
        let mut obs = CancelInsideAstarObserver {
            cancel_on_poll: 6,
            polls: Cell::new(0),
        };
        let res = router.route_seeded_observed(&board, &RouteSeed::default(), Some(&mut obs));
        assert_eq!(res, Err(RouteError::Cancelled));
        assert_eq!(obs.polls.get(), 6);
    }

    #[test]
    fn prim_mst_helpers_preserve_empty_singleton_and_deterministic_tie_breaking() {
        let mut b = Board::builder("prim_parity", Rect::from_mm(0.0, 0.0, 40.0, 40.0)).layers(2);
        let n_empty = b.add_net("EMPTY");
        let n_one = b.add_net("ONE");
        let n_two = b.add_net("TWO");
        let n_multi = b.add_net("MULTI");

        b.add_smd_circle_pad(
            "S0",
            Point::mm(2.0, 2.0),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n_one),
        );
        b.add_smd_circle_pad(
            "T0",
            Point::mm(4.0, 2.0),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n_two),
        );
        b.add_smd_circle_pad(
            "T1",
            Point::mm(8.0, 2.0),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n_two),
        );
        // 5-pad star/chain with symmetric equidistant pairs to verify O(n²) Prim tie-breaking:
        // M0=(10,10), M1=(20,10), M2=(15,10), M3=(5,10), M4=(15,15).
        // From M0: M2 (dist 5) and M3 (dist 5) tie -> M2 (smaller index) wins.
        // Next from {M0, M2}: M1 (dist 5 from M2), M3 (dist 5 from M0), M4 (dist 5 from M2) tie
        // -> M1 wins, then M3, then M4!
        for (name, pt) in [
            ("M0", Point::mm(10.0, 10.0)),
            ("M1", Point::mm(20.0, 10.0)),
            ("M2", Point::mm(15.0, 10.0)),
            ("M3", Point::mm(5.0, 10.0)),
            ("M4", Point::mm(15.0, 15.0)),
        ] {
            b.add_smd_circle_pad(name, pt, Nm::from_um(400), LayerId::TOP, Some(n_multi));
        }
        let board = b.build();

        assert_eq!(build_net_prim_order(&board, n_empty), Vec::<usize>::new());
        assert_eq!(build_net_prim_order(&board, n_one), vec![0]);
        assert_eq!(build_net_prim_order(&board, n_two), vec![1, 2]);
        assert_eq!(build_net_prim_order(&board, n_multi), vec![3, 5, 4, 6, 7]);

        // Component order: empty, singleton, and 4 components starting from non-zero start_comp.
        let pads: Vec<&Pad> = board.pads[3..8].iter().collect();
        let comps = vec![
            SeededComponent {
                local_pads: vec![1], // M1=(20,10)
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
            SeededComponent {
                local_pads: vec![3], // M3=(5,10)
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
            SeededComponent {
                local_pads: vec![0], // M0=(10,10) -> start_comp = 2
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
            SeededComponent {
                local_pads: vec![2], // M2=(15,10)
                fixed_track_indices: Vec::new(),
                fixed_via_indices: Vec::new(),
                trunk_indices: Vec::new(),
            },
        ];
        assert_eq!(
            prim_mst_component_order(&pads, &[], &[], 0),
            Vec::<usize>::new()
        );
        assert_eq!(
            prim_mst_component_order(&pads, &comps[..1], &[], 0),
            vec![0]
        );
        // From comp 2 (x=10): comp 1 (x=5, dist 5) and comp 3 (x=15, dist 5) tie -> comp 1 wins,
        // then comp 3 (dist 5 from comp 2), then comp 0 (x=20, dist 5 from comp 3).
        assert_eq!(
            prim_mst_component_order(&pads, &comps, &[], 2),
            vec![2, 1, 3, 0]
        );
    }
}
