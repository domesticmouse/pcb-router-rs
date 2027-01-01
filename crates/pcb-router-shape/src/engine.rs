//! Stateless `Send + Sync` [`ShapeRouter`] and per-call [`ShapeEngine`] implementing
//! Hybrid C2 continuous octilinear routing with decoupled PathFinder negotiated congestion
//! and rip-up-and-reroute (ADR-0015 / #176, #179, #185).

mod net_route;
mod pathfinder;
#[cfg(test)]
mod tests;
mod trunks;

use std::mem::size_of;
use std::time::Duration;

use pcb_core::observe::check_cancelled;
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::time::{ElapsedTimer, duration_to_ms};
use pcb_core::{
    Board, DebugLayer, DebugOverlay, DebugPrimitive, IndexedPlaneTrunk, LayerRole, NetId, Nm,
    PhaseTiming, Point, Rect, RouteError, RouteObserver, RouteOutput, RouteSeed, RouteStats,
    Router, RoutingSolution, SeededRouter, Track, Via, resolve_layer_index,
};
use rustc_hash::FxHashSet;

use self::trunks::IndexedTrunkAccel;
use crate::astar::{AstarCounters, AstarParams, AstarScratch};
use crate::congestion::{ConflictReport, SparseHistoryMap};
use crate::inflation::{OctEnvelope, OffsetSide, polygon_walkaround_vertices};
use crate::pour_penalties::{
    DEFAULT_ANTIPAD_WEB_COST_NM, DEFAULT_CASE3_POUR_CROSS_COST_FACTOR,
    DEFAULT_POUR_CROSS_COST_FACTOR, PourPenalties,
};
use crate::rails::EscapeRails;
use crate::spatial::{
    CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynamicSpatialIndex, MAX_COARSE_BINS, StaticIndex,
};

/// Default maximum PathFinder rip-up-and-reroute iterations (ADR-0015 / #176).
pub const DEFAULT_MAX_ITERATIONS: u32 = 40;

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
    /// Fractional length surcharge for foreign-net segments crossing Case-2 partial-layer
    /// penalized **Zone Outlines** (default `0.40` = `+40%`; `0.0` disables with zero
    /// allocation; ADR-0011 / #171).
    pub pour_cross_cost_factor: f64,
    /// Fractional length surcharge for foreign-net segments crossing Case-3 all-layer
    /// dual-pour **Reference Plane** **Zone Outlines** (default `0.22` = `+22%`; `0.0`
    /// disables with zero allocation; ADR-0011 / #417).
    pub case3_pour_cross_cost_factor: f64,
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
            case3_pour_cross_cost_factor: DEFAULT_CASE3_POUR_CROSS_COST_FACTOR,
            antipad_web_cost: Nm(DEFAULT_ANTIPAD_WEB_COST_NM),
            enable_via_minimization: true,
            enable_trace_spreading: true,
            emit_debug_overlay: true,
            emit_routing_graph_overlay: false,
        }
    }
}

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
    if !config.case3_pour_cross_cost_factor.is_finite() || config.case3_pour_cross_cost_factor < 0.0
    {
        return Err(RouteError::InvalidConfig(format!(
            "case3_pour_cross_cost_factor must be finite and >= 0.0 (got {})",
            config.case3_pour_cross_cost_factor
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
        let pour_penalties = PourPenalties::with_case3_factor(
            board,
            &static_idx,
            config.pour_cross_cost_factor,
            config.case3_pour_cross_cost_factor,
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
