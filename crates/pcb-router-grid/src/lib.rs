//! Octilinear multi-layer grid A\* PCB router with PathFinder negotiated congestion.

#![warn(missing_docs)]

mod astar;
mod emit;
mod grid;
mod obstacles;
mod pour_penalties;
mod seed;

use std::time::Instant;

use pcb_core::{Board, Nm, RouteError, RouteOutput, RouteSeed, RouteStats, Router, SeededRouter};

use crate::grid::GridEngine;

/// Configuration parameters for [`GridRouter`].
#[derive(Clone, Debug)]
pub struct GridConfig {
    /// Grid cell spacing (pitch). Smaller values increase precision at higher CPU/memory cost.
    pub pitch: Nm,
    /// Maximum PathFinder negotiation iterations before giving up.
    pub max_iterations: u32,
    /// Base cost of a single orthogonal grid step (in internal cost units).
    pub ortho_cost: u32,
    /// Base cost of a single 45-degree diagonal step (~sqrt(2) * ortho_cost).
    pub diag_cost: u32,
    /// Penalty for switching layers via a plated via.
    pub via_cost: u32,
    /// Slight penalty for turning/changing direction to encourage straight runs.
    pub bend_cost: u32,
    /// Slight directional preference (horizontal on even layers, vertical on odd layers).
    pub layer_bias_cost: u32,
    /// Soft penalty per orthogonal step for foreign-net tracks inside a penalized **Zone Outline**
    /// (scaled proportionally to `diag_cost / ortho_cost` for diagonal steps; `0` disables).
    pub pour_cross_cost: u32,
    /// Soft penalty per offending foreign **Anti-Pad** neighbor on a `LayerRole::Power` layer
    /// when a foreign **Through-Via** leaves less than `zone.min_thickness` of copper web
    /// (capped at `2 * antipad_web_cost`; `0` disables).
    pub antipad_web_cost: u32,
    /// Maximum continuous Euclidean length of a pad-entry **Neckdown** or Tier-2 off-grid stub.
    pub max_neckdown_length: Nm,
    /// Emit PathFinder congestion history heatmap in `RouteOutput::debug`.
    pub emit_debug_overlay: bool,
}

impl Default for GridConfig {
    fn default() -> Self {
        Self {
            pitch: Nm::from_um(250), // 0.25 mm
            max_iterations: 40,
            ortho_cost: 100,
            diag_cost: 141,
            via_cost: 900,
            bend_cost: 20,
            layer_bias_cost: 15,
            pour_cross_cost: 40,
            antipad_web_cost: 150,
            max_neckdown_length: Nm::from_mm(2.0),
            emit_debug_overlay: true,
        }
    }
}

/// Multi-layer octilinear grid A\* PCB router using PathFinder negotiated congestion.
#[derive(Clone, Debug, Default)]
pub struct GridRouter {
    /// Grid spacing, PathFinder iteration cap, and routing cost weights.
    pub config: GridConfig,
}

impl GridRouter {
    /// Create a new [`GridRouter`] with the given [`GridConfig`].
    pub fn new(config: GridConfig) -> Self {
        Self { config }
    }
}

impl Router for GridRouter {
    fn name(&self) -> &str {
        "grid-pathfinder"
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        self.route_seeded(board, &RouteSeed::default())
    }
}

impl SeededRouter for GridRouter {
    fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
        let start = Instant::now();
        board.validate()?;

        let mut engine = GridEngine::new_seeded(board, &self.config, seed)?;
        let (solution, iterations, debug) = engine.run()?;
        let estimated_heap_bytes = Some(engine.heap_bytes() as u64);

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms: start.elapsed().as_secs_f64() * 1000.0,
                iterations,
                estimated_heap_bytes,
                notes: vec![
                    format!(
                        "grid={}x{}x{} pitch={}",
                        engine.geom.nx, engine.geom.ny, engine.geom.nl, self.config.pitch
                    ),
                    format!(
                        "astar_pops={} heap_pops={}",
                        engine.total_astar_pops, engine.total_astar_heap_pops
                    ),
                ],
            },
            debug,
        })
    }
}
