//! Octilinear multi-layer grid A\* PCB router with PathFinder negotiated congestion.

#![warn(missing_docs)]

mod astar;
mod emit;
mod grid;
mod obstacles;
mod pour_penalties;
mod seed;

use pcb_core::observe::check_cancelled;
use pcb_core::time::ElapsedTimer;
use pcb_core::{
    Board, Nm, PhaseTiming, RouteError, RouteObserver, RouteOutput, RouteSeed, RouteStats, Router,
    SeededRouter,
};

use crate::grid::GridEngine;

fn compute_ns_per_pop(pathfinder_ms: f64, pops: u64) -> f64 {
    if pops == 0 {
        0.0
    } else {
        (pathfinder_ms * 1e6) / pops as f64
    }
}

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
    /// Slight directional preference per layer (horizontal on even layers and vertical on odd
    /// layers by default, or aligned with the **Board Outline**'s long axis on ADR-0011 Case-3
    /// boards).
    pub layer_bias_cost: u32,
    /// Soft penalty per orthogonal step for foreign-net tracks inside a Case-2 partial-layer
    /// penalized **Zone Outline** (scaled proportionally to `diag_cost / ortho_cost` for
    /// diagonal steps; `0` disables; ADR-0011).
    pub pour_cross_cost: u32,
    /// Soft penalty per orthogonal step for foreign-net tracks inside a Case-3 all-layer
    /// dual-pour **Reference Plane** **Zone Outline** (scaled proportionally to
    /// `diag_cost / ortho_cost` for diagonal steps; `0` disables; ADR-0011).
    pub case3_pour_cross_cost: u32,
    /// Soft penalty per offending foreign **Anti-Pad** neighbor on a `LayerRole::Power` layer
    /// when a foreign **Through-Via** leaves less than `zone.min_thickness` of copper web
    /// (capped at `2 * antipad_web_cost`; `0` disables).
    pub antipad_web_cost: u32,
    /// Soft orthogonal step surcharge applied on `LayerRole::Power` layers when
    /// `RouteSeed::allow_power_layer_tracks` is `true` (scaled proportionally to
    /// `diag_cost / ortho_cost` for diagonal steps; `0` disables).
    pub power_layer_track_cost: u32,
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
            case3_pour_cross_cost: 19,
            antipad_web_cost: 150,
            power_layer_track_cost: 250,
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
        let mut engine = GridEngine::new_seeded(board, &self.config, seed)?;
        let init_ms = init_start.elapsed_ms();

        let outcome = engine.run(observer)?;
        let estimated_heap_bytes = Some(engine.heap_bytes() as u64);
        let elapsed_ms = start.elapsed_ms();
        let ns_per_pop = compute_ns_per_pop(outcome.pathfinder_ms, outcome.pops);

        Ok(RouteOutput {
            solution: outcome.solution,
            stats: RouteStats {
                elapsed_ms,
                iterations: outcome.iterations,
                estimated_heap_bytes,
                notes: vec![
                    format!(
                        "grid={}x{}x{} pitch={}",
                        engine.geom.nx, engine.geom.ny, engine.geom.nl, self.config.pitch
                    ),
                    format!(
                        "pops={} pushes={} ripups={} ns_per_pop={:.1}",
                        outcome.pops, outcome.pushes, outcome.ripups, ns_per_pop
                    ),
                ],
                phases: vec![
                    PhaseTiming {
                        name: "grid.init".to_string(),
                        elapsed_ms: init_ms,
                    },
                    PhaseTiming {
                        name: "grid.pathfinder".to_string(),
                        elapsed_ms: outcome.pathfinder_ms,
                    },
                    PhaseTiming {
                        name: "grid.emit".to_string(),
                        elapsed_ms: outcome.emit_ms,
                    },
                    PhaseTiming {
                        name: "grid.debug_overlay".to_string(),
                        elapsed_ms: outcome.debug_overlay_ms,
                    },
                ],
            },
            debug: outcome.debug,
        })
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{LayerId, Point, Rect};

    use super::*;

    #[test]
    fn duration_to_ms_and_ns_per_pop_compute_exact_values() {
        use pcb_core::time::duration_to_ms;
        use std::time::Duration;

        assert!((duration_to_ms(Duration::from_millis(25)) - 25.0).abs() < 1e-9);
        assert!((duration_to_ms(Duration::from_micros(500)) - 0.5).abs() < 1e-9);
        assert_eq!(compute_ns_per_pop(12.5, 0), 0.0);
        assert!((compute_ns_per_pop(2.5, 1_000) - 2_500.0).abs() < 1e-9);
    }

    #[test]
    fn grid_router_emits_phases_and_zero_pop_counter_note() {
        // Board with no 2-pin routable nets -> pops == 0, pushes == 0, ripups == 0.
        let mut b = Board::builder("grid_empty", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();

        let out = GridRouter::new(GridConfig {
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route(&board)
        .unwrap();

        let names: Vec<&str> = out.stats.phases.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(
            names,
            vec![
                "grid.init",
                "grid.pathfinder",
                "grid.emit",
                "grid.debug_overlay"
            ]
        );
        assert_eq!(out.stats.phases[3].elapsed_ms, 0.0);
        assert!(
            out.stats
                .notes
                .iter()
                .any(|n| n == "pops=0 pushes=0 ripups=0 ns_per_pop=0.0"),
            "unexpected notes: {:?}",
            out.stats.notes
        );
    }

    #[test]
    fn grid_router_emits_phases_and_search_counters_including_ripups_and_vias() {
        // Single-layer crossing pair forces PathFinder congestion + ripups on a 2-layer board
        // (and exercises via pushes on a 2-layer stackup).
        let mut b = Board::builder("grid_crossing", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(2);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "A1",
            Point::mm(2.0, 6.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(10.0, 6.0),
            Nm::from_mm(0.8),
            LayerId::BOTTOM,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "B1",
            Point::mm(6.0, 2.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "B2",
            Point::mm(6.0, 10.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        let out = GridRouter::new(GridConfig {
            pitch: Nm::from_mm(0.5),
            emit_debug_overlay: true,
            ..Default::default()
        })
        .route(&board)
        .unwrap();

        let names: Vec<&str> = out.stats.phases.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(
            names,
            vec![
                "grid.init",
                "grid.pathfinder",
                "grid.emit",
                "grid.debug_overlay"
            ]
        );
        let phase_sum: f64 = out.stats.phases.iter().map(|p| p.elapsed_ms).sum();
        assert!(
            out.stats.elapsed_ms + 1e-9 >= phase_sum,
            "elapsed_ms={} must be >= sum(phases)={}",
            out.stats.elapsed_ms,
            phase_sum
        );

        let counter_note = out
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("pops="))
            .expect("missing search counter note");
        let mut pops = 0u64;
        let mut pushes = 0u64;
        let mut ripups = 0u64;
        for part in counter_note.split_whitespace() {
            if let Some(v) = part.strip_prefix("pops=") {
                pops = v.parse().unwrap();
            } else if let Some(v) = part.strip_prefix("pushes=") {
                pushes = v.parse().unwrap();
            } else if let Some(v) = part.strip_prefix("ripups=") {
                ripups = v.parse().unwrap();
            }
        }
        assert!(pops > 10, "expected pops > 10, got {counter_note}");
        assert!(pushes > pops, "expected pushes > pops, got {counter_note}");
        assert!(
            !out.solution.vias.is_empty(),
            "crossing pair on 2-layer board should transition layers via a via"
        );
        // Verify ripups counter triggers on a 1-layer unresolvable crossing board.
        let mut b1 = Board::builder("grid_ripup", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(1);
        let c1 = b1.add_net("C1");
        let c2 = b1.add_net("C2");
        b1.add_smd_circle_pad(
            "X1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(c1),
        );
        b1.add_smd_circle_pad(
            "X2",
            Point::mm(8.0, 5.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(c1),
        );
        b1.add_smd_circle_pad(
            "Y1",
            Point::mm(5.0, 2.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(c2),
        );
        b1.add_smd_circle_pad(
            "Y2",
            Point::mm(5.0, 8.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(c2),
        );
        let out_rip = GridRouter::new(GridConfig {
            pitch: Nm::from_mm(0.5),
            max_iterations: 3,
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route(&b1.build())
        .unwrap();
        let rip_note = out_rip
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("pops="))
            .unwrap();
        let rip_val: u64 = rip_note
            .split_whitespace()
            .find_map(|p| p.strip_prefix("ripups="))
            .unwrap()
            .parse()
            .unwrap();
        assert!(
            rip_val >= 2 || ripups >= 1,
            "expected >= 2 ripups on 1-layer crossing board, got {rip_note}"
        );

        // Verify exact deterministic pops/pushes on a minimal 2-layer stacked-pad via transition
        // (kills mutants on source, planar, and via `self.pushes += 1` independently).
        let mut bv = Board::builder("grid_exact_via", Rect::from_mm(0.0, 0.0, 6.0, 6.0)).layers(2);
        let nv = bv.add_net("NV");
        bv.add_smd_circle_pad(
            "V1",
            Point::mm(3.0, 3.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(nv),
        );
        bv.add_smd_circle_pad(
            "V2",
            Point::mm(3.0, 3.0),
            Nm::from_mm(0.8),
            LayerId::BOTTOM,
            Some(nv),
        );
        let mut board_v = bv.build();
        board_v.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
        let out_v = GridRouter::new(GridConfig {
            pitch: Nm::from_mm(1.0),
            via_cost: 1,
            emit_debug_overlay: false,
            ..Default::default()
        })
        .route(&board_v)
        .unwrap();
        let v_note = out_v
            .stats
            .notes
            .iter()
            .find(|n| n.starts_with("pops="))
            .unwrap();
        // 1 source push at (3,3,L1), pop (3,3,L1) -> 8 planar pushes + 1 via push to (3,3,L0),
        // then pop (3,3,L0) hitting target tree => pops=2, pushes=10, ripups=0.
        assert!(
            v_note.starts_with("pops=2 pushes=10 ripups=0 "),
            "unexpected exact via counter note: {v_note}"
        );
    }

    #[test]
    fn max_iterations_zero_runs_zero_iterations_and_preserves_locked_and_seeded_copper() {
        use pcb_core::{LayerId, Point, Rect, Track, Via};

        let mut b =
            Board::builder("grid_zero_iters", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(2);
        let n_locked = b.add_net("LOCKED");
        let n_warm = b.add_net("WARM");
        let n_unrouted = b.add_net("UNROUTED");
        b.add_smd_rect_pad(
            "L1",
            Point::mm(2.0, 2.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_locked),
        );
        b.add_smd_rect_pad(
            "L2",
            Point::mm(6.0, 2.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_locked),
        );
        b.add_smd_rect_pad(
            "W1",
            Point::mm(2.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_warm),
        );
        b.add_smd_rect_pad(
            "W2",
            Point::mm(6.0, 5.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_warm),
        );
        b.add_smd_rect_pad(
            "U1",
            Point::mm(2.0, 8.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_unrouted),
        );
        b.add_smd_rect_pad(
            "U2",
            Point::mm(6.0, 8.0),
            Nm::from_um(500),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n_unrouted),
        );
        let board = b.build();

        let locked_track = Track {
            net: n_locked,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 2.0),
            end: Point::mm(6.0, 2.0),
            width: Nm::from_um(250),
        };
        let locked_via = Via::standard(
            n_locked,
            Point::mm(4.0, 2.0),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId::TOP,
            LayerId::BOTTOM,
        );
        let warm_track = Track {
            net: n_warm,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 5.0),
            end: Point::mm(6.0, 5.0),
            width: Nm::from_um(250),
        };

        let warm_via = Via::standard(
            n_warm,
            Point::mm(4.0, 5.0),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId::TOP,
            LayerId::BOTTOM,
        );

        let seed = RouteSeed {
            locked_tracks: vec![locked_track.clone()],
            locked_vias: vec![locked_via.clone()],
            existing_tracks: vec![warm_track.clone()],
            existing_vias: vec![warm_via.clone()],
            skip_nets: vec![n_locked],
            allow_ripup: true,
            ..Default::default()
        };

        let router = GridRouter::new(GridConfig {
            max_iterations: 0,
            emit_debug_overlay: false,
            ..Default::default()
        });
        let out = router.route_seeded(&board, &seed).unwrap();
        assert_eq!(out.stats.iterations, 0);
        assert!(out.solution.tracks.contains(&locked_track));
        assert!(out.solution.vias.contains(&locked_via));
        assert!(out.solution.tracks.contains(&warm_track));
        assert!(out.solution.vias.contains(&warm_via));
        assert!(
            out.solution.tracks.iter().all(|t| t.net != n_unrouted),
            "max_iterations == 0 must not route unseeded nets"
        );
    }
}
