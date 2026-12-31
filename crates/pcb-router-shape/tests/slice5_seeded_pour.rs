//! Slice 5 (#186) integration tests for `ShapeRouter`'s `SeededRouter` implementation
//! and `PourPipeline<ShapeRouter>` composition (ADR-0011, ADR-0012, ADR-0015 / #171):
//! - All 6 canonical `pcb_harness` poured scenarios (2-layer and 4-layer) with 0 DRC errors
//!   and 100% connectivity.
//! - Fast poured KiCad smoke fixtures (`sample_breakout`, `drum_sequencer_riser`,
//!   `envelope_follower`) through `PourPipeline::new(ShapeRouter::new())` with 0 DRC errors
//!   and 100% connectivity.
//! - Verbatim preservation of untouched `RouteSeed` geometry (including off-octilinear stubs
//!   in `locked_tracks` and untouched warm-started `existing_tracks` under `allow_ripup`),
//!   and `solution.zones.is_empty()` invariant on `ShapeRouter::route_seeded`.
//! - `LayerRole::Power` gating (`allow_power_layer_tracks`) with `+2.0x` soft surcharge and
//!   unconditional `LayerRole::Jumper` ban.
//! - Continuous `PlaneTrunk` direct same-layer entry and cross-layer drop-via entry.

use pcb_core::{
    Board, DesignRules, FilledPolygon, Layer, LayerId, LayerRole, Nm, PlaneTrunk, Point, Polygon,
    Rect, RouteSeed, Router, SeededRouter, Track, Via,
};
use pcb_drc::check_drc;
use pcb_harness::{
    assert_pour_suite_clean, default_fixtures_dir, load_kicad_fixtures_filtered, scenarios,
};
use pcb_pour::PourPipeline;
use pcb_router_shape::{ShapeConfig, ShapeRouter};

#[test]
fn all_six_pcb_harness_poured_scenarios_pass_cleanly_through_pour_pipeline() {
    let router = PourPipeline::new(ShapeRouter::new());
    let poured = scenarios::pour_scenarios();
    assert_eq!(poured.len(), 6);

    for sc in &poured {
        let out = router
            .route(&sc.board)
            .unwrap_or_else(|e| panic!("poured scenario '{}' failed: {e}", sc.id));
        let drc = check_drc(&sc.board, &out.solution);
        println!(
            "[slice5 pour] {}: drc={} warn={} nets={}/{} zones={} dead={} stitch_vias={} poured_wl={:.2}mm elapsed={:.1}ms",
            sc.id,
            drc.error_count(),
            drc.warning_count(),
            drc.metrics.routed_nets,
            drc.metrics.total_nets,
            drc.metrics.zone_count,
            drc.metrics.dead_copper_islands,
            drc.metrics.stitching_via_count,
            drc.metrics.poured_net_wirelength_mm,
            out.stats.elapsed_ms,
        );
        assert!(
            drc.is_clean(),
            "poured scenario '{}': expected 0 DRC errors, got {}:\n{}",
            sc.id,
            drc.error_count(),
            drc.violations
                .iter()
                .take(20)
                .map(|v| format!("  - [{:?}] {}", v.kind, v.message))
                .collect::<Vec<_>>()
                .join("\n")
        );
        assert!(
            !drc.violations.iter().any(|v| matches!(
                v.kind,
                pcb_drc::ViolationKind::DeadCopperIsland { .. }
                    | pcb_drc::ViolationKind::LayerRoleViolation { .. }
            )),
            "poured scenario '{}': expected 0 DeadCopperIsland/LayerRoleViolation warnings, got {:?}",
            sc.id,
            drc.violations
        );
        assert_eq!(
            drc.metrics.routed_nets, drc.metrics.total_nets,
            "poured scenario '{}': expected 100% connectivity ({}/{})",
            sc.id, drc.metrics.routed_nets, drc.metrics.total_nets
        );
        assert_eq!(
            drc.metrics.dead_copper_islands, 0,
            "poured scenario '{}': expected 0 dead copper islands",
            sc.id
        );
    }

    assert_pour_suite_clean(&router);
}

fn run_poured_kicad_smoke_fixture(name: &str) {
    let fixtures = load_kicad_fixtures_filtered(&default_fixtures_dir(), &[name.to_string()])
        .expect("fast KiCad fixture should load");
    assert_eq!(fixtures.len(), 1);
    let fx = &fixtures[0];

    let router = PourPipeline::new(ShapeRouter::new());
    let out = router
        .route(&fx.board)
        .unwrap_or_else(|e| panic!("poured KiCad fixture '{}' failed: {e}", fx.id));
    let drc = check_drc(&fx.board, &out.solution);
    let heap_mib = out.stats.estimated_heap_bytes.unwrap_or(0) as f64 / (1024.0 * 1024.0);
    println!(
        "[slice5 kicad pour] {} ({}L): drc={} warn={} nets={}/{} zones={} dead={} stitch_vias={} elapsed={:.1}ms heap={:.2}MiB notes={:?}",
        fx.id,
        fx.board.layer_count(),
        drc.error_count(),
        drc.warning_count(),
        drc.metrics.routed_nets,
        drc.metrics.total_nets,
        drc.metrics.zone_count,
        drc.metrics.dead_copper_islands,
        drc.metrics.stitching_via_count,
        out.stats.elapsed_ms,
        heap_mib,
        out.stats.notes,
    );
    assert!(
        drc.is_clean(),
        "poured KiCad '{}': expected 0 DRC errors, got {}:\n{}",
        fx.id,
        drc.error_count(),
        drc.violations
            .iter()
            .take(20)
            .map(|v| format!("  - [{:?}] {}", v.kind, v.message))
            .collect::<Vec<_>>()
            .join("\n")
    );
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "poured KiCad '{}': expected 0 DeadCopperIsland/LayerRoleViolation warnings, got {:?}",
        fx.id,
        drc.violations
    );
    assert_eq!(
        drc.metrics.routed_nets, drc.metrics.total_nets,
        "poured KiCad '{}': expected 100% connectivity ({}/{})",
        fx.id, drc.metrics.routed_nets, drc.metrics.total_nets
    );
}

#[test]
fn poured_kicad_smoke_sample_breakout() {
    run_poured_kicad_smoke_fixture("sample_breakout");
}

#[test]
fn poured_kicad_smoke_drum_sequencer_riser() {
    run_poured_kicad_smoke_fixture("drum_sequencer_riser");
}

#[test]
fn poured_kicad_smoke_envelope_follower() {
    run_poured_kicad_smoke_fixture("envelope_follower");
}

#[test]
fn verbatim_seed_preservation_off_octilinear_stubs_warm_start_and_empty_zones() {
    let mut b =
        Board::builder("verbatim_seed", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(500),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let n_locked = b.add_net("LOCKED");
    let n_warm = b.add_net("WARM");
    let n_fresh = b.add_net("FRESH");

    // LOCKED net: connected by an off-octilinear locked track (e.g., Tier 1 dog-bone stub).
    b.add_smd_circle_pad(
        "L1",
        Point::mm(4.0, 4.0),
        Nm::from_um(600),
        LayerId::TOP,
        Some(n_locked),
    );
    b.add_smd_circle_pad(
        "L2",
        Point::mm(7.0, 5.0),
        Nm::from_um(600),
        LayerId::TOP,
        Some(n_locked),
    );

    // WARM net: already connected by an off-octilinear existing track, allow_ripup = true,
    // no conflicts -> must be preserved verbatim!
    b.add_smd_circle_pad(
        "W1",
        Point::mm(4.0, 10.0),
        Nm::from_um(600),
        LayerId::TOP,
        Some(n_warm),
    );
    b.add_smd_circle_pad(
        "W2",
        Point::mm(9.0, 12.0),
        Nm::from_um(600),
        LayerId::TOP,
        Some(n_warm),
    );

    // FRESH net: unseeded, must route cleanly around both locked and warm-started copper.
    b.add_smd_circle_pad(
        "F1",
        Point::mm(4.0, 16.0),
        Nm::from_um(600),
        LayerId::TOP,
        Some(n_fresh),
    );
    b.add_smd_circle_pad(
        "F2",
        Point::mm(24.0, 16.0),
        Nm::from_um(600),
        LayerId::TOP,
        Some(n_fresh),
    );

    let board = b.build();
    let locked_stub = Track {
        net: n_locked,
        layer: LayerId::TOP,
        start: Point::mm(4.0, 4.0),
        end: Point::mm(7.0, 5.0), // off-octilinear (dx=3mm, dy=1mm)
        width: Nm::from_um(200),
    };
    let locked_via = Via {
        net: n_locked,
        position: Point::mm(15.0, 4.0),
        diameter: Nm::from_um(600),
        drill: Nm::from_um(300),
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let warm_stub = Track {
        net: n_warm,
        layer: LayerId::TOP,
        start: Point::mm(4.0, 10.0),
        end: Point::mm(9.0, 12.0), // off-octilinear (dx=5mm, dy=2mm)
        width: Nm::from_um(200),
    };

    let seed = RouteSeed {
        locked_tracks: vec![locked_stub.clone()],
        locked_vias: vec![locked_via.clone()],
        existing_tracks: vec![warm_stub.clone()],
        allow_ripup: true,
        ..Default::default()
    };

    let router = ShapeRouter::new();
    let out = router.route_seeded(&board, &seed).unwrap();
    assert!(
        out.solution.zones.is_empty(),
        "ShapeRouter::route_seeded must always emit zones: Vec::new() (ADR-0012)"
    );
    assert!(
        out.solution.tracks.contains(&locked_stub),
        "locked off-octilinear stub must be preserved verbatim"
    );
    assert!(
        out.solution.vias.contains(&locked_via),
        "locked via must be preserved verbatim"
    );
    assert!(
        out.solution.tracks.contains(&warm_stub),
        "untouched warm-started off-octilinear track must be preserved verbatim"
    );

    let drc = check_drc(&board, &out.solution);
    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
}

#[test]
fn power_layer_gating_and_jumper_layer_unconditional_ban() {
    // 2-layer board: Layer 0 is Power, Layer 1 is Jumper.
    let mut b = Board::builder("power_jumper", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(1), "Jmp.Cu", LayerRole::Jumper),
        ])
        .rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(500),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    b.add_tht_pad(
        "P1",
        Point::mm(4.0, 6.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(n1),
    );
    b.add_tht_pad(
        "P2",
        Point::mm(16.0, 6.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(n1),
    );
    let board = b.build();

    // Default (allow_power_layer_tracks = false): neither Power nor Jumper is routable -> 0 tracks.
    let router_default = ShapeRouter::new();
    let out_off = router_default.route(&board).unwrap();
    assert!(
        out_off.solution.tracks.is_empty(),
        "tracks must be forbidden on Power (when disabled) and Jumper layers"
    );

    // Enable Power-layer tracks via ShapeConfig: tracks route on Power (LayerId(0)), never Jumper (LayerId(1)).
    let router_pwr = ShapeRouter::with_config(ShapeConfig {
        allow_power_layer_tracks: true,
        ..Default::default()
    });
    let out_on = router_pwr.route(&board).unwrap();
    assert!(!out_on.solution.tracks.is_empty());
    assert!(
        out_on.solution.tracks.iter().all(|t| t.layer == LayerId(0)),
        "tracks must only use Power layer, never Jumper layer"
    );
    let drc = check_drc(&board, &out_on.solution);
    assert!(
        drc.is_clean(),
        "expected 0 DRC errors: {:?}",
        drc.violations
    );
    assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
}

#[test]
fn plane_trunk_same_layer_direct_entry_and_cross_layer_drop_via_entry() {
    // 3-layer board: F.Cu (Signal), In1.Cu (Power), B.Cu (Signal).
    // Net P_PWR has a Power-layer PlaneTrunk on In1.Cu covering [12..26, 2..18].
    // Pad1 (22, 10) is THT inside the trunk; Pad2 (4, 10) is F.Cu SMD outside the trunk.
    // ShapeRouter must route from Pad2 on F.Cu and drop a Through-Via into the In1.Cu trunk!
    // Net P_SIG has a Signal-layer PlaneTrunk on F.Cu covering [12..26, 2..18].
    // Pad3 (22, 16) is F.Cu SMD inside the trunk; Pad4 (4, 16) is F.Cu SMD outside the trunk.
    // ShapeRouter must enter the F.Cu trunk directly on F.Cu with 0 vias!
    let mut b = Board::builder("plane_trunk_modes", Rect::from_mm(0.0, 0.0, 28.0, 20.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ])
        .rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(500),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let p_pwr = b.add_net("P_PWR");
    let p_sig = b.add_net("P_SIG");

    b.add_tht_pad(
        "P1",
        Point::mm(22.0, 6.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(p_pwr),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(4.0, 6.0),
        Nm::from_um(800),
        LayerId(0),
        Some(p_pwr),
    );

    b.add_smd_circle_pad(
        "S1",
        Point::mm(22.0, 14.0),
        Nm::from_um(800),
        LayerId(0),
        Some(p_sig),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(4.0, 14.0),
        Nm::from_um(800),
        LayerId(0),
        Some(p_sig),
    );
    let board = b.build();

    let trunk_poly = FilledPolygon {
        outer: Polygon::from_rect(Rect::from_mm(12.0, 2.0, 26.0, 18.0)),
        holes: Vec::new(),
    };
    let seed = RouteSeed {
        plane_trunks: vec![
            PlaneTrunk {
                net: p_pwr,
                layer: LayerId(1),
                polygons: vec![trunk_poly.clone()],
            },
            PlaneTrunk {
                net: p_sig,
                layer: LayerId(0),
                polygons: vec![trunk_poly.clone()],
            },
        ],
        ..Default::default()
    };

    let router = ShapeRouter::new();
    let out = router.route_seeded(&board, &seed).unwrap();
    assert!(out.solution.zones.is_empty());

    // P_PWR must have a drop-via inside the In1.Cu trunk [12..26, 2..18] and 0 tracks on Power layer.
    let pwr_vias: Vec<&Via> = out
        .solution
        .vias
        .iter()
        .filter(|v| v.net == p_pwr)
        .collect();
    assert!(
        pwr_vias
            .iter()
            .any(|v| trunk_poly.contains_point(v.position)),
        "expected P_PWR drop-via inside In1.Cu PlaneTrunk, got {:?}",
        pwr_vias
    );
    assert!(
        out.solution
            .tracks
            .iter()
            .filter(|t| t.net == p_pwr)
            .all(|t| t.layer != LayerId(1)),
        "P_PWR must not route tracks on Power layer when allow_power_layer_tracks == false"
    );

    // P_SIG must enter its F.Cu PlaneTrunk directly on F.Cu with 0 vias!
    let sig_vias: Vec<&Via> = out
        .solution
        .vias
        .iter()
        .filter(|v| v.net == p_sig)
        .collect();
    assert!(
        sig_vias.is_empty(),
        "expected 0 vias for same-layer F.Cu PlaneTrunk entry, got {:?}",
        sig_vias
    );
    assert!(
        out.solution
            .tracks
            .iter()
            .filter(|t| t.net == p_sig)
            .any(|t| trunk_poly.contains_point(t.start) || trunk_poly.contains_point(t.end)),
        "expected P_SIG track endpoint to enter F.Cu PlaneTrunk directly"
    );
}
