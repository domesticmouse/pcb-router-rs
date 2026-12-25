//! End-to-end integration tests for [`PourPipeline`] and [`PostPourRouter`] with [`GridRouter`].

use pcb_core::{
    Board, KeepoutRestrictions, LayerId, LayerSet, Nm, PadConnection, Point, Polygon, Rect, Router,
    ZoneOutline,
};
use pcb_drc::check_drc;
use pcb_harness::{default_fixtures_dir, load_kicad_fixtures, scenarios};
use pcb_pour::{PostPourRouter, PourPipeline, PourPipelineConfig};
use pcb_router_grid::GridRouter;

#[test]
fn core_scenarios_remain_nine_unpoured_and_pour_scenarios_has_three() {
    let core = scenarios::all_scenarios();
    assert_eq!(core.len(), 9, "all_scenarios() must remain the 9 core scenarios");
    for s in &core {
        assert!(
            s.board.zones.is_empty(),
            "core scenario '{}' must remain un-poured",
            s.id
        );
    }

    let poured = scenarios::pour_scenarios();
    assert_eq!(poured.len(), 3, "pour_scenarios() must contain 3 scenarios in #126");
    let ids: Vec<&str> = poured.iter().map(|s| s.id).collect();
    assert_eq!(
        ids,
        vec![
            "single_layer_pour_thermals",
            "two_layer_gnd_stitching",
            "two_layer_stranded_pad_recovery",
        ]
    );
}

#[test]
fn pour_scenario_1_single_layer_pour_thermals() {
    let scenario = scenarios::single_layer_pour_thermals();
    let router = PourPipeline::new(GridRouter::default());
    let out = router
        .route(&scenario.board)
        .expect("single_layer_pour_thermals should route");
    let drc = check_drc(&scenario.board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert_eq!(
        drc.warning_count(),
        0,
        "expected 0 DRC warnings, got: {:?}",
        drc.violations
    );
    assert!(
        drc.metrics.zone_count >= 1,
        "expected zone_count >= 1, got {}",
        drc.metrics.zone_count
    );
    assert_eq!(
        drc.metrics.dead_copper_islands, 0,
        "expected 0 dead copper islands"
    );
    assert_eq!(
        drc.metrics.poured_net_wirelength_mm, 0.0,
        "expected 0.0 mm poured-net wirelength (deferred to B.Cu pour), got {}",
        drc.metrics.poured_net_wirelength_mm
    );
}

#[test]
fn pour_scenario_2_two_layer_gnd_stitching() {
    let scenario = scenarios::two_layer_gnd_stitching();
    let router = PourPipeline::new(GridRouter::default());
    let out = router
        .route(&scenario.board)
        .expect("two_layer_gnd_stitching should route");
    let drc = check_drc(&scenario.board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert_eq!(
        drc.warning_count(),
        0,
        "expected 0 DRC warnings, got: {:?}",
        drc.violations
    );
    assert!(
        drc.metrics.stitching_via_count >= 1,
        "expected stitching_via_count >= 1, got {}",
        drc.metrics.stitching_via_count
    );
    assert_eq!(
        drc.metrics.dead_copper_islands, 0,
        "expected 0 dead copper islands"
    );
}

#[test]
fn pour_scenario_3_two_layer_stranded_pad_recovery() {
    let scenario = scenarios::two_layer_stranded_pad_recovery();
    let router = PourPipeline::new(GridRouter::default());
    let out = router
        .route(&scenario.board)
        .expect("two_layer_stranded_pad_recovery should route");
    let drc = check_drc(&scenario.board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert_eq!(
        drc.warning_count(),
        0,
        "expected 0 DRC warnings, got: {:?}",
        drc.violations
    );
    assert_eq!(
        drc.metrics.dead_copper_islands, 0,
        "expected 0 dead copper islands"
    );
    assert!(
        drc.metrics.poured_net_wirelength_mm > 0.0,
        "expected non-zero poured_net_wirelength_mm proving boxed-in pad was rescued"
    );
}

#[test]
fn phase_b_rescues_and_multi_stitches_large_padless_dead_copper_island() {
    // 2-layer board: B.Cu has a full GND pour with 2 GND THT pads on the left.
    // F.Cu has a large padless GND zone (18 mm x 12 mm = 216 mm² >> 10 mm²) isolated on the
    // right side (no GND pads on F.Cu inside it). Phase B must rescue and multi-stitch it
    // with >= 2 Stitching Vias spaced >= 5 mm apart.
    let mut b = Board::builder("phase_b_rescue", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "G1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(3.0, 15.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );

    // Continuous B.Cu pour.
    b.add_zone(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 29.5, 19.5)),
        Nm::from_um(250),
    );
    // Large padless F.Cu island (x: 10..28, y: 4..16 => 18x12 = 216 mm²).
    b.add_zone(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(10.0, 4.0, 28.0, 16.0)),
        Nm::from_um(250),
    );

    let board = b.build();
    let router = PourPipeline::new(GridRouter::default());
    let out = router.route(&board).expect("phase B rescue should succeed");
    let drc = check_drc(&board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert_eq!(drc.warning_count(), 0);
    assert_eq!(drc.metrics.dead_copper_islands, 0);
    assert!(
        drc.metrics.stitching_via_count >= 2,
        "expected >= 2 multi-stitching vias in 216 mm² rescued island, got {}",
        drc.metrics.stitching_via_count
    );

    // Verify all placed stitching vias respect >= 5 mm spacing.
    let vias = &out.solution.vias;
    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let d_mm = vias[i].position.distance_nm(vias[j].position) / 1_000_000.0;
            assert!(
                d_mm >= 4.99,
                "stitching vias {i} and {j} are only {d_mm:.3} mm apart (< 5.0 mm)"
            );
        }
    }

    // Verify the F.Cu rescued island was promoted into `solution.zones`.
    assert!(
        out.solution.zones.iter().any(|z| z.layer == LayerId::TOP),
        "rescued F.Cu island must be present in final FilledZones"
    );
}

#[test]
fn post_pour_router_fills_and_stitches_plain_router_output() {
    let scenario = scenarios::two_layer_gnd_stitching();
    let router = PostPourRouter::new(GridRouter::default());
    let out = router
        .route(&scenario.board)
        .expect("PostPourRouter should route");
    let drc = check_drc(&scenario.board, &out.solution);

    assert!(
        drc.is_clean(),
        "PostPourRouter expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert_eq!(drc.warning_count(), 0);
    assert!(drc.metrics.zone_count >= 1);
    assert_eq!(drc.metrics.dead_copper_islands, 0);
}

#[test]
fn tier3_returns_best_partial_solution_without_aborting_when_pad_is_unreachable() {
    // Construct a board where an F.Cu SMD GND pad is completely enclosed by an all-layer
    // track+via+pour Keepout ring, making it physically impossible to connect cleanly.
    // ADR-0008: PourPipeline must NOT abort with RoutingFailed; it must return the best
    // partial RouteSolution so pcb-drc can diagnose it.
    let mut b = Board::builder("unreachable_pad", Rect::from_mm(0.0, 0.0, 24.0, 16.0));
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "G1",
        Point::mm(3.0, 8.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G_TRAPPED",
        Point::mm(18.0, 8.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    // 4 all-layer keepout walls sealing G_TRAPPED off completely.
    b.add_keepout("W_L", Rect::from_mm(15.0, 5.0, 16.0, 11.0), LayerSet::All);
    b.add_keepout("W_R", Rect::from_mm(20.0, 5.0, 21.0, 11.0), LayerSet::All);
    b.add_keepout("W_T", Rect::from_mm(15.0, 10.0, 21.0, 11.0), LayerSet::All);
    b.add_keepout("W_B", Rect::from_mm(15.0, 5.0, 21.0, 6.0), LayerSet::All);
    b.add_zone(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5)),
        Nm::from_um(250),
    );
    let board = b.build();

    let cfg = PourPipelineConfig {
        max_recovery_iterations: 2,
        ..PourPipelineConfig::default()
    };
    let router = PourPipeline::with_config(GridRouter::default(), cfg);
    let out = router
        .route(&board)
        .expect("must return best partial solution rather than aborting");
    let drc = check_drc(&board, &out.solution);
    assert!(
        !drc.is_clean(),
        "physically walled-off pad must be reported by DRC as unconnected"
    );
}

#[test]
fn multi_poured_net_priority_order_and_intermediate_repour() {
    // 2-layer board with two overlapping pours on B.Cu: high-priority VCC (priority 5)
    // inside a larger low-priority GND (priority 1) pour, plus F.Cu GND pour.
    let mut b = Board::builder("multi_pour_prio", Rect::from_mm(0.0, 0.0, 28.0, 18.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");

    b.add_tht_pad(
        "G1",
        Point::mm(3.0, 9.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(25.0, 9.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "V1",
        Point::mm(11.0, 9.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "V2",
        Point::mm(17.0, 9.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(vcc),
    );

    let mut z_vcc = ZoneOutline::new(
        vcc,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(9.0, 5.0, 19.0, 13.0)),
        Nm::from_um(250),
    );
    z_vcc.priority = 5;
    b.add_zone_outline(z_vcc);

    let mut z_gnd_bot = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 27.5, 17.5)),
        Nm::from_um(250),
    );
    z_gnd_bot.priority = 1;
    b.add_zone_outline(z_gnd_bot);

    let mut z_gnd_top = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 27.5, 17.5)),
        Nm::from_um(250),
    );
    z_gnd_top.priority = 1;
    b.add_zone_outline(z_gnd_top);

    let mut board = b.build();
    // Give V1 PadConnection::None so it exercises recovery cleanly.
    board
        .pads
        .iter_mut()
        .find(|p| p.name == "V1")
        .unwrap()
        .zone_connect = Some(PadConnection::None);

    let router = PourPipeline::new(GridRouter::default());
    let out = router.route(&board).expect("multi-pour board should route");
    let drc = check_drc(&board, &out.solution);
    assert!(
        drc.is_clean(),
        "expected 0 DRC errors on multi-poured-net board, got: {:?}",
        drc.violations
    );
    assert_eq!(
        drc.warning_count(),
        0,
        "expected 0 DRC warnings, got: {:?}",
        drc.violations
    );
    let _ = KeepoutRestrictions::default();
}

#[test]
fn all_two_layer_kicad_fixtures_pass_drc_cleanly_through_pour_pipeline() {
    let fixtures =
        load_kicad_fixtures(&default_fixtures_dir()).expect("KiCad fixtures should load");
    let two_layer: Vec<_> = fixtures
        .into_iter()
        .filter(|fx| fx.board.layer_count() == 2)
        .collect();
    assert!(
        !two_layer.is_empty(),
        "expected at least one 2-layer KiCad fixture"
    );

    let router = PourPipeline::new(GridRouter::default());
    let mut failures = Vec::new();
    for fx in &two_layer {
        let t0 = std::time::Instant::now();
        let out = router
            .route(&fx.board)
            .unwrap_or_else(|err| panic!("fixture '{}' failed to route: {err}", fx.id));
        let drc = check_drc(&fx.board, &out.solution);
        println!(
            "  [{}] {:.1}ms  err={} warn={} zones={} dead={} stitch_vias={} notes={:?}",
            fx.id,
            t0.elapsed().as_secs_f64() * 1000.0,
            drc.error_count(),
            drc.warning_count(),
            drc.metrics.zone_count,
            drc.metrics.dead_copper_islands,
            drc.metrics.stitching_via_count,
            out.stats.notes.last(),
        );
        if !drc.is_clean() || drc.warning_count() > 0 {
            let msgs: Vec<String> = drc
                .violations
                .iter()
                .take(10)
                .map(|v| v.message.clone())
                .collect();
            println!("    VIOLATIONS: {msgs:?}");
            failures.push(format!(
                "{}: {} err, {} warn ({msgs:?})",
                fx.id,
                drc.error_count(),
                drc.warning_count()
            ));
        }
    }
    assert!(
        failures.is_empty(),
        "2-layer KiCad fixtures failed DRC:\n{}",
        failures.join("\n")
    );
}
