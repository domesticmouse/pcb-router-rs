//! End-to-end integration tests for [`PourPipeline`] and [`PostPourRouter`] with [`GridRouter`].

use pcb_core::{
    Board, KeepoutRestrictions, Layer, LayerId, LayerRole, LayerSet, Nm, PadConnection, Point,
    Polygon, Rect, Router, ZoneOutline,
};
use pcb_drc::check_drc;
use pcb_harness::{assert_pour_suite_clean, default_fixtures_dir, load_kicad_fixtures, scenarios};
use pcb_pour::{
    EmiStitchingConfig, PostPourRouter, PourPipeline, PourPipelineConfig, ReturnPathStitchConfig,
    ViaFenceConfig,
};
use pcb_router_grid::GridRouter;

#[test]
fn core_scenarios_remain_nine_unpoured_and_pour_scenarios_has_six() {
    let core = scenarios::all_scenarios();
    assert_eq!(
        core.len(),
        9,
        "all_scenarios() must remain the 9 core scenarios"
    );
    for s in &core {
        assert!(
            s.board.zones.is_empty(),
            "core scenario '{}' must remain un-poured",
            s.id
        );
    }

    let poured = scenarios::pour_scenarios();
    assert_eq!(
        poured.len(),
        6,
        "pour_scenarios() must contain all 6 scenarios in #127"
    );
    let ids: Vec<&str> = poured.iter().map(|s| s.id).collect();
    assert_eq!(
        ids,
        vec![
            "single_layer_pour_thermals",
            "two_layer_gnd_stitching",
            "two_layer_stranded_pad_recovery",
            "four_layer_inner_gnd_plane",
            "four_layer_split_power_plane",
            "four_layer_antipad_web_stress",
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
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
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
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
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
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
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
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
        drc.violations
    );
    let _ = KeepoutRestrictions::default();
}

#[test]
fn pour_scenario_4_four_layer_inner_gnd_plane() {
    let scenario = scenarios::four_layer_inner_gnd_plane();
    let router = PourPipeline::new(GridRouter::default());
    let out = router
        .route(&scenario.board)
        .expect("four_layer_inner_gnd_plane should route");
    let drc = check_drc(&scenario.board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
        drc.violations
    );

    let in1 = scenario
        .board
        .layers
        .iter()
        .find(|l| l.name == "In1.Cu")
        .expect("In1.Cu layer")
        .id;
    let gnd = scenario
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .expect("GND net")
        .id;

    let in1_tracks = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.layer == in1)
        .count();
    assert_eq!(in1_tracks, 0, "expected 0 tracks on Power Layer In1.Cu");

    let in1_zones = out.solution.zones.iter().filter(|z| z.layer == in1).count();
    assert!(
        in1_zones >= 1,
        "expected zone_count >= 1 on In1.Cu, got {in1_zones}"
    );

    let gnd_vias = out.solution.vias.iter().filter(|v| v.net == gnd).count();
    assert!(
        gnd_vias >= 1,
        "expected >= 1 Plane Fanout via on GND, got {gnd_vias}"
    );
}

#[test]
fn pour_scenario_5_four_layer_split_power_plane() {
    let scenario = scenarios::four_layer_split_power_plane();
    let router = PourPipeline::new(GridRouter::default());
    let out = router
        .route(&scenario.board)
        .expect("four_layer_split_power_plane should route");
    let drc = check_drc(&scenario.board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
        drc.violations
    );

    let in1 = scenario
        .board
        .layers
        .iter()
        .find(|l| l.name == "In1.Cu")
        .expect("In1.Cu")
        .id;
    let in2 = scenario
        .board
        .layers
        .iter()
        .find(|l| l.name == "In2.Cu")
        .expect("In2.Cu")
        .id;
    let v33 = scenario
        .board
        .nets
        .iter()
        .find(|n| n.name == "+3V3")
        .expect("+3V3 net")
        .id;
    let v5 = scenario
        .board
        .nets
        .iter()
        .find(|n| n.name == "+5V")
        .expect("+5V net")
        .id;

    assert_eq!(
        out.solution
            .tracks
            .iter()
            .filter(|t| t.layer == in1)
            .count(),
        0,
        "expected 0 tracks on In1.Cu"
    );
    assert_eq!(
        out.solution
            .tracks
            .iter()
            .filter(|t| t.layer == in2)
            .count(),
        0,
        "expected 0 tracks on In2.Cu"
    );

    let in2_v33: Vec<_> = out
        .solution
        .zones
        .iter()
        .filter(|z| z.layer == in2 && z.net == v33)
        .collect();
    let in2_v5: Vec<_> = out
        .solution
        .zones
        .iter()
        .filter(|z| z.layer == in2 && z.net == v5)
        .collect();
    assert!(!in2_v33.is_empty(), "expected filled +3V3 zone on In2.Cu");
    assert!(!in2_v5.is_empty(), "expected filled +5V zone on In2.Cu");

    // Verify +5V (priority 1) won the overlap point (16.0, 10.0) over +3V3 (priority 0).
    let overlap_pt = Point::mm(16.0, 10.0);
    assert!(
        in2_v5
            .iter()
            .any(|z| z.polygons.iter().any(|p| p.contains_point(overlap_pt))),
        "+5V must win the overlap region at (16, 10)"
    );
    assert!(
        !in2_v33
            .iter()
            .any(|z| z.polygons.iter().any(|p| p.contains_point(overlap_pt))),
        "+3V3 must yield the overlap region at (16, 10)"
    );

    // Out-of-zone +3V3 pad at (24, 14) must be connected by >= 1 signal-layer track.
    let v33_sig_tracks = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == v33 && t.layer != in1 && t.layer != in2)
        .count();
    assert!(
        v33_sig_tracks >= 1,
        "expected >= 1 signal-layer track connecting out-of-zone +3V3 pad"
    );
}

#[test]
fn pour_scenario_6_four_layer_antipad_web_stress() {
    let scenario = scenarios::four_layer_antipad_web_stress();
    let router = PourPipeline::new(GridRouter::default());
    let out = router
        .route(&scenario.board)
        .expect("four_layer_antipad_web_stress should route");
    let drc = check_drc(&scenario.board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
        drc.violations
    );

    let in1 = scenario
        .board
        .layers
        .iter()
        .find(|l| l.name == "In1.Cu")
        .expect("In1.Cu")
        .id;
    let gnd = scenario
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .expect("GND")
        .id;

    assert_eq!(
        out.solution
            .tracks
            .iter()
            .filter(|t| t.layer == in1)
            .count(),
        0,
        "expected 0 tracks on In1.Cu"
    );

    let in1_gnd_poly_count: usize = out
        .solution
        .zones
        .iter()
        .filter(|z| z.layer == in1 && z.net == gnd)
        .map(|z| z.polygons.len())
        .sum();
    assert_eq!(
        in1_gnd_poly_count, 1,
        "expected single connected GND Copper Plane polygon on In1.Cu, got {in1_gnd_poly_count}"
    );
}

#[test]
fn assert_pour_suite_clean_passes_all_six_scenarios() {
    let router = PourPipeline::new(GridRouter::default());
    let report = assert_pour_suite_clean(&router);
    assert_eq!(report.outcomes.len(), 6);
}

#[test]
fn n_layer_stitching_unifies_three_poured_layers_via_full_stackup_through_vias() {
    // 4-layer board with GND pours on F.Cu, In1.Cu (Power), and B.Cu.
    // F.Cu has a padless large island (> 10 mm²) on the right; B.Cu has a GND SMD pad on the
    // right isolated by a B.Cu keepout bar from the left GND THT pad.
    // Full-stackup Through-Vias must stitch all 3 poured layers cleanly with 0 tracks on In1.Cu.
    let mut b = Board::builder("n_layer_stitch", Rect::from_mm(0.0, 0.0, 28.0, 18.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
    let gnd = b.add_net("GND");

    b.add_tht_pad(
        "G_THT",
        Point::mm(4.0, 9.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G_BOT",
        Point::mm(24.0, 9.0),
        Nm::from_mm(1.2),
        LayerId(3),
        Some(gnd),
    );

    // Large padless F.Cu island (x: 10..26, y: 3..15 => 16x12 = 192 mm²).
    b.add_zone(
        gnd,
        LayerId(0),
        Polygon::from_rect(Rect::from_mm(10.0, 3.0, 26.0, 15.0)),
        Nm::from_um(250),
    );
    // Full In1.Cu Power plane.
    b.add_zone(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 27.5, 17.5)),
        Nm::from_um(250),
    );
    // Full B.Cu pour split by a B.Cu pour keepout bar at x=12..14.
    b.add_zone(
        gnd,
        LayerId(3),
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 27.5, 17.5)),
        Nm::from_um(250),
    );
    b.add_keepout_with_restrictions(
        "B_SPLIT",
        Rect::from_mm(12.0, 0.5, 14.0, 17.5),
        LayerSet::Single(LayerId(3)),
        KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    );

    let board = b.build();
    let router = PourPipeline::new(GridRouter::default());
    let out = router.route(&board).expect("N-layer stitch should route");
    let drc = check_drc(&board, &out.solution);

    assert!(
        drc.is_clean(),
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert_eq!(drc.warning_count(), 0);
    assert_eq!(drc.metrics.dead_copper_islands, 0);
    assert_eq!(
        out.solution
            .tracks
            .iter()
            .filter(|t| t.layer == LayerId(1))
            .count(),
        0,
        "0 tracks allowed on In1.Cu Power Layer"
    );
    // All 3 poured layers must have live FilledZones in the final solution.
    assert!(out.solution.zones.iter().any(|z| z.layer == LayerId(0)));
    assert!(out.solution.zones.iter().any(|z| z.layer == LayerId(1)));
    assert!(out.solution.zones.iter().any(|z| z.layer == LayerId(3)));
    // Every placed via must be a full-stackup Through-Via (LayerId(0) .. LayerId(3)).
    for v in &out.solution.vias {
        assert_eq!(v.start_layer, LayerId(0));
        assert_eq!(v.end_layer, LayerId(3));
    }
}

#[test]
fn all_ten_kicad_fixtures_pass_drc_cleanly_through_pour_pipeline() {
    let fixtures =
        load_kicad_fixtures(&default_fixtures_dir()).expect("KiCad fixtures should load");
    assert_eq!(
        fixtures.len(),
        11,
        "expected all 11 KiCad fixtures to be present"
    );

    const MAX_COMBINED_UNIT_HEAP_BYTES: u64 = 512 * 1024 * 1024; // 512 MiB

    let router = PourPipeline::new(GridRouter::default());
    let mut failures = Vec::new();
    let mut saw_combined_unit = false;

    for fx in fixtures.iter().filter(|fx| fx.expectation.expect_pass) {
        let t0 = std::time::Instant::now();
        let out = router
            .route(&fx.board)
            .unwrap_or_else(|err| panic!("fixture '{}' failed to route: {err}", fx.id));
        let drc = check_drc(&fx.board, &out.solution);
        let heap_mib = out
            .stats
            .estimated_heap_bytes
            .map(|b| format!("{:.1}MiB", b as f64 / (1024.0 * 1024.0)))
            .unwrap_or_else(|| "n/a".to_string());
        println!(
            "  [{}] ({}L) {:.1}ms  heap={}  err={} warn={} zones={} dead={} stitch_vias={} notes={:?}",
            fx.id,
            fx.board.layer_count(),
            t0.elapsed().as_secs_f64() * 1000.0,
            heap_mib,
            drc.error_count(),
            drc.warning_count(),
            drc.metrics.zone_count,
            drc.metrics.dead_copper_islands,
            drc.metrics.stitching_via_count,
            out.stats.notes.last(),
        );

        let pour_role_warnings = drc
            .violations
            .iter()
            .filter(|v| {
                matches!(
                    v.kind,
                    pcb_drc::ViolationKind::DeadCopperIsland { .. }
                        | pcb_drc::ViolationKind::LayerRoleViolation { .. }
                )
            })
            .count();
        if !drc.is_clean() || pour_role_warnings > 0 {
            let msgs: Vec<String> = drc
                .violations
                .iter()
                .take(10)
                .map(|v| v.message.clone())
                .collect();
            println!("    VIOLATIONS: {msgs:?}");
            failures.push(format!(
                "{}: {} err, {} pour/role warn ({msgs:?})",
                fx.id,
                drc.error_count(),
                pour_role_warnings
            ));
        }

        if !fx.board.zones.is_empty() && drc.metrics.zone_count == 0 {
            failures.push(format!(
                "{}: declared {} ZoneOutlines but produced 0 FilledZones",
                fx.id,
                fx.board.zones.len()
            ));
        }

        if fx.id == "combined_unit" {
            saw_combined_unit = true;
            let in1 = fx
                .board
                .layers
                .iter()
                .find(|l| l.name == "In1.Cu")
                .expect("combined_unit must have In1.Cu")
                .id;
            let in1_tracks = out
                .solution
                .tracks
                .iter()
                .filter(|t| t.layer == in1)
                .count();
            if in1_tracks != 0 {
                failures.push(format!(
                    "combined_unit: expected 0 tracks on In1.Cu, got {in1_tracks}"
                ));
            }
            if let Some(heap) = out.stats.estimated_heap_bytes
                && heap > MAX_COMBINED_UNIT_HEAP_BYTES
            {
                failures.push(format!(
                    "combined_unit: estimated_heap_bytes {heap} exceeds 512 MiB ({MAX_COMBINED_UNIT_HEAP_BYTES})"
                ));
            }
        }
    }

    assert!(saw_combined_unit, "combined_unit fixture must be tested");
    assert!(
        failures.is_empty(),
        "KiCad fixtures failed DRC or assertions:\n{}",
        failures.join("\n")
    );
}

#[test]
fn emi_stitching_return_and_fence() {
    // Scenario 7 (#121 / #128 / ADR-0010):
    // 4-layer board with multi-layer GND pours (F.Cu, In1.Cu Power, B.Cu), an inner +3V3 Power
    // plane on In2.Cu (exercising hard foreign Power-layer Anti-Pad web protection), and
    // layer-changing signal nets forcing F.Cu <-> B.Cu signal Through-Vias.
    let mut b = Board::builder(
        "emi_stitching_return_and_fence",
        Rect::from_mm(0.0, 0.0, 30.0, 22.0),
    )
    .custom_layers(vec![
        Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
        Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
    ]);
    let gnd = b.add_net("GND");
    let v33 = b.add_net("+3V3");
    let sig_a = b.add_net("SIG_A");
    let sig_b = b.add_net("SIG_B");

    // GND and +3V3 THT pads anchoring the planes.
    b.add_tht_pad(
        "G1",
        Point::mm(4.0, 4.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(26.0, 18.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "V1",
        Point::mm(6.0, 18.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(v33),
    );
    b.add_tht_pad(
        "V2",
        Point::mm(24.0, 4.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(v33),
    );

    // Layer-changing signal nets: F.Cu SMD -> B.Cu SMD forcing Through-Vias that jump
    // between In1.Cu (GND) and B.Cu (GND) across In2.Cu (+3V3).
    b.add_smd_circle_pad(
        "SA1",
        Point::mm(8.0, 8.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_a),
    );
    b.add_smd_circle_pad(
        "SA2",
        Point::mm(22.0, 8.0),
        Nm::from_mm(1.0),
        LayerId(3),
        Some(sig_a),
    );
    b.add_smd_circle_pad(
        "SB1",
        Point::mm(8.0, 14.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_b),
    );
    b.add_smd_circle_pad(
        "SB2",
        Point::mm(22.0, 14.0),
        Nm::from_mm(1.0),
        LayerId(3),
        Some(sig_b),
    );

    let full = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 29.5, 21.5));
    // Standard 4-layer inner power-plane pullback so the perimeter GND Via Fence sits cleanly
    // outside +3V3 while interior Return-Path / Grid vias still traverse +3V3 under the hard
    // foreign Power-layer Anti-Pad web check.
    let inner_pwr = Polygon::from_rect(Rect::from_mm(2.5, 2.5, 27.5, 19.5));
    b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId(1), full.clone(), Nm::from_um(250));
    b.add_zone(v33, LayerId(2), inner_pwr, Nm::from_um(250));
    b.add_zone(gnd, LayerId(3), full, Nm::from_um(250));

    let board = b.build();

    // Baseline run with EmiStitchingConfig::disabled() (all EMI policies disabled).
    let baseline_router = PourPipeline::with_config(
        GridRouter::default(),
        PourPipelineConfig {
            emi: EmiStitchingConfig::disabled(),
            ..PourPipelineConfig::default()
        },
    );
    let baseline_out = baseline_router
        .route(&board)
        .expect("baseline route should succeed");
    let baseline_drc = check_drc(&board, &baseline_out.solution);
    assert!(
        baseline_drc.is_clean(),
        "baseline expected 0 DRC errors, got: {:?}",
        baseline_drc.violations
    );
    assert_eq!(baseline_drc.warning_count(), 0);

    // EMI run with Return-Path Vias + outer-perimeter Via Fence enabled.
    let emi_cfg = PourPipelineConfig {
        emi: EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig::default()),
            edge_fence: Some(ViaFenceConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
        ..PourPipelineConfig::default()
    };
    let emi_router = PourPipeline::with_config(GridRouter::default(), emi_cfg);
    let emi_out = emi_router.route(&board).expect("EMI route should succeed");
    let emi_drc = check_drc(&board, &emi_out.solution);

    assert!(
        emi_drc.is_clean(),
        "EMI run expected 0 DRC errors, got: {:?}",
        emi_drc.violations
    );
    assert_eq!(
        emi_drc.warning_count(),
        0,
        "EMI run expected 0 DRC warnings, got: {:?}",
        emi_drc.violations
    );
    assert!(
        emi_drc.metrics.stitching_via_count > baseline_drc.metrics.stitching_via_count,
        "expected strictly more stitching vias with EMI enabled ({}) than default ({})",
        emi_drc.metrics.stitching_via_count,
        baseline_drc.metrics.stitching_via_count
    );
    let emi_note = emi_out
        .stats
        .notes
        .iter()
        .find(|n| n.starts_with("pour-pipeline:"))
        .expect("pour-pipeline summary note");
    assert!(
        !emi_note.contains("emi_return=0 "),
        "expected >= 1 Return-Path Via in emi_stitching_return_and_fence, got note: {emi_note}"
    );
    assert!(
        !emi_note.contains("emi_fence=0 "),
        "expected >= 1 Via Fence via in emi_stitching_return_and_fence, got note: {emi_note}"
    );

    // Also verify EmiStitchingConfig::recommended() (return_path + edge_fence + staggered grid)
    // is DRC-clean with 0 errors and 0 warnings, and adds even more or equal stitching vias.
    let rec_cfg = PourPipelineConfig {
        emi: EmiStitchingConfig::recommended(),
        ..PourPipelineConfig::default()
    };
    let rec_router = PourPipeline::with_config(GridRouter::default(), rec_cfg);
    let rec_out = rec_router
        .route(&board)
        .expect("recommended EMI route should succeed");
    let rec_drc = check_drc(&board, &rec_out.solution);
    assert!(
        rec_drc.is_clean(),
        "recommended EMI run expected 0 DRC errors, got: {:?}",
        rec_drc.violations
    );
    assert_eq!(
        rec_drc.warning_count(),
        0,
        "recommended EMI run expected 0 DRC warnings, got: {:?}",
        rec_drc.violations
    );
    assert!(
        rec_drc.metrics.stitching_via_count >= emi_drc.metrics.stitching_via_count,
        "recommended EMI should have >= return+fence stitching vias ({} vs {})",
        rec_drc.metrics.stitching_via_count,
        emi_drc.metrics.stitching_via_count
    );
}
