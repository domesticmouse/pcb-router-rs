use pcb_core::{
    Board, DesignRules, LayerId, LayerSet, Nm, PadShape, Point, Rect, RouteError, Router, Track,
};
use pcb_harness::{HarnessConfig, Scenario, run_scenario};
use pcb_router_grid::{GridConfig, GridRouter};

fn quiet_harness_cfg() -> HarnessConfig {
    HarnessConfig {
        output_dir: None,
        ..Default::default()
    }
}

#[test]
fn blind_buried_via_halo_allows_disjoint_spans_at_overlapping_xy() {
    // Force two disjoint blind vias at (10.0, 5.0) [L0..=L1] and (10.0, 5.25) [L2..=L3]
    // (center distance 0.25mm < 0.30mm via drill, strictly inside `drill_halo`):
    // MST order is A(7,5) -> B(11.5,5) [4.5mm] -> C(11.5,6.5) [1.5mm] -> D(2,5) [5.0mm from A].
    let router = GridRouter::default();
    let mut b2 = Board::builder(
        "stacked_disjoint_blind",
        Rect::from_mm(0.0, 0.0, 20.0, 10.0),
    )
    .layers(4);
    let net = b2.add_net("SIG");
    b2.add_smd_circle_pad(
        "A",
        Point::mm(7.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(net),
    );
    b2.add_smd_circle_pad(
        "B",
        Point::mm(11.5, 5.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(net),
    );
    b2.add_smd_circle_pad(
        "C",
        Point::mm(11.5, 6.5),
        Nm::from_mm(1.0),
        LayerId(2),
        Some(net),
    );
    b2.add_smd_circle_pad(
        "D",
        Point::mm(2.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(3),
        Some(net),
    );
    // Force L0->L1 via to x=10.0, y=5.0.
    b2.add_keepout(
        "K_L0_R",
        Rect::from_mm(10.4, 0.0, 20.0, 10.0),
        LayerSet::Single(LayerId(0)),
    );
    b2.add_keepout(
        "K_L1_L",
        Rect::from_mm(0.0, 0.0, 9.6, 10.0),
        LayerSet::Single(LayerId(1)),
    );
    b2.add_keepout(
        "K_L0_TOP",
        Rect::from_mm(9.0, 5.35, 11.0, 10.0),
        LayerSet::Single(LayerId(0)),
    );
    // Force L2->L3 via to x=10.0, y=5.25 (inside drill_halo of (10.0, 5.0)).
    b2.add_keepout(
        "K_L2_L",
        Rect::from_mm(0.0, 0.0, 9.6, 10.0),
        LayerSet::Single(LayerId(2)),
    );
    b2.add_keepout(
        "K_L3_R",
        Rect::from_mm(10.4, 0.0, 20.0, 10.0),
        LayerSet::Single(LayerId(3)),
    );
    b2.add_keepout(
        "K_L3_BOT",
        Rect::from_mm(9.0, 0.0, 11.0, 4.9),
        LayerSet::Single(LayerId(3)),
    );
    // Narrow vertical corridor y in [5.0, 5.25] at x=10 across all layers.
    b2.add_keepout("K_TOP", Rect::from_mm(9.0, 5.65, 11.0, 10.0), LayerSet::All);
    b2.add_keepout("K_BOT", Rect::from_mm(9.0, 0.0, 11.0, 4.65), LayerSet::All);
    let mut board2 = b2.build();
    board2.rules.allow_blind_buried_vias = true;
    let routed = router
        .route(&board2)
        .expect("disjoint blind vias must route");
    let outcome2 = run_scenario(
        &router,
        &Scenario {
            id: "stacked_disjoint_blind",
            description: "disjoint L0..=L1 and L2..=L3 blind vias forced into overlapping XY",
            board: board2,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome2.error.is_none(),
        "route error: {:?}",
        outcome2.error
    );
    assert!(
        outcome2.drc.is_clean(),
        "expected clean DRC with disjoint blind vias, got: {:?}",
        outcome2.drc.violations
    );
    // Verify we actually placed disjoint blind vias with overlapping XY (distance < drill).
    let has_disjoint_overlap_xy = routed.solution.vias.iter().enumerate().any(|(i, va)| {
        routed.solution.vias.iter().skip(i + 1).any(|vb| {
            !va.spans_overlap(vb) && va.position.distance_nm(vb.position) < va.drill.0 as f64
        })
    });
    assert!(
        has_disjoint_overlap_xy,
        "expected disjoint blind/buried vias at overlapping XY, got vias: {:?}",
        routed.solution.vias
    );
}

#[test]
fn directly_touching_same_net_pads_need_zero_tracks() {
    // 1. Two touching split thermal pads -> 0 tracks, 0 vias, clean DRC.
    let mut b = Board::builder("split_thermal", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let gnd = b.add_net("GND");
    b.add_pad(
        "TH1",
        Point::mm(8.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    b.add_pad(
        "TH2",
        Point::nm(Nm::from_mm(10.0).0 + 5, Nm::from_mm(5.0).0), // 5 nm gap <= 10 nm
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let board = b.build();

    let router = GridRouter::default();
    let output = router.route(&board).expect("route");
    assert!(
        output.solution.tracks.is_empty(),
        "expected 0 tracks for directly touching pads, got: {:?}",
        output.solution.tracks
    );
    assert!(output.solution.vias.is_empty());

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "split_thermal",
            description: "directly touching same-net pads",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome.drc.is_clean(),
        "violations: {:?}",
        outcome.drc.violations
    );

    // 2. Two touching pads + one remote pad -> routes cleanly with a single connection.
    let mut b2 = Board::builder("split_plus_remote", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let sig = b2.add_net("SIG");
    b2.add_pad(
        "S1",
        Point::mm(4.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(sig),
        None,
    );
    b2.add_pad(
        "S2",
        Point::mm(6.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(sig),
        None,
    );
    b2.add_smd_circle_pad(
        "S3",
        Point::mm(15.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    let board2 = b2.build();
    let out2 = router.route(&board2).expect("route");
    // Track should start at S2 (x=6.0mm) rather than S1 (x=4.0mm), so wirelength ~9mm, not 11mm.
    let total_len_mm: f64 = out2
        .solution
        .tracks
        .iter()
        .map(|t| t.length_nm() / 1e6)
        .sum();
    assert!(
        total_len_mm < 9.5,
        "expected routing from closer touching pad S2 (~9mm), got {total_len_mm:.3}mm"
    );
    let outcome2 = run_scenario(
        &router,
        &Scenario {
            id: "split_plus_remote",
            description: "two touching pads plus one remote pad",
            board: board2,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome2.drc.is_clean(),
        "violations: {:?}",
        outcome2.drc.violations
    );
}

#[test]
fn mixed_netclass_overrides_route_cleanly_and_report_heap_bytes() {
    let mut b = Board::builder("mixed_overrides", Rect::from_mm(0.0, 0.0, 26.0, 14.0)).layers(2);
    let n_norm = b.add_net("NORM");
    let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_um(450)), Some(Nm::from_um(350)));
    let n_neck = b.add_net_with_rules("NECK", Some(Nm::from_um(120)), Some(Nm::from_um(300)));

    b.add_smd_circle_pad(
        "N1",
        Point::mm(3.0, 3.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n_norm),
    );
    b.add_smd_circle_pad(
        "N2",
        Point::mm(23.0, 3.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n_norm),
    );
    b.add_smd_circle_pad(
        "W1",
        Point::mm(3.0, 7.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n_wide),
    );
    b.add_smd_circle_pad(
        "W2",
        Point::mm(23.0, 7.0),
        Nm::from_mm(0.8),
        LayerId::BOTTOM,
        Some(n_wide),
    );
    b.add_smd_circle_pad(
        "K1",
        Point::mm(3.0, 11.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n_neck),
    );
    b.add_smd_circle_pad(
        "K2",
        Point::mm(23.0, 11.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n_neck),
    );
    // Foreign obstacle pad between neckdown pads.
    b.add_smd_circle_pad(
        "OBS",
        Point::mm(13.0, 11.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        None,
    );

    let board = b.build();
    let router = GridRouter::default();
    let out = router.route(&board).expect("mixed overrides route");
    assert!(
        out.stats
            .estimated_heap_bytes
            .is_some_and(|bytes| bytes > 0),
        "expected positive estimated_heap_bytes, got {:?}",
        out.stats.estimated_heap_bytes
    );

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "mixed_overrides",
            description: "normal, wider+high-clearance, and neckdown+high-clearance nets",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations, got: {:?}",
        outcome.drc.violations
    );
}

#[test]
fn through_via_only_emits_full_stackup_vias_and_avoids_inner_layer_obstacles() {
    let router = GridRouter::default();

    // 1. 4-layer board connecting L0 -> L1 with a foreign obstacle on inner layer L2
    //    blocking the direct center band x in [5.0, 15.0], y in [3.0, 7.0] plus a foreign
    //    SMD pad on L2. Under default allow_blind_buried_vias=false, the router must detour
    //    around L2 and emit only full-stackup L0..=L3 Through-Vias with 0 DRC violations.
    let mut b = Board::builder("through_via_detour", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(4);
    let net = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(net),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(17.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(net),
    );
    // Inner-layer keepout and foreign SMD pad on L2 blocking the direct corridor between P1 and P2.
    b.add_keepout(
        "INNER_L2_BLOCK",
        Rect::from_mm(5.0, 3.0, 15.0, 7.0),
        LayerSet::Single(LayerId(2)),
    );
    let foreign_net = b.add_net("FOREIGN");
    b.add_smd_circle_pad(
        "INNER_L2_PAD",
        Point::mm(4.2, 5.0),
        Nm::from_mm(1.2),
        LayerId(2),
        Some(foreign_net),
    );
    let board_through = b.build();
    assert!(!board_through.rules.allow_blind_buried_vias);

    let out_through = router
        .route(&board_through)
        .expect("through-via-only route must succeed by detouring around L2");
    assert!(
        !out_through.solution.vias.is_empty(),
        "expected at least one via to connect L0 to L1"
    );
    for via in &out_through.solution.vias {
        assert!(
            via.is_through(LayerId(0), LayerId(3)),
            "allow_blind_buried_vias=false emitted non-through via: {via:?}"
        );
    }
    let outcome_through = run_scenario(
        &router,
        &Scenario {
            id: "through_via_detour",
            description: "through-via-only detours around L2 keepout and foreign pad",
            board: board_through,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome_through.error.is_none(),
        "route error: {:?}",
        outcome_through.error
    );
    assert!(
        outcome_through.drc.is_clean(),
        "through-via-only route must pass DRC cleanly: {:?}",
        outcome_through.drc.violations
    );

    // 2. When inner layer L2 is globally blocked by a full-board keepout, a Through-Via
    //    is impossible (must fail when allow_blind_buried_vias=false), whereas setting
    //    allow_blind_buried_vias=true routes cleanly with an L0..=L1 Blind/Buried Via.
    let mut b2 = Board::builder("blind_via_opt_in", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
    let net2 = b2.add_net("SIG");
    b2.add_smd_circle_pad(
        "A",
        Point::mm(4.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(net2),
    );
    b2.add_smd_circle_pad(
        "B",
        Point::mm(16.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(net2),
    );
    b2.add_keepout(
        "FULL_L2_BLOCK",
        Rect::from_mm(0.0, 0.0, 20.0, 10.0),
        LayerSet::Single(LayerId(2)),
    );
    let board_blocked = b2.build();
    assert!(
        matches!(
            router.route(&board_blocked),
            Err(RouteError::RoutingFailed(_))
        ),
        "full-board L2 keepout must block routing when allow_blind_buried_vias=false"
    );

    let mut board_blind = board_blocked;
    board_blind.rules.allow_blind_buried_vias = true;
    let out_blind = router
        .route(&board_blind)
        .expect("allow_blind_buried_vias=true must route L0..=L1 over blocked L2");
    assert!(
        !out_blind.solution.vias.is_empty(),
        "expected at least one blind via"
    );
    assert!(
        out_blind
            .solution
            .vias
            .iter()
            .all(|v| !v.is_through(LayerId(0), LayerId(3))
                && v.start_layer == LayerId(0)
                && v.end_layer == LayerId(1)),
        "expected L0..=L1 blind vias, got: {:?}",
        out_blind.solution.vias
    );
    let outcome_blind = run_scenario(
        &router,
        &Scenario {
            id: "blind_via_opt_in",
            description: "allow_blind_buried_vias=true routes L0..=L1 over blocked L2",
            board: board_blind,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome_blind.error.is_none(),
        "route error: {:?}",
        outcome_blind.error
    );
    assert!(
        outcome_blind.drc.is_clean(),
        "blind-via route must pass DRC cleanly: {:?}",
        outcome_blind.drc.violations
    );

    // 3. Buried via (L1..=L2) when outer layers L0 & L3 are globally blocked.
    let mut b3 = Board::builder("buried_via_opt_in", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
    let net3 = b3.add_net("SIG");
    b3.add_smd_circle_pad(
        "A",
        Point::mm(4.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(net3),
    );
    b3.add_smd_circle_pad(
        "B",
        Point::mm(16.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(2),
        Some(net3),
    );
    b3.add_keepout(
        "FULL_OUTER_BLOCK",
        Rect::from_mm(0.0, 0.0, 20.0, 10.0),
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
    );
    let mut board_buried = b3.build();
    board_buried.rules.allow_blind_buried_vias = true;
    let out_buried = router
        .route(&board_buried)
        .expect("allow_blind_buried_vias=true must route buried L1..=L2 via");
    assert!(
        !out_buried.solution.vias.is_empty()
            && out_buried
                .solution
                .vias
                .iter()
                .all(|v| v.start_layer == LayerId(1) && v.end_layer == LayerId(2)),
        "expected buried L1..=L2 vias, got: {:?}",
        out_buried.solution.vias
    );
    let outcome_buried = run_scenario(
        &router,
        &Scenario {
            id: "buried_via_opt_in",
            description: "allow_blind_buried_vias=true routes buried L1..=L2 via",
            board: board_buried,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome_buried.error.is_none(),
        "route error: {:?}",
        outcome_buried.error
    );
    assert!(
        outcome_buried.drc.is_clean(),
        "buried-via route must pass DRC cleanly: {:?}",
        outcome_buried.drc.violations
    );
}

#[test]
fn four_layer_crossbar_emits_only_through_vias() {
    let scenario = pcb_harness::scenarios::all_scenarios()
        .into_iter()
        .find(|s| s.id == "four_layer_crossbar")
        .expect("four_layer_crossbar scenario must exist");
    assert!(!scenario.board.rules.allow_blind_buried_vias);
    let top = scenario.board.layers.first().unwrap().id;
    let bottom = scenario.board.layers.last().unwrap().id;

    let router = GridRouter::default();
    let out = router
        .route(&scenario.board)
        .expect("four_layer_crossbar must route cleanly");
    assert!(!out.solution.vias.is_empty());
    assert!(
        out.solution.vias.iter().all(|v| v.is_through(top, bottom)),
        "four_layer_crossbar emitted non-through vias: {:?}",
        out.solution.vias
    );
    let outcome = run_scenario(&router, &scenario, &quiet_harness_cfg());
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "four_layer_crossbar must be DRC clean: {:?}",
        outcome.drc.violations
    );
}

#[test]
fn t_junction_via_lands_directly_on_routed_track_cell() {
    // 3-pin net: Prim's MST routes P1(4,5) -> P2(12,5) first along a 1-cell-wide L0 corridor
    // at y = 5.0 (keepouts block y <= 4.75 and y >= 5.25 for x in [5.5, 10.5]), then branches
    // directly from the routed track cell (8.0, 5.0, L0) via a T-junction via to P3(8.0, 13.0)
    // on L1 without any 1-cell planar dogleg.
    let mut b = Board::builder("t_junction_via", Rect::from_mm(0.0, 0.0, 16.0, 16.0)).layers(2);
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 5.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(12.0, 5.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P3",
        Point::mm(8.0, 13.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(sig),
    );
    b.add_keepout(
        "K_L0_BOT",
        Rect::from_mm(5.5, 0.0, 10.5, 4.65),
        LayerSet::Single(LayerId(0)),
    );
    b.add_keepout(
        "K_L0_TOP",
        Rect::from_mm(5.5, 5.35, 10.5, 16.0),
        LayerSet::Single(LayerId(0)),
    );
    let board = b.build();

    let router = GridRouter::default();
    let out = router
        .route(&board)
        .expect("T-junction via board must route cleanly");
    assert_eq!(
        out.solution.vias.len(),
        1,
        "expected exactly 1 T-junction via, got: {:?}",
        out.solution.vias
    );
    assert_eq!(
        out.solution.vias[0].position.y,
        Nm::from_mm(5.0),
        "expected T-junction via directly on routed L0 track trunk y=5.0, got: {:?}",
        out.solution.vias[0].position
    );
    assert!(
        out.solution.vias[0].position.x >= Nm::from_mm(7.75)
            && out.solution.vias[0].position.x <= Nm::from_mm(8.25),
        "expected T-junction via aligned with P3 copper [7.75..=8.25], got: {:?}",
        out.solution.vias[0].position
    );
    // All L0 tracks must stay strictly on y = 5.0 (zero planar dogleg off the trunk).
    for t in out.solution.tracks.iter().filter(|t| t.layer == LayerId(0)) {
        assert_eq!(
            t.start.y,
            Nm::from_mm(5.0),
            "unexpected L0 dogleg track: {t:?}"
        );
        assert_eq!(
            t.end.y,
            Nm::from_mm(5.0),
            "unexpected L0 dogleg track: {t:?}"
        );
    }

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "t_junction_via",
            description: "T-junction via landing directly on a routed track cell",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations and 100% connectivity, got: {:?}",
        outcome.drc.violations
    );
    assert_eq!(outcome.drc.metrics.routed_nets, 1);
}

#[test]
fn symmetric_smd_via_in_pad_offgrid_stubs_and_converging_dedup() {
    let router = GridRouter::default();

    // Part A: Symmetric `allow_via_in_pad = true` off-grid Tier-1 SMD via-only departure
    // (N1: L0 -> L1) and off-grid Tier-1 SMD via-only arrival (N2: L1 -> L0).
    // Because each coaxial via already achieves Electrical Contact with its pad copper,
    // contact-only stub emission produces ZERO redundant L0 off-grid stubs.
    let mut b = Board::builder("offgrid_vip", Rect::from_mm(0.0, 0.0, 20.0, 14.0)).layers(2);
    b = b.rules(pcb_core::DesignRules {
        via_in_pad: pcb_core::ViaInPadPolicy::AllowAll,
        ..Default::default()
    });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    let p_src = Point::mm(4.10, 5.10);
    let p_dst = Point::mm(14.10, 9.10);
    b.add_smd_circle_pad("P_SRC", p_src, Nm::from_mm(0.4), LayerId(0), Some(n1));
    b.add_smd_circle_pad(
        "P_END",
        Point::mm(4.0, 9.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "Q_START",
        Point::mm(14.0, 5.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(n2),
    );
    b.add_smd_circle_pad("Q_DST", p_dst, Nm::from_mm(0.4), LayerId(0), Some(n2));
    let board = b.build();

    let out = router
        .route(&board)
        .expect("symmetric off-grid SMD via-in-pad must route");
    assert!(
        out.solution
            .vias
            .iter()
            .any(|v| v.net == n1 && v.position.distance_nm(p_src) <= 200_000.0),
        "expected source SMD via-in-pad inside P_SRC copper, got vias: {:?}",
        out.solution.vias
    );
    assert!(
        out.solution
            .vias
            .iter()
            .any(|v| v.net == n2 && v.position.distance_nm(p_dst) <= 200_000.0),
        "expected target SMD via-in-pad inside Q_DST copper, got vias: {:?}",
        out.solution.vias
    );
    let n1_l0_tracks: Vec<&Track> = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == n1 && t.layer == LayerId(0))
        .collect();
    assert!(
        n1_l0_tracks.is_empty(),
        "Tier-1 via-in-pad departure already achieves Electrical Contact and must emit 0 stubs, got: {n1_l0_tracks:?}"
    );
    let n2_l0_tracks: Vec<&Track> = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == n2 && t.layer == LayerId(0))
        .collect();
    assert!(
        n2_l0_tracks.is_empty(),
        "Tier-1 via-in-pad arrival already achieves Electrical Contact and must emit 0 stubs, got: {n2_l0_tracks:?}"
    );

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "offgrid_vip",
            description: "symmetric allow_via_in_pad off-grid Tier-1 SMD zero-stub contact",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected clean DRC + 100% connectivity, got: {:?}",
        outcome.drc.violations
    );

    // Part B: Tier-1 off-grid pad (0.8 mm at (10.10, 5.10)) emits 0 redundant stubs, whereas
    // a tiny Tier-2 off-grid pad (0.10 mm at (10.125, 5.125), 0.14 mm trace width on 0.25 mm
    // pitch -> nearest grid cell is 0.127 mm from pad edge > 0.07 mm half-width) with
    // converging segments emits a single deduplicated verified stub.
    let mut b2 = Board::builder("converging_stubs", Rect::from_mm(0.0, 0.0, 20.0, 16.0)).layers(2);
    b2 = b2.rules(DesignRules {
        trace_width: Nm::from_mm(0.14),
        clearance: Nm::from_mm(0.15),
        ..Default::default()
    });
    let sig = b2.add_net("SIG");
    let p_tiny = Point::mm(10.125, 5.125);
    b2.add_smd_circle_pad("TINY_MID", p_tiny, Nm::from_mm(0.10), LayerId(0), Some(sig));
    b2.add_smd_circle_pad(
        "LEFT",
        Point::mm(4.10, 5.10),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(sig),
    );
    b2.add_smd_circle_pad(
        "TOP",
        Point::mm(10.0, 11.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(sig),
    );
    let board2 = b2.build();

    let out2 = router
        .route(&board2)
        .expect("converging tiny off-grid pad net must route");
    let tiny_stub_count = out2
        .solution
        .tracks
        .iter()
        .filter(|t| t.layer == LayerId(0) && (t.start == p_tiny || t.end == p_tiny))
        .count();
    assert!(
        tiny_stub_count >= 1,
        "Tier-2 tiny off-grid pad must emit at least 1 stub to p_tiny: {:?}",
        out2.solution.tracks
    );
    // No duplicate stubs from the same grid cell to `p_tiny`.
    let mut stub_starts: Vec<Point> = out2
        .solution
        .tracks
        .iter()
        .filter(|t| t.layer == LayerId(0) && (t.start == p_tiny || t.end == p_tiny))
        .map(|t| if t.start == p_tiny { t.end } else { t.start })
        .collect();
    let raw_count = stub_starts.len();
    stub_starts.sort_unstable_by_key(|p| (p.x.0, p.y.0));
    stub_starts.dedup();
    assert_eq!(
        stub_starts.len(),
        raw_count,
        "converging segments must deduplicate stubs per (pad, cell): {:?}",
        out2.solution.tracks
    );
    // Tier-1 off-grid pad `LEFT` at (4.10, 5.10) must NOT receive an off-grid stub.
    assert!(
        !out2
            .solution
            .tracks
            .iter()
            .any(|t| t.start == Point::mm(4.10, 5.10) || t.end == Point::mm(4.10, 5.10)),
        "Tier-1 off-grid pad LEFT must emit 0 redundant stubs: {:?}",
        out2.solution.tracks
    );
    let outcome2 = run_scenario(
        &router,
        &Scenario {
            id: "converging_stubs",
            description: "Tier-1 zero-stub + Tier-2 deduplicated stub on converging segments",
            board: board2,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome2.drc.is_clean(),
        "expected clean DRC, got: {:?}",
        outcome2.drc.violations
    );
}

#[test]
fn four_layer_intermediate_via_span_tap_uses_zero_extra_vias() {
    // 4-layer board under default through-via-only (`L0..=L3`):
    // MST routes P1(4,5,L0) -> P2(9,5,L3) [5mm] first, dropping a single L0..=L3 via whose
    // intermediate L1/L2 cells are seeded into `tree_cells`; then P3(16,5,L1) [7mm] taps the
    // existing via barrel on L1 at g = 0 with 0 extra vias.
    let mut b = Board::builder("four_layer_via_tap", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(4);
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 5.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(9.0, 5.0),
        Nm::from_mm(0.8),
        LayerId(3),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P3",
        Point::mm(16.0, 5.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(sig),
    );
    let board = b.build();

    let router = GridRouter::default();
    let out = router
        .route(&board)
        .expect("4-layer intermediate via-span tap must route");
    assert_eq!(
        out.solution.vias.len(),
        1,
        "expected inner-layer pin P3 to tap existing via with 0 extra vias, got: {:?}",
        out.solution.vias
    );
    let via = &out.solution.vias[0];
    assert!(
        via.is_through(LayerId(0), LayerId(3)),
        "expected L0..=L3 through-via, got: {via:?}"
    );
    assert!(
        out.solution
            .tracks
            .iter()
            .any(|t| t.layer == LayerId(1) && (t.start == via.position || t.end == via.position)),
        "expected L1 track tapping existing via barrel at {:?}, got tracks: {:?}",
        via.position,
        out.solution.tracks
    );

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "four_layer_via_tap",
            description: "4-layer inner-layer pin taps existing F.Cu..B.Cu via with 0 extra vias",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations and 100% connectivity, got: {:?}",
        outcome.drc.violations
    );
    assert_eq!(outcome.drc.metrics.routed_nets, 1);
}

#[test]
fn router_crosses_pour_only_keepout_and_respects_track_and_via_restrictions() {
    use pcb_core::KeepoutRestrictions;

    let router = GridRouter::default();

    // 1. Full-height pour-only keepout spanning all layers across the center:
    // tracks and vias must cross it cleanly with zero DRC violations.
    let mut b = Board::builder("pour_only_ko", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(2);
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 6.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(17.0, 6.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(sig),
    );
    b.add_keepout_with_restrictions(
        "KO_POUR_WALL",
        Rect::from_mm(6.0, 0.0, 14.0, 12.0),
        LayerSet::All,
        KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    );
    let board = b.build();

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "pour_only_ko",
            description: "tracks and vias route cleanly across a full-height pour-only keepout",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations across pour-only keepout, got: {:?}",
        outcome.drc.violations
    );
    assert_eq!(outcome.drc.metrics.routed_nets, 1);

    // 2. Full-height via-only keepout covering x=6..14 on all layers:
    // L0->L1 net can still run tracks straight through x=6..14 while placing its via outside.
    let mut b2 = Board::builder("via_only_ko", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(2);
    let sig2 = b2.add_net("SIG2");
    b2.add_smd_circle_pad(
        "Q1",
        Point::mm(3.0, 6.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(sig2),
    );
    b2.add_smd_circle_pad(
        "Q2",
        Point::mm(17.0, 6.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(sig2),
    );
    b2.add_keepout_with_restrictions(
        "KO_VIA_WALL",
        Rect::from_mm(6.0, 0.0, 14.0, 12.0),
        LayerSet::All,
        KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    );
    let board2 = b2.build();
    let outcome2 = run_scenario(
        &router,
        &Scenario {
            id: "via_only_ko",
            description: "tracks cross via-only keepout while vias detour outside",
            board: board2,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome2.error.is_none(),
        "route error: {:?}",
        outcome2.error
    );
    assert!(
        outcome2.drc.is_clean(),
        "expected 0 DRC violations with via-only keepout, got: {:?}",
        outcome2.drc.violations
    );
    assert_eq!(outcome2.drc.metrics.routed_nets, 1);
}

#[test]
fn diagonal_x_crossing_parallel_45_and_static_diagonal_obstacles() {
    use pcb_core::{DesignRules, KeepoutRestrictions, Polygon};

    // 1. Fine-pitch X-crossing prevention: trace_width + clearance = 0.30 mm <= pitch = 0.50 mm.
    // On a 1-layer board, N1 ((4,4)->(5.5,5.5)) and N2 ((5.5,4)->(4,5.5)) cannot X-cross.
    let mut b1 = Board::builder("diag_no_x", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(1);
    b1 = b1.rules(DesignRules {
        trace_width: Nm::from_mm(0.15),
        clearance: Nm::from_mm(0.15),
        edge_clearance: Nm::from_mm(0.3),
        ..Default::default()
    });
    let n1 = b1.add_net("N1");
    let n2 = b1.add_net("N2");
    b1.add_smd_circle_pad(
        "A1",
        Point::mm(4.0, 4.0),
        Nm::from_mm(0.25),
        LayerId(0),
        Some(n1),
    );
    b1.add_smd_circle_pad(
        "A2",
        Point::mm(5.5, 5.5),
        Nm::from_mm(0.25),
        LayerId(0),
        Some(n1),
    );
    b1.add_smd_circle_pad(
        "B1",
        Point::mm(5.5, 4.0),
        Nm::from_mm(0.25),
        LayerId(0),
        Some(n2),
    );
    b1.add_smd_circle_pad(
        "B2",
        Point::mm(4.0, 5.5),
        Nm::from_mm(0.25),
        LayerId(0),
        Some(n2),
    );
    let board1 = b1.build();

    let fine_router = GridRouter::new(pcb_router_grid::GridConfig {
        pitch: Nm::from_mm(0.5),
        ..Default::default()
    });
    let out1 = run_scenario(
        &fine_router,
        &Scenario {
            id: "diag_no_x",
            description: "fine-pitch single-layer nets cannot X-cross diagonally",
            board: board1,
        },
        &quiet_harness_cfg(),
    );
    assert!(out1.error.is_none(), "route error: {:?}", out1.error);
    assert!(
        out1.drc.is_clean(),
        "X-crossing or clearance violation detected: {:?}",
        out1.drc.violations
    );

    // 2. Parallel 45° tracks + preserved orthogonal 1-pitch channel capacity:
    // pitch = 0.50 mm, trace_width = 0.20 mm, clearance = 0.20 mm (req_tt = 0.40 mm):
    // - orthogonal tracks at 1-pitch spacing (0.50 mm >= 0.40 mm) fit cleanly in a narrow slot;
    // - parallel 45° tracks at 1-step spacing (0.353 mm < 0.40 mm) are pushed apart for 0 DRC.
    let mut b2 =
        Board::builder("diag_par_and_ortho", Rect::from_mm(0.0, 0.0, 16.0, 14.0)).layers(1);
    b2 = b2.rules(DesignRules {
        trace_width: Nm::from_mm(0.20),
        clearance: Nm::from_mm(0.20),
        edge_clearance: Nm::from_mm(0.3),
        ..Default::default()
    });
    let p1 = b2.add_net("P1");
    let p2 = b2.add_net("P2");
    b2.add_smd_circle_pad(
        "P1_A",
        Point::mm(2.0, 3.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(p1),
    );
    b2.add_smd_circle_pad(
        "P1_B",
        Point::mm(6.0, 7.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(p1),
    );
    b2.add_smd_circle_pad(
        "P2_A",
        Point::mm(2.5, 3.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(p2),
    );
    b2.add_smd_circle_pad(
        "P2_B",
        Point::mm(6.5, 7.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(p2),
    );

    // Orthogonal 2-track channel at y = 10.0 and y = 10.5 (1 pitch apart), bounded by keepouts at y <= 9.65 and y >= 10.85.
    let o1 = b2.add_net("O1");
    let o2 = b2.add_net("O2");
    b2.add_smd_circle_pad(
        "O1_A",
        Point::mm(2.0, 10.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(o1),
    );
    b2.add_smd_circle_pad(
        "O1_B",
        Point::mm(13.0, 10.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(o1),
    );
    b2.add_smd_circle_pad(
        "O2_A",
        Point::mm(2.0, 10.5),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(o2),
    );
    b2.add_smd_circle_pad(
        "O2_B",
        Point::mm(13.0, 10.5),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(o2),
    );
    b2.add_keepout("CH_BOT", Rect::from_mm(5.0, 8.5, 10.0, 9.65), LayerSet::All);
    b2.add_keepout(
        "CH_TOP",
        Rect::from_mm(5.0, 10.85, 10.0, 12.0),
        LayerSet::All,
    );
    let board2 = b2.build();

    let out2 = run_scenario(
        &fine_router,
        &Scenario {
            id: "diag_par_and_ortho",
            description: "parallel 45-deg tracks maintain exact clearance while orthogonal 1-pitch channel fits",
            board: board2,
        },
        &quiet_harness_cfg(),
    );
    assert!(out2.error.is_none(), "route error: {:?}", out2.error);
    assert!(
        out2.drc.is_clean(),
        "parallel 45-deg or orthogonal channel DRC violation: {:?}",
        out2.drc.violations
    );

    // 3. Static diagonal obstacles: small cutout + small tracks-blocking keepout centered on a
    // diagonal midpoint (not covering grid corners) must block diagonal cuts while pour-only passes.
    let mut b3 = Board::builder("static_diag_obs", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(1);
    b3 = b3.rules(DesignRules {
        trace_width: Nm::from_mm(0.20),
        clearance: Nm::from_mm(0.20),
        edge_clearance: Nm::from_mm(0.10),
        ..Default::default()
    });
    // Small cutout centered at (5.25, 5.25) inside square (5.0..5.5, 5.0..5.5) (corners >= 0.25mm away > 0.20mm).
    b3.add_cutout(Polygon::from_rect(Rect::from_mm(5.20, 5.20, 5.30, 5.30)));
    // Small tracks-blocking keepout centered at (7.25, 7.25) inside square (7.0..7.5, 7.0..7.5).
    b3.add_keepout_with_restrictions(
        "TINY_KO",
        Rect::from_mm(7.20, 7.20, 7.30, 7.30),
        LayerSet::All,
        KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    );
    // Pour-only keepout centered at (6.25, 6.25) must NOT block diagonals.
    b3.add_keepout_with_restrictions(
        "POUR_KO",
        Rect::from_mm(6.20, 6.20, 6.30, 6.30),
        LayerSet::All,
        KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    );
    let s3 = b3.add_net("S3");
    b3.add_smd_circle_pad(
        "S3_A",
        Point::mm(4.0, 4.0),
        Nm::from_mm(0.4),
        LayerId(0),
        Some(s3),
    );
    b3.add_smd_circle_pad(
        "S3_B",
        Point::mm(8.5, 8.5),
        Nm::from_mm(0.4),
        LayerId(0),
        Some(s3),
    );
    let board3 = b3.build();

    let out3 = run_scenario(
        &fine_router,
        &Scenario {
            id: "static_diag_obs",
            description: "static diagonal flags block midpoint cutouts and track keepouts but allow pour-only",
            board: board3,
        },
        &quiet_harness_cfg(),
    );
    assert!(out3.error.is_none(), "route error: {:?}", out3.error);
    assert!(
        out3.drc.is_clean(),
        "static diagonal obstacle DRC violation: {:?}",
        out3.drc.violations
    );
}

#[test]
fn per_net_rules_do_not_inflate_fine_channels_and_enforce_wide_hv_neckdown_drc() {
    // 1-layer board with:
    // - Two wide/HV power nets (`HV1`: w=1.0mm, c=0.6mm; `PWR2`: w=0.8mm, c=0.4mm) crossing near
    //   each other and near standard/neckdown nets so wide-vs-wide, wide-vs-standard, HV, and
    //   neckdown combinations are all exercised simultaneously.
    // - Two fine standard signal nets (`SIG1`, `SIG2`: w=0.20mm, c=0.20mm) forced through a
    //   tight 1.0mm keepout slot (`y in [13.80, 14.70]` -> tracks at `y = 14.0` and `y = 14.5`,
    //   which requires exact per-net width & clearance and would be completely blocked if the
    //   1.0mm/0.6mm HV net inflated global static or inter-net halos).
    // - A neckdown net (`NECK`: w=0.12mm, c=0.15mm) squeezed through a 0.24mm-wide keepout slot
    //   (`y in [16.88, 17.12]` -> only passable at `y = 17.0` with w=0.12mm, blocked at base w=0.20mm).
    let mut b = Board::builder("per_net_fidelity", Rect::from_mm(0.0, 0.0, 26.0, 20.0)).layers(1);
    b = b.rules(DesignRules {
        trace_width: Nm::from_mm(0.20),
        clearance: Nm::from_mm(0.20),
        edge_clearance: Nm::from_mm(0.30),
        ..Default::default()
    });

    let hv1 = b.add_net_with_rules("HV1", Some(Nm::from_mm(1.0)), Some(Nm::from_mm(0.6)));
    let pwr2 = b.add_net_with_rules("PWR2", Some(Nm::from_mm(0.8)), Some(Nm::from_mm(0.4)));
    let sig1 = b.add_net("SIG1");
    let sig2 = b.add_net("SIG2");
    let neck = b.add_net_with_rules("NECK", Some(Nm::from_mm(0.12)), Some(Nm::from_mm(0.15)));

    // Wide-vs-wide + HV parallel runs in the lower region (y = 3.0..8.0).
    b.add_smd_circle_pad(
        "HV_A",
        Point::mm(3.0, 3.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(hv1),
    );
    b.add_smd_circle_pad(
        "HV_B",
        Point::mm(22.0, 4.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(hv1),
    );
    b.add_smd_circle_pad(
        "PWR_A",
        Point::mm(3.0, 6.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(pwr2),
    );
    b.add_smd_circle_pad(
        "PWR_B",
        Point::mm(22.0, 6.5),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(pwr2),
    );

    // Fine signal pair forced through a tight 2-track keepout channel at y = 14.0 and y = 14.5.
    // Keepout walls block y <= 13.85 and y >= 14.65 for x in [9.0, 17.0] — fits w=0.20mm/c=0.20mm
    // cleanly (margin 0.15mm >= 0.10mm half-width, track spacing 0.50mm >= 0.40mm), while a
    // full-width keepout wall below (y in [10.0, 13.85]) and above (y in [14.65, 16.92]) forces
    // SIG1 and SIG2 through this channel.
    b.add_smd_circle_pad(
        "S1_A",
        Point::mm(4.0, 14.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(sig1),
    );
    b.add_smd_circle_pad(
        "S1_B",
        Point::mm(22.0, 14.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(sig1),
    );
    b.add_smd_circle_pad(
        "S2_A",
        Point::mm(4.0, 14.5),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(sig2),
    );
    b.add_smd_circle_pad(
        "S2_B",
        Point::mm(22.0, 14.5),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(sig2),
    );
    b.add_keepout(
        "SIG_CH_BOT",
        Rect::from_mm(10.0, 9.5, 16.0, 13.85),
        LayerSet::All,
    );
    b.add_keepout(
        "SIG_CH_TOP",
        Rect::from_mm(10.0, 14.65, 16.0, 16.92),
        LayerSet::All,
    );

    // Neckdown net forced through a 0.16mm-wide slot at y = 17.0 (walls at y <= 16.92 and
    // y >= 17.08 -> passes w=0.12mm (half=0.06mm <= 0.08mm) and blocks base w=0.20mm (half=0.10mm)).
    b.add_smd_circle_pad(
        "NK_A",
        Point::mm(4.0, 17.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(neck),
    );
    b.add_smd_circle_pad(
        "NK_B",
        Point::mm(22.0, 17.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(neck),
    );
    b.add_keepout(
        "NECK_CH_TOP",
        Rect::from_mm(10.0, 17.08, 16.0, 20.0),
        LayerSet::All,
    );

    let board = b.build();
    let router = GridRouter::new(GridConfig {
        pitch: Nm::from_mm(0.25),
        ..Default::default()
    });
    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "per_net_fidelity",
            description: "per-net rules avoid global-max inflation while passing wide/HV/neckdown DRC",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations and 100% connectivity, got: {:?}",
        outcome.drc.violations
    );
    assert_eq!(outcome.drc.metrics.routed_nets, 5);
}

#[test]
fn three_tier_pad_entry_avoids_foreign_pad_and_keepout_stubs_and_handles_tier3_edge_pad() {
    let router = GridRouter::new(GridConfig {
        pitch: Nm::from_mm(0.25),
        ..Default::default()
    });

    // Part 1 (Tier-2 verified stub selection): Tiny off-grid pad `P_TINY` (0.10 mm at
    // (5.125, 5.125), 0.14 mm trace width -> no grid point directly contacts it) sits right
    // next to a tracks-blocking keepout at (4.85..5.05, 4.85..5.05) and a foreign pad on the
    // left that would make a stub from (5.0, 5.0) or (5.0, 5.25) violate DRC, while (5.25, 5.25)
    // has a completely clear stub. Tier-2 verification must pick a clean entry cell with 0 DRC.
    let mut b1 = Board::builder("tier2_stub_verify", Rect::from_mm(0.0, 0.0, 16.0, 12.0)).layers(1);
    b1 = b1.rules(DesignRules {
        trace_width: Nm::from_mm(0.14),
        clearance: Nm::from_mm(0.15),
        ..Default::default()
    });
    let sig = b1.add_net("SIG");
    let foreign = b1.add_net("FOREIGN");
    let p_tiny = Point::mm(5.125, 5.125);
    b1.add_smd_circle_pad("P_TINY", p_tiny, Nm::from_mm(0.10), LayerId(0), Some(sig));
    b1.add_smd_circle_pad(
        "P_END",
        Point::mm(12.0, 5.25),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig),
    );
    // Keepout blocking the (5.0, 5.0) snapped corner stub.
    b1.add_keepout(
        "KO_NEAR_TINY",
        Rect::from_mm(4.75, 4.75, 5.02, 5.02),
        LayerSet::Single(LayerId(0)),
    );
    // Foreign pad blocking the left side (x <= 5.0) near y = 5.25.
    b1.add_smd_circle_pad(
        "F_LEFT",
        Point::mm(4.65, 5.35),
        Nm::from_mm(0.4),
        LayerId(0),
        Some(foreign),
    );
    let board1 = b1.build();

    let out1 = run_scenario(
        &router,
        &Scenario {
            id: "tier2_stub_verify",
            description: "Tier-2 stub verification avoids keepout and foreign pad",
            board: board1,
        },
        &quiet_harness_cfg(),
    );
    assert!(out1.error.is_none(), "route error: {:?}", out1.error);
    assert!(
        out1.drc.is_clean(),
        "Tier-2 verified stub must produce 0 DRC violations, got: {:?}",
        out1.drc.violations
    );

    // Part 2 (Tier-3 pinched/edge fallback per ADR-0001): Pads placed 1 grid step inside
    // `edge_clearance` (`edge_t = 0.70 mm` at `x = 0.50 mm` and `x = 11.50 mm`) so both Tier 1
    // and Tier 2 are empty on both pads; Tier-3 fallback must keep both source and target
    // routable and achieve 100% connectivity.
    let mut b2 = Board::builder("tier3_edge_pad", Rect::from_mm(0.0, 0.0, 12.0, 10.0)).layers(1);
    b2 = b2.rules(DesignRules {
        trace_width: Nm::from_mm(0.20),
        clearance: Nm::from_mm(0.20),
        edge_clearance: Nm::from_mm(0.60),
        ..Default::default()
    });
    let edge_net = b2.add_net("EDGE_NET");
    // Pads centered at x = 0.50 mm and x = 11.50 mm (inside edge_t = 0.70 mm, adjacent to
    // unblocked columns x = 0.75 mm and x = 11.25 mm).
    b2.add_smd_circle_pad(
        "P_EDGE_L",
        Point::mm(0.50, 5.0),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(edge_net),
    );
    b2.add_smd_circle_pad(
        "P_EDGE_R",
        Point::mm(11.50, 5.0),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(edge_net),
    );
    let board2 = b2.build();
    let out2 = run_scenario(
        &router,
        &Scenario {
            id: "tier3_edge_pad",
            description: "Tier-3 fallback keeps overhanging/pinched edge pads routable",
            board: board2,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        out2.error.is_none(),
        "Tier-3 fallback must keep overhanging/pinched edge pads routable: {:?}",
        out2.error
    );
    assert_eq!(
        out2.drc.metrics.routed_nets, 1,
        "Tier-3 edge pad net must achieve 100% connectivity, violations: {:?}",
        out2.drc.violations
    );
}

#[test]
fn tier2_stub_occupancy_blocks_foreign_crossing_and_collinear_tier1_emits_zero_stubs() {
    let router = GridRouter::new(GridConfig {
        pitch: Nm::from_mm(0.25),
        ..Default::default()
    });

    // Part 1: Multi-pitch Tier-2 stub occupancy stamping.
    // Tiny off-grid pad `P0` at (5.125, 5.125) has nearby keepouts blocking 1-pitch cells
    // around (5.0, 5.0)/(5.25, 5.0)/(5.0, 5.25)/(5.25, 5.25), forcing a multi-pitch Tier-2
    // stub toward (5.75, 5.75) that crosses near (5.50, 5.50). A foreign net `CROSS` placed
    // so its straight line crosses right through (5.50, 5.50) must see the stamped stub halo
    // and route around it with 0 DRC violations.
    let mut b1 = Board::builder("tier2_stub_occ", Rect::from_mm(0.0, 0.0, 14.0, 12.0)).layers(1);
    b1 = b1.rules(DesignRules {
        trace_width: Nm::from_mm(0.14),
        clearance: Nm::from_mm(0.15),
        ..Default::default()
    });
    let sig = b1.add_net("SIG");
    let cross = b1.add_net("CROSS");
    b1.add_smd_circle_pad(
        "P0",
        Point::mm(5.125, 5.125),
        Nm::from_mm(0.10),
        LayerId(0),
        Some(sig),
    );
    b1.add_smd_circle_pad(
        "P1",
        Point::mm(9.0, 9.0),
        Nm::from_mm(0.50),
        LayerId(0),
        Some(sig),
    );
    // Keepout blocks (5.0, 5.0), (5.0, 5.25), (5.25, 5.0), (5.25, 5.25) while leaving the
    // diagonal corridor toward (5.50, 5.50) / (5.75, 5.75) clear for `P0`'s stub.
    b1.add_keepout(
        "KO_W",
        Rect::from_mm(4.70, 4.70, 5.02, 5.45),
        LayerSet::Single(LayerId(0)),
    );
    b1.add_keepout(
        "KO_S",
        Rect::from_mm(4.70, 4.70, 5.45, 5.02),
        LayerSet::Single(LayerId(0)),
    );
    b1.add_keepout(
        "KO_NE_PIN",
        Rect::from_mm(5.23, 5.23, 5.27, 5.27),
        LayerSet::Single(LayerId(0)),
    );
    // Foreign net whose shortest path goes directly through (5.50, 5.50).
    b1.add_smd_circle_pad(
        "C_A",
        Point::mm(5.50, 2.0),
        Nm::from_mm(0.50),
        LayerId(0),
        Some(cross),
    );
    b1.add_smd_circle_pad(
        "C_B",
        Point::mm(5.50, 9.0),
        Nm::from_mm(0.50),
        LayerId(0),
        Some(cross),
    );
    let board1 = b1.build();
    let out1 = run_scenario(
        &router,
        &Scenario {
            id: "tier2_stub_occ",
            description: "Tier-2 stub occupancy prevents foreign net short across stub midpoint",
            board: board1,
        },
        &quiet_harness_cfg(),
    );
    assert!(out1.error.is_none(), "route error: {:?}", out1.error);
    assert!(
        out1.drc.is_clean(),
        "foreign net must respect stamped Tier-2 stub halo with 0 DRC violations, got: {:?}",
        out1.drc.violations
    );

    // Part 2: Collinear-merged track passing through an off-grid Tier-1 pad's cell on a
    // 0-step short-circuit must NOT emit a redundant stub to `pad.position`.
    let mut b2 = Board::builder(
        "collinear_tier1_zero_stub",
        Rect::from_mm(0.0, 0.0, 14.0, 10.0),
    )
    .layers(1);
    let bus = b2.add_net("BUS");
    let p_mid_offgrid = Point::mm(6.05, 5.05);
    b2.add_smd_circle_pad(
        "B_LEFT",
        Point::mm(2.0, 5.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(bus),
    );
    b2.add_smd_circle_pad(
        "B_RIGHT",
        Point::mm(10.0, 5.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(bus),
    );
    b2.add_smd_circle_pad(
        "B_MID",
        p_mid_offgrid,
        Nm::from_mm(0.6),
        LayerId(0),
        Some(bus),
    );
    let board2 = b2.build();
    let routed2 = router
        .route(&board2)
        .expect("collinear 3-pin net must route cleanly");
    assert!(
        !routed2
            .solution
            .tracks
            .iter()
            .any(|t| t.start == p_mid_offgrid || t.end == p_mid_offgrid),
        "collinear-merged track crossing Tier-1 pad must emit 0 redundant stubs: {:?}",
        routed2.solution.tracks
    );
    let out2 = run_scenario(
        &router,
        &Scenario {
            id: "collinear_tier1_zero_stub",
            description: "collinear-merged track through Tier-1 off-grid pad emits 0 stubs",
            board: board2,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        out2.drc.is_clean(),
        "expected 0 DRC violations, got: {:?}",
        out2.drc.violations
    );
}

#[test]
fn fine_pitch_pad_entry_neckdown_emits_narrow_stub_and_full_width_trunk() {
    // 0.8 mm power net entering the middle pad of a tight 0.5 mm-pitch SMD row:
    // adjacent foreign pads sit 0.5 mm away on both sides, so a 0.8 mm stub cannot clear
    // them (0.4 + 0.125 + 0.2 = 0.725 mm > 0.5 mm), while a necked stub (e.g. 0.25 mm)
    // exits cleanly to a full-0.8 mm-legal handoff cell and routes the trunk at 0.8 mm.
    let mut b = Board::builder("fine_pitch_neckdown", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.2),
            min_trace_width: Some(Nm::from_mm(0.15)),
            clearance: Nm::from_mm(0.15),
            edge_clearance: Nm::from_mm(0.3),
            ..Default::default()
        });
    let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.8)), None);
    let sig_l = b.add_net("SIG_L");
    let sig_r = b.add_net("SIG_R");

    // 0.5 mm-pitch SMD row centered at y=6.0: pads 0.22 mm x 0.8 mm at x = 4.5, 5.0, 5.5
    let fine_shape = PadShape::Rect {
        width: Nm::from_mm(0.22),
        height: Nm::from_mm(0.8),
    };
    b.add_pad(
        "U1.1",
        Point::mm(4.5, 6.0),
        fine_shape.clone(),
        0,
        LayerSet::Single(LayerId(0)),
        Some(sig_l),
        None,
    );
    b.add_pad(
        "U1.2",
        Point::mm(5.0, 6.0),
        fine_shape.clone(),
        0,
        LayerSet::Single(LayerId(0)),
        Some(pwr),
        None,
    );
    b.add_pad(
        "U1.3",
        Point::mm(5.5, 6.0),
        fine_shape,
        0,
        LayerSet::Single(LayerId(0)),
        Some(sig_r),
        None,
    );

    // Large remote destination pad for PWR
    b.add_smd_circle_pad(
        "J1.1",
        Point::mm(15.0, 6.0),
        Nm::from_mm(1.4),
        LayerId(0),
        Some(pwr),
    );
    // Remote pads for SIG_L and SIG_R so they also route cleanly
    b.add_smd_circle_pad(
        "R1.1",
        Point::mm(2.0, 3.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig_l),
    );
    b.add_smd_circle_pad(
        "R2.1",
        Point::mm(8.0, 9.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig_r),
    );

    let board = b.build();
    let cfg = GridConfig::default();
    let router = GridRouter::new(cfg.clone());
    let routed = router
        .route(&board)
        .expect("fine-pitch neckdown board must route");

    let pwr_tracks: Vec<&Track> = routed
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == pwr)
        .collect();
    assert!(!pwr_tracks.is_empty(), "PWR net must emit tracks");

    let floor = board.effective_min_trace_width(pwr);
    let target_w = board.effective_trace_width(pwr);
    let necked: Vec<&&Track> = pwr_tracks.iter().filter(|t| t.width < target_w).collect();
    let full: Vec<&&Track> = pwr_tracks.iter().filter(|t| t.width == target_w).collect();

    assert!(
        !necked.is_empty(),
        "expected at least one necked stub on PWR, got widths: {:?}",
        pwr_tracks.iter().map(|t| t.width).collect::<Vec<_>>()
    );
    assert!(
        !full.is_empty(),
        "expected full 0.8 mm trunk segments on PWR, got widths: {:?}",
        pwr_tracks.iter().map(|t| t.width).collect::<Vec<_>>()
    );
    for t in &necked {
        assert!(
            t.width >= floor,
            "necked stub width {} must be >= floor {}",
            t.width,
            floor
        );
        let len = t.start.distance_nm(t.end);
        assert!(
            len <= cfg.max_neckdown_length.0 as f64 + 1.0,
            "necked stub length {len} nm exceeds max_neckdown_length {}",
            cfg.max_neckdown_length
        );
    }

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "fine_pitch_neckdown",
            description: "0.8 mm power net necking down into 0.5 mm-pitch SMD row",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations, got: {:?}",
        outcome.drc.violations
    );
}

#[test]
fn ample_clearance_small_pad_emits_full_width_no_proactive_neckdown() {
    // 0.8 mm power net entering an isolated 0.3 mm pad with ample surrounding clearance:
    // must NOT proactively narrow just because active_w > pad.shape.min_extent().
    let mut b = Board::builder("ample_clearance_wide", Rect::from_mm(0.0, 0.0, 16.0, 10.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.2),
            min_trace_width: Some(Nm::from_mm(0.15)),
            clearance: Nm::from_mm(0.2),
            edge_clearance: Nm::from_mm(0.3),
            ..Default::default()
        });
    let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.8)), None);

    b.add_smd_circle_pad(
        "P_SMALL",
        Point::mm(4.0, 5.0),
        Nm::from_mm(0.3),
        LayerId(0),
        Some(pwr),
    );
    b.add_smd_circle_pad(
        "P_LARGE",
        Point::mm(12.0, 5.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(pwr),
    );

    let board = b.build();
    let router = GridRouter::default();
    let routed = router.route(&board).expect("ample clearance must route");

    let target_w = board.effective_trace_width(pwr);
    assert!(
        !routed.solution.tracks.is_empty(),
        "expected routed tracks on PWR"
    );
    for t in &routed.solution.tracks {
        assert_eq!(
            t.width, target_w,
            "must not proactively narrow when full width {target_w} is legal; got {}",
            t.width
        );
    }

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "ample_clearance_wide",
            description: "0.8 mm net on isolated 0.3 mm pad must not proactively narrow",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations, got: {:?}",
        outcome.drc.violations
    );
}

#[test]
fn wide_trace_via_landing_respects_active_width_pad_clearance() {
    // Regression for active_w (0.8 mm) > via_diameter (0.6 mm):
    // A foreign SMD pad on L1 sits 0.525 mm from the shortest via column (8.0, 5.0),
    // which is legal for a 0.6 mm via (0.3 + 0.2 = 0.500 mm <= 0.525 mm) but illegal
    // for an 0.8 mm track leaving that via on L1 (0.4 + 0.2 = 0.600 mm > 0.525 mm).
    let mut b = Board::builder("wide_via_landing", Rect::from_mm(0.0, 0.0, 16.0, 10.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.25),
            clearance: Nm::from_mm(0.2),
            via_diameter: Nm::from_mm(0.6),
            via_drill: Nm::from_mm(0.3),
            edge_clearance: Nm::from_mm(0.3),
            ..Default::default()
        });
    let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.8)), None);
    let foreign = b.add_net("FOREIGN");

    b.add_smd_circle_pad(
        "P_SRC",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(pwr),
    );
    b.add_smd_circle_pad(
        "P_DST",
        Point::mm(13.0, 5.0),
        Nm::from_mm(1.2),
        LayerId(1),
        Some(pwr),
    );
    // Keepout on L0 forces transition to L1 at or before x = 8.0 mm.
    b.add_keepout(
        "KO_L0",
        Rect::from_mm(8.5, 0.0, 16.0, 10.0),
        LayerSet::Single(LayerId(0)),
    );
    // Foreign pad on L1 with bottom edge at y = 5.525 mm (center 5.75 mm, height 0.45 mm):
    // distance to (8.0, 5.0) is 0.525 mm -> via-legal (0.500 mm), track-illegal (0.600 mm).
    b.add_pad(
        "F_L1",
        Point::mm(8.0, 5.75),
        PadShape::Rect {
            width: Nm::from_mm(0.6),
            height: Nm::from_mm(0.45),
        },
        0,
        LayerSet::Single(LayerId(1)),
        Some(foreign),
        None,
    );

    let board = b.build();
    let router = GridRouter::default();
    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "wide_via_landing",
            description: "0.8 mm trace (> 0.6 mm via) must not land a via on a track-blocked cell",
            board,
        },
        &quiet_harness_cfg(),
    );
    assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected 0 DRC violations, got: {:?}",
        outcome.drc.violations
    );
}

#[test]
fn ortho_sagitta_cutout_keepout_pad_and_small_pad_diagonal_tunneling_pass_drc() {
    use pcb_core::Polygon;

    // 1. Orthogonal chord-sagitta across a cutout tip, thin keepout, and foreign pad circle:
    //    All grid endpoints along the straight corridor are unblocked, yet the midpoint of the
    //    orthogonal edge dips inside the clearance radius. The router must detour with 0 DRC errors.
    let mut b1 = Board::builder("ortho_sagitta_e2e", Rect::from_mm(0.0, 0.0, 16.0, 10.0))
        .layers(1)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.25),
            clearance: Nm::from_mm(0.20),
            edge_clearance: Nm::from_mm(0.30),
            ..Default::default()
        });
    let sig = b1.add_net("SIG");
    let foreign = b1.add_net("FOREIGN");

    // SIG runs along y = 5.0 mm from x = 1.5 mm to x = 14.5 mm (pitch = 0.5 mm).
    b1.add_smd_circle_pad(
        "S1",
        Point::mm(1.5, 5.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig),
    );
    b1.add_smd_circle_pad(
        "S2",
        Point::mm(14.5, 5.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig),
    );
    // (a) Diamond cutout whose top vertex (4.25, 4.60) dips 25 um inside edge_t=0.425mm at the
    //     midpoint (4.25, 5.0) of East edge (4.0, 5.0)->(4.5, 5.0), while endpoints are at 0.472mm!
    b1.add_cutout(Polygon::new(vec![
        Point::mm(4.25, 3.90),
        Point::mm(4.60, 4.25),
        Point::mm(4.25, 4.60),
        Point::mm(3.90, 4.25),
    ]));
    // (b) Thin tracks-blocking keepout at midpoint (7.75, 5.0) of East edge (7.5, 5.0)->(8.0, 5.0),
    //     endpoints at 0.20mm >= half_t=0.125mm!
    b1.add_keepout(
        "KO_MID",
        Rect::from_mm(7.70, 4.95, 7.80, 5.05),
        LayerSet::Single(LayerId(0)),
    );
    // (c) Foreign SMD circle pad (d=0.40mm, r=0.20mm) at (11.25, 4.50):
    //     midpoint (11.25, 5.0) edge dist = 0.30mm < req=0.325mm (25 um sagitta!),
    //     endpoints (11.0, 5.0) & (11.5, 5.0) edge dist = 0.359mm >= 0.325mm!
    b1.add_smd_circle_pad(
        "F_SAGITTA",
        Point::mm(11.25, 4.50),
        Nm::from_mm(0.40),
        LayerId(0),
        Some(foreign),
    );

    let router_500 = GridRouter::new(GridConfig {
        pitch: Nm::from_mm(0.50),
        ..Default::default()
    });
    let out1 = run_scenario(
        &router_500,
        &Scenario {
            id: "ortho_sagitta_e2e",
            description: "orthogonal chord-sagitta across cutout, keepout, and foreign pad",
            board: b1.build(),
        },
        &quiet_harness_cfg(),
    );
    assert!(out1.error.is_none(), "route error: {:?}", out1.error);
    assert!(
        out1.drc.is_clean(),
        "expected 0 DRC violations on orthogonal sagitta board, got: {:?}",
        out1.drc.violations
    );

    // 2. Small-pad diagonal tunneling (both small SMD pad and unflashed inner-layer THT barrel):
    //    pitch = 0.50 mm -> pitch/sqrt(2) = 0.3536 mm.
    //    With trace_width = 0.10 mm, clearance = 0.10 mm, and a 0.15 mm circle pad/barrel
    //    centered at (x + 0.5, y + 0.5) * pitch: r + half_t + clr = 0.225 mm < 0.3536 mm, so
    //    ALL FOUR corners of the unit square are unblocked! PAD_EDGE_NEARBY + pad_trees BVH must
    //    prevent the diagonal from tunneling through the pad/barrel on both layers.
    let mut b2 = Board::builder("small_pad_diag_tunnel", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .layers(3)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.10),
            clearance: Nm::from_mm(0.10),
            via_diameter: Nm::from_mm(0.40),
            via_drill: Nm::from_mm(0.20),
            edge_clearance: Nm::from_mm(0.25),
            ..Default::default()
        });
    let n_smd = b2.add_net("N_SMD");
    let n_tht = b2.add_net("N_THT");
    let n_small_obs = b2.add_net("OBS");

    // Diagonal route on L0 from (4.0, 4.0) to (6.0, 6.0) passes directly across (5.25, 5.25).
    b2.add_smd_circle_pad(
        "A1",
        Point::mm(4.0, 4.0),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(n_smd),
    );
    b2.add_smd_circle_pad(
        "A2",
        Point::mm(6.0, 6.0),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(n_smd),
    );
    b2.add_smd_circle_pad(
        "TINY_SMD",
        Point::mm(5.25, 5.25),
        Nm::from_mm(0.15),
        LayerId(0),
        Some(n_small_obs),
    );

    // Diagonal route on inner L1 from (4.0, 4.0) to (6.0, 6.0) passes directly across (4.75, 4.75),
    // where a partial-layer THT pad (flashed on L0 & L2 only, drill = 0.15 mm) pierces L1!
    b2.add_smd_circle_pad(
        "B1",
        Point::mm(4.0, 4.0),
        Nm::from_mm(0.30),
        LayerId(1),
        Some(n_tht),
    );
    b2.add_smd_circle_pad(
        "B2",
        Point::mm(6.0, 6.0),
        Nm::from_mm(0.30),
        LayerId(1),
        Some(n_tht),
    );
    b2.add_pad(
        "TINY_THT",
        Point::mm(4.75, 4.75),
        PadShape::Circle {
            diameter: Nm::from_mm(0.30),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(2)]),
        Some(n_small_obs),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.15))),
    );

    let out2 = run_scenario(
        &router_500,
        &Scenario {
            id: "small_pad_diag_tunnel",
            description: "small SMD pad and unflashed THT barrel must block diagonal tunneling",
            board: b2.build(),
        },
        &quiet_harness_cfg(),
    );
    assert!(out2.error.is_none(), "route error: {:?}", out2.error);
    assert!(
        out2.drc.is_clean(),
        "expected 0 DRC violations on small-pad diagonal tunneling board, got: {:?}",
        out2.drc.violations
    );
}

#[test]
fn grid_router_respects_min_hole_clearance_and_min_hole_to_hole() {
    let mut b = Board::builder("grid_hole_clr", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
        .layers(2)
        .rules(pcb_core::DesignRules {
            trace_width: Nm::from_mm(0.20),
            clearance: Nm::from_mm(0.15),
            via_diameter: Nm::from_mm(0.60),
            via_drill: Nm::from_mm(0.30),
            edge_clearance: Nm::from_mm(0.50),
            min_hole_clearance: Some(Nm::from_mm(0.45)),
            min_hole_to_hole: Some(Nm::from_mm(0.45)),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "A1",
        Point::mm(3.0, 7.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(17.0, 7.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n1),
    );
    // NPTH obstacle directly on the straight line between A1 and A2.
    b.add_pad(
        "NPTH1",
        Point::mm(10.0, 7.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.2))),
    );
    // Crossing net N2 requiring a via near a THT pad.
    b.add_tht_pad(
        "B1",
        Point::mm(10.0, 3.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.7),
        Some(n2),
    );
    b.add_smd_circle_pad(
        "B2",
        Point::mm(10.0, 11.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(n2),
    );

    let router = GridRouter::new(GridConfig {
        pitch: Nm::from_um(250),
        ..Default::default()
    });
    let out = run_scenario(
        &router,
        &Scenario {
            id: "grid_hole_clr",
            description: "GridRouter must respect min_hole_clearance and min_hole_to_hole",
            board: b.build(),
        },
        &quiet_harness_cfg(),
    );
    assert!(out.error.is_none(), "route error: {:?}", out.error);
    assert!(
        out.drc.is_clean(),
        "expected 0 DRC violations with min_hole_clearance & min_hole_to_hole, got: {:?}",
        out.drc.violations
    );
}
