use pcb_core::{Board, LayerId, LayerSet, Nm, PadShape, Point, Rect, RouteError, Router, Track};
use pcb_harness::{HarnessConfig, Scenario, run_scenario};
use pcb_router_grid::GridRouter;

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
        out.solution.vias[0].position,
        Point::mm(8.0, 5.0),
        "expected T-junction via directly on routed L0 track cell (8.0, 5.0), got: {:?}",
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

    // Part A: Symmetric `allow_via_in_pad = true` off-grid source SMD via-only departure
    // (N1: L0 -> L1) and off-grid target SMD via-only arrival (N2: L1 -> L0).
    // Vertical runs on L1 avoid L0's horizontal layer bias, so both N1 and N2 use a
    // via-only touch on L0 with zero planar L0 routing segments.
    let mut b = Board::builder("offgrid_vip", Rect::from_mm(0.0, 0.0, 20.0, 14.0)).layers(2);
    b = b.rules(pcb_core::DesignRules {
        allow_via_in_pad: true,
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
            .any(|v| v.net == n1 && v.position == Point::mm(4.0, 5.0)),
        "expected source SMD via-in-pad at (4.0, 5.0), got vias: {:?}",
        out.solution.vias
    );
    assert!(
        out.solution
            .vias
            .iter()
            .any(|v| v.net == n2 && v.position == Point::mm(14.0, 9.0)),
        "expected target SMD via-in-pad at (14.0, 9.0), got vias: {:?}",
        out.solution.vias
    );
    let n1_l0_tracks: Vec<&Track> = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == n1 && t.layer == LayerId(0))
        .collect();
    assert_eq!(
        n1_l0_tracks.len(),
        1,
        "via-only off-grid source SMD departure must emit exactly 1 L0 stub, got: {n1_l0_tracks:?}"
    );
    assert_eq!(n1_l0_tracks[0].start, Point::mm(4.0, 5.0));
    assert_eq!(n1_l0_tracks[0].end, p_src);

    let n2_l0_tracks: Vec<&Track> = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == n2 && t.layer == LayerId(0))
        .collect();
    assert_eq!(
        n2_l0_tracks.len(),
        1,
        "via-only off-grid target SMD arrival must emit exactly 1 L0 stub, got: {n2_l0_tracks:?}"
    );
    assert_eq!(n2_l0_tracks[0].start, Point::mm(14.0, 9.0));
    assert_eq!(n2_l0_tracks[0].end, p_dst);

    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "offgrid_vip",
            description: "symmetric allow_via_in_pad off-grid source & target SMD stubs",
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

    // Part B: Multiple converging segments meeting at an off-grid pad's snapped cell emit
    // only a single deduplicated entry stub per `(pad.id, layer)`.
    let mut b2 = Board::builder("converging_stubs", Rect::from_mm(0.0, 0.0, 20.0, 16.0)).layers(2);
    let sig = b2.add_net("SIG");
    let p_mid = Point::mm(10.10, 5.10);
    b2.add_smd_circle_pad("MID", p_mid, Nm::from_mm(0.8), LayerId(0), Some(sig));
    b2.add_smd_circle_pad(
        "LEFT",
        Point::mm(4.0, 5.0),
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
        .expect("converging off-grid pad net must route");
    let stub_count = out2
        .solution
        .tracks
        .iter()
        .filter(|t| {
            t.layer == LayerId(0)
                && ((t.start == Point::mm(10.0, 5.0) && t.end == p_mid)
                    || (t.end == Point::mm(10.0, 5.0) && t.start == p_mid))
        })
        .count();
    assert_eq!(
        stub_count, 1,
        "converging segments must emit exactly 1 deduplicated stub, got {stub_count}: {:?}",
        out2.solution.tracks
    );
    let outcome2 = run_scenario(
        &router,
        &Scenario {
            id: "converging_stubs",
            description: "converging segments emit a single deduplicated off-grid pad stub",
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
