use pcb_core::{
    Board, DesignRules, FilledPolygon, Layer, LayerId, LayerRole, LayerSet, Nm, PadShape,
    PlaneTrunk, Point, Polygon, Rect, RouteError, RouteSeed, Router, SeededRouter, Track, Via,
    ZoneOutline,
};
use pcb_router_grid::{GridConfig, GridRouter};

fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
    Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1))
}

#[test]
fn power_and_jumper_layers_disallow_tracks_by_default_while_permitting_vias_and_mixed() {
    // 4-layer board: F.Cu (Signal), In1.Cu (Power), In2.Cu (Jumper), B.Cu (Mixed).
    // Block F.Cu across the middle (x in [9, 11]) so the net MUST switch layers via Through-Vias
    // to cross on B.Cu (Mixed), never placing any track on In1.Cu (Power) or In2.Cu (Jumper).
    let mut b =
        Board::builder("layer_roles", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Jumper),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Mixed),
        ]);
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(17.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    b.add_keepout(
        "BLOCK_TOP",
        Rect::from_mm(9.0, 0.0, 11.0, 10.0),
        LayerSet::Single(LayerId(0)),
    );
    let board = b.build();

    let router = GridRouter::default();
    let out = router.route(&board).expect("must route via Mixed B.Cu");
    assert!(
        !out.solution.vias.is_empty(),
        "must place Through-Vias piercing Power/Jumper layers"
    );
    for v in &out.solution.vias {
        assert!(
            v.is_through(LayerId(0), LayerId(3)),
            "expected Through-Via, got {v:?}"
        );
    }
    assert!(
        out.solution.tracks.iter().any(|t| t.layer == LayerId(3)),
        "must route across Mixed layer B.Cu"
    );
    assert!(
        out.solution
            .tracks
            .iter()
            .all(|t| t.layer != LayerId(1) && t.layer != LayerId(2)),
        "tracks must never appear on Power or Jumper layers by default: {:?}",
        out.solution.tracks
    );
}

#[test]
fn power_layer_opt_in_fallback_allows_power_but_never_jumper() {
    // 3-layer board: F.Cu (Signal), In1.Cu (Power), B.Cu (Jumper).
    // Block F.Cu completely across the middle -> fails by default, succeeds with
    // `allow_power_layer_tracks = true` using In1.Cu (Power) and NEVER B.Cu (Jumper).
    let mut b = Board::builder("power_fallback", Rect::from_mm(0.0, 0.0, 20.0, 10.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Jumper),
        ]);
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(17.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    b.add_keepout(
        "BLOCK_TOP",
        Rect::from_mm(9.0, 0.0, 11.0, 10.0),
        LayerSet::Single(LayerId(0)),
    );
    let board = b.build();

    let router = GridRouter::default();
    assert!(
        matches!(router.route(&board), Err(RouteError::RoutingFailed(_))),
        "default route must fail when only Power and Jumper layers are open"
    );

    let seed = RouteSeed {
        allow_power_layer_tracks: true,
        ..Default::default()
    };
    let out = router
        .route_seeded(&board, &seed)
        .expect("opt-in Power-layer fallback must succeed");
    assert!(
        out.solution.tracks.iter().any(|t| t.layer == LayerId(1)),
        "expected fallback tracks on Power layer In1.Cu"
    );
    assert!(
        out.solution.tracks.iter().all(|t| t.layer != LayerId(2)),
        "Jumper layer must remain disallowed even when allow_power_layer_tracks=true"
    );
}

#[test]
fn seeded_locked_copper_skip_nets_and_existing_copper_preservation() {
    let mut b = Board::builder("seeded_locked", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(2);
    let n_skip = b.add_net("SKIP");
    let n_sig = b.add_net("SIG");

    b.add_smd_circle_pad(
        "SK1",
        Point::mm(3.0, 3.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n_skip),
    );
    b.add_smd_circle_pad(
        "SK2",
        Point::mm(17.0, 3.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n_skip),
    );
    b.add_smd_circle_pad(
        "S1",
        Point::mm(3.0, 8.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n_sig),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(17.0, 8.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n_sig),
    );
    let board = b.build();

    // Place a locked vertical wall on F.Cu belonging to n_skip right across SIG's direct path.
    let locked_track = Track {
        net: n_skip,
        layer: LayerId(0),
        start: Point::mm(10.0, 4.0),
        end: Point::mm(10.0, 11.0),
        width: Nm::from_um(250),
    };
    let locked_via = Via {
        net: n_skip,
        position: Point::mm(10.0, 4.0),
        diameter: Nm::from_um(600),
        drill: Nm::from_um(300),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let existing_track = Track {
        net: n_skip,
        layer: LayerId(1),
        start: Point::mm(10.0, 4.0),
        end: Point::mm(10.0, 6.0),
        width: Nm::from_um(250),
    };

    let seed = RouteSeed {
        locked_tracks: vec![locked_track.clone()],
        locked_vias: vec![locked_via.clone()],
        existing_tracks: vec![existing_track.clone()],
        skip_nets: vec![n_skip],
        allow_ripup: false,
        ..Default::default()
    };

    let router = GridRouter::default();
    let out = router.route_seeded(&board, &seed).expect("seeded route");

    // 1. Locked & non-ripup existing copper preserved verbatim.
    assert!(out.solution.tracks.contains(&locked_track));
    assert!(out.solution.tracks.contains(&existing_track));
    assert!(out.solution.vias.contains(&locked_via));

    // 2. Skipped net gets NO new tracks or vias beyond its seeded copper.
    let skip_tracks: Vec<&Track> = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == n_skip)
        .collect();
    assert_eq!(skip_tracks.len(), 2);

    // 3. SIG routes cleanly without colliding with locked_track on F.Cu.
    let sig_tracks: Vec<&Track> = out
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == n_sig)
        .collect();
    assert!(!sig_tracks.is_empty());
    let req_clr = board.rules.trace_width.0 as f64 + board.rules.clearance.0 as f64;
    for t in &sig_tracks {
        if t.layer == LayerId(0) {
            let d = pcb_core::distance::segment_to_segment_distance_nm(
                t.segment(),
                locked_track.segment(),
            );
            assert!(
                d + 1.0 >= req_clr,
                "SIG track {t:?} violated clearance ({d:.1} nm < {req_clr:.1} nm) against locked_track"
            );
        }
    }
}

#[test]
fn seeded_existing_copper_rips_up_when_allow_ripup_is_true() {
    // Single-layer board with a narrow corridor y in [4.5, 5.5] where an existing track for N1
    // sits at y=5.0 blocking N2 (which has pads at (3, 5) and (17, 5)).
    // Actually give two lanes (y=4.0 and y=6.0) on L0: N1 has pads at (10, 2) and (10, 8),
    // with an existing track going straight up x=10 across y=5; N2 has pads at (3, 5) and (17, 5)
    // and L1 is open on a 2-layer board -> wait: on a 1-layer board, if N1's existing track cuts
    // across the board horizontally at y=5 blocking N2 from (10, 2) to (10, 8) when N1's pads are
    // both on the bottom at (3, 2) and (17, 2)!
    // With allow_ripup=false, N2 cannot cross N1's barrier on a 1-layer board (fails!).
    // With allow_ripup=true, N1 is ripped up and rerouted along y=2 so N2 routes cleanly!
    let mut b = Board::builder("ripup_test", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(1);
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "A1",
        Point::mm(3.0, 2.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(17.0, 2.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "B1",
        Point::mm(10.0, 4.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n2),
    );
    b.add_smd_circle_pad(
        "B2",
        Point::mm(10.0, 10.0),
        Nm::from_mm(0.8),
        LayerId(0),
        Some(n2),
    );
    let board = b.build();

    // Detoured existing tracks for N1 that loop all the way across y=7.0 from x=0.5 to x=19.5,
    // walling off B2 (10, 10) from B1 (10, 4) on this 1-layer board!
    let barrier = vec![
        Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(3.0, 2.0),
            end: Point::mm(0.75, 2.0),
            width: Nm::from_um(250),
        },
        Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(0.75, 2.0),
            end: Point::mm(0.75, 7.0),
            width: Nm::from_um(250),
        },
        Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(0.75, 7.0),
            end: Point::mm(19.25, 7.0),
            width: Nm::from_um(250),
        },
        Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(19.25, 7.0),
            end: Point::mm(19.25, 2.0),
            width: Nm::from_um(250),
        },
        Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(19.25, 2.0),
            end: Point::mm(17.0, 2.0),
            width: Nm::from_um(250),
        },
    ];

    let router = GridRouter::default();

    // allow_ripup = false -> N1 barrier is fixed -> N2 cannot cross -> RoutingFailed!
    let seed_fixed = RouteSeed {
        existing_tracks: barrier.clone(),
        allow_ripup: false,
        ..Default::default()
    };
    assert!(
        matches!(
            router.route_seeded(&board, &seed_fixed),
            Err(RouteError::RoutingFailed(_))
        ),
        "with allow_ripup=false, fixed barrier must block N2 on 1-layer board"
    );

    // allow_ripup = true -> PathFinder rips up N1's barrier and routes both N1 and N2 cleanly!
    let seed_ripup = RouteSeed {
        existing_tracks: barrier,
        allow_ripup: true,
        ..Default::default()
    };
    let out = router
        .route_seeded(&board, &seed_ripup)
        .expect("with allow_ripup=true, N1 must rip up so N2 routes cleanly");
    assert!(out.solution.tracks.iter().any(|t| t.net == n1));
    assert!(out.solution.tracks.iter().any(|t| t.net == n2));
    // Verify N1 no longer has the y=7.0 wall.
    assert!(
        !out.solution
            .tracks
            .iter()
            .any(|t| t.net == n1 && t.start.y == Nm::from_mm(7.0) && t.end.y == Nm::from_mm(7.0)),
        "expected N1 barrier at y=7.0 to be ripped up"
    );
}

#[test]
fn plane_trunk_routes_only_out_of_zone_pad_via_legal_drop_via_avoiding_holes() {
    // 4-layer board: F.Cu (Signal), In1.Cu (Power, VCC split plane trunk), In2.Cu (Power), B.Cu (Signal).
    // Pad P_IN is a THT pad inside the VCC PlaneTrunk [2..10, 2..10].
    // Pad P_OUT is an SMD pad on F.Cu outside the trunk at (16.0, 6.0).
    // The trunk has a hole covering [8..10, 4..8], so the drop-via from P_OUT must NOT land in the hole!
    let mut b =
        Board::builder("plane_trunk", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
    let vcc = b.add_net("VCC");
    b.add_pad(
        "P_IN",
        Point::mm(4.0, 6.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        0,
        LayerSet::All,
        Some(vcc),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
    );
    b.add_smd_circle_pad(
        "P_OUT",
        Point::mm(16.0, 6.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(vcc),
    );
    let board = b.build();

    let hole = rect_poly(8.0, 4.0, 10.0, 8.0);
    let trunk_poly = FilledPolygon::new(rect_poly(2.0, 2.0, 10.0, 10.0), vec![hole.clone()]);
    let seed = RouteSeed {
        plane_trunks: vec![PlaneTrunk {
            net: vcc,
            layer: LayerId(1),
            polygons: vec![trunk_poly.clone()],
        }],
        ..Default::default()
    };

    let router = GridRouter::default();
    let out = router
        .route_seeded(&board, &seed)
        .expect("out-of-zone pad must drop into PlaneTrunk");

    // Zero tracks on Power layers!
    assert!(
        out.solution
            .tracks
            .iter()
            .all(|t| t.layer != LayerId(1) && t.layer != LayerId(2)),
        "must not emit tracks on Power layers: {:?}",
        out.solution.tracks
    );
    // Must place a Through-Via inside trunk_poly (outside hole) and NOT route all the way to P_IN (x=4)!
    assert!(
        !out.solution.vias.is_empty(),
        "expected drop-via into PlaneTrunk"
    );
    let drop_via = &out.solution.vias[0];
    assert!(drop_via.is_through(LayerId(0), LayerId(3)));
    assert!(
        trunk_poly.outer.contains_point(drop_via.position)
            && !hole.contains_point(drop_via.position),
        "drop-via at {:?} must lie inside PlaneTrunk and outside interior hole",
        drop_via.position
    );
    // And verify it dropped near the eastern edge of the trunk (x >= 7.0) rather than routing all the way to P_IN at x=4.0!
    assert!(
        drop_via.position.x >= Nm::from_mm(7.0),
        "expected drop-via near eastern edge of trunk, got {:?}",
        drop_via.position
    );

    // Also verify: if P_OUT is ALREADY connected via a locked fanout via inside the trunk, 0 new copper is emitted!
    let mut b2 =
        Board::builder("all_in_trunk", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ]);
    let gnd = b2.add_net("GND");
    b2.add_smd_circle_pad(
        "G1",
        Point::mm(4.0, 6.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b2.add_smd_circle_pad(
        "G2",
        Point::mm(14.0, 6.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    let board2 = b2.build();
    let fanout_v1 = Via {
        net: gnd,
        position: Point::mm(4.0, 6.0),
        diameter: Nm::from_um(600),
        drill: Nm::from_um(300),
        start_layer: LayerId(0),
        end_layer: LayerId(2),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let fanout_v2 = Via {
        net: gnd,
        position: Point::mm(14.0, 6.0),
        diameter: Nm::from_um(600),
        drill: Nm::from_um(300),
        start_layer: LayerId(0),
        end_layer: LayerId(2),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let seed2 = RouteSeed {
        locked_vias: vec![fanout_v1, fanout_v2],
        plane_trunks: vec![PlaneTrunk {
            net: gnd,
            layer: LayerId(1),
            polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 19.0, 11.0))],
        }],
        ..Default::default()
    };
    let out2 = router.route_seeded(&board2, &seed2).expect("all-in-trunk");
    assert!(
        out2.solution.tracks.is_empty(),
        "all pads already connected to PlaneTrunk must emit 0 new tracks"
    );
    assert_eq!(
        out2.solution.vias.len(),
        2,
        "only the 2 locked fanout vias should be present"
    );
}

#[test]
fn pour_cross_cost_steers_long_foreign_signal_away_from_penalized_pour_layer() {
    // Part A (Case 2 partial-layer pour on B.Cu only):
    // Vertical THT run on SIG at (10.0, 2.0) -> (10.0, 18.0).
    // Without pour_cross_cost: default alternating layer_bias_cost (15) prefers B.Cu (odd/vertical).
    // With default pour_cross_cost (40 > 15): foreign net SIG stays on F.Cu to preserve B.Cu GND pour.
    let mut b_c2 = Board::builder("pour_steer_c2", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd2 = b_c2.add_net("GND");
    let sig2 = b_c2.add_net("SIG");
    for (name, pt) in [("S1", Point::mm(10.0, 2.0)), ("S2", Point::mm(10.0, 18.0))] {
        b_c2.add_pad(
            name,
            pt,
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::All,
            Some(sig2),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );
    }
    b_c2.add_zone_outline(ZoneOutline::new(
        gnd2,
        LayerId(1),
        rect_poly(0.0, 0.0, 20.0, 20.0),
        Nm::from_um(500),
    ));
    let board_c2 = b_c2.build();

    let out_c2_off = GridRouter::new(GridConfig {
        pour_cross_cost: 0,
        ..Default::default()
    })
    .route(&board_c2)
    .expect("route Case-2 with pour_cross=0");
    assert!(
        out_c2_off
            .solution
            .tracks
            .iter()
            .all(|t| t.layer == LayerId(1)),
        "Case-2 with pour_cross_cost=0: vertical THT run should prefer B.Cu (odd layer)"
    );
    let out_c2_on = GridRouter::default()
        .route(&board_c2)
        .expect("route Case-2 with default pour_cross=40");
    assert!(
        out_c2_on
            .solution
            .tracks
            .iter()
            .all(|t| t.layer == LayerId(0)),
        "Case-2 with pour_cross_cost=40: vertical foreign run must prefer unpenalized F.Cu: {:?}",
        out_c2_on.solution.tracks
    );

    // Part B (Case 3 dual-sided pour on square 20x20 board, equal SMDs -> B.Cu penalized &
    // aligned horizontally by ADR-0011 Case-3 long-axis rule):
    // Horizontal THT run on SIG at (2.0, 10.0) -> (18.0, 10.0).
    // With case3_pour_cross_cost=0: horizontal run prefers B.Cu (0% bias vs F.Cu +15%).
    // With default case3_pour_cross_cost (19 > 15): foreign net SIG stays on F.Cu (15% < 19%).
    let mut b_c3 = Board::builder("pour_steer_c3", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd3 = b_c3.add_net("GND");
    let sig3 = b_c3.add_net("SIG");
    for (name, pt) in [("S1", Point::mm(2.0, 10.0)), ("S2", Point::mm(18.0, 10.0))] {
        b_c3.add_pad(
            name,
            pt,
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::All,
            Some(sig3),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );
    }
    b_c3.add_zone_outline(ZoneOutline::new(
        gnd3,
        LayerId(0),
        rect_poly(0.0, 0.0, 20.0, 20.0),
        Nm::from_um(500),
    ));
    b_c3.add_zone_outline(ZoneOutline::new(
        gnd3,
        LayerId(1),
        rect_poly(0.0, 0.0, 20.0, 20.0),
        Nm::from_um(500),
    ));
    let board_c3 = b_c3.build();

    let out_c3_off = GridRouter::new(GridConfig {
        case3_pour_cross_cost: 0,
        ..Default::default()
    })
    .route(&board_c3)
    .expect("route Case-3 with case3_pour_cross=0");
    assert!(
        out_c3_off
            .solution
            .tracks
            .iter()
            .all(|t| t.layer == LayerId(1)),
        "Case-3 with case3_pour_cross_cost=0: horizontal THT run should prefer B.Cu"
    );
    let out_c3_on = GridRouter::default()
        .route(&board_c3)
        .expect("route Case-3 with default case3_pour_cross=19");
    assert!(
        out_c3_on
            .solution
            .tracks
            .iter()
            .all(|t| t.layer == LayerId(0)),
        "Case-3 with default case3_pour_cross_cost=19: horizontal foreign run must prefer unpenalized F.Cu: {:?}",
        out_c3_on.solution.tracks
    );
}

#[test]
fn antipad_web_cost_steers_foreign_through_via_away_from_inner_plane_antipad_pinch() {
    // 4-layer board: F.Cu (Signal), In1.Cu (Power, GND plane), In2.Cu (Power), B.Cu (Signal).
    // SIG has P1 on F.Cu at (4.0, 5.0) and P2 on B.Cu at (16.0, 5.0), so it MUST place 1 Through-Via.
    // A keepout forces the via to be placed somewhere along y=5.0, x in [9.0, 11.5]:
    // Specifically, block F.Cu for x > 11.5 and B.Cu for x < 9.0, and narrow y to [4.5, 5.5]
    // EXCEPT let's put a foreign THT pad at (9.5, 7.0) (distance 2.0mm to (9.5, 5.0)):
    // With zone clearance=0.5mm, min_thickness=0.25mm, via_d=0.6mm (r=0.3mm), THT d=1.2mm (r=0.6mm):
    //   r_antipad_tht = 0.6 + 0.5 = 1.1mm
    //   r_antipad_via = 0.3 + 0.5 = 0.8mm
    //   threshold = 1.1 + 0.8 + 0.25 = 2.15mm!
    // At (9.5, 5.0): dist to (9.5, 7.0) = 2.0mm < 2.15mm -> PENALIZED (+150)!
    // At (10.5, 5.0): dist to (9.5, 7.0) = sqrt(5) = 2.236mm >= 2.15mm -> UNPENALIZED (0)!
    // Without antipad_web_cost: horizontal run on F.Cu (even, bias=0) vs B.Cu (odd, bias=15) means
    // F.Cu is cheaper, so wait: let's put P1 at (4, 5) on F.Cu and P2 at (16, 5) on B.Cu.
    // Because F.Cu has layer_bias=0 for horizontal and B.Cu (layer index 3, odd) has layer_bias=15,
    // A* prefers staying on F.Cu as long as possible and dropping the via near x=11.5!
    // So put the foreign THT pad at (11.5, 7.0) (pinching x=11.5, y=5.0 at d=2.0mm < 2.15mm),
    // while x=10.0, y=5.0 has dist = sqrt(1.5^2 + 2.0^2) = 2.5mm > 2.15mm (cost diff: 6 steps * 15 = 90 < 150)!
    let mut b = Board::builder("antipad_steer", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ])
        .rules(DesignRules::default());
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let other = b.add_net("OTHER");

    b.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(16.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(3),
        Some(sig),
    );
    // Foreign THT pad punching an Anti-Pad in GND plane near (11.5, 7.0).
    b.add_pad(
        "THT_OTHER",
        Point::mm(11.5, 7.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        0,
        LayerSet::All,
        Some(other),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
    );
    // Restrict via column to x in [9.0, 11.5] by blocking F.Cu right of 12.0 and B.Cu left of 8.5.
    b.add_keepout(
        "KO_F_R",
        Rect::from_mm(12.0, 0.0, 20.0, 12.0),
        LayerSet::Single(LayerId(0)),
    );
    b.add_keepout(
        "KO_B_L",
        Rect::from_mm(0.0, 0.0, 8.5, 12.0),
        LayerSet::Single(LayerId(3)),
    );
    b.add_zone_outline(ZoneOutline::new(
        gnd,
        LayerId(1),
        rect_poly(0.0, 0.0, 20.0, 12.0),
        Nm::from_um(500),
    ));
    let board = b.build();

    let tht_pos = Point::mm(11.5, 7.0);
    let web_thresh_nm = 2_150_000.0; // 1.1 + 0.8 + 0.25 = 2.15mm

    // With antipad_web_cost = 0: via drops right near x=11.5 (inside web pinch radius < 2.15mm).
    let router_off = GridRouter::new(GridConfig {
        antipad_web_cost: 0,
        ..Default::default()
    });
    let out_off = router_off.route(&board).expect("route with antipad=0");
    assert_eq!(out_off.solution.vias.len(), 1);
    let d_off = out_off.solution.vias[0].position.distance_nm(tht_pos);
    assert!(
        d_off < web_thresh_nm,
        "with antipad_web_cost=0, expected via inside pinch radius (< 2.15mm), got {:.3}mm",
        d_off / 1e6
    );

    // With default antipad_web_cost = 150: via shifts left outside the 2.15mm Anti-Pad web pinch!
    let router_on = GridRouter::default();
    let out_on = router_on.route(&board).expect("route with antipad=150");
    assert_eq!(out_on.solution.vias.len(), 1);
    let d_on = out_on.solution.vias[0].position.distance_nm(tht_pos);
    assert!(
        d_on >= web_thresh_nm,
        "with antipad_web_cost=150, expected via to avoid Anti-Pad web pinch (>= 2.15mm), got {:.3}mm at {:?}",
        d_on / 1e6,
        out_on.solution.vias[0].position
    );
}

#[test]
fn route_seeded_observed_rejects_invalid_seed_layers_and_clears_fixed_ortho_sagitta() {
    let mut b = Board::builder("seed_validate", Rect::from_mm(0.0, 0.0, 14.0, 10.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.25),
            clearance: Nm::from_mm(0.20),
            via_diameter: Nm::from_mm(0.60),
            via_drill: Nm::from_mm(0.30),
            edge_clearance: Nm::from_mm(0.30),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    let n_fix = b.add_net("FIX");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(12.0, 5.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(n1),
    );
    let board = b.build();

    let bad_layer = LayerId(99);
    let router = GridRouter::new(GridConfig {
        pitch: Nm::from_mm(0.50),
        ..Default::default()
    });

    // 1. seed.validate_layers rejects invalid LayerId in every RouteSeed vector before routing.
    let bad_seeds = [
        RouteSeed {
            locked_tracks: vec![Track {
                start: Point::mm(4.0, 2.0),
                end: Point::mm(5.0, 2.0),
                width: Nm::from_mm(0.25),
                layer: bad_layer,
                net: n_fix,
            }],
            ..Default::default()
        },
        RouteSeed {
            locked_vias: vec![Via::standard(
                n_fix,
                Point::mm(4.0, 2.0),
                Nm::from_mm(0.60),
                Nm::from_mm(0.30),
                LayerId(0),
                bad_layer,
            )],
            ..Default::default()
        },
        RouteSeed {
            existing_tracks: vec![Track {
                start: Point::mm(4.0, 2.0),
                end: Point::mm(5.0, 2.0),
                width: Nm::from_mm(0.25),
                layer: bad_layer,
                net: n1,
            }],
            allow_ripup: true,
            ..Default::default()
        },
        RouteSeed {
            existing_vias: vec![Via::standard(
                n1,
                Point::mm(4.0, 2.0),
                Nm::from_mm(0.60),
                Nm::from_mm(0.30),
                bad_layer,
                LayerId(1),
            )],
            allow_ripup: true,
            ..Default::default()
        },
        RouteSeed {
            plane_trunks: vec![PlaneTrunk {
                net: n1,
                layer: bad_layer,
                polygons: vec![pcb_core::FilledPolygon::solid(rect_poly(
                    2.0, 2.0, 4.0, 4.0,
                ))],
            }],
            ..Default::default()
        },
    ];
    for (i, seed) in bad_seeds.iter().enumerate() {
        let err = router
            .route_seeded_observed(&board, seed, None)
            .expect_err(&format!("bad_seeds[{i}] must be rejected"));
        assert!(
            matches!(err, pcb_core::RouteError::InvalidBoard(_)),
            "expected InvalidBoard for bad_seeds[{i}], got {err:?}"
        );
    }

    // 2. Fixed-copper orthogonal chord-sagitta: locked foreign track & locked foreign via whose
    //    clearance halos dip inside the midpoints of East edges along y = 5.0 mm while all
    //    grid vertices on y = 5.0 mm are clear!
    //    - Locked track (w=0.25mm, hw=0.125mm): req = 0.125 + 0.125 + 0.20 = 0.45mm.
    //      Endpoint at (5.25, 4.58) -> dist to midpoint (5.25, 5.0) = 0.42mm < 0.45mm (30 um sagitta!),
    //      dist to vertices (5.0, 5.0) & (5.5, 5.0) = sqrt(0.25^2 + 0.42^2) = 0.4888mm >= 0.45mm!
    //    - Locked via (d=0.60mm, hv=0.30mm): req = 0.30 + 0.125 + 0.20 = 0.625mm.
    //      Center at (8.25, 4.40) -> dist to midpoint (8.25, 5.0) = 0.60mm < 0.625mm (25 um sagitta!),
    //      dist to vertices (8.0, 5.0) & (8.5, 5.0) = sqrt(0.25^2 + 0.60^2) = 0.6500mm >= 0.625mm!
    let sagitta_seed = RouteSeed {
        locked_tracks: vec![Track {
            start: Point::mm(5.25, 3.50),
            end: Point::mm(5.25, 4.58),
            width: Nm::from_mm(0.25),
            layer: LayerId(0),
            net: n_fix,
        }],
        locked_vias: vec![Via::standard(
            n_fix,
            Point::mm(8.25, 4.40),
            Nm::from_mm(0.60),
            Nm::from_mm(0.30),
            LayerId(0),
            LayerId(1),
        )],
        ..Default::default()
    };
    let out = router
        .route_seeded(&board, &sagitta_seed)
        .expect("seeded route must clear fixed-copper sagitta");
    let n1_tracks: Vec<&Track> = out.solution.tracks.iter().filter(|t| t.net == n1).collect();
    assert!(!n1_tracks.is_empty(), "N1 must emit routed tracks");
    let locked_seg = sagitta_seed.locked_tracks[0].segment();
    let locked_via_pos = sagitta_seed.locked_vias[0].position;
    for tr in &n1_tracks {
        if tr.layer == LayerId(0) {
            let d_tr = pcb_core::distance::segment_to_segment_distance_nm(tr.segment(), locked_seg);
            assert!(
                d_tr >= 450_000.0 - 1e-6,
                "N1 track {tr:?} violates locked track orthogonal sagitta clearance: d={d_tr}"
            );
        }
        let d_via = pcb_core::distance::point_to_segment_distance_nm(locked_via_pos, tr.segment());
        assert!(
            d_via >= 625_000.0 - 1e-6,
            "N1 track {tr:?} violates locked via orthogonal sagitta clearance: d={d_via}"
        );
    }
}
