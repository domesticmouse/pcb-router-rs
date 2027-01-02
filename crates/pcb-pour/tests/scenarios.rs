//! End-to-end pour-filling integration tests verified against `pcb-drc::check_drc`,
//! including the `#121` `single_layer_pour_thermals` TDD scenario.

use pcb_core::{
    Board, IslandRemoval, Keepout, KeepoutRestrictions, Layer, LayerId, LayerRole, LayerSet, Nm,
    Pad, PadConnection, PadId, PadShape, Point, Polygon, Rect, RoutingSolution, Track, Via,
    ZoneOutline,
};
use pcb_drc::check_drc;
use pcb_pour::fill_zones;

fn rect_poly_mm(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
    Polygon::new(vec![
        Point::mm(x0, y0),
        Point::mm(x1, y0),
        Point::mm(x1, y1),
        Point::mm(x0, y1),
    ])
}

/// Issue #121 / #125 scenario:
/// 2-layer board with `B.Cu` `GND` pour (`Thermal` default + 1 THT pad with `Solid` override,
/// 1 copper-pour **Keepout**, 1 **NPTH** drill **Anti-Pad**).
///
/// Assertions: `zone_count >= 1`, `dead_copper_islands == 0`,
/// `poured_net_wirelength_mm == 0.0`, `0` errors, `0` warnings.
#[test]
fn single_layer_pour_thermals() {
    let mut b = Board::builder(
        "single_layer_pour_thermals",
        Rect::from_mm(0.0, 0.0, 40.0, 30.0),
    );
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");

    // Thermal-connected GND THT pad (inherits zone default `Thermal`).
    b.add_tht_pad(
        "J1.1",
        Point::mm(8.0, 15.0),
        Nm::from_mm(1.8),
        Nm::from_mm(0.9),
        Some(gnd),
    );
    // Thermal-connected GND SMD pad on B.Cu (inherits zone default `Thermal`).
    b.add_smd_rect_pad(
        "C1.2",
        Point::mm(20.0, 8.0),
        Nm::from_mm(1.6),
        Nm::from_mm(1.2),
        LayerId::BOTTOM,
        Some(gnd),
    );
    // THT GND pad with explicit `PadConnection::Solid` override.
    let solid_pad_id = b.add_tht_pad(
        "J2.1",
        Point::mm(32.0, 15.0),
        Nm::from_mm(1.8),
        Nm::from_mm(0.9),
        Some(gnd),
    );

    // Foreign signal pads on F.Cu + B.Cu (with a B.Cu signal trace crossing the pour).
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(10.0, 24.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "U2.1",
        Point::mm(30.0, 24.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(sig),
    );

    // NPTH mechanical mounting hole inside the B.Cu pour -> must get an Anti-Pad!
    b.add_tht_pad(
        "H1",
        Point::mm(20.0, 18.0),
        Nm::from_mm(3.0),
        Nm::from_mm(3.0),
        None,
    );

    let mut board = b.build();
    // Copper-pour Keepout on B.Cu.
    board.keepouts.push(Keepout {
        name: "KO_ANTENNA".to_string(),
        rect: Rect::from_mm(24.0, 4.0, 29.0, 10.0),
        polygon: None,
        layers: LayerSet::Single(LayerId::BOTTOM),
        restrictions: KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });
    // Apply per-pad Solid override on J2.1.
    board
        .pads
        .iter_mut()
        .find(|p| p.id == solid_pad_id)
        .unwrap()
        .zone_connect = Some(PadConnection::Solid);

    // Declare B.Cu GND Zone Outline covering the full board (Thermal default).
    let mut zone_outline = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly_mm(0.0, 0.0, 40.0, 30.0),
        Nm::from_um(400),
    );
    zone_outline.pad_connection = PadConnection::Thermal;
    zone_outline.min_thickness = Nm::from_um(250);
    zone_outline.thermal_gap = Nm::from_um(400);
    zone_outline.thermal_bridge_width = Nm::from_um(400);
    zone_outline.island_removal = IslandRemoval::Always;
    board.zones.push(zone_outline);

    board.validate().expect("board must be valid");

    // Route the foreign SIG net on B.Cu; GND has zero routed tracks!
    let tracks = vec![Track {
        net: sig,
        layer: LayerId::BOTTOM,
        start: Point::mm(10.0, 24.0),
        end: Point::mm(30.0, 24.0),
        width: Nm::from_um(250),
    }];

    let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones must succeed");
    assert!(
        pour.dead_copper.is_empty(),
        "expected no dead copper islands"
    );
    assert!(!pour.zones.is_empty(), "expected at least one filled zone");

    // Verify thermal relief air-gap exists around circular thermal pad J1.1 (0° axis in gap is void,
    // 45° diagonal has spoke per ADR 0021) while solid pad J2.1 has solid copper everywhere!
    let main_poly = &pour.zones[0].polygons[0];
    let gap_mid_mm = 0.9 + 0.2; // pad radius 0.9mm + halfway into 0.4mm thermal gap
    let d = gap_mid_mm / std::f64::consts::SQRT_2;
    assert!(
        !main_poly.contains_point(Point::mm(8.0 + gap_mid_mm, 15.0)),
        "circular thermal pad J1.1 must have an air-gap void on its +X axis"
    );
    assert!(
        main_poly.contains_point(Point::mm(8.0 + d, 15.0 + d)),
        "circular thermal pad J1.1 must have a 45° thermal relief spoke"
    );
    assert!(
        main_poly.contains_point(Point::mm(32.0 + gap_mid_mm, 15.0)),
        "solid-override pad J2.1 must be solidly flooded on its +X axis"
    );
    // Verify NPTH center and Keepout interior are void of copper.
    assert!(!main_poly.contains_point(Point::mm(20.0, 18.0)));
    assert!(!main_poly.contains_point(Point::mm(26.5, 7.0)));

    let solution = RoutingSolution {
        tracks,
        vias: vec![],
        zones: pour.zones,
    };

    let report = check_drc(&board, &solution);
    assert_eq!(
        report.error_count(),
        0,
        "expected 0 DRC errors, got: {:?}",
        report.violations
    );
    assert_eq!(
        report.warning_count(),
        0,
        "expected 0 DRC warnings, got: {:?}",
        report.violations
    );
    assert!(report.metrics.zone_count >= 1);
    assert_eq!(report.metrics.dead_copper_islands, 0);
    assert_eq!(report.metrics.poured_net_wirelength_mm, 0.0);
    assert_eq!(report.metrics.routed_nets, report.metrics.total_nets);
}

#[test]
fn unflashed_tht_antipad_and_same_net_via_solid_connection() {
    // 4-layer board: In1.Cu is a GND power plane.
    let mut b = Board::builder("four_layer_tht_via", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");

    // F.Cu SMD GND pad connected down to In1.Cu via a same-net Through-Via.
    b.add_smd_circle_pad(
        "P_TOP",
        Point::mm(6.0, 10.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(gnd),
    );
    // Second GND pad: unflashed THT pad (flashed only on F.Cu and B.Cu, NOT In1.Cu).
    let mut board = b.build();
    board.layers = vec![
        Layer::new(LayerId(0), "F.Cu"),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
        Layer::new(LayerId(3), "B.Cu"),
    ];
    let next_pad_id = PadId(board.pads.len() as u32);
    board.pads.push(Pad {
        id: next_pad_id,
        name: "THT_GND_UNFLASHED".to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(22.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.6),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        net: Some(gnd),
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    // Foreign unflashed THT pad (flashed only on F.Cu and B.Cu, NOT In1.Cu) -> Anti-Pad on In1.Cu!
    let next_pad_id2 = PadId(board.pads.len() as u32);
    board.pads.push(Pad {
        id: next_pad_id2,
        name: "THT_SIG_UNFLASHED".to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(14.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.6),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        net: Some(sig),
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    board.zones.push(ZoneOutline::new(
        gnd,
        LayerId(1),
        rect_poly_mm(0.0, 0.0, 30.0, 20.0),
        Nm::from_um(300),
    ));

    // Fanout stub + Through-Via from P_TOP (6, 10) -> (8, 10).
    let tracks = vec![Track {
        net: gnd,
        layer: LayerId(0),
        start: Point::mm(6.0, 10.0),
        end: Point::mm(8.0, 10.0),
        width: Nm::from_um(250),
    }];
    let vias = vec![
        Via {
            net: gnd,
            position: Point::mm(8.0, 10.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        // Foreign Through-Via at (14, 15) -> must get an Anti-Pad on In1.Cu!
        Via {
            net: sig,
            position: Point::mm(14.0, 15.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];

    let pour = fill_zones(&board, &tracks, &vias).expect("fill_zones must succeed");
    assert_eq!(pour.zones.len(), 1);
    let plane = &pour.zones[0].polygons[0];
    // Same-net via and unflashed same-net THT barrel are solidly flooded.
    assert!(plane.contains_point(Point::mm(8.0, 10.0)));
    assert!(plane.contains_point(Point::mm(22.0, 10.0)));
    // Foreign unflashed THT drill barrel and foreign via are cut out (Anti-Pads).
    assert!(!plane.contains_point(Point::mm(14.0, 10.0)));
    assert!(!plane.contains_point(Point::mm(14.0, 15.0)));

    let solution = RoutingSolution {
        tracks,
        vias,
        zones: pour.zones,
    };
    let report = check_drc(&board, &solution);
    assert_eq!(
        report.error_count(),
        0,
        "violations: {:?}",
        report.violations
    );
    assert_eq!(
        report.warning_count(),
        1,
        "expected only ViaDangling warning for standalone foreign anti-pad test via#1: {:?}",
        report.violations
    );
    assert!(matches!(
        report.violations[0].kind,
        pcb_drc::ViolationKind::ViaDangling {
            connected_layers: 0,
            ..
        }
    ));
    assert_eq!(report.metrics.routed_nets, report.metrics.total_nets);
}

#[test]
fn priority_precedence_and_equal_priority_clearance_merging() {
    let mut b = Board::builder("priority_and_merge", Rect::from_mm(0.0, 0.0, 40.0, 20.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let sig = b.add_net("SIG");

    b.add_tht_pad(
        "G1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(36.0, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "V1",
        Point::mm(20.0, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "S1",
        Point::mm(30.0, 4.0),
        Nm::from_mm(0.8),
        LayerId::BOTTOM,
        Some(sig),
    );
    let mut board = b.build();

    // 1. Two overlapping equal-priority same-net (GND) zones with MATCHING clearance (0.5mm) -> should merge.
    let z_gnd_left = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly_mm(0.0, 0.0, 18.0, 20.0),
        Nm::from_um(500),
    );
    let z_gnd_mid = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly_mm(12.0, 0.0, 28.0, 20.0),
        Nm::from_um(500),
    );
    // 2. Equal-priority same-net (GND) zone with TIGHTER clearance (0.2mm) -> must NOT merge with 0.5mm group!
    let z_gnd_tight = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly_mm(27.0, 0.0, 40.0, 20.0),
        Nm::from_um(200),
    );
    // 3. Higher-priority foreign zone (VCC, priority 1) knocking out the middle of GND.
    let mut z_vcc = ZoneOutline::new(
        vcc,
        LayerId::BOTTOM,
        rect_poly_mm(16.0, 6.0, 24.0, 14.0),
        Nm::from_um(400),
    );
    z_vcc.priority = 1;

    board.zones = vec![z_gnd_left, z_gnd_mid, z_gnd_tight, z_vcc];

    let pour = fill_zones(&board, &[], &[]).expect("fill_zones must succeed");
    // Expect 3 FilledZones: VCC (priority 1), merged GND (0.5mm), separate GND (0.2mm).
    assert_eq!(
        pour.zones.len(),
        3,
        "expected 3 zones (VCC + merged GND 0.5mm + separate GND 0.2mm)"
    );
    assert_eq!(pour.zones[0].net, vcc);
    assert_eq!(pour.zones[0].clearance, Some(Nm::from_um(400)));
    assert_eq!(pour.zones[1].net, gnd);
    assert_eq!(pour.zones[1].clearance, Some(Nm::from_um(500)));
    assert_eq!(pour.zones[2].net, gnd);
    assert_eq!(pour.zones[2].clearance, Some(Nm::from_um(200)));

    let solution = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: pour.zones,
    };
    let report = check_drc(&board, &solution);
    assert_eq!(
        report.error_count(),
        0,
        "violations: {:?}",
        report.violations
    );
    assert_eq!(
        report.warning_count(),
        0,
        "warnings: {:?}",
        report.violations
    );
    assert_eq!(report.metrics.routed_nets, report.metrics.total_nets);
}

#[test]
fn thermal_spoke_floor_and_opening_before_spokes_and_pad_connection_overrides() {
    let mut b = Board::builder("spoke_floor", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let p_thermal = b.add_smd_rect_pad(
        "P_TH",
        Point::mm(8.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(1.2),
        LayerId::BOTTOM,
        Some(gnd),
    );
    let p_none = b.add_smd_circle_pad(
        "P_NONE",
        Point::mm(22.0, 10.0),
        Nm::from_mm(1.2),
        LayerId::BOTTOM,
        Some(gnd),
    );
    let mut board = b.build();
    // P_NONE opts out of pour connection via PadConnection::None.
    board
        .pads
        .iter_mut()
        .find(|p| p.id == p_none)
        .unwrap()
        .zone_connect = Some(PadConnection::None);
    // Rotate P_TH by 45 degrees to verify pad-axis spoke rotation.
    board
        .pads
        .iter_mut()
        .find(|p| p.id == p_thermal)
        .unwrap()
        .rotation_mdeg = 45_000;

    // Set thermal_bridge_width (0.15mm) < min_thickness (0.30mm) -> spokes must be floored to 0.30mm
    // AND survive because morphological opening runs BEFORE spoke union!
    let mut z = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly_mm(0.0, 0.0, 30.0, 20.0),
        Nm::from_um(300),
    );
    z.pad_connection = PadConnection::Thermal;
    z.min_thickness = Nm::from_um(300);
    z.thermal_gap = Nm::from_um(350);
    z.thermal_bridge_width = Nm::from_um(150);
    board.zones.push(z);

    let pour = fill_zones(&board, &[], &[]).expect("fill_zones must succeed");
    assert_eq!(pour.zones.len(), 1);
    let poly = &pour.zones[0].polygons[0];

    // P_TH center must be connected by spokes (copper present at center and along 45° pad axis).
    assert!(poly.contains_point(Point::mm(8.0, 10.0)));
    let axis_step = (0.8 + 0.175) / std::f64::consts::SQRT_2;
    assert!(
        poly.contains_point(Point::mm(8.0 + axis_step, 10.0 + axis_step)),
        "rotated 45° pad-axis spoke must bridge the thermal gap"
    );
    // P_NONE must be cleared (no copper at pad center).
    assert!(!poly.contains_point(Point::mm(22.0, 10.0)));
}

#[test]
fn dead_copper_island_extraction_and_pruning_policies() {
    // Board with a B.Cu GND pour split cleanly into two disconnected halves by a full-height keepout.
    // Left half has a GND pad; right half has NO pads (Dead Copper island, ~120 mm^2).
    let build_board = |policy: IslandRemoval| {
        let mut b = Board::builder("dead_copper_test", Rect::from_mm(0.0, 0.0, 30.0, 15.0));
        let gnd = b.add_net("GND");
        b.add_tht_pad(
            "G1",
            Point::mm(6.0, 7.5),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(gnd),
        );
        b.add_keepout(
            "SPLIT",
            Rect::from_mm(14.0, 0.0, 16.0, 15.0),
            LayerSet::Single(LayerId::BOTTOM),
        );
        let mut board = b.build();
        let mut z = ZoneOutline::new(
            gnd,
            LayerId::BOTTOM,
            rect_poly_mm(0.0, 0.0, 30.0, 15.0),
            Nm::from_um(300),
        );
        z.island_removal = policy;
        board.zones.push(z);
        board
    };

    // 1. IslandRemoval::Always -> pruned from zones, exposed in dead_copper with pruned = true.
    let board_always = build_board(IslandRemoval::Always);
    let res_always = fill_zones(&board_always, &[], &[]).unwrap();
    assert_eq!(res_always.zones.len(), 1);
    assert_eq!(res_always.zones[0].polygons.len(), 1);
    assert_eq!(res_always.dead_copper.len(), 1);
    assert!(res_always.dead_copper[0].pruned);
    assert!(res_always.dead_copper[0].area_nm2 > 100_000_000_000_000); // > 100 mm^2
    let drc_always = check_drc(
        &board_always,
        &RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: res_always.zones,
        },
    );
    assert_eq!(drc_always.error_count(), 0);
    assert_eq!(drc_always.warning_count(), 0);
    assert_eq!(drc_always.metrics.dead_copper_islands, 0);

    // 2. IslandRemoval::Never -> retained in zones, exposed in dead_copper with pruned = false.
    let board_never = build_board(IslandRemoval::Never);
    let res_never = fill_zones(&board_never, &[], &[]).unwrap();
    assert_eq!(res_never.zones.len(), 1);
    assert_eq!(res_never.zones[0].polygons.len(), 2);
    assert_eq!(res_never.dead_copper.len(), 1);
    assert!(!res_never.dead_copper[0].pruned);
    let drc_never = check_drc(
        &board_never,
        &RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: res_never.zones,
        },
    );
    assert_eq!(drc_never.error_count(), 0);
    assert_eq!(drc_never.warning_count(), 1);
    assert_eq!(drc_never.metrics.dead_copper_islands, 1);

    // 3. IslandRemoval::MinArea -> pruned when area < threshold, retained when area >= threshold.
    let huge_threshold = 500_000_000_000_000; // 500 mm^2
    let board_min_prune = build_board(IslandRemoval::MinArea(huge_threshold));
    let res_min_prune = fill_zones(&board_min_prune, &[], &[]).unwrap();
    assert_eq!(res_min_prune.zones[0].polygons.len(), 1);
    assert_eq!(res_min_prune.dead_copper.len(), 1);
    assert!(res_min_prune.dead_copper[0].pruned);

    let small_threshold = 10_000_000_000_000; // 10 mm^2
    let board_min_keep = build_board(IslandRemoval::MinArea(small_threshold));
    let res_min_keep = fill_zones(&board_min_keep, &[], &[]).unwrap();
    assert_eq!(res_min_keep.zones[0].polygons.len(), 2);
    assert_eq!(res_min_keep.dead_copper.len(), 1);
    assert!(!res_min_keep.dead_copper[0].pruned);
}

#[test]
fn thru_hole_only_and_invalid_zone_errors() {
    let mut b = Board::builder("tht_only", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "THT1",
        Point::mm(8.0, 10.0),
        Nm::from_mm(1.8),
        Nm::from_mm(0.9),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "SMD1",
        Point::mm(22.0, 10.0),
        Nm::from_mm(1.4),
        LayerId::BOTTOM,
        Some(gnd),
    );
    let mut board = b.build();
    let mut z = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly_mm(0.0, 0.0, 30.0, 20.0),
        Nm::from_um(300),
    );
    z.pad_connection = PadConnection::ThruHoleOnly;
    z.thermal_gap = Nm::from_um(400);
    board.zones.push(z);

    let pour = fill_zones(&board, &[], &[]).expect("fill_zones must succeed");
    let poly = &pour.zones[0].polygons[0];
    // Circular THT1 gets 45° thermal relief (+X axis in gap is void, 45° diagonal has spoke).
    let gap_mid_tht = 0.9 + 0.2;
    let d_tht = gap_mid_tht / std::f64::consts::SQRT_2;
    assert!(!poly.contains_point(Point::mm(8.0 + gap_mid_tht, 10.0)));
    assert!(poly.contains_point(Point::mm(8.0 + d_tht, 10.0 + d_tht)));
    // SMD1 gets solid flood (+X outside pad is solid copper).
    let gap_mid_smd = 0.7 + 0.2;
    assert!(poly.contains_point(Point::mm(22.0 + gap_mid_smd, 10.0)));

    let report = check_drc(
        &board,
        &RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: pour.zones,
        },
    );
    assert_eq!(report.error_count(), 0);
    assert_eq!(report.warning_count(), 0);

    // Invalid layer error
    let mut bad_layer = board.clone();
    bad_layer.zones[0].layer = LayerId(99);
    assert!(matches!(
        fill_zones(&bad_layer, &[], &[]),
        Err(pcb_pour::PourError::InvalidLayer { layer: LayerId(99) })
    ));

    // Invalid min_thickness error
    let mut bad_thick = board;
    bad_thick.zones[0].min_thickness = Nm::ZERO;
    assert!(matches!(
        fill_zones(&bad_thick, &[], &[]),
        Err(pcb_pour::PourError::InvalidZoneOutline { zone_index: 0, .. })
    ));
}
