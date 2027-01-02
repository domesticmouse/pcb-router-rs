use pcb_core::{
    Board, DesignRules, IslandRemoval, LayerId, LayerSet, NetId, Nm, Pad, PadConnection, PadId,
    PadShape, Point, Polygon, Rect, ZoneOutline,
};

use super::thermals::pad_spoke_tip_radii;
use super::*;
use crate::geom::IntBbox;

fn base_board() -> (Board, NetId, NetId) {
    let mut b = Board::builder("filler_unit", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let mut board = b.build();
    board.rules = DesignRules {
        clearance: Nm(200_000),
        min_clearance: Some(Nm(150_000)),
        edge_clearance: Nm(500_000),
        ..DesignRules::default()
    };
    board
        .nets
        .iter_mut()
        .find(|n| n.id == gnd)
        .unwrap()
        .clearance = Some(Nm(300_000));
    board
        .nets
        .iter_mut()
        .find(|n| n.id == sig)
        .unwrap()
        .clearance = Some(Nm(500_000));
    (board, gnd, sig)
}

fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
    Polygon::new(vec![
        Point::mm(x0, y0),
        Point::mm(x1, y0),
        Point::mm(x1, y1),
        Point::mm(x0, y1),
    ])
}

#[test]
fn net_clearance_lookup_uses_per_net_and_default_clearances() {
    let (board, gnd, sig) = base_board();
    let lookup = NetClearanceIndex::new(&board);
    assert_eq!(lookup.clearance(None), Nm(200_000));
    assert_eq!(lookup.clearance(Some(gnd)), Nm(300_000));
    assert_eq!(lookup.clearance(Some(sig)), Nm(500_000));
    assert_eq!(
        lookup.effective_clearance(Some(gnd), Some(sig)),
        Nm(500_000)
    );
    assert_eq!(lookup.effective_clearance(Some(gnd), None), Nm(300_000));
}

#[test]
fn fill_candidate_zones_boundary_validation() {
    let f_cu = LayerId::TOP;

    // Valid 3-vertex triangle with clearance == 0 and thermal_gap == 0.
    let (mut board, gnd, _) = base_board();
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: f_cu,
        outline: Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(18.0, 2.0),
            Point::mm(10.0, 18.0),
        ]),
        priority: 0,
        clearance: Nm::ZERO,
        pad_connection: PadConnection::Thermal,
        min_thickness: Nm(100_000),
        thermal_gap: Nm::ZERO,
        thermal_bridge_width: Nm(200_000),
        island_removal: IslandRemoval::Never,
        min_resolved_spokes: None,
    });
    // Add a same-net pad inside the triangle to verify thermal_gap == 0 solid-floods (no holes).
    board.pads.push(Pad {
        id: PadId(0),
        name: "U1.1".to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(10.0, 6.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(f_cu),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let cands = fill_candidate_zones(&board, &[], &[]).unwrap();
    assert_eq!(cands.len(), 1);
    assert_eq!(cands[0].polygons.len(), 1);
    assert!(
        cands[0].polygons[0].holes.is_empty(),
        "thermal_gap == 0 must solid-flood without cutting thermal voids"
    );

    // Degenerate 3-vertex collinear outline (len == 3, area == 0) must be rejected.
    let (mut col_board, gnd, _) = base_board();
    col_board.zones.push(ZoneOutline {
        net: gnd,
        layer: f_cu,
        outline: Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(18.0, 2.0),
        ]),
        priority: 0,
        clearance: Nm::ZERO,
        pad_connection: PadConnection::Solid,
        min_thickness: Nm(100_000),
        thermal_gap: Nm::ZERO,
        thermal_bridge_width: Nm(200_000),
        island_removal: IslandRemoval::Never,
        min_resolved_spokes: None,
    });
    assert!(matches!(
        fill_candidate_zones(&col_board, &[], &[]),
        Err(PourError::InvalidZoneOutline { zone_index: 0, .. })
    ));
}

#[test]
fn drill_barrel_cutout_radii_are_exact_for_all_pad_modes() {
    let f_cu = LayerId::TOP;
    let b_cu = LayerId::BOTTOM;

    // Use an odd drill diameter so `(drill + 1) / 2` differs from `(drill - 1) / 2` and `(drill * 1) / 2`.
    let drill = Nm(1_000_001);
    let req_same_net = Nm(300_000); // GND net clearance > zone clearance (100_000)
    let req_foreign = Nm(500_000); // SIG net clearance > GND clearance

    let run_single_pad = |pad: Pad| -> (i64, i64) {
        let (mut board, gnd, _) = base_board();
        board.pads.push(pad);
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: f_cu,
            outline: rect_poly(1.0, 1.0, 19.0, 19.0),
            priority: 0,
            clearance: Nm(100_000),
            pad_connection: PadConnection::None,
            min_thickness: Nm(100_000),
            thermal_gap: Nm(200_000),
            thermal_bridge_width: Nm(200_000),
            island_removal: IslandRemoval::Never,
            min_resolved_spokes: None,
        });
        let cands = fill_candidate_zones(&board, &[], &[]).unwrap();
        assert_eq!(cands.len(), 1);
        assert_eq!(cands[0].polygons.len(), 1);
        assert_eq!(cands[0].polygons[0].holes.len(), 1);
        let hole = &cands[0].polygons[0].holes[0];
        let min_x = hole.vertices.iter().map(|p| p.x.0).min().unwrap();
        let max_x = hole.vertices.iter().map(|p| p.x.0).max().unwrap();
        (min_x, max_x)
    };

    let (_, gnd, sig) = base_board();
    let center = Point::mm(10.0, 10.0);

    // 1. Unflashed same-net THT barrel with PadConnection::None.
    let (min_x, max_x) = run_single_pad(Pad {
        id: PadId(0),
        name: "J1.1".to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: center,
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(200_000),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(drill)),
        layers: LayerSet::Single(b_cu), // not flashed on f_cu
        net: Some(gnd),
        zone_connect: Some(PadConnection::None),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let expected_r_same = (drill.0 + 1) / 2 + req_same_net.0;
    let expected_circle = circumscribed_circle(center, expected_r_same);
    let exp_min_x = expected_circle.iter().map(|p| p.x).min().unwrap();
    let exp_max_x = expected_circle.iter().map(|p| p.x).max().unwrap();
    assert_eq!((min_x, max_x), (exp_min_x, exp_max_x));

    // 2. Flashed same-net THT pad with PadConnection::None where drill > pad size.
    let (min_x, max_x) = run_single_pad(Pad {
        id: PadId(1),
        name: "J1.2".to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: center,
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(200_000),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(drill)),
        layers: LayerSet::Single(f_cu), // flashed on f_cu
        net: Some(gnd),
        zone_connect: Some(PadConnection::None),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    assert_eq!((min_x, max_x), (exp_min_x, exp_max_x));

    // 3. Unflashed foreign THT barrel.
    let (min_x, max_x) = run_single_pad(Pad {
        id: PadId(2),
        name: "J1.3".to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: center,
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(200_000),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(drill)),
        layers: LayerSet::Single(b_cu), // not flashed on f_cu
        net: Some(sig),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let expected_r_foreign = (drill.0 + 1) / 2 + req_foreign.0;
    let expected_foreign_circle = circumscribed_circle(center, expected_r_foreign);
    let exp_f_min_x = expected_foreign_circle.iter().map(|p| p.x).min().unwrap();
    let exp_f_max_x = expected_foreign_circle.iter().map(|p| p.x).max().unwrap();
    assert_eq!((min_x, max_x), (exp_f_min_x, exp_f_max_x));
}

#[test]
fn fill_candidate_zones_for_layers_validates_excluded_layers() {
    // 1. InvalidLayer on a zone excluded by `layer_predicate` must still return InvalidLayer.
    let (mut board_bad_layer, gnd, _) = base_board();
    board_bad_layer.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId(99),
        outline: rect_poly(2.0, 2.0, 18.0, 18.0),
        priority: 0,
        clearance: Nm(200_000),
        pad_connection: PadConnection::Solid,
        min_thickness: Nm(100_000),
        thermal_gap: Nm(200_000),
        thermal_bridge_width: Nm(200_000),
        island_removal: IslandRemoval::Never,
        min_resolved_spokes: None,
    });
    assert_eq!(
        fill_candidate_zones_for_layers(&board_bad_layer, &[], &[], |l| l.id == LayerId::TOP),
        Err(PourError::InvalidLayer { layer: LayerId(99) })
    );

    // 2. InvalidZoneOutline on an excluded layer (F.Cu when predicate only includes B.Cu)
    // must still be rejected upfront.
    let (mut board_bad_outline, gnd, _) = base_board();
    board_bad_outline.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId::TOP,
        outline: Polygon::new(vec![Point::mm(2.0, 2.0), Point::mm(10.0, 2.0)]),
        priority: 0,
        clearance: Nm(200_000),
        pad_connection: PadConnection::Solid,
        min_thickness: Nm(100_000),
        thermal_gap: Nm(200_000),
        thermal_bridge_width: Nm(200_000),
        island_removal: IslandRemoval::Never,
        min_resolved_spokes: None,
    });
    assert!(matches!(
        fill_candidate_zones_for_layers(&board_bad_outline, &[], &[], |l| {
            l.id == LayerId::BOTTOM
        }),
        Err(PourError::InvalidZoneOutline { zone_index: 0, .. })
    ));
}

#[test]
fn pour_context_refill_for_changes_matches_uncached_fill_zones() {
    use pcb_core::LayerRole;
    use std::num::NonZeroUsize;

    let mk_zone =
        |net: NetId, layer: LayerId, priority: u32, x0: f64, y0: f64, x1: f64, y1: f64| {
            ZoneOutline {
                net,
                layer,
                outline: rect_poly(x0, y0, x1, y1),
                priority,
                clearance: Nm(200_000),
                pad_connection: PadConnection::Thermal,
                min_thickness: Nm(100_000),
                thermal_gap: Nm(200_000),
                thermal_bridge_width: Nm(250_000),
                island_removal: IslandRemoval::Always,
                min_resolved_spokes: None,
            }
        };

    // (a) Single-layer zone: fill_initial, same-net track -> re_extract_only,
    // unpoured-layer track -> re_extract_only, foreign track on poured layer -> dirty refill.
    {
        let (mut board, gnd, sig) = base_board();
        board.pads.push(Pad {
            id: PadId(0),
            name: "U1.1".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(5.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        board
            .zones
            .push(mk_zone(gnd, LayerId::TOP, 0, 1.0, 1.0, 19.0, 19.0));

        let ctx = PourContext::new(&board).unwrap();
        assert!(ctx.heap_bytes() > 0);
        let mut state = ctx.fill_initial(&board, &[], &[]).unwrap();
        assert_eq!(state.result, fill_zones(&board, &[], &[]).unwrap());
        assert!(state.heap_bytes() > 0);
        assert_eq!(
            ctx.live_heap_bytes(&state),
            (ctx.heap_bytes() + state.heap_bytes()) as u64
        );

        // Same-net track on F.Cu does not dirty any foreign zone -> did_fill == false.
        let t_same = vec![Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(5.0, 10.0),
            end: Point::mm(12.0, 10.0),
            width: Nm(250_000),
        }];
        let dirty_same = ctx.dirty_layers_for_copper(&board, &t_same, &[]);
        assert!(dirty_same.iter().all(|&d| !d));
        let (next_same, did_fill) = ctx
            .refill_for_changes(&board, &state, &dirty_same, &t_same, &[])
            .unwrap();
        assert!(!did_fill);
        assert_eq!(next_same.result, fill_zones(&board, &t_same, &[]).unwrap());
        state = next_same;

        // Foreign track on unpoured B.Cu -> did_fill == false.
        let t_bot = vec![
            t_same[0].clone(),
            Track {
                net: sig,
                layer: LayerId::BOTTOM,
                start: Point::mm(4.0, 4.0),
                end: Point::mm(16.0, 4.0),
                width: Nm(250_000),
            },
        ];
        let dirty_bot = ctx.dirty_layers_for_copper(&board, &t_bot[1..], &[]);
        assert!(dirty_bot.iter().all(|&d| !d));
        let (next_bot, did_fill) = ctx
            .refill_for_changes(&board, &state, &dirty_bot, &t_bot, &[])
            .unwrap();
        assert!(!did_fill);
        assert_eq!(next_bot.result, fill_zones(&board, &t_bot, &[]).unwrap());
        state = next_bot;

        // Foreign track on poured F.Cu -> did_fill == true and matches uncached fill_zones.
        let mut t_foreign = t_bot;
        t_foreign.push(Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 2.0),
            end: Point::mm(10.0, 18.0),
            width: Nm(400_000),
        });
        let dirty_top = ctx.dirty_layers_for_copper(&board, &t_foreign[2..], &[]);
        assert_eq!(dirty_top, vec![true, false]);
        let (next_top, did_fill) = ctx
            .refill_for_changes(&board, &state, &dirty_top, &t_foreign, &[])
            .unwrap();
        assert!(did_fill);
        assert_eq!(
            next_top.result,
            fill_zones(&board, &t_foreign, &[]).unwrap()
        );
    }

    // (b) Multi-priority same-layer cascading zones (high-priority VCC inside lower-priority GND).
    {
        let mut b = Board::builder("multi_prio", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.pads = vec![
            Pad {
                id: PadId(0),
                name: "P_GND".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(4.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(gnd),
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(1),
                name: "P_VCC".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(12.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(vcc),
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ];
        board.zones = vec![
            mk_zone(gnd, LayerId::TOP, 0, 1.0, 1.0, 19.0, 19.0),
            mk_zone(vcc, LayerId::TOP, 2, 8.0, 4.0, 16.0, 16.0),
        ];

        let ctx = PourContext::new(&board).unwrap();
        let state0 = ctx.fill_initial(&board, &[], &[]).unwrap();
        assert_eq!(state0.result, fill_zones(&board, &[], &[]).unwrap());

        // Adding a VCC track on F.Cu is foreign to GND on F.Cu -> F.Cu is dirty, cascading both zones.
        let tracks = vec![
            Track {
                net: vcc,
                layer: LayerId::TOP,
                start: Point::mm(12.0, 10.0),
                end: Point::mm(15.0, 10.0),
                width: Nm(300_000),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 2.0),
                end: Point::mm(10.0, 18.0),
                width: Nm(300_000),
            },
        ];
        let dirty = ctx.dirty_layers_for_copper(&board, &tracks, &[]);
        assert_eq!(dirty, vec![true, false]);
        let (state1, did_fill) = ctx
            .refill_for_changes(&board, &state0, &dirty, &tracks, &[])
            .unwrap();
        assert!(did_fill);
        assert_eq!(state1.result, fill_zones(&board, &tracks, &[]).unwrap());
    }

    // (c) 2-layer GND-only board: same-net stitch via + Tier 1 dogbone track -> re_extract_only!
    {
        let (mut board, gnd, _) = base_board();
        board.pads = vec![
            Pad {
                id: PadId(0),
                name: "P1".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(4.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(gnd),
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(1),
                name: "P2".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(16.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::BOTTOM),
                net: Some(gnd),
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ];
        board.zones = vec![
            mk_zone(gnd, LayerId::TOP, 0, 1.0, 1.0, 19.0, 19.0),
            mk_zone(gnd, LayerId::BOTTOM, 0, 1.0, 1.0, 19.0, 19.0),
        ];

        let ctx = PourContext::new(&board).unwrap();
        let state0 = ctx.fill_initial(&board, &[], &[]).unwrap();
        assert_eq!(state0.result, fill_zones(&board, &[], &[]).unwrap());

        let added_tracks = vec![Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(4.0, 10.0),
            end: Point::mm(6.0, 10.0),
            width: Nm(250_000),
        }];
        let added_vias = vec![Via {
            net: gnd,
            position: Point::mm(10.0, 10.0),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }];
        let dirty = ctx.dirty_layers_for_copper(&board, &added_tracks, &added_vias);
        assert_eq!(dirty, vec![false, false]);
        let (state1, did_fill) = ctx
            .refill_for_changes(&board, &state0, &dirty, &added_tracks, &added_vias)
            .unwrap();
        assert!(!did_fill);
        assert_eq!(
            state1.result,
            fill_zones(&board, &added_tracks, &added_vias).unwrap()
        );
    }

    // (d) 4-layer mixed-zone split planes + parallel caller-pool parity.
    {
        let mut b = Board::builder("four_layer_split", Rect::from_mm(0.0, 0.0, 24.0, 24.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let v33 = b.add_net("3V3");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ];
        board.pads = vec![
            Pad {
                id: PadId(0),
                name: "J1.1".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(5.0, 12.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_200_000),
                },
                rotation_mdeg: 0,
                drill: Some(pcb_core::DrillShape::Circle(Nm(600_000))),
                layers: LayerSet::All,
                net: Some(gnd),
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(1),
                name: "J1.2".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(10.0, 12.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_200_000),
                },
                rotation_mdeg: 0,
                drill: Some(pcb_core::DrillShape::Circle(Nm(600_000))),
                layers: LayerSet::All,
                net: Some(vcc),
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(2),
                name: "J1.3".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(18.0, 12.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_200_000),
                },
                rotation_mdeg: 0,
                drill: Some(pcb_core::DrillShape::Circle(Nm(600_000))),
                layers: LayerSet::All,
                net: Some(v33),
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ];
        board.zones = vec![
            mk_zone(gnd, LayerId(0), 0, 1.0, 1.0, 23.0, 23.0),
            mk_zone(gnd, LayerId(1), 0, 1.0, 1.0, 23.0, 23.0),
            mk_zone(vcc, LayerId(2), 0, 1.0, 1.0, 13.0, 23.0),
            mk_zone(v33, LayerId(2), 0, 14.0, 1.0, 23.0, 23.0),
            mk_zone(gnd, LayerId(3), 0, 1.0, 1.0, 23.0, 23.0),
        ];

        let ctx = PourContext::new(&board).unwrap();
        let state0 = ctx.fill_initial(&board, &[], &[]).unwrap();
        assert_eq!(state0.result, fill_zones(&board, &[], &[]).unwrap());

        // 1. GND via dirties ONLY In2.Cu (foreign to VCC and 3V3; same-net on F.Cu/In1/B.Cu).
        let via_gnd = vec![Via {
            net: gnd,
            position: Point::mm(11.0, 6.0),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }];
        let dirty_via = ctx.dirty_layers_for_copper(&board, &[], &via_gnd);
        assert_eq!(dirty_via, vec![false, false, true, false]);
        let (state1, did_fill) = ctx
            .refill_for_changes(&board, &state0, &dirty_via, &[], &via_gnd)
            .unwrap();
        assert!(did_fill);
        assert_eq!(state1.result, fill_zones(&board, &[], &via_gnd).unwrap());

        // 2. SIG track on F.Cu dirties ONLY F.Cu.
        let tracks_sig = vec![Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(3.0, 4.0),
            end: Point::mm(20.0, 4.0),
            width: Nm(300_000),
        }];
        let dirty_sig = ctx.dirty_layers_for_copper(&board, &tracks_sig, &[]);
        assert_eq!(dirty_sig, vec![true, false, false, false]);
        let (state2, did_fill) = ctx
            .refill_for_changes(&board, &state1, &dirty_sig, &tracks_sig, &via_gnd)
            .unwrap();
        assert!(did_fill);
        assert_eq!(
            state2.result,
            fill_zones(&board, &tracks_sig, &via_gnd).unwrap()
        );

        // 3. `dirty_layers_for_nets` with `changed_net_layers` dirties only matching layers.
        let dirty_net = ctx.dirty_layers_for_nets(&board, &[(gnd, LayerId(2))]);
        assert_eq!(dirty_net, vec![false, false, true, false]);

        // 4. Parallel 4-thread caller pool produces bit-identical initial + incremental results.
        let parallel_res = pcb_harness::with_thread_pool(NonZeroUsize::new(4), || {
            let p_ctx = PourContext::new(&board).unwrap();
            let p_s0 = p_ctx.fill_initial(&board, &[], &[]).unwrap();
            let (p_s1, df1) = p_ctx
                .refill_for_changes(&board, &p_s0, &dirty_via, &[], &via_gnd)
                .unwrap();
            assert!(df1);
            let (p_s2, df2) = p_ctx
                .refill_for_changes(&board, &p_s1, &dirty_sig, &tracks_sig, &via_gnd)
                .unwrap();
            assert!(df2);
            (p_s0.result, p_s2.result)
        });
        assert_eq!(parallel_res.0, state0.result);
        assert_eq!(parallel_res.1, state2.result);
    }
}

#[test]
fn thermal_spoke_preserves_enclosed_interior_holes() {
    let (mut board, gnd, sig) = base_board();
    board.rules.clearance = Nm(150_000);
    board.rules.min_clearance = Some(Nm(150_000));
    board.rules.edge_clearance = Nm(300_000);
    for net in &mut board.nets {
        net.clearance = Some(Nm(150_000));
    }

    // Two GND pads: P1 uses wide Thermal Relief spokes; P2 anchors the main pour.
    board.pads.push(Pad {
        id: PadId(0),
        name: "G1".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(8.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm(2_000_000),
            height: Nm(2_000_000),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: Some(PadConnection::Thermal),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    board.pads.push(Pad {
        id: PadId(1),
        name: "G2".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(17.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: Some(PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    // Block -X, +Y, and -Y spokes with copper-pour Keepouts so ONLY the wide +X spoke
    // bridges G1 into the surrounding pour.
    for (name, rect) in [
        ("blk_nx", Rect::from_mm(4.0, 7.5, 7.0, 12.5)),
        ("blk_py", Rect::from_mm(5.5, 11.0, 10.5, 14.0)),
        ("blk_ny", Rect::from_mm(5.5, 6.0, 10.5, 9.0)),
    ] {
        board.keepouts.push(pcb_core::Keepout {
            name: name.into(),
            rect,
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
    }

    // Small copper-pour Keepout strictly inside the wide +X spoke [8.0..12.6, 8.0..12.0].
    let inner_ko_center = Point::mm(10.0, 9.2);
    board.keepouts.push(pcb_core::Keepout {
        name: "spoke_hole_ko".into(),
        rect: Rect::from_mm(9.8, 9.0, 10.2, 9.4),
        polygon: None,
        layers: LayerSet::Single(LayerId::TOP),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });

    // DRC-legal foreign SIG via (0.6 mm diam / 0.3 mm drill) strictly inside the same wide
    // +X spoke at (10.0, 10.6): clearance to G1 right edge (x = 9.0) is 1.0 - 0.3 = 0.7 mm
    // (> 0.15 mm), and its Anti-Pad (r = 0.45 mm) lies completely inside the 4.0 mm wide spoke.
    let foreign_via = Via {
        net: sig,
        position: Point::mm(10.0, 10.6),
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };

    // Wide thermal spoke (4.0 mm) spanning thermal_gap (2.0 mm) completely surrounds both
    // interior obstacles on the +X side of G1.
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId::TOP,
        outline: Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        priority: 0,
        clearance: Nm(150_000),
        pad_connection: PadConnection::Thermal,
        min_thickness: Nm(200_000),
        thermal_gap: Nm(2_000_000),
        thermal_bridge_width: Nm(4_000_000),
        island_removal: IslandRemoval::Always,
        min_resolved_spokes: None,
    });

    let pour = fill_zones(&board, &[], std::slice::from_ref(&foreign_via)).expect("fill_zones");
    assert!(!pour.zones.is_empty());

    // Neither enclosed obstacle center may be flooded over by the unioned spoke!
    for z in &pour.zones {
        for poly in &z.polygons {
            assert!(
                !poly.contains_point(foreign_via.position),
                "clipped thermal spoke flooded over enclosed foreign via Anti-Pad"
            );
            assert!(
                !poly.contains_point(inner_ko_center),
                "clipped thermal spoke flooded over enclosed copper-pour Keepout"
            );
        }
    }

    // Full DRC + connectivity check: 0 violations AND G1 stays connected through the holed spoke.
    let sol = pcb_core::RoutingSolution {
        tracks: Vec::new(),
        vias: vec![foreign_via],
        zones: pour.zones,
    };
    let drc = pcb_drc::check_drc(&board, &sol);
    assert_eq!(
        drc.error_count(),
        0,
        "holed thermal spoke must be DRC-clean, got: {:?}",
        drc.violations
    );
    assert!(
        drc.ratsnest.is_empty(),
        "G1 must remain connected to G2 through the holed +X spoke: {:?}",
        drc.ratsnest
    );
}

#[test]
fn flashed_tht_pad_with_drill_larger_than_shape_uses_union_for_void_spokes_and_core() {
    let (mut board, gnd, _sig) = base_board();
    board.rules.clearance = Nm(150_000);
    board.rules.min_clearance = Some(Nm(150_000));
    board.rules.edge_clearance = Nm(300_000);

    // Flashed THT pad whose drill (1.2 mm, r = 0.6 mm) is strictly larger than pad.shape
    // (0.4 mm circle, r = 0.2 mm).
    let p1_pos = Point::mm(10.0, 10.0);
    board.pads.push(Pad {
        id: PadId(0),
        name: "THT1".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: p1_pos,
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(400_000),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm(1_200_000))),
        layers: LayerSet::All,
        net: Some(gnd),
        zone_connect: Some(PadConnection::Thermal),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    board.pads.push(Pad {
        id: PadId(1),
        name: "G2".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(16.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: Some(PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId::TOP,
        outline: Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        priority: 0,
        clearance: Nm(150_000),
        pad_connection: PadConnection::Thermal,
        min_thickness: Nm(200_000),
        thermal_gap: Nm(300_000),
        thermal_bridge_width: Nm(250_000),
        island_removal: IslandRemoval::Always,
        min_resolved_spokes: None,
    });

    let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
    let top_zone = pour
        .zones
        .iter()
        .find(|z| z.net == gnd && z.layer == LayerId::TOP)
        .expect("top GND zone");

    // 1. Thermal air-gap void must clear around the 0.6 mm drill barrel + 0.3 mm gap = 0.9 mm.
    //    Circle pads use 45°/135°/225°/315° default spokes (ADR 0021), so along +X (0°)
    //    at r = 0.75 mm (> pad.shape 0.2 + 0.3 = 0.5 mm, < drill_r 0.6 + 0.3 = 0.9 mm),
    //    there must be NO copper.
    let void_pt = Point::nm(p1_pos.x.0 + 750_000, p1_pos.y.0);
    assert!(
        !top_zone.polygons.iter().any(|p| p.contains_point(void_pt)),
        "thermal void must use drill barrel radius, not smaller pad.shape"
    );

    // 2. Spoke reach must bridge across [0.6 mm, 0.9 mm] along 45° diagonal.
    let spoke_pt = Point::nm(
        p1_pos.x.0 + (750_000.0 * std::f64::consts::FRAC_1_SQRT_2) as i64,
        p1_pos.y.0 + (750_000.0 * std::f64::consts::FRAC_1_SQRT_2) as i64,
    );
    assert!(
        top_zone.polygons.iter().any(|p| p.contains_point(spoke_pt)),
        "thermal spoke must reach past drill+gap along 45° for circle pad"
    );

    // 3. DRC & connectivity: THT1 connects cleanly to G2 with 0 violations.
    let sol = pcb_core::RoutingSolution {
        tracks: Vec::new(),
        vias: Vec::new(),
        zones: pour.zones,
    };
    let drc = pcb_drc::check_drc(&board, &sol);
    assert_eq!(drc.error_count(), 0, "DRC errors: {:?}", drc.violations);
    assert!(
        drc.ratsnest.is_empty(),
        "THT1 should connect to G2 through thermal spokes: {:?}",
        drc.ratsnest
    );

    // 4. `pad_core` contact check: add a copper-pour Keepout covering `pad.shape` (r = 0.2 mm)
    //    inside the drill barrel (r = 0.6 mm) so clipped spokes ONLY intersect the drill barrel,
    //    NEVER `pad.shape`. Spokes must STILL be retained via `pad_core = pad.shape ∪ drill`!
    board.keepouts.push(pcb_core::Keepout {
        name: "cover_small_shape".into(),
        rect: Rect::from_mm(9.75, 9.75, 10.25, 10.25),
        polygon: None,
        layers: LayerSet::Single(LayerId::TOP),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });
    let pour_ko = fill_zones(&board, &[], &[]).expect("fill_zones with core keepout");
    let top_ko = pour_ko
        .zones
        .iter()
        .find(|z| z.net == gnd && z.layer == LayerId::TOP)
        .expect("top GND zone with core keepout");
    assert!(
        top_ko.polygons.iter().any(|p| p.contains_point(spoke_pt)),
        "spoke touching drill barrel (outside pad.shape) must pass pad_core union check"
    );
}

#[test]
fn pour_context_via_substrate_includes_legal_safety_eps() {
    let (mut board, _gnd, _sig) = base_board();
    board.rules.edge_clearance = Nm(500_000);
    board.rules.via_diameter = Nm(600_001);
    board.rules.via_drill = Nm(300_001);

    let ctx = PourContext::new(&board).expect("PourContext::new");
    let min_x = ctx
        .via_substrate
        .iter()
        .flat_map(|s| s[0].iter().map(|p| p.x))
        .min()
        .expect("non-empty via_substrate");
    // edge_clearance (500_000) + ceil(via_diameter / 2) (300_001) + LEGAL_SAFETY_EPS_NM (16)
    assert_eq!(min_x, 800_017);
}

#[test]
fn refill_for_changes_shares_clean_layers_via_arc_without_cloning() {
    let (mut board, gnd, sig) = base_board();
    let rect = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId::TOP,
        outline: rect.clone(),
        priority: 0,
        clearance: Nm(200_000),
        pad_connection: PadConnection::Solid,
        min_thickness: Nm(100_000),
        thermal_gap: Nm(200_000),
        thermal_bridge_width: Nm(300_000),
        island_removal: IslandRemoval::Always,
        min_resolved_spokes: None,
    });
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId::BOTTOM,
        outline: rect,
        priority: 0,
        clearance: Nm(200_000),
        pad_connection: PadConnection::Solid,
        min_thickness: Nm(100_000),
        thermal_gap: Nm(200_000),
        thermal_bridge_width: Nm(300_000),
        island_removal: IslandRemoval::Always,
        min_resolved_spokes: None,
    });
    board.pads.push(Pad {
        id: PadId(0),
        name: "G1".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(3.0, 3.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm(500_000))),
        layers: LayerSet::All,
        net: Some(gnd),
        zone_connect: Some(PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    let ctx = PourContext::new(&board).expect("PourContext::new");
    let initial = ctx.fill_initial(&board, &[], &[]).expect("fill_initial");
    assert_eq!(initial.candidates_by_layer.len(), 2);
    assert!(initial.heap_bytes() > 0);

    // 1. Clean `re_extract_only` fast path shares BOTH layer Arcs with zero cloning.
    let (re_extracted, did_fill) = ctx
        .refill_for_changes(&board, &initial, &[false, false], &[], &[])
        .expect("re_extract_only");
    assert!(!did_fill);
    assert!(Arc::ptr_eq(
        &initial.candidates_by_layer[0],
        &re_extracted.candidates_by_layer[0]
    ));
    assert!(Arc::ptr_eq(
        &initial.candidates_by_layer[1],
        &re_extracted.candidates_by_layer[1]
    ));

    // 2. Dirtying only TOP (layer 0) via a foreign track rebuilds TOP Arc and shares BOTTOM Arc.
    let foreign_track = Track {
        net: sig,
        layer: LayerId::TOP,
        start: Point::mm(8.0, 8.0),
        end: Point::mm(12.0, 8.0),
        width: Nm(300_000),
    };
    let dirty = ctx.dirty_layers_for_copper(&board, std::slice::from_ref(&foreign_track), &[]);
    assert_eq!(dirty, vec![true, false]);
    let (partial, did_fill) = ctx
        .refill_for_changes(
            &board,
            &initial,
            &dirty,
            std::slice::from_ref(&foreign_track),
            &[],
        )
        .expect("partial refill");
    assert!(did_fill);
    assert!(
        !Arc::ptr_eq(
            &initial.candidates_by_layer[0],
            &partial.candidates_by_layer[0]
        ),
        "dirty TOP layer must allocate fresh Arc<[CandidateZone]>"
    );
    assert!(
        Arc::ptr_eq(
            &initial.candidates_by_layer[1],
            &partial.candidates_by_layer[1]
        ),
        "clean BOTTOM layer must be shared in O(1) via Arc::clone"
    );
    assert!(partial.heap_bytes() > 0);
}

#[test]
fn fill_zones_and_legality_enforce_min_hole_clearance_and_min_hole_to_hole() {
    let mut b = Board::builder("pour_hole_clr", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .layers(2)
        .rules(pcb_core::DesignRules {
            trace_width: Nm::from_mm(0.20),
            clearance: Nm::from_mm(0.15),
            via_diameter: Nm::from_mm(0.60),
            via_drill: Nm::from_mm(0.30),
            edge_clearance: Nm::from_mm(0.50),
            min_hole_clearance: Some(Nm::from_mm(0.45)),
            min_hole_to_hole: Some(Nm::from_mm(0.40)),
            ..pcb_core::DesignRules::default()
        });
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_tht_pad(
        "S_THT",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.8),
        Some(sig),
    );
    b.add_pad(
        "NPTH",
        Point::mm(15.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        pcb_core::LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
    );
    b.add_zone_outline(ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_mm(0.15),
    ));
    let board = b.build();

    let foreign_via = Via {
        net: sig,
        position: Point::mm(10.0, 15.0),
        diameter: Nm::from_mm(0.60),
        drill: Nm::from_mm(0.30),
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let poured = fill_zones(&board, &[], std::slice::from_ref(&foreign_via)).unwrap();
    let sol = pcb_core::RoutingSolution {
        tracks: vec![],
        vias: vec![foreign_via],
        zones: poured.zones,
    };
    let report = pcb_drc::check_drc(&board, &sol);
    assert!(
        report.is_clean(),
        "filled zones must clear foreign drilled pads, NPTH, and foreign vias by min_hole_clearance: {:?}",
        report.violations
    );

    // Verify StaticLegalityIndex enforces min_hole_to_hole on same-net and foreign vias.
    let legality = StaticLegalityIndex::new(&board);
    // Same-net via at 0.50mm from S_THT (drill_r_sum = 0.40 + 0.15 = 0.55mm; + h2h 0.40 = 0.95mm):
    // At 0.80mm: barrels don't overlap (0.80 > 0.55), but sep = 0.25mm < 0.40mm -> illegal!
    assert!(!legality.is_via_legal(&board, sig, Point::mm(10.80, 10.0), &[], &[], 0));
    // At 1.00mm: barrel sep = 0.45mm >= 0.40mm -> legal!
    assert!(legality.is_via_legal(&board, sig, Point::mm(11.00, 10.0), &[], &[], 0));
}

#[test]
fn circle_pad_uses_45_degree_spokes_and_rect_reports_starved_without_solid_fallback() {
    let (mut board, gnd, sig) = base_board();
    board.rules.clearance = Nm::from_mm(0.2);
    board.rules.min_clearance = Some(Nm::from_mm(0.2));
    board.rules.min_resolved_spokes = Some(2);

    // Rect pad at (6, 10) and Circle pad at (14, 10), both surrounded on 3 orthogonal sides
    // (-X, +X, +Y) by foreign SIG tracks.
    board.pads.push(Pad {
        id: PadId(0),
        name: "TP_RECT".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(6.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    board.pads.push(Pad {
        id: PadId(1),
        name: "TP_CIRCLE".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(14.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_mm(0.3),
    );
    zone.min_thickness = Nm::from_mm(0.25);
    zone.thermal_gap = Nm::from_mm(0.5);
    zone.thermal_bridge_width = Nm::from_mm(0.4);
    board.zones.push(zone);

    // U-shaped foreign fences around both pads (leaving -Y open).
    let tracks = vec![
        // Around TP_RECT (6, 10)
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(4.5, 8.5),
            end: Point::mm(4.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(7.5, 8.5),
            end: Point::mm(7.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(4.5, 11.5),
            end: Point::mm(7.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        // Around TP_CIRCLE (14, 10)
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(12.5, 8.5),
            end: Point::mm(12.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(15.5, 8.5),
            end: Point::mm(15.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(12.5, 11.5),
            end: Point::mm(15.5, 11.5),
            width: Nm::from_mm(0.3),
        },
    ];

    let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
    assert_eq!(
        pour.starved_thermals.len(),
        1,
        "only TP_RECT (1 spoke) should be starved; TP_CIRCLE escapes via 2 diagonal 45° spokes: {:?}",
        pour.starved_thermals
    );
    assert_eq!(
        pour.starved_thermals[0],
        StarvedThermalPad {
            pad: PadId(0),
            layer: LayerId::TOP,
            net: gnd,
            resolved_spokes: 1,
            required_spokes: 2,
        }
    );

    // Verify no silent fallback to solid flood on TP_RECT: the open -Y corner void must remain clear.
    let void_corner = Point::mm(6.0 + 0.85, 10.0 - 0.85);
    assert!(
        !pour.zones[0]
            .polygons
            .iter()
            .any(|p| p.contains_point(void_corner)),
        "starved pad must NOT silently fall back to solid flood"
    );
}

#[test]
fn clipped_spoke_morphological_opening_rejects_pinched_spoke_and_keeps_exact_min_thickness() {
    let (mut board, gnd, sig) = base_board();
    board.rules.clearance = Nm::from_mm(0.2);
    board.rules.min_clearance = Some(Nm::from_mm(0.2));
    board.rules.min_resolved_spokes = Some(2);

    // Pad 0: Rect pad where thermal_bridge_width == min_thickness (0.25 mm), unobstructed -> 4 spokes survive.
    board.pads.push(Pad {
        id: PadId(0),
        name: "EXACT_W".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(5.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    // Pad 1: Circle pad where thermal_bridge_width == min_thickness (0.25 mm), unobstructed -> 4 diagonal spokes survive.
    board.pads.push(Pad {
        id: PadId(1),
        name: "EXACT_CIRCLE".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(10.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    // Pad 2: Rect pad with -X and +Y blocked, -Y open (1 spoke), and +X pinched to 0.15 mm (< min_thickness 0.25 mm).
    board.pads.push(Pad {
        id: PadId(2),
        name: "PINCHED".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(15.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_mm(0.3),
    );
    zone.min_thickness = Nm::from_mm(0.25);
    zone.thermal_gap = Nm::from_mm(0.5);
    zone.thermal_bridge_width = Nm::from_mm(0.25); // exact == min_thickness
    board.zones.push(zone);

    // Block -X and +Y around PINCHED (15, 10), and pinch +X spoke between two tracks
    // leaving only 0.15 mm clear opening (< 0.25 mm min_thickness):
    // track width = 0.2 mm (r = 0.1 mm), clearance = 0.3 mm -> halo half-width = 0.4 mm.
    // Placing tracks at y = 10 ± 0.475 mm leaves 2 * (0.475 - 0.4) = 0.15 mm clear slot!
    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(13.5, 8.5),
            end: Point::mm(13.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(13.5, 11.5),
            end: Point::mm(16.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        // Upper and lower pinch tracks on +X side of PINCHED at x = 15.85 (mid-gap)
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(15.85, 10.475),
            end: Point::mm(16.8, 10.475),
            width: Nm::from_mm(0.2),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(15.85, 9.525),
            end: Point::mm(16.8, 9.525),
            width: Nm::from_mm(0.2),
        },
    ];

    let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
    assert_eq!(
        pour.starved_thermals,
        vec![StarvedThermalPad {
            pad: PadId(2),
            layer: LayerId::TOP,
            net: gnd,
            resolved_spokes: 1,
            required_spokes: 2,
        }],
        "EXACT_W and EXACT_CIRCLE must survive exact min_thickness opening, while PINCHED must lose its 0.15 mm pinched spoke"
    );
}

#[test]
fn starved_thermals_honors_zone_override_solid_exemption_and_outside_outline_pads() {
    let (mut board, gnd, sig) = base_board();
    board.rules.clearance = Nm::from_mm(0.2);
    board.rules.min_clearance = Some(Nm::from_mm(0.2));
    board.rules.min_resolved_spokes = Some(2);

    // Pad 0: Thermal pad inside zone, boxed on 3 sides (1 spoke -> starved).
    board.pads.push(Pad {
        id: PadId(0),
        name: "PARTIAL".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(6.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    // Pad 1: Solid pad inside zone, completely boxed in -> exempt.
    board.pads.push(Pad {
        id: PadId(1),
        name: "SOLID_PAD".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(12.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: Some(PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    // Pad 2: Thermal pad OUTSIDE zone outline -> must NOT be reported as starved.
    board.pads.push(Pad {
        id: PadId(2),
        name: "OUTSIDE".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(18.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    // Pad 3: Thermal pad inside zone, completely boxed on all 4 sides (0 spokes) ->
    // excluded from `starved_thermals` to match `pcb-drc` and `kicad-cli 10.0.1` parity.
    board.pads.push(Pad {
        id: PadId(3),
        name: "BOXED_ZERO".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(6.0, 15.5),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 15.0, 19.0),
        Nm::from_mm(0.3),
    );
    zone.min_thickness = Nm::from_mm(0.25);
    zone.thermal_gap = Nm::from_mm(0.5);
    zone.thermal_bridge_width = Nm::from_mm(0.4);
    board.zones.push(zone);

    // Box PARTIAL (6, 10) on 3 sides (-X, +X, +Y) -> 1 spoke (-Y).
    // Box BOXED_ZERO (6, 15.5) on all 4 sides -> 0 spokes (excluded).
    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(4.5, 8.5),
            end: Point::mm(4.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(7.5, 8.5),
            end: Point::mm(7.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(4.5, 11.5),
            end: Point::mm(7.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(4.5, 14.0),
            end: Point::mm(4.5, 17.0),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(7.5, 14.0),
            end: Point::mm(7.5, 17.0),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(4.5, 17.0),
            end: Point::mm(7.5, 17.0),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(4.5, 14.0),
            end: Point::mm(7.5, 14.0),
            width: Nm::from_mm(0.3),
        },
    ];

    let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
    assert_eq!(
        pour.starved_thermals,
        vec![StarvedThermalPad {
            pad: PadId(0),
            layer: LayerId::TOP,
            net: gnd,
            resolved_spokes: 1,
            required_spokes: 2,
        }]
    );

    // Per-zone min_resolved_spokes = Some(0) disables starvation reporting for this zone.
    board.zones[0].min_resolved_spokes = Some(0);
    let pour_disabled = fill_zones(&board, &tracks, &[]).expect("fill_zones disabled");
    assert!(pour_disabled.starved_thermals.is_empty());
}

#[test]
fn fill_zones_honors_local_pad_clearance_for_antipads_and_ignores_same_net_thermal_solid() {
    // Board: default clearance = 0.25mm, min_clearance = 0.10mm, zone clearance = 0.30mm,
    // min_hole_clearance = 0.25mm.
    let mut b = Board::builder("local_clr_pour", Rect::from_mm(0.0, 0.0, 36.0, 12.0))
        .layers(2)
        .rules(DesignRules {
            clearance: Nm::from_mm(0.25),
            min_clearance: Some(Nm::from_mm(0.10)),
            min_hole_clearance: Some(Nm::from_mm(0.25)),
            edge_clearance: Nm::from_mm(0.25),
            ..Default::default()
        });
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");

    // 0: Foreign SMD tightened to 0.12mm (< zone 0.30mm) at (6, 6), diam 1.0 (r=0.5)
    b.add_smd_circle_pad(
        "F_TIGHT",
        Point::mm(6.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    // 1: Foreign SMD enlarged to 0.60mm (> zone 0.30mm) at (12, 6), diam 1.0 (r=0.5)
    b.add_smd_circle_pad(
        "F_BIG",
        Point::mm(12.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    // 2: Same-net PadConnection::None enlarged to 0.60mm at (18, 6), diam 1.0 (r=0.5)
    b.add_smd_circle_pad(
        "SAME_NONE",
        Point::mm(18.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    // 3: Same-net Solid with enlarged 0.80mm clearance (MUST be ignored -> flooded solid!) at (24, 6)
    b.add_smd_circle_pad(
        "SAME_SOLID",
        Point::mm(24.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    // 4: Same-net Thermal with enlarged 0.80mm clearance (MUST be ignored -> thermal_gap 0.30mm!) at (30, 6)
    b.add_smd_circle_pad(
        "SAME_THERM",
        Point::mm(30.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );

    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 35.0, 11.0)),
        Nm::from_mm(0.30),
    );
    zone.pad_connection = PadConnection::Thermal;
    zone.thermal_gap = Nm::from_mm(0.30);
    zone.thermal_bridge_width = Nm::from_mm(0.30);

    let mut board = b.build();
    board.zones.push(zone);
    board.pads[0].clearance = Some(Nm::from_mm(0.12));
    board.pads[1].clearance = Some(Nm::from_mm(0.60));
    board.pads[2].zone_connect = Some(PadConnection::None);
    board.pads[2].clearance = Some(Nm::from_mm(0.60));
    board.pads[3].zone_connect = Some(PadConnection::Solid);
    board.pads[3].clearance = Some(Nm::from_mm(0.80));
    board.pads[4].zone_connect = Some(PadConnection::Thermal);
    board.pads[4].clearance = Some(Nm::from_mm(0.80));

    let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
    assert_eq!(pour.zones.len(), 1);
    let filled = &pour.zones[0];

    let has_copper = |x_mm: f64, y_mm: f64| -> bool {
        let p = Point::mm(x_mm, y_mm);
        filled.polygons.iter().any(|fp| fp.contains_point(p))
    };

    // F_TIGHT (x=6, r=0.5, clr=0.12 -> antipad edge ~6.62):
    // x=6.58 inside void, x=6.70 inside copper (well below zone clearance 0.30mm -> 6.80)!
    assert!(!has_copper(6.58, 6.0));
    assert!(has_copper(6.70, 6.0));

    // F_BIG (x=12, r=0.5, clr=0.60 -> antipad edge ~13.10):
    // x=13.00 inside void (well above zone clearance 0.30mm -> 12.80), x=13.20 inside copper.
    assert!(!has_copper(13.00, 6.0));
    assert!(has_copper(13.20, 6.0));

    // SAME_NONE (x=18, r=0.5, clr=0.60 -> antipad edge ~19.10):
    assert!(!has_copper(19.00, 6.0));
    assert!(has_copper(19.20, 6.0));

    // SAME_SOLID (x=24, r=0.5, clr=0.80 ignored -> solid copper right at pad center and edge!):
    assert!(has_copper(24.0, 6.0));
    assert!(has_copper(24.70, 6.0));

    // SAME_THERM (x=30, r=0.5, thermal_gap=0.30, clr=0.80 ignored -> copper present at 0.50mm outside pad edge):
    // Diagonal 45deg off-spoke at distance 0.5+0.45 = 0.95mm from center (well inside 0.5+0.80=1.30mm!).
    let d = 0.95 / std::f64::consts::SQRT_2;
    assert!(
        has_copper(30.0 + d, 6.0 + d),
        "same-net Thermal pad must ignore 0.80mm local clearance and use 0.30mm thermal_gap"
    );
}

#[test]
fn fill_zones_cuts_unflashed_foreign_via_antipad_from_drill_radius() {
    let mut b = Board::builder("unflashed_via_pour", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(gnd),
    );
    let mut board = b.build();
    board.layers = vec![
        pcb_core::Layer::new(LayerId(0), "F.Cu"),
        pcb_core::Layer::new(LayerId(1), "In1.Cu"),
        pcb_core::Layer::new(LayerId(2), "In2.Cu"),
        pcb_core::Layer::new(LayerId(3), "B.Cu"),
    ];
    board.rules.clearance = Nm::from_mm(0.20);
    board.rules.min_hole_clearance = Some(Nm::from_mm(0.25));
    let mut z = ZoneOutline::new(
        gnd,
        LayerId(1),
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_mm(0.20),
    );
    z.pad_connection = PadConnection::Solid;
    board.zones.push(z);

    // Foreign through-via at (10, 10) with big annular ring (diameter 1.4mm -> r=0.7mm)
    // and small drill (0.3mm -> r=0.15mm), flashed only on outer layers F.Cu & B.Cu.
    // On unflashed In1.Cu, anti-pad radius = 0.15 + max(0.20, 0.25) = 0.40mm,
    // so point (10.55, 10.0) (dist 0.55mm < 0.70mm flashed ring) MUST be solid copper!
    let mut via = Via::standard(
        sig,
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.3),
        LayerId(0),
        LayerId(3),
    );
    via.flashed_layers = Some(LayerSet::Some(vec![LayerId(0), LayerId(3)]));
    via.remove_unused_layers = true;
    via.keep_end_layers = true;

    let pour = fill_zones(&board, &[], &[via.clone()]).expect("fill_zones");
    assert_eq!(pour.zones.len(), 1);
    let poly = &pour.zones[0].polygons[0];
    assert!(
        poly.contains_point(Point::mm(10.55, 10.0)),
        "unflashed In1.Cu anti-pad must use drill radius (0.40mm), not flashed ring (0.90mm)"
    );
    assert!(
        !poly.contains_point(Point::mm(10.30, 10.0)),
        "point inside drill_r + min_hole_clearance (0.40mm) must be cleared"
    );

    let sol = pcb_core::RoutingSolution {
        tracks: Vec::new(),
        vias: vec![via],
        zones: pour.zones,
    };
    let drc = pcb_drc::check_drc(&board, &sol);
    assert!(
        drc.is_clean(),
        "poured board with unflashed foreign via must pass DRC cleanly: {:?}",
        drc.violations
    );
}

#[test]
fn fill_zones_cuts_antipads_around_copper_graphics_and_passes_drc() {
    let mut b = Board::builder("cg-pour", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(DesignRules {
        clearance: Nm::from_um(250),
        edge_clearance: Nm::from_um(500),
        ..DesignRules::default()
    });
    let gnd = b.add_net("GND");
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(gnd),
    );
    // Segment Copper Graphic inside the GND zone.
    b.add_copper_graphic_segment(
        LayerId::TOP,
        Point::mm(10.0, 8.0),
        Point::mm(10.0, 12.0),
        Nm::from_um(400),
    );
    // Filled Polygon Copper Graphic inside the GND zone.
    b.add_copper_graphic_polygon(LayerId::TOP, rect_poly(16.0, 8.0, 20.0, 12.0));
    b.add_zone(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 29.0, 19.0),
        Nm::from_um(350),
    );
    let board = b.build();

    let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
    assert_eq!(pour.zones.len(), 1);
    // Both Copper Graphics must cut interior anti-pad holes into the poured GND polygon.
    let total_holes: usize = pour.zones[0].polygons.iter().map(|p| p.holes.len()).sum();
    assert!(
        total_holes >= 2,
        "expected >= 2 anti-pad holes for Segment + Polygon copper graphics, got {total_holes}"
    );

    let sol = pcb_core::RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: pour.zones,
    };
    let drc = pcb_drc::check_drc(&board, &sol);
    assert!(
        drc.is_clean(),
        "poured zone around copper graphics must pass pcb-drc cleanly: {:?}",
        drc.violations
    );
}

#[test]
fn foreign_pad_teardrop_envelope_severs_narrow_neck_matching_kicad() {
    let mut b = Board::builder("td-neck", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
        clearance: Nm::from_um(200),
        edge_clearance: Nm::from_um(300),
        ..DesignRules::default()
    });
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "G1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    let sw_pad_id = b.add_tht_pad(
        "SW.1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.9),
        Nm::from_mm(1.1),
        Some(sig),
    );
    let mut board = b.build();
    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_um(200),
    );
    zone.min_thickness = Nm::from_um(200);
    board.zones.push(zone);

    // Diagonal SIG track leaving SW.1 downward-left; foreign via sits just above-left of
    // the track so a ~0.35 mm gap remains without teardrops, but KiCad's teardrop severs it.
    let tracks = vec![Track {
        net: sig,
        layer: LayerId::TOP,
        start: Point::mm(9.5, 9.5),
        end: Point::mm(4.0, 4.0),
        width: Nm::from_um(250),
    }];
    let vias = vec![Via::standard(
        sig,
        Point::mm(7.75, 9.50),
        Nm::from_um(600),
        Nm::from_um(300),
        LayerId::TOP,
        LayerId::BOTTOM,
    )];

    // Without teardrop_pads: copper exists at (8.75, 9.45) just above the track entry.
    let pour_no_td = fill_zones(&board, &tracks, &vias).expect("fill without teardrop");
    let probe = Point::mm(8.75, 9.45);
    assert!(
        pour_no_td.zones[0]
            .polygons
            .iter()
            .any(|p| p.contains_point(probe)),
        "without teardrops, copper must fill the gap at {probe:?}"
    );

    // With sw_pad_id in teardrop_pads: teardrop envelope clears the probe point.
    board.teardrop_pads.push(sw_pad_id);
    let pour_td = fill_zones(&board, &tracks, &vias).expect("fill with teardrop");
    assert!(
        !pour_td.zones[0]
            .polygons
            .iter()
            .any(|p| p.contains_point(probe)),
        "with teardrops enabled on SW.1, teardrop halo must clear copper at {probe:?}"
    );
}

#[test]
fn collects_pre_union_isolated_thermal_island_for_single_pad_island() {
    let mut b =
        Board::builder("iso-thermal", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
            clearance: Nm::from_um(200),
            edge_clearance: Nm::from_um(300),
            min_resolved_spokes: Some(2),
            ..DesignRules::default()
        });
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let p_main = b.add_tht_pad(
        "G_MAIN",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_tht_pad(
        "G_MAIN2",
        Point::mm(3.0, 15.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    let p_iso = b.add_tht_pad(
        "G_ISO",
        Point::mm(13.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    let mut board = b.build();
    let mut z_top = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_um(200),
    );
    z_top.min_thickness = Nm::from_um(200);
    z_top.thermal_gap = Nm::from_um(200);
    z_top.thermal_bridge_width = Nm::from_um(250);
    let z_bot = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_um(200),
    );
    board.zones.push(z_top);
    board.zones.push(z_bot);

    // Surround G_ISO on TOP with a closed ring of foreign SIG tracks forming a 4x4 mm
    // pocket that touches ONLY G_ISO on TOP (while G_ISO stays connected to G_MAIN via BOTTOM).
    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 7.0),
            end: Point::mm(16.0, 7.0),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(16.0, 7.0),
            end: Point::mm(16.0, 13.0),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(16.0, 13.0),
            end: Point::mm(10.0, 13.0),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 13.0),
            end: Point::mm(10.0, 7.0),
            width: Nm::from_um(300),
        },
    ];

    let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
    assert!(
        pour.isolated_thermal_islands
            .iter()
            .any(|isl| isl.net == gnd && isl.layer == LayerId::TOP && isl.pad == p_iso),
        "expected pre-union isolated thermal island for G_ISO on TOP: {:?}",
        pour.isolated_thermal_islands
            .iter()
            .map(|isl| (isl.net, isl.layer, isl.pad))
            .collect::<Vec<_>>()
    );
    assert!(
        !pour
            .isolated_thermal_islands
            .iter()
            .any(|isl| isl.pad == p_main),
        "G_MAIN on main pour must not be flagged as isolated"
    );
}

#[test]
fn grazing_spoke_tip_without_full_bridge_is_reported_as_starved_thermal() {
    // Place a square SMD pad with 3 spokes blocked by copper-pour keepouts and the 4th (+X)
    // spoke terminated right past the thermal gap so only a sub-min_thickness grazing sliver
    // touches `main_pour`. The shifted centerline-tip check must reject that grazing touch and
    // report the pad in `starved_thermals`.
    let mut b = Board::builder(
        "grazing-spoke-tip",
        Rect::new(Point::mm(0.0, 0.0), Point::mm(20.0, 20.0)),
    )
    .layers(1)
    .rules(DesignRules::default());
    let gnd = b.add_net("GND");
    let _p_main = b.add_pad(
        "G_MAIN",
        Point::mm(4.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.5),
            height: Nm::from_mm(1.5),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let p_starved = b.add_pad(
        "G_STARVED",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let mut board = b.build();
    // Block -X and +Y (leaving -Y open as 1 clean spoke); on +X, put a keepout covering ONLY
    // the north half from x=11.18..13.0, y=9.99..12.0 (with thermal_bridge_width = min_thickness
    // = 250um so shift = 0 and tip is at (11.221, 10.0)). Then the south half of the +X spoke
    // (y=9.875..9.99) intersects the intact south pour (`!in_pour.is_empty() == true`) while the
    // tip (11.221, 10.0) is inside the keepout (`tip_in_pour == false`), killing `&& -> ||`
    // (which would falsely resolve 2 spokes and clear `starved_thermals`).
    for (name, min, max) in [
        ("block_west", Point::mm(8.0, 8.0), Point::mm(9.3, 12.0)),
        ("block_north", Point::mm(8.0, 10.7), Point::mm(10.8, 12.0)),
        (
            "block_east_tip_only",
            Point::mm(11.18, 9.99),
            Point::mm(13.0, 12.0),
        ),
    ] {
        board.keepouts.push(pcb_core::Keepout {
            name: name.into(),
            rect: Rect::new(min, max),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
    }
    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_um(250),
    );
    zone.min_thickness = Nm::from_um(250);
    zone.thermal_gap = Nm::from_um(500);
    zone.thermal_bridge_width = Nm::from_um(250);
    zone.min_resolved_spokes = Some(2);
    board.zones.push(zone);
    let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
    let st = pour
        .starved_thermals
        .iter()
        .find(|s| s.pad == p_starved && s.layer == LayerId::TOP)
        .expect("G_STARVED must be reported in starved_thermals");
    assert_eq!(
        st.resolved_spokes, 1,
        "expected 1 resolved spoke (south open, east grazing rejected), got {}",
        st.resolved_spokes
    );
}

#[test]
fn pad_spoke_tip_radii_exact_asymmetric_values() {
    let mut b = Board::builder("tip_radii", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let gnd = b.add_net("GND");
    b.add_pad(
        "P1",
        Point::mm(5.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(0.8),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let board = b.build();
    let radii = pad_spoke_tip_radii(&board.pads[0], Nm::from_um(200), Nm::from_um(300));
    let gap_circ = crate::geom::circumscribed_radius(200_000, crate::geom::CIRCLE_SIDES) as f64;
    let expected_overlap = 150_000.0 * 0.95; // 142_500.0
    assert!((radii[0] - (600_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
    assert!((radii[1] - (600_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
    assert!((radii[2] - (400_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
    assert!((radii[3] - (400_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
}

#[test]
fn push_foreign_pad_teardrop_halos_exact_geometry_and_filters() {
    let mut b = Board::builder("td_halos", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let sig = b.add_net("SIG");
    let other = b.add_net("OTHER");
    b.add_smd_circle_pad(
        "C1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.0), // max_r = 500_000
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_rect_pad(
        "R1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.6), // max_r = 500_000, shoulder_scale = 1.15 -> 575_000
        LayerId::TOP,
        Some(sig),
    );
    let board = b.build();

    // Diagonal track touching at `end` (not `start`) so `tr.end` branch & dy/dist are exercised,
    // plus distractors on wrong layer, wrong net, and non-touching.
    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId::BOTTOM, // wrong layer
            start: Point::mm(10.0, 10.0),
            end: Point::mm(13.0, 14.0),
            width: Nm::from_um(200),
        },
        Track {
            net: other, // wrong net
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.0),
            end: Point::mm(13.0, 14.0),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 2.0), // non-touching
            end: Point::mm(4.0, 2.0),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(13.0, 14.0), // far
            end: Point::mm(10.0, 10.0),   // near (touches pad at `end`!)
            width: Nm::from_um(200),      // half_w = 100_000
        },
    ];

    let mut circle_shapes = Vec::new();
    push_foreign_pad_teardrop_halos(
        &board.pads[0],
        sig,
        LayerId::TOP,
        &tracks,
        0,
        &mut circle_shapes,
    )
    .expect("circle td");
    assert_eq!(
        circle_shapes.len(),
        1,
        "only matching touching track emits halo"
    );
    let cbb = IntBbox::from_shapes(&circle_shapes[0]).expect("cbb");
    // dx = 3mm, dy = 4mm, dist = 5mm -> ux = 0.6, uy = 0.8, px = -0.8, py = 0.6.
    // reach = 500_000 * 0.5 + 500_000 = 750_000 -> tx = 10_000_000 + 450_000 = 10_450_000,
    // ty = 10_000_000 + 600_000 = 10_600_000.
    // Tip corners: (tx ± px*100_000, ty ± py*100_000) -> max_y = 10_660_000, max_x = 10_530_000.
    // Circle shoulder_r = 500_000 -> base corners: (10_000_000 ± 400_000, 10_000_000 ∓ 300_000) -> min_x = 9_600_000, min_y = 9_700_000.
    assert!(
        (cbb.max_y - 10_660_000).abs() <= 2_000,
        "circle max_y={}",
        cbb.max_y
    );
    assert!(
        (cbb.max_x - 10_530_000).abs() <= 2_000,
        "circle max_x={}",
        cbb.max_x
    );
    assert!(
        (cbb.min_x - 9_600_000).abs() <= 2_000,
        "circle min_x={}",
        cbb.min_x
    );
    assert!(
        (cbb.min_y - 9_700_000).abs() <= 2_000,
        "circle min_y={}",
        cbb.min_y
    );

    let mut rect_shapes = Vec::new();
    push_foreign_pad_teardrop_halos(
        &board.pads[1],
        sig,
        LayerId::TOP,
        &tracks,
        0,
        &mut rect_shapes,
    )
    .expect("rect td");
    assert_eq!(rect_shapes.len(), 1);
    let rbb = IntBbox::from_shapes(&rect_shapes[0]).expect("rbb");
    // Rect shoulder_r = 500_000 * 1.15 = 575_000 -> base min_x = 10_000_000 - 460_000 = 9_540_000!
    assert!(
        rbb.min_x < cbb.min_x - 40_000,
        "rect teardrop shoulder must be wider than circle: rect={} vs circle={}",
        rbb.min_x,
        cbb.min_x
    );
}

#[test]
fn thermal_spoke_plus_y_only_shifted_tip_and_higher_priority_same_net() {
    // 1. Pad with ONLY +Y spoke open, plus a centerline-blocked wide spoke (shift > 0) on +Y:
    //    kills match arm 2 deletion, `+` -> `-`/`*` on FRAC_PI_2, and shift arithmetic.
    let mut b = Board::builder("plus_y_shift", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let p_y = b.add_pad(
        "P_Y",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let mut board = b.build();
    // Block -X, +X, and -Y completely; leave ONLY a narrow strip at x=[9.65..9.95] on +Y open
    // so centerline `c` (x=10.0) and `p2` (x=10.2) are blocked while `p1` (x=9.8, shift=200um)
    // is inside pour! (Kills `shift * 0.5` -> `+ 0.5` and `perp_x * shift` -> `perp_x + shift`.)
    for (name, min, max) in [
        ("block_west", Point::mm(8.0, 8.0), Point::mm(9.4, 12.0)),
        ("block_east", Point::mm(10.6, 8.0), Point::mm(12.0, 12.0)),
        ("block_south", Point::mm(8.0, 8.0), Point::mm(12.0, 9.4)),
        (
            "block_north_right",
            Point::mm(9.95, 10.75),
            Point::mm(11.0, 11.5),
        ),
        (
            "block_north_far_left",
            Point::mm(9.0, 10.75),
            Point::mm(9.65, 11.5),
        ),
    ] {
        board.keepouts.push(pcb_core::Keepout {
            name: name.into(),
            rect: Rect::new(min, max),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
    }
    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_um(200),
    );
    zone.min_thickness = Nm::from_um(200);
    zone.thermal_gap = Nm::from_um(200);
    zone.thermal_bridge_width = Nm::from_um(600); // shift = (600 - 200) * 0.5 = 200um
    zone.min_resolved_spokes = Some(2);
    board.zones.push(zone);

    let pour = fill_zones(&board, &[], &[]).expect("fill plus_y");
    let st = pour
        .starved_thermals
        .iter()
        .find(|s| s.pad == p_y)
        .expect("P_Y should be starved (1 of 2 spokes)");
    assert_eq!(
        st.resolved_spokes, 1,
        "+Y spoke must resolve via shifted tip even with centerline notched"
    );

    // 2. Higher-priority overlapping zones:
    //    - Higher-priority FOREIGN zone overlapping P_Y must NOT suppress starved thermal.
    //    - Higher-priority SAME-NET zone NOT overlapping P_Y must NOT suppress starved thermal.
    //    - Higher-priority SAME-NET zone overlapping P_Y MUST suppress starved thermal from lower zone.
    let mut board_hi_foreign = board.clone();
    // Overlap P_Y's southern half (y in [9.5..9.8]) so the foreign outline intersects P_Y's core
    // while leaving the +Y spoke (y >= 10.5) unblocked (resolved_spokes == 1).
    let mut z_vcc_hi = ZoneOutline::new(
        vcc,
        LayerId::TOP,
        rect_poly(9.0, 8.0, 11.0, 9.8),
        Nm::from_um(200),
    );
    z_vcc_hi.priority = 5;
    board_hi_foreign.zones.push(z_vcc_hi);
    // Add a non-overlapping higher-priority GND zone far away at [1.5..4.0, 1.5..4.0].
    let mut z_gnd_far = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.5, 1.5, 4.0, 4.0),
        Nm::from_um(200),
    );
    z_gnd_far.priority = 4;
    board_hi_foreign.zones.push(z_gnd_far);
    let pour_hi_f = fill_zones(&board_hi_foreign, &[], &[]).expect("hi foreign");
    assert!(
        pour_hi_f.starved_thermals.iter().any(|s| s.pad == p_y),
        "foreign overlapping or non-overlapping same-net higher-priority zone must not suppress starved thermal"
    );
}

#[test]
fn collect_isolated_thermal_islands_filters_and_non_isolated_spoke_threshold() {
    // Board with SMD pad (index 0) and THT pad G_ISO (index 1) enclosed by a signal ring,
    // plus a second THT pad G_MAIN outside.
    let mut b = Board::builder("iso_filters", Rect::from_mm(0.0, 0.0, 24.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    // Pad 0: SMD pad (non-THT) on GND -> forces `find(|p| p.id == sole_pad_id)` past index 0!
    b.add_smd_circle_pad(
        "G_SMD",
        Point::mm(3.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    // Pad 1: THT pad inside isolated ring on TOP.
    let p_iso = b.add_tht_pad(
        "G_ISO",
        Point::mm(13.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    // Pad 2: THT pad on GND in main pour.
    b.add_tht_pad(
        "G_MAIN",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    // Pad 3: Foreign SMD pad inside the ring (must NOT trigger `has_other_pad`).
    b.add_smd_circle_pad(
        "S_IN",
        Point::mm(15.0, 10.0),
        Nm::from_um(400),
        LayerId::TOP,
        Some(sig),
    );
    // Pad 4: Same-net SMD pad on BOTTOM inside the ring's XY bbox (must NOT trigger `has_other_pad` on TOP).
    b.add_smd_circle_pad(
        "G_BOT_ONLY",
        Point::mm(11.5, 11.5),
        Nm::from_um(400),
        LayerId::BOTTOM,
        Some(gnd),
    );

    let mut board = b.build();
    let mut z_top = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 23.0, 19.0),
        Nm::from_um(200),
    );
    z_top.min_thickness = Nm::from_um(200);
    z_top.thermal_gap = Nm::from_um(200);
    z_top.thermal_bridge_width = Nm::from_um(250);
    z_top.min_resolved_spokes = Some(2);
    let z_bot = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        rect_poly(1.0, 1.0, 23.0, 19.0),
        Nm::from_um(200),
    );
    board.zones.push(z_top);
    board.zones.push(z_bot);

    let ring_tracks = vec![
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 7.0),
            end: Point::mm(16.0, 7.0),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(16.0, 7.0),
            end: Point::mm(16.0, 13.0),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(16.0, 13.0),
            end: Point::mm(10.0, 13.0),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 13.0),
            end: Point::mm(10.0, 7.0),
            width: Nm::from_um(300),
        },
        // Distractor tracks: same-net on BOTTOM inside ring, same-net on TOP outside ring.
        Track {
            net: gnd,
            layer: LayerId::BOTTOM,
            start: Point::mm(11.0, 8.5),
            end: Point::mm(15.0, 8.5),
            width: Nm::from_um(250),
        },
        Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 16.0),
            end: Point::mm(6.0, 16.0),
            width: Nm::from_um(250),
        },
    ];
    // Distractor vias: foreign via inside ring, non-spanning blind via inside ring, distant same-net via.
    let distractor_vias = vec![
        Via::standard(
            sig,
            Point::mm(11.2, 8.2),
            Nm::from_um(500),
            Nm::from_um(250),
            LayerId::TOP,
            LayerId::BOTTOM,
        ),
        Via::standard(
            gnd,
            Point::mm(14.8, 8.2),
            Nm::from_um(500),
            Nm::from_um(250),
            LayerId::BOTTOM,
            LayerId::BOTTOM,
        ),
        Via::standard(
            gnd,
            Point::mm(3.0, 15.0),
            Nm::from_um(500),
            Nm::from_um(250),
            LayerId::TOP,
            LayerId::BOTTOM,
        ),
    ];

    // With only distractors, G_ISO's island MUST still be reported as isolated.
    let pour = fill_zones(&board, &ring_tracks, &distractor_vias).expect("fill distractors");
    assert!(
        pour.isolated_thermal_islands
            .iter()
            .any(|i| i.pad == p_iso && i.layer == LayerId::TOP),
        "distractors must not suppress isolated thermal island for G_ISO"
    );

    // Adding a same-net TOP track touching the island suppresses it.
    let mut tracks_with_tie = ring_tracks.clone();
    tracks_with_tie.push(Track {
        net: gnd,
        layer: LayerId::TOP,
        start: Point::mm(11.5, 9.0),
        end: Point::mm(12.0, 9.0),
        width: Nm::from_um(250),
    });
    let pour_tr = fill_zones(&board, &tracks_with_tie, &distractor_vias).expect("fill tr");
    assert!(
        pour_tr.isolated_thermal_islands.is_empty(),
        "same-net TOP track touching island must suppress isolated thermal island"
    );

    // With thermal_gap = 5 nm (<= CONTACT_EPS_NM, so `pad_touches_zone_poly(sole_pad)` is true!)
    // AND an unflashed same-net THT pad on BOTTOM-only inside the TOP island (whose barrel touches
    // main_pour), `p.id == sole_pad_id || p.net != Some(net_id) || !p.layers.contains(layer)`
    // must STILL return false for both (kills `1310:36` and `1310:61` `|| -> &&`)!
    let mut board_zero_gap = board.clone();
    board_zero_gap.zones[0].thermal_gap = Nm(5);
    // Use an axis-aligned Rect pad for G_ISO so `circumscribed_pad_halo(pad, 5)` is exact (+5nm <= CONTACT_EPS_NM)
    // and `pad_touches_zone_poly(G_ISO)` returns true (forcing `p.id == sole_pad_id` to skip it, killing `1310:36`!).
    board_zero_gap.pads[1].shape = PadShape::Rect {
        width: Nm::from_mm(1.6),
        height: Nm::from_mm(1.6),
    };
    board_zero_gap.pads.push(Pad {
        id: pcb_core::PadId(101),
        name: "G_UNFLASHED_THT".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(11.5, 9.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_um(300))),
        layers: LayerSet::Single(LayerId::BOTTOM), // NOT flashed on TOP!
        net: Some(gnd),
        zone_connect: Some(PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let pour_zg =
        fill_zones(&board_zero_gap, &ring_tracks, &distractor_vias).expect("fill zero gap");
    assert!(
        pour_zg
            .isolated_thermal_islands
            .iter()
            .any(|i| i.pad == p_iso && i.layer == LayerId::TOP),
        "sole_pad (thermal_gap=0) and unflashed BOTTOM-only THT pad must not trigger has_other_pad"
    );

    // Direct call where `main_pour` physically overlaps `sole_pad` (p_iso) proves
    // `p.id == sole_pad_id || p.net != Some(net_id)` skips `sole_pad` itself (killing `|| -> &&`).
    let net_clearances = NetClearanceIndex::new(&board);
    let empty_sub = Vec::new();
    let direct_ctx = LayerFillContext {
        board: &board,
        legal_substrate: &empty_sub,
        net_clearances: &net_clearances,
        tracks: &[],
        vias: &[],
    };
    let direct_group = FillGroup {
        priority: 0,
        first_zone_index: 0,
        net: gnd,
        clearance: board.zones[0].clearance,
        min_thickness: board.zones[0].min_thickness,
        thermal_gap: board.zones[0].thermal_gap,
        thermal_bridge_width: board.zones[0].thermal_bridge_width,
        island_removal: board.zones[0].island_removal,
        outlines: vec![&board.zones[0]],
    };
    let overlap_contour =
        rect_to_ccw_contour(Rect::from_mm(12.0, 9.0, 14.0, 11.0)).expect("overlap contour");
    let overlap_shapes = vec![vec![overlap_contour]];
    let overlap_bb = IntBbox::from_shapes(&overlap_shapes).expect("overlap bb");
    let sole_pad = &board.pads[1];
    let direct_islands = thermals::collect_isolated_thermal_islands(
        &direct_ctx,
        &direct_group,
        LayerId::TOP,
        &overlap_shapes,
        &[(sole_pad, overlap_bb, vec![overlap_shapes.clone()])],
    );
    assert_eq!(
        direct_islands.len(),
        1,
        "sole_pad overlapping main_pour must be skipped by `p.id == sole_pad_id`"
    );
    let mut board_with_pad = board.clone();
    board_with_pad.pads.push(Pad {
        id: pcb_core::PadId(99),
        name: "G_IN".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(11.5, 9.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: Some(PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let pour_pad = fill_zones(&board_with_pad, &ring_tracks, &distractor_vias).expect("fill pad");
    assert!(
        pour_pad.isolated_thermal_islands.is_empty(),
        "second same-net solid pad on TOP touching island must suppress isolated thermal island"
    );

    // Concave (L-shaped) isolated island with a copper-pour keepout cutting out its NW corner
    // [10.0..12.2, 10.8..13.0]: a same-net via, track, and solid pad placed INSIDE `poly_bb`
    // at (11.0, 12.0) (in the cut-out corner, NOT touching the island polygon) must NOT
    // suppress the isolated thermal island (kills `intersects && touches` -> `||` for via/track/pad!).
    let mut board_l = board.clone();
    board_l.keepouts.push(pcb_core::Keepout {
        name: "cut_nw_corner".into(),
        rect: Rect::from_mm(10.0, 10.8, 12.2, 13.0),
        polygon: None,
        layers: LayerSet::Single(LayerId::TOP),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });
    board_l.pads.push(Pad {
        id: pcb_core::PadId(100),
        name: "G_CORNER_OUT".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(11.0, 12.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_um(300),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: Some(PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let mut l_tracks = ring_tracks.clone();
    l_tracks.push(Track {
        net: gnd,
        layer: LayerId::TOP,
        start: Point::mm(10.8, 12.0),
        end: Point::mm(11.2, 12.0),
        width: Nm::from_um(200),
    });
    let mut l_vias = distractor_vias.clone();
    l_vias.push(Via::standard(
        gnd,
        Point::mm(11.0, 12.2),
        Nm::from_um(400),
        Nm::from_um(200),
        LayerId::TOP,
        LayerId::BOTTOM,
    ));
    let pour_l = fill_zones(&board_l, &l_tracks, &l_vias).expect("fill concave L");
    assert!(
        pour_l
            .isolated_thermal_islands
            .iter()
            .any(|i| i.pad == p_iso && i.layer == LayerId::TOP),
        "same-net via/track/pad inside poly_bb cutout but not touching polygon must not suppress isolated island"
    );

    // When a Rect THT pad has 2 spokes (-X, +Y) into non-isolated main pour (= required_spokes)
    // AND 1 spoke (+X) into a small isolated pocket (and -Y blocked), `non_isolated_spokes == required_spokes`
    // must NOT emit an isolated thermal island (kills `count += 1` and `<` -> `<=`).
    let mut b_part = Board::builder("iso_partial", Rect::from_mm(0.0, 0.0, 24.0, 20.0)).layers(2);
    let g_p = b_part.add_net("GND");
    let s_p = b_part.add_net("SIG");
    b_part.add_pad(
        "G_RECT_THT",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.6),
            height: Nm::from_mm(1.6),
        },
        0,
        LayerSet::All,
        Some(g_p),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    b_part.add_tht_pad(
        "G_MAIN2",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(g_p),
    );
    let mut board_part = b_part.build();
    // Block -Y spoke with a copper pour keepout.
    board_part.keepouts.push(pcb_core::Keepout {
        name: "block_south".into(),
        rect: Rect::from_mm(8.5, 7.5, 11.5, 9.1),
        polygon: None,
        layers: LayerSet::Single(LayerId::TOP),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });
    let mut zp_top = ZoneOutline::new(
        g_p,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 23.0, 19.0),
        Nm::from_um(200),
    );
    zp_top.min_thickness = Nm::from_um(200);
    zp_top.thermal_gap = Nm::from_um(200);
    zp_top.thermal_bridge_width = Nm::from_um(250);
    zp_top.min_resolved_spokes = Some(2);
    board_part.zones.push(zp_top);
    board_part.zones.push(ZoneOutline::new(
        g_p,
        LayerId::BOTTOM,
        rect_poly(1.0, 1.0, 23.0, 19.0),
        Nm::from_um(200),
    ));
    // C-shaped signal fence enclosing a pocket to the +X of G_RECT_THT (x=[11.0..15.0], y=[9.0..11.0]):
    // Its top/bottom rails pass right at the pad's NE/SE thermal gap corners (10.9, 10.9) and (10.9, 9.1),
    // completely isolating the +X pocket while +X spoke connects into it and -X/+Y connect to main pour!
    let partial_fence = vec![
        Track {
            net: s_p,
            layer: LayerId::TOP,
            start: Point::mm(10.85, 10.95),
            end: Point::mm(15.0, 10.95),
            width: Nm::from_um(250),
        },
        Track {
            net: s_p,
            layer: LayerId::TOP,
            start: Point::mm(15.0, 10.95),
            end: Point::mm(15.0, 9.05),
            width: Nm::from_um(250),
        },
        Track {
            net: s_p,
            layer: LayerId::TOP,
            start: Point::mm(15.0, 9.05),
            end: Point::mm(10.85, 9.05),
            width: Nm::from_um(250),
        },
    ];
    let pour_partial = fill_zones(&board_part, &partial_fence, &[]).expect("fill partial");
    assert!(
        pour_partial.isolated_thermal_islands.is_empty(),
        "pad with non_isolated_spokes == required_spokes (2) must not emit isolated island"
    );
    // Raising `min_resolved_spokes` to 3 on the exact same geometry proves the +X pocket IS
    // an isolated pre-union shape with `non_isolated_spokes == 2 < 3` (kills `count += 1` & `<` -> `<=`).
    board_part.zones[0].min_resolved_spokes = Some(3);
    let pour_partial_3 = fill_zones(&board_part, &partial_fence, &[]).expect("fill partial 3");
    assert_eq!(
        pour_partial_3.isolated_thermal_islands.len(),
        1,
        "with required_spokes=3, non_isolated_spokes=2 must emit the isolated +X pocket"
    );
}

#[test]
fn circle_pad_nw_spoke_resolves_when_ne_quadrant_blocked() {
    // Circle pads place thermal spokes at 45° (NE), 135° (NW), 225° (SW), 315° (SE).
    // Blocking only the NE quadrant with a copper-pour keepout leaves 3 valid spokes (NW/SW/SE).
    // Deleting the `-` on `2 => (cos_p, -sin_p, ...)` would probe NE instead of NW for spoke 2,
    // dropping `resolved_spokes` from 3 to 2.
    let mut b = Board::builder("circle_nw_spoke", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let p_circ = b.add_tht_pad(
        "C1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_tht_pad(
        "C2",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    let mut board = b.build();
    board.keepouts.push(pcb_core::Keepout {
        name: "NE_BLOCK".into(),
        rect: Rect::from_mm(10.1, 10.1, 14.0, 14.0),
        polygon: None,
        layers: LayerSet::Single(LayerId::TOP),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });
    let mut z = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_um(200),
    );
    z.min_thickness = Nm::from_um(200);
    z.thermal_gap = Nm::from_um(250);
    z.thermal_bridge_width = Nm::from_um(300);
    z.min_resolved_spokes = Some(4);
    board.zones.push(z);

    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let starved = pour
        .starved_thermals
        .iter()
        .find(|s| s.pad == p_circ && s.layer == LayerId::TOP)
        .expect("C1 has 3 < 4 spokes");
    assert_eq!(
        starved.resolved_spokes, 3,
        "NW/SW/SE spokes must all resolve when only NE is blocked"
    );
}
