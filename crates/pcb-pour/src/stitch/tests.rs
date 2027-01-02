use pcb_core::{
    FilledPolygon, FilledZone, FilledZoneKind, Keepout, KeepoutRestrictions, Layer, LayerId,
    LayerRole, LayerSet, Nm, Pad, PadId, PadShape, Polygon, Rect, Track, Via,
};

use crate::{DeadCopperIsland, PourResult};

use super::*;
use crate::geom::{circumscribed_pad_halo, circumscribed_via_halo};

/// Legacy unculled full-board legal via region retained in tests as an exact equivalence oracle.
fn legal_via_region(
    board: &Board,
    net_id: NetId,
    tracks: &[Track],
    vias: &[Via],
) -> Result<IntShapes<i64>, PourError> {
    let copper_d = board.rules.via_diameter.max(board.rules.via_drill).0;
    let via_r = crate::geom::ceil_half_i64(copper_d);
    let drill_r = crate::geom::ceil_half_i64(board.rules.via_drill.0);
    let edge_margin = board
        .rules
        .edge_clearance
        .0
        .max(0)
        .saturating_add(via_r)
        .saturating_add(crate::legality::LEGAL_SAFETY_EPS_NM.ceil() as i64);

    let mut region = crate::geom::board_substrate_inset_by(board, edge_margin)?;
    if region.is_empty() {
        return Ok(region);
    }

    let mut ko_shapes: IntShapes<i64> = Vec::new();
    for ko in &board.keepouts {
        if !ko.restrictions.vias {
            continue;
        }
        let contour = if let Some(ref poly) = ko.polygon {
            polygon_to_ccw_contour(poly)
        } else {
            rect_to_ccw_contour(ko.rect)
        };
        if let Some(c) = contour {
            ko_shapes.push(vec![c]);
        }
    }
    if !ko_shapes.is_empty() {
        let expanded_ko = offset_shapes_outward_conservative(&ko_shapes, via_r)?;
        region = difference_shapes(&region, &expanded_ko);
        if region.is_empty() {
            return Ok(region);
        }
    }

    let mut obstacles: Vec<IntContour<i64>> = Vec::new();
    for track in tracks {
        if track.net == net_id {
            continue;
        }
        let req = board
            .effective_clearance(Some(net_id), Some(track.net))
            .0
            .saturating_add(via_r);
        obstacles.push(circumscribed_track_halo(track, req));
    }

    for via in vias {
        if via.net == net_id {
            let min_drill = drill_r.saturating_add((via.drill.0 + 1) / 2);
            obstacles.push(circumscribed_circle(via.position, min_drill));
        } else {
            let req = board
                .effective_clearance(Some(net_id), Some(via.net))
                .0
                .saturating_add(via_r);
            obstacles.push(circumscribed_via_halo(via, req));
        }
    }

    let exposed = board.exposed_thermal_pad_flags();
    for (pi, pad) in board.pads.iter().enumerate() {
        if pad.net == Some(net_id) {
            if let Some(drill) = pad.drill {
                let min_drill = drill_r.saturating_add((drill.max_extent().0 + 1) / 2);
                obstacles.push(circumscribed_circle(pad.position, min_drill));
            } else if !board.allows_via_in_pad(pad, exposed[pi], None) {
                obstacles.push(circumscribed_pad_halo(pad, via_r));
            }
        } else {
            let req = board
                .effective_pad_clearance(pad, Some(net_id))
                .0
                .saturating_add(via_r);
            obstacles.push(circumscribed_pad_halo(pad, req));
            if let Some(drill) = pad.drill {
                let r = ((drill.max_extent().0 + 1) / 2).saturating_add(req);
                obstacles.push(circumscribed_circle(pad.position, r));
            }
        }
    }

    if !obstacles.is_empty() {
        region = difference_with_contours(&region, &obstacles);
    }

    Ok(region)
}

fn is_via_legal(board: &Board, net_id: NetId, pos: Point, tracks: &[Track], vias: &[Via]) -> bool {
    StaticLegalityIndex::new(board).is_via_legal(board, net_id, pos, tracks, vias, 0)
}

fn is_track_legal(board: &Board, candidate: &Track, tracks: &[Track], vias: &[Via]) -> bool {
    StaticLegalityIndex::new(board).is_track_legal(
        board,
        crate::legality::TrackProbe {
            net: candidate.net,
            layer: candidate.layer,
            start: candidate.start,
            end: candidate.end,
            width: candidate.width,
        },
        tracks,
        vias,
    )
}

fn stitch_net_pours(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    tracks: &[Track],
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
) -> Result<StitchOutcome, PourError> {
    let ctx = PourContext::new(board)?;
    super::stitch_net_pours(board, net_id, pour, &ctx, tracks, vias, config)
}

fn pt(x: i64, y: i64) -> Point {
    Point::new(Nm(x), Nm(y))
}

fn push_circle_pad(
    board: &mut Board,
    name: &str,
    position: Point,
    diameter: i64,
    layers: LayerSet,
    net: Option<NetId>,
    drill: Option<i64>,
) {
    let id = PadId(board.pads.len() as u32);
    board.pads.push(Pad {
        id,
        name: name.to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position,
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(diameter),
        },
        rotation_mdeg: 0,
        layers,
        net,
        drill: drill.map(Nm).map(pcb_core::DrillShape::Circle),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
}

fn make_base_board() -> (Board, NetId, NetId) {
    let mut b = Board::builder("stitch_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let mut board = b.build();
    board.rules.edge_clearance = Nm(500_000);
    board.rules.clearance = Nm(200_000);
    board.rules.via_diameter = Nm(600_000);
    board.rules.via_drill = Nm(300_000);
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;
    (board, gnd, sig)
}

#[test]
fn is_via_legal_checks_exact_boundaries_for_all_obstacle_types() {
    let (mut board, gnd, sig) = make_base_board();

    // 1. Board edge margin: edge_clearance(500_000) + copper_r(300_000) + eps(16) = 800_016.
    assert!(is_via_legal(&board, gnd, pt(800_016, 10_000_000), &[], &[]));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(800_015, 10_000_000),
        &[],
        &[]
    ));

    // 2. Keepouts: tracks-only keepout allows vias; vias keepout blocks within copper_r + 16.
    board.keepouts.push(Keepout {
        name: "tracks_only".to_string(),
        rect: Rect::new(pt(1_500_000, 9_000_000), pt(2_500_000, 11_000_000)),
        polygon: None,
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    });
    assert!(is_via_legal(
        &board,
        gnd,
        pt(2_000_000, 10_000_000),
        &[],
        &[]
    ));

    board.keepouts.push(Keepout {
        name: "vias_ko".to_string(),
        rect: Rect::new(pt(4_000_000, 9_000_000), pt(5_000_000, 11_000_000)),
        polygon: None,
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    });
    // Distance to rect x=5_000_000: req = 300_000 + 16 = 300_016.
    assert!(is_via_legal(
        &board,
        gnd,
        pt(5_300_016, 10_000_000),
        &[],
        &[]
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(5_300_015, 10_000_000),
        &[],
        &[]
    ));

    // 3a. Same-net THT pad: drill_r(150_000) + pad_drill_r(300_000) + 16 = 450_016.
    push_circle_pad(
        &mut board,
        "GND_THT",
        pt(8_000_000, 10_000_000),
        1_000_000,
        LayerSet::All,
        Some(gnd),
        Some(600_000),
    );
    assert!(is_via_legal(
        &board,
        gnd,
        pt(8_450_016, 10_000_000),
        &[],
        &[]
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(8_450_015, 10_000_000),
        &[],
        &[]
    ));

    // 3b. Same-net SMD pad: when allow_via_in_pad == false, req = copper_r(300_000) + 16.
    push_circle_pad(
        &mut board,
        "GND_SMD",
        pt(11_000_000, 10_000_000),
        400_000,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    // Edge of pad is at x = 11_200_000; legal at 11_200_000 + 300_016 = 11_500_016.
    assert!(is_via_legal(
        &board,
        gnd,
        pt(11_500_016, 10_000_000),
        &[],
        &[]
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(11_500_015, 10_000_000),
        &[],
        &[]
    ));

    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
    assert!(is_via_legal(
        &board,
        gnd,
        pt(11_000_000, 10_000_000),
        &[],
        &[]
    ));
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;

    // 3c. Foreign SMD pad: copper_r(300_000) + clr(200_000) + 16 = 500_016 from pad edge.
    push_circle_pad(
        &mut board,
        "SIG_SMD",
        pt(14_000_000, 10_000_000),
        400_000,
        LayerSet::Single(LayerId::TOP),
        Some(sig),
        None,
    );
    assert!(is_via_legal(
        &board,
        gnd,
        pt(14_700_016, 10_000_000),
        &[],
        &[]
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(14_700_015, 10_000_000),
        &[],
        &[]
    ));

    // 3d. Foreign pad with drill larger than copper so drill check governs:
    // min_d = drill_r(500_000) + copper_r(300_000) + clr(200_000) + 16 = 1_000_016.
    push_circle_pad(
        &mut board,
        "NPTH",
        pt(10_000_000, 5_000_000),
        200_000,
        LayerSet::All,
        None,
        Some(1_000_000),
    );
    assert!(is_via_legal(
        &board,
        gnd,
        pt(11_000_016, 5_000_000),
        &[],
        &[]
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(11_000_015, 5_000_000),
        &[],
        &[]
    ));

    // 4. Tracks: same-net track ignored; foreign track req = 300_000 + 100_000 + 200_000 + 16 = 600_016.
    let tracks = vec![
        Track {
            net: gnd,
            layer: LayerId::TOP,
            start: pt(2_000_000, 15_000_000),
            end: pt(4_000_000, 15_000_000),
            width: Nm(200_000),
        },
        Track {
            net: sig,
            layer: LayerId::BOTTOM,
            start: pt(8_000_000, 15_000_000),
            end: pt(10_000_000, 15_000_000),
            width: Nm(200_000),
        },
    ];
    assert!(is_via_legal(
        &board,
        gnd,
        pt(3_000_000, 15_000_000),
        &tracks,
        &[]
    ));
    assert!(is_via_legal(
        &board,
        gnd,
        pt(9_000_000, 15_600_016),
        &tracks,
        &[]
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(9_000_000, 15_600_015),
        &tracks,
        &[]
    ));

    // 5. Vias: same-net drill overlap = 150_000 + 150_000 + 16 = 300_016;
    //    foreign via req = 300_000 + 300_000 + 200_000 + 16 = 800_016.
    let vias = vec![
        Via {
            net: gnd,
            position: pt(5_000_000, 5_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: sig,
            position: pt(15_000_000, 5_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    assert!(is_via_legal(
        &board,
        gnd,
        pt(5_300_016, 5_000_000),
        &[],
        &vias
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(5_300_015, 5_000_000),
        &[],
        &vias
    ));
    assert!(is_via_legal(
        &board,
        gnd,
        pt(15_800_016, 5_000_000),
        &[],
        &vias
    ));
    assert!(!is_via_legal(
        &board,
        gnd,
        pt(15_800_015, 5_000_000),
        &[],
        &vias
    ));
}

#[test]
fn is_track_legal_checks_exact_boundaries_for_all_obstacle_types() {
    let mut b = Board::builder("track_legal", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let mut board = b.build();
    board.layers = vec![
        Layer::with_role(LayerId::TOP, "F.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
    ];
    board.rules.edge_clearance = Nm(500_000);
    board.rules.clearance = Nm(200_000);

    let mk = |layer: LayerId, x0: i64, y0: i64, x1: i64, y1: i64| Track {
        net: gnd,
        layer,
        start: pt(x0, y0),
        end: pt(x1, y1),
        width: Nm(200_000), // half_w = 100_000
    };

    // 1. Board edge: 500_000 + 100_000 + 16 = 600_016.
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 600_016, 8_000_000, 600_016, 12_000_000),
        &[],
        &[]
    ));
    assert!(!is_track_legal(
        &board,
        &mk(LayerId::TOP, 600_015, 8_000_000, 600_015, 12_000_000),
        &[],
        &[]
    ));

    // 2. Keepouts: vias-only ignored; different-layer ignored; same-layer blocks within half_w + 16.
    board.keepouts.push(Keepout {
        name: "vias_only".to_string(),
        rect: Rect::new(pt(1_500_000, 9_000_000), pt(2_500_000, 11_000_000)),
        polygon: None,
        layers: LayerSet::Single(LayerId::TOP),
        restrictions: KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    });
    board.keepouts.push(Keepout {
        name: "bottom_tracks_ko".to_string(),
        rect: Rect::new(pt(1_500_000, 9_000_000), pt(2_500_000, 11_000_000)),
        polygon: None,
        layers: LayerSet::Single(LayerId(2)),
        restrictions: KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    });
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 1_800_000, 10_000_000, 2_200_000, 10_000_000),
        &[],
        &[]
    ));

    board.keepouts.push(Keepout {
        name: "top_tracks_ko".to_string(),
        rect: Rect::new(pt(4_000_000, 9_000_000), pt(5_000_000, 11_000_000)),
        polygon: None,
        layers: LayerSet::Single(LayerId::TOP),
        restrictions: KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    });
    // half_w(100_000) + 16 = 100_016 from x=5_000_000.
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 5_100_016, 9_500_000, 5_100_016, 10_500_000),
        &[],
        &[]
    ));
    assert!(!is_track_legal(
        &board,
        &mk(LayerId::TOP, 5_100_015, 9_500_000, 5_100_015, 10_500_000),
        &[],
        &[]
    ));

    // 3. Pads: same-net ignored; foreign SMD on other layer ignored; foreign SMD on same layer checked;
    //    foreign drill-only (not flashed on TOP) checked by drill radius.
    push_circle_pad(
        &mut board,
        "GND_PAD",
        pt(7_000_000, 10_000_000),
        600_000,
        LayerSet::All,
        Some(gnd),
        Some(400_000),
    );
    push_circle_pad(
        &mut board,
        "SIG_BOT_SMD",
        pt(7_000_000, 10_000_000),
        600_000,
        LayerSet::Single(LayerId(2)),
        Some(sig),
        None,
    );
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 6_500_000, 10_000_000, 7_500_000, 10_000_000),
        &[],
        &[]
    ));

    push_circle_pad(
        &mut board,
        "SIG_TOP_SMD",
        pt(10_000_000, 10_000_000),
        400_000,
        LayerSet::Single(LayerId::TOP),
        Some(sig),
        None,
    );
    // pad_r(200_000) + half_w(100_000) + clr(200_000) + 16 = 500_016 from center.
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 10_500_016, 9_500_000, 10_500_016, 10_500_000),
        &[],
        &[]
    ));
    assert!(!is_track_legal(
        &board,
        &mk(LayerId::TOP, 10_500_015, 9_500_000, 10_500_015, 10_500_000),
        &[],
        &[]
    ));

    // Foreign pad flashed only on bottom, with drill=1_000_000 (radius 500_000) ->
    // req = half_w(100_000) + drill_r(500_000) + clr(200_000) + 16 = 800_016.
    push_circle_pad(
        &mut board,
        "SIG_DRILL_ONLY",
        pt(14_000_000, 10_000_000),
        1_600_000,
        LayerSet::Single(LayerId(2)),
        Some(sig),
        Some(1_000_000),
    );
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 14_800_016, 9_500_000, 14_800_016, 10_500_000),
        &[],
        &[]
    ));
    assert!(!is_track_legal(
        &board,
        &mk(LayerId::TOP, 14_800_015, 9_500_000, 14_800_015, 10_500_000),
        &[],
        &[]
    ));

    // 4. Tracks: same-net and other-layer ignored; foreign same-layer req = 100_000 + 100_000 + 200_000 + 16 = 400_016.
    let tracks = vec![
        Track {
            net: gnd,
            layer: LayerId::TOP,
            start: pt(3_000_000, 15_000_000),
            end: pt(5_000_000, 15_000_000),
            width: Nm(200_000),
        },
        Track {
            net: sig,
            layer: LayerId(2),
            start: pt(3_000_000, 15_000_000),
            end: pt(5_000_000, 15_000_000),
            width: Nm(200_000),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: pt(8_000_000, 15_000_000),
            end: pt(10_000_000, 15_000_000),
            width: Nm(200_000),
        },
    ];
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 3_500_000, 15_000_000, 4_500_000, 15_000_000),
        &tracks,
        &[]
    ));
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 8_000_000, 15_400_016, 10_000_000, 15_400_016),
        &tracks,
        &[]
    ));
    assert!(!is_track_legal(
        &board,
        &mk(LayerId::TOP, 8_000_000, 15_400_015, 10_000_000, 15_400_015),
        &tracks,
        &[]
    ));

    // 5. Vias: same-net and non-spanning blind via ignored; foreign spanning via req = 100_000 + 300_000 + 200_000 + 16 = 600_016.
    let vias = vec![
        Via {
            net: gnd,
            position: pt(4_000_000, 5_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: sig,
            position: pt(4_000_000, 5_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(1),
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: sig,
            position: pt(12_000_000, 5_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 3_500_000, 5_000_000, 4_500_000, 5_000_000),
        &[],
        &vias
    ));
    assert!(is_track_legal(
        &board,
        &mk(LayerId::TOP, 11_000_000, 5_600_016, 13_000_000, 5_600_016),
        &[],
        &vias
    ));
    assert!(!is_track_legal(
        &board,
        &mk(LayerId::TOP, 11_000_000, 5_600_015, 13_000_000, 5_600_015),
        &[],
        &vias
    ));
}

fn shapes_contain(shapes: &IntShapes<i64>, p: Point) -> bool {
    shapes.iter().any(|sh| {
        crate::geom::int_shape_to_filled_polygon(sh).is_some_and(|poly| poly.contains_point(p))
    })
}

#[test]
fn legal_via_region_handles_odd_diameters_keepouts_and_all_obstacles() {
    let (mut board, gnd, sig) = make_base_board();
    // Odd via_diameter (600_001 -> via_r = 300_001) and odd via_drill (300_001 -> drill_r = 150_001).
    board.rules.via_diameter = Nm(600_001);
    board.rules.via_drill = Nm(300_001);

    // Check exact edge inset: 500_000 + 300_001 + 16 (LEGAL_SAFETY_EPS_NM) = 800_017.
    let base_region = legal_via_region(&board, gnd, &[], &[]).expect("legal region");
    let min_x = base_region
        .iter()
        .flat_map(|s| s[0].iter().map(|p| p.x))
        .min()
        .unwrap();
    assert_eq!(min_x, 800_017);

    // Add keepouts: tracks-only (must NOT subtract) and vias (must subtract).
    board.keepouts.push(Keepout {
        name: "ko_tracks".to_string(),
        rect: Rect::new(pt(2_000_000, 2_000_000), pt(3_000_000, 3_000_000)),
        polygon: None,
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    });
    board.keepouts.push(Keepout {
        name: "ko_vias".to_string(),
        rect: Rect::new(pt(5_000_000, 2_000_000), pt(6_000_000, 3_000_000)),
        polygon: None,
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    });

    // Add same-net THT pad (odd drill 300_001), same-net SMD pad, foreign pad with odd large drill (900_001).
    push_circle_pad(
        &mut board,
        "GND_THT",
        pt(4_000_000, 8_000_000),
        800_000,
        LayerSet::All,
        Some(gnd),
        Some(300_001),
    );
    push_circle_pad(
        &mut board,
        "GND_SMD",
        pt(8_000_000, 8_000_000),
        600_000,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    push_circle_pad(
        &mut board,
        "NPTH_ODD",
        pt(14_000_000, 8_000_000),
        200_000,
        LayerSet::All,
        None,
        Some(900_001),
    );

    // Tracks: same-net (must NOT subtract) and foreign (must subtract).
    let tracks = vec![
        Track {
            net: gnd,
            layer: LayerId::TOP,
            start: pt(2_000_000, 14_000_000),
            end: pt(4_000_000, 14_000_000),
            width: Nm(200_000),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: pt(8_000_000, 14_000_000),
            end: pt(10_000_000, 14_000_000),
            width: Nm(200_000),
        },
    ];

    // Vias: same-net (odd drill 300_001 -> min_drill = 300_002) and foreign.
    let vias = vec![
        Via {
            net: gnd,
            position: pt(4_000_000, 17_000_000),
            diameter: Nm(600_001),
            drill: Nm(300_001),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: sig,
            position: pt(12_000_000, 17_000_000),
            diameter: Nm(600_001),
            drill: Nm(300_001),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];

    let reg = legal_via_region(&board, gnd, &tracks, &vias).expect("legal region");
    // Tracks-only keepout and same-net track remain legal.
    assert!(shapes_contain(&reg, pt(2_500_000, 2_500_000)));
    assert!(shapes_contain(&reg, pt(3_000_000, 14_000_000)));
    // Vias keepout, foreign track, foreign via, same-net SMD (allow_via_in_pad=false) are blocked.
    assert!(!shapes_contain(&reg, pt(5_500_000, 2_500_000)));
    assert!(!shapes_contain(&reg, pt(9_000_000, 14_000_000)));
    assert!(!shapes_contain(&reg, pt(12_000_000, 17_000_000)));
    assert!(!shapes_contain(&reg, pt(8_000_000, 8_000_000)));

    // Verify exact hole radii for odd drills by comparing with circumscribed_circle directly:
    // Same-net THT pad hole radius = 150_001 + 150_001 = 300_002.
    let expected_same_hole = circumscribed_circle(pt(4_000_000, 8_000_000), 300_002);
    let expected_same_max_x = expected_same_hole.iter().map(|p| p.x).max().unwrap();
    let actual_tht_max_x = reg
        .iter()
        .flat_map(|s| s.iter().skip(1))
        .filter(|h| {
            h.iter()
                .any(|p| (p.x - 4_000_000).abs() < 500_000 && (p.y - 8_000_000).abs() < 500_000)
        })
        .flat_map(|h| h.iter().map(|p| p.x))
        .max()
        .unwrap();
    assert_eq!(actual_tht_max_x, expected_same_max_x);

    // Same-net via hole radius = 300_002.
    let expected_via_hole = circumscribed_circle(pt(4_000_000, 17_000_000), 300_002);
    let expected_via_max_x = expected_via_hole.iter().map(|p| p.x).max().unwrap();
    let actual_via_max_x = reg
        .iter()
        .flat_map(|s| s.iter().skip(1))
        .filter(|h| {
            h.iter()
                .any(|p| (p.x - 4_000_000).abs() < 500_000 && (p.y - 17_000_000).abs() < 500_000)
        })
        .flat_map(|h| h.iter().map(|p| p.x))
        .max()
        .unwrap();
    assert_eq!(actual_via_max_x, expected_via_max_x);

    // Foreign NPTH pad drill hole radius = (900_001 + 1)/2 + (200_000 + 300_001) = 450_001 + 500_001 = 950_002.
    let expected_npth_hole = circumscribed_circle(pt(14_000_000, 8_000_000), 950_002);
    let expected_npth_max_x = expected_npth_hole.iter().map(|p| p.x).max().unwrap();
    let actual_npth_max_x = reg
        .iter()
        .flat_map(|s| s.iter().skip(1))
        .filter(|h| {
            h.iter().any(|p| {
                (p.x - 14_000_000).abs() < 1_500_000 && (p.y - 8_000_000).abs() < 1_500_000
            })
        })
        .flat_map(|h| h.iter().map(|p| p.x))
        .max()
        .unwrap();
    assert_eq!(actual_npth_max_x, expected_npth_max_x);

    // When allow_via_in_pad == true, same-net SMD pad center becomes legal.
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
    let reg_vip = legal_via_region(&board, gnd, &tracks, &vias).expect("legal region vip");
    assert!(shapes_contain(&reg_vip, pt(8_000_000, 8_000_000)));
}

fn rect_poly(x0_mm: f64, y0_mm: f64, x1_mm: f64, y1_mm: f64) -> FilledPolygon {
    FilledPolygon {
        outer: Polygon::from_rect(Rect::from_mm(x0_mm, y0_mm, x1_mm, y1_mm)),
        holes: Vec::new(),
    }
}

fn filled_zone(net: NetId, layer: LayerId, polygons: Vec<FilledPolygon>) -> FilledZone {
    FilledZone {
        net,
        layer,
        clearance: Some(Nm(200_000)),
        kind: FilledZoneKind::Pour,
        polygons,
    }
}

#[test]
fn stitch_phase_a_direct_merge_on_four_layer_board() {
    let mut b = Board::builder("phase_a_4l", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(17.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(3),
        Some(gnd),
    );
    let mut board = b.build();
    board.layers = vec![
        Layer::with_role(LayerId::TOP, "F.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
        Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
    ];

    // Two overlapping pad-bearing islands (TOP and BOTTOM) + one small dead island on In1.
    // No large dead islands -> tests Phase A without Phase B.
    let pour = PourResult {
        zones: vec![
            filled_zone(gnd, LayerId::TOP, vec![rect_poly(1.5, 8.0, 12.0, 12.0)]),
            filled_zone(gnd, LayerId(3), vec![rect_poly(8.0, 8.0, 18.5, 12.0)]),
            filled_zone(gnd, LayerId(1), vec![rect_poly(9.0, 14.0, 11.0, 16.0)]),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut vias = Vec::new();
    let cfg = PourPipelineConfig::default();
    let out = stitch_net_pours(&board, gnd, &pour, &[], &mut vias, &cfg).expect("stitch");
    assert_eq!(out.placed_vias, 1);
    assert_eq!(out.rescued_islands, 0);
    assert_eq!(vias.len(), 1);
    assert!(vias[0].position.x >= Nm(8_000_000) && vias[0].position.x <= Nm(12_000_000));

    // Exactly 2 islands (kills `islands.len() < 2` -> `==` / `<=`).
    let pour_two = PourResult {
        zones: vec![
            filled_zone(gnd, LayerId::TOP, vec![rect_poly(1.5, 8.0, 12.0, 12.0)]),
            filled_zone(gnd, LayerId(3), vec![rect_poly(8.0, 8.0, 18.5, 12.0)]),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let mut vias_two = Vec::new();
    let out_two =
        stitch_net_pours(&board, gnd, &pour_two, &[], &mut vias_two, &cfg).expect("stitch 2");
    assert_eq!(out_two.placed_vias, 1);
}

#[test]
fn stitch_phase_a_stepping_stone_bfs_prefers_fewer_hops_and_wider_margin_across_rounds() {
    // Components in `live_roots` order:
    //   C0 (TOP, left) <-> C4 (BOTTOM, far-left): 3-hop path with HUGE margin (2.0 mm).
    //   C1 (TOP, mid-left) <-> C2 (TOP, mid): 2-hop path with NARROW margin (0.4 mm).
    //   C2 (TOP, mid) <-> C3 (TOP, right): 2-hop path with MEDIUM margin (1.25 mm).
    // First BFS round visits start=C0 (best=(3, 2.0)), then start=C1 (beats 3-hop -> (2, 0.4)),
    // then start=C2 (beats (2, 0.4) -> (2, 1.25), placing C3-side via first), then start=C3
    // (ties (2, 1.25) -> must NOT overwrite because strict `>`).
    let mut b = Board::builder("bfs_test", Rect::from_mm(0.0, 0.0, 44.0, 24.0));
    let gnd = b.add_net("GND");
    b.add_smd_circle_pad(
        "P0",
        Point::mm(2.5, 12.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P1",
        Point::mm(13.5, 12.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(23.5, 12.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P3",
        Point::mm(38.5, 12.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P4",
        Point::mm(2.5, 21.5),
        Nm::from_mm(0.8),
        LayerId::BOTTOM,
        Some(gnd),
    );
    let board = b.build();

    let pour = PourResult {
        zones: vec![
            filled_zone(
                gnd,
                LayerId::TOP,
                vec![
                    rect_poly(1.5, 1.5, 6.5, 13.0),   // C0 (comp 0)
                    rect_poly(12.0, 1.5, 16.0, 13.0), // C1 (comp 1)
                    rect_poly(22.0, 1.5, 27.0, 13.0), // C2 (comp 2)
                    rect_poly(35.0, 1.5, 41.0, 13.0), // C3 (comp 3)
                    // TOP stepping stone for 3-hop C0 -> b_3hop -> t_3hop -> C4 (overlap 4mm x 4mm -> margin 2mm)
                    rect_poly(1.5, 13.5, 11.0, 22.5),
                ],
            ),
            filled_zone(
                gnd,
                LayerId::BOTTOM,
                vec![
                    // C4 (comp 4, pad-bearing on BOTTOM, disjoint from b_3hop, overlaps t_3hop in 4.5mm x 4.5mm)
                    rect_poly(1.5, 18.0, 6.0, 22.5),
                    // BOTTOM stepping stone for 3-hop C0 -> b_3hop -> t_3hop (margin 2mm on both overlaps)
                    rect_poly(2.0, 2.0, 11.0, 17.5),
                    // Narrow 2-hop bridge C1 <-> C2 (height 0.8mm -> margin 0.4mm)
                    rect_poly(14.0, 2.0, 24.0, 2.8),
                    // Medium 2-hop bridge C2 <-> C3 (x overlap 2.5mm, height 5mm -> margin 1.25mm)
                    rect_poly(24.5, 5.0, 37.5, 10.0),
                ],
            ),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut vias = Vec::new();
    let cfg = PourPipelineConfig {
        min_rescue_island_area_nm2: u128::MAX,
        ..PourPipelineConfig::default()
    };
    let out = stitch_net_pours(&board, gnd, &pour, &[], &mut vias, &cfg).expect("bfs stitch");
    // Round 1: C2<->C3 (2 vias, medium margin 1.25mm, C3-side via placed first).
    // Round 2: C1<->C2 (2 vias, narrow margin 0.4mm).
    // Round 3: C0<->C4 (3 vias, 3-hop huge margin 2.0mm).
    assert_eq!(out.placed_vias, 7);
    assert_eq!(out.rescued_islands, 0);
    // vias[0] must be the C3-side via of C2<->C3 (x in [35, 37.5] mm) and vias[1] the C2-side via (x in [24.5, 27] mm).
    assert!(
        vias[0].position.x >= Nm(35_000_000) && vias[0].position.x <= Nm(37_500_000),
        "expected vias[0] at C3-side of medium 2-hop bridge, got: {:?}",
        vias[0]
    );
    assert!(
        vias[1].position.x >= Nm(24_500_000) && vias[1].position.x <= Nm(27_000_000),
        "expected vias[1] at C2-side of medium 2-hop bridge, got: {:?}",
        vias[1]
    );
}

#[test]
fn stitch_phase_b_rescues_large_pruned_islands_ignores_small_foreign_and_blocked() {
    let mut b = Board::builder("phase_b", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    // Small live pad-bearing island (< min_rescue_island_area_nm2 = 10 mm^2) so
    // `comp_has_pad` is true ONLY on a small island (kills deleting `!` in has_large_dead_islands).
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(gnd),
    );
    let mut board = b.build();
    // Via keepout covering the unrescuable dead island at x=[22,28], y=[11.5,18].
    board.keepouts.push(Keepout {
        name: "block_dead".to_string(),
        rect: Rect::from_mm(21.0, 11.0, 29.0, 19.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    });

    // Live island on TOP: 3mm x 3mm = 9 mm^2 (< 10 mm^2 threshold).
    let live_top = rect_poly(2.0, 8.0, 5.0, 11.0);
    // Large pruned dead island #1 on BOTTOM: 11mm x 9mm = 99 mm^2 (largest -> rescued 1st),
    // overlaps live_top at y=[9.8, 11.0] and is disjoint from foreign_dead.
    let dead_large_1 = rect_poly(3.0, 9.8, 14.0, 18.8);
    // Large pruned dead island #2 on TOP: 15mm x 4mm = 60 mm^2 (rescued 2nd, cascading via dead_large_1!).
    // This requires union(live, dead_large_1) to mark dead_large_1 as live (`live[ra] || live[rb]`).
    let dead_large_2 = rect_poly(10.0, 11.0, 25.0, 15.0);
    // Small dead island on BOTTOM: 2mm x 1.4mm = 2.8 mm^2 (< 10 mm^2), disjoint from dead_large_1,
    // overlaps live_top at x=[2.0, 3.5], y=[8.0, 9.4] -> must NOT be rescued.
    let dead_small = rect_poly(1.5, 8.0, 3.5, 9.4);
    // Foreign-net large pruned dead island on BOTTOM: disjoint from dead_large_1 and dead_small,
    // overlaps live_top at x=[3.8, 5.0], y=[8.0, 9.4] -> must NOT be rescued.
    let foreign_dead = rect_poly(3.8, 1.5, 11.8, 9.4);
    // Large blocked dead island on BOTTOM overlapping dead_large_2 inside the keepout -> 0 vias placed.
    let dead_blocked = rect_poly(22.0, 11.5, 28.0, 18.0);

    // Also test Phase B with NO small dead islands (kills `>=` -> `<` in has_large_dead_islands).
    let pour_large_only = PourResult {
        zones: vec![filled_zone(gnd, LayerId::TOP, vec![live_top.clone()])],
        dead_copper: vec![DeadCopperIsland {
            net: gnd,
            layer: LayerId::BOTTOM,
            area_nm2: dead_large_1.area_nm2(),
            polygon: dead_large_1.clone(),
            pruned: true,
        }],
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let mut vias_only = Vec::new();
    let cfg = PourPipelineConfig {
        min_rescue_island_area_nm2: 10_000_000_000_000, // 10 mm^2
        island_stitch_spacing: Nm(20_000_000),          // 20 mm -> 1 via per rescued island
        ..PourPipelineConfig::default()
    };
    let out_only = stitch_net_pours(&board, gnd, &pour_large_only, &[], &mut vias_only, &cfg)
        .expect("phase b large only");
    assert_eq!(out_only.rescued_islands, 1);
    assert_eq!(out_only.placed_vias, 1);

    let pour = PourResult {
        zones: vec![filled_zone(gnd, LayerId::TOP, vec![live_top])],
        dead_copper: vec![
            DeadCopperIsland {
                net: gnd,
                layer: LayerId::BOTTOM,
                area_nm2: dead_large_1.area_nm2(),
                polygon: dead_large_1,
                pruned: true,
            },
            DeadCopperIsland {
                net: gnd,
                layer: LayerId::TOP,
                area_nm2: dead_large_2.area_nm2(),
                polygon: dead_large_2,
                pruned: true,
            },
            DeadCopperIsland {
                net: gnd,
                layer: LayerId::BOTTOM,
                area_nm2: dead_small.area_nm2(),
                polygon: dead_small,
                pruned: true,
            },
            DeadCopperIsland {
                net: vcc,
                layer: LayerId::BOTTOM,
                area_nm2: foreign_dead.area_nm2(),
                polygon: foreign_dead,
                pruned: true,
            },
            DeadCopperIsland {
                net: gnd,
                layer: LayerId::BOTTOM,
                area_nm2: dead_blocked.area_nm2(),
                polygon: dead_blocked,
                pruned: true,
            },
        ],
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut vias = Vec::new();
    let out = stitch_net_pours(&board, gnd, &pour, &[], &mut vias, &cfg).expect("phase b");
    assert_eq!(out.rescued_islands, 2);
    assert_eq!(out.placed_vias, 2);
}

#[test]
fn legal_via_region_for_area_matches_unculled_legal_via_region_inside_area() {
    let mut b = Board::builder("lvr_parity", Rect::from_mm(0.0, 0.0, 24.0, 24.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let hv = b.add_net("HV");
    let mut board = b.build();
    board.rules.edge_clearance = Nm(500_000);
    board.rules.clearance = Nm(200_000);
    // Use odd diameters/drills so `(d + 1) / 2` differs from `(d * 1) / 2`.
    board.rules.via_diameter = Nm(600_001);
    board.rules.via_drill = Nm(300_001);
    board
        .nets
        .iter_mut()
        .find(|n| n.id == hv)
        .unwrap()
        .clearance = Some(Nm(450_000));

    // Rect + polygon keepouts (one inside candidate area, one far away, one tracks-only).
    board.keepouts = vec![
        Keepout {
            name: "ko_in".into(),
            rect: Rect::from_mm(4.0, 4.0, 6.0, 6.0),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        },
        Keepout {
            name: "ko_poly_edge".into(),
            rect: Rect::from_mm(0.0, 0.0, 0.0, 0.0),
            polygon: Some(Polygon::new(vec![
                Point::mm(9.5, 9.5),
                Point::mm(12.0, 9.5),
                Point::mm(11.0, 12.0),
            ])),
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        },
        Keepout {
            name: "ko_far".into(),
            rect: Rect::from_mm(18.0, 18.0, 21.0, 21.0),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        },
        Keepout {
            name: "ko_tracks_only".into(),
            rect: Rect::from_mm(5.0, 7.0, 7.0, 9.0),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        },
    ];

    // Pads inside, straddling, and outside candidate area: SMD, rotated rect, THT, NPTH.
    board.pads = vec![
        Pad {
            id: PadId(0),
            name: "GND_SMD".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(6.0, 8.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(800_000),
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
            name: "GND_THT".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(8.0, 5.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(Nm(500_001))),
            layers: LayerSet::All,
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Pad {
            id: PadId(2),
            name: "HV_ROT_STRADDLE".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.6, 5.5),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm(1_200_000),
                height: Nm(500_000),
            },
            rotation_mdeg: 30_000,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(hv),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Pad {
            id: PadId(3),
            name: "NPTH_LARGE_DRILL".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(7.0, 10.5),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(400_000),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(Nm(1_600_001))),
            layers: LayerSet::All,
            net: None,
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Pad {
            id: PadId(4),
            name: "SIG_FAR".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(20.0, 20.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(sig),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];

    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 7.0),
            end: Point::mm(9.0, 7.0),
            width: Nm(300_000),
        },
        Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(3.0, 3.0),
            end: Point::mm(8.0, 8.0),
            width: Nm(300_000),
        },
        Track {
            net: hv,
            layer: LayerId::BOTTOM,
            start: Point::mm(18.0, 2.0),
            end: Point::mm(22.0, 2.0),
            width: Nm(300_000),
        },
    ];
    let vias = vec![
        Via {
            net: gnd,
            position: Point::mm(4.0, 9.0),
            diameter: Nm(600_001),
            drill: Nm(300_001),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: hv,
            position: Point::mm(10.2, 8.0),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: sig,
            position: Point::mm(20.0, 4.0),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];

    // Candidate area covering [2..10, 2..10] plus a second disjoint island [14..16, 14..16].
    let candidate_area = vec![
        vec![vec![
            i_overlay::i_float::int::point::IntPoint::new(2_000_000, 2_000_000),
            i_overlay::i_float::int::point::IntPoint::new(10_000_000, 2_000_000),
            i_overlay::i_float::int::point::IntPoint::new(10_000_000, 10_000_000),
            i_overlay::i_float::int::point::IntPoint::new(2_000_000, 10_000_000),
        ]],
        vec![vec![
            i_overlay::i_float::int::point::IntPoint::new(14_000_000, 14_000_000),
            i_overlay::i_float::int::point::IntPoint::new(16_000_000, 14_000_000),
            i_overlay::i_float::int::point::IntPoint::new(16_000_000, 16_000_000),
            i_overlay::i_float::int::point::IntPoint::new(14_000_000, 16_000_000),
        ]],
    ];

    for allow_vip in [false, true] {
        board.rules.via_in_pad = if allow_vip {
            pcb_core::ViaInPadPolicy::AllowAll
        } else {
            pcb_core::ViaInPadPolicy::Disallow
        };
        let ctx = PourContext::new(&board).unwrap();
        let dynamic = DynamicCopperIndex::new(&board, &tracks, &vias);
        let scoped = legal_via_region_for_area(
            &board,
            gnd,
            &candidate_area,
            &ctx.via_substrate,
            &ctx.legality,
            &dynamic,
            &tracks,
            &vias,
        )
        .unwrap();
        let unculled = legal_via_region(&board, gnd, &tracks, &vias).unwrap();
        let expected = intersect_shapes(&unculled, &candidate_area);

        let scoped_polys = crate::geom::int_shapes_to_filled_polygons(&scoped);
        let expected_polys = crate::geom::int_shapes_to_filled_polygons(&expected);
        assert_eq!(
            scoped_polys, expected_polys,
            "overlap-scoped legal_via_region diverged (allow_via_in_pad={allow_vip})"
        );
        assert!(
            !scoped_polys.is_empty(),
            "test board should produce non-empty legal via region"
        );
    }

    // Empty candidate area short-circuits to empty.
    let ctx = PourContext::new(&board).unwrap();
    let dynamic = DynamicCopperIndex::new(&board, &tracks, &vias);
    let empty_area: IntShapes<i64> = Vec::new();
    assert!(
        legal_via_region_for_area(
            &board,
            gnd,
            &empty_area,
            &ctx.via_substrate,
            &ctx.legality,
            &dynamic,
            &tracks,
            &vias,
        )
        .unwrap()
        .is_empty()
    );
}

#[test]
fn make_through_via_returns_none_on_single_layer_board() {
    let mut board = Board::builder("one_layer", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
    board.layers = vec![Layer {
        id: LayerId(0),
        name: "F.Cu".into(),
        role: LayerRole::Signal,
        thickness: None,
    }];
    assert!(make_through_via(&board, NetId(0), Point::mm(5.0, 5.0)).is_none());

    // 2-layer board produces a valid Through-Via with distinct start/end layers.
    let (board2, gnd, _) = make_base_board();
    let via = make_through_via(&board2, gnd, Point::mm(5.0, 5.0)).expect("2-layer via");
    assert_ne!(via.start_layer, via.end_layer);
}

#[test]
fn stitch_phase_a_recomputes_or_removes_stale_edges_and_continues() {
    let (mut board, gnd, _sig) = make_base_board();
    board.rules.via_diameter = Nm(600_000);
    board.rules.via_drill = Nm(400_000);
    board.rules.edge_clearance = Nm(300_000);
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;

    // C0 on TOP spans the board; three disconnected BOTTOM components C1, C2, C3 sit
    // right next to each other so placing C1's stitch via blocks C2's and C3's initial
    // precomputed sites via Drill Overlap (< 400_000 nm).
    // - C1: 0.36 x 0.36 mm square [4.90..5.26, 4.90..5.26] (margin ~0.18 mm, placed FIRST
    //   at ~(5.08, 5.08)), connected to pad P1 far from the bridge pocket.
    // - C3: small 0.26 x 0.26 mm square [4.60..4.86, 4.95..5.21] (center ~(4.73, 5.08),
    //   dist 0.35 mm < 0.40 mm drill overlap -> ENTIRE overlap blocked by C1's via, must be
    //   REMOVED cleanly without aborting Phase A!).
    // - C2: 0.30 x 0.30 mm pocket [5.30..5.60, 4.95..5.25] (center ~(5.45, 5.10), dist
    //   0.37 mm < 0.40 mm drill overlap -> initial site blocked by C1's via) PLUS a
    //   secondary arm [5.60..9.00, 4.98..5.22] so recomputation finds a fresh legal site!
    push_circle_pad(
        &mut board,
        "P0",
        Point::mm(2.5, 2.5),
        400_000,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    push_circle_pad(
        &mut board,
        "P1",
        Point::mm(3.0, 5.08),
        400_000,
        LayerSet::Single(LayerId::BOTTOM),
        Some(gnd),
        None,
    );
    push_circle_pad(
        &mut board,
        "P2",
        Point::mm(8.6, 5.10),
        400_000,
        LayerSet::Single(LayerId::BOTTOM),
        Some(gnd),
        None,
    );
    push_circle_pad(
        &mut board,
        "P3",
        Point::mm(4.73, 7.5),
        400_000,
        LayerSet::Single(LayerId::BOTTOM),
        Some(gnd),
        None,
    );

    // C0 on TOP: anchored by P0 at (2.5, 2.5) and spanning [2..10, 4.5..5.5].
    let c0_poly = FilledPolygon::solid(Polygon::new(vec![
        Point::mm(2.0, 2.0),
        Point::mm(3.0, 2.0),
        Point::mm(3.0, 4.5),
        Point::mm(10.0, 4.5),
        Point::mm(10.0, 5.5),
        Point::mm(2.0, 5.5),
    ]));

    // C1 on BOTTOM: arm from P1 (3.0, 5.08) into wider square [4.90..5.26, 4.90..5.26].
    let c1_poly = FilledPolygon::solid(Polygon::new(vec![
        Point::mm(2.7, 5.02),
        Point::mm(4.90, 5.02),
        Point::mm(4.90, 4.90),
        Point::mm(5.26, 4.90),
        Point::mm(5.26, 5.26),
        Point::mm(4.90, 5.26),
        Point::mm(4.90, 5.14),
        Point::mm(2.7, 5.14),
    ]));

    // C2 on BOTTOM: pocket [5.30..5.60, 4.95..5.25] + long arm [5.60..9.00, 4.98..5.22].
    let c2_poly = FilledPolygon::solid(Polygon::new(vec![
        Point::mm(5.30, 4.95),
        Point::mm(5.60, 4.95),
        Point::mm(5.60, 4.98),
        Point::mm(9.00, 4.98),
        Point::mm(9.00, 5.22),
        Point::mm(5.60, 5.22),
        Point::mm(5.60, 5.25),
        Point::mm(5.30, 5.25),
    ]));

    // C3 on BOTTOM: pocket [4.74..4.86, 4.95..5.21] (entirely within 0.34 mm < 0.40 mm
    // drill overlap of C1's via at ~(5.08, 5.08)) + stem going north to P3 at (4.73, 7.5).
    // A via Keepout over y in [5.22, 5.60] ensures C3's stem has no legal via site.
    let c3_poly = FilledPolygon::solid(Polygon::new(vec![
        Point::mm(4.74, 4.95),
        Point::mm(4.86, 4.95),
        Point::mm(4.86, 5.21),
        Point::mm(4.80, 5.21),
        Point::mm(4.80, 7.80),
        Point::mm(4.66, 7.80),
        Point::mm(4.66, 5.52),
        Point::mm(4.74, 5.52),
    ]));
    board.keepouts.push(Keepout {
        name: "block_c3_stem".into(),
        rect: Rect::from_mm(4.50, 5.22, 4.88, 5.60),
        polygon: None,
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    });

    let pour = PourResult {
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                polygons: vec![c0_poly],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
            FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                polygons: vec![c1_poly, c2_poly, c3_poly],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut vias = Vec::new();
    let outcome = stitch_net_pours(
        &board,
        gnd,
        &pour,
        &[],
        &mut vias,
        &PourPipelineConfig::default(),
    )
    .expect("stitch_net_pours");

    // C1 placed first, C3's stale edge removed, C2's stale edge recomputed and placed!
    assert_eq!(
        outcome.placed_vias, 2,
        "expected vias for C1 and recomputed C2"
    );
    assert_eq!(vias.len(), 2);
    // Every placed via must be DRC-legal against all earlier vias (no Drill Overlap!).
    for i in 0..vias.len() {
        let prior = &vias[..i];
        assert!(
            is_via_legal(&board, gnd, vias[i].position, &[], prior),
            "via {i} at {:?} violates legality against prior vias",
            vias[i].position
        );
    }
    // Verify C0, C1, and C2 are all electrically connected after stitching.
    let islands: Vec<NetIslandRef<'_>> = pour
        .zones
        .iter()
        .flat_map(|z| {
            z.polygons.iter().map(|p| NetIslandRef {
                layer: z.layer,
                polygon: p,
                area_nm2: p.area_nm2(),
            })
        })
        .collect();
    let after = analyze_net_components(&board, gnd, &[], &vias, &islands);
    assert_eq!(
        after.pad_comp[0], after.pad_comp[1],
        "P0 and P1 must be unified"
    );
    assert_eq!(
        after.pad_comp[0], after.pad_comp[2],
        "P0 and P2 must be unified via recomputed stale BridgeEdge"
    );
}

#[test]
fn stitch_phase_b_cascades_rescues_across_multiple_passes() {
    let (mut board, gnd, _sig) = make_base_board();
    board.rules.via_diameter = Nm(600_000);
    board.rules.via_drill = Nm(300_000);
    board.rules.edge_clearance = Nm(300_000);

    // L0 (TOP): [2..7, 2..12] anchored by SMD pad P0 at (3.0, 3.0).
    // D1 (BOTTOM): [5..11, 2..5] (18 mm² >= 10 mm²), overlaps L0 on [5..7, 2..5] AND D2 on [9..11, 2..5].
    // D2 (TOP): [9..18, 2..8] (54 mm² > 18 mm² -> sorted BEFORE D1 in dead_indices!),
    //           overlaps ONLY D1 (not L0).
    // Single-pass Phase B visits D2 first (no live opposite overlap -> skipped) and rescues
    // only D1; the fixpoint loop must run a second pass to cascade-rescue D2!
    push_circle_pad(
        &mut board,
        "P0",
        Point::mm(3.0, 3.0),
        600_000,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );

    let l0 = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(2.0, 2.0, 7.0, 12.0)));
    let d1 = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(5.0, 2.0, 11.0, 5.0)));
    let d2 = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(9.0, 2.0, 18.0, 8.0)));
    let d1_area = d1.area_nm2();
    let d2_area = d2.area_nm2();
    assert!(d2_area > d1_area && d1_area >= 10_000_000_000_000);

    let pour = PourResult {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            polygons: vec![l0],
            clearance: None,
            kind: FilledZoneKind::Pour,
        }],
        dead_copper: vec![
            DeadCopperIsland {
                net: gnd,
                layer: LayerId::BOTTOM,
                polygon: d1,
                area_nm2: d1_area,
                pruned: true,
            },
            DeadCopperIsland {
                net: gnd,
                layer: LayerId::TOP,
                polygon: d2,
                area_nm2: d2_area,
                pruned: true,
            },
        ],
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut vias = Vec::new();
    let outcome = stitch_net_pours(
        &board,
        gnd,
        &pour,
        &[],
        &mut vias,
        &PourPipelineConfig::default(),
    )
    .expect("stitch_net_pours");

    assert_eq!(
        outcome.rescued_islands, 2,
        "Phase B fixpoint loop must cascade-rescue both D1 and D2"
    );
    assert!(outcome.placed_vias >= 2);
    for i in 0..vias.len() {
        assert!(is_via_legal(&board, gnd, vias[i].position, &[], &vias[..i]));
    }

    // Verify all 3 islands (L0, D1, D2) now belong to a single live connected component.
    let mut islands: Vec<NetIslandRef<'_>> = vec![NetIslandRef {
        layer: LayerId::TOP,
        polygon: &pour.zones[0].polygons[0],
        area_nm2: pour.zones[0].polygons[0].area_nm2(),
    }];
    for dc in &pour.dead_copper {
        islands.push(NetIslandRef {
            layer: dc.layer,
            polygon: &dc.polygon,
            area_nm2: dc.area_nm2,
        });
    }
    let after = analyze_net_components(&board, gnd, &[], &vias, &islands);
    assert_eq!(after.island_comp[0], after.island_comp[1]);
    assert_eq!(after.island_comp[0], after.island_comp[2]);
}

#[test]
fn stitch_uses_per_net_via_targets_for_emission_and_edge_clearance() {
    let (mut board, gnd, _sig) = make_base_board();
    board.rules.via_diameter = Nm::from_mm(0.60);
    board.rules.via_drill = Nm::from_mm(0.30);
    board.rules.edge_clearance = Nm::from_mm(0.30);
    board.nets[0].via_diameter = Some(Nm::from_mm(1.20));
    board.nets[0].via_drill = Some(Nm::from_mm(0.60));
    assert_eq!(board.validate(), Ok(()));

    push_circle_pad(
        &mut board,
        "P0",
        Point::mm(4.0, 4.0),
        800_000,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    push_circle_pad(
        &mut board,
        "P1",
        Point::mm(16.0, 10.0),
        800_000,
        LayerSet::Single(LayerId::BOTTOM),
        Some(gnd),
        None,
    );

    let top_poly = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 14.0)));
    let bot_poly = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 14.0)));
    let pour = PourResult {
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                polygons: vec![top_poly],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
            FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                polygons: vec![bot_poly],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let ctx = PourContext::new(&board).expect("ctx");
    let mut vias = Vec::new();
    let cfg = PourPipelineConfig::default();
    let outcome =
        stitch_net_pours(&board, gnd, &pour, &[], &mut vias, &cfg).expect("stitch_net_pours");
    assert!(outcome.placed_vias >= 1);
    for v in &vias {
        assert_eq!(v.diameter, Nm::from_mm(1.20));
        assert_eq!(v.drill, Nm::from_mm(0.60));
    }

    // A point 0.70mm from the board edge is legal for default 0.60mm via (0.30 + 0.30 = 0.60mm)
    // but illegal for GND's 1.20mm via (0.30 + 0.60 = 0.90mm).
    let near_edge = Point::mm(0.70, 7.0);
    assert!(
        !ctx.legality
            .is_via_legal(&board, gnd, near_edge, &[], &[], 0),
        "oversized per-net via near board edge must be rejected"
    );
}

#[test]
fn stitch_phase_c_places_via_into_pre_union_isolated_thermal_island() {
    let mut b = Board::builder("phase-c-iso", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(
        pcb_core::DesignRules {
            clearance: Nm::from_um(200),
            edge_clearance: Nm::from_um(300),
            min_resolved_spokes: Some(2),
            ..pcb_core::DesignRules::default()
        },
    );
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_tht_pad(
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
    b.add_tht_pad(
        "G_ISO",
        Point::mm(13.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    let mut board = b.build();
    let mut z_top = pcb_core::ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(200),
    );
    z_top.min_thickness = Nm::from_um(200);
    z_top.thermal_gap = Nm::from_um(200);
    z_top.thermal_bridge_width = Nm::from_um(250);
    let z_bot = pcb_core::ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(200),
    );
    board.zones.push(z_top);
    board.zones.push(z_bot);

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

    let pour = crate::fill_zones(&board, &tracks, &[]).expect("fill_zones");
    assert!(!pour.isolated_thermal_islands.is_empty());

    let mut vias = Vec::new();
    let cfg = PourPipelineConfig::default();
    let outcome =
        stitch_net_pours(&board, gnd, &pour, &tracks, &mut vias, &cfg).expect("stitch_net_pours");
    assert_eq!(
        outcome.placed_vias, 1,
        "Phase C must place 1 stitching via into the isolated thermal island"
    );

    // After refilling with the Phase C stitching via, the island is no longer isolated.
    let pour_after = crate::fill_zones(&board, &tracks, &vias).expect("refill");
    assert!(
        pour_after.isolated_thermal_islands.is_empty(),
        "isolated thermal island must be resolved after Phase C stitching"
    );

    // Direct tests for `stitch_isolated_thermal_islands` guards & `run_phase_c_single_pad_island_stitch`:
    let ctx = PourContext::new(&board).expect("ctx");

    // 1. 1-layer board -> Ok(0).
    let mut b1 = Board::builder("one_layer_iso", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(1);
    let g1 = b1.add_net("GND");
    let board1 = b1.build();
    let ctx1 = PourContext::new(&board1).expect("ctx1");
    let mut v1 = Vec::new();
    assert_eq!(
        stitch_isolated_thermal_islands(&board1, g1, &pour, &ctx1, &tracks, &mut v1, &cfg)
            .expect("1-layer"),
        0
    );

    // 2. Foreign net has no isolated thermal islands -> Ok(0).
    let mut vf = Vec::new();
    assert_eq!(
        stitch_isolated_thermal_islands(&board, sig, &pour, &ctx, &tracks, &mut vf, &cfg)
            .expect("foreign net"),
        0
    );

    // 3. Only 1 island on net (islands.len() < 2) -> Ok(0).
    let mut pour_single = pour.clone();
    pour_single.zones.retain(|z| z.layer == LayerId::TOP);
    let mut vs = Vec::new();
    assert_eq!(
        stitch_isolated_thermal_islands(&board, gnd, &pour_single, &ctx, &tracks, &mut vs, &cfg)
            .expect("single island"),
        0
    );

    // 4. With distractors (foreign via inside island, non-spanning blind via inside island,
    //    distant same-net via outside island), `stitch_isolated_thermal_islands` MUST still place 1 via!
    let mut v_distract = vec![
        Via::standard(
            sig,
            Point::mm(11.5, 10.0),
            board.rules.via_diameter,
            board.rules.via_drill,
            LayerId::TOP,
            LayerId::BOTTOM,
        ),
        Via::standard(
            gnd,
            Point::mm(14.5, 10.0),
            board.rules.via_diameter,
            board.rules.via_drill,
            LayerId::BOTTOM,
            LayerId::BOTTOM, // does NOT span TOP!
        ),
        Via::standard(
            gnd,
            Point::mm(3.0, 3.0),
            board.rules.via_diameter,
            board.rules.via_drill,
            LayerId::TOP,
            LayerId::BOTTOM, // outside isolated island bbox
        ),
    ];
    let placed =
        stitch_isolated_thermal_islands(&board, gnd, &pour, &ctx, &tracks, &mut v_distract, &cfg)
            .expect("phase c with distractors");
    assert_eq!(
        placed, 1,
        "distractor vias must not suppress Phase C stitch"
    );

    // 5. Re-running with the newly placed via touching the isolated island must skip it -> Ok(0).
    let placed_again =
        stitch_isolated_thermal_islands(&board, gnd, &pour, &ctx, &tracks, &mut v_distract, &cfg)
            .expect("phase c already stitched");
    assert_eq!(placed_again, 0, "already-stitched island must be skipped");

    // 6. When the ONLY live island is on the SAME layer (`other.layer == layer_iso`),
    //    Phase C must NOT stitch (cannot stitch a layer to itself).
    let mut pour_same_layer_only = pour.clone();
    pour_same_layer_only
        .zones
        .retain(|z| z.layer == LayerId::TOP);
    // Add a second TOP polygon (the outer live ring is already one, plus the inner isolated island = 2 polygons on TOP).
    assert!(
        pour_same_layer_only.zones[0].polygons.len() >= 2,
        "TOP zone should have >= 2 polygons"
    );
    let mut v_same = Vec::new();
    let placed_same = stitch_isolated_thermal_islands(
        &board,
        gnd,
        &pour_same_layer_only,
        &ctx,
        &tracks,
        &mut v_same,
        &cfg,
    )
    .expect("same-layer only");
    assert_eq!(placed_same, 0, "must not stitch against same-layer island");

    // 7. 3-layer board with EXACTLY 2 net islands (1 isolated TOP island + 1 live BOTTOM island):
    //    kills `board.layers.len() < 2` -> `>` and `islands.len() < 2` -> `==`/`<=`.
    let mut b3 = Board::builder("three_layer_iso", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(3);
    let g3 = b3.add_net("GND");
    b3.add_tht_pad(
        "G_MAIN3",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(g3),
    );
    let p_iso3 = b3.add_tht_pad(
        "G_ISO3",
        Point::mm(13.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(g3),
    );
    let board3 = b3.build();
    let ctx3 = PourContext::new(&board3).expect("ctx3");
    let iso_poly = rect_poly(10.5, 7.5, 15.5, 12.5);
    let bot_poly = rect_poly(1.0, 1.0, 19.0, 19.0);
    let pour_exact_two = PourResult {
        zones: vec![
            filled_zone(g3, LayerId(0), vec![iso_poly.clone()]),
            filled_zone(g3, LayerId(2), vec![bot_poly]),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: vec![crate::IsolatedThermalIsland {
            net: g3,
            layer: LayerId(0),
            pad: p_iso3,
            polygon: iso_poly,
        }],
    };
    let mut v3 = Vec::new();
    let placed3 =
        stitch_isolated_thermal_islands(&board3, g3, &pour_exact_two, &ctx3, &[], &mut v3, &cfg)
            .expect("3-layer exact 2 islands");
    assert_eq!(
        placed3, 1,
        "3-layer board with exactly 2 islands must place 1 via"
    );
}

#[test]
fn legal_via_region_handles_net_via_diameter_and_copper_graphics() {
    let mut b = Board::builder("lvr_net_cg", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let big = b.add_net("BIG");
    let mut board = b.build();
    board.rules.edge_clearance = Nm::from_um(500);
    board.rules.via_diameter = Nm::from_um(600); // board via_r = 300um -> edge margin = 800um
    board.rules.via_drill = Nm::from_um(300);
    // Net `big` has a much larger via diameter (2.0mm -> via_r = 1.0mm -> edge margin = 1.5mm).
    let big_net = board.nets.iter_mut().find(|n| n.id == big).unwrap();
    big_net.via_diameter = Some(Nm::from_mm(2.0));
    big_net.via_drill = Some(Nm::from_um(500));

    // Copper graphic polygon blocking [8..12, 8..12].
    board.copper_graphics.push(pcb_core::CopperGraphic {
        layer: LayerId::TOP,
        shape: pcb_core::CopperGraphicShape::Polygon(Polygon::from_rect(Rect::from_mm(
            8.0, 8.0, 12.0, 12.0,
        ))),
    });

    let ctx = PourContext::new(&board).expect("ctx");
    let dyn_idx = DynamicCopperIndex::new(&board, &[], &[]);

    // Edge strip [0.9..1.2, 5..15]: legal for default GND (edge_margin=0.8mm),
    // illegal for BIG (edge_margin=1.5mm).
    let edge_strip = vec![filled_polygon_to_int_shape(&rect_poly(0.9, 5.0, 1.2, 15.0)).unwrap()];
    let reg_gnd = legal_via_region_for_area(
        &board,
        gnd,
        &edge_strip,
        &ctx.via_substrate,
        &ctx.legality,
        &dyn_idx,
        &[],
        &[],
    )
    .expect("gnd edge");
    assert!(!reg_gnd.is_empty(), "default via should fit at x=0.9..1.2");

    let reg_big = legal_via_region_for_area(
        &board,
        big,
        &edge_strip,
        &ctx.via_substrate,
        &ctx.legality,
        &dyn_idx,
        &[],
        &[],
    )
    .expect("big edge");
    assert!(
        reg_big.is_empty(),
        "net-specific larger via must recompute edge substrate and reject x=0.9..1.2"
    );

    // Candidate area right inside the copper graphic polygon [9..11, 9..11] must be completely carved out.
    let cg_area = vec![filled_polygon_to_int_shape(&rect_poly(9.0, 9.0, 11.0, 11.0)).unwrap()];
    let reg_cg = legal_via_region_for_area(
        &board,
        gnd,
        &cg_area,
        &ctx.via_substrate,
        &ctx.legality,
        &dyn_idx,
        &[],
        &[],
    )
    .expect("cg area");
    assert!(
        reg_cg.is_empty(),
        "copper graphic polygon must be subtracted from legal via region"
    );
}
