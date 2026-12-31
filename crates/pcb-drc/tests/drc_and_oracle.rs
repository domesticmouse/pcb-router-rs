use pcb_core::connectivity::CONTACT_EPS_NM;
use pcb_core::distance::{
    pad_to_polygon_closest_nm, point_to_board_margin_closest_nm, point_to_keepout_closest_nm,
    point_to_pad_closest_nm, point_to_pad_distance_nm, point_to_polygon_closest_nm,
    point_to_segment_closest_nm, point_to_segment_distance_nm, polygon_overlaps_keepout_nm,
    polygon_to_board_margin_closest_nm, polygon_to_polygon_closest_nm,
    segment_to_board_margin_closest_nm, segment_to_keepout_closest_nm, segment_to_pad_closest_nm,
    segment_to_polygon_closest_nm, segment_to_segment_closest_nm,
};
use pcb_core::{
    Board, FilledPolygon, FilledZone, LayerId, LayerSet, NetId, Nm, PadIdentity, PadMaskSides,
    PadProperty, Point, Polygon, Rect, RoutingSolution, Track, Via, ViaInPadPolicy, ViaProtection,
};
use pcb_drc::connectivity::NetConnectivity;
use pcb_drc::{
    DrcReport, DrcViolation, RouteMetrics, Severity, ViaInPadReason, ViolationKind, check_drc,
    classify_stitching_vias,
};

const CLEARANCE_EPS_NM: f64 = 1.0;
const ZONE_KEEPOUT_EPS_NM: f64 = 10.0;

fn simple_two_net_board() -> (Board, NetId, NetId) {
    let mut b = Board::builder("two_net", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "A1",
        Point::mm(2.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(18.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "B1",
        Point::mm(10.0, 2.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    b.add_smd_circle_pad(
        "B2",
        Point::mm(10.0, 18.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    (b.build(), n1, n2)
}

#[test]
fn clean_via_bridge_passes_drc_and_connectivity() {
    let (board, n1, n2) = simple_two_net_board();
    let w = board.rules.trace_width;
    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 10.0),
                end: Point::mm(18.0, 10.0),
                width: w,
            },
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 2.0),
                end: Point::mm(10.0, 6.0),
                width: w,
            },
            Track {
                net: n2,
                layer: LayerId::BOTTOM,
                start: Point::mm(10.0, 6.0),
                end: Point::mm(10.0, 14.0),
                width: w,
            },
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 14.0),
                end: Point::mm(10.0, 18.0),
                width: w,
            },
        ],
        vias: vec![
            Via {
                net: n2,
                position: Point::mm(10.0, 6.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n2,
                position: Point::mm(10.0, 14.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };

    let report = check_drc(&board, &sol);
    assert!(
        report.is_clean(),
        "unexpected violations: {:?}",
        report.violations
    );
    assert_eq!(report.metrics.routed_nets, 2);
    assert_eq!(report.metrics.via_count, 2);
    assert!((report.metrics.total_wirelength_mm - 32.0).abs() < 1e-6);
}

#[test]
fn crossing_tracks_on_same_layer_trigger_clearance_violation() {
    let (board, n1, n2) = simple_two_net_board();
    let w = board.rules.trace_width;
    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 10.0),
                end: Point::mm(18.0, 10.0),
                width: w,
            },
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 2.0),
                end: Point::mm(10.0, 18.0),
                width: w,
            },
        ],
        vias: vec![],
        zones: vec![],
    };

    let report = check_drc(&board, &sol);
    assert!(!report.is_clean());
    assert!(
        report
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
    );
}

#[test]
fn keepout_and_unconnected_net_are_reported() {
    let mut b = Board::builder("ko", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(18.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_keepout("HOLE", Rect::from_mm(9.0, 3.0, 11.0, 7.0), LayerSet::All);
    let board = b.build();

    // Empty solution -> unconnected net
    let empty_report = check_drc(&board, &RoutingSolution::new());
    assert_eq!(empty_report.ratsnest.len(), 1);
    assert!(
        empty_report
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::UnconnectedNet { .. }))
    );

    // Straight track right through keepout -> Keepout violation
    let sol = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 5.0),
            end: Point::mm(18.0, 5.0),
            width: board.rules.trace_width,
        }],
        vias: vec![],
        zones: vec![],
    };
    let ko_report = check_drc(&board, &sol);
    assert!(
        ko_report
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::Keepout { .. }))
    );
}

#[test]
fn via_in_pad_respects_design_rule_flag() {
    let mut b = Board::builder("vip", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(17.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    let mut board = b.build();

    let sol = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId::BOTTOM,
            start: Point::mm(3.0, 5.0),
            end: Point::mm(17.0, 5.0),
            width: board.rules.trace_width,
        }],
        vias: vec![
            Via {
                net: n1,
                position: Point::mm(3.0, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(17.0, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };

    // Default ViaInPadPolicy::ThermalPadsOnly -> should report 2 PolicyDisallowed errors on regular SMD pads.
    let strict = check_drc(&board, &sol);
    assert_eq!(
        strict
            .violations
            .iter()
            .filter(|v| v.severity == Severity::Error
                && matches!(
                    v.kind,
                    ViolationKind::ViaInPad {
                        reason: ViaInPadReason::PolicyDisallowed,
                        ..
                    }
                ))
            .count(),
        2
    );

    // Enabling ViaInPadPolicy::AllowAll -> 0 errors (is_clean() == true), plus 2 VP-001 warnings!
    board.rules.via_in_pad = ViaInPadPolicy::AllowAll;
    let relaxed = check_drc(&board, &sol);
    assert!(
        relaxed.is_clean(),
        "unexpected errors: {:?}",
        relaxed.violations
    );
    assert_eq!(
        relaxed
            .violations
            .iter()
            .filter(|v| v.severity == Severity::Warning
                && matches!(
                    v.kind,
                    ViolationKind::ViaInPad {
                        reason: ViaInPadReason::SolderWickingRisk,
                        ..
                    }
                ))
            .count(),
        2
    );
}

#[test]
fn vp001_truth_table_covers_all_policies_protections_and_buried_vias() {
    // 4-layer board so we can test outer-layer SMD pads, bottom-layer SMD pads, and inner-layer buried vias.
    let mut b = Board::builder("vp001_matrix", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(4);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let b_net = b.add_net("BURIED");

    // Pad 0: Explicit PadProperty::Heatsink Exposed Thermal Pad on F.Cu
    b.add_smd_rect_pad(
        "QFN.EP",
        Point::mm(5.0, 10.0),
        Nm::from_mm(4.0),
        Nm::from_mm(4.0),
        LayerId(0),
        Some(gnd),
    );
    // Pad 1: Regular SMD pad on F.Cu with open F.Mask (default)
    b.add_smd_rect_pad(
        "U1.1",
        Point::mm(15.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(sig),
    );
    // Pad 2: Regular SMD pad on F.Cu with NO solder mask opening (closed mask)
    b.add_smd_rect_pad(
        "U1.2",
        Point::mm(22.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(sig),
    );
    // Pad 3: Inner-layer SMD pad on In1.Cu (for buried-via exemption check)
    b.add_smd_rect_pad(
        "IN.1",
        Point::mm(30.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(1.2),
        LayerId(1),
        Some(b_net),
    );

    let mut board = b.build();
    board.rules.allow_blind_buried_vias = true;
    board.pads[0].property = PadProperty::Heatsink;
    board.pads[2].mask_layers = PadMaskSides {
        front: false,
        back: false,
    };
    board.pads[1].identity = Some(PadIdentity {
        refdes: "U1".into(),
        number: "1".into(),
        dnp_or_board_only: false,
    });

    let filled_capped = ViaProtection {
        tented_front: true,
        tented_back: true,
        filled: true,
        capped: true,
    };
    let untented_front = ViaProtection {
        tented_front: false,
        tented_back: true,
        filled: false,
        capped: false,
    };
    let tented_unfilled = ViaProtection::default();

    let mk_via = |net: NetId, pos: Point, lo: u8, hi: u8, protection: Option<ViaProtection>| {
        let mut v = Via::standard(
            net,
            pos,
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId(lo),
            LayerId(hi),
        );
        v.protection = protection;
        v
    };

    // Helper: check a single via on a given policy + board default protection.
    let eval =
        |board: &mut Board, policy: ViaInPadPolicy, via: Via| -> Vec<(Severity, ViaInPadReason)> {
            board.rules.via_in_pad = policy;
            let sol = RoutingSolution {
                tracks: vec![],
                vias: vec![via],
                zones: vec![],
            };
            check_drc(board, &sol)
                .violations
                .into_iter()
                .filter_map(|v| match v.kind {
                    ViolationKind::ViaInPad { reason, .. } => Some((v.severity, reason)),
                    _ => None,
                })
                .collect()
        };

    // 1. Exposed Thermal Pad: Disallow -> Error; ThermalPadsOnly / AllowFilledAndCapped / AllowAll -> empty (0 errors, 0 warnings).
    let thermal_via = mk_via(gnd, Point::mm(5.0, 10.0), 0, 3, Some(untented_front));
    assert_eq!(
        eval(&mut board, ViaInPadPolicy::Disallow, thermal_via.clone()),
        vec![(Severity::Error, ViaInPadReason::PolicyDisallowed)]
    );
    assert!(
        eval(
            &mut board,
            ViaInPadPolicy::ThermalPadsOnly,
            thermal_via.clone()
        )
        .is_empty()
    );
    assert!(
        eval(
            &mut board,
            ViaInPadPolicy::AllowFilledAndCapped,
            thermal_via.clone()
        )
        .is_empty()
    );
    assert!(eval(&mut board, ViaInPadPolicy::AllowAll, thermal_via).is_empty());

    // 2. Regular open-mask SMD pad (U1.1):
    let reg_tented = mk_via(sig, Point::mm(15.0, 10.0), 0, 3, Some(tented_unfilled));
    let reg_fc = mk_via(sig, Point::mm(15.0, 10.0), 0, 3, Some(filled_capped));
    assert_eq!(
        eval(&mut board, ViaInPadPolicy::Disallow, reg_fc.clone()),
        vec![(Severity::Error, ViaInPadReason::PolicyDisallowed)]
    );
    assert_eq!(
        eval(&mut board, ViaInPadPolicy::ThermalPadsOnly, reg_fc.clone()),
        vec![(Severity::Error, ViaInPadReason::PolicyDisallowed)]
    );
    assert_eq!(
        eval(
            &mut board,
            ViaInPadPolicy::AllowFilledAndCapped,
            reg_tented.clone()
        ),
        vec![(Severity::Error, ViaInPadReason::PolicyDisallowed)]
    );
    assert!(
        eval(
            &mut board,
            ViaInPadPolicy::AllowFilledAndCapped,
            reg_fc.clone()
        )
        .is_empty()
    );
    // Under AllowAll: filled+capped -> 0 warnings; tented+open-mask -> SolderWickingRisk warning!
    assert!(eval(&mut board, ViaInPadPolicy::AllowAll, reg_fc).is_empty());
    assert_eq!(
        eval(&mut board, ViaInPadPolicy::AllowAll, reg_tented),
        vec![(Severity::Warning, ViaInPadReason::SolderWickingRisk)]
    );

    // 3. Regular closed-mask SMD pad (U1.2) under AllowAll:
    //    - tented on both outer sides -> 0 warnings
    //    - untented on front -> SolderWickingRisk warning
    let closed_tented = mk_via(sig, Point::mm(22.0, 10.0), 0, 3, Some(tented_unfilled));
    let closed_untented = mk_via(sig, Point::mm(22.0, 10.0), 0, 3, Some(untented_front));
    assert!(eval(&mut board, ViaInPadPolicy::AllowAll, closed_tented).is_empty());
    assert_eq!(
        eval(&mut board, ViaInPadPolicy::AllowAll, closed_untented),
        vec![(Severity::Warning, ViaInPadReason::SolderWickingRisk)]
    );

    // 4. Inner-only buried via (In1.Cu..In2.Cu) inside inner SMD pad under AllowAll -> exempt from warning even if untented!
    let buried_untented = mk_via(b_net, Point::mm(30.0, 10.0), 1, 2, Some(untented_front));
    assert!(eval(&mut board, ViaInPadPolicy::AllowAll, buried_untented).is_empty());
}

#[test]
fn via_geometry_and_same_net_drill_overlap_are_reported() {
    let mut b = Board::builder("via_checks", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(18.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 5.0),
            end: Point::mm(18.0, 5.0),
            width: board.rules.trace_width,
        }],
        vias: vec![
            // Undersized via
            Via {
                net: n1,
                position: Point::mm(8.0, 5.0),
                diameter: Nm::from_um(400),
                drill: Nm::from_um(300),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Two same-net vias with overlapping drill holes
            Via {
                net: n1,
                position: Point::mm(12.0, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(12.1, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };

    let report = check_drc(&board, &sol);
    assert!(
        report
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ViaGeometry { .. }))
    );
    assert!(
        report
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
    );
}

#[test]
fn filled_copper_zone_connects_pads_and_vias() {
    let mut b = Board::builder("gnd_pour", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let gnd = b.add_net("GND");
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(17.0, 5.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::BOTTOM,
            kind: pcb_core::FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                1.0, 1.0, 19.0, 9.0,
            )))],
        }],
    };

    let report = check_drc(&board, &sol);
    assert!(report.is_clean(), "unexpected: {:?}", report.violations);
    assert_eq!(report.metrics.routed_nets, 1);
}

#[test]
fn same_net_via_to_tht_drill_overlap_ignores_allow_via_in_pad_and_layer_span() {
    let mut b = Board::builder("tht_drill", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
    let n1 = b.add_net("N1");
    // Partial-layer drilled pad (copper only on L0 with tiny 0.1mm diameter, drill = 2.0mm -> radius 1.0mm).
    // Unexpanded copper AABB + via AABB + max_clr = 0.05 + 0.30 + 0.20 = 0.55mm < 1.0mm center_dist,
    // so removing the drill-expanded AABB union in `check_drc` would falsely skip this collision.
    b.add_pad(
        "THT1",
        Point::mm(5.0, 5.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(0.1),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(2.0))),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(15.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1),
    );
    let mut board = b.build();
    board.rules.via_in_pad = ViaInPadPolicy::AllowAll;
    board.rules.allow_blind_buried_vias = true;

    // Blind via on L2..=L3 (disjoint from pad.layers = L0) at center_dist = 1.0mm < 0.15 + 1.0 = 1.15mm.
    let sol_overlap = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(5.0, 5.0),
            end: Point::mm(15.0, 5.0),
            width: board.rules.trace_width,
        }],
        vias: vec![Via {
            net: n1,
            position: Point::mm(6.0, 5.0),
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill, // 0.3mm -> radius 0.15mm
            start_layer: LayerId(2),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![],
    };

    let report = check_drc(&board, &sol_overlap);
    let overlaps: Vec<_> = report
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
        .collect();
    assert_eq!(overlaps.len(), 1, "violations: {:?}", report.violations);
    assert_eq!(overlaps[0].location, Point::mm(5.5, 5.0));
    assert_eq!(
        overlaps[0].kind,
        ViolationKind::DrillOverlap {
            item_a: format!("via#0({n1})"),
            item_b: "pad(THT1)".to_string(),
            actual_nm: Nm::from_mm(1.0).0,
            required_nm: Nm::from_mm(1.15).0,
        }
    );

    // Via just outside THT drill radius (0.6mm >= 0.55mm) passes even when allow_via_in_pad=false
    // and even if copper annular ring overlaps a wider THT pad (ViaInPad applies only to SMD).
    let mut b2 = Board::builder("tht_annular_ok", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n2 = b2.add_net("N2");
    b2.add_tht_pad(
        "THT_WIDE",
        Point::mm(5.0, 5.0),
        Nm::from_mm(2.0),
        Nm::from_mm(0.8),
        Some(n2),
    );
    b2.add_smd_circle_pad(
        "P2",
        Point::mm(15.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    let board2 = b2.build();
    assert_eq!(board2.rules.via_in_pad, ViaInPadPolicy::ThermalPadsOnly);
    let sol_clean = RoutingSolution {
        tracks: vec![Track {
            net: n2,
            layer: LayerId::TOP,
            start: Point::mm(5.0, 5.0),
            end: Point::mm(15.0, 5.0),
            width: board2.rules.trace_width,
        }],
        vias: vec![Via {
            net: n2,
            position: Point::mm(5.6, 5.0), // 0.6mm >= 0.55mm drill sep, inside 1.0mm THT copper radius
            diameter: board2.rules.via_diameter,
            drill: board2.rules.via_drill,
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![],
    };
    let report_clean = check_drc(&board2, &sol_clean);
    assert!(
        report_clean.is_clean(),
        "unexpected: {:?}",
        report_clean.violations
    );
}

#[test]
fn foreign_partial_layer_tht_reports_clearance_without_double_reporting_drill_overlap() {
    let mut b = Board::builder("foreign_tht", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "A1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(18.0, 2.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1),
    );
    // Foreign THT pad whose copper only exists on L0 and L3 (non-functional inner pads omitted).
    b.add_pad(
        "F_THT",
        Point::mm(10.0, 5.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.4),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        Some(n2),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    let mut board = b.build();
    board.rules.allow_blind_buried_vias = true;

    // Case 1: Buried via on L1..=L2 (no shared flashed copper layer with F_THT) piercing F_THT's
    // drill barrel -> unified Clearance on L1, zero DrillOverlap.
    let sol_buried = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(2.0, 2.0),
            end: Point::mm(18.0, 2.0),
            width: board.rules.trace_width,
        }],
        vias: vec![Via {
            net: n1,
            position: Point::mm(10.2, 5.0),
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId(1),
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![],
    };
    let rep_buried = check_drc(&board, &sol_buried);
    let via_pad_drill = rep_buried
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
        .count();
    let via_pad_clr: Vec<_> = rep_buried
        .violations
        .iter()
        .filter(|v| {
            matches!(
                &v.kind,
                ViolationKind::Clearance { item_a, item_b, layer, .. }
                    if item_a.starts_with("via#") && item_b == "pad(F_THT)" && *layer == LayerId(1)
            )
        })
        .collect();
    assert_eq!(
        via_pad_clr.len(),
        1,
        "expected Clearance on L1 for foreign buried via vs unflashed barrel, violations: {:?}",
        rep_buried.violations
    );
    assert_eq!(
        via_pad_drill, 1,
        "generalized DrillOverlap must fire for physically intersecting foreign Via <-> Pad barrels (ADR 0019): {:?}",
        rep_buried.violations
    );

    // Case 2: Through via on L0..=L3 (shares L0 and L3 with F_THT) -> Clearance on L0 only,
    // no double-reporting.
    let sol_through = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(2.0, 2.0),
            end: Point::mm(18.0, 2.0),
            width: board.rules.trace_width,
        }],
        vias: vec![Via {
            net: n1,
            position: Point::mm(10.2, 5.0),
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![],
    };
    let rep_through = check_drc(&board, &sol_through);
    let through_drill = rep_through
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
        .count();
    let through_clr = rep_through
        .violations
        .iter()
        .filter(|v| {
            matches!(
                &v.kind,
                ViolationKind::Clearance { item_a, item_b, layer, .. }
                    if item_a.starts_with("via#") && item_b == "pad(F_THT)" && *layer == LayerId(0)
            )
        })
        .count();
    assert_eq!(through_clr, 1, "violations: {:?}", rep_through.violations);
    assert_eq!(
        through_drill, 1,
        "generalized DrillOverlap must fire for physically intersecting foreign through-via <-> THT barrels (ADR 0019)"
    );

    // Case 3: Unconnected drilled pad (`net: None`) with no copper layers -> unified Clearance
    // without DrillOverlap.
    let mut b3 = Board::builder("unconnected_npth", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n3 = b3.add_net("N3");
    b3.add_smd_circle_pad(
        "U1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n3),
    );
    b3.add_smd_circle_pad(
        "U2",
        Point::mm(18.0, 2.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n3),
    );
    b3.add_pad(
        "NPTH1",
        Point::mm(10.0, 5.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        LayerSet::Some(vec![]),
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
    );
    let board3 = b3.build();
    let sol_npth = RoutingSolution {
        tracks: vec![Track {
            net: n3,
            layer: LayerId::TOP,
            start: Point::mm(2.0, 2.0),
            end: Point::mm(18.0, 2.0),
            width: board3.rules.trace_width,
        }],
        vias: vec![Via {
            net: n3,
            position: Point::mm(10.3, 5.0),
            diameter: board3.rules.via_diameter,
            drill: board3.rules.via_drill,
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![],
    };
    let rep_npth = check_drc(&board3, &sol_npth);
    let npth_clr = rep_npth
        .violations
        .iter()
        .filter(|v| {
            matches!(
                &v.kind,
                ViolationKind::Clearance { item_a, item_b, layer, .. }
                    if item_a.starts_with("via#") && item_b == "pad(NPTH1)" && *layer == LayerId::TOP
            )
        })
        .count();
    let npth_drill = rep_npth
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
        .count();
    assert_eq!(npth_clr, 1, "violations: {:?}", rep_npth.violations);
    assert_eq!(
        npth_drill, 1,
        "generalized DrillOverlap must fire for physically intersecting Via <-> NPTH barrels (ADR 0019): {:?}",
        rep_npth.violations
    );
}

#[test]
fn blind_buried_via_drill_overlap_uses_via_span_overlap() {
    let mut b = Board::builder("blind_vias", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(18.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1),
    );
    let mut board = b.build();
    board.rules.allow_blind_buried_vias = true;

    // Disjoint spans L0..=L1 and L2..=L3 at identical XY -> ALLOWED.
    let sol_disjoint = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(2.0, 5.0),
            end: Point::mm(18.0, 5.0),
            width: board.rules.trace_width,
        }],
        vias: vec![
            Via {
                net: n1,
                position: Point::mm(10.0, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(10.0, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(2),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };
    let rep_disjoint = check_drc(&board, &sol_disjoint);
    assert!(
        rep_disjoint.is_clean(),
        "disjoint blind/buried vias should be allowed: {:?}",
        rep_disjoint.violations
    );

    // Boundary-layer sharing L0..=L1 and L1..=L2 at overlapping XY -> DISALLOWED.
    let sol_boundary = RoutingSolution {
        tracks: sol_disjoint.tracks,
        vias: vec![
            Via {
                net: n1,
                position: Point::mm(10.0, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(10.1, 5.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };
    let rep_boundary = check_drc(&board, &sol_boundary);
    assert_eq!(
        rep_boundary
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
            .count(),
        1,
        "boundary-sharing vias must trigger DrillOverlap: {:?}",
        rep_boundary.violations
    );
}

#[test]
fn directly_touching_same_net_pads_form_electrical_contact() {
    // 1. Unrotated split thermal pads touching within 10 nm -> connected with 0 tracks.
    let mut b = Board::builder("touching_pads", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("THERM");
    b.add_pad(
        "T1",
        Point::mm(5.0, 5.0),
        pcb_core::PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(n1),
        None,
    );
    // Edge-to-edge gap = 10 nm (x=6.0mm vs x=6.0mm + 10nm)
    b.add_pad(
        "T2",
        Point::nm(Nm::from_mm(7.0).0 + 10, Nm::from_mm(5.0).0),
        pcb_core::PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(n1),
        None,
    );
    let board = b.build();
    let report = check_drc(&board, &RoutingSolution::new());
    assert!(report.is_clean(), "unexpected: {:?}", report.violations);
    assert_eq!(report.metrics.routed_nets, 1);

    // 2. Rotated 45° touching pads -> connected with 0 tracks.
    let mut b_rot = Board::builder("rot_touching", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n_rot = b_rot.add_net("ROT");
    let step = (2.0_f64.sqrt() * 1_000_000.0).round() as i64; // 2mm diagonal spacing along +45°
    b_rot.add_pad(
        "R1",
        Point::mm(5.0, 5.0),
        pcb_core::PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        45_000,
        LayerSet::Single(LayerId::TOP),
        Some(n_rot),
        None,
    );
    b_rot.add_pad(
        "R2",
        Point::nm(Nm::from_mm(5.0).0 + step, Nm::from_mm(5.0).0 + step),
        pcb_core::PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        45_000,
        LayerSet::Single(LayerId::TOP),
        Some(n_rot),
        None,
    );
    let rep_rot = check_drc(&b_rot.build(), &RoutingSolution::new());
    assert!(rep_rot.is_clean(), "unexpected: {:?}", rep_rot.violations);

    // 3. Same XY but different layers (TOP vs BOTTOM) -> NOT connected.
    let mut b_diff = Board::builder("diff_layer_pads", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n_diff = b_diff.add_net("DIFF");
    b_diff.add_smd_circle_pad(
        "D1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(2.0),
        LayerId::TOP,
        Some(n_diff),
    );
    b_diff.add_smd_circle_pad(
        "D2",
        Point::mm(5.0, 5.0),
        Nm::from_mm(2.0),
        LayerId::BOTTOM,
        Some(n_diff),
    );
    let rep_diff = check_drc(&b_diff.build(), &RoutingSolution::new());
    assert!(
        rep_diff
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::UnconnectedNet { .. }))
    );

    // 4. Gap > 10 nm (15 nm) on same layer -> NOT connected.
    let mut b_gap = Board::builder("gap_pads", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n_gap = b_gap.add_net("GAP");
    b_gap.add_smd_circle_pad(
        "G1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(2.0),
        LayerId::TOP,
        Some(n_gap),
    );
    b_gap.add_smd_circle_pad(
        "G2",
        Point::nm(Nm::from_mm(7.0).0 + 15, Nm::from_mm(5.0).0),
        Nm::from_mm(2.0),
        LayerId::TOP,
        Some(n_gap),
    );
    let rep_gap = check_drc(&b_gap.build(), &RoutingSolution::new());
    assert!(
        rep_gap
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::UnconnectedNet { .. }))
    );
}

// -----------------------------------------------------------------------
// Brute-force oracle & 1:1 parity verification suite (#16 / #35)
// -----------------------------------------------------------------------

/// Independent unindexed brute-force connectivity oracle (no `NetIndex`,
/// no `AabbTree`, no `IndexedPolygon`).
fn brute_force_check_connectivity(
    board: &Board,
    solution: &RoutingSolution,
) -> (Vec<NetConnectivity>, Vec<DrcViolation>) {
    use pcb_core::distance::{
        pad_to_pad_distance_nm, point_to_pad_distance_nm, point_to_polygon_distance_nm,
        point_to_segment_distance_nm, polygon_to_polygon_distance_nm, segment_to_pad_distance_nm,
        segment_to_polygon_distance_nm, segment_to_segment_distance_nm,
    };

    const CONTACT_EPS_NM: f64 = 10.0;
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut results = Vec::new();
    let mut dead_violations: Vec<(usize, usize, DrcViolation)> = Vec::new();

    for net in &board.nets {
        let pads: Vec<&pcb_core::Pad> = board.pads_on_net(net.id).collect();
        let mut zone_polys: Vec<(
            usize,
            usize,
            LayerId,
            pcb_core::FilledZoneKind,
            &FilledPolygon,
        )> = Vec::new();
        for (zi, fz) in solution.zones.iter().enumerate() {
            if fz.net == net.id && layer_ids.contains(&fz.layer) {
                for (pi, poly) in fz.polygons.iter().enumerate() {
                    if poly.is_valid() {
                        zone_polys.push((zi, pi, fz.layer, fz.kind, poly));
                    }
                }
            }
        }
        let has_pour = zone_polys
            .iter()
            .any(|z| z.3 == pcb_core::FilledZoneKind::Pour);
        if pads.len() < 2 && !(pads.len() == 1 && has_pour) {
            continue;
        }
        let tracks: Vec<&Track> = solution.tracks.iter().filter(|t| t.net == net.id).collect();
        let vias: Vec<&Via> = solution.vias.iter().filter(|v| v.net == net.id).collect();

        let p_off = 0usize;
        let t_off = pads.len();
        let v_off = t_off + tracks.len();
        let z_off = v_off + vias.len();
        let total = z_off + zone_polys.len();
        let mut parent: Vec<usize> = (0..total).collect();
        let find = |parent: &mut [usize], mut x: usize| -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        };
        let union = |parent: &mut [usize], a: usize, b: usize| {
            let ra = find(parent, a);
            let rb = find(parent, b);
            if ra != rb {
                parent[ra] = rb;
            }
        };

        for (pi, pad) in pads.iter().enumerate() {
            for (pj, other) in pads.iter().enumerate().skip(pi + 1) {
                if layer_ids
                    .iter()
                    .any(|&l| pad.layers.contains(l) && other.layers.contains(l))
                    && pad_to_pad_distance_nm(pad, other) <= CONTACT_EPS_NM
                {
                    union(&mut parent, p_off + pi, p_off + pj);
                }
            }
            for (ti, track) in tracks.iter().enumerate() {
                if pad.layers.contains(track.layer)
                    && segment_to_pad_distance_nm(track.segment(), pad)
                        <= track.width.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, p_off + pi, t_off + ti);
                }
            }
            for (vi, via) in vias.iter().enumerate() {
                if layer_ids
                    .iter()
                    .any(|&l| pad.layers.contains(l) && via.spans_layer(l))
                    && point_to_pad_distance_nm(via.position, pad)
                        <= via.diameter.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, p_off + pi, v_off + vi);
                }
            }
            for (zi, &(_, _, zlayer, _, zpoly)) in zone_polys.iter().enumerate() {
                if pad.layers.contains(zlayer)
                    && (zpoly.outer.contains_point(pad.position)
                        || zpoly
                            .outer
                            .edges()
                            .any(|e| segment_to_pad_distance_nm(e, pad) <= CONTACT_EPS_NM))
                {
                    union(&mut parent, p_off + pi, z_off + zi);
                }
            }
        }

        for (i, ta) in tracks.iter().enumerate() {
            for (j, tb) in tracks.iter().enumerate().skip(i + 1) {
                if ta.layer == tb.layer
                    && segment_to_segment_distance_nm(ta.segment(), tb.segment())
                        <= ta.width.half_f64() + tb.width.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, t_off + i, t_off + j);
                }
            }
            for (vi, via) in vias.iter().enumerate() {
                if via.spans_layer(ta.layer)
                    && point_to_segment_distance_nm(via.position, ta.segment())
                        <= ta.width.half_f64() + via.diameter.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, t_off + i, v_off + vi);
                }
            }
            for (zi, &(_, _, zlayer, _, zpoly)) in zone_polys.iter().enumerate() {
                if ta.layer == zlayer
                    && segment_to_polygon_distance_nm(ta.segment(), &zpoly.outer)
                        <= ta.width.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, t_off + i, z_off + zi);
                }
            }
        }

        for (i, va) in vias.iter().enumerate() {
            for (j, vb) in vias.iter().enumerate().skip(i + 1) {
                if layer_ids
                    .iter()
                    .any(|&l| va.spans_layer(l) && vb.spans_layer(l))
                    && va.position.distance_nm(vb.position)
                        <= va.diameter.half_f64() + vb.diameter.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, v_off + i, v_off + j);
                }
            }
            for (zi, &(_, _, zlayer, _, zpoly)) in zone_polys.iter().enumerate() {
                if va.spans_layer(zlayer)
                    && point_to_polygon_distance_nm(va.position, &zpoly.outer)
                        <= va.diameter.half_f64() + CONTACT_EPS_NM
                {
                    union(&mut parent, v_off + i, z_off + zi);
                }
            }
        }

        for (zi, &(_, _, layer_a, _, poly_a)) in zone_polys.iter().enumerate() {
            for (zj, &(_, _, layer_b, _, poly_b)) in zone_polys.iter().enumerate().skip(zi + 1) {
                if layer_a == layer_b
                    && polygon_to_polygon_distance_nm(&poly_a.outer, &poly_b.outer)
                        <= CONTACT_EPS_NM
                {
                    union(&mut parent, z_off + zi, z_off + zj);
                }
            }
        }

        let mut comp_roots: Vec<usize> = Vec::new();
        let mut pad_comp: Vec<usize> = Vec::with_capacity(pads.len());
        for pi in 0..pads.len() {
            let root = find(&mut parent, p_off + pi);
            let cid = match comp_roots.iter().position(|&r| r == root) {
                Some(idx) => idx,
                None => {
                    comp_roots.push(root);
                    comp_roots.len() - 1
                }
            };
            pad_comp.push(cid);
        }

        for (zi, &(zone_idx, poly_idx, zlayer, zkind, zpoly)) in zone_polys.iter().enumerate() {
            if zkind != pcb_core::FilledZoneKind::Pour {
                continue;
            }
            let root = find(&mut parent, z_off + zi);
            if !comp_roots.contains(&root) {
                let area_nm2 = zpoly.area_nm2();
                let mut severity = Severity::Error;
                for zo in &board.zones {
                    if zo.layer == zlayer
                        && zo.net == net.id
                        && polygon_to_polygon_distance_nm(&zpoly.outer, &zo.outline)
                            <= CONTACT_EPS_NM
                    {
                        let permitted = match zo.island_removal {
                            pcb_core::IslandRemoval::Always => false,
                            pcb_core::IslandRemoval::Never => true,
                            pcb_core::IslandRemoval::MinArea(min) => area_nm2 >= min,
                        };
                        if permitted {
                            severity = Severity::Warning;
                            break;
                        }
                    }
                }
                let bbox = zpoly.bbox().unwrap_or_default();
                let center = bbox.center();
                let location = if zpoly.contains_point(center) {
                    center
                } else {
                    zpoly.outer.vertices.first().copied().unwrap_or(center)
                };
                let label = format!("zone#{zone_idx}[{poly_idx}]({})", net.id);
                let area_mm2 = area_nm2 as f64 / 1e12;
                dead_violations.push((
                    zone_idx,
                    poly_idx,
                    DrcViolation {
                        severity,
                        kind: ViolationKind::DeadCopperIsland {
                            net: net.id,
                            layer: zlayer,
                            item: label.clone(),
                            area_nm2,
                        },
                        location,
                        message: format!(
                            "{label} on {zlayer} is dead copper ({area_mm2:.3} mm^2, no path to any same-net pad)"
                        ),
                    },
                ));
            }
        }

        if pads.len() < 2 {
            continue;
        }

        let comp_count = comp_roots.len();
        let mut missing_links = Vec::new();
        if comp_count > 1 {
            let mut in_tree = vec![false; comp_count];
            in_tree[0] = true;
            for _ in 1..comp_count {
                let mut best_d = f64::INFINITY;
                let mut best_pair = (Point::default(), Point::default());
                let mut best_comp = 0;
                for (i, pad_a) in pads.iter().enumerate() {
                    if !in_tree[pad_comp[i]] {
                        continue;
                    }
                    for (j, pad_b) in pads.iter().enumerate() {
                        if in_tree[pad_comp[j]] {
                            continue;
                        }
                        let d = pad_a.position.distance_nm(pad_b.position);
                        if d < best_d {
                            best_d = d;
                            best_pair = (pad_a.position, pad_b.position);
                            best_comp = pad_comp[j];
                        }
                    }
                }
                in_tree[best_comp] = true;
                missing_links.push(best_pair);
            }
        }

        results.push(NetConnectivity {
            net: net.id,
            net_name: net.name.clone(),
            total_pads: pads.len(),
            component_count: comp_count,
            missing_links,
        });
    }
    dead_violations.sort_unstable_by_key(|(zi, pi, _)| (*zi, *pi));
    (
        results,
        dead_violations.into_iter().map(|(_, _, v)| v).collect(),
    )
}

/// Independent unindexed brute-force DRC oracle (no `NetIndex`, no `AabbTree`,
/// no `IndexedPolygon`), excluding invalid-layer tracks/vias from phases 3–6.
fn brute_force_check_drc(board: &Board, solution: &RoutingSolution) -> DrcReport {
    let mut violations = Vec::new();
    let valid_layers: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut track_valid = vec![false; solution.tracks.len()];
    let mut via_valid = vec![false; solution.vias.len()];

    // 1. Tracks
    for (ti, track) in solution.tracks.iter().enumerate() {
        let label = format!("track#{ti}({})", track.net);
        if !valid_layers.contains(&track.layer) {
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::InvalidLayer {
                    layer: track.layer,
                    item: label.clone(),
                },
                location: track.start,
                message: format!("{label} references non-existent layer {}", track.layer),
            });
            continue;
        }
        track_valid[ti] = true;

        let min_width = board.effective_min_trace_width(track.net);
        if track.width <= Nm::ZERO || track.width < min_width {
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::TrackWidthTooSmall {
                    actual_nm: track.width.0,
                    required_nm: min_width.0,
                    layer: track.layer,
                    item: label.clone(),
                },
                location: track.start,
                message: format!("{label} width {} < required {}", track.width, min_width),
            });
        }

        let margin = segment_to_board_margin_closest_nm(track.segment(), board);
        let copper_margin = margin.margin_nm - track.width.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::BoardEdge {
                    actual_nm: copper_margin.round() as i64,
                    required_nm: req_edge,
                    layer: track.layer,
                    item: label.clone(),
                },
                location: margin.boundary_point,
                message: format!(
                    "{label} edge margin {:.3}mm < required {:.3}mm",
                    copper_margin / 1e6,
                    req_edge as f64 / 1e6
                ),
            });
        }

        for ko in &board.keepouts {
            if !ko.restrictions.tracks || !ko.layers.contains(track.layer) {
                continue;
            }
            let cp = segment_to_keepout_closest_nm(track.segment(), ko);
            if cp.distance_nm + CLEARANCE_EPS_NM < track.width.half_f64() {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Keepout {
                        layer: track.layer,
                        keepout: ko.name.clone(),
                        item: label.clone(),
                    },
                    location: cp.midpoint(),
                    message: format!("{label} violates keepout '{}'", ko.name),
                });
            }
        }
    }

    // 2. Vias
    let top_layer = board.top_layer();
    let bottom_layer = board.bottom_layer();

    for (vi, via) in solution.vias.iter().enumerate() {
        let label = format!("via#{vi}({})", via.net);
        let start_invalid = !valid_layers.contains(&via.start_layer);
        let end_invalid = !valid_layers.contains(&via.end_layer);
        if start_invalid || end_invalid {
            let invalid_layer = if start_invalid {
                via.start_layer
            } else {
                via.end_layer
            };
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::InvalidLayer {
                    layer: invalid_layer,
                    item: label.clone(),
                },
                location: via.position,
                message: format!(
                    "{label} spans invalid layers {}..={}",
                    via.start_layer, via.end_layer
                ),
            });
            continue;
        }
        via_valid[vi] = true;

        let min_via_diam = board.rules.effective_min_via_diameter();
        let min_via_drill = board.rules.effective_min_via_drill();
        let min_annular = board.rules.effective_min_via_annular_ring().0;
        let actual_annular = (via.diameter.0 - via.drill.0) / 2;
        if via.diameter < min_via_diam
            || via.drill < min_via_drill
            || via.drill >= via.diameter
            || actual_annular < min_annular
        {
            let reason = format!(
                "diameter {} / drill {} violates rules (min diam {}, min drill {}, min annular {:.3}mm)",
                via.diameter,
                via.drill,
                min_via_diam,
                min_via_drill,
                min_annular as f64 / 1e6
            );
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::ViaGeometry {
                    item: label.clone(),
                    reason: reason.clone(),
                },
                location: via.position,
                message: format!("{label}: {reason}"),
            });
        }

        if let (Some(top), Some(bottom)) = (top_layer, bottom_layer) {
            let lo = via.start_layer.min(via.end_layer);
            let hi = via.start_layer.max(via.end_layer);
            let span_reason = if board.layers.len() >= 2 && via.start_layer == via.end_layer {
                Some(format!(
                    "degenerate same-layer via span {lo}..={hi} on {}-layer board",
                    board.layers.len()
                ))
            } else if !board.rules.allow_blind_buried_vias && !via.is_through(top, bottom) {
                Some(format!(
                    "blind/buried via span {lo}..={hi} requires through-via span {top}..={bottom} (allow_blind_buried_vias=false)"
                ))
            } else {
                None
            };
            if let Some(reason) = span_reason {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::ViaGeometry {
                        item: label.clone(),
                        reason: reason.clone(),
                    },
                    location: via.position,
                    message: format!("{label}: {reason}"),
                });
            }
        }

        let margin = point_to_board_margin_closest_nm(via.position, board);
        let copper_margin = margin.margin_nm - via.diameter.half_f64();
        let req_edge = board.rules.edge_clearance.0;
        if copper_margin + CLEARANCE_EPS_NM < req_edge as f64 {
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::BoardEdge {
                    actual_nm: copper_margin.round() as i64,
                    required_nm: req_edge,
                    layer: via.start_layer,
                    item: label.clone(),
                },
                location: margin.boundary_point,
                message: format!(
                    "{label} edge margin {:.3}mm < required {:.3}mm",
                    copper_margin / 1e6,
                    req_edge as f64 / 1e6
                ),
            });
        }

        for ko in &board.keepouts {
            if !ko.restrictions.vias {
                continue;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && ko.layers.contains(l))
            {
                let cp = point_to_keepout_closest_nm(via.position, ko);
                if cp.distance_nm + CLEARANCE_EPS_NM < via.diameter.half_f64() {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Keepout {
                            layer: shared_layer,
                            keepout: ko.name.clone(),
                            item: label.clone(),
                        },
                        location: cp.midpoint(),
                        message: format!("{label} violates keepout '{}'", ko.name),
                    });
                }
            }
        }
    }

    // 3. Track-to-Track
    for (i, ta) in solution.tracks.iter().enumerate() {
        if !track_valid[i] {
            continue;
        }
        for (j, tb) in solution.tracks.iter().enumerate().skip(i + 1) {
            if !track_valid[j] || ta.net == tb.net || ta.layer != tb.layer {
                continue;
            }
            let req = board.effective_clearance(Some(ta.net), Some(tb.net)).0 as f64;
            let cp = segment_to_segment_closest_nm(ta.segment(), tb.segment());
            let actual = cp.distance_nm - ta.width.half_f64() - tb.width.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual.round() as i64,
                        required_nm: req.round() as i64,
                        layer: ta.layer,
                        item_a: format!("track#{i}({})", ta.net),
                        item_b: format!("track#{j}({})", tb.net),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "track#{i}({}) / track#{j}({}) clearance {:.3}mm < {:.3}mm on {}",
                        ta.net,
                        tb.net,
                        actual / 1e6,
                        req / 1e6,
                        ta.layer
                    ),
                });
            }
        }
    }

    // 4. Track-to-Pad
    let min_hole_clr = board.rules.effective_min_hole_clearance();
    let min_hole_clr_f64 = min_hole_clr.0 as f64;
    let min_hole_to_hole = board.rules.effective_min_hole_to_hole();
    let min_hole_to_hole_f64 = min_hole_to_hole.0 as f64;
    let is_barrel_only = |pad: &pcb_core::Pad, layer: LayerId| -> bool {
        let Some(drill) = pad.drill else {
            return false;
        };
        if !pad.layers.contains(layer) {
            return true;
        }
        if pad.copper_offset != Point::ORIGIN {
            return false;
        }
        match (drill, &pad.shape) {
            (pcb_core::DrillShape::Circle(d), pcb_core::PadShape::Circle { diameter }) => {
                *diameter <= d
            }
            (
                pcb_core::DrillShape::Oval {
                    width: dw,
                    height: dh,
                },
                pcb_core::PadShape::Oval {
                    width: sw,
                    height: sh,
                },
            ) => *sw <= dw && *sh <= dh,
            _ => false,
        }
    };

    for (ti, track) in solution.tracks.iter().enumerate() {
        if !track_valid[ti] {
            continue;
        }
        let half_w = track.width.half_f64();
        for pad in &board.pads {
            if pad.net == Some(track.net) {
                continue;
            }
            let copper_req = board.effective_pad_clearance(pad, Some(track.net)).0 as f64;
            if is_barrel_only(pad, track.layer) {
                let Some(drill) = pad.drill else {
                    continue;
                };
                let (actual, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let cp_drill = point_to_segment_closest_nm(pad.position, track.segment());
                        (
                            cp_drill.distance_nm - half_w - d.half_f64(),
                            cp_drill.midpoint(),
                        )
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let Some(cp_drill) = pcb_core::distance::segment_to_pad_drill_closest_nm(
                            track.segment(),
                            pad,
                        ) else {
                            continue;
                        };
                        (cp_drill.distance_nm - half_w, cp_drill.midpoint())
                    }
                };
                let combined_req = copper_req.max(min_hole_clr_f64);
                if actual + CLEARANCE_EPS_NM < combined_req {
                    if min_hole_clr_f64 > 0.0 && min_hole_clr_f64 >= copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: track.layer,
                                item_a: format!("track#{ti}({})", track.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "track#{ti}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                track.net,
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                track.layer
                            ),
                        });
                    } else {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: track.layer,
                                item_a: format!("track#{ti}({})", track.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "track#{ti}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                                track.net,
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                track.layer
                            ),
                        });
                    }
                }
                continue;
            }
            if !pad.layers.contains(track.layer) {
                continue;
            }
            let cp = segment_to_pad_closest_nm(track.segment(), pad);
            let actual_cu = cp.distance_nm - half_w;
            if actual_cu + CLEARANCE_EPS_NM < copper_req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual_cu.round() as i64,
                        required_nm: copper_req.round() as i64,
                        layer: track.layer,
                        item_a: format!("track#{ti}({})", track.net),
                        item_b: format!("pad({})", pad.name),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "track#{ti}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                        track.net,
                        pad.name,
                        actual_cu / 1e6,
                        copper_req / 1e6,
                        track.layer
                    ),
                });
            }
            if min_hole_clr_f64 > 0.0
                && let Some(drill) = pad.drill
            {
                let (actual_hole, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let cp_drill = point_to_segment_closest_nm(pad.position, track.segment());
                        (
                            cp_drill.distance_nm - half_w - d.half_f64(),
                            cp_drill.midpoint(),
                        )
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let Some(cp_drill) = pcb_core::distance::segment_to_pad_drill_closest_nm(
                            track.segment(),
                            pad,
                        ) else {
                            continue;
                        };
                        (cp_drill.distance_nm - half_w, cp_drill.midpoint())
                    }
                };
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "track#{ti}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            pad.name,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            track.layer
                        ),
                    });
                }
            }
        }
    }

    // 4b. Track-to-CopperGraphic (netless foreign copper, same layer)
    if !board.copper_graphics.is_empty() {
        for (ti, track) in solution.tracks.iter().enumerate() {
            if !track_valid[ti] {
                continue;
            }
            let req_nm = board.effective_clearance(Some(track.net), None);
            let req = req_nm.0 as f64;
            let half_w = track.width.half_f64();
            for (cgi, cg) in board.copper_graphics.iter().enumerate() {
                if cg.layer != track.layer {
                    continue;
                }
                let (actual, loc) = match &cg.shape {
                    pcb_core::CopperGraphicShape::Segment { start, end, width } => {
                        let cp = segment_to_segment_closest_nm(
                            track.segment(),
                            pcb_core::Segment::new(*start, *end),
                        );
                        (cp.distance_nm - half_w - width.half_f64(), cp.midpoint())
                    }
                    pcb_core::CopperGraphicShape::Polygon(poly) => {
                        let cp = segment_to_polygon_closest_nm(track.segment(), poly);
                        (cp.distance_nm - half_w, cp.midpoint())
                    }
                };
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req_nm.0,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("copper_graphic#{cgi}"),
                        },
                        location: loc,
                        message: format!(
                            "track#{ti}({}) / copper_graphic#{cgi} clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            actual / 1e6,
                            req / 1e6,
                            track.layer
                        ),
                    });
                }
            }
        }
    }

    // 5. Track-to-Via
    for (ti, track) in solution.tracks.iter().enumerate() {
        if !track_valid[ti] {
            continue;
        }
        for (vi, via) in solution.vias.iter().enumerate() {
            if !via_valid[vi] || track.net == via.net || !via.spans_layer(track.layer) {
                continue;
            }
            let req = board.effective_clearance(Some(track.net), Some(via.net)).0 as f64;
            let cp = point_to_segment_closest_nm(via.position, track.segment());
            let half_w = track.width.half_f64();
            let actual = cp.distance_nm - half_w - via.diameter.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual.round() as i64,
                        required_nm: req.round() as i64,
                        layer: track.layer,
                        item_a: format!("track#{ti}({})", track.net),
                        item_b: format!("via#{vi}({})", via.net),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "track#{ti}({}) / via#{vi}({}) clearance {:.3}mm < {:.3}mm on {}",
                        track.net,
                        via.net,
                        actual / 1e6,
                        req / 1e6,
                        track.layer
                    ),
                });
            }
            if min_hole_clr_f64 > 0.0 {
                let actual_hole = cp.distance_nm - half_w - via.drill.half_f64();
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: track.layer,
                            item_a: format!("track#{ti}({})", track.net),
                            item_b: format!("via#{vi}({})", via.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "track#{ti}({}) / via#{vi}({}) hole clearance {:.3}mm < {:.3}mm on {}",
                            track.net,
                            via.net,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            track.layer
                        ),
                    });
                }
            }
        }
    }

    // 6. Via-to-Pad & Via-to-Via
    for (vi, via) in solution.vias.iter().enumerate() {
        if !via_valid[vi] {
            continue;
        }
        for (pi, pad) in board.pads.iter().enumerate() {
            if let Some(pad_drill) = pad.drill {
                let (center_dist, min_drill_sep, barrel_sep, loc) = match pad_drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let cd = via.position.distance_nm(pad.position);
                        let mds = via.drill.half_f64() + d.half_f64();
                        (
                            cd,
                            mds,
                            cd - mds,
                            Point::nm(
                                via.position.x.0.midpoint(pad.position.x.0),
                                via.position.y.0.midpoint(pad.position.y.0),
                            ),
                        )
                    }
                    pcb_core::DrillShape::Oval { width, height } => {
                        let (sep, loc) = pcb_core::distance::via_drill_to_pad_drill_separation_nm(
                            via.position,
                            via.drill,
                            pad,
                        )
                        .unwrap();
                        let mds = via.drill.half_f64() + width.min(height).half_f64();
                        ((sep + mds).max(0.0), mds, sep, loc)
                    }
                };
                if barrel_sep + CLEARANCE_EPS_NM < 0.0 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::DrillOverlap {
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("pad({})", pad.name),
                            actual_nm: center_dist.round() as i64,
                            required_nm: min_drill_sep.round() as i64,
                        },
                        location: loc,
                        message: format!(
                            "via#{vi}({}) / pad {} drills overlap ({:.3}mm < {:.3}mm)",
                            via.net,
                            pad.name,
                            center_dist / 1e6,
                            min_drill_sep / 1e6
                        ),
                    });
                } else if min_hole_to_hole_f64 > 0.0
                    && barrel_sep + CLEARANCE_EPS_NM < min_hole_to_hole_f64
                {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleToHole {
                            actual_nm: barrel_sep.max(0.0).round() as i64,
                            required_nm: min_hole_to_hole.0,
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "via#{vi}({}) / pad {} hole-to-hole clearance {:.3}mm < {:.3}mm",
                            via.net,
                            pad.name,
                            barrel_sep.max(0.0) / 1e6,
                            min_hole_to_hole_f64 / 1e6
                        ),
                    });
                }
            }

            if pad.net == Some(via.net) {
                if pad.is_smd()
                    && let Some(&shared_layer) = valid_layers
                        .iter()
                        .find(|&&l| via.spans_layer(l) && pad.layers.contains(l))
                {
                    let cp = point_to_pad_closest_nm(via.position, pad);
                    if cp.distance_nm + CLEARANCE_EPS_NM < via.diameter.half_f64() {
                        let exposed = board.exposed_thermal_pad_flags();
                        let is_thermal = exposed[pi];
                        if !board.allows_via_in_pad(pad, is_thermal, Some(via)) {
                            violations.push(DrcViolation {
                                severity: Severity::Error,
                                kind: ViolationKind::ViaInPad {
                                    layer: shared_layer,
                                    pad: pad.name.clone(),
                                    via: format!("via#{vi}({})", via.net),
                                    reason: ViaInPadReason::PolicyDisallowed,
                                },
                                location: cp.midpoint(),
                                message: format!(
                                    "via#{vi}({}) overlaps same-net SMD pad {} on {} (disallowed by {:?})",
                                    via.net, pad.name, shared_layer, board.rules.via_in_pad
                                ),
                            });
                        } else if board.rules.via_in_pad == ViaInPadPolicy::AllowAll && !is_thermal
                        {
                            let prot = via.effective_protection(board.rules.via_protection);
                            let top = board.top_layer();
                            let bot = board.bottom_layer().filter(|&b| Some(b) != top);
                            let reaches_top = top.is_some_and(|l| via.spans_layer(l));
                            let reaches_bot = bot.is_some_and(|l| via.spans_layer(l));
                            let exposed_mask = (reaches_top
                                && top.is_some_and(|l| pad.layers.contains(l))
                                && pad.mask_layers.front)
                                || (reaches_bot
                                    && bot.is_some_and(|l| pad.layers.contains(l))
                                    && pad.mask_layers.back);
                            let untented = (reaches_top && !prot.tented_front)
                                || (reaches_bot && !prot.tented_back);
                            if !prot.is_filled_and_capped()
                                && (reaches_top || reaches_bot)
                                && (exposed_mask || untented)
                            {
                                violations.push(DrcViolation {
                                    severity: Severity::Warning,
                                    kind: ViolationKind::ViaInPad {
                                        layer: shared_layer,
                                        pad: pad.name.clone(),
                                        via: format!("via#{vi}({})", via.net),
                                        reason: ViaInPadReason::SolderWickingRisk,
                                    },
                                    location: cp.midpoint(),
                                    message: format!(
                                        "VP-001: via#{vi}({}) in SMD pad {} on {} risks solder wicking (not filled+capped and exposed on outer layer)",
                                        via.net, pad.name, shared_layer
                                    ),
                                });
                            }
                        }
                    }
                }
                continue;
            }
            let via_r = via.diameter.half_f64();
            let copper_req = board.effective_pad_clearance(pad, Some(via.net)).0 as f64;
            let shared_flashed_layer = valid_layers
                .iter()
                .copied()
                .find(|&l| via.spans_layer(l) && pad.layers.contains(l));

            if let Some(shared_layer) = shared_flashed_layer
                && !is_barrel_only(pad, shared_layer)
            {
                let cp = point_to_pad_closest_nm(via.position, pad);
                let actual_cu = cp.distance_nm - via_r;
                if actual_cu + CLEARANCE_EPS_NM < copper_req {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual_cu.round() as i64,
                            required_nm: copper_req.round() as i64,
                            layer: shared_layer,
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "via#{vi}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            pad.name,
                            actual_cu / 1e6,
                            copper_req / 1e6,
                            shared_layer
                        ),
                    });
                }
                if min_hole_clr_f64 > 0.0 {
                    let mut best_hole = cp.distance_nm - via.drill.half_f64();
                    let mut best_loc = cp.midpoint();
                    if let Some(pad_drill) = pad.drill {
                        let (sep_pad_drill, drill_loc) = match pad_drill {
                            pcb_core::DrillShape::Circle(d) => (
                                via.position.distance_nm(pad.position) - via_r - d.half_f64(),
                                Point::nm(
                                    via.position.x.0.midpoint(pad.position.x.0),
                                    via.position.y.0.midpoint(pad.position.y.0),
                                ),
                            ),
                            pcb_core::DrillShape::Oval { .. } => {
                                let dcp = pcb_core::distance::point_to_pad_drill_closest_nm(
                                    via.position,
                                    pad,
                                )
                                .unwrap();
                                (dcp.distance_nm - via_r, dcp.midpoint())
                            }
                        };
                        if sep_pad_drill < best_hole {
                            best_hole = sep_pad_drill;
                            best_loc = drill_loc;
                        }
                    }
                    if best_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: best_hole.round() as i64,
                                required_nm: min_hole_clr.0,
                                layer: shared_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: best_loc,
                            message: format!(
                                "via#{vi}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                pad.name,
                                best_hole / 1e6,
                                min_hole_clr_f64 / 1e6,
                                shared_layer
                            ),
                        });
                    }
                }
            } else if let Some(pad_drill) = pad.drill
                && let Some(report_layer) = shared_flashed_layer
                    .or_else(|| valid_layers.iter().copied().find(|&l| via.spans_layer(l)))
            {
                let (actual, loc) = match pad_drill {
                    pcb_core::DrillShape::Circle(d) => (
                        via.position.distance_nm(pad.position) - via_r - d.half_f64(),
                        Point::nm(
                            via.position.x.0.midpoint(pad.position.x.0),
                            via.position.y.0.midpoint(pad.position.y.0),
                        ),
                    ),
                    pcb_core::DrillShape::Oval { .. } => {
                        let dcp =
                            pcb_core::distance::point_to_pad_drill_closest_nm(via.position, pad)
                                .unwrap();
                        (dcp.distance_nm - via_r, dcp.midpoint())
                    }
                };
                let combined_req = copper_req.max(min_hole_clr_f64);
                if actual + CLEARANCE_EPS_NM < combined_req {
                    if min_hole_clr_f64 > 0.0 && min_hole_clr_f64 >= copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: report_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                report_layer
                            ),
                        });
                    } else {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: report_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / pad {} clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                report_layer
                            ),
                        });
                    }
                }
            }
        }

        for (vj, other) in solution.vias.iter().enumerate().skip(vi + 1) {
            if !via_valid[vj] {
                continue;
            }
            if via.spans_overlap(other) {
                let center_dist = via.position.distance_nm(other.position);
                let min_drill_sep = via.drill.half_f64() + other.drill.half_f64();
                let loc = Point::nm(
                    via.position.x.0.midpoint(other.position.x.0),
                    via.position.y.0.midpoint(other.position.y.0),
                );
                if center_dist + CLEARANCE_EPS_NM < min_drill_sep {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::DrillOverlap {
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("via#{vj}({})", other.net),
                            actual_nm: center_dist.round() as i64,
                            required_nm: min_drill_sep.round() as i64,
                        },
                        location: loc,
                        message: format!(
                            "via#{vi}({}) / via#{vj}({}) drills overlap ({:.3}mm < {:.3}mm)",
                            via.net,
                            other.net,
                            center_dist / 1e6,
                            min_drill_sep / 1e6
                        ),
                    });
                } else if min_hole_to_hole_f64 > 0.0 {
                    let barrel_sep = center_dist - min_drill_sep;
                    if barrel_sep + CLEARANCE_EPS_NM < min_hole_to_hole_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleToHole {
                                actual_nm: barrel_sep.max(0.0).round() as i64,
                                required_nm: min_hole_to_hole.0,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("via#{vj}({})", other.net),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / via#{vj}({}) hole-to-hole clearance {:.3}mm < {:.3}mm",
                                via.net,
                                other.net,
                                barrel_sep.max(0.0) / 1e6,
                                min_hole_to_hole_f64 / 1e6
                            ),
                        });
                    }
                }
            }
            if via.net == other.net {
                continue;
            }
            if let Some(&shared_layer) = valid_layers
                .iter()
                .find(|&&l| via.spans_layer(l) && other.spans_layer(l))
            {
                let req = board.effective_clearance(Some(via.net), Some(other.net)).0 as f64;
                let center_dist = via.position.distance_nm(other.position);
                let loc = Point::nm(
                    via.position.x.0.midpoint(other.position.x.0),
                    via.position.y.0.midpoint(other.position.y.0),
                );
                let actual = center_dist - via.diameter.half_f64() - other.diameter.half_f64();
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req.round() as i64,
                            layer: shared_layer,
                            item_a: format!("via#{vi}({})", via.net),
                            item_b: format!("via#{vj}({})", other.net),
                        },
                        location: loc,
                        message: format!(
                            "via#{vi}({}) / via#{vj}({}) clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            other.net,
                            actual / 1e6,
                            req / 1e6,
                            shared_layer
                        ),
                    });
                }
                if min_hole_clr_f64 > 0.0 {
                    let sep_ab = center_dist - via.drill.half_f64() - other.diameter.half_f64();
                    let sep_ba = center_dist - other.drill.half_f64() - via.diameter.half_f64();
                    let actual_hole = sep_ab.min(sep_ba);
                    if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual_hole.round() as i64,
                                required_nm: min_hole_clr.0,
                                layer: shared_layer,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("via#{vj}({})", other.net),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / via#{vj}({}) hole clearance {:.3}mm < {:.3}mm on {}",
                                via.net,
                                other.net,
                                actual_hole / 1e6,
                                min_hole_clr_f64 / 1e6,
                                shared_layer
                            ),
                        });
                    }
                }
            }
        }
        // 6c. Via-to-CopperGraphic (all spanned layers)
        if !board.copper_graphics.is_empty() {
            let copper_req_nm = board.effective_clearance(Some(via.net), None);
            let copper_req = copper_req_nm.0 as f64;
            let via_r = via.diameter.half_f64();
            let via_drill_r = via.drill.half_f64();
            for &lid in &valid_layers {
                if !via.spans_layer(lid) {
                    continue;
                }
                for (cgi, cg) in board.copper_graphics.iter().enumerate() {
                    if cg.layer != lid {
                        continue;
                    }
                    let (actual_cu, actual_hole, loc) = match &cg.shape {
                        pcb_core::CopperGraphicShape::Segment { start, end, width } => {
                            let cp = point_to_segment_closest_nm(
                                via.position,
                                pcb_core::Segment::new(*start, *end),
                            );
                            let cg_half = width.half_f64();
                            (
                                cp.distance_nm - via_r - cg_half,
                                cp.distance_nm - via_drill_r - cg_half,
                                cp.midpoint(),
                            )
                        }
                        pcb_core::CopperGraphicShape::Polygon(poly) => {
                            let cp = point_to_polygon_closest_nm(via.position, poly);
                            (
                                cp.distance_nm - via_r,
                                cp.distance_nm - via_drill_r,
                                cp.midpoint(),
                            )
                        }
                    };
                    if actual_cu + CLEARANCE_EPS_NM < copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual_cu.round() as i64,
                                required_nm: copper_req_nm.0,
                                layer: lid,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("copper_graphic#{cgi}"),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / copper_graphic#{cgi} clearance {:.3}mm < {:.3}mm on {lid}",
                                via.net,
                                actual_cu / 1e6,
                                copper_req / 1e6,
                            ),
                        });
                    }
                    if min_hole_clr_f64 > 0.0 && actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual_hole.round() as i64,
                                required_nm: min_hole_clr.0,
                                layer: lid,
                                item_a: format!("via#{vi}({})", via.net),
                                item_b: format!("copper_graphic#{cgi}"),
                            },
                            location: loc,
                            message: format!(
                                "via#{vi}({}) / copper_graphic#{cgi} hole clearance {:.3}mm < {:.3}mm on {lid}",
                                via.net,
                                actual_hole / 1e6,
                                min_hole_clr_f64 / 1e6,
                            ),
                        });
                    }
                }
            }
        }
    }

    // 7. Filled Copper Zones (brute-force)
    type OracleZonePoly<'a> = (usize, usize, NetId, LayerId, Option<Nm>, &'a Polygon);
    let mut valid_zone_polys: Vec<OracleZonePoly<'_>> = Vec::new();
    for (zi, zone) in solution.zones.iter().enumerate() {
        if !valid_layers.contains(&zone.layer) {
            let label = format!("zone#{zi}({})", zone.net);
            let loc = zone
                .polygons
                .iter()
                .find_map(|p| p.outer.vertices.first().copied())
                .unwrap_or_default();
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::InvalidLayer {
                    layer: zone.layer,
                    item: label.clone(),
                },
                location: loc,
                message: format!("{label} references non-existent layer {}", zone.layer),
            });
            continue;
        }
        for (pi, poly) in zone.polygons.iter().enumerate() {
            if !poly.is_valid() {
                continue;
            }
            valid_zone_polys.push((zi, pi, zone.net, zone.layer, zone.clearance, &poly.outer));
            let label = format!("zone#{zi}[{pi}]({})", zone.net);

            // Board edge & cutout clearance
            let margin = polygon_to_board_margin_closest_nm(&poly.outer, board);
            let req_edge = board.rules.edge_clearance.0;
            if margin.margin_nm + CLEARANCE_EPS_NM < req_edge as f64 {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::BoardEdge {
                        actual_nm: margin.margin_nm.round() as i64,
                        required_nm: req_edge,
                        layer: zone.layer,
                        item: label.clone(),
                    },
                    location: margin.boundary_point,
                    message: format!(
                        "{label} edge margin {:.3}mm < required {:.3}mm",
                        margin.margin_nm / 1e6,
                        req_edge as f64 / 1e6
                    ),
                });
            }

            // Keepout checks
            for ko in &board.keepouts {
                let restricted = match zone.kind {
                    pcb_core::FilledZoneKind::Pour => ko.restrictions.copper_pours,
                    pcb_core::FilledZoneKind::Teardrop => ko.restrictions.tracks,
                };
                if !restricted || !ko.layers.contains(zone.layer) {
                    continue;
                }
                if let Some(hit_pt) =
                    polygon_overlaps_keepout_nm(&poly.outer, ko, ZONE_KEEPOUT_EPS_NM)
                {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Keepout {
                            layer: zone.layer,
                            keepout: ko.name.clone(),
                            item: label.clone(),
                        },
                        location: hit_pt,
                        message: format!("{label} violates keepout '{}'", ko.name),
                    });
                }
            }
        }
    }

    // 7b. Zone-to-Track
    for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
        let label = format!("zone#{zi}[{pi}]({znet})");
        for (ti, track) in solution.tracks.iter().enumerate() {
            if !track_valid[ti] || znet == track.net || zlayer != track.layer {
                continue;
            }
            let req = board
                .effective_clearance(Some(znet), Some(track.net))
                .max(zclr.unwrap_or(Nm::ZERO))
                .0 as f64;
            let cp = segment_to_polygon_closest_nm(track.segment(), zpoly);
            let actual = cp.distance_nm - track.width.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual.round() as i64,
                        required_nm: req.round() as i64,
                        layer: zlayer,
                        item_a: label.clone(),
                        item_b: format!("track#{ti}({})", track.net),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "{label} / track#{ti}({}) clearance {:.3}mm < {:.3}mm on {}",
                        track.net,
                        actual / 1e6,
                        req / 1e6,
                        zlayer
                    ),
                });
            }
        }
    }

    // 7c. Zone-to-Pad
    for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
        let label = format!("zone#{zi}[{pi}]({znet})");
        for pad in &board.pads {
            if pad.net == Some(znet) {
                continue;
            }
            let copper_req = board.effective_pad_zone_clearance(pad, znet, zclr).0 as f64;
            if is_barrel_only(pad, zlayer) {
                let Some(drill) = pad.drill else {
                    continue;
                };
                let (actual, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let dcp = point_to_polygon_closest_nm(pad.position, zpoly);
                        (dcp.distance_nm - d.half_f64(), dcp.midpoint())
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let iz = pcb_core::spatial::IndexedPolygon::new(zpoly);
                        let dcp =
                            pcb_core::distance::pad_drill_to_indexed_polygon_closest_within_nm(
                                pad,
                                &iz,
                                f64::INFINITY,
                            )
                            .unwrap();
                        (dcp.distance_nm, dcp.midpoint())
                    }
                };
                let combined_req = copper_req.max(min_hole_clr_f64);
                if actual + CLEARANCE_EPS_NM < combined_req {
                    if min_hole_clr_f64 > 0.0 && min_hole_clr_f64 >= copper_req {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::HoleClearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: zlayer,
                                item_a: label.clone(),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "{label} / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                zlayer
                            ),
                        });
                    } else {
                        violations.push(DrcViolation {
                            severity: Severity::Error,
                            kind: ViolationKind::Clearance {
                                actual_nm: actual.round() as i64,
                                required_nm: combined_req.round() as i64,
                                layer: zlayer,
                                item_a: label.clone(),
                                item_b: format!("pad({})", pad.name),
                            },
                            location: loc,
                            message: format!(
                                "{label} / pad {} clearance {:.3}mm < {:.3}mm on {}",
                                pad.name,
                                actual / 1e6,
                                combined_req / 1e6,
                                zlayer
                            ),
                        });
                    }
                }
                continue;
            }
            if !pad.layers.contains(zlayer) {
                continue;
            }
            let cp = pad_to_polygon_closest_nm(pad, zpoly);
            let actual_cu = cp.distance_nm;
            if actual_cu + CLEARANCE_EPS_NM < copper_req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual_cu.round() as i64,
                        required_nm: copper_req.round() as i64,
                        layer: zlayer,
                        item_a: label.clone(),
                        item_b: format!("pad({})", pad.name),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "{label} / pad {} clearance {:.3}mm < {:.3}mm on {}",
                        pad.name,
                        actual_cu / 1e6,
                        copper_req / 1e6,
                        zlayer
                    ),
                });
            }
            if min_hole_clr_f64 > 0.0
                && let Some(drill) = pad.drill
            {
                let (actual_hole, loc) = match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        let dcp = point_to_polygon_closest_nm(pad.position, zpoly);
                        (dcp.distance_nm - d.half_f64(), dcp.midpoint())
                    }
                    pcb_core::DrillShape::Oval { .. } => {
                        let iz = pcb_core::spatial::IndexedPolygon::new(zpoly);
                        let dcp =
                            pcb_core::distance::pad_drill_to_indexed_polygon_closest_within_nm(
                                pad,
                                &iz,
                                f64::INFINITY,
                            )
                            .unwrap();
                        (dcp.distance_nm, dcp.midpoint())
                    }
                };
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("pad({})", pad.name),
                        },
                        location: loc,
                        message: format!(
                            "{label} / pad {} hole clearance {:.3}mm < {:.3}mm on {}",
                            pad.name,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            zlayer
                        ),
                    });
                }
            }
        }
    }

    // 7d. Zone-to-Via
    for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
        let label = format!("zone#{zi}[{pi}]({znet})");
        for (vi, via) in solution.vias.iter().enumerate() {
            if !via_valid[vi] || znet == via.net || !via.spans_layer(zlayer) {
                continue;
            }
            let req = board
                .effective_clearance(Some(znet), Some(via.net))
                .max(zclr.unwrap_or(Nm::ZERO))
                .0 as f64;
            let cp = point_to_polygon_closest_nm(via.position, zpoly);
            let actual = cp.distance_nm - via.diameter.half_f64();
            if actual + CLEARANCE_EPS_NM < req {
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual.round() as i64,
                        required_nm: req.round() as i64,
                        layer: zlayer,
                        item_a: label.clone(),
                        item_b: format!("via#{vi}({})", via.net),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "{label} / via#{vi}({}) clearance {:.3}mm < {:.3}mm on {}",
                        via.net,
                        actual / 1e6,
                        req / 1e6,
                        zlayer
                    ),
                });
            }
            if min_hole_clr_f64 > 0.0 {
                let actual_hole = cp.distance_nm - via.drill.half_f64();
                if actual_hole + CLEARANCE_EPS_NM < min_hole_clr_f64 {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::HoleClearance {
                            actual_nm: actual_hole.round() as i64,
                            required_nm: min_hole_clr.0,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("via#{vi}({})", via.net),
                        },
                        location: cp.midpoint(),
                        message: format!(
                            "{label} / via#{vi}({}) hole clearance {:.3}mm < {:.3}mm on {}",
                            via.net,
                            actual_hole / 1e6,
                            min_hole_clr_f64 / 1e6,
                            zlayer
                        ),
                    });
                }
            }
        }
    }

    // 7e. Zone-to-Zone (flat_a < flat_b)
    for (flat_a, &(zi_a, pi_a, net_a, layer_a, clr_a, poly_a)) in
        valid_zone_polys.iter().enumerate()
    {
        let label_a = format!("zone#{zi_a}[{pi_a}]({net_a})");
        for &(zi_b, pi_b, net_b, layer_b, clr_b, poly_b) in valid_zone_polys.iter().skip(flat_a + 1)
        {
            if net_a == net_b || layer_a != layer_b {
                continue;
            }
            let req = board
                .effective_clearance(Some(net_a), Some(net_b))
                .max(clr_a.unwrap_or(Nm::ZERO))
                .max(clr_b.unwrap_or(Nm::ZERO))
                .0 as f64;
            let cp = polygon_to_polygon_closest_nm(poly_a, poly_b);
            let actual = cp.distance_nm;
            if actual + CLEARANCE_EPS_NM < req {
                let label_b = format!("zone#{zi_b}[{pi_b}]({net_b})");
                violations.push(DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::Clearance {
                        actual_nm: actual.round() as i64,
                        required_nm: req.round() as i64,
                        layer: layer_a,
                        item_a: label_a.clone(),
                        item_b: label_b.clone(),
                    },
                    location: cp.midpoint(),
                    message: format!(
                        "{label_a} / {label_b} clearance {:.3}mm < {:.3}mm on {}",
                        actual / 1e6,
                        req / 1e6,
                        layer_a
                    ),
                });
            }
        }
    }

    // 7e2. Zone-to-CopperGraphic (netless foreign copper, same layer)
    if !board.copper_graphics.is_empty() {
        for &(zi, pi, znet, zlayer, zclr, zpoly) in &valid_zone_polys {
            let req_nm = board
                .effective_clearance(Some(znet), None)
                .max(zclr.unwrap_or(Nm::ZERO));
            let req = req_nm.0 as f64;
            let label = format!("zone#{zi}[{pi}]({znet})");
            for (cgi, cg) in board.copper_graphics.iter().enumerate() {
                if cg.layer != zlayer {
                    continue;
                }
                let (actual, loc) = match &cg.shape {
                    pcb_core::CopperGraphicShape::Segment { start, end, width } => {
                        let cp = segment_to_polygon_closest_nm(
                            pcb_core::Segment::new(*start, *end),
                            zpoly,
                        );
                        (cp.distance_nm - width.half_f64(), cp.midpoint())
                    }
                    pcb_core::CopperGraphicShape::Polygon(poly) => {
                        let cp = polygon_to_polygon_closest_nm(zpoly, poly);
                        (cp.distance_nm, cp.midpoint())
                    }
                };
                if actual + CLEARANCE_EPS_NM < req {
                    violations.push(DrcViolation {
                        severity: Severity::Error,
                        kind: ViolationKind::Clearance {
                            actual_nm: actual.round() as i64,
                            required_nm: req_nm.0,
                            layer: zlayer,
                            item_a: label.clone(),
                            item_b: format!("copper_graphic#{cgi}"),
                        },
                        location: loc,
                        message: format!(
                            "{label} / copper_graphic#{cgi} clearance {:.3}mm < {:.3}mm on {zlayer}",
                            actual / 1e6,
                            req / 1e6,
                        ),
                    });
                }
            }
        }
    }

    // 7h. TrackDangling and ViaDangling (unindexed brute-force oracle).
    for (ti, track) in solution.tracks.iter().enumerate() {
        if !track_valid[ti] {
            continue;
        }
        let radius = track.width.half_f64() + CONTACT_EPS_NM;
        let mut start_count = 0usize;
        let mut end_count = 0usize;
        let mut exempt = false;

        for pad in &board.pads {
            if pad.net != Some(track.net) || !pad.layers.contains(track.layer) {
                continue;
            }
            let hit_s = point_to_pad_distance_nm(track.start, pad) <= radius;
            let hit_e = point_to_pad_distance_nm(track.end, pad) <= radius;
            if hit_s && hit_e {
                exempt = true;
                break;
            }
            if hit_s {
                start_count += 1;
            }
            if hit_e {
                end_count += 1;
            }
        }
        if !exempt {
            for (vi, via) in solution.vias.iter().enumerate() {
                if !via_valid[vi] || via.net != track.net || !via.spans_layer(track.layer) {
                    continue;
                }
                let thresh = radius + via.copper_diameter_on(track.layer).half_f64();
                let hit_s = track.start.distance_nm(via.position) <= thresh;
                let hit_e = track.end.distance_nm(via.position) <= thresh;
                if hit_s && hit_e {
                    exempt = true;
                    break;
                }
                if hit_s {
                    start_count += 1;
                }
                if hit_e {
                    end_count += 1;
                }
            }
        }
        if !exempt {
            for &(_, _, znet, zlayer, _, zpoly) in &valid_zone_polys {
                if znet != track.net || zlayer != track.layer {
                    continue;
                }
                let hit_s = point_to_polygon_closest_nm(track.start, zpoly).distance_nm <= radius;
                let hit_e = point_to_polygon_closest_nm(track.end, zpoly).distance_nm <= radius;
                if hit_s && hit_e {
                    exempt = true;
                    break;
                }
                if hit_s {
                    start_count += 1;
                }
                if hit_e {
                    end_count += 1;
                }
            }
        }
        if !exempt {
            for (other_idx, other) in solution.tracks.iter().enumerate() {
                if other_idx == ti
                    || !track_valid[other_idx]
                    || other.net != track.net
                    || other.layer != track.layer
                {
                    continue;
                }
                let thresh = radius + other.width.half_f64();
                let ds = point_to_segment_distance_nm(track.start, other.segment());
                let de = point_to_segment_distance_nm(track.end, other.segment());
                let hit_s = ds <= thresh;
                let hit_e = de <= thresh;
                if hit_s && hit_e {
                    if ds <= de {
                        start_count += 1;
                    } else {
                        end_count += 1;
                    }
                } else if hit_s {
                    start_count += 1;
                } else if hit_e {
                    end_count += 1;
                }
            }
        }
        if !exempt && (start_count == 0 || end_count == 0) {
            let loc = if start_count == 0 {
                track.start
            } else {
                track.end
            };
            let label = format!("track#{ti}({})", track.net);
            violations.push(DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::TrackDangling {
                    layer: track.layer,
                    net: track.net,
                    item: label.clone(),
                },
                location: loc,
                message: format!("{label} on {} has an unconnected end", track.layer),
            });
        }
    }

    for (vi, via) in solution.vias.iter().enumerate() {
        if !via_valid[vi] {
            continue;
        }
        let mut connected_layers = 0usize;
        for &layer in &valid_layers {
            if !via.spans_layer(layer) {
                continue;
            }
            let via_r = via.copper_diameter_on(layer).half_f64();
            let mut layer_connected = false;
            for (ti, track) in solution.tracks.iter().enumerate() {
                if track_valid[ti]
                    && track.net == via.net
                    && track.layer == layer
                    && point_to_segment_distance_nm(via.position, track.segment())
                        <= track.width.half_f64() + via_r + CONTACT_EPS_NM
                {
                    layer_connected = true;
                    break;
                }
            }
            if !layer_connected {
                for pad in &board.pads {
                    if pad.net == Some(via.net)
                        && pad.layers.contains(layer)
                        && point_to_pad_distance_nm(via.position, pad) <= via_r + CONTACT_EPS_NM
                    {
                        layer_connected = true;
                        break;
                    }
                }
            }
            if !layer_connected {
                for &(_, _, znet, zlayer, _, zpoly) in &valid_zone_polys {
                    if znet == via.net
                        && zlayer == layer
                        && point_to_polygon_closest_nm(via.position, zpoly).distance_nm
                            <= via_r + CONTACT_EPS_NM
                    {
                        layer_connected = true;
                        break;
                    }
                }
            }
            if !layer_connected {
                for (other_idx, other) in solution.vias.iter().enumerate() {
                    if other_idx != vi
                        && via_valid[other_idx]
                        && other.net == via.net
                        && other.spans_layer(layer)
                        && via.position.distance_nm(other.position)
                            <= via_r + other.copper_diameter_on(layer).half_f64() + CONTACT_EPS_NM
                    {
                        layer_connected = true;
                        break;
                    }
                }
            }
            if layer_connected {
                connected_layers += 1;
                if connected_layers >= 2 {
                    break;
                }
            }
        }
        if connected_layers <= 1 {
            if connected_layers == 0
                && via.net == NetId(0)
                && !board.nets.iter().any(|n| n.id == NetId(0))
            {
                continue;
            }
            let label = format!("via#{vi}({})", via.net);
            violations.push(DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::ViaDangling {
                    net: via.net,
                    item: label.clone(),
                    connected_layers,
                },
                location: via.position,
                message: format!("{label} is dangling (connected on {connected_layers} layer(s))"),
            });
        }
    }

    // 8. Connectivity & Dead Copper
    let (conn, dead_violations) = brute_force_check_connectivity(board, solution);
    let mut ratsnest = Vec::new();
    let mut routed_nets = 0usize;
    let total_nets = conn.len();
    for nc in conn {
        if nc.is_connected() {
            routed_nets += 1;
        } else {
            let missing = nc.missing_links.len();
            let first_pt = nc.missing_links[0].0;
            for (p1, p2) in nc.missing_links {
                ratsnest.push((nc.net, p1, p2));
            }
            violations.push(DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::UnconnectedNet {
                    net: nc.net,
                    net_name: nc.net_name.clone(),
                    missing_connections: missing,
                },
                location: first_pt,
                message: format!(
                    "net '{}' ({}) has {missing} missing connection(s)",
                    nc.net_name, nc.net
                ),
            });
        }
    }
    violations.extend(dead_violations);

    let mut poured_nets = std::collections::HashSet::new();
    for zo in &board.zones {
        poured_nets.insert(zo.net);
    }
    for fz in &solution.zones {
        if fz.kind == pcb_core::FilledZoneKind::Pour {
            poured_nets.insert(fz.net);
        }
    }
    let mut signal_wirelength_mm = 0.0;
    let mut poured_net_wirelength_mm = 0.0;
    let mut under_target_wirelength_mm = 0.0;
    let mut under_target_track_count = 0usize;
    let mut wide_net_total_mm = 0.0;
    let mut wide_net_compliant_mm = 0.0;
    let default_target_width = board.rules.trace_width;
    for t in &solution.tracks {
        let len_mm = t.length_nm() / 1_000_000.0;
        if poured_nets.contains(&t.net) {
            poured_net_wirelength_mm += len_mm;
        } else {
            signal_wirelength_mm += len_mm;
        }
        let target_width = board.effective_trace_width(t.net);
        let is_under_target = t.width < target_width;
        if is_under_target {
            under_target_wirelength_mm += len_mm;
            under_target_track_count += 1;
        }
        if target_width > default_target_width {
            wide_net_total_mm += len_mm;
            if !is_under_target {
                wide_net_compliant_mm += len_mm;
            }
        }
    }
    let total_wirelength_mm = signal_wirelength_mm + poured_net_wirelength_mm;
    let wide_net_target_compliance_pct = (wide_net_total_mm > 0.0)
        .then(|| (100.0 * wide_net_compliant_mm / wide_net_total_mm).clamp(0.0, 100.0));
    let stitching_via_count = classify_stitching_vias(board, solution)
        .into_iter()
        .filter(|&b| b)
        .count();
    let signal_via_count = solution.vias.len().saturating_sub(stitching_via_count);
    let dead_copper_islands = violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::DeadCopperIsland { .. }))
        .count();
    let drc_warnings = violations
        .iter()
        .filter(|v| v.severity == Severity::Warning)
        .count();

    DrcReport {
        violations,
        ratsnest,
        metrics: RouteMetrics {
            total_wirelength_mm,
            signal_wirelength_mm,
            poured_net_wirelength_mm,
            under_target_wirelength_mm,
            under_target_track_count,
            wide_net_target_compliance_pct,
            track_count: solution.tracks.len(),
            via_count: solution.vias.len(),
            signal_via_count,
            stitching_via_count,
            zone_count: solution.zones.len(),
            dead_copper_islands,
            drc_warnings,
            routed_nets,
            total_nets,
        },
    }
}

struct Xorshift64(u64);

impl Xorshift64 {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn range_usize(&mut self, upper: usize) -> usize {
        (self.next_u64() as usize) % upper
    }

    fn range_mm(&mut self, lo: f64, hi: f64) -> f64 {
        let t = (self.next_u64() & 0xFFFF) as f64 / 65535.0;
        lo + t * (hi - lo)
    }
}

#[test]
fn oracle_parity_on_dense_deterministic_random_board() {
    let mut rng = Xorshift64(0x5EED_CAFE_1234_5678);
    let mut b = Board::builder("dense_rand", Rect::from_mm(0.0, 0.0, 40.0, 40.0)).layers(4);
    let mut nets = Vec::new();
    for i in 0..32 {
        nets.push(b.add_net(format!("N{i}")));
    }

    // 128 pads of varied shapes, rotations, layers, and drills (plus some unconnected pads)
    for p in 0..128 {
        let x = rng.range_mm(2.0, 38.0);
        let y = rng.range_mm(2.0, 38.0);
        let net = if p % 11 == 0 {
            None
        } else {
            Some(nets[p % nets.len()])
        };
        let shape = match p % 4 {
            0 => pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(0.8),
            },
            1 => pcb_core::PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(0.6),
            },
            2 => pcb_core::PadShape::Oval {
                width: Nm::from_mm(1.4),
                height: Nm::from_mm(0.7),
            },
            _ => pcb_core::PadShape::RoundRect {
                width: Nm::from_mm(1.1),
                height: Nm::from_mm(0.9),
                corner_radius: Nm::from_mm(0.2),
            },
        };
        let rot = [0, 30_000, 45_000, 90_000, 135_000, 270_000][p % 6];
        let (layers, drill) = match p % 5 {
            0 => (LayerSet::All, Some(Nm::from_mm(0.5))),
            1 => (
                LayerSet::Some(vec![LayerId(0), LayerId(3)]),
                Some(Nm::from_mm(0.6)),
            ),
            _ => (LayerSet::Single(LayerId((p % 4) as u8)), None),
        };
        b.add_pad(
            format!("P{p}"),
            Point::mm(x, y),
            shape,
            rot,
            layers,
            net,
            drill.map(pcb_core::DrillShape::Circle),
        );
    }

    // 24 overlapping keepouts across layers
    for k in 0..24 {
        let x = rng.range_mm(4.0, 34.0);
        let y = rng.range_mm(4.0, 34.0);
        let layers = match k % 3 {
            0 => LayerSet::All,
            1 => LayerSet::Single(LayerId((k % 4) as u8)),
            _ => LayerSet::Some(vec![LayerId(1), LayerId(2)]),
        };
        b.add_keepout(
            format!("KO{k}"),
            Rect::from_mm(x, y, x + 2.5, y + 2.5),
            layers,
        );
    }

    let mut board = b.build();
    // Mix per-net HV clearance overrides and neckdown overrides
    board.nets[0].clearance = Some(Nm::from_um(800));
    board.nets[1].clearance = Some(Nm::from_um(600));
    board.nets[2].clearance = Some(Nm::from_um(100));
    board.nets[3].trace_width = Some(Nm::from_um(400));

    // 160 tracks + 80 vias densely packed to trigger every violation kind in unsorted BVH order
    let mut tracks = Vec::with_capacity(160);
    for t in 0..160 {
        let x1 = rng.range_mm(0.2, 39.8);
        let y1 = rng.range_mm(0.2, 39.8);
        let x2 = (x1 + rng.range_mm(-6.0, 6.0)).clamp(0.2, 39.8);
        let y2 = (y1 + rng.range_mm(-6.0, 6.0)).clamp(0.2, 39.8);
        tracks.push(Track {
            net: nets[rng.range_usize(nets.len())],
            layer: LayerId((t % 4) as u8),
            start: Point::mm(x1, y1),
            end: Point::mm(x2, y2),
            width: if t % 17 == 0 {
                Nm::from_um(150)
            } else {
                board.rules.trace_width
            },
        });
    }

    let mut vias = Vec::with_capacity(80);
    for v in 0..80 {
        let x = rng.range_mm(0.2, 39.8);
        let y = rng.range_mm(0.2, 39.8);
        let (s, e) = match v % 4 {
            0 => (LayerId(0), LayerId(3)),
            1 => (LayerId(0), LayerId(1)),
            2 => (LayerId(1), LayerId(2)),
            _ => (LayerId(2), LayerId(3)),
        };
        vias.push(Via::standard(
            nets[rng.range_usize(nets.len())],
            Point::mm(x, y),
            if v % 19 == 0 {
                Nm::from_um(450)
            } else {
                board.rules.via_diameter
            },
            board.rules.via_drill,
            s,
            e,
        ));
    }

    let sol = RoutingSolution {
        tracks,
        vias,
        zones: vec![],
    };

    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert!(
        actual.violations.len() > 50,
        "dense random board should trigger many violations across phases, got {}",
        actual.violations.len()
    );
    assert_eq!(actual, expected);
}

#[test]
fn oracle_parity_on_per_net_hv_overrides_both_directions() {
    let mut b = Board::builder("hv_dir", Rect::from_mm(0.0, 0.0, 40.0, 20.0));
    let norm = b.add_net("NORM"); // default 0.20mm clearance
    let hv = b.add_net("HV"); // 1.00mm clearance override
    let hv2 = b.add_net("HV2"); // 0.80mm clearance override

    // Pads positioned at 0.50mm edge-to-edge gap (violates HV 1.00mm, passes NORM 0.20mm)
    b.add_smd_circle_pad(
        "P_NORM",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(norm),
    );
    b.add_smd_circle_pad(
        "P_HV",
        Point::mm(15.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(hv),
    );
    b.add_smd_circle_pad(
        "P_HV2",
        Point::mm(25.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(hv2),
    );

    let mut board = b.build();
    board.nets[1].clearance = Some(Nm::from_mm(1.0));
    board.nets[2].clearance = Some(Nm::from_mm(0.8));

    let w = board.rules.trace_width; // 0.25mm
    // Pair 1: NORM track#0 before HV track#1 at 0.60mm edge-to-edge (tests stored excess on HV)
    // Pair 2: HV track#2 before NORM track#3 at 0.60mm edge-to-edge (tests query expansion on HV)
    // Pair 3: HV track#4 and HV2 track#5 at 0.90mm edge-to-edge (tests HV-vs-HV)
    // Also NORM track#6 near HV pad P_HV (0.50mm gap) and HV track#7 near NORM pad P_NORM (0.50mm gap)
    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: norm,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 12.0),
                end: Point::mm(9.0, 12.0),
                width: w,
            },
            Track {
                net: hv,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 12.85), // gap = 0.85 - 0.25 = 0.60mm < 1.00mm
                end: Point::mm(9.0, 12.85),
                width: w,
            },
            Track {
                net: hv,
                layer: LayerId::TOP,
                start: Point::mm(13.0, 12.0),
                end: Point::mm(19.0, 12.0),
                width: w,
            },
            Track {
                net: norm,
                layer: LayerId::TOP,
                start: Point::mm(13.0, 12.85),
                end: Point::mm(19.0, 12.85),
                width: w,
            },
            Track {
                net: hv,
                layer: LayerId::TOP,
                start: Point::mm(23.0, 12.0),
                end: Point::mm(29.0, 12.0),
                width: w,
            },
            Track {
                net: hv2,
                layer: LayerId::TOP,
                start: Point::mm(23.0, 13.15), // gap = 1.15 - 0.25 = 0.90mm < 1.00mm
                end: Point::mm(29.0, 13.15),
                width: w,
            },
            Track {
                net: norm,
                layer: LayerId::TOP,
                start: Point::mm(13.0, 6.125), // edge-to-edge to P_HV(15,5,r=0.5) = 1.125 - 0.5 - 0.125 = 0.50mm < 1.00mm
                end: Point::mm(17.0, 6.125),
                width: w,
            },
            Track {
                net: hv,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 6.125), // edge-to-edge to P_NORM(5,5,r=0.5) = 0.50mm < 1.00mm
                end: Point::mm(7.0, 6.125),
                width: w,
            },
            // Track-to-Via in both directions: NORM track near HV via#1, HV track near NORM via#2
            Track {
                net: norm,
                layer: LayerId::TOP,
                start: Point::mm(31.0, 10.925), // dist to via#1(33,10,r=0.3)=0.925, gap=0.925-0.125-0.3=0.50mm < 1.00mm
                end: Point::mm(33.2, 10.925),
                width: w,
            },
            Track {
                net: hv,
                layer: LayerId::TOP,
                start: Point::mm(34.0, 9.075), // dist to via#2(34.2,10,r=0.3)=0.925, gap=0.50mm < 1.00mm
                end: Point::mm(36.0, 9.075),
                width: w,
            },
        ],
        vias: vec![
            // NORM via near HV pad (0.50mm gap)
            Via {
                net: norm,
                position: Point::mm(15.0, 3.7), // dist=1.3mm, r_pad=0.5, r_via=0.3 -> gap=0.50mm < 1.00mm
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // HV via before NORM via (tests query expansion on HV)
            Via {
                net: hv,
                position: Point::mm(33.0, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: norm,
                position: Point::mm(34.2, 10.0), // gap = 1.2 - 0.6 = 0.60mm < 1.00mm
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // HV via near NORM pad (0.50mm gap)
            Via {
                net: hv,
                position: Point::mm(5.0, 3.7),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // NORM via before HV via (tests stored excess on HV)
            Via {
                net: norm,
                position: Point::mm(33.0, 15.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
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
                position: Point::mm(34.2, 15.0), // gap = 0.60mm < 1.00mm
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };

    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert!(
        actual
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
            .count()
            >= 11,
        "expected all directional HV clearance violations across all pairs, got {:?}",
        actual.violations
    );
    assert_eq!(actual, expected);
}

#[test]
fn oracle_parity_on_invalid_layers_excluded_from_pairwise_phases() {
    let mut b = Board::builder("invalid_layers", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    // All-layer THT pad right on top of the invalid-layer tracks and vias
    b.add_tht_pad(
        "THT",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.5),
        Nm::from_mm(0.8),
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(15.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            // Two crossing tracks on non-existent LayerId(99) directly over THT pad
            Track {
                net: n1,
                layer: LayerId(99),
                start: Point::mm(5.0, 10.0),
                end: Point::mm(15.0, 10.0),
                width: board.rules.trace_width,
            },
            Track {
                net: n2,
                layer: LayerId(99),
                start: Point::mm(10.0, 5.0),
                end: Point::mm(10.0, 15.0),
                width: board.rules.trace_width,
            },
            // Valid track on TOP
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 5.0),
                end: Point::mm(15.0, 5.0),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![
            // Invalid-layer via sitting directly on top of THT pad and valid track
            Via {
                net: n2,
                position: Point::mm(10.0, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId(99),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Second invalid-layer via overlapping the first
            Via {
                net: n1,
                position: Point::mm(10.0, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(99),
                end_layer: LayerId(99),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };

    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(actual, expected);
    // Must report 4 InvalidLayer violations and 0 Clearance/DrillOverlap from those invalid items
    assert_eq!(
        actual
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::InvalidLayer { .. }))
            .count(),
        4
    );
    assert_eq!(
        actual
            .violations
            .iter()
            .filter(|v| matches!(
                v.kind,
                ViolationKind::Clearance { .. } | ViolationKind::DrillOverlap { .. }
            ))
            .count(),
        0,
        "invalid-layer tracks/vias must be excluded from pairwise DRC phases: {:?}",
        actual.violations
    );
}

#[test]
fn oracle_parity_on_sparse_out_of_order_net_ids_and_unknown_net() {
    let mut board = Board::builder("sparse_nets", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).build();
    let mut net_zero = pcb_core::Net::new(NetId(0), "ZERO");
    net_zero.clearance = Some(Nm::from_um(600));
    let net_42 = pcb_core::Net::new(NetId(42), "FORTY_TWO");
    let mut net_7 = pcb_core::Net::new(NetId(7), "SEVEN");
    net_7.trace_width = Some(Nm::from_um(350));
    board.nets = vec![net_42, net_zero, net_7];

    board.pads = vec![
        pcb_core::Pad {
            id: pcb_core::PadId(1),
            name: "Z1".into(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: Point::mm(4.0, 10.0),
            copper_offset: Point::ORIGIN,
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(NetId(0)),
            drill: None,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        pcb_core::Pad {
            id: pcb_core::PadId(2),
            name: "Z2".into(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: Point::mm(20.0, 10.0),
            copper_offset: Point::ORIGIN,
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(NetId(0)),
            drill: None,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        pcb_core::Pad {
            id: pcb_core::PadId(3),
            name: "S1".into(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: Point::mm(10.0, 4.0),
            copper_offset: Point::ORIGIN,
            shape: pcb_core::PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(0.8),
            },
            rotation_mdeg: 45_000,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(NetId(7)),
            drill: None,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        pcb_core::Pad {
            id: pcb_core::PadId(4),
            name: "S2".into(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: Point::mm(10.0, 16.0),
            copper_offset: Point::ORIGIN,
            shape: pcb_core::PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(0.8),
            },
            rotation_mdeg: 45_000,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(NetId(7)),
            drill: None,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];

    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: NetId(0),
                layer: LayerId::TOP,
                start: Point::mm(4.0, 10.0),
                end: Point::mm(20.0, 10.0),
                width: board.rules.trace_width,
            },
            // Under-width for NetId(7) (0.25mm < 0.35mm override) and crosses NetId(0)
            Track {
                net: NetId(7),
                layer: LayerId::TOP,
                start: Point::mm(10.0, 4.0),
                end: Point::mm(10.0, 16.0),
                width: board.rules.trace_width,
            },
            // Unknown NetId(999) falls back to global board rules
            Track {
                net: NetId(999),
                layer: LayerId::TOP,
                start: Point::mm(15.0, 9.5),
                end: Point::mm(18.0, 9.5),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![],
        zones: vec![],
    };

    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(actual, expected);
    assert!(
        actual
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::TrackWidthTooSmall { .. }))
    );
    assert!(
        actual
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
    );
}

#[test]
fn oracle_parity_on_64_plus_vertex_keyhole_seam_zone_connectivity() {
    use std::f64::consts::TAU;

    let make_ring = |center: Point, r_mm: f64, n: usize| -> Vec<Point> {
        let r_nm = r_mm * 1_000_000.0;
        (0..n)
            .map(|i| {
                let theta = TAU * (i as f64) / (n as f64);
                Point::nm(
                    center.x.0 + (r_nm * theta.cos()).round() as i64,
                    center.y.0 + (r_nm * theta.sin()).round() as i64,
                )
            })
            .collect()
    };

    let outer = make_ring(Point::mm(50.0, 50.0), 40.0, 48);
    let mut inner = make_ring(Point::mm(50.0, 50.0), 15.0, 32);
    inner.reverse();
    let mut verts = Vec::with_capacity(outer.len() + inner.len() + 2);
    verts.extend_from_slice(&outer);
    verts.push(outer[0]);
    verts.extend_from_slice(&inner);
    verts.push(inner[0]);
    let keyhole_poly = Polygon::new(verts);
    assert!(keyhole_poly.vertices.len() >= 64);

    let mut b = Board::builder("keyhole_zone", Rect::from_mm(0.0, 0.0, 100.0, 100.0));
    let gnd = b.add_net("GND");
    // Pad inside copper to the left of the hole (+X ray crosses hole & keyhole seam)
    b.add_smd_circle_pad(
        "G_LEFT",
        Point::mm(20.0, 50.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    // Pad directly ON the keyhole seam (y=50, x=75) -> solid copper!
    b.add_smd_circle_pad(
        "G_SEAM",
        Point::mm(75.0, 50.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    // Pad inside the void (disconnected from the pour)
    b.add_smd_circle_pad(
        "G_VOID",
        Point::mm(50.0, 50.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    // Pad outside the pour, connected via a thermal spoke track touching the outer rim
    b.add_smd_circle_pad(
        "G_OUT",
        Point::mm(50.0, 95.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    // Pad outside the pour whose copper rim touches outer[0] = (90, 50) (exercises pad query_edges_while)
    b.add_smd_circle_pad(
        "G_RIM_PAD",
        Point::mm(90.5, 50.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    // Pad on TOP connected to pour via an edge-touching via at (10 - 0.3, 50) (exercises via query_edges_while)
    b.add_smd_circle_pad(
        "G_VIA_RIM",
        Point::mm(5.0, 50.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: gnd,
                layer: LayerId::BOTTOM,
                start: Point::mm(50.0, 95.0),
                end: Point::mm(50.0, 90.0), // touches outer circle rim at (50, 90)
                width: board.rules.trace_width,
            },
            Track {
                net: gnd,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 50.0),
                end: Point::mm(9.7, 50.0),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![
            Via {
                net: gnd,
                position: Point::mm(50.0, 20.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Via center strictly outside pour at x=9.7mm, copper radius 0.3mm touches outer rim at (10, 50)
            Via {
                net: gnd,
                position: Point::mm(9.7, 50.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::BOTTOM,
            kind: pcb_core::FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![
                FilledPolygon::solid(keyhole_poly),
                // Small < 64-vertex island exercising linear fallback alongside >= 64 BVH
                FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(1.0, 1.0, 4.0, 4.0))),
            ],
        }],
    };

    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(actual, expected);
    // G_LEFT, G_SEAM, G_OUT, G_RIM_PAD, and G_VIA_RIM share the pour -> 1 component; G_VOID is separate -> 1 missing link!
    assert_eq!(actual.ratsnest.len(), 1);
}

#[test]
fn oracle_parity_on_rotated_pads_and_multilayer_tht_npth() {
    let mut b = Board::builder("rot_tht", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    // Rotated pads on TOP
    b.add_pad(
        "R1",
        Point::mm(6.0, 10.0),
        pcb_core::PadShape::Rect {
            width: Nm::from_mm(2.4),
            height: Nm::from_mm(0.8),
        },
        30_000,
        LayerSet::Single(LayerId(0)),
        Some(n1),
        None,
    );
    b.add_pad(
        "R2",
        Point::mm(10.0, 10.0),
        pcb_core::PadShape::Oval {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(0.8),
        },
        135_000,
        LayerSet::Single(LayerId(0)),
        Some(n2),
        None,
    );
    // Partial-layer THT pad (copper only on L0, drill=1.8mm)
    b.add_pad(
        "THT_PARTIAL",
        Point::mm(18.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(0.4),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.8))),
    );
    // Unconnected NPTH
    b.add_pad(
        "NPTH",
        Point::mm(24.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Some(vec![]),
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.2))),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(6.0, 10.0),
            end: Point::mm(18.0, 10.0),
            width: board.rules.trace_width,
        }],
        vias: vec![
            // Blind via on L2..=L3 piercing partial-layer THT drill barrel
            Via {
                net: n1,
                position: Point::mm(18.8, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(2),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Via piercing NPTH drill barrel
            Via {
                net: n2,
                position: Point::mm(24.4, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };

    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(actual, expected);
    // Both same-net Via 0 <-> THT_PARTIAL and foreign Via 1 <-> NPTH emit generalized DrillOverlap (ADR 0019).
    assert_eq!(
        actual
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
            .count(),
        2
    );
    assert_eq!(
        actual
            .violations
            .iter()
            .filter(|v| matches!(
                &v.kind,
                ViolationKind::Clearance { item_a, item_b, .. }
                    if item_a == "via#1(N2)" && item_b == "pad(NPTH)"
            ))
            .count(),
        1
    );
}

#[test]
fn through_via_only_and_degenerate_via_rules_with_oracle_parity() {
    let make_4l_board = |allow_blind_buried_vias: bool| {
        let mut b = Board::builder("via_span_rules", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        let mut board = b.build();
        board.rules.allow_blind_buried_vias = allow_blind_buried_vias;
        (board, n1)
    };

    let make_sol = |board: &Board, n1: NetId, vias: Vec<Via>| RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(2.0, 5.0),
            end: Point::mm(18.0, 5.0),
            width: board.rules.trace_width,
        }],
        vias,
        zones: vec![],
    };

    let make_via = |board: &Board, n1: NetId, x: f64, s: u8, e: u8, diam: Nm| Via {
        net: n1,
        position: Point::mm(x, 5.0),
        diameter: diam,
        drill: board.rules.via_drill,
        start_layer: LayerId(s),
        end_layer: LayerId(e),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };

    // 1. Through (L0..=L3) and reversed through (L3..=L0) are clean under both false and true.
    for allow in [false, true] {
        let (board, n1) = make_4l_board(allow);
        let sol = make_sol(
            &board,
            n1,
            vec![
                make_via(&board, n1, 7.0, 0, 3, board.rules.via_diameter),
                make_via(&board, n1, 13.0, 3, 0, board.rules.via_diameter),
            ],
        );
        let actual = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert_eq!(actual, expected);
        assert!(
            actual.is_clean(),
            "through vias must be clean when allow_blind_buried_vias={allow}: {:?}",
            actual.violations
        );
    }

    // 2. Blind (L0..=L1, L2..=L3, reversed L1..=L0) and buried (L1..=L2) vias:
    //    flagged when allow_blind_buried_vias=false, clean when true.
    for (label, s, e) in [
        ("top_blind", 0u8, 1u8),
        ("rev_top_blind", 1, 0),
        ("buried", 1, 2),
        ("bot_blind", 2, 3),
    ] {
        let (board_disallowed, n1) = make_4l_board(false);
        let sol_dis = make_sol(
            &board_disallowed,
            n1,
            vec![make_via(
                &board_disallowed,
                n1,
                10.0,
                s,
                e,
                board_disallowed.rules.via_diameter,
            )],
        );
        let actual_dis = check_drc(&board_disallowed, &sol_dis);
        assert_eq!(
            actual_dis,
            brute_force_check_drc(&board_disallowed, &sol_dis)
        );
        let errors: Vec<_> = actual_dis
            .violations
            .iter()
            .filter(|v| v.severity == Severity::Error)
            .collect();
        assert_eq!(
            errors.len(),
            1,
            "{label} should produce exactly 1 ViaGeometry error: {:?}",
            actual_dis.violations
        );
        assert!(
            matches!(
                &errors[0].kind,
                ViolationKind::ViaGeometry { reason, .. }
                    if reason.contains("blind/buried") && reason.contains("L0..=L3")
            ),
            "unexpected error for {label}: {:?}",
            errors[0]
        );

        let (board_allowed, n1_a) = make_4l_board(true);
        let sol_ok = make_sol(
            &board_allowed,
            n1_a,
            vec![make_via(
                &board_allowed,
                n1_a,
                10.0,
                s,
                e,
                board_allowed.rules.via_diameter,
            )],
        );
        let actual_ok = check_drc(&board_allowed, &sol_ok);
        assert_eq!(actual_ok, brute_force_check_drc(&board_allowed, &sol_ok));
        assert!(
            actual_ok.is_clean(),
            "{label} should be clean when allow_blind_buried_vias=true: {:?}",
            actual_ok.violations
        );
    }

    // 3. Degenerate same-layer via (L1..=L1) on a 4-layer board:
    //    flagged unconditionally under BOTH false and true, with NO double-reporting.
    for allow in [false, true] {
        let (board, n1) = make_4l_board(allow);
        let sol = make_sol(
            &board,
            n1,
            vec![make_via(&board, n1, 10.0, 1, 1, board.rules.via_diameter)],
        );
        let actual = check_drc(&board, &sol);
        assert_eq!(actual, brute_force_check_drc(&board, &sol));
        let errors: Vec<_> = actual
            .violations
            .iter()
            .filter(|v| v.severity == Severity::Error)
            .collect();
        assert_eq!(
            errors.len(),
            1,
            "degenerate same-layer via must report exactly 1 error (allow={allow}): {:?}",
            actual.violations
        );
        assert!(matches!(
            &errors[0].kind,
            ViolationKind::ViaGeometry { reason, .. } if reason.contains("degenerate same-layer")
        ));
    }

    // 4. Independent reporting alongside undersized via diameter (neither masks the other).
    let (board_dis, n1) = make_4l_board(false);
    let undersized_diam = Nm::from_um(450); // < default 600um
    let sol_both = make_sol(
        &board_dis,
        n1,
        vec![
            make_via(&board_dis, n1, 7.0, 0, 1, undersized_diam),
            make_via(&board_dis, n1, 13.0, 1, 1, undersized_diam),
        ],
    );
    let rep_both = check_drc(&board_dis, &sol_both);
    assert_eq!(rep_both, brute_force_check_drc(&board_dis, &sol_both));
    let via0_geom = rep_both
        .violations
        .iter()
        .filter(|v| matches!(&v.kind, ViolationKind::ViaGeometry { item, .. } if item.starts_with("via#0")))
        .count();
    let via1_geom = rep_both
        .violations
        .iter()
        .filter(|v| matches!(&v.kind, ViolationKind::ViaGeometry { item, .. } if item.starts_with("via#1")))
        .count();
    assert_eq!(
        via0_geom, 2,
        "undersized blind via must emit both diameter and span ViaGeometry: {:?}",
        rep_both.violations
    );
    assert_eq!(
        via1_geom, 2,
        "undersized degenerate via must emit both diameter and degenerate ViaGeometry: {:?}",
        rep_both.violations
    );

    // 5. 1-layer board: top == bottom == L0 satisfies is_through and is NOT degenerate.
    let mut b1 = Board::builder("one_layer", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(1);
    let n1l = b1.add_net("N1");
    b1.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1l),
    );
    b1.add_smd_circle_pad(
        "P2",
        Point::mm(18.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1l),
    );
    let board1 = b1.build();
    let sol1 = make_sol(
        &board1,
        n1l,
        vec![make_via(
            &board1,
            n1l,
            10.0,
            0,
            0,
            board1.rules.via_diameter,
        )],
    );
    let rep1 = check_drc(&board1, &sol1);
    assert_eq!(rep1, brute_force_check_drc(&board1, &sol1));
    assert!(
        rep1.is_clean(),
        "1-layer board L0..=L0 via should be clean: {:?}",
        rep1.violations
    );

    // 6. 2-layer board boundary: L0..=L1 / L1..=L0 clean; L0..=L0 degenerate under both false and true.
    for allow in [false, true] {
        let mut b2 = Board::builder("two_layer", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(2);
        let n2l = b2.add_net("N1");
        b2.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n2l),
        );
        b2.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n2l),
        );
        let mut board2 = b2.build();
        board2.rules.allow_blind_buried_vias = allow;
        let sol2_ok = make_sol(
            &board2,
            n2l,
            vec![
                make_via(&board2, n2l, 7.0, 0, 1, board2.rules.via_diameter),
                make_via(&board2, n2l, 13.0, 1, 0, board2.rules.via_diameter),
            ],
        );
        let rep2_ok = check_drc(&board2, &sol2_ok);
        assert_eq!(rep2_ok, brute_force_check_drc(&board2, &sol2_ok));
        assert!(rep2_ok.is_clean(), "unexpected: {:?}", rep2_ok.violations);

        let sol2_deg = make_sol(
            &board2,
            n2l,
            vec![make_via(
                &board2,
                n2l,
                10.0,
                0,
                0,
                board2.rules.via_diameter,
            )],
        );
        let rep2_deg = check_drc(&board2, &sol2_deg);
        assert_eq!(rep2_deg, brute_force_check_drc(&board2, &sol2_deg));
        let deg_errors: Vec<_> = rep2_deg
            .violations
            .iter()
            .filter(|v| v.severity == Severity::Error)
            .collect();
        assert_eq!(
            deg_errors.len(),
            1,
            "2-layer degenerate via must emit exactly 1 error (allow={allow}): {:?}",
            rep2_deg.violations
        );
        assert!(matches!(
            &deg_errors[0].kind,
            ViolationKind::ViaGeometry { reason, .. } if reason.contains("degenerate same-layer")
        ));
    }
}

#[test]
fn filled_zone_drc_and_oracle_parity_across_all_categories() {
    use std::f64::consts::TAU;

    let make_circle = |cx: f64, cy: f64, r_mm: f64, sides: usize| -> Polygon {
        let r_nm = r_mm * 1_000_000.0;
        let cx_nm = (cx * 1_000_000.0).round() as i64;
        let cy_nm = (cy * 1_000_000.0).round() as i64;
        Polygon::new(
            (0..sides)
                .map(|i| {
                    let theta = TAU * (i as f64) / (sides as f64);
                    Point::nm(
                        cx_nm + (r_nm * theta.cos()).round() as i64,
                        cy_nm + (r_nm * theta.sin()).round() as i64,
                    )
                })
                .collect(),
        )
    };

    let mut b = Board::builder("zone_drc_full", Rect::from_mm(0.0, 0.0, 60.0, 40.0)).layers(2);
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let sig = b.add_net("SIG");

    // Board cutout at [42, 46] x [28, 32]
    b.add_cutout(Polygon::from_rect(Rect::from_mm(42.0, 28.0, 46.0, 32.0)));

    // Rectangular keepout at [14, 18] x [14, 18] on BOTTOM (flush cutout should pass; penetrating should fail)
    b.add_keepout(
        "KO_RECT",
        Rect::from_mm(14.0, 14.0, 18.0, 18.0),
        LayerSet::Single(LayerId::BOTTOM),
    );
    // Circular keepout centered at (30, 16), r = 2 mm on BOTTOM
    let circ_ko_poly = make_circle(30.0, 16.0, 2.0, 32);
    b.add_polygon_keepout(
        "KO_CIRC",
        circ_ko_poly.clone(),
        LayerSet::Single(LayerId::BOTTOM),
    );

    // Foreign pad (SIG) near zone#0[0] on BOTTOM (clearance 0.25 mm < zone#0 override 0.50 mm)
    b.add_smd_circle_pad(
        "P_FOREIGN",
        Point::mm(5.0, 20.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(sig),
    );
    // Unconnected NPTH pad on all layers near zone#0[0]
    b.add_tht_pad(
        "MH1",
        Point::mm(5.0, 25.0),
        Nm::from_mm(1.0),
        Nm::from_mm(1.0),
        None,
    );

    let board = b.build();

    // Build >= 64-vertex Keyhole Seam pour on BOTTOM with a flush circular keepout cutout (+-1nm jitter)
    // around KO_CIRC (30, 16, r=2) and a flush rectangular cutout around KO_RECT [14,18]x[14,18] -> Wait:
    // let's make island 0 a >= 64-vertex keyhole pour around KO_CIRC (30,16) that is flush with KO_CIRC (+-1nm)
    // and clean on BoardEdge/Keepout, while island 1 penetrates KO_RECT by 15 nm and island 2 encloses the cutout!
    let mut inner_circ = circ_ko_poly.vertices.clone();
    inner_circ[1..].reverse();
    for (i, pt) in inner_circ.iter_mut().enumerate() {
        let j = if i % 2 == 0 { 1 } else { -1 };
        pt.x.0 += j;
        pt.y.0 -= j;
    }
    let outer_circ = make_circle(30.0, 16.0, 6.0, 48);
    let mut kh_verts = Vec::with_capacity(outer_circ.vertices.len() + inner_circ.len() + 2);
    kh_verts.extend_from_slice(&outer_circ.vertices);
    kh_verts.push(outer_circ.vertices[0]);
    kh_verts.extend_from_slice(&inner_circ);
    kh_verts.push(inner_circ[0]);
    let keyhole_flush_circ = Polygon::new(kh_verts);
    assert!(keyhole_flush_circ.vertices.len() >= 64);

    // Island penetrating KO_RECT by 15 nm on its left edge (x = 14.000015 mm)
    let pen_rect_island = Polygon::from_rect(Rect::new(
        Point::mm(8.0, 14.0),
        Point::nm(14_000_015, 18_000_000),
    ));
    // Island touching P_FOREIGN (at (5, 20), r=0.5 -> right edge 5.5) at x=5.8 -> 0.3 mm < zone clearance 0.5 mm!
    // Also 0.3 mm from MH1 (at (5, 25), r=0.5 -> right edge 5.5) at x=5.8 -> 0.3 mm < 0.5 mm!
    let clr_override_island = Polygon::from_rect(Rect::from_mm(5.8, 19.0, 9.0, 26.0));
    // Island enclosing the [42, 46] x [28, 32] cutout
    let enclosing_cutout_island = Polygon::from_rect(Rect::from_mm(40.0, 26.0, 48.0, 34.0));
    // Degenerate < 3-vertex polygon (must be skipped in geometric checks)
    let degen_poly = Polygon::new(vec![Point::mm(0.0, 0.0), Point::mm(1.0, 0.0)]);

    let sol = RoutingSolution {
        tracks: vec![
            // Foreign SIG track on BOTTOM at x=9.25 (width 0.25 -> left edge 9.125 -> 0.125mm from clr_override_island x=9.0 < 0.5mm)
            Track {
                net: sig,
                layer: LayerId::BOTTOM,
                start: Point::mm(9.25, 20.0),
                end: Point::mm(9.25, 24.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![
            // Foreign SIG via at (9.4, 25.0), diam 0.6 -> left edge 9.1 -> 0.1mm from clr_override_island x=9.0 < 0.5mm
            Via {
                net: sig,
                position: Point::mm(9.4, 25.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![
            // zone#0: GND on BOTTOM with 0.5 mm per-zone clearance override and multiple islands + degenerate polygon
            FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.5)),
                polygons: vec![
                    FilledPolygon::solid(keyhole_flush_circ),
                    FilledPolygon::solid(pen_rect_island),
                    FilledPolygon::solid(clr_override_island),
                    FilledPolygon::solid(enclosing_cutout_island),
                    FilledPolygon::solid(degen_poly),
                ],
            },
            // zone#1: VCC on BOTTOM with clearance=None, 0.35 mm away from zone#0[2] (x=5.8..9.0 -> x=5.0..5.45)
            // Violates zone#0's 0.5 mm override (0.35 mm < 0.5 mm), even though 0.35 mm > board 0.2 mm!
            FilledZone {
                net: vcc,
                layer: LayerId::BOTTOM,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 21.5, 5.45, 23.5,
                )))],
            },
            // zone#2: invalid layer (must emit InvalidLayer "zone#2(N2)" and be excluded from geometric checks)
            FilledZone {
                net: vcc,
                layer: LayerId(99),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    0.0, 0.0, 60.0, 40.0,
                )))],
            },
        ],
    };

    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(
        actual, expected,
        "indexed DRC must match brute-force oracle 1:1"
    );

    // Verify expected violation categories and labels:
    // 1. InvalidLayer on zone#2(N2) (and NO BoardEdge/Keepout/Clearance from zone#2)
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::InvalidLayer { layer, item }
            if *layer == LayerId(99) && item == "zone#2(N2)"
    )));
    assert!(!actual.violations.iter().any(|v| match &v.kind {
        ViolationKind::BoardEdge { item, .. } | ViolationKind::Keepout { item, .. } => {
            item.starts_with("zone#2")
        }
        ViolationKind::Clearance { item_a, item_b, .. } => {
            item_a.starts_with("zone#2") || item_b.starts_with("zone#2")
        }
        _ => false,
    }));

    // 2. Flush circular keepout on zone#0[0] must NOT trigger Keepout violation
    assert!(!actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Keepout { keepout, item, .. }
            if keepout == "KO_CIRC" && item == "zone#0[0](N1)"
    )));

    // 3. Penetrating rect keepout (15 nm > 10 nm) on zone#0[1] MUST trigger Keepout
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Keepout { keepout, item, .. }
            if keepout == "KO_RECT" && item == "zone#0[1](N1)"
    )));

    // 4. Enclosed cutout on zone#0[3] MUST trigger BoardEdge
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::BoardEdge { item, actual_nm, .. }
            if item == "zone#0[3](N1)" && *actual_nm == 0
    )));

    // 5. Per-zone clearance override (0.5 mm) catches Track, foreign Pad, NPTH Pad, Via, and foreign Zone!
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, required_nm, .. }
            if item_a == "zone#0[2](N1)" && item_b == "track#0(N3)" && *required_nm == 500_000
    )));
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, required_nm, .. }
            if item_a == "zone#0[2](N1)" && item_b == "pad(P_FOREIGN)" && *required_nm == 500_000
    )));
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, required_nm, .. }
            if item_a == "zone#0[2](N1)" && item_b == "pad(MH1)" && *required_nm == 500_000
    )));
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, required_nm, .. }
            if item_a == "zone#0[2](N1)" && item_b == "via#0(N3)" && *required_nm == 500_000
    )));
    assert!(actual.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, required_nm, .. }
            if item_a == "zone#0[2](N1)" && item_b == "zone#1[0](N2)" && *required_nm == 500_000
    )));
}

#[test]
fn route_metrics_completion_ratio_handles_zero_partial_and_full() {
    let mut m = RouteMetrics::default();
    assert_eq!(m.completion_ratio(), 1.0);
    m.total_nets = 5;
    m.routed_nets = 2;
    assert!((m.completion_ratio() - 0.4).abs() < 1e-12);
    m.routed_nets = 5;
    assert_eq!(m.completion_ratio(), 1.0);
}

#[test]
fn indexed_zone_helpers_catch_keepouts_board_edge_and_clearances() {
    // 72-vertex circular copper pour triggers IndexedPolygon BVH fast paths (>= 64 verts).
    let make_circle = |cx: f64, cy: f64, r: f64, n: usize| -> Polygon {
        let verts = (0..n)
            .map(|i| {
                let a = 2.0 * std::f64::consts::PI * (i as f64) / (n as f64);
                Point::mm(cx + r * a.cos(), cy + r * a.sin())
            })
            .collect();
        Polygon::new(verts)
    };

    let mut b = Board::builder("indexed_zone_drc", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
    let n1 = b.add_net("GND");
    let n2 = b.add_net("SIG");
    // Foreign pad near the edge of the circle pour at (20, 20), r=8 -> edge at x=28
    b.add_smd_circle_pad(
        "P_NEAR",
        Point::mm(28.5, 20.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n2),
    );
    // Rectangular keepout overlapping the pour
    b.add_keepout(
        "KO_RECT",
        Rect::from_mm(18.0, 18.0, 22.0, 22.0),
        LayerSet::All,
    );
    // Polygonal keepout (CCW triangle) overlapping the pour
    b.add_polygon_keepout(
        "KO_POLY",
        Polygon::new(vec![
            Point::mm(13.0, 19.0),
            Point::mm(16.0, 19.0),
            Point::mm(14.5, 22.0),
        ]),
        LayerSet::All,
    );
    let board = b.build();

    let big_circle = make_circle(20.0, 20.0, 8.0, 72);
    let edge_circle = make_circle(3.0, 20.0, 2.9, 72); // 0.1 mm from left board edge (< 0.3 mm rule)
    let foreign_circle = make_circle(20.0, 31.1, 3.0, 72); // 0.1 mm from big_circle at y=28.0..28.1

    let sol = RoutingSolution {
        tracks: vec![Track {
            net: n2,
            layer: LayerId::TOP,
            start: Point::mm(20.0, 11.8), // 0.2 mm from big_circle bottom y=12.0, half-width 0.125 -> 0.075 mm gap
            end: Point::mm(25.0, 11.8),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![Via {
            net: n2,
            position: Point::mm(11.6, 20.0), // 0.4 mm from x=12.0, radius 0.3 -> 0.1 mm gap
            diameter: Nm::from_mm(0.6),
            drill: Nm::from_mm(0.3),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![
            FilledZone {
                net: n1,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![
                    FilledPolygon::solid(big_circle),
                    FilledPolygon::solid(edge_circle),
                ],
            },
            FilledZone {
                net: n2,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(foreign_circle)],
            },
        ],
    };

    let report = check_drc(&board, &sol);
    assert!(report.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Keepout { keepout, .. } if keepout == "KO_RECT"
    )));
    assert!(report.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Keepout { keepout, .. } if keepout == "KO_POLY"
    )));
    assert!(
        report
            .violations
            .iter()
            .any(|v| matches!(&v.kind, ViolationKind::BoardEdge { .. }))
    );
    assert!(report.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, .. }
            if item_a.starts_with("zone#0") && item_b.contains("track#0")
    )));
    assert!(report.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, .. }
            if item_a.starts_with("zone#0") && item_b.contains("P_NEAR")
    )));
    assert!(report.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, .. }
            if item_a.starts_with("zone#0") && item_b.contains("via#0")
    )));
    assert!(report.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, .. }
            if item_a.starts_with("zone#0") && item_b.starts_with("zone#1")
    )));
}

#[test]
fn zone_to_zone_electrical_contact_and_keyhole_seam_void_oracle_parity() {
    let make_circle = |cx: f64, cy: f64, r: f64, n: usize| -> Polygon {
        let verts = (0..n)
            .map(|i| {
                let theta = std::f64::consts::TAU * (i as f64) / (n as f64);
                Point::mm(cx + r * theta.cos(), cy + r * theta.sin())
            })
            .collect();
        Polygon::new(verts)
    };

    let mut b = Board::builder("zone_contact", Rect::from_mm(0.0, 0.0, 100.0, 100.0)).layers(2);
    let n_overlap = b.add_net("OVERLAP_POURS");
    let n_teardrop = b.add_net("TEARDROP_BRIDGE");
    let n_islands = b.add_net("MULTI_ISLAND");
    let n_void = b.add_net("VOID_ISOLATED");
    let n_diff_layer = b.add_net("DIFF_LAYER");

    // 1. Overlapping pours on TOP connecting P1 and P2.
    b.add_smd_circle_pad(
        "O1",
        Point::mm(5.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_overlap),
    );
    b.add_smd_circle_pad(
        "O2",
        Point::mm(19.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_overlap),
    );

    // 2. Teardrop-to-pour bridge within 10 nm contact tolerance (exact 8 nm gap).
    b.add_smd_circle_pad(
        "T1",
        Point::mm(5.0, 25.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_teardrop),
    );
    b.add_smd_circle_pad(
        "T2",
        Point::mm(19.0, 25.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_teardrop),
    );

    // 3. Multi-island same-FilledZone overlapping polygons connecting I1 and I2.
    b.add_smd_circle_pad(
        "I1",
        Point::mm(5.0, 40.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_islands),
    );
    b.add_smd_circle_pad(
        "I2",
        Point::mm(19.0, 40.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_islands),
    );

    // 4. 64+-vertex keyhole-seam annulus with non-touching island inside interior void.
    b.add_smd_circle_pad(
        "V_OUTER",
        Point::mm(45.0, 60.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_void),
    );
    b.add_smd_circle_pad(
        "V_INNER",
        Point::mm(60.0, 60.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_void),
    );

    // 5. Overlapping pours on different layers (TOP vs BOTTOM) must stay disconnected.
    b.add_smd_circle_pad(
        "D1",
        Point::mm(5.0, 80.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_diff_layer),
    );
    b.add_smd_circle_pad(
        "D2",
        Point::mm(19.0, 80.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(n_diff_layer),
    );

    let board = b.build();

    // Keyhole-seam annulus centered at (60, 60), outer R=18mm (48 verts), inner void R=8mm (32 verts).
    let outer = make_circle(60.0, 60.0, 18.0, 48);
    let mut inner = make_circle(60.0, 60.0, 8.0, 32);
    inner.vertices.reverse();
    let mut keyhole_verts = Vec::with_capacity(outer.vertices.len() + inner.vertices.len() + 2);
    keyhole_verts.extend_from_slice(&outer.vertices);
    keyhole_verts.push(outer.vertices[0]);
    keyhole_verts.extend_from_slice(&inner.vertices);
    keyhole_verts.push(inner.vertices[0]);
    let keyhole_annulus = Polygon::new(keyhole_verts);
    assert!(keyhole_annulus.vertices.len() >= 64);
    let void_island = Polygon::from_rect(Rect::from_mm(57.0, 57.0, 63.0, 63.0));

    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![
            // Net 1: two separate FilledZones overlapping at x=11..13.
            FilledZone {
                net: n_overlap,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    4.0, 8.0, 13.0, 12.0,
                )))],
            },
            FilledZone {
                net: n_overlap,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    11.0, 8.0, 20.0, 12.0,
                )))],
            },
            // Net 2: teardrop triangle ending 8 nm from pour (<= 10 nm CONTACT_EPS_NM).
            FilledZone {
                net: n_teardrop,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                    Point::mm(4.5, 24.0),
                    Point::nm(10_000_000, 25_000_000),
                    Point::mm(4.5, 26.0),
                ]))],
            },
            FilledZone {
                net: n_teardrop,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect {
                    min: Point::nm(10_000_008, 23_000_000),
                    max: Point::mm(20.0, 27.0),
                }))],
            },
            // Net 3: single FilledZone with two overlapping island polygons.
            FilledZone {
                net: n_islands,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![
                    FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(4.0, 38.0, 13.0, 42.0))),
                    FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(12.0, 38.0, 20.0, 42.0))),
                ],
            },
            // Net 4: 82-vertex keyhole-seam annulus + isolated island inside its void.
            FilledZone {
                net: n_void,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![
                    FilledPolygon::solid(keyhole_annulus),
                    FilledPolygon::solid(void_island),
                ],
            },
            // Net 5: overlapping xy regions on different layers (TOP vs BOTTOM).
            FilledZone {
                net: n_diff_layer,
                layer: LayerId::TOP,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    4.0, 78.0, 14.0, 82.0,
                )))],
            },
            FilledZone {
                net: n_diff_layer,
                layer: LayerId::BOTTOM,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    10.0, 78.0, 20.0, 82.0,
                )))],
            },
        ],
    };

    let report = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(
        report, expected,
        "Zone-to-Zone connectivity oracle parity mismatch"
    );

    let conn = pcb_drc::connectivity::check_connectivity(&board, &sol);
    let (expected_conn, _) = brute_force_check_connectivity(&board, &sol);
    assert_eq!(conn.len(), expected_conn.len());
    for (got, exp) in conn.iter().zip(&expected_conn) {
        assert_eq!(got.net, exp.net);
        assert_eq!(got.component_count, exp.component_count);
        assert_eq!(got.missing_links, exp.missing_links);
    }

    let is_conn = |net: NetId| conn.iter().find(|c| c.net == net).unwrap().is_connected();
    assert!(is_conn(n_overlap), "overlapping pours must connect");
    assert!(
        is_conn(n_teardrop),
        "teardrop within 10 nm of pour must connect"
    );
    assert!(
        is_conn(n_islands),
        "overlapping islands in same FilledZone must connect"
    );
    assert!(
        !is_conn(n_void),
        "island inside keyhole-seam void must stay isolated"
    );
    assert!(
        !is_conn(n_diff_layer),
        "pours on different layers must stay isolated"
    );
}

#[test]
fn keepout_restrictions_enforce_tracks_vias_pours_and_teardrops_with_oracle_parity() {
    use pcb_core::{FilledZoneKind, KeepoutRestrictions};

    let mut b = Board::builder("ko_flags", Rect::from_mm(0.0, 0.0, 60.0, 30.0)).layers(4);
    let n1 = b.add_net("SIG");

    // Three disjoint keepouts on L0: pour-only (x=5..15), track-only (x=22..32), via-only (x=40..50).
    b.add_keepout_with_restrictions(
        "KO_POUR_ONLY",
        Rect::from_mm(5.0, 5.0, 15.0, 25.0),
        LayerSet::Single(LayerId(0)),
        KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    );
    b.add_keepout_with_restrictions(
        "KO_TRACK_ONLY",
        Rect::from_mm(22.0, 5.0, 32.0, 25.0),
        LayerSet::Single(LayerId(0)),
        KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    );
    b.add_keepout_with_restrictions(
        "KO_VIA_ONLY",
        Rect::from_mm(40.0, 5.0, 50.0, 25.0),
        LayerSet::Single(LayerId(1)),
        KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    );
    let board = b.build();
    assert!(board.validate().is_ok());

    let sol = RoutingSolution {
        tracks: vec![
            // Track inside pour-only (allowed)
            Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(7.0, 8.0),
                end: Point::mm(13.0, 8.0),
                width: Nm::from_mm(0.25),
            },
            // Track inside track-only (VIOLATION)
            Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(24.0, 8.0),
                end: Point::mm(30.0, 8.0),
                width: Nm::from_mm(0.25),
            },
            // Track inside via-only on L1 (allowed)
            Track {
                net: n1,
                layer: LayerId(1),
                start: Point::mm(42.0, 8.0),
                end: Point::mm(48.0, 8.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![
            // Via inside pour-only (allowed)
            Via {
                net: n1,
                position: Point::mm(10.0, 12.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Via inside track-only (allowed)
            Via {
                net: n1,
                position: Point::mm(27.0, 12.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Through-via whose span overlaps L1 inside KO_VIA_ONLY (VIOLATION)
            Via {
                net: n1,
                position: Point::mm(45.0, 12.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![
            // Pour inside pour-only (VIOLATION)
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    8.0, 15.0, 12.0, 18.0,
                )))],
            },
            // Teardrop inside pour-only (allowed!)
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Teardrop,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    8.0, 20.0, 12.0, 22.0,
                )))],
            },
            // Pour inside track-only (allowed!)
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    25.0, 15.0, 29.0, 18.0,
                )))],
            },
            // Teardrop inside track-only (VIOLATION!)
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Teardrop,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    25.0, 20.0, 29.0, 22.0,
                )))],
            },
            // Pour + Teardrop inside via-only on L1 (both allowed!)
            FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    43.0, 15.0, 47.0, 18.0,
                )))],
            },
            FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: FilledZoneKind::Teardrop,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    43.0, 20.0, 47.0, 22.0,
                )))],
            },
        ],
    };

    let report = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(
        report, expected,
        "KeepoutRestrictions DRC oracle parity mismatch"
    );

    let ko_violations: Vec<(&str, &str)> = report
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Keepout { keepout, item, .. } => Some((keepout.as_str(), item.as_str())),
            _ => None,
        })
        .collect();
    assert_eq!(
        ko_violations,
        vec![
            ("KO_TRACK_ONLY", "track#1(N1)"),
            ("KO_VIA_ONLY", "via#2(N1)"),
            ("KO_POUR_ONLY", "zone#0[0](N1)"),
            ("KO_TRACK_ONLY", "zone#3[0](N1)"),
        ]
    );
}

#[test]
fn three_zone_bridge_connectivity_with_nonzero_offset_matches_oracle() {
    use pcb_core::{FilledZoneKind, PadShape};

    let mut b = Board::builder("z3_bridge", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(2);
    let n1 = b.add_net("N1");
    // Add 3 pads + a dummy track + a dummy via on N1 so z_off >= 5, exercising non-trivial
    // `z_off + zi` / `z_off + zj` union-find indices across a 3-zone bridge.
    let rect_pad = PadShape::Rect {
        width: Nm::from_mm(1.0),
        height: Nm::from_mm(1.0),
    };
    b.add_pad(
        "P1",
        Point::mm(5.0, 10.0),
        rect_pad.clone(),
        0,
        LayerSet::Single(LayerId(0)),
        Some(n1),
        None,
    );
    b.add_pad(
        "P2",
        Point::mm(25.0, 10.0),
        rect_pad.clone(),
        0,
        LayerSet::Single(LayerId(0)),
        Some(n1),
        None,
    );
    b.add_pad(
        "P3",
        Point::mm(5.0, 15.0),
        rect_pad.clone(),
        0,
        LayerSet::Single(LayerId(0)),
        Some(n1),
        None,
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.0),
            end: Point::mm(5.0, 15.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![Via {
            net: n1,
            position: Point::mm(5.0, 13.0),
            diameter: Nm::from_mm(0.6),
            drill: Nm::from_mm(0.3),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![
            // Zone 0 touches P1
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    4.0, 9.0, 11.0, 11.0,
                )))],
            },
            // Zone 1 bridges Zone 0 and Zone 2 (touches neither pad)
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    11.0, 9.0, 19.0, 11.0,
                )))],
            },
            // Zone 2 touches P2
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    19.0, 9.0, 26.0, 11.0,
                )))],
            },
        ],
    };

    let report = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(report, expected);
    assert!(report.is_clean(), "3-zone bridge should connect N1 cleanly");

    // 2-pad, 0-track, 0-via, 4-zone chain: `z_off = 2` while zone indices reach `3 > z_off`,
    // so any `+ -> -` or `+ -> *` mutation in `z_off + zi` / `z_off + zj` immediately fails.
    let mut b2 = Board::builder("z4_chain", Rect::from_mm(0.0, 0.0, 50.0, 20.0)).layers(2);
    let m1 = b2.add_net("M1");
    b2.add_pad(
        "Q1",
        Point::mm(5.0, 10.0),
        rect_pad.clone(),
        0,
        LayerSet::Single(LayerId(0)),
        Some(m1),
        None,
    );
    b2.add_pad(
        "Q2",
        Point::mm(35.0, 10.0),
        rect_pad,
        0,
        LayerSet::Single(LayerId(0)),
        Some(m1),
        None,
    );
    let board2 = b2.build();
    let sol2 = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: m1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    4.0, 9.0, 12.0, 11.0,
                )))],
            },
            FilledZone {
                net: m1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    12.0, 9.0, 20.0, 11.0,
                )))],
            },
            FilledZone {
                net: m1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    20.0, 9.0, 28.0, 11.0,
                )))],
            },
            FilledZone {
                net: m1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    28.0, 9.0, 36.0, 11.0,
                )))],
            },
        ],
    };
    let report2 = check_drc(&board2, &sol2);
    let expected2 = brute_force_check_drc(&board2, &sol2);
    assert_eq!(report2, expected2);
    assert!(report2.is_clean(), "4-zone chain should connect M1 cleanly");
}

#[test]
fn zone_clearance_and_board_edge_exact_1nm_epsilon_and_zero_clearance_shorts() {
    use pcb_core::{DesignRules, FilledZoneKind, PadShape};

    // 1. Exact `actual == req - 1 nm` passes (0 violations), `actual == req - 2 nm` violates
    //    across all 5 checks: board edge (7a), zone-track (7b), zone-pad (7c), zone-via (7d),
    //    and zone-zone (7e).
    let req = 200_000i64; // 0.2 mm
    let edge_req = 500_000i64; // 0.5 mm
    let mut b = Board::builder("eps_1nm", Rect::from_mm(0.0, 0.0, 30.0, 30.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm(200_000),
            clearance: Nm(req),
            via_diameter: Nm(600_000),
            via_drill: Nm(300_000),
            edge_clearance: Nm(edge_req),
            ..DesignRules::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    // Pad on N2 (1mm x 1mm rect -> left edge at x = 15_000_000 - 500_000 = 14_500_000).
    b.add_pad(
        "P_N2",
        Point::nm(15_000_000, 10_000_000),
        PadShape::Rect {
            width: Nm(1_000_000),
            height: Nm(1_000_000),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(n2),
        None,
    );
    let board = b.build();

    for (delta_nm, expect_violations) in [(1i64, 0usize), (2i64, 5usize)] {
        let gap = req - delta_nm;
        let edge_margin = edge_req - delta_nm;
        let sol = RoutingSolution {
            tracks: vec![Track {
                // Track center at y = 5_000_000, half_w = 100_000 -> top copper at 5_100_000.
                net: n2,
                layer: LayerId(0),
                start: Point::nm(6_000_000, 5_000_000),
                end: Point::nm(8_000_000, 5_000_000),
                width: Nm(200_000),
            }],
            vias: vec![Via {
                // Via center at (10_000_000, 16_000_000), half_d = 300_000 -> bottom at 15_700_000.
                net: n2,
                position: Point::nm(10_000_000, 16_000_000),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            }],
            zones: vec![
                // Zone 0 (N1): board edge margin = edge_margin on left (x = edge_margin)
                FilledZone {
                    net: n1,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(edge_margin, 20_000_000),
                        Point::nm(3_000_000, 22_000_000),
                    )))],
                },
                // Zone 1 (N1): bottom edge at 5_100_000 + gap -> gap from track on N2
                FilledZone {
                    net: n1,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(6_000_000, 5_100_000 + gap),
                        Point::nm(8_000_000, 7_000_000),
                    )))],
                },
                // Zone 2 (N1): right edge at 14_500_000 - gap -> gap from pad P_N2
                FilledZone {
                    net: n1,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(12_000_000, 9_500_000),
                        Point::nm(14_500_000 - gap, 10_500_000),
                    )))],
                },
                // Zone 3 (N1): top edge at 15_700_000 - gap -> gap from via on N2
                FilledZone {
                    net: n1,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(9_000_000, 14_000_000),
                        Point::nm(11_000_000, 15_700_000 - gap),
                    )))],
                },
                // Zone 4 (N1) & Zone 5 (N2): separated by `gap`
                FilledZone {
                    net: n1,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(20_000_000, 20_000_000),
                        Point::nm(22_000_000, 22_000_000),
                    )))],
                },
                FilledZone {
                    net: n2,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(22_000_000 + gap, 20_000_000),
                        Point::nm(24_000_000, 22_000_000),
                    )))],
                },
            ],
        };
        let report = check_drc(&board, &sol);
        let expected = brute_force_check_drc(&board, &sol);
        assert_eq!(report, expected);
        let non_conn: Vec<_> = report
            .violations
            .iter()
            .filter(|v| {
                v.severity == Severity::Error
                    && !matches!(
                        v.kind,
                        ViolationKind::UnconnectedNet { .. }
                            | ViolationKind::DeadCopperIsland { .. }
                    )
            })
            .collect();
        assert_eq!(
            non_conn.len(),
            expect_violations,
            "delta={delta_nm}nm expected {expect_violations} violations, got {non_conn:?}"
        );
    }

    // 2. Zero-clearance (`req == 0`) board where track and via centers lie OUTSIDE the zone
    //    but their copper half-width / half-diameter overlaps the zone -> must report shorts
    //    (kills `(half_w + req)` `+ -> *` and `(half_d + req)` `+ -> *`).
    let mut b0 = Board::builder("zero_clr_short", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm(200_000),
            clearance: Nm::ZERO,
            via_diameter: Nm(600_000),
            via_drill: Nm(300_000),
            edge_clearance: Nm::ZERO,
            ..DesignRules::default()
        });
    let z_n1 = b0.add_net("N1");
    let z_n2 = b0.add_net("N2");
    let board0 = b0.build();
    let sol0 = RoutingSolution {
        tracks: vec![Track {
            // Center 50_000 nm outside zone edge (x=5_000_000), half_w=100_000 nm -> 50_000 nm overlap!
            net: z_n2,
            layer: LayerId(0),
            start: Point::nm(5_050_000, 6_000_000),
            end: Point::nm(5_050_000, 8_000_000),
            width: Nm(200_000),
        }],
        vias: vec![Via {
            // Center 100_000 nm outside zone edge (y=10_000_000), half_d=300_000 nm -> 200_000 nm overlap!
            net: z_n2,
            position: Point::nm(3_000_000, 10_100_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![FilledZone {
            net: z_n1,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                2.0, 5.0, 5.0, 10.0,
            )))],
        }],
    };
    let rep0 = check_drc(&board0, &sol0);
    assert_eq!(rep0, brute_force_check_drc(&board0, &sol0));
    let clr_count = rep0
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
        .count();
    assert_eq!(
        clr_count, 2,
        "expected both zero-clearance copper overlaps (track + via) to be flagged"
    );
}

#[test]
fn empty_cutout_alongside_valid_cutout_preserves_zone_board_edge_checks() {
    use pcb_core::{DesignRules, FilledZoneKind};

    let cutout_a = Polygon::from_rect(Rect::from_mm(10.0, 10.0, 14.0, 14.0));
    let cutout_b = Polygon::from_rect(Rect::from_mm(26.0, 10.0, 30.0, 14.0));

    let make_board = |cutouts: Vec<Polygon>| {
        let mut b = Board::builder("empty_cutout_zone", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
            .layers(2)
            .rules(DesignRules {
                edge_clearance: Nm::from_mm(0.5),
                ..DesignRules::default()
            });
        let net = b.add_net("N1");
        let mut board = b.build();
        board.cutouts = cutouts;
        (board, net)
    };

    // Case 1: valid cutout A, empty cutout, valid cutout B, trailing empty cutout.
    let (board, net) = make_board(vec![
        cutout_a.clone(),
        Polygon::new(Vec::new()),
        cutout_b.clone(),
        Polygon::new(Vec::new()),
    ]);

    let island_clean = Polygon::from_rect(Rect::from_mm(2.0, 20.0, 38.0, 36.0));
    // 0.2 mm from cutout_b (x=30.0) < 0.5 mm required edge clearance.
    let island_near_b = Polygon::from_rect(Rect::from_mm(30.2, 10.0, 35.0, 14.0));
    // Encloses cutout_a [10,14]x[10,14] completely (0 nm signed board margin).
    let island_enclosing_a = Polygon::from_rect(Rect::from_mm(8.0, 8.0, 16.0, 16.0));

    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![
                FilledPolygon::solid(island_clean.clone()),
                FilledPolygon::solid(island_near_b.clone()),
                FilledPolygon::solid(island_enclosing_a),
            ],
        }],
    };

    let report = check_drc(&board, &sol);
    assert_eq!(report, brute_force_check_drc(&board, &sol));

    let edge_viols: Vec<_> = report
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::BoardEdge {
                item, actual_nm, ..
            } => Some((item.as_str(), *actual_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        edge_viols.len(),
        2,
        "expected exactly 2 BoardEdge violations (near cutout_b + enclosing cutout_a), got {edge_viols:?}"
    );
    assert!(
        !edge_viols
            .iter()
            .any(|(item, _)| item.starts_with("zone#0[0]")),
        "clean island must not be falsely flagged when empty cutouts are present: {edge_viols:?}"
    );
    assert!(
        edge_viols
            .iter()
            .any(|(item, actual)| item.starts_with("zone#0[1]") && *actual == 200_000),
        "island near valid cutout after empty cutout must report 0.2 mm margin: {edge_viols:?}"
    );
    assert!(
        edge_viols
            .iter()
            .any(|(item, actual)| item.starts_with("zone#0[2]") && *actual == 0),
        "island enclosing valid cutout before empty cutout must report 0 nm margin: {edge_viols:?}"
    );

    // Case 2: leading empty cutout before a valid cutout.
    let (board_leading, net_leading) = make_board(vec![
        Polygon::new(Vec::new()),
        cutout_b,
        Polygon::new(Vec::new()),
    ]);
    let sol_leading = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: net_leading,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![
                FilledPolygon::solid(island_clean),
                FilledPolygon::solid(island_near_b),
            ],
        }],
    };
    let report_leading = check_drc(&board_leading, &sol_leading);
    assert_eq!(
        report_leading,
        brute_force_check_drc(&board_leading, &sol_leading)
    );
    assert_eq!(
        report_leading
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::BoardEdge { .. }))
            .count(),
        1
    );
}

#[test]
fn drc_enforces_floors_separately_from_targets_and_matches_oracle_for_tighter_netclasses() {
    let mut b = Board::builder("drc_floors", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(
        pcb_core::DesignRules {
            trace_width: Nm::from_mm(0.25),
            clearance: Nm::from_mm(0.20),
            via_diameter: Nm::from_mm(0.60),
            via_drill: Nm::from_mm(0.30),
            edge_clearance: Nm::from_mm(0.50),
            min_trace_width: Some(Nm::from_mm(0.15)),
            min_clearance: Some(Nm::from_mm(0.10)),
            min_via_diameter: Some(Nm::from_mm(0.45)),
            min_via_drill: Some(Nm::from_mm(0.20)),
            min_via_annular_ring: Some(Nm::from_mm(0.10)),
            ..Default::default()
        },
    );
    let tight_a = b.add_net_with_rules("TIGHT_A", Some(Nm::from_mm(0.25)), Some(Nm::from_mm(0.12)));
    let tight_b = b.add_net_with_rules("TIGHT_B", Some(Nm::from_mm(0.25)), Some(Nm::from_mm(0.12)));
    let def_net = b.add_net("DEFAULT_NET");
    let board = b.build();
    assert!(board.validate().is_ok());

    // Necked-down track (0.15mm >= min_trace_width, < target 0.25mm) and smaller via
    // (0.45mm / 0.20mm -> annular 0.125mm >= 0.10mm) and tighter netclass pair separated by 0.13mm
    // (>= 0.12mm, < Default 0.20mm) must all pass cleanly.
    let clean_sol = RoutingSolution {
        tracks: vec![
            Track {
                net: tight_a,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(10.0, 5.0),
                width: Nm::from_mm(0.15),
            },
            // Centerline spacing = 0.15/2 + 0.15/2 + 0.13 = 0.28 mm -> 0.13 mm edge-to-edge.
            Track {
                net: tight_b,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.28),
                end: Point::mm(10.0, 5.28),
                width: Nm::from_mm(0.15),
            },
            // Default net spaced 0.21 mm away from tight_b (0.15/2 + 0.20/2 + 0.21 = 0.385 mm).
            Track {
                net: def_net,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.665),
                end: Point::mm(10.0, 5.665),
                width: Nm::from_mm(0.20),
            },
        ],
        vias: vec![Via {
            net: tight_a,
            position: Point::mm(14.0, 10.0),
            diameter: Nm::from_mm(0.45),
            drill: Nm::from_mm(0.20),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![],
    };

    let clean_report = check_drc(&board, &clean_sol);
    assert_eq!(clean_report, brute_force_check_drc(&board, &clean_sol));
    assert!(
        clean_report.is_clean(),
        "expected clean DRC within floors: {:?}",
        clean_report.violations
    );

    // Violate each floor: track width < 0.15mm, tight pair gap 0.10mm < 0.12mm,
    // tight_b vs default gap 0.15mm < 0.20mm, via annular 0.075mm < 0.10mm (0.45 / 0.30).
    let bad_sol = RoutingSolution {
        tracks: vec![
            Track {
                net: tight_a,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(10.0, 5.0),
                width: Nm::from_mm(0.14),
            },
            // Edge-to-edge = 0.24 - 0.07 - 0.075 = 0.095mm < 0.12mm
            Track {
                net: tight_b,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.24),
                end: Point::mm(10.0, 5.24),
                width: Nm::from_mm(0.15),
            },
            // Edge-to-edge vs tight_b = 0.31 - 0.075 - 0.075 = 0.16mm < 0.20mm (Default wins!)
            Track {
                net: def_net,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.55),
                end: Point::mm(10.0, 5.55),
                width: Nm::from_mm(0.15),
            },
        ],
        vias: vec![Via {
            net: tight_a,
            position: Point::mm(14.0, 10.0),
            diameter: Nm::from_mm(0.45),
            drill: Nm::from_mm(0.30), // annular = 0.075mm < 0.10mm
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }],
        zones: vec![],
    };

    let bad_report = check_drc(&board, &bad_sol);
    assert_eq!(bad_report, brute_force_check_drc(&board, &bad_sol));
    assert!(
        bad_report
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::TrackWidthTooSmall { .. }))
    );
    assert!(
        bad_report
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ViaGeometry { .. }))
    );
    let clr_count = bad_report
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
        .count();
    assert_eq!(
        clr_count, 2,
        "expected both tight-tight and tight-default clearance violations"
    );

    // Violate ONLY min_via_diameter (0.44 / 0.20 -> annular 0.12 >= 0.10, drill >= 0.20)
    // and ONLY min_via_drill (0.45 / 0.19 -> annular 0.13 >= 0.10, diam >= 0.45).
    let via_floor_sol = RoutingSolution {
        tracks: vec![],
        vias: vec![
            Via {
                net: tight_a,
                position: Point::mm(6.0, 10.0),
                diameter: Nm::from_mm(0.44),
                drill: Nm::from_mm(0.20),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: tight_a,
                position: Point::mm(14.0, 10.0),
                diameter: Nm::from_mm(0.45),
                drill: Nm::from_mm(0.19),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };
    let via_floor_report = check_drc(&board, &via_floor_sol);
    assert_eq!(
        via_floor_report,
        brute_force_check_drc(&board, &via_floor_sol)
    );
    let via_geom_count = via_floor_report
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ViaGeometry { .. }))
        .count();
    assert_eq!(
        via_geom_count, 2,
        "expected separate ViaGeometry violations for min_via_diameter and min_via_drill"
    );
}

#[test]
fn hole_aware_drc_thermal_relief_unflashed_tht_dead_copper_layer_role_and_stitching_vias() {
    use pcb_core::{
        FilledZoneKind, IslandRemoval, Layer, LayerRole, Pad, PadId, PadShape, ZoneOutline,
    };

    // 4-layer board: F.Cu (Signal), In1.Cu (Power - GND plane), In2.Cu (Signal), B.Cu (Signal)
    let mut b = Board::builder("poured_drc", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let vcc = b.add_net("VCC"); // 0-pad net (must be skipped by DeadCopperIsland)

    // P1: GND SMD pad on F.Cu at (5, 10)
    b.add_smd_circle_pad(
        "P1",
        Point::mm(5.0, 10.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(gnd),
    );
    // P2: GND SMD pad on F.Cu at (20, 10) (connected via thermal spoke)
    b.add_smd_circle_pad(
        "P2",
        Point::mm(20.0, 10.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(gnd),
    );
    // P3: SIG SMD pad on F.Cu at (12, 10) (inside an anti-pad hole of the F.Cu GND pour)
    b.add_smd_circle_pad(
        "P3",
        Point::mm(12.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    // P4: SIG SMD pad on F.Cu at (12, 16)
    b.add_smd_circle_pad(
        "P4",
        Point::mm(12.0, 16.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    let mut board = b.build();

    // Mark In1.Cu as LayerRole::Power
    board.layers[1] = Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power);

    // Add an unflashed THT pad on GND (flashed only on F.Cu and B.Cu, NOT In1.Cu) at (25, 10).
    let next_pad_id = PadId(board.pads.len() as u32);
    board.pads.push(Pad {
        id: next_pad_id,
        name: "THT_UNFLASHED".into(),
        identity: None,
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        position: Point::mm(25.0, 10.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.6),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        net: Some(gnd),
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        zone_connect: None,
        clearance: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    // Zone outlines:
    // - In1.Cu GND plane with IslandRemoval::Always
    board.zones.push(ZoneOutline::new(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0)),
        Nm::from_mm(0.3),
    ));
    // - F.Cu GND pour with IslandRemoval::Never (keeps dead islands as Warning)
    let mut fcu_zo = ZoneOutline::new(
        gnd,
        LayerId(0),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0)),
        Nm::from_mm(0.3),
    );
    fcu_zo.island_removal = IslandRemoval::Never;
    board.zones.push(fcu_zo);
    // - B.Cu GND pour with IslandRemoval::MinArea(5 mm^2)
    let mut bcu_zo = ZoneOutline::new(
        gnd,
        LayerId(3),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0)),
        Nm::from_mm(0.3),
    );
    bcu_zo.island_removal = IslandRemoval::MinArea(5_000_000_000_000u128);
    board.zones.push(bcu_zo);

    // 1. Thermal relief test: P2 at (20, 10) inside hole [18.5..21.5, 8.5..11.5] with NO spoke -> disconnected.
    let fcu_pour_no_spoke = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 22.5, 14.0)),
        vec![
            // Anti-pad hole around SIG pad P3 (12, 10), diam 1.0mm -> 1.5mm clearance to [10..14]
            Polygon::from_rect(Rect::from_mm(10.0, 8.0, 14.0, 12.0)),
            // Thermal void completely isolating P2 (20, 10), diam 1.2mm
            Polygon::from_rect(Rect::from_mm(18.5, 8.5, 21.5, 11.5)),
        ],
    );
    // In1.Cu GND plane floods solidly over unflashed THT barrel at (25, 10) and P1/stitching via!
    let in1_plane = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 28.0, 18.0)),
        vec![],
    );

    let sol_no_spoke = RoutingSolution {
        tracks: vec![
            // SIG track connecting P3(12,10) -> P4(12,16) on F.Cu? Wait, P4 is at (12,16) outside F.Cu pour (top=14),
            // route SIG on In1.Cu (Power layer!) to test LayerRoleViolation warning, or on F.Cu?
            // Put SIG track on In2.Cu with vias? Let's put SIG on In2.Cu for clean signal, and a second test for In1.Cu.
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(12.0, 10.0),
                end: Point::mm(12.0, 11.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId(2),
                start: Point::mm(12.0, 11.0),
                end: Point::mm(12.0, 16.0),
                width: Nm::from_mm(0.25),
            },
            // Foreign track on Power layer In1.Cu -> advisory LayerRoleViolation Warning!
            Track {
                net: sig,
                layer: LayerId(1),
                start: Point::mm(12.0, 15.0),
                end: Point::mm(12.0, 16.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![
            // Signal via for SIG at (12, 11) (touches SIG track -> NOT stitching)
            Via {
                net: sig,
                position: Point::mm(12.0, 11.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Signal via for SIG at (12, 16) -> wait, P4 is at (12,16), put via at (12, 15) to avoid via-in-pad
            Via {
                net: sig,
                position: Point::mm(12.0, 15.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Stitching via for GND at (8, 5): touches NO track or pad, touches F.Cu & In1.Cu GND pours!
            Via {
                net: gnd,
                position: Point::mm(8.0, 5.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![fcu_pour_no_spoke],
            },
            FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![in1_plane.clone()],
            },
            // 0-pad net VCC isolated pour -> must NOT emit DeadCopperIsland!
            FilledZone {
                net: vcc,
                layer: LayerId(2),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    24.0, 3.0, 27.0, 6.0,
                )))],
            },
        ],
    };

    let rep_no_spoke = check_drc(&board, &sol_no_spoke);
    // P1 and THT_UNFLASHED are connected (via F.Cu pour -> stitching via -> In1.Cu plane -> unflashed THT barrel!),
    // while P2 is isolated inside its thermal void -> 1 missing GND connection!
    assert!(
        rep_no_spoke.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::UnconnectedNet { net, missing_connections: 1, .. } if *net == gnd
        )),
        "P2 without thermal spoke must be unconnected, got: {:?}",
        rep_no_spoke.violations
    );
    // 0-pad net VCC must not trigger DeadCopperIsland.
    assert_eq!(rep_no_spoke.metrics.dead_copper_islands, 0);
    // Foreign SIG track on In1.Cu Power layer triggers advisory LayerRoleViolation Warning.
    assert!(
        rep_no_spoke.violations.iter().any(|v| v.severity == Severity::Warning
            && matches!(v.kind, ViolationKind::LayerRoleViolation { layer, net, .. } if layer == LayerId(1) && net == sig)),
        "expected LayerRoleViolation warning on In1.Cu, got: {:?}",
        rep_no_spoke.violations
    );
    // Stitching via classification: only via#2 (GND at 8,5) is a stitching via!
    let stitch_flags = classify_stitching_vias(&board, &sol_no_spoke);
    assert_eq!(stitch_flags, vec![false, false, true]);
    assert_eq!(rep_no_spoke.metrics.stitching_via_count, 1);
    assert_eq!(rep_no_spoke.metrics.signal_via_count, 2);
    assert_eq!(rep_no_spoke.metrics.via_count, 3);
    assert_eq!(rep_no_spoke.metrics.zone_count, 3);

    // 2. Now add a thermal relief spoke touching P2 (notch in the thermal hole on left side reaching x=19.4,
    //    touching P2's left copper edge at x = 20.0 - 0.6 = 19.4), clear In1.Cu plane around SIG track/vias,
    //    and add dead copper islands under Never (Warning) and MinArea (Error vs Warning).
    let hole_with_spoke = Polygon::new(vec![
        Point::mm(18.5, 8.5),
        Point::mm(21.5, 8.5),
        Point::mm(21.5, 11.5),
        Point::mm(18.5, 11.5),
        Point::mm(18.5, 10.2),
        Point::mm(19.4, 10.2), // thermal spoke reaches P2 copper edge!
        Point::mm(19.4, 9.8),
        Point::mm(18.5, 9.8),
    ]);
    let fcu_pour_spoked = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 22.5, 14.0)),
        vec![
            Polygon::from_rect(Rect::from_mm(10.0, 8.0, 14.0, 12.0)),
            hole_with_spoke,
        ],
    );
    let in1_plane_cleared = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 28.0, 18.0)),
        vec![Polygon::from_rect(Rect::from_mm(10.0, 9.0, 14.0, 17.0))],
    );
    // Dead copper island on F.Cu (under IslandRemoval::Never -> Warning!)
    let dead_fcu_warn =
        FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(2.0, 15.0, 4.0, 17.0)));
    // Dead copper island on B.Cu (area = 6 mm^2 >= MinArea 5 mm^2 -> Warning!)
    let dead_bcu_large_warn =
        FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(2.0, 2.0, 5.0, 4.0)));
    // Dead copper island on B.Cu (area = 2 mm^2 < MinArea 5 mm^2 -> Error!)
    let dead_bcu_small_err =
        FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(15.0, 2.0, 17.0, 3.0)));

    let sol_spoked = RoutingSolution {
        tracks: vec![
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(12.0, 10.0),
                end: Point::mm(12.0, 11.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId(2),
                start: Point::mm(12.0, 11.0),
                end: Point::mm(12.0, 15.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(12.0, 15.0),
                end: Point::mm(12.0, 16.0),
                width: Nm::from_mm(0.25),
            },
            // Foreign track on In1.Cu Power layer -> Warning
            Track {
                net: sig,
                layer: LayerId(1),
                start: Point::mm(12.0, 12.0),
                end: Point::mm(12.0, 14.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: sol_no_spoke.vias.clone(),
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![fcu_pour_spoked, dead_fcu_warn],
            },
            FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![in1_plane_cleared],
            },
            FilledZone {
                net: gnd,
                layer: LayerId(3),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![dead_bcu_large_warn, dead_bcu_small_err],
            },
        ],
    };

    let rep = check_drc(&board, &sol_spoked);
    // Both nets (GND and SIG) are now 100% electrically connected!
    assert_eq!(rep.metrics.routed_nets, 2);
    assert_eq!(rep.metrics.total_nets, 2);
    // Exactly 1 Error (dead_bcu_small_err < 5mm^2) and 7 Warnings:
    // LayerRoleViolation (1), DeadCopperIsland (2), ReferencePlaneVoid (3 over in1_plane_cleared's
    // cutout), and TrackDangling (1 for the floating Power-layer track#3).
    assert_eq!(rep.error_count(), 1, "violations: {:?}", rep.violations);
    assert_eq!(rep.warning_count(), 7, "violations: {:?}", rep.violations);
    assert_eq!(
        rep.violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
            .count(),
        3,
        "expected 3 ReferencePlaneVoid warnings over in1_plane_cleared cutout: {:?}",
        rep.violations
    );
    assert_eq!(
        rep.violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::TrackDangling { .. }))
            .count(),
        1,
        "expected 1 TrackDangling warning for floating track#3: {:?}",
        rep.violations
    );
    assert!(!rep.is_clean());
    assert_eq!(rep.metrics.dead_copper_islands, 3);
    assert_eq!(rep.metrics.drc_warnings, 7);
    assert!((rep.metrics.signal_wirelength_mm - 8.0).abs() < 1e-6);
    assert!((rep.metrics.poured_net_wirelength_mm - 0.0).abs() < 1e-6);

    // 3. Removing the small B.Cu dead island leaves 0 Errors and 7 Warnings -> is_clean() == true!
    let mut sol_warn_only = sol_spoked.clone();
    sol_warn_only.zones[2].polygons.pop();
    let rep_clean = check_drc(&board, &sol_warn_only);
    assert!(
        rep_clean.is_clean(),
        "violations: {:?}",
        rep_clean.violations
    );
    assert_eq!(rep_clean.error_count(), 0);
    assert_eq!(rep_clean.warning_count(), 7);
    assert_eq!(rep_clean.metrics.dead_copper_islands, 2);
}

#[test]
fn power_layer_role_violation_edge_cases() {
    use pcb_core::{DesignRules, FilledZoneKind, Layer, LayerRole, ZoneOutline};

    // 1. Single-layer board whose only layer has LayerRole::Power must still emit LayerRoleViolation.
    let mut b1 = Board::builder("single_power_layer", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .rules(DesignRules::default());
    let n1 = b1.add_net("SIG");
    let mut board1 = b1.build();
    board1.layers = vec![Layer {
        id: LayerId(0),
        name: "PWR".to_string(),
        role: LayerRole::Power,
    }];
    let sol1 = RoutingSolution {
        tracks: vec![Track {
            net: n1,
            layer: LayerId(0),
            start: Point::mm(4.0, 10.0),
            end: Point::mm(16.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![],
    };
    let rep1 = check_drc(&board1, &sol1);
    assert!(
        rep1.violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::LayerRoleViolation { .. })),
        "single power-layer board must flag non-poured track: {:?}",
        rep1.violations
    );

    // 2. board.zones outline ONLY (no solution.zones pour) on a Power layer suppresses
    //    LayerRoleViolation, and a board.zones outline on an invalid layer ID is safely ignored.
    let mut b2 = Board::builder(
        "board_zone_power_layer",
        Rect::from_mm(0.0, 0.0, 20.0, 20.0),
    )
    .rules(DesignRules::default());
    let gnd = b2.add_net("GND");
    let aux = b2.add_net("AUX");
    let mut board2 = b2.build();
    board2.layers = vec![
        Layer {
            id: LayerId(0),
            name: "F.Cu".to_string(),
            role: LayerRole::Signal,
        },
        Layer {
            id: LayerId(2),
            name: "In2.Cu".to_string(),
            role: LayerRole::Power,
        },
    ];
    board2.zones.push(ZoneOutline::new(
        gnd,
        LayerId(2),
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 18.0, 18.0)),
        ZoneOutline::DEFAULT_CLEARANCE,
    ));
    board2.zones.push(ZoneOutline::new(
        aux,
        LayerId(1), // non-existent layer ID (INVALID_LAYER_SLOT)
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 18.0, 18.0)),
        ZoneOutline::DEFAULT_CLEARANCE,
    ));
    let sol2 = RoutingSolution {
        tracks: vec![Track {
            net: gnd,
            layer: LayerId(2),
            start: Point::mm(4.0, 10.0),
            end: Point::mm(16.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![],
    };
    let rep2 = check_drc(&board2, &sol2);
    assert!(
        !rep2
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::LayerRoleViolation { .. })),
        "board.zones outline on power layer should suppress LayerRoleViolation: {:?}",
        rep2.violations
    );

    // 3. solution.zones Pour ONLY (no board.zones outline) suppresses LayerRoleViolation,
    //    CustomCopper does NOT suppress it, and a Pour on an invalid layer ID is safely ignored.
    let mut b3 = Board::builder("sol_zone_power_layer", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .rules(DesignRules::default());
    let pwr = b3.add_net("PWR");
    let custom = b3.add_net("CUSTOM");
    let orphan = b3.add_net("ORPHAN");
    let mut board3 = b3.build();
    board3.layers = vec![
        Layer {
            id: LayerId(0),
            name: "F.Cu".to_string(),
            role: LayerRole::Signal,
        },
        Layer {
            id: LayerId(2),
            name: "In2.Cu".to_string(),
            role: LayerRole::Power,
        },
    ];
    let sol3 = RoutingSolution {
        tracks: vec![
            Track {
                net: pwr,
                layer: LayerId(2),
                start: Point::mm(4.0, 6.0),
                end: Point::mm(16.0, 6.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: custom,
                layer: LayerId(2),
                start: Point::mm(4.0, 14.0),
                end: Point::mm(16.0, 14.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: pwr,
                layer: LayerId(2),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 2.0, 18.0, 10.0,
                )))],
            },
            FilledZone {
                net: custom,
                layer: LayerId(2),
                kind: FilledZoneKind::Teardrop,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 12.0, 18.0, 18.0,
                )))],
            },
            FilledZone {
                net: orphan,
                layer: LayerId(1), // non-existent layer ID (INVALID_LAYER_SLOT)
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 2.0, 6.0, 6.0,
                )))],
            },
        ],
    };
    let rep3 = check_drc(&board3, &sol3);
    let role_nets: Vec<NetId> = rep3
        .violations
        .iter()
        .filter_map(|v| match v.kind {
            ViolationKind::LayerRoleViolation { net, .. } => Some(net),
            _ => None,
        })
        .collect();
    assert_eq!(
        role_nets,
        vec![custom],
        "expected LayerRoleViolation only for CustomCopper net, got: {:?}",
        rep3.violations
    );
}

#[test]
fn unflashed_tht_drill_and_track_edge_contact_with_zone_pour() {
    use pcb_core::{DesignRules, FilledZoneKind, Pad, PadId, PadShape};
    use pcb_drc::connectivity::check_connectivity;

    // 1. Unflashed THT pad drill barrel edge contact on inner layer L1 (pad flashed only on L0 & L2).
    let mut b_tht = Board::builder("tht_barrel_zone", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .layers(3)
        .rules(DesignRules::default());
    let n1 = b_tht.add_net("N1");
    b_tht.add_smd_circle_pad(
        "P2",
        Point::mm(15.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(n1),
    );
    let mut board_tht = b_tht.build();
    board_tht.pads.push(Pad {
        id: PadId(1),
        name: "P1".to_string(),
        identity: None,
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        position: Point::nm(5_000_000, 10_000_000),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm(1_000_000), // radius 500_000 nm
        },
        rotation_mdeg: 0,
        layers: LayerSet::Some(vec![LayerId(0), LayerId(2)]), // unflashed on LayerId(1)
        drill: Some(pcb_core::DrillShape::Circle(Nm(400_000))), // drill radius 200_000 nm
        net: Some(n1),
        zone_connect: None,
        clearance: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    for (delta_nm, expect_connected) in [(5_i64, true), (100_i64, false)] {
        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                    Point::nm(5_000_000 + 200_000 + delta_nm, 8_000_000),
                    Point::nm(16_000_000, 12_000_000),
                )))],
            }],
        };
        let conn = check_connectivity(&board_tht, &sol);
        assert_eq!(conn.len(), 1);
        assert_eq!(
            conn[0].is_connected(),
            expect_connected,
            "unflashed THT drill barrel contact failed for delta_nm={delta_nm}"
        );
    }

    // 2. Track with both endpoints outside pour, touching pour edge within/outside CONTACT_EPS_NM (10 nm).
    let mut b_trk = Board::builder("track_edge_zone", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .layers(2)
        .rules(DesignRules::default());
    let nt = b_trk.add_net("NT");
    b_trk.add_smd_circle_pad(
        "A",
        Point::nm(5_000_000, 5_000_000),
        Nm(200_000),
        LayerId(0),
        Some(nt),
    );
    b_trk.add_smd_circle_pad(
        "B",
        Point::nm(15_000_000, 10_000_000),
        Nm(1_000_000),
        LayerId(0),
        Some(nt),
    );
    let board_trk = b_trk.build();

    // Track width = 200_000 nm (half = 100_000 nm). At delta=5nm -> dist=100_005 <= 100_010 (connected).
    // At delta=11nm -> edge is inside track_bbox (reaches +100_011), dist=100_011 > 100_010 (disconnected).
    for (delta_nm, expect_connected) in [(5_i64, true), (11_i64, false)] {
        let sol = RoutingSolution {
            tracks: vec![Track {
                net: nt,
                layer: LayerId(0),
                start: Point::nm(5_000_000, 5_000_000),
                end: Point::nm(5_000_000, 12_000_000),
                width: Nm(200_000),
            }],
            vias: vec![],
            zones: vec![FilledZone {
                net: nt,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                    Point::nm(5_000_000 + 100_000 + delta_nm, 8_000_000),
                    Point::nm(16_000_000, 12_000_000),
                )))],
            }],
        };
        let conn = check_connectivity(&board_trk, &sol);
        assert_eq!(conn.len(), 1);
        assert_eq!(
            conn[0].is_connected(),
            expect_connected,
            "track edge contact with zone failed for delta_nm={delta_nm}"
        );
    }

    // Diagonal track whose AABB strictly encloses a nearby zone corner at ~707_107 nm (> half_w + eps = 100_010,
    // but < half_w * eps = 1_000_000) must NOT report contact with the zone covering Pad B.
    let sol_diag = RoutingSolution {
        tracks: vec![Track {
            net: nt,
            layer: LayerId(0),
            start: Point::nm(5_000_000, 5_000_000),
            end: Point::nm(7_000_000, 3_000_000),
            width: Nm(200_000),
        }],
        vias: vec![],
        zones: vec![FilledZone {
            net: nt,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::new(
                Point::nm(6_500_000, 4_500_000),
                Point::nm(16_000_000, 11_000_000),
            )))],
        }],
    };
    let conn_diag = check_connectivity(&board_trk, &sol_diag);
    assert_eq!(conn_diag.len(), 1);
    assert!(
        !conn_diag[0].is_connected(),
        "diagonal track strictly separated from zone inside its AABB must not connect"
    );
}

#[test]
fn standalone_connectivity_multi_feature_bridges() {
    use pcb_core::{DesignRules, FilledZoneKind};
    use pcb_drc::connectivity::check_connectivity;

    // 1. Multi-track + multi-zone bridge: Pad A (0) <-> Track 0 (2) & Zone 0 (4),
    //    Track 0 (2) <-> Track 1 (3), Pad B (1) <-> Zone 1 (5), and Track 1 (3) <-> Zone 1 (5).
    //    Verifies UnionFind index offsets (t_off + i, z_off + zi) in Track <-> Zone loop.
    let mut b2 = Board::builder("multi_track_zone_uf", Rect::from_mm(0.0, 0.0, 25.0, 20.0))
        .layers(2)
        .rules(DesignRules::default());
    let n2 = b2.add_net("N2");
    b2.add_smd_circle_pad(
        "A",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n2),
    );
    b2.add_smd_circle_pad(
        "B",
        Point::mm(20.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n2),
    );
    let board2 = b2.build();
    let sol2 = RoutingSolution {
        tracks: vec![
            Track {
                net: n2,
                layer: LayerId(0),
                start: Point::mm(3.0, 5.0),
                end: Point::mm(8.0, 5.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: n2,
                layer: LayerId(0),
                start: Point::mm(8.0, 5.0),
                end: Point::mm(14.0, 5.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: n2,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 3.0, 5.0, 7.0,
                )))],
            },
            FilledZone {
                net: n2,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    13.0, 3.0, 22.0, 7.0,
                )))],
            },
        ],
    };
    let conn2 = check_connectivity(&board2, &sol2);
    assert_eq!(conn2.len(), 1);
    assert!(
        conn2[0].is_connected(),
        "multi-track multi-zone bridge must connect Pad A and Pad B"
    );

    // 3. Multi-via + zone bridge: Pad A (0) <-> Via 0 (2) <-> Via 1 (3) <-> Zone 0 (4) <-> Pad B (1).
    //    Verifies UnionFind index offset (v_off + i) in Via <-> Zone loop.
    let mut b3 = Board::builder("multi_via_zone_uf", Rect::from_mm(0.0, 0.0, 25.0, 20.0))
        .layers(2)
        .rules(DesignRules::default());
    let n3 = b3.add_net("N3");
    b3.add_smd_circle_pad(
        "A",
        Point::mm(3.0, 5.0),
        Nm::from_mm(0.5),
        LayerId(0),
        Some(n3),
    );
    b3.add_smd_circle_pad(
        "B",
        Point::mm(20.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(n3),
    );
    let board3 = b3.build();
    let sol3 = RoutingSolution {
        tracks: vec![],
        vias: vec![
            Via {
                net: n3,
                position: Point::mm(3.0, 5.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n3,
                position: Point::mm(3.5, 5.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![FilledZone {
            net: n3,
            layer: LayerId(1),
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                3.4, 3.0, 22.0, 7.0,
            )))],
        }],
    };
    let conn3 = check_connectivity(&board3, &sol3);
    assert_eq!(conn3.len(), 1);
    assert!(
        conn3[0].is_connected(),
        "multi-via zone bridge must connect Pad A and Pad B"
    );
}

#[test]
fn classify_stitching_vias_rejects_invalid_end_layer_and_custom_copper() {
    use pcb_core::{DesignRules, FilledZoneKind};

    let mut b = Board::builder("stitch_edge_cases", Rect::from_mm(0.0, 0.0, 25.0, 20.0))
        .layers(3)
        .rules(DesignRules::default());
    let gnd = b.add_net("GND");
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![
            // Via 0: valid start_layer L0, INVALID end_layer L99 -> must NOT be stitching
            Via {
                net: gnd,
                position: Point::mm(4.0, 5.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(99),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Via 1: valid span L0..=L2, touches L0 Pour + L1 CustomCopper (not L2 Pour) -> must NOT be stitching
            Via {
                net: gnd,
                position: Point::mm(16.0, 5.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Via 2: valid span L0..=L2, touches L0 Pour + L2 Pour -> MUST be stitching
            Via {
                net: gnd,
                position: Point::mm(7.0, 5.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![
                    FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(2.0, 2.0, 10.0, 10.0))),
                    FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(13.0, 2.0, 20.0, 10.0))),
                ],
            },
            FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Teardrop,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    13.0, 2.0, 20.0, 10.0,
                )))],
            },
            FilledZone {
                net: gnd,
                layer: LayerId(2),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 2.0, 10.0, 10.0,
                )))],
            },
        ],
    };

    let flags = classify_stitching_vias(&board, &sol);
    assert_eq!(flags, vec![false, false, true]);
}

#[test]
fn zero_and_negative_width_tracks_fail_drc_even_when_min_trace_width_is_zero() {
    let rules = pcb_core::DesignRules {
        min_trace_width: Some(Nm::ZERO),
        ..Default::default()
    };

    let mut b =
        Board::builder("zero_width_guard", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(rules);
    let n1 = b.add_net("SIG1");
    let n2 = b.add_net("SIG2");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(18.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P3",
        Point::mm(2.0, 7.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    b.add_smd_circle_pad(
        "P4",
        Point::mm(18.0, 7.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            // Zero-width track: MUST emit TrackWidthTooSmall (Error) even though min_trace_width == 0
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 3.0),
                end: Point::mm(10.0, 3.0),
                width: Nm::ZERO,
            },
            // Negative-width track: MUST emit TrackWidthTooSmall (Error)
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 3.0),
                end: Point::mm(18.0, 3.0),
                width: Nm(-100),
            },
            // Positive under-target track (0.10mm < 0.25mm target, >= 0.0mm DRC floor): MUST NOT fail DRC
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 7.0),
                end: Point::mm(18.0, 7.0),
                width: Nm::from_mm(0.10),
            },
        ],
        vias: vec![],
        zones: vec![],
    };

    let rep = check_drc(&board, &sol);
    let width_errors: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::TrackWidthTooSmall { .. }))
        .collect();
    assert_eq!(
        width_errors.len(),
        2,
        "expected TrackWidthTooSmall for zero and negative width tracks only, got: {width_errors:#?}"
    );
    assert!(width_errors.iter().all(|v| v.severity == Severity::Error));
    assert!(width_errors.iter().any(|v| matches!(
        v.kind,
        ViolationKind::TrackWidthTooSmall { actual_nm: 0, .. }
    )));
    assert!(width_errors.iter().any(|v| matches!(
        v.kind,
        ViolationKind::TrackWidthTooSmall {
            actual_nm: -100,
            ..
        }
    )));

    let oracle = brute_force_check_drc(&board, &sol);
    assert_eq!(rep, oracle, "indexed DRC must match brute-force oracle 1:1");
}

#[test]
fn route_metrics_width_fidelity_no_wide_nets_full_width_and_mixed_neckdown() {
    // Case 1: No wide nets -> wide_net_target_compliance_pct is None.
    {
        let rules = pcb_core::DesignRules {
            min_trace_width: Some(Nm::from_mm(0.15)),
            ..Default::default()
        };
        let mut b =
            Board::builder("no_wide_nets", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(rules);
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(12.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        let board = b.build();

        let sol_full = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(12.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![],
            zones: vec![],
        };
        let rep_full = check_drc(&board, &sol_full);
        assert!(rep_full.is_clean());
        assert_eq!(rep_full.metrics.under_target_track_count, 0);
        assert!((rep_full.metrics.under_target_wirelength_mm - 0.0).abs() < 1e-9);
        assert_eq!(rep_full.metrics.wide_net_target_compliance_pct, None);

        // Under-target track on a non-wide net still counts toward under_target_* but wide_net compliance stays None.
        let sol_under = RoutingSolution {
            tracks: vec![Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(12.0, 5.0),
                width: Nm::from_mm(0.20),
            }],
            vias: vec![],
            zones: vec![],
        };
        let rep_under = check_drc(&board, &sol_under);
        assert!(rep_under.is_clean());
        assert_eq!(rep_under.metrics.under_target_track_count, 1);
        assert!((rep_under.metrics.under_target_wirelength_mm - 10.0).abs() < 1e-6);
        assert_eq!(rep_under.metrics.wide_net_target_compliance_pct, None);
    }

    // Case 2 & 3: Wide net VCC (0.80mm target, 0.20mm floor) + signal net SIG (0.25mm target).
    let rules = pcb_core::DesignRules {
        trace_width: Nm::from_mm(0.25),
        min_trace_width: Some(Nm::from_mm(0.20)),
        ..Default::default()
    };
    let mut b =
        Board::builder("wide_net_metrics", Rect::from_mm(0.0, 0.0, 30.0, 15.0)).rules(rules);
    let vcc = b.add_net_with_rules("VCC", Some(Nm::from_mm(0.80)), None);
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(13.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "P3",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P4",
        Point::mm(8.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    let board = b.build();

    // Wide net with zero emitted tracks -> wide_net_target_compliance_pct is None.
    let sol_no_wide_tracks = RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(3.0, 10.0),
            end: Point::mm(8.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![],
    };
    let rep_empty_wide = check_drc(&board, &sol_no_wide_tracks);
    assert_eq!(rep_empty_wide.metrics.wide_net_target_compliance_pct, None);

    // Full-width wide net -> Some(100.0), under_target_* == 0.
    let sol_full_wide = RoutingSolution {
        tracks: vec![
            Track {
                net: vcc,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 5.0),
                end: Point::mm(13.0, 5.0),
                width: Nm::from_mm(0.80),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 10.0),
                end: Point::mm(8.0, 10.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![],
        zones: vec![],
    };
    let rep_full_wide = check_drc(&board, &sol_full_wide);
    assert!(rep_full_wide.is_clean());
    assert_eq!(rep_full_wide.metrics.under_target_track_count, 0);
    assert!((rep_full_wide.metrics.under_target_wirelength_mm - 0.0).abs() < 1e-9);
    assert_eq!(
        rep_full_wide.metrics.wide_net_target_compliance_pct,
        Some(100.0)
    );

    // Mixed neckdown (2.0mm @ 0.25mm) + full trunk (8.0mm @ 0.80mm) on VCC -> 80.0% compliance.
    let sol_mixed = RoutingSolution {
        tracks: vec![
            Track {
                net: vcc,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 5.0),
                end: Point::mm(5.0, 5.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: vcc,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 5.0),
                end: Point::mm(13.0, 5.0),
                width: Nm::from_mm(0.80),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 10.0),
                end: Point::mm(8.0, 10.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![],
        zones: vec![],
    };
    let rep_mixed = check_drc(&board, &sol_mixed);
    assert!(rep_mixed.is_clean());
    assert_eq!(rep_mixed.warning_count(), 0);
    assert_eq!(rep_mixed.metrics.under_target_track_count, 1);
    assert!((rep_mixed.metrics.under_target_wirelength_mm - 2.0).abs() < 1e-6);
    let pct = rep_mixed
        .metrics
        .wide_net_target_compliance_pct
        .expect("wide net has emitted tracks");
    assert!((pct - 80.0).abs() < 1e-6, "expected 80.0%, got {pct}");

    let oracle_mixed = brute_force_check_drc(&board, &sol_mixed);
    assert_eq!(
        rep_mixed, oracle_mixed,
        "indexed DRC must match brute-force oracle 1:1"
    );
}

#[test]
fn unflashed_tht_barrel_clearances_for_tracks_zones_vias_and_drill_gt_shape_with_oracle_parity() {
    let mut b = Board::builder("unflashed_barrel_drc", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .layers(4)
        .rules(pcb_core::DesignRules {
            trace_width: Nm::from_um(250),
            clearance: Nm::from_um(200),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            allow_blind_buried_vias: true,
            allow_microvias: false,
            min_microvia_diameter: None,
            min_microvia_drill: None,
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");

    // Partial-layer THT pad on N2: flashed on L0 & L3 only, shape Circle(1.4 mm, r=0.7 mm),
    // drill 0.8 mm (r=0.4 mm).
    b.add_pad(
        "F_THT",
        Point::mm(10.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.4),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        Some(n2),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    // Flashed THT pad on N2 where drill (0.8 mm, r=0.4 mm) > shape (Circle 0.6 mm, r=0.3 mm).
    b.add_pad(
        "DRILL_GT",
        Point::mm(20.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(0.6),
        },
        0,
        LayerSet::All,
        Some(n2),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    // Unconnected flashed NPTH (shape == drill == 1.0 mm) to distinguish `<` vs `<=` tie-breaking.
    b.add_pad(
        "NPTH_EQ",
        Point::mm(26.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
    );
    let board = b.build();

    // 1. Foreign track on unflashed L1:
    //    - Passing through F_THT center -> Clearance violation (actual = -0.525 mm)
    //    - Just inside barrel clearance (y = 10 + 0.4 + 0.125 + 0.2 - 0.005 = 10.720 mm) -> Violation
    //    - At exact barrel clearance (y = 10.725 mm, inside outer shape clearance 11.025 mm!) -> Clean!
    //    - Flashed L0 track against DRILL_GT at y = 10.65 mm: outside shape clearance (0.3+0.125+0.2=0.625)
    //      yet inside drill clearance (0.4+0.125+0.2=0.725) -> Violation!
    //    - Flashed L0 track against NPTH_EQ at y = 10.75 mm -> Violation (shape == drill)
    let sol_tracks = RoutingSolution {
        tracks: vec![
            Track {
                net: n1,
                layer: LayerId(1),
                start: Point::mm(6.0, 10.0),
                end: Point::mm(14.0, 10.0),
                width: Nm::from_um(250),
            },
            Track {
                net: n1,
                layer: LayerId(1),
                start: Point::mm(6.0, 10.720),
                end: Point::mm(14.0, 10.720),
                width: Nm::from_um(250),
            },
            Track {
                net: n1,
                layer: LayerId(1),
                start: Point::mm(6.0, 10.725),
                end: Point::mm(14.0, 10.725),
                width: Nm::from_um(250),
            },
            Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(17.0, 10.650),
                end: Point::mm(23.0, 10.650),
                width: Nm::from_um(250),
            },
            Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(24.0, 10.750),
                end: Point::mm(28.0, 10.750),
                width: Nm::from_um(250),
            },
        ],
        vias: vec![],
        zones: vec![],
    };
    let rep_tracks = check_drc(&board, &sol_tracks);
    assert_eq!(rep_tracks, brute_force_check_drc(&board, &sol_tracks));
    let track_clr_items: Vec<_> = rep_tracks
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Clearance {
                item_a,
                item_b,
                layer,
                actual_nm,
                ..
            } => Some((item_a.as_str(), item_b.as_str(), *layer, *actual_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        track_clr_items,
        vec![
            ("track#0(N1)", "pad(F_THT)", LayerId(1), -525_000),
            ("track#1(N1)", "pad(F_THT)", LayerId(1), 195_000),
            ("track#3(N1)", "pad(DRILL_GT)", LayerId(0), 125_000),
            ("track#4(N1)", "pad(NPTH_EQ)", LayerId(0), 125_000),
        ]
    );
    // Barrel-only NPTH_EQ uses the unified drill-center midpoint (y = 10.375 mm).
    let npth_loc = rep_tracks
        .violations
        .iter()
        .find(|v| matches!(&v.kind, ViolationKind::Clearance { item_b, .. } if item_b == "pad(NPTH_EQ)"))
        .unwrap()
        .location;
    assert_eq!(npth_loc, Point::mm(26.0, 10.375));

    // 2. Foreign Filled Copper Zones:
    //    - Zone 0 on unflashed L1 stopping at x = 10.595 mm (0.4 + 0.2 - 0.005) -> Violation against F_THT barrel
    //    - Zone 1 on unflashed L1 starting at x = 10.600 mm (inside outer shape clr 10.900 mm!) -> Clean!
    //    - Zone 2 on flashed L0 near DRILL_GT stopping at x = 20.550 mm (outside shape clr 20.500, inside drill clr 20.600) -> Violation!
    //    - Zone 3 on flashed L0 near NPTH_EQ stopping at x = 26.650 mm (dist 0.15 < 0.20) -> Violation (shape == drill)!
    let sol_zones = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    10.595, 8.0, 13.0, 12.0,
                )))],
            },
            FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    10.600, 13.0, 13.0, 15.0,
                )))],
            },
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    20.550, 8.0, 23.0, 12.0,
                )))],
            },
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    26.650, 8.0, 29.0, 12.0,
                )))],
            },
        ],
    };
    let rep_zones = check_drc(&board, &sol_zones);
    assert_eq!(rep_zones, brute_force_check_drc(&board, &sol_zones));
    let zone_clr_items: Vec<_> = rep_zones
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Clearance {
                item_a,
                item_b,
                layer,
                actual_nm,
                ..
            } => Some((item_a.as_str(), item_b.as_str(), *layer, *actual_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        zone_clr_items,
        vec![
            ("zone#0[0](N1)", "pad(F_THT)", LayerId(1), 195_000),
            ("zone#2[0](N1)", "pad(DRILL_GT)", LayerId(0), 150_000),
            ("zone#3[0](N1)", "pad(NPTH_EQ)", LayerId(0), 150_000),
        ]
    );
    // Clean check for an unflashed L1 zone right at exact barrel clearance x = 10.600 mm:
    let sol_zone_clean = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: n1,
            layer: LayerId(1),
            kind: pcb_core::FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                10.600, 8.0, 13.0, 12.0,
            )))],
        }],
    };
    let rep_zone_clean = check_drc(&board, &sol_zone_clean);
    assert_eq!(
        rep_zone_clean,
        brute_force_check_drc(&board, &sol_zone_clean)
    );
    assert!(
        !rep_zone_clean
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::Clearance { .. })),
        "exact barrel clearance 0.600 mm on unflashed L1 must pass: {:?}",
        rep_zone_clean.violations
    );

    // 3. Foreign Blind/Buried Via outside drill overlap (> 0.55 mm) yet inside copper-to-barrel
    //    clearance (< 0.90 mm) -> Clearance on L1, zero DrillOverlap!
    //    And at exact 0.90 mm -> clean!
    //    Plus foreign via on flashed L0 against DRILL_GT at x = 20.85 mm (outside shape clr 0.80,
    //    inside drill clr 0.90) -> Clearance on L0!
    //    Plus foreign via on flashed L0 against NPTH_EQ at x = 26.90 mm (dist = 0.90, shape == drill,
    //    actual = 0.90 - 0.50 - 0.30 = 0.10 < 0.20) -> Clearance on L0 with pad-edge midpoint!
    let sol_vias = RoutingSolution {
        tracks: vec![],
        vias: vec![
            Via {
                net: n1,
                position: Point::mm(10.70, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(10.0, 10.90),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(20.85, 10.0),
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
            Via {
                net: n1,
                position: Point::mm(26.90, 10.0),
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
        ],
        zones: vec![],
    };
    let rep_vias = check_drc(&board, &sol_vias);
    assert_eq!(rep_vias, brute_force_check_drc(&board, &sol_vias));
    assert_eq!(
        rep_vias
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::DrillOverlap { .. }))
            .count(),
        0,
        "foreign Via <-> Pad must emit zero DrillOverlap"
    );
    let via_clr_items: Vec<_> = rep_vias
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Clearance {
                item_a,
                item_b,
                layer,
                actual_nm,
                ..
            } => Some((item_a.as_str(), item_b.as_str(), *layer, *actual_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        via_clr_items,
        vec![
            ("via#0(N1)", "pad(F_THT)", LayerId(1), 0),
            ("via#2(N1)", "pad(DRILL_GT)", LayerId(0), 150_000),
            ("via#3(N1)", "pad(NPTH_EQ)", LayerId(0), 100_000),
        ]
    );
    let via_npth_loc = rep_vias
        .violations
        .iter()
        .find(|v| matches!(&v.kind, ViolationKind::Clearance { item_b, .. } if item_b == "pad(NPTH_EQ)"))
        .unwrap()
        .location;
    assert_eq!(via_npth_loc, Point::mm(26.45, 10.0));

    // 4. Exact 1 nm CLEARANCE_EPS_NM boundary for same-net Via <-> THT DrillOverlap (550_000 nm)
    //    and foreign Via <-> unflashed THT Clearance (900_000 nm):
    //    - 1 nm short (actual + 1.0 == required) -> PASS
    //    - 2 nm short (actual + 1.0 < required)  -> FAIL
    let sol_via_eps = RoutingSolution {
        tracks: vec![],
        vias: vec![
            // Same-net N2 vs F_THT (r_drill=400_000, via_drill_r=150_000 => min_sep=550_000):
            Via {
                net: n2,
                position: Point::nm(10_000_000 + 549_999, 10_000_000),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n2,
                position: Point::nm(10_000_000 - 549_998, 10_000_000),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Foreign N1 vs F_THT on unflashed L1..=L2 (400_000 + 300_000 + 200_000 = 900_000):
            Via {
                net: n1,
                position: Point::nm(10_000_000, 10_000_000 + 899_999),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::nm(10_000_000, 10_000_000 - 899_998),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };
    let rep_via_eps = check_drc(&board, &sol_via_eps);
    assert_eq!(rep_via_eps, brute_force_check_drc(&board, &sol_via_eps));
    let drill_vias: Vec<_> = rep_via_eps
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::DrillOverlap { item_a, item_b, .. } => {
                Some((item_a.as_str(), item_b.as_str()))
            }
            _ => None,
        })
        .collect();
    assert_eq!(drill_vias, vec![("via#1(N2)", "pad(F_THT)")]);
    let foreign_via_pad_clrs: Vec<_> = rep_via_eps
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Clearance { item_a, item_b, .. } if item_b == "pad(F_THT)" => {
                Some(item_a.as_str())
            }
            _ => None,
        })
        .collect();
    assert_eq!(foreign_via_pad_clrs, vec!["via#3(N1)"]);

    // 5. Flashed DRILL_GT zone where BOTH shape (d=150um < 200um) AND drill (d=50um < 150um)
    //    are within req, verifying drill_edge < shape_d picks actual_nm = 50_000 (not 150_000).
    let sol_zone_both = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: n1,
            layer: LayerId(0),
            kind: pcb_core::FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                20.450, 8.0, 23.0, 12.0,
            )))],
        }],
    };
    let rep_zone_both = check_drc(&board, &sol_zone_both);
    assert_eq!(rep_zone_both, brute_force_check_drc(&board, &sol_zone_both));
    let both_actuals: Vec<_> = rep_zone_both
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Clearance {
                item_b, actual_nm, ..
            } if item_b == "pad(DRILL_GT)" => Some(*actual_nm),
            _ => None,
        })
        .collect();
    assert_eq!(both_actuals, vec![50_000]);

    // 6. Zero-clearance (`req == 0`) zone penetrating both unflashed F_THT barrel and flashed
    //    DRILL_GT barrel (outside shape r=0.3mm yet inside drill r=0.4mm at x=20.35mm).
    let mut b_zero = board.clone();
    b_zero.rules.clearance = Nm::ZERO;
    b_zero.rules.min_clearance = Some(Nm::ZERO);
    let sol_zone_zero = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    10.350, 8.0, 13.0, 12.0,
                )))],
            },
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    20.350, 8.0, 23.0, 12.0,
                )))],
            },
        ],
    };
    let rep_zone_zero = check_drc(&b_zero, &sol_zone_zero);
    assert_eq!(
        rep_zone_zero,
        brute_force_check_drc(&b_zero, &sol_zone_zero)
    );
    let zero_clr_items: Vec<_> = rep_zone_zero
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Clearance {
                item_a,
                item_b,
                actual_nm,
                ..
            } => Some((item_a.as_str(), item_b.as_str(), *actual_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        zero_clr_items,
        vec![
            ("zone#0[0](N1)", "pad(F_THT)", -50_000),
            ("zone#1[0](N1)", "pad(DRILL_GT)", -50_000),
        ]
    );
}

#[test]
fn via_invalid_end_layer_reports_end_layer_and_indexed_board_margin_parity() {
    let mut b = Board::builder("via_end_and_margin", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b = b.outline_polygon(Polygon::new(vec![
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0),
        Point::mm(20.0, 14.0),
        Point::mm(14.0, 20.0),
        Point::mm(0.0, 20.0),
    ]));
    b.add_cutout(Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0)));
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(3.0, 17.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            // Too close to interior cutout at x = 8.0 mm
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(7.7, 9.0),
                end: Point::mm(7.7, 11.0),
                width: board.rules.trace_width,
            },
            // Too close to chamfered outer outline
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(17.0, 17.0),
                end: Point::mm(18.0, 16.0),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![
            // Valid start_layer, invalid end_layer -> must report LayerId(99)!
            Via {
                net: n1,
                position: Point::mm(4.0, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId(99),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Invalid start_layer, valid end_layer -> must report LayerId(88)!
            Via {
                net: n1,
                position: Point::mm(5.0, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(88),
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // Valid via violating cutout board edge margin
            Via {
                net: n1,
                position: Point::mm(7.5, 10.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![FilledZone {
            net: n1,
            layer: LayerId::BOTTOM,
            kind: pcb_core::FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                1.0, 1.0, 7.8, 19.0,
            )))],
        }],
    };
    let actual = check_drc(&board, &sol);
    let expected = brute_force_check_drc(&board, &sol);
    assert_eq!(actual, expected);

    let invalid_layers: Vec<_> = actual
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::InvalidLayer { layer, item } => Some((item.as_str(), *layer)),
            _ => None,
        })
        .collect();
    assert_eq!(
        invalid_layers,
        vec![("via#0(N1)", LayerId(99)), ("via#1(N1)", LayerId(88)),]
    );
    assert!(
        actual
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::BoardEdge { .. }))
            .count()
            >= 4
    );

    // Verify shared outline_indexed / cutout_indexed are built when ONLY tracks, ONLY vias, or
    // ONLY zones are present in the solution (exact parity with unindexed brute-force oracle).
    let sol_tracks_only = RoutingSolution {
        tracks: sol.tracks.clone(),
        vias: vec![],
        zones: vec![],
    };
    assert_eq!(
        check_drc(&board, &sol_tracks_only),
        brute_force_check_drc(&board, &sol_tracks_only)
    );
    let sol_vias_only = RoutingSolution {
        tracks: vec![],
        vias: sol.vias.clone(),
        zones: vec![],
    };
    assert_eq!(
        check_drc(&board, &sol_vias_only),
        brute_force_check_drc(&board, &sol_vias_only)
    );
    let sol_zones_only = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: sol.zones.clone(),
    };
    assert_eq!(
        check_drc(&board, &sol_zones_only),
        brute_force_check_drc(&board, &sol_zones_only)
    );
}

#[test]
fn seed_build_net_components_matches_drc_connectivity_for_unflashed_tht() {
    let mut b = Board::builder("seed_drc_tht_parity", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .layers(4)
        .rules(pcb_core::DesignRules {
            allow_blind_buried_vias: true,
            allow_microvias: false,
            min_microvia_diameter: None,
            min_microvia_drill: None,
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    b.add_pad(
        "THT1",
        Point::mm(8.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.6),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(15.0, 10.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(n1),
    );
    let board = b.build();
    let pads: Vec<&pcb_core::Pad> = board.pads_on_net(n1).collect();

    // Case A: Buried via on L1..=L2 touching THT1's outer ring + track to S2 -> disconnected in BOTH!
    let buried_via = Via {
        net: n1,
        position: Point::mm(8.5, 10.0),
        diameter: Nm::from_mm(0.6),
        drill: Nm::from_mm(0.3),
        start_layer: LayerId(1),
        end_layer: LayerId(2),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let track = Track {
        net: n1,
        layer: LayerId(1),
        start: Point::mm(8.5, 10.0),
        end: Point::mm(15.0, 10.0),
        width: Nm::from_mm(0.25),
    };
    let seed_comps_a = pcb_core::build_net_components(
        &board,
        n1,
        &pads,
        &[pcb_core::IndexedTrack {
            track: track.clone(),
            layer_idx: 1,
        }],
        &[pcb_core::IndexedVia {
            via: buried_via.clone(),
            lo: 1,
            hi: 2,
        }],
        &[],
        &[],
        &[],
    );
    let drc_conn_a = pcb_drc::connectivity::check_connectivity(
        &board,
        &RoutingSolution {
            tracks: vec![track],
            vias: vec![buried_via],
            zones: vec![],
        },
    );
    assert_eq!(seed_comps_a.len(), 2);
    assert_eq!(drc_conn_a[0].component_count, 2);

    // Case B: Inner-layer L1 pour with hole around drill (half-side 0.5 mm: overlaps shape r=0.8 mm
    // but misses drill r=0.3 mm) -> disconnected in BOTH!
    let fp_miss = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(4.0, 6.0, 17.0, 14.0)),
        vec![Polygon::from_rect(Rect::from_mm(7.5, 9.5, 8.5, 10.5))],
    );
    let seed_comps_b = pcb_core::build_net_components(
        &board,
        n1,
        &pads,
        &[],
        &[],
        &[pcb_core::IndexedPlaneTrunk {
            trunk: pcb_core::PlaneTrunk {
                net: n1,
                layer: LayerId(1),
                polygons: vec![fp_miss.clone()],
            },
            layer_idx: 1,
        }],
        &[],
        &[],
    );
    let drc_conn_b = pcb_drc::connectivity::check_connectivity(
        &board,
        &RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![fp_miss],
            }],
        },
    );
    assert_eq!(seed_comps_b.len(), 2);
    assert_eq!(drc_conn_b[0].component_count, 2);

    // Case C: Inner-layer L1 solid-flooded pour covering THT1's barrel and S2 -> connected in BOTH!
    let fp_hit = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(4.0, 6.0, 17.0, 14.0)));
    let seed_comps_c = pcb_core::build_net_components(
        &board,
        n1,
        &pads,
        &[],
        &[],
        &[pcb_core::IndexedPlaneTrunk {
            trunk: pcb_core::PlaneTrunk {
                net: n1,
                layer: LayerId(1),
                polygons: vec![fp_hit.clone()],
            },
            layer_idx: 1,
        }],
        &[],
        &[],
    );
    let drc_conn_c = pcb_drc::connectivity::check_connectivity(
        &board,
        &RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![fp_hit],
            }],
        },
    );
    assert_eq!(seed_comps_c.len(), 1);
    assert_eq!(drc_conn_c[0].component_count, 1);
}

#[test]
fn hole_clearance_across_tracks_pads_vias_and_zones_with_barrel_deduplication_and_oracle_parity() {
    // 4-layer board with copper clearance = 0.20mm and min_hole_clearance = 0.40mm
    // so we can cleanly distinguish Clearance (copper-to-copper) from HoleClearance (drill-to-copper).
    let mut b = Board::builder("hole_clr_suite", Rect::from_mm(0.0, 0.0, 60.0, 30.0))
        .layers(4)
        .rules(pcb_core::DesignRules {
            trace_width: Nm::from_mm(0.20),
            clearance: Nm::from_mm(0.20),
            via_diameter: Nm::from_mm(0.60),
            via_drill: Nm::from_mm(0.30),
            edge_clearance: Nm::from_mm(0.50),
            min_hole_clearance: Some(Nm::from_mm(0.40)),
            allow_blind_buried_vias: true,
            allow_microvias: false,
            min_microvia_diameter: None,
            min_microvia_drill: None,
            ..pcb_core::DesignRules::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");

    // 1. Flashed THT pad on L0/L3 (copper diam=1.0mm -> r=0.5mm, drill=0.8mm -> r=0.4mm), unflashed on L1/L2.
    b.add_pad(
        "P_THT",
        Point::mm(10.0, 15.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        Some(n2),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    // 2. NPTH mounting hole (diam=drill=1.0mm -> r=0.5mm) on all layers.
    b.add_pad(
        "P_NPTH",
        Point::mm(25.0, 15.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
    );
    // 3. Flashed SMD pad on L0 (diam=1.0mm -> r=0.5mm) for via.drill <-> pad.copper test.
    b.add_smd_circle_pad(
        "P_SMD",
        Point::mm(40.0, 15.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n2),
    );
    // Keep N1/N2 connected-pad counts simple (single pad each on N1 is fine).
    b.add_smd_circle_pad(
        "P_N1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(n1),
    );
    let board = b.build();

    // Case A: Tracks vs flashed THT, unflashed THT, NPTH, and foreign Via.
    // - track#0 on L0 at y=15.85 (0.85mm from P_THT center):
    //   copper sep = 0.85 - 0.10 - 0.50 = 0.25mm (>= 0.20mm -> NO Clearance)
    //   hole sep   = 0.85 - 0.10 - 0.40 = 0.35mm (< 0.40mm -> HoleClearance!)
    // - track#1 on L1 (unflashed) at y=15.65 (0.65mm from P_THT center):
    //   barrel-only sep = 0.65 - 0.10 - 0.40 = 0.15mm (< both 0.20mm and 0.40mm)
    //   -> MUST emit ONLY 1 HoleClearance (required=0.40mm), NO Clearance!
    // - track#2 on L0 at y=15.75 (0.75mm from P_NPTH center):
    //   barrel-only sep = 0.75 - 0.10 - 0.50 = 0.15mm (< both 0.20mm and 0.40mm)
    //   -> MUST emit ONLY 1 HoleClearance (required=0.40mm), NO Clearance!
    // - track#3 on L0 near foreign via#0 at (50, 15) (via diam=0.60 -> r=0.30, drill=0.30 -> r=0.15):
    //   track at y=15.62 (0.62mm from via center):
    //   copper sep = 0.62 - 0.10 - 0.30 = 0.22mm (>= 0.20mm -> NO Clearance)
    //   hole sep   = 0.62 - 0.10 - 0.15 = 0.37mm (< 0.40mm -> HoleClearance!)
    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(8.0, 15.85),
                end: Point::mm(12.0, 15.85),
                width: Nm::from_mm(0.20),
            },
            Track {
                net: n1,
                layer: LayerId(1),
                start: Point::mm(8.0, 15.65),
                end: Point::mm(12.0, 15.65),
                width: Nm::from_mm(0.20),
            },
            Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(23.0, 15.75),
                end: Point::mm(27.0, 15.75),
                width: Nm::from_mm(0.20),
            },
            Track {
                net: n1,
                layer: LayerId(0),
                start: Point::mm(48.0, 15.62),
                end: Point::mm(52.0, 15.62),
                width: Nm::from_mm(0.20),
            },
        ],
        vias: vec![
            // via#0 (N2) at (50, 15) for track#3 and via#1
            Via {
                net: n2,
                position: Point::mm(50.0, 15.0),
                diameter: Nm::from_mm(0.60),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // via#1 (N1) at (50.82, 15.0): 0.82mm from via#0
            // copper sep = 0.82 - 0.30 - 0.30 = 0.22mm (>= 0.20mm -> NO Clearance)
            // hole sep   = 0.82 - 0.15 - 0.30 = 0.37mm (< 0.40mm -> HoleClearance!)
            Via {
                net: n1,
                position: Point::mm(50.82, 15.0),
                diameter: Nm::from_mm(0.60),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // via#2 (N1) at (41.02, 15.0): 1.02mm from P_SMD (r=0.50)
            // copper sep = 1.02 - 0.50 - 0.30 = 0.22mm (>= 0.20mm -> NO Clearance)
            // via.drill <-> P_SMD copper = 1.02 - 0.50 - 0.15 = 0.37mm (< 0.40mm -> HoleClearance!)
            Via {
                net: n1,
                position: Point::mm(41.02, 15.0),
                diameter: Nm::from_mm(0.60),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![
            // Zone#0 (N1) on L0: box [10.75..13.0, 14.0..16.0] -> 0.75mm from P_THT center
            // copper sep = 0.75 - 0.50 = 0.25mm (>= 0.20mm -> NO Clearance)
            // hole sep   = 0.75 - 0.40 = 0.35mm (< 0.40mm -> HoleClearance!)
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    10.75, 14.0, 13.0, 16.0,
                )))],
            },
            // Zone#1 (N1) on L0: box [48.0..49.48, 13.0..14.0] -> wait: put at x=[47.0..49.48], y=[14.0..16.0]
            // 0.52mm from via#0 (50, 15):
            // copper sep = 0.52 - 0.30 = 0.22mm (>= 0.20mm -> NO Clearance)
            // hole sep   = 0.52 - 0.15 = 0.37mm (< 0.40mm -> HoleClearance!)
            FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    47.0, 14.0, 49.48, 16.0,
                )))],
            },
        ],
    };

    let rep = check_drc(&board, &sol);
    assert_eq!(rep, brute_force_check_drc(&board, &sol));
    assert!(!rep.is_clean());

    let clearances: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
        .collect();
    assert!(
        clearances.is_empty(),
        "expected zero Clearance violations (all copper seps pass or deduplicated on barrel-only pads), got: {clearances:?}"
    );

    let hole_clrs: Vec<_> = rep
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::HoleClearance {
                item_a,
                item_b,
                layer,
                actual_nm,
                required_nm,
            } => {
                assert_eq!(v.severity, Severity::Error);
                Some((
                    item_a.as_str(),
                    item_b.as_str(),
                    *layer,
                    *actual_nm,
                    *required_nm,
                ))
            }
            _ => None,
        })
        .collect();
    assert_eq!(
        hole_clrs,
        vec![
            ("track#0(N1)", "pad(P_THT)", LayerId(0), 350_000, 400_000),
            ("track#1(N1)", "pad(P_THT)", LayerId(1), 150_000, 400_000),
            ("track#2(N1)", "pad(P_NPTH)", LayerId(0), 150_000, 400_000),
            ("track#3(N1)", "via#0(N2)", LayerId(0), 370_000, 400_000),
            ("via#0(N2)", "via#1(N1)", LayerId(0), 370_000, 400_000),
            ("via#2(N1)", "pad(P_SMD)", LayerId(0), 370_000, 400_000),
            ("zone#0[0](N1)", "pad(P_THT)", LayerId(0), 350_000, 400_000),
            ("zone#1[0](N1)", "via#0(N2)", LayerId(0), 370_000, 400_000),
        ]
    );
}

#[test]
fn hole_to_hole_and_drill_overlap_clean_partition_span_and_pad_exemptions_with_oracle_parity() {
    let mut b = Board::builder("h2h_partition", Rect::from_mm(0.0, 0.0, 50.0, 30.0))
        .layers(4)
        .rules(pcb_core::DesignRules {
            trace_width: Nm::from_mm(0.20),
            clearance: Nm::from_mm(0.10),
            via_diameter: Nm::from_mm(0.50),
            via_drill: Nm::from_mm(0.30),
            edge_clearance: Nm::from_mm(0.50),
            min_hole_to_hole: Some(Nm::from_mm(0.35)),
            allow_blind_buried_vias: true,
            allow_microvias: false,
            min_microvia_diameter: None,
            min_microvia_drill: None,
            ..pcb_core::DesignRules::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");

    // Fixed input pad <-> pad pair with tiny 0.05mm barrel separation -> MUST BE EXEMPT!
    b.add_tht_pad(
        "P1",
        Point::mm(5.0, 15.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.8),
        Some(n1),
    );
    b.add_tht_pad(
        "P2",
        Point::mm(5.85, 15.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.8),
        Some(n1),
    );
    // NPTH pad at (20, 15) with drill=0.8mm (r=0.4mm).
    b.add_pad(
        "NPTH",
        Point::mm(20.0, 15.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(0.8),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![
            // via#0 (N1) & via#1 (N1): same-net overlapping-span, center_dist=0.50mm
            // drill_r_sum = 0.30mm -> barrel_sep = 0.20mm (< 0.35mm) -> HoleToHole ONLY (no DrillOverlap)
            Via {
                net: n1,
                position: Point::mm(30.0, 10.0),
                diameter: Nm::from_mm(0.50),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(30.50, 10.0),
                diameter: Nm::from_mm(0.50),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // via#2 (N1) & via#3 (N2): different-net overlapping-span, center_dist=0.20mm < 0.30mm
            // -> DrillOverlap ONLY (no HoleToHole!)
            Via {
                net: n1,
                position: Point::mm(35.0, 20.0),
                diameter: Nm::from_mm(0.50),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n2,
                position: Point::mm(35.20, 20.0),
                diameter: Nm::from_mm(0.50),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // via#4 (N1, L0..=L1) & via#5 (N1, L2..=L3): disjoint Blind/Buried Via spans at same XY
            // -> EXEMPT from both DrillOverlap and HoleToHole!
            Via {
                net: n1,
                position: Point::mm(42.0, 15.0),
                diameter: Nm::from_mm(0.50),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n1,
                position: Point::mm(42.0, 15.0),
                diameter: Nm::from_mm(0.50),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(2),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            // via#6 (N1) near NPTH (20, 15): center_dist = 0.80mm
            // drill_r_sum = 0.40 + 0.15 = 0.55mm -> barrel_sep = 0.25mm (< 0.35mm) -> HoleToHole!
            // copper sep = 0.80 - 0.40 - 0.25 = 0.15mm (>= 0.10mm -> NO Clearance)
            Via {
                net: n1,
                position: Point::mm(20.80, 15.0),
                diameter: Nm::from_mm(0.50),
                drill: Nm::from_mm(0.30),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        zones: vec![],
    };

    let rep = check_drc(&board, &sol);
    assert_eq!(rep, brute_force_check_drc(&board, &sol));

    let drill_overlaps: Vec<_> = rep
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::DrillOverlap {
                item_a,
                item_b,
                actual_nm,
                required_nm,
            } => Some((item_a.as_str(), item_b.as_str(), *actual_nm, *required_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        drill_overlaps,
        vec![("via#2(N1)", "via#3(N2)", 200_000, 300_000)]
    );

    let hole_to_holes: Vec<_> = rep
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::HoleToHole {
                item_a,
                item_b,
                actual_nm,
                required_nm,
            } => {
                assert_eq!(v.severity, Severity::Error);
                Some((item_a.as_str(), item_b.as_str(), *actual_nm, *required_nm))
            }
            _ => None,
        })
        .collect();
    assert_eq!(
        hole_to_holes,
        vec![
            ("via#0(N1)", "via#1(N1)", 200_000, 350_000),
            ("via#6(N1)", "pad(NPTH)", 250_000, 350_000),
        ]
    );
}

#[test]
fn local_pad_clearance_tier_override_tracks_vias_zones_and_hole_independence() {
    use pcb_core::{
        DesignRules, FilledPolygon, FilledZone, FilledZoneKind, PadShape, Polygon, Track, Via,
    };

    // Board: default clearance = 0.25mm, min_clearance = 0.10mm, min_hole_clearance = 0.25mm.
    // Net HV has clearance = 0.50mm.
    let mut b = Board::builder("local_pad_clr_drc", Rect::from_mm(0.0, 0.0, 40.0, 30.0))
        .layers(2)
        .rules(DesignRules {
            clearance: Nm::from_mm(0.25),
            min_clearance: Some(Nm::from_mm(0.10)),
            min_hole_clearance: Some(Nm::from_mm(0.25)),
            ..Default::default()
        });
    let n_sig = b.add_net("SIG");
    let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.50)));

    // 0: Tightened SMD pad (clearance 0.12mm < default 0.25mm and < HV 0.50mm) at (5, 10), diam 1.0 (r=0.5)
    b.add_smd_circle_pad(
        "TIGHT_SMD",
        Point::mm(5.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_sig),
    );
    // 1: Enlarged fiducial SMD pad (clearance 0.60mm > default 0.25mm and > HV 0.50mm) at (15, 10), diam 1.0 (r=0.5)
    b.add_smd_circle_pad(
        "BIG_FID",
        Point::mm(15.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        None,
    );
    // 2: Tightened THT pad (clearance 0.12mm, flashed diam 1.0, drill 0.8 -> r_cu=0.5, r_drill=0.4) at (25, 10)
    //    Hole-to-Copper Clearance must STILL enforce min_hole_clearance = 0.25mm!
    b.add_tht_pad(
        "TIGHT_THT",
        Point::mm(25.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.8),
        Some(n_sig),
    );
    // 3: Enlarged NPTH pad (clearance 0.60mm > min_hole_clearance 0.25mm, drill 1.0 -> r=0.5) at (33, 10)
    b.add_pad(
        "BIG_NPTH",
        Point::mm(33.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
    );

    let mut board = b.build();
    board.pads[0].clearance = Some(Nm::from_mm(0.12));
    board.pads[1].clearance = Some(Nm::from_mm(0.60));
    board.pads[2].clearance = Some(Nm::from_mm(0.12));
    board.pads[3].clearance = Some(Nm::from_mm(0.60));

    // A) Passing solution for tightened SMD (HV track at 0.14mm gap >= 0.12mm, HV via at 0.14mm gap >= 0.12mm,
    //    HV zone with zone_clearance=0.30mm at 0.14mm gap >= 0.12mm).
    //    Track width = 0.20 (half = 0.10): edge at x = 5.0 + 0.5 + 0.14 + 0.10 = 5.74.
    //    Via diam = 0.60 (r = 0.30): center at y = 10.0 + 0.5 + 0.14 + 0.30 = 10.94.
    //    Zone edge at y = 10.0 - 0.5 - 0.14 = 9.36 (below pad).
    let sol_pass = RoutingSolution {
        tracks: vec![Track {
            net: n_hv,
            layer: LayerId::TOP,
            start: Point::mm(5.74, 8.0),
            end: Point::mm(5.74, 12.0),
            width: Nm::from_mm(0.20),
        }],
        vias: vec![Via::standard(
            n_hv,
            Point::mm(5.0, 10.94),
            Nm::from_mm(0.60),
            Nm::from_mm(0.30),
            LayerId::TOP,
            LayerId::BOTTOM,
        )],
        zones: vec![FilledZone {
            net: n_hv,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.30)),
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                3.0, 7.0, 5.2, 9.36,
            )))],
        }],
    };
    let rep_pass = check_drc(&board, &sol_pass);
    let clr_errs: Vec<_> = rep_pass
        .violations
        .iter()
        .filter(|v| {
            matches!(
                v.kind,
                ViolationKind::Clearance { .. } | ViolationKind::HoleClearance { .. }
            )
        })
        .collect();
    assert!(
        clr_errs.is_empty(),
        "tightened pad clearance 0.12mm must override HV (0.50mm) and zone (0.30mm): {clr_errs:?}"
    );

    // B) Violating cases:
    //    - HV track at 0.45mm from BIG_FID (r=0.5, track half=0.10 -> x = 15 + 0.5 + 0.45 + 0.10 = 16.05):
    //      0.45mm < 0.60mm -> Clearance error (even though BVH default is 0.25mm and HV is 0.50mm!)
    //    - HV zone at 0.45mm below BIG_FID (y_max = 10 - 0.5 - 0.45 = 9.05): 0.45mm < 0.60mm -> Clearance error.
    //    - HV track at 0.13mm from TIGHT_THT copper (r_cu=0.5, r_drill=0.4, half=0.10 -> x = 25 + 0.5 + 0.13 + 0.10 = 25.73):
    //      copper gap = 0.13mm >= 0.12mm (NO copper Clearance error),
    //      hole gap = 25.73 - 25.0 - 0.4 - 0.10 = 0.23mm < 0.25mm -> HoleClearance error!
    //    - HV track at 0.45mm from BIG_NPTH barrel (r=0.5, half=0.10 -> x = 33 + 0.5 + 0.45 + 0.10 = 34.05):
    //      gap = 0.45mm < max(0.60, 0.25) = 0.60mm -> single Clearance error (no double-report with HoleClearance).
    let sol_fail = RoutingSolution {
        tracks: vec![
            Track {
                net: n_hv,
                layer: LayerId::TOP,
                start: Point::mm(16.05, 8.0),
                end: Point::mm(16.05, 12.0),
                width: Nm::from_mm(0.20),
            },
            Track {
                net: n_hv,
                layer: LayerId::TOP,
                start: Point::mm(25.73, 8.0),
                end: Point::mm(25.73, 12.0),
                width: Nm::from_mm(0.20),
            },
            Track {
                net: n_hv,
                layer: LayerId::TOP,
                start: Point::mm(34.05, 8.0),
                end: Point::mm(34.05, 12.0),
                width: Nm::from_mm(0.20),
            },
        ],
        vias: vec![],
        zones: vec![FilledZone {
            net: n_hv,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.20)),
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                13.0, 7.0, 15.5, 9.05,
            )))],
        }],
    };
    let rep_fail = check_drc(&board, &sol_fail);
    let mut clr_pairs: Vec<(&str, &str, i64)> = Vec::new();
    let mut hole_pairs: Vec<(&str, &str, i64)> = Vec::new();
    for v in &rep_fail.violations {
        match &v.kind {
            ViolationKind::Clearance {
                item_a,
                item_b,
                required_nm,
                ..
            } => clr_pairs.push((item_a.as_str(), item_b.as_str(), *required_nm)),
            ViolationKind::HoleClearance {
                item_a,
                item_b,
                required_nm,
                ..
            } => hole_pairs.push((item_a.as_str(), item_b.as_str(), *required_nm)),
            _ => {}
        }
    }
    assert_eq!(
        clr_pairs,
        vec![
            ("track#0(N2)", "pad(BIG_FID)", 600_000),
            ("track#2(N2)", "pad(BIG_NPTH)", 600_000),
            ("zone#0[0](N2)", "pad(BIG_FID)", 600_000),
        ]
    );
    assert_eq!(hole_pairs, vec![("track#1(N2)", "pad(TIGHT_THT)", 250_000)]);
    assert_eq!(rep_pass, brute_force_check_drc(&board, &sol_pass));
    assert_eq!(rep_fail, brute_force_check_drc(&board, &sol_fail));
}

#[test]
fn drc_validates_microvia_rules_and_adjacent_layer_span() {
    let mut b = Board::builder("microvia_drc", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n1 = b.add_net("N1");
    let mut board = b.build();
    board.layers = vec![
        pcb_core::Layer::new(LayerId(0), "F.Cu"),
        pcb_core::Layer::new(LayerId(1), "In1.Cu"),
        pcb_core::Layer::new(LayerId(2), "In2.Cu"),
        pcb_core::Layer::new(LayerId(3), "B.Cu"),
    ];
    board.rules.via_diameter = Nm::from_mm(0.60);
    board.rules.via_drill = Nm::from_mm(0.30);
    board.rules.min_via_diameter = Some(Nm::from_mm(0.45));
    board.rules.min_via_drill = Some(Nm::from_mm(0.30));
    board.rules.min_via_annular_ring = Some(Nm::from_mm(0.05));
    board.rules.min_microvia_diameter = Some(Nm::from_mm(0.20));
    board.rules.min_microvia_drill = Some(Nm::from_mm(0.10));
    board.rules.allow_blind_buried_vias = false;
    board.rules.allow_microvias = true;

    let mk_micro = |x: f64, diam: f64, drill: f64, s: u8, e: u8| {
        let mut v = Via::standard(
            n1,
            Point::mm(x, 10.0),
            Nm::from_mm(diam),
            Nm::from_mm(drill),
            LayerId(s),
            LayerId(e),
        );
        v.kind = pcb_core::ViaKind::Micro;
        v
    };

    // 1. Valid adjacent microvia passes cleanly even when allow_blind_buried_vias = false.
    let valid_sol = RoutingSolution {
        tracks: Vec::new(),
        vias: vec![mk_micro(5.0, 0.25, 0.10, 0, 1)],
        zones: Vec::new(),
    };
    let rep = check_drc(&board, &valid_sol);
    assert!(
        rep.is_clean(),
        "valid microvia should pass DRC cleanly: {:?}",
        rep.violations
    );

    // 2. allow_microvias = false rejects microvia with ViaGeometry.
    let mut disallowed_board = board.clone();
    disallowed_board.rules.allow_microvias = false;
    let rep = check_drc(&disallowed_board, &valid_sol);
    assert!(
        rep.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::ViaGeometry { reason, .. } if reason.contains("allow_microvias=false")
        )),
        "expected allow_microvias ViaGeometry error, got {:?}",
        rep.violations
    );

    // 3. Non-adjacent microvia span (F.Cu -> In2.Cu) rejected with ViaGeometry.
    let non_adj_sol = RoutingSolution {
        tracks: Vec::new(),
        vias: vec![mk_micro(5.0, 0.25, 0.10, 0, 2)],
        zones: Vec::new(),
    };
    let rep = check_drc(&board, &non_adj_sol);
    assert!(
        rep.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::ViaGeometry { reason, .. } if reason.contains("adjacent")
        )),
        "expected adjacent-layer ViaGeometry error, got {:?}",
        rep.violations
    );

    // 4. Microvia below min_microvia_drill (0.08 < 0.10) rejected with ViaGeometry.
    let small_drill_sol = RoutingSolution {
        tracks: Vec::new(),
        vias: vec![mk_micro(5.0, 0.25, 0.08, 0, 1)],
        zones: Vec::new(),
    };
    let rep = check_drc(&board, &small_drill_sol);
    assert!(
        rep.violations
            .iter()
            .any(|v| matches!(&v.kind, ViolationKind::ViaGeometry { .. })),
        "expected small microvia drill ViaGeometry error"
    );

    // 5. Microvia below min_microvia_diameter (0.18 < 0.20) or min_via_annular_ring (0.04 < 0.05) rejected.
    let small_diam_sol = RoutingSolution {
        tracks: Vec::new(),
        vias: vec![mk_micro(5.0, 0.18, 0.10, 0, 1)],
        zones: Vec::new(),
    };
    let rep = check_drc(&board, &small_diam_sol);
    assert!(
        rep.violations
            .iter()
            .any(|v| matches!(&v.kind, ViolationKind::ViaGeometry { .. })),
        "expected small microvia diameter/annular ViaGeometry error"
    );
}

#[test]
fn drc_measures_unflashed_via_layers_from_drill_radius() {
    let mut b = Board::builder("unflashed_via_drc", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    let mut board = b.build();
    board.layers = vec![
        pcb_core::Layer::new(LayerId(0), "F.Cu"),
        pcb_core::Layer::new(LayerId(1), "In1.Cu"),
        pcb_core::Layer::new(LayerId(2), "In2.Cu"),
        pcb_core::Layer::new(LayerId(3), "B.Cu"),
    ];
    board.rules.trace_width = Nm::from_mm(0.20);
    board.rules.clearance = Nm::from_mm(0.20);
    board.rules.min_hole_clearance = Some(Nm::from_mm(0.25));

    let mut via = Via::standard(
        n1,
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.0), // flashed radius = 0.50mm
        Nm::from_mm(0.3), // drill radius = 0.15mm
        LayerId(0),
        LayerId(3),
    );
    via.flashed_layers = Some(LayerSet::Some(vec![LayerId(0), LayerId(3)]));
    via.remove_unused_layers = true;
    via.keep_end_layers = true;

    // Foreign track (w=0.20, hw=0.10) on unflashed In1.Cu at x=10.51:
    // dist from center = 0.51 -> from drill edge = 0.51 - 0.10 - 0.15 = 0.26 >= 0.25 (CLEAN!)
    // (Would short if flashed: 0.51 - 0.10 - 0.50 = -0.09 < 0.20!)
    let clean_sol = RoutingSolution {
        tracks: vec![Track {
            net: n2,
            layer: LayerId(1),
            start: Point::mm(10.51, 5.0),
            end: Point::mm(10.51, 15.0),
            width: Nm::from_mm(0.20),
        }],
        vias: vec![via.clone()],
        zones: Vec::new(),
    };
    let rep = check_drc(&board, &clean_sol);
    assert!(
        rep.is_clean(),
        "foreign track clearing unflashed via drill barrel must pass DRC: {:?}",
        rep.violations
    );

    // Same track moved to x=10.49 -> from drill edge = 0.24 < 0.25 -> single HoleClearance (no double-report).
    let tight_sol = RoutingSolution {
        tracks: vec![Track {
            net: n2,
            layer: LayerId(1),
            start: Point::mm(10.49, 5.0),
            end: Point::mm(10.49, 15.0),
            width: Nm::from_mm(0.20),
        }],
        vias: vec![via.clone()],
        zones: Vec::new(),
    };
    let rep = check_drc(&board, &tight_sol);
    let tight_errors: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| v.severity == Severity::Error)
        .collect();
    assert_eq!(
        tight_errors.len(),
        1,
        "must not double-report barrel-only error: {:?}",
        rep.violations
    );
    assert!(
        matches!(tight_errors[0].kind, ViolationKind::HoleClearance { .. }),
        "expected HoleClearance on unflashed via barrel, got {:?}",
        tight_errors[0]
    );

    // Same track at x=10.51 on FLASHED F.Cu -> must fail with Clearance!
    let flashed_sol = RoutingSolution {
        tracks: vec![Track {
            net: n2,
            layer: LayerId(0),
            start: Point::mm(10.51, 5.0),
            end: Point::mm(10.51, 15.0),
            width: Nm::from_mm(0.20),
        }],
        vias: vec![via.clone()],
        zones: Vec::new(),
    };
    let rep = check_drc(&board, &flashed_sol);
    assert!(
        rep.violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::Clearance { .. })),
        "foreign track on flashed outer layer must fail Clearance: {:?}",
        rep.violations
    );

    // Disjoint flashed layers: THT pad flashed ONLY on In1.Cu (size 1.0, drill 0.6) next to
    // through-via flashed ONLY on F.Cu/B.Cu (size 1.0, drill 0.3) at dx = 1.0mm:
    // - On In1.Cu: via.drill/2 (0.15) + pad.copper/2 (0.50) = 0.65 -> sep = 0.35 >= 0.25 (clean)
    // - On F.Cu:   via.copper/2 (0.50) + pad.drill/2 (0.30) = 0.80 -> sep = 0.20 < 0.25 (MUST catch HoleClearance!)
    let mut board_disjoint = board.clone();
    board_disjoint.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(1),
        name: "THT_IN1".into(),
        position: Point::mm(11.0, 10.0),
        copper_offset: Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId(1)),
        net: Some(n2),
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        zone_connect: None,
        clearance: None,
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        remove_unused_layers: true,
        keep_end_layers: false,
    });
    let disjoint_sol = RoutingSolution {
        tracks: Vec::new(),
        vias: vec![via.clone()],
        zones: Vec::new(),
    };
    let rep = check_drc(&board_disjoint, &disjoint_sol);
    assert!(
        rep.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::HoleClearance {
                layer: LayerId(0),
                ..
            }
        )),
        "disjoint flashed THT pad vs via must still catch via.copper vs pad.drill on L0: {:?}",
        rep.violations
    );

    // Single-unflashed via-to-via: through-via (flashed F.Cu/B.Cu, drill 0.3) next to buried via
    // (L1..=L2, flashed L1/L2, diam 0.6, drill 0.3) at dx = 0.65mm:
    // Shared layers are L1/L2 where through-via is barrel-only (r=0.15) and buried is flashed (r=0.30).
    // sep = 0.65 - 0.15 - 0.30 = 0.20 < 0.25 -> MUST emit single HoleClearance (no Clearance double-report).
    let mut board_bb = board.clone();
    board_bb.rules.allow_blind_buried_vias = true;
    let buried = Via::standard(
        n2,
        Point::mm(10.65, 10.0),
        Nm::from_mm(0.6),
        Nm::from_mm(0.3),
        LayerId(1),
        LayerId(2),
    );
    let vv_sol = RoutingSolution {
        tracks: Vec::new(),
        vias: vec![via, buried],
        zones: Vec::new(),
    };
    let rep = check_drc(&board_bb, &vv_sol);
    let vv_errors: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| v.severity == Severity::Error)
        .collect();
    assert_eq!(
        vv_errors.len(),
        1,
        "single-unflashed via-to-via must not double-report Clearance + HoleClearance: {:?}",
        rep.violations
    );
    assert!(
        matches!(vv_errors[0].kind, ViolationKind::HoleClearance { .. }),
        "expected HoleClearance, got {:?}",
        vv_errors[0]
    );
}

#[test]
fn copper_graphics_enforce_clearance_and_hole_clearance_without_edge_clearance() {
    use pcb_core::{DesignRules, FilledZoneKind};

    let mut b = Board::builder("cg-drc", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(DesignRules {
        trace_width: Nm::from_um(250),
        clearance: Nm::from_um(200),
        via_diameter: Nm::from_um(600),
        via_drill: Nm::from_um(300),
        edge_clearance: Nm::from_um(500),
        min_hole_clearance: Some(Nm::from_um(400)),
        ..DesignRules::default()
    });
    let n1 = b.add_net("SIG");
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(2.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    // 0: Segment on F.Cu at y = 10.0, x in [6.0, 12.0], width = 0.40 mm (half = 0.20 mm)
    b.add_copper_graphic_segment(
        LayerId::TOP,
        Point::mm(6.0, 10.0),
        Point::mm(12.0, 10.0),
        Nm::from_um(400),
    );
    // 1: Filled polygon on F.Cu: [16.0, 18.0] x [9.0, 11.0]
    b.add_copper_graphic_polygon(
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(16.0, 9.0, 18.0, 11.0)),
    );
    // 2: Fixed Copper Graphic right on the board edge (must NOT trigger BoardEdge!)
    b.add_copper_graphic_segment(
        LayerId::TOP,
        Point::mm(0.0, 0.0),
        Point::mm(5.0, 0.0),
        Nm::from_um(200),
    );
    let board = b.build();
    assert!(board.validate().is_ok());

    // Empty solution: fixed Copper Graphic at the board edge must NOT emit BoardEdge.
    let empty_rep = check_drc(&board, &RoutingSolution::default());
    assert!(
        empty_rep.is_clean(),
        "fixed copper graphic on board edge must not trigger BoardEdge: {:?}",
        empty_rep.violations
    );

    // Track violating Segment (0.20 half_cg + 0.125 half_tr + 0.20 clr = 0.525; place at y=10.45 -> actual=0.125 < 0.20)
    // Track violating Polygon (x=18.25, half_tr=0.125 -> actual=0.125 < 0.20)
    // Via passing copper clearance (0.30 + 0.20 = 0.50) to Polygon at x=18.51 (actual_cu=0.21 >= 0.20),
    //   but violating HoleClearance (0.15 + 0.40 = 0.55; actual_hole = 0.51 - 0.15 = 0.36 < 0.40)!
    // Zone violating Segment on F.Cu (gap = 0.10 < 0.20)
    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(7.0, 10.45),
                end: Point::mm(11.0, 10.45),
                width: Nm::from_um(250),
            },
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(18.25, 9.0),
                end: Point::mm(18.25, 11.0),
                width: Nm::from_um(250),
            },
        ],
        vias: vec![Via::standard(
            n1,
            Point::mm(18.51, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId::TOP,
            LayerId::BOTTOM,
        )],
        zones: vec![FilledZone {
            net: n1,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                7.0, 8.0, 11.0, 9.70,
            )))],
        }],
    };
    let rep = check_drc(&board, &sol);
    assert_eq!(rep, brute_force_check_drc(&board, &sol));
    let clearances: Vec<_> = rep
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::Clearance {
                item_a,
                item_b,
                actual_nm,
                required_nm,
                ..
            } => Some((item_a.as_str(), item_b.as_str(), *actual_nm, *required_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        clearances,
        vec![
            ("track#0(N1)", "copper_graphic#0", 125_000, 200_000),
            ("track#1(N1)", "copper_graphic#1", 125_000, 200_000),
            ("zone#0[0](N1)", "copper_graphic#0", 100_000, 200_000),
        ]
    );
    let hole_clrs: Vec<_> = rep
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::HoleClearance {
                item_a,
                item_b,
                actual_nm,
                required_nm,
                ..
            } => Some((item_a.as_str(), item_b.as_str(), *actual_nm, *required_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        hole_clrs,
        vec![("via#0(N1)", "copper_graphic#1", 360_000, 400_000)]
    );
}

#[test]
fn slotted_oval_drills_npth_slots_and_offset_pads_match_brute_force_oracle() {
    use pcb_core::{DesignRules, PadShape};
    let rules = DesignRules {
        clearance: Nm::from_mm(0.2),
        min_clearance: Some(Nm::from_mm(0.2)),
        edge_clearance: Nm::from_mm(0.5),
        min_hole_clearance: Some(Nm::from_mm(0.25)),
        min_hole_to_hole: Some(Nm::from_mm(0.25)),
        ..DesignRules::default()
    };

    let mut b = Board::builder(
        "slotted_and_offset_drc",
        Rect::from_mm(0.0, 0.0, 40.0, 20.0),
    )
    .rules(rules);
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");

    // 1. Rotated circle pad with copper_offset (+1.0, -0.5) rotated +90 deg CCW -> copper_center (10.5, 11.0).
    b.add_pad_with_offset(
        "OFFSET_CIRC",
        Point::mm(10.0, 10.0),
        Point::mm(1.0, -0.5),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        90_000,
        LayerSet::All,
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    // 2. PTH slotted oval pad at (20, 10) rotated 90 deg CCW: horizontal drill 3.0 x 1.0 mm,
    //    flashed ONLY on F.Cu so B.Cu exposes the slotted barrel.
    b.add_pad(
        "SLOT_PTH",
        Point::mm(20.0, 10.0),
        PadShape::Oval {
            width: Nm::from_mm(1.8),
            height: Nm::from_mm(3.8),
        },
        90_000,
        LayerSet::Single(LayerId::TOP),
        Some(n1),
        Some(pcb_core::DrillShape::Oval {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(3.0),
        }),
    );
    // 3. NPTH oval slot at (30, 10), vertical 1.5 x 3.0 mm (x in [29.25, 30.75], y in [8.5, 11.5]).
    b.add_pad(
        "SLOT_NPTH",
        Point::mm(30.0, 10.0),
        PadShape::Oval {
            width: Nm::from_mm(1.5),
            height: Nm::from_mm(3.0),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Oval {
            width: Nm::from_mm(1.5),
            height: Nm::from_mm(3.0),
        }),
    );
    // Anchor pad for N2 so N2 is connected.
    b.add_smd_circle_pad(
        "P2",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            // Track#0: 0.1 mm from OFFSET_CIRC shifted copper top edge (y=12.0, track half 0.1 -> y=12.2).
            Track {
                start: Point::mm(9.5, 12.2),
                end: Point::mm(11.5, 12.2),
                width: Nm::from_mm(0.2),
                layer: LayerId::TOP,
                net: n2,
            },
            // Track#1 on B.Cu (unflashed layer of SLOT_PTH): 0.15 mm from horizontal slot end (x=21.5 -> x=21.75).
            Track {
                start: Point::mm(21.75, 9.0),
                end: Point::mm(21.75, 11.0),
                width: Nm::from_mm(0.2),
                layer: LayerId::BOTTOM,
                net: n2,
            },
            // Track#2: 0.30 mm from NPTH oval slot right edge (x=30.75 -> x=31.15; < edge_clearance 0.50 mm!).
            Track {
                start: Point::mm(31.15, 8.5),
                end: Point::mm(31.15, 11.5),
                width: Nm::from_mm(0.2),
                layer: LayerId::TOP,
                net: n2,
            },
        ],
        vias: vec![
            // Via#0: drill 0.4 mm (r=0.2) at (21.6, 10.0) -> overlaps SLOT_PTH horizontal slot end (x=21.5)!
            Via::standard(
                n1,
                Point::mm(21.6, 10.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.4),
                LayerId::TOP,
                LayerId::BOTTOM,
            ),
            // Via#1: drill 0.4 mm (r=0.2) at (18.2, 10.0) -> 0.1 mm barrel sep from SLOT_PTH left end (x=18.5) -> HoleToHole!
            Via::standard(
                n1,
                Point::mm(18.2, 10.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.4),
                LayerId::TOP,
                LayerId::BOTTOM,
            ),
        ],
        zones: vec![],
    };

    let rep = check_drc(&board, &sol);
    let oracle = brute_force_check_drc(&board, &sol);
    assert_eq!(
        rep, oracle,
        "pcb-drc must match brute-force oracle bit-for-bit"
    );

    assert!(rep.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::Clearance { item_a, item_b, actual_nm, .. }
        if item_a == "track#0(N2)" && item_b == "pad(OFFSET_CIRC)" && (*actual_nm - 100_000).abs() <= 1
    )), "expected offset pad Clearance: {:?}", rep.violations);
    assert!(rep.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::HoleClearance { item_a, item_b, actual_nm, .. }
        if item_a == "track#1(N2)" && item_b == "pad(SLOT_PTH)" && (*actual_nm - 150_000).abs() <= 1
    )), "expected slotted drill HoleClearance: {:?}", rep.violations);
    assert!(
        rep.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::BoardEdge { item, actual_nm, required_nm, .. }
            if item == "track#2(N2)" && (*actual_nm - 300_000).abs() <= 1 && *required_nm == 500_000
        )),
        "expected NPTH oval slot BoardEdge violation: {:?}",
        rep.violations
    );
    assert!(
        rep.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::DrillOverlap { item_a, item_b, .. }
            if item_a == "via#0(N1)" && item_b == "pad(SLOT_PTH)"
        )),
        "expected slotted drill DrillOverlap: {:?}",
        rep.violations
    );
    assert!(rep.violations.iter().any(|v| matches!(
        &v.kind,
        ViolationKind::HoleToHole { item_a, item_b, actual_nm, .. }
        if item_a == "via#1(N1)" && item_b == "pad(SLOT_PTH)" && (*actual_nm - 100_000).abs() <= 1
    )), "expected slotted drill HoleToHole: {:?}", rep.violations);
}
