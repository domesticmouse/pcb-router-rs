use std::f64::consts::{FRAC_PI_2, TAU};

use super::reference_planes::{REF_PLANE_MIN_SPLIT_RUN_NM, SplitRunDsu, antipad_query_expand};
use super::slivers::{
    is_sliver_tip, points_to_int_contour, polygon_to_sliver_contour, sliver_capsule, sliver_circle,
};
use super::starved_thermals::{
    PadOffsetRing, count_resolved_thermal_spokes, is_spoke_too_narrow, offset_along_normal,
    thermal_ring_sample_count,
};
use super::*;
use i_overlay::i_float::int::point::IntPoint;
use pcb_core::polygonize::PolygonizeMode;
use pcb_core::{
    Board, FilledPolygon, FilledZone, FilledZoneKind, LayerId, NetId, Nm, PadConnection, Point,
    Polygon, Rect, RoutingSolution, Track, Via, ZoneOutline,
};
use pcb_core::{DrillShape, LayerRole, Pad, PadShape};

use crate::{Severity, ViolationKind, check_drc};

fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
    Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1))
}

/// Construct a single `FilledPolygon` covering `[1, 19] x [1, 19]` with a thermal void
/// `[cx - v, cx + v] x [cy - v, cy + v]` around `(cx, cy)` and a pad copper island
/// `[cx - p, cx + p] x [cy - p, cy + p]` connected to the outer pour by:
/// - 1 spoke (`-Y` bridge of width `w_bottom`), and optionally
/// - a 2nd spoke (`+Y` bridge of width `w_top`, reaching to `top_reach_from_center` where
///   `>= v` bridges into the outer pour and `< v` is a non-bridging stub).
fn make_one_or_two_spoke_poly(
    cx: f64,
    cy: f64,
    pad_half: f64,
    void_half: f64,
    w_bottom: f64,
    second_spoke: Option<(f64, f64)>, // (width, outer_reach_from_center)
) -> FilledPolygon {
    let outer = rect_poly(1.0, 1.0, 19.0, 19.0);
    let hw_b = w_bottom * 0.5;
    let x_lo = cx - void_half;
    let x_hi = cx + void_half;
    let y_lo = cy - void_half;
    let y_hi = cy + void_half;
    let px_lo = cx - pad_half;
    let px_hi = cx + pad_half;
    let py_lo = cy - pad_half;
    let py_hi = cy + pad_half;

    match second_spoke {
        None => {
            // Single C-shaped hole wrapping around -X, +Y, +X, and both sides of the -Y spoke.
            let hole = Polygon::new(vec![
                Point::mm(cx - hw_b, y_lo),
                Point::mm(x_lo, y_lo),
                Point::mm(x_lo, y_hi),
                Point::mm(x_hi, y_hi),
                Point::mm(x_hi, y_lo),
                Point::mm(cx + hw_b, y_lo),
                Point::mm(cx + hw_b, py_lo),
                Point::mm(px_hi, py_lo),
                Point::mm(px_hi, py_hi),
                Point::mm(px_lo, py_hi),
                Point::mm(px_lo, py_lo),
                Point::mm(cx - hw_b, py_lo),
            ]);
            FilledPolygon::new(outer, vec![hole])
        }
        Some((w_top, reach_top)) if reach_top >= void_half => {
            // Two separate holes (left and right of the -Y and +Y spokes).
            let hw_t = w_top * 0.5;
            let left_hole = Polygon::new(vec![
                Point::mm(x_lo, y_lo),
                Point::mm(cx - hw_b, y_lo),
                Point::mm(cx - hw_b, py_lo),
                Point::mm(px_lo, py_lo),
                Point::mm(px_lo, py_hi),
                Point::mm(cx - hw_t, py_hi),
                Point::mm(cx - hw_t, y_hi),
                Point::mm(x_lo, y_hi),
            ]);
            let right_hole = Polygon::new(vec![
                Point::mm(cx + hw_b, y_lo),
                Point::mm(x_hi, y_lo),
                Point::mm(x_hi, y_hi),
                Point::mm(cx + hw_t, y_hi),
                Point::mm(cx + hw_t, py_hi),
                Point::mm(px_hi, py_hi),
                Point::mm(px_hi, py_lo),
                Point::mm(cx + hw_b, py_lo),
            ]);
            FilledPolygon::new(outer, vec![left_hole, right_hole])
        }
        Some((w_top, reach_top)) => {
            // Single C-shaped hole with a non-bridging +Y stub extending from `py_hi` to
            // `cy + reach_top` (< `y_hi`), leaving an open gap before `y_hi`.
            let hw_t = w_top * 0.5;
            let stub_y = cy + reach_top;
            let hole = Polygon::new(vec![
                Point::mm(cx - hw_b, y_lo),
                Point::mm(x_lo, y_lo),
                Point::mm(x_lo, y_hi),
                Point::mm(x_hi, y_hi),
                Point::mm(x_hi, y_lo),
                Point::mm(cx + hw_b, y_lo),
                Point::mm(cx + hw_b, py_lo),
                Point::mm(px_hi, py_lo),
                Point::mm(px_hi, py_hi),
                Point::mm(cx + hw_t, py_hi),
                Point::mm(cx + hw_t, stub_y),
                Point::mm(cx - hw_t, stub_y),
                Point::mm(cx - hw_t, py_hi),
                Point::mm(px_lo, py_hi),
                Point::mm(px_lo, py_lo),
                Point::mm(cx - hw_b, py_lo),
            ]);
            FilledPolygon::new(outer, vec![hole])
        }
    }
}

fn base_thermal_board(min_spokes: Option<u8>) -> (Board, NetId) {
    let mut b = Board::builder("starved_drc_unit", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    b.add_smd_rect_pad(
        "TP1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(gnd),
    );
    let mut board = b.build();
    board.rules.min_resolved_spokes = min_spokes;
    let mut zo = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(1.0, 1.0, 19.0, 19.0),
        Nm::from_mm(0.3),
    );
    zo.min_thickness = Nm::from_mm(0.25);
    zo.thermal_gap = Nm::from_mm(0.5);
    zo.thermal_bridge_width = Nm::from_mm(0.4);
    board.zones.push(zo);
    (board, gnd)
}

#[test]
fn starved_thermal_detects_1_spoke_passes_2_spokes_full_loop_unpoured_and_zero_spoke() {
    let (board, gnd) = base_thermal_board(Some(2));

    // 1. Unpoured pre-pour board: 0 false positives.
    let unpoured = check_drc(&board, &RoutingSolution::default());
    assert!(
        !unpoured
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
        "unpoured board must not emit StarvedThermal"
    );

    // 2. 1-spoke thermal connection -> StarvedThermal Error (resolved=1, required=2).
    let sol_1 = RoutingSolution {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![make_one_or_two_spoke_poly(10.0, 10.0, 0.6, 1.1, 0.4, None)],
        }],
        ..RoutingSolution::default()
    };
    let rep_1 = check_drc(&board, &sol_1);
    let st_1: Vec<_> = rep_1
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
        .collect();
    assert_eq!(st_1.len(), 1);
    assert_eq!(st_1[0].severity, Severity::Error);
    assert_eq!(
        st_1[0].kind,
        ViolationKind::StarvedThermal {
            layer: LayerId::TOP,
            net: gnd,
            pad: "TP1".into(),
            resolved_spokes: 1,
            required_spokes: 2,
        }
    );

    // 3. 2-spoke thermal connection -> passes with 0 StarvedThermal violations.
    let sol_2 = RoutingSolution {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![make_one_or_two_spoke_poly(
                10.0,
                10.0,
                0.6,
                1.1,
                0.4,
                Some((0.4, 1.2)),
            )],
        }],
        ..RoutingSolution::default()
    };
    let rep_2 = check_drc(&board, &sol_2);
    assert!(
        !rep_2
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
        "2-spoke thermal must pass: {:?}",
        rep_2.violations
    );

    // 4. Full-loop solid copper around pad -> treated as non-starved.
    let sol_solid = RoutingSolution {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 19.0, 19.0))],
        }],
        ..RoutingSolution::default()
    };
    let rep_solid = check_drc(&board, &sol_solid);
    assert!(
        !rep_solid
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
        "full-loop solid copper must be treated as non-starved"
    );

    // 5. 0-spoke isolated pad -> matches kicad-cli 10.0.1 (no StarvedThermal; caught by UnconnectedNet on multi-pad net).
    let sol_0 = RoutingSolution {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![FilledPolygon::new(
                rect_poly(1.0, 1.0, 19.0, 19.0),
                vec![rect_poly(8.9, 8.9, 11.1, 11.1)],
            )],
        }],
        ..RoutingSolution::default()
    };
    let rep_0 = check_drc(&board, &sol_0);
    assert!(
        !rep_0
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
        "0-spoke pad must not emit StarvedThermal (matches kicad-cli 10.0.1)"
    );
}

#[test]
fn starved_thermal_rejects_pinched_spoke_and_non_bridging_stub() {
    let (board, gnd) = base_thermal_board(Some(2));

    // 1. 2nd spoke pinched to 0.12 mm (< min_thickness 0.25 mm) -> only 1 resolved spoke.
    let sol_pinched = RoutingSolution {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![make_one_or_two_spoke_poly(
                10.0,
                10.0,
                0.6,
                1.1,
                0.4,
                Some((0.12, 1.2)),
            )],
        }],
        ..RoutingSolution::default()
    };
    let rep_pinched = check_drc(&board, &sol_pinched);
    assert!(
        rep_pinched.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::StarvedThermal {
                resolved_spokes: 1,
                required_spokes: 2,
                ..
            }
        )),
        "pinched 0.12 mm spoke must be rejected: {:?}",
        rep_pinched.violations
    );

    // 2. 2nd spoke is a 0.40 mm wide dead-end stub stopping at 0.95 mm (< 1.1 mm void edge) -> only 1 resolved spoke.
    let sol_stub = RoutingSolution {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![make_one_or_two_spoke_poly(
                10.0,
                10.0,
                0.6,
                1.1,
                0.4,
                Some((0.4, 0.95)),
            )],
        }],
        ..RoutingSolution::default()
    };
    let rep_stub = check_drc(&board, &sol_stub);
    assert!(
        rep_stub.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::StarvedThermal {
                resolved_spokes: 1,
                required_spokes: 2,
                ..
            }
        )),
        "non-bridging stub must not be counted as a resolved spoke: {:?}",
        rep_stub.violations
    );
}

#[test]
fn starved_thermal_respects_overrides_exemptions_priority_and_direct_track() {
    let (mut board, gnd) = base_thermal_board(None);
    let sol_1 = RoutingSolution {
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![make_one_or_two_spoke_poly(10.0, 10.0, 0.6, 1.1, 0.4, None)],
        }],
        ..RoutingSolution::default()
    };

    // 1. min_resolved_spokes == None -> disabled.
    assert!(
        !check_drc(&board, &sol_1)
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
    );

    // 2. Per-zone override enables checking even when board rule is None.
    board.zones[0].min_resolved_spokes = Some(2);
    assert!(
        check_drc(&board, &sol_1)
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
    );

    // 3. Direct same-net track touching pad exempts it (matches kicad-cli 10.0.1).
    let mut sol_with_track = sol_1.clone();
    sol_with_track.tracks.push(Track {
        net: gnd,
        layer: LayerId::TOP,
        start: Point::mm(10.0, 10.0),
        end: Point::mm(10.0, 7.0),
        width: Nm::from_mm(0.25),
    });
    assert!(
        !check_drc(&board, &sol_with_track)
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
    );

    // 4. PadConnection::Solid exemption.
    let mut solid_board = board.clone();
    solid_board.pads[0].zone_connect = Some(PadConnection::Solid);
    assert!(
        !check_drc(&solid_board, &sol_1)
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
    );

    // 5. Higher-priority Solid zone shadows lower-priority Thermal zone.
    let mut prio_board = board.clone();
    let mut hi_zone = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        rect_poly(8.0, 8.0, 12.0, 12.0),
        Nm::from_mm(0.3),
    );
    hi_zone.priority = 1;
    hi_zone.pad_connection = PadConnection::Solid;
    prio_board.zones.push(hi_zone);
    assert!(
        !check_drc(&prio_board, &sol_1)
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
    );
}

#[test]
fn reference_plane_void_detects_slot_coalesces_to_midpoint_and_keeps_report_clean() {
    let mut b = Board::builder("ref_void", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(27.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    let board = b.build();

    // Bottom GND pour with a 6 mm wide slot (x = 12..18, y = 4..16).
    // Signal track runs from x = 3 to x = 27 (length 24 mm -> samples at 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27).
    // Samples at x = 13, 15, 17 are >= 1.0 mm from the slot edges (x=12 and x=18) -> 3 consecutive void samples.
    // Coalesced into 1 ReferencePlaneVoid anchored at midpoint x = 15.0 mm, y = 10.0 mm.
    let sol = RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(3.0, 10.0),
            end: Point::mm(27.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::BOTTOM,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![FilledPolygon::new(
                rect_poly(1.0, 1.0, 29.0, 19.0),
                vec![rect_poly(12.0, 4.0, 18.0, 16.0)],
            )],
        }],
    };

    let rep = check_drc(&board, &sol);
    assert!(
        rep.is_clean(),
        "ReferencePlaneVoid must be Severity::Warning and keep is_clean() == true: {:?}",
        rep.violations
    );
    let voids: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
        .collect();
    assert_eq!(
        voids.len(),
        1,
        "consecutive void samples must coalesce: {voids:?}"
    );
    assert_eq!(voids[0].severity, Severity::Warning);
    assert_eq!(rep.metrics.drc_warnings, 1);
    assert!(
        matches!(
            &voids[0].kind,
            ViolationKind::ReferencePlaneVoid {
                layer,
                reference_layer,
                net,
                ..
            } if *layer == LayerId::TOP && *reference_layer == LayerId::BOTTOM && *net == sig
        ),
        "unexpected void kind: {:?}",
        voids[0].kind
    );
    assert!(
        (voids[0].location.x.0 - Nm::from_mm(15.0).0).abs() <= 1_000
            && (voids[0].location.y.0 - Nm::from_mm(10.0).0).abs() <= 1_000,
        "expected coalesced void midpoint near (15, 10) mm, got {:?}",
        voids[0].location
    );
}

#[test]
fn reference_plane_selection_tie_breaks_power_then_below_and_excludes_teardrops() {
    use pcb_core::{Layer, LayerRole, Via};

    let in1 = LayerId(1);
    let in2 = LayerId(2);
    let bot = LayerId(3);
    // 4-layer stackup:
    //   0: F.Cu (Signal)
    //   1: In1.Cu (Signal)  <- signal track under test
    //   2: In2.Cu (Power)   <- equidistant below, Power role
    //   3: B.Cu (Signal)
    let mut b = Board::builder("ref_tiebreak", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad("P1", Point::mm(3.0, 10.0), Nm::from_mm(1.0), in1, Some(sig));
    b.add_smd_circle_pad(
        "P2",
        Point::mm(27.0, 10.0),
        Nm::from_mm(1.0),
        in1,
        Some(sig),
    );
    let mut board = b.build();
    board.layers = vec![
        Layer::with_role(LayerId::TOP, "F.Cu", LayerRole::Signal),
        Layer::with_role(in1, "In1.Cu", LayerRole::Signal),
        Layer::with_role(in2, "In2.Cu", LayerRole::Power),
        Layer::with_role(bot, "B.Cu", LayerRole::Signal),
    ];

    // Both F.Cu (Signal) and In2.Cu (Power) have GND pours at stackup distance 1 from In1.Cu.
    // Put a big slot in In2.Cu (Power) while F.Cu is solid: In2.Cu MUST be chosen by LayerRole::Power.
    let sol_power_wins = RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: in1,
            start: Point::mm(3.0, 10.0),
            end: Point::mm(27.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![FilledPolygon::new(rect_poly(1.0, 1.0, 29.0, 19.0), vec![])],
            },
            FilledZone {
                net: gnd,
                layer: in2,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.3)),
                polygons: vec![FilledPolygon::new(
                    rect_poly(1.0, 1.0, 29.0, 19.0),
                    vec![rect_poly(12.0, 4.0, 18.0, 16.0)],
                )],
            },
        ],
    };
    let rep = check_drc(&board, &sol_power_wins);
    assert!(
        rep.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::ReferencePlaneVoid {
                layer,
                reference_layer,
                ..
            } if layer == in1 && reference_layer == in2
        )),
        "expected Power layer In2.Cu to win tie-break over Signal F.Cu: {:?}",
        rep.violations
    );

    // Power-before-below precedence: F.Cu (Power, above) MUST beat In2.Cu (Signal, below).
    let mut board_power_above = board.clone();
    board_power_above.layers[0].role = LayerRole::Power;
    board_power_above.layers[2].role = LayerRole::Signal;
    let rep_power_above = check_drc(&board_power_above, &sol_power_wins);
    assert!(
        !rep_power_above
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "expected Power layer F.Cu (above) to beat Signal layer In2.Cu (below): {:?}",
        rep_power_above.violations
    );

    // Now make both F.Cu and In2.Cu Signal role -> below-layer (In2.Cu) must win tie-break!
    let mut board_both_signal = board.clone();
    board_both_signal.layers[2].role = LayerRole::Signal;
    let rep_below = check_drc(&board_both_signal, &sol_power_wins);
    assert!(
        rep_below.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::ReferencePlaneVoid {
                layer,
                reference_layer,
                ..
            } if layer == in1 && reference_layer == in2
        )),
        "expected below-layer In2.Cu to win tie-break when roles are equal: {:?}",
        rep_below.violations
    );

    // Teardrop-only zone on In2.Cu must NOT count as a reference plane -> F.Cu (Pour) wins.
    let mut sol_teardrop = sol_power_wins.clone();
    sol_teardrop.zones[1].kind = FilledZoneKind::Teardrop;
    let rep_td = check_drc(&board, &sol_teardrop);
    assert!(
        !rep_td
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "Teardrop on In2.Cu must be ignored so solid F.Cu Pour is selected: {:?}",
        rep_td.violations
    );

    // Via Anti-Pad exemption: place a via spanning In2.Cu right at the center of a 1.6 mm
    // circular-sized anti-pad void (13.2..14.8 mm) so sample at x=14 mm is > 0.5 mm from pour
    // but within via_radius (0.4 mm) + max(0.2 mm, 0.5 mm zone clearance) = 0.9 mm.
    let sol_antipad = RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: in1,
            start: Point::mm(10.0, 10.0),
            end: Point::mm(18.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![Via::standard(
            gnd,
            Point::mm(14.0, 10.0),
            Nm::from_mm(0.8),
            Nm::from_mm(0.4),
            LayerId::TOP,
            bot,
        )],
        zones: vec![FilledZone {
            net: gnd,
            layer: in2,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.5)),
            polygons: vec![FilledPolygon::new(
                rect_poly(1.0, 1.0, 29.0, 19.0),
                vec![rect_poly(13.2, 9.2, 14.8, 10.8)],
            )],
        }],
    };
    let rep_ap = check_drc(&board, &sol_antipad);
    assert!(
        !rep_ap
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "sample inside via Anti-Pad exemption must not emit ReferencePlaneVoid: {:?}",
        rep_ap.violations
    );

    // Removing the via from that same 1.6 mm void MUST trigger ReferencePlaneVoid.
    let mut sol_no_via = sol_antipad;
    sol_no_via.vias.clear();
    let rep_no_via = check_drc(&board, &sol_no_via);
    assert!(
        rep_no_via
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "1.6 mm void without a via must emit ReferencePlaneVoid: {:?}",
        rep_no_via.violations
    );
}

#[test]
fn reference_plane_split_crossing_detects_single_and_connected_segments_and_ignores_short_islands()
{
    let mut b = Board::builder("ref_split", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(27.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "V1",
        Point::mm(27.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(vcc),
    );
    let board = b.build();

    // Split Plane on B.Cu: GND on x=1..14.8, VCC on x=15.2..29 (0.4 mm split at x=15.0).
    let split_zones = vec![
        FilledZone {
            net: gnd,
            layer: LayerId::BOTTOM,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::new(rect_poly(1.0, 1.0, 14.8, 19.0), vec![])],
        },
        FilledZone {
            net: vcc,
            layer: LayerId::BOTTOM,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::new(rect_poly(15.2, 1.0, 29.0, 19.0), vec![])],
        },
    ];

    // 1. Single straight track crossing the 0.4 mm split at x=15.0.
    let sol_single = RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(3.0, 10.0),
            end: Point::mm(27.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: split_zones.clone(),
    };
    let rep_single = check_drc(&board, &sol_single);
    assert!(
        rep_single.is_clean(),
        "ReferencePlaneSplitCrossing must be Severity::Warning: {:?}",
        rep_single.violations
    );
    assert!(
        !rep_single
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "0.4 mm split must not trigger ReferencePlaneVoid (within 0.5 mm search radius): {:?}",
        rep_single.violations
    );
    let splits: Vec<_> = rep_single
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
        .collect();
    assert_eq!(splits.len(), 1, "expected 1 split crossing: {splits:?}");
    assert_eq!(splits[0].severity, Severity::Warning);
    assert_eq!(rep_single.metrics.drc_warnings, 1);
    assert!(
        matches!(
            &splits[0].kind,
            ViolationKind::ReferencePlaneSplitCrossing {
                layer,
                reference_layer,
                net,
                ref_net_a,
                ref_net_b,
                ..
            } if *layer == LayerId::TOP
                && *reference_layer == LayerId::BOTTOM
                && *net == sig
                && ((*ref_net_a == gnd && *ref_net_b == vcc)
                    || (*ref_net_a == vcc && *ref_net_b == gnd))
        ),
        "unexpected split crossing kind: {:?}",
        splits[0].kind
    );
    assert!(
        (splits[0].location.x.0 - Nm::from_mm(15.0).0).abs() <= 1_000_000
            && (splits[0].location.y.0 - Nm::from_mm(10.0).0).abs() <= 1_000,
        "expected split crossing near (15, 10) mm, got {:?}",
        splits[0].location
    );

    // 2. Multi-segment connected chain: each segment < 2.0 mm, meeting right in the split gap
    //    at (15.0, 10.0). Combined GND run = 3.0 mm (>= 2.0 mm), VCC run = 3.0 mm (>= 2.0 mm).
    let sol_multi = RoutingSolution {
        tracks: vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(11.5, 10.0),
                end: Point::mm(13.0, 10.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(13.0, 10.0),
                end: Point::mm(14.5, 10.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(14.5, 10.0),
                end: Point::mm(15.0, 10.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(15.0, 10.0),
                end: Point::mm(15.5, 10.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(15.5, 10.0),
                end: Point::mm(17.0, 10.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(17.0, 10.0),
                end: Point::mm(18.5, 10.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![],
        zones: split_zones,
    };
    let rep_multi = check_drc(&board, &sol_multi);
    let multi_splits: Vec<_> = rep_multi
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
        .collect();
    assert_eq!(
        multi_splits.len(),
        1,
        "connected multi-segment chain across split must emit exactly 1 crossing: {multi_splits:?}"
    );
    assert!(
        (multi_splits[0].location.x.0 - Nm::from_mm(15.0).0).abs() <= 1_000
            && (multi_splits[0].location.y.0 - Nm::from_mm(10.0).0).abs() <= 1_000,
        "expected multi-segment crossing at junction (15, 10) mm, got {:?}",
        multi_splits[0].location
    );

    // 3. Short (< 2.0 mm) VCC island inside GND plane must NOT trigger a split crossing.
    let sol_short_island = RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(3.0, 10.0),
            end: Point::mm(27.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(
                    rect_poly(1.0, 1.0, 29.0, 19.0),
                    vec![rect_poly(14.3, 8.0, 15.7, 12.0)],
                )],
            },
            FilledZone {
                net: vcc,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(rect_poly(14.5, 8.2, 15.5, 11.8), vec![])],
            },
        ],
    };
    let rep_island = check_drc(&board, &sol_short_island);
    assert!(
        !rep_island
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. })),
        "1.0 mm island (< 2.0 mm) must not emit ReferencePlaneSplitCrossing: {:?}",
        rep_island.violations
    );

    // 4. Short 0.3 mm bridging segment wholly inside the 0.4 mm split gap between >= 2.0 mm
    //    GND and VCC runs MUST still emit 1 ReferencePlaneSplitCrossing, and a 3.9 mm track
    //    crossing a 2.5 mm void MUST sample at <= 2.0 mm spacing (ceil) and catch the void.
    let sol_bridged_gap = RoutingSolution {
        tracks: vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(14.85, 10.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(14.85, 10.0),
                end: Point::mm(15.15, 10.0),
                width: Nm::from_mm(0.25),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(15.15, 10.0),
                end: Point::mm(20.0, 10.0),
                width: Nm::from_mm(0.25),
            },
        ],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(rect_poly(1.0, 1.0, 14.8, 19.0), vec![])],
            },
            FilledZone {
                net: vcc,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::new(rect_poly(15.2, 1.0, 29.0, 19.0), vec![])],
            },
        ],
    };
    let rep_bridge = check_drc(&board, &sol_bridged_gap);
    let bridge_splits: Vec<_> = rep_bridge
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
        .collect();
    assert_eq!(
        bridge_splits.len(),
        1,
        "bridging segment wholly inside split gap must emit 1 crossing: {bridge_splits:?}"
    );

    let sol_3_9mm_void = RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.0),
            end: Point::mm(13.9, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::BOTTOM,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::new(
                rect_poly(1.0, 1.0, 29.0, 19.0),
                vec![rect_poly(10.7, 4.0, 13.2, 16.0)],
            )],
        }],
    };
    let rep_3_9 = check_drc(&board, &sol_3_9mm_void);
    assert!(
        rep_3_9
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "3.9 mm track over 2.5 mm void must sample at <= 2.0 mm spacing and emit ReferencePlaneVoid: {:?}",
        rep_3_9.violations
    );
}

/// Build a 7-vertex CCW polygon with a rectangular base on the left and a symmetric
/// convex wedge pointing right to `(tip_x, tip_y)` with apex angle `angle_deg` and
/// arm length `arm_mm` (chord = `2 * arm_mm * sin(angle_deg / 2)`).
fn seven_vertex_wedge(tip_x: f64, tip_y: f64, angle_deg: f64, arm_mm: f64) -> pcb_core::Polygon {
    let half_rad = (angle_deg * 0.5).to_radians();
    let dx = arm_mm * half_rad.cos();
    let dy = arm_mm * half_rad.sin();
    let base_x = tip_x - dx;
    let back_x = base_x - 3.0;
    let back_dy = (dy + 1.0).max(1.5);
    pcb_core::Polygon::new(vec![
        Point::mm(back_x, tip_y - back_dy),
        Point::mm(base_x, tip_y - back_dy),
        Point::mm(base_x, tip_y - dy),
        Point::mm(tip_x, tip_y),
        Point::mm(base_x, tip_y + dy),
        Point::mm(base_x, tip_y + back_dy),
        Point::mm(back_x, tip_y + back_dy),
    ])
}

#[test]
fn copper_sliver_enforces_angle_chord_ptcount_concave_keyhole_and_union_semantics() {
    use crate::check_drc;
    use pcb_core::{
        Board, CopperGraphic, FilledPolygon, FilledZone, Polygon, RoutingSolution, Track,
    };

    // 1. 7-vertex convex wedges: 15° and 19° fire; 21° does NOT fire.
    let mut b = Board::builder("sliver_angles", Rect::from_mm(0.0, 0.0, 40.0, 30.0)).layers(2);
    let gnd = b.add_net("GND");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(6.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(6.0, 15.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P3",
        Point::mm(6.0, 24.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    let board = b.build();

    let wedge_15 = seven_vertex_wedge(12.0, 6.0, 15.0, 4.0);
    let wedge_19 = seven_vertex_wedge(12.0, 15.0, 19.0, 4.0);
    let wedge_21 = seven_vertex_wedge(12.0, 24.0, 21.0, 4.0);

    let sol = RoutingSolution {
        tracks: vec![Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(6.0, 6.0),
            end: Point::mm(6.0, 24.0),
            width: Nm::from_mm(0.3),
        }],
        vias: vec![],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![
                FilledPolygon::solid(wedge_15),
                FilledPolygon::solid(wedge_19),
                FilledPolygon::solid(wedge_21),
            ],
        }],
    };

    let rep = check_drc(&board, &sol);
    assert!(
        rep.is_clean(),
        "CopperSliver must be Severity::Warning and keep is_clean() == true: {:?}",
        rep.violations
    );
    let slivers: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
        .collect();
    assert_eq!(
        slivers.len(),
        2,
        "expected exactly 2 CopperSliver warnings (15° and 19°; 21° must not fire): {:?}",
        rep.violations
    );
    assert!(slivers.iter().all(|v| v.severity == Severity::Warning));
    assert!(slivers.iter().any(|v| v.location == Point::mm(12.0, 6.0)));
    assert!(slivers.iter().any(|v| v.location == Point::mm(12.0, 15.0)));

    // 2. Exclusions: ptCount <= 5 (triangle), chord <= 0.08 mm, acute 15° track V-junction,
    //    and keyhole-seam polygon must NOT fire CopperSliver.
    let mut b2 = Board::builder("sliver_exclusions", Rect::from_mm(0.0, 0.0, 40.0, 30.0)).layers(2);
    let n_sig = b2.add_net("SIG");
    b2.add_smd_circle_pad(
        "S1",
        Point::mm(20.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_sig),
    );
    b2.add_smd_circle_pad(
        "S2",
        Point::mm(30.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_sig),
    );
    b2.add_smd_circle_pad(
        "S3",
        Point::mm(29.66, 12.59),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_sig),
    );
    // 7-vertex 15° CopperGraphic polygon -> MUST fire (full-copper union includes CopperGraphics).
    b2.add_copper_graphic(CopperGraphic::polygon(
        LayerId::BOTTOM,
        seven_vertex_wedge(30.0, 22.0, 15.0, 4.0),
    ));
    let board2 = b2.build();

    // 3-vertex triangle with 15° apex (ptCount == 3 <= 5) -> excluded.
    let tri_15 = Polygon::new(vec![
        Point::mm(4.0, 5.0),
        Point::mm(10.0, 5.5),
        Point::mm(4.0, 6.5),
    ]);
    // 7-vertex 15° wedge with tiny arm 0.2 mm -> chord ≈ 0.052 mm <= 0.08 mm -> excluded.
    let tiny_chord = seven_vertex_wedge(12.0, 15.0, 15.0, 0.2);
    // Keyhole seam connecting outer square to inner square hole -> excluded.
    let keyhole = Polygon::new(vec![
        Point::mm(3.0, 20.0),
        Point::mm(11.0, 20.0),
        Point::mm(11.0, 28.0),
        Point::mm(3.0, 28.0),
        Point::mm(3.0, 24.0),
        Point::mm(5.0, 24.0),
        Point::mm(5.0, 26.0),
        Point::mm(9.0, 26.0),
        Point::mm(9.0, 22.0),
        Point::mm(5.0, 22.0),
        Point::mm(5.0, 24.0),
        Point::mm(3.0, 24.0),
    ]);

    let sol2 = RoutingSolution {
        tracks: vec![
            // Acute 15° track-to-track V-junction at S1 -> concave inside, round cap outside -> 0 slivers.
            Track {
                net: n_sig,
                layer: LayerId::TOP,
                start: Point::mm(20.0, 10.0),
                end: Point::mm(30.0, 10.0),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: n_sig,
                layer: LayerId::TOP,
                start: Point::mm(20.0, 10.0),
                end: Point::mm(29.66, 12.59),
                width: Nm::from_mm(0.3),
            },
        ],
        vias: vec![],
        zones: vec![FilledZone {
            net: n_sig,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![
                FilledPolygon::solid(tri_15),
                FilledPolygon::solid(tiny_chord),
                FilledPolygon::solid(keyhole),
            ],
        }],
    };

    let rep2 = check_drc(&board2, &sol2);
    let slivers2: Vec<_> = rep2
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
        .collect();
    assert_eq!(
        slivers2.len(),
        1,
        "expected only the B.Cu CopperGraphic 15° wedge sliver (triangle, tiny chord, track V-junction, keyhole must not fire): {:?}",
        slivers2
    );
    assert!(matches!(
        slivers2[0].kind,
        ViolationKind::CopperSliver { layer, .. } if layer == LayerId::BOTTOM
    ));

    // 3. Full-copper union absorption: covering the 15° wedge tip with a same-layer pad
    //    eliminates the acute tip from the unioned contour -> 0 slivers.
    let mut b3 = Board::builder("sliver_absorbed", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
    let n3 = b3.add_net("GND");
    b3.add_smd_circle_pad(
        "P_TIP",
        Point::mm(12.0, 10.0),
        Nm::from_mm(2.0),
        LayerId::TOP,
        Some(n3),
    );
    let board3 = b3.build();
    let sol3 = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: n3,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::solid(seven_vertex_wedge(
                12.0, 10.0, 15.0, 4.0,
            ))],
        }],
    };
    let rep3 = check_drc(&board3, &sol3);
    assert!(
        !rep3
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::CopperSliver { .. })),
        "wedge tip swallowed by overlapping pad must not fire CopperSliver: {:?}",
        rep3.violations
    );

    // 4. Vertex-skipping filter (L_inf >= 0.0008 mm): a 0.0004 mm micro-chamfer at a 15°
    //    tip must still fire CopperSliver.
    let mut b4 = Board::builder("sliver_micro_skip", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
    let n4 = b4.add_net("GND");
    b4.add_smd_circle_pad(
        "P4",
        Point::mm(5.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n4),
    );
    let board4 = b4.build();
    let half_rad = 7.5_f64.to_radians();
    let dx = 4.0 * half_rad.cos();
    let dy = 4.0 * half_rad.sin();
    let base_x = 12.0 - dx;
    let micro_chamfer_wedge = Polygon::new(vec![
        Point::mm(base_x - 3.0, 8.0),
        Point::mm(base_x, 8.0),
        Point::mm(base_x, 10.0 - dy),
        Point::mm(12.0, 9.9998), // 0.0004 mm vertical chamfer (< 0.0008 mm L_inf skip)
        Point::mm(12.0, 10.0002),
        Point::mm(base_x, 10.0 + dy),
        Point::mm(base_x, 12.0),
        Point::mm(base_x - 3.0, 12.0),
    ]);
    let sol4 = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: n4,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::solid(micro_chamfer_wedge)],
        }],
    };
    let rep4 = check_drc(&board4, &sol4);
    assert!(
        rep4.violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::CopperSliver { .. })),
        "micro-chamfered 15° tip (< 0.0008 mm L_inf) must still fire CopperSliver: {:?}",
        rep4.violations
    );

    // 5. Interior hole copper peninsula: a 15° convex copper wedge protruding into an
    //    interior void of a rectangular poured plane must also be detected.
    let mut b5 =
        Board::builder("sliver_interior_hole", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
    let n5 = b5.add_net("GND");
    b5.add_smd_circle_pad(
        "P5",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n5),
    );
    let board5 = b5.build();
    let hole_with_peninsula = Polygon::new(vec![
        Point::mm(10.0, 6.0),
        Point::mm(20.0, 6.0),
        Point::mm(20.0, 14.0),
        Point::mm(10.0, 14.0),
        Point::mm(10.0, 10.0 + dy),
        Point::mm(10.0 + dx, 10.0), // 15° copper peninsula protruding into the hole
        Point::mm(10.0, 10.0 - dy),
    ]);
    let sol5 = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: n5,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::new(
                rect_poly(2.0, 2.0, 28.0, 18.0),
                vec![hole_with_peninsula],
            )],
        }],
    };
    let rep5 = check_drc(&board5, &sol5);
    assert!(
        rep5.violations.iter().any(|v| {
            matches!(v.kind, ViolationKind::CopperSliver { .. })
                && v.location == Point::mm(10.0 + dx, 10.0)
        }),
        "15° convex copper peninsula protruding into interior zone hole must fire CopperSliver: {:?}",
        rep5.violations
    );
}

#[test]
fn zone_helpers_and_sliver_geometry_builders_exact() {
    use std::f64::consts::FRAC_PI_6;

    // Helper arithmetic boundaries.
    let r = Rect::new(Point::nm(0, 0), Point::nm(10, 10));
    assert_eq!(
        expand_zone_clearance_bbox(r, 100),
        Rect::new(Point::nm(-102, -102), Point::nm(112, 112))
    );
    assert!((zone_query_threshold(200.0, 150.0) - 350.0).abs() < 1e-6);
    assert_eq!(
        offset_along_normal(Point::nm(1_000, 2_000), (0.6, 0.8), 1_000.0),
        Point::nm(1_600, 2_800)
    );
    assert_eq!(
        offset_along_normal(Point::nm(1_000, 2_000), (0.6, 0.8), -500.0),
        Point::nm(700, 1_600)
    );

    // Safe coordinate bounds & sliver contour adapters.
    use pcb_core::polygonize::{
        MAX_SAFE_COORD_NM, MIN_SAFE_COORD_NM, SLIVER_ARC_SEGMENTS, contour_in_safe_range,
        polygonize_oval, polygonize_round_rect,
    };
    assert_eq!(MIN_SAFE_COORD_NM, -(1_i64 << 62));
    assert_eq!(MAX_SAFE_COORD_NM, (1_i64 << 62) - 1);
    assert!(contour_in_safe_range(&[
        Point::nm(MIN_SAFE_COORD_NM, MAX_SAFE_COORD_NM),
        Point::nm(MAX_SAFE_COORD_NM, MIN_SAFE_COORD_NM),
    ]));
    assert!(!contour_in_safe_range(&[Point::nm(
        MIN_SAFE_COORD_NM - 1,
        0
    )]));
    assert!(!contour_in_safe_range(&[Point::nm(
        0,
        MAX_SAFE_COORD_NM + 1
    )]));

    // sliver_circle.
    assert_eq!(sliver_circle(Point::ORIGIN, f64::NAN), None);
    assert_eq!(sliver_circle(Point::ORIGIN, 0.0), None);
    assert_eq!(sliver_circle(Point::ORIGIN, -10.0), None);
    let circ = sliver_circle(Point::nm(1000, 2000), 500.0).expect("circle");
    assert_eq!(circ.len(), SLIVER_ARC_SEGMENTS);
    assert_eq!(circ[0], IntPoint::new(1500, 2000));
    assert_eq!(circ[4], IntPoint::new(1000, 2500));
    assert_eq!(circ[8], IntPoint::new(500, 2000));

    // sliver_capsule: invalid radius (including negative finite!), degenerate point -> circle, and diagonal capsule.
    assert_eq!(
        sliver_capsule(Point::ORIGIN, Point::nm(1000, 0), f64::INFINITY),
        None
    );
    assert_eq!(sliver_capsule(Point::ORIGIN, Point::nm(1000, 0), 0.0), None);
    assert_eq!(
        sliver_capsule(Point::ORIGIN, Point::nm(1000, 0), -500.0),
        None
    );

    // is_sliver_tip, is_spoke_too_narrow, thermal_ring_sample_count, antipad_query_expand, REF_PLANE_MIN_SPLIT_RUN_NM.
    assert_eq!(REF_PLANE_MIN_SPLIT_RUN_NM, 1_999_999.0);
    assert!(!is_sliver_tip(1.5, 100.0, 1.5, 50.0, 0.125));
    assert!(!is_sliver_tip(1.875, 100.0, 1.5, 50.0, 0.125));
    assert!(!is_sliver_tip(2.0, 100.0, 1.5, 50.0, 0.125));
    assert!(!is_sliver_tip(1.75, 50.0, 1.5, 50.0, 0.125));
    assert!(is_sliver_tip(1.75, 51.0, 1.5, 50.0, 0.125));
    assert!(!is_spoke_too_narrow(198_000.0, 200_000.0));
    assert!(is_spoke_too_narrow(197_999.0, 200_000.0));
    assert_eq!(thermal_ring_sample_count(4_000_000.0, 80_000.0), 400);
    assert_eq!(antipad_query_expand(200_000), Nm(200_001));
    assert_eq!(
        sliver_capsule(Point::nm(1000, 2000), Point::nm(1000, 2000), 500.0),
        Some(circ.clone())
    );
    // Diagonal capsule from (0,0) to (3000, 4000) (len=5000, u=(0.6,0.8), n=(-0.8,0.6)), r=1000.
    let cap = sliver_capsule(Point::nm(0, 0), Point::nm(3000, 4000), 1000.0).expect("capsule");
    assert_eq!(cap.len(), SLIVER_ARC_SEGMENTS + 2);
    // k=0 at b (alpha=-pi/2): offset = r * (-n) = (800, -600) -> (3800, 3400)
    assert_eq!(cap[0], IntPoint::new(3800, 3400));
    // k=4 at b (alpha=0): offset = r * u = (600, 800) -> (3600, 4800)
    assert_eq!(cap[4], IntPoint::new(3600, 4800));
    // k=8 at b (alpha=+pi/2): offset = r * n = (-800, 600) -> (2200, 4600)
    assert_eq!(cap[8], IntPoint::new(2200, 4600));
    // k=4 at a (alpha=pi): offset = r * (-u) = (-600, -800) -> (-600, -800)
    assert_eq!(cap[13], IntPoint::new(-600, -800));

    // polygonize_round_rect (DRC_SLIVER): invalid dims, sharp rotated rect, rounded rotated rect.
    assert_eq!(
        polygonize_round_rect(Point::ORIGIN, 0.0, 0, 100, 0, 0, PolygonizeMode::DRC_SLIVER),
        None
    );
    assert_eq!(
        polygonize_round_rect(Point::ORIGIN, 0.0, 100, 0, 0, 0, PolygonizeMode::DRC_SLIVER),
        None
    );
    let rect_rot = points_to_int_contour(
        polygonize_round_rect(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            2000,
            1000,
            0,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .expect("sharp rotated rect"),
    );
    assert_eq!(rect_rot.len(), 4);
    let (sin30, cos30) = FRAC_PI_6.sin_cos();
    let expect_pt = |lx: f64, ly: f64| {
        IntPoint::new(
            1000 + (lx * cos30 - ly * sin30).round() as i64,
            2000 + (lx * sin30 + ly * cos30).round() as i64,
        )
    };
    assert_eq!(rect_rot[0], expect_pt(1000.0, -500.0));
    assert_eq!(rect_rot[1], expect_pt(1000.0, 500.0));
    assert_eq!(rect_rot[2], expect_pt(-1000.0, 500.0));
    assert_eq!(rect_rot[3], expect_pt(-1000.0, -500.0));

    let rr_rot = points_to_int_contour(
        polygonize_round_rect(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            2000,
            1000,
            200,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .expect("rounded rotated rect"),
    );
    assert_eq!(rr_rot.len(), SLIVER_ARC_SEGMENTS + 4);
    // First corner (core_hx=800, core_hy=300, base=0): k=0 -> (1000, 300), k=4 -> (800, 500)
    assert_eq!(rr_rot[0], expect_pt(1000.0, 300.0));
    assert_eq!(rr_rot[4], expect_pt(800.0, 500.0));
    // Second corner (-800, 300, base=pi/2): k=0 -> (-800, 500), k=4 -> (-1000, 300)
    assert_eq!(rr_rot[5], expect_pt(-800.0, 500.0));
    assert_eq!(rr_rot[9], expect_pt(-1000.0, 300.0));
    // Third corner (-800, -300, base=pi): k=0 -> (-1000, -300), k=4 -> (-800, -500)
    assert_eq!(rr_rot[10], expect_pt(-1000.0, -300.0));
    assert_eq!(rr_rot[14], expect_pt(-800.0, -500.0));
    // Fourth corner (800, -300, base=1.5*pi): k=0 -> (800, -500), k=4 -> (1000, -300)
    assert_eq!(rr_rot[15], expect_pt(800.0, -500.0));
    assert_eq!(rr_rot[19], expect_pt(1000.0, -300.0));

    // polygonize_oval (DRC_SLIVER): invalid dims, circle equal case, wide rotated oval, tall rotated oval.
    assert_eq!(
        polygonize_oval(Point::ORIGIN, 0.0, 0, 100, 0, PolygonizeMode::DRC_SLIVER),
        None
    );
    assert_eq!(
        polygonize_oval(Point::ORIGIN, 0.0, 100, 0, 0, PolygonizeMode::DRC_SLIVER),
        None
    );
    assert_eq!(
        polygonize_oval(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            1000,
            1000,
            0,
            PolygonizeMode::DRC_SLIVER
        )
        .map(points_to_int_contour),
        Some(circ)
    );
    let wide_oval = points_to_int_contour(
        polygonize_oval(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            3000,
            1000,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .expect("wide oval"),
    );
    assert_eq!(wide_oval.len(), SLIVER_ARC_SEGMENTS + 2);
    // Rightmost local tip is at (+1500, 0) rotated by 30 deg:
    assert_eq!(wide_oval[4], expect_pt(1500.0, 0.0));
    assert_eq!(wide_oval[13], expect_pt(-1500.0, 0.0));

    let tall_oval = points_to_int_contour(
        polygonize_oval(
            Point::nm(1000, 2000),
            FRAC_PI_6,
            1000,
            3000,
            0,
            PolygonizeMode::DRC_SLIVER,
        )
        .expect("tall oval"),
    );
    assert_eq!(tall_oval.len(), SLIVER_ARC_SEGMENTS + 2);
    // Topmost local tip is at (0, +1500) rotated by 30 deg:
    assert_eq!(tall_oval[4], expect_pt(0.0, 1500.0));
    assert_eq!(tall_oval[13], expect_pt(0.0, -1500.0));

    // polygon_to_sliver_contour: CCW/CW flipping, degenerate, out-of-range.
    let ccw_tri = pcb_core::Polygon::new(vec![
        Point::nm(0, 0),
        Point::nm(1000, 0),
        Point::nm(0, 1000),
    ]);
    let cw_tri = pcb_core::Polygon::new(vec![
        Point::nm(0, 0),
        Point::nm(0, 1000),
        Point::nm(1000, 0),
    ]);
    assert_eq!(
        polygon_to_sliver_contour(&ccw_tri, true),
        Some(vec![
            IntPoint::new(0, 0),
            IntPoint::new(1000, 0),
            IntPoint::new(0, 1000),
        ])
    );
    assert_eq!(
        polygon_to_sliver_contour(&ccw_tri, false),
        Some(vec![
            IntPoint::new(0, 1000),
            IntPoint::new(1000, 0),
            IntPoint::new(0, 0),
        ])
    );
    assert_eq!(
        polygon_to_sliver_contour(&cw_tri, true),
        Some(vec![
            IntPoint::new(1000, 0),
            IntPoint::new(0, 1000),
            IntPoint::new(0, 0),
        ])
    );
    let oob_tri = pcb_core::Polygon::new(vec![
        Point::nm(0, 0),
        Point::nm(MAX_SAFE_COORD_NM + 1, 0),
        Point::nm(0, 1000),
    ]);
    assert_eq!(polygon_to_sliver_contour(&oob_tri, true), None);
}

#[test]
fn pad_offset_ring_from_pad_perimeter_and_point_and_normal_exact() {
    use std::f64::consts::FRAC_PI_6;

    let make_pad = |shape: PadShape, drill: Option<DrillShape>, rot_mdeg: i32| -> Pad {
        let mut b = Board::builder("ring", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let n = b.add_net("N");
        b.add_pad(
            "P",
            Point::nm(1_000_000, 2_000_000),
            shape,
            rot_mdeg,
            pcb_core::LayerSet::All,
            Some(n),
            drill,
        );
        b.build().pads.into_iter().next().unwrap()
    };

    // Circle: no drill, drill_hx > r, drill_hy > r, drill_hx == r.
    let r_c0 = PadOffsetRing::from_pad(&make_pad(
        PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        None,
        0,
    ));
    assert_eq!(
        (r_c0.inner_hx, r_c0.inner_hy, r_c0.base_r),
        (0.0, 0.0, 500_000.0)
    );

    let r_c_eq = PadOffsetRing::from_pad(&make_pad(
        PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        Some(DrillShape::Circle(Nm(1_000_000))),
        0,
    ));
    assert_eq!(
        (r_c_eq.inner_hx, r_c_eq.inner_hy, r_c_eq.base_r),
        (0.0, 0.0, 500_000.0)
    );

    let r_c_wide_drill = PadOffsetRing::from_pad(&make_pad(
        PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        Some(DrillShape::Oval {
            width: Nm(1_600_000),
            height: Nm(800_000),
        }),
        0,
    ));
    assert_eq!(
        (
            r_c_wide_drill.inner_hx,
            r_c_wide_drill.inner_hy,
            r_c_wide_drill.base_r
        ),
        (300_000.0, 0.0, 500_000.0)
    );

    let r_c_tall_drill = PadOffsetRing::from_pad(&make_pad(
        PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        Some(DrillShape::Oval {
            width: Nm(800_000),
            height: Nm(1_600_000),
        }),
        0,
    ));
    assert_eq!(
        (
            r_c_tall_drill.inner_hx,
            r_c_tall_drill.inner_hy,
            r_c_tall_drill.base_r
        ),
        (0.0, 300_000.0, 500_000.0)
    );

    // Rect: no drill, partial drill (only x exceeds), full enclosing drill.
    let r_rect_partial = PadOffsetRing::from_pad(&make_pad(
        PadShape::Rect {
            width: Nm(1_000_000),
            height: Nm(800_000),
        },
        Some(DrillShape::Oval {
            width: Nm(1_400_000),
            height: Nm(800_000),
        }),
        0,
    ));
    assert_eq!(
        (
            r_rect_partial.inner_hx,
            r_rect_partial.inner_hy,
            r_rect_partial.base_r
        ),
        (700_000.0, 400_000.0, 0.0)
    );

    let r_rect_encl = PadOffsetRing::from_pad(&make_pad(
        PadShape::Rect {
            width: Nm(600_000),
            height: Nm(400_000),
        },
        Some(DrillShape::Oval {
            width: Nm(1_400_000),
            height: Nm(1_000_000),
        }),
        0,
    ));
    assert_eq!(
        (
            r_rect_encl.inner_hx,
            r_rect_encl.inner_hy,
            r_rect_encl.base_r
        ),
        (200_000.0, 0.0, 500_000.0)
    );
    // Rect with drill_hx == hx and drill_hy > hy must stay rect (base_r == 0.0), not oval.
    let r_rect_eq_x = PadOffsetRing::from_pad(&make_pad(
        PadShape::Rect {
            width: Nm(1_000_000),
            height: Nm(600_000),
        },
        Some(DrillShape::Oval {
            width: Nm(1_000_000),
            height: Nm(800_000),
        }),
        0,
    ));
    assert_eq!(
        (
            r_rect_eq_x.inner_hx,
            r_rect_eq_x.inner_hy,
            r_rect_eq_x.base_r
        ),
        (500_000.0, 400_000.0, 0.0)
    );

    // Oval: wide and tall.
    let r_oval = PadOffsetRing::from_pad(&make_pad(
        PadShape::Oval {
            width: Nm(1_600_000),
            height: Nm(600_000),
        },
        None,
        0,
    ));
    assert_eq!(
        (r_oval.inner_hx, r_oval.inner_hy, r_oval.base_r),
        (500_000.0, 0.0, 300_000.0)
    );

    // RoundRect: normal, exact boundary drill (drill_hx == hx && drill_hy == hy), and larger drill.
    let r_rr = PadOffsetRing::from_pad(&make_pad(
        PadShape::RoundRect {
            width: Nm(1_600_000),
            height: Nm(1_000_000),
            corner_radius: Nm(200_000),
        },
        None,
        0,
    ));
    assert_eq!(
        (r_rr.inner_hx, r_rr.inner_hy, r_rr.base_r),
        (600_000.0, 300_000.0, 200_000.0)
    );

    let r_rr_eq = PadOffsetRing::from_pad(&make_pad(
        PadShape::RoundRect {
            width: Nm(1_200_000),
            height: Nm(800_000),
            corner_radius: Nm(100_000),
        },
        Some(DrillShape::Oval {
            width: Nm(1_200_000),
            height: Nm(800_000),
        }),
        0,
    ));
    assert_eq!(
        (r_rr_eq.inner_hx, r_rr_eq.inner_hy, r_rr_eq.base_r),
        (200_000.0, 0.0, 400_000.0)
    );

    let r_rr_partial = PadOffsetRing::from_pad(&make_pad(
        PadShape::RoundRect {
            width: Nm(1_200_000),
            height: Nm(800_000),
            corner_radius: Nm(100_000),
        },
        Some(DrillShape::Oval {
            width: Nm(1_400_000),
            height: Nm(600_000),
        }),
        0,
    ));
    assert_eq!(
        (
            r_rr_partial.inner_hx,
            r_rr_partial.inner_hy,
            r_rr_partial.base_r
        ),
        (600_000.0, 300_000.0, 100_000.0)
    );

    // Polygons: off-center rotated polygon with and without drill.
    let off_poly = pcb_core::Polygon::from_rect(Rect::new(
        Point::nm(100_000, 0),
        Point::nm(500_000, 200_000),
    ));
    let r_poly_no_drill = PadOffsetRing::from_pad(&make_pad(
        PadShape::Polygons(vec![off_poly.clone()]),
        None,
        90_000,
    ));
    assert_eq!(
        (
            r_poly_no_drill.inner_hx,
            r_poly_no_drill.inner_hy,
            r_poly_no_drill.base_r
        ),
        (200_000.0, 100_000.0, 0.0)
    );
    // Local center (300_000, 100_000) rotated +90 deg -> (-100_000, +300_000) from (1e6, 2e6).
    assert!((r_poly_no_drill.cx - 900_000.0).abs() < 2.0);
    assert!((r_poly_no_drill.cy - 2_300_000.0).abs() < 2.0);

    let r_poly_drill = PadOffsetRing::from_pad(&make_pad(
        PadShape::Polygons(vec![off_poly]),
        Some(DrillShape::Circle(Nm(800_000))),
        0,
    ));
    // Expanded bbox: x in [-400_000, 500_000] (hx=450_000), y in [-400_000, 400_000] (hy=400_000).
    assert_eq!(
        (
            r_poly_drill.inner_hx,
            r_poly_drill.inner_hy,
            r_poly_drill.base_r
        ),
        (450_000.0, 400_000.0, 0.0)
    );

    // Perimeter + point_and_normal across ALL 8 segments of a 30-degree rotated ring.
    let ring = PadOffsetRing::from_pad(&make_pad(
        PadShape::RoundRect {
            width: Nm(1_000_000),
            height: Nm(600_000),
            corner_radius: Nm(100_000),
        },
        None,
        30_000,
    ));
    // inner_hx = 400_000, inner_hy = 200_000, base_r = 100_000.
    let offset = 50_000.0;
    let r = 150_000.0;
    let expected_perim = 4.0 * 400_000.0 + 4.0 * 200_000.0 + TAU * r;
    assert!((ring.perimeter(offset) - expected_perim).abs() < 1e-3);

    let top_len = 800_000.0;
    let side_len = 400_000.0;
    let arc_len = FRAC_PI_2 * r;
    let total = 2.0 * top_len + 2.0 * side_len + 4.0 * arc_len;
    let (sin30, cos30) = FRAC_PI_6.sin_cos();

    let check_seg = |s: f64, exp_lx: f64, exp_ly: f64, exp_lnx: f64, exp_lny: f64| {
        let (pt, (wnx, wny)) = ring.point_and_normal(s / total, offset);
        let exp_wx = 1_000_000.0 + exp_lx * cos30 - exp_ly * sin30;
        let exp_wy = 2_000_000.0 + exp_lx * sin30 + exp_ly * cos30;
        let exp_wnx = exp_lnx * cos30 - exp_lny * sin30;
        let exp_wny = exp_lnx * sin30 + exp_lny * cos30;
        assert!(
            (pt.x.0 as f64 - exp_wx).abs() <= 2.0 && (pt.y.0 as f64 - exp_wy).abs() <= 2.0,
            "s={s}: got {:?}, expected ({exp_wx}, {exp_wy})",
            pt
        );
        assert!(
            (wnx - exp_wnx).abs() < 1e-5 && (wny - exp_wny).abs() < 1e-5,
            "s={s}: normal got ({wnx}, {wny}), expected ({exp_wnx}, {exp_wny})"
        );
    };

    let b1 = top_len;
    let b2 = b1 + arc_len;
    let b3 = b2 + side_len;
    let b4 = b3 + arc_len;
    let b5 = b4 + top_len;
    let b6 = b5 + arc_len;
    let b7 = b6 + side_len;
    let c45 = std::f64::consts::FRAC_1_SQRT_2;

    // 1. Bottom straight (1/4 along, non-midpoint so -/+ flips are caught)
    check_seg(
        0.25 * top_len,
        -400_000.0 + 0.25 * top_len,
        -(200_000.0 + r),
        0.0,
        -1.0,
    );
    // 2. Bottom-right arc (45 deg)
    check_seg(
        b1 + 0.5 * arc_len,
        400_000.0 + r * c45,
        -200_000.0 - r * c45,
        c45,
        -c45,
    );
    // 3. Right straight (1/4 along)
    check_seg(
        b2 + 0.25 * side_len,
        400_000.0 + r,
        -200_000.0 + 0.25 * side_len,
        1.0,
        0.0,
    );
    // 4. Top-right arc (45 deg)
    check_seg(
        b3 + 0.5 * arc_len,
        400_000.0 + r * c45,
        200_000.0 + r * c45,
        c45,
        c45,
    );
    // 5. Top straight (1/4 along)
    check_seg(
        b4 + 0.25 * top_len,
        400_000.0 - 0.25 * top_len,
        200_000.0 + r,
        0.0,
        1.0,
    );
    // 6. Top-left arc (45 deg)
    check_seg(
        b5 + 0.5 * arc_len,
        -400_000.0 - r * c45,
        200_000.0 + r * c45,
        -c45,
        c45,
    );
    // 7. Left straight (1/4 along)
    check_seg(
        b6 + 0.25 * side_len,
        -(400_000.0 + r),
        200_000.0 - 0.25 * side_len,
        -1.0,
        0.0,
    );
    // 8. Bottom-left arc (45 deg)
    check_seg(
        b7 + 0.5 * arc_len,
        -400_000.0 - r * c45,
        -200_000.0 - r * c45,
        -c45,
        -c45,
    );

    // Exact boundary at r == 0.0 (degenerate zero-length corner arcs) kills `b <= s` -> `b < s`:
    // for an unrotated 1.0 x 1.0 mm Rect pad with offset_nm = 0.0, b1 == b2 == total * 0.25,
    // so u = 0.25 must land on the Right straight edge (normal (1, 0)), not Bottom (0, -1).
    let rect_ring = PadOffsetRing::from_pad(&make_pad(
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        None,
        0,
    ));
    let (pt_q, norm_q) = rect_ring.point_and_normal(0.25, 0.0);
    assert_eq!(pt_q, Point::nm(1_500_000, 1_500_000));
    assert!((norm_q.0 - 1.0).abs() < 1e-9 && norm_q.1.abs() < 1e-9);
}

#[test]
fn split_run_dsu_and_reference_plane_boundaries() {
    // Direct SplitRunDsu::union_with_len test when ra == rb.
    let mut dsu = SplitRunDsu::new(3);
    dsu.union_with_len(0, 1, 1_000.0);
    dsu.union_with_len(0, 1, 500.0);
    let root = dsu.find(1);
    assert!((dsu.run_len_nm[root] - 1_500.0).abs() < 1e-6);

    // Exact 0.1 mm vertical track over void -> fires ReferencePlaneVoid.
    // Via anti-pad exemption with custom zone clearance > 0.2 mm (0.4 mm).
    let mut b = Board::builder("ref-plane-bounds", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(0.8),
        LayerId(1),
        Some(gnd),
    );
    let mut board = b.build();
    board.layers[1].role = LayerRole::Power;

    let sol = RoutingSolution {
        tracks: vec![
            // Track 0: exact 0.1 mm vertical track over void at x=15.0, y=5.0..5.1 -> void!
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(15.0, 5.0),
                end: Point::mm(15.0, 5.1),
                width: Nm::from_mm(0.2),
            },
            // Track 1: 1.0 mm vertical track over void at x=22.0, y=5.0..6.0, exempt by via
            // at (22.4, 5.5) with radius 0.3mm + zone clearance 0.4mm = 0.7mm >= sqrt(0.4^2+0.5^2)=0.64mm.
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(22.0, 5.0),
                end: Point::mm(22.0, 6.0),
                width: Nm::from_mm(0.2),
            },
            // Track 2: 0.09 mm track over void -> below REF_PLANE_MIN_TRACK_LEN_NM, exempt.
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(15.0, 12.0),
                end: Point::mm(15.0, 12.09),
                width: Nm::from_mm(0.2),
            },
        ],
        vias: vec![Via::standard(
            gnd,
            Point::mm(22.4, 5.5),
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId(0),
            LayerId(1),
        )],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId(1),
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.4)),
            polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 8.0, 18.0))],
        }],
    };
    let rep = check_drc(&board, &sol);
    let voids: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
        .collect();
    assert_eq!(
        voids.len(),
        1,
        "only exact 0.1mm track#0 should fire void: {voids:?}"
    );
    assert!(matches!(
        &voids[0].kind,
        ViolationKind::ReferencePlaneVoid { item, .. } if item == "track#0(N2)"
    ));

    // Split-plane crossing bridged by TWO consecutive short unretained segments inside a gap,
    // plus an inter-track junction crossing across a 1000nm snap-grid boundary.
    let mut b2 = Board::builder("split-bridge", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(2);
    let pwr_a = b2.add_net("PWR_A");
    let pwr_b = b2.add_net("PWR_B");
    let sig2 = b2.add_net("SIG2");
    let sig3 = b2.add_net("SIG3");
    let mut board2 = b2.build();
    board2.layers[1].role = LayerRole::Power;

    let sol2 = RoutingSolution {
        tracks: vec![
            // SIG2: track#0 over PWR_A (2.0mm exact) -> two short bridge segments inside gap
            // (10.0..10.5 and 10.5..11.0) -> track#3 over PWR_B (2.0mm exact).
            Track {
                net: sig2,
                layer: LayerId(0),
                start: Point::mm(8.0, 5.0),
                end: Point::mm(10.0, 5.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: sig2,
                layer: LayerId(0),
                start: Point::mm(10.0, 5.0),
                end: Point::mm(10.5, 5.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: sig2,
                layer: LayerId(0),
                start: Point::mm(10.5, 5.0),
                end: Point::mm(11.0, 5.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: sig2,
                layer: LayerId(0),
                start: Point::mm(11.0, 5.0),
                end: Point::mm(13.0, 5.0),
                width: Nm::from_mm(0.2),
            },
            // SIG3: junction across snap-grid boundary (x = 9_999_600 vs 10_000_400, diff 800nm <= 1000nm).
            // End track#5 at 15mm so its covered run over PWR_B [11, 20] is >= 2.0 mm.
            Track {
                net: sig3,
                layer: LayerId(0),
                start: Point::nm(7_000_000, 12_000_000),
                end: Point::nm(9_999_600, 12_000_000),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: sig3,
                layer: LayerId(0),
                start: Point::nm(10_000_400, 12_000_000),
                end: Point::nm(15_000_000, 12_000_000),
                width: Nm::from_mm(0.2),
            },
        ],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: pwr_a,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 10.0, 18.0))],
            },
            FilledZone {
                net: pwr_b,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::solid(rect_poly(11.0, 1.0, 20.0, 18.0))],
            },
        ],
    };
    let rep2 = check_drc(&board2, &sol2);
    let splits: Vec<_> = rep2
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
        .collect();
    assert!(
        splits.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::ReferencePlaneSplitCrossing { net, .. } if *net == sig2
        )),
        "two-segment unretained bridge across split gap must fire crossing: {splits:?}"
    );
    assert!(
        splits.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::ReferencePlaneSplitCrossing { net, item, .. }
                if *net == sig3 && item == "track#4(N4)"
        )),
        "snap-grid-crossing junction must fire crossing on track#4: {splits:?}"
    );
}

#[test]
fn filled_zone_unflashed_via_and_zero_hole_clearance_boundaries() {
    let mut b = Board::builder("zone-edge", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_tht_pad(
        "P_THT",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(sig),
    );
    let mut board = b.build();
    board.rules.min_clearance = Some(Nm::from_mm(0.20));
    board.rules.min_hole_clearance = Some(Nm::from_mm(0.35));

    let mut unflashed = Via::standard(
        sig,
        Point::mm(10.25, 5.0),
        Nm::from_mm(0.6),
        Nm::from_mm(0.2),
        LayerId(0),
        LayerId(1),
    );
    unflashed.flashed_layers = Some(pcb_core::LayerSet::Some(vec![]));

    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![unflashed],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::solid(rect_poly(4.0, 2.0, 10.0, 8.0))],
        }],
    };

    let rep = check_drc(&board, &sol);
    // Unflashed via at x=10.25, drill r=0.10mm, zone right edge at x=10.0 -> actual = 0.15mm (150_000nm).
    assert!(
        rep.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_b, actual_nm: 150_000, .. }
                | ViolationKind::HoleClearance { item_b, actual_nm: 150_000, .. }
                if item_b.starts_with("via#0")
        )),
        "unflashed via near zone must report 150_000nm barrel clearance: {:?}",
        rep.violations
    );

    // Zero min_hole_clearance must not emit HoleClearance even when zone overlaps THT drill.
    board.rules.min_hole_clearance = Some(Nm::ZERO);
    let rep0 = check_drc(&board, &sol);
    assert!(
        !rep0
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::HoleClearance { .. })),
        "zero min_hole_clearance must not emit HoleClearance: {:?}",
        rep0.violations
    );
}

#[test]
fn thermal_spokes_and_copper_sliver_additional_boundaries() {
    // 1. Starved thermal: foreign-net track touching pad must NOT exempt it, and non-contacting
    //    same-net zone with overlapping bbox must NOT count as contacting.
    let mut b = Board::builder("thermal-extra", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let other = b.add_net("OTHER");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    let mut board = b.build();
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId(0),
        outline: rect_poly(1.0, 1.0, 19.0, 19.0),
        priority: 1,
        clearance: Nm::from_mm(0.2),
        min_thickness: Nm::from_mm(0.25),
        pad_connection: PadConnection::Thermal,
        thermal_gap: Nm::from_mm(0.5),
        thermal_bridge_width: Nm::from_mm(0.5),
        min_resolved_spokes: Some(2),
        island_removal: pcb_core::IslandRemoval::Always,
    });
    // Add an invalid-layer zone outline too (skipped cleanly).
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId(99),
        outline: rect_poly(1.0, 1.0, 19.0, 19.0),
        priority: 10,
        clearance: Nm::from_mm(0.2),
        min_thickness: Nm::from_mm(0.25),
        pad_connection: PadConnection::Thermal,
        thermal_gap: Nm::from_mm(0.5),
        thermal_bridge_width: Nm::from_mm(0.5),
        min_resolved_spokes: Some(2),
        island_removal: pcb_core::IslandRemoval::Always,
    });

    // 1-spoke thermal polygon around (10, 10).
    let poly_1spoke = make_one_or_two_spoke_poly(10.0, 10.0, 0.5, 1.0, 0.5, None);
    let sol = RoutingSolution {
        tracks: vec![
            // Foreign-net track touching P1 -> must NOT exempt P1 from StarvedThermal.
            Track {
                net: other,
                layer: LayerId(0),
                start: Point::mm(10.0, 10.0),
                end: Point::mm(12.0, 10.0),
                width: Nm::from_mm(0.2),
            },
        ],
        vias: vec![],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![poly_1spoke],
        }],
    };
    let rep = check_drc(&board, &sol);
    assert!(
        rep.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::StarvedThermal {
                resolved_spokes: 1,
                required_spokes: 2,
                ..
            }
        )),
        "foreign-net track must not exempt StarvedThermal: {:?}",
        rep.violations
    );

    // 2. CopperSliver exact angle_mdeg + chord_nm verification, plus invalid-layer and
    //    unflashed via handling.
    let mut bs = Board::builder("sliver-exact", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
    let ns = bs.add_net("N1");
    let board_s = bs.build();
    let half_rad = (15.0_f64 / 2.0).to_radians();
    let dx = 4.0;
    let dy = dx * half_rad.tan();
    let wedge = Polygon::new(vec![
        Point::mm(2.0, 2.0),
        Point::mm(10.0, 2.0),
        Point::mm(10.0, 10.0 - dy),
        Point::mm(10.0 + dx, 10.0),
        Point::mm(10.0, 10.0 + dy),
        Point::mm(10.0, 18.0),
        Point::mm(2.0, 18.0),
    ]);
    let mut unflashed_via = Via::standard(
        ns,
        Point::mm(5.0, 5.0),
        Nm::from_mm(0.6),
        Nm::from_mm(0.2),
        LayerId(0),
        LayerId(1),
    );
    unflashed_via.flashed_layers = Some(pcb_core::LayerSet::Single(LayerId(1)));
    let sol_s = RoutingSolution {
        tracks: vec![],
        vias: vec![
            // Invalid start_layer and invalid end_layer vias (must be skipped without panic).
            Via::standard(
                ns,
                Point::mm(5.0, 5.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.2),
                LayerId(99),
                LayerId(1),
            ),
            Via::standard(
                ns,
                Point::mm(5.0, 5.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.2),
                LayerId(0),
                LayerId(99),
            ),
            unflashed_via,
        ],
        zones: vec![FilledZone {
            net: ns,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![FilledPolygon::solid(wedge.clone())],
        }],
    };
    let rep_s = check_drc(&board_s, &sol_s);
    let sliver = rep_s
        .violations
        .iter()
        .find(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
        .expect("expected 15 deg CopperSliver");
    if let ViolationKind::CopperSliver {
        angle_mdeg,
        chord_nm,
        ..
    } = sliver.kind
    {
        assert!(
            (angle_mdeg as i64 - 15_000).abs() <= 50,
            "expected ~15000 mdeg, got {angle_mdeg}"
        );
        let expected_chord = (2.0 * dy * 1e6).round() as i64;
        assert!(
            (chord_nm - expected_chord).abs() <= 50,
            "expected ~{expected_chord} nm chord, got {chord_nm}"
        );
    }

    // 3. Flashed via covering the sliver tip eliminates the sliver on L0; unflashed,
    //    non-spanning, or invalid-layer via at the tip does NOT eliminate it.
    let tip = Point::mm(10.0 + dx, 10.0);
    let check_tip_via = |via: Via| -> bool {
        let sol_v = RoutingSolution {
            tracks: vec![],
            vias: vec![via],
            zones: vec![FilledZone {
                net: ns,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.2)),
                polygons: vec![FilledPolygon::solid(wedge.clone())],
            }],
        };
        check_drc(&board_s, &sol_v)
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
    };
    // Flashed through-via covering tip eliminates sliver.
    assert!(!check_tip_via(Via::standard(
        ns,
        tip,
        Nm::from_mm(1.2),
        Nm::from_mm(0.3),
        LayerId(0),
        LayerId(1),
    )));
    // Invalid start_layer or end_layer via at tip must be ignored -> sliver remains.
    assert!(check_tip_via(Via::standard(
        ns,
        tip,
        Nm::from_mm(1.2),
        Nm::from_mm(0.3),
        LayerId(99),
        LayerId(0),
    )));
    assert!(check_tip_via(Via::standard(
        ns,
        tip,
        Nm::from_mm(1.2),
        Nm::from_mm(0.3),
        LayerId(0),
        LayerId(99),
    )));
    // Non-spanning via (only L1) at tip -> sliver remains on L0.
    assert!(check_tip_via(Via::standard(
        ns,
        tip,
        Nm::from_mm(1.2),
        Nm::from_mm(0.3),
        LayerId(1),
        LayerId(1),
    )));
    // Spanning L0..L1 but unflashed on L0 -> sliver remains on L0.
    let mut via_unflashed_l0 = Via::standard(
        ns,
        tip,
        Nm::from_mm(1.2),
        Nm::from_mm(0.3),
        LayerId(0),
        LayerId(1),
    );
    via_unflashed_l0.flashed_layers = Some(pcb_core::LayerSet::Single(LayerId(1)));
    assert!(check_tip_via(via_unflashed_l0));
}

#[test]
fn count_resolved_thermal_spokes_direct_precision_and_edge_cases() {
    use crate::spatial::IndexedZonePoly;
    use pcb_core::spatial::IndexedFilledPolygon;

    let make_zone_outline = |gap_mm: f64, min_w_mm: f64| ZoneOutline {
        net: NetId(1),
        layer: LayerId(0),
        outline: rect_poly(0.0, 0.0, 20.0, 20.0),
        priority: 1,
        clearance: Nm::from_mm(0.2),
        min_thickness: Nm::from_mm(min_w_mm),
        pad_connection: PadConnection::Thermal,
        thermal_gap: Nm::from_mm(gap_mm),
        thermal_bridge_width: Nm::from_mm(min_w_mm),
        min_resolved_spokes: Some(2),
        island_removal: pcb_core::IslandRemoval::Always,
    };
    fn wrap_poly(fp: &FilledPolygon) -> IndexedZonePoly<'_> {
        let indexed = IndexedFilledPolygon::new(fp);
        IndexedZonePoly {
            zone_idx: 0,
            poly_idx: 0,
            net: NetId(1),
            layer: LayerId(0),
            layer_slot: 0,
            kind: FilledZoneKind::Pour,
            clearance: None,
            bbox: indexed.bbox().unwrap(),
            indexed,
        }
    }

    // Square pad 1.0x1.0mm at (10, 10), gap = 0.5mm (d_in=0.1, d_mid=0.25, d_hi=0.4, d_out=0.55).
    // Right pad edge is at x=10.5. Spoke along +X has width along Y (exercises dy).
    let mut b = Board::builder("direct-spokes", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let n1 = b.add_net("N1");
    b.add_pad(
        "P_RECT",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        0,
        pcb_core::LayerSet::Single(LayerId(0)),
        Some(n1),
        None,
    );
    let pad_rect = b.build().pads[0].clone();
    let zo = make_zone_outline(0.5, 0.20); // min_spoke_width = 200_000, d_out = 550_000

    // 1. Exact spoke width boundary: 198_500nm (+ 2_000 tol >= 200_000 -> 1) vs 197_000nm (< -> 0).
    let fp_pass = FilledPolygon::solid(Polygon::from_rect(Rect::new(
        Point::nm(10_500_000, 10_000_000 - 99_250),
        Point::nm(11_100_000, 10_000_000 + 99_250),
    )));
    let zp_pass = wrap_poly(&fp_pass);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_pass]),
        1
    );

    let fp_fail = FilledPolygon::solid(Polygon::from_rect(Rect::new(
        Point::nm(10_500_000, 10_000_000 - 98_000),
        Point::nm(11_100_000, 10_000_000 + 98_000),
    )));
    let zp_fail = wrap_poly(&fp_fail);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_fail]),
        0
    );

    // 2. Missing d_in (starts at x=10.65 > 10.5+0.10): hits d_mid, d_hi, d_out, misses d_in -> 0.
    let fp_no_in = FilledPolygon::solid(rect_poly(10.65, 9.8, 11.2, 10.2));
    let zp_no_in = wrap_poly(&fp_no_in);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_no_in]),
        0
    );

    // 3. Stops short of d_out (ends at x=11.02 < 10.5+0.55=11.05): hits d_in, d_mid, d_hi, misses d_out -> 0.
    let fp_no_out = FilledPolygon::solid(rect_poly(10.5, 9.8, 11.02, 10.2));
    let zp_no_out = wrap_poly(&fp_no_out);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_rect, &zo, &[&zp_no_out]),
        0
    );

    // 3b. min_spoke_width = 0.08mm -> min_spoke_width * 0.25 = 0.02mm (unclamped!), d_out = 0.52mm.
    //     Spoke ending at x=11.03 (0.53mm from pad edge) passes `*` (0.52mm) and fails `+`/`/` (clamped 0.55mm).
    let zo_small_w = make_zone_outline(0.5, 0.08);
    let fp_mid_out = FilledPolygon::solid(rect_poly(10.5, 9.9, 11.03, 10.1));
    let zp_mid_out = wrap_poly(&fp_mid_out);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_rect, &zo_small_w, &[&zp_mid_out]),
        1
    );

    // 4. Wide spoke (frac >= 0.5) on small circular pad where chord < min_spoke_width < run_arc_nm.
    // Circle pad r=0.2mm, gap=0.2mm (d_mid=0.1mm, ring r=0.3mm, perimeter=1.885mm).
    // Copper covers y <= 10.25 (leaves tiny arc at top ~70 deg open, so frac ≈ 0.80 >= 0.5,
    // chord ≈ 0.34mm, arc ≈ 1.51mm). With min_spoke_width = 0.60mm: arc > 0.60 > chord!
    let mut b_sm = Board::builder("wide-arc", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let n_sm = b_sm.add_net("N1");
    b_sm.add_smd_circle_pad(
        "P_SM",
        Point::mm(10.0, 10.0),
        Nm::from_mm(0.4),
        LayerId(0),
        Some(n_sm),
    );
    let pad_sm = b_sm.build().pads[0].clone();
    let zo_wide = make_zone_outline(0.2, 0.60);
    let fp_wide = FilledPolygon::solid(rect_poly(5.0, 5.0, 15.0, 10.25));
    let zp_wide = wrap_poly(&fp_wide);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_sm, &zo_wide, &[&zp_wide]),
        1
    );
    // With min_spoke_width = 1.70mm (> run_arc_nm 1.51mm, < frac + perimeter 1.885mm) -> 0.
    let zo_too_wide = make_zone_outline(0.2, 1.70);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_sm, &zo_too_wide, &[&zp_wide]),
        0
    );

    // 5. Polygonal L-shaped pad: copper sitting inside the concave cutout at distance >= gap*0.95
    //    from the actual L-shape (even though it lies on the bbox offset ring!) must NOT count.
    //    Right edge of L-shape top-right indent is at x=9.6, y=9.6. With gap=0.5mm, gap*0.95=0.475mm.
    //    Bbox right edge is at x=11.0 -> offset ring at d_mid=0.25 runs along x=11.25, y in [9.0..11.0].
    //    At (11.25, 10.075), distance to L-shape top-right corner (11.0, 9.6) is
    //    hypot(0.25, 0.475) = 0.537mm; for a notched square indented by 0.225mm (x=10.775, y in [9.5..10.5]),
    //    a point on the ring at (11.25, 10.0) has EXACT distance 11.25 - 10.775 = 0.475mm == gap*0.95!
    let notched_sq = Polygon::new(vec![
        Point::mm(-1.0, -1.0),
        Point::mm(1.0, -1.0),
        Point::mm(1.0, -0.8),
        Point::mm(0.775, -0.8),
        Point::mm(0.775, 0.8),
        Point::mm(1.0, 0.8),
        Point::mm(1.0, 1.0),
        Point::mm(-1.0, 1.0),
    ]);
    let mut b_poly = Board::builder("l-pad", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let n_poly = b_poly.add_net("N1");
    b_poly.add_pad(
        "P_L",
        Point::mm(10.0, 10.0),
        PadShape::Polygons(vec![notched_sq]),
        0,
        pcb_core::LayerSet::Single(LayerId(0)),
        Some(n_poly),
        None,
    );
    let pad_l = b_poly.build().pads[0].clone();
    let zo_l = make_zone_outline(0.5, 0.25);
    // Copper covering [10.8, 12.0] x [9.8, 10.2] right in the center of the 0.225mm notch: on the
    // ring at x=11.25, distance to notch wall x=10.775 is EXACTLY 0.475mm == gap * 0.95 (and
    // distance to notch corners at y=9.2/10.8 is >= 0.65mm) -> rejected (`<` not `<=`, `*` not `+`/`/`).
    let fp_concave = FilledPolygon::solid(rect_poly(10.8, 9.8, 12.0, 10.2));
    let zp_concave = wrap_poly(&fp_concave);
    assert_eq!(
        count_resolved_thermal_spokes(&pad_l, &zo_l, &[&zp_concave]),
        0
    );
    // Copper touching the left arm [8.0, 9.0] x [9.6, 10.4] IS within gap*0.95 (dist=0.25mm) -> 1 spoke.
    let fp_arm = FilledPolygon::solid(rect_poly(8.0, 9.6, 9.0, 10.4));
    let zp_arm = wrap_poly(&fp_arm);
    assert_eq!(count_resolved_thermal_spokes(&pad_l, &zo_l, &[&zp_arm]), 1);
}

#[test]
fn starved_thermal_and_split_plane_remaining_branches() {
    // 1. Starved thermal:
    //    (a) Valid-layer unpoured ZoneOutline on L1 overlapping a pad (kills `|| -> &&` on L1139)
    //    (b) thermal_gap == 0 with min_resolved_spokes == 2 (kills `|| -> &&` on L1199)
    //    (c) Contacting zone with 0 spokes (isolated pad island inside void, kills `> -> >=` on L1243)
    //    (d) Non-contacting zone whose bbox overlaps pad_contact_bb (kills `&& -> ||` on L1228)
    let mut b = Board::builder("st-rem", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    b.add_smd_circle_pad(
        "P_L1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P_ZERO_GAP",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P_ISOLATED",
        Point::mm(25.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "P_BBOX_ONLY",
        Point::mm(35.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    let mut board = b.build();
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId(1), // NOT poured on L1!
        outline: rect_poly(1.0, 1.0, 9.0, 9.0),
        priority: 1,
        clearance: Nm::from_mm(0.2),
        min_thickness: Nm::from_mm(0.25),
        pad_connection: PadConnection::Thermal,
        thermal_gap: Nm::from_mm(0.5),
        thermal_bridge_width: Nm::from_mm(0.5),
        min_resolved_spokes: Some(2),
        island_removal: pcb_core::IslandRemoval::Always,
    });
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId(0),
        outline: rect_poly(1.0, 1.0, 18.0, 19.0),
        priority: 1,
        clearance: Nm::from_mm(0.2),
        min_thickness: Nm::from_mm(0.25),
        pad_connection: PadConnection::Thermal,
        thermal_gap: Nm::ZERO, // thermal_gap <= 0 -> exempt!
        thermal_bridge_width: Nm::from_mm(0.5),
        min_resolved_spokes: Some(2),
        island_removal: pcb_core::IslandRemoval::Always,
    });
    board.zones.push(ZoneOutline {
        net: gnd,
        layer: LayerId(0),
        outline: rect_poly(20.0, 1.0, 39.0, 19.0),
        priority: 1,
        clearance: Nm::from_mm(0.2),
        min_thickness: Nm::from_mm(0.25),
        pad_connection: PadConnection::Thermal,
        thermal_gap: Nm::from_mm(0.5),
        thermal_bridge_width: Nm::from_mm(0.5),
        min_resolved_spokes: Some(2),
        island_removal: pcb_core::IslandRemoval::Always,
    });

    // L-shaped zone around P_BBOX_ONLY at (35, 10) whose bbox [34.5..37.0] x [9.8..11.5]
    // overlaps P_BBOX_ONLY, does NOT touch P_BBOX_ONLY (r=0.5), and passes through d_in..d_out
    // ONLY on the +X side (top arm is at y>=11.2, beyond d_out=11.05), so if falsely added to
    // `contacting` it reports exactly 1 spoke < 2 and fires StarvedThermal!
    let l_non_contact = Polygon::new(vec![
        Point::mm(34.5, 11.2),
        Point::mm(35.55, 11.2),
        Point::mm(35.55, 9.8),
        Point::mm(37.0, 9.8),
        Point::mm(37.0, 11.5),
        Point::mm(34.5, 11.5),
    ]);
    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId(0),
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.2)),
            polygons: vec![
                // Single spoke touching P_ZERO_GAP only on the +X side (not full-loop), so
                // bypassing `thermal_gap <= 0` would count 1 spoke < 2 and fire StarvedThermal!
                FilledPolygon::solid(rect_poly(10.4, 9.7, 13.0, 10.3)),
                // Isolated island touching P_ISOLATED at (25, 10) with 0 spokes across thermal gap.
                FilledPolygon::solid(rect_poly(24.7, 9.7, 25.3, 10.3)),
                FilledPolygon::solid(l_non_contact),
            ],
        }],
    };
    let rep = check_drc(&board, &sol);
    assert!(
        !rep.violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
        "none of P_L1, P_ZERO_GAP, P_ISOLATED, P_BBOX_ONLY should fire StarvedThermal: {:?}",
        rep.violations
    );

    // 2. Reference plane remaining branches:
    //    - Via anti-pad diagonal miss (inside bbox, outside Euclidean radius) -> fires Void.
    //    - Overlapping same-net polygons (not ambiguous) vs different-net polygons (ambiguous).
    //    - Exact 1_999_999 nm run length retained (`<` not `<=`).
    //    - 3.0mm track with 1.5mm over PWR_A (`step_nm = len / (n-1)`, kills `/ -> *`).
    //    - Cross-cell snap on BOTH x and y, plus 1500nm non-snap misses in x and y separately.
    //    - 1.5mm over PWR_A meeting 1.5mm over PWR_B at junction (must NOT union different nets!).
    //    - Genuine 2-segment unretained bridge across gap (PWR_A -> gap -> PWR_B fires,
    //      PWR_A -> gap -> PWR_A does NOT fire).
    let mut br = Board::builder("ref-rem", Rect::from_mm(0.0, 0.0, 60.0, 40.0)).layers(2);
    let pwr_a = br.add_net("PWR_A");
    let pwr_b = br.add_net("PWR_B");
    let s_void = br.add_net("S_VOID");
    let s_ambig = br.add_net("S_AMBIG");
    let s_exact = br.add_net("S_EXACT");
    let s_short_step = br.add_net("S_STEP");
    let s_nosnap_x = br.add_net("S_NOSNAP_X");
    let s_nosnap_y = br.add_net("S_NOSNAP_Y");
    let s_diff_junc = br.add_net("S_DIFF_JUNC");
    let s_bridge_diff = br.add_net("S_BRIDGE_DIFF");
    let s_bridge_same = br.add_net("S_BRIDGE_SAME");
    let mut board_r = br.build();
    board_r.layers[1].role = LayerRole::Power;

    let sol_r = RoutingSolution {
        tracks: vec![
            // S_VOID: over void at (45.0, 5.0..5.2), via at (45.55, 5.65) -> dx=0.55, dy=0.45,
            // r=0.3+0.4=0.70, dist=0.7106 > 0.70 (inside bbox, outside circle -> MUST fire void!).
            Track {
                net: s_void,
                layer: LayerId(0),
                start: Point::mm(45.0, 5.0),
                end: Point::mm(45.0, 5.2),
                width: Nm::from_mm(0.2),
            },
            // S_AMBIG: runs from [2, 10] (where BOTH PWR_A and PWR_B overlap -> ambiguous)
            // into [11, 16] (pure PWR_B) -> 0 crossings; if guard->false, [2, 10] becomes PWR_A
            // and falsely fires PWR_A -> PWR_B!
            Track {
                net: s_ambig,
                layer: LayerId(0),
                start: Point::mm(2.0, 35.0),
                end: Point::mm(16.0, 35.0),
                width: Nm::from_mm(0.2),
            },
            // S_EXACT: exact 1_999_999 nm over PWR_A (covered by two overlapping PWR_A polys)
            // meeting across BOTH x and y snap-grid boundaries (9_999_600, 11_999_600) to
            // (10_000_400, 12_000_400) -> 3mm over PWR_B -> MUST fire crossing!
            Track {
                net: s_exact,
                layer: LayerId(0),
                start: Point::nm(7_999_601, 11_999_600),
                end: Point::nm(9_999_600, 11_999_600),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_exact,
                layer: LayerId(0),
                start: Point::nm(10_000_400, 12_000_400),
                end: Point::nm(15_000_000, 12_000_400),
                width: Nm::from_mm(0.2),
            },
            // S_STEP: 5.0mm track from x=8.3 to x=13.3 (n=4, step_nm=1.667mm, samples at
            // 8.33(A), 9.97(A), 11.63(B), 13.3(B) -> A run=1.667mm < 2.0mm, B run=1.667mm < 2.0mm -> 0 crossings;
            // if step_nm uses `*` instead of `/`, both become 15mm >= 2.0mm and falsely fire!).
            Track {
                net: s_short_step,
                layer: LayerId(0),
                start: Point::mm(8.3, 16.0),
                end: Point::mm(13.3, 16.0),
                width: Nm::from_mm(0.2),
            },
            // S_NOSNAP_X: two 3mm tracks separated by 1500nm in x (> 1000nm snap) -> 0 crossings.
            Track {
                net: s_nosnap_x,
                layer: LayerId(0),
                start: Point::nm(7_000_000, 18_000_000),
                end: Point::nm(9_999_200, 18_000_000),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_nosnap_x,
                layer: LayerId(0),
                start: Point::nm(10_000_700, 18_000_000),
                end: Point::nm(15_000_000, 18_000_000),
                width: Nm::from_mm(0.2),
            },
            // S_NOSNAP_Y: two 3mm tracks with same x=10_000_000, separated by 1500nm in y -> 0 crossings.
            Track {
                net: s_nosnap_y,
                layer: LayerId(0),
                start: Point::nm(7_000_000, 20_000_000),
                end: Point::nm(10_000_000, 20_000_000),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_nosnap_y,
                layer: LayerId(0),
                start: Point::nm(10_000_000, 20_001_500),
                end: Point::nm(15_000_000, 20_001_500),
                width: Nm::from_mm(0.2),
            },
            // S_DIFF_JUNC: 1.5mm over PWR_A [20, 24.9995] meeting 1.5mm over PWR_B [25.0002, 30]
            // across 700nm snap gap -> each run is 1.5mm < 2.0mm -> 0 crossings!
            // If `&&` -> `||` on plane_net equality, they union into 3.0mm >= 2.0mm and falsely fire!
            Track {
                net: s_diff_junc,
                layer: LayerId(0),
                start: Point::nm(23_499_500, 5_000_000),
                end: Point::nm(24_999_500, 5_000_000),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_diff_junc,
                layer: LayerId(0),
                start: Point::nm(25_000_200, 5_000_000),
                end: Point::nm(26_500_200, 5_000_000),
                width: Nm::from_mm(0.2),
            },
            // S_BRIDGE_DIFF: genuinely unretained 2-segment bridge inside gap (10.0, 11.0):
            // track over PWR_A [5.0..10.2] -> unretained [10.2..10.5] -> unretained [10.5..10.8]
            // -> track over PWR_B [10.8..16.0] -> MUST fire crossing!
            Track {
                net: s_bridge_diff,
                layer: LayerId(0),
                start: Point::mm(5.0, 24.0),
                end: Point::mm(10.2, 24.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_bridge_diff,
                layer: LayerId(0),
                start: Point::mm(10.2, 24.0),
                end: Point::mm(10.5, 24.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_bridge_diff,
                layer: LayerId(0),
                start: Point::mm(10.5, 24.0),
                end: Point::mm(10.8, 24.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_bridge_diff,
                layer: LayerId(0),
                start: Point::mm(10.8, 24.0),
                end: Point::mm(16.0, 24.0),
                width: Nm::from_mm(0.2),
            },
            // S_BRIDGE_SAME: unretained bridge connecting PWR_A back to PWR_A -> MUST NOT fire!
            Track {
                net: s_bridge_same,
                layer: LayerId(0),
                start: Point::mm(5.0, 26.0),
                end: Point::mm(10.2, 26.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_bridge_same,
                layer: LayerId(0),
                start: Point::mm(10.2, 26.0),
                end: Point::mm(10.5, 26.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_bridge_same,
                layer: LayerId(0),
                start: Point::mm(10.5, 26.0),
                end: Point::mm(10.2, 28.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: s_bridge_same,
                layer: LayerId(0),
                start: Point::mm(10.2, 28.0),
                end: Point::mm(5.0, 28.0),
                width: Nm::from_mm(0.2),
            },
        ],
        vias: vec![Via::standard(
            pwr_a,
            Point::mm(45.55, 5.65),
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId(0),
            LayerId(1),
        )],
        zones: vec![
            FilledZone {
                net: pwr_a,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.4)),
                polygons: vec![
                    FilledPolygon::solid(rect_poly(1.0, 1.0, 10.0, 38.0)),
                    // Second overlapping same-net PWR_A polygon over S_EXACT (tests prev == za.net).
                    FilledPolygon::solid(rect_poly(7.0, 11.0, 10.0, 13.0)),
                    // Adjacent to PWR_B at x=25 for S_DIFF_JUNC (separated by 700nm so endpoints aren't ambiguous).
                    FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(20_000_000, 2_000_000),
                        Point::nm(24_999_500, 8_000_000),
                    ))),
                ],
            },
            FilledZone {
                net: pwr_b,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: Some(Nm::from_mm(0.4)),
                polygons: vec![
                    FilledPolygon::solid(rect_poly(11.0, 1.0, 18.0, 38.0)),
                    // Overlaps PWR_A over S_AMBIG [1, 10] x [33, 38] (tests prev != za.net).
                    FilledPolygon::solid(rect_poly(1.0, 33.0, 10.0, 38.0)),
                    // Adjacent to PWR_A at x=25 for S_DIFF_JUNC.
                    FilledPolygon::solid(Polygon::from_rect(Rect::new(
                        Point::nm(25_000_200, 2_000_000),
                        Point::nm(30_000_000, 8_000_000),
                    ))),
                ],
            },
        ],
    };
    let rep_r = check_drc(&board_r, &sol_r);
    assert!(
        rep_r.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::ReferencePlaneVoid { net, .. } if net == s_void
        )),
        "diagonal via miss outside antipad radius must fire ReferencePlaneVoid"
    );
    let split_nets: Vec<NetId> = rep_r
        .violations
        .iter()
        .filter_map(|v| match v.kind {
            ViolationKind::ReferencePlaneSplitCrossing { net, .. } => Some(net),
            _ => None,
        })
        .collect();
    assert!(
        split_nets.contains(&s_exact),
        "S_EXACT must fire crossing: {split_nets:?}"
    );
    assert!(
        split_nets.contains(&s_bridge_diff),
        "S_BRIDGE_DIFF must fire crossing: {split_nets:?}"
    );
    assert!(
        !split_nets.contains(&s_ambig),
        "S_AMBIG must not fire crossing"
    );
    assert!(
        !split_nets.contains(&s_short_step),
        "S_STEP must not fire crossing"
    );
    assert!(
        !split_nets.contains(&s_nosnap_x),
        "S_NOSNAP_X must not fire crossing"
    );
    assert!(
        !split_nets.contains(&s_nosnap_y),
        "S_NOSNAP_Y must not fire crossing"
    );
    assert!(
        !split_nets.contains(&s_diff_junc),
        "S_DIFF_JUNC must not fire crossing"
    );
    assert!(
        !split_nets.contains(&s_bridge_same),
        "S_BRIDGE_SAME must not fire crossing"
    );
}

#[test]
fn split_plane_junction_snaps_across_negative_bucket_boundary() {
    // Track 0 (lower `local_track`) ends at (10_000_000, 10_000_000) -> bucket (10_000, 10_000).
    // Track 1 (higher `local_track`) starts at (9_999_500, 9_999_500) -> bucket (9_999, 9_999),
    // within `REF_PLANE_ENDPOINT_SNAP_NM` (1_000 nm) in both X and Y. Because `ea.local_track < eb.local_track`,
    // the junction is only discovered via `nx = cx - 1` and `ny = cy - 1` (kills `- -> /` mutants).
    let mut b = Board::builder("split_neg_bucket", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let sig = b.add_net("SIG");
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::nm(10_000_000, 10_000_000),
                end: Point::nm(16_000_000, 10_000_000),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::nm(4_000_000, 9_999_500),
                end: Point::nm(9_999_500, 9_999_500),
                width: Nm::from_mm(0.2),
            },
        ],
        vias: vec![],
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId(1),
                clearance: Some(Nm::from_mm(0.2)),
                kind: FilledZoneKind::Pour,
                polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 9.7, 19.0))],
            },
            FilledZone {
                net: vcc,
                layer: LayerId(1),
                clearance: Some(Nm::from_mm(0.2)),
                kind: FilledZoneKind::Pour,
                polygons: vec![FilledPolygon::solid(rect_poly(10.3, 1.0, 19.0, 19.0))],
            },
        ],
    };

    let rep = check_drc(&board, &sol);
    assert!(
        rep.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::ReferencePlaneSplitCrossing { net, .. } if net == sig
        )),
        "expected split crossing across (cx - 1, cy - 1) bucket boundary: {:?}",
        rep.violations
    );
}

#[test]
fn reference_plane_same_net_tht_antipad_exemption_and_non_exemptions() {
    use pcb_core::{DrillShape, LayerSet, Pad, PadId, PadShape};

    let make_board = |extra_pad: Option<Pad>| {
        let mut b = Board::builder("tht_antipad", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let other = b.add_net("OTHER");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 10.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(28.0, 10.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(sig),
        );
        let mut board = b.build();
        if let Some(mut pad) = extra_pad {
            pad.id = PadId(board.pads.len() as u32);
            board.pads.push(pad);
        }
        (board, gnd, sig, other)
    };

    // Void on B.Cu from x=13.2..14.8, y=9.2..10.8 (1.6 mm square void centered at (14, 10)).
    // Signal track on F.Cu from x=10..18 at y=10 samples at 10, 12, 14, 16, 18.
    // Sample at (14, 10) is 0.8 mm from pour (> 0.5 mm search radius).
    let make_sol = |gnd: NetId, sig: NetId| RoutingSolution {
        tracks: vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.0),
            end: Point::mm(18.0, 10.0),
            width: Nm::from_mm(0.25),
        }],
        vias: vec![],
        zones: vec![FilledZone {
            net: gnd,
            layer: LayerId(1),
            kind: FilledZoneKind::Pour,
            clearance: Some(Nm::from_mm(0.3)),
            polygons: vec![FilledPolygon::new(
                rect_poly(1.0, 1.0, 29.0, 19.0),
                vec![rect_poly(13.2, 9.2, 14.8, 10.8)],
            )],
        }],
    };

    // 1. Same-net flashed THT pad at (14, 10) (copper d=1.2mm -> r=0.6mm, drill d=0.6mm):
    //    Sample at (14, 10) has distance 0 <= 0.3mm -> exempt!
    let (board_same_flashed, gnd, sig, _) = {
        let mut b = Board::builder("tht_flashed", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 10.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(28.0, 10.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(sig),
        );
        b.add_tht_pad(
            "T1",
            Point::mm(14.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(sig),
        );
        (b.build(), gnd, sig, NetId(99))
    };
    let rep_same_flashed = check_drc(&board_same_flashed, &make_sol(gnd, sig));
    assert!(
        !rep_same_flashed
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "same-net flashed THT pad inside void must exempt ReferencePlaneVoid: {:?}",
        rep_same_flashed.violations
    );

    // 2. Same-net unflashed THT pad on ref_slot (flashed on F.Cu only, drill d=0.6mm -> r=0.3mm):
    //    Sample at (14, 10) is inside drill barrel (dist 0 <= 0.3mm) -> exempt.
    let mut unflashed_tht = Pad {
        id: PadId(0),
        name: "T_UNFLASHED".into(),
        identity: None,
        property: Default::default(),
        mask_layers: Default::default(),
        position: Point::mm(14.0, 10.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(sig),
        drill: Some(DrillShape::Circle(Nm::from_mm(0.6))),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let (board_unflashed_hit, gnd, sig, other) = make_board(Some(unflashed_tht.clone()));
    let rep_unflashed_hit = check_drc(&board_unflashed_hit, &make_sol(gnd, sig));
    assert!(
        !rep_unflashed_hit
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "same-net unflashed THT pad must exempt sample within drill distance <= antipad margin: {:?}",
        rep_unflashed_hit.violations
    );

    // 3. Same-net unflashed THT pad shifted to y=10.75 (dist from (14,10) to drill edge =
    //    0.75 - 0.30 = 0.45mm > 0.30mm margin, even though dist to F.Cu copper edge =
    //    0.75 - 0.60 = 0.15mm <= 0.30mm): must NOT exempt because ref_slot is unflashed!
    unflashed_tht.position = Point::mm(14.0, 10.75);
    let (board_unflashed_miss, gnd, sig, _) = make_board(Some(unflashed_tht.clone()));
    let rep_unflashed_miss = check_drc(&board_unflashed_miss, &make_sol(gnd, sig));
    assert!(
        rep_unflashed_miss
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "unflashed THT pad must use drill distance (not outer-layer copper shape) on ref_slot"
    );

    // 4. Foreign-net THT pad at (14, 10) -> must NOT exempt!
    let mut foreign_tht = unflashed_tht.clone();
    foreign_tht.position = Point::mm(14.0, 10.0);
    foreign_tht.layers = LayerSet::All;
    foreign_tht.net = Some(other);
    let (board_foreign, gnd, sig, _) = make_board(Some(foreign_tht));
    let rep_foreign = check_drc(&board_foreign, &make_sol(gnd, sig));
    assert!(
        rep_foreign
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "foreign-net THT pad must NOT exempt ReferencePlaneVoid"
    );

    // 5. NPTH pad at (14, 10) -> must NOT exempt!
    let npth = Pad {
        id: PadId(0),
        name: "NPTH1".into(),
        identity: None,
        property: Default::default(),
        mask_layers: Default::default(),
        position: Point::mm(14.0, 10.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(0.8),
        },
        rotation_mdeg: 0,
        layers: LayerSet::All,
        net: None,
        drill: Some(DrillShape::Circle(Nm::from_mm(0.8))),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let (board_npth, gnd, sig, _) = make_board(Some(npth));
    let rep_npth = check_drc(&board_npth, &make_sol(gnd, sig));
    assert!(
        rep_npth
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. })),
        "NPTH pad must NOT exempt ReferencePlaneVoid"
    );
}
