use proptest::prelude::*;

use crate::board::{
    Board, CopperGraphic, DesignRules, DiffPair, DiffPairGapRule, DiffPairUncoupledRule, Keepout,
    KeepoutRestrictions, LayerSet, Pad, PadIdentity, PadMaskSides, PadProperty, PadShape,
    RuleSeverity,
};
use crate::diff_pair::{
    CenterlineRun, CoupledGapBounds, DRC_GAP_EPSILON_NM, DiffPairCorridor, ExpandError,
    MAX_GATHER_DISTANCE, PairLegalityViolation, PairPolarity, active_coupled_gap_bounds,
    decompose_diff_pair_pads, dynamic_gather_distance, expand_centerline_to_pair,
    match_coupled_runs, target_only_gap_tolerance, verify_expanded_pair_legality,
};
use crate::distance::segment_to_segment_distance_nm;
use crate::geom::{Point, Polygon, Rect, Segment, is_octilinear};
use crate::ids::{DiffPairId, LayerId, NetId, PadId};
use crate::legality::{LegalityMargin, NetClearanceIndex};
use crate::solution::{Track, Via};
use crate::units::Nm;

fn make_test_dp() -> DiffPair {
    DiffPair {
        id: DiffPairId(1),
        name: "USB_D".to_string(),
        pos: NetId(1),
        neg: NetId(2),
        trace_width: Nm::from_um(200),
        coupled_gap: Nm::from_um(150),
        via_gap: Nm::from_um(250),
        intra_pair_clearance: Some(Nm::from_um(150)),
        gap_rules: Vec::new(),
        uncoupled_rules: Vec::new(),
    }
}

fn make_basic_board(dp: DiffPair) -> Board {
    let rules = DesignRules {
        clearance: Nm::from_um(200),
        min_clearance: Some(Nm::from_um(127)),
        via_diameter: Nm::from_um(600),
        via_drill: Nm::from_um(300),
        min_hole_to_hole: Some(Nm::from_um(250)),
        edge_clearance: Nm::from_um(500),
        ..Default::default()
    };

    let mut b = Board::builder("dp_test", Rect::from_mm(0.0, 0.0, 40.0, 40.0)).rules(rules);
    b.add_net("USB_D+");
    b.add_net("USB_D-");
    b.add_net("OTHER");
    let mut board = b.build();
    board.diff_pairs.push(dp);
    board
}

fn make_smd_pad(id: PadId, net: Option<NetId>, pos: Point, shape: PadShape, layer: LayerId) -> Pad {
    Pad {
        id,
        name: format!("P{}", id.0),
        net,
        position: pos,
        shape,
        rotation_mdeg: 0,
        drill: None,
        copper_offset: Point::ORIGIN,
        layers: LayerSet::Single(layer),
        clearance: None,
        zone_connect: None,
        identity: None,
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        remove_unused_layers: false,
        keep_end_layers: false,
        die_length: Nm::ZERO,
    }
}

// =========================================================================
// 1. Corridor & Virtual-Supertrace Dimensions + Dynamic Gather Distance
// =========================================================================

#[test]
fn corridor_dimensions_exact_formulas_and_via_pitch_branches() {
    // Branch 1: d_via + g_via wins (600 + 250 = 850 > 300 + 250 = 550, > 600 + 150 = 750)
    let c1 = DiffPairCorridor::new(
        Nm::from_um(200),
        Nm::from_um(150),
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(250),
        Nm::from_um(150),
    );
    assert_eq!(c1.trace_width, Nm::from_um(200));
    assert_eq!(c1.coupled_gap, Nm::from_um(150));
    assert_eq!(c1.pitch, Nm::from_um(350));
    assert_eq!(c1.supertrace_width, Nm::from_um(550)); // 2*200 + 150
    assert_eq!(c1.via_pitch, Nm::from_um(850)); // max(850, 550, 750)
    assert_eq!(c1.supertrace_via_diameter, Nm::from_um(1450)); // 850 + 600
    assert_eq!(c1.supertrace_via_drill, Nm::from_um(1150)); // 850 + 300

    // Branch 2: d_drill + c_h2h wins (300 + 700 = 1000 > 600 + 250 = 850, > 600 + 150 = 750)
    let c2 = DiffPairCorridor::new(
        Nm::from_um(200),
        Nm::from_um(150),
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(700),
        Nm::from_um(150),
    );
    assert_eq!(c2.via_pitch, Nm::from_um(1000));
    assert_eq!(c2.supertrace_via_diameter, Nm::from_um(1600));
    assert_eq!(c2.supertrace_via_drill, Nm::from_um(1300));

    // Branch 3: d_via + c_intra wins (600 + 350 = 950 > 600 + 250 = 850, > 300 + 250 = 550)
    let c3 = DiffPairCorridor::new(
        Nm::from_um(200),
        Nm::from_um(150),
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(250),
        Nm::from_um(350),
    );
    assert_eq!(c3.via_pitch, Nm::from_um(950));
}

#[test]
fn corridor_from_board_uses_effective_rules() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());
    let c = DiffPairCorridor::from_board(&board, &dp);
    assert_eq!(c.supertrace_width, Nm::from_um(550));
    assert_eq!(c.via_pitch, Nm::from_um(850));
    assert_eq!(c.supertrace_via_diameter, Nm::from_um(1450));
    assert_eq!(c.supertrace_via_drill, Nm::from_um(1150));
}

#[test]
fn dynamic_gather_distance_formula_and_caps() {
    let pitch = Nm::from_um(350);
    let margin = Nm::from_um(200);

    // perp_sep <= pitch -> excess = 0 -> pad_clear_margin
    assert_eq!(
        dynamic_gather_distance(Nm::from_um(300), pitch, margin, None),
        Nm::from_um(200)
    );
    // perp_sep = 1350 um -> excess = 1000 um -> 500 + 200 = 700 um
    assert_eq!(
        dynamic_gather_distance(Nm::from_um(1350), pitch, margin, None),
        Nm::from_um(700)
    );
    // Capped by max_uncoupled_length / 2 (1000 / 2 = 500 um < 700 um)
    assert_eq!(
        dynamic_gather_distance(Nm::from_um(1350), pitch, margin, Some(Nm::from_um(1000))),
        Nm::from_um(500)
    );
    // Capped by 6.0 mm default when max_uncoupled_length is None
    assert_eq!(
        dynamic_gather_distance(Nm::from_mm(20.0), pitch, margin, None),
        MAX_GATHER_DISTANCE
    );
    // Capped by 6.0 mm even when max_uncoupled_length / 2 > 6.0 mm
    assert_eq!(
        dynamic_gather_distance(Nm::from_mm(20.0), pitch, margin, Some(Nm::from_mm(20.0))),
        MAX_GATHER_DISTANCE
    );
}

// =========================================================================
// 2. Exact Integer Octilinear Dual-Track Expansion
// =========================================================================

fn assert_all_octilinear(expanded: &crate::diff_pair::ExpandedDiffPair, expected_width: Nm) {
    assert!(!expanded.tracks_p.is_empty());
    assert!(!expanded.tracks_n.is_empty());
    for t in expanded.tracks_p.iter().chain(expanded.tracks_n.iter()) {
        assert!(
            is_octilinear(t.start, t.end),
            "non-octilinear track: {:?} -> {:?}",
            t.start,
            t.end
        );
        assert_eq!(t.width, expected_width);
        assert_ne!(t.start, t.end);
    }
}

#[test]
fn expand_straight_orthogonal_and_diagonal_exact_gap_and_polarity() {
    let mut dp = make_test_dp();
    // Use an odd pitch (w=200_000, g=150_001 -> pitch=350_001) to test h_p / h_n split!
    dp.coupled_gap = Nm(150_001);
    let corridor = DiffPairCorridor::new(
        dp.trace_width,
        dp.coupled_gap,
        Nm::from_um(600),
        Nm::from_um(300),
        dp.via_gap,
        Nm::from_um(250),
        Nm::from_um(150),
    );

    let directions = [
        (Point::mm(5.0, 5.0), Point::mm(15.0, 5.0)),  // E
        (Point::mm(15.0, 5.0), Point::mm(5.0, 5.0)),  // W
        (Point::mm(5.0, 5.0), Point::mm(5.0, 15.0)),  // N
        (Point::mm(5.0, 15.0), Point::mm(5.0, 5.0)),  // S
        (Point::mm(5.0, 5.0), Point::mm(15.0, 15.0)), // NE
        (Point::mm(15.0, 15.0), Point::mm(5.0, 5.0)), // SW
        (Point::mm(15.0, 5.0), Point::mm(5.0, 15.0)), // NW
        (Point::mm(5.0, 15.0), Point::mm(15.0, 5.0)), // SE
    ];

    for (start, end) in directions {
        for polarity in [PairPolarity::PosLeft, PairPolarity::PosRight] {
            let run = CenterlineRun {
                layer: LayerId(0),
                points: vec![start, end],
            };
            let exp = expand_centerline_to_pair(&[run], &dp, &corridor, polarity, None)
                .expect("straight expansion must succeed");
            assert_all_octilinear(&exp, dp.trace_width);
            assert_eq!(exp.tracks_p.len(), 1);
            assert_eq!(exp.tracks_n.len(), 1);
            let center_dist = segment_to_segment_distance_nm(
                exp.tracks_p[0].segment(),
                exp.tracks_n[0].segment(),
            );
            let gap = center_dist - dp.trace_width.0 as f64;
            assert!(
                (gap - dp.coupled_gap.0 as f64).abs() <= 1.0,
                "gap error > 1 nm for {:?}->{:?} ({:?}): gap={gap}, expected={}",
                start,
                end,
                polarity,
                dp.coupled_gap.0
            );
        }
    }
}

#[test]
fn expand_45_90_and_mixed_turns_preserve_octilinearity_and_gap() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    // E -> NE -> N -> NW -> W (45° turns + 90° diagonal turn at NE->NW would also work)
    let run = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 5.0),
            Point::mm(10.0, 5.0),
            Point::mm(13.0, 8.0),
            Point::mm(13.0, 13.0),
            Point::mm(10.0, 16.0),
            Point::mm(5.0, 16.0),
        ],
    };
    let exp = expand_centerline_to_pair(&[run], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("mixed 45°/90° turns must expand cleanly");
    assert_all_octilinear(&exp, dp.trace_width);
    assert_eq!(exp.tracks_p.len(), 5);
    assert_eq!(exp.tracks_n.len(), 5);

    for (tp, tn) in exp.tracks_p.iter().zip(exp.tracks_n.iter()) {
        let gap =
            segment_to_segment_distance_nm(tp.segment(), tn.segment()) - dp.trace_width.0 as f64;
        assert!(
            (gap - dp.coupled_gap.0 as f64).abs() <= 1.0,
            "segment gap drift: {gap} vs {}",
            dp.coupled_gap.0
        );
    }

    // Direct 90° orthogonal turn (E -> N) and 90° diagonal turn (NE -> NW).
    let run_90 = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 5.0),
            Point::mm(10.0, 5.0),
            Point::mm(10.0, 10.0),
            Point::mm(13.0, 13.0),
            Point::mm(10.0, 16.0),
        ],
    };
    let exp_90 = expand_centerline_to_pair(&[run_90], &dp, &corridor, PairPolarity::PosRight, None)
        .expect("90° ortho + 90° diag turns must expand cleanly");
    assert_all_octilinear(&exp_90, dp.trace_width);
}

#[test]
fn expand_simplifies_sub_2h_tan225_0125mm_zigzag_and_trims_inner_corners() {
    // w = 0.25 mm, g = 0.20 mm -> h = 0.225 mm -> 2*h*tan(22.5°) = 0.1864 mm > 0.125 mm * sqrt(2) = 0.1768 mm
    let mut dp = make_test_dp();
    dp.trace_width = Nm::from_um(250);
    dp.coupled_gap = Nm::from_um(200);
    let corridor = DiffPairCorridor::new(
        dp.trace_width,
        dp.coupled_gap,
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(250),
        Nm::from_um(200),
    );

    // 1. Sub-2h*tan(22.5°) redundant triangular zig-zag on a 0.125 mm grid:
    //    E(5 mm) -> NE(0.125 mm) -> SE(0.125 mm) -> E(5 mm)
    let zigzag = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.125, 10.125),
            Point::mm(10.250, 10.0),
            Point::mm(15.0, 10.0),
        ],
    };
    let exp_zz = expand_centerline_to_pair(&[zigzag], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("0.125 mm zig-zag must simplify cleanly");
    assert_all_octilinear(&exp_zz, dp.trace_width);
    assert_eq!(
        exp_zz.tracks_p.len(),
        1,
        "redundant zig-zag should collapse to straight run"
    );
    assert_eq!(exp_zz.tracks_n.len(), 1);

    // 2. Short 0.125 mm 45° chamfer inside a 90° turn (E -> NE(0.125) -> N):
    //    Inner leg (P, PosLeft) collapses its NE chamfer and trims to an exact 90° corner;
    //    Outer leg (N) keeps the 3-segment 45° chamfer!
    let tight_corner = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.125, 10.125),
            Point::mm(10.125, 15.0),
        ],
    };
    let exp_tc =
        expand_centerline_to_pair(&[tight_corner], &dp, &corridor, PairPolarity::PosLeft, None)
            .expect("collapsed inner corner must trim cleanly");
    assert_all_octilinear(&exp_tc, dp.trace_width);
    assert_eq!(
        exp_tc.tracks_p.len(),
        2,
        "inner leg trims collapsed 45° chamfer to 90°"
    );
    assert_eq!(exp_tc.tracks_n.len(), 3, "outer leg preserves 45° chamfer");
}

#[test]
fn expand_rejects_hairpins_and_invalid_inputs() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    // Empty centerline
    assert_eq!(
        expand_centerline_to_pair(&[], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::EmptyCenterline)
    );

    // Non-octilinear segment
    let non_oct = CenterlineRun {
        layer: LayerId(0),
        points: vec![Point::mm(0.0, 0.0), Point::mm(3.0, 1.0)],
    };
    assert!(matches!(
        expand_centerline_to_pair(&[non_oct], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::NonOctilinearSegment { .. })
    ));

    // Immediate 180° foldback
    let foldback = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 5.0),
            Point::mm(10.0, 5.0),
            Point::mm(6.0, 5.0),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[foldback], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // Tight U-turn hairpin (N leg is 0.1 mm < pitch 0.35 mm)
    let hairpin = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 5.0),
            Point::mm(15.0, 5.0),
            Point::mm(15.0, 5.1),
            Point::mm(5.0, 5.1),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[hairpin], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // Disconnected via transition
    let disc = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 5.0), Point::mm(10.0, 5.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(11.0, 5.0), Point::mm(15.0, 5.0)],
        },
    ];
    assert!(matches!(
        expand_centerline_to_pair(&disc, &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::DisconnectedViaTransition { .. })
    ));
}

#[test]
fn expand_matched_via_pair_orthogonal_and_diagonal_zero_skew() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    // 1. Orthogonal straight-through via transition (East on L0 -> Via -> East on L1)
    let runs_ortho = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 10.0), Point::mm(15.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 10.0), Point::mm(25.0, 10.0)],
        },
    ];
    let exp_ortho = expand_centerline_to_pair(
        &runs_ortho,
        &dp,
        &corridor,
        PairPolarity::PosLeft,
        Some((LayerId(0), LayerId(1))),
    )
    .expect("ortho matched via pair must expand");
    assert_all_octilinear(&exp_ortho, dp.trace_width);
    assert_eq!(exp_ortho.vias_p.len(), 1);
    assert_eq!(exp_ortho.vias_n.len(), 1);
    let vp = &exp_ortho.vias_p[0];
    let vn = &exp_ortho.vias_n[0];
    assert_eq!(
        vp.position.distance_nm(vn.position),
        corridor.via_pitch.0 as f64
    );

    let len_p: f64 = exp_ortho.tracks_p.iter().map(Track::length_nm).sum();
    let len_n: f64 = exp_ortho.tracks_n.iter().map(Track::length_nm).sum();
    assert!(
        (len_p - len_n).abs() <= 1.0,
        "orthogonal matched via pair must introduce 0 skew: len_p={len_p}, len_n={len_n}"
    );

    // Legality check on clean board must pass!
    let net_index = NetClearanceIndex::new(&board);
    assert_eq!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &exp_ortho,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Ok(())
    );

    // 2. Diagonal straight-through via transition (NE on L0 -> Via -> NE on L1)
    let runs_diag = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 5.0), Point::mm(15.0, 15.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 15.0), Point::mm(25.0, 25.0)],
        },
    ];
    let exp_diag = expand_centerline_to_pair(
        &runs_diag,
        &dp,
        &corridor,
        PairPolarity::PosLeft,
        Some((LayerId(0), LayerId(1))),
    )
    .expect("diagonal matched via pair must expand");
    assert_all_octilinear(&exp_diag, dp.trace_width);
    assert_eq!(exp_diag.vias_p.len(), 1);
    assert_eq!(exp_diag.vias_n.len(), 1);
    let diag_via_dist = exp_diag.vias_p[0]
        .position
        .distance_nm(exp_diag.vias_n[0].position);
    assert!(
        diag_via_dist >= corridor.via_pitch.0 as f64 - 0.001,
        "diagonal via pitch too small: {diag_via_dist} < {}",
        corridor.via_pitch.0
    );
    let dlen_p: f64 = exp_diag.tracks_p.iter().map(Track::length_nm).sum();
    let dlen_n: f64 = exp_diag.tracks_n.iter().map(Track::length_nm).sum();
    assert!(
        (dlen_p - dlen_n).abs() <= 1e-6,
        "diagonal matched via pair must introduce 0 skew: dlen_p={dlen_p}, dlen_n={dlen_n}"
    );
    assert_eq!(
        verify_expanded_pair_legality(&board, &net_index, &exp_diag, &[], &[], LegalityMargin::DRC),
        Ok(())
    );
}

#[test]
fn verify_expanded_pair_legality_catches_static_and_locked_obstacles() {
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    let run = CenterlineRun {
        layer: LayerId(0),
        points: vec![Point::mm(5.0, 10.0), Point::mm(15.0, 10.0)],
    };
    let exp = expand_centerline_to_pair(&[run], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("expand");

    // TrackKeepout
    let ko_rect = Rect::from_mm(9.0, 9.0, 11.0, 11.0);
    board.keepouts.push(Keepout {
        name: "ko1".to_string(),
        rect: ko_rect,
        polygon: Some(Polygon::from_rect(ko_rect)),
        layers: LayerSet::Single(LayerId(0)),
        restrictions: KeepoutRestrictions::ALL,
    });
    let net_index = NetClearanceIndex::new(&board);
    assert!(matches!(
        verify_expanded_pair_legality(&board, &net_index, &exp, &[], &[], LegalityMargin::DRC),
        Err(PairLegalityViolation::TrackKeepout { .. })
    ));
    board.keepouts.clear();

    // TrackPad
    board.pads.push(make_smd_pad(
        PadId(1),
        Some(NetId(3)),
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_um(500),
        },
        LayerId(0),
    ));
    assert!(matches!(
        verify_expanded_pair_legality(&board, &net_index, &exp, &[], &[], LegalityMargin::DRC),
        Err(PairLegalityViolation::TrackPad { .. })
    ));
    board.pads.clear();

    // TrackCopperGraphic
    board.copper_graphics.push(CopperGraphic::segment(
        LayerId(0),
        Point::mm(10.0, 9.0),
        Point::mm(10.0, 11.0),
        Nm::from_um(200),
    ));
    assert!(matches!(
        verify_expanded_pair_legality(&board, &net_index, &exp, &[], &[], LegalityMargin::DRC),
        Err(PairLegalityViolation::TrackCopperGraphic { .. })
    ));
    board.copper_graphics.clear();

    // Locked track conflict
    let locked_track = Track {
        net: NetId(3),
        layer: LayerId(0),
        start: Point::mm(10.0, 9.0),
        end: Point::mm(10.0, 11.0),
        width: Nm::from_um(200),
    };
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &exp,
            &[locked_track],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::TrackTrack { .. })
    ));

    // Locked via conflict
    let locked_via = Via::standard(
        NetId(3),
        Point::mm(10.0, 10.0),
        Nm::from_um(600),
        Nm::from_um(300),
        LayerId(0),
        LayerId(1),
    );
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &exp,
            &[],
            &[locked_via],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::TrackVia { .. })
    ));

    // TrackBoardEdge
    let near_edge_run = CenterlineRun {
        layer: LayerId(0),
        points: vec![Point::mm(5.0, 0.2), Point::mm(15.0, 0.2)],
    };
    let near_edge_exp = expand_centerline_to_pair(
        &[near_edge_run],
        &dp,
        &corridor,
        PairPolarity::PosLeft,
        None,
    )
    .expect("expand near edge");
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &near_edge_exp,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::TrackBoardEdge { .. })
    ));
}

// =========================================================================
// 3. Deterministic Multi-Pad Decomposition
// =========================================================================

fn smd_pad_with_id(id: u32, net: NetId, x_mm: f64, y_mm: f64, refdes: &str, num: &str) -> Pad {
    let mut pad = make_smd_pad(
        PadId(id),
        Some(net),
        Point::mm(x_mm, y_mm),
        PadShape::Rect {
            width: Nm::from_um(400),
            height: Nm::from_um(800),
        },
        LayerId(0),
    );
    pad.identity = Some(PadIdentity {
        refdes: refdes.to_string(),
        number: num.to_string(),
        dnp_or_board_only: false,
    });
    pad
}

#[test]
fn decompose_simple_two_pin_pair() {
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());
    board
        .pads
        .push(smd_pad_with_id(1, dp.pos, 5.0, 5.0, "U1", "1"));
    board
        .pads
        .push(smd_pad_with_id(2, dp.neg, 5.0, 6.0, "U1", "2"));
    board
        .pads
        .push(smd_pad_with_id(3, dp.pos, 25.0, 5.0, "U2", "1"));
    board
        .pads
        .push(smd_pad_with_id(4, dp.neg, 25.0, 6.0, "U2", "2"));

    let dec = decompose_diff_pair_pads(&board, &dp);
    assert_eq!(dec.clusters.len(), 2);
    assert_eq!(dec.mst_edges.len(), 1);
    assert!(dec.tail_pads_p.is_empty());
    assert!(dec.tail_pads_n.is_empty());
    assert!(dec.clusters[0].local_bridge_pads_p.is_empty());
    assert!(dec.clusters[0].local_bridge_pads_n.is_empty());
}

#[test]
fn decompose_micropetal_uno_r3_usb_conn_topology() {
    // Mirrors micropetal_uno_r3 USB_CONN:
    // - J2 (interleaved USB-C): J2.A6/J2.B6 (pos), J2.A7/J2.B7 (neg) within <= 2.0 mm -> 1 canonical cluster + 1 bridge per leg
    // - U5 (pass-through ESD): U5.1/U5.3 on left (x=15.0) and U5.6/U5.4 on right (x=17.6, > 2.0 mm) -> 2 distinct clusters
    // - R17.1 (pos) & R16.1 (neg): cross-footprint series resistors within <= 6.0 mm -> 1 coupled cluster
    // - R1.1 (pos only): single-sided pull-up resistor -> tail_pads_p
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());

    // J2 interleaved USB-C pads (0.5 mm pitch)
    board
        .pads
        .push(smd_pad_with_id(1, dp.pos, 5.0, 10.0, "J2", "A6")); // idx 0
    board
        .pads
        .push(smd_pad_with_id(2, dp.neg, 5.0, 10.5, "J2", "A7")); // idx 1
    board
        .pads
        .push(smd_pad_with_id(3, dp.pos, 5.0, 11.0, "J2", "B6")); // idx 2
    board
        .pads
        .push(smd_pad_with_id(4, dp.neg, 5.0, 11.5, "J2", "B7")); // idx 3

    // U5 pass-through ESD (left side x=15.0, right side x=17.6 -> midpoint sep 2.6 mm > 2.0 mm)
    board
        .pads
        .push(smd_pad_with_id(5, dp.pos, 15.0, 10.0, "U5", "1")); // idx 4
    board
        .pads
        .push(smd_pad_with_id(6, dp.neg, 15.0, 11.9, "U5", "3")); // idx 5
    board
        .pads
        .push(smd_pad_with_id(7, dp.pos, 17.6, 10.0, "U5", "6")); // idx 6
    board
        .pads
        .push(smd_pad_with_id(8, dp.neg, 17.6, 11.9, "U5", "4")); // idx 7

    // R17 / R16 cross-footprint series resistors (1.2 mm apart <= 6.0 mm)
    board
        .pads
        .push(smd_pad_with_id(9, dp.pos, 25.0, 10.0, "R17", "1")); // idx 8
    board
        .pads
        .push(smd_pad_with_id(10, dp.neg, 25.0, 11.2, "R16", "1")); // idx 9

    // R1 single-sided pull-up on pos only
    board
        .pads
        .push(smd_pad_with_id(11, dp.pos, 32.0, 15.0, "R1", "1")); // idx 10

    let dec = decompose_diff_pair_pads(&board, &dp);

    // 4 canonical clusters: J2 (collapsed), U5-left, U5-right, R17/R16
    assert_eq!(dec.clusters.len(), 4);
    assert_eq!(dec.mst_edges.len(), 3);

    // J2 cluster collapsed B6/B7 into local bridges
    assert_eq!(dec.clusters[0].pad_p_idx, 0);
    assert_eq!(dec.clusters[0].pad_n_idx, 1);
    assert_eq!(dec.clusters[0].local_bridge_pads_p, vec![2]);
    assert_eq!(dec.clusters[0].local_bridge_pads_n, vec![3]);

    // U5 opposite-side pass-through preserved as 2 distinct clusters
    assert_eq!(dec.clusters[1].pad_p_idx, 4);
    assert_eq!(dec.clusters[1].pad_n_idx, 5);
    assert_eq!(dec.clusters[2].pad_p_idx, 6);
    assert_eq!(dec.clusters[2].pad_n_idx, 7);

    // Cross-footprint R17/R16 paired
    assert_eq!(dec.clusters[3].pad_p_idx, 8);
    assert_eq!(dec.clusters[3].pad_n_idx, 9);

    // Single-sided R1.1 classified as tail on pos
    assert_eq!(dec.tail_pads_p, vec![10]);
    assert!(dec.tail_pads_n.is_empty());
}

// =========================================================================
// 4. Shared Parallel Coupled-Run Matcher
// =========================================================================

#[test]
fn coupled_run_matcher_split_segments_antiparallel_and_virtual_centerline() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());

    // 1 long P segment (10 mm) at y = 10.175 mm;
    // 2 collinear N segments (4 mm + 6 mm, second one antiparallel!) at y = 9.825 mm -> gap = 150 um exact.
    let tracks = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.175),
            end: Point::mm(15.0, 10.175),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 9.825),
            end: Point::mm(9.0, 9.825),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(15.0, 9.825),
            end: Point::mm(9.0, 9.825),
            width: Nm::from_um(200),
        },
    ];

    let analysis = match_coupled_runs(&board, &dp, &tracks, &[]);
    assert_eq!(analysis.runs.len(), 2);
    assert!(analysis.runs.iter().all(|r| r.within_gap_bounds));

    // Exact virtual centerline reconstruction (even for antiparallel segment!)
    assert_eq!(
        analysis.runs[0].virtual_centerline,
        Segment::new(Point::mm(5.0, 10.0), Point::mm(9.0, 10.0))
    );
    assert_eq!(
        analysis.runs[1].virtual_centerline,
        Segment::new(Point::mm(9.0, 10.0), Point::mm(15.0, 10.0))
    );

    // No double counting: coupled length == 10 mm, uncoupled == 0, coupling_pct == 100%
    let coupled = *analysis.coupled_length_by_layer.get(&LayerId(0)).unwrap();
    assert!((coupled - 10_000_000.0).abs() <= 1.0);
    assert!(analysis.uncoupled_length_nm(&LayerSet::All) <= 1.0);
    assert!((analysis.coupling_pct().unwrap() - 100.0).abs() <= 1e-6);
}

#[test]
fn coupled_run_matcher_line_of_sight_blocked_by_foreign_obstacles() {
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());

    let p_track = Track {
        net: dp.pos,
        layer: LayerId(0),
        start: Point::mm(5.0, 10.5),
        end: Point::mm(15.0, 10.5),
        width: Nm::from_um(200),
    };
    let n_track = Track {
        net: dp.neg,
        layer: LayerId(0),
        start: Point::mm(5.0, 9.5),
        end: Point::mm(15.0, 9.5),
        width: Nm::from_um(200),
    };

    // Baseline: clear line-of-sight -> 1 matched run (gap = 800 um, out of bounds, but visible)
    let clear = match_coupled_runs(&board, &dp, &[p_track.clone(), n_track.clone()], &[]);
    assert_eq!(clear.runs.len(), 1);

    // 1. Blocked by foreign track crossing the corridor
    let blocker_track = Track {
        net: NetId(3),
        layer: LayerId(0),
        start: Point::mm(10.0, 9.0),
        end: Point::mm(10.0, 11.0),
        width: Nm::from_um(200),
    };
    let blocked_tr = match_coupled_runs(
        &board,
        &dp,
        &[p_track.clone(), n_track.clone(), blocker_track],
        &[],
    );
    assert!(blocked_tr.runs.is_empty());

    // 2. Blocked by foreign via inside corridor
    let blocker_via = Via::standard(
        NetId(3),
        Point::mm(10.0, 10.0),
        Nm::from_um(600),
        Nm::from_um(300),
        LayerId(0),
        LayerId(1),
    );
    let blocked_via = match_coupled_runs(
        &board,
        &dp,
        &[p_track.clone(), n_track.clone()],
        &[blocker_via],
    );
    assert!(blocked_via.runs.is_empty());

    // 3. Blocked by foreign SMD pad inside corridor
    board.pads.push(make_smd_pad(
        PadId(1),
        Some(NetId(3)),
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        LayerId(0),
    ));
    let blocked_pad = match_coupled_runs(&board, &dp, &[p_track.clone(), n_track.clone()], &[]);
    assert!(blocked_pad.runs.is_empty());
    board.pads.clear();

    // 4. Blocked by netless copper graphic inside corridor
    board.copper_graphics.push(CopperGraphic::segment(
        LayerId(0),
        Point::mm(10.0, 9.8),
        Point::mm(10.0, 10.2),
        Nm::from_um(150),
    ));
    let blocked_cg = match_coupled_runs(&board, &dp, &[p_track, n_track], &[]);
    assert!(blocked_cg.runs.is_empty());
}

#[test]
fn coupled_run_matcher_picks_nearest_opposite_leg_partner() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());

    // P at y = 10.175, near N at y = 9.825 (gap 150 um), far N at y = 8.0 (gap 1975 um)
    let tracks = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.175),
            end: Point::mm(15.0, 10.175),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 9.825),
            end: Point::mm(15.0, 9.825),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 8.0),
            end: Point::mm(15.0, 8.0),
            width: Nm::from_um(200),
        },
    ];
    let analysis = match_coupled_runs(&board, &dp, &tracks, &[]);
    assert_eq!(analysis.runs.len(), 1);
    assert_eq!(analysis.runs[0].track_p_idx, 0);
    assert_eq!(analysis.runs[0].track_n_idx, 1);
}

#[test]
fn active_coupled_gap_bounds_target_only_and_hard_rules() {
    let mut dp = make_test_dp();
    let board = make_basic_board(dp.clone());

    // Target-only: coupled_gap = 150 um -> tol = max(50 um, 37.5 um) = 50 um
    assert_eq!(target_only_gap_tolerance(Nm::from_um(150)), Nm::from_um(50));
    assert_eq!(
        target_only_gap_tolerance(Nm::from_um(400)),
        Nm::from_um(100)
    );

    let b0 = active_coupled_gap_bounds(&board, &dp, LayerId(0));
    // intra_clr = 150 um (from dp.intra_pair_clearance), max(150, 150 - 50) = 150 um
    assert_eq!(b0.min_nm, 150_000.0);
    assert_eq!(b0.max_nm, 200_000.0);
    assert!(!b0.has_hard_min);
    assert!(!b0.has_hard_max);
    assert!(b0.is_within_coupling_bounds(150_000.0 - DRC_GAP_EPSILON_NM));
    assert!(b0.violates_min(150_000.0 - DRC_GAP_EPSILON_NM - 1.0));
    assert!(b0.is_within_coupling_bounds(200_000.0 + DRC_GAP_EPSILON_NM));
    assert!(b0.violates_max(200_000.0 + DRC_GAP_EPSILON_NM + 1.0));

    // Min-only hard gap rule + uncoupled rule + ignored rule
    dp.gap_rules.push(DiffPairGapRule {
        name: "min_only".to_string(),
        layers: LayerSet::Single(LayerId(0)),
        min: Some(Nm::from_um(140)),
        opt: Some(Nm::from_um(150)),
        max: None,
        severity: RuleSeverity::Error,
    });
    dp.gap_rules.push(DiffPairGapRule {
        name: "ignored".to_string(),
        layers: LayerSet::All,
        min: Some(Nm::from_um(500)),
        opt: None,
        max: Some(Nm::from_um(100)),
        severity: RuleSeverity::Ignore,
    });
    dp.uncoupled_rules.push(DiffPairUncoupledRule {
        name: "uncoupled".to_string(),
        layers: LayerSet::Single(LayerId(0)),
        max: Nm::from_mm(5.0),
        severity: RuleSeverity::Error,
    });
    let board2 = make_basic_board(dp.clone());
    let b1: CoupledGapBounds = active_coupled_gap_bounds(&board2, &dp, LayerId(0));
    assert_eq!(b1.min_nm, 140_000.0);
    assert_eq!(b1.max_nm, 200_000.0); // target-only upper fallback
    assert!(b1.has_hard_min);
    assert!(!b1.has_hard_max);
    assert!(b1.has_uncoupled_rule);
}

// =========================================================================
// 5. Additional Edge-Case & Mutation-Killing Tests
// =========================================================================

#[test]
fn expand_all_eight_directions_in_turns_and_odd_parity_trim_and_self_intersection() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    // 1. Octagonal open loop exercising ALL 8 directions (E, NE, N, NW, W, SW, S, SE) in turns.
    let oct_run = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(10.0, 5.0),
            Point::mm(16.0, 5.0),  // E
            Point::mm(19.0, 8.0),  // NE
            Point::mm(19.0, 14.0), // N
            Point::mm(16.0, 17.0), // NW
            Point::mm(10.0, 17.0), // W
            Point::mm(7.0, 14.0),  // SW
            Point::mm(7.0, 8.0),   // S
            Point::mm(9.0, 6.0),   // SE
        ],
    };
    let exp = expand_centerline_to_pair(&[oct_run], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("8-dir octagonal path must expand");
    assert_all_octilinear(&exp, dp.trace_width);
    assert_eq!(exp.tracks_p.len(), 8);
    assert_eq!(exp.tracks_n.len(), 8);
    for (tp, tn) in exp.tracks_p.iter().zip(exp.tracks_n.iter()) {
        let gap =
            segment_to_segment_distance_nm(tp.segment(), tn.segment()) - dp.trace_width.0 as f64;
        assert!((gap - dp.coupled_gap.0 as f64).abs() <= 1.0);
    }
    // Check exact start/end positions to verify SW/S/SE line offsets & signs!
    assert_eq!(exp.tracks_p[0].start, Point::nm(10_000_000, 5_175_000));
    assert_eq!(exp.tracks_n[0].start, Point::nm(10_000_000, 4_825_000));
    // S segment (index 6): P is on left (+X = 7.175 mm), N is on right (-X = 6.825 mm).
    assert_eq!(exp.tracks_p[6].start.x, Nm(7_175_000));
    assert_eq!(exp.tracks_n[6].start.x, Nm(6_825_000));

    // 2. Odd-parity Slash ∩ Backslash and Backslash ∩ Slash after collapsing an odd-length ortho segment:
    //    NE -> N(50_001 nm, odd!) -> NW (inner N collapses -> Slash ∩ Backslash with odd parity!)
    let odd_s_b = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::nm(5_000_000, 5_000_000),
            Point::nm(10_000_000, 10_000_000), // NE (Slash)
            Point::nm(10_000_000, 10_050_001), // N (odd 50_001 nm, collapses on inner leg!)
            Point::nm(5_000_000, 15_050_001),  // NW (Backslash)
        ],
    };
    let exp_sb = expand_centerline_to_pair(&[odd_s_b], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("odd-parity Slash∩Backslash trim must succeed");
    assert_all_octilinear(&exp_sb, dp.trace_width);
    assert_eq!(exp_sb.tracks_p.len(), 2);

    //    NW -> N(50_001 nm, odd!) -> NE (Backslash ∩ Slash with odd parity!)
    let odd_b_s = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::nm(15_000_000, 5_000_000),
            Point::nm(10_000_000, 10_000_000), // NW (Backslash)
            Point::nm(10_000_000, 10_050_001), // N (odd 50_001 nm, collapses on inner leg N!)
            Point::nm(15_000_000, 15_050_001), // NE (Slash)
        ],
    };
    let exp_bs = expand_centerline_to_pair(&[odd_b_s], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("odd-parity Backslash∩Slash trim must succeed");
    assert_all_octilinear(&exp_bs, dp.trace_width);
    assert_eq!(exp_bs.tracks_n.len(), 2);

    // 3. Right-hand sub-threshold zig-zag (t1 == -1, t2 == +2) simplifies; larger zig-zag does NOT.
    let mut dp2 = make_test_dp();
    dp2.trace_width = Nm::from_um(250);
    dp2.coupled_gap = Nm::from_um(200);
    let c2 = DiffPairCorridor::new(
        dp2.trace_width,
        dp2.coupled_gap,
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(250),
        Nm::from_um(200),
    );
    let right_zz = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.125, 9.875), // SE (-45°)
            Point::mm(10.250, 10.0),  // NE (+90° from SE)
            Point::mm(15.0, 10.0),
        ],
    };
    let exp_rzz = expand_centerline_to_pair(&[right_zz], &dp2, &c2, PairPolarity::PosLeft, None)
        .expect("right-hand zig-zag simplifies");
    assert_eq!(exp_rzz.tracks_p.len(), 1);

    let big_zz = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(11.0, 11.0), // 1.414 mm >> 0.186 mm -> NOT simplified
            Point::mm(12.0, 10.0),
            Point::mm(17.0, 10.0),
        ],
    };
    let exp_big = expand_centerline_to_pair(&[big_zz], &dp2, &c2, PairPolarity::PosLeft, None)
        .expect("large bump stays intact");
    assert_eq!(exp_big.tracks_p.len(), 4);

    // 4. Crossing loop (self-intersection of non-adjacent segments) -> Err(SelfIntersection)
    let crossing = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(15.0, 10.0),
            Point::mm(15.0, 14.0),
            Point::mm(10.0, 14.0),
            Point::mm(10.0, 6.0),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[crossing], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 5. Endpoint segment too short (reverses at portal) -> Err(SelfIntersection)
    let short_start = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::nm(10_000_000, 10_000_000),
            Point::nm(10_050_000, 10_000_000), // 50 um < h = 175 um
            Point::nm(10_050_000, 15_000_000),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[short_start], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );
}

#[test]
fn expand_via_transitions_heading_change_short_flare_and_zero_flare() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    // 1. Heading-change via transition (E on L0 -> Via -> N on L1) exercises octilinear_bridge.
    let turn_via = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 10.0), Point::mm(15.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 10.0), Point::mm(15.0, 20.0)],
        },
    ];
    let exp_turn =
        expand_centerline_to_pair(&turn_via, &dp, &corridor, PairPolarity::PosLeft, None)
            .expect("heading-change via transition must succeed");
    assert_all_octilinear(&exp_turn, dp.trace_width);
    assert_eq!(exp_turn.vias_p.len(), 1);
    assert_eq!(exp_turn.vias_n.len(), 1);
    // Verify continuity from via to outgoing run end on L1.
    let l1_p: Vec<&Track> = exp_turn
        .tracks_p
        .iter()
        .filter(|t| t.layer == LayerId(1))
        .collect();
    assert_eq!(l1_p.first().unwrap().start, exp_turn.vias_p[0].position);
    assert_eq!(l1_p.last().unwrap().end, Point::nm(14_825_000, 20_000_000));

    // 2. Incoming run too short for via flare -> Err(SelfIntersection)
    let short_in = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(14.9, 10.0), Point::mm(15.0, 10.0)], // 100 um < flare 250 um
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 10.0), Point::mm(25.0, 10.0)],
        },
    ];
    assert_eq!(
        expand_centerline_to_pair(&short_in, &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 3. Outgoing run too short for via taper -> Err(SelfIntersection)
    let short_out = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 10.0), Point::mm(15.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 10.0), Point::mm(15.1, 10.0)], // 100 um < flare 250 um
        },
    ];
    assert_eq!(
        expand_centerline_to_pair(&short_out, &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 4. Zero-flare via (via_pitch == pitch) on both ortho and diag.
    let zero_flare_corridor = DiffPairCorridor::new(
        Nm::from_um(200),
        Nm::from_um(150),
        Nm::from_um(250),
        Nm::from_um(100),
        Nm::from_um(100),
        Nm::from_um(100),
        Nm::from_um(100),
    );
    assert_eq!(zero_flare_corridor.via_pitch, zero_flare_corridor.pitch);
    let ortho_zf = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 5.0), Point::mm(10.0, 5.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(10.0, 5.0), Point::mm(15.0, 5.0)],
        },
    ];
    let exp_zf = expand_centerline_to_pair(
        &ortho_zf,
        &dp,
        &zero_flare_corridor,
        PairPolarity::PosLeft,
        None,
    )
    .expect("zero-flare ortho via must succeed");
    assert_all_octilinear(&exp_zf, zero_flare_corridor.trace_width);
    assert_eq!(exp_zf.tracks_p.len(), 2);
}

#[test]
fn verify_expanded_pair_legality_edge_margins_and_all_via_violations() {
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());
    let net_index = NetClearanceIndex::new(&board);

    // Track copper-edge margin: y = 0.55 mm (> 0.50 mm edge_clearance) with half_w = 0.10 mm -> 0.45 mm < 0.50 mm!
    let edge_track = crate::diff_pair::ExpandedDiffPair {
        tracks_p: vec![Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 0.55),
            end: Point::mm(15.0, 0.55),
            width: Nm::from_um(200),
        }],
        tracks_n: vec![],
        vias_p: vec![],
        vias_n: vec![],
    };
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &edge_track,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::TrackBoardEdge { .. })
    ));

    // ViaBoardEdge on single-leg vias_p (y = 0.70 mm, r = 0.30 mm -> 0.40 mm < 0.50 mm; 0.70 + 0.30 = 1.0 > 0.50!)
    let edge_via_p = crate::diff_pair::ExpandedDiffPair {
        tracks_p: vec![],
        tracks_n: vec![],
        vias_p: vec![Via::standard(
            dp.pos,
            Point::mm(10.0, 0.70),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId(0),
            LayerId(1),
        )],
        vias_n: vec![],
    };
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &edge_via_p,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::ViaBoardEdge { .. })
    ));

    // Single-leg vias_n only -> ViaKeepout
    let ko_rect = Rect::from_mm(9.0, 9.0, 11.0, 11.0);
    board.keepouts.push(Keepout {
        name: "ko_via".to_string(),
        rect: ko_rect,
        polygon: Some(Polygon::from_rect(ko_rect)),
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions::ALL,
    });
    let via_n_only = crate::diff_pair::ExpandedDiffPair {
        tracks_p: vec![],
        tracks_n: vec![],
        vias_p: vec![],
        vias_n: vec![Via::standard(
            dp.neg,
            Point::mm(10.0, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId(0),
            LayerId(1),
        )],
    };
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &via_n_only,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::ViaKeepout { .. })
    ));
    board.keepouts.clear();

    // ViaPad (foreign pad)
    board.pads.push(make_smd_pad(
        PadId(1),
        Some(NetId(3)),
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_um(500),
        },
        LayerId(0),
    ));
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &via_n_only,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::ViaPad { .. })
    ));
    // ViaPad (same-net non-thermal SMD via-in-pad disallowed)
    board.pads[0].net = Some(dp.neg);
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &via_n_only,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::ViaPad { .. })
    ));
    board.pads.clear();

    // ViaCopperGraphic
    board.copper_graphics.push(CopperGraphic::segment(
        LayerId(0),
        Point::mm(9.0, 10.0),
        Point::mm(11.0, 10.0),
        Nm::from_um(200),
    ));
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &via_n_only,
            &[],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::ViaCopperGraphic { .. })
    ));
    board.copper_graphics.clear();

    // ViaTrack (locked track)
    let lt = Track {
        net: NetId(3),
        layer: LayerId(0),
        start: Point::mm(9.0, 10.0),
        end: Point::mm(11.0, 10.0),
        width: Nm::from_um(200),
    };
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &via_n_only,
            &[lt],
            &[],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::ViaTrack { .. })
    ));

    // ViaVia (locked via)
    let lv = Via::standard(
        NetId(3),
        Point::mm(10.2, 10.0),
        Nm::from_um(600),
        Nm::from_um(300),
        LayerId(0),
        LayerId(1),
    );
    assert!(matches!(
        verify_expanded_pair_legality(
            &board,
            &net_index,
            &via_n_only,
            &[],
            &[lv],
            LegalityMargin::DRC
        ),
        Err(PairLegalityViolation::ViaVia { .. })
    ));
}

#[test]
fn decompose_cross_footprint_competing_pads_leaves_extra_as_tail() {
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());
    // Two cross-footprint pos pads competing for one neg pad within 6.0 mm.
    board
        .pads
        .push(smd_pad_with_id(1, dp.pos, 5.0, 10.0, "R1", "1"));
    board
        .pads
        .push(smd_pad_with_id(2, dp.pos, 5.0, 12.0, "R2", "1"));
    board
        .pads
        .push(smd_pad_with_id(3, dp.neg, 5.0, 10.8, "R3", "1"));

    let dec = decompose_diff_pair_pads(&board, &dp);
    assert_eq!(dec.clusters.len(), 1);
    assert_eq!(dec.clusters[0].pad_p_idx, 0);
    assert_eq!(dec.clusters[0].pad_n_idx, 2);
    assert_eq!(dec.tail_pads_p, vec![1]);
    assert!(dec.tail_pads_n.is_empty());
}

#[test]
fn coupled_run_matcher_diagonal_vertical_partial_overlap_and_angle_threshold() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());

    // 1. Diagonal 45° partial overlap + uncoupled remainder (tests uy, vy, uncoupled_length_nm, coupling_pct).
    //    P: shifted (-123_744, +123_744) from y=x; N: shifted (+123_743, -123_743) from y=x -> gap = 150 um exact,
    //    virtual centerline lies on y = x from (7, 7) to (13, 13)!
    let tracks_diag = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::nm(4_876_256, 5_123_744),
            end: Point::nm(14_876_256, 15_123_744),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::nm(7_123_743, 6_876_257),
            end: Point::nm(13_123_743, 12_876_257),
            width: Nm::from_um(200),
        },
    ];
    let diag = match_coupled_runs(&board, &dp, &tracks_diag, &[]);
    assert_eq!(diag.runs.len(), 1);
    assert!(diag.runs[0].within_gap_bounds);
    assert!((diag.runs[0].gap_nm - 150_000.0).abs() <= 2.0);
    // Virtual centerline should lie along y = x from ~(7, 7) to ~(13, 13)!
    assert!((diag.runs[0].virtual_centerline.start.x.0 - 7_000_000).abs() <= 2);
    assert!((diag.runs[0].virtual_centerline.start.y.0 - 7_000_000).abs() <= 2);
    assert!((diag.runs[0].virtual_centerline.end.x.0 - 13_000_000).abs() <= 2);
    assert!((diag.runs[0].virtual_centerline.end.y.0 - 13_000_000).abs() <= 2);
    // 60% coupled, 40% uncoupled (4 * sqrt(2) mm = 5_656_854 nm)
    let uncoupled = diag.uncoupled_length_nm(&LayerSet::All);
    assert!((uncoupled - 4_000_000.0 * std::f64::consts::SQRT_2).abs() <= 10.0);
    let pct = diag.coupling_pct().unwrap();
    assert!((pct - 60.0).abs() <= 0.01);

    // 2. Vertical antiparallel run + non-parallel (~5°) rejected + single-leg returns coupling_pct == None.
    let tracks_vert = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(10.175, 5.0),
            end: Point::mm(10.175, 15.0),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(9.825, 15.0),
            end: Point::mm(9.825, 5.0),
            width: Nm::from_um(200),
        },
    ];
    let vert = match_coupled_runs(&board, &dp, &tracks_vert, &[]);
    assert_eq!(vert.runs.len(), 1);
    assert_eq!(
        vert.runs[0].virtual_centerline,
        Segment::new(Point::mm(10.0, 5.0), Point::mm(10.0, 15.0))
    );

    let single_leg = match_coupled_runs(&board, &dp, &tracks_vert[..1], &[]);
    assert_eq!(single_leg.coupling_pct(), None);

    // Non-parallel (~5° off: cos(5°) = 0.996 < 0.999) must not match.
    let tracks_angled = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.0),
            end: Point::mm(15.0, 10.0),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 9.65),
            end: Point::mm(15.0, 8.75),
            width: Nm::from_um(200),
        },
    ];
    assert!(
        match_coupled_runs(&board, &dp, &tracks_angled, &[])
            .runs
            .is_empty()
    );

    // 3. Bounds negative assertions + ignored/other-layer uncoupled rules.
    let mut dp_rules = make_test_dp();
    dp_rules.uncoupled_rules.push(DiffPairUncoupledRule {
        name: "ignored".to_string(),
        layers: LayerSet::All,
        max: Nm::from_mm(1.0),
        severity: RuleSeverity::Ignore,
    });
    dp_rules.uncoupled_rules.push(DiffPairUncoupledRule {
        name: "l1_only".to_string(),
        layers: LayerSet::Single(LayerId(1)),
        max: Nm::from_mm(1.0),
        severity: RuleSeverity::Error,
    });
    let b_rules = make_basic_board(dp_rules.clone());
    let bounds_l0 = active_coupled_gap_bounds(&b_rules, &dp_rules, LayerId(0));
    assert!(!bounds_l0.has_uncoupled_rule);
    assert!(!bounds_l0.is_within_coupling_bounds(bounds_l0.min_nm - DRC_GAP_EPSILON_NM - 1.0));
    assert!(!bounds_l0.is_within_coupling_bounds(bounds_l0.max_nm + DRC_GAP_EPSILON_NM + 1.0));
    assert!(!bounds_l0.violates_min(bounds_l0.min_nm - DRC_GAP_EPSILON_NM));
    assert!(!bounds_l0.violates_max(bounds_l0.max_nm + DRC_GAP_EPSILON_NM));
    let bounds_l1 = active_coupled_gap_bounds(&b_rules, &dp_rules, LayerId(1));
    assert!(bounds_l1.has_uncoupled_rule);
}

#[test]
fn expand_mutation_edge_cases_south_se_parallel_collapse_independent_crossings_and_3run_vias() {
    let dp = make_test_dp();
    let board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    // 1. Straight SE run exact offset_point check (verifies +hd/+hd sign on arm 7).
    let se_run = CenterlineRun {
        layer: LayerId(0),
        points: vec![Point::mm(10.0, 15.0), Point::mm(15.0, 10.0)],
    };
    let exp_se = expand_centerline_to_pair(&[se_run], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("SE run must expand");
    // PosLeft of SE (1, -1) is (+1, +1) -> P has larger x and larger y than centerline!
    assert!(exp_se.tracks_p[0].start.x.0 > 10_000_000);
    assert!(exp_se.tracks_p[0].start.y.0 > 15_000_000);
    assert!(exp_se.tracks_n[0].start.x.0 < 10_000_000);
    assert!(exp_se.tracks_n[0].start.y.0 < 15_000_000);

    // 2. Straight South via transition (exercises Dir8::unit_step arm 6 in trim_polyline_*).
    let south_via = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(10.0, 25.0), Point::mm(10.0, 15.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(10.0, 15.0), Point::mm(10.0, 5.0)],
        },
    ];
    let exp_sv = expand_centerline_to_pair(&south_via, &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("South via transition must succeed");
    assert_all_octilinear(&exp_sv, dp.trace_width);
    let sv_l0_p: Vec<&Track> = exp_sv
        .tracks_p
        .iter()
        .filter(|t| t.layer == LayerId(0))
        .collect();
    // Flare trims y UPWARD (from 15.0 to 15.25) along -S = +Y!
    assert_eq!(sv_l0_p[0].end, Point::nm(10_175_000, 15_250_000));

    // 3. Exact diagonal via pitch upper bound (not bloated by diagonal_via_offsets).
    let diag_via = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 5.0), Point::mm(15.0, 15.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 15.0), Point::mm(25.0, 25.0)],
        },
    ];
    let exp_dv = expand_centerline_to_pair(&diag_via, &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("diag via");
    let dv_dist = exp_dv.vias_p[0]
        .position
        .distance_nm(exp_dv.vias_n[0].position);
    assert!(
        dv_dist >= corridor.via_pitch.0 as f64 && dv_dist <= corridor.via_pitch.0 as f64 + 3.0,
        "diag via pitch out of tight band: {dv_dist}"
    );

    // 4. S-jog and asymmetric jog must NOT be simplified as triangular zig-zags.
    let s_jog = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.1, 10.1),
            Point::mm(15.0, 10.1),
        ],
    };
    let exp_sj = expand_centerline_to_pair(&[s_jog], &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("S-jog must expand without simplifying away");
    assert_eq!(exp_sj.tracks_p.len(), 3);

    // 5. Parallel-collapse merge in offset_single_leg: trapezoidal micro-bump
    //    E -> NE(0.08) -> E(0.01) -> SE(0.08) -> E with h = 0.25 mm:
    //    centerline doesn't simplify it (5 segments), on inner leg top E collapses, then NE and SE collapse,
    //    and the two collinear E lines merge cleanly via parallel_collapse!
    let mut dp_wide = make_test_dp();
    dp_wide.trace_width = Nm::from_um(250);
    dp_wide.coupled_gap = Nm::from_um(250);
    let c_wide = DiffPairCorridor::new(
        dp_wide.trace_width,
        dp_wide.coupled_gap,
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(250),
        Nm::from_um(250),
    );
    let bump_merge = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.08, 10.08),
            Point::mm(10.09, 10.08),
            Point::mm(10.17, 10.0),
            Point::mm(15.0, 10.0),
        ],
    };
    let exp_bm = expand_centerline_to_pair(
        &[bump_merge],
        &dp_wide,
        &c_wide,
        PairPolarity::PosLeft,
        None,
    )
    .expect("parallel collapse merge must succeed");
    assert_all_octilinear(&exp_bm, dp_wide.trace_width);
    assert_eq!(
        exp_bm.tracks_n.len(),
        1,
        "inner leg collapses bump to straight E"
    );
    assert_eq!(exp_bm.tracks_p.len(), 5, "outer leg keeps bump");

    // 6. Last segment too short (endpoint collapse at end portal) -> Err(SelfIntersection).
    let short_end = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 10.05),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[short_end], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 7. Independent has_self_intersection (ONLY N self-intersects; P and N never cross!).
    let self_only = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(2.0, 10.0),
            Point::mm(5.0, 10.0),
            Point::mm(5.0, 9.0),
            Point::mm(2.0, 9.0),
            Point::mm(2.0, 9.9),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[self_only], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 8. Independent legs_cross (NEITHER P nor N self-intersects; N crosses P!).
    let legs_only = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(1.3, 10.0),
            Point::mm(5.0, 10.0),
            Point::mm(5.0, 11.0),
            Point::mm(1.25, 11.0),
            Point::mm(1.25, 10.5),
            Point::mm(1.55, 10.2),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[legs_only], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 9. Exact dot == 0 trim_polyline_end and trim_polyline_start (segment length == flare = 250 um).
    let exact_flare = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(9.75, 10.0), Point::mm(10.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(10.0, 10.0), Point::mm(10.25, 10.0)],
        },
    ];
    let exp_ef =
        expand_centerline_to_pair(&exact_flare, &dp, &corridor, PairPolarity::PosLeft, None)
            .expect("exact flare-length runs must succeed");
    assert_all_octilinear(&exp_ef, dp.trace_width);
    assert_eq!(exp_ef.tracks_p.len(), 2);

    // 10. 3-run (2-via) path with straight-through + heading-change (W -> S) exercising i == 1
    //     and octilinear_bridge with negative dx/dy.
    let three_runs = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(25.0, 20.0), Point::mm(18.0, 20.0)], // W
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(18.0, 20.0), Point::mm(10.0, 20.0)], // W (straight-through via 0)
        },
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(10.0, 20.0), Point::mm(10.0, 10.0)], // S (heading-change via 1!)
        },
    ];
    let exp_3r =
        expand_centerline_to_pair(&three_runs, &dp, &corridor, PairPolarity::PosLeft, None)
            .expect("3-run 2-via path must succeed");
    assert_all_octilinear(&exp_3r, dp.trace_width);
    assert_eq!(exp_3r.vias_p.len(), 2);
    assert_eq!(exp_3r.vias_n.len(), 2);
    // Verify via 1 sits at x=10.0, y=20.0 ± 0.425 mm (PosLeft of W is -Y -> P at 19.575, N at 20.425).
    assert_eq!(exp_3r.vias_p[1].position, Point::nm(10_000_000, 19_575_000));
    assert_eq!(exp_3r.vias_n[1].position, Point::nm(10_000_000, 20_425_000));
}

#[test]
fn coupled_run_matcher_tie_breaks_split_intervals_and_line_of_sight_edge_cases() {
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());

    // 1. Equidistant N partners on opposite sides of P -> lower track_n_idx wins tie-break,
    //    and overlapping N candidates with closer partner switching at x = 10 mm.
    let tracks_tie = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.0),
            end: Point::mm(15.0, 10.0),
            width: Nm::from_um(200),
        },
        // idx 1: gap 150 um on [5, 10]
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.35),
            end: Point::mm(10.0, 10.35),
            width: Nm::from_um(200),
        },
        // idx 2: ALSO gap 150 um on [5, 15] (loses on [5, 10] by track_n_idx tie-break, wins on [10, 15]!)
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 9.65),
            end: Point::mm(15.0, 9.65),
            width: Nm::from_um(200),
        },
    ];
    let tie_res = match_coupled_runs(&board, &dp, &tracks_tie, &[]);
    assert_eq!(tie_res.runs.len(), 2);
    assert_eq!(tie_res.runs[0].track_n_idx, 1);
    assert!((tie_res.runs[0].overlap_nm - 5_000_000.0).abs() <= 2.0);
    assert_eq!(tie_res.runs[1].track_n_idx, 2);
    assert!((tie_res.runs[1].overlap_nm - 5_000_000.0).abs() <= 2.0);

    // 2. Out-of-bounds parallel run -> coupled_length_by_layer stays empty!
    let wide_tracks = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 12.0),
            end: Point::mm(15.0, 12.0),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.0),
            end: Point::mm(15.0, 10.0),
            width: Nm::from_um(200),
        },
    ];
    let wide_res = match_coupled_runs(&board, &dp, &wide_tracks, &[]);
    assert_eq!(wide_res.runs.len(), 1);
    assert!(!wide_res.runs[0].within_gap_bounds);
    assert!(wide_res.coupled_length_by_layer.is_empty());

    // 3. Same-net vias/pads and different-layer vias/pads do NOT block line-of-sight;
    //    tangent foreign track/via (exact boundary) does NOT block.
    let same_net_via_p = Via::standard(
        dp.pos,
        Point::mm(8.0, 11.0),
        Nm::from_um(400),
        Nm::from_um(200),
        LayerId(0),
        LayerId(1),
    );
    let same_net_via_n = Via::standard(
        dp.neg,
        Point::mm(9.0, 11.0),
        Nm::from_um(400),
        Nm::from_um(200),
        LayerId(0),
        LayerId(1),
    );
    let other_layer_via = Via::standard(
        NetId(3),
        Point::mm(10.0, 11.0),
        Nm::from_um(400),
        Nm::from_um(200),
        LayerId(1),
        LayerId(1),
    );
    // Tangent foreign via: corridor y in [10.0, 12.0], via at y=12.2 with r=0.2 -> dist == r (not < r).
    let tangent_via = Via::standard(
        NetId(3),
        Point::mm(11.0, 12.2),
        Nm::from_um(400),
        Nm::from_um(200),
        LayerId(0),
        LayerId(1),
    );
    // Tangent foreign track at y=12.1 with half_w=0.1 -> dist == half_w (not < half_w).
    let tangent_track = Track {
        net: NetId(3),
        layer: LayerId(0),
        start: Point::mm(7.0, 12.1),
        end: Point::mm(13.0, 12.1),
        width: Nm::from_um(200),
    };
    board.pads.push(make_smd_pad(
        PadId(1),
        Some(dp.pos),
        Point::mm(8.0, 11.0),
        PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        LayerId(0),
    ));
    board.pads.push(make_smd_pad(
        PadId(2),
        Some(dp.neg),
        Point::mm(9.0, 11.0),
        PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        LayerId(0),
    ));
    board.pads.push(make_smd_pad(
        PadId(3),
        Some(NetId(3)),
        Point::mm(10.0, 11.0),
        PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        LayerId(1), // different layer!
    ));
    let non_blocking = match_coupled_runs(
        &board,
        &dp,
        &[
            wide_tracks[0].clone(),
            wide_tracks[1].clone(),
            tangent_track,
        ],
        &[same_net_via_p, same_net_via_n, other_layer_via, tangent_via],
    );
    assert_eq!(non_blocking.runs.len(), 1);
    board.pads.clear();

    // 4. Unflashed THT barrel piercing L0 (pad copper only on L1, drill on all layers) -> BLOCKS!
    let mut tht_unflashed = make_smd_pad(
        PadId(4),
        Some(NetId(3)),
        Point::mm(10.0, 12.05), // center outside corridor [10, 12], drill r=0.15 touches edge y=12.0!
        PadShape::Circle {
            diameter: Nm::from_um(600),
        },
        LayerId(1),
    );
    tht_unflashed.drill = Some(crate::board::DrillShape::Circle(Nm::from_um(300)));
    board.pads.push(tht_unflashed);
    assert!(
        match_coupled_runs(&board, &dp, &wide_tracks, &[])
            .runs
            .is_empty()
    );
    board.pads.clear();

    // 5. Foreign SMD pad with center OUTSIDE corridor touching corridor edge -> BLOCKS!
    board.pads.push(make_smd_pad(
        PadId(5),
        Some(NetId(3)),
        Point::mm(10.0, 12.1), // center outside [10, 12], radius 0.2 touches edge y=12.0!
        PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        LayerId(0),
    ));
    assert!(
        match_coupled_runs(&board, &dp, &wide_tracks, &[])
            .runs
            .is_empty()
    );
    board.pads.clear();

    // 6. Foreign copper graphic with center OUTSIDE corridor touching corridor edge -> BLOCKS!
    board.copper_graphics.push(CopperGraphic::segment(
        LayerId(0),
        Point::mm(10.0, 12.0),
        Point::mm(10.0, 14.0), // bbox center at y=13.0 (outside [10, 12]), endpoint touches y=12.0!
        Nm::from_um(100),
    ));
    assert!(
        match_coupled_runs(&board, &dp, &wide_tracks, &[])
            .runs
            .is_empty()
    );
}

#[test]
fn final_mutation_killers_coupling_and_expand() {
    let dp = make_test_dp();
    let mut board = make_basic_board(dp.clone());
    let corridor = DiffPairCorridor::from_board(&board, &dp);

    // --- Coupling killers ---

    // 1. Vertical non-parallel (~5° off vertical) kills uy*vy -> uy/vy.
    let vert_angled = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(10.0, 5.0),
            end: Point::mm(10.0, 15.0),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(9.65, 5.0),
            end: Point::mm(8.75, 15.0),
            width: Nm::from_um(200),
        },
    ];
    assert!(
        match_coupled_runs(&board, &dp, &vert_angled, &[])
            .runs
            .is_empty()
    );

    // Exact IEEE-754 cos == 0.999 boundary must match (kills `<` -> `<=` on PARALLEL_COS_THRESHOLD).
    let exact_cos_999 = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::nm(0, 0),
            end: Point::nm(100_000_000_000_038, 0),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::nm(0, 350_000),
            end: Point::nm(100_000_000_000_038, 350_000 + 4_475_493_274_498),
            width: Nm::from_um(200),
        },
    ];
    assert_eq!(
        match_coupled_runs(&board, &dp, &exact_cos_999, &[])
            .runs
            .len(),
        1
    );

    // 2. Sub-1000nm overlap closer N track must NOT split a real coupled partner (kills Step 1 overlap - -> +).
    //    Also different-width N candidates verify gap_nm subtracts (w_p + w_n)/2 (kills gap_nm arithmetic mutants).
    let sub_overlap_and_width = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.0),
            end: Point::mm(15.0, 10.0),
            width: Nm::from_um(200),
        },
        // idx 1: centerline dist 350 um, width 100 um -> gap = 350 - 150 = 200 um
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.35),
            end: Point::mm(15.0, 10.35),
            width: Nm::from_um(100),
        },
        // idx 2: centerline dist 370 um, width 200 um -> gap = 370 - 200 = 170 um < 200 um (wins!)
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 9.63),
            end: Point::mm(15.0, 9.63),
            width: Nm::from_um(200),
        },
        // idx 3: 500 nm overlap at x=[10.0, 10.0005] with tiny gap 120 um (must be ignored by Step 1!)
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::nm(10_000_000, 10_320_000),
            end: Point::nm(10_000_500, 10_320_000),
            width: Nm::from_um(200),
        },
    ];
    let sw_res = match_coupled_runs(&board, &dp, &sub_overlap_and_width, &[]);
    assert_eq!(sw_res.runs.len(), 1);
    assert_eq!(sw_res.runs[0].track_n_idx, 2);

    // 2b. Opposite width-vs-distance ordering: tn_1 (dist=350 um, w=100 um -> gap=200 um) beats
    //     tn_2 (dist=420 um, w=200 um -> gap=220 um), killing gap_nm `- -> /` and `+ -> *`!
    let width_ratio_test = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.0),
            end: Point::mm(15.0, 10.0),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.35),
            end: Point::mm(15.0, 10.35),
            width: Nm::from_um(100),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 9.58),
            end: Point::mm(15.0, 9.58),
            width: Nm::from_um(200),
        },
    ];
    let wr_res = match_coupled_runs(&board, &dp, &width_ratio_test, &[]);
    assert_eq!(wr_res.runs.len(), 1);
    assert_eq!(wr_res.runs[0].track_n_idx, 1);

    // 3. Diagonal N trimmed strictly on BOTH ends by two closer P segments (n_lo > 0 && n_hi < len_n
    //    tightening P_full's [5, 15] to [7, 13] -> kills n_pt_lo/n_pt_hi + -> - / *).
    let diag_n_trimmed = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(4.5, 5.5),
            end: Point::mm(14.5, 15.5),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::nm(4_876_256, 5_123_744),
            end: Point::nm(6_876_256, 7_123_744),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::nm(12_876_256, 13_123_744),
            end: Point::nm(14_876_256, 15_123_744),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::nm(5_123_743, 4_876_257),
            end: Point::nm(15_123_743, 14_876_257),
            width: Nm::from_um(200),
        },
    ];
    let dnt_res = match_coupled_runs(&board, &dp, &diag_n_trimmed, &[]);
    let p_full_run = dnt_res
        .runs
        .iter()
        .find(|r| r.track_p_idx == 0)
        .expect("P_full must match interior [7, 13]");
    assert!(
        (p_full_run.overlap_nm - 6_000_000.0 * std::f64::consts::SQRT_2).abs() <= 20.0,
        "expected interior overlap 6*sqrt(2) mm, got {}",
        p_full_run.overlap_nm
    );

    // Diagonal 1-long-N vs 2-split-P (also reused for non-blocking diagonal bbox test below).
    let diag_split_p = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::nm(6_876_256, 7_123_744),
            end: Point::nm(9_876_256, 10_123_744),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::nm(9_876_256, 10_123_744),
            end: Point::nm(12_876_256, 13_123_744),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::nm(5_123_743, 4_876_257),
            end: Point::nm(15_123_743, 14_876_257),
            width: Nm::from_um(200),
        },
    ];
    let dsp_res = match_coupled_runs(&board, &dp, &diag_split_p, &[]);
    assert_eq!(dsp_res.runs.len(), 2);
    assert!((dsp_res.runs[0].virtual_centerline.start.x.0 - 7_000_000).abs() <= 2);
    assert!((dsp_res.runs[0].virtual_centerline.end.x.0 - 10_000_000).abs() <= 2);
    assert!((dsp_res.runs[1].virtual_centerline.start.x.0 - 10_000_000).abs() <= 2);
    assert!((dsp_res.runs[1].virtual_centerline.end.x.0 - 13_000_000).abs() <= 2);

    // Coalescing in resolve_nearest_intervals: farther N2 on [5, 10] splits coords of closer N1 on [5, 15] -> must coalesce to 1 run!
    let coalesce_tracks = vec![
        Track {
            net: dp.pos,
            layer: LayerId(0),
            start: Point::mm(5.0, 10.0),
            end: Point::mm(15.0, 10.0),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 9.65),
            end: Point::mm(15.0, 9.65),
            width: Nm::from_um(200),
        },
        Track {
            net: dp.neg,
            layer: LayerId(0),
            start: Point::mm(5.0, 8.0),
            end: Point::mm(10.0, 8.0),
            width: Nm::from_um(200),
        },
    ];
    let coal_res = match_coupled_runs(&board, &dp, &coalesce_tracks, &[]);
    assert_eq!(coal_res.runs.len(), 1);
    assert!((coal_res.runs[0].overlap_nm - 10_000_000.0).abs() <= 2.0);

    // 4. Non-blocking foreign SMD pad, unflashed THT barrel, and copper graphic whose AABBs
    //    intersect a 45° diagonal corridor's AABB ([6.876..10.124]) without touching the corridor!
    let mut tht_nonblock = make_smd_pad(
        PadId(10),
        Some(NetId(3)),
        Point::mm(7.5, 9.5),
        PadShape::Circle {
            diameter: Nm::from_um(600),
        },
        LayerId(1),
    );
    tht_nonblock.drill = Some(crate::board::DrillShape::Circle(Nm::from_um(300)));
    board.pads.push(tht_nonblock);
    board.pads.push(make_smd_pad(
        PadId(11),
        Some(NetId(3)),
        Point::mm(9.5, 7.5),
        PadShape::Circle {
            diameter: Nm::from_um(400),
        },
        LayerId(0),
    ));
    board.copper_graphics.push(CopperGraphic::segment(
        LayerId(0),
        Point::mm(7.3, 9.6),
        Point::mm(7.7, 9.6),
        Nm::from_um(100),
    ));
    let nb_diag = match_coupled_runs(&board, &dp, &diag_split_p, &[]);
    assert_eq!(nb_diag.runs.len(), 2);
    board.pads.clear();
    board.copper_graphics.clear();

    // --- Expand killers ---

    // 5. Tight zig-zag threshold test: w=250, g=200 -> h=225 -> 2h*tan(22.5°) = 186.4 um.
    //    Jog of 0.16*sqrt(2) = 226.3 um > 186.4 um must NOT be simplified!
    let mut dp_zz = make_test_dp();
    dp_zz.trace_width = Nm::from_um(250);
    dp_zz.coupled_gap = Nm::from_um(200);
    let c_zz = DiffPairCorridor::new(
        dp_zz.trace_width,
        dp_zz.coupled_gap,
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(250),
        Nm::from_um(200),
    );
    let just_above_zz = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.16, 10.16),
            Point::mm(10.32, 10.0),
            Point::mm(15.0, 10.0),
        ],
    };
    let exp_ja =
        expand_centerline_to_pair(&[just_above_zz], &dp_zz, &c_zz, PairPolarity::PosLeft, None)
            .expect("just-above threshold bump expands");
    assert_eq!(exp_ja.tracks_p.len(), 4);

    // Non-symmetric 90°+135° return-to-line jog (E -> N(0.1) -> SE(0.1) -> E): t1=2, t2=-3 -> NOT simplified on centerline.
    let asym_return = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 10.1),
            Point::mm(10.1, 10.0),
            Point::mm(15.0, 10.0),
        ],
    };
    let exp_ar =
        expand_centerline_to_pair(&[asym_return], &dp_zz, &c_zz, PairPolarity::PosLeft, None)
            .expect("asymmetric return jog expands");
    assert_eq!(exp_ar.tracks_p.len(), 4);

    // 6. Parallel-collapse at i == 1 (preceded by a North run so i == 1, killing i+1 -> i*1).
    let mut dp_wide = make_test_dp();
    dp_wide.trace_width = Nm::from_um(250);
    dp_wide.coupled_gap = Nm::from_um(250);
    let c_wide = DiffPairCorridor::new(
        dp_wide.trace_width,
        dp_wide.coupled_gap,
        Nm::from_um(600),
        Nm::from_um(300),
        Nm::from_um(250),
        Nm::from_um(250),
        Nm::from_um(250),
    );
    let bump_at_i1 = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 5.0),
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.08, 10.08),
            Point::mm(10.09, 10.08),
            Point::mm(10.17, 10.0),
            Point::mm(15.0, 10.0),
        ],
    };
    let exp_bi1 = expand_centerline_to_pair(
        &[bump_at_i1],
        &dp_wide,
        &c_wide,
        PairPolarity::PosLeft,
        None,
    )
    .expect("parallel collapse at i==1 succeeds");
    assert_eq!(exp_bi1.tracks_n.len(), 2);

    // Non-collinear parallel collapse: tiny 360° loop E -> N(0.05) -> W(0.05) -> S(0.05) -> E
    // drops N, W, S leaving two E segments on DIFFERENT lines -> must fail with SelfIntersection!
    let tiny_loop = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::mm(5.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 10.05),
            Point::mm(9.95, 10.05),
            Point::mm(9.95, 9.95),
            Point::mm(15.0, 9.95),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[tiny_loop], &dp_wide, &c_wide, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 7. Exact h-length start & end segments where dropping endpoint would falsely stay octilinear!
    let exact_h_start = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::nm(10_000_000, 10_000_000),
            Point::nm(10_175_000, 10_000_000),
            Point::nm(10_175_000, 15_000_000),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(
            &[exact_h_start],
            &dp,
            &corridor,
            PairPolarity::PosLeft,
            None
        ),
        Err(ExpandError::SelfIntersection)
    );
    let exact_h_end = CenterlineRun {
        layer: LayerId(0),
        points: vec![
            Point::nm(5_000_000, 10_000_000),
            Point::nm(10_000_000, 10_000_000),
            Point::nm(10_000_000, 10_175_000),
        ],
    };
    assert_eq!(
        expand_centerline_to_pair(&[exact_h_end], &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // 8. 3-run straight-through (2 vias on i==0 and i==1) + heading-change exact octilinear_bridge midpoint!
    let three_straight = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 10.0), Point::mm(10.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(10.0, 10.0), Point::mm(15.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(15.0, 10.0), Point::mm(20.0, 10.0)],
        },
    ];
    let exp_3s =
        expand_centerline_to_pair(&three_straight, &dp, &corridor, PairPolarity::PosLeft, None)
            .expect("3-run straight-through succeeds");
    assert_all_octilinear(&exp_3s, dp.trace_width);
    assert_eq!(exp_3s.vias_p.len(), 2);
    assert_eq!(
        exp_3s.tracks_p.last().unwrap().start,
        Point::nm(15_250_000, 10_175_000)
    );
    assert_eq!(
        exp_3s.tracks_p.last().unwrap().end,
        Point::nm(20_000_000, 10_175_000)
    );

    let turn_via = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 10.0), Point::mm(15.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 10.0), Point::mm(15.0, 20.0)],
        },
    ];
    let exp_tv = expand_centerline_to_pair(&turn_via, &dp, &corridor, PairPolarity::PosLeft, None)
        .expect("turn via");
    let tv_l1_p: Vec<&Track> = exp_tv
        .tracks_p
        .iter()
        .filter(|t| t.layer == LayerId(1))
        .collect();
    // Forward bridge: via_p (15.0, 10.425) -> (14.825, 10.600) -> (14.825, 20.0) with zero foldback!
    assert_eq!(tv_l1_p.len(), 2);
    assert_eq!(tv_l1_p[0].end, Point::nm(14_825_000, 10_600_000));
    let tv_l1_n: Vec<&Track> = exp_tv
        .tracks_n
        .iter()
        .filter(|t| t.layer == LayerId(1))
        .collect();
    // Forward bridge: via_n (15.0, 9.575) -> (15.175, 9.750) -> (15.175, 10.0) -> (15.175, 20.0)
    assert_eq!(tv_l1_n[0].end, Point::nm(15_175_000, 9_750_000));

    // Diagonal heading-change via (E -> NE) must also bridge strictly forward without foldback.
    let diag_turn_via = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 10.0), Point::mm(15.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 10.0), Point::mm(22.0, 17.0)],
        },
    ];
    let exp_dtv =
        expand_centerline_to_pair(&diag_turn_via, &dp, &corridor, PairPolarity::PosLeft, None)
            .expect("diagonal heading-change via succeeds");
    assert_all_octilinear(&exp_dtv, dp.trace_width);
    let dtv_l1_p: Vec<&Track> = exp_dtv
        .tracks_p
        .iter()
        .filter(|t| t.layer == LayerId(1))
        .collect();
    // via_p = (15.0, 10.425), run_p[0] = (14_876_256, 10_123_744) -> dx=123_744, dy=301_256 -> fwd=425_000, perp=177_512 -> step=301_256
    // landing = (15_177_512, 10_425_000) -> pure horizontal East segment from via_p!
    assert_eq!(dtv_l1_p[0].end, Point::nm(15_177_512, 10_425_000));
    let dtv_l1_n: Vec<&Track> = exp_dtv
        .tracks_n
        .iter()
        .filter(|t| t.layer == LayerId(1))
        .collect();
    // via_n = (15.0, 9.575), run_n[0] = (15_123_743, 9_876_257) -> dx=-123_743, dy=-301_257 -> fwd=-425_000, perp=177_514 -> step=0
    // octilinear_bridge((15_000_000, 9_575_000), (15_123_743, 9_876_257)) -> mid = (15_123_743, 9_698_743)
    assert_eq!(dtv_l1_n[0].end, Point::nm(15_123_743, 9_698_743));

    // Horizontal outgoing heading-change via (N -> E): exercises ux=1, uy=0 in attach_forward_via_bridge!
    let n_to_e_via = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(10.0, 5.0), Point::mm(10.0, 15.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(10.0, 15.0), Point::mm(20.0, 15.0)],
        },
    ];
    let exp_ne =
        expand_centerline_to_pair(&n_to_e_via, &dp, &corridor, PairPolarity::PosLeft, None)
            .expect("N -> E via succeeds");
    assert_all_octilinear(&exp_ne, dp.trace_width);
    let ne_l1_n: Vec<&Track> = exp_ne
        .tracks_n
        .iter()
        .filter(|t| t.layer == LayerId(1))
        .collect();
    // via_n = (10.425, 15.0), run_n[0] = (10.0, 14.825) -> fwd=425_000, perp=175_000 -> landing (10.600, 14.825)
    assert_eq!(ne_l1_n[0].end, Point::nm(10_600_000, 14_825_000));
    let ne_l1_p: Vec<&Track> = exp_ne
        .tracks_p
        .iter()
        .filter(|t| t.layer == LayerId(1))
        .collect();
    // via_p = (9.575, 15.0), run_p[0] = (10.0, 15.175) -> step=0 -> mid=(9.750, 15.175)
    assert_eq!(ne_l1_p[0].end, Point::nm(9_750_000, 15_175_000));

    // 180° heading reversal across a via (E -> W) must return Err(SelfIntersection).
    let reverse_via = vec![
        CenterlineRun {
            layer: LayerId(0),
            points: vec![Point::mm(5.0, 10.0), Point::mm(15.0, 10.0)],
        },
        CenterlineRun {
            layer: LayerId(1),
            points: vec![Point::mm(15.0, 10.0), Point::mm(5.0, 10.0)],
        },
    ];
    assert_eq!(
        expand_centerline_to_pair(&reverse_via, &dp, &corridor, PairPolarity::PosLeft, None),
        Err(ExpandError::SelfIntersection)
    );

    // Max-only DiffPairGapRule: min_nm falls back to intra_clr (127 um), NOT coupled_gap - tol.
    let mut dp_max_only = make_test_dp();
    dp_max_only.coupled_gap = Nm::from_um(300);
    dp_max_only.intra_pair_clearance = Some(Nm::from_um(127));
    dp_max_only.gap_rules.push(DiffPairGapRule {
        name: "max_only".to_string(),
        layers: LayerSet::Single(LayerId(0)),
        min: None,
        opt: None,
        max: Some(Nm::from_um(400)),
        severity: RuleSeverity::Error,
    });
    let b_max_only = make_basic_board(dp_max_only.clone());
    let bounds_mo = active_coupled_gap_bounds(&b_max_only, &dp_max_only, LayerId(0));
    assert_eq!(bounds_mo.min_nm, 127_000.0);
    assert_eq!(bounds_mo.max_nm, 400_000.0);
    assert!(!bounds_mo.has_hard_min);
    assert!(bounds_mo.has_hard_max);
}

// =========================================================================
// 6. Property Tests (proptest)
// =========================================================================

fn octilinear_step_strategy() -> impl Strategy<Value = (i8, i64)> {
    (0_i8..8_i8, 1_i64..=20_i64)
}

proptest! {
    #[test]
    fn prop_expand_octilinear_and_gap_invariants(
        w_um in 100_i64..=400_i64,
        g_nm_offset in 0_i64..=3_i64,
        g_um in 100_i64..=400_i64,
        pol_left in any::<bool>(),
        steps in prop::collection::vec(octilinear_step_strategy(), 1..6),
    ) {
        let mut dp = make_test_dp();
        dp.trace_width = Nm(w_um * 1_000);
        dp.coupled_gap = Nm(g_um * 1_000 + g_nm_offset);
        let corridor = DiffPairCorridor::new(
            dp.trace_width,
            dp.coupled_gap,
            Nm::from_um(600),
            Nm::from_um(300),
            dp.via_gap,
            Nm::from_um(250),
            dp.coupled_gap,
        );

        let dirs: [(i64, i64); 8] = [
            (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1),
        ];
        let mut pts = vec![Point::mm(20.0, 20.0)];
        for (dir_idx, len_units) in steps {
            let (ux, uy) = dirs[dir_idx as usize];
            let step_nm = len_units * 250_000; // 0.25 mm multiples
            let prev = *pts.last().unwrap();
            pts.push(Point::nm(prev.x.0 + ux * step_nm, prev.y.0 + uy * step_nm));
        }

        let polarity = if pol_left { PairPolarity::PosLeft } else { PairPolarity::PosRight };
        let run = CenterlineRun {
            layer: LayerId(0),
            points: pts,
        };
        if let Ok(exp) = expand_centerline_to_pair(&[run], &dp, &corridor, polarity, None) {
            for t in exp.tracks_p.iter().chain(exp.tracks_n.iter()) {
                prop_assert!(is_octilinear(t.start, t.end));
                prop_assert_eq!(t.width, dp.trace_width);
                prop_assert_ne!(t.start, t.end);
            }
        }
    }
}
