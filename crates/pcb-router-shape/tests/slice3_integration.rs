//! Slice 3 (#184) integration tests for `ShapeRouter` (Hybrid C2 continuous octilinear A\*,
//! Through-Via synthesis, static-triggered **Neckdown**, and determinism).

use pcb_core::{
    Board, DesignRules, LayerId, LayerSet, Nm, Point, Polygon, Rect, Router, is_octilinear,
};
use pcb_drc::check_drc;
use pcb_harness::scenarios;
use pcb_router_shape::ShapeRouter;

fn assert_clean_octilinear_route(board: &Board, label: &str) -> pcb_core::RouteOutput {
    let router = ShapeRouter::new();
    let out = router
        .route(board)
        .unwrap_or_else(|e| panic!("{label}: route failed: {e}"));
    let drc = check_drc(board, &out.solution);

    assert!(
        drc.is_clean(),
        "{label}: expected 0 DRC errors, got {} (notes={:?}, tracks={:?}, vias={:?}):\n{}",
        drc.error_count(),
        out.stats.notes,
        out.solution.tracks,
        out.solution.vias,
        drc.violations
            .iter()
            .map(|v| format!("  - [{:?}] {}", v.kind, v.message))
            .collect::<Vec<_>>()
            .join("\n")
    );
    assert_eq!(
        drc.metrics.routed_nets, drc.metrics.total_nets,
        "{label}: expected 100% connectivity ({}/{})",
        drc.metrics.routed_nets, drc.metrics.total_nets
    );
    for tr in &out.solution.tracks {
        assert!(
            is_octilinear(tr.start, tr.end),
            "{label}: non-octilinear track emitted: {:?} -> {:?}",
            tr.start,
            tr.end
        );
    }
    assert!(
        out.stats.estimated_heap_bytes.unwrap_or(0) > 0,
        "{label}: expected nonzero estimated_heap_bytes"
    );
    out
}

#[test]
fn canonical_direct_two_pad_passes_cleanly() {
    let sc = scenarios::direct_two_pad();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_obstacle_detour_passes_cleanly() {
    let sc = scenarios::obstacle_detour();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_crossing_pair_passes_cleanly() {
    let sc = scenarios::crossing_pair();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_multi_pin_net_passes_cleanly() {
    let sc = scenarios::multi_pin_net();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_tight_channel_passes_cleanly() {
    let sc = scenarios::tight_channel();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_offgrid_smd_header_passes_cleanly() {
    let sc = scenarios::offgrid_smd_header();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_parallel_bus_passes_cleanly() {
    let sc = scenarios::parallel_bus();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_bga_escape_3x3_passes_cleanly() {
    let sc = scenarios::bga_escape_3x3();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn canonical_four_layer_crossbar_passes_cleanly() {
    let sc = scenarios::four_layer_crossbar();
    assert_clean_octilinear_route(&sc.board, sc.id);
}

#[test]
fn non_rectangular_l_shaped_outline_passes_cleanly() {
    // L-shaped board outline: bottom-left 24x10 + top-left 10x10 (missing top-right 14x10).
    let l_outline = Polygon::new(vec![
        Point::mm(0.0, 0.0),
        Point::mm(24.0, 0.0),
        Point::mm(24.0, 10.0),
        Point::mm(10.0, 10.0),
        Point::mm(10.0, 20.0),
        Point::mm(0.0, 20.0),
    ]);
    let mut b =
        Board::builder("l_outline", Rect::from_mm(0.0, 0.0, 24.0, 20.0)).outline_polygon(l_outline);
    let net = b.add_net("L_SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(5.0, 17.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(net),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(21.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(net),
    );
    let board = b.build();

    assert_clean_octilinear_route(&board, "l_outline");
}

#[test]
fn concave_keepout_and_interior_cutout_avoidance_passes_cleanly() {
    let mut b = Board::builder("cutout_and_keepout", Rect::from_mm(0.0, 0.0, 30.0, 18.0));
    let n1 = b.add_net("SIG_CUTOUT");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 9.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(27.0, 9.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    // Interior rectangular cutout blocking the direct midline.
    b.add_cutout(Polygon::new(vec![
        Point::mm(9.0, 6.0),
        Point::mm(13.0, 6.0),
        Point::mm(13.0, 12.0),
        Point::mm(9.0, 12.0),
    ]));
    // Concave U-shaped all-layer keepout further along the midline.
    let u_keepout = Polygon::new(vec![
        Point::mm(17.0, 5.0),
        Point::mm(22.0, 5.0),
        Point::mm(22.0, 13.0),
        Point::mm(17.0, 13.0),
        Point::mm(17.0, 11.0),
        Point::mm(20.0, 11.0),
        Point::mm(20.0, 7.0),
        Point::mm(17.0, 7.0),
    ]);
    b.add_polygon_keepout("U_KO", u_keepout, LayerSet::All);
    let board = b.build();

    assert_clean_octilinear_route(&board, "cutout_and_keepout");
}

#[test]
fn variable_width_neckdown_routes_fine_pitch_pad_with_zero_drc() {
    let mut b = Board::builder("neckdown_scenario", Rect::from_mm(0.0, 0.0, 24.0, 14.0)).rules(
        DesignRules {
            trace_width: Nm::from_um(200),
            min_trace_width: Some(Nm::from_um(150)),
            clearance: Nm::from_um(150),
            min_clearance: Some(Nm::from_um(150)),
            edge_clearance: Nm::from_um(500),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        },
    );
    let pwr = b.add_net_with_rules("PWR_WIDE", Some(Nm::from_um(600)), None);
    let neighbor = b.add_net("NEIGHBOR");

    // Fine-pitch 0.55 mm SMD row where 0.60 mm trace is statically blocked at U1.2,
    // requiring a legal neckdown stub out to a full-width handoff.
    b.add_smd_rect_pad(
        "U1.1",
        Point::mm(4.45, 7.0),
        Nm::from_um(300),
        Nm::from_um(700),
        LayerId::TOP,
        Some(neighbor),
    );
    b.add_smd_rect_pad(
        "U1.2",
        Point::mm(5.0, 7.0),
        Nm::from_um(300),
        Nm::from_um(700),
        LayerId::TOP,
        Some(pwr),
    );
    b.add_smd_rect_pad(
        "U1.3",
        Point::mm(5.55, 7.0),
        Nm::from_um(300),
        Nm::from_um(700),
        LayerId::TOP,
        Some(neighbor),
    );
    // Remote wide-open destination pad for PWR_WIDE.
    b.add_smd_circle_pad(
        "J1.1",
        Point::mm(20.0, 7.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(pwr),
    );
    let board = b.build();

    let out = assert_clean_octilinear_route(&board, "neckdown_scenario");
    let has_necked_stub = out
        .solution
        .tracks
        .iter()
        .any(|t| t.net == pwr && t.width < Nm::from_um(600));
    let has_full_width_trunk = out
        .solution
        .tracks
        .iter()
        .any(|t| t.net == pwr && t.width == Nm::from_um(600));
    assert!(
        has_necked_stub,
        "expected at least one necked stub narrower than 0.60 mm"
    );
    assert!(
        has_full_width_trunk,
        "expected main trunk at full 0.60 mm target width"
    );
}

#[test]
fn tht_pad_provides_free_layer_transition_without_synthesizing_via() {
    let mut b = Board::builder("tht_free_transition", Rect::from_mm(0.0, 0.0, 24.0, 12.0));
    let net = b.add_net("SIG");
    // Top SMD pad -> central THT pad -> bottom SMD pad, with keepouts forcing top on left
    // and bottom on right so the net naturally transitions layers at the THT pad.
    b.add_smd_circle_pad(
        "S_TOP",
        Point::mm(3.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(net),
    );
    b.add_tht_pad(
        "THT_MID",
        Point::mm(12.0, 6.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(net),
    );
    b.add_smd_circle_pad(
        "S_BOT",
        Point::mm(21.0, 6.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(net),
    );
    let board = b.build();

    let out = assert_clean_octilinear_route(&board, "tht_free_transition");
    assert!(
        out.solution.vias.is_empty(),
        "expected 0 synthesized vias when THT pad bridges F.Cu and B.Cu, got {:?}",
        out.solution.vias
    );
}

#[test]
fn smd_via_in_pad_gating_respects_board_rule() {
    // 1. allow_via_in_pad = false: via must sit outside the SMD pad.
    let make_board = |allow_vip: bool| {
        let mut b =
            Board::builder("smd_vip", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).rules(DesignRules {
                via_in_pad: if allow_vip {
                    pcb_core::ViaInPadPolicy::AllowAll
                } else {
                    pcb_core::ViaInPadPolicy::Disallow
                },
                ..Default::default()
            });
        let net = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P_TOP",
            Point::mm(4.0, 6.0),
            Nm::from_mm(1.2),
            LayerId::TOP,
            Some(net),
        );
        b.add_smd_circle_pad(
            "P_BOT",
            Point::mm(16.0, 6.0),
            Nm::from_mm(1.2),
            LayerId::BOTTOM,
            Some(net),
        );
        b.build()
    };

    let board_no_vip = make_board(false);
    let out_no_vip = assert_clean_octilinear_route(&board_no_vip, "smd_no_via_in_pad");
    assert!(
        !out_no_vip.solution.vias.is_empty(),
        "expected at least one Through-Via to bridge F.Cu to B.Cu"
    );
    for v in &out_no_vip.solution.vias {
        assert_ne!(v.position, Point::mm(4.0, 6.0));
        assert_ne!(v.position, Point::mm(16.0, 6.0));
    }

    let board_vip = make_board(true);
    let out_vip = assert_clean_octilinear_route(&board_vip, "smd_allow_via_in_pad");
    assert!(
        !out_vip.solution.vias.is_empty(),
        "expected at least one Through-Via to bridge F.Cu to B.Cu"
    );
}

#[test]
fn shape_router_is_100_percent_deterministic_across_repeated_runs() {
    let sc = scenarios::multi_pin_net();
    let router = ShapeRouter::new();
    let run1 = router.route(&sc.board).expect("run 1");
    let run2 = router.route(&sc.board).expect("run 2");
    let run3 = router.route(&sc.board).expect("run 3");

    assert_eq!(run1.solution.tracks, run2.solution.tracks);
    assert_eq!(run1.solution.vias, run2.solution.vias);
    assert_eq!(run1.solution.tracks, run3.solution.tracks);
    assert_eq!(run1.solution.vias, run3.solution.vias);
}
