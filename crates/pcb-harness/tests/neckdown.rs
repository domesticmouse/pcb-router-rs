use pcb_core::{
    Board, DesignRules, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect, Router, ZoneOutline,
};
use pcb_drc::check_drc;
use pcb_harness::{HarnessConfig, Scenario, run_scenario};
use pcb_io::KicadExportOptions;
use pcb_pour::PourPipeline;
use pcb_router_grid::GridRouter;
use pcb_svg::SvgOptions;

fn no_output_cfg() -> HarnessConfig {
    HarnessConfig {
        output_dir: None,
        svg_options: SvgOptions::default(),
        write_reference_svgs: false,
        jobs: None,
        kicad_export_dir: None,
        kicad_export_options: KicadExportOptions::default(),
    }
}

/// Synthetic fine-pitch pad-entry Neckdown verification:
/// A `0.8 mm` power net enters a tight `0.5 mm`-pitch SMD row (`0.25 mm` tall pads with
/// `0.15 mm` clearance) flanked by two signal pads. Full `0.8 mm` width cannot legally enter
/// the fine-pitch pad without violating clearance to the neighboring pads, so the router must
/// emit a short necked pad-entry stub while keeping the main trunk at full `0.8 mm`.
#[test]
fn synthetic_fine_pitch_pad_entry_neckdown_preserves_full_width_trunk() {
    let mut b = Board::builder("fine_pitch_neckdown", Rect::from_mm(0.0, 0.0, 24.0, 16.0)).rules(
        DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            via_diameter: Nm::from_um(500),
            via_drill: Nm::from_um(250),
            edge_clearance: Nm::from_um(300),
            min_trace_width: Some(Nm::from_um(150)),
            min_clearance: Some(Nm::from_um(150)),
            min_via_diameter: Some(Nm::from_um(400)),
            min_via_drill: Some(Nm::from_um(200)),
            min_via_annular_ring: Some(Nm::from_um(100)),
            min_hole_clearance: None,
            min_hole_to_hole: None,
            via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
            via_protection: pcb_core::ViaProtection::default(),
            allow_blind_buried_vias: false,
            allow_microvias: false,
            min_microvia_diameter: None,
            min_microvia_drill: None,
            min_resolved_spokes: None,
            ..DesignRules::default()
        },
    );

    let sig_a = b.add_net("SIG_A");
    let pwr = b.add_net("PWR_5V");
    let sig_b = b.add_net("SIG_B");

    // 0.5 mm pitch SMD row at x = 6.0 mm: 0.80 mm x 0.25 mm pads (gap = 0.25 mm >= 0.15 mm clearance).
    b.add_smd_rect_pad(
        "U1.1",
        Point::mm(6.0, 7.5),
        Nm::from_um(800),
        Nm::from_um(250),
        LayerId::TOP,
        Some(sig_a),
    );
    b.add_smd_rect_pad(
        "U1.2",
        Point::mm(6.0, 8.0),
        Nm::from_um(800),
        Nm::from_um(250),
        LayerId::TOP,
        Some(pwr),
    );
    b.add_smd_rect_pad(
        "U1.3",
        Point::mm(6.0, 8.5),
        Nm::from_um(800),
        Nm::from_um(250),
        LayerId::TOP,
        Some(sig_b),
    );

    // Far-side pads in open space.
    b.add_smd_circle_pad(
        "J_SIG_A",
        Point::mm(19.0, 4.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig_a),
    );
    b.add_smd_circle_pad(
        "J_PWR",
        Point::mm(19.0, 8.0),
        Nm::from_mm(1.4),
        LayerId::TOP,
        Some(pwr),
    );
    b.add_smd_circle_pad(
        "J_SIG_B",
        Point::mm(19.0, 12.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig_b),
    );

    let mut board = b.build();
    let target_w = Nm::from_um(800);
    let pwr_net = board.nets.iter_mut().find(|n| n.id == pwr).unwrap();
    pwr_net.trace_width = Some(target_w);
    pwr_net.min_trace_width = Some(Nm::from_um(150));

    let scenario = Scenario {
        id: "fine_pitch_neckdown",
        description: "0.8mm power net entering a 0.5mm-pitch SMD row.",
        board: board.clone(),
    };

    let router = GridRouter::default();
    let outcome = run_scenario(&router, &scenario, &no_output_cfg());
    assert!(
        outcome.error.is_none(),
        "router returned error: {:?}",
        outcome.error
    );
    assert_eq!(
        outcome.drc.error_count(),
        0,
        "expected 0 DRC errors, got: {:?}",
        outcome.drc.violations
    );
    assert_eq!(
        outcome.drc.warning_count(),
        0,
        "expected 0 DRC warnings, got: {:?}",
        outcome.drc.violations
    );
    assert_eq!(
        outcome.drc.metrics.routed_nets,
        outcome.drc.metrics.total_nets
    );

    // Width-fidelity metrics: neckdown occurred, remained bounded, and trunk stayed wide.
    assert!(
        outcome.drc.metrics.under_target_track_count > 0,
        "expected at least one necked pad-entry track, metrics: {:?}",
        outcome.drc.metrics
    );
    assert!(
        outcome.drc.metrics.under_target_wirelength_mm > 0.0
            && outcome.drc.metrics.under_target_wirelength_mm <= 4.0,
        "expected bounded under_target_wirelength_mm in (0, 4.0], got {:.3}mm",
        outcome.drc.metrics.under_target_wirelength_mm
    );
    let compliance = outcome
        .drc
        .metrics
        .wide_net_target_compliance_pct
        .expect("wide net PWR_5V must report compliance percentage");
    assert!(
        compliance > 50.0 && compliance < 100.0,
        "expected partial compliance (full trunk + short neckdown stub), got {compliance:.1}%"
    );

    // Directly confirm the routed solution contains full 0.8 mm trunk segments on PWR_5V.
    let output = router.route(&board).expect("route should succeed");
    let pwr_tracks: Vec<_> = output
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == pwr)
        .collect();
    assert!(
        pwr_tracks.iter().any(|t| t.width == target_w),
        "expected full 0.8mm trunk segments on PWR_5V, widths: {:?}",
        pwr_tracks
            .iter()
            .map(|t| t.width.as_mm())
            .collect::<Vec<_>>()
    );
    assert!(
        pwr_tracks.iter().any(|t| t.width < target_w),
        "expected necked stub segments on PWR_5V"
    );
}

/// Synthetic Plane Fanout escape-stub Neckdown verification:
/// A `0.8 mm` inner Split Plane net fans out from a narrow (`0.25 mm`) outer-layer SMD pad
/// flanked by `0.5 mm`-pitch neighbor pads on `F.Cu`. The escape stub must step down the
/// canonical `Board::neckdown_width_ladder` and pass DRC with `0` errors and `0` warnings.
#[test]
fn synthetic_plane_fanout_escape_stub_neckdown_uses_ladder_width() {
    let mut b = Board::builder("plane_fanout_neckdown", Rect::from_mm(0.0, 0.0, 24.0, 18.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ])
        .rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            via_diameter: Nm::from_um(500),
            via_drill: Nm::from_um(250),
            edge_clearance: Nm::from_um(300),
            min_trace_width: Some(Nm::from_um(150)),
            min_clearance: Some(Nm::from_um(150)),
            min_via_diameter: Some(Nm::from_um(400)),
            min_via_drill: Some(Nm::from_um(200)),
            min_via_annular_ring: Some(Nm::from_um(100)),
            min_hole_clearance: None,
            min_hole_to_hole: None,
            via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
            via_protection: pcb_core::ViaProtection::default(),
            allow_blind_buried_vias: false,
            allow_microvias: false,
            min_microvia_diameter: None,
            min_microvia_drill: None,
            min_resolved_spokes: None,
            ..DesignRules::default()
        });

    let vcc = b.add_net("VCC_PWR");
    let vdd = b.add_net("VDD_AUX");
    let sig_a = b.add_net("SIG_A");
    let sig_b = b.add_net("SIG_B");

    // 0.5 mm pitch SMD row on F.Cu at x = 6.0 mm: narrow VCC_PWR pad flanked by SIG_A & SIG_B.
    b.add_smd_rect_pad(
        "U1.1",
        Point::mm(6.0, 8.5),
        Nm::from_um(800),
        Nm::from_um(250),
        LayerId(0),
        Some(sig_a),
    );
    let narrow_vcc_pad_id = b.add_smd_rect_pad(
        "U1.2",
        Point::mm(6.0, 9.0),
        Nm::from_um(800),
        Nm::from_um(250),
        LayerId(0),
        Some(vcc),
    );
    b.add_smd_rect_pad(
        "U1.3",
        Point::mm(6.0, 9.5),
        Nm::from_um(800),
        Nm::from_um(250),
        LayerId(0),
        Some(sig_b),
    );

    // Second VCC_PWR pad inside the left Split Plane.
    b.add_tht_pad(
        "J_VCC",
        Point::mm(3.0, 14.5),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );

    // Right Split Plane (VDD_AUX) pads.
    b.add_tht_pad(
        "J_VDD1",
        Point::mm(16.0, 6.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vdd),
    );
    b.add_tht_pad(
        "J_VDD2",
        Point::mm(20.0, 12.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vdd),
    );

    // Far-side signal pads.
    b.add_smd_circle_pad(
        "J_SIG_A",
        Point::mm(18.0, 3.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_a),
    );
    b.add_smd_circle_pad(
        "J_SIG_B",
        Point::mm(18.0, 15.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_b),
    );

    // Split Plane on In1.Cu: VCC_PWR on left (0.5..11.5), VDD_AUX on right (12.5..23.5).
    b.add_zone_outline(ZoneOutline::new(
        vcc,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 11.5, 17.5)),
        Nm::from_um(200),
    ));
    b.add_zone_outline(ZoneOutline::new(
        vdd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(12.5, 0.5, 23.5, 17.5)),
        Nm::from_um(200),
    ));

    let mut board = b.build();
    let target_w = Nm::from_um(800);
    let vcc_net = board.nets.iter_mut().find(|n| n.id == vcc).unwrap();
    vcc_net.trace_width = Some(target_w);
    vcc_net.min_trace_width = Some(Nm::from_um(150));

    let narrow_pad = board
        .pads
        .iter()
        .find(|p| p.id == narrow_vcc_pad_id)
        .unwrap()
        .clone();
    let ladder = board.neckdown_width_ladder(vcc, &narrow_pad);
    assert!(
        ladder.len() >= 2 && ladder[0] == target_w,
        "expected descending neckdown ladder starting at 0.8mm, got: {ladder:?}"
    );

    let pipeline = PourPipeline::new(GridRouter::default());
    let output = pipeline
        .route(&board)
        .expect("pour pipeline should succeed");
    let drc = check_drc(&board, &output.solution);
    assert_eq!(
        drc.error_count(),
        0,
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
    assert!(
        !drc.violations.iter().any(|v| matches!(
            v.kind,
            pcb_drc::ViolationKind::DeadCopperIsland { .. }
                | pcb_drc::ViolationKind::LayerRoleViolation { .. }
        )),
        "expected 0 DeadCopperIsland/LayerRoleViolation warnings, got: {:?}",
        drc.violations
    );
    assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
    assert!(
        drc.metrics.zone_count >= 2,
        "expected both split plane zones to be filled"
    );

    // Find the escape stub attached to U1.2 on F.Cu and verify its width is a stepped-down
    // ladder width (< 0.8 mm).
    let vcc_stubs: Vec<_> = output
        .solution
        .tracks
        .iter()
        .filter(|t| t.net == vcc && t.layer == LayerId(0))
        .collect();
    assert!(
        !vcc_stubs.is_empty(),
        "expected Plane Fanout escape stub for narrow F.Cu SMD pad U1.2"
    );
    let necked_stub = vcc_stubs
        .iter()
        .find(|t| t.width < target_w)
        .expect("expected necked escape stub narrower than 0.8mm target");
    assert!(
        ladder.contains(&necked_stub.width),
        "escape stub width {:?} must be selected from board.neckdown_width_ladder ({ladder:?})",
        necked_stub.width
    );
    assert!(drc.metrics.under_target_track_count > 0);
}
