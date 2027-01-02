use super::*;
use pcb_core::{LayerId, Nm, Rect, Track};
use pcb_drc::check_drc;

#[test]
fn renders_svg_with_layers_and_drc_markers() {
    let mut b = Board::builder("svg_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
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
    b.add_smd_circle_pad(
        "P3",
        Point::mm(10.0, 2.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    b.add_smd_circle_pad(
        "P4",
        Point::mm(10.0, 8.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 5.0),
                end: Point::mm(18.0, 5.0),
                width: board.rules.trace_width,
            },
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 2.0),
                end: Point::mm(10.0, 8.0),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![],
        zones: vec![],
    };
    let report = check_drc(&board, &sol);
    let svg = render_svg(
        &board,
        Some(&sol),
        Some(&report),
        None,
        &SvgOptions::default(),
    );

    assert!(svg.starts_with("<svg "));
    assert!(svg.ends_with("</svg>\n"));
    assert!(svg.contains(r#"id="tracks-F.Cu""#));
    assert!(svg.contains(r#"id="drc-violations""#));
    assert!(svg.contains("FAIL"));
}

#[test]
fn stackup_layer_colors_distinguish_two_and_four_layer_boards() {
    let outline = Rect::from_mm(0.0, 0.0, 20.0, 10.0);

    // 1-layer board: top only, out-of-range falls back to unknown.
    assert_eq!(stackup_layer_color(0, 1), "#ef4444");
    assert_eq!(stackup_layer_color(1, 1), "#94a3b8");
    assert_eq!(stackup_layer_color(0, 0), "#94a3b8");

    // 2-layer board: F.Cu red, B.Cu blue.
    let two = Board::builder("two", outline).layers(2).build();
    assert_eq!(layer_color(&two, LayerId(0)), "#ef4444");
    assert_eq!(layer_color(&two, LayerId(1)), "#3b82f6");
    assert_eq!(layer_color(&two, LayerId(9)), "#94a3b8");

    // 4-layer board: F.Cu red, In1 amber, In2 purple, B.Cu blue (at L3).
    let four = Board::builder("four", outline).layers(4).build();
    assert_eq!(layer_color(&four, LayerId(0)), "#ef4444");
    assert_eq!(layer_color(&four, LayerId(1)), "#eab308");
    assert_eq!(layer_color(&four, LayerId(2)), "#a855f7");
    assert_eq!(layer_color(&four, LayerId(3)), "#3b82f6");

    // Re-exported helpers match pcb_core directly.
    for idx in 0..=4 {
        assert_eq!(
            layer_color(&four, LayerId(idx)),
            pcb_core::layer_color(&four, LayerId(idx))
        );
        assert_eq!(
            stackup_layer_color(idx as usize, 4),
            pcb_core::stackup_layer_color(idx as usize, 4)
        );
    }

    // 7-layer board: inner layers cycle amber, purple, teal, pink, amber; bottom blue.
    assert_eq!(stackup_layer_color(1, 7), "#eab308");
    assert_eq!(stackup_layer_color(2, 7), "#a855f7");
    assert_eq!(stackup_layer_color(3, 7), "#14b8a6");
    assert_eq!(stackup_layer_color(4, 7), "#ec4899");
    assert_eq!(stackup_layer_color(5, 7), "#eab308");
    assert_eq!(stackup_layer_color(6, 7), "#3b82f6");

    // Rendered SVG on 4-layer board colors B.Cu blue and In1.Cu amber (not B.Cu amber!).
    let sol = RoutingSolution::new();
    let svg4 = render_svg(&four, Some(&sol), None, None, &SvgOptions::default());
    assert!(svg4.contains(r##"id="tracks-F.Cu" stroke="#ef4444""##));
    assert!(svg4.contains(r##"id="tracks-In1.Cu" stroke="#eab308""##));
    assert!(svg4.contains(r##"id="tracks-In2.Cu" stroke="#a855f7""##));
    assert!(svg4.contains(r##"id="tracks-B.Cu" stroke="#3b82f6""##));

    // Rendered SVG on 2-layer board colors F.Cu red and B.Cu blue.
    let svg2 = render_svg(&two, Some(&sol), None, None, &SvgOptions::default());
    assert!(svg2.contains(r##"id="tracks-F.Cu" stroke="#ef4444""##));
    assert!(svg2.contains(r##"id="tracks-B.Cu" stroke="#3b82f6""##));
}

#[test]
fn reference_grid_clips_to_board_substrate_polygon() {
    let rect_board = Board::builder("rect_board", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).build();
    let rect_svg = render_svg(&rect_board, None, None, None, &SvgOptions::default());
    assert!(!rect_svg.contains("<clipPath"));
    assert!(!rect_svg.contains("clip-path="));
    assert!(rect_svg.contains(r#"id="grid-1mm""#));

    let l_poly = pcb_core::Polygon::new(vec![
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0),
        Point::mm(20.0, 5.0),
        Point::mm(10.0, 5.0),
        Point::mm(10.0, 10.0),
        Point::mm(0.0, 10.0),
    ]);
    let l_board = Board::builder("l_board", Rect::from_mm(0.0, 0.0, 20.0, 10.0))
        .outline_polygon(l_poly)
        .build();
    let l_svg = render_svg(&l_board, None, None, None, &SvgOptions::default());
    assert!(l_svg.contains(r#"<defs><clipPath id="board-substrate-clip"><polygon points=""#));
    assert!(l_svg.contains("</clipPath></defs>"));
    assert!(
        l_svg.contains(r##"id="grid-1mm" stroke="#1f3b2e" stroke-width="0.6" clip-path="url(#board-substrate-clip)""##),
        "expected grid-1mm to reference #board-substrate-clip, got:\n{l_svg}"
    );
}

#[test]
fn pad_label_mode_controls_pad_text_emission() {
    assert_eq!(PadLabelMode::default(), PadLabelMode::Auto { max_pads: 64 });
    assert_eq!(
        SvgOptions::default().pad_labels,
        PadLabelMode::Auto { max_pads: 64 }
    );

    let make_board = |pad_count: usize| {
        let mut b = Board::builder("pads_test", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
        let n1 = b.add_net("N1");
        for i in 0..pad_count {
            let x = 2.0 + (i % 10) as f64 * 3.0;
            let y = 2.0 + (i / 10) as f64 * 3.0;
            b.add_smd_circle_pad(
                format!("PAD_{i}"),
                Point::mm(x, y),
                Nm::from_mm(1.0),
                LayerId::TOP,
                Some(n1),
            );
        }
        b.build()
    };

    fn pad_labels_group(svg: &str) -> Option<&str> {
        let start = svg.find(r#"<g id="pad-labels">"#)?;
        let rest = &svg[start..];
        let end = rest.find("  </g>").expect("unclosed pad-labels group");
        Some(&rest[..end])
    }

    // Auto boundary: 64 pads -> labels shown; 65 pads -> labels hidden.
    let b64 = make_board(64);
    let svg64 = render_svg(&b64, None, None, None, &SvgOptions::default());
    let labels64 = pad_labels_group(&svg64).expect("expected pad-labels at 64 pads");
    assert!(labels64.contains(">PAD_0</text>"));
    assert!(labels64.contains(">PAD_63</text>"));

    let b65 = make_board(65);
    let svg65_auto = render_svg(&b65, None, None, None, &SvgOptions::default());
    assert!(pad_labels_group(&svg65_auto).is_none());
    assert!(!svg65_auto.contains(">PAD_0</text>"));

    // Always (>64 pads): labels shown even at 65 pads.
    let opts_always = SvgOptions {
        pad_labels: PadLabelMode::Always,
        ..SvgOptions::default()
    };
    let svg65_always = render_svg(&b65, None, None, None, &opts_always);
    let labels65 = pad_labels_group(&svg65_always).expect("expected pad-labels with Always");
    assert!(labels65.contains(">PAD_0</text>"));
    assert!(labels65.contains(">PAD_64</text>"));

    // Never (<=64 pads): labels hidden even on a small 2-pad board.
    let b2 = make_board(2);
    let opts_never = SvgOptions {
        pad_labels: PadLabelMode::Never,
        ..SvgOptions::default()
    };
    let svg2_never = render_svg(&b2, None, None, None, &opts_never);
    assert!(pad_labels_group(&svg2_never).is_none());
    assert!(!svg2_never.contains(">PAD_0</text>"));

    // Custom Auto threshold: max_pads=1 hides labels on 2-pad board, max_pads=2 shows them.
    let opts_auto_1 = SvgOptions {
        pad_labels: PadLabelMode::Auto { max_pads: 1 },
        ..SvgOptions::default()
    };
    let svg2_auto_1 = render_svg(&b2, None, None, None, &opts_auto_1);
    assert!(pad_labels_group(&svg2_auto_1).is_none());
    assert!(!svg2_auto_1.contains(">PAD_0</text>"));
    let opts_auto_2 = SvgOptions {
        pad_labels: PadLabelMode::Auto { max_pads: 2 },
        ..SvgOptions::default()
    };
    assert!(
        pad_labels_group(&render_svg(&b2, None, None, None, &opts_auto_2))
            .expect("expected pad-labels at max_pads=2")
            .contains(">PAD_1</text>")
    );
}

#[test]
fn renders_hole_aware_zones_and_debug_polygon_primitives_with_evenodd_paths() {
    let mut b = Board::builder("zone_svg", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let board = b.build();

    let outer = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 18.0, 18.0));
    let hole = Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0));
    let sol = RoutingSolution {
        tracks: vec![],
        vias: vec![],
        zones: vec![pcb_core::FilledZone {
            net: gnd,
            layer: LayerId::BOTTOM,
            kind: pcb_core::FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![pcb_core::FilledPolygon::new(
                outer.clone(),
                vec![hole.clone()],
            )],
        }],
    };

    let mut dbg_layer = pcb_core::DebugLayer::new("dead-copper");
    dbg_layer.primitives.push(DebugPrimitive::Polygon {
        outer,
        holes: vec![hole],
        fill: "none".to_string(),
        stroke: Some("#f59e0b".to_string()),
        dashed: true,
        opacity: 0.75,
    });
    let mut overlay = DebugOverlay::new();
    overlay.push_layer(dbg_layer);

    let svg = render_svg(
        &board,
        Some(&sol),
        None,
        Some(&overlay),
        &SvgOptions::default(),
    );
    assert!(svg.contains(r#"id="zones-B.Cu""#));
    assert!(svg.contains(r#"fill-rule="evenodd"><title>Zone GND on B.Cu</title></path>"#));
    assert!(svg.contains(r#"id="debug-dead-copper""#));
    assert!(svg.contains(r##"fill-rule="evenodd" fill="none" fill-opacity="0.75" stroke="#f59e0b" stroke-opacity="0.75" stroke-width="1.2" stroke-dasharray="4 3"/>"##));
}

#[test]
fn renders_stitching_vias_without_drc_and_distinguishes_warning_vs_error_markers() {
    use pcb_core::{FilledPolygon, FilledZone, FilledZoneKind, Layer, LayerRole, Via};
    use pcb_drc::{DrcViolation, ViolationKind};

    let mut b = Board::builder("stitch_warn_svg", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 3.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G2",
        Point::mm(17.0, 3.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "S1",
        Point::mm(3.0, 17.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(17.0, 17.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(sig),
    );
    let mut board = b.build();
    board.layers[1] = Layer::with_role(LayerId(1), "B.Cu", LayerRole::Power);

    let sol = RoutingSolution {
        tracks: vec![
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(3.0, 17.0),
                end: Point::mm(10.0, 17.0),
                width: board.rules.trace_width,
            },
            Track {
                net: sig,
                layer: LayerId(1),
                start: Point::mm(10.0, 17.0),
                end: Point::mm(17.0, 17.0),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![
            // Signal via for SIG at (10, 17)
            Via {
                net: sig,
                position: Point::mm(10.0, 17.0),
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
            // Stitching via for GND at (10, 5) touching both F.Cu and B.Cu GND pours
            Via {
                net: gnd,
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
        ],
        zones: vec![
            FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 2.0, 18.0, 10.0,
                )))],
            },
            FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    2.0, 2.0, 18.0, 10.0,
                )))],
            },
        ],
    };

    // 1. Even with drc: None, stitching via is styled distinctly from signal via.
    let svg_no_drc = render_svg(&board, Some(&sol), None, None, &SvgOptions::default());
    assert!(svg_no_drc.contains(r#"data-via-kind="stitching"><title>Stitching Via"#));
    assert!(svg_no_drc.contains(r#"data-via-kind="signal"><title>Via"#));

    // 2. Warning-only DRC report (1 LayerRoleViolation + 2 ReferencePlaneVoid over y=17) ->
    //    PASS (3 warn) header + drc-warnings group (no drc-violations).
    let report_warn = check_drc(&board, &sol);
    assert!(report_warn.is_clean());
    assert_eq!(report_warn.warning_count(), 3);
    assert_eq!(
        report_warn
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
            .count(),
        2
    );
    let svg_warn = render_svg(
        &board,
        Some(&sol),
        Some(&report_warn),
        None,
        &SvgOptions::default(),
    );
    assert!(svg_warn.contains("PASS (3 warn)"));
    assert!(svg_warn.contains(r#"id="drc-warnings""#));
    assert!(!svg_warn.contains(r#"id="drc-violations""#));

    // 3. Mixed Error + Warning report -> FAIL (1 err, 3 warn) + both marker groups.
    let mut report_mixed = report_warn.clone();
    report_mixed.violations.push(DrcViolation {
        severity: Severity::Error,
        kind: ViolationKind::BoardEdge {
            actual_nm: 0,
            required_nm: 500_000,
            layer: LayerId(0),
            item: "track#0".into(),
        },
        location: Point::mm(1.0, 1.0),
        message: "synthetic error".into(),
    });
    let svg_mixed = render_svg(
        &board,
        Some(&sol),
        Some(&report_mixed),
        None,
        &SvgOptions::default(),
    );
    assert!(svg_mixed.contains("FAIL (1 err, 3 warn)"));
    assert!(svg_mixed.contains(r#"id="drc-warnings""#));
    assert!(svg_mixed.contains(r#"id="drc-violations""#));
}

#[test]
fn renders_neckdown_attribute_and_enriched_title_only_on_under_target_tracks() {
    let mut b = Board::builder("svg_neckdown", Rect::from_mm(0.0, 0.0, 20.0, 12.0));
    let vcc = b.add_net_with_rules("VCC", Some(Nm::from_mm(0.80)), None);
    let sig = b.add_net("SIG");
    let board = b.build();

    let sol = RoutingSolution {
        tracks: vec![
            // Under-target neckdown stub on wide net VCC (0.25mm < 0.80mm target)
            Track {
                net: vcc,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 4.0),
                end: Point::mm(4.0, 4.0),
                width: Nm::from_mm(0.25),
            },
            // Full-width trunk on wide net VCC (0.80mm == 0.80mm target)
            Track {
                net: vcc,
                layer: LayerId::TOP,
                start: Point::mm(4.0, 4.0),
                end: Point::mm(18.0, 4.0),
                width: Nm::from_mm(0.80),
            },
            // Full-width track on normal signal net SIG (0.25mm == 0.25mm target)
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 8.0),
                end: Point::mm(18.0, 8.0),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![],
        zones: vec![],
    };

    let svg = render_svg(&board, Some(&sol), None, None, &SvgOptions::default());

    // Layer-coded color is preserved on the tracks group.
    assert!(svg.contains(r##"id="tracks-F.Cu" stroke="#ef4444""##));

    // Neckdown track carries data-neckdown="true" and enriched target-width title.
    assert!(
        svg.contains(&format!(
            r#"data-neckdown="true"><title>{vcc} on F.Cu (0.250mm / target 0.800mm, neckdown)</title></line>"#
        )),
        "expected neckdown attribute and enriched title in SVG:\n{svg}"
    );
    assert_eq!(
        svg.matches(r#"data-neckdown="true""#).count(),
        1,
        "only the single under-target track should carry data-neckdown"
    );

    // Full-width tracks keep standard title and omit data-neckdown.
    assert!(
        svg.contains(&format!(
            r#"><title>{vcc} on F.Cu (0.800mm)</title></line>"#
        )),
        "expected standard title on full-width VCC trunk"
    );
    assert!(
        svg.contains(&format!(
            r#"><title>{sig} on F.Cu (0.250mm)</title></line>"#
        )),
        "expected standard title on full-width SIG track"
    );
}

#[test]
fn renders_copper_layers_bottom_to_top_with_per_layer_pads_and_post_copper_overlays() {
    use pcb_core::{FilledPolygon, FilledZone, FilledZoneKind, Via};
    use pcb_drc::{DrcViolation, RouteMetrics, ViolationKind};

    let mut b = Board::builder("zorder_4l", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
    let n1 = b.add_net("N1");
    let gnd = b.add_net("GND");

    // SMD pad on B.Cu (L3)
    b.add_smd_circle_pad(
        "B_SMD",
        Point::mm(4.0, 4.0),
        Nm::from_mm(1.2),
        LayerId(3),
        Some(n1),
    );
    // SMD pad on F.Cu (L0)
    b.add_smd_circle_pad(
        "F_SMD",
        Point::mm(26.0, 4.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(n1),
    );
    // Partial-layer drilled pad present on In1.Cu (L1) and F.Cu (L0) only
    b.add_pad(
        "PARTIAL_DRILL",
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.6),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(1)]),
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    // Through-Hole Pad (THT) spanning all copper layers
    b.add_tht_pad(
        "THT1",
        Point::mm(18.0, 10.0),
        Nm::from_mm(1.8),
        Nm::from_mm(0.9),
        Some(gnd),
    );
    // Non-Plated Through-Hole (NPTH): unconnected LayerSet::All with drill == diameter
    b.add_pad(
        "NPTH1",
        Point::mm(24.0, 16.0),
        PadShape::Circle {
            diameter: Nm::from_mm(3.0),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(3.0))),
    );
    let board = b.build();

    let make_zone = |layer: LayerId| FilledZone {
        net: gnd,
        layer,
        kind: FilledZoneKind::Pour,
        clearance: None,
        polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
            2.0, 2.0, 28.0, 18.0,
        )))],
    };
    let make_track = |layer: LayerId, y: f64| Track {
        net: n1,
        layer,
        start: Point::mm(4.0, y),
        end: Point::mm(26.0, y),
        width: board.rules.trace_width,
    };

    let sol = RoutingSolution {
        tracks: vec![
            make_track(LayerId(0), 6.0),
            make_track(LayerId(1), 8.0),
            make_track(LayerId(2), 12.0),
            make_track(LayerId(3), 14.0),
        ],
        vias: vec![Via {
            net: n1,
            position: Point::mm(15.0, 6.0),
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
        zones: vec![
            make_zone(LayerId(0)),
            make_zone(LayerId(1)),
            make_zone(LayerId(2)),
            make_zone(LayerId(3)),
        ],
    };

    let report = DrcReport {
        violations: vec![
            DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::BoardEdge {
                    actual_nm: 250_000,
                    required_nm: 500_000,
                    layer: LayerId(3),
                    item: "zone#0".into(),
                },
                location: Point::mm(5.0, 15.0),
                message: "synthetic warning".into(),
            },
            DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::BoardEdge {
                    actual_nm: 0,
                    required_nm: 500_000,
                    layer: LayerId(0),
                    item: "track#0".into(),
                },
                location: Point::mm(1.0, 1.0),
                message: "synthetic error".into(),
            },
        ],
        ratsnest: vec![(n1, Point::mm(4.0, 4.0), Point::mm(26.0, 4.0))],
        metrics: RouteMetrics::default(),
    };

    let svg = render_svg(
        &board,
        Some(&sol),
        Some(&report),
        None,
        &SvgOptions::default(),
    );

    let group_slice = |id: &str| -> &str {
        let needle = format!(r#"<g id="{id}""#);
        let start = svg
            .find(&needle)
            .unwrap_or_else(|| panic!("missing group {id} in SVG:\n{svg}"));
        let rest = &svg[start..];
        let end = rest
            .find("  </g>")
            .unwrap_or_else(|| panic!("unclosed group {id}"));
        &rest[..end]
    };

    // 1. Strict bottom-to-top copper layer ordering, followed by post-copper overlays.
    let ordered_ids = [
        "zones-B.Cu",
        "tracks-B.Cu",
        "pads-B.Cu",
        "zones-In2.Cu",
        "tracks-In2.Cu",
        "zones-In1.Cu",
        "tracks-In1.Cu",
        "pads-In1.Cu",
        "zones-F.Cu",
        "tracks-F.Cu",
        "pads-F.Cu",
        "pads-tht",
        "pad-drills",
        "pad-labels",
        "vias",
        "ratsnest",
        "drc-warnings",
        "drc-violations",
    ];
    let mut prev_pos = 0usize;
    for id in ordered_ids {
        let needle = format!(r#"<g id="{id}""#);
        let pos = svg
            .find(&needle)
            .unwrap_or_else(|| panic!("missing group {id} in SVG:\n{svg}"));
        assert!(
            pos > prev_pos,
            "expected <g id=\"{id}\"> (offset {pos}) after previous group (offset {prev_pos})"
        );
        prev_pos = pos;
    }

    // In2.Cu has no SMD or partial-layer pads, so no empty pads-In2.Cu group is emitted.
    assert!(!svg.contains(r#"<g id="pads-In2.Cu""#));

    // 2. Per-layer pad membership and stackup layer colors.
    let pads_b = group_slice("pads-B.Cu");
    assert!(pads_b.contains(r##"fill="#3b82f6""##));
    assert!(pads_b.contains("<title>B_SMD (N1)</title>"));
    assert!(!pads_b.contains("PARTIAL_DRILL"));
    assert!(!pads_b.contains("THT1"));

    let pads_in1 = group_slice("pads-In1.Cu");
    assert!(pads_in1.contains(r##"fill="#eab308""##));
    assert!(pads_in1.contains("<title>PARTIAL_DRILL (N1)</title>"));
    assert!(!pads_in1.contains("B_SMD"));
    assert!(!pads_in1.contains("F_SMD"));

    let pads_f = group_slice("pads-F.Cu");
    assert!(pads_f.contains(r##"fill="#ef4444""##));
    assert!(pads_f.contains("<title>F_SMD (N1)</title>"));
    assert!(pads_f.contains("<title>PARTIAL_DRILL (N1)</title>"));
    assert!(!pads_f.contains("B_SMD"));
    assert!(!pads_f.contains("THT1"));

    // 3. THT + NPTH annular rings live in pads-tht in gold; drills live in pad-drills.
    let pads_tht = group_slice("pads-tht");
    assert!(pads_tht.contains(r##"fill="#d4a017""##));
    assert!(pads_tht.contains("<title>THT1 (GND)</title>"));
    assert!(pads_tht.contains("<title>NPTH1 (NC)</title>"));
    assert!(!pads_tht.contains("PARTIAL_DRILL"));
    assert!(!pads_tht.contains("B_SMD"));

    let pad_drills = group_slice("pad-drills");
    assert_eq!(
        pad_drills.matches(r##"fill="#0f172a"/>"##).count(),
        3,
        "expected drills for PARTIAL_DRILL, THT1, and NPTH1 in pad-drills:\n{pad_drills}"
    );

    // 4. Pad labels are emitted once per pad after all copper and drills.
    let pad_labels = group_slice("pad-labels");
    for name in ["B_SMD", "F_SMD", "PARTIAL_DRILL", "THT1", "NPTH1"] {
        assert_eq!(
            pad_labels.matches(&format!(">{name}</text>")).count(),
            1,
            "expected exactly one label for {name} in pad-labels:\n{pad_labels}"
        );
    }
}

#[test]
fn switches_to_stacked_two_row_header_on_narrow_boards_when_text_would_collide() {
    use pcb_drc::RouteMetrics;

    fn header_group(svg: &str) -> &str {
        let start = svg.find(r#"<g id="header""#).expect("missing header group");
        let rest = &svg[start..];
        let end = rest.find("  </g>").expect("unclosed header group");
        &rest[..end]
    }

    // Narrow tall Eurorack-style board (20mm x 100mm): auto-scales so svg_w clamps to 420.0.
    let narrow = Board::builder("envelope_follower", Rect::from_mm(0.0, 0.0, 20.0, 100.0))
        .layers(2)
        .build();
    let drc = DrcReport {
        violations: vec![],
        ratsnest: vec![],
        metrics: RouteMetrics {
            total_nets: 12,
            routed_nets: 12,
            total_wirelength_mm: 140.0,
            via_count: 4,
            ..RouteMetrics::default()
        },
    };

    // 1. Short title without DRC on narrow board fits in single row (34.0 px).
    let short_opts = SvgOptions {
        title: Some("ef".to_string()),
        ..SvgOptions::default()
    };
    let svg_single = render_svg(&narrow, None, None, None, &short_opts);
    let hdr_single = header_group(&svg_single);
    assert!(
        hdr_single.contains(r#"width="420.00" height="34.00""#),
        "expected 34.00px single-row header:\n{hdr_single}"
    );
    assert!(hdr_single.contains(r#"x="12" y="22""#));
    assert!(hdr_single.contains(r#"x="408.00" y="22""#));
    assert!(hdr_single.contains(r#"text-anchor="end""#));
    assert!(
        svg_single.contains(r#"viewBox="0 0 420.00 1234.00""#),
        "expected single-row viewBox height 1234.00:\n{svg_single}"
    );

    // 2. Long title + DRC status badge on narrow board exceeds svg_w - 32.0 -> 52.0px stacked header.
    let long_opts = SvgOptions {
        title: Some("pour-pipeline(shape-router) :: envelope_follower".to_string()),
        ..SvgOptions::default()
    };
    let svg_stacked = render_svg(&narrow, None, Some(&drc), None, &long_opts);
    let hdr_stacked = header_group(&svg_stacked);
    assert!(
        hdr_stacked.contains(r#"width="420.00" height="52.00""#),
        "expected 52.00px two-row stacked header:\n{hdr_stacked}"
    );
    assert!(
        hdr_stacked.contains(
            r##"<text x="12" y="20" fill="#f8fafc" font-size="13" font-weight="600">pour-pipeline(shape-router) :: envelope_follower</text>"##
        ),
        "expected title on row 1:\n{hdr_stacked}"
    );
    assert!(
        hdr_stacked.contains(
            r##"<text x="12" y="40" fill="#4ade80" font-size="12">PASS | nets 12/12 | len 140.00mm | vias 4</text>"##
        ),
        "expected left-aligned status badge on row 2:\n{hdr_stacked}"
    );
    assert!(
        !hdr_stacked.contains(r#"text-anchor="end""#),
        "stacked status badge must be left-aligned, not right-anchored:\n{hdr_stacked}"
    );
    // Total height and board Y origin both shift down by +18.0px (52.0 - 34.0).
    assert!(
        svg_stacked.contains(r#"viewBox="0 0 420.00 1252.00""#),
        "expected stacked viewBox height 1252.00:\n{svg_stacked}"
    );
    // Board top Y = margin * scale + header_px = 2 * (1200/104) + 52 = 75.08 (vs 57.08 single-row).
    assert!(
        svg_single.contains(r#"<rect x="23.08" y="57.08""#),
        "expected single-row board rect at y=57.08"
    );
    assert!(
        svg_stacked.contains(r#"<rect x="23.08" y="75.08""#),
        "expected stacked board rect shifted to y=75.08"
    );

    // 3. Same long title + DRC badge on a wide board (60mm x 30mm -> svg_w = 1200.0) stays single-row.
    let wide = Board::builder("wide_board", Rect::from_mm(0.0, 0.0, 60.0, 30.0))
        .layers(2)
        .build();
    let svg_wide = render_svg(&wide, None, Some(&drc), None, &long_opts);
    let hdr_wide = header_group(&svg_wide);
    assert!(
        hdr_wide.contains(r#"width="1200.00" height="34.00""#),
        "wide board should keep 34.00px single-row header:\n{hdr_wide}"
    );
    assert!(hdr_wide.contains(r#"text-anchor="end""#));

    // 4. Exact threshold crossing on narrow board (svg_w = 420.0, threshold = 388.0):
    // Badge "2 layers | 0 nets | 0 pads" is 26 chars (~192.4px); 24-char title fits, 25-char stacks.
    let fit_opts = SvgOptions {
        title: Some("a".repeat(24)),
        ..SvgOptions::default()
    };
    let overflow_opts = SvgOptions {
        title: Some("a".repeat(25)),
        ..SvgOptions::default()
    };
    assert!(
        header_group(&render_svg(&narrow, None, None, None, &fit_opts))
            .contains(r#"height="34.00""#),
        "24-char title + 26-char badge should fit on one row at svg_w=420"
    );
    assert!(
        header_group(&render_svg(&narrow, None, None, None, &overflow_opts))
            .contains(r#"height="52.00""#),
        "25-char title + 26-char badge should stack to two rows at svg_w=420"
    );
}

#[test]
fn renders_slotted_oval_drills_and_offset_pad_copper() {
    let mut b = Board::builder("svg_slotted_offset", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("N1");
    b.add_pad_with_offset(
        "SLOT_OFF",
        Point::mm(10.0, 5.0),
        Point::mm(1.0, 0.0),
        PadShape::Circle {
            diameter: Nm::from_mm(3.0),
        },
        90_000,
        LayerSet::All,
        Some(n1),
        Some(pcb_core::DrillShape::Oval {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(2.0),
        }),
    );
    let board = b.build();
    let svg = render_svg(&board, None, None, None, &SvgOptions::default());

    let pad_drills = svg
        .split_once(r#"<g id="pad-drills">"#)
        .and_then(|(_, rest)| rest.split_once("</g>"))
        .map(|(g, _)| g)
        .expect("missing pad-drills group");
    assert!(
        pad_drills.contains("<rect ")
            && pad_drills.contains(r#"transform="rotate(-90.000 "#)
            && pad_drills.contains(r##"fill="#0f172a""##),
        "expected rotated oval drill rect in pad-drills:\n{pad_drills}"
    );

    let pads_tht = svg
        .split_once(r#"<g id="pads-tht">"#)
        .and_then(|(_, rest)| rest.split_once("</g>"))
        .map(|(g, _)| g)
        .expect("missing pads-tht group");
    assert!(
        pads_tht.contains("<title>SLOT_OFF (N1)</title>"),
        "expected offset copper pad in pads-tht:\n{pads_tht}"
    );
}

#[test]
fn renders_polygonal_trapezoid_and_custom_pads() {
    let mut b = Board::builder("poly_svg", Rect::from_mm(0.0, 0.0, 20.0, 12.0));
    let n1 = b.add_net("N1");
    b.add_pad(
        "U1.TRAP",
        Point::mm(6.0, 6.0),
        PadShape::Polygons(vec![Polygon::new(vec![
            Point::mm(-2.0, -1.5),
            Point::mm(2.0, -0.5),
            Point::mm(2.0, 0.5),
            Point::mm(-2.0, 1.5),
        ])]),
        0,
        LayerSet::Single(LayerId::TOP),
        Some(n1),
        None,
    );
    b.add_pad(
        "U1.CUST",
        Point::mm(14.0, 6.0),
        PadShape::Polygons(vec![
            Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 0.5, 1.5)),
            Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 1.5, 0.5)),
        ]),
        90_000,
        LayerSet::Single(LayerId::TOP),
        Some(n1),
        None,
    );
    let board = b.build();
    let svg = render_svg(&board, None, None, None, &SvgOptions::default());
    assert!(
        svg.contains("<polygon points=") && svg.contains("<title>U1.TRAP (N1)</title>"),
        "expected trapezoid <polygon> in SVG"
    );
    assert_eq!(
        svg.matches("<title>U1.CUST (N1)</title>").count(),
        2,
        "expected 2 <polygon> elements for 2-primitive custom pad"
    );
}

#[test]
fn emits_data_diff_pair_on_diff_pair_tracks_and_vias_only() {
    use pcb_core::{DiffPair, DiffPairId, Via};

    let mut b = Board::builder("dp_svg", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(2);
    let usb_p = b.add_net("USB_D+");
    let usb_n = b.add_net("USB_D-");
    let sig = b.add_net("SIG");
    let mut board = b.build();
    board.diff_pairs.push(DiffPair {
        id: DiffPairId(0),
        name: "USB&<D>".into(),
        pos: usb_p,
        neg: usb_n,
        trace_width: Nm::from_mm(0.25),
        coupled_gap: Nm::from_mm(0.15),
        via_gap: Nm::from_mm(0.25),
        intra_pair_clearance: None,
        gap_rules: Vec::new(),
        uncoupled_rules: Vec::new(),
    });

    let sol = RoutingSolution {
        tracks: vec![
            // Standard-width diff-pair positive track
            Track {
                net: usb_p,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 4.0),
                end: Point::mm(10.0, 4.0),
                width: board.rules.trace_width,
            },
            // Neckdown diff-pair negative track
            Track {
                net: usb_n,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 4.5),
                end: Point::mm(10.0, 4.5),
                width: Nm::from_mm(0.15),
            },
            // Single-ended track (must NOT get data-diff-pair)
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 8.0),
                end: Point::mm(10.0, 8.0),
                width: board.rules.trace_width,
            },
        ],
        vias: vec![
            Via::standard(
                usb_p,
                Point::mm(10.0, 4.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                LayerId::TOP,
                LayerId(1),
            ),
            Via::standard(
                sig,
                Point::mm(10.0, 8.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                LayerId::TOP,
                LayerId(1),
            ),
        ],
        zones: vec![],
    };

    let svg = render_svg(&board, Some(&sol), None, None, &SvgOptions::default());

    let tracks_group = svg
        .split_once(r#"<g id="tracks-F.Cu""#)
        .and_then(|(_, rest)| rest.split_once("</g>"))
        .map(|(g, _)| g)
        .expect("missing tracks-F.Cu group");
    let lines: Vec<&str> = tracks_group
        .lines()
        .filter(|l| l.contains("<line "))
        .collect();
    assert_eq!(lines.len(), 3);
    assert!(
        lines[0].contains(r#"data-diff-pair="USB&amp;&lt;D&gt;""#),
        "expected XML-escaped data-diff-pair on pos track: {}",
        lines[0]
    );
    assert!(
        lines[1].contains(r#"data-neckdown="true""#)
            && lines[1].contains(r#"data-diff-pair="USB&amp;&lt;D&gt;""#),
        "expected data-diff-pair alongside data-neckdown on neg track: {}",
        lines[1]
    );
    assert!(
        !lines[2].contains("data-diff-pair"),
        "single-ended track must omit data-diff-pair: {}",
        lines[2]
    );

    let vias_group = svg
        .split_once(r#"<g id="vias">"#)
        .and_then(|(_, rest)| rest.split_once("</g>"))
        .map(|(g, _)| g)
        .expect("missing vias group");
    let via_circles: Vec<&str> = vias_group
        .lines()
        .filter(|l| l.contains("<circle "))
        .collect();
    // 2 vias * 2 circles each (outer ring + inner drill) = 4 circles
    assert_eq!(via_circles.len(), 4);
    assert!(
        via_circles[0].contains(r#"data-diff-pair="USB&amp;&lt;D&gt;""#),
        "expected data-diff-pair on diff-pair via outer circle: {}",
        via_circles[0]
    );
    assert!(
        !via_circles[1].contains("data-diff-pair"),
        "inner drill circle must omit data-diff-pair: {}",
        via_circles[1]
    );
    assert!(
        !via_circles[2].contains("data-diff-pair"),
        "single-ended via must omit data-diff-pair: {}",
        via_circles[2]
    );
    assert!(
        !via_circles[3].contains("data-diff-pair"),
        "single-ended via drill must omit data-diff-pair: {}",
        via_circles[3]
    );
}
