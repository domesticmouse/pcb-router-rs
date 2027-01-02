use std::fs;
use std::path::Path;

use pcb_core::{LayerId, Nm, PadId, PadShape};
use pcb_drc::check_drc;
use pcb_io::{
    DesignRulesOverride, KicadError, KicadLoadOptions, NetRuleOverride, RuleSource,
    load_kicad_pcb_file, parse_kicad_pcb_str,
};

const SAMPLE_KICAD_8: &str = r#"(kicad_pcb
  (version 20240108)
  (generator "pcbnew")
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 1 "SIG1")
  (net 2 "GND")

  (gr_line (start 100 100) (end 120 100) (layer "Edge.Cuts"))
  (gr_line (start 120 100) (end 120 112) (layer "Edge.Cuts"))
  (gr_arc (start 120 112) (mid 119.4142 113.4142) (end 118 114) (layer "Edge.Cuts"))
  (gr_line (start 118 114) (end 100 114) (layer "Edge.Cuts"))
  (gr_line (start 100 114) (end 100 100) (layer "Edge.Cuts"))

  (gr_circle (center 110 103) (end 111 103) (layer "Edge.Cuts"))

  (footprint "Test:U1"
    (at 104 108 90)
    (property "Reference" "U1")
    (pad "1" smd roundrect (at 0 0 90) (size 1.6 0.8) (roundrect_rratio 0.25) (layers "F.Cu" "F.Paste" "F.Mask") (net 1 "SIG1"))
    (pad "2" thru_hole oval (at 0 3 90) (size 1.6 1.2) (drill 0.7) (layers "*.Cu" "*.Mask") (net 2 "GND"))
  )
  (footprint "Test:J1"
    (at 116 108)
    (property "Reference" "J1")
    (pad "1" smd circle (at 0 0) (size 1.2 1.2) (layers "F.Cu") (net 1 "SIG1"))
    (pad "2" thru_hole circle (at 0 3) (size 1.4 1.4) (drill 0.7) (layers "*.Cu") (net 2 "GND"))
  )

  (zone
    (net 0)
    (layer "F.Cu")
    (name "ANTENNA_KO")
    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed))
    (polygon (pts (xy 109 106) (xy 111 106) (xy 111 108) (xy 109 108)))
  )

  (segment (start 104 108) (end 108 110) (width 0.25) (layer "F.Cu") (net 1))
  (arc (start 108 110) (mid 110 110.5) (end 112 110) (width 0.25) (layer "F.Cu") (net 1))
  (segment (start 112 110) (end 116 108) (width 0.25) (layer "F.Cu") (net 1))

  (zone
    (net 2)
    (net_name "GND")
    (layer "B.Cu")
    (connect_pads (clearance 0.2))
    (polygon (pts (xy 101 101) (xy 119 101) (xy 119 113) (xy 101 113)))
    (filled_polygon
      (layer "B.Cu")
      (pts (xy 101 105) (xy 119 105) (xy 119 113) (xy 101 113))
    )
  )
)"#;

#[test]
fn loads_complex_kicad_board_and_reference_passes_drc() {
    let loaded = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &KicadLoadOptions::default())
        .expect("should parse valid KiCad 8 board");

    assert_eq!(loaded.metadata.format_version, Some(20240108));
    assert_eq!(loaded.board.layers.len(), 2);
    assert_eq!(loaded.board.nets.len(), 2);
    assert_eq!(loaded.board.pads.len(), 4);
    assert!(loaded.board.outline_polygon.is_some());
    assert_eq!(loaded.board.cutouts.len(), 1);
    assert_eq!(loaded.board.keepouts.len(), 1);
    assert_eq!(loaded.board.zones.len(), 1);
    assert_eq!(loaded.reference.zones.len(), 1);
    assert!(loaded.metadata.arcs_count == 1);
    assert!(loaded.reference.tracks.len() > 2); // arc tessellated into multiple tracks
    assert!(loaded.board.validate().is_ok());

    // Reference routing (tracks + arc + B.Cu GND zone fill) must pass independent DRC!
    let report = check_drc(&loaded.board, &loaded.reference);
    assert!(
        report.is_clean(),
        "reference routing should pass DRC cleanly, got: {:?}",
        report.violations
    );
    assert_eq!(report.metrics.routed_nets, 2);
    assert_eq!(report.metrics.total_nets, 2);
}

#[test]
fn kicad_pro_rules_override_defaults() {
    let pro = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "min_track_width": 0.127,
                    "min_clearance": 0.127,
                    "min_via_diameter": 0.45,
                    "min_through_hole_diameter": 0.2,
                    "min_via_annular_width": 0.1,
                    "min_hole_clearance": 0.25,
                    "min_hole_to_hole": 0.3,
                    "min_copper_edge_clearance": 0.3
                }
            }
        },
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "track_width": 0.35,
                    "clearance": 0.25,
                    "via_diameter": 0.8,
                    "via_drill": 0.4
                }
            ]
        }
    }"#;
    let loaded =
        parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded.metadata.rule_source, RuleSource::KicadPro);
    // DRC Floors come from `board.design_settings.rules`.
    assert_eq!(loaded.board.rules.min_trace_width, Some(Nm::from_mm(0.127)));
    assert_eq!(loaded.board.rules.min_clearance, Some(Nm::from_mm(0.127)));
    assert_eq!(loaded.board.rules.min_via_diameter, Some(Nm::from_mm(0.45)));
    assert_eq!(loaded.board.rules.min_via_drill, Some(Nm::from_mm(0.2)));
    assert_eq!(
        loaded.board.rules.min_via_annular_ring,
        Some(Nm::from_mm(0.1))
    );
    assert_eq!(
        loaded.board.rules.min_hole_clearance,
        Some(Nm::from_mm(0.25))
    );
    assert_eq!(loaded.board.rules.min_hole_to_hole, Some(Nm::from_mm(0.3)));
    assert_eq!(loaded.board.rules.edge_clearance, Nm::from_mm(0.3));
    // Larger `Default` netclass Routing Targets are preserved (never clamped to DesignRules::default()).
    assert_eq!(loaded.board.rules.trace_width, Nm::from_mm(0.35));
    assert_eq!(loaded.board.rules.clearance, Nm::from_mm(0.25));
    assert_eq!(loaded.board.rules.via_diameter, Nm::from_mm(0.8));
    assert_eq!(loaded.board.rules.via_drill, Nm::from_mm(0.4));
    assert!(loaded.board.validate().is_ok());

    // Zero values are preserved as Some(0 nm); negative values are ignored; overrides take precedence.
    let pro_zero_neg = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "min_hole_clearance": 0.0,
                    "min_hole_to_hole": -0.5
                }
            }
        }
    }"#;
    let loaded_zn = parse_kicad_pcb_str(
        SAMPLE_KICAD_8,
        Some(pro_zero_neg),
        &KicadLoadOptions::default(),
    )
    .unwrap();
    assert_eq!(loaded_zn.board.rules.min_hole_clearance, Some(Nm::ZERO));
    assert_eq!(loaded_zn.board.rules.min_hole_to_hole, None);

    let mut ov_opts = KicadLoadOptions::default();
    ov_opts.rules_override.min_hole_clearance = Some(Nm::from_mm(0.35));
    ov_opts.rules_override.min_hole_to_hole = Some(Nm::from_mm(0.4));
    assert!(!ov_opts.rules_override.is_empty());
    let loaded_ov = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &ov_opts).unwrap();
    assert_eq!(loaded_ov.metadata.rule_source, RuleSource::Override);
    assert_eq!(
        loaded_ov.board.rules.min_hole_clearance,
        Some(Nm::from_mm(0.35))
    );
    assert_eq!(
        loaded_ov.board.rules.min_hole_to_hole,
        Some(Nm::from_mm(0.4))
    );
}

#[test]
fn loads_kicad_10_name_based_nets_footprint_keepouts_and_teardrops() {
    let src = r#"(kicad_pcb
      (version 20260206)
      (generator "pcbnew")
      (generator_version "10.0")
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 20 12) (layer "Edge.Cuts"))
      (footprint "Test:J1"
        (at 4 6)
        (property "Reference" "J1")
        (pad "1" smd roundrect (at 0 0) (size 1.4 0.8) (roundrect_rratio 0.25) (layers "F.Cu") (net "SIG1"))
        (pad "2" thru_hole oval (at 0 3) (size 1.6 1.2) (drill oval 0.7 1.1) (layers "*.Cu") (net "GND"))
        (zone
          (layer "F.Cu")
          (keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) (copperpour not_allowed))
          (polygon (pts (xy 9 4) (xy 11 4) (xy 11 6) (xy 9 6)))
        )
      )
      (footprint "Test:J2"
        (at 16 6)
        (property "Reference" "J2")
        (pad "1" smd circle (at 0 0) (size 1.2 1.2) (layers "F.Cu") (net "SIG1"))
        (pad "2" thru_hole circle (at 0 3) (size 1.4 1.4) (drill 0.7) (layers "*.Cu") (net "GND"))
      )
      (segment (start 4 6) (end 16 6) (width 0.25) (layer "F.Cu") (net "SIG1"))
      (via (at 10 9) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net "GND"))
      (zone
        (net "SIG1")
        (layer "F.Cu")
        (attr (teardrop (type padvia)))
        (polygon (pts (xy 3.8 5.8) (xy 4.5 5.9) (xy 4.5 6.1) (xy 3.8 6.2)))
        (filled_polygon (layer "F.Cu") (pts (xy 3.8 5.8) (xy 4.5 5.9) (xy 4.5 6.1) (xy 3.8 6.2)))
      )
      (zone
        (net "GND")
        (layer "B.Cu")
        (connect_pads (clearance 0.2))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 11) (xy 1 11)))
        (filled_polygon (layer "B.Cu") (pts (xy 1 7) (xy 19 7) (xy 19 11) (xy 1 11)))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
        .expect("should parse KiCad 10 board");
    assert_eq!(loaded.metadata.format_version, Some(20260206));
    assert_eq!(loaded.board.nets.len(), 2);
    assert_eq!(loaded.board.pads.len(), 4);
    assert_eq!(loaded.board.keepouts.len(), 1);
    assert_eq!(loaded.board.keepouts[0].name, "J1_KEEPOUT_1");
    assert_eq!(
        loaded.board.keepouts[0].restrictions,
        pcb_core::KeepoutRestrictions::ALL
    );
    // Only the GND copper pour is a Board.zones outline; the teardrop zone is excluded.
    assert_eq!(loaded.board.zones.len(), 1);
    assert_eq!(loaded.metadata.copper_zones_count, 1);
    // Both filled polygons (teardrop + GND pour) are preserved in reference copper.
    assert_eq!(loaded.reference.zones.len(), 2);
    // Teardrop has kind=Teardrop and clearance=None; GND pour has kind=Pour and clearance=0.2mm.
    assert_eq!(
        loaded.reference.zones[0].kind,
        pcb_core::FilledZoneKind::Teardrop
    );
    assert_eq!(loaded.reference.zones[0].clearance, None);
    assert_eq!(
        loaded.reference.zones[1].kind,
        pcb_core::FilledZoneKind::Pour
    );
    assert_eq!(loaded.reference.zones[1].clearance, Some(Nm::from_mm(0.2)));
    assert_eq!(loaded.reference.tracks.len(), 1);
    assert_eq!(loaded.reference.vias.len(), 1);
    assert!(loaded.board.validate().is_ok());
}

#[test]
fn parses_kicad_keepout_restriction_flags_and_omitted_defaults() {
    let src = r#"(kicad_pcb
      (version 20240108)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts"))
      (zone
        (name "POUR_ONLY")
        (layer "F.Cu")
        (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))
        (polygon (pts (xy 2 2) (xy 6 2) (xy 6 6) (xy 2 6)))
      )
      (zone
        (name "OMITTED_DEFAULTS")
        (layer "F.Cu")
        (keepout)
        (polygon (pts (xy 10 2) (xy 14 2) (xy 14 6) (xy 10 6)))
      )
      (zone
        (name "FOOTPRINT_ONLY")
        (layer "F.Cu")
        (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints not_allowed))
        (polygon (pts (xy 18 2) (xy 22 2) (xy 22 6) (xy 18 6)))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
        .expect("should parse keepout flags");
    assert_eq!(loaded.board.keepouts.len(), 2);
    assert_eq!(loaded.board.keepouts[0].name, "POUR_ONLY");
    assert_eq!(
        loaded.board.keepouts[0].restrictions,
        pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        }
    );
    assert_eq!(loaded.board.keepouts[1].name, "OMITTED_DEFAULTS");
    assert_eq!(
        loaded.board.keepouts[1].restrictions,
        pcb_core::KeepoutRestrictions {
            tracks: true,
            vias: true,
            copper_pours: false,
        }
    );
    assert!(loaded.board.validate().is_ok());
}

#[test]
fn parses_all_workspace_kicad_fixtures() {
    let fixtures_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .unwrap()
        .join("fixtures")
        .join("kicad");
    let mut paths: Vec<_> = fs::read_dir(&fixtures_dir)
        .expect("fixtures/kicad directory should exist")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.extension()
                .and_then(|s| s.to_str())
                .is_some_and(|ext| ext.eq_ignore_ascii_case("kicad_pcb"))
        })
        .collect();
    paths.sort();
    assert!(
        !paths.is_empty(),
        "expected at least one .kicad_pcb fixture"
    );

    for path in paths {
        let loaded = load_kicad_pcb_file(&path, &KicadLoadOptions::default())
            .unwrap_or_else(|e| panic!("failed to parse {}: {e}", path.display()));
        loaded
            .board
            .validate()
            .unwrap_or_else(|e| panic!("invalid board {}: {e}", path.display()));
        assert!(
            !loaded.board.nets.is_empty(),
            "{} parsed with 0 nets",
            path.display()
        );
        assert!(
            !loaded.board.pads.is_empty(),
            "{} parsed with 0 pads",
            path.display()
        );
        assert!(
            !loaded.reference.tracks.is_empty(),
            "{} parsed with 0 tracks",
            path.display()
        );
        println!(
            "  parsed {:<24} v={:<8} layers={} nets={:<3} pads={:<4} segs={:<4} arcs={:<4} vias={:<4} pours={} keepouts={} filled_polys={}",
            loaded.board.name,
            loaded.metadata.format_version.unwrap_or(0),
            loaded.board.layers.len(),
            loaded.board.nets.len(),
            loaded.board.pads.len(),
            loaded.metadata.segments_count,
            loaded.metadata.arcs_count,
            loaded.metadata.vias_count,
            loaded.metadata.copper_zones_count,
            loaded.metadata.keepouts_count,
            loaded.metadata.filled_polygons_count,
        );
    }
}

#[test]
fn warns_once_when_pads_lie_outside_edge_cuts_substrate() {
    // Baseline board with all pads inside substrate emits no substrate warning.
    let clean = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &KicadLoadOptions::default())
        .expect("clean sample should parse");
    assert!(
        !clean
            .warnings
            .iter()
            .any(|w| w.contains("Edge.Cuts substrate")),
        "unexpected substrate warning on clean board: {:?}",
        clean.warnings
    );

    // Two pads outside substrate: one overhanging the Edge.Cuts outline, one inside a cutout.
    let two_outside = r#"(kicad_pcb
      (version 20240108)
      (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
      (net 0 "")
      (net 1 "SIG1")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (gr_circle (center 10 5) (end 12 5) (layer "Edge.Cuts"))
      (footprint "Test:J1"
        (at 21 5)
        (property "Reference" "J1")
        (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
      )
      (footprint "Test:MH1"
        (at 10 5)
        (property "Reference" "MH1")
        (pad "" np_thru_hole circle (at 0 0) (size 2.0 2.0) (drill 2.0) (layers "*.Cu" "*.Mask"))
      )
      (footprint "Test:U1"
        (at 4 5)
        (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
      )
    )"#;
    let loaded = parse_kicad_pcb_str(two_outside, None, &KicadLoadOptions::default())
        .expect("should parse board with overhanging and cutout-centered pads");
    assert_eq!(loaded.board.validate(), Ok(()));
    let sub_warnings: Vec<_> = loaded
        .warnings
        .iter()
        .filter(|w| w.contains("Edge.Cuts substrate"))
        .collect();
    assert_eq!(sub_warnings.len(), 1);
    assert_eq!(
        sub_warnings[0],
        "2 pad(s) lie outside the Edge.Cuts substrate (e.g. J1.1, MH1.NPTH)"
    );

    // Six pads outside substrate: single summary warning lists count 6 and caps samples at 5.
    let six_outside = r#"(kicad_pcb
      (version 20240108)
      (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
      (net 0 "")
      (net 1 "SIG1")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (footprint "Test:J1"
        (at 21 1)
        (property "Reference" "J1")
        (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
        (pad "2" smd circle (at 0 1) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
        (pad "3" smd circle (at 0 2) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
        (pad "4" smd circle (at 0 3) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
        (pad "5" smd circle (at 0 4) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
        (pad "6" smd circle (at 0 5) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
      )
    )"#;
    let loaded6 = parse_kicad_pcb_str(six_outside, None, &KicadLoadOptions::default())
        .expect("should parse board with 6 out-of-substrate pads");
    assert_eq!(loaded6.board.validate(), Ok(()));
    let sub_warnings6: Vec<_> = loaded6
        .warnings
        .iter()
        .filter(|w| w.contains("Edge.Cuts substrate"))
        .collect();
    assert_eq!(sub_warnings6.len(), 1);
    assert_eq!(
        sub_warnings6[0],
        "6 pad(s) lie outside the Edge.Cuts substrate (e.g. J1.1, J1.2, J1.3, J1.4, J1.5)"
    );
}

#[test]
fn clamps_roundrect_corner_radius_in_nm_and_negative_zone_clearance() {
    let src = r#"(kicad_pcb
      (version 20240108)
      (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
      (net 0 "")
      (net 1 "SIG1")
      (net 2 "GND")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (footprint "Test:U1"
        (at 5 5)
        (property "Reference" "U1")
        (pad "1" smd roundrect (at 0 0) (size 1.000001 2.0) (roundrect_rratio 0.5) (layers "F.Cu") (net 1 "SIG1"))
        (pad "2" smd roundrect (at 3 0) (size 2.0 1.000001) (roundrect_rratio 0.5) (layers "F.Cu") (net 1 "SIG1"))
        (pad "3" smd roundrect (at 6 0) (size 1.0 2.0) (roundrect_rratio 0.25) (layers "F.Cu") (net 2 "GND"))
      )
      (zone
        (net 2)
        (layer "B.Cu")
        (connect_pads (clearance -0.15))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 9) (xy 1 9)))
      )
      (zone
        (net 1)
        (layer "F.Cu")
        (connect_pads (clearance 0.25))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 9) (xy 1 9)))
      )
    )"#;
    let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
        .expect("should parse odd-nm roundrect and negative zone clearance");
    assert_eq!(loaded.board.validate(), Ok(()));

    // Odd-nm width/height with rratio=0.5 clamps corner_radius to floor(1_000_001 / 2) = 500_000 nm.
    assert_eq!(
        loaded.board.pads[0].shape,
        PadShape::RoundRect {
            width: Nm(1_000_001),
            height: Nm(2_000_000),
            corner_radius: Nm(500_000),
        }
    );
    assert_eq!(
        loaded.board.pads[1].shape,
        PadShape::RoundRect {
            width: Nm(2_000_000),
            height: Nm(1_000_001),
            corner_radius: Nm(500_000),
        }
    );
    // Normal rratio=0.25 is preserved without clamping.
    assert_eq!(
        loaded.board.pads[2].shape,
        PadShape::RoundRect {
            width: Nm(1_000_000),
            height: Nm(2_000_000),
            corner_radius: Nm(250_000),
        }
    );

    // Negative zone clearance is clamped to 0, positive clearance is preserved.
    assert_eq!(loaded.board.zones.len(), 2);
    assert_eq!(loaded.board.zones[0].clearance, Nm::ZERO);
    assert_eq!(loaded.board.zones[1].clearance, Nm::from_mm(0.25));
}

#[test]
fn allow_blind_buried_vias_rule_resolution_precedence() {
    let make_4l_pcb = |setup_line: &str, via_layers: &str| {
        format!(
            r#"(kicad_pcb
              (version 20240108)
              (layers
                (0 "F.Cu" signal)
                (1 "In1.Cu" signal)
                (2 "In2.Cu" signal)
                (31 "B.Cu" signal)
                (44 "Edge.Cuts" user)
              )
              (setup
                {setup_line}
              )
              (net 0 "")
              (net 1 "SIG1")
              (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
              (footprint "Test:J1"
                (at 4 5)
                (property "Reference" "J1")
                (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
              )
              (footprint "Test:J2"
                (at 16 5)
                (property "Reference" "J2")
                (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
              )
              (segment (start 4 5) (end 16 5) (width 0.25) (layer "F.Cu") (net 1))
              (via (at 10 5) (size 0.6) (drill 0.3) (layers {via_layers}) (net 1))
            )"#
        )
    };

    // Default / copper inference: through-via-only board stays false.
    let through_only = make_4l_pcb("", r#""F.Cu" "B.Cu""#);
    let loaded_through =
        parse_kicad_pcb_str(&through_only, None, &KicadLoadOptions::default()).unwrap();
    assert!(!loaded_through.board.rules.allow_blind_buried_vias);
    assert_eq!(loaded_through.metadata.rule_source, RuleSource::Default);

    // Copper inference: 4-layer board without .kicad_pro or setup flag infers true from blind via.
    let with_blind = make_4l_pcb("", r#""F.Cu" "In1.Cu""#);
    let loaded_inferred =
        parse_kicad_pcb_str(&with_blind, None, &KicadLoadOptions::default()).unwrap();
    assert!(loaded_inferred.board.rules.allow_blind_buried_vias);
    assert_eq!(
        loaded_inferred.metadata.rule_source,
        RuleSource::InferredFromCopper
    );

    // Level 1: Legacy `(setup (blind_buried_vias_allowed yes|no))`.
    let setup_yes = make_4l_pcb("(blind_buried_vias_allowed yes)", r#""F.Cu" "B.Cu""#);
    let loaded_setup_yes =
        parse_kicad_pcb_str(&setup_yes, None, &KicadLoadOptions::default()).unwrap();
    assert!(loaded_setup_yes.board.rules.allow_blind_buried_vias);
    assert_eq!(
        loaded_setup_yes.metadata.rule_source,
        RuleSource::KicadPcbSetup
    );

    // Explicit `(blind_buried_vias_allowed no)` takes precedence over copper inference.
    let setup_no_with_blind = make_4l_pcb("(blind_buried_vias_allowed no)", r#""F.Cu" "In1.Cu""#);
    let loaded_setup_no =
        parse_kicad_pcb_str(&setup_no_with_blind, None, &KicadLoadOptions::default()).unwrap();
    assert!(!loaded_setup_no.board.rules.allow_blind_buried_vias);
    assert_eq!(
        loaded_setup_no.metadata.rule_source,
        RuleSource::KicadPcbSetup
    );

    // Level 2a: `.kicad_pro` KiCad 6-9 unified `allow_blind_buried_vias` overrides legacy setup.
    let pro_k8_false =
        r#"{"board":{"design_settings":{"rules":{"allow_blind_buried_vias":false}}}}"#;
    let loaded_k8_false =
        parse_kicad_pcb_str(&setup_yes, Some(pro_k8_false), &KicadLoadOptions::default()).unwrap();
    assert!(!loaded_k8_false.board.rules.allow_blind_buried_vias);
    assert_eq!(loaded_k8_false.metadata.rule_source, RuleSource::KicadPro);

    let pro_k8_true = r#"{"board":{"design_settings":{"rules":{"allow_blind_buried_vias":true}}}}"#;
    let loaded_k8_true = parse_kicad_pcb_str(
        &through_only,
        Some(pro_k8_true),
        &KicadLoadOptions::default(),
    )
    .unwrap();
    assert!(loaded_k8_true.board.rules.allow_blind_buried_vias);
    assert_eq!(loaded_k8_true.metadata.rule_source, RuleSource::KicadPro);

    // `.kicad_pro` true also overrides legacy `(setup (blind_buried_vias_allowed no))`.
    let loaded_k8_overrides_no = parse_kicad_pcb_str(
        &setup_no_with_blind,
        Some(pro_k8_true),
        &KicadLoadOptions::default(),
    )
    .unwrap();
    assert!(loaded_k8_overrides_no.board.rules.allow_blind_buried_vias);
    assert_eq!(
        loaded_k8_overrides_no.metadata.rule_source,
        RuleSource::KicadPro
    );

    // Nonexistent `allow_blind_vias`/`allow_buried_vias` keys are ignored (KiCad 6.0 only had
    // `allow_blind_buried_vias`, and KiCad 7-10 moved via-type disallowance to `.kicad_dru`).
    let pro_nonexistent_keys = r#"{"board":{"design_settings":{"rules":{"allow_blind_vias":true,"allow_buried_vias":true}}}}"#;
    let loaded_nonexistent = parse_kicad_pcb_str(
        &through_only,
        Some(pro_nonexistent_keys),
        &KicadLoadOptions::default(),
    )
    .unwrap();
    assert!(!loaded_nonexistent.board.rules.allow_blind_buried_vias);
    assert_eq!(loaded_nonexistent.metadata.rule_source, RuleSource::Default);

    // When `.kicad_pro` is present, copper inference does NOT override it.
    let pro_other_rule = r#"{"board":{"design_settings":{"rules":{"min_track_width":0.2}}}}"#;
    let loaded_pro_no_infer = parse_kicad_pcb_str(
        &with_blind,
        Some(pro_other_rule),
        &KicadLoadOptions::default(),
    )
    .unwrap();
    assert!(!loaded_pro_no_infer.board.rules.allow_blind_buried_vias);
    assert_eq!(
        loaded_pro_no_infer.metadata.rule_source,
        RuleSource::KicadPro
    );

    // Level 4: Explicit `DesignRulesOverride` takes highest precedence over `.kicad_pro`.
    let mut opts_force_false = KicadLoadOptions::default();
    opts_force_false.rules_override.allow_blind_buried_vias = Some(false);
    let loaded_ov_false =
        parse_kicad_pcb_str(&with_blind, Some(pro_k8_true), &opts_force_false).unwrap();
    assert!(!loaded_ov_false.board.rules.allow_blind_buried_vias);
    assert_eq!(loaded_ov_false.metadata.rule_source, RuleSource::Override);

    let mut opts_force_true = KicadLoadOptions::default();
    opts_force_true.rules_override.allow_blind_buried_vias = Some(true);
    let loaded_ov_true =
        parse_kicad_pcb_str(&through_only, Some(pro_k8_false), &opts_force_true).unwrap();
    assert!(loaded_ov_true.board.rules.allow_blind_buried_vias);
    assert_eq!(loaded_ov_true.metadata.rule_source, RuleSource::Override);
}

#[test]
fn fallback_bounds_without_edge_cuts_and_open_segment_chaining() {
    // Board with no Edge.Cuts exercises compute_fallback_bounds_mm across pads, tracks, vias.
    let no_edge_pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
      )
      (net 0 "")
      (net 1 "SIG")
      (footprint "R_0603" (layer "F.Cu") (at 10 10 90)
        (property "Reference" "R1")
        (pad "1" thru_hole oval (at 1 0) (size 1.6 1.2) (drill oval 0.8 0.6) (layers "*.Cu") (net 1 "SIG"))
        (pad "2" smd roundrect (at -1 0) (size 1.0 0.8) (roundrect_rratio 0.25) (layers "F.Cu") (net 1 "SIG"))
      )
      (segment (start 10 10) (end 20 15) (width 0.25) (layer "F.Cu") (net 1))
      (via (at 20 15) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))
    )
    "#;
    let loaded = parse_kicad_pcb_str(no_edge_pcb, None, &KicadLoadOptions::default()).unwrap();
    assert!(loaded.board.outline.width() > Nm::from_mm(10.0));
    assert!(loaded.board.outline.height() > Nm::from_mm(5.0));
    assert_eq!(loaded.board.pads.len(), 2);
    assert_eq!(
        loaded.board.pads[0].drill,
        Some(pcb_core::DrillShape::Oval {
            width: Nm::from_mm(0.8),
            height: Nm::from_mm(0.6),
        })
    );

    // Board with Edge.Cuts formed from 4 unordered gr_line segments exercises chain_open_segments_mm.
    let chained_edge_pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
      )
      (net 0 "")
      (gr_line (start 0 0) (end 20 0) (layer "Edge.Cuts"))
      (gr_line (start 20 10) (end 0 10) (layer "Edge.Cuts"))
      (gr_line (start 20 0) (end 20 10) (layer "Edge.Cuts"))
      (gr_line (start 0 10) (end 0 0) (layer "Edge.Cuts"))
    )
    "#;
    let chained =
        parse_kicad_pcb_str(chained_edge_pcb, None, &KicadLoadOptions::default()).unwrap();
    assert_eq!(chained.board.outline.width(), Nm::from_mm(20.0));
    assert_eq!(chained.board.outline.height(), Nm::from_mm(10.0));
}

#[test]
fn via_layers_default_to_stackup_outer_layers_on_four_layer_board() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (1 "In1.Cu" signal)
        (2 "In2.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "SIG")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (via (at 5 5) (size 0.6) (drill 0.3) (net 1))
      (via (at 10 5) (size 0.6) (drill 0.3) (layers "B.Cu" "In1.Cu") (net 1))
    )
    "#;
    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded.board.top_layer(), Some(LayerId(0)));
    assert_eq!(loaded.board.bottom_layer(), Some(LayerId(3)));
    assert_eq!(loaded.reference.vias.len(), 2);
    // Via without (layers ...) defaults to full stackup F.Cu..=B.Cu (L0..=L3).
    assert_eq!(loaded.reference.vias[0].start_layer, LayerId(0));
    assert_eq!(loaded.reference.vias[0].end_layer, LayerId(3));
    // Explicit reversed layers normalize to (min, max) = L1..=L3.
    assert_eq!(loaded.reference.vias[1].start_layer, LayerId(1));
    assert_eq!(loaded.reference.vias[1].end_layer, LayerId(3));
}

#[test]
fn multi_layer_filled_copper_zone_emits_layers_in_deterministic_order() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (1 "In1.Cu" signal)
        (2 "In2.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (zone
        (net 1)
        (net_name "GND")
        (layers "*.Cu")
        (connect_pads (clearance 0.2))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 9) (xy 1 9)))
        (filled_polygon (layer "B.Cu") (pts (xy 13 1) (xy 16 1) (xy 16 4) (xy 13 4)))
        (filled_polygon (layer "In1.Cu") (pts (xy 5 1) (xy 8 1) (xy 8 4) (xy 5 4)))
        (filled_polygon (layer "F.Cu") (pts (xy 1 1) (xy 4 1) (xy 4 4) (xy 1 4)))
        (filled_polygon (layer "In2.Cu") (pts (xy 9 1) (xy 12 1) (xy 12 4) (xy 9 4)))
        (filled_polygon (layer "In1.Cu") (pts (xy 5 5) (xy 8 5) (xy 8 8) (xy 5 8)))
      )
    )
    "#;

    let expected_layers = vec![LayerId(0), LayerId(1), LayerId(2), LayerId(3)];
    let expected_poly_counts = vec![1, 2, 1, 1];
    for _ in 0..20 {
        let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();
        let actual_layers: Vec<LayerId> = loaded.reference.zones.iter().map(|z| z.layer).collect();
        let actual_poly_counts: Vec<usize> = loaded
            .reference
            .zones
            .iter()
            .map(|z| z.polygons.len())
            .collect();
        assert_eq!(actual_layers, expected_layers);
        assert_eq!(actual_poly_counts, expected_poly_counts);
    }
}

#[test]
fn kicad_pro_rejects_rfc8259_invalid_json_edge_cases() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "SIG")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
    )
    "#;

    let deep_arrays = format!("{}1{}", "[".repeat(129), "]".repeat(129));
    let invalid_cases: &[(&str, &str)] = &[
        (
            "trailing decimal point",
            r#"{"board":{"design_settings":{"rules":{"min_track_width":1.}}}}"#,
        ),
        (
            "leading zero number",
            r#"{"board":{"design_settings":{"rules":{"min_track_width":00}}}}"#,
        ),
        (
            "non-finite exponent overflow",
            r#"{"board":{"design_settings":{"rules":{"min_track_width":1e9999}}}}"#,
        ),
        (
            "raw control char in string",
            "{\"net_settings\":{\"classes\":[{\"name\":\"Bad\u{0001}Name\"}]}}",
        ),
        ("nesting depth > 128", &deep_arrays),
    ];

    for (label, pro_json) in invalid_cases {
        let loaded =
            parse_kicad_pcb_str(pcb, Some(pro_json), &KicadLoadOptions::default()).unwrap();
        assert!(
            loaded
                .warnings
                .iter()
                .any(|w| w.contains("failed to parse sibling .kicad_pro")),
            "expected RFC 8259 parse warning for {label}, got warnings: {:?}",
            loaded.warnings
        );
        assert_eq!(
            loaded.metadata.rule_source,
            RuleSource::Default,
            "invalid .kicad_pro ({label}) must not apply rules"
        );
    }
}

#[test]
fn kicad_pro_resolves_zero_min_clearance_patterns_kicad6_nets_and_priority_composite_classes() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "SIG_A")
      (net 2 "PWR_5V")
      (net 3 "USB_D+")
      (net 4 "HV_BUS")
      (net 5 "LEGACY_CLK")
      (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts"))
    )
    "#;

    let pro = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "min_clearance": 0.0,
                    "min_track_width": 0.0,
                    "min_via_diameter": 0.45,
                    "min_through_hole_diameter": 0.25,
                    "min_via_annular_width": 0.1
                }
            }
        },
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "clearance": 0.2,
                    "track_width": 0.25,
                    "via_diameter": 0.6,
                    "via_drill": 0.3
                },
                {
                    "name": "WideTrack",
                    "priority": 1,
                    "track_width": 0.5
                },
                {
                    "name": "HighClearance",
                    "priority": 2,
                    "track_width": 0.3,
                    "clearance": 0.4
                },
                {
                    "name": "TightDiff",
                    "priority": 0,
                    "clearance": 0.12
                },
                {
                    "name": "LegacyClass",
                    "priority": 5,
                    "track_width": 0.35,
                    "nets": ["LEGACY_CLK"]
                }
            ],
            "netclass_assignments": {
                "HV_BUS": ["HighClearance", "WideTrack"],
                "PWR_5V": "WideTrack"
            },
            "netclass_patterns": [
                { "pattern": "USB_D?", "netclass": "TightDiff" },
                { "pattern": "PWR_*", "netclass": "HighClearance" }
            ]
        }
    }"#;

    let loaded = parse_kicad_pcb_str(pcb, Some(pro), &KicadLoadOptions::default()).unwrap();
    let board = &loaded.board;
    assert!(board.validate().is_ok());

    // min_clearance = 0.0 does NOT zero clearance; max(0.0, 0.2) = 0.2mm.
    assert_eq!(board.rules.min_clearance, Some(Nm::ZERO));
    assert_eq!(board.rules.clearance, Nm::from_mm(0.2));
    assert_eq!(board.rules.min_trace_width, Some(Nm::ZERO));
    assert_eq!(board.rules.trace_width, Nm::from_mm(0.25));
    assert_eq!(board.rules.min_via_annular_ring, Some(Nm::from_mm(0.1)));

    let net_by_name = |name: &str| board.nets.iter().find(|n| n.name == name).unwrap();

    // Unmatched net inherits Default (None overrides).
    let sig = net_by_name("SIG_A");
    assert_eq!(sig.trace_width, None);
    assert_eq!(sig.clearance, None);

    // Composite `HV_BUS`: WideTrack (prio 1, tw=0.5, clr=None) + HighClearance (prio 2, tw=0.3, clr=0.4)
    // -> tw=0.5 (from prio 1), clr=0.4 (from prio 2).
    let hv = net_by_name("HV_BUS");
    assert_eq!(hv.trace_width, Some(Nm::from_mm(0.5)));
    assert_eq!(hv.clearance, Some(Nm::from_mm(0.4)));

    // `PWR_5V`: assigned WideTrack (prio 1) AND matched pattern `PWR_*` -> HighClearance (prio 2).
    let pwr = net_by_name("PWR_5V");
    assert_eq!(pwr.trace_width, Some(Nm::from_mm(0.5)));
    assert_eq!(pwr.clearance, Some(Nm::from_mm(0.4)));

    // `USB_D+`: matched pattern `USB_D?` -> TightDiff (clr=0.12, tw=None -> Default).
    let usb = net_by_name("USB_D+");
    assert_eq!(usb.trace_width, None);
    assert_eq!(usb.clearance, Some(Nm::from_mm(0.12)));

    // `LEGACY_CLK`: KiCad 6 `classes[].nets` -> LegacyClass (tw=0.35, clr=None -> Default).
    let legacy = net_by_name("LEGACY_CLK");
    assert_eq!(legacy.trace_width, Some(Nm::from_mm(0.35)));
    assert_eq!(legacy.clearance, None);
}

#[test]
fn drops_degenerate_keepouts_and_zone_outlines_with_warnings() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (zone
        (net 0) (net_name "") (layer "F.Cu") (name "KO_TWO_PTS")
        (keepout (tracks not_allowed) (vias not_allowed) (copperpour allowed))
        (polygon (pts (xy 1 1) (xy 5 1)))
      )
      (zone
        (net 0) (net_name "") (layer "F.Cu") (name "KO_COLLINEAR")
        (keepout (tracks not_allowed) (vias not_allowed) (copperpour allowed))
        (polygon (pts (xy 1 2) (xy 3 2) (xy 5 2)))
      )
      (zone
        (net 0) (net_name "") (layer "F.Cu") (name "KO_VALID")
        (keepout (tracks not_allowed) (vias not_allowed) (copperpour allowed))
        (polygon (pts (xy 2 2) (xy 6 2) (xy 6 6) (xy 2 6)))
      )
      (zone
        (net 1) (net_name "GND") (layer "F.Cu")
        (polygon (pts (xy 1 1) (xy 5 1)))
      )
      (zone
        (net 1) (net_name "GND") (layer "F.Cu")
        (polygon (pts (xy 1 3) (xy 4 3) (xy 7 3)))
      )
      (zone
        (net 1) (net_name "GND") (layer "F.Cu")
        (polygon (pts (xy 10 2) (xy 18 2) (xy 18 8) (xy 10 8)))
      )
    )
    "#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded.board.keepouts.len(), 1);
    assert_eq!(loaded.board.keepouts[0].name, "KO_VALID");
    assert_eq!(loaded.board.zones.len(), 1);
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("KO_TWO_PTS") && w.contains("degenerate")),
        "expected warning for 2-pt keepout: {:?}",
        loaded.warnings
    );
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("KO_COLLINEAR") && w.contains("degenerate")),
        "expected warning for collinear keepout: {:?}",
        loaded.warnings
    );
    let zone_drop_warnings = loaded
        .warnings
        .iter()
        .filter(|w| w.contains("degenerate zone outline"))
        .count();
    assert_eq!(
        zone_drop_warnings, 2,
        "expected 2 degenerate zone outline warnings: {:?}",
        loaded.warnings
    );
}

#[test]
fn enforces_board_validate_postcondition_on_import() {
    let malformed_pad_pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "SIG")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (footprint "Test:Bad"
        (at 10 5)
        (property "Reference" "U1")
        (pad "1" smd rect (at 0 0) (size 0 0) (layers "F.Cu") (net 1 "SIG"))
      )
    )
    "#;

    let err = parse_kicad_pcb_str(malformed_pad_pcb, None, &KicadLoadOptions::default())
        .expect_err("zero-size pad must fail Board::validate() on import");
    assert!(
        matches!(err, KicadError::Validation(_)),
        "expected KicadError::Validation, got: {err:?}"
    );
    assert!(
        err.to_string().contains("board validation failed"),
        "expected Display formatting for KicadError::Validation, got: {err}"
    );
}

#[test]
fn warns_on_oversized_plated_tht_drill_while_passing_validation() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "SIG")
      (gr_rect (start 0 0) (end 30 10) (layer "Edge.Cuts"))
      (footprint "Test:Conn"
        (at 2 5)
        (property "Reference" "J1")
        (pad "1" thru_hole circle (at 0 0) (size 1.0 1.0) (drill 1.4) (layers "*.Cu") (net 1 "SIG"))
        (pad "2" thru_hole circle (at 2 0) (size 1.0 1.0) (drill 1.0) (layers "*.Cu") (net 1 "SIG"))
        (pad "3" thru_hole oval (at 4 0) (size 1.2 1.6) (drill 1.5) (layers "*.Cu") (net 1 "SIG"))
        (pad "4" np_thru_hole circle (at 6 0) (size 2.0 2.0) (drill 2.0) (layers "*.Cu"))
        (pad "5" thru_hole circle (at 8 0) (size 1.0 1.0) (drill 1.2) (layers "*.Cu") (net 1 "SIG"))
        (pad "6" thru_hole circle (at 10 0) (size 1.0 1.0) (drill 1.2) (layers "*.Cu") (net 1 "SIG"))
        (pad "7" thru_hole circle (at 12 0) (size 1.0 1.0) (drill 1.2) (layers "*.Cu") (net 1 "SIG"))
        (pad "8" thru_hole circle (at 14 0) (size 1.0 1.0) (drill 1.2) (layers "*.Cu") (net 1 "SIG"))
        (pad "9" thru_hole circle (at 16 0) (size 1.0 1.0) (drill 1.2) (layers "*.Cu") (net 1 "SIG"))
      )
    )
    "#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();
    assert!(loaded.board.validate().is_ok());
    // Sequential 1-based PadIds.
    assert_eq!(loaded.board.pads[0].id, PadId(1));
    assert_eq!(loaded.board.pads[1].id, PadId(2));
    // 6 oversized plated THT pads (J1.1, J1.5..J1.9); J1.2 (drill == size), J1.3, and NPTH J1.4 excluded;
    // sample list capped at 5 names (includes J1.8, omits J1.9).
    let warn = loaded
        .warnings
        .iter()
        .find(|w| w.contains("plated THT"))
        .expect("expected summary warning for oversized plated THT pads");
    assert!(warn.contains("6 plated THT"), "unexpected warning: {warn}");
    assert!(warn.contains("J1.1") && warn.contains("J1.8"));
    assert!(!warn.contains("J1.2") && !warn.contains("J1.9"));

    // Clean board with no oversized plated THT pads emits no THT drill warning.
    let clean = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &KicadLoadOptions::default()).unwrap();
    assert!(!clean.warnings.iter().any(|w| w.contains("plated THT")));
}

#[test]
fn kicad_pro_edge_cases_min_via_diam_without_drill_named_only_and_annular_override() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "PWR")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (segment (start 2 5) (end 18 5) (width 0.1) (layer "F.Cu") (net 1))
    )
    "#;

    // 1. min_via_diameter <= default via_drill (0.30 mm) with min_through_hole_diameter omitted
    //    must clamp min_via_drill below min_via_diameter and pass Board::validate().
    let pro_small_via = r#"{"board":{"design_settings":{"rules":{"min_via_diameter":0.25}}}}"#;
    let loaded_small =
        parse_kicad_pcb_str(pcb, Some(pro_small_via), &KicadLoadOptions::default()).unwrap();
    assert_eq!(
        loaded_small.board.rules.min_via_diameter,
        Some(Nm::from_mm(0.25))
    );
    assert_eq!(
        loaded_small.board.rules.min_via_drill,
        Some(Nm::from_mm(0.125))
    );

    // 2. Named-netclass-only `.kicad_pro` marks RuleSource::KicadPro so copper inference
    //    does not overwrite global rules.
    let pro_named_only = r#"{
        "net_settings": {
            "classes": [{ "name": "Power", "track_width": 0.5 }],
            "netclass_assignments": { "PWR": ["Power"] }
        }
    }"#;
    let loaded_named =
        parse_kicad_pcb_str(pcb, Some(pro_named_only), &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded_named.metadata.rule_source, RuleSource::KicadPro);
    assert_eq!(loaded_named.board.rules.trace_width, Nm::from_um(250));
    assert_eq!(
        loaded_named.board.nets[0].trace_width,
        Some(Nm::from_mm(0.5))
    );

    // 3. Overriding min_via_annular_ring above (via_diameter - via_drill)/2 raises via_diameter
    //    so Board::validate() passes cleanly.
    let mut opts = KicadLoadOptions::default();
    opts.rules_override.min_via_annular_ring = Some(Nm::from_mm(0.25));
    let loaded_ar = parse_kicad_pcb_str(pcb, None, &opts).unwrap();
    assert_eq!(
        loaded_ar.board.rules.min_via_annular_ring,
        Some(Nm::from_mm(0.25))
    );
    assert_eq!(loaded_ar.board.rules.via_diameter, Nm::from_mm(0.8));

    // 4. `.kicad_pro` min_via_annular_width raises Default via_diameter to `via_drill + 2 * annular`,
    //    and floor > Default raises target to floor.
    let pro_annular = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "min_clearance": 0.3,
                    "min_via_annular_width": 0.2
                }
            }
        },
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "clearance": 0.2,
                    "via_diameter": 0.5,
                    "via_drill": 0.3
                }
            ]
        }
    }"#;
    let loaded_ann =
        parse_kicad_pcb_str(pcb, Some(pro_annular), &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded_ann.board.rules.clearance, Nm::from_mm(0.3));
    assert_eq!(loaded_ann.board.rules.via_diameter, Nm::from_mm(0.7));

    // 5. Wildcard backtracking (`*W*` and `PWR*` match `PWR`; `*X*` and `PWR*X` do not).
    let pro_glob = r#"{
        "net_settings": {
            "classes": [
                { "name": "Hit", "track_width": 0.45 },
                { "name": "HitTrailing", "clearance": 0.35 },
                { "name": "Miss", "clearance": 0.9 }
            ],
            "netclass_patterns": [
                { "pattern": "*W*", "netclass": "Hit" },
                { "pattern": "PWR*", "netclass": "HitTrailing" },
                { "pattern": "*X*", "netclass": "Miss" },
                { "pattern": "PWR*X", "netclass": "Miss" }
            ]
        }
    }"#;
    let loaded_glob =
        parse_kicad_pcb_str(pcb, Some(pro_glob), &KicadLoadOptions::default()).unwrap();
    assert_eq!(
        loaded_glob.board.nets[0].trace_width,
        Some(Nm::from_mm(0.45))
    );
    assert_eq!(loaded_glob.board.nets[0].clearance, Some(Nm::from_mm(0.35)));

    // 6. Zero values in Default netclass track_width / via_diameter / via_drill are ignored
    //    (must stay strictly positive; board validates cleanly).
    let pro_zero_default = r#"{
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "clearance": 0.2,
                    "track_width": 0.0,
                    "via_diameter": 0.0,
                    "via_drill": 0.0
                }
            ]
        }
    }"#;
    let loaded_zero =
        parse_kicad_pcb_str(pcb, Some(pro_zero_default), &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded_zero.board.rules.trace_width, Nm::from_um(250));
    assert_eq!(loaded_zero.board.rules.via_diameter, Nm::from_um(600));
    assert_eq!(loaded_zero.board.rules.via_drill, Nm::from_um(300));

    // 7. Direct DesignRulesOverride clamping (including single via_diameter override clamping
    //    imported min_via_annular_ring down to (via_diameter - via_drill) / 2).
    let mut ov_opts = KicadLoadOptions::default();
    ov_opts.rules_override.trace_width = Some(Nm::from_mm(0.18));
    ov_opts.rules_override.via_diameter = Some(Nm::from_mm(0.40));
    let loaded_ov = parse_kicad_pcb_str(pcb, Some(pro_annular), &ov_opts).unwrap();
    assert_eq!(loaded_ov.board.rules.trace_width, Nm::from_mm(0.18));
    assert_eq!(loaded_ov.board.rules.via_diameter, Nm::from_mm(0.40));
    assert_eq!(loaded_ov.board.rules.via_drill, Nm::from_mm(0.30));
    assert_eq!(
        loaded_ov.board.rules.min_via_annular_ring,
        Some(Nm::from_mm(0.05))
    );
}

#[test]
fn parses_layer_roles_zone_pour_rules_and_pad_zone_connect_overrides() {
    use pcb_core::{IslandRemoval, LayerRole, PadConnection, ZoneOutline};

    let src = r#"(kicad_pcb
      (version 20260206)
      (generator "pcbnew")
      (layers
        (0 "F.Cu" signal)
        (4 "In1.Cu" power)
        (6 "In2.Cu" mixed)
        (2 "B.Cu" jumper)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts"))
      (footprint "Test:U1"
        (at 6 10)
        (property "Reference" "U1")
        (zone_connect 2)
        (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net "GND"))
        (pad "2" thru_hole circle (at 2 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu") (net "GND") (zone_connect 1))
        (pad "3" smd circle (at 4 0) (size 1.0 1.0) (layers "F.Cu") (net "GND") (zone_connect -1))
        (pad "4" smd circle (at 6 0) (size 1.0 1.0) (layers "F.Cu") (net "GND") (zone_connect 0))
        (pad "5" thru_hole circle (at 8 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu") (net "GND") (zone_connect 3))
        (pad "" np_thru_hole circle (at 10 0) (size 2.0 2.0) (drill 2.0) (layers "*.Cu"))
      )
      (footprint "Test:U2"
        (at 22 10)
        (property "Reference" "U2")
        (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net "VCC"))
        (pad "2" smd circle (at 2 0) (size 1.0 1.0) (layers "F.Cu") (net "VCC") (zone_connect 2))
      )
      (zone
        (net "GND")
        (layer "In1.Cu")
        (priority 3)
        (connect_pads yes (clearance 0.25))
        (min_thickness 0.2)
        (fill yes
          (thermal_gap 0.18)
          (thermal_bridge_width 0.22)
          (island_removal_mode 2)
          (island_area_min 12.5)
        )
        (polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19)))
        (filled_polygon (layer "In1.Cu") (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19)))
      )
      (zone
        (net "VCC")
        (layer "In2.Cu")
        (connect_pads thru_hole_only (clearance 0.3))
        (fill yes (island_removal_mode 1))
        (polygon (pts (xy 2 2) (xy 28 2) (xy 28 18) (xy 2 18)))
      )
      (zone
        (net "GND")
        (layer "F.Cu")
        (connect_pads no)
        (polygon (pts (xy 2 2) (xy 10 2) (xy 10 10) (xy 2 10)))
      )
      (zone
        (net "GND")
        (layer "B.Cu")
        (polygon (pts (xy 2 2) (xy 10 2) (xy 10 10) (xy 2 10)))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
        .expect("should parse layer roles, zone rules, and pad overrides");
    assert_eq!(loaded.board.validate(), Ok(()));

    // Layer roles preserved in stackup order.
    let roles: Vec<(&str, LayerRole)> = loaded
        .board
        .layers
        .iter()
        .map(|l| (l.name.as_str(), l.role))
        .collect();
    assert_eq!(
        roles,
        vec![
            ("F.Cu", LayerRole::Signal),
            ("In1.Cu", LayerRole::Power),
            ("In2.Cu", LayerRole::Mixed),
            ("B.Cu", LayerRole::Jumper),
        ]
    );

    // Pad zone_connect overrides flattened (pad overrides footprint; -1 inherits footprint; NPTH stays None).
    let pad_zc = |name: &str| {
        loaded
            .board
            .pads
            .iter()
            .find(|p| p.name == name)
            .unwrap_or_else(|| panic!("missing pad {name}"))
            .zone_connect
    };
    assert_eq!(pad_zc("U1.1"), Some(PadConnection::Solid)); // inherited from U1 (zone_connect 2)
    assert_eq!(pad_zc("U1.2"), Some(PadConnection::Thermal)); // pad override 1 beats footprint 2
    assert_eq!(pad_zc("U1.3"), Some(PadConnection::Solid)); // pad -1 inherits footprint 2
    assert_eq!(pad_zc("U1.4"), Some(PadConnection::None)); // pad override 0
    assert_eq!(pad_zc("U1.5"), Some(PadConnection::ThruHoleOnly)); // pad override 3
    assert_eq!(pad_zc("U1.NPTH"), None); // NPTH has no copper connection
    assert_eq!(pad_zc("U2.1"), None); // no footprint or pad override
    assert_eq!(pad_zc("U2.2"), Some(PadConnection::Solid)); // pad override 2

    // Zone 0 (In1.Cu): explicit priority, Solid, clearance, min_thickness, thermal, MinArea.
    assert_eq!(loaded.board.zones.len(), 4);
    let z0 = &loaded.board.zones[0];
    assert_eq!(z0.layer, LayerId(1));
    assert_eq!(z0.priority, 3);
    assert_eq!(z0.pad_connection, PadConnection::Solid);
    assert_eq!(z0.clearance, Nm::from_mm(0.25));
    assert_eq!(z0.min_thickness, Nm::from_mm(0.2));
    assert_eq!(z0.thermal_gap, Nm::from_mm(0.18));
    assert_eq!(z0.thermal_bridge_width, Nm::from_mm(0.22));
    assert_eq!(
        z0.island_removal,
        IslandRemoval::MinArea(12_500_000_000_000)
    );

    // Zone 1 (In2.Cu): ThruHoleOnly, IslandRemoval::Never, omitted thermal/min_thickness defaults.
    let z1 = &loaded.board.zones[1];
    assert_eq!(z1.layer, LayerId(2));
    assert_eq!(z1.priority, 0);
    assert_eq!(z1.pad_connection, PadConnection::ThruHoleOnly);
    assert_eq!(z1.clearance, Nm::from_mm(0.3));
    assert_eq!(z1.min_thickness, ZoneOutline::DEFAULT_MIN_THICKNESS);
    assert_eq!(z1.thermal_gap, ZoneOutline::DEFAULT_THERMAL_GAP);
    assert_eq!(
        z1.thermal_bridge_width,
        ZoneOutline::DEFAULT_THERMAL_BRIDGE_WIDTH
    );
    assert_eq!(z1.island_removal, IslandRemoval::Never);

    // Zone 2 (F.Cu): connect_pads no with omitted clearance -> KiCad default 0.5 mm.
    let z2 = &loaded.board.zones[2];
    assert_eq!(z2.pad_connection, PadConnection::None);
    assert_eq!(z2.clearance, ZoneOutline::DEFAULT_CLEARANCE);
    assert_eq!(z2.island_removal, IslandRemoval::Always);

    // Zone 3 (B.Cu): all pour rules omitted -> KiCad defaults.
    let z3 = &loaded.board.zones[3];
    assert_eq!(z3.pad_connection, PadConnection::Thermal);
    assert_eq!(z3.clearance, ZoneOutline::DEFAULT_CLEARANCE);
    assert_eq!(z3.min_thickness, ZoneOutline::DEFAULT_MIN_THICKNESS);
    assert_eq!(z3.thermal_gap, ZoneOutline::DEFAULT_THERMAL_GAP);
    assert_eq!(
        z3.thermal_bridge_width,
        ZoneOutline::DEFAULT_THERMAL_BRIDGE_WIDTH
    );
    assert_eq!(z3.island_removal, IslandRemoval::Always);

    // Filled polygon loaded into `outer` with empty `holes`.
    assert_eq!(loaded.reference.zones.len(), 1);
    assert_eq!(loaded.reference.zones[0].polygons.len(), 1);
    assert!(loaded.reference.zones[0].polygons[0].holes.is_empty());
    assert!(
        loaded.warnings.is_empty(),
        "valid layers, pads, and zones should emit no warnings, got: {:?}",
        loaded.warnings
    );
}

#[test]
fn warns_and_defaults_non_positive_zone_min_thickness_and_thermal_bridge_width() {
    use pcb_core::ZoneOutline;

    let src = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 20 12) (layer "Edge.Cuts"))
      (zone
        (net "GND")
        (layer "F.Cu")
        (min_thickness 0)
        (fill yes (thermal_bridge_width 0))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 11) (xy 1 11)))
      )
      (zone
        (net "GND")
        (layer "B.Cu")
        (min_thickness -0.1)
        (fill yes (thermal_bridge_width -0.2))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 11) (xy 1 11)))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
        .expect("non-positive zone thicknesses must default with warnings");
    assert_eq!(loaded.board.validate(), Ok(()));
    assert_eq!(loaded.board.zones.len(), 2);

    for z in &loaded.board.zones {
        assert_eq!(z.min_thickness, ZoneOutline::DEFAULT_MIN_THICKNESS);
        assert_eq!(
            z.thermal_bridge_width,
            ZoneOutline::DEFAULT_THERMAL_BRIDGE_WIDTH
        );
    }

    let mt_warnings = loaded
        .warnings
        .iter()
        .filter(|w| w.contains("non-positive min_thickness"))
        .count();
    let tbw_warnings = loaded
        .warnings
        .iter()
        .filter(|w| w.contains("non-positive thermal_bridge_width"))
        .count();
    assert_eq!(mt_warnings, 2, "warnings: {:?}", loaded.warnings);
    assert_eq!(tbw_warnings, 2, "warnings: {:?}", loaded.warnings);
}

#[test]
fn copper_layer_role_warnings_handle_unrecognized_and_omitted_roles() {
    use pcb_core::LayerRole;

    let src = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" bogus_role)
        (2 "B.Cu")
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 20 12) (layer "Edge.Cuts"))
    )"#;

    let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
        .expect("unrecognized and omitted copper layer roles must default to Signal");
    assert_eq!(loaded.board.validate(), Ok(()));
    assert_eq!(loaded.board.layers.len(), 2);
    assert_eq!(loaded.board.layers[0].name, "F.Cu");
    assert_eq!(loaded.board.layers[0].role, LayerRole::Signal);
    assert_eq!(loaded.board.layers[1].name, "B.Cu");
    assert_eq!(loaded.board.layers[1].role, LayerRole::Signal);

    let role_warnings: Vec<&String> = loaded
        .warnings
        .iter()
        .filter(|w| w.contains("unrecognized role"))
        .collect();
    assert_eq!(role_warnings.len(), 1, "warnings: {:?}", loaded.warnings);
    assert!(
        role_warnings[0].contains("F.Cu") && role_warnings[0].contains("bogus_role"),
        "unexpected warning: {}",
        role_warnings[0]
    );
}

#[test]
fn pad_thermal_relief_override_warnings_cover_all_fields_and_cap_at_16() {
    // 1. Individual thermal_bridge_angle and thermal_bridge_width overrides each warn,
    //    while a normal pad without overrides produces no warnings.
    let single_src = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 20 12) (layer "Edge.Cuts"))
      (footprint "Test:U1"
        (at 5 6)
        (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net "GND") (thermal_bridge_angle 45))
        (pad "2" smd circle (at 2 0) (size 1.0 1.0) (layers "F.Cu") (net "GND") (thermal_bridge_width 0.3))
        (pad "3" smd circle (at 4 0) (size 1.0 1.0) (layers "F.Cu") (net "GND"))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(single_src, None, &KicadLoadOptions::default())
        .expect("per-pad thermal overrides must warn, not fail");
    assert_eq!(loaded.board.validate(), Ok(()));
    assert_eq!(loaded.warnings.len(), 2, "warnings: {:?}", loaded.warnings);
    assert!(loaded.warnings[0].contains("U1.1"));
    assert!(loaded.warnings[1].contains("U1.2"));

    // 2. More than 16 pads with thermal overrides caps warnings at 16.
    let mut pads = String::new();
    for i in 1..=18 {
        use std::fmt::Write;
        let x = f64::from(i) * 2.0;
        let _ = writeln!(
            pads,
            r#"        (pad "{i}" smd circle (at {x} 0) (size 1.0 1.0) (layers "F.Cu") (net "GND") (thermal_gap 0.3))"#
        );
    }
    let cap_src = format!(
        r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 50 12) (layer "Edge.Cuts"))
      (footprint "Test:U1"
        (at 2 6)
        (property "Reference" "U1")
{pads}      )
    )"#
    );

    let loaded_cap = parse_kicad_pcb_str(&cap_src, None, &KicadLoadOptions::default())
        .expect("many per-pad thermal overrides must cap warnings");
    assert_eq!(loaded_cap.board.validate(), Ok(()));
    assert_eq!(
        loaded_cap.warnings.len(),
        16,
        "expected warnings capped at 16, got: {:?}",
        loaded_cap.warnings
    );
}

#[test]
fn emits_parse_warnings_for_unsupported_kicad_zone_features_without_failing() {
    let src = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 20 12) (layer "Edge.Cuts"))
      (footprint "Test:U1"
        (at 5 6)
        (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net "GND") (thermal_gap 0.3))
      )
      (zone
        (net "GND")
        (layer "B.Cu")
        (hatch edge 0.5)
        (connect_pads (clearance 0.2))
        (fill yes
          (mode hatch)
          (smoothing fillet)
          (radius 0.5)
          (thermal_gap 0.2)
          (thermal_bridge_width 0.25)
        )
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 11) (xy 1 11)))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
        .expect("unsupported zone features must warn, not fail");
    assert_eq!(loaded.board.validate(), Ok(()));
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("unsupported fill mode 'hatch'")),
        "expected hatch fill mode warning, got: {:?}",
        loaded.warnings
    );
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("unsupported corner smoothing 'fillet'")),
        "expected corner smoothing warning, got: {:?}",
        loaded.warnings
    );
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("unsupported per-pad thermal relief override")),
        "expected per-pad thermal override warning, got: {:?}",
        loaded.warnings
    );
}

#[test]
fn all_ten_kicad_fixtures_have_expected_layer_roles_zone_rules_and_pad_overrides() {
    use pcb_core::{IslandRemoval, LayerRole, PadConnection};

    let fixtures_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .unwrap()
        .join("fixtures")
        .join("kicad");

    // Expected metadata audited in docs/research/kicad-zone-and-layer-semantics.md §4.1.
    let expected: &[(&str, usize, usize, usize)] = &[
        // (filename, expected_layers, expected_zone_outlines, expected_solid_pad_overrides)
        ("envelope_follower.kicad_pcb", 2, 2, 0),
        ("combined_unit.kicad_pcb", 4, 4, 8),
        ("drum_sequencer.kicad_pcb", 2, 2, 5),
        ("drum_sequencer_riser.kicad_pcb", 2, 2, 2),
        ("fm_drum.kicad_pcb", 2, 2, 2),
        ("hi_hat.kicad_pcb", 2, 2, 2),
        ("kick_drum.kicad_pcb", 2, 2, 2),
        ("output_mixer_2.kicad_pcb", 2, 2, 0),
        ("sample_breakout.kicad_pcb", 2, 1, 0),
        ("snare_drum.kicad_pcb", 2, 2, 2),
    ];

    for &(filename, exp_layers, exp_zones, exp_solid_overrides) in expected {
        let path = fixtures_dir.join(filename);
        let loaded = load_kicad_pcb_file(&path, &KicadLoadOptions::default())
            .unwrap_or_else(|e| panic!("failed to load {filename}: {e}"));
        loaded
            .board
            .validate()
            .unwrap_or_else(|e| panic!("failed to validate {filename}: {e}"));

        assert_eq!(loaded.board.layers.len(), exp_layers, "{filename} layers");
        assert_eq!(loaded.board.zones.len(), exp_zones, "{filename} zones");

        let solid_overrides = loaded
            .board
            .pads
            .iter()
            .filter(|p| p.zone_connect == Some(PadConnection::Solid))
            .count();
        assert_eq!(
            solid_overrides, exp_solid_overrides,
            "{filename} pad solid zone_connect override count"
        );

        // Every imported KiCad filled polygon preserves keyhole-seam compatibility (empty holes).
        for fz in &loaded.reference.zones {
            for poly in &fz.polygons {
                assert!(poly.holes.is_empty(), "{filename} imported poly holes");
            }
        }

        // Every pour zone across all 10 fixtures has priority 0 and IslandRemoval::Always.
        for z in &loaded.board.zones {
            assert_eq!(z.priority, 0, "{filename} zone priority");
            assert_eq!(
                z.island_removal,
                IslandRemoval::Always,
                "{filename} zone island_removal"
            );
            assert_eq!(z.clearance, Nm::from_mm(0.2), "{filename} zone clearance");
        }

        if filename == "combined_unit.kicad_pcb" {
            let roles: Vec<(&str, LayerRole)> = loaded
                .board
                .layers
                .iter()
                .map(|l| (l.name.as_str(), l.role))
                .collect();
            assert_eq!(
                roles,
                vec![
                    ("F.Cu", LayerRole::Signal),
                    ("In1.Cu", LayerRole::Power),
                    ("In2.Cu", LayerRole::Signal),
                    ("B.Cu", LayerRole::Signal),
                ]
            );
            // In2.Cu zone is Solid; F.Cu / In1.Cu / B.Cu zones are Thermal.
            let in2_id = loaded.board.layers[2].id;
            for z in &loaded.board.zones {
                if z.layer == in2_id {
                    assert_eq!(z.pad_connection, PadConnection::Solid);
                    assert_eq!(z.min_thickness, Nm::from_mm(0.2));
                } else {
                    assert_eq!(z.pad_connection, PadConnection::Thermal);
                }
                assert_eq!(z.thermal_gap, Nm::from_mm(0.18));
                assert_eq!(z.thermal_bridge_width, Nm::from_mm(0.2));
            }
        } else {
            for l in &loaded.board.layers {
                assert_eq!(l.role, LayerRole::Signal, "{filename} layer {}", l.name);
            }
            if filename == "envelope_follower.kicad_pcb" {
                for z in &loaded.board.zones {
                    assert_eq!(z.pad_connection, PadConnection::Thermal);
                    assert_eq!(z.min_thickness, Nm::from_mm(0.2));
                    assert_eq!(z.thermal_gap, Nm::from_mm(0.25));
                    assert_eq!(z.thermal_bridge_width, Nm::from_mm(0.3));
                }
            } else if filename == "sample_breakout.kicad_pcb" {
                let z = &loaded.board.zones[0];
                assert_eq!(z.layer, LayerId::BOTTOM);
                assert_eq!(z.pad_connection, PadConnection::Thermal);
                assert_eq!(z.min_thickness, Nm::from_mm(0.25));
                assert_eq!(z.thermal_gap, Nm::from_mm(0.5));
                assert_eq!(z.thermal_bridge_width, Nm::from_mm(0.5));
            }
        }
    }
}

#[test]
fn kicad_pro_named_netclass_track_width_clamped_up_to_board_min_trace_width() {
    let pro = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "min_track_width": 0.2
                }
            }
        },
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "track_width": 0.25,
                    "clearance": 0.2
                },
                {
                    "name": "Thin",
                    "track_width": 0.12,
                    "clearance": 0.15
                }
            ],
            "netclass_assignments": {
                "SIG1": "Thin"
            }
        }
    }"#;

    let loaded =
        parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded.metadata.rule_source, RuleSource::KicadPro);
    assert_eq!(loaded.board.rules.min_trace_width, Some(Nm::from_mm(0.2)));

    let sig1 = loaded
        .board
        .nets
        .iter()
        .find(|n| n.name == "SIG1")
        .expect("SIG1 net");
    assert_eq!(sig1.trace_width, Some(Nm::from_mm(0.2)));
    assert_eq!(sig1.min_trace_width, None);
    assert_eq!(sig1.clearance, Some(Nm::from_mm(0.15)));
    assert_eq!(
        loaded.board.effective_min_trace_width(sig1.id),
        Nm::from_mm(0.2)
    );
    assert!(loaded.board.validate().is_ok());
}

#[test]
fn per_net_rule_overrides_merge_field_by_field_and_respect_precedence() {
    let pro = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "min_track_width": 0.15
                }
            }
        },
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "track_width": 0.25,
                    "clearance": 0.2
                },
                {
                    "name": "Power",
                    "track_width": 0.6,
                    "clearance": 0.3
                }
            ],
            "netclass_assignments": {
                "GND": "Power"
            }
        }
    }"#;

    let mut opts = KicadLoadOptions::default();
    assert!(opts.rules_override.is_empty());
    assert!(NetRuleOverride::default().is_empty());
    assert!(
        !NetRuleOverride {
            trace_width: Some(Nm::from_mm(0.3)),
            ..NetRuleOverride::default()
        }
        .is_empty()
    );
    assert!(
        !NetRuleOverride {
            min_trace_width: Some(Nm::from_mm(0.2)),
            ..NetRuleOverride::default()
        }
        .is_empty()
    );
    assert!(
        !NetRuleOverride {
            clearance: Some(Nm::from_mm(0.2)),
            ..NetRuleOverride::default()
        }
        .is_empty()
    );

    // Override only trace_width on GND: clearance from .kicad_pro Power netclass is preserved.
    opts.rules_override.nets.insert(
        "GND".to_string(),
        NetRuleOverride {
            trace_width: Some(Nm::from_mm(0.8)),
            ..NetRuleOverride::default()
        },
    );
    assert!(!opts.rules_override.is_empty());

    let loaded = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &opts).unwrap();
    assert_eq!(loaded.metadata.rule_source, RuleSource::Override);
    assert!(loaded.warnings.is_empty());

    let gnd = loaded
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .expect("GND net");
    assert_eq!(gnd.trace_width, Some(Nm::from_mm(0.8)));
    assert_eq!(gnd.min_trace_width, None);
    assert_eq!(gnd.clearance, Some(Nm::from_mm(0.3)));

    // Override only clearance on GND: trace_width from .kicad_pro Power netclass is preserved.
    let mut clr_opts = KicadLoadOptions::default();
    clr_opts.rules_override.nets.insert(
        "GND".to_string(),
        NetRuleOverride {
            clearance: Some(Nm::from_mm(0.4)),
            ..NetRuleOverride::default()
        },
    );
    let loaded_clr = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &clr_opts).unwrap();
    assert_eq!(loaded_clr.metadata.rule_source, RuleSource::Override);
    let gnd_clr = loaded_clr
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .expect("GND net");
    assert_eq!(gnd_clr.trace_width, Some(Nm::from_mm(0.6)));
    assert_eq!(gnd_clr.clearance, Some(Nm::from_mm(0.4)));

    // Empty NetRuleOverride on a matching net does not promote RuleSource to Override.
    let mut empty_net_opts = KicadLoadOptions::default();
    empty_net_opts
        .rules_override
        .nets
        .insert("GND".to_string(), NetRuleOverride::default());
    let loaded_empty = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &empty_net_opts).unwrap();
    assert_eq!(loaded_empty.metadata.rule_source, RuleSource::KicadPro);
}

#[test]
fn per_net_rule_overrides_clamp_min_trace_width_and_target_width() {
    let pro = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "min_track_width": 0.2
                }
            }
        },
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "track_width": 0.25,
                    "clearance": 0.2
                },
                {
                    "name": "Power",
                    "track_width": 0.3,
                    "clearance": 0.25
                }
            ],
            "netclass_assignments": {
                "GND": "Power"
            }
        }
    }"#;

    // 1. min_trace_width override exceeding .kicad_pro net target raises net.trace_width;
    //    trace_width override lowered below board min_trace_width lowers net.min_trace_width.
    let mut opts = KicadLoadOptions::default();
    opts.rules_override.nets.insert(
        "GND".to_string(),
        NetRuleOverride {
            min_trace_width: Some(Nm::from_mm(0.4)),
            ..NetRuleOverride::default()
        },
    );
    opts.rules_override.nets.insert(
        "SIG1".to_string(),
        NetRuleOverride {
            trace_width: Some(Nm::from_mm(0.12)),
            ..NetRuleOverride::default()
        },
    );

    let loaded = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &opts).unwrap();
    assert!(loaded.board.validate().is_ok());

    let gnd = loaded
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .expect("GND net");
    assert_eq!(gnd.min_trace_width, Some(Nm::from_mm(0.4)));
    assert_eq!(gnd.trace_width, Some(Nm::from_mm(0.4)));
    assert_eq!(
        loaded.board.effective_min_trace_width(gnd.id),
        Nm::from_mm(0.4)
    );
    assert_eq!(loaded.board.effective_trace_width(gnd.id), Nm::from_mm(0.4));

    let sig1 = loaded
        .board
        .nets
        .iter()
        .find(|n| n.name == "SIG1")
        .expect("SIG1 net");
    assert_eq!(sig1.trace_width, Some(Nm::from_mm(0.12)));
    assert_eq!(sig1.min_trace_width, Some(Nm::from_mm(0.12)));
    assert_eq!(
        loaded.board.effective_min_trace_width(sig1.id),
        Nm::from_mm(0.12)
    );
    assert_eq!(
        loaded.board.effective_trace_width(sig1.id),
        Nm::from_mm(0.12)
    );

    // 2. Both trace_width and min_trace_width set with min > target: target is raised to min.
    let mut both_opts = KicadLoadOptions::default();
    both_opts.rules_override.nets.insert(
        "SIG1".to_string(),
        NetRuleOverride {
            trace_width: Some(Nm::from_mm(0.18)),
            min_trace_width: Some(Nm::from_mm(0.32)),
            ..NetRuleOverride::default()
        },
    );
    let loaded_both = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &both_opts).unwrap();
    let sig1_both = loaded_both
        .board
        .nets
        .iter()
        .find(|n| n.name == "SIG1")
        .expect("SIG1 net");
    assert_eq!(sig1_both.trace_width, Some(Nm::from_mm(0.32)));
    assert_eq!(sig1_both.min_trace_width, Some(Nm::from_mm(0.32)));

    // 3. min_trace_width alone on a net inheriting board rules.trace_width (0.25mm):
    //    raises net.trace_width to match when min > board rules.trace_width.
    let mut inherit_opts = KicadLoadOptions::default();
    inherit_opts.rules_override.nets.insert(
        "SIG1".to_string(),
        NetRuleOverride {
            min_trace_width: Some(Nm::from_mm(0.35)),
            ..NetRuleOverride::default()
        },
    );
    let loaded_inherit = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &inherit_opts).unwrap();
    let sig1_inherit = loaded_inherit
        .board
        .nets
        .iter()
        .find(|n| n.name == "SIG1")
        .expect("SIG1 net");
    assert_eq!(sig1_inherit.trace_width, Some(Nm::from_mm(0.35)));
    assert_eq!(sig1_inherit.min_trace_width, Some(Nm::from_mm(0.35)));

    // 4. Board-level min_trace_width override raises a narrower `.kicad_pro` named netclass target.
    let mut board_floor_opts = KicadLoadOptions::default();
    board_floor_opts.rules_override.min_trace_width = Some(Nm::from_mm(0.45));
    let loaded_bf = parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &board_floor_opts).unwrap();
    let gnd_bf = loaded_bf
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .expect("GND net");
    assert_eq!(gnd_bf.trace_width, Some(Nm::from_mm(0.45)));
    assert_eq!(gnd_bf.min_trace_width, None);
    assert!(loaded_bf.board.validate().is_ok());
}

#[test]
fn per_net_rule_override_warns_on_unknown_net() {
    let mut opts = KicadLoadOptions::default();
    opts.rules_override.nets.insert(
        "NO_SUCH_NET".to_string(),
        NetRuleOverride {
            trace_width: Some(Nm::from_mm(0.5)),
            ..NetRuleOverride::default()
        },
    );

    let loaded = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &opts).unwrap();
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("NO_SUCH_NET") && w.to_lowercase().contains("unknown")),
        "expected unknown net warning, got: {:?}",
        loaded.warnings
    );
    // No matching net override and no board-level override => RuleSource is not Override.
    assert_ne!(loaded.metadata.rule_source, RuleSource::Override);
}

#[test]
fn load_kicad_pcb_file_warns_when_sibling_kicad_dru_exists() {
    let tmp_dir = std::env::temp_dir().join(format!("pcb_io_dru_warn_test_{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp_dir);
    fs::create_dir_all(&tmp_dir).expect("create temp dir");

    let pcb_path = tmp_dir.join("sample.kicad_pcb");
    let dru_path = tmp_dir.join("sample.kicad_dru");
    fs::write(&pcb_path, SAMPLE_KICAD_8).expect("write .kicad_pcb");

    // Without sibling .kicad_dru: no .kicad_dru warning.
    let loaded_no_dru =
        load_kicad_pcb_file(&pcb_path, &KicadLoadOptions::default()).expect("load without dru");
    assert!(
        !loaded_no_dru
            .warnings
            .iter()
            .any(|w| w.contains("kicad_dru")),
        "unexpected .kicad_dru warning when absent: {:?}",
        loaded_no_dru.warnings
    );

    // With sibling .kicad_dru: non-fatal ParseWarning noting custom rules were not applied.
    fs::write(
        &dru_path,
        "(version 1)\n(rule \"custom\" (constraint track_width (min 0.3mm)))\n",
    )
    .expect("write .kicad_dru");
    let loaded_with_dru =
        load_kicad_pcb_file(&pcb_path, &KicadLoadOptions::default()).expect("load with dru");
    assert!(
        loaded_with_dru
            .warnings
            .iter()
            .any(|w| w.contains(".kicad_dru") && w.to_lowercase().contains("not applied")),
        "expected .kicad_dru warning, got: {:?}",
        loaded_with_dru.warnings
    );

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn skips_explicit_non_copper_filled_polygon_while_preserving_omitted_layer_fallback() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (37 "F.SilkS" user)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (zone
        (net 1) (net_name "GND") (layers "F.Cu" "B.Cu")
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 9) (xy 1 9)))
        (filled_polygon (layer "F.SilkS") (pts (xy 2 2) (xy 6 2) (xy 6 6) (xy 2 6)))
        (filled_polygon (layer "Unknown.Cu") (pts (xy 2 2) (xy 6 2) (xy 6 6) (xy 2 6)))
        (filled_polygon (layer "B.Cu") (pts (xy 2 2) (xy 18 2) (xy 18 8) (xy 2 8)))
        (filled_polygon (pts (xy 3 3) (xy 17 3) (xy 17 7) (xy 3 7)))
      )
    )
    "#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default())
        .expect("board with non-copper filled_polygon must parse");
    assert_eq!(loaded.board.validate(), Ok(()));
    // Only B.Cu (explicit copper) and omitted-layer fallback (F.Cu) should be imported.
    assert_eq!(loaded.metadata.filled_polygons_count, 2);
    assert_eq!(loaded.reference.zones.len(), 2);
    assert_eq!(loaded.reference.zones[0].layer, LayerId(0));
    assert_eq!(loaded.reference.zones[0].polygons.len(), 1);
    assert_eq!(loaded.reference.zones[1].layer, LayerId(1));
    assert_eq!(loaded.reference.zones[1].polygons.len(), 1);
}

#[test]
fn hardens_numeric_parsing_against_non_finite_and_sub_nanometer_values() {
    let pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (setup
        (trace_min 1e-9)
        (via_min_size 1e-9)
        (via_min_drill 1e-9)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
      (footprint "Test:U1"
        (at 0 0)
        (property "Reference" "U1")
        (pad "1" np_thru_hole circle (at 2 2) (size 1e-9 1e-9) (drill 1e-9) (layers "*.Cu"))
        (pad "2" thru_hole circle (at 5 5) (size 1.0 1.0) (drill 1e-9) (layers "*.Cu") (net 1 "GND"))
        (pad "3" smd rect (at NaN 5) (size 1.0 1.0) (layers "F.Cu") (net 1 "GND"))
        (pad "4" smd rect (at 8 5) (size inf 1.0) (layers "F.Cu") (net 1 "GND"))
      )
      (zone
        (net 1) (net_name "GND") (layer "F.Cu")
        (min_thickness 1e-9)
        (fill yes (thermal_bridge_width 1e-9))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 9) (xy 1 9)))
      )
    )
    "#;

    let pro = r#"{
      "board": {
        "design_settings": {
          "rules": {
            "min_via_diameter": 1e-9,
            "min_through_hole_diameter": 1e-9
          }
        }
      },
      "net_settings": {
        "classes": [
          {
            "name": "Default",
            "track_width": 1e-9,
            "via_diameter": 1e-9,
            "via_drill": 1e-9
          },
          {
            "name": "Power",
            "priority": 1,
            "track_width": 1e-9,
            "nets": ["GND"]
          }
        ]
      }
    }"#;

    let loaded = parse_kicad_pcb_str(pcb, Some(pro), &KicadLoadOptions::default())
        .expect("sub-nanometer and non-finite inputs must not fail validation");
    assert_eq!(loaded.board.validate(), Ok(()));

    // Only pad "2" survives (NPTH with 0nm drill and NaN/inf pads are skipped).
    assert_eq!(loaded.board.pads.len(), 1);
    assert_eq!(loaded.board.pads[0].name, "U1.2");
    assert_eq!(loaded.board.pads[0].drill, None);

    // Zone rules fall back to positive defaults with warnings.
    assert_eq!(loaded.board.zones.len(), 1);
    assert_eq!(
        loaded.board.zones[0].min_thickness,
        pcb_core::ZoneOutline::DEFAULT_MIN_THICKNESS
    );
    assert_eq!(
        loaded.board.zones[0].thermal_bridge_width,
        pcb_core::ZoneOutline::DEFAULT_THERMAL_BRIDGE_WIDTH
    );
    assert!(
        loaded.warnings.iter().any(|w| w.contains("min_thickness")),
        "expected min_thickness warning: {:?}",
        loaded.warnings
    );
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("thermal_bridge_width")),
        "expected thermal_bridge_width warning: {:?}",
        loaded.warnings
    );

    // Sub-nanometer .kicad_pro and setup rules were ignored so defaults remain positive.
    assert!(loaded.board.rules.trace_width > Nm::ZERO);
    assert!(loaded.board.rules.via_diameter > Nm::ZERO);
    assert!(loaded.board.rules.via_drill > Nm::ZERO);
    assert_eq!(loaded.board.rules.min_via_diameter, None);
    assert_eq!(loaded.board.rules.min_via_drill, None);
    assert_eq!(loaded.board.nets[0].trace_width, None);

    // Positive legacy `(setup ...)` rules apply cleanly, while negative values are ignored.
    let setup_pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (setup
        (trace_min 0.2)
        (via_min_size 0.5)
        (via_min_drill 0.25)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
    )
    "#;
    let loaded_setup = parse_kicad_pcb_str(setup_pcb, None, &KicadLoadOptions::default())
        .expect("positive setup rules must parse");
    assert_eq!(loaded_setup.metadata.rule_source, RuleSource::KicadPcbSetup);
    assert_eq!(loaded_setup.board.rules.trace_width, Nm::from_mm(0.2));
    assert_eq!(loaded_setup.board.rules.via_diameter, Nm::from_mm(0.5));
    assert_eq!(loaded_setup.board.rules.via_drill, Nm::from_mm(0.25));

    let neg_setup_pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (setup
        (trace_min -0.2)
        (via_min_size -0.5)
        (via_min_drill -0.25)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
    )
    "#;
    let loaded_neg = parse_kicad_pcb_str(neg_setup_pcb, None, &KicadLoadOptions::default())
        .expect("negative setup rules must be ignored");
    assert_eq!(loaded_neg.metadata.rule_source, RuleSource::Default);
}

#[test]
fn clamps_fallback_via_drill_below_small_via_diameters() {
    // 1. Target via_diameter <= 10_000 nm with via_drill >= via_diameter.
    let opts_small_target = KicadLoadOptions {
        rules_override: DesignRulesOverride {
            via_diameter: Some(Nm(10_000)),
            via_drill: Some(Nm(12_000)),
            ..DesignRulesOverride::default()
        },
        ..KicadLoadOptions::default()
    };
    let loaded = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &opts_small_target)
        .expect("small via_diameter fallback drill must stay strictly below diameter");
    assert_eq!(loaded.board.validate(), Ok(()));
    assert_eq!(loaded.board.rules.via_diameter, Nm(10_000));
    assert_eq!(loaded.board.rules.via_drill, Nm(5_000));

    // 2. Effective min_via_diameter <= 10_000 nm with effective min_via_drill >= min_via_diameter.
    let opts_small_floor = KicadLoadOptions {
        rules_override: DesignRulesOverride {
            via_diameter: Some(Nm(10_000)),
            min_via_diameter: Some(Nm(6_000)),
            via_drill: Some(Nm(8_000)),
            ..DesignRulesOverride::default()
        },
        ..KicadLoadOptions::default()
    };
    let loaded_floor = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &opts_small_floor)
        .expect("small min_via_diameter fallback min_via_drill must stay strictly below floor");
    assert_eq!(loaded_floor.board.validate(), Ok(()));
    assert_eq!(loaded_floor.board.rules.min_via_diameter, Some(Nm(6_000)));
    assert_eq!(loaded_floor.board.rules.min_via_drill, Some(Nm(3_000)));
}

#[test]
fn edge_cuts_circle_and_large_arcs_honor_tolerance_sanitization_and_emit_cap_warning() {
    // 1. 50 mm radius circular board meets 0.001 mm sagitta with 497 vertices and 0 cap warnings.
    let circle_50_pcb = r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_circle (center 50 50) (end 100 50) (layer "Edge.Cuts"))
      (gr_circle (center -1e308 0) (end 1e308 0) (layer "Edge.Cuts"))
    )
    "#;
    let loaded_50 = parse_kicad_pcb_str(circle_50_pcb, None, &KicadLoadOptions::default())
        .expect("50 mm circular board must parse");
    assert_eq!(loaded_50.board.validate(), Ok(()));
    let poly_50 = loaded_50
        .board
        .outline_polygon
        .as_ref()
        .expect("circular board must produce outline_polygon");
    assert_eq!(poly_50.vertices.len(), 497);
    assert!(
        !loaded_50
            .warnings
            .iter()
            .any(|w| w.contains("tessellation cap")),
        "50 mm circle must not hit 1024-step cap: {:?}",
        loaded_50.warnings
    );

    // Non-finite or non-positive arc_tolerance_mm sanitizes to 0.001 mm (exact 497 vertices).
    for bad_tol in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -0.5, 0.0] {
        let opts = KicadLoadOptions {
            arc_tolerance_mm: Some(bad_tol),
            ..KicadLoadOptions::default()
        };
        let loaded = parse_kicad_pcb_str(circle_50_pcb, None, &opts)
            .expect("invalid arc_tolerance_mm must sanitize cleanly");
        assert_eq!(
            loaded
                .board
                .outline_polygon
                .as_ref()
                .unwrap()
                .vertices
                .len(),
            497,
            "arc_tolerance_mm={bad_tol:?} should fall back to 0.001 mm"
        );
    }

    // Tiny positive tolerance clamps to 0.0001 mm, where r = 50 mm requires 1571 > 1024 steps
    // and emits a single summarized cap warning.
    let opts_tiny = KicadLoadOptions {
        arc_tolerance_mm: Some(1e-9),
        ..KicadLoadOptions::default()
    };
    let loaded_tiny = parse_kicad_pcb_str(circle_50_pcb, None, &opts_tiny)
        .expect("tiny arc_tolerance_mm must clamp and emit cap warning");
    assert_eq!(
        loaded_tiny
            .board
            .outline_polygon
            .as_ref()
            .unwrap()
            .vertices
            .len(),
        1024
    );
    let cap_warnings: Vec<_> = loaded_tiny
        .warnings
        .iter()
        .filter(|w| w.contains("1024-step tessellation cap"))
        .collect();
    assert_eq!(
        cap_warnings.len(),
        1,
        "expected 1 summarized cap warning: {:?}",
        loaded_tiny.warnings
    );
    assert!(
        cap_warnings[0].contains("1 arc/circle"),
        "unexpected cap warning text: {}",
        cap_warnings[0]
    );

    // 2. Multiple cap-hitting primitives (Edge.Cuts circle + Edge.Cuts arc + copper track arc
    //    + keepout polygon arc + zone polygon arc + filled_polygon arc) produce ONE summary warning.
    let r = 4000.0_f64;
    let mid = r * std::f64::consts::FRAC_PI_4.cos();
    let multi_cap_pcb = format!(
        r#"
    (kicad_pcb (version 20240108) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "GND")
      (gr_circle (center 500 500) (end 800 500) (layer "Edge.Cuts"))
      (gr_arc (start {r} 0) (mid {mid} {mid}) (end 0 {r}) (layer "Edge.Cuts"))
      (arc (start {r} 0) (mid {mid} {mid}) (end 0 {r}) (width 0.25) (layer "F.Cu") (net 1))
      (zone
        (net 0) (net_name "") (layer "F.Cu") (name "KO_ARC")
        (keepout (tracks not_allowed) (vias not_allowed) (copperpour allowed))
        (polygon (pts (xy 0 0) (arc (start {r} 0) (mid {mid} {mid}) (end 0 {r}))))
      )
      (zone
        (net 1) (net_name "GND") (layer "F.Cu")
        (polygon (pts (xy 0 0) (arc (start {r} 0) (mid {mid} {mid}) (end 0 {r}))))
        (filled_polygon (layer "F.Cu") (pts (xy 0 0) (arc (start {r} 0) (mid {mid} {mid}) (end 0 {r}))))
      )
    )
    "#
    );
    let loaded_multi = parse_kicad_pcb_str(&multi_cap_pcb, None, &KicadLoadOptions::default())
        .expect("multiple cap-hitting arcs/circles must parse");
    assert_eq!(loaded_multi.board.validate(), Ok(()));
    assert_eq!(loaded_multi.reference.tracks.len(), 1024);
    let multi_cap_warnings: Vec<_> = loaded_multi
        .warnings
        .iter()
        .filter(|w| w.contains("1024-step tessellation cap"))
        .collect();
    assert_eq!(
        multi_cap_warnings.len(),
        1,
        "expected exactly 1 summarized cap warning: {:?}",
        loaded_multi.warnings
    );
    assert!(
        multi_cap_warnings[0].contains("6 arc/circle"),
        "expected all 6 cap-hitting primitives counted, got: {}",
        multi_cap_warnings[0]
    );
}

#[test]
fn pad_warning_cap_is_independent_of_prior_board_warnings() {
    use std::fmt::Write;

    let mut body = String::new();
    // Emit 18 non-pad warnings (invalid footprint zone_connect) before the custom pads.
    for i in 1..=18 {
        let _ = writeln!(
            body,
            r#"      (footprint "Test:FP{i}" (at {i} 2) (property "Reference" "R{i}") (zone_connect 99))"#
        );
    }
    // Now add 19 unrecognized-shape pads in a subsequent footprint.
    body.push_str("      (footprint \"Test:CUSTOM\" (at 2 6) (property \"Reference\" \"U1\")\n");
    for i in 1..=19 {
        let x = f64::from(i);
        let _ = writeln!(
            body,
            r#"        (pad "{i}" smd future_shape (at {x} 0) (size 0.8 0.8) (layers "F.Cu") (net "GND"))"#
        );
    }
    body.push_str("      )\n");

    let pcb = format!(
        r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 30 12) (layer "Edge.Cuts"))
{body}    )"#
    );

    let loaded = parse_kicad_pcb_str(&pcb, None, &KicadLoadOptions::default())
        .expect("board with many footprint and pad warnings must parse");
    assert_eq!(loaded.board.validate(), Ok(()));

    let fp_warnings = loaded
        .warnings
        .iter()
        .filter(|w| w.contains("unrecognized zone_connect"))
        .count();
    let pad_warnings = loaded
        .warnings
        .iter()
        .filter(|w| w.contains("as bounding rect"))
        .count();
    assert_eq!(fp_warnings, 18, "all 18 footprint warnings must be kept");
    assert_eq!(
        pad_warnings, 16,
        "dedicated pad warning cap must emit 16 pad warnings regardless of prior warnings"
    );
}

#[test]
fn parses_trapezoid_and_custom_pads_convexhull_and_outline() {
    let pcb = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 40 20) (layer "Edge.Cuts"))
      (net 0 "")
      (net 1 "SIG1")
      (net 2 "GND")
      (footprint "Test:POLY" (layer "F.Cu") (at 10 10)
        (property "Reference" "U1")
        (pad "1" smd trapezoid (at 0 0) (size 4 2) (rect_delta 1 0) (layers "F.Cu") (net 1 "SIG1"))
        (pad "2" smd trapezoid (at 8 0) (size 4 2) (rect_delta 0 1) (layers "F.Cu") (net 1 "SIG1"))
        (pad "3" smd custom (at 16 0) (size 1 1) (layers "F.Cu") (net 2 "GND")
          (options (clearance outline) (anchor rect))
          (primitives
            (gr_poly (pts (xy -0.5 0.5) (xy 2.5 0.5) (xy 2.5 -0.5) (xy -0.5 -0.5)) (width 0) (fill yes))
            (gr_line (start 0 0) (end 0 -2) (width 0.8))
          )
        )
        (pad "4" smd custom (at 24 0) (size 1 1) (layers "F.Cu") (net 2 "GND")
          (options (clearance convexhull) (anchor circle))
          (primitives
            (gr_rect (start -0.5 -0.5) (end 2.5 0.5) (width 0) (fill yes))
            (gr_rect (start -0.5 -2.5) (end 0.5 0.5) (width 0) (fill yes))
          )
        )
      )
    )"#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default())
        .expect("trapezoid & custom pad board must parse");
    assert_eq!(loaded.board.validate(), Ok(()));
    assert!(
        loaded
            .warnings
            .iter()
            .all(|w| !w.contains("as bounding rect")),
        "trapezoid and custom pads must not emit bounding-rect warnings: {:?}",
        loaded.warnings
    );

    let pad = |name: &str| {
        loaded
            .board
            .pads
            .iter()
            .find(|p| p.name == name)
            .unwrap_or_else(|| panic!("missing pad {name}"))
    };

    // U1.1: trapezoid (size 4 2) (rect_delta 1 0) -> left height 3 mm, right height 1 mm.
    match &pad("U1.1").shape {
        pcb_core::PadShape::Polygons(polys) => {
            assert_eq!(polys.len(), 1);
            assert_eq!(
                polys[0].vertices,
                vec![
                    pcb_core::Point::mm(-2.0, -1.5),
                    pcb_core::Point::mm(2.0, -0.5),
                    pcb_core::Point::mm(2.0, 0.5),
                    pcb_core::Point::mm(-2.0, 1.5),
                ]
            );
        }
        other => panic!("expected Polygons for U1.1, got {other:?}"),
    }

    // U1.2: trapezoid (size 4 2) (rect_delta 0 1) -> math bottom width 5 mm, top width 3 mm.
    match &pad("U1.2").shape {
        pcb_core::PadShape::Polygons(polys) => {
            assert_eq!(polys.len(), 1);
            assert_eq!(
                polys[0].vertices,
                vec![
                    pcb_core::Point::mm(-2.5, -1.0),
                    pcb_core::Point::mm(2.5, -1.0),
                    pcb_core::Point::mm(1.5, 1.0),
                    pcb_core::Point::mm(-1.5, 1.0),
                ]
            );
        }
        other => panic!("expected Polygons for U1.2, got {other:?}"),
    }

    // U1.3: custom (clearance outline) -> anchor + 2 primitives = 3 polygons; notch at (+1.5, +1.5)
    // in pad-local math coordinates (above the horizontal bar, right of the vertical gr_line)
    // has positive distance!
    let p3 = pad("U1.3");
    match &p3.shape {
        pcb_core::PadShape::Polygons(polys) => assert_eq!(polys.len(), 3),
        other => panic!("expected Polygons for U1.3, got {other:?}"),
    }
    let notch_world = pcb_core::Point::nm(
        p3.position.x.0 + pcb_core::Nm::from_mm(1.5).0,
        p3.position.y.0 + pcb_core::Nm::from_mm(1.5).0,
    );
    assert!(
        pcb_core::distance::point_to_pad_distance_nm(notch_world, p3) > 900_000.0,
        "outline custom pad must preserve concave L-notch"
    );

    // U1.4: custom (clearance convexhull) -> collapsed to 1 convex hull polygon; the L-notch
    // midpoint (+1.0, +1.0) in pad-local math coordinates lies inside the convex hull (distance 0).
    let p4 = pad("U1.4");
    match &p4.shape {
        pcb_core::PadShape::Polygons(polys) => assert_eq!(polys.len(), 1),
        other => panic!("expected 1 convex-hull polygon for U1.4, got {other:?}"),
    }
    let hull_inner = pcb_core::Point::nm(
        p4.position.x.0 + pcb_core::Nm::from_mm(1.0).0,
        p4.position.y.0 + pcb_core::Nm::from_mm(1.0).0,
    );
    assert_eq!(
        pcb_core::distance::point_to_pad_distance_nm(hull_inner, p4),
        0.0,
        "convexhull custom pad must fill the concave L-notch"
    );
}

#[test]
fn parses_per_netclass_via_targets_and_clamps_partial_overrides() {
    let pcb = r#"(kicad_pcb
      (version 20240108)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "GND")
      (net 2 "PWR")
      (net 3 "DRILL_ONLY")
      (net 4 "DIAM_ONLY")
      (net 5 "BELOW_FLOOR")
      (net 6 "COMPOSITE")
      (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts"))
      (footprint "Test:FP" (at 10 10)
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "GND"))
        (pad "2" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net 2 "PWR"))
        (pad "3" smd circle (at 4 0) (size 1 1) (layers "F.Cu") (net 3 "DRILL_ONLY"))
        (pad "4" smd circle (at 6 0) (size 1 1) (layers "F.Cu") (net 4 "DIAM_ONLY"))
        (pad "5" smd circle (at 8 0) (size 1 1) (layers "F.Cu") (net 5 "BELOW_FLOOR"))
        (pad "6" smd circle (at 10 0) (size 1 1) (layers "F.Cu") (net 6 "COMPOSITE"))
      )
    )"#;

    let pro = r#"{
      "board": {
        "design_settings": {
          "rules": {
            "min_via_diameter": 0.45,
            "min_through_hole_diameter": 0.20,
            "min_via_annular_width": 0.10
          }
        }
      },
      "net_settings": {
        "classes": [
          { "name": "Default", "track_width": 0.25, "clearance": 0.20, "via_diameter": 0.60, "via_drill": 0.30 },
          { "name": "Power", "priority": 1, "via_diameter": 1.00, "via_drill": 0.50 },
          { "name": "DrillOnly", "priority": 2, "via_drill": 0.50 },
          { "name": "DiamOnly", "priority": 2, "via_diameter": 0.45 },
          { "name": "TooSmall", "priority": 2, "via_diameter": 0.30, "via_drill": 0.10 },
          { "name": "HiDiam", "priority": 1, "via_diameter": 0.90 },
          { "name": "LoDrill", "priority": 2, "via_diameter": 0.70, "via_drill": 0.40 }
        ],
        "netclass_assignments": {
          "PWR": "Power",
          "DRILL_ONLY": "DrillOnly",
          "DIAM_ONLY": "DiamOnly",
          "BELOW_FLOOR": "TooSmall",
          "COMPOSITE": ["LoDrill", "HiDiam"]
        }
      }
    }"#;

    let loaded = parse_kicad_pcb_str(pcb, Some(pro), &KicadLoadOptions::default())
        .expect("board with per-netclass vias must load");
    assert_eq!(loaded.board.validate(), Ok(()));

    let net_by_name = |name: &str| {
        loaded
            .board
            .nets
            .iter()
            .find(|n| n.name == name)
            .expect(name)
    };

    // Unassigned net falls back to board Default rules.
    let gnd = net_by_name("GND");
    assert_eq!(gnd.via_diameter, None);
    assert_eq!(gnd.via_drill, None);
    assert_eq!(
        loaded.board.effective_via_diameter(gnd.id),
        Nm::from_mm(0.60)
    );
    assert_eq!(loaded.board.effective_via_drill(gnd.id), Nm::from_mm(0.30));

    // Power netclass sets both diameter and drill.
    let pwr = net_by_name("PWR");
    assert_eq!(pwr.via_diameter, Some(Nm::from_mm(1.00)));
    assert_eq!(pwr.via_drill, Some(Nm::from_mm(0.50)));

    // Partial via_drill=0.50 with default via_diameter=0.60 violates min_via_annular_ring=0.10:
    // diameter is automatically raised to 0.50 + 2*0.10 = 0.70.
    let drill_only = net_by_name("DRILL_ONLY");
    assert_eq!(drill_only.via_drill, Some(Nm::from_mm(0.50)));
    assert_eq!(drill_only.via_diameter, Some(Nm::from_mm(0.70)));

    // Partial via_diameter=0.45 with default via_drill=0.30 violates min_via_annular_ring=0.10:
    // diameter is automatically raised to 0.30 + 2*0.10 = 0.50.
    let diam_only = net_by_name("DIAM_ONLY");
    assert_eq!(diam_only.via_diameter, Some(Nm::from_mm(0.50)));
    assert_eq!(diam_only.via_drill, None);

    // Below-floor netclass is clamped up to min_via_diameter=0.45 and min_via_drill=0.20.
    let below_floor = net_by_name("BELOW_FLOOR");
    assert_eq!(below_floor.via_diameter, Some(Nm::from_mm(0.45)));
    assert_eq!(below_floor.via_drill, Some(Nm::from_mm(0.20)));

    // Composite netclasses resolve via_diameter and via_drill independently by priority:
    // HiDiam (priority 1) supplies via_diameter=0.90; LoDrill (priority 2) supplies via_drill=0.40.
    let composite = net_by_name("COMPOSITE");
    assert_eq!(composite.via_diameter, Some(Nm::from_mm(0.90)));
    assert_eq!(composite.via_drill, Some(Nm::from_mm(0.40)));

    // NetRuleOverride via_diameter / via_drill merge field-by-field and clamp partial overrides.
    assert!(
        !NetRuleOverride {
            via_diameter: Some(Nm::from_mm(0.8)),
            ..NetRuleOverride::default()
        }
        .is_empty()
    );
    assert!(
        !NetRuleOverride {
            via_drill: Some(Nm::from_mm(0.4)),
            ..NetRuleOverride::default()
        }
        .is_empty()
    );

    let mut ov_opts = KicadLoadOptions::default();
    ov_opts.rules_override.nets.insert(
        "GND".to_string(),
        NetRuleOverride {
            via_drill: Some(Nm::from_mm(0.55)),
            ..NetRuleOverride::default()
        },
    );
    let loaded_ov = parse_kicad_pcb_str(pcb, Some(pro), &ov_opts).unwrap();
    assert_eq!(loaded_ov.metadata.rule_source, RuleSource::Override);
    let gnd_ov = loaded_ov
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .unwrap();
    assert_eq!(gnd_ov.via_drill, Some(Nm::from_mm(0.55)));
    assert_eq!(gnd_ov.via_diameter, Some(Nm::from_mm(0.75)));
}

#[test]
fn min_resolved_spokes_loads_from_kicad_pro_zone_and_override() {
    let pcb = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
      (footprint "Test:Pad"
        (layer "F.Cu") (at 5 5)
        (property "Reference" "U1")
        (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net "GND")
          (thermal_bridge_angle 45)
        )
      )
      (zone (net "GND") (layer "F.Cu")
        (connect_pads (clearance 0.3))
        (min_thickness 0.25)
        (min_resolved_spokes 3)
        (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.4))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))
      )
      (zone (net "GND") (layer "B.Cu")
        (connect_pads (clearance 0.3))
        (min_thickness 0.25)
        (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.4))
        (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))
      )
    )"#;

    let pro = r#"{
      "board": {
        "design_settings": {
          "rules": {
            "min_resolved_spokes": 2
          }
        }
      }
    }"#;

    // 1. Without .kicad_pro, board min_resolved_spokes defaults to None.
    let no_pro = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default())
        .expect("parse without .kicad_pro");
    assert_eq!(no_pro.board.rules.min_resolved_spokes, None);
    assert_eq!(no_pro.board.zones[0].min_resolved_spokes, Some(3));
    assert_eq!(no_pro.board.zones[1].min_resolved_spokes, None);
    assert_eq!(
        no_pro.board.zones[0].effective_min_resolved_spokes(&no_pro.board.rules),
        3
    );
    assert_eq!(
        no_pro.board.zones[1].effective_min_resolved_spokes(&no_pro.board.rules),
        0
    );
    assert!(
        no_pro
            .warnings
            .iter()
            .any(|w| w.contains("per-pad thermal relief override")),
        "per-pad thermal_bridge_angle must remain a non-fatal import warning: {:?}",
        no_pro.warnings
    );

    // 2. With .kicad_pro, board rule loads Some(2) and zone without override inherits 2.
    let with_pro = parse_kicad_pcb_str(pcb, Some(pro), &KicadLoadOptions::default())
        .expect("parse with .kicad_pro");
    assert_eq!(with_pro.metadata.rule_source, RuleSource::KicadPro);
    assert_eq!(with_pro.board.rules.min_resolved_spokes, Some(2));
    assert_eq!(
        with_pro.board.zones[0].effective_min_resolved_spokes(&with_pro.board.rules),
        3
    );
    assert_eq!(
        with_pro.board.zones[1].effective_min_resolved_spokes(&with_pro.board.rules),
        2
    );

    // 3. Explicit DesignRulesOverride takes highest precedence over .kicad_pro.
    let ov_opts = KicadLoadOptions {
        rules_override: DesignRulesOverride {
            min_resolved_spokes: Some(0),
            ..DesignRulesOverride::default()
        },
        ..KicadLoadOptions::default()
    };
    assert!(!ov_opts.rules_override.is_empty());
    let with_ov = parse_kicad_pcb_str(pcb, Some(pro), &ov_opts).expect("parse with override");
    assert_eq!(with_ov.metadata.rule_source, RuleSource::Override);
    assert_eq!(with_ov.board.rules.min_resolved_spokes, Some(0));
    assert_eq!(
        with_ov.board.zones[1].effective_min_resolved_spokes(&with_ov.board.rules),
        0
    );
}

#[test]
fn flattens_positive_pad_and_footprint_local_clearance_overrides() {
    let pcb = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts"))
      (footprint "Test:FP_OVERRIDDEN" (at 5 5)
        (property "Reference" "U1")
        (clearance 0.45)
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "SIG"))
        (pad "2" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net "SIG") (clearance 0.12))
        (pad "3" smd circle (at 4 0) (size 1 1) (layers "F.Cu") (net "SIG") (clearance 0))
        (pad "4" smd circle (at 6 0) (size 1 1) (layers "F.Cu") (net "SIG") (clearance -0.1))
        (pad "5" np_thru_hole circle (at 8 0) (size 2 2) (drill 2) (layers "*.Cu"))
        (pad "6" np_thru_hole circle (at 11 0) (size 2 2) (drill 2) (layers "*.Cu") (clearance 0.75))
      )
      (footprint "Test:FP_ZERO" (at 5 12)
        (property "Reference" "U2")
        (clearance 0)
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "SIG"))
        (pad "2" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net "SIG") (clearance 0.6))
        (pad "3" smd circle (at 4 0) (size 1 1) (layers "F.Cu") (net "SIG") (clearance -0.25))
      )
    )"#;

    let loaded =
        parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).expect("parse clearance pcb");
    assert_eq!(loaded.board.validate(), Ok(()));

    let pad_clr = |name: &str| {
        loaded
            .board
            .pads
            .iter()
            .find(|p| p.name == name)
            .unwrap_or_else(|| panic!("missing pad {name}"))
            .clearance
    };

    assert_eq!(pad_clr("U1.1"), Some(Nm::from_mm(0.45))); // inherited from footprint
    assert_eq!(pad_clr("U1.2"), Some(Nm::from_mm(0.12))); // pad overrides footprint (tighter)
    assert_eq!(pad_clr("U1.3"), Some(Nm::from_mm(0.45))); // pad 0 inherits footprint
    assert_eq!(pad_clr("U1.4"), Some(Nm::from_mm(0.45))); // negative pad ignored -> inherits footprint
    assert_eq!(pad_clr("U1.5"), Some(Nm::from_mm(0.45))); // NPTH inherits footprint
    assert_eq!(pad_clr("U1.6"), Some(Nm::from_mm(0.75))); // NPTH pad overrides footprint
    assert_eq!(pad_clr("U2.1"), None); // footprint 0 ignored
    assert_eq!(pad_clr("U2.2"), Some(Nm::from_mm(0.60))); // pad override with no footprint override
    assert_eq!(pad_clr("U2.3"), None); // negative pad clearance ignored
}

#[test]
fn parse_pad_identity_property_mask_and_via_protection_variants() {
    use pcb_core::{PadIdentity, PadMaskSides, PadProperty, ViaInPadPolicy, ViaProtection};

    let pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
        (layers
            (0 "F.Cu" signal)
            (2 "B.Cu" signal)
            (37 "F.Mask" user)
            (38 "B.Mask" user)
            (44 "Edge.Cuts" user)
        )
        (setup
            (tenting (front yes) (back no))
            (filling no)
            (capping no)
            (pcbplotparams (viasonmask true))
        )
        (net 0 "")
        (net 1 "GND")
        (net 2 "SIG")
        (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
        (footprint "QFN" (layer "F.Cu") (at 5 5)
            (property "Reference" "U1")
            (attr smd)
            (pad "1" smd rect (at -2 0) (size 0.5 0.8) (layers "F.Cu" "F.Mask") (net 2 "SIG"))
            (pad "2" smd rect (at 2 0) (size 0.5 0.8) (layers "F.Cu") (property pad_prop_bga) (net 2 "SIG"))
            (pad "EP" smd rect (at 0 0) (size 3.0 3.0) (layers "F.Cu" "F.Mask") (property pad_prop_heatsink) (net 1 "GND"))
        )
        (footprint "DNP_PART" (layer "F.Cu") (at 15 5)
            (property "Reference" "U2")
            (attr smd dnp)
            (pad "1" smd rect (at 0 0) (size 1.0 1.0) (layers "B.Cu" "B.Mask") (property pad_prop_testpoint) (net 1 "GND"))
        )
        (via (at 5 5) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1 "GND"))
        (via (at 10 10) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2 "SIG") (filling yes) (capping yes))
        (via (at 12 10) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2 "SIG") (tenting none))
    )"#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();

    // Board setup: KiCad 10 `(tenting (front yes) (back no))` overrides legacy `(viasonmask true)`.
    assert_eq!(
        loaded.board.rules.via_protection,
        ViaProtection {
            tented_front: true,
            tented_back: false,
            filled: false,
            capped: false,
        }
    );

    // Pad identity, property, and mask sides.
    let p_sig = loaded.board.pads.iter().find(|p| p.name == "U1.1").unwrap();
    assert_eq!(
        p_sig.identity,
        Some(PadIdentity {
            refdes: "U1".into(),
            number: "1".into(),
            dnp_or_board_only: false,
        })
    );
    assert_eq!(p_sig.property, PadProperty::None);
    assert_eq!(
        p_sig.mask_layers,
        PadMaskSides {
            front: true,
            back: false
        }
    );

    let p_bga = loaded.board.pads.iter().find(|p| p.name == "U1.2").unwrap();
    assert_eq!(p_bga.property, PadProperty::Bga);
    assert_eq!(
        p_bga.mask_layers,
        PadMaskSides {
            front: false,
            back: false
        }
    );

    let p_ep = loaded
        .board
        .pads
        .iter()
        .find(|p| p.name == "U1.EP")
        .unwrap();
    assert_eq!(p_ep.property, PadProperty::Heatsink);

    let p_dnp = loaded.board.pads.iter().find(|p| p.name == "U2.1").unwrap();
    assert_eq!(
        p_dnp.identity,
        Some(PadIdentity {
            refdes: "U2".into(),
            number: "1".into(),
            dnp_or_board_only: true,
        })
    );
    assert_eq!(p_dnp.property, PadProperty::TestPoint);
    assert_eq!(
        p_dnp.mask_layers,
        PadMaskSides {
            front: false,
            back: true
        }
    );

    // Vias: via 0 inherits board default (None), via 1 overrides filling+capping while inheriting tenting,
    // via 2 has `(tenting none)` which inherits board default (None).
    assert_eq!(loaded.reference.vias.len(), 3);
    assert_eq!(loaded.reference.vias[0].protection, None);
    assert_eq!(
        loaded.reference.vias[1].protection,
        Some(ViaProtection {
            tented_front: true,
            tented_back: false,
            filled: true,
            capped: true,
        })
    );
    assert_eq!(loaded.reference.vias[2].protection, None);

    // Legacy `(pcbplotparams (viasonmask true))` without `(tenting ...)` sets both sides untented.
    let legacy_pcb = r#"(kicad_pcb (version 20221018) (generator "pcbnew")
        (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
        (setup (pcbplotparams (viasonmask true)))
        (net 0 "") (net 1 "N1")
        (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts"))
        (footprint "R" (layer "F.Cu") (at 5 5)
            (fp_text reference "R1" (at 0 0))
            (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "N1"))
        )
    )"#;
    let legacy = parse_kicad_pcb_str(legacy_pcb, None, &KicadLoadOptions::default()).unwrap();
    assert_eq!(
        legacy.board.rules.via_protection,
        ViaProtection {
            tented_front: false,
            tented_back: false,
            filled: false,
            capped: false,
        }
    );

    // DesignRulesOverride::via_in_pad overrides default ThermalPadsOnly.
    let ov_opts = KicadLoadOptions {
        rules_override: DesignRulesOverride {
            via_in_pad: Some(ViaInPadPolicy::AllowFilledAndCapped),
            ..DesignRulesOverride::default()
        },
        ..KicadLoadOptions::default()
    };
    let with_ov = parse_kicad_pcb_str(pcb, None, &ov_opts).unwrap();
    assert_eq!(
        with_ov.board.rules.via_in_pad,
        ViaInPadPolicy::AllowFilledAndCapped
    );
}

#[test]
fn parses_copper_graphics_and_emits_copper_text_warning() {
    use pcb_core::{CopperGraphicShape, Point};

    let pcb = r#"
(kicad_pcb (version 20241229) (generator "test")
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
    (37 "F.SilkS" user)
  )
  (net 0 "")
  (net 1 "SIG")
  (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
  (gr_line (start 5 5) (end 15 5) (stroke (width 0.4) (type solid)) (layer "F.Cu"))
  (gr_arc (start 5 10) (mid 10 8) (end 15 10) (stroke (width 0.3) (type solid)) (layer "F.Cu"))
  (gr_rect (start 2 15) (end 6 19) (stroke (width 0.2) (type solid)) (fill none) (layer "F.Cu"))
  (gr_rect (start 10 15) (end 14 19) (stroke (width 0.4) (type solid)) (fill yes) (layer "F.Cu"))
  (gr_circle (center 22 17) (end 24 17) (stroke (width 0.2) (type solid)) (fill none) (layer "F.Cu"))
  (gr_circle (center 30 17) (end 32 17) (stroke (width 0.4) (type solid)) (fill solid) (layer "B.Cu"))
  (gr_poly (pts (xy 20 5) (xy 24 5) (xy 22 9)) (stroke (width 0.2) (type solid)) (fill yes) (layer "F.Cu"))
  (gr_poly (pts (xy 26 5) (xy 30 5) (xy 28 9)) (stroke (width 0.2) (type solid)) (fill none) (layer "B.Cu"))
  (gr_text "LOGO" (at 35 5) (layer "F.Cu") (effects (font (size 1 1) (thickness 0.15))))
  (gr_textbox "BOX" (start 33 8) (end 38 11) (layer "B.Cu") (effects (font (size 1 1) (thickness 0.15))))
  (gr_line (start 1 1) (end 5 1) (stroke (width 0.2) (type solid)) (layer "F.SilkS"))
  (footprint "Test:FP" (layer "F.Cu") (at 10 25 90)
    (fp_line (start 0 0) (end 4 0) (stroke (width 0.25) (type solid)) (layer "F.Cu"))
    (fp_text user "FP_CU" (at 0 2) (layer "F.Cu") (effects (font (size 1 1) (thickness 0.15))))
    (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG"))
  )
)
"#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default())
        .expect("board with copper graphics should parse and validate");

    // Silkscreen gr_line must not appear in copper_graphics.
    assert!(
        loaded.board.copper_graphics.len() >= 10,
        "expected segments and polygons from *.Cu primitives, got {}",
        loaded.board.copper_graphics.len()
    );

    // Check F.Cu filled rect (10..14, 15..19) inflated by stroke/2 = 0.2 -> X in [9.8, 14.2].
    let filled_rect = loaded.board.copper_graphics.iter().find(|cg| {
        cg.layer == LayerId::TOP
            && matches!(&cg.shape, CopperGraphicShape::Polygon(p) if p.bbox().is_some_and(|b|
                (b.min.x.as_mm() - 9.8).abs() < 0.01 && (b.max.x.as_mm() - 14.2).abs() < 0.01
            ))
    });
    assert!(
        filled_rect.is_some(),
        "filled gr_rect must be inflated by stroke.width/2 into a Polygon"
    );

    // Check B.Cu filled circle center (30, 17), r = 2.0 + 0.4/2 = 2.2 -> X in [27.8, 32.2].
    let filled_circle = loaded.board.copper_graphics.iter().find(|cg| {
        cg.layer == LayerId::BOTTOM
            && matches!(&cg.shape, CopperGraphicShape::Polygon(p) if p.bbox().is_some_and(|b|
                (b.min.x.as_mm() - 27.8).abs() < 0.01 && (b.max.x.as_mm() - 32.2).abs() < 0.01
            ))
    });
    assert!(
        filled_circle.is_some(),
        "filled gr_circle must be inflated by stroke.width/2 into a Polygon"
    );

    // Check rotated fp_line: local (0,0)->(4,0) at fp (10,25) rot 90 CCW on screen (+Y down)
    // maps to KiCad (10,25)->(10,21) -> board (+Y up, max_y=30): (10,5)->(10,9), width 0.25mm.
    let fp_seg = loaded.board.copper_graphics.iter().find(|cg| {
        cg.layer == LayerId::TOP
            && matches!(
                cg.shape,
                CopperGraphicShape::Segment { start, end, width }
                    if width == Nm::from_mm(0.25)
                        && start == Point::mm(10.0, 5.0)
                        && end == Point::mm(10.0, 9.0)
            )
    });
    assert!(
        fp_seg.is_some(),
        "rotated fp_line on F.Cu must transform into board coordinates"
    );

    // Non-fatal warning must report the 3 copper text primitives (gr_text, gr_textbox, fp_text).
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("3 copper text primitive(s)")),
        "expected copper text warning for 3 *.Cu text primitives, got: {:?}",
        loaded.warnings
    );
}

#[test]
fn parses_copper_graphic_edge_cases_bezier_concave_hidden_text_and_rotated_fp() {
    use pcb_core::{CopperGraphicShape, Point};

    let pcb = r#"
(kicad_pcb (version 20241229) (generator "test")
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (net 0 "")
  (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
  (gr_curve
    (pts (xy 2 5) (xy 5 2) (xy 8 8) (xy 11 5))
    (stroke (width 0.3) (type solid))
    (layer "F.Cu")
  )
  (gr_poly
    (pts (xy 15 5) (xy 21 5) (xy 21 11) (xy 19 11) (xy 19 7) (xy 17 7) (xy 17 11) (xy 15 11))
    (stroke (width 0.2) (type solid))
    (fill yes)
    (layer "F.Cu")
  )
  (gr_text "HIDDEN" (at 30 5) (layer "F.Cu") (hide yes) (effects (font (size 1 1) (thickness 0.15))))
  (footprint "Test:Rot" (layer "F.Cu") (at 20 20 90)
    (fp_rect (start 0 0) (end 4 2) (stroke (width 0.0) (type solid)) (fill yes) (layers "F&B.Cu"))
    (fp_text user "HID2" (at 0 0) (layer "B.Cu") hide (effects (font (size 1 1) (thickness 0.15))))
  )
)
"#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default())
        .expect("edge-case copper graphics board should parse");

    // 1. gr_curve tessellates into multiple 0.3 mm F.Cu segments starting at (2, 25) and ending at (11, 25).
    let curve_segs: Vec<_> = loaded
        .board
        .copper_graphics
        .iter()
        .filter(|cg| {
            cg.layer == LayerId::TOP
                && matches!(cg.shape, CopperGraphicShape::Segment { width, .. } if width == Nm::from_mm(0.3))
        })
        .collect();
    assert!(
        curve_segs.len() >= 4,
        "expected >= 4 segments from cubic Bezier gr_curve, got {}",
        curve_segs.len()
    );

    // 2. Concave filled gr_poly with 0.2 mm stroke decomposes into 1 interior Polygon + 8 perimeter Segments.
    let concave_segs = loaded
        .board
        .copper_graphics
        .iter()
        .filter(|cg| {
            cg.layer == LayerId::TOP
                && matches!(cg.shape, CopperGraphicShape::Segment { width, .. } if width == Nm::from_mm(0.2))
        })
        .count();
    assert_eq!(
        concave_segs, 8,
        "concave filled poly must emit 8 perimeter stroke segments"
    );

    // 3. Rotated fp_rect on "F&B.Cu" appears as a Polygon on BOTH F.Cu and B.Cu:
    //    local (0,0)-(4,2) rot 90 CCW on screen at (20,20) -> KiCad x in [20,22], y in [16,20]
    //    -> board (+Y up, max_y=30): x in [20,22], y in [10,14].
    for layer in [LayerId::TOP, LayerId::BOTTOM] {
        let found = loaded.board.copper_graphics.iter().any(|cg| {
            cg.layer == layer
                && matches!(&cg.shape, CopperGraphicShape::Polygon(p) if p.bbox().is_some_and(|b|
                    b.min == Point::mm(20.0, 10.0) && b.max == Point::mm(22.0, 14.0)
                ))
        });
        assert!(
            found,
            "rotated fp_rect on F&B.Cu must be present on {layer}"
        );
    }

    // 4. Hidden copper text (`(hide yes)` and bare `hide`) must NOT emit a copper text warning.
    assert!(
        !loaded
            .warnings
            .iter()
            .any(|w| w.contains("copper text primitive")),
        "hidden copper text must not emit warning, got: {:?}",
        loaded.warnings
    );
}

#[test]
fn parse_slotted_oval_drills_npth_slots_and_pad_copper_offsets() {
    use pcb_core::Point;
    let pcb = r#"(kicad_pcb (version 20241229) (generator pcbnew)
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
      )
      (net 0 "")
      (net 1 "SIG")
      (gr_rect (start 0 0) (end 40 20) (layer "Edge.Cuts"))
      (footprint "Test:Slots" (layer "F.Cu") (at 10 10)
        (property "Reference" "J1")
        (pad "1" thru_hole circle (at 0 0 90) (size 2.0 2.0) (drill 0.8 (offset 1.0 0.5)) (layers "*.Cu") (net 1 "SIG"))
        (pad "2" thru_hole oval (at 5 0 45) (size 2.4 3.6) (drill oval 1.1 1.8 (offset -0.2 0.3)) (layers "*.Cu") (net 1 "SIG"))
        (pad "3" np_thru_hole oval (at 15 0 90) (size 1.5 3.0) (drill oval 1.5 3.0) (layers "*.Cu" "*.Mask"))
        (pad "4" np_thru_hole circle (at 20 0 45) (size 2.0 2.0) (drill 2.0) (layers "*.Cu" "*.Mask"))
      )
    )"#;

    let loaded =
        parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).expect("parse slotted pcb");
    assert_eq!(loaded.board.validate(), Ok(()));

    let pad = |name: &str| {
        loaded
            .board
            .pads
            .iter()
            .find(|p| p.name == name)
            .unwrap_or_else(|| panic!("missing pad {name}"))
    };

    // Pad 1: circle pad with (offset 1.0 0.5) in KiCad (+Y down) -> (+1.0, -0.5) in math (+Y up),
    // rotated +90 deg CCW -> (+0.5, +1.0) mm from drill center (10, 10) => (10.5, 11.0).
    let p1 = pad("J1.1");
    assert_eq!(p1.position, Point::mm(10.0, 10.0));
    assert_eq!(p1.copper_offset, Point::mm(1.0, -0.5));
    assert_eq!(p1.rotation_mdeg, 90_000);
    assert_eq!(p1.copper_center(), Point::mm(10.5, 11.0));
    assert_eq!(
        p1.drill,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8)))
    );

    // Pad 2: THT oval slot + offset at 45 deg.
    let p2 = pad("J1.2");
    assert_eq!(
        p2.drill,
        Some(pcb_core::DrillShape::Oval {
            width: Nm::from_mm(1.1),
            height: Nm::from_mm(1.8),
        })
    );
    assert_eq!(p2.copper_offset, Point::mm(-0.2, -0.3));
    assert_eq!(p2.rotation_mdeg, 45_000);
    assert!(!p2.is_npth_oval_slot());

    // Pad 3: NPTH oval slot preserves rotation_mdeg (90 deg) and is flagged as is_npth_oval_slot().
    let p3 = pad("J1.3");
    assert_eq!(
        p3.drill,
        Some(pcb_core::DrillShape::Oval {
            width: Nm::from_mm(1.5),
            height: Nm::from_mm(3.0),
        })
    );
    assert_eq!(p3.rotation_mdeg, 90_000);
    assert!(p3.is_npth_oval_slot());

    // Pad 4: circular NPTH is NOT an oval slot.
    let p4 = pad("J1.4");
    assert_eq!(
        p4.drill,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(2.0)))
    );
    assert!(p4.is_npth());
    assert!(!p4.is_npth_oval_slot());
}

#[test]
fn parses_pad_teardrops_enabled_into_board_teardrop_pads() {
    let pcb = r#"(kicad_pcb
      (version 20260206)
      (layers
        (0 "F.Cu" signal)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
      (footprint "Test:SW1" (at 10 10)
        (property "Reference" "SW1")
        (pad "1" thru_hole rect (at 0 0) (size 1.9 1.9) (drill 1.1) (layers "*.Cu") (net "SIG")
          (teardrops (best_length_ratio 0.5) (max_length 1) (enabled yes))
        )
        (pad "2" thru_hole circle (at 3 0) (size 1.9 1.9) (drill 1.1) (layers "*.Cu") (net "SIG")
          (teardrops (enabled no))
        )
        (pad "3" smd rect (at 6 0) (size 1 1) (layers "F.Cu") (net "SIG"))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default())
        .expect("teardrop pad board should parse");
    let p1 = loaded
        .board
        .pads
        .iter()
        .find(|p| p.name == "SW1.1")
        .expect("SW1.1");
    let p2 = loaded
        .board
        .pads
        .iter()
        .find(|p| p.name == "SW1.2")
        .expect("SW1.2");
    let p3 = loaded
        .board
        .pads
        .iter()
        .find(|p| p.name == "SW1.3")
        .expect("SW1.3");

    assert!(loaded.board.pad_has_teardrops(p1.id));
    assert!(!loaded.board.pad_has_teardrops(p2.id));
    assert!(!loaded.board.pad_has_teardrops(p3.id));
    assert_eq!(loaded.board.teardrop_pads, vec![p1.id]);
}

#[test]
fn match_dp_suffix_edge_cases() {
    let pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
      (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
      (gr_rect (start 0 0) (end 40 20) (layer "Edge.Cuts"))
      (footprint "Test:FP" (at 10 10) (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "USB_P"))
        (pad "2" smd circle (at 1 0) (size 1 1) (layers "F.Cu") (net "USB_N"))
        (pad "3" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net "SIG+"))
        (pad "4" smd circle (at 3 0) (size 1 1) (layers "F.Cu") (net "SIG-"))
        (pad "5" smd circle (at 4 0) (size 1 1) (layers "F.Cu") (net "/USB_D+"))
        (pad "6" smd circle (at 5 0) (size 1 1) (layers "F.Cu") (net "/USB_D-"))
        (pad "7" smd circle (at 6 0) (size 1 1) (layers "F.Cu") (net "/S1/CLK_P"))
        (pad "8" smd circle (at 7 0) (size 1 1) (layers "F.Cu") (net "/S2/CLK_N"))
        (pad "9" smd circle (at 8 0) (size 1 1) (layers "F.Cu") (net "lower_p"))
        (pad "10" smd circle (at 9 0) (size 1 1) (layers "F.Cu") (net "lower_n"))
        (pad "11" smd circle (at 10 0) (size 1 1) (layers "F.Cu") (net "LVDS_P0"))
        (pad "12" smd circle (at 11 0) (size 1 1) (layers "F.Cu") (net "LVDS_N0"))
        (pad "13" smd circle (at 12 0) (size 1 1) (layers "F.Cu") (net "DP"))
        (pad "14" smd circle (at 13 0) (size 1 1) (layers "F.Cu") (net "DN"))
        (pad "15" smd circle (at 14 0) (size 1 1) (layers "F.Cu") (net "P"))
        (pad "16" smd circle (at 15 0) (size 1 1) (layers "F.Cu") (net "N"))
        (pad "17" smd circle (at 16 0) (size 1 1) (layers "F.Cu") (net "MIX+"))
        (pad "18" smd circle (at 17 0) (size 1 1) (layers "F.Cu") (net "MIX_N"))
        (pad "19" smd circle (at 18 0) (size 1 1) (layers "F.Cu") (net "SOLO_P"))
      )
    )"#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default())
        .expect("MatchDpSuffix edge-case board must parse");
    assert_eq!(loaded.board.validate(), Ok(()));

    let pairs: Vec<(&str, &str, &str)> = loaded
        .board
        .diff_pairs
        .iter()
        .map(|dp| {
            (
                dp.name.as_str(),
                loaded.board.net(dp.pos).unwrap().name.as_str(),
                loaded.board.net(dp.neg).unwrap().name.as_str(),
            )
        })
        .collect();
    assert_eq!(
        pairs,
        vec![
            ("USB_", "USB_P", "USB_N"),
            ("SIG", "SIG+", "SIG-"),
            ("/USB_D", "/USB_D+", "/USB_D-"),
            ("LVDS_", "LVDS_P0", "LVDS_N0"),
            ("D", "DP", "DN"),
            ("", "P", "N"),
        ]
    );
}

#[test]
fn all_eleven_kicad_fixtures_have_zero_false_positive_diff_pairs() {
    // Empirically verify 0 false-positive auto-discovered DiffPairs across all 11 real KiCad fixtures.
    let fixtures_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("fixtures")
        .join("kicad");
    let mut pcb_files: Vec<std::path::PathBuf> = std::fs::read_dir(&fixtures_dir)
        .expect("read fixtures/kicad")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|ext| ext == "kicad_pcb"))
        .collect();
    pcb_files.sort();
    assert_eq!(
        pcb_files.len(),
        11,
        "expected 11 real KiCad fixtures in fixtures/kicad/"
    );
    for path in &pcb_files {
        let fx = load_kicad_pcb_file(path, &KicadLoadOptions::default())
            .unwrap_or_else(|e| panic!("failed to load {}: {e}", path.display()));
        assert!(
            fx.board.diff_pairs.is_empty(),
            "expected 0 auto-discovered DiffPairs on {}, got {:?}",
            path.display(),
            fx.board
                .diff_pairs
                .iter()
                .map(|dp| &dp.name)
                .collect::<Vec<_>>()
        );
    }
}

#[test]
fn parses_pro_dru_override_precedence_last_rule_wins_stackup_and_die_length() {
    use pcb_core::{LayerId, LayerSet, MeanderCornerStyle, Nm, RuleSeverity, SkewScope};
    use pcb_io::{
        DiffPairOverride, LengthRuleOverride, SkewRuleOverride, parse_kicad_pcb_str_with_dru,
    };

    let pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
      (general (thickness 1.6))
      (layers
        (0 "F.Cu" signal)
        (4 "In1.Cu" power)
        (6 "In2.Cu" power)
        (2 "B.Cu" signal)
        (25 "Edge.Cuts" user)
      )
      (setup
        (stackup
          (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
          (layer "F.Cu" (type "copper") (thickness 0.035))
          (layer "dielectric 1" (type "prepreg") (thickness 0.20))
          (layer "In1.Cu" (type "copper") (thickness 0.035))
          (layer "dielectric 2" (type "core") (thickness 1.00))
          (layer "In2.Cu" (type "copper") (thickness 0.035))
          (layer "dielectric 3" (type "prepreg") (thickness 0.20))
          (layer "B.Cu" (type "copper") (thickness 0.035))
          (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
        )
      )
      (gr_rect (start 0 0) (end 40 20) (layer "Edge.Cuts"))
      (footprint "Test:FP" (at 10 10) (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "/USB_D+") (die_length 1.25))
        (pad "2" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net "/USB_D-") (die_length 0.75))
        (pad "3" smd circle (at 4 0) (size 1 1) (layers "F.Cu") (net "DQ0"))
        (pad "4" smd circle (at 6 0) (size 1 1) (layers "F.Cu") (net "DQ1"))
        (pad "5" smd circle (at 8 0) (size 1 1) (layers "F.Cu") (net "CUSTOM_A"))
        (pad "6" smd circle (at 10 0) (size 1 1) (layers "F.Cu") (net "CUSTOM_B"))
      )
    )"#;

    let pro = r#"{
      "board": {
        "design_settings": {
          "rules": {
            "min_clearance": 0.10,
            "use_height_for_length_calcs": false
          },
          "rule_severities": {
            "diff_pair_gap_out_of_range": "warning",
            "length_out_of_range": "error",
            "skew_out_of_range": "warning"
          },
          "tuning_pattern_settings": {
            "single_track_defaults": {
              "min_amplitude": 0.25,
              "max_amplitude": 1.2,
              "spacing": 0.7,
              "corner_style": 0,
              "corner_radius_percentage": 60,
              "single_sided": true
            }
          }
        }
      },
      "net_settings": {
        "classes": [
          { "name": "Default", "track_width": 0.2, "clearance": 0.20, "diff_pair_width": 0.18, "diff_pair_gap": 0.15, "diff_pair_via_gap": 0.25 },
          { "name": "DDR", "priority": 1, "track_width": 0.15, "clearance": 0.15 }
        ],
        "netclass_assignments": {
          "DQ0": "DDR",
          "DQ1": "DDR"
        }
      }
    }"#;

    let dru = r#"
      (version 1)
      (rule "USB_Gap_Early"
        (layer "F.Cu")
        (condition "A.inDiffPair('/USB_D')")
        (constraint diff_pair_gap (min 0.12mm) (opt 0.18mm) (max 0.22mm))
        (constraint diff_pair_uncoupled (max 100mil))
      )
      (rule "USB_Gap_Later_Wins"
        (layer "F.Cu")
        (condition "A.inDiffPair('/USB*') && AB.isCoupledDiffPair()")
        (constraint diff_pair_gap (min 150um) (max 0.25mm))
      )
      (rule "USB_Intra_Skew"
        (severity error)
        (condition "A.inDiffPair('/USB_D')")
        (constraint skew (max 0.1mm) (within_diff_pairs))
        (constraint length (min 1in) (max 30mm))
      )
      (rule "DDR_Group_Skew"
        (condition "A.hasNetclass('DDR') || A.NetName == 'DQ1'")
        (constraint skew (max 0.5mm))
      )
    "#;

    let loaded =
        parse_kicad_pcb_str_with_dru(pcb, Some(pro), Some(dru), &KicadLoadOptions::default())
            .expect("pro + dru board must parse");
    assert_eq!(loaded.board.validate(), Ok(()));
    assert!(
        loaded.warnings.is_empty(),
        "fully-supported .kicad_dru must emit 0 warnings (no legacy blanket warning): {:?}",
        loaded.warnings
    );

    // Stackup & die_length
    assert_eq!(loaded.board.board_thickness, Some(Nm::from_mm(1.6)));
    assert_eq!(
        loaded.board.stackup_dielectrics,
        vec![Nm::from_um(200), Nm::from_um(1000), Nm::from_um(200)]
    );
    assert_eq!(loaded.board.layers[0].thickness, Some(Nm::from_um(35)));
    assert_eq!(loaded.board.pads[0].die_length, Nm::from_mm(1.25));
    assert_eq!(loaded.board.pads[1].die_length, Nm::from_mm(0.75));

    // .kicad_pro tuning settings & use_height_for_length_calcs
    assert!(!loaded.board.rules.use_height_for_length_calcs);
    assert_eq!(
        loaded
            .board
            .rules
            .tuning_settings
            .single_track
            .min_amplitude,
        Nm::from_um(250)
    );
    assert_eq!(
        loaded
            .board
            .rules
            .tuning_settings
            .single_track
            .max_amplitude,
        Nm::from_um(1200)
    );
    assert_eq!(
        loaded.board.rules.tuning_settings.single_track.spacing,
        Nm::from_um(700)
    );
    assert_eq!(
        loaded.board.rules.tuning_settings.single_track.corner_style,
        MeanderCornerStyle::Chamfer
    );
    assert_eq!(
        loaded
            .board
            .rules
            .tuning_settings
            .single_track
            .corner_radius_pct,
        60
    );
    assert!(loaded.board.rules.tuning_settings.single_track.single_sided);

    // Whole-constraint last-rule-wins: USB_Gap_Later_Wins replaced USB_Gap_Early as a whole
    // (dropping early opt=0.18mm, so coupled_gap retains .kicad_pro fallback 0.15mm), while
    // diff_pair_uncoupled (100 mil = 2.54 mm) survived from USB_Gap_Early.
    assert_eq!(loaded.board.diff_pairs.len(), 1);
    let dp = &loaded.board.diff_pairs[0];
    assert_eq!(dp.name, "/USB_D");
    assert_eq!(dp.trace_width, Nm::from_um(180));
    assert_eq!(dp.coupled_gap, Nm::from_um(150));
    assert_eq!(dp.intra_pair_clearance, Some(Nm::from_um(150)));
    assert_eq!(dp.gap_rules.len(), 1);
    assert_eq!(dp.gap_rules[0].name, "USB_Gap_Later_Wins");
    assert_eq!(dp.gap_rules[0].layers, LayerSet::Single(LayerId(0)));
    assert_eq!(dp.gap_rules[0].min, Some(Nm::from_um(150)));
    assert_eq!(dp.gap_rules[0].opt, None);
    assert_eq!(dp.gap_rules[0].max, Some(Nm::from_um(250)));
    assert_eq!(dp.gap_rules[0].severity, RuleSeverity::Warning); // inherited from .kicad_pro rule_severities
    assert_eq!(dp.uncoupled_rules.len(), 1);
    assert_eq!(dp.uncoupled_rules[0].max, Nm::from_mm(2.54));

    // Length rule (1 in = 25.4 mm, max 30 mm) and Skew rules (intra-pair + DDR group).
    assert_eq!(loaded.board.length_rules.len(), 1);
    assert_eq!(loaded.board.length_rules[0].min, Some(Nm::from_mm(25.4)));
    assert_eq!(loaded.board.length_rules[0].max, Some(Nm::from_mm(30.0)));
    assert_eq!(loaded.board.skew_rules.len(), 2);
    assert!(loaded.board.skew_rules.iter().any(|r| {
        matches!(r.scope, SkewScope::IntraPair(id) if id == dp.id)
            && r.max == Some(Nm::from_um(100))
            && r.severity == RuleSeverity::Error
    }));
    assert!(loaded.board.skew_rules.iter().any(|r| {
        matches!(&r.scope, SkewScope::Group(nets) if nets.len() == 2)
            && r.max == Some(Nm::from_um(500))
            && r.severity == RuleSeverity::Warning
    }));

    // DesignRulesOverride beats both .kicad_pro and .kicad_dru.
    let opts = KicadLoadOptions {
        rules_override: DesignRulesOverride {
            use_height_for_length_calcs: Some(true),
            ignore_diff_pairs: vec!["/USB_D".into()],
            diff_pairs: vec![DiffPairOverride {
                name: "CUSTOM".into(),
                pos: "CUSTOM_A".into(),
                neg: "CUSTOM_B".into(),
                trace_width: Some(Nm::from_um(220)),
                coupled_gap: Some(Nm::from_um(160)),
                via_gap: Some(Nm::from_um(250)),
                gap_min: Some(Nm::from_um(140)),
                gap_max: Some(Nm::from_um(180)),
                max_uncoupled: Some(Nm::from_mm(1.5)),
                severity: Some(RuleSeverity::Error),
            }],
            length_rules: vec![LengthRuleOverride {
                name: "OV_LEN".into(),
                nets: vec!["DQ0".into()],
                layers: Some(vec!["F.Cu".into()]),
                min: Some(Nm::from_mm(5.0)),
                opt: None,
                max: Some(Nm::from_mm(10.0)),
                severity: Some(RuleSeverity::Warning),
            }],
            skew_rules: vec![SkewRuleOverride {
                name: "OV_SKEW".into(),
                diff_pair: Some("CUSTOM".into()),
                nets: Vec::new(),
                layers: None,
                min: None,
                opt: None,
                max: Some(Nm::from_um(50)),
                severity: Some(RuleSeverity::Error),
            }],
            ..DesignRulesOverride::default()
        },
        ..KicadLoadOptions::default()
    };
    let ov_loaded =
        parse_kicad_pcb_str_with_dru(pcb, Some(pro), Some(dru), &opts).expect("override parse");
    assert_eq!(ov_loaded.board.validate(), Ok(()));
    assert_eq!(ov_loaded.metadata.rule_source, RuleSource::Override);
    assert!(ov_loaded.board.rules.use_height_for_length_calcs);
    assert_eq!(ov_loaded.board.diff_pairs.len(), 1);
    assert_eq!(ov_loaded.board.diff_pairs[0].name, "CUSTOM");
    assert_eq!(
        ov_loaded.board.diff_pairs[0].gap_rules[0].min,
        Some(Nm::from_um(140))
    );
    assert_eq!(
        ov_loaded.board.diff_pairs[0].uncoupled_rules[0].max,
        Nm::from_mm(1.5)
    );
    assert!(
        ov_loaded
            .board
            .length_rules
            .iter()
            .any(|r| r.name == "OV_LEN")
    );
    assert!(
        ov_loaded
            .board
            .skew_rules
            .iter()
            .any(|r| r.name == "OV_SKEW")
    );
}

#[test]
fn unsupported_dru_clauses_emit_non_fatal_parse_warnings() {
    use pcb_io::parse_kicad_pcb_str_with_dru;

    let pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
      (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
      (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
      (footprint "Test:FP" (at 5 5) (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "USB_P"))
        (pad "2" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net "USB_N"))
      )
    )"#;

    // 1. Unsupported clauses inside (version 1) emit per-rule warnings without failing load.
    let dru = r#"
      (version 1)
      (rule "FromToRule"
        (condition "A.fromTo('U1-1', 'U2-1')")
        (constraint length (min 10mm))
      )
      (rule "TimeDomainPs"
        (condition "A.inDiffPair('USB')")
        (constraint length (min 100ps) (max 200ns))
      )
      (rule "UnknownPred"
        (condition "A.MagicFutureFn('x')")
        (constraint skew (max 0.1mm) (within_diff_pairs))
      )
      (rule "NonDpConstraint"
        (condition "A.inDiffPair('USB')")
        (constraint clearance (min 0.2mm))
      )
    "#;
    let loaded = parse_kicad_pcb_str_with_dru(pcb, None, Some(dru), &KicadLoadOptions::default())
        .expect("unsupported dru clauses must be non-fatal");
    assert!(loaded.warnings.iter().any(|w| w.contains("A.fromTo")));
    assert!(
        loaded
            .warnings
            .iter()
            .any(|w| w.contains("ps") || w.contains("ns"))
    );
    assert!(loaded.warnings.iter().any(|w| w.contains("MagicFutureFn")));
    assert!(loaded.warnings.iter().any(|w| w.contains("clearance")));

    // 2. Unsupported .kicad_dru version emits a non-fatal warning.
    let bad_ver = "(version 2)\n(rule \"R\" (constraint length (min 1mm)))";
    let loaded_v2 =
        parse_kicad_pcb_str_with_dru(pcb, None, Some(bad_ver), &KicadLoadOptions::default())
            .expect("unsupported dru version must be non-fatal");
    assert!(loaded_v2.warnings.iter().any(|w| w.contains("version '2'")));
}

#[test]
fn export_skips_zero_length_tracks_and_strips_tuning_pattern_generators() {
    use pcb_core::{LayerId, Nm, Point, RoutingSolution, Track};
    use pcb_io::{KicadExportOptions, export_kicad_pcb_str};

    let pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
      (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
      (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
      (footprint "Test:FP" (at 5 5) (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "SIG"))
      )
      (generator "tuning_pattern"
        (uuid "11111111-1111-1111-1111-111111111111")
        (members "22222222-2222-2222-2222-222222222222")
      )
      (generator
        (type "tuning_pattern")
        (uuid "33333333-3333-3333-3333-333333333333")
      )
    )"#;

    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();
    let net = loaded.board.nets[0].id;
    let sol = RoutingSolution {
        tracks: vec![
            // Degenerate zero-length track: must be skipped.
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 5.0),
                end: Point::mm(5.0, 5.0),
                width: Nm::from_mm(0.2),
            },
            // Normal track: must be emitted.
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 5.0),
                end: Point::mm(10.0, 5.0),
                width: Nm::from_mm(0.2),
            },
        ],
        vias: Vec::new(),
        zones: Vec::new(),
    };

    let exported = export_kicad_pcb_str(
        pcb,
        &loaded.board,
        &sol,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export must succeed");

    // Root `(generator "pcbnew")` preserved; both tuning_pattern generator blocks stripped.
    assert!(exported.contains(r#"(generator "pcbnew")"#));
    assert!(
        !exported.contains("tuning_pattern"),
        "tuning_pattern generator blocks must be stripped:\n{exported}"
    );
    // Only the non-degenerate segment is emitted.
    assert_eq!(exported.matches("(segment ").count(), 1);

    // Empty `(generator)` and `(generator (type))` are preserved (not mistaken for tuning_pattern).
    let edge_gen_pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
      (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
      (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts"))
      (generator)
      (generator (type))
    )"#;
    let loaded_eg = parse_kicad_pcb_str(edge_gen_pcb, None, &KicadLoadOptions::default()).unwrap();
    let exp_eg = export_kicad_pcb_str(
        edge_gen_pcb,
        &loaded_eg.board,
        &RoutingSolution::default(),
        &loaded_eg.metadata,
        &KicadExportOptions::default(),
    )
    .unwrap();
    assert!(exp_eg.contains("(generator)"));
    assert!(exp_eg.contains("(generator (type))"));
}

#[test]
fn stackup_die_length_and_unreadable_dru_edge_cases() {
    // 1. (general (thickness 0)), copper (thickness 0), distinct B.Cu thickness 0.070,
    //    mask/silk/paste layers placed after F.Cu ignored, and pad die_length 0 / negative -> 0.
    let pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
      (general (thickness 0))
      (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
      (setup
        (stackup
          (layer "F.Cu" (type "copper") (thickness 0))
          (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
          (layer "B.SilkS" (type "Bottom Silk Screen") (thickness 0.02))
          (layer "B.Paste" (type "Bottom Solder Paste") (thickness 0.03))
          (layer "dielectric 1" (type "core") (thickness 1.50))
          (layer "B.Cu" (type "copper") (thickness 0.070))
        )
      )
      (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
      (footprint "Test:FP" (at 5 5) (property "Reference" "U1")
        (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "SIG") (die_length 0))
        (pad "2" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net "SIG") (die_length -1.5))
      )
    )"#;
    let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded.board.board_thickness, None);
    assert_eq!(loaded.board.layers[0].thickness, None);
    assert_eq!(loaded.board.layers[1].thickness, Some(Nm::from_um(70)));
    assert_eq!(loaded.board.stackup_dielectrics, vec![Nm::from_mm(1.50)]);
    assert_eq!(loaded.board.pads[0].die_length, Nm::ZERO);
    assert_eq!(loaded.board.pads[1].die_length, Nm::ZERO);

    // 2. Single-layer board stackup -> stackup_dielectrics stays empty.
    let pcb_1l = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
      (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
      (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035))))
      (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts"))
    )"#;
    let loaded_1l = parse_kicad_pcb_str(pcb_1l, None, &KicadLoadOptions::default()).unwrap();
    assert!(loaded_1l.board.stackup_dielectrics.is_empty());

    // 3. Unreadable sibling .kicad_dru (directory instead of file) emits a non-fatal read warning.
    let dir = std::env::temp_dir().join(format!("pcb_io_unreadable_dru_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let pcb_path = dir.join("board.kicad_pcb");
    let dru_dir = dir.join("board.kicad_dru");
    std::fs::write(&pcb_path, pcb_1l).unwrap();
    std::fs::create_dir(&dru_dir).unwrap();
    let loaded_dir = load_kicad_pcb_file(&pcb_path, &KicadLoadOptions::default()).unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        loaded_dir
            .warnings
            .iter()
            .any(|w| w.contains("failed to read sibling") && w.contains(".kicad_dru")),
        "expected non-fatal read warning for directory .kicad_dru, got: {:?}",
        loaded_dir.warnings
    );
}
