use std::collections::{BTreeMap, HashSet};
use std::fs;
use std::path::PathBuf;

use pcb_core::{LayerId, NetId, Nm, Point, RoutingSolution, Track, Via};
use pcb_io::{
    KicadCoordTransform, KicadError, KicadExportOptions, KicadLoadOptions, KicadNetEncoding,
    KicadUuidStyle, export_kicad_pcb_file, export_kicad_pcb_str, load_kicad_pcb_file,
    parse_kicad_pcb_str, parse_sexpr,
};

#[test]
fn metadata_captures_post_expansion_transform_layers_nets_and_uuid_style() {
    // KiCad 7 board (version < 20240108 -> Tstamp, IntegerIds) with a pad outside Edge.Cuts
    // (x = 95 < Edge.Cuts min_x = 100, y = 125 > Edge.Cuts max_y = 120) and 4 copper layers.
    let kicad7_pcb = r#"(kicad_pcb
  (version 20221018)
  (generator pcbnew)
  (layers
    (0 "F.Cu" signal)
    (4 "In1.Cu" power)
    (6 "In2.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 1 "SDA")
  (net 5 "GND")
  (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
  (footprint "Test:J1"
    (at 95 125)
    (fp_text reference "J1" (at 0 0))
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SDA"))
    (pad "2" thru_hole circle (at 10 -10) (size 1.6 1.6) (drill 0.8) (layers "*.Cu") (net 5 "GND"))
  )
)"#;

    let loaded = parse_kicad_pcb_str(kicad7_pcb, None, &KicadLoadOptions::default())
        .expect("KiCad 7 board should parse");
    let meta = &loaded.metadata;

    // Pre-expansion Edge.Cuts origin is preserved separately.
    assert_eq!(meta.original_origin_mm, (100.0, 100.0));
    // Post-expansion transform reflects the out-of-outline pad at (95, 125).
    assert_eq!(
        meta.coord_transform,
        KicadCoordTransform {
            min_x_mm: 95.0,
            max_y_mm: 125.0,
        }
    );

    // 0 nm round-trip on 1 nm KiCad coordinates.
    let pt_mm = (112.345_678, 107.654_321);
    let board_pt = meta.coord_transform.from_kicad_mm(pt_mm);
    let back_mm = meta.coord_transform.to_kicad_mm(board_pt);
    let round_tripped = meta.coord_transform.from_kicad_mm(back_mm);
    assert_eq!(round_tripped, board_pt);
    assert_eq!(
        board_pt,
        Point::new(
            Nm::from_mm(112.345_678 - 95.0),
            Nm::from_mm(125.0 - 107.654_321)
        )
    );

    // LayerId -> KiCad layer name map in canonical stackup order.
    let expected_layers = BTreeMap::from([
        (LayerId(0), "F.Cu".to_string()),
        (LayerId(1), "In1.Cu".to_string()),
        (LayerId(2), "In2.Cu".to_string()),
        (LayerId(3), "B.Cu".to_string()),
    ]);
    assert_eq!(meta.layer_names, expected_layers);

    // KiCad 6-9 integer net IDs and KiCad 6-7 tstamp style.
    assert_eq!(
        meta.net_encoding,
        KicadNetEncoding::IntegerIds(BTreeMap::from([
            ("GND".to_string(), 5),
            ("SDA".to_string(), 1),
        ]))
    );
    assert_eq!(meta.uuid_style, KicadUuidStyle::Tstamp);

    // KiCad 10 board (version >= 20240108 -> Uuid, name-based nets -> ByName).
    let kicad10_pcb = r#"(kicad_pcb
  (version 20260206)
  (generator "pcbnew")
  (layers
    (0 "F.Cu" signal)
    (2 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (gr_rect (start 10 20) (end 30 40) (layer "Edge.Cuts"))
  (footprint "Test:R1"
    (at 15 25)
    (property "Reference" "R1")
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net "+3V3"))
    (pad "2" smd rect (at 5 0) (size 1 1) (layers "F.Cu") (net "GND"))
  )
)"#;

    let loaded10 = parse_kicad_pcb_str(kicad10_pcb, None, &KicadLoadOptions::default())
        .expect("KiCad 10 board should parse");
    assert_eq!(loaded10.metadata.net_encoding, KicadNetEncoding::ByName);
    assert_eq!(loaded10.metadata.uuid_style, KicadUuidStyle::Uuid);
    assert_eq!(
        loaded10.metadata.coord_transform,
        KicadCoordTransform {
            min_x_mm: 10.0,
            max_y_mm: 40.0,
        }
    );
    assert_eq!(
        loaded10.metadata.layer_names,
        BTreeMap::from([
            (LayerId(0), "F.Cu".to_string()),
            (LayerId(1), "B.Cu".to_string()),
        ])
    );
}

#[test]
fn surgical_export_preserves_non_routing_blocks_and_strips_fills_and_teardrops() {
    let footprint_block = r#"	(footprint "Sample:U1"
		(layer "F.Cu")
		(uuid "11111111-2222-4333-8444-555555555555")
		(at 110 110)
		(path "/root/u1")
		(property "Reference" "U1")
		(pad "1" smd rect (at -2 0) (size 1 1) (layers "F.Cu") (net "SIG") (uuid "aaaaaaaa-bbbb-4ccc-8ddd-eeeeeeeeeeee"))
		(pad "2" thru_hole circle (at 2 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu") (net "GND") (uuid "ffffffff-0000-4111-8222-333333333333"))
	)"#;
    let keepout_block = r#"	(zone
		(layer "F.Cu")
		(name "KO_RF")
		(uuid "12345678-1234-4123-8123-123456789abc")
		(keepout (tracks not_allowed) (vias not_allowed) (copperpour not_allowed))
		(polygon (pts (xy 102 102) (xy 105 102) (xy 105 105) (xy 102 105)))
	)"#;
    let setup_block = r#"	(setup
		(pad_to_mask_clearance 0.05)
		(pcbplotparams
			(layerselection 0x00010fc_ffffffff)
		)
	)"#;
    let embedded_fonts_block = "\t(embedded_fonts no)";

    let source_pcb = format!(
        r#"(kicad_pcb
	(version 20260206)
	(generator "pcbnew")
	(generator_version "10.0")
	(layers
		(0 "F.Cu" signal)
		(2 "B.Cu" signal)
		(44 "Edge.Cuts" user)
	)
{setup_block}
	(gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
{footprint_block}
{keepout_block}
	(segment (start 108 110) (end 109 110) (width 0.2) (layer "F.Cu") (net "SIG") (uuid "00000000-0000-4000-8000-000000000001"))
	(arc (start 109 110) (mid 109.5 110.5) (end 110 111) (width 0.2) (layer "F.Cu") (net "SIG") (uuid "00000000-0000-4000-8000-000000000002"))
	(via (at 110 111) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net "SIG") (uuid "00000000-0000-4000-8000-000000000003"))
	(zone
		(net "GND")
		(layer "B.Cu")
		(uuid "99999999-8888-4777-8666-555555555555")
		(connect_pads (clearance 0.2))
		(min_thickness 0.2)
		(fill yes
			(thermal_gap 0.18)
			(thermal_bridge_width 0.2)
		)
		(polygon
			(pts (xy 101 101) (xy 119 101) (xy 119 119) (xy 101 119))
		)
		(filled_polygon
			(layer "B.Cu")
			(pts (xy 101.2 101.2) (xy 118.8 101.2) (xy 118.8 118.8) (xy 101.2 118.8))
		)
	)
	(zone
		(net "SIG")
		(layer "F.Cu")
		(attr (teardrop (type padvia)))
		(polygon (pts (xy 108 110) (xy 108.5 109.8) (xy 108.5 110.2)))
		(filled_polygon (layer "F.Cu") (pts (xy 108 110) (xy 108.5 109.8) (xy 108.5 110.2)))
	)
{embedded_fonts_block}
)
"#
    );

    let loaded = parse_kicad_pcb_str(&source_pcb, None, &KicadLoadOptions::default())
        .expect("source board should parse");
    let sig_net = loaded
        .board
        .nets
        .iter()
        .find(|n| n.name == "SIG")
        .expect("SIG net")
        .id;

    let new_track = Track {
        net: sig_net,
        layer: LayerId(0),
        start: loaded
            .metadata
            .coord_transform
            .from_kicad_mm((108.0, 110.0)),
        end: loaded
            .metadata
            .coord_transform
            .from_kicad_mm((115.123_456, 112.654_321)),
        width: Nm::from_mm(0.25),
    };
    let new_via = Via::standard(
        sig_net,
        loaded
            .metadata
            .coord_transform
            .from_kicad_mm((115.123_456, 112.654_321)),
        Nm::from_mm(0.6),
        Nm::from_mm(0.3),
        LayerId(0),
        LayerId(1),
    );
    let solution = RoutingSolution {
        tracks: vec![new_track.clone()],
        vias: vec![new_via.clone()],
        zones: Vec::new(),
    };

    let exported = export_kicad_pcb_str(
        &source_pcb,
        &loaded.board,
        &solution,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("surgical export should succeed");

    // Non-routing blocks preserved byte-for-byte.
    assert!(exported.contains("(version 20260206)"));
    assert!(exported.contains("(generator \"pcbnew\")"));
    assert!(exported.contains(setup_block));
    assert!(exported.contains(footprint_block));
    assert!(exported.contains(keepout_block));
    assert!(exported.contains(embedded_fonts_block));

    // Old routing primitives and stale teardrop zone removed.
    assert!(!exported.contains("00000000-0000-4000-8000-000000000001"));
    assert!(!exported.contains("(arc "));
    assert!(!exported.contains("00000000-0000-4000-8000-000000000003"));
    assert!(!exported.contains("(teardrop"));

    // StripForRefill: Zone Outline + thermal settings preserved, filled_polygon & `yes` stripped.
    assert!(!exported.contains("(filled_polygon"));
    assert!(!exported.contains("(fill yes"));
    assert!(exported.contains("(fill\n\t\t\t(thermal_gap 0.18)"));
    assert!(exported.contains("(pts (xy 101 101) (xy 119 101) (xy 119 119) (xy 101 119))"));

    // Re-importing exported board recovers exact 0 nm track and via and 0 filled polygons.
    let reimported = parse_kicad_pcb_str(&exported, None, &KicadLoadOptions::default())
        .expect("exported board must re-parse cleanly");
    assert_eq!(reimported.reference.tracks, vec![new_track]);
    assert_eq!(reimported.reference.vias, vec![new_via]);
    assert_eq!(reimported.metadata.filled_polygons_count, 0);
    assert_eq!(reimported.board.zones.len(), 1);
    assert_eq!(reimported.board.keepouts.len(), 1);

    // Opting out of StripForRefill and teardrop stripping keeps both verbatim.
    let kept = export_kicad_pcb_str(
        &source_pcb,
        &loaded.board,
        &solution,
        &loaded.metadata,
        &KicadExportOptions {
            strip_zone_fills: false,
            strip_teardrops: false,
            emit_zone_fills: false,
        },
    )
    .expect("export without stripping should succeed");
    assert!(kept.contains("(fill yes"));
    assert!(kept.contains("(filled_polygon"));
    assert!(kept.contains("(teardrop (type padvia))"));
}

fn is_valid_rfc4122_uuid(s: &str) -> bool {
    let bytes = s.as_bytes();
    if bytes.len() != 36 {
        return false;
    }
    for (i, &b) in bytes.iter().enumerate() {
        match i {
            8 | 13 | 18 | 23 => {
                if b != b'-' {
                    return false;
                }
            }
            14 => {
                if !matches!(b, b'1'..=b'5') {
                    return false;
                }
            }
            19 => {
                if !matches!(b, b'8' | b'9' | b'a' | b'b') {
                    return false;
                }
            }
            _ => {
                if !matches!(b, b'0'..=b'9' | b'a'..=b'f') {
                    return false;
                }
            }
        }
    }
    true
}

#[test]
fn deterministic_uuids_tstamp_vs_uuid_blind_vias_and_net_encoding() {
    // KiCad 7 4-layer board: version < 20240108 => (tstamp <uuid>) and integer (net <id>).
    let kicad7_4layer = r#"(kicad_pcb
  (version 20221018)
  (generator pcbnew)
  (layers
    (0 "F.Cu" signal)
    (4 "In1.Cu" power)
    (6 "In2.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 7 "CLK")
  (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
  (footprint "Test:U1"
    (at 5 5)
    (fp_text reference "U1" (at 0 0))
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 7 "CLK"))
  )
)"#;

    let loaded = parse_kicad_pcb_str(kicad7_4layer, None, &KicadLoadOptions::default())
        .expect("KiCad 7 4-layer board should parse");
    let clk_net = loaded.board.nets[0].id;

    let dup_track = Track {
        net: clk_net,
        layer: LayerId(0),
        start: Point::mm(5.0, 15.0),
        end: Point::mm(10.0, 15.0),
        width: Nm::from_mm(0.2),
    };
    let through_via = Via::standard(
        clk_net,
        Point::mm(10.0, 15.0),
        Nm::from_mm(0.6),
        Nm::from_mm(0.3),
        LayerId(0),
        LayerId(3),
    );
    // Blind/buried via with intentionally reversed start_layer > end_layer to verify normalization.
    let blind_via = Via::standard(
        clk_net,
        Point::mm(12.0, 15.0),
        Nm::from_mm(0.45),
        Nm::from_mm(0.2),
        LayerId(2),
        LayerId(1),
    );

    let solution = RoutingSolution {
        tracks: vec![dup_track.clone(), dup_track],
        vias: vec![through_via, blind_via],
        zones: Vec::new(),
    };

    let exported1 = export_kicad_pcb_str(
        kicad7_4layer,
        &loaded.board,
        &solution,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("KiCad 7 export should succeed");
    let exported2 = export_kicad_pcb_str(
        kicad7_4layer,
        &loaded.board,
        &solution,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("repeated export should succeed");

    // Fully deterministic output.
    assert_eq!(exported1, exported2);

    // KiCad 7 emits unquoted (tstamp <uuid>) and integer (net 7), never (uuid "...").
    assert!(exported1.contains("(net 7)"));
    assert!(exported1.contains("(tstamp "));
    assert!(!exported1.contains("(uuid "));

    // Through-via emits `(via (at ...))` while blind/buried via emits `(via blind (at ...))`
    // with normalized layer span order `"In1.Cu" "In2.Cu"`.
    assert!(
        exported1
            .contains("(via (at 10 5) (size 0.6) (drill 0.3) (layers \"F.Cu\" \"B.Cu\") (net 7)")
    );
    assert!(exported1.contains(
        "(via blind (at 12 5) (size 0.45) (drill 0.2) (layers \"In1.Cu\" \"In2.Cu\") (net 7)"
    ));

    // Every emitted tstamp is a valid RFC 4122 UUID and duplicate tracks get distinct UUIDs.
    let tree = parse_sexpr(&exported1).expect("exported S-expr must parse");
    let mut seen_uuids = HashSet::new();
    for seg in tree.children_with_tag("segment") {
        let tstamp = pcb_io::sexpr::find_child_in(seg, "tstamp")
            .and_then(|t| t.get(1)?.as_atom())
            .expect("segment must have tstamp");
        assert!(
            is_valid_rfc4122_uuid(tstamp),
            "invalid RFC 4122 UUID: {tstamp}"
        );
        assert!(
            seen_uuids.insert(tstamp.to_string()),
            "duplicate UUID: {tstamp}"
        );
    }
    for via in tree.children_with_tag("via") {
        let tstamp = pcb_io::sexpr::find_child_in(via, "tstamp")
            .and_then(|t| t.get(1)?.as_atom())
            .expect("via must have tstamp");
        assert!(
            is_valid_rfc4122_uuid(tstamp),
            "invalid RFC 4122 UUID: {tstamp}"
        );
        assert!(
            seen_uuids.insert(tstamp.to_string()),
            "duplicate UUID: {tstamp}"
        );
    }
    assert_eq!(seen_uuids.len(), 4);

    // Re-import confirms normalized blind via layer span round-trips cleanly.
    let reimported = parse_kicad_pcb_str(&exported1, None, &KicadLoadOptions::default())
        .expect("re-import should succeed");
    assert_eq!(reimported.reference.vias.len(), 2);
    assert_eq!(reimported.reference.vias[0].start_layer, LayerId(0));
    assert_eq!(reimported.reference.vias[0].end_layer, LayerId(3));
    assert_eq!(reimported.reference.vias[1].start_layer, LayerId(1));
    assert_eq!(reimported.reference.vias[1].end_layer, LayerId(2));
}

#[test]
fn export_fails_closed_on_unmapped_layers_and_missing_nets() {
    let source_pcb = r#"(kicad_pcb
  (version 20240108)
  (generator "pcbnew")
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 1 "SDA")
  (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts"))
  (footprint "Test:R1"
    (at 5 5)
    (property "Reference" "R1")
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SDA"))
  )
)"#;

    let loaded = parse_kicad_pcb_str(source_pcb, None, &KicadLoadOptions::default())
        .expect("source board should parse");
    let sda = loaded.board.nets[0].id;
    let opts = KicadExportOptions::default();

    // 1. Unmapped track LayerId.
    let bad_track_layer = RoutingSolution {
        tracks: vec![Track {
            net: sda,
            layer: LayerId(9),
            start: Point::mm(1.0, 1.0),
            end: Point::mm(2.0, 1.0),
            width: Nm::from_mm(0.2),
        }],
        vias: Vec::new(),
        zones: Vec::new(),
    };
    let err = export_kicad_pcb_str(
        source_pcb,
        &loaded.board,
        &bad_track_layer,
        &loaded.metadata,
        &opts,
    )
    .expect_err("unmapped track layer must fail closed");
    assert!(
        matches!(err, KicadError::Export(_)),
        "unexpected error: {err:?}"
    );

    // 2. Unmapped via LayerId.
    let bad_via_layer = RoutingSolution {
        tracks: Vec::new(),
        vias: vec![Via::standard(
            sda,
            Point::mm(2.0, 2.0),
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId(0),
            LayerId(5),
        )],
        zones: Vec::new(),
    };
    let err = export_kicad_pcb_str(
        source_pcb,
        &loaded.board,
        &bad_via_layer,
        &loaded.metadata,
        &opts,
    )
    .expect_err("unmapped via layer must fail closed");
    assert!(
        matches!(err, KicadError::Export(_)),
        "unexpected error: {err:?}"
    );

    // 3. NetId missing from board.nets.
    let missing_net = RoutingSolution {
        tracks: vec![Track {
            net: NetId(99),
            layer: LayerId(0),
            start: Point::mm(1.0, 1.0),
            end: Point::mm(2.0, 1.0),
            width: Nm::from_mm(0.2),
        }],
        vias: Vec::new(),
        zones: Vec::new(),
    };
    let err = export_kicad_pcb_str(
        source_pcb,
        &loaded.board,
        &missing_net,
        &loaded.metadata,
        &opts,
    )
    .expect_err("missing NetId must fail closed");
    assert!(
        matches!(err, KicadError::Export(_)),
        "unexpected error: {err:?}"
    );

    // 4. Net present in board.nets but missing from KiCad 6-9 integer net table.
    let mut bad_meta = loaded.metadata.clone();
    bad_meta.net_encoding = KicadNetEncoding::IntegerIds(BTreeMap::new());
    let valid_solution = RoutingSolution {
        tracks: vec![Track {
            net: sda,
            layer: LayerId(0),
            start: Point::mm(1.0, 1.0),
            end: Point::mm(2.0, 1.0),
            width: Nm::from_mm(0.2),
        }],
        vias: Vec::new(),
        zones: Vec::new(),
    };
    let err = export_kicad_pcb_str(source_pcb, &loaded.board, &valid_solution, &bad_meta, &opts)
        .expect_err("net missing from KiCad 6-9 integer table must fail closed");
    assert!(
        matches!(err, KicadError::Export(_)),
        "unexpected error: {err:?}"
    );
}

#[test]
fn export_kicad_pcb_file_writes_and_reloads_cleanly() {
    let fixture_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../fixtures/kicad/sample_breakout.kicad_pcb");
    let source_pcb = fs::read_to_string(&fixture_path).expect("read sample_breakout");
    let loaded = load_kicad_pcb_file(&fixture_path, &KicadLoadOptions::default())
        .expect("load sample_breakout");

    let out_dir = std::env::temp_dir().join(format!("pcb_io_export_test_{}", std::process::id()));
    fs::create_dir_all(&out_dir).expect("create temp dir");
    let out_path = out_dir.join("sample_breakout_out.kicad_pcb");

    export_kicad_pcb_file(
        &out_path,
        &source_pcb,
        &loaded.board,
        &loaded.reference,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export_kicad_pcb_file should succeed");

    let reloaded = load_kicad_pcb_file(&out_path, &KicadLoadOptions::default())
        .expect("reloaded file should parse");
    assert_eq!(reloaded.reference.tracks, loaded.reference.tracks);
    assert_eq!(reloaded.reference.vias, loaded.reference.vias);
    assert_eq!(reloaded.metadata.filled_polygons_count, 0);

    let _ = fs::remove_file(&out_path);
    let _ = fs::remove_dir(&out_dir);
}

#[test]
fn all_kicad_fixtures_roundtrip_with_zero_nm_drift() {
    let fixtures_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../fixtures/kicad");
    let mut pcb_files: Vec<PathBuf> = fs::read_dir(&fixtures_dir)
        .expect("read fixtures/kicad")
        .filter_map(|entry| {
            let path = entry.ok()?.path();
            (path.extension().and_then(|e| e.to_str()) == Some("kicad_pcb")).then_some(path)
        })
        .collect();
    pcb_files.sort();
    assert!(
        pcb_files.len() >= 10,
        "expected at least 10 KiCad fixtures, found {}",
        pcb_files.len()
    );

    let opts = KicadExportOptions::default();
    let load_opts = KicadLoadOptions::default();

    for path in pcb_files {
        let name = path.file_name().unwrap().to_string_lossy();
        let source_pcb =
            fs::read_to_string(&path).unwrap_or_else(|e| panic!("failed to read {name}: {e}"));
        let loaded = parse_kicad_pcb_str(&source_pcb, None, &load_opts)
            .unwrap_or_else(|e| panic!("failed to parse {name}: {e}"));

        let exported = export_kicad_pcb_str(
            &source_pcb,
            &loaded.board,
            &loaded.reference,
            &loaded.metadata,
            &opts,
        )
        .unwrap_or_else(|e| panic!("failed to export {name}: {e}"));

        let reimported = parse_kicad_pcb_str(&exported, None, &load_opts)
            .unwrap_or_else(|e| panic!("failed to re-import exported {name}: {e}"));

        assert_eq!(
            reimported.metadata.format_version, loaded.metadata.format_version,
            "{name}: format_version mismatch"
        );
        assert_eq!(
            reimported.metadata.generator, loaded.metadata.generator,
            "{name}: generator mismatch"
        );
        assert_eq!(
            reimported.board.pads.len(),
            loaded.board.pads.len(),
            "{name}: pad count mismatch"
        );
        assert_eq!(
            reimported.board.keepouts.len(),
            loaded.board.keepouts.len(),
            "{name}: keepout count mismatch"
        );
        assert_eq!(
            reimported.board.zones.len(),
            loaded.board.zones.len(),
            "{name}: zone outline count mismatch"
        );
        assert_eq!(
            reimported.metadata.filled_polygons_count, 0,
            "{name}: StripForRefill must remove all stale filled_polygons"
        );
        assert_eq!(
            reimported.reference.tracks.len(),
            loaded.reference.tracks.len(),
            "{name}: track count mismatch"
        );
        assert_eq!(
            reimported.reference.vias.len(),
            loaded.reference.vias.len(),
            "{name}: via count mismatch"
        );

        // 0 nm coordinate fidelity on every track and via!
        for (i, (orig, rt)) in loaded
            .reference
            .tracks
            .iter()
            .zip(reimported.reference.tracks.iter())
            .enumerate()
        {
            assert_eq!(rt, orig, "{name}: track #{i} drifted on round-trip");
        }
        for (i, (orig, rt)) in loaded
            .reference
            .vias
            .iter()
            .zip(reimported.reference.vias.iter())
            .enumerate()
        {
            assert_eq!(rt, orig, "{name}: via #{i} drifted on round-trip");
        }
    }
}

#[test]
fn out_of_outline_pad_expansion_and_escaped_net_names_roundtrip_zero_nm() {
    let source_pcb = r#"(kicad_pcb
  (version 20260206)
  (generator "pcbnew")
  (layers
    (0 "F.Cu" signal)
    (2 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
  (footprint "Test:J1"
    (at 92.125 127.875)
    (property "Reference" "J1")
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net "SIG_\"A\"\\B"))
  )
)"#;

    let loaded = parse_kicad_pcb_str(source_pcb, None, &KicadLoadOptions::default())
        .expect("board with out-of-outline pad and escaped net name should parse");
    assert_eq!(loaded.metadata.original_origin_mm, (100.0, 100.0));
    assert_eq!(loaded.metadata.coord_transform.min_x_mm, 92.125);
    assert_eq!(loaded.metadata.coord_transform.max_y_mm, 127.875);

    let net_id = loaded.board.nets[0].id;
    assert_eq!(loaded.board.nets[0].name, "SIG_\"A\"\\B");

    let track = Track {
        net: net_id,
        layer: LayerId(0),
        start: loaded
            .metadata
            .coord_transform
            .from_kicad_mm((92.125, 127.875)),
        end: loaded
            .metadata
            .coord_transform
            .from_kicad_mm((115.987_654, 104.321_987)),
        width: Nm::from_mm(0.25),
    };
    let solution = RoutingSolution {
        tracks: vec![track.clone()],
        vias: Vec::new(),
        zones: Vec::new(),
    };

    let exported = export_kicad_pcb_str(
        source_pcb,
        &loaded.board,
        &solution,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export should succeed");

    let reimported = parse_kicad_pcb_str(&exported, None, &KicadLoadOptions::default())
        .expect("re-import should succeed");
    assert_eq!(reimported.reference.tracks, vec![track]);
    assert_eq!(reimported.board.nets[0].name, "SIG_\"A\"\\B");
}

#[test]
fn non_copper_graphic_zone_and_kicad10_numeric_net_name_are_preserved() {
    let silk_zone = r#"	(zone
		(layer "F.SilkS")
		(uuid "11111111-1111-4111-8111-111111111111")
		(fill yes (thermal_gap 0.5))
		(polygon (pts (xy 102 102) (xy 106 102) (xy 106 106) (xy 102 106)))
		(filled_polygon (layer "F.SilkS") (pts (xy 102 102) (xy 106 102) (xy 106 106) (xy 102 106)))
	)"#;

    let source_pcb = format!(
        r#"(kicad_pcb
	(version 20260206)
	(generator "pcbnew")
	(layers
		(0 "F.Cu" signal)
		(2 "B.Cu" signal)
		(44 "Edge.Cuts" user)
	)
	(gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
	(footprint "Test:R1"
		(at 105 105)
		(property "Reference" "R1")
		(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net "SIG"))
		(pad "2" smd rect (at 2 0) (size 1 1) (layers "F.Cu") (net "0"))
	)
{silk_zone}
)
"#
    );

    let loaded = parse_kicad_pcb_str(&source_pcb, None, &KicadLoadOptions::default())
        .expect("KiCad 10 board with non-copper zone and numeric net token should parse");
    // Purely numeric net token in a KiCad 10 board must not flip encoding to IntegerIds.
    assert_eq!(loaded.metadata.net_encoding, KicadNetEncoding::ByName);

    let sig_net = loaded
        .board
        .nets
        .iter()
        .find(|n| n.name == "SIG")
        .expect("SIG net")
        .id;
    let solution = RoutingSolution {
        tracks: vec![Track {
            net: sig_net,
            layer: LayerId(0),
            start: loaded
                .metadata
                .coord_transform
                .from_kicad_mm((105.0, 105.0)),
            end: loaded
                .metadata
                .coord_transform
                .from_kicad_mm((110.0, 105.0)),
            width: Nm::from_mm(0.25),
        }],
        vias: Vec::new(),
        zones: Vec::new(),
    };

    let exported = export_kicad_pcb_str(
        &source_pcb,
        &loaded.board,
        &solution,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export should succeed");

    // Non-copper graphic zone must remain byte-for-byte intact (including fill yes & filled_polygon).
    assert!(
        exported.contains(silk_zone),
        "non-copper silkscreen zone must be preserved byte-for-byte"
    );
    assert!(exported.contains("(net \"SIG\")"));
}

#[test]
fn export_via_protection_omits_none_and_roundtrips_some() {
    use pcb_core::ViaProtection;

    let source_pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
        (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (44 "Edge.Cuts" user))
        (setup (tenting (front yes) (back yes)))
        (net 0 "")
        (net 1 "SIG")
        (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
        (footprint "R" (layer "F.Cu") (at 5 5)
            (property "Reference" "R1")
            (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "SIG"))
        )
        (via (at 5 5) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net "SIG"))
        (via (at 10 5) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net "SIG") (tenting (front no) (back yes)) (capping yes) (filling yes))
    )"#;

    let loaded = parse_kicad_pcb_str(source_pcb, None, &KicadLoadOptions::default()).unwrap();
    assert_eq!(loaded.reference.vias[0].protection, None);
    let expected_prot = ViaProtection {
        tented_front: false,
        tented_back: true,
        filled: true,
        capped: true,
    };
    assert_eq!(loaded.reference.vias[1].protection, Some(expected_prot));

    let exported = export_kicad_pcb_str(
        source_pcb,
        &loaded.board,
        &loaded.reference,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export should succeed");

    // Newly routed / inherited via (protection: None) omits per-via protection tokens.
    let via_lines: Vec<&str> = exported
        .lines()
        .filter(|l| l.trim_start().starts_with("(via "))
        .collect();
    assert_eq!(via_lines.len(), 2);
    assert!(!via_lines[0].contains("(tenting"));
    assert!(!via_lines[0].contains("(filling"));
    assert!(via_lines[1].contains("(tenting (front no) (back yes)) (capping yes) (filling yes)"));

    let reloaded = parse_kicad_pcb_str(&exported, None, &KicadLoadOptions::default()).unwrap();
    assert_eq!(reloaded.reference.vias[0].protection, None);
    assert_eq!(reloaded.reference.vias[1].protection, Some(expected_prot));
}

#[test]
fn unused_layers_and_microvia_import_and_surgical_roundtrip() {
    let source_pcb = r#"(kicad_pcb
	(version 20260206)
	(generator "pcbnew")
	(layers
		(0 "F.Cu" signal)
		(4 "In1.Cu" signal)
		(6 "In2.Cu" signal)
		(2 "B.Cu" signal)
		(25 "Edge.Cuts" user)
	)
	(gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
	(footprint "Test:THT"
		(layer "F.Cu")
		(at 20 15)
		(property "Reference" "J1")
		(pad "1" thru_hole circle
			(at 0 0)
			(size 2.0 2.0)
			(drill 1.0)
			(layers "*.Cu")
			(remove_unused_layers yes)
			(keep_end_layers yes)
			(net "NET_A")
		)
	)
	(segment (start 10 15) (end 20 15) (width 0.2) (layer "F.Cu") (net "NET_A"))
	(segment (start 20 15) (end 30 15) (width 0.2) (layer "In2.Cu") (net "NET_A"))
	(via (at 10 15) (size 1.0) (drill 0.3) (layers "F.Cu" "B.Cu") (remove_unused_layers yes) (keep_end_layers yes) (net "NET_A"))
	(via micro (at 30 15) (size 0.25) (drill 0.1) (layers "F.Cu" "In1.Cu") (net "NET_A"))
)"#;

    let pro_json = r#"{
        "board": {
            "design_settings": {
                "rules": {
                    "allow_microvias": true,
                    "min_microvia_diameter": 0.2,
                    "min_microvia_drill": 0.1,
                    "min_via_annular_width": 0.05,
                    "min_via_diameter": 0.45,
                    "min_through_hole_diameter": 0.3,
                    "min_hole_clearance": 0.25
                }
            }
        },
        "net_settings": {
            "classes": [{
                "name": "Default",
                "clearance": 0.2,
                "track_width": 0.2,
                "via_diameter": 0.6,
                "via_drill": 0.3
            }]
        }
    }"#;

    let loaded = parse_kicad_pcb_str(source_pcb, Some(pro_json), &KicadLoadOptions::default())
        .expect("import should succeed");

    // Rules imported from .kicad_pro.
    assert!(loaded.board.rules.allow_microvias);
    assert_eq!(
        loaded.board.rules.min_microvia_diameter,
        Some(Nm::from_mm(0.2))
    );
    assert_eq!(
        loaded.board.rules.min_microvia_drill,
        Some(Nm::from_mm(0.1))
    );

    // THT pad: keep_end_layers keeps F.Cu (0) and B.Cu (3); connected track on In2.Cu (2) keeps 2;
    // unconnected inner layer In1.Cu (1) is stripped!
    let pad = &loaded.board.pads[0];
    assert!(pad.remove_unused_layers);
    assert!(pad.keep_end_layers);
    assert_eq!(
        pad.layers,
        pcb_core::LayerSet::Some(vec![LayerId(0), LayerId(2), LayerId(3)])
    );

    // Vias: via #0 is standard through-via with remove_unused_layers + keep_end_layers (flashed on F.Cu & B.Cu only);
    // via #1 is ViaKind::Micro spanning F.Cu..=In1.Cu.
    assert_eq!(loaded.reference.vias.len(), 2);
    let v_std = &loaded.reference.vias[0];
    assert_eq!(v_std.kind, pcb_core::ViaKind::Standard);
    assert!(v_std.remove_unused_layers);
    assert!(v_std.keep_end_layers);
    assert_eq!(
        v_std.flashed_layers,
        Some(pcb_core::LayerSet::Some(vec![LayerId(0), LayerId(3)]))
    );
    assert!(v_std.is_flashed_on(LayerId(0)));
    assert!(!v_std.is_flashed_on(LayerId(1)));
    assert!(!v_std.is_flashed_on(LayerId(2)));
    assert!(v_std.is_flashed_on(LayerId(3)));

    let v_micro = &loaded.reference.vias[1];
    assert_eq!(v_micro.kind, pcb_core::ViaKind::Micro);
    assert!(!v_micro.remove_unused_layers);
    assert_eq!(v_micro.flashed_layers, None);
    assert_eq!(
        (v_micro.start_layer, v_micro.end_layer),
        (LayerId(0), LayerId(1))
    );

    // Surgical round-trip export preserves (via micro ...), (remove_unused_layers yes), (keep_end_layers yes),
    // and THT pad flags byte-for-byte.
    let exported = export_kicad_pcb_str(
        source_pcb,
        &loaded.board,
        &loaded.reference,
        &loaded.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export should succeed");

    assert!(exported.contains("(via micro (at "));
    assert!(exported.contains("(remove_unused_layers yes) (keep_end_layers yes)"));

    let reimported = parse_kicad_pcb_str(&exported, Some(pro_json), &KicadLoadOptions::default())
        .expect("re-import should succeed");
    assert_eq!(reimported.board.pads, loaded.board.pads);
    assert_eq!(reimported.reference.vias, loaded.reference.vias);
    assert_eq!(reimported.reference.tracks, loaded.reference.tracks);

    // KiCad 7-10 `.kicad_pro` omits `allow_microvias`: importing a board with `(via micro ...)`
    // enables `allow_microvias = true`, while omitting `(via micro ...)` leaves it `false`.
    let pro_kicad10_no_flag = pro_json.replace(r#""allow_microvias": true,"#, "");
    let loaded_k10 = parse_kicad_pcb_str(
        source_pcb,
        Some(&pro_kicad10_no_flag),
        &KicadLoadOptions::default(),
    )
    .expect("KiCad 10 .kicad_pro without allow_microvias should import");
    assert!(loaded_k10.board.rules.allow_microvias);

    let pcb_no_micro = source_pcb.replace(
        r#"(via micro (at 30 15) (size 0.25) (drill 0.1) (layers "F.Cu" "In1.Cu") (net "NET_A"))"#,
        "",
    );
    let loaded_no_micro = parse_kicad_pcb_str(
        &pcb_no_micro,
        Some(&pro_kicad10_no_flag),
        &KicadLoadOptions::default(),
    )
    .expect("board without microvias should import");
    assert!(!loaded_no_micro.board.rules.allow_microvias);
}

#[test]
fn emit_zone_fills_serializes_hole_aware_pours_and_reloads_cleanly() {
    use pcb_core::{FilledPolygon, FilledZone, FilledZoneKind, Polygon};

    let fixture_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../fixtures/kicad/sample_breakout.kicad_pcb");
    let source_pcb = fs::read_to_string(&fixture_path).expect("read sample_breakout");
    let loaded = load_kicad_pcb_file(&fixture_path, &KicadLoadOptions::default())
        .expect("load sample_breakout");

    let gnd = loaded
        .board
        .nets
        .iter()
        .find(|n| n.name == "GND")
        .expect("sample_breakout has GND")
        .id;
    let bottom = loaded.board.bottom_layer().expect("bottom layer");

    // Outer 20x5mm rectangle with two disjoint interior 2x2mm holes.
    let outer = Polygon::new(vec![
        Point::mm(1.0, 0.5),
        Point::mm(21.0, 0.5),
        Point::mm(21.0, 5.5),
        Point::mm(1.0, 5.5),
    ]);
    let hole1 = Polygon::new(vec![
        Point::mm(4.0, 2.0),
        Point::mm(4.0, 4.0),
        Point::mm(6.0, 4.0),
        Point::mm(6.0, 2.0),
    ]);
    let hole2 = Polygon::new(vec![
        Point::mm(14.0, 2.0),
        Point::mm(14.0, 4.0),
        Point::mm(16.0, 4.0),
        Point::mm(16.0, 2.0),
    ]);
    let fp = FilledPolygon::new(outer, vec![hole1, hole2]);
    let expected_area = fp.area_nm2();

    let mut sol = loaded.reference.clone();
    sol.zones = vec![FilledZone {
        net: gnd,
        layer: bottom,
        kind: FilledZoneKind::Pour,
        clearance: None,
        polygons: vec![fp.clone()],
    }];

    let opts = KicadExportOptions {
        emit_zone_fills: true,
        ..KicadExportOptions::default()
    };
    let exported = export_kicad_pcb_str(&source_pcb, &loaded.board, &sol, &loaded.metadata, &opts)
        .expect("export with emit_zone_fills should succeed");

    assert!(exported.contains("(filled_polygon"));
    let reimported = parse_kicad_pcb_str(&exported, None, &KicadLoadOptions::default())
        .expect("re-import exported board with filled polygons");
    assert_eq!(reimported.metadata.filled_polygons_count, 1);
    assert_eq!(reimported.reference.zones.len(), 1);
    let re_poly = &reimported.reference.zones[0].polygons[0];
    assert_eq!(
        re_poly.area_nm2(),
        expected_area,
        "keyhole-bridged polygon must preserve exact net area"
    );
    // Copper point inside outer and outside holes -> true
    assert!(re_poly.contains_point(Point::mm(10.0, 3.0)));
    // Centers of both holes -> false
    assert!(!re_poly.contains_point(Point::mm(5.0, 3.0)));
    assert!(!re_poly.contains_point(Point::mm(15.0, 3.0)));
}
