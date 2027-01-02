use std::collections::HashSet;
use std::fs;
use std::path::Path;

use rayon::prelude::*;

use pcb_core::{Board, LayerId, NetId, Nm, Router, RoutingSolution, ViaInPadPolicy, ViaProtection};
use pcb_drc::{Severity, ViaInPadReason, ViolationKind, check_drc};
use pcb_harness::kicad_cli::{KicadBoardVerification, KicadCli, stage_exported_pcb};
use pcb_harness::{
    default_fixtures_dir, default_synthetic_fixtures_dir, discover_synthetic_kicad_fixtures,
    load_kicad_fixtures, load_kicad_fixtures_filtered, load_synthetic_kicad_fixture,
    with_thread_pool,
};
use pcb_io::{
    KicadExportOptions, KicadLoadOptions, KicadMetadata, export_kicad_pcb_str, parse_kicad_pcb_str,
};
use pcb_pour::{PourPipeline, fill_zones};
use pcb_router_grid::GridRouter;
use pcb_router_shape::ShapeRouter;

fn kicad_cli_or_skip() -> Option<KicadCli> {
    KicadCli::from_env().expect("invalid PCB_KICAD_VERIFY or missing kicad-cli")
}

fn export_stage_and_verify(
    cli: &KicadCli,
    pcb_path: &Path,
    source: &str,
    board: &Board,
    solution: &RoutingSolution,
    metadata: &KicadMetadata,
    label: &str,
) -> KicadBoardVerification {
    let exported = export_kicad_pcb_str(
        source,
        board,
        solution,
        metadata,
        &KicadExportOptions::default(),
    )
    .unwrap_or_else(|e| panic!("export failed for {label}: {e}"));
    let stage_dir = tempfile::tempdir().expect("tempdir for staged export");
    let staged_pcb = stage_exported_pcb(pcb_path, &exported, stage_dir.path())
        .unwrap_or_else(|e| panic!("staging failed for {label}: {e}"));
    cli.verify_board(&staged_pcb)
        .unwrap_or_else(|e| panic!("kicad-cli verify failed for {label}: {e}"))
}

#[test]
fn roundtrip_sch_parity_kicad_free_zero_nm_roundtrip() {
    let fx =
        load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "roundtrip_sch_parity")
            .expect("roundtrip_sch_parity fixture should load");

    assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
    assert!(fx.sch_path.is_some(), "expected sibling .kicad_sch");
    assert!(
        fx.reference_drc.is_clean(),
        "reference routing must pass pcb-drc cleanly: {:?}",
        fx.reference_drc.violations
    );

    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let exported = export_kicad_pcb_str(
        &source,
        &fx.board,
        &fx.reference,
        &fx.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export_kicad_pcb_str should succeed");

    // StripForRefill strips stale filled_polygon blocks while keeping zone outlines.
    assert!(
        !exported.contains("(filled_polygon"),
        "StripForRefill must strip filled_polygon blocks"
    );
    assert!(
        exported.contains("(zone"),
        "StripForRefill must preserve zone outlines"
    );

    let reloaded = parse_kicad_pcb_str(&exported, None, &KicadLoadOptions::default())
        .expect("re-importing exported .kicad_pcb should succeed");

    assert_eq!(reloaded.reference.tracks.len(), fx.reference.tracks.len());
    assert_eq!(reloaded.reference.vias.len(), fx.reference.vias.len());

    assert_zero_nm_drift(&fx.reference, &reloaded.reference);
}

#[test]
fn kicad_cli_roundtrip_sch_parity_drc_parity_and_fab_exports() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx =
        load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "roundtrip_sch_parity")
            .expect("roundtrip_sch_parity fixture should load");

    // 1. Untouched source fixture passes DRC + schematic parity + Gerber/drill smoke checks.
    let src_verify = cli
        .verify_board(&fx.pcb_path)
        .expect("verify untouched roundtrip_sch_parity");
    assert!(
        src_verify.drc.schematic_parity_checked,
        "sibling .kicad_sch must trigger --schematic-parity"
    );
    assert!(
        src_verify.is_clean(),
        "untouched roundtrip_sch_parity must be clean:\n{}",
        src_verify.drc.summary()
    );

    // 2. Reference round-trip export (StripForRefill) passes DRC (--refill-zones) + schematic
    //    parity + Gerber/drill smoke checks.
    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let ref_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &fx.reference,
        &fx.metadata,
        "roundtrip_sch_parity (reference)",
    );
    assert!(
        ref_verify.drc.schematic_parity_checked,
        "staged reference export must preserve sibling .kicad_sch parity check"
    );
    assert!(
        ref_verify.is_clean(),
        "exported reference roundtrip_sch_parity must be clean:\n{}",
        ref_verify.drc.summary()
    );

    // 3. Router-output round-trip export passes DRC + schematic parity + Gerber/drill checks.
    let router = GridRouter::default();
    let routed = router
        .route(&fx.board)
        .expect("GridRouter should route roundtrip_sch_parity");
    let rust_drc = check_drc(&fx.board, &routed.solution);
    assert!(
        rust_drc.is_clean(),
        "GridRouter output on roundtrip_sch_parity must pass pcb-drc: {:?}",
        rust_drc.violations
    );

    let routed_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &routed.solution,
        &fx.metadata,
        "roundtrip_sch_parity (routed)",
    );
    assert!(
        routed_verify.drc.schematic_parity_checked,
        "staged routed export must preserve sibling .kicad_sch parity check"
    );
    assert!(
        routed_verify.is_clean(),
        "exported routed roundtrip_sch_parity must be clean:\n{}",
        routed_verify.drc.summary()
    );

    // 4. Negative check: dropping a footprint breaks schematic parity and fails is_clean().
    let mutated = source.replace(
        r#"(property "Reference" "R2""#,
        r#"(property "Reference" "R99""#,
    );
    assert_ne!(mutated, source);
    let bad_stage_dir = tempfile::tempdir().expect("tempdir for negative parity test");
    let bad_staged_pcb = stage_exported_pcb(&fx.pcb_path, &mutated, bad_stage_dir.path())
        .expect("stage mutated pcb");
    let bad_drc = cli
        .run_drc(&bad_staged_pcb)
        .expect("run DRC on mutated pcb");
    assert!(bad_drc.schematic_parity_checked);
    assert!(
        !bad_drc.schematic_parity.is_empty(),
        "renaming footprint R2 -> R99 must produce schematic_parity errors"
    );
    assert!(!bad_drc.is_clean());
}

#[test]
fn kicad_cli_fixtures_reference_roundtrip_has_zero_new_errors() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fixtures = load_kicad_fixtures(&default_fixtures_dir()).expect("load fixtures/kicad");
    with_thread_pool(None, || {
        fixtures.par_iter().for_each(|fx| {
            let source = fs::read_to_string(&fx.path)
                .unwrap_or_else(|e| panic!("failed to read {}: {e}", fx.path.display()));
            let src_drc = cli
                .run_drc(&fx.path)
                .unwrap_or_else(|e| panic!("source DRC failed for {}: {e}", fx.id));
            let exp_verify = export_stage_and_verify(
                &cli,
                &fx.path,
                &source,
                &fx.board,
                &fx.reference,
                &fx.metadata,
                &fx.id,
            );

            assert!(
                !exp_verify.drc.schematic_parity_checked,
                "{}: real-board fixture without .kicad_sch must report schematic_parity_checked=false",
                fx.id
            );
            assert!(
                exp_verify.drc.error_count() <= src_drc.error_count(),
                "{}: exported reference introduced new DRC errors ({} > {}):\nSOURCE:\n{}\nEXPORTED:\n{}",
                fx.id,
                exp_verify.drc.error_count(),
                src_drc.error_count(),
                src_drc.summary(),
                exp_verify.drc.summary()
            );
            assert!(
                exp_verify.drc.unconnected_items.len() <= src_drc.unconnected_items.len(),
                "{}: exported reference introduced new unconnected items ({} > {}):\n{}",
                fx.id,
                exp_verify.drc.unconnected_items.len(),
                src_drc.unconnected_items.len(),
                exp_verify.drc.summary()
            );
            assert!(
                exp_verify.gerber_file_count > 0 && exp_verify.drill_file_count > 0,
                "{}: expected non-empty gerber ({}) and drill ({}) exports",
                fx.id,
                exp_verify.gerber_file_count,
                exp_verify.drill_file_count
            );
        });
    });
}

#[test]
fn kicad_cli_routed_sample_breakout_is_drc_clean() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    // Route sample_breakout and verify exported output through kicad-cli DRC + Gerber/drill.
    // (Larger .kicad_pro fixtures with min_hole_clearance constraints join once W2-1 / #329 lands.)
    let fixtures =
        load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
            .expect("load sample_breakout");

    let router = GridRouter::default();
    for fx in &fixtures {
        let routed = router
            .route(&fx.board)
            .unwrap_or_else(|e| panic!("GridRouter failed on {}: {e}", fx.id));
        let rust_drc = check_drc(&fx.board, &routed.solution);
        assert!(
            rust_drc.is_clean(),
            "{}: GridRouter output must pass pcb-drc cleanly: {:?}",
            fx.id,
            rust_drc.violations
        );

        let source = fs::read_to_string(&fx.path)
            .unwrap_or_else(|e| panic!("failed to read {}: {e}", fx.path.display()));
        let verify = export_stage_and_verify(
            &cli,
            &fx.path,
            &source,
            &fx.board,
            &routed.solution,
            &fx.metadata,
            &fx.id,
        );
        assert!(
            verify.is_clean(),
            "{}: routed export failed kicad-cli verification:\n{}",
            fx.id,
            verify.drc.summary()
        );
    }
}

fn assert_netclass_via_targets(board: &Board, solution: &RoutingSolution, label: &str) {
    for (net_name, exp_diam, exp_drill) in [
        ("/PWR", Nm::from_mm(1.0), Nm::from_mm(0.5)),
        ("/SIG", Nm::from_mm(0.6), Nm::from_mm(0.3)),
        ("/FINE", Nm::from_mm(0.45), Nm::from_mm(0.25)),
    ] {
        let net = board
            .nets
            .iter()
            .find(|n| n.name == net_name)
            .unwrap_or_else(|| panic!("{label}: missing net {net_name}"));
        assert_eq!(board.effective_via_diameter(net.id), exp_diam);
        assert_eq!(board.effective_via_drill(net.id), exp_drill);
        let net_vias: Vec<_> = solution.vias.iter().filter(|v| v.net == net.id).collect();
        assert!(
            !net_vias.is_empty(),
            "{label}: expected at least one via on {net_name} to cross F.Cu -> B.Cu"
        );
        for v in net_vias {
            assert_eq!(
                v.diameter, exp_diam,
                "{label}: {net_name} via diameter mismatch"
            );
            assert_eq!(v.drill, exp_drill, "{label}: {net_name} via drill mismatch");
        }
    }
}

#[test]
fn rules_netclass_vias_kicad_free_routers_and_export() {
    let fx = load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "rules_netclass_vias")
        .expect("rules_netclass_vias fixture should load");

    assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
    assert!(
        fx.reference_drc.is_clean(),
        "reference routing must pass pcb-drc cleanly: {:?}",
        fx.reference_drc.violations
    );
    assert_netclass_via_targets(&fx.board, &fx.reference, "reference");

    // Verify local pad/footprint (clearance ...) flattening: tightening (0.15mm) and enlarging (0.60mm).
    let fid_tight = fx
        .board
        .pads
        .iter()
        .find(|p| p.name == "FID_TIGHT.1")
        .expect("FID_TIGHT.1 pad");
    let fid_big = fx
        .board
        .pads
        .iter()
        .find(|p| p.name == "FID_BIG.1")
        .expect("FID_BIG.1 pad");
    assert_eq!(fid_tight.clearance, Some(Nm::from_mm(0.15)));
    assert_eq!(fid_big.clearance, Some(Nm::from_mm(0.60)));

    // Negative tightening check (KiCad-free): removing FID_TIGHT's 0.15mm local clearance
    // causes the /PWR track at 0.17mm gap to fail pcb-drc against Power's 0.25mm clearance.
    let mut no_tight_board = fx.board.clone();
    no_tight_board
        .pads
        .iter_mut()
        .find(|p| p.name == "FID_TIGHT.1")
        .unwrap()
        .clearance = None;
    let no_tight_drc = check_drc(&no_tight_board, &fx.reference);
    assert!(
        no_tight_drc.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_b, required_nm, .. }
                if item_b == "pad(FID_TIGHT.1)" && *required_nm == 250_000
        )),
        "removing FID_TIGHT clearance must trigger 0.25mm Power clearance error: {:?}",
        no_tight_drc.violations
    );

    // Negative enlarging check (KiCad-free): moving /FINE segment to 0.40mm gap from FID_BIG
    // (above Default 0.20mm, below FID_BIG 0.60mm) triggers a 0.60mm clearance error in pcb-drc.
    let mut close_big_sol = fx.reference.clone();
    let fine_net = fx.board.nets.iter().find(|n| n.name == "/FINE").unwrap().id;
    let fine_seg = close_big_sol
        .tracks
        .iter_mut()
        .find(|t| t.net == fine_net && t.layer == LayerId::TOP)
        .expect("/FINE F.Cu track");
    // Shift track 0.25mm closer to FID_BIG (y_kicad 112.0 -> 112.25 => gap 0.65 -> 0.40mm).
    fine_seg.start.y = Nm(fine_seg.start.y.0 - 250_000);
    fine_seg.end.y = Nm(fine_seg.end.y.0 - 250_000);
    let close_big_drc = check_drc(&fx.board, &close_big_sol);
    assert!(
        close_big_drc.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::Clearance { item_b, required_nm, .. }
                if item_b == "pad(FID_BIG.1)" && *required_nm == 600_000
        )),
        "track at 0.40mm from FID_BIG must trigger 0.60mm local clearance error: {:?}",
        close_big_drc.violations
    );

    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let pro_src = fs::read_to_string(fx.pro_path.as_ref().unwrap()).expect("read .kicad_pro");

    let routers: [(&str, Box<dyn Router>); 2] = [
        ("GridRouter", Box::new(GridRouter::default())),
        ("ShapeRouter", Box::new(ShapeRouter::default())),
    ];

    for (name, router) in routers {
        let routed = router
            .route(&fx.board)
            .unwrap_or_else(|e| panic!("{name} failed on rules_netclass_vias: {e}"));
        let rust_drc = check_drc(&fx.board, &routed.solution);
        assert!(
            rust_drc.is_clean(),
            "{name} output on rules_netclass_vias must pass pcb-drc cleanly: {:?}",
            rust_drc.violations
        );
        assert_netclass_via_targets(&fx.board, &routed.solution, name);

        let exported = export_kicad_pcb_str(
            &source,
            &fx.board,
            &routed.solution,
            &fx.metadata,
            &KicadExportOptions::default(),
        )
        .unwrap_or_else(|e| panic!("{name} export failed: {e}"));
        let reloaded = parse_kicad_pcb_str(&exported, Some(&pro_src), &KicadLoadOptions::default())
            .unwrap_or_else(|e| panic!("{name} re-import failed: {e}"));
        assert_zero_nm_drift(&routed.solution, &reloaded.reference);
        assert_netclass_via_targets(&reloaded.board, &reloaded.reference, name);
    }
}

#[test]
fn kicad_cli_rules_netclass_vias_routers_and_export() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx = load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "rules_netclass_vias")
        .expect("rules_netclass_vias fixture should load");

    // 1. Untouched source fixture passes kicad-cli DRC + Gerber/drill checks.
    let src_verify = cli
        .verify_board(&fx.pcb_path)
        .expect("verify untouched rules_netclass_vias");
    assert!(
        src_verify.is_clean(),
        "untouched rules_netclass_vias must be clean:\n{}",
        src_verify.drc.summary()
    );

    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let routers: [(&str, Box<dyn Router>); 2] = [
        ("GridRouter", Box::new(GridRouter::default())),
        ("ShapeRouter", Box::new(ShapeRouter::default())),
    ];

    // 2. Both GridRouter and ShapeRouter routed exports pass kicad-cli DRC + Gerber/drill checks.
    for (name, router) in routers {
        let routed = router
            .route(&fx.board)
            .unwrap_or_else(|e| panic!("{name} failed on rules_netclass_vias: {e}"));
        let rust_drc = check_drc(&fx.board, &routed.solution);
        assert!(
            rust_drc.is_clean(),
            "{name} output on rules_netclass_vias must pass pcb-drc cleanly: {:?}",
            rust_drc.violations
        );
        assert_netclass_via_targets(&fx.board, &routed.solution, name);

        let verify = export_stage_and_verify(
            &cli,
            &fx.pcb_path,
            &source,
            &fx.board,
            &routed.solution,
            &fx.metadata,
            &format!("rules_netclass_vias ({name})"),
        );
        assert!(
            verify.is_clean(),
            "rules_netclass_vias ({name}) failed kicad-cli verification:\n{}",
            verify.drc.summary()
        );
    }

    // 3. Negative tightening & enlarging parity checks against kicad-cli 10.0.1:
    //    (a) Removing `(clearance 0.15)` from FID_TIGHT triggers a clearance error in kicad-cli.
    let no_tight_src = source.replace("\t\t\t(clearance 0.15)\n", "");
    assert_ne!(no_tight_src, source);
    let no_tight_dir = tempfile::tempdir().expect("tempdir for no-tight check");
    let no_tight_pcb =
        stage_exported_pcb(&fx.pcb_path, &no_tight_src, no_tight_dir.path()).expect("stage");
    let no_tight_drc = cli.run_drc(&no_tight_pcb).expect("kicad-cli no-tight DRC");
    assert!(
        no_tight_drc
            .violations
            .iter()
            .any(|v| v.severity == "error" && v.kind == "clearance"),
        "removing FID_TIGHT (clearance 0.15) must trigger clearance error in kicad-cli:\n{}",
        no_tight_drc.summary()
    );

    //    (b) Moving /FINE track 0.25mm closer to FID_BIG (0.40mm gap < 0.60mm local clearance,
    //        but > 0.20mm Default clearance) triggers a clearance error in kicad-cli.
    let close_big_src = source.replace(
        "(start 104 112)\n\t\t(end 112 112)",
        "(start 104 112.25)\n\t\t(end 112 112.25)",
    );
    assert_ne!(close_big_src, source);
    let close_big_dir = tempfile::tempdir().expect("tempdir for close-big check");
    let close_big_pcb =
        stage_exported_pcb(&fx.pcb_path, &close_big_src, close_big_dir.path()).expect("stage");
    let close_big_drc = cli
        .run_drc(&close_big_pcb)
        .expect("kicad-cli close-big DRC");
    assert!(
        close_big_drc
            .violations
            .iter()
            .any(|v| v.severity == "error" && v.kind == "clearance"),
        "track at 0.40mm from FID_BIG (clearance 0.6) must trigger clearance error in kicad-cli:\n{}",
        close_big_drc.summary()
    );
}

type TrackKey = (NetId, LayerId, i64, (i64, i64), (i64, i64));
type ViaKey = (NetId, i64, i64, i64, i64, LayerId, LayerId);

fn track_keys(solution: &RoutingSolution) -> HashSet<TrackKey> {
    solution
        .tracks
        .iter()
        .map(|t| {
            let a = (t.start.x.0, t.start.y.0);
            let b = (t.end.x.0, t.end.y.0);
            let (p0, p1) = if a <= b { (a, b) } else { (b, a) };
            (t.net, t.layer, t.width.0, p0, p1)
        })
        .collect()
}

fn via_keys(solution: &RoutingSolution) -> HashSet<ViaKey> {
    solution
        .vias
        .iter()
        .map(|v| {
            (
                v.net,
                v.position.x.0,
                v.position.y.0,
                v.diameter.0,
                v.drill.0,
                v.start_layer,
                v.end_layer,
            )
        })
        .collect()
}

fn assert_zero_nm_drift(expected: &RoutingSolution, actual: &RoutingSolution) {
    assert_eq!(
        track_keys(actual),
        track_keys(expected),
        "track coordinates must round-trip with 0 nm drift"
    );
    assert_eq!(
        via_keys(actual),
        via_keys(expected),
        "via coordinates must round-trip with 0 nm drift"
    );
}

#[test]
fn thermal_starved_spokes_kicad_free_pour_and_drc_parity() {
    let fx =
        load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "thermal_starved_spokes")
            .expect("thermal_starved_spokes fixture should load");

    assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
    assert_eq!(fx.board.rules.min_resolved_spokes, Some(2));

    // Pre-pour solution (no filled_polygon in source .kicad_pcb): must NOT emit StarvedThermal.
    assert!(
        !fx.reference_drc
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. })),
        "unpoured board must not emit StarvedThermal: {:?}",
        fx.reference_drc.violations
    );

    // 1. Default board rule (min_resolved_spokes = 2): TP_RECT_1 and TP_PINCHED fail (1 spoke),
    //    while TP_CIRCLE_45 (45° spokes), TP_RECT_2 (2 spokes), and TP_SOLID (Solid) pass.
    let pour = fill_zones(&fx.board, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones on thermal_starved_spokes");
    let mut pour_starved_names: Vec<String> = pour
        .starved_thermals
        .iter()
        .map(|s| {
            let pad_name = fx
                .board
                .pads
                .iter()
                .find(|p| p.id == s.pad)
                .map(|p| p.name.clone())
                .unwrap_or_default();
            assert_eq!(s.resolved_spokes, 1, "expected 1 spoke on {pad_name}");
            assert_eq!(s.required_spokes, 2);
            pad_name
        })
        .collect();
    pour_starved_names.sort();
    assert_eq!(
        pour_starved_names,
        vec!["TP_PINCHED.1".to_string(), "TP_RECT_1.1".to_string()],
        "pcb-pour starved_thermals mismatch"
    );

    let poured_sol = RoutingSolution {
        tracks: fx.reference.tracks.clone(),
        vias: fx.reference.vias.clone(),
        zones: pour.zones,
    };
    let drc = check_drc(&fx.board, &poured_sol);
    let mut drc_starved: Vec<(String, u8, u8)> = Vec::new();
    let mut other_errors = Vec::new();
    for v in &drc.violations {
        if v.severity != Severity::Error {
            continue;
        }
        match &v.kind {
            ViolationKind::StarvedThermal {
                pad,
                resolved_spokes,
                required_spokes,
                ..
            } => drc_starved.push((pad.clone(), *resolved_spokes, *required_spokes)),
            _ => other_errors.push(v.clone()),
        }
    }
    assert!(
        other_errors.is_empty(),
        "unexpected non-starved DRC errors on thermal_starved_spokes: {other_errors:?}"
    );
    drc_starved.sort();
    assert_eq!(
        drc_starved,
        vec![
            ("TP_PINCHED.1".to_string(), 1, 2),
            ("TP_RECT_1.1".to_string(), 1, 2),
        ],
        "pcb-drc StarvedThermal mismatch"
    );

    // 2. Per-zone min_resolved_spokes override = Some(3): TP_RECT_2 (2 spokes) also becomes
    //    starved alongside TP_RECT_1 and TP_PINCHED, while TP_SOLID remains exempt.
    let mut board_req3 = fx.board.clone();
    board_req3.zones[0].min_resolved_spokes = Some(3);
    let pour_req3 = fill_zones(&board_req3, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones with min_resolved_spokes=3");
    let mut pour_req3_names: Vec<String> = pour_req3
        .starved_thermals
        .iter()
        .map(|s| {
            board_req3
                .pads
                .iter()
                .find(|p| p.id == s.pad)
                .map(|p| p.name.clone())
                .unwrap_or_default()
        })
        .collect();
    pour_req3_names.sort();
    assert_eq!(
        pour_req3_names,
        vec![
            "TP_PINCHED.1".to_string(),
            "TP_RECT_1.1".to_string(),
            "TP_RECT_2.1".to_string(),
        ]
    );
    let drc_req3 = check_drc(
        &board_req3,
        &RoutingSolution {
            tracks: fx.reference.tracks.clone(),
            vias: fx.reference.vias.clone(),
            zones: pour_req3.zones,
        },
    );
    let mut drc_req3_names: Vec<String> = drc_req3
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::StarvedThermal { pad, .. } => Some(pad.clone()),
            _ => None,
        })
        .collect();
    drc_req3_names.sort();
    assert_eq!(drc_req3_names, pour_req3_names);

    // 3. Per-zone min_resolved_spokes override = Some(0): disables StarvedThermal cleanly.
    let mut board_req0 = fx.board.clone();
    board_req0.zones[0].min_resolved_spokes = Some(0);
    let pour_req0 = fill_zones(&board_req0, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones with min_resolved_spokes=0");
    assert!(pour_req0.starved_thermals.is_empty());
    let drc_req0 = check_drc(
        &board_req0,
        &RoutingSolution {
            tracks: fx.reference.tracks.clone(),
            vias: fx.reference.vias.clone(),
            zones: pour_req0.zones,
        },
    );
    assert!(drc_req0.is_clean(), "min_resolved_spokes=0 must be clean");
}

#[test]
fn kicad_cli_thermal_starved_spokes_and_real_fixtures_parity() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    // 1. Synthetic `thermal_starved_spokes` parity with `kicad-cli 10.0.1 --refill-zones`.
    let fx =
        load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "thermal_starved_spokes")
            .expect("thermal_starved_spokes fixture should load");
    let kicad_drc = cli
        .run_drc(&fx.pcb_path)
        .expect("kicad-cli DRC on thermal_starved_spokes");
    assert!(
        kicad_drc.unconnected_items.is_empty(),
        "thermal_starved_spokes must have 0 unconnected items:\n{}",
        kicad_drc.summary()
    );
    let kicad_errors: Vec<_> = kicad_drc
        .violations
        .iter()
        .filter(|v| v.severity == "error")
        .collect();
    assert_eq!(
        kicad_errors.len(),
        2,
        "expected exactly 2 starved_thermal errors from kicad-cli:\n{}",
        kicad_drc.summary()
    );
    assert!(
        kicad_errors.iter().all(|v| v.kind == "starved_thermal"),
        "expected only starved_thermal errors:\n{}",
        kicad_drc.summary()
    );
    let item_descs: Vec<String> = kicad_errors
        .iter()
        .flat_map(|v| v.items.iter().map(|item| item.description.clone()))
        .collect();
    assert!(
        item_descs.iter().any(|s| s.contains("TP_RECT_1"))
            && item_descs.iter().any(|s| s.contains("TP_PINCHED")),
        "kicad-cli starved_thermal must flag TP_RECT_1 and TP_PINCHED, got items: {item_descs:?}"
    );
    assert!(
        !item_descs.iter().any(|s| s.contains("TP_CIRCLE_45")
            || s.contains("TP_RECT_2")
            || s.contains("TP_SOLID")),
        "kicad-cli must not flag TP_CIRCLE_45, TP_RECT_2, or TP_SOLID, got items: {item_descs:?}"
    );

    // 2. All 10 real `.kicad_pro` fixtures match `kicad-cli 10.0.1` on `starved_thermal` count (0).
    let fixtures = load_kicad_fixtures(&default_fixtures_dir()).expect("load fixtures/kicad");
    let pro_fixtures: Vec<_> = fixtures
        .into_iter()
        .filter(|f| f.board.rules.min_resolved_spokes.is_some())
        .collect();
    assert_eq!(
        pro_fixtures.len(),
        10,
        "expected all 10 real .kicad_pro fixtures to load min_resolved_spokes"
    );
    with_thread_pool(None, || {
        pro_fixtures.par_iter().for_each(|rfx| {
            let rust_starved = rfx
                .reference_drc
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::StarvedThermal { .. }))
                .count();
            let k_drc = cli
                .run_drc(&rfx.path)
                .unwrap_or_else(|e| panic!("kicad-cli DRC failed for {}: {e}", rfx.id));
            let kicad_starved = k_drc
                .violations
                .iter()
                .filter(|v| v.kind == "starved_thermal")
                .count();
            assert_eq!(
                rust_starved, kicad_starved,
                "{}: pcb-drc StarvedThermal count ({rust_starved}) != kicad-cli starved_thermal count ({kicad_starved})",
                rfx.id
            );
        });
    });
}

#[test]
fn kicad_cli_local_pad_clearance_real_fixtures_parity() {
    let fixtures = load_kicad_fixtures(&default_fixtures_dir()).expect("load fixtures/kicad");
    let local_clr_fixtures: Vec<_> = fixtures
        .into_iter()
        .filter(|f| f.board.pads.iter().any(|p| p.clearance.is_some()))
        .collect();
    assert_eq!(
        local_clr_fixtures.len(),
        9,
        "expected exactly 9 real fixtures with local pad clearances, got: {:?}",
        local_clr_fixtures.iter().map(|f| &f.id).collect::<Vec<_>>()
    );

    // KiCad-free check: all 8 real boards load their positive local pad clearances and pass
    // pcb-drc cleanly on every locally overridden pad.
    for rfx in &local_clr_fixtures {
        let overridden_names: HashSet<&str> = rfx
            .board
            .pads
            .iter()
            .filter(|p| p.clearance.is_some())
            .map(|p| p.name.as_str())
            .collect();
        assert!(!overridden_names.is_empty());
        let overridden_drc_errs: Vec<_> = rfx
            .reference_drc
            .violations
            .iter()
            .filter(|v| match &v.kind {
                ViolationKind::Clearance { item_a, item_b, .. }
                | ViolationKind::HoleClearance { item_a, item_b, .. } => {
                    overridden_names.iter().any(|name| {
                        let tag = format!("pad({name})");
                        item_a == &tag || item_b == &tag
                    })
                }
                _ => false,
            })
            .collect();
        assert!(
            overridden_drc_errs.is_empty(),
            "{}: reference pcb-drc reported clearance errors on locally overridden pads: {:?}",
            rfx.id,
            overridden_drc_errs
        );
    }

    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    // kicad-cli 10.0.1 parity across all 8 real boards with local pad clearances.
    with_thread_pool(None, || {
        local_clr_fixtures.par_iter().for_each(|rfx| {
            let k_drc = cli
                .run_drc(&rfx.path)
                .unwrap_or_else(|e| panic!("kicad-cli DRC failed for {}: {e}", rfx.id));
            let kicad_clr_errors: Vec<_> = k_drc
                .violations
                .iter()
                .filter(|v| v.severity == "error" && v.kind == "clearance")
                .collect();
            let rust_clr_errors: Vec<_> = rfx
                .reference_drc
                .violations
                .iter()
                .filter(|v| {
                    v.severity == Severity::Error
                        && matches!(v.kind, ViolationKind::Clearance { .. })
                })
                .collect();
            assert_eq!(
                rust_clr_errors.len(),
                kicad_clr_errors.len(),
                "{}: pcb-drc Clearance error count ({}) != kicad-cli clearance error count ({})\nRUST: {:?}\nKICAD:\n{}",
                rfx.id,
                rust_clr_errors.len(),
                kicad_clr_errors.len(),
                rust_clr_errors,
                k_drc.summary()
            );
        });
    });
}

#[test]
fn via_in_pad_thermal_and_tenting_kicad_free_vp001_and_roundtrip() {
    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "via_in_pad_thermal_and_tenting",
    )
    .expect("via_in_pad_thermal_and_tenting fixture should load");

    assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
    assert_eq!(fx.board.rules.via_in_pad, ViaInPadPolicy::ThermalPadsOnly);
    assert_eq!(
        fx.board.rules.via_protection,
        ViaProtection {
            tented_front: true,
            tented_back: true,
            filled: false,
            capped: false,
        }
    );

    // Verify exposed thermal pad classification: U_QFN.EP (explicit heatsink) and U_DFN.5 (heuristic).
    let flags = fx.board.exposed_thermal_pad_flags();
    let mut thermal_names: Vec<&str> = fx
        .board
        .pads
        .iter()
        .zip(flags.iter())
        .filter_map(|(p, &is_t)| is_t.then_some(p.name.as_str()))
        .collect();
    thermal_names.sort_unstable();
    assert_eq!(thermal_names, vec!["U_DFN.5", "U_QFN.EP"]);

    let collect_vip = |board: &Board| -> (Vec<String>, Vec<String>) {
        let report = check_drc(board, &fx.reference);
        let mut errors = Vec::new();
        let mut warnings = Vec::new();
        for v in report.violations {
            match v.kind {
                ViolationKind::ViaInPad { pad, reason, .. } => match (v.severity, reason) {
                    (Severity::Error, ViaInPadReason::PolicyDisallowed) => errors.push(pad),
                    (Severity::Warning, ViaInPadReason::SolderWickingRisk) => warnings.push(pad),
                    other => panic!("unexpected ViaInPad severity/reason: {other:?}"),
                },
                other => panic!("unexpected non-ViaInPad violation: {other:?}"),
            }
        }
        errors.sort();
        warnings.sort();
        (errors, warnings)
    };

    // 1. Disallow: all 5 via-in-pad sites fail as PolicyDisallowed errors.
    let mut b_disallow = fx.board.clone();
    b_disallow.rules.via_in_pad = ViaInPadPolicy::Disallow;
    let (errs, warns) = collect_vip(&b_disallow);
    assert_eq!(
        errs,
        vec!["U_DFN.5", "U_QFN.1", "U_QFN.2", "U_QFN.3", "U_QFN.EP"]
    );
    assert!(warns.is_empty());

    // 2. ThermalPadsOnly (default): Exposed Thermal Pads pass; 3 regular SMD pads fail.
    let (errs, warns) = collect_vip(&fx.board);
    assert_eq!(errs, vec!["U_QFN.1", "U_QFN.2", "U_QFN.3"]);
    assert!(warns.is_empty());

    // 3. AllowFilledAndCapped: Exposed Thermal Pads + IPC-4761 VII filled+capped U_QFN.1 pass; U_QFN.2/3 fail.
    let mut b_fc = fx.board.clone();
    b_fc.rules.via_in_pad = ViaInPadPolicy::AllowFilledAndCapped;
    let (errs, warns) = collect_vip(&b_fc);
    assert_eq!(errs, vec!["U_QFN.2", "U_QFN.3"]);
    assert!(warns.is_empty());

    // 4. AllowAll: 0 errors, 2 VP-001 SolderWickingRisk warnings (U_QFN.2 open-mask, U_QFN.3 untented).
    let mut b_all = fx.board.clone();
    b_all.rules.via_in_pad = ViaInPadPolicy::AllowAll;
    let (errs, warns) = collect_vip(&b_all);
    assert!(errs.is_empty());
    assert_eq!(warns, vec!["U_QFN.2", "U_QFN.3"]);

    // 5. Round-trip export preserves 0 nm coordinates and per-via protection overrides.
    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let pro_src = fs::read_to_string(fx.pro_path.as_ref().unwrap()).expect("read .kicad_pro");
    let exported = export_kicad_pcb_str(
        &source,
        &fx.board,
        &fx.reference,
        &fx.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export via_in_pad_thermal_and_tenting");
    let reloaded = parse_kicad_pcb_str(&exported, Some(&pro_src), &KicadLoadOptions::default())
        .expect("re-import exported via_in_pad_thermal_and_tenting");
    assert_zero_nm_drift(&fx.reference, &reloaded.reference);
    assert_eq!(
        reloaded
            .reference
            .vias
            .iter()
            .filter(|v| v.protection.is_some())
            .count(),
        2
    );
}

#[test]
fn kicad_cli_via_in_pad_thermal_and_tenting_parity_and_export() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "via_in_pad_thermal_and_tenting",
    )
    .expect("via_in_pad_thermal_and_tenting fixture should load");

    // 1. Untouched source fixture passes kicad-cli DRC + Gerber/drill checks cleanly.
    let src_verify = cli
        .verify_board(&fx.pcb_path)
        .expect("verify untouched via_in_pad_thermal_and_tenting");
    assert!(
        src_verify.is_clean(),
        "untouched via_in_pad_thermal_and_tenting must be clean:\n{}",
        src_verify.drc.summary()
    );

    // 2. Surgical round-trip export (preserving per-via tenting/filling/capping overrides) passes kicad-cli.
    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let exp_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &fx.reference,
        &fx.metadata,
        "via_in_pad_thermal_and_tenting (reference)",
    );
    assert!(
        exp_verify.is_clean(),
        "exported via_in_pad_thermal_and_tenting must be clean:\n{}",
        exp_verify.drc.summary()
    );
}

#[test]
fn emc_reference_plane_splits_kicad_free_void_and_split_diagnostics() {
    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "emc_reference_plane_splits",
    )
    .expect("emc_reference_plane_splits fixture should load");

    assert_eq!(fx.board.layer_count(), 4);
    let pour = fill_zones(&fx.board, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones on emc_reference_plane_splits");
    let poured_sol = RoutingSolution {
        tracks: fx.reference.tracks.clone(),
        vias: fx.reference.vias.clone(),
        zones: pour.zones,
    };

    let drc = check_drc(&fx.board, &poured_sol);
    assert!(
        drc.is_clean(),
        "emc_reference_plane_splits must have 0 hard DRC errors: {:?}",
        drc.violations
    );
    assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);

    let net_id_by_name = |name: &str| -> NetId {
        fx.board
            .nets
            .iter()
            .find(|n| n.name == name)
            .unwrap_or_else(|| panic!("missing net {name}"))
            .id
    };
    let gnd = net_id_by_name("GND");
    let vcc = net_id_by_name("VCC");
    let sig_void = net_id_by_name("SIG_VOID");
    let sig_split = net_id_by_name("SIG_SPLIT");
    let f_cu = fx.board.layers[0].id;
    let in1_cu = fx.board.layers[1].id;

    let voids: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
        .collect();
    assert_eq!(
        voids.len(),
        1,
        "expected exactly 1 ReferencePlaneVoid (on SIG_VOID): {:?}",
        drc.violations
    );
    assert_eq!(voids[0].severity, Severity::Warning);
    assert!(
        matches!(
            &voids[0].kind,
            ViolationKind::ReferencePlaneVoid {
                layer,
                reference_layer,
                net,
                ..
            } if *layer == f_cu && *reference_layer == in1_cu && *net == sig_void
        ),
        "unexpected ReferencePlaneVoid kind: {:?}",
        voids[0].kind
    );
    assert!(
        (voids[0].location.x.0 - Nm::from_mm(11.0).0).abs() <= 1_000_000
            && (voids[0].location.y.0 - Nm::from_mm(25.0).0).abs() <= 1_000,
        "expected ReferencePlaneVoid midpoint near (11, 25) mm, got {:?}",
        voids[0].location
    );

    let splits: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneSplitCrossing { .. }))
        .collect();
    assert_eq!(
        splits.len(),
        1,
        "expected exactly 1 ReferencePlaneSplitCrossing (on SIG_SPLIT): {:?}",
        drc.violations
    );
    assert_eq!(splits[0].severity, Severity::Warning);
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
            } if *layer == f_cu
                && *reference_layer == in1_cu
                && *net == sig_split
                && ((*ref_net_a == gnd && *ref_net_b == vcc)
                    || (*ref_net_a == vcc && *ref_net_b == gnd))
        ),
        "unexpected ReferencePlaneSplitCrossing kind: {:?}",
        splits[0].kind
    );
    assert!(
        (splits[0].location.x.0 - Nm::from_mm(25.0).0).abs() <= 1_000_000
            && (splits[0].location.y.0 - Nm::from_mm(15.0).0).abs() <= 1_000,
        "expected ReferencePlaneSplitCrossing near (25, 15) mm, got {:?}",
        splits[0].location
    );

    assert_eq!(drc.warning_count(), 2);
    assert_eq!(drc.metrics.drc_warnings, 2);
}

#[test]
fn kicad_cli_emc_reference_plane_splits_valid_board_and_fab_exports() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "emc_reference_plane_splits",
    )
    .expect("emc_reference_plane_splits fixture should load");

    let verify = cli
        .verify_board(&fx.pcb_path)
        .expect("kicad-cli verify on emc_reference_plane_splits");
    assert!(
        verify.is_clean(),
        "emc_reference_plane_splits must pass kicad-cli DRC + Gerber/drill cleanly:\n{}",
        verify.drc.summary()
    );
}

#[test]
fn unused_layers_and_microvias_kicad_free_roundtrip_and_pour_drc() {
    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "unused_layers_and_microvias",
    )
    .expect("unused_layers_and_microvias fixture should load");

    assert!(fx.board.rules.allow_microvias);
    assert_eq!(
        fx.board.rules.min_microvia_diameter,
        Some(Nm::from_mm(0.20))
    );
    assert_eq!(fx.board.rules.min_microvia_drill, Some(Nm::from_mm(0.10)));

    // J1 THT pad has remove_unused_layers=true, keep_end_layers=true; unconnected In1.Cu/In2.Cu stripped.
    let j1 = fx
        .board
        .pads
        .iter()
        .find(|p| p.name == "J1.1")
        .expect("J1.1 pad");
    assert!(j1.remove_unused_layers);
    assert!(j1.keep_end_layers);
    assert_eq!(
        j1.layers,
        pcb_core::LayerSet::Some(vec![LayerId(0), LayerId(3)])
    );

    // /SIG_VIA via has remove_unused_layers=true, keep_end_layers=true, flashed only on F.Cu & B.Cu.
    let sig_via_net = fx
        .board
        .nets
        .iter()
        .find(|n| n.name == "/SIG_VIA")
        .expect("/SIG_VIA net")
        .id;
    let sig_via = fx
        .reference
        .vias
        .iter()
        .find(|v| v.net == sig_via_net)
        .expect("/SIG_VIA via");
    assert_eq!(sig_via.kind, pcb_core::ViaKind::Standard);
    assert!(sig_via.remove_unused_layers);
    assert!(sig_via.keep_end_layers);
    assert_eq!(
        sig_via.flashed_layers,
        Some(pcb_core::LayerSet::Some(vec![LayerId(0), LayerId(3)]))
    );

    // /MICRO via is ViaKind::Micro spanning F.Cu..=In1.Cu.
    let micro_net = fx
        .board
        .nets
        .iter()
        .find(|n| n.name == "/MICRO")
        .expect("/MICRO net")
        .id;
    let micro_via = fx
        .reference
        .vias
        .iter()
        .find(|v| v.net == micro_net)
        .expect("/MICRO via");
    assert_eq!(micro_via.kind, pcb_core::ViaKind::Micro);
    assert_eq!(
        (micro_via.start_layer, micro_via.end_layer),
        (LayerId(0), LayerId(1))
    );

    // Reference routing + in-repo copper pour on In2.Cu passes pcb-drc cleanly.
    assert!(
        fx.reference_drc.is_clean(),
        "reference routing must pass pcb-drc cleanly: {:?}",
        fx.reference_drc.violations
    );
    let pour = fill_zones(&fx.board, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones on unused_layers_and_microvias");
    let poured_sol = RoutingSolution {
        tracks: fx.reference.tracks.clone(),
        vias: fx.reference.vias.clone(),
        zones: pour.zones,
    };
    let poured_drc = check_drc(&fx.board, &poured_sol);
    assert!(
        poured_drc.is_clean(),
        "poured unused_layers_and_microvias must pass pcb-drc cleanly: {:?}",
        poured_drc.violations
    );

    // Surgical round-trip export preserves microvia, remove_unused_layers/keep_end_layers, and 0 nm coords.
    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let pro_src = fs::read_to_string(fx.pro_path.as_ref().expect("sibling .kicad_pro"))
        .expect("read source .kicad_pro");
    let exported = export_kicad_pcb_str(
        &source,
        &fx.board,
        &fx.reference,
        &fx.metadata,
        &KicadExportOptions::default(),
    )
    .expect("export should succeed");
    assert!(exported.contains("(via micro (at "));
    assert!(exported.contains("(remove_unused_layers yes) (keep_end_layers yes)"));

    let reloaded = parse_kicad_pcb_str(&exported, Some(&pro_src), &KicadLoadOptions::default())
        .expect("re-import exported .kicad_pcb");
    assert_eq!(reloaded.board.pads, fx.board.pads);
    assert_eq!(reloaded.reference.vias, fx.reference.vias);
    assert_zero_nm_drift(&fx.reference, &reloaded.reference);
}

#[test]
fn kicad_cli_unused_layers_and_microvias_parity() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "unused_layers_and_microvias",
    )
    .expect("unused_layers_and_microvias fixture should load");
    let source = fs::read_to_string(&fx.pcb_path).expect("read source .kicad_pcb");
    let pro_src = fs::read_to_string(fx.pro_path.as_ref().expect("sibling .kicad_pro"))
        .expect("read source .kicad_pro");

    // 1. Clean reference board passes BOTH pcb-drc and kicad-cli 10.0.1 (--refill-zones).
    assert!(fx.reference_drc.is_clean());
    let src_verify = cli
        .verify_board(&fx.pcb_path)
        .expect("kicad-cli verify untouched unused_layers_and_microvias");
    assert!(
        src_verify.is_clean(),
        "untouched unused_layers_and_microvias must be kicad-cli clean:\n{}",
        src_verify.drc.summary()
    );

    // 2. Round-trip exported board passes kicad-cli 10.0.1 DRC + Gerber/drill smoke checks.
    let exp_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &fx.reference,
        &fx.metadata,
        "unused_layers_and_microvias (reference roundtrip)",
    );
    assert!(
        exp_verify.is_clean(),
        "exported unused_layers_and_microvias must be kicad-cli clean:\n{}",
        exp_verify.drc.summary()
    );

    // 3. Negative parity A: tightening /PASS_VIA track from 124.51 -> 124.49 violates
    //    min_hole_clearance (0.24 < 0.25) in BOTH pcb-drc and kicad-cli 10.0.1.
    let tight_via_src = source.replace("124.51", "124.49");
    assert_ne!(tight_via_src, source);
    let tight_loaded =
        parse_kicad_pcb_str(&tight_via_src, Some(&pro_src), &KicadLoadOptions::default())
            .expect("parse tight via board");
    let tight_rust_drc = check_drc(&tight_loaded.board, &tight_loaded.reference);
    assert!(
        tight_rust_drc
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::HoleClearance { .. })),
        "pcb-drc must flag HoleClearance on tight unflashed via barrel: {:?}",
        tight_rust_drc.violations
    );
    let stage_tight = tempfile::tempdir().expect("tempdir");
    let staged_tight =
        stage_exported_pcb(&fx.pcb_path, &tight_via_src, stage_tight.path()).expect("stage");
    let tight_kicad = cli.run_drc(&staged_tight).expect("kicad-cli tight DRC");
    assert!(
        tight_kicad
            .violations
            .iter()
            .any(|v| v.severity == "error" && v.kind == "hole_clearance"),
        "kicad-cli must flag hole_clearance on tight unflashed via barrel:\n{}",
        tight_kicad.summary()
    );

    // 4. Negative parity B: disabling (remove_unused_layers yes) -> (remove_unused_layers no) on J1
    //    causes a short on In1.Cu in BOTH pcb-drc (Clearance) and kicad-cli (shorting_items).
    let flashed_pad_src = source.replacen(
        "(remove_unused_layers yes)\n\t\t\t(keep_end_layers yes)",
        "(remove_unused_layers no)",
        1,
    );
    assert_ne!(flashed_pad_src, source);
    let flashed_loaded = parse_kicad_pcb_str(
        &flashed_pad_src,
        Some(&pro_src),
        &KicadLoadOptions::default(),
    )
    .expect("parse flashed pad board");
    let flashed_rust_drc = check_drc(&flashed_loaded.board, &flashed_loaded.reference);
    assert!(
        flashed_rust_drc
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::Clearance { .. })),
        "pcb-drc must flag Clearance when J1 inner layers are flashed: {:?}",
        flashed_rust_drc.violations
    );
    let stage_flashed = tempfile::tempdir().expect("tempdir");
    let staged_flashed =
        stage_exported_pcb(&fx.pcb_path, &flashed_pad_src, stage_flashed.path()).expect("stage");
    let flashed_kicad = cli.run_drc(&staged_flashed).expect("kicad-cli flashed DRC");
    assert!(
        flashed_kicad
            .violations
            .iter()
            .any(|v| v.severity == "error" && v.kind == "shorting_items"),
        "kicad-cli must flag shorting_items when J1 inner layers are flashed:\n{}",
        flashed_kicad.summary()
    );

    // 5. Negative parity C: shrinking microvia drill to 0.08 (< 0.10) triggers ViaGeometry in
    //    pcb-drc and microvia_drill_out_of_range in kicad-cli 10.0.1.
    let bad_micro_src = source.replace(
        "(via micro (at 135 108) (size 0.25) (drill 0.1)",
        "(via micro (at 135 108) (size 0.25) (drill 0.08)",
    );
    assert_ne!(bad_micro_src, source);
    let bad_micro_loaded =
        parse_kicad_pcb_str(&bad_micro_src, Some(&pro_src), &KicadLoadOptions::default())
            .expect("parse bad microvia board");
    let bad_micro_rust_drc = check_drc(&bad_micro_loaded.board, &bad_micro_loaded.reference);
    assert!(
        bad_micro_rust_drc
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::ViaGeometry { .. })),
        "pcb-drc must flag ViaGeometry on undersized microvia drill: {:?}",
        bad_micro_rust_drc.violations
    );
    let stage_micro = tempfile::tempdir().expect("tempdir");
    let staged_micro =
        stage_exported_pcb(&fx.pcb_path, &bad_micro_src, stage_micro.path()).expect("stage");
    let bad_micro_kicad = cli.run_drc(&staged_micro).expect("kicad-cli microvia DRC");
    assert!(
        bad_micro_kicad
            .violations
            .iter()
            .any(|v| v.severity == "error" && v.kind == "microvia_drill_out_of_range"),
        "kicad-cli must flag microvia_drill_out_of_range:\n{}",
        bad_micro_kicad.summary()
    );
}

#[test]
fn geometry_copper_graphics_kicad_free_import_pour_and_routers() {
    use pcb_core::CopperGraphicShape;

    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "geometry_copper_graphics",
    )
    .expect("geometry_copper_graphics fixture should load");

    assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
    assert!(
        fx.board
            .copper_graphics
            .iter()
            .any(|cg| matches!(cg.shape, CopperGraphicShape::Segment { .. })),
        "expected Segment copper graphics from open/unfilled *.Cu primitives"
    );
    assert!(
        fx.board
            .copper_graphics
            .iter()
            .any(|cg| matches!(cg.shape, CopperGraphicShape::Polygon(_))),
        "expected Polygon copper graphics from filled *.Cu primitives"
    );
    assert!(
        fx.warnings
            .iter()
            .any(|w| w.contains("copper text primitive")),
        "expected non-fatal copper text import warning, got: {:?}",
        fx.warnings
    );

    // 1. Reference tracks + pcb-pour fill must cut Anti-Pads around B.Cu copper graphics and pass DRC.
    let ref_pour = fill_zones(&fx.board, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones on geometry_copper_graphics");
    assert_eq!(ref_pour.zones.len(), 1);
    let total_holes: usize = ref_pour.zones[0]
        .polygons
        .iter()
        .map(|p| p.holes.len())
        .sum();
    assert!(
        total_holes >= 3,
        "expected >= 3 anti-pad holes in B.Cu GND pour for filled circle, unfilled circle, and unfilled poly; got {total_holes}"
    );
    let ref_sol = RoutingSolution {
        tracks: fx.reference.tracks.clone(),
        vias: fx.reference.vias.clone(),
        zones: ref_pour.zones,
    };
    let ref_drc = check_drc(&fx.board, &ref_sol);
    assert!(
        ref_drc.is_clean(),
        "reference + pour on geometry_copper_graphics must pass pcb-drc: {:?}",
        ref_drc.violations
    );

    // 2. GridRouter routes around F.Cu copper graphics + pour passes DRC cleanly.
    let grid_out = GridRouter::default()
        .route(&fx.board)
        .expect("GridRouter should route geometry_copper_graphics");
    let grid_pour = fill_zones(
        &fx.board,
        &grid_out.solution.tracks,
        &grid_out.solution.vias,
    )
    .expect("fill_zones after GridRouter");
    let grid_sol = RoutingSolution {
        tracks: grid_out.solution.tracks,
        vias: grid_out.solution.vias,
        zones: grid_pour.zones,
    };
    let grid_drc = check_drc(&fx.board, &grid_sol);
    assert!(
        grid_drc.is_clean(),
        "GridRouter + pour on geometry_copper_graphics must pass pcb-drc: {:?}",
        grid_drc.violations
    );

    // 3. ShapeRouter routes around F.Cu copper graphics + pour passes DRC cleanly.
    let shape_out = ShapeRouter::default()
        .route(&fx.board)
        .expect("ShapeRouter should route geometry_copper_graphics");
    let shape_pour = fill_zones(
        &fx.board,
        &shape_out.solution.tracks,
        &shape_out.solution.vias,
    )
    .expect("fill_zones after ShapeRouter");
    let shape_sol = RoutingSolution {
        tracks: shape_out.solution.tracks,
        vias: shape_out.solution.vias,
        zones: shape_pour.zones,
    };
    let shape_drc = check_drc(&fx.board, &shape_sol);
    assert!(
        shape_drc.is_clean(),
        "ShapeRouter + pour on geometry_copper_graphics must pass pcb-drc: {:?}",
        shape_drc.violations
    );
}

#[test]
fn kicad_cli_geometry_copper_graphics_parity() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "geometry_copper_graphics",
    )
    .expect("geometry_copper_graphics fixture should load");
    let source = fs::read_to_string(&fx.pcb_path).expect("read geometry_copper_graphics.kicad_pcb");

    // 1. Untouched fixture passes kicad-cli 10.0.1 cleanly (with --refill-zones).
    let src_verify = cli
        .verify_board(&fx.pcb_path)
        .expect("verify untouched geometry_copper_graphics");
    assert!(
        src_verify.is_clean(),
        "untouched geometry_copper_graphics must pass kicad-cli:\n{}",
        src_verify.drc.summary()
    );

    // 2. GridRouter routed export passes kicad-cli 10.0.1 cleanly.
    let grid_out = GridRouter::default()
        .route(&fx.board)
        .expect("GridRouter should route geometry_copper_graphics");
    let grid_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &grid_out.solution,
        &fx.metadata,
        "geometry_copper_graphics (GridRouter)",
    );
    assert!(
        grid_verify.is_clean(),
        "GridRouter export on geometry_copper_graphics must pass kicad-cli:\n{}",
        grid_verify.drc.summary()
    );

    // 3. ShapeRouter routed export passes kicad-cli 10.0.1 cleanly.
    let shape_out = ShapeRouter::default()
        .route(&fx.board)
        .expect("ShapeRouter should route geometry_copper_graphics");
    let shape_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &shape_out.solution,
        &fx.metadata,
        "geometry_copper_graphics (ShapeRouter)",
    );
    assert!(
        shape_verify.is_clean(),
        "ShapeRouter export on geometry_copper_graphics must pass kicad-cli:\n{}",
        shape_verify.drc.summary()
    );

    // 4. Negative parity: straight track cutting directly through F.Cu Copper Graphics fails
    //    BOTH pcb-drc AND kicad-cli 10.0.1 with clearance violations.
    let sig_net = fx
        .board
        .nets
        .iter()
        .find(|n| n.name == "/SIG1")
        .expect("expected /SIG1 net")
        .id;
    let bad_sol = RoutingSolution {
        tracks: vec![pcb_core::Track {
            net: sig_net,
            layer: LayerId::TOP,
            start: fx.metadata.coord_transform.from_kicad_mm((104.0, 109.0)),
            end: fx.metadata.coord_transform.from_kicad_mm((132.0, 109.0)),
            width: Nm::from_um(250),
        }],
        vias: vec![],
        zones: vec![],
    };
    let bad_rust_drc = check_drc(&fx.board, &bad_sol);
    assert!(
        bad_rust_drc
            .violations
            .iter()
            .any(|v| matches!(&v.kind, ViolationKind::Clearance { item_b, .. } if item_b.starts_with("copper_graphic#"))),
        "direct track crossing F.Cu copper graphics must fail pcb-drc: {:?}",
        bad_rust_drc.violations
    );
    let bad_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &bad_sol,
        &fx.metadata,
        "geometry_copper_graphics (violating track)",
    );
    assert!(
        !bad_verify.is_clean() && bad_verify.drc.error_count() > 0,
        "direct track crossing F.Cu copper graphics must fail kicad-cli DRC:\n{}",
        bad_verify.drc.summary()
    );
}

#[test]
fn geometry_slotted_and_offset_drc_pour_routers_and_kicad_cli_parity() {
    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "geometry_slotted_and_offset",
    )
    .expect("geometry_slotted_and_offset fixture should load");

    // 1. Verify parsed slotted drills, NPTH oval slots, and rotated copper offsets.
    let slotted_tht = fx
        .board
        .pads
        .iter()
        .filter(|p| !p.is_npth() && p.drill.is_some_and(|d| d.is_oval()))
        .count();
    let slotted_npth = fx
        .board
        .pads
        .iter()
        .filter(|p| p.is_npth_oval_slot())
        .count();
    let offset_pads = fx
        .board
        .pads
        .iter()
        .filter(|p| p.copper_offset != pcb_core::Point::ORIGIN)
        .count();
    assert_eq!(
        slotted_tht, 4,
        "expected 4 THT oval-drill pads (J1.1-3 + J2.3)"
    );
    assert_eq!(slotted_npth, 3, "expected 3 NPTH oval slots (M1.1-3)");
    assert_eq!(offset_pads, 3, "expected 3 offset pads (J2.1-3)");

    // 2. Reference routing passes pcb-drc cleanly, both unpoured and with B.Cu /GND pour filled.
    assert!(
        fx.reference_drc.is_clean(),
        "reference routing on geometry_slotted_and_offset must pass pcb-drc: {:?}",
        fx.reference_drc.violations
    );
    let poured = fill_zones(&fx.board, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones on geometry_slotted_and_offset should succeed");
    assert!(!poured.zones.is_empty(), "expected filled B.Cu /GND zone");
    let mut poured_sol = fx.reference.clone();
    poured_sol.zones = poured.zones;
    let poured_drc = check_drc(&fx.board, &poured_sol);
    assert!(
        poured_drc.is_clean(),
        "poured geometry_slotted_and_offset must pass pcb-drc cleanly (including NPTH oval slot edge_clearance): {:?}",
        poured_drc.violations
    );

    // 3. Both GridRouter and ShapeRouter route cleanly around NPTH oval slots and offset pads.
    let grid_out = GridRouter::default()
        .route(&fx.board)
        .expect("GridRouter should route geometry_slotted_and_offset");
    let grid_drc = check_drc(&fx.board, &grid_out.solution);
    assert!(
        grid_drc.is_clean(),
        "GridRouter output on geometry_slotted_and_offset must pass pcb-drc: {:?}",
        grid_drc.violations
    );

    let shape_out = ShapeRouter::default()
        .route(&fx.board)
        .expect("ShapeRouter should route geometry_slotted_and_offset");
    let shape_drc = check_drc(&fx.board, &shape_out.solution);
    assert!(
        shape_drc.is_clean(),
        "ShapeRouter output on geometry_slotted_and_offset must pass pcb-drc: {:?}",
        shape_drc.violations
    );

    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    // 4. kicad-cli 10.0.1 verification on untouched fixture, reference round-trip, GridRouter,
    //    and ShapeRouter exports.
    let src_verify = cli
        .verify_board(&fx.pcb_path)
        .expect("kicad-cli verify untouched geometry_slotted_and_offset");
    assert!(
        src_verify.is_clean(),
        "untouched geometry_slotted_and_offset failed kicad-cli:\n{}",
        src_verify.drc.summary()
    );

    let source = fs::read_to_string(&fx.pcb_path).expect("read geometry_slotted_and_offset");
    for (label, sol) in [
        ("geometry_slotted_and_offset (reference)", &fx.reference),
        (
            "geometry_slotted_and_offset (GridRouter)",
            &grid_out.solution,
        ),
        (
            "geometry_slotted_and_offset (ShapeRouter)",
            &shape_out.solution,
        ),
    ] {
        let verify = export_stage_and_verify(
            &cli,
            &fx.pcb_path,
            &source,
            &fx.board,
            sol,
            &fx.metadata,
            label,
        );
        assert!(
            verify.is_clean(),
            "{label} failed kicad-cli verification:\n{}",
            verify.drc.summary()
        );
    }
}

#[test]
fn envelope_follower_slotted_oval_pads_drc_and_kicad_cli_parity() {
    let fixtures =
        load_kicad_fixtures_filtered(&default_fixtures_dir(), &["envelope_follower".into()])
            .expect("load envelope_follower fixture");
    assert_eq!(fixtures.len(), 1);
    let fx = &fixtures[0];

    let oval_drill_count = fx
        .board
        .pads
        .iter()
        .filter(|p| p.drill.is_some_and(|d| d.is_oval()))
        .count();
    assert_eq!(
        oval_drill_count, 8,
        "envelope_follower must import all 8 slotted oval drill pads"
    );
    let non_via_in_pad_errors: Vec<_> = fx
        .reference_drc
        .violations
        .iter()
        .filter(|v| {
            v.severity == Severity::Error && !matches!(v.kind, ViolationKind::ViaInPad { .. })
        })
        .collect();
    assert!(
        non_via_in_pad_errors.is_empty(),
        "envelope_follower reference routing must have zero non-ViaInPad pcb-drc errors with slotted oval drills: {non_via_in_pad_errors:?}",
    );

    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let source = fs::read_to_string(&fx.path).expect("read envelope_follower.kicad_pcb");
    let src_drc = cli
        .run_drc(&fx.path)
        .expect("kicad-cli DRC on envelope_follower");
    let exp_verify = export_stage_and_verify(
        &cli,
        &fx.path,
        &source,
        &fx.board,
        &fx.reference,
        &fx.metadata,
        "envelope_follower (reference)",
    );
    assert!(
        exp_verify.drc.error_count() <= src_drc.error_count(),
        "envelope_follower round-trip introduced DRC errors: exported {} vs source {}\n{}",
        exp_verify.drc.error_count(),
        src_drc.error_count(),
        exp_verify.drc.summary()
    );
    assert!(
        exp_verify.gerber_file_count > 0 && exp_verify.drill_file_count > 0,
        "envelope_follower must produce non-empty Gerber and drill exports"
    );
}

#[test]
fn geometry_padstack_microvia_custom_drc_pour_routers_and_kicad_cli_parity() {
    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "geometry_padstack_microvia_custom",
    )
    .expect("geometry_padstack_microvia_custom fixture should load");

    // 1. Verify parsed unused-layer removal, microvia, trapezoid, and custom pads.
    let j1 = fx
        .board
        .pads
        .iter()
        .find(|p| p.name == "J1.1")
        .expect("expected J1.1 THT pad");
    assert!(j1.remove_unused_layers);
    assert!(j1.keep_end_layers);
    assert!(
        !j1.layers.contains(LayerId(1)),
        "In1.Cu must be stripped from J1.1"
    );

    assert!(
        fx.reference
            .vias
            .iter()
            .any(|v| v.kind == pcb_core::ViaKind::Micro),
        "expected parsed ViaKind::Micro"
    );

    let pad = |name: &str| {
        fx.board
            .pads
            .iter()
            .find(|p| p.name == name)
            .unwrap_or_else(|| panic!("expected pad {name}"))
    };
    assert!(matches!(pad("U1.1").shape, pcb_core::PadShape::Polygons(ref ps) if ps.len() == 1));
    assert!(matches!(pad("U1.2").shape, pcb_core::PadShape::Polygons(ref ps) if ps.len() == 1));
    assert!(matches!(pad("U1.3").shape, pcb_core::PadShape::Polygons(ref ps) if ps.len() == 3));
    assert!(matches!(pad("U1.4").shape, pcb_core::PadShape::Polygons(ref ps) if ps.len() == 1));

    // 2. Fill F.Cu /GND zone on reference routing -> cuts polygonal Anti-Pads and connects
    //    thermally to U1.3 (outline custom pad) and TP8, passing pcb-drc cleanly.
    let poured = fill_zones(&fx.board, &fx.reference.tracks, &fx.reference.vias)
        .expect("fill_zones on geometry_padstack_microvia_custom should succeed");
    assert!(!poured.zones.is_empty(), "expected filled F.Cu /GND zone");
    assert!(
        poured.starved_thermals.is_empty(),
        "polygonal custom pad U1.3 thermal relief must not be starved: {:?}",
        poured.starved_thermals
    );
    let mut poured_sol = fx.reference.clone();
    poured_sol.zones = poured.zones;
    let poured_drc = check_drc(&fx.board, &poured_sol);
    assert!(
        poured_drc.is_clean(),
        "poured geometry_padstack_microvia_custom must pass pcb-drc cleanly: {:?}",
        poured_drc.violations
    );

    // 3. Both GridRouter and ShapeRouter route cleanly around polygonal trapezoid/custom pads.
    let grid_out = GridRouter::default()
        .route(&fx.board)
        .expect("GridRouter should route geometry_padstack_microvia_custom");
    let grid_drc = check_drc(&fx.board, &grid_out.solution);
    assert!(
        grid_drc.is_clean(),
        "GridRouter output on geometry_padstack_microvia_custom must pass pcb-drc: {:?}",
        grid_drc.violations
    );

    let shape_out = ShapeRouter::default()
        .route(&fx.board)
        .expect("ShapeRouter should route geometry_padstack_microvia_custom");
    let shape_drc = check_drc(&fx.board, &shape_out.solution);
    assert!(
        shape_drc.is_clean(),
        "ShapeRouter output on geometry_padstack_microvia_custom must pass pcb-drc: {:?}",
        shape_drc.violations
    );

    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    // 4. kicad-cli 10.0.1 verification on untouched fixture, reference round-trip, GridRouter,
    //    and ShapeRouter exports.
    let src_verify = cli
        .verify_board(&fx.pcb_path)
        .expect("kicad-cli verify untouched geometry_padstack_microvia_custom");
    assert!(
        src_verify.is_clean(),
        "untouched geometry_padstack_microvia_custom failed kicad-cli:\n{}",
        src_verify.drc.summary()
    );

    let source = fs::read_to_string(&fx.pcb_path).expect("read geometry_padstack_microvia_custom");
    for (label, sol) in [
        (
            "geometry_padstack_microvia_custom (reference)",
            &fx.reference,
        ),
        (
            "geometry_padstack_microvia_custom (GridRouter)",
            &grid_out.solution,
        ),
        (
            "geometry_padstack_microvia_custom (ShapeRouter)",
            &shape_out.solution,
        ),
    ] {
        let verify = export_stage_and_verify(
            &cli,
            &fx.pcb_path,
            &source,
            &fx.board,
            sol,
            &fx.metadata,
            label,
        );
        assert!(
            verify.is_clean(),
            "{label} failed kicad-cli verification:\n{}",
            verify.drc.summary()
        );
    }

    // 5. Negative parity: a foreign track placed outside U1.4's 1.2x1.2 anchor rect
    //    (x in [143.4, 144.6]) but 0.05 mm from its extended custom primitive arm
    //    (y = 120.6, track centerline y = 120.75, half-width = 0.10 -> 0.05 mm < 0.20 mm)
    //    fails BOTH pcb-drc AND kicad-cli 10.0.1 with clearance errors.
    let trap_net = fx
        .board
        .nets
        .iter()
        .find(|n| n.name == "/SIG_TRAP")
        .expect("expected /SIG_TRAP net")
        .id;
    let mut bad_sol = poured_sol.clone();
    bad_sol.tracks.push(pcb_core::Track {
        net: trap_net,
        layer: LayerId::TOP,
        start: fx.metadata.coord_transform.from_kicad_mm((145.8, 120.75)),
        end: fx.metadata.coord_transform.from_kicad_mm((146.1, 120.75)),
        width: Nm::from_um(200),
    });
    let bad_rust_drc = check_drc(&fx.board, &bad_sol);
    assert!(
        bad_rust_drc
            .violations
            .iter()
            .any(|v| matches!(v.kind, ViolationKind::Clearance { .. })),
        "track violating custom pad primitive arm must fail pcb-drc: {:?}",
        bad_rust_drc.violations
    );
    let bad_verify = export_stage_and_verify(
        &cli,
        &fx.pcb_path,
        &source,
        &fx.board,
        &bad_sol,
        &fx.metadata,
        "geometry_padstack_microvia_custom (custom primitive violation)",
    );
    assert!(
        !bad_verify.is_clean() && bad_verify.drc.error_count() > 0,
        "track violating custom pad primitive arm must fail kicad-cli DRC:\n{}",
        bad_verify.drc.summary()
    );
}

#[test]
fn dfm_dangling_and_sliver_kicad_free_diagnostics() {
    let fx =
        load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "dfm_dangling_and_sliver")
            .expect("dfm_dangling_and_sliver fixture should load");

    let drc = check_drc(&fx.board, &fx.reference);
    assert!(
        drc.is_clean(),
        "dfm_dangling_and_sliver must have 0 hard DRC errors: {:?}",
        drc.violations
    );
    assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);

    let net_id_by_name = |name: &str| -> NetId {
        fx.board
            .nets
            .iter()
            .find(|n| n.name == name)
            .unwrap_or_else(|| panic!("missing net {name}"))
            .id
    };
    let free_net = net_id_by_name("/FREE_TRK");
    let stub_net = net_id_by_name("/STUB_TRK");
    let via_one_net = net_id_by_name("/VIA_ONE");
    let via_zero_net = net_id_by_name("/VIA_ZERO");

    let track_dangling: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::TrackDangling { .. }))
        .collect();
    assert_eq!(
        track_dangling.len(),
        2,
        "expected exactly 2 TrackDangling warnings (/FREE_TRK + /STUB_TRK): {:?}",
        drc.violations
    );
    assert!(
        track_dangling
            .iter()
            .all(|v| v.severity == Severity::Warning)
    );
    assert!(track_dangling.iter().any(|v| {
        matches!(v.kind, ViolationKind::TrackDangling { net, .. } if net == free_net)
    }));
    assert!(track_dangling.iter().any(|v| {
        matches!(v.kind, ViolationKind::TrackDangling { net, .. } if net == stub_net)
    }));

    let via_dangling: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ViaDangling { .. }))
        .collect();
    assert_eq!(
        via_dangling.len(),
        2,
        "expected exactly 2 ViaDangling warnings (/VIA_ONE + /VIA_ZERO): {:?}",
        drc.violations
    );
    assert!(via_dangling.iter().all(|v| v.severity == Severity::Warning));
    assert!(via_dangling.iter().any(|v| {
        matches!(
            v.kind,
            ViolationKind::ViaDangling {
                net,
                connected_layers: 1,
                ..
            } if net == via_one_net
        )
    }));
    assert!(via_dangling.iter().any(|v| {
        matches!(
            v.kind,
            ViolationKind::ViaDangling {
                net,
                connected_layers: 0,
                ..
            } if net == via_zero_net
        )
    }));

    let slivers: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
        .collect();
    assert_eq!(
        slivers.len(),
        1,
        "expected exactly 1 CopperSliver warning (15° wedge on F.Cu): {:?}",
        drc.violations
    );
    assert_eq!(slivers[0].severity, Severity::Warning);
    assert!(matches!(
        slivers[0].kind,
        ViolationKind::CopperSliver {
            layer,
            angle_mdeg,
            chord_nm,
        } if layer == LayerId::TOP && angle_mdeg < 20_000 && chord_nm > 80_000
    ));

    assert_eq!(drc.warning_count(), 5);
    assert_eq!(drc.metrics.drc_warnings, 5);
}

#[test]
fn kicad_cli_dfm_dangling_and_sliver_parity() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx =
        load_synthetic_kicad_fixture(&default_synthetic_fixtures_dir(), "dfm_dangling_and_sliver")
            .expect("dfm_dangling_and_sliver fixture should load");

    let rust_drc = check_drc(&fx.board, &fx.reference);
    assert!(
        rust_drc.is_clean(),
        "rust DRC must report 0 hard errors: {:?}",
        rust_drc.violations
    );

    let kicad_drc = cli
        .run_drc(&fx.pcb_path)
        .expect("kicad-cli DRC on dfm_dangling_and_sliver");
    assert!(
        kicad_drc.is_clean(),
        "kicad-cli DRC must report 0 hard errors and 0 unconnected items:\n{}",
        kicad_drc.summary()
    );

    let kicad_count =
        |kind: &str| -> usize { kicad_drc.warnings().filter(|w| w.kind == kind).count() };
    let rust_track_dangling = rust_drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::TrackDangling { .. }))
        .count();
    let rust_via_dangling = rust_drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::ViaDangling { .. }))
        .count();
    let rust_copper_sliver = rust_drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::CopperSliver { .. }))
        .count();

    assert_eq!(
        rust_track_dangling,
        kicad_count("track_dangling"),
        "track_dangling count mismatch vs kicad-cli 10.0.1"
    );
    assert_eq!(
        rust_via_dangling,
        kicad_count("via_dangling"),
        "via_dangling count mismatch vs kicad-cli 10.0.1"
    );
    assert_eq!(
        rust_copper_sliver,
        kicad_count("copper_sliver"),
        "copper_sliver count mismatch vs kicad-cli 10.0.1"
    );
    assert_eq!(rust_track_dangling, 2);
    assert_eq!(rust_via_dangling, 2);
    assert_eq!(rust_copper_sliver, 1);
}

#[test]
fn synthetic_fixtures_inventory_covers_all_nine_canonical_fixtures() {
    const CANONICAL_SYNTHETIC_FIXTURES: [&str; 9] = [
        "roundtrip_sch_parity",
        "rules_netclass_vias",
        "geometry_slotted_and_offset",
        "geometry_copper_graphics",
        "geometry_padstack_microvia_custom",
        "thermal_starved_spokes",
        "via_in_pad_thermal_and_tenting",
        "dfm_dangling_and_sliver",
        "emc_reference_plane_splits",
    ];

    let synthetic_dir = default_synthetic_fixtures_dir();
    let discovered = discover_synthetic_kicad_fixtures(&synthetic_dir)
        .expect("discover_synthetic_kicad_fixtures should succeed");
    let discovered_ids: HashSet<&str> = discovered.iter().map(|p| p.name.as_str()).collect();

    for expected in CANONICAL_SYNTHETIC_FIXTURES {
        assert!(
            discovered_ids.contains(expected),
            "missing canonical synthetic fixture '{expected}' in {}",
            synthetic_dir.display()
        );
        let fx = load_synthetic_kicad_fixture(&synthetic_dir, expected)
            .unwrap_or_else(|e| panic!("failed to load synthetic fixture '{expected}': {e}"));
        assert_eq!(fx.name, expected);
    }
}

#[test]
fn kicad_cli_all_ten_real_fixtures_routed_poured_parity_and_fab_exports() {
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fixtures = load_kicad_fixtures(&default_fixtures_dir()).expect("load fixtures/kicad");
    assert_eq!(
        fixtures.len(),
        11,
        "expected all 11 real KiCad fixtures in {}",
        default_fixtures_dir().display()
    );
    let passing_fixtures: Vec<_> = fixtures
        .into_iter()
        .filter(|fx| fx.expectation.expect_pass)
        .collect();

    let failures: Vec<String> = with_thread_pool(None, || {
        passing_fixtures
            .par_iter()
            .flat_map_iter(|fx| {
                let source = fs::read_to_string(&fx.path)
                    .unwrap_or_else(|e| panic!("failed to read {}: {e}", fx.path.display()));
                let src_drc = cli
                    .run_drc(&fx.path)
                    .unwrap_or_else(|e| panic!("source DRC failed for {}: {e}", fx.id));

                let engines: [(&str, Box<dyn Router + Send + Sync>); 2] = [
                    (
                        "grid-pathfinder",
                        Box::new(PourPipeline::new(GridRouter::default())),
                    ),
                    (
                        "shape-pathfinder",
                        Box::new(PourPipeline::new(ShapeRouter::default())),
                    ),
                ];

                let mut board_failures = Vec::new();
                for (engine_name, router) in &engines {
                    let label = format!("{} ({engine_name})", fx.id);
                    let routed = match router.route(&fx.board) {
                        Ok(r) => r,
                        Err(e) => {
                            board_failures.push(format!("{label}: routing+pour failed: {e}"));
                            continue;
                        }
                    };
                    let rust_drc = check_drc(&fx.board, &routed.solution);
                    if !rust_drc.is_clean() {
                        board_failures.push(format!(
                            "{label}: routed+poured output failed pcb-drc: {:?}",
                            rust_drc.violations
                        ));
                        continue;
                    }

                    let exported = export_kicad_pcb_str(
                        &source,
                        &fx.board,
                        &routed.solution,
                        &fx.metadata,
                        &KicadExportOptions::default(),
                    )
                    .unwrap_or_else(|e| panic!("{label}: surgical export failed: {e}"));
                    let reloaded =
                        parse_kicad_pcb_str(&exported, None, &KicadLoadOptions::default())
                            .unwrap_or_else(|e| panic!("{label}: re-import failed: {e}"));
                    assert_zero_nm_drift(&routed.solution, &reloaded.reference);

                    let stage_dir = tempfile::tempdir().expect("tempdir for staged export");
                    let staged_pcb = stage_exported_pcb(&fx.path, &exported, stage_dir.path())
                        .unwrap_or_else(|e| panic!("{label}: staging failed: {e}"));
                    let verify = cli
                        .verify_board(&staged_pcb)
                        .unwrap_or_else(|e| panic!("{label}: kicad-cli verify failed: {e}"));

                    assert!(
                        !verify.drc.schematic_parity_checked,
                        "{label}: real-board fixture without .kicad_sch must report schematic_parity_checked=false"
                    );
                    let mut src_by_kind: std::collections::BTreeMap<&str, usize> =
                        std::collections::BTreeMap::new();
                    for v in src_drc.errors() {
                        *src_by_kind.entry(v.kind.as_str()).or_insert(0) += 1;
                    }
                    let mut verify_by_kind: std::collections::BTreeMap<&str, usize> =
                        std::collections::BTreeMap::new();
                    for v in verify.drc.errors() {
                        *verify_by_kind.entry(v.kind.as_str()).or_insert(0) += 1;
                    }
                    let regressed_kinds: Vec<String> = verify_by_kind
                        .iter()
                        .filter_map(|(&kind, &after)| {
                            let before = src_by_kind.get(kind).copied().unwrap_or(0);
                            (after > before).then(|| format!("{kind}: {after} > {before}"))
                        })
                        .collect();
                    if verify.drc.error_count() > src_drc.error_count()
                        || !regressed_kinds.is_empty()
                    {
                        board_failures.push(format!(
                            "{label}: new kicad-cli DRC errors (total {} vs {}, per-kind regressions: [{}]):\n{}",
                            verify.drc.error_count(),
                            src_drc.error_count(),
                            regressed_kinds.join(", "),
                            verify.drc.summary()
                        ));
                    }
                    if verify.drc.unconnected_items.len() > src_drc.unconnected_items.len() {
                        board_failures.push(format!(
                            "{label}: new unconnected items ({} > {}):\n{}",
                            verify.drc.unconnected_items.len(),
                            src_drc.unconnected_items.len(),
                            verify.drc.summary()
                        ));
                    }
                    if verify.gerber_file_count == 0 || verify.drill_file_count == 0 {
                        board_failures.push(format!(
                            "{label}: expected non-empty gerber ({}) and drill ({}) exports",
                            verify.gerber_file_count, verify.drill_file_count
                        ));
                    }
                }
                board_failures
            })
            .collect()
    });

    assert!(
        failures.is_empty(),
        "real-board routed+poured kicad-cli 10.0.1 parity failures ({} total):\n\n{}",
        failures.len(),
        failures.join("\n---\n")
    );
}
