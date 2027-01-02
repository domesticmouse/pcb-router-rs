mod common;

use std::collections::{BTreeMap, BTreeSet};
use std::fs;

use common::kicad_cli_or_skip;
use pcb_core::LayerSet;
use pcb_core::length::effective_net_length;
use pcb_drc::{Severity, ViolationKind, check_drc};
use pcb_harness::kicad_cli::stage_source_pcb;
use pcb_harness::{default_synthetic_fixtures_dir, load_synthetic_kicad_fixture};

fn net_id_by_name(board: &pcb_core::Board, name: &str) -> pcb_core::NetId {
    board
        .nets
        .iter()
        .find(|n| n.name == name)
        .unwrap_or_else(|| panic!("net '{name}' not found on board"))
        .id
}

#[test]
fn diff_pair_drc_violations_kicad_free_exact_drc_and_zero_warnings() {
    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "diff_pair_drc_violations",
    )
    .expect("diff_pair_drc_violations fixture should load");

    assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
    assert!(fx.dru_path.is_some(), "expected sibling .kicad_dru");
    assert!(
        fx.warnings.is_empty(),
        "expected zero parse warnings on diff_pair_drc_violations, got: {:?}",
        fx.warnings
    );

    let report = &fx.reference_drc;

    // 1. XT-001 exemption: 9 parallel differential pairs on F.Cu/B.Cu, 0 unrelated close parallel runs.
    assert_eq!(
        report.metrics.close_parallel_run_mm, 0.0,
        "XT-001 must exempt complementary differential-pair legs"
    );

    // 2. Verify zero unexpected geometric/connectivity violations.
    for v in &report.violations {
        assert!(
            matches!(
                v.kind,
                ViolationKind::DiffPairGapOutOfRange { .. }
                    | ViolationKind::DiffPairUncoupledLength { .. }
                    | ViolationKind::LengthOutOfRange { .. }
                    | ViolationKind::SkewOutOfRange { .. }
            ),
            "unexpected non-diff-pair/length/skew violation: {v:?}"
        );
    }

    // 3. DiffPairGapOutOfRange: exactly DP_GAP_MIN_FAIL (199_400 nm) and DP_GAP_MAX_FAIL (300_600 nm).
    let gap_pairs: Vec<(&str, Severity, i64)> = report
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::DiffPairGapOutOfRange {
                pair_name,
                actual_gap_nm,
                ..
            } => Some((pair_name.as_str(), v.severity, *actual_gap_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        gap_pairs.len(),
        2,
        "expected exactly 2 DiffPairGapOutOfRange violations, got: {gap_pairs:?}"
    );
    assert!(
        gap_pairs.iter().any(|(name, sev, gap)| {
            *name == "DP_GAP_MIN_FAIL_" && *sev == Severity::Error && (*gap - 199_400).abs() <= 1
        }),
        "missing DP_GAP_MIN_FAIL gap violation: {gap_pairs:?}"
    );
    assert!(
        gap_pairs.iter().any(|(name, sev, gap)| {
            *name == "DP_GAP_MAX_FAIL_" && *sev == Severity::Error && (*gap - 300_600).abs() <= 1
        }),
        "missing DP_GAP_MAX_FAIL gap violation: {gap_pairs:?}"
    );

    // 4. DiffPairUncoupledLength: exactly DP_COMBO_FAIL (not DP_COMBO_PASS).
    let uncoupled_pairs: Vec<(&str, Severity, i64)> = report
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::DiffPairUncoupledLength {
                pair_name,
                actual_uncoupled_nm,
                ..
            } => Some((pair_name.as_str(), v.severity, *actual_uncoupled_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        uncoupled_pairs.len(),
        1,
        "expected exactly 1 DiffPairUncoupledLength violation, got: {uncoupled_pairs:?}"
    );
    assert_eq!(uncoupled_pairs[0].0, "DP_COMBO_FAIL_");
    assert_eq!(uncoupled_pairs[0].1, Severity::Error);
    assert!(
        uncoupled_pairs[0].2 > 1_000_000,
        "expected uncoupled length > 1.0 mm, got {} nm",
        uncoupled_pairs[0].2
    );

    // 5. SkewOutOfRange: exactly DP_SKEW_FAIL_P (intra-pair 0.5 mm), GRP_A (1.2 mm), GRP_B (0.8 mm).
    let skew_nets: BTreeMap<&str, (Severity, bool, i64)> = report
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::SkewOutOfRange {
                net_name,
                pair_id,
                actual_skew_nm,
                ..
            } => Some((
                net_name.as_str(),
                (v.severity, pair_id.is_some(), *actual_skew_nm),
            )),
            _ => None,
        })
        .collect();
    assert_eq!(
        skew_nets.len(),
        3,
        "expected exactly 3 SkewOutOfRange violations, got: {skew_nets:?}"
    );
    assert_eq!(
        skew_nets.get("DP_SKEW_FAIL_P"),
        Some(&(Severity::Error, true, 500_000))
    );
    assert_eq!(
        skew_nets.get("GRP_A"),
        Some(&(Severity::Error, false, 1_200_000))
    );
    assert_eq!(
        skew_nets.get("GRP_B"),
        Some(&(Severity::Error, false, 800_000))
    );

    // 6. LengthOutOfRange: exactly LEN_WARN (Warning, 8.0 mm); LEN_IGN suppressed; LEN_2L_VIA passes.
    let len_viols: Vec<(&str, Severity, i64)> = report
        .violations
        .iter()
        .filter_map(|v| match &v.kind {
            ViolationKind::LengthOutOfRange {
                net_name,
                actual_length_nm,
                ..
            } => Some((net_name.as_str(), v.severity, *actual_length_nm)),
            _ => None,
        })
        .collect();
    assert_eq!(
        len_viols,
        vec![("LEN_WARN", Severity::Warning, 8_000_000)],
        "expected only LEN_WARN warning length violation"
    );
    assert_eq!(report.metrics.drc_warnings, 1);

    // 7. Board-conditional RouteMetrics populated accurately.
    let max_intra = report
        .metrics
        .max_intra_pair_skew_mm
        .expect("max_intra_pair_skew_mm must be Some");
    assert!(
        (max_intra - 0.5).abs() < 0.01,
        "expected max_intra_pair_skew_mm ~ 0.5 mm, got {max_intra}"
    );
    let max_group = report
        .metrics
        .max_group_skew_mm
        .expect("max_group_skew_mm must be Some");
    assert!(
        (max_group - 1.2).abs() < 1e-6,
        "expected max_group_skew_mm == 1.2 mm, got {max_group}"
    );
    assert!(
        report.metrics.min_diff_pair_coupling_pct.is_some(),
        "min_diff_pair_coupling_pct must be Some"
    );
}

#[test]
fn length_stackup_and_clipping_kicad_free_golden_lengths() {
    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "length_stackup_and_clipping",
    )
    .expect("length_stackup_and_clipping fixture should load");

    assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
    assert!(fx.dru_path.is_some(), "expected sibling .kicad_dru");
    assert!(
        fx.warnings.is_empty(),
        "expected zero parse warnings on length_stackup_and_clipping, got: {:?}",
        fx.warnings
    );

    // Golden effective_net_length values verified empirically against kicad-cli 10.0.9.
    let golden_height_on: &[(&str, f64, f64)] = &[
        ("STRAIGHT", 10.0000, 0.001),
        ("DIE_LEN", 12.0000, 0.001),
        ("VIA_THRU_4L", 11.5400, 0.001),
        ("VIA_THRU_INNER", 10.2525, 0.001),
        ("VIA_BLIND", 10.2525, 0.001),
        ("VIA_BURIED", 11.0350, 0.001),
        ("ARC_NET", 7.8512, 0.005),
        ("CLIP_PAD_ROT", 10.1269, 0.001),
        ("CLIP_VIA", 11.6214, 0.001),
        ("UNCLIPPED_EDGE", 9.5000, 0.001),
    ];

    for &(net_name, expected_mm, tol_mm) in golden_height_on {
        let nid = net_id_by_name(&fx.board, net_name);
        let actual_mm = effective_net_length(
            &fx.board,
            &fx.reference.tracks,
            &fx.reference.vias,
            &fx.reference.zones,
            nid,
            &LayerSet::All,
        )
        .0 as f64
            / 1e6;
        assert!(
            (actual_mm - expected_mm).abs() <= tol_mm,
            "height=true net '{net_name}': actual {actual_mm:.6} mm != expected {expected_mm:.6} mm (tol ±{tol_mm} mm)"
        );
    }

    // With use_height_for_length_calcs = false, via transition heights drop to 0.
    let mut board_no_height = fx.board.clone();
    board_no_height.rules.use_height_for_length_calcs = false;
    let golden_height_off: &[(&str, f64, f64)] = &[
        ("STRAIGHT", 10.0000, 0.001),
        ("DIE_LEN", 12.0000, 0.001),
        ("VIA_THRU_4L", 10.0000, 0.001),
        ("VIA_THRU_INNER", 10.0000, 0.001),
        ("VIA_BLIND", 10.0000, 0.001),
        ("VIA_BURIED", 10.0000, 0.001),
        ("ARC_NET", 7.8512, 0.005),
        ("CLIP_PAD_ROT", 10.1269, 0.001),
        ("CLIP_VIA", 10.0814, 0.001),
        ("UNCLIPPED_EDGE", 9.5000, 0.001),
    ];

    for &(net_name, expected_mm, tol_mm) in golden_height_off {
        let nid = net_id_by_name(&board_no_height, net_name);
        let actual_mm = effective_net_length(
            &board_no_height,
            &fx.reference.tracks,
            &fx.reference.vias,
            &fx.reference.zones,
            nid,
            &LayerSet::All,
        )
        .0 as f64
            / 1e6;
        assert!(
            (actual_mm - expected_mm).abs() <= tol_mm,
            "height=false net '{net_name}': actual {actual_mm:.6} mm != expected {expected_mm:.6} mm (tol ±{tol_mm} mm)"
        );
    }

    // Verify pcb-drc emits 10 LengthOutOfRange probe violations and 0 other errors.
    let drc = check_drc(&fx.board, &fx.reference);
    let len_count = drc
        .violations
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::LengthOutOfRange { .. }))
        .count();
    assert_eq!(len_count, 10);
    assert_eq!(drc.error_count(), 10);
}

#[test]
fn kicad_cli_diff_pair_drc_violations_parity() {
    let _ = common::export_stage_and_verify;
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "diff_pair_drc_violations",
    )
    .expect("diff_pair_drc_violations fixture should load");

    let kicad_drc = cli
        .run_drc(&fx.pcb_path)
        .expect("kicad-cli run_drc on diff_pair_drc_violations");
    assert!(
        kicad_drc.supports_within_diff_pairs(),
        "expected kicad-cli >= 9.0 for (within_diff_pairs) parity, got {}",
        kicad_drc.kicad_version
    );
    assert!(
        kicad_drc.unconnected_items.is_empty(),
        "expected 0 unconnected items in kicad-cli: {:?}",
        kicad_drc.unconnected_items
    );

    // Filter out footprint-library advisory warnings unrelated to DRC rules.
    let relevant: Vec<_> = kicad_drc
        .violations
        .iter()
        .filter(|v| v.kind != "lib_footprint_issues")
        .collect();

    // Every relevant violation must be one of our 4 diff-pair/length/skew types (0 clearance/edge errors).
    for v in &relevant {
        assert!(
            matches!(
                v.kind.as_str(),
                "diff_pair_gap_out_of_range"
                    | "diff_pair_uncoupled_length_too_long"
                    | "length_out_of_range"
                    | "skew_out_of_range"
            ),
            "unexpected kicad-cli violation: {v:?}"
        );
    }

    // Collect `(kind, severity, net_name)` for isolated-rule parity checks.
    // Permit, without requiring, KiCad 10's extra `diff_pair_gap_out_of_range` on combined
    // `dp_combo_pass` / `dp_combo_fail` rules (ADR 0025).
    let isolated: BTreeSet<(&str, &str, String)> = relevant
        .iter()
        .filter(|v| {
            !(v.kind == "diff_pair_gap_out_of_range"
                && (v.description.contains("dp_combo_pass")
                    || v.description.contains("dp_combo_fail")))
        })
        .map(|v| {
            let net = v
                .items
                .first()
                .and_then(|i| {
                    let s = i.description.find('[')? + 1;
                    let e = i.description[s..].find(']')?;
                    Some(i.description[s..s + e].to_string())
                })
                .unwrap_or_default();
            (v.kind.as_str(), v.severity.as_str(), net)
        })
        .collect();

    let expected: BTreeSet<(&str, &str, String)> = [
        (
            "diff_pair_gap_out_of_range",
            "error",
            "DP_GAP_MIN_FAIL_P".to_string(),
        ),
        (
            "diff_pair_gap_out_of_range",
            "error",
            "DP_GAP_MAX_FAIL_P".to_string(),
        ),
        (
            "diff_pair_uncoupled_length_too_long",
            "error",
            "DP_COMBO_FAIL_P".to_string(),
        ),
        ("skew_out_of_range", "error", "DP_SKEW_FAIL_P".to_string()),
        ("skew_out_of_range", "error", "GRP_A".to_string()),
        ("skew_out_of_range", "error", "GRP_B".to_string()),
        ("length_out_of_range", "warning", "LEN_WARN".to_string()),
    ]
    .into_iter()
    .collect();

    assert_eq!(
        isolated, expected,
        "isolated-rule parity mismatch vs kicad-cli {}",
        kicad_drc.kicad_version
    );

    // Quantitative length/skew parity (within ±0.001 mm) via `length_and_skew_measurements()`.
    let meas_by_net: BTreeMap<String, _> = kicad_drc
        .length_and_skew_measurements()
        .into_iter()
        .filter_map(|m| m.net_name.clone().map(|n| (n, m)))
        .collect();
    let expected_meas: &[(&str, f64, Option<f64>)] = &[
        ("DP_SKEW_FAIL_P", 10.0, Some(-0.5)),
        ("GRP_A", 10.0, Some(-1.2)),
        ("GRP_B", 10.4, Some(-0.8)),
        ("LEN_WARN", 8.0, None),
    ];
    for &(net_name, exp_len_mm, exp_skew_mm) in expected_meas {
        let m = meas_by_net
            .get(net_name)
            .unwrap_or_else(|| panic!("missing kicad-cli measurement for '{net_name}'"));
        let rust_len_mm = effective_net_length(
            &fx.board,
            &fx.reference.tracks,
            &fx.reference.vias,
            &fx.reference.zones,
            net_id_by_name(&fx.board, net_name),
            &LayerSet::All,
        )
        .0 as f64
            / 1e6;
        assert!(
            (rust_len_mm - m.actual_mm).abs() <= 0.001 && (m.actual_mm - exp_len_mm).abs() <= 0.001,
            "length parity mismatch on '{net_name}': rust={rust_len_mm:.6} kicad={:.6} exp={exp_len_mm:.6}",
            m.actual_mm
        );
        if let Some(exp_sk) = exp_skew_mm {
            let kicad_sk = m
                .actual_skew_mm
                .unwrap_or_else(|| panic!("expected actual_skew_mm for '{net_name}'"));
            assert!(
                (kicad_sk - exp_sk).abs() <= 0.001,
                "skew parity mismatch on '{net_name}': kicad={kicad_sk:.6} exp={exp_sk:.6}"
            );
        }
    }
}

#[test]
fn kicad_cli_length_stackup_and_clipping_parity() {
    let _ = common::export_stage_and_verify;
    let Some(cli) = kicad_cli_or_skip() else {
        return;
    };

    let fx = load_synthetic_kicad_fixture(
        &default_synthetic_fixtures_dir(),
        "length_stackup_and_clipping",
    )
    .expect("length_stackup_and_clipping fixture should load");

    // 1. Height-enabled parity (`use_height_for_length_calcs: true`).
    let drc_on = cli
        .run_drc(&fx.pcb_path)
        .expect("kicad-cli run_drc on length_stackup_and_clipping (height=true)");
    assert!(drc_on.unconnected_items.is_empty());

    let meas_on = drc_on.length_and_skew_measurements();
    assert_eq!(
        meas_on.len(),
        10,
        "expected 10 probe length measurements (height=true), got: {meas_on:?}"
    );
    for m in &meas_on {
        let net_name = m
            .net_name
            .as_deref()
            .expect("probe violation must carry bracketed net name");
        let nid = net_id_by_name(&fx.board, net_name);
        let rust_mm = effective_net_length(
            &fx.board,
            &fx.reference.tracks,
            &fx.reference.vias,
            &fx.reference.zones,
            nid,
            &LayerSet::All,
        )
        .0 as f64
            / 1e6;
        let tol_mm = if net_name == "ARC_NET" { 0.005 } else { 0.001 };
        assert!(
            (rust_mm - m.actual_mm).abs() <= tol_mm,
            "height=true parity mismatch on '{net_name}': rust={rust_mm:.6} mm vs kicad={:.6} mm (tol ±{tol_mm} mm)",
            m.actual_mm
        );
    }

    // 2. Height-disabled parity via staged tempfile::tempdir() `.kicad_pro` override.
    let stage_dir = tempfile::tempdir().expect("tempdir for height=false staging");
    let staged_pcb = stage_source_pcb(&fx.pcb_path, stage_dir.path())
        .expect("stage length_stackup_and_clipping");
    let staged_pro = staged_pcb.with_extension("kicad_pro");
    let pro_text = fs::read_to_string(&staged_pro).expect("read staged .kicad_pro");
    let patched_pro = pro_text.replace(
        "\"use_height_for_length_calcs\": true",
        "\"use_height_for_length_calcs\": false",
    );
    assert_ne!(
        patched_pro, pro_text,
        "failed to patch use_height_for_length_calcs in staged .kicad_pro"
    );
    fs::write(&staged_pro, patched_pro).expect("write patched .kicad_pro");

    let drc_off = cli
        .run_drc(&staged_pcb)
        .expect("kicad-cli run_drc on length_stackup_and_clipping (height=false)");
    assert!(drc_off.unconnected_items.is_empty());

    let mut board_off = fx.board.clone();
    board_off.rules.use_height_for_length_calcs = false;

    let meas_off = drc_off.length_and_skew_measurements();
    assert_eq!(
        meas_off.len(),
        10,
        "expected 10 probe length measurements (height=false), got: {meas_off:?}"
    );
    for m in &meas_off {
        let net_name = m
            .net_name
            .as_deref()
            .expect("probe violation must carry bracketed net name");
        let nid = net_id_by_name(&board_off, net_name);
        let rust_mm = effective_net_length(
            &board_off,
            &fx.reference.tracks,
            &fx.reference.vias,
            &fx.reference.zones,
            nid,
            &LayerSet::All,
        )
        .0 as f64
            / 1e6;
        let tol_mm = if net_name == "ARC_NET" { 0.005 } else { 0.001 };
        assert!(
            (rust_mm - m.actual_mm).abs() <= tol_mm,
            "height=false parity mismatch on '{net_name}': rust={rust_mm:.6} mm vs kicad={:.6} mm (tol ±{tol_mm} mm)",
            m.actual_mm
        );
    }
}
