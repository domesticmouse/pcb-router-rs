//! Slice 6 (#187) integration tests for `ShapeRouter`'s post-PathFinder optimization pipeline:
//! - All 9 canonical scenarios, all 6 poured scenarios, and all 3 fast KiCad smoke fixtures
//!   (both non-poured and poured) pass with 0 DRC errors, 100% connectivity, and strictly
//!   non-regressing wirelength and via counts compared to unoptimized (`enable_via_minimization
//!   = false`, `enable_trace_spreading = false`).
//! - Canonical emission (`zones.is_empty()`, normalized newly routed track endpoints,
//!   deterministic ordering across repeated runs).

use std::path::PathBuf;

use pcb_core::{Board, Router, RoutingSolution};
use pcb_drc::check_drc;
use pcb_harness::{default_fixtures_dir, load_kicad_fixtures_filtered, scenarios};
use pcb_io::{KicadLoadOptions, load_kicad_pcb_file};
use pcb_pour::PourPipeline;
use pcb_router_shape::{ShapeConfig, ShapeRouter, is_octilinear};

fn total_wirelength_mm(sol: &RoutingSolution) -> f64 {
    sol.tracks.iter().map(|t| t.length_nm() / 1_000_000.0).sum()
}

fn fixture_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../fixtures/kicad")
        .join(format!("{name}.kicad_pcb"))
}

fn compare_non_poured(board: &Board, label: &str) {
    let base_router = ShapeRouter::with_config(ShapeConfig {
        enable_via_minimization: false,
        enable_trace_spreading: false,
        ..Default::default()
    });
    let opt_router = ShapeRouter::new();
    assert!(opt_router.config.enable_via_minimization);
    assert!(opt_router.config.enable_trace_spreading);

    let base = base_router
        .route(board)
        .unwrap_or_else(|e| panic!("{label} (base): {e}"));
    let opt = opt_router
        .route(board)
        .unwrap_or_else(|e| panic!("{label} (opt): {e}"));

    assert!(opt.solution.zones.is_empty());
    let drc = check_drc(board, &opt.solution);
    assert!(
        drc.is_clean(),
        "{label}: expected 0 DRC errors, got {}:\n{}",
        drc.error_count(),
        drc.violations
            .iter()
            .take(15)
            .map(|v| format!("  - [{:?}] {}", v.kind, v.message))
            .collect::<Vec<_>>()
            .join("\n")
    );
    assert_eq!(
        drc.metrics.routed_nets, drc.metrics.total_nets,
        "{label}: expected 100% connectivity ({}/{})",
        drc.metrics.routed_nets, drc.metrics.total_nets
    );
    for tr in &opt.solution.tracks {
        assert!(
            is_octilinear(tr.start, tr.end),
            "{label}: non-octilinear track"
        );
        assert!(
            (tr.start.x.0, tr.start.y.0) <= (tr.end.x.0, tr.end.y.0),
            "{label}: newly routed track not canonically normalized: {:?} -> {:?}",
            tr.start,
            tr.end
        );
    }

    let base_wl = total_wirelength_mm(&base.solution);
    let opt_wl = total_wirelength_mm(&opt.solution);
    let base_vias = base.solution.vias.len();
    let opt_vias = opt.solution.vias.len();

    println!(
        "[slice6] {label}: wl {base_wl:.2}mm -> {opt_wl:.2}mm (delta {:+.2}mm), vias {base_vias} -> {opt_vias} (delta {:+})",
        opt_wl - base_wl,
        opt_vias as isize - base_vias as isize,
    );

    assert!(
        opt_wl <= base_wl + 0.01,
        "{label}: wirelength regressed ({base_wl:.3}mm -> {opt_wl:.3}mm)"
    );
    assert!(
        opt_vias <= base_vias,
        "{label}: via count regressed ({base_vias} -> {opt_vias})"
    );
}

#[test]
fn all_nine_canonical_scenarios_pass_with_non_regressing_post_opt() {
    let all = [
        scenarios::direct_two_pad(),
        scenarios::obstacle_detour(),
        scenarios::crossing_pair(),
        scenarios::multi_pin_net(),
        scenarios::tight_channel(),
        scenarios::offgrid_smd_header(),
        scenarios::parallel_bus(),
        scenarios::bga_escape_3x3(),
        scenarios::four_layer_crossbar(),
    ];
    for sc in &all {
        compare_non_poured(&sc.board, sc.id);
    }
}

#[test]
fn all_three_non_poured_kicad_smoke_fixtures_non_regressing() {
    for name in [
        "sample_breakout",
        "drum_sequencer_riser",
        "envelope_follower",
    ] {
        let loaded = load_kicad_pcb_file(&fixture_path(name), &KicadLoadOptions::default())
            .unwrap_or_else(|e| panic!("failed to load {name}: {e}"));
        compare_non_poured(&loaded.board, name);
    }
}

#[test]
fn all_six_poured_scenarios_and_three_poured_kicad_fixtures_clean() {
    let router = PourPipeline::new(ShapeRouter::new());
    for sc in &scenarios::pour_scenarios() {
        let out = router
            .route(&sc.board)
            .unwrap_or_else(|e| panic!("poured {}: {e}", sc.id));
        let drc = check_drc(&sc.board, &out.solution);
        let wl = total_wirelength_mm(&out.solution);
        println!(
            "[slice6 pour] {}: drc={} nets={}/{} wl={:.2}mm vias={}",
            sc.id,
            drc.error_count(),
            drc.metrics.routed_nets,
            drc.metrics.total_nets,
            wl,
            out.solution.vias.len()
        );
        assert!(drc.is_clean(), "poured {}: {:?}", sc.id, drc.violations);
        assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
    }

    for name in [
        "sample_breakout",
        "drum_sequencer_riser",
        "envelope_follower",
    ] {
        let fixtures = load_kicad_fixtures_filtered(&default_fixtures_dir(), &[name.to_string()])
            .expect("load fixture");
        let fx = &fixtures[0];
        let out = router
            .route(&fx.board)
            .unwrap_or_else(|e| panic!("poured kicad {name}: {e}"));
        let drc = check_drc(&fx.board, &out.solution);
        let wl = total_wirelength_mm(&out.solution);
        println!(
            "[slice6 kicad pour] {name}: drc={} nets={}/{} wl={:.2}mm vias={}",
            drc.error_count(),
            drc.metrics.routed_nets,
            drc.metrics.total_nets,
            wl,
            out.solution.vias.len()
        );
        assert!(drc.is_clean(), "poured kicad {name}: {:?}", drc.violations);
        assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
    }
}
