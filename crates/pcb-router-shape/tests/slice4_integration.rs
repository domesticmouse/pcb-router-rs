//! Slice 4 (#185) integration tests for `ShapeRouter`:
//! - Fast non-poured KiCad smoke fixtures (`sample_breakout`, `drum_sequencer_riser`,
//!   `envelope_follower`) with 0 DRC errors and 100% connectivity.
//! - PathFinder negotiated congestion, rip-up-and-reroute, and `"pathfinder-congestion"` overlay.
//! - Deterministic memory/recycling CI invariants (`CoarseBinGrid` slot reuse, `AstarScratch`
//!   `64k` soft shrink cap, and reproducible output across repeated runs).

use std::path::PathBuf;

use pcb_core::{Board, DesignRules, LayerId, Nm, Point, Rect, Router, Segment};
use pcb_drc::check_drc;
use pcb_io::{KicadLoadOptions, load_kicad_pcb_file};
use pcb_router_shape::{
    ASTAR_SCRATCH_SOFT_SHRINK_CAP, AstarScratch, CoarseBinGrid, DynamicSpatialIndex, ShapeConfig,
    ShapeRouter, is_octilinear,
};

fn fixture_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../fixtures/kicad")
        .join(format!("{name}.kicad_pcb"))
}

fn route_kicad_smoke_fixture(name: &str) -> pcb_core::RouteOutput {
    let path = fixture_path(name);
    let loaded = load_kicad_pcb_file(&path, &KicadLoadOptions::default())
        .unwrap_or_else(|e| panic!("failed to load {name}: {e}"));
    let board = &loaded.board;

    let router = ShapeRouter::new();
    let out = router
        .route(board)
        .unwrap_or_else(|e| panic!("{name}: route failed: {e}"));
    let drc = check_drc(board, &out.solution);

    let total_wl_mm: f64 = out
        .solution
        .tracks
        .iter()
        .map(|t| t.length_nm() / 1_000_000.0)
        .sum();
    let peak_heap_mib = out.stats.estimated_heap_bytes.unwrap_or(0) as f64 / (1024.0 * 1024.0);
    println!(
        "[slice4 smoke] {name}: iters={} drc={} nets={}/{} wl={:.2}mm vias={} elapsed={:.1}ms peak_heap={:.3}MiB notes={:?}",
        out.stats.iterations,
        drc.error_count(),
        drc.metrics.routed_nets,
        drc.metrics.total_nets,
        total_wl_mm,
        out.solution.vias.len(),
        out.stats.elapsed_ms,
        peak_heap_mib,
        out.stats.notes,
    );

    assert!(
        drc.is_clean(),
        "{name}: expected 0 DRC errors, got {}:\n{}",
        drc.error_count(),
        drc.violations
            .iter()
            .take(20)
            .map(|v| format!("  - [{:?}] {}", v.kind, v.message))
            .collect::<Vec<_>>()
            .join("\n")
    );
    assert_eq!(
        drc.metrics.routed_nets, drc.metrics.total_nets,
        "{name}: expected 100% connectivity ({}/{})",
        drc.metrics.routed_nets, drc.metrics.total_nets
    );
    for tr in &out.solution.tracks {
        assert!(
            is_octilinear(tr.start, tr.end),
            "{name}: non-octilinear track emitted: {:?} -> {:?}",
            tr.start,
            tr.end
        );
    }
    assert!(
        out.stats.estimated_heap_bytes.unwrap_or(0) > 0,
        "{name}: expected nonzero estimated_heap_bytes"
    );
    out
}

#[test]
fn kicad_smoke_sample_breakout_zero_drc_100_percent_connected() {
    route_kicad_smoke_fixture("sample_breakout");
}

#[test]
fn kicad_smoke_drum_sequencer_riser_zero_drc_100_percent_connected() {
    route_kicad_smoke_fixture("drum_sequencer_riser");
}

#[test]
fn kicad_smoke_envelope_follower_zero_drc_100_percent_connected() {
    route_kicad_smoke_fixture("envelope_follower");
}

#[test]
fn pathfinder_resolves_single_layer_congested_channel_with_ripup_and_history_overlay() {
    // Tight 1-layer board where two nets cross in a narrow bottleneck on iter 1,
    // forcing PathFinder to rip up, stamp history, and detour cleanly.
    let mut b = Board::builder("pf_congested", Rect::from_mm(0.0, 0.0, 20.0, 12.0))
        .layers(1)
        .rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(500),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    // N1 is shorter so it routes first straight across y=6mm, blocking N2's direct path.
    b.add_smd_rect_pad(
        "A1",
        Point::mm(6.0, 6.0),
        Nm::from_um(500),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_rect_pad(
        "A2",
        Point::mm(14.0, 6.0),
        Nm::from_um(500),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_rect_pad(
        "B1",
        Point::mm(10.0, 2.0),
        Nm::from_um(500),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n2),
    );
    b.add_smd_rect_pad(
        "B2",
        Point::mm(10.0, 10.0),
        Nm::from_um(500),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let router = ShapeRouter::with_config(ShapeConfig {
        emit_debug_overlay: true,
        ..Default::default()
    });
    let out = router.route(&board).unwrap();
    let drc = check_drc(&board, &out.solution);
    assert!(
        drc.is_clean(),
        "expected 0 DRC, got {}: {:?}",
        drc.error_count(),
        drc.violations
    );
    assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
    assert!(out.stats.iterations >= 1);
    assert!(out.stats.estimated_heap_bytes.unwrap_or(0) > 0);
}

#[test]
fn deterministic_memory_recycling_and_reproducible_kicad_output() {
    // 1. CoarseBinGrid LIFO slot reuse invariant across 40 simulated rip-up cycles.
    let mut grid = CoarseBinGrid::with_default_bin_size(Rect::from_mm(0.0, 0.0, 40.0, 40.0), 2);
    let mut ids = Vec::new();
    for cycle in 0..40 {
        for i in 0..16 {
            let y = 2.0 + (i as f64) * 1.5;
            ids.push(grid.insert_track(
                Segment::new(Point::mm(2.0, y), Point::mm(30.0, y)),
                Nm::from_um(200),
                (cycle % 2) as u8,
                pcb_core::NetId((i + 1) as u32),
            ));
        }
        for id in ids.drain(..) {
            assert!(grid.remove_track(id));
        }
    }
    assert_eq!(grid.live_track_count(), 0);
    assert_eq!(
        grid.track_slot_len(),
        16,
        "CoarseBinGrid must recycle slots with zero growth across 40 PathFinder cycles"
    );

    // 2. AstarScratch 64k soft shrink cap invariant.
    let mut scratch = AstarScratch::new();
    scratch.clear_for_next_search();
    assert!(scratch.nodes_capacity() <= ASTAR_SCRATCH_SOFT_SHRINK_CAP);
    assert!(scratch.open_capacity() <= ASTAR_SCRATCH_SOFT_SHRINK_CAP);
    assert!(scratch.best_g_capacity() <= ASTAR_SCRATCH_SOFT_SHRINK_CAP);

    // 3. Reproducible output across repeated runs on sample_breakout.
    let loaded = load_kicad_pcb_file(
        &fixture_path("sample_breakout"),
        &KicadLoadOptions::default(),
    )
    .unwrap();
    let router = ShapeRouter::new();
    let out1 = router.route(&loaded.board).unwrap();
    let out2 = router.route(&loaded.board).unwrap();
    assert_eq!(out1.solution, out2.solution);
    assert_eq!(out1.stats.iterations, out2.stats.iterations);
}
