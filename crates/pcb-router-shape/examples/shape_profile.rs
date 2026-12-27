//! Lightweight profiling harness for `pcb-router-shape` (`samply` / `cargo flamegraph`).
//!
//! Usage:
//! ```text
//! cargo run --release -p pcb-router-shape --example shape_profile -- <fixture_name> [--pour]
//! ```
//!
//! Supported fixture names match `fixtures/kicad/<name>.kicad_pcb` (e.g., `sample_breakout`,
//! `drum_sequencer_riser`, `drum_sequencer`, `combined_unit`).

use std::env;
use std::path::PathBuf;
use std::process;
use std::time::Instant;

use pcb_core::{RouteSeed, Router};
use pcb_drc::check_drc;
use pcb_io::{KicadLoadOptions, load_kicad_pcb_file};
use pcb_pour::PourPipeline;
use pcb_router_shape::{EscapeRails, ShapeConfig, ShapeRouter, StaticIndex};

fn main() {
    let mut fixture_name: Option<String> = None;
    let mut with_pour = false;

    for arg in env::args().skip(1) {
        match arg.as_str() {
            "--pour" => with_pour = true,
            "-h" | "--help" => {
                eprintln!(
                    "Usage: cargo run --release -p pcb-router-shape --example shape_profile -- <fixture_name> [--pour]"
                );
                return;
            }
            other if fixture_name.is_none() => fixture_name = Some(other.to_string()),
            other => {
                eprintln!("unexpected argument: {other}");
                process::exit(2);
            }
        }
    }

    let fixture = fixture_name.unwrap_or_else(|| "sample_breakout".to_string());
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../fixtures/kicad")
        .join(format!("{fixture}.kicad_pcb"));

    if !path.is_file() {
        eprintln!("fixture not found: {}", path.display());
        process::exit(1);
    }

    let t_load = Instant::now();
    let loaded = load_kicad_pcb_file(&path, &KicadLoadOptions::default()).unwrap_or_else(|err| {
        eprintln!("failed to load {}: {err}", path.display());
        process::exit(1);
    });
    let load_ms = t_load.elapsed().as_secs_f64() * 1_000.0;

    let board = &loaded.board;

    // Measure static index and escape rail construction independently for phase breakdown.
    let t_static = Instant::now();
    let static_idx = StaticIndex::build(board, &RouteSeed::default()).unwrap_or_else(|err| {
        eprintln!("StaticIndex::build failed: {err}");
        process::exit(1);
    });
    let static_ms = t_static.elapsed().as_secs_f64() * 1_000.0;
    let static_bytes = static_idx.heap_bytes();

    let t_rails = Instant::now();
    let rails = EscapeRails::build(board);
    let rails_ms = t_rails.elapsed().as_secs_f64() * 1_000.0;
    let rails_bytes = rails.heap_bytes();
    drop(static_idx);
    drop(rails);

    let router = ShapeRouter::with_config(ShapeConfig {
        emit_debug_overlay: false,
        ..ShapeConfig::default()
    });

    let t_route = Instant::now();
    let output = if with_pour {
        PourPipeline::new(router)
            .route(board)
            .unwrap_or_else(|err| {
                eprintln!("PourPipeline<ShapeRouter>::route failed: {err}");
                process::exit(1);
            })
    } else {
        router.route(board).unwrap_or_else(|err| {
            eprintln!("ShapeRouter::route failed: {err}");
            process::exit(1);
        })
    };
    let route_ms = t_route.elapsed().as_secs_f64() * 1_000.0;

    let t_drc = Instant::now();
    let report = check_drc(board, &output.solution);
    let drc_ms = t_drc.elapsed().as_secs_f64() * 1_000.0;

    let peak_heap_mib = output
        .stats
        .estimated_heap_bytes
        .map_or(0.0, |b| b as f64 / (1024.0 * 1024.0));

    println!("=== shape_profile: {fixture} (pour={with_pour}) ===");
    println!(
        "board: {} layers, {} pads, {} nets, {} keepouts, {} zones",
        board.layers.len(),
        board.pads.len(),
        board.nets.len(),
        board.keepouts.len(),
        board.zones.len(),
    );
    println!(
        "phases: load={load_ms:.2}ms static_idx={static_ms:.2}ms ({:.2} MiB) rails={rails_ms:.2}ms ({:.2} KiB) route={route_ms:.2}ms drc={drc_ms:.2}ms",
        static_bytes as f64 / (1024.0 * 1024.0),
        rails_bytes as f64 / 1024.0,
    );
    println!(
        "stats: elapsed={:.2}ms iters={} peak_heap={peak_heap_mib:.2} MiB tracks={} vias={} zones={}",
        output.stats.elapsed_ms,
        output.stats.iterations,
        output.solution.tracks.len(),
        output.solution.vias.len(),
        output.solution.zones.len(),
    );
    for note in &output.stats.notes {
        println!("note: {note}");
    }
    println!(
        "drc: clean={} errors={} warnings={} wirelength={:.2}mm routed_nets={}/{}",
        report.is_clean(),
        report.error_count(),
        report.warning_count(),
        report.metrics.total_wirelength_mm,
        report.metrics.routed_nets,
        report.metrics.total_nets,
    );
}
