//! Lightweight profiling harness for `pcb-router-shape` (`samply` / `cargo flamegraph`).
//!
//! Usage:
//! ```text
//! cargo run --release -p pcb-router-shape --example shape_profile -- <fixture_name> [--pour] [--threads <N>]
//! ```
//!
//! Supported fixture names match `fixtures/kicad/<name>.kicad_pcb` (e.g., `sample_breakout`,
//! `drum_sequencer_riser`, `drum_sequencer`, `combined_unit`).

use std::env;
use std::num::NonZeroUsize;
use std::path::PathBuf;
use std::process;
use std::time::Instant;

use pcb_core::{FilledZoneKind, RouteSeed, Router, RoutingSolution};
use pcb_drc::check_drc;
use pcb_harness::with_thread_pool;
use pcb_io::{KicadLoadOptions, load_kicad_pcb_file};
use pcb_pour::PourPipeline;
use pcb_router_shape::{EscapeRails, ShapeConfig, ShapeRouter, StaticIndex};

fn fnv1a_u64_update(state: &mut u64, bytes: &[u8]) {
    const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;
    for &b in bytes {
        *state ^= u64::from(b);
        *state = state.wrapping_mul(FNV_PRIME);
    }
}

fn solution_digest(sol: &RoutingSolution) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    fnv1a_u64_update(&mut h, &(sol.tracks.len() as u64).to_le_bytes());
    for tr in &sol.tracks {
        fnv1a_u64_update(&mut h, &tr.net.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &[tr.layer.0]);
        fnv1a_u64_update(&mut h, &tr.start.x.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &tr.start.y.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &tr.end.x.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &tr.end.y.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &tr.width.0.to_le_bytes());
    }
    fnv1a_u64_update(&mut h, &(sol.vias.len() as u64).to_le_bytes());
    for v in &sol.vias {
        fnv1a_u64_update(&mut h, &v.net.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &v.position.x.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &v.position.y.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &v.diameter.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &v.drill.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &[v.start_layer.0, v.end_layer.0]);
    }
    fnv1a_u64_update(&mut h, &(sol.zones.len() as u64).to_le_bytes());
    for z in &sol.zones {
        fnv1a_u64_update(&mut h, &z.net.0.to_le_bytes());
        fnv1a_u64_update(&mut h, &[z.layer.0]);
        let kind_byte = match z.kind {
            FilledZoneKind::Pour => 0u8,
            FilledZoneKind::Teardrop => 1u8,
        };
        fnv1a_u64_update(&mut h, &[kind_byte]);
        match z.clearance {
            Some(c) => {
                fnv1a_u64_update(&mut h, &[1]);
                fnv1a_u64_update(&mut h, &c.0.to_le_bytes());
            }
            None => fnv1a_u64_update(&mut h, &[0]),
        }
        fnv1a_u64_update(&mut h, &(z.polygons.len() as u64).to_le_bytes());
        for poly in &z.polygons {
            fnv1a_u64_update(&mut h, &(poly.outer.vertices.len() as u64).to_le_bytes());
            for pt in &poly.outer.vertices {
                fnv1a_u64_update(&mut h, &pt.x.0.to_le_bytes());
                fnv1a_u64_update(&mut h, &pt.y.0.to_le_bytes());
            }
            fnv1a_u64_update(&mut h, &(poly.holes.len() as u64).to_le_bytes());
            for hole in &poly.holes {
                fnv1a_u64_update(&mut h, &(hole.vertices.len() as u64).to_le_bytes());
                for pt in &hole.vertices {
                    fnv1a_u64_update(&mut h, &pt.x.0.to_le_bytes());
                    fnv1a_u64_update(&mut h, &pt.y.0.to_le_bytes());
                }
            }
        }
    }
    h
}

fn parse_threads_arg(val: &str) -> usize {
    val.parse::<usize>().unwrap_or_else(|_| {
        eprintln!("invalid --threads value (expected non-negative integer): {val}");
        process::exit(2);
    })
}

fn main() {
    let mut fixture_name: Option<String> = None;
    let mut with_pour = false;
    let mut threads: usize = 1;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--pour" => with_pour = true,
            "--threads" => {
                let Some(val) = args.next() else {
                    eprintln!("--threads requires a value");
                    process::exit(2);
                };
                threads = parse_threads_arg(&val);
            }
            "-h" | "--help" => {
                eprintln!(
                    "Usage: cargo run --release -p pcb-router-shape --example shape_profile -- <fixture_name> [--pour] [--threads <N>]"
                );
                return;
            }
            other if other.starts_with("--threads=") => {
                threads = parse_threads_arg(&other["--threads=".len()..]);
            }
            other if fixture_name.is_none() => fixture_name = Some(other.to_string()),
            other => {
                eprintln!("unexpected argument: {other}");
                process::exit(2);
            }
        }
    }

    let jobs = NonZeroUsize::new(threads);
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
    let output = with_thread_pool(jobs, || {
        if with_pour {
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
        }
    });
    let route_ms = t_route.elapsed().as_secs_f64() * 1_000.0;

    let t_drc = Instant::now();
    let report = check_drc(board, &output.solution);
    let drc_ms = t_drc.elapsed().as_secs_f64() * 1_000.0;

    let digest = solution_digest(&output.solution);
    let peak_heap_mib = output
        .stats
        .estimated_heap_bytes
        .map_or(0.0, |b| b as f64 / (1024.0 * 1024.0));

    println!(
        "=== shape_profile: {fixture} (pour={with_pour}, threads={threads}, emit_debug_overlay=false) ==="
    );
    println!(
        "config: ShapeConfig::emit_debug_overlay=false (differs from pcb-bench which sets emit_debug_overlay=true)"
    );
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
    if !output.stats.phases.is_empty() {
        let phase_parts: Vec<String> = output
            .stats
            .phases
            .iter()
            .map(|p| format!("{}={:.2}ms", p.name, p.elapsed_ms))
            .collect();
        println!("route_phases: {}", phase_parts.join(" "));
    }
    println!(
        "stats: elapsed={:.2}ms iters={} peak_heap={peak_heap_mib:.2} MiB tracks={} vias={} zones={} digest={digest:016x}",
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
