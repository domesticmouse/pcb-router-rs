//! Criterion microbenchmarks for `pcb-router-shape` hot-path kernels and E2E routing
//! (ADR-0015 / #179).

use std::hint::black_box;
use std::path::PathBuf;

use criterion::{Criterion, criterion_group, criterion_main};
use pcb_core::Router;
use pcb_harness::scenarios::{four_layer_crossbar, parallel_bus};
use pcb_io::{KicadLoadOptions, LoadedKicadBoard, load_kicad_pcb_file};
use pcb_router_shape::bench_support::ShapeKernelBench;
use pcb_router_shape::{ShapeConfig, ShapeRouter};

fn workspace_kicad_fixture(name: &str) -> LoadedKicadBoard {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let path = manifest_dir
        .join("../../fixtures/kicad")
        .join(format!("{name}.kicad_pcb"));
    load_kicad_pcb_file(&path, &KicadLoadOptions::default())
        .unwrap_or_else(|err| panic!("failed to load KiCad fixture `{name}`: {err}"))
}

fn bench_shape_kernels(c: &mut Criterion) {
    let drum = workspace_kicad_fixture("drum_sequencer");
    let combined = workspace_kicad_fixture("combined_unit");

    let mut drum_kernel = ShapeKernelBench::new(&drum.board, &drum.reference)
        .expect("drum_sequencer kernel harness should build");
    let mut combined_kernel = ShapeKernelBench::new(&combined.board, &combined.reference)
        .expect("combined_unit kernel harness should build");

    let mut group = c.benchmark_group("shape_kernels");

    group.bench_function("drum_sequencer/coarse_bin_grid_churn_and_query", |b| {
        b.iter(|| black_box(drum_kernel.run_coarse_bin_grid_churn_and_query()));
    });
    group.bench_function("drum_sequencer/narrowphase_segment_eval", |b| {
        b.iter(|| black_box(drum_kernel.run_narrowphase_segment_eval()));
    });
    group.bench_function("drum_sequencer/astar_single_connection", |b| {
        b.iter(|| black_box(drum_kernel.run_astar_single_connection()));
    });

    group.bench_function("combined_unit/coarse_bin_grid_churn_and_query", |b| {
        b.iter(|| black_box(combined_kernel.run_coarse_bin_grid_churn_and_query()));
    });
    group.bench_function("combined_unit/narrowphase_segment_eval", |b| {
        b.iter(|| black_box(combined_kernel.run_narrowphase_segment_eval()));
    });
    group.bench_function("combined_unit/astar_single_connection", |b| {
        b.iter(|| black_box(combined_kernel.run_astar_single_connection()));
    });

    group.finish();
}

fn bench_shape_routing(c: &mut Criterion) {
    let router = ShapeRouter::with_config(ShapeConfig {
        emit_debug_overlay: false,
        ..ShapeConfig::default()
    });

    let parallel_bus_board = parallel_bus().board;
    let crossbar_board = four_layer_crossbar().board;

    let mut group = c.benchmark_group("shape_routing");
    group.sample_size(20);

    group.bench_function("parallel_bus", |b| {
        b.iter(|| {
            let out = router
                .route(black_box(&parallel_bus_board))
                .expect("parallel_bus should route");
            black_box(out.solution.tracks.len())
        });
    });

    group.bench_function("four_layer_crossbar", |b| {
        b.iter(|| {
            let out = router
                .route(black_box(&crossbar_board))
                .expect("four_layer_crossbar should route");
            black_box(out.solution.tracks.len())
        });
    });

    group.finish();
}

criterion_group!(benches, bench_shape_kernels, bench_shape_routing);
criterion_main!(benches);
