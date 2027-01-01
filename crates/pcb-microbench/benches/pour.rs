//! Criterion microbenchmarks for `pcb-pour` (`fill_zones` and end-to-end `PourPipeline`).

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use pcb_core::Router;
use pcb_harness::scenarios::{four_layer_split_power_plane, single_layer_pour_thermals};
use pcb_pour::{PourPipeline, PourPipelineConfig, fill_zones};
use pcb_router_grid::{GridConfig, GridRouter};
use pcb_router_shape::{ShapeConfig, ShapeRouter};

fn make_grid_pour_pipeline() -> PourPipeline<GridRouter> {
    PourPipeline::with_config(
        GridRouter::new(GridConfig {
            emit_debug_overlay: false,
            ..GridConfig::default()
        }),
        PourPipelineConfig {
            emit_debug_overlay: false,
            ..PourPipelineConfig::default()
        },
    )
}

fn make_shape_pour_pipeline() -> PourPipeline<ShapeRouter> {
    PourPipeline::with_config(
        ShapeRouter::with_config(ShapeConfig {
            emit_debug_overlay: false,
            ..ShapeConfig::default()
        }),
        PourPipelineConfig {
            emit_debug_overlay: false,
            ..PourPipelineConfig::default()
        },
    )
}

fn bench_fill_zones(c: &mut Criterion) {
    let pipeline = make_grid_pour_pipeline();

    let thermals_board = single_layer_pour_thermals().board;
    let thermals_sol = pipeline
        .route(&thermals_board)
        .expect("single_layer_pour_thermals should route via PourPipeline")
        .solution;

    let split_board = four_layer_split_power_plane().board;
    let split_sol = pipeline
        .route(&split_board)
        .expect("four_layer_split_power_plane should route via PourPipeline")
        .solution;

    let mut group = c.benchmark_group("pour");

    group.bench_function("fill_zones_single_layer_thermals", |b| {
        b.iter(|| {
            let res = fill_zones(
                black_box(&thermals_board),
                black_box(&thermals_sol.tracks),
                black_box(&thermals_sol.vias),
            )
            .expect("single_layer_pour_thermals should pour");
            black_box(res.zones.len())
        });
    });

    group.bench_function("fill_zones_four_layer_split_power_plane", |b| {
        b.iter(|| {
            let res = fill_zones(
                black_box(&split_board),
                black_box(&split_sol.tracks),
                black_box(&split_sol.vias),
            )
            .expect("four_layer_split_power_plane should pour");
            black_box(res.zones.len())
        });
    });

    group.finish();
}

fn bench_pour_pipeline(c: &mut Criterion) {
    let grid_pipeline = make_grid_pour_pipeline();
    let shape_pipeline = make_shape_pour_pipeline();

    let thermals_board = single_layer_pour_thermals().board;
    let split_board = four_layer_split_power_plane().board;

    let mut group = c.benchmark_group("pour_pipeline");
    group.sample_size(20);

    group.bench_function("grid/single_layer_thermals", |b| {
        b.iter(|| {
            let out = grid_pipeline
                .route(black_box(&thermals_board))
                .expect("single_layer_pour_thermals should route and pour via GridRouter");
            black_box(out.solution.zones.len())
        });
    });

    group.bench_function("grid/four_layer_split_power_plane", |b| {
        b.iter(|| {
            let out = grid_pipeline
                .route(black_box(&split_board))
                .expect("four_layer_split_power_plane should route and pour via GridRouter");
            black_box(out.solution.zones.len())
        });
    });

    group.bench_function("shape/single_layer_thermals", |b| {
        b.iter(|| {
            let out = shape_pipeline
                .route(black_box(&thermals_board))
                .expect("single_layer_pour_thermals should route and pour via ShapeRouter");
            black_box(out.solution.zones.len())
        });
    });

    group.bench_function("shape/four_layer_split_power_plane", |b| {
        b.iter(|| {
            let out = shape_pipeline
                .route(black_box(&split_board))
                .expect("four_layer_split_power_plane should route and pour via ShapeRouter");
            black_box(out.solution.zones.len())
        });
    });

    group.finish();
}

criterion_group!(benches, bench_fill_zones, bench_pour_pipeline);
criterion_main!(benches);
