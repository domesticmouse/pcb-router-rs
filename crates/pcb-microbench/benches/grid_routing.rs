//! Criterion microbenchmarks for `pcb-router-grid` (`GridEngine` via `GridRouter`).

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use pcb_core::Router;
use pcb_harness::scenarios::{four_layer_crossbar, parallel_bus};
use pcb_router_grid::{GridConfig, GridRouter};

fn bench_grid_routing(c: &mut Criterion) {
    let router = GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..GridConfig::default()
    });

    let parallel_bus_board = parallel_bus().board;
    let crossbar_board = four_layer_crossbar().board;

    let mut group = c.benchmark_group("grid_routing");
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

criterion_group!(benches, bench_grid_routing);
criterion_main!(benches);
