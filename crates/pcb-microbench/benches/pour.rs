//! Criterion microbenchmarks for `pcb-pour` (`fill_zones`).

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use pcb_core::Router;
use pcb_harness::scenarios::{four_layer_split_power_plane, single_layer_pour_thermals};
use pcb_pour::fill_zones;
use pcb_router_grid::{GridConfig, GridRouter};

fn bench_fill_zones(c: &mut Criterion) {
    let router = GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..GridConfig::default()
    });

    let thermals_board = single_layer_pour_thermals().board;
    let thermals_sol = router
        .route(&thermals_board)
        .expect("single_layer_pour_thermals should route")
        .solution;

    let split_board = four_layer_split_power_plane().board;
    let split_sol = router
        .route(&split_board)
        .expect("four_layer_split_power_plane should route")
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

criterion_group!(benches, bench_fill_zones);
criterion_main!(benches);
