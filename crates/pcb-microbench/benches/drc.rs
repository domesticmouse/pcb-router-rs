//! Criterion microbenchmarks for `pcb-drc` (`check_drc`).

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use pcb_core::Router;
use pcb_drc::check_drc;
use pcb_harness::scenarios::{four_layer_crossbar, four_layer_split_power_plane};
use pcb_pour::fill_zones;
use pcb_router_grid::{GridConfig, GridRouter};

fn bench_check_drc(c: &mut Criterion) {
    let router = GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..GridConfig::default()
    });

    let crossbar_board = four_layer_crossbar().board;
    let crossbar_solution = router
        .route(&crossbar_board)
        .expect("four_layer_crossbar should route")
        .solution;

    let poured_board = four_layer_split_power_plane().board;
    let mut poured_solution = router
        .route(&poured_board)
        .expect("four_layer_split_power_plane should route")
        .solution;
    let pour_result = fill_zones(
        &poured_board,
        &poured_solution.tracks,
        &poured_solution.vias,
    )
    .expect("four_layer_split_power_plane should pour");
    poured_solution.zones = pour_result.zones;

    let mut group = c.benchmark_group("drc");

    group.bench_function("check_drc_four_layer_crossbar", |b| {
        b.iter(|| {
            let report = check_drc(black_box(&crossbar_board), black_box(&crossbar_solution));
            black_box(report.violations.len())
        });
    });

    group.bench_function("check_drc_four_layer_split_power_plane_poured", |b| {
        b.iter(|| {
            let report = check_drc(black_box(&poured_board), black_box(&poured_solution));
            black_box(report.violations.len())
        });
    });

    group.finish();
}

criterion_group!(benches, bench_check_drc);
criterion_main!(benches);
