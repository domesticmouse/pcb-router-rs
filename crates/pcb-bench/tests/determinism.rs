use std::num::NonZeroUsize;

use pcb_core::{Board, Router, RoutingSolution};
use pcb_harness::{
    default_fixtures_dir, load_kicad_fixtures_filtered, scenarios, with_thread_pool,
};
use pcb_pour::PourPipeline;
use pcb_router_grid::GridRouter;
use pcb_router_shape::ShapeRouter;

fn route_with_jobs<R: Router>(router: &R, board: &Board, threads: usize) -> RoutingSolution {
    let jobs = NonZeroUsize::new(threads);
    with_thread_pool(jobs, || {
        router
            .route(board)
            .expect("determinism route must succeed")
            .solution
    })
}

fn assert_scenario_deterministic<R: Router>(router: &R, scenario_name: &str, board: &Board) {
    let sol_1t_a = route_with_jobs(router, board, 1);
    let sol_1t_b = route_with_jobs(router, board, 1);
    let sol_4t = route_with_jobs(router, board, 4);

    assert_eq!(
        sol_1t_a,
        sol_1t_b,
        "{scenario_name} ({}) differed between repeated 1T runs",
        router.name()
    );
    assert_eq!(
        sol_1t_a,
        sol_4t,
        "{scenario_name} ({}) differed between 1T and 4T runs",
        router.name()
    );
}

#[test]
fn canonical_pour_scenarios_are_deterministic_1t_and_4t_for_shape_and_grid() {
    let targets = [
        scenarios::single_layer_pour_thermals(),
        scenarios::four_layer_split_power_plane(),
    ];

    let shape = PourPipeline::new(ShapeRouter::new());
    let grid = PourPipeline::new(GridRouter::default());

    for sc in &targets {
        assert_scenario_deterministic(&shape, sc.id, &sc.board);
        assert_scenario_deterministic(&grid, sc.id, &sc.board);
    }
}

#[test]
#[ignore = "runs full KiCad fixtures in release mode; invoke with --release -- --ignored"]
fn kicad_multi_zone_fixtures_are_deterministic_1t_vs_4t_for_shape_pour() {
    let ids = [
        "kick_drum".to_string(),
        "drum_sequencer".to_string(),
        "combined_unit".to_string(),
    ];
    let fixtures = load_kicad_fixtures_filtered(&default_fixtures_dir(), &ids)
        .expect("failed to load KiCad fixtures for determinism check");
    assert_eq!(fixtures.len(), ids.len());

    let router = PourPipeline::new(ShapeRouter::new());
    for fx in &fixtures {
        let sol_1t = route_with_jobs(&router, &fx.board, 1);
        let sol_4t = route_with_jobs(&router, &fx.board, 4);
        assert_eq!(
            sol_1t, sol_4t,
            "KiCad fixture {} differed between 1T and 4T runs under PourPipeline<ShapeRouter>",
            fx.id
        );
    }
}
