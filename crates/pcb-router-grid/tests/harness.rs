use pcb_harness::{assert_kicad_fixtures, assert_suite_clean};
use pcb_router_grid::GridRouter;

#[test]
fn grid_router_passes_all_canonical_scenarios() {
    let router = GridRouter::default();
    let report = assert_suite_clean(&router);
    println!("{}", report.summary_table());
}

#[test]
fn grid_router_evaluates_kicad_fixtures() {
    let router = GridRouter::default();
    let _report = assert_kicad_fixtures(&router);
}
