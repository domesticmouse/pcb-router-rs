use pcb_harness::assert_suite_clean;
use pcb_router_grid::GridRouter;

#[test]
fn grid_router_passes_all_canonical_scenarios() {
    let router = GridRouter::default();
    let report = assert_suite_clean(&router);
    println!("{}", report.summary_table());
}
