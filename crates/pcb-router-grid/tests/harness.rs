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
    let report = assert_kicad_fixtures(&router);
    let combined = report
        .outcomes
        .iter()
        .find(|o| o.fixture_id == "combined_unit")
        .expect("combined_unit fixture must be present in KiCad suite");
    let heap_bytes = combined
        .stats
        .estimated_heap_bytes
        .expect("GridRouter must populate RouteStats::estimated_heap_bytes");
    assert!(
        heap_bytes <= 64 * 1024 * 1024,
        "combined_unit estimated_heap_bytes ({heap_bytes} B) exceeded 64 MiB ceiling"
    );
}
