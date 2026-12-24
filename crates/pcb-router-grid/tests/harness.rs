use pcb_harness::{
    assert_kicad_fixtures, assert_suite_clean, default_fixtures_dir, load_kicad_fixtures_filtered,
};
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
    let combined_fx =
        load_kicad_fixtures_filtered(&default_fixtures_dir(), &["combined_unit".to_string()])
            .expect("combined_unit fixture should load");
    assert!(
        !combined_fx[0].board.rules.allow_blind_buried_vias,
        "combined_unit must enforce through-via-only (allow_blind_buried_vias=false)"
    );
    let combined = report
        .outcomes
        .iter()
        .find(|o| o.fixture_id == "combined_unit")
        .expect("combined_unit fixture must be present in KiCad suite");
    assert!(
        combined.drc.is_clean(),
        "combined_unit must pass DRC with 0 blind/buried vias: {:?}",
        combined.drc.violations
    );
    let heap_bytes = combined
        .stats
        .estimated_heap_bytes
        .expect("GridRouter must populate RouteStats::estimated_heap_bytes");
    assert!(
        heap_bytes <= 512 * 1024 * 1024,
        "combined_unit estimated_heap_bytes ({heap_bytes} B) exceeded 512 MiB ceiling"
    );
}
