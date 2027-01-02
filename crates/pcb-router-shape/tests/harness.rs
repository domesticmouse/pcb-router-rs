use pcb_harness::{
    assert_kicad_fixtures, assert_suite_clean, default_fixtures_dir, load_kicad_fixtures_filtered,
};
use pcb_pour::PourPipeline;
use pcb_router_shape::ShapeRouter;

#[test]
fn shape_router_passes_all_canonical_scenarios() {
    let router = ShapeRouter::new();
    let report = assert_suite_clean(&router);
    println!("{}", report.summary_table());
}

#[test]
fn shape_router_evaluates_kicad_fixtures() {
    let router = PourPipeline::new(ShapeRouter::new());
    let report = assert_kicad_fixtures(&router);
    assert_eq!(
        report.outcomes.len(),
        11,
        "expected all 11 KiCad fixtures to be evaluated"
    );

    let combined_fx =
        load_kicad_fixtures_filtered(&default_fixtures_dir(), &["combined_unit".to_string()])
            .expect("combined_unit fixture should load");
    assert!(
        !combined_fx[0].board.rules.allow_blind_buried_vias,
        "combined_unit must enforce through-via-only (allow_blind_buried_vias=false)"
    );

    for required_id in ["combined_unit", "drum_sequencer"] {
        let outcome = report
            .outcomes
            .iter()
            .find(|o| o.fixture_id == required_id)
            .unwrap_or_else(|| panic!("{required_id} fixture must be present in KiCad suite"));
        assert!(
            outcome.drc.is_clean(),
            "{required_id} must pass DRC cleanly: {:?}",
            outcome.drc.violations
        );
        assert!(
            outcome.stats.estimated_heap_bytes.unwrap_or(0) > 0,
            "{required_id} must report non-zero estimated_heap_bytes"
        );
    }
}
