use anyhow::{Context as _, Result};
use pcb_drc::RouteMetrics;
use pcb_harness::{KicadFixture, Scenario};
use serde::{Deserialize, Serialize};

use crate::cli::CliArgs;
use crate::{EngineRun, validate_run_alignment};

fn round_decimals(value: f64, places: u32) -> f64 {
    let scale = 10_f64.powi(places as i32);
    (value * scale).round() / scale
}

#[derive(Serialize)]
struct MetricsReport<'a> {
    repository: &'a str,
    commit: &'a str,
    git_ref: &'a str,
    generated_at: &'a str,
    scenarios: Vec<MetricsScenario<'a>>,
    engines: Vec<MetricsEngine<'a>>,
    kicad_fixtures: Vec<MetricsKicadFixture<'a>>,
}

#[derive(Serialize)]
struct MetricsScenario<'a> {
    id: &'a str,
    description: &'a str,
    width_mm: f64,
    height_mm: f64,
    layers: usize,
    nets: usize,
    pads: usize,
}

#[derive(Serialize)]
struct MetricsEngine<'a> {
    name: &'a str,
    slug: &'a str,
    tagline: &'a str,
    is_baseline: bool,
    passed: usize,
    total: usize,
    total_wirelength_mm: f64,
    total_vias: usize,
    total_drc_violations: usize,
    total_elapsed_ms: f64,
    total_drc_elapsed_ms: f64,
    scenario_peak_heap_bytes: Option<u64>,
    peak_heap_bytes: Option<u64>,
    outcomes: Vec<MetricsScenarioOutcome<'a>>,
}

#[derive(Serialize)]
struct MetricsWidthFidelity {
    under_target_wirelength_mm: f64,
    under_target_track_count: usize,
    wide_net_target_compliance_pct: Option<f64>,
}

impl From<&RouteMetrics> for MetricsWidthFidelity {
    fn from(metrics: &RouteMetrics) -> Self {
        Self {
            under_target_wirelength_mm: round_decimals(metrics.under_target_wirelength_mm, 3),
            under_target_track_count: metrics.under_target_track_count,
            wide_net_target_compliance_pct: metrics
                .wide_net_target_compliance_pct
                .map(|pct| round_decimals(pct, 2)),
        }
    }
}

#[derive(Serialize)]
struct MetricsEmcQuality {
    reference_plane_voids: usize,
    min_zone_fill_ratio: Option<f64>,
    close_parallel_run_mm: f64,
    return_path_coverage_pct: Option<f64>,
    min_poured_net_stitching_vias: Option<usize>,
}

impl From<&RouteMetrics> for MetricsEmcQuality {
    fn from(metrics: &RouteMetrics) -> Self {
        Self {
            reference_plane_voids: metrics.reference_plane_voids,
            min_zone_fill_ratio: metrics.min_zone_fill_ratio.map(|r| round_decimals(r, 4)),
            close_parallel_run_mm: round_decimals(metrics.close_parallel_run_mm, 3),
            return_path_coverage_pct: metrics
                .return_path_coverage_pct
                .map(|pct| round_decimals(pct, 2)),
            min_poured_net_stitching_vias: metrics.min_poured_net_stitching_vias,
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
struct MetricsDiffPairQuality {
    max_intra_pair_skew_mm: Option<f64>,
    min_diff_pair_coupling_pct: Option<f64>,
    max_group_skew_mm: Option<f64>,
}

impl From<&RouteMetrics> for MetricsDiffPairQuality {
    fn from(metrics: &RouteMetrics) -> Self {
        Self {
            max_intra_pair_skew_mm: metrics
                .max_intra_pair_skew_mm
                .map(|mm| round_decimals(mm, 4)),
            min_diff_pair_coupling_pct: metrics
                .min_diff_pair_coupling_pct
                .map(|pct| round_decimals(pct, 2)),
            max_group_skew_mm: metrics.max_group_skew_mm.map(|mm| round_decimals(mm, 4)),
        }
    }
}

#[derive(Serialize)]
struct MetricsPhaseTiming<'a> {
    name: &'a str,
    elapsed_ms: f64,
}

#[derive(Serialize)]
struct MetricsScenarioOutcome<'a> {
    scenario_id: &'a str,
    passed: bool,
    routed_nets: usize,
    total_nets: usize,
    wirelength_mm: f64,
    signal_wirelength_mm: f64,
    poured_net_wirelength_mm: f64,
    #[serde(flatten)]
    width_fidelity: MetricsWidthFidelity,
    #[serde(flatten)]
    emc_quality: MetricsEmcQuality,
    #[serde(flatten)]
    diff_pair_quality: MetricsDiffPairQuality,
    tracks: usize,
    vias: usize,
    signal_via_count: usize,
    stitching_via_count: usize,
    zone_count: usize,
    dead_copper_islands: usize,
    drc_violations: usize,
    drc_warnings: usize,
    iterations: u32,
    elapsed_ms: f64,
    drc_elapsed_ms: f64,
    estimated_heap_bytes: Option<u64>,
    notes: &'a [String],
    phases: Vec<MetricsPhaseTiming<'a>>,
    svg: Option<String>,
    error: Option<&'a str>,
}

#[derive(Serialize)]
struct MetricsKicadFixture<'a> {
    id: &'a str,
    file: &'a str,
    description: &'a str,
    width_mm: f64,
    height_mm: f64,
    layers: usize,
    nets: usize,
    pads: usize,
    expect_pass: bool,
    rule_source: String,
    reference: MetricsKicadReference,
    results: Vec<MetricsKicadResult<'a>>,
}

#[derive(Serialize)]
struct MetricsKicadReference {
    passed: bool,
    routed_nets: usize,
    total_nets: usize,
    wirelength_mm: f64,
    signal_wirelength_mm: f64,
    poured_net_wirelength_mm: f64,
    #[serde(flatten)]
    width_fidelity: MetricsWidthFidelity,
    #[serde(flatten)]
    emc_quality: MetricsEmcQuality,
    #[serde(flatten)]
    diff_pair_quality: MetricsDiffPairQuality,
    tracks: usize,
    vias: usize,
    signal_via_count: usize,
    stitching_via_count: usize,
    zones: usize,
    zone_count: usize,
    dead_copper_islands: usize,
    drc_violations: usize,
    drc_warnings: usize,
    drc_elapsed_ms: f64,
    svg: Option<String>,
}

#[derive(Serialize)]
struct MetricsKicadResult<'a> {
    engine: &'a str,
    slug: &'a str,
    is_baseline: bool,
    expect_pass: bool,
    passed: bool,
    status: &'a str,
    routed_nets: usize,
    total_nets: usize,
    wirelength_mm: f64,
    signal_wirelength_mm: f64,
    poured_net_wirelength_mm: f64,
    #[serde(flatten)]
    width_fidelity: MetricsWidthFidelity,
    #[serde(flatten)]
    emc_quality: MetricsEmcQuality,
    #[serde(flatten)]
    diff_pair_quality: MetricsDiffPairQuality,
    wirelength_delta_mm: f64,
    wirelength_ratio: Option<f64>,
    tracks: usize,
    vias: usize,
    signal_via_count: usize,
    stitching_via_count: usize,
    via_delta: isize,
    zone_count: usize,
    dead_copper_islands: usize,
    drc_violations: usize,
    drc_warnings: usize,
    drc_delta: isize,
    iterations: u32,
    elapsed_ms: f64,
    drc_elapsed_ms: f64,
    estimated_heap_bytes: Option<u64>,
    max_heap_mib: Option<f64>,
    budget_violations: &'a [String],
    notes: &'a [String],
    phases: Vec<MetricsPhaseTiming<'a>>,
    svg: Option<String>,
    error: Option<&'a str>,
}

pub(crate) fn render_metrics_json(
    args: &CliArgs,
    generated_at: &str,
    scenarios_list: &[Scenario],
    kicad_fixtures: &[KicadFixture],
    runs: &[EngineRun],
) -> Result<String> {
    validate_run_alignment(scenarios_list, kicad_fixtures, runs)?;
    let scenarios = scenarios_list
        .iter()
        .map(|sc| MetricsScenario {
            id: sc.id,
            description: sc.description,
            width_mm: round_decimals(sc.board.outline.width().as_mm(), 2),
            height_mm: round_decimals(sc.board.outline.height().as_mm(), 2),
            layers: sc.board.layers.len(),
            nets: sc.board.nets.len(),
            pads: sc.board.pads.len(),
        })
        .collect();

    let engines = runs
        .iter()
        .map(|run| {
            let totals = run.totals();

            let outcomes = run
                .report
                .outcomes
                .iter()
                .map(|o| MetricsScenarioOutcome {
                    scenario_id: &o.scenario_id,
                    passed: o.passed(),
                    routed_nets: o.drc.metrics.routed_nets,
                    total_nets: o.drc.metrics.total_nets,
                    wirelength_mm: round_decimals(o.drc.metrics.total_wirelength_mm, 3),
                    signal_wirelength_mm: round_decimals(o.drc.metrics.signal_wirelength_mm, 3),
                    poured_net_wirelength_mm: round_decimals(
                        o.drc.metrics.poured_net_wirelength_mm,
                        3,
                    ),
                    width_fidelity: MetricsWidthFidelity::from(&o.drc.metrics),
                    emc_quality: MetricsEmcQuality::from(&o.drc.metrics),
                    diff_pair_quality: MetricsDiffPairQuality::from(&o.drc.metrics),
                    tracks: o.drc.metrics.track_count,
                    vias: o.drc.metrics.via_count,
                    signal_via_count: o.drc.metrics.signal_via_count,
                    stitching_via_count: o.drc.metrics.stitching_via_count,
                    zone_count: o.drc.metrics.zone_count,
                    dead_copper_islands: o.drc.metrics.dead_copper_islands,
                    drc_violations: o.drc.error_count(),
                    drc_warnings: o.drc.metrics.drc_warnings,
                    iterations: o.stats.iterations,
                    elapsed_ms: round_decimals(o.stats.elapsed_ms, 3),
                    drc_elapsed_ms: round_decimals(o.drc_elapsed_ms, 3),
                    estimated_heap_bytes: o.stats.estimated_heap_bytes,
                    notes: &o.stats.notes,
                    phases: o
                        .stats
                        .phases
                        .iter()
                        .map(|p| MetricsPhaseTiming {
                            name: &p.name,
                            elapsed_ms: round_decimals(p.elapsed_ms, 3),
                        })
                        .collect(),
                    svg: args
                        .write_svgs()
                        .then(|| format!("{}/{}.svg", run.slug, o.scenario_id)),
                    error: o.error.as_deref(),
                })
                .collect();

            MetricsEngine {
                name: &run.report.router_name,
                slug: &run.slug,
                tagline: run.tagline,
                is_baseline: run.is_baseline,
                passed: totals.passed,
                total: totals.total,
                total_wirelength_mm: round_decimals(totals.total_wirelength_mm, 3),
                total_vias: totals.total_vias,
                total_drc_violations: totals.total_drc_violations,
                total_elapsed_ms: round_decimals(totals.total_elapsed_ms, 3),
                total_drc_elapsed_ms: round_decimals(totals.total_drc_elapsed_ms, 3),
                scenario_peak_heap_bytes: run.scenario_peak_heap_bytes(),
                peak_heap_bytes: run.peak_heap_bytes(),
                outcomes,
            }
        })
        .collect();

    let kicad_fixtures = kicad_fixtures
        .iter()
        .enumerate()
        .map(|(fi, fx)| {
            let file_name = fx
                .path
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("board.kicad_pcb");
            let results = runs
                .iter()
                .map(|run| {
                    let o = &run.fixture_report.outcomes[fi];
                    MetricsKicadResult {
                        engine: &run.report.router_name,
                        slug: &run.slug,
                        is_baseline: run.is_baseline,
                        expect_pass: o.expect_pass,
                        passed: o.passed(),
                        status: o.status(false).label(),
                        routed_nets: o.drc.metrics.routed_nets,
                        total_nets: o.drc.metrics.total_nets,
                        wirelength_mm: round_decimals(o.drc.metrics.total_wirelength_mm, 3),
                        signal_wirelength_mm: round_decimals(o.drc.metrics.signal_wirelength_mm, 3),
                        poured_net_wirelength_mm: round_decimals(
                            o.drc.metrics.poured_net_wirelength_mm,
                            3,
                        ),
                        width_fidelity: MetricsWidthFidelity::from(&o.drc.metrics),
                        emc_quality: MetricsEmcQuality::from(&o.drc.metrics),
                        diff_pair_quality: MetricsDiffPairQuality::from(&o.drc.metrics),
                        wirelength_delta_mm: round_decimals(o.comparison.wirelength_delta_mm, 3),
                        wirelength_ratio: o
                            .comparison
                            .wirelength_ratio
                            .map(|r| round_decimals(r, 4)),
                        tracks: o.drc.metrics.track_count,
                        vias: o.drc.metrics.via_count,
                        signal_via_count: o.drc.metrics.signal_via_count,
                        stitching_via_count: o.drc.metrics.stitching_via_count,
                        via_delta: o.comparison.via_delta,
                        zone_count: o.drc.metrics.zone_count,
                        dead_copper_islands: o.drc.metrics.dead_copper_islands,
                        drc_violations: o.drc.error_count(),
                        drc_warnings: o.drc.metrics.drc_warnings,
                        drc_delta: o.comparison.drc_delta,
                        iterations: o.stats.iterations,
                        elapsed_ms: round_decimals(o.stats.elapsed_ms, 3),
                        drc_elapsed_ms: round_decimals(o.drc_elapsed_ms, 3),
                        estimated_heap_bytes: o.stats.estimated_heap_bytes,
                        max_heap_mib: fx
                            .expectation
                            .for_engine(&run.report.router_name)
                            .max_heap_mib,
                        budget_violations: &o.budget_violations,
                        notes: &o.stats.notes,
                        phases: o
                            .stats
                            .phases
                            .iter()
                            .map(|p| MetricsPhaseTiming {
                                name: &p.name,
                                elapsed_ms: round_decimals(p.elapsed_ms, 3),
                            })
                            .collect(),
                        svg: args
                            .write_svgs()
                            .then(|| format!("kicad/{}/{}.svg", run.slug, fx.id)),
                        error: o.error.as_deref(),
                    }
                })
                .collect();

            MetricsKicadFixture {
                id: &fx.id,
                file: file_name,
                description: &fx.description,
                width_mm: round_decimals(fx.board.outline.width().as_mm(), 2),
                height_mm: round_decimals(fx.board.outline.height().as_mm(), 2),
                layers: fx.board.layers.len(),
                nets: fx.board.nets.len(),
                pads: fx.board.pads.len(),
                expect_pass: fx.expectation.expect_pass,
                rule_source: fx.metadata.rule_source.to_string(),
                reference: MetricsKicadReference {
                    passed: fx.reference_drc.is_clean(),
                    routed_nets: fx.reference_drc.metrics.routed_nets,
                    total_nets: fx.reference_drc.metrics.total_nets,
                    wirelength_mm: round_decimals(fx.reference_drc.metrics.total_wirelength_mm, 3),
                    signal_wirelength_mm: round_decimals(
                        fx.reference_drc.metrics.signal_wirelength_mm,
                        3,
                    ),
                    poured_net_wirelength_mm: round_decimals(
                        fx.reference_drc.metrics.poured_net_wirelength_mm,
                        3,
                    ),
                    width_fidelity: MetricsWidthFidelity::from(&fx.reference_drc.metrics),
                    emc_quality: MetricsEmcQuality::from(&fx.reference_drc.metrics),
                    diff_pair_quality: MetricsDiffPairQuality::from(&fx.reference_drc.metrics),
                    tracks: fx.reference_drc.metrics.track_count,
                    vias: fx.reference_drc.metrics.via_count,
                    signal_via_count: fx.reference_drc.metrics.signal_via_count,
                    stitching_via_count: fx.reference_drc.metrics.stitching_via_count,
                    zones: fx.reference.zones.len(),
                    zone_count: fx.reference_drc.metrics.zone_count,
                    dead_copper_islands: fx.reference_drc.metrics.dead_copper_islands,
                    drc_violations: fx.reference_drc.error_count(),
                    drc_warnings: fx.reference_drc.metrics.drc_warnings,
                    drc_elapsed_ms: round_decimals(fx.reference_drc_elapsed_ms, 3),
                    svg: args
                        .write_svgs()
                        .then(|| format!("kicad-reference/{}.svg", fx.id)),
                },
                results,
            }
        })
        .collect();

    let report = MetricsReport {
        repository: args.repo(),
        commit: args.commit(),
        git_ref: args.git_ref(),
        generated_at,
        scenarios,
        engines,
        kicad_fixtures,
    };

    let mut out =
        serde_json::to_string_pretty(&report).context("failed to serialize metrics JSON")?;
    out.push('\n');
    Ok(out)
}

#[cfg(test)]
mod tests {
    use std::num::NonZeroUsize;

    use pcb_harness::{
        FixtureSuiteReport, HarnessConfig, default_fixtures_dir, load_kicad_fixtures_filtered,
        run_kicad_suite, run_suite, scenarios,
    };
    use pcb_pour::PourPipeline;
    use pcb_router_grid::GridRouter;
    use pcb_svg::SvgOptions;

    use crate::cli::parse_args_from;
    use crate::dashboard::render_dashboard_html;
    use crate::tests::StubRouter;

    use super::*;

    #[test]
    fn render_metrics_and_html_surface_drc_timing_and_heap_bytes() {
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let mut fixture = fixtures.into_iter().next().unwrap();
        fixture.reference_drc_elapsed_ms = 3.21;

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.outcomes[0].drc_elapsed_ms = 0.75;
        report.outcomes[0].stats.estimated_heap_bytes = Some(4_194_304);

        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].drc_elapsed_ms = 1.85;
        fx_report.outcomes[0].reference_drc_elapsed_ms = 3.21;
        fx_report.outcomes[0].stats.estimated_heap_bytes = None;

        let mut runs = vec![EngineRun {
            slug: "stub-router".into(),
            tagline: "stub",
            is_baseline: true,
            report,
            fixture_report: fx_report,
        }];

        let mut args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let fx_slice = std::slice::from_ref(&fixture);

        let json_no_svg =
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        let parsed_no_svg: serde_json::Value = serde_json::from_str(&json_no_svg).unwrap();
        assert_eq!(parsed_no_svg["engines"][0]["total_drc_elapsed_ms"], 0.75);
        assert_eq!(
            parsed_no_svg["engines"][0]["outcomes"][0]["drc_elapsed_ms"],
            0.75
        );
        assert_eq!(
            parsed_no_svg["engines"][0]["outcomes"][0]["estimated_heap_bytes"],
            4_194_304
        );
        assert!(parsed_no_svg["engines"][0]["outcomes"][0]["svg"].is_null());
        assert_eq!(
            parsed_no_svg["kicad_fixtures"][0]["reference"]["drc_elapsed_ms"],
            3.21
        );
        assert!(parsed_no_svg["kicad_fixtures"][0]["reference"]["svg"].is_null());
        assert_eq!(
            parsed_no_svg["kicad_fixtures"][0]["results"][0]["drc_elapsed_ms"],
            1.85
        );
        assert!(parsed_no_svg["kicad_fixtures"][0]["results"][0]["estimated_heap_bytes"].is_null());
        assert!(parsed_no_svg["kicad_fixtures"][0]["results"][0]["svg"].is_null());

        runs[0].fixture_report.outcomes[0]
            .stats
            .estimated_heap_bytes = Some(7_864_320);
        let html_no_svg =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        assert!(html_no_svg.contains("Scenario DRC Time"));
        assert!(html_no_svg.contains("Scenario Peak Heap"));
        assert!(html_no_svg.contains("All-Suite Peak Heap"));
        assert!(html_no_svg.contains("4.0 MiB"));
        assert!(html_no_svg.contains("7.5 MiB"));
        assert!(html_no_svg.contains("drc 3.21ms"));
        assert!(html_no_svg.contains("drc 1.85ms"));
        assert!(!html_no_svg.contains(r#"class="svg-btn""#));

        // Default write_svgs() = true emits SVG paths in JSON and zoom buttons in HTML.
        args.no_svg = false;
        let json_with_svg =
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        let parsed_with_svg: serde_json::Value = serde_json::from_str(&json_with_svg).unwrap();
        assert_eq!(
            parsed_with_svg["engines"][0]["outcomes"][0]["svg"],
            "stub-router/direct_two_pad.svg"
        );
        assert_eq!(
            parsed_with_svg["kicad_fixtures"][0]["reference"]["svg"],
            "kicad-reference/sample_breakout.svg"
        );
        assert_eq!(
            parsed_with_svg["kicad_fixtures"][0]["results"][0]["svg"],
            "kicad/stub-router/sample_breakout.svg"
        );
        assert_eq!(
            parsed_with_svg["kicad_fixtures"][0]["results"][0]["estimated_heap_bytes"],
            7_864_320
        );

        let html_with_svg =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        assert!(html_with_svg.contains(r#"class="svg-btn""#));

        // --no-scenarios omits scenario tables while preserving KiCad section and filter bar.
        runs[0].report.outcomes.clear();
        let html_no_scenarios =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &[], fx_slice, &runs).unwrap();
        assert!(!html_no_scenarios.contains(r#"id="engines-heading""#));
        assert!(!html_no_scenarios.contains(r#"id="matrix-heading""#));
        assert!(html_no_scenarios.contains(r#"id="kicad-heading""#));
        assert!(html_no_scenarios.contains(r#"class="filter-bar""#));
    }

    #[test]
    fn render_metrics_and_html_surface_peak_heap_budgets_and_stats_notes() {
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let mut fixture = fixtures.into_iter().next().unwrap();
        fixture.expectation.max_heap_mib = Some(64.0);

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.outcomes[0].stats.estimated_heap_bytes = Some(524_288); // 512.0 KiB
        report.outcomes[0].stats.notes =
            vec!["iters=2 conflicts=0 pops=140 ns/pop=420 peak_heap=524288B".to_string()];

        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].stats.estimated_heap_bytes = Some(12 * 1024 * 1024); // 12.0 MiB
        fx_report.outcomes[0].stats.notes = vec![
            "iters=4 conflicts=0 unrouted=0 pops=900 ns/pop=510 peak_heap=12582912B".to_string(),
            "pour: zones=1 stitch=2".to_string(),
        ];

        let runs = vec![EngineRun {
            slug: "shape-pathfinder".into(),
            tagline: "shape",
            is_baseline: false,
            report,
            fixture_report: fx_report,
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let fx_slice = std::slice::from_ref(&fixture);

        let json_str =
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();
        assert_eq!(parsed["engines"][0]["scenario_peak_heap_bytes"], 524_288);
        assert_eq!(parsed["engines"][0]["peak_heap_bytes"], 12 * 1024 * 1024);
        assert_eq!(
            parsed["engines"][0]["outcomes"][0]["notes"][0],
            "iters=2 conflicts=0 pops=140 ns/pop=420 peak_heap=524288B"
        );
        assert_eq!(
            parsed["kicad_fixtures"][0]["results"][0]["max_heap_mib"],
            64.0
        );
        assert_eq!(
            parsed["kicad_fixtures"][0]["results"][0]["notes"][0],
            "iters=4 conflicts=0 unrouted=0 pops=900 ns/pop=510 peak_heap=12582912B"
        );
        assert_eq!(
            parsed["kicad_fixtures"][0]["results"][0]["notes"][1],
            "pour: zones=1 stitch=2"
        );

        let html =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        assert!(html.contains("512.0 KiB"));
        assert!(html.contains("12.0 MiB / 64 MiB"));
        assert!(html.contains(r#"class="delta-good">12.0 MiB / 64 MiB</span>"#));
        assert!(html.contains("iters=2 conflicts=0 pops=140 ns/pop=420 peak_heap=524288B"));
        assert!(
            html.contains("iters=4 conflicts=0 unrouted=0 pops=900 ns/pop=510 peak_heap=12582912B")
        );
        assert!(html.contains("pour: zones=1 stitch=2"));
    }

    #[test]
    fn render_metrics_and_html_surface_poured_board_breakdowns() {
        let sc = vec![scenarios::two_layer_gnd_stitching()];
        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let router = PourPipeline::new(GridRouter::default());
        let report = run_suite(&router, &sc, &cfg);
        assert!(report.all_passed());
        assert!(report.outcomes[0].drc.metrics.zone_count >= 1);
        assert!(report.outcomes[0].drc.metrics.stitching_via_count >= 1);

        let console = report.summary_table();
        assert!(console.contains("sig_vias="));
        assert!(console.contains("stitch="));
        assert!(console.contains("zones="));
        assert!(console.contains("dead="));
        assert!(console.contains("warn="));

        let runs = vec![EngineRun {
            slug: "grid-pathfinder".into(),
            tagline: "poured",
            is_baseline: false,
            report,
            fixture_report: FixtureSuiteReport {
                router_name: "grid-pathfinder".into(),
                outcomes: Vec::new(),
            },
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();

        let json_str = render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, &[], &runs).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();
        let o = &parsed["engines"][0]["outcomes"][0];
        assert!(o["signal_wirelength_mm"].is_number());
        assert!(o["poured_net_wirelength_mm"].is_number());
        assert!(o["signal_via_count"].is_number());
        assert!(o["stitching_via_count"].as_u64().unwrap() >= 1);
        assert!(o["zone_count"].as_u64().unwrap() >= 1);
        assert_eq!(o["dead_copper_islands"], 0);
        assert_eq!(o["drc_warnings"], 0);

        let html = render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, &[], &runs).unwrap();
        assert!(html.contains("sig/pour "));
        assert!(html.contains("sig_vias "));
        assert!(html.contains("stitch "));
        assert!(html.contains("zones "));
        assert!(html.contains("dead 0"));
        assert!(html.contains("warn 0"));
    }

    #[test]
    fn render_metrics_and_html_surface_width_fidelity_metrics() {
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let mut fixture = fixtures.into_iter().next().unwrap();
        fixture.reference_drc.metrics.under_target_wirelength_mm = 1.25;
        fixture.reference_drc.metrics.under_target_track_count = 2;
        fixture.reference_drc.metrics.wide_net_target_compliance_pct = Some(87.5);

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.outcomes[0].drc.metrics.under_target_wirelength_mm = 0.75;
        report.outcomes[0].drc.metrics.under_target_track_count = 1;
        report.outcomes[0]
            .drc
            .metrics
            .wide_net_target_compliance_pct = Some(92.345);

        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].drc.metrics.under_target_wirelength_mm = 2.5;
        fx_report.outcomes[0].drc.metrics.under_target_track_count = 3;
        fx_report.outcomes[0]
            .drc
            .metrics
            .wide_net_target_compliance_pct = Some(75.0);

        let runs = vec![EngineRun {
            slug: "naive-straight".into(),
            tagline: "baseline",
            is_baseline: true,
            report,
            fixture_report: fx_report,
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let fx_slice = std::slice::from_ref(&fixture);

        let json_str =
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();

        let sc_out = &parsed["engines"][0]["outcomes"][0];
        assert_eq!(sc_out["under_target_wirelength_mm"], 0.75);
        assert_eq!(sc_out["under_target_track_count"], 1);
        assert_eq!(sc_out["wide_net_target_compliance_pct"], 92.35);

        let ref_out = &parsed["kicad_fixtures"][0]["reference"];
        assert_eq!(ref_out["under_target_wirelength_mm"], 1.25);
        assert_eq!(ref_out["under_target_track_count"], 2);
        assert_eq!(ref_out["wide_net_target_compliance_pct"], 87.5);

        let fx_out = &parsed["kicad_fixtures"][0]["results"][0];
        assert_eq!(fx_out["under_target_wirelength_mm"], 2.5);
        assert_eq!(fx_out["under_target_track_count"], 3);
        assert_eq!(fx_out["wide_net_target_compliance_pct"], 75.0);

        let html =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        assert!(html.contains("under_target 0.75mm (1) · wide_ok 92.3%"));
        assert!(html.contains("under_target 1.25mm (2) · wide_ok 87.5%"));
        assert!(html.contains("under_target 2.50mm (3) · wide_ok 75.0%"));
    }

    #[test]
    fn render_metrics_serializes_phases_for_scenarios_and_kicad_fixtures() {
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let fixture = fixtures.into_iter().next().unwrap();

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = vec![scenarios::direct_two_pad()];
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.outcomes[0].stats.phases = vec![
            pcb_core::PhaseTiming {
                name: "shape.init".into(),
                elapsed_ms: 1.23456,
            },
            pcb_core::PhaseTiming {
                name: "shape.pathfinder".into(),
                elapsed_ms: 9.8764,
            },
        ];

        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].stats.phases = vec![
            pcb_core::PhaseTiming {
                name: "pour.stage0_fanout".into(),
                elapsed_ms: 0.5,
            },
            pcb_core::PhaseTiming {
                name: "pour.stage2_initial_fill".into(),
                elapsed_ms: 12.3456,
            },
        ];

        let runs = vec![EngineRun {
            slug: "stub-router".into(),
            tagline: "stub",
            is_baseline: false,
            report,
            fixture_report: fx_report,
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();

        let json_str = render_metrics_json(
            &args,
            "2026-01-01T00:00:00Z",
            &sc,
            std::slice::from_ref(&fixture),
            &runs,
        )
        .unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();

        let sc_phases = parsed["engines"][0]["outcomes"][0]["phases"]
            .as_array()
            .expect("scenario phases array");
        assert_eq!(sc_phases.len(), 2);
        assert_eq!(sc_phases[0]["name"], "shape.init");
        assert_eq!(sc_phases[0]["elapsed_ms"], 1.235);
        assert_eq!(sc_phases[1]["name"], "shape.pathfinder");
        assert_eq!(sc_phases[1]["elapsed_ms"], 9.876);

        let fx_phases = parsed["kicad_fixtures"][0]["results"][0]["phases"]
            .as_array()
            .expect("kicad fixture phases array");
        assert_eq!(fx_phases.len(), 2);
        assert_eq!(fx_phases[0]["name"], "pour.stage0_fanout");
        assert_eq!(fx_phases[0]["elapsed_ms"], 0.5);
        assert_eq!(fx_phases[1]["name"], "pour.stage2_initial_fill");
        assert_eq!(fx_phases[1]["elapsed_ms"], 12.346);
    }

    #[test]
    fn render_metrics_emits_scenario_error_and_per_engine_expect_pass() {
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let mut fixture = fixtures.into_iter().next().unwrap();
        fixture.expectation.expect_pass = true;
        fixture.expectation.engines.insert(
            "stub-router".to_string(),
            pcb_harness::EngineFixtureOverride {
                expect_pass: Some(false),
                ..Default::default()
            },
        );

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = vec![scenarios::direct_two_pad()];
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.outcomes[0].error = Some("simulated synthetic failure".to_string());
        let fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        assert!(!fx_report.outcomes[0].expect_pass);

        let runs = vec![EngineRun {
            slug: "stub-router".into(),
            tagline: "stub",
            is_baseline: false,
            report,
            fixture_report: fx_report,
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();

        let json_str = render_metrics_json(
            &args,
            "2026-01-01T00:00:00Z",
            &sc,
            std::slice::from_ref(&fixture),
            &runs,
        )
        .unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();
        assert_eq!(
            parsed["engines"][0]["outcomes"][0]["error"],
            "simulated synthetic failure"
        );
        assert_eq!(parsed["kicad_fixtures"][0]["expect_pass"], true);
        assert_eq!(
            parsed["kicad_fixtures"][0]["results"][0]["expect_pass"],
            false
        );
    }

    #[test]
    fn render_metrics_and_html_reject_misaligned_scenario_and_fixture_outcomes() {
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let fixture = fixtures.into_iter().next().unwrap();
        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = vec![scenarios::direct_two_pad()];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let fx_slice = std::slice::from_ref(&fixture);

        let make_run = || EngineRun {
            slug: "stub-router".into(),
            tagline: "stub",
            is_baseline: false,
            report: run_suite(&StubRouter, &sc, &cfg),
            fixture_report: run_kicad_suite(&StubRouter, fx_slice, &cfg),
        };

        // 1. Mismatched scenario outcome count (0 outcomes vs 1 scenario).
        let mut bad_sc_len = vec![make_run()];
        bad_sc_len[0].report.outcomes.clear();
        for err in [
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_sc_len)
                .unwrap_err(),
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_sc_len)
                .unwrap_err(),
        ] {
            let msg = err.to_string();
            assert!(
                msg.contains("stub-router") && msg.contains("0 scenario outcomes, expected 1"),
                "unexpected error: {msg}"
            );
        }

        // 2. Mismatched scenario outcome ID order.
        let mut bad_sc_id = vec![make_run()];
        bad_sc_id[0].report.outcomes[0].scenario_id = "wrong_scenario".to_string();
        for err in [
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_sc_id)
                .unwrap_err(),
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_sc_id)
                .unwrap_err(),
        ] {
            let msg = err.to_string();
            assert!(
                msg.contains("stub-router")
                    && msg.contains("wrong_scenario")
                    && msg.contains("direct_two_pad"),
                "unexpected error: {msg}"
            );
        }

        // 3. Mismatched KiCad fixture outcome count (0 outcomes vs 1 fixture).
        let mut bad_fx_len = vec![make_run()];
        bad_fx_len[0].fixture_report.outcomes.clear();
        for err in [
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_fx_len)
                .unwrap_err(),
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_fx_len)
                .unwrap_err(),
        ] {
            let msg = err.to_string();
            assert!(
                msg.contains("stub-router") && msg.contains("0 KiCad fixture outcomes, expected 1"),
                "unexpected error: {msg}"
            );
        }

        // 4. Mismatched KiCad fixture outcome ID order.
        let mut bad_fx_id = vec![make_run()];
        bad_fx_id[0].fixture_report.outcomes[0].fixture_id = "wrong_fixture".to_string();
        for err in [
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_fx_id)
                .unwrap_err(),
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &bad_fx_id)
                .unwrap_err(),
        ] {
            let msg = err.to_string();
            assert!(
                msg.contains("stub-router")
                    && msg.contains("wrong_fixture")
                    && msg.contains("sample_breakout"),
                "unexpected error: {msg}"
            );
        }
    }

    #[test]
    fn render_metrics_and_html_surface_emc_quality_metrics() {
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let mut fixture = fixtures.into_iter().next().unwrap();
        fixture.reference_drc.metrics.reference_plane_voids = 2;
        fixture.reference_drc.metrics.min_zone_fill_ratio = Some(0.81234);
        fixture.reference_drc.metrics.close_parallel_run_mm = 4.5678;
        fixture.reference_drc.metrics.return_path_coverage_pct = Some(66.666);
        fixture.reference_drc.metrics.min_poured_net_stitching_vias = Some(3);

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.outcomes[0].drc.metrics.reference_plane_voids = 1;
        report.outcomes[0].drc.metrics.min_zone_fill_ratio = Some(0.5);
        report.outcomes[0].drc.metrics.close_parallel_run_mm = 5.1256;
        report.outcomes[0].drc.metrics.return_path_coverage_pct = Some(83.334);
        report.outcomes[0].drc.metrics.min_poured_net_stitching_vias = Some(4);

        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].drc.metrics.reference_plane_voids = 0;
        fx_report.outcomes[0].drc.metrics.min_zone_fill_ratio = None;
        fx_report.outcomes[0].drc.metrics.close_parallel_run_mm = 0.0;
        fx_report.outcomes[0].drc.metrics.return_path_coverage_pct = None;
        fx_report.outcomes[0]
            .drc
            .metrics
            .min_poured_net_stitching_vias = None;

        let runs = vec![EngineRun {
            slug: "stub-router".into(),
            tagline: "stub",
            is_baseline: true,
            report,
            fixture_report: fx_report,
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let fx_slice = std::slice::from_ref(&fixture);

        let json_str =
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();

        let sc_out = &parsed["engines"][0]["outcomes"][0];
        assert_eq!(sc_out["reference_plane_voids"], 1);
        assert_eq!(sc_out["min_zone_fill_ratio"], 0.5);
        assert_eq!(sc_out["close_parallel_run_mm"], 5.126);
        assert_eq!(sc_out["return_path_coverage_pct"], 83.33);
        assert_eq!(sc_out["min_poured_net_stitching_vias"], 4);

        let ref_out = &parsed["kicad_fixtures"][0]["reference"];
        assert_eq!(ref_out["reference_plane_voids"], 2);
        assert_eq!(ref_out["min_zone_fill_ratio"], 0.8123);
        assert_eq!(ref_out["close_parallel_run_mm"], 4.568);
        assert_eq!(ref_out["return_path_coverage_pct"], 66.67);
        assert_eq!(ref_out["min_poured_net_stitching_vias"], 3);

        let fx_out = &parsed["kicad_fixtures"][0]["results"][0];
        assert_eq!(fx_out["reference_plane_voids"], 0);
        assert!(fx_out["min_zone_fill_ratio"].is_null());
        assert_eq!(fx_out["close_parallel_run_mm"], 0.0);
        assert!(fx_out["return_path_coverage_pct"].is_null());
        assert!(fx_out["min_poured_net_stitching_vias"].is_null());

        let html =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        assert!(html.contains("voids 1 · fill 50.0% · par 5.13mm · rp 83.3% · min_stitch 4"));
        assert!(html.contains("voids 2 · fill 81.2% · par 4.57mm · rp 66.7% · min_stitch 3"));
    }

    #[test]
    fn render_metrics_and_html_surface_diff_pair_quality_metrics() {
        // Direct JSON round-trip for both null and populated MetricsDiffPairQuality values.
        let empty_dp = MetricsDiffPairQuality::from(&RouteMetrics::default());
        let empty_json = serde_json::to_string(&empty_dp).unwrap();
        let empty_val: serde_json::Value = serde_json::from_str(&empty_json).unwrap();
        assert!(empty_val["max_intra_pair_skew_mm"].is_null());
        assert!(empty_val["min_diff_pair_coupling_pct"].is_null());
        assert!(empty_val["max_group_skew_mm"].is_null());
        let empty_roundtrip: MetricsDiffPairQuality = serde_json::from_str(&empty_json).unwrap();
        assert_eq!(empty_roundtrip, empty_dp);

        let populated_metrics = RouteMetrics {
            max_intra_pair_skew_mm: Some(0.01236),
            min_diff_pair_coupling_pct: Some(98.765),
            max_group_skew_mm: Some(0.04564),
            ..Default::default()
        };
        let pop_dp = MetricsDiffPairQuality::from(&populated_metrics);
        let pop_json = serde_json::to_string(&pop_dp).unwrap();
        let pop_roundtrip: MetricsDiffPairQuality = serde_json::from_str(&pop_json).unwrap();
        assert_eq!(pop_roundtrip, pop_dp);
        assert_eq!(pop_roundtrip.max_intra_pair_skew_mm, Some(0.0124));
        assert_eq!(pop_roundtrip.min_diff_pair_coupling_pct, Some(98.77));
        assert_eq!(pop_roundtrip.max_group_skew_mm, Some(0.0456));

        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let mut fixture = fixtures.into_iter().next().unwrap();
        fixture.reference_drc.metrics.max_intra_pair_skew_mm = Some(0.02512);
        fixture.reference_drc.metrics.min_diff_pair_coupling_pct = Some(91.234);
        fixture.reference_drc.metrics.max_group_skew_mm = Some(0.08126);

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.outcomes[0].drc.metrics.max_intra_pair_skew_mm = Some(0.00844);
        report.outcomes[0].drc.metrics.min_diff_pair_coupling_pct = Some(99.126);
        report.outcomes[0].drc.metrics.max_group_skew_mm = None;

        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].drc.metrics.max_intra_pair_skew_mm = None;
        fx_report.outcomes[0].drc.metrics.min_diff_pair_coupling_pct = None;
        fx_report.outcomes[0].drc.metrics.max_group_skew_mm = None;

        let runs = vec![EngineRun {
            slug: "stub-router".into(),
            tagline: "stub",
            is_baseline: true,
            report,
            fixture_report: fx_report,
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let fx_slice = std::slice::from_ref(&fixture);

        let json_str =
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();

        let sc_out = &parsed["engines"][0]["outcomes"][0];
        assert_eq!(sc_out["max_intra_pair_skew_mm"], 0.0084);
        assert_eq!(sc_out["min_diff_pair_coupling_pct"], 99.13);
        assert!(sc_out["max_group_skew_mm"].is_null());

        let ref_out = &parsed["kicad_fixtures"][0]["reference"];
        assert_eq!(ref_out["max_intra_pair_skew_mm"], 0.0251);
        assert_eq!(ref_out["min_diff_pair_coupling_pct"], 91.23);
        assert_eq!(ref_out["max_group_skew_mm"], 0.0813);

        let fx_out = &parsed["kicad_fixtures"][0]["results"][0];
        assert!(fx_out["max_intra_pair_skew_mm"].is_null());
        assert!(fx_out["min_diff_pair_coupling_pct"].is_null());
        assert!(fx_out["max_group_skew_mm"].is_null());

        let html =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs).unwrap();
        assert!(html.contains("· dp: skew 0.008mm · coup 99.1%"));
        assert!(html.contains("· dp: skew 0.025mm · coup 91.2% · grp 0.081mm"));
        // The KiCad engine outcome has all three None, so its card-stats must omit `dp:`.
        let kicad_card_stats: Vec<&str> = html
            .lines()
            .filter(|l| l.contains(r#"<div class="card-stats">"#))
            .collect();
        assert_eq!(kicad_card_stats.len(), 3);
        assert!(kicad_card_stats[0].contains("· dp: skew 0.008mm · coup 99.1%"));
        assert!(kicad_card_stats[1].contains("· dp: skew 0.025mm · coup 91.2% · grp 0.081mm"));
        assert!(
            !kicad_card_stats[2].contains("dp:"),
            "non-diff-pair outcome must omit dp badge: {}",
            kicad_card_stats[2]
        );
    }
}
