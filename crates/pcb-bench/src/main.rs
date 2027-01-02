use std::collections::HashSet;
use std::fs;
use std::path::Path;

use anyhow::{Context as _, Result, bail, ensure};
use clap::Parser as _;
use pcb_core::Router;
use pcb_harness::{
    FixtureSuiteReport, HarnessConfig, KicadExportOptions, KicadFixture, Scenario, SuiteReport,
    load_kicad_fixtures_filtered, run_kicad_suite, run_suite, sanitize_path_segment, scenarios,
    try_write_reference_svg,
};
use pcb_pour::{EmiStitchingConfig, PourPipeline, PourPipelineConfig};
use pcb_router_grid::GridRouter;
use pcb_router_shape::ShapeRouter;
use pcb_svg::SvgOptions;

mod cli;
mod dashboard;
mod metrics;

use cli::{CliArgs, current_unix_timestamp, format_unix_timestamp, resolve_build_timestamp};
use dashboard::render_dashboard_html;
use metrics::render_metrics_json;

struct RegisteredEngine {
    router: Box<dyn Router>,
    tagline: &'static str,
    is_baseline: bool,
}

pub(crate) struct EngineRun {
    pub(crate) slug: String,
    pub(crate) tagline: &'static str,
    pub(crate) is_baseline: bool,
    pub(crate) report: SuiteReport,
    pub(crate) fixture_report: FixtureSuiteReport,
}

pub(crate) struct EngineTotals {
    pub(crate) passed: usize,
    pub(crate) total: usize,
    pub(crate) total_wirelength_mm: f64,
    pub(crate) total_vias: usize,
    pub(crate) total_drc_violations: usize,
    pub(crate) total_elapsed_ms: f64,
    pub(crate) total_drc_elapsed_ms: f64,
}

impl EngineRun {
    pub(crate) fn totals(&self) -> EngineTotals {
        let outcomes = &self.report.outcomes;
        EngineTotals {
            passed: outcomes.iter().filter(|o| o.passed()).count(),
            total: outcomes.len(),
            total_wirelength_mm: outcomes
                .iter()
                .map(|o| o.drc.metrics.total_wirelength_mm)
                .sum(),
            total_vias: outcomes.iter().map(|o| o.drc.metrics.via_count).sum(),
            total_drc_violations: outcomes.iter().map(|o| o.drc.error_count()).sum(),
            total_elapsed_ms: outcomes.iter().map(|o| o.stats.elapsed_ms).sum(),
            total_drc_elapsed_ms: outcomes.iter().map(|o| o.drc_elapsed_ms).sum(),
        }
    }

    pub(crate) fn scenario_peak_heap_bytes(&self) -> Option<u64> {
        self.report
            .outcomes
            .iter()
            .filter_map(|o| o.stats.estimated_heap_bytes)
            .max()
    }

    pub(crate) fn peak_heap_bytes(&self) -> Option<u64> {
        self.scenario_peak_heap_bytes()
            .into_iter()
            .chain(
                self.fixture_report
                    .outcomes
                    .iter()
                    .filter_map(|o| o.stats.estimated_heap_bytes),
            )
            .max()
    }
}

/// Validate that every `EngineRun` aligns 1:1 with `scenarios_list` and `kicad_fixtures`
/// in both length and identifier order before positional rendering.
pub(crate) fn validate_run_alignment(
    scenarios_list: &[Scenario],
    kicad_fixtures: &[KicadFixture],
    runs: &[EngineRun],
) -> Result<()> {
    for run in runs {
        ensure!(
            run.report.outcomes.len() == scenarios_list.len(),
            "engine '{}' produced {} scenario outcomes, expected {}",
            run.report.router_name,
            run.report.outcomes.len(),
            scenarios_list.len()
        );
        for (idx, (outcome, scenario)) in run
            .report
            .outcomes
            .iter()
            .zip(scenarios_list.iter())
            .enumerate()
        {
            ensure!(
                outcome.scenario_id == scenario.id,
                "engine '{}' scenario outcome[{idx}] id '{}' does not match expected '{}'",
                run.report.router_name,
                outcome.scenario_id,
                scenario.id
            );
        }

        ensure!(
            run.fixture_report.outcomes.len() == kicad_fixtures.len(),
            "engine '{}' produced {} KiCad fixture outcomes, expected {}",
            run.report.router_name,
            run.fixture_report.outcomes.len(),
            kicad_fixtures.len()
        );
        for (idx, (outcome, fixture)) in run
            .fixture_report
            .outcomes
            .iter()
            .zip(kicad_fixtures.iter())
            .enumerate()
        {
            ensure!(
                outcome.fixture_id == fixture.id,
                "engine '{}' KiCad fixture outcome[{idx}] id '{}' does not match expected '{}'",
                run.report.router_name,
                outcome.fixture_id,
                fixture.id
            );
        }
    }
    Ok(())
}

/// Load the effective [`PourPipelineConfig`] from CLI flags (`None` when `--no-pour` is set).
fn load_pour_config(args: &CliArgs) -> Result<Option<PourPipelineConfig>> {
    if args.no_pour {
        return Ok(None);
    }
    let mut cfg = match &args.pour_config {
        Some(path) => {
            let raw = fs::read_to_string(path)
                .with_context(|| format!("failed to read --pour-config {}", path.display()))?;
            serde_json::from_str::<PourPipelineConfig>(&raw)
                .with_context(|| format!("failed to parse --pour-config {}", path.display()))?
        }
        None => PourPipelineConfig::default(),
    };
    if args.emi_stitch {
        cfg.emi = EmiStitchingConfig::recommended();
    } else if args.no_emi_stitch {
        cfg.emi = EmiStitchingConfig::disabled();
    }
    Ok(Some(cfg))
}

/// Register every routing engine to benchmark and compare on the evidence site.
/// Add future crates (e.g. `pcb-router-topo`) here.
fn registered_engines(pour_config: Option<PourPipelineConfig>) -> Vec<RegisteredEngine> {
    match pour_config {
        Some(cfg) => vec![
            RegisteredEngine {
                router: Box::new(PourPipeline::with_config(
                    GridRouter::default(),
                    cfg.clone(),
                )),
                tagline: "Multi-layer octilinear A* with PathFinder negotiated congestion, Plane Fanout & copper pour pipeline",
                is_baseline: false,
            },
            RegisteredEngine {
                router: Box::new(PourPipeline::with_config(ShapeRouter::default(), cfg)),
                tagline: "Gridless Hybrid C2 continuous octilinear A* with PathFinder negotiated congestion, Plane Fanout & copper pour pipeline",
                is_baseline: false,
            },
        ],
        None => vec![
            RegisteredEngine {
                router: Box::new(GridRouter::default()),
                tagline: "Multi-layer octilinear A* with PathFinder negotiated congestion & dog-bone via fanout (un-poured)",
                is_baseline: false,
            },
            RegisteredEngine {
                router: Box::new(ShapeRouter::default()),
                tagline: "Gridless Hybrid C2 continuous octilinear A* with PathFinder negotiated congestion (un-poured)",
                is_baseline: false,
            },
        ],
    }
}

/// Filter `engines` according to repeatable `--engine <NAME>` CLI flags.
///
/// When `filters` is empty, all registered engines are returned unchanged.
/// If any requested engine name is not registered, returns a clear error listing
/// the unknown name(s) and all available registered engine names.
fn select_engines(
    engines: Vec<RegisteredEngine>,
    filters: &[String],
) -> Result<Vec<RegisteredEngine>> {
    if filters.is_empty() {
        return Ok(engines);
    }

    let available: Vec<&str> = engines.iter().map(|e| e.router.name()).collect();
    let mut unknown = Vec::new();
    for name in filters {
        if !available.contains(&name.as_str()) && !unknown.contains(&name.as_str()) {
            unknown.push(name.as_str());
        }
    }
    if !unknown.is_empty() {
        bail!(
            "unknown --engine value(s): {} (available: {})",
            unknown.join(", "),
            available.join(", "),
        );
    }

    Ok(engines
        .into_iter()
        .filter(|e| filters.iter().any(|f| f == e.router.name()))
        .collect())
}

fn write_file(path: &Path, content: &str) -> Result<()> {
    fs::write(path, content).with_context(|| format!("failed to write {}", path.display()))
}

/// Evaluate whether a non-baseline engine satisfies `--strict` requirements:
/// - All synthetic scenarios must pass DRC cleanly (`error.is_none() && drc.is_clean()`).
/// - All `pour_scenarios()` outcomes must additionally satisfy
///   `pcb_harness::pour_outcome_is_clean` (zero `DeadCopperIsland` / `LayerRoleViolation`
///   warnings, matching `pcb_harness::assert_pour_suite_clean`).
/// - All KiCad fixtures must satisfy their manifest expectations (`expect_pass: true` must pass
///   cleanly and meet all budgets; `expect_pass: false` is tracked as `XFAIL`).
fn engine_passes_strict(
    report: &SuiteReport,
    pour_scenario_ids: &HashSet<&str>,
    fixture_report: &FixtureSuiteReport,
) -> bool {
    let scenarios_ok = report.outcomes.iter().all(|o| {
        if pour_scenario_ids.contains(o.scenario_id.as_str()) {
            pcb_harness::pour_outcome_is_clean(o)
        } else {
            o.passed()
        }
    });
    scenarios_ok && fixture_report.meets_expectations(false)
}

/// Ensure every expected SVG and gallery artifact was written to disk when SVG output is enabled,
/// preventing broken links in `metrics.json` and `index.html`.
fn verify_svg_outputs(
    args: &CliArgs,
    report: &SuiteReport,
    fixture_report: &FixtureSuiteReport,
) -> Result<()> {
    if !args.write_svgs() {
        return Ok(());
    }
    if !report.outcomes.is_empty() && report.gallery_path.is_none() {
        bail!(
            "failed to write SVG gallery index.html for engine '{}'",
            report.router_name
        );
    }
    for outcome in &report.outcomes {
        if outcome.svg_path.is_none() {
            bail!(
                "failed to write scenario SVG for engine '{}' scenario '{}'",
                outcome.router_name,
                outcome.scenario_id
            );
        }
    }
    for outcome in &fixture_report.outcomes {
        if outcome.svg_path.is_none() {
            bail!(
                "failed to write KiCad fixture SVG for engine '{}' fixture '{}'",
                outcome.router_name,
                outcome.fixture_id
            );
        }
    }
    Ok(())
}

/// Ensure every non-error KiCad fixture outcome wrote its `.kicad_pcb` export when
/// `--export-kicad` is enabled.
fn verify_kicad_exports(args: &CliArgs, fixture_report: &FixtureSuiteReport) -> Result<()> {
    if args.export_kicad.is_none() {
        return Ok(());
    }
    for outcome in &fixture_report.outcomes {
        if outcome.error.is_none() && outcome.kicad_export_path.is_none() {
            bail!(
                "failed to export KiCad PCB for engine '{}' fixture '{}'",
                outcome.router_name,
                outcome.fixture_id
            );
        }
    }
    Ok(())
}

fn main() -> Result<()> {
    let mut args = CliArgs::parse();
    args.resolve_git_metadata();

    let build_unix_secs = resolve_build_timestamp(
        args.timestamp,
        std::env::var("SOURCE_DATE_EPOCH").ok().as_deref(),
        current_unix_timestamp,
    )?;
    let generated_at = format_unix_timestamp(build_unix_secs);

    let pour_config = load_pour_config(&args)?;
    let engines = select_engines(registered_engines(pour_config), &args.engine_filters)?;

    fs::create_dir_all(&args.out_dir)
        .with_context(|| format!("failed to create {}", args.out_dir.display()))?;

    let pour_scenarios_list = scenarios::pour_scenarios();
    let pour_scenario_ids: HashSet<&'static str> =
        pour_scenarios_list.iter().map(|s| s.id).collect();
    let scenarios_list = if args.run_scenarios() {
        let mut list = scenarios::all_scenarios();
        list.extend(pour_scenarios_list);
        list
    } else {
        Vec::new()
    };
    let kicad_fixtures = match args.fixtures_dir() {
        Some(dir) => {
            let loaded = load_kicad_fixtures_filtered(&dir, &args.fixture_filters)
                .map_err(anyhow::Error::msg)
                .with_context(|| format!("failed to load KiCad fixtures from {}", dir.display()))?;
            if loaded.is_empty() {
                bail!("no KiCad fixtures loaded from {}", dir.display());
            }
            loaded
        }
        None => Vec::new(),
    };

    let jobs = args.effective_jobs();
    let kicad_export_dir = args.export_kicad.clone();
    let kicad_export_options = KicadExportOptions {
        emit_zone_fills: args.export_kicad_fills,
        ..KicadExportOptions::default()
    };
    if let Some(dir) = &kicad_export_dir {
        fs::create_dir_all(dir).with_context(|| format!("failed to create {}", dir.display()))?;
    }
    let suite_cfg = if args.write_svgs() {
        let cfg = HarnessConfig {
            output_dir: Some(args.out_dir.clone()),
            svg_options: SvgOptions::default(),
            write_reference_svgs: true,
            jobs,
            kicad_export_dir,
            kicad_export_options,
        };
        for fx in &kicad_fixtures {
            try_write_reference_svg(fx, &cfg).with_context(|| {
                format!("failed to write reference SVG for fixture '{}'", fx.id)
            })?;
        }
        HarnessConfig {
            write_reference_svgs: false,
            ..cfg
        }
    } else {
        HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs,
            kicad_export_dir,
            kicad_export_options,
        }
    };

    let mut runs = Vec::with_capacity(engines.len());
    let mut any_non_baseline_failed = false;

    for eng in engines {
        let report = if args.run_scenarios() {
            let report = run_suite(eng.router.as_ref(), &scenarios_list, &suite_cfg);
            println!("{}", report.summary_table());
            report
        } else {
            SuiteReport {
                router_name: eng.router.name().to_string(),
                outcomes: Vec::new(),
                gallery_path: None,
            }
        };

        let fixture_report = run_kicad_suite(eng.router.as_ref(), &kicad_fixtures, &suite_cfg);
        if !kicad_fixtures.is_empty() {
            println!("{}", fixture_report.summary_table(false));
        }

        verify_svg_outputs(&args, &report, &fixture_report)?;
        verify_kicad_exports(&args, &fixture_report)?;

        if !eng.is_baseline
            && args.strict
            && !engine_passes_strict(&report, &pour_scenario_ids, &fixture_report)
        {
            any_non_baseline_failed = true;
        }
        let slug = sanitize_path_segment(&report.router_name);
        runs.push(EngineRun {
            slug,
            tagline: eng.tagline,
            is_baseline: eng.is_baseline,
            report,
            fixture_report,
        });
    }

    let metrics_json = render_metrics_json(
        &args,
        &generated_at,
        &scenarios_list,
        &kicad_fixtures,
        &runs,
    )?;
    let dashboard_html = render_dashboard_html(
        &args,
        &generated_at,
        &scenarios_list,
        &kicad_fixtures,
        &runs,
    )?;

    write_file(&args.out_dir.join("metrics.json"), &metrics_json)?;
    write_file(&args.out_dir.join("index.html"), &dashboard_html)?;
    write_file(&args.out_dir.join(".nojekyll"), "")?;

    println!(
        "Published static evidence site to: {}",
        args.out_dir.join("index.html").display()
    );
    if let Some(export_dir) = &args.export_kicad {
        println!("Exported routed KiCad PCBs to: {}", export_dir.display());
    }

    if args.strict && any_non_baseline_failed {
        bail!("one or more non-baseline routing engines failed DRC (--strict)");
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use std::num::NonZeroUsize;
    use std::path::PathBuf;
    use std::process::Command;

    use clap::error::ErrorKind;

    use crate::cli::parse_args_from;

    use super::*;

    #[derive(Copy, Clone, Debug, Default)]
    pub(crate) struct StubRouter;

    impl Router for StubRouter {
        fn name(&self) -> &str {
            "stub-router"
        }

        fn route(
            &self,
            board: &pcb_core::Board,
        ) -> Result<pcb_core::RouteOutput, pcb_core::RouteError> {
            board.validate()?;
            let top_layer = board
                .top_layer()
                .expect("validated board has at least one copper layer");
            let mut sol = pcb_core::RoutingSolution::new();
            for net in &board.nets {
                let pads: Vec<_> = board.pads_on_net(net.id).collect();
                for pair in pads.windows(2) {
                    sol.tracks.push(pcb_core::Track {
                        net: net.id,
                        layer: top_layer,
                        start: pair[0].position,
                        end: pair[1].position,
                        width: board.effective_trace_width(net.id),
                    });
                }
            }
            Ok(pcb_core::RouteOutput {
                solution: sol,
                stats: pcb_core::RouteStats {
                    elapsed_ms: 0.01,
                    iterations: 1,
                    estimated_heap_bytes: None,
                    notes: vec!["stub".into()],
                    phases: Vec::new(),
                },
                debug: Default::default(),
            })
        }
    }

    #[test]
    fn write_file_and_load_pour_config_attach_path_context_on_error() {
        let err = write_file(Path::new("/nonexistent_dir_147/out.txt"), "hello").unwrap_err();
        let msg = format!("{err:#}");
        assert!(msg.contains("failed to write"), "unexpected error: {msg}");
        assert!(
            msg.contains("/nonexistent_dir_147/out.txt"),
            "unexpected error: {msg}"
        );

        let tmp_dir = tempfile::TempDir::new().unwrap();
        let bad_json = tmp_dir.path().join("bad.json");
        fs::write(&bad_json, "{ not valid json").unwrap();
        let bad_args = parse_args_from(["--pour-config", bad_json.to_str().unwrap()]).unwrap();
        let parse_err = load_pour_config(&bad_args).unwrap_err();
        let parse_msg = format!("{parse_err:#}");
        assert!(
            parse_msg.contains("failed to parse --pour-config"),
            "unexpected error: {parse_msg}"
        );
        assert!(
            parse_msg.contains("bad.json"),
            "unexpected error: {parse_msg}"
        );
    }

    #[test]
    fn dashboard_legend_uses_role_based_labels_and_svg_palette() {
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let html = render_dashboard_html(&args, "2026-01-01T00:00:00Z", &[], &[], &[]).unwrap();

        assert!(html.contains(r##"style="background:#ef4444"></span>F.Cu (Top)</span>"##));
        assert!(html.contains(r##"style="background:#3b82f6"></span>B.Cu (Bottom)</span>"##));
        assert!(html.contains(r##"style="background:#eab308"></span>In1.Cu</span>"##));
        assert!(html.contains(r##"style="background:#a855f7"></span>In2.Cu</span>"##));
        assert!(!html.contains("F.Cu (L0)"));
        assert!(!html.contains("B.Cu (L1)"));
        assert!(!html.contains("In1.Cu (L2)"));
        assert!(!html.contains("In2.Cu (L3)"));
    }

    #[test]
    fn load_pour_config_handles_default_emi_stitch_json_and_no_pour() {
        let no_pour_args = parse_args_from(["--no-pour"]).unwrap();
        assert!(load_pour_config(&no_pour_args).unwrap().is_none());

        let default_args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        let default_cfg = load_pour_config(&default_args).unwrap().unwrap();
        assert_eq!(default_cfg, PourPipelineConfig::default());
        assert!(default_cfg.emi.is_enabled());
        assert!(default_cfg.emi.return_path.is_some());
        assert!(default_cfg.emi.sparse_floor.is_some());
        assert!(default_cfg.emi.edge_fence.is_none());
        assert!(default_cfg.emi.grid.is_none());

        let emi_args = parse_args_from(["--emi-stitch"]).unwrap();
        let emi_cfg = load_pour_config(&emi_args).unwrap().unwrap();
        assert_eq!(emi_cfg.emi, EmiStitchingConfig::recommended());

        let no_emi_args = parse_args_from(["--no-emi-stitch"]).unwrap();
        let no_emi_cfg = load_pour_config(&no_emi_args).unwrap().unwrap();
        assert_eq!(no_emi_cfg.emi, EmiStitchingConfig::disabled());
        assert!(!no_emi_cfg.emi.is_enabled());

        let tmp_dir = tempfile::TempDir::new().unwrap();
        let tmp = tmp_dir.path().join("pour_config.json");
        fs::write(
            &tmp,
            r#"{ "max_recovery_iterations": 5, "emit_debug_overlay": false, "emi": { "edge_fence": {} } }"#,
        )
        .unwrap();
        let cfg_args = parse_args_from(["--pour-config", tmp.to_str().unwrap()]).unwrap();
        let loaded = load_pour_config(&cfg_args).unwrap().unwrap();
        assert_eq!(loaded.max_recovery_iterations, 5);
        assert!(!loaded.emit_debug_overlay);
        assert!(loaded.emi.is_enabled());
        assert!(loaded.emi.edge_fence.is_some());

        let cfg_emi_args =
            parse_args_from(["--pour-config", tmp.to_str().unwrap(), "--emi-stitch"]).unwrap();
        let loaded_emi = load_pour_config(&cfg_emi_args).unwrap().unwrap();
        assert_eq!(loaded_emi.max_recovery_iterations, 5);
        assert_eq!(loaded_emi.emi, EmiStitchingConfig::recommended());

        let cfg_no_emi_args =
            parse_args_from(["--pour-config", tmp.to_str().unwrap(), "--no-emi-stitch"]).unwrap();
        let loaded_no_emi = load_pour_config(&cfg_no_emi_args).unwrap().unwrap();
        assert_eq!(loaded_no_emi.max_recovery_iterations, 5);
        assert_eq!(loaded_no_emi.emi, EmiStitchingConfig::disabled());
        assert!(!loaded_no_emi.emi.is_enabled());

        let bad_args =
            parse_args_from(["--pour-config", "/nonexistent/pour_config_129.json"]).unwrap();
        assert!(load_pour_config(&bad_args).is_err());
    }

    #[test]
    fn registered_engines_preserves_slug_and_respects_pour_config() {
        let poured = registered_engines(Some(PourPipelineConfig::default()));
        let poured_names: Vec<&str> = poured.iter().map(|e| e.router.name()).collect();
        assert_eq!(poured_names, vec!["grid-pathfinder", "shape-pathfinder"]);
        assert!(poured.iter().all(|e| !e.is_baseline));

        // Verify PourPipeline produces filled zones on a poured scenario while --no-pour stays un-poured.
        let sc = scenarios::single_layer_pour_thermals();
        for eng in &poured {
            let out = eng.router.route(&sc.board).unwrap();
            assert!(
                !out.solution.zones.is_empty(),
                "{} should produce filled zones when poured",
                eng.router.name()
            );
        }

        let unpoured = registered_engines(None);
        let unpoured_names: Vec<&str> = unpoured.iter().map(|e| e.router.name()).collect();
        assert_eq!(unpoured_names, vec!["grid-pathfinder", "shape-pathfinder"]);
        assert!(unpoured.iter().all(|e| !e.is_baseline));
        for eng in &unpoured {
            let out = eng.router.route(&sc.board).unwrap();
            assert!(
                out.solution.zones.is_empty(),
                "{} should not produce filled zones when --no-pour",
                eng.router.name()
            );
        }
    }

    #[test]
    fn engine_cli_flag_and_select_engines_handle_all_single_repeatable_and_unknown() {
        // Default: no --engine selects all registered engines.
        let def_args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert!(def_args.engine_filters.is_empty());
        let all = select_engines(registered_engines(None), &def_args.engine_filters).unwrap();
        let all_names: Vec<&str> = all.iter().map(|e| e.router.name()).collect();
        assert_eq!(all_names, vec!["grid-pathfinder", "shape-pathfinder"]);

        // Single --engine filter.
        let single_args = parse_args_from(["--engine", "shape-pathfinder"]).unwrap();
        assert_eq!(single_args.engine_filters, vec!["shape-pathfinder"]);
        let single = select_engines(registered_engines(None), &single_args.engine_filters).unwrap();
        let single_names: Vec<&str> = single.iter().map(|e| e.router.name()).collect();
        assert_eq!(single_names, vec!["shape-pathfinder"]);

        // Repeatable --engine filter (and duplicate deduplication preserving registration order).
        let multi_args = parse_args_from([
            "--engine",
            "shape-pathfinder",
            "--engine",
            "grid-pathfinder",
            "--engine",
            "shape-pathfinder",
        ])
        .unwrap();
        let multi = select_engines(registered_engines(None), &multi_args.engine_filters).unwrap();
        let multi_names: Vec<&str> = multi.iter().map(|e| e.router.name()).collect();
        assert_eq!(multi_names, vec!["grid-pathfinder", "shape-pathfinder"]);

        // Empty --engine value is rejected by clap.
        let empty = parse_args_from(["--engine", ""]).unwrap_err();
        assert_eq!(empty.kind(), ErrorKind::ValueValidation);
        assert!(
            empty.to_string().contains("non-empty"),
            "unexpected error: {empty}"
        );

        // Unknown --engine value fails fast with a clear error listing available engines.
        let unknown_args =
            parse_args_from(["--engine", "shape-pathfinder", "--engine", "bogus-router"]).unwrap();
        let err = select_engines(registered_engines(None), &unknown_args.engine_filters)
            .err()
            .expect("unknown engine must return an error");
        let msg = err.to_string();
        assert!(msg.contains("bogus-router"), "unexpected error: {msg}");
        assert!(msg.contains("grid-pathfinder"), "unexpected error: {msg}");
        assert!(msg.contains("shape-pathfinder"), "unexpected error: {msg}");
    }

    #[test]
    fn compare_bench_baseline_script_enforces_all_regression_gates() {
        let script = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../scripts/compare_bench_baseline.py");
        assert!(script.is_file(), "missing {}", script.display());

        let tmp = tempfile::TempDir::new().unwrap();
        let make_metrics = |fixtures: serde_json::Value| -> serde_json::Value {
            serde_json::json!({ "kicad_fixtures": fixtures })
        };
        let make_res = |engine: &str,
                        passed: bool,
                        routed: usize,
                        wl: f64,
                        vias: usize,
                        drc_v: usize,
                        drc_w: usize,
                        elapsed: f64,
                        pour_ms: f64,
                        budget: Vec<&str>,
                        err: Option<&str>| {
            serde_json::json!({
                "engine": engine,
                "passed": passed,
                "routed_nets": routed,
                "wirelength_mm": wl,
                "vias": vias,
                "drc_violations": drc_v,
                "drc_warnings": drc_w,
                "elapsed_ms": elapsed,
                "budget_violations": budget,
                "error": err,
                "phases": [
                    { "name": "pour.stage0_fanout", "elapsed_ms": 1.0 },
                    { "name": "pour.stage1_route", "elapsed_ms": elapsed - pour_ms },
                    { "name": "pour.stage2_initial_fill", "elapsed_ms": pour_ms - 1.0 }
                ]
            })
        };

        let base_json = make_metrics(serde_json::json!([
            {
                "id": "fx_pass",
                "expect_pass": true,
                "results": [
                    make_res("shape-pathfinder", true, 10, 100.0, 5, 0, 0, 50.0, 30.0, vec![], None),
                    make_res("grid-pathfinder", true, 10, 110.0, 6, 0, 0, 200.0, 30.0, vec![], None),
                ]
            },
            {
                "id": "fx_hard",
                "expect_pass": false,
                "results": [
                    make_res("shape-pathfinder", false, 8, 80.0, 4, 2, 1, 40.0, 20.0, vec![], None),
                ]
            }
        ]));
        let base_path = tmp.path().join("base.json");
        fs::write(
            &base_path,
            serde_json::to_string_pretty(&base_json).unwrap(),
        )
        .unwrap();

        let run_cmp = |cand_name: &str, cand_val: serde_json::Value, exact: bool| {
            let cand_path = tmp.path().join(cand_name);
            fs::write(&cand_path, serde_json::to_string_pretty(&cand_val).unwrap()).unwrap();
            let mut cmd = Command::new("python3");
            cmd.arg(&script).arg(&base_path).arg(&cand_path);
            if exact {
                cmd.arg("--exact");
            }
            cmd.output().expect("python3 compare_bench_baseline.py")
        };

        // 1. Pass + subset filtering (ignores extra baseline engine & fixture) + improved speed/vias/wl.
        let out_pass = run_cmp(
            "pass.json",
            make_metrics(serde_json::json!([
                {
                    "id": "fx_pass",
                    "expect_pass": true,
                    "results": [
                        make_res("shape-pathfinder", true, 10, 99.5, 4, 0, 0, 25.0, 10.0, vec![], None)
                    ]
                }
            ])),
            false,
        );
        assert!(
            out_pass.status.success(),
            "expected pass, stderr={}",
            String::from_utf8_lossy(&out_pass.stderr)
        );
        let stdout_pass = String::from_utf8_lossy(&out_pass.stdout);
        assert!(stdout_pass.contains("3.00x"), "stdout={stdout_pass}");

        // 2. Wirelength regression (> +0.001 mm fails; +0.001 mm passes).
        let out_wl_ok = run_cmp(
            "wl_ok.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": [make_res("shape-pathfinder", true, 10, 100.001, 5, 0, 0, 50.0, 30.0, vec![], None)]
            }])),
            false,
        );
        assert!(out_wl_ok.status.success());

        let out_wl_fail = run_cmp(
            "wl_fail.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": [make_res("shape-pathfinder", true, 10, 100.002, 5, 0, 0, 50.0, 30.0, vec![], None)]
            }])),
            false,
        );
        assert!(!out_wl_fail.status.success());

        // 3. Via regression fails.
        let out_via_fail = run_cmp(
            "via_fail.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": [make_res("shape-pathfinder", true, 10, 100.0, 6, 0, 0, 50.0, 30.0, vec![], None)]
            }])),
            false,
        );
        assert!(!out_via_fail.status.success());

        // 4. DRC violation, DRC warning, and passed=false fail on expect_pass == true.
        for (name, res) in [
            (
                "drc_v.json",
                make_res(
                    "shape-pathfinder",
                    true,
                    10,
                    100.0,
                    5,
                    1,
                    0,
                    50.0,
                    30.0,
                    vec![],
                    None,
                ),
            ),
            (
                "drc_w.json",
                make_res(
                    "shape-pathfinder",
                    true,
                    10,
                    100.0,
                    5,
                    0,
                    1,
                    50.0,
                    30.0,
                    vec![],
                    None,
                ),
            ),
            (
                "not_passed.json",
                make_res(
                    "shape-pathfinder",
                    false,
                    10,
                    100.0,
                    5,
                    0,
                    0,
                    50.0,
                    30.0,
                    vec![],
                    None,
                ),
            ),
        ] {
            let out = run_cmp(
                name,
                make_metrics(serde_json::json!([{
                    "id": "fx_pass",
                    "expect_pass": true,
                    "results": [res]
                }])),
                false,
            );
            assert!(!out.status.success(), "{name} should have failed");
        }

        // 5. On expect_pass == false: DRC violations/passed=false pass, but error, reduced routed_nets,
        //    and non-empty budget_violations MUST fail.
        let out_hard_ok = run_cmp(
            "hard_ok.json",
            make_metrics(serde_json::json!([{
                "id": "fx_hard",
                "expect_pass": false,
                "results": [make_res("shape-pathfinder", false, 8, 80.0, 4, 2, 1, 35.0, 15.0, vec![], None)]
            }])),
            false,
        );
        assert!(out_hard_ok.status.success());

        for (name, res) in [
            (
                "hard_err.json",
                make_res(
                    "shape-pathfinder",
                    false,
                    8,
                    80.0,
                    4,
                    2,
                    1,
                    35.0,
                    15.0,
                    vec![],
                    Some("boom"),
                ),
            ),
            (
                "hard_routed.json",
                make_res(
                    "shape-pathfinder",
                    false,
                    7,
                    80.0,
                    4,
                    2,
                    1,
                    35.0,
                    15.0,
                    vec![],
                    None,
                ),
            ),
            (
                "hard_budget.json",
                make_res(
                    "shape-pathfinder",
                    false,
                    8,
                    80.0,
                    4,
                    2,
                    1,
                    35.0,
                    15.0,
                    vec!["heap > 64 MiB"],
                    None,
                ),
            ),
        ] {
            let out = run_cmp(
                name,
                make_metrics(serde_json::json!([{
                    "id": "fx_hard",
                    "expect_pass": false,
                    "results": [res]
                }])),
                false,
            );
            assert!(!out.status.success(), "{name} should have failed");
        }

        // 6. Missing baseline pair fails.
        let out_missing = run_cmp(
            "missing.json",
            make_metrics(serde_json::json!([{
                "id": "unknown_fixture",
                "expect_pass": true,
                "results": [make_res("shape-pathfinder", true, 1, 10.0, 0, 0, 0, 5.0, 2.0, vec![], None)]
            }])),
            false,
        );
        assert!(!out_missing.status.success());

        // 7. --exact mode: abs(diff) <= 1e-6 passes, > 1e-6 or via diff fails even if improved.
        let out_exact_ok = run_cmp(
            "exact_ok.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": [make_res("shape-pathfinder", true, 10, 100.0000005, 5, 0, 0, 40.0, 20.0, vec![], None)]
            }])),
            true,
        );
        assert!(out_exact_ok.status.success());

        let out_exact_wl_fail = run_cmp(
            "exact_wl_fail.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": [make_res("shape-pathfinder", true, 10, 99.999, 5, 0, 0, 40.0, 20.0, vec![], None)]
            }])),
            true,
        );
        assert!(!out_exact_wl_fail.status.success());

        let out_exact_via_fail = run_cmp(
            "exact_via_fail.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": [make_res("shape-pathfinder", true, 10, 100.0, 4, 0, 0, 40.0, 20.0, vec![], None)]
            }])),
            true,
        );
        assert!(!out_exact_via_fail.status.success());

        // 8. Empty candidate fixture sets fail closed (no vacuous exit 0).
        let out_empty_fixtures =
            run_cmp("empty_fx.json", make_metrics(serde_json::json!([])), false);
        assert!(
            !out_empty_fixtures.status.success(),
            "empty kicad_fixtures must fail closed"
        );
        let out_empty_results = run_cmp(
            "empty_res.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": []
            }])),
            false,
        );
        assert!(
            !out_empty_results.status.success(),
            "fixture with empty results must fail closed"
        );

        // 9. Per-engine expect_pass overrides fixture-level expect_pass in both directions.
        let mut override_relaxed = make_res(
            "shape-pathfinder",
            false,
            10,
            100.0,
            5,
            2,
            1,
            50.0,
            30.0,
            vec![],
            None,
        );
        override_relaxed["expect_pass"] = serde_json::json!(false);
        let out_override_false = run_cmp(
            "override_false.json",
            make_metrics(serde_json::json!([{
                "id": "fx_pass",
                "expect_pass": true,
                "results": [override_relaxed]
            }])),
            false,
        );
        assert!(
            out_override_false.status.success(),
            "per-engine expect_pass=false should override fixture expect_pass=true, stderr={}",
            String::from_utf8_lossy(&out_override_false.stderr)
        );

        let mut override_strict = make_res(
            "shape-pathfinder",
            false,
            8,
            80.0,
            4,
            2,
            0,
            35.0,
            15.0,
            vec![],
            None,
        );
        override_strict["expect_pass"] = serde_json::json!(true);
        let out_override_true = run_cmp(
            "override_true.json",
            make_metrics(serde_json::json!([{
                "id": "fx_hard",
                "expect_pass": false,
                "results": [override_strict]
            }])),
            false,
        );
        assert!(
            !out_override_true.status.success(),
            "per-engine expect_pass=true must override fixture expect_pass=false and gate DRC"
        );
    }

    #[test]
    fn strict_mode_fails_on_pour_scenario_drc_warnings_and_svg_verification_propagates_errors() {
        use pcb_core::{LayerId, NetId, Point};
        use pcb_drc::{DrcViolation, Severity, ViolationKind};

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };
        let pour_sc = vec![scenarios::single_layer_pour_thermals()];
        let pour_ids: HashSet<&str> = scenarios::pour_scenarios().iter().map(|s| s.id).collect();
        let router = PourPipeline::new(GridRouter::default());
        let mut report = run_suite(&router, &pour_sc, &cfg);
        let empty_fx = FixtureSuiteReport {
            router_name: router.name().to_string(),
            outcomes: Vec::new(),
        };

        assert!(engine_passes_strict(&report, &pour_ids, &empty_fx));

        // Diagnostic DFM/EMC warnings (such as ReferencePlaneVoid) on pour_scenarios()
        // must NOT fail --strict, matching pcb_harness::assert_pour_suite_clean.
        report.outcomes[0].drc.violations.push(DrcViolation {
            severity: Severity::Warning,
            kind: ViolationKind::ReferencePlaneVoid {
                net: NetId(0),
                layer: LayerId(0),
                reference_layer: LayerId(1),
                item: "track#0".to_string(),
            },
            location: Point::mm(2.0, 2.0),
            message: "advisory reference plane void warning".to_string(),
        });
        assert!(
            engine_passes_strict(&report, &pour_ids, &empty_fx),
            "--strict must allow diagnostic ReferencePlaneVoid warnings on pour_scenarios()"
        );

        // Inject a pour-integrity warning (LayerRoleViolation / DeadCopperIsland) on the
        // pour scenario: passed() stays true, so non-strict remains warning-tolerant, while
        // strict mode fails closed.
        report.outcomes[0].drc.violations.push(DrcViolation {
            severity: Severity::Warning,
            kind: ViolationKind::LayerRoleViolation {
                net: NetId(0),
                layer: LayerId(1),
                item: "track[0]".to_string(),
            },
            location: Point::mm(1.0, 1.0),
            message: "advisory pour warning".to_string(),
        });
        assert!(report.all_passed(), "warnings must not fail passed()");
        assert!(
            !engine_passes_strict(&report, &pour_ids, &empty_fx),
            "--strict must fail when any pour_scenarios() outcome has LayerRoleViolation/DeadCopperIsland warnings"
        );

        // SVG verification fails when write_svgs() is true and svg_path/gallery_path are None.
        let args_with_svg = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert!(verify_svg_outputs(&args_with_svg, &report, &empty_fx).is_err());

        // SVG verification succeeds when --no-svg is enabled.
        let args_no_svg = parse_args_from(["--no-svg"]).unwrap();
        assert!(verify_svg_outputs(&args_no_svg, &report, &empty_fx).is_ok());
    }

    #[test]
    fn compare_bench_baseline_script_parses_stage1b_tune_and_diffs_diff_pair_quality() {
        let script = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../scripts/compare_bench_baseline.py");
        assert!(script.is_file(), "missing {}", script.display());

        let tmp = tempfile::TempDir::new().unwrap();
        let run_cmp = |base_name: &str,
                       base_val: serde_json::Value,
                       cand_name: &str,
                       cand_val: serde_json::Value,
                       exact: bool| {
            let base_path = tmp.path().join(base_name);
            let cand_path = tmp.path().join(cand_name);
            fs::write(&base_path, serde_json::to_string_pretty(&base_val).unwrap()).unwrap();
            fs::write(&cand_path, serde_json::to_string_pretty(&cand_val).unwrap()).unwrap();
            let mut cmd = Command::new("python3");
            cmd.arg(&script).arg(&base_path).arg(&cand_path);
            if exact {
                cmd.arg("--exact");
            }
            cmd.output().expect("python3 compare_bench_baseline.py")
        };

        // 1. Legacy baseline without diff-pair fields + stage1b_tune speedup accounting.
        let legacy_base = serde_json::json!({
            "kicad_fixtures": [{
                "id": "dp_fx",
                "expect_pass": true,
                "results": [{
                    "engine": "shape-pathfinder",
                    "passed": true,
                    "routed_nets": 10,
                    "wirelength_mm": 100.0,
                    "vias": 5,
                    "drc_violations": 0,
                    "drc_warnings": 0,
                    "elapsed_ms": 50.0,
                    "budget_violations": [],
                    "error": null,
                    "phases": [
                        { "name": "pour.stage0_fanout", "elapsed_ms": 1.0 },
                        { "name": "pour.stage1_route", "elapsed_ms": 30.0 },
                        { "name": "pour.stage1b_tune", "elapsed_ms": 9.0 },
                        { "name": "pour.stage2_initial_fill", "elapsed_ms": 10.0 }
                    ]
                }]
            }]
        });
        let cand_from_legacy = serde_json::json!({
            "kicad_fixtures": [{
                "id": "dp_fx",
                "expect_pass": true,
                "results": [{
                    "engine": "shape-pathfinder",
                    "passed": true,
                    "routed_nets": 10,
                    "wirelength_mm": 100.0,
                    "vias": 5,
                    "drc_violations": 0,
                    "drc_warnings": 0,
                    "elapsed_ms": 40.0,
                    "budget_violations": [],
                    "error": null,
                    "max_intra_pair_skew_mm": 0.015,
                    "min_diff_pair_coupling_pct": 96.5,
                    "max_group_skew_mm": 0.04,
                    "phases": [
                        { "name": "pour.stage0_fanout", "elapsed_ms": 1.0 },
                        { "name": "pour.stage1_route", "elapsed_ms": 30.0 },
                        { "name": "pour.stage1b_tune", "elapsed_ms": 4.0 },
                        { "name": "pour.stage2_initial_fill", "elapsed_ms": 5.0 }
                    ]
                }]
            }]
        });
        let out_legacy = run_cmp(
            "legacy_base.json",
            legacy_base,
            "cand_from_legacy.json",
            cand_from_legacy.clone(),
            false,
        );
        assert!(
            out_legacy.status.success(),
            "legacy baseline without diff-pair fields must pass, stderr={}",
            String::from_utf8_lossy(&out_legacy.stderr)
        );
        let stdout_legacy = String::from_utf8_lossy(&out_legacy.stdout);
        // base_pour = 1 + 9 + 10 = 20.00, cand_pour = 1 + 4 + 5 = 10.00 -> 2.00x
        assert!(
            stdout_legacy.contains("20.00")
                && stdout_legacy.contains("10.00")
                && stdout_legacy.contains("2.00x"),
            "expected pour.stage1b_tune in pour totals, stdout={stdout_legacy}"
        );
        assert!(
            stdout_legacy.contains("pour.stage1b_tune: 9.00->4.00 (-5.00ms)"),
            "expected stage1b_tune phase delta, stdout={stdout_legacy}"
        );
        assert!(
            stdout_legacy.contains("diff_pair:"),
            "expected diff_pair summary line, stdout={stdout_legacy}"
        );

        // 2. Non-null baseline vs improved candidate passes and prints deltas.
        let dp_improved = serde_json::json!({
            "kicad_fixtures": [{
                "id": "dp_fx",
                "expect_pass": true,
                "results": [{
                    "engine": "shape-pathfinder",
                    "passed": true,
                    "routed_nets": 10,
                    "wirelength_mm": 100.0,
                    "vias": 5,
                    "drc_violations": 0,
                    "drc_warnings": 0,
                    "elapsed_ms": 40.0,
                    "budget_violations": [],
                    "error": null,
                    "max_intra_pair_skew_mm": 0.010,
                    "min_diff_pair_coupling_pct": 98.0,
                    "max_group_skew_mm": 0.025,
                    "phases": []
                }]
            }]
        });
        let out_improved = run_cmp(
            "dp_base.json",
            cand_from_legacy.clone(),
            "dp_improved.json",
            dp_improved.clone(),
            false,
        );
        assert!(
            out_improved.status.success(),
            "improved diff-pair quality must pass, stderr={}",
            String::from_utf8_lossy(&out_improved.stderr)
        );
        let stdout_improved = String::from_utf8_lossy(&out_improved.stdout);
        assert!(
            stdout_improved.contains("skew: 0.0150->0.0100 (-0.0050mm)")
                && stdout_improved.contains("coup: 96.50%->98.00% (+1.50%)")
                && stdout_improved.contains("grp: 0.0400->0.0250 (-0.0150mm)"),
            "expected diff_pair deltas, stdout={stdout_improved}"
        );

        // 3. Under --exact, even improved diff-pair quality fails parity check.
        let out_exact = run_cmp(
            "dp_base.json",
            cand_from_legacy.clone(),
            "dp_improved.json",
            dp_improved,
            true,
        );
        assert!(!out_exact.status.success());

        // 4. Regressions in skew, coupling, group skew, or dropping to null fail.
        for (name, skew, coup, grp, expected_msg) in [
            (
                "skew_reg.json",
                serde_json::json!(0.020),
                serde_json::json!(96.5),
                serde_json::json!(0.04),
                "max_intra_pair_skew_mm regressed",
            ),
            (
                "coup_reg.json",
                serde_json::json!(0.015),
                serde_json::json!(95.0),
                serde_json::json!(0.04),
                "min_diff_pair_coupling_pct regressed",
            ),
            (
                "grp_reg.json",
                serde_json::json!(0.015),
                serde_json::json!(96.5),
                serde_json::json!(0.05),
                "max_group_skew_mm regressed",
            ),
            (
                "null_reg.json",
                serde_json::Value::Null,
                serde_json::json!(96.5),
                serde_json::json!(0.04),
                "max_intra_pair_skew_mm regressed",
            ),
        ] {
            let cand = serde_json::json!({
                "kicad_fixtures": [{
                    "id": "dp_fx",
                    "expect_pass": true,
                    "results": [{
                        "engine": "shape-pathfinder",
                        "passed": true,
                        "routed_nets": 10,
                        "wirelength_mm": 100.0,
                        "vias": 5,
                        "drc_violations": 0,
                        "drc_warnings": 0,
                        "elapsed_ms": 40.0,
                        "budget_violations": [],
                        "error": null,
                        "max_intra_pair_skew_mm": skew,
                        "min_diff_pair_coupling_pct": coup,
                        "max_group_skew_mm": grp,
                        "phases": []
                    }]
                }]
            });
            let out = run_cmp("dp_base.json", cand_from_legacy.clone(), name, cand, false);
            assert!(!out.status.success(), "{name} should fail regression gate");
            let stderr = String::from_utf8_lossy(&out.stderr);
            assert!(
                stderr.contains(expected_msg),
                "{name}: expected {expected_msg:?} in stderr, got: {stderr}"
            );
        }
    }
}
