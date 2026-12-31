use std::collections::HashSet;
use std::fs;
use std::num::NonZeroUsize;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::{Context as _, Result, bail};
use clap::Parser;
use pcb_core::Router;
use pcb_drc::RouteMetrics;
use pcb_harness::{
    FixtureSuiteReport, HarnessConfig, KicadFixture, Scenario, SuiteReport, default_fixtures_dir,
    load_kicad_fixtures_filtered, run_kicad_suite, run_suite, sanitize_path_segment, scenarios,
    try_write_reference_svg,
};
use pcb_pour::{EmiStitchingConfig, PourPipeline, PourPipelineConfig};
use pcb_router_grid::GridRouter;
use pcb_router_shape::ShapeRouter;
use pcb_svg::SvgOptions;
use serde::Serialize;

mod dashboard;

use dashboard::render_dashboard_html;

const DEFAULT_REPO: &str = "domesticmouse/pcb-router-rs";

fn parse_non_empty_string(s: &str) -> std::result::Result<String, String> {
    if s.trim().is_empty() {
        Err("value must be non-empty".to_string())
    } else {
        Ok(s.to_string())
    }
}

fn parse_non_empty_path(s: &str) -> std::result::Result<PathBuf, String> {
    if s.trim().is_empty() {
        Err("path must be non-empty".to_string())
    } else {
        Ok(PathBuf::from(s))
    }
}

#[derive(Debug, PartialEq, Eq, Parser)]
#[command(
    name = "pcb-bench",
    about = "Generates the static HTML/SVG/JSON routing evidence dashboard for GitHub Pages."
)]
pub(crate) struct CliArgs {
    /// Output directory for the generated dashboard site.
    #[arg(
        long = "out",
        value_name = "DIR",
        default_value = "target/pcb-pages",
        value_parser = parse_non_empty_path,
    )]
    out_dir: PathBuf,

    /// Directory containing KiCad `.kicad_pcb` benchmark fixtures.
    #[arg(
        long = "fixtures",
        value_name = "DIR",
        value_parser = parse_non_empty_path,
        conflicts_with = "no_fixtures",
    )]
    fixtures: Option<PathBuf>,

    /// Skip KiCad `.kicad_pcb` fixture benchmarks.
    #[arg(long, conflicts_with_all = ["fixtures", "fixture_filters"])]
    no_fixtures: bool,

    /// Run only the specified KiCad fixture ID(s) (repeatable).
    #[arg(
        long = "fixture",
        value_name = "ID",
        value_parser = parse_non_empty_string,
        conflicts_with = "no_fixtures",
    )]
    fixture_filters: Vec<String>,

    /// Run only the specified routing engine(s) (repeatable; defaults to all registered engines).
    #[arg(
        long = "engine",
        value_name = "NAME",
        value_parser = parse_non_empty_string,
    )]
    engine_filters: Vec<String>,

    /// Skip built-in synthetic routing scenarios.
    #[arg(long)]
    no_scenarios: bool,

    /// Skip writing SVG board renders and omit SVG links from outputs.
    #[arg(long)]
    no_svg: bool,

    /// Run registered routers without the copper pour pipeline.
    #[arg(long, conflicts_with_all = ["emi_stitch", "pour_config"])]
    no_pour: bool,

    /// Enable recommended EMI stitching vias in the copper pour pipeline.
    #[arg(long, conflicts_with = "no_pour")]
    emi_stitch: bool,

    /// Path to a JSON file overriding `PourPipelineConfig`.
    #[arg(
        long,
        value_name = "PATH",
        value_parser = parse_non_empty_path,
        conflicts_with = "no_pour",
    )]
    pour_config: Option<PathBuf>,

    /// Git commit SHA recorded in the dashboard metadata.
    #[arg(long, env = "GITHUB_SHA", value_name = "SHA")]
    commit: Option<String>,

    /// Git branch or tag name recorded in the dashboard metadata.
    #[arg(long = "ref", env = "GITHUB_REF_NAME", value_name = "REF")]
    git_ref: Option<String>,

    /// GitHub `owner/name` repository slug recorded in the dashboard metadata.
    #[arg(long, env = "GITHUB_REPOSITORY", value_name = "OWNER/REPO")]
    repo: Option<String>,

    /// Explicit Unix timestamp in seconds (overrides `SOURCE_DATE_EPOCH` and wall-clock time).
    #[arg(long, value_name = "UNIX_SECS")]
    timestamp: Option<i64>,

    /// Exit non-zero if any non-baseline engine fails DRC, pour-scenario warning checks, or fixture expectations.
    #[arg(long)]
    strict: bool,

    /// Worker threads per suite: `0` = auto (all CPUs), `1` = strictly serial, `N > 1` = N-thread pool.
    #[arg(
        short = 'j',
        long,
        value_name = "N",
        default_value_t = 1,
        conflicts_with = "serial"
    )]
    jobs: usize,

    /// Force strictly serial execution (equivalent to `--jobs 1`).
    #[arg(long, conflicts_with = "jobs")]
    serial: bool,
}

impl CliArgs {
    fn resolve_git_metadata(&mut self) {
        self.resolve_git_metadata_with(detect_git_sha, detect_git_branch);
    }

    fn resolve_git_metadata_with(
        &mut self,
        detect_sha: impl FnOnce() -> String,
        detect_branch: impl FnOnce() -> String,
    ) {
        if self.commit.as_deref().is_none_or(str::is_empty) {
            self.commit = Some(detect_sha());
        }
        if self.git_ref.as_deref().is_none_or(str::is_empty) {
            self.git_ref = Some(detect_branch());
        }
        if self.repo.as_deref().is_none_or(str::is_empty) {
            self.repo = Some(DEFAULT_REPO.to_string());
        }
    }

    fn commit(&self) -> &str {
        self.commit.as_deref().unwrap_or("")
    }

    fn git_ref(&self) -> &str {
        self.git_ref.as_deref().unwrap_or("")
    }

    fn repo(&self) -> &str {
        self.repo.as_deref().unwrap_or("")
    }

    fn run_scenarios(&self) -> bool {
        !self.no_scenarios
    }

    fn write_svgs(&self) -> bool {
        !self.no_svg
    }

    fn fixtures_dir(&self) -> Option<PathBuf> {
        if self.no_fixtures {
            None
        } else {
            Some(self.fixtures.clone().unwrap_or_else(default_fixtures_dir))
        }
    }

    fn effective_jobs(&self) -> Option<NonZeroUsize> {
        if self.serial {
            NonZeroUsize::new(1)
        } else {
            NonZeroUsize::new(self.jobs)
        }
    }
}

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

fn detect_git_sha() -> String {
    Command::new("git")
        .args(["rev-parse", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "local".to_string())
}

fn detect_git_branch() -> String {
    Command::new("git")
        .args(["rev-parse", "--abbrev-ref", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "local".to_string())
}

fn format_unix_timestamp(secs: i64) -> String {
    // Format Unix epoch seconds as UTC ISO-8601 (YYYY-MM-DDTHH:MM:SSZ) without external crates.
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    let hour = rem / 3600;
    let min = (rem % 3600) / 60;
    let sec = rem % 60;

    // Howard Hinnant's civil-from-days algorithm.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!("{y:04}-{m:02}-{d:02}T{hour:02}:{min:02}:{sec:02}Z")
}

fn current_unix_timestamp() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0)
}

/// Resolve the build timestamp in Unix seconds with precedence:
/// `--timestamp <unix_secs>` -> `SOURCE_DATE_EPOCH` -> `now()` (`SystemTime::now()`).
fn resolve_build_timestamp(
    cli_timestamp: Option<i64>,
    source_date_epoch: Option<&str>,
    now: impl FnOnce() -> i64,
) -> Result<i64> {
    if let Some(secs) = cli_timestamp {
        return Ok(secs);
    }
    if let Some(raw) = source_date_epoch {
        let trimmed = raw.trim();
        if !trimmed.is_empty() {
            let secs = trimmed.parse::<i64>().with_context(|| {
                format!("invalid SOURCE_DATE_EPOCH value {raw:?}: expected integer Unix seconds")
            })?;
            return Ok(secs);
        }
    }
    Ok(now())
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

fn render_metrics_json(
    args: &CliArgs,
    generated_at: &str,
    scenarios_list: &[Scenario],
    kicad_fixtures: &[KicadFixture],
    runs: &[EngineRun],
) -> String {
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
                        status: o.status(args.strict).label(),
                        routed_nets: o.drc.metrics.routed_nets,
                        total_nets: o.drc.metrics.total_nets,
                        wirelength_mm: round_decimals(o.drc.metrics.total_wirelength_mm, 3),
                        signal_wirelength_mm: round_decimals(o.drc.metrics.signal_wirelength_mm, 3),
                        poured_net_wirelength_mm: round_decimals(
                            o.drc.metrics.poured_net_wirelength_mm,
                            3,
                        ),
                        width_fidelity: MetricsWidthFidelity::from(&o.drc.metrics),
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

    let mut out = serde_json::to_string_pretty(&report).expect("metrics JSON serialization");
    out.push('\n');
    out
}

fn write_file(path: &Path, content: &str) -> Result<()> {
    fs::write(path, content).with_context(|| format!("failed to write {}", path.display()))
}

/// Evaluate whether a non-baseline engine satisfies `--strict` requirements:
/// - All synthetic scenarios must pass DRC cleanly (`error.is_none() && drc.is_clean()`).
/// - All `pour_scenarios()` outcomes must additionally satisfy
///   `pcb_harness::pour_outcome_is_clean` (zero `DeadCopperIsland` / `LayerRoleViolation`
///   warnings, matching `pcb_harness::assert_pour_suite_clean`).
/// - All KiCad fixtures must satisfy strict expectations.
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
    scenarios_ok && fixture_report.meets_expectations(true)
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
    let suite_cfg = if args.write_svgs() {
        let cfg = HarnessConfig {
            output_dir: Some(args.out_dir.clone()),
            svg_options: SvgOptions::default(),
            write_reference_svgs: true,
            jobs,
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
            println!("{}", fixture_report.summary_table(args.strict));
        }

        verify_svg_outputs(&args, &report, &fixture_report)?;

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
    );
    let dashboard_html = render_dashboard_html(
        &args,
        &generated_at,
        &scenarios_list,
        &kicad_fixtures,
        &runs,
    );

    write_file(&args.out_dir.join("metrics.json"), &metrics_json)?;
    write_file(&args.out_dir.join("index.html"), &dashboard_html)?;
    write_file(&args.out_dir.join(".nojekyll"), "")?;

    println!(
        "Published static evidence site to: {}",
        args.out_dir.join("index.html").display()
    );

    if args.strict && any_non_baseline_failed {
        bail!("one or more non-baseline routing engines failed DRC (--strict)");
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use std::ffi::{OsStr, OsString};

    use clap::error::ErrorKind;
    use clap::{CommandFactory as _, FromArgMatches as _};

    use super::*;

    /// Parse CLI arguments in tests with all `Arg::env` bindings stripped so ambient CI
    /// `GITHUB_*` environment variables cannot leak into unit tests.
    pub(crate) fn parse_args_from<I, S>(iter: I) -> std::result::Result<CliArgs, clap::Error>
    where
        I: IntoIterator<Item = S>,
        S: Into<OsString> + Clone,
    {
        let argv =
            std::iter::once(OsString::from("pcb-bench")).chain(iter.into_iter().map(Into::into));
        let cmd = CliArgs::command().mut_args(|arg| arg.env(None::<&str>));
        let matches = cmd.try_get_matches_from(argv)?;
        CliArgs::from_arg_matches(&matches)
    }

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
    fn cli_command_debug_assert() {
        CliArgs::command().debug_assert();
    }

    #[test]
    fn format_unix_timestamp_handles_epoch_leaps_and_centuries() {
        // Unix epoch and pre-epoch negative second
        assert_eq!(format_unix_timestamp(0), "1970-01-01T00:00:00Z");
        assert_eq!(format_unix_timestamp(-1), "1969-12-31T23:59:59Z");

        // 400-year leap day (2000 is a leap year)
        assert_eq!(format_unix_timestamp(951_782_400), "2000-02-29T00:00:00Z");

        // Ordinary leap year (2024-02-29)
        assert_eq!(format_unix_timestamp(1_709_210_096), "2024-02-29T12:34:56Z");

        // Non-leap year boundary (2025-02-28 -> 2025-03-01)
        assert_eq!(format_unix_timestamp(1_740_787_199), "2025-02-28T23:59:59Z");
        assert_eq!(format_unix_timestamp(1_740_787_200), "2025-03-01T00:00:00Z");

        // Century non-leap year boundary (2100 is not a leap year)
        assert_eq!(format_unix_timestamp(4_107_542_399), "2100-02-28T23:59:59Z");
        assert_eq!(format_unix_timestamp(4_107_542_400), "2100-03-01T00:00:00Z");

        // Typical recent timestamp
        assert_eq!(format_unix_timestamp(1_776_262_929), "2026-04-15T14:22:09Z");
    }

    #[test]
    fn parse_args_from_defaults_preserve_ci_behavior() {
        let args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert_eq!(args.out_dir, PathBuf::from("target/pcb-pages"));
        assert_eq!(args.fixtures_dir(), Some(default_fixtures_dir()));
        assert!(args.fixture_filters.is_empty());
        assert!(args.engine_filters.is_empty());
        assert!(args.run_scenarios());
        assert!(args.write_svgs());
        assert!(!args.strict);
        assert_eq!(args.effective_jobs(), NonZeroUsize::new(1));
        assert!(args.commit.is_none());
        assert!(args.git_ref.is_none());
        assert!(args.repo.is_none());

        let ci_args = parse_args_from(["--out", "_site"]).unwrap();
        assert_eq!(ci_args.out_dir, PathBuf::from("_site"));
        assert_eq!(ci_args.fixtures_dir(), Some(default_fixtures_dir()));
        assert!(ci_args.fixture_filters.is_empty());
        assert!(ci_args.run_scenarios());
        assert!(ci_args.write_svgs());
        assert!(!ci_args.strict);
        assert_eq!(ci_args.effective_jobs(), NonZeroUsize::new(1));
    }

    #[test]
    fn parse_args_from_supports_single_and_repeatable_fixture_flags() {
        let single = parse_args_from(["--fixture", "sample_breakout"]).unwrap();
        assert_eq!(single.fixture_filters, vec!["sample_breakout"]);

        let multi = parse_args_from([
            "--no-scenarios",
            "--no-svg",
            "--fixture",
            "combined_unit",
            "--fixture",
            "drum_sequencer",
        ])
        .unwrap();
        assert!(!multi.run_scenarios());
        assert!(!multi.write_svgs());
        assert_eq!(
            multi.fixture_filters,
            vec!["combined_unit", "drum_sequencer"]
        );

        let custom_dir = parse_args_from(["--fixtures", "/tmp/custom-fixtures"]).unwrap();
        assert_eq!(
            custom_dir.fixtures_dir(),
            Some(PathBuf::from("/tmp/custom-fixtures"))
        );

        let no_fixtures = parse_args_from(["--no-fixtures"]).unwrap();
        assert_eq!(no_fixtures.fixtures_dir(), None);
    }

    #[test]
    fn parse_args_from_supports_no_scenarios_no_svg_and_help() {
        let args = parse_args_from(["--no-scenarios", "--no-svg", "--strict"]).unwrap();
        assert!(!args.run_scenarios());
        assert!(!args.write_svgs());
        assert!(args.strict);

        let help_long = parse_args_from(["--help"]).unwrap_err();
        assert_eq!(help_long.kind(), ErrorKind::DisplayHelp);

        let help_short = parse_args_from(["-h"]).unwrap_err();
        assert_eq!(help_short.kind(), ErrorKind::DisplayHelp);
    }

    #[test]
    fn parse_args_from_rejects_missing_or_conflicting_fixture_flags() {
        let missing = parse_args_from(["--fixture"]).unwrap_err();
        assert_eq!(missing.kind(), ErrorKind::InvalidValue);
        assert!(
            missing.to_string().contains("--fixture"),
            "unexpected error: {missing}"
        );

        let empty = parse_args_from(["--fixture", ""]).unwrap_err();
        assert_eq!(empty.kind(), ErrorKind::ValueValidation);
        assert!(
            empty.to_string().contains("non-empty"),
            "unexpected error: {empty}"
        );

        let conflict =
            parse_args_from(["--no-fixtures", "--fixture", "sample_breakout"]).unwrap_err();
        assert_eq!(conflict.kind(), ErrorKind::ArgumentConflict);
        assert!(
            conflict.to_string().contains("--no-fixtures"),
            "unexpected error: {conflict}"
        );

        let dir_conflict =
            parse_args_from(["--no-fixtures", "--fixtures", "/tmp/kicad"]).unwrap_err();
        assert_eq!(dir_conflict.kind(), ErrorKind::ArgumentConflict);

        let unknown = parse_args_from(["--bogus"]).unwrap_err();
        assert_eq!(unknown.kind(), ErrorKind::UnknownArgument);
        assert!(
            unknown.to_string().contains("--bogus"),
            "unexpected error: {unknown}"
        );
    }

    #[test]
    fn parse_args_from_supports_jobs_and_serial_flags_and_rejects_conflicts() {
        let default_args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert_eq!(default_args.jobs, 1);
        assert!(!default_args.serial);
        assert_eq!(default_args.effective_jobs(), NonZeroUsize::new(1));

        let auto_long = parse_args_from(["--jobs", "0"]).unwrap();
        assert_eq!(auto_long.effective_jobs(), None);

        let auto_short = parse_args_from(["-j", "0"]).unwrap();
        assert_eq!(auto_short.effective_jobs(), None);

        let one = parse_args_from(["--jobs", "1"]).unwrap();
        assert_eq!(one.effective_jobs(), NonZeroUsize::new(1));

        let four = parse_args_from(["-j", "4"]).unwrap();
        assert_eq!(four.effective_jobs(), NonZeroUsize::new(4));

        let serial = parse_args_from(["--serial"]).unwrap();
        assert!(serial.serial);
        assert_eq!(serial.effective_jobs(), NonZeroUsize::new(1));

        for conflict_argv in [
            ["--jobs", "4", "--serial"],
            ["-j", "0", "--serial"],
            ["--jobs", "1", "--serial"],
        ] {
            let err = parse_args_from(conflict_argv).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::ArgumentConflict);
        }

        let neg = parse_args_from(["--jobs=-1"]).unwrap_err();
        assert_eq!(neg.kind(), ErrorKind::ValueValidation);

        let non_num = parse_args_from(["--jobs", "many"]).unwrap_err();
        assert_eq!(non_num.kind(), ErrorKind::ValueValidation);
    }

    #[test]
    fn cli_wires_github_env_vars_and_resolves_empty_or_missing_fallbacks() {
        let cmd = CliArgs::command();
        let env_for = |id: &str| {
            cmd.get_arguments()
                .find(|a| a.get_id() == id)
                .and_then(|a| a.get_env())
        };
        assert_eq!(env_for("commit"), Some(OsStr::new("GITHUB_SHA")));
        assert_eq!(env_for("git_ref"), Some(OsStr::new("GITHUB_REF_NAME")));
        assert_eq!(env_for("repo"), Some(OsStr::new("GITHUB_REPOSITORY")));

        // None values fall back to git detection / default repo.
        let mut none_args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        none_args.resolve_git_metadata_with(|| "detected_sha".into(), || "detected_branch".into());
        assert_eq!(none_args.commit(), "detected_sha");
        assert_eq!(none_args.git_ref(), "detected_branch");
        assert_eq!(none_args.repo(), DEFAULT_REPO);

        // Empty-string values (e.g. `GITHUB_SHA=""` or `--commit ""`) also fall back.
        let mut empty_args = parse_args_from(["--commit", "", "--ref", "", "--repo", ""]).unwrap();
        assert_eq!(empty_args.commit.as_deref(), Some(""));
        assert_eq!(empty_args.git_ref.as_deref(), Some(""));
        assert_eq!(empty_args.repo.as_deref(), Some(""));
        empty_args.resolve_git_metadata_with(|| "fallback_sha".into(), || "fallback_branch".into());
        assert_eq!(empty_args.commit(), "fallback_sha");
        assert_eq!(empty_args.git_ref(), "fallback_branch");
        assert_eq!(empty_args.repo(), DEFAULT_REPO);

        // Non-empty explicit values are preserved without invoking fallbacks.
        let mut explicit = parse_args_from([
            "--commit",
            "deadbeef",
            "--ref",
            "release/v1",
            "--repo",
            "acme/pcb",
        ])
        .unwrap();
        explicit.resolve_git_metadata_with(
            || panic!("detect_sha should not be called when commit is non-empty"),
            || panic!("detect_branch should not be called when ref is non-empty"),
        );
        assert_eq!(explicit.commit(), "deadbeef");
        assert_eq!(explicit.git_ref(), "release/v1");
        assert_eq!(explicit.repo(), "acme/pcb");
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

        let json_no_svg = render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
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
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
        assert!(html_no_svg.contains("Scenario DRC Time"));
        assert!(html_no_svg.contains("Scenario Peak Heap"));
        assert!(html_no_svg.contains("All-Suite Peak Heap"));
        assert!(html_no_svg.contains("4.0 MiB"));
        assert!(html_no_svg.contains("7.5 MiB"));
        assert!(html_no_svg.contains("drc 3.21ms"));
        assert!(html_no_svg.contains("drc 1.85ms"));
        assert!(!html_no_svg.contains(r#"class="svg-btn""#));

        // --no-scenarios omits scenario tables while preserving KiCad section and filter bar.
        let html_no_scenarios =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &[], fx_slice, &runs);
        assert!(!html_no_scenarios.contains(r#"id="engines-heading""#));
        assert!(!html_no_scenarios.contains(r#"id="matrix-heading""#));
        assert!(html_no_scenarios.contains(r#"id="kicad-heading""#));
        assert!(html_no_scenarios.contains(r#"class="filter-bar""#));

        // Default write_svgs() = true emits SVG paths in JSON and zoom buttons in HTML.
        args.no_svg = false;
        let json_with_svg =
            render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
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
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
        assert!(html_with_svg.contains(r#"class="svg-btn""#));
    }

    #[test]
    fn dashboard_legend_uses_role_based_labels_and_svg_palette() {
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ])
        .unwrap();
        let html = render_dashboard_html(&args, "2026-01-01T00:00:00Z", &[], &[], &[]);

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
    fn parse_args_from_supports_pour_cli_switches_and_rejects_conflicts() {
        let def = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert!(!def.no_pour);
        assert!(!def.emi_stitch);
        assert!(def.pour_config.is_none());

        let no_pour = parse_args_from(["--no-pour"]).unwrap();
        assert!(no_pour.no_pour);

        let emi = parse_args_from(["--emi-stitch"]).unwrap();
        assert!(emi.emi_stitch);

        let cfg = parse_args_from(["--pour-config", "pour.json"]).unwrap();
        assert_eq!(cfg.pour_config, Some(PathBuf::from("pour.json")));

        let both = parse_args_from(["--pour-config", "pour.json", "--emi-stitch"]).unwrap();
        assert!(both.emi_stitch);
        assert_eq!(both.pour_config, Some(PathBuf::from("pour.json")));

        let missing = parse_args_from(["--pour-config"]).unwrap_err();
        assert_eq!(missing.kind(), ErrorKind::InvalidValue);
        assert!(missing.to_string().contains("--pour-config"));

        let empty = parse_args_from(["--pour-config", ""]).unwrap_err();
        assert_eq!(empty.kind(), ErrorKind::ValueValidation);
        assert!(empty.to_string().contains("non-empty"));

        let conflict_emi = parse_args_from(["--no-pour", "--emi-stitch"]).unwrap_err();
        assert_eq!(conflict_emi.kind(), ErrorKind::ArgumentConflict);
        assert!(conflict_emi.to_string().contains("--no-pour"));

        let conflict_cfg =
            parse_args_from(["--no-pour", "--pour-config", "pour.json"]).unwrap_err();
        assert_eq!(conflict_cfg.kind(), ErrorKind::ArgumentConflict);
        assert!(conflict_cfg.to_string().contains("--no-pour"));
    }

    #[test]
    fn load_pour_config_handles_default_emi_stitch_json_and_no_pour() {
        let no_pour_args = parse_args_from(["--no-pour"]).unwrap();
        assert!(load_pour_config(&no_pour_args).unwrap().is_none());

        let default_args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        let default_cfg = load_pour_config(&default_args).unwrap().unwrap();
        assert_eq!(default_cfg, PourPipelineConfig::default());
        assert!(!default_cfg.emi.is_enabled());

        let emi_args = parse_args_from(["--emi-stitch"]).unwrap();
        let emi_cfg = load_pour_config(&emi_args).unwrap().unwrap();
        assert_eq!(emi_cfg.emi, EmiStitchingConfig::recommended());

        let tmp_dir = tempfile::TempDir::new().unwrap();
        let tmp = tmp_dir.path().join("pour_config.json");
        fs::write(
            &tmp,
            r#"{ "max_recovery_iterations": 5, "emit_debug_overlay": false }"#,
        )
        .unwrap();
        let cfg_args = parse_args_from(["--pour-config", tmp.to_str().unwrap()]).unwrap();
        let loaded = load_pour_config(&cfg_args).unwrap().unwrap();
        assert_eq!(loaded.max_recovery_iterations, 5);
        assert!(!loaded.emit_debug_overlay);
        assert!(!loaded.emi.is_enabled());

        let cfg_emi_args =
            parse_args_from(["--pour-config", tmp.to_str().unwrap(), "--emi-stitch"]).unwrap();
        let loaded_emi = load_pour_config(&cfg_emi_args).unwrap().unwrap();
        assert_eq!(loaded_emi.max_recovery_iterations, 5);
        assert_eq!(loaded_emi.emi, EmiStitchingConfig::recommended());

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

        let json_str = render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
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

        let html = render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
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

        let json_str = render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, &[], &runs);
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();
        let o = &parsed["engines"][0]["outcomes"][0];
        assert!(o["signal_wirelength_mm"].is_number());
        assert!(o["poured_net_wirelength_mm"].is_number());
        assert!(o["signal_via_count"].is_number());
        assert!(o["stitching_via_count"].as_u64().unwrap() >= 1);
        assert!(o["zone_count"].as_u64().unwrap() >= 1);
        assert_eq!(o["dead_copper_islands"], 0);
        assert_eq!(o["drc_warnings"], 0);

        let html = render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, &[], &runs);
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

        let json_str = render_metrics_json(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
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

        let html = render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, fx_slice, &runs);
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
        );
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
    fn resolve_build_timestamp_precedence_and_cli_parsing() {
        // 1. --timestamp overrides SOURCE_DATE_EPOCH and wall-clock time.
        assert_eq!(
            resolve_build_timestamp(Some(1_700_000_000), Some("not-a-number"), || 999).unwrap(),
            1_700_000_000
        );
        // 2. SOURCE_DATE_EPOCH overrides wall-clock time when --timestamp is absent.
        assert_eq!(
            resolve_build_timestamp(None, Some(" 1709210096 "), || 999).unwrap(),
            1_709_210_096
        );
        // 3. Empty or missing SOURCE_DATE_EPOCH falls back to SystemTime::now().
        assert_eq!(resolve_build_timestamp(None, None, || 42).unwrap(), 42);
        assert_eq!(resolve_build_timestamp(None, Some(""), || 42).unwrap(), 42);
        assert_eq!(
            resolve_build_timestamp(None, Some("   "), || 42).unwrap(),
            42
        );
        // 4. Malformed SOURCE_DATE_EPOCH fails closed.
        let err = resolve_build_timestamp(None, Some("bogus"), || 42).unwrap_err();
        assert!(
            err.to_string().contains("SOURCE_DATE_EPOCH"),
            "unexpected error: {err}"
        );

        // 5. CLI flag parsing for --timestamp and empty path rejection on --fixtures/--out.
        let args = parse_args_from(["--timestamp", "1709210096"]).unwrap();
        assert_eq!(args.timestamp, Some(1_709_210_096));
        assert_eq!(
            parse_args_from(["--fixtures", ""]).unwrap_err().kind(),
            ErrorKind::ValueValidation
        );
        assert_eq!(
            parse_args_from(["--out", "   "]).unwrap_err().kind(),
            ErrorKind::ValueValidation
        );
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
        );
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
    fn strict_mode_fails_on_pour_scenario_drc_warnings_and_svg_verification_propagates_errors() {
        use pcb_core::{LayerId, NetId, Point};
        use pcb_drc::{DrcViolation, Severity, ViolationKind};

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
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
}
