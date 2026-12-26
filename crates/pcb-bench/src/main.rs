use std::fmt::Write as _;
use std::fs;
use std::num::NonZeroUsize;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::{Context as _, Result, bail};
use clap::Parser;
use pcb_core::Router;
use pcb_harness::{
    FixtureStatus, FixtureSuiteReport, HarnessConfig, KicadFixture, NaiveStraightRouter, Scenario,
    SuiteReport, default_fixtures_dir, escape_html, format_heap_bytes,
    load_kicad_fixtures_filtered, run_kicad_suite, run_suite, sanitize_path_segment, scenarios,
    write_reference_svg,
};
use pcb_pour::{EmiStitchingConfig, PourPipeline, PourPipelineConfig};
use pcb_router_grid::GridRouter;
use pcb_svg::{LAYER_COLOR_BOTTOM, LAYER_COLOR_INNER, LAYER_COLOR_TOP, SvgOptions};
use serde::Serialize;

const DEFAULT_REPO: &str = "domesticmouse/pcb-router-rs";

fn parse_non_empty_string(s: &str) -> std::result::Result<String, String> {
    if s.is_empty() {
        Err("value must be non-empty".to_string())
    } else {
        Ok(s.to_string())
    }
}

fn parse_non_empty_path(s: &str) -> std::result::Result<PathBuf, String> {
    if s.is_empty() {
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
struct CliArgs {
    /// Output directory for the generated dashboard site.
    #[arg(long = "out", value_name = "DIR", default_value = "target/pcb-pages")]
    out_dir: PathBuf,

    /// Directory containing KiCad `.kicad_pcb` benchmark fixtures.
    #[arg(long = "fixtures", value_name = "DIR", conflicts_with = "no_fixtures")]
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

    /// Skip built-in synthetic routing scenarios.
    #[arg(long)]
    no_scenarios: bool,

    /// Skip writing SVG board renders and omit SVG links from outputs.
    #[arg(long)]
    no_svg: bool,

    /// Run the primary router without the copper pour pipeline.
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

    /// Exit non-zero if any non-baseline engine fails DRC or fixture expectations.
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

struct EngineRun {
    slug: String,
    tagline: &'static str,
    is_baseline: bool,
    report: SuiteReport,
    fixture_report: FixtureSuiteReport,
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

fn format_utc_timestamp() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    format_unix_timestamp(secs)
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
/// Add future crates (e.g. `pcb-router-shape`, `pcb-router-topo`) here.
fn registered_engines(pour_config: Option<PourPipelineConfig>) -> Vec<RegisteredEngine> {
    let primary = match pour_config {
        Some(cfg) => RegisteredEngine {
            router: Box::new(PourPipeline::with_config(GridRouter::default(), cfg)),
            tagline: "Multi-layer octilinear A* with PathFinder negotiated congestion, Plane Fanout & copper pour pipeline",
            is_baseline: false,
        },
        None => RegisteredEngine {
            router: Box::new(GridRouter::default()),
            tagline: "Multi-layer octilinear A* with PathFinder negotiated congestion & dog-bone via fanout (un-poured)",
            is_baseline: false,
        },
    };
    vec![
        primary,
        RegisteredEngine {
            router: Box::new(NaiveStraightRouter),
            tagline: "Unrouted straight-line reference baseline (intentionally triggers keepout/clearance DRC)",
            is_baseline: true,
        },
    ]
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
    outcomes: Vec<MetricsScenarioOutcome<'a>>,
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
    svg: Option<String>,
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
    passed: bool,
    status: &'a str,
    routed_nets: usize,
    total_nets: usize,
    wirelength_mm: f64,
    signal_wirelength_mm: f64,
    poured_net_wirelength_mm: f64,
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
            let passed = run.report.outcomes.iter().filter(|o| o.passed()).count();
            let total = run.report.outcomes.len();
            let total_len: f64 = run
                .report
                .outcomes
                .iter()
                .map(|o| o.drc.metrics.total_wirelength_mm)
                .sum();
            let total_vias: usize = run
                .report
                .outcomes
                .iter()
                .map(|o| o.drc.metrics.via_count)
                .sum();
            let total_drc: usize = run
                .report
                .outcomes
                .iter()
                .map(|o| o.drc.error_count())
                .sum();
            let total_ms: f64 = run.report.outcomes.iter().map(|o| o.stats.elapsed_ms).sum();
            let total_drc_ms: f64 = run.report.outcomes.iter().map(|o| o.drc_elapsed_ms).sum();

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
                    svg: args
                        .write_svgs()
                        .then(|| format!("{}/{}.svg", run.slug, o.scenario_id)),
                })
                .collect();

            MetricsEngine {
                name: &run.report.router_name,
                slug: &run.slug,
                tagline: run.tagline,
                is_baseline: run.is_baseline,
                passed,
                total,
                total_wirelength_mm: round_decimals(total_len, 3),
                total_vias,
                total_drc_violations: total_drc,
                total_elapsed_ms: round_decimals(total_ms, 3),
                total_drc_elapsed_ms: round_decimals(total_drc_ms, 3),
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

fn write_engine_filter_bar(html: &mut String, runs: &[EngineRun]) {
    let _ = writeln!(
        html,
        r#"    <div class="filter-bar" role="group" aria-label="Filter routing engines">
      <button type="button" class="filter-btn" data-engine="all" aria-pressed="true">All engines</button>"#
    );
    for run in runs {
        let _ = writeln!(
            html,
            r#"      <button type="button" class="filter-btn" data-engine="{slug}" aria-pressed="false">{name}</button>"#,
            slug = escape_html(&run.slug),
            name = escape_html(&run.report.router_name),
        );
    }
    let _ = writeln!(html, "    </div>");
}

fn render_dashboard_html(
    args: &CliArgs,
    generated_at: &str,
    scenarios_list: &[Scenario],
    kicad_fixtures: &[KicadFixture],
    runs: &[EngineRun],
) -> String {
    let short_sha: String = args.commit().chars().take(7).collect();
    let commit_link = if args.commit() != "local" {
        format!(
            r#"<a href="https://github.com/{}/commit/{}"><code>{}</code></a>"#,
            escape_html(args.repo()),
            escape_html(args.commit()),
            escape_html(&short_sha)
        )
    } else {
        format!("<code>{}</code>", escape_html(&short_sha))
    };

    let mut html = String::with_capacity(32 * 1024);
    let _ = writeln!(
        html,
        r##"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>pcb-router-rs — Algorithm Evidence Dashboard</title>
<style>
  :root {{
    color-scheme: dark;
    --bg: #0b1120;
    --surface: #111827;
    --surface-2: #1e293b;
    --border: #273549;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --pass: #4ade80;
    --pass-bg: rgba(74, 222, 128, 0.14);
    --warn: #fbbf24;
    --warn-bg: rgba(251, 191, 36, 0.14);
    --fail: #f87171;
    --fail-bg: rgba(248, 113, 113, 0.14);
    --mono: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
    --sans: ui-sans-serif, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: var(--sans);
    line-height: 1.5;
  }}
  a {{ color: var(--accent); text-decoration: none; }}
  a:hover {{ text-decoration: underline; }}
  header {{
    background: var(--surface);
    border-bottom: 1px solid var(--border);
    padding: 20px 24px;
  }}
  .wrap {{ max-width: 1440px; margin: 0 auto; }}
  .head-row {{
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: baseline;
    gap: 12px;
  }}
  h1 {{ margin: 0; font-size: 22px; letter-spacing: -0.01em; }}
  h2 {{ margin: 28px 0 12px; font-size: 16px; color: #f8fafc; }}
  h3 {{ margin: 0; font-size: 15px; }}
  .meta-bar {{
    display: flex;
    flex-wrap: wrap;
    gap: 14px;
    font-size: 13px;
    color: var(--muted);
    font-family: var(--mono);
  }}
  .legend {{
    display: flex;
    flex-wrap: wrap;
    gap: 14px;
    margin-top: 14px;
    font-size: 12px;
    color: var(--muted);
  }}
  .swatch {{
    display: inline-flex;
    align-items: center;
    gap: 6px;
  }}
  .dot {{
    width: 10px;
    height: 10px;
    border-radius: 50%;
    display: inline-block;
  }}
  main {{ padding: 20px 24px 64px; }}
  .table-wrap {{
    overflow-x: auto;
    border: 1px solid var(--border);
    border-radius: 10px;
    background: var(--surface);
  }}
  table {{
    width: 100%;
    border-collapse: collapse;
    font-size: 13px;
    font-variant-numeric: tabular-nums;
  }}
  th, td {{
    padding: 10px 12px;
    text-align: left;
    border-bottom: 1px solid var(--border);
    white-space: nowrap;
  }}
  th {{
    background: var(--surface-2);
    font-weight: 600;
    color: #cbd5e1;
  }}
  tr:last-child td {{ border-bottom: none; }}
  .num {{ text-align: right; font-family: var(--mono); }}
  .badge {{
    display: inline-block;
    padding: 2px 8px;
    border-radius: 999px;
    font-family: var(--mono);
    font-size: 11px;
    font-weight: 700;
  }}
  .badge-pass {{ background: var(--pass-bg); color: var(--pass); }}
  .badge-warn {{ background: var(--warn-bg); color: var(--warn); }}
  .badge-fail {{ background: var(--fail-bg); color: var(--fail); }}
  .badge-ref {{ background: rgba(56, 189, 248, 0.16); color: var(--accent); font-weight: 600; margin-left: 6px; }}
  .badge-base {{ background: rgba(148, 163, 184, 0.16); color: var(--muted); font-weight: 500; margin-left: 6px; }}
  .delta-good {{ color: var(--pass); }}
  .delta-warn {{ color: var(--warn); }}
  .delta-bad {{ color: var(--fail); }}
  .filter-bar {{
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
    margin: 12px 0 18px;
  }}
  .filter-btn {{
    background: var(--surface);
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 6px 12px;
    font-size: 13px;
    font-family: var(--mono);
    cursor: pointer;
  }}
  .filter-btn[aria-pressed="true"] {{
    background: var(--surface-2);
    border-color: var(--accent);
    color: #ffffff;
  }}
  .scenario-section {{
    margin-top: 24px;
    padding: 16px;
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 12px;
  }}
  .scenario-head {{
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: baseline;
    gap: 8px;
    margin-bottom: 12px;
  }}
  .scenario-sub {{ font-size: 13px; color: var(--muted); margin-top: 2px; }}
  .scenario-specs {{ font-family: var(--mono); font-size: 12px; color: var(--muted); }}
  .cards {{
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(420px, 1fr));
    gap: 16px;
  }}
  .card {{
    background: #0f172a;
    border: 1px solid var(--border);
    border-radius: 10px;
    overflow: hidden;
    display: flex;
    flex-direction: column;
  }}
  .card[hidden] {{ display: none; }}
  .card-head {{
    display: flex;
    justify-content: space-between;
    align-items: center;
    padding: 9px 12px;
    background: var(--surface-2);
    font-family: var(--mono);
    font-size: 12px;
  }}
  .card-stats {{
    padding: 6px 12px;
    font-family: var(--mono);
    font-size: 12px;
    color: #cbd5e1;
    border-bottom: 1px solid var(--border);
  }}
  .svg-btn {{
    background: transparent;
    border: none;
    padding: 8px;
    cursor: zoom-in;
    display: block;
    width: 100%;
  }}
  .svg-btn img {{
    max-width: 100%;
    height: auto;
    display: block;
    margin: 0 auto;
    border-radius: 4px;
  }}
  details.drc-list {{
    border-top: 1px solid var(--border);
    padding: 8px 12px;
    font-size: 12px;
    font-family: var(--mono);
  }}
  details.drc-list summary {{
    cursor: pointer;
    color: var(--fail);
  }}
  details.drc-list ul {{
    margin: 8px 0 0;
    padding-left: 18px;
    color: #fca5a5;
  }}
  dialog#lightbox {{
    background: #0f172a;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 0;
    max-width: min(94vw, 1280px);
    max-height: 92vh;
  }}
  dialog#lightbox::backdrop {{
    background: rgba(2, 6, 23, 0.78);
    backdrop-filter: blur(2px);
  }}
  .lb-bar {{
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 16px;
    padding: 10px 14px;
    background: var(--surface-2);
    border-bottom: 1px solid var(--border);
    font-family: var(--mono);
    font-size: 13px;
  }}
  .lb-actions {{ display: flex; gap: 12px; align-items: center; }}
  .lb-close {{
    background: transparent;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 4px 10px;
    cursor: pointer;
    font-family: var(--mono);
  }}
  .lb-body {{ padding: 12px; overflow: auto; text-align: center; }}
  .lb-body img {{ max-width: 100%; height: auto; }}
</style>
</head>
<body>
<header>
  <div class="wrap">
    <div class="head-row">
      <h1><a href="https://github.com/{repo}">{repo}</a> — Routing Evidence</h1>
      <div class="meta-bar">
        <span>branch: <code>{git_ref}</code></span>
        <span>commit: {commit_link}</span>
        <span>built: <code>{generated_at}</code></span>
        <a href="metrics.json">metrics.json</a>
      </div>
    </div>
    <div class="legend" aria-label="Layer color legend">
      <span class="swatch"><span class="dot" style="background:{color_top}"></span>F.Cu (Top)</span>
      <span class="swatch"><span class="dot" style="background:{color_bottom}"></span>B.Cu (Bottom)</span>
      <span class="swatch"><span class="dot" style="background:{color_in1}"></span>In1.Cu</span>
      <span class="swatch"><span class="dot" style="background:{color_in2}"></span>In2.Cu</span>
      <span class="swatch"><span class="dot" style="background:#d4a017"></span>THT Pad</span>
      <span class="swatch"><span class="dot" style="background:#e2e8f0"></span>Via</span>
      <span class="swatch"><span class="dot" style="background:#2dd4bf"></span>Stitching Via</span>
      <span class="swatch"><span class="dot" style="background:#f97316"></span>Keepout</span>
      <span class="swatch"><span class="dot" style="background:#f59e0b"></span>Congestion</span>
      <span class="swatch"><span class="dot" style="background:#fbbf24"></span>DRC Warning</span>
      <span class="swatch"><span class="dot" style="background:#ff2a2a"></span>DRC Violation</span>
    </div>
  </div>
</header>
<main class="wrap">"##,
        repo = escape_html(args.repo()),
        git_ref = escape_html(args.git_ref()),
        commit_link = commit_link,
        generated_at = escape_html(generated_at),
        color_top = LAYER_COLOR_TOP,
        color_bottom = LAYER_COLOR_BOTTOM,
        color_in1 = LAYER_COLOR_INNER[0],
        color_in2 = LAYER_COLOR_INNER[1],
    );

    // 1–3. Canonical Scenario Sections (omitted when --no-scenarios is passed)
    if !scenarios_list.is_empty() {
        // 1. Engine Leaderboard Table
        let _ = writeln!(
            html,
            r#"  <section aria-labelledby="engines-heading">
    <h2 id="engines-heading">Routing Engines Summary</h2>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Engine</th>
            <th>Description</th>
            <th class="num">Passed</th>
            <th class="num">Total Length</th>
            <th class="num">Total Vias</th>
            <th class="num">DRC Violations</th>
            <th class="num">Total Time</th>
            <th class="num">Total DRC Time</th>
            <th class="num">Peak Heap</th>
            <th>Gallery</th>
          </tr>
        </thead>
        <tbody>"#
        );

        for run in runs {
            let passed = run.report.outcomes.iter().filter(|o| o.passed()).count();
            let total = run.report.outcomes.len();
            let total_len: f64 = run
                .report
                .outcomes
                .iter()
                .map(|o| o.drc.metrics.total_wirelength_mm)
                .sum();
            let total_vias: usize = run
                .report
                .outcomes
                .iter()
                .map(|o| o.drc.metrics.via_count)
                .sum();
            let total_drc: usize = run
                .report
                .outcomes
                .iter()
                .map(|o| o.drc.error_count())
                .sum();
            let total_ms: f64 = run.report.outcomes.iter().map(|o| o.stats.elapsed_ms).sum();
            let total_drc_ms: f64 = run.report.outcomes.iter().map(|o| o.drc_elapsed_ms).sum();
            let peak_heap_cell = run
                .report
                .outcomes
                .iter()
                .filter_map(|o| o.stats.estimated_heap_bytes)
                .max()
                .map(format_heap_bytes)
                .unwrap_or_else(|| "&mdash;".to_string());
            let badge_cls = if passed == total {
                "badge-pass"
            } else {
                "badge-fail"
            };
            let base_tag = if run.is_baseline {
                r#"<span class="badge badge-base">baseline</span>"#
            } else {
                ""
            };
            let gallery_cell = if run.report.gallery_path.is_some() {
                format!(
                    r#"<a href="{}/index.html">Open gallery &rarr;</a>"#,
                    escape_html(&run.slug)
                )
            } else {
                "&mdash;".to_string()
            };

            let _ = writeln!(
                html,
                r#"          <tr>
            <td><code>{}</code>{base_tag}</td>
            <td style="white-space:normal;color:var(--muted)">{}</td>
            <td class="num"><span class="badge {badge_cls}">{passed}/{total}</span></td>
            <td class="num">{total_len:.2} mm</td>
            <td class="num">{total_vias}</td>
            <td class="num">{total_drc}</td>
            <td class="num">{total_ms:.2} ms</td>
            <td class="num">{total_drc_ms:.2} ms</td>
            <td class="num">{peak_heap_cell}</td>
            <td>{gallery_cell}</td>
          </tr>"#,
                escape_html(&run.report.router_name),
                escape_html(run.tagline),
            );
        }

        let _ = writeln!(
            html,
            r#"        </tbody>
      </table>
    </div>
  </section>"#
        );

        // 2. Scenario Comparison Matrix
        let _ = writeln!(
            html,
            r#"  <section aria-labelledby="matrix-heading">
    <h2 id="matrix-heading">Scenario Matrix</h2>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Scenario</th>
            <th class="num">Board</th>
            <th class="num">Layers / Nets</th>"#
        );
        for run in runs {
            let _ = writeln!(
                html,
                "            <th><code>{}</code></th>",
                escape_html(&run.report.router_name)
            );
        }
        let _ = writeln!(html, "          </tr>\n        </thead>\n        <tbody>");

        for (si, sc) in scenarios_list.iter().enumerate() {
            let _ = writeln!(
                html,
                r##"          <tr>
            <td><a href="#scenario-{id}"><code>{id}</code></a></td>
            <td class="num">{w:.0}&times;{h:.0} mm</td>
            <td class="num">{layers}L / {nets}N</td>"##,
                id = escape_html(sc.id),
                w = sc.board.outline.width().as_mm(),
                h = sc.board.outline.height().as_mm(),
                layers = sc.board.layers.len(),
                nets = sc.board.nets.len(),
            );
            for run in runs {
                let o = &run.report.outcomes[si];
                let (cls, txt) = if o.passed() {
                    ("badge-pass", "PASS")
                } else {
                    ("badge-fail", "FAIL")
                };
                let heap_note = o
                    .stats
                    .estimated_heap_bytes
                    .map(|b| format!(" · {}", format_heap_bytes(b)))
                    .unwrap_or_default();
                let _ = writeln!(
                    html,
                    r#"            <td><span class="badge {cls}">{txt}</span> <span style="font-family:var(--mono);font-size:12px;color:var(--muted)">{:.1}mm · {}v · {} drc · {:.1}ms · drc {:.1}ms{heap_note}</span></td>"#,
                    o.drc.metrics.total_wirelength_mm,
                    o.drc.metrics.via_count,
                    o.drc.error_count(),
                    o.stats.elapsed_ms,
                    o.drc_elapsed_ms,
                );
            }
            let _ = writeln!(html, "          </tr>");
        }
        let _ = writeln!(
            html,
            "        </tbody>\n      </table>\n    </div>\n  </section>"
        );

        // 3. Visual Side-by-Side Explorer
        let _ = writeln!(
            html,
            r#"  <section aria-labelledby="visual-heading">
    <h2 id="visual-heading">Visual Evidence (Click any board to zoom)</h2>"#
        );
        write_engine_filter_bar(&mut html, runs);

        for (si, sc) in scenarios_list.iter().enumerate() {
            let _ = writeln!(
                html,
                r#"    <div class="scenario-section" id="scenario-{id}">
      <div class="scenario-head">
        <div>
          <h3><code>{id}</code></h3>
          <div class="scenario-sub">{desc}</div>
        </div>
        <div class="scenario-specs">{w:.0}&times;{h:.0} mm · {layers} layers · {nets} nets · {pads} pads</div>
      </div>
      <div class="cards">"#,
                id = escape_html(sc.id),
                desc = escape_html(sc.description),
                w = sc.board.outline.width().as_mm(),
                h = sc.board.outline.height().as_mm(),
                layers = sc.board.layers.len(),
                nets = sc.board.nets.len(),
                pads = sc.board.pads.len(),
            );

            for run in runs {
                let o = &run.report.outcomes[si];
                let (cls, txt) = if o.passed() {
                    ("badge-pass", "PASS")
                } else {
                    ("badge-fail", "FAIL")
                };
                let svg_rel = format!("{}/{}.svg", run.slug, sc.id);
                let heap_note = o
                    .stats
                    .estimated_heap_bytes
                    .map(|b| format!(" · heap {}", format_heap_bytes(b)))
                    .unwrap_or_default();
                let pour_note = if o.drc.metrics.zone_count > 0
                    || o.drc.metrics.stitching_via_count > 0
                    || o.drc.metrics.dead_copper_islands > 0
                    || o.drc.metrics.drc_warnings > 0
                {
                    format!(
                        " · sig/pour {:.2}/{:.2}mm · sig_vias {} · stitch {} · zones {} · dead {} · warn {}",
                        o.drc.metrics.signal_wirelength_mm,
                        o.drc.metrics.poured_net_wirelength_mm,
                        o.drc.metrics.signal_via_count,
                        o.drc.metrics.stitching_via_count,
                        o.drc.metrics.zone_count,
                        o.drc.metrics.dead_copper_islands,
                        o.drc.metrics.drc_warnings,
                    )
                } else {
                    String::new()
                };

                let _ = writeln!(
                    html,
                    r#"        <article class="card" data-engine="{slug}">
          <div class="card-head">
            <span>{name}</span>
            <span class="badge {cls}">{txt}</span>
          </div>
          <div class="card-stats">nets {rn}/{tn} · len {len:.2}mm · tracks {tr} · vias {v} · drc {drc} · iters {it} · {ms:.2}ms · drc {drc_ms:.2}ms{heap_note}{pour_note}</div>"#,
                    slug = escape_html(&run.slug),
                    name = escape_html(&run.report.router_name),
                    rn = o.drc.metrics.routed_nets,
                    tn = o.drc.metrics.total_nets,
                    len = o.drc.metrics.total_wirelength_mm,
                    tr = o.drc.metrics.track_count,
                    v = o.drc.metrics.via_count,
                    drc = o.drc.error_count(),
                    it = o.stats.iterations,
                    ms = o.stats.elapsed_ms,
                    drc_ms = o.drc_elapsed_ms,
                );
                if args.write_svgs() {
                    let _ = writeln!(
                        html,
                        r#"          <button type="button" class="svg-btn" data-src="{svg}" data-title="{name} :: {id}" aria-label="Zoom {name} on {id}">
            <img src="{svg}" alt="{name} routing for {id}" loading="lazy"/>
          </button>"#,
                        svg = escape_html(&svg_rel),
                        name = escape_html(&run.report.router_name),
                        id = escape_html(sc.id),
                    );
                }

                if !o.drc.violations.is_empty() {
                    let _ = writeln!(
                        html,
                        r#"          <details class="drc-list">
            <summary>{} DRC violation(s)</summary>
            <ul>"#,
                        o.drc.violations.len()
                    );
                    for v in o.drc.violations.iter().take(12) {
                        let _ =
                            writeln!(html, "              <li>{}</li>", escape_html(&v.message));
                    }
                    if o.drc.violations.len() > 12 {
                        let _ = writeln!(
                            html,
                            "              <li>... and {} more</li>",
                            o.drc.violations.len() - 12
                        );
                    }
                    let _ = writeln!(html, "            </ul>\n          </details>");
                }

                let _ = writeln!(html, "        </article>");
            }

            let _ = writeln!(html, "      </div>\n    </div>");
        }

        let _ = writeln!(html, "  </section>");
    }

    // 4. KiCad Fixture Benchmarks (vs Existing Routed Copper)
    if !kicad_fixtures.is_empty() {
        let _ = writeln!(
            html,
            r#"  <section aria-labelledby="kicad-heading">
    <h2 id="kicad-heading">KiCad Fixtures (vs Existing .kicad_pcb Routing)</h2>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Fixture</th>
            <th class="num">Board</th>
            <th class="num">Layers / Nets</th>
            <th><code>kicad-reference</code><span class="badge badge-ref">existing</span></th>"#
        );
        for run in runs {
            let _ = writeln!(
                html,
                "            <th><code>{}</code></th>",
                escape_html(&run.report.router_name)
            );
        }
        let _ = writeln!(html, "          </tr>\n        </thead>\n        <tbody>");

        for (fi, fx) in kicad_fixtures.iter().enumerate() {
            let (r_cls, r_txt) = if fx.reference_drc.is_clean() {
                ("badge-pass", "CLEAN")
            } else {
                ("badge-warn", "DRC")
            };
            let zone_note = if fx.reference.zones.is_empty() {
                String::new()
            } else {
                format!(" · {}z", fx.reference.zones.len())
            };
            let _ = writeln!(
                html,
                r##"          <tr>
            <td><a href="#kicad-{id}"><code>{id}</code></a></td>
            <td class="num">{w:.1}&times;{h:.1} mm</td>
            <td class="num">{layers}L / {nets}N</td>
            <td><span class="badge {r_cls}">{r_txt}</span> <span style="font-family:var(--mono);font-size:12px;color:var(--muted)">{rlen:.1}mm · {rv}v{zone_note} · {rdrc} drc · drc {rdrc_ms:.1}ms</span></td>"##,
                id = escape_html(&fx.id),
                w = fx.board.outline.width().as_mm(),
                h = fx.board.outline.height().as_mm(),
                layers = fx.board.layers.len(),
                nets = fx.board.nets.len(),
                rlen = fx.reference_drc.metrics.total_wirelength_mm,
                rv = fx.reference_drc.metrics.via_count,
                rdrc = fx.reference_drc.error_count(),
                rdrc_ms = fx.reference_drc_elapsed_ms,
            );

            for run in runs {
                let o = &run.fixture_report.outcomes[fi];
                let st = o.status(args.strict);
                let cls = match st {
                    FixtureStatus::Pass | FixtureStatus::UnexpectedPass => "badge-pass",
                    FixtureStatus::ExpectedFail => "badge-warn",
                    FixtureStatus::Fail => "badge-fail",
                };
                let pct = o.comparison.format_wirelength_pct();
                let pct_cls = match o.comparison.wirelength_ratio {
                    Some(r) if r <= 1.05 => "delta-good",
                    Some(r) if r <= 1.25 => "delta-warn",
                    Some(_) => "delta-bad",
                    None => "",
                };
                let vdelta = o.comparison.format_via_delta();
                let heap_note = o
                    .stats
                    .estimated_heap_bytes
                    .map(|b| format!(" · {}", format_heap_bytes(b)))
                    .unwrap_or_default();
                let _ = writeln!(
                    html,
                    r#"            <td><span class="badge {cls}">{}</span> <span style="font-family:var(--mono);font-size:12px;color:var(--muted)">{:.1}mm (<span class="{pct_cls}">{pct}</span>) · {}v ({vdelta}) · {} drc · {:.1}ms · drc {:.1}ms{heap_note}</span></td>"#,
                    st.label(),
                    o.drc.metrics.total_wirelength_mm,
                    o.drc.metrics.via_count,
                    o.drc.error_count(),
                    o.stats.elapsed_ms,
                    o.drc_elapsed_ms,
                );
            }
            let _ = writeln!(html, "          </tr>");
        }
        let _ = writeln!(html, "        </tbody>\n      </table>\n    </div>");

        if scenarios_list.is_empty() {
            write_engine_filter_bar(&mut html, runs);
        }

        // Side-by-side SVGs per KiCad fixture (reference + each engine)
        for (fi, fx) in kicad_fixtures.iter().enumerate() {
            let ref_svg = format!("kicad-reference/{}.svg", fx.id);
            let (r_cls, r_txt) = if fx.reference_drc.is_clean() {
                ("badge-pass", "CLEAN")
            } else {
                ("badge-warn", "DRC")
            };
            let ref_pour_note = format!(
                " · sig/pour {:.2}/{:.2}mm · sig_vias {} · stitch {} · dead {} · warn {}",
                fx.reference_drc.metrics.signal_wirelength_mm,
                fx.reference_drc.metrics.poured_net_wirelength_mm,
                fx.reference_drc.metrics.signal_via_count,
                fx.reference_drc.metrics.stitching_via_count,
                fx.reference_drc.metrics.dead_copper_islands,
                fx.reference_drc.metrics.drc_warnings,
            );
            let _ = writeln!(
                html,
                r#"    <div class="scenario-section" id="kicad-{id}">
      <div class="scenario-head">
        <div>
          <h3><code>{id}</code></h3>
          <div class="scenario-sub">{desc}</div>
        </div>
        <div class="scenario-specs">{w:.1}&times;{h:.1} mm · {layers} layers · {nets} nets · {pads} pads · rules: {rules}</div>
      </div>
      <div class="cards">
        <article class="card" data-engine="kicad-reference">
          <div class="card-head">
            <span>kicad-reference<span class="badge badge-ref">existing</span></span>
            <span class="badge {r_cls}">{r_txt}</span>
          </div>
          <div class="card-stats">nets {rrn}/{rtn} · len {rlen:.2}mm · tracks {rtr} · vias {rv} · zones {rz} · drc {rdrc} · drc {rdrc_ms:.2}ms{ref_pour_note}</div>"#,
                id = escape_html(&fx.id),
                desc = escape_html(&fx.description),
                w = fx.board.outline.width().as_mm(),
                h = fx.board.outline.height().as_mm(),
                layers = fx.board.layers.len(),
                nets = fx.board.nets.len(),
                pads = fx.board.pads.len(),
                rules = escape_html(&fx.metadata.rule_source.to_string()),
                rrn = fx.reference_drc.metrics.routed_nets,
                rtn = fx.reference_drc.metrics.total_nets,
                rlen = fx.reference_drc.metrics.total_wirelength_mm,
                rtr = fx.reference_drc.metrics.track_count,
                rv = fx.reference_drc.metrics.via_count,
                rz = fx.reference.zones.len(),
                rdrc = fx.reference_drc.error_count(),
                rdrc_ms = fx.reference_drc_elapsed_ms,
            );
            if args.write_svgs() {
                let _ = writeln!(
                    html,
                    r#"          <button type="button" class="svg-btn" data-src="{ref_svg}" data-title="kicad-reference :: {id}" aria-label="Zoom kicad-reference on {id}">
            <img src="{ref_svg}" alt="Existing KiCad routing for {id}" loading="lazy"/>
          </button>"#,
                    ref_svg = escape_html(&ref_svg),
                    id = escape_html(&fx.id),
                );
            }

            if !fx.reference_drc.violations.is_empty() {
                let _ = writeln!(
                    html,
                    r#"          <details class="drc-list">
            <summary>{} DRC violation(s) on reference</summary>
            <ul>"#,
                    fx.reference_drc.violations.len()
                );
                for v in fx.reference_drc.violations.iter().take(12) {
                    let _ = writeln!(html, "              <li>{}</li>", escape_html(&v.message));
                }
                if fx.reference_drc.violations.len() > 12 {
                    let _ = writeln!(
                        html,
                        "              <li>... and {} more</li>",
                        fx.reference_drc.violations.len() - 12
                    );
                }
                let _ = writeln!(html, "            </ul>\n          </details>");
            }
            let _ = writeln!(html, "        </article>");

            for run in runs {
                let o = &run.fixture_report.outcomes[fi];
                let st = o.status(args.strict);
                let cls = match st {
                    FixtureStatus::Pass | FixtureStatus::UnexpectedPass => "badge-pass",
                    FixtureStatus::ExpectedFail => "badge-warn",
                    FixtureStatus::Fail => "badge-fail",
                };
                let svg_rel = format!("kicad/{}/{}.svg", run.slug, fx.id);
                let pct = o.comparison.format_wirelength_pct();
                let vdelta = o.comparison.format_via_delta();
                let heap_note = o
                    .stats
                    .estimated_heap_bytes
                    .map(|b| format!(" · heap {}", format_heap_bytes(b)))
                    .unwrap_or_default();
                let pour_note = if o.drc.metrics.zone_count > 0
                    || o.drc.metrics.stitching_via_count > 0
                    || o.drc.metrics.dead_copper_islands > 0
                    || o.drc.metrics.drc_warnings > 0
                {
                    format!(
                        " · sig/pour {:.2}/{:.2}mm · sig_vias {} · stitch {} · zones {} · dead {} · warn {}",
                        o.drc.metrics.signal_wirelength_mm,
                        o.drc.metrics.poured_net_wirelength_mm,
                        o.drc.metrics.signal_via_count,
                        o.drc.metrics.stitching_via_count,
                        o.drc.metrics.zone_count,
                        o.drc.metrics.dead_copper_islands,
                        o.drc.metrics.drc_warnings,
                    )
                } else {
                    String::new()
                };
                let _ = writeln!(
                    html,
                    r#"        <article class="card" data-engine="{slug}">
          <div class="card-head">
            <span>{name}</span>
            <span class="badge {cls}">{st_lbl}</span>
          </div>
          <div class="card-stats">nets {rn}/{tn} · len {len:.2}mm ({pct}) · vias {v} ({vdelta}) · drc {drc} · iters {it} · {ms:.2}ms · drc {drc_ms:.2}ms{heap_note}{pour_note}</div>"#,
                    slug = escape_html(&run.slug),
                    name = escape_html(&run.report.router_name),
                    st_lbl = st.label(),
                    rn = o.drc.metrics.routed_nets,
                    tn = o.drc.metrics.total_nets,
                    len = o.drc.metrics.total_wirelength_mm,
                    v = o.drc.metrics.via_count,
                    drc = o.drc.error_count(),
                    it = o.stats.iterations,
                    ms = o.stats.elapsed_ms,
                    drc_ms = o.drc_elapsed_ms,
                );
                if args.write_svgs() {
                    let _ = writeln!(
                        html,
                        r#"          <button type="button" class="svg-btn" data-src="{svg}" data-title="{name} :: {id}" aria-label="Zoom {name} on {id}">
            <img src="{svg}" alt="{name} routing for {id}" loading="lazy"/>
          </button>"#,
                        svg = escape_html(&svg_rel),
                        name = escape_html(&run.report.router_name),
                        id = escape_html(&fx.id),
                    );
                }
                if let Some(err) = &o.error {
                    let _ = writeln!(
                        html,
                        r#"          <details class="drc-list" open><summary>Router error</summary><ul><li>{}</li></ul></details>"#,
                        escape_html(err)
                    );
                } else if !o.drc.violations.is_empty() {
                    let _ = writeln!(
                        html,
                        r#"          <details class="drc-list">
            <summary>{} DRC violation(s)</summary>
            <ul>"#,
                        o.drc.violations.len()
                    );
                    for v in o.drc.violations.iter().take(12) {
                        let _ =
                            writeln!(html, "              <li>{}</li>", escape_html(&v.message));
                    }
                    if o.drc.violations.len() > 12 {
                        let _ = writeln!(
                            html,
                            "              <li>... and {} more</li>",
                            o.drc.violations.len() - 12
                        );
                    }
                    let _ = writeln!(html, "            </ul>\n          </details>");
                }
                let _ = writeln!(html, "        </article>");
            }
            let _ = writeln!(html, "      </div>\n    </div>");
        }
        let _ = writeln!(html, "  </section>");
    }

    let _ = writeln!(
        html,
        r##"</main>
<dialog id="lightbox" aria-labelledby="lb-title">
  <div class="lb-bar">
    <span id="lb-title"></span>
    <div class="lb-actions">
      <a id="lb-raw" href="#" target="_blank" rel="noopener">Open raw SVG</a>
      <button type="button" class="lb-close" id="lb-close">Close (Esc)</button>
    </div>
  </div>
  <div class="lb-body"><img id="lb-img" alt=""/></div>
</dialog>
<script>
  const buttons = document.querySelectorAll('.filter-btn');
  const cards = document.querySelectorAll('.card[data-engine]');
  for (const btn of buttons) {{
    btn.addEventListener('click', () => {{
      const chosen = btn.dataset.engine;
      for (const b of buttons) b.setAttribute('aria-pressed', String(b === btn));
      for (const c of cards) {{
        c.hidden = chosen !== 'all' && c.dataset.engine !== chosen && c.dataset.engine !== 'kicad-reference';
      }}
    }});
  }}
  const dlg = document.getElementById('lightbox');
  const lbImg = document.getElementById('lb-img');
  const lbTitle = document.getElementById('lb-title');
  const lbRaw = document.getElementById('lb-raw');
  document.querySelectorAll('.svg-btn').forEach((btn) => {{
    btn.addEventListener('click', () => {{
      lbImg.src = btn.dataset.src;
      lbImg.alt = btn.dataset.title;
      lbTitle.textContent = btn.dataset.title;
      lbRaw.href = btn.dataset.src;
      dlg.showModal();
    }});
  }});
  document.getElementById('lb-close').addEventListener('click', () => dlg.close());
  dlg.addEventListener('click', (e) => {{ if (e.target === dlg) dlg.close(); }});
</script>
</body>
</html>"##
    );

    html
}

fn write_file(path: &Path, content: &str) -> Result<()> {
    fs::write(path, content).with_context(|| format!("failed to write {}", path.display()))
}

fn main() -> Result<()> {
    let mut args = CliArgs::parse();
    args.resolve_git_metadata();

    let pour_config = load_pour_config(&args)?;

    fs::create_dir_all(&args.out_dir)
        .with_context(|| format!("failed to create {}", args.out_dir.display()))?;

    let scenarios_list = if args.run_scenarios() {
        let mut list = scenarios::all_scenarios();
        list.extend(scenarios::pour_scenarios());
        list
    } else {
        Vec::new()
    };
    let kicad_fixtures = match args.fixtures_dir() {
        Some(dir) => load_kicad_fixtures_filtered(&dir, &args.fixture_filters)
            .map_err(anyhow::Error::msg)
            .with_context(|| format!("failed to load KiCad fixtures from {}", dir.display()))?,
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
            let _ = write_reference_svg(fx, &cfg);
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

    let engines = registered_engines(pour_config);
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

        if !eng.is_baseline
            && (!report.all_passed() || !fixture_report.meets_expectations(args.strict))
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

    let generated_at = format_utc_timestamp();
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
mod tests {
    use std::ffi::{OsStr, OsString};

    use clap::error::ErrorKind;
    use clap::{CommandFactory as _, FromArgMatches as _};

    use super::*;

    /// Parse CLI arguments in tests with all `Arg::env` bindings stripped so ambient CI
    /// `GITHUB_*` environment variables cannot leak into unit tests.
    fn parse_args_from<I, S>(iter: I) -> std::result::Result<CliArgs, clap::Error>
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
        let mut report = run_suite(&NaiveStraightRouter, &sc, &cfg);
        report.outcomes[0].drc_elapsed_ms = 0.75;
        report.outcomes[0].stats.estimated_heap_bytes = Some(4_194_304);

        let mut fx_report =
            run_kicad_suite(&NaiveStraightRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].drc_elapsed_ms = 1.85;
        fx_report.outcomes[0].reference_drc_elapsed_ms = 3.21;
        fx_report.outcomes[0].stats.estimated_heap_bytes = None;

        let mut runs = vec![EngineRun {
            slug: "naive-straight".into(),
            tagline: "baseline",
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
        assert!(html_no_svg.contains("Total DRC Time"));
        assert!(html_no_svg.contains("Peak Heap"));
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
            "naive-straight/direct_two_pad.svg"
        );
        assert_eq!(
            parsed_with_svg["kicad_fixtures"][0]["reference"]["svg"],
            "kicad-reference/sample_breakout.svg"
        );
        assert_eq!(
            parsed_with_svg["kicad_fixtures"][0]["results"][0]["svg"],
            "kicad/naive-straight/sample_breakout.svg"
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
    fn registered_engines_preserves_slug_and_keeps_naive_baseline_unpoured() {
        let poured = registered_engines(Some(PourPipelineConfig::default()));
        assert_eq!(poured.len(), 2);
        assert_eq!(poured[0].router.name(), "grid-pathfinder");
        assert!(!poured[0].is_baseline);
        assert_eq!(poured[1].router.name(), "naive-straight");
        assert!(poured[1].is_baseline);

        // Verify PourPipeline produces filled zones on a poured scenario while NaiveStraightRouter stays un-poured.
        let sc = scenarios::single_layer_pour_thermals();
        let out_grid = poured[0].router.route(&sc.board).unwrap();
        assert!(!out_grid.solution.zones.is_empty());
        let out_naive = poured[1].router.route(&sc.board).unwrap();
        assert!(out_naive.solution.zones.is_empty());

        let unpoured = registered_engines(None);
        assert_eq!(unpoured[0].router.name(), "grid-pathfinder");
        let out_grid_nopour = unpoured[0].router.route(&sc.board).unwrap();
        assert!(out_grid_nopour.solution.zones.is_empty());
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
}
