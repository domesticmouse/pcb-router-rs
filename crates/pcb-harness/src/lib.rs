//! Routing evaluation harness, canonical test scenarios, KiCad fixture runner,
//! and SVG gallery / optional `kicad-cli` DRC integration.

#![warn(missing_docs)]

/// KiCad `.kicad_pcb` fixture discovery, manifest budgets, and reference comparisons.
pub mod fixtures;
pub mod kicad_cli;
/// Canonical synthetic routing and copper-pour test scenarios.
pub mod scenarios;

use std::cmp::Reverse;
use std::ffi::OsStr;
use std::fmt::Write as _;
use std::fs;
use std::num::NonZeroUsize;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::time::Instant;

use pcb_core::{RouteOutput, RouteStats, Router, RoutingSolution};
use pcb_drc::{DrcReport, check_drc};
pub use pcb_io::KicadExportOptions;
use pcb_svg::{SvgOptions, render_svg};
use rayon::prelude::*;

pub use fixtures::{
    EngineFixtureOverride, FixtureExpectation, FixtureOutcome, FixtureStatus, FixtureSuiteReport,
    FixtureSummary, KicadFixture, ReferenceComparison, SyntheticFixturePaths,
    SyntheticKicadFixture, assert_kicad_fixtures, default_fixtures_dir,
    default_synthetic_fixtures_dir, discover_synthetic_kicad_fixtures, list_manifest_fixtures,
    load_fixture_board, load_kicad_fixtures, load_kicad_fixtures_filtered,
    load_synthetic_kicad_fixture, load_synthetic_kicad_fixtures, run_kicad_fixture,
    run_kicad_suite, try_write_kicad_export, try_write_reference_svg, write_reference_svg,
};
pub use scenarios::Scenario;

/// Configuration for running routing scenarios and emitting SVG artifacts.
#[derive(Clone, Debug)]
pub struct HarnessConfig {
    /// Directory under which `<router_name>/<scenario_id>.svg` and `index.html` are written.
    /// Set to `None` to disable disk output.
    pub output_dir: Option<PathBuf>,
    /// Rendering options forwarded to `pcb_svg::render_svg`.
    pub svg_options: SvgOptions,
    /// Whether `run_kicad_fixture` / `run_kicad_suite` should render and write reference
    /// KiCad routing SVGs (`<output_dir>/kicad-reference/<id>.svg`). Defaults to `true`;
    /// set to `false` when callers write reference SVGs once upfront (e.g. `pcb-bench`).
    pub write_reference_svgs: bool,
    /// Concurrency for `run_suite` and `run_kicad_suite`:
    /// - `None` = auto/available parallelism (scoped rayon pool),
    /// - `Some(1)` = strictly serial execution on the caller thread,
    /// - `Some(n)` (`n > 1`) = scoped rayon pool with `n` worker threads.
    pub jobs: Option<NonZeroUsize>,
    /// Optional directory under which routed KiCad solutions are exported as
    /// `<kicad_export_dir>/<router_name>/<fixture_id>.kicad_pcb` (plus sibling `.kicad_pro`
    /// when present on disk). Set to `None` to disable `.kicad_pcb` export.
    pub kicad_export_dir: Option<PathBuf>,
    /// Options forwarded to `pcb_io::export_kicad_pcb_str` when `kicad_export_dir` is `Some`.
    pub kicad_export_options: KicadExportOptions,
}

/// Parse a `PCB_HARNESS_JOBS` environment variable value into `HarnessConfig::jobs`.
///
/// - `None`, empty/whitespace, `"0"`, or invalid values -> `None` (auto parallelism).
/// - `"1"` -> `Some(1)` (strictly serial).
/// - `"N"` (`N > 1`) -> `Some(N)` (scoped `N`-thread pool).
pub fn parse_jobs_env(raw: Option<&str>) -> Option<NonZeroUsize> {
    let trimmed = raw?.trim();
    let n: usize = trimmed.parse().ok()?;
    NonZeroUsize::new(n)
}

impl HarnessConfig {
    /// Return a clone of this config whose `output_dir` (when `Some`) is nested under `subdir`
    /// (for example `"scenarios"` or `"pour"`) so parallel test suites never overwrite one
    /// another's SVG galleries.
    pub fn with_suite_subdir(&self, subdir: &str) -> Self {
        let mut cfg = self.clone();
        if let Some(dir) = &mut cfg.output_dir {
            *dir = dir.join(sanitize_path_segment(subdir));
        }
        cfg
    }
}

/// Parse an optional environment-variable path, ignoring `None`, empty strings, and
/// whitespace-only UTF-8 values.
pub(crate) fn non_empty_env_path(raw: Option<&OsStr>) -> Option<PathBuf> {
    let raw = raw?;
    if raw.is_empty() || raw.to_str().is_some_and(|s| s.trim().is_empty()) {
        return None;
    }
    Some(PathBuf::from(raw))
}

fn resolve_svg_output_dir(env_override: Option<&OsStr>) -> PathBuf {
    non_empty_env_path(env_override).unwrap_or_else(default_svg_output_dir)
}

impl Default for HarnessConfig {
    fn default() -> Self {
        let dir = resolve_svg_output_dir(std::env::var_os("PCB_SVG_DIR").as_deref());
        let jobs = parse_jobs_env(std::env::var("PCB_HARNESS_JOBS").ok().as_deref());
        Self {
            output_dir: Some(dir),
            svg_options: SvgOptions::default(),
            write_reference_svgs: true,
            jobs,
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        }
    }
}

/// Execute `f` inside a scoped Rayon thread pool configured by `jobs`, or directly on the
/// caller thread when `jobs == Some(1)` (never initializing Rayon's global thread pool).
///
/// - `Some(1)`: runs `f()` directly on the caller thread.
/// - `Some(n)` (`n > 1`): builds a scoped `n`-thread Rayon pool and runs `pool.install(f)`.
/// - `None`: builds a scoped Rayon pool sized to available parallelism (`num_threads(0)`).
/// - If pool construction fails, falls back to running `f()` directly on the caller thread.
pub fn with_thread_pool<R: Send>(jobs: Option<NonZeroUsize>, f: impl FnOnce() -> R + Send) -> R {
    if jobs.map(NonZeroUsize::get) == Some(1) {
        return f();
    }
    let num_threads = jobs.map_or(0, NonZeroUsize::get);
    match rayon::ThreadPoolBuilder::new()
        .num_threads(num_threads)
        .build()
    {
        Ok(pool) => pool.install(f),
        Err(_) => f(),
    }
}

pub(crate) fn map_suite<T, U, F>(items: &[T], jobs: Option<NonZeroUsize>, f: F) -> Vec<U>
where
    T: Sync,
    U: Send,
    F: Fn(&T) -> U + Sync + Send,
{
    if jobs.map(NonZeroUsize::get) == Some(1) {
        return items.iter().map(f).collect();
    }
    with_thread_pool(jobs, || {
        if rayon::current_thread_index().is_some() {
            items.par_iter().map(&f).collect()
        } else {
            items.iter().map(&f).collect()
        }
    })
}

/// Dispatch `items` in descending `weight` order (Longest Processing Time first, tie-broken by
/// original index) using a pull-based `AtomicUsize` cursor inside a scoped Rayon pool, and
/// return outputs in canonical input index order.
///
/// Runs strictly sequentially on the caller thread when `jobs == Some(1)` or `items.len() <= 1`,
/// never initializing Rayon's global thread pool.
pub(crate) fn map_suite_lpt<T, U, W, F>(
    items: &[T],
    jobs: Option<NonZeroUsize>,
    weight: W,
    f: F,
) -> Vec<U>
where
    T: Sync,
    U: Send,
    W: Fn(&T) -> usize,
    F: Fn(&T) -> U + Sync + Send,
{
    if jobs.map(NonZeroUsize::get) == Some(1) || items.len() <= 1 {
        return items.iter().map(f).collect();
    }

    let mut order: Vec<usize> = (0..items.len()).collect();
    order.sort_by_key(|&i| (Reverse(weight(&items[i])), i));

    with_thread_pool(jobs, || {
        if rayon::current_thread_index().is_none() {
            return items.iter().map(&f).collect();
        }
        let num_workers = rayon::current_num_threads().min(items.len()).max(1);
        let cursor = AtomicUsize::new(0);
        let mut buckets: Vec<Vec<(usize, U)>> = (0..num_workers).map(|_| Vec::new()).collect();

        rayon::scope(|s| {
            let order_ref = &order;
            let cursor_ref = &cursor;
            let f_ref = &f;
            for bucket in &mut buckets {
                s.spawn(move |_| {
                    loop {
                        let slot = cursor_ref.fetch_add(1, Ordering::Relaxed);
                        if slot >= order_ref.len() {
                            break;
                        }
                        let idx = order_ref[slot];
                        let out = f_ref(&items[idx]);
                        bucket.push((idx, out));
                    }
                });
            }
        });

        let mut slots: Vec<Option<U>> = (0..items.len()).map(|_| None).collect();
        for bucket in buckets {
            for (idx, val) in bucket {
                slots[idx] = Some(val);
            }
        }
        slots
            .into_iter()
            .map(|slot| slot.expect("every LPT item produces one output"))
            .collect()
    })
}

static ATOMIC_WRITE_SEQ: AtomicU64 = AtomicU64::new(0);

/// Atomically write `content` to `path` via a unique sibling temporary file followed by rename.
pub(crate) fn write_file_atomic(path: &Path, content: &[u8]) -> std::io::Result<()> {
    let parent = path.parent().unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent)?;
    let file_name = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("artifact");
    let pid = std::process::id();
    let seq = ATOMIC_WRITE_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp_path = parent.join(format!(".{file_name}.{pid}.{seq}.tmp"));
    if let Err(err) = fs::write(&tmp_path, content) {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }
    if let Err(err) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }
    Ok(())
}

fn default_svg_output_dir() -> PathBuf {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .unwrap_or(manifest_dir);
    workspace_root.join("target").join("pcb-svg")
}

/// Sanitize an arbitrary identifier into a filesystem-safe path segment by replacing
/// characters outside `[A-Za-z0-9_-]` with `_`.
pub fn sanitize_path_segment(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

/// Format a byte count into a compact human-readable binary unit (`B`, `KiB`, `MiB`, `GiB`).
pub fn format_heap_bytes(bytes: u64) -> String {
    const KIB: u64 = 1024;
    const MIB: u64 = 1024 * 1024;
    const GIB: u64 = 1024 * 1024 * 1024;
    if bytes >= GIB {
        format!("{:.2} GiB", bytes as f64 / GIB as f64)
    } else if bytes >= MIB {
        format!("{:.1} MiB", bytes as f64 / MIB as f64)
    } else if bytes >= KIB {
        format!("{:.1} KiB", bytes as f64 / KIB as f64)
    } else {
        format!("{bytes} B")
    }
}

/// Result of running a single `Scenario` against a `Router`.
#[derive(Clone, Debug)]
pub struct ScenarioOutcome {
    /// Canonical scenario identifier.
    pub scenario_id: String,
    /// Short human-readable scenario description.
    pub description: String,
    /// Name of the router under test (`Router::name()`).
    pub router_name: String,
    /// Independent `pcb-drc` report for the router's output.
    pub drc: DrcReport,
    /// Wall-clock duration of running `pcb_drc::check_drc` on the router's solution, in milliseconds.
    pub drc_elapsed_ms: f64,
    /// Router execution telemetry (`elapsed_ms`, `iterations`, heap estimate, phases).
    pub stats: RouteStats,
    /// Written SVG artifact path, if disk output was enabled and succeeded.
    pub svg_path: Option<PathBuf>,
    /// Router error string if `Router::route` returned `Err`.
    pub error: Option<String>,
}

impl ScenarioOutcome {
    /// Returns `true` when the router succeeded without error and produced a DRC-clean solution.
    pub fn passed(&self) -> bool {
        self.error.is_none() && self.drc.is_clean()
    }
}

/// Aggregated result of running a suite of scenarios against a `Router`.
#[derive(Clone, Debug)]
pub struct SuiteReport {
    /// Name of the router under test (`Router::name()`).
    pub router_name: String,
    /// Per-scenario outcomes in input scenario order.
    pub outcomes: Vec<ScenarioOutcome>,
    /// Written HTML gallery (`index.html`) path, if disk output was enabled and succeeded.
    pub gallery_path: Option<PathBuf>,
}

impl SuiteReport {
    /// Returns `true` when every scenario outcome in this suite passed.
    pub fn all_passed(&self) -> bool {
        self.outcomes.iter().all(ScenarioOutcome::passed)
    }

    /// Format a human-readable tabular summary of all scenario outcomes.
    pub fn summary_table(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "=== Routing Suite Report: {} ===", self.router_name);
        for o in &self.outcomes {
            let status = if o.passed() { "PASS" } else { "FAIL" };
            let heap_str = o
                .stats
                .estimated_heap_bytes
                .map(|b| format!("  heap={}", format_heap_bytes(b)))
                .unwrap_or_default();
            let mut pour_str = String::new();
            if o.drc.metrics.zone_count > 0
                || o.drc.metrics.stitching_via_count > 0
                || o.drc.metrics.dead_copper_islands > 0
                || o.drc.metrics.drc_warnings > 0
            {
                let _ = write!(
                    pour_str,
                    "  [sig={:.2}mm pour={:.2}mm sig_vias={} stitch={} zones={} dead={} warn={}]",
                    o.drc.metrics.signal_wirelength_mm,
                    o.drc.metrics.poured_net_wirelength_mm,
                    o.drc.metrics.signal_via_count,
                    o.drc.metrics.stitching_via_count,
                    o.drc.metrics.zone_count,
                    o.drc.metrics.dead_copper_islands,
                    o.drc.metrics.drc_warnings,
                );
            }
            let width_str = fixtures::format_width_fidelity_summary(&o.drc.metrics);
            let emc_str = fixtures::format_emc_quality_summary(&o.drc.metrics);
            let dp_str = fixtures::format_diff_pair_quality_summary(&o.drc.metrics);
            let _ = writeln!(
                out,
                "  [{status}] {:<18} nets={}/{}  len={:6.2}mm  vias={:<2}  drc={:<2}  iters={:<3}  {:.2}ms  drc_ms={:.2}ms{heap_str}{pour_str}{width_str}{emc_str}{dp_str}",
                o.scenario_id,
                o.drc.metrics.routed_nets,
                o.drc.metrics.total_nets,
                o.drc.metrics.total_wirelength_mm,
                o.drc.metrics.via_count,
                o.drc.error_count(),
                o.stats.iterations,
                o.stats.elapsed_ms,
                o.drc_elapsed_ms,
            );
            if let Some(err) = &o.error {
                let _ = writeln!(out, "         error: {err}");
            }
            for v in o.drc.violations.iter().take(5) {
                let _ = writeln!(out, "         DRC: {}", v.message);
            }
            if o.drc.violations.len() > 5 {
                let _ = writeln!(
                    out,
                    "         ... and {} more violation(s)",
                    o.drc.violations.len() - 5
                );
            }
        }
        if let Some(gallery) = &self.gallery_path {
            let _ = writeln!(out, "  SVG gallery: {}", gallery.display());
        }
        out
    }
}

/// Execute a single scenario on `router`, run independent DRC, and optionally write SVG output.
pub fn run_scenario<R: Router + ?Sized>(
    router: &R,
    scenario: &Scenario,
    cfg: &HarnessConfig,
) -> ScenarioOutcome {
    let router_name = router.name().to_string();
    let (output, error) = match router.route(&scenario.board) {
        Ok(out) => (out, None),
        Err(err) => (
            RouteOutput {
                solution: RoutingSolution::new(),
                stats: RouteStats::default(),
                debug: Default::default(),
            },
            Some(err.to_string()),
        ),
    };

    let drc_started = Instant::now();
    let drc = check_drc(&scenario.board, &output.solution);
    let drc_elapsed_ms = drc_started.elapsed().as_secs_f64() * 1000.0;

    let svg_path = if let Some(base_dir) = &cfg.output_dir {
        let mut svg_opts = cfg.svg_options.clone();
        svg_opts.title = Some(format!("{} :: {}", router_name, scenario.id));
        let svg = render_svg(
            &scenario.board,
            Some(&output.solution),
            Some(&drc),
            Some(&output.debug),
            &svg_opts,
        );
        let dir = base_dir.join(sanitize_path_segment(&router_name));
        if fs::create_dir_all(&dir).is_ok() {
            let path = dir.join(format!("{}.svg", scenario.id));
            if fs::write(&path, svg).is_ok() {
                Some(path)
            } else {
                None
            }
        } else {
            None
        }
    } else {
        None
    };

    ScenarioOutcome {
        scenario_id: scenario.id.to_string(),
        description: scenario.description.to_string(),
        router_name,
        drc,
        drc_elapsed_ms,
        stats: output.stats,
        svg_path,
        error,
    }
}

/// Execute a full list of scenarios on `router` and generate an HTML SVG gallery.
pub fn run_suite<R: Router + ?Sized>(
    router: &R,
    scenarios: &[Scenario],
    cfg: &HarnessConfig,
) -> SuiteReport {
    let router_name = router.name().to_string();
    if let Some(base_dir) = &cfg.output_dir {
        let dir = base_dir.join(sanitize_path_segment(&router_name));
        let _ = fs::create_dir_all(&dir);
    }

    let outcomes = map_suite(scenarios, cfg.jobs, |s| run_scenario(router, s, cfg));

    let gallery_path = cfg.output_dir.as_ref().and_then(|base_dir| {
        let dir = base_dir.join(sanitize_path_segment(&router_name));
        fs::create_dir_all(&dir).ok()?;
        let path = dir.join("index.html");
        let html = build_gallery_html(&router_name, &outcomes);
        fs::write(&path, html).ok()?;
        Some(path)
    });

    SuiteReport {
        router_name,
        outcomes,
        gallery_path,
    }
}

/// Convenience assertion for router crate integration tests: runs all canonical
/// scenarios, emits SVGs + gallery under `<base>/scenarios/<router>/`, and panics with a
/// formatted report if any fail.
pub fn assert_suite_clean<R: Router + ?Sized>(router: &R) -> SuiteReport {
    let cfg = HarnessConfig::default().with_suite_subdir("scenarios");
    let report = run_suite(router, &scenarios::all_scenarios(), &cfg);
    assert!(
        report.all_passed(),
        "Routing suite failed:\n{}",
        report.summary_table()
    );
    report
}

/// Returns `true` when a poured-board scenario outcome has `0` DRC errors and `0`
/// pour-integrity warnings (`DeadCopperIsland` or `LayerRoleViolation`), while still
/// allowing informational DFM/EMC diagnostics such as `ReferencePlaneVoid`.
pub fn pour_outcome_is_clean(outcome: &ScenarioOutcome) -> bool {
    outcome.passed()
        && !outcome.drc.violations.iter().any(|v| {
            matches!(
                v.kind,
                pcb_drc::ViolationKind::DeadCopperIsland { .. }
                    | pcb_drc::ViolationKind::LayerRoleViolation { .. }
            )
        })
}

/// Convenience assertion for poured-board router integration tests: runs all canonical
/// `pour_scenarios()`, emits SVGs + gallery under `<base>/pour/<router>/`, and panics with a
/// formatted report if any fail (requiring `0` DRC errors and `0` `DeadCopperIsland` /
/// `LayerRoleViolation` warnings).
pub fn assert_pour_suite_clean<R: Router + ?Sized>(router: &R) -> SuiteReport {
    let cfg = HarnessConfig::default().with_suite_subdir("pour");
    let report = run_suite(router, &scenarios::pour_scenarios(), &cfg);
    let all_clean = report.outcomes.iter().all(pour_outcome_is_clean);
    assert!(
        all_clean,
        "Pour routing suite failed:\n{}",
        report.summary_table()
    );
    report
}

/// Escape HTML special characters (`&`, `<`, `>`, `"`, `'`) for safe text and attribute embedding.
pub fn escape_html(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            _ => out.push(ch),
        }
    }
    out
}

fn build_gallery_html(router_name: &str, outcomes: &[ScenarioOutcome]) -> String {
    let router_name = escape_html(router_name);
    let mut html = String::with_capacity(4096);
    let _ = writeln!(
        html,
        r#"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>PCB Router Harness — {router_name}</title>
<style>
  body {{ background:#0b1120; color:#e2e8f0; font-family:ui-sans-serif, system-ui, sans-serif; margin:24px; }}
  h1 {{ font-size:20px; margin-bottom:16px; }}
  .grid {{ display:grid; grid-template-columns:repeat(auto-fill, minmax(460px, 1fr)); gap:18px; }}
  .card {{ background:#111827; border:1px solid #1f2937; border-radius:10px; overflow:hidden; }}
  .card-head {{ display:flex; justify-content:space-between; align-items:center; padding:10px 14px; background:#1e293b; font-family:ui-monospace, monospace; font-size:13px; }}
  .pass {{ color:#4ade80; font-weight:700; }}
  .fail {{ color:#f87171; font-weight:700; }}
  .desc {{ padding:8px 14px 4px; font-size:12px; color:#94a3b8; }}
  .meta {{ padding:0 14px 10px; font-size:12px; font-family:ui-monospace, monospace; color:#cbd5e1; }}
  .svg-wrap {{ padding:8px; text-align:center; background:#0f172a; }}
  .svg-wrap img {{ max-width:100%; height:auto; display:block; margin:0 auto; }}
  .back {{ display:inline-block; margin-bottom:10px; color:#38bdf8; text-decoration:none; font-size:13px; font-family:ui-monospace, monospace; }}
  .back:hover {{ text-decoration:underline; }}
</style>
</head>
<body>
<a class="back" href="../index.html">&larr; All engines dashboard</a>
<h1>PCB Router Harness — <code>{router_name}</code></h1>
<div class="grid">"#
    );

    for o in outcomes {
        let (badge_cls, badge_txt) = if o.passed() {
            ("pass", "PASS")
        } else {
            ("fail", "FAIL")
        };
        let scenario_id = escape_html(&o.scenario_id);
        let description = escape_html(&o.description);
        let heap_meta = o
            .stats
            .estimated_heap_bytes
            .map(|b| format!(" · heap {}", format_heap_bytes(b)))
            .unwrap_or_default();
        let _ = writeln!(
            html,
            r#"  <div class="card">
    <div class="card-head"><span>{scenario_id}</span><span class="{badge_cls}">{badge_txt}</span></div>
    <div class="desc">{description}</div>
    <div class="meta">nets {}/{} · len {:.2}mm · vias {} · drc {} · {:.2}ms · drc {:.2}ms{heap_meta}</div>
    <div class="svg-wrap"><img src="{scenario_id}.svg" alt="{scenario_id}"/></div>
  </div>"#,
            o.drc.metrics.routed_nets,
            o.drc.metrics.total_nets,
            o.drc.metrics.total_wirelength_mm,
            o.drc.metrics.via_count,
            o.drc.error_count(),
            o.stats.elapsed_ms,
            o.drc_elapsed_ms,
        );
    }

    html.push_str("</div>\n</body>\n</html>\n");
    html
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{Board, LayerId, Nm, Point, Rect};
    use pcb_drc::ViolationKind;
    use pcb_io::{
        KicadCoordTransform, KicadMetadata, KicadNetEncoding, KicadUuidStyle, RuleSource,
    };

    /// Minimal straight-line stub router for exercising harness runners, SVG
    /// emission, and DRC failure reporting in unit tests.
    #[derive(Copy, Clone, Debug, Default)]
    struct StubRouter;

    impl Router for StubRouter {
        fn name(&self) -> &str {
            "stub-router"
        }

        fn route(&self, board: &pcb_core::Board) -> Result<RouteOutput, pcb_core::RouteError> {
            board.validate()?;
            let top_layer = board
                .top_layer()
                .expect("validated board has at least one copper layer");
            let mut sol = RoutingSolution::new();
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
            Ok(RouteOutput {
                solution: sol,
                stats: RouteStats {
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
    fn harness_verifies_stub_router_and_writes_svg_gallery() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let cfg = HarnessConfig {
            output_dir: Some(tmp_dir.path().to_path_buf()),
            ..HarnessConfig::default()
        }
        .with_suite_subdir("scenarios");
        let report = run_suite(&StubRouter, &scenarios::all_scenarios(), &cfg);

        let direct = report
            .outcomes
            .iter()
            .find(|o| o.scenario_id == "direct_two_pad")
            .unwrap();
        assert!(direct.passed(), "direct_two_pad should pass");
        assert_eq!(
            direct.svg_path.as_ref().unwrap(),
            &tmp_dir
                .path()
                .join("scenarios")
                .join("stub-router")
                .join("direct_two_pad.svg")
        );
        assert!(direct.svg_path.as_ref().unwrap().exists());
        assert!(direct.drc_elapsed_ms >= 0.0);

        let detour = report
            .outcomes
            .iter()
            .find(|o| o.scenario_id == "obstacle_detour")
            .unwrap();
        assert!(!detour.passed());
        assert!(
            detour
                .drc
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::Keepout { .. }))
        );

        let crossing = report
            .outcomes
            .iter()
            .find(|o| o.scenario_id == "crossing_pair")
            .unwrap();
        assert!(!crossing.passed());
        assert!(
            crossing
                .drc
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::Clearance { .. }))
        );

        assert_eq!(
            report.gallery_path.as_ref().unwrap(),
            &tmp_dir
                .path()
                .join("scenarios")
                .join("stub-router")
                .join("index.html")
        );
        assert!(report.gallery_path.as_ref().unwrap().exists());
    }

    #[test]
    fn build_gallery_html_escapes_special_html_characters() {
        let outcome = ScenarioOutcome {
            scenario_id: r#"sc<&>"'id"#.into(),
            description: r#"Desc with <script>alert("x&'y'")</script>"#.into(),
            router_name: r#"r<&>"'n"#.into(),
            drc: DrcReport::default(),
            drc_elapsed_ms: 0.25,
            stats: RouteStats::default(),
            svg_path: None,
            error: None,
        };

        let html = build_gallery_html(r#"router & <"best"> 'v1'"#, &[outcome]);

        assert!(html.contains(
            "<title>PCB Router Harness — router &amp; &lt;&quot;best&quot;&gt; &#39;v1&#39;</title>"
        ));
        assert!(html.contains("<code>router &amp; &lt;&quot;best&quot;&gt; &#39;v1&#39;</code>"));
        assert!(html.contains("<span>sc&lt;&amp;&gt;&quot;&#39;id</span>"));
        assert!(html.contains(
            r#"<div class="desc">Desc with &lt;script&gt;alert(&quot;x&amp;&#39;y&#39;&quot;)&lt;/script&gt;</div>"#
        ));
        assert!(html.contains(
            r#"<img src="sc&lt;&amp;&gt;&quot;&#39;id.svg" alt="sc&lt;&amp;&gt;&quot;&#39;id"/>"#
        ));
        assert!(!html.contains("<script>"));
    }

    fn minimal_test_fixture(id: &str) -> KicadFixture {
        let mut b = Board::builder(id, Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let net = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(net),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(8.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(net),
        );
        let board = b.build();
        let reference = RoutingSolution::new();
        let ref_drc_started = Instant::now();
        let reference_drc = check_drc(&board, &reference);
        let reference_drc_elapsed_ms = ref_drc_started.elapsed().as_secs_f64() * 1000.0;
        KicadFixture {
            id: id.to_string(),
            path: PathBuf::from(format!("{id}.kicad_pcb")),
            description: "minimal test fixture".into(),
            board,
            reference,
            reference_drc,
            reference_drc_elapsed_ms,
            metadata: KicadMetadata {
                format_version: None,
                generator: None,
                rule_source: RuleSource::Default,
                footprints_count: 0,
                segments_count: 0,
                arcs_count: 0,
                vias_count: 0,
                copper_zones_count: 0,
                filled_polygons_count: 0,
                keepouts_count: 0,
                edge_cuts_loops: 0,
                original_origin_mm: (0.0, 0.0),
                coord_transform: KicadCoordTransform::default(),
                layer_names: std::collections::BTreeMap::new(),
                net_encoding: KicadNetEncoding::ByName,
                uuid_style: KicadUuidStyle::Uuid,
            },
            expectation: FixtureExpectation::default(),
            warnings: Vec::new(),
        }
    }

    #[test]
    fn run_kicad_fixture_respects_write_reference_svgs_toggle() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let tmp_root = tmp_dir.path().to_path_buf();
        let fixture = minimal_test_fixture("mini_board");
        let ref_svg = tmp_root.join("kicad-reference").join("mini_board.svg");

        // 1. With write_reference_svgs = false, router SVG is written but reference SVG is skipped.
        let cfg_skip = HarnessConfig {
            output_dir: Some(tmp_root.clone()),
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: None,
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };
        let out_skip = run_kicad_fixture(&StubRouter, &fixture, &cfg_skip);
        assert!(out_skip.svg_path.as_ref().unwrap().exists());
        assert!(out_skip.reference_svg_path.is_none());
        assert!(!ref_svg.exists());
        assert!(out_skip.drc_elapsed_ms >= 0.0);
        assert_eq!(
            out_skip.reference_drc_elapsed_ms,
            fixture.reference_drc_elapsed_ms
        );

        // Existing reference SVG is not overwritten when write_reference_svgs = false.
        fs::create_dir_all(ref_svg.parent().unwrap()).unwrap();
        fs::write(&ref_svg, "<!-- sentinel -->").unwrap();
        let out_keep = run_kicad_fixture(&StubRouter, &fixture, &cfg_skip);
        assert!(out_keep.reference_svg_path.is_none());
        assert_eq!(fs::read_to_string(&ref_svg).unwrap(), "<!-- sentinel -->");

        // 2. With write_reference_svgs = true (the default), reference SVG is rendered and written.
        let cfg_write = HarnessConfig {
            output_dir: Some(tmp_root),
            ..HarnessConfig::default()
        };
        assert!(cfg_write.write_reference_svgs);
        let out_write = run_kicad_fixture(&StubRouter, &fixture, &cfg_write);
        assert_eq!(out_write.reference_svg_path.as_ref(), Some(&ref_svg));
        let written = fs::read_to_string(&ref_svg).unwrap();
        assert!(written.contains("<svg"));
    }

    #[test]
    fn format_heap_bytes_formats_binary_units() {
        assert_eq!(format_heap_bytes(0), "0 B");
        assert_eq!(format_heap_bytes(512), "512 B");
        assert_eq!(format_heap_bytes(1024), "1.0 KiB");
        assert_eq!(format_heap_bytes(1536), "1.5 KiB");
        assert_eq!(format_heap_bytes(1024 * 1024), "1.0 MiB");
        assert_eq!(format_heap_bytes(7_864_320), "7.5 MiB");
        assert_eq!(format_heap_bytes(1024 * 1024 * 1024), "1.00 GiB");
    }

    #[test]
    fn summary_tables_surface_drc_timing_and_optional_heap_bytes() {
        let scenario_report = SuiteReport {
            router_name: "test-router".into(),
            outcomes: vec![
                ScenarioOutcome {
                    scenario_id: "with_heap".into(),
                    description: "desc".into(),
                    router_name: "test-router".into(),
                    drc: DrcReport::default(),
                    drc_elapsed_ms: 1.25,
                    stats: RouteStats {
                        elapsed_ms: 3.50,
                        iterations: 2,
                        estimated_heap_bytes: Some(2 * 1024 * 1024),
                        notes: Vec::new(),
                        phases: Vec::new(),
                    },
                    svg_path: None,
                    error: None,
                },
                ScenarioOutcome {
                    scenario_id: "no_heap".into(),
                    description: "desc".into(),
                    router_name: "test-router".into(),
                    drc: DrcReport::default(),
                    drc_elapsed_ms: 0.40,
                    stats: RouteStats {
                        elapsed_ms: 0.10,
                        iterations: 1,
                        estimated_heap_bytes: None,
                        notes: Vec::new(),
                        phases: Vec::new(),
                    },
                    svg_path: None,
                    error: None,
                },
            ],
            gallery_path: None,
        };

        let table = scenario_report.summary_table();
        assert!(table.contains("drc_ms=1.25ms  heap=2.0 MiB"));
        assert!(table.contains("drc_ms=0.40ms\n"));

        let fixture = minimal_test_fixture("mini_board");
        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: None,
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };
        let mut outcome = run_kicad_fixture(&StubRouter, &fixture, &cfg);
        outcome.drc_elapsed_ms = 2.34;
        outcome.reference_drc_elapsed_ms = 4.56;
        outcome.stats.estimated_heap_bytes = Some(58_930_000);
        let fx_report = FixtureSuiteReport {
            router_name: "test-router".into(),
            outcomes: vec![outcome],
        };
        let fx_table = fx_report.summary_table(false);
        assert!(fx_table.contains("drc_ms=2.34ms (ref 4.56ms)  heap=56.2 MiB"));
        assert!(fx_table.contains("total drc: 2.34ms (ref 4.56ms) | peak heap: 56.2 MiB"));
    }

    #[test]
    fn load_kicad_fixtures_filtered_selects_and_validates_ids() {
        let dir = default_fixtures_dir();
        let single = load_kicad_fixtures_filtered(&dir, &["sample_breakout".to_string()]).unwrap();
        assert_eq!(single.len(), 1);
        assert_eq!(single[0].id, "sample_breakout");
        assert!(single[0].reference_drc_elapsed_ms >= 0.0);

        // Duplicate IDs do not load the same fixture twice.
        let dup = load_kicad_fixtures_filtered(
            &dir,
            &["sample_breakout".to_string(), "sample_breakout".to_string()],
        )
        .unwrap();
        assert_eq!(dup.len(), 1);

        // Unknown ID produces a clear error listing available fixtures.
        let err = load_kicad_fixtures_filtered(&dir, &["does_not_exist".to_string()]).unwrap_err();
        assert!(err.contains("does_not_exist"), "unexpected error: {err}");
        assert!(err.contains("sample_breakout"), "unexpected error: {err}");

        // Non-existent directory fails closed both with and without filters.
        let missing_dir = dir.join("__nonexistent_fixtures_dir__");
        let missing_unfiltered = load_kicad_fixtures_filtered(&missing_dir, &[]).unwrap_err();
        assert!(
            missing_unfiltered.contains("does not exist"),
            "unexpected error: {missing_unfiltered}"
        );
        let missing_err =
            load_kicad_fixtures_filtered(&missing_dir, &["sample_breakout".to_string()])
                .unwrap_err();
        assert!(missing_err.contains("sample_breakout"));
        assert!(missing_err.contains("does not exist"));

        // Empty directory with no .kicad_pcb files also fails closed.
        let empty_dir = tempfile::TempDir::new().unwrap();
        let empty_err = load_kicad_fixtures_filtered(empty_dir.path(), &[]).unwrap_err();
        assert!(
            empty_err.contains("no .kicad_pcb fixtures found"),
            "unexpected error: {empty_err}"
        );

        // Empty or whitespace-only filter IDs fail closed.
        for bad_filter in ["", "   "] {
            let empty_filter_err =
                load_kicad_fixtures_filtered(&dir, &[bad_filter.to_string()]).unwrap_err();
            assert!(
                empty_filter_err.contains("empty fixture filter"),
                "unexpected error for {bad_filter:?}: {empty_filter_err}"
            );
        }
    }

    #[test]
    fn manifest_parses_allow_blind_buried_vias_override() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let dir = tmp_dir.path();

        let make_pcb = |via_layers: &str| {
            format!(
                r#"(kicad_pcb
                  (version 20240108)
                  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
                  (net 0 "")
                  (net 1 "SIG1")
                  (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
                  (footprint "Test:J1"
                    (at 4 5)
                    (property "Reference" "J1")
                    (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
                  )
                  (footprint "Test:J2"
                    (at 16 5)
                    (property "Reference" "J2")
                    (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
                  )
                  (segment (start 4 5) (end 16 5) (width 0.25) (layer "F.Cu") (net 1))
                  (via (at 10 5) (size 0.6) (drill 0.3) (layers {via_layers}) (net 1))
                )"#
            )
        };
        // Through-via-only board (defaults to false) overridden to true by manifest.json,
        // and blind-via board (would infer true) overridden to false by manifest.json.
        fs::write(
            dir.join("allow_true.kicad_pcb"),
            make_pcb(r#""F.Cu" "B.Cu""#),
        )
        .unwrap();
        fs::write(
            dir.join("allow_false.kicad_pcb"),
            make_pcb(r#""F.Cu" "In1.Cu""#),
        )
        .unwrap();
        fs::write(
            dir.join("manifest.json"),
            r#"{
              "defaults": { "expect_pass": false },
              "fixtures": {
                "allow_true": {
                  "rules": { "allow_blind_buried_vias": true }
                },
                "allow_false": {
                  "rules": { "allow_blind_buried_vias": false }
                }
              }
            }"#,
        )
        .unwrap();

        let fixtures = load_kicad_fixtures(dir).unwrap();
        let f_true = fixtures.iter().find(|f| f.id == "allow_true").unwrap();
        let f_false = fixtures.iter().find(|f| f.id == "allow_false").unwrap();
        assert!(f_true.board.rules.allow_blind_buried_vias);
        assert_eq!(f_true.metadata.rule_source, RuleSource::Override);
        assert!(!f_false.board.rules.allow_blind_buried_vias);
        assert_eq!(f_false.metadata.rule_source, RuleSource::Override);
    }

    #[test]
    fn manifest_supports_floor_overrides_and_clamps_stricter_imported_floors() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let dir = tmp_dir.path();

        let pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "") (net 1 "SIG")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (footprint "R" (at 4 5) (property "Reference" "R1")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG")))
          (footprint "R" (at 16 5) (property "Reference" "R2")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG")))
          (segment (start 4 5) (end 16 5) (width 0.25) (layer "F.Cu") (net 1))
        )"#;
        let pro = r#"{
          "board": {
            "design_settings": {
              "rules": {
                "min_track_width": 0.2,
                "min_clearance": 0.2,
                "min_via_diameter": 0.5,
                "min_through_hole_diameter": 0.25,
                "min_via_annular_width": 0.125
              }
            }
          }
        }"#;
        fs::write(dir.join("clamp_target.kicad_pcb"), pcb).unwrap();
        fs::write(dir.join("clamp_target.kicad_pro"), pro).unwrap();
        fs::write(dir.join("explicit_floors.kicad_pcb"), pcb).unwrap();
        fs::write(
            dir.join("manifest.json"),
            r#"{
              "fixtures": {
                "clamp_target": {
                  "rules": {
                    "trace_width_mm": 0.15,
                    "clearance_mm": 0.15,
                    "via_diameter_mm": 0.4,
                    "via_drill_mm": 0.2
                  }
                },
                "explicit_floors": {
                  "rules": {
                    "trace_width_mm": 0.25,
                    "min_trace_width_mm": 0.12,
                    "min_clearance_mm": 0.1,
                    "min_via_diameter_mm": 0.45,
                    "min_via_drill_mm": 0.2,
                    "min_via_annular_ring_mm": 0.1,
                    "min_hole_clearance_mm": 0.25,
                    "min_hole_to_hole_mm": 0.3,
                    "nets": {
                      "SIG": {
                        "via_diameter_mm": 0.9,
                        "via_drill_mm": 0.45
                      }
                    }
                  }
                }
              }
            }"#,
        )
        .unwrap();

        let fixtures = load_kicad_fixtures(dir).unwrap();
        let clamped = fixtures.iter().find(|f| f.id == "clamp_target").unwrap();
        assert!(clamped.board.validate().is_ok());
        assert_eq!(clamped.board.rules.trace_width, Nm::from_mm(0.15));
        assert_eq!(clamped.board.rules.min_trace_width, Some(Nm::from_mm(0.15)));
        assert_eq!(clamped.board.rules.clearance, Nm::from_mm(0.15));
        assert_eq!(clamped.board.rules.min_clearance, Some(Nm::from_mm(0.15)));
        assert_eq!(clamped.board.rules.via_diameter, Nm::from_mm(0.4));
        assert_eq!(clamped.board.rules.min_via_diameter, Some(Nm::from_mm(0.4)));
        assert_eq!(clamped.board.rules.via_drill, Nm::from_mm(0.2));
        assert_eq!(clamped.board.rules.min_via_drill, Some(Nm::from_mm(0.2)));
        assert_eq!(
            clamped.board.rules.min_via_annular_ring,
            Some(Nm::from_mm(0.1))
        );

        let explicit = fixtures.iter().find(|f| f.id == "explicit_floors").unwrap();
        assert!(explicit.board.validate().is_ok());
        assert_eq!(explicit.board.rules.trace_width, Nm::from_mm(0.25));
        assert_eq!(
            explicit.board.rules.min_trace_width,
            Some(Nm::from_mm(0.12))
        );
        assert_eq!(explicit.board.rules.min_clearance, Some(Nm::from_mm(0.1)));
        assert_eq!(
            explicit.board.rules.min_via_diameter,
            Some(Nm::from_mm(0.45))
        );
        assert_eq!(explicit.board.rules.min_via_drill, Some(Nm::from_mm(0.2)));
        assert_eq!(
            explicit.board.rules.min_via_annular_ring,
            Some(Nm::from_mm(0.1))
        );
        let sig_net = explicit
            .board
            .nets
            .iter()
            .find(|n| n.name == "SIG")
            .expect("SIG net");
        assert_eq!(sig_net.via_diameter, Some(Nm::from_mm(0.9)));
        assert_eq!(sig_net.via_drill, Some(Nm::from_mm(0.45)));
        assert_eq!(
            explicit.board.rules.min_hole_clearance,
            Some(Nm::from_mm(0.25))
        );
        assert_eq!(
            explicit.board.rules.min_hole_to_hole,
            Some(Nm::from_mm(0.3))
        );
    }

    #[test]
    fn escape_html_escapes_special_chars_and_preserves_plain_text() {
        assert_eq!(escape_html(""), "");
        assert_eq!(escape_html("pcb-router-rs 123"), "pcb-router-rs 123");
        assert_eq!(escape_html("&"), "&amp;");
        assert_eq!(escape_html("<"), "&lt;");
        assert_eq!(escape_html(">"), "&gt;");
        assert_eq!(escape_html("\""), "&quot;");
        assert_eq!(escape_html("'"), "&#39;");
        assert_eq!(
            escape_html(r#"<a title="a&b">'x'</a>"#),
            "&lt;a title=&quot;a&amp;b&quot;&gt;&#39;x&#39;&lt;/a&gt;"
        );
    }

    #[test]
    fn all_eleven_kicad_reference_boards_pass_upgraded_drc_and_svg_rendering() {
        let dir = default_fixtures_dir();
        let fixtures = load_kicad_fixtures(&dir).expect("load all 11 KiCad fixtures");
        assert_eq!(
            fixtures.len(),
            11,
            "expected all 11 KiCad reference boards in fixtures/kicad"
        );

        for fx in &fixtures {
            let errs_by_kind: Vec<_> = fx
                .reference_drc
                .violations
                .iter()
                .filter(|v| v.severity == pcb_drc::Severity::Error)
                .collect();
            let dead_errs = errs_by_kind
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::DeadCopperIsland { .. }))
                .count();
            let conn_errs = errs_by_kind
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::UnconnectedNet { .. }))
                .count();
            let zone_errs = errs_by_kind
                .iter()
                .filter(|v| {
                    matches!(
                        v.kind,
                        ViolationKind::Clearance { .. }
                            | ViolationKind::Keepout { .. }
                            | ViolationKind::BoardEdge { .. }
                            | ViolationKind::DeadCopperIsland { .. }
                            | ViolationKind::UnconnectedNet { .. }
                            | ViolationKind::StarvedThermal { .. }
                    )
                })
                .count();
            println!(
                "  {:<22} errs={} (zone/conn={zone_errs}, dead={dead_errs}, conn={conn_errs}) warns={} nets={}/{} vias={} (sig={}, stitch={}) zones={} sig_len={:.1}mm pour_len={:.1}mm",
                fx.id,
                fx.reference_drc.error_count(),
                fx.reference_drc.warning_count(),
                fx.reference_drc.metrics.routed_nets,
                fx.reference_drc.metrics.total_nets,
                fx.reference_drc.metrics.via_count,
                fx.reference_drc.metrics.signal_via_count,
                fx.reference_drc.metrics.stitching_via_count,
                fx.reference_drc.metrics.zone_count,
                fx.reference_drc.metrics.signal_wirelength_mm,
                fx.reference_drc.metrics.poured_net_wirelength_mm,
            );
            assert_eq!(
                zone_errs,
                0,
                "KiCad reference '{}' had unexpected zone/clearance/keepout/edge/dead/connectivity errors: {:?}",
                fx.id,
                errs_by_kind.iter().take(5).collect::<Vec<_>>()
            );
            assert_eq!(
                fx.reference_drc.metrics.signal_via_count
                    + fx.reference_drc.metrics.stitching_via_count,
                fx.reference_drc.metrics.via_count
            );
            assert!(
                (fx.reference_drc.metrics.signal_wirelength_mm
                    + fx.reference_drc.metrics.poured_net_wirelength_mm
                    - fx.reference_drc.metrics.total_wirelength_mm)
                    .abs()
                    < 1e-6
            );

            let svg = render_svg(
                &fx.board,
                Some(&fx.reference),
                Some(&fx.reference_drc),
                None,
                &SvgOptions::default(),
            );
            assert!(svg.starts_with("<svg "));
            assert!(svg.ends_with("</svg>\n"));
            if !fx.reference.zones.is_empty() {
                assert!(
                    svg.contains(r#"fill-rule="evenodd""#),
                    "poured reference '{}' SVG must render zones with even-odd paths",
                    fx.id
                );
            }
        }
    }

    struct LayerRouter {
        layer: LayerId,
    }

    impl Router for LayerRouter {
        fn name(&self) -> &str {
            "layer-router"
        }

        fn route(&self, board: &Board) -> Result<RouteOutput, pcb_core::RouteError> {
            let mut sol = RoutingSolution::new();
            for net in &board.nets {
                let pads: Vec<_> = board.pads_on_net(net.id).collect();
                for pair in pads.windows(2) {
                    sol.tracks.push(pcb_core::Track {
                        net: net.id,
                        layer: self.layer,
                        start: pair[0].position,
                        end: pair[1].position,
                        width: board.effective_trace_width(net.id),
                    });
                }
            }
            Ok(RouteOutput {
                solution: sol,
                stats: RouteStats::default(),
                debug: Default::default(),
            })
        }
    }

    #[test]
    fn max_drc_warnings_enforced_as_budget_violation_and_ignores_reference_warnings() {
        let mut b = Board::builder("warn_budget", Rect::from_mm(0.0, 0.0, 20.0, 10.0))
            .custom_layers(vec![
                pcb_core::Layer::with_role(LayerId(0), "F.Cu", pcb_core::LayerRole::Signal),
                pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Power),
                pcb_core::Layer::with_role(LayerId(2), "B.Cu", pcb_core::LayerRole::Signal),
            ]);
        let sig = b.add_net("SIG");
        b.add_tht_pad(
            "P1",
            Point::mm(4.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(sig),
        );
        b.add_tht_pad(
            "P2",
            Point::mm(16.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(sig),
        );
        let board = b.build();

        // Reference routes SIG on the Power layer -> produces a LayerRoleViolation Warning!
        let mut reference = RoutingSolution::new();
        reference.tracks.push(pcb_core::Track {
            net: sig,
            layer: LayerId(1),
            start: Point::mm(4.0, 5.0),
            end: Point::mm(16.0, 5.0),
            width: board.effective_trace_width(sig),
        });
        let reference_drc = check_drc(&board, &reference);
        assert!(reference_drc.is_clean());
        assert!(
            reference_drc.warning_count() >= 1,
            "reference must emit at least one advisory warning"
        );

        let fixture = KicadFixture {
            id: "warn_budget".to_string(),
            path: PathBuf::from("warn_budget.kicad_pcb"),
            description: "warning budget test".into(),
            board,
            reference,
            reference_drc,
            reference_drc_elapsed_ms: 0.1,
            metadata: KicadMetadata {
                format_version: None,
                generator: None,
                rule_source: RuleSource::Default,
                footprints_count: 0,
                segments_count: 1,
                arcs_count: 0,
                vias_count: 0,
                copper_zones_count: 0,
                filled_polygons_count: 0,
                keepouts_count: 0,
                edge_cuts_loops: 0,
                original_origin_mm: (0.0, 0.0),
                coord_transform: KicadCoordTransform::default(),
                layer_names: std::collections::BTreeMap::new(),
                net_encoding: KicadNetEncoding::ByName,
                uuid_style: KicadUuidStyle::Uuid,
            },
            expectation: FixtureExpectation {
                expect_pass: true,
                max_drc_warnings: Some(0),
                ..Default::default()
            },
            warnings: Vec::new(),
        };

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: None,
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };

        // Router routing on F.Cu (Signal) has 0 warnings -> PASS despite reference_drc warnings.
        let clean = run_kicad_fixture(&LayerRouter { layer: LayerId(0) }, &fixture, &cfg);
        assert!(clean.passed());
        assert_eq!(clean.drc.warning_count(), 0);
        assert!(clean.budget_violations.is_empty());
        assert_eq!(clean.status(false), FixtureStatus::Pass);

        // Router routing on In1.Cu (Power) has 1 warning -> DRC clean, but budget_violation -> FAIL.
        let warned = run_kicad_fixture(&LayerRouter { layer: LayerId(1) }, &fixture, &cfg);
        assert!(warned.passed(), "warnings must not fail drc.is_clean()");
        assert_eq!(warned.drc.warning_count(), 1);
        assert_eq!(warned.budget_violations.len(), 1);
        assert!(
            warned.budget_violations[0].contains("DRC warnings 1 > max 0"),
            "unexpected budget violation: {:?}",
            warned.budget_violations
        );
        assert_eq!(warned.status(false), FixtureStatus::Fail);
    }

    #[test]
    fn manifest_defaults_max_drc_warnings_inherited_and_overridable() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let dir = tmp_dir.path();

        let pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "") (net 1 "SIG")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (footprint "R" (at 4 5) (property "Reference" "R1")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG")))
          (footprint "R" (at 16 5) (property "Reference" "R2")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG")))
          (segment (start 4 5) (end 16 5) (width 0.25) (layer "F.Cu") (net 1))
        )"#;
        fs::write(dir.join("inherits_default.kicad_pcb"), pcb).unwrap();
        fs::write(dir.join("overrides_limit.kicad_pcb"), pcb).unwrap();
        fs::write(dir.join("unlisted_board.kicad_pcb"), pcb).unwrap();
        fs::write(
            dir.join("manifest.json"),
            r#"{
              "defaults": {
                "expect_pass": true,
                "max_drc_warnings": 0
              },
              "fixtures": {
                "inherits_default": {
                  "description": "inherits default max_drc_warnings"
                },
                "overrides_limit": {
                  "max_drc_warnings": 3
                }
              }
            }"#,
        )
        .unwrap();

        let fixtures = load_kicad_fixtures(dir).unwrap();
        let inh = fixtures
            .iter()
            .find(|f| f.id == "inherits_default")
            .unwrap();
        let ovr = fixtures.iter().find(|f| f.id == "overrides_limit").unwrap();
        let unl = fixtures.iter().find(|f| f.id == "unlisted_board").unwrap();
        assert_eq!(inh.expectation.max_drc_warnings, Some(0));
        assert_eq!(ovr.expectation.max_drc_warnings, Some(3));
        assert_eq!(unl.expectation.max_drc_warnings, Some(0));
    }

    #[test]
    fn parse_jobs_env_handles_auto_serial_scoped_and_invalid_values() {
        assert_eq!(parse_jobs_env(None), None);
        assert_eq!(parse_jobs_env(Some("")), None);
        assert_eq!(parse_jobs_env(Some("   ")), None);
        assert_eq!(parse_jobs_env(Some("0")), None);
        assert_eq!(parse_jobs_env(Some(" 0 ")), None);
        assert_eq!(parse_jobs_env(Some("1")), NonZeroUsize::new(1));
        assert_eq!(parse_jobs_env(Some("4")), NonZeroUsize::new(4));
        assert_eq!(parse_jobs_env(Some(" 8 ")), NonZeroUsize::new(8));
        assert_eq!(parse_jobs_env(Some("-1")), None);
        assert_eq!(parse_jobs_env(Some("abc")), None);
        assert_eq!(parse_jobs_env(Some("999999999999999999999999999999")), None);
    }

    #[test]
    fn run_suite_serial_runs_on_caller_thread_and_parallel_uses_scoped_pool_preserving_order() {
        use std::sync::{Barrier, Mutex};
        use std::thread::ThreadId;

        struct RecordingRouter {
            threads: Mutex<Vec<ThreadId>>,
            barrier: Option<Barrier>,
        }

        impl Router for RecordingRouter {
            fn name(&self) -> &str {
                "recording-router"
            }

            fn route(&self, board: &Board) -> Result<RouteOutput, pcb_core::RouteError> {
                self.threads
                    .lock()
                    .unwrap()
                    .push(std::thread::current().id());
                if let Some(barrier) = &self.barrier {
                    barrier.wait();
                }
                StubRouter.route(board)
            }
        }

        let scenarios_list = scenarios::all_scenarios();
        let expected_ids: Vec<&str> = scenarios_list.iter().map(|s| s.id).collect();
        let caller_tid = std::thread::current().id();

        // 1. Serial mode (jobs = Some(1)) runs directly on the caller thread and preserves order.
        let serial_dir = tempfile::TempDir::new().unwrap();
        let serial_router = RecordingRouter {
            threads: Mutex::new(Vec::new()),
            barrier: None,
        };
        let serial_cfg = HarnessConfig {
            output_dir: Some(serial_dir.path().to_path_buf()),
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };
        let serial_report = run_suite(&serial_router, &scenarios_list, &serial_cfg);
        let serial_ids: Vec<&str> = serial_report
            .outcomes
            .iter()
            .map(|o| o.scenario_id.as_str())
            .collect();
        assert_eq!(serial_ids, expected_ids);
        assert!(
            serial_router
                .threads
                .lock()
                .unwrap()
                .iter()
                .all(|&tid| tid == caller_tid),
            "serial mode must run exclusively on the caller thread"
        );
        assert!(serial_report.gallery_path.as_ref().unwrap().exists());

        // 2. Scoped parallel mode (jobs = Some(2)) preserves exact order and writes all SVGs.
        let parallel_dir = tempfile::TempDir::new().unwrap();
        let parallel_router = RecordingRouter {
            threads: Mutex::new(Vec::new()),
            barrier: None,
        };
        let parallel_cfg = HarnessConfig {
            output_dir: Some(parallel_dir.path().to_path_buf()),
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(2),
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };
        let parallel_report = run_suite(&parallel_router, &scenarios_list, &parallel_cfg);
        let parallel_ids: Vec<&str> = parallel_report
            .outcomes
            .iter()
            .map(|o| o.scenario_id.as_str())
            .collect();
        assert_eq!(parallel_ids, expected_ids);
        assert!(
            parallel_router
                .threads
                .lock()
                .unwrap()
                .iter()
                .all(|&tid| tid != caller_tid),
            "scoped rayon pool must execute on worker threads rather than the caller thread"
        );
        for outcome in &parallel_report.outcomes {
            assert!(outcome.svg_path.as_ref().unwrap().exists());
        }
        assert!(parallel_report.gallery_path.as_ref().unwrap().exists());

        // 3. Barrier proof that jobs = Some(2) genuinely executes two scenarios concurrently.
        let two_scenarios = &scenarios_list[..2];
        let concurrent_router = RecordingRouter {
            threads: Mutex::new(Vec::new()),
            barrier: Some(Barrier::new(2)),
        };
        let concurrent_cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(2),
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };
        let concurrent_report = run_suite(&concurrent_router, two_scenarios, &concurrent_cfg);
        assert_eq!(concurrent_report.outcomes.len(), 2);
        assert_eq!(
            concurrent_report.outcomes[0].scenario_id,
            two_scenarios[0].id
        );
        assert_eq!(
            concurrent_report.outcomes[1].scenario_id,
            two_scenarios[1].id
        );
    }

    #[test]
    fn run_kicad_suite_preserves_order_and_enforces_max_elapsed_ms_in_serial_and_parallel() {
        struct FixedElapsedRouter {
            elapsed_ms: f64,
        }

        impl Router for FixedElapsedRouter {
            fn name(&self) -> &str {
                "fixed-elapsed-router"
            }

            fn route(&self, board: &Board) -> Result<RouteOutput, pcb_core::RouteError> {
                let mut out = StubRouter.route(board)?;
                out.stats.elapsed_ms = self.elapsed_ms;
                Ok(out)
            }
        }

        let ids = ["zeta_board", "alpha_board", "mu_board", "beta_board"];
        let mut fixtures: Vec<KicadFixture> =
            ids.iter().map(|id| minimal_test_fixture(id)).collect();
        fixtures[1].expectation.expect_pass = true;
        fixtures[1].expectation.max_elapsed_ms = Some(10.0);

        let router = FixedElapsedRouter { elapsed_ms: 25.0 };

        for jobs in [NonZeroUsize::new(1), NonZeroUsize::new(2), None] {
            let tmp_dir = tempfile::TempDir::new().unwrap();
            let cfg = HarnessConfig {
                output_dir: Some(tmp_dir.path().to_path_buf()),
                svg_options: SvgOptions::default(),
                write_reference_svgs: true,
                jobs,
                kicad_export_dir: None,
                kicad_export_options: KicadExportOptions::default(),
            };
            let report = run_kicad_suite(&router, &fixtures, &cfg);
            let actual_ids: Vec<&str> = report
                .outcomes
                .iter()
                .map(|o| o.fixture_id.as_str())
                .collect();
            assert_eq!(actual_ids, ids, "order mismatch for jobs={jobs:?}");
            assert_eq!(
                report.outcomes[1].status(false),
                FixtureStatus::Fail,
                "max_elapsed_ms must be enforced for jobs={jobs:?}"
            );
            assert!(
                report.outcomes[1]
                    .budget_violations
                    .iter()
                    .any(|v| v.contains("solve time")),
                "missing solve time budget violation for jobs={jobs:?}"
            );
            for outcome in &report.outcomes {
                assert!(outcome.svg_path.as_ref().unwrap().exists());
                assert!(outcome.reference_svg_path.as_ref().unwrap().exists());
            }
        }
    }

    #[test]
    fn manifest_parses_per_net_rules_and_converts_to_design_rules_override() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let dir = tmp_dir.path();

        let pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "") (net 1 "VCC") (net 2 "SIG")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (footprint "R" (at 4 5) (property "Reference" "R1")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VCC")))
          (footprint "R" (at 16 5) (property "Reference" "R2")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VCC")))
          (segment (start 4 5) (end 16 5) (width 0.25) (layer "F.Cu") (net 1))
        )"#;
        fs::write(dir.join("net_rules_board.kicad_pcb"), pcb).unwrap();
        fs::write(
            dir.join("manifest.json"),
            r#"{
              "defaults": {
                "expect_pass": false,
                "max_under_target_wirelength_mm": 0.0
              },
              "fixtures": {
                "net_rules_board": {
                  "rules": {
                    "trace_width_mm": 0.25,
                    "min_trace_width_mm": 0.15,
                    "nets": {
                      "VCC": {
                        "trace_width_mm": 0.8,
                        "min_trace_width_mm": 0.2,
                        "clearance_mm": 0.3
                      }
                    }
                  }
                }
              }
            }"#,
        )
        .unwrap();

        let fixtures = load_kicad_fixtures(dir).unwrap();
        let fx = fixtures.iter().find(|f| f.id == "net_rules_board").unwrap();
        let vcc_override = fx
            .expectation
            .load_options
            .rules_override
            .nets
            .get("VCC")
            .expect("VCC override should be parsed from manifest rules.nets");
        assert_eq!(vcc_override.trace_width, Some(Nm::from_mm(0.8)));
        assert_eq!(vcc_override.min_trace_width, Some(Nm::from_mm(0.2)));
        assert_eq!(vcc_override.clearance, Some(Nm::from_mm(0.3)));

        let vcc_id = fx
            .board
            .nets
            .iter()
            .find(|n| n.name == "VCC")
            .expect("VCC net")
            .id;
        assert_eq!(fx.board.effective_trace_width(vcc_id), Nm::from_mm(0.8));
        assert_eq!(fx.board.effective_min_trace_width(vcc_id), Nm::from_mm(0.2));
        assert_eq!(
            fx.board.effective_clearance(Some(vcc_id), None),
            Nm::from_mm(0.3)
        );
        assert_eq!(fx.expectation.max_under_target_wirelength_mm, Some(0.0));
        assert_eq!(fx.expectation.min_wide_net_compliance_pct, None);
    }

    #[test]
    fn manifest_width_fidelity_budgets_inherited_overridable_and_enforced() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let dir = tmp_dir.path();

        let pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "") (net 1 "VCC")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (footprint "R" (at 4 5) (property "Reference" "R1")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VCC")))
          (footprint "R" (at 16 5) (property "Reference" "R2")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VCC")))
          (segment (start 4 5) (end 16 5) (width 0.8) (layer "F.Cu") (net 1))
        )"#;
        fs::write(dir.join("inherits_budget.kicad_pcb"), pcb).unwrap();
        fs::write(dir.join("overrides_budget.kicad_pcb"), pcb).unwrap();
        fs::write(dir.join("unlisted_budget.kicad_pcb"), pcb).unwrap();
        fs::write(
            dir.join("manifest.json"),
            r#"{
              "defaults": {
                "expect_pass": true,
                "max_under_target_wirelength_mm": 0.0,
                "min_wide_net_compliance_pct": 80.0
              },
              "fixtures": {
                "inherits_budget": {
                  "rules": {
                    "trace_width_mm": 0.25,
                    "min_trace_width_mm": 0.15,
                    "nets": {
                      "VCC": { "trace_width_mm": 0.8, "min_trace_width_mm": 0.2 }
                    }
                  }
                },
                "overrides_budget": {
                  "max_under_target_wirelength_mm": 5.0,
                  "min_wide_net_compliance_pct": 50.0,
                  "rules": {
                    "trace_width_mm": 0.25,
                    "min_trace_width_mm": 0.15,
                    "nets": {
                      "VCC": { "trace_width_mm": 0.8, "min_trace_width_mm": 0.2 }
                    }
                  }
                }
              }
            }"#,
        )
        .unwrap();

        let fixtures = load_kicad_fixtures(dir).unwrap();
        let inh = fixtures.iter().find(|f| f.id == "inherits_budget").unwrap();
        let ovr = fixtures
            .iter()
            .find(|f| f.id == "overrides_budget")
            .unwrap();
        let unl = fixtures.iter().find(|f| f.id == "unlisted_budget").unwrap();
        assert_eq!(inh.expectation.max_under_target_wirelength_mm, Some(0.0));
        assert_eq!(inh.expectation.min_wide_net_compliance_pct, Some(80.0));
        assert_eq!(ovr.expectation.max_under_target_wirelength_mm, Some(5.0));
        assert_eq!(ovr.expectation.min_wide_net_compliance_pct, Some(50.0));
        assert_eq!(unl.expectation.max_under_target_wirelength_mm, Some(0.0));
        assert_eq!(unl.expectation.min_wide_net_compliance_pct, Some(80.0));

        // Router that emits 4 mm at 0.4 mm (under 0.8 mm target) + 8 mm at 0.8 mm (66.7% compliance).
        struct SplitWidthRouter;
        impl Router for SplitWidthRouter {
            fn name(&self) -> &str {
                "split-width"
            }
            fn route(&self, board: &Board) -> Result<RouteOutput, pcb_core::RouteError> {
                let net = board.nets[0].id;
                let mut sol = RoutingSolution::new();
                sol.tracks.push(pcb_core::Track {
                    net,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 5.0),
                    end: Point::mm(8.0, 5.0),
                    width: Nm::from_mm(0.4),
                });
                sol.tracks.push(pcb_core::Track {
                    net,
                    layer: LayerId::TOP,
                    start: Point::mm(8.0, 5.0),
                    end: Point::mm(16.0, 5.0),
                    width: Nm::from_mm(0.8),
                });
                Ok(RouteOutput {
                    solution: sol,
                    stats: RouteStats::default(),
                    debug: Default::default(),
                })
            }
        }

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: None,
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };

        // Against strict defaults (max_under_target=0.0, min_compliance=80.0%) -> both budgets fail.
        let strict_out = run_kicad_fixture(&SplitWidthRouter, inh, &cfg);
        assert!(
            strict_out.passed(),
            "DRC must be clean (0.4mm >= 0.2mm floor)"
        );
        assert_eq!(strict_out.status(false), FixtureStatus::Fail);
        assert!(
            strict_out
                .budget_violations
                .iter()
                .any(|v| v.contains("under-target wirelength")),
            "expected under-target wirelength violation, got: {:?}",
            strict_out.budget_violations
        );
        assert!(
            strict_out
                .budget_violations
                .iter()
                .any(|v| v.contains("wide-net target compliance")),
            "expected wide-net compliance violation, got: {:?}",
            strict_out.budget_violations
        );

        // Against relaxed overrides (max_under_target=5.0, min_compliance=50.0%) -> passes!
        let relaxed_out = run_kicad_fixture(&SplitWidthRouter, ovr, &cfg);
        assert!(relaxed_out.passed());
        assert!(relaxed_out.budget_violations.is_empty());
        assert_eq!(relaxed_out.status(false), FixtureStatus::Pass);

        // Summary table surfaces width-fidelity metrics.
        let report = FixtureSuiteReport {
            router_name: "split-width".into(),
            outcomes: vec![relaxed_out],
        };
        let table = report.summary_table(false);
        assert!(
            table.contains("under_target=4.00mm (1) wide_ok=66.7%"),
            "unexpected summary table: {table}"
        );

        // When no wide nets exist (wide_net_target_compliance_pct == None), min_wide_net_compliance_pct does not fail.
        let no_wide_out = run_kicad_fixture(&StubRouter, unl, &cfg);
        assert!(no_wide_out.passed());
        assert_eq!(no_wide_out.drc.metrics.wide_net_target_compliance_pct, None);
        assert!(no_wide_out.budget_violations.is_empty());
        assert_eq!(no_wide_out.status(false), FixtureStatus::Pass);
    }

    #[test]
    fn manifest_max_heap_mib_engine_overrides_and_zero_heap_rejection() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let dir = tmp_dir.path();

        let pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "") (net 1 "SIG")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (footprint "R" (at 4 5) (property "Reference" "R1")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG")))
          (footprint "R" (at 16 5) (property "Reference" "R2")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG")))
          (segment (start 4 5) (end 16 5) (width 0.25) (layer "F.Cu") (net 1))
        )"#;
        fs::write(dir.join("heap_board.kicad_pcb"), pcb).unwrap();
        fs::write(
            dir.join("manifest.json"),
            r#"{
              "defaults": { "expect_pass": true, "max_heap_mib": 128 },
              "fixtures": {
                "heap_board": {
                  "expect_pass": true,
                  "max_elapsed_ms": 5000,
                  "max_heap_mib": 256,
                  "engines": {
                    "shape-pathfinder": {
                      "max_heap_mib": 64,
                      "max_wirelength_ratio": 1.5,
                      "max_via_delta": 0,
                      "max_elapsed_ms": 2000
                    },
                    "relaxed-engine": {
                      "expect_pass": false,
                      "max_heap_mib": 512
                    }
                  }
                }
              }
            }"#,
        )
        .unwrap();

        let fixtures = load_kicad_fixtures(dir).unwrap();
        assert_eq!(fixtures.len(), 1);
        let fx = &fixtures[0];
        assert_eq!(fx.expectation.max_heap_mib, Some(256.0));
        assert_eq!(
            fx.expectation.for_engine("shape-pathfinder").max_heap_mib,
            Some(64.0)
        );
        assert_eq!(
            fx.expectation.for_engine("shape-pathfinder").max_elapsed_ms,
            Some(2000.0)
        );
        assert_eq!(
            fx.expectation.for_engine("other-engine").max_heap_mib,
            Some(256.0)
        );
        assert!(!fx.expectation.for_engine("relaxed-engine").expect_pass);

        struct HeapMockRouter {
            name: &'static str,
            heap: Option<u64>,
        }
        impl Router for HeapMockRouter {
            fn name(&self) -> &str {
                self.name
            }
            fn route(&self, board: &Board) -> Result<RouteOutput, pcb_core::RouteError> {
                let net = board.nets[0].id;
                let mut sol = RoutingSolution::new();
                sol.tracks.push(pcb_core::Track {
                    net,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 5.0),
                    end: Point::mm(16.0, 5.0),
                    width: Nm::from_mm(0.25),
                });
                Ok(RouteOutput {
                    solution: sol,
                    stats: RouteStats {
                        elapsed_ms: 1.0,
                        iterations: 1,
                        estimated_heap_bytes: self.heap,
                        notes: Vec::new(),
                        phases: Vec::new(),
                    },
                    debug: Default::default(),
                })
            }
        }

        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: None,
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };

        // 1. Within engine ceiling (32 MiB <= 64 MiB) -> Pass.
        let ok = run_kicad_fixture(
            &HeapMockRouter {
                name: "shape-pathfinder",
                heap: Some(32 * 1024 * 1024),
            },
            fx,
            &cfg,
        );
        assert!(ok.passed());
        assert!(ok.budget_violations.is_empty());
        assert_eq!(ok.status(false), FixtureStatus::Pass);

        // 2. Exceeds engine ceiling (80 MiB > 64 MiB for shape-pathfinder) -> Fail.
        let over = run_kicad_fixture(
            &HeapMockRouter {
                name: "shape-pathfinder",
                heap: Some(80 * 1024 * 1024),
            },
            fx,
            &cfg,
        );
        assert_eq!(over.status(false), FixtureStatus::Fail);
        assert!(
            over.budget_violations
                .iter()
                .any(|v| v.contains("peak heap") && v.contains("64.0 MiB")),
            "expected heap budget violation, got: {:?}",
            over.budget_violations
        );

        // 3. Same 80 MiB passes for another engine using top-level 256 MiB fallback!
        let fallback_ok = run_kicad_fixture(
            &HeapMockRouter {
                name: "other-engine",
                heap: Some(80 * 1024 * 1024),
            },
            fx,
            &cfg,
        );
        assert!(fallback_ok.budget_violations.is_empty());
        assert_eq!(fallback_ok.status(false), FixtureStatus::Pass);

        // 4. Hard failure when estimated_heap_bytes == Some(0) with max_heap_mib configured.
        let zero_heap = run_kicad_fixture(
            &HeapMockRouter {
                name: "shape-pathfinder",
                heap: Some(0),
            },
            fx,
            &cfg,
        );
        assert_eq!(zero_heap.status(false), FixtureStatus::Fail);
        assert!(
            zero_heap
                .budget_violations
                .iter()
                .any(|v| v.contains("unreported or 0 B")),
            "expected zero-heap violation, got: {:?}",
            zero_heap.budget_violations
        );

        // 5. Hard failure when estimated_heap_bytes == None with max_heap_mib configured.
        let none_heap = run_kicad_fixture(
            &HeapMockRouter {
                name: "shape-pathfinder",
                heap: None,
            },
            fx,
            &cfg,
        );
        assert_eq!(none_heap.status(false), FixtureStatus::Fail);
        assert!(
            none_heap
                .budget_violations
                .iter()
                .any(|v| v.contains("unreported or 0 B")),
            "expected unreported-heap violation, got: {:?}",
            none_heap.budget_violations
        );

        // 6. Per-engine expect_pass: false override classifies failure as ExpectedFail.
        let relaxed = run_kicad_fixture(
            &HeapMockRouter {
                name: "relaxed-engine",
                heap: Some(0),
            },
            fx,
            &cfg,
        );
        assert!(!relaxed.expect_pass);
        assert_eq!(relaxed.status(false), FixtureStatus::ExpectedFail);
    }

    #[test]
    fn with_thread_pool_and_map_suite_lpt_respect_serial_and_canonical_order() {
        let caller = std::thread::current().id();

        // 1. Some(1) runs strictly on the caller thread without entering a Rayon pool.
        let (tid_1, in_pool_1) = with_thread_pool(NonZeroUsize::new(1), || {
            (
                std::thread::current().id(),
                rayon::current_thread_index().is_some(),
            )
        });
        assert_eq!(tid_1, caller);
        assert!(!in_pool_1);

        // 2. Some(4) runs inside a scoped 4-thread Rayon pool.
        let (in_pool_4, threads_4) = with_thread_pool(NonZeroUsize::new(4), || {
            (
                rayon::current_thread_index().is_some(),
                rayon::current_num_threads(),
            )
        });
        assert!(in_pool_4);
        assert_eq!(threads_4, 4);

        // 3. map_suite_lpt with Some(1) runs sequentially on caller thread in canonical order.
        let items: Vec<usize> = (0..12).collect();
        let serial_out = map_suite_lpt(
            &items,
            NonZeroUsize::new(1),
            |&x| x * 10,
            |&x| {
                assert_eq!(std::thread::current().id(), caller);
                assert!(rayon::current_thread_index().is_none());
                x * 2 + 1
            },
        );
        let expected: Vec<usize> = items.iter().map(|&x| x * 2 + 1).collect();
        assert_eq!(serial_out, expected);

        // 4. map_suite_lpt with Some(4) preserves canonical output order despite reversed weights.
        let parallel_out = map_suite_lpt(
            &items,
            NonZeroUsize::new(4),
            |&x| x * 100, // reversed relative to index order -> heaviest items dispatched first
            |&x| {
                assert!(rayon::current_thread_index().is_some());
                x * 2 + 1
            },
        );
        assert_eq!(parallel_out, expected);

        // 5. Single-item and empty slices stay on caller thread even when jobs == Some(4).
        let empty: Vec<usize> = map_suite_lpt(&[], NonZeroUsize::new(4), |&x: &usize| x, |&x| x);
        assert!(empty.is_empty());
        let single = map_suite_lpt(
            &[42usize],
            NonZeroUsize::new(4),
            |&x| x,
            |&x| {
                assert_eq!(std::thread::current().id(), caller);
                x + 1
            },
        );
        assert_eq!(single, vec![43]);
    }

    #[test]
    fn env_path_helpers_ignore_empty_and_whitespace_values() {
        assert_eq!(non_empty_env_path(None), None);
        assert_eq!(non_empty_env_path(Some(OsStr::new(""))), None);
        assert_eq!(non_empty_env_path(Some(OsStr::new("   "))), None);
        assert_eq!(
            non_empty_env_path(Some(OsStr::new("/tmp/custom-svg"))),
            Some(PathBuf::from("/tmp/custom-svg"))
        );

        assert_eq!(resolve_svg_output_dir(None), default_svg_output_dir());
        assert_eq!(
            resolve_svg_output_dir(Some(OsStr::new(""))),
            default_svg_output_dir()
        );
        assert_eq!(
            resolve_svg_output_dir(Some(OsStr::new(" \t "))),
            default_svg_output_dir()
        );
        assert_eq!(
            resolve_svg_output_dir(Some(OsStr::new("/tmp/pcb-svg-override"))),
            PathBuf::from("/tmp/pcb-svg-override")
        );
    }

    #[test]
    fn suite_subdir_isolates_scenarios_pour_and_kicad_galleries_and_atomic_ref_writes() {
        let tmp_dir = tempfile::TempDir::new().unwrap();
        let base_cfg = HarnessConfig {
            output_dir: Some(tmp_dir.path().to_path_buf()),
            svg_options: SvgOptions::default(),
            write_reference_svgs: true,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: KicadExportOptions::default(),
        };

        let sc = vec![scenarios::direct_two_pad()];
        let pour_sc = vec![scenarios::single_layer_pour_thermals()];
        let fx = minimal_test_fixture("mini_board");

        let sc_report = run_suite(&StubRouter, &sc, &base_cfg.with_suite_subdir("scenarios"));
        let pour_report = run_suite(&StubRouter, &pour_sc, &base_cfg.with_suite_subdir("pour"));
        let kicad_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fx), &base_cfg);

        assert_eq!(
            sc_report.gallery_path.as_ref().unwrap(),
            &tmp_dir
                .path()
                .join("scenarios")
                .join("stub-router")
                .join("index.html")
        );
        assert_eq!(
            pour_report.gallery_path.as_ref().unwrap(),
            &tmp_dir
                .path()
                .join("pour")
                .join("stub-router")
                .join("index.html")
        );
        assert_eq!(
            kicad_report.outcomes[0].svg_path.as_ref().unwrap(),
            &tmp_dir
                .path()
                .join("kicad")
                .join("stub-router")
                .join("mini_board.svg")
        );
        let ref_svg = tmp_dir
            .path()
            .join("kicad-reference")
            .join("mini_board.svg");
        assert_eq!(
            kicad_report.outcomes[0].reference_svg_path.as_ref(),
            Some(&ref_svg)
        );
        assert!(ref_svg.exists());

        // Atomic writes leave no leftover .tmp files in kicad-reference/.
        let ref_entries: Vec<_> = fs::read_dir(ref_svg.parent().unwrap())
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(ref_entries, vec!["mini_board.svg"]);

        // with_suite_subdir preserves output_dir = None.
        let none_cfg = HarnessConfig {
            output_dir: None,
            ..base_cfg.clone()
        };
        assert!(none_cfg.with_suite_subdir("scenarios").output_dir.is_none());

        // Concurrent atomic reference SVG writes succeed cleanly without corruption or temp leftovers.
        std::thread::scope(|scope| {
            for _ in 0..4 {
                scope.spawn(|| {
                    for _ in 0..5 {
                        let written = try_write_reference_svg(&fx, &base_cfg)
                            .expect("atomic reference SVG write should succeed")
                            .expect("output_dir is Some");
                        let text = fs::read_to_string(&written).unwrap();
                        assert!(text.starts_with("<svg "));
                        assert!(text.ends_with("</svg>\n"));
                    }
                });
            }
        });
        let post_entries: Vec<_> = fs::read_dir(ref_svg.parent().unwrap())
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(post_entries, vec!["mini_board.svg"]);

        // try_write_reference_svg propagates I/O errors when the target parent is a regular file.
        let blocker_file = tmp_dir.path().join("not_a_dir");
        fs::write(&blocker_file, "blocker").unwrap();
        let bad_cfg = HarnessConfig {
            output_dir: Some(blocker_file),
            ..base_cfg
        };
        assert!(try_write_reference_svg(&fx, &bad_cfg).is_err());
    }

    #[test]
    fn run_kicad_fixture_exports_pcb_and_sibling_pro() {
        let fixture_dir = tempfile::tempdir().unwrap();
        let src_pcb = default_fixtures_dir().join("sample_breakout.kicad_pcb");
        let dst_pcb = fixture_dir.path().join("sample_breakout.kicad_pcb");
        fs::copy(&src_pcb, &dst_pcb).unwrap();
        let dst_pro = fixture_dir.path().join("sample_breakout.kicad_pro");
        fs::write(&dst_pro, r#"{"board": {"design_settings": {}}}"#).unwrap();

        let fixtures = load_kicad_fixtures(fixture_dir.path()).unwrap();
        assert_eq!(fixtures.len(), 1);
        let export_dir = tempfile::tempdir().unwrap();

        let cfg = HarnessConfig {
            output_dir: None,
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: Some(export_dir.path().to_path_buf()),
            ..HarnessConfig::default()
        };

        let outcome = run_kicad_fixture(&StubRouter, &fixtures[0], &cfg);
        let exported_pcb = outcome
            .kicad_export_path
            .expect("kicad_export_path should be populated");
        assert_eq!(
            exported_pcb,
            export_dir
                .path()
                .join("stub-router")
                .join("sample_breakout.kicad_pcb")
        );
        assert!(exported_pcb.is_file());
        let exported_pro = exported_pcb.with_extension("kicad_pro");
        assert!(exported_pro.is_file());
        assert_eq!(
            fs::read_to_string(&exported_pro).unwrap(),
            r#"{"board": {"design_settings": {}}}"#
        );

        let reloaded =
            pcb_io::load_kicad_pcb_file(&exported_pcb, &pcb_io::KicadLoadOptions::default())
                .expect("exported .kicad_pcb should reload cleanly");
        assert_eq!(reloaded.board.nets.len(), fixtures[0].board.nets.len());
    }
}
