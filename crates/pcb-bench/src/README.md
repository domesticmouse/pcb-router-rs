# pcb-bench/src

## Overview
Binary source for `pcb-bench`, which runs registered routing engines against synthetic scenarios and KiCad PCB fixtures, serializes `metrics.json`, renders the static Askama HTML dashboard (`index.html`), and emits SVG evidence artifacts for GitHub Pages.

## Interface
- `[main.rs:main]` — Binary entry point `fn main() -> Result<()>`.
- `[main.rs:CliArgs]` — `pub(crate) struct CliArgs` (Clap `Parser`, command `pcb-bench`) supporting flags `[main.rs:--out]` (default `target/pcb-pages`), `[main.rs:--fixtures]`, `[main.rs:--no-fixtures]`, `[main.rs:--fixture]` (repeatable), `[main.rs:--engine]` (repeatable), `[main.rs:--no-scenarios]`, `[main.rs:--no-svg]`, `[main.rs:--no-pour]`, `[main.rs:--emi-stitch]`, `[main.rs:--pour-config]`, `[main.rs:--commit]` (env `GITHUB_SHA`), `[main.rs:--ref]` (env `GITHUB_REF_NAME`), `[main.rs:--repo]` (env `GITHUB_REPOSITORY`), `[main.rs:--strict]`, `[main.rs:--jobs]` / `[main.rs:-j]` (default `1`), and `[main.rs:--serial]`.
- `[main.rs:EngineRun]` — `pub(crate) struct EngineRun` (`slug`, `tagline`, `is_baseline`, `report`, `fixture_report`) with `[main.rs:EngineRun::totals]` and `[main.rs:EngineRun::peak_heap_bytes]`.
- `[main.rs:EngineTotals]` — `pub(crate) struct EngineTotals` aggregating `passed`, `total`, `total_wirelength_mm`, `total_vias`, `total_drc_violations`, `total_elapsed_ms`, and `total_drc_elapsed_ms`.
- `[main.rs:render_metrics_json]` — Serializes `metrics.json` from `[main.rs:MetricsReport]`, `[main.rs:MetricsScenario]`, `[main.rs:MetricsEngine]`, `[main.rs:MetricsWidthFidelity]`, `[main.rs:MetricsPhaseTiming]`, `[main.rs:MetricsScenarioOutcome]` (including `phases`), `[main.rs:MetricsKicadFixture]`, `[main.rs:MetricsKicadReference]`, and `[main.rs:MetricsKicadResult]` (including `phases`).
- `scripts/compare_bench_baseline.py` — Standalone Python 3 stdlib CLI comparing candidate vs. locked baseline `metrics.json` per `(fixture_id, engine)` pair, printing total and `pcb-pour` stage speedups plus per-phase `elapsed_ms` deltas, and gating on DRC cleanliness (`expect_pass == true`), errors, `routed_nets`, `budget_violations`, vias, and wirelength (`+0.001 mm` tolerance, or `abs(diff) <= 1e-6` under `--exact`).
- `[dashboard.rs:render_dashboard_html]` — `pub(crate) fn render_dashboard_html(args: &CliArgs, generated_at: &str, scenarios_list: &[Scenario], kicad_fixtures: &[KicadFixture], runs: &[EngineRun]) -> String` rendering the static HTML dashboard via Askama template `dashboard.html`.

## Invariants
- `[main.rs:parse_non_empty_string]` — Rejects empty string values for `[main.rs:--fixture]` and `[main.rs:--engine]`.
- `[main.rs:parse_non_empty_path]` — Rejects empty path values for `[main.rs:--pour-config]`.
- `[main.rs:CliArgs]` — Clap conflict constraints: `[main.rs:--no-fixtures]` conflicts with `[main.rs:--fixtures]` and `[main.rs:--fixture]`; `[main.rs:--no-pour]` conflicts with `[main.rs:--emi-stitch]` and `[main.rs:--pour-config]`; `[main.rs:--jobs]` conflicts with `[main.rs:--serial]`.
- `[main.rs:CliArgs::resolve_git_metadata_with]` — Missing or empty `commit`, `git_ref`, and `repo` fall back to `[main.rs:detect_git_sha]`, `[main.rs:detect_git_branch]`, and `[main.rs:DEFAULT_REPO]` (`domesticmouse/pcb-router-rs`); `[main.rs:detect_git_sha]` and `[main.rs:detect_git_branch]` fall back to `"local"` on git failure or empty output.
- `[main.rs:CliArgs::effective_jobs]` — `--serial` yields `Some(1)`; `--jobs 0` yields `None` (auto); `--jobs N` (`N >= 1`) yields `Some(N)`.
- `[main.rs:load_pour_config]` — Returns `Ok(None)` when `[main.rs:--no-pour]` is set; otherwise loads JSON from `[main.rs:--pour-config]` or default config and applies `EmiStitchingConfig::recommended()` when `[main.rs:--emi-stitch]` is set.
- `[main.rs:select_engines]` — Returns all registered engines when `filters` is empty; errors via `bail!` listing deduplicated unknown names and available engine names if any `[main.rs:--engine]` value is unregistered.
- `[main.rs:render_metrics_json]` — Indexes `run.fixture_report.outcomes[fi]` assuming 1:1 positional alignment with `kicad_fixtures`, panics if JSON serialization fails, and appends a trailing newline.
- `[main.rs:main]` — Under `[main.rs:--strict]`, returns an error (`bail!`) after writing output files if any engine with `!is_baseline` fails synthetic scenarios or KiCad fixture expectations.
- `[dashboard.rs:render_dashboard_html]` — Indexes `run.report.outcomes[si]` and `run.fixture_report.outcomes[fi]` directly by `scenarios_list` and `kicad_fixtures` indices; panics via `.expect("dashboard template rendering")` if Askama rendering fails; indexes `LAYER_COLOR_INNER[0]` and `LAYER_COLOR_INNER[1]` for inner layer colors.
- `[dashboard.rs:DashboardTemplate]` — Compile-time bound to Askama template `#[template(path = "dashboard.html")]`.
- `[dashboard.rs:MAX_DISPLAYED_DRC_VIOLATIONS]` — Caps displayed DRC violation entries to 12 in `[dashboard.rs:DrcDetailsView::from_messages]`, tracking overflow via `remaining = total_count.saturating_sub(12)` and returning `None` when `total_count == 0`.
- `[dashboard.rs:DrcDetailsView::from_router_error]` — Router errors take precedence over DRC violations in KiCad outcomes in `[dashboard.rs:render_dashboard_html]` and render with `open: true`.
- `[dashboard.rs:format_kicad_heap]` — Classifies budgeted heap usage as `"delta-good"` only when `bytes > 0` and `bytes / (1024.0 * 1024.0) <= max_heap_mib`; zero, over-budget, or unreported (`None`) heap with a configured budget is classified as `"delta-bad"`.
- `[dashboard.rs:render_dashboard_html]` — Classifies KiCad `wirelength_ratio` (`pct_class`) as `"delta-good"` (`<= 1.05`), `"delta-warn"` (`<= 1.25`), `"delta-bad"` (`> 1.25`), or `""` (`None`); truncates `short_sha` to the first 7 chars of `args.commit()`; flags `is_local_commit` when `args.commit() == "local"`; emits relative SVG links only when `args.write_svgs()` is `true`.
- `[dashboard.rs:PourBreakdown::format_optional_note]` — Emits a pour summary note only when `zone_count > 0 || stitching_via_count > 0 || dead_copper_islands > 0 || drc_warnings > 0`.
- `[dashboard.rs:WidthFidelitySummary::format_optional_note]` — Returns `None` when `under_target_track_count == 0 && wide_net_target_compliance_pct.is_none()`.
- `[dashboard.rs:collect_notes]` — Filters out empty or whitespace-only telemetry note strings.

## Side Effects
- `[main.rs:main]` — Parses process CLI arguments and reads environment variables `GITHUB_SHA`, `GITHUB_REF_NAME`, and `GITHUB_REPOSITORY` via `[main.rs:CliArgs]`.
- `[main.rs:detect_git_sha]` — Spawns `git rev-parse HEAD` subprocess.
- `[main.rs:detect_git_branch]` — Spawns `git rev-parse --abbrev-ref HEAD` subprocess.
- `[main.rs:load_pour_config]` — Reads JSON config file from disk when `[main.rs:--pour-config]` is supplied.
- `[main.rs:format_utc_timestamp]` — Reads system wall-clock time via `SystemTime::now()`.
- `[main.rs:main]` — Creates `[main.rs:--out]` directory tree on disk via `fs::create_dir_all`, reads KiCad `.kicad_pcb` fixtures from disk unless `[main.rs:--no-fixtures]` is set, writes KiCad reference SVGs (ignoring errors) and passes `output_dir` to suite runners when `[main.rs:--no-svg]` is not set, and prints scenario/fixture summary tables and final output path to stdout.
- `[main.rs:write_file]` — Writes `metrics.json`, `index.html`, and empty `.nojekyll` into `[main.rs:--out]`.

## Verification
- Run: `cargo test -p pcb-bench` (and `cargo test -p pcb-bench --release --test determinism -- --ignored` for full KiCad `1T == 4T` determinism checks; `python3 scripts/compare_bench_baseline.py <baseline/metrics.json> <candidate/metrics.json> [--exact]` for regression gating).
