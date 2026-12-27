# pcb-harness/src

## Overview
Core implementation of the `pcb-harness` crate providing synthetic PCB routing and copper-pour test scenarios, KiCad fixture loading and reference comparison, DRC assertion helpers, and SVG/HTML gallery generation for router evaluation.

## Interface
- `[lib.rs:fixtures]` — `pub mod fixtures` (KiCad fixture loading, manifest expectations, comparison metrics, and suite runners).
- `[lib.rs:scenarios]` — `pub mod scenarios` (synthetic un-poured and copper-pour routing scenario constructors).
- `[lib.rs:HarnessConfig]` — `pub struct HarnessConfig` (`output_dir`, `svg_options`, `write_reference_svgs`, `jobs`) with `impl Default`.
- `[lib.rs:parse_jobs_env]` — `pub fn parse_jobs_env(raw: Option<&str>) -> Option<NonZeroUsize>` parses parallelism settings.
- `[lib.rs:with_thread_pool]` — `pub fn with_thread_pool<R: Send>(jobs: Option<NonZeroUsize>, f: impl FnOnce() -> R + Send) -> R` executes `f` on the caller thread for `Some(1)` (never touching Rayon's global pool) or inside a scoped `rayon::ThreadPool` otherwise.
- `[lib.rs:sanitize_path_segment]` — `pub fn sanitize_path_segment(name: &str) -> String` sanitizes router and fixture names for filesystem paths.
- `[lib.rs:format_heap_bytes]` — `pub fn format_heap_bytes(bytes: u64) -> String` formats heap byte counts for reporting.
- `[lib.rs:ScenarioOutcome]` — `pub struct ScenarioOutcome` (`scenario_id`, `description`, `router_name`, `drc`, `drc_elapsed_ms`, `stats`, `svg_path`, `error`) with `passed(&self) -> bool`.
- `[lib.rs:SuiteReport]` — `pub struct SuiteReport` (`router_name`, `outcomes`, `gallery_path`) with `all_passed(&self) -> bool` and `summary_table(&self) -> String`.
- `[lib.rs:run_scenario]` — `pub fn run_scenario<R: Router + ?Sized>(router: &R, scenario: &Scenario, cfg: &HarnessConfig) -> ScenarioOutcome`.
- `[lib.rs:run_suite]` — `pub fn run_suite<R: Router + ?Sized>(router: &R, scenarios: &[Scenario], cfg: &HarnessConfig) -> SuiteReport`.
- `[lib.rs:assert_suite_clean]` — `pub fn assert_suite_clean<R: Router + ?Sized>(router: &R) -> SuiteReport`.
- `[lib.rs:assert_pour_suite_clean]` — `pub fn assert_pour_suite_clean<R: Router + ?Sized>(router: &R) -> SuiteReport`.
- `[lib.rs:escape_html]` — `pub fn escape_html(s: &str) -> String` escapes HTML entities for gallery generation.
- `[scenarios.rs:Scenario]` — `pub struct Scenario` (`id`, `description`, `board`), re-exported at `[lib.rs:Scenario]`.
- `[scenarios.rs:all_scenarios]` — `pub fn all_scenarios() -> Vec<Scenario>` returning the 9 core un-poured scenarios: `[scenarios.rs:direct_two_pad]`, `[scenarios.rs:obstacle_detour]`, `[scenarios.rs:crossing_pair]`, `[scenarios.rs:multi_pin_net]`, `[scenarios.rs:parallel_bus]`, `[scenarios.rs:tight_channel]`, `[scenarios.rs:offgrid_smd_header]`, `[scenarios.rs:bga_escape_3x3]`, and `[scenarios.rs:four_layer_crossbar]`.
- `[scenarios.rs:pour_scenarios]` — `pub fn pour_scenarios() -> Vec<Scenario>` returning the 6 copper-pour scenarios: `[scenarios.rs:single_layer_pour_thermals]`, `[scenarios.rs:two_layer_gnd_stitching]`, `[scenarios.rs:two_layer_stranded_pad_recovery]`, `[scenarios.rs:four_layer_inner_gnd_plane]`, `[scenarios.rs:four_layer_split_power_plane]`, and `[scenarios.rs:four_layer_antipad_web_stress]`.
- `[fixtures.rs:EngineFixtureOverride]` — `pub struct EngineFixtureOverride` (`expect_pass`, `max_wirelength_ratio`, `max_via_delta`, `max_elapsed_ms`, `max_heap_mib`), re-exported in `lib.rs`.
- `[fixtures.rs:FixtureExpectation]` — `pub struct FixtureExpectation` with `for_engine(&self, router_name: &str) -> Self`, re-exported in `lib.rs`.
- `[fixtures.rs:KicadFixture]` — `pub struct KicadFixture` (`id`, `path`, `description`, `board`, `reference`, `reference_drc`, `reference_drc_elapsed_ms`, `metadata`, `expectation`, `warnings`), re-exported in `lib.rs`.
- `[fixtures.rs:ReferenceComparison]` — `pub struct ReferenceComparison` with `compute(...)`, `format_wirelength_pct(&self)`, and `format_via_delta(&self)`, re-exported in `lib.rs`.
- `[fixtures.rs:FixtureStatus]` — `pub enum FixtureStatus` (`Pass`, `UnexpectedPass`, `ExpectedFail`, `Fail`) with `label(self) -> &'static str`, re-exported in `lib.rs`.
- `[fixtures.rs:FixtureOutcome]` — `pub struct FixtureOutcome` with `passed(&self) -> bool` and `status(&self, strict: bool) -> FixtureStatus`, re-exported in `lib.rs`.
- `[fixtures.rs:FixtureSuiteReport]` — `pub struct FixtureSuiteReport` with `passed_count(&self)`, `meets_expectations(&self, strict: bool)`, `avg_wirelength_ratio(&self)`, and `summary_table(&self, strict: bool)`, re-exported in `lib.rs`.
- `[fixtures.rs:default_fixtures_dir]`, `[fixtures.rs:load_kicad_fixtures]`, `[fixtures.rs:load_kicad_fixtures_filtered]`, `[fixtures.rs:write_reference_svg]`, `[fixtures.rs:run_kicad_fixture]`, `[fixtures.rs:run_kicad_suite]`, `[fixtures.rs:assert_kicad_fixtures]` — KiCad fixture discovery, SVG rendering, execution, and assertion functions, re-exported in `lib.rs`.

## Invariants
- `[lib.rs:parse_jobs_env]` — `None`, empty/whitespace, `"0"`, or non-`usize` strings return `None` (auto parallelism); `"1"` returns `Some(1)` (strictly serial in `[lib.rs:with_thread_pool]`, `[lib.rs:map_suite]`, and `[lib.rs:map_suite_lpt]`); `N > 1` builds a scoped `N`-thread rayon pool (falling back to serial if pool creation fails).
- `[lib.rs:map_suite_lpt]` — Dispatches items in descending weight order (tie-broken by original index) across `min(num_threads, items.len())` pull-based `AtomicUsize` workers in `rayon::scope`, returning outputs in canonical input index order without ever spawning outer tasks onto inner join stacks or initializing Rayon's global pool on `Some(1)`.
- `[lib.rs:sanitize_path_segment]` — Preserves only ASCII alphanumeric characters, `'-'`, and `'_'`; all other characters are replaced with `'_'`.
- `[lib.rs:ScenarioOutcome::passed]` — Returns `true` iff `error.is_none() && drc.is_clean()`.
- `[lib.rs:assert_suite_clean]` — Requires all scenarios in `[scenarios.rs:all_scenarios]` to pass (`error.is_none() && drc.is_clean()`), otherwise panics.
- `[lib.rs:assert_pour_suite_clean]` — Requires all scenarios in `[scenarios.rs:pour_scenarios]` to pass with zero DRC errors and zero DRC warnings (`o.passed() && o.drc.warning_count() == 0`), otherwise panics.
- `[lib.rs:escape_html]` — Escapes `&`, `<`, `>`, `"`, and `'` before embedding strings in `[lib.rs:build_gallery_html]`.
- `[scenarios.rs:all_scenarios]` — Returns only the 9 un-poured core routing scenarios; the 6 copper-pour scenarios are kept separate in `[scenarios.rs:pour_scenarios]`.
- `[scenarios.rs:Scenario]` — Every scenario constructor sets `Scenario.id` equal to the board name passed to `Board::builder`.
- `[scenarios.rs:single_layer_pour_thermals]` — Sets `zone.pad_connection = PadConnection::Thermal` on the `B.Cu` `GND` zone and overrides pad `G3` to `zone_connect = Some(PadConnection::Solid)` after `b.build()`.
- `[scenarios.rs:four_layer_split_power_plane]` — Assigns `priority = 0` to the `In2.Cu` `+3V3` zone and `priority = 1` to the overlapping `In2.Cu` `+5V` zone.
- `[fixtures.rs:FixtureExpectation::for_engine]` — Per-engine overrides in `engines.<router_name>` override `expect_pass`, `max_wirelength_ratio`, `max_via_delta`, `max_elapsed_ms`, and `max_heap_mib` only when `Some`.
- `[fixtures.rs:ReferenceComparison::compute]` — `wirelength_ratio` is `Some(cur_len / ref_len)` iff `ref_len > 1e-6`, otherwise `None`.
- `[fixtures.rs:FixtureOutcome::passed]` — Returns `true` iff `error.is_none() && drc.is_clean()`.
- `[fixtures.rs:FixtureOutcome::status]` — Requires `self.passed() && self.budget_violations.is_empty()` for `Pass`/`UnexpectedPass`; returns `Fail` when not ok and `(expect_pass || strict)`.
- `[fixtures.rs:load_kicad_fixtures_filtered]` — Discovers files with ASCII case-insensitive `.kicad_pcb` extension sorted by path; when `filter_ids` is non-empty, returns `Err` if `dir` does not exist or any requested ID matches neither sanitized `id` nor filename stem.
- `[fixtures.rs:load_manifest]` — Fixture entries inherit `defaults.*` (`expect_pass`, `max_heap_mib`, `max_drc_warnings`, `max_under_target_wirelength_mm`, `min_wide_net_compliance_pct`) when omitted; `max_via_delta` (`f64`) is rounded to `isize`; entries are looked up by stem, then `file_name`, then sanitized `id` in `[fixtures.rs:load_kicad_fixtures_filtered]`.
- `[fixtures.rs:run_kicad_fixture]` — Replaces non-positive `output.stats.elapsed_ms` (`<= 0.0`) with measured wall-clock ms; enforces `max_wirelength_ratio`, `max_via_delta`, `max_elapsed_ms`, `max_heap_mib` (requires `estimated_heap_bytes` to be `Some(> 0)`), `max_drc_warnings`, `max_under_target_wirelength_mm`, and `min_wide_net_compliance_pct`.
- `[fixtures.rs:assert_kicad_fixtures]` — Strict mode is enabled when `PCB_FIXTURE_STRICT` is `"1"` or case-insensitive `"true"`; panics on fixture load error or if `!report.meets_expectations(strict)`.

## Side Effects
- `[lib.rs:HarnessConfig::default]` — Reads environment variables `PCB_SVG_DIR` and `PCB_HARNESS_JOBS`.
- `[lib.rs:with_thread_pool]`, `[lib.rs:map_suite]`, `[lib.rs:map_suite_lpt]` — Construct a scoped `rayon::ThreadPool` when `jobs != Some(1)`.
- `[lib.rs:run_scenario]` — Creates `<output_dir>/<sanitized_router_name>` and writes `<scenario_id>.svg` to disk when `cfg.output_dir` is `Some`.
- `[lib.rs:run_suite]` — Creates `<output_dir>/<sanitized_router_name>`, writes scenario SVGs via `[lib.rs:run_scenario]`, and writes `<output_dir>/<sanitized_router_name>/index.html` when `cfg.output_dir` is `Some`.
- `[lib.rs:assert_suite_clean]` and `[lib.rs:assert_pour_suite_clean]` — Write SVGs and `index.html` via `[lib.rs:run_suite]` with `HarnessConfig::default()` and panic on failure.
- `[fixtures.rs:default_fixtures_dir]` — Reads environment variable `PCB_FIXTURES_DIR`.
- `[fixtures.rs:load_kicad_fixtures_filtered]` — Reads directory entries in `dir`, reads optional `<dir>/manifest.json` via `[fixtures.rs:load_manifest]`, and reads/parses `.kicad_pcb` files via `pcb_io::load_kicad_pcb_file`.
- `[fixtures.rs:write_reference_svg]` — Creates `<output_dir>/kicad-reference` and writes `<fixture.id>.svg` to disk when `cfg.output_dir` is `Some`.
- `[fixtures.rs:run_kicad_fixture]` — Creates `<output_dir>/kicad/<sanitized_router_name>` and writes `<fixture.id>.svg` when `cfg.output_dir` is `Some`; writes reference SVG via `[fixtures.rs:write_reference_svg]` when `cfg.write_reference_svgs` is `true`.
- `[fixtures.rs:run_kicad_suite]` — Creates `<output_dir>/kicad/<sanitized_router_name>` (and `<output_dir>/kicad-reference` when `cfg.write_reference_svgs` is `true`) and executes fixtures in pull-based LPT order (weighted by `pads * layers * (1 + zones)`) across `[lib.rs:map_suite_lpt]`.
- `[fixtures.rs:assert_kicad_fixtures]` — Reads `PCB_FIXTURE_STRICT` (plus `PCB_FIXTURES_DIR`, `PCB_SVG_DIR`, `PCB_HARNESS_JOBS` via defaults), loads fixtures from disk, writes SVGs, prints the comparison summary table to stdout via `println!`, and panics on load or expectation failure.

## Verification
- Run: `cargo test -p pcb-harness`
