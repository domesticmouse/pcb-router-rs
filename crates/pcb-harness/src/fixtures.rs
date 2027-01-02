use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use pcb_core::{Board, Nm, RouteOutput, RouteStats, Router, RoutingSolution};
use pcb_drc::{DrcReport, RouteMetrics, check_drc};
use pcb_io::{
    DesignRulesOverride, DiffPairOverride, KicadExportOptions, KicadLoadOptions, KicadMetadata,
    LengthRuleOverride, NetRuleOverride, SkewRuleOverride, export_kicad_pcb_str,
    load_kicad_pcb_file,
};
use pcb_svg::render_svg;
use serde::Deserialize;

use crate::{HarnessConfig, sanitize_path_segment};

/// Per-engine budget overrides inside a `manifest.json` fixture entry (`engines.<router-name>`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EngineFixtureOverride {
    /// Optional per-engine override of `expect_pass`.
    pub expect_pass: Option<bool>,
    /// Optional per-engine upper bound on `router_wirelength_mm / ref_wirelength_mm`.
    pub max_wirelength_ratio: Option<f64>,
    /// Optional per-engine upper bound on `router_vias - ref_vias`.
    pub max_via_delta: Option<isize>,
    /// Optional per-engine upper bound on solve time in milliseconds.
    pub max_elapsed_ms: Option<f64>,
    /// Optional per-engine upper bound on peak estimated heap memory in MiB.
    pub max_heap_mib: Option<f64>,
    /// Optional per-engine upper bound on `metrics.reference_plane_voids`.
    pub max_reference_plane_voids: Option<usize>,
    /// Optional per-engine lower bound on `metrics.min_zone_fill_ratio`.
    pub min_zone_fill_ratio: Option<f64>,
    /// Optional per-engine upper bound on `metrics.close_parallel_run_mm`.
    pub max_close_parallel_run_mm: Option<f64>,
    /// Optional per-engine upper bound on `comparison.signal_via_delta`.
    pub max_signal_via_delta: Option<isize>,
    /// Optional per-engine lower bound on `metrics.return_path_coverage_pct`.
    pub min_return_path_coverage_pct: Option<f64>,
    /// Optional per-engine lower bound on `metrics.min_poured_net_stitching_vias`.
    pub min_poured_net_stitching_vias: Option<usize>,
    /// Optional per-engine upper bound on `metrics.max_intra_pair_skew_mm`.
    pub max_intra_pair_skew_mm: Option<f64>,
    /// Optional per-engine lower bound on `metrics.min_diff_pair_coupling_pct`.
    pub min_diff_pair_coupling_pct: Option<f64>,
    /// Optional per-engine upper bound on `metrics.max_group_skew_mm`.
    pub max_group_skew_mm: Option<f64>,
}

/// Per-fixture expectations and load configuration (optionally read from `manifest.json`).
#[derive(Clone, Debug, Default)]
pub struct FixtureExpectation {
    /// Optional human-readable description from `manifest.json`.
    pub description: Option<String>,
    /// When `true`, `assert_kicad_fixtures` fails `cargo test` if this fixture does not pass DRC.
    /// Defaults to `false` so real-world boards can be added and tracked without breaking CI.
    pub expect_pass: bool,
    /// Optional upper bound on `router_wirelength_mm / ref_wirelength_mm`.
    pub max_wirelength_ratio: Option<f64>,
    /// Optional upper bound on `router_vias - ref_vias`.
    pub max_via_delta: Option<isize>,
    /// Optional upper bound on solve time in milliseconds.
    pub max_elapsed_ms: Option<f64>,
    /// Optional upper bound on peak estimated heap memory in MiB.
    pub max_heap_mib: Option<f64>,
    /// Optional upper bound on advisory `Severity::Warning` count in `DrcReport`.
    pub max_drc_warnings: Option<usize>,
    /// Optional upper bound on total centerline length (in mm) of emitted tracks narrower
    /// than their net's **Routing Target** (`metrics.under_target_wirelength_mm <= max`).
    pub max_under_target_wirelength_mm: Option<f64>,
    /// Optional lower bound on length-weighted percentage (`0.0..=100.0`) of wide-net track
    /// length routed at or above its **Routing Target** (evaluated when
    /// `metrics.wide_net_target_compliance_pct` is `Some(pct)`).
    pub min_wide_net_compliance_pct: Option<f64>,
    /// Optional upper bound on `metrics.reference_plane_voids`.
    pub max_reference_plane_voids: Option<usize>,
    /// Optional lower bound on `metrics.min_zone_fill_ratio` (evaluated when `Some(ratio)`).
    pub min_zone_fill_ratio: Option<f64>,
    /// Optional upper bound on `metrics.close_parallel_run_mm`.
    pub max_close_parallel_run_mm: Option<f64>,
    /// Optional upper bound on `router_signal_vias - ref_signal_vias`.
    pub max_signal_via_delta: Option<isize>,
    /// Optional lower bound on `metrics.return_path_coverage_pct` (evaluated when `Some(pct)`).
    pub min_return_path_coverage_pct: Option<f64>,
    /// Optional lower bound on `metrics.min_poured_net_stitching_vias` (evaluated when `Some(n)`).
    pub min_poured_net_stitching_vias: Option<usize>,
    /// Optional upper bound on `metrics.max_intra_pair_skew_mm` (evaluated when `Some(mm)`).
    pub max_intra_pair_skew_mm: Option<f64>,
    /// Optional lower bound on `metrics.min_diff_pair_coupling_pct` (evaluated when `Some(pct)`).
    pub min_diff_pair_coupling_pct: Option<f64>,
    /// Optional upper bound on `metrics.max_group_skew_mm` (evaluated when `Some(mm)`).
    pub max_group_skew_mm: Option<f64>,
    /// Optional per-engine budget overrides keyed by `Router::name()`.
    pub engines: BTreeMap<String, EngineFixtureOverride>,
    /// Options passed to `pcb_io::load_kicad_pcb_file`.
    pub load_options: KicadLoadOptions,
}

impl FixtureExpectation {
    /// Resolve effective budgets for `router_name`, overlaying `engines.<router_name>` on top of
    /// the fixture's top-level defaults.
    pub fn for_engine(&self, router_name: &str) -> Self {
        let mut resolved = self.clone();
        if let Some(ov) = self.engines.get(router_name) {
            if let Some(ep) = ov.expect_pass {
                resolved.expect_pass = ep;
            }
            if ov.max_wirelength_ratio.is_some() {
                resolved.max_wirelength_ratio = ov.max_wirelength_ratio;
            }
            if ov.max_via_delta.is_some() {
                resolved.max_via_delta = ov.max_via_delta;
            }
            if ov.max_elapsed_ms.is_some() {
                resolved.max_elapsed_ms = ov.max_elapsed_ms;
            }
            if ov.max_heap_mib.is_some() {
                resolved.max_heap_mib = ov.max_heap_mib;
            }
            if ov.max_reference_plane_voids.is_some() {
                resolved.max_reference_plane_voids = ov.max_reference_plane_voids;
            }
            if ov.min_zone_fill_ratio.is_some() {
                resolved.min_zone_fill_ratio = ov.min_zone_fill_ratio;
            }
            if ov.max_close_parallel_run_mm.is_some() {
                resolved.max_close_parallel_run_mm = ov.max_close_parallel_run_mm;
            }
            if ov.max_signal_via_delta.is_some() {
                resolved.max_signal_via_delta = ov.max_signal_via_delta;
            }
            if ov.min_return_path_coverage_pct.is_some() {
                resolved.min_return_path_coverage_pct = ov.min_return_path_coverage_pct;
            }
            if ov.min_poured_net_stitching_vias.is_some() {
                resolved.min_poured_net_stitching_vias = ov.min_poured_net_stitching_vias;
            }
            if ov.max_intra_pair_skew_mm.is_some() {
                resolved.max_intra_pair_skew_mm = ov.max_intra_pair_skew_mm;
            }
            if ov.min_diff_pair_coupling_pct.is_some() {
                resolved.min_diff_pair_coupling_pct = ov.min_diff_pair_coupling_pct;
            }
            if ov.max_group_skew_mm.is_some() {
                resolved.max_group_skew_mm = ov.max_group_skew_mm;
            }
        }
        resolved
    }
}

/// A `.kicad_pcb` fixture loaded from disk together with its existing routed copper
/// evaluated through `pcb-drc` as a reference baseline.
#[derive(Clone, Debug)]
pub struct KicadFixture {
    /// Sanitized fixture identifier derived from the `.kicad_pcb` filename stem.
    pub id: String,
    /// Filesystem path to the source `.kicad_pcb` file.
    pub path: PathBuf,
    /// Human-readable fixture description from `manifest.json` (or filename fallback).
    pub description: String,
    /// Parsed `pcb-core` board model.
    pub board: Board,
    /// Existing routed copper imported from the `.kicad_pcb` as a reference baseline.
    pub reference: RoutingSolution,
    /// Independent `pcb-drc` report evaluated on `reference`.
    pub reference_drc: DrcReport,
    /// Wall-clock duration of running `pcb_drc::check_drc` on `reference`, in milliseconds.
    pub reference_drc_elapsed_ms: f64,
    /// Import metadata captured from the `.kicad_pcb` / `.kicad_pro` pair.
    pub metadata: KicadMetadata,
    /// Pass/fail expectations and quality/timing budgets for this fixture.
    pub expectation: FixtureExpectation,
    /// Non-fatal parse warnings emitted while importing the fixture.
    pub warnings: Vec<String>,
}

/// Quantitative quality comparison between a router's solution and the fixture's
/// existing KiCad routing.
#[derive(Clone, Debug, PartialEq)]
pub struct ReferenceComparison {
    /// Whether the fixture's existing reference routing passed `pcb-drc` cleanly.
    pub ref_passed: bool,
    /// Total wirelength (in mm) of the fixture's reference routing.
    pub ref_wirelength_mm: f64,
    /// Track segment count of the fixture's reference routing.
    pub ref_tracks: usize,
    /// Via count of the fixture's reference routing.
    pub ref_vias: usize,
    /// Signal via count (non-stitching) of the fixture's reference routing.
    pub ref_signal_vias: usize,
    /// Filled copper zone count of the fixture's reference routing.
    pub ref_zones: usize,
    /// DRC error count of the fixture's reference routing.
    pub ref_drc_violations: usize,
    /// DRC warning count of the fixture's reference routing.
    pub ref_drc_warnings: usize,
    /// Number of completely routed nets in the fixture's reference routing.
    pub ref_routed_nets: usize,
    /// Total number of routable nets in the fixture's reference routing.
    pub ref_total_nets: usize,
    /// `router_wirelength_mm - ref_wirelength_mm` (negative means shorter than reference).
    pub wirelength_delta_mm: f64,
    /// `router_wirelength_mm / ref_wirelength_mm` when `ref_wirelength_mm > 0`.
    pub wirelength_ratio: Option<f64>,
    /// `router_vias - ref_vias` (negative means fewer vias than reference).
    pub via_delta: isize,
    /// `router_signal_vias - ref_signal_vias` (negative means fewer signal vias than reference).
    pub signal_via_delta: isize,
    /// `router_tracks - ref_tracks`.
    pub track_delta: isize,
    /// `router_drc - ref_drc`.
    pub drc_delta: isize,
}

impl ReferenceComparison {
    /// Compute deltas and ratios comparing `router_drc` against `reference_drc`.
    pub fn compute(reference_drc: &DrcReport, router_drc: &DrcReport, ref_zones: usize) -> Self {
        let ref_len = reference_drc.metrics.total_wirelength_mm;
        let cur_len = router_drc.metrics.total_wirelength_mm;
        let wirelength_ratio = if ref_len > 1e-6 {
            Some(cur_len / ref_len)
        } else {
            None
        };
        Self {
            ref_passed: reference_drc.is_clean(),
            ref_wirelength_mm: ref_len,
            ref_tracks: reference_drc.metrics.track_count,
            ref_vias: reference_drc.metrics.via_count,
            ref_signal_vias: reference_drc.metrics.signal_via_count,
            ref_zones,
            ref_drc_violations: reference_drc.error_count(),
            ref_drc_warnings: reference_drc.warning_count(),
            ref_routed_nets: reference_drc.metrics.routed_nets,
            ref_total_nets: reference_drc.metrics.total_nets,
            wirelength_delta_mm: cur_len - ref_len,
            wirelength_ratio,
            via_delta: router_drc.metrics.via_count as isize
                - reference_drc.metrics.via_count as isize,
            signal_via_delta: router_drc.metrics.signal_via_count as isize
                - reference_drc.metrics.signal_via_count as isize,
            track_delta: router_drc.metrics.track_count as isize
                - reference_drc.metrics.track_count as isize,
            drc_delta: router_drc.error_count() as isize - reference_drc.error_count() as isize,
        }
    }

    /// Format percentage wirelength delta vs reference (e.g. `"-4.2%"` or `"+8.5%"`).
    pub fn format_wirelength_pct(&self) -> String {
        match self.wirelength_ratio {
            Some(ratio) => format!("{:+.1}%", (ratio - 1.0) * 100.0),
            None => "n/a".to_string(),
        }
    }

    /// Format signed via count delta vs reference (e.g. `"+2"`, `"-1"`, `"0"`).
    pub fn format_via_delta(&self) -> String {
        if self.via_delta > 0 {
            format!("+{}", self.via_delta)
        } else {
            format!("{}", self.via_delta)
        }
    }
}

/// Classification of a fixture run relative to its `expect_pass` expectation.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FixtureStatus {
    /// Passed DRC and was expected to pass.
    Pass,
    /// Passed DRC even though `expect_pass` was `false` (ready to promote to `expect_pass: true`).
    UnexpectedPass,
    /// Failed DRC, matching `expect_pass: false` (tracked without breaking CI).
    ExpectedFail,
    /// Failed DRC or a configured budget while `expect_pass: true` (or strict mode).
    Fail,
}

impl FixtureStatus {
    /// Short uppercase status badge (`PASS`, `UPASS`, `XFAIL`, or `FAIL`).
    pub fn label(self) -> &'static str {
        match self {
            Self::Pass => "PASS",
            Self::UnexpectedPass => "UPASS",
            Self::ExpectedFail => "XFAIL",
            Self::Fail => "FAIL",
        }
    }
}

/// Result of running a `Router` on a single `KicadFixture` and comparing against its reference.
#[derive(Clone, Debug)]
pub struct FixtureOutcome {
    /// Sanitized fixture identifier.
    pub fixture_id: String,
    /// Human-readable fixture description.
    pub description: String,
    /// Name of the router under test (`Router::name()`).
    pub router_name: String,
    /// Independent `pcb-drc` report for the router's output.
    pub drc: DrcReport,
    /// Wall-clock duration of running `pcb_drc::check_drc` on the router's solution, in milliseconds.
    pub drc_elapsed_ms: f64,
    /// Wall-clock duration of running `pcb_drc::check_drc` on the fixture's reference routing, in milliseconds.
    pub reference_drc_elapsed_ms: f64,
    /// Router execution telemetry (`elapsed_ms`, `iterations`, heap estimate, phases).
    pub stats: RouteStats,
    /// Quantitative comparison against the fixture's reference KiCad routing.
    pub comparison: ReferenceComparison,
    /// Effective `expect_pass` gate resolved for this router and fixture.
    pub expect_pass: bool,
    /// Human-readable descriptions of any configured quality/timing budget violations.
    pub budget_violations: Vec<String>,
    /// Written router SVG artifact path, if disk output was enabled and succeeded.
    pub svg_path: Option<PathBuf>,
    /// Path to the reference KiCad routing SVG written during this run, or `None` when
    /// `cfg.output_dir` is `None` or `cfg.write_reference_svgs` is `false`.
    pub reference_svg_path: Option<PathBuf>,
    /// Path to the exported `.kicad_pcb` written during this run, or `None` when
    /// `cfg.kicad_export_dir` is `None` or export failed.
    pub kicad_export_path: Option<PathBuf>,
    /// Router error string if `Router::route` returned `Err`.
    pub error: Option<String>,
}

impl FixtureOutcome {
    /// Returns `true` when the router produced a 100% connected, 0-DRC solution with no error.
    pub fn passed(&self) -> bool {
        self.error.is_none() && self.drc.is_clean()
    }

    /// Classify outcome relative to `expect_pass` and `strict` mode.
    pub fn status(&self, strict: bool) -> FixtureStatus {
        let ok = self.passed() && self.budget_violations.is_empty();
        if ok {
            if self.expect_pass || strict {
                FixtureStatus::Pass
            } else {
                FixtureStatus::UnexpectedPass
            }
        } else if self.expect_pass || strict {
            FixtureStatus::Fail
        } else {
            FixtureStatus::ExpectedFail
        }
    }
}

/// Aggregated report for running a `Router` across all discovered `.kicad_pcb` fixtures.
#[derive(Clone, Debug)]
pub struct FixtureSuiteReport {
    /// Name of the router under test (`Router::name()`).
    pub router_name: String,
    /// Per-fixture outcomes in canonical discovery order.
    pub outcomes: Vec<FixtureOutcome>,
}

impl FixtureSuiteReport {
    /// Count of fixtures that passed DRC cleanly (regardless of `expect_pass`).
    pub fn passed_count(&self) -> usize {
        self.outcomes.iter().filter(|o| o.passed()).count()
    }

    /// Returns `true` when every fixture with `expect_pass == true` (or all if `strict`) passed
    /// DRC and met any configured quality/timing budgets.
    pub fn meets_expectations(&self, strict: bool) -> bool {
        self.outcomes
            .iter()
            .all(|o| o.status(strict) != FixtureStatus::Fail)
    }

    /// Mean wirelength ratio across fixtures where both router and reference have tracks.
    pub fn avg_wirelength_ratio(&self) -> Option<f64> {
        let ratios: Vec<f64> = self
            .outcomes
            .iter()
            .filter_map(|o| o.comparison.wirelength_ratio)
            .collect();
        if ratios.is_empty() {
            None
        } else {
            Some(ratios.iter().sum::<f64>() / ratios.len() as f64)
        }
    }

    /// Formatted human-readable comparison table vs each fixture's existing KiCad routing.
    pub fn summary_table(&self, strict: bool) -> String {
        let mut out = String::new();
        let _ = writeln!(
            out,
            "=== KiCad Fixture Comparison: {} (vs existing .kicad_pcb routing) ===",
            self.router_name
        );
        if self.outcomes.is_empty() {
            let _ = writeln!(out, "  (no .kicad_pcb fixtures found)");
            return out;
        }
        for o in &self.outcomes {
            let st = o.status(strict).label();
            let pct = o.comparison.format_wirelength_pct();
            let vdelta = o.comparison.format_via_delta();
            let ref_status = if o.comparison.ref_passed {
                "clean"
            } else {
                "drc!"
            };
            let heap_str = o
                .stats
                .estimated_heap_bytes
                .map(|b| format!("  heap={}", crate::format_heap_bytes(b)))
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
            let width_str = format_width_fidelity_summary(&o.drc.metrics);
            let emc_str = format_emc_quality_summary(&o.drc.metrics);
            let dp_str = format_diff_pair_quality_summary(&o.drc.metrics);
            let _ = writeln!(
                out,
                "  [{st:<5}] {:<22} nets={}/{}  len={:7.2}mm (ref {:7.2}mm, {:>6})  vias={:<3} (ref {:<3}, {:>3})  drc={:<3} (ref {:<2} {ref_status})  {:.2}ms  drc_ms={:.2}ms (ref {:.2}ms){heap_str}{pour_str}{width_str}{emc_str}{dp_str}",
                o.fixture_id,
                o.drc.metrics.routed_nets,
                o.drc.metrics.total_nets,
                o.drc.metrics.total_wirelength_mm,
                o.comparison.ref_wirelength_mm,
                pct,
                o.drc.metrics.via_count,
                o.comparison.ref_vias,
                vdelta,
                o.drc.error_count(),
                o.comparison.ref_drc_violations,
                o.stats.elapsed_ms,
                o.drc_elapsed_ms,
                o.reference_drc_elapsed_ms,
            );
            if let Some(err) = &o.error {
                let _ = writeln!(out, "          error: {err}");
            }
            for bv in &o.budget_violations {
                let _ = writeln!(out, "          budget: {bv}");
            }
            if o.status(strict) == FixtureStatus::UnexpectedPass {
                let _ = writeln!(
                    out,
                    "          note: passed DRC cleanly! Consider setting \"expect_pass\": true in manifest.json."
                );
            }
            for v in o.drc.violations.iter().take(4) {
                let _ = writeln!(out, "          DRC: {}", v.message);
            }
            if o.drc.violations.len() > 4 {
                let _ = writeln!(
                    out,
                    "          ... and {} more violation(s)",
                    o.drc.violations.len() - 4
                );
            }
        }
        let total_ms: f64 = self.outcomes.iter().map(|o| o.stats.elapsed_ms).sum();
        let total_drc_ms: f64 = self.outcomes.iter().map(|o| o.drc_elapsed_ms).sum();
        let total_ref_drc_ms: f64 = self
            .outcomes
            .iter()
            .map(|o| o.reference_drc_elapsed_ms)
            .sum();
        let peak_heap = self
            .outcomes
            .iter()
            .filter_map(|o| o.stats.estimated_heap_bytes)
            .max();
        let heap_summary = peak_heap
            .map(|b| format!(" | peak heap: {}", crate::format_heap_bytes(b)))
            .unwrap_or_default();
        let total_vdelta: isize = self.outcomes.iter().map(|o| o.comparison.via_delta).sum();
        let avg_ratio = self
            .avg_wirelength_ratio()
            .map(|r| format!("{:.2}x ({:+.1}%)", r, (r - 1.0) * 100.0))
            .unwrap_or_else(|| "n/a".into());
        let _ = writeln!(
            out,
            "  Summary: {}/{} passed | avg wirelength vs ref: {avg_ratio} | net via delta: {total_vdelta:+} | total solve time: {total_ms:.2}ms | total drc: {total_drc_ms:.2}ms (ref {total_ref_drc_ms:.2}ms){heap_summary}",
            self.passed_count(),
            self.outcomes.len()
        );
        out
    }
}

/// Default directory for `.kicad_pcb` fixtures (`PCB_FIXTURES_DIR` env var or `<workspace>/fixtures/kicad`).
///
/// Empty or whitespace-only `PCB_FIXTURES_DIR` values are ignored so callers fall back to the
/// workspace fixture directory instead of silently scanning the current working directory.
pub fn default_fixtures_dir() -> PathBuf {
    resolve_fixtures_dir(std::env::var_os("PCB_FIXTURES_DIR").as_deref())
}

/// Default directory for synthetic KiCad fixtures (`<default_fixtures_dir()>/synthetic`).
///
/// Synthetic fixtures live under `<synthetic_dir>/<name>/` and are intentionally excluded from
/// the real-board benchmark manifest (`fixtures/kicad/manifest.json`).
pub fn default_synthetic_fixtures_dir() -> PathBuf {
    default_fixtures_dir().join("synthetic")
}

/// Discovered file paths for a synthetic KiCad fixture directory `<synthetic_dir>/<name>/`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SyntheticFixturePaths {
    /// Synthetic fixture directory name.
    pub name: String,
    /// Path to the fixture subdirectory.
    pub dir: PathBuf,
    /// Path to the fixture's `.kicad_pcb` file.
    pub pcb_path: PathBuf,
    /// Optional path to a sibling `.kicad_pro` file.
    pub pro_path: Option<PathBuf>,
    /// Optional path to a sibling `.kicad_sch` file.
    pub sch_path: Option<PathBuf>,
    /// Optional path to a sibling `.kicad_dru` custom design rules file.
    pub dru_path: Option<PathBuf>,
}

/// A synthetic KiCad fixture loaded from `fixtures/kicad/synthetic/<name>/`.
#[derive(Clone, Debug)]
pub struct SyntheticKicadFixture {
    /// Synthetic fixture directory name.
    pub name: String,
    /// Path to the fixture subdirectory.
    pub dir: PathBuf,
    /// Path to the fixture's `.kicad_pcb` file.
    pub pcb_path: PathBuf,
    /// Optional path to a sibling `.kicad_pro` file.
    pub pro_path: Option<PathBuf>,
    /// Optional path to a sibling `.kicad_sch` file.
    pub sch_path: Option<PathBuf>,
    /// Optional path to a sibling `.kicad_dru` custom design rules file.
    pub dru_path: Option<PathBuf>,
    /// Parsed `pcb-core` board model.
    pub board: Board,
    /// Existing routed copper imported from the `.kicad_pcb`.
    pub reference: RoutingSolution,
    /// Independent `pcb-drc` report evaluated on `reference`.
    pub reference_drc: DrcReport,
    /// Import metadata captured from the `.kicad_pcb` / `.kicad_pro` pair.
    pub metadata: KicadMetadata,
    /// Non-fatal parse warnings emitted while importing the fixture.
    pub warnings: Vec<String>,
}

/// Discover all synthetic KiCad fixtures under `<synthetic_dir>/<name>/` (sorted by `name`).
///
/// Each subdirectory must contain either `<name>.kicad_pcb` or a unique `*.kicad_pcb` file;
/// optional sibling `.kicad_pro` and `.kicad_sch` files are recorded when present.
/// Fails closed if `synthetic_dir` does not exist, contains no fixture subdirectories, or any
/// fixture subdirectory has zero or ambiguous `.kicad_pcb` files.
pub fn discover_synthetic_kicad_fixtures(
    synthetic_dir: &Path,
) -> Result<Vec<SyntheticFixturePaths>, String> {
    if !synthetic_dir.exists() {
        return Err(format!(
            "synthetic fixtures directory {} does not exist",
            synthetic_dir.display()
        ));
    }
    let mut subdirs: Vec<(String, PathBuf)> = Vec::new();
    let entries = fs::read_dir(synthetic_dir).map_err(|e| {
        format!(
            "failed to read synthetic fixtures directory {}: {e}",
            synthetic_dir.display()
        )
    })?;
    for entry in entries {
        let entry = entry.map_err(|e| format!("failed to read directory entry: {e}"))?;
        let path = entry.path();
        if path.is_dir() {
            let name = entry.file_name().to_string_lossy().into_owned();
            if !name.starts_with('.') {
                subdirs.push((name, path));
            }
        }
    }
    subdirs.sort_by(|a, b| a.0.cmp(&b.0));
    if subdirs.is_empty() {
        return Err(format!(
            "no synthetic fixture subdirectories found in {}",
            synthetic_dir.display()
        ));
    }

    let mut fixtures = Vec::with_capacity(subdirs.len());
    for (name, dir) in subdirs {
        let preferred = dir.join(format!("{name}.kicad_pcb"));
        let pcb_path = if preferred.is_file() {
            preferred
        } else {
            let pcbs = discover_pcb_files(&dir)?;
            match pcbs.as_slice() {
                [(path, _, _, _)] => path.clone(),
                [] => {
                    return Err(format!(
                        "synthetic fixture '{}' in {} has no .kicad_pcb file",
                        name,
                        dir.display()
                    ));
                }
                _ => {
                    return Err(format!(
                        "synthetic fixture '{}' in {} has multiple .kicad_pcb files and no {name}.kicad_pcb",
                        name,
                        dir.display()
                    ));
                }
            }
        };
        let pro_candidate = pcb_path.with_extension("kicad_pro");
        let sch_candidate = pcb_path.with_extension("kicad_sch");
        let dru_candidate = pcb_path.with_extension("kicad_dru");
        fixtures.push(SyntheticFixturePaths {
            name,
            dir,
            pro_path: pro_candidate.is_file().then_some(pro_candidate),
            sch_path: sch_candidate.is_file().then_some(sch_candidate),
            dru_path: dru_candidate.is_file().then_some(dru_candidate),
            pcb_path,
        });
    }
    Ok(fixtures)
}

/// Load all synthetic KiCad fixtures under `<synthetic_dir>/<name>/`.
pub fn load_synthetic_kicad_fixtures(
    synthetic_dir: &Path,
) -> Result<Vec<SyntheticKicadFixture>, String> {
    let discovered = discover_synthetic_kicad_fixtures(synthetic_dir)?;
    discovered
        .into_iter()
        .map(load_synthetic_fixture_from_paths)
        .collect()
}

/// Load a single synthetic KiCad fixture by directory name under `<synthetic_dir>/<name>/`.
pub fn load_synthetic_kicad_fixture(
    synthetic_dir: &Path,
    name: &str,
) -> Result<SyntheticKicadFixture, String> {
    if name.trim().is_empty() {
        return Err("empty synthetic fixture name is not allowed".to_string());
    }
    let discovered = discover_synthetic_kicad_fixtures(synthetic_dir)?;
    let Some(paths) = discovered.into_iter().find(|p| p.name == name) else {
        return Err(format!(
            "unknown synthetic fixture '{name}' in {}",
            synthetic_dir.display()
        ));
    };
    load_synthetic_fixture_from_paths(paths)
}

fn load_synthetic_fixture_from_paths(
    paths: SyntheticFixturePaths,
) -> Result<SyntheticKicadFixture, String> {
    let loaded = load_kicad_pcb_file(&paths.pcb_path, &KicadLoadOptions::default())
        .map_err(|e| format!("failed to load {}: {e}", paths.pcb_path.display()))?;
    let reference_drc = check_drc(&loaded.board, &loaded.reference);
    Ok(SyntheticKicadFixture {
        name: paths.name,
        dir: paths.dir,
        pcb_path: paths.pcb_path,
        pro_path: paths.pro_path,
        sch_path: paths.sch_path,
        dru_path: paths.dru_path,
        board: loaded.board,
        reference: loaded.reference,
        reference_drc,
        metadata: loaded.metadata,
        warnings: loaded.warnings,
    })
}

fn resolve_fixtures_dir(env_override: Option<&std::ffi::OsStr>) -> PathBuf {
    if let Some(dir) = crate::non_empty_env_path(env_override) {
        return dir;
    }
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .unwrap_or(manifest_dir);
    workspace_root.join("fixtures").join("kicad")
}

/// Lightweight metadata summary for a KiCad fixture discovered from `manifest.json`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FixtureSummary {
    /// Sanitized fixture identifier (e.g. `"sample_breakout"`).
    pub id: String,
    /// Human-readable description from `manifest.json` (or filename fallback).
    pub description: String,
}

/// Discover and list all `*.kicad_pcb` fixtures in `dir`, strictly requiring `<dir>/manifest.json`
/// to exist and returning entries sorted alphabetically by `id`.
pub fn list_manifest_fixtures(dir: &Path) -> Result<Vec<FixtureSummary>, String> {
    let manifest_path = dir.join("manifest.json");
    if !manifest_path.is_file() {
        return Err(format!(
            "fixtures manifest not found at {}",
            manifest_path.display()
        ));
    }
    let manifest = load_manifest(dir)?;
    let discovered = discover_pcb_files(dir)?;

    let mut summaries: Vec<FixtureSummary> = discovered
        .into_iter()
        .map(|(_, file_name, stem, id)| {
            let description = manifest
                .entries
                .get(&stem)
                .or_else(|| manifest.entries.get(&file_name))
                .or_else(|| manifest.entries.get(&id))
                .and_then(|e| e.description.clone())
                .unwrap_or_else(|| format!("KiCad board ({file_name})"));
            FixtureSummary { id, description }
        })
        .collect();
    summaries.sort_by(|a, b| a.id.cmp(&b.id));
    Ok(summaries)
}

/// Load a single KiCad fixture board and its existing reference copper from `dir` by `id`,
/// applying per-fixture `KicadLoadOptions` from `<dir>/manifest.json` and sibling `.kicad_pro`
/// rules without running `pcb_drc::check_drc`.
pub fn load_fixture_board(dir: &Path, id: &str) -> Result<(Board, RoutingSolution), String> {
    if !dir.exists() {
        return Err(format!(
            "fixtures directory {} does not exist",
            dir.display()
        ));
    }
    let manifest = load_manifest(dir)?;
    let discovered = discover_pcb_files(dir)?;
    let Some((path, file_name, stem, sanitized_id)) = discovered
        .into_iter()
        .find(|(_, _, stem, sid)| sid == id || stem == id)
    else {
        return Err(format!("unknown fixture ID '{id}' in {}", dir.display()));
    };

    let expectation = manifest
        .entries
        .get(&stem)
        .or_else(|| manifest.entries.get(&file_name))
        .or_else(|| manifest.entries.get(&sanitized_id))
        .cloned()
        .unwrap_or_default();

    let loaded = load_kicad_pcb_file(&path, &expectation.load_options)
        .map_err(|e| format!("failed to load {}: {e}", path.display()))?;
    Ok((loaded.board, loaded.reference))
}

fn discover_pcb_files(dir: &Path) -> Result<Vec<(PathBuf, String, String, String)>, String> {
    let mut pcb_paths: Vec<PathBuf> = Vec::new();
    let entries = fs::read_dir(dir)
        .map_err(|e| format!("failed to read fixtures directory {}: {e}", dir.display()))?;
    for entry in entries {
        let entry = entry.map_err(|e| format!("failed to read directory entry: {e}"))?;
        let path = entry.path();
        if path.is_file()
            && path
                .extension()
                .and_then(|ext| ext.to_str())
                .is_some_and(|ext| ext.eq_ignore_ascii_case("kicad_pcb"))
        {
            pcb_paths.push(path);
        }
    }
    pcb_paths.sort();

    Ok(pcb_paths
        .into_iter()
        .map(|path| {
            let file_name = path
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("board.kicad_pcb")
                .to_string();
            let stem = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("board")
                .to_string();
            let id = sanitize_path_segment(&stem);
            (path, file_name, stem, id)
        })
        .collect())
}

/// Discover and load all `*.kicad_pcb` files in `dir` (sorted by filename), applying any
/// optional per-fixture settings from `<dir>/manifest.json`.
pub fn load_kicad_fixtures(dir: &Path) -> Result<Vec<KicadFixture>, String> {
    load_kicad_fixtures_filtered(dir, &[])
}

/// Discover and load `*.kicad_pcb` files in `dir` (sorted by filename), optionally filtering
/// before parsing/DRC to only fixtures whose sanitized ID or filename stem matches `filter_ids`.
///
/// Fails closed if `dir` does not exist, contains no `.kicad_pcb` files, any requested filter ID
/// is empty/whitespace, or any requested ID does not match a discovered `.kicad_pcb` file.
pub fn load_kicad_fixtures_filtered(
    dir: &Path,
    filter_ids: &[String],
) -> Result<Vec<KicadFixture>, String> {
    if filter_ids.iter().any(|id| id.trim().is_empty()) {
        return Err("empty fixture filter ID is not allowed".to_string());
    }
    if !dir.exists() {
        if filter_ids.is_empty() {
            return Err(format!(
                "fixtures directory {} does not exist",
                dir.display()
            ));
        }
        return Err(format!(
            "unknown fixture ID(s): {} (fixtures directory {} does not exist)",
            filter_ids.join(", "),
            dir.display()
        ));
    }

    let manifest = load_manifest(dir)?;
    let discovered = discover_pcb_files(dir)?;

    let selected: Vec<(PathBuf, String, String, String)> = if filter_ids.is_empty() {
        if discovered.is_empty() {
            return Err(format!("no .kicad_pcb fixtures found in {}", dir.display()));
        }
        discovered
    } else {
        let mut missing = Vec::new();
        for req in filter_ids {
            let found = discovered
                .iter()
                .any(|(_, _, stem, id)| id == req || stem == req);
            if !found && !missing.contains(req) {
                missing.push(req.clone());
            }
        }
        if !missing.is_empty() {
            let available: Vec<&str> = discovered.iter().map(|(_, _, _, id)| id.as_str()).collect();
            let avail_text = if available.is_empty() {
                "none".to_string()
            } else {
                available.join(", ")
            };
            return Err(format!(
                "unknown fixture ID(s): {} (available: {avail_text})",
                missing.join(", ")
            ));
        }
        discovered
            .into_iter()
            .filter(|(_, _, stem, id)| filter_ids.iter().any(|req| id == req || stem == req))
            .collect()
    };

    let mut fixtures = Vec::with_capacity(selected.len());
    for (path, file_name, stem, id) in selected {
        let expectation = manifest
            .entries
            .get(&stem)
            .or_else(|| manifest.entries.get(&file_name))
            .or_else(|| manifest.entries.get(&id))
            .cloned()
            .unwrap_or_else(|| FixtureExpectation {
                expect_pass: manifest.default_expect_pass,
                max_heap_mib: manifest.default_max_heap_mib,
                max_drc_warnings: manifest.default_max_drc_warnings,
                max_under_target_wirelength_mm: manifest.default_max_under_target_wirelength_mm,
                min_wide_net_compliance_pct: manifest.default_min_wide_net_compliance_pct,
                max_reference_plane_voids: manifest.default_max_reference_plane_voids,
                min_zone_fill_ratio: manifest.default_min_zone_fill_ratio,
                max_close_parallel_run_mm: manifest.default_max_close_parallel_run_mm,
                max_signal_via_delta: manifest.default_max_signal_via_delta,
                min_return_path_coverage_pct: manifest.default_min_return_path_coverage_pct,
                min_poured_net_stitching_vias: manifest.default_min_poured_net_stitching_vias,
                max_intra_pair_skew_mm: manifest.default_max_intra_pair_skew_mm,
                min_diff_pair_coupling_pct: manifest.default_min_diff_pair_coupling_pct,
                max_group_skew_mm: manifest.default_max_group_skew_mm,
                ..Default::default()
            });

        let loaded = load_kicad_pcb_file(&path, &expectation.load_options)
            .map_err(|e| format!("failed to load {}: {e}", path.display()))?;

        let ref_drc_started = Instant::now();
        let reference_drc = check_drc(&loaded.board, &loaded.reference);
        let reference_drc_elapsed_ms = ref_drc_started.elapsed().as_secs_f64() * 1000.0;
        let description = expectation.description.clone().unwrap_or_else(|| {
            format!(
                "KiCad board ({file_name}, rules: {})",
                loaded.metadata.rule_source
            )
        });

        fixtures.push(KicadFixture {
            id,
            path,
            description,
            board: loaded.board,
            reference: loaded.reference,
            reference_drc,
            reference_drc_elapsed_ms,
            metadata: loaded.metadata,
            expectation,
            warnings: loaded.warnings,
        });
    }

    Ok(fixtures)
}

/// Render and atomically write the reference (existing KiCad routing) SVG for `fixture` when
/// `cfg.output_dir` is `Some`, returning any filesystem error instead of silently swallowing it.
pub fn try_write_reference_svg(
    fixture: &KicadFixture,
    cfg: &HarnessConfig,
) -> std::io::Result<Option<PathBuf>> {
    let Some(base_dir) = cfg.output_dir.as_ref() else {
        return Ok(None);
    };
    let dir = base_dir.join("kicad-reference");

    let mut svg_opts = cfg.svg_options.clone();
    svg_opts.title = Some(format!("kicad-reference :: {}", fixture.id));
    let svg = render_svg(
        &fixture.board,
        Some(&fixture.reference),
        Some(&fixture.reference_drc),
        None,
        &svg_opts,
    );
    let path = dir.join(format!("{}.svg", fixture.id));
    crate::write_file_atomic(&path, svg.as_bytes())?;
    Ok(Some(path))
}

/// Render and atomically write the reference (existing KiCad routing) SVG for `fixture` if
/// `cfg.output_dir` is set.
pub fn write_reference_svg(fixture: &KicadFixture, cfg: &HarnessConfig) -> Option<PathBuf> {
    try_write_reference_svg(fixture, cfg).ok().flatten()
}

/// Surgically patch `fixture`'s source `.kicad_pcb` with `solution` and atomically write it to
/// `<export_dir>/<sanitized_router_name>/<fixture.id>.kicad_pcb`.
///
/// If a sibling `.kicad_pro` project file exists next to `fixture.path`, it is copied alongside
/// the exported `.kicad_pcb` so KiCad and downstream analyzers see the board's design rules.
pub fn try_write_kicad_export(
    fixture: &KicadFixture,
    router_name: &str,
    solution: &RoutingSolution,
    export_dir: &Path,
    options: &KicadExportOptions,
) -> Result<PathBuf, String> {
    let source_pcb = fs::read_to_string(&fixture.path)
        .map_err(|e| format!("failed to read source {}: {e}", fixture.path.display()))?;
    let patched = export_kicad_pcb_str(
        &source_pcb,
        &fixture.board,
        solution,
        &fixture.metadata,
        options,
    )
    .map_err(|e| format!("failed to export {}: {e}", fixture.id))?;

    let dir = export_dir.join(sanitize_path_segment(router_name));
    let pcb_out = dir.join(format!("{}.kicad_pcb", fixture.id));
    crate::write_file_atomic(&pcb_out, patched.as_bytes())
        .map_err(|e| format!("failed to write {}: {e}", pcb_out.display()))?;

    let src_pro = fixture.path.with_extension("kicad_pro");
    if src_pro.is_file() {
        let pro_bytes =
            fs::read(&src_pro).map_err(|e| format!("failed to read {}: {e}", src_pro.display()))?;
        let pro_out = dir.join(format!("{}.kicad_pro", fixture.id));
        crate::write_file_atomic(&pro_out, &pro_bytes)
            .map_err(|e| format!("failed to write {}: {e}", pro_out.display()))?;
    }

    let src_dru = fixture.path.with_extension("kicad_dru");
    if src_dru.is_file() {
        let dru_bytes =
            fs::read(&src_dru).map_err(|e| format!("failed to read {}: {e}", src_dru.display()))?;
        let dru_out = dir.join(format!("{}.kicad_dru", fixture.id));
        crate::write_file_atomic(&dru_out, &dru_bytes)
            .map_err(|e| format!("failed to write {}: {e}", dru_out.display()))?;
    }

    Ok(pcb_out)
}

/// Run a single `KicadFixture` on `router`, evaluate independent DRC, compare against
/// the fixture's existing routing, and optionally emit SVGs.
pub fn run_kicad_fixture<R: Router + ?Sized>(
    router: &R,
    fixture: &KicadFixture,
    cfg: &HarnessConfig,
) -> FixtureOutcome {
    let router_name = router.name().to_string();
    let started = Instant::now();
    let (mut output, error) = match router.route(&fixture.board) {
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
    let wall_ms = started.elapsed().as_secs_f64() * 1000.0;
    if output.stats.elapsed_ms <= 0.0 {
        output.stats.elapsed_ms = wall_ms;
    }

    let drc_started = Instant::now();
    let drc = check_drc(&fixture.board, &output.solution);
    let drc_elapsed_ms = drc_started.elapsed().as_secs_f64() * 1000.0;
    let comparison =
        ReferenceComparison::compute(&fixture.reference_drc, &drc, fixture.reference.zones.len());

    let exp = fixture.expectation.for_engine(&router_name);
    let mut budget_violations = Vec::new();
    if let Some(max_ratio) = exp.max_wirelength_ratio
        && let Some(actual_ratio) = comparison.wirelength_ratio
        && actual_ratio > max_ratio
    {
        budget_violations.push(format!(
            "wirelength ratio {actual_ratio:.3}x > max {max_ratio:.3}x"
        ));
    }
    if let Some(max_vdelta) = exp.max_via_delta
        && comparison.via_delta > max_vdelta
    {
        budget_violations.push(format!(
            "via delta {:+} > max {:+}",
            comparison.via_delta, max_vdelta
        ));
    }
    if let Some(max_ms) = exp.max_elapsed_ms
        && output.stats.elapsed_ms > max_ms
    {
        budget_violations.push(format!(
            "solve time {:.2}ms > max {:.2}ms",
            output.stats.elapsed_ms, max_ms
        ));
    }
    if let Some(max_mib) = exp.max_heap_mib {
        match output.stats.estimated_heap_bytes {
            None | Some(0) => {
                budget_violations.push(format!(
                    "estimated_heap_bytes is unreported or 0 B while max_heap_mib ({max_mib:.1} MiB) is configured"
                ));
            }
            Some(bytes) => {
                let actual_mib = bytes as f64 / (1024.0 * 1024.0);
                if actual_mib > max_mib {
                    budget_violations.push(format!(
                        "peak heap {actual_mib:.2} MiB ({bytes} B) > max {max_mib:.1} MiB"
                    ));
                }
            }
        }
    }
    if let Some(max_warn) = exp.max_drc_warnings
        && drc.warning_count() > max_warn
    {
        budget_violations.push(format!(
            "DRC warnings {} > max {max_warn}",
            drc.warning_count()
        ));
    }
    if let Some(max_under_mm) = exp.max_under_target_wirelength_mm
        && drc.metrics.under_target_wirelength_mm > max_under_mm
    {
        budget_violations.push(format!(
            "under-target wirelength {:.3}mm > max {:.3}mm",
            drc.metrics.under_target_wirelength_mm, max_under_mm
        ));
    }
    if let Some(min_pct) = exp.min_wide_net_compliance_pct
        && let Some(actual_pct) = drc.metrics.wide_net_target_compliance_pct
        && actual_pct < min_pct
    {
        budget_violations.push(format!(
            "wide-net target compliance {actual_pct:.1}% < min {min_pct:.1}%"
        ));
    }
    if let Some(max_voids) = exp.max_reference_plane_voids
        && drc.metrics.reference_plane_voids > max_voids
    {
        budget_violations.push(format!(
            "reference plane voids {} > max {max_voids}",
            drc.metrics.reference_plane_voids
        ));
    }
    if let Some(min_fill) = exp.min_zone_fill_ratio
        && let Some(actual_fill) = drc.metrics.min_zone_fill_ratio
        && actual_fill < min_fill
    {
        budget_violations.push(format!(
            "min zone fill ratio {actual_fill:.3} < min {min_fill:.3}"
        ));
    }
    if let Some(max_par) = exp.max_close_parallel_run_mm
        && drc.metrics.close_parallel_run_mm > max_par
    {
        budget_violations.push(format!(
            "close parallel run {:.3}mm > max {:.3}mm",
            drc.metrics.close_parallel_run_mm, max_par
        ));
    }
    if let Some(max_sig_vdelta) = exp.max_signal_via_delta
        && comparison.signal_via_delta > max_sig_vdelta
    {
        budget_violations.push(format!(
            "signal via delta {:+} > max {:+}",
            comparison.signal_via_delta, max_sig_vdelta
        ));
    }
    if let Some(min_rp_pct) = exp.min_return_path_coverage_pct
        && let Some(actual_rp_pct) = drc.metrics.return_path_coverage_pct
        && actual_rp_pct < min_rp_pct
    {
        budget_violations.push(format!(
            "return-path coverage {actual_rp_pct:.1}% < min {min_rp_pct:.1}%"
        ));
    }
    if let Some(min_stitch) = exp.min_poured_net_stitching_vias
        && let Some(actual_stitch) = drc.metrics.min_poured_net_stitching_vias
        && actual_stitch < min_stitch
    {
        budget_violations.push(format!(
            "min poured-net stitching vias {actual_stitch} < min {min_stitch}"
        ));
    }
    if let Some(max_dp_skew) = exp.max_intra_pair_skew_mm
        && let Some(actual_dp_skew) = drc.metrics.max_intra_pair_skew_mm
        && actual_dp_skew > max_dp_skew
    {
        budget_violations.push(format!(
            "max intra-pair skew {actual_dp_skew:.4}mm > max {max_dp_skew:.4}mm"
        ));
    }
    if let Some(min_dp_coupling) = exp.min_diff_pair_coupling_pct
        && let Some(actual_dp_coupling) = drc.metrics.min_diff_pair_coupling_pct
        && actual_dp_coupling < min_dp_coupling
    {
        budget_violations.push(format!(
            "min diff-pair coupling {actual_dp_coupling:.1}% < min {min_dp_coupling:.1}%"
        ));
    }
    if let Some(max_grp_skew) = exp.max_group_skew_mm
        && let Some(actual_grp_skew) = drc.metrics.max_group_skew_mm
        && actual_grp_skew > max_grp_skew
    {
        budget_violations.push(format!(
            "max group skew {actual_grp_skew:.4}mm > max {max_grp_skew:.4}mm"
        ));
    }

    let svg_path = if let Some(base_dir) = &cfg.output_dir {
        let mut svg_opts = cfg.svg_options.clone();
        svg_opts.title = Some(format!("{router_name} :: {}", fixture.id));
        let svg = render_svg(
            &fixture.board,
            Some(&output.solution),
            Some(&drc),
            Some(&output.debug),
            &svg_opts,
        );
        let dir = base_dir
            .join("kicad")
            .join(sanitize_path_segment(&router_name));
        if fs::create_dir_all(&dir).is_ok() {
            let path = dir.join(format!("{}.svg", fixture.id));
            fs::write(&path, svg).ok().map(|()| path)
        } else {
            None
        }
    } else {
        None
    };

    let reference_svg_path = if cfg.write_reference_svgs {
        write_reference_svg(fixture, cfg)
    } else {
        None
    };

    let kicad_export_path = match (&cfg.kicad_export_dir, &error) {
        (Some(export_dir), None) => try_write_kicad_export(
            fixture,
            &router_name,
            &output.solution,
            export_dir,
            &cfg.kicad_export_options,
        )
        .ok(),
        _ => None,
    };

    FixtureOutcome {
        fixture_id: fixture.id.clone(),
        description: fixture.description.clone(),
        router_name,
        drc,
        drc_elapsed_ms,
        reference_drc_elapsed_ms: fixture.reference_drc_elapsed_ms,
        stats: output.stats,
        comparison,
        expect_pass: exp.expect_pass,
        budget_violations,
        svg_path,
        reference_svg_path,
        kicad_export_path,
        error,
    }
}

/// Run a `Router` against all `fixtures` and collect comparison metrics.
pub fn run_kicad_suite<R: Router + ?Sized>(
    router: &R,
    fixtures: &[KicadFixture],
    cfg: &HarnessConfig,
) -> FixtureSuiteReport {
    let router_name = router.name().to_string();
    if let Some(base_dir) = &cfg.output_dir {
        let _ = fs::create_dir_all(
            base_dir
                .join("kicad")
                .join(sanitize_path_segment(&router_name)),
        );
        if cfg.write_reference_svgs {
            let _ = fs::create_dir_all(base_dir.join("kicad-reference"));
        }
    }

    let outcomes = crate::map_suite_lpt(
        fixtures,
        cfg.jobs,
        |f| f.board.pads.len() * f.board.layers.len() * (1 + f.board.zones.len()),
        |f| run_kicad_fixture(router, f, cfg),
    );
    FixtureSuiteReport {
        router_name,
        outcomes,
    }
}

/// Convenience `cargo test` helper: discovers all `.kicad_pcb` fixtures from
/// `default_fixtures_dir()`, compares `router` against each file's existing routing,
/// prints the full comparison report, and fails if any fixture with `expect_pass: true`
/// (or any fixture when `PCB_FIXTURE_STRICT=1`) fails DRC or configured budgets.
pub fn assert_kicad_fixtures<R: Router + ?Sized>(router: &R) -> FixtureSuiteReport {
    let dir = default_fixtures_dir();
    let strict = std::env::var("PCB_FIXTURE_STRICT")
        .ok()
        .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"));

    let fixtures = load_kicad_fixtures(&dir).unwrap_or_else(|err| {
        panic!(
            "failed to load KiCad fixtures from {}: {err}",
            dir.display()
        )
    });
    assert!(
        !fixtures.is_empty(),
        "no KiCad fixtures loaded from {}",
        dir.display()
    );

    let report = run_kicad_suite(router, &fixtures, &HarnessConfig::default());
    println!("{}", report.summary_table(strict));

    assert!(
        report.meets_expectations(strict),
        "KiCad fixture expectations failed:\n{}",
        report.summary_table(strict)
    );
    report
}

#[derive(Default)]
struct FixtureManifest {
    default_expect_pass: bool,
    default_max_heap_mib: Option<f64>,
    default_max_drc_warnings: Option<usize>,
    default_max_under_target_wirelength_mm: Option<f64>,
    default_min_wide_net_compliance_pct: Option<f64>,
    default_max_reference_plane_voids: Option<usize>,
    default_min_zone_fill_ratio: Option<f64>,
    default_max_close_parallel_run_mm: Option<f64>,
    default_max_signal_via_delta: Option<isize>,
    default_min_return_path_coverage_pct: Option<f64>,
    default_min_poured_net_stitching_vias: Option<usize>,
    default_max_intra_pair_skew_mm: Option<f64>,
    default_min_diff_pair_coupling_pct: Option<f64>,
    default_max_group_skew_mm: Option<f64>,
    entries: BTreeMap<String, FixtureExpectation>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawFixtureManifest {
    #[serde(default)]
    defaults: RawManifestDefaults,
    #[serde(default)]
    fixtures: BTreeMap<String, RawFixtureEntry>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawManifestDefaults {
    #[serde(default)]
    expect_pass: bool,
    #[serde(default)]
    max_heap_mib: Option<f64>,
    #[serde(default)]
    max_drc_warnings: Option<usize>,
    #[serde(default)]
    max_under_target_wirelength_mm: Option<f64>,
    #[serde(default)]
    min_wide_net_compliance_pct: Option<f64>,
    #[serde(default)]
    max_reference_plane_voids: Option<usize>,
    #[serde(default)]
    min_zone_fill_ratio: Option<f64>,
    #[serde(default)]
    max_close_parallel_run_mm: Option<f64>,
    #[serde(default)]
    max_signal_via_delta: Option<isize>,
    #[serde(default)]
    min_return_path_coverage_pct: Option<f64>,
    #[serde(default)]
    min_poured_net_stitching_vias: Option<usize>,
    #[serde(default)]
    max_intra_pair_skew_mm: Option<f64>,
    #[serde(default)]
    min_diff_pair_coupling_pct: Option<f64>,
    #[serde(default)]
    max_group_skew_mm: Option<f64>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawEngineFixtureOverride {
    #[serde(default)]
    expect_pass: Option<bool>,
    #[serde(default)]
    max_wirelength_ratio: Option<f64>,
    #[serde(default)]
    max_via_delta: Option<isize>,
    #[serde(default)]
    max_elapsed_ms: Option<f64>,
    #[serde(default)]
    max_heap_mib: Option<f64>,
    #[serde(default)]
    max_reference_plane_voids: Option<usize>,
    #[serde(default)]
    min_zone_fill_ratio: Option<f64>,
    #[serde(default)]
    max_close_parallel_run_mm: Option<f64>,
    #[serde(default)]
    max_signal_via_delta: Option<isize>,
    #[serde(default)]
    min_return_path_coverage_pct: Option<f64>,
    #[serde(default)]
    min_poured_net_stitching_vias: Option<usize>,
    #[serde(default)]
    max_intra_pair_skew_mm: Option<f64>,
    #[serde(default)]
    min_diff_pair_coupling_pct: Option<f64>,
    #[serde(default)]
    max_group_skew_mm: Option<f64>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawFixtureEntry {
    #[serde(default)]
    description: Option<String>,
    #[serde(default)]
    expect_pass: Option<bool>,
    #[serde(default)]
    max_wirelength_ratio: Option<f64>,
    #[serde(default)]
    max_via_delta: Option<isize>,
    #[serde(default)]
    max_elapsed_ms: Option<f64>,
    #[serde(default)]
    max_heap_mib: Option<f64>,
    #[serde(default)]
    max_drc_warnings: Option<usize>,
    #[serde(default)]
    max_under_target_wirelength_mm: Option<f64>,
    #[serde(default)]
    min_wide_net_compliance_pct: Option<f64>,
    #[serde(default)]
    max_reference_plane_voids: Option<usize>,
    #[serde(default)]
    min_zone_fill_ratio: Option<f64>,
    #[serde(default)]
    max_close_parallel_run_mm: Option<f64>,
    #[serde(default)]
    max_signal_via_delta: Option<isize>,
    #[serde(default)]
    min_return_path_coverage_pct: Option<f64>,
    #[serde(default)]
    min_poured_net_stitching_vias: Option<usize>,
    #[serde(default)]
    max_intra_pair_skew_mm: Option<f64>,
    #[serde(default)]
    min_diff_pair_coupling_pct: Option<f64>,
    #[serde(default)]
    max_group_skew_mm: Option<f64>,
    #[serde(default)]
    engines: BTreeMap<String, RawEngineFixtureOverride>,
    #[serde(default)]
    ignore_nets: Vec<String>,
    #[serde(default)]
    rules: Option<RawManifestRules>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawManifestNetRule {
    #[serde(default)]
    trace_width_mm: Option<f64>,
    #[serde(default)]
    min_trace_width_mm: Option<f64>,
    #[serde(default)]
    clearance_mm: Option<f64>,
    #[serde(default)]
    via_diameter_mm: Option<f64>,
    #[serde(default)]
    via_drill_mm: Option<f64>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawManifestRules {
    #[serde(default)]
    trace_width_mm: Option<f64>,
    #[serde(default)]
    clearance_mm: Option<f64>,
    #[serde(default)]
    via_diameter_mm: Option<f64>,
    #[serde(default)]
    via_drill_mm: Option<f64>,
    #[serde(default)]
    edge_clearance_mm: Option<f64>,
    #[serde(default)]
    min_trace_width_mm: Option<f64>,
    #[serde(default)]
    min_clearance_mm: Option<f64>,
    #[serde(default)]
    min_via_diameter_mm: Option<f64>,
    #[serde(default)]
    min_via_drill_mm: Option<f64>,
    #[serde(default)]
    min_via_annular_ring_mm: Option<f64>,
    #[serde(default)]
    min_hole_clearance_mm: Option<f64>,
    #[serde(default)]
    min_hole_to_hole_mm: Option<f64>,
    #[serde(default, alias = "allow_via_in_pad")]
    via_in_pad: Option<RawManifestViaInPad>,
    #[serde(default)]
    allow_blind_buried_vias: Option<bool>,
    #[serde(default)]
    allow_microvias: Option<bool>,
    #[serde(default)]
    min_microvia_diameter_mm: Option<f64>,
    #[serde(default)]
    min_microvia_drill_mm: Option<f64>,
    #[serde(default)]
    min_resolved_spokes: Option<u8>,
    #[serde(default)]
    use_height_for_length_calcs: Option<bool>,
    #[serde(default)]
    diff_pairs: Vec<RawManifestDiffPair>,
    #[serde(default)]
    ignore_diff_pairs: Vec<String>,
    #[serde(default)]
    length_rules: Vec<RawManifestLengthRule>,
    #[serde(default)]
    skew_rules: Vec<RawManifestSkewRule>,
    #[serde(default)]
    nets: BTreeMap<String, RawManifestNetRule>,
}

#[derive(Debug, Deserialize)]
struct RawManifestDiffPair {
    name: String,
    pos: String,
    neg: String,
    #[serde(default)]
    trace_width_mm: Option<f64>,
    #[serde(default)]
    coupled_gap_mm: Option<f64>,
    #[serde(default)]
    via_gap_mm: Option<f64>,
    #[serde(default)]
    gap_min_mm: Option<f64>,
    #[serde(default)]
    gap_max_mm: Option<f64>,
    #[serde(default)]
    max_uncoupled_mm: Option<f64>,
    #[serde(default)]
    severity: Option<String>,
}

#[derive(Debug, Deserialize)]
struct RawManifestLengthRule {
    name: String,
    #[serde(default)]
    nets: Vec<String>,
    #[serde(default)]
    layers: Option<Vec<String>>,
    #[serde(default)]
    min_mm: Option<f64>,
    #[serde(default)]
    opt_mm: Option<f64>,
    #[serde(default)]
    max_mm: Option<f64>,
    #[serde(default)]
    severity: Option<String>,
}

#[derive(Debug, Deserialize)]
struct RawManifestSkewRule {
    name: String,
    #[serde(default)]
    diff_pair: Option<String>,
    #[serde(default)]
    nets: Vec<String>,
    #[serde(default)]
    layers: Option<Vec<String>>,
    #[serde(default)]
    min_mm: Option<f64>,
    #[serde(default)]
    opt_mm: Option<f64>,
    #[serde(default)]
    max_mm: Option<f64>,
    #[serde(default)]
    severity: Option<String>,
}

fn parse_manifest_rule_severity(
    raw: Option<String>,
) -> Result<Option<pcb_core::RuleSeverity>, String> {
    let Some(s) = raw else {
        return Ok(None);
    };
    match s.trim().to_ascii_lowercase().as_str() {
        "error" => Ok(Some(pcb_core::RuleSeverity::Error)),
        "warning" => Ok(Some(pcb_core::RuleSeverity::Warning)),
        "ignore" | "exclusion" => Ok(Some(pcb_core::RuleSeverity::Ignore)),
        other => Err(format!(
            "unrecognized rule severity '{other}' (expected error|warning|ignore)"
        )),
    }
}

/// Accepts both new `ViaInPadPolicy` strings (`"disallow"`, `"thermal_pads_only"`,
/// `"allow_filled_and_capped"`, `"allow_all"`) and legacy booleans (`false` -> `Disallow`,
/// `true` -> `AllowAll`) in `manifest.json`.
#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum RawManifestViaInPad {
    Bool(bool),
    Policy(String),
}

impl RawManifestViaInPad {
    fn into_policy(self) -> Result<pcb_core::ViaInPadPolicy, String> {
        match self {
            Self::Bool(false) => Ok(pcb_core::ViaInPadPolicy::Disallow),
            Self::Bool(true) => Ok(pcb_core::ViaInPadPolicy::AllowAll),
            Self::Policy(s) => match s.trim().to_ascii_lowercase().as_str() {
                "disallow" => Ok(pcb_core::ViaInPadPolicy::Disallow),
                "thermal_pads_only" | "thermalpadsonly" => {
                    Ok(pcb_core::ViaInPadPolicy::ThermalPadsOnly)
                }
                "allow_filled_and_capped" | "allowfilledandcapped" => {
                    Ok(pcb_core::ViaInPadPolicy::AllowFilledAndCapped)
                }
                "allow_all" | "allowall" => Ok(pcb_core::ViaInPadPolicy::AllowAll),
                other => Err(format!(
                    "unrecognized via_in_pad policy '{other}' (expected disallow|thermal_pads_only|allow_filled_and_capped|allow_all or bool)"
                )),
            },
        }
    }
}

pub(crate) fn format_width_fidelity_summary(m: &RouteMetrics) -> String {
    if m.under_target_track_count == 0 && m.wide_net_target_compliance_pct.is_none() {
        return String::new();
    }
    match m.wide_net_target_compliance_pct {
        Some(pct) => format!(
            "  [under_target={:.2}mm ({}) wide_ok={pct:.1}%]",
            m.under_target_wirelength_mm, m.under_target_track_count
        ),
        None => format!(
            "  [under_target={:.2}mm ({})]",
            m.under_target_wirelength_mm, m.under_target_track_count
        ),
    }
}

pub(crate) fn format_emc_quality_summary(m: &RouteMetrics) -> String {
    let mut parts: Vec<String> = Vec::new();
    if m.reference_plane_voids > 0 {
        parts.push(format!("voids={}", m.reference_plane_voids));
    }
    if let Some(fill) = m.min_zone_fill_ratio {
        parts.push(format!("fill={:.1}%", fill * 100.0));
    }
    if m.close_parallel_run_mm > 0.0 {
        parts.push(format!("par={:.2}mm", m.close_parallel_run_mm));
    }
    if let Some(rp) = m.return_path_coverage_pct {
        parts.push(format!("rp={rp:.1}%"));
    }
    if let Some(st) = m.min_poured_net_stitching_vias {
        parts.push(format!("min_stitch={st}"));
    }
    if parts.is_empty() {
        String::new()
    } else {
        format!("  [emc {}]", parts.join(" "))
    }
}

pub(crate) fn format_diff_pair_quality_summary(m: &RouteMetrics) -> String {
    let mut parts: Vec<String> = Vec::new();
    if let Some(skew) = m.max_intra_pair_skew_mm {
        parts.push(format!("skew={skew:.3}mm"));
    }
    if let Some(coup) = m.min_diff_pair_coupling_pct {
        parts.push(format!("coup={coup:.1}%"));
    }
    if let Some(grp) = m.max_group_skew_mm {
        parts.push(format!("grp={grp:.3}mm"));
    }
    if parts.is_empty() {
        String::new()
    } else {
        format!("  [dp: {}]", parts.join(" "))
    }
}

fn load_manifest(dir: &Path) -> Result<FixtureManifest, String> {
    let manifest_path = dir.join("manifest.json");
    if !manifest_path.exists() {
        return Ok(FixtureManifest::default());
    }
    let src = fs::read_to_string(&manifest_path)
        .map_err(|e| format!("failed to read {}: {e}", manifest_path.display()))?;
    let raw: RawFixtureManifest = serde_json::from_str(&src)
        .map_err(|e| format!("failed to parse {}: {e}", manifest_path.display()))?;

    let default_expect_pass = raw.defaults.expect_pass;
    let default_max_heap_mib = raw.defaults.max_heap_mib;
    let default_max_drc_warnings = raw.defaults.max_drc_warnings;
    let default_max_under_target_wirelength_mm = raw.defaults.max_under_target_wirelength_mm;
    let default_min_wide_net_compliance_pct = raw.defaults.min_wide_net_compliance_pct;
    let default_max_reference_plane_voids = raw.defaults.max_reference_plane_voids;
    let default_min_zone_fill_ratio = raw.defaults.min_zone_fill_ratio;
    let default_max_close_parallel_run_mm = raw.defaults.max_close_parallel_run_mm;
    let default_max_signal_via_delta = raw.defaults.max_signal_via_delta;
    let default_min_return_path_coverage_pct = raw.defaults.min_return_path_coverage_pct;
    let default_min_poured_net_stitching_vias = raw.defaults.min_poured_net_stitching_vias;
    let default_max_intra_pair_skew_mm = raw.defaults.max_intra_pair_skew_mm;
    let default_min_diff_pair_coupling_pct = raw.defaults.min_diff_pair_coupling_pct;
    let default_max_group_skew_mm = raw.defaults.max_group_skew_mm;
    let mut entries = BTreeMap::new();
    for (key, val) in raw.fixtures {
        let engines = val
            .engines
            .into_iter()
            .map(|(engine_name, ov)| {
                (
                    engine_name,
                    EngineFixtureOverride {
                        expect_pass: ov.expect_pass,
                        max_wirelength_ratio: ov.max_wirelength_ratio,
                        max_via_delta: ov.max_via_delta,
                        max_elapsed_ms: ov.max_elapsed_ms,
                        max_heap_mib: ov.max_heap_mib,
                        max_reference_plane_voids: ov.max_reference_plane_voids,
                        min_zone_fill_ratio: ov.min_zone_fill_ratio,
                        max_close_parallel_run_mm: ov.max_close_parallel_run_mm,
                        max_signal_via_delta: ov.max_signal_via_delta,
                        min_return_path_coverage_pct: ov.min_return_path_coverage_pct,
                        min_poured_net_stitching_vias: ov.min_poured_net_stitching_vias,
                        max_intra_pair_skew_mm: ov.max_intra_pair_skew_mm,
                        min_diff_pair_coupling_pct: ov.min_diff_pair_coupling_pct,
                        max_group_skew_mm: ov.max_group_skew_mm,
                    },
                )
            })
            .collect();
        let mut exp = FixtureExpectation {
            description: val.description,
            expect_pass: val.expect_pass.unwrap_or(default_expect_pass),
            max_wirelength_ratio: val.max_wirelength_ratio,
            max_via_delta: val.max_via_delta,
            max_elapsed_ms: val.max_elapsed_ms,
            max_heap_mib: val.max_heap_mib.or(default_max_heap_mib),
            max_drc_warnings: val.max_drc_warnings.or(default_max_drc_warnings),
            max_under_target_wirelength_mm: val
                .max_under_target_wirelength_mm
                .or(default_max_under_target_wirelength_mm),
            min_wide_net_compliance_pct: val
                .min_wide_net_compliance_pct
                .or(default_min_wide_net_compliance_pct),
            max_reference_plane_voids: val
                .max_reference_plane_voids
                .or(default_max_reference_plane_voids),
            min_zone_fill_ratio: val.min_zone_fill_ratio.or(default_min_zone_fill_ratio),
            max_close_parallel_run_mm: val
                .max_close_parallel_run_mm
                .or(default_max_close_parallel_run_mm),
            max_signal_via_delta: val.max_signal_via_delta.or(default_max_signal_via_delta),
            min_return_path_coverage_pct: val
                .min_return_path_coverage_pct
                .or(default_min_return_path_coverage_pct),
            min_poured_net_stitching_vias: val
                .min_poured_net_stitching_vias
                .or(default_min_poured_net_stitching_vias),
            max_intra_pair_skew_mm: val
                .max_intra_pair_skew_mm
                .or(default_max_intra_pair_skew_mm),
            min_diff_pair_coupling_pct: val
                .min_diff_pair_coupling_pct
                .or(default_min_diff_pair_coupling_pct),
            max_group_skew_mm: val.max_group_skew_mm.or(default_max_group_skew_mm),
            engines,
            load_options: KicadLoadOptions {
                ignore_nets: val.ignore_nets,
                ..KicadLoadOptions::default()
            },
        };

        if let Some(rules_val) = val.rules {
            let via_in_pad = match rules_val.via_in_pad {
                Some(raw_vip) => Some(
                    raw_vip
                        .into_policy()
                        .map_err(|e| format!("invalid manifest rules for fixture '{key}': {e}"))?,
                ),
                None => None,
            };
            exp.load_options.rules_override = DesignRulesOverride {
                trace_width: rules_val.trace_width_mm.map(Nm::from_mm),
                clearance: rules_val.clearance_mm.map(Nm::from_mm),
                via_diameter: rules_val.via_diameter_mm.map(Nm::from_mm),
                via_drill: rules_val.via_drill_mm.map(Nm::from_mm),
                edge_clearance: rules_val.edge_clearance_mm.map(Nm::from_mm),
                min_trace_width: rules_val.min_trace_width_mm.map(Nm::from_mm),
                min_clearance: rules_val.min_clearance_mm.map(Nm::from_mm),
                min_via_diameter: rules_val.min_via_diameter_mm.map(Nm::from_mm),
                min_via_drill: rules_val.min_via_drill_mm.map(Nm::from_mm),
                min_via_annular_ring: rules_val.min_via_annular_ring_mm.map(Nm::from_mm),
                min_hole_clearance: rules_val.min_hole_clearance_mm.map(Nm::from_mm),
                min_hole_to_hole: rules_val.min_hole_to_hole_mm.map(Nm::from_mm),
                via_in_pad,
                allow_blind_buried_vias: rules_val.allow_blind_buried_vias,
                allow_microvias: rules_val.allow_microvias,
                min_microvia_diameter: rules_val.min_microvia_diameter_mm.map(Nm::from_mm),
                min_microvia_drill: rules_val.min_microvia_drill_mm.map(Nm::from_mm),
                min_resolved_spokes: rules_val.min_resolved_spokes,
                use_height_for_length_calcs: rules_val.use_height_for_length_calcs,
                diff_pairs: rules_val
                    .diff_pairs
                    .into_iter()
                    .map(|dp| {
                        Ok(DiffPairOverride {
                            name: dp.name,
                            pos: dp.pos,
                            neg: dp.neg,
                            trace_width: dp.trace_width_mm.map(Nm::from_mm),
                            coupled_gap: dp.coupled_gap_mm.map(Nm::from_mm),
                            via_gap: dp.via_gap_mm.map(Nm::from_mm),
                            gap_min: dp.gap_min_mm.map(Nm::from_mm),
                            gap_max: dp.gap_max_mm.map(Nm::from_mm),
                            max_uncoupled: dp.max_uncoupled_mm.map(Nm::from_mm),
                            severity: parse_manifest_rule_severity(dp.severity)?,
                        })
                    })
                    .collect::<Result<Vec<_>, String>>()
                    .map_err(|e| format!("invalid manifest rules for fixture '{key}': {e}"))?,
                ignore_diff_pairs: rules_val.ignore_diff_pairs,
                length_rules: rules_val
                    .length_rules
                    .into_iter()
                    .map(|lr| {
                        Ok(LengthRuleOverride {
                            name: lr.name,
                            nets: lr.nets,
                            layers: lr.layers,
                            min: lr.min_mm.map(Nm::from_mm),
                            opt: lr.opt_mm.map(Nm::from_mm),
                            max: lr.max_mm.map(Nm::from_mm),
                            severity: parse_manifest_rule_severity(lr.severity)?,
                        })
                    })
                    .collect::<Result<Vec<_>, String>>()
                    .map_err(|e| format!("invalid manifest rules for fixture '{key}': {e}"))?,
                skew_rules: rules_val
                    .skew_rules
                    .into_iter()
                    .map(|sr| {
                        Ok(SkewRuleOverride {
                            name: sr.name,
                            diff_pair: sr.diff_pair,
                            nets: sr.nets,
                            layers: sr.layers,
                            min: sr.min_mm.map(Nm::from_mm),
                            opt: sr.opt_mm.map(Nm::from_mm),
                            max: sr.max_mm.map(Nm::from_mm),
                            severity: parse_manifest_rule_severity(sr.severity)?,
                        })
                    })
                    .collect::<Result<Vec<_>, String>>()
                    .map_err(|e| format!("invalid manifest rules for fixture '{key}': {e}"))?,
                nets: rules_val
                    .nets
                    .into_iter()
                    .map(|(net_name, net_rule)| {
                        (
                            net_name,
                            NetRuleOverride {
                                trace_width: net_rule.trace_width_mm.map(Nm::from_mm),
                                min_trace_width: net_rule.min_trace_width_mm.map(Nm::from_mm),
                                clearance: net_rule.clearance_mm.map(Nm::from_mm),
                                via_diameter: net_rule.via_diameter_mm.map(Nm::from_mm),
                                via_drill: net_rule.via_drill_mm.map(Nm::from_mm),
                            },
                        )
                    })
                    .collect(),
            };
        }

        entries.insert(key, exp);
    }

    Ok(FixtureManifest {
        default_expect_pass,
        default_max_heap_mib,
        default_max_drc_warnings,
        default_max_under_target_wirelength_mm,
        default_min_wide_net_compliance_pct,
        default_max_reference_plane_voids,
        default_min_zone_fill_ratio,
        default_max_close_parallel_run_mm,
        default_max_signal_via_delta,
        default_min_return_path_coverage_pct,
        default_min_poured_net_stitching_vias,
        default_max_intra_pair_skew_mm,
        default_min_diff_pair_coupling_pct,
        default_max_group_skew_mm,
        entries,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn list_manifest_fixtures_requires_manifest_and_sorts_by_id() {
        let empty = tempfile::TempDir::new().unwrap();
        let err = list_manifest_fixtures(empty.path())
            .expect_err("missing manifest.json must return Err");
        assert!(err.contains("manifest.json"), "unexpected error: {err}");

        let dir = default_fixtures_dir();
        let list = list_manifest_fixtures(&dir).expect("workspace manifest loads");
        assert!(!list.is_empty());
        assert!(list.windows(2).all(|w| w[0].id <= w[1].id));
        assert!(list.iter().any(|f| f.id == "sample_breakout"));
    }

    #[test]
    fn load_fixture_board_loads_board_and_reference_without_drc() {
        let dir = default_fixtures_dir();
        let (board, reference) =
            load_fixture_board(&dir, "sample_breakout").expect("sample_breakout loads");
        assert!(!board.pads.is_empty());
        assert!(!reference.tracks.is_empty() || !reference.zones.is_empty());

        let err = load_fixture_board(&dir, "definitely_nonexistent_fixture")
            .expect_err("unknown fixture ID must return Err");
        assert!(err.contains("definitely_nonexistent_fixture"));
    }

    #[test]
    fn resolve_fixtures_dir_ignores_empty_and_whitespace_env_values() {
        let fallback = resolve_fixtures_dir(None);
        assert_eq!(
            resolve_fixtures_dir(Some(std::ffi::OsStr::new(""))),
            fallback
        );
        assert_eq!(
            resolve_fixtures_dir(Some(std::ffi::OsStr::new("   "))),
            fallback
        );
        assert_eq!(
            resolve_fixtures_dir(Some(std::ffi::OsStr::new("/tmp/custom-fixtures"))),
            PathBuf::from("/tmp/custom-fixtures")
        );
    }

    #[test]
    fn manifest_denies_unknown_fields_and_requires_integer_max_via_delta() {
        let tmp = tempfile::TempDir::new().unwrap();
        let manifest_path = tmp.path().join("manifest.json");

        // Every Raw* manifest struct rejects unknown fields.
        let bad_manifests = [
            (r#"{ "bogus_top": true }"#, "bogus_top"),
            (r#"{ "defaults": { "bogus_default": 1 } }"#, "bogus_default"),
            (
                r#"{ "fixtures": { "fx": { "bogus_entry": 1 } } }"#,
                "bogus_entry",
            ),
            (
                r#"{ "fixtures": { "fx": { "engines": { "grid": { "bogus_engine": 1 } } } } }"#,
                "bogus_engine",
            ),
            (
                r#"{ "fixtures": { "fx": { "rules": { "bogus_rule": 0.2 } } } }"#,
                "bogus_rule",
            ),
            (
                r#"{ "fixtures": { "fx": { "rules": { "nets": { "GND": { "bogus_net": 0.2 } } } } } }"#,
                "bogus_net",
            ),
        ];
        for (json, field) in bad_manifests {
            fs::write(&manifest_path, json).unwrap();
            let err = load_manifest(tmp.path())
                .err()
                .expect("unknown field must fail manifest deserialization");
            assert!(
                err.contains(field),
                "expected error mentioning {field:?}, got: {err}"
            );
        }

        // Non-integer max_via_delta is rejected in both fixture entries and engine overrides.
        for json in [
            r#"{ "fixtures": { "fx": { "max_via_delta": 1.5 } } }"#,
            r#"{ "fixtures": { "fx": { "engines": { "grid": { "max_via_delta": -2.25 } } } } }"#,
        ] {
            fs::write(&manifest_path, json).unwrap();
            assert!(
                load_manifest(tmp.path()).is_err(),
                "floating-point max_via_delta must be rejected: {json}"
            );
        }

        // Signed integer max_via_delta parses cleanly.
        fs::write(
            &manifest_path,
            r#"{
              "fixtures": {
                "fx": {
                  "max_via_delta": -400,
                  "engines": {
                    "grid-pathfinder": { "max_via_delta": 3 },
                    "shape-pathfinder": { "max_via_delta": 0 }
                  }
                }
              }
            }"#,
        )
        .unwrap();
        let manifest = load_manifest(tmp.path()).expect("integer max_via_delta parses");
        let fx = manifest.entries.get("fx").unwrap();
        assert_eq!(fx.max_via_delta, Some(-400));
        assert_eq!(fx.for_engine("grid-pathfinder").max_via_delta, Some(3));
        assert_eq!(fx.for_engine("shape-pathfinder").max_via_delta, Some(0));
    }

    #[test]
    fn synthetic_fixture_loader_discovers_and_stays_isolated_from_manifest() {
        let synthetic_dir = default_synthetic_fixtures_dir();
        let discovered = discover_synthetic_kicad_fixtures(&synthetic_dir)
            .expect("workspace synthetic fixtures should discover");
        assert!(
            discovered.iter().any(|p| p.name == "roundtrip_sch_parity"),
            "roundtrip_sch_parity must be discovered in {}",
            synthetic_dir.display()
        );

        let fx = load_synthetic_kicad_fixture(&synthetic_dir, "roundtrip_sch_parity")
            .expect("roundtrip_sch_parity should load");
        assert_eq!(fx.name, "roundtrip_sch_parity");
        assert!(fx.pro_path.is_some(), "expected sibling .kicad_pro");
        assert!(fx.sch_path.is_some(), "expected sibling .kicad_sch");
        assert!(
            fx.reference_drc.is_clean(),
            "roundtrip_sch_parity reference must pass pcb-drc cleanly: {:?}",
            fx.reference_drc.violations
        );

        // Synthetic fixtures must NOT leak into the real-board benchmark manifest or loader.
        let real_dir = default_fixtures_dir();
        let manifest_list = list_manifest_fixtures(&real_dir).expect("manifest loads");
        assert!(
            !manifest_list.iter().any(|f| f.id == "roundtrip_sch_parity"),
            "synthetic fixture must not appear in real-board manifest listing"
        );
        let real_pcbs = discover_pcb_files(&real_dir).expect("real pcb discovery");
        assert!(
            !real_pcbs
                .iter()
                .any(|(_, _, _, id)| id == "roundtrip_sch_parity"),
            "synthetic fixture must not be discovered by top-level real-board scanner"
        );

        // Fail-closed checks.
        let tmp = tempfile::tempdir().unwrap();
        assert!(discover_synthetic_kicad_fixtures(&tmp.path().join("missing")).is_err());
        assert!(discover_synthetic_kicad_fixtures(tmp.path()).is_err());
        fs::create_dir_all(tmp.path().join("empty_fx")).unwrap();
        assert!(discover_synthetic_kicad_fixtures(tmp.path()).is_err());
        assert!(load_synthetic_kicad_fixture(&synthetic_dir, "").is_err());
        assert!(load_synthetic_kicad_fixture(&synthetic_dir, "does_not_exist").is_err());
    }

    #[test]
    fn manifest_deserializes_via_in_pad_policy_strings_and_legacy_booleans() {
        let tmp = tempfile::tempdir().unwrap();
        fs::write(
            tmp.path().join("manifest.json"),
            r#"{
              "defaults": { "expect_pass": false },
              "fixtures": {
                "legacy_false": { "rules": { "allow_via_in_pad": false } },
                "legacy_true": { "rules": { "allow_via_in_pad": true } },
                "bool_on_new_key": { "rules": { "via_in_pad": false } },
                "str_disallow": { "rules": { "via_in_pad": "disallow" } },
                "str_thermal": { "rules": { "via_in_pad": "thermal_pads_only" } },
                "str_fc": { "rules": { "via_in_pad": "allow_filled_and_capped" } },
                "str_all": { "rules": { "via_in_pad": "AllowAll" } }
              }
            }"#,
        )
        .unwrap();
        let manifest = load_manifest(tmp.path()).expect("manifest parses");
        assert_eq!(
            manifest.entries["legacy_false"]
                .load_options
                .rules_override
                .via_in_pad,
            Some(pcb_core::ViaInPadPolicy::Disallow)
        );
        assert_eq!(
            manifest.entries["legacy_true"]
                .load_options
                .rules_override
                .via_in_pad,
            Some(pcb_core::ViaInPadPolicy::AllowAll)
        );
        assert_eq!(
            manifest.entries["bool_on_new_key"]
                .load_options
                .rules_override
                .via_in_pad,
            Some(pcb_core::ViaInPadPolicy::Disallow)
        );
        assert_eq!(
            manifest.entries["str_disallow"]
                .load_options
                .rules_override
                .via_in_pad,
            Some(pcb_core::ViaInPadPolicy::Disallow)
        );
        assert_eq!(
            manifest.entries["str_thermal"]
                .load_options
                .rules_override
                .via_in_pad,
            Some(pcb_core::ViaInPadPolicy::ThermalPadsOnly)
        );
        assert_eq!(
            manifest.entries["str_fc"]
                .load_options
                .rules_override
                .via_in_pad,
            Some(pcb_core::ViaInPadPolicy::AllowFilledAndCapped)
        );
        assert_eq!(
            manifest.entries["str_all"]
                .load_options
                .rules_override
                .via_in_pad,
            Some(pcb_core::ViaInPadPolicy::AllowAll)
        );

        // Invalid string fails closed.
        fs::write(
            tmp.path().join("manifest.json"),
            r#"{ "fixtures": { "bad": { "rules": { "via_in_pad": "bogus" } } } }"#,
        )
        .unwrap();
        assert!(load_manifest(tmp.path()).is_err());
    }

    #[test]
    fn manifest_emc_gates_inherit_override_and_parse_strictly() {
        let tmp = tempfile::tempdir().unwrap();
        let manifest_path = tmp.path().join("manifest.json");

        // Floating-point max_signal_via_delta must be rejected in defaults, fixture, and engine override.
        for json in [
            r#"{ "defaults": { "max_signal_via_delta": 1.5 } }"#,
            r#"{ "fixtures": { "fx": { "max_signal_via_delta": -2.5 } } }"#,
            r#"{ "fixtures": { "fx": { "engines": { "grid": { "max_signal_via_delta": 0.25 } } } } }"#,
        ] {
            fs::write(&manifest_path, json).unwrap();
            assert!(
                load_manifest(tmp.path()).is_err(),
                "non-integer max_signal_via_delta must be rejected: {json}"
            );
        }

        // Defaults -> fixture -> engine override layering for all 6 new optional gate fields.
        fs::write(
            &manifest_path,
            r#"{
              "defaults": {
                "max_reference_plane_voids": 5,
                "min_zone_fill_ratio": 0.50,
                "max_close_parallel_run_mm": 12.0,
                "max_signal_via_delta": 4,
                "min_return_path_coverage_pct": 80.0,
                "min_poured_net_stitching_vias": 2
              },
              "fixtures": {
                "inh": {},
                "ovr": {
                  "max_reference_plane_voids": 2,
                  "min_zone_fill_ratio": 0.70,
                  "max_close_parallel_run_mm": 6.5,
                  "max_signal_via_delta": -1,
                  "min_return_path_coverage_pct": 95.0,
                  "min_poured_net_stitching_vias": 6,
                  "engines": {
                    "shape-pathfinder": {
                      "max_reference_plane_voids": 0,
                      "min_zone_fill_ratio": 0.85,
                      "max_close_parallel_run_mm": 2.0,
                      "max_signal_via_delta": -3,
                      "min_return_path_coverage_pct": 100.0,
                      "min_poured_net_stitching_vias": 10
                    }
                  }
                }
              }
            }"#,
        )
        .unwrap();

        let manifest = load_manifest(tmp.path()).expect("manifest parses");
        let inh = &manifest.entries["inh"];
        assert_eq!(inh.max_reference_plane_voids, Some(5));
        assert_eq!(inh.min_zone_fill_ratio, Some(0.50));
        assert_eq!(inh.max_close_parallel_run_mm, Some(12.0));
        assert_eq!(inh.max_signal_via_delta, Some(4));
        assert_eq!(inh.min_return_path_coverage_pct, Some(80.0));
        assert_eq!(inh.min_poured_net_stitching_vias, Some(2));

        let ovr = &manifest.entries["ovr"];
        assert_eq!(ovr.max_reference_plane_voids, Some(2));
        assert_eq!(ovr.min_zone_fill_ratio, Some(0.70));
        assert_eq!(ovr.max_close_parallel_run_mm, Some(6.5));
        assert_eq!(ovr.max_signal_via_delta, Some(-1));
        assert_eq!(ovr.min_return_path_coverage_pct, Some(95.0));
        assert_eq!(ovr.min_poured_net_stitching_vias, Some(6));

        let shape = ovr.for_engine("shape-pathfinder");
        assert_eq!(shape.max_reference_plane_voids, Some(0));
        assert_eq!(shape.min_zone_fill_ratio, Some(0.85));
        assert_eq!(shape.max_close_parallel_run_mm, Some(2.0));
        assert_eq!(shape.max_signal_via_delta, Some(-3));
        assert_eq!(shape.min_return_path_coverage_pct, Some(100.0));
        assert_eq!(shape.min_poured_net_stitching_vias, Some(10));
    }

    #[test]
    fn run_kicad_fixture_enforces_emc_gates_and_formats_summary_tokens() {
        use pcb_core::{
            FilledPolygon, FilledZone, FilledZoneKind, LayerId, LayerRole, Point, Polygon, Rect,
            RouteError, Track, Via, ZoneOutline,
        };

        struct FixedRouter {
            sol: RoutingSolution,
        }
        impl Router for FixedRouter {
            fn name(&self) -> &str {
                "fixed-emc-router"
            }
            fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
                Ok(RouteOutput {
                    solution: self.sol.clone(),
                    stats: RouteStats::default(),
                    debug: Default::default(),
                })
            }
        }

        let rect_poly = |x0: f64, y0: f64, x1: f64, y1: f64| {
            Polygon::new(vec![
                Point::mm(x0, y0),
                Point::mm(x1, y0),
                Point::mm(x1, y1),
                Point::mm(x0, y1),
            ])
        };

        let mut b = Board::builder("emc_gate_fx", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
        let gnd = b.add_net("GND");
        let n1 = b.add_net("SIG1");
        let n2 = b.add_net("SIG2");
        let mut board = b.build();
        board.layers[1].role = LayerRole::Power;
        board.layers[2].role = LayerRole::Power;
        board.rules.clearance = Nm::from_mm(0.20);
        board.rules.min_clearance = Some(Nm::from_mm(0.20));
        let in1 = board.layers[1].id;
        let in2 = board.layers[2].id;
        let bot = board.layers[3].id;
        board.zones.push(ZoneOutline::new(
            gnd,
            in1,
            rect_poly(1.0, 1.0, 29.0, 19.0),
            Nm::from_mm(0.2),
        ));
        board.zones.push(ZoneOutline::new(
            gnd,
            in2,
            rect_poly(1.0, 1.0, 29.0, 19.0),
            Nm::from_mm(0.2),
        ));

        // Solution:
        // - In1.Cu pour covers left half (1..15) with a 2mm void under (4..12) on F.Cu? Even simpler:
        //   In1.Cu pour covers (1..29, 1..9) (fill ratio < 0.50), so tracks at y=15 have ReferencePlaneVoid > 0.
        // - In2.Cu pour covers (1..29, 1..19) (100% fill).
        // - Close parallel tracks n1 & n2 on F.Cu for 6.0 mm (close_parallel_run_mm == 6.0).
        // - Signal Through-Via for n1 transitioning F.Cu -> B.Cu at (10, 5) over In1/In2 pours with
        //   zero GND stitching vias -> return_path_coverage_pct == Some(0.0), min_poured_net_stitching_vias == Some(0),
        //   signal_via_count == 1 (ref has 0 -> signal_via_delta == +1).
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 15.0),
                    end: Point::mm(10.0, 15.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 15.42),
                    end: Point::mm(10.0, 15.42),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(6.0, 5.0),
                    end: Point::mm(10.0, 5.0),
                    width: Nm::from_mm(0.20),
                },
                Track {
                    net: n1,
                    layer: bot,
                    start: Point::mm(10.0, 5.0),
                    end: Point::mm(14.0, 5.0),
                    width: Nm::from_mm(0.20),
                },
            ],
            vias: vec![Via::standard(
                n1,
                Point::mm(10.0, 5.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                LayerId::TOP,
                bot,
            )],
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: in1,
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 29.0, 9.0))],
                },
                FilledZone {
                    net: gnd,
                    layer: in2,
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(rect_poly(1.0, 1.0, 29.0, 19.0))],
                },
            ],
        };

        let reference = RoutingSolution::default();
        let reference_drc = check_drc(&board, &reference);
        let mut fixture = KicadFixture {
            id: "emc_gate_fx".into(),
            path: PathBuf::from("emc_gate_fx.kicad_pcb"),
            description: "synthetic emc gate test".into(),
            board,
            reference,
            reference_drc,
            reference_drc_elapsed_ms: 0.1,
            metadata: KicadMetadata {
                format_version: None,
                generator: None,
                rule_source: pcb_io::RuleSource::Default,
                footprints_count: 0,
                segments_count: 0,
                arcs_count: 0,
                vias_count: 0,
                copper_zones_count: 0,
                filled_polygons_count: 0,
                keepouts_count: 0,
                edge_cuts_loops: 0,
                original_origin_mm: (0.0, 0.0),
                coord_transform: pcb_io::KicadCoordTransform::default(),
                layer_names: BTreeMap::new(),
                net_encoding: pcb_io::KicadNetEncoding::ByName,
                uuid_style: pcb_io::KicadUuidStyle::Uuid,
            },
            expectation: FixtureExpectation {
                expect_pass: true,
                max_reference_plane_voids: Some(0),
                min_zone_fill_ratio: Some(0.80),
                max_close_parallel_run_mm: Some(2.0),
                max_signal_via_delta: Some(0),
                min_return_path_coverage_pct: Some(50.0),
                min_poured_net_stitching_vias: Some(1),
                ..Default::default()
            },
            warnings: vec![],
        };

        let router = FixedRouter { sol };
        let cfg = HarnessConfig {
            output_dir: None,
            svg_options: Default::default(),
            write_reference_svgs: false,
            jobs: std::num::NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        };
        let outcome = run_kicad_fixture(&router, &fixture, &cfg);
        assert_eq!(outcome.comparison.ref_signal_vias, 0);
        assert_eq!(outcome.comparison.signal_via_delta, 1);
        assert_eq!(
            outcome.budget_violations.len(),
            6,
            "expected all 6 EMC gates to fire: {:?}",
            outcome.budget_violations
        );
        assert!(
            outcome
                .budget_violations
                .iter()
                .any(|v| v.contains("reference plane voids"))
        );
        assert!(
            outcome
                .budget_violations
                .iter()
                .any(|v| v.contains("min zone fill ratio"))
        );
        assert!(
            outcome
                .budget_violations
                .iter()
                .any(|v| v.contains("close parallel run"))
        );
        assert!(
            outcome
                .budget_violations
                .iter()
                .any(|v| v.contains("signal via delta"))
        );
        assert!(
            outcome
                .budget_violations
                .iter()
                .any(|v| v.contains("return-path coverage"))
        );
        assert!(
            outcome
                .budget_violations
                .iter()
                .any(|v| v.contains("min poured-net stitching vias"))
        );

        let summary = FixtureSuiteReport {
            router_name: "fixed-emc-router".into(),
            outcomes: vec![outcome],
        }
        .summary_table(false);
        assert!(
            summary.contains("[emc "),
            "expected [emc ...] token in summary:\n{summary}"
        );
        assert!(
            summary.contains("voids="),
            "expected voids= token:\n{summary}"
        );
        assert!(
            summary.contains("fill="),
            "expected fill= token:\n{summary}"
        );
        assert!(summary.contains("par="), "expected par= token:\n{summary}");
        assert!(summary.contains("rp="), "expected rp= token:\n{summary}");
        assert!(
            summary.contains("min_stitch="),
            "expected min_stitch= token:\n{summary}"
        );

        // Relaxing all 6 thresholds to match actuals must clear all budget violations.
        fixture.expectation.max_reference_plane_voids = Some(10);
        fixture.expectation.min_zone_fill_ratio = Some(0.10);
        fixture.expectation.max_close_parallel_run_mm = Some(10.0);
        fixture.expectation.max_signal_via_delta = Some(1);
        fixture.expectation.min_return_path_coverage_pct = Some(0.0);
        fixture.expectation.min_poured_net_stitching_vias = Some(0);
        let outcome_ok = run_kicad_fixture(&router, &fixture, &cfg);
        assert!(
            outcome_ok.budget_violations.is_empty(),
            "expected zero budget violations when thresholds are met: {:?}",
            outcome_ok.budget_violations
        );
    }

    #[test]
    fn manifest_deserializes_diff_pair_overrides_and_export_copies_sibling_dru() {
        let dir = tempfile::TempDir::new().unwrap();
        let pcb_path = dir.path().join("dp_board.kicad_pcb");
        let pro_path = dir.path().join("dp_board.kicad_pro");
        let dru_path = dir.path().join("dp_board.kicad_dru");
        let manifest_path = dir.path().join("manifest.json");

        let pcb = r#"(kicad_pcb (version 20260206) (generator "pcbnew")
          (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (footprint "Test:FP" (at 5 5) (property "Reference" "U1")
            (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net "A_P"))
            (pad "2" smd circle (at 2 0) (size 1 1) (layers "F.Cu") (net "A_N"))
            (pad "3" smd circle (at 4 0) (size 1 1) (layers "F.Cu") (net "USB1"))
            (pad "4" smd circle (at 6 0) (size 1 1) (layers "F.Cu") (net "USB2"))
          )
        )"#;
        fs::write(&pcb_path, pcb).unwrap();
        fs::write(&pro_path, r#"{"board":{"design_settings":{"rules":{}}}}"#).unwrap();
        fs::write(&dru_path, "(version 1)\n").unwrap();
        fs::write(
            &manifest_path,
            r#"{
              "fixtures": {
                "dp_board": {
                  "rules": {
                    "use_height_for_length_calcs": false,
                    "ignore_diff_pairs": ["A_"],
                    "diff_pairs": [{
                      "name": "USB_CONN",
                      "pos": "USB1",
                      "neg": "USB2",
                      "trace_width_mm": 0.2,
                      "coupled_gap_mm": 0.15,
                      "gap_min_mm": 0.12,
                      "gap_max_mm": 0.25,
                      "max_uncoupled_mm": 2.0,
                      "severity": "warning"
                    }],
                    "length_rules": [{
                      "name": "USB_LEN",
                      "nets": ["USB1", "USB2"],
                      "min_mm": 10.0,
                      "max_mm": 20.0
                    }],
                    "skew_rules": [{
                      "name": "USB_SKEW",
                      "diff_pair": "USB_CONN",
                      "max_mm": 0.1
                    }]
                  }
                }
              }
            }"#,
        )
        .unwrap();

        let fixtures = load_kicad_fixtures(dir.path()).expect("load fixtures");
        assert_eq!(fixtures.len(), 1);
        let fx = &fixtures[0];
        assert!(!fx.board.rules.use_height_for_length_calcs);
        assert_eq!(fx.board.diff_pairs.len(), 1);
        assert_eq!(fx.board.diff_pairs[0].name, "USB_CONN");
        assert_eq!(fx.board.length_rules.len(), 1);
        assert_eq!(fx.board.skew_rules.len(), 1);

        let export_dir = tempfile::TempDir::new().unwrap();
        let out_pcb = try_write_kicad_export(
            fx,
            "test-router",
            &RoutingSolution::default(),
            export_dir.path(),
            &KicadExportOptions::default(),
        )
        .expect("export with sibling pro and dru");
        assert!(out_pcb.is_file());
        assert!(out_pcb.with_extension("kicad_pro").is_file());
        assert!(out_pcb.with_extension("kicad_dru").is_file());
        assert_eq!(
            fs::read_to_string(out_pcb.with_extension("kicad_dru")).unwrap(),
            "(version 1)\n"
        );
    }

    #[test]
    fn summary_tables_emit_conditional_diff_pair_suffix_and_omit_when_none() {
        let mut drc_empty = DrcReport::default();
        drc_empty.metrics.routed_nets = 2;
        drc_empty.metrics.total_nets = 2;

        let mut drc_full = drc_empty.clone();
        drc_full.metrics.max_intra_pair_skew_mm = Some(0.0124);
        drc_full.metrics.min_diff_pair_coupling_pct = Some(98.54);
        drc_full.metrics.max_group_skew_mm = Some(0.0456);

        let mut drc_partial = drc_empty.clone();
        drc_partial.metrics.max_intra_pair_skew_mm = Some(0.005);

        let make_fx_outcome = |id: &str, drc: DrcReport| FixtureOutcome {
            fixture_id: id.into(),
            description: "desc".into(),
            router_name: "test-router".into(),
            comparison: ReferenceComparison::compute(&DrcReport::default(), &drc, 0),
            drc,
            drc_elapsed_ms: 0.5,
            reference_drc_elapsed_ms: 0.2,
            stats: RouteStats::default(),
            expect_pass: true,
            budget_violations: Vec::new(),
            svg_path: None,
            reference_svg_path: None,
            kicad_export_path: None,
            error: None,
        };

        let fx_report = FixtureSuiteReport {
            router_name: "test-router".into(),
            outcomes: vec![
                make_fx_outcome("plain_board", drc_empty.clone()),
                make_fx_outcome("dp_full", drc_full.clone()),
                make_fx_outcome("dp_partial", drc_partial.clone()),
            ],
        };
        let fx_table = fx_report.summary_table(false);
        let plain_line = fx_table
            .lines()
            .find(|l| l.contains("plain_board"))
            .expect("plain_board line");
        assert!(
            !plain_line.contains("[dp:"),
            "non-diff-pair fixture must omit [dp: ...] suffix: {plain_line}"
        );
        let full_line = fx_table
            .lines()
            .find(|l| l.contains("dp_full"))
            .expect("dp_full line");
        assert!(
            full_line.contains("[dp: skew=0.012mm coup=98.5% grp=0.046mm]"),
            "expected full diff-pair suffix: {full_line}"
        );
        let partial_line = fx_table
            .lines()
            .find(|l| l.contains("dp_partial"))
            .expect("dp_partial line");
        assert!(
            partial_line.contains("[dp: skew=0.005mm]"),
            "expected partial diff-pair suffix: {partial_line}"
        );

        let make_sc_outcome = |id: &str, drc: DrcReport| crate::ScenarioOutcome {
            scenario_id: id.into(),
            description: "desc".into(),
            router_name: "test-router".into(),
            drc,
            drc_elapsed_ms: 0.5,
            stats: RouteStats::default(),
            svg_path: None,
            error: None,
        };
        let sc_report = crate::SuiteReport {
            router_name: "test-router".into(),
            outcomes: vec![
                make_sc_outcome("sc_plain", drc_empty),
                make_sc_outcome("sc_full", drc_full),
            ],
            gallery_path: None,
        };
        let sc_table = sc_report.summary_table();
        let sc_plain = sc_table
            .lines()
            .find(|l| l.contains("sc_plain"))
            .expect("sc_plain line");
        assert!(
            !sc_plain.contains("[dp:"),
            "non-diff-pair scenario must omit [dp: ...] suffix: {sc_plain}"
        );
        let sc_full = sc_table
            .lines()
            .find(|l| l.contains("sc_full"))
            .expect("sc_full line");
        assert!(
            sc_full.contains("[dp: skew=0.012mm coup=98.5% grp=0.046mm]"),
            "expected full diff-pair suffix on scenario table: {sc_full}"
        );
    }
}
