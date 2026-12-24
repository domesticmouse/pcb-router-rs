use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use pcb_core::{Board, Nm, RouteOutput, RouteStats, Router, RoutingSolution};
use pcb_drc::{DrcReport, check_drc};
use pcb_io::{
    DesignRulesOverride, JsonValue, KicadLoadOptions, KicadMetadata, load_kicad_pcb_file,
    parse_json,
};
use pcb_svg::render_svg;

use crate::{HarnessConfig, sanitize_path_segment};

/// Per-fixture expectations and load configuration (optionally read from `manifest.json`).
#[derive(Clone, Debug, Default)]
pub struct FixtureExpectation {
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
    /// Options passed to `pcb_io::load_kicad_pcb_file`.
    pub load_options: KicadLoadOptions,
}

/// A `.kicad_pcb` fixture loaded from disk together with its existing routed copper
/// evaluated through `pcb-drc` as a reference baseline.
#[derive(Clone, Debug)]
pub struct KicadFixture {
    pub id: String,
    pub path: PathBuf,
    pub description: String,
    pub board: Board,
    pub reference: RoutingSolution,
    pub reference_drc: DrcReport,
    pub metadata: KicadMetadata,
    pub expectation: FixtureExpectation,
    pub warnings: Vec<String>,
}

/// Quantitative quality comparison between a router's solution and the fixture's
/// existing KiCad routing.
#[derive(Clone, Debug, PartialEq)]
pub struct ReferenceComparison {
    pub ref_passed: bool,
    pub ref_wirelength_mm: f64,
    pub ref_tracks: usize,
    pub ref_vias: usize,
    pub ref_zones: usize,
    pub ref_drc_violations: usize,
    pub ref_routed_nets: usize,
    pub ref_total_nets: usize,
    /// `router_wirelength_mm - ref_wirelength_mm` (negative means shorter than reference).
    pub wirelength_delta_mm: f64,
    /// `router_wirelength_mm / ref_wirelength_mm` when `ref_wirelength_mm > 0`.
    pub wirelength_ratio: Option<f64>,
    /// `router_vias - ref_vias` (negative means fewer vias than reference).
    pub via_delta: isize,
    /// `router_tracks - ref_tracks`.
    pub track_delta: isize,
    /// `router_drc - ref_drc`.
    pub drc_delta: isize,
}

impl ReferenceComparison {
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
            ref_zones,
            ref_drc_violations: reference_drc.violations.len(),
            ref_routed_nets: reference_drc.metrics.routed_nets,
            ref_total_nets: reference_drc.metrics.total_nets,
            wirelength_delta_mm: cur_len - ref_len,
            wirelength_ratio,
            via_delta: router_drc.metrics.via_count as isize
                - reference_drc.metrics.via_count as isize,
            track_delta: router_drc.metrics.track_count as isize
                - reference_drc.metrics.track_count as isize,
            drc_delta: router_drc.violations.len() as isize
                - reference_drc.violations.len() as isize,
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
    pub fixture_id: String,
    pub description: String,
    pub router_name: String,
    pub drc: DrcReport,
    pub stats: RouteStats,
    pub comparison: ReferenceComparison,
    pub expect_pass: bool,
    pub budget_violations: Vec<String>,
    pub svg_path: Option<PathBuf>,
    /// Path to the reference KiCad routing SVG written during this run, or `None` when
    /// `cfg.output_dir` is `None` or `cfg.write_reference_svgs` is `false`.
    pub reference_svg_path: Option<PathBuf>,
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
    pub router_name: String,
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
            let _ = writeln!(
                out,
                "  [{st:<5}] {:<22} nets={}/{}  len={:7.2}mm (ref {:7.2}mm, {:>6})  vias={:<3} (ref {:<3}, {:>3})  drc={:<3} (ref {:<2} {ref_status})  {:.2}ms",
                o.fixture_id,
                o.drc.metrics.routed_nets,
                o.drc.metrics.total_nets,
                o.drc.metrics.total_wirelength_mm,
                o.comparison.ref_wirelength_mm,
                pct,
                o.drc.metrics.via_count,
                o.comparison.ref_vias,
                vdelta,
                o.drc.violations.len(),
                o.comparison.ref_drc_violations,
                o.stats.elapsed_ms,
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
        let total_vdelta: isize = self.outcomes.iter().map(|o| o.comparison.via_delta).sum();
        let avg_ratio = self
            .avg_wirelength_ratio()
            .map(|r| format!("{:.2}x ({:+.1}%)", r, (r - 1.0) * 100.0))
            .unwrap_or_else(|| "n/a".into());
        let _ = writeln!(
            out,
            "  Summary: {}/{} passed | avg wirelength vs ref: {avg_ratio} | net via delta: {total_vdelta:+} | total solve time: {total_ms:.2}ms",
            self.passed_count(),
            self.outcomes.len()
        );
        out
    }
}

/// Default directory for `.kicad_pcb` fixtures (`PCB_FIXTURES_DIR` env var or `<workspace>/fixtures/kicad`).
pub fn default_fixtures_dir() -> PathBuf {
    if let Some(dir) = std::env::var_os("PCB_FIXTURES_DIR") {
        return PathBuf::from(dir);
    }
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .unwrap_or(manifest_dir);
    workspace_root.join("fixtures").join("kicad")
}

/// Discover and load all `*.kicad_pcb` files in `dir` (sorted by filename), applying any
/// optional per-fixture settings from `<dir>/manifest.json`.
pub fn load_kicad_fixtures(dir: &Path) -> Result<Vec<KicadFixture>, String> {
    if !dir.exists() {
        return Ok(Vec::new());
    }

    let manifest = load_manifest(dir)?;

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

    let mut fixtures = Vec::with_capacity(pcb_paths.len());
    for path in pcb_paths {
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

        let expectation = manifest
            .entries
            .get(&stem)
            .or_else(|| manifest.entries.get(&file_name))
            .or_else(|| manifest.entries.get(&id))
            .cloned()
            .unwrap_or_else(|| FixtureExpectation {
                expect_pass: manifest.default_expect_pass,
                ..Default::default()
            });

        let loaded = load_kicad_pcb_file(&path, &expectation.load_options)
            .map_err(|e| format!("failed to load {}: {e}", path.display()))?;

        let reference_drc = check_drc(&loaded.board, &loaded.reference);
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
            metadata: loaded.metadata,
            expectation,
            warnings: loaded.warnings,
        });
    }

    Ok(fixtures)
}

/// Render and write the reference (existing KiCad routing) SVG for `fixture` if `cfg.output_dir` is set.
pub fn write_reference_svg(fixture: &KicadFixture, cfg: &HarnessConfig) -> Option<PathBuf> {
    let base_dir = cfg.output_dir.as_ref()?;
    let dir = base_dir.join("kicad-reference");
    fs::create_dir_all(&dir).ok()?;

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
    fs::write(&path, svg).ok()?;
    Some(path)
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

    let drc = check_drc(&fixture.board, &output.solution);
    let comparison =
        ReferenceComparison::compute(&fixture.reference_drc, &drc, fixture.reference.zones.len());

    let mut budget_violations = Vec::new();
    if let Some(max_ratio) = fixture.expectation.max_wirelength_ratio
        && let Some(actual_ratio) = comparison.wirelength_ratio
        && actual_ratio > max_ratio
    {
        budget_violations.push(format!(
            "wirelength ratio {actual_ratio:.3}x > max {max_ratio:.3}x"
        ));
    }
    if let Some(max_vdelta) = fixture.expectation.max_via_delta
        && comparison.via_delta > max_vdelta
    {
        budget_violations.push(format!(
            "via delta {:+} > max {:+}",
            comparison.via_delta, max_vdelta
        ));
    }
    if let Some(max_ms) = fixture.expectation.max_elapsed_ms
        && output.stats.elapsed_ms > max_ms
    {
        budget_violations.push(format!(
            "solve time {:.2}ms > max {:.2}ms",
            output.stats.elapsed_ms, max_ms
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

    FixtureOutcome {
        fixture_id: fixture.id.clone(),
        description: fixture.description.clone(),
        router_name,
        drc,
        stats: output.stats,
        comparison,
        expect_pass: fixture.expectation.expect_pass,
        budget_violations,
        svg_path,
        reference_svg_path,
        error,
    }
}

/// Run a `Router` against all `fixtures` and collect comparison metrics.
pub fn run_kicad_suite<R: Router + ?Sized>(
    router: &R,
    fixtures: &[KicadFixture],
    cfg: &HarnessConfig,
) -> FixtureSuiteReport {
    let outcomes = fixtures
        .iter()
        .map(|f| run_kicad_fixture(router, f, cfg))
        .collect();
    FixtureSuiteReport {
        router_name: router.name().to_string(),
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
    entries: BTreeMap<String, FixtureExpectation>,
}

fn load_manifest(dir: &Path) -> Result<FixtureManifest, String> {
    let manifest_path = dir.join("manifest.json");
    if !manifest_path.exists() {
        return Ok(FixtureManifest::default());
    }
    let src = fs::read_to_string(&manifest_path)
        .map_err(|e| format!("failed to read {}: {e}", manifest_path.display()))?;
    let json = parse_json(&src)
        .map_err(|e| format!("failed to parse {}: {e}", manifest_path.display()))?;

    let default_expect_pass = json
        .get_path(&["defaults", "expect_pass"])
        .and_then(JsonValue::as_bool)
        .unwrap_or(false);

    let mut entries = BTreeMap::new();
    if let Some(fixtures_obj) = json.get("fixtures").and_then(JsonValue::as_object) {
        for (key, val) in fixtures_obj {
            let mut exp = FixtureExpectation {
                description: val
                    .get("description")
                    .and_then(JsonValue::as_str)
                    .map(ToOwned::to_owned),
                expect_pass: val
                    .get("expect_pass")
                    .and_then(JsonValue::as_bool)
                    .unwrap_or(default_expect_pass),
                max_wirelength_ratio: val.get("max_wirelength_ratio").and_then(JsonValue::as_f64),
                max_via_delta: val
                    .get("max_via_delta")
                    .and_then(JsonValue::as_f64)
                    .map(|v| v.round() as isize),
                max_elapsed_ms: val.get("max_elapsed_ms").and_then(JsonValue::as_f64),
                load_options: KicadLoadOptions::default(),
            };

            if let Some(ignore_arr) = val.get("ignore_nets").and_then(JsonValue::as_array) {
                exp.load_options.ignore_nets = ignore_arr
                    .iter()
                    .filter_map(JsonValue::as_str)
                    .map(ToOwned::to_owned)
                    .collect();
            }

            if let Some(rules_val) = val.get("rules") {
                exp.load_options.rules_override = DesignRulesOverride {
                    trace_width: rules_val
                        .get("trace_width_mm")
                        .and_then(JsonValue::as_f64)
                        .map(Nm::from_mm),
                    clearance: rules_val
                        .get("clearance_mm")
                        .and_then(JsonValue::as_f64)
                        .map(Nm::from_mm),
                    via_diameter: rules_val
                        .get("via_diameter_mm")
                        .and_then(JsonValue::as_f64)
                        .map(Nm::from_mm),
                    via_drill: rules_val
                        .get("via_drill_mm")
                        .and_then(JsonValue::as_f64)
                        .map(Nm::from_mm),
                    edge_clearance: rules_val
                        .get("edge_clearance_mm")
                        .and_then(JsonValue::as_f64)
                        .map(Nm::from_mm),
                    allow_via_in_pad: rules_val
                        .get("allow_via_in_pad")
                        .and_then(JsonValue::as_bool),
                };
            }

            entries.insert(key.clone(), exp);
        }
    }

    Ok(FixtureManifest {
        default_expect_pass,
        entries,
    })
}
