use anyhow::{Context as _, Result};
use askama::Template;
use pcb_drc::{DrcReport, RouteMetrics};
use pcb_harness::{FixtureStatus, KicadFixture, Scenario, format_heap_bytes};
use pcb_svg::{LAYER_COLOR_BOTTOM, LAYER_COLOR_INNER, LAYER_COLOR_TOP};

use crate::cli::CliArgs;
use crate::{EngineRun, validate_run_alignment};

const MAX_DISPLAYED_DRC_VIOLATIONS: usize = 12;

#[derive(Template)]
#[template(path = "dashboard.html")]
struct DashboardTemplate<'a> {
    repo: &'a str,
    git_ref: &'a str,
    commit: &'a str,
    short_sha: String,
    is_local_commit: bool,
    generated_at: &'a str,
    color_top: &'static str,
    color_bottom: &'static str,
    color_in1: &'static str,
    color_in2: &'static str,
    engines: Vec<EngineSummaryView<'a>>,
    scenarios: Vec<ScenarioView<'a>>,
    kicad_fixtures: Vec<KicadFixtureView<'a>>,
}

struct EngineSummaryView<'a> {
    name: &'a str,
    slug: &'a str,
    tagline: &'a str,
    is_baseline: bool,
    passed: usize,
    total: usize,
    total_len_fmt: String,
    total_vias: usize,
    total_drc: usize,
    total_ms_fmt: String,
    total_drc_ms_fmt: String,
    scenario_peak_heap: Option<String>,
    peak_heap: Option<String>,
    has_gallery: bool,
}

impl EngineSummaryView<'_> {
    fn badge_class(&self) -> &'static str {
        if self.passed == self.total {
            "badge-pass"
        } else {
            "badge-fail"
        }
    }
}

struct ScenarioView<'a> {
    id: &'a str,
    description: &'a str,
    width_mm_int: String,
    height_mm_int: String,
    layers: usize,
    nets: usize,
    pads: usize,
    outcomes: Vec<ScenarioOutcomeView<'a>>,
}

struct ScenarioOutcomeView<'a> {
    engine_slug: &'a str,
    engine_name: &'a str,
    passed: bool,
    routed_nets: usize,
    total_nets: usize,
    len_1: String,
    len_2: String,
    tracks: usize,
    vias: usize,
    drc: usize,
    iterations: u32,
    ms_1: String,
    ms_2: String,
    drc_ms_1: String,
    drc_ms_2: String,
    heap: Option<String>,
    pour_note: Option<String>,
    width_note: Option<String>,
    emc_note: Option<String>,
    diff_pair_note: Option<String>,
    notes: Vec<&'a str>,
    svg_rel: Option<String>,
    drc_details: Option<DrcDetailsView<'a>>,
}

impl ScenarioOutcomeView<'_> {
    fn badge_class(&self) -> &'static str {
        if self.passed {
            "badge-pass"
        } else {
            "badge-fail"
        }
    }

    fn status_label(&self) -> &'static str {
        if self.passed { "PASS" } else { "FAIL" }
    }
}

struct KicadFixtureView<'a> {
    id: &'a str,
    description: &'a str,
    width_mm_1: String,
    height_mm_1: String,
    layers: usize,
    nets: usize,
    pads: usize,
    rule_source: String,
    reference: KicadReferenceView<'a>,
    outcomes: Vec<KicadOutcomeView<'a>>,
}

struct KicadReferenceView<'a> {
    clean: bool,
    routed_nets: usize,
    total_nets: usize,
    len_1: String,
    len_2: String,
    tracks: usize,
    vias: usize,
    zones: usize,
    drc: usize,
    drc_ms_1: String,
    drc_ms_2: String,
    pour_note: String,
    width_note: Option<String>,
    emc_note: Option<String>,
    diff_pair_note: Option<String>,
    svg_rel: Option<String>,
    drc_details: Option<DrcDetailsView<'a>>,
}

impl KicadReferenceView<'_> {
    fn badge_class(&self) -> &'static str {
        if self.clean {
            "badge-pass"
        } else {
            "badge-warn"
        }
    }

    fn status_label(&self) -> &'static str {
        if self.clean { "CLEAN" } else { "DRC" }
    }
}

struct KicadOutcomeView<'a> {
    engine_slug: &'a str,
    engine_name: &'a str,
    viewer_mode: &'a str,
    badge_class: &'static str,
    status_label: &'static str,
    routed_nets: usize,
    total_nets: usize,
    len_1: String,
    len_2: String,
    pct: String,
    pct_class: &'static str,
    vias: usize,
    via_delta: String,
    drc: usize,
    iterations: u32,
    ms_1: String,
    ms_2: String,
    drc_ms_1: String,
    drc_ms_2: String,
    heap: Option<String>,
    heap_class: &'static str,
    pour_note: Option<String>,
    width_note: Option<String>,
    emc_note: Option<String>,
    diff_pair_note: Option<String>,
    notes: Vec<&'a str>,
    svg_rel: Option<String>,
    drc_details: Option<DrcDetailsView<'a>>,
    budget_violations: &'a [String],
}

struct DrcDetailsView<'a> {
    open: bool,
    css_class: &'static str,
    summary: String,
    items: Vec<&'a str>,
    remaining: usize,
}

impl<'a> DrcDetailsView<'a> {
    fn from_report(drc: &'a DrcReport, suffix: &str) -> Option<Self> {
        let total_count = drc.violations.len();
        if total_count == 0 {
            return None;
        }
        let error_count = drc.error_count();
        let warning_count = drc.warning_count();
        let (css_class, summary) = if error_count == 0 {
            (
                "drc-list drc-warn",
                format!("{warning_count} DRC warning(s){suffix}"),
            )
        } else if warning_count == 0 {
            (
                "drc-list",
                format!("{error_count} DRC violation(s){suffix}"),
            )
        } else {
            (
                "drc-list",
                format!("{error_count} DRC violation(s), {warning_count} warning(s){suffix}"),
            )
        };
        let items = drc
            .violations
            .iter()
            .map(|v| v.message.as_str())
            .take(MAX_DISPLAYED_DRC_VIOLATIONS)
            .collect();
        let remaining = total_count.saturating_sub(MAX_DISPLAYED_DRC_VIOLATIONS);
        Some(Self {
            open: false,
            css_class,
            summary,
            items,
            remaining,
        })
    }

    fn from_router_error(err: &'a str) -> Self {
        Self {
            open: true,
            css_class: "drc-list",
            summary: "Router error".to_string(),
            items: vec![err],
            remaining: 0,
        }
    }
}

struct PourBreakdown {
    signal_wirelength_mm: f64,
    poured_net_wirelength_mm: f64,
    signal_via_count: usize,
    stitching_via_count: usize,
    zone_count: usize,
    dead_copper_islands: usize,
    drc_warnings: usize,
}

impl PourBreakdown {
    fn format_optional_note(&self) -> Option<String> {
        if self.zone_count > 0
            || self.stitching_via_count > 0
            || self.dead_copper_islands > 0
            || self.drc_warnings > 0
        {
            Some(format!(
                " · sig/pour {:.2}/{:.2}mm · sig_vias {} · stitch {} · zones {} · dead {} · warn {}",
                self.signal_wirelength_mm,
                self.poured_net_wirelength_mm,
                self.signal_via_count,
                self.stitching_via_count,
                self.zone_count,
                self.dead_copper_islands,
                self.drc_warnings,
            ))
        } else {
            None
        }
    }
}

struct WidthFidelitySummary {
    under_target_wirelength_mm: f64,
    under_target_track_count: usize,
    wide_net_target_compliance_pct: Option<f64>,
}

impl From<&RouteMetrics> for WidthFidelitySummary {
    fn from(metrics: &RouteMetrics) -> Self {
        Self {
            under_target_wirelength_mm: metrics.under_target_wirelength_mm,
            under_target_track_count: metrics.under_target_track_count,
            wide_net_target_compliance_pct: metrics.wide_net_target_compliance_pct,
        }
    }
}

impl WidthFidelitySummary {
    fn format_optional_note(&self) -> Option<String> {
        if self.under_target_track_count == 0 && self.wide_net_target_compliance_pct.is_none() {
            return None;
        }
        Some(match self.wide_net_target_compliance_pct {
            Some(pct) => format!(
                " · under_target {:.2}mm ({}) · wide_ok {:.1}%",
                self.under_target_wirelength_mm, self.under_target_track_count, pct
            ),
            None => format!(
                " · under_target {:.2}mm ({})",
                self.under_target_wirelength_mm, self.under_target_track_count
            ),
        })
    }
}

struct EmcQualitySummary {
    reference_plane_voids: usize,
    min_zone_fill_ratio: Option<f64>,
    close_parallel_run_mm: f64,
    return_path_coverage_pct: Option<f64>,
    min_poured_net_stitching_vias: Option<usize>,
}

impl From<&RouteMetrics> for EmcQualitySummary {
    fn from(metrics: &RouteMetrics) -> Self {
        Self {
            reference_plane_voids: metrics.reference_plane_voids,
            min_zone_fill_ratio: metrics.min_zone_fill_ratio,
            close_parallel_run_mm: metrics.close_parallel_run_mm,
            return_path_coverage_pct: metrics.return_path_coverage_pct,
            min_poured_net_stitching_vias: metrics.min_poured_net_stitching_vias,
        }
    }
}

impl EmcQualitySummary {
    fn format_optional_note(&self) -> Option<String> {
        let mut parts: Vec<String> = Vec::new();
        if self.reference_plane_voids > 0 {
            parts.push(format!("voids {}", self.reference_plane_voids));
        }
        if let Some(fill) = self.min_zone_fill_ratio {
            parts.push(format!("fill {:.1}%", fill * 100.0));
        }
        if self.close_parallel_run_mm > 0.0 {
            parts.push(format!("par {:.2}mm", self.close_parallel_run_mm));
        }
        if let Some(rp) = self.return_path_coverage_pct {
            parts.push(format!("rp {rp:.1}%"));
        }
        if let Some(st) = self.min_poured_net_stitching_vias {
            parts.push(format!("min_stitch {st}"));
        }
        if parts.is_empty() {
            None
        } else {
            Some(format!(" · {}", parts.join(" · ")))
        }
    }
}

struct DiffPairQualitySummary {
    max_intra_pair_skew_mm: Option<f64>,
    min_diff_pair_coupling_pct: Option<f64>,
    max_group_skew_mm: Option<f64>,
}

impl From<&RouteMetrics> for DiffPairQualitySummary {
    fn from(metrics: &RouteMetrics) -> Self {
        Self {
            max_intra_pair_skew_mm: metrics.max_intra_pair_skew_mm,
            min_diff_pair_coupling_pct: metrics.min_diff_pair_coupling_pct,
            max_group_skew_mm: metrics.max_group_skew_mm,
        }
    }
}

impl DiffPairQualitySummary {
    fn format_optional_note(&self) -> Option<String> {
        let mut parts: Vec<String> = Vec::new();
        if let Some(skew) = self.max_intra_pair_skew_mm {
            parts.push(format!("skew {skew:.3}mm"));
        }
        if let Some(coup) = self.min_diff_pair_coupling_pct {
            parts.push(format!("coup {coup:.1}%"));
        }
        if let Some(grp) = self.max_group_skew_mm {
            parts.push(format!("grp {grp:.3}mm"));
        }
        if parts.is_empty() {
            None
        } else {
            Some(format!(" · dp: {}", parts.join(" · ")))
        }
    }
}

fn viewer_mode_for_engine(slug: &str) -> &str {
    match slug {
        "kicad-reference" => "reference",
        "grid-pathfinder" => "grid",
        "shape-pathfinder" => "shape",
        other => other,
    }
}

fn collect_notes(notes: &[String]) -> Vec<&str> {
    notes
        .iter()
        .map(String::as_str)
        .filter(|s| !s.trim().is_empty())
        .collect()
}

fn format_mib_limit(max_mib: f64) -> String {
    if (max_mib - max_mib.round()).abs() < 1e-6 {
        format!("{max_mib:.0} MiB")
    } else {
        format!("{max_mib:.1} MiB")
    }
}

fn format_kicad_heap(
    bytes: Option<u64>,
    max_heap_mib: Option<f64>,
) -> (Option<String>, &'static str) {
    const MIB: f64 = 1024.0 * 1024.0;
    match (bytes, max_heap_mib) {
        (Some(b), Some(max)) => {
            let ok = b > 0 && (b as f64) / MIB <= max;
            let class = if ok { "delta-good" } else { "delta-bad" };
            (
                Some(format!(
                    "{} / {}",
                    format_heap_bytes(b),
                    format_mib_limit(max)
                )),
                class,
            )
        }
        (Some(b), None) => (Some(format_heap_bytes(b)), ""),
        (None, Some(max)) => (
            Some(format!("unreported / {}", format_mib_limit(max))),
            "delta-bad",
        ),
        (None, None) => (None, ""),
    }
}

pub(crate) fn render_dashboard_html(
    args: &CliArgs,
    generated_at: &str,
    scenarios_list: &[Scenario],
    kicad_fixtures: &[KicadFixture],
    runs: &[EngineRun],
) -> Result<String> {
    validate_run_alignment(scenarios_list, kicad_fixtures, runs)?;
    let short_sha: String = args.commit().chars().take(7).collect();
    let is_local_commit = args.commit() == "local";

    let engines = runs
        .iter()
        .map(|run| {
            let totals = run.totals();
            let scenario_peak_heap = run.scenario_peak_heap_bytes().map(format_heap_bytes);
            let peak_heap = run.peak_heap_bytes().map(format_heap_bytes);

            EngineSummaryView {
                name: &run.report.router_name,
                slug: &run.slug,
                tagline: run.tagline,
                is_baseline: run.is_baseline,
                passed: totals.passed,
                total: totals.total,
                total_len_fmt: format!("{:.2}", totals.total_wirelength_mm),
                total_vias: totals.total_vias,
                total_drc: totals.total_drc_violations,
                total_ms_fmt: format!("{:.2}", totals.total_elapsed_ms),
                total_drc_ms_fmt: format!("{:.2}", totals.total_drc_elapsed_ms),
                scenario_peak_heap,
                peak_heap,
                has_gallery: run.report.gallery_path.is_some(),
            }
        })
        .collect();

    let scenarios = scenarios_list
        .iter()
        .enumerate()
        .map(|(si, sc)| {
            let outcomes = runs
                .iter()
                .map(|run| {
                    let o = &run.report.outcomes[si];
                    ScenarioOutcomeView {
                        engine_slug: &run.slug,
                        engine_name: &run.report.router_name,
                        passed: o.passed(),
                        routed_nets: o.drc.metrics.routed_nets,
                        total_nets: o.drc.metrics.total_nets,
                        len_1: format!("{:.1}", o.drc.metrics.total_wirelength_mm),
                        len_2: format!("{:.2}", o.drc.metrics.total_wirelength_mm),
                        tracks: o.drc.metrics.track_count,
                        vias: o.drc.metrics.via_count,
                        drc: o.drc.error_count(),
                        iterations: o.stats.iterations,
                        ms_1: format!("{:.1}", o.stats.elapsed_ms),
                        ms_2: format!("{:.2}", o.stats.elapsed_ms),
                        drc_ms_1: format!("{:.1}", o.drc_elapsed_ms),
                        drc_ms_2: format!("{:.2}", o.drc_elapsed_ms),
                        heap: o.stats.estimated_heap_bytes.map(format_heap_bytes),
                        pour_note: PourBreakdown {
                            signal_wirelength_mm: o.drc.metrics.signal_wirelength_mm,
                            poured_net_wirelength_mm: o.drc.metrics.poured_net_wirelength_mm,
                            signal_via_count: o.drc.metrics.signal_via_count,
                            stitching_via_count: o.drc.metrics.stitching_via_count,
                            zone_count: o.drc.metrics.zone_count,
                            dead_copper_islands: o.drc.metrics.dead_copper_islands,
                            drc_warnings: o.drc.metrics.drc_warnings,
                        }
                        .format_optional_note(),
                        width_note: WidthFidelitySummary::from(&o.drc.metrics)
                            .format_optional_note(),
                        emc_note: EmcQualitySummary::from(&o.drc.metrics).format_optional_note(),
                        diff_pair_note: DiffPairQualitySummary::from(&o.drc.metrics)
                            .format_optional_note(),
                        notes: collect_notes(&o.stats.notes),
                        svg_rel: args
                            .write_svgs()
                            .then(|| format!("{}/{}.svg", run.slug, sc.id)),
                        drc_details: match &o.error {
                            Some(err) => Some(DrcDetailsView::from_router_error(err)),
                            None => DrcDetailsView::from_report(&o.drc, ""),
                        },
                    }
                })
                .collect();

            ScenarioView {
                id: sc.id,
                description: sc.description,
                width_mm_int: format!("{:.0}", sc.board.outline.width().as_mm()),
                height_mm_int: format!("{:.0}", sc.board.outline.height().as_mm()),
                layers: sc.board.layers.len(),
                nets: sc.board.nets.len(),
                pads: sc.board.pads.len(),
                outcomes,
            }
        })
        .collect();

    let kicad_fixtures = kicad_fixtures
        .iter()
        .enumerate()
        .map(|(fi, fx)| {
            let reference = KicadReferenceView {
                clean: fx.reference_drc.is_clean(),
                routed_nets: fx.reference_drc.metrics.routed_nets,
                total_nets: fx.reference_drc.metrics.total_nets,
                len_1: format!("{:.1}", fx.reference_drc.metrics.total_wirelength_mm),
                len_2: format!("{:.2}", fx.reference_drc.metrics.total_wirelength_mm),
                tracks: fx.reference_drc.metrics.track_count,
                vias: fx.reference_drc.metrics.via_count,
                zones: fx.reference.zones.len(),
                drc: fx.reference_drc.error_count(),
                drc_ms_1: format!("{:.1}", fx.reference_drc_elapsed_ms),
                drc_ms_2: format!("{:.2}", fx.reference_drc_elapsed_ms),
                pour_note: format!(
                    " · sig/pour {:.2}/{:.2}mm · sig_vias {} · stitch {} · dead {} · warn {}",
                    fx.reference_drc.metrics.signal_wirelength_mm,
                    fx.reference_drc.metrics.poured_net_wirelength_mm,
                    fx.reference_drc.metrics.signal_via_count,
                    fx.reference_drc.metrics.stitching_via_count,
                    fx.reference_drc.metrics.dead_copper_islands,
                    fx.reference_drc.metrics.drc_warnings,
                ),
                width_note: WidthFidelitySummary::from(&fx.reference_drc.metrics)
                    .format_optional_note(),
                emc_note: EmcQualitySummary::from(&fx.reference_drc.metrics).format_optional_note(),
                diff_pair_note: DiffPairQualitySummary::from(&fx.reference_drc.metrics)
                    .format_optional_note(),
                svg_rel: args
                    .write_svgs()
                    .then(|| format!("kicad-reference/{}.svg", fx.id)),
                drc_details: DrcDetailsView::from_report(&fx.reference_drc, " on reference"),
            };

            let outcomes = runs
                .iter()
                .map(|run| {
                    let o = &run.fixture_report.outcomes[fi];
                    let st = o.status(false);
                    let badge_class = match st {
                        FixtureStatus::Pass | FixtureStatus::UnexpectedPass => "badge-pass",
                        FixtureStatus::ExpectedFail => "badge-warn",
                        FixtureStatus::Fail => "badge-fail",
                    };
                    let pct_class = match o.comparison.wirelength_ratio {
                        Some(r) if r <= 1.05 => "delta-good",
                        Some(r) if r <= 1.25 => "delta-warn",
                        Some(_) => "delta-bad",
                        None => "",
                    };
                    let drc_details = match &o.error {
                        Some(err) => Some(DrcDetailsView::from_router_error(err)),
                        None => DrcDetailsView::from_report(&o.drc, ""),
                    };
                    let max_heap_mib = fx
                        .expectation
                        .for_engine(&run.report.router_name)
                        .max_heap_mib;
                    let (heap, heap_class) =
                        format_kicad_heap(o.stats.estimated_heap_bytes, max_heap_mib);
                    KicadOutcomeView {
                        engine_slug: &run.slug,
                        engine_name: &run.report.router_name,
                        viewer_mode: viewer_mode_for_engine(&run.slug),
                        badge_class,
                        status_label: st.label(),
                        routed_nets: o.drc.metrics.routed_nets,
                        total_nets: o.drc.metrics.total_nets,
                        len_1: format!("{:.1}", o.drc.metrics.total_wirelength_mm),
                        len_2: format!("{:.2}", o.drc.metrics.total_wirelength_mm),
                        pct: o.comparison.format_wirelength_pct(),
                        pct_class,
                        vias: o.drc.metrics.via_count,
                        via_delta: o.comparison.format_via_delta(),
                        drc: o.drc.error_count(),
                        iterations: o.stats.iterations,
                        ms_1: format!("{:.1}", o.stats.elapsed_ms),
                        ms_2: format!("{:.2}", o.stats.elapsed_ms),
                        drc_ms_1: format!("{:.1}", o.drc_elapsed_ms),
                        drc_ms_2: format!("{:.2}", o.drc_elapsed_ms),
                        heap,
                        heap_class,
                        pour_note: PourBreakdown {
                            signal_wirelength_mm: o.drc.metrics.signal_wirelength_mm,
                            poured_net_wirelength_mm: o.drc.metrics.poured_net_wirelength_mm,
                            signal_via_count: o.drc.metrics.signal_via_count,
                            stitching_via_count: o.drc.metrics.stitching_via_count,
                            zone_count: o.drc.metrics.zone_count,
                            dead_copper_islands: o.drc.metrics.dead_copper_islands,
                            drc_warnings: o.drc.metrics.drc_warnings,
                        }
                        .format_optional_note(),
                        width_note: WidthFidelitySummary::from(&o.drc.metrics)
                            .format_optional_note(),
                        emc_note: EmcQualitySummary::from(&o.drc.metrics).format_optional_note(),
                        diff_pair_note: DiffPairQualitySummary::from(&o.drc.metrics)
                            .format_optional_note(),
                        notes: collect_notes(&o.stats.notes),
                        svg_rel: args
                            .write_svgs()
                            .then(|| format!("kicad/{}/{}.svg", run.slug, fx.id)),
                        drc_details,
                        budget_violations: &o.budget_violations,
                    }
                })
                .collect();

            KicadFixtureView {
                id: &fx.id,
                description: &fx.description,
                width_mm_1: format!("{:.1}", fx.board.outline.width().as_mm()),
                height_mm_1: format!("{:.1}", fx.board.outline.height().as_mm()),
                layers: fx.board.layers.len(),
                nets: fx.board.nets.len(),
                pads: fx.board.pads.len(),
                rule_source: fx.metadata.rule_source.to_string(),
                reference,
                outcomes,
            }
        })
        .collect();

    DashboardTemplate {
        repo: args.repo(),
        git_ref: args.git_ref(),
        commit: args.commit(),
        short_sha,
        is_local_commit,
        generated_at,
        color_top: LAYER_COLOR_TOP,
        color_bottom: LAYER_COLOR_BOTTOM,
        color_in1: LAYER_COLOR_INNER[0],
        color_in2: LAYER_COLOR_INNER[1],
        engines,
        scenarios,
        kicad_fixtures,
    }
    .render()
    .context("failed to render dashboard HTML template")
}

#[cfg(test)]
mod tests {
    use std::ffi::OsString;
    use std::num::NonZeroUsize;
    use std::path::PathBuf;

    use pcb_harness::{
        HarnessConfig, default_fixtures_dir, load_kicad_fixtures_filtered, run_kicad_suite,
        run_suite, scenarios,
    };
    use pcb_svg::SvgOptions;

    use crate::tests::StubRouter;

    use super::*;

    fn parse_args_from<I, S>(iter: I) -> CliArgs
    where
        I: IntoIterator<Item = S>,
        S: Into<OsString> + Clone,
    {
        crate::cli::parse_args_from(iter).unwrap()
    }

    fn serial_no_output_cfg() -> HarnessConfig {
        HarnessConfig {
            output_dir: None,
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
            jobs: NonZeroUsize::new(1),
            kicad_export_dir: None,
            kicad_export_options: Default::default(),
        }
    }

    #[test]
    fn dashboard_escapes_html_special_chars_in_metadata_engines_and_errors() {
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let mut fixture = fixtures.into_iter().next().unwrap();
        fixture.description = r#"Board <script>alert("x")</script> & 'quoted'"#.to_string();

        let cfg = serial_no_output_cfg();
        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.router_name = r#"engine<&>"'name"#.to_string();
        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.router_name = report.router_name.clone();
        fx_report.outcomes[0].error =
            Some(r#"boom <img src=x onerror="alert('1')"> & more"#.into());
        fx_report.outcomes[0].stats.notes =
            vec![r#"telemetry <script>bad()</script> & pops=42"#.into()];
        fx_report.outcomes[0].budget_violations = vec![r#"heap <b>exceeded</b> & limit"#.into()];

        let runs = vec![EngineRun {
            slug: r#"slug"&'<>id"#.into(),
            tagline: r#"Tagline <b>bold</b> & "quotes" 'single'"#,
            is_baseline: true,
            report,
            fixture_report: fx_report,
        }];

        let args = parse_args_from([
            "--commit",
            r#"abc<123>&"'456"#,
            "--ref",
            r#"feat/<xss>&"'ref"#,
            "--repo",
            r#"owner/repo<&>"'"#,
        ]);
        let html = render_dashboard_html(
            &args,
            r#"2026-01-01<script>&"'"#,
            &sc,
            std::slice::from_ref(&fixture),
            &runs,
        )
        .unwrap();

        // No raw injected tags or unescaped attribute payloads may appear.
        assert!(!html.contains(r#"<script>alert("x")</script>"#));
        assert!(!html.contains(r#"<img src=x onerror="alert('1')">"#));
        assert!(!html.contains("<b>bold</b>"));
        assert!(!html.contains(r#"owner/repo<&>"'"#));

        // Escaped 5-char HTML entities are present for injected content.
        assert!(
            html.contains(
                "&#60;script&#62;alert(&#34;x&#34;)&#60;/script&#62; &#38; &#39;quoted&#39;"
            ),
            "expected escaped script/quote payload in HTML"
        );
        assert!(
            html.contains(
                "boom &#60;img src=x onerror=&#34;alert(&#39;1&#39;)&#34;&#62; &#38; more"
            ),
            "expected escaped router error payload in HTML"
        );
        assert!(
            html.contains("engine&#60;&#38;&#62;&#34;&#39;name"),
            "expected escaped engine name in HTML"
        );
        assert!(
            html.contains(
                "Tagline &#60;b&#62;bold&#60;/b&#62; &#38; &#34;quotes&#34; &#39;single&#39;"
            ),
            "expected escaped tagline in HTML"
        );
        assert!(
            html.contains("telemetry &#60;script&#62;bad()&#60;/script&#62; &#38; pops=42"),
            "expected escaped RouteStats::notes payload in HTML"
        );
        assert!(
            html.contains("heap &#60;b&#62;exceeded&#60;/b&#62; &#38; limit"),
            "expected escaped budget_violations payload in HTML"
        );
    }

    #[test]
    fn dashboard_renders_commit_link_for_remote_and_plain_code_for_local() {
        let remote_args = parse_args_from([
            "--no-svg",
            "--commit",
            "0123456789abcdef",
            "--ref",
            "main",
            "--repo",
            "acme/pcb",
        ]);
        let remote_html =
            render_dashboard_html(&remote_args, "2026-01-01T00:00:00Z", &[], &[], &[]).unwrap();
        assert!(remote_html.contains(
            r#"<a href="https://github.com/acme/pcb/commit/0123456789abcdef"><code>0123456</code></a>"#
        ));

        let local_args = parse_args_from([
            "--no-svg", "--commit", "local", "--ref", "dev", "--repo", "acme/pcb",
        ]);
        let local_html =
            render_dashboard_html(&local_args, "2026-01-01T00:00:00Z", &[], &[], &[]).unwrap();
        assert!(local_html.contains("<span>commit: <code>local</code></span>"));
        assert!(!local_html.contains("/commit/local"));
    }

    #[test]
    fn dashboard_renders_filter_bar_once_and_supports_gallery_drc_truncation_and_router_errors() {
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let fixture = fixtures.into_iter().next().unwrap();
        let cfg = serial_no_output_cfg();

        let mut report = run_suite(&StubRouter, &sc, &cfg);
        report.gallery_path = Some(PathBuf::from("stub-router/index.html"));
        // Populate 15 DRC violations to exercise the 12-item cap + "... and 3 more" summary.
        if let Some(sample_v) = report.outcomes[0].drc.violations.first().cloned() {
            report.outcomes[0].drc.violations = (0..15)
                .map(|i| {
                    let mut v = sample_v.clone();
                    v.message = format!("violation #{i}");
                    v
                })
                .collect();
        }
        // Trigger pour/warning breakdown via drc_warnings > 0.
        report.outcomes[0].drc.metrics.drc_warnings = 2;

        let mut fx_report = run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
        fx_report.outcomes[0].error = Some("simulated router timeout".to_string());

        let runs = vec![EngineRun {
            slug: "stub-router".into(),
            tagline: "baseline engine",
            is_baseline: true,
            report,
            fixture_report: fx_report,
        }];
        let args = parse_args_from(["--commit", "abc1234", "--ref", "main", "--repo", "o/r"]);

        let html = render_dashboard_html(
            &args,
            "2026-01-01T00:00:00Z",
            &sc,
            std::slice::from_ref(&fixture),
            &runs,
        )
        .unwrap();

        // Filter bar appears exactly once when both scenarios and fixtures are present.
        assert_eq!(html.matches(r#"class="filter-bar""#).count(), 1);
        assert!(html.contains(
            r#"<button type="button" class="filter-btn" data-engine="all" aria-pressed="true">All engines</button>"#
        ));
        assert!(html.contains(
            r#"<button type="button" class="filter-btn" data-engine="stub-router" aria-pressed="false">stub-router</button>"#
        ));

        // Baseline badge, gallery link, and missing peak heap em-dash fallback.
        assert!(html.contains(r#"<span class="badge badge-base">baseline</span>"#));
        assert!(html.contains(r#"<a href="stub-router/index.html">Open gallery &rarr;</a>"#));
        assert!(html.contains(r#"<td class="num">&mdash;</td>"#));

        // Pour/warning note on scenario card when drc_warnings > 0.
        assert!(html.contains("warn 2"));

        // Router error renders open details block on KiCad fixture card.
        assert!(html.contains(r#"<details class="drc-list" open>"#));
        assert!(html.contains("<summary>Router error</summary>"));
        assert!(html.contains("<li>simulated router timeout</li>"));

        // DRC violation truncation when > 12 violations exist.
        if !runs[0].report.outcomes[0].drc.violations.is_empty() {
            assert!(html.contains("<summary>15 DRC violation(s)</summary>"));
            assert!(html.contains("<li>violation #11</li>"));
            assert!(!html.contains("<li>violation #12</li>"));
            assert!(html.contains("<li>... and 3 more</li>"));
        }

        // Lightbox dialog, script, and stylesheet are present.
        assert!(html.starts_with("<!DOCTYPE html>"));
        assert!(html.contains("<style>"));
        assert!(html.contains(r#"<dialog id="lightbox""#));
        assert!(html.contains("document.querySelectorAll('.filter-btn')"));
        assert!(html.contains(r#"<a href="metrics.json">metrics.json</a>"#));
    }

    #[test]
    fn format_kicad_heap_classifies_within_over_and_unreported_budgets() {
        assert_eq!(
            format_kicad_heap(Some(10 * 1024 * 1024), Some(64.0)),
            (Some("10.0 MiB / 64 MiB".to_string()), "delta-good")
        );
        assert_eq!(
            format_kicad_heap(Some(80 * 1024 * 1024), Some(64.0)),
            (Some("80.0 MiB / 64 MiB".to_string()), "delta-bad")
        );
        assert_eq!(
            format_kicad_heap(Some(0), Some(64.0)),
            (Some("0 B / 64 MiB".to_string()), "delta-bad")
        );
        assert_eq!(
            format_kicad_heap(None, Some(64.0)),
            (Some("unreported / 64 MiB".to_string()), "delta-bad")
        );
        assert_eq!(
            format_kicad_heap(Some(512 * 1024), None),
            (Some("512.0 KiB".to_string()), "")
        );
        assert_eq!(format_kicad_heap(None, None), (None, ""));
    }

    #[test]
    fn dashboard_emits_viewer_links_in_header_kicad_rows_and_engine_cards_but_not_synthetic_scenarios()
     {
        let sc = scenarios::all_scenarios()
            .into_iter()
            .take(1)
            .collect::<Vec<_>>();
        let fixtures =
            load_kicad_fixtures_filtered(&default_fixtures_dir(), &["sample_breakout".to_string()])
                .unwrap();
        let fixture = fixtures.into_iter().next().unwrap();
        let cfg = serial_no_output_cfg();

        let make_run = |slug: &str| {
            let mut report = run_suite(&StubRouter, &sc, &cfg);
            report.router_name = slug.to_string();
            let mut fixture_report =
                run_kicad_suite(&StubRouter, std::slice::from_ref(&fixture), &cfg);
            fixture_report.router_name = slug.to_string();
            EngineRun {
                slug: slug.to_string(),
                tagline: "test engine",
                is_baseline: false,
                report,
                fixture_report,
            }
        };

        let mut runs = vec![make_run("grid-pathfinder"), make_run("shape-pathfinder")];
        let args = parse_args_from(["--commit", "abc1234", "--ref", "main", "--repo", "o/r"]);

        let html = render_dashboard_html(
            &args,
            "2026-01-01T00:00:00Z",
            &sc,
            std::slice::from_ref(&fixture),
            &runs,
        )
        .unwrap();

        // 1. Top header link to Interactive Viewer.
        assert!(
            html.contains(r#"<a href="./viewer/">Interactive Viewer</a>"#),
            "expected top header Interactive Viewer link"
        );

        // 2. KiCad Fixtures table row link to ./viewer/?fixture=<id>.
        assert!(
            html.contains(r#"href="./viewer/?fixture=sample_breakout""#),
            "expected KiCad Fixtures row viewer link"
        );

        // 3. Per-engine KiCad fixture cards: Open in Viewer with mode=<mode>.
        assert!(
            html.contains(
                r#"href="./viewer/?fixture=sample_breakout&amp;mode=reference">Open in Viewer</a>"#
            ),
            "expected kicad-reference card Open in Viewer link"
        );
        assert!(
            html.contains(
                r#"href="./viewer/?fixture=sample_breakout&amp;mode=grid">Open in Viewer</a>"#
            ),
            "expected grid-pathfinder card Open in Viewer link"
        );
        assert!(
            html.contains(
                r#"href="./viewer/?fixture=sample_breakout&amp;mode=shape">Open in Viewer</a>"#
            ),
            "expected shape-pathfinder card Open in Viewer link"
        );

        // All ./viewer/ links must be same-tab (no target="_blank").
        for segment in html.split(r#"href="./viewer/"#).skip(1) {
            let tag_end = segment.find('>').unwrap_or(segment.len());
            assert!(
                !segment[..tag_end].contains("target="),
                "viewer link must open in the same tab: {}",
                &segment[..tag_end]
            );
        }

        // Synthetic scenario sections must emit zero ./viewer/ links.
        let kicad_start = html
            .find(r#"id="kicad-heading""#)
            .expect("kicad section should exist");
        let matrix_start = html
            .find(r#"id="matrix-heading""#)
            .expect("synthetic scenario matrix should exist");
        let synthetic_region = &html[matrix_start..kicad_start];
        assert!(
            !synthetic_region.contains("./viewer/"),
            "synthetic scenario sections must not emit ./viewer/ links"
        );

        // When only synthetic scenarios are rendered, only the header link is present.
        for run in &mut runs {
            run.fixture_report.outcomes.clear();
        }
        let synthetic_only_html =
            render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, &[], &runs).unwrap();
        assert_eq!(synthetic_only_html.matches("./viewer/").count(), 1);
    }

    #[test]
    fn scenario_outcome_renders_router_error_and_warning_only_drc_uses_warn_class() {
        use pcb_core::{LayerId, Point};
        use pcb_drc::{DrcViolation, Severity, ViolationKind};

        let sc = vec![scenarios::direct_two_pad(), scenarios::obstacle_detour()];
        let cfg = serial_no_output_cfg();
        let mut report = run_suite(&StubRouter, &sc, &cfg);

        // Scenario 0: router error must render open Router error block (with HTML escaping).
        report.outcomes[0].error = Some(r#"scenario boom <script>x</script>"#.to_string());

        // Scenario 1: warning-only DRC list must use amber warning styling, not red error styling.
        report.outcomes[1].drc.violations = vec![
            DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::LayerRoleViolation {
                    net: pcb_core::NetId(0),
                    layer: LayerId(1),
                    item: "track[0]".to_string(),
                },
                location: Point::mm(1.0, 1.0),
                message: "signal track routed on Power layer".to_string(),
            },
            DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::LayerRoleViolation {
                    net: pcb_core::NetId(0),
                    layer: LayerId(1),
                    item: "track[1]".to_string(),
                },
                location: Point::mm(2.0, 2.0),
                message: "second advisory warning".to_string(),
            },
        ];
        report.outcomes[1].drc.metrics.drc_warnings = 2;

        let runs = vec![EngineRun {
            slug: "stub-router".into(),
            tagline: "stub",
            is_baseline: false,
            report,
            fixture_report: pcb_harness::FixtureSuiteReport {
                router_name: "stub-router".into(),
                outcomes: Vec::new(),
            },
        }];
        let args = parse_args_from([
            "--no-svg", "--commit", "abc1234", "--ref", "main", "--repo", "o/r",
        ]);
        let html = render_dashboard_html(&args, "2026-01-01T00:00:00Z", &sc, &[], &runs).unwrap();

        // Scenario router error renders open details block with escaped message.
        assert!(html.contains(r#"<details class="drc-list" open>"#));
        assert!(html.contains("<summary>Router error</summary>"));
        assert!(html.contains("<li>scenario boom &#60;script&#62;x&#60;/script&#62;</li>"));

        // Warning-only DRC renders warning class and warning summary.
        assert!(html.contains(r#"<details class="drc-list drc-warn">"#));
        assert!(html.contains("<summary>2 DRC warning(s)</summary>"));
        assert!(html.contains("details.drc-list.drc-warn summary"));

        // Mixed error + warning report stays red (`drc-list`) and mentions both counts.
        let mut mixed_drc = DrcReport::default();
        mixed_drc.violations.push(DrcViolation {
            severity: Severity::Error,
            kind: ViolationKind::UnconnectedNet {
                net: pcb_core::NetId(0),
                net_name: "SIG".to_string(),
                missing_connections: 1,
            },
            location: Point::mm(0.0, 0.0),
            message: "net disconnected".to_string(),
        });
        mixed_drc.violations.push(DrcViolation {
            severity: Severity::Warning,
            kind: ViolationKind::LayerRoleViolation {
                net: pcb_core::NetId(0),
                layer: LayerId(1),
                item: "track[0]".to_string(),
            },
            location: Point::mm(1.0, 1.0),
            message: "advisory".to_string(),
        });
        let mixed_view = DrcDetailsView::from_report(&mixed_drc, "").unwrap();
        assert_eq!(mixed_view.css_class, "drc-list");
        assert_eq!(mixed_view.summary, "1 DRC violation(s), 1 warning(s)");
    }
}
