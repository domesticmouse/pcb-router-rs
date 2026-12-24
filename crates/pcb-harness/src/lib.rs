pub mod fixtures;
pub mod scenarios;

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use pcb_core::{RouteOutput, RouteStats, Router, RoutingSolution};
use pcb_drc::{DrcReport, check_drc};
use pcb_svg::{SvgOptions, render_svg};

pub use fixtures::{
    FixtureExpectation, FixtureOutcome, FixtureStatus, FixtureSuiteReport, KicadFixture,
    ReferenceComparison, assert_kicad_fixtures, default_fixtures_dir, load_kicad_fixtures,
    run_kicad_fixture, run_kicad_suite, write_reference_svg,
};
pub use scenarios::Scenario;

/// Configuration for running routing scenarios and emitting SVG artifacts.
#[derive(Clone, Debug)]
pub struct HarnessConfig {
    /// Directory under which `<router_name>/<scenario_id>.svg` and `index.html` are written.
    /// Set to `None` to disable disk output.
    pub output_dir: Option<PathBuf>,
    pub svg_options: SvgOptions,
    /// Whether `run_kicad_fixture` / `run_kicad_suite` should render and write reference
    /// KiCad routing SVGs (`<output_dir>/kicad-reference/<id>.svg`). Defaults to `true`;
    /// set to `false` when callers write reference SVGs once upfront (e.g. `pcb-bench`).
    pub write_reference_svgs: bool,
}

impl Default for HarnessConfig {
    fn default() -> Self {
        let dir = std::env::var_os("PCB_SVG_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(default_svg_output_dir);
        Self {
            output_dir: Some(dir),
            svg_options: SvgOptions::default(),
            write_reference_svgs: true,
        }
    }
}

fn default_svg_output_dir() -> PathBuf {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .unwrap_or(manifest_dir);
    workspace_root.join("target").join("pcb-svg")
}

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

/// Result of running a single `Scenario` against a `Router`.
#[derive(Clone, Debug)]
pub struct ScenarioOutcome {
    pub scenario_id: String,
    pub description: String,
    pub router_name: String,
    pub drc: DrcReport,
    pub stats: RouteStats,
    pub svg_path: Option<PathBuf>,
    pub error: Option<String>,
}

impl ScenarioOutcome {
    pub fn passed(&self) -> bool {
        self.error.is_none() && self.drc.is_clean()
    }
}

/// Aggregated result of running a suite of scenarios against a `Router`.
#[derive(Clone, Debug)]
pub struct SuiteReport {
    pub router_name: String,
    pub outcomes: Vec<ScenarioOutcome>,
    pub gallery_path: Option<PathBuf>,
}

impl SuiteReport {
    pub fn all_passed(&self) -> bool {
        self.outcomes.iter().all(ScenarioOutcome::passed)
    }

    pub fn summary_table(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "=== Routing Suite Report: {} ===", self.router_name);
        for o in &self.outcomes {
            let status = if o.passed() { "PASS" } else { "FAIL" };
            let _ = writeln!(
                out,
                "  [{status}] {:<18} nets={}/{}  len={:6.2}mm  vias={:<2}  drc={:<2}  iters={:<3}  {:.2}ms",
                o.scenario_id,
                o.drc.metrics.routed_nets,
                o.drc.metrics.total_nets,
                o.drc.metrics.total_wirelength_mm,
                o.drc.metrics.via_count,
                o.drc.violations.len(),
                o.stats.iterations,
                o.stats.elapsed_ms,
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

    let drc = check_drc(&scenario.board, &output.solution);

    let mut svg_opts = cfg.svg_options.clone();
    svg_opts.title = Some(format!("{} :: {}", router_name, scenario.id));
    let svg = render_svg(
        &scenario.board,
        Some(&output.solution),
        Some(&drc),
        Some(&output.debug),
        &svg_opts,
    );

    let svg_path = if let Some(base_dir) = &cfg.output_dir {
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
    let outcomes: Vec<ScenarioOutcome> = scenarios
        .iter()
        .map(|s| run_scenario(router, s, cfg))
        .collect();

    let router_name = router.name().to_string();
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
/// scenarios, emits SVGs + gallery, and panics with a formatted report if any fail.
pub fn assert_suite_clean<R: Router + ?Sized>(router: &R) -> SuiteReport {
    let report = run_suite(
        router,
        &scenarios::all_scenarios(),
        &HarnessConfig::default(),
    );
    assert!(
        report.all_passed(),
        "Routing suite failed:\n{}",
        report.summary_table()
    );
    report
}

fn escape_html(s: &str) -> String {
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
        let _ = writeln!(
            html,
            r#"  <div class="card">
    <div class="card-head"><span>{scenario_id}</span><span class="{badge_cls}">{badge_txt}</span></div>
    <div class="desc">{description}</div>
    <div class="meta">nets {}/{} · len {:.2}mm · vias {} · drc {} · {:.2}ms</div>
    <div class="svg-wrap"><img src="{scenario_id}.svg" alt="{scenario_id}"/></div>
  </div>"#,
            o.drc.metrics.routed_nets,
            o.drc.metrics.total_nets,
            o.drc.metrics.total_wirelength_mm,
            o.drc.metrics.via_count,
            o.drc.violations.len(),
            o.stats.elapsed_ms,
        );
    }

    html.push_str("</div>\n</body>\n</html>\n");
    html
}

/// Deliberately naive straight-line router useful as a baseline reference and
/// for verifying that DRC violations and diagnostic SVGs are emitted cleanly.
#[derive(Copy, Clone, Debug, Default)]
pub struct NaiveStraightRouter;

impl Router for NaiveStraightRouter {
    fn name(&self) -> &str {
        "naive-straight"
    }

    fn route(&self, board: &pcb_core::Board) -> Result<RouteOutput, pcb_core::RouteError> {
        board.validate()?;
        let mut sol = RoutingSolution::new();
        for net in &board.nets {
            let pads: Vec<_> = board.pads_on_net(net.id).collect();
            for pair in pads.windows(2) {
                sol.tracks.push(pcb_core::Track {
                    net: net.id,
                    layer: pcb_core::LayerId::TOP,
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
                notes: vec!["straight-line baseline".into()],
            },
            debug: Default::default(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{Board, LayerId, Nm, Point, Rect};
    use pcb_drc::ViolationKind;
    use pcb_io::{KicadMetadata, RuleSource};

    #[test]
    fn harness_verifies_naive_router_and_writes_svg_gallery() {
        let report = run_suite(
            &NaiveStraightRouter,
            &scenarios::all_scenarios(),
            &HarnessConfig::default(),
        );

        let direct = report
            .outcomes
            .iter()
            .find(|o| o.scenario_id == "direct_two_pad")
            .unwrap();
        assert!(direct.passed(), "direct_two_pad should pass");
        assert!(direct.svg_path.as_ref().unwrap().exists());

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

        assert!(report.gallery_path.as_ref().unwrap().exists());
    }

    #[test]
    fn build_gallery_html_escapes_special_html_characters() {
        let outcome = ScenarioOutcome {
            scenario_id: r#"sc<&>"'id"#.into(),
            description: r#"Desc with <script>alert("x&'y'")</script>"#.into(),
            router_name: r#"r<&>"'n"#.into(),
            drc: DrcReport::default(),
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
        let reference_drc = check_drc(&board, &reference);
        KicadFixture {
            id: id.to_string(),
            path: PathBuf::from(format!("{id}.kicad_pcb")),
            description: "minimal test fixture".into(),
            board,
            reference,
            reference_drc,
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
            },
            expectation: FixtureExpectation::default(),
            warnings: Vec::new(),
        }
    }

    #[test]
    fn run_kicad_fixture_respects_write_reference_svgs_toggle() {
        let tmp_root =
            std::env::temp_dir().join(format!("pcb-harness-ref-svg-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp_root);
        let fixture = minimal_test_fixture("mini_board");
        let ref_svg = tmp_root.join("kicad-reference").join("mini_board.svg");

        // 1. With write_reference_svgs = false, router SVG is written but reference SVG is skipped.
        let cfg_skip = HarnessConfig {
            output_dir: Some(tmp_root.clone()),
            svg_options: SvgOptions::default(),
            write_reference_svgs: false,
        };
        let out_skip = run_kicad_fixture(&NaiveStraightRouter, &fixture, &cfg_skip);
        assert!(out_skip.svg_path.as_ref().unwrap().exists());
        assert!(out_skip.reference_svg_path.is_none());
        assert!(!ref_svg.exists());

        // Existing reference SVG is not overwritten when write_reference_svgs = false.
        fs::create_dir_all(ref_svg.parent().unwrap()).unwrap();
        fs::write(&ref_svg, "<!-- sentinel -->").unwrap();
        let out_keep = run_kicad_fixture(&NaiveStraightRouter, &fixture, &cfg_skip);
        assert!(out_keep.reference_svg_path.is_none());
        assert_eq!(fs::read_to_string(&ref_svg).unwrap(), "<!-- sentinel -->");

        // 2. With write_reference_svgs = true (the default), reference SVG is rendered and written.
        let cfg_write = HarnessConfig {
            output_dir: Some(tmp_root.clone()),
            ..HarnessConfig::default()
        };
        assert!(cfg_write.write_reference_svgs);
        let out_write = run_kicad_fixture(&NaiveStraightRouter, &fixture, &cfg_write);
        assert_eq!(out_write.reference_svg_path.as_ref(), Some(&ref_svg));
        let written = fs::read_to_string(&ref_svg).unwrap();
        assert!(written.contains("<svg"));

        let _ = fs::remove_dir_all(&tmp_root);
    }
}
