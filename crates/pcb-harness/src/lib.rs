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
}

impl Default for HarnessConfig {
    fn default() -> Self {
        let dir = std::env::var_os("PCB_SVG_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(default_svg_output_dir);
        Self {
            output_dir: Some(dir),
            svg_options: SvgOptions::default(),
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

fn build_gallery_html(router_name: &str, outcomes: &[ScenarioOutcome]) -> String {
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
        let _ = writeln!(
            html,
            r#"  <div class="card">
    <div class="card-head"><span>{}</span><span class="{badge_cls}">{badge_txt}</span></div>
    <div class="desc">{}</div>
    <div class="meta">nets {}/{} · len {:.2}mm · vias {} · drc {} · {:.2}ms</div>
    <div class="svg-wrap"><img src="{}.svg" alt="{}"/></div>
  </div>"#,
            o.scenario_id,
            o.description,
            o.drc.metrics.routed_nets,
            o.drc.metrics.total_nets,
            o.drc.metrics.total_wirelength_mm,
            o.drc.metrics.via_count,
            o.drc.violations.len(),
            o.stats.elapsed_ms,
            o.scenario_id,
            o.scenario_id,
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
    use pcb_drc::ViolationKind;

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
}
