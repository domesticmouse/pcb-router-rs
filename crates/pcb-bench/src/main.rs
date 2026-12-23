use std::env;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
use std::time::{SystemTime, UNIX_EPOCH};

use pcb_core::Router;
use pcb_harness::{
    HarnessConfig, NaiveStraightRouter, Scenario, SuiteReport, run_suite, sanitize_path_segment,
    scenarios,
};
use pcb_router_grid::GridRouter;
use pcb_svg::SvgOptions;

struct CliArgs {
    out_dir: PathBuf,
    commit: String,
    git_ref: String,
    repo: String,
    strict: bool,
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
}

fn parse_args() -> Result<CliArgs, String> {
    let mut out_dir = PathBuf::from("target/pcb-pages");
    let mut commit = env::var("GITHUB_SHA").ok().filter(|s| !s.is_empty());
    let mut git_ref = env::var("GITHUB_REF_NAME").ok().filter(|s| !s.is_empty());
    let mut repo = env::var("GITHUB_REPOSITORY")
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "domesticmouse/pcb-router-rs".to_string());
    let mut strict = false;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--out" => {
                let val = args.next().ok_or("--out requires a directory path")?;
                out_dir = PathBuf::from(val);
            }
            "--commit" => {
                commit = Some(args.next().ok_or("--commit requires a SHA")?);
            }
            "--ref" => {
                git_ref = Some(args.next().ok_or("--ref requires a branch/tag name")?);
            }
            "--repo" => {
                repo = args.next().ok_or("--repo requires owner/name")?;
            }
            "--strict" => {
                strict = true;
            }
            "--help" | "-h" => {
                println!(
                    "Usage: pcb-bench [--out DIR] [--commit SHA] [--ref REF] [--repo OWNER/REPO] [--strict]"
                );
                std::process::exit(0);
            }
            other => return Err(format!("unknown argument: {other}")),
        }
    }

    let commit = commit.unwrap_or_else(detect_git_sha);
    let git_ref = git_ref.unwrap_or_else(detect_git_branch);

    Ok(CliArgs {
        out_dir,
        commit,
        git_ref,
        repo,
        strict,
    })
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

fn format_utc_timestamp() -> String {
    // Format current UTC Unix epoch as YYYY-MM-DD HH:MM:SS UTC without external crates.
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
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

/// Register every routing engine to benchmark and compare on the evidence site.
/// Add future crates (e.g. `pcb-router-shape`, `pcb-router-topo`) here.
fn registered_engines() -> Vec<RegisteredEngine> {
    vec![
        RegisteredEngine {
            router: Box::new(GridRouter::default()),
            tagline: "Multi-layer octilinear A* with PathFinder negotiated congestion & dog-bone via fanout",
            is_baseline: false,
        },
        RegisteredEngine {
            router: Box::new(NaiveStraightRouter),
            tagline: "Unrouted straight-line reference baseline (intentionally triggers keepout/clearance DRC)",
            is_baseline: true,
        },
    ]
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

fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn render_metrics_json(
    args: &CliArgs,
    generated_at: &str,
    scenarios_list: &[Scenario],
    runs: &[EngineRun],
) -> String {
    let mut j = String::with_capacity(8192);
    let _ = writeln!(j, "{{");
    let _ = writeln!(j, "  \"repository\": {},", escape_json(&args.repo));
    let _ = writeln!(j, "  \"commit\": {},", escape_json(&args.commit));
    let _ = writeln!(j, "  \"git_ref\": {},", escape_json(&args.git_ref));
    let _ = writeln!(j, "  \"generated_at\": {},", escape_json(generated_at));

    let _ = writeln!(j, "  \"scenarios\": [");
    for (si, sc) in scenarios_list.iter().enumerate() {
        let comma = if si + 1 < scenarios_list.len() { "," } else { "" };
        let _ = writeln!(
            j,
            "    {{\"id\": {}, \"description\": {}, \"width_mm\": {:.2}, \"height_mm\": {:.2}, \"layers\": {}, \"nets\": {}, \"pads\": {}}}{comma}",
            escape_json(sc.id),
            escape_json(sc.description),
            sc.board.outline.width().as_mm(),
            sc.board.outline.height().as_mm(),
            sc.board.layers.len(),
            sc.board.nets.len(),
            sc.board.pads.len(),
        );
    }
    let _ = writeln!(j, "  ],");

    let _ = writeln!(j, "  \"engines\": [");
    for (ei, run) in runs.iter().enumerate() {
        let e_comma = if ei + 1 < runs.len() { "," } else { "" };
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
            .map(|o| o.drc.violations.len())
            .sum();
        let total_ms: f64 = run.report.outcomes.iter().map(|o| o.stats.elapsed_ms).sum();

        let _ = writeln!(j, "    {{");
        let _ = writeln!(j, "      \"name\": {},", escape_json(&run.report.router_name));
        let _ = writeln!(j, "      \"slug\": {},", escape_json(&run.slug));
        let _ = writeln!(j, "      \"tagline\": {},", escape_json(run.tagline));
        let _ = writeln!(j, "      \"is_baseline\": {},", run.is_baseline);
        let _ = writeln!(j, "      \"passed\": {passed},");
        let _ = writeln!(j, "      \"total\": {total},");
        let _ = writeln!(j, "      \"total_wirelength_mm\": {total_len:.3},");
        let _ = writeln!(j, "      \"total_vias\": {total_vias},");
        let _ = writeln!(j, "      \"total_drc_violations\": {total_drc},");
        let _ = writeln!(j, "      \"total_elapsed_ms\": {total_ms:.3},");
        let _ = writeln!(j, "      \"outcomes\": [");
        for (oi, o) in run.report.outcomes.iter().enumerate() {
            let o_comma = if oi + 1 < run.report.outcomes.len() {
                ","
            } else {
                ""
            };
            let rel_svg = format!("{}/{}.svg", run.slug, o.scenario_id);
            let _ = writeln!(
                j,
                "        {{\"scenario_id\": {}, \"passed\": {}, \"routed_nets\": {}, \"total_nets\": {}, \"wirelength_mm\": {:.3}, \"tracks\": {}, \"vias\": {}, \"drc_violations\": {}, \"iterations\": {}, \"elapsed_ms\": {:.3}, \"svg\": {}}}{o_comma}",
                escape_json(&o.scenario_id),
                o.passed(),
                o.drc.metrics.routed_nets,
                o.drc.metrics.total_nets,
                o.drc.metrics.total_wirelength_mm,
                o.drc.metrics.track_count,
                o.drc.metrics.via_count,
                o.drc.violations.len(),
                o.stats.iterations,
                o.stats.elapsed_ms,
                escape_json(&rel_svg),
            );
        }
        let _ = writeln!(j, "      ]");
        let _ = writeln!(j, "    }}{e_comma}");
    }
    let _ = writeln!(j, "  ]");
    let _ = writeln!(j, "}}");
    j
}

fn render_dashboard_html(
    args: &CliArgs,
    generated_at: &str,
    scenarios_list: &[Scenario],
    runs: &[EngineRun],
) -> String {
    let short_sha: String = args.commit.chars().take(7).collect();
    let commit_link = if args.commit != "local" {
        format!(
            r#"<a href="https://github.com/{}/commit/{}"><code>{}</code></a>"#,
            escape_html(&args.repo),
            escape_html(&args.commit),
            escape_html(&short_sha)
        )
    } else {
        format!("<code>{}</code>", escape_html(&short_sha))
    };

    let mut html = String::with_capacity(24 * 1024);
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
  .badge-fail {{ background: var(--fail-bg); color: var(--fail); }}
  .badge-base {{ background: rgba(148, 163, 184, 0.16); color: var(--muted); font-weight: 500; margin-left: 6px; }}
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
      <span class="swatch"><span class="dot" style="background:#ef4444"></span>F.Cu (L0)</span>
      <span class="swatch"><span class="dot" style="background:#3b82f6"></span>B.Cu (L1)</span>
      <span class="swatch"><span class="dot" style="background:#eab308"></span>In1.Cu (L2)</span>
      <span class="swatch"><span class="dot" style="background:#a855f7"></span>In2.Cu (L3)</span>
      <span class="swatch"><span class="dot" style="background:#d4a017"></span>THT Pad</span>
      <span class="swatch"><span class="dot" style="background:#e2e8f0"></span>Via</span>
      <span class="swatch"><span class="dot" style="background:#f97316"></span>Keepout</span>
      <span class="swatch"><span class="dot" style="background:#f59e0b"></span>Congestion</span>
      <span class="swatch"><span class="dot" style="background:#ff2a2a"></span>DRC Violation</span>
    </div>
  </div>
</header>
<main class="wrap">"##,
        repo = escape_html(&args.repo),
        git_ref = escape_html(&args.git_ref),
        commit_link = commit_link,
        generated_at = escape_html(generated_at),
    );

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
            .map(|o| o.drc.violations.len())
            .sum();
        let total_ms: f64 = run.report.outcomes.iter().map(|o| o.stats.elapsed_ms).sum();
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
            <td><a href="{}/index.html">Open gallery &rarr;</a></td>
          </tr>"#,
            escape_html(&run.report.router_name),
            escape_html(run.tagline),
            escape_html(&run.slug),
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
            let _ = writeln!(
                html,
                r#"            <td><span class="badge {cls}">{txt}</span> <span style="font-family:var(--mono);font-size:12px;color:var(--muted)">{:.1}mm · {}v · {} drc · {:.1}ms</span></td>"#,
                o.drc.metrics.total_wirelength_mm,
                o.drc.metrics.via_count,
                o.drc.violations.len(),
                o.stats.elapsed_ms,
            );
        }
        let _ = writeln!(html, "          </tr>");
    }
    let _ = writeln!(html, "        </tbody>\n      </table>\n    </div>\n  </section>");

    // 3. Visual Side-by-Side Explorer
    let _ = writeln!(
        html,
        r#"  <section aria-labelledby="visual-heading">
    <h2 id="visual-heading">Visual Evidence (Click any board to zoom)</h2>
    <div class="filter-bar" role="group" aria-label="Filter routing engines">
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

            let _ = writeln!(
                html,
                r#"        <article class="card" data-engine="{slug}">
          <div class="card-head">
            <span>{name}</span>
            <span class="badge {cls}">{txt}</span>
          </div>
          <div class="card-stats">nets {rn}/{tn} · len {len:.2}mm · tracks {tr} · vias {v} · drc {drc} · iters {it} · {ms:.2}ms</div>
          <button type="button" class="svg-btn" data-src="{svg}" data-title="{name} :: {id}" aria-label="Zoom {name} on {id}">
            <img src="{svg}" alt="{name} routing for {id}" loading="lazy"/>
          </button>"#,
                slug = escape_html(&run.slug),
                name = escape_html(&run.report.router_name),
                rn = o.drc.metrics.routed_nets,
                tn = o.drc.metrics.total_nets,
                len = o.drc.metrics.total_wirelength_mm,
                tr = o.drc.metrics.track_count,
                v = o.drc.metrics.via_count,
                drc = o.drc.violations.len(),
                it = o.stats.iterations,
                ms = o.stats.elapsed_ms,
                svg = escape_html(&svg_rel),
                id = escape_html(sc.id),
            );

            if !o.drc.violations.is_empty() {
                let _ = writeln!(
                    html,
                    r#"          <details class="drc-list">
            <summary>{} DRC violation(s)</summary>
            <ul>"#,
                    o.drc.violations.len()
                );
                for v in o.drc.violations.iter().take(12) {
                    let _ = writeln!(html, "              <li>{}</li>", escape_html(&v.message));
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

    let _ = writeln!(
        html,
        r##"  </section>
</main>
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
      for (const c of cards) c.hidden = chosen !== 'all' && c.dataset.engine !== chosen;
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

fn write_file(path: &Path, content: &str) -> Result<(), String> {
    fs::write(path, content).map_err(|e| format!("failed to write {}: {e}", path.display()))
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(a) => a,
        Err(msg) => {
            eprintln!("error: {msg}");
            return ExitCode::FAILURE;
        }
    };

    if let Err(e) = fs::create_dir_all(&args.out_dir) {
        eprintln!("error: failed to create {}: {e}", args.out_dir.display());
        return ExitCode::FAILURE;
    }

    let scenarios_list = scenarios::all_scenarios();
    let cfg = HarnessConfig {
        output_dir: Some(args.out_dir.clone()),
        svg_options: SvgOptions::default(),
    };

    let engines = registered_engines();
    let mut runs = Vec::with_capacity(engines.len());
    let mut any_non_baseline_failed = false;

    for eng in engines {
        let report = run_suite(eng.router.as_ref(), &scenarios_list, &cfg);
        println!("{}", report.summary_table());
        if !eng.is_baseline && !report.all_passed() {
            any_non_baseline_failed = true;
        }
        let slug = sanitize_path_segment(&report.router_name);
        runs.push(EngineRun {
            slug,
            tagline: eng.tagline,
            is_baseline: eng.is_baseline,
            report,
        });
    }

    let generated_at = format_utc_timestamp();
    let metrics_json = render_metrics_json(&args, &generated_at, &scenarios_list, &runs);
    let dashboard_html = render_dashboard_html(&args, &generated_at, &scenarios_list, &runs);

    if let Err(e) = write_file(&args.out_dir.join("metrics.json"), &metrics_json)
        .and_then(|_| write_file(&args.out_dir.join("index.html"), &dashboard_html))
        .and_then(|_| write_file(&args.out_dir.join(".nojekyll"), ""))
    {
        eprintln!("error: {e}");
        return ExitCode::FAILURE;
    }

    println!(
        "Published static evidence site to: {}",
        args.out_dir.join("index.html").display()
    );

    if args.strict && any_non_baseline_failed {
        eprintln!("error: one or more non-baseline routing engines failed DRC (--strict)");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}
