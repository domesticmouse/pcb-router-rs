//! PROTOTYPE: Ticket #358 head-to-head CPU `RGBA8` renderer benchmark and visual parity harness.
//!
//! Benchmarks two pure-Rust `#![forbid(unsafe_code)]` zero-`earcutr` adapters behind the 5-method
//! imperative `BoardRenderer` seam on the `combined_unit` fixture at `1920×1080` and `2560×1440`:
//!   1. `TileSdfRenderer`: purpose-built `64×64`-tile analytic-SDF + even-odd scanline rasterizer
//!   2. `VelloCpuRenderer`: `vello_cpu 0.5.0` (`u8_pipeline` + `multithreading`, zero-copy `PixmapMut`)

mod png_out;
mod seam;
mod tile_sdf;
#[cfg(feature = "vello")]
mod vello_backend;

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use pcb_core::{Board, PadShape, RoutePhase, RoutingSolution};
use pcb_harness::{default_fixtures_dir, load_fixture_board, load_synthetic_kicad_fixture};
use pcb_trace::{FrameSnapshot, TimelineStore};
use tgk::{PixelRect, PixelSize};

use crate::seam::{BoardRenderer, Camera, LayerVisibility};
use crate::tile_sdf::TileSdfRenderer;
#[cfg(feature = "vello")]
use crate::vello_backend::VelloCpuRenderer;

const WARMUP_FRAMES: usize = 5;
const MEASURED_FRAMES: usize = 30;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum RendererChoice {
    TileSdf,
    #[cfg(feature = "vello")]
    VelloCpu,
    Both,
}

struct CliArgs {
    renderer: RendererChoice,
    dump_pngs: Option<PathBuf>,
    fixtures_dir: PathBuf,
    only_res: Option<(u32, u32, f64)>,
}

fn parse_args() -> CliArgs {
    let mut renderer = RendererChoice::Both;
    let mut dump_pngs = None;
    let mut fixtures_dir = default_fixtures_dir();
    let mut only_res = None;

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--renderer" => {
                let val = args.next().expect("--renderer requires a value");
                renderer = match val.as_str() {
                    "tile-sdf" => RendererChoice::TileSdf,
                    #[cfg(feature = "vello")]
                    "vello-cpu" => RendererChoice::VelloCpu,
                    "both" => RendererChoice::Both,
                    other => panic!("unknown --renderer value: {other}"),
                };
            }
            "--dump-pngs" => {
                let val = args.next().expect("--dump-pngs requires a directory path");
                dump_pngs = Some(PathBuf::from(val));
            }
            "--fixtures-dir" => {
                let val = args.next().expect("--fixtures-dir requires a path");
                fixtures_dir = PathBuf::from(val);
            }
            "--res" => {
                let val = args.next().expect("--res requires 1080p, 1440p, or both");
                only_res = match val.as_str() {
                    "1080p" => Some((1920, 1080, 16.0)),
                    "1440p" => Some((2560, 1440, 33.0)),
                    "both" => None,
                    other => panic!("unknown --res value: {other}"),
                };
            }
            other => panic!("unknown argument: {other}"),
        }
    }

    CliArgs {
        renderer,
        dump_pngs,
        fixtures_dir,
        only_res,
    }
}

struct Stats {
    p50_ms: f64,
    p95_ms: f64,
    min_ms: f64,
    max_ms: f64,
    mean_ms: f64,
}

fn compute_stats(samples: &[Duration]) -> Stats {
    let mut ms: Vec<f64> = samples.iter().map(|d| d.as_secs_f64() * 1000.0).collect();
    ms.sort_by(f64::total_cmp);
    let n = ms.len();
    let p50_ms = ms[n / 2];
    let p95_idx = ((n as f64 * 0.95).ceil() as usize)
        .saturating_sub(1)
        .min(n - 1);
    let p95_ms = ms[p95_idx];
    let min_ms = ms[0];
    let max_ms = ms[n - 1];
    let mean_ms = ms.iter().sum::<f64>() / n as f64;
    Stats {
        p50_ms,
        p95_ms,
        min_ms,
        max_ms,
        mean_ms,
    }
}

/// Build a sequence of realistic routing timeline snapshots from `combined_unit` so timeline scrub
/// exercises progressive net counts and `pour_revision` changes (`0` -> `1` -> `2`).
fn build_scrub_snapshots(base: &FrameSnapshot) -> Vec<Arc<FrameSnapshot>> {
    let total_nets = base.nets.len();
    let total_pours = base.pours.len();
    let half_pours = total_pours / 2;

    let mut frames = Vec::with_capacity(MEASURED_FRAMES);
    for i in 0..MEASURED_FRAMES {
        // Sweep net count progressively and step pour_revision across 0, 1 (half), 2 (full).
        let frac = ((i % 10) + 1) as f64 / 10.0;
        let net_count = ((total_nets as f64 * frac).round() as usize).clamp(1, total_nets);
        let (pour_rev, pours) = match i % 6 {
            0 | 1 => (0, Vec::new()),
            2 | 3 => (1, base.pours[..half_pours].to_vec()),
            _ => (2, base.pours.clone()),
        };
        frames.push(Arc::new(FrameSnapshot {
            nets: base.nets[..net_count].to_vec(),
            locked: base.locked.clone(),
            pours,
            pour_revision: pour_rev,
        }));
    }
    frames
}

/// Find a dense pad/via focal point on `board` for deep-zoom testing and visual inspection.
fn dense_focus_point_nm(board: &Board, sol: &RoutingSolution) -> (f64, f64) {
    if !sol.vias.is_empty() {
        let mut sx = 0.0_f64;
        let mut sy = 0.0_f64;
        for v in &sol.vias {
            sx += v.position.x.0 as f64;
            sy += v.position.y.0 as f64;
        }
        let n = sol.vias.len() as f64;
        (sx / n, sy / n)
    } else {
        let c = board.outline.center();
        (c.x.0 as f64, c.y.0 as f64)
    }
}

fn make_deep_zoom_camera(board: &Board, focus_nm: (f64, f64), w: u32, h: u32) -> Camera {
    let mut cam = Camera::default();
    cam.fit_board(board.outline, f64::from(w), f64::from(h));
    // Center on dense focus point and zoom in 10x.
    cam.zoom_px_per_nm *= 10.0;
    cam.pan_x_nm = focus_nm.0 - (f64::from(w) * 0.5) / cam.zoom_px_per_nm;
    cam.pan_y_nm = focus_nm.1 + (f64::from(h) * 0.5) / cam.zoom_px_per_nm;
    cam
}

fn run_suite_for_renderer(
    name: &str,
    renderer: &mut dyn BoardRenderer,
    board: &Arc<Board>,
    full_snapshot: &Arc<FrameSnapshot>,
    scrub_snapshots: &[Arc<FrameSnapshot>],
    focus_nm: (f64, f64),
    resolutions: &[(u32, u32, f64)],
) {
    let vis = LayerVisibility::for_board(board);
    renderer.set_static_board(Some(Arc::clone(board)));
    renderer.set_visibility(vis);
    renderer.set_frame(Some(Arc::clone(full_snapshot)));

    println!("\n=== Renderer: {name} ===");
    println!(
        "{:<10} {:<28} {:>9} {:>9} {:>9} {:>9} {:>9}  Gate",
        "Res", "Workload", "p50 (ms)", "p95 (ms)", "mean", "min", "max"
    );
    println!("{}", "-".repeat(98));

    for &(w, h, gate_ms) in resolutions {
        let size = PixelSize::new(w, h);
        let rect = PixelRect::from_size(size);
        let res_label = format!("{w}x{h}");

        // 1. Full-board fit
        let mut fit_cam = Camera::default();
        fit_cam.fit_board(board.outline, f64::from(w), f64::from(h));
        renderer.set_frame(Some(Arc::clone(full_snapshot)));
        renderer.set_camera(fit_cam);
        for _ in 0..WARMUP_FRAMES {
            let _ = renderer.render(size, rect).expect("render failed");
        }
        let mut samples = Vec::with_capacity(MEASURED_FRAMES);
        for _ in 0..MEASURED_FRAMES {
            let t0 = Instant::now();
            let frame = renderer.render(size, rect).expect("render failed");
            std::hint::black_box(frame.view().row(0));
            samples.push(t0.elapsed());
        }
        print_row(&res_label, "full-board fit", &compute_stats(&samples), gate_ms);

        // 2. Deep zoom (10x on dense IC/via cluster)
        let deep_cam = make_deep_zoom_camera(board, focus_nm, w, h);
        renderer.set_camera(deep_cam);
        for _ in 0..WARMUP_FRAMES {
            let _ = renderer.render(size, rect).expect("render failed");
        }
        samples.clear();
        for _ in 0..MEASURED_FRAMES {
            let t0 = Instant::now();
            let frame = renderer.render(size, rect).expect("render failed");
            std::hint::black_box(frame.view().row(0));
            samples.push(t0.elapsed());
        }
        print_row(&res_label, "deep zoom (10x)", &compute_stats(&samples), gate_ms);

        // 3. Pan sweep (3x zoom, moving camera every frame across board)
        let mut pan_cam = fit_cam;
        pan_cam.zoom_at_local_px(f64::from(w) * 0.5, f64::from(h) * 0.5, 3.0);
        renderer.set_camera(pan_cam);
        for _ in 0..WARMUP_FRAMES {
            let _ = renderer.render(size, rect).expect("render failed");
        }
        samples.clear();
        for i in 0..MEASURED_FRAMES {
            let angle = (i as f64) * std::f64::consts::TAU / (MEASURED_FRAMES as f64);
            let mut cam = pan_cam;
            cam.pan_by_px(angle.cos() * 240.0, angle.sin() * 140.0);
            let t0 = Instant::now();
            renderer.set_camera(cam);
            let frame = renderer.render(size, rect).expect("render failed");
            std::hint::black_box(frame.view().row(0));
            samples.push(t0.elapsed());
        }
        print_row(&res_label, "pan sweep (3x)", &compute_stats(&samples), gate_ms);

        // 4. Timeline scrub + pour_revision change (includes set_frame + render)
        renderer.set_camera(fit_cam);
        for s in scrub_snapshots.iter().take(WARMUP_FRAMES) {
            renderer.set_frame(Some(Arc::clone(s)));
            let _ = renderer.render(size, rect).expect("render failed");
        }
        samples.clear();
        let mut pour_change_samples = Vec::new();
        let mut prev_rev = scrub_snapshots[WARMUP_FRAMES - 1].pour_revision;
        for snap in scrub_snapshots {
            let rev_changed = snap.pour_revision != prev_rev;
            prev_rev = snap.pour_revision;
            let t0 = Instant::now();
            renderer.set_frame(Some(Arc::clone(snap)));
            let frame = renderer.render(size, rect).expect("render failed");
            std::hint::black_box(frame.view().row(0));
            let dt = t0.elapsed();
            samples.push(dt);
            if rev_changed {
                pour_change_samples.push(dt);
            }
        }
        print_row(
            &res_label,
            "timeline scrub (all)",
            &compute_stats(&samples),
            gate_ms,
        );
        if !pour_change_samples.is_empty() {
            print_row(
                &res_label,
                "  └─ pour_revision delta",
                &compute_stats(&pour_change_samples),
                gate_ms,
            );
        }
    }
}

fn print_row(res: &str, workload: &str, st: &Stats, gate_ms: f64) {
    let status = if st.p95_ms < gate_ms {
        format!("PASS (<{gate_ms:.0}ms)")
    } else {
        format!("FAIL (>={gate_ms:.0}ms)")
    };
    println!(
        "{:<10} {:<28} {:>9.2} {:>9.2} {:>9.2} {:>9.2} {:>9.2}  {}",
        res, workload, st.p50_ms, st.p95_ms, st.mean_ms, st.min_ms, st.max_ms, status
    );
}

#[cfg(feature = "vello")]
fn compare_frames(label: &str, a_rgba: &[u8], b_rgba: &[u8]) {
    assert_eq!(a_rgba.len(), b_rgba.len());
    let pixels = a_rgba.len() / 4;
    let mut abs_sum = 0u64;
    let mut diff_gt_3 = 0usize;
    let mut diff_gt_16 = 0usize;
    let mut max_diff = 0u8;
    for (pa, pb) in a_rgba
        .as_chunks::<4>()
        .0
        .iter()
        .zip(b_rgba.as_chunks::<4>().0.iter())
    {
        let mut p_max = 0u8;
        for c in 0..3 {
            let d = pa[c].abs_diff(pb[c]);
            abs_sum += u64::from(d);
            p_max = p_max.max(d);
        }
        max_diff = max_diff.max(p_max);
        if p_max > 3 {
            diff_gt_3 += 1;
        }
        if p_max > 16 {
            diff_gt_16 += 1;
        }
    }
    let mae = abs_sum as f64 / (pixels as f64 * 3.0);
    let pct_gt_3 = 100.0 * diff_gt_3 as f64 / pixels as f64;
    let pct_gt_16 = 100.0 * diff_gt_16 as f64 / pixels as f64;
    println!(
        "  Pixel parity [{label}]: MAE={mae:.2}/255, >3/255={pct_gt_3:.2}%, >16/255={pct_gt_16:.2}%, max_diff={max_diff}"
    );
}

fn dump_parity_pngs(
    dir: &Path,
    board: &Arc<Board>,
    full_snapshot: &Arc<FrameSnapshot>,
    focus_nm: (f64, f64),
    choice: RendererChoice,
) {
    std::fs::create_dir_all(dir).expect("create png output dir");
    let vis = LayerVisibility::for_board(board);
    let size = PixelSize::new(1920, 1080);
    let full_rect = PixelRect::from_size(size);
    // Simulate docked TUI chrome bands: 1 top row (32 px), 24-col left sidebar (384 px), 1 bottom row (32 px).
    let inset_rect = PixelRect::new(384, 32, 1920 - 384, 1080 - 64);

    let mut fit_cam = Camera::default();
    fit_cam.fit_board(board.outline, 1920.0, 1080.0);
    let deep_cam = make_deep_zoom_camera(board, focus_nm, 1920, 1080);
    let mut inset_cam = Camera::default();
    inset_cam.fit_board(
        board.outline,
        f64::from(inset_rect.width),
        f64::from(inset_rect.height),
    );

    let views = [
        ("full_fit", full_rect, fit_cam),
        ("deep_zoom", full_rect, deep_cam),
        ("inset_chrome", inset_rect, inset_cam),
    ];

    let mut tile_outputs: Vec<(&str, Vec<u8>)> = Vec::new();
    if matches!(choice, RendererChoice::TileSdf | RendererChoice::Both) {
        let mut r = TileSdfRenderer::new();
        r.set_static_board(Some(Arc::clone(board)));
        r.set_visibility(vis.clone());
        r.set_frame(Some(Arc::clone(full_snapshot)));
        for (label, rect, cam) in &views {
            r.set_camera(*cam);
            let frame = r.render(size, *rect).expect("tile render failed");
            let path = dir.join(format!("tile_sdf_{label}.png"));
            png_out::write_frame_png(&path, frame.view()).expect("write png failed");
            tile_outputs.push((*label, frame.view().to_straight_rgba().0));
            println!("Wrote {}", path.display());
        }
    }

    #[cfg(feature = "vello")]
    if matches!(choice, RendererChoice::VelloCpu | RendererChoice::Both) {
        let mut r = VelloCpuRenderer::new();
        r.set_static_board(Some(Arc::clone(board)));
        r.set_visibility(vis);
        r.set_frame(Some(Arc::clone(full_snapshot)));
        for (idx, (label, rect, cam)) in views.iter().enumerate() {
            r.set_camera(*cam);
            let frame = r.render(size, *rect).expect("vello render failed");
            let path = dir.join(format!("vello_cpu_{label}.png"));
            png_out::write_frame_png(&path, frame.view()).expect("write png failed");
            println!("Wrote {}", path.display());
            if let Some((_, tile_rgba)) = tile_outputs.get(idx) {
                let vello_rgba = frame.view().to_straight_rgba().0;
                compare_frames(label, tile_rgba, &vello_rgba);
            }
        }
    }
}

fn main() {
    let args = parse_args();
    let t_load = Instant::now();
    let (board, solution) = load_fixture_board(&args.fixtures_dir, "combined_unit")
        .expect("failed to load combined_unit fixture");
    let load_ms = t_load.elapsed().as_secs_f64() * 1000.0;

    let poly_pad_count = board
        .pads
        .iter()
        .filter(|p| matches!(p.shape, PadShape::Polygons(_)))
        .count();
    let pour_polys: usize = solution.zones.iter().map(|z| z.polygons.len()).sum();
    let pour_verts: usize = solution
        .zones
        .iter()
        .flat_map(|z| z.polygons.iter())
        .map(|fp| {
            fp.outer.vertices.len() + fp.holes.iter().map(|h| h.vertices.len()).sum::<usize>()
        })
        .sum();

    println!(
        "Loaded combined_unit in {load_ms:.1} ms: {} layers, {} tracks, {} pads ({} PadShape::Polygons), {} vias, {} pour zones ({} polygons, {} vertices), {} keepouts, {} cutouts",
        board.layers.len(),
        solution.tracks.len(),
        board.pads.len(),
        poly_pad_count,
        solution.vias.len(),
        solution.zones.len(),
        pour_polys,
        pour_verts,
        board.keepouts.len(),
        board.cutouts.len(),
    );

    let timeline = TimelineStore::from_static_solution(&board, &solution, RoutePhase::SignalRouting);
    let mut full_snap = timeline.frame_at(0);
    // Ensure pour_revision is non-zero when pours are present so revision transitions are distinct.
    if !full_snap.pours.is_empty() && full_snap.pour_revision == 0 {
        full_snap.pour_revision = 1;
    }

    let focus_nm = dense_focus_point_nm(&board, &solution);
    let board = Arc::new(board);
    let full_snapshot = Arc::new(full_snap);
    let scrub_snapshots = build_scrub_snapshots(&full_snapshot);

    if let Some(dir) = &args.dump_pngs {
        dump_parity_pngs(dir, &board, &full_snapshot, focus_nm, args.renderer);
        dump_custom_pad_parity(dir, &args.fixtures_dir, args.renderer);
    }

    let resolutions: Vec<(u32, u32, f64)> = match args.only_res {
        Some(r) => vec![r],
        None => vec![(1920, 1080, 16.0), (2560, 1440, 33.0)],
    };

    if matches!(args.renderer, RendererChoice::TileSdf | RendererChoice::Both) {
        let mut r = TileSdfRenderer::new();
        run_suite_for_renderer(
            "TileSdfRenderer (64x64 tile SDF + even-odd scanline, rayon)",
            &mut r,
            &board,
            &full_snapshot,
            &scrub_snapshots,
            focus_nm,
            &resolutions,
        );
    }

    #[cfg(feature = "vello")]
    if matches!(args.renderer, RendererChoice::VelloCpu | RendererChoice::Both) {
        let mut r = VelloCpuRenderer::new();
        run_suite_for_renderer(
            "VelloCpuRenderer (vello_cpu 0.5.0, u8_pipeline + multithreading)",
            &mut r,
            &board,
            &full_snapshot,
            &scrub_snapshots,
            focus_nm,
            &resolutions,
        );
    }
}

fn dump_custom_pad_parity(dir: &Path, fixtures_dir: &Path, choice: RendererChoice) {
    let synth_dir = fixtures_dir.join("synthetic");
    let fixture_name = "geometry_padstack_microvia_custom";
    let Ok(loaded) = load_synthetic_kicad_fixture(&synth_dir, fixture_name) else {
        return;
    };
    let poly_pads = loaded
        .board
        .pads
        .iter()
        .filter(|p| matches!(p.shape, PadShape::Polygons(_)))
        .count();
    let timeline = TimelineStore::from_static_solution(
        &loaded.board,
        &loaded.reference,
        RoutePhase::SignalRouting,
    );
    let snap = Arc::new(timeline.frame_at(0));
    let board = Arc::new(loaded.board);
    let vis = LayerVisibility::for_board(&board);
    let size = PixelSize::new(1280, 720);
    let rect = PixelRect::from_size(size);
    let mut cam = Camera::default();
    cam.fit_board(board.outline, 1280.0, 720.0);

    println!(
        "Loaded synthetic fixture {fixture_name} ({} pads, {} PadShape::Polygons)",
        board.pads.len(),
        poly_pads
    );

    let mut tile_rgba = None;
    if matches!(choice, RendererChoice::TileSdf | RendererChoice::Both) {
        let mut r = TileSdfRenderer::new();
        r.set_static_board(Some(Arc::clone(&board)));
        r.set_visibility(vis.clone());
        r.set_frame(Some(Arc::clone(&snap)));
        r.set_camera(cam);
        let frame = r.render(size, rect).expect("tile custom pad render failed");
        let path = dir.join("tile_sdf_custom_pads.png");
        png_out::write_frame_png(&path, frame.view()).expect("write custom pads png");
        println!("Wrote {}", path.display());
        tile_rgba = Some(frame.view().to_straight_rgba().0);
    }

    #[cfg(feature = "vello")]
    if matches!(choice, RendererChoice::VelloCpu | RendererChoice::Both) {
        let mut r = VelloCpuRenderer::new();
        r.set_static_board(Some(Arc::clone(&board)));
        r.set_visibility(vis);
        r.set_frame(Some(Arc::clone(&snap)));
        r.set_camera(cam);
        let frame = r.render(size, rect).expect("vello custom pad render failed");
        let path = dir.join("vello_cpu_custom_pads.png");
        png_out::write_frame_png(&path, frame.view()).expect("write custom pads png");
        println!("Wrote {}", path.display());
        if let Some(ref tr) = tile_rgba {
            let vr = frame.view().to_straight_rgba().0;
            compare_frames("custom_pads", tr, &vr);
        }
    }
}
