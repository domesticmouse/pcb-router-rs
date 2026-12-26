//! Standalone SVG visualizer for PCB boards, routed copper layers, debug overlays, and DRC violations.

#![warn(missing_docs)]

use std::fmt::Write as _;

use pcb_core::{
    Board, DebugOverlay, DebugPrimitive, LayerId, LayerSet, PadShape, Point, Polygon,
    RoutingSolution,
};
use pcb_drc::{DrcReport, Severity, classify_stitching_vias};

/// Policy controlling when pad name labels are rendered in SVG output.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PadLabelMode {
    /// Draw pad labels only when the board has at most `max_pads` pads.
    Auto {
        /// Maximum pad count for which labels are drawn automatically.
        max_pads: usize,
    },
    /// Always draw pad labels regardless of pad count.
    Always,
    /// Never draw pad labels.
    Never,
}

impl Default for PadLabelMode {
    fn default() -> Self {
        Self::Auto { max_pads: 64 }
    }
}

/// Configuration options for SVG rendering.
#[derive(Clone, Debug)]
pub struct SvgOptions {
    /// Target scale factor in SVG user pixels per millimeter.
    pub px_per_mm: f64,
    /// Optional cap on rendered board width/height in pixels (auto-scales large boards).
    pub max_board_px: Option<f64>,
    /// Padding around the board outline in millimeters.
    pub margin_mm: f64,
    /// Draw a subtle 1 mm reference grid inside the board outline.
    pub show_grid: bool,
    /// Policy controlling whether pad labels are rendered.
    pub pad_labels: PadLabelMode,
    /// Optional header title shown in the top banner.
    pub title: Option<String>,
}

impl Default for SvgOptions {
    fn default() -> Self {
        Self {
            px_per_mm: 24.0,
            max_board_px: Some(1200.0),
            margin_mm: 2.0,
            show_grid: true,
            pad_labels: PadLabelMode::default(),
            title: None,
        }
    }
}

/// Default color for the top copper layer (`F.Cu`, stackup index `0`).
pub const LAYER_COLOR_TOP: &str = "#ef4444";
/// Default color for the bottom copper layer (`B.Cu`, last stackup index on `>= 2` layers).
pub const LAYER_COLOR_BOTTOM: &str = "#3b82f6";
/// Repeating KiCad-inspired palette for inner copper layers (`In1.Cu`, `In2.Cu`, ...).
pub const LAYER_COLOR_INNER: [&str; 4] = ["#eab308", "#a855f7", "#14b8a6", "#ec4899"];
/// Fallback color for layers not present in the board stackup.
pub const LAYER_COLOR_UNKNOWN: &str = "#94a3b8";

/// Return the KiCad-inspired color for a copper layer at stackup `index` out of `count` layers.
///
/// - Top layer (`index == 0`): [`LAYER_COLOR_TOP`] (red)
/// - Bottom layer (`count >= 2 && index == count - 1`): [`LAYER_COLOR_BOTTOM`] (blue)
/// - Inner layers (`1..count - 1`): cycles through [`LAYER_COLOR_INNER`] (amber, purple, teal, pink)
/// - Out-of-range (`count == 0 || index >= count`): [`LAYER_COLOR_UNKNOWN`]
pub fn stackup_layer_color(index: usize, count: usize) -> &'static str {
    if count == 0 || index >= count {
        LAYER_COLOR_UNKNOWN
    } else if index == 0 {
        LAYER_COLOR_TOP
    } else if count >= 2 && index == count - 1 {
        LAYER_COLOR_BOTTOM
    } else {
        LAYER_COLOR_INNER[(index - 1) % LAYER_COLOR_INNER.len()]
    }
}

/// Return the stackup-aware KiCad-inspired color for `layer` on `board`.
///
/// Falls back to [`LAYER_COLOR_UNKNOWN`] when `layer` is not part of `board.layers`.
pub fn layer_color(board: &Board, layer: LayerId) -> &'static str {
    match board.layers.iter().position(|l| l.id == layer) {
        Some(idx) => stackup_layer_color(idx, board.layers.len()),
        None => LAYER_COLOR_UNKNOWN,
    }
}

fn escape_xml(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

fn format_polygon_points<F>(vertices: &[Point], map_pt: &F) -> String
where
    F: Fn(Point) -> (f64, f64),
{
    let mut s = String::with_capacity(vertices.len() * 14);
    for (i, &p) in vertices.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        let (x, y) = map_pt(p);
        let _ = write!(s, "{x:.2},{y:.2}");
    }
    s
}

fn append_ring_path<F>(d: &mut String, vertices: &[Point], map_pt: &F)
where
    F: Fn(Point) -> (f64, f64),
{
    if vertices.len() < 3 {
        return;
    }
    if !d.is_empty() {
        d.push(' ');
    }
    for (i, &p) in vertices.iter().enumerate() {
        let (x, y) = map_pt(p);
        if i == 0 {
            let _ = write!(d, "M {x:.2} {y:.2}");
        } else {
            let _ = write!(d, " L {x:.2} {y:.2}");
        }
    }
    d.push_str(" Z");
}

fn format_filled_polygon_path<F>(outer: &Polygon, holes: &[Polygon], map_pt: &F) -> String
where
    F: Fn(Point) -> (f64, f64),
{
    let total_verts = outer.vertices.len() + holes.iter().map(|h| h.vertices.len()).sum::<usize>();
    let mut d = String::with_capacity(total_verts * 16);
    append_ring_path(&mut d, &outer.vertices, map_pt);
    for hole in holes {
        append_ring_path(&mut d, &hole.vertices, map_pt);
    }
    d
}

/// Render a `Board` along with optional `RoutingSolution`, `DrcReport`, and `DebugOverlay`
/// into a self-contained SVG string.
///
/// Board coordinates use mathematical orientation (`+Y` upward), mapped cleanly
/// into SVG coordinates so `(outline.min.x, outline.min.y)` is bottom-left.
pub fn render_svg(
    board: &Board,
    solution: Option<&RoutingSolution>,
    drc: Option<&DrcReport>,
    debug: Option<&DebugOverlay>,
    options: &SvgOptions,
) -> String {
    let w_mm = board.outline.width().as_mm().max(1.0);
    let h_mm = board.outline.height().as_mm().max(1.0);
    let margin = options.margin_mm;
    let header_px = 34.0;
    let scale = match options.max_board_px {
        Some(cap) if cap > 0.0 => {
            let max_span = (w_mm + 2.0 * margin).max(h_mm + 2.0 * margin);
            options.px_per_mm.min(cap / max_span)
        }
        _ => options.px_per_mm,
    };

    let min_x_mm = board.outline.min.x.as_mm();
    let max_y_mm = board.outline.max.y.as_mm();

    let svg_w = ((w_mm + 2.0 * margin) * scale).max(420.0);
    let svg_h = (h_mm + 2.0 * margin) * scale + header_px;

    let map_x = |x_mm: f64| -> f64 { (x_mm - min_x_mm + margin) * scale };
    let map_y = |y_mm: f64| -> f64 { (max_y_mm - y_mm + margin) * scale + header_px };
    let map_pt = |p: Point| -> (f64, f64) { (map_x(p.x.as_mm()), map_y(p.y.as_mm())) };

    let mut svg = String::with_capacity(16 * 1024);
    let _ = writeln!(
        svg,
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {svg_w:.2} {svg_h:.2}" width="{svg_w:.0}" height="{svg_h:.0}">"#
    );

    // Background
    let _ = writeln!(
        svg,
        r##"  <rect width="100%" height="100%" fill="#0f172a"/>"##
    );

    // Header banner
    let title = options.title.as_deref().unwrap_or(&board.name);
    let status_badge = match drc {
        Some(r) => {
            let errs = r.error_count();
            let warns = r.warning_count();
            let prefix = match (errs, warns) {
                (0, 0) => "PASS".to_string(),
                (0, w) => format!("PASS ({w} warn)"),
                (e, 0) => format!("FAIL ({e} DRC)"),
                (e, w) => format!("FAIL ({e} err, {w} warn)"),
            };
            format!(
                "{prefix} | nets {}/{} | len {:.2}mm | vias {}",
                r.metrics.routed_nets,
                r.metrics.total_nets,
                r.metrics.total_wirelength_mm,
                r.metrics.via_count
            )
        }
        None => format!(
            "{} layers | {} nets | {} pads",
            board.layers.len(),
            board.nets.len(),
            board.pads.len()
        ),
    };
    let badge_color = match drc {
        Some(r) if r.error_count() == 0 && r.warning_count() == 0 => "#4ade80",
        Some(r) if r.error_count() == 0 => "#fbbf24",
        Some(_) => "#f87171",
        None => "#94a3b8",
    };

    let _ = writeln!(
        svg,
        r##"  <g id="header" font-family="ui-monospace, SFMono-Regular, Menlo, monospace">"##
    );
    let _ = writeln!(
        svg,
        r##"    <rect x="0" y="0" width="{svg_w:.2}" height="{header_px:.2}" fill="#1e293b"/>"##
    );
    let _ = writeln!(
        svg,
        r##"    <text x="12" y="22" fill="#f8fafc" font-size="13" font-weight="600">{}</text>"##,
        escape_xml(title)
    );
    let _ = writeln!(
        svg,
        r##"    <text x="{:.2}" y="22" fill="{badge_color}" font-size="12" text-anchor="end">{}</text>"##,
        svg_w - 12.0,
        escape_xml(&status_badge)
    );
    let _ = writeln!(svg, "  </g>");

    // Board substrate & outline
    let bx = map_x(board.outline.min.x.as_mm());
    let by = map_y(board.outline.max.y.as_mm());
    let bw = w_mm * scale;
    let bh = h_mm * scale;

    let outline_pts = board
        .outline_polygon
        .as_ref()
        .map(|poly| format_polygon_points(&poly.vertices, &map_pt));
    if let Some(pts) = &outline_pts {
        let _ = writeln!(
            svg,
            r#"  <defs><clipPath id="board-substrate-clip"><polygon points="{pts}"/></clipPath></defs>"#
        );
    }

    let _ = writeln!(svg, r#"  <g id="board-substrate">"#);
    if let Some(pts) = &outline_pts {
        let _ = writeln!(
            svg,
            r##"    <polygon points="{pts}" fill="#0d2219" stroke="#facc15" stroke-width="1.5"/>"##
        );
    } else {
        let _ = writeln!(
            svg,
            r##"    <rect x="{bx:.2}" y="{by:.2}" width="{bw:.2}" height="{bh:.2}" fill="#0d2219" stroke="#facc15" stroke-width="1.5"/>"##
        );
    }

    // Optional reference grid (coarsen spacing on larger boards to keep SVG lean)
    if options.show_grid {
        let step_mm = if w_mm.max(h_mm) > 80.0 {
            10.0
        } else if w_mm.max(h_mm) > 35.0 {
            5.0
        } else {
            1.0
        };
        let clip_attr = if outline_pts.is_some() {
            r#" clip-path="url(#board-substrate-clip)""#
        } else {
            ""
        };
        let _ = writeln!(
            svg,
            r##"    <g id="grid-1mm" stroke="#1f3b2e" stroke-width="0.6"{clip_attr}>"##
        );
        let x0 = (board.outline.min.x.as_mm() / step_mm).ceil() as i64;
        let x1 = (board.outline.max.x.as_mm() / step_mm).floor() as i64;
        for gx in x0..=x1 {
            let x = map_x(gx as f64 * step_mm);
            let _ = writeln!(
                svg,
                r#"      <line x1="{x:.2}" y1="{by:.2}" x2="{x:.2}" y2="{:.2}"/>"#,
                by + bh
            );
        }
        let y0 = (board.outline.min.y.as_mm() / step_mm).ceil() as i64;
        let y1 = (board.outline.max.y.as_mm() / step_mm).floor() as i64;
        for gy in y0..=y1 {
            let y = map_y(gy as f64 * step_mm);
            let _ = writeln!(
                svg,
                r#"      <line x1="{bx:.2}" y1="{y:.2}" x2="{:.2}" y2="{y:.2}"/>"#,
                bx + bw
            );
        }
        let _ = writeln!(svg, "    </g>");
    }

    // Interior board cutouts
    for cutout in &board.cutouts {
        let pts = format_polygon_points(&cutout.vertices, &map_pt);
        let _ = writeln!(
            svg,
            r##"    <polygon points="{pts}" fill="#0f172a" stroke="#facc15" stroke-width="1.3"/>"##
        );
    }
    let _ = writeln!(svg, "  </g>");

    // Optional engine debug overlays (rendered under copper so traces stay legible)
    if let Some(overlay) = debug {
        for dbg_layer in &overlay.layers {
            let _ = writeln!(svg, r#"  <g id="debug-{}">"#, escape_xml(&dbg_layer.name));
            for prim in &dbg_layer.primitives {
                match prim {
                    DebugPrimitive::Rect {
                        rect,
                        fill,
                        opacity,
                    } => {
                        let rx = map_x(rect.min.x.as_mm());
                        let ry = map_y(rect.max.y.as_mm());
                        let rw = rect.width().as_mm() * scale;
                        let rh = rect.height().as_mm() * scale;
                        let _ = writeln!(
                            svg,
                            r#"    <rect x="{rx:.2}" y="{ry:.2}" width="{rw:.2}" height="{rh:.2}" fill="{}" fill-opacity="{opacity:.2}"/>"#,
                            escape_xml(fill)
                        );
                    }
                    DebugPrimitive::Line {
                        start,
                        end,
                        color,
                        width,
                        opacity,
                    } => {
                        let (x1, y1) = map_pt(*start);
                        let (x2, y2) = map_pt(*end);
                        let sw = (width.as_mm() * scale).max(0.8);
                        let _ = writeln!(
                            svg,
                            r#"    <line x1="{x1:.2}" y1="{y1:.2}" x2="{x2:.2}" y2="{y2:.2}" stroke="{}" stroke-width="{sw:.2}" stroke-opacity="{opacity:.2}"/>"#,
                            escape_xml(color)
                        );
                    }
                    DebugPrimitive::Circle {
                        center,
                        radius,
                        color,
                        opacity,
                    } => {
                        let (cx, cy) = map_pt(*center);
                        let r = (radius.as_mm() * scale).max(1.5);
                        let _ = writeln!(
                            svg,
                            r#"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{r:.2}" fill="none" stroke="{}" stroke-opacity="{opacity:.2}" stroke-width="1.2"/>"#,
                            escape_xml(color)
                        );
                    }
                    DebugPrimitive::Label {
                        position,
                        text,
                        color,
                    } => {
                        let (x, y) = map_pt(*position);
                        let _ = writeln!(
                            svg,
                            r#"    <text x="{x:.2}" y="{y:.2}" fill="{}" font-size="9" font-family="monospace">{}</text>"#,
                            escape_xml(color),
                            escape_xml(text)
                        );
                    }
                    DebugPrimitive::Polygon {
                        outer,
                        holes,
                        fill,
                        stroke,
                        dashed,
                        opacity,
                    } => {
                        if outer.vertices.len() < 3 {
                            continue;
                        }
                        let d = format_filled_polygon_path(outer, holes, &map_pt);
                        let stroke_attr = match stroke {
                            Some(s) => format!(
                                r#" stroke="{}" stroke-opacity="{opacity:.2}" stroke-width="1.2"{}"#,
                                escape_xml(s),
                                if *dashed {
                                    r#" stroke-dasharray="4 3""#
                                } else {
                                    ""
                                }
                            ),
                            None => String::new(),
                        };
                        let _ = writeln!(
                            svg,
                            r#"    <path d="{d}" fill-rule="evenodd" fill="{}" fill-opacity="{opacity:.2}"{stroke_attr}/>"#,
                            escape_xml(fill)
                        );
                    }
                }
            }
            let _ = writeln!(svg, "  </g>");
        }
    }

    // Keepouts
    if !board.keepouts.is_empty() {
        let _ = writeln!(svg, r#"  <g id="keepouts">"#);
        for ko in &board.keepouts {
            let rx = map_x(ko.rect.min.x.as_mm());
            let ry = map_y(ko.rect.max.y.as_mm());
            let rw = ko.rect.width().as_mm() * scale;
            let rh = ko.rect.height().as_mm() * scale;
            if let Some(poly) = &ko.polygon {
                let pts = format_polygon_points(&poly.vertices, &map_pt);
                let _ = writeln!(
                    svg,
                    r##"    <polygon points="{pts}" fill="#f97316" fill-opacity="0.22" stroke="#fb923c" stroke-width="1.2" stroke-dasharray="4 3"><title>Keepout: {}</title></polygon>"##,
                    escape_xml(&ko.name)
                );
            } else {
                let _ = writeln!(
                    svg,
                    r##"    <rect x="{rx:.2}" y="{ry:.2}" width="{rw:.2}" height="{rh:.2}" fill="#f97316" fill-opacity="0.22" stroke="#fb923c" stroke-width="1.2" stroke-dasharray="4 3"><title>Keepout: {}</title></rect>"##,
                    escape_xml(&ko.name)
                );
            }
            let _ = writeln!(
                svg,
                r##"    <text x="{:.2}" y="{:.2}" fill="#fdba74" font-size="9" font-family="monospace" text-anchor="middle" dominant-baseline="middle">{}</text>"##,
                rx + rw / 2.0,
                ry + rh / 2.0,
                escape_xml(&ko.name)
            );
        }
        let _ = writeln!(svg, "  </g>");
    }

    // Filled copper zones (drawn bottom-to-top under tracks)
    if let Some(sol) = solution
        && !sol.zones.is_empty()
    {
        for layer in board.layers.iter().rev() {
            let layer_zones: Vec<_> = sol.zones.iter().filter(|z| z.layer == layer.id).collect();
            if layer_zones.is_empty() {
                continue;
            }
            let color = layer_color(board, layer.id);
            let _ = writeln!(
                svg,
                r#"  <g id="zones-{}" fill="{color}" fill-opacity="0.20" stroke="{color}" stroke-opacity="0.45" stroke-width="0.6">"#,
                escape_xml(&layer.name)
            );
            for zone in layer_zones {
                let net_name = board.net(zone.net).map(|n| n.name.as_str()).unwrap_or("?");
                for poly in &zone.polygons {
                    if poly.outer.vertices.len() < 3 {
                        continue;
                    }
                    let d = format_filled_polygon_path(&poly.outer, &poly.holes, &map_pt);
                    let _ = writeln!(
                        svg,
                        r#"    <path d="{d}" fill-rule="evenodd"><title>Zone {} on {}</title></path>"#,
                        escape_xml(net_name),
                        escape_xml(&layer.name)
                    );
                }
            }
            let _ = writeln!(svg, "  </g>");
        }
    }

    // Tracks grouped by copper layer (bottom-to-top so Top layer draws last/on top)
    if let Some(sol) = solution {
        for layer in board.layers.iter().rev() {
            let color = layer_color(board, layer.id);
            let _ = writeln!(
                svg,
                r#"  <g id="tracks-{}" stroke="{color}" stroke-linecap="round" stroke-opacity="0.9">"#,
                escape_xml(&layer.name)
            );
            for track in sol.tracks.iter().filter(|t| t.layer == layer.id) {
                let (x1, y1) = map_pt(track.start);
                let (x2, y2) = map_pt(track.end);
                let sw = (track.width.as_mm() * scale).max(1.0);
                let target_width = board.effective_trace_width(track.net);
                if track.width < target_width {
                    let _ = writeln!(
                        svg,
                        r#"    <line x1="{x1:.2}" y1="{y1:.2}" x2="{x2:.2}" y2="{y2:.2}" stroke-width="{sw:.2}" data-neckdown="true"><title>{} on {} ({:.3}mm / target {:.3}mm, neckdown)</title></line>"#,
                        track.net,
                        escape_xml(&layer.name),
                        track.width.as_mm(),
                        target_width.as_mm()
                    );
                } else {
                    let _ = writeln!(
                        svg,
                        r#"    <line x1="{x1:.2}" y1="{y1:.2}" x2="{x2:.2}" y2="{y2:.2}" stroke-width="{sw:.2}"><title>{} on {} ({:.3}mm)</title></line>"#,
                        track.net,
                        escape_xml(&layer.name),
                        track.width.as_mm()
                    );
                }
            }
            let _ = writeln!(svg, "  </g>");
        }
    }

    // Pads
    let show_labels = match options.pad_labels {
        PadLabelMode::Auto { max_pads } => board.pads.len() <= max_pads,
        PadLabelMode::Always => true,
        PadLabelMode::Never => false,
    };
    let _ = writeln!(svg, r#"  <g id="pads">"#);
    for pad in &board.pads {
        let (cx, cy) = map_pt(pad.position);
        let fill = match &pad.layers {
            LayerSet::Single(l) => layer_color(board, *l),
            LayerSet::All | LayerSet::Some(_) => "#d4a017",
        };
        let net_label = pad
            .net
            .and_then(|id| board.net(id))
            .map(|n| n.name.as_str())
            .unwrap_or("NC");

        // Math CCW +deg corresponds to SVG CW -deg because SVG +Y points downward.
        let rot_attr = if pad.rotation_mdeg % 360_000 != 0 {
            format!(
                r#" transform="rotate({:.3} {cx:.2} {cy:.2})""#,
                -pad.rotation_deg()
            )
        } else {
            String::new()
        };

        match pad.shape {
            PadShape::Circle { diameter } => {
                let r = (diameter.as_mm() * scale) / 2.0;
                let _ = writeln!(
                    svg,
                    r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{r:.2}" fill="{fill}" fill-opacity="0.92" stroke="#f8fafc" stroke-width="0.7"><title>{} ({})</title></circle>"##,
                    escape_xml(&pad.name),
                    escape_xml(net_label)
                );
            }
            PadShape::Rect { width, height } => {
                let rw = width.as_mm() * scale;
                let rh = height.as_mm() * scale;
                let _ = writeln!(
                    svg,
                    r##"    <rect x="{:.2}" y="{:.2}" width="{rw:.2}" height="{rh:.2}" rx="0.8"{rot_attr} fill="{fill}" fill-opacity="0.92" stroke="#f8fafc" stroke-width="0.7"><title>{} ({})</title></rect>"##,
                    cx - rw / 2.0,
                    cy - rh / 2.0,
                    escape_xml(&pad.name),
                    escape_xml(net_label)
                );
            }
            PadShape::Oval { width, height } => {
                let rw = width.as_mm() * scale;
                let rh = height.as_mm() * scale;
                let rx = rw.min(rh) / 2.0;
                let _ = writeln!(
                    svg,
                    r##"    <rect x="{:.2}" y="{:.2}" width="{rw:.2}" height="{rh:.2}" rx="{rx:.2}" ry="{rx:.2}"{rot_attr} fill="{fill}" fill-opacity="0.92" stroke="#f8fafc" stroke-width="0.7"><title>{} ({})</title></rect>"##,
                    cx - rw / 2.0,
                    cy - rh / 2.0,
                    escape_xml(&pad.name),
                    escape_xml(net_label)
                );
            }
            PadShape::RoundRect {
                width,
                height,
                corner_radius,
            } => {
                let rw = width.as_mm() * scale;
                let rh = height.as_mm() * scale;
                let rx = (corner_radius.as_mm() * scale).min(rw.min(rh) / 2.0);
                let _ = writeln!(
                    svg,
                    r##"    <rect x="{:.2}" y="{:.2}" width="{rw:.2}" height="{rh:.2}" rx="{rx:.2}" ry="{rx:.2}"{rot_attr} fill="{fill}" fill-opacity="0.92" stroke="#f8fafc" stroke-width="0.7"><title>{} ({})</title></rect>"##,
                    cx - rw / 2.0,
                    cy - rh / 2.0,
                    escape_xml(&pad.name),
                    escape_xml(net_label)
                );
            }
        }
        if let Some(drill) = pad.drill {
            let dr = (drill.as_mm() * scale) / 2.0;
            let _ = writeln!(
                svg,
                r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{dr:.2}" fill="#0f172a"/>"##
            );
        }
        if show_labels {
            let _ = writeln!(
                svg,
                r##"    <text x="{cx:.2}" y="{:.2}" fill="#e2e8f0" font-size="8" font-family="monospace" text-anchor="middle">{}</text>"##,
                cy - (pad.shape.bounding_radius_nm() / 1_000_000.0) * scale - 3.0,
                escape_xml(&pad.name)
            );
        }
    }
    let _ = writeln!(svg, "  </g>");

    // Vias (style Stitching Vias distinctly via pcb_drc::classify_stitching_vias even when drc: None)
    if let Some(sol) = solution
        && !sol.vias.is_empty()
    {
        let stitching_flags = classify_stitching_vias(board, sol);
        let _ = writeln!(svg, r#"  <g id="vias">"#);
        for (vi, via) in sol.vias.iter().enumerate() {
            let (cx, cy) = map_pt(via.position);
            let outer_r = (via.diameter.as_mm() * scale) / 2.0;
            let inner_r = (via.drill.as_mm() * scale) / 2.0;
            if stitching_flags.get(vi).copied().unwrap_or(false) {
                let _ = writeln!(
                    svg,
                    r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{outer_r:.2}" fill="#2dd4bf" stroke="#0f172a" stroke-width="0.7" data-via-kind="stitching"><title>Stitching Via {} ({}..={})</title></circle>"##,
                    via.net, via.start_layer, via.end_layer
                );
            } else {
                let _ = writeln!(
                    svg,
                    r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{outer_r:.2}" fill="#e2e8f0" stroke="#0f172a" stroke-width="0.7" data-via-kind="signal"><title>Via {} ({}..={})</title></circle>"##,
                    via.net, via.start_layer, via.end_layer
                );
            }
            let _ = writeln!(
                svg,
                r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{inner_r:.2}" fill="#0f172a"/>"##
            );
        }
        let _ = writeln!(svg, "  </g>");
    }

    // Ratsnest (unrouted connections)
    if let Some(report) = drc
        && !report.ratsnest.is_empty()
    {
        let _ = writeln!(
            svg,
            r##"  <g id="ratsnest" stroke="#fde047" stroke-width="1.1" stroke-dasharray="4 3" stroke-opacity="0.85">"##
        );
        for &(net, p1, p2) in &report.ratsnest {
            let (x1, y1) = map_pt(p1);
            let (x2, y2) = map_pt(p2);
            let _ = writeln!(
                svg,
                r#"    <line x1="{x1:.2}" y1="{y1:.2}" x2="{x2:.2}" y2="{y2:.2}"><title>Unrouted {net}</title></line>"#
            );
        }
        let _ = writeln!(svg, "  </g>");
    }

    // DRC warning markers (drawn underneath hard error markers)
    if let Some(report) = drc {
        let warnings: Vec<_> = report
            .violations
            .iter()
            .filter(|v| v.severity == Severity::Warning)
            .collect();
        if !warnings.is_empty() {
            let _ = writeln!(svg, r#"  <g id="drc-warnings">"#);
            for v in warnings {
                let (cx, cy) = map_pt(v.location);
                let _ = writeln!(
                    svg,
                    r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="6.5" fill="#fbbf24" fill-opacity="0.28" stroke="#f59e0b" stroke-width="1.6"><title>WARNING: {}</title></circle>"##,
                    escape_xml(&v.message)
                );
                let _ = writeln!(
                    svg,
                    r##"    <path d="M {cx:.2} {:.2} L {cx:.2} {:.2}" stroke="#fef3c7" stroke-width="1.5" stroke-linecap="round"/>"##,
                    cy - 3.2,
                    cy + 0.6
                );
                let _ = writeln!(
                    svg,
                    r##"    <circle cx="{cx:.2}" cy="{:.2}" r="0.9" fill="#fef3c7"/>"##,
                    cy + 2.8
                );
            }
            let _ = writeln!(svg, "  </g>");
        }

        let errors: Vec<_> = report
            .violations
            .iter()
            .filter(|v| v.severity == Severity::Error)
            .collect();
        if !errors.is_empty() {
            let _ = writeln!(svg, r#"  <g id="drc-violations">"#);
            for v in errors {
                let (cx, cy) = map_pt(v.location);
                let _ = writeln!(
                    svg,
                    r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="7" fill="#ef4444" fill-opacity="0.28" stroke="#ff2a2a" stroke-width="1.8"><title>{}</title></circle>"##,
                    escape_xml(&v.message)
                );
                let _ = writeln!(
                    svg,
                    r##"    <path d="M {:.2} {:.2} L {:.2} {:.2} M {:.2} {:.2} L {:.2} {:.2}" stroke="#ffffff" stroke-width="1.4"/>"##,
                    cx - 3.0,
                    cy - 3.0,
                    cx + 3.0,
                    cy + 3.0,
                    cx + 3.0,
                    cy - 3.0,
                    cx - 3.0,
                    cy + 3.0
                );
            }
            let _ = writeln!(svg, "  </g>");
        }
    }

    svg.push_str("</svg>\n");
    svg
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{LayerId, Nm, Rect, Track};
    use pcb_drc::check_drc;

    #[test]
    fn renders_svg_with_layers_and_drc_markers() {
        let mut b = Board::builder("svg_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P3",
            Point::mm(10.0, 2.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P4",
            Point::mm(10.0, 8.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 5.0),
                    end: Point::mm(18.0, 5.0),
                    width: board.rules.trace_width,
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 2.0),
                    end: Point::mm(10.0, 8.0),
                    width: board.rules.trace_width,
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let report = check_drc(&board, &sol);
        let svg = render_svg(
            &board,
            Some(&sol),
            Some(&report),
            None,
            &SvgOptions::default(),
        );

        assert!(svg.starts_with("<svg "));
        assert!(svg.ends_with("</svg>\n"));
        assert!(svg.contains(r#"id="tracks-F.Cu""#));
        assert!(svg.contains(r#"id="drc-violations""#));
        assert!(svg.contains("FAIL"));
    }

    #[test]
    fn stackup_layer_colors_distinguish_two_and_four_layer_boards() {
        let outline = Rect::from_mm(0.0, 0.0, 20.0, 10.0);

        // 1-layer board: top only, out-of-range falls back to unknown.
        assert_eq!(stackup_layer_color(0, 1), "#ef4444");
        assert_eq!(stackup_layer_color(1, 1), "#94a3b8");
        assert_eq!(stackup_layer_color(0, 0), "#94a3b8");

        // 2-layer board: F.Cu red, B.Cu blue.
        let two = Board::builder("two", outline).layers(2).build();
        assert_eq!(layer_color(&two, LayerId(0)), "#ef4444");
        assert_eq!(layer_color(&two, LayerId(1)), "#3b82f6");
        assert_eq!(layer_color(&two, LayerId(9)), "#94a3b8");

        // 4-layer board: F.Cu red, In1 amber, In2 purple, B.Cu blue (at L3).
        let four = Board::builder("four", outline).layers(4).build();
        assert_eq!(layer_color(&four, LayerId(0)), "#ef4444");
        assert_eq!(layer_color(&four, LayerId(1)), "#eab308");
        assert_eq!(layer_color(&four, LayerId(2)), "#a855f7");
        assert_eq!(layer_color(&four, LayerId(3)), "#3b82f6");

        // 7-layer board: inner layers cycle amber, purple, teal, pink, amber; bottom blue.
        assert_eq!(stackup_layer_color(1, 7), "#eab308");
        assert_eq!(stackup_layer_color(2, 7), "#a855f7");
        assert_eq!(stackup_layer_color(3, 7), "#14b8a6");
        assert_eq!(stackup_layer_color(4, 7), "#ec4899");
        assert_eq!(stackup_layer_color(5, 7), "#eab308");
        assert_eq!(stackup_layer_color(6, 7), "#3b82f6");

        // Rendered SVG on 4-layer board colors B.Cu blue and In1.Cu amber (not B.Cu amber!).
        let sol = RoutingSolution::new();
        let svg4 = render_svg(&four, Some(&sol), None, None, &SvgOptions::default());
        assert!(svg4.contains(r##"id="tracks-F.Cu" stroke="#ef4444""##));
        assert!(svg4.contains(r##"id="tracks-In1.Cu" stroke="#eab308""##));
        assert!(svg4.contains(r##"id="tracks-In2.Cu" stroke="#a855f7""##));
        assert!(svg4.contains(r##"id="tracks-B.Cu" stroke="#3b82f6""##));

        // Rendered SVG on 2-layer board colors F.Cu red and B.Cu blue.
        let svg2 = render_svg(&two, Some(&sol), None, None, &SvgOptions::default());
        assert!(svg2.contains(r##"id="tracks-F.Cu" stroke="#ef4444""##));
        assert!(svg2.contains(r##"id="tracks-B.Cu" stroke="#3b82f6""##));
    }

    #[test]
    fn reference_grid_clips_to_board_substrate_polygon() {
        let rect_board = Board::builder("rect_board", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).build();
        let rect_svg = render_svg(&rect_board, None, None, None, &SvgOptions::default());
        assert!(!rect_svg.contains("<clipPath"));
        assert!(!rect_svg.contains("clip-path="));
        assert!(rect_svg.contains(r#"id="grid-1mm""#));

        let l_poly = pcb_core::Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 5.0),
            Point::mm(10.0, 5.0),
            Point::mm(10.0, 10.0),
            Point::mm(0.0, 10.0),
        ]);
        let l_board = Board::builder("l_board", Rect::from_mm(0.0, 0.0, 20.0, 10.0))
            .outline_polygon(l_poly)
            .build();
        let l_svg = render_svg(&l_board, None, None, None, &SvgOptions::default());
        assert!(l_svg.contains(r#"<defs><clipPath id="board-substrate-clip"><polygon points=""#));
        assert!(l_svg.contains("</clipPath></defs>"));
        assert!(
            l_svg.contains(r##"id="grid-1mm" stroke="#1f3b2e" stroke-width="0.6" clip-path="url(#board-substrate-clip)""##),
            "expected grid-1mm to reference #board-substrate-clip, got:\n{l_svg}"
        );
    }

    #[test]
    fn pad_label_mode_controls_pad_text_emission() {
        assert_eq!(PadLabelMode::default(), PadLabelMode::Auto { max_pads: 64 });
        assert_eq!(
            SvgOptions::default().pad_labels,
            PadLabelMode::Auto { max_pads: 64 }
        );

        let make_board = |pad_count: usize| {
            let mut b = Board::builder("pads_test", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
            let n1 = b.add_net("N1");
            for i in 0..pad_count {
                let x = 2.0 + (i % 10) as f64 * 3.0;
                let y = 2.0 + (i / 10) as f64 * 3.0;
                b.add_smd_circle_pad(
                    format!("PAD_{i}"),
                    Point::mm(x, y),
                    Nm::from_mm(1.0),
                    LayerId::TOP,
                    Some(n1),
                );
            }
            b.build()
        };

        fn pads_group(svg: &str) -> &str {
            let start = svg.find(r#"<g id="pads">"#).expect("missing pads group");
            let rest = &svg[start..];
            let end = rest.find("  </g>").expect("unclosed pads group");
            &rest[..end]
        }

        // Auto boundary: 64 pads -> labels shown; 65 pads -> labels hidden.
        let b64 = make_board(64);
        let svg64 = render_svg(&b64, None, None, None, &SvgOptions::default());
        assert!(pads_group(&svg64).contains(">PAD_0</text>"));
        assert!(pads_group(&svg64).contains(">PAD_63</text>"));

        let b65 = make_board(65);
        let svg65_auto = render_svg(&b65, None, None, None, &SvgOptions::default());
        assert!(!pads_group(&svg65_auto).contains("<text "));

        // Always (>64 pads): labels shown even at 65 pads.
        let opts_always = SvgOptions {
            pad_labels: PadLabelMode::Always,
            ..SvgOptions::default()
        };
        let svg65_always = render_svg(&b65, None, None, None, &opts_always);
        assert!(pads_group(&svg65_always).contains(">PAD_0</text>"));
        assert!(pads_group(&svg65_always).contains(">PAD_64</text>"));

        // Never (<=64 pads): labels hidden even on a small 2-pad board.
        let b2 = make_board(2);
        let opts_never = SvgOptions {
            pad_labels: PadLabelMode::Never,
            ..SvgOptions::default()
        };
        let svg2_never = render_svg(&b2, None, None, None, &opts_never);
        assert!(!pads_group(&svg2_never).contains("<text "));

        // Custom Auto threshold: max_pads=1 hides labels on 2-pad board, max_pads=2 shows them.
        let opts_auto_1 = SvgOptions {
            pad_labels: PadLabelMode::Auto { max_pads: 1 },
            ..SvgOptions::default()
        };
        assert!(!pads_group(&render_svg(&b2, None, None, None, &opts_auto_1)).contains("<text "));
        let opts_auto_2 = SvgOptions {
            pad_labels: PadLabelMode::Auto { max_pads: 2 },
            ..SvgOptions::default()
        };
        assert!(
            pads_group(&render_svg(&b2, None, None, None, &opts_auto_2)).contains(">PAD_1</text>")
        );
    }

    #[test]
    fn renders_hole_aware_zones_and_debug_polygon_primitives_with_evenodd_paths() {
        let mut b = Board::builder("zone_svg", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let board = b.build();

        let outer = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 18.0, 18.0));
        let hole = Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0));
        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![pcb_core::FilledPolygon::new(
                    outer.clone(),
                    vec![hole.clone()],
                )],
            }],
        };

        let mut dbg_layer = pcb_core::DebugLayer::new("dead-copper");
        dbg_layer.primitives.push(DebugPrimitive::Polygon {
            outer,
            holes: vec![hole],
            fill: "none".to_string(),
            stroke: Some("#f59e0b".to_string()),
            dashed: true,
            opacity: 0.75,
        });
        let mut overlay = DebugOverlay::new();
        overlay.push_layer(dbg_layer);

        let svg = render_svg(
            &board,
            Some(&sol),
            None,
            Some(&overlay),
            &SvgOptions::default(),
        );
        assert!(svg.contains(r#"id="zones-B.Cu""#));
        assert!(svg.contains(r#"fill-rule="evenodd"><title>Zone GND on B.Cu</title></path>"#));
        assert!(svg.contains(r#"id="debug-dead-copper""#));
        assert!(svg.contains(r##"fill-rule="evenodd" fill="none" fill-opacity="0.75" stroke="#f59e0b" stroke-opacity="0.75" stroke-width="1.2" stroke-dasharray="4 3"/>"##));
    }

    #[test]
    fn renders_stitching_vias_without_drc_and_distinguishes_warning_vs_error_markers() {
        use pcb_core::{FilledPolygon, FilledZone, FilledZoneKind, Layer, LayerRole, Via};
        use pcb_drc::{DrcViolation, ViolationKind};

        let mut b =
            Board::builder("stitch_warn_svg", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 3.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "G2",
            Point::mm(17.0, 3.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "S1",
            Point::mm(3.0, 17.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "S2",
            Point::mm(17.0, 17.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(sig),
        );
        let mut board = b.build();
        board.layers[1] = Layer::with_role(LayerId(1), "B.Cu", LayerRole::Power);

        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: sig,
                    layer: LayerId(0),
                    start: Point::mm(3.0, 17.0),
                    end: Point::mm(10.0, 17.0),
                    width: board.rules.trace_width,
                },
                Track {
                    net: sig,
                    layer: LayerId(1),
                    start: Point::mm(10.0, 17.0),
                    end: Point::mm(17.0, 17.0),
                    width: board.rules.trace_width,
                },
            ],
            vias: vec![
                // Signal via for SIG at (10, 17)
                Via {
                    net: sig,
                    position: Point::mm(10.0, 17.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
                // Stitching via for GND at (10, 5) touching both F.Cu and B.Cu GND pours
                Via {
                    net: gnd,
                    position: Point::mm(10.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
            ],
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                        2.0, 2.0, 18.0, 10.0,
                    )))],
                },
                FilledZone {
                    net: gnd,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                        2.0, 2.0, 18.0, 10.0,
                    )))],
                },
            ],
        };

        // 1. Even with drc: None, stitching via is styled distinctly from signal via.
        let svg_no_drc = render_svg(&board, Some(&sol), None, None, &SvgOptions::default());
        assert!(svg_no_drc.contains(r#"data-via-kind="stitching"><title>Stitching Via"#));
        assert!(svg_no_drc.contains(r#"data-via-kind="signal"><title>Via"#));

        // 2. Warning-only DRC report -> PASS (1 warn) header + drc-warnings group (no drc-violations).
        let report_warn = check_drc(&board, &sol);
        assert!(report_warn.is_clean());
        assert_eq!(report_warn.warning_count(), 1);
        let svg_warn = render_svg(
            &board,
            Some(&sol),
            Some(&report_warn),
            None,
            &SvgOptions::default(),
        );
        assert!(svg_warn.contains("PASS (1 warn)"));
        assert!(svg_warn.contains(r#"id="drc-warnings""#));
        assert!(!svg_warn.contains(r#"id="drc-violations""#));

        // 3. Mixed Error + Warning report -> FAIL (1 err, 1 warn) + both marker groups.
        let mut report_mixed = report_warn.clone();
        report_mixed.violations.push(DrcViolation {
            severity: Severity::Error,
            kind: ViolationKind::BoardEdge {
                actual_nm: 0,
                required_nm: 500_000,
                layer: LayerId(0),
                item: "track#0".into(),
            },
            location: Point::mm(1.0, 1.0),
            message: "synthetic error".into(),
        });
        let svg_mixed = render_svg(
            &board,
            Some(&sol),
            Some(&report_mixed),
            None,
            &SvgOptions::default(),
        );
        assert!(svg_mixed.contains("FAIL (1 err, 1 warn)"));
        assert!(svg_mixed.contains(r#"id="drc-warnings""#));
        assert!(svg_mixed.contains(r#"id="drc-violations""#));
    }

    #[test]
    fn renders_neckdown_attribute_and_enriched_title_only_on_under_target_tracks() {
        let mut b = Board::builder("svg_neckdown", Rect::from_mm(0.0, 0.0, 20.0, 12.0));
        let vcc = b.add_net_with_rules("VCC", Some(Nm::from_mm(0.80)), None);
        let sig = b.add_net("SIG");
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                // Under-target neckdown stub on wide net VCC (0.25mm < 0.80mm target)
                Track {
                    net: vcc,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 4.0),
                    end: Point::mm(4.0, 4.0),
                    width: Nm::from_mm(0.25),
                },
                // Full-width trunk on wide net VCC (0.80mm == 0.80mm target)
                Track {
                    net: vcc,
                    layer: LayerId::TOP,
                    start: Point::mm(4.0, 4.0),
                    end: Point::mm(18.0, 4.0),
                    width: Nm::from_mm(0.80),
                },
                // Full-width track on normal signal net SIG (0.25mm == 0.25mm target)
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(2.0, 8.0),
                    end: Point::mm(18.0, 8.0),
                    width: board.rules.trace_width,
                },
            ],
            vias: vec![],
            zones: vec![],
        };

        let svg = render_svg(&board, Some(&sol), None, None, &SvgOptions::default());

        // Layer-coded color is preserved on the tracks group.
        assert!(svg.contains(r##"id="tracks-F.Cu" stroke="#ef4444""##));

        // Neckdown track carries data-neckdown="true" and enriched target-width title.
        assert!(
            svg.contains(&format!(
                r#"data-neckdown="true"><title>{vcc} on F.Cu (0.250mm / target 0.800mm, neckdown)</title></line>"#
            )),
            "expected neckdown attribute and enriched title in SVG:\n{svg}"
        );
        assert_eq!(
            svg.matches(r#"data-neckdown="true""#).count(),
            1,
            "only the single under-target track should carry data-neckdown"
        );

        // Full-width tracks keep standard title and omit data-neckdown.
        assert!(
            svg.contains(&format!(
                r#"><title>{vcc} on F.Cu (0.800mm)</title></line>"#
            )),
            "expected standard title on full-width VCC trunk"
        );
        assert!(
            svg.contains(&format!(
                r#"><title>{sig} on F.Cu (0.250mm)</title></line>"#
            )),
            "expected standard title on full-width SIG track"
        );
    }
}
