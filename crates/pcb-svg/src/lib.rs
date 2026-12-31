//! Standalone SVG visualizer for PCB boards, routed copper layers, debug overlays, and DRC violations.

#![warn(missing_docs)]

use std::fmt::Write as _;

use pcb_core::{
    Board, DebugOverlay, DebugPrimitive, LayerSet, Pad, PadShape, Point, Polygon, RoutingSolution,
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

pub use pcb_core::{
    LAYER_COLOR_BOTTOM, LAYER_COLOR_INNER, LAYER_COLOR_TOP, LAYER_COLOR_UNKNOWN, layer_color,
    stackup_layer_color,
};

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

fn write_pad_shape<F>(
    svg: &mut String,
    board: &Board,
    pad: &Pad,
    fill: &str,
    scale: f64,
    map_pt: &F,
) where
    F: Fn(Point) -> (f64, f64),
{
    let (cx, cy) = map_pt(pad.copper_center());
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

    match &pad.shape {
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
        PadShape::Polygons(_) => {
            if let Some(world_polys) = pad.world_polygons() {
                for poly in &world_polys {
                    if poly.vertices.len() < 3 {
                        continue;
                    }
                    let mut pts = String::new();
                    for (i, &v) in poly.vertices.iter().enumerate() {
                        if i > 0 {
                            pts.push(' ');
                        }
                        let (vx, vy) = map_pt(v);
                        let _ = write!(pts, "{vx:.2},{vy:.2}");
                    }
                    let _ = writeln!(
                        svg,
                        r##"    <polygon points="{pts}" fill="{fill}" fill-opacity="0.92" stroke="#f8fafc" stroke-width="0.7"><title>{} ({})</title></polygon>"##,
                        escape_xml(&pad.name),
                        escape_xml(net_label)
                    );
                }
            }
        }
    }
}

const HEADER_SINGLE_ROW_PX: f64 = 34.0;
const HEADER_STACKED_PX: f64 = 52.0;
const HEADER_HORIZONTAL_BUDGET_MARGIN_PX: f64 = 32.0;
const HEADER_TITLE_CHAR_PX: f64 = 8.0;
const HEADER_BADGE_CHAR_PX: f64 = 7.4;

fn should_stack_header(title: &str, status_badge: &str, svg_w: f64) -> bool {
    let estimated_text_w = title.chars().count() as f64 * HEADER_TITLE_CHAR_PX
        + status_badge.chars().count() as f64 * HEADER_BADGE_CHAR_PX;
    estimated_text_w > svg_w - HEADER_HORIZONTAL_BUDGET_MARGIN_PX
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

    // Header banner text & layout (stack into two rows on narrow boards to prevent overlap)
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
    let stacked_header = should_stack_header(title, &status_badge, svg_w);
    let header_px = if stacked_header {
        HEADER_STACKED_PX
    } else {
        HEADER_SINGLE_ROW_PX
    };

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

    let _ = writeln!(
        svg,
        r##"  <g id="header" font-family="ui-monospace, SFMono-Regular, Menlo, monospace">"##
    );
    let _ = writeln!(
        svg,
        r##"    <rect x="0" y="0" width="{svg_w:.2}" height="{header_px:.2}" fill="#1e293b"/>"##
    );
    if stacked_header {
        let _ = writeln!(
            svg,
            r##"    <text x="12" y="20" fill="#f8fafc" font-size="13" font-weight="600">{}</text>"##,
            escape_xml(title)
        );
        let _ = writeln!(
            svg,
            r##"    <text x="12" y="40" fill="{badge_color}" font-size="12">{}</text>"##,
            escape_xml(&status_badge)
        );
    } else {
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
    }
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

    // Copper layers rendered bottom-to-top so upper-layer copper never hides under lower-layer pads:
    // for each layer: zones-{layer} -> tracks-{layer} -> SMD & partial-layer pads on {layer}.
    for layer in board.layers.iter().rev() {
        let color = layer_color(board, layer.id);

        if let Some(sol) = solution {
            let mut layer_zones = sol.zones.iter().filter(|z| z.layer == layer.id).peekable();
            if layer_zones.peek().is_some() {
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

        let mut layer_pads = board
            .pads
            .iter()
            .filter(|pad| match &pad.layers {
                LayerSet::Single(l) => *l == layer.id,
                LayerSet::Some(ls) => ls.contains(&layer.id),
                LayerSet::All => false,
            })
            .peekable();
        if layer_pads.peek().is_some() {
            let _ = writeln!(svg, r#"  <g id="pads-{}">"#, escape_xml(&layer.name));
            for pad in layer_pads {
                write_pad_shape(&mut svg, board, pad, color, scale, &map_pt);
            }
            let _ = writeln!(svg, "  </g>");
        }
    }

    // Through-hole pads (LayerSet::All annular rings) rendered above all copper layers.
    let mut tht_pads = board
        .pads
        .iter()
        .filter(|pad| matches!(pad.layers, LayerSet::All))
        .peekable();
    if tht_pads.peek().is_some() {
        let _ = writeln!(svg, r#"  <g id="pads-tht">"#);
        for pad in tht_pads {
            write_pad_shape(&mut svg, board, pad, "#d4a017", scale, &map_pt);
        }
        let _ = writeln!(svg, "  </g>");
    }

    // Pad drills (THT + NPTH + any drilled partial-layer pads) punch through all copper layers.
    let mut drilled_pads = board
        .pads
        .iter()
        .filter_map(|pad| pad.drill.map(|drill| (pad, drill)))
        .peekable();
    if drilled_pads.peek().is_some() {
        let _ = writeln!(svg, r#"  <g id="pad-drills">"#);
        for (pad, drill) in drilled_pads {
            let (cx, cy) = map_pt(pad.position);
            match drill {
                pcb_core::DrillShape::Circle(d) => {
                    let dr = (d.as_mm() * scale) / 2.0;
                    let _ = writeln!(
                        svg,
                        r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{dr:.2}" fill="#0f172a"/>"##
                    );
                }
                pcb_core::DrillShape::Oval { width, height } => {
                    let rw = width.as_mm() * scale;
                    let rh = height.as_mm() * scale;
                    let rx = rw.min(rh) / 2.0;
                    let rot_attr = if pad.rotation_mdeg % 360_000 != 0 {
                        format!(
                            r#" transform="rotate({:.3} {cx:.2} {cy:.2})""#,
                            -pad.rotation_deg()
                        )
                    } else {
                        String::new()
                    };
                    let _ = writeln!(
                        svg,
                        r##"    <rect x="{:.2}" y="{:.2}" width="{rw:.2}" height="{rh:.2}" rx="{rx:.2}" ry="{rx:.2}"{rot_attr} fill="#0f172a"/>"##,
                        cx - rw / 2.0,
                        cy - rh / 2.0,
                    );
                }
            }
        }
        let _ = writeln!(svg, "  </g>");
    }

    // Pad labels rendered above all copper and drills.
    let show_labels = match options.pad_labels {
        PadLabelMode::Auto { max_pads } => board.pads.len() <= max_pads,
        PadLabelMode::Always => true,
        PadLabelMode::Never => false,
    };
    if show_labels && !board.pads.is_empty() {
        let _ = writeln!(svg, r#"  <g id="pad-labels">"#);
        for pad in &board.pads {
            let (cx, cy) = map_pt(pad.copper_center());
            let _ = writeln!(
                svg,
                r##"    <text x="{cx:.2}" y="{:.2}" fill="#e2e8f0" font-size="8" font-family="monospace" text-anchor="middle">{}</text>"##,
                cy - (pad.shape.bounding_radius_nm() / 1_000_000.0) * scale - 3.0,
                escape_xml(&pad.name)
            );
        }
        let _ = writeln!(svg, "  </g>");
    }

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

        // Re-exported helpers match pcb_core directly.
        for idx in 0..=4 {
            assert_eq!(
                layer_color(&four, LayerId(idx)),
                pcb_core::layer_color(&four, LayerId(idx))
            );
            assert_eq!(
                stackup_layer_color(idx as usize, 4),
                pcb_core::stackup_layer_color(idx as usize, 4)
            );
        }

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

        fn pad_labels_group(svg: &str) -> Option<&str> {
            let start = svg.find(r#"<g id="pad-labels">"#)?;
            let rest = &svg[start..];
            let end = rest.find("  </g>").expect("unclosed pad-labels group");
            Some(&rest[..end])
        }

        // Auto boundary: 64 pads -> labels shown; 65 pads -> labels hidden.
        let b64 = make_board(64);
        let svg64 = render_svg(&b64, None, None, None, &SvgOptions::default());
        let labels64 = pad_labels_group(&svg64).expect("expected pad-labels at 64 pads");
        assert!(labels64.contains(">PAD_0</text>"));
        assert!(labels64.contains(">PAD_63</text>"));

        let b65 = make_board(65);
        let svg65_auto = render_svg(&b65, None, None, None, &SvgOptions::default());
        assert!(pad_labels_group(&svg65_auto).is_none());
        assert!(!svg65_auto.contains(">PAD_0</text>"));

        // Always (>64 pads): labels shown even at 65 pads.
        let opts_always = SvgOptions {
            pad_labels: PadLabelMode::Always,
            ..SvgOptions::default()
        };
        let svg65_always = render_svg(&b65, None, None, None, &opts_always);
        let labels65 = pad_labels_group(&svg65_always).expect("expected pad-labels with Always");
        assert!(labels65.contains(">PAD_0</text>"));
        assert!(labels65.contains(">PAD_64</text>"));

        // Never (<=64 pads): labels hidden even on a small 2-pad board.
        let b2 = make_board(2);
        let opts_never = SvgOptions {
            pad_labels: PadLabelMode::Never,
            ..SvgOptions::default()
        };
        let svg2_never = render_svg(&b2, None, None, None, &opts_never);
        assert!(pad_labels_group(&svg2_never).is_none());
        assert!(!svg2_never.contains(">PAD_0</text>"));

        // Custom Auto threshold: max_pads=1 hides labels on 2-pad board, max_pads=2 shows them.
        let opts_auto_1 = SvgOptions {
            pad_labels: PadLabelMode::Auto { max_pads: 1 },
            ..SvgOptions::default()
        };
        let svg2_auto_1 = render_svg(&b2, None, None, None, &opts_auto_1);
        assert!(pad_labels_group(&svg2_auto_1).is_none());
        assert!(!svg2_auto_1.contains(">PAD_0</text>"));
        let opts_auto_2 = SvgOptions {
            pad_labels: PadLabelMode::Auto { max_pads: 2 },
            ..SvgOptions::default()
        };
        assert!(
            pad_labels_group(&render_svg(&b2, None, None, None, &opts_auto_2))
                .expect("expected pad-labels at max_pads=2")
                .contains(">PAD_1</text>")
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
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                // Stitching via for GND at (10, 5) touching both F.Cu and B.Cu GND pours
                Via {
                    net: gnd,
                    position: Point::mm(10.0, 5.0),
                    diameter: board.rules.via_diameter,
                    drill: board.rules.via_drill,
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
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

        // 2. Warning-only DRC report (1 LayerRoleViolation + 2 ReferencePlaneVoid over y=17) ->
        //    PASS (3 warn) header + drc-warnings group (no drc-violations).
        let report_warn = check_drc(&board, &sol);
        assert!(report_warn.is_clean());
        assert_eq!(report_warn.warning_count(), 3);
        assert_eq!(
            report_warn
                .violations
                .iter()
                .filter(|v| matches!(v.kind, ViolationKind::ReferencePlaneVoid { .. }))
                .count(),
            2
        );
        let svg_warn = render_svg(
            &board,
            Some(&sol),
            Some(&report_warn),
            None,
            &SvgOptions::default(),
        );
        assert!(svg_warn.contains("PASS (3 warn)"));
        assert!(svg_warn.contains(r#"id="drc-warnings""#));
        assert!(!svg_warn.contains(r#"id="drc-violations""#));

        // 3. Mixed Error + Warning report -> FAIL (1 err, 3 warn) + both marker groups.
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
        assert!(svg_mixed.contains("FAIL (1 err, 3 warn)"));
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

    #[test]
    fn renders_copper_layers_bottom_to_top_with_per_layer_pads_and_post_copper_overlays() {
        use pcb_core::{FilledPolygon, FilledZone, FilledZoneKind, Via};
        use pcb_drc::{DrcViolation, RouteMetrics, ViolationKind};

        let mut b = Board::builder("zorder_4l", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
        let n1 = b.add_net("N1");
        let gnd = b.add_net("GND");

        // SMD pad on B.Cu (L3)
        b.add_smd_circle_pad(
            "B_SMD",
            Point::mm(4.0, 4.0),
            Nm::from_mm(1.2),
            LayerId(3),
            Some(n1),
        );
        // SMD pad on F.Cu (L0)
        b.add_smd_circle_pad(
            "F_SMD",
            Point::mm(26.0, 4.0),
            Nm::from_mm(1.2),
            LayerId(0),
            Some(n1),
        );
        // Partial-layer drilled pad present on In1.Cu (L1) and F.Cu (L0) only
        b.add_pad(
            "PARTIAL_DRILL",
            Point::mm(10.0, 10.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.6),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(1)]),
            Some(n1),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        );
        // Through-Hole Pad (THT) spanning all copper layers
        b.add_tht_pad(
            "THT1",
            Point::mm(18.0, 10.0),
            Nm::from_mm(1.8),
            Nm::from_mm(0.9),
            Some(gnd),
        );
        // Non-Plated Through-Hole (NPTH): unconnected LayerSet::All with drill == diameter
        b.add_pad(
            "NPTH1",
            Point::mm(24.0, 16.0),
            PadShape::Circle {
                diameter: Nm::from_mm(3.0),
            },
            0,
            LayerSet::All,
            None,
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(3.0))),
        );
        let board = b.build();

        let make_zone = |layer: LayerId| FilledZone {
            net: gnd,
            layer,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                2.0, 2.0, 28.0, 18.0,
            )))],
        };
        let make_track = |layer: LayerId, y: f64| Track {
            net: n1,
            layer,
            start: Point::mm(4.0, y),
            end: Point::mm(26.0, y),
            width: board.rules.trace_width,
        };

        let sol = RoutingSolution {
            tracks: vec![
                make_track(LayerId(0), 6.0),
                make_track(LayerId(1), 8.0),
                make_track(LayerId(2), 12.0),
                make_track(LayerId(3), 14.0),
            ],
            vias: vec![Via {
                net: n1,
                position: Point::mm(15.0, 6.0),
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            }],
            zones: vec![
                make_zone(LayerId(0)),
                make_zone(LayerId(1)),
                make_zone(LayerId(2)),
                make_zone(LayerId(3)),
            ],
        };

        let report = DrcReport {
            violations: vec![
                DrcViolation {
                    severity: Severity::Warning,
                    kind: ViolationKind::BoardEdge {
                        actual_nm: 250_000,
                        required_nm: 500_000,
                        layer: LayerId(3),
                        item: "zone#0".into(),
                    },
                    location: Point::mm(5.0, 15.0),
                    message: "synthetic warning".into(),
                },
                DrcViolation {
                    severity: Severity::Error,
                    kind: ViolationKind::BoardEdge {
                        actual_nm: 0,
                        required_nm: 500_000,
                        layer: LayerId(0),
                        item: "track#0".into(),
                    },
                    location: Point::mm(1.0, 1.0),
                    message: "synthetic error".into(),
                },
            ],
            ratsnest: vec![(n1, Point::mm(4.0, 4.0), Point::mm(26.0, 4.0))],
            metrics: RouteMetrics::default(),
        };

        let svg = render_svg(
            &board,
            Some(&sol),
            Some(&report),
            None,
            &SvgOptions::default(),
        );

        let group_slice = |id: &str| -> &str {
            let needle = format!(r#"<g id="{id}""#);
            let start = svg
                .find(&needle)
                .unwrap_or_else(|| panic!("missing group {id} in SVG:\n{svg}"));
            let rest = &svg[start..];
            let end = rest
                .find("  </g>")
                .unwrap_or_else(|| panic!("unclosed group {id}"));
            &rest[..end]
        };

        // 1. Strict bottom-to-top copper layer ordering, followed by post-copper overlays.
        let ordered_ids = [
            "zones-B.Cu",
            "tracks-B.Cu",
            "pads-B.Cu",
            "zones-In2.Cu",
            "tracks-In2.Cu",
            "zones-In1.Cu",
            "tracks-In1.Cu",
            "pads-In1.Cu",
            "zones-F.Cu",
            "tracks-F.Cu",
            "pads-F.Cu",
            "pads-tht",
            "pad-drills",
            "pad-labels",
            "vias",
            "ratsnest",
            "drc-warnings",
            "drc-violations",
        ];
        let mut prev_pos = 0usize;
        for id in ordered_ids {
            let needle = format!(r#"<g id="{id}""#);
            let pos = svg
                .find(&needle)
                .unwrap_or_else(|| panic!("missing group {id} in SVG:\n{svg}"));
            assert!(
                pos > prev_pos,
                "expected <g id=\"{id}\"> (offset {pos}) after previous group (offset {prev_pos})"
            );
            prev_pos = pos;
        }

        // In2.Cu has no SMD or partial-layer pads, so no empty pads-In2.Cu group is emitted.
        assert!(!svg.contains(r#"<g id="pads-In2.Cu""#));

        // 2. Per-layer pad membership and stackup layer colors.
        let pads_b = group_slice("pads-B.Cu");
        assert!(pads_b.contains(r##"fill="#3b82f6""##));
        assert!(pads_b.contains("<title>B_SMD (N1)</title>"));
        assert!(!pads_b.contains("PARTIAL_DRILL"));
        assert!(!pads_b.contains("THT1"));

        let pads_in1 = group_slice("pads-In1.Cu");
        assert!(pads_in1.contains(r##"fill="#eab308""##));
        assert!(pads_in1.contains("<title>PARTIAL_DRILL (N1)</title>"));
        assert!(!pads_in1.contains("B_SMD"));
        assert!(!pads_in1.contains("F_SMD"));

        let pads_f = group_slice("pads-F.Cu");
        assert!(pads_f.contains(r##"fill="#ef4444""##));
        assert!(pads_f.contains("<title>F_SMD (N1)</title>"));
        assert!(pads_f.contains("<title>PARTIAL_DRILL (N1)</title>"));
        assert!(!pads_f.contains("B_SMD"));
        assert!(!pads_f.contains("THT1"));

        // 3. THT + NPTH annular rings live in pads-tht in gold; drills live in pad-drills.
        let pads_tht = group_slice("pads-tht");
        assert!(pads_tht.contains(r##"fill="#d4a017""##));
        assert!(pads_tht.contains("<title>THT1 (GND)</title>"));
        assert!(pads_tht.contains("<title>NPTH1 (NC)</title>"));
        assert!(!pads_tht.contains("PARTIAL_DRILL"));
        assert!(!pads_tht.contains("B_SMD"));

        let pad_drills = group_slice("pad-drills");
        assert_eq!(
            pad_drills.matches(r##"fill="#0f172a"/>"##).count(),
            3,
            "expected drills for PARTIAL_DRILL, THT1, and NPTH1 in pad-drills:\n{pad_drills}"
        );

        // 4. Pad labels are emitted once per pad after all copper and drills.
        let pad_labels = group_slice("pad-labels");
        for name in ["B_SMD", "F_SMD", "PARTIAL_DRILL", "THT1", "NPTH1"] {
            assert_eq!(
                pad_labels.matches(&format!(">{name}</text>")).count(),
                1,
                "expected exactly one label for {name} in pad-labels:\n{pad_labels}"
            );
        }
    }

    #[test]
    fn switches_to_stacked_two_row_header_on_narrow_boards_when_text_would_collide() {
        use pcb_drc::RouteMetrics;

        fn header_group(svg: &str) -> &str {
            let start = svg.find(r#"<g id="header""#).expect("missing header group");
            let rest = &svg[start..];
            let end = rest.find("  </g>").expect("unclosed header group");
            &rest[..end]
        }

        // Narrow tall Eurorack-style board (20mm x 100mm): auto-scales so svg_w clamps to 420.0.
        let narrow = Board::builder("envelope_follower", Rect::from_mm(0.0, 0.0, 20.0, 100.0))
            .layers(2)
            .build();
        let drc = DrcReport {
            violations: vec![],
            ratsnest: vec![],
            metrics: RouteMetrics {
                total_nets: 12,
                routed_nets: 12,
                total_wirelength_mm: 140.0,
                via_count: 4,
                ..RouteMetrics::default()
            },
        };

        // 1. Short title without DRC on narrow board fits in single row (34.0 px).
        let short_opts = SvgOptions {
            title: Some("ef".to_string()),
            ..SvgOptions::default()
        };
        let svg_single = render_svg(&narrow, None, None, None, &short_opts);
        let hdr_single = header_group(&svg_single);
        assert!(
            hdr_single.contains(r#"width="420.00" height="34.00""#),
            "expected 34.00px single-row header:\n{hdr_single}"
        );
        assert!(hdr_single.contains(r#"x="12" y="22""#));
        assert!(hdr_single.contains(r#"x="408.00" y="22""#));
        assert!(hdr_single.contains(r#"text-anchor="end""#));
        assert!(
            svg_single.contains(r#"viewBox="0 0 420.00 1234.00""#),
            "expected single-row viewBox height 1234.00:\n{svg_single}"
        );

        // 2. Long title + DRC status badge on narrow board exceeds svg_w - 32.0 -> 52.0px stacked header.
        let long_opts = SvgOptions {
            title: Some("pour-pipeline(shape-router) :: envelope_follower".to_string()),
            ..SvgOptions::default()
        };
        let svg_stacked = render_svg(&narrow, None, Some(&drc), None, &long_opts);
        let hdr_stacked = header_group(&svg_stacked);
        assert!(
            hdr_stacked.contains(r#"width="420.00" height="52.00""#),
            "expected 52.00px two-row stacked header:\n{hdr_stacked}"
        );
        assert!(
            hdr_stacked.contains(
                r##"<text x="12" y="20" fill="#f8fafc" font-size="13" font-weight="600">pour-pipeline(shape-router) :: envelope_follower</text>"##
            ),
            "expected title on row 1:\n{hdr_stacked}"
        );
        assert!(
            hdr_stacked.contains(
                r##"<text x="12" y="40" fill="#4ade80" font-size="12">PASS | nets 12/12 | len 140.00mm | vias 4</text>"##
            ),
            "expected left-aligned status badge on row 2:\n{hdr_stacked}"
        );
        assert!(
            !hdr_stacked.contains(r#"text-anchor="end""#),
            "stacked status badge must be left-aligned, not right-anchored:\n{hdr_stacked}"
        );
        // Total height and board Y origin both shift down by +18.0px (52.0 - 34.0).
        assert!(
            svg_stacked.contains(r#"viewBox="0 0 420.00 1252.00""#),
            "expected stacked viewBox height 1252.00:\n{svg_stacked}"
        );
        // Board top Y = margin * scale + header_px = 2 * (1200/104) + 52 = 75.08 (vs 57.08 single-row).
        assert!(
            svg_single.contains(r#"<rect x="23.08" y="57.08""#),
            "expected single-row board rect at y=57.08"
        );
        assert!(
            svg_stacked.contains(r#"<rect x="23.08" y="75.08""#),
            "expected stacked board rect shifted to y=75.08"
        );

        // 3. Same long title + DRC badge on a wide board (60mm x 30mm -> svg_w = 1200.0) stays single-row.
        let wide = Board::builder("wide_board", Rect::from_mm(0.0, 0.0, 60.0, 30.0))
            .layers(2)
            .build();
        let svg_wide = render_svg(&wide, None, Some(&drc), None, &long_opts);
        let hdr_wide = header_group(&svg_wide);
        assert!(
            hdr_wide.contains(r#"width="1200.00" height="34.00""#),
            "wide board should keep 34.00px single-row header:\n{hdr_wide}"
        );
        assert!(hdr_wide.contains(r#"text-anchor="end""#));

        // 4. Exact threshold crossing on narrow board (svg_w = 420.0, threshold = 388.0):
        // Badge "2 layers | 0 nets | 0 pads" is 26 chars (~192.4px); 24-char title fits, 25-char stacks.
        let fit_opts = SvgOptions {
            title: Some("a".repeat(24)),
            ..SvgOptions::default()
        };
        let overflow_opts = SvgOptions {
            title: Some("a".repeat(25)),
            ..SvgOptions::default()
        };
        assert!(
            header_group(&render_svg(&narrow, None, None, None, &fit_opts))
                .contains(r#"height="34.00""#),
            "24-char title + 26-char badge should fit on one row at svg_w=420"
        );
        assert!(
            header_group(&render_svg(&narrow, None, None, None, &overflow_opts))
                .contains(r#"height="52.00""#),
            "25-char title + 26-char badge should stack to two rows at svg_w=420"
        );
    }

    #[test]
    fn renders_slotted_oval_drills_and_offset_pad_copper() {
        let mut b = Board::builder("svg_slotted_offset", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        b.add_pad_with_offset(
            "SLOT_OFF",
            Point::mm(10.0, 5.0),
            Point::mm(1.0, 0.0),
            PadShape::Circle {
                diameter: Nm::from_mm(3.0),
            },
            90_000,
            LayerSet::All,
            Some(n1),
            Some(pcb_core::DrillShape::Oval {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(2.0),
            }),
        );
        let board = b.build();
        let svg = render_svg(&board, None, None, None, &SvgOptions::default());

        let pad_drills = svg
            .split_once(r#"<g id="pad-drills">"#)
            .and_then(|(_, rest)| rest.split_once("</g>"))
            .map(|(g, _)| g)
            .expect("missing pad-drills group");
        assert!(
            pad_drills.contains("<rect ")
                && pad_drills.contains(r#"transform="rotate(-90.000 "#)
                && pad_drills.contains(r##"fill="#0f172a""##),
            "expected rotated oval drill rect in pad-drills:\n{pad_drills}"
        );

        let pads_tht = svg
            .split_once(r#"<g id="pads-tht">"#)
            .and_then(|(_, rest)| rest.split_once("</g>"))
            .map(|(g, _)| g)
            .expect("missing pads-tht group");
        assert!(
            pads_tht.contains("<title>SLOT_OFF (N1)</title>"),
            "expected offset copper pad in pads-tht:\n{pads_tht}"
        );
    }

    #[test]
    fn renders_polygonal_trapezoid_and_custom_pads() {
        let mut b = Board::builder("poly_svg", Rect::from_mm(0.0, 0.0, 20.0, 12.0));
        let n1 = b.add_net("N1");
        b.add_pad(
            "U1.TRAP",
            Point::mm(6.0, 6.0),
            PadShape::Polygons(vec![Polygon::new(vec![
                Point::mm(-2.0, -1.5),
                Point::mm(2.0, -0.5),
                Point::mm(2.0, 0.5),
                Point::mm(-2.0, 1.5),
            ])]),
            0,
            LayerSet::Single(LayerId::TOP),
            Some(n1),
            None,
        );
        b.add_pad(
            "U1.CUST",
            Point::mm(14.0, 6.0),
            PadShape::Polygons(vec![
                Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 0.5, 1.5)),
                Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 1.5, 0.5)),
            ]),
            90_000,
            LayerSet::Single(LayerId::TOP),
            Some(n1),
            None,
        );
        let board = b.build();
        let svg = render_svg(&board, None, None, None, &SvgOptions::default());
        assert!(
            svg.contains("<polygon points=") && svg.contains("<title>U1.TRAP (N1)</title>"),
            "expected trapezoid <polygon> in SVG"
        );
        assert_eq!(
            svg.matches("<title>U1.CUST (N1)</title>").count(),
            2,
            "expected 2 <polygon> elements for 2-primitive custom pad"
        );
    }
}
