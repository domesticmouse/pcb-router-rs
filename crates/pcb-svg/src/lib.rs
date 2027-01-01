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

struct SvgViewport {
    w_mm: f64,
    h_mm: f64,
    margin_mm: f64,
    scale: f64,
    min_x_mm: f64,
    max_y_mm: f64,
    svg_w: f64,
    svg_h: f64,
    header_px: f64,
    stacked_header: bool,
}

impl SvgViewport {
    fn map_x(&self, x_mm: f64) -> f64 {
        (x_mm - self.min_x_mm + self.margin_mm) * self.scale
    }

    fn map_y(&self, y_mm: f64) -> f64 {
        (self.max_y_mm - y_mm + self.margin_mm) * self.scale + self.header_px
    }

    fn map_pt(&self, p: Point) -> (f64, f64) {
        (self.map_x(p.x.as_mm()), self.map_y(p.y.as_mm()))
    }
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
    let (status_badge, badge_color) = format_header_status(board, drc);
    let stacked_header = should_stack_header(title, &status_badge, svg_w);
    let header_px = if stacked_header {
        HEADER_STACKED_PX
    } else {
        HEADER_SINGLE_ROW_PX
    };
    let svg_h = (h_mm + 2.0 * margin) * scale + header_px;

    let vp = SvgViewport {
        w_mm,
        h_mm,
        margin_mm: margin,
        scale,
        min_x_mm,
        max_y_mm,
        svg_w,
        svg_h,
        header_px,
        stacked_header,
    };

    let mut svg = String::with_capacity(16 * 1024);
    write_header(&mut svg, &vp, title, &status_badge, badge_color);
    write_substrate_and_grid(&mut svg, board, options, &vp);
    if let Some(overlay) = debug {
        write_debug_overlays(&mut svg, overlay, &vp);
    }
    write_keepouts(&mut svg, board, &vp);
    write_copper_layers(&mut svg, board, solution, &vp);
    write_tht_drills_and_labels(&mut svg, board, options, &vp);
    if let Some(sol) = solution {
        write_vias(&mut svg, board, sol, &vp);
    }
    if let Some(report) = drc {
        write_drc_overlays(&mut svg, report, &vp);
    }
    svg.push_str("</svg>\n");
    svg
}

fn format_header_status(board: &Board, drc: Option<&DrcReport>) -> (String, &'static str) {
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
    (status_badge, badge_color)
}

fn write_header(
    svg: &mut String,
    vp: &SvgViewport,
    title: &str,
    status_badge: &str,
    badge_color: &str,
) {
    let svg_w = vp.svg_w;
    let svg_h = vp.svg_h;
    let header_px = vp.header_px;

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
    if vp.stacked_header {
        let _ = writeln!(
            svg,
            r##"    <text x="12" y="20" fill="#f8fafc" font-size="13" font-weight="600">{}</text>"##,
            escape_xml(title)
        );
        let _ = writeln!(
            svg,
            r##"    <text x="12" y="40" fill="{badge_color}" font-size="12">{}</text>"##,
            escape_xml(status_badge)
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
            escape_xml(status_badge)
        );
    }
    let _ = writeln!(svg, "  </g>");
}

fn write_substrate_and_grid(
    svg: &mut String,
    board: &Board,
    options: &SvgOptions,
    vp: &SvgViewport,
) {
    let map_pt = |p: Point| vp.map_pt(p);
    let bx = vp.map_x(board.outline.min.x.as_mm());
    let by = vp.map_y(board.outline.max.y.as_mm());
    let bw = vp.w_mm * vp.scale;
    let bh = vp.h_mm * vp.scale;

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
        let step_mm = if vp.w_mm.max(vp.h_mm) > 80.0 {
            10.0
        } else if vp.w_mm.max(vp.h_mm) > 35.0 {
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
            let x = vp.map_x(gx as f64 * step_mm);
            let _ = writeln!(
                svg,
                r#"      <line x1="{x:.2}" y1="{by:.2}" x2="{x:.2}" y2="{:.2}"/>"#,
                by + bh
            );
        }
        let y0 = (board.outline.min.y.as_mm() / step_mm).ceil() as i64;
        let y1 = (board.outline.max.y.as_mm() / step_mm).floor() as i64;
        for gy in y0..=y1 {
            let y = vp.map_y(gy as f64 * step_mm);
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
}

fn write_debug_overlays(svg: &mut String, overlay: &DebugOverlay, vp: &SvgViewport) {
    let map_pt = |p: Point| vp.map_pt(p);
    for dbg_layer in &overlay.layers {
        let _ = writeln!(svg, r#"  <g id="debug-{}">"#, escape_xml(&dbg_layer.name));
        for prim in &dbg_layer.primitives {
            match prim {
                DebugPrimitive::Rect {
                    rect,
                    fill,
                    opacity,
                } => {
                    let rx = vp.map_x(rect.min.x.as_mm());
                    let ry = vp.map_y(rect.max.y.as_mm());
                    let rw = rect.width().as_mm() * vp.scale;
                    let rh = rect.height().as_mm() * vp.scale;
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
                    let (x1, y1) = vp.map_pt(*start);
                    let (x2, y2) = vp.map_pt(*end);
                    let sw = (width.as_mm() * vp.scale).max(0.8);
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
                    let (cx, cy) = vp.map_pt(*center);
                    let r = (radius.as_mm() * vp.scale).max(1.5);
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
                    let (x, y) = vp.map_pt(*position);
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

fn write_keepouts(svg: &mut String, board: &Board, vp: &SvgViewport) {
    if board.keepouts.is_empty() {
        return;
    }
    let map_pt = |p: Point| vp.map_pt(p);
    let _ = writeln!(svg, r#"  <g id="keepouts">"#);
    for ko in &board.keepouts {
        let rx = vp.map_x(ko.rect.min.x.as_mm());
        let ry = vp.map_y(ko.rect.max.y.as_mm());
        let rw = ko.rect.width().as_mm() * vp.scale;
        let rh = ko.rect.height().as_mm() * vp.scale;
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

fn write_copper_layers(
    svg: &mut String,
    board: &Board,
    solution: Option<&RoutingSolution>,
    vp: &SvgViewport,
) {
    let map_pt = |p: Point| vp.map_pt(p);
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
                let (x1, y1) = vp.map_pt(track.start);
                let (x2, y2) = vp.map_pt(track.end);
                let sw = (track.width.as_mm() * vp.scale).max(1.0);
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
                write_pad_shape(svg, board, pad, color, vp.scale, &map_pt);
            }
            let _ = writeln!(svg, "  </g>");
        }
    }
}

fn write_tht_drills_and_labels(
    svg: &mut String,
    board: &Board,
    options: &SvgOptions,
    vp: &SvgViewport,
) {
    let map_pt = |p: Point| vp.map_pt(p);
    // Through-hole pads (LayerSet::All annular rings) rendered above all copper layers.
    let mut tht_pads = board
        .pads
        .iter()
        .filter(|pad| matches!(pad.layers, LayerSet::All))
        .peekable();
    if tht_pads.peek().is_some() {
        let _ = writeln!(svg, r#"  <g id="pads-tht">"#);
        for pad in tht_pads {
            write_pad_shape(svg, board, pad, "#d4a017", vp.scale, &map_pt);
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
            let (cx, cy) = vp.map_pt(pad.position);
            match drill {
                pcb_core::DrillShape::Circle(d) => {
                    let dr = (d.as_mm() * vp.scale) / 2.0;
                    let _ = writeln!(
                        svg,
                        r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{dr:.2}" fill="#0f172a"/>"##
                    );
                }
                pcb_core::DrillShape::Oval { width, height } => {
                    let rw = width.as_mm() * vp.scale;
                    let rh = height.as_mm() * vp.scale;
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
            let (cx, cy) = vp.map_pt(pad.copper_center());
            let _ = writeln!(
                svg,
                r##"    <text x="{cx:.2}" y="{:.2}" fill="#e2e8f0" font-size="8" font-family="monospace" text-anchor="middle">{}</text>"##,
                cy - (pad.shape.bounding_radius_nm() / 1_000_000.0) * vp.scale - 3.0,
                escape_xml(&pad.name)
            );
        }
        let _ = writeln!(svg, "  </g>");
    }
}

fn write_vias(svg: &mut String, board: &Board, sol: &RoutingSolution, vp: &SvgViewport) {
    if sol.vias.is_empty() {
        return;
    }
    // Style Stitching Vias distinctly via pcb_drc::classify_stitching_vias even when drc: None.
    let stitching_flags = classify_stitching_vias(board, sol);
    let _ = writeln!(svg, r#"  <g id="vias">"#);
    for (vi, via) in sol.vias.iter().enumerate() {
        let (cx, cy) = vp.map_pt(via.position);
        let outer_r = (via.diameter.as_mm() * vp.scale) / 2.0;
        let inner_r = (via.drill.as_mm() * vp.scale) / 2.0;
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

fn write_drc_overlays(svg: &mut String, report: &DrcReport, vp: &SvgViewport) {
    // Ratsnest (unrouted connections)
    if !report.ratsnest.is_empty() {
        let _ = writeln!(
            svg,
            r##"  <g id="ratsnest" stroke="#fde047" stroke-width="1.1" stroke-dasharray="4 3" stroke-opacity="0.85">"##
        );
        for &(net, p1, p2) in &report.ratsnest {
            let (x1, y1) = vp.map_pt(p1);
            let (x2, y2) = vp.map_pt(p2);
            let _ = writeln!(
                svg,
                r#"    <line x1="{x1:.2}" y1="{y1:.2}" x2="{x2:.2}" y2="{y2:.2}"><title>Unrouted {net}</title></line>"#
            );
        }
        let _ = writeln!(svg, "  </g>");
    }

    // DRC warning markers (drawn underneath hard error markers)
    let warnings: Vec<_> = report
        .violations
        .iter()
        .filter(|v| v.severity == Severity::Warning)
        .collect();
    if !warnings.is_empty() {
        let _ = writeln!(svg, r#"  <g id="drc-warnings">"#);
        for v in warnings {
            let (cx, cy) = vp.map_pt(v.location);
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
            let (cx, cy) = vp.map_pt(v.location);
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

#[cfg(test)]
mod tests;
