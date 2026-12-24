use std::fmt::Write as _;

use pcb_core::{
    Board, DebugOverlay, DebugPrimitive, LayerId, LayerSet, PadShape, Point, RoutingSolution,
};
use pcb_drc::DrcReport;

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
    /// Draw pad labels (automatically hidden on very dense boards unless forced).
    pub show_pad_labels: bool,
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
            show_pad_labels: true,
            title: None,
        }
    }
}

/// Default KiCad-inspired layer palette.
pub fn layer_color(layer: LayerId) -> &'static str {
    match layer.0 % 6 {
        0 => "#ef4444", // F.Cu (red)
        1 => "#3b82f6", // B.Cu (blue)
        2 => "#eab308", // In1.Cu (amber)
        3 => "#a855f7", // In2.Cu (purple)
        4 => "#14b8a6", // In3.Cu (teal)
        _ => "#ec4899", // In4.Cu (pink)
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
        Some(r) if r.is_clean() => format!(
            "PASS | nets {}/{} | len {:.2}mm | vias {}",
            r.metrics.routed_nets,
            r.metrics.total_nets,
            r.metrics.total_wirelength_mm,
            r.metrics.via_count
        ),
        Some(r) => format!(
            "FAIL ({} DRC) | nets {}/{} | len {:.2}mm | vias {}",
            r.violations.len(),
            r.metrics.routed_nets,
            r.metrics.total_nets,
            r.metrics.total_wirelength_mm,
            r.metrics.via_count
        ),
        None => format!(
            "{} layers | {} nets | {} pads",
            board.layers.len(),
            board.nets.len(),
            board.pads.len()
        ),
    };
    let badge_color = match drc {
        Some(r) if r.is_clean() => "#4ade80",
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

    let _ = writeln!(svg, r#"  <g id="board-substrate">"#);
    if let Some(poly) = &board.outline_polygon {
        let pts = format_polygon_points(&poly.vertices, &map_pt);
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
        let _ = writeln!(
            svg,
            r##"    <g id="grid-1mm" stroke="#1f3b2e" stroke-width="0.6">"##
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
            let color = layer_color(layer.id);
            let _ = writeln!(
                svg,
                r#"  <g id="zones-{}" fill="{color}" fill-opacity="0.20" stroke="{color}" stroke-opacity="0.45" stroke-width="0.6">"#,
                escape_xml(&layer.name)
            );
            for zone in layer_zones {
                let net_name = board.net(zone.net).map(|n| n.name.as_str()).unwrap_or("?");
                for poly in &zone.polygons {
                    if poly.vertices.len() < 3 {
                        continue;
                    }
                    let pts = format_polygon_points(&poly.vertices, &map_pt);
                    let _ = writeln!(
                        svg,
                        r#"    <polygon points="{pts}"><title>Zone {} on {}</title></polygon>"#,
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
            let color = layer_color(layer.id);
            let _ = writeln!(
                svg,
                r#"  <g id="tracks-{}" stroke="{color}" stroke-linecap="round" stroke-opacity="0.9">"#,
                escape_xml(&layer.name)
            );
            for track in sol.tracks.iter().filter(|t| t.layer == layer.id) {
                let (x1, y1) = map_pt(track.start);
                let (x2, y2) = map_pt(track.end);
                let sw = (track.width.as_mm() * scale).max(1.0);
                let _ = writeln!(
                    svg,
                    r#"    <line x1="{x1:.2}" y1="{y1:.2}" x2="{x2:.2}" y2="{y2:.2}" stroke-width="{sw:.2}"><title>{} on {} ({:.3}mm)</title></line>"#,
                    track.net,
                    escape_xml(&layer.name),
                    track.width.as_mm()
                );
            }
            let _ = writeln!(svg, "  </g>");
        }
    }

    // Pads
    let show_labels = options.show_pad_labels && board.pads.len() <= 64;
    let _ = writeln!(svg, r#"  <g id="pads">"#);
    for pad in &board.pads {
        let (cx, cy) = map_pt(pad.position);
        let fill = match &pad.layers {
            LayerSet::Single(l) => layer_color(*l),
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

    // Vias
    if let Some(sol) = solution
        && !sol.vias.is_empty()
    {
        let _ = writeln!(svg, r#"  <g id="vias">"#);
        for via in &sol.vias {
            let (cx, cy) = map_pt(via.position);
            let outer_r = (via.diameter.as_mm() * scale) / 2.0;
            let inner_r = (via.drill.as_mm() * scale) / 2.0;
            let _ = writeln!(
                svg,
                r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{outer_r:.2}" fill="#e2e8f0" stroke="#0f172a" stroke-width="0.7"><title>Via {} ({}..={})</title></circle>"##,
                via.net, via.start_layer, via.end_layer
            );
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

    // DRC violation markers
    if let Some(report) = drc
        && !report.violations.is_empty()
    {
        let _ = writeln!(svg, r#"  <g id="drc-violations">"#);
        for v in &report.violations {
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
}
