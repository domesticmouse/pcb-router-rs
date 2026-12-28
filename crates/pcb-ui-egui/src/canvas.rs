//! Tier 1 screen-space `egui` 2D PCB canvas renderer and macOS gesture handler.

use std::sync::Arc;

use pcb_core::{PadShape, Point as WorldPoint, Track};
use pcb_trace::FrameSnapshot;

use crate::scene::{
    CachedKeepoutGeom, CachedPourPoly, Camera, PourMeshCache, StaticBoardCache, WorldAabb,
    track_aabb, via_aabb,
};
use crate::state::LayerVisibility;

/// Canvas backdrop and drill-hole color (`#0f172a`).
const BACKDROP_COLOR: egui::Color32 = rgb_color(0x0f172a);
/// PCB substrate fill color (`#0d2219`).
const SUBSTRATE_COLOR: egui::Color32 = rgb_color(0x0d2219);
/// Board outline and interior cutout stroke color (`#facc15`).
const OUTLINE_STROKE_COLOR: egui::Color32 = rgb_color(0xfacc15);
/// Keepout fill color (`#f97316` at `0x38` alpha, matching `crates/pcb-ui`).
const KEEPOUT_FILL_RGB: u32 = 0xf97316;
/// Keepout stroke color (`#fb923c`).
const KEEPOUT_STROKE_COLOR: egui::Color32 = rgb_color(0xfb923c);
/// Plated via outer copper ring color (`#e2e8f0`).
const VIA_OUTER_COLOR: egui::Color32 = rgb_color(0xe2e8f0);

/// Number of arc segments per rounded corner when building rotated/rounded pad polygons.
const CORNER_ARC_STEPS: usize = 4;

/// Convert a `0xRRGGBB` integer to an opaque `egui::Color32`.
const fn rgb_color(rgb_u32: u32) -> egui::Color32 {
    egui::Color32::from_rgb(
        ((rgb_u32 >> 16) & 0xff) as u8,
        ((rgb_u32 >> 8) & 0xff) as u8,
        (rgb_u32 & 0xff) as u8,
    )
}

/// Convert a `0xRRGGBB` integer and unmultiplied alpha byte to a premultiplied `egui::Color32`.
fn rgba_color(rgb_u32: u32, alpha: u8) -> egui::Color32 {
    egui::Color32::from_rgba_unmultiplied(
        ((rgb_u32 >> 16) & 0xff) as u8,
        ((rgb_u32 >> 8) & 0xff) as u8,
        (rgb_u32 & 0xff) as u8,
        alpha,
    )
}

/// Borrowed per-frame inputs needed to render the active board and routing snapshot.
pub(crate) struct CanvasFrame<'a> {
    /// Monotonic run identifier used to key the [`PourMeshCache`].
    pub run_id: u64,
    /// Precomputed static board geometry, triangulations, and layer metadata.
    pub static_cache: &'a StaticBoardCache,
    /// Memoized dynamic copper tracks, vias, and pours for the currently viewed timeline frame.
    pub snapshot: &'a FrameSnapshot,
}

/// Project a world coordinate `(wx_nm, wy_nm)` (`+Y` up) into absolute `egui` screen space (`+Y`
/// down) inside `rect`, performing pan subtraction in `f64` prior to `f32` conversion.
pub(crate) fn world_to_screen_pos(
    camera: &Camera,
    rect: egui::Rect,
    wx_nm: f64,
    wy_nm: f64,
) -> egui::Pos2 {
    let (lx, ly) = camera.world_to_local_px(wx_nm, wy_nm);
    egui::pos2(rect.min.x + lx as f32, rect.min.y + ly as f32)
}

#[inline]
fn world_point_to_screen(camera: &Camera, rect: egui::Rect, p: WorldPoint) -> egui::Pos2 {
    world_to_screen_pos(camera, rect, p.x.0 as f64, p.y.0 as f64)
}

/// Persistent viewport camera, pour triangulation cache, and one-shot fit state for the 2D board
/// canvas.
pub struct BoardCanvasState {
    /// Active 2D orthographic board camera (`f64` nanometer precision).
    pub camera: Camera,
    pour_cache: PourMeshCache,
    pending_fit: bool,
}

impl Default for BoardCanvasState {
    fn default() -> Self {
        Self::new()
    }
}

impl BoardCanvasState {
    /// Create a fresh canvas state armed with an initial one-shot fit-to-board.
    pub fn new() -> Self {
        Self {
            camera: Camera::default(),
            pour_cache: PourMeshCache::default(),
            pending_fit: true,
        }
    }

    /// Schedule a one-shot fit-to-board on the next frame with non-zero canvas dimensions.
    pub fn request_fit(&mut self) {
        self.pending_fit = true;
    }

    /// Reset the pour triangulation cache when switching to a new fixture or routing run.
    pub fn reset_for_run(&mut self, run_id: u64) {
        self.pour_cache.reset_for_run(run_id);
    }

    /// Allocate the full available canvas region in `ui`, apply canvas-scoped macOS pan/zoom
    /// gestures, resolve any pending fit-to-board, and submit z-ordered board geometry.
    pub fn show_canvas(
        &mut self,
        ui: &mut egui::Ui,
        frame: Option<CanvasFrame<'_>>,
        vis: &LayerVisibility,
    ) {
        let available = ui.available_size();
        let (canvas_rect, response) =
            ui.allocate_exact_size(available, egui::Sense::click_and_drag());
        let painter = ui.painter_at(canvas_rect);

        // Resolve one-shot fit-to-board once the viewport has non-zero dimensions.
        if self.pending_fit
            && canvas_rect.width() > 0.0
            && canvas_rect.height() > 0.0
            && let Some(ref f) = frame
            && self.camera.fit_board(
                f.static_cache.outline_rect,
                f64::from(canvas_rect.width()),
                f64::from(canvas_rect.height()),
            )
        {
            self.pending_fit = false;
        }

        // Primary-button drag pan.
        if response.dragged_by(egui::PointerButton::Primary) {
            let delta = response.drag_delta();
            if delta.x != 0.0 || delta.y != 0.0 {
                self.camera
                    .pan_by_px(f64::from(delta.x), f64::from(delta.y));
            }
        }

        // Canvas-scoped macOS pinch, modifier+scroll, discrete wheel, and trackpad pan gestures.
        if response.hovered() {
            let fallback_local = canvas_rect.size() * 0.5;
            ui.input(|i| {
                let cursor_local = response
                    .hover_pos()
                    .or_else(|| i.pointer.hover_pos())
                    .map_or(fallback_local, |pos| pos - canvas_rect.min);
                apply_hover_scroll_and_zoom(
                    &mut self.camera,
                    f64::from(cursor_local.x),
                    f64::from(cursor_local.y),
                    i.zoom_delta(),
                    &i.events,
                );
            });
        }

        // Backdrop (always painted even when no board is loaded).
        painter.rect_filled(canvas_rect, egui::CornerRadius::ZERO, BACKDROP_COLOR);

        let Some(frame) = frame else {
            return;
        };

        let vw = f64::from(canvas_rect.width());
        let vh = f64::from(canvas_rect.height());
        if vw <= 0.0 || vh <= 0.0 {
            return;
        }
        let visible_aabb = self.camera.visible_world_aabb(vw, vh);

        paint_board_scene(
            &self.camera,
            &mut self.pour_cache,
            canvas_rect,
            &visible_aabb,
            &frame,
            vis,
            &painter,
        );
    }
}

/// Apply hovered trackpad pinch, modifier+scroll, discrete mouse wheel, and two-finger trackpad
/// pan events to `camera`.
///
/// `zoom_delta` (synthesized by `egui` from trackpad pinch and `Cmd`/`Ctrl`+scroll) takes
/// precedence over raw `MouseWheel` events so modifier+wheel never double-zooms.
fn apply_hover_scroll_and_zoom(
    camera: &mut Camera,
    cursor_lx: f64,
    cursor_ly: f64,
    zoom_delta: f32,
    events: &[egui::Event],
) {
    if zoom_delta.is_finite() && (zoom_delta - 1.0).abs() > f32::EPSILON {
        camera.zoom_at_local_px(cursor_lx, cursor_ly, f64::from(zoom_delta));
        return;
    }

    for event in events {
        if let egui::Event::MouseWheel {
            unit,
            delta,
            modifiers,
            ..
        } = event
        {
            let zoom_modifier = modifiers.alt || modifiers.ctrl || modifiers.command;
            match unit {
                egui::MouseWheelUnit::Line => {
                    if delta.y != 0.0 {
                        let factor = 1.1_f64.powf(f64::from(delta.y)).clamp(0.50, 2.0);
                        camera.zoom_at_local_px(cursor_lx, cursor_ly, factor);
                    }
                }
                egui::MouseWheelUnit::Page => {
                    if delta.y != 0.0 {
                        let factor = 1.1_f64.powf(f64::from(delta.y) * 3.0).clamp(0.50, 2.0);
                        camera.zoom_at_local_px(cursor_lx, cursor_ly, factor);
                    }
                }
                egui::MouseWheelUnit::Point => {
                    if zoom_modifier {
                        if delta.y != 0.0 {
                            let factor = (1.0 + f64::from(delta.y) * 0.004).clamp(0.70, 1.40);
                            camera.zoom_at_local_px(cursor_lx, cursor_ly, factor);
                        }
                    } else if delta.x != 0.0 || delta.y != 0.0 {
                        camera.pan_by_px(f64::from(delta.x), f64::from(delta.y));
                    }
                }
            }
        }
    }
}

/// Submit all board layers in exact z-order matching `crates/pcb-ui/src/canvas.rs`.
fn paint_board_scene(
    camera: &Camera,
    pour_cache: &mut PourMeshCache,
    canvas_rect: egui::Rect,
    visible_aabb: &WorldAabb,
    frame: &CanvasFrame<'_>,
    vis: &LayerVisibility,
    painter: &egui::Painter,
) {
    let static_cache = frame.static_cache;
    let snapshot = frame.snapshot;

    // 1. Substrate, interior cutouts, and board outline
    if vis.outline {
        if let Some(poly) = &static_cache.outline_polygon {
            paint_indexed_polygon_mesh(
                &poly.vertices,
                &poly.indices,
                camera,
                canvas_rect,
                SUBSTRATE_COLOR,
                painter,
            );
        } else {
            let screen_rect = world_rect_to_screen(camera, canvas_rect, static_cache.outline_rect);
            painter.rect_filled(screen_rect, egui::CornerRadius::ZERO, SUBSTRATE_COLOR);
        }

        for cutout in &static_cache.cutouts {
            if !cutout.aabb.intersects(visible_aabb) {
                continue;
            }
            paint_indexed_polygon_mesh(
                &cutout.vertices,
                &cutout.indices,
                camera,
                canvas_rect,
                BACKDROP_COLOR,
                painter,
            );
            paint_closed_ring_stroke(
                &cutout.vertices,
                camera,
                canvas_rect,
                egui::Stroke::new(1.3, OUTLINE_STROKE_COLOR),
                painter,
            );
        }

        let outline_stroke = egui::Stroke::new(1.5, OUTLINE_STROKE_COLOR);
        if let Some(poly) = &static_cache.outline_polygon {
            paint_closed_ring_stroke(&poly.vertices, camera, canvas_rect, outline_stroke, painter);
        } else {
            let screen_rect = world_rect_to_screen(camera, canvas_rect, static_cache.outline_rect);
            painter.rect_stroke(
                screen_rect,
                egui::CornerRadius::ZERO,
                outline_stroke,
                egui::StrokeKind::Middle,
            );
        }
    }

    // 2. Filled copper pours (bottom-to-top by layer)
    if vis.pours && !snapshot.pours.is_empty() {
        for &layer_id in &static_cache.layer_order {
            if !vis.is_layer_visible(layer_id) {
                continue;
            }
            let fill_color = rgba_color(static_cache.layer_color_rgb(layer_id), 0x40);
            for (zone_idx, zone) in snapshot.pours.iter().enumerate() {
                if zone.layer != layer_id {
                    continue;
                }
                let zone_mesh = pour_cache.get_or_build(
                    frame.run_id,
                    snapshot.pour_revision,
                    zone_idx,
                    zone.as_ref(),
                );
                if !zone_mesh.aabb.intersects(visible_aabb) {
                    continue;
                }
                let mut mesh = egui::epaint::Mesh::default();
                for poly in &zone_mesh.polygons {
                    match poly {
                        CachedPourPoly::Triangles {
                            vertices,
                            indices,
                            aabb,
                        } => {
                            if !aabb.intersects(visible_aabb) {
                                continue;
                            }
                            append_indexed_polygon(
                                &mut mesh,
                                vertices,
                                indices,
                                camera,
                                canvas_rect,
                                fill_color,
                            );
                        }
                        CachedPourPoly::DirectRing { vertices, aabb } => {
                            if !aabb.intersects(visible_aabb) {
                                continue;
                            }
                            append_fan_polygon(
                                &mut mesh,
                                vertices,
                                camera,
                                canvas_rect,
                                fill_color,
                            );
                        }
                    }
                }
                if !mesh.indices.is_empty() {
                    painter.add(egui::Shape::Mesh(Arc::new(mesh)));
                }
            }
        }
    }

    // 3. Keepouts
    if vis.keepouts {
        let ko_fill = rgba_color(KEEPOUT_FILL_RGB, 0x38);
        let ko_stroke = egui::Stroke::new(1.0, KEEPOUT_STROKE_COLOR);
        for ko in &static_cache.keepouts {
            if !ko.aabb.intersects(visible_aabb) {
                continue;
            }
            match &ko.geom {
                CachedKeepoutGeom::Rect(r) => {
                    let screen_rect = world_rect_to_screen(camera, canvas_rect, *r);
                    painter.rect_filled(screen_rect, egui::CornerRadius::ZERO, ko_fill);
                    painter.rect_stroke(
                        screen_rect,
                        egui::CornerRadius::ZERO,
                        ko_stroke,
                        egui::StrokeKind::Middle,
                    );
                }
                CachedKeepoutGeom::Polygon(poly) => {
                    paint_indexed_polygon_mesh(
                        &poly.vertices,
                        &poly.indices,
                        camera,
                        canvas_rect,
                        ko_fill,
                        painter,
                    );
                    paint_closed_ring_stroke(
                        &poly.vertices,
                        camera,
                        canvas_rect,
                        ko_stroke,
                        painter,
                    );
                }
            }
        }
    }

    // 4. Copper tracks grouped by layer (bottom-to-top)
    for &layer_id in &static_cache.layer_order {
        if !vis.is_layer_visible(layer_id) {
            continue;
        }
        let color = rgba_color(static_cache.layer_color_rgb(layer_id), 0xe6);
        for chunk in snapshot.locked.iter().chain(snapshot.nets.iter()) {
            for track in &chunk.tracks {
                if track.layer == layer_id {
                    paint_track(track, camera, canvas_rect, visible_aabb, color, painter);
                }
            }
        }
    }

    // 5. Pads (SMD in layer color, THT in #d4a017, drills in #0f172a)
    if vis.pads {
        for pad in &static_cache.pads {
            if !pad.is_visible(vis) || !pad.aabb.intersects(visible_aabb) {
                continue;
            }
            let center = world_point_to_screen(camera, canvas_rect, pad.position);
            let pad_color = rgba_color(pad.color_rgb, 0xeb);
            let is_axis_aligned = pad.rotation_mdeg % 360_000 == 0;

            match pad.shape {
                PadShape::Rect { width, height } if is_axis_aligned => {
                    let w_px = ((width.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    let rect = egui::Rect::from_center_size(center, egui::vec2(w_px, h_px));
                    painter.rect_filled(rect, egui::CornerRadius::ZERO, pad_color);
                }
                PadShape::Rect { width, height } => {
                    let w_px = ((width.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    paint_rotated_rounded_rect(
                        center,
                        w_px,
                        h_px,
                        0.0,
                        pad.rotation_mdeg,
                        pad_color,
                        painter,
                    );
                }
                PadShape::Circle { diameter } => {
                    let r_px =
                        (((diameter.0 as f64) * camera.zoom_px_per_nm * 0.5) as f32).max(0.75);
                    painter.circle_filled(center, r_px, pad_color);
                }
                PadShape::Oval { width, height } => {
                    let w_px = ((width.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    let r_px = w_px.min(h_px) * 0.5;
                    paint_rotated_rounded_rect(
                        center,
                        w_px,
                        h_px,
                        r_px,
                        pad.rotation_mdeg,
                        pad_color,
                        painter,
                    );
                }
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius,
                } => {
                    let w_px = ((width.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
                    let cr_px = ((corner_radius.0 as f64) * camera.zoom_px_per_nm) as f32;
                    paint_rotated_rounded_rect(
                        center,
                        w_px,
                        h_px,
                        cr_px,
                        pad.rotation_mdeg,
                        pad_color,
                        painter,
                    );
                }
            }

            if let Some(drill_nm) = pad.drill_nm
                && drill_nm > 0
            {
                let dr_px = ((drill_nm as f64) * camera.zoom_px_per_nm * 0.5) as f32;
                if dr_px >= 0.5 {
                    painter.circle_filled(center, dr_px, BACKDROP_COLOR);
                }
            }
        }
    }

    // 6. Vias (uniformly styled: #e2e8f0 outer ring, #0f172a drill)
    if vis.vias {
        for chunk in snapshot.locked.iter().chain(snapshot.nets.iter()) {
            for via in &chunk.vias {
                if !via_aabb(via).intersects(visible_aabb) {
                    continue;
                }
                let center = world_point_to_screen(camera, canvas_rect, via.position);
                let outer_r =
                    (((via.diameter.0 as f64) * camera.zoom_px_per_nm * 0.5) as f32).max(1.0);
                let inner_r = ((via.drill.0 as f64) * camera.zoom_px_per_nm * 0.5) as f32;
                painter.circle_filled(center, outer_r, VIA_OUTER_COLOR);
                if inner_r >= 0.5 {
                    painter.circle_filled(center, inner_r, BACKDROP_COLOR);
                }
            }
        }
    }
}

fn world_rect_to_screen(
    camera: &Camera,
    canvas_rect: egui::Rect,
    world_rect: pcb_core::Rect,
) -> egui::Rect {
    let tl = world_to_screen_pos(
        camera,
        canvas_rect,
        world_rect.min.x.0 as f64,
        world_rect.max.y.0 as f64,
    );
    let br = world_to_screen_pos(
        camera,
        canvas_rect,
        world_rect.max.x.0 as f64,
        world_rect.min.y.0 as f64,
    );
    egui::Rect::from_min_max(tl, br)
}

fn append_indexed_polygon(
    mesh: &mut egui::epaint::Mesh,
    vertices: &[WorldPoint],
    indices: &[u32],
    camera: &Camera,
    canvas_rect: egui::Rect,
    color: egui::Color32,
) {
    if vertices.len() < 3 || indices.len() < 3 || !indices.len().is_multiple_of(3) {
        return;
    }
    let Ok(base) = u32::try_from(mesh.vertices.len()) else {
        return;
    };
    let Ok(vert_count) = u32::try_from(vertices.len()) else {
        return;
    };
    if base.checked_add(vert_count).is_none() {
        return;
    }

    mesh.vertices.reserve(vertices.len());
    for &p in vertices {
        let pos = world_point_to_screen(camera, canvas_rect, p);
        mesh.vertices
            .push(egui::epaint::Vertex::untextured(pos, color));
    }
    mesh.indices.reserve(indices.len());
    for &idx in indices {
        mesh.indices.push(base + idx);
    }
}

fn append_fan_polygon(
    mesh: &mut egui::epaint::Mesh,
    vertices: &[WorldPoint],
    camera: &Camera,
    canvas_rect: egui::Rect,
    color: egui::Color32,
) {
    if vertices.len() < 3 {
        return;
    }
    let Ok(base) = u32::try_from(mesh.vertices.len()) else {
        return;
    };
    let Ok(n) = u32::try_from(vertices.len()) else {
        return;
    };
    if base.checked_add(n).is_none() {
        return;
    }

    mesh.vertices.reserve(vertices.len());
    for &p in vertices {
        let pos = world_point_to_screen(camera, canvas_rect, p);
        mesh.vertices
            .push(egui::epaint::Vertex::untextured(pos, color));
    }
    mesh.indices.reserve((vertices.len() - 2) * 3);
    for i in 1..(n - 1) {
        mesh.indices.push(base);
        mesh.indices.push(base + i);
        mesh.indices.push(base + i + 1);
    }
}

fn paint_indexed_polygon_mesh(
    vertices: &[WorldPoint],
    indices: &[u32],
    camera: &Camera,
    canvas_rect: egui::Rect,
    color: egui::Color32,
    painter: &egui::Painter,
) {
    if vertices.len() < 3 {
        return;
    }
    let mut mesh = egui::epaint::Mesh::default();
    if indices.len() >= 3 && indices.len().is_multiple_of(3) {
        append_indexed_polygon(&mut mesh, vertices, indices, camera, canvas_rect, color);
    } else {
        append_fan_polygon(&mut mesh, vertices, camera, canvas_rect, color);
    }
    if !mesh.indices.is_empty() {
        painter.add(egui::Shape::Mesh(Arc::new(mesh)));
    }
}

fn paint_closed_ring_stroke(
    vertices: &[WorldPoint],
    camera: &Camera,
    canvas_rect: egui::Rect,
    stroke: egui::Stroke,
    painter: &egui::Painter,
) {
    if vertices.len() < 3 {
        return;
    }
    let points: Vec<egui::Pos2> = vertices
        .iter()
        .map(|&p| world_point_to_screen(camera, canvas_rect, p))
        .collect();
    painter.add(egui::Shape::closed_line(points, stroke));
}

fn paint_track(
    track: &Track,
    camera: &Camera,
    canvas_rect: egui::Rect,
    visible_aabb: &WorldAabb,
    color: egui::Color32,
    painter: &egui::Painter,
) {
    if !track_aabb(track).intersects(visible_aabb) {
        return;
    }
    let width_px = ((track.width.0 as f64) * camera.zoom_px_per_nm).max(1.0) as f32;
    let p0 = world_point_to_screen(camera, canvas_rect, track.start);
    let p1 = world_point_to_screen(camera, canvas_rect, track.end);

    painter.line_segment([p0, p1], egui::Stroke::new(width_px, color));
    if width_px > 2.0 {
        let cap_r = width_px * 0.5;
        painter.circle_filled(p0, cap_r, color);
        if p1 != p0 {
            painter.circle_filled(p1, cap_r, color);
        }
    }
}

fn paint_rotated_rounded_rect(
    center: egui::Pos2,
    width_px: f32,
    height_px: f32,
    corner_radius_px: f32,
    rotation_mdeg: i32,
    color: egui::Color32,
    painter: &egui::Painter,
) {
    let hw = (width_px * 0.5).max(0.5);
    let hh = (height_px * 0.5).max(0.5);
    let cr = corner_radius_px.clamp(0.0, hw.min(hh));
    // Board CCW positive angle maps to screen CW negative angle because screen +Y is down.
    let rad = -(f64::from(rotation_mdeg) / 1000.0).to_radians();
    let (sin_a, cos_a) = (rad.sin() as f32, rad.cos() as f32);

    let transform = |lx: f32, ly: f32| -> egui::Pos2 {
        let rx = lx * cos_a - ly * sin_a;
        let ry = lx * sin_a + ly * cos_a;
        egui::pos2(center.x + rx, center.y + ry)
    };

    let points = if cr <= 0.25 {
        vec![
            transform(-hw, -hh),
            transform(hw, -hh),
            transform(hw, hh),
            transform(-hw, hh),
        ]
    } else {
        let corners = [
            (hw - cr, -hh + cr, -std::f32::consts::FRAC_PI_2, 0.0_f32),
            (hw - cr, hh - cr, 0.0_f32, std::f32::consts::FRAC_PI_2),
            (
                -hw + cr,
                hh - cr,
                std::f32::consts::FRAC_PI_2,
                std::f32::consts::PI,
            ),
            (
                -hw + cr,
                -hh + cr,
                std::f32::consts::PI,
                3.0 * std::f32::consts::FRAC_PI_2,
            ),
        ];
        let mut pts = Vec::with_capacity(4 * (CORNER_ARC_STEPS + 1));
        for (ccx, ccy, a0, a1) in corners {
            for s in 0..=CORNER_ARC_STEPS {
                let t = (s as f32) / (CORNER_ARC_STEPS as f32);
                let a = a0 + (a1 - a0) * t;
                let pt = transform(ccx + cr * a.cos(), ccy + cr * a.sin());
                let is_dup = pts
                    .last()
                    .is_some_and(|prev: &egui::Pos2| prev.distance_sq(pt) < 1e-6);
                if !is_dup {
                    pts.push(pt);
                }
            }
        }
        if pts.len() > 3
            && pts
                .first()
                .is_some_and(|first| first.distance_sq(pts[pts.len() - 1]) < 1e-6)
        {
            pts.pop();
        }
        pts
    };

    if points.len() >= 3 {
        painter.add(egui::Shape::convex_polygon(
            points,
            color,
            egui::Stroke::NONE,
        ));
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, FilledPolygon, FilledZone, FilledZoneKind, LayerId, LayerSet, NetId, Nm, PadShape,
        Point as WorldPoint, Polygon, Rect, Track, Via,
    };
    use pcb_trace::{FrameSnapshot, NetCopper};

    use super::*;

    fn wheel_event(
        unit: egui::MouseWheelUnit,
        delta: egui::Vec2,
        modifiers: egui::Modifiers,
    ) -> egui::Event {
        egui::Event::MouseWheel {
            unit,
            delta,
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers,
        }
    }

    fn fitted_camera() -> Camera {
        let mut cam = Camera::default();
        assert!(cam.fit_board(Rect::from_mm(0.0, 0.0, 100.0, 80.0), 1000.0, 800.0));
        cam
    }

    #[test]
    fn world_to_screen_pos_offsets_by_rect_min_and_flips_y() {
        let cam = Camera {
            pan_x_nm: 0.0,
            pan_y_nm: 20_000_000.0,
            zoom_px_per_nm: 1e-5, // 10 px / mm
        };
        let rect = egui::Rect::from_min_size(egui::pos2(220.0, 36.0), egui::vec2(800.0, 600.0));

        let p_low = world_to_screen_pos(&cam, rect, 10_000_000.0, 5_000_000.0);
        let p_high = world_to_screen_pos(&cam, rect, 10_000_000.0, 15_000_000.0);

        // X = 220 + 10mm * 10px/mm = 320
        assert!((p_low.x - 320.0).abs() < 1e-4);
        assert!((p_high.x - 320.0).abs() < 1e-4);
        // Y_low = 36 + (20 - 5)mm * 10 = 186; Y_high = 36 + (20 - 15)mm * 10 = 86
        assert!((p_low.y - 186.0).abs() < 1e-4);
        assert!((p_high.y - 86.0).abs() < 1e-4);
        assert!(p_high.y < p_low.y);
    }

    #[test]
    fn gesture_zoom_delta_takes_precedence_over_wheel_events() {
        let mut cam = fitted_camera();
        let initial_zoom = cam.zoom_px_per_nm;
        let cursor_lx = 320.0;
        let cursor_ly = 240.0;
        let world_before = cam.local_px_to_world(cursor_lx, cursor_ly);

        let events = [
            wheel_event(
                egui::MouseWheelUnit::Line,
                egui::vec2(0.0, 3.0),
                egui::Modifiers::COMMAND,
            ),
            wheel_event(
                egui::MouseWheelUnit::Point,
                egui::vec2(0.0, 100.0),
                egui::Modifiers::ALT,
            ),
        ];

        apply_hover_scroll_and_zoom(&mut cam, cursor_lx, cursor_ly, 1.25, &events);

        let expected_zoom = initial_zoom * 1.25;
        assert!((cam.zoom_px_per_nm - expected_zoom).abs() < 1e-12);
        let world_after = cam.local_px_to_world(cursor_lx, cursor_ly);
        assert!((world_before.0 - world_after.0).abs() < 1e-2);
        assert!((world_before.1 - world_after.1).abs() < 1e-2);
    }

    #[test]
    fn gesture_alt_scroll_zooms_when_zoom_delta_is_one() {
        let mut cam = fitted_camera();
        let initial_zoom = cam.zoom_px_per_nm;
        let cursor_lx = 410.0;
        let cursor_ly = 510.0;
        let world_before = cam.local_px_to_world(cursor_lx, cursor_ly);

        let events = [wheel_event(
            egui::MouseWheelUnit::Point,
            egui::vec2(0.0, 50.0),
            egui::Modifiers::ALT,
        )];

        apply_hover_scroll_and_zoom(&mut cam, cursor_lx, cursor_ly, 1.0, &events);

        let expected_zoom = initial_zoom * (1.0 + 50.0 * 0.004);
        assert!((cam.zoom_px_per_nm - expected_zoom).abs() < 1e-12);
        let world_after = cam.local_px_to_world(cursor_lx, cursor_ly);
        assert!((world_before.0 - world_after.0).abs() < 1e-2);
        assert!((world_before.1 - world_after.1).abs() < 1e-2);
    }

    #[test]
    fn gesture_unmodified_point_scroll_pans_without_zooming() {
        let mut cam = fitted_camera();
        let mut expected = cam;
        expected.pan_by_px(42.0, -18.0);

        let events = [wheel_event(
            egui::MouseWheelUnit::Point,
            egui::vec2(42.0, -18.0),
            egui::Modifiers::NONE,
        )];

        apply_hover_scroll_and_zoom(&mut cam, 200.0, 200.0, 1.0, &events);

        assert!((cam.zoom_px_per_nm - expected.zoom_px_per_nm).abs() < 1e-15);
        assert!((cam.pan_x_nm - expected.pan_x_nm).abs() < 1e-6);
        assert!((cam.pan_y_nm - expected.pan_y_nm).abs() < 1e-6);
    }

    #[test]
    fn gesture_line_scroll_zooms_when_zoom_delta_is_one() {
        let mut cam = fitted_camera();
        let initial_zoom = cam.zoom_px_per_nm;
        let cursor_lx = 600.0;
        let cursor_ly = 300.0;
        let world_before = cam.local_px_to_world(cursor_lx, cursor_ly);

        let events = [wheel_event(
            egui::MouseWheelUnit::Line,
            egui::vec2(0.0, 2.0),
            egui::Modifiers::NONE,
        )];

        apply_hover_scroll_and_zoom(&mut cam, cursor_lx, cursor_ly, 1.0, &events);

        let expected_zoom = initial_zoom * 1.1_f64.powf(2.0);
        assert!((cam.zoom_px_per_nm - expected_zoom).abs() < 1e-12);
        let world_after = cam.local_px_to_world(cursor_lx, cursor_ly);
        assert!((world_before.0 - world_after.0).abs() < 1e-2);
        assert!((world_before.1 - world_after.1).abs() < 1e-2);
    }

    #[test]
    fn headless_show_canvas_applies_pending_fit_and_renders_scene_without_panic() {
        let l_outline = Polygon::new(vec![
            WorldPoint::mm(0.0, 0.0),
            WorldPoint::mm(40.0, 0.0),
            WorldPoint::mm(40.0, 20.0),
            WorldPoint::mm(20.0, 20.0),
            WorldPoint::mm(20.0, 40.0),
            WorldPoint::mm(0.0, 40.0),
        ]);
        let cutout = Polygon::new(vec![
            WorldPoint::mm(4.0, 4.0),
            WorldPoint::mm(10.0, 4.0),
            WorldPoint::mm(10.0, 10.0),
            WorldPoint::mm(4.0, 10.0),
        ]);
        let poly_ko = Polygon::new(vec![
            WorldPoint::mm(22.0, 2.0),
            WorldPoint::mm(32.0, 2.0),
            WorldPoint::mm(32.0, 8.0),
            WorldPoint::mm(22.0, 8.0),
        ]);

        let mut builder = Board::builder("canvas_smoke", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
            .outline_polygon(l_outline);
        let net_gnd = builder.add_net("GND");
        builder.add_cutout(cutout);
        builder.add_keepout(
            "ko_rect",
            Rect::from_mm(2.0, 24.0, 12.0, 32.0),
            LayerSet::Single(LayerId::TOP),
        );
        builder.add_polygon_keepout("ko_poly", poly_ko, LayerSet::All);
        builder.add_pad(
            "P1",
            WorldPoint::mm(5.0, 15.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.6),
            },
            0,
            LayerSet::All,
            Some(net_gnd),
            Some(Nm::from_mm(0.8)),
        );
        builder.add_pad(
            "P2",
            WorldPoint::mm(12.0, 15.0),
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(1.0),
            },
            45_000,
            LayerSet::Single(LayerId::TOP),
            Some(net_gnd),
            None,
        );
        builder.add_pad(
            "P3",
            WorldPoint::mm(18.0, 15.0),
            PadShape::Oval {
                width: Nm::from_mm(2.4),
                height: Nm::from_mm(1.2),
            },
            90_000,
            LayerSet::All,
            Some(net_gnd),
            Some(Nm::from_mm(0.6)),
        );
        builder.add_pad(
            "P4",
            WorldPoint::mm(25.0, 15.0),
            PadShape::RoundRect {
                width: Nm::from_mm(2.2),
                height: Nm::from_mm(1.4),
                corner_radius: Nm::from_mm(0.3),
            },
            30_000,
            LayerSet::Single(LayerId::BOTTOM),
            Some(net_gnd),
            None,
        );
        let board = builder.build();

        let static_cache = StaticBoardCache::from_board(&board);
        let vis = LayerVisibility::for_board(&board);
        let pour_zone = FilledZone {
            net: NetId(1),
            layer: LayerId::BOTTOM,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                WorldPoint::mm(1.0, 1.0),
                WorldPoint::mm(39.0, 1.0),
                WorldPoint::mm(39.0, 19.0),
                WorldPoint::mm(19.0, 19.0),
                WorldPoint::mm(19.0, 39.0),
                WorldPoint::mm(1.0, 39.0),
            ]))],
        };
        let chunk = Arc::new(NetCopper {
            tracks: vec![
                Track {
                    start: WorldPoint::mm(5.0, 15.0),
                    end: WorldPoint::mm(12.0, 15.0),
                    width: Nm::from_mm(0.4),
                    layer: LayerId::TOP,
                    net: net_gnd,
                },
                Track {
                    start: WorldPoint::mm(12.0, 15.0),
                    end: WorldPoint::mm(18.0, 10.0),
                    width: Nm::from_mm(0.8),
                    layer: LayerId::TOP,
                    net: net_gnd,
                },
            ],
            vias: vec![Via {
                position: WorldPoint::mm(18.0, 10.0),
                diameter: Nm::from_mm(0.8),
                drill: Nm::from_mm(0.4),
                net: net_gnd,
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            }],
        });
        let snapshot = FrameSnapshot {
            locked: vec![chunk],
            nets: Vec::new(),
            pours: vec![Arc::new(pour_zone)],
            pour_revision: 1,
        };

        let ctx = egui::Context::default();
        let mut canvas = BoardCanvasState::new();
        assert!(canvas.pending_fit);

        let raw_input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(800.0, 600.0),
            )),
            ..Default::default()
        };

        let output = ctx.run_ui(raw_input.clone(), |ui| {
            canvas.show_canvas(
                ui,
                Some(CanvasFrame {
                    run_id: 1,
                    static_cache: &static_cache,
                    snapshot: &snapshot,
                }),
                &vis,
            );
        });
        output.drop_without_applying_deltas();

        assert!(!canvas.pending_fit);
        // Board center (20 mm, 20 mm) should now project to the center of the 800x600 viewport.
        let (cx, cy) = canvas.camera.world_to_local_px(20_000_000.0, 20_000_000.0);
        assert!((cx - 400.0).abs() < 1.0);
        assert!((cy - 300.0).abs() < 1.0);

        // Also ensure empty-frame rendering and reset_for_run / request_fit work cleanly.
        canvas.reset_for_run(2);
        canvas.request_fit();
        assert!(canvas.pending_fit);
        let empty_output = ctx.run_ui(raw_input, |ui| {
            canvas.show_canvas(ui, None, &vis);
        });
        empty_output.drop_without_applying_deltas();
        assert!(canvas.pending_fit);
    }
}
