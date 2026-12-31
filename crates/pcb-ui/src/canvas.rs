//! 2D board camera, static/pour geometry caches, and isolated `BoardCanvas` GPUI entity.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, HashMap};
use std::rc::Rc;
use std::sync::{Arc, RwLock, Weak};

use gpui_kit::{
    App, Bounds, ContentMask, Context, Corners, Hsla, InteractiveElement, IntoElement, LineCap,
    LineJoin, MouseButton, MouseDownEvent, MouseMoveEvent, MouseUpEvent, ParentElement,
    PathBuilder, PathStyle, PinchEvent, Pixels, Point as GpuiPoint, Render, ScrollDelta,
    ScrollEvent, StrokeOptions, Styled, Window, canvas, div, fill, point as gpui_point, px, rgb,
    rgba, size as gpui_size,
};
use pcb_core::{
    Board, FilledPolygon, FilledZone, LayerId, LayerSet, PadShape, Point as WorldPoint, Rect,
    Track, Via,
};
use pcb_trace::{FrameSnapshot, TimelineStore};
use pcb_workbench::camera::{Camera, WorldAabb};
use pcb_workbench::palette::{
    BOARD_OUTLINE_RGB, BOARD_SUBSTRATE_RGB, CANVAS_BACKDROP_RGB, CUTOUT_FILL_RGB, DRILL_HOLE_RGB,
    FALLBACK_LAYER_RGB, KEEPOUT_FILL_ALPHA, KEEPOUT_FILL_RGB, KEEPOUT_STROKE_RGB,
    MIN_COPPER_CIRCLE_RADIUS_PX, MIN_COPPER_STROKE_PX, MULTI_LAYER_PAD_RGB, PAD_ALPHA, POUR_ALPHA,
    TRACK_ALPHA, VIA_OUTER_RGB, drill_radius_px, parse_hex_rgb,
};
use pcb_workbench::state::LayerVisibility;

/// Number of line segments used to approximate a circle/oval arc in `PathBuilder`.
const CIRCLE_SEGMENTS: usize = 20;
/// Maximum number of cached copper pour meshes before sweeping dead entries / oldest eviction.
const POUR_MESH_CACHE_CAP: usize = 1_024;

/// GPUI window-coordinate projection helper for [`Camera`].
trait CameraGpuiExt {
    /// Project a world point into absolute GPUI window pixels inside `bounds`.
    fn world_to_window(&self, p: WorldPoint, bounds: Bounds<Pixels>) -> GpuiPoint<Pixels>;
}

impl CameraGpuiExt for Camera {
    fn world_to_window(&self, p: WorldPoint, bounds: Bounds<Pixels>) -> GpuiPoint<Pixels> {
        let (lx, ly) = self.world_to_local_px(p.x.0 as f64, p.y.0 as f64);
        gpui_point(
            bounds.origin.x + px(lx as f32),
            bounds.origin.y + px(ly as f32),
        )
    }
}

fn color_with_alpha(rgb_u32: u32, alpha: u8) -> Hsla {
    rgba((rgb_u32 << 8) | u32::from(alpha)).into()
}

/// Cached geometry for a single pad on the static board.
struct CachedPad {
    position: WorldPoint,
    copper_center: WorldPoint,
    shape: PadShape,
    world_polygons: Vec<Vec<WorldPoint>>,
    rotation_mdeg: i32,
    drill: Option<pcb_core::DrillShape>,
    layers: LayerSet,
    color_rgb: u32,
    aabb: WorldAabb,
}

impl CachedPad {
    fn is_visible(&self, vis: &LayerVisibility) -> bool {
        if !vis.pads {
            return false;
        }
        match &self.layers {
            LayerSet::Single(l) => vis.is_layer_visible(*l),
            LayerSet::Some(ls) => ls.iter().any(|l| vis.is_layer_visible(*l)),
            LayerSet::All => true,
        }
    }
}

enum CachedKeepoutGeom {
    Rect(Rect),
    Polygon(Vec<WorldPoint>),
}

struct CachedKeepout {
    geom: CachedKeepoutGeom,
    aabb: WorldAabb,
}

/// Immutable board geometry cache rebuilt only when a new fixture is loaded.
pub struct StaticBoardCache {
    outline_rect: Rect,
    outline_polygon: Option<Vec<WorldPoint>>,
    cutouts: Vec<(Vec<WorldPoint>, WorldAabb)>,
    keepouts: Vec<CachedKeepout>,
    pads: Vec<CachedPad>,
    /// Copper layers ordered bottom-to-top for z-order painting.
    layer_order: Vec<LayerId>,
    layer_colors: BTreeMap<LayerId, u32>,
}

impl StaticBoardCache {
    /// Precompute world-space geometry and AABBs from `board`.
    pub fn from_board(board: &Board) -> Self {
        let outline_polygon = board
            .outline_polygon
            .as_ref()
            .filter(|p| p.vertices.len() >= 3)
            .map(|p| p.vertices.clone());

        let cutouts = board
            .cutouts
            .iter()
            .filter_map(|c| {
                if c.vertices.len() < 3 {
                    return None;
                }
                let aabb = WorldAabb::from_points(&c.vertices)?;
                Some((c.vertices.clone(), aabb))
            })
            .collect();

        let keepouts = board
            .keepouts
            .iter()
            .map(|ko| {
                if let Some(poly) = &ko.polygon
                    && poly.vertices.len() >= 3
                {
                    let aabb = WorldAabb::from_points(&poly.vertices)
                        .unwrap_or_else(|| WorldAabb::from_rect(ko.rect));
                    CachedKeepout {
                        geom: CachedKeepoutGeom::Polygon(poly.vertices.clone()),
                        aabb,
                    }
                } else {
                    CachedKeepout {
                        geom: CachedKeepoutGeom::Rect(ko.rect),
                        aabb: WorldAabb::from_rect(ko.rect),
                    }
                }
            })
            .collect();

        let layer_order: Vec<LayerId> = board.layers.iter().rev().map(|l| l.id).collect();
        let mut layer_colors = BTreeMap::new();
        for layer in &board.layers {
            let hex = pcb_core::layer_color(board, layer.id);
            layer_colors.insert(layer.id, parse_hex_rgb(hex));
        }

        let pads = board
            .pads
            .iter()
            .map(|pad| {
                let color_rgb = match &pad.layers {
                    LayerSet::Single(l) => layer_colors
                        .get(l)
                        .copied()
                        .unwrap_or_else(|| parse_hex_rgb(pcb_core::layer_color(board, *l))),
                    LayerSet::All | LayerSet::Some(_) => MULTI_LAYER_PAD_RGB,
                };
                let copper_center = pad.copper_center();
                let bb = pad.total_bbox();
                let world_polygons = pad
                    .world_polygons()
                    .map(|ps| ps.into_iter().map(|p| p.vertices).collect())
                    .unwrap_or_default();
                CachedPad {
                    position: pad.position,
                    copper_center,
                    shape: pad.shape.clone(),
                    world_polygons,
                    rotation_mdeg: pad.rotation_mdeg,
                    drill: pad.drill,
                    layers: pad.layers.clone(),
                    color_rgb,
                    aabb: WorldAabb::new(
                        bb.min.x.0 as f64,
                        bb.min.y.0 as f64,
                        bb.max.x.0 as f64,
                        bb.max.y.0 as f64,
                    ),
                }
            })
            .collect();

        Self {
            outline_rect: board.outline,
            outline_polygon,
            cutouts,
            keepouts,
            pads,
            layer_order,
            layer_colors,
        }
    }

    fn layer_color_rgb(&self, layer: LayerId) -> u32 {
        self.layer_colors
            .get(&layer)
            .copied()
            .unwrap_or(FALLBACK_LAYER_RGB)
    }
}

enum CachedPourPoly {
    DirectRing {
        vertices: Vec<WorldPoint>,
        aabb: WorldAabb,
    },
    Triangles {
        vertices: Vec<WorldPoint>,
        indices: Vec<usize>,
        aabb: WorldAabb,
    },
}

struct CachedZoneMesh {
    polygons: Vec<CachedPourPoly>,
    aabb: WorldAabb,
}

fn triangulate_filled_polygon(poly: &FilledPolygon) -> Option<CachedPourPoly> {
    if poly.outer.vertices.len() < 3 {
        return None;
    }
    let aabb = WorldAabb::from_points(&poly.outer.vertices)?;

    // Triangulate any polygon with holes or more than 4 outer vertices (including KiCad
    // keyhole-seam pours where `holes.is_empty()` but `outer.vertices.len() > 4`).
    if !poly.holes.is_empty() || poly.outer.vertices.len() > 4 {
        let origin = poly.outer.vertices[0];
        let total_verts =
            poly.outer.vertices.len() + poly.holes.iter().map(|h| h.vertices.len()).sum::<usize>();
        let mut vertices = Vec::with_capacity(total_verts);
        let mut flat_coords = Vec::with_capacity(total_verts * 2);
        let mut hole_indices = Vec::with_capacity(poly.holes.len());

        for &p in &poly.outer.vertices {
            vertices.push(p);
            flat_coords.push((p.x.0 - origin.x.0) as f64);
            flat_coords.push((p.y.0 - origin.y.0) as f64);
        }
        for hole in &poly.holes {
            if hole.vertices.len() < 3 {
                continue;
            }
            hole_indices.push(vertices.len());
            for &p in &hole.vertices {
                vertices.push(p);
                flat_coords.push((p.x.0 - origin.x.0) as f64);
                flat_coords.push((p.y.0 - origin.y.0) as f64);
            }
        }

        if let Ok(indices) = earcutr::earcut(&flat_coords, &hole_indices, 2)
            && indices.len() >= 3
        {
            return Some(CachedPourPoly::Triangles {
                vertices,
                indices,
                aabb,
            });
        }
    }

    Some(CachedPourPoly::DirectRing {
        vertices: poly.outer.vertices.clone(),
        aabb,
    })
}

fn build_zone_mesh(zone: &FilledZone) -> CachedZoneMesh {
    let mut polygons = Vec::with_capacity(zone.polygons.len());
    let mut zone_aabb: Option<WorldAabb> = None;
    for fp in &zone.polygons {
        if let Some(cached) = triangulate_filled_polygon(fp) {
            let poly_aabb = match &cached {
                CachedPourPoly::DirectRing { aabb, .. }
                | CachedPourPoly::Triangles { aabb, .. } => *aabb,
            };
            zone_aabb = Some(match zone_aabb {
                None => poly_aabb,
                Some(acc) => WorldAabb::new(
                    acc.min_x.min(poly_aabb.min_x),
                    acc.min_y.min(poly_aabb.min_y),
                    acc.max_x.max(poly_aabb.max_x),
                    acc.max_y.max(poly_aabb.max_y),
                ),
            });
            polygons.push(cached);
        }
    }
    CachedZoneMesh {
        polygons,
        aabb: zone_aabb.unwrap_or_else(|| WorldAabb::new(0.0, 0.0, 0.0, 0.0)),
    }
}

struct PourMeshEntry {
    weak: Weak<FilledZone>,
    mesh: Rc<CachedZoneMesh>,
    inserted_seq: u64,
}

/// Cache of triangulated copper pour meshes keyed by `Arc::as_ptr(zone) as usize` with a
/// [`Weak<FilledZone>`] ABA guard.
///
/// Cleared on fixture switch or new `run_id`, and bounded to [`POUR_MESH_CACHE_CAP`] entries by
/// sweeping dead `Weak` entries and falling back to oldest-entry eviction if still over cap.
#[derive(Default)]
pub struct PourMeshCache {
    active_run_id: u64,
    next_seq: u64,
    entries: HashMap<usize, PourMeshEntry>,
}

impl PourMeshCache {
    /// Clear all cached pour meshes and bind the cache to `run_id`.
    pub fn reset_for_run(&mut self, run_id: u64) {
        if self.active_run_id != run_id {
            self.entries.clear();
            self.active_run_id = run_id;
            self.next_seq = 0;
        }
    }

    fn evict_over_cap(&mut self, keep_key: usize) {
        self.entries
            .retain(|_, entry| entry.weak.strong_count() > 0);

        while self.entries.len() > POUR_MESH_CACHE_CAP {
            let oldest_key = self
                .entries
                .iter()
                .filter(|&(&k, _)| k != keep_key)
                .min_by_key(|(_, entry)| entry.inserted_seq)
                .map(|(&k, _)| k);
            match oldest_key {
                Some(k) => {
                    self.entries.remove(&k);
                }
                None => break,
            }
        }
    }

    fn get_or_build(&mut self, run_id: u64, zone: &Arc<FilledZone>) -> Rc<CachedZoneMesh> {
        self.reset_for_run(run_id);
        let key = Arc::as_ptr(zone) as usize;
        let zone_weak = Arc::downgrade(zone);

        if let Some(existing) = self.entries.get(&key)
            && existing.weak.strong_count() > 0
            && existing.weak.ptr_eq(&zone_weak)
        {
            return Rc::clone(&existing.mesh);
        }

        let mesh = Rc::new(build_zone_mesh(zone.as_ref()));
        let seq = self.next_seq;
        self.next_seq = self.next_seq.wrapping_add(1);
        self.entries.insert(
            key,
            PourMeshEntry {
                weak: zone_weak,
                mesh: Rc::clone(&mesh),
                inserted_seq: seq,
            },
        );

        if self.entries.len() > POUR_MESH_CACHE_CAP {
            self.evict_over_cap(key);
        }

        mesh
    }
}

struct MemoizedFrame {
    run_id: u64,
    evicted_count: usize,
    frame_index: usize,
    snapshot: Rc<FrameSnapshot>,
}

/// Isolated GPUI `Entity` rendering the interactive 2D PCB viewport.
///
/// Memoizes `(run_id, evicted_count, frame_index)` -> `Rc<FrameSnapshot>` so pan, zoom, and
/// layer-visibility repaints never acquire [`TimelineStore`]'s `RwLock`, while compaction and
/// empty Frame 0 startups never serve stale snapshots.
pub struct BoardCanvas {
    static_cache: Option<Rc<StaticBoardCache>>,
    run_id: u64,
    store: Option<Arc<RwLock<TimelineStore>>>,
    frame_index: Option<usize>,
    evicted_count: usize,
    memoized_frame: Option<MemoizedFrame>,
    pour_cache: Rc<RefCell<PourMeshCache>>,
    visibility: LayerVisibility,
    camera: Rc<RefCell<Camera>>,
    pending_fit: Rc<Cell<bool>>,
    last_bounds: Rc<Cell<Bounds<Pixels>>>,
    dragging: bool,
    last_drag_pos: Option<GpuiPoint<Pixels>>,
}

impl Default for BoardCanvas {
    fn default() -> Self {
        Self::new()
    }
}

impl BoardCanvas {
    /// Create an empty `BoardCanvas` waiting for its first board load.
    pub fn new() -> Self {
        Self {
            static_cache: None,
            run_id: 0,
            store: None,
            frame_index: None,
            evicted_count: 0,
            memoized_frame: None,
            pour_cache: Rc::new(RefCell::new(PourMeshCache::default())),
            visibility: LayerVisibility::default(),
            camera: Rc::new(RefCell::new(Camera::default())),
            pending_fit: Rc::new(Cell::new(true)),
            last_bounds: Rc::new(Cell::new(Bounds::default())),
            dragging: false,
            last_drag_pos: None,
        }
    }

    /// Replace the loaded board and active timeline (clears pour cache and triggers fit-to-board).
    pub fn set_board(
        &mut self,
        board: &Board,
        run_id: u64,
        store: Arc<RwLock<TimelineStore>>,
        frame_index: Option<usize>,
        visibility: LayerVisibility,
        cx: &mut Context<Self>,
    ) {
        let evicted_count = store
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .evicted_count();
        self.static_cache = Some(Rc::new(StaticBoardCache::from_board(board)));
        self.run_id = run_id;
        self.store = Some(store);
        self.frame_index = frame_index;
        self.evicted_count = evicted_count;
        self.memoized_frame = None;
        self.pour_cache.borrow_mut().reset_for_run(run_id);
        self.visibility = visibility;
        self.pending_fit.set(true);
        cx.notify();
    }

    /// Switch the timeline for the currently loaded board (e.g. changing engine mode).
    pub fn set_timeline(
        &mut self,
        run_id: u64,
        store: Arc<RwLock<TimelineStore>>,
        frame_index: Option<usize>,
        evicted_count: usize,
        cx: &mut Context<Self>,
    ) {
        let run_changed = self.run_id != run_id;
        self.run_id = run_id;
        self.store = Some(store);
        self.frame_index = frame_index;
        self.evicted_count = evicted_count;
        if run_changed {
            self.memoized_frame = None;
            self.pour_cache.borrow_mut().reset_for_run(run_id);
        }
        cx.notify();
    }

    fn set_frame_state(&mut self, frame_index: Option<usize>, evicted_count: usize) -> bool {
        if self.frame_index != frame_index || self.evicted_count != evicted_count {
            self.frame_index = frame_index;
            self.evicted_count = evicted_count;
            true
        } else {
            false
        }
    }

    /// Update the active timeline frame index and eviction watermark without changing the board
    /// or camera.
    pub fn set_frame(
        &mut self,
        frame_index: Option<usize>,
        evicted_count: usize,
        cx: &mut Context<Self>,
    ) {
        if self.set_frame_state(frame_index, evicted_count) {
            cx.notify();
        }
    }

    /// Update layer/overlay visibility without re-reading [`TimelineStore`].
    pub fn set_visibility(&mut self, visibility: LayerVisibility, cx: &mut Context<Self>) {
        if self.visibility != visibility {
            self.visibility = visibility;
            cx.notify();
        }
    }

    /// Schedule a one-shot fit-to-board on the next `prepaint`.
    pub fn request_fit(&mut self, cx: &mut Context<Self>) {
        self.pending_fit.set(true);
        cx.notify();
    }

    fn resolve_snapshot(&mut self) -> Rc<FrameSnapshot> {
        let Some(frame_index) = self.frame_index else {
            return Rc::new(FrameSnapshot::default());
        };
        if let Some(cached) = &self.memoized_frame
            && cached.run_id == self.run_id
            && cached.evicted_count == self.evicted_count
            && cached.frame_index == frame_index
        {
            return Rc::clone(&cached.snapshot);
        }

        let Some(store) = &self.store else {
            return Rc::new(FrameSnapshot::default());
        };
        let guard = store.read().unwrap_or_else(|e| e.into_inner());
        if guard.is_empty() {
            return Rc::new(FrameSnapshot::default());
        }
        let actual_evicted = guard.evicted_count();
        let snap = Rc::new(guard.frame_at(frame_index));
        drop(guard);

        self.evicted_count = actual_evicted;
        self.memoized_frame = Some(MemoizedFrame {
            run_id: self.run_id,
            evicted_count: actual_evicted,
            frame_index,
            snapshot: Rc::clone(&snap),
        });
        snap
    }
}

fn track_aabb(t: &Track) -> WorldAabb {
    let half_w = (t.width.0 as f64) * 0.5;
    let min_x = (t.start.x.0.min(t.end.x.0) as f64) - half_w;
    let max_x = (t.start.x.0.max(t.end.x.0) as f64) + half_w;
    let min_y = (t.start.y.0.min(t.end.y.0) as f64) - half_w;
    let max_y = (t.start.y.0.max(t.end.y.0) as f64) + half_w;
    WorldAabb::new(min_x, min_y, max_x, max_y)
}

fn via_aabb(v: &Via) -> WorldAabb {
    let r = (v.diameter.0 as f64) * 0.5;
    let cx = v.position.x.0 as f64;
    let cy = v.position.y.0 as f64;
    WorldAabb::new(cx - r, cy - r, cx + r, cy + r)
}

fn paint_polygon_fill(
    vertices: &[WorldPoint],
    cam: &Camera,
    bounds: Bounds<Pixels>,
    color: Hsla,
    window: &mut Window,
) {
    if vertices.len() < 3 {
        return;
    }
    let mut pb = PathBuilder::fill();
    let p0 = cam.world_to_window(vertices[0], bounds);
    pb.move_to(p0);
    for &pt in &vertices[1..] {
        pb.line_to(cam.world_to_window(pt, bounds));
    }
    pb.close();
    if let Ok(path) = pb.build() {
        window.paint_path(path, color);
    }
}

fn paint_polygon_stroke(
    vertices: &[WorldPoint],
    cam: &Camera,
    bounds: Bounds<Pixels>,
    stroke_width: Pixels,
    color: Hsla,
    window: &mut Window,
) {
    if vertices.len() < 3 {
        return;
    }
    let mut pb = PathBuilder::stroke(stroke_width);
    let p0 = cam.world_to_window(vertices[0], bounds);
    pb.move_to(p0);
    for &pt in &vertices[1..] {
        pb.line_to(cam.world_to_window(pt, bounds));
    }
    pb.line_to(p0);
    if let Ok(path) = pb.build() {
        window.paint_path(path, color);
    }
}

fn paint_circle_fill(
    center: GpuiPoint<Pixels>,
    radius_px: f32,
    min_radius_px: f32,
    color: Hsla,
    window: &mut Window,
) {
    let r = radius_px.max(min_radius_px);
    if r <= 0.0 {
        return;
    }
    let mut pb = PathBuilder::fill();
    for i in 0..CIRCLE_SEGMENTS {
        let angle = (i as f32) * std::f32::consts::TAU / (CIRCLE_SEGMENTS as f32);
        let pt = gpui_point(
            center.x + px(r * angle.cos()),
            center.y + px(r * angle.sin()),
        );
        if i == 0 {
            pb.move_to(pt);
        } else {
            pb.line_to(pt);
        }
    }
    pb.close();
    if let Ok(path) = pb.build() {
        window.paint_path(path, color);
    }
}

fn paint_rotated_rounded_rect(
    center: GpuiPoint<Pixels>,
    width_px: f32,
    height_px: f32,
    corner_radius_px: f32,
    rotation_mdeg: i32,
    color: Hsla,
    window: &mut Window,
) {
    let hw = (width_px * 0.5).max(0.5);
    let hh = (height_px * 0.5).max(0.5);
    let cr = corner_radius_px.clamp(0.0, hw.min(hh));
    // Board CCW positive angle maps to screen CW negative angle because screen +Y is down.
    let rad = -(rotation_mdeg as f64 / 1000.0).to_radians();
    let (sin_a, cos_a) = (rad.sin() as f32, rad.cos() as f32);

    let transform = |lx: f32, ly: f32| -> GpuiPoint<Pixels> {
        let rx = lx * cos_a - ly * sin_a;
        let ry = lx * sin_a + ly * cos_a;
        gpui_point(center.x + px(rx), center.y + px(ry))
    };

    let mut pb = PathBuilder::fill();
    if cr <= 0.25 {
        pb.move_to(transform(-hw, -hh));
        pb.line_to(transform(hw, -hh));
        pb.line_to(transform(hw, hh));
        pb.line_to(transform(-hw, hh));
        pb.close();
    } else {
        const ARC_STEPS: usize = 4;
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
        let mut first = true;
        for (ccx, ccy, a0, a1) in corners {
            for s in 0..=ARC_STEPS {
                let t = (s as f32) / (ARC_STEPS as f32);
                let a = a0 + (a1 - a0) * t;
                let pt = transform(ccx + cr * a.cos(), ccy + cr * a.sin());
                if first {
                    pb.move_to(pt);
                    first = false;
                } else {
                    pb.line_to(pt);
                }
            }
        }
        pb.close();
    }
    if let Ok(path) = pb.build() {
        window.paint_path(path, color);
    }
}

fn diagonal_track_stroke_options(width_px: f32) -> StrokeOptions {
    StrokeOptions {
        line_width: width_px,
        line_cap: LineCap::Round,
        line_join: LineJoin::Round,
        ..Default::default()
    }
}

fn orthogonal_track_cap_radii(width_px: f32) -> Corners<Pixels> {
    Corners::all(px(width_px * 0.5))
}

fn paint_track(
    track: &Track,
    cam: &Camera,
    bounds: Bounds<Pixels>,
    visible_aabb: &WorldAabb,
    color: Hsla,
    window: &mut Window,
) {
    if !track_aabb(track).intersects(visible_aabb) {
        return;
    }

    let w_px =
        ((track.width.0 as f64) * cam.zoom_px_per_nm).max(f64::from(MIN_COPPER_STROKE_PX)) as f32;
    let p1 = cam.world_to_window(track.start, bounds);
    let p2 = cam.world_to_window(track.end, bounds);

    // Fast path: orthogonal tracks use a round-capped paint_quad capsule (zero CPU tessellation).
    if track.start.x == track.end.x || track.start.y == track.end.y {
        let half = px(w_px * 0.5);
        let min_x = p1.x.min(p2.x) - half;
        let max_x = p1.x.max(p2.x) + half;
        let min_y = p1.y.min(p2.y) - half;
        let max_y = p1.y.max(p2.y) + half;
        let rect = Bounds::new(
            gpui_point(min_x, min_y),
            gpui_size(max_x - min_x, max_y - min_y),
        );
        window.paint_quad(fill(rect, color).corner_radii(orthogonal_track_cap_radii(w_px)));
    } else {
        let mut pb = PathBuilder::stroke(px(w_px))
            .with_style(PathStyle::Stroke(diagonal_track_stroke_options(w_px)));
        pb.move_to(p1);
        pb.line_to(p2);
        if let Ok(path) = pb.build() {
            window.paint_path(path, color);
        }
    }
}

struct ScenePaintInput<'a> {
    bounds: Bounds<Pixels>,
    cam: &'a Camera,
    static_cache: &'a StaticBoardCache,
    snapshot: &'a FrameSnapshot,
    run_id: u64,
    vis: &'a LayerVisibility,
}

fn paint_board_scene(
    input: &ScenePaintInput<'_>,
    pour_cache: &mut PourMeshCache,
    window: &mut Window,
) {
    let bounds = input.bounds;
    let cam = input.cam;
    let static_cache = input.static_cache;
    let snapshot = input.snapshot;
    let run_id = input.run_id;
    let vis = input.vis;
    let vw = f32::from(bounds.size.width) as f64;
    let vh = f32::from(bounds.size.height) as f64;
    let visible_aabb = cam.visible_world_aabb(vw, vh);

    // Canvas backdrop
    window.paint_quad(fill(bounds, rgb(CANVAS_BACKDROP_RGB)));

    // 1. Board outline & interior cutouts
    if vis.outline {
        let substrate_color: Hsla = rgb(BOARD_SUBSTRATE_RGB).into();
        let border_color: Hsla = rgb(BOARD_OUTLINE_RGB).into();
        if let Some(poly) = &static_cache.outline_polygon {
            paint_polygon_fill(poly, cam, bounds, substrate_color, window);
            paint_polygon_stroke(poly, cam, bounds, px(1.5), border_color, window);
        } else {
            let tl = cam.world_to_window(
                WorldPoint::new(
                    static_cache.outline_rect.min.x,
                    static_cache.outline_rect.max.y,
                ),
                bounds,
            );
            let br = cam.world_to_window(
                WorldPoint::new(
                    static_cache.outline_rect.max.x,
                    static_cache.outline_rect.min.y,
                ),
                bounds,
            );
            let rect = Bounds::new(tl, gpui_size(br.x - tl.x, br.y - tl.y));
            window.paint_quad(fill(rect, substrate_color));
            let corners = [
                WorldPoint::new(
                    static_cache.outline_rect.min.x,
                    static_cache.outline_rect.min.y,
                ),
                WorldPoint::new(
                    static_cache.outline_rect.max.x,
                    static_cache.outline_rect.min.y,
                ),
                WorldPoint::new(
                    static_cache.outline_rect.max.x,
                    static_cache.outline_rect.max.y,
                ),
                WorldPoint::new(
                    static_cache.outline_rect.min.x,
                    static_cache.outline_rect.max.y,
                ),
            ];
            paint_polygon_stroke(&corners, cam, bounds, px(1.5), border_color, window);
        }

        let cutout_fill: Hsla = rgb(CUTOUT_FILL_RGB).into();
        for (verts, aabb) in &static_cache.cutouts {
            if !aabb.intersects(&visible_aabb) {
                continue;
            }
            paint_polygon_fill(verts, cam, bounds, cutout_fill, window);
            paint_polygon_stroke(verts, cam, bounds, px(1.3), border_color, window);
        }
    }

    // 2. Filled copper pours (bottom-to-top by layer)
    if vis.pours && !snapshot.pours.is_empty() {
        for &layer_id in &static_cache.layer_order {
            if !vis.is_layer_visible(layer_id) {
                continue;
            }
            let fill_color = color_with_alpha(static_cache.layer_color_rgb(layer_id), POUR_ALPHA);
            for zone in &snapshot.pours {
                if zone.layer != layer_id {
                    continue;
                }
                let mesh = pour_cache.get_or_build(run_id, zone);
                if !mesh.aabb.intersects(&visible_aabb) {
                    continue;
                }
                for poly in &mesh.polygons {
                    match poly {
                        CachedPourPoly::DirectRing { vertices, aabb } => {
                            if !aabb.intersects(&visible_aabb) {
                                continue;
                            }
                            paint_polygon_fill(vertices, cam, bounds, fill_color, window);
                        }
                        CachedPourPoly::Triangles {
                            vertices,
                            indices,
                            aabb,
                        } => {
                            if !aabb.intersects(&visible_aabb) {
                                continue;
                            }
                            let mut pb = PathBuilder::fill();
                            let (triangles, _) = indices.as_chunks::<3>();
                            for tri in triangles {
                                let p0 = cam.world_to_window(vertices[tri[0]], bounds);
                                let p1 = cam.world_to_window(vertices[tri[1]], bounds);
                                let p2 = cam.world_to_window(vertices[tri[2]], bounds);
                                pb.move_to(p0);
                                pb.line_to(p1);
                                pb.line_to(p2);
                                pb.close();
                            }
                            if let Ok(path) = pb.build() {
                                window.paint_path(path, fill_color);
                            }
                        }
                    }
                }
            }
        }
    }

    // 3. Keepouts
    if vis.keepouts {
        let ko_fill = color_with_alpha(KEEPOUT_FILL_RGB, KEEPOUT_FILL_ALPHA);
        let ko_stroke: Hsla = rgb(KEEPOUT_STROKE_RGB).into();
        for ko in &static_cache.keepouts {
            if !ko.aabb.intersects(&visible_aabb) {
                continue;
            }
            match &ko.geom {
                CachedKeepoutGeom::Rect(r) => {
                    let tl = cam.world_to_window(WorldPoint::new(r.min.x, r.max.y), bounds);
                    let br = cam.world_to_window(WorldPoint::new(r.max.x, r.min.y), bounds);
                    let rect = Bounds::new(tl, gpui_size(br.x - tl.x, br.y - tl.y));
                    window.paint_quad(fill(rect, ko_fill));
                    let corners = [
                        WorldPoint::new(r.min.x, r.min.y),
                        WorldPoint::new(r.max.x, r.min.y),
                        WorldPoint::new(r.max.x, r.max.y),
                        WorldPoint::new(r.min.x, r.max.y),
                    ];
                    paint_polygon_stroke(&corners, cam, bounds, px(1.0), ko_stroke, window);
                }
                CachedKeepoutGeom::Polygon(verts) => {
                    paint_polygon_fill(verts, cam, bounds, ko_fill, window);
                    paint_polygon_stroke(verts, cam, bounds, px(1.0), ko_stroke, window);
                }
            }
        }
    }

    // 4. Tracks grouped by layer (bottom-to-top)
    for &layer_id in &static_cache.layer_order {
        if !vis.is_layer_visible(layer_id) {
            continue;
        }
        let color = color_with_alpha(static_cache.layer_color_rgb(layer_id), TRACK_ALPHA);
        for chunk in snapshot.locked.iter().chain(snapshot.nets.iter()) {
            for track in &chunk.tracks {
                if track.layer == layer_id {
                    paint_track(track, cam, bounds, &visible_aabb, color, window);
                }
            }
        }
    }

    // 5. Pads (SMD in layer color, THT in #d4a017, drills in #0f172a)
    if vis.pads {
        let drill_color: Hsla = rgb(DRILL_HOLE_RGB).into();
        for pad in &static_cache.pads {
            if !pad.is_visible(vis) || !pad.aabb.intersects(&visible_aabb) {
                continue;
            }
            let center = cam.world_to_window(pad.copper_center, bounds);
            let pad_color = color_with_alpha(pad.color_rgb, PAD_ALPHA);
            let is_axis_aligned = pad.rotation_mdeg % 360_000 == 0;

            match &pad.shape {
                PadShape::Rect { width, height } if is_axis_aligned => {
                    let w_px = ((width.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    let rect = Bounds::new(
                        gpui_point(center.x - px(w_px * 0.5), center.y - px(h_px * 0.5)),
                        gpui_size(px(w_px), px(h_px)),
                    );
                    window.paint_quad(fill(rect, pad_color));
                }
                PadShape::Rect { width, height } => {
                    let w_px = ((width.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    paint_rotated_rounded_rect(
                        center,
                        w_px,
                        h_px,
                        0.0,
                        pad.rotation_mdeg,
                        pad_color,
                        window,
                    );
                }
                PadShape::Circle { diameter } => {
                    let r_px = ((diameter.0 as f64) * cam.zoom_px_per_nm * 0.5) as f32;
                    paint_circle_fill(center, r_px, MIN_COPPER_CIRCLE_RADIUS_PX, pad_color, window);
                }
                PadShape::Oval { width, height } => {
                    let w_px = ((width.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    let r_px = w_px.min(h_px) * 0.5;
                    paint_rotated_rounded_rect(
                        center,
                        w_px,
                        h_px,
                        r_px,
                        pad.rotation_mdeg,
                        pad_color,
                        window,
                    );
                }
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius,
                } => {
                    let w_px = ((width.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    let h_px = ((height.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                    let cr_px = ((corner_radius.0 as f64) * cam.zoom_px_per_nm) as f32;
                    paint_rotated_rounded_rect(
                        center,
                        w_px,
                        h_px,
                        cr_px,
                        pad.rotation_mdeg,
                        pad_color,
                        window,
                    );
                }
                PadShape::Polygons(_) => {
                    for verts in &pad.world_polygons {
                        paint_polygon_fill(verts, cam, bounds, pad_color, window);
                    }
                }
            }

            if let Some(drill) = pad.drill {
                let drill_center = cam.world_to_window(pad.position, bounds);
                match drill {
                    pcb_core::DrillShape::Circle(d) => {
                        if let Some(dr_px) = drill_radius_px(d.0, cam.zoom_px_per_nm) {
                            paint_circle_fill(drill_center, dr_px, 0.0, drill_color, window);
                        }
                    }
                    pcb_core::DrillShape::Oval { width, height } => {
                        if drill_radius_px(width.min(height).0, cam.zoom_px_per_nm).is_some() {
                            let w_px = ((width.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                            let h_px = ((height.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
                            let r_px = w_px.min(h_px) * 0.5;
                            paint_rotated_rounded_rect(
                                drill_center,
                                w_px,
                                h_px,
                                r_px,
                                pad.rotation_mdeg,
                                drill_color,
                                window,
                            );
                        }
                    }
                }
            }
        }
    }

    // 6. Vias (uniformly styled: #e2e8f0 outer ring, #0f172a drill)
    if vis.vias {
        let via_outer: Hsla = rgb(VIA_OUTER_RGB).into();
        let via_drill: Hsla = rgb(DRILL_HOLE_RGB).into();
        for chunk in snapshot.locked.iter().chain(snapshot.nets.iter()) {
            for via in &chunk.vias {
                if !via_aabb(via).intersects(&visible_aabb) {
                    continue;
                }
                let center = cam.world_to_window(via.position, bounds);
                let outer_r = ((via.diameter.0 as f64) * cam.zoom_px_per_nm * 0.5) as f32;
                paint_circle_fill(
                    center,
                    outer_r,
                    MIN_COPPER_CIRCLE_RADIUS_PX,
                    via_outer,
                    window,
                );
                if let Some(inner_r) = drill_radius_px(via.drill.0, cam.zoom_px_per_nm) {
                    paint_circle_fill(center, inner_r, 0.0, via_drill, window);
                }
            }
        }
    }
}

impl Render for BoardCanvas {
    fn render(&mut self, _window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let snapshot = self.resolve_snapshot();
        let static_cache = self.static_cache.as_ref().map(Rc::clone);
        let pour_cache = Rc::clone(&self.pour_cache);
        let camera = Rc::clone(&self.camera);
        let pending_fit = Rc::clone(&self.pending_fit);
        let last_bounds = Rc::clone(&self.last_bounds);
        let visibility = self.visibility.clone();
        let run_id = self.run_id;

        div()
            .id("board-canvas")
            .size_full()
            .overflow_hidden()
            .bg(rgb(CANVAS_BACKDROP_RGB))
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|this, event: &MouseDownEvent, _window, cx| {
                    this.dragging = true;
                    this.last_drag_pos = Some(event.position);
                    cx.stop_propagation();
                }),
            )
            .on_mouse_move(cx.listener(|this, event: &MouseMoveEvent, _window, cx| {
                if !this.dragging {
                    return;
                }
                if let Some(prev) = this.last_drag_pos {
                    let dx = f32::from(event.position.x - prev.x) as f64;
                    let dy = f32::from(event.position.y - prev.y) as f64;
                    this.camera.borrow_mut().pan_by_px(dx, dy);
                    this.last_drag_pos = Some(event.position);
                    cx.notify();
                }
            }))
            .on_mouse_up(
                MouseButton::Left,
                cx.listener(|this, _event: &MouseUpEvent, _window, _cx| {
                    this.dragging = false;
                    this.last_drag_pos = None;
                }),
            )
            .on_mouse_up_out(
                MouseButton::Left,
                cx.listener(|this, _event: &MouseUpEvent, _window, _cx| {
                    this.dragging = false;
                    this.last_drag_pos = None;
                }),
            )
            .on_pinch(cx.listener(|this, event: &PinchEvent, _window, cx| {
                let bounds = this.last_bounds.get();
                let lx = f32::from(event.position.x - bounds.origin.x) as f64;
                let ly = f32::from(event.position.y - bounds.origin.y) as f64;
                let factor = (1.0 + event.delta).clamp(0.70, 1.40) as f64;
                this.camera.borrow_mut().zoom_at_local_px(lx, ly, factor);
                cx.stop_propagation();
                cx.notify();
            }))
            .on_scroll(cx.listener(|this, event: &ScrollEvent, _window, cx| {
                let bounds = this.last_bounds.get();
                let lx = f32::from(event.position.x - bounds.origin.x) as f64;
                let ly = f32::from(event.position.y - bounds.origin.y) as f64;
                match event.delta {
                    ScrollDelta::Lines(lines) => {
                        let factor = (1.0 + lines.y * 0.12).clamp(0.50, 2.0) as f64;
                        this.camera.borrow_mut().zoom_at_local_px(lx, ly, factor);
                    }
                    ScrollDelta::Pixels(delta) => {
                        if event.modifiers.platform
                            || event.modifiers.control
                            || event.modifiers.alt
                        {
                            let factor =
                                (1.0 + f32::from(delta.y) * 0.004).clamp(0.70, 1.40) as f64;
                            this.camera.borrow_mut().zoom_at_local_px(lx, ly, factor);
                        } else {
                            let dx = f32::from(delta.x) as f64;
                            let dy = f32::from(delta.y) as f64;
                            this.camera.borrow_mut().pan_by_px(dx, dy);
                        }
                    }
                }
                cx.stop_propagation();
                cx.notify();
            }))
            .child(
                canvas(
                    {
                        let static_cache = static_cache.as_ref().map(Rc::clone);
                        let camera = Rc::clone(&camera);
                        let pending_fit = Rc::clone(&pending_fit);
                        let last_bounds = Rc::clone(&last_bounds);
                        move |bounds: Bounds<Pixels>, _window: &mut Window, _cx: &mut App| {
                            last_bounds.set(bounds);
                            if pending_fit.get()
                                && let Some(cache) = &static_cache
                            {
                                let w = f32::from(bounds.size.width) as f64;
                                let h = f32::from(bounds.size.height) as f64;
                                if camera.borrow_mut().fit_board(cache.outline_rect, w, h) {
                                    pending_fit.set(false);
                                }
                            }
                            bounds
                        }
                    },
                    move |bounds: Bounds<Pixels>,
                          _prepaint_bounds: Bounds<Pixels>,
                          window: &mut Window,
                          _cx: &mut App| {
                        let cam_snapshot = *camera.borrow();
                        window.with_content_mask(Some(ContentMask { bounds }), |window| {
                            if let Some(cache) = &static_cache {
                                let mut pour_guard = pour_cache.borrow_mut();
                                let input = ScenePaintInput {
                                    bounds,
                                    cam: &cam_snapshot,
                                    static_cache: cache,
                                    snapshot: &snapshot,
                                    run_id,
                                    vis: &visibility,
                                };
                                paint_board_scene(&input, &mut pour_guard, window);
                            } else {
                                window.paint_quad(fill(bounds, rgb(CANVAS_BACKDROP_RGB)));
                            }
                        });
                    },
                )
                .size_full(),
            )
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{FilledZoneKind, NetId, Nm, Polygon, RouteEvent, RoutePhase};
    use pcb_trace::TimelineLimits;

    use super::*;

    fn make_rect_zone(x_max_mm: f64) -> Arc<FilledZone> {
        let rect = Polygon::new(vec![
            WorldPoint::mm(0.0, 0.0),
            WorldPoint::mm(x_max_mm, 0.0),
            WorldPoint::mm(x_max_mm, 4.0),
            WorldPoint::mm(0.0, 4.0),
        ]);
        Arc::new(FilledZone {
            net: NetId(1),
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(rect)],
        })
    }

    #[test]
    fn pour_mesh_cache_triangulates_non_trivial_polygons_and_resets_on_new_run() {
        // Concave L-shape (6 vertices, no holes) must be triangulated via earcutr.
        let l_shape = Polygon::new(vec![
            WorldPoint::mm(0.0, 0.0),
            WorldPoint::mm(10.0, 0.0),
            WorldPoint::mm(10.0, 4.0),
            WorldPoint::mm(4.0, 4.0),
            WorldPoint::mm(4.0, 10.0),
            WorldPoint::mm(0.0, 10.0),
        ]);
        let zone = Arc::new(FilledZone {
            net: NetId(1),
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(l_shape)],
        });

        let mut cache = PourMeshCache::default();
        let m1 = cache.get_or_build(1, &zone);
        let m2 = cache.get_or_build(1, &zone);
        assert!(Rc::ptr_eq(&m1, &m2));
        assert!(matches!(
            m1.polygons.first(),
            Some(CachedPourPoly::Triangles { indices, .. }) if indices.len() >= 12
        ));

        cache.reset_for_run(2);
        assert!(cache.entries.is_empty());
    }

    #[test]
    fn pour_mesh_cache_weak_aba_guard_sweeps_dead_and_evicts_oldest_over_cap() {
        let mut cache = PourMeshCache::default();

        // Populate POUR_MESH_CACHE_CAP entries whose Arcs are dropped immediately, leaving dead
        // Weak guards in the cache.
        for i in 0..POUR_MESH_CACHE_CAP {
            let dead_zone = make_rect_zone(1.0 + i as f64);
            let _ = cache.get_or_build(1, &dead_zone);
        }
        assert_eq!(cache.entries.len(), POUR_MESH_CACHE_CAP);

        // Inserting one live zone pushes past POUR_MESH_CACHE_CAP and sweeps all dead Weak entries.
        let survivor = make_rect_zone(99.0);
        let survivor_mesh = cache.get_or_build(1, &survivor);
        assert_eq!(cache.entries.len(), 1);
        assert!(Rc::ptr_eq(
            &survivor_mesh,
            &cache.get_or_build(1, &survivor)
        ));

        // Verify Weak ABA guard: if a dead Weak entry is left at a slot, a distinct live zone at
        // another address builds a fresh mesh, and a dead Weak never matches any live Arc.
        let dead_key = Arc::as_ptr(&survivor) as usize;
        let dropped_zone = make_rect_zone(5.0);
        let dropped_weak = Arc::downgrade(&dropped_zone);
        drop(dropped_zone);
        cache.entries.get_mut(&dead_key).unwrap().weak = dropped_weak;
        let rebuilt = cache.get_or_build(1, &survivor);
        assert!(!Rc::ptr_eq(&survivor_mesh, &rebuilt));

        // Now fill past cap with simultaneously LIVE zones: dead sweep removes 0 entries, so
        // oldest-entry eviction must cap size at POUR_MESH_CACHE_CAP and evict the oldest zone.
        cache.reset_for_run(2);
        let mut live_zones = Vec::with_capacity(POUR_MESH_CACHE_CAP + 4);
        for i in 0..POUR_MESH_CACHE_CAP {
            let z = make_rect_zone(2.0 + i as f64);
            let _ = cache.get_or_build(2, &z);
            live_zones.push(z);
        }
        assert_eq!(cache.entries.len(), POUR_MESH_CACHE_CAP);
        let oldest_key = Arc::as_ptr(&live_zones[0]) as usize;
        assert!(cache.entries.contains_key(&oldest_key));

        let extra = make_rect_zone(5000.0);
        let _ = cache.get_or_build(2, &extra);
        assert_eq!(cache.entries.len(), POUR_MESH_CACHE_CAP);
        assert!(!cache.entries.contains_key(&oldest_key));
        assert!(cache.entries.contains_key(&(Arc::as_ptr(&extra) as usize)));
    }

    #[test]
    fn board_canvas_never_memoizes_empty_frame_zero_and_invalidates_on_compaction() {
        let mut builder = Board::builder("canvas_memo", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let net1 = builder.add_net("SIG1");
        let board = builder.build();

        let store = Arc::new(RwLock::new(TimelineStore::with_limits(
            &board,
            TimelineLimits { max_events: 4 },
        )));
        let mut canvas = BoardCanvas::new();
        canvas.run_id = 1;
        canvas.store = Some(Arc::clone(&store));

        // Before Event 0 arrives: neither None nor Some(0) may memoize an empty snapshot.
        let empty_none = canvas.resolve_snapshot();
        assert!(empty_none.nets.is_empty());
        assert!(canvas.memoized_frame.is_none());

        canvas.frame_index = Some(0);
        let empty_zero = canvas.resolve_snapshot();
        assert!(empty_zero.nets.is_empty());
        assert!(canvas.memoized_frame.is_none());

        // Reset back to None (the startup state) and push Event 0 with a track.
        canvas.frame_index = None;
        let t0 = Track {
            net: net1,
            layer: LayerId::TOP,
            start: WorldPoint::mm(1.0, 1.0),
            end: WorldPoint::mm(5.0, 1.0),
            width: Nm::from_um(200),
        };
        store.write().unwrap().push(RouteEvent::NetRouted {
            net: net1,
            tracks: vec![t0.clone()],
            vias: Vec::new(),
        });

        // Transitioning None -> Some(0) must register as a change and resolve Event 0's track.
        assert!(canvas.set_frame_state(Some(0), 0));
        let f0 = canvas.resolve_snapshot();
        assert_eq!(f0.nets.len(), 1);
        assert_eq!(f0.nets[0].tracks, vec![t0]);
        assert!(canvas.memoized_frame.is_some());

        // Repeated resolve on identical (run_id, evicted_count, frame_index) returns cached Rc.
        let f0_again = canvas.resolve_snapshot();
        assert!(Rc::ptr_eq(&f0, &f0_again));

        // Push more events to trigger compaction (max_events = 4) and update net1 to a new track.
        let t_new = Track {
            net: net1,
            layer: LayerId::TOP,
            start: WorldPoint::mm(2.0, 3.0),
            end: WorldPoint::mm(9.0, 3.0),
            width: Nm::from_um(250),
        };
        {
            let mut guard = store.write().unwrap();
            guard.push(RouteEvent::NetRouted {
                net: net1,
                tracks: vec![t_new.clone()],
                vias: Vec::new(),
            });
            for _ in 0..4 {
                guard.push(RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                });
            }
        }

        let evicted = store.read().unwrap().evicted_count();
        assert!(evicted > 0);
        // Even though frame_index stays Some(0), a new evicted_count must invalidate memoization.
        assert!(canvas.set_frame_state(Some(0), evicted));
        let f0_post_compact = canvas.resolve_snapshot();
        assert!(!Rc::ptr_eq(&f0, &f0_post_compact));
        assert_eq!(f0_post_compact.nets.len(), 1);
        assert_eq!(f0_post_compact.nets[0].tracks, vec![t_new]);
    }

    #[test]
    fn orthogonal_and_diagonal_tracks_use_round_cap_parity() {
        let w = 6.0_f32;
        let radii = orthogonal_track_cap_radii(w);
        assert_eq!(radii, Corners::all(px(3.0)));

        let stroke = diagonal_track_stroke_options(w);
        assert_eq!(stroke.line_width, w);
        assert_eq!(stroke.line_cap, LineCap::Round);
        assert_eq!(stroke.line_join, LineJoin::Round);
    }
}
