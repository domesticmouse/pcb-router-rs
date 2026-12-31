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

use crate::state::LayerVisibility;

/// Minimum allowed camera zoom (`px / nm`).
pub const MIN_ZOOM_PX_PER_NM: f64 = 1e-8;
/// Maximum allowed camera zoom (`px / nm`).
pub const MAX_ZOOM_PX_PER_NM: f64 = 1e-2;
/// Fit-to-board padding factor on each side (`5%` per side -> `1.10` total span).
const FIT_PADDING_FACTOR: f64 = 1.10;
/// Number of line segments used to approximate a circle/oval arc in `PathBuilder`.
const CIRCLE_SEGMENTS: usize = 20;
/// Maximum number of cached copper pour meshes before sweeping dead entries / oldest eviction.
const POUR_MESH_CACHE_CAP: usize = 1_024;
/// Minimum screen-space radius (px) for copper circles (pads and via outer rings).
const MIN_COPPER_CIRCLE_RADIUS_PX: f32 = 0.75;
/// Minimum screen-space radius (px) below which drill holes are skipped rather than clamped up.
const MIN_DRILL_RADIUS_PX: f32 = 0.5;

/// Axis-aligned bounding box in world nanometers (`f64`).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct WorldAabb {
    /// Minimum X coordinate in nanometers.
    pub min_x: f64,
    /// Minimum Y coordinate in nanometers.
    pub min_y: f64,
    /// Maximum X coordinate in nanometers.
    pub max_x: f64,
    /// Maximum Y coordinate in nanometers.
    pub max_y: f64,
}

impl WorldAabb {
    /// Create a bounding box from min/max nanometer bounds.
    pub const fn new(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    /// Construct from a `pcb_core::Rect`.
    pub const fn from_rect(r: Rect) -> Self {
        Self {
            min_x: r.min.x.0 as f64,
            min_y: r.min.y.0 as f64,
            max_x: r.max.x.0 as f64,
            max_y: r.max.y.0 as f64,
        }
    }

    /// Compute the bounding box of a polygon vertex slice.
    pub fn from_points(pts: &[WorldPoint]) -> Option<Self> {
        let first = pts.first()?;
        let mut min_x = first.x.0 as f64;
        let mut min_y = first.y.0 as f64;
        let mut max_x = min_x;
        let mut max_y = min_y;
        for p in &pts[1..] {
            let x = p.x.0 as f64;
            let y = p.y.0 as f64;
            if x < min_x {
                min_x = x;
            }
            if y < min_y {
                min_y = y;
            }
            if x > max_x {
                max_x = x;
            }
            if y > max_y {
                max_y = y;
            }
        }
        Some(Self {
            min_x,
            min_y,
            max_x,
            max_y,
        })
    }

    /// Returns `true` if `self` and `other` overlap (inclusive of shared edges).
    pub fn intersects(&self, other: &Self) -> bool {
        self.max_x >= other.min_x
            && self.min_x <= other.max_x
            && self.max_y >= other.min_y
            && self.min_y <= other.max_y
    }
}

/// 2D orthographic camera mapping `pcb-core` nanometers (`+Y` up) to GPUI pixels (`+Y` down).
///
/// Subtraction from `(pan_x_nm, pan_y_nm)` happens in `f64` prior to scaling so large nanometer
/// coordinates never lose `f32` precision.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Camera {
    /// World X coordinate (nm) aligned with the canvas left edge (`bounds.origin.x`).
    pub pan_x_nm: f64,
    /// World Y coordinate (nm) aligned with the canvas top edge (`bounds.origin.y`).
    pub pan_y_nm: f64,
    /// Scale factor in screen pixels per nanometer, clamped to `[1e-8, 1e-2]`.
    pub zoom_px_per_nm: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            pan_x_nm: 0.0,
            pan_y_nm: 0.0,
            zoom_px_per_nm: 1e-5, // 10 px / mm
        }
    }
}

impl Camera {
    /// Project a world coordinate `(wx_nm, wy_nm)` to local canvas pixels `(lx, ly)` relative to
    /// `bounds.origin`.
    pub fn world_to_local_px(&self, wx_nm: f64, wy_nm: f64) -> (f64, f64) {
        let lx = (wx_nm - self.pan_x_nm) * self.zoom_px_per_nm;
        let ly = (self.pan_y_nm - wy_nm) * self.zoom_px_per_nm;
        (lx, ly)
    }

    /// Unproject a local canvas pixel `(lx, ly)` (relative to `bounds.origin`) to world `(nm, nm)`.
    pub fn local_px_to_world(&self, lx: f64, ly: f64) -> (f64, f64) {
        let wx = self.pan_x_nm + lx / self.zoom_px_per_nm;
        let wy = self.pan_y_nm - ly / self.zoom_px_per_nm;
        (wx, wy)
    }

    /// Project a world point into absolute GPUI window pixels inside `bounds`.
    pub fn world_to_window(&self, p: WorldPoint, bounds: Bounds<Pixels>) -> GpuiPoint<Pixels> {
        let (lx, ly) = self.world_to_local_px(p.x.0 as f64, p.y.0 as f64);
        gpui_point(
            bounds.origin.x + px(lx as f32),
            bounds.origin.y + px(ly as f32),
        )
    }

    /// Pan the camera by a screen-space drag delta `(dx_px, dy_px)`.
    pub fn pan_by_px(&mut self, dx_px: f64, dy_px: f64) {
        self.pan_x_nm -= dx_px / self.zoom_px_per_nm;
        self.pan_y_nm += dy_px / self.zoom_px_per_nm;
    }

    /// Zoom around a local canvas cursor point `(cursor_lx, cursor_ly)` by `factor`, keeping the
    /// world coordinate under the cursor invariant.
    pub fn zoom_at_local_px(&mut self, cursor_lx: f64, cursor_ly: f64, factor: f64) {
        if !factor.is_finite() || factor <= 0.0 {
            return;
        }
        let (wx, wy) = self.local_px_to_world(cursor_lx, cursor_ly);
        let new_zoom = (self.zoom_px_per_nm * factor).clamp(MIN_ZOOM_PX_PER_NM, MAX_ZOOM_PX_PER_NM);
        self.zoom_px_per_nm = new_zoom;
        self.pan_x_nm = wx - cursor_lx / new_zoom;
        self.pan_y_nm = wy + cursor_ly / new_zoom;
    }

    /// Fit `outline` into a viewport of `(viewport_w_px, viewport_h_px)` with 5% padding on each
    /// side. Returns `false` and leaves the camera unchanged for degenerate `<= 0` viewports.
    pub fn fit_board(&mut self, outline: Rect, viewport_w_px: f64, viewport_h_px: f64) -> bool {
        if !viewport_w_px.is_finite()
            || !viewport_h_px.is_finite()
            || viewport_w_px <= 0.0
            || viewport_h_px <= 0.0
        {
            return false;
        }
        let bw = (outline.width().0 as f64).max(1.0);
        let bh = (outline.height().0 as f64).max(1.0);
        let zoom_x = viewport_w_px / (bw * FIT_PADDING_FACTOR);
        let zoom_y = viewport_h_px / (bh * FIT_PADDING_FACTOR);
        let zoom = zoom_x
            .min(zoom_y)
            .clamp(MIN_ZOOM_PX_PER_NM, MAX_ZOOM_PX_PER_NM);

        let cx = (outline.min.x.0 as f64 + outline.max.x.0 as f64) * 0.5;
        let cy = (outline.min.y.0 as f64 + outline.max.y.0 as f64) * 0.5;
        self.zoom_px_per_nm = zoom;
        self.pan_x_nm = cx - (viewport_w_px * 0.5) / zoom;
        self.pan_y_nm = cy + (viewport_h_px * 0.5) / zoom;
        true
    }

    /// Compute the visible world-space AABB for a viewport of `(viewport_w_px, viewport_h_px)`.
    pub fn visible_world_aabb(&self, viewport_w_px: f64, viewport_h_px: f64) -> WorldAabb {
        let min_x = self.pan_x_nm;
        let max_x = self.pan_x_nm + viewport_w_px.max(0.0) / self.zoom_px_per_nm;
        let max_y = self.pan_y_nm;
        let min_y = self.pan_y_nm - viewport_h_px.max(0.0) / self.zoom_px_per_nm;
        WorldAabb::new(min_x, min_y, max_x, max_y)
    }
}

/// Parse a `#rrggbb` hex string (such as `pcb_core::layer_color` output) into a `0xRRGGBB` u32.
pub fn parse_hex_rgb(hex: &str) -> u32 {
    let trimmed = hex.trim_start_matches('#');
    u32::from_str_radix(trimmed, 16).unwrap_or(0x94a3b8)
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
                    LayerSet::All | LayerSet::Some(_) => 0xd4a017,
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
        self.layer_colors.get(&layer).copied().unwrap_or(0x94a3b8)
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

/// Compute the screen-space drill hole radius in pixels, returning `None` when `drill_nm <= 0`
/// or when the projected radius is below [`MIN_DRILL_RADIUS_PX`].
fn drill_radius_px(drill_nm: i64, zoom_px_per_nm: f64) -> Option<f32> {
    if drill_nm <= 0 {
        return None;
    }
    let r = ((drill_nm as f64) * zoom_px_per_nm * 0.5) as f32;
    (r >= MIN_DRILL_RADIUS_PX).then_some(r)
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

    let w_px = ((track.width.0 as f64) * cam.zoom_px_per_nm).max(1.0) as f32;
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
    window.paint_quad(fill(bounds, rgb(0x0f172a)));

    // 1. Board outline & interior cutouts
    if vis.outline {
        let substrate_color: Hsla = rgb(0x0d2219).into();
        let border_color: Hsla = rgb(0xfacc15).into();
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

        let cutout_fill: Hsla = rgb(0x0f172a).into();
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
            let fill_color = color_with_alpha(static_cache.layer_color_rgb(layer_id), 0x40);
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
        let ko_fill = color_with_alpha(0xf97316, 0x38);
        let ko_stroke: Hsla = rgb(0xfb923c).into();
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
        let color = color_with_alpha(static_cache.layer_color_rgb(layer_id), 0xe6);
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
        let drill_color: Hsla = rgb(0x0f172a).into();
        for pad in &static_cache.pads {
            if !pad.is_visible(vis) || !pad.aabb.intersects(&visible_aabb) {
                continue;
            }
            let center = cam.world_to_window(pad.copper_center, bounds);
            let pad_color = color_with_alpha(pad.color_rgb, 0xeb);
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
        let via_outer: Hsla = rgb(0xe2e8f0).into();
        let via_drill: Hsla = rgb(0x0f172a).into();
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
            .bg(rgb(0x0f172a))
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
                                window.paint_quad(fill(bounds, rgb(0x0f172a)));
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
    fn camera_projection_unprojection_round_trips_and_flips_y() {
        let cam = Camera {
            pan_x_nm: -5_000_000.0,
            pan_y_nm: 30_000_000.0,
            zoom_px_per_nm: 2e-5, // 20 px / mm
        };
        let wx = 12_500_000.0;
        let wy = 7_250_000.0;
        let (lx, ly) = cam.world_to_local_px(wx, wy);
        let (wx2, wy2) = cam.local_px_to_world(lx, ly);
        assert!((wx - wx2).abs() < 1e-3);
        assert!((wy - wy2).abs() < 1e-3);

        // Increasing world Y must decrease screen Y (+Y up -> +Y down).
        let (_, ly_low) = cam.world_to_local_px(wx, 0.0);
        let (_, ly_high) = cam.world_to_local_px(wx, 10_000_000.0);
        assert!(ly_high < ly_low);
    }

    #[test]
    fn camera_fit_board_handles_degenerate_zero_viewport() {
        let mut cam = Camera::default();
        let before = cam;
        let outline = Rect::from_mm(0.0, 0.0, 50.0, 30.0);
        assert!(!cam.fit_board(outline, 0.0, 0.0));
        assert!(!cam.fit_board(outline, 800.0, 0.0));
        assert!(!cam.fit_board(outline, -10.0, 600.0));
        assert_eq!(cam, before);

        // Non-zero viewport fits board centered with 5% padding.
        assert!(cam.fit_board(outline, 1000.0, 600.0));
        assert!(cam.zoom_px_per_nm >= MIN_ZOOM_PX_PER_NM);
        assert!(cam.zoom_px_per_nm <= MAX_ZOOM_PX_PER_NM);
        let (cx, cy) = cam.world_to_local_px(25_000_000.0, 15_000_000.0);
        assert!((cx - 500.0).abs() < 1e-6);
        assert!((cy - 300.0).abs() < 1e-6);
    }

    #[test]
    fn camera_cursor_anchored_zoom_preserves_world_point_under_cursor() {
        let mut cam = Camera::default();
        let outline = Rect::from_mm(0.0, 0.0, 100.0, 80.0);
        assert!(cam.fit_board(outline, 1200.0, 800.0));

        let cursor_lx = 342.5;
        let cursor_ly = 617.25;
        let before = cam.local_px_to_world(cursor_lx, cursor_ly);

        cam.zoom_at_local_px(cursor_lx, cursor_ly, 1.35);
        let after_in = cam.local_px_to_world(cursor_lx, cursor_ly);
        assert!((before.0 - after_in.0).abs() < 1e-3);
        assert!((before.1 - after_in.1).abs() < 1e-3);

        cam.zoom_at_local_px(cursor_lx, cursor_ly, 0.6);
        let after_out = cam.local_px_to_world(cursor_lx, cursor_ly);
        assert!((before.0 - after_out.0).abs() < 1e-3);
        assert!((before.1 - after_out.1).abs() < 1e-3);
    }

    #[test]
    fn world_aabb_culling_intersects_and_rejects_offscreen() {
        let mut cam = Camera::default();
        let outline = Rect::from_mm(0.0, 0.0, 40.0, 40.0);
        assert!(cam.fit_board(outline, 400.0, 400.0));
        let vis = cam.visible_world_aabb(400.0, 400.0);

        let inside = WorldAabb::from_rect(Rect::from_mm(10.0, 10.0, 20.0, 20.0));
        let edge_touching = WorldAabb::new(vis.max_x, vis.min_y, vis.max_x + 1000.0, vis.max_y);
        let far_right = WorldAabb::from_rect(Rect::from_mm(200.0, 10.0, 210.0, 20.0));
        let far_below = WorldAabb::from_rect(Rect::from_mm(10.0, -200.0, 20.0, -190.0));

        assert!(inside.intersects(&vis));
        assert!(edge_touching.intersects(&vis));
        assert!(!far_right.intersects(&vis));
        assert!(!far_below.intersects(&vis));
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
    fn drill_radius_px_guards_non_positive_and_skips_subpixel_drills() {
        // Zero and negative drills are never painted.
        assert_eq!(drill_radius_px(0, 1e-4), None);
        assert_eq!(drill_radius_px(-100_000, 1e-4), None);

        // Zoomed out: 0.3 mm drill at 2e-6 px/nm -> radius = 0.3 px < 0.5 px -> skipped so it
        // cannot be clamped up to 0.75 px and erase the via ring or swallow a THT pad.
        assert_eq!(drill_radius_px(300_000, 2e-6), None);

        // Exactly at threshold (0.5 px) and above: returned unclamped.
        let at_threshold = drill_radius_px(1_000_000, 1e-6).expect("0.5 px should render");
        assert!((at_threshold - 0.5).abs() < 1e-6);

        let zoomed_in = drill_radius_px(300_000, 2e-5).expect("3.0 px should render");
        assert!((zoomed_in - 3.0).abs() < 1e-6);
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
