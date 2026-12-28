//! Headless 2D board camera, world-space AABB culling, and Tier 1 static/pour geometry caches
//! (`std` + workspace crates + `earcutr` only; zero `egui` dependencies).

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use pcb_core::{
    Board, FilledPolygon, FilledZone, LayerId, LayerSet, PadShape, Point as WorldPoint, Rect,
    Track, Via,
};

use crate::state::LayerVisibility;

/// Minimum allowed camera zoom (`px / nm`).
pub const MIN_ZOOM_PX_PER_NM: f64 = 1e-8;
/// Maximum allowed camera zoom (`px / nm`).
pub const MAX_ZOOM_PX_PER_NM: f64 = 1e-2;
/// Fit-to-board padding factor on each side (`5%` per side -> `1.10` total span).
const FIT_PADDING_FACTOR: f64 = 1.10;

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

/// 2D orthographic camera mapping `pcb-core` nanometers (`+Y` up) to screen pixels (`+Y` down).
///
/// Subtraction from `(pan_x_nm, pan_y_nm)` happens in `f64` prior to scaling so large nanometer
/// coordinates never lose `f32` precision.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Camera {
    /// World X coordinate (nm) aligned with the canvas left edge.
    pub pan_x_nm: f64,
    /// World Y coordinate (nm) aligned with the canvas top edge.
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
    /// the canvas top-left origin.
    pub fn world_to_local_px(&self, wx_nm: f64, wy_nm: f64) -> (f64, f64) {
        let lx = (wx_nm - self.pan_x_nm) * self.zoom_px_per_nm;
        let ly = (self.pan_y_nm - wy_nm) * self.zoom_px_per_nm;
        (lx, ly)
    }

    /// Unproject a local canvas pixel `(lx, ly)` (relative to the canvas top-left origin) to world
    /// `(nm, nm)`.
    pub fn local_px_to_world(&self, lx: f64, ly: f64) -> (f64, f64) {
        let wx = self.pan_x_nm + lx / self.zoom_px_per_nm;
        let wy = self.pan_y_nm - ly / self.zoom_px_per_nm;
        (wx, wy)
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

/// Parse a `#rrggbb` hex string (such as `pcb_svg::layer_color` output) into a `0xRRGGBB` u32.
pub fn parse_hex_rgb(hex: &str) -> u32 {
    let trimmed = hex.trim_start_matches('#');
    u32::from_str_radix(trimmed, 16).unwrap_or(0x94a3b8)
}

/// Compute the world-space bounding box of a routed copper track segment (expanded by half-width).
pub(crate) fn track_aabb(t: &Track) -> WorldAabb {
    let half_w = (t.width.0 as f64) * 0.5;
    let min_x = (t.start.x.0.min(t.end.x.0) as f64) - half_w;
    let max_x = (t.start.x.0.max(t.end.x.0) as f64) + half_w;
    let min_y = (t.start.y.0.min(t.end.y.0) as f64) - half_w;
    let max_y = (t.start.y.0.max(t.end.y.0) as f64) + half_w;
    WorldAabb::new(min_x, min_y, max_x, max_y)
}

/// Compute the world-space bounding box of a plated via outer copper ring.
pub(crate) fn via_aabb(v: &Via) -> WorldAabb {
    let r = (v.diameter.0 as f64) * 0.5;
    let cx = v.position.x.0 as f64;
    let cy = v.position.y.0 as f64;
    WorldAabb::new(cx - r, cy - r, cx + r, cy + r)
}

/// Triangulate a simple (possibly concave) ring using `earcutr` in origin-relative `f64` coords.
fn triangulate_ring(vertices: &[WorldPoint]) -> Vec<u32> {
    if vertices.len() < 3 {
        return Vec::new();
    }
    let origin = vertices[0];
    let mut flat_coords = Vec::with_capacity(vertices.len() * 2);
    for &p in vertices {
        flat_coords.push((i128::from(p.x.0) - i128::from(origin.x.0)) as f64);
        flat_coords.push((i128::from(p.y.0) - i128::from(origin.y.0)) as f64);
    }
    match earcutr::earcut(&flat_coords, &[], 2) {
        Ok(indices) if indices.len() >= 3 && indices.len().is_multiple_of(3) => indices
            .into_iter()
            .map(|i| u32::try_from(i).ok())
            .collect::<Option<Vec<u32>>>()
            .unwrap_or_default(),
        _ => Vec::new(),
    }
}

/// Pre-triangulated simple polygon cached in world nanometers (`i64`) for static board geometry.
///
/// Stores both the boundary ring (`vertices`, for closed outline strokes) and `earcutr` triangle
/// indices (`indices`, flat triplets indexing into `vertices`) so `canvas.rs` can render arbitrary
/// concave outlines, cutouts, and keepouts as `egui::Shape::Mesh` without `convex_polygon`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CachedPolygon {
    /// Ordered boundary vertices of the polygon ring in world nanometers.
    pub(crate) vertices: Vec<WorldPoint>,
    /// Flat triangle index list (`indices.len().is_multiple_of(3)`) referencing `vertices`.
    pub(crate) indices: Vec<u32>,
    /// World-space bounding box of `vertices`.
    pub(crate) aabb: WorldAabb,
}

impl CachedPolygon {
    /// Build a pre-triangulated polygon from a boundary ring of at least 3 vertices.
    pub(crate) fn from_vertices(vertices: Vec<WorldPoint>) -> Option<Self> {
        if vertices.len() < 3 {
            return None;
        }
        let aabb = WorldAabb::from_points(&vertices)?;
        let indices = triangulate_ring(&vertices);
        Some(Self {
            vertices,
            indices,
            aabb,
        })
    }
}

/// Cached geometry for a single pad on the static board.
#[derive(Clone, Debug)]
pub(crate) struct CachedPad {
    pub(crate) position: WorldPoint,
    pub(crate) shape: PadShape,
    pub(crate) rotation_mdeg: i32,
    pub(crate) drill_nm: Option<i64>,
    pub(crate) layers: LayerSet,
    pub(crate) color_rgb: u32,
    pub(crate) aabb: WorldAabb,
}

impl CachedPad {
    /// Returns `true` when pads are enabled and at least one copper layer of this pad is visible.
    pub(crate) fn is_visible(&self, vis: &LayerVisibility) -> bool {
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

/// Cached keepout region shape (either an axis-aligned rectangle or a pre-triangulated polygon).
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CachedKeepoutGeom {
    Rect(Rect),
    Polygon(CachedPolygon),
}

/// Cached keepout region with its world-space culling AABB.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CachedKeepout {
    pub(crate) geom: CachedKeepoutGeom,
    pub(crate) aabb: WorldAabb,
}

/// Immutable board geometry cache rebuilt only when a new fixture is loaded.
#[derive(Clone, Debug)]
pub struct StaticBoardCache {
    pub(crate) outline_rect: Rect,
    pub(crate) outline_polygon: Option<CachedPolygon>,
    pub(crate) cutouts: Vec<CachedPolygon>,
    pub(crate) keepouts: Vec<CachedKeepout>,
    pub(crate) pads: Vec<CachedPad>,
    /// Copper layers ordered bottom-to-top for z-order painting.
    pub(crate) layer_order: Vec<LayerId>,
    pub(crate) layer_colors: BTreeMap<LayerId, u32>,
}

impl StaticBoardCache {
    /// Precompute world-space geometry, `earcutr` concave triangulations, and AABBs from `board`.
    pub fn from_board(board: &Board) -> Self {
        let outline_polygon = board
            .outline_polygon
            .as_ref()
            .and_then(|p| CachedPolygon::from_vertices(p.vertices.clone()));

        let cutouts = board
            .cutouts
            .iter()
            .filter_map(|c| CachedPolygon::from_vertices(c.vertices.clone()))
            .collect();

        let keepouts = board
            .keepouts
            .iter()
            .map(|ko| {
                if let Some(poly) = &ko.polygon
                    && let Some(cached_poly) = CachedPolygon::from_vertices(poly.vertices.clone())
                {
                    let aabb = cached_poly.aabb;
                    CachedKeepout {
                        geom: CachedKeepoutGeom::Polygon(cached_poly),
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
            let hex = pcb_svg::layer_color(board, layer.id);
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
                        .unwrap_or_else(|| parse_hex_rgb(pcb_svg::layer_color(board, *l))),
                    LayerSet::All | LayerSet::Some(_) => 0xd4a017,
                };
                let r = pad.shape.bounding_radius_nm();
                let cx = pad.position.x.0 as f64;
                let cy = pad.position.y.0 as f64;
                CachedPad {
                    position: pad.position,
                    shape: pad.shape,
                    rotation_mdeg: pad.rotation_mdeg,
                    drill_nm: pad.drill.map(|d| d.0),
                    layers: pad.layers.clone(),
                    color_rgb,
                    aabb: WorldAabb::new(cx - r, cy - r, cx + r, cy + r),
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

    /// Look up the cached `0xRRGGBB` color for `layer`, falling back to slate `#94a3b8`.
    pub(crate) fn layer_color_rgb(&self, layer: LayerId) -> u32 {
        self.layer_colors.get(&layer).copied().unwrap_or(0x94a3b8)
    }
}

/// Cached triangulation for a single polygon belonging to a [`FilledZone`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CachedPourPoly {
    /// Fallback boundary ring used only when `earcutr` returns no triangles for a degenerate ring.
    DirectRing {
        vertices: Vec<WorldPoint>,
        aabb: WorldAabb,
    },
    /// `earcutr`-triangulated vertices and flat `u32` triangle indices ready for `egui::Shape::Mesh`.
    Triangles {
        vertices: Vec<WorldPoint>,
        indices: Vec<u32>,
        aabb: WorldAabb,
    },
}

/// Cached triangulated meshes and aggregate bounding box for a single [`FilledZone`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CachedZoneMesh {
    pub(crate) polygons: Vec<CachedPourPoly>,
    pub(crate) aabb: WorldAabb,
}

fn triangulate_filled_polygon(poly: &FilledPolygon) -> Option<CachedPourPoly> {
    if poly.outer.vertices.len() < 3 {
        return None;
    }
    let aabb = WorldAabb::from_points(&poly.outer.vertices)?;

    let origin = poly.outer.vertices[0];
    let total_verts =
        poly.outer.vertices.len() + poly.holes.iter().map(|h| h.vertices.len()).sum::<usize>();
    let mut vertices = Vec::with_capacity(total_verts);
    let mut flat_coords = Vec::with_capacity(total_verts * 2);
    let mut hole_indices = Vec::with_capacity(poly.holes.len());

    for &p in &poly.outer.vertices {
        vertices.push(p);
        flat_coords.push((i128::from(p.x.0) - i128::from(origin.x.0)) as f64);
        flat_coords.push((i128::from(p.y.0) - i128::from(origin.y.0)) as f64);
    }
    for hole in &poly.holes {
        if hole.vertices.len() < 3 {
            continue;
        }
        hole_indices.push(vertices.len());
        for &p in &hole.vertices {
            vertices.push(p);
            flat_coords.push((i128::from(p.x.0) - i128::from(origin.x.0)) as f64);
            flat_coords.push((i128::from(p.y.0) - i128::from(origin.y.0)) as f64);
        }
    }

    if let Ok(raw_indices) = earcutr::earcut(&flat_coords, &hole_indices, 2)
        && raw_indices.len() >= 3
        && raw_indices.len().is_multiple_of(3)
        && let Some(indices) = raw_indices
            .into_iter()
            .map(|i| u32::try_from(i).ok())
            .collect::<Option<Vec<u32>>>()
    {
        return Some(CachedPourPoly::Triangles {
            vertices,
            indices,
            aabb,
        });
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

/// Cache of triangulated copper pour meshes keyed by `(run_id, pour_revision, zone_idx)`.
///
/// Cleared on fixture switch or new `run_id` so memory stays bounded.
#[derive(Default)]
pub struct PourMeshCache {
    active_run_id: u64,
    entries: HashMap<(u64, usize, usize), Arc<CachedZoneMesh>>,
}

impl PourMeshCache {
    /// Clear all cached pour meshes and bind the cache to `run_id`.
    pub fn reset_for_run(&mut self, run_id: u64) {
        if self.active_run_id != run_id {
            self.entries.clear();
            self.active_run_id = run_id;
        }
    }

    /// Return the cached triangulated mesh for `(run_id, pour_revision, zone_idx)`, building and
    /// caching it on first access.
    pub(crate) fn get_or_build(
        &mut self,
        run_id: u64,
        pour_revision: usize,
        zone_idx: usize,
        zone: &FilledZone,
    ) -> Arc<CachedZoneMesh> {
        self.reset_for_run(run_id);
        let key = (run_id, pour_revision, zone_idx);
        if let Some(existing) = self.entries.get(&key) {
            return Arc::clone(existing);
        }
        let mesh = Arc::new(build_zone_mesh(zone));
        self.entries.insert(key, Arc::clone(&mesh));
        mesh
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{FilledZoneKind, NetId, Nm, Polygon};

    use super::*;

    /// Compute twice the unsigned total area (in `nm^2`, exact `i128`) of an indexed triangle list.
    fn triangulated_twice_area_nm2(vertices: &[WorldPoint], indices: &[u32]) -> i128 {
        assert!(indices.len().is_multiple_of(3));
        let mut total = 0_i128;
        let (tris, _) = indices.as_chunks::<3>();
        for &[i0, i1, i2] in tris {
            let a = vertices[i0 as usize];
            let b = vertices[i1 as usize];
            let c = vertices[i2 as usize];
            let cross = (i128::from(b.x.0) - i128::from(a.x.0))
                * (i128::from(c.y.0) - i128::from(a.y.0))
                - (i128::from(b.y.0) - i128::from(a.y.0)) * (i128::from(c.x.0) - i128::from(a.x.0));
            total += cross.abs();
        }
        total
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
        let zone = FilledZone {
            net: NetId(1),
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(l_shape)],
        };

        let mut cache = PourMeshCache::default();
        let m1 = cache.get_or_build(1, 1, 0, &zone);
        let m2 = cache.get_or_build(1, 1, 0, &zone);
        assert!(Arc::ptr_eq(&m1, &m2));
        assert!(matches!(
            m1.polygons.first(),
            Some(CachedPourPoly::Triangles { indices, .. }) if indices.len() >= 12
        ));

        cache.reset_for_run(2);
        assert!(cache.entries.is_empty());
    }

    #[test]
    fn static_board_cache_pre_triangulates_concave_outline_cutout_and_keepout() {
        // Concave L-shaped board outline: 40x40 mm minus 20x20 mm notch = 1200 mm^2.
        let l_outline = Polygon::new(vec![
            WorldPoint::mm(0.0, 0.0),
            WorldPoint::mm(40.0, 0.0),
            WorldPoint::mm(40.0, 20.0),
            WorldPoint::mm(20.0, 20.0),
            WorldPoint::mm(20.0, 40.0),
            WorldPoint::mm(0.0, 40.0),
        ]);

        // Concave U-shaped cutout inside the lower-left lobe:
        // 10x10 mm outer minus 4x6 mm notch = 76 mm^2.
        let u_cutout = Polygon::new(vec![
            WorldPoint::mm(2.0, 2.0),
            WorldPoint::mm(12.0, 2.0),
            WorldPoint::mm(12.0, 12.0),
            WorldPoint::mm(9.0, 12.0),
            WorldPoint::mm(9.0, 6.0),
            WorldPoint::mm(5.0, 6.0),
            WorldPoint::mm(5.0, 12.0),
            WorldPoint::mm(2.0, 12.0),
        ]);

        // Concave L-shaped keepout polygon: 10x10 mm minus 6x6 mm notch = 64 mm^2.
        let l_keepout = Polygon::new(vec![
            WorldPoint::mm(22.0, 2.0),
            WorldPoint::mm(32.0, 2.0),
            WorldPoint::mm(32.0, 6.0),
            WorldPoint::mm(26.0, 6.0),
            WorldPoint::mm(26.0, 12.0),
            WorldPoint::mm(22.0, 12.0),
        ]);

        let rect_keepout = Rect::from_mm(2.0, 24.0, 14.0, 34.0);

        let mut builder = Board::builder("concave_test", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
            .outline_polygon(l_outline);
        builder.add_cutout(u_cutout);
        builder.add_polygon_keepout("ko_poly", l_keepout, LayerSet::All);
        builder.add_keepout("ko_rect", rect_keepout, LayerSet::Single(LayerId::TOP));
        let board = builder.build();

        let cache = StaticBoardCache::from_board(&board);

        // Concave L-shaped outline: 6 vertices -> 4 triangles (12 indices), exact 1200 mm^2 area.
        let outline_poly = cache
            .outline_polygon
            .as_ref()
            .expect("outline_polygon cached");
        assert_eq!(outline_poly.vertices.len(), 6);
        assert_eq!(outline_poly.indices.len(), 12);
        assert_eq!(
            triangulated_twice_area_nm2(&outline_poly.vertices, &outline_poly.indices),
            2 * 1_200_i128 * 1_000_000_000_000_i128
        );

        // Concave U-shaped cutout: 8 vertices -> 6 triangles (18 indices), exact 76 mm^2 area.
        assert_eq!(cache.cutouts.len(), 1);
        let cutout = &cache.cutouts[0];
        assert_eq!(cutout.vertices.len(), 8);
        assert_eq!(cutout.indices.len(), 18);
        assert_eq!(
            triangulated_twice_area_nm2(&cutout.vertices, &cutout.indices),
            2 * 76_i128 * 1_000_000_000_000_i128
        );

        // Keepouts: 1 pre-triangulated concave polygon + 1 axis-aligned rect.
        assert_eq!(cache.keepouts.len(), 2);
        match &cache.keepouts[0].geom {
            CachedKeepoutGeom::Polygon(ko_poly) => {
                assert_eq!(ko_poly.vertices.len(), 6);
                assert_eq!(ko_poly.indices.len(), 12);
                assert_eq!(
                    triangulated_twice_area_nm2(&ko_poly.vertices, &ko_poly.indices),
                    2 * 64_i128 * 1_000_000_000_000_i128
                );
            }
            CachedKeepoutGeom::Rect(_) => panic!("expected polygon keepout first"),
        }
        assert_eq!(
            cache.keepouts[1].geom,
            CachedKeepoutGeom::Rect(rect_keepout)
        );
    }

    #[test]
    fn pour_mesh_cache_triangulates_hole_and_concave_four_vertex_dart() {
        // 10x10 mm square with a 4x4 mm interior hole -> 84 mm^2 exact copper area.
        let outer = Polygon::new(vec![
            WorldPoint::mm(0.0, 0.0),
            WorldPoint::mm(10.0, 0.0),
            WorldPoint::mm(10.0, 10.0),
            WorldPoint::mm(0.0, 10.0),
        ]);
        let hole = Polygon::new(vec![
            WorldPoint::mm(3.0, 3.0),
            WorldPoint::mm(7.0, 3.0),
            WorldPoint::mm(7.0, 7.0),
            WorldPoint::mm(3.0, 7.0),
        ]);
        // 4-vertex concave dart (chevron): base (0,0)-(10,0)-(5,10) minus notch to (5,4) -> 30 mm^2.
        let dart = Polygon::new(vec![
            WorldPoint::mm(20.0, 0.0),
            WorldPoint::mm(25.0, 4.0),
            WorldPoint::mm(30.0, 0.0),
            WorldPoint::mm(25.0, 10.0),
        ]);
        let zone = FilledZone {
            net: NetId(1),
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![
                FilledPolygon::new(outer, vec![hole]),
                FilledPolygon::solid(dart),
            ],
        };

        let mut cache = PourMeshCache::default();
        let mesh = cache.get_or_build(7, 1, 0, &zone);
        assert_eq!(mesh.polygons.len(), 2);

        match &mesh.polygons[0] {
            CachedPourPoly::Triangles {
                vertices, indices, ..
            } => {
                assert_eq!(
                    triangulated_twice_area_nm2(vertices, indices),
                    2 * 84_i128 * 1_000_000_000_000_i128
                );
            }
            CachedPourPoly::DirectRing { .. } => panic!("expected triangulated pour with hole"),
        }

        match &mesh.polygons[1] {
            CachedPourPoly::Triangles {
                vertices, indices, ..
            } => {
                assert_eq!(indices.len(), 6);
                assert_eq!(
                    triangulated_twice_area_nm2(vertices, indices),
                    2 * 30_i128 * 1_000_000_000_000_i128
                );
            }
            CachedPourPoly::DirectRing { .. } => panic!("expected triangulated concave dart"),
        }
    }

    #[test]
    fn helpers_pan_colors_aabbs_and_pad_visibility() {
        let mut cam = Camera {
            pan_x_nm: 0.0,
            pan_y_nm: 10_000_000.0,
            zoom_px_per_nm: 1e-5, // 10 px / mm
        };
        let (x0, y0) = cam.world_to_local_px(5_000_000.0, 5_000_000.0);
        cam.pan_by_px(25.0, -15.0);
        let (x1, y1) = cam.world_to_local_px(5_000_000.0, 5_000_000.0);
        assert!((x1 - (x0 + 25.0)).abs() < 1e-6);
        assert!((y1 - (y0 - 15.0)).abs() < 1e-6);

        assert_eq!(parse_hex_rgb("#ff8800"), 0xff8800);
        assert_eq!(parse_hex_rgb("0d2219"), 0x0d2219);
        assert_eq!(parse_hex_rgb("not-a-color"), 0x94a3b8);

        let track = Track {
            net: NetId(1),
            layer: LayerId::TOP,
            start: WorldPoint::mm(2.0, 3.0),
            end: WorldPoint::mm(6.0, 1.0),
            width: Nm(1_000_000),
        };
        assert_eq!(
            track_aabb(&track),
            WorldAabb::new(1_500_000.0, 500_000.0, 6_500_000.0, 3_500_000.0)
        );

        let via = Via {
            net: NetId(1),
            position: WorldPoint::mm(5.0, 5.0),
            diameter: Nm(800_000),
            drill: Nm(400_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        assert_eq!(
            via_aabb(&via),
            WorldAabb::new(4_600_000.0, 4_600_000.0, 5_400_000.0, 5_400_000.0)
        );

        let mut builder = Board::builder("pad_vis", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let net = builder.add_net("SIG");
        builder.add_smd_circle_pad(
            "1",
            WorldPoint::mm(2.0, 2.0),
            Nm(500_000),
            LayerId::TOP,
            Some(net),
        );
        builder.add_tht_pad(
            "2",
            WorldPoint::mm(8.0, 8.0),
            Nm(1_000_000),
            Nm(500_000),
            Some(net),
        );
        let board = builder.build();
        let cache = StaticBoardCache::from_board(&board);
        assert_eq!(cache.pads.len(), 2);
        assert_ne!(cache.layer_color_rgb(LayerId::TOP), 0x94a3b8);
        assert_eq!(cache.layer_color_rgb(LayerId(99)), 0x94a3b8);

        let mut vis = LayerVisibility::for_board(&board);
        assert!(cache.pads[0].is_visible(&vis));
        assert!(cache.pads[1].is_visible(&vis));

        vis.toggle_layer(LayerId::TOP);
        assert!(!cache.pads[0].is_visible(&vis));
        assert!(cache.pads[1].is_visible(&vis));

        vis.pads = false;
        assert!(!cache.pads[0].is_visible(&vis));
        assert!(!cache.pads[1].is_visible(&vis));
    }
}
