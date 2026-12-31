//! Pure-Rust CPU `BoardRenderer` powered by `vello_cpu 0.5.0` (ADR-0023).
//!
//! Renders boards in premultiplied sRGB `RGBA8` directly into leased `tgk::FrameBuffer` memory
//! with exact 6-stage `pcb-ui` / ADR-0017 visual fidelity, native `Fill::EvenOdd` polygon fill
//! (including KiCad Keyhole Seams), seam-free `push_opacity_layer` compositing, and the
//! two-state `damage_mut()` contract.

use std::collections::BTreeMap;
use std::sync::Arc;

use pcb_core::{
    Board, DrillShape, FilledPolygon, LayerId, LayerSet, PadShape, Point as WorldPoint,
};
use pcb_trace::FrameSnapshot;
use pcb_workbench::camera::Camera;
use pcb_workbench::palette::{
    BOARD_OUTLINE_RGB, BOARD_SUBSTRATE_RGB, CANVAS_BACKDROP_RGB, DRILL_HOLE_RGB,
    FALLBACK_LAYER_RGB, KEEPOUT_FILL_ALPHA, KEEPOUT_FILL_RGB, KEEPOUT_STROKE_RGB,
    MIN_COPPER_CIRCLE_RADIUS_PX, MIN_COPPER_STROKE_PX, MIN_DRILL_RADIUS_PX, MULTI_LAYER_PAD_RGB,
    PAD_ALPHA, POUR_ALPHA, TRACK_ALPHA, VIA_OUTER_RGB, parse_hex_rgb,
};
use pcb_workbench::state::LayerVisibility;
use tgk::{AlphaMode, FrameHandle, FramePool, PixelFormat, PixelRect, PixelSize};
use thiserror::Error;
use vello_cpu::color::{AlphaColor, Srgb};
use vello_cpu::kurbo::{
    Affine, BezPath, Cap, Circle, Join, Point as KPoint, Rect as KRect, RoundedRect, Shape, Stroke,
};
use vello_cpu::peniko::Fill;
use vello_cpu::{PixmapMut, RasterizerSettings, RenderContext, RenderMode, Resources, TargetInit};

const SPATIAL_GRID_DIM: usize = 4;
const OUTLINE_STROKE_PX: f32 = 1.5;
const CUTOUT_STROKE_PX: f32 = 1.3;
const KEEPOUT_STROKE_PX: f32 = 1.0;

/// Errors returned by [`BoardRenderer::render`].
#[derive(Debug, Error, PartialEq, Eq)]
pub enum RenderError {
    /// Target surface dimensions are empty or exceed `vello_cpu`'s `u16::MAX` limit.
    #[error("invalid surface dimensions {0}")]
    InvalidSurface(PixelSize),
    /// Board viewport sub-rectangle does not fit inside the target surface dimensions.
    #[error("board rect {rect} exceeds surface {surface}")]
    BoardRectOutOfBounds {
        /// Requested board viewport rectangle.
        rect: PixelRect,
        /// Target surface dimensions.
        surface: PixelSize,
    },
}

#[derive(Copy, Clone, Debug, PartialEq)]
struct MmAabb {
    min_x: f32,
    min_y: f32,
    max_x: f32,
    max_y: f32,
}

impl MmAabb {
    const fn new(min_x: f32, min_y: f32, max_x: f32, max_y: f32) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    fn intersects(&self, other: &Self) -> bool {
        self.max_x >= other.min_x
            && self.min_x <= other.max_x
            && self.max_y >= other.min_y
            && self.min_y <= other.max_y
    }
}

#[inline]
const fn rgb_bytes(rgb: u32) -> [u8; 3] {
    [
        ((rgb >> 16) & 0xff) as u8,
        ((rgb >> 8) & 0xff) as u8,
        (rgb & 0xff) as u8,
    ]
}

#[inline]
fn srgb_rgba(rgb: [u8; 3], alpha: u8) -> AlphaColor<Srgb> {
    AlphaColor::<Srgb>::from_rgba8(rgb[0], rgb[1], rgb[2], alpha)
}

#[inline]
fn srgb_rgb(rgb: [u8; 3]) -> AlphaColor<Srgb> {
    AlphaColor::<Srgb>::from_rgb8(rgb[0], rgb[1], rgb[2])
}

#[inline]
fn nm_to_rel_mm(coord_nm: i64, origin_nm: i64) -> f32 {
    ((coord_nm - origin_nm) as f64 * 1e-6) as f32
}

#[inline]
fn nm_len_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 1e-6) as f32
}

#[inline]
fn nm_half_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 0.5e-6) as f32
}

#[inline]
fn camera_rel_mm_transform(camera: &Camera, origin_nm: (i64, i64)) -> (f64, f64, f64) {
    let pan_x_mm = (camera.pan_x_nm - origin_nm.0 as f64) * 1e-6;
    let pan_y_mm = (camera.pan_y_nm - origin_nm.1 as f64) * 1e-6;
    let zoom_px_per_mm = camera.zoom_px_per_nm * 1e6;
    (pan_x_mm, pan_y_mm, zoom_px_per_mm)
}

#[inline]
fn visible_mm_aabb(camera: &Camera, origin_nm: (i64, i64), vw: f64, vh: f64) -> MmAabb {
    let (pan_x_mm, pan_y_mm, zoom_px_per_mm) = camera_rel_mm_transform(camera, origin_nm);
    let inv_zoom = 1.0 / zoom_px_per_mm;
    let min_x = pan_x_mm as f32;
    let max_x = (pan_x_mm + vw.max(0.0) * inv_zoom) as f32;
    let max_y = pan_y_mm as f32;
    let min_y = (pan_y_mm - vh.max(0.0) * inv_zoom) as f32;
    MmAabb::new(min_x, min_y, max_x, max_y)
}

fn validate_viewport(surface_size: PixelSize, board_rect: PixelRect) -> Result<(), RenderError> {
    if surface_size.is_empty()
        || surface_size.width > u32::from(u16::MAX)
        || surface_size.height > u32::from(u16::MAX)
    {
        return Err(RenderError::InvalidSurface(surface_size));
    }
    let full = PixelRect::from_size(surface_size);
    if !board_rect.is_empty() && !full.covers(board_rect) {
        return Err(RenderError::BoardRectOutOfBounds {
            rect: board_rect,
            surface: surface_size,
        });
    }
    Ok(())
}

fn fill_backdrop(pixels: &mut [u8]) {
    let rgb = rgb_bytes(CANVAS_BACKDROP_RGB);
    let backdrop = [rgb[0], rgb[1], rgb[2], 255u8];
    for px in pixels.as_chunks_mut::<4>().0 {
        px.copy_from_slice(&backdrop);
    }
}

fn ring_to_path(verts: &[WorldPoint], origin_nm: (i64, i64)) -> Option<(MmAabb, BezPath)> {
    if verts.len() < 3 {
        return None;
    }
    let mut path = BezPath::new();
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    for (i, &p) in verts.iter().enumerate() {
        let x = nm_to_rel_mm(p.x.0, origin_nm.0);
        let y = nm_to_rel_mm(p.y.0, origin_nm.1);
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
        let kp = KPoint::new(f64::from(x), f64::from(y));
        if i == 0 {
            path.move_to(kp);
        } else {
            path.line_to(kp);
        }
    }
    path.close_path();
    Some((MmAabb::new(min_x, min_y, max_x, max_y), path))
}

fn filled_poly_to_path(fp: &FilledPolygon, origin_nm: (i64, i64)) -> Option<(MmAabb, BezPath)> {
    let (aabb, mut path) = ring_to_path(&fp.outer.vertices, origin_nm)?;
    for hole in &fp.holes {
        if hole.vertices.len() < 3 {
            continue;
        }
        for (i, &p) in hole.vertices.iter().enumerate() {
            let x = f64::from(nm_to_rel_mm(p.x.0, origin_nm.0));
            let y = f64::from(nm_to_rel_mm(p.y.0, origin_nm.1));
            let kp = KPoint::new(x, y);
            if i == 0 {
                path.move_to(kp);
            } else {
                path.line_to(kp);
            }
        }
        path.close_path();
    }
    Some((aabb, path))
}

enum PadGeom {
    Circle {
        cx: f32,
        cy: f32,
        r: f32,
    },
    RoundRect {
        cx: f32,
        cy: f32,
        half_w: f32,
        half_h: f32,
        corner_r: f32,
        rotation_mdeg: i32,
    },
    Polygons(Vec<BezPath>),
}

#[derive(Copy, Clone)]
enum DrillGeom {
    Circle {
        cx: f32,
        cy: f32,
        r: f32,
    },
    Oval {
        cx: f32,
        cy: f32,
        half_w: f32,
        half_h: f32,
        rotation_mdeg: i32,
    },
}

struct CachedPad {
    geom: PadGeom,
    drill: Option<DrillGeom>,
    layers: LayerSet,
    color: [u8; 3],
    aabb: MmAabb,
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

#[derive(Copy, Clone)]
struct CachedVia {
    cx: f32,
    cy: f32,
    outer_r: f32,
    drill_r: f32,
}

struct StaticScene {
    origin_nm: (i64, i64),
    board_aabb: MmAabb,
    layer_order: Vec<LayerId>,
    layer_colors: BTreeMap<LayerId, [u8; 3]>,
    outline_path: BezPath,
    cutouts: Vec<(MmAabb, BezPath)>,
    keepouts: Vec<(MmAabb, BezPath)>,
    pads: Vec<CachedPad>,
}

impl StaticScene {
    fn from_board(board: &Board) -> Self {
        let center = board.outline.center();
        let origin_nm = (center.x.0, center.y.0);
        let board_aabb = MmAabb::new(
            nm_to_rel_mm(board.outline.min.x.0, origin_nm.0),
            nm_to_rel_mm(board.outline.min.y.0, origin_nm.1),
            nm_to_rel_mm(board.outline.max.x.0, origin_nm.0),
            nm_to_rel_mm(board.outline.max.y.0, origin_nm.1),
        );

        let layer_order: Vec<LayerId> = board.layers.iter().rev().map(|l| l.id).collect();
        let mut layer_colors = BTreeMap::new();
        for layer in &board.layers {
            layer_colors.insert(
                layer.id,
                rgb_bytes(parse_hex_rgb(pcb_core::layer_color(board, layer.id))),
            );
        }

        let (_, outline_path) = board
            .outline_polygon
            .as_ref()
            .and_then(|p| ring_to_path(&p.vertices, origin_nm))
            .unwrap_or_else(|| {
                let r = board.outline;
                let corners = [
                    WorldPoint::new(r.min.x, r.min.y),
                    WorldPoint::new(r.max.x, r.min.y),
                    WorldPoint::new(r.max.x, r.max.y),
                    WorldPoint::new(r.min.x, r.max.y),
                ];
                ring_to_path(&corners, origin_nm).expect("4 corners form a valid outline")
            });

        let cutouts = board
            .cutouts
            .iter()
            .filter_map(|c| ring_to_path(&c.vertices, origin_nm))
            .collect();

        let keepouts = board
            .keepouts
            .iter()
            .filter_map(|ko| {
                ko.polygon
                    .as_ref()
                    .and_then(|p| ring_to_path(&p.vertices, origin_nm))
                    .or_else(|| {
                        let r = ko.rect;
                        let corners = [
                            WorldPoint::new(r.min.x, r.min.y),
                            WorldPoint::new(r.max.x, r.min.y),
                            WorldPoint::new(r.max.x, r.max.y),
                            WorldPoint::new(r.min.x, r.max.y),
                        ];
                        ring_to_path(&corners, origin_nm)
                    })
            })
            .collect();

        let mut pads = Vec::with_capacity(board.pads.len());
        for pad in &board.pads {
            let color = match &pad.layers {
                LayerSet::Single(l) => layer_colors
                    .get(l)
                    .copied()
                    .unwrap_or_else(|| rgb_bytes(parse_hex_rgb(pcb_core::layer_color(board, *l)))),
                LayerSet::All | LayerSet::Some(_) => rgb_bytes(MULTI_LAYER_PAD_RGB),
            };
            let cc = pad.copper_center();
            let cx = nm_to_rel_mm(cc.x.0, origin_nm.0);
            let cy = nm_to_rel_mm(cc.y.0, origin_nm.1);

            let geom = match &pad.shape {
                PadShape::Circle { diameter } => PadGeom::Circle {
                    cx,
                    cy,
                    r: nm_half_to_mm(diameter.0),
                },
                PadShape::Rect { width, height } => PadGeom::RoundRect {
                    cx,
                    cy,
                    half_w: nm_half_to_mm(width.0),
                    half_h: nm_half_to_mm(height.0),
                    corner_r: 0.0,
                    rotation_mdeg: pad.rotation_mdeg,
                },
                PadShape::Oval { width, height } => {
                    let half_w = nm_half_to_mm(width.0);
                    let half_h = nm_half_to_mm(height.0);
                    PadGeom::RoundRect {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        corner_r: half_w.min(half_h),
                        rotation_mdeg: pad.rotation_mdeg,
                    }
                }
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius,
                } => {
                    let half_w = nm_half_to_mm(width.0);
                    let half_h = nm_half_to_mm(height.0);
                    PadGeom::RoundRect {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        corner_r: nm_len_to_mm(corner_radius.0).clamp(0.0, half_w.min(half_h)),
                        rotation_mdeg: pad.rotation_mdeg,
                    }
                }
                PadShape::Polygons(_) => {
                    let paths = pad
                        .world_polygons()
                        .into_iter()
                        .flatten()
                        .filter_map(|p| ring_to_path(&p.vertices, origin_nm).map(|(_, path)| path))
                        .collect();
                    PadGeom::Polygons(paths)
                }
            };

            let drill = pad.drill.and_then(|d| {
                let dcx = nm_to_rel_mm(pad.position.x.0, origin_nm.0);
                let dcy = nm_to_rel_mm(pad.position.y.0, origin_nm.1);
                match d {
                    DrillShape::Circle(diam) if diam.0 > 0 => Some(DrillGeom::Circle {
                        cx: dcx,
                        cy: dcy,
                        r: nm_half_to_mm(diam.0),
                    }),
                    DrillShape::Oval { width, height } if width.0 > 0 && height.0 > 0 => {
                        Some(DrillGeom::Oval {
                            cx: dcx,
                            cy: dcy,
                            half_w: nm_half_to_mm(width.0),
                            half_h: nm_half_to_mm(height.0),
                            rotation_mdeg: pad.rotation_mdeg,
                        })
                    }
                    _ => None,
                }
            });

            let bb = pad.total_bbox();
            let aabb = MmAabb::new(
                nm_to_rel_mm(bb.min.x.0, origin_nm.0),
                nm_to_rel_mm(bb.min.y.0, origin_nm.1),
                nm_to_rel_mm(bb.max.x.0, origin_nm.0),
                nm_to_rel_mm(bb.max.y.0, origin_nm.1),
            );
            pads.push(CachedPad {
                geom,
                drill,
                layers: pad.layers.clone(),
                color,
                aabb,
            });
        }

        Self {
            origin_nm,
            board_aabb,
            layer_order,
            layer_colors,
            outline_path,
            cutouts,
            keepouts,
            pads,
        }
    }

    fn layer_color(&self, layer: LayerId) -> [u8; 3] {
        self.layer_colors
            .get(&layer)
            .copied()
            .unwrap_or(rgb_bytes(FALLBACK_LAYER_RGB))
    }
}

struct TrackBatch {
    aabb: MmAabb,
    width_mm: f64,
    path: BezPath,
}

struct DynamicScene {
    track_batches_by_layer: BTreeMap<LayerId, Vec<TrackBatch>>,
    vias: Vec<CachedVia>,
}

struct CachedPours {
    revision: usize,
    by_layer: BTreeMap<LayerId, Vec<(MmAabb, BezPath)>>,
}

/// Concrete 5-method imperative CPU PCB renderer (`vello_cpu 0.5.0`, premultiplied sRGB `RGBA8`).
pub struct BoardRenderer {
    pool: FramePool,
    ctx: Option<RenderContext>,
    resources: Resources,
    static_scene: Option<StaticScene>,
    board_gen: u64,
    dynamic_scene: Option<DynamicScene>,
    cached_pours: Option<(u64, CachedPours)>,
    visibility: LayerVisibility,
    camera: Camera,
    last_viewport: Option<(PixelSize, PixelRect)>,
}

impl Default for BoardRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl BoardRenderer {
    /// Construct a new `BoardRenderer` with an internal 3-frame `tgk::FramePool`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            pool: FramePool::new(3),
            ctx: None,
            resources: Resources::new(),
            static_scene: None,
            board_gen: 0,
            dynamic_scene: None,
            cached_pours: None,
            visibility: LayerVisibility::default(),
            camera: Camera::default(),
            last_viewport: None,
        }
    }

    /// Replace the static board geometry (outline, cutouts, keepouts, pads) and clear cached
    /// dynamic frame / pour geometry.
    pub fn set_static_board(&mut self, board: Option<Arc<Board>>) {
        self.board_gen = self.board_gen.wrapping_add(1);
        self.static_scene = board.as_deref().map(StaticScene::from_board);
        self.cached_pours = None;
        self.dynamic_scene = None;
    }

    /// Replace the dynamic routing snapshot (tracks, vias, and cached filled copper zones).
    pub fn set_frame(&mut self, frame: Option<Arc<FrameSnapshot>>) {
        let Some(static_scene) = &self.static_scene else {
            self.dynamic_scene = None;
            self.cached_pours = None;
            return;
        };
        let origin_nm = static_scene.origin_nm;
        let board_aabb = static_scene.board_aabb;
        let Some(frame) = frame else {
            self.dynamic_scene = None;
            self.cached_pours = None;
            return;
        };

        let span_x = (board_aabb.max_x - board_aabb.min_x).max(1e-3);
        let span_y = (board_aabb.max_y - board_aabb.min_y).max(1e-3);

        let mut grouped: BTreeMap<(LayerId, usize, i64), (MmAabb, BezPath)> = BTreeMap::new();
        let mut vias = Vec::new();

        for chunk in frame.locked.iter().chain(frame.nets.iter()) {
            for t in &chunk.tracks {
                let x0 = nm_to_rel_mm(t.start.x.0, origin_nm.0);
                let y0 = nm_to_rel_mm(t.start.y.0, origin_nm.1);
                let x1 = nm_to_rel_mm(t.end.x.0, origin_nm.0);
                let y1 = nm_to_rel_mm(t.end.y.0, origin_nm.1);
                let hw = nm_half_to_mm(t.width.0);

                let mid_x = 0.5 * (x0 + x1);
                let mid_y = 0.5 * (y0 + y1);
                let gx = (((mid_x - board_aabb.min_x) / span_x) * SPATIAL_GRID_DIM as f32)
                    .floor()
                    .clamp(0.0, (SPATIAL_GRID_DIM - 1) as f32) as usize;
                let gy = (((mid_y - board_aabb.min_y) / span_y) * SPATIAL_GRID_DIM as f32)
                    .floor()
                    .clamp(0.0, (SPATIAL_GRID_DIM - 1) as f32) as usize;
                let cell = gy * SPATIAL_GRID_DIM + gx;

                let entry = grouped
                    .entry((t.layer, cell, t.width.0))
                    .or_insert_with(|| {
                        (
                            MmAabb::new(
                                f32::INFINITY,
                                f32::INFINITY,
                                f32::NEG_INFINITY,
                                f32::NEG_INFINITY,
                            ),
                            BezPath::new(),
                        )
                    });
                entry.0.min_x = entry.0.min_x.min(x0.min(x1) - hw);
                entry.0.min_y = entry.0.min_y.min(y0.min(y1) - hw);
                entry.0.max_x = entry.0.max_x.max(x0.max(x1) + hw);
                entry.0.max_y = entry.0.max_y.max(y0.max(y1) + hw);
                entry.1.move_to(KPoint::new(f64::from(x0), f64::from(y0)));
                entry.1.line_to(KPoint::new(f64::from(x1), f64::from(y1)));
            }
            for v in &chunk.vias {
                vias.push(CachedVia {
                    cx: nm_to_rel_mm(v.position.x.0, origin_nm.0),
                    cy: nm_to_rel_mm(v.position.y.0, origin_nm.1),
                    outer_r: nm_half_to_mm(v.diameter.0),
                    drill_r: nm_half_to_mm(v.drill.0),
                });
            }
        }

        let mut track_batches_by_layer: BTreeMap<LayerId, Vec<TrackBatch>> = BTreeMap::new();
        for ((layer, _, width_nm), (aabb, path)) in grouped {
            track_batches_by_layer
                .entry(layer)
                .or_default()
                .push(TrackBatch {
                    aabb,
                    width_mm: f64::from(nm_len_to_mm(width_nm)),
                    path,
                });
        }

        self.dynamic_scene = Some(DynamicScene {
            track_batches_by_layer,
            vias,
        });
        self.rebuild_pours(origin_nm, &frame);
    }

    /// Update per-layer and structural overlay visibility flags.
    pub fn set_visibility(&mut self, visibility: LayerVisibility) {
        self.visibility = visibility;
    }

    /// Update the 2D orthographic camera transform.
    pub fn set_camera(&mut self, camera: Camera) {
        self.camera = camera;
    }

    /// Render the current scene into a leased premultiplied `RGBA8` `FrameHandle`.
    ///
    /// Enforces the two-state `damage_mut()` contract:
    /// - On first frame, empty scene, or whenever `surface_size` or `board_rect` changes: clears
    ///   full `surface_size` to `#0f172a` and stamps `PixelRect::from_size(surface_size)`.
    /// - On steady-state frames: renders strictly inside `board_rect` and stamps `board_rect`.
    pub fn render(
        &mut self,
        surface_size: PixelSize,
        board_rect: PixelRect,
    ) -> Result<FrameHandle, RenderError> {
        validate_viewport(surface_size, board_rect)?;

        let mut buffer = self.pool.take();
        buffer.reset(surface_size, PixelFormat::Rgba8, AlphaMode::Premultiplied);

        let backdrop_color = srgb_rgb(rgb_bytes(CANVAS_BACKDROP_RGB));
        if board_rect.is_empty() || self.static_scene.is_none() {
            fill_backdrop(buffer.pixels_mut());
            buffer
                .damage_mut()
                .set_rect(PixelRect::from_size(surface_size));
            self.last_viewport = None;
            return Ok(self.pool.lease(buffer));
        }

        let full_clear = self.last_viewport != Some((surface_size, board_rect));
        if full_clear {
            fill_backdrop(buffer.pixels_mut());
            self.last_viewport = Some((surface_size, board_rect));
        }

        let bw = board_rect.width as u16;
        let bh = board_rect.height as u16;
        let ctx = match &mut self.ctx {
            Some(c) if c.width() == bw && c.height() == bh => {
                c.reset();
                c
            }
            slot => {
                *slot = Some(RenderContext::new(bw, bh));
                slot.as_mut().expect("RenderContext was just initialized")
            }
        };

        let static_scene = self.static_scene.as_ref().expect("checked is_some above");
        let (pan_x_mm, pan_y_mm, zoom) =
            camera_rel_mm_transform(&self.camera, static_scene.origin_nm);
        let world_to_screen =
            Affine::new([zoom, 0.0, 0.0, -zoom, -pan_x_mm * zoom, pan_y_mm * zoom]);
        let visible_aabb = visible_mm_aabb(
            &self.camera,
            static_scene.origin_nm,
            f64::from(bw),
            f64::from(bh),
        );

        // Stage 1: Board substrate, outline, and interior cutouts
        ctx.set_transform(world_to_screen);
        ctx.set_fill_rule(Fill::EvenOdd);
        if self.visibility.outline {
            ctx.set_paint(srgb_rgb(rgb_bytes(BOARD_SUBSTRATE_RGB)));
            ctx.fill_path(&static_scene.outline_path);

            ctx.set_paint(backdrop_color);
            for (aabb, path) in &static_scene.cutouts {
                if aabb.intersects(&visible_aabb) {
                    ctx.fill_path(path);
                }
            }

            ctx.set_paint(srgb_rgb(rgb_bytes(BOARD_OUTLINE_RGB)));
            ctx.set_stroke(
                Stroke::new(f64::from(OUTLINE_STROKE_PX) / zoom)
                    .with_caps(Cap::Round)
                    .with_join(Join::Round),
            );
            ctx.stroke_path(&static_scene.outline_path);

            if !static_scene.cutouts.is_empty() {
                ctx.set_stroke(
                    Stroke::new(f64::from(CUTOUT_STROKE_PX) / zoom)
                        .with_caps(Cap::Round)
                        .with_join(Join::Round),
                );
                for (aabb, path) in &static_scene.cutouts {
                    if aabb.intersects(&visible_aabb) {
                        ctx.stroke_path(path);
                    }
                }
            }
        }

        // Stage 2: Filled Copper Zones (bottom-to-top by layer, seam-free push_opacity_layer)
        if self.visibility.pours
            && let Some((_, cached)) = &self.cached_pours
        {
            ctx.set_fill_rule(Fill::EvenOdd);
            let pour_opacity = f32::from(POUR_ALPHA) / 255.0;
            for &layer_id in &static_scene.layer_order {
                if !self.visibility.is_layer_visible(layer_id) {
                    continue;
                }
                let Some(polys) = cached.by_layer.get(&layer_id) else {
                    continue;
                };
                if polys.is_empty() {
                    continue;
                }
                ctx.push_opacity_layer(pour_opacity);
                ctx.set_paint(srgb_rgb(static_scene.layer_color(layer_id)));
                for (aabb, path) in polys {
                    if aabb.intersects(&visible_aabb) {
                        ctx.fill_path(path);
                    }
                }
                ctx.pop_layer();
            }
        }

        // Stage 3: Keepouts (seam-free fill 0x38 + stroke 1.0 px)
        if self.visibility.keepouts && !static_scene.keepouts.is_empty() {
            ctx.set_fill_rule(Fill::EvenOdd);
            ctx.push_opacity_layer(f32::from(KEEPOUT_FILL_ALPHA) / 255.0);
            ctx.set_paint(srgb_rgb(rgb_bytes(KEEPOUT_FILL_RGB)));
            for (aabb, path) in &static_scene.keepouts {
                if aabb.intersects(&visible_aabb) {
                    ctx.fill_path(path);
                }
            }
            ctx.pop_layer();

            ctx.set_paint(srgb_rgb(rgb_bytes(KEEPOUT_STROKE_RGB)));
            ctx.set_stroke(
                Stroke::new(f64::from(KEEPOUT_STROKE_PX) / zoom)
                    .with_caps(Cap::Round)
                    .with_join(Join::Round),
            );
            for (aabb, path) in &static_scene.keepouts {
                if aabb.intersects(&visible_aabb) {
                    ctx.stroke_path(path);
                }
            }
        }

        // Stage 4: Copper Tracks (bottom-to-top by layer, seam-free 0xe6, round caps, >= 1.0 px)
        if let Some(dyn_scene) = &self.dynamic_scene {
            let track_opacity = f32::from(TRACK_ALPHA) / 255.0;
            let min_width_mm = f64::from(MIN_COPPER_STROKE_PX) / zoom;
            for &layer_id in &static_scene.layer_order {
                if !self.visibility.is_layer_visible(layer_id) {
                    continue;
                }
                let Some(batches) = dyn_scene.track_batches_by_layer.get(&layer_id) else {
                    continue;
                };
                if batches.is_empty() {
                    continue;
                }
                ctx.push_opacity_layer(track_opacity);
                ctx.set_paint(srgb_rgb(static_scene.layer_color(layer_id)));
                for batch in batches {
                    if !batch.aabb.intersects(&visible_aabb) {
                        continue;
                    }
                    let stroke_w = batch.width_mm.max(min_width_mm);
                    ctx.set_stroke(Stroke::new(stroke_w).with_caps(Cap::Round));
                    ctx.stroke_path(&batch.path);
                }
                ctx.pop_layer();
            }
        }

        // Stage 5: Pads (SMD/THT/NPTH @ 0xeb, seam-free multi-polygon PadShape::Polygons) & Drills
        if self.visibility.pads {
            let pad_opacity = f32::from(PAD_ALPHA) / 255.0;
            let mut pad_shape_path = BezPath::new();
            for pad in &static_scene.pads {
                if !pad.is_visible(&self.visibility) || !pad.aabb.intersects(&visible_aabb) {
                    continue;
                }
                match &pad.geom {
                    PadGeom::Circle { cx, cy, r } => {
                        let sx = (f64::from(*cx) - pan_x_mm) * zoom;
                        let sy = (pan_y_mm - f64::from(*cy)) * zoom;
                        let sr = (f64::from(*r) * zoom).max(f64::from(MIN_COPPER_CIRCLE_RADIUS_PX));
                        ctx.set_paint(srgb_rgba(pad.color, PAD_ALPHA));
                        ctx.set_transform(Affine::IDENTITY);
                        pad_shape_path.truncate(0);
                        pad_shape_path.extend(Circle::new((sx, sy), sr).path_elements(0.1));
                        ctx.fill_path(&pad_shape_path);
                    }
                    PadGeom::RoundRect {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        corner_r,
                        rotation_mdeg,
                    } => {
                        let sx = (f64::from(*cx) - pan_x_mm) * zoom;
                        let sy = (pan_y_mm - f64::from(*cy)) * zoom;
                        let hw =
                            (f64::from(*half_w) * zoom).max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
                        let hh =
                            (f64::from(*half_h) * zoom).max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
                        let cr = (f64::from(*corner_r) * zoom).clamp(0.0, hw.min(hh));
                        let rot = if *rotation_mdeg % 360_000 == 0 {
                            Affine::translate((sx, sy))
                        } else {
                            let rad = -(*rotation_mdeg as f64 / 1000.0).to_radians();
                            Affine::translate((sx, sy)) * Affine::rotate(rad)
                        };
                        ctx.set_paint(srgb_rgba(pad.color, PAD_ALPHA));
                        ctx.set_transform(rot);
                        if cr <= 0.05 {
                            ctx.fill_rect(&KRect::new(-hw, -hh, hw, hh));
                        } else {
                            pad_shape_path.truncate(0);
                            pad_shape_path
                                .extend(RoundedRect::new(-hw, -hh, hw, hh, cr).path_elements(0.1));
                            ctx.fill_path(&pad_shape_path);
                        }
                    }
                    PadGeom::Polygons(paths) => {
                        ctx.set_transform(world_to_screen);
                        ctx.set_fill_rule(Fill::EvenOdd);
                        if paths.len() > 1 {
                            ctx.push_opacity_layer(pad_opacity);
                            ctx.set_paint(srgb_rgb(pad.color));
                            for path in paths {
                                ctx.fill_path(path);
                            }
                            ctx.pop_layer();
                        } else if let Some(path) = paths.first() {
                            ctx.set_paint(srgb_rgba(pad.color, PAD_ALPHA));
                            ctx.fill_path(path);
                        }
                    }
                }
            }

            // Pad drills (`< 0.5 px` culled, never clamped up).
            ctx.set_paint(srgb_rgb(rgb_bytes(DRILL_HOLE_RGB)));
            for pad in &static_scene.pads {
                let Some(drill) = pad.drill else {
                    continue;
                };
                if !pad.is_visible(&self.visibility) || !pad.aabb.intersects(&visible_aabb) {
                    continue;
                }
                match drill {
                    DrillGeom::Circle { cx, cy, r } => {
                        let sr = f64::from(r) * zoom;
                        if sr < f64::from(MIN_DRILL_RADIUS_PX) {
                            continue;
                        }
                        let sx = (f64::from(cx) - pan_x_mm) * zoom;
                        let sy = (pan_y_mm - f64::from(cy)) * zoom;
                        ctx.set_transform(Affine::IDENTITY);
                        pad_shape_path.truncate(0);
                        pad_shape_path.extend(Circle::new((sx, sy), sr).path_elements(0.1));
                        ctx.fill_path(&pad_shape_path);
                    }
                    DrillGeom::Oval {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        rotation_mdeg,
                    } => {
                        let min_r = f64::from(half_w.min(half_h)) * zoom;
                        if min_r < f64::from(MIN_DRILL_RADIUS_PX) {
                            continue;
                        }
                        let sx = (f64::from(cx) - pan_x_mm) * zoom;
                        let sy = (pan_y_mm - f64::from(cy)) * zoom;
                        let hw =
                            (f64::from(half_w) * zoom).max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
                        let hh =
                            (f64::from(half_h) * zoom).max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
                        let cr = hw.min(hh);
                        let rot = if rotation_mdeg % 360_000 == 0 {
                            Affine::translate((sx, sy))
                        } else {
                            let rad = -(rotation_mdeg as f64 / 1000.0).to_radians();
                            Affine::translate((sx, sy)) * Affine::rotate(rad)
                        };
                        ctx.set_transform(rot);
                        pad_shape_path.truncate(0);
                        pad_shape_path
                            .extend(RoundedRect::new(-hw, -hh, hw, hh, cr).path_elements(0.1));
                        ctx.fill_path(&pad_shape_path);
                    }
                }
            }
        }

        // Stage 6: Through-Vias (outer ring >= 0.75 px, drill culled < 0.5 px)
        if self.visibility.vias
            && let Some(dyn_scene) = &self.dynamic_scene
        {
            ctx.set_transform(Affine::IDENTITY);
            let mut outer_path = BezPath::new();
            let mut drill_path = BezPath::new();
            for v in &dyn_scene.vias {
                let aabb = MmAabb::new(
                    v.cx - v.outer_r,
                    v.cy - v.outer_r,
                    v.cx + v.outer_r,
                    v.cy + v.outer_r,
                );
                if !aabb.intersects(&visible_aabb) {
                    continue;
                }
                let sx = (f64::from(v.cx) - pan_x_mm) * zoom;
                let sy = (pan_y_mm - f64::from(v.cy)) * zoom;
                let outer_r =
                    (f64::from(v.outer_r) * zoom).max(f64::from(MIN_COPPER_CIRCLE_RADIUS_PX));
                outer_path.extend(Circle::new((sx, sy), outer_r).path_elements(0.1));

                if v.drill_r > 0.0 {
                    let dr = f64::from(v.drill_r) * zoom;
                    if dr >= f64::from(MIN_DRILL_RADIUS_PX) {
                        drill_path.extend(Circle::new((sx, sy), dr).path_elements(0.1));
                    }
                }
            }
            if !outer_path.elements().is_empty() {
                ctx.set_paint(srgb_rgb(rgb_bytes(VIA_OUTER_RGB)));
                ctx.fill_path(&outer_path);
            }
            if !drill_path.elements().is_empty() {
                ctx.set_paint(srgb_rgb(rgb_bytes(DRILL_HOLE_RGB)));
                ctx.fill_path(&drill_path);
            }
        }

        ctx.flush();

        // Zero-copy rasterize directly into `tgk::FrameBuffer::pixels_mut()` at `board_rect.origin`.
        let target = PixmapMut::new(
            surface_size.width as u16,
            surface_size.height as u16,
            buffer.pixels_mut(),
        )
        .ok_or(RenderError::InvalidSurface(surface_size))?;

        ctx.render_with(
            target,
            &mut self.resources,
            RasterizerSettings {
                render_mode: RenderMode::OptimizeSpeed,
                target_init: TargetInit::Clear(backdrop_color),
                pixel_format: vello_cpu::PixelFormat::Rgba8,
                offset: (board_rect.x as i32, board_rect.y as i32),
            },
        );

        let damage = if full_clear {
            PixelRect::from_size(surface_size)
        } else {
            board_rect
        };
        buffer.damage_mut().set_rect(damage);
        Ok(self.pool.lease(buffer))
    }

    fn rebuild_pours(&mut self, origin_nm: (i64, i64), frame: &FrameSnapshot) {
        if let Some((cached_gen, cached)) = &self.cached_pours
            && *cached_gen == self.board_gen
            && cached.revision == frame.pour_revision
        {
            return;
        }
        let mut by_layer: BTreeMap<LayerId, Vec<(MmAabb, BezPath)>> = BTreeMap::new();
        for zone in &frame.pours {
            let entry = by_layer.entry(zone.layer).or_default();
            for fp in &zone.polygons {
                if let Some(item) = filled_poly_to_path(fp, origin_nm) {
                    entry.push(item);
                }
            }
        }
        self.cached_pours = Some((
            self.board_gen,
            CachedPours {
                revision: frame.pour_revision,
                by_layer,
            },
        ));
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        FilledZone, FilledZoneKind, Nm, Point, Polygon, Rect, RoutePhase, RoutingSolution, Track,
        Via,
    };
    use pcb_trace::TimelineStore;
    use pcb_workbench::platform::load_fixture;

    use super::*;

    const BACKDROP: [u8; 4] = [0x0f, 0x17, 0x2a, 0xff];
    const SUBSTRATE: [u8; 4] = [0x0d, 0x22, 0x19, 0xff];
    const VIA_OUTER: [u8; 4] = [0xe2, 0xe8, 0xf0, 0xff];

    fn pixel_at(handle: &FrameHandle, x: u32, y: u32) -> [u8; 4] {
        let view = handle.view();
        let px = view.span(y, x, 1);
        [px[0], px[1], px[2], px[3]]
    }

    fn fnv1a_pixels(handle: &FrameHandle) -> u64 {
        let view = handle.view();
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for y in 0..view.size().height {
            for &b in view.row(y) {
                h ^= u64::from(b);
                h = h.wrapping_mul(0x0100_0000_01b3);
            }
        }
        h
    }

    fn color_close(a: [u8; 4], b: [u8; 4], tol: u8) -> bool {
        a.iter().zip(b.iter()).all(|(&x, &y)| x.abs_diff(y) <= tol)
    }

    fn count_matching_pixels(handle: &FrameHandle, target: [u8; 4], tol: u8) -> usize {
        let view = handle.view();
        let mut count = 0;
        for y in 0..view.size().height {
            for &px in view.row(y).as_chunks::<4>().0 {
                if color_close(px, target, tol) {
                    count += 1;
                }
            }
        }
        count
    }

    fn count_yellow_outline_pixels(handle: &FrameHandle) -> usize {
        let view = handle.view();
        let mut count = 0;
        for y in 0..view.size().height {
            for &[r, g, b, _a] in view.row(y).as_chunks::<4>().0 {
                // Outline `#facc15` blended by 1.5 px AA stroke has strong R+G and low B.
                if r >= 120 && g >= 100 && b <= 60 {
                    count += 1;
                }
            }
        }
        count
    }

    fn count_non_backdrop_pixels(handle: &FrameHandle) -> usize {
        let view = handle.view();
        let mut count = 0;
        for y in 0..view.size().height {
            for &px in view.row(y).as_chunks::<4>().0 {
                if px != BACKDROP {
                    count += 1;
                }
            }
        }
        count
    }

    fn snapshot_from_solution(board: &Board, sol: &RoutingSolution) -> Arc<FrameSnapshot> {
        let store = TimelineStore::from_static_solution(board, sol, RoutePhase::SignalRouting);
        Arc::new(store.frame_at(0))
    }

    fn fitted_camera(board: &Board, rect: PixelRect) -> Camera {
        let mut cam = Camera::default();
        assert!(cam.fit_board(board.outline, f64::from(rect.width), f64::from(rect.height)));
        cam
    }

    fn world_to_surface_px(cam: &Camera, rect: PixelRect, x_mm: f64, y_mm: f64) -> (u32, u32) {
        let (lx, ly) = cam.world_to_local_px(x_mm * 1e6, y_mm * 1e6);
        (
            (f64::from(rect.x) + lx).round() as u32,
            (f64::from(rect.y) + ly).round() as u32,
        )
    }

    #[test]
    fn render_rejects_invalid_surface_and_out_of_bounds_board_rect() {
        let mut renderer = BoardRenderer::new();

        let empty = PixelSize::new(0, 100);
        assert_eq!(
            renderer
                .render(empty, PixelRect::new(0, 0, 0, 0))
                .unwrap_err(),
            RenderError::InvalidSurface(empty)
        );

        let too_large = PixelSize::new(u32::from(u16::MAX) + 1, 100);
        assert_eq!(
            renderer
                .render(too_large, PixelRect::new(0, 0, 10, 10))
                .unwrap_err(),
            RenderError::InvalidSurface(too_large)
        );

        let surface = PixelSize::new(200, 100);
        let oob = PixelRect::new(150, 0, 100, 50);
        assert_eq!(
            renderer.render(surface, oob).unwrap_err(),
            RenderError::BoardRectOutOfBounds { rect: oob, surface }
        );
    }

    #[test]
    fn two_state_damage_contract_clears_full_surface_on_first_frame_and_layout_changes() {
        let b = Board::builder("damage", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let board = Arc::new(b.build());

        let mut renderer = BoardRenderer::new();
        let surface = PixelSize::new(200, 120);
        let rect_a = PixelRect::new(20, 10, 160, 100);
        let rect_b = PixelRect::new(40, 10, 140, 100);

        // Empty scene -> full surface damage + backdrop pixels everywhere.
        let empty_frame = renderer.render(surface, rect_a).expect("empty render");
        assert_eq!(
            empty_frame.damage().bounds(),
            Some(PixelRect::from_size(surface))
        );
        assert_eq!(pixel_at(&empty_frame, 5, 5), BACKDROP);
        assert_eq!(pixel_at(&empty_frame, 100, 60), BACKDROP);

        // First board frame -> full surface damage + backdrop outside board_rect.
        renderer.set_visibility(LayerVisibility::for_board(&board));
        renderer.set_camera(fitted_camera(&board, rect_a));
        renderer.set_static_board(Some(Arc::clone(&board)));
        let first = renderer.render(surface, rect_a).expect("first render");
        assert_eq!(first.damage().bounds(), Some(PixelRect::from_size(surface)));
        assert_eq!(pixel_at(&first, 5, 5), BACKDROP);
        assert_eq!(pixel_at(&first, 100, 60), SUBSTRATE);

        // Steady-state frame with unchanged (surface, rect_a) -> damage is strictly rect_a.
        let steady = renderer.render(surface, rect_a).expect("steady render");
        assert_eq!(steady.damage().bounds(), Some(rect_a));

        // Layout change (rect_a -> rect_b) -> full surface damage again.
        renderer.set_camera(fitted_camera(&board, rect_b));
        let resized = renderer.render(surface, rect_b).expect("resized render");
        assert_eq!(
            resized.damage().bounds(),
            Some(PixelRect::from_size(surface))
        );
        assert_eq!(pixel_at(&resized, 25, 60), BACKDROP);

        // Next steady-state frame at rect_b -> back to rect_b damage.
        let steady_b = renderer.render(surface, rect_b).expect("steady_b render");
        assert_eq!(steady_b.damage().bounds(), Some(rect_b));
    }

    #[test]
    fn synthetic_stage1_substrate_cutout_outline_and_board_rect_clipping() {
        let mut b = Board::builder("stage1", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        b.add_cutout(Polygon::new(vec![
            Point::mm(8.0, 8.0),
            Point::mm(12.0, 8.0),
            Point::mm(12.0, 12.0),
            Point::mm(8.0, 12.0),
        ]));
        let board = Arc::new(b.build());

        let surface = PixelSize::new(240, 240);
        let board_rect = PixelRect::new(20, 20, 200, 200);
        let cam = fitted_camera(&board, board_rect);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_visibility(LayerVisibility::for_board(&board));
        renderer.set_camera(cam);

        let frame = renderer.render(surface, board_rect).expect("render stage1");

        // Substrate inside board outside cutout.
        let (sx, sy) = world_to_surface_px(&cam, board_rect, 4.0, 4.0);
        assert_eq!(pixel_at(&frame, sx, sy), SUBSTRATE);

        // Cutout interior is backdrop `#0f172a`.
        let (cx, cy) = world_to_surface_px(&cam, board_rect, 10.0, 10.0);
        assert_eq!(pixel_at(&frame, cx, cy), BACKDROP);

        // Outline yellow stroke is present.
        assert!(
            count_yellow_outline_pixels(&frame) > 200,
            "expected yellow outline/cutout stroke pixels"
        );

        // Zoom way in so board overflows board_rect; pixels outside board_rect stay backdrop.
        let mut zoomed = cam;
        zoomed.zoom_at_local_px(100.0, 100.0, 5.0);
        renderer.set_camera(zoomed);
        let clipped = renderer
            .render(surface, board_rect)
            .expect("render clipped");
        assert_eq!(pixel_at(&clipped, 5, 5), BACKDROP);
        assert_eq!(pixel_at(&clipped, 235, 235), BACKDROP);

        // Toggling outline off removes substrate & outline.
        let mut vis = LayerVisibility::for_board(&board);
        vis.outline = false;
        renderer.set_visibility(vis);
        renderer.set_camera(cam);
        let no_outline = renderer.render(surface, board_rect).expect("no outline");
        assert_eq!(pixel_at(&no_outline, sx, sy), BACKDROP);
        assert_eq!(count_yellow_outline_pixels(&no_outline), 0);
    }

    #[test]
    fn synthetic_stage2_keyhole_seam_even_odd_pour_and_revision_cache() {
        let mut b = Board::builder("stage2", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let board = Arc::new(b.build());

        // Single-ring KiCad Keyhole Seam polygon: outer [2..18]x[2..18] with a seam slit into
        // inner hole [7..13]x[7..13] wound back around, verified via Fill::EvenOdd.
        let keyhole_outer = Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(18.0, 2.0),
            Point::mm(18.0, 18.0),
            Point::mm(2.0, 18.0),
            Point::mm(2.0, 10.0),
            Point::mm(7.0, 10.0),
            Point::mm(7.0, 13.0),
            Point::mm(13.0, 13.0),
            Point::mm(13.0, 7.0),
            Point::mm(7.0, 7.0),
            Point::mm(7.0, 10.0),
            Point::mm(2.0, 10.0),
        ]);
        let sol = RoutingSolution {
            tracks: Vec::new(),
            vias: Vec::new(),
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon {
                    outer: keyhole_outer,
                    holes: Vec::new(),
                }],
            }],
        };

        let surface = PixelSize::new(200, 200);
        let board_rect = PixelRect::from_size(surface);
        let cam = fitted_camera(&board, board_rect);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_visibility(LayerVisibility::for_board(&board));
        renderer.set_camera(cam);
        renderer.set_frame(Some(snapshot_from_solution(&board, &sol)));

        let frame = renderer.render(surface, board_rect).expect("render pour");

        // Copper area outside hole must differ from pure substrate (tinted by F.Cu @ 0x40).
        let (copper_x, copper_y) = world_to_surface_px(&cam, board_rect, 4.0, 4.0);
        let copper_px = pixel_at(&frame, copper_x, copper_y);
        assert_ne!(
            copper_px, SUBSTRATE,
            "pour copper must blend over substrate"
        );

        // Center of keyhole cutout must remain pure substrate `#0d2219`.
        let (hole_x, hole_y) = world_to_surface_px(&cam, board_rect, 10.0, 10.0);
        assert_eq!(
            pixel_at(&frame, hole_x, hole_y),
            SUBSTRATE,
            "keyhole seam interior must be unfilled under Fill::EvenOdd"
        );

        // Bumping pour_revision with empty pours clears the cached pour geometry.
        let mut store =
            TimelineStore::from_static_solution(&board, &sol, RoutePhase::SignalRouting);
        store.push(pcb_core::RouteEvent::PoursUpdated { zones: Vec::new() });
        let cleared_snap = Arc::new(store.frame_at(store.len() - 1));
        assert_ne!(cleared_snap.pour_revision, 0);
        renderer.set_frame(Some(cleared_snap));
        let cleared_frame = renderer
            .render(surface, board_rect)
            .expect("render cleared pours");
        assert_eq!(
            pixel_at(&cleared_frame, copper_x, copper_y),
            SUBSTRATE,
            "bumped pour_revision must invalidate cached pour paths"
        );
    }

    #[test]
    fn synthetic_stage3_keepout_compositing_is_seam_free() {
        let mut b = Board::builder("stage3", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        // Two overlapping keepouts covering [2..12]x[2..18] and [8..18]x[2..18].
        b.add_keepout("KO1", Rect::from_mm(2.0, 2.0, 12.0, 18.0), LayerSet::All);
        b.add_keepout("KO2", Rect::from_mm(8.0, 2.0, 18.0, 18.0), LayerSet::All);
        let board = Arc::new(b.build());

        let surface = PixelSize::new(200, 200);
        let board_rect = PixelRect::from_size(surface);
        let cam = fitted_camera(&board, board_rect);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_visibility(LayerVisibility::for_board(&board));
        renderer.set_camera(cam);

        let frame = renderer
            .render(surface, board_rect)
            .expect("render keepout");
        let (single_x, single_y) = world_to_surface_px(&cam, board_rect, 5.0, 10.0);
        let (overlap_x, overlap_y) = world_to_surface_px(&cam, board_rect, 10.0, 10.0);

        let single_px = pixel_at(&frame, single_x, single_y);
        let overlap_px = pixel_at(&frame, overlap_x, overlap_y);
        assert_ne!(single_px, SUBSTRATE, "keepout fill must tint substrate");
        assert_eq!(
            single_px, overlap_px,
            "overlapping keepouts must composite seam-free via push_opacity_layer"
        );
    }

    #[test]
    fn synthetic_stage4_tracks_stage5_multipolygon_pad_drill_cull_and_stage6_vias() {
        let mut b = Board::builder("stages456", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let net = b.add_net("SIG");

        // Multi-polygon PadShape::Polygons with two overlapping sub-rects around (6, 10).
        let poly_a = Polygon::new(vec![
            Point::mm(-3.0, -2.0),
            Point::mm(1.0, -2.0),
            Point::mm(1.0, 2.0),
            Point::mm(-3.0, 2.0),
        ]);
        let poly_b = Polygon::new(vec![
            Point::mm(-1.0, -2.0),
            Point::mm(3.0, -2.0),
            Point::mm(3.0, 2.0),
            Point::mm(-1.0, 2.0),
        ]);
        b.add_pad(
            "POLY1",
            Point::mm(6.0, 10.0),
            PadShape::Polygons(vec![poly_a, poly_b]),
            0,
            LayerSet::Single(LayerId::TOP),
            Some(net),
            None,
        );

        // THT pad at (16, 10) with a 0.2 mm drill (diameter = 0.2 mm -> radius = 0.1 mm).
        b.add_pad(
            "THT1",
            Point::mm(16.0, 10.0),
            PadShape::Circle {
                diameter: Nm::from_mm(3.0),
            },
            0,
            LayerSet::All,
            Some(net),
            Some(DrillShape::Circle(Nm::from_um(200))),
        );

        let board = Arc::new(b.build());
        let sol = RoutingSolution {
            tracks: vec![Track {
                start: Point::mm(6.0, 4.0),
                end: Point::mm(24.0, 4.0),
                width: Nm::from_um(500),
                layer: LayerId::TOP,
                net,
            }],
            vias: vec![Via::standard(
                net,
                Point::mm(24.0, 10.0),
                Nm::from_mm(2.0),
                Nm::from_mm(0.8),
                LayerId::TOP,
                LayerId::BOTTOM,
            )],
            zones: Vec::new(),
        };

        let surface = PixelSize::new(300, 200);
        let board_rect = PixelRect::from_size(surface);
        let cam = fitted_camera(&board, board_rect);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_visibility(LayerVisibility::for_board(&board));
        renderer.set_camera(cam);
        renderer.set_frame(Some(snapshot_from_solution(&board, &sol)));

        let frame = renderer
            .render(surface, board_rect)
            .expect("render stages 4-6");

        // Stage 4: Track at (15, 4) renders F.Cu copper over substrate.
        let (tx, ty) = world_to_surface_px(&cam, board_rect, 15.0, 4.0);
        let track_px = pixel_at(&frame, tx, ty);
        assert_ne!(track_px, SUBSTRATE, "track must render over substrate");

        // Stage 5: Multi-polygon PadShape::Polygons overlap (6, 10) equals non-overlap (4, 10).
        let (p_single_x, p_single_y) = world_to_surface_px(&cam, board_rect, 4.0, 10.0);
        let (p_overlap_x, p_overlap_y) = world_to_surface_px(&cam, board_rect, 6.0, 10.0);
        let p_single = pixel_at(&frame, p_single_x, p_single_y);
        let p_overlap = pixel_at(&frame, p_overlap_x, p_overlap_y);
        assert_ne!(p_single, SUBSTRATE, "polygon pad must render");
        assert_eq!(
            p_single, p_overlap,
            "multi-polygon PadShape::Polygons must composite seam-free via push_opacity_layer"
        );

        // Stage 6: Via outer ring (#e2e8f0) and center drill (#0f172a) at (24, 10).
        let (via_cx, via_cy) = world_to_surface_px(&cam, board_rect, 24.0, 10.0);
        assert_eq!(
            pixel_at(&frame, via_cx, via_cy),
            BACKDROP,
            "via drill must render"
        );
        let (via_ring_x, via_ring_y) = world_to_surface_px(&cam, board_rect, 24.7, 10.0);
        assert!(
            color_close(pixel_at(&frame, via_ring_x, via_ring_y), VIA_OUTER, 4),
            "via outer ring must be #e2e8f0, got {:?}",
            pixel_at(&frame, via_ring_x, via_ring_y)
        );

        // Stage 5 drill culling: zoom out so 0.2 mm drill has radius < 0.5 px (zoom ~ 2 px/mm -> r = 0.2 px).
        let mut zoomed_out = Camera {
            pan_x_nm: 0.0,
            pan_y_nm: 20_000_000.0,
            zoom_px_per_nm: 2e-6, // 2 px / mm -> 0.2 mm drill has radius 0.2 px (< 0.5 px)
        };
        renderer.set_camera(zoomed_out);
        let frame_out = renderer
            .render(surface, board_rect)
            .expect("render zoomed out");
        let (tht_x, tht_y) = world_to_surface_px(&zoomed_out, board_rect, 16.0, 10.0);
        assert_ne!(
            pixel_at(&frame_out, tht_x, tht_y),
            BACKDROP,
            "sub-0.5px drill must be culled rather than clamped up"
        );

        // Zoom in so 0.2 mm drill has radius 2.0 px (>= 0.5 px) -> center pixel becomes drill backdrop.
        zoomed_out.zoom_at_local_px(f64::from(tht_x), f64::from(tht_y), 10.0);
        renderer.set_camera(zoomed_out);
        let frame_in = renderer
            .render(surface, board_rect)
            .expect("render zoomed in");
        assert_eq!(
            pixel_at(&frame_in, tht_x, tht_y),
            BACKDROP,
            "zoomed-in drill (>= 0.5 px) must render #0f172a"
        );
    }

    #[test]
    fn fixture_sample_breakout_semantic_probes_and_fnv1a_diffs() {
        let (board, reference) = load_fixture("sample_breakout").expect("load sample_breakout");
        let board = Arc::new(board);
        let snap = snapshot_from_solution(&board, &reference);

        let surface = PixelSize::new(640, 400);
        let board_rect = PixelRect::new(0, 0, 640, 400);
        let mut cam = fitted_camera(&board, board_rect);
        let mut vis = LayerVisibility::for_board(&board);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_frame(Some(snap));
        renderer.set_visibility(vis.clone());
        renderer.set_camera(cam);

        let base = renderer
            .render(surface, board_rect)
            .expect("render sample_breakout");
        let h_base = fnv1a_pixels(&base);
        assert!(count_matching_pixels(&base, SUBSTRATE, 4) > 1000);
        assert!(count_yellow_outline_pixels(&base) > 200);

        // Pan produces a distinct pixel hash.
        cam.pan_by_px(30.0, 20.0);
        renderer.set_camera(cam);
        let panned = renderer.render(surface, board_rect).expect("render panned");
        assert_ne!(
            fnv1a_pixels(&panned),
            h_base,
            "pan must change rendered pixels"
        );

        // Zoom produces a distinct pixel hash.
        cam.zoom_at_local_px(320.0, 200.0, 1.5);
        renderer.set_camera(cam);
        let zoomed = renderer.render(surface, board_rect).expect("render zoomed");
        assert_ne!(
            fnv1a_pixels(&zoomed),
            fnv1a_pixels(&panned),
            "zoom must change rendered pixels"
        );

        // Toggling top copper layer produces a distinct pixel hash.
        vis.toggle_layer(LayerId::TOP);
        renderer.set_visibility(vis);
        let toggled = renderer
            .render(surface, board_rect)
            .expect("render layer toggled");
        assert_ne!(
            fnv1a_pixels(&toggled),
            fnv1a_pixels(&zoomed),
            "toggling top copper layer must change rendered pixels"
        );
    }

    #[test]
    fn fixture_kick_drum_semantic_probes_and_layer_toggle_diff() {
        let (board, reference) = load_fixture("kick_drum").expect("load kick_drum");
        let board = Arc::new(board);
        let snap = snapshot_from_solution(&board, &reference);

        let surface = PixelSize::new(640, 400);
        let board_rect = PixelRect::new(0, 0, 640, 400);
        let cam = fitted_camera(&board, board_rect);
        let mut vis = LayerVisibility::for_board(&board);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_frame(Some(snap));
        renderer.set_visibility(vis.clone());
        renderer.set_camera(cam);

        let base = renderer
            .render(surface, board_rect)
            .expect("render kick_drum");
        let h_base = fnv1a_pixels(&base);
        assert!(count_non_backdrop_pixels(&base) > 10_000);
        assert!(count_yellow_outline_pixels(&base) > 200);

        // Toggling pours off reveals raw board substrate `#0d2219` and changes the pixel hash.
        let mut no_pours = vis.clone();
        no_pours.pours = false;
        renderer.set_visibility(no_pours);
        let without_pours = renderer
            .render(surface, board_rect)
            .expect("render without pours");
        assert!(count_matching_pixels(&without_pours, SUBSTRATE, 4) > 1000);
        assert_ne!(
            fnv1a_pixels(&without_pours),
            h_base,
            "hiding pours on kick_drum must change rendered pixels"
        );

        // Toggling vias off changes rendered pixels (confirming vias are drawn on kick_drum).
        let mut no_vias = vis.clone();
        no_vias.vias = false;
        renderer.set_visibility(no_vias);
        let without_vias = renderer
            .render(surface, board_rect)
            .expect("render without vias");
        assert_ne!(
            fnv1a_pixels(&without_vias),
            h_base,
            "hiding vias on kick_drum must change rendered pixels"
        );

        vis.toggle_layer(LayerId::TOP);
        renderer.set_visibility(vis);
        let toggled = renderer
            .render(surface, board_rect)
            .expect("render toggled");
        assert_ne!(
            fnv1a_pixels(&toggled),
            h_base,
            "toggling top copper layer on kick_drum must change pixels"
        );
    }

    #[test]
    fn synthetic_legibility_clamps_keep_subpixel_copper_visible() {
        let mut b = Board::builder("clamps", Rect::from_mm(0.0, 0.0, 100.0, 100.0));
        let net = b.add_net("SIG");
        // Tiny 0.02 mm circle pad and 0.02x0.02 mm rect pad at zoom = 1 px/mm (0.01 px natural radius).
        b.add_pad(
            "C1",
            Point::mm(25.0, 50.0),
            PadShape::Circle {
                diameter: Nm::from_um(20),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(net),
            None,
        );
        b.add_pad(
            "R1",
            Point::mm(75.0, 50.0),
            PadShape::Rect {
                width: Nm::from_um(20),
                height: Nm::from_um(20),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(net),
            None,
        );
        let board = Arc::new(b.build());
        let sol = RoutingSolution {
            tracks: vec![Track {
                start: Point::mm(25.0, 25.0),
                end: Point::mm(75.0, 25.0),
                width: Nm::from_um(20),
                layer: LayerId::TOP,
                net,
            }],
            vias: Vec::new(),
            zones: Vec::new(),
        };

        let surface = PixelSize::new(120, 120);
        let board_rect = PixelRect::from_size(surface);
        let cam = fitted_camera(&board, board_rect);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_visibility(LayerVisibility::for_board(&board));
        renderer.set_camera(cam);
        renderer.set_frame(Some(snapshot_from_solution(&board, &sol)));

        let frame = renderer.render(surface, board_rect).expect("render clamps");
        for (x_mm, y_mm, label) in [
            (25.0, 50.0, "circle pad >= 0.75 px clamp"),
            (75.0, 50.0, "rect pad >= 1.0 px clamp"),
            (50.0, 25.0, "track >= 1.0 px clamp"),
        ] {
            let (px, py) = world_to_surface_px(&cam, board_rect, x_mm, y_mm);
            assert_ne!(
                pixel_at(&frame, px, py),
                SUBSTRATE,
                "{label} must stay visible over substrate"
            );
        }
    }

    #[test]
    #[ignore = "heavy fixture excluded from default debug CI; run locally with --release -- --ignored"]
    fn fixture_combined_unit_smoke() {
        let (board, reference) = load_fixture("combined_unit").expect("load combined_unit");
        let board = Arc::new(board);
        let snap = snapshot_from_solution(&board, &reference);

        let surface = PixelSize::new(1920, 1080);
        let board_rect = PixelRect::from_size(surface);
        let cam = fitted_camera(&board, board_rect);

        let mut renderer = BoardRenderer::new();
        renderer.set_static_board(Some(Arc::clone(&board)));
        renderer.set_frame(Some(snap));
        renderer.set_visibility(LayerVisibility::for_board(&board));
        renderer.set_camera(cam);

        let frame = renderer
            .render(surface, board_rect)
            .expect("render combined_unit");
        assert!(count_matching_pixels(&frame, SUBSTRATE, 4) > 10_000);
    }
}
