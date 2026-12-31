//! PROTOTYPE: Candidate 2 — `vello_cpu 0.5.0` adapter implementing the 5-method `BoardRenderer`
//! seam (`#![forbid(unsafe_code)]`, zero-copy `PixmapMut` into `tgk::FrameBuffer`, native
//! `push_opacity_layer` + `Fill::EvenOdd`, zero `earcutr`, exact 6-stage parity).

use std::collections::BTreeMap;
use std::sync::Arc;

use pcb_core::{Board, DrillShape, FilledPolygon, LayerId, LayerSet, PadShape, Point as WorldPoint};
use pcb_trace::FrameSnapshot;
use tgk::{AlphaMode, FrameHandle, FramePool, PixelFormat, PixelRect, PixelSize};
use vello_cpu::color::{AlphaColor, Srgb};
use vello_cpu::kurbo::{Affine, BezPath, Cap, Circle, Join, Point as KPoint, Rect as KRect, RoundedRect, Shape, Stroke};
use vello_cpu::peniko::Fill;
use vello_cpu::{PixmapMut, RasterizerSettings, RenderContext, RenderMode, Resources, TargetInit};

use crate::seam::{
    BoardRenderer, Camera, LayerVisibility, MIN_COPPER_CIRCLE_RADIUS_PX, MIN_COPPER_STROKE_PX,
    MIN_DRILL_RADIUS_PX, MmAabb, RenderError, nm_half_to_mm, nm_len_to_mm, nm_to_rel_mm, palette,
    validate_viewport,
};

const SPATIAL_GRID_DIM: usize = 4;

#[inline]
fn srgb_rgba(rgb: [u8; 3], alpha: u8) -> AlphaColor<Srgb> {
    AlphaColor::<Srgb>::from_rgba8(rgb[0], rgb[1], rgb[2], alpha)
}

#[inline]
fn srgb_rgb(rgb: [u8; 3]) -> AlphaColor<Srgb> {
    AlphaColor::<Srgb>::from_rgb8(rgb[0], rgb[1], rgb[2])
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

enum VelloPadGeom {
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
enum VelloDrillGeom {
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

struct VelloPad {
    geom: VelloPadGeom,
    drill: Option<VelloDrillGeom>,
    layers: LayerSet,
    color: [u8; 3],
    aabb: MmAabb,
}

impl VelloPad {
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
struct VelloVia {
    cx: f32,
    cy: f32,
    outer_r: f32,
    drill_r: f32,
}

struct VelloStaticScene {
    origin_nm: (i64, i64),
    board_aabb: MmAabb,
    layer_order: Vec<LayerId>,
    layer_colors: BTreeMap<LayerId, [u8; 3]>,
    outline_path: BezPath,
    cutouts: Vec<(MmAabb, BezPath)>,
    keepouts: Vec<(MmAabb, BezPath)>,
    pads: Vec<VelloPad>,
}

impl VelloStaticScene {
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
                palette::parse_hex_rgb(pcb_core::layer_color(board, layer.id)),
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
                    .unwrap_or_else(|| palette::parse_hex_rgb(pcb_core::layer_color(board, *l))),
                LayerSet::All | LayerSet::Some(_) => palette::THT_PAD_RGB,
            };
            let cc = pad.copper_center();
            let cx = nm_to_rel_mm(cc.x.0, origin_nm.0);
            let cy = nm_to_rel_mm(cc.y.0, origin_nm.1);

            let geom = match &pad.shape {
                PadShape::Circle { diameter } => VelloPadGeom::Circle {
                    cx,
                    cy,
                    r: nm_half_to_mm(diameter.0),
                },
                PadShape::Rect { width, height } => VelloPadGeom::RoundRect {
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
                    VelloPadGeom::RoundRect {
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
                    VelloPadGeom::RoundRect {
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
                    VelloPadGeom::Polygons(paths)
                }
            };

            let drill = pad.drill.and_then(|d| {
                let dcx = nm_to_rel_mm(pad.position.x.0, origin_nm.0);
                let dcy = nm_to_rel_mm(pad.position.y.0, origin_nm.1);
                match d {
                    DrillShape::Circle(diam) if diam.0 > 0 => Some(VelloDrillGeom::Circle {
                        cx: dcx,
                        cy: dcy,
                        r: nm_half_to_mm(diam.0),
                    }),
                    DrillShape::Oval { width, height } if width.0 > 0 && height.0 > 0 => {
                        Some(VelloDrillGeom::Oval {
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
            pads.push(VelloPad {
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
            .unwrap_or(palette::UNKNOWN_LAYER_RGB)
    }
}

/// Spatially bucketed track `BezPath` batch (same layer + width) for fair culling & zero rebuilds.
struct TrackBatch {
    aabb: MmAabb,
    width_mm: f64,
    path: BezPath,
}

struct VelloDynamicScene {
    track_batches_by_layer: BTreeMap<LayerId, Vec<TrackBatch>>,
    vias: Vec<VelloVia>,
}

struct VelloCachedPours {
    revision: usize,
    by_layer: BTreeMap<LayerId, Vec<(MmAabb, BezPath)>>,
}

/// Candidate 2: `vello_cpu 0.5.0` renderer (`u8_pipeline` + `multithreading`).
pub struct VelloCpuRenderer {
    pool: FramePool,
    ctx: Option<RenderContext>,
    resources: Resources,
    static_scene: Option<VelloStaticScene>,
    board_gen: u64,
    dynamic_scene: Option<VelloDynamicScene>,
    cached_pours: Option<(u64, VelloCachedPours)>,
    visibility: LayerVisibility,
    camera: Camera,
}

impl Default for VelloCpuRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl VelloCpuRenderer {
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
        }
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
            VelloCachedPours {
                revision: frame.pour_revision,
                by_layer,
            },
        ));
    }
}

impl BoardRenderer for VelloCpuRenderer {
    fn set_static_board(&mut self, board: Option<Arc<Board>>) {
        self.board_gen = self.board_gen.wrapping_add(1);
        self.static_scene = board.as_deref().map(VelloStaticScene::from_board);
        self.cached_pours = None;
        self.dynamic_scene = None;
    }

    fn set_frame(&mut self, frame: Option<Arc<FrameSnapshot>>) {
        let Some(static_scene) = &self.static_scene else {
            self.dynamic_scene = None;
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

        // Group tracks by (layer, spatial 4x4 cell, width_nm) into reusable world-space BezPaths.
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

                let entry = grouped.entry((t.layer, cell, t.width.0)).or_insert_with(|| {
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
                vias.push(VelloVia {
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

        self.dynamic_scene = Some(VelloDynamicScene {
            track_batches_by_layer,
            vias,
        });
        self.rebuild_pours(origin_nm, &frame);
    }

    fn set_visibility(&mut self, visibility: LayerVisibility) {
        self.visibility = visibility;
    }

    fn set_camera(&mut self, camera: Camera) {
        self.camera = camera;
    }

    fn render(
        &mut self,
        surface_size: PixelSize,
        board_rect: PixelRect,
    ) -> Result<FrameHandle, RenderError> {
        validate_viewport(surface_size, board_rect)?;

        let mut buffer = self.pool.take();
        buffer.reset(surface_size, PixelFormat::Rgba8, AlphaMode::Premultiplied);

        let backdrop_color = srgb_rgb(palette::BACKDROP_RGB);
        if board_rect.is_empty() || self.static_scene.is_none() {
            let backdrop = [
                palette::BACKDROP_RGB[0],
                palette::BACKDROP_RGB[1],
                palette::BACKDROP_RGB[2],
                255u8,
            ];
            for px in buffer.pixels_mut().as_chunks_mut::<4>().0 {
                px.copy_from_slice(&backdrop);
            }
            buffer.damage_mut().set_rect(PixelRect::from_size(surface_size));
            return Ok(self.pool.lease(buffer));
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
        let (pan_x_mm, pan_y_mm, zoom) = self.camera.rel_mm_transform(static_scene.origin_nm);
        let world_to_screen = Affine::new([
            zoom,
            0.0,
            0.0,
            -zoom,
            -pan_x_mm * zoom,
            pan_y_mm * zoom,
        ]);
        let visible_aabb =
            self.camera
                .visible_mm_aabb(static_scene.origin_nm, f64::from(bw), f64::from(bh));

        // Stage 1: Board substrate, outline, and interior cutouts
        ctx.set_transform(world_to_screen);
        ctx.set_fill_rule(Fill::EvenOdd);
        if self.visibility.outline {
            ctx.set_paint(srgb_rgb(palette::SUBSTRATE_RGB));
            ctx.fill_path(&static_scene.outline_path);

            ctx.set_paint(backdrop_color);
            for (aabb, path) in &static_scene.cutouts {
                if aabb.intersects(&visible_aabb) {
                    ctx.fill_path(path);
                }
            }

            ctx.set_paint(srgb_rgb(palette::OUTLINE_RGB));
            ctx.set_stroke(
                Stroke::new(f64::from(palette::OUTLINE_STROKE_PX) / zoom)
                    .with_caps(Cap::Round)
                    .with_join(Join::Round),
            );
            ctx.stroke_path(&static_scene.outline_path);

            if !static_scene.cutouts.is_empty() {
                ctx.set_stroke(
                    Stroke::new(f64::from(palette::CUTOUT_STROKE_PX) / zoom)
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
            let pour_opacity = f32::from(palette::POUR_ALPHA) / 255.0;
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
            ctx.push_opacity_layer(f32::from(palette::KEEPOUT_FILL_ALPHA) / 255.0);
            ctx.set_paint(srgb_rgb(palette::KEEPOUT_FILL_RGB));
            for (aabb, path) in &static_scene.keepouts {
                if aabb.intersects(&visible_aabb) {
                    ctx.fill_path(path);
                }
            }
            ctx.pop_layer();

            ctx.set_paint(srgb_rgb(palette::KEEPOUT_STROKE_RGB));
            ctx.set_stroke(
                Stroke::new(f64::from(palette::KEEPOUT_STROKE_PX) / zoom)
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
            let track_opacity = f32::from(palette::TRACK_ALPHA) / 255.0;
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

        // Stage 5: Pads (SMD/THT/multi-layer @ 0xeb, native PadShape::Polygons) & Pad Drills
        if self.visibility.pads {
            let mut pad_shape_path = BezPath::new();
            for pad in &static_scene.pads {
                if !pad.is_visible(&self.visibility) || !pad.aabb.intersects(&visible_aabb) {
                    continue;
                }
                ctx.set_paint(srgb_rgba(pad.color, palette::PAD_ALPHA));
                match &pad.geom {
                    VelloPadGeom::Circle { cx, cy, r } => {
                        let sx = (f64::from(*cx) - pan_x_mm) * zoom;
                        let sy = (pan_y_mm - f64::from(*cy)) * zoom;
                        let sr = (f64::from(*r) * zoom).max(f64::from(MIN_COPPER_CIRCLE_RADIUS_PX));
                        ctx.set_transform(Affine::IDENTITY);
                        pad_shape_path.truncate(0);
                        pad_shape_path.extend(Circle::new((sx, sy), sr).path_elements(0.1));
                        ctx.fill_path(&pad_shape_path);
                    }
                    VelloPadGeom::RoundRect {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        corner_r,
                        rotation_mdeg,
                    } => {
                        let sx = (f64::from(*cx) - pan_x_mm) * zoom;
                        let sy = (pan_y_mm - f64::from(*cy)) * zoom;
                        let hw = (f64::from(*half_w) * zoom)
                            .max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
                        let hh = (f64::from(*half_h) * zoom)
                            .max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
                        let cr = (f64::from(*corner_r) * zoom).clamp(0.0, hw.min(hh));
                        let rot = if *rotation_mdeg % 360_000 == 0 {
                            Affine::translate((sx, sy))
                        } else {
                            let rad = -(*rotation_mdeg as f64 / 1000.0).to_radians();
                            Affine::translate((sx, sy)) * Affine::rotate(rad)
                        };
                        ctx.set_transform(rot);
                        if cr <= 0.05 {
                            ctx.fill_rect(&KRect::new(-hw, -hh, hw, hh));
                        } else {
                            pad_shape_path.truncate(0);
                            pad_shape_path.extend(
                                RoundedRect::new(-hw, -hh, hw, hh, cr).path_elements(0.1),
                            );
                            ctx.fill_path(&pad_shape_path);
                        }
                    }
                    VelloPadGeom::Polygons(paths) => {
                        ctx.set_transform(world_to_screen);
                        ctx.set_fill_rule(Fill::EvenOdd);
                        for path in paths {
                            ctx.fill_path(path);
                        }
                    }
                }
            }

            // Pad drills (`< 0.5 px` culled, never clamped up).
            ctx.set_paint(srgb_rgb(palette::DRILL_RGB));
            for pad in &static_scene.pads {
                let Some(drill) = pad.drill else {
                    continue;
                };
                if !pad.is_visible(&self.visibility) || !pad.aabb.intersects(&visible_aabb) {
                    continue;
                }
                match drill {
                    VelloDrillGeom::Circle { cx, cy, r } => {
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
                    VelloDrillGeom::Oval {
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
                        let hw = (f64::from(half_w) * zoom)
                            .max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
                        let hh = (f64::from(half_h) * zoom)
                            .max(0.5 * f64::from(MIN_COPPER_STROKE_PX));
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
                ctx.set_paint(srgb_rgb(palette::VIA_OUTER_RGB));
                ctx.fill_path(&outer_path);
            }
            if !drill_path.elements().is_empty() {
                ctx.set_paint(srgb_rgb(palette::DRILL_RGB));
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

        buffer.damage_mut().set_rect(board_rect);
        Ok(self.pool.lease(buffer))
    }
}
