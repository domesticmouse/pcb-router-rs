//! PROTOTYPE: Candidate 1 — Purpose-built pure-Rust `64×64`-tile analytic-SDF + even-odd
//! scanline PCB rasterizer (`#![forbid(unsafe_code)]`, `rayon`, `4 KiB` L1 tile `u8` coverage
//! buffer, zero `earcutr`, exact 6-stage `pcb-ui` / ADR-0017 parity).

use std::collections::BTreeMap;
use std::sync::Arc;

use pcb_core::{Board, DrillShape, FilledPolygon, LayerId, LayerSet, PadShape, Point as WorldPoint};
use pcb_trace::FrameSnapshot;
use rayon::prelude::*;
use tgk::{AlphaMode, FrameHandle, FramePool, PixelFormat, PixelRect, PixelSize};

use crate::seam::{
    BoardRenderer, Camera, LayerVisibility, MIN_COPPER_CIRCLE_RADIUS_PX, MIN_COPPER_STROKE_PX,
    MIN_DRILL_RADIUS_PX, MmAabb, RenderError, nm_half_to_mm, nm_len_to_mm, nm_to_rel_mm, palette,
    validate_viewport,
};

const TILE_SIZE: usize = 64;
const TILE_PIXELS: usize = TILE_SIZE * TILE_SIZE; // 4 KiB u8 coverage buffer (L1-resident)
const SUB_SAMPLES: usize = 4; // 4x vertical supersampling + exact horizontal analytic AA
const BAND_SUB_ROWS: usize = TILE_SIZE * SUB_SAMPLES; // 256 sub-scanlines per 64-px tile-row

/// Exact integer `/ 255` for `u32` products `<= 255 * 255`.
#[inline(always)]
fn div255(x: u32) -> u8 {
    ((x + 1 + (x >> 8)) >> 8) as u8
}

/// Premultiplied source-over onto opaque RGBA8 pixel `(dst_r, dst_g, dst_b, 255)`.
#[inline(always)]
fn blend_over_opaque(dst: &mut [u8], rgb: [u8; 3], alpha: u8) {
    if alpha == 0 {
        return;
    }
    if alpha == 255 {
        dst[0] = rgb[0];
        dst[1] = rgb[1];
        dst[2] = rgb[2];
        dst[3] = 255;
        return;
    }
    let a = u32::from(alpha);
    let inv = 255 - a;
    dst[0] = div255(u32::from(rgb[0]) * a + u32::from(dst[0]) * inv);
    dst[1] = div255(u32::from(rgb[1]) * a + u32::from(dst[1]) * inv);
    dst[2] = div255(u32::from(rgb[2]) * a + u32::from(dst[2]) * inv);
    dst[3] = 255;
}

/// Cubic Hermite smoothstep coverage matching GLSL `1.0 - smoothstep(-0.5, 0.5, dist_px)`.
#[inline(always)]
fn sdf_coverage_u8(dist_px: f32) -> u8 {
    if dist_px <= -0.5 {
        255
    } else if dist_px >= 0.5 {
        0
    } else {
        let t = 0.5 - dist_px;
        let cov = t * t * (3.0 - 2.0 * t);
        (cov * 255.0 + 0.5) as u8
    }
}

/// Multi-ring polygon in board-center-relative `f32` mm (`outer` + zero or more `holes`).
#[derive(Clone)]
struct MmPoly {
    rings: Vec<Vec<[f32; 2]>>,
    aabb: MmAabb,
}

impl MmPoly {
    fn from_ring(verts: &[WorldPoint], origin_nm: (i64, i64)) -> Option<Self> {
        if verts.len() < 3 {
            return None;
        }
        let mut ring = Vec::with_capacity(verts.len());
        let mut min_x = f32::INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for &p in verts {
            let x = nm_to_rel_mm(p.x.0, origin_nm.0);
            let y = nm_to_rel_mm(p.y.0, origin_nm.1);
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
            ring.push([x, y]);
        }
        Some(Self {
            rings: vec![ring],
            aabb: MmAabb::new(min_x, min_y, max_x, max_y),
        })
    }

    fn from_filled_polygon(fp: &FilledPolygon, origin_nm: (i64, i64)) -> Option<Self> {
        if fp.outer.vertices.len() < 3 {
            return None;
        }
        let mut rings = Vec::with_capacity(1 + fp.holes.len());
        let mut min_x = f32::INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut max_y = f32::NEG_INFINITY;

        let mut outer = Vec::with_capacity(fp.outer.vertices.len());
        for &p in &fp.outer.vertices {
            let x = nm_to_rel_mm(p.x.0, origin_nm.0);
            let y = nm_to_rel_mm(p.y.0, origin_nm.1);
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
            outer.push([x, y]);
        }
        rings.push(outer);

        for hole in &fp.holes {
            if hole.vertices.len() < 3 {
                continue;
            }
            let mut h = Vec::with_capacity(hole.vertices.len());
            for &p in &hole.vertices {
                h.push([
                    nm_to_rel_mm(p.x.0, origin_nm.0),
                    nm_to_rel_mm(p.y.0, origin_nm.1),
                ]);
            }
            rings.push(h);
        }

        Some(Self {
            rings,
            aabb: MmAabb::new(min_x, min_y, max_x, max_y),
        })
    }
}

/// Precomputed capsule segment in board-center-relative `f32` mm.
#[derive(Copy, Clone)]
struct MmCapsule {
    cx: f32,
    cy: f32,
    dir_x: f32,
    dir_y: f32,
    half_len: f32,
    half_w: f32,
    aabb: MmAabb,
}

impl MmCapsule {
    fn from_endpoints(x0: f32, y0: f32, x1: f32, y1: f32, half_w: f32) -> Self {
        let dx = x1 - x0;
        let dy = y1 - y0;
        let seg_len = (dx * dx + dy * dy).sqrt();
        let (dir_x, dir_y) = if seg_len > 1e-6 {
            (dx / seg_len, dy / seg_len)
        } else {
            (1.0, 0.0)
        };
        let cx = 0.5 * (x0 + x1);
        let cy = 0.5 * (y0 + y1);
        let half_len = 0.5 * seg_len;
        let aabb = MmAabb::new(
            x0.min(x1) - half_w,
            y0.min(y1) - half_w,
            x0.max(x1) + half_w,
            y0.max(y1) + half_w,
        );
        Self {
            cx,
            cy,
            dir_x,
            dir_y,
            half_len,
            half_w,
            aabb,
        }
    }
}

fn push_ring_capsules(ring: &[[f32; 2]], out: &mut Vec<MmCapsule>) {
    if ring.len() < 3 {
        return;
    }
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        out.push(MmCapsule::from_endpoints(a[0], a[1], b[0], b[1], 0.0));
    }
}

#[derive(Clone)]
enum MmPadGeom {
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
        cos_t: f32,
        sin_t: f32,
    },
    Polygons(Vec<MmPoly>),
}

#[derive(Copy, Clone)]
enum MmDrillGeom {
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
        cos_t: f32,
        sin_t: f32,
    },
}

#[derive(Clone)]
struct MmPad {
    geom: MmPadGeom,
    drill: Option<MmDrillGeom>,
    layers: LayerSet,
    color: [u8; 3],
    aabb: MmAabb,
}

impl MmPad {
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
struct MmVia {
    cx: f32,
    cy: f32,
    outer_r: f32,
    drill_r: f32,
}

struct StaticScene {
    origin_nm: (i64, i64),
    layer_order: Vec<LayerId>,
    layer_colors: BTreeMap<LayerId, [u8; 3]>,
    outline_poly: MmPoly,
    outline_strokes: Vec<MmCapsule>,
    cutouts: Vec<MmPoly>,
    cutout_strokes: Vec<MmCapsule>,
    keepouts: Vec<MmPoly>,
    keepout_strokes: Vec<MmCapsule>,
    pads: Vec<MmPad>,
}

impl StaticScene {
    fn from_board(board: &Board) -> Self {
        let center = board.outline.center();
        let origin_nm = (center.x.0, center.y.0);

        let layer_order: Vec<LayerId> = board.layers.iter().rev().map(|l| l.id).collect();
        let mut layer_colors = BTreeMap::new();
        for layer in &board.layers {
            layer_colors.insert(
                layer.id,
                palette::parse_hex_rgb(pcb_core::layer_color(board, layer.id)),
            );
        }

        let outline_poly = board
            .outline_polygon
            .as_ref()
            .and_then(|p| MmPoly::from_ring(&p.vertices, origin_nm))
            .unwrap_or_else(|| {
                let r = board.outline;
                let corners = [
                    WorldPoint::new(r.min.x, r.min.y),
                    WorldPoint::new(r.max.x, r.min.y),
                    WorldPoint::new(r.max.x, r.max.y),
                    WorldPoint::new(r.min.x, r.max.y),
                ];
                MmPoly::from_ring(&corners, origin_nm).expect("4 corners form a valid outline")
            });
        let mut outline_strokes = Vec::new();
        push_ring_capsules(&outline_poly.rings[0], &mut outline_strokes);

        let mut cutouts = Vec::with_capacity(board.cutouts.len());
        let mut cutout_strokes = Vec::new();
        for c in &board.cutouts {
            if let Some(poly) = MmPoly::from_ring(&c.vertices, origin_nm) {
                push_ring_capsules(&poly.rings[0], &mut cutout_strokes);
                cutouts.push(poly);
            }
        }

        let mut keepouts = Vec::with_capacity(board.keepouts.len());
        let mut keepout_strokes = Vec::new();
        for ko in &board.keepouts {
            let poly = ko
                .polygon
                .as_ref()
                .and_then(|p| MmPoly::from_ring(&p.vertices, origin_nm))
                .or_else(|| {
                    let r = ko.rect;
                    let corners = [
                        WorldPoint::new(r.min.x, r.min.y),
                        WorldPoint::new(r.max.x, r.min.y),
                        WorldPoint::new(r.max.x, r.max.y),
                        WorldPoint::new(r.min.x, r.max.y),
                    ];
                    MmPoly::from_ring(&corners, origin_nm)
                });
            if let Some(poly) = poly {
                push_ring_capsules(&poly.rings[0], &mut keepout_strokes);
                keepouts.push(poly);
            }
        }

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
            let (sin_t, cos_t) = if pad.rotation_mdeg % 360_000 == 0 {
                (0.0_f32, 1.0_f32)
            } else {
                let rad = (pad.rotation_mdeg as f64 / 1000.0).to_radians();
                (rad.sin() as f32, rad.cos() as f32)
            };

            let geom = match &pad.shape {
                PadShape::Circle { diameter } => MmPadGeom::Circle {
                    cx,
                    cy,
                    r: nm_half_to_mm(diameter.0),
                },
                PadShape::Rect { width, height } => MmPadGeom::RoundRect {
                    cx,
                    cy,
                    half_w: nm_half_to_mm(width.0),
                    half_h: nm_half_to_mm(height.0),
                    corner_r: 0.0,
                    cos_t,
                    sin_t,
                },
                PadShape::Oval { width, height } => {
                    let half_w = nm_half_to_mm(width.0);
                    let half_h = nm_half_to_mm(height.0);
                    MmPadGeom::RoundRect {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        corner_r: half_w.min(half_h),
                        cos_t,
                        sin_t,
                    }
                }
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius,
                } => {
                    let half_w = nm_half_to_mm(width.0);
                    let half_h = nm_half_to_mm(height.0);
                    MmPadGeom::RoundRect {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        corner_r: nm_len_to_mm(corner_radius.0).clamp(0.0, half_w.min(half_h)),
                        cos_t,
                        sin_t,
                    }
                }
                PadShape::Polygons(_) => {
                    let polys = pad
                        .world_polygons()
                        .into_iter()
                        .flatten()
                        .filter_map(|p| MmPoly::from_ring(&p.vertices, origin_nm))
                        .collect();
                    MmPadGeom::Polygons(polys)
                }
            };

            let drill = pad.drill.and_then(|d| {
                let dcx = nm_to_rel_mm(pad.position.x.0, origin_nm.0);
                let dcy = nm_to_rel_mm(pad.position.y.0, origin_nm.1);
                match d {
                    DrillShape::Circle(diam) if diam.0 > 0 => Some(MmDrillGeom::Circle {
                        cx: dcx,
                        cy: dcy,
                        r: nm_half_to_mm(diam.0),
                    }),
                    DrillShape::Oval { width, height } if width.0 > 0 && height.0 > 0 => {
                        Some(MmDrillGeom::Oval {
                            cx: dcx,
                            cy: dcy,
                            half_w: nm_half_to_mm(width.0),
                            half_h: nm_half_to_mm(height.0),
                            cos_t,
                            sin_t,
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

            pads.push(MmPad {
                geom,
                drill,
                layers: pad.layers.clone(),
                color,
                aabb,
            });
        }

        Self {
            origin_nm,
            layer_order,
            layer_colors,
            outline_poly,
            outline_strokes,
            cutouts,
            cutout_strokes,
            keepouts,
            keepout_strokes,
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

struct DynamicScene {
    tracks_by_layer: BTreeMap<LayerId, Vec<MmCapsule>>,
    vias: Vec<MmVia>,
}

struct CachedPours {
    revision: usize,
    by_layer: BTreeMap<LayerId, Vec<MmPoly>>,
}

/// Active scanline edge clipped to one `64`-row tile-row band (`256` sub-scanlines).
#[derive(Copy, Clone)]
struct BandEdge {
    poly_idx: u32,
    start_sub: u16,
    end_sub: u16,
    x: f32,
    dx_per_sub: f32,
}

/// Screen-space SDF primitive (coordinates local to `board_rect`).
#[derive(Copy, Clone)]
enum ScreenSdf {
    Capsule {
        cx: f32,
        cy: f32,
        dir_x: f32,
        dir_y: f32,
        half_len: f32,
        half_w: f32,
        min_x: u16,
        min_y: u16,
        max_x: u16,
        max_y: u16,
    },
    Circle {
        cx: f32,
        cy: f32,
        r: f32,
        min_x: u16,
        min_y: u16,
        max_x: u16,
        max_y: u16,
    },
    RoundRect {
        cx: f32,
        cy: f32,
        half_w: f32,
        half_h: f32,
        corner_r: f32,
        cos_t: f32,
        sin_t: f32,
        min_x: u16,
        min_y: u16,
        max_x: u16,
        max_y: u16,
    },
}

impl ScreenSdf {
    #[inline]
    fn pixel_bounds(&self) -> (usize, usize, usize, usize) {
        match *self {
            Self::Capsule {
                min_x,
                min_y,
                max_x,
                max_y,
                ..
            }
            | Self::Circle {
                min_x,
                min_y,
                max_x,
                max_y,
                ..
            }
            | Self::RoundRect {
                min_x,
                min_y,
                max_x,
                max_y,
                ..
            } => (
                usize::from(min_x),
                usize::from(min_y),
                usize::from(max_x),
                usize::from(max_y),
            ),
        }
    }

    /// Accumulate analytic SDF coverage (`max`) into a `64×64` tile coverage buffer.
    #[inline]
    fn rasterize_into_tile_cov(
        &self,
        tile_x0: usize,
        tile_y0: usize,
        tile_w: usize,
        tile_h: usize,
        cov_buf: &mut [u8; TILE_PIXELS],
    ) {
        let (bmin_x, bmin_y, bmax_x, bmax_y) = self.pixel_bounds();
        let x0 = bmin_x.max(tile_x0);
        let y0 = bmin_y.max(tile_y0);
        let x1 = bmax_x.min(tile_x0 + tile_w);
        let y1 = bmax_y.min(tile_y0 + tile_h);
        if x0 >= x1 || y0 >= y1 {
            return;
        }

        match *self {
            Self::Capsule {
                cx,
                cy,
                dir_x,
                dir_y,
                half_len,
                half_w,
                ..
            } => {
                // Fast path for horizontal/vertical segments avoids extra FMAs.
                if dir_y == 0.0 {
                    for py in y0..y1 {
                        let dy = ((py as f32 + 0.5) - cy).abs();
                        let row_off = (py - tile_y0) * TILE_SIZE;
                        for px in x0..x1 {
                            let qx = ((px as f32 + 0.5) - cx).abs() - half_len;
                            let dist = if qx <= 0.0 {
                                dy - half_w
                            } else {
                                (qx * qx + dy * dy).sqrt() - half_w
                            };
                            let c = sdf_coverage_u8(dist);
                            let idx = row_off + (px - tile_x0);
                            if c > cov_buf[idx] {
                                cov_buf[idx] = c;
                            }
                        }
                    }
                } else if dir_x == 0.0 {
                    for py in y0..y1 {
                        let qx = ((py as f32 + 0.5) - cy).abs() - half_len;
                        let row_off = (py - tile_y0) * TILE_SIZE;
                        if qx <= 0.0 {
                            for px in x0..x1 {
                                let dist = ((px as f32 + 0.5) - cx).abs() - half_w;
                                let c = sdf_coverage_u8(dist);
                                let idx = row_off + (px - tile_x0);
                                if c > cov_buf[idx] {
                                    cov_buf[idx] = c;
                                }
                            }
                        } else {
                            let qx2 = qx * qx;
                            for px in x0..x1 {
                                let dy = (px as f32 + 0.5) - cx;
                                let dist = (qx2 + dy * dy).sqrt() - half_w;
                                let c = sdf_coverage_u8(dist);
                                let idx = row_off + (px - tile_x0);
                                if c > cov_buf[idx] {
                                    cov_buf[idx] = c;
                                }
                            }
                        }
                    }
                } else {
                    for py in y0..y1 {
                        let dy = (py as f32 + 0.5) - cy;
                        let row_off = (py - tile_y0) * TILE_SIZE;
                        let mut lx = ((x0 as f32 + 0.5) - cx) * dir_x + dy * dir_y;
                        let mut ly = -((x0 as f32 + 0.5) - cx) * dir_y + dy * dir_x;
                        for px in x0..x1 {
                            let qx = lx.abs() - half_len;
                            let dist = if qx <= 0.0 {
                                ly.abs() - half_w
                            } else {
                                (qx * qx + ly * ly).sqrt() - half_w
                            };
                            let c = sdf_coverage_u8(dist);
                            let idx = row_off + (px - tile_x0);
                            if c > cov_buf[idx] {
                                cov_buf[idx] = c;
                            }
                            lx += dir_x;
                            ly -= dir_y;
                        }
                    }
                }
            }
            Self::Circle { cx, cy, r, .. } => {
                let outer_r = r + 0.5;
                let outer_r_sq = outer_r * outer_r;
                let inner_r = (r - 0.5).max(0.0);
                let inner_r_sq = inner_r * inner_r;
                for py in y0..y1 {
                    let dy = (py as f32 + 0.5) - cy;
                    let dy2 = dy * dy;
                    let row_off = (py - tile_y0) * TILE_SIZE;
                    for px in x0..x1 {
                        let dx = (px as f32 + 0.5) - cx;
                        let d2 = dx * dx + dy2;
                        if d2 >= outer_r_sq {
                            continue;
                        }
                        let c = if d2 <= inner_r_sq {
                            255
                        } else {
                            sdf_coverage_u8(d2.sqrt() - r)
                        };
                        let idx = row_off + (px - tile_x0);
                        if c > cov_buf[idx] {
                            cov_buf[idx] = c;
                        }
                    }
                }
            }
            Self::RoundRect {
                cx,
                cy,
                half_w,
                half_h,
                corner_r,
                cos_t,
                sin_t,
                ..
            } => {
                let inner_w = half_w - corner_r;
                let inner_h = half_h - corner_r;
                for py in y0..y1 {
                    let dy = (py as f32 + 0.5) - cy;
                    let row_off = (py - tile_y0) * TILE_SIZE;
                    let dx0 = (x0 as f32 + 0.5) - cx;
                    // Screen +Y is down; inverse rotation from screen offset to pad-local frame.
                    // In world (+Y up), world_offset = (dx, -dy); local = R(-theta) * world_offset:
                    // lx = dx * cos_t + (-dy) * sin_t = dx * cos_t - dy * sin_t
                    // ly = -dx * sin_t + (-dy) * cos_t
                    let mut lx = dx0 * cos_t - dy * sin_t;
                    let mut ly = -dx0 * sin_t - dy * cos_t;
                    for px in x0..x1 {
                        let qx = lx.abs() - inner_w;
                        let qy = ly.abs() - inner_h;
                        let dist = if qx > 0.0 && qy > 0.0 {
                            (qx * qx + qy * qy).sqrt() - corner_r
                        } else {
                            qx.max(qy) - corner_r
                        };
                        let c = sdf_coverage_u8(dist);
                        let idx = row_off + (px - tile_x0);
                        if c > cov_buf[idx] {
                            cov_buf[idx] = c;
                        }
                        lx += cos_t;
                        ly -= sin_t;
                    }
                }
            }
        }
    }

    /// Directly blend an individual SDF primitive (pads, drills, vias, strokes) onto a tile row slice.
    #[inline]
    #[expect(clippy::too_many_arguments)]
    fn blend_direct_into_band(
        &self,
        band_y0: usize,
        band_h: usize,
        board_x0: usize,
        stride: usize,
        band_pixels: &mut [u8],
        rgb: [u8; 3],
        alpha: u8,
    ) {
        let (bmin_x, bmin_y, bmax_x, bmax_y) = self.pixel_bounds();
        let y0 = bmin_y.max(band_y0);
        let y1 = bmax_y.min(band_y0 + band_h);
        if bmin_x >= bmax_x || y0 >= y1 {
            return;
        }
        let x0 = bmin_x;
        let x1 = bmax_x;

        match *self {
            Self::Capsule {
                cx,
                cy,
                dir_x,
                dir_y,
                half_len,
                half_w,
                ..
            } => {
                for py in y0..y1 {
                    let dy = (py as f32 + 0.5) - cy;
                    let row = &mut band_pixels[(py - band_y0) * stride..];
                    let dx0 = (x0 as f32 + 0.5) - cx;
                    let mut lx = dx0 * dir_x + dy * dir_y;
                    let mut ly = -dx0 * dir_y + dy * dir_x;
                    for px in x0..x1 {
                        let qx = lx.abs() - half_len;
                        let dist = if qx <= 0.0 {
                            ly.abs() - half_w
                        } else {
                            (qx * qx + ly * ly).sqrt() - half_w
                        };
                        let c = sdf_coverage_u8(dist);
                        if c > 0 {
                            let eff = if alpha == 255 {
                                c
                            } else {
                                div255(u32::from(alpha) * u32::from(c))
                            };
                            let off = (board_x0 + px) * 4;
                            blend_over_opaque(&mut row[off..off + 4], rgb, eff);
                        }
                        lx += dir_x;
                        ly -= dir_y;
                    }
                }
            }
            Self::Circle { cx, cy, r, .. } => {
                let outer_r = r + 0.5;
                let outer_r_sq = outer_r * outer_r;
                let inner_r = (r - 0.5).max(0.0);
                let inner_r_sq = inner_r * inner_r;
                for py in y0..y1 {
                    let dy = (py as f32 + 0.5) - cy;
                    let dy2 = dy * dy;
                    let row = &mut band_pixels[(py - band_y0) * stride..];
                    for px in x0..x1 {
                        let dx = (px as f32 + 0.5) - cx;
                        let d2 = dx * dx + dy2;
                        if d2 >= outer_r_sq {
                            continue;
                        }
                        let c = if d2 <= inner_r_sq {
                            255
                        } else {
                            sdf_coverage_u8(d2.sqrt() - r)
                        };
                        if c > 0 {
                            let eff = if alpha == 255 {
                                c
                            } else {
                                div255(u32::from(alpha) * u32::from(c))
                            };
                            let off = (board_x0 + px) * 4;
                            blend_over_opaque(&mut row[off..off + 4], rgb, eff);
                        }
                    }
                }
            }
            Self::RoundRect {
                cx,
                cy,
                half_w,
                half_h,
                corner_r,
                cos_t,
                sin_t,
                ..
            } => {
                let inner_w = half_w - corner_r;
                let inner_h = half_h - corner_r;
                for py in y0..y1 {
                    let dy = (py as f32 + 0.5) - cy;
                    let row = &mut band_pixels[(py - band_y0) * stride..];
                    let dx0 = (x0 as f32 + 0.5) - cx;
                    let mut lx = dx0 * cos_t - dy * sin_t;
                    let mut ly = -dx0 * sin_t - dy * cos_t;
                    for px in x0..x1 {
                        let qx = lx.abs() - inner_w;
                        let qy = ly.abs() - inner_h;
                        let dist = if qx > 0.0 && qy > 0.0 {
                            (qx * qx + qy * qy).sqrt() - corner_r
                        } else {
                            qx.max(qy) - corner_r
                        };
                        let c = sdf_coverage_u8(dist);
                        if c > 0 {
                            let eff = if alpha == 255 {
                                c
                            } else {
                                div255(u32::from(alpha) * u32::from(c))
                            };
                            let off = (board_x0 + px) * 4;
                            blend_over_opaque(&mut row[off..off + 4], rgb, eff);
                        }
                        lx += cos_t;
                        ly -= sin_t;
                    }
                }
            }
        }
    }
}

/// Convert a screen-space AABB to clamped pixel integer bounds `[min_x, max_x) × [min_y, max_y)`.
#[inline]
fn clamp_pixel_bounds(
    min_x: f32,
    min_y: f32,
    max_x: f32,
    max_y: f32,
    board_w: usize,
    board_h: usize,
) -> Option<(u16, u16, u16, u16)> {
    if max_x <= 0.0 || max_y <= 0.0 || min_x >= board_w as f32 || min_y >= board_h as f32 {
        return None;
    }
    let ix0 = (min_x.floor().max(0.0) as usize).min(board_w);
    let iy0 = (min_y.floor().max(0.0) as usize).min(board_h);
    let ix1 = (max_x.ceil().max(0.0) as usize).min(board_w);
    let iy1 = (max_y.ceil().max(0.0) as usize).min(board_h);
    if ix0 >= ix1 || iy0 >= iy1 {
        return None;
    }
    Some((ix0 as u16, iy0 as u16, ix1 as u16, iy1 as u16))
}

fn project_capsule(
    c: &MmCapsule,
    pan_x_mm: f32,
    pan_y_mm: f32,
    zoom: f32,
    min_width_px: f32,
    board_w: usize,
    board_h: usize,
) -> Option<ScreenSdf> {
    let cx = (c.cx - pan_x_mm) * zoom;
    let cy = (pan_y_mm - c.cy) * zoom;
    let half_len = c.half_len * zoom;
    let half_w = (c.half_w * zoom).max(0.5 * min_width_px);
    let dir_x = c.dir_x;
    let dir_y = -c.dir_y; // +Y up -> +Y down
    let ext_x = half_len * dir_x.abs() + half_w + 1.0;
    let ext_y = half_len * dir_y.abs() + half_w + 1.0;
    let (min_x, min_y, max_x, max_y) =
        clamp_pixel_bounds(cx - ext_x, cy - ext_y, cx + ext_x, cy + ext_y, board_w, board_h)?;
    Some(ScreenSdf::Capsule {
        cx,
        cy,
        dir_x,
        dir_y,
        half_len,
        half_w,
        min_x,
        min_y,
        max_x,
        max_y,
    })
}

#[expect(clippy::too_many_arguments)]
fn project_circle(
    cx_mm: f32,
    cy_mm: f32,
    r_mm: f32,
    pan_x_mm: f32,
    pan_y_mm: f32,
    zoom: f32,
    min_radius_px: f32,
    cull_below_px: Option<f32>,
    board_w: usize,
    board_h: usize,
) -> Option<ScreenSdf> {
    let raw_r = r_mm * zoom;
    if let Some(cull) = cull_below_px
        && raw_r < cull
    {
        return None;
    }
    let r = raw_r.max(min_radius_px);
    let cx = (cx_mm - pan_x_mm) * zoom;
    let cy = (pan_y_mm - cy_mm) * zoom;
    let ext = r + 1.0;
    let (min_x, min_y, max_x, max_y) =
        clamp_pixel_bounds(cx - ext, cy - ext, cx + ext, cy + ext, board_w, board_h)?;
    Some(ScreenSdf::Circle {
        cx,
        cy,
        r,
        min_x,
        min_y,
        max_x,
        max_y,
    })
}

#[expect(clippy::too_many_arguments)]
fn project_roundrect(
    cx_mm: f32,
    cy_mm: f32,
    half_w_mm: f32,
    half_h_mm: f32,
    corner_r_mm: f32,
    cos_t: f32,
    sin_t: f32,
    pan_x_mm: f32,
    pan_y_mm: f32,
    zoom: f32,
    board_w: usize,
    board_h: usize,
) -> Option<ScreenSdf> {
    let cx = (cx_mm - pan_x_mm) * zoom;
    let cy = (pan_y_mm - cy_mm) * zoom;
    let half_w = (half_w_mm * zoom).max(0.5 * MIN_COPPER_STROKE_PX);
    let half_h = (half_h_mm * zoom).max(0.5 * MIN_COPPER_STROKE_PX);
    let corner_r = (corner_r_mm * zoom).clamp(0.0, half_w.min(half_h));
    let ext_x = half_w * cos_t.abs() + half_h * sin_t.abs() + 1.0;
    let ext_y = half_w * sin_t.abs() + half_h * cos_t.abs() + 1.0;
    let (min_x, min_y, max_x, max_y) =
        clamp_pixel_bounds(cx - ext_x, cy - ext_y, cx + ext_x, cy + ext_y, board_w, board_h)?;
    Some(ScreenSdf::RoundRect {
        cx,
        cy,
        half_w,
        half_h,
        corner_r,
        cos_t,
        sin_t,
        min_x,
        min_y,
        max_x,
        max_y,
    })
}

/// Bin all non-horizontal screen-space edges of `polys` into `64`-row tile-row bands.
#[expect(clippy::too_many_arguments)]
fn bin_polys_to_bands(
    polys: &[MmPoly],
    visible_aabb: &MmAabb,
    pan_x_mm: f32,
    pan_y_mm: f32,
    zoom: f32,
    board_h: usize,
    num_ty: usize,
    band_edges: &mut [Vec<BandEdge>],
) {
    for list in band_edges.iter_mut() {
        list.clear();
    }
    let total_subs = (board_h * SUB_SAMPLES) as i32;
    let sub_scale = SUB_SAMPLES as f32;

    for (poly_idx, poly) in polys.iter().enumerate() {
        if !poly.aabb.intersects(visible_aabb) {
            continue;
        }
        let pid = poly_idx as u32;
        for ring in &poly.rings {
            let n = ring.len();
            if n < 3 {
                continue;
            }
            let mut prev = ring[n - 1];
            let mut px0 = (prev[0] - pan_x_mm) * zoom;
            let mut py0 = (pan_y_mm - prev[1]) * zoom;
            for &cur in ring {
                let px1 = (cur[0] - pan_x_mm) * zoom;
                let py1 = (pan_y_mm - cur[1]) * zoom;

                let (top_x, top_y, bot_x, bot_y) = if py0 < py1 {
                    (px0, py0, px1, py1)
                } else {
                    (px1, py1, px0, py0)
                };

                prev = cur;
                px0 = px1;
                py0 = py1;

                let dy = bot_y - top_y;
                if dy <= 1e-6 || bot_y <= 0.0 || top_y >= board_h as f32 {
                    continue;
                }

                // Sub-scanlines have centers at (s + 0.5) / SUB_SAMPLES.
                let s0 = ((top_y * sub_scale - 0.5).ceil() as i32).max(0);
                let s1 = ((bot_y * sub_scale - 0.5).ceil() as i32).min(total_subs);
                if s0 >= s1 {
                    continue;
                }

                let dx_dy = (bot_x - top_x) / dy;
                let dx_per_sub = dx_dy / sub_scale;

                let band_lo = (s0 as usize) / BAND_SUB_ROWS;
                let band_hi = ((s1 as usize) - 1) / BAND_SUB_ROWS;
                for (band, edges_out) in band_edges
                    .iter_mut()
                    .enumerate()
                    .take(band_hi.min(num_ty - 1) + 1)
                    .skip(band_lo)
                {
                    let b_start = (band * BAND_SUB_ROWS) as i32;
                    let b_end = b_start + BAND_SUB_ROWS as i32;
                    let seg_s0 = s0.max(b_start);
                    let seg_s1 = s1.min(b_end);
                    let y_first = (seg_s0 as f32 + 0.5) / sub_scale;
                    let x_first = top_x + (y_first - top_y) * dx_dy;
                    edges_out.push(BandEdge {
                        poly_idx: pid,
                        start_sub: (seg_s0 - b_start) as u16,
                        end_sub: (seg_s1 - b_start) as u16,
                        x: x_first,
                        dx_per_sub,
                    });
                }
            }
            let _ = prev;
        }
    }
}

/// Reusable per-worker scratch buffers for scanline even-odd rasterization in a `64`-row band.
struct BandScanScratch {
    buckets: Vec<Vec<usize>>,
    active: Vec<BandEdge>,
    xs: Vec<f32>,
    poly_row_cov: Vec<u16>,
    layer_cov: Vec<u8>,
}

impl BandScanScratch {
    fn new(board_w: usize) -> Self {
        Self {
            buckets: vec![Vec::new(); BAND_SUB_ROWS],
            active: Vec::with_capacity(128),
            xs: Vec::with_capacity(128),
            poly_row_cov: vec![0; board_w],
            layer_cov: vec![0; TILE_SIZE * board_w],
        }
    }
}

/// Rasterize all polygons present in `edges` (grouped by `poly_idx` so each polygon uses even-odd
/// fill internally while distinct polygons union cleanly via saturating add), then composite once
/// onto `band_pixels` at `(rgb, alpha)`.
#[expect(clippy::too_many_arguments)]
fn rasterize_band_polygons(
    edges: &[BandEdge],
    band_h: usize,
    board_x0: usize,
    board_w: usize,
    stride: usize,
    band_pixels: &mut [u8],
    rgb: [u8; 3],
    alpha: u8,
    scratch: &mut BandScanScratch,
) {
    if edges.is_empty() || band_h == 0 || board_w == 0 {
        return;
    }
    let layer_len = band_h * board_w;
    if scratch.layer_cov.len() < layer_len {
        scratch.layer_cov.resize(layer_len, 0);
    }
    scratch.layer_cov[..layer_len].fill(0);
    if scratch.poly_row_cov.len() < board_w {
        scratch.poly_row_cov.resize(board_w, 0);
    }

    let sub_limit = band_h * SUB_SAMPLES;
    let board_wf = board_w as f32;

    // Edges arrive grouped contiguously by `poly_idx` (insertion order from `bin_polys_to_bands`).
    let mut start = 0usize;
    while start < edges.len() {
        let pid = edges[start].poly_idx;
        let mut end = start + 1;
        while end < edges.len() && edges[end].poly_idx == pid {
            end += 1;
        }
        let poly_edges = &edges[start..end];
        start = end;

        // Bucket this polygon's edges by starting sub-scanline.
        let mut min_sub = sub_limit;
        let mut max_sub = 0usize;
        for (idx, e) in poly_edges.iter().enumerate() {
            let s0 = usize::from(e.start_sub);
            let s1 = usize::from(e.end_sub).min(sub_limit);
            if s0 < s1 {
                scratch.buckets[s0].push(idx);
                min_sub = min_sub.min(s0);
                max_sub = max_sub.max(s1);
            }
        }
        if min_sub >= max_sub {
            continue;
        }

        scratch.active.clear();
        let row_lo = min_sub / SUB_SAMPLES;
        let row_hi = max_sub.div_ceil(SUB_SAMPLES).min(band_h);

        for local_y in row_lo..row_hi {
            scratch.poly_row_cov[..board_w].fill(0);
            let mut row_min_x = board_w;
            let mut row_max_x = 0usize;

            for sub in 0..SUB_SAMPLES {
                let s = local_y * SUB_SAMPLES + sub;
                if s >= sub_limit {
                    break;
                }
                // Drop expired edges.
                scratch.active.retain(|e| usize::from(e.end_sub) > s);
                // Append edges starting on sub-scanline `s`.
                for &idx in &scratch.buckets[s] {
                    scratch.active.push(poly_edges[idx]);
                }
                scratch.buckets[s].clear();

                if scratch.active.len() < 2 {
                    for e in &mut scratch.active {
                        e.x += e.dx_per_sub;
                    }
                    continue;
                }

                scratch.xs.clear();
                for e in &mut scratch.active {
                    scratch.xs.push(e.x);
                    e.x += e.dx_per_sub;
                }
                scratch.xs.sort_unstable_by(f32::total_cmp);

                let mut i = 0;
                while i + 1 < scratch.xs.len() {
                    let x0 = scratch.xs[i].clamp(0.0, board_wf);
                    let x1 = scratch.xs[i + 1].clamp(0.0, board_wf);
                    i += 2;
                    if x1 <= x0 {
                        continue;
                    }
                    let ix0 = (x0 as usize).min(board_w - 1);
                    let ix1 = (x1 as usize).min(board_w);
                    row_min_x = row_min_x.min(ix0);

                    if ix0 == ix1 {
                        let cov = ((x1 - x0) * 64.0 + 0.5) as u16;
                        scratch.poly_row_cov[ix0] += cov;
                        row_max_x = row_max_x.max(ix0 + 1);
                    } else {
                        let left_cov = (((ix0 + 1) as f32 - x0) * 64.0 + 0.5) as u16;
                        scratch.poly_row_cov[ix0] += left_cov;
                        let full_end = ix1.min(board_w);
                        if ix0 + 1 < full_end {
                            for c in &mut scratch.poly_row_cov[ix0 + 1..full_end] {
                                *c += 64;
                            }
                        }
                        if ix1 < board_w {
                            let right_cov = ((x1 - ix1 as f32) * 64.0 + 0.5) as u16;
                            scratch.poly_row_cov[ix1] += right_cov;
                            row_max_x = row_max_x.max(ix1 + 1);
                        } else {
                            row_max_x = board_w;
                        }
                    }
                }
            }

            if row_min_x < row_max_x {
                let dst_row = &mut scratch.layer_cov[local_y * board_w..];
                for x in row_min_x..row_max_x {
                    let c = scratch.poly_row_cov[x].min(255) as u8;
                    if c > 0 {
                        dst_row[x] = dst_row[x].saturating_add(c);
                    }
                }
            }
        }
        // Drain any remaining buckets in case `max_sub` hit `sub_limit`.
        for b in &mut scratch.buckets[min_sub..max_sub.min(BAND_SUB_ROWS)] {
            b.clear();
        }
    }

    // Composite layer coverage onto band pixels once at uniform `alpha`.
    for local_y in 0..band_h {
        let cov_row = &scratch.layer_cov[local_y * board_w..(local_y + 1) * board_w];
        let pix_row = &mut band_pixels[local_y * stride..];
        for (px, &c) in cov_row.iter().enumerate() {
            if c == 0 {
                continue;
            }
            let eff = if alpha == 255 {
                c
            } else {
                div255(u32::from(alpha) * u32::from(c))
            };
            let off = (board_x0 + px) * 4;
            blend_over_opaque(&mut pix_row[off..off + 4], rgb, eff);
        }
    }
}

/// Per-layer binned tracks ready for `64×64`-tile parallel shading.
struct BinnedTrackLayer {
    color: [u8; 3],
    prims: Vec<ScreenSdf>,
    /// `tiles[ty * num_tx + tx]` holds indices into `prims`.
    tiles: Vec<Vec<u32>>,
}

/// Prepared per-frame binned geometry for Stage 1–6 parallel tile-row shading.
#[derive(Copy, Clone)]
struct BandSdfItem {
    sdf: ScreenSdf,
    color: [u8; 3],
    alpha: u8,
}

/// Candidate 1: Purpose-built `64×64`-tile analytic-SDF + even-odd scanline renderer.
pub struct TileSdfRenderer {
    pool: FramePool,
    static_scene: Option<StaticScene>,
    board_gen: u64,
    dynamic_scene: Option<DynamicScene>,
    cached_pours: Option<(u64, CachedPours)>,
    visibility: LayerVisibility,
    camera: Camera,
}

impl Default for TileSdfRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl TileSdfRenderer {
    pub fn new() -> Self {
        Self {
            pool: FramePool::new(3),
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
        let mut by_layer: BTreeMap<LayerId, Vec<MmPoly>> = BTreeMap::new();
        for zone in &frame.pours {
            let entry = by_layer.entry(zone.layer).or_default();
            for fp in &zone.polygons {
                if let Some(poly) = MmPoly::from_filled_polygon(fp, origin_nm) {
                    entry.push(poly);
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

impl BoardRenderer for TileSdfRenderer {
    fn set_static_board(&mut self, board: Option<Arc<Board>>) {
        self.board_gen = self.board_gen.wrapping_add(1);
        self.static_scene = board.as_deref().map(StaticScene::from_board);
        self.cached_pours = None;
        self.dynamic_scene = None;
    }

    fn set_frame(&mut self, frame: Option<Arc<FrameSnapshot>>) {
        let Some(static_scene) = &self.static_scene else {
            self.dynamic_scene = None;
            return;
        };
        let origin_nm = static_scene.origin_nm;
        let Some(frame) = frame else {
            self.dynamic_scene = None;
            self.cached_pours = None;
            return;
        };

        let mut tracks_by_layer: BTreeMap<LayerId, Vec<MmCapsule>> = BTreeMap::new();
        let mut vias = Vec::new();
        for chunk in frame.locked.iter().chain(frame.nets.iter()) {
            for t in &chunk.tracks {
                let x0 = nm_to_rel_mm(t.start.x.0, origin_nm.0);
                let y0 = nm_to_rel_mm(t.start.y.0, origin_nm.1);
                let x1 = nm_to_rel_mm(t.end.x.0, origin_nm.0);
                let y1 = nm_to_rel_mm(t.end.y.0, origin_nm.1);
                let hw = nm_half_to_mm(t.width.0);
                tracks_by_layer
                    .entry(t.layer)
                    .or_default()
                    .push(MmCapsule::from_endpoints(x0, y0, x1, y1, hw));
            }
            for v in &chunk.vias {
                vias.push(MmVia {
                    cx: nm_to_rel_mm(v.position.x.0, origin_nm.0),
                    cy: nm_to_rel_mm(v.position.y.0, origin_nm.1),
                    outer_r: nm_half_to_mm(v.diameter.0),
                    drill_r: nm_half_to_mm(v.drill.0),
                });
            }
        }
        self.dynamic_scene = Some(DynamicScene {
            tracks_by_layer,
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
        let stride = buffer.stride();

        // Stage 0: Full surface backdrop clear (`#0f172a`, alpha 0xff).
        let backdrop = [
            palette::BACKDROP_RGB[0],
            palette::BACKDROP_RGB[1],
            palette::BACKDROP_RGB[2],
            255u8,
        ];
        buffer
            .pixels_mut()
            .par_chunks_mut(TILE_SIZE * stride)
            .for_each(|chunk| {
                for px in chunk.as_chunks_mut::<4>().0 {
                    px.copy_from_slice(&backdrop);
                }
            });

        if board_rect.is_empty() {
            buffer.damage_mut().set_rect(PixelRect::from_size(surface_size));
            return Ok(self.pool.lease(buffer));
        }
        let Some(static_scene) = &self.static_scene else {
            buffer.damage_mut().set_rect(PixelRect::from_size(surface_size));
            return Ok(self.pool.lease(buffer));
        };

        let board_x0 = board_rect.x as usize;
        let board_y0 = board_rect.y as usize;
        let board_w = board_rect.width as usize;
        let board_h = board_rect.height as usize;

        let (pan_x_mm64, pan_y_mm64, zoom64) = self.camera.rel_mm_transform(static_scene.origin_nm);
        let pan_x_mm = pan_x_mm64 as f32;
        let pan_y_mm = pan_y_mm64 as f32;
        let zoom = zoom64 as f32;
        let visible_aabb =
            self.camera
                .visible_mm_aabb(static_scene.origin_nm, board_w as f64, board_h as f64);

        let num_tx = board_w.div_ceil(TILE_SIZE);
        let num_ty = board_h.div_ceil(TILE_SIZE);
        let num_tiles = num_tx * num_ty;

        // --- Prepare Stage 1 (Substrate, Outline, Cutouts) ---
        let mut substrate_bands: Vec<Vec<BandEdge>> = vec![Vec::new(); num_ty];
        let mut cutout_bands: Vec<Vec<BandEdge>> = vec![Vec::new(); num_ty];
        let mut stage1_strokes: Vec<Vec<BandSdfItem>> = vec![Vec::new(); num_ty];
        if self.visibility.outline {
            bin_polys_to_bands(
                std::slice::from_ref(&static_scene.outline_poly),
                &visible_aabb,
                pan_x_mm,
                pan_y_mm,
                zoom,
                board_h,
                num_ty,
                &mut substrate_bands,
            );
            for s in &static_scene.outline_strokes {
                if let Some(sdf) = project_capsule(
                    s,
                    pan_x_mm,
                    pan_y_mm,
                    zoom,
                    palette::OUTLINE_STROKE_PX,
                    board_w,
                    board_h,
                ) {
                    let (_, y0, _, y1) = sdf.pixel_bounds();
                    for band in &mut stage1_strokes[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)] {
                        band.push(BandSdfItem {
                            sdf,
                            color: palette::OUTLINE_RGB,
                            alpha: 255,
                        });
                    }
                }
            }
            bin_polys_to_bands(
                &static_scene.cutouts,
                &visible_aabb,
                pan_x_mm,
                pan_y_mm,
                zoom,
                board_h,
                num_ty,
                &mut cutout_bands,
            );
            for s in &static_scene.cutout_strokes {
                if let Some(sdf) = project_capsule(
                    s,
                    pan_x_mm,
                    pan_y_mm,
                    zoom,
                    palette::CUTOUT_STROKE_PX,
                    board_w,
                    board_h,
                ) {
                    let (_, y0, _, y1) = sdf.pixel_bounds();
                    for band in &mut stage1_strokes[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)] {
                        band.push(BandSdfItem {
                            sdf,
                            color: palette::OUTLINE_RGB,
                            alpha: 255,
                        });
                    }
                }
            }
        }

        // --- Prepare Stage 2 (Filled Copper Zones, bottom-to-top by layer) ---
        let mut pour_layers: Vec<([u8; 3], Vec<Vec<BandEdge>>)> = Vec::new();
        if self.visibility.pours
            && let Some((_, cached)) = &self.cached_pours
        {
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
                let mut bands: Vec<Vec<BandEdge>> = vec![Vec::new(); num_ty];
                bin_polys_to_bands(
                    polys,
                    &visible_aabb,
                    pan_x_mm,
                    pan_y_mm,
                    zoom,
                    board_h,
                    num_ty,
                    &mut bands,
                );
                pour_layers.push((static_scene.layer_color(layer_id), bands));
            }
        }

        // --- Prepare Stage 3 (Keepouts) ---
        let mut keepout_bands: Vec<Vec<BandEdge>> = vec![Vec::new(); num_ty];
        let mut keepout_stroke_bands: Vec<Vec<BandSdfItem>> = vec![Vec::new(); num_ty];
        if self.visibility.keepouts && !static_scene.keepouts.is_empty() {
            bin_polys_to_bands(
                &static_scene.keepouts,
                &visible_aabb,
                pan_x_mm,
                pan_y_mm,
                zoom,
                board_h,
                num_ty,
                &mut keepout_bands,
            );
            for s in &static_scene.keepout_strokes {
                if let Some(sdf) = project_capsule(
                    s,
                    pan_x_mm,
                    pan_y_mm,
                    zoom,
                    palette::KEEPOUT_STROKE_PX,
                    board_w,
                    board_h,
                ) {
                    let (_, y0, _, y1) = sdf.pixel_bounds();
                    for band in &mut keepout_stroke_bands[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)]
                    {
                        band.push(BandSdfItem {
                            sdf,
                            color: palette::KEEPOUT_STROKE_RGB,
                            alpha: 255,
                        });
                    }
                }
            }
        }

        // --- Prepare Stage 4 (Copper Tracks binned into 64×64 tiles per visible layer) ---
        let mut track_layers: Vec<BinnedTrackLayer> = Vec::new();
        if let Some(dyn_scene) = &self.dynamic_scene {
            for &layer_id in &static_scene.layer_order {
                if !self.visibility.is_layer_visible(layer_id) {
                    continue;
                }
                let Some(tracks) = dyn_scene.tracks_by_layer.get(&layer_id) else {
                    continue;
                };
                if tracks.is_empty() {
                    continue;
                }
                let mut prims = Vec::with_capacity(tracks.len());
                let mut tiles: Vec<Vec<u32>> = vec![Vec::new(); num_tiles];
                for t in tracks {
                    if !t.aabb.intersects(&visible_aabb) {
                        continue;
                    }
                    let Some(sdf) = project_capsule(
                        t,
                        pan_x_mm,
                        pan_y_mm,
                        zoom,
                        MIN_COPPER_STROKE_PX,
                        board_w,
                        board_h,
                    ) else {
                        continue;
                    };
                    let idx = prims.len() as u32;
                    let (x0, y0, x1, y1) = sdf.pixel_bounds();
                    prims.push(sdf);
                    let tx0 = x0 / TILE_SIZE;
                    let tx1 = (x1 - 1) / TILE_SIZE;
                    let ty0 = y0 / TILE_SIZE;
                    let ty1 = (y1 - 1) / TILE_SIZE;
                    for ty in ty0..=ty1 {
                        let row_base = ty * num_tx;
                        for tx in tx0..=tx1 {
                            tiles[row_base + tx].push(idx);
                        }
                    }
                }
                if !prims.is_empty() {
                    track_layers.push(BinnedTrackLayer {
                        color: static_scene.layer_color(layer_id),
                        prims,
                        tiles,
                    });
                }
            }
        }

        // --- Prepare Stage 5 (Pads + native PadShape::Polygons + Pad Drills) ---
        let mut pad_sdf_bands: Vec<Vec<BandSdfItem>> = vec![Vec::new(); num_ty];
        let mut pad_poly_items: Vec<([u8; 3], Vec<Vec<BandEdge>>)> = Vec::new();
        let mut pad_drill_bands: Vec<Vec<BandSdfItem>> = vec![Vec::new(); num_ty];
        if self.visibility.pads {
            // Group PadShape::Polygons by RGB color for exact native even-odd scanline fill.
            let mut poly_pads_by_color: BTreeMap<[u8; 3], Vec<MmPoly>> = BTreeMap::new();
            for pad in &static_scene.pads {
                if !pad.is_visible(&self.visibility) || !pad.aabb.intersects(&visible_aabb) {
                    continue;
                }
                match &pad.geom {
                    MmPadGeom::Circle { cx, cy, r } => {
                        if let Some(sdf) = project_circle(
                            *cx,
                            *cy,
                            *r,
                            pan_x_mm,
                            pan_y_mm,
                            zoom,
                            MIN_COPPER_CIRCLE_RADIUS_PX,
                            None,
                            board_w,
                            board_h,
                        ) {
                            let (_, y0, _, y1) = sdf.pixel_bounds();
                            for band in &mut pad_sdf_bands[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)]
                            {
                                band.push(BandSdfItem {
                                    sdf,
                                    color: pad.color,
                                    alpha: palette::PAD_ALPHA,
                                });
                            }
                        }
                    }
                    MmPadGeom::RoundRect {
                        cx,
                        cy,
                        half_w,
                        half_h,
                        corner_r,
                        cos_t,
                        sin_t,
                    } => {
                        if let Some(sdf) = project_roundrect(
                            *cx,
                            *cy,
                            *half_w,
                            *half_h,
                            *corner_r,
                            *cos_t,
                            *sin_t,
                            pan_x_mm,
                            pan_y_mm,
                            zoom,
                            board_w,
                            board_h,
                        ) {
                            let (_, y0, _, y1) = sdf.pixel_bounds();
                            for band in &mut pad_sdf_bands[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)]
                            {
                                band.push(BandSdfItem {
                                    sdf,
                                    color: pad.color,
                                    alpha: palette::PAD_ALPHA,
                                });
                            }
                        }
                    }
                    MmPadGeom::Polygons(polys) => {
                        poly_pads_by_color
                            .entry(pad.color)
                            .or_default()
                            .extend(polys.iter().cloned());
                    }
                }

                if let Some(drill) = pad.drill {
                    let drill_sdf = match drill {
                        MmDrillGeom::Circle { cx, cy, r } => project_circle(
                            cx,
                            cy,
                            r,
                            pan_x_mm,
                            pan_y_mm,
                            zoom,
                            0.0,
                            Some(MIN_DRILL_RADIUS_PX),
                            board_w,
                            board_h,
                        ),
                        MmDrillGeom::Oval {
                            cx,
                            cy,
                            half_w,
                            half_h,
                            cos_t,
                            sin_t,
                        } => {
                            let min_r_px = half_w.min(half_h) * zoom;
                            if min_r_px < MIN_DRILL_RADIUS_PX {
                                None
                            } else {
                                project_roundrect(
                                    cx,
                                    cy,
                                    half_w,
                                    half_h,
                                    half_w.min(half_h),
                                    cos_t,
                                    sin_t,
                                    pan_x_mm,
                                    pan_y_mm,
                                    zoom,
                                    board_w,
                                    board_h,
                                )
                            }
                        }
                    };
                    if let Some(sdf) = drill_sdf {
                        let (_, y0, _, y1) = sdf.pixel_bounds();
                        for band in &mut pad_drill_bands[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)]
                        {
                            band.push(BandSdfItem {
                                sdf,
                                color: palette::DRILL_RGB,
                                alpha: 255,
                            });
                        }
                    }
                }
            }
            for (color, polys) in poly_pads_by_color {
                let mut bands: Vec<Vec<BandEdge>> = vec![Vec::new(); num_ty];
                bin_polys_to_bands(
                    &polys,
                    &visible_aabb,
                    pan_x_mm,
                    pan_y_mm,
                    zoom,
                    board_h,
                    num_ty,
                    &mut bands,
                );
                pad_poly_items.push((color, bands));
            }
        }

        // --- Prepare Stage 6 (Through-Vias: outer ring then drill) ---
        let mut via_outer_bands: Vec<Vec<BandSdfItem>> = vec![Vec::new(); num_ty];
        let mut via_drill_bands: Vec<Vec<BandSdfItem>> = vec![Vec::new(); num_ty];
        if self.visibility.vias
            && let Some(dyn_scene) = &self.dynamic_scene
        {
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
                if let Some(sdf) = project_circle(
                    v.cx,
                    v.cy,
                    v.outer_r,
                    pan_x_mm,
                    pan_y_mm,
                    zoom,
                    MIN_COPPER_CIRCLE_RADIUS_PX,
                    None,
                    board_w,
                    board_h,
                ) {
                    let (_, y0, _, y1) = sdf.pixel_bounds();
                    for band in &mut via_outer_bands[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)] {
                        band.push(BandSdfItem {
                            sdf,
                            color: palette::VIA_OUTER_RGB,
                            alpha: 255,
                        });
                    }
                }
                if v.drill_r > 0.0
                    && let Some(sdf) = project_circle(
                        v.cx,
                        v.cy,
                        v.drill_r,
                        pan_x_mm,
                        pan_y_mm,
                        zoom,
                        0.0,
                        Some(MIN_DRILL_RADIUS_PX),
                        board_w,
                        board_h,
                    )
                {
                    let (_, y0, _, y1) = sdf.pixel_bounds();
                    for band in &mut via_drill_bands[(y0 / TILE_SIZE)..=((y1 - 1) / TILE_SIZE)] {
                        band.push(BandSdfItem {
                            sdf,
                            color: palette::DRILL_RGB,
                            alpha: 255,
                        });
                    }
                }
            }
        }

        // --- Parallel 64-row Tile-Row Band Shading (zero unsafe, L1 4 KiB tile coverage buffer) ---
        let board_byte_start = board_y0 * stride;
        let board_byte_end = (board_y0 + board_h) * stride;
        let board_slice = &mut buffer.pixels_mut()[board_byte_start..board_byte_end];

        board_slice
            .par_chunks_mut(TILE_SIZE * stride)
            .enumerate()
            .for_each_init(
                || (BandScanScratch::new(board_w), [0u8; TILE_PIXELS]),
                |(scan_scratch, tile_cov), (ty, band_pixels)| {
                    let band_y0 = ty * TILE_SIZE;
                    let band_h = (board_h - band_y0).min(TILE_SIZE);

                    // Stage 1: Substrate, Cutouts, Outline & Cutout strokes
                    if self.visibility.outline {
                        rasterize_band_polygons(
                            &substrate_bands[ty],
                            band_h,
                            board_x0,
                            board_w,
                            stride,
                            band_pixels,
                            palette::SUBSTRATE_RGB,
                            255,
                            scan_scratch,
                        );
                        rasterize_band_polygons(
                            &cutout_bands[ty],
                            band_h,
                            board_x0,
                            board_w,
                            stride,
                            band_pixels,
                            palette::BACKDROP_RGB,
                            255,
                            scan_scratch,
                        );
                        for item in &stage1_strokes[ty] {
                            item.sdf.blend_direct_into_band(
                                band_y0,
                                band_h,
                                board_x0,
                                stride,
                                band_pixels,
                                item.color,
                                item.alpha,
                            );
                        }
                    }

                    // Stage 2: Filled Copper Zones (seam-free per-layer opacity 0x40)
                    for (color, bands) in &pour_layers {
                        rasterize_band_polygons(
                            &bands[ty],
                            band_h,
                            board_x0,
                            board_w,
                            stride,
                            band_pixels,
                            *color,
                            palette::POUR_ALPHA,
                            scan_scratch,
                        );
                    }

                    // Stage 3: Keepouts (seam-free fill 0x38 + stroke 1.0 px)
                    if self.visibility.keepouts {
                        rasterize_band_polygons(
                            &keepout_bands[ty],
                            band_h,
                            board_x0,
                            board_w,
                            stride,
                            band_pixels,
                            palette::KEEPOUT_FILL_RGB,
                            palette::KEEPOUT_FILL_ALPHA,
                            scan_scratch,
                        );
                        for item in &keepout_stroke_bands[ty] {
                            item.sdf.blend_direct_into_band(
                                band_y0,
                                band_h,
                                board_x0,
                                stride,
                                band_pixels,
                                item.color,
                                item.alpha,
                            );
                        }
                    }

                    // Stage 4: Copper Tracks per 64×64 tile using L1-resident 4 KiB `tile_cov`
                    // for seam-free per-layer opacity (`0xe6`).
                    for layer in &track_layers {
                        let row_base = ty * num_tx;
                        for tx in 0..num_tx {
                            let list = &layer.tiles[row_base + tx];
                            if list.is_empty() {
                                continue;
                            }
                            let tile_x0 = tx * TILE_SIZE;
                            let tile_w = (board_w - tile_x0).min(TILE_SIZE);
                            tile_cov.fill(0);
                            for &prim_idx in list {
                                layer.prims[prim_idx as usize].rasterize_into_tile_cov(
                                    tile_x0, band_y0, tile_w, band_h, tile_cov,
                                );
                            }
                            for local_y in 0..band_h {
                                let cov_row =
                                    &tile_cov[local_y * TILE_SIZE..local_y * TILE_SIZE + tile_w];
                                let pix_row = &mut band_pixels[local_y * stride..];
                                for (lx, &c) in cov_row.iter().enumerate() {
                                    if c == 0 {
                                        continue;
                                    }
                                    let eff = div255(u32::from(palette::TRACK_ALPHA) * u32::from(c));
                                    let off = (board_x0 + tile_x0 + lx) * 4;
                                    blend_over_opaque(&mut pix_row[off..off + 4], layer.color, eff);
                                }
                            }
                        }
                    }

                    // Stage 5: Pads (SDF + native PadShape::Polygons) then Pad Drills
                    for item in &pad_sdf_bands[ty] {
                        item.sdf.blend_direct_into_band(
                            band_y0,
                            band_h,
                            board_x0,
                            stride,
                            band_pixels,
                            item.color,
                            item.alpha,
                        );
                    }
                    for (color, bands) in &pad_poly_items {
                        rasterize_band_polygons(
                            &bands[ty],
                            band_h,
                            board_x0,
                            board_w,
                            stride,
                            band_pixels,
                            *color,
                            palette::PAD_ALPHA,
                            scan_scratch,
                        );
                    }
                    for item in &pad_drill_bands[ty] {
                        item.sdf.blend_direct_into_band(
                            band_y0,
                            band_h,
                            board_x0,
                            stride,
                            band_pixels,
                            item.color,
                            item.alpha,
                        );
                    }

                    // Stage 6: Through-Vias (outer rings then drills)
                    for item in &via_outer_bands[ty] {
                        item.sdf.blend_direct_into_band(
                            band_y0,
                            band_h,
                            board_x0,
                            stride,
                            band_pixels,
                            item.color,
                            item.alpha,
                        );
                    }
                    for item in &via_drill_bands[ty] {
                        item.sdf.blend_direct_into_band(
                            band_y0,
                            band_h,
                            board_x0,
                            stride,
                            band_pixels,
                            item.color,
                            item.alpha,
                        );
                    }
                },
            );

        buffer.damage_mut().set_rect(board_rect);
        Ok(self.pool.lease(buffer))
    }
}
