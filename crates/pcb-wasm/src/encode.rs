//! Binary geometry encoding and `serde_json` wire metadata serialization for WebGL2.

#![forbid(unsafe_code)]

use std::collections::{BTreeMap, BTreeSet};

use pcb_core::{
    Board, FilledZone, LayerId, LayerRole, LayerSet, Pad, PadShape, Point, Polygon, Rect, Track,
    Via,
};
use pcb_trace::{EventKind, EventMeta, FrameSnapshot, format_phase};
use serde::Serialize;

use crate::triangulate::{
    nm_half_to_mm, nm_len_to_mm, nm_to_rel_mm, triangulate_filled_polygon, triangulate_polygon,
    triangulate_rect,
};

/// Number of `f32` values per universal `32 B` SDF instance.
pub const SDF_INSTANCE_STRIDE: usize = 8;

/// SDF shape discriminant for `CAPSULE` (`[x0, y0, x1, y1, halfW, 0, 0, 0]`).
pub const SDF_TAG_CAPSULE: f32 = 0.0;
/// SDF shape discriminant for `CIRCLE` (`[cx, cy, radius, 0, 0, 0, 1, 0]`).
pub const SDF_TAG_CIRCLE: f32 = 1.0;
/// SDF shape discriminant for `ROUNDRECT` (`[cx, cy, halfW, halfH, cornerR, cosT, 2, sinT]`).
pub const SDF_TAG_ROUNDRECT: f32 = 2.0;

/// Contiguous slice of triangle indices within a shared indexed `POLY` buffer.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct IndexRange {
    /// Start offset in `u32` index elements.
    pub index_offset: u32,
    /// Number of `u32` index elements (multiple of 3).
    pub index_count: u32,
}

/// Contiguous slice of triangle indices associated with a single copper layer.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LayerIndexRange {
    /// Copper layer identifier.
    pub layer_id: u8,
    /// Start offset in `u32` index elements.
    pub index_offset: u32,
    /// Number of `u32` index elements (multiple of 3).
    pub index_count: u32,
}

/// Contiguous slice of `32 B` (`8 × f32`) SDF instances within a shared instanced buffer.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct InstanceRange {
    /// Start offset in SDF instances (multiply by [`SDF_INSTANCE_STRIDE`] for `f32` offset).
    pub offset: u32,
    /// Number of SDF instances.
    pub count: u32,
}

/// Contiguous slice of SDF instances belonging to a single copper layer.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LayerInstanceRange {
    /// Copper layer identifier.
    pub layer_id: u8,
    /// Start offset in SDF instances.
    pub offset: u32,
    /// Number of SDF instances.
    pub count: u32,
}

/// Contiguous slice of SDF instances belonging to a `LayerSet::Some` multi-layer pad bucket.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MultiLayerInstanceRange {
    /// Sorted, deduplicated copper layer identifiers.
    pub layer_ids: Vec<u8>,
    /// Start offset in SDF instances.
    pub offset: u32,
    /// Number of SDF instances.
    pub count: u32,
}

/// Per-[`LayerSet`] instance ranges for pad drill holes (`Pad::drill.is_some()` and `drill > 0`),
/// mirroring copper pad buckets so `webgl2.ts` gates drill visibility identically to `pcb-ui`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PadDrillRanges {
    /// Drill holes for `LayerSet::All` (**Through-Hole Pads (THT)** / **NPTH**).
    pub all: InstanceRange,
    /// Drill holes for `LayerSet::Single(layer)` pads, ordered by stackup layer.
    pub by_layer: Vec<LayerInstanceRange>,
    /// Drill holes for `LayerSet::Some(layers)` multi-layer pads.
    pub multi_layer: Vec<MultiLayerInstanceRange>,
}

/// Copper stackup layer metadata for the frontend sidebar and renderer.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LayerMeta {
    /// Stackup layer identifier (`LayerId.0`).
    pub id: u8,
    /// Human-readable layer name (e.g. `"F.Cu"`).
    pub name: String,
    /// Lowercase layer role string (`"signal"`, `"power"`, `"mixed"`, `"jumper"`).
    pub role: &'static str,
    /// Hex color swatch from `pcb_core::layer_color` (e.g. `"#ef4444"`).
    pub color: &'static str,
}

/// Pure-Rust encoded static board scene ready for WebGL2 upload and `postMessage` transfer.
#[derive(Clone, Debug, PartialEq)]
pub struct StaticBoardData {
    /// Board name from `Board::name`.
    pub board_name: String,
    /// Board-center origin in nanometers `(cx_nm, cy_nm)`.
    pub origin_nm: (i64, i64),
    /// Board axis-aligned outline bounds in nanometers.
    pub outline_nm: Rect,
    /// Copper stackup layers in top-to-bottom order.
    pub layers: Vec<LayerMeta>,
    /// Shared flat `(x, y)` `f32` mm vertices for `substrate`, `cutouts`, and `keepout_fills`.
    pub poly_vertices: Vec<f32>,
    /// Shared `u32` triangle indices for `substrate`, `cutouts`, and `keepout_fills`.
    pub poly_indices: Vec<u32>,
    /// Triangle index range for the **Board Substrate**.
    pub substrate: IndexRange,
    /// Triangle index range for all interior cutouts.
    pub cutouts: IndexRange,
    /// Triangle index range for all **Keepout** fill regions.
    pub keepout_fills: IndexRange,
    /// Shared `8 × f32` SDF instances for strokes, pads, and pad drills.
    pub sdf_instances: Vec<f32>,
    /// Instance range for **Board Outline** perimeter strokes.
    pub outline_strokes: InstanceRange,
    /// Instance range for interior cutout perimeter strokes.
    pub cutout_strokes: InstanceRange,
    /// Instance range for **Keepout** perimeter strokes.
    pub keepout_strokes: InstanceRange,
    /// Per-layer instance ranges for **Surface-Mount Pads (SMD)** (`LayerSet::Single`).
    pub smd_pads_by_layer: Vec<LayerInstanceRange>,
    /// Instance range for **Through-Hole Pads (THT)** / **Non-Plated Through-Holes (NPTH)**
    /// (`LayerSet::All`).
    pub tht_pads: InstanceRange,
    /// Per-layer-set instance ranges for `LayerSet::Some` multi-layer pads.
    pub multi_layer_pads: Vec<MultiLayerInstanceRange>,
    /// Per-[`LayerSet`] instance ranges for pad drill holes (`Pad::drill.is_some()` and `drill > 0`).
    pub pad_drills: PadDrillRanges,
}

/// Tri-state pour mesh payload in a [`DynamicFrameData`].
#[derive(Clone, Debug, PartialEq)]
pub enum PourPayload {
    /// Pours did not change relative to `known_pour_revision`; keep cached GPU pour buffers.
    Unchanged,
    /// Pours are now empty (cleared); drop any cached GPU pour buffers.
    Cleared,
    /// Newly triangulated **Filled Copper Zones** grouped by copper layer.
    Updated {
        /// Flat `(x, y)` `f32` mm vertices.
        vertices: Vec<f32>,
        /// `u32` triangle indices.
        indices: Vec<u32>,
        /// Per-layer triangle index ranges.
        ranges: Vec<LayerIndexRange>,
    },
}

/// Pure-Rust encoded dynamic copper frame ready for WebGL2 upload and `postMessage` transfer.
#[derive(Clone, Debug, PartialEq)]
pub struct DynamicFrameData {
    /// Zero-based timeline frame index.
    pub frame_index: u32,
    /// Monotonic pour revision from [`FrameSnapshot::pour_revision`].
    pub pour_revision: u32,
    /// `8 × f32` `CAPSULE` SDF instances for all tracks, grouped by copper layer.
    pub tracks_buffer: Vec<f32>,
    /// Per-layer instance ranges into `tracks_buffer`.
    pub track_ranges: Vec<LayerInstanceRange>,
    /// `8 × f32` `CIRCLE` SDF instances for all via outer rings followed by via drills.
    pub vias_buffer: Vec<f32>,
    /// Instance range for via outer rings in `vias_buffer`.
    pub via_outer_range: InstanceRange,
    /// Instance range for via drills in `vias_buffer`.
    pub via_drill_range: InstanceRange,
    /// Tri-state **Filled Copper Zone** triangulation payload.
    pub pours: PourPayload,
}

/// Pack a `CAPSULE` (`tag = 0`) SDF instance: `[x0, y0, x1, y1, half_width_mm, 0, 0, 0]`.
#[inline]
pub fn push_capsule(out: &mut Vec<f32>, x0: f32, y0: f32, x1: f32, y1: f32, half_width_mm: f32) {
    out.extend_from_slice(&[x0, y0, x1, y1, half_width_mm, 0.0, SDF_TAG_CAPSULE, 0.0]);
}

/// Pack a `CIRCLE` (`tag = 1`) SDF instance: `[cx, cy, radius_mm, 0, 0, 0, 1, 0]`.
#[inline]
pub fn push_circle(out: &mut Vec<f32>, cx: f32, cy: f32, radius_mm: f32) {
    out.extend_from_slice(&[cx, cy, radius_mm, 0.0, 0.0, 0.0, SDF_TAG_CIRCLE, 0.0]);
}

/// Pack a `ROUNDRECT` (`tag = 2`) SDF instance:
/// `[cx, cy, half_w, half_h, corner_radius_mm, cos_theta, 2, sin_theta]`.
#[inline]
#[expect(
    clippy::too_many_arguments,
    reason = "matches the 8-float WebGL2 ROUNDRECT SDF instance layout directly"
)]
pub fn push_roundrect(
    out: &mut Vec<f32>,
    cx: f32,
    cy: f32,
    half_w: f32,
    half_h: f32,
    corner_radius_mm: f32,
    cos_theta: f32,
    sin_theta: f32,
) {
    out.extend_from_slice(&[
        cx,
        cy,
        half_w,
        half_h,
        corner_radius_mm,
        cos_theta,
        SDF_TAG_ROUNDRECT,
        sin_theta,
    ]);
}

/// Pack a [`Pad`]'s outer copper shape (centered at [`Pad::copper_center`]) into `out`
/// using the universal `8 × f32` SDF layout.
pub fn push_pad_shape(out: &mut Vec<f32>, pad: &Pad, origin_nm: (i64, i64)) {
    let center = pad.copper_center();
    let cx = nm_to_rel_mm(center.x.0, origin_nm.0);
    let cy = nm_to_rel_mm(center.y.0, origin_nm.1);

    match &pad.shape {
        PadShape::Circle { diameter } => {
            push_circle(out, cx, cy, nm_half_to_mm(diameter.0));
        }
        PadShape::Rect { width, height } => {
            let half_w = nm_half_to_mm(width.0);
            let half_h = nm_half_to_mm(height.0);
            let (sin_t, cos_t) = pad_sin_cos(pad.rotation_mdeg);
            push_roundrect(out, cx, cy, half_w, half_h, 0.0, cos_t, sin_t);
        }
        PadShape::Oval { width, height } => {
            let half_w = nm_half_to_mm(width.0);
            let half_h = nm_half_to_mm(height.0);
            let corner_r = half_w.min(half_h);
            let (sin_t, cos_t) = pad_sin_cos(pad.rotation_mdeg);
            push_roundrect(out, cx, cy, half_w, half_h, corner_r, cos_t, sin_t);
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => {
            let half_w = nm_half_to_mm(width.0);
            let half_h = nm_half_to_mm(height.0);
            let corner_r = nm_len_to_mm(corner_radius.0).clamp(0.0, half_w.min(half_h));
            let (sin_t, cos_t) = pad_sin_cos(pad.rotation_mdeg);
            push_roundrect(out, cx, cy, half_w, half_h, corner_r, cos_t, sin_t);
        }
        // Intentional SDF approximation: the WebGL2 SDF instance buffer only supports
        // `CIRCLE`/`CAPSULE`/`ROUNDRECT` tags, so each polygon primitive is packed as its
        // pad-local bounding rectangle rotated by `pad.rotation_mdeg`.
        PadShape::Polygons(polys) => {
            let (sin_t, cos_t) = pad_sin_cos(pad.rotation_mdeg);
            for poly in polys {
                let Some(bb) = poly.bbox() else {
                    continue;
                };
                let world_c = pad.transform_local_point(bb.center());
                let pcx = nm_to_rel_mm(world_c.x.0, origin_nm.0);
                let pcy = nm_to_rel_mm(world_c.y.0, origin_nm.1);
                let half_w = nm_half_to_mm(bb.width().0);
                let half_h = nm_half_to_mm(bb.height().0);
                push_roundrect(out, pcx, pcy, half_w, half_h, 0.0, cos_t, sin_t);
            }
        }
    }
}

#[inline]
fn pad_sin_cos(rotation_mdeg: i32) -> (f32, f32) {
    if rotation_mdeg % 360_000 == 0 {
        return (0.0, 1.0);
    }
    let rad = (rotation_mdeg as f64 / 1000.0).to_radians();
    (rad.sin() as f32, rad.cos() as f32)
}

fn push_ring_strokes(out: &mut Vec<f32>, ring: &[Point], origin_nm: (i64, i64)) {
    if ring.len() < 3 {
        return;
    }
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        push_capsule(
            out,
            nm_to_rel_mm(a.x.0, origin_nm.0),
            nm_to_rel_mm(a.y.0, origin_nm.1),
            nm_to_rel_mm(b.x.0, origin_nm.0),
            nm_to_rel_mm(b.y.0, origin_nm.1),
            0.0,
        );
    }
}

fn rect_corners(r: Rect) -> [Point; 4] {
    [
        Point::new(r.min.x, r.min.y),
        Point::new(r.max.x, r.min.y),
        Point::new(r.max.x, r.max.y),
        Point::new(r.min.x, r.max.y),
    ]
}

fn layer_role_str(role: LayerRole) -> &'static str {
    match role {
        LayerRole::Signal => "signal",
        LayerRole::Power => "power",
        LayerRole::Mixed => "mixed",
        LayerRole::Jumper => "jumper",
    }
}

#[inline]
fn instance_count(buf: &[f32]) -> u32 {
    u32::try_from(buf.len() / SDF_INSTANCE_STRIDE).unwrap_or(u32::MAX)
}

#[inline]
fn index_pos(buf: &[u32]) -> u32 {
    u32::try_from(buf.len()).unwrap_or(u32::MAX)
}

/// Collect stackup layer IDs in order, followed by any extra layer IDs present in `present`.
fn ordered_layer_ids<V>(board: &Board, present: &BTreeMap<LayerId, V>) -> Vec<LayerId> {
    let mut order = Vec::with_capacity(present.len());
    for layer in &board.layers {
        if present.contains_key(&layer.id) {
            order.push(layer.id);
        }
    }
    for &id in present.keys() {
        if !order.contains(&id) {
            order.push(id);
        }
    }
    order
}

fn encode_poly_or_rect(
    polygon: Option<&Polygon>,
    rect: Rect,
    origin_nm: (i64, i64),
    poly_vertices: &mut Vec<f32>,
    poly_indices: &mut Vec<u32>,
    sdf_instances: &mut Vec<f32>,
) {
    if let Some(poly) = polygon.filter(|p| p.vertices.len() >= 3) {
        triangulate_polygon(&poly.vertices, origin_nm, poly_vertices, poly_indices);
        push_ring_strokes(sdf_instances, &poly.vertices, origin_nm);
    } else {
        triangulate_rect(rect, origin_nm, poly_vertices, poly_indices);
        if rect.width().0 > 0 && rect.height().0 > 0 {
            let corners = rect_corners(rect);
            push_ring_strokes(sdf_instances, &corners, origin_nm);
        }
    }
}

/// Encode static board geometry (substrate, cutouts, keepouts, pads, drills, and stackup
/// metadata) in board-center-relative `f32` millimeters.
///
/// Reference **Filled Copper Zones** are intentionally NOT triangulated here so lazy board
/// re-hydration before a routed run never wastes work.
pub fn encode_static_board(board: &Board, origin_nm: (i64, i64)) -> StaticBoardData {
    let mut layers: Vec<LayerMeta> = board
        .layers
        .iter()
        .map(|l| LayerMeta {
            id: l.id.0,
            name: l.name.clone(),
            role: layer_role_str(l.role),
            color: pcb_core::layer_color(board, l.id),
        })
        .collect();

    let known_layers: BTreeSet<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut extra_layers: BTreeSet<LayerId> = BTreeSet::new();
    for pad in &board.pads {
        match &pad.layers {
            LayerSet::Single(layer) => {
                if !known_layers.contains(layer) {
                    extra_layers.insert(*layer);
                }
            }
            LayerSet::Some(ids) => {
                for &id in ids {
                    if !known_layers.contains(&id) {
                        extra_layers.insert(id);
                    }
                }
            }
            LayerSet::All => {}
        }
    }
    for zone in &board.zones {
        if !known_layers.contains(&zone.layer) {
            extra_layers.insert(zone.layer);
        }
    }
    for extra_id in extra_layers {
        layers.push(LayerMeta {
            id: extra_id.0,
            name: format!("Layer {}", extra_id.0),
            role: "signal",
            color: pcb_core::layer_color(board, extra_id),
        });
    }

    let mut poly_vertices = Vec::new();
    let mut poly_indices = Vec::new();
    let mut sdf_instances = Vec::new();

    // 1. Board Substrate & Board Outline strokes
    let substrate_start = index_pos(&poly_indices);
    let outline_stroke_start = instance_count(&sdf_instances);
    encode_poly_or_rect(
        board.outline_polygon.as_ref(),
        board.outline,
        origin_nm,
        &mut poly_vertices,
        &mut poly_indices,
        &mut sdf_instances,
    );
    let substrate = IndexRange {
        index_offset: substrate_start,
        index_count: index_pos(&poly_indices) - substrate_start,
    };
    let outline_strokes = InstanceRange {
        offset: outline_stroke_start,
        count: instance_count(&sdf_instances) - outline_stroke_start,
    };

    // 2. Interior cutouts (fill + strokes)
    let cutout_fill_start = index_pos(&poly_indices);
    let cutout_stroke_start = instance_count(&sdf_instances);
    for cutout in &board.cutouts {
        if cutout.vertices.len() < 3 {
            continue;
        }
        triangulate_polygon(
            &cutout.vertices,
            origin_nm,
            &mut poly_vertices,
            &mut poly_indices,
        );
        push_ring_strokes(&mut sdf_instances, &cutout.vertices, origin_nm);
    }
    let cutouts = IndexRange {
        index_offset: cutout_fill_start,
        index_count: index_pos(&poly_indices) - cutout_fill_start,
    };
    let cutout_strokes = InstanceRange {
        offset: cutout_stroke_start,
        count: instance_count(&sdf_instances) - cutout_stroke_start,
    };

    // 3. Keepouts (fill + strokes, non-layer-bucketed)
    let keepout_fill_start = index_pos(&poly_indices);
    let keepout_stroke_start = instance_count(&sdf_instances);
    for ko in &board.keepouts {
        encode_poly_or_rect(
            ko.polygon.as_ref(),
            ko.rect,
            origin_nm,
            &mut poly_vertices,
            &mut poly_indices,
            &mut sdf_instances,
        );
    }
    let keepout_fills = IndexRange {
        index_offset: keepout_fill_start,
        index_count: index_pos(&poly_indices) - keepout_fill_start,
    };
    let keepout_strokes = InstanceRange {
        offset: keepout_stroke_start,
        count: instance_count(&sdf_instances) - keepout_stroke_start,
    };

    // 4. Pads: bucket into SMD (by layer), THT/NPTH (All), multi-layer (Some), and drills
    // bucketed by the same LayerSet semantics.
    let mut smd_buckets: BTreeMap<LayerId, Vec<&Pad>> = BTreeMap::new();
    let mut tht_list: Vec<&Pad> = Vec::new();
    let mut multi_buckets: BTreeMap<Vec<u8>, Vec<&Pad>> = BTreeMap::new();
    let mut tht_drill_list: Vec<(&Pad, pcb_core::DrillShape)> = Vec::new();
    let mut smd_drill_buckets: BTreeMap<LayerId, Vec<(&Pad, pcb_core::DrillShape)>> =
        BTreeMap::new();
    let mut multi_drill_buckets: BTreeMap<Vec<u8>, Vec<(&Pad, pcb_core::DrillShape)>> =
        BTreeMap::new();

    for pad in &board.pads {
        let positive_drill = pad.drill.filter(|d| d.is_positive());
        match &pad.layers {
            LayerSet::Single(layer) => {
                smd_buckets.entry(*layer).or_default().push(pad);
                if let Some(drill) = positive_drill {
                    smd_drill_buckets
                        .entry(*layer)
                        .or_default()
                        .push((pad, drill));
                }
            }
            LayerSet::All => {
                tht_list.push(pad);
                if let Some(drill) = positive_drill {
                    tht_drill_list.push((pad, drill));
                }
            }
            LayerSet::Some(ids) => {
                let mut key: Vec<u8> = ids.iter().map(|id| id.0).collect();
                key.sort_unstable();
                key.dedup();
                if !key.is_empty() {
                    if let Some(drill) = positive_drill {
                        multi_drill_buckets
                            .entry(key.clone())
                            .or_default()
                            .push((pad, drill));
                    }
                    multi_buckets.entry(key).or_default().push(pad);
                }
            }
        }
    }

    let mut smd_pads_by_layer = Vec::with_capacity(smd_buckets.len());
    for layer_id in ordered_layer_ids(board, &smd_buckets) {
        if let Some(pads) = smd_buckets.get(&layer_id) {
            let start = instance_count(&sdf_instances);
            for pad in pads {
                push_pad_shape(&mut sdf_instances, pad, origin_nm);
            }
            let count = instance_count(&sdf_instances) - start;
            if count > 0 {
                smd_pads_by_layer.push(LayerInstanceRange {
                    layer_id: layer_id.0,
                    offset: start,
                    count,
                });
            }
        }
    }

    let tht_start = instance_count(&sdf_instances);
    for pad in &tht_list {
        push_pad_shape(&mut sdf_instances, pad, origin_nm);
    }
    let tht_pads = InstanceRange {
        offset: tht_start,
        count: instance_count(&sdf_instances) - tht_start,
    };

    let mut multi_layer_pads = Vec::with_capacity(multi_buckets.len());
    for (layer_ids, pads) in multi_buckets {
        let start = instance_count(&sdf_instances);
        for pad in pads {
            push_pad_shape(&mut sdf_instances, pad, origin_nm);
        }
        let count = instance_count(&sdf_instances) - start;
        if count > 0 {
            multi_layer_pads.push(MultiLayerInstanceRange {
                layer_ids,
                offset: start,
                count,
            });
        }
    }

    let push_drill = |out: &mut Vec<f32>, pad: &Pad, drill: pcb_core::DrillShape| {
        let cx = nm_to_rel_mm(pad.position.x.0, origin_nm.0);
        let cy = nm_to_rel_mm(pad.position.y.0, origin_nm.1);
        match drill {
            pcb_core::DrillShape::Circle(d) => {
                push_circle(out, cx, cy, nm_half_to_mm(d.0));
            }
            pcb_core::DrillShape::Oval { width, height } => {
                let half_w = nm_half_to_mm(width.0);
                let half_h = nm_half_to_mm(height.0);
                let corner_r = half_w.min(half_h);
                let (sin_t, cos_t) = pad_sin_cos(pad.rotation_mdeg);
                push_roundrect(out, cx, cy, half_w, half_h, corner_r, cos_t, sin_t);
            }
        }
    };

    let drill_all_start = instance_count(&sdf_instances);
    for (pad, drill) in tht_drill_list {
        push_drill(&mut sdf_instances, pad, drill);
    }
    let pad_drills_all = InstanceRange {
        offset: drill_all_start,
        count: instance_count(&sdf_instances) - drill_all_start,
    };

    let mut pad_drills_by_layer = Vec::with_capacity(smd_drill_buckets.len());
    for layer_id in ordered_layer_ids(board, &smd_drill_buckets) {
        if let Some(drills) = smd_drill_buckets.get(&layer_id) {
            let start = instance_count(&sdf_instances);
            for &(pad, drill) in drills {
                push_drill(&mut sdf_instances, pad, drill);
            }
            let count = instance_count(&sdf_instances) - start;
            if count > 0 {
                pad_drills_by_layer.push(LayerInstanceRange {
                    layer_id: layer_id.0,
                    offset: start,
                    count,
                });
            }
        }
    }

    let mut pad_drills_multi_layer = Vec::with_capacity(multi_drill_buckets.len());
    for (layer_ids, drills) in multi_drill_buckets {
        let start = instance_count(&sdf_instances);
        for (pad, drill) in drills {
            push_drill(&mut sdf_instances, pad, drill);
        }
        let count = instance_count(&sdf_instances) - start;
        if count > 0 {
            pad_drills_multi_layer.push(MultiLayerInstanceRange {
                layer_ids,
                offset: start,
                count,
            });
        }
    }

    let pad_drills = PadDrillRanges {
        all: pad_drills_all,
        by_layer: pad_drills_by_layer,
        multi_layer: pad_drills_multi_layer,
    };

    StaticBoardData {
        board_name: board.name.clone(),
        origin_nm,
        outline_nm: board.outline,
        layers,
        poly_vertices,
        poly_indices,
        substrate,
        cutouts,
        keepout_fills,
        sdf_instances,
        outline_strokes,
        cutout_strokes,
        keepout_strokes,
        smd_pads_by_layer,
        tht_pads,
        multi_layer_pads,
        pad_drills,
    }
}

/// Encode a dynamic [`FrameSnapshot`] (tracks, **Through-Vias**, and on-demand triangulated
/// **Filled Copper Zones**) in board-center-relative `f32` millimeters.
///
/// When `known_pour_revision == Some(snapshot.pour_revision)`, pour triangulation is skipped
/// completely and [`PourPayload::Unchanged`] is returned.
pub fn encode_dynamic_frame(
    board: &Board,
    snapshot: &FrameSnapshot,
    frame_index: u32,
    origin_nm: (i64, i64),
    known_pour_revision: Option<usize>,
) -> DynamicFrameData {
    // 1. Tracks grouped by layer
    let mut tracks_by_layer: BTreeMap<LayerId, Vec<&Track>> = BTreeMap::new();
    let mut all_vias: Vec<&Via> = Vec::new();

    for chunk in snapshot.locked.iter().chain(snapshot.nets.iter()) {
        for track in &chunk.tracks {
            tracks_by_layer.entry(track.layer).or_default().push(track);
        }
        all_vias.extend(chunk.vias.iter());
    }

    let total_tracks: usize = tracks_by_layer.values().map(Vec::len).sum();
    let mut tracks_buffer = Vec::with_capacity(total_tracks * SDF_INSTANCE_STRIDE);
    let mut track_ranges = Vec::with_capacity(tracks_by_layer.len());

    for layer_id in ordered_layer_ids(board, &tracks_by_layer) {
        if let Some(tracks) = tracks_by_layer.get(&layer_id) {
            let start = instance_count(&tracks_buffer);
            for track in tracks {
                push_capsule(
                    &mut tracks_buffer,
                    nm_to_rel_mm(track.start.x.0, origin_nm.0),
                    nm_to_rel_mm(track.start.y.0, origin_nm.1),
                    nm_to_rel_mm(track.end.x.0, origin_nm.0),
                    nm_to_rel_mm(track.end.y.0, origin_nm.1),
                    nm_half_to_mm(track.width.0),
                );
            }
            let count = instance_count(&tracks_buffer) - start;
            if count > 0 {
                track_ranges.push(LayerInstanceRange {
                    layer_id: layer_id.0,
                    offset: start,
                    count,
                });
            }
        }
    }

    // 2. Vias (all outer rings contiguously, followed by all drills contiguously)
    let mut vias_buffer = Vec::with_capacity(all_vias.len() * 2 * SDF_INSTANCE_STRIDE);
    let via_outer_start = instance_count(&vias_buffer);
    for via in &all_vias {
        push_circle(
            &mut vias_buffer,
            nm_to_rel_mm(via.position.x.0, origin_nm.0),
            nm_to_rel_mm(via.position.y.0, origin_nm.1),
            nm_half_to_mm(via.diameter.0),
        );
    }
    let via_outer_range = InstanceRange {
        offset: via_outer_start,
        count: instance_count(&vias_buffer) - via_outer_start,
    };

    let via_drill_start = instance_count(&vias_buffer);
    for via in &all_vias {
        if via.drill.0 > 0 {
            push_circle(
                &mut vias_buffer,
                nm_to_rel_mm(via.position.x.0, origin_nm.0),
                nm_to_rel_mm(via.position.y.0, origin_nm.1),
                nm_half_to_mm(via.drill.0),
            );
        }
    }
    let via_drill_range = InstanceRange {
        offset: via_drill_start,
        count: instance_count(&vias_buffer) - via_drill_start,
    };

    // 3. Pours (tri-state: Unchanged / Cleared / Updated)
    let pours = if known_pour_revision == Some(snapshot.pour_revision) {
        PourPayload::Unchanged
    } else if snapshot.pours.is_empty() {
        PourPayload::Cleared
    } else {
        let mut zones_by_layer: BTreeMap<LayerId, Vec<&FilledZone>> = BTreeMap::new();
        for zone in &snapshot.pours {
            zones_by_layer.entry(zone.layer).or_default().push(zone);
        }

        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        let mut ranges = Vec::with_capacity(zones_by_layer.len());

        for layer_id in ordered_layer_ids(board, &zones_by_layer) {
            if let Some(zones) = zones_by_layer.get(&layer_id) {
                let start = index_pos(&indices);
                for zone in zones {
                    for fp in &zone.polygons {
                        triangulate_filled_polygon(fp, origin_nm, &mut vertices, &mut indices);
                    }
                }
                let count = index_pos(&indices) - start;
                if count > 0 {
                    ranges.push(LayerIndexRange {
                        layer_id: layer_id.0,
                        index_offset: start,
                        index_count: count,
                    });
                }
            }
        }

        PourPayload::Updated {
            vertices,
            indices,
            ranges,
        }
    };

    DynamicFrameData {
        frame_index,
        pour_revision: u32::try_from(snapshot.pour_revision).unwrap_or(u32::MAX),
        tracks_buffer,
        track_ranges,
        vias_buffer,
        via_outer_range,
        via_drill_range,
        pours,
    }
}

/// Return the JSON discriminant string for an [`EventKind`].
pub const fn event_kind_str(kind: EventKind) -> &'static str {
    match kind {
        EventKind::PhaseStarted => "PhaseStarted",
        EventKind::IterationStarted => "IterationStarted",
        EventKind::NetRouted => "NetRouted",
        EventKind::NetRippedUp => "NetRippedUp",
        EventKind::LockedCopperAdded => "LockedCopperAdded",
        EventKind::PoursUpdated => "PoursUpdated",
    }
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct EventMetaDto<'a> {
    index: usize,
    phase: &'static str,
    iteration: Option<u32>,
    kind: &'static str,
    label: &'a str,
}

impl<'a> EventMetaDto<'a> {
    fn new(meta: EventMeta, label: &'a str) -> Self {
        Self {
            index: meta.index,
            phase: format_phase(meta.phase),
            iteration: meta.iteration,
            kind: event_kind_str(meta.kind),
            label,
        }
    }
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ProgressMetaDto<'a> {
    total_events: usize,
    active_phase: &'a str,
    elapsed_ms: f64,
    event_meta: EventMetaDto<'a>,
    evicted_count: usize,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct RunCompleteMetaDto<'a> {
    total_events: usize,
    elapsed_ms: f64,
    event_meta: EventMetaDto<'a>,
    evicted_count: usize,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct RectNmDto {
    min_x: i64,
    min_y: i64,
    max_x: i64,
    max_y: i64,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct StaticBoardMetaDto<'a> {
    board_name: &'a str,
    origin_nm: [i64; 2],
    outline_nm: RectNmDto,
    layers: &'a [LayerMeta],
    substrate: IndexRange,
    cutouts: IndexRange,
    keepout_fills: IndexRange,
    outline_strokes: InstanceRange,
    cutout_strokes: InstanceRange,
    keepout_strokes: InstanceRange,
    smd_pads_by_layer: &'a [LayerInstanceRange],
    tht_pads: InstanceRange,
    multi_layer_pads: &'a [MultiLayerInstanceRange],
    pad_drills: &'a PadDrillRanges,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct DynamicFrameMetaDto<'a> {
    frame_index: u32,
    pour_revision: u32,
    track_ranges: &'a [LayerInstanceRange],
    outer_range: InstanceRange,
    drill_range: InstanceRange,
    pours_changed: bool,
    pour_ranges: Option<&'a [LayerIndexRange]>,
}

fn to_wire_json<T: Serialize>(dto: &T) -> String {
    serde_json::to_string(dto).expect("wire DTO serialization is infallible")
}

/// Serialize [`EventMeta`] as a JSON object (`{ index, phase, iteration, kind, label }`).
pub fn encode_event_meta_json(meta: EventMeta, board: Option<&Board>) -> String {
    let label = meta.format_label(board);
    to_wire_json(&EventMetaDto::new(meta, &label))
}

fn sanitize_elapsed_ms(elapsed_ms: f64) -> f64 {
    if elapsed_ms.is_finite() && elapsed_ms >= 0.0 {
        elapsed_ms
    } else {
        0.0
    }
}

/// Serialize progress callback metadata
/// (`{ totalEvents, activePhase, elapsedMs, eventMeta, evictedCount }`).
pub fn encode_progress_meta_json(
    total_events: usize,
    active_phase: &str,
    elapsed_ms: f64,
    meta: EventMeta,
    board: Option<&Board>,
    evicted_count: usize,
) -> String {
    let label = meta.format_label(board);
    to_wire_json(&ProgressMetaDto {
        total_events,
        active_phase,
        elapsed_ms: sanitize_elapsed_ms(elapsed_ms),
        event_meta: EventMetaDto::new(meta, &label),
        evicted_count,
    })
}

/// Serialize `runComplete` metadata (`{ totalEvents, elapsedMs, eventMeta, evictedCount }`).
pub fn encode_run_complete_meta_json(
    total_events: usize,
    elapsed_ms: f64,
    meta: EventMeta,
    board: Option<&Board>,
    evicted_count: usize,
) -> String {
    let label = meta.format_label(board);
    to_wire_json(&RunCompleteMetaDto {
        total_events,
        elapsed_ms: sanitize_elapsed_ms(elapsed_ms),
        event_meta: EventMetaDto::new(meta, &label),
        evicted_count,
    })
}

impl StaticBoardData {
    /// Serialize static board metadata and buffer range descriptors as JSON.
    pub fn meta_json(&self) -> String {
        to_wire_json(&StaticBoardMetaDto {
            board_name: &self.board_name,
            origin_nm: [self.origin_nm.0, self.origin_nm.1],
            outline_nm: RectNmDto {
                min_x: self.outline_nm.min.x.0,
                min_y: self.outline_nm.min.y.0,
                max_x: self.outline_nm.max.x.0,
                max_y: self.outline_nm.max.y.0,
            },
            layers: &self.layers,
            substrate: self.substrate,
            cutouts: self.cutouts,
            keepout_fills: self.keepout_fills,
            outline_strokes: self.outline_strokes,
            cutout_strokes: self.cutout_strokes,
            keepout_strokes: self.keepout_strokes,
            smd_pads_by_layer: &self.smd_pads_by_layer,
            tht_pads: self.tht_pads,
            multi_layer_pads: &self.multi_layer_pads,
            pad_drills: &self.pad_drills,
        })
    }
}

impl DynamicFrameData {
    /// Serialize dynamic frame metadata and buffer range descriptors as JSON.
    pub fn meta_json(&self) -> String {
        let (pours_changed, pour_ranges) = match &self.pours {
            PourPayload::Unchanged => (false, None),
            PourPayload::Cleared => (true, None),
            PourPayload::Updated { ranges, .. } => (true, Some(ranges.as_slice())),
        };
        to_wire_json(&DynamicFrameMetaDto {
            frame_index: self.frame_index,
            pour_revision: self.pour_revision,
            track_ranges: &self.track_ranges,
            outer_range: self.via_outer_range,
            drill_range: self.via_drill_range,
            pours_changed,
            pour_ranges,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pcb_core::{FilledPolygon, FilledZone, FilledZoneKind, Keepout, NetId, Nm, PadId};
    use pcb_trace::NetCopper;

    use super::*;

    fn assert_f32_near(actual: f32, expected: f32) {
        assert!(
            (actual - expected).abs() < 1e-4,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn json_string_escaping_handles_quotes_backslashes_and_control_chars() {
        let special_name = "quote\"slash\\bs\u{08}ff\u{0C}nl\ncr\rtab\tnul\u{00}us\u{1F}ok";
        let board = Board::builder(special_name, Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(2)
            .build();
        let encoded = encode_static_board(&board, (5_000_000, 5_000_000));
        let parsed: serde_json::Value = serde_json::from_str(&encoded.meta_json()).unwrap();
        assert_eq!(parsed["boardName"], serde_json::json!(special_name));
    }

    #[test]
    fn encode_empty_board_produces_substrate_outline_and_empty_feature_ranges() {
        let board = Board::builder("empty\"board\\1", Rect::from_mm(0.0, 0.0, 20.0, 10.0))
            .layers(2)
            .build();
        let center = board.outline.center();
        let origin = (center.x.0, center.y.0);

        let encoded = encode_static_board(&board, origin);
        assert_eq!(encoded.origin_nm, (10_000_000, 5_000_000));
        assert_eq!(encoded.layers.len(), 2);
        assert_eq!(encoded.layers[0].color, "#ef4444");
        assert_eq!(encoded.layers[1].color, "#3b82f6");
        assert_eq!(
            encoded.substrate,
            IndexRange {
                index_offset: 0,
                index_count: 6
            }
        );
        assert_eq!(encoded.cutouts.index_count, 0);
        assert_eq!(encoded.keepout_fills.index_count, 0);
        assert_eq!(
            encoded.outline_strokes,
            InstanceRange {
                offset: 0,
                count: 4
            }
        );
        assert_eq!(encoded.cutout_strokes.count, 0);
        assert_eq!(encoded.keepout_strokes.count, 0);
        assert!(encoded.smd_pads_by_layer.is_empty());
        assert_eq!(encoded.tht_pads.count, 0);
        assert!(encoded.multi_layer_pads.is_empty());
        assert_eq!(encoded.pad_drills.all.count, 0);
        assert!(encoded.pad_drills.by_layer.is_empty());
        assert!(encoded.pad_drills.multi_layer.is_empty());

        let parsed: serde_json::Value = serde_json::from_str(&encoded.meta_json()).unwrap();
        assert_eq!(
            parsed,
            serde_json::json!({
                "boardName": "empty\"board\\1",
                "originNm": [10_000_000, 5_000_000],
                "outlineNm": {
                    "minX": 0,
                    "minY": 0,
                    "maxX": 20_000_000,
                    "maxY": 10_000_000
                },
                "layers": [
                    { "id": 0, "name": "F.Cu", "role": "signal", "color": "#ef4444" },
                    { "id": 1, "name": "B.Cu", "role": "signal", "color": "#3b82f6" }
                ],
                "substrate": { "indexOffset": 0, "indexCount": 6 },
                "cutouts": { "indexOffset": 6, "indexCount": 0 },
                "keepoutFills": { "indexOffset": 6, "indexCount": 0 },
                "outlineStrokes": { "offset": 0, "count": 4 },
                "cutoutStrokes": { "offset": 4, "count": 0 },
                "keepoutStrokes": { "offset": 4, "count": 0 },
                "smdPadsByLayer": [],
                "thtPads": { "offset": 4, "count": 0 },
                "multiLayerPads": [],
                "padDrills": {
                    "all": { "offset": 4, "count": 0 },
                    "byLayer": [],
                    "multiLayer": []
                }
            })
        );
    }

    #[test]
    fn sdf_packing_places_shape_discriminants_at_index_6() {
        let mut board = Board::builder("sdf_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(4)
            .build();
        let origin = (10_000_000, 10_000_000);

        // SMD Circle on F.Cu
        board.pads.push(Pad {
            id: PadId(0),
            name: "P1".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(12.0, 13.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(2.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(0)),
            net: None,
            drill: None,
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // SMD Rect rotated 90 deg on F.Cu
        board.pads.push(Pad {
            id: PadId(1),
            name: "P2".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(14.0, 10.0),
            copper_offset: Point::default(),
            shape: PadShape::Rect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(2.0),
            },
            rotation_mdeg: 90_000,
            layers: LayerSet::Single(LayerId(0)),
            net: None,
            drill: None,
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // THT Oval with drill
        board.pads.push(Pad {
            id: PadId(2),
            name: "P3".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.0, 10.0),
            copper_offset: Point::default(),
            shape: PadShape::Oval {
                width: Nm::from_mm(3.0),
                height: Nm::from_mm(1.5),
            },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // Multi-layer RoundRect on layers [2, 0] (unsorted input -> sorted [0, 2])
        board.pads.push(Pad {
            id: PadId(3),
            name: "P4".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(8.0, 9.0),
            copper_offset: Point::default(),
            shape: PadShape::RoundRect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(1.0),
                corner_radius: Nm::from_mm(0.25),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Some(vec![LayerId(2), LayerId(0), LayerId(2)]),
            net: None,
            drill: None,
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // Rectangular keepout
        board.keepouts.push(Keepout {
            name: "KO1".into(),
            rect: Rect::from_mm(1.0, 1.0, 5.0, 5.0),
            polygon: None,
            layers: LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions::ALL,
        });

        let encoded = encode_static_board(&board, origin);

        // Outline stroke 0 is a CAPSULE with tag 0 at index 6.
        let outline0 = &encoded.sdf_instances[0..8];
        assert_f32_near(outline0[6], SDF_TAG_CAPSULE);
        assert_f32_near(outline0[4], 0.0);

        // Keepout fill & strokes present.
        assert_eq!(encoded.keepout_fills.index_count, 6);
        assert_eq!(encoded.keepout_strokes.count, 4);

        // SMD pads on layer 0: 2 pads (Circle then rotated Rect).
        assert_eq!(encoded.smd_pads_by_layer.len(), 1);
        assert_eq!(encoded.smd_pads_by_layer[0].layer_id, 0);
        assert_eq!(encoded.smd_pads_by_layer[0].count, 2);
        let smd_base = encoded.smd_pads_by_layer[0].offset as usize * 8;
        // Circle at (+2, +3) with r = 1.0, tag = 1
        assert_f32_near(encoded.sdf_instances[smd_base], 2.0);
        assert_f32_near(encoded.sdf_instances[smd_base + 1], 3.0);
        assert_f32_near(encoded.sdf_instances[smd_base + 2], 1.0);
        assert_f32_near(encoded.sdf_instances[smd_base + 6], SDF_TAG_CIRCLE);

        // Rotated 90 deg Rect at (+4, 0), halfW=2, halfH=1, cornerR=0, cos=0, tag=2, sin=1
        let rect_base = smd_base + 8;
        assert_f32_near(encoded.sdf_instances[rect_base], 4.0);
        assert_f32_near(encoded.sdf_instances[rect_base + 1], 0.0);
        assert_f32_near(encoded.sdf_instances[rect_base + 2], 2.0);
        assert_f32_near(encoded.sdf_instances[rect_base + 3], 1.0);
        assert_f32_near(encoded.sdf_instances[rect_base + 4], 0.0);
        assert_f32_near(encoded.sdf_instances[rect_base + 5], 0.0);
        assert_f32_near(encoded.sdf_instances[rect_base + 6], SDF_TAG_ROUNDRECT);
        assert_f32_near(encoded.sdf_instances[rect_base + 7], 1.0);

        // THT Oval at (0, 0), halfW=1.5, halfH=0.75, cornerR=0.75, cos=1, tag=2, sin=0
        assert_eq!(encoded.tht_pads.count, 1);
        let tht_base = encoded.tht_pads.offset as usize * 8;
        assert_f32_near(encoded.sdf_instances[tht_base + 2], 1.5);
        assert_f32_near(encoded.sdf_instances[tht_base + 3], 0.75);
        assert_f32_near(encoded.sdf_instances[tht_base + 4], 0.75);
        assert_f32_near(encoded.sdf_instances[tht_base + 5], 1.0);
        assert_f32_near(encoded.sdf_instances[tht_base + 6], SDF_TAG_ROUNDRECT);
        assert_f32_near(encoded.sdf_instances[tht_base + 7], 0.0);

        // Multi-layer RoundRect bucketed under sorted deduplicated [0, 2]
        assert_eq!(encoded.multi_layer_pads.len(), 1);
        assert_eq!(encoded.multi_layer_pads[0].layer_ids, vec![0, 2]);
        assert_eq!(encoded.multi_layer_pads[0].count, 1);
        let ml_base = encoded.multi_layer_pads[0].offset as usize * 8;
        assert_f32_near(encoded.sdf_instances[ml_base], -2.0);
        assert_f32_near(encoded.sdf_instances[ml_base + 1], -1.0);
        assert_f32_near(encoded.sdf_instances[ml_base + 4], 0.25);
        assert_f32_near(encoded.sdf_instances[ml_base + 6], SDF_TAG_ROUNDRECT);

        // Pad drill: 1 CIRCLE with r = 0.4 in pad_drills.all (LayerSet::All)
        assert_eq!(encoded.pad_drills.all.count, 1);
        assert!(encoded.pad_drills.by_layer.is_empty());
        assert!(encoded.pad_drills.multi_layer.is_empty());
        let drill_base = encoded.pad_drills.all.offset as usize * 8;
        assert_f32_near(encoded.sdf_instances[drill_base + 2], 0.4);
        assert_f32_near(encoded.sdf_instances[drill_base + 6], SDF_TAG_CIRCLE);
    }

    #[test]
    fn pad_drills_are_bucketed_by_layer_set_all_single_and_some() {
        let mut board = Board::builder("drill_buckets", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(4)
            .build();
        let origin = (10_000_000, 10_000_000);

        // LayerSet::All with drill
        board.pads.push(Pad {
            id: PadId(0),
            name: "THT".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.0, 10.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.6),
            },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // LayerSet::Single(1) with drill
        board.pads.push(Pad {
            id: PadId(1),
            name: "SINGLE_DRILL".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(12.0, 10.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(1)),
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // LayerSet::Some([3, 0, 3]) with drill
        board.pads.push(Pad {
            id: PadId(2),
            name: "MULTI_DRILL".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(14.0, 10.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.8),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Some(vec![LayerId(3), LayerId(0), LayerId(3)]),
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // Zero-diameter drill and empty LayerSet::Some are ignored
        board.pads.push(Pad {
            id: PadId(3),
            name: "ZERO_DRILL".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(16.0, 10.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(0)),
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::ZERO)),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        board.pads.push(Pad {
            id: PadId(4),
            name: "EMPTY_SOME".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(18.0, 10.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Some(Vec::new()),
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.5))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        let encoded = encode_static_board(&board, origin);
        assert_eq!(encoded.pad_drills.all.count, 1);
        assert_eq!(encoded.pad_drills.by_layer.len(), 1);
        assert_eq!(encoded.pad_drills.by_layer[0].layer_id, 1);
        assert_eq!(encoded.pad_drills.by_layer[0].count, 1);
        assert_eq!(encoded.pad_drills.multi_layer.len(), 1);
        assert_eq!(encoded.pad_drills.multi_layer[0].layer_ids, vec![0, 3]);
        assert_eq!(encoded.pad_drills.multi_layer[0].count, 1);

        let all_base = encoded.pad_drills.all.offset as usize * SDF_INSTANCE_STRIDE;
        assert_f32_near(encoded.sdf_instances[all_base + 2], 0.4);
        let single_base = encoded.pad_drills.by_layer[0].offset as usize * SDF_INSTANCE_STRIDE;
        assert_f32_near(encoded.sdf_instances[single_base + 2], 0.3);
        let multi_base = encoded.pad_drills.multi_layer[0].offset as usize * SDF_INSTANCE_STRIDE;
        assert_f32_near(encoded.sdf_instances[multi_base + 2], 0.5);

        let parsed: serde_json::Value = serde_json::from_str(&encoded.meta_json()).unwrap();
        assert_eq!(
            parsed["padDrills"],
            serde_json::json!({
                "all": { "offset": encoded.pad_drills.all.offset, "count": 1 },
                "byLayer": [{ "layerId": 1, "offset": encoded.pad_drills.by_layer[0].offset, "count": 1 }],
                "multiLayer": [{ "layerIds": [0, 3], "offset": encoded.pad_drills.multi_layer[0].offset, "count": 1 }]
            })
        );
    }

    #[test]
    fn extra_layer_ids_outside_board_layers_emit_synthetic_layer_meta() {
        let mut board = Board::builder("extra_layers", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(2)
            .build();
        let origin = (10_000_000, 10_000_000);

        // Extra LayerId(9) on an SMD pad + drill, extra LayerId(5) in LayerSet::Some,
        // and extra LayerId(7) on a zone outline.
        board.pads.push(Pad {
            id: PadId(0),
            name: "EXTRA_SMD".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(5.0, 5.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Single(LayerId(9)),
            net: None,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.4))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        board.pads.push(Pad {
            id: PadId(1),
            name: "EXTRA_SOME".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(8.0, 8.0),
            copper_offset: Point::default(),
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Some(vec![LayerId(0), LayerId(5)]),
            net: None,
            drill: None,
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        board.zones.push(pcb_core::ZoneOutline::new(
            NetId(1),
            LayerId(7),
            Polygon::new(vec![
                Point::mm(1.0, 1.0),
                Point::mm(10.0, 1.0),
                Point::mm(10.0, 10.0),
                Point::mm(1.0, 10.0),
            ]),
            pcb_core::ZoneOutline::DEFAULT_CLEARANCE,
        ));

        let encoded = encode_static_board(&board, origin);
        assert_eq!(encoded.layers.len(), 5);
        assert_eq!(encoded.layers[0].id, 0);
        assert_eq!(encoded.layers[1].id, 1);
        assert_eq!(
            encoded.layers[2],
            LayerMeta {
                id: 5,
                name: "Layer 5".to_string(),
                role: "signal",
                color: pcb_core::LAYER_COLOR_UNKNOWN,
            }
        );
        assert_eq!(
            encoded.layers[3],
            LayerMeta {
                id: 7,
                name: "Layer 7".to_string(),
                role: "signal",
                color: pcb_core::LAYER_COLOR_UNKNOWN,
            }
        );
        assert_eq!(
            encoded.layers[4],
            LayerMeta {
                id: 9,
                name: "Layer 9".to_string(),
                role: "signal",
                color: pcb_core::LAYER_COLOR_UNKNOWN,
            }
        );
        assert_eq!(encoded.smd_pads_by_layer.len(), 1);
        assert_eq!(encoded.smd_pads_by_layer[0].layer_id, 9);
        assert_eq!(encoded.pad_drills.by_layer.len(), 1);
        assert_eq!(encoded.pad_drills.by_layer[0].layer_id, 9);
    }

    #[test]
    fn encode_dynamic_frame_packs_tracks_vias_and_tri_state_pours() {
        let board = Board::builder("dyn", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(2)
            .build();
        let origin = (10_000_000, 10_000_000);

        let copper = Arc::new(NetCopper {
            tracks: vec![
                Track {
                    net: NetId(1),
                    layer: LayerId(1),
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm::from_um(400),
                },
                Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(10.0, 14.0),
                    width: Nm::from_um(200),
                },
            ],
            vias: vec![Via {
                net: NetId(1),
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            }],
        });
        let zone = Arc::new(FilledZone {
            net: NetId(1),
            layer: LayerId(1),
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(10.0, 0.0),
                Point::mm(10.0, 10.0),
                Point::mm(0.0, 10.0),
            ]))],
        });

        let snap = FrameSnapshot {
            nets: vec![copper],
            locked: Vec::new(),
            pours: vec![zone],
            pour_revision: 1,
        };

        // Updated pours (known_pour_revision = None)
        let frame = encode_dynamic_frame(&board, &snap, 0, origin, None);
        assert_eq!(frame.track_ranges.len(), 2);
        assert_eq!(frame.track_ranges[0].layer_id, 0);
        assert_eq!(frame.track_ranges[1].layer_id, 1);
        assert_f32_near(frame.tracks_buffer[4], 0.1); // 200 um / 2 = 0.1 mm
        assert_f32_near(frame.tracks_buffer[6], SDF_TAG_CAPSULE);
        assert_eq!(
            frame.via_outer_range,
            InstanceRange {
                offset: 0,
                count: 1
            }
        );
        assert_eq!(
            frame.via_drill_range,
            InstanceRange {
                offset: 1,
                count: 1
            }
        );
        assert_f32_near(frame.vias_buffer[2], 0.3);
        assert_f32_near(frame.vias_buffer[6], SDF_TAG_CIRCLE);
        assert_f32_near(frame.vias_buffer[8 + 2], 0.15);
        assert_f32_near(frame.vias_buffer[8 + 6], SDF_TAG_CIRCLE);
        assert!(matches!(frame.pours, PourPayload::Updated { .. }));
        let updated_json: serde_json::Value = serde_json::from_str(&frame.meta_json()).unwrap();
        assert_eq!(
            updated_json,
            serde_json::json!({
                "frameIndex": 0,
                "pourRevision": 1,
                "trackRanges": [
                    { "layerId": 0, "offset": 0, "count": 1 },
                    { "layerId": 1, "offset": 1, "count": 1 }
                ],
                "outerRange": { "offset": 0, "count": 1 },
                "drillRange": { "offset": 1, "count": 1 },
                "poursChanged": true,
                "pourRanges": [{ "layerId": 1, "indexOffset": 0, "indexCount": 6 }]
            })
        );

        // Unchanged pours (known_pour_revision = Some(1))
        let unchanged = encode_dynamic_frame(&board, &snap, 1, origin, Some(1));
        assert_eq!(unchanged.pours, PourPayload::Unchanged);
        let unchanged_json: serde_json::Value =
            serde_json::from_str(&unchanged.meta_json()).unwrap();
        assert_eq!(unchanged_json["poursChanged"], serde_json::json!(false));
        assert_eq!(unchanged_json["pourRanges"], serde_json::Value::Null);

        // Cleared pours (empty pours with known_pour_revision = Some(1))
        let empty_snap = FrameSnapshot::default();
        let cleared = encode_dynamic_frame(&board, &empty_snap, 2, origin, Some(1));
        assert_eq!(cleared.pours, PourPayload::Cleared);
        let cleared_json: serde_json::Value = serde_json::from_str(&cleared.meta_json()).unwrap();
        assert_eq!(cleared_json["poursChanged"], serde_json::json!(true));
        assert_eq!(cleared_json["pourRanges"], serde_json::Value::Null);
    }

    #[test]
    fn event_meta_and_run_metadata_json_serialize_cleanly() {
        let mut builder = Board::builder("meta_test", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        builder.add_net("SIG\"1\\A");
        let board = builder.build();
        let net_id = board.nets[0].id;

        let meta = EventMeta {
            index: 4,
            phase: pcb_core::RoutePhase::SignalRouting,
            iteration: Some(2),
            net: Some(net_id),
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::NetRouted,
        };
        let expected_event = serde_json::json!({
            "index": 4,
            "phase": "Signal Routing",
            "iteration": 2,
            "kind": "NetRouted",
            "label": "Signal Routing · Iter 2 · Routed SIG\"1\\A"
        });

        let event_json: serde_json::Value =
            serde_json::from_str(&encode_event_meta_json(meta, Some(&board))).unwrap();
        assert_eq!(event_json, expected_event);

        let progress_json: serde_json::Value = serde_json::from_str(&encode_progress_meta_json(
            5,
            "Signal Routing",
            42.5,
            meta,
            Some(&board),
            1024,
        ))
        .unwrap();
        assert_eq!(
            progress_json,
            serde_json::json!({
                "totalEvents": 5,
                "activePhase": "Signal Routing",
                "elapsedMs": 42.5,
                "eventMeta": expected_event,
                "evictedCount": 1024
            })
        );

        let complete_json: serde_json::Value = serde_json::from_str(
            &encode_run_complete_meta_json(5, f64::NAN, meta, Some(&board), 2048),
        )
        .unwrap();
        assert_eq!(
            complete_json,
            serde_json::json!({
                "totalEvents": 5,
                "elapsedMs": 0.0,
                "eventMeta": expected_event,
                "evictedCount": 2048
            })
        );
    }
}
