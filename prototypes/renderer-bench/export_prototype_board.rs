//! Throwaway prototype exporter: dumps `combined_unit` geometry to compact JSON + binary
//! for the Canvas 2D vs. WebGL2 browser renderer benchmark (Wayfinder #222).

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::Write as _;
use std::path::Path;

use pcb_core::{LayerSet, PadShape};
use pcb_io::{KicadLoadOptions, load_kicad_pcb_file};
use serde::Serialize;

const LAYER_COLOR_TOP: &str = "#ef4444";
const LAYER_COLOR_BOTTOM: &str = "#3b82f6";
const LAYER_COLOR_INNER: [&str; 4] = ["#eab308", "#a855f7", "#14b8a6", "#ec4899"];
const LAYER_COLOR_UNKNOWN: &str = "#94a3b8";

fn stackup_layer_color(index: usize, count: usize) -> &'static str {
    if count == 0 || index >= count {
        LAYER_COLOR_UNKNOWN
    } else if index == 0 {
        LAYER_COLOR_TOP
    } else if count >= 2 && index == count - 1 {
        LAYER_COLOR_BOTTOM
    } else {
        LAYER_COLOR_INNER[(index - 1) % LAYER_COLOR_INNER.len()]
    }
}

#[derive(Serialize)]
struct RectMm {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
}

#[derive(Serialize)]
struct LayerMeta {
    id: u8,
    name: String,
    color: String,
    stackup_index: usize,
    render_index: usize,
}

#[derive(Serialize)]
struct PadMeta {
    x: f64,
    y: f64,
    shape: &'static str,
    w: f64,
    h: f64,
    cr: f64,
    rot_deg: f64,
    drill: Option<f64>,
    color: String,
    layers: Vec<usize>, // render_index values; empty => All (THT)
    all_layers: bool,
}

#[derive(Serialize)]
#[serde(tag = "kind")]
enum KeepoutMeta {
    #[serde(rename = "rect")]
    Rect {
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
    },
    #[serde(rename = "poly")]
    Poly { pts: Vec<f64> },
}

#[derive(Serialize)]
struct BufferSlice {
    byte_offset: usize,
    count: usize,
}

#[derive(Serialize)]
struct BuffersMeta {
    tracks_f32x6: BufferSlice,
    vias_f32x5: BufferSlice,
    zone_polys_u32x4: BufferSlice,
    zone_rings_u32x4: BufferSlice,
    zone_verts_f32x2: BufferSlice,
}

#[derive(Serialize)]
struct PolyStat {
    poly_index: usize,
    layer_name: String,
    outer_verts: usize,
    hole_count: usize,
    total_verts: usize,
}

#[derive(Serialize)]
struct BoardExportMeta {
    name: String,
    outline: RectMm,
    outline_polygon: Option<Vec<f64>>,
    cutouts: Vec<Vec<f64>>,
    keepouts: Vec<KeepoutMeta>,
    layers: Vec<LayerMeta>,
    pads: Vec<PadMeta>,
    footprints_count: usize,
    tracks_count: usize,
    vias_count: usize,
    zones_count: usize,
    zone_polygons_count: usize,
    zone_vertices_count: usize,
    zone_holes_count: usize,
    top_polygons: Vec<PolyStat>,
    buffers: BuffersMeta,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let pcb_path = Path::new("fixtures/kicad/combined_unit.kicad_pcb");
    let loaded = load_kicad_pcb_file(pcb_path, &KicadLoadOptions::default())?;
    let board = &loaded.board;
    let reference = &loaded.reference;

    let cx_nm = (board.outline.min.x.0 as f64 + board.outline.max.x.0 as f64) * 0.5;
    let cy_nm = (board.outline.min.y.0 as f64 + board.outline.max.y.0 as f64) * 0.5;
    let to_x = |nm: i64| (nm as f64 - cx_nm) * 1e-6;
    let to_y = |nm: i64| (nm as f64 - cy_nm) * 1e-6;
    let to_len = |nm: i64| (nm as f64) * 1e-6;

    // Bottom-to-top render order (matches StaticBoardCache::layer_order)
    let layer_count = board.layers.len();
    let mut layers = Vec::with_capacity(layer_count);
    let mut id_to_render_idx = HashMap::new();
    let mut id_to_color = HashMap::new();
    let mut id_to_name = HashMap::new();

    for (render_idx, (stackup_idx, layer)) in board.layers.iter().enumerate().rev().enumerate() {
        let color = stackup_layer_color(stackup_idx, layer_count).to_string();
        id_to_render_idx.insert(layer.id, render_idx);
        id_to_color.insert(layer.id, color.clone());
        id_to_name.insert(layer.id, layer.name.clone());
        layers.push(LayerMeta {
            id: layer.id.0,
            name: layer.name.clone(),
            color,
            stackup_index: stackup_idx,
            render_index: render_idx,
        });
    }

    let outline = RectMm {
        min_x: to_x(board.outline.min.x.0),
        min_y: to_y(board.outline.min.y.0),
        max_x: to_x(board.outline.max.x.0),
        max_y: to_y(board.outline.max.y.0),
    };

    let outline_polygon = board
        .outline_polygon
        .as_ref()
        .filter(|p| p.vertices.len() >= 3)
        .map(|p| {
            let mut pts = Vec::with_capacity(p.vertices.len() * 2);
            for v in &p.vertices {
                pts.push(to_x(v.x.0));
                pts.push(to_y(v.y.0));
            }
            pts
        });

    let cutouts: Vec<Vec<f64>> = board
        .cutouts
        .iter()
        .filter(|c| c.vertices.len() >= 3)
        .map(|c| {
            let mut pts = Vec::with_capacity(c.vertices.len() * 2);
            for v in &c.vertices {
                pts.push(to_x(v.x.0));
                pts.push(to_y(v.y.0));
            }
            pts
        })
        .collect();

    let keepouts: Vec<KeepoutMeta> = board
        .keepouts
        .iter()
        .map(|ko| {
            if let Some(poly) = &ko.polygon
                && poly.vertices.len() >= 3
            {
                let mut pts = Vec::with_capacity(poly.vertices.len() * 2);
                for v in &poly.vertices {
                    pts.push(to_x(v.x.0));
                    pts.push(to_y(v.y.0));
                }
                KeepoutMeta::Poly { pts }
            } else {
                KeepoutMeta::Rect {
                    min_x: to_x(ko.rect.min.x.0),
                    min_y: to_y(ko.rect.min.y.0),
                    max_x: to_x(ko.rect.max.x.0),
                    max_y: to_y(ko.rect.max.y.0),
                }
            }
        })
        .collect();

    let pads: Vec<PadMeta> = board
        .pads
        .iter()
        .map(|pad| {
            let (color, pad_layers, all_layers) = match &pad.layers {
                LayerSet::Single(l) => (
                    id_to_color
                        .get(l)
                        .cloned()
                        .unwrap_or_else(|| LAYER_COLOR_UNKNOWN.to_string()),
                    id_to_render_idx.get(l).copied().into_iter().collect(),
                    false,
                ),
                LayerSet::Some(ls) => (
                    "#d4a017".to_string(),
                    ls.iter()
                        .filter_map(|l| id_to_render_idx.get(l).copied())
                        .collect(),
                    false,
                ),
                LayerSet::All => ("#d4a017".to_string(), Vec::new(), true),
            };
            let (shape, w, h, cr) = match pad.shape {
                PadShape::Rect { width, height } => {
                    ("rect", to_len(width.0), to_len(height.0), 0.0)
                }
                PadShape::Circle { diameter } => {
                    let d = to_len(diameter.0);
                    ("circle", d, d, d * 0.5)
                }
                PadShape::Oval { width, height } => {
                    let w = to_len(width.0);
                    let h = to_len(height.0);
                    ("oval", w, h, w.min(h) * 0.5)
                }
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius,
                } => (
                    "roundrect",
                    to_len(width.0),
                    to_len(height.0),
                    to_len(corner_radius.0),
                ),
            };
            PadMeta {
                x: to_x(pad.position.x.0),
                y: to_y(pad.position.y.0),
                shape,
                w,
                h,
                cr,
                rot_deg: f64::from(pad.rotation_mdeg) / 1000.0,
                drill: pad.drill.map(|d| to_len(d.0)),
                color,
                layers: pad_layers,
                all_layers,
            }
        })
        .collect();

    // Sort tracks by net_id so timeline scrubbing reveals realistic net-by-net routing progress.
    let mut track_indices: Vec<usize> = (0..reference.tracks.len()).collect();
    track_indices.sort_by_key(|&i| (reference.tracks[i].net.0, i));

    let mut tracks_f32: Vec<f32> = Vec::with_capacity(reference.tracks.len() * 6);
    for &i in &track_indices {
        let t = &reference.tracks[i];
        let layer_idx = id_to_render_idx.get(&t.layer).copied().unwrap_or(0);
        tracks_f32.push(to_x(t.start.x.0) as f32);
        tracks_f32.push(to_y(t.start.y.0) as f32);
        tracks_f32.push(to_x(t.end.x.0) as f32);
        tracks_f32.push(to_y(t.end.y.0) as f32);
        tracks_f32.push(to_len(t.width.0) as f32);
        tracks_f32.push(layer_idx as f32);
    }

    // Sort vias by net_id as well.
    let mut via_indices: Vec<usize> = (0..reference.vias.len()).collect();
    via_indices.sort_by_key(|&i| (reference.vias[i].net.0, i));

    let mut vias_f32: Vec<f32> = Vec::with_capacity(reference.vias.len() * 5);
    for (order, &i) in via_indices.iter().enumerate() {
        let v = &reference.vias[i];
        vias_f32.push(to_x(v.position.x.0) as f32);
        vias_f32.push(to_y(v.position.y.0) as f32);
        vias_f32.push(to_len(v.diameter.0) as f32);
        vias_f32.push(to_len(v.drill.0) as f32);
        vias_f32.push(order as f32);
    }

    // Pack filled zone polygons (outer + holes)
    let mut zone_polys_u32: Vec<u32> = Vec::new();
    let mut zone_rings_u32: Vec<u32> = Vec::new();
    let mut zone_verts_f32: Vec<f32> = Vec::new();
    let mut poly_stats: Vec<PolyStat> = Vec::new();
    let mut total_zone_holes = 0usize;

    for zone in &reference.zones {
        let layer_idx = id_to_render_idx.get(&zone.layer).copied().unwrap_or(0);
        let layer_name = id_to_name
            .get(&zone.layer)
            .cloned()
            .unwrap_or_else(|| format!("L{}", zone.layer.0));

        for fp in &zone.polygons {
            if fp.outer.vertices.len() < 3 {
                continue;
            }
            let poly_idx = (zone_polys_u32.len() / 4) as u32;
            let ring_start = (zone_rings_u32.len() / 4) as u32;
            let mut ring_count = 0u32;
            let mut poly_total_verts = 0u32;

            // Outer ring
            let outer_start = (zone_verts_f32.len() / 2) as u32;
            let outer_count = fp.outer.vertices.len() as u32;
            for pt in &fp.outer.vertices {
                zone_verts_f32.push(to_x(pt.x.0) as f32);
                zone_verts_f32.push(to_y(pt.y.0) as f32);
            }
            zone_rings_u32.extend_from_slice(&[poly_idx, 0, outer_start, outer_count]);
            ring_count += 1;
            poly_total_verts += outer_count;

            // Holes
            let mut valid_holes = 0usize;
            for hole in &fp.holes {
                if hole.vertices.len() < 3 {
                    continue;
                }
                let h_start = (zone_verts_f32.len() / 2) as u32;
                let h_count = hole.vertices.len() as u32;
                for pt in &hole.vertices {
                    zone_verts_f32.push(to_x(pt.x.0) as f32);
                    zone_verts_f32.push(to_y(pt.y.0) as f32);
                }
                zone_rings_u32.extend_from_slice(&[poly_idx, 1, h_start, h_count]);
                ring_count += 1;
                poly_total_verts += h_count;
                valid_holes += 1;
            }
            total_zone_holes += valid_holes;

            zone_polys_u32.extend_from_slice(&[
                layer_idx as u32,
                ring_start,
                ring_count,
                poly_total_verts,
            ]);

            poly_stats.push(PolyStat {
                poly_index: poly_idx as usize,
                layer_name: layer_name.clone(),
                outer_verts: outer_count as usize,
                hole_count: valid_holes,
                total_verts: poly_total_verts as usize,
            });
        }
    }

    poly_stats.sort_by(|a, b| b.total_verts.cmp(&a.total_verts));
    let top_polygons: Vec<PolyStat> = poly_stats.into_iter().take(10).collect();

    // Write binary blob
    let out_dir = Path::new("prototypes/renderer-bench/data");
    fs::create_dir_all(out_dir)?;

    let mut bin_bytes: Vec<u8> = Vec::new();
    let push_f32 = |buf: &mut Vec<u8>, data: &[f32]| -> usize {
        let off = buf.len();
        buf.reserve(data.len() * 4);
        for &v in data {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        off
    };
    let push_u32 = |buf: &mut Vec<u8>, data: &[u32]| -> usize {
        let off = buf.len();
        buf.reserve(data.len() * 4);
        for &v in data {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        off
    };

    let tracks_off = push_f32(&mut bin_bytes, &tracks_f32);
    let vias_off = push_f32(&mut bin_bytes, &vias_f32);
    let zone_polys_off = push_u32(&mut bin_bytes, &zone_polys_u32);
    let zone_rings_off = push_u32(&mut bin_bytes, &zone_rings_u32);
    let zone_verts_off = push_f32(&mut bin_bytes, &zone_verts_f32);

    let bin_path = out_dir.join("combined_unit.bin");
    File::create(&bin_path)?.write_all(&bin_bytes)?;

    let meta = BoardExportMeta {
        name: "combined_unit".to_string(),
        outline,
        outline_polygon,
        cutouts,
        keepouts,
        layers,
        pads,
        footprints_count: loaded.metadata.footprints_count,
        tracks_count: reference.tracks.len(),
        vias_count: reference.vias.len(),
        zones_count: reference.zones.len(),
        zone_polygons_count: zone_polys_u32.len() / 4,
        zone_vertices_count: zone_verts_f32.len() / 2,
        zone_holes_count: total_zone_holes,
        top_polygons,
        buffers: BuffersMeta {
            tracks_f32x6: BufferSlice {
                byte_offset: tracks_off,
                count: reference.tracks.len(),
            },
            vias_f32x5: BufferSlice {
                byte_offset: vias_off,
                count: reference.vias.len(),
            },
            zone_polys_u32x4: BufferSlice {
                byte_offset: zone_polys_off,
                count: zone_polys_u32.len() / 4,
            },
            zone_rings_u32x4: BufferSlice {
                byte_offset: zone_rings_off,
                count: zone_rings_u32.len() / 4,
            },
            zone_verts_f32x2: BufferSlice {
                byte_offset: zone_verts_off,
                count: zone_verts_f32.len() / 2,
            },
        },
    };

    let meta_path = out_dir.join("combined_unit.meta.json");
    let meta_json = serde_json::to_string(&meta)?;
    File::create(&meta_path)?.write_all(meta_json.as_bytes())?;

    println!(
        "Exported combined_unit: {} layers, {} footprints, {} pads, {} tracks, {} vias, {} zones ({} polys, {} verts, {} explicit holes)",
        meta.layers.len(),
        meta.footprints_count,
        meta.pads.len(),
        meta.tracks_count,
        meta.vias_count,
        meta.zones_count,
        meta.zone_polygons_count,
        meta.zone_vertices_count,
        meta.zone_holes_count,
    );
    println!(
        "Files: {} ({} KB), {} ({} KB)",
        meta_path.display(),
        meta_json.len() / 1024,
        bin_path.display(),
        bin_bytes.len() / 1024
    );
    println!("Top 5 polygons by vertex count:");
    for p in meta.top_polygons.iter().take(5) {
        println!(
            "  poly #{}: layer={}, outer={}, holes={}, total={}",
            p.poly_index, p.layer_name, p.outer_verts, p.hole_count, p.total_verts
        );
    }

    Ok(())
}
