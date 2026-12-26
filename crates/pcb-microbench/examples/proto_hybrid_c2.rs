//! THROWAWAY PROTOTYPE for wayfinder ticket #174:
//! "Prototype Hybrid C2 continuous octilinear A* and spatial query on drum_sequencer and combined_unit"
//!
//! Run with:
//!   cargo run --release -p pcb-microbench --example proto_hybrid_c2
//!   cargo run --release -p pcb-microbench --example proto_hybrid_c2 -- drum_sequencer
//!   cargo run --release -p pcb-microbench --example proto_hybrid_c2 -- combined_unit
//!
//! Validates:
//! 1. A* pop count and per-pop `pcb_core::distance` / spatial-query latency vs. `pcb-router-grid`.
//! 2. Peak memory footprint vs. `pcb-router-grid`.
//! 3. Dense 2-layer channel completeness on `drum_sequencer` (and 4-layer `combined_unit`).
//! 4. Coarse 2D spatial bin grid `DynamicSpatialIndex` scaling across bin sizes (2 / 3 / 4 mm).

#![allow(clippy::all)]

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::ops::ControlFlow;
use std::path::Path;
use std::sync::Mutex;
use std::time::Instant;

use pcb_core::distance::{
    point_to_board_margin_nm, point_to_keepout_distance_nm, point_to_pad_distance_nm,
    point_to_segment_distance_nm, segment_to_board_margin_nm, segment_to_keepout_distance_nm,
    segment_to_pad_distance_nm, segment_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedPolygon};
use pcb_core::{
    Board, LayerRole, NetId, Nm, Pad, PadShape, Point, Rect, RouteError, RouteOutput, RouteSeed,
    Router, RoutingSolution, SeededRouter, Segment, Track, Via,
};
use pcb_drc::check_drc;
use pcb_harness::fixtures::load_kicad_fixtures_filtered;
use pcb_pour::PourPipeline;
use pcb_router_grid::{GridConfig, GridRouter};
use rustc_hash::{FxHashMap, FxHashSet};

const SQRT2: f64 = std::f64::consts::SQRT_2;

/// 8 octilinear unit directions (E, NE, N, NW, W, SW, S, SE).
const DIRS8: [(i64, i64); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

#[inline]
fn is_octilinear(a: Point, b: Point) -> bool {
    let dx = b.x.0 - a.x.0;
    let dy = b.y.0 - a.y.0;
    dx == 0 || dy == 0 || dx.abs() == dy.abs()
}

/// Exact octilinear distance in nanometers (admissible heuristic).
#[inline]
fn octilinear_dist_nm(a: Point, b: Point) -> f64 {
    let dx = (b.x.0 - a.x.0).abs() as f64;
    let dy = (b.y.0 - a.y.0).abs() as f64;
    let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
    (hi - lo) + lo * SQRT2
}

/// Canonical 1- or 2-segment exact octilinear doglegs from `a` to `b`.
fn octilinear_doglegs(a: Point, b: Point) -> [Option<Point>; 2] {
    if a == b || is_octilinear(a, b) {
        return [None, None];
    }
    let dx = b.x.0 - a.x.0;
    let dy = b.y.0 - a.y.0;
    let diag = dx.abs().min(dy.abs());
    let sx = dx.signum();
    let sy = dy.signum();
    let mid_diag_first = Point::nm(a.x.0 + sx * diag, a.y.0 + sy * diag);
    let mid_ortho_first = Point::nm(b.x.0 - sx * diag, b.y.0 - sy * diag);
    [Some(mid_diag_first), Some(mid_ortho_first)]
}

/// 8-sided exact integer octilinear envelope:
///   x_min <= x <= x_max
///   y_min <= y <= y_max
///   u_min <= x + y <= u_max
///   v_min <= x - y <= v_max
#[derive(Copy, Clone, Debug)]
struct OctEnvelope {
    x_min: i64,
    x_max: i64,
    y_min: i64,
    y_max: i64,
    u_min: i64,
    u_max: i64,
    v_min: i64,
    v_max: i64,
}

impl OctEnvelope {
    /// Exact support-function 8-sided octilinear envelope of `pad` inflated outward by `inflate_nm`.
    /// Adds +1 nm outward integer snap on all 8 planes so continuous distance >= inflate_nm.
    fn from_pad(pad: &Pad, inflate_nm: i64) -> Self {
        let cx = pad.position.x.0;
        let cy = pad.position.y.0;
        let theta = pad.rotation_rad();
        let cos_t = theta.cos();
        let sin_t = theta.sin();

        let support = |nx: f64, ny: f64| -> f64 {
            // Rotate world normal into pad-local coordinates by -theta
            let lx = (nx * cos_t + ny * sin_t).abs();
            let ly = (-nx * sin_t + ny * cos_t).abs();
            match pad.shape {
                PadShape::Circle { diameter } => diameter.half_f64(),
                PadShape::Rect { width, height } => lx * width.half_f64() + ly * height.half_f64(),
                PadShape::Oval { width, height } => {
                    let w = width.0 as f64;
                    let h = height.0 as f64;
                    let r = w.min(h) * 0.5;
                    let seg_hx = ((w - h).max(0.0)) * 0.5;
                    let seg_hy = ((h - w).max(0.0)) * 0.5;
                    lx * seg_hx + ly * seg_hy + r
                }
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius,
                } => {
                    let r = corner_radius.0 as f64;
                    let ihw = (width.half_f64() - r).max(0.0);
                    let ihh = (height.half_f64() - r).max(0.0);
                    lx * ihw + ly * ihh + r
                }
            }
        };

        let inf = inflate_nm as f64;
        let dx_pos = (support(1.0, 0.0) + inf).ceil() as i64 + 1;
        let dy_pos = (support(0.0, 1.0) + inf).ceil() as i64 + 1;
        // Diagonal unit normals (1/sqrt2, 1/sqrt2) and (1/sqrt2, -1/sqrt2)
        // For u = x + y: max(x + y) = cx + cy + sqrt(2) * (support(1/sqrt2, 1/sqrt2) + inf)
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        let du_pos = (SQRT2 * (support(inv_s2, inv_s2) + inf)).ceil() as i64 + 2;
        let dv_pos = (SQRT2 * (support(inv_s2, -inv_s2) + inf)).ceil() as i64 + 2;

        Self {
            x_min: cx - dx_pos,
            x_max: cx + dx_pos,
            y_min: cy - dy_pos,
            y_max: cy + dy_pos,
            u_min: (cx + cy) - du_pos,
            u_max: (cx + cy) + du_pos,
            v_min: (cx - cy) - dv_pos,
            v_max: (cx - cy) + dv_pos,
        }
    }

    fn from_rect(r: Rect, inflate_nm: i64) -> Self {
        let diag_inf = (SQRT2 * inflate_nm as f64).ceil() as i64 + 2;
        let inf = inflate_nm + 1;
        Self {
            x_min: r.min.x.0 - inf,
            x_max: r.max.x.0 + inf,
            y_min: r.min.y.0 - inf,
            y_max: r.max.y.0 + inf,
            u_min: (r.min.x.0 + r.min.y.0) - diag_inf,
            u_max: (r.max.x.0 + r.max.y.0) + diag_inf,
            v_min: (r.min.x.0 - r.max.y.0) - diag_inf,
            v_max: (r.max.x.0 - r.min.y.0) + diag_inf,
        }
    }

    fn from_circle(center: Point, radius_nm: i64, inflate_nm: i64) -> Self {
        let r = radius_nm + inflate_nm + 1;
        let rd = (SQRT2 * (radius_nm + inflate_nm) as f64).ceil() as i64 + 2;
        let cx = center.x.0;
        let cy = center.y.0;
        Self {
            x_min: cx - r,
            x_max: cx + r,
            y_min: cy - r,
            y_max: cy + r,
            u_min: (cx + cy) - rd,
            u_max: (cx + cy) + rd,
            v_min: (cx - cy) - rd,
            v_max: (cx - cy) + rd,
        }
    }

    fn from_segment(seg: Segment, half_w_nm: i64, inflate_nm: i64) -> Self {
        let r = half_w_nm + inflate_nm + 1;
        let rd = (SQRT2 * (half_w_nm + inflate_nm) as f64).ceil() as i64 + 2;
        let ax = seg.start.x.0;
        let ay = seg.start.y.0;
        let bx = seg.end.x.0;
        let by = seg.end.y.0;
        Self {
            x_min: ax.min(bx) - r,
            x_max: ax.max(bx) + r,
            y_min: ay.min(by) - r,
            y_max: ay.max(by) + r,
            u_min: (ax + ay).min(bx + by) - rd,
            u_max: (ax + ay).max(bx + by) + rd,
            v_min: (ax - ay).min(bx - by) - rd,
            v_max: (ax - ay).max(bx - by) + rd,
        }
    }

    /// The 8 CCW octilinear corner vertices (every adjacent pair is strictly octilinear).
    fn corners(&self) -> [Point; 8] {
        [
            Point::nm(
                self.x_max,
                (self.x_max - self.v_max).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                self.x_max,
                (self.u_max - self.x_max).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                (self.u_max - self.y_max).clamp(self.x_min, self.x_max),
                self.y_max,
            ),
            Point::nm(
                (self.y_max + self.v_min).clamp(self.x_min, self.x_max),
                self.y_max,
            ),
            Point::nm(
                self.x_min,
                (self.x_min - self.v_min).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                self.x_min,
                (self.u_min - self.x_min).clamp(self.y_min, self.y_max),
            ),
            Point::nm(
                (self.u_min - self.y_min).clamp(self.x_min, self.x_max),
                self.y_min,
            ),
            Point::nm(
                (self.y_min + self.v_max).clamp(self.x_min, self.x_max),
                self.y_min,
            ),
        ]
    }
}

/// Static immutable board geometry indexed by `pcb_core::spatial::AabbTree`.
struct StaticIndex<'a> {
    board: &'a Board,
    pad_trees: Vec<AabbTree>,
    keepout_trees: Vec<AabbTree>,
    drill_tree: AabbTree,
    locked_tracks: Vec<Track>,
    locked_track_trees: Vec<AabbTree>,
    locked_vias: Vec<Via>,
    locked_via_tree: AabbTree,
    outline_poly: Option<IndexedPolygon<'a>>,
    cutout_polys: Vec<IndexedPolygon<'a>>,
    max_board_clearance_nm: i64,
    max_pad_drill_nm: i64,
    max_locked_track_half_w_nm: i64,
    max_locked_via_radius_nm: i64,
}

impl<'a> StaticIndex<'a> {
    fn build(board: &'a Board, seed: &RouteSeed) -> Self {
        let nl = board.layers.len();
        let mut layer_id_to_idx = FxHashMap::default();
        for (i, l) in board.layers.iter().enumerate() {
            layer_id_to_idx.insert(l.id, i);
        }

        let mut pad_entries = vec![Vec::new(); nl];
        let mut drill_entries = Vec::new();
        let mut max_pad_drill_nm = 0i64;
        for (pi, pad) in board.pads.iter().enumerate() {
            let bbox = pad.bbox();
            for (li, layer) in board.layers.iter().enumerate() {
                if pad.layers.contains(layer.id) {
                    pad_entries[li].push(AabbEntry {
                        bbox,
                        index: pi as u32,
                    });
                }
            }
            if let Some(drill) = pad.drill {
                max_pad_drill_nm = max_pad_drill_nm.max(drill.0);
                drill_entries.push(AabbEntry {
                    bbox: Rect::from_center_size(pad.position, drill, drill),
                    index: pi as u32,
                });
            }
        }
        let pad_trees = pad_entries.into_iter().map(AabbTree::build).collect();
        let drill_tree = AabbTree::build(drill_entries);

        let mut ko_entries = vec![Vec::new(); nl];
        for (ki, ko) in board.keepouts.iter().enumerate() {
            if !ko.restrictions.tracks && !ko.restrictions.vias {
                continue;
            }
            for (li, layer) in board.layers.iter().enumerate() {
                if ko.layers.contains(layer.id) {
                    ko_entries[li].push(AabbEntry {
                        bbox: ko.rect,
                        index: ki as u32,
                    });
                }
            }
        }
        let keepout_trees = ko_entries.into_iter().map(AabbTree::build).collect();

        let locked_tracks = seed.locked_tracks.clone();
        let mut lt_entries = vec![Vec::new(); nl];
        let mut max_locked_track_half_w_nm = 0i64;
        for (ti, t) in locked_tracks.iter().enumerate() {
            max_locked_track_half_w_nm = max_locked_track_half_w_nm.max((t.width.0 + 1) / 2);
            if let Some(&li) = layer_id_to_idx.get(&t.layer) {
                lt_entries[li].push(AabbEntry {
                    bbox: t.segment().bbox(),
                    index: ti as u32,
                });
            }
        }
        let locked_track_trees = lt_entries.into_iter().map(AabbTree::build).collect();

        let locked_vias = seed.locked_vias.clone();
        let mut lv_entries = Vec::with_capacity(locked_vias.len());
        let mut max_locked_via_radius_nm = 0i64;
        for (vi, v) in locked_vias.iter().enumerate() {
            max_locked_via_radius_nm = max_locked_via_radius_nm.max((v.diameter.0 + 1) / 2);
            lv_entries.push(AabbEntry {
                bbox: Rect::from_center_size(v.position, v.diameter, v.diameter),
                index: vi as u32,
            });
        }
        let locked_via_tree = AabbTree::build(lv_entries);

        let mut max_clr = board
            .rules
            .clearance
            .0
            .max(board.rules.effective_min_clearance().0);
        for net in &board.nets {
            if let Some(c) = net.clearance {
                max_clr = max_clr.max(c.0);
            }
        }

        let outline_poly = board.outline_polygon.as_ref().map(IndexedPolygon::new);
        let cutout_polys = board.cutouts.iter().map(IndexedPolygon::new).collect();

        Self {
            board,
            pad_trees,
            keepout_trees,
            drill_tree,
            locked_tracks,
            locked_track_trees,
            locked_vias,
            locked_via_tree,
            outline_poly,
            cutout_polys,
            max_board_clearance_nm: max_clr,
            max_pad_drill_nm,
            max_locked_track_half_w_nm,
            max_locked_via_radius_nm,
        }
    }

    fn heap_bytes(&self) -> usize {
        let mut bytes = 0usize;
        bytes += self
            .pad_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self
            .keepout_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self.drill_tree.heap_bytes();
        bytes += self
            .locked_track_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self.locked_via_tree.heap_bytes();
        bytes += self.locked_tracks.capacity() * std::mem::size_of::<Track>();
        bytes += self.locked_vias.capacity() * std::mem::size_of::<Via>();
        bytes += self
            .outline_poly
            .as_ref()
            .map_or(0, IndexedPolygon::heap_bytes);
        bytes += self
            .cutout_polys
            .iter()
            .map(IndexedPolygon::heap_bytes)
            .sum::<usize>();
        bytes
    }
}

#[derive(Copy, Clone, Debug)]
struct DynTrack {
    seg: Segment,
    bbox: Rect,
    width: Nm,
    layer_idx: u8,
    net: NetId,
    alive: bool,
    history: f64,
}

#[derive(Copy, Clone, Debug)]
struct DynVia {
    pos: Point,
    diameter: Nm,
    drill: Nm,
    net: NetId,
    alive: bool,
    history: f64,
}

/// Coarse 2D spatial bin grid (`DynamicSpatialIndex` from #169).
struct CoarseBinGrid {
    origin_x: i64,
    origin_y: i64,
    bin_size: i64,
    nx: usize,
    ny: usize,
    track_bins: Vec<Vec<u32>>, // len = nl * nx * ny
    via_bins: Vec<Vec<u32>>,   // len = nx * ny
    tracks: Vec<DynTrack>,
    vias: Vec<DynVia>,
    track_stamp: Vec<u32>,
    via_stamp: Vec<u32>,
    cur_stamp: u32,
    max_track_half_w: i64,
    max_via_radius: i64,
}

impl CoarseBinGrid {
    fn new(outline: Rect, nl: usize, bin_size_nm: i64) -> Self {
        let w = (outline.max.x.0 - outline.min.x.0).max(1);
        let h = (outline.max.y.0 - outline.min.y.0).max(1);
        let nx = ((w + bin_size_nm - 1) / bin_size_nm).max(1) as usize;
        let ny = ((h + bin_size_nm - 1) / bin_size_nm).max(1) as usize;
        Self {
            origin_x: outline.min.x.0,
            origin_y: outline.min.y.0,
            bin_size: bin_size_nm,
            nx,
            ny,
            track_bins: vec![Vec::new(); nl * nx * ny],
            via_bins: vec![Vec::new(); nx * ny],
            tracks: Vec::new(),
            vias: Vec::new(),
            track_stamp: Vec::new(),
            via_stamp: Vec::new(),
            cur_stamp: 1,
            max_track_half_w: 0,
            max_via_radius: 0,
        }
    }

    #[inline]
    fn bin_range(&self, r: Rect) -> (usize, usize, usize, usize) {
        let x0 = ((r.min.x.0 - self.origin_x)
            .div_euclid(self.bin_size)
            .clamp(0, (self.nx - 1) as i64)) as usize;
        let x1 = ((r.max.x.0 - self.origin_x)
            .div_euclid(self.bin_size)
            .clamp(0, (self.nx - 1) as i64)) as usize;
        let y0 = ((r.min.y.0 - self.origin_y)
            .div_euclid(self.bin_size)
            .clamp(0, (self.ny - 1) as i64)) as usize;
        let y1 = ((r.max.y.0 - self.origin_y)
            .div_euclid(self.bin_size)
            .clamp(0, (self.ny - 1) as i64)) as usize;
        (x0, x1, y0, y1)
    }

    fn insert_track(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> u32 {
        let id = self.tracks.len() as u32;
        let bbox = seg.bbox();
        self.max_track_half_w = self.max_track_half_w.max((width.0 + 1) / 2);
        self.tracks.push(DynTrack {
            seg,
            bbox,
            width,
            layer_idx,
            net,
            alive: true,
            history: 1.0,
        });
        self.track_stamp.push(0);
        let (x0, x1, y0, y1) = self.bin_range(bbox);
        let layer_off = (layer_idx as usize) * self.nx * self.ny;
        for y in y0..=y1 {
            let row_off = layer_off + y * self.nx;
            for x in x0..=x1 {
                self.track_bins[row_off + x].push(id);
            }
        }
        id
    }

    fn remove_track(&mut self, id: u32) {
        let t = &mut self.tracks[id as usize];
        if !t.alive {
            return;
        }
        t.alive = false;
        let bbox = t.bbox;
        let layer_idx = t.layer_idx as usize;
        let (x0, x1, y0, y1) = self.bin_range(bbox);
        let layer_off = layer_idx * self.nx * self.ny;
        for y in y0..=y1 {
            let row_off = layer_off + y * self.nx;
            for x in x0..=x1 {
                let bin = &mut self.track_bins[row_off + x];
                if let Some(pos) = bin.iter().position(|&v| v == id) {
                    bin.swap_remove(pos);
                }
            }
        }
    }

    fn insert_via(&mut self, pos: Point, diameter: Nm, drill: Nm, net: NetId) -> u32 {
        let id = self.vias.len() as u32;
        let bbox = Rect::from_center_size(pos, diameter, diameter);
        self.max_via_radius = self.max_via_radius.max((diameter.0 + 1) / 2);
        self.vias.push(DynVia {
            pos,
            diameter,
            drill,
            net,
            alive: true,
            history: 1.0,
        });
        self.via_stamp.push(0);
        let (x0, x1, y0, y1) = self.bin_range(bbox);
        for y in y0..=y1 {
            let row_off = y * self.nx;
            for x in x0..=x1 {
                self.via_bins[row_off + x].push(id);
            }
        }
        id
    }

    fn remove_via(&mut self, id: u32) {
        let v = &mut self.vias[id as usize];
        if !v.alive {
            return;
        }
        v.alive = false;
        let bbox = Rect::from_center_size(v.pos, v.diameter, v.diameter);
        let (x0, x1, y0, y1) = self.bin_range(bbox);
        for y in y0..=y1 {
            let row_off = y * self.nx;
            for x in x0..=x1 {
                let bin = &mut self.via_bins[row_off + x];
                if let Some(pos) = bin.iter().position(|&x_id| x_id == id) {
                    bin.swap_remove(pos);
                }
            }
        }
    }

    #[inline]
    fn next_stamp(&mut self) -> u32 {
        self.cur_stamp = self.cur_stamp.wrapping_add(1);
        if self.cur_stamp == 0 {
            self.track_stamp.fill(0);
            self.via_stamp.fill(0);
            self.cur_stamp = 1;
        }
        self.cur_stamp
    }

    fn query_tracks(&mut self, layer_idx: u8, rect: Rect, mut visit: impl FnMut(u32, &DynTrack)) {
        let stamp = self.next_stamp();
        let (x0, x1, y0, y1) = self.bin_range(rect);
        let layer_off = (layer_idx as usize) * self.nx * self.ny;
        for y in y0..=y1 {
            let row_off = layer_off + y * self.nx;
            for x in x0..=x1 {
                let bin = &self.track_bins[row_off + x];
                for &id in bin {
                    let idx = id as usize;
                    if self.track_stamp[idx] == stamp {
                        continue;
                    }
                    self.track_stamp[idx] = stamp;
                    let t = &self.tracks[idx];
                    if t.alive && t.bbox.intersects(rect) {
                        visit(id, t);
                    }
                }
            }
        }
    }

    fn query_vias(&mut self, rect: Rect, mut visit: impl FnMut(u32, &DynVia)) {
        let stamp = self.next_stamp();
        let (x0, x1, y0, y1) = self.bin_range(rect);
        for y in y0..=y1 {
            let row_off = y * self.nx;
            for x in x0..=x1 {
                let bin = &self.via_bins[row_off + x];
                for &id in bin {
                    let idx = id as usize;
                    if self.via_stamp[idx] == stamp {
                        continue;
                    }
                    self.via_stamp[idx] = stamp;
                    let v = &self.vias[idx];
                    if v.alive {
                        let vbb = Rect::from_center_size(v.pos, v.diameter, v.diameter);
                        if vbb.intersects(rect) {
                            visit(id, v);
                        }
                    }
                }
            }
        }
    }

    fn heap_bytes(&self) -> usize {
        let tb: usize = self.track_bins.capacity() * std::mem::size_of::<Vec<u32>>()
            + self
                .track_bins
                .iter()
                .map(|b| b.capacity() * std::mem::size_of::<u32>())
                .sum::<usize>();
        let vb: usize = self.via_bins.capacity() * std::mem::size_of::<Vec<u32>>()
            + self
                .via_bins
                .iter()
                .map(|b| b.capacity() * std::mem::size_of::<u32>())
                .sum::<usize>();
        tb + vb
            + self.tracks.capacity() * std::mem::size_of::<DynTrack>()
            + self.vias.capacity() * std::mem::size_of::<DynVia>()
            + self.track_stamp.capacity() * std::mem::size_of::<u32>()
            + self.via_stamp.capacity() * std::mem::size_of::<u32>()
    }
}

#[derive(Default, Clone, Debug)]
struct Telemetry {
    astar_pops: u64,
    astar_pushes: u64,
    aabb_queries: u64,
    dyn_bin_queries: u64,
    dyn_candidates: u64,
    dist_calls: u64,
    query_ns: u64,
    peak_astar_bytes: usize,
}

#[derive(Copy, Clone, Debug)]
enum StaticBlocker {
    BoardEdge,
    Pad(usize),
    Keepout(usize),
    LockedTrack(usize),
    LockedVia(usize),
}

#[derive(Copy, Clone, Debug)]
enum DynBlocker {
    Track(u32),
    Via(u32),
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct HeapItem {
    f: u64,
    g: u64,
    node_idx: u32,
}

impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .cmp(&self.f)
            .then_with(|| other.g.cmp(&self.g))
            .then_with(|| other.node_idx.cmp(&self.node_idx))
    }
}

impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Copy, Clone, Debug)]
struct SearchNode {
    pos: Point,
    layer_idx: u8,
    parent: u32,
    g: u64,
    dir: u8, // 0..8 or 8 for start/via
}

#[derive(Clone, Debug)]
struct PadEscape {
    layer_idx: u8,
    handoff: Point,
    stubs: Vec<(Segment, Nm)>, // empty if pad.position is already full-width legal
}

struct HybridC2Proto<'a> {
    static_idx: StaticIndex<'a>,
    dyn_idx: CoarseBinGrid,
    telemetry: Telemetry,
    routable_layers: Vec<u8>,
    power_layer_mask: Vec<bool>,
    steiner_pitch_nm: i64,
    present_factor: f64,
    strict_dynamic: bool,
}

impl<'a> HybridC2Proto<'a> {
    fn new(board: &'a Board, seed: &RouteSeed, bin_size_nm: i64) -> Self {
        let static_idx = StaticIndex::build(board, seed);
        let dyn_idx = CoarseBinGrid::new(board.outline, board.layers.len(), bin_size_nm);
        let mut routable_layers = Vec::new();
        let mut power_layer_mask = vec![false; board.layers.len()];
        for (i, l) in board.layers.iter().enumerate() {
            match l.role {
                LayerRole::Signal | LayerRole::Mixed => routable_layers.push(i as u8),
                LayerRole::Power => {
                    power_layer_mask[i] = true;
                    if seed.allow_power_layer_tracks {
                        routable_layers.push(i as u8);
                    }
                }
                LayerRole::Jumper => {}
            }
        }
        Self {
            static_idx,
            dyn_idx,
            telemetry: Telemetry::default(),
            routable_layers,
            power_layer_mask,
            steiner_pitch_nm: Nm::from_mm(2.0).0,
            present_factor: 1.5,
            strict_dynamic: false,
        }
    }

    #[inline]
    fn inflate_rect(r: Rect, pad: i64) -> Rect {
        Rect {
            min: Point::nm(r.min.x.0.saturating_sub(pad), r.min.y.0.saturating_sub(pad)),
            max: Point::nm(r.max.x.0.saturating_add(pad), r.max.y.0.saturating_add(pad)),
        }
    }

    fn check_segment_static(
        &mut self,
        seg: Segment,
        width: Nm,
        layer_idx: u8,
        net: NetId,
    ) -> Result<(), StaticBlocker> {
        let t0 = Instant::now();
        let half_w = width.half_f64();
        let half_w_i64 = (width.0 + 1) / 2;
        let board = self.static_idx.board;
        let edge_req = board.rules.edge_clearance.0 as f64 + half_w;

        // 1. Signed Board Margin (fast interior rect check first, then exact)
        let inner_min_x = board.outline.min.x.0 + board.rules.edge_clearance.0 + half_w_i64 + 1;
        let inner_max_x = board.outline.max.x.0 - board.rules.edge_clearance.0 - half_w_i64 - 1;
        let inner_min_y = board.outline.min.y.0 + board.rules.edge_clearance.0 + half_w_i64 + 1;
        let inner_max_y = board.outline.max.y.0 - board.rules.edge_clearance.0 - half_w_i64 - 1;
        let sbb = seg.bbox();
        let needs_exact_edge = board.outline_polygon.is_some()
            || !board.cutouts.is_empty()
            || sbb.min.x.0 < inner_min_x
            || sbb.max.x.0 > inner_max_x
            || sbb.min.y.0 < inner_min_y
            || sbb.max.y.0 > inner_max_y;
        if needs_exact_edge {
            self.telemetry.dist_calls += 1;
            let margin = segment_to_board_margin_nm(seg, board);
            if margin < edge_req {
                self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                return Err(StaticBlocker::BoardEdge);
            }
        }

        // 2. Keepouts on layer
        let li = layer_idx as usize;
        if !self.static_idx.keepout_trees[li].is_empty() {
            self.telemetry.aabb_queries += 1;
            let q = Self::inflate_rect(sbb, half_w_i64 + 1);
            let mut blocked = None;
            let _ = self.static_idx.keepout_trees[li].query_while(q, |ki| {
                let ko = &board.keepouts[ki as usize];
                if !ko.restrictions.tracks {
                    return ControlFlow::Continue(());
                }
                self.telemetry.dist_calls += 1;
                if segment_to_keepout_distance_nm(seg, ko) < half_w {
                    blocked = Some(StaticBlocker::Keepout(ki as usize));
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            });
            if let Some(b) = blocked {
                self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                return Err(b);
            }
        }

        // 3. Foreign & unconnected pads on layer
        self.telemetry.aabb_queries += 1;
        let pad_q =
            Self::inflate_rect(sbb, half_w_i64 + self.static_idx.max_board_clearance_nm + 1);
        let mut blocked = None;
        let _ = self.static_idx.pad_trees[li].query_while(pad_q, |pi| {
            let pad = &board.pads[pi as usize];
            if pad.net == Some(net) {
                return ControlFlow::Continue(());
            }
            let clr = board.effective_clearance(Some(net), pad.net).0 as f64;
            let req = half_w + clr;
            self.telemetry.dist_calls += 1;
            if segment_to_pad_distance_nm(seg, pad) < req {
                blocked = Some(StaticBlocker::Pad(pi as usize));
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        });
        if let Some(b) = blocked {
            self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
            return Err(b);
        }

        // 4. Locked seeded tracks on layer
        if !self.static_idx.locked_track_trees[li].is_empty() {
            self.telemetry.aabb_queries += 1;
            let lt_q = Self::inflate_rect(
                sbb,
                half_w_i64
                    + self.static_idx.max_locked_track_half_w_nm
                    + self.static_idx.max_board_clearance_nm
                    + 1,
            );
            let mut blocked = None;
            let _ = self.static_idx.locked_track_trees[li].query_while(lt_q, |ti| {
                let lt = &self.static_idx.locked_tracks[ti as usize];
                if lt.net == net {
                    return ControlFlow::Continue(());
                }
                let clr = board.effective_clearance(Some(net), Some(lt.net)).0 as f64;
                let req = half_w + lt.width.half_f64() + clr;
                self.telemetry.dist_calls += 1;
                if segment_to_segment_distance_nm(seg, lt.segment()) < req {
                    blocked = Some(StaticBlocker::LockedTrack(ti as usize));
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            });
            if let Some(b) = blocked {
                self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                return Err(b);
            }
        }

        // 5. Locked seeded vias
        if !self.static_idx.locked_via_tree.is_empty() {
            self.telemetry.aabb_queries += 1;
            let lv_q = Self::inflate_rect(
                sbb,
                half_w_i64
                    + self.static_idx.max_locked_via_radius_nm
                    + self.static_idx.max_board_clearance_nm
                    + 1,
            );
            let mut blocked = None;
            let _ = self.static_idx.locked_via_tree.query_while(lv_q, |vi| {
                let lv = &self.static_idx.locked_vias[vi as usize];
                if lv.net == net {
                    return ControlFlow::Continue(());
                }
                let clr = board.effective_clearance(Some(net), Some(lv.net)).0 as f64;
                let req = half_w + lv.diameter.half_f64() + clr;
                self.telemetry.dist_calls += 1;
                if point_to_segment_distance_nm(lv.position, seg) < req {
                    blocked = Some(StaticBlocker::LockedVia(vi as usize));
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            });
            if let Some(b) = blocked {
                self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                return Err(b);
            }
        }

        self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
        Ok(())
    }

    fn eval_segment_dynamic(
        &mut self,
        seg: Segment,
        width: Nm,
        layer_idx: u8,
        net: NetId,
    ) -> (u32, f64, Option<DynBlocker>) {
        if self.dyn_idx.tracks.is_empty() && self.dyn_idx.vias.is_empty() {
            return (0, 0.0, None);
        }
        let t0 = Instant::now();
        let half_w = width.half_f64();
        let half_w_i64 = (width.0 + 1) / 2;
        let sbb = seg.bbox();
        let board = self.static_idx.board;
        let mut conflicts = 0u32;
        let mut penalty = 0.0f64;
        let mut first_blocker = None;

        // Dynamic tracks on layer
        if !self.dyn_idx.tracks.is_empty() {
            self.telemetry.dyn_bin_queries += 1;
            let q = Self::inflate_rect(
                sbb,
                half_w_i64
                    + self.dyn_idx.max_track_half_w
                    + self.static_idx.max_board_clearance_nm
                    + 1,
            );
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            let present = self.present_factor;
            self.dyn_idx.query_tracks(layer_idx, q, |id, dt| {
                cands += 1;
                if dt.net == net {
                    return;
                }
                let clr = board.effective_clearance(Some(net), Some(dt.net)).0 as f64;
                let req = half_w + dt.width.half_f64() + clr;
                dcalls += 1;
                if segment_to_segment_distance_nm(seg, dt.seg) < req {
                    conflicts += 1;
                    penalty += present * dt.history;
                    if first_blocker.is_none() {
                        first_blocker = Some(DynBlocker::Track(id));
                    }
                }
            });
            self.telemetry.dyn_candidates += cands;
            self.telemetry.dist_calls += dcalls;
        }

        // Dynamic vias (through-vias affect all layers)
        if !self.dyn_idx.vias.is_empty() {
            self.telemetry.dyn_bin_queries += 1;
            let q = Self::inflate_rect(
                sbb,
                half_w_i64
                    + self.dyn_idx.max_via_radius
                    + self.static_idx.max_board_clearance_nm
                    + 1,
            );
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            let present = self.present_factor;
            self.dyn_idx.query_vias(q, |id, dv| {
                cands += 1;
                if dv.net == net {
                    return;
                }
                let clr = board.effective_clearance(Some(net), Some(dv.net)).0 as f64;
                let req = half_w + dv.diameter.half_f64() + clr;
                dcalls += 1;
                if point_to_segment_distance_nm(dv.pos, seg) < req {
                    conflicts += 1;
                    penalty += present * dv.history;
                    if first_blocker.is_none() {
                        first_blocker = Some(DynBlocker::Via(id));
                    }
                }
            });
            self.telemetry.dyn_candidates += cands;
            self.telemetry.dist_calls += dcalls;
        }

        self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
        (conflicts, penalty, first_blocker)
    }

    fn check_via_static(&mut self, pos: Point, net: NetId) -> bool {
        let t0 = Instant::now();
        let board = self.static_idx.board;
        let via_r = board.rules.via_diameter.half_f64();
        let via_r_i64 = (board.rules.via_diameter.0 + 1) / 2;
        let via_drill_r = board.rules.via_drill.half_f64();
        let via_drill_r_i64 = (board.rules.via_drill.0 + 1) / 2;
        let edge_req = board.rules.edge_clearance.0 as f64 + via_r;

        self.telemetry.dist_calls += 1;
        if point_to_board_margin_nm(pos, board) < edge_req {
            self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
            return false;
        }

        let pbb = Rect::new(pos, pos);

        // Drill overlap against ALL drilled pads (including same-net THT!)
        self.telemetry.aabb_queries += 1;
        let dq = Self::inflate_rect(
            pbb,
            via_drill_r_i64 + (self.static_idx.max_pad_drill_nm + 1) / 2 + 1,
        );
        let mut ok = true;
        let _ = self.static_idx.drill_tree.query_while(dq, |pi| {
            let pad = &board.pads[pi as usize];
            if let Some(pdrill) = pad.drill {
                let req = via_drill_r + pdrill.half_f64();
                let dx = (pos.x.0 - pad.position.x.0) as f64;
                let dy = (pos.y.0 - pad.position.y.0) as f64;
                self.telemetry.dist_calls += 1;
                if dx.hypot(dy) < req {
                    ok = false;
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        if !ok {
            self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
            return false;
        }

        // Keepouts & pads across all layers (Through-Via)
        let kq = Self::inflate_rect(pbb, via_r_i64 + 1);
        let pq = Self::inflate_rect(pbb, via_r_i64 + self.static_idx.max_board_clearance_nm + 1);
        for li in 0..board.layers.len() {
            if !self.static_idx.keepout_trees[li].is_empty() {
                self.telemetry.aabb_queries += 1;
                let _ = self.static_idx.keepout_trees[li].query_while(kq, |ki| {
                    let ko = &board.keepouts[ki as usize];
                    if !ko.restrictions.vias {
                        return ControlFlow::Continue(());
                    }
                    self.telemetry.dist_calls += 1;
                    if point_to_keepout_distance_nm(pos, ko) < via_r {
                        ok = false;
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                });
                if !ok {
                    self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                    return false;
                }
            }

            self.telemetry.aabb_queries += 1;
            let _ = self.static_idx.pad_trees[li].query_while(pq, |pi| {
                let pad = &board.pads[pi as usize];
                if pad.net == Some(net) {
                    // Same-net SMD via-in-pad check
                    if pad.is_smd() && !board.rules.allow_via_in_pad {
                        self.telemetry.dist_calls += 1;
                        if point_to_pad_distance_nm(pos, pad) < via_r {
                            ok = false;
                            return ControlFlow::Break(());
                        }
                    }
                    return ControlFlow::Continue(());
                }
                let clr = board.effective_clearance(Some(net), pad.net).0 as f64;
                let req = via_r + clr;
                self.telemetry.dist_calls += 1;
                if point_to_pad_distance_nm(pos, pad) < req {
                    ok = false;
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            });
            if !ok {
                self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                return false;
            }
        }

        // Locked vias (drill overlap even for same net; clearance for foreign)
        if !self.static_idx.locked_via_tree.is_empty() {
            self.telemetry.aabb_queries += 1;
            let lvq = Self::inflate_rect(
                pbb,
                via_r_i64
                    + self.static_idx.max_locked_via_radius_nm
                    + self.static_idx.max_board_clearance_nm
                    + 1,
            );
            let _ = self.static_idx.locked_via_tree.query_while(lvq, |vi| {
                let lv = &self.static_idx.locked_vias[vi as usize];
                let dx = (pos.x.0 - lv.position.x.0) as f64;
                let dy = (pos.y.0 - lv.position.y.0) as f64;
                let dist = dx.hypot(dy);
                self.telemetry.dist_calls += 1;
                if lv.net == net {
                    if dist < via_drill_r + lv.drill.half_f64() {
                        ok = false;
                        return ControlFlow::Break(());
                    }
                } else {
                    let clr = board.effective_clearance(Some(net), Some(lv.net)).0 as f64;
                    if dist < via_r + lv.diameter.half_f64() + clr {
                        ok = false;
                        return ControlFlow::Break(());
                    }
                }
                ControlFlow::Continue(())
            });
            if !ok {
                self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                return false;
            }
        }

        // Locked tracks on all layers
        for li in 0..board.layers.len() {
            if !self.static_idx.locked_track_trees[li].is_empty() {
                self.telemetry.aabb_queries += 1;
                let ltq = Self::inflate_rect(
                    pbb,
                    via_r_i64
                        + self.static_idx.max_locked_track_half_w_nm
                        + self.static_idx.max_board_clearance_nm
                        + 1,
                );
                let _ = self.static_idx.locked_track_trees[li].query_while(ltq, |ti| {
                    let lt = &self.static_idx.locked_tracks[ti as usize];
                    if lt.net == net {
                        return ControlFlow::Continue(());
                    }
                    let clr = board.effective_clearance(Some(net), Some(lt.net)).0 as f64;
                    self.telemetry.dist_calls += 1;
                    if point_to_segment_distance_nm(pos, lt.segment())
                        < via_r + lt.width.half_f64() + clr
                    {
                        ok = false;
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                });
                if !ok {
                    self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
                    return false;
                }
            }
        }

        self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
        true
    }

    fn eval_via_dynamic(&mut self, pos: Point, net: NetId) -> (u32, f64) {
        if self.dyn_idx.tracks.is_empty() && self.dyn_idx.vias.is_empty() {
            return (0, 0.0);
        }
        let t0 = Instant::now();
        let board = self.static_idx.board;
        let via_r = board.rules.via_diameter.half_f64();
        let via_r_i64 = (board.rules.via_diameter.0 + 1) / 2;
        let via_drill_r = board.rules.via_drill.half_f64();
        let pbb = Rect::new(pos, pos);
        let mut conflicts = 0u32;
        let mut penalty = 0.0f64;
        let present = self.present_factor;

        if !self.dyn_idx.vias.is_empty() {
            self.telemetry.dyn_bin_queries += 1;
            let q = Self::inflate_rect(
                pbb,
                via_r_i64
                    + self.dyn_idx.max_via_radius
                    + self.static_idx.max_board_clearance_nm
                    + 1,
            );
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                let dist = ((pos.x.0 - dv.pos.x.0) as f64).hypot((pos.y.0 - dv.pos.y.0) as f64);
                dcalls += 1;
                if dv.net == net {
                    if dist < via_drill_r + dv.drill.half_f64() {
                        conflicts += 1;
                        penalty += 1e9; // Hard drill overlap
                    }
                } else {
                    let clr = board.effective_clearance(Some(net), Some(dv.net)).0 as f64;
                    if dist < via_r + dv.diameter.half_f64() + clr {
                        conflicts += 1;
                        penalty += present * dv.history;
                    }
                }
            });
            self.telemetry.dyn_candidates += cands;
            self.telemetry.dist_calls += dcalls;
        }

        if !self.dyn_idx.tracks.is_empty() {
            let q = Self::inflate_rect(
                pbb,
                via_r_i64
                    + self.dyn_idx.max_track_half_w
                    + self.static_idx.max_board_clearance_nm
                    + 1,
            );
            for li in 0..board.layers.len() {
                self.telemetry.dyn_bin_queries += 1;
                let mut cands = 0u64;
                let mut dcalls = 0u64;
                self.dyn_idx.query_tracks(li as u8, q, |_, dt| {
                    cands += 1;
                    if dt.net == net {
                        return;
                    }
                    let clr = board.effective_clearance(Some(net), Some(dt.net)).0 as f64;
                    dcalls += 1;
                    if point_to_segment_distance_nm(pos, dt.seg) < via_r + dt.width.half_f64() + clr
                    {
                        conflicts += 1;
                        penalty += present * dt.history;
                    }
                });
                self.telemetry.dyn_candidates += cands;
                self.telemetry.dist_calls += dcalls;
            }
        }

        self.telemetry.query_ns += t0.elapsed().as_nanos() as u64;
        (conflicts, penalty)
    }

    fn blocker_envelope(
        &self,
        blocker: StaticBlocker,
        width: Nm,
        net: NetId,
    ) -> Option<OctEnvelope> {
        let board = self.static_idx.board;
        let half_w = (width.0 + 1) / 2;
        match blocker {
            StaticBlocker::Pad(pi) => {
                let pad = &board.pads[pi];
                let clr = board.effective_clearance(Some(net), pad.net).0;
                Some(OctEnvelope::from_pad(pad, half_w + clr))
            }
            StaticBlocker::Keepout(ki) => {
                let ko = &board.keepouts[ki];
                Some(OctEnvelope::from_rect(ko.rect, half_w))
            }
            StaticBlocker::LockedTrack(ti) => {
                let lt = &self.static_idx.locked_tracks[ti];
                let clr = board.effective_clearance(Some(net), Some(lt.net)).0;
                Some(OctEnvelope::from_segment(
                    lt.segment(),
                    (lt.width.0 + 1) / 2,
                    half_w + clr,
                ))
            }
            StaticBlocker::LockedVia(vi) => {
                let lv = &self.static_idx.locked_vias[vi];
                let clr = board.effective_clearance(Some(net), Some(lv.net)).0;
                Some(OctEnvelope::from_circle(
                    lv.position,
                    (lv.diameter.0 + 1) / 2,
                    half_w + clr,
                ))
            }
            StaticBlocker::BoardEdge => None,
        }
    }

    /// ADR-0014 / #170 static-triggered stub-only pad escape / neckdown solver.
    fn solve_pad_escapes(&mut self, pad_idx: usize, net: NetId) -> Vec<PadEscape> {
        let board = self.static_idx.board;
        let pad = &board.pads[pad_idx];
        let active_w = board.effective_trace_width(net);
        let ladder = board.neckdown_width_ladder(net, pad);
        let max_len = Nm::from_mm(2.0).0;

        let mut pad_layers: Vec<u8> = Vec::new();
        for &li in &self.routable_layers {
            if pad.layers.contains(board.layers[li as usize].id) {
                pad_layers.push(li);
            }
        }

        let mut full_width_escapes = Vec::new();
        let mut necked_escapes = Vec::new();

        for li in pad_layers {
            let zero_seg = Segment::new(pad.position, pad.position);
            if self
                .check_segment_static(zero_seg, active_w, li, net)
                .is_ok()
            {
                full_width_escapes.push(PadEscape {
                    layer_idx: li,
                    handoff: pad.position,
                    stubs: Vec::new(),
                });
                continue;
            }

            // Static-triggered neckdown: try widest-first down ladder with 1- and 2-seg octilinear stubs
            let step_lens_um: [i64; 9] = [150, 250, 400, 600, 850, 1100, 1400, 1700, 2000];
            'ladder: for &stub_w in &ladder {
                // 1-segment escapes in 8 directions
                for &len_um in &step_lens_um {
                    let len_nm = len_um * 1_000;
                    let diag_step = ((len_nm as f64) / SQRT2).round() as i64;
                    for &(dx, dy) in &DIRS8 {
                        let step = if dx != 0 && dy != 0 {
                            diag_step
                        } else {
                            len_nm
                        };
                        let p1 =
                            Point::nm(pad.position.x.0 + dx * step, pad.position.y.0 + dy * step);
                        let seg1 = Segment::new(pad.position, p1);
                        if self.check_segment_static(seg1, stub_w, li, net).is_ok()
                            && self
                                .check_segment_static(Segment::new(p1, p1), active_w, li, net)
                                .is_ok()
                        {
                            necked_escapes.push(PadEscape {
                                layer_idx: li,
                                handoff: p1,
                                stubs: vec![(seg1, stub_w)],
                            });
                            break 'ladder;
                        }
                    }
                }
                // 2-segment L-escapes (first short step out of pad row, then perpendicular)
                let leg1_um: [i64; 4] = [200, 350, 550, 800];
                let leg2_um: [i64; 4] = [250, 500, 800, 1100];
                for &l1 in &leg1_um {
                    let l1_nm = l1 * 1_000;
                    for &(dx1, dy1) in &DIRS8 {
                        let s1 = if dx1 != 0 && dy1 != 0 {
                            ((l1_nm as f64) / SQRT2).round() as i64
                        } else {
                            l1_nm
                        };
                        let p1 =
                            Point::nm(pad.position.x.0 + dx1 * s1, pad.position.y.0 + dy1 * s1);
                        let seg1 = Segment::new(pad.position, p1);
                        if self.check_segment_static(seg1, stub_w, li, net).is_err() {
                            continue;
                        }
                        for &l2 in &leg2_um {
                            if (l1 + l2) * 1_000 > max_len {
                                continue;
                            }
                            let l2_nm = l2 * 1_000;
                            for &(dx2, dy2) in &DIRS8 {
                                if dx1 == dx2 && dy1 == dy2 {
                                    continue;
                                }
                                let s2 = if dx2 != 0 && dy2 != 0 {
                                    ((l2_nm as f64) / SQRT2).round() as i64
                                } else {
                                    l2_nm
                                };
                                let p2 = Point::nm(p1.x.0 + dx2 * s2, p1.y.0 + dy2 * s2);
                                let seg2 = Segment::new(p1, p2);
                                if self.check_segment_static(seg2, stub_w, li, net).is_ok()
                                    && self
                                        .check_segment_static(
                                            Segment::new(p2, p2),
                                            active_w,
                                            li,
                                            net,
                                        )
                                        .is_ok()
                                {
                                    necked_escapes.push(PadEscape {
                                        layer_idx: li,
                                        handoff: p2,
                                        stubs: vec![(seg1, stub_w), (seg2, stub_w)],
                                    });
                                    break 'ladder;
                                }
                            }
                        }
                    }
                }
            }
        }

        // Cross-layer width-first priority (#170): prefer full-width escapes when present
        if !full_width_escapes.is_empty() {
            full_width_escapes
        } else {
            necked_escapes
        }
    }

    /// Hybrid C2 continuous octilinear A* between two sets of pad escapes on `net`.
    fn route_two_pin(
        &mut self,
        net: NetId,
        src_escapes: &[PadEscape],
        dst_escapes: &[PadEscape],
        max_pops: u64,
    ) -> Result<(Vec<(Segment, Nm, u8)>, Vec<Point>, u64), (&'static str, u64)> {
        if src_escapes.is_empty() || dst_escapes.is_empty() {
            return Err(("NO_ESCAPE", 0));
        }
        let active_w = self.static_idx.board.effective_trace_width(net);
        let dst_pos = dst_escapes[0].handoff;
        let dst_set: FxHashMap<(i64, i64, u8), usize> = dst_escapes
            .iter()
            .enumerate()
            .map(|(i, e)| ((e.handoff.x.0, e.handoff.y.0, e.layer_idx), i))
            .collect();

        // Precompute same-net THT pad positions for free inter-layer transitions
        let tht_positions: FxHashSet<(i64, i64)> = self
            .static_idx
            .board
            .pads_on_net(net)
            .filter(|p| !p.is_smd())
            .map(|p| (p.position.x.0, p.position.y.0))
            .collect();

        let mut nodes: Vec<SearchNode> = Vec::with_capacity(256);
        let mut best_g: FxHashMap<(i64, i64, u8), u64> = FxHashMap::default();
        let mut heap: BinaryHeap<HeapItem> = BinaryHeap::with_capacity(256);

        let via_cost_nm: u64 = 1_500_000; // ~1.5 mm equivalent
        let bend_cost_nm: u64 = 50_000; // ~0.05 mm equivalent
        let dyn_unit_nm: f64 = 1_000_000.0; // 1.0 mm base per unit congestion (scales with present_factor)

        let h_fn = |p: Point| -> u64 { (octilinear_dist_nm(p, dst_pos) * 1.15).round() as u64 };

        for esc in src_escapes {
            let idx = nodes.len() as u32;
            let key = (esc.handoff.x.0, esc.handoff.y.0, esc.layer_idx);
            if best_g.contains_key(&key) {
                continue;
            }
            best_g.insert(key, 0);
            nodes.push(SearchNode {
                pos: esc.handoff,
                layer_idx: esc.layer_idx,
                parent: u32::MAX,
                g: 0,
                dir: 8,
            });
            heap.push(HeapItem {
                f: h_fn(esc.handoff),
                g: 0,
                node_idx: idx,
            });
            self.telemetry.astar_pushes += 1;
        }

        let mut local_pops = 0u64;
        let mut goal_node: Option<(u32, usize)> = None;

        // Reusable candidate list for neighbor generation
        let mut candidates: Vec<(Point, u8, u8)> = Vec::with_capacity(32);
        let mut seen_walkaround: FxHashSet<(i64, i64)> = FxHashSet::default();

        while let Some(item) = heap.pop() {
            let cur = nodes[item.node_idx as usize];
            let cur_key = (cur.pos.x.0, cur.pos.y.0, cur.layer_idx);
            if best_g.get(&cur_key).copied().unwrap_or(u64::MAX) < item.g {
                continue;
            }
            self.telemetry.astar_pops += 1;
            local_pops += 1;

            if let Some(&dst_idx) = dst_set.get(&cur_key) {
                goal_node = Some((item.node_idx, dst_idx));
                break;
            }
            if local_pops >= max_pops {
                break;
            }

            candidates.clear();
            seen_walkaround.clear();

            // 1. Direct goal-directed 1- or 2-segment octilinear doglegs to dst_escapes
            //    Complete 2-segment test on same layer (no orphan `mid` nodes);
            //    on other layers, emit direct target alignment so a via can drop onto `de.layer_idx`.
            for de in dst_escapes {
                let tp = de.handoff;
                if is_octilinear(cur.pos, tp) {
                    candidates.push((tp, cur.layer_idx, dir_of(cur.pos, tp)));
                } else {
                    for mid_opt in octilinear_doglegs(cur.pos, tp) {
                        let Some(mid) = mid_opt else { continue };
                        if de.layer_idx == cur.layer_idx {
                            let s1 = Segment::new(cur.pos, mid);
                            let s2 = Segment::new(mid, tp);
                            if self
                                .check_segment_static(s1, active_w, cur.layer_idx, net)
                                .is_ok()
                                && self
                                    .check_segment_static(s2, active_w, cur.layer_idx, net)
                                    .is_ok()
                            {
                                let (c1, p1, _) =
                                    self.eval_segment_dynamic(s1, active_w, cur.layer_idx, net);
                                let (c2, p2, _) =
                                    self.eval_segment_dynamic(s2, active_w, cur.layer_idx, net);
                                if !(self.strict_dynamic && (c1 > 0 || c2 > 0)) {
                                    let d1 = dir_of(cur.pos, mid);
                                    let d2 = dir_of(mid, tp);
                                    let mut cost1 = octilinear_dist_nm(cur.pos, mid).round() as u64;
                                    let mut cost2 = octilinear_dist_nm(mid, tp).round() as u64;
                                    if self.power_layer_mask[cur.layer_idx as usize] {
                                        cost1 = cost1.saturating_mul(3);
                                        cost2 = cost2.saturating_mul(3);
                                    }
                                    if cur.dir < 8 && cur.dir != d1 {
                                        cost1 += bend_cost_nm;
                                    }
                                    if d1 != d2 {
                                        cost2 += bend_cost_nm;
                                    }
                                    let ng1 = cur
                                        .g
                                        .saturating_add(cost1)
                                        .saturating_add((p1 * dyn_unit_nm).round() as u64);
                                    let ng2 = ng1
                                        .saturating_add(cost2)
                                        .saturating_add((p2 * dyn_unit_nm).round() as u64);
                                    let tkey = (tp.x.0, tp.y.0, cur.layer_idx);
                                    if ng2 < best_g.get(&tkey).copied().unwrap_or(u64::MAX) {
                                        best_g.insert(tkey, ng2);
                                        let mid_idx = nodes.len() as u32;
                                        nodes.push(SearchNode {
                                            pos: mid,
                                            layer_idx: cur.layer_idx,
                                            parent: item.node_idx,
                                            g: ng1,
                                            dir: d1,
                                        });
                                        let tp_idx = nodes.len() as u32;
                                        nodes.push(SearchNode {
                                            pos: tp,
                                            layer_idx: cur.layer_idx,
                                            parent: mid_idx,
                                            g: ng2,
                                            dir: d2,
                                        });
                                        heap.push(HeapItem {
                                            f: ng2,
                                            g: ng2,
                                            node_idx: tp_idx,
                                        });
                                        self.telemetry.astar_pushes += 1;
                                    }
                                }
                            } else if let Err(blk) =
                                self.check_segment_static(s1, active_w, cur.layer_idx, net)
                            {
                                if let Some(env) = self.blocker_envelope(blk, active_w, net) {
                                    for corner in env.corners() {
                                        seen_walkaround.insert((corner.x.0, corner.y.0));
                                    }
                                }
                            }
                        } else {
                            // Cross-layer alignment: only consider `mid` if `mid -> tp` is legal on `de.layer_idx`
                            // so a via at `mid` can immediately complete the connection!
                            let s2 = Segment::new(mid, tp);
                            if self
                                .check_segment_static(s2, active_w, de.layer_idx, net)
                                .is_ok()
                            {
                                candidates.push((mid, cur.layer_idx, dir_of(cur.pos, mid)));
                            }
                        }
                    }
                }
            }

            // 2. Escape rails: lattice-aligned coarse open-space Steiner steps in 8 dirs
            //    (Using strict grid-intersection steps so open-space nodes ALWAYS merge!)
            let pitch = self.steiner_pitch_nm;
            let dist_to_dst = octilinear_dist_nm(cur.pos, dst_pos);
            let local_step = if dist_to_dst < 3_000_000.0 {
                500_000 // 0.5 mm near target / dense corridors
            } else {
                pitch
            };
            let next_pos_grid = |v: i64, s: i64| -> i64 { (v.div_euclid(s) + 1) * s };
            let prev_pos_grid = |v: i64, s: i64| -> i64 { (v - 1).div_euclid(s) * s };

            for (di, &(dx, dy)) in DIRS8.iter().enumerate() {
                let next_p = if dx != 0 && dy == 0 {
                    let tx = if dx > 0 {
                        next_pos_grid(cur.pos.x.0, local_step)
                    } else {
                        prev_pos_grid(cur.pos.x.0, local_step)
                    };
                    Point::nm(tx, cur.pos.y.0)
                } else if dx == 0 && dy != 0 {
                    let ty = if dy > 0 {
                        next_pos_grid(cur.pos.y.0, local_step)
                    } else {
                        prev_pos_grid(cur.pos.y.0, local_step)
                    };
                    Point::nm(cur.pos.x.0, ty)
                } else {
                    // Only emit 45° diagonal steps to exact lattice intersections (dx == dy == step)
                    // when on the lattice, or align to the nearest lattice line
                    let step_x = if dx > 0 {
                        next_pos_grid(cur.pos.x.0, local_step) - cur.pos.x.0
                    } else {
                        cur.pos.x.0 - prev_pos_grid(cur.pos.x.0, local_step)
                    };
                    let step_y = if dy > 0 {
                        next_pos_grid(cur.pos.y.0, local_step) - cur.pos.y.0
                    } else {
                        cur.pos.y.0 - prev_pos_grid(cur.pos.y.0, local_step)
                    };
                    let d = step_x.min(step_y);
                    Point::nm(cur.pos.x.0 + dx * d, cur.pos.y.0 + dy * d)
                };
                if next_p != cur.pos {
                    candidates.push((next_p, cur.layer_idx, di as u8));
                }
            }

            // Deduplicate planar candidates & prune by best_g BEFORE spatial queries
            let mut walkaround_points: Vec<(Point, u8)> = Vec::new();
            for &(cand_p, cand_layer, cand_dir) in &candidates {
                if cand_p == cur.pos || !is_octilinear(cur.pos, cand_p) {
                    continue;
                }
                let mut base_cost = octilinear_dist_nm(cur.pos, cand_p).round() as u64;
                if self.power_layer_mask[cand_layer as usize] {
                    base_cost = base_cost.saturating_mul(3);
                }
                if cur.dir < 8 && cur.dir != cand_dir {
                    base_cost += bend_cost_nm;
                }
                let g_lb = cur.g.saturating_add(base_cost);
                let nkey = (cand_p.x.0, cand_p.y.0, cand_layer);
                if g_lb >= best_g.get(&nkey).copied().unwrap_or(u64::MAX) {
                    continue;
                }

                let seg = Segment::new(cur.pos, cand_p);
                match self.check_segment_static(seg, active_w, cand_layer, net) {
                    Ok(()) => {
                        let (conflicts, dyn_pen, dyn_blk) =
                            self.eval_segment_dynamic(seg, active_w, cand_layer, net);
                        if self.strict_dynamic && conflicts > 0 {
                            if let Some(blk) = dyn_blk {
                                let env = match blk {
                                    DynBlocker::Track(tid) => {
                                        let dt = &self.dyn_idx.tracks[tid as usize];
                                        let clr = self
                                            .static_idx
                                            .board
                                            .effective_clearance(Some(net), Some(dt.net))
                                            .0;
                                        OctEnvelope::from_segment(
                                            dt.seg,
                                            (dt.width.0 + 1) / 2,
                                            (active_w.0 + 1) / 2 + clr,
                                        )
                                    }
                                    DynBlocker::Via(vid) => {
                                        let dv = &self.dyn_idx.vias[vid as usize];
                                        let clr = self
                                            .static_idx
                                            .board
                                            .effective_clearance(Some(net), Some(dv.net))
                                            .0;
                                        OctEnvelope::from_circle(
                                            dv.pos,
                                            (dv.diameter.0 + 1) / 2,
                                            (active_w.0 + 1) / 2 + clr,
                                        )
                                    }
                                };
                                for corner in env.corners() {
                                    if seen_walkaround.insert((corner.x.0, corner.y.0)) {
                                        walkaround_points.push((corner, cand_layer));
                                    }
                                }
                            }
                            continue;
                        }
                        let ng = g_lb.saturating_add((dyn_pen * dyn_unit_nm).round() as u64);
                        if ng < best_g.get(&nkey).copied().unwrap_or(u64::MAX) {
                            best_g.insert(nkey, ng);
                            let nidx = nodes.len() as u32;
                            nodes.push(SearchNode {
                                pos: cand_p,
                                layer_idx: cand_layer,
                                parent: item.node_idx,
                                g: ng,
                                dir: cand_dir,
                            });
                            heap.push(HeapItem {
                                f: ng.saturating_add(h_fn(cand_p)),
                                g: ng,
                                node_idx: nidx,
                            });
                            self.telemetry.astar_pushes += 1;
                        }
                    }
                    Err(blocker) => {
                        // Hybrid C2 dynamic clearance-hugging walkaround around blocking obstacle's 8-sided OctEnvelope!
                        if let Some(env) = self.blocker_envelope(blocker, active_w, net) {
                            for corner in env.corners() {
                                if seen_walkaround.insert((corner.x.0, corner.y.0)) {
                                    walkaround_points.push((corner, cand_layer));
                                }
                            }
                        }
                    }
                }
            }

            // Expand walkaround vertices via complete 1- or 2-segment octilinear clearance-hugging steps
            // (ONLY push canonical envelope corner `wp`, verifying BOTH legs so off-lattice `mid` clutter never enters the heap!)
            for (wp, wl) in walkaround_points {
                if wp == cur.pos {
                    continue;
                }
                let wkey = (wp.x.0, wp.y.0, wl);
                let lb_w = cur
                    .g
                    .saturating_add(octilinear_dist_nm(cur.pos, wp).round() as u64);
                if lb_w >= best_g.get(&wkey).copied().unwrap_or(u64::MAX) {
                    continue;
                }
                if is_octilinear(cur.pos, wp) {
                    let seg = Segment::new(cur.pos, wp);
                    if self.check_segment_static(seg, active_w, wl, net).is_ok() {
                        let (c1, p1, _) = self.eval_segment_dynamic(seg, active_w, wl, net);
                        if !(self.strict_dynamic && c1 > 0) {
                            let d1 = dir_of(cur.pos, wp);
                            let mut cost1 = octilinear_dist_nm(cur.pos, wp).round() as u64;
                            if self.power_layer_mask[wl as usize] {
                                cost1 = cost1.saturating_mul(3);
                            }
                            if cur.dir < 8 && cur.dir != d1 {
                                cost1 += bend_cost_nm;
                            }
                            let ng1 = cur
                                .g
                                .saturating_add(cost1)
                                .saturating_add((p1 * dyn_unit_nm).round() as u64);
                            if ng1 < best_g.get(&wkey).copied().unwrap_or(u64::MAX) {
                                best_g.insert(wkey, ng1);
                                let nidx1 = nodes.len() as u32;
                                nodes.push(SearchNode {
                                    pos: wp,
                                    layer_idx: wl,
                                    parent: item.node_idx,
                                    g: ng1,
                                    dir: d1,
                                });
                                heap.push(HeapItem {
                                    f: ng1.saturating_add(h_fn(wp)),
                                    g: ng1,
                                    node_idx: nidx1,
                                });
                                self.telemetry.astar_pushes += 1;
                            }
                        }
                    }
                } else {
                    for mid_opt in octilinear_doglegs(cur.pos, wp) {
                        let Some(mid) = mid_opt else { continue };
                        if mid == cur.pos || mid == wp {
                            continue;
                        }
                        let seg1 = Segment::new(cur.pos, mid);
                        if self.check_segment_static(seg1, active_w, wl, net).is_err() {
                            continue;
                        }
                        let seg2 = Segment::new(mid, wp);
                        if self.check_segment_static(seg2, active_w, wl, net).is_err() {
                            continue;
                        }
                        let (c1, p1, _) = self.eval_segment_dynamic(seg1, active_w, wl, net);
                        let (c2, p2, _) = self.eval_segment_dynamic(seg2, active_w, wl, net);
                        if self.strict_dynamic && (c1 > 0 || c2 > 0) {
                            continue;
                        }
                        let d1 = dir_of(cur.pos, mid);
                        let d2 = dir_of(mid, wp);
                        let mut cost1 = octilinear_dist_nm(cur.pos, mid).round() as u64;
                        let mut cost2 = octilinear_dist_nm(mid, wp).round() as u64;
                        if self.power_layer_mask[wl as usize] {
                            cost1 = cost1.saturating_mul(3);
                            cost2 = cost2.saturating_mul(3);
                        }
                        if cur.dir < 8 && cur.dir != d1 {
                            cost1 += bend_cost_nm;
                        }
                        if d1 != d2 {
                            cost2 += bend_cost_nm;
                        }
                        let ng1 = cur
                            .g
                            .saturating_add(cost1)
                            .saturating_add((p1 * dyn_unit_nm).round() as u64);
                        let ng2 = ng1
                            .saturating_add(cost2)
                            .saturating_add((p2 * dyn_unit_nm).round() as u64);
                        if ng2 < best_g.get(&wkey).copied().unwrap_or(u64::MAX) {
                            best_g.insert(wkey, ng2);
                            let mid_idx = nodes.len() as u32;
                            nodes.push(SearchNode {
                                pos: mid,
                                layer_idx: wl,
                                parent: item.node_idx,
                                g: ng1,
                                dir: d1,
                            });
                            let wp_idx = nodes.len() as u32;
                            nodes.push(SearchNode {
                                pos: wp,
                                layer_idx: wl,
                                parent: mid_idx,
                                g: ng2,
                                dir: d2,
                            });
                            heap.push(HeapItem {
                                f: ng2.saturating_add(h_fn(wp)),
                                g: ng2,
                                node_idx: wp_idx,
                            });
                            self.telemetry.astar_pushes += 1;
                            break; // One legal dogleg to `wp` is enough
                        }
                    }
                }
            }

            // 3. Layer transitions (THT free transition or legal Through-Via)
            if self.routable_layers.len() > 1 {
                let is_free_tht = tht_positions.contains(&(cur.pos.x.0, cur.pos.y.0));
                let via_ok = is_free_tht || self.check_via_static(cur.pos, net);
                if via_ok {
                    let (vc, vp) = if is_free_tht {
                        (0, 0.0)
                    } else {
                        self.eval_via_dynamic(cur.pos, net)
                    };
                    if !(self.strict_dynamic && vc > 0) && vp < 1e8 {
                        let base_v = if is_free_tht { 0 } else { via_cost_nm };
                        let total_v = base_v + (vp * dyn_unit_nm).round() as u64;
                        let ng = cur.g.saturating_add(total_v);
                        for &other_l in &self.routable_layers {
                            if other_l == cur.layer_idx {
                                continue;
                            }
                            let nkey = (cur.pos.x.0, cur.pos.y.0, other_l);
                            if ng < best_g.get(&nkey).copied().unwrap_or(u64::MAX) {
                                best_g.insert(nkey, ng);
                                let nidx = nodes.len() as u32;
                                nodes.push(SearchNode {
                                    pos: cur.pos,
                                    layer_idx: other_l,
                                    parent: item.node_idx,
                                    g: ng,
                                    dir: 8,
                                });
                                heap.push(HeapItem {
                                    f: ng.saturating_add(h_fn(cur.pos)),
                                    g: ng,
                                    node_idx: nidx,
                                });
                                self.telemetry.astar_pushes += 1;
                            }
                        }
                    }
                }
            }
        }

        // Track peak A* scratch memory
        let astar_bytes = nodes.capacity() * std::mem::size_of::<SearchNode>()
            + heap.capacity() * std::mem::size_of::<HeapItem>()
            + best_g.capacity() * (std::mem::size_of::<((i64, i64, u8), u64)>() + 8);
        self.telemetry.peak_astar_bytes = self.telemetry.peak_astar_bytes.max(astar_bytes);

        let Some((mut cur_idx, dst_esc_idx)) = goal_node else {
            let reason = if local_pops >= max_pops {
                "POP_CAP"
            } else {
                "EXHAUSTED"
            };
            return Err((reason, local_pops));
        };
        let mut chain = Vec::new();
        while cur_idx != u32::MAX {
            let n = nodes[cur_idx as usize];
            chain.push((n.pos, n.layer_idx));
            cur_idx = n.parent;
        }
        chain.reverse();

        let mut segs: Vec<(Segment, Nm, u8)> = Vec::new();
        let mut vias: Vec<Point> = Vec::new();

        // Find matching src escape for start stubs
        if let Some(&(sp, sl)) = chain.first() {
            if let Some(se) = src_escapes
                .iter()
                .find(|e| e.handoff == sp && e.layer_idx == sl)
            {
                for &(s, w) in &se.stubs {
                    segs.push((s, w, sl));
                }
            }
        }

        for pair in chain.windows(2) {
            let (p0, l0) = pair[0];
            let (p1, l1) = pair[1];
            if l0 != l1 {
                if !tht_positions.contains(&(p0.x.0, p0.y.0)) {
                    vias.push(p0);
                }
            } else if p0 != p1 {
                segs.push((Segment::new(p0, p1), active_w, l0));
            }
        }

        // Append dst escape stubs (reversed toward pad)
        let de = &dst_escapes[dst_esc_idx];
        for &(s, w) in de.stubs.iter().rev() {
            segs.push((Segment::new(s.end, s.start), w, de.layer_idx));
        }

        Ok((segs, vias, local_pops))
    }

    fn peak_heap_bytes(&self) -> usize {
        self.static_idx.heap_bytes() + self.dyn_idx.heap_bytes() + self.telemetry.peak_astar_bytes
    }
}

#[inline]
fn dir_of(a: Point, b: Point) -> u8 {
    let sx = (b.x.0 - a.x.0).signum();
    let sy = (b.y.0 - a.y.0).signum();
    for (i, &(dx, dy)) in DIRS8.iter().enumerate() {
        if dx == sx && dy == sy {
            return i as u8;
        }
    }
    8
}

/// Build MST 2-pin pad index pairs for a net.
fn build_net_mst(board: &Board, net: NetId) -> Vec<(usize, usize)> {
    let pads: Vec<usize> = board
        .pads
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net == Some(net))
        .map(|(i, _)| i)
        .collect();
    if pads.len() < 2 {
        return Vec::new();
    }
    let n = pads.len();
    let mut in_tree = vec![false; n];
    in_tree[0] = true;
    let mut edges = Vec::with_capacity(n - 1);
    for _ in 1..n {
        let mut best = (f64::INFINITY, 0usize, 0usize);
        for i in 0..n {
            if !in_tree[i] {
                continue;
            }
            let pi = board.pads[pads[i]].position;
            for j in 0..n {
                if in_tree[j] {
                    continue;
                }
                let pj = board.pads[pads[j]].position;
                let d = octilinear_dist_nm(pi, pj);
                if d < best.0 {
                    best = (d, i, j);
                }
            }
        }
        in_tree[best.2] = true;
        edges.push((pads[best.1], pads[best.2]));
    }
    edges
}

/// Wrapper around `GridRouter` that captures the exact `RouteSeed` supplied by `PourPipeline`.
struct SeedSpyRouter {
    inner: GridRouter,
    captured_seed: Mutex<Option<RouteSeed>>,
}

impl SeedSpyRouter {
    fn new(inner: GridRouter) -> Self {
        Self {
            inner,
            captured_seed: Mutex::new(None),
        }
    }
}

impl Router for SeedSpyRouter {
    fn name(&self) -> &str {
        self.inner.name()
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        self.inner.route(board)
    }
}

impl SeededRouter for SeedSpyRouter {
    fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
        let mut guard = self.captured_seed.lock().unwrap();
        if guard.is_none() {
            *guard = Some(seed.clone());
        }
        drop(guard);
        self.inner.route_seeded(board, seed)
    }
}

fn print_board_profile(id: &str, board: &Board) {
    let w_mm = (board.outline.max.x.0 - board.outline.min.x.0) as f64 / 1e6;
    let h_mm = (board.outline.max.y.0 - board.outline.min.y.0) as f64 / 1e6;
    let smd = board.pads.iter().filter(|p| p.is_smd()).count();
    let tht = board
        .pads
        .iter()
        .filter(|p| !p.is_smd() && p.net.is_some())
        .count();
    let npth = board
        .pads
        .iter()
        .filter(|p| !p.is_smd() && p.net.is_none())
        .count();
    let rotated = board
        .pads
        .iter()
        .filter(|p| p.rotation_mdeg % 90_000 != 0)
        .count();
    let layers_desc: Vec<String> = board
        .layers
        .iter()
        .map(|l| format!("{}({:?})", l.name, l.role))
        .collect();
    println!("================================================================================");
    println!("FIXTURE: {id}");
    println!(
        "  Board: {:.1}x{:.1} mm | Layers ({}): {}",
        w_mm,
        h_mm,
        board.layers.len(),
        layers_desc.join(", ")
    );
    println!(
        "  Pads: {} total (SMD={}, THT={}, NPTH={}, non-90° rotated={}) | Keepouts={} | Zones={} | Nets={}",
        board.pads.len(),
        smd,
        tht,
        npth,
        rotated,
        board.keepouts.len(),
        board.zones.len(),
        board.nets.len()
    );
    println!(
        "  Rules: trace_w={:.3}mm clr={:.3}mm edge_clr={:.3}mm via={:.3}/{:.3}mm allow_vip={}",
        board.rules.trace_width.0 as f64 / 1e6,
        board.rules.clearance.0 as f64 / 1e6,
        board.rules.edge_clearance.0 as f64 / 1e6,
        board.rules.via_diameter.0 as f64 / 1e6,
        board.rules.via_drill.0 as f64 / 1e6,
        board.rules.allow_via_in_pad,
    );
}

fn run_fixture(id: &str, board: &Board, skip_baseline: bool) {
    print_board_profile(id, board);

    // 1. Run pcb-router-grid baseline via PourPipeline (capturing the exact RouteSeed)
    let seed = if skip_baseline {
        println!("\n[1] BASELINE: skipped (--no-baseline); deriving simple zone skip_nets");
        let mut s = RouteSeed::default();
        for z in &board.zones {
            if !s.skip_nets.contains(&z.net) {
                s.skip_nets.push(z.net);
            }
        }
        s
    } else {
        let spy = SeedSpyRouter::new(GridRouter::new(GridConfig {
            emit_debug_overlay: false,
            ..GridConfig::default()
        }));
        let pipeline = PourPipeline::new(spy);
        let t0 = Instant::now();
        let grid_out = pipeline.route(board).expect("GridRouter baseline failed");
        let grid_wall_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let seed = pipeline
            .inner()
            .captured_seed
            .lock()
            .unwrap()
            .clone()
            .unwrap_or_default();
        let grid_drc = check_drc(board, &grid_out.solution);

        let grid_pops: u64 = grid_out
            .stats
            .notes
            .iter()
            .find_map(|n| {
                n.split_whitespace()
                    .find_map(|tok| tok.strip_prefix("astar_pops="))
                    .and_then(|v| v.parse::<u64>().ok())
            })
            .unwrap_or(0);
        let grid_heap_mb =
            grid_out.stats.estimated_heap_bytes.unwrap_or(0) as f64 / (1024.0 * 1024.0);
        let grid_ns_per_pop = if grid_pops > 0 {
            (grid_out.stats.elapsed_ms * 1e6) / grid_pops as f64
        } else {
            0.0
        };

        println!("\n[1] BASELINE: pcb-router-grid (via PourPipeline)");
        println!(
            "  wall={:.1}ms (router={:.1}ms) | iters={} | astar_pops={} ({:.0} ns/pop) | heap={:.2} MiB",
            grid_wall_ms,
            grid_out.stats.elapsed_ms,
            grid_out.stats.iterations,
            grid_pops,
            grid_ns_per_pop,
            grid_heap_mb
        );
        println!(
            "  DRC errors={} | routed_nets={}/{} | tracks={} | vias={} | wirelen={:.1}mm",
            grid_drc.error_count(),
            grid_drc.metrics.routed_nets,
            grid_drc.metrics.total_nets,
            grid_out.solution.tracks.len(),
            grid_out.solution.vias.len(),
            grid_drc.metrics.total_wirelength_mm
        );
        println!(
            "  Captured RouteSeed: skip_nets={}, locked_tracks={}, locked_vias={}, plane_trunks={}",
            seed.skip_nets.len(),
            seed.locked_tracks.len(),
            seed.locked_vias.len(),
            seed.plane_trunks.len()
        );
        seed
    };

    // Collect non-skipped routable nets and their MST 2-pin edges
    let skip_set: FxHashSet<NetId> = seed.skip_nets.iter().copied().collect();
    let mut active_nets: Vec<NetId> = board
        .nets
        .iter()
        .map(|n| n.id)
        .filter(|id| !skip_set.contains(id))
        .filter(|&id| board.pads_on_net(id).count() >= 2)
        .collect();
    // Sort shortest bbox perimeter first (deterministic)
    active_nets.sort_by_key(|&id| {
        let mut min_x = i64::MAX;
        let mut max_x = i64::MIN;
        let mut min_y = i64::MAX;
        let mut max_y = i64::MIN;
        for p in board.pads_on_net(id) {
            min_x = min_x.min(p.position.x.0);
            max_x = max_x.max(p.position.x.0);
            min_y = min_y.min(p.position.y.0);
            max_y = max_y.max(p.position.y.0);
        }
        ((max_x - min_x) + (max_y - min_y), id.0)
    });

    // 2. Hybrid C2 Static Pad Escape & Dense Channel Completeness (Isolation Test)
    println!("\n[2] HYBRID C2 ISOLATION TEST (Static Pad Escape + Channel Completeness)");
    let mut iso = HybridC2Proto::new(board, &seed, Nm::from_mm(3.0).0);
    let t_esc = Instant::now();
    let mut pad_escapes: FxHashMap<usize, Vec<PadEscape>> = FxHashMap::default();
    let mut full_w_pads = 0usize;
    let mut necked_pads = 0usize;
    let mut blocked_pads = 0usize;
    for &net_id in &active_nets {
        for (pi, pad) in board.pads.iter().enumerate() {
            if pad.net == Some(net_id) {
                let escs = iso.solve_pad_escapes(pi, net_id);
                if escs.is_empty() {
                    blocked_pads += 1;
                } else if escs.iter().any(|e| e.stubs.is_empty()) {
                    full_w_pads += 1;
                } else {
                    necked_pads += 1;
                }
                pad_escapes.insert(pi, escs);
            }
        }
    }
    let esc_ms = t_esc.elapsed().as_secs_f64() * 1000.0;
    println!(
        "  Pad escapes ({:.1}ms): full_width={}, necked={}, static_blocked={}",
        esc_ms, full_w_pads, necked_pads, blocked_pads
    );

    let t_iso = Instant::now();
    let mut total_edges = 0usize;
    let mut passed_edges = 0usize;
    let mut failed_edges: Vec<(NetId, String, String, &'static str, u64)> = Vec::new();
    let mut edge_pops: Vec<u64> = Vec::new();

    for &net_id in &active_nets {
        let mst = build_net_mst(board, net_id);
        for (pa, pb) in mst {
            total_edges += 1;
            let ea = &pad_escapes[&pa];
            let eb = &pad_escapes[&pb];
            match iso.route_two_pin(net_id, ea, eb, 10_000) {
                Ok((_, _, pops)) => {
                    passed_edges += 1;
                    edge_pops.push(pops);
                }
                Err((reason, pops)) => {
                    failed_edges.push((
                        net_id,
                        board.pads[pa].name.clone(),
                        board.pads[pb].name.clone(),
                        reason,
                        pops,
                    ));
                }
            }
        }
    }
    let iso_ms = t_iso.elapsed().as_secs_f64() * 1000.0;
    edge_pops.sort_unstable();
    let p50 = edge_pops.get(edge_pops.len() / 2).copied().unwrap_or(0);
    let p95 = edge_pops
        .get((edge_pops.len() * 95) / 100)
        .copied()
        .unwrap_or(0);
    let max_p = edge_pops.last().copied().unwrap_or(0);
    let avg_p = if !edge_pops.is_empty() {
        edge_pops.iter().sum::<u64>() as f64 / edge_pops.len() as f64
    } else {
        0.0
    };
    let ns_per_pop = if iso.telemetry.astar_pops > 0 {
        (iso_ms * 1e6) / iso.telemetry.astar_pops as f64
    } else {
        0.0
    };
    let q_ns_per_pop = if iso.telemetry.astar_pops > 0 {
        iso.telemetry.query_ns as f64 / iso.telemetry.astar_pops as f64
    } else {
        0.0
    };
    println!(
        "  MST edges: {}/{} passed ({:.2}%) in {:.1}ms",
        passed_edges,
        total_edges,
        if total_edges > 0 {
            passed_edges as f64 * 100.0 / total_edges as f64
        } else {
            100.0
        },
        iso_ms
    );
    println!(
        "  Pops: total={} | avg={:.1} p50={} p95={} max={} | {:.0} ns/pop (spatial+dist={:.0} ns/pop)",
        iso.telemetry.astar_pops, avg_p, p50, p95, max_p, ns_per_pop, q_ns_per_pop
    );
    println!(
        "  Queries: aabb={} | dist_calls={} ({:.1}/pop) | static_heap={:.2} MiB",
        iso.telemetry.aabb_queries,
        iso.telemetry.dist_calls,
        if iso.telemetry.astar_pops > 0 {
            iso.telemetry.dist_calls as f64 / iso.telemetry.astar_pops as f64
        } else {
            0.0
        },
        iso.static_idx.heap_bytes() as f64 / (1024.0 * 1024.0)
    );
    if !failed_edges.is_empty() {
        let pop_caps = failed_edges.iter().filter(|e| e.3 == "POP_CAP").count();
        let exhausted = failed_edges.iter().filter(|e| e.3 == "EXHAUSTED").count();
        println!(
            "  Failed isolation breakdown: POP_CAP={}, EXHAUSTED={} (sample up to 10):",
            pop_caps, exhausted
        );
        for (nid, a, b, reason, pops) in failed_edges.iter().take(10) {
            let nname = board.net(*nid).map(|n| n.name.as_str()).unwrap_or("?");
            println!("    net={nname} ({a} -> {b}) [{reason} pops={pops}]");
        }
    }

    // 3. Full-Board PathFinder Negotiated Congestion + Coarse Bin-Size Sweep (2 / 3 / 4 mm)
    println!("\n[3] HYBRID C2 FULL-BOARD PATHFINDER & COARSE BIN-GRID SWEEP");
    for bin_mm in [2.0f64, 3.0, 4.0] {
        let mut eng = HybridC2Proto::new(board, &seed, Nm::from_mm(bin_mm).0);
        let t_full = Instant::now();

        // Precompute escapes
        let mut escs: FxHashMap<usize, Vec<PadEscape>> = FxHashMap::default();
        for &net_id in &active_nets {
            for (pi, pad) in board.pads.iter().enumerate() {
                if pad.net == Some(net_id) {
                    escs.insert(pi, eng.solve_pad_escapes(pi, net_id));
                }
            }
        }

        // Per-net dynamic handles for rip-up-and-reroute
        let mut net_track_ids: FxHashMap<NetId, Vec<u32>> = FxHashMap::default();
        let mut net_via_ids: FxHashMap<NetId, Vec<u32>> = FxHashMap::default();

        let max_iters = 8u32;
        let mut final_iters = 0u32;
        let mut final_conflicts = 0u32;
        let mut unrouted_edges = 0usize;

        for iter in 1..=max_iters {
            final_iters = iter;
            eng.present_factor = 1.0 + (iter as f64) * 1.5;
            let mut iter_conflicts = 0u32;
            unrouted_edges = 0;

            for &net_id in &active_nets {
                // Rip up previous iteration's copper for this net
                if let Some(tids) = net_track_ids.remove(&net_id) {
                    for tid in tids {
                        eng.dyn_idx.remove_track(tid);
                    }
                }
                if let Some(vids) = net_via_ids.remove(&net_id) {
                    for vid in vids {
                        eng.dyn_idx.remove_via(vid);
                    }
                }

                let mst = build_net_mst(board, net_id);
                let mut new_tids = Vec::new();
                let mut new_vids = Vec::new();

                for (pa, pb) in mst {
                    let ea = &escs[&pa];
                    let eb = &escs[&pb];
                    if let Ok((segs, vias, _)) = eng.route_two_pin(net_id, ea, eb, 8_000) {
                        for (seg, w, li) in segs {
                            let (c, _, _) = eng.eval_segment_dynamic(seg, w, li, net_id);
                            if c > 0 {
                                iter_conflicts += c;
                            }
                            let tid = eng.dyn_idx.insert_track(seg, w, li, net_id);
                            new_tids.push(tid);
                        }
                        for vp in vias {
                            let (c, _) = eng.eval_via_dynamic(vp, net_id);
                            if c > 0 {
                                iter_conflicts += c;
                            }
                            let vid = eng.dyn_idx.insert_via(
                                vp,
                                board.rules.via_diameter,
                                board.rules.via_drill,
                                net_id,
                            );
                            new_vids.push(vid);
                        }
                    } else {
                        unrouted_edges += 1;
                    }
                }

                net_track_ids.insert(net_id, new_tids);
                net_via_ids.insert(net_id, new_vids);
            }

            final_conflicts = iter_conflicts;
            if iter_conflicts == 0 && unrouted_edges == 0 {
                break;
            }
            // Bump history on remaining alive tracks/vias that still participate in conflicts
            for dt in &mut eng.dyn_idx.tracks {
                if dt.alive {
                    dt.history += 0.5;
                }
            }
            for dv in &mut eng.dyn_idx.vias {
                if dv.alive {
                    dv.history += 0.5;
                }
            }
        }

        let full_ms = t_full.elapsed().as_secs_f64() * 1000.0;
        let peak_mb = eng.peak_heap_bytes() as f64 / (1024.0 * 1024.0);
        let dyn_mb = eng.dyn_idx.heap_bytes() as f64 / (1024.0 * 1024.0);
        let ns_pop = if eng.telemetry.astar_pops > 0 {
            (full_ms * 1e6) / eng.telemetry.astar_pops as f64
        } else {
            0.0
        };
        let q_ns_pop = if eng.telemetry.astar_pops > 0 {
            eng.telemetry.query_ns as f64 / eng.telemetry.astar_pops as f64
        } else {
            0.0
        };
        let avg_dyn_cands = if eng.telemetry.dyn_bin_queries > 0 {
            eng.telemetry.dyn_candidates as f64 / eng.telemetry.dyn_bin_queries as f64
        } else {
            0.0
        };

        // Emit solution & run real pcb-drc check on active nets (excluding skipped pour nets)
        let mut sol = RoutingSolution::default();
        sol.tracks.extend(seed.locked_tracks.iter().cloned());
        sol.vias.extend(seed.locked_vias.iter().cloned());
        for dt in &eng.dyn_idx.tracks {
            if dt.alive {
                sol.tracks.push(Track {
                    net: dt.net,
                    layer: board.layers[dt.layer_idx as usize].id,
                    width: dt.width,
                    start: dt.seg.start,
                    end: dt.seg.end,
                });
            }
        }
        for dv in &eng.dyn_idx.vias {
            if dv.alive {
                sol.vias.push(Via {
                    net: dv.net,
                    position: dv.pos,
                    diameter: dv.diameter,
                    drill: dv.drill,
                    start_layer: board.top_layer().unwrap(),
                    end_layer: board.bottom_layer().unwrap(),
                });
            }
        }
        let drc = check_drc(board, &sol);
        let non_conn_errors = drc
            .violations
            .iter()
            .filter(|v| !matches!(v.kind, pcb_drc::ViolationKind::UnconnectedNet { .. }))
            .count();

        println!(
            "  bin={:.0}mm ({}x{} bins): wall={:.1}ms | iters={} | pops={} ({:.0} ns/pop, query={:.0} ns/pop) | peak_heap={:.2} MiB (dyn={:.2} MiB)",
            bin_mm,
            eng.dyn_idx.nx,
            eng.dyn_idx.ny,
            full_ms,
            final_iters,
            eng.telemetry.astar_pops,
            ns_pop,
            q_ns_pop,
            peak_mb,
            dyn_mb
        );
        println!(
            "    dyn_queries={} (avg {:.1} cands/q) | dist_calls={} ({:.1}/pop) | unrouted_edges={} | conflicts={} | non_conn_drc={}",
            eng.telemetry.dyn_bin_queries,
            avg_dyn_cands,
            eng.telemetry.dist_calls,
            if eng.telemetry.astar_pops > 0 {
                eng.telemetry.dist_calls as f64 / eng.telemetry.astar_pops as f64
            } else {
                0.0
            },
            unrouted_edges,
            final_conflicts,
            non_conn_errors
        );
    }
}

fn main() {
    let mut skip_baseline = false;
    let mut filter: Vec<String> = Vec::new();
    for arg in std::env::args().skip(1) {
        if arg == "--no-baseline" {
            skip_baseline = true;
        } else {
            filter.push(arg);
        }
    }
    if filter.is_empty() {
        filter = vec!["drum_sequencer".to_string(), "combined_unit".to_string()];
    }

    let fixtures = load_kicad_fixtures_filtered(Path::new("fixtures/kicad"), &filter)
        .expect("failed to load KiCad fixtures");
    for fx in &fixtures {
        run_fixture(&fx.id, &fx.board, skip_baseline);
    }
}
