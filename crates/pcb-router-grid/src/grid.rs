use pcb_core::{Board, NetId, Nm, Point, Rect, RouteError};

use crate::GridConfig;
use crate::obstacles::PadObstacleGrid;

/// Bit flags packed into [`GridEngine::static_flags`].
pub(crate) const STATIC_TRACK_BLOCKED: u8 = 1 << 0;
pub(crate) const STATIC_VIA_BLOCKED: u8 = 1 << 1;
pub(crate) const STATIC_DIAG_SLASH_BLOCKED: u8 = 1 << 2;
pub(crate) const STATIC_DIAG_BSLASH_BLOCKED: u8 = 1 << 3;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct Cell {
    pub(crate) x: u32,
    pub(crate) y: u32,
    pub(crate) l: u8,
}

#[derive(Clone, Debug)]
pub(crate) struct NetRoute {
    pub(crate) net_id: NetId,
    /// Routed segment polylines: each polyline is a sequence of cells on paths connecting pads.
    pub(crate) paths: Vec<Vec<Cell>>,
    /// All cells occupied by tracks of this net (deduplicated).
    pub(crate) track_cells: Vec<usize>,
    /// All unit squares `(min_x, min_y, l)` occupied by `/` diagonal steps of this net (deduplicated).
    pub(crate) diag_slash_cells: Vec<usize>,
    /// All unit squares `(min_x, min_y, l)` occupied by `\` diagonal steps of this net (deduplicated).
    pub(crate) diag_bslash_cells: Vec<usize>,
    /// All `(x, y)` columns where this net placed a via (spanning layers).
    pub(crate) vias: Vec<(u32, u32, u8, u8)>,
}

#[derive(Copy, Clone, Debug)]
pub(crate) struct GridGeom {
    pub(crate) nx: u32,
    pub(crate) ny: u32,
    pub(crate) nl: u8,
    pub(crate) origin_x: i64,
    pub(crate) origin_y: i64,
    pub(crate) pitch: i64,
}

impl GridGeom {
    #[inline]
    pub(crate) fn total_cells(self) -> usize {
        (self.nx as usize) * (self.ny as usize) * (self.nl as usize)
    }

    #[inline]
    pub(crate) fn idx(self, x: u32, y: u32, l: u8) -> usize {
        ((l as usize) * (self.ny as usize) + (y as usize)) * (self.nx as usize) + (x as usize)
    }

    #[inline]
    pub(crate) fn cell_of(self, idx: usize) -> Cell {
        let plane = (self.nx as usize) * (self.ny as usize);
        let l = (idx / plane) as u8;
        let rem = idx % plane;
        let y = (rem / (self.nx as usize)) as u32;
        let x = (rem % (self.nx as usize)) as u32;
        Cell { x, y, l }
    }

    #[inline]
    pub(crate) fn cell_point(self, x: u32, y: u32) -> Point {
        Point::nm(
            self.origin_x + (x as i64) * self.pitch,
            self.origin_y + (y as i64) * self.pitch,
        )
    }

    #[inline]
    pub(crate) fn snap_point(self, p: Point) -> (u32, u32) {
        let gx = ((p.x.0 - self.origin_x) as f64 / self.pitch as f64).round() as i64;
        let gy = ((p.y.0 - self.origin_y) as f64 / self.pitch as f64).round() as i64;
        (
            gx.clamp(0, self.nx as i64 - 1) as u32,
            gy.clamp(0, self.ny as i64 - 1) as u32,
        )
    }

    #[inline]
    pub(crate) fn offset_xy(self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        let nx = x as i32 + dx;
        let ny = y as i32 + dy;
        if nx >= 0 && ny >= 0 && (nx as u32) < self.nx && (ny as u32) < self.ny {
            Some((nx as u32, ny as u32))
        } else {
            None
        }
    }

    /// Offset `(x, y)` to a valid diagonal unit square lower-left corner `(sx, sy)`
    /// requiring `sx + 1 < nx` and `sy + 1 < ny`.
    #[inline]
    pub(crate) fn offset_diag_xy(self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        let sx = x as i32 + dx;
        let sy = y as i32 + dy;
        if sx >= 0 && sy >= 0 && (sx as u32) + 1 < self.nx && (sy as u32) + 1 < self.ny {
            Some((sx as u32, sy as u32))
        } else {
            None
        }
    }

    #[inline]
    pub(crate) fn bbox_cell_range(self, bbox: Rect, reach_nm: f64) -> (u32, u32, u32, u32) {
        let max_reach = (reach_nm + self.pitch as f64).ceil() as i64;
        let x0 = (bbox.min.x.0 - max_reach - self.origin_x)
            .div_euclid(self.pitch)
            .clamp(0, self.nx as i64 - 1) as u32;
        let x1 = ((bbox.max.x.0 + max_reach - self.origin_x).div_euclid(self.pitch) + 1)
            .clamp(0, self.nx as i64 - 1) as u32;
        let y0 = (bbox.min.y.0 - max_reach - self.origin_y)
            .div_euclid(self.pitch)
            .clamp(0, self.ny as i64 - 1) as u32;
        let y1 = ((bbox.max.y.0 + max_reach - self.origin_y).div_euclid(self.pitch) + 1)
            .clamp(0, self.ny as i64 - 1) as u32;
        (x0, x1, y0, y1)
    }
}

pub(crate) struct GridEngine<'a> {
    pub(crate) board: &'a Board,
    pub(crate) cfg: &'a GridConfig,
    pub(crate) geom: GridGeom,
    /// Shared reference-counted pad obstacles and pre-indexed net pad lists.
    pub(crate) pad_obstacles: PadObstacleGrid,
    /// Bit-packed static obstacle flags (`STATIC_TRACK_BLOCKED`, `STATIC_VIA_BLOCKED`,
    /// `STATIC_DIAG_SLASH_BLOCKED`, `STATIC_DIAG_BSLASH_BLOCKED`).
    pub(crate) static_flags: Vec<u8>,
    /// Precomputed halo offsets `(dx, dy)` for track-to-track clearance.
    pub(crate) halo_tt: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` for track-to-via clearance.
    pub(crate) halo_tv: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` for via-to-via clearance.
    pub(crate) halo_vv: Vec<(i32, i32)>,
    /// Precomputed exact segment-to-point halos for `/` and `\` diagonal edges vs tracks/vias.
    pub(crate) halo_slash_to_track: Vec<(i32, i32)>,
    pub(crate) halo_track_to_slash: Vec<(i32, i32)>,
    pub(crate) halo_bslash_to_track: Vec<(i32, i32)>,
    pub(crate) halo_track_to_bslash: Vec<(i32, i32)>,
    pub(crate) halo_slash_to_via: Vec<(i32, i32)>,
    pub(crate) halo_via_to_slash: Vec<(i32, i32)>,
    pub(crate) halo_bslash_to_via: Vec<(i32, i32)>,
    pub(crate) halo_via_to_bslash: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` (excluding `(0, 0)`) for same-net via drill overlap.
    pub(crate) halo_via_drill: Vec<(i32, i32)>,
    /// Present occupancy count for track placement at `idx`.
    pub(crate) occ_track: Vec<u16>,
    /// Present occupancy count for via placement at `idx`.
    pub(crate) occ_via: Vec<u16>,
    /// Present occupancy count for `/` diagonal steps in unit square `sq`.
    pub(crate) occ_diag_slash: Vec<u16>,
    /// Present occupancy count for `\` diagonal steps in unit square `sq`.
    pub(crate) occ_diag_bslash: Vec<u16>,
    /// Accumulated PathFinder history cost at `idx` (tracks and vias).
    pub(crate) history: Vec<u32>,
    /// Accumulated PathFinder history cost for diagonal steps in unit square `sq`.
    pub(crate) history_diag: Vec<u32>,
    /// Reusable A* scratch buffers (`parent` packed to `u32`, sentinel `u32::MAX`).
    pub(crate) g_score: Vec<u32>,
    pub(crate) parent: Vec<u32>,
    pub(crate) seen_gen: Vec<u32>,
    pub(crate) cur_gen: u32,
}

impl<'a> GridEngine<'a> {
    pub(crate) fn new(board: &'a Board, cfg: &'a GridConfig) -> Result<Self, RouteError> {
        let pitch = cfg.pitch.0;
        if pitch <= 0 {
            return Err(RouteError::InvalidBoard(
                "grid pitch must be positive".into(),
            ));
        }
        let nl = board.layers.len() as u8;
        let nx = ((board.outline.width().0 / pitch) + 1) as u32;
        let ny = ((board.outline.height().0 / pitch) + 1) as u32;
        let geom = GridGeom {
            nx,
            ny,
            nl,
            origin_x: board.outline.min.x.0,
            origin_y: board.outline.min.y.0,
            pitch,
        };
        let total = geom.total_cells();
        if total == 0 || total > 20_000_000 {
            return Err(RouteError::Unsupported(format!(
                "grid dimensions {nx}x{ny}x{nl} ({total} cells) out of supported range"
            )));
        }

        let max_trace_w = board
            .nets
            .iter()
            .filter_map(|n| n.trace_width)
            .fold(board.rules.trace_width, Nm::max);
        let max_clr = board
            .nets
            .iter()
            .filter_map(|n| n.clearance)
            .fold(board.rules.clearance, Nm::max);
        let via_d = board.rules.via_diameter;

        let req_tt = (max_trace_w.0 + max_clr.0) as f64;
        let req_tv = via_d.half_f64() + max_trace_w.half_f64() + max_clr.0 as f64;
        let req_vv = (via_d.0 + max_clr.0) as f64;

        let pitch_f = pitch as f64;
        let halo_tt = build_disk_halo(req_tt, pitch_f);
        let halo_tv = build_disk_halo(req_tv, pitch_f);
        let halo_vv = build_disk_halo(req_vv, pitch_f);
        let halo_slash_to_track = build_diag_to_point_halo(req_tt, pitch_f, true);
        let halo_track_to_slash = invert_halo(&halo_slash_to_track);
        let halo_bslash_to_track = build_diag_to_point_halo(req_tt, pitch_f, false);
        let halo_track_to_bslash = invert_halo(&halo_bslash_to_track);
        let halo_slash_to_via = build_diag_to_point_halo(req_tv, pitch_f, true);
        let halo_via_to_slash = invert_halo(&halo_slash_to_via);
        let halo_bslash_to_via = build_diag_to_point_halo(req_tv, pitch_f, false);
        let halo_via_to_bslash = invert_halo(&halo_bslash_to_via);
        let mut halo_via_drill = build_disk_halo(board.rules.via_drill.0 as f64, pitch_f);
        halo_via_drill.retain(|&(dx, dy)| dx != 0 || dy != 0);

        let pad_obstacles = PadObstacleGrid::new(geom, board)?;

        let mut engine = Self {
            board,
            cfg,
            geom,
            pad_obstacles,
            static_flags: vec![0; total],
            halo_tt,
            halo_tv,
            halo_vv,
            halo_slash_to_track,
            halo_track_to_slash,
            halo_bslash_to_track,
            halo_track_to_bslash,
            halo_slash_to_via,
            halo_via_to_slash,
            halo_bslash_to_via,
            halo_via_to_bslash,
            halo_via_drill,
            occ_track: vec![0; total],
            occ_via: vec![0; total],
            occ_diag_slash: vec![0; total],
            occ_diag_bslash: vec![0; total],
            history: vec![0; total],
            history_diag: vec![0; total],
            g_score: vec![u32::MAX; total],
            parent: vec![u32::MAX; total],
            seen_gen: vec![0; total],
            cur_gen: 0,
        };

        engine.populate_static_obstacles(max_trace_w, via_d);
        Ok(engine)
    }

    #[inline]
    pub(crate) fn is_static_track_blocked(&self, idx: usize) -> bool {
        (self.static_flags[idx] & STATIC_TRACK_BLOCKED) != 0
    }

    #[inline]
    pub(crate) fn is_static_via_blocked(&self, idx: usize) -> bool {
        (self.static_flags[idx] & STATIC_VIA_BLOCKED) != 0
    }

    #[inline]
    pub(crate) fn is_static_diag_blocked(&self, sq: usize, is_slash: bool) -> bool {
        let mask = if is_slash {
            STATIC_DIAG_SLASH_BLOCKED
        } else {
            STATIC_DIAG_BSLASH_BLOCKED
        };
        (self.static_flags[sq] & mask) != 0
    }

    /// Deterministic structural heap usage across all owned buffers in bytes.
    pub(crate) fn heap_bytes(&self) -> usize {
        let halo_entry = std::mem::size_of::<(i32, i32)>();
        self.pad_obstacles.heap_bytes()
            + self.static_flags.capacity() * std::mem::size_of::<u8>()
            + (self.halo_tt.capacity()
                + self.halo_tv.capacity()
                + self.halo_vv.capacity()
                + self.halo_slash_to_track.capacity()
                + self.halo_track_to_slash.capacity()
                + self.halo_bslash_to_track.capacity()
                + self.halo_track_to_bslash.capacity()
                + self.halo_slash_to_via.capacity()
                + self.halo_via_to_slash.capacity()
                + self.halo_bslash_to_via.capacity()
                + self.halo_via_to_bslash.capacity()
                + self.halo_via_drill.capacity())
                * halo_entry
            + self.occ_track.capacity() * std::mem::size_of::<u16>()
            + self.occ_via.capacity() * std::mem::size_of::<u16>()
            + self.occ_diag_slash.capacity() * std::mem::size_of::<u16>()
            + self.occ_diag_bslash.capacity() * std::mem::size_of::<u16>()
            + self.history.capacity() * std::mem::size_of::<u32>()
            + self.history_diag.capacity() * std::mem::size_of::<u32>()
            + self.g_score.capacity() * std::mem::size_of::<u32>()
            + self.parent.capacity() * std::mem::size_of::<u32>()
            + self.seen_gen.capacity() * std::mem::size_of::<u32>()
    }

    #[inline]
    pub(crate) fn idx(&self, x: u32, y: u32, l: u8) -> usize {
        self.geom.idx(x, y, l)
    }

    #[inline]
    pub(crate) fn cell_of(&self, idx: usize) -> Cell {
        self.geom.cell_of(idx)
    }

    #[inline]
    pub(crate) fn cell_point(&self, x: u32, y: u32) -> Point {
        self.geom.cell_point(x, y)
    }

    #[inline]
    pub(crate) fn snap_point(&self, p: Point) -> (u32, u32) {
        self.geom.snap_point(p)
    }

    /// Stamp (+1) or unstamp (-1) a routed net's clearance halos into the PathFinder occupancy grids.
    pub(crate) fn stamp_net(&mut self, route: &NetRoute, delta: i32) {
        let apply = |grid: &mut [u16], idx: usize, delta: i32| {
            if delta > 0 {
                grid[idx] = grid[idx].saturating_add(1);
            } else {
                grid[idx] = grid[idx].saturating_sub(1);
            }
        };

        // Mark track, via, and directional diagonal occupancy using deduplicated cell stamps
        // per net so a net never double-counts its own halo cells.
        let mut stamped_t = Vec::new();
        let mut stamped_v = Vec::new();
        let mut stamped_slash = Vec::new();
        let mut stamped_bslash = Vec::new();

        for &idx in &route.track_cells {
            let c = self.cell_of(idx);
            for &(dx, dy) in &self.halo_tt {
                if let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) {
                    stamped_t.push(self.idx(nx, ny, c.l));
                }
            }
            for &(dx, dy) in &self.halo_tv {
                if let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) {
                    stamped_v.push(self.idx(nx, ny, c.l));
                }
            }
            for &(dx, dy) in &self.halo_track_to_slash {
                if let Some((sx, sy)) = self.geom.offset_diag_xy(c.x, c.y, dx, dy) {
                    stamped_slash.push(self.idx(sx, sy, c.l));
                }
            }
            for &(dx, dy) in &self.halo_track_to_bslash {
                if let Some((sx, sy)) = self.geom.offset_diag_xy(c.x, c.y, dx, dy) {
                    stamped_bslash.push(self.idx(sx, sy, c.l));
                }
            }
        }

        for &sq in &route.diag_slash_cells {
            // Self-occupancy + same-square opposite-diagonal X-crossing protection.
            stamped_slash.push(sq);
            stamped_bslash.push(sq);
            let c = self.cell_of(sq);
            for &(dx, dy) in &self.halo_slash_to_track {
                if let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) {
                    stamped_t.push(self.idx(nx, ny, c.l));
                }
            }
            for &(dx, dy) in &self.halo_slash_to_via {
                if let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) {
                    stamped_v.push(self.idx(nx, ny, c.l));
                }
            }
        }

        for &sq in &route.diag_bslash_cells {
            // Self-occupancy + same-square opposite-diagonal X-crossing protection.
            stamped_slash.push(sq);
            stamped_bslash.push(sq);
            let c = self.cell_of(sq);
            for &(dx, dy) in &self.halo_bslash_to_track {
                if let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) {
                    stamped_t.push(self.idx(nx, ny, c.l));
                }
            }
            for &(dx, dy) in &self.halo_bslash_to_via {
                if let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) {
                    stamped_v.push(self.idx(nx, ny, c.l));
                }
            }
        }

        for &(vx, vy, l_lo, l_hi) in &route.vias {
            for l in l_lo..=l_hi {
                for &(dx, dy) in &self.halo_tv {
                    if let Some((nx, ny)) = self.offset_xy(vx, vy, dx, dy) {
                        stamped_t.push(self.idx(nx, ny, l));
                    }
                }
                for &(dx, dy) in &self.halo_vv {
                    if let Some((nx, ny)) = self.offset_xy(vx, vy, dx, dy) {
                        stamped_v.push(self.idx(nx, ny, l));
                    }
                }
                for &(dx, dy) in &self.halo_via_to_slash {
                    if let Some((sx, sy)) = self.geom.offset_diag_xy(vx, vy, dx, dy) {
                        stamped_slash.push(self.idx(sx, sy, l));
                    }
                }
                for &(dx, dy) in &self.halo_via_to_bslash {
                    if let Some((sx, sy)) = self.geom.offset_diag_xy(vx, vy, dx, dy) {
                        stamped_bslash.push(self.idx(sx, sy, l));
                    }
                }
            }
        }

        stamped_t.sort_unstable();
        stamped_t.dedup();
        for id in stamped_t {
            apply(&mut self.occ_track, id, delta);
        }

        stamped_v.sort_unstable();
        stamped_v.dedup();
        for id in stamped_v {
            apply(&mut self.occ_via, id, delta);
        }

        stamped_slash.sort_unstable();
        stamped_slash.dedup();
        for sq in stamped_slash {
            apply(&mut self.occ_diag_slash, sq, delta);
        }

        stamped_bslash.sort_unstable();
        stamped_bslash.dedup();
        for sq in stamped_bslash {
            apply(&mut self.occ_diag_bslash, sq, delta);
        }
    }

    #[inline]
    pub(crate) fn offset_xy(&self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        self.geom.offset_xy(x, y, dx, dy)
    }

    pub(crate) fn has_conflict(&self, route: &NetRoute) -> bool {
        for &idx in &route.track_cells {
            if self.occ_track[idx] > 1 {
                return true;
            }
        }
        for &sq in &route.diag_slash_cells {
            if self.occ_diag_slash[sq] > 1 {
                return true;
            }
        }
        for &sq in &route.diag_bslash_cells {
            if self.occ_diag_bslash[sq] > 1 {
                return true;
            }
        }
        for &(vx, vy, l_lo, l_hi) in &route.vias {
            for l in l_lo..=l_hi {
                if self.occ_via[self.idx(vx, vy, l)] > 1 {
                    return true;
                }
            }
        }
        false
    }
}

/// Precompute all integer grid offsets `(dx, dy)` whose Euclidean distance in nm is
/// strictly less than `required_nm`.
pub(crate) fn build_disk_halo(required_nm: f64, pitch_nm: f64) -> Vec<(i32, i32)> {
    let r = (required_nm / pitch_nm).ceil() as i32;
    let req_sq = required_nm * required_nm;
    let mut offsets = Vec::new();
    for dy in -r..=r {
        for dx in -r..=r {
            let dist_sq = ((dx as f64) * pitch_nm).powi(2) + ((dy as f64) * pitch_nm).powi(2);
            if dist_sq + 1.0 < req_sq {
                offsets.push((dx, dy));
            }
        }
    }
    offsets
}

/// Precompute all integer offsets `(dx, dy)` from a diagonal unit square's lower-left corner
/// `(sx, sy)` to a grid point `(sx + dx, sy + dy)` whose exact Euclidean distance to the
/// unit diagonal segment is strictly less than `required_nm`.
///
/// - `is_slash = true`: `/` segment from `(0, 0)` to `(1, 1)` in pitch units.
/// - `is_slash = false`: `\` segment from `(1, 0)` to `(0, 1)` in pitch units.
pub(crate) fn build_diag_to_point_halo(
    required_nm: f64,
    pitch_nm: f64,
    is_slash: bool,
) -> Vec<(i32, i32)> {
    let r = (required_nm / pitch_nm).ceil() as i32 + 1;
    let req_sq = required_nm * required_nm;
    let pitch_sq = pitch_nm * pitch_nm;
    let mut offsets = Vec::new();
    for dy in -r..=(r + 1) {
        for dx in -r..=(r + 1) {
            let u = dx as f64;
            let v = dy as f64;
            let dist_sq_units = if is_slash {
                let t = (0.5 * (u + v)).clamp(0.0, 1.0);
                (u - t) * (u - t) + (v - t) * (v - t)
            } else {
                let t = (0.5 * (1.0 - u + v)).clamp(0.0, 1.0);
                let cx = 1.0 - t;
                let cy = t;
                (u - cx) * (u - cx) + (v - cy) * (v - cy)
            };
            let dist_sq = dist_sq_units * pitch_sq;
            if dist_sq + 1.0 < req_sq {
                offsets.push((dx, dy));
            }
        }
    }
    offsets
}

/// Negate offsets to invert a `diag-square -> point` halo into the exact symmetric
/// `point -> diag-square` halo.
pub(crate) fn invert_halo(halo: &[(i32, i32)]) -> Vec<(i32, i32)> {
    halo.iter().map(|&(dx, dy)| (-dx, -dy)).collect()
}

pub(crate) fn net_bbox_perimeter(board: &Board, pad_indices: &[usize]) -> i64 {
    let mut min_x = i64::MAX;
    let mut max_x = i64::MIN;
    let mut min_y = i64::MAX;
    let mut max_y = i64::MIN;
    for &pad_idx in pad_indices {
        let pad = &board.pads[pad_idx];
        min_x = min_x.min(pad.position.x.0);
        max_x = max_x.max(pad.position.x.0);
        min_y = min_y.min(pad.position.y.0);
        max_y = max_y.max(pad.position.y.0);
    }
    if min_x > max_x {
        0
    } else {
        (max_x - min_x) + (max_y - min_y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::GridRouter;
    use pcb_core::{LayerId, Router};

    #[test]
    fn memory_scales_independently_of_net_count_on_fixed_grid() {
        let cfg = GridConfig::default(); // 0.25 mm pitch
        // 99 * 0.25 mm = 24.75 mm -> nx = 100, ny = 100, nl = 2 => 20,000 cells.
        let build_fixed_grid_board = |net_count: usize| -> Board {
            let mut b = Board::builder(
                format!("scale_{net_count}"),
                Rect::from_mm(0.0, 0.0, 24.75, 24.75),
            )
            .layers(2);
            for i in 0..net_count {
                let net = b.add_net(format!("N{i}"));
                let col = (i % 20) as f64;
                let row = (i / 20) as f64;
                let x = 1.0 + col * 1.1;
                let y = 1.0 + row * 2.0;
                b.add_smd_circle_pad(
                    format!("P{i}_A"),
                    Point::mm(x, y),
                    Nm::from_mm(0.4),
                    LayerId(0),
                    Some(net),
                );
                b.add_smd_circle_pad(
                    format!("P{i}_B"),
                    Point::mm(x + 0.5, y + 0.5),
                    Nm::from_mm(0.4),
                    LayerId(1),
                    Some(net),
                );
            }
            let board = b.build();
            board
                .validate()
                .expect("synthetic scaling board must validate");
            board
        };

        let board_2 = build_fixed_grid_board(2);
        let board_200 = build_fixed_grid_board(200);
        let engine_2 = GridEngine::new(&board_2, &cfg).expect("engine 2");
        let engine_200 = GridEngine::new(&board_200, &cfg).expect("engine 200");

        assert_eq!(engine_2.geom.nx, 100);
        assert_eq!(engine_2.geom.ny, 100);
        assert_eq!(engine_2.geom.nl, 2);
        assert_eq!(engine_200.geom.nx, 100);
        assert_eq!(engine_200.geom.ny, 100);
        assert_eq!(engine_200.geom.nl, 2);

        let engine_delta = engine_200.heap_bytes() - engine_2.heap_bytes();
        let pad_grid_delta =
            engine_200.pad_obstacles.heap_bytes() - engine_2.pad_obstacles.heap_bytes();
        assert!(
            engine_delta <= 64 * 1024,
            "expected GridEngine 200-vs-2 net delta <= 64 KiB, got {engine_delta} B"
        );
        assert!(
            pad_grid_delta <= 64 * 1024,
            "expected PadObstacleGrid 200-vs-2 net delta <= 64 KiB, got {pad_grid_delta} B"
        );
    }

    #[test]
    fn memory_combined_unit_scale_stays_under_budget() {
        // Synthetic 270x108 mm, 4-layer, 312-net board at default 0.25 mm pitch (~1.87M cells).
        let mut b =
            Board::builder("combined_unit_synth", Rect::from_mm(0.0, 0.0, 270.0, 108.0)).layers(4);
        for i in 0..312usize {
            let net = b.add_net(format!("N{i}"));
            let col = (i % 26) as f64;
            let row = (i / 26) as f64;
            let x = 5.0 + col * 10.0;
            let y = 5.0 + row * 8.0;
            b.add_smd_circle_pad(
                format!("P{i}_A"),
                Point::mm(x, y),
                Nm::from_mm(0.8),
                LayerId(0),
                Some(net),
            );
            b.add_smd_circle_pad(
                format!("P{i}_B"),
                Point::mm(x + 3.0, y + 2.0),
                Nm::from_mm(0.8),
                LayerId(3),
                Some(net),
            );
        }
        let board = b.build();
        board
            .validate()
            .expect("synthetic combined_unit board must validate");

        let cfg = GridConfig::default();
        let engine = GridEngine::new(&board, &cfg).expect("engine init");
        assert_eq!(engine.geom.nx, 1081);
        assert_eq!(engine.geom.ny, 433);
        assert_eq!(engine.geom.nl, 4);

        let pad_bytes = engine.pad_obstacles.heap_bytes();
        let total_bytes = engine.heap_bytes();
        assert!(
            pad_bytes <= 64 * 1024 * 1024,
            "PadObstacleGrid heap_bytes ({pad_bytes} B) exceeded 64 MiB cap"
        );
        assert!(
            total_bytes <= 512 * 1024 * 1024,
            "GridEngine heap_bytes ({total_bytes} B) exceeded 512 MiB cap"
        );
    }

    #[test]
    fn grid_geom_helpers_halo_perimeter_and_router_name() {
        assert_eq!(GridRouter::default().name(), "grid-pathfinder");

        let geom = GridGeom {
            origin_x: 1_000_000,
            origin_y: 2_000_000,
            pitch: 500_000,
            nx: 20,
            ny: 10,
            nl: 2,
        };
        // snap_point rounds to nearest grid cell and clamps to [0, nx-1] x [0, ny-1]
        assert_eq!(geom.snap_point(Point::nm(2_200_000, 3_600_000)), (2, 3));
        assert_eq!(geom.snap_point(Point::nm(0, 0)), (0, 0));
        assert_eq!(geom.snap_point(Point::nm(50_000_000, 50_000_000)), (19, 9));

        // offset_xy checks all 4 boundary conditions
        assert_eq!(geom.offset_xy(5, 4, 2, -1), Some((7, 3)));
        assert_eq!(geom.offset_xy(0, 4, -1, 0), None);
        assert_eq!(geom.offset_xy(5, 0, 0, -1), None);
        assert_eq!(geom.offset_xy(19, 4, 1, 0), None);
        assert_eq!(geom.offset_xy(5, 9, 0, 1), None);

        // bbox_cell_range maps a non-origin Rect + reach into clamped half-open cell ranges
        let rect = Rect::new(
            Point::nm(3_000_000, 3_500_000),
            Point::nm(5_000_000, 4_500_000),
        );
        let (x0, x1, y0, y1) = geom.bbox_cell_range(rect, 500_000.0);
        assert_eq!((x0, x1, y0, y1), (2, 11, 1, 8));

        // build_disk_halo returns symmetric Euclidean disk offsets with strict `< required_nm`
        let halo_exact = build_disk_halo(1_000_000.0, 500_000.0);
        assert!(halo_exact.contains(&(0, 0)));
        assert!(halo_exact.contains(&(1, 1)));
        assert!(!halo_exact.contains(&(2, 0)));
        let halo = build_disk_halo(1_050_000.0, 500_000.0);
        assert!(halo.contains(&(2, 0)));
        assert!(halo.contains(&(-2, 0)));
        assert!(halo.contains(&(0, 2)));
        assert!(!halo.contains(&(2, 1)));

        // net_bbox_perimeter computes half-perimeter (dx + dy) of pad positions
        let mut b = Board::builder("perim", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 3.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 8.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        assert_eq!(net_bbox_perimeter(&board, &[0, 1]), 13_000_000);
        assert_eq!(net_bbox_perimeter(&board, &[]), 0);
    }

    #[test]
    fn diag_halo_symmetry_and_x_crossing_conflict_detection() {
        // Pitch = 0.50 mm, trace_width = 0.15 mm, clearance = 0.15 mm -> req_tt = 0.30 mm < 0.353 mm (pitch / sqrt(2)).
        // Endpoints do NOT conflict across the square, so only same-square X-crossing catches it!
        let mut b = Board::builder("diag_x", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(1);
        b = b.rules(pcb_core::DesignRules {
            trace_width: Nm::from_mm(0.15),
            clearance: Nm::from_mm(0.15),
            ..Default::default()
        });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).expect("engine");

        let sq = engine.idx(6, 6, 0);
        let r_slash = NetRoute {
            net_id: n1,
            paths: vec![],
            track_cells: vec![engine.idx(6, 6, 0), engine.idx(7, 7, 0)],
            diag_slash_cells: vec![sq],
            diag_bslash_cells: vec![],
            vias: vec![],
        };
        let r_bslash = NetRoute {
            net_id: n2,
            paths: vec![],
            track_cells: vec![engine.idx(7, 6, 0), engine.idx(6, 7, 0)],
            diag_slash_cells: vec![],
            diag_bslash_cells: vec![sq],
            vias: vec![],
        };

        engine.stamp_net(&r_slash, 1);
        assert!(!engine.has_conflict(&r_slash));
        assert_eq!(engine.occ_diag_slash[sq], 1);
        assert_eq!(engine.occ_diag_bslash[sq], 1);

        engine.stamp_net(&r_bslash, 1);
        assert!(
            engine.has_conflict(&r_slash),
            "slash route must detect X-crossing"
        );
        assert!(
            engine.has_conflict(&r_bslash),
            "bslash route must detect X-crossing"
        );

        engine.stamp_net(&r_bslash, -1);
        engine.stamp_net(&r_slash, -1);
        assert_eq!(engine.occ_diag_slash[sq], 0);
        assert_eq!(engine.occ_diag_bslash[sq], 0);
    }
}
