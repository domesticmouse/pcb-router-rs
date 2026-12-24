use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashSet};
use std::time::Instant;

use pcb_core::distance::{
    pad_to_pad_distance_nm, point_to_board_margin_nm, point_to_keepout_distance_nm,
    point_to_pad_distance_nm,
};
use pcb_core::{
    Board, DebugLayer, DebugOverlay, DebugPrimitive, Layer, LayerId, NetId, Nm, Pad, Point, Rect,
    RouteError, RouteOutput, RouteStats, Router, RoutingSolution, Track, Via,
};

/// Contact tolerance (10 nm) matching `pcb_drc::connectivity` for direct pad-to-pad contact.
const CONTACT_EPS_NM: f64 = 10.0;

/// Configuration parameters for [`GridRouter`].
#[derive(Clone, Debug)]
pub struct GridConfig {
    /// Grid cell spacing (pitch). Smaller values increase precision at higher CPU/memory cost.
    pub pitch: Nm,
    /// Maximum PathFinder negotiation iterations before giving up.
    pub max_iterations: u32,
    /// Base cost of a single orthogonal grid step (in internal cost units).
    pub ortho_cost: u32,
    /// Base cost of a single 45-degree diagonal step (~sqrt(2) * ortho_cost).
    pub diag_cost: u32,
    /// Penalty for switching layers via a plated via.
    pub via_cost: u32,
    /// Slight penalty for turning/changing direction to encourage straight runs.
    pub bend_cost: u32,
    /// Slight directional preference (horizontal on even layers, vertical on odd layers).
    pub layer_bias_cost: u32,
    /// Emit PathFinder congestion history heatmap in `RouteOutput::debug`.
    pub emit_debug_overlay: bool,
}

impl Default for GridConfig {
    fn default() -> Self {
        Self {
            pitch: Nm::from_um(250), // 0.25 mm
            max_iterations: 40,
            ortho_cost: 100,
            diag_cost: 141,
            via_cost: 900,
            bend_cost: 20,
            layer_bias_cost: 15,
            emit_debug_overlay: true,
        }
    }
}

/// Multi-layer octilinear grid A\* PCB router using PathFinder negotiated congestion.
#[derive(Clone, Debug, Default)]
pub struct GridRouter {
    pub config: GridConfig,
}

impl GridRouter {
    pub fn new(config: GridConfig) -> Self {
        Self { config }
    }
}

impl Router for GridRouter {
    fn name(&self) -> &str {
        "grid-pathfinder"
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        let start = Instant::now();
        board.validate()?;

        let mut engine = GridEngine::new(board, &self.config)?;
        let (solution, iterations, debug) = engine.run()?;
        let estimated_heap_bytes = Some(engine.heap_bytes() as u64);

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms: start.elapsed().as_secs_f64() * 1000.0,
                iterations,
                estimated_heap_bytes,
                notes: vec![format!(
                    "grid={}x{}x{} pitch={}",
                    engine.geom.nx, engine.geom.ny, engine.geom.nl, self.config.pitch
                )],
            },
            debug,
        })
    }
}

// 8 planar octilinear directions: E, NE, N, NW, W, SW, S, SE
const DIRS: [(i32, i32); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct Cell {
    x: u32,
    y: u32,
    l: u8,
}

#[derive(Clone, Debug)]
struct NetRoute {
    net_id: NetId,
    /// Routed segment polylines: each polyline is a sequence of cells on paths connecting pads.
    paths: Vec<Vec<Cell>>,
    /// All cells occupied by tracks of this net (deduplicated).
    track_cells: Vec<usize>,
    /// All `(x, y)` columns where this net placed a via (spanning layers).
    vias: Vec<(u32, u32, u8, u8)>,
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct HeapItem {
    f: u32,
    g: u32,
    idx: usize,
    dir: u8, // 0..8 for planar direction, 8 for start/via
}

impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .cmp(&self.f)
            .then_with(|| other.g.cmp(&self.g))
            .then_with(|| other.idx.cmp(&self.idx))
    }
}

impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Copy, Clone, Debug)]
struct GridGeom {
    nx: u32,
    ny: u32,
    nl: u8,
    origin_x: i64,
    origin_y: i64,
    pitch: i64,
}

impl GridGeom {
    #[inline]
    fn total_cells(self) -> usize {
        (self.nx as usize) * (self.ny as usize) * (self.nl as usize)
    }

    #[inline]
    fn idx(self, x: u32, y: u32, l: u8) -> usize {
        ((l as usize) * (self.ny as usize) + (y as usize)) * (self.nx as usize) + (x as usize)
    }

    #[inline]
    fn cell_of(self, idx: usize) -> Cell {
        let plane = (self.nx as usize) * (self.ny as usize);
        let l = (idx / plane) as u8;
        let rem = idx % plane;
        let y = (rem / (self.nx as usize)) as u32;
        let x = (rem % (self.nx as usize)) as u32;
        Cell { x, y, l }
    }

    #[inline]
    fn cell_point(self, x: u32, y: u32) -> Point {
        Point::nm(
            self.origin_x + (x as i64) * self.pitch,
            self.origin_y + (y as i64) * self.pitch,
        )
    }

    #[inline]
    fn snap_point(self, p: Point) -> (u32, u32) {
        let gx = ((p.x.0 - self.origin_x) as f64 / self.pitch as f64).round() as i64;
        let gy = ((p.y.0 - self.origin_y) as f64 / self.pitch as f64).round() as i64;
        (
            gx.clamp(0, self.nx as i64 - 1) as u32,
            gy.clamp(0, self.ny as i64 - 1) as u32,
        )
    }

    #[inline]
    fn offset_xy(self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        let nx = x as i32 + dx;
        let ny = y as i32 + dy;
        if nx >= 0 && ny >= 0 && (nx as u32) < self.nx && (ny as u32) < self.ny {
            Some((nx as u32, ny as u32))
        } else {
            None
        }
    }

    #[inline]
    fn bbox_cell_range(self, bbox: Rect, reach_nm: f64) -> (u32, u32, u32, u32) {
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

#[inline]
fn inc_refcount(grid: &mut [u16], idx: usize, kind: &str) -> Result<(), RouteError> {
    grid[idx] = grid[idx].checked_add(1).ok_or_else(|| {
        RouteError::Unsupported(format!(
            "pad obstacle {kind} reference count overflow at cell {idx} (exceeds u16::MAX)"
        ))
    })?;
    Ok(())
}

#[inline]
fn dec_refcount(grid: &mut [u16], idx: usize) {
    debug_assert!(
        grid[idx] > 0,
        "pad obstacle reference count underflow at cell {idx}"
    );
    grid[idx] -= 1;
}

/// Collect stackup layer indices in `0..geom.nl` covered by `pad.layers`.
#[inline]
fn pad_layer_indices(geom: GridGeom, board: &Board, pad: &Pad, out: &mut [u8; 256]) -> usize {
    let mut count = 0usize;
    for l in 0..geom.nl {
        if pad.layers.contains(board.layers[l as usize].id) {
            out[count] = l;
            count += 1;
        }
    }
    count
}

/// Deterministic base-rule pad cell visitor shared across initial stamping, active-net
/// unstamping, and active-net restamping so all three visit the exact same cell set.
fn visit_pad_base_cells(
    geom: GridGeom,
    board: &Board,
    pad: &Pad,
    pad_clr: Nm,
    mut f: impl FnMut(usize, bool, bool) -> Result<(), RouteError>,
) -> Result<(), RouteError> {
    let base_half_t = board.rules.trace_width.half_f64();
    let half_v = board.rules.via_diameter.half_f64();
    let clr = pad_clr.0 as f64;
    let base_req_t = base_half_t + clr;
    let base_req_v = half_v + clr;

    let mut layer_indices = [0u8; 256];
    let layer_count = pad_layer_indices(geom, board, pad, &mut layer_indices);
    if layer_count == 0 {
        return Ok(());
    }

    let (x0, x1, y0, y1) = geom.bbox_cell_range(pad.bbox(), base_req_v.max(base_req_t));
    for y in y0..=y1 {
        for x in x0..=x1 {
            let pt = geom.cell_point(x, y);
            let d = point_to_pad_distance_nm(pt, pad);
            let blocks_track = d < base_req_t;
            let blocks_via = d < base_req_v;
            if blocks_track || blocks_via {
                for &l in &layer_indices[..layer_count] {
                    let id = geom.idx(x, y, l);
                    f(id, blocks_track, blocks_via)?;
                }
            }
        }
    }
    Ok(())
}

struct NetPadEntry {
    net_id: NetId,
    trace_width: Nm,
    clearance: Nm,
    pad_indices: Vec<usize>,
}

/// Shared `O(Grid)` reference-counted pad-obstacle grid with pre-indexed `pads_by_net`
/// and reversible per-net override and same-net via-halo scratch buffers.
struct PadObstacleGrid {
    /// Reference-counted track blocking occupancy from base pads and active overrides.
    pad_occ_track: Vec<u16>,
    /// Reference-counted via blocking occupancy from base pads, active overrides, and same-net via halos.
    pad_occ_via: Vec<u16>,
    /// Pre-indexed pad indices and effective rules per net, sorted by `NetId`.
    pads_by_net: Vec<NetPadEntry>,
    /// Reusable scratch list of track cells temporarily stamped for wider/higher-clearance overrides.
    temp_override_track: Vec<usize>,
    /// Reusable scratch list of via cells temporarily stamped for higher-clearance overrides.
    temp_override_via: Vec<usize>,
    /// Reusable scratch list of via cells temporarily stamped for same-net multi-pin via drill halos.
    temp_via_stamps: Vec<usize>,
}

impl PadObstacleGrid {
    fn new(geom: GridGeom, board: &Board) -> Result<Self, RouteError> {
        let total = geom.total_cells();
        let mut pads_by_net: Vec<NetPadEntry> = board
            .nets
            .iter()
            .map(|n| NetPadEntry {
                net_id: n.id,
                trace_width: n.trace_width.unwrap_or(board.rules.trace_width),
                clearance: board.rules.clearance.max(n.clearance.unwrap_or(Nm::ZERO)),
                pad_indices: Vec::new(),
            })
            .collect();
        pads_by_net.sort_unstable_by_key(|e| e.net_id);

        for (pad_idx, pad) in board.pads.iter().enumerate() {
            if let Some(net_id) = pad.net
                && let Ok(slot) = pads_by_net.binary_search_by_key(&net_id, |e| e.net_id)
            {
                pads_by_net[slot].pad_indices.push(pad_idx);
            }
        }

        let mut grid = Self {
            pad_occ_track: vec![0; total],
            pad_occ_via: vec![0; total],
            pads_by_net,
            temp_override_track: Vec::new(),
            temp_override_via: Vec::new(),
            temp_via_stamps: Vec::new(),
        };

        // Stamp every pad (including unconnected `pad.net == None` and single-pad nets) once at base rules.
        for pad in &board.pads {
            let pad_clr = pad
                .net
                .and_then(|nid| grid.net_entry(nid).map(|e| e.clearance))
                .unwrap_or(board.rules.clearance);
            visit_pad_base_cells(geom, board, pad, pad_clr, |id, bt, bv| {
                if bt {
                    inc_refcount(&mut grid.pad_occ_track, id, "track")?;
                }
                if bv {
                    inc_refcount(&mut grid.pad_occ_via, id, "via")?;
                }
                Ok(())
            })?;
        }

        Ok(grid)
    }

    #[inline]
    fn net_slot(&self, net_id: NetId) -> Option<usize> {
        self.pads_by_net
            .binary_search_by_key(&net_id, |e| e.net_id)
            .ok()
    }

    #[inline]
    fn net_entry(&self, net_id: NetId) -> Option<&NetPadEntry> {
        self.net_slot(net_id).map(|slot| &self.pads_by_net[slot])
    }

    #[inline]
    fn pad_indices(&self, net_id: NetId) -> &[usize] {
        self.net_entry(net_id)
            .map_or(&[], |e| e.pad_indices.as_slice())
    }

    #[inline]
    fn is_track_blocked(&self, idx: usize, track_override: Option<&[bool]>) -> bool {
        match track_override {
            Some(mask) => mask[idx],
            None => self.pad_occ_track[idx] > 0,
        }
    }

    #[inline]
    fn is_via_blocked(&self, idx: usize) -> bool {
        self.pad_occ_via[idx] > 0
    }

    /// Prepare obstacle state for routing `net_id`: unstamp active net's own pads and
    /// apply any wider/higher-clearance annular rings (or build a transient track-only mask
    /// for neckdown nets). Rolls back cleanly on error so grids remain bit-for-bit unchanged.
    fn begin_net(
        &mut self,
        geom: GridGeom,
        board: &Board,
        net_id: NetId,
    ) -> Result<Option<Vec<bool>>, RouteError> {
        debug_assert!(self.temp_override_track.is_empty());
        debug_assert!(self.temp_override_via.is_empty());
        debug_assert!(self.temp_via_stamps.is_empty());

        self.unstamp_net_pads(geom, board, net_id);

        match self.apply_net_overrides(geom, board, net_id) {
            Ok(track_override) => Ok(track_override),
            Err(err) => {
                self.end_net(geom, board, net_id);
                Err(err)
            }
        }
    }

    /// Unconditionally undo all temporary via halos, override rings, and active-net
    /// unstamping so `pad_occ_track` and `pad_occ_via` return to their exact initial state.
    fn end_net(&mut self, geom: GridGeom, board: &Board, net_id: NetId) {
        for id in self.temp_via_stamps.drain(..) {
            dec_refcount(&mut self.pad_occ_via, id);
        }
        for id in self.temp_override_via.drain(..) {
            dec_refcount(&mut self.pad_occ_via, id);
        }
        for id in self.temp_override_track.drain(..) {
            dec_refcount(&mut self.pad_occ_track, id);
        }
        self.restamp_net_pads(geom, board, net_id);
    }

    fn unstamp_net_pads(&mut self, geom: GridGeom, board: &Board, net_id: NetId) {
        let Some(slot) = self.net_slot(net_id) else {
            return;
        };
        let pad_clr = self.pads_by_net[slot].clearance;
        let pad_count = self.pads_by_net[slot].pad_indices.len();
        for i in 0..pad_count {
            let pad_idx = self.pads_by_net[slot].pad_indices[i];
            let pad = &board.pads[pad_idx];
            let _ = visit_pad_base_cells(geom, board, pad, pad_clr, |id, bt, bv| {
                if bt {
                    dec_refcount(&mut self.pad_occ_track, id);
                }
                if bv {
                    dec_refcount(&mut self.pad_occ_via, id);
                }
                Ok(())
            });
        }
    }

    fn restamp_net_pads(&mut self, geom: GridGeom, board: &Board, net_id: NetId) {
        let Some(slot) = self.net_slot(net_id) else {
            return;
        };
        let pad_clr = self.pads_by_net[slot].clearance;
        let pad_count = self.pads_by_net[slot].pad_indices.len();
        for i in 0..pad_count {
            let pad_idx = self.pads_by_net[slot].pad_indices[i];
            let pad = &board.pads[pad_idx];
            let _ = visit_pad_base_cells(geom, board, pad, pad_clr, |id, bt, bv| {
                if bt {
                    let next = self.pad_occ_track[id].checked_add(1).expect(
                        "restamp_net_pads track count cannot overflow after matching unstamp",
                    );
                    self.pad_occ_track[id] = next;
                }
                if bv {
                    let next = self.pad_occ_via[id].checked_add(1).expect(
                        "restamp_net_pads via count cannot overflow after matching unstamp",
                    );
                    self.pad_occ_via[id] = next;
                }
                Ok(())
            });
        }
    }

    fn apply_net_overrides(
        &mut self,
        geom: GridGeom,
        board: &Board,
        net_id: NetId,
    ) -> Result<Option<Vec<bool>>, RouteError> {
        let base_trace_w = board.rules.trace_width;
        let base_clr = board.rules.clearance;
        let (active_trace_w, active_clr) = match self.net_entry(net_id) {
            Some(entry) => (entry.trace_width, entry.clearance),
            None => (base_trace_w, base_clr),
        };

        let is_neckdown = active_trace_w < base_trace_w;
        let is_wider = active_trace_w > base_trace_w;
        let is_higher_clr = active_clr > base_clr;

        if !is_neckdown && !is_wider && !is_higher_clr {
            return Ok(None);
        }

        let base_half_t = base_trace_w.half_f64();
        let active_half_t = active_trace_w.half_f64();
        let half_v = board.rules.via_diameter.half_f64();
        let mut layer_indices = [0u8; 256];

        if is_neckdown {
            // Neckdown override net: pad_occ_via stays unified (plus any additive outer via ring
            // when active_clr > rules.clearance), while tracks use a transient exact mask.
            let mut track_mask = vec![false; geom.total_cells()];

            for pad in &board.pads {
                if pad.net == Some(net_id) {
                    continue;
                }
                let layer_count = pad_layer_indices(geom, board, pad, &mut layer_indices);
                if layer_count == 0 {
                    continue;
                }

                let pad_clr = pad
                    .net
                    .and_then(|nid| self.net_entry(nid).map(|e| e.clearance))
                    .unwrap_or(base_clr);
                let eff_clr = active_clr.max(pad_clr);

                let req_t = active_half_t + eff_clr.0 as f64;
                let base_req_v = half_v + pad_clr.0 as f64;
                let override_req_v = half_v + eff_clr.0 as f64;
                let need_via_ring = override_req_v > base_req_v;

                let max_req = if need_via_ring {
                    req_t.max(override_req_v)
                } else {
                    req_t
                };
                let (x0, x1, y0, y1) = geom.bbox_cell_range(pad.bbox(), max_req);

                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = geom.cell_point(x, y);
                        let d = point_to_pad_distance_nm(pt, pad);
                        let block_t = d < req_t;
                        let ring_v = need_via_ring && d >= base_req_v && d < override_req_v;
                        if block_t || ring_v {
                            for &l in &layer_indices[..layer_count] {
                                let id = geom.idx(x, y, l);
                                if block_t {
                                    track_mask[id] = true;
                                }
                                if ring_v {
                                    inc_refcount(&mut self.pad_occ_via, id, "via")?;
                                    self.temp_override_via.push(id);
                                }
                            }
                        }
                    }
                }
            }

            return Ok(Some(track_mask));
        }

        // Wider trace_width and/or higher clearance: stamp only the outer annular rings
        // `[base_req_t, override_req_t)` and `[base_req_v, override_req_v)`.
        for pad in &board.pads {
            if pad.net == Some(net_id) {
                continue;
            }
            let pad_clr = pad
                .net
                .and_then(|nid| self.net_entry(nid).map(|e| e.clearance))
                .unwrap_or(base_clr);
            let eff_clr = active_clr.max(pad_clr);

            let base_req_t = base_half_t + pad_clr.0 as f64;
            let override_req_t = active_half_t + eff_clr.0 as f64;
            let need_track_ring = override_req_t > base_req_t;

            let base_req_v = half_v + pad_clr.0 as f64;
            let override_req_v = half_v + eff_clr.0 as f64;
            let need_via_ring = override_req_v > base_req_v;

            if !need_track_ring && !need_via_ring {
                continue;
            }

            let layer_count = pad_layer_indices(geom, board, pad, &mut layer_indices);
            if layer_count == 0 {
                continue;
            }

            let max_req = match (need_track_ring, need_via_ring) {
                (true, true) => override_req_t.max(override_req_v),
                (true, false) => override_req_t,
                (false, true) => override_req_v,
                (false, false) => unreachable!(),
            };
            let (x0, x1, y0, y1) = geom.bbox_cell_range(pad.bbox(), max_req);

            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = geom.cell_point(x, y);
                    let d = point_to_pad_distance_nm(pt, pad);
                    let ring_t = need_track_ring && d >= base_req_t && d < override_req_t;
                    let ring_v = need_via_ring && d >= base_req_v && d < override_req_v;
                    if ring_t || ring_v {
                        for &l in &layer_indices[..layer_count] {
                            let id = geom.idx(x, y, l);
                            if ring_t {
                                inc_refcount(&mut self.pad_occ_track, id, "track")?;
                                self.temp_override_track.push(id);
                            }
                            if ring_v {
                                inc_refcount(&mut self.pad_occ_via, id, "via")?;
                                self.temp_override_via.push(id);
                            }
                        }
                    }
                }
            }
        }

        Ok(None)
    }

    /// Temporarily stamp `+1` into `pad_occ_via` over `halo_via_drill` (excluding `(0, 0)`)
    /// on the newly covered layers in `span.0..=span.1`, recording each stamped cell for rollback.
    fn stamp_temp_via_halo(
        &mut self,
        geom: GridGeom,
        halo_via_drill: &[(i32, i32)],
        xy: (u32, u32),
        span: (u8, u8),
        already_stamped: &[bool; 256],
    ) -> Result<(), RouteError> {
        for &(dx, dy) in halo_via_drill {
            if let Some((nx, ny)) = geom.offset_xy(xy.0, xy.1, dx, dy) {
                for l in span.0..=span.1 {
                    if already_stamped[l as usize] {
                        continue;
                    }
                    let id = geom.idx(nx, ny, l);
                    inc_refcount(&mut self.pad_occ_via, id, "via")?;
                    self.temp_via_stamps.push(id);
                }
            }
        }
        Ok(())
    }

    /// Deterministic structural heap usage across all owned buffers in bytes.
    fn heap_bytes(&self) -> usize {
        let pads_by_net_inner: usize = self
            .pads_by_net
            .iter()
            .map(|e| e.pad_indices.capacity() * std::mem::size_of::<usize>())
            .sum();
        self.pad_occ_track.capacity() * std::mem::size_of::<u16>()
            + self.pad_occ_via.capacity() * std::mem::size_of::<u16>()
            + self.pads_by_net.capacity() * std::mem::size_of::<NetPadEntry>()
            + pads_by_net_inner
            + self.temp_override_track.capacity() * std::mem::size_of::<usize>()
            + self.temp_override_via.capacity() * std::mem::size_of::<usize>()
            + self.temp_via_stamps.capacity() * std::mem::size_of::<usize>()
    }
}

struct GridEngine<'a> {
    board: &'a Board,
    cfg: &'a GridConfig,
    geom: GridGeom,
    /// Shared reference-counted pad obstacles and pre-indexed net pad lists.
    pad_obstacles: PadObstacleGrid,
    /// Static obstacles (board edge + keepouts) blocking track centers.
    static_track_blocked: Vec<bool>,
    /// Static obstacles (board edge, keepouts, drilled THT barrels, and disallowed SMD via-in-pad zones)
    /// blocking via centers at `(x, y, l)`.
    static_via_blocked: Vec<bool>,
    /// Precomputed halo offsets `(dx, dy)` for track-to-track clearance.
    halo_tt: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` for track-to-via clearance.
    halo_tv: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` for via-to-via clearance.
    halo_vv: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` (excluding `(0, 0)`) for same-net via drill overlap.
    halo_via_drill: Vec<(i32, i32)>,
    /// Present occupancy count for track placement at `idx`.
    occ_track: Vec<u16>,
    /// Present occupancy count for via placement at `idx`.
    occ_via: Vec<u16>,
    /// Accumulated PathFinder history cost at `idx`.
    history: Vec<u32>,
    /// Reusable A* scratch buffers.
    g_score: Vec<u32>,
    parent: Vec<usize>,
    seen_gen: Vec<u32>,
    cur_gen: u32,
}

impl<'a> GridEngine<'a> {
    fn new(board: &'a Board, cfg: &'a GridConfig) -> Result<Self, RouteError> {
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

        // Compute Euclidean halo offsets so center-to-center distance >= required clearance
        // even for parallel 45-degree segments.
        let req_tt = (max_trace_w.0 + max_clr.0) as f64;
        let req_tv = via_d.half_f64() + max_trace_w.half_f64() + max_clr.0 as f64;
        let req_vv = (via_d.0 + max_clr.0) as f64;

        let halo_tt = build_disk_halo(req_tt, pitch as f64);
        let halo_tv = build_disk_halo(req_tv, pitch as f64);
        let halo_vv = build_disk_halo(req_vv, pitch as f64);
        let mut halo_via_drill = build_disk_halo(board.rules.via_drill.0 as f64, pitch as f64);
        halo_via_drill.retain(|&(dx, dy)| dx != 0 || dy != 0);

        let pad_obstacles = PadObstacleGrid::new(geom, board)?;

        let mut engine = Self {
            board,
            cfg,
            geom,
            pad_obstacles,
            static_track_blocked: vec![false; total],
            static_via_blocked: vec![false; total],
            halo_tt,
            halo_tv,
            halo_vv,
            halo_via_drill,
            occ_track: vec![0; total],
            occ_via: vec![0; total],
            history: vec![0; total],
            g_score: vec![u32::MAX; total],
            parent: vec![usize::MAX; total],
            seen_gen: vec![0; total],
            cur_gen: 0,
        };

        engine.populate_static_obstacles(max_trace_w, via_d);
        Ok(engine)
    }

    /// Deterministic structural heap usage across all owned buffers in bytes.
    fn heap_bytes(&self) -> usize {
        self.pad_obstacles.heap_bytes()
            + self.static_track_blocked.capacity() * std::mem::size_of::<bool>()
            + self.static_via_blocked.capacity() * std::mem::size_of::<bool>()
            + self.halo_tt.capacity() * std::mem::size_of::<(i32, i32)>()
            + self.halo_tv.capacity() * std::mem::size_of::<(i32, i32)>()
            + self.halo_vv.capacity() * std::mem::size_of::<(i32, i32)>()
            + self.halo_via_drill.capacity() * std::mem::size_of::<(i32, i32)>()
            + self.occ_track.capacity() * std::mem::size_of::<u16>()
            + self.occ_via.capacity() * std::mem::size_of::<u16>()
            + self.history.capacity() * std::mem::size_of::<u32>()
            + self.g_score.capacity() * std::mem::size_of::<u32>()
            + self.parent.capacity() * std::mem::size_of::<usize>()
            + self.seen_gen.capacity() * std::mem::size_of::<u32>()
    }

    #[inline]
    fn idx(&self, x: u32, y: u32, l: u8) -> usize {
        self.geom.idx(x, y, l)
    }

    #[inline]
    fn cell_of(&self, idx: usize) -> Cell {
        self.geom.cell_of(idx)
    }

    #[inline]
    fn cell_point(&self, x: u32, y: u32) -> Point {
        self.geom.cell_point(x, y)
    }

    #[inline]
    fn snap_point(&self, p: Point) -> (u32, u32) {
        self.geom.snap_point(p)
    }

    fn populate_static_obstacles(&mut self, max_trace_w: Nm, via_d: Nm) {
        let half_t = max_trace_w.half_f64();
        let half_v = via_d.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        let edge_v = self.board.rules.edge_clearance.0 as f64 + half_v;

        for y in 0..self.geom.ny {
            for x in 0..self.geom.nx {
                let pt = self.cell_point(x, y);

                // Compute signed margin to board outer boundary & cutouts once per (x, y).
                let margin = point_to_board_margin_nm(pt, self.board);
                let edge_block_t = margin < edge_t;
                let edge_block_v = margin < edge_v;

                for l in 0..self.geom.nl {
                    let id = self.idx(x, y, l);
                    if edge_block_t {
                        self.static_track_blocked[id] = true;
                    }
                    if edge_block_v {
                        self.static_via_blocked[id] = true;
                    }
                }
            }
        }

        // Stamp keepouts only within their bounding box for speed on large boards.
        let keepout_reach = half_v.max(half_t);
        for ko in &self.board.keepouts {
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(ko.rect, keepout_reach);

            for l in 0..self.geom.nl {
                let layer_id = self.board.layers[l as usize].id;
                if !ko.layers.contains(layer_id) {
                    continue;
                }
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = self.cell_point(x, y);
                        let d = point_to_keepout_distance_nm(pt, ko);
                        let id = self.idx(x, y, l);
                        if d < half_t {
                            self.static_track_blocked[id] = true;
                        }
                        if d < half_v {
                            self.static_via_blocked[id] = true;
                        }
                    }
                }
            }
        }

        // Unconditionally block vias across ALL layers wherever a via drill would overlap
        // any drilled pad's through-board barrel (ignores allow_via_in_pad and pad.layers,
        // while keeping tracks unblocked for same-net pads).
        let half_via_drill = self.board.rules.via_drill.half_f64();
        for pad in &self.board.pads {
            let Some(pad_drill) = pad.drill else {
                continue;
            };
            let block_dist = half_via_drill + pad_drill.half_f64() + 1.0;
            let center_rect = Rect::new(pad.position, pad.position);
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(center_rect, block_dist);

            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = self.cell_point(x, y);
                    if pt.distance_nm(pad.position) < block_dist {
                        for l in 0..self.geom.nl {
                            let id = self.idx(x, y, l);
                            self.static_via_blocked[id] = true;
                        }
                    }
                }
            }
        }

        // When via-in-pad is disallowed, permanently block vias overlapping any Surface-Mount Pad
        // (SMD) on its copper layers so unstamping the active net preserves via-in-pad rules.
        if !self.board.rules.allow_via_in_pad {
            let smd_via_block = half_v + 1.0;
            let mut layer_indices = [0u8; 256];
            for pad in &self.board.pads {
                if !pad.is_smd() {
                    continue;
                }
                let layer_count = pad_layer_indices(self.geom, self.board, pad, &mut layer_indices);
                if layer_count == 0 {
                    continue;
                }
                let (x0, x1, y0, y1) = self.geom.bbox_cell_range(pad.bbox(), smd_via_block);

                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = self.cell_point(x, y);
                        if point_to_pad_distance_nm(pt, pad) < smd_via_block {
                            for &l in &layer_indices[..layer_count] {
                                let id = self.idx(x, y, l);
                                self.static_via_blocked[id] = true;
                            }
                        }
                    }
                }
            }
        }
    }

    /// Stamp (+1) or unstamp (-1) a routed net's clearance halos into the PathFinder occupancy grids.
    fn stamp_net(&mut self, route: &NetRoute, delta: i32) {
        let apply = |grid: &mut [u16], idx: usize, delta: i32| {
            if delta > 0 {
                grid[idx] = grid[idx].saturating_add(1);
            } else {
                grid[idx] = grid[idx].saturating_sub(1);
            }
        };

        // Mark track occupancy using deduplicated cell stamps per net so a net
        // doesn't double-count its own halo cells.
        let mut stamped_t = Vec::new();
        let mut stamped_v = Vec::new();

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
    }

    #[inline]
    fn offset_xy(&self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        self.geom.offset_xy(x, y, dx, dy)
    }

    fn has_conflict(&self, route: &NetRoute) -> bool {
        for &idx in &route.track_cells {
            if self.occ_track[idx] > 1 {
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

    fn run(&mut self) -> Result<(RoutingSolution, u32, DebugOverlay), RouteError> {
        // Order nets by ascending bounding-box span (shorter nets first, longer nets adapt).
        let mut net_order: Vec<NetId> = self
            .board
            .nets
            .iter()
            .filter(|n| self.pad_obstacles.pad_indices(n.id).len() >= 2)
            .map(|n| n.id)
            .collect();
        net_order
            .sort_by_key(|&id| net_bbox_perimeter(self.board, self.pad_obstacles.pad_indices(id)));

        let mut routes: Vec<Option<NetRoute>> = vec![None; net_order.len()];
        let mut iterations = 0u32;

        for iter in 1..=self.cfg.max_iterations {
            iterations = iter;
            // Escalate present-congestion penalty each PathFinder iteration.
            let present_penalty: u32 = 400 + (iter - 1) * 350;
            let mut any_rerouted = false;

            for (ni, &net_id) in net_order.iter().enumerate() {
                let needs_route = match &routes[ni] {
                    None => true,
                    Some(existing) => self.has_conflict(existing),
                };
                if !needs_route {
                    continue;
                }
                any_rerouted = true;

                if let Some(old) = routes[ni].take() {
                    self.stamp_net(&old, -1);
                }

                let routed = self.route_net(net_id, present_penalty)?;
                self.stamp_net(&routed, 1);
                routes[ni] = Some(routed);
            }

            // Check convergence across all nets.
            let mut congested_cells = Vec::new();
            for route in routes.iter().flatten() {
                for &idx in &route.track_cells {
                    if self.occ_track[idx] > 1 {
                        congested_cells.push(idx);
                    }
                }
                for &(vx, vy, l_lo, l_hi) in &route.vias {
                    for l in l_lo..=l_hi {
                        let id = self.idx(vx, vy, l);
                        if self.occ_via[id] > 1 {
                            congested_cells.push(id);
                        }
                    }
                }
            }

            if congested_cells.is_empty() || !any_rerouted {
                break;
            }

            congested_cells.sort_unstable();
            congested_cells.dedup();
            let hist_inc = 250 + iter * 100;
            for idx in congested_cells {
                self.history[idx] = self.history[idx].saturating_add(hist_inc);
            }
        }

        // Convert grid routes into simplified continuous geometry (`Track` + `Via`).
        let mut solution = RoutingSolution::new();
        for route in routes.into_iter().flatten() {
            self.emit_net_geometry(&route, &mut solution);
        }

        let debug = if self.cfg.emit_debug_overlay {
            self.build_debug_overlay()
        } else {
            DebugOverlay::new()
        };

        Ok((solution, iterations, debug))
    }

    fn route_net(&mut self, net_id: NetId, present_penalty: u32) -> Result<NetRoute, RouteError> {
        let pads: Vec<&'a Pad> = self
            .pad_obstacles
            .pad_indices(net_id)
            .iter()
            .map(|&idx| &self.board.pads[idx])
            .collect();
        if pads.len() < 2 {
            return Ok(NetRoute {
                net_id,
                paths: Vec::new(),
                track_cells: Vec::new(),
                vias: Vec::new(),
            });
        }

        // Pre-group directly touching same-net pads into initial connected components
        // using the exact same shared-layer + 10 nm contact rule as `pcb_drc::connectivity`.
        let components = group_touching_pads(&pads, &self.board.layers);
        if components.len() < 2 {
            return Ok(NetRoute {
                net_id,
                paths: Vec::new(),
                track_cells: Vec::new(),
                vias: Vec::new(),
            });
        }

        let neckdown_track_mask = self
            .pad_obstacles
            .begin_net(self.geom, self.board, net_id)?;
        let res = self.route_net_components(
            net_id,
            &pads,
            &components,
            neckdown_track_mask.as_deref(),
            present_penalty,
        );
        self.pad_obstacles.end_net(self.geom, self.board, net_id);
        res
    }

    fn route_net_components(
        &mut self,
        net_id: NetId,
        pads: &[&Pad],
        components: &[Vec<usize>],
        track_override: Option<&[bool]>,
        present_penalty: u32,
    ) -> Result<NetRoute, RouteError> {
        // Build Prim's MST order of disconnected pad components so multi-pin nets connect cleanly.
        let mut connected = vec![false; components.len()];
        connected[0] = true;
        let mut order: Vec<usize> = vec![0];
        for _ in 1..components.len() {
            let mut best_d = f64::INFINITY;
            let mut best_j = 0;
            for (ci, comp_i) in components.iter().enumerate() {
                if !connected[ci] {
                    continue;
                }
                for (cj, comp_j) in components.iter().enumerate() {
                    if connected[cj] {
                        continue;
                    }
                    for &pi in comp_i {
                        for &pj in comp_j {
                            let d = pads[pi].position.distance_nm(pads[pj].position);
                            if d < best_d {
                                best_d = d;
                                best_j = cj;
                            }
                        }
                    }
                }
            }
            connected[best_j] = true;
            order.push(best_j);
        }

        // Seed tree with the entire starting component's grid cells across valid copper layers.
        let mut tree_cells: Vec<usize> = self.component_cells(pads, &components[order[0]]);
        let mut tree_set: HashSet<usize> = tree_cells.iter().copied().collect();
        let mut paths: Vec<Vec<Cell>> = Vec::new();
        let mut track_cells: Vec<usize> = Vec::new();
        let mut vias: Vec<(u32, u32, u8, u8)> = Vec::new();

        for (step, &comp_idx) in order[1..].iter().enumerate() {
            let targets = self.component_cells(pads, &components[comp_idx]);
            let has_more_components = step + 2 < order.len();
            let path = self.astar_search(&tree_cells, &targets, track_override, present_penalty)?;

            for w in path.windows(2) {
                let a = w[0];
                let b = w[1];
                if a.l != b.l {
                    let span = if self.board.rules.allow_blind_buried_vias {
                        (a.l.min(b.l), a.l.max(b.l))
                    } else {
                        (0, self.geom.nl - 1)
                    };
                    let (merged_lo, merged_hi, already_stamped) =
                        merge_coaxial_via(&mut vias, a.x, a.y, span);

                    // Seed every track-unblocked spanned cell `(a.x, a.y, sl)` in
                    // `merged_lo..=merged_hi` into `tree_cells` so subsequent inner-layer pins
                    // can tap this via barrel at `g = 0` with zero extra vias.
                    for sl in merged_lo..=merged_hi {
                        let sidx = self.idx(a.x, a.y, sl);
                        if !self.static_track_blocked[sidx]
                            && !self.pad_obstacles.is_track_blocked(sidx, track_override)
                            && tree_set.insert(sidx)
                        {
                            tree_cells.push(sidx);
                        }
                    }

                    // Block adjacent cells within drill diameter on the newly covered layers in
                    // `merged_lo..=merged_hi` so subsequent components cannot place an
                    // overlapping-span drill hole while still allowing disjoint blind/buried vias.
                    if has_more_components {
                        self.pad_obstacles.stamp_temp_via_halo(
                            self.geom,
                            &self.halo_via_drill,
                            (a.x, a.y),
                            (merged_lo, merged_hi),
                            &already_stamped,
                        )?;
                    }
                }
            }
            for &cell in &path {
                let id = self.idx(cell.x, cell.y, cell.l);
                if tree_set.insert(id) {
                    tree_cells.push(id);
                }
                track_cells.push(id);
            }
            for &id in &targets {
                if tree_set.insert(id) {
                    tree_cells.push(id);
                }
            }
            paths.push(path);
        }

        track_cells.sort_unstable();
        track_cells.dedup();
        vias.sort_unstable();
        vias.dedup();

        Ok(NetRoute {
            net_id,
            paths,
            track_cells,
            vias,
        })
    }

    fn component_cells(&self, pads: &[&Pad], component: &[usize]) -> Vec<usize> {
        let mut cells = Vec::new();
        for &pad_idx in component {
            cells.extend(self.pad_cells(pads[pad_idx]));
        }
        cells.sort_unstable();
        cells.dedup();
        cells
    }

    fn pad_cells(&self, pad: &Pad) -> Vec<usize> {
        let (gx, gy) = self.snap_point(pad.position);
        let mut cells = Vec::new();
        for l in 0..self.geom.nl {
            let lid = self.board.layers[l as usize].id;
            if pad.layers.contains(lid) {
                cells.push(self.idx(gx, gy, l));
            }
        }
        cells
    }

    fn astar_search(
        &mut self,
        sources: &[usize],
        targets: &[usize],
        track_override: Option<&[bool]>,
        present_penalty: u32,
    ) -> Result<Vec<Cell>, RouteError> {
        self.cur_gen = self.cur_gen.wrapping_add(1);
        if self.cur_gen == 0 {
            self.seen_gen.fill(0);
            self.cur_gen = 1;
        }
        let epoch = self.cur_gen;

        let target_coords: Vec<Cell> = targets.iter().map(|&id| self.cell_of(id)).collect();
        let heuristic = |c: Cell| -> u32 {
            let mut best = u32::MAX;
            for tc in &target_coords {
                let dx = c.x.abs_diff(tc.x);
                let dy = c.y.abs_diff(tc.y);
                let dmin = dx.min(dy);
                let dmax = dx.max(dy);
                let planar = dmin * self.cfg.diag_cost + (dmax - dmin) * self.cfg.ortho_cost;
                let layer_pen = if c.l == tc.l { 0 } else { self.cfg.via_cost };
                best = best.min(planar + layer_pen);
            }
            best
        };

        let mut heap = BinaryHeap::new();
        for &src in sources {
            if self.seen_gen[src] == epoch {
                continue;
            }
            self.seen_gen[src] = epoch;
            self.g_score[src] = 0;
            self.parent[src] = usize::MAX;
            let c = self.cell_of(src);
            heap.push(HeapItem {
                f: heuristic(c),
                g: 0,
                idx: src,
                dir: 8,
            });
        }

        while let Some(item) = heap.pop() {
            if item.g > self.g_score[item.idx] {
                continue;
            }
            if targets.contains(&item.idx) {
                // Reconstruct path from target back to source.
                let mut rev = Vec::new();
                let mut cur = item.idx;
                while cur != usize::MAX {
                    rev.push(self.cell_of(cur));
                    cur = self.parent[cur];
                }
                rev.reverse();
                return Ok(rev);
            }

            let c = self.cell_of(item.idx);

            // 1. Planar octilinear moves on current layer `c.l`.
            for (dir_i, &(dx, dy)) in DIRS.iter().enumerate() {
                let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) else {
                    continue;
                };
                let nidx = self.idx(nx, ny, c.l);
                let is_target = targets.contains(&nidx);

                if !is_target
                    && (self.static_track_blocked[nidx]
                        || self.pad_obstacles.is_track_blocked(nidx, track_override))
                {
                    continue;
                }

                // Prevent diagonal corner-cutting across static obstacles or foreign pads.
                if dx != 0 && dy != 0 {
                    let s1 = self.idx((c.x as i32 + dx) as u32, c.y, c.l);
                    let s2 = self.idx(c.x, (c.y as i32 + dy) as u32, c.l);
                    if self.static_track_blocked[s1]
                        || self.static_track_blocked[s2]
                        || self.pad_obstacles.is_track_blocked(s1, track_override)
                        || self.pad_obstacles.is_track_blocked(s2, track_override)
                    {
                        continue;
                    }
                }

                let mut step_cost = if dx != 0 && dy != 0 {
                    self.cfg.diag_cost
                } else {
                    self.cfg.ortho_cost
                };

                // Bend penalty encourages clean, low-jog routes.
                if item.dir < 8 && item.dir != dir_i as u8 {
                    step_cost += self.cfg.bend_cost;
                }

                // Subtle preferred routing direction per layer (H on even, V on odd).
                let wrong_dir = (dx == 0 && dy != 0 && c.l.is_multiple_of(2))
                    || (dy == 0 && dx != 0 && !c.l.is_multiple_of(2));
                if wrong_dir {
                    step_cost += self.cfg.layer_bias_cost;
                }

                // PathFinder congestion cost (present overuse + accumulated history).
                let occ = self.occ_track[nidx] as u32;
                if occ > 0 {
                    step_cost = step_cost
                        .saturating_add(occ.saturating_mul(present_penalty))
                        .saturating_add(self.history[nidx]);
                } else if self.history[nidx] > 0 {
                    step_cost = step_cost.saturating_add(self.history[nidx] / 4);
                }

                let ng = item.g.saturating_add(step_cost);
                let prev_g = if self.seen_gen[nidx] == epoch {
                    self.g_score[nidx]
                } else {
                    u32::MAX
                };

                if ng < prev_g {
                    self.seen_gen[nidx] = epoch;
                    self.g_score[nidx] = ng;
                    self.parent[nidx] = item.idx;
                    let nc = Cell {
                        x: nx,
                        y: ny,
                        l: c.l,
                    };
                    heap.push(HeapItem {
                        f: ng.saturating_add(heuristic(nc)),
                        g: ng,
                        idx: nidx,
                        dir: dir_i as u8,
                    });
                }
            }

            // 2. Layer transitions (vias) from `(c.x, c.y, c.l)` to another layer `next_l`.
            // Via legality (board edges, keepouts, THT drill barrels, `!allow_via_in_pad` SMD
            // zones, foreign pad clearances, and same-net `temp_via_stamps` drill halos) is
            // enforced uniformly by `evaluate_via_span` via `static_via_blocked` + `pad_occ_via`.
            if self.geom.nl >= 2 {
                enum ViaMode {
                    Through(u32),
                    BlindBuried,
                }
                let via_mode = if self.board.rules.allow_blind_buried_vias {
                    Some(ViaMode::BlindBuried)
                } else {
                    self.evaluate_via_span(c.x, c.y, 0, self.geom.nl - 1, present_penalty)
                        .map(ViaMode::Through)
                };

                if let Some(via_mode) = via_mode {
                    for next_l in 0..self.geom.nl {
                        if next_l == c.l {
                            continue;
                        }
                        let via_congestion = match via_mode {
                            ViaMode::Through(cong) => cong,
                            ViaMode::BlindBuried => {
                                let lo = c.l.min(next_l);
                                let hi = c.l.max(next_l);
                                let Some(cong) =
                                    self.evaluate_via_span(c.x, c.y, lo, hi, present_penalty)
                                else {
                                    continue;
                                };
                                cong
                            }
                        };

                        let nidx = self.idx(c.x, c.y, next_l);
                        let ng = item
                            .g
                            .saturating_add(self.cfg.via_cost)
                            .saturating_add(via_congestion);
                        let prev_g = if self.seen_gen[nidx] == epoch {
                            self.g_score[nidx]
                        } else {
                            u32::MAX
                        };

                        if ng < prev_g {
                            self.seen_gen[nidx] = epoch;
                            self.g_score[nidx] = ng;
                            self.parent[nidx] = item.idx;
                            let nc = Cell {
                                x: c.x,
                                y: c.y,
                                l: next_l,
                            };
                            heap.push(HeapItem {
                                f: ng.saturating_add(heuristic(nc)),
                                g: ng,
                                idx: nidx,
                                dir: 8,
                            });
                        }
                    }
                }
            }
        }

        Err(RouteError::RoutingFailed(format!(
            "A* found no path between {} source(s) and {} target(s)",
            sources.len(),
            targets.len()
        )))
    }

    /// Evaluate via legality (`static_via_blocked` / `pad_occ_via`) and PathFinder congestion
    /// across layers `lo..=hi` at grid column `(x, y)`.
    /// Returns `None` if any spanned layer is blocked for vias.
    #[inline]
    fn evaluate_via_span(
        &self,
        x: u32,
        y: u32,
        lo: u8,
        hi: u8,
        present_penalty: u32,
    ) -> Option<u32> {
        let mut via_congestion = 0u32;
        for sl in lo..=hi {
            let sidx = self.idx(x, y, sl);
            if self.static_via_blocked[sidx] || self.pad_obstacles.is_via_blocked(sidx) {
                return None;
            }
            let occ = self.occ_via[sidx] as u32;
            if occ > 0 {
                via_congestion = via_congestion
                    .saturating_add(occ.saturating_mul(present_penalty))
                    .saturating_add(self.history[sidx]);
            }
        }
        Some(via_congestion)
    }

    fn emit_net_geometry(&self, route: &NetRoute, solution: &mut RoutingSolution) {
        let width = self.board.effective_trace_width(route.net_id);
        let pad_indices = self.pad_obstacles.pad_indices(route.net_id);

        for path in &route.paths {
            if path.len() < 2 {
                continue;
            }
            // Split path into same-layer runs and merge collinear steps.
            let mut run_start = 0usize;
            while run_start + 1 < path.len() {
                if path[run_start].l != path[run_start + 1].l {
                    run_start += 1;
                    continue;
                }
                let layer = self.board.layers[path[run_start].l as usize].id;
                let mut seg_start = path[run_start];
                let mut cur_dx = path[run_start + 1].x as i32 - seg_start.x as i32;
                let mut cur_dy = path[run_start + 1].y as i32 - seg_start.y as i32;
                let mut i = run_start + 1;

                while i + 1 < path.len() && path[i + 1].l == path[i].l {
                    let ndx = path[i + 1].x as i32 - path[i].x as i32;
                    let ndy = path[i + 1].y as i32 - path[i].y as i32;
                    if ndx == cur_dx && ndy == cur_dy {
                        i += 1;
                    } else {
                        self.push_track_segment(
                            solution,
                            route.net_id,
                            layer,
                            seg_start,
                            path[i],
                            width,
                        );
                        seg_start = path[i];
                        cur_dx = ndx;
                        cur_dy = ndy;
                        i += 1;
                    }
                }
                self.push_track_segment(solution, route.net_id, layer, seg_start, path[i], width);
                run_start = i;
            }
        }

        // Emit deduplicated off-grid pad entry stubs once per visited `(pad.id, layer)` across
        // all cells visited by this net (including via-only touches and 1-cell via-barrel taps).
        for &pad_idx in pad_indices {
            let pad = &self.board.pads[pad_idx];
            let (gx, gy) = self.snap_point(pad.position);
            let pt = self.cell_point(gx, gy);
            if pad.position == pt {
                continue;
            }
            for l in 0..self.geom.nl {
                let layer = self.board.layers[l as usize].id;
                if !pad.layers.contains(layer) {
                    continue;
                }
                let cell_idx = self.idx(gx, gy, l);
                if route.track_cells.binary_search(&cell_idx).is_ok() {
                    solution.tracks.push(Track {
                        net: route.net_id,
                        layer,
                        start: pt,
                        end: pad.position,
                        width,
                    });
                }
            }
        }

        for &(vx, vy, l_lo, l_hi) in &route.vias {
            solution.vias.push(Via {
                net: route.net_id,
                position: self.cell_point(vx, vy),
                diameter: self.board.rules.via_diameter,
                drill: self.board.rules.via_drill,
                start_layer: self.board.layers[l_lo as usize].id,
                end_layer: self.board.layers[l_hi as usize].id,
            });
        }
    }

    fn push_track_segment(
        &self,
        solution: &mut RoutingSolution,
        net: NetId,
        layer: LayerId,
        a: Cell,
        b: Cell,
        width: Nm,
    ) {
        let pa = self.cell_point(a.x, a.y);
        let pb = self.cell_point(b.x, b.y);
        if pa != pb {
            solution.tracks.push(Track {
                net,
                layer,
                start: pa,
                end: pb,
                width,
            });
        }
    }

    fn build_debug_overlay(&self) -> DebugOverlay {
        let mut overlay = DebugOverlay::new();
        let max_hist = self.history.iter().copied().max().unwrap_or(0);
        if max_hist == 0 {
            return overlay;
        }

        let mut layer = DebugLayer::new("pathfinder-congestion");
        let half = Nm(self.geom.pitch / 2);
        for y in 0..self.geom.ny {
            for x in 0..self.geom.nx {
                let mut cell_h = 0u32;
                for l in 0..self.geom.nl {
                    cell_h = cell_h.max(self.history[self.idx(x, y, l)]);
                }
                if cell_h > 0 {
                    let pt = self.cell_point(x, y);
                    let intensity = (cell_h as f32 / max_hist as f32).clamp(0.15, 0.75);
                    layer.primitives.push(DebugPrimitive::Rect {
                        rect: Rect::new(
                            Point::new(pt.x - half, pt.y - half),
                            Point::new(pt.x + half, pt.y + half),
                        ),
                        fill: "#f59e0b".to_string(),
                        opacity: intensity * 0.5,
                    });
                }
            }
        }
        overlay.push_layer(layer);
        overlay
    }
}

/// Merge a new coaxial via at `(x, y)` spanning `span` into `vias` only where existing coaxial
/// spans overlap (`existing_lo <= merged_hi && merged_lo <= existing_hi`), cascading if the new
/// span bridges two previously disjoint spans. Returns `(merged_lo, merged_hi, already_stamped)`.
fn merge_coaxial_via(
    vias: &mut Vec<(u32, u32, u8, u8)>,
    x: u32,
    y: u32,
    span: (u8, u8),
) -> (u8, u8, [bool; 256]) {
    let (mut merged_lo, mut merged_hi) = span;
    let mut already_stamped = [false; 256];
    loop {
        let mut changed = false;
        let mut i = 0;
        while i < vias.len() {
            let v = vias[i];
            if v.0 == x && v.1 == y && v.2 <= merged_hi && merged_lo <= v.3 {
                for l in v.2..=v.3 {
                    already_stamped[l as usize] = true;
                }
                merged_lo = merged_lo.min(v.2);
                merged_hi = merged_hi.max(v.3);
                vias.swap_remove(i);
                changed = true;
            } else {
                i += 1;
            }
        }
        if !changed {
            break;
        }
    }
    vias.push((x, y, merged_lo, merged_hi));
    (merged_lo, merged_hi, already_stamped)
}

/// Precompute all integer grid offsets `(dx, dy)` whose Euclidean distance in nm is
/// strictly less than `required_nm`.
fn build_disk_halo(required_nm: f64, pitch_nm: f64) -> Vec<(i32, i32)> {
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

fn net_bbox_perimeter(board: &Board, pad_indices: &[usize]) -> i64 {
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

/// Group same-net pads into connected components under the exact same direct-contact
/// predicate as `pcb_drc::connectivity`: shared valid copper layer + expanded AABB
/// intersection + `pad_to_pad_distance_nm(a, b) <= CONTACT_EPS_NM`.
fn group_touching_pads(pads: &[&Pad], layers: &[Layer]) -> Vec<Vec<usize>> {
    let n = pads.len();
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let bboxes: Vec<Rect> = pads.iter().map(|p| p.bbox().expand(eps)).collect();

    let mut parent: Vec<usize> = (0..n).collect();
    let find = |parent: &mut [usize], mut x: usize| -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };

    for i in 0..n {
        for j in (i + 1)..n {
            if bboxes[i].intersects(bboxes[j])
                && pads[i].layers.intersects(&pads[j].layers, layers)
                && pad_to_pad_distance_nm(pads[i], pads[j]) <= CONTACT_EPS_NM
            {
                let ra = find(&mut parent, i);
                let rb = find(&mut parent, j);
                if ra != rb {
                    parent[rb] = ra;
                }
            }
        }
    }

    let mut root_to_comp: Vec<(usize, Vec<usize>)> = Vec::new();
    for i in 0..n {
        let r = find(&mut parent, i);
        if let Some((_, members)) = root_to_comp.iter_mut().find(|(root, _)| *root == r) {
            members.push(i);
        } else {
            root_to_comp.push((r, vec![i]));
        }
    }
    root_to_comp
        .into_iter()
        .map(|(_, members)| members)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{LayerSet, PadShape};
    use pcb_harness::{HarnessConfig, Scenario, run_scenario};

    fn quiet_harness_cfg() -> HarnessConfig {
        HarnessConfig {
            output_dir: None,
            ..Default::default()
        }
    }

    #[test]
    fn tht_drill_via_blocking_protects_same_net_and_foreign_partial_layer_pads() {
        let mut b = Board::builder("tht_via_block", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");

        // Same-net partial-layer drilled pad (copper only on L0, drill = 0.8mm).
        b.add_pad(
            "THT_SELF",
            Point::mm(4.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            Some(Nm::from_mm(0.8)),
        );
        // Second pad on N1 on L3 so router MUST place a via near THT_SELF.
        b.add_smd_circle_pad(
            "SMD_END",
            Point::mm(16.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(3),
            Some(n1),
        );
        // Foreign partial-layer drilled pad (copper on L0 & L3 only, drill = 0.8mm).
        b.add_pad(
            "THT_FOREIGN",
            Point::mm(10.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n2),
            Some(Nm::from_mm(0.8)),
        );

        let mut board = b.build();
        // Even with allow_via_in_pad=true, drilled barrels must still block vias on ALL layers.
        board.rules.allow_via_in_pad = true;

        let cfg = GridConfig::default();
        let mut engine = GridEngine::new(&board, &cfg).expect("engine init");
        let track_override = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n1)
            .expect("begin_net");

        // Cell at THT_SELF center: static_via_blocked on ALL 4 layers, track unblocked!
        let (sx, sy) = engine.snap_point(Point::mm(4.0, 5.0));
        for l in 0..4u8 {
            let id = engine.idx(sx, sy, l);
            assert!(
                engine.static_via_blocked[id],
                "same-net THT drill must block via on layer {l}"
            );
            assert!(
                !engine.static_track_blocked[id]
                    && !engine
                        .pad_obstacles
                        .is_track_blocked(id, track_override.as_deref()),
                "same-net THT track must remain unblocked on layer {l}"
            );
        }

        // Cell at THT_FOREIGN center: static_via_blocked on ALL 4 layers including inner L1 & L2!
        let (fx, fy) = engine.snap_point(Point::mm(10.0, 5.0));
        for l in 0..4u8 {
            let id = engine.idx(fx, fy, l);
            assert!(
                engine.static_via_blocked[id],
                "foreign partial-layer THT drill must block via on layer {l}"
            );
        }
        engine.pad_obstacles.end_net(engine.geom, &board, n1);

        // Full routing + DRC verification passes cleanly with 0 DrillOverlap violations.
        let router = GridRouter::new(cfg);
        let outcome = run_scenario(
            &router,
            &Scenario {
                id: "tht_via_block",
                description: "same-net and foreign partial-layer THT drill via blocking",
                board,
            },
            &quiet_harness_cfg(),
        );
        assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
        assert!(
            outcome.drc.is_clean(),
            "expected clean DRC, got: {:?}",
            outcome.drc.violations
        );
    }

    #[test]
    fn blind_buried_via_halo_allows_disjoint_spans_at_overlapping_xy() {
        // Force two disjoint blind vias at (10.0, 5.0) [L0..=L1] and (10.0, 5.25) [L2..=L3]
        // (center distance 0.25mm < 0.30mm via drill, strictly inside `drill_halo`):
        // MST order is A(7,5) -> B(11.5,5) [4.5mm] -> C(11.5,6.5) [1.5mm] -> D(2,5) [5.0mm from A].
        let router = GridRouter::default();
        let mut b2 = Board::builder(
            "stacked_disjoint_blind",
            Rect::from_mm(0.0, 0.0, 20.0, 10.0),
        )
        .layers(4);
        let net = b2.add_net("SIG");
        b2.add_smd_circle_pad(
            "A",
            Point::mm(7.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(net),
        );
        b2.add_smd_circle_pad(
            "B",
            Point::mm(11.5, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(net),
        );
        b2.add_smd_circle_pad(
            "C",
            Point::mm(11.5, 6.5),
            Nm::from_mm(1.0),
            LayerId(2),
            Some(net),
        );
        b2.add_smd_circle_pad(
            "D",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(3),
            Some(net),
        );
        // Force L0->L1 via to x=10.0, y=5.0.
        b2.add_keepout(
            "K_L0_R",
            Rect::from_mm(10.4, 0.0, 20.0, 10.0),
            LayerSet::Single(LayerId(0)),
        );
        b2.add_keepout(
            "K_L1_L",
            Rect::from_mm(0.0, 0.0, 9.6, 10.0),
            LayerSet::Single(LayerId(1)),
        );
        b2.add_keepout(
            "K_L0_TOP",
            Rect::from_mm(9.0, 5.35, 11.0, 10.0),
            LayerSet::Single(LayerId(0)),
        );
        // Force L2->L3 via to x=10.0, y=5.25 (inside drill_halo of (10.0, 5.0)).
        b2.add_keepout(
            "K_L2_L",
            Rect::from_mm(0.0, 0.0, 9.6, 10.0),
            LayerSet::Single(LayerId(2)),
        );
        b2.add_keepout(
            "K_L3_R",
            Rect::from_mm(10.4, 0.0, 20.0, 10.0),
            LayerSet::Single(LayerId(3)),
        );
        b2.add_keepout(
            "K_L3_BOT",
            Rect::from_mm(9.0, 0.0, 11.0, 4.9),
            LayerSet::Single(LayerId(3)),
        );
        // Narrow vertical corridor y in [5.0, 5.25] at x=10 across all layers.
        b2.add_keepout("K_TOP", Rect::from_mm(9.0, 5.65, 11.0, 10.0), LayerSet::All);
        b2.add_keepout("K_BOT", Rect::from_mm(9.0, 0.0, 11.0, 4.65), LayerSet::All);
        let mut board2 = b2.build();
        board2.rules.allow_blind_buried_vias = true;
        let routed = router
            .route(&board2)
            .expect("disjoint blind vias must route");
        let outcome2 = run_scenario(
            &router,
            &Scenario {
                id: "stacked_disjoint_blind",
                description: "disjoint L0..=L1 and L2..=L3 blind vias forced into overlapping XY",
                board: board2,
            },
            &quiet_harness_cfg(),
        );
        assert!(
            outcome2.error.is_none(),
            "route error: {:?}",
            outcome2.error
        );
        assert!(
            outcome2.drc.is_clean(),
            "expected clean DRC with disjoint blind vias, got: {:?}",
            outcome2.drc.violations
        );
        // Verify we actually placed disjoint blind vias with overlapping XY (distance < drill).
        let has_disjoint_overlap_xy = routed.solution.vias.iter().enumerate().any(|(i, va)| {
            routed.solution.vias.iter().skip(i + 1).any(|vb| {
                !va.spans_overlap(vb) && va.position.distance_nm(vb.position) < va.drill.0 as f64
            })
        });
        assert!(
            has_disjoint_overlap_xy,
            "expected disjoint blind/buried vias at overlapping XY, got vias: {:?}",
            routed.solution.vias
        );
    }

    #[test]
    fn directly_touching_same_net_pads_need_zero_tracks() {
        // 1. Two touching split thermal pads -> 0 tracks, 0 vias, clean DRC.
        let mut b = Board::builder("split_thermal", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let gnd = b.add_net("GND");
        b.add_pad(
            "TH1",
            Point::mm(8.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        b.add_pad(
            "TH2",
            Point::nm(Nm::from_mm(10.0).0 + 5, Nm::from_mm(5.0).0), // 5 nm gap <= 10 nm
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        let board = b.build();

        let router = GridRouter::default();
        let output = router.route(&board).expect("route");
        assert!(
            output.solution.tracks.is_empty(),
            "expected 0 tracks for directly touching pads, got: {:?}",
            output.solution.tracks
        );
        assert!(output.solution.vias.is_empty());

        let outcome = run_scenario(
            &router,
            &Scenario {
                id: "split_thermal",
                description: "directly touching same-net pads",
                board,
            },
            &quiet_harness_cfg(),
        );
        assert!(
            outcome.drc.is_clean(),
            "violations: {:?}",
            outcome.drc.violations
        );

        // 2. Two touching pads + one remote pad -> routes cleanly with a single connection.
        let mut b2 = Board::builder("split_plus_remote", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let sig = b2.add_net("SIG");
        b2.add_pad(
            "S1",
            Point::mm(4.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(sig),
            None,
        );
        b2.add_pad(
            "S2",
            Point::mm(6.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(sig),
            None,
        );
        b2.add_smd_circle_pad(
            "S3",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        let board2 = b2.build();
        let out2 = router.route(&board2).expect("route");
        // Track should start at S2 (x=6.0mm) rather than S1 (x=4.0mm), so wirelength ~9mm, not 11mm.
        let total_len_mm: f64 = out2
            .solution
            .tracks
            .iter()
            .map(|t| t.length_nm() / 1e6)
            .sum();
        assert!(
            total_len_mm < 9.5,
            "expected routing from closer touching pad S2 (~9mm), got {total_len_mm:.3}mm"
        );
        let outcome2 = run_scenario(
            &router,
            &Scenario {
                id: "split_plus_remote",
                description: "two touching pads plus one remote pad",
                board: board2,
            },
            &quiet_harness_cfg(),
        );
        assert!(
            outcome2.drc.is_clean(),
            "violations: {:?}",
            outcome2.drc.violations
        );
    }

    /// Independent brute-force cell-by-cell reference oracle computing exact combined
    /// `(track_blocked, via_blocked)` masks for `net_id` (plus any same-net `placed_vias`)
    /// directly from `board` without `PadObstacleGrid`, bbox pruning, or static pad folding.
    fn brute_force_obstacle_masks(
        board: &Board,
        geom: GridGeom,
        net_id: NetId,
        placed_vias: &[(u32, u32, u8, u8)],
    ) -> (Vec<bool>, Vec<bool>) {
        let total = geom.total_cells();
        let mut track = vec![false; total];
        let mut via = vec![false; total];

        let max_trace_w = board
            .nets
            .iter()
            .filter_map(|n| n.trace_width)
            .fold(board.rules.trace_width, Nm::max);
        let max_half_t = max_trace_w.half_f64();
        let active_half_t = board.effective_trace_width(net_id).half_f64();
        let half_v = board.rules.via_diameter.half_f64();
        let half_via_drill = board.rules.via_drill.half_f64();
        let edge_t = board.rules.edge_clearance.0 as f64 + max_half_t;
        let edge_v = board.rules.edge_clearance.0 as f64 + half_v;
        let drill_halo = build_disk_halo(board.rules.via_drill.0 as f64, geom.pitch as f64);

        for y in 0..geom.ny {
            for x in 0..geom.nx {
                let pt = geom.cell_point(x, y);
                let margin = point_to_board_margin_nm(pt, board);
                let edge_block_t = margin < edge_t;
                let edge_block_v = margin < edge_v;

                for l in 0..geom.nl {
                    let id = geom.idx(x, y, l);
                    let layer_id = board.layers[l as usize].id;

                    let mut tb = edge_block_t;
                    let mut vb = edge_block_v;

                    for ko in &board.keepouts {
                        if ko.layers.contains(layer_id) {
                            let d = point_to_keepout_distance_nm(pt, ko);
                            if d < max_half_t {
                                tb = true;
                            }
                            if d < half_v {
                                vb = true;
                            }
                        }
                    }

                    for pad in &board.pads {
                        if let Some(pad_drill) = pad.drill
                            && pt.distance_nm(pad.position)
                                < half_via_drill + pad_drill.half_f64() + 1.0
                        {
                            vb = true;
                        }
                        if !pad.layers.contains(layer_id) {
                            continue;
                        }
                        let d = point_to_pad_distance_nm(pt, pad);
                        if !board.rules.allow_via_in_pad && pad.is_smd() && d < half_v + 1.0 {
                            vb = true;
                        }
                        if pad.net != Some(net_id) {
                            let clr = board.effective_clearance(Some(net_id), pad.net).0 as f64;
                            if d < active_half_t + clr {
                                tb = true;
                            }
                            if d < half_v + clr {
                                vb = true;
                            }
                        }
                    }

                    track[id] = tb;
                    via[id] = vb;
                }
            }
        }

        for &(vx, vy, lo, hi) in placed_vias {
            for &(dx, dy) in &drill_halo {
                if dx == 0 && dy == 0 {
                    continue;
                }
                if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                    for l in lo..=hi {
                        via[geom.idx(nx, ny, l)] = true;
                    }
                }
            }
        }

        (track, via)
    }

    fn build_oracle_test_board(allow_via_in_pad: bool) -> (Board, Vec<(&'static str, NetId)>) {
        let mut b = Board::builder("oracle_board", Rect::from_mm(0.0, 0.0, 14.0, 10.0)).layers(4);
        b = b.rules(pcb_core::DesignRules {
            allow_via_in_pad,
            ..Default::default()
        });

        let n_normal = b.add_net("NORMAL");
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_um(500)), None);
        let n_high_clr = b.add_net_with_rules("HIGH_CLR", None, Some(Nm::from_um(450)));
        let n_wide_high =
            b.add_net_with_rules("WIDE_HIGH", Some(Nm::from_um(450)), Some(Nm::from_um(350)));
        let n_neck = b.add_net_with_rules("NECK", Some(Nm::from_um(120)), None);
        let n_neck_high =
            b.add_net_with_rules("NECK_HIGH", Some(Nm::from_um(120)), Some(Nm::from_um(400)));
        let n_single_hi = b.add_net_with_rules("SINGLE_HI", None, Some(Nm::from_um(600)));

        // Normal net: rotated SMD rect on L0 + same-net partial-layer THT on L0.
        b.add_pad(
            "N_SMD",
            Point::mm(2.5, 2.5),
            PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(0.7),
            },
            30_000,
            LayerSet::Single(LayerId(0)),
            Some(n_normal),
            None,
        );
        b.add_pad(
            "N_THT_PARTIAL",
            Point::mm(5.0, 2.5),
            PadShape::Circle {
                diameter: Nm::from_mm(1.3),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_normal),
            Some(Nm::from_mm(0.7)),
        );

        // Wider net: oval SMD on L0 & L1.
        b.add_pad(
            "W_OVAL",
            Point::mm(8.0, 2.5),
            PadShape::Oval {
                width: Nm::from_mm(1.4),
                height: Nm::from_mm(0.8),
            },
            45_000,
            LayerSet::Some(vec![LayerId(0), LayerId(1)]),
            Some(n_wide),
            None,
        );

        // Higher-clearance net: foreign partial-layer THT (copper on L0 & L3 only).
        b.add_pad(
            "HC_THT_PARTIAL",
            Point::mm(11.0, 2.5),
            PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n_high_clr),
            Some(Nm::from_mm(0.8)),
        );

        // Wider + higher-clearance net: SMD roundrect on L3.
        b.add_pad(
            "WH_RR",
            Point::mm(2.5, 6.5),
            PadShape::RoundRect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(0.9),
                corner_radius: Nm::from_um(200),
            },
            15_000,
            LayerSet::Single(LayerId(3)),
            Some(n_wide_high),
            None,
        );

        // Neckdown net: SMD circle on L0 + full-stackup THT.
        b.add_smd_circle_pad(
            "NK_SMD",
            Point::mm(5.5, 6.5),
            Nm::from_mm(0.9),
            LayerId(0),
            Some(n_neck),
        );
        b.add_pad(
            "NK_THT",
            Point::mm(5.5, 8.2),
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::All,
            Some(n_neck),
            Some(Nm::from_mm(0.6)),
        );

        // Neckdown + higher-clearance net: SMD on L2.
        b.add_smd_circle_pad(
            "NKH_SMD",
            Point::mm(8.5, 6.5),
            Nm::from_mm(1.0),
            LayerId(2),
            Some(n_neck_high),
        );

        // Single-pad net with very high clearance (0.60 mm > all active net clearances).
        b.add_smd_circle_pad(
            "SINGLE_HI_PAD",
            Point::mm(11.5, 6.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_single_hi),
        );

        // Unconnected SMD pad (`pad.net == None`) and unconnected NPTH (`drill == diameter`).
        b.add_smd_circle_pad(
            "UNCONN_SMD",
            Point::mm(7.0, 4.75),
            Nm::from_mm(0.8),
            LayerId(0),
            None,
        );
        b.add_pad(
            "UNCONN_NPTH",
            Point::mm(10.0, 8.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::All,
            None,
            Some(Nm::from_mm(1.0)),
        );

        let board = b.build();
        board.validate().expect("oracle board must validate");
        let nets = vec![
            ("normal", n_normal),
            ("wide", n_wide),
            ("high_clr", n_high_clr),
            ("wide_high_clr", n_wide_high),
            ("neckdown", n_neck),
            ("neckdown_high_clr", n_neck_high),
        ];
        (board, nets)
    }

    #[test]
    fn pad_obstacle_grid_matches_brute_force_reference_oracle() {
        let cfg = GridConfig::default();

        for allow_via_in_pad in [false, true] {
            let (board, nets) = build_oracle_test_board(allow_via_in_pad);
            let mut engine = GridEngine::new(&board, &cfg).expect("engine init");
            let snap_track = engine.pad_obstacles.pad_occ_track.clone();
            let snap_via = engine.pad_obstacles.pad_occ_via.clone();
            let total = engine.geom.total_cells();

            for &(label, net_id) in &nets {
                let track_override = engine
                    .pad_obstacles
                    .begin_net(engine.geom, &board, net_id)
                    .expect("begin_net");

                let (ref_track, ref_via) =
                    brute_force_obstacle_masks(&board, engine.geom, net_id, &[]);

                for id in 0..total {
                    let got_track = engine.static_track_blocked[id]
                        || engine
                            .pad_obstacles
                            .is_track_blocked(id, track_override.as_deref());
                    let got_via =
                        engine.static_via_blocked[id] || engine.pad_obstacles.is_via_blocked(id);
                    assert_eq!(
                        got_track,
                        ref_track[id],
                        "track mismatch for net '{label}' (allow_via_in_pad={allow_via_in_pad}) at {:?}",
                        engine.cell_of(id)
                    );
                    assert_eq!(
                        got_via,
                        ref_via[id],
                        "via mismatch for net '{label}' (allow_via_in_pad={allow_via_in_pad}) at {:?}",
                        engine.cell_of(id)
                    );
                }

                // Also verify multi-pin same-net via drill halos including disjoint spans and
                // coaxial span expansion (`L0..=L1` -> `L0..=L2`, plus disjoint `L2..=L3` bridged).
                let vx = 16u32;
                let vy = 16u32;
                let mut already = [false; 256];
                engine
                    .pad_obstacles
                    .stamp_temp_via_halo(
                        engine.geom,
                        &engine.halo_via_drill,
                        (vx, vy),
                        (0, 1),
                        &already,
                    )
                    .expect("stamp L0..=L1");
                already[0] = true;
                already[1] = true;
                // Expand coaxial via span from L0..=L1 to L0..=L2 (only L2 newly stamped).
                let stamps_before_expand = engine.pad_obstacles.temp_via_stamps.len();
                engine
                    .pad_obstacles
                    .stamp_temp_via_halo(
                        engine.geom,
                        &engine.halo_via_drill,
                        (vx, vy),
                        (0, 2),
                        &already,
                    )
                    .expect("expand L0..=L2");
                assert_eq!(
                    engine.pad_obstacles.temp_via_stamps.len() - stamps_before_expand,
                    engine.halo_via_drill.len(),
                    "coaxial expansion L0..=L1 -> L0..=L2 must stamp only the single newly covered layer L2"
                );
                // Add a second distinct via at (vx + 4, vy) spanning L2..=L3.
                let empty_already = [false; 256];
                engine
                    .pad_obstacles
                    .stamp_temp_via_halo(
                        engine.geom,
                        &engine.halo_via_drill,
                        (vx + 4, vy),
                        (2, 3),
                        &empty_already,
                    )
                    .expect("stamp second via L2..=L3");

                let placed = [(vx, vy, 0, 2), (vx + 4, vy, 2, 3)];
                let (_ref_track_v, ref_via_v) =
                    brute_force_obstacle_masks(&board, engine.geom, net_id, &placed);
                for id in 0..total {
                    let got_via =
                        engine.static_via_blocked[id] || engine.pad_obstacles.is_via_blocked(id);
                    assert_eq!(
                        got_via,
                        ref_via_v[id],
                        "via-halo mismatch for net '{label}' (allow_via_in_pad={allow_via_in_pad}) at {:?}",
                        engine.cell_of(id)
                    );
                }

                // Center cell `(vx, vy)` itself must not have been stamped by `halo_via_drill`.
                assert!(
                    !engine
                        .pad_obstacles
                        .temp_via_stamps
                        .contains(&engine.idx(vx, vy, 0)),
                    "via center must remain unstamped to allow coaxial reuse"
                );

                engine.pad_obstacles.end_net(engine.geom, &board, net_id);
                assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track);
                assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via);
                assert!(engine.pad_obstacles.temp_override_track.is_empty());
                assert!(engine.pad_obstacles.temp_override_via.is_empty());
                assert!(engine.pad_obstacles.temp_via_stamps.is_empty());
            }
        }
    }

    #[test]
    fn pad_obstacle_grid_rolls_back_identically_on_ok_and_err_routes() {
        let mut b = Board::builder("rollback_test", Rect::from_mm(0.0, 0.0, 24.0, 14.0)).layers(4);
        let n_ok_normal = b.add_net("OK_NORMAL");
        let n_ok_wide =
            b.add_net_with_rules("OK_WIDE", Some(Nm::from_um(450)), Some(Nm::from_um(350)));
        let n_ok_neck =
            b.add_net_with_rules("OK_NECK", Some(Nm::from_um(120)), Some(Nm::from_um(350)));
        let n_err_multi =
            b.add_net_with_rules("ERR_MULTI", Some(Nm::from_um(400)), Some(Nm::from_um(300)));
        let n_err_neck = b.add_net_with_rules("ERR_NECK", Some(Nm::from_um(120)), None);

        // Routable multi-pin normal net with a via (L0 -> L1 -> L2).
        b.add_smd_circle_pad(
            "ON1",
            Point::mm(2.5, 2.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_ok_normal),
        );
        b.add_smd_circle_pad(
            "ON2",
            Point::mm(6.0, 2.5),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(n_ok_normal),
        );
        b.add_smd_circle_pad(
            "ON3",
            Point::mm(9.5, 2.5),
            Nm::from_mm(0.8),
            LayerId(2),
            Some(n_ok_normal),
        );

        // Routable wider + higher-clearance net.
        b.add_smd_circle_pad(
            "OW1",
            Point::mm(2.5, 5.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_ok_wide),
        );
        b.add_smd_circle_pad(
            "OW2",
            Point::mm(9.5, 5.5),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(n_ok_wide),
        );

        // Routable neckdown + higher-clearance net.
        b.add_smd_circle_pad(
            "OKN1",
            Point::mm(2.5, 8.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_ok_neck),
        );
        b.add_smd_circle_pad(
            "OKN2",
            Point::mm(9.5, 8.5),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(n_ok_neck),
        );

        // 3-pin net where pin 1 -> pin 2 succeeds and places a via (stamping temp_via_stamps),
        // then pin 3 is sealed behind a full-stackup keepout wall so route_net returns Err!
        b.add_smd_circle_pad(
            "EM1",
            Point::mm(2.5, 11.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_err_multi),
        );
        b.add_smd_circle_pad(
            "EM2",
            Point::mm(7.0, 11.5),
            Nm::from_mm(0.8),
            LayerId(2),
            Some(n_err_multi),
        );
        b.add_smd_circle_pad(
            "EM3",
            Point::mm(21.0, 11.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_err_multi),
        );

        // Neckdown net also split across the keepout wall -> Err(RoutingFailed).
        b.add_smd_circle_pad(
            "EN1",
            Point::mm(13.0, 2.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_err_neck),
        );
        b.add_smd_circle_pad(
            "EN2",
            Point::mm(21.0, 2.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_err_neck),
        );

        // Full-stackup barrier splitting x < 16.0 from x > 18.0.
        b.add_keepout("WALL", Rect::from_mm(16.0, 0.0, 18.0, 14.0), LayerSet::All);

        let board = b.build();
        board.validate().expect("valid rollback board");

        let cfg = GridConfig::default();
        let mut engine = GridEngine::new(&board, &cfg).expect("engine init");
        let snap_track = engine.pad_obstacles.pad_occ_track.clone();
        let snap_via = engine.pad_obstacles.pad_occ_via.clone();

        for net_id in [n_ok_normal, n_ok_wide, n_ok_neck] {
            let route = engine.route_net(net_id, 400).expect("expected Ok route");
            assert!(!route.vias.is_empty(), "expected via placement on {net_id}");
            assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track);
            assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via);
            assert!(engine.pad_obstacles.temp_override_track.is_empty());
            assert!(engine.pad_obstacles.temp_override_via.is_empty());
            assert!(engine.pad_obstacles.temp_via_stamps.is_empty());
        }

        for net_id in [n_err_multi, n_err_neck] {
            let err = engine
                .route_net(net_id, 400)
                .expect_err("expected RoutingFailed");
            assert!(
                matches!(err, RouteError::RoutingFailed(_)),
                "expected RoutingFailed, got {err:?}"
            );
            assert_eq!(
                engine.pad_obstacles.pad_occ_track, snap_track,
                "pad_occ_track corrupted after Err on {net_id}"
            );
            assert_eq!(
                engine.pad_obstacles.pad_occ_via, snap_via,
                "pad_occ_via corrupted after Err on {net_id}"
            );
            assert!(engine.pad_obstacles.temp_override_track.is_empty());
            assert!(engine.pad_obstacles.temp_override_via.is_empty());
            assert!(engine.pad_obstacles.temp_via_stamps.is_empty());
        }
    }

    #[test]
    fn pad_obstacle_grid_u16_overflow_returns_unsupported_without_corruption() {
        // 1. Direct inc_refcount overflow check (never saturates).
        let mut cells = vec![u16::MAX - 1, u16::MAX];
        inc_refcount(&mut cells, 0, "track").expect("u16::MAX - 1 + 1 must succeed");
        assert_eq!(cells[0], u16::MAX);
        let err = inc_refcount(&mut cells, 1, "track").expect_err("u16::MAX + 1 must overflow");
        assert!(matches!(err, RouteError::Unsupported(_)));
        assert_eq!(cells[1], u16::MAX);

        // 2. Mid-ring overflow during `begin_net` (track ring, via ring, and neckdown+high-clr
        // via ring) as well as `route_net` propagation roll back cleanly.
        let mut b = Board::builder("overflow_test", Rect::from_mm(0.0, 0.0, 12.0, 10.0)).layers(2);
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_um(600)), Some(Nm::from_um(500)));
        let n_neck_hi =
            b.add_net_with_rules("NECK_HI", Some(Nm::from_um(120)), Some(Nm::from_um(500)));
        let n_foreign = b.add_net("FOREIGN");
        b.add_smd_circle_pad(
            "W1",
            Point::mm(2.5, 5.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_wide),
        );
        b.add_smd_circle_pad(
            "W2",
            Point::mm(9.5, 5.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_wide),
        );
        b.add_smd_circle_pad(
            "NH1",
            Point::mm(2.5, 2.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_neck_hi),
        );
        b.add_smd_circle_pad(
            "NH2",
            Point::mm(9.5, 2.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_neck_hi),
        );
        b.add_smd_circle_pad(
            "F1",
            Point::mm(6.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_foreign),
        );
        let board = b.build();
        board.validate().expect("valid overflow board");

        let cfg = GridConfig::default();
        let mut engine = GridEngine::new(&board, &cfg).expect("engine init");

        // Probe the exact ring cells that `begin_net(n_wide)` stamps, picking a non-first cell
        // so earlier cells in the ring are incremented before overflow triggers.
        engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n_wide)
            .expect("probe begin_net");
        let track_ring_cells = engine.pad_obstacles.temp_override_track.clone();
        let via_ring_cells = engine.pad_obstacles.temp_override_via.clone();
        engine.pad_obstacles.end_net(engine.geom, &board, n_wide);
        assert!(
            track_ring_cells.len() >= 2 && via_ring_cells.len() >= 2,
            "expected multi-cell override rings"
        );

        // Trigger mid-ring overflow on track ring (both `begin_net` and `route_net`).
        let target_track_cell = track_ring_cells[track_ring_cells.len() / 2];
        let orig_track_val = engine.pad_obstacles.pad_occ_track[target_track_cell];
        engine.pad_obstacles.pad_occ_track[target_track_cell] = u16::MAX;
        let snap_track = engine.pad_obstacles.pad_occ_track.clone();
        let snap_via = engine.pad_obstacles.pad_occ_via.clone();
        let err = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n_wide)
            .expect_err("expected mid-track-ring overflow");
        assert!(matches!(err, RouteError::Unsupported(_)));
        assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track);
        assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via);
        assert!(engine.pad_obstacles.temp_override_track.is_empty());
        assert!(engine.pad_obstacles.temp_override_via.is_empty());

        let err = engine
            .route_net(n_wide, 400)
            .expect_err("expected route_net to propagate mid-ring overflow");
        assert!(matches!(err, RouteError::Unsupported(_)));
        assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track);
        assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via);

        // Restore cell and trigger mid-ring overflow on via ring.
        engine.pad_obstacles.pad_occ_track[target_track_cell] = orig_track_val;
        let target_via_cell = via_ring_cells[via_ring_cells.len() / 2];
        let orig_via_val = engine.pad_obstacles.pad_occ_via[target_via_cell];
        engine.pad_obstacles.pad_occ_via[target_via_cell] = u16::MAX;
        let snap_track2 = engine.pad_obstacles.pad_occ_track.clone();
        let snap_via2 = engine.pad_obstacles.pad_occ_via.clone();
        let err = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n_wide)
            .expect_err("expected mid-via-ring overflow");
        assert!(matches!(err, RouteError::Unsupported(_)));
        assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track2);
        assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via2);
        assert!(engine.pad_obstacles.temp_override_track.is_empty());
        assert!(engine.pad_obstacles.temp_override_via.is_empty());

        // Restore cell and trigger mid-via-ring overflow in neckdown + higher-clearance branch.
        engine.pad_obstacles.pad_occ_via[target_via_cell] = orig_via_val;
        engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n_neck_hi)
            .expect("probe neck_hi begin_net");
        let neck_via_ring = engine.pad_obstacles.temp_override_via.clone();
        engine.pad_obstacles.end_net(engine.geom, &board, n_neck_hi);
        assert!(
            neck_via_ring.len() >= 2,
            "expected multi-cell neckdown via override ring"
        );
        let neck_target_cell = neck_via_ring[neck_via_ring.len() / 2];
        let orig_neck_via = engine.pad_obstacles.pad_occ_via[neck_target_cell];
        engine.pad_obstacles.pad_occ_via[neck_target_cell] = u16::MAX;
        let snap_track_nh = engine.pad_obstacles.pad_occ_track.clone();
        let snap_via_nh = engine.pad_obstacles.pad_occ_via.clone();
        let err = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n_neck_hi)
            .expect_err("expected neckdown mid-via-ring overflow");
        assert!(matches!(err, RouteError::Unsupported(_)));
        assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track_nh);
        assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via_nh);
        assert!(engine.pad_obstacles.temp_override_via.is_empty());
        engine.pad_obstacles.pad_occ_via[neck_target_cell] = orig_neck_via;

        // 3. Mid-halo overflow during `stamp_temp_via_halo` rolls back cleanly via `end_net`.
        assert!(
            engine.halo_via_drill.len() >= 2,
            "expected multi-cell via drill halo"
        );
        let (dx, dy) = engine.halo_via_drill[engine.halo_via_drill.len() / 2];
        let vx = 16u32;
        let vy = 16u32;
        let (ox, oy) = engine.offset_xy(vx, vy, dx, dy).expect("in-bounds offset");
        let overflow_via_id = engine.idx(ox, oy, 1);
        engine.pad_obstacles.pad_occ_via[overflow_via_id] = u16::MAX;
        let snap_track3 = engine.pad_obstacles.pad_occ_track.clone();
        let snap_via3 = engine.pad_obstacles.pad_occ_via.clone();

        engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n_foreign)
            .expect("begin_net n_foreign");
        let already = [false; 256];
        let err = engine
            .pad_obstacles
            .stamp_temp_via_halo(
                engine.geom,
                &engine.halo_via_drill,
                (vx, vy),
                (0, 1),
                &already,
            )
            .expect_err("expected mid-halo overflow");
        assert!(matches!(err, RouteError::Unsupported(_)));
        engine.pad_obstacles.end_net(engine.geom, &board, n_foreign);
        assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track3);
        assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via3);
        assert!(engine.pad_obstacles.temp_via_stamps.is_empty());
    }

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
    fn mixed_netclass_overrides_route_cleanly_and_report_heap_bytes() {
        let mut b =
            Board::builder("mixed_overrides", Rect::from_mm(0.0, 0.0, 26.0, 14.0)).layers(2);
        let n_norm = b.add_net("NORM");
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_um(450)), Some(Nm::from_um(350)));
        let n_neck = b.add_net_with_rules("NECK", Some(Nm::from_um(120)), Some(Nm::from_um(300)));

        b.add_smd_circle_pad(
            "N1",
            Point::mm(3.0, 3.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n_norm),
        );
        b.add_smd_circle_pad(
            "N2",
            Point::mm(23.0, 3.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n_norm),
        );
        b.add_smd_circle_pad(
            "W1",
            Point::mm(3.0, 7.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n_wide),
        );
        b.add_smd_circle_pad(
            "W2",
            Point::mm(23.0, 7.0),
            Nm::from_mm(0.8),
            LayerId::BOTTOM,
            Some(n_wide),
        );
        b.add_smd_circle_pad(
            "K1",
            Point::mm(3.0, 11.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n_neck),
        );
        b.add_smd_circle_pad(
            "K2",
            Point::mm(23.0, 11.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n_neck),
        );
        // Foreign obstacle pad between neckdown pads.
        b.add_smd_circle_pad(
            "OBS",
            Point::mm(13.0, 11.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );

        let board = b.build();
        let router = GridRouter::default();
        let out = router.route(&board).expect("mixed overrides route");
        assert!(
            out.stats
                .estimated_heap_bytes
                .is_some_and(|bytes| bytes > 0),
            "expected positive estimated_heap_bytes, got {:?}",
            out.stats.estimated_heap_bytes
        );

        let outcome = run_scenario(
            &router,
            &Scenario {
                id: "mixed_overrides",
                description: "normal, wider+high-clearance, and neckdown+high-clearance nets",
                board,
            },
            &quiet_harness_cfg(),
        );
        assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
        assert!(
            outcome.drc.is_clean(),
            "expected 0 DRC violations, got: {:?}",
            outcome.drc.violations
        );
    }

    #[test]
    fn through_via_only_emits_full_stackup_vias_and_avoids_inner_layer_obstacles() {
        let router = GridRouter::default();

        // 1. 4-layer board connecting L0 -> L1 with a foreign obstacle on inner layer L2
        //    blocking the direct center band x in [5.0, 15.0], y in [3.0, 7.0] plus a foreign
        //    SMD pad on L2. Under default allow_blind_buried_vias=false, the router must detour
        //    around L2 and emit only full-stackup L0..=L3 Through-Vias with 0 DRC violations.
        let mut b =
            Board::builder("through_via_detour", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(4);
        let net = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(net),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(17.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(net),
        );
        // Inner-layer keepout and foreign SMD pad on L2 blocking the direct corridor between P1 and P2.
        b.add_keepout(
            "INNER_L2_BLOCK",
            Rect::from_mm(5.0, 3.0, 15.0, 7.0),
            LayerSet::Single(LayerId(2)),
        );
        let foreign_net = b.add_net("FOREIGN");
        b.add_smd_circle_pad(
            "INNER_L2_PAD",
            Point::mm(4.2, 5.0),
            Nm::from_mm(1.2),
            LayerId(2),
            Some(foreign_net),
        );
        let board_through = b.build();
        assert!(!board_through.rules.allow_blind_buried_vias);

        let out_through = router
            .route(&board_through)
            .expect("through-via-only route must succeed by detouring around L2");
        assert!(
            !out_through.solution.vias.is_empty(),
            "expected at least one via to connect L0 to L1"
        );
        for via in &out_through.solution.vias {
            assert!(
                via.is_through(LayerId(0), LayerId(3)),
                "allow_blind_buried_vias=false emitted non-through via: {via:?}"
            );
        }
        let outcome_through = run_scenario(
            &router,
            &Scenario {
                id: "through_via_detour",
                description: "through-via-only detours around L2 keepout and foreign pad",
                board: board_through,
            },
            &quiet_harness_cfg(),
        );
        assert!(
            outcome_through.error.is_none(),
            "route error: {:?}",
            outcome_through.error
        );
        assert!(
            outcome_through.drc.is_clean(),
            "through-via-only route must pass DRC cleanly: {:?}",
            outcome_through.drc.violations
        );

        // 2. When inner layer L2 is globally blocked by a full-board keepout, a Through-Via
        //    is impossible (must fail when allow_blind_buried_vias=false), whereas setting
        //    allow_blind_buried_vias=true routes cleanly with an L0..=L1 Blind/Buried Via.
        let mut b2 =
            Board::builder("blind_via_opt_in", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let net2 = b2.add_net("SIG");
        b2.add_smd_circle_pad(
            "A",
            Point::mm(4.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(net2),
        );
        b2.add_smd_circle_pad(
            "B",
            Point::mm(16.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(net2),
        );
        b2.add_keepout(
            "FULL_L2_BLOCK",
            Rect::from_mm(0.0, 0.0, 20.0, 10.0),
            LayerSet::Single(LayerId(2)),
        );
        let board_blocked = b2.build();
        assert!(
            matches!(
                router.route(&board_blocked),
                Err(RouteError::RoutingFailed(_))
            ),
            "full-board L2 keepout must block routing when allow_blind_buried_vias=false"
        );

        let mut board_blind = board_blocked;
        board_blind.rules.allow_blind_buried_vias = true;
        let out_blind = router
            .route(&board_blind)
            .expect("allow_blind_buried_vias=true must route L0..=L1 over blocked L2");
        assert!(
            !out_blind.solution.vias.is_empty(),
            "expected at least one blind via"
        );
        assert!(
            out_blind
                .solution
                .vias
                .iter()
                .all(|v| !v.is_through(LayerId(0), LayerId(3))
                    && v.start_layer == LayerId(0)
                    && v.end_layer == LayerId(1)),
            "expected L0..=L1 blind vias, got: {:?}",
            out_blind.solution.vias
        );
        let outcome_blind = run_scenario(
            &router,
            &Scenario {
                id: "blind_via_opt_in",
                description: "allow_blind_buried_vias=true routes L0..=L1 over blocked L2",
                board: board_blind,
            },
            &quiet_harness_cfg(),
        );
        assert!(
            outcome_blind.error.is_none(),
            "route error: {:?}",
            outcome_blind.error
        );
        assert!(
            outcome_blind.drc.is_clean(),
            "blind-via route must pass DRC cleanly: {:?}",
            outcome_blind.drc.violations
        );

        // 3. Buried via (L1..=L2) when outer layers L0 & L3 are globally blocked.
        let mut b3 =
            Board::builder("buried_via_opt_in", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let net3 = b3.add_net("SIG");
        b3.add_smd_circle_pad(
            "A",
            Point::mm(4.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(net3),
        );
        b3.add_smd_circle_pad(
            "B",
            Point::mm(16.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(2),
            Some(net3),
        );
        b3.add_keepout(
            "FULL_OUTER_BLOCK",
            Rect::from_mm(0.0, 0.0, 20.0, 10.0),
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        );
        let mut board_buried = b3.build();
        board_buried.rules.allow_blind_buried_vias = true;
        let out_buried = router
            .route(&board_buried)
            .expect("allow_blind_buried_vias=true must route buried L1..=L2 via");
        assert!(
            !out_buried.solution.vias.is_empty()
                && out_buried
                    .solution
                    .vias
                    .iter()
                    .all(|v| v.start_layer == LayerId(1) && v.end_layer == LayerId(2)),
            "expected buried L1..=L2 vias, got: {:?}",
            out_buried.solution.vias
        );
        let outcome_buried = run_scenario(
            &router,
            &Scenario {
                id: "buried_via_opt_in",
                description: "allow_blind_buried_vias=true routes buried L1..=L2 via",
                board: board_buried,
            },
            &quiet_harness_cfg(),
        );
        assert!(
            outcome_buried.error.is_none(),
            "route error: {:?}",
            outcome_buried.error
        );
        assert!(
            outcome_buried.drc.is_clean(),
            "buried-via route must pass DRC cleanly: {:?}",
            outcome_buried.drc.violations
        );
    }

    #[test]
    fn four_layer_crossbar_emits_only_through_vias() {
        let scenario = pcb_harness::scenarios::all_scenarios()
            .into_iter()
            .find(|s| s.id == "four_layer_crossbar")
            .expect("four_layer_crossbar scenario must exist");
        assert!(!scenario.board.rules.allow_blind_buried_vias);
        let top = scenario.board.layers.first().unwrap().id;
        let bottom = scenario.board.layers.last().unwrap().id;

        let router = GridRouter::default();
        let out = router
            .route(&scenario.board)
            .expect("four_layer_crossbar must route cleanly");
        assert!(!out.solution.vias.is_empty());
        assert!(
            out.solution.vias.iter().all(|v| v.is_through(top, bottom)),
            "four_layer_crossbar emitted non-through vias: {:?}",
            out.solution.vias
        );
        let outcome = run_scenario(&router, &scenario, &quiet_harness_cfg());
        assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
        assert!(
            outcome.drc.is_clean(),
            "four_layer_crossbar must be DRC clean: {:?}",
            outcome.drc.violations
        );
    }

    #[test]
    fn t_junction_via_lands_directly_on_routed_track_cell() {
        // 3-pin net: Prim's MST routes P1(4,5) -> P2(12,5) first along a 1-cell-wide L0 corridor
        // at y = 5.0 (keepouts block y <= 4.75 and y >= 5.25 for x in [5.5, 10.5]), then branches
        // directly from the routed track cell (8.0, 5.0, L0) via a T-junction via to P3(8.0, 13.0)
        // on L1 without any 1-cell planar dogleg.
        let mut b = Board::builder("t_junction_via", Rect::from_mm(0.0, 0.0, 16.0, 16.0)).layers(2);
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(12.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P3",
            Point::mm(8.0, 13.0),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(sig),
        );
        b.add_keepout(
            "K_L0_BOT",
            Rect::from_mm(5.5, 0.0, 10.5, 4.65),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "K_L0_TOP",
            Rect::from_mm(5.5, 5.35, 10.5, 16.0),
            LayerSet::Single(LayerId(0)),
        );
        let board = b.build();

        let router = GridRouter::default();
        let out = router
            .route(&board)
            .expect("T-junction via board must route cleanly");
        assert_eq!(
            out.solution.vias.len(),
            1,
            "expected exactly 1 T-junction via, got: {:?}",
            out.solution.vias
        );
        assert_eq!(
            out.solution.vias[0].position,
            Point::mm(8.0, 5.0),
            "expected T-junction via directly on routed L0 track cell (8.0, 5.0), got: {:?}",
            out.solution.vias[0].position
        );
        // All L0 tracks must stay strictly on y = 5.0 (zero planar dogleg off the trunk).
        for t in out.solution.tracks.iter().filter(|t| t.layer == LayerId(0)) {
            assert_eq!(
                t.start.y,
                Nm::from_mm(5.0),
                "unexpected L0 dogleg track: {t:?}"
            );
            assert_eq!(
                t.end.y,
                Nm::from_mm(5.0),
                "unexpected L0 dogleg track: {t:?}"
            );
        }

        let outcome = run_scenario(
            &router,
            &Scenario {
                id: "t_junction_via",
                description: "T-junction via landing directly on a routed track cell",
                board,
            },
            &quiet_harness_cfg(),
        );
        assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
        assert!(
            outcome.drc.is_clean(),
            "expected 0 DRC violations and 100% connectivity, got: {:?}",
            outcome.drc.violations
        );
        assert_eq!(outcome.drc.metrics.routed_nets, 1);
    }

    #[test]
    fn via_legality_refuses_tht_disallowed_smd_foreign_pad_and_same_net_halo() {
        // Isolate a single source cell on L0 by blocking its 8 planar neighbors in
        // `static_track_blocked` so the ONLY possible A* transition to `(x, y, L1)` is an
        // in-place vertical via directly from `sources`.
        let isolate_l0_cell = |engine: &mut GridEngine<'_>, x: u32, y: u32| {
            for &(dx, dy) in &DIRS {
                if let Some((nx, ny)) = engine.offset_xy(x, y, dx, dy) {
                    let id = engine.idx(nx, ny, 0);
                    engine.static_track_blocked[id] = true;
                }
            }
        };

        let cfg = GridConfig::default();

        // 0. Positive control + (1) same-net THT drill + (3) foreign pad + (4) same-net via halo
        //    under `allow_via_in_pad = true`.
        let mut b = Board::builder("via_legality_a", Rect::from_mm(0.0, 0.0, 20.0, 14.0)).layers(2);
        b = b.rules(pcb_core::DesignRules {
            allow_via_in_pad: true,
            ..Default::default()
        });
        let sig = b.add_net("SIG");
        let foreign = b.add_net("FOREIGN");
        b.add_pad(
            "THT_SELF",
            Point::mm(4.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(sig),
            Some(Nm::from_mm(0.8)),
        );
        b.add_smd_circle_pad(
            "FOREIGN_L1",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(foreign),
        );
        let board_a = b.build();

        let mut engine_a = GridEngine::new(&board_a, &cfg).expect("engine_a");
        let track_override = engine_a
            .pad_obstacles
            .begin_net(engine_a.geom, &board_a, sig)
            .expect("begin_net");

        // Positive control: open cell at (16.0, 5.0) permits direct vertical via from `sources`.
        let (ox, oy) = engine_a.snap_point(Point::mm(16.0, 5.0));
        isolate_l0_cell(&mut engine_a, ox, oy);
        let ok_path = engine_a
            .astar_search(
                &[engine_a.idx(ox, oy, 0)],
                &[engine_a.idx(ox, oy, 1)],
                track_override.as_deref(),
                400,
            )
            .expect("open source cell must allow vertical via");
        assert_eq!(
            ok_path,
            vec![Cell { x: ox, y: oy, l: 0 }, Cell { x: ox, y: oy, l: 1 }]
        );

        // (1) Same-net THT drill barrel must refuse via even with allow_via_in_pad = true.
        let (tx, ty) = engine_a.snap_point(Point::mm(4.0, 5.0));
        isolate_l0_cell(&mut engine_a, tx, ty);
        assert!(
            matches!(
                engine_a.astar_search(
                    &[engine_a.idx(tx, ty, 0)],
                    &[engine_a.idx(tx, ty, 1)],
                    track_override.as_deref(),
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "same-net THT drill must refuse in-place via"
        );

        // (3) Foreign pad clearance on L1 must refuse via from L0 source cell.
        let (fx, fy) = engine_a.snap_point(Point::mm(10.0, 5.0));
        isolate_l0_cell(&mut engine_a, fx, fy);
        assert!(
            matches!(
                engine_a.astar_search(
                    &[engine_a.idx(fx, fy, 0)],
                    &[engine_a.idx(fx, fy, 1)],
                    track_override.as_deref(),
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "foreign pad clearance must refuse in-place via"
        );

        // (4) Same-net via drill halo (`temp_via_stamps`) must refuse adjacent via within drill.
        let (vx, vy) = engine_a.snap_point(Point::mm(16.0, 10.0));
        let already = [false; 256];
        engine_a
            .pad_obstacles
            .stamp_temp_via_halo(
                engine_a.geom,
                &engine_a.halo_via_drill,
                (vx, vy),
                (0, 1),
                &already,
            )
            .expect("stamp_temp_via_halo");
        let (dx, dy) = engine_a.halo_via_drill[0];
        let (hx, hy) = engine_a
            .offset_xy(vx, vy, dx, dy)
            .expect("halo cell in bounds");
        isolate_l0_cell(&mut engine_a, hx, hy);
        assert!(
            matches!(
                engine_a.astar_search(
                    &[engine_a.idx(hx, hy, 0)],
                    &[engine_a.idx(hx, hy, 1)],
                    track_override.as_deref(),
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "same-net via drill halo must refuse adjacent via"
        );
        engine_a.pad_obstacles.end_net(engine_a.geom, &board_a, sig);

        // (2) Same-net SMD pad under `!allow_via_in_pad` must refuse via.
        let mut b2 =
            Board::builder("via_legality_smd", Rect::from_mm(0.0, 0.0, 14.0, 10.0)).layers(2);
        let sig2 = b2.add_net("SIG");
        b2.add_smd_circle_pad(
            "SMD_SELF",
            Point::mm(7.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(sig2),
        );
        let board_b = b2.build();
        assert!(!board_b.rules.allow_via_in_pad);
        let mut engine_b = GridEngine::new(&board_b, &cfg).expect("engine_b");
        let track_override_b = engine_b
            .pad_obstacles
            .begin_net(engine_b.geom, &board_b, sig2)
            .expect("begin_net");
        let (sx, sy) = engine_b.snap_point(Point::mm(7.0, 5.0));
        isolate_l0_cell(&mut engine_b, sx, sy);
        assert!(
            matches!(
                engine_b.astar_search(
                    &[engine_b.idx(sx, sy, 0)],
                    &[engine_b.idx(sx, sy, 1)],
                    track_override_b.as_deref(),
                    400,
                ),
                Err(RouteError::RoutingFailed(_))
            ),
            "!allow_via_in_pad SMD pad must refuse in-place via"
        );
        engine_b
            .pad_obstacles
            .end_net(engine_b.geom, &board_b, sig2);
    }

    #[test]
    fn symmetric_smd_via_in_pad_offgrid_stubs_and_converging_dedup() {
        let router = GridRouter::default();

        // Part A: Symmetric `allow_via_in_pad = true` off-grid source SMD via-only departure
        // (N1: L0 -> L1) and off-grid target SMD via-only arrival (N2: L1 -> L0).
        // Vertical runs on L1 avoid L0's horizontal layer bias, so both N1 and N2 use a
        // via-only touch on L0 with zero planar L0 routing segments.
        let mut b = Board::builder("offgrid_vip", Rect::from_mm(0.0, 0.0, 20.0, 14.0)).layers(2);
        b = b.rules(pcb_core::DesignRules {
            allow_via_in_pad: true,
            ..Default::default()
        });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let p_src = Point::mm(4.10, 5.10);
        let p_dst = Point::mm(14.10, 9.10);
        b.add_smd_circle_pad("P_SRC", p_src, Nm::from_mm(0.4), LayerId(0), Some(n1));
        b.add_smd_circle_pad(
            "P_END",
            Point::mm(4.0, 9.0),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "Q_START",
            Point::mm(14.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(n2),
        );
        b.add_smd_circle_pad("Q_DST", p_dst, Nm::from_mm(0.4), LayerId(0), Some(n2));
        let board = b.build();

        let out = router
            .route(&board)
            .expect("symmetric off-grid SMD via-in-pad must route");
        assert!(
            out.solution
                .vias
                .iter()
                .any(|v| v.net == n1 && v.position == Point::mm(4.0, 5.0)),
            "expected source SMD via-in-pad at (4.0, 5.0), got vias: {:?}",
            out.solution.vias
        );
        assert!(
            out.solution
                .vias
                .iter()
                .any(|v| v.net == n2 && v.position == Point::mm(14.0, 9.0)),
            "expected target SMD via-in-pad at (14.0, 9.0), got vias: {:?}",
            out.solution.vias
        );
        let n1_l0_tracks: Vec<&Track> = out
            .solution
            .tracks
            .iter()
            .filter(|t| t.net == n1 && t.layer == LayerId(0))
            .collect();
        assert_eq!(
            n1_l0_tracks.len(),
            1,
            "via-only off-grid source SMD departure must emit exactly 1 L0 stub, got: {n1_l0_tracks:?}"
        );
        assert_eq!(n1_l0_tracks[0].start, Point::mm(4.0, 5.0));
        assert_eq!(n1_l0_tracks[0].end, p_src);

        let n2_l0_tracks: Vec<&Track> = out
            .solution
            .tracks
            .iter()
            .filter(|t| t.net == n2 && t.layer == LayerId(0))
            .collect();
        assert_eq!(
            n2_l0_tracks.len(),
            1,
            "via-only off-grid target SMD arrival must emit exactly 1 L0 stub, got: {n2_l0_tracks:?}"
        );
        assert_eq!(n2_l0_tracks[0].start, Point::mm(14.0, 9.0));
        assert_eq!(n2_l0_tracks[0].end, p_dst);

        let outcome = run_scenario(
            &router,
            &Scenario {
                id: "offgrid_vip",
                description: "symmetric allow_via_in_pad off-grid source & target SMD stubs",
                board,
            },
            &quiet_harness_cfg(),
        );
        assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
        assert!(
            outcome.drc.is_clean(),
            "expected clean DRC + 100% connectivity, got: {:?}",
            outcome.drc.violations
        );

        // Part B: Multiple converging segments meeting at an off-grid pad's snapped cell emit
        // only a single deduplicated entry stub per `(pad.id, layer)`.
        let mut b2 =
            Board::builder("converging_stubs", Rect::from_mm(0.0, 0.0, 20.0, 16.0)).layers(2);
        let sig = b2.add_net("SIG");
        let p_mid = Point::mm(10.10, 5.10);
        b2.add_smd_circle_pad("MID", p_mid, Nm::from_mm(0.8), LayerId(0), Some(sig));
        b2.add_smd_circle_pad(
            "LEFT",
            Point::mm(4.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(sig),
        );
        b2.add_smd_circle_pad(
            "TOP",
            Point::mm(10.0, 11.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(sig),
        );
        let board2 = b2.build();

        let out2 = router
            .route(&board2)
            .expect("converging off-grid pad net must route");
        let stub_count = out2
            .solution
            .tracks
            .iter()
            .filter(|t| {
                t.layer == LayerId(0)
                    && ((t.start == Point::mm(10.0, 5.0) && t.end == p_mid)
                        || (t.end == Point::mm(10.0, 5.0) && t.start == p_mid))
            })
            .count();
        assert_eq!(
            stub_count, 1,
            "converging segments must emit exactly 1 deduplicated stub, got {stub_count}: {:?}",
            out2.solution.tracks
        );
        let outcome2 = run_scenario(
            &router,
            &Scenario {
                id: "converging_stubs",
                description: "converging segments emit a single deduplicated off-grid pad stub",
                board: board2,
            },
            &quiet_harness_cfg(),
        );
        assert!(
            outcome2.drc.is_clean(),
            "expected clean DRC, got: {:?}",
            outcome2.drc.violations
        );
    }

    #[test]
    fn four_layer_intermediate_via_span_tap_uses_zero_extra_vias() {
        // 4-layer board under default through-via-only (`L0..=L3`):
        // MST routes P1(4,5,L0) -> P2(9,5,L3) [5mm] first, dropping a single L0..=L3 via whose
        // intermediate L1/L2 cells are seeded into `tree_cells`; then P3(16,5,L1) [7mm] taps the
        // existing via barrel on L1 at g = 0 with 0 extra vias.
        let mut b =
            Board::builder("four_layer_via_tap", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(4);
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(9.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(3),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "P3",
            Point::mm(16.0, 5.0),
            Nm::from_mm(0.8),
            LayerId(1),
            Some(sig),
        );
        let board = b.build();

        let router = GridRouter::default();
        let out = router
            .route(&board)
            .expect("4-layer intermediate via-span tap must route");
        assert_eq!(
            out.solution.vias.len(),
            1,
            "expected inner-layer pin P3 to tap existing via with 0 extra vias, got: {:?}",
            out.solution.vias
        );
        let via = &out.solution.vias[0];
        assert!(
            via.is_through(LayerId(0), LayerId(3)),
            "expected L0..=L3 through-via, got: {via:?}"
        );
        assert!(
            out.solution.tracks.iter().any(
                |t| t.layer == LayerId(1) && (t.start == via.position || t.end == via.position)
            ),
            "expected L1 track tapping existing via barrel at {:?}, got tracks: {:?}",
            via.position,
            out.solution.tracks
        );

        let outcome = run_scenario(
            &router,
            &Scenario {
                id: "four_layer_via_tap",
                description: "4-layer inner-layer pin taps existing F.Cu..B.Cu via with 0 extra vias",
                board,
            },
            &quiet_harness_cfg(),
        );
        assert!(outcome.error.is_none(), "route error: {:?}", outcome.error);
        assert!(
            outcome.drc.is_clean(),
            "expected 0 DRC violations and 100% connectivity, got: {:?}",
            outcome.drc.violations
        );
        assert_eq!(outcome.drc.metrics.routed_nets, 1);
    }

    #[test]
    fn tree_cells_dedup_defensive_seen_gen_and_cascading_coaxial_via_merge() {
        // 1. Overlapping pad snaps deduplicate cleanly in `component_cells` and `astar_search`
        //    handles duplicate entries in `sources` / `targets` via its defensive `seen_gen` guard.
        let mut b = Board::builder("dedup_test", Rect::from_mm(0.0, 0.0, 14.0, 10.0)).layers(2);
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "A1",
            Point::mm(3.02, 5.00),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "A2",
            Point::mm(2.98, 5.00),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            "B",
            Point::mm(10.0, 5.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(sig),
        );
        let board = b.build();

        let cfg = GridConfig::default();
        let mut engine = GridEngine::new(&board, &cfg).expect("engine init");
        let pads: Vec<&Pad> = engine
            .pad_obstacles
            .pad_indices(sig)
            .iter()
            .map(|&i| &board.pads[i])
            .collect();
        let comp0_cells = engine.component_cells(&pads, &[0, 1]);
        assert_eq!(
            comp0_cells.len(),
            1,
            "overlapping pad snaps must deduplicate to 1 cell, got: {comp0_cells:?}"
        );

        let src = comp0_cells[0];
        let (bx, by) = engine.snap_point(Point::mm(10.0, 5.0));
        let dst = engine.idx(bx, by, 0);
        let track_override = engine
            .pad_obstacles
            .begin_net(engine.geom, &board, sig)
            .expect("begin_net");
        let path = engine
            .astar_search(
                &[src, src, src],
                &[dst, dst],
                track_override.as_deref(),
                400,
            )
            .expect("duplicate sources/targets must still route cleanly");
        engine.pad_obstacles.end_net(engine.geom, &board, sig);
        assert_eq!(path.first().copied(), Some(engine.cell_of(src)));
        assert_eq!(path.last().copied(), Some(engine.cell_of(dst)));
        assert_eq!(
            path.len(),
            (bx - engine.cell_of(src).x) as usize + 1,
            "expected direct horizontal shortest path"
        );

        // 2. Overlap-only & cascading coaxial via merging on a 5-layer stackup (L0..=L4):
        //    disjoint spans [0..=1] and [3..=4] at (10, 10) stay separate, non-coaxial (11, 10)
        //    stays untouched, and a bridging [1..=3] cascades both into [0..=4] with accurate
        //    `already_stamped` layer flags.
        let mut vias: Vec<(u32, u32, u8, u8)> = Vec::new();
        let (lo1, hi1, st1) = merge_coaxial_via(&mut vias, 10, 10, (0, 1));
        assert_eq!((lo1, hi1), (0, 1));
        assert!(st1[..5].iter().all(|&s| !s));

        let (lo2, hi2, st2) = merge_coaxial_via(&mut vias, 10, 10, (3, 4));
        assert_eq!((lo2, hi2), (3, 4));
        assert!(st2[..5].iter().all(|&s| !s));
        assert_eq!(vias.len(), 2, "disjoint coaxial spans must remain separate");

        let _ = merge_coaxial_via(&mut vias, 11, 10, (0, 4));
        assert_eq!(vias.len(), 3);

        let (lo3, hi3, st3) = merge_coaxial_via(&mut vias, 10, 10, (1, 3));
        assert_eq!((lo3, hi3), (0, 4));
        assert_eq!(
            &st3[..5],
            &[true, true, false, true, true],
            "only newly bridged intermediate layer L2 should be unstamped"
        );
        vias.sort_unstable();
        assert_eq!(vias, vec![(10, 10, 0, 4), (11, 10, 0, 4)]);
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
}
