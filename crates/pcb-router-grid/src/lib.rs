use std::cmp::Ordering;
use std::collections::BinaryHeap;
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

        Ok(RouteOutput {
            solution,
            stats: RouteStats {
                elapsed_ms: start.elapsed().as_secs_f64() * 1000.0,
                iterations,
                estimated_heap_bytes: None,
                notes: vec![format!(
                    "grid={}x{}x{} pitch={}",
                    engine.nx, engine.ny, engine.nl, self.config.pitch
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

struct GridEngine<'a> {
    board: &'a Board,
    cfg: &'a GridConfig,
    nx: u32,
    ny: u32,
    nl: u8,
    origin_x: i64,
    origin_y: i64,
    pitch: i64,
    /// Static obstacles (board edge + keepouts) blocking track centers.
    static_track_blocked: Vec<bool>,
    /// Static obstacles (board edge, keepouts, and drilled pad barrels) blocking via centers at `(x, y, l)`.
    static_via_blocked: Vec<bool>,
    /// Precomputed halo offsets `(dx, dy)` for track-to-track clearance.
    halo_tt: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` for track-to-via clearance.
    halo_tv: Vec<(i32, i32)>,
    /// Precomputed halo offsets `(dx, dy)` for via-to-via clearance.
    halo_vv: Vec<(i32, i32)>,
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
        let total = (nx as usize) * (ny as usize) * (nl as usize);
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

        let mut engine = Self {
            board,
            cfg,
            nx,
            ny,
            nl,
            origin_x: board.outline.min.x.0,
            origin_y: board.outline.min.y.0,
            pitch,
            static_track_blocked: vec![false; total],
            static_via_blocked: vec![false; total],
            halo_tt,
            halo_tv,
            halo_vv,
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

    #[inline]
    fn idx(&self, x: u32, y: u32, l: u8) -> usize {
        ((l as usize) * (self.ny as usize) + (y as usize)) * (self.nx as usize) + (x as usize)
    }

    #[inline]
    fn cell_of(&self, idx: usize) -> Cell {
        let plane = (self.nx as usize) * (self.ny as usize);
        let l = (idx / plane) as u8;
        let rem = idx % plane;
        let y = (rem / (self.nx as usize)) as u32;
        let x = (rem % (self.nx as usize)) as u32;
        Cell { x, y, l }
    }

    #[inline]
    fn cell_point(&self, x: u32, y: u32) -> Point {
        Point::nm(
            self.origin_x + (x as i64) * self.pitch,
            self.origin_y + (y as i64) * self.pitch,
        )
    }

    fn snap_point(&self, p: Point) -> (u32, u32) {
        let gx = ((p.x.0 - self.origin_x) as f64 / self.pitch as f64).round() as i64;
        let gy = ((p.y.0 - self.origin_y) as f64 / self.pitch as f64).round() as i64;
        (
            gx.clamp(0, self.nx as i64 - 1) as u32,
            gy.clamp(0, self.ny as i64 - 1) as u32,
        )
    }

    fn populate_static_obstacles(&mut self, max_trace_w: Nm, via_d: Nm) {
        let half_t = max_trace_w.half_f64();
        let half_v = via_d.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        let edge_v = self.board.rules.edge_clearance.0 as f64 + half_v;

        for y in 0..self.ny {
            for x in 0..self.nx {
                let pt = self.cell_point(x, y);

                // Compute signed margin to board outer boundary & cutouts once per (x, y).
                let margin = point_to_board_margin_nm(pt, self.board);
                let edge_block_t = margin < edge_t;
                let edge_block_v = margin < edge_v;

                for l in 0..self.nl {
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
        let max_r = half_v.max(half_t) + self.pitch as f64;
        for ko in &self.board.keepouts {
            let x0 = ((ko.rect.min.x.0 - max_r.ceil() as i64 - self.origin_x) / self.pitch)
                .clamp(0, self.nx as i64 - 1) as u32;
            let x1 = ((ko.rect.max.x.0 + max_r.ceil() as i64 - self.origin_x) / self.pitch + 1)
                .clamp(0, self.nx as i64 - 1) as u32;
            let y0 = ((ko.rect.min.y.0 - max_r.ceil() as i64 - self.origin_y) / self.pitch)
                .clamp(0, self.ny as i64 - 1) as u32;
            let y1 = ((ko.rect.max.y.0 + max_r.ceil() as i64 - self.origin_y) / self.pitch + 1)
                .clamp(0, self.ny as i64 - 1) as u32;

            for l in 0..self.nl {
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
            let reach = (block_dist + self.pitch as f64).ceil() as i64;
            let x0 = ((pad.position.x.0 - reach - self.origin_x) / self.pitch)
                .clamp(0, self.nx as i64 - 1) as u32;
            let x1 = ((pad.position.x.0 + reach - self.origin_x) / self.pitch + 1)
                .clamp(0, self.nx as i64 - 1) as u32;
            let y0 = ((pad.position.y.0 - reach - self.origin_y) / self.pitch)
                .clamp(0, self.ny as i64 - 1) as u32;
            let y1 = ((pad.position.y.0 + reach - self.origin_y) / self.pitch + 1)
                .clamp(0, self.ny as i64 - 1) as u32;

            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = self.cell_point(x, y);
                    if pt.distance_nm(pad.position) < block_dist {
                        for l in 0..self.nl {
                            let id = self.idx(x, y, l);
                            self.static_via_blocked[id] = true;
                        }
                    }
                }
            }
        }
    }

    /// Build per-net foreign-pad obstacle masks for tracks and vias.
    fn build_foreign_pad_masks(&self, net_id: NetId) -> (Vec<bool>, Vec<bool>) {
        let total = self.static_track_blocked.len();
        let mut pad_track = vec![false; total];
        let mut pad_via = vec![false; total];
        let half_t = self.board.effective_trace_width(net_id).half_f64();
        let half_v = self.board.rules.via_diameter.half_f64();

        for pad in &self.board.pads {
            if pad.net == Some(net_id) {
                if !self.board.rules.allow_via_in_pad && pad.is_smd() {
                    let bbox = pad.bbox();
                    let max_reach = (half_v + self.pitch as f64).ceil() as i64;
                    let x0 = ((bbox.min.x.0 - max_reach - self.origin_x) / self.pitch)
                        .clamp(0, self.nx as i64 - 1) as u32;
                    let x1 = ((bbox.max.x.0 + max_reach - self.origin_x) / self.pitch + 1)
                        .clamp(0, self.nx as i64 - 1) as u32;
                    let y0 = ((bbox.min.y.0 - max_reach - self.origin_y) / self.pitch)
                        .clamp(0, self.ny as i64 - 1) as u32;
                    let y1 = ((bbox.max.y.0 + max_reach - self.origin_y) / self.pitch + 1)
                        .clamp(0, self.ny as i64 - 1) as u32;

                    for l in 0..self.nl {
                        let layer_id = self.board.layers[l as usize].id;
                        if !pad.layers.contains(layer_id) {
                            continue;
                        }
                        for y in y0..=y1 {
                            for x in x0..=x1 {
                                let pt = self.cell_point(x, y);
                                if point_to_pad_distance_nm(pt, pad) < half_v + 1.0 {
                                    let id = self.idx(x, y, l);
                                    pad_via[id] = true;
                                }
                            }
                        }
                    }
                }
                continue;
            }
            let clr = self.board.effective_clearance(Some(net_id), pad.net).0 as f64;
            let req_t = half_t + clr;
            let req_v = half_v + clr;

            let bbox = pad.bbox();
            let max_reach = (req_v.max(req_t) + self.pitch as f64).ceil() as i64;
            let x0 = ((bbox.min.x.0 - max_reach - self.origin_x) / self.pitch)
                .clamp(0, self.nx as i64 - 1) as u32;
            let x1 = ((bbox.max.x.0 + max_reach - self.origin_x) / self.pitch + 1)
                .clamp(0, self.nx as i64 - 1) as u32;
            let y0 = ((bbox.min.y.0 - max_reach - self.origin_y) / self.pitch)
                .clamp(0, self.ny as i64 - 1) as u32;
            let y1 = ((bbox.max.y.0 + max_reach - self.origin_y) / self.pitch + 1)
                .clamp(0, self.ny as i64 - 1) as u32;

            for l in 0..self.nl {
                let layer_id = self.board.layers[l as usize].id;
                if !pad.layers.contains(layer_id) {
                    continue;
                }
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = self.cell_point(x, y);
                        let d = point_to_pad_distance_nm(pt, pad);
                        let id = self.idx(x, y, l);
                        if d < req_t {
                            pad_track[id] = true;
                        }
                        if d < req_v {
                            pad_via[id] = true;
                        }
                    }
                }
            }
        }
        (pad_track, pad_via)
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
        let nx = x as i32 + dx;
        let ny = y as i32 + dy;
        if nx >= 0 && ny >= 0 && (nx as u32) < self.nx && (ny as u32) < self.ny {
            Some((nx as u32, ny as u32))
        } else {
            None
        }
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
            .filter(|n| self.board.pads_on_net(n.id).count() >= 2)
            .map(|n| n.id)
            .collect();
        net_order.sort_by_key(|&id| net_bbox_perimeter(self.board, id));

        // Precompute foreign pad masks once per net.
        let pad_masks: Vec<(Vec<bool>, Vec<bool>)> = net_order
            .iter()
            .map(|&nid| self.build_foreign_pad_masks(nid))
            .collect();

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

                let (ref pad_track_mask, ref pad_via_mask) = pad_masks[ni];
                let routed =
                    self.route_net(net_id, pad_track_mask, pad_via_mask, present_penalty)?;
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

    fn route_net(
        &mut self,
        net_id: NetId,
        pad_track_mask: &[bool],
        pad_via_mask: &[bool],
        present_penalty: u32,
    ) -> Result<NetRoute, RouteError> {
        let pads: Vec<&Pad> = self.board.pads_on_net(net_id).collect();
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
        let mut tree_cells: Vec<usize> = self.component_cells(&pads, &components[order[0]]);
        let mut paths: Vec<Vec<Cell>> = Vec::new();
        let mut track_cells: Vec<usize> = Vec::new();
        let mut vias: Vec<(u32, u32, u8, u8)> = Vec::new();
        let mut local_via_mask: Option<Vec<bool>> = None;
        let drill_halo = build_disk_halo(self.board.rules.via_drill.0 as f64, self.pitch as f64);

        for (step, &comp_idx) in order[1..].iter().enumerate() {
            let targets = self.component_cells(&pads, &components[comp_idx]);
            let has_more_components = step + 2 < order.len();
            let via_mask_ref = local_via_mask.as_deref().unwrap_or(pad_via_mask);
            let path = self.astar_search(
                &tree_cells,
                &targets,
                pad_track_mask,
                via_mask_ref,
                present_penalty,
            )?;

            for w in path.windows(2) {
                let a = w[0];
                let b = w[1];
                if a.l != b.l {
                    let mut merged_lo = a.l.min(b.l);
                    let mut merged_hi = a.l.max(b.l);
                    // Merge with any existing coaxial via(s) at (a.x, a.y) whose Via Span
                    // overlaps merged_lo..=merged_hi; keep disjoint blind/buried spans separate.
                    loop {
                        let mut changed = false;
                        let mut i = 0;
                        while i < vias.len() {
                            let v = vias[i];
                            if v.0 == a.x && v.1 == a.y && v.2 <= merged_hi && merged_lo <= v.3 {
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
                    vias.push((a.x, a.y, merged_lo, merged_hi));

                    // Block adjacent cells within drill diameter on the via's spanned layers
                    // `merged_lo..=merged_hi` so subsequent components cannot place an
                    // overlapping-span drill hole while still allowing disjoint blind/buried vias.
                    if has_more_components {
                        let mask = local_via_mask.get_or_insert_with(|| pad_via_mask.to_vec());
                        for &(dx, dy) in &drill_halo {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            if let Some((nx, ny)) = self.offset_xy(a.x, a.y, dx, dy) {
                                for l in merged_lo..=merged_hi {
                                    let id = self.idx(nx, ny, l);
                                    mask[id] = true;
                                }
                            }
                        }
                    }
                }
            }
            for &cell in &path {
                let id = self.idx(cell.x, cell.y, cell.l);
                tree_cells.push(id);
                track_cells.push(id);
            }
            tree_cells.extend_from_slice(&targets);
            tree_cells.sort_unstable();
            tree_cells.dedup();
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
        for l in 0..self.nl {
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
        pad_track_mask: &[bool],
        pad_via_mask: &[bool],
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

                if !is_target && (self.static_track_blocked[nidx] || pad_track_mask[nidx]) {
                    continue;
                }

                // Prevent diagonal corner-cutting across static obstacles or foreign pads.
                if dx != 0 && dy != 0 {
                    let s1 = self.idx((c.x as i32 + dx) as u32, c.y, c.l);
                    let s2 = self.idx(c.x, (c.y as i32 + dy) as u32, c.l);
                    if self.static_track_blocked[s1]
                        || self.static_track_blocked[s2]
                        || pad_track_mask[s1]
                        || pad_track_mask[s2]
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

            // 2. Layer transitions (vias) from `(c.x, c.y, c.l)` to another layer `nl`.
            // Do not place a via directly on top of a source pad cell unless the pad is THT
            // (THT pads already appear in `sources` on all layers!).
            if !sources.contains(&item.idx) && !targets.contains(&item.idx) {
                for next_l in 0..self.nl {
                    if next_l == c.l {
                        continue;
                    }
                    let lo = c.l.min(next_l);
                    let hi = c.l.max(next_l);

                    // Via must clear static obstacles and foreign pads on EVERY spanned layer.
                    let mut blocked = false;
                    let mut via_congestion = 0u32;
                    for sl in lo..=hi {
                        let sidx = self.idx(c.x, c.y, sl);
                        if self.static_via_blocked[sidx] || pad_via_mask[sidx] {
                            blocked = true;
                            break;
                        }
                        let occ = self.occ_via[sidx] as u32;
                        if occ > 0 {
                            via_congestion = via_congestion
                                .saturating_add(occ.saturating_mul(present_penalty))
                                .saturating_add(self.history[sidx]);
                        }
                    }
                    if blocked {
                        continue;
                    }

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

        Err(RouteError::RoutingFailed(format!(
            "A* found no path between {} source(s) and {} target(s)",
            sources.len(),
            targets.len()
        )))
    }

    fn emit_net_geometry(&self, route: &NetRoute, solution: &mut RoutingSolution) {
        let width = self.board.effective_trace_width(route.net_id);
        let pads: Vec<&Pad> = self.board.pads_on_net(route.net_id).collect();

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
                            &pads,
                        );
                        seg_start = path[i];
                        cur_dx = ndx;
                        cur_dy = ndy;
                        i += 1;
                    }
                }
                self.push_track_segment(
                    solution,
                    route.net_id,
                    layer,
                    seg_start,
                    path[i],
                    width,
                    &pads,
                );
                run_start = i;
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

    #[expect(clippy::too_many_arguments)]
    fn push_track_segment(
        &self,
        solution: &mut RoutingSolution,
        net: NetId,
        layer: LayerId,
        a: Cell,
        b: Cell,
        width: Nm,
        net_pads: &[&Pad],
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

        // If either endpoint snapped slightly away from an off-grid pad center,
        // connect cleanly to the exact pad center.
        for &(cell, pt) in &[(a, pa), (b, pb)] {
            for pad in net_pads {
                if pad.layers.contains(layer)
                    && self.snap_point(pad.position) == (cell.x, cell.y)
                    && pad.position != pt
                {
                    solution.tracks.push(Track {
                        net,
                        layer,
                        start: pt,
                        end: pad.position,
                        width,
                    });
                }
            }
        }
    }

    fn build_debug_overlay(&self) -> DebugOverlay {
        let mut overlay = DebugOverlay::new();
        let max_hist = self.history.iter().copied().max().unwrap_or(0);
        if max_hist == 0 {
            return overlay;
        }

        let mut layer = DebugLayer::new("pathfinder-congestion");
        let half = Nm(self.pitch / 2);
        for y in 0..self.ny {
            for x in 0..self.nx {
                let mut cell_h = 0u32;
                for l in 0..self.nl {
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

fn net_bbox_perimeter(board: &Board, net_id: NetId) -> i64 {
    let mut min_x = i64::MAX;
    let mut max_x = i64::MIN;
    let mut min_y = i64::MAX;
    let mut max_y = i64::MIN;
    for pad in board.pads_on_net(net_id) {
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
        let engine = GridEngine::new(&board, &cfg).expect("engine init");
        let (pad_track, _pad_via) = engine.build_foreign_pad_masks(n1);

        // Cell at THT_SELF center: static_via_blocked on ALL 4 layers, track unblocked!
        let (sx, sy) = engine.snap_point(Point::mm(4.0, 5.0));
        for l in 0..4u8 {
            let id = engine.idx(sx, sy, l);
            assert!(
                engine.static_via_blocked[id],
                "same-net THT drill must block via on layer {l}"
            );
            assert!(
                !engine.static_track_blocked[id] && !pad_track[id],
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
        let board2 = b2.build();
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
}
