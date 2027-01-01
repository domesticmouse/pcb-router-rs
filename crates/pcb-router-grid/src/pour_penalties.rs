use std::cmp::Reverse;

use pcb_core::distance::{point_to_pad_distance_nm, point_to_polygon_distance_nm};
use pcb_core::spatial::IndexedPolygon;
use pcb_core::{
    Board, LayerRole, NetId, Nm, PadConnection, Point, PourZonePenaltyKind, Rect, Via,
    pour_zone_penalty_kinds,
};

use crate::GridConfig;
use crate::grid::{GridGeom, build_disk_halo};

/// Sentinel value indicating no winning/penalized zone at a grid cell.
const NO_ZONE: u32 = u32::MAX;

/// Precomputed `O(1)` per-cell pour-crossing penalty lookup for foreign-net tracks
/// inside penalized **Zone Outlines** (ADR-0011).
///
/// Allocates `0` bytes when both `pour_cross_cost == 0` and `case3_pour_cross_cost == 0`,
/// or when no board zone has a non-zero crossing penalty.
pub(crate) struct PourPenaltyGrid {
    /// Winning penalized `zone_index` per 3D cell `idx`, or `NO_ZONE` if unpenalized.
    /// Empty when disabled or when no zone on the board is penalized.
    penalized_zone: Vec<u32>,
    /// Precomputed orthogonal step penalty indexed by `zone_index`.
    zone_ortho_cost: Vec<u32>,
    /// Precomputed diagonal step penalty indexed by `zone_index` (`~sqrt(2) * ortho`).
    zone_diag_cost: Vec<u32>,
}

fn scale_diag_cost(ortho: u32, cfg: &GridConfig) -> u32 {
    if ortho == 0 {
        0
    } else if cfg.ortho_cost > 0 {
        ((u64::from(ortho) * u64::from(cfg.diag_cost)) / u64::from(cfg.ortho_cost)) as u32
    } else {
        ortho
    }
}

impl PourPenaltyGrid {
    pub(crate) fn new(geom: GridGeom, board: &Board, cfg: &GridConfig) -> Self {
        let case2_ortho = cfg.pour_cross_cost;
        let case3_ortho = cfg.case3_pour_cross_cost;

        if (case2_ortho == 0 && case3_ortho == 0) || board.zones.is_empty() {
            return Self {
                penalized_zone: Vec::new(),
                zone_ortho_cost: Vec::new(),
                zone_diag_cost: Vec::new(),
            };
        }

        let case2_diag = scale_diag_cost(case2_ortho, cfg);
        let case3_diag = scale_diag_cost(case3_ortho, cfg);

        let kinds = pour_zone_penalty_kinds(board);
        let mut zone_ortho_cost = vec![0u32; board.zones.len()];
        let mut zone_diag_cost = vec![0u32; board.zones.len()];
        let mut any_active = false;
        for (zi, &kind) in kinds.iter().enumerate() {
            let (o, d) = match kind {
                PourZonePenaltyKind::None => (0, 0),
                PourZonePenaltyKind::PartialLayer => (case2_ortho, case2_diag),
                PourZonePenaltyKind::AllLayerReference => (case3_ortho, case3_diag),
            };
            zone_ortho_cost[zi] = o;
            zone_diag_cost[zi] = d;
            if o > 0 {
                any_active = true;
            }
        }
        if !any_active {
            return Self {
                penalized_zone: Vec::new(),
                zone_ortho_cost: Vec::new(),
                zone_diag_cost: Vec::new(),
            };
        }

        let total = geom.total_cells();
        let mut penalized_zone = vec![NO_ZONE; total];
        let plane = (geom.nx as usize) * (geom.ny as usize);
        let mut layer_winner = vec![NO_ZONE; plane];

        for l in 0..geom.nl {
            let layer = &board.layers[l as usize];
            if !matches!(layer.role, LayerRole::Signal | LayerRole::Mixed) {
                continue;
            }

            // Collect all zones on this layer sorted by `(Reverse(priority), zone_index)` (ADR-0006).
            let mut layer_zones: Vec<usize> = board
                .zones
                .iter()
                .enumerate()
                .filter(|(_, z)| z.layer == layer.id)
                .map(|(zi, _)| zi)
                .collect();
            if layer_zones.is_empty() {
                continue;
            }
            layer_zones.sort_by_key(|&zi| (Reverse(board.zones[zi].priority), zi));

            layer_winner.fill(NO_ZONE);
            for &zi in &layer_zones {
                let zone = &board.zones[zi];
                let Some(bbox) = zone.outline.bbox() else {
                    continue;
                };
                let ipoly = IndexedPolygon::new(&zone.outline);
                let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, 0.0);
                for y in y0..=y1 {
                    let row = (y as usize) * (geom.nx as usize);
                    for x in x0..=x1 {
                        let xy = row + (x as usize);
                        if layer_winner[xy] != NO_ZONE {
                            continue;
                        }
                        if ipoly.contains_point(geom.cell_point(x, y)) {
                            layer_winner[xy] = zi as u32;
                        }
                    }
                }
            }

            let layer_offset = (l as usize) * plane;
            for xy in 0..plane {
                let winner = layer_winner[xy];
                if winner != NO_ZONE && zone_ortho_cost[winner as usize] > 0 {
                    penalized_zone[layer_offset + xy] = winner;
                }
            }
        }

        Self {
            penalized_zone,
            zone_ortho_cost,
            zone_diag_cost,
        }
    }

    /// `O(1)` foreign-net pour crossing penalty for stepping into cell `idx`.
    #[inline]
    pub(crate) fn step_penalty(
        &self,
        idx: usize,
        active_net: NetId,
        is_diag: bool,
        board: &Board,
    ) -> u32 {
        if self.penalized_zone.is_empty() {
            return 0;
        }
        let zi = self.penalized_zone[idx];
        if zi == NO_ZONE || board.zones[zi as usize].net == active_net {
            return 0;
        }
        if is_diag {
            self.zone_diag_cost[zi as usize]
        } else {
            self.zone_ortho_cost[zi as usize]
        }
    }

    pub(crate) fn heap_bytes(&self) -> usize {
        (self.penalized_zone.capacity()
            + self.zone_ortho_cost.capacity()
            + self.zone_diag_cost.capacity())
            * std::mem::size_of::<u32>()
    }
}

/// Per-`Power`-layer **Anti-Pad** web proximity grid (ADR-0009, ADR-0011).
struct PowerPlaneGrid {
    /// Winning `zone_index` at each 2D cell `(x, y)` on this `Power` layer, or `NO_ZONE`.
    zone_owner: Vec<u32>,
    /// Count of static foreign **Anti-Pad** neighbors (THT/NPTH barrels + fixed/locked vias)
    /// that would leave `< zone.min_thickness` of copper web against a foreign via at `(x, y)`.
    static_count: Vec<u16>,
    /// Count of dynamic foreign **Anti-Pad** neighbors (routed vias) at `(x, y)`.
    dyn_count: Vec<u16>,
    /// Temporary stamps applied during `route_net_components` for rollback on net exit.
    temp_stamps: Vec<u32>,
}

impl PowerPlaneGrid {
    fn heap_bytes(&self) -> usize {
        self.zone_owner.capacity() * std::mem::size_of::<u32>()
            + self.static_count.capacity() * std::mem::size_of::<u16>()
            + self.dyn_count.capacity() * std::mem::size_of::<u16>()
            + self.temp_stamps.capacity() * std::mem::size_of::<u32>()
    }
}

/// `O(1)` **Anti-Pad** web-preservation penalty grid scoped strictly to `LayerRole::Power`
/// layers (ADR-0009, ADR-0011).
///
/// Allocates `0` bytes when `antipad_web_cost == 0` or no `Power` layer has a **Zone Outline**.
pub(crate) struct AntipadWebGrid {
    /// Penalty per offending neighbor (capped at `2 * antipad_web_cost` per via).
    antipad_web_cost: u32,
    /// Map from stackup layer index `l: u8` -> index into `planes`, or `u8::MAX` if none.
    layer_to_plane: [u8; 256],
    /// Per-`Power`-layer grids.
    planes: Vec<PowerPlaneGrid>,
    /// Precomputed base disk halo offsets per `zone_index` for two routed vias with default
    /// clearance: `2 * (via_diameter/2 + eff_zone_clr) + zone.min_thickness`.
    zone_via_halos: Vec<Vec<(i32, i32)>>,
}

impl AntipadWebGrid {
    pub(crate) fn new(geom: GridGeom, board: &Board, cfg: &GridConfig, fixed_vias: &[Via]) -> Self {
        let mut layer_to_plane = [u8::MAX; 256];
        if cfg.antipad_web_cost == 0 || board.zones.is_empty() {
            return Self {
                antipad_web_cost: cfg.antipad_web_cost,
                layer_to_plane,
                planes: Vec::new(),
                zone_via_halos: Vec::new(),
            };
        }

        let plane_cells = (geom.nx as usize) * (geom.ny as usize);
        let pitch_f = geom.pitch as f64;
        let half_v = board.rules.via_diameter.half_f64();

        // Precompute default-clearance dynamic via-to-via antipad halos per zone.
        let mut zone_via_halos: Vec<Vec<(i32, i32)>> = vec![Vec::new(); board.zones.len()];
        let mut planes: Vec<PowerPlaneGrid> = Vec::new();

        for l in 0..geom.nl {
            let layer = &board.layers[l as usize];
            if layer.role != LayerRole::Power {
                continue;
            }
            let mut layer_zones: Vec<usize> = board
                .zones
                .iter()
                .enumerate()
                .filter(|(_, z)| z.layer == layer.id)
                .map(|(zi, _)| zi)
                .collect();
            if layer_zones.is_empty() {
                continue;
            }
            layer_zones.sort_by_key(|&zi| (Reverse(board.zones[zi].priority), zi));

            let mut zone_owner = vec![NO_ZONE; plane_cells];
            for &zi in &layer_zones {
                let zone = &board.zones[zi];
                let Some(bbox) = zone.outline.bbox() else {
                    continue;
                };
                let ipoly = IndexedPolygon::new(&zone.outline);
                let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, 0.0);
                for y in y0..=y1 {
                    let row = (y as usize) * (geom.nx as usize);
                    for x in x0..=x1 {
                        let xy = row + (x as usize);
                        if zone_owner[xy] != NO_ZONE {
                            continue;
                        }
                        if ipoly.contains_point(geom.cell_point(x, y)) {
                            zone_owner[xy] = zi as u32;
                        }
                    }
                }

                // Base via-to-via antipad threshold for this zone:
                // r_antipad_1 + r_antipad_2 + zone.min_thickness
                let base_clr = zone
                    .clearance
                    .max(board.effective_clearance(Some(zone.net), None))
                    .0 as f64;
                let thresh = 2.0 * (half_v + base_clr) + zone.min_thickness.0 as f64;
                zone_via_halos[zi] = build_disk_halo(thresh, pitch_f);
            }

            let mut static_count = vec![0u16; plane_cells];

            // 1. Stamp static foreign THT / NPTH barrels that punch an Anti-Pad in a zone on this Power layer.
            for pad in &board.pads {
                let Some(pad_drill) = pad.drill else {
                    continue;
                };

                // Determine which zones on this Power layer this pad punches an Anti-Pad in.
                for &zi in &layer_zones {
                    let zone = &board.zones[zi];
                    let connects_to_zone = pad.net == Some(zone.net)
                        && pad.zone_connect != Some(PadConnection::None)
                        && zone.pad_connection != PadConnection::None;
                    if connects_to_zone {
                        continue;
                    }

                    let eff_clr_pad = board
                        .effective_pad_zone_clearance(pad, zone.net, Some(zone.clearance))
                        .0 as f64;
                    let eff_clr_cand = zone
                        .clearance
                        .max(board.effective_clearance(Some(zone.net), None))
                        .0 as f64;
                    let r_antipad_cand = half_v + eff_clr_cand;
                    let pad_on_layer = pad.layers.contains(layer.id);
                    let pad_outer_r = if pad_on_layer {
                        pad.shape.bounding_radius_nm()
                    } else {
                        pad_drill.bounding_radius_nm()
                    };
                    let r_antipad_pad = pad_outer_r + eff_clr_pad;
                    let anchor_pt = if pad_on_layer {
                        pad.copper_center()
                    } else {
                        pad.position
                    };
                    let (ax, ay) = geom.snap_point(anchor_pt);
                    let anchor_xy = (ay as usize) * (geom.nx as usize) + (ax as usize);

                    // Verify this pad actually punches an Anti-Pad in this zone.
                    let in_zone = zone_owner[anchor_xy] == zi as u32
                        || point_to_polygon_distance_nm(anchor_pt, &zone.outline) <= r_antipad_pad;
                    if !in_zone {
                        continue;
                    }

                    let reach = r_antipad_pad + r_antipad_cand + zone.min_thickness.0 as f64;
                    let edge_thresh = eff_clr_pad + r_antipad_cand + zone.min_thickness.0 as f64;
                    let query_box = if pad_on_layer {
                        pad.bbox()
                    } else {
                        pad.drill_bbox()
                            .unwrap_or_else(|| Rect::new(pad.position, pad.position))
                    };
                    let (x0, x1, y0, y1) = geom.bbox_cell_range(query_box, reach);
                    for y in y0..=y1 {
                        let row = (y as usize) * (geom.nx as usize);
                        for x in x0..=x1 {
                            let xy = row + (x as usize);
                            if zone_owner[xy] != zi as u32 {
                                continue;
                            }
                            let pt = geom.cell_point(x, y);
                            let edge_dist = if pad_on_layer {
                                point_to_pad_distance_nm(pt, pad)
                            } else {
                                pcb_core::distance::point_to_pad_drill_distance_nm(pt, pad)
                                    .unwrap_or(f64::INFINITY)
                            };
                            if edge_dist + 1.0 < edge_thresh {
                                static_count[xy] = static_count[xy].saturating_add(1);
                            }
                        }
                    }
                }
            }

            // 2. Stamp fixed/locked foreign vias (e.g., Plane Fanout or Stitching Vias) spanning this layer.
            for via in fixed_vias {
                if !via.spans_layer(layer.id) {
                    continue;
                }
                let (vx, vy) = geom.snap_point(via.position);
                let via_xy = (vy as usize) * (geom.nx as usize) + (vx as usize);
                for &zi in &layer_zones {
                    let zone = &board.zones[zi];
                    if via.net == zone.net {
                        continue;
                    }
                    let eff_clr_via = zone
                        .clearance
                        .max(board.effective_clearance(Some(zone.net), Some(via.net)))
                        .0 as f64;
                    let eff_clr_cand = zone
                        .clearance
                        .max(board.effective_clearance(Some(zone.net), None))
                        .0 as f64;
                    let r_antipad_via = via.diameter.half_f64() + eff_clr_via;
                    let r_antipad_cand = half_v + eff_clr_cand;
                    let in_zone = zone_owner[via_xy] == zi as u32
                        || point_to_polygon_distance_nm(via.position, &zone.outline)
                            <= r_antipad_via;
                    if !in_zone {
                        continue;
                    }
                    let thresh = r_antipad_via + r_antipad_cand + zone.min_thickness.0 as f64;
                    let (x0, x1, y0, y1) =
                        geom.bbox_cell_range(Rect::new(via.position, via.position), thresh);
                    for y in y0..=y1 {
                        let row = (y as usize) * (geom.nx as usize);
                        for x in x0..=x1 {
                            let xy = row + (x as usize);
                            if zone_owner[xy] != zi as u32 {
                                continue;
                            }
                            let pt = geom.cell_point(x, y);
                            if pt.distance_nm(via.position) + 1.0 < thresh {
                                static_count[xy] = static_count[xy].saturating_add(1);
                            }
                        }
                    }
                }
            }

            let plane_idx = planes.len() as u8;
            layer_to_plane[l as usize] = plane_idx;
            planes.push(PowerPlaneGrid {
                zone_owner,
                static_count,
                dyn_count: vec![0u16; plane_cells],
                temp_stamps: Vec::new(),
            });
        }

        Self {
            antipad_web_cost: cfg.antipad_web_cost,
            layer_to_plane,
            planes,
            zone_via_halos,
        }
    }

    #[inline]
    pub(crate) fn is_active(&self) -> bool {
        !self.planes.is_empty()
    }

    /// `O(1)` **Anti-Pad** web proximity penalty for placing a via of `active_net` at `(x, y)`
    /// spanning `lo..=hi`. Capped at `2 * antipad_web_cost` per via (ADR-0011).
    #[inline]
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn via_penalty(
        &self,
        geom: GridGeom,
        x: u32,
        y: u32,
        lo: u8,
        hi: u8,
        active_net: NetId,
        board: &Board,
    ) -> u32 {
        if !self.is_active() {
            return 0;
        }
        let xy = (y as usize) * (geom.nx as usize) + (x as usize);
        let mut total_neighbors = 0u32;
        for sl in lo..=hi {
            let p_idx = self.layer_to_plane[sl as usize];
            if p_idx == u8::MAX {
                continue;
            }
            let plane = &self.planes[p_idx as usize];
            let zi = plane.zone_owner[xy];
            if zi == NO_ZONE || board.zones[zi as usize].net == active_net {
                continue;
            }
            let count = (plane.static_count[xy] as u32) + (plane.dyn_count[xy] as u32);
            total_neighbors = total_neighbors.saturating_add(count);
            if total_neighbors >= 2 {
                return self.antipad_web_cost.saturating_mul(2);
            }
        }
        total_neighbors.min(2).saturating_mul(self.antipad_web_cost)
    }

    /// Stamp (`delta > 0`) or unstamp (`delta < 0`) a routed grid via `(vx, vy, lo, hi)` on
    /// `via_net` into `dyn_count` across all spanned `Power` layers.
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn stamp_grid_via(
        &mut self,
        geom: GridGeom,
        board: &Board,
        vx: u32,
        vy: u32,
        lo: u8,
        hi: u8,
        via_net: NetId,
        delta: i32,
    ) {
        if !self.is_active() {
            return;
        }
        let eff_via_d = board.effective_via_diameter(via_net);
        if eff_via_d != board.rules.via_diameter {
            self.stamp_seeded_via(
                geom,
                board,
                geom.cell_point(vx, vy),
                eff_via_d,
                lo,
                hi,
                via_net,
                delta,
            );
            return;
        }
        let via_xy = (vy as usize) * (geom.nx as usize) + (vx as usize);
        for sl in lo..=hi {
            let p_idx = self.layer_to_plane[sl as usize];
            if p_idx == u8::MAX {
                continue;
            }
            let plane = &mut self.planes[p_idx as usize];
            let zi = plane.zone_owner[via_xy];
            if zi == NO_ZONE || board.zones[zi as usize].net == via_net {
                continue;
            }
            let halo = &self.zone_via_halos[zi as usize];
            for &(dx, dy) in halo {
                if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                    let nxy = (ny as usize) * (geom.nx as usize) + (nx as usize);
                    if plane.zone_owner[nxy] == zi {
                        plane.dyn_count[nxy] =
                            plane.dyn_count[nxy].saturating_add_signed(delta as i16);
                    }
                }
            }
        }
    }

    /// Stamp (`delta > 0`) or unstamp (`delta < 0`) an arbitrary-position seeded via
    /// `(pos, diameter, lo, hi)` on `via_net` into `dyn_count`.
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn stamp_seeded_via(
        &mut self,
        geom: GridGeom,
        board: &Board,
        pos: Point,
        diameter: Nm,
        lo: u8,
        hi: u8,
        via_net: NetId,
        delta: i32,
    ) {
        if !self.is_active() {
            return;
        }
        let (vx, vy) = geom.snap_point(pos);
        let via_xy = (vy as usize) * (geom.nx as usize) + (vx as usize);
        let half_cand = board.rules.via_diameter.half_f64();
        for sl in lo..=hi {
            let p_idx = self.layer_to_plane[sl as usize];
            if p_idx == u8::MAX {
                continue;
            }
            let plane = &mut self.planes[p_idx as usize];
            let zi = plane.zone_owner[via_xy];
            if zi == NO_ZONE || board.zones[zi as usize].net == via_net {
                continue;
            }
            let zone = &board.zones[zi as usize];
            let eff_clr_via = zone
                .clearance
                .max(board.effective_clearance(Some(zone.net), Some(via_net)))
                .0 as f64;
            let eff_clr_cand = zone
                .clearance
                .max(board.effective_clearance(Some(zone.net), None))
                .0 as f64;
            let thresh = diameter.half_f64()
                + eff_clr_via
                + half_cand
                + eff_clr_cand
                + zone.min_thickness.0 as f64;
            let (x0, x1, y0, y1) = geom.bbox_cell_range(Rect::new(pos, pos), thresh);
            for y in y0..=y1 {
                let row = (y as usize) * (geom.nx as usize);
                for x in x0..=x1 {
                    let xy = row + (x as usize);
                    if plane.zone_owner[xy] != zi {
                        continue;
                    }
                    if geom.cell_point(x, y).distance_nm(pos) + 1.0 < thresh {
                        plane.dyn_count[xy] =
                            plane.dyn_count[xy].saturating_add_signed(delta as i16);
                    }
                }
            }
        }
    }

    /// Temporarily stamp a newly placed via during `route_net_components` on newly covered layers,
    /// recording every stamped cell for exact rollback in [`Self::rollback_temp_vias`].
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn stamp_temp_via(
        &mut self,
        geom: GridGeom,
        board: &Board,
        vx: u32,
        vy: u32,
        lo: u8,
        hi: u8,
        already_stamped: &[bool; 256],
        via_net: NetId,
    ) {
        if !self.is_active() {
            return;
        }
        let eff_via_d = board.effective_via_diameter(via_net);
        let custom_via_d = eff_via_d != board.rules.via_diameter;
        let pos = geom.cell_point(vx, vy);
        let half_cand = board.rules.via_diameter.half_f64();
        let via_xy = (vy as usize) * (geom.nx as usize) + (vx as usize);
        for sl in lo..=hi {
            if already_stamped[sl as usize] {
                continue;
            }
            let p_idx = self.layer_to_plane[sl as usize];
            if p_idx == u8::MAX {
                continue;
            }
            let plane = &mut self.planes[p_idx as usize];
            let zi = plane.zone_owner[via_xy];
            if zi == NO_ZONE || board.zones[zi as usize].net == via_net {
                continue;
            }
            if custom_via_d {
                let zone = &board.zones[zi as usize];
                let eff_clr_via = zone
                    .clearance
                    .max(board.effective_clearance(Some(zone.net), Some(via_net)))
                    .0 as f64;
                let eff_clr_cand = zone
                    .clearance
                    .max(board.effective_clearance(Some(zone.net), None))
                    .0 as f64;
                let thresh = eff_via_d.half_f64()
                    + eff_clr_via
                    + half_cand
                    + eff_clr_cand
                    + zone.min_thickness.0 as f64;
                let (x0, x1, y0, y1) = geom.bbox_cell_range(Rect::new(pos, pos), thresh);
                for y in y0..=y1 {
                    let row = (y as usize) * (geom.nx as usize);
                    for x in x0..=x1 {
                        let nxy = row + (x as usize);
                        if plane.zone_owner[nxy] != zi {
                            continue;
                        }
                        if geom.cell_point(x, y).distance_nm(pos) + 1.0 < thresh {
                            plane.dyn_count[nxy] = plane.dyn_count[nxy].saturating_add(1);
                            plane.temp_stamps.push(nxy as u32);
                        }
                    }
                }
            } else {
                let halo = &self.zone_via_halos[zi as usize];
                for &(dx, dy) in halo {
                    if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                        let nxy = (ny as usize) * (geom.nx as usize) + (nx as usize);
                        if plane.zone_owner[nxy] == zi {
                            plane.dyn_count[nxy] = plane.dyn_count[nxy].saturating_add(1);
                            plane.temp_stamps.push(nxy as u32);
                        }
                    }
                }
            }
        }
    }

    /// Exact rollback of all temporary stamps from [`Self::stamp_temp_via`].
    pub(crate) fn rollback_temp_vias(&mut self) {
        for plane in &mut self.planes {
            for nxy in plane.temp_stamps.drain(..) {
                plane.dyn_count[nxy as usize] = plane.dyn_count[nxy as usize].saturating_sub(1);
            }
        }
    }

    pub(crate) fn heap_bytes(&self) -> usize {
        let planes_inner: usize = self.planes.iter().map(PowerPlaneGrid::heap_bytes).sum();
        let halos_inner: usize = self
            .zone_via_halos
            .iter()
            .map(|h| h.capacity() * std::mem::size_of::<(i32, i32)>())
            .sum();
        self.planes.capacity() * std::mem::size_of::<PowerPlaneGrid>()
            + planes_inner
            + self.zone_via_halos.capacity() * std::mem::size_of::<Vec<(i32, i32)>>()
            + halos_inner
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{
        Layer, LayerId, LayerSet, PadShape, Polygon, ZoneOutline, penalized_pour_zone_flags,
    };

    fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1))
    }

    #[test]
    fn pour_penalty_three_case_reference_layer_selection() {
        // Case 1: 4-layer board where GND has a Power-layer zone on In1.Cu AND outer-layer zones ->
        // NONE of GND's zones are penalized.
        let mut b1 =
            Board::builder("case1", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gnd1 = b1.add_net("GND");
        let sig1 = b1.add_net("SIG");
        b1.add_zone_outline(ZoneOutline::new(
            gnd1,
            LayerId(0),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b1.add_zone_outline(ZoneOutline::new(
            gnd1,
            LayerId(1),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b1.add_zone_outline(ZoneOutline::new(
            gnd1,
            LayerId(3),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        let board1 = b1.build();
        assert_eq!(
            penalized_pour_zone_flags(&board1),
            vec![false, false, false]
        );
        let geom1 =
            GridGeom::try_new(board1.outline, board1.layers.len(), Nm::from_um(500)).unwrap();
        let grid1 = PourPenaltyGrid::new(geom1, &board1, &GridConfig::default());
        assert_eq!(grid1.heap_bytes(), 0, "Case 1 must allocate 0 bytes");
        assert_eq!(
            grid1.step_penalty(geom1.idx(5, 5, 0), sig1, false, &board1),
            0
        );

        // Case 2: 2-layer board with partial-layer GND pour on B.Cu only -> B.Cu penalized.
        let mut b2 = Board::builder("case2", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd2 = b2.add_net("GND");
        let sig2 = b2.add_net("SIG");
        b2.add_zone_outline(ZoneOutline::new(
            gnd2,
            LayerId(1),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        let board2 = b2.build();
        assert_eq!(penalized_pour_zone_flags(&board2), vec![true]);
        let geom2 =
            GridGeom::try_new(board2.outline, board2.layers.len(), Nm::from_um(500)).unwrap();
        let grid2 = PourPenaltyGrid::new(geom2, &board2, &GridConfig::default());
        assert_eq!(
            grid2.step_penalty(geom2.idx(5, 5, 0), sig2, false, &board2),
            0
        );
        assert_eq!(
            grid2.step_penalty(geom2.idx(5, 5, 1), sig2, false, &board2),
            40
        );
        assert_eq!(
            grid2.step_penalty(geom2.idx(5, 5, 1), sig2, true, &board2),
            56
        );
        assert_eq!(
            grid2.step_penalty(geom2.idx(5, 5, 1), gnd2, false, &board2),
            0,
            "active net's own zone must be exempt"
        );

        // Case 3a: 2-layer dual-sided pour with equal SMDs -> tie-break to B.Cu.
        let mut b3 = Board::builder("case3a", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd3 = b3.add_net("GND");
        b3.add_zone_outline(ZoneOutline::new(
            gnd3,
            LayerId(0),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b3.add_zone_outline(ZoneOutline::new(
            gnd3,
            LayerId(1),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        let board3 = b3.build();
        assert_eq!(penalized_pour_zone_flags(&board3), vec![false, true]);

        // Case 3b: 2-layer dual-sided pour with SMDs only on B.Cu -> F.Cu has fewer SMDs (0 < 2).
        let mut b3b = Board::builder("case3b", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd3b = b3b.add_net("GND");
        b3b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(gnd3b),
        );
        b3b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(gnd3b),
        );
        b3b.add_zone_outline(ZoneOutline::new(
            gnd3b,
            LayerId(0),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        b3b.add_zone_outline(ZoneOutline::new(
            gnd3b,
            LayerId(1),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        let board3b = b3b.build();
        assert_eq!(penalized_pour_zone_flags(&board3b), vec![true, false]);

        // Case 3 uses `case3_pour_cross_cost` (19 ortho / 26 diag), distinct from Case 2 (40 / 56).
        let sig3b = NetId(99);
        let geom3b =
            GridGeom::try_new(board3b.outline, board3b.layers.len(), Nm::from_um(500)).unwrap();
        let grid3b = PourPenaltyGrid::new(geom3b, &board3b, &GridConfig::default());
        assert_eq!(
            grid3b.step_penalty(geom3b.idx(5, 5, 0), sig3b, false, &board3b),
            19
        );
        assert_eq!(
            grid3b.step_penalty(geom3b.idx(5, 5, 0), sig3b, true, &board3b),
            26
        );
        assert_eq!(
            grid3b.step_penalty(geom3b.idx(5, 5, 1), sig3b, false, &board3b),
            0
        );

        // Disabling `case3_pour_cross_cost` allocates 0 bytes on a Case-3-only board even when
        // `pour_cross_cost > 0`.
        let grid3b_off = PourPenaltyGrid::new(
            geom3b,
            &board3b,
            &GridConfig {
                case3_pour_cross_cost: 0,
                ..Default::default()
            },
        );
        assert_eq!(grid3b_off.heap_bytes(), 0);
        assert_eq!(
            grid3b_off.step_penalty(geom3b.idx(5, 5, 0), sig3b, false, &board3b),
            0
        );

        // Disabling `pour_cross_cost` allocates 0 bytes on a Case-2-only board even when
        // `case3_pour_cross_cost > 0`, and disabling both allocates 0 bytes.
        let grid2_off = PourPenaltyGrid::new(
            geom2,
            &board2,
            &GridConfig {
                pour_cross_cost: 0,
                ..Default::default()
            },
        );
        assert_eq!(grid2_off.heap_bytes(), 0);
        let grid2_both_off = PourPenaltyGrid::new(
            geom2,
            &board2,
            &GridConfig {
                pour_cross_cost: 0,
                case3_pour_cross_cost: 0,
                ..Default::default()
            },
        );
        assert_eq!(grid2_both_off.heap_bytes(), 0);
        assert_eq!(
            scale_diag_cost(
                19,
                &GridConfig {
                    ortho_cost: 0,
                    ..Default::default()
                }
            ),
            19
        );
    }

    #[test]
    fn grid_engine_sets_case3_long_axis_preferred_direction_symmetrically() {
        use crate::grid::GridEngine;

        let make_tall = |smd_layer: LayerId| -> Board {
            let mut b = Board::builder("tall_c3", Rect::from_mm(0.0, 0.0, 10.0, 30.0)).layers(2);
            let gnd = b.add_net("GND");
            b.add_smd_circle_pad(
                "S1",
                Point::mm(5.0, 5.0),
                Nm::from_mm(1.0),
                smd_layer,
                Some(gnd),
            );
            b.add_zone_outline(ZoneOutline::new(
                gnd,
                LayerId(0),
                rect_poly(0.0, 0.0, 10.0, 30.0),
                Nm::from_um(400),
            ));
            b.add_zone_outline(ZoneOutline::new(
                gnd,
                LayerId(1),
                rect_poly(0.0, 0.0, 10.0, 30.0),
                Nm::from_um(400),
            ));
            b.build()
        };

        let cfg = GridConfig::default();
        // Tall bottom-SMD: F.Cu penalized -> F.Cu = V (false), B.Cu = H (true).
        let b_bot = make_tall(LayerId(1));
        let eng_bot = GridEngine::new(&b_bot, &cfg).unwrap();
        assert!(!eng_bot.layer_prefer_horiz[0]);
        assert!(eng_bot.layer_prefer_horiz[1]);

        // Tall top-SMD: B.Cu penalized -> F.Cu = H (true), B.Cu = V (false).
        let b_top = make_tall(LayerId(0));
        let eng_top = GridEngine::new(&b_top, &cfg).unwrap();
        assert!(eng_top.layer_prefer_horiz[0]);
        assert!(!eng_top.layer_prefer_horiz[1]);
    }

    #[test]
    fn pour_penalty_respects_priority_and_zero_disable() {
        // Two overlapping zones on B.Cu: low-priority GND (penalized) and high-priority VCC
        // (also has a Power-layer zone, so unpenalized). High-priority VCC wins inside its rect!
        let mut b =
            Board::builder("priority", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let sig = b.add_net("SIG");

        let mut z_gnd = ZoneOutline::new(
            gnd,
            LayerId(2),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        );
        z_gnd.priority = 0;
        let mut z_vcc_b = ZoneOutline::new(
            vcc,
            LayerId(2),
            rect_poly(5.0, 5.0, 15.0, 15.0),
            Nm::from_um(500),
        );
        z_vcc_b.priority = 2;
        let z_vcc_pwr = ZoneOutline::new(
            vcc,
            LayerId(1),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        );
        b.add_zone_outline(z_gnd);
        b.add_zone_outline(z_vcc_b);
        b.add_zone_outline(z_vcc_pwr);

        let board = b.build();
        let geom = GridGeom::try_new(board.outline, board.layers.len(), Nm::from_mm(1.0)).unwrap();
        let grid = PourPenaltyGrid::new(geom, &board, &GridConfig::default());

        // Inside VCC high-priority window (10, 10) on B.Cu (l=2): VCC wins and is unpenalized -> 0.
        assert_eq!(
            grid.step_penalty(geom.idx(10, 10, 2), sig, false, &board),
            0
        );
        // Outside VCC window (2, 2) on B.Cu (l=2): GND wins and is penalized -> 40.
        assert_eq!(grid.step_penalty(geom.idx(2, 2, 2), sig, false, &board), 40);

        // Setting pour_cross_cost = 0 disables penalty and allocates 0 bytes.
        let cfg_off = GridConfig {
            pour_cross_cost: 0,
            ..Default::default()
        };
        let grid_off = PourPenaltyGrid::new(geom, &board, &cfg_off);
        assert_eq!(grid_off.heap_bytes(), 0);
        assert_eq!(
            grid_off.step_penalty(geom.idx(2, 2, 2), sig, false, &board),
            0
        );
    }

    #[test]
    fn antipad_web_grid_counts_static_and_dynamic_and_caps_at_2x() {
        let mut b =
            Board::builder("antipad", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let sig1 = b.add_net("SIG1");
        let sig2 = b.add_net("SIG2");

        // GND Power plane on In1.Cu with clearance=0.5mm, min_thickness=0.25mm.
        // Default via_diameter=0.6mm (r=0.3mm) -> r_antipad_via = 0.8mm.
        // Via-to-via threshold = 0.8 + 0.8 + 0.25 = 1.85mm.
        b.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(500),
        ));
        // Foreign THT pad at (5.0, 10.0), diameter=1.0mm (r=0.5mm), drill=0.6mm.
        // r_antipad_pad = 0.5 + 0.5 = 1.0mm -> threshold to via = 1.0 + 0.8 + 0.25 = 2.05mm.
        b.add_pad(
            "THT_F",
            Point::mm(5.0, 10.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::All,
            Some(sig1),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );
        // Same-net GND THT pad at (15.0, 10.0) -> does NOT punch a foreign Anti-Pad!
        b.add_pad(
            "THT_GND",
            Point::mm(15.0, 10.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::All,
            Some(gnd),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );
        let board = b.build();
        let cfg = GridConfig::default(); // pitch=0.25mm, antipad_web_cost=150
        let geom = GridGeom::try_new(board.outline, board.layers.len(), cfg.pitch).unwrap();

        let locked_via = Via {
            net: sig1,
            position: Point::mm(6.5, 10.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let mut grid = AntipadWebGrid::new(geom, &board, &cfg, &[locked_via]);

        // At (6.0, 10.0): dist to THT_F = 1.0mm (< 2.05mm) AND dist to locked_via = 0.5mm (< 1.85mm) -> 2 neighbors -> 300!
        let (x_both, y_both) = geom.snap_point(Point::mm(6.0, 10.0));
        assert_eq!(
            grid.via_penalty(geom, x_both, y_both, 0, 2, sig2, &board),
            300
        );
        // Same-net GND via at (6.0, 10.0) does NOT punch an Anti-Pad -> 0!
        assert_eq!(grid.via_penalty(geom, x_both, y_both, 0, 2, gnd, &board), 0);

        // Near same-net THT_GND at (15.5, 10.0) -> 0!
        let (x_gnd, y_gnd) = geom.snap_point(Point::mm(15.5, 10.0));
        assert_eq!(grid.via_penalty(geom, x_gnd, y_gnd, 0, 2, sig2, &board), 0);

        // Add a dynamic routed via at (6.0, 10.5) -> 3 neighbors at (6.0, 10.0), still capped at 2x = 300!
        let (xd, yd) = geom.snap_point(Point::mm(6.0, 10.5));
        grid.stamp_grid_via(geom, &board, xd, yd, 0, 2, sig1, 1);
        assert_eq!(
            grid.via_penalty(geom, x_both, y_both, 0, 2, sig2, &board),
            300
        );

        // Near dynamic via only (away from THT_F and locked_via): e.g., (6.0, 12.0) -> dist to (6.0, 10.5) is 1.5mm (< 1.85mm),
        // dist to THT_F (5.0, 10.0) is sqrt(5)=2.236mm (> 2.05mm), dist to locked_via (6.5, 10.0) is sqrt(4.25)=2.06mm (> 1.85mm) -> 1 neighbor -> 150!
        let (x_one, y_one) = geom.snap_point(Point::mm(6.0, 12.0));
        assert_eq!(
            grid.via_penalty(geom, x_one, y_one, 0, 2, sig2, &board),
            150
        );

        // Unstamp dynamic via -> back to 0!
        grid.stamp_grid_via(geom, &board, xd, yd, 0, 2, sig1, -1);
        assert_eq!(grid.via_penalty(geom, x_one, y_one, 0, 2, sig2, &board), 0);
    }

    #[test]
    fn penalized_zone_flags_distinguish_partial_multi_net_and_non_routable_layers() {
        // F.Cu (Signal, 1 SMD), In1.Cu (Jumper - non-routable, non-Power), B.Cu (Signal, 0 SMDs).
        // best_ref_layer_id = B.Cu.
        // Net A has zones on F.Cu and In1.Cu (partial routable coverage -> Case 2: F.Cu penalized, In1.Cu NOT).
        // Net B has a zone on B.Cu only (partial routable coverage -> Case 2: B.Cu penalized).
        let mut b = Board::builder("zone_flags_partial", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Jumper),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let net_a = b.add_net("A");
        let net_b = b.add_net("B");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(net_a),
        );
        b.add_zone_outline(ZoneOutline::new(
            net_a,
            LayerId(0),
            rect_poly(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(250),
        ));
        b.add_zone_outline(ZoneOutline::new(
            net_a,
            LayerId(1),
            rect_poly(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(250),
        ));
        b.add_zone_outline(ZoneOutline::new(
            net_b,
            LayerId(2),
            rect_poly(0.0, 0.0, 10.0, 10.0),
            Nm::from_um(250),
        ));
        let board = b.build();

        let flags = penalized_pour_zone_flags(&board);
        assert_eq!(flags, vec![true, false, true]);
    }

    #[test]
    fn antipad_web_grid_stamp_grid_seeded_and_temp_vias() {
        // Non-square board (16mm x 12mm) with a localized Power-layer zone [6..12, 4..10]
        // so out-of-zone cells and mutated 2D index math land in NO_ZONE.
        let mut b = Board::builder("antipad_stamps", Rect::from_mm(0.0, 0.0, 16.0, 12.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let sig1 = b.add_net("SIG1");
        let sig2 = b.add_net("SIG2");

        let mut zone = ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(6.0, 4.0, 12.0, 10.0),
            Nm::from_um(500),
        );
        zone.min_thickness = Nm::from_um(250);
        b.add_zone_outline(zone);
        let board = b.build();
        let cfg = GridConfig::default(); // pitch=0.25mm, antipad_web_cost=150
        let geom = GridGeom::try_new(board.outline, board.layers.len(), cfg.pitch).unwrap();

        // Inactive grid check (antipad_web_cost = 0).
        let cfg_zero = GridConfig {
            antipad_web_cost: 0,
            ..Default::default()
        };
        let mut inactive = AntipadWebGrid::new(geom, &board, &cfg_zero, &[]);
        assert!(!inactive.is_active());
        let (x_in, y_in) = geom.snap_point(Point::mm(8.0, 4.0));
        inactive.stamp_seeded_via(
            geom,
            &board,
            Point::mm(8.0, 4.0),
            Nm::from_um(600),
            0,
            2,
            sig1,
            1,
        );
        inactive.stamp_temp_via(geom, &board, x_in, y_in, 0, 2, &[false; 256], sig1);
        assert_eq!(
            inactive.via_penalty(geom, x_in, y_in, 0, 2, sig2, &board),
            0
        );

        let mut grid = AntipadWebGrid::new(geom, &board, &cfg, &[]);
        assert!(grid.is_active());

        let (x_out, y_out) = geom.snap_point(Point::mm(2.0, 2.0));
        let (x_near, y_near) = geom.snap_point(Point::mm(9.0, 4.0)); // 1.0mm from (8.0, 4.0)
        let (x_edge_out, y_edge_out) = geom.snap_point(Point::mm(5.75, 4.0)); // outside zone, 2.25mm away

        // 1. stamp_grid_via: same-net and out-of-zone are no-ops; foreign in-zone stamps and unstamps.
        //    (8.0, 4.0) sits on the bottom edge of the zone [6..12, 4..10], so `vy * nx - vx`
        //    lands on row `vy - 1` (y = 3.75mm, outside the zone), killing `+` -> `-`.
        grid.stamp_grid_via(geom, &board, x_in, y_in, 0, 2, gnd, 1);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );
        grid.stamp_grid_via(geom, &board, x_out, y_out, 0, 2, sig1, 1);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );

        grid.stamp_grid_via(geom, &board, x_in, y_in, 0, 2, sig1, 1);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            150
        );
        grid.stamp_grid_via(geom, &board, x_in, y_in, 0, 2, sig1, -1);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );

        // 2. stamp_seeded_via:
        //    via diameter = 0.9mm (r=0.45mm), eff_clr_via = 0.5mm, half_cand = 0.3mm,
        //    eff_clr_cand = 0.5mm, min_thickness = 0.25mm => thresh = 2.00mm = 2_000_000 nm!
        let seeded_diam = Nm::from_um(900);
        // Same-net inside zone -> no-op.
        grid.stamp_seeded_via(geom, &board, Point::mm(8.0, 4.0), seeded_diam, 0, 2, gnd, 1);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );
        // Foreign outside zone -> no-op.
        grid.stamp_seeded_via(
            geom,
            &board,
            Point::mm(2.0, 2.0),
            seeded_diam,
            0,
            2,
            sig1,
            1,
        );
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );

        // Foreign inside zone at (8.0, 4.0), shifted by +1 nm in x so distance to (10.0, 4.0)
        // is 1_999_999 nm: `dist + 1.0 == 2_000_000.0` (NOT `< thresh`), killing `+ 1.0` -> `- 1.0`,
        // `* 1.0`, and `<` -> `<=`!
        let pos_eps = Point::nm(Nm::from_mm(8.0).0 + 1, Nm::from_mm(4.0).0);
        grid.stamp_seeded_via(geom, &board, pos_eps, seeded_diam, 0, 2, sig1, 1);

        // Inside threshold: (9.75, 4.0) is 1.749999 mm < 2.00 mm -> penalized!
        let (x_inside, y_inside) = geom.snap_point(Point::mm(9.75, 4.0));
        assert_eq!(
            grid.via_penalty(geom, x_inside, y_inside, 0, 2, sig2, &board),
            150
        );
        // Exact boundary: (10.0, 4.0) is 1_999_999 nm -> dist + 1.0 == thresh -> NOT penalized!
        let (x_boundary, y_boundary) = geom.snap_point(Point::mm(10.0, 4.0));
        assert_eq!(
            grid.via_penalty(geom, x_boundary, y_boundary, 0, 2, sig2, &board),
            0
        );
        // Outside zone (5.75, 4.0) -> NOT stamped.
        assert_eq!(
            grid.via_penalty(geom, x_edge_out, y_edge_out, 0, 2, sig2, &board),
            0
        );
        // Also check a cell inside zone near boundary (6.25, 4.0) at 1.75mm < 2.0mm -> penalized!
        let (x_left_in, y_left_in) = geom.snap_point(Point::mm(6.25, 4.0));
        assert_eq!(
            grid.via_penalty(geom, x_left_in, y_left_in, 0, 2, sig2, &board),
            150
        );
        // Outside zone at (5.75, 4.0) must have dyn_count == 0 (never stamped across zone boundary).
        let (x_left_out, y_left_out) = geom.snap_point(Point::mm(5.75, 4.0));
        let out_xy = (y_left_out as usize) * (geom.nx as usize) + (x_left_out as usize);
        assert_eq!(grid.planes[0].dyn_count[out_xy], 0);

        // Unstamp seeded via -> back to 0!
        grid.stamp_seeded_via(geom, &board, pos_eps, seeded_diam, 0, 2, sig1, -1);
        assert_eq!(
            grid.via_penalty(geom, x_inside, y_inside, 0, 2, sig2, &board),
            0
        );

        // 3. stamp_temp_via & rollback_temp_vias:
        let mut already = [false; 256];
        already[1] = true;
        // Already stamped on layer 1 -> no-op.
        grid.stamp_temp_via(geom, &board, x_in, y_in, 0, 2, &already, sig1);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );

        // Same-net -> no-op.
        grid.stamp_temp_via(geom, &board, x_in, y_in, 0, 2, &[false; 256], gnd);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );

        // Out-of-zone -> no-op.
        grid.stamp_temp_via(geom, &board, x_out, y_out, 0, 2, &[false; 256], sig1);
        assert_eq!(
            grid.via_penalty(geom, x_near, y_near, 0, 2, sig2, &board),
            0
        );

        // Foreign in-zone near zone bottom-left edge (6.5, 4.0) -> stamps inside zone, NOT outside!
        let (x_near_edge, y_near_edge) = geom.snap_point(Point::mm(6.5, 4.0));
        grid.stamp_temp_via(
            geom,
            &board,
            x_near_edge,
            y_near_edge,
            0,
            2,
            &[false; 256],
            sig1,
        );
        assert_eq!(
            grid.via_penalty(geom, x_left_in, y_left_in, 0, 2, sig2, &board),
            150
        );
        assert_eq!(grid.planes[0].dyn_count[out_xy], 0);

        // Rollback clears temp stamps completely.
        grid.rollback_temp_vias();
        assert_eq!(
            grid.via_penalty(geom, x_left_in, y_left_in, 0, 2, sig2, &board),
            0
        );
    }

    #[test]
    fn antipad_web_grid_custom_via_diameter_grid_and_temp_stamps() {
        let mut b = Board::builder("antipad_custom_via", Rect::from_mm(0.0, 0.0, 16.0, 12.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let sig_wide = b.add_net("SIG_WIDE");
        let sig2 = b.add_net("SIG2");

        let mut zone = ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(6.0, 4.0, 12.0, 10.0),
            Nm::from_um(500),
        );
        // 250_001 nm so that for sig_wide (d=1.4mm, r=700um):
        // thresh = 700_000 + 500_000 + 300_000 + 500_000 + 250_001 = 2_250_001 nm.
        // Base via (d=0.6mm, r=300um) has thresh_base = 1_850_001 nm.
        zone.min_thickness = Nm(250_001);
        b.add_zone_outline(zone);
        let mut board = b.build();
        board
            .nets
            .iter_mut()
            .find(|n| n.id == sig_wide)
            .unwrap()
            .via_diameter = Some(Nm::from_um(1400));

        let cfg = GridConfig::default(); // pitch=0.25mm, antipad_web_cost=150
        let geom = GridGeom::try_new(board.outline, board.layers.len(), cfg.pitch).unwrap();
        let mut grid = AntipadWebGrid::new(geom, &board, &cfg, &[]);
        assert!(grid.is_active());

        let (vx, vy) = geom.snap_point(Point::mm(8.0, 6.0));
        // 2.00mm away (inside wide thresh 2.250001mm, outside base thresh 1.850001mm,
        // and > thresh - 2 * min_term = 1.749999mm so every `+` -> `-` misses it).
        let (x_in_ring, y_in_ring) = geom.snap_point(Point::mm(10.0, 6.0));
        // 2.25mm away = 2_250_000 nm => dist + 1.0 == 2_250_001 == thresh (NOT < thresh).
        let (x_exact, y_exact) = geom.snap_point(Point::mm(10.25, 6.0));
        // Outside zone (x=5.75mm < 6.0mm), within thresh of (6.5, 6.0).
        let (x_near_edge, y_near_edge) = geom.snap_point(Point::mm(6.5, 6.0));
        let (x_out_zone, y_out_zone) = geom.snap_point(Point::mm(5.75, 6.0));
        let out_xy = (y_out_zone as usize) * (geom.nx as usize) + (x_out_zone as usize);

        // 1. stamp_grid_via with custom via diameter delegates to stamp_seeded_via.
        grid.stamp_grid_via(geom, &board, vx, vy, 0, 2, sig_wide, 1);
        assert_eq!(
            grid.via_penalty(geom, x_in_ring, y_in_ring, 0, 2, sig2, &board),
            150
        );
        assert_eq!(
            grid.via_penalty(geom, x_exact, y_exact, 0, 2, sig2, &board),
            0
        );
        grid.stamp_grid_via(geom, &board, vx, vy, 0, 2, sig_wide, -1);
        assert_eq!(
            grid.via_penalty(geom, x_in_ring, y_in_ring, 0, 2, sig2, &board),
            0
        );

        // 2. stamp_temp_via with custom via diameter stamps exact wide threshold & respects zone_owner.
        grid.stamp_temp_via(geom, &board, vx, vy, 0, 2, &[false; 256], sig_wide);
        assert_eq!(
            grid.via_penalty(geom, x_in_ring, y_in_ring, 0, 2, sig2, &board),
            150
        );
        assert_eq!(
            grid.via_penalty(geom, x_exact, y_exact, 0, 2, sig2, &board),
            0
        );
        grid.stamp_temp_via(
            geom,
            &board,
            x_near_edge,
            y_near_edge,
            0,
            2,
            &[false; 256],
            sig_wide,
        );
        assert_eq!(grid.planes[0].dyn_count[out_xy], 0);
        grid.rollback_temp_vias();
        assert_eq!(
            grid.via_penalty(geom, x_in_ring, y_in_ring, 0, 2, sig2, &board),
            0
        );
    }
}
