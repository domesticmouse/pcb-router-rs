use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_board_margin_nm, point_to_copper_graphic_distance_nm, point_to_keepout_distance_nm,
    point_to_pad_distance_nm, point_to_pad_drill_distance_nm, segment_to_board_margin_nm,
    segment_to_keepout_distance_nm, via_drill_to_pad_drill_separation_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{Board, CopperGraphic, NetId, Nm, Pad, Point, Rect, RouteError, Segment};

use crate::grid::{
    GridEngine, GridGeom, PAD_EDGE_NEARBY, STATIC_DIAG_BSLASH_BLOCKED, STATIC_DIAG_SLASH_BLOCKED,
    STATIC_ORTHO_E_BLOCKED, STATIC_ORTHO_N_BLOCKED, STATIC_TRACK_BLOCKED, STATIC_VIA_BLOCKED,
    can_expand_any_clearance, can_shrink_track_clearance, edge_nearby_reach_nm,
};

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

/// Partition stackup layer indices in `0..geom.nl` into flashed layers (`pad.layers.contains`)
/// and — when `pad.drill.is_some()` — unflashed barrel layers (`!pad.layers.contains`).
#[inline]
fn pad_flashed_and_unflashed_layers(
    geom: GridGeom,
    board: &Board,
    pad: &Pad,
    flashed_out: &mut [u8; 256],
    unflashed_out: &mut [u8; 256],
) -> (usize, usize) {
    let mut flashed_count = 0usize;
    let mut unflashed_count = 0usize;
    let has_drill = pad.drill.is_some();
    for l in 0..geom.nl {
        if pad.layers.contains(board.layers[l as usize].id) {
            flashed_out[flashed_count] = l;
            flashed_count += 1;
        } else if has_drill {
            unflashed_out[unflashed_count] = l;
            unflashed_count += 1;
        }
    }
    (flashed_count, unflashed_count)
}

#[inline]
fn pad_flashed_bbox(pad: &Pad) -> Rect {
    pad.total_bbox()
}

#[inline]
fn point_to_pad_flashed_distance_nm(pt: Point, pad: &Pad) -> f64 {
    let d_shape = point_to_pad_distance_nm(pt, pad);
    if let Some(d_drill) = point_to_pad_drill_distance_nm(pt, pad) {
        d_shape.min(d_drill)
    } else {
        d_shape
    }
}

/// Exact lazy BVH point-clearance check against foreign pads (including unflashed THT barrels)
/// on layer `l` for a probe feature of width/diameter `probe_w`, optional `probe_drill` (when
/// probing a candidate via), and net clearance `active_clr`.
#[expect(clippy::too_many_arguments)]
fn is_point_blocked_by_foreign_pad(
    board: &Board,
    pad_trees: &[AabbTree],
    max_clr: Nm,
    pt: Point,
    l: u8,
    active_net: NetId,
    probe_w: Nm,
    probe_drill: Option<Nm>,
    active_clr: Nm,
) -> bool {
    let half_p = probe_w.half_f64();
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let lid = board.layers[l as usize].id;
    let query_clr = active_clr.max(max_clr);
    let q = Rect::new(pt, pt).expand(Nm(probe_w
        .half_ceil()
        .0
        .saturating_add(query_clr.0)
        .saturating_add(4)));
    pad_trees[l as usize]
        .query_while(q, |pi| {
            let other = &board.pads[pi as usize];
            if other.net == Some(active_net) {
                return ControlFlow::Continue(());
            }
            let req_clr = board.effective_pad_clearance(other, Some(active_net)).0 as f64;
            if other.layers.contains(lid) {
                let d_shape = point_to_pad_distance_nm(pt, other);
                if d_shape < half_p + req_clr {
                    return ControlFlow::Break(());
                }
                if let Some(p_drill) = probe_drill
                    && d_shape < p_drill.half_f64() + min_hole_clr
                {
                    return ControlFlow::Break(());
                }
            }
            if let Some(d_drill) = point_to_pad_drill_distance_nm(pt, other)
                && d_drill < half_p + req_clr.max(min_hole_clr)
            {
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        })
        .is_break()
}

/// Deterministic anchor clearance for stamping/unstamping a pad in `PadObstacleGrid`.
///
/// Under KiCad 10 tier-override precedence (ADR 0019), a local `Pad::clearance` override
/// is independent of the active net's clearance, so it is stamped once at
/// `c.max(board.rules.effective_min_clearance())`. Pads without a local override use the
/// existing default-anchored `max(pad_own_clr, board.rules.clearance)`.
#[inline]
fn pad_anchor_clearance(board: &Board, pad: &Pad, pad_net_clr: Option<Nm>) -> Nm {
    if let Some(c) = pad.clearance {
        c.max(board.rules.effective_min_clearance())
    } else {
        let base_clr = board.rules.clearance;
        pad_net_clr.unwrap_or(base_clr).max(base_clr)
    }
}

/// Exact lazy BVH point-clearance check against fixed netless **Copper Graphics** on layer `l`.
fn is_point_blocked_by_copper_graphic(
    board: &Board,
    cg_trees: &[AabbTree],
    pt: Point,
    l: u8,
    active_net: NetId,
    probe_w: Nm,
    probe_drill: Option<Nm>,
) -> bool {
    let tree = &cg_trees[l as usize];
    if tree.is_empty() {
        return false;
    }
    let req_clr = board.effective_clearance(Some(active_net), None);
    let min_hole_clr = board.rules.effective_min_hole_clearance();
    let query_clr = req_clr.max(min_hole_clr);
    let half_p = probe_w.half_f64();
    let cu_req = half_p + req_clr.0 as f64;
    let hole_req = probe_drill.map_or(0.0, |p_drill| {
        p_drill.half_f64() + min_hole_clr.0.max(0) as f64
    });
    let req = cu_req.max(hole_req);
    let q = Rect::new(pt, pt).expand(Nm(probe_w
        .half_ceil()
        .0
        .saturating_add(query_clr.0)
        .saturating_add(4)));
    tree.query_while(q, |cgi| {
        let cg = &board.copper_graphics[cgi as usize];
        if point_to_copper_graphic_distance_nm(pt, cg) < req {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

/// Deterministic base-rule **Copper Graphic** cell visitor.
fn visit_copper_graphic_base_cells(
    geom: GridGeom,
    board: &Board,
    cg: &CopperGraphic,
    mut f: impl FnMut(usize, bool, bool) -> Result<(), RouteError>,
) -> Result<(), RouteError> {
    let Some(l_idx) = board.layers.iter().position(|layer| layer.id == cg.layer) else {
        return Ok(());
    };
    let Some(bbox) = cg.bbox() else {
        return Ok(());
    };
    let l = l_idx as u8;
    let base_clr = board
        .rules
        .clearance
        .max(board.rules.effective_min_clearance());
    let base_req_t = board.rules.trace_width.half_f64() + base_clr.0 as f64;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let base_req_v = (board.rules.via_diameter.half_f64() + base_clr.0 as f64)
        .max(board.rules.via_drill.half_f64() + min_hole_clr);
    let max_reach = base_req_t.max(base_req_v);
    let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, max_reach);
    for y in y0..=y1 {
        for x in x0..=x1 {
            let pt = geom.cell_point(x, y);
            let d = point_to_copper_graphic_distance_nm(pt, cg);
            let blocks_track = d < base_req_t;
            let blocks_via = d < base_req_v;
            if blocks_track || blocks_via {
                f(geom.idx(x, y, l), blocks_track, blocks_via)?;
            }
        }
    }
    Ok(())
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
    let half_v_drill = board.rules.via_drill.half_f64();
    let clr = pad_clr.0 as f64;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let base_req_t = base_half_t + clr;
    let base_req_v = half_v + clr;
    let via_drill_req_shape = half_v_drill + min_hole_clr;
    let drill_clr = clr.max(min_hole_clr);
    let drill_req_t = base_half_t + drill_clr;
    let drill_req_v = half_v + drill_clr;

    let mut flashed_layers = [0u8; 256];
    let mut unflashed_layers = [0u8; 256];
    let (flashed_count, unflashed_count) = pad_flashed_and_unflashed_layers(
        geom,
        board,
        pad,
        &mut flashed_layers,
        &mut unflashed_layers,
    );
    if flashed_count == 0 && unflashed_count == 0 {
        return Ok(());
    }

    let flashed = &flashed_layers[..flashed_count];
    let unflashed = &unflashed_layers[..unflashed_count];
    let max_req_flashed =
        base_req_v
            .max(base_req_t)
            .max(via_drill_req_shape)
            .max(if pad.drill.is_some() {
                drill_req_v.max(drill_req_t)
            } else {
                0.0
            });
    if !flashed.is_empty() {
        let (x0, x1, y0, y1) = geom.bbox_cell_range(pad_flashed_bbox(pad), max_req_flashed);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d_shape = point_to_pad_distance_nm(pt, pad);
                let mut blocks_track = d_shape < base_req_t;
                let mut blocks_via = d_shape < base_req_v.max(via_drill_req_shape);
                if let Some(d_drill) = point_to_pad_drill_distance_nm(pt, pad) {
                    if d_drill < drill_req_t {
                        blocks_track = true;
                    }
                    if d_drill < drill_req_v {
                        blocks_via = true;
                    }
                }
                if blocks_track || blocks_via {
                    for &l in flashed {
                        let id = geom.idx(x, y, l);
                        f(id, blocks_track, blocks_via)?;
                    }
                }
            }
        }
    }
    if !unflashed.is_empty()
        && let Some(dbb) = pad.drill_bbox()
    {
        let max_req_drill = drill_req_v.max(drill_req_t);
        let (x0, x1, y0, y1) = geom.bbox_cell_range(dbb, max_req_drill);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let pt = geom.cell_point(x, y);
                let d = point_to_pad_drill_distance_nm(pt, pad).unwrap_or(f64::INFINITY);
                let blocks_track = d < drill_req_t;
                let blocks_via = d < drill_req_v;
                if blocks_track || blocks_via {
                    for &l in unflashed {
                        let id = geom.idx(x, y, l);
                        f(id, blocks_track, blocks_via)?;
                    }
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
pub(crate) struct PadObstacleGrid {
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
    /// Per-layer BVHs over fixed netless `board.copper_graphics` (raw copper bboxes).
    copper_graphic_trees: Vec<AabbTree>,
}

impl PadObstacleGrid {
    pub(crate) fn new(geom: GridGeom, board: &Board) -> Result<Self, RouteError> {
        let total = geom.total_cells();
        let mut pads_by_net: Vec<NetPadEntry> = board
            .nets
            .iter()
            .map(|n| NetPadEntry {
                net_id: n.id,
                trace_width: board.effective_trace_width(n.id),
                clearance: board.effective_clearance(Some(n.id), Some(n.id)),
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

        let mut cg_entries_by_layer: Vec<Vec<AabbEntry>> =
            (0..geom.nl as usize).map(|_| Vec::new()).collect();
        for (cgi, cg) in board.copper_graphics.iter().enumerate() {
            if let Some(l_idx) = board.layers.iter().position(|layer| layer.id == cg.layer)
                && let Some(bbox) = cg.bbox()
            {
                cg_entries_by_layer[l_idx].push(AabbEntry {
                    bbox,
                    index: cgi as u32,
                });
            }
        }
        let copper_graphic_trees: Vec<AabbTree> = cg_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();

        let mut grid = Self {
            pad_occ_track: vec![0; total],
            pad_occ_via: vec![0; total],
            pads_by_net,
            temp_override_track: Vec::new(),
            temp_override_via: Vec::new(),
            temp_via_stamps: Vec::new(),
            copper_graphic_trees,
        };

        // Stamp every pad (including unconnected `pad.net == None` and single-pad nets) once at
        // its anchor clearance: local `Pad::clearance` (tier-override, independent of active net)
        // or default-anchored `max(pad_own_clr, board.rules.clearance)`.
        for pad in &board.pads {
            let pad_own_clr = pad
                .net
                .and_then(|nid| grid.net_entry(nid).map(|e| e.clearance));
            let pad_anchor_clr = pad_anchor_clearance(board, pad, pad_own_clr);
            visit_pad_base_cells(geom, board, pad, pad_anchor_clr, |id, bt, bv| {
                if bt {
                    inc_refcount(&mut grid.pad_occ_track, id, "track")?;
                }
                if bv {
                    inc_refcount(&mut grid.pad_occ_via, id, "via")?;
                }
                Ok(())
            })?;
        }

        // Stamp every fixed netless Copper Graphic at default-anchored rules (never unstamped).
        for cg in &board.copper_graphics {
            visit_copper_graphic_base_cells(geom, board, cg, |id, bt, bv| {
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
    pub(crate) fn copper_graphic_trees(&self) -> &[AabbTree] {
        &self.copper_graphic_trees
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
    pub(crate) fn pad_indices(&self, net_id: NetId) -> &[usize] {
        self.net_entry(net_id)
            .map_or(&[], |e| e.pad_indices.as_slice())
    }

    /// Monotonicity-filtered track blocking check against foreign pads.
    ///
    /// - `pad_occ_track[idx] == 0` guarantees clear in `O(1)` for all netclasses.
    /// - Default, wider, and higher-clearance nets that cannot shrink below base-anchored radii
    ///   return `true` in `O(1)` whenever `pad_occ_track[idx] > 0`.
    /// - Narrow or tighter-clearance nets fall back to an exact lazy `pad_trees` BVH point query
    ///   only when `pad_occ_track[idx] > 0` (`0 B/cell` transient memory).
    #[inline]
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn is_track_blocked(
        &self,
        geom: GridGeom,
        board: &Board,
        pad_trees: &[AabbTree],
        max_clr: Nm,
        idx: usize,
        active_net: NetId,
        active_w: Nm,
        active_clr: Nm,
    ) -> bool {
        if self.pad_occ_track[idx] == 0 {
            return false;
        }
        if !can_shrink_track_clearance(
            active_w,
            active_clr,
            board.rules.trace_width,
            board.rules.clearance,
        ) {
            return true;
        }
        let c = geom.cell_of(idx);
        let pt = geom.cell_point(c.x, c.y);
        is_point_blocked_by_foreign_pad(
            board, pad_trees, max_clr, pt, c.l, active_net, active_w, None, active_clr,
        ) || is_point_blocked_by_copper_graphic(
            board,
            &self.copper_graphic_trees,
            pt,
            c.l,
            active_net,
            active_w,
            None,
        )
    }

    /// Monotonicity-filtered via blocking check against foreign pads and same-net via drill halos.
    #[inline]
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn is_via_blocked(
        &self,
        geom: GridGeom,
        board: &Board,
        pad_trees: &[AabbTree],
        max_clr: Nm,
        idx: usize,
        active_net: NetId,
        active_via_d: Nm,
        active_clr: Nm,
    ) -> bool {
        if self.pad_occ_via[idx] == 0 {
            return false;
        }
        let active_via_drill = board.effective_via_drill(active_net);
        if (active_clr >= board.rules.clearance
            && active_via_d >= board.rules.via_diameter
            && active_via_drill >= board.rules.via_drill)
            || self.temp_via_stamps.contains(&idx)
        {
            return true;
        }
        let c = geom.cell_of(idx);
        let pt = geom.cell_point(c.x, c.y);
        is_point_blocked_by_foreign_pad(
            board,
            pad_trees,
            max_clr,
            pt,
            c.l,
            active_net,
            active_via_d,
            Some(active_via_drill),
            active_clr,
        ) || is_point_blocked_by_copper_graphic(
            board,
            &self.copper_graphic_trees,
            pt,
            c.l,
            active_net,
            active_via_d,
            Some(active_via_drill),
        )
    }

    /// Prepare obstacle state for routing `net_id`: unstamp active net's own pads and
    /// apply any positive outer annular rings (`req > base_req`). Rolls back cleanly on error so
    /// grids remain bit-for-bit unchanged.
    pub(crate) fn begin_net(
        &mut self,
        geom: GridGeom,
        board: &Board,
        net_id: NetId,
    ) -> Result<(), RouteError> {
        debug_assert!(self.temp_override_track.is_empty());
        debug_assert!(self.temp_override_via.is_empty());
        debug_assert!(self.temp_via_stamps.is_empty());

        self.unstamp_net_pads(geom, board, net_id);

        if let Err(err) = self.apply_net_overrides(geom, board, net_id) {
            self.end_net(geom, board, net_id);
            return Err(err);
        }
        Ok(())
    }

    /// Unconditionally undo all temporary via halos, override rings, and active-net
    /// unstamping so `pad_occ_track` and `pad_occ_via` return to their exact initial state.
    pub(crate) fn end_net(&mut self, geom: GridGeom, board: &Board, net_id: NetId) {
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
        let net_clr = Some(self.pads_by_net[slot].clearance);
        let pad_count = self.pads_by_net[slot].pad_indices.len();
        for i in 0..pad_count {
            let pad_idx = self.pads_by_net[slot].pad_indices[i];
            let pad = &board.pads[pad_idx];
            let pad_anchor_clr = pad_anchor_clearance(board, pad, net_clr);
            let _ = visit_pad_base_cells(geom, board, pad, pad_anchor_clr, |id, bt, bv| {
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
        let net_clr = Some(self.pads_by_net[slot].clearance);
        let pad_count = self.pads_by_net[slot].pad_indices.len();
        for i in 0..pad_count {
            let pad_idx = self.pads_by_net[slot].pad_indices[i];
            let pad = &board.pads[pad_idx];
            let pad_anchor_clr = pad_anchor_clearance(board, pad, net_clr);
            let _ = visit_pad_base_cells(geom, board, pad, pad_anchor_clr, |id, bt, bv| {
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
    ) -> Result<(), RouteError> {
        let base_trace_w = board.rules.trace_width;
        let base_clr = board.rules.clearance;
        let base_via_d = board.rules.via_diameter;
        let base_via_drill = board.rules.via_drill;
        let (active_trace_w, active_clr) = match self.net_entry(net_id) {
            Some(entry) => (entry.trace_width, entry.clearance),
            None => (base_trace_w, base_clr),
        };
        let active_via_d = board.effective_via_diameter(net_id);
        let active_via_drill = board.effective_via_drill(net_id);

        if !can_expand_any_clearance(active_trace_w, active_clr, base_trace_w, base_clr)
            && active_via_d <= base_via_d
            && active_via_drill <= base_via_drill
        {
            return Ok(());
        }

        let base_half_t = base_trace_w.half_f64();
        let active_half_t = active_trace_w.half_f64();
        let base_half_v = base_via_d.half_f64();
        let active_half_v = active_via_d.half_f64();
        let base_half_v_drill = base_via_drill.half_f64();
        let active_half_v_drill = active_via_drill.half_f64();
        let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
        let base_via_drill_req_shape = base_half_v_drill + min_hole_clr;
        let active_via_drill_req_shape = active_half_v_drill + min_hole_clr;
        let mut flashed_layers = [0u8; 256];
        let mut unflashed_layers = [0u8; 256];

        // Stamp only positive outer annular rings `[base_req_t, override_req_t)` and
        // `[base_req_v, override_req_v)`. Narrower / tighter-clearance shrinking is handled lazily
        // by monotonicity-filtered `pad_trees` BVH queries in `is_track_blocked`/`is_via_blocked`.
        for pad in &board.pads {
            if pad.net == Some(net_id) {
                continue;
            }
            let pad_own_clr = pad
                .net
                .and_then(|nid| self.net_entry(nid).map(|e| e.clearance));
            let pad_anchor_clr = pad_anchor_clearance(board, pad, pad_own_clr);
            let eff_clr = board.effective_pad_clearance(pad, Some(net_id));

            let base_req_t = base_half_t + pad_anchor_clr.0 as f64;
            let override_req_t = active_half_t + eff_clr.0 as f64;
            let base_req_v = (base_half_v + pad_anchor_clr.0 as f64).max(base_via_drill_req_shape);
            let override_req_v = (active_half_v + eff_clr.0 as f64).max(active_via_drill_req_shape);

            let base_drill_req_t = base_half_t + (pad_anchor_clr.0 as f64).max(min_hole_clr);
            let override_drill_req_t = active_half_t + (eff_clr.0 as f64).max(min_hole_clr);
            let base_drill_req_v = base_half_v + (pad_anchor_clr.0 as f64).max(min_hole_clr);
            let override_drill_req_v = active_half_v + (eff_clr.0 as f64).max(min_hole_clr);

            let need_track_ring = override_req_t > base_req_t
                || (pad.drill.is_some() && override_drill_req_t > base_drill_req_t);
            let need_via_ring = override_req_v > base_req_v
                || (pad.drill.is_some() && override_drill_req_v > base_drill_req_v);

            if !need_track_ring && !need_via_ring {
                continue;
            }

            let (flashed_count, unflashed_count) = pad_flashed_and_unflashed_layers(
                geom,
                board,
                pad,
                &mut flashed_layers,
                &mut unflashed_layers,
            );
            if flashed_count == 0 && unflashed_count == 0 {
                continue;
            }

            let max_req = override_req_t
                .max(override_req_v)
                .max(if pad.drill.is_some() {
                    override_drill_req_t.max(override_drill_req_v)
                } else {
                    0.0
                });
            let flashed = &flashed_layers[..flashed_count];
            let unflashed = &unflashed_layers[..unflashed_count];
            if !flashed.is_empty() {
                let (x0, x1, y0, y1) = geom.bbox_cell_range(pad_flashed_bbox(pad), max_req);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = geom.cell_point(x, y);
                        let d_shape = point_to_pad_distance_nm(pt, pad);
                        let d_drill = point_to_pad_drill_distance_nm(pt, pad);
                        let base_t =
                            d_shape < base_req_t || d_drill.is_some_and(|dd| dd < base_drill_req_t);
                        let ov_t = d_shape < override_req_t
                            || d_drill.is_some_and(|dd| dd < override_drill_req_t);
                        let base_v =
                            d_shape < base_req_v || d_drill.is_some_and(|dd| dd < base_drill_req_v);
                        let ov_v = d_shape < override_req_v
                            || d_drill.is_some_and(|dd| dd < override_drill_req_v);
                        let ring_t = need_track_ring && !base_t && ov_t;
                        let ring_v = need_via_ring && !base_v && ov_v;
                        if ring_t || ring_v {
                            for &l in flashed {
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
            if !unflashed.is_empty()
                && let Some(dbb) = pad.drill_bbox()
            {
                let (x0, x1, y0, y1) = geom.bbox_cell_range(dbb, max_req);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = geom.cell_point(x, y);
                        let d = point_to_pad_drill_distance_nm(pt, pad).unwrap_or(f64::INFINITY);
                        let ring_t =
                            need_track_ring && d >= base_drill_req_t && d < override_drill_req_t;
                        let ring_v =
                            need_via_ring && d >= base_drill_req_v && d < override_drill_req_v;
                        if ring_t || ring_v {
                            for &l in unflashed {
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
        }

        // Apply outer annular rings around fixed netless Copper Graphics when active net expands.
        if !board.copper_graphics.is_empty() {
            let cg_base_clr = base_clr.max(board.rules.effective_min_clearance());
            let cg_active_clr = board.effective_clearance(Some(net_id), None);
            let cg_base_req_t = base_half_t + cg_base_clr.0 as f64;
            let cg_ov_req_t = active_half_t + cg_active_clr.0 as f64;
            let cg_base_req_v = (base_half_v + cg_base_clr.0 as f64).max(base_via_drill_req_shape);
            let cg_ov_req_v =
                (active_half_v + cg_active_clr.0 as f64).max(active_via_drill_req_shape);
            let cg_max_req = cg_ov_req_t.max(cg_ov_req_v);
            for cg in &board.copper_graphics {
                let Some(l_idx) = board.layers.iter().position(|layer| layer.id == cg.layer) else {
                    continue;
                };
                let Some(bbox) = cg.bbox() else {
                    continue;
                };
                let l = l_idx as u8;
                let (x0, x1, y0, y1) = geom.bbox_cell_range(bbox, cg_max_req);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let pt = geom.cell_point(x, y);
                        let d = point_to_copper_graphic_distance_nm(pt, cg);
                        let ring_t = d >= cg_base_req_t && d < cg_ov_req_t;
                        let ring_v = d >= cg_base_req_v && d < cg_ov_req_v;
                        if ring_t || ring_v {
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

        Ok(())
    }

    /// Temporarily stamp `+1` into `pad_occ_via` over `halo_via_drill` (excluding `(0, 0)`)
    /// on the newly covered layers in `span.0..=span.1`, recording each stamped cell for rollback.
    pub(crate) fn stamp_temp_via_halo(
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
    pub(crate) fn heap_bytes(&self) -> usize {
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

    #[cfg(test)]
    pub(crate) fn adjust_test_track_occ(&mut self, idx: usize, add: bool) {
        if add {
            self.pad_occ_track[idx] += 1;
        } else {
            self.pad_occ_track[idx] -= 1;
        }
    }
}

impl<'a> GridEngine<'a> {
    pub(crate) fn populate_static_obstacles(
        &mut self,
        base_trace_w: Nm,
        via_d: Nm,
        max_trace_w: Nm,
        max_clr: Nm,
    ) {
        let half_t = base_trace_w.half_f64();
        let half_v = via_d.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        let edge_v = self.board.rules.edge_clearance.0 as f64 + half_v;

        for y in 0..self.geom.ny {
            for x in 0..self.geom.nx {
                let pt = self.cell_point(x, y);

                // Compute signed margin to board outer boundary & cutouts once per (x, y).
                let margin = point_to_board_margin_nm(pt, self.board);
                let mut flags = 0u8;
                if margin < edge_t {
                    flags |= STATIC_TRACK_BLOCKED;
                }
                if margin < edge_v {
                    flags |= STATIC_VIA_BLOCKED;
                }

                if flags != 0 {
                    for l in 0..self.geom.nl {
                        let id = self.idx(x, y, l);
                        self.static_flags[id] |= flags;
                    }
                }
            }
        }

        // Stamp orthogonal & diagonal clearance flags around non-rectangular board outline,
        // cutout edges, and NPTH oval slots.
        let max_ex = self.geom.nx.saturating_sub(1);
        let max_ey = self.geom.ny.saturating_sub(1);
        let edge_boxes = self
            .outline_indexed
            .iter()
            .chain(&self.cutouts_indexed)
            .flat_map(|bpoly| bpoly.polygon().edges().map(|e| e.bbox()))
            .chain(
                self.board
                    .pads
                    .iter()
                    .filter(|p| p.is_npth_oval_slot())
                    .filter_map(Pad::drill_bbox),
            );
        for bbox in edge_boxes {
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(bbox, edge_t);
            for y in y0..=y1 {
                let can_n = y < max_ey;
                for x in x0..=x1 {
                    let can_e = x < max_ex;
                    let p00 = self.cell_point(x, y);
                    let mut eflags = 0u8;
                    if can_e {
                        let p10 = self.cell_point(x + 1, y);
                        if segment_to_board_margin_nm(Segment::new(p00, p10), self.board) < edge_t {
                            eflags |= STATIC_ORTHO_E_BLOCKED;
                        }
                    }
                    if can_n {
                        let p01 = self.cell_point(x, y + 1);
                        if segment_to_board_margin_nm(Segment::new(p00, p01), self.board) < edge_t {
                            eflags |= STATIC_ORTHO_N_BLOCKED;
                        }
                    }
                    if can_e && can_n {
                        let p11 = self.cell_point(x + 1, y + 1);
                        let p10 = self.cell_point(x + 1, y);
                        let p01 = self.cell_point(x, y + 1);
                        if segment_to_board_margin_nm(Segment::new(p00, p11), self.board) < edge_t {
                            eflags |= STATIC_DIAG_SLASH_BLOCKED;
                        }
                        if segment_to_board_margin_nm(Segment::new(p10, p01), self.board) < edge_t {
                            eflags |= STATIC_DIAG_BSLASH_BLOCKED;
                        }
                    }
                    if eflags != 0 {
                        for l in 0..self.geom.nl {
                            let id = self.idx(x, y, l);
                            self.static_flags[id] |= eflags;
                        }
                    }
                }
            }
        }

        // Stamp keepouts only within their bounding box for speed on large boards.
        let mut ko_layers = [0u8; 256];
        for ko in &self.board.keepouts {
            if !(ko.restrictions.tracks || ko.restrictions.vias) {
                continue;
            }
            let mut ko_layer_count = 0usize;
            for l in 0..self.geom.nl {
                if ko.layers.contains(self.board.layers[l as usize].id) {
                    ko_layers[ko_layer_count] = l;
                    ko_layer_count += 1;
                }
            }
            if ko_layer_count == 0 {
                continue;
            }
            let keepout_reach = (if ko.restrictions.vias { half_v } else { 0.0 })
                .max(if ko.restrictions.tracks { half_t } else { 0.0 });
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(ko.rect, keepout_reach);

            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = self.cell_point(x, y);
                    let d = point_to_keepout_distance_nm(pt, ko);
                    let mut flags = 0u8;
                    if ko.restrictions.tracks && d < half_t {
                        flags |= STATIC_TRACK_BLOCKED;
                    }
                    if ko.restrictions.vias && d < half_v {
                        flags |= STATIC_VIA_BLOCKED;
                    }
                    if flags != 0 {
                        for &l in &ko_layers[..ko_layer_count] {
                            let id = self.idx(x, y, l);
                            self.static_flags[id] |= flags;
                        }
                    }
                }
            }
            if ko.restrictions.tracks {
                for y in y0..=y1 {
                    let can_n = y < max_ey;
                    for x in x0..=x1 {
                        let can_e = x < max_ex;
                        let p00 = self.cell_point(x, y);
                        let mut eflags = 0u8;
                        if can_e {
                            let p10 = self.cell_point(x + 1, y);
                            if segment_to_keepout_distance_nm(Segment::new(p00, p10), ko) < half_t {
                                eflags |= STATIC_ORTHO_E_BLOCKED;
                            }
                        }
                        if can_n {
                            let p01 = self.cell_point(x, y + 1);
                            if segment_to_keepout_distance_nm(Segment::new(p00, p01), ko) < half_t {
                                eflags |= STATIC_ORTHO_N_BLOCKED;
                            }
                        }
                        if can_e && can_n {
                            let p11 = self.cell_point(x + 1, y + 1);
                            let p10 = self.cell_point(x + 1, y);
                            let p01 = self.cell_point(x, y + 1);
                            if segment_to_keepout_distance_nm(Segment::new(p00, p11), ko) < half_t {
                                eflags |= STATIC_DIAG_SLASH_BLOCKED;
                            }
                            if segment_to_keepout_distance_nm(Segment::new(p10, p01), ko) < half_t {
                                eflags |= STATIC_DIAG_BSLASH_BLOCKED;
                            }
                        }
                        if eflags != 0 {
                            for &l in &ko_layers[..ko_layer_count] {
                                let id = self.idx(x, y, l);
                                self.static_flags[id] |= eflags;
                            }
                        }
                    }
                }
            }
        }

        // Stamp `PAD_EDGE_NEARBY` within `(max_trace_w / 2 + max_clr) + ceil(pitch / sqrt(2))` of
        // every pad (including unflashed THT barrels using `pad.drill / 2`), gating lazy exact
        // BVH segment queries against `pad_trees` in A*.
        let pad_edge_reach = edge_nearby_reach_nm(max_trace_w, max_clr, self.geom.pitch);
        let mut flashed_layers = [0u8; 256];
        let mut unflashed_layers = [0u8; 256];
        for pad in &self.board.pads {
            let (flashed_count, unflashed_count) = pad_flashed_and_unflashed_layers(
                self.geom,
                self.board,
                pad,
                &mut flashed_layers,
                &mut unflashed_layers,
            );
            let flashed = &flashed_layers[..flashed_count];
            let unflashed = &unflashed_layers[..unflashed_count];
            if !flashed.is_empty() {
                let (x0, x1, y0, y1) = self
                    .geom
                    .bbox_cell_range(pad_flashed_bbox(pad), pad_edge_reach);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        if flashed
                            .iter()
                            .all(|&l| (self.static_flags[self.idx(x, y, l)] & PAD_EDGE_NEARBY) != 0)
                        {
                            continue;
                        }
                        let pt = self.cell_point(x, y);
                        if point_to_pad_flashed_distance_nm(pt, pad) < pad_edge_reach {
                            for &l in flashed {
                                let id = self.idx(x, y, l);
                                self.static_flags[id] |= PAD_EDGE_NEARBY;
                            }
                        }
                    }
                }
            }
            if !unflashed.is_empty()
                && let Some(dbb) = pad.drill_bbox()
            {
                let (x0, x1, y0, y1) = self.geom.bbox_cell_range(dbb, pad_edge_reach);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        if unflashed
                            .iter()
                            .all(|&l| (self.static_flags[self.idx(x, y, l)] & PAD_EDGE_NEARBY) != 0)
                        {
                            continue;
                        }
                        let pt = self.cell_point(x, y);
                        if point_to_pad_drill_distance_nm(pt, pad)
                            .is_some_and(|d| d < pad_edge_reach)
                        {
                            for &l in unflashed {
                                let id = self.idx(x, y, l);
                                self.static_flags[id] |= PAD_EDGE_NEARBY;
                            }
                        }
                    }
                }
            }
        }

        // Stamp `PAD_EDGE_NEARBY` around fixed netless Copper Graphics so A* runs exact
        // segment-to-copper-graphic narrowphase checks on edges passing nearby.
        for cg in &self.board.copper_graphics {
            let Some(l_idx) = self
                .board
                .layers
                .iter()
                .position(|layer| layer.id == cg.layer)
            else {
                continue;
            };
            let Some(bbox) = cg.bbox() else {
                continue;
            };
            let l = l_idx as u8;
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(bbox, pad_edge_reach);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let id = self.idx(x, y, l);
                    if (self.static_flags[id] & PAD_EDGE_NEARBY) != 0 {
                        continue;
                    }
                    let pt = self.cell_point(x, y);
                    if point_to_copper_graphic_distance_nm(pt, cg) < pad_edge_reach {
                        self.static_flags[id] |= PAD_EDGE_NEARBY;
                    }
                }
            }
        }

        // Unconditionally block vias across ALL layers wherever a via drill would violate
        // Drill Overlap or Hole-to-Hole Clearance against any drilled pad's through-board barrel
        // (ignores allow_via_in_pad and pad.layers, while keeping tracks unblocked for same-net pads).
        let via_drill = self.board.rules.via_drill;
        let half_via_drill = via_drill.half_f64();
        let min_hole_to_hole = self.board.rules.effective_min_hole_to_hole().0.max(0) as f64;
        for pad in &self.board.pads {
            let Some(dbb) = pad.drill_bbox() else {
                continue;
            };
            let reach = half_via_drill + min_hole_to_hole;
            let (x0, x1, y0, y1) = self.geom.bbox_cell_range(dbb, reach);

            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = self.cell_point(x, y);
                    if via_drill_to_pad_drill_separation_nm(pt, via_drill, pad)
                        .is_some_and(|(sep, _)| sep < min_hole_to_hole + 1.0)
                    {
                        for l in 0..self.geom.nl {
                            let id = self.idx(x, y, l);
                            self.static_flags[id] |= STATIC_VIA_BLOCKED;
                        }
                    }
                }
            }
        }

        // Permanently block vias overlapping any Surface-Mount Pad (SMD) where via-in-pad is
        // disallowed so unstamping the active net preserves via-in-pad policy rules.
        let smd_via_block = half_v + 1.0;
        let mut layer_indices = [0u8; 256];
        for (pi, pad) in self.board.pads.iter().enumerate() {
            if !pad.is_smd()
                || self
                    .board
                    .allows_via_in_pad(pad, self.exposed_thermal_pads[pi], None)
            {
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
                            self.static_flags[id] |= STATIC_VIA_BLOCKED;
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
