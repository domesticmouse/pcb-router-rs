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
    let q = Rect::new(pt, pt).expand_saturating(Nm(probe_w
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
    let q = Rect::new(pt, pt).expand_saturating(Nm(probe_w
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
mod tests {
    use super::*;
    use crate::grid::build_disk_halo;
    use crate::{GridConfig, GridRouter};
    use pcb_core::{LayerId, LayerSet, PadShape, Point};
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
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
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
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        );

        let mut board = b.build();
        // Even with allow_via_in_pad=true, drilled barrels must still block vias on ALL layers.
        board.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;

        let cfg = GridConfig::default();
        let mut engine = GridEngine::new(&board, &cfg).expect("engine init");
        engine
            .pad_obstacles
            .begin_net(engine.geom, &board, n1)
            .expect("begin_net");
        let n1_w = board.effective_trace_width(n1);
        let n1_clr = board.effective_clearance(Some(n1), Some(n1));

        // Cell at THT_SELF center: static_via_blocked on ALL 4 layers, track unblocked!
        let (sx, sy) = engine.snap_point(Point::mm(4.0, 5.0));
        for l in 0..4u8 {
            let id = engine.idx(sx, sy, l);
            assert!(
                engine.is_static_via_blocked(id),
                "same-net THT drill must block via on layer {l}"
            );
            assert!(
                !engine.is_static_track_blocked(id)
                    && !engine.pad_obstacles.is_track_blocked(
                        engine.geom,
                        &board,
                        &engine.pad_trees,
                        engine.max_clr,
                        id,
                        n1,
                        n1_w,
                        n1_clr,
                    ),
                "same-net THT track must remain unblocked on layer {l}"
            );
        }

        // Cell at THT_FOREIGN center: static_via_blocked on ALL 4 layers including inner L1 & L2!
        let (fx, fy) = engine.snap_point(Point::mm(10.0, 5.0));
        for l in 0..4u8 {
            let id = engine.idx(fx, fy, l);
            assert!(
                engine.is_static_via_blocked(id),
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

        let active_half_t = board.effective_trace_width(net_id).half_f64();
        let half_v = board.effective_via_diameter(net_id).half_f64();
        let active_via_drill = board.effective_via_drill(net_id);
        let edge_t = board.rules.edge_clearance.0 as f64 + active_half_t;
        let edge_v = board.rules.edge_clearance.0 as f64 + half_v;
        let drill_halo = build_disk_halo(active_via_drill.0 as f64, geom.pitch as f64);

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
                        if ko.layers.contains(layer_id)
                            && (ko.restrictions.tracks || ko.restrictions.vias)
                        {
                            let d = point_to_keepout_distance_nm(pt, ko);
                            if ko.restrictions.tracks && d < active_half_t {
                                tb = true;
                            }
                            if ko.restrictions.vias && d < half_v {
                                vb = true;
                            }
                        }
                    }

                    let exposed = board.exposed_thermal_pad_flags();
                    for (pi, pad) in board.pads.iter().enumerate() {
                        if via_drill_to_pad_drill_separation_nm(pt, active_via_drill, pad)
                            .is_some_and(|(sep, _)| sep < 1.0)
                        {
                            vb = true;
                        }
                        let flashed = pad.layers.contains(layer_id);
                        let d = if flashed {
                            let d_shape = point_to_pad_distance_nm(pt, pad);
                            if pad.is_smd()
                                && !board.allows_via_in_pad(pad, exposed[pi], None)
                                && d_shape < half_v + 1.0
                            {
                                vb = true;
                            }
                            if let Some(d_drill) = point_to_pad_drill_distance_nm(pt, pad) {
                                d_shape.min(d_drill)
                            } else {
                                d_shape
                            }
                        } else if let Some(d_drill) = point_to_pad_drill_distance_nm(pt, pad) {
                            d_drill
                        } else {
                            continue;
                        };
                        if pad.net != Some(net_id) {
                            let clr = board.effective_pad_clearance(pad, Some(net_id)).0 as f64;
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
            via_in_pad: if allow_via_in_pad {
                pcb_core::ViaInPadPolicy::AllowAll
            } else {
                pcb_core::ViaInPadPolicy::Disallow
            },
            min_clearance: Some(Nm::from_um(100)),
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
        // Narrow + moderately higher clearance where active_half_t + active_clr (300um) <= base (325um):
        // track never expands (0 track override stamps), via expands!
        let n_neck_mod =
            b.add_net_with_rules("NECK_MOD", Some(Nm::from_um(120)), Some(Nm::from_um(240)));
        // Tighter named netclass clearances (< rules.clearance = 200um, >= min_clearance = 100um):
        let n_tight = b.add_net_with_rules("TIGHT", None, Some(Nm::from_um(100)));
        let n_neck_tight =
            b.add_net_with_rules("NECK_TIGHT", Some(Nm::from_um(120)), Some(Nm::from_um(100)));
        let n_wide_tight =
            b.add_net_with_rules("WIDE_TIGHT", Some(Nm::from_um(500)), Some(Nm::from_um(100)));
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
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.7))),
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
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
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
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );

        // Neckdown + higher-clearance net: SMD on L2.
        b.add_smd_circle_pad(
            "NKH_SMD",
            Point::mm(8.5, 6.5),
            Nm::from_mm(1.0),
            LayerId(2),
            Some(n_neck_high),
        );

        // Tighter-clearance pads (SMD + partial-layer THT) so tight-to-tight track & via checks
        // exercise the lazy BVH path against both flashed shapes and unflashed THT barrels.
        b.add_smd_circle_pad(
            "TIGHT_SMD",
            Point::mm(2.5, 8.2),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_tight),
        );
        b.add_pad(
            "NT_THT_PARTIAL",
            Point::mm(12.0, 8.2),
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_neck_tight),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );

        // Single-pad net with very high clearance (0.60 mm > all active net clearances).
        b.add_smd_circle_pad(
            "SINGLE_HI_PAD",
            Point::mm(11.5, 6.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(n_single_hi),
        );

        // Unconnected SMD pad (`pad.net == None`), unconnected NPTH, and a tracks-blocking keepout
        // so the oracle verifies exact per-net static track clearance for normal, wide, and neckdown nets.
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
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
        );
        b.add_keepout(
            "KO_TRACKS",
            Rect::from_mm(3.6, 4.1, 4.4, 4.9),
            LayerSet::Single(LayerId(0)),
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
            ("neckdown_mod_clr", n_neck_mod),
            ("tight_clr", n_tight),
            ("neckdown_tight_clr", n_neck_tight),
            ("wide_tight_clr", n_wide_tight),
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
                let active_w = board.effective_trace_width(net_id);
                let active_clr = board.effective_clearance(Some(net_id), Some(net_id));
                engine
                    .pad_obstacles
                    .begin_net(engine.geom, &board, net_id)
                    .expect("begin_net");

                // Outer-ring overrides must NEVER double-stamp cells already inside a foreign
                // pad's base disk (kills `base_req_t` and `base_req_v` `+ -> -` mutants).
                if label == "wide_high_clr" {
                    let (ux, uy) = engine.snap_point(Point::mm(7.0, 4.75)); // UNCONN_SMD center
                    let uid = engine.idx(ux, uy, 0);
                    assert_eq!(engine.pad_obstacles.pad_occ_track[uid], snap_track[uid]);
                    assert_eq!(engine.pad_obstacles.pad_occ_via[uid], snap_via[uid]);
                    // `(ux + 3, uy, 0)` is at d = 0.75 - 0.40 = 0.35mm from UNCONN_SMD edge,
                    // inside base via disk [0, 0.50mm) and >= half_v - base_clr (0.10mm).
                    let uid_v = engine.idx(ux + 3, uy, 0);
                    assert!(snap_via[uid_v] > 0);
                    assert_eq!(engine.pad_obstacles.pad_occ_via[uid_v], snap_via[uid_v]);
                }

                let (ref_track, ref_via) =
                    brute_force_obstacle_masks(&board, engine.geom, net_id, &[]);

                for id in 0..total {
                    let c = engine.cell_of(id);
                    let got_track = engine
                        .is_track_cell_statically_blocked(c.x, c.y, c.l, id, active_w)
                        || engine.pad_obstacles.is_track_blocked(
                            engine.geom,
                            &board,
                            &engine.pad_trees,
                            engine.max_clr,
                            id,
                            net_id,
                            active_w,
                            active_clr,
                        );
                    let got_via = engine.is_via_cell_statically_blocked(
                        c.x,
                        c.y,
                        c.l,
                        id,
                        board.effective_via_diameter(net_id),
                        board.effective_via_drill(net_id),
                    ) || engine.pad_obstacles.is_via_blocked(
                        engine.geom,
                        &board,
                        &engine.pad_trees,
                        engine.max_clr,
                        id,
                        net_id,
                        board.effective_via_diameter(net_id),
                        active_clr,
                    );
                    assert_eq!(
                        got_track, ref_track[id],
                        "track mismatch for net '{label}' (allow_via_in_pad={allow_via_in_pad}) at {:?}",
                        c
                    );
                    assert_eq!(
                        got_via, ref_via[id],
                        "via mismatch for net '{label}' (allow_via_in_pad={allow_via_in_pad}) at {:?}",
                        c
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
                for (id, &expected_via) in ref_via_v.iter().enumerate().take(total) {
                    let c = engine.cell_of(id);
                    let got_via = engine.is_via_cell_statically_blocked(
                        c.x,
                        c.y,
                        c.l,
                        id,
                        board.effective_via_diameter(net_id),
                        board.effective_via_drill(net_id),
                    ) || engine.pad_obstacles.is_via_blocked(
                        engine.geom,
                        &board,
                        &engine.pad_trees,
                        engine.max_clr,
                        id,
                        net_id,
                        board.effective_via_diameter(net_id),
                        active_clr,
                    );
                    assert_eq!(
                        got_via,
                        expected_via,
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
            let route = engine
                .route_net(net_id, 400, None)
                .expect("expected Ok route");
            assert!(!route.vias.is_empty(), "expected via placement on {net_id}");
            assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track);
            assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via);
            assert!(engine.pad_obstacles.temp_override_track.is_empty());
            assert!(engine.pad_obstacles.temp_override_via.is_empty());
            assert!(engine.pad_obstacles.temp_via_stamps.is_empty());
        }

        for net_id in [n_err_multi, n_err_neck] {
            let err = engine
                .route_net(net_id, 400, None)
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
            .route_net(n_wide, 400, None)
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
    fn populate_static_obstacles_stamps_exact_track_via_and_diagonal_flags() {
        use pcb_core::{DesignRules, KeepoutRestrictions, LayerId, LayerSet, Polygon};

        let mut b = Board::builder("static_flags", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2), // half_t = 0.1mm
                clearance: Nm::from_mm(0.2),
                via_diameter: Nm::from_mm(0.6), // half_v = 0.3mm
                via_drill: Nm::from_mm(0.3),
                edge_clearance: Nm::from_mm(0.4), // edge_t = 0.5mm, edge_v = 0.7mm
                ..Default::default()
            });
        // Cutout [5.0..6.0, 5.0..6.0] (10..12 in 0.5mm grid)
        b.add_cutout(Polygon::from_rect(Rect::from_mm(5.0, 5.0, 6.0, 6.0)));
        // Tracks-only keepout near corner (3.5, 3.5) inside square (6, 6) = [3.0..3.5, 3.0..3.5]:
        // `/` goes (3.0, 3.0)->(3.5, 3.5) (d=0 < 0.1mm -> SLASH BLOCKED);
        // `\` goes (3.5, 3.0)->(3.0, 3.5) (closest corner (3.36, 3.36) is 0.156mm > 0.1mm -> CLEAR).
        b.add_keepout_with_restrictions(
            "KO_SLASH",
            Rect::from_mm(3.36, 3.36, 3.42, 3.42),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        // Tracks-only keepout near top-left corner (4.0, 3.5) inside square (8, 6) = [4.0..4.5, 3.0..3.5]:
        // `\` goes (4.5, 3.0)->(4.0, 3.5) (d=0 < 0.1mm -> BSLASH BLOCKED);
        // `/` goes (4.0, 3.0)->(4.5, 3.5) (closest corner (4.13, 3.36) is 0.163mm > 0.1mm -> CLEAR);
        // bottom horizontal edge y=3.0 is 0.36mm away (> 0.1mm -> catches `y + 1 -> y * 1`).
        b.add_keepout_with_restrictions(
            "KO_BSLASH",
            Rect::from_mm(4.08, 3.36, 4.13, 3.42),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        // Tracks-only keepout near bottom-right corner (5.5, 3.0) inside square (10, 6) = [5.0..5.5, 3.0..3.5]:
        // `\` goes (5.5, 3.0)->(5.0, 3.5) (d=0 < 0.1mm -> BSLASH BLOCKED);
        // `/` goes (5.0, 3.0)->(5.5, 3.5) (closest corner (5.36, 3.13) is 0.163mm > 0.1mm -> CLEAR);
        // left vertical edge x=5.0 is 0.36mm away (> 0.1mm -> catches `x + 1 -> x * 1`).
        b.add_keepout_with_restrictions(
            "KO_BSLASH_BR",
            Rect::from_mm(5.36, 3.08, 5.42, 3.13),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        // Exact boundary tracks keepout at [8.1..8.5, 2.0..2.5] -> cell (16, 4) = (8.0, 2.0) has d == 0.1mm == half_t (NOT blocked)
        // while cell (17, 4) = (8.5, 2.0) has d == 0 < half_t (BLOCKED)
        b.add_keepout_with_restrictions(
            "KO_TRACK_BOUNDARY",
            Rect::from_mm(8.1, 2.0, 8.5, 2.5),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        // Exact boundary vias-only keepout at [8.3..8.8, 8.0..8.5] -> cell (16, 16) = (8.0, 8.0) has d == 0.3mm == half_v (NOT blocked)
        // while cell (17, 16) = (8.5, 8.0) has d == 0 < half_v (BLOCKED)
        b.add_keepout_with_restrictions(
            "KO_VIA_BOUNDARY",
            Rect::from_mm(8.3, 8.0, 8.8, 8.5),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let engine = GridEngine::new(&board, &cfg).expect("engine");

        // 1. Exact board-edge margin boundary:
        // Cell (1, 10) = (0.5mm, 5.0mm): margin == 0.5mm == edge_t (NOT track blocked), < edge_v = 0.7mm (VIA blocked!)
        assert!(!engine.is_static_track_blocked(engine.idx(1, 10, 0)));
        assert!(engine.is_static_via_blocked(engine.idx(1, 10, 0)));
        // Cell (0, 10) = (0.0mm, 5.0mm): margin == 0 < edge_t (TRACK blocked!)
        assert!(engine.is_static_track_blocked(engine.idx(0, 10, 0)));
        // Cell (2, 10) = (1.0mm, 5.0mm): margin == 1.0mm >= edge_v (neither blocked)
        assert!(!engine.is_static_via_blocked(engine.idx(2, 10, 0)));

        // 2. Cutout directional diagonal flags around [5.0..6.0, 5.0..6.0] (edge_t = 0.5mm):
        // Square (9, 9) = [4.5..5.0, 4.5..5.0]:
        //   `/` goes (4.5, 4.5)->(5.0, 5.0): touches cutout corner (d=0 < 0.5) -> SLASH BLOCKED!
        //   `\` goes (5.0, 4.5)->(4.5, 5.0): midpoint (4.75, 4.75) is 0.353mm from (5.0, 5.0) < 0.5mm -> BSLASH BLOCKED!
        let sq_cut_sw = engine.idx(9, 9, 0);
        assert!(engine.is_static_diag_blocked(sq_cut_sw, true));
        assert!(engine.is_static_diag_blocked(sq_cut_sw, false));
        // Square (9, 8) = [4.5..5.0, 4.0..4.5]:
        //   `/` goes (4.5, 4.0)->(5.0, 4.5): endpoint (5.0, 4.5) is 0.5mm from (5.0, 5.0) == edge_t (CLEAR!)
        let sq_cut_s = engine.idx(9, 8, 0);
        assert!(!engine.is_static_diag_blocked(sq_cut_s, true));
        assert!(!engine.is_static_diag_blocked(sq_cut_s, false));
        // Square (12, 8) = [6.0..6.5, 4.0..4.5]:
        //   `\` goes (6.5, 4.0)->(6.0, 4.5): endpoint (6.0, 4.5) is 0.5mm from (6.0, 5.0) == edge_t (CLEAR!)
        assert!(!engine.is_static_diag_blocked(engine.idx(12, 8, 0), false));

        // 3. Asymmetric keepout diagonal flags:
        let sq_s = engine.idx(6, 6, 0);
        assert!(
            engine.is_static_diag_blocked(sq_s, true),
            "KO_SLASH must block `/` on square (6,6)"
        );
        assert!(
            !engine.is_static_diag_blocked(sq_s, false),
            "KO_SLASH must NOT block `\\` on square (6,6)"
        );
        let sq_b = engine.idx(8, 6, 0);
        assert!(
            !engine.is_static_diag_blocked(sq_b, true),
            "KO_BSLASH must NOT block `/` on square (8,6)"
        );
        assert!(
            engine.is_static_diag_blocked(sq_b, false),
            "KO_BSLASH must block `\\` on square (8,6)"
        );
        let sq_b_br = engine.idx(10, 6, 0);
        assert!(
            !engine.is_static_diag_blocked(sq_b_br, true),
            "KO_BSLASH_BR must NOT block `/` on square (10,6)"
        );
        assert!(
            engine.is_static_diag_blocked(sq_b_br, false),
            "KO_BSLASH_BR must block `\\` on square (10,6)"
        );
        // Layer 1 is unaffected by L0-only keepouts
        assert!(!engine.is_static_diag_blocked(engine.idx(6, 6, 1), true));
        assert!(!engine.is_static_diag_blocked(engine.idx(8, 6, 1), false));
        assert!(!engine.is_static_diag_blocked(engine.idx(10, 6, 1), false));

        // 4. Exact boundary keepouts for tracks (d == half_t), vias (d == half_v), and both diagonals:
        assert!(!engine.is_static_track_blocked(engine.idx(16, 4, 0)));
        assert!(engine.is_static_track_blocked(engine.idx(17, 4, 0)));
        assert!(!engine.is_static_via_blocked(engine.idx(16, 16, 0)));
        assert!(engine.is_static_via_blocked(engine.idx(17, 16, 0)));
        // Square (15, 4) = [7.5..8.0, 2.0..2.5]: both `/` (endpoint (8.0, 2.5)) and `\` (endpoint (8.0, 2.0))
        // sit at exact d == 0.1mm == half_t from KO_TRACK_BOUNDARY [8.1..8.5, 2.0..2.5] -> both CLEAR!
        assert!(!engine.is_static_diag_blocked(engine.idx(15, 4, 0), true));
        assert!(!engine.is_static_diag_blocked(engine.idx(15, 4, 0), false));
    }

    #[test]
    fn pad_obstacle_grid_unflashed_barrel_and_drill_gt_shape_with_overrides() {
        let mut b = Board::builder("unflashed_grid", Rect::from_mm(0.0, 0.0, 12.0, 8.0)).layers(4);
        let n_norm = b.add_net("NORM");
        let n_neck = b.add_net_with_rules("NECK", Some(Nm::from_um(120)), Some(Nm::from_um(400)));
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_um(500)), Some(Nm::from_um(350)));
        let n_obs = b.add_net("OBS");

        // Partial-layer foreign THT pad: flashed on L0 & L3 only, shape=1.4mm, drill=0.8mm.
        b.add_pad(
            "F_PARTIAL",
            Point::mm(4.0, 4.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n_obs),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        );
        // Flashed foreign THT pad with drill (1.0 mm) > shape (0.6 mm).
        b.add_pad(
            "F_DRILL_GT",
            Point::mm(8.0, 4.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.6),
            },
            0,
            LayerSet::All,
            Some(n_obs),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
        );
        // Unconnected layerless NPTH (flashed_count == 0, unflashed_count == 4).
        b.add_pad(
            "NPTH_EMPTY",
            Point::mm(6.0, 6.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.8),
            },
            0,
            LayerSet::Some(vec![]),
            None,
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        );
        let board = b.build();
        let cfg = GridConfig::default();
        let mut engine = GridEngine::new(&board, &cfg).unwrap();

        for net_id in [n_norm, n_neck, n_wide, n_obs] {
            let active_w = board.effective_trace_width(net_id);
            let active_clr = board.effective_clearance(Some(net_id), Some(net_id));
            engine
                .pad_obstacles
                .begin_net(engine.geom, &board, net_id)
                .unwrap();
            let (ref_t, ref_v) = brute_force_obstacle_masks(&board, engine.geom, net_id, &[]);
            for id in 0..engine.geom.total_cells() {
                let c = engine.cell_of(id);
                let got_t = engine.is_track_cell_statically_blocked(c.x, c.y, c.l, id, active_w)
                    || engine.pad_obstacles.is_track_blocked(
                        engine.geom,
                        &board,
                        &engine.pad_trees,
                        engine.max_clr,
                        id,
                        net_id,
                        active_w,
                        active_clr,
                    );
                let got_v = engine.is_via_cell_statically_blocked(
                    c.x,
                    c.y,
                    c.l,
                    id,
                    board.effective_via_diameter(net_id),
                    board.effective_via_drill(net_id),
                ) || engine.pad_obstacles.is_via_blocked(
                    engine.geom,
                    &board,
                    &engine.pad_trees,
                    engine.max_clr,
                    id,
                    net_id,
                    board.effective_via_diameter(net_id),
                    active_clr,
                );
                assert_eq!(got_t, ref_t[id], "track mismatch net={net_id} at {c:?}");
                assert_eq!(got_v, ref_v[id], "via mismatch net={net_id} at {c:?}");
            }
            engine.pad_obstacles.end_net(engine.geom, &board, net_id);
        }
    }

    #[test]
    fn pad_obstacle_grid_exact_boundary_equality_flashed_and_unflashed() {
        // Choose exact pitch=0.25mm-aligned dimensions so grid cells land on exact
        // `d == base_req_t`, `d == base_req_v`, `d == req_t`, and `d == override_req_v`:
        // - base: trace_width=0.20mm (half=0.10), via_diameter=0.70mm (half=0.35), clr=0.15mm
        //   => base_req_t = 0.25mm, base_req_v = 0.50mm
        // - neck_hi: trace_width=0.10mm (half=0.05), clr=0.45mm
        //   => req_t = 0.50mm, override_req_v = 0.80mm — use clr=0.40mm => override_req_v=0.75mm,
        //   and neck_eq: trace_width=0.10mm (half=0.05), clr=0.20mm => req_t=0.25mm
        let mut b = Board::builder("exact_pad_bounds", Rect::from_mm(0.0, 0.0, 10.0, 8.0))
            .layers(4)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                via_diameter: Nm::from_um(700),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_norm = b.add_net("NORM");
        let n_neck_eq =
            b.add_net_with_rules("NECK_EQ", Some(Nm::from_um(100)), Some(Nm::from_um(200)));
        let n_neck_hi =
            b.add_net_with_rules("NECK_HI", Some(Nm::from_um(100)), Some(Nm::from_um(400)));
        let n_obs = b.add_net("OBS");

        // Partial-layer THT at (5.0, 4.0) with shape Circle(1.50mm, r=0.75mm) and drill 1.00mm (r=0.50mm).
        // Flashed L0/L3:
        //   - d == 0.25mm at x = 6.00mm (r=0.75 + 0.25 = 1.00mm) -> exact base_req_t & neck_eq req_t!
        //   - d == 0.50mm at x = 6.25mm (r=0.75 + 0.50 = 1.25mm) -> exact base_req_v!
        // Unflashed L1/L2:
        //   - d == 0.25mm at x = 5.75mm (r=0.50 + 0.25 = 0.75mm) -> exact base_req_t & neck_eq req_t!
        //   - d == 0.50mm at x = 6.00mm (r=0.50 + 0.50 = 1.00mm) -> exact base_req_v!
        //   - d == 0.75mm at x = 6.25mm (r=0.50 + 0.75 = 1.25mm) -> exact neck_hi override_req_v!
        b.add_pad(
            "THT_EXACT",
            Point::mm(5.0, 4.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.50),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n_obs),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.00))),
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_um(250),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).unwrap();

        for net_id in [n_norm, n_neck_eq, n_neck_hi] {
            let active_w = board.effective_trace_width(net_id);
            let active_clr = board.effective_clearance(Some(net_id), Some(net_id));
            engine
                .pad_obstacles
                .begin_net(engine.geom, &board, net_id)
                .unwrap();
            let (ref_t, ref_v) = brute_force_obstacle_masks(&board, engine.geom, net_id, &[]);
            for id in 0..engine.geom.total_cells() {
                let c = engine.cell_of(id);
                let got_t = engine.is_track_cell_statically_blocked(c.x, c.y, c.l, id, active_w)
                    || engine.pad_obstacles.is_track_blocked(
                        engine.geom,
                        &board,
                        &engine.pad_trees,
                        engine.max_clr,
                        id,
                        net_id,
                        active_w,
                        active_clr,
                    );
                let got_v = engine.is_via_cell_statically_blocked(
                    c.x,
                    c.y,
                    c.l,
                    id,
                    board.effective_via_diameter(net_id),
                    board.effective_via_drill(net_id),
                ) || engine.pad_obstacles.is_via_blocked(
                    engine.geom,
                    &board,
                    &engine.pad_trees,
                    engine.max_clr,
                    id,
                    net_id,
                    board.effective_via_diameter(net_id),
                    active_clr,
                );
                assert_eq!(got_t, ref_t[id], "track boundary net={net_id} at {c:?}");
                assert_eq!(got_v, ref_v[id], "via boundary net={net_id} at {c:?}");
            }
            engine.pad_obstacles.end_net(engine.geom, &board, net_id);
        }
    }

    #[test]
    fn populate_static_obstacles_exact_edge_boundaries_and_grid_borders() {
        use pcb_core::{DesignRules, Polygon};

        // 5.0 x 5.0 mm board, 2 layers, pitch = 0.5 mm (nx = 11, ny = 11; max_ex = 10, max_ey = 10).
        // base_w = 0.20mm (half_t = 100k), clearance = 0.20mm (200k), edge_clearance = 0.30mm (300k).
        // edge_t = 400k; pad_edge_reach = 100k + 200k + ceil(500k / sqrt(2)) = 653_554 nm!
        // Non-rectangular outline spanning [0..5, 0..5] with recessed bottom/left steps at 0.60mm
        // across [1.0..4.0] (leaving exact margin == edge_t = 0.40mm on East edge (2,2)->(3,2) at
        // y=1.0 and North edge (2,2)->(2,3) at x=1.0) while touching the top-right corner (5.0, 5.0)!
        let mut b = Board::builder("exact_static_edges", Rect::from_mm(0.0, 0.0, 5.0, 5.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(200),
                edge_clearance: Nm::from_um(300),
                ..Default::default()
            })
            .outline_polygon(Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(0.60, 0.0),
                Point::mm(0.60, 0.60),
                Point::mm(5.0, 0.60),
                Point::mm(5.0, 5.0),
                Point::mm(0.60, 5.0),
                Point::mm(0.60, 0.60),
                Point::mm(0.0, 0.60),
            ]));
        // Keepout touching the top-right border [4.5..5.0, 4.5..5.0] AND another keepout at exact
        // distance == half_t (0.10mm) from East edge (4,5)->(5,5) (y=2.5, keepout y=[2.60..2.80])
        // and North edge (5,4)->(5,5) (x=2.5, keepout x=[2.60..2.80]).
        b.add_keepout(
            "KO_BORDER",
            Rect::from_mm(4.5, 4.5, 5.0, 5.0),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "KO_EXACT_E",
            Rect::from_mm(2.0, 2.60, 2.5, 2.80),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "KO_EXACT_N",
            Rect::from_mm(2.60, 2.0, 2.80, 2.5),
            LayerSet::Single(LayerId(0)),
        );
        // Partial-layer THT pad flashed on L0 only, circle d=0.40mm (r=200k), drill=0.20mm (r=100k):
        // Place center at (3_000_000 - (200_000 + 653_554), 1_500_000) so cell (6, 3, L0) at
        // x=3_000_000 has exact flashed edge dist == pad_edge_reach (653_554 nm)!
        // And place a second THT pad at (3_000_000 - (100_000 + 653_554), 3_500_000) so cell
        // (6, 7, L1) at x=3_000_000 has exact unflashed barrel dist == barrel_reach!
        let n_obs = b.add_net("OBS");
        b.add_pad(
            "P_FLASH_EXACT",
            Point::nm(3_000_000 - 853_554, 1_500_000),
            PadShape::Circle {
                diameter: Nm::from_um(400),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_obs),
            None,
        );
        b.add_pad(
            "P_BARREL_EXACT",
            Point::nm(3_000_000 - 753_554, 3_500_000),
            PadShape::Circle {
                diameter: Nm::from_um(200),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_obs),
            Some(pcb_core::DrillShape::Circle(Nm::from_um(200))),
        );

        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_um(500),
            ..Default::default()
        };
        let eng = GridEngine::new(&board, &cfg).expect("eng");
        let mx = eng.geom.nx - 1;
        let my = eng.geom.ny - 1;

        // 1. Border cells x==max_ex / y==max_ey must never stamp out-of-bounds edges (kills
        //    `can_e`/`can_n` `< -> <=` and `can_e && can_n -> ||` on BOTH outline and keepout!).
        for l in 0..2u8 {
            let corner = eng.idx(mx, my, l);
            assert!(!eng.is_static_ortho_blocked(corner, true));
            assert!(!eng.is_static_ortho_blocked(corner, false));
            assert!(!eng.is_static_diag_blocked(corner, true));
            assert!(!eng.is_static_diag_blocked(corner, false));

            let right_edge = eng.idx(mx, my - 1, l);
            assert!(!eng.is_static_ortho_blocked(right_edge, true));
            assert!(eng.is_static_ortho_blocked(right_edge, false));
            assert!(!eng.is_static_diag_blocked(right_edge, true));
            assert!(!eng.is_static_diag_blocked(right_edge, false));

            let top_edge = eng.idx(mx - 1, my, l);
            assert!(eng.is_static_ortho_blocked(top_edge, true));
            assert!(!eng.is_static_ortho_blocked(top_edge, false));
            assert!(!eng.is_static_diag_blocked(top_edge, true));
            assert!(!eng.is_static_diag_blocked(top_edge, false));
        }

        // 2. Exact `<` vs `<=` on outline margin == edge_t (0.40 mm) and keepout dist == half_t (0.10 mm).
        assert!(!eng.is_static_ortho_blocked(eng.idx(2, 2, 0), true));
        assert!(!eng.is_static_ortho_blocked(eng.idx(2, 2, 0), false));
        assert!(!eng.is_static_ortho_blocked(eng.idx(4, 5, 0), true));
        assert!(!eng.is_static_ortho_blocked(eng.idx(5, 4, 0), false));

        // 3. Exact `<` vs `<=` on PAD_EDGE_NEARBY (flashed L0 & unflashed THT barrel L1).
        assert_eq!(eng.static_flags[eng.idx(6, 3, 0)] & PAD_EDGE_NEARBY, 0);
        assert_ne!(eng.static_flags[eng.idx(5, 3, 0)] & PAD_EDGE_NEARBY, 0);
        assert_eq!(eng.static_flags[eng.idx(6, 7, 1)] & PAD_EDGE_NEARBY, 0);
        assert_ne!(eng.static_flags[eng.idx(5, 7, 1)] & PAD_EDGE_NEARBY, 0);
    }

    #[test]
    fn per_net_via_targets_match_brute_force_oracle_for_oversized_and_tighter_vias() {
        let mut b = Board::builder("per_net_via_oracle", Rect::from_mm(0.0, 0.0, 12.0, 10.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_um(250),
                clearance: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(300),
                min_via_diameter: Some(Nm::from_um(450)),
                min_via_drill: Some(Nm::from_um(200)),
                min_via_annular_ring: Some(Nm::from_um(100)),
                via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
                ..Default::default()
            });
        let n_big = b.add_net("BIG_VIA");
        let n_small = b.add_net("SMALL_VIA");
        let n_obs = b.add_net("OBS");

        b.add_smd_circle_pad(
            "OBS_SMD",
            Point::mm(4.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n_obs),
        );
        b.add_tht_pad(
            "OBS_THT",
            Point::mm(8.0, 5.0),
            Nm::from_mm(1.4),
            Nm::from_mm(0.8),
            Some(n_obs),
        );

        let mut board = b.build();
        board.keepouts.push(pcb_core::Keepout {
            name: "VIA_KO".to_string(),
            rect: Rect::from_mm(5.0, 1.5, 7.0, 3.0),
            polygon: None,
            layers: LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });
        board.nets[0].via_diameter = Some(Nm::from_mm(1.20));
        board.nets[0].via_drill = Some(Nm::from_mm(0.60));
        board.nets[1].via_diameter = Some(Nm::from_mm(0.45));
        board.nets[1].via_drill = Some(Nm::from_mm(0.20));
        assert_eq!(board.validate(), Ok(()));

        let cfg = GridConfig {
            pitch: Nm::from_um(250),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).expect("engine");
        let total = engine.geom.total_cells();

        for net_id in [n_big, n_small] {
            let active_clr = board.effective_clearance(Some(net_id), Some(net_id));
            let active_via_d = board.effective_via_diameter(net_id);
            let active_via_drill = board.effective_via_drill(net_id);
            engine
                .pad_obstacles
                .begin_net(engine.geom, &board, net_id)
                .unwrap();
            let (_ref_t, ref_v) = brute_force_obstacle_masks(&board, engine.geom, net_id, &[]);
            for (id, &exp_v) in ref_v.iter().enumerate().take(total) {
                let c = engine.cell_of(id);
                let got_v = engine.is_via_cell_statically_blocked(
                    c.x,
                    c.y,
                    c.l,
                    id,
                    active_via_d,
                    active_via_drill,
                ) || engine.pad_obstacles.is_via_blocked(
                    engine.geom,
                    &board,
                    &engine.pad_trees,
                    engine.max_clr,
                    id,
                    net_id,
                    active_via_d,
                    active_clr,
                );
                assert_eq!(got_v, exp_v, "via mismatch net={net_id} at {c:?}");
            }
            engine.pad_obstacles.end_net(engine.geom, &board, net_id);
        }
    }

    #[test]
    fn pad_obstacle_grid_local_pad_clearance_matches_oracle_with_zero_netclass_restamp() {
        let mut b = Board::builder("local_clr_grid", Rect::from_mm(0.0, 0.0, 14.0, 10.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.25),
                min_clearance: Some(Nm::from_mm(0.10)),
                min_hole_clearance: Some(Nm::from_mm(0.25)),
                via_diameter: Nm::from_mm(0.60),
                via_drill: Nm::from_mm(0.30),
                ..Default::default()
            });
        let n_def = b.add_net("DEF");
        let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.50)));
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_mm(0.50)), None);
        let n_narrow = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.15)), None);
        let n_tight = b.add_net_with_rules("TIGHT", None, Some(Nm::from_mm(0.12)));

        // Overridden pads only (so we can assert 0 override stamps for HV!).
        b.add_smd_circle_pad(
            "P_TIGHT",
            Point::mm(4.0, 5.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n_def),
        );
        b.add_smd_circle_pad(
            "P_BIG",
            Point::mm(7.0, 5.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            None,
        );
        b.add_tht_pad(
            "P_THT_TIGHT",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.6),
            Some(n_def),
        );
        b.add_pad(
            "P_NPTH_BIG",
            Point::mm(12.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::All,
            None,
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
        );
        let mut board = b.build();
        board.pads[0].clearance = Some(Nm::from_mm(0.12));
        board.pads[1].clearance = Some(Nm::from_mm(0.65));
        board.pads[2].clearance = Some(Nm::from_mm(0.12));
        board.pads[3].clearance = Some(Nm::from_mm(0.65));

        let cfg = GridConfig {
            pitch: Nm::from_um(250),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).expect("engine");
        assert_eq!(engine.max_clr, Nm::from_mm(0.65));
        let snap_track = engine.pad_obstacles.pad_occ_track.clone();
        let snap_via = engine.pad_obstacles.pad_occ_via.clone();
        let total = engine.geom.total_cells();

        for (label, net_id) in [
            ("DEF", n_def),
            ("HV", n_hv),
            ("WIDE", n_wide),
            ("NARROW", n_narrow),
            ("TIGHT", n_tight),
        ] {
            let active_w = board.effective_trace_width(net_id);
            let active_clr = board.effective_clearance(Some(net_id), Some(net_id));
            let active_via_d = board.effective_via_diameter(net_id);
            let active_via_drill = board.effective_via_drill(net_id);

            engine
                .pad_obstacles
                .begin_net(engine.geom, &board, net_id)
                .unwrap();

            // Key ADR 0019 property: HV differs only in clearance (same width & via), so all
            // locally overridden pads must require ZERO temporary override-ring stamps!
            if label == "HV" {
                assert!(
                    engine.pad_obstacles.temp_override_track.is_empty(),
                    "overridden pads must not require track override stamps for clearance-only net"
                );
                assert!(
                    engine.pad_obstacles.temp_override_via.is_empty(),
                    "overridden pads must not require via override stamps for clearance-only net"
                );
            }

            let (ref_t, ref_v) = brute_force_obstacle_masks(&board, engine.geom, net_id, &[]);
            for id in 0..total {
                let c = engine.cell_of(id);
                let got_t = engine.is_track_cell_statically_blocked(c.x, c.y, c.l, id, active_w)
                    || engine.pad_obstacles.is_track_blocked(
                        engine.geom,
                        &board,
                        &engine.pad_trees,
                        engine.max_clr,
                        id,
                        net_id,
                        active_w,
                        active_clr,
                    );
                let got_v = engine.is_via_cell_statically_blocked(
                    c.x,
                    c.y,
                    c.l,
                    id,
                    active_via_d,
                    active_via_drill,
                ) || engine.pad_obstacles.is_via_blocked(
                    engine.geom,
                    &board,
                    &engine.pad_trees,
                    engine.max_clr,
                    id,
                    net_id,
                    active_via_d,
                    active_clr,
                );
                assert_eq!(got_t, ref_t[id], "track mismatch net={label} at {c:?}");
                assert_eq!(got_v, ref_v[id], "via mismatch net={label} at {c:?}");
            }

            engine.pad_obstacles.end_net(engine.geom, &board, net_id);
            assert_eq!(engine.pad_obstacles.pad_occ_track, snap_track);
            assert_eq!(engine.pad_obstacles.pad_occ_via, snap_via);
        }
    }

    #[test]
    fn thermal_pads_only_unblocks_heatsink_pad_while_blocking_regular_smd() {
        let mut b = Board::builder("vip_thermal_grid", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("GND");
        b.add_smd_rect_pad(
            "QFN.EP",
            Point::mm(5.0, 5.0),
            Nm::from_mm(3.0),
            Nm::from_mm(3.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(1.2),
            LayerId::TOP,
            Some(n1),
        );
        let mut board = b.build();
        board.pads[0].property = pcb_core::PadProperty::Heatsink;
        assert_eq!(
            board.rules.via_in_pad,
            pcb_core::ViaInPadPolicy::ThermalPadsOnly
        );

        let cfg = GridConfig::default();
        let engine = GridEngine::new(&board, &cfg).expect("engine init");
        let (tx, ty) = engine.snap_point(Point::mm(5.0, 5.0));
        let (rx, ry) = engine.snap_point(Point::mm(15.0, 5.0));
        assert!(
            !engine.is_static_via_blocked(engine.idx(tx, ty, 0)),
            "Exposed Thermal Pad must allow via-in-pad under ThermalPadsOnly"
        );
        assert!(
            engine.is_static_via_blocked(engine.idx(rx, ry, 0)),
            "Regular SMD pad must block via-in-pad under ThermalPadsOnly"
        );
    }

    #[test]
    fn grid_router_avoids_segment_and_polygon_copper_graphics_cleanly() {
        use pcb_core::{DesignRules, LayerId, Polygon, Router};

        let mut b =
            Board::builder("grid-cg", Rect::from_mm(0.0, 0.0, 24.0, 14.0)).rules(DesignRules {
                trace_width: Nm::from_um(250),
                clearance: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(500),
                min_hole_clearance: Some(Nm::from_um(350)),
                ..DesignRules::default()
            });
        let n1 = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(3.0, 7.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "U2.1",
            Point::mm(21.0, 7.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        // Vertical Segment wall blocking the direct path on F.Cu.
        b.add_copper_graphic_segment(
            LayerId::TOP,
            Point::mm(9.0, 4.0),
            Point::mm(9.0, 10.0),
            Nm::from_um(400),
        );
        // Filled Polygon block on F.Cu further along the direct path.
        b.add_copper_graphic_polygon(
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(14.0, 5.0, 16.0, 9.0)),
        );
        let board = b.build();

        let router = crate::GridRouter::default();
        let out = router
            .route(&board)
            .expect("GridRouter should route around copper graphics");
        assert!(!out.solution.tracks.is_empty());
        let clr = board.rules.clearance.0 as f64;
        let min_hole = board.rules.effective_min_hole_clearance().0 as f64;
        for tr in &out.solution.tracks {
            for cg in &board.copper_graphics {
                if cg.layer == tr.layer {
                    let d =
                        pcb_core::distance::segment_to_copper_graphic_distance_nm(tr.segment(), cg)
                            - tr.width.half_f64();
                    assert!(
                        d + 1.0 >= clr,
                        "routed track violates copper graphic clearance: {d} < {clr}"
                    );
                }
            }
        }
        for v in &out.solution.vias {
            for cg in &board.copper_graphics {
                if v.spans_layer(cg.layer) {
                    let d = point_to_copper_graphic_distance_nm(v.position, cg);
                    assert!(
                        d - v.diameter.half_f64() + 1.0 >= clr,
                        "routed via violates copper graphic clearance"
                    );
                    assert!(
                        d - v.drill.half_f64() + 1.0 >= min_hole,
                        "routed via violates copper graphic hole clearance"
                    );
                }
            }
        }
    }

    #[test]
    fn foreign_pad_and_copper_graphic_exact_point_and_base_cell_boundaries() {
        use pcb_core::{DrillShape, LayerId, LayerSet, PadShape};

        let mut b =
            Board::builder("obs_exact_bounds", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(2);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // Foreign SMD pad on F.Cu at (3.0, 5.0), r = 200um.
        b.add_smd_circle_pad(
            "P_SMD",
            Point::mm(3.0, 5.0),
            Nm::from_um(400),
            LayerId(0),
            Some(n2),
        );
        // Foreign THT pad at (9.0, 5.0): pad r = 300um, drill r = 250um.
        b.add_pad(
            "P_THT",
            Point::mm(9.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_um(600),
            },
            0,
            LayerSet::All,
            Some(n2),
            Some(DrillShape::Circle(Nm::from_um(500))),
        );
        // Copper graphic horizontal zero-width segment along y = 9.0mm on B.Cu (layer 1!).
        b.add_copper_graphic_segment(LayerId(1), Point::mm(2.0, 9.0), Point::mm(10.0, 9.0), Nm(0));

        let mut board = b.build();
        board.rules.trace_width = Nm::from_um(200); // half = 100um
        board.rules.clearance = Nm::from_um(200);
        board.rules.via_diameter = Nm::from_um(600); // half = 300um
        board.rules.via_drill = Nm::from_um(400); // half = 200um
        board.rules.min_hole_clearance = Some(Nm::from_um(800));

        let cfg = GridConfig::default(); // pitch = 0.25mm
        let eng = GridEngine::new(&board, &cfg).expect("engine");
        let geom = eng.geom;

        // 1. is_point_blocked_by_foreign_pad with min_hole_clr:
        // probe_w=500um (half=250um, cu_req=450um), probe_drill=400um (half=200um, hole_req=1000um).
        // Pad center (3.0, 5.0), r=200um -> d_shape = dx - 200um.
        assert!(is_point_blocked_by_foreign_pad(
            &board,
            &eng.pad_trees,
            eng.max_clr,
            Point::mm(4.15, 5.0), // d_shape = 950um < 1000um
            0,
            n1,
            Nm::from_um(500),
            Some(Nm::from_um(400)),
            Nm::from_um(200),
        ));
        assert!(!is_point_blocked_by_foreign_pad(
            &board,
            &eng.pad_trees,
            eng.max_clr,
            Point::mm(4.20, 5.0), // d_shape = 1000um == hole_req -> NOT blocked
            0,
            n1,
            Nm::from_um(500),
            Some(Nm::from_um(400)),
            Nm::from_um(200),
        ));

        // 2. is_point_blocked_by_copper_graphic (track + via hole_req):
        let cg_trees = eng.pad_obstacles.copper_graphic_trees();
        // Track: probe_w=200um (half=100um), req_clr=200um => cu_req = 300um.
        assert!(is_point_blocked_by_copper_graphic(
            &board,
            cg_trees,
            Point::mm(5.0, 9.25), // d = 250um < 300um
            1,
            n1,
            Nm::from_um(200),
            None,
        ));
        assert!(!is_point_blocked_by_copper_graphic(
            &board,
            cg_trees,
            Point::mm(5.0, 9.30), // d = 300um == cu_req -> NOT blocked
            1,
            n1,
            Nm::from_um(200),
            None,
        ));
        // Via: probe_w=500um (cu_req=450um), probe_drill=400um (hole_req=200+800=1000um).
        assert!(is_point_blocked_by_copper_graphic(
            &board,
            cg_trees,
            Point::mm(5.0, 9.75), // d = 750um < 1000um
            1,
            n1,
            Nm::from_um(500),
            Some(Nm::from_um(400)),
        ));
        assert!(!is_point_blocked_by_copper_graphic(
            &board,
            cg_trees,
            Point::mm(5.0, 10.00), // d = 1000um == hole_req -> NOT blocked
            1,
            n1,
            Nm::from_um(500),
            Some(Nm::from_um(400)),
        ));

        // 3. visit_copper_graphic_base_cells:
        // On layer 1 (B.Cu): base_req_t = 100 + 200 = 300um, base_req_v = max(300+200, 200+800) = 1000um.
        let (cx, cy_250) = geom.snap_point(Point::mm(5.0, 9.25)); // d = 250um -> track & via
        let (_, cy_500) = geom.snap_point(Point::mm(5.0, 9.50)); // d = 500um -> via only (NOT track)
        let (_, cy_750) = geom.snap_point(Point::mm(5.0, 9.75)); // d = 750um -> via only (hole_req!)
        let (_, cy_1000) = geom.snap_point(Point::mm(5.0, 10.00)); // d = 1000um == base_req_v -> neither
        assert!(eng.pad_obstacles.pad_occ_track[geom.idx(cx, cy_250, 1)] > 0);
        assert!(eng.pad_obstacles.pad_occ_via[geom.idx(cx, cy_250, 1)] > 0);
        assert_eq!(eng.pad_obstacles.pad_occ_track[geom.idx(cx, cy_500, 1)], 0);
        assert!(eng.pad_obstacles.pad_occ_via[geom.idx(cx, cy_500, 1)] > 0);
        assert!(eng.pad_obstacles.pad_occ_via[geom.idx(cx, cy_750, 1)] > 0);
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cx, cy_1000, 1)], 0);
        // Layer 0 (F.Cu) has NO copper graphic at y=9.25 -> 0! (kills `layer.id == cg.layer` -> `!=`)
        assert_eq!(eng.pad_obstacles.pad_occ_track[geom.idx(cx, cy_250, 0)], 0);

        // Also test visit_copper_graphic_base_cells with min_hole_clr = 0 and exact base_req_t / base_req_v:
        let mut board_no_hole = board.clone();
        board_no_hole.rules.min_hole_clearance = None;
        board_no_hole.rules.clearance = Nm::from_um(400);
        board_no_hole.rules.trace_width = Nm::from_um(200); // base_req_t = 500um exact
        board_no_hole.rules.via_diameter = Nm::from_um(1200); // base_req_v = 600+400 = 1000um exact
        let mut visited_t = std::collections::HashSet::new();
        let mut visited_v = std::collections::HashSet::new();
        visit_copper_graphic_base_cells(
            geom,
            &board_no_hole,
            &board_no_hole.copper_graphics[0],
            |id, bt, bv| {
                if bt {
                    visited_t.insert(id);
                }
                if bv {
                    visited_v.insert(id);
                }
                Ok(())
            },
        )
        .unwrap();
        assert!(visited_t.contains(&geom.idx(cx, cy_250, 1)));
        assert!(!visited_t.contains(&geom.idx(cx, cy_500, 1))); // d == 500um == base_req_t -> false
        assert!(visited_v.contains(&geom.idx(cx, cy_750, 1))); // d == 750um < 1000um -> true
        assert!(!visited_v.contains(&geom.idx(cx, cy_1000, 1))); // d == 1000um == base_req_v -> false

        // 4. visit_pad_base_cells exact boundary on P_THT at (9.0, 5.0):
        // drill r = 250um, pad r = 300um; trace_w/2=100um, clr=200um, min_hole=800um:
        // drill_req_t = 100 + 800 = 900um -> at (10.15, 5.0)?? Use pitch=0.25mm with min_hole=650um:
        let mut board_tht = board.clone();
        board_tht.rules.min_hole_clearance = Some(Nm::from_um(650)); // drill_req_t = 750um, base_req_v = max(500, 200+650=850)
        let mut tht_t = std::collections::HashSet::new();
        let mut tht_v = std::collections::HashSet::new();
        visit_pad_base_cells(
            geom,
            &board_tht,
            &board_tht.pads[1],
            Nm::from_um(200),
            |id, bt, bv| {
                if bt {
                    tht_t.insert(id);
                }
                if bv {
                    tht_v.insert(id);
                }
                Ok(())
            },
        )
        .unwrap();
        // (10.0, 5.0) is 1000um from (9.0, 5.0): d_drill = 750um == drill_req_t (NOT blocked for track!),
        // d_shape = 700um < 850um (blocked for via via via_drill/2 + min_hole_clr!).
        let (tx, ty) = geom.snap_point(Point::mm(10.0, 5.0));
        assert!(!tht_t.contains(&geom.idx(tx, ty, 0)));
        assert!(tht_v.contains(&geom.idx(tx, ty, 0)));
    }

    #[test]
    fn pad_obstacle_grid_is_via_blocked_and_apply_net_overrides_custom_via_and_copper_graphics() {
        use pcb_core::{DrillShape, LayerId, LayerSet, PadShape};

        let mut b =
            Board::builder("obs_overrides_exact", Rect::from_mm(0.0, 0.0, 14.0, 14.0)).layers(2);
        let n_foreign = b.add_net("FOREIGN");
        let n_shrink_v = b.add_net("SHRINK_V");
        let n_shrink_dr = b.add_net("SHRINK_DR");
        let n_expand_v = b.add_net("EXPAND_V");
        let n_expand_dr = b.add_net("EXPAND_DR");
        let n_wide_tight =
            b.add_net_with_rules("WIDE_TIGHT", Some(Nm::from_um(600)), Some(Nm::from_um(100)));
        let n_wide_via_tight = b.add_net_with_rules(
            "WIDE_VIA_TIGHT",
            Some(Nm::from_um(200)),
            Some(Nm::from_um(100)),
        );

        // Foreign SMD pad on F.Cu at (3.0, 5.0), r = 200um.
        b.add_smd_circle_pad(
            "F_SMD",
            Point::mm(3.0, 5.0),
            Nm::from_um(400),
            LayerId(0),
            Some(n_foreign),
        );
        // Foreign THT pad at (9.0, 5.0): pad r = 250um, drill r = 250um.
        b.add_pad(
            "F_THT",
            Point::mm(9.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_um(500),
            },
            0,
            LayerSet::All,
            Some(n_foreign),
            Some(DrillShape::Circle(Nm::from_um(500))),
        );
        // Copper graphic along y = 10.0mm on B.Cu (layer 1).
        b.add_copper_graphic_segment(
            LayerId(1),
            Point::mm(2.0, 10.0),
            Point::mm(12.0, 10.0),
            Nm(0),
        );

        let mut board = b.build();
        board.rules.trace_width = Nm::from_um(200); // half = 100um
        board.rules.clearance = Nm::from_um(300);
        board.rules.min_clearance = Some(Nm::from_um(100));
        board.rules.via_diameter = Nm::from_um(800); // half = 400um
        board.rules.via_drill = Nm::from_um(400); // half = 200um
        board.rules.min_hole_clearance = Some(Nm::from_um(650));
        // Give FOREIGN tighter clearance (100um) so WIDE_TIGHT has eff_clr = 100um < base_clr = 300um!
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_foreign)
            .unwrap()
            .clearance = Some(Nm::from_um(100));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_shrink_v)
            .unwrap()
            .via_diameter = Some(Nm::from_um(400));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_shrink_dr)
            .unwrap()
            .via_drill = Some(Nm::from_um(100));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_expand_v)
            .unwrap()
            .via_diameter = Some(Nm::from_um(1600));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_expand_dr)
            .unwrap()
            .via_drill = Some(Nm::from_um(800));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_wide_tight)
            .unwrap()
            .trace_width = Some(Nm::from_um(700));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == n_wide_via_tight)
            .unwrap()
            .via_diameter = Some(Nm::from_um(1200));

        let cfg = GridConfig::default(); // pitch = 0.25mm
        let mut eng = GridEngine::new(&board, &cfg).expect("engine");
        let geom = eng.geom;

        // 1. is_via_blocked: shrinking active_via_d unblocks cell blocked at base via_d (when min_hole_clr=0):
        let mut b_no_hole = board.clone();
        b_no_hole.rules.min_hole_clearance = None;
        let eng_nh = GridEngine::new(&b_no_hole, &cfg).expect("eng_nh");
        // F_SMD at (3.0, 5.0) r=200um: base_req_v = 400+300 = 700um. Cell (3.75, 5.0) has d_shape = 550um < 700um.
        // For n_shrink_v (via_d=400um, half=200um): req_v = 200+300 = 500um <= 550um -> NOT blocked!
        let (sx, sy) = geom.snap_point(Point::mm(3.75, 5.0));
        assert!(eng_nh.pad_obstacles.pad_occ_via[geom.idx(sx, sy, 0)] > 0);
        assert!(!eng_nh.pad_obstacles.is_via_blocked(
            geom,
            &b_no_hole,
            &eng_nh.pad_trees,
            eng_nh.max_clr,
            geom.idx(sx, sy, 0),
            n_shrink_v,
            Nm::from_um(400),
            Nm::from_um(300),
        ));

        // 2. is_via_blocked: shrinking active_via_drill unblocks cell blocked ONLY by base via_drill + min_hole_clr:
        let mut b_big_hole = board.clone();
        b_big_hole.rules.clearance = Nm::from_um(100);
        b_big_hole.rules.via_diameter = Nm::from_um(600); // half=300, cu_req = 400um
        b_big_hole.rules.via_drill = Nm::from_um(600); // half=300, hole_req = 300+600 = 900um
        b_big_hole
            .nets
            .iter_mut()
            .find(|n| n.id == n_shrink_dr)
            .unwrap()
            .via_drill = Some(Nm::from_um(100)); // hole_req = 650um
        let eng_bh = GridEngine::new(&b_big_hole, &cfg).expect("eng_bh");
        // Cell (4.0, 5.0) has d_shape = 800um (< 900um base, >= 650um shrink_dr).
        let (dx, dy) = geom.snap_point(Point::mm(4.0, 5.0));
        assert!(eng_bh.pad_obstacles.pad_occ_via[geom.idx(dx, dy, 0)] > 0);
        assert!(!eng_bh.pad_obstacles.is_via_blocked(
            geom,
            &b_big_hole,
            &eng_bh.pad_trees,
            eng_bh.max_clr,
            geom.idx(dx, dy, 0),
            n_shrink_dr,
            Nm::from_um(600),
            Nm::from_um(100),
        ));

        // 3. apply_net_overrides:
        // 3a. n_expand_v (ONLY via_d expands from 800um -> 1600um; trace_w, clr, via_drill unchanged):
        // On CG at y=10.0mm (layer 1): base_req_v = max(400+300, 200+600) = 800um, ov_req_v = max(800+300, 800) = 1100um.
        // At y=11.0mm (d=1000um): in [800, 1100) -> stamped! At y=11.25mm (d=1250um) -> NOT stamped!
        let (cgx, cgy_1000) = geom.snap_point(Point::mm(5.0, 11.0));
        let (_, cgy_1250) = geom.snap_point(Point::mm(5.0, 11.25));
        let (_, cgy_750) = geom.snap_point(Point::mm(5.0, 10.75));
        eng.pad_obstacles
            .begin_net(geom, &board, n_expand_v)
            .unwrap();
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1000, 1)], 1);
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1250, 1)], 0);
        // Must NOT double-stamp inner cell y=10.75 (d=750 < 800 base): stays at 1 (from base), not 2!
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_750, 1)], 1);
        // Layer 0 (wrong layer for CG) stays 0!
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1000, 0)], 0);
        eng.pad_obstacles.end_net(geom, &board, n_expand_v);

        // 3b. n_expand_dr (ONLY via_drill expands from 400um -> 800um; trace_w, clr, via_d unchanged):
        // base_via_drill_req_shape = 200+650 = 850um, active_via_drill_req_shape = 400+650 = 1050um.
        // On F_SMD at (3.0, 5.0) r=200um: cell (4.0, 5.0) has d_shape = 800um (< 850 base);
        // cell (4.25, 5.0) has d_shape = 1050um (== 1050); check (4.0, 5.0) with min_hole_clr=600 or
        // check CG at y=11.0 (d=1000um in [850, 1050)): stamped!
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1000, 1)], 0);
        eng.pad_obstacles
            .begin_net(geom, &board, n_expand_dr)
            .unwrap();
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1000, 1)], 1);
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1250, 1)], 0);
        eng.pad_obstacles.end_net(geom, &board, n_expand_dr);

        // 3c. n_wide_tight (active_w=700um half=350um, active_clr=100um vs base_w=200um half=100um, base_clr=300um):
        // Against F_THT (pad_anchor_clr=300um, eff_clr=100um, min_hole_clr=650um):
        // base_req_t = 100+300 = 400um, override_req_t = 350+100 = 450um? Wait: keep active_w=600um (half=300)
        // for need_track_ring drill-only branch AND test exact boundaries with active_w=700um:
        // First: exact boundaries with active_w=700um (base_drill_req_t=750um, override_drill_req_t=1000um):
        let (tx_in, ty) = geom.snap_point(Point::mm(9.75, 5.0)); // d_drill = 500um (< 750um base, >= 400um shape)
        let (tx, _) = geom.snap_point(Point::mm(10.0, 5.0)); // d_drill = 750um == base_drill_req_t!
        let (tx_out, _) = geom.snap_point(Point::mm(10.25, 5.0)); // d_drill = 1000um == override_drill_req_t!
        assert_eq!(eng.pad_obstacles.pad_occ_track[geom.idx(tx_in, ty, 0)], 1);
        assert_eq!(eng.pad_obstacles.pad_occ_track[geom.idx(tx, ty, 0)], 0);
        eng.pad_obstacles
            .begin_net(geom, &board, n_wide_tight)
            .unwrap();
        // Inner cell stays 1 (not double-stamped! kills 690 `+` -> `-` and 732 `<` -> `==`).
        assert_eq!(eng.pad_obstacles.pad_occ_track[geom.idx(tx_in, ty, 0)], 1);
        // Exact lower boundary d_drill == 750um -> stamped (kills 732 `<` -> `<=`).
        assert_eq!(eng.pad_obstacles.pad_occ_track[geom.idx(tx, ty, 0)], 1);
        // Exact upper boundary d_drill == 1000um -> NOT stamped (kills 734 `<` -> `<=`).
        assert_eq!(eng.pad_obstacles.pad_occ_track[geom.idx(tx_out, ty, 0)], 0);
        eng.pad_obstacles.end_net(geom, &board, n_wide_tight);

        // Drill-only need_track_ring (override_req_t = 300+100 = 400 == base_req_t = 400,
        // while override_drill_req_t = 300+650 = 950 > base_drill_req_t = 750):
        let mut b_drill_only = board.clone();
        b_drill_only
            .nets
            .iter_mut()
            .find(|n| n.id == n_wide_tight)
            .unwrap()
            .trace_width = Some(Nm::from_um(600));
        let mut eng_do = GridEngine::new(&b_drill_only, &cfg).expect("eng_do");
        eng_do
            .pad_obstacles
            .begin_net(geom, &b_drill_only, n_wide_tight)
            .unwrap();
        assert_eq!(eng_do.pad_obstacles.pad_occ_track[geom.idx(tx, ty, 0)], 1);
        eng_do
            .pad_obstacles
            .end_net(geom, &b_drill_only, n_wide_tight);

        // 3d. n_wide_via_tight (active_v=1200um half=600um, active_clr=100um vs base_v=800um half=400um, base_clr=300um):
        // Against F_THT: base_req_v = max(400+300, 850)=850, ov_req_v = max(600+100, 850)=850 (NOT > base_req_v!).
        // base_drill_req_v = 400+650=1050um, ov_drill_req_v = 600+650=1250um (> base_drill_req_v!).
        // At (10.25, 5.0): d_drill = 1000um (< 1050 base, >= 850 base_req_v) -> stays 1 (not 2! kills 692 `+` -> `-`).
        // At (10.50, 5.0): d_drill = 1250um? Use min_hole=600 (base_drill_req_v=1000, ov_drill_req_v=1200) for ring cell!
        let (tx_1000, _) = geom.snap_point(Point::mm(10.25, 5.0)); // d_drill = 1000um
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(tx_1000, ty, 0)], 1);
        eng.pad_obstacles
            .begin_net(geom, &board, n_wide_via_tight)
            .unwrap();
        assert_eq!(eng.pad_obstacles.pad_occ_via[geom.idx(tx_1000, ty, 0)], 1);
        eng.pad_obstacles.end_net(geom, &board, n_wide_via_tight);
        let mut b_vdo = board.clone();
        b_vdo.rules.min_hole_clearance = Some(Nm::from_um(600));
        let mut eng_vdo = GridEngine::new(&b_vdo, &cfg).expect("eng_vdo");
        assert_eq!(
            eng_vdo.pad_obstacles.pad_occ_via[geom.idx(tx_1000, ty, 0)],
            0
        );
        eng_vdo
            .pad_obstacles
            .begin_net(geom, &b_vdo, n_wide_via_tight)
            .unwrap();
        assert_eq!(
            eng_vdo.pad_obstacles.pad_occ_via[geom.idx(tx_1000, ty, 0)],
            1
        );
        eng_vdo
            .pad_obstacles
            .end_net(geom, &b_vdo, n_wide_via_tight);

        // 3e. Copper graphic track & via ring exact boundaries with min_hole_clearance = None:
        let mut b_cg = board.clone();
        b_cg.rules.min_hole_clearance = None;
        b_cg.nets[0].trace_width = Some(Nm::from_um(1200));
        b_cg.nets[0].clearance = Some(Nm::from_um(400));
        b_cg.nets[0].via_diameter = Some(Nm::from_um(1700)); // half=850 -> cg_ov_req_v = 1250um exact!
        let mut eng_cg = GridEngine::new(&b_cg, &cfg).expect("eng_cg");
        // base_req_t = 100+300 = 400um; ov_req_t = 600+400 = 1000um.
        // base_req_v = 400+300 = 700um; ov_req_v = 850+400 = 1250um.
        let (_, cgy_250) = geom.snap_point(Point::mm(5.0, 10.25));
        let (_, cgy_500) = geom.snap_point(Point::mm(5.0, 10.50));
        eng_cg
            .pad_obstacles
            .begin_net(geom, &b_cg, n_foreign)
            .unwrap();
        assert_eq!(
            eng_cg.pad_obstacles.pad_occ_track[geom.idx(cgx, cgy_250, 1)],
            1
        );
        assert_eq!(
            eng_cg.pad_obstacles.pad_occ_track[geom.idx(cgx, cgy_500, 1)],
            1
        );
        assert_eq!(
            eng_cg.pad_obstacles.pad_occ_track[geom.idx(cgx, cgy_1000, 1)],
            0
        );
        // Inner via cell d=500um (< 700um base_req_v, > 400-300=100um) stays 1 (not 2! kills 793 `+` -> `-`).
        assert_eq!(
            eng_cg.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_500, 1)],
            1
        );
        assert_eq!(
            eng_cg.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1000, 1)],
            1
        );
        // Exact upper boundary d=1250um == cg_ov_req_v -> NOT stamped (kills 815 `<` -> `<=`).
        assert_eq!(
            eng_cg.pad_obstacles.pad_occ_via[geom.idx(cgx, cgy_1250, 1)],
            0
        );
        eng_cg.pad_obstacles.end_net(geom, &b_cg, n_foreign);
    }

    #[test]
    fn populate_static_obstacles_copper_graphic_edge_nearby_and_drill_smd_boundaries() {
        use pcb_core::{DrillShape, LayerId, LayerSet, PadShape};

        let mut b =
            Board::builder("pop_static_exact", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(2);
        let n1 = b.add_net("N1");
        // Copper graphic on B.Cu (layer 1) positioned at exact `pad_edge_reach` above y = 2.0mm:
        let cfg = GridConfig::default(); // pitch = 0.25mm
        let cg_w = Nm::from_um(200);
        let cg_clr = Nm::from_um(500);
        let exact_reach = edge_nearby_reach_nm(cg_w, cg_clr, cfg.pitch.0) as i64;
        let y_cg = Nm::from_mm(2.0).0 + exact_reach;
        b.add_copper_graphic_segment(
            LayerId(1),
            Point::nm(Nm::from_mm(2.0).0, y_cg),
            Point::nm(Nm::from_mm(10.0).0, y_cg),
            Nm(0),
        );
        // THT pad at (5.0, 7.0), drill r = 250um.
        b.add_pad(
            "THT",
            Point::mm(5.0, 7.0),
            PadShape::Circle {
                diameter: Nm::from_um(600),
            },
            0,
            LayerSet::All,
            Some(n1),
            Some(DrillShape::Circle(Nm::from_um(500))),
        );
        // SMD pad at (9.0, 9.0), r = 250um.
        b.add_smd_circle_pad(
            "SMD",
            Point::mm(9.0, 9.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );

        let mut board = b.build();
        board.rules.trace_width = cg_w;
        board.rules.clearance = cg_clr;
        board.rules.min_hole_clearance = None;
        // Odd via_drill = 300_001 nm (half = 150_000.5 nm), min_hole_to_hole = 349_999 nm:
        // reach = 150_000.5 + 349_999 + 1.0 = 500_000.5 nm!
        // At (5.75, 7.0): dx = 750_000, dbb.max.x = 5.25mm, x - dbb.max.x = 500_000,
        // sep = 500_000 - 150_000.5 = 349_999.5 < 350_000.0 -> STATIC_VIA_BLOCKED = true!
        // Kills `reach` `+ 1.0` -> `- 1.0` / `* 1.0` AND `+ min_hole_to_hole` -> `-`!
        board.rules.via_drill = Nm(300_001);
        board.rules.min_hole_to_hole = Some(Nm(349_999));
        // via_diameter = 499_998 nm (half_v = 249_999 nm, smd_via_block = 250_000.0 nm):
        // At (9.5, 9.0): d_to_smd = 500_000 - 250_000 = 250_000.0 == smd_via_block -> NOT blocked!
        // Kills `point_to_pad_distance_nm < smd_via_block` -> `<=`!
        board.rules.via_diameter = Nm(499_998);

        let eng = GridEngine::new(&board, &cfg).expect("engine");
        let geom = eng.geom;

        // 1. PAD_EDGE_NEARBY on B.Cu (layer 1) near CG, NOT on F.Cu (layer 0), and exact boundary at y = 2.0mm:
        let (cx, cy_exact) = geom.snap_point(Point::mm(5.0, 2.0));
        let (_, cy_in) = geom.snap_point(Point::mm(5.0, 2.25));
        assert_ne!(
            eng.static_flags[geom.idx(cx, cy_in, 1)] & PAD_EDGE_NEARBY,
            0
        );
        assert_eq!(
            eng.static_flags[geom.idx(cx, cy_in, 0)] & PAD_EDGE_NEARBY,
            0
        );
        // Exact boundary: distance == pad_edge_reach -> NOT stamped (kills `<` -> `<=` on line 1145).
        assert_eq!(
            eng.static_flags[geom.idx(cx, cy_exact, 1)] & PAD_EDGE_NEARBY,
            0
        );

        // 2. THT drill hole-to-hole boundary:
        let (tx, ty) = geom.snap_point(Point::mm(5.75, 7.0));
        assert_ne!(
            eng.static_flags[geom.idx(tx, ty, 0)] & STATIC_VIA_BLOCKED,
            0
        );
        // Exact boundary test for `sep < min_hole_to_hole + 1.0` -> `<=`:
        // With even via_drill = 300_000 nm and min_hole_to_hole = 349_999 nm:
        // sep at (5.75, 7.0) = 750_000 - (250_000 + 150_000) = 350_000 == 349_999 + 1.0 -> NOT blocked!
        let mut board_eq = board.clone();
        board_eq.rules.via_drill = Nm(300_000);
        let eng_eq = GridEngine::new(&board_eq, &cfg).expect("eng_eq");
        assert_eq!(
            eng_eq.static_flags[geom.idx(tx, ty, 0)] & STATIC_VIA_BLOCKED,
            0
        );

        // 3. SMD via-in-pad exact boundary at (9.5, 9.0):
        let (sx, sy) = geom.snap_point(Point::mm(9.5, 9.0));
        assert_eq!(
            eng.static_flags[geom.idx(sx, sy, 0)] & STATIC_VIA_BLOCKED,
            0
        );

        // 4. `reach = half_via_drill + min_hole_to_hole` with min_hole_to_hole == 0 and large via_drill:
        // If `+` is mutated to `*`, reach becomes 0.0 and bbox_cell_range misses (6.0, 7.0) (dx=1000um,
        // dbb.max.x=5.25mm, x - dbb.max.x = 750um < half_via_drill = 800um -> sep = -50um < 1.0 -> blocked!).
        let mut board_zero_h2h = board.clone();
        board_zero_h2h.rules.min_hole_to_hole = Some(Nm::ZERO);
        board_zero_h2h.rules.via_drill = Nm::from_um(1600);
        let eng_z = GridEngine::new(&board_zero_h2h, &cfg).expect("eng_z");
        let (zx, _) = geom.snap_point(Point::mm(6.0, 7.0));
        assert_ne!(
            eng_z.static_flags[geom.idx(zx, ty, 0)] & STATIC_VIA_BLOCKED,
            0
        );
    }
}
