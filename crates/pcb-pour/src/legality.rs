//! Unified immutable static legality index and exact DRC-matching via/track checks shared by
//! `fanout.rs`, `stitch.rs`, `recovery.rs`, and `emi.rs`.

use std::mem::size_of;
use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_board_margin_nm, point_to_copper_graphic_distance_nm, point_to_keepout_distance_nm,
    point_to_pad_distance_nm, point_to_pad_drill_distance_nm, point_to_segment_distance_nm,
    segment_to_board_margin_nm, segment_to_copper_graphic_distance_nm,
    segment_to_keepout_distance_nm, segment_to_pad_distance_nm, segment_to_pad_drill_distance_nm,
    segment_to_segment_distance_nm, via_drill_to_pad_drill_separation_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{Board, LayerId, NetId, Nm, Point, Rect, Segment, Track, Via};
use rustc_hash::FxHashMap;

use crate::geom::ceil_half_i64;

/// Extra safety margin (in nm) added to exact DRC checks so floating-point rounding never
/// produces a hairline violation.
pub(crate) const LEGAL_SAFETY_EPS_NM: f64 = 16.0;

/// Minimum append-only tail length before [`DynamicCopperIndex`] considers rebuilding a BVH.
const DYNAMIC_REBUILD_MIN_TAIL: usize = 64;

/// Maximum append-only tail length before [`DynamicCopperIndex`] unconditionally rebuilds a BVH.
const DYNAMIC_REBUILD_MAX_TAIL: usize = 256;

/// Static [`AabbTree`] paired with an amortized-rebuild append-only tail for dynamically
/// inserted copper features.
struct DynamicAabbSet {
    tree: AabbTree,
    indexed_len: usize,
    entries: Vec<AabbEntry>,
}

impl DynamicAabbSet {
    fn new(entries: Vec<AabbEntry>) -> Self {
        let indexed_len = entries.len();
        let tree = AabbTree::build(entries.clone());
        Self {
            tree,
            indexed_len,
            entries,
        }
    }

    fn push(&mut self, entry: AabbEntry) {
        self.entries.push(entry);
        let tail_len = self.entries.len() - self.indexed_len;
        if tail_len >= DYNAMIC_REBUILD_MIN_TAIL
            && (tail_len >= self.indexed_len / 4 || tail_len >= DYNAMIC_REBUILD_MAX_TAIL)
        {
            self.tree = AabbTree::build(self.entries.clone());
            self.indexed_len = self.entries.len();
        }
    }

    fn query_while(
        &self,
        rect: Rect,
        mut visit: impl FnMut(u32) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.tree.query_while(rect, &mut visit)?;
        for entry in &self.entries[self.indexed_len..] {
            if entry.bbox.intersects(rect) {
                visit(entry.index)?;
            }
        }
        ControlFlow::Continue(())
    }

    #[cfg(test)]
    fn stats(&self) -> (usize, usize) {
        (self.indexed_len, self.entries.len() - self.indexed_len)
    }
}

#[inline]
fn track_copper_bbox(track: &Track) -> Rect {
    let half_w = Nm(ceil_half_i64(track.width.0.max(0)));
    Rect::new(track.start, track.end).expand(half_w)
}

#[inline]
fn via_copper_bbox(via: &Via) -> Rect {
    let copper_r = Nm(ceil_half_i64(via.diameter.max(via.drill).0.max(0)));
    Rect::new(via.position, via.position).expand(copper_r)
}

/// Ephemeral spatial index over dynamically placed tracks (per stackup layer) and vias,
/// pairing `pcb_core::spatial::AabbTree` with a bounded amortized-rebuild append tail.
///
/// Constructed per pass in `emi.rs`, `fanout.rs`, Tier 1 `recovery.rs`, and `stitch.rs` so
/// [`StaticLegalityIndex`] remains immutable and `Sync` on `PourContext`.
pub(crate) struct DynamicCopperIndex {
    layer_ids: Vec<LayerId>,
    tracks_by_layer: Vec<DynamicAabbSet>,
    extra_layer_tracks: DynamicAabbSet,
    vias: DynamicAabbSet,
    max_track_half_w: i64,
    max_via_copper_r: i64,
}

impl DynamicCopperIndex {
    /// Build per-layer track BVHs and a via BVH from existing `tracks` and `vias`.
    pub(crate) fn new(board: &Board, tracks: &[Track], vias: &[Via]) -> Self {
        let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
        let mut per_layer_entries: Vec<Vec<AabbEntry>> =
            (0..layer_ids.len()).map(|_| Vec::new()).collect();
        let mut extra_entries: Vec<AabbEntry> = Vec::new();
        let mut max_track_half_w = 0i64;

        for (i, tr) in tracks.iter().enumerate() {
            let half_w = ceil_half_i64(tr.width.0.max(0));
            max_track_half_w = max_track_half_w.max(half_w);
            let entry = AabbEntry {
                bbox: track_copper_bbox(tr),
                index: i as u32,
            };
            if let Some(li) = layer_ids.iter().position(|&id| id == tr.layer) {
                per_layer_entries[li].push(entry);
            } else {
                extra_entries.push(entry);
            }
        }

        let mut via_entries = Vec::with_capacity(vias.len());
        let mut max_via_copper_r = 0i64;
        for (i, v) in vias.iter().enumerate() {
            let copper_r = ceil_half_i64(v.diameter.max(v.drill).0.max(0));
            max_via_copper_r = max_via_copper_r.max(copper_r);
            via_entries.push(AabbEntry {
                bbox: via_copper_bbox(v),
                index: i as u32,
            });
        }

        Self {
            layer_ids,
            tracks_by_layer: per_layer_entries
                .into_iter()
                .map(DynamicAabbSet::new)
                .collect(),
            extra_layer_tracks: DynamicAabbSet::new(extra_entries),
            vias: DynamicAabbSet::new(via_entries),
            max_track_half_w,
            max_via_copper_r,
        }
    }

    /// Record a newly appended track at slice index `track_idx`.
    pub(crate) fn push_track(&mut self, track_idx: usize, track: &Track) {
        let half_w = ceil_half_i64(track.width.0.max(0));
        self.max_track_half_w = self.max_track_half_w.max(half_w);
        let entry = AabbEntry {
            bbox: track_copper_bbox(track),
            index: track_idx as u32,
        };
        if let Some(li) = self.layer_ids.iter().position(|&id| id == track.layer) {
            self.tracks_by_layer[li].push(entry);
        } else {
            self.extra_layer_tracks.push(entry);
        }
    }

    /// Record a newly appended via at slice index `via_idx`.
    pub(crate) fn push_via(&mut self, via_idx: usize, via: &Via) {
        let copper_r = ceil_half_i64(via.diameter.max(via.drill).0.max(0));
        self.max_via_copper_r = self.max_via_copper_r.max(copper_r);
        self.vias.push(AabbEntry {
            bbox: via_copper_bbox(via),
            index: via_idx as u32,
        });
    }

    /// Maximum `ceil(width / 2)` across all indexed tracks.
    #[inline]
    pub(crate) fn max_track_half_w(&self) -> i64 {
        self.max_track_half_w
    }

    /// Maximum `ceil(max(diameter, drill) / 2)` across all indexed vias.
    #[inline]
    pub(crate) fn max_via_copper_r(&self) -> i64 {
        self.max_via_copper_r
    }

    /// Visit track indices on `layer` whose copper bbox intersects `rect`, stopping on `Break`.
    pub(crate) fn query_tracks_on_layer_while(
        &self,
        layer: LayerId,
        rect: Rect,
        visit: impl FnMut(u32) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        if let Some(li) = self.layer_ids.iter().position(|&id| id == layer) {
            self.tracks_by_layer[li].query_while(rect, visit)
        } else {
            self.extra_layer_tracks.query_while(rect, visit)
        }
    }

    /// Visit track indices on any layer whose copper bbox intersects `rect`, stopping on `Break`.
    pub(crate) fn query_all_tracks_while(
        &self,
        rect: Rect,
        mut visit: impl FnMut(u32) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        for bucket in &self.tracks_by_layer {
            bucket.query_while(rect, &mut visit)?;
        }
        self.extra_layer_tracks.query_while(rect, visit)
    }

    /// Visit all track indices on any layer whose copper bbox intersects `rect`.
    pub(crate) fn query_all_tracks(&self, rect: Rect, mut visit: impl FnMut(u32)) {
        let _ = self.query_all_tracks_while(rect, |idx| {
            visit(idx);
            ControlFlow::Continue(())
        });
    }

    /// Visit via indices whose copper bbox intersects `rect`, stopping on `Break`.
    pub(crate) fn query_vias_while(
        &self,
        rect: Rect,
        visit: impl FnMut(u32) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.vias.query_while(rect, visit)
    }

    /// Visit all via indices whose copper bbox intersects `rect`.
    pub(crate) fn query_vias(&self, rect: Rect, mut visit: impl FnMut(u32)) {
        let _ = self.query_vias_while(rect, |idx| {
            visit(idx);
            ControlFlow::Continue(())
        });
    }

    #[cfg(test)]
    fn track_bucket_stats(&self, layer: LayerId) -> Option<(usize, usize)> {
        self.layer_ids
            .iter()
            .position(|&id| id == layer)
            .map(|li| self.tracks_by_layer[li].stats())
    }

    #[cfg(test)]
    fn via_bucket_stats(&self) -> (usize, usize) {
        self.vias.stats()
    }
}

/// Fast net-clearance resolver matching `pcb-drc::spatial::NetIndex`.
pub(crate) struct NetClearanceLookup {
    default_clearance: Nm,
    per_net: FxHashMap<NetId, Nm>,
}

impl NetClearanceLookup {
    pub(crate) fn new(board: &Board) -> Self {
        let base = board.rules.effective_min_clearance();
        let default_clearance = board.rules.clearance.max(base);
        let mut per_net = FxHashMap::with_capacity_and_hasher(board.nets.len(), Default::default());
        for net in &board.nets {
            per_net
                .entry(net.id)
                .or_insert_with(|| net.clearance.unwrap_or(board.rules.clearance).max(base));
        }
        Self {
            default_clearance,
            per_net,
        }
    }

    #[inline]
    pub(crate) fn clearance(&self, net: Option<NetId>) -> Nm {
        net.and_then(|n| self.per_net.get(&n).copied())
            .unwrap_or(self.default_clearance)
    }

    #[inline]
    pub(crate) fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        self.clearance(a).max(self.clearance(b))
    }

    #[inline]
    pub(crate) fn heap_bytes(&self) -> usize {
        self.per_net.capacity() * (size_of::<NetId>() + size_of::<Nm>() + 1)
    }
}

/// Immutable, `Sync` board-static spatial index for pad and keepout DRC legality queries.
///
/// Dynamic copper (`tracks` and `vias`) is passed directly as plain slices so callers require
/// zero mutable rollback state across speculative recovery iterations.
pub(crate) struct StaticLegalityIndex {
    pad_tree: AabbTree,
    ko_tree: AabbTree,
    cg_tree: AabbTree,
    net_clearances: NetClearanceLookup,
    exposed_thermal_pads: Vec<bool>,
    min_hole_clr: i64,
    min_hole_to_hole: i64,
    max_board_clr: i64,
    max_pad_extent: i64,
}

impl StaticLegalityIndex {
    /// Build immutable pad and keepout BVHs and net-clearance lookup tables for `board`.
    pub(crate) fn new(board: &Board) -> Self {
        let pad_entries: Vec<AabbEntry> = board
            .pads
            .iter()
            .enumerate()
            .map(|(i, p)| AabbEntry {
                bbox: p.total_bbox(),
                index: i as u32,
            })
            .collect();
        let pad_tree = AabbTree::build(pad_entries);

        let ko_entries: Vec<AabbEntry> = board
            .keepouts
            .iter()
            .enumerate()
            .map(|(i, ko)| AabbEntry {
                bbox: ko
                    .polygon
                    .as_ref()
                    .and_then(|p| p.bbox())
                    .unwrap_or(ko.rect),
                index: i as u32,
            })
            .collect();
        let ko_tree = AabbTree::build(ko_entries);

        let cg_entries: Vec<AabbEntry> = board
            .copper_graphics
            .iter()
            .enumerate()
            .filter_map(|(i, cg)| {
                cg.bbox().map(|bbox| AabbEntry {
                    bbox,
                    index: i as u32,
                })
            })
            .collect();
        let cg_tree = AabbTree::build(cg_entries);

        let net_clearances = NetClearanceLookup::new(board);
        let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0);
        let min_hole_to_hole = board.rules.effective_min_hole_to_hole().0.max(0);
        let max_board_clr = board
            .nets
            .iter()
            .filter_map(|n| n.clearance)
            .chain(board.pads.iter().filter_map(|p| p.clearance))
            .fold(
                board
                    .rules
                    .clearance
                    .max(board.rules.effective_min_clearance()),
                |a, b| a.max(b),
            )
            .0
            .max(min_hole_clr)
            .max(min_hole_to_hole)
            .max(0);

        let max_pad_extent = board.pads.iter().fold(0i64, |acc, p| {
            let d = p.drill.map_or(0, |dr| dr.max_extent().0.max(0));
            acc.max(p.shape.max_extent().0.max(0)).max(d)
        });

        let exposed_thermal_pads = board.exposed_thermal_pad_flags();

        Self {
            pad_tree,
            ko_tree,
            cg_tree,
            net_clearances,
            exposed_thermal_pads,
            min_hole_clr,
            min_hole_to_hole,
            max_board_clr,
            max_pad_extent,
        }
    }

    #[inline]
    pub(crate) fn is_exposed_thermal_pad(&self, pad_idx: usize) -> bool {
        self.exposed_thermal_pads
            .get(pad_idx)
            .copied()
            .unwrap_or(false)
    }

    #[inline]
    pub(crate) fn pad_tree(&self) -> &AabbTree {
        &self.pad_tree
    }

    #[inline]
    pub(crate) fn ko_tree(&self) -> &AabbTree {
        &self.ko_tree
    }

    #[inline]
    pub(crate) fn cg_tree(&self) -> &AabbTree {
        &self.cg_tree
    }

    #[inline]
    pub(crate) fn net_clearances(&self) -> &NetClearanceLookup {
        &self.net_clearances
    }

    #[inline]
    pub(crate) fn max_board_clr(&self) -> i64 {
        self.max_board_clr
    }

    #[inline]
    pub(crate) fn max_pad_extent(&self) -> i64 {
        self.max_pad_extent
    }

    #[inline]
    pub(crate) fn heap_bytes(&self) -> usize {
        self.pad_tree.heap_bytes()
            + self.ko_tree.heap_bytes()
            + self.cg_tree.heap_bytes()
            + self.net_clearances.heap_bytes()
    }

    #[inline]
    fn is_via_static_legal(
        &self,
        board: &Board,
        net_id: NetId,
        pos: Point,
        copper_r: f64,
        drill_r: f64,
        extra_nm: i64,
    ) -> bool {
        let extra = extra_nm as f64;
        let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;
        let copper_r_i64 = copper_r.ceil() as i64;

        // 1. Board edge & interior cutouts margin.
        let edge_clr = board.rules.edge_clearance.0.max(0).max(extra_nm) as f64;
        let edge_req = edge_clr + copper_r + LEGAL_SAFETY_EPS_NM;
        if point_to_board_margin_nm(pos, board) < edge_req {
            return false;
        }

        // 2. Via keepouts on any spanned layer (Through-Via spans all layers).
        let ko_margin = Nm(copper_r_i64
            .saturating_add(extra_nm)
            .saturating_add(eps_i64));
        let ko_query = Rect::new(pos, pos).expand(ko_margin);
        let ko_req = copper_r + extra + LEGAL_SAFETY_EPS_NM;
        if self
            .ko_tree
            .query_while(ko_query, |ki| {
                let ko = &board.keepouts[ki as usize];
                if ko.restrictions.vias && point_to_keepout_distance_nm(pos, ko) < ko_req {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }

        // 3. Pads (foreign clearances + extra, NPTH drills, same-net THT drill overlap, via-in-pad).
        let pad_margin = Nm(copper_r_i64
            .saturating_add(self.max_board_clr)
            .saturating_add(extra_nm)
            .saturating_add(eps_i64));
        let pad_query = Rect::new(pos, pos).expand(pad_margin);
        let min_hole_clr = self.min_hole_clr as f64;
        let min_hole_to_hole = self.min_hole_to_hole as f64;
        if self
            .pad_tree
            .query_while(pad_query, |pi| {
                let pad = &board.pads[pi as usize];
                if pad.net == Some(net_id) {
                    if let Some((sep, _)) = via_drill_to_pad_drill_separation_nm(
                        pos,
                        board.effective_via_drill(net_id),
                        pad,
                    ) {
                        if sep < min_hole_to_hole + LEGAL_SAFETY_EPS_NM {
                            return ControlFlow::Break(());
                        }
                    } else if !board.allows_via_in_pad(
                        pad,
                        self.is_exposed_thermal_pad(pi as usize),
                        None,
                    ) && point_to_pad_distance_nm(pos, pad)
                        < copper_r + LEGAL_SAFETY_EPS_NM
                    {
                        return ControlFlow::Break(());
                    }
                } else {
                    let clr = board.effective_pad_clearance(pad, Some(net_id)).0 as f64 + extra;
                    let pad_dist = point_to_pad_distance_nm(pos, pad);
                    let cu_req = copper_r + clr + LEGAL_SAFETY_EPS_NM;
                    let hole_req = drill_r + min_hole_clr + extra + LEGAL_SAFETY_EPS_NM;
                    if pad_dist < cu_req.max(hole_req) {
                        return ControlFlow::Break(());
                    }
                    if let Some(drill_dist) = point_to_pad_drill_distance_nm(pos, pad) {
                        if drill_dist
                            < copper_r + clr.max(min_hole_clr + extra) + LEGAL_SAFETY_EPS_NM
                        {
                            return ControlFlow::Break(());
                        }
                        if let Some((sep, _)) = via_drill_to_pad_drill_separation_nm(
                            pos,
                            board.effective_via_drill(net_id),
                            pad,
                        ) && sep < min_hole_to_hole + LEGAL_SAFETY_EPS_NM
                        {
                            return ControlFlow::Break(());
                        }
                    }
                }
                ControlFlow::Continue(())
            })
            .is_break()
        {
            return false;
        }

        // 4. Fixed netless Copper Graphics (all layers spanned by Through-Via).
        if !self.cg_tree.is_empty() {
            let clr = self
                .net_clearances
                .effective_clearance(Some(net_id), None)
                .0 as f64
                + extra;
            let cu_req = copper_r + clr + LEGAL_SAFETY_EPS_NM;
            let hole_req = drill_r + min_hole_clr + extra + LEGAL_SAFETY_EPS_NM;
            let req = cu_req.max(hole_req);
            if self
                .cg_tree
                .query_while(pad_query, |cgi| {
                    let cg = &board.copper_graphics[cgi as usize];
                    if point_to_copper_graphic_distance_nm(pos, cg) < req {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break()
            {
                return false;
            }
        }

        true
    }

    #[inline]
    fn via_conflicts_with_track(
        &self,
        net_id: NetId,
        pos: Point,
        copper_r: f64,
        drill_r: f64,
        extra: f64,
        track: &Track,
    ) -> bool {
        if track.net == net_id {
            return false;
        }
        let clr = self
            .net_clearances
            .effective_clearance(Some(net_id), Some(track.net))
            .0 as f64
            + extra;
        let cu_req = copper_r + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
        let hole_req = drill_r
            + track.width.half_f64()
            + self.min_hole_clr as f64
            + extra
            + LEGAL_SAFETY_EPS_NM;
        point_to_segment_distance_nm(pos, track.segment()) < cu_req.max(hole_req)
    }

    #[inline]
    fn via_conflicts_with_via(
        &self,
        net_id: NetId,
        pos: Point,
        copper_r: f64,
        drill_r: f64,
        extra: f64,
        via: &Via,
    ) -> bool {
        let dist = pos.distance_nm(via.position);
        let min_h2h =
            drill_r + via.drill.half_f64() + self.min_hole_to_hole as f64 + LEGAL_SAFETY_EPS_NM;
        if via.net == net_id {
            dist < min_h2h
        } else {
            let clr = self
                .net_clearances
                .effective_clearance(Some(net_id), Some(via.net))
                .0 as f64
                + extra;
            let other_r = via.diameter.max(via.drill).half_f64();
            let cu_req = copper_r + other_r + clr + LEGAL_SAFETY_EPS_NM;
            let hole_req = (drill_r + other_r).max(copper_r + via.drill.half_f64())
                + self.min_hole_clr as f64
                + extra
                + LEGAL_SAFETY_EPS_NM;
            dist < cu_req.max(hole_req).max(min_h2h)
        }
    }

    /// Exact DRC-matching legality check for placing a full-stackup **Through-Via** of `net_id`
    /// at `pos` with **Routing Target** dimensions (`via_diameter`, `via_drill`), optionally
    /// adding `extra_clearance_nm` (used by EMI stitching; pass `0` for standard stitching,
    /// fanout, and recovery).
    #[cfg(test)]
    pub(crate) fn is_via_legal(
        &self,
        board: &Board,
        net_id: NetId,
        pos: Point,
        tracks: &[Track],
        vias: &[Via],
        extra_clearance_nm: i64,
    ) -> bool {
        let via_r = board.effective_via_diameter(net_id).half_f64();
        let drill_r = board.effective_via_drill(net_id).half_f64();
        let copper_r = via_r.max(drill_r);
        let extra_nm = extra_clearance_nm.max(0);
        let extra = extra_nm as f64;

        if !self.is_via_static_legal(board, net_id, pos, copper_r, drill_r, extra_nm) {
            return false;
        }
        if tracks
            .iter()
            .any(|tr| self.via_conflicts_with_track(net_id, pos, copper_r, drill_r, extra, tr))
        {
            return false;
        }
        !vias
            .iter()
            .any(|v| self.via_conflicts_with_via(net_id, pos, copper_r, drill_r, extra, v))
    }

    /// Spatially indexed equivalent of [`Self::is_via_legal`] querying `dynamic` instead of
    /// linearly scanning `tracks` and `vias`.
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn is_via_legal_indexed(
        &self,
        board: &Board,
        net_id: NetId,
        pos: Point,
        tracks: &[Track],
        vias: &[Via],
        dynamic: &DynamicCopperIndex,
        extra_clearance_nm: i64,
    ) -> bool {
        let via_r = board.effective_via_diameter(net_id).half_f64();
        let drill_r = board.effective_via_drill(net_id).half_f64();
        let copper_r = via_r.max(drill_r);
        let extra_nm = extra_clearance_nm.max(0);
        let extra = extra_nm as f64;

        if !self.is_via_static_legal(board, net_id, pos, copper_r, drill_r, extra_nm) {
            return false;
        }

        let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;
        let copper_r_i64 = copper_r.ceil() as i64;
        let dyn_margin = Nm(copper_r_i64
            .saturating_add(self.max_board_clr)
            .saturating_add(extra_nm)
            .saturating_add(eps_i64));
        let dyn_query = Rect::new(pos, pos).expand(dyn_margin);

        if dynamic
            .query_all_tracks_while(dyn_query, |ti| {
                if self.via_conflicts_with_track(
                    net_id,
                    pos,
                    copper_r,
                    drill_r,
                    extra,
                    &tracks[ti as usize],
                ) {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }

        dynamic
            .query_vias_while(dyn_query, |vi| {
                if self.via_conflicts_with_via(
                    net_id,
                    pos,
                    copper_r,
                    drill_r,
                    extra,
                    &vias[vi as usize],
                ) {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_continue()
    }

    #[inline]
    fn is_track_static_legal(
        &self,
        board: &Board,
        net_id: NetId,
        layer: LayerId,
        seg: Segment,
        seg_bbox: Rect,
        half_w: f64,
    ) -> bool {
        let half_w_i64 = half_w.ceil() as i64;
        let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;

        // 1. Board edge & interior cutouts margin.
        let edge_req = board.rules.edge_clearance.0 as f64 + half_w + LEGAL_SAFETY_EPS_NM;
        if segment_to_board_margin_nm(seg, board) < edge_req {
            return false;
        }

        // 2. Track keepouts on `layer`.
        let ko_margin = Nm(half_w_i64.saturating_add(eps_i64));
        let ko_query = seg_bbox.expand(ko_margin);
        let ko_req = half_w + LEGAL_SAFETY_EPS_NM;
        if self
            .ko_tree
            .query_while(ko_query, |ki| {
                let ko = &board.keepouts[ki as usize];
                if ko.restrictions.tracks
                    && ko.layers.contains(layer)
                    && segment_to_keepout_distance_nm(seg, ko) < ko_req
                {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }

        // 3. Foreign / unconnected / NPTH pads on `layer` (and all-layer drill barrels).
        let pad_margin = Nm(half_w_i64
            .saturating_add(self.max_board_clr)
            .saturating_add(eps_i64));
        let pad_query = seg_bbox.expand(pad_margin);
        if self
            .pad_tree
            .query_while(pad_query, |pi| {
                let pad = &board.pads[pi as usize];
                if pad.net == Some(net_id) {
                    return ControlFlow::Continue(());
                }
                let flashed = pad.layers.contains(layer);
                if !flashed && pad.drill.is_none() {
                    return ControlFlow::Continue(());
                }
                let clr = board.effective_pad_clearance(pad, Some(net_id)).0 as f64;
                if flashed
                    && segment_to_pad_distance_nm(seg, pad) < half_w + clr + LEGAL_SAFETY_EPS_NM
                {
                    return ControlFlow::Break(());
                }
                if let Some(drill_dist) = segment_to_pad_drill_distance_nm(seg, pad) {
                    let drill_clr = clr.max(self.min_hole_clr as f64);
                    let req = half_w + drill_clr + LEGAL_SAFETY_EPS_NM;
                    if drill_dist < req {
                        return ControlFlow::Break(());
                    }
                }
                ControlFlow::Continue(())
            })
            .is_break()
        {
            return false;
        }

        // 4. Fixed netless Copper Graphics on `layer`.
        if !self.cg_tree.is_empty() {
            let clr = self
                .net_clearances
                .effective_clearance(Some(net_id), None)
                .0 as f64;
            let req = half_w + clr + LEGAL_SAFETY_EPS_NM;
            if self
                .cg_tree
                .query_while(pad_query, |cgi| {
                    let cg = &board.copper_graphics[cgi as usize];
                    if cg.layer == layer && segment_to_copper_graphic_distance_nm(seg, cg) < req {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break()
            {
                return false;
            }
        }

        true
    }

    #[inline]
    fn track_conflicts_with_track(
        &self,
        net_id: NetId,
        layer: LayerId,
        seg: Segment,
        half_w: f64,
        track: &Track,
    ) -> bool {
        if track.layer != layer || track.net == net_id {
            return false;
        }
        let clr = self
            .net_clearances
            .effective_clearance(Some(net_id), Some(track.net))
            .0 as f64;
        let req = half_w + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
        segment_to_segment_distance_nm(seg, track.segment()) < req
    }

    #[inline]
    fn track_conflicts_with_via(
        &self,
        net_id: NetId,
        layer: LayerId,
        seg: Segment,
        half_w: f64,
        via: &Via,
    ) -> bool {
        if !via.spans_layer(layer) || via.net == net_id {
            return false;
        }
        let clr = self
            .net_clearances
            .effective_clearance(Some(net_id), Some(via.net))
            .0 as f64;
        let other_r = via.copper_diameter_on(layer).max(via.drill).half_f64();
        let cu_req = half_w + other_r + clr + LEGAL_SAFETY_EPS_NM;
        let hole_req =
            half_w + via.drill.half_f64() + self.min_hole_clr as f64 + LEGAL_SAFETY_EPS_NM;
        point_to_segment_distance_nm(via.position, seg) < cu_req.max(hole_req)
    }

    /// Exact DRC-matching legality check for placing a straight track segment on `layer`.
    #[cfg(test)]
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn is_track_legal(
        &self,
        board: &Board,
        net_id: NetId,
        layer: LayerId,
        start: Point,
        end: Point,
        width: Nm,
        tracks: &[Track],
        vias: &[Via],
    ) -> bool {
        let seg = Segment::new(start, end);
        let seg_bbox = Rect::new(start, end);
        let half_w = width.half_f64();

        if !self.is_track_static_legal(board, net_id, layer, seg, seg_bbox, half_w) {
            return false;
        }
        if tracks
            .iter()
            .any(|tr| self.track_conflicts_with_track(net_id, layer, seg, half_w, tr))
        {
            return false;
        }
        !vias
            .iter()
            .any(|v| self.track_conflicts_with_via(net_id, layer, seg, half_w, v))
    }

    /// Spatially indexed equivalent of [`Self::is_track_legal`] querying only `layer`'s track
    /// BVH + tail and the via BVH + tail in `dynamic`.
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn is_track_legal_indexed(
        &self,
        board: &Board,
        net_id: NetId,
        layer: LayerId,
        start: Point,
        end: Point,
        width: Nm,
        tracks: &[Track],
        vias: &[Via],
        dynamic: &DynamicCopperIndex,
    ) -> bool {
        let seg = Segment::new(start, end);
        let seg_bbox = Rect::new(start, end);
        let half_w = width.half_f64();

        if !self.is_track_static_legal(board, net_id, layer, seg, seg_bbox, half_w) {
            return false;
        }

        let half_w_i64 = half_w.ceil() as i64;
        let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;
        let dyn_margin = Nm(half_w_i64
            .saturating_add(self.max_board_clr)
            .saturating_add(eps_i64));
        let dyn_query = seg_bbox.expand(dyn_margin);

        if dynamic
            .query_tracks_on_layer_while(layer, dyn_query, |ti| {
                if self.track_conflicts_with_track(net_id, layer, seg, half_w, &tracks[ti as usize])
                {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }

        dynamic
            .query_vias_while(dyn_query, |vi| {
                if self.track_conflicts_with_via(net_id, layer, seg, half_w, &vias[vi as usize]) {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_continue()
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Keepout, KeepoutRestrictions, Layer, LayerRole, LayerSet, Pad, PadId, PadShape, Polygon,
    };

    use super::*;

    /// Legacy unindexed linear oracle for `is_via_legal` (exact pre-Milestone-1 logic).
    fn linear_is_via_legal(
        board: &Board,
        net_id: NetId,
        pos: Point,
        tracks: &[Track],
        vias: &[Via],
        extra_clearance_nm: i64,
    ) -> bool {
        let net_clr = NetClearanceLookup::new(board);
        let via_r = board.effective_via_diameter(net_id).half_f64();
        let drill_r = board.effective_via_drill(net_id).half_f64();
        let copper_r = via_r.max(drill_r);
        let extra = extra_clearance_nm.max(0) as f64;

        let edge_clr = board
            .rules
            .edge_clearance
            .0
            .max(0)
            .max(extra_clearance_nm.max(0)) as f64;
        if point_to_board_margin_nm(pos, board) < edge_clr + copper_r + LEGAL_SAFETY_EPS_NM {
            return false;
        }
        for ko in &board.keepouts {
            if ko.restrictions.vias
                && point_to_keepout_distance_nm(pos, ko) < copper_r + extra + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        let exposed_thermal_pads = board.exposed_thermal_pad_flags();
        for (pi, pad) in board.pads.iter().enumerate() {
            if pad.net == Some(net_id) {
                if let Some((sep, _)) = via_drill_to_pad_drill_separation_nm(
                    pos,
                    board.effective_via_drill(net_id),
                    pad,
                ) {
                    if sep < LEGAL_SAFETY_EPS_NM {
                        return false;
                    }
                } else if !board.allows_via_in_pad(pad, exposed_thermal_pads[pi], None)
                    && point_to_pad_distance_nm(pos, pad) < copper_r + LEGAL_SAFETY_EPS_NM
                {
                    return false;
                }
            } else {
                let clr = board.effective_pad_clearance(pad, Some(net_id)).0 as f64 + extra;
                if point_to_pad_distance_nm(pos, pad) < copper_r + clr + LEGAL_SAFETY_EPS_NM {
                    return false;
                }
                if let Some(drill_dist) = point_to_pad_drill_distance_nm(pos, pad)
                    && drill_dist < copper_r + clr + LEGAL_SAFETY_EPS_NM
                {
                    return false;
                }
            }
        }
        for track in tracks {
            if track.net == net_id {
                continue;
            }
            let clr = net_clr.effective_clearance(Some(net_id), Some(track.net)).0 as f64 + extra;
            if point_to_segment_distance_nm(pos, track.segment())
                < copper_r + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for via in vias {
            let dist = pos.distance_nm(via.position);
            if via.net == net_id {
                if dist < drill_r + via.drill.half_f64() + LEGAL_SAFETY_EPS_NM {
                    return false;
                }
            } else {
                let clr = net_clr.effective_clearance(Some(net_id), Some(via.net)).0 as f64 + extra;
                let other_r = via.diameter.max(via.drill).half_f64();
                if dist < copper_r + other_r + clr + LEGAL_SAFETY_EPS_NM {
                    return false;
                }
            }
        }
        true
    }

    /// Legacy unindexed linear oracle for `is_track_legal` (exact pre-Milestone-1 logic).
    #[expect(clippy::too_many_arguments)]
    fn linear_is_track_legal(
        board: &Board,
        net_id: NetId,
        layer: LayerId,
        start: Point,
        end: Point,
        width: Nm,
        tracks: &[Track],
        vias: &[Via],
    ) -> bool {
        let net_clr = NetClearanceLookup::new(board);
        let seg = Segment::new(start, end);
        let half_w = width.half_f64();
        if segment_to_board_margin_nm(seg, board)
            < board.rules.edge_clearance.0 as f64 + half_w + LEGAL_SAFETY_EPS_NM
        {
            return false;
        }
        for ko in &board.keepouts {
            if ko.restrictions.tracks
                && ko.layers.contains(layer)
                && segment_to_keepout_distance_nm(seg, ko) < half_w + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for pad in &board.pads {
            if pad.net == Some(net_id) {
                continue;
            }
            let flashed = pad.layers.contains(layer);
            if !flashed && pad.drill.is_none() {
                continue;
            }
            let clr = board.effective_pad_clearance(pad, Some(net_id)).0 as f64;
            if flashed && segment_to_pad_distance_nm(seg, pad) < half_w + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
            if let Some(drill_dist) = segment_to_pad_drill_distance_nm(seg, pad)
                && drill_dist < half_w + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for track in tracks {
            if track.layer != layer || track.net == net_id {
                continue;
            }
            let clr = net_clr.effective_clearance(Some(net_id), Some(track.net)).0 as f64;
            if segment_to_segment_distance_nm(seg, track.segment())
                < half_w + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for via in vias {
            if !via.spans_layer(layer) || via.net == net_id {
                continue;
            }
            let clr = net_clr.effective_clearance(Some(net_id), Some(via.net)).0 as f64;
            let other_r = via.copper_diameter_on(layer).max(via.drill).half_f64();
            if point_to_segment_distance_nm(via.position, seg)
                < half_w + other_r + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        true
    }

    #[test]
    fn static_legality_index_matches_linear_oracle_across_all_boundaries() {
        let mut b = Board::builder("legality_parity", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let hv = b.add_net("HV");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ];
        board.rules.edge_clearance = Nm(400_000);
        board.rules.clearance = Nm(200_000);
        board.rules.via_diameter = Nm(600_000);
        board.rules.via_drill = Nm(300_000);
        board
            .nets
            .iter_mut()
            .find(|n| n.id == hv)
            .unwrap()
            .clearance = Some(Nm(500_000));

        // Rect keepout (vias + tracks on F.Cu) and polygon keepout (vias only).
        board.keepouts.push(Keepout {
            name: "rect_ko".to_string(),
            rect: Rect::from_mm(3.0, 3.0, 4.5, 4.5),
            polygon: None,
            layers: LayerSet::Single(LayerId(0)),
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: true,
                copper_pours: false,
            },
        });
        board.keepouts.push(Keepout {
            name: "poly_ko".to_string(),
            rect: Rect::from_mm(0.0, 0.0, 0.0, 0.0),
            polygon: Some(Polygon::new(vec![
                Point::mm(6.0, 3.0),
                Point::mm(7.5, 3.0),
                Point::mm(7.0, 4.5),
            ])),
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });

        // Pads: same-net SMD, same-net THT, foreign high-clearance rotated rect, foreign drill-only, NPTH.
        board.pads = vec![
            Pad {
                id: PadId(0),
                name: "GND_SMD".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(10.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(500_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId(0)),
                net: Some(gnd),
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(1),
                name: "GND_THT".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(12.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(900_000),
                },
                rotation_mdeg: 0,
                drill: Some(pcb_core::DrillShape::Circle(Nm(450_000))),
                layers: LayerSet::All,
                net: Some(gnd),
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(2),
                name: "HV_RECT".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(15.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Rect {
                    width: Nm(800_000),
                    height: Nm(400_000),
                },
                rotation_mdeg: 45_000,
                drill: None,
                layers: LayerSet::Single(LayerId(0)),
                net: Some(hv),
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(3),
                name: "SIG_UNFLASHED_THT".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(10.0, 15.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(300_000),
                },
                rotation_mdeg: 0,
                drill: Some(pcb_core::DrillShape::Circle(Nm(1_100_000))),
                layers: LayerSet::Single(LayerId(2)),
                net: Some(sig),
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Pad {
                id: PadId(4),
                name: "NPTH".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(15.0, 15.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(200_000),
                },
                rotation_mdeg: 0,
                drill: Some(pcb_core::DrillShape::Circle(Nm(1_000_000))),
                layers: LayerSet::All,
                net: None,
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ];

        let tracks = vec![
            Track {
                net: gnd,
                layer: LayerId(0),
                start: Point::mm(2.0, 10.0),
                end: Point::mm(5.0, 10.0),
                width: Nm(250_000),
            },
            Track {
                net: hv,
                layer: LayerId(0),
                start: Point::mm(2.0, 14.0),
                end: Point::mm(5.0, 14.0),
                width: Nm(250_000),
            },
            Track {
                net: sig,
                layer: LayerId(2),
                start: Point::mm(2.0, 16.0),
                end: Point::mm(5.0, 16.0),
                width: Nm(250_000),
            },
        ];
        let vias = vec![
            Via {
                net: gnd,
                position: Point::mm(8.0, 8.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: hv,
                position: Point::mm(12.0, 6.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ];

        let index = StaticLegalityIndex::new(&board);
        assert_eq!(index.max_board_clr(), 500_000);
        assert_eq!(index.max_pad_extent(), 1_100_000);
        assert!(index.heap_bytes() > 0);

        // Edge-clearance boundary probes including `extra_clearance_nm > edge_clearance`.
        let edge_probes = [
            // extra == 0: 400_000 + 300_000 + 16 = 700_016
            (Point::nm(700_016, 10_000_000), 0),
            (Point::nm(700_015, 10_000_000), 0),
            // extra == 600_000 (> edge_clearance 400_000): 600_000 + 300_000 + 16 = 900_016
            (Point::nm(900_016, 10_000_000), 600_000),
            (Point::nm(900_015, 10_000_000), 600_000),
            // extra == 150_000 (< edge_clearance 400_000): 400_000 + 300_000 + 16 = 700_016
            (Point::nm(700_016, 10_000_000), 150_000),
            (Point::nm(700_015, 10_000_000), 150_000),
            // negative extra clamps to 0
            (Point::nm(700_016, 10_000_000), -50_000),
        ];
        for (pt, extra) in edge_probes {
            assert_eq!(
                index.is_via_legal(&board, gnd, pt, &tracks, &vias, extra),
                linear_is_via_legal(&board, gnd, pt, &tracks, &vias, extra),
                "via edge mismatch at {pt:?} extra={extra}"
            );
        }

        // Dense grid parity across the full board for extra = 0 and extra = 250_000,
        // across Disallow, ThermalPadsOnly (with explicit Heatsink pad), and AllowAll.
        for policy in [
            pcb_core::ViaInPadPolicy::Disallow,
            pcb_core::ViaInPadPolicy::ThermalPadsOnly,
            pcb_core::ViaInPadPolicy::AllowAll,
        ] {
            board.rules.via_in_pad = policy;
            for extra in [0i64, 250_000] {
                for ix in 0..=20 {
                    for iy in 0..=20 {
                        let p = Point::nm(ix * 1_000_000, iy * 1_000_000);
                        assert_eq!(
                            index.is_via_legal(&board, gnd, p, &tracks, &vias, extra),
                            linear_is_via_legal(&board, gnd, p, &tracks, &vias, extra),
                            "via parity mismatch at {p:?} extra={extra} policy={policy:?}"
                        );
                    }
                }
            }
        }
        board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;

        // Track legality parity across all 3 layers (including edge, keepout, flashed/unflashed pads,
        // and blind vs through vias).
        let segments = [
            // Edge boundary: 400_000 + 100_000 + 16 = 500_016
            (
                Point::nm(500_016, 8_000_000),
                Point::nm(500_016, 12_000_000),
            ),
            (
                Point::nm(500_015, 8_000_000),
                Point::nm(500_015, 12_000_000),
            ),
            // Across rect_ko on F.Cu vs clear on In1/B.Cu
            (Point::mm(2.5, 3.75), Point::mm(5.0, 3.75)),
            // Across poly_ko (vias-only -> legal for tracks)
            (Point::mm(6.0, 3.75), Point::mm(7.5, 3.75)),
            // Near HV_RECT pad (flashed on F.Cu only)
            (Point::mm(14.0, 10.0), Point::mm(16.0, 10.0)),
            // Near SIG_UNFLASHED_THT (drill affects all layers!)
            (Point::mm(9.5, 15.0), Point::mm(10.5, 15.0)),
            // Near NPTH drill
            (Point::mm(14.5, 15.0), Point::mm(15.5, 15.0)),
            // Near HV blind via (spans L0..L1, not L2)
            (Point::mm(11.5, 6.0), Point::mm(12.5, 6.0)),
            // Near HV track on F.Cu and SIG track on B.Cu
            (Point::mm(3.0, 13.5), Point::mm(4.0, 14.5)),
            (Point::mm(3.0, 15.5), Point::mm(4.0, 16.5)),
            // Clearly open area
            (Point::mm(17.5, 2.0), Point::mm(18.5, 2.0)),
        ];
        for layer in [LayerId(0), LayerId(1), LayerId(2)] {
            for (s, e) in segments {
                assert_eq!(
                    index.is_track_legal(&board, gnd, layer, s, e, Nm(200_000), &tracks, &vias),
                    linear_is_track_legal(&board, gnd, layer, s, e, Nm(200_000), &tracks, &vias),
                    "track parity mismatch on {layer:?} {s:?}->{e:?}"
                );
            }
        }
    }

    #[test]
    fn dynamic_copper_index_matches_linear_oracle_across_static_tail_and_rebuilds() {
        let mut b = Board::builder("dyn_parity", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
        let gnd = b.add_net("GND");
        let hv = b.add_net("HV");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ];
        board.rules.edge_clearance = Nm(300_000);
        board.rules.clearance = Nm(200_000);
        board.rules.via_diameter = Nm(600_001); // odd diameter exercises ceil_half_i64
        board.rules.via_drill = Nm(300_001);
        board
            .nets
            .iter_mut()
            .find(|n| n.id == hv)
            .unwrap()
            .clearance = Some(Nm(500_000));

        // Initial static copper (including an odd-width track and an extra-layer track).
        let mut tracks = vec![
            Track {
                net: hv,
                layer: LayerId(0),
                start: Point::mm(4.0, 4.0),
                end: Point::mm(8.0, 4.0),
                width: Nm(250_001),
            },
            Track {
                net: sig,
                layer: LayerId(2),
                start: Point::mm(4.0, 8.0),
                end: Point::mm(8.0, 8.0),
                width: Nm(300_000),
            },
            Track {
                net: sig,
                layer: LayerId(99), // unknown layer exercises extra_layer_tracks fallback
                start: Point::mm(30.0, 30.0),
                end: Point::mm(32.0, 30.0),
                width: Nm(200_000),
            },
        ];
        let mut vias = vec![
            Via {
                net: gnd,
                position: Point::mm(10.0, 10.0),
                diameter: Nm(600_001),
                drill: Nm(300_001),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: hv,
                position: Point::mm(14.0, 10.0),
                diameter: Nm(700_001),
                drill: Nm(350_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ];

        let legality = StaticLegalityIndex::new(&board);
        let mut dynamic = DynamicCopperIndex::new(&board, &tracks, &vias);
        assert_eq!(dynamic.max_track_half_w(), 150_000);
        assert_eq!(dynamic.max_via_copper_r(), 350_001);

        // Append tracks and vias into the tail (below rebuild threshold) AND across the rebuild
        // threshold (64 pushes), checking exact parity with linear oracles at both stages.
        for phase in 0..2 {
            let count = if phase == 0 { 15 } else { 60 };
            for i in 0..count {
                let id = phase * 100 + i;
                let x = 2_000_000 + ((id % 12) as i64) * 3_000_000;
                let y = 12_000_000 + ((id / 12) as i64) * 3_000_000;
                let layer = match id % 3 {
                    0 => LayerId(0),
                    1 => LayerId(1),
                    _ => LayerId(2),
                };
                let net = if id % 4 == 0 {
                    gnd
                } else if id % 2 == 0 {
                    hv
                } else {
                    sig
                };
                let tr = Track {
                    net,
                    layer,
                    start: Point::nm(x, y),
                    end: Point::nm(x + 1_200_000, y + 400_000),
                    width: Nm(250_001 + (id as i64 % 3) * 50_000),
                };
                let ti = tracks.len();
                tracks.push(tr);
                dynamic.push_track(ti, &tracks[ti]);

                let v = Via {
                    net,
                    position: Point::nm(x + 600_000, y + 1_500_000),
                    diameter: Nm(600_001 + (id as i64 % 2) * 200_000),
                    drill: Nm(300_001),
                    start_layer: LayerId(0),
                    end_layer: if id % 5 == 0 { LayerId(1) } else { LayerId(2) },
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                };
                let vi = vias.len();
                vias.push(v);
                dynamic.push_via(vi, &vias[vi]);
            }

            if phase == 0 {
                // 2 initial vias + 15 appended -> still in append tail, no rebuild yet.
                assert_eq!(dynamic.via_bucket_stats(), (2, 15));
            } else {
                // 2 initial vias + 75 appended -> passed 64-item rebuild threshold!
                let (indexed, tail) = dynamic.via_bucket_stats();
                assert!(
                    indexed >= 66 && tail < 64,
                    "expected via BVH rebuild: ({indexed}, {tail})"
                );
            }

            // Dense via parity grid (including extra clearance = 0 and 350_000).
            for extra in [0i64, 350_000] {
                for ix in 0..=20 {
                    for iy in 0..=20 {
                        let p = Point::nm(ix * 2_000_000, iy * 2_000_000);
                        assert_eq!(
                            legality.is_via_legal_indexed(
                                &board, gnd, p, &tracks, &vias, &dynamic, extra
                            ),
                            linear_is_via_legal(&board, gnd, p, &tracks, &vias, extra),
                            "indexed via parity mismatch at {p:?} extra={extra} phase={phase}"
                        );
                    }
                }
            }

            // Exact track boundary parity across all 3 stackup layers + unknown layer.
            for layer in [LayerId(0), LayerId(1), LayerId(2), LayerId(99)] {
                for ix in 0..=15 {
                    for iy in 0..=15 {
                        let s = Point::nm(ix * 2_500_000, iy * 2_500_000);
                        let e = Point::nm(ix * 2_500_000 + 1_500_000, iy * 2_500_000 + 500_000);
                        assert_eq!(
                            legality.is_track_legal_indexed(
                                &board,
                                gnd,
                                layer,
                                s,
                                e,
                                Nm(250_001),
                                &tracks,
                                &vias,
                                &dynamic
                            ),
                            linear_is_track_legal(
                                &board,
                                gnd,
                                layer,
                                s,
                                e,
                                Nm(250_001),
                                &tracks,
                                &vias
                            ),
                            "indexed track parity mismatch on {layer:?} {s:?}->{e:?} phase={phase}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn dynamic_copper_index_enforces_exact_amortized_rebuild_thresholds() {
        let mut b = Board::builder("dyn_thresh", Rect::from_mm(0.0, 0.0, 100.0, 100.0));
        let gnd = b.add_net("GND");
        let board = b.build();

        let mk_via = |i: usize| Via {
            net: gnd,
            position: Point::nm((i as i64) * 100_000, 1_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let mk_track = |i: usize| Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::nm((i as i64) * 100_000, 2_000_000),
            end: Point::nm((i as i64) * 100_000 + 50_000, 2_000_000),
            width: Nm(200_000),
        };

        // 1. Empty initial index: rebuild triggers at exact tail_len == 64 (not 63).
        let mut dyn_empty = DynamicCopperIndex::new(&board, &[], &[]);
        for i in 0..63 {
            dyn_empty.push_via(i, &mk_via(i));
            dyn_empty.push_track(i, &mk_track(i));
        }
        assert_eq!(dyn_empty.via_bucket_stats(), (0, 63));
        assert_eq!(dyn_empty.track_bucket_stats(LayerId::TOP), Some((0, 63)));
        dyn_empty.push_via(63, &mk_via(63));
        dyn_empty.push_track(63, &mk_track(63));
        assert_eq!(dyn_empty.via_bucket_stats(), (64, 0));
        assert_eq!(dyn_empty.track_bucket_stats(LayerId::TOP), Some((64, 0)));

        // 2. Medium initial index (400 items -> indexed_len / 4 == 100): rebuild at 100 (not 99).
        let base_400: Vec<Via> = (0..400).map(mk_via).collect();
        let mut dyn_400 = DynamicCopperIndex::new(&board, &[], &base_400);
        assert_eq!(dyn_400.via_bucket_stats(), (400, 0));
        for i in 0..99 {
            dyn_400.push_via(400 + i, &mk_via(400 + i));
        }
        assert_eq!(dyn_400.via_bucket_stats(), (400, 99));
        dyn_400.push_via(499, &mk_via(499));
        assert_eq!(dyn_400.via_bucket_stats(), (500, 0));

        // 3. Large initial index (1200 items -> indexed_len / 4 == 300 > 256): rebuild at 256 (not 255).
        let base_1200: Vec<Via> = (0..1200).map(mk_via).collect();
        let mut dyn_1200 = DynamicCopperIndex::new(&board, &[], &base_1200);
        for i in 0..255 {
            dyn_1200.push_via(1200 + i, &mk_via(1200 + i));
        }
        assert_eq!(dyn_1200.via_bucket_stats(), (1200, 255));
        dyn_1200.push_via(1455, &mk_via(1455));
        assert_eq!(dyn_1200.via_bucket_stats(), (1456, 0));
    }

    #[test]
    fn static_legality_honors_tightened_and_enlarged_local_pad_clearance() {
        let mut b = Board::builder("legality_local_clr", Rect::from_mm(0.0, 0.0, 25.0, 15.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                clearance: Nm::from_mm(0.25),
                min_clearance: Some(Nm::from_mm(0.10)),
                via_diameter: Nm::from_mm(0.60),
                via_drill: Nm::from_mm(0.30),
                ..Default::default()
            });
        let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.50)));
        let n_sig = b.add_net("SIG");

        b.add_smd_circle_pad(
            "TIGHT",
            Point::mm(6.0, 7.5),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n_sig),
        );
        b.add_smd_circle_pad(
            "BIG",
            Point::mm(16.0, 7.5),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        let mut board = b.build();
        board.pads[0].clearance = Some(Nm::from_mm(0.12));
        board.pads[1].clearance = Some(Nm::from_mm(0.65));

        let idx = StaticLegalityIndex::new(&board);
        assert_eq!(idx.max_board_clr(), 650_000);

        // HV track (width 0.20 -> half 0.10) at 0.15mm gap from TIGHT (r=0.5 -> x=6.75):
        // Legal because TIGHT overrides HV (0.50) down to 0.12!
        assert!(idx.is_track_legal(
            &board,
            n_hv,
            LayerId::TOP,
            Point::mm(6.75, 5.0),
            Point::mm(6.75, 10.0),
            Nm::from_mm(0.20),
            &[],
            &[],
        ));
        // HV track at 0.55mm gap from BIG (r=0.5 -> x=17.15):
        // Illegal because BIG overrides HV (0.50) up to 0.65!
        assert!(!idx.is_track_legal(
            &board,
            n_hv,
            LayerId::TOP,
            Point::mm(17.15, 5.0),
            Point::mm(17.15, 10.0),
            Nm::from_mm(0.20),
            &[],
            &[],
        ));
        // HV via (diam 0.60 -> r=0.30) at 0.55mm gap from BIG (center at 16 + 0.5 + 0.55 + 0.30 = 17.35):
        assert!(!idx.is_via_legal(&board, n_hv, Point::mm(17.35, 7.5), &[], &[], 0));
        // HV via at 0.70mm gap from BIG (center at 16 + 0.5 + 0.70 + 0.30 = 17.50):
        assert!(idx.is_via_legal(&board, n_hv, Point::mm(17.50, 7.5), &[], &[], 0));
    }

    #[test]
    fn static_legality_hole_clearances_copper_graphics_and_thermal_pad() {
        let mut b = Board::builder("legality_hole_cg", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                clearance: Nm::from_um(150),
                min_hole_clearance: Some(Nm::from_um(600)),
                min_hole_to_hole: Some(Nm::from_um(800)),
                via_diameter: Nm::from_um(600), // copper_r = 300um
                via_drill: Nm::from_um(400),    // drill_r = 200um
                via_in_pad: pcb_core::ViaInPadPolicy::ThermalPadsOnly,
                ..Default::default()
            });
        let net_a = b.add_net("A");
        let net_b = b.add_net("B");

        // Pad 0: SMD heatsink pad on net_a -> exposed thermal pad (VIP allowed).
        b.add_smd_rect_pad(
            "THERM",
            Point::mm(5.0, 5.0),
            Nm::from_mm(2.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(net_a),
        );
        // Pad 1: Foreign SMD circle pad (r=500um) at (15.0, 5.0).
        b.add_smd_circle_pad(
            "FSMD",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(net_b),
        );
        // Pad 2: Foreign THT circle pad (diam=1000um, drill=800um -> drill_r=400um) at (25.0, 5.0).
        b.add_tht_pad(
            "FTHT",
            Point::mm(25.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_um(800),
            Some(net_b),
        );

        let mut board = b.build();
        board.pads[0].property = pcb_core::PadProperty::Heatsink;
        // Copper graphic segment on TOP at x=35.0, y=5.0..15.0, width=200um (half=100um).
        board.copper_graphics.push(pcb_core::CopperGraphic {
            layer: LayerId::TOP,
            shape: pcb_core::CopperGraphicShape::Segment {
                start: Point::mm(35.0, 5.0),
                end: Point::mm(35.0, 15.0),
                width: Nm::from_um(200),
            },
        });

        let idx = StaticLegalityIndex::new(&board);

        // 1. is_exposed_thermal_pad returns true for heatsink pad, allowing VIP under ThermalPadsOnly.
        assert!(idx.is_exposed_thermal_pad(0));
        assert!(!idx.is_exposed_thermal_pad(1));
        assert!(idx.is_via_legal(&board, net_a, Point::mm(5.0, 5.0), &[], &[], 0));

        // 2. Foreign SMD pad with min_hole_clearance=600um and extra=100um:
        // pad_dist = dist - 500_000.
        // cu_req = 300_000 + (150_000 + 100_000) + 16 = 550_016.
        // hole_req = 200_000 + 600_000 + 100_000 + 16 = 900_016.
        // Center distance boundary: 500_000 + 900_016 = 1_400_016.
        assert!(!idx.is_via_legal(
            &board,
            net_a,
            Point::nm(15_000_000 + 1_400_015, 5_000_000),
            &[],
            &[],
            100_000,
        ));
        assert!(idx.is_via_legal(
            &board,
            net_a,
            Point::nm(15_000_000 + 1_400_016, 5_000_000),
            &[],
            &[],
            100_000,
        ));

        // 3. Foreign THT pad drill-to-copper with min_hole_clearance=600um, extra=200um:
        // drill_dist = dist - 400_000.
        // copper_r + max(clr, min_hole_clr + extra) + 16 = 300_000 + 800_000 + 16 = 1_100_016 -> dist = 1_500_016.
        // (pad_dist hole_req = 200_000 + 600_000 + 200_000 + 16 = 1_000_016 -> dist = 1_500_016;
        //  h2h sep = dist - 200_000 - 400_000 >= 800_016 -> dist = 1_400_016.)
        // Now test with a larger min_hole_to_hole (1200um -> dist = 1_800_016) dominating!
        let mut board_h2h = board.clone();
        board_h2h.rules.min_hole_to_hole = Some(Nm::from_um(1200));
        let idx_h2h = StaticLegalityIndex::new(&board_h2h);
        assert!(!idx_h2h.is_via_legal(
            &board_h2h,
            net_a,
            Point::nm(25_000_000 + 1_800_015, 5_000_000),
            &[],
            &[],
            0,
        ));
        assert!(idx_h2h.is_via_legal(
            &board_h2h,
            net_a,
            Point::nm(25_000_000 + 1_800_016, 5_000_000),
            &[],
            &[],
            0,
        ));
        // Also test drill_dist boundary (with small min_hole_to_hole=100um, extra=200um, smaller pad diam=800um so pad_r=400um):
        let mut board_drill = board.clone();
        board_drill.rules.min_hole_to_hole = Some(Nm::from_um(100));
        board_drill.pads[2].shape = pcb_core::PadShape::Circle {
            diameter: Nm::from_um(800),
        };
        let idx_drill = StaticLegalityIndex::new(&board_drill);
        // drill_dist = dist - 400_000; req = 300_000 + (600_000 + 200_000) + 16 = 1_100_016 -> dist = 1_500_016
        // pad_dist = dist - 400_000; hole_req = 200_000 + 600_000 + 200_000 + 16 = 1_000_016 -> dist = 1_400_016
        assert!(!idx_drill.is_via_legal(
            &board_drill,
            net_a,
            Point::nm(25_000_000 + 1_500_015, 5_000_000),
            &[],
            &[],
            200_000,
        ));
        assert!(idx_drill.is_via_legal(
            &board_drill,
            net_a,
            Point::nm(25_000_000 + 1_500_016, 5_000_000),
            &[],
            &[],
            200_000,
        ));

        // 4. Copper graphic via legality with min_hole_clr=600um and extra=100um:
        // cg_dist = dist - 100_000. hole_req = 200_000 + 600_000 + 100_000 + 16 = 900_016 -> dist = 1_000_016.
        assert!(!idx.is_via_legal(
            &board,
            net_a,
            Point::nm(35_000_000 - 1_000_015, 10_000_000),
            &[],
            &[],
            100_000,
        ));
        assert!(idx.is_via_legal(
            &board,
            net_a,
            Point::nm(35_000_000 - 1_000_016, 10_000_000),
            &[],
            &[],
            100_000,
        ));
        // 4b. Copper graphic via legality when cu_req dominates (min_hole_clearance = None, extra=100um):
        // cg_dist = dist - 100_000. cu_req = 300_000 + (150_000 + 100_000) + 16 = 550_016 -> dist = 650_016.
        let mut board_no_hole = board.clone();
        board_no_hole.rules.min_hole_clearance = None;
        let idx_no_hole = StaticLegalityIndex::new(&board_no_hole);
        assert!(!idx_no_hole.is_via_legal(
            &board_no_hole,
            net_a,
            Point::nm(35_000_000 - 650_015, 10_000_000),
            &[],
            &[],
            100_000,
        ));
        assert!(idx_no_hole.is_via_legal(
            &board_no_hole,
            net_a,
            Point::nm(35_000_000 - 650_016, 10_000_000),
            &[],
            &[],
            100_000,
        ));

        // 5. Copper graphic track legality (width=200um -> half_w=100um, clr=150um):
        // cg_dist = dist - 100_000; req = 100_000 + 150_000 + 16 = 250_016 -> dist = 350_016.
        // Same layer (TOP): exact boundary.
        assert!(!idx.is_track_legal(
            &board,
            net_a,
            LayerId::TOP,
            Point::nm(35_000_000 - 350_015, 7_000_000),
            Point::nm(35_000_000 - 350_015, 13_000_000),
            Nm::from_um(200),
            &[],
            &[],
        ));
        assert!(idx.is_track_legal(
            &board,
            net_a,
            LayerId::TOP,
            Point::nm(35_000_000 - 350_016, 7_000_000),
            Point::nm(35_000_000 - 350_016, 13_000_000),
            Nm::from_um(200),
            &[],
            &[],
        ));
        // Different layer (BOTTOM): legal even right on top of TOP copper graphic!
        assert!(idx.is_track_legal(
            &board,
            net_a,
            LayerId::BOTTOM,
            Point::nm(35_000_000, 7_000_000),
            Point::nm(35_000_000, 13_000_000),
            Nm::from_um(200),
            &[],
            &[],
        ));

        // 6. via_conflicts_with_track with min_hole_clr=600um, extra=100um:
        // track width=200um (half=100um) -> hole_req = 200_000 + 100_000 + 600_000 + 100_000 + 16 = 1_000_016.
        let foreign_tr = Track {
            net: net_b,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 20.0),
            end: Point::mm(20.0, 20.0),
            width: Nm::from_um(200),
        };
        assert!(!idx.is_via_legal(
            &board,
            net_a,
            Point::nm(15_000_000, 20_000_000 + 1_000_015),
            std::slice::from_ref(&foreign_tr),
            &[],
            100_000,
        ));
        assert!(idx.is_via_legal(
            &board,
            net_a,
            Point::nm(15_000_000, 20_000_000 + 1_000_016),
            std::slice::from_ref(&foreign_tr),
            &[],
            100_000,
        ));

        // 7. via_conflicts_with_via:
        // (a) Same-net min_hole_to_hole=800um: min_h2h = 200_000 + 200_000 + 800_000 + 16 = 1_200_016.
        let same_via = Via::standard(
            net_a,
            Point::mm(10.0, 30.0),
            Nm::from_um(600),
            Nm::from_um(400),
            LayerId::TOP,
            LayerId::BOTTOM,
        );
        assert!(!idx.is_via_legal(
            &board,
            net_a,
            Point::nm(10_000_000 + 1_200_015, 30_000_000),
            &[],
            std::slice::from_ref(&same_via),
            0,
        ));
        assert!(idx.is_via_legal(
            &board,
            net_a,
            Point::nm(10_000_000 + 1_200_016, 30_000_000),
            &[],
            std::slice::from_ref(&same_via),
            0,
        ));

        // (b) Foreign via with large other_r (diam=1000um -> other_r=500um, drill=400um -> 200um):
        // drill_r(200) + other_r(500) = 700 > copper_r(300) + other_drill_r(200) = 500.
        // hole_req = 700_000 + 600_000 + 100_000(extra) + 16 = 1_400_016 (dominates cu_req=1_050_016 and h2h=1_200_016).
        let big_foreign_via = Via::standard(
            net_b,
            Point::mm(20.0, 30.0),
            Nm::from_mm(1.0),
            Nm::from_um(400),
            LayerId::TOP,
            LayerId::BOTTOM,
        );
        assert!(!idx.is_via_legal(
            &board,
            net_a,
            Point::nm(20_000_000 + 1_400_015, 30_000_000),
            &[],
            std::slice::from_ref(&big_foreign_via),
            100_000,
        ));
        assert!(idx.is_via_legal(
            &board,
            net_a,
            Point::nm(20_000_000 + 1_400_016, 30_000_000),
            &[],
            std::slice::from_ref(&big_foreign_via),
            100_000,
        ));

        // (c) Foreign via with small other_r=300um, drill=500um (other_drill_r=250um):
        // copper_r(300) + other_drill_r(250) = 550 > drill_r(200) + other_r(300) = 500.
        // With min_hole_to_hole=100um, hole_req = 550_000 + 600_000 + 100_000 + 16 = 1_250_016.
        let drill_dom_via = Via::standard(
            net_b,
            Point::mm(30.0, 30.0),
            Nm::from_um(600),
            Nm::from_um(500),
            LayerId::TOP,
            LayerId::BOTTOM,
        );
        assert!(!idx_drill.is_via_legal(
            &board_drill,
            net_a,
            Point::nm(30_000_000 + 1_250_015, 30_000_000),
            &[],
            std::slice::from_ref(&drill_dom_via),
            100_000,
        ));
        assert!(idx_drill.is_via_legal(
            &board_drill,
            net_a,
            Point::nm(30_000_000 + 1_250_016, 30_000_000),
            &[],
            std::slice::from_ref(&drill_dom_via),
            100_000,
        ));

        // 8. track_conflicts_with_via with min_hole_clr=600um:
        // track width=200um (half_w=100um), via diam=600um (other_r=300um), drill=500um (drill_r=250um):
        // cu_req = 100 + 300 + 150 + 16 = 550_016.
        // hole_req = 100 + 250 + 600 + 16 = 950_016.
        assert!(!idx.is_track_legal(
            &board,
            net_a,
            LayerId::TOP,
            Point::nm(30_000_000 + 950_015, 25_000_000),
            Point::nm(30_000_000 + 950_015, 35_000_000),
            Nm::from_um(200),
            &[],
            std::slice::from_ref(&drill_dom_via),
        ));
        assert!(idx.is_track_legal(
            &board,
            net_a,
            LayerId::TOP,
            Point::nm(30_000_000 + 950_016, 25_000_000),
            Point::nm(30_000_000 + 950_016, 35_000_000),
            Nm::from_um(200),
            &[],
            std::slice::from_ref(&drill_dom_via),
        ));
    }
}
