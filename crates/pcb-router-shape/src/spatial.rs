//! Static (`AabbTree`) and dynamic ([`DynamicSpatialIndex`] / [`CoarseBinGrid`]) spatial
//! indices for `pcb-router-shape`.
//!
//! Both indices store **raw (uninflated) copper AABBs** (ADR-0015 / #170). Broadphase
//! queries expand the query rectangle by `query_half_width + max_board_clearance`, and
//! exact pairwise clearance is checked in the narrowphase via `pcb_core::distance`.

use std::mem::size_of;

use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon, IndexedPolygon};
use pcb_core::{
    Board, CopperGraphicShape, FilledZone, IndexedTrack, IndexedVia, NetId, Nm, Point, Rect,
    RouteError, RouteSeed, Segment, resolve_layer_index, resolve_via_span_indices,
};
use rustc_hash::{FxHashMap, FxHashSet};

/// Default spatial bin pitch for [`CoarseBinGrid`] (`3 mm` = `3_000_000 nm`, ADR-0015 / #179).
pub const DEFAULT_BIN_SIZE_NM: i64 = 3_000_000;

/// Maximum permitted total per-layer bins (`layer_count * nx * ny`) in [`CoarseBinGrid`]
/// before [`crate::ShapeRouter`] rejects the configuration with `RouteError::InvalidConfig`.
pub const MAX_COARSE_BINS: usize = 4_000_000;

/// Handle to a dynamically indexed track inside a [`DynamicSpatialIndex`].
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DynTrackId(pub u32);

/// Handle to a dynamically indexed via inside a [`DynamicSpatialIndex`].
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DynViaId(pub u32);

/// Dynamic routed track stored in a [`DynamicSpatialIndex`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DynTrack {
    /// Centerline segment of the track.
    pub seg: Segment,
    /// Raw (uninflated) copper AABB of the track (`seg.bbox()` expanded by `ceil(width / 2)`).
    pub bbox: Rect,
    /// Copper width of the track.
    pub width: Nm,
    /// Stackup layer index in `board.layers`.
    pub layer_idx: u8,
    /// Electrical net carried by this track.
    pub net: NetId,
    alive: bool,
}

impl DynTrack {
    /// Returns `true` if this slot currently holds a live routed track.
    #[cfg(test)]
    #[inline]
    pub const fn is_alive(&self) -> bool {
        self.alive
    }
}

/// Dynamic routed via stored in a [`DynamicSpatialIndex`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DynVia {
    /// Center position of the via barrel.
    pub pos: Point,
    /// Raw (uninflated) copper AABB of the via (`diameter x diameter` centered at `pos`).
    pub bbox: Rect,
    /// Outer copper pad diameter.
    pub diameter: Nm,
    /// Finished drill hole diameter.
    pub drill: Nm,
    /// Lowest stackup layer index in the via's **Via Span**.
    pub lo_layer: u8,
    /// Highest stackup layer index in the via's **Via Span**.
    pub hi_layer: u8,
    /// Electrical net carried by this via.
    pub net: NetId,
    alive: bool,
}

impl DynVia {
    /// Returns `true` if this slot currently holds a live routed via.
    #[cfg(test)]
    #[inline]
    pub const fn is_alive(&self) -> bool {
        self.alive
    }

    /// Returns `true` if this via's **Via Span** includes `layer_idx`.
    #[inline]
    pub const fn spans_layer(&self, layer_idx: u8) -> bool {
        layer_idx >= self.lo_layer && layer_idx <= self.hi_layer
    }

    /// Returns `true` if this via's **Via Span** overlaps `[lo, hi]`.
    #[inline]
    pub const fn spans_overlap(&self, lo: u8, hi: u8) -> bool {
        self.lo_layer <= hi && lo <= self.hi_layer
    }
}

/// Narrow spatial index seam for dynamically inserted and ripped-up copper tracks and vias.
///
/// Backed by [`CoarseBinGrid`] (`3 mm` bins, O(1) insert/remove, zero rebalancing,
/// deterministic LIFO slot recycling) per ADR-0015 / #169.
pub trait DynamicSpatialIndex {
    /// Insert a track segment into the dynamic index and return its recycled or fresh handle.
    fn insert_track(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynTrackId;

    /// Remove a previously inserted track. Returns `true` if the slot was live and removed.
    fn remove_track(&mut self, id: DynTrackId) -> bool;

    /// Look up a live track by handle.
    fn track(&self, id: DynTrackId) -> Option<&DynTrack>;

    /// Insert a via into the dynamic index and return its recycled or fresh handle.
    fn insert_via(
        &mut self,
        pos: Point,
        diameter: Nm,
        drill: Nm,
        lo_layer: u8,
        hi_layer: u8,
        net: NetId,
    ) -> DynViaId;

    /// Remove a previously inserted via. Returns `true` if the slot was live and removed.
    fn remove_via(&mut self, id: DynViaId) -> bool;

    /// Look up a live via by handle.
    fn via(&self, id: DynViaId) -> Option<&DynVia>;

    /// Visit every live track on `layer_idx` whose raw copper AABB intersects `rect`.
    /// Each matching track is visited at most once per query.
    fn query_tracks(&mut self, layer_idx: u8, rect: Rect, visit: impl FnMut(DynTrackId, &DynTrack));

    /// Visit every live via whose raw copper AABB intersects `rect`.
    /// Each matching via is visited at most once per query.
    fn query_vias(&mut self, rect: Rect, visit: impl FnMut(DynViaId, &DynVia));

    /// Monotonic upper bound on half-width (`ceil(width / 2)`) across all inserted tracks.
    fn max_track_half_w_nm(&self) -> i64;

    /// Monotonic upper bound on outer radius (`ceil(diameter / 2)`) across all inserted vias.
    fn max_via_radius_nm(&self) -> i64;

    /// Number of currently live tracks in the index.
    fn live_track_count(&self) -> usize;

    /// Number of currently live vias in the index.
    fn live_via_count(&self) -> usize;

    /// Allocated heap memory owned by this dynamic spatial index in bytes.
    fn heap_bytes(&self) -> usize;
}

/// Coarse 2D spatial bin grid implementing [`DynamicSpatialIndex`] (ADR-0015 / #179).
///
/// Features:
/// - Fixed `3 mm` default bin pitch bounded by the **Board Outline**.
/// - Deterministic LIFO slot free-lists (`free_track_slots`, `free_via_slots`) for zero-growth
///   rip-up-and-reroute slot recycling.
/// - Eager `swap_remove` from touched bins on removal.
/// - Generational `u32` dedup stamps (`track_stamp`, `via_stamp`) with overflow wrap handling.
/// - Packed per-layer `has_history` bitset for Slice 4's `SparseHistoryMap` fast-skip.
#[derive(Clone, Debug)]
pub struct CoarseBinGrid {
    origin_x: i64,
    origin_y: i64,
    bin_size: i64,
    nx: usize,
    ny: usize,
    layer_count: usize,
    track_bins: Vec<Vec<u32>>,
    via_bins: Vec<Vec<u32>>,
    tracks: Vec<DynTrack>,
    vias: Vec<DynVia>,
    free_track_slots: Vec<u32>,
    free_via_slots: Vec<u32>,
    live_tracks: usize,
    live_vias: usize,
    track_stamp: Vec<u32>,
    via_stamp: Vec<u32>,
    cur_stamp: u32,
    has_history: Vec<u64>,
    max_track_half_w: i64,
    max_via_radius: i64,
}

impl CoarseBinGrid {
    /// Create a new [`CoarseBinGrid`] covering `outline` across `layer_count` copper layers
    /// with the specified `bin_size_nm` (must be positive).
    pub fn new(outline: Rect, layer_count: usize, bin_size_nm: i64) -> Self {
        assert!(bin_size_nm > 0, "CoarseBinGrid bin_size_nm must be > 0");
        let w = (outline.max.x.0.saturating_sub(outline.min.x.0)).max(1);
        let h = (outline.max.y.0.saturating_sub(outline.min.y.0)).max(1);
        let nx = ((w - 1) / bin_size_nm + 1).max(1) as usize;
        let ny = ((h - 1) / bin_size_nm + 1).max(1) as usize;
        let total_layer_bins = layer_count.saturating_mul(nx).saturating_mul(ny);
        let history_words = total_layer_bins.div_ceil(64);
        Self {
            origin_x: outline.min.x.0,
            origin_y: outline.min.y.0,
            bin_size: bin_size_nm,
            nx,
            ny,
            layer_count,
            track_bins: vec![Vec::new(); total_layer_bins],
            via_bins: vec![Vec::new(); nx.saturating_mul(ny)],
            tracks: Vec::new(),
            vias: Vec::new(),
            free_track_slots: Vec::new(),
            free_via_slots: Vec::new(),
            live_tracks: 0,
            live_vias: 0,
            track_stamp: Vec::new(),
            via_stamp: Vec::new(),
            cur_stamp: 0,
            has_history: vec![0u64; history_words],
            max_track_half_w: 0,
            max_via_radius: 0,
        }
    }

    /// Create a new [`CoarseBinGrid`] using [`DEFAULT_BIN_SIZE_NM`] (`3 mm`).
    #[cfg(test)]
    pub fn with_default_bin_size(outline: Rect, layer_count: usize) -> Self {
        Self::new(outline, layer_count, DEFAULT_BIN_SIZE_NM)
    }

    /// Bin pitch in nanometers.
    #[cfg(test)]
    #[inline]
    pub const fn bin_size_nm(&self) -> i64 {
        self.bin_size
    }

    /// Grid dimensions `(nx, ny)` in bins.
    #[cfg(test)]
    #[inline]
    pub const fn grid_dims(&self) -> (usize, usize) {
        (self.nx, self.ny)
    }

    /// Number of copper layers tracked by this grid.
    #[inline]
    pub const fn layer_count(&self) -> usize {
        self.layer_count
    }

    /// Current length of the backing track slot table (live + recycled free slots).
    #[cfg(test)]
    #[inline]
    pub fn track_slot_len(&self) -> usize {
        self.tracks.len()
    }

    /// Current length of the backing via slot table (live + recycled free slots).
    #[cfg(test)]
    #[inline]
    pub fn via_slot_len(&self) -> usize {
        self.vias.len()
    }

    /// Map world point `p` to clamped bin coordinates `(bx, by)`.
    #[inline]
    pub fn bin_coords(&self, p: Point) -> (usize, usize) {
        let bx =
            p.x.0
                .saturating_sub(self.origin_x)
                .div_euclid(self.bin_size)
                .clamp(0, (self.nx - 1) as i64) as usize;
        let by =
            p.y.0
                .saturating_sub(self.origin_y)
                .div_euclid(self.bin_size)
                .clamp(0, (self.ny - 1) as i64) as usize;
        (bx, by)
    }

    /// Inclusive clamped bin coordinate range `(x0, x1, y0, y1)` overlapped by `rect`.
    #[inline]
    pub fn bin_range(&self, rect: Rect) -> (usize, usize, usize, usize) {
        let (x0, y0) = self.bin_coords(rect.min);
        let (x1, y1) = self.bin_coords(rect.max);
        (x0, x1, y0, y1)
    }

    /// Mark bin `(layer_idx, bx, by)` as containing at least one historical congestion entry.
    #[cfg(test)]
    #[inline]
    pub fn mark_bin_history(&mut self, layer_idx: u8, bx: usize, by: usize) {
        if (layer_idx as usize) >= self.layer_count || bx >= self.nx || by >= self.ny {
            return;
        }
        let bit = (layer_idx as usize) * self.nx * self.ny + by * self.nx + bx;
        self.has_history[bit >> 6] |= 1u64 << (bit & 63);
    }

    /// Mark every bin on `layer_idx` overlapped by `rect` as having historical congestion.
    #[inline]
    pub fn mark_rect_history(&mut self, layer_idx: u8, rect: Rect) {
        if (layer_idx as usize) >= self.layer_count {
            return;
        }
        let (x0, x1, y0, y1) = self.bin_range(rect);
        let layer_off = (layer_idx as usize) * self.nx * self.ny;
        for by in y0..=y1 {
            let row_off = layer_off + by * self.nx;
            for bx in x0..=x1 {
                let bit = row_off + bx;
                self.has_history[bit >> 6] |= 1u64 << (bit & 63);
            }
        }
    }

    /// Returns `true` if bin `(layer_idx, bx, by)` has been marked with historical congestion.
    #[inline]
    pub fn bin_has_history(&self, layer_idx: u8, bx: usize, by: usize) -> bool {
        if (layer_idx as usize) >= self.layer_count || bx >= self.nx || by >= self.ny {
            return false;
        }
        let bit = (layer_idx as usize) * self.nx * self.ny + by * self.nx + bx;
        (self.has_history[bit >> 6] & (1u64 << (bit & 63))) != 0
    }

    /// Returns `true` if any bin on `layer_idx` overlapped by `rect` has historical congestion.
    #[inline]
    pub fn rect_has_history(&self, layer_idx: u8, rect: Rect) -> bool {
        if (layer_idx as usize) >= self.layer_count {
            return false;
        }
        let (x0, x1, y0, y1) = self.bin_range(rect);
        let layer_off = (layer_idx as usize) * self.nx * self.ny;
        for by in y0..=y1 {
            let row_off = layer_off + by * self.nx;
            for bx in x0..=x1 {
                let bit = row_off + bx;
                if (self.has_history[bit >> 6] & (1u64 << (bit & 63))) != 0 {
                    return true;
                }
            }
        }
        false
    }

    /// Clear all bits in the `has_history` bitset.
    #[cfg(test)]
    #[inline]
    pub fn clear_history(&mut self) {
        self.has_history.fill(0);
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
}

impl DynamicSpatialIndex for CoarseBinGrid {
    fn insert_track(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynTrackId {
        assert!(
            (layer_idx as usize) < self.layer_count,
            "layer_idx {layer_idx} out of range ({})",
            self.layer_count
        );
        let half_w = (width.0.max(0) + 1) / 2;
        let bbox = seg.bbox().expand(Nm(half_w));
        self.max_track_half_w = self.max_track_half_w.max(half_w);

        let entry = DynTrack {
            seg,
            bbox,
            width,
            layer_idx,
            net,
            alive: true,
        };

        let id = if let Some(slot) = self.free_track_slots.pop() {
            let idx = slot as usize;
            self.tracks[idx] = entry;
            self.track_stamp[idx] = 0;
            slot
        } else {
            let slot = self.tracks.len() as u32;
            self.tracks.push(entry);
            self.track_stamp.push(0);
            slot
        };

        self.live_tracks += 1;
        let (x0, x1, y0, y1) = self.bin_range(bbox);
        let layer_off = (layer_idx as usize) * self.nx * self.ny;
        for by in y0..=y1 {
            let row_off = layer_off + by * self.nx;
            for bx in x0..=x1 {
                self.track_bins[row_off + bx].push(id);
            }
        }
        DynTrackId(id)
    }

    fn remove_track(&mut self, id: DynTrackId) -> bool {
        let idx = id.0 as usize;
        let Some(track) = self.tracks.get_mut(idx) else {
            return false;
        };
        if !track.alive {
            return false;
        }
        track.alive = false;
        let bbox = track.bbox;
        let layer_idx = track.layer_idx as usize;
        self.live_tracks -= 1;

        let (x0, x1, y0, y1) = self.bin_range(bbox);
        let layer_off = layer_idx * self.nx * self.ny;
        for by in y0..=y1 {
            let row_off = layer_off + by * self.nx;
            for bx in x0..=x1 {
                let bin = &mut self.track_bins[row_off + bx];
                if let Some(pos) = bin.iter().position(|&slot| slot == id.0) {
                    bin.swap_remove(pos);
                }
            }
        }
        self.free_track_slots.push(id.0);
        true
    }

    #[inline]
    fn track(&self, id: DynTrackId) -> Option<&DynTrack> {
        self.tracks.get(id.0 as usize).filter(|t| t.alive)
    }

    fn insert_via(
        &mut self,
        pos: Point,
        diameter: Nm,
        drill: Nm,
        lo_layer: u8,
        hi_layer: u8,
        net: NetId,
    ) -> DynViaId {
        let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
        assert!(
            (hi as usize) < self.layer_count,
            "via span ({lo}..={hi}) out of range ({})",
            self.layer_count
        );
        let outer_d = diameter.max(drill);
        let radius = (outer_d.0.max(0) + 1) / 2;
        let bbox = Rect::from_center_size(pos, outer_d, outer_d);
        self.max_via_radius = self.max_via_radius.max(radius);

        let entry = DynVia {
            pos,
            bbox,
            diameter,
            drill,
            lo_layer: lo,
            hi_layer: hi,
            net,
            alive: true,
        };

        let id = if let Some(slot) = self.free_via_slots.pop() {
            let idx = slot as usize;
            self.vias[idx] = entry;
            self.via_stamp[idx] = 0;
            slot
        } else {
            let slot = self.vias.len() as u32;
            self.vias.push(entry);
            self.via_stamp.push(0);
            slot
        };

        self.live_vias += 1;
        let (x0, x1, y0, y1) = self.bin_range(bbox);
        for by in y0..=y1 {
            let row_off = by * self.nx;
            for bx in x0..=x1 {
                self.via_bins[row_off + bx].push(id);
            }
        }
        DynViaId(id)
    }

    fn remove_via(&mut self, id: DynViaId) -> bool {
        let idx = id.0 as usize;
        let Some(via) = self.vias.get_mut(idx) else {
            return false;
        };
        if !via.alive {
            return false;
        }
        via.alive = false;
        let bbox = via.bbox;
        self.live_vias -= 1;

        let (x0, x1, y0, y1) = self.bin_range(bbox);
        for by in y0..=y1 {
            let row_off = by * self.nx;
            for bx in x0..=x1 {
                let bin = &mut self.via_bins[row_off + bx];
                if let Some(pos) = bin.iter().position(|&slot| slot == id.0) {
                    bin.swap_remove(pos);
                }
            }
        }
        self.free_via_slots.push(id.0);
        true
    }

    #[inline]
    fn via(&self, id: DynViaId) -> Option<&DynVia> {
        self.vias.get(id.0 as usize).filter(|v| v.alive)
    }

    fn query_tracks(
        &mut self,
        layer_idx: u8,
        rect: Rect,
        mut visit: impl FnMut(DynTrackId, &DynTrack),
    ) {
        if (layer_idx as usize) >= self.layer_count {
            return;
        }
        let (x0, x1, y0, y1) = self.bin_range(rect);
        let layer_off = (layer_idx as usize) * self.nx * self.ny;
        // Single-bin fast path: each track appears at most once per bin, so skip stamp array traffic.
        if x0 == x1 && y0 == y1 {
            for &slot in &self.track_bins[layer_off + y0 * self.nx + x0] {
                let track = &self.tracks[slot as usize];
                if track.alive && track.bbox.intersects(rect) {
                    visit(DynTrackId(slot), track);
                }
            }
            return;
        }
        let stamp = self.next_stamp();
        for by in y0..=y1 {
            let row_off = layer_off + by * self.nx;
            for bx in x0..=x1 {
                for &slot in &self.track_bins[row_off + bx] {
                    let idx = slot as usize;
                    if self.track_stamp[idx] == stamp {
                        continue;
                    }
                    self.track_stamp[idx] = stamp;
                    let track = &self.tracks[idx];
                    if track.alive && track.bbox.intersects(rect) {
                        visit(DynTrackId(slot), track);
                    }
                }
            }
        }
    }

    fn query_vias(&mut self, rect: Rect, mut visit: impl FnMut(DynViaId, &DynVia)) {
        let (x0, x1, y0, y1) = self.bin_range(rect);
        // Single-bin fast path: each via appears at most once per bin, so skip stamp array traffic.
        if x0 == x1 && y0 == y1 {
            for &slot in &self.via_bins[y0 * self.nx + x0] {
                let via = &self.vias[slot as usize];
                if via.alive && via.bbox.intersects(rect) {
                    visit(DynViaId(slot), via);
                }
            }
            return;
        }
        let stamp = self.next_stamp();
        for by in y0..=y1 {
            let row_off = by * self.nx;
            for bx in x0..=x1 {
                for &slot in &self.via_bins[row_off + bx] {
                    let idx = slot as usize;
                    if self.via_stamp[idx] == stamp {
                        continue;
                    }
                    self.via_stamp[idx] = stamp;
                    let via = &self.vias[idx];
                    if via.alive && via.bbox.intersects(rect) {
                        visit(DynViaId(slot), via);
                    }
                }
            }
        }
    }

    #[inline]
    fn max_track_half_w_nm(&self) -> i64 {
        self.max_track_half_w
    }

    #[inline]
    fn max_via_radius_nm(&self) -> i64 {
        self.max_via_radius
    }

    #[inline]
    fn live_track_count(&self) -> usize {
        self.live_tracks
    }

    #[inline]
    fn live_via_count(&self) -> usize {
        self.live_vias
    }

    fn heap_bytes(&self) -> usize {
        let track_bins_bytes = self.track_bins.capacity() * size_of::<Vec<u32>>()
            + self
                .track_bins
                .iter()
                .map(|b| b.capacity() * size_of::<u32>())
                .sum::<usize>();
        let via_bins_bytes = self.via_bins.capacity() * size_of::<Vec<u32>>()
            + self
                .via_bins
                .iter()
                .map(|b| b.capacity() * size_of::<u32>())
                .sum::<usize>();
        track_bins_bytes
            + via_bins_bytes
            + self.tracks.capacity() * size_of::<DynTrack>()
            + self.vias.capacity() * size_of::<DynVia>()
            + self.free_track_slots.capacity() * size_of::<u32>()
            + self.free_via_slots.capacity() * size_of::<u32>()
            + self.track_stamp.capacity() * size_of::<u32>()
            + self.via_stamp.capacity() * size_of::<u32>()
            + self.has_history.capacity() * size_of::<u64>()
    }
}

/// Locked filled-zone island indexed in [`StaticIndex`].
pub struct LockedZoneEntry<'a> {
    /// Electrical net carried by this locked filled copper zone.
    pub net: NetId,
    /// Optional zone-specific clearance override.
    pub clearance: Option<Nm>,
    /// Spatially indexed hole-aware polygon of this zone island.
    pub poly: IndexedFilledPolygon<'a>,
}

/// Immutable board and locked-seed obstacle index backed by `pcb_core::spatial::AabbTree`.
///
/// Stores raw (uninflated) copper AABBs for:
/// - Per-layer pads (SMD, THT, NPTH) and all-layer drilled pads (`drill_tree`).
/// - Per-layer **Keepouts** (`restrictions.tracks || restrictions.vias`), with
///   [`IndexedPolygon`] accelerators for polygonal keepouts.
/// - Per-layer locked/non-ripup seed tracks, all-layer locked/non-ripup seed vias
///   (preserving arbitrary **Via Spans**), and optional locked filled zones.
/// - Indexed outer `Edge.Cuts` polygon and interior cutouts.
pub struct StaticIndex<'a> {
    board: &'a Board,
    pad_trees: Vec<AabbTree>,
    drill_tree: AabbTree,
    exposed_thermal_pads: Vec<bool>,
    keepout_trees: Vec<AabbTree>,
    keepout_polys: Vec<Option<IndexedPolygon<'a>>>,
    copper_graphic_trees: Vec<AabbTree>,
    copper_graphic_polys: Vec<Option<IndexedPolygon<'a>>>,
    locked_tracks: Vec<IndexedTrack>,
    locked_track_trees: Vec<AabbTree>,
    locked_vias: Vec<IndexedVia>,
    locked_via_tree: AabbTree,
    locked_zones: Vec<LockedZoneEntry<'a>>,
    locked_zone_trees: Vec<AabbTree>,
    outline_poly: Option<IndexedPolygon<'a>>,
    cutout_polys: Vec<IndexedPolygon<'a>>,
    cutout_tree: AabbTree,
    max_board_clearance_nm: i64,
    default_clearance_nm: i64,
    uniform_clearance_nm: Option<i64>,
    net_clearances: Vec<i64>,
    net_clearances_overflow: FxHashMap<NetId, i64>,
    case3_layer_prefer_horiz: Option<Vec<bool>>,
    #[cfg(test)]
    max_pad_drill_nm: i64,
    #[cfg(test)]
    max_locked_via_drill_nm: i64,
}

impl<'a> StaticIndex<'a> {
    /// Build a static spatial index from `board` and `seed` (without external locked zones).
    pub fn build(board: &'a Board, seed: &RouteSeed) -> Result<Self, RouteError> {
        Self::build_with_zones(board, seed, &[])
    }

    /// Build a static spatial index from `board`, `seed`, and optional `locked_zones`.
    ///
    /// `seed.locked_tracks` and `seed.locked_vias` always enter the static index.
    /// `seed.existing_tracks` and `seed.existing_vias` also enter the static index when
    /// `!seed.allow_ripup`, when their net appears in `seed.skip_nets`, or when their net
    /// has fewer than `2` pads on `board` (matching `pcb-router-grid`).
    pub fn build_with_zones(
        board: &'a Board,
        seed: &RouteSeed,
        locked_zones: &'a [FilledZone],
    ) -> Result<Self, RouteError> {
        let nl = board.layers.len();

        // 1. Pads (per-layer copper AABBs, plus unflashed drill-barrel AABBs on every layer)
        //    and drilled pads (all-layer drill AABBs).
        let mut pad_entries: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl];
        let mut drill_entries: Vec<AabbEntry> = Vec::new();
        #[cfg(test)]
        let mut max_pad_drill_nm = 0i64;
        for (pi, pad) in board.pads.iter().enumerate() {
            let flashed_bb = pad.total_bbox();
            let drill_bb = pad.drill.zip(pad.drill_bbox()).map(|(_drill, dbb)| {
                #[cfg(test)]
                {
                    max_pad_drill_nm = max_pad_drill_nm.max(_drill.max_extent().0);
                }
                drill_entries.push(AabbEntry {
                    bbox: dbb,
                    index: pi as u32,
                });
                dbb
            });
            for (li, layer) in board.layers.iter().enumerate() {
                if pad.layers.contains(layer.id) {
                    pad_entries[li].push(AabbEntry {
                        bbox: flashed_bb,
                        index: pi as u32,
                    });
                } else if let Some(dbb) = drill_bb {
                    pad_entries[li].push(AabbEntry {
                        bbox: dbb,
                        index: pi as u32,
                    });
                }
            }
        }
        let pad_trees = pad_entries.into_iter().map(AabbTree::build).collect();
        let drill_tree = AabbTree::build(drill_entries);
        let exposed_thermal_pads = board.exposed_thermal_pad_flags();

        // 2. Keepouts (tracks or vias restricted).
        let mut ko_entries: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl];
        let mut keepout_polys: Vec<Option<IndexedPolygon<'a>>> =
            Vec::with_capacity(board.keepouts.len());
        for (ki, ko) in board.keepouts.iter().enumerate() {
            if !ko.restrictions.tracks && !ko.restrictions.vias {
                keepout_polys.push(None);
                continue;
            }
            keepout_polys.push(ko.polygon.as_ref().map(IndexedPolygon::new));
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

        // 2b. Fixed netless Copper Graphics (raw copper AABBs + indexed polygons).
        let mut cg_entries: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl];
        let mut copper_graphic_polys: Vec<Option<IndexedPolygon<'a>>> =
            Vec::with_capacity(board.copper_graphics.len());
        for (cgi, cg) in board.copper_graphics.iter().enumerate() {
            let ipoly = match &cg.shape {
                CopperGraphicShape::Segment { .. } => None,
                CopperGraphicShape::Polygon(poly) => Some(IndexedPolygon::new(poly)),
            };
            copper_graphic_polys.push(ipoly);
            if let Ok(li) = resolve_layer_index(board, cg.layer)
                && let Some(bbox) = cg.bbox()
            {
                cg_entries[li as usize].push(AabbEntry {
                    bbox,
                    index: cgi as u32,
                });
            }
        }
        let copper_graphic_trees = cg_entries.into_iter().map(AabbTree::build).collect();

        // 3. Locked & non-ripup seed tracks and vias.
        let skip_set: FxHashSet<NetId> = seed.skip_nets.iter().copied().collect();
        let mut pad_counts: FxHashMap<NetId, usize> = FxHashMap::default();
        if seed.allow_ripup {
            for pad in &board.pads {
                if let Some(net) = pad.net {
                    *pad_counts.entry(net).or_insert(0) += 1;
                }
            }
        }
        let is_locked_existing = |net: NetId| -> bool {
            !seed.allow_ripup
                || skip_set.contains(&net)
                || pad_counts.get(&net).copied().unwrap_or(0) < 2
        };

        let mut locked_tracks: Vec<IndexedTrack> = Vec::new();
        let mut lt_entries: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl];
        let mut push_locked_track = |tr: &pcb_core::Track| -> Result<(), RouteError> {
            let li = resolve_layer_index(board, tr.layer)?;
            let idx = locked_tracks.len() as u32;
            let half_w = (tr.width.0.max(0) + 1) / 2;
            lt_entries[li as usize].push(AabbEntry {
                bbox: tr.segment().bbox().expand(Nm(half_w)),
                index: idx,
            });
            locked_tracks.push(IndexedTrack {
                track: tr.clone(),
                layer_idx: li,
            });
            Ok(())
        };
        for tr in &seed.locked_tracks {
            push_locked_track(tr)?;
        }
        for tr in &seed.existing_tracks {
            if is_locked_existing(tr.net) {
                push_locked_track(tr)?;
            }
        }
        let locked_track_trees = lt_entries.into_iter().map(AabbTree::build).collect();

        let mut locked_vias: Vec<IndexedVia> = Vec::new();
        let mut lv_entries: Vec<AabbEntry> = Vec::new();
        #[cfg(test)]
        let mut max_locked_via_drill_nm = 0i64;
        let mut push_locked_via = |v: &pcb_core::Via| -> Result<(), RouteError> {
            let (lo, hi) = resolve_via_span_indices(board, v)?;
            let idx = locked_vias.len() as u32;
            #[cfg(test)]
            {
                max_locked_via_drill_nm = max_locked_via_drill_nm.max(v.drill.0);
            }
            lv_entries.push(AabbEntry {
                bbox: Rect::from_center_size(v.position, v.diameter, v.diameter),
                index: idx,
            });
            locked_vias.push(IndexedVia {
                via: v.clone(),
                lo,
                hi,
            });
            Ok(())
        };
        for v in &seed.locked_vias {
            push_locked_via(v)?;
        }
        for v in &seed.existing_vias {
            if is_locked_existing(v.net) {
                push_locked_via(v)?;
            }
        }
        let locked_via_tree = AabbTree::build(lv_entries);

        // 4. Optional locked filled zones.
        let mut indexed_zones: Vec<LockedZoneEntry<'a>> = Vec::new();
        let mut lz_entries: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl];
        for zone in locked_zones {
            let li = resolve_layer_index(board, zone.layer)?;
            for fp in &zone.polygons {
                let indexed = IndexedFilledPolygon::new(fp);
                if let Some(bb) = indexed.bbox() {
                    let idx = indexed_zones.len() as u32;
                    lz_entries[li as usize].push(AabbEntry {
                        bbox: bb,
                        index: idx,
                    });
                    indexed_zones.push(LockedZoneEntry {
                        net: zone.net,
                        clearance: zone.clearance,
                        poly: indexed,
                    });
                }
            }
        }
        let locked_zone_trees = lz_entries.into_iter().map(AabbTree::build).collect();

        // 5. Outer outline polygon & interior cutouts.
        let outline_poly = board.outline_polygon.as_ref().map(IndexedPolygon::new);
        let cutout_polys: Vec<IndexedPolygon<'a>> =
            board.cutouts.iter().map(IndexedPolygon::new).collect();
        let mut cutout_entries: Vec<AabbEntry> = Vec::with_capacity(cutout_polys.len());
        for (ci, cp) in cutout_polys.iter().enumerate() {
            if let Some(bb) = cp.bbox() {
                cutout_entries.push(AabbEntry {
                    bbox: bb,
                    index: ci as u32,
                });
            }
        }
        let cutout_tree = AabbTree::build(cutout_entries);

        // 6. Maximum board-wide pairwise clearance and O(1) per-net clearance lookup table.
        let floor_clr = board.rules.effective_min_clearance().0;
        let default_clearance_nm = board.rules.clearance.0.max(floor_clr);
        let mut max_clr = default_clearance_nm;
        let mut all_uniform = true;
        let mut max_dense_id = 0usize;
        for net in &board.nets {
            let eff = net
                .clearance
                .map_or(board.rules.clearance.0, |c| c.0)
                .max(floor_clr);
            max_clr = max_clr.max(eff);
            if eff != default_clearance_nm {
                all_uniform = false;
            }
            if (net.id.0 as usize) < 65_536 {
                max_dense_id = max_dense_id.max(net.id.0 as usize);
            }
        }
        let (uniform_clearance_nm, net_clearances, net_clearances_overflow) = if all_uniform {
            (Some(default_clearance_nm), Vec::new(), FxHashMap::default())
        } else {
            let mut dense = vec![default_clearance_nm; max_dense_id + 1];
            let mut seen_dense = vec![false; max_dense_id + 1];
            let mut overflow = FxHashMap::default();
            for net in &board.nets {
                let eff = net
                    .clearance
                    .map_or(board.rules.clearance.0, |c| c.0)
                    .max(floor_clr);
                let id_u = net.id.0 as usize;
                if let Some(slot) = dense.get_mut(id_u) {
                    if !seen_dense[id_u] {
                        seen_dense[id_u] = true;
                        *slot = eff;
                    }
                } else {
                    overflow.entry(net.id).or_insert(eff);
                }
            }
            (None, dense, overflow)
        };
        for lz in &indexed_zones {
            if let Some(c) = lz.clearance {
                max_clr = max_clr.max(c.0);
            }
        }
        for pad in &board.pads {
            if let Some(c) = pad.clearance {
                max_clr = max_clr.max(c.0.max(floor_clr));
            }
        }
        max_clr = max_clr
            .max(board.rules.effective_min_hole_clearance().0.max(0))
            .max(board.rules.effective_min_hole_to_hole().0.max(0));

        let case3_layer_prefer_horiz = pcb_core::case3_layer_prefer_horiz(board);

        Ok(Self {
            board,
            pad_trees,
            drill_tree,
            exposed_thermal_pads,
            keepout_trees,
            keepout_polys,
            copper_graphic_trees,
            copper_graphic_polys,
            locked_tracks,
            locked_track_trees,
            locked_vias,
            locked_via_tree,
            locked_zones: indexed_zones,
            locked_zone_trees,
            outline_poly,
            cutout_polys,
            cutout_tree,
            max_board_clearance_nm: max_clr,
            default_clearance_nm,
            uniform_clearance_nm,
            net_clearances,
            net_clearances_overflow,
            case3_layer_prefer_horiz,
            #[cfg(test)]
            max_pad_drill_nm,
            #[cfg(test)]
            max_locked_via_drill_nm,
        })
    }

    /// Borrow the underlying [`Board`].
    #[inline]
    pub const fn board(&self) -> &'a Board {
        self.board
    }

    /// Precomputed ADR-0011 Case-3 per-layer horizontal preferred-direction override, if applicable.
    #[inline]
    pub fn case3_layer_prefer_horiz(&self) -> Option<&[bool]> {
        self.case3_layer_prefer_horiz.as_deref()
    }

    /// Per-layer pad BVHs (indexed by stackup layer index).
    #[inline]
    pub fn pad_trees(&self) -> &[AabbTree] {
        &self.pad_trees
    }

    /// All-layer BVH over drilled pads (**THT** and **NPTH**).
    #[inline]
    pub fn drill_tree(&self) -> &AabbTree {
        &self.drill_tree
    }

    /// Returns `true` when `board.pads[pad_idx]` is classified as an **Exposed Thermal Pad**.
    #[inline]
    pub fn is_exposed_thermal_pad(&self, pad_idx: usize) -> bool {
        self.exposed_thermal_pads
            .get(pad_idx)
            .copied()
            .unwrap_or(false)
    }

    /// Per-layer keepout BVHs (only keepouts restricting tracks or vias).
    #[inline]
    pub fn keepout_trees(&self) -> &[AabbTree] {
        &self.keepout_trees
    }

    /// Optional [`IndexedPolygon`] accelerators aligned with `board.keepouts`.
    #[inline]
    pub fn keepout_polys(&self) -> &[Option<IndexedPolygon<'a>>] {
        &self.keepout_polys
    }

    /// Per-layer BVHs over fixed netless `board.copper_graphics` (raw copper AABBs).
    #[inline]
    pub fn copper_graphic_trees(&self) -> &[AabbTree] {
        &self.copper_graphic_trees
    }

    /// Optional [`IndexedPolygon`] accelerators aligned with `board.copper_graphics`.
    #[inline]
    pub fn copper_graphic_polys(&self) -> &[Option<IndexedPolygon<'a>>] {
        &self.copper_graphic_polys
    }

    /// Locked and non-ripup seed tracks.
    #[inline]
    pub fn locked_tracks(&self) -> &[IndexedTrack] {
        &self.locked_tracks
    }

    /// Per-layer BVHs over [`Self::locked_tracks`].
    #[inline]
    pub fn locked_track_trees(&self) -> &[AabbTree] {
        &self.locked_track_trees
    }

    /// Locked and non-ripup seed vias.
    #[inline]
    pub fn locked_vias(&self) -> &[IndexedVia] {
        &self.locked_vias
    }

    /// All-layer BVH over [`Self::locked_vias`].
    #[inline]
    pub fn locked_via_tree(&self) -> &AabbTree {
        &self.locked_via_tree
    }

    /// Locked filled-zone islands (if supplied via [`Self::build_with_zones`]).
    #[inline]
    pub fn locked_zones(&self) -> &[LockedZoneEntry<'a>] {
        &self.locked_zones
    }

    /// Per-layer BVHs over [`Self::locked_zones`].
    #[inline]
    pub fn locked_zone_trees(&self) -> &[AabbTree] {
        &self.locked_zone_trees
    }

    /// Indexed outer `Edge.Cuts` polygon (if non-rectangular).
    #[inline]
    pub fn outline_poly(&self) -> Option<&IndexedPolygon<'a>> {
        self.outline_poly.as_ref()
    }

    /// Indexed interior cutout polygons aligned with `board.cutouts`.
    #[inline]
    pub fn cutout_polys(&self) -> &[IndexedPolygon<'a>] {
        &self.cutout_polys
    }

    /// BVH over interior cutout bounding boxes.
    #[inline]
    pub fn cutout_tree(&self) -> &AabbTree {
        &self.cutout_tree
    }

    /// Maximum pairwise clearance across board rules and per-net overrides in nanometers.
    #[inline]
    pub const fn max_board_clearance_nm(&self) -> i64 {
        self.max_board_clearance_nm
    }

    /// Effective **Hole-to-Copper Clearance** DRC floor in nanometers (`>= 0`).
    #[inline]
    pub fn min_hole_clearance_nm(&self) -> i64 {
        self.board.rules.effective_min_hole_clearance().0.max(0)
    }

    /// Effective **Hole-to-Hole Clearance** DRC floor in nanometers (`>= 0`).
    #[inline]
    pub fn min_hole_to_hole_nm(&self) -> i64 {
        self.board.rules.effective_min_hole_to_hole().0.max(0)
    }

    /// O(1) pairwise effective clearance matching [`Board::effective_clearance`], in nanometers.
    #[inline]
    pub fn effective_clearance_nm(&self, a: Option<NetId>, b: Option<NetId>) -> i64 {
        if let Some(u) = self.uniform_clearance_nm {
            return u;
        }
        let lookup = |id: Option<NetId>| -> i64 {
            let Some(nid) = id else {
                return self.default_clearance_nm;
            };
            self.net_clearances
                .get(nid.0 as usize)
                .copied()
                .or_else(|| self.net_clearances_overflow.get(&nid).copied())
                .unwrap_or(self.default_clearance_nm)
        };
        lookup(a).max(lookup(b))
    }

    /// Maximum drill diameter across all drilled pads in nanometers.
    #[cfg(test)]
    #[inline]
    pub const fn max_pad_drill_nm(&self) -> i64 {
        self.max_pad_drill_nm
    }

    /// Maximum drill diameter across all locked vias in nanometers.
    #[cfg(test)]
    #[inline]
    pub const fn max_locked_via_drill_nm(&self) -> i64 {
        self.max_locked_via_drill_nm
    }

    /// Allocated heap memory owned by this static spatial index in bytes.
    pub fn heap_bytes(&self) -> usize {
        let mut bytes = 0usize;
        bytes += self.pad_trees.capacity() * size_of::<AabbTree>();
        bytes += self
            .pad_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self.drill_tree.heap_bytes();
        bytes += self.keepout_trees.capacity() * size_of::<AabbTree>();
        bytes += self
            .keepout_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self.keepout_polys.capacity() * size_of::<Option<IndexedPolygon<'a>>>();
        bytes += self
            .keepout_polys
            .iter()
            .filter_map(Option::as_ref)
            .map(IndexedPolygon::heap_bytes)
            .sum::<usize>();
        bytes += self.copper_graphic_trees.capacity() * size_of::<AabbTree>();
        bytes += self
            .copper_graphic_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self.copper_graphic_polys.capacity() * size_of::<Option<IndexedPolygon<'a>>>();
        bytes += self
            .copper_graphic_polys
            .iter()
            .filter_map(Option::as_ref)
            .map(IndexedPolygon::heap_bytes)
            .sum::<usize>();
        bytes += self.locked_tracks.capacity() * size_of::<IndexedTrack>();
        bytes += self.locked_track_trees.capacity() * size_of::<AabbTree>();
        bytes += self
            .locked_track_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self.locked_vias.capacity() * size_of::<IndexedVia>();
        bytes += self.locked_via_tree.heap_bytes();
        bytes += self.locked_zones.capacity() * size_of::<LockedZoneEntry<'a>>();
        bytes += self
            .locked_zones
            .iter()
            .map(|z| z.poly.heap_bytes())
            .sum::<usize>();
        bytes += self.locked_zone_trees.capacity() * size_of::<AabbTree>();
        bytes += self
            .locked_zone_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum::<usize>();
        bytes += self
            .outline_poly
            .as_ref()
            .map_or(0, IndexedPolygon::heap_bytes);
        bytes += self.cutout_polys.capacity() * size_of::<IndexedPolygon<'a>>();
        bytes += self
            .cutout_polys
            .iter()
            .map(IndexedPolygon::heap_bytes)
            .sum::<usize>();
        bytes += self.cutout_tree.heap_bytes();
        bytes += self.net_clearances.capacity() * size_of::<i64>();
        bytes += self.net_clearances_overflow.capacity() * (size_of::<NetId>() + size_of::<i64>());
        bytes
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coarse_bin_grid_lifo_slot_recycling_and_zero_growth() {
        let outline = Rect::from_mm(0.0, 0.0, 30.0, 30.0);
        let mut grid = CoarseBinGrid::with_default_bin_size(outline, 2);
        assert_eq!(grid.bin_size_nm(), DEFAULT_BIN_SIZE_NM);
        assert_eq!(grid.grid_dims(), (10, 10));

        // Insert an initial batch of tracks and vias.
        let mut track_ids = Vec::new();
        let mut via_ids = Vec::new();
        for i in 0..20 {
            let x = (i as f64) + 1.0;
            track_ids.push(grid.insert_track(
                Segment::new(Point::mm(x, 1.0), Point::mm(x, 5.0)),
                Nm::from_um(250),
                (i % 2) as u8,
                NetId(1),
            ));
            via_ids.push(grid.insert_via(
                Point::mm(x, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                NetId(1),
            ));
        }

        let initial_track_slots = grid.track_slot_len();
        let initial_via_slots = grid.via_slot_len();
        assert_eq!(initial_track_slots, 20);
        assert_eq!(initial_via_slots, 20);
        assert!(grid.heap_bytes() > 0);

        // Repeatedly remove and re-insert across 50 rip-up/reroute cycles.
        // Slot table lengths and steady-state heap allocation must remain strictly bounded
        // (zero growth after the free-lists warm up on cycle 0).
        let mut steady_heap = None;
        for cycle in 0..50 {
            // Remove in order; free-list is LIFO so last removed is first reused.
            let removed_tracks = track_ids.clone();
            let removed_vias = via_ids.clone();
            for &id in &removed_tracks {
                assert!(grid.remove_track(id));
                assert!(!grid.remove_track(id)); // idempotent double remove
            }
            for &id in &removed_vias {
                assert!(grid.remove_via(id));
                assert!(!grid.remove_via(id));
            }
            assert_eq!(grid.live_track_count(), 0);
            assert_eq!(grid.live_via_count(), 0);

            track_ids.clear();
            via_ids.clear();
            for (k, (&expected_t, &expected_v)) in removed_tracks
                .iter()
                .rev()
                .zip(removed_vias.iter().rev())
                .enumerate()
            {
                let x = (k as f64) + 1.0;
                let tid = grid.insert_track(
                    Segment::new(Point::mm(x, 1.0), Point::mm(x, 5.0)),
                    Nm::from_um(250),
                    (k % 2) as u8,
                    NetId((cycle % 5 + 1) as u32),
                );
                let vid = grid.insert_via(
                    Point::mm(x, 10.0),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    NetId((cycle % 5 + 1) as u32),
                );
                assert_eq!(tid, expected_t, "track slot must recycle in LIFO order");
                assert_eq!(vid, expected_v, "via slot must recycle in LIFO order");
                track_ids.push(tid);
                via_ids.push(vid);
            }

            assert_eq!(grid.track_slot_len(), initial_track_slots);
            assert_eq!(grid.via_slot_len(), initial_via_slots);
            assert_eq!(grid.live_track_count(), 20);
            assert_eq!(grid.live_via_count(), 20);
            match steady_heap {
                None => steady_heap = Some(grid.heap_bytes()),
                Some(expected_heap) => assert_eq!(grid.heap_bytes(), expected_heap),
            }
        }
    }

    #[test]
    fn coarse_bin_grid_deduplicates_multi_bin_items_and_handles_stamp_wrap() {
        let outline = Rect::from_mm(0.0, 0.0, 30.0, 30.0);
        let mut grid = CoarseBinGrid::with_default_bin_size(outline, 2);

        // Long diagonal track spanning ~6x6 bins.
        let tid = grid.insert_track(
            Segment::new(Point::mm(1.0, 1.0), Point::mm(20.0, 20.0)),
            Nm::from_um(250),
            0,
            NetId(1),
        );
        // Large via straddling a bin boundary at (3.0, 3.0) mm.
        let vid = grid.insert_via(
            Point::mm(3.0, 3.0),
            Nm::from_um(800),
            Nm::from_um(400),
            0,
            1,
            NetId(2),
        );

        let mut hits_t = Vec::new();
        grid.query_tracks(0, outline, |id, _| hits_t.push(id));
        assert_eq!(hits_t, vec![tid]);

        let mut hits_v = Vec::new();
        grid.query_vias(outline, |id, _| hits_v.push(id));
        assert_eq!(hits_v, vec![vid]);

        // Force stamp wraparound at u32::MAX and verify deduplication remains exact.
        grid.cur_stamp = u32::MAX;
        hits_t.clear();
        grid.query_tracks(0, outline, |id, _| hits_t.push(id));
        assert_eq!(hits_t, vec![tid]);
        assert_eq!(grid.cur_stamp, 1);

        hits_v.clear();
        grid.query_vias(outline, |id, _| hits_v.push(id));
        assert_eq!(hits_v, vec![vid]);
        assert_eq!(grid.cur_stamp, 2);
    }

    #[test]
    fn coarse_bin_grid_has_history_bitset_operations() {
        let outline = Rect::from_mm(0.0, 0.0, 15.0, 15.0);
        let mut grid = CoarseBinGrid::with_default_bin_size(outline, 2);

        assert!(!grid.rect_has_history(0, outline));
        assert!(!grid.rect_has_history(1, outline));

        grid.mark_bin_history(0, 2, 3);
        assert!(grid.bin_has_history(0, 2, 3));
        assert!(!grid.bin_has_history(1, 2, 3));
        assert!(!grid.bin_has_history(0, 3, 2));

        // Rect inside bin (2, 3) => [6..9 mm, 9..12 mm].
        assert!(grid.rect_has_history(0, Rect::from_mm(6.5, 9.5, 8.5, 11.5)));
        assert!(!grid.rect_has_history(0, Rect::from_mm(0.5, 0.5, 2.5, 2.5)));

        // Mark a multi-bin rect on layer 1.
        grid.mark_rect_history(1, Rect::from_mm(1.0, 1.0, 7.0, 4.0));
        assert!(grid.bin_has_history(1, 0, 0));
        assert!(grid.bin_has_history(1, 2, 1));
        assert!(!grid.bin_has_history(1, 4, 4));

        grid.clear_history();
        assert!(!grid.rect_has_history(0, outline));
        assert!(!grid.rect_has_history(1, outline));
    }

    #[test]
    fn static_index_heap_bytes_nonzero_and_validates_seed_layers() {
        let mut b = Board::builder("static_idx", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("SIG1");
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.6),
            pcb_core::LayerId(0),
            Some(n1),
        );
        let board = b.build();

        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("valid static index");
        assert!(idx.heap_bytes() > 0);
        assert_eq!(idx.max_board_clearance_nm(), board.rules.clearance.0);

        let bad_seed = RouteSeed {
            locked_tracks: vec![pcb_core::Track {
                net: n1,
                layer: pcb_core::LayerId(99),
                start: Point::mm(1.0, 1.0),
                end: Point::mm(2.0, 1.0),
                width: Nm::from_um(250),
            }],
            ..Default::default()
        };
        assert!(StaticIndex::build(&board, &bad_seed).is_err());
    }

    #[test]
    fn dyn_track_and_via_accessors_liveness_and_span_predicates() {
        let outline = Rect::from_mm(0.0, 0.0, 12.0, 9.0);
        let mut grid = CoarseBinGrid::with_default_bin_size(outline, 4);
        assert_eq!(grid.layer_count(), 4);
        assert_eq!(grid.grid_dims(), (4, 3));

        // Odd width / diameter verify ceiling-half rounding and monotonic max tracking.
        let seg = Segment::new(Point::mm(1.0, 1.0), Point::mm(2.0, 1.0));
        let tid = grid.insert_track(seg, Nm(251), 1, NetId(1));
        assert_eq!(grid.max_track_half_w_nm(), 126);
        let track = grid.track(tid).expect("live track should be retrievable");
        assert!(track.is_alive());
        assert_eq!(track.bbox, seg.bbox().expand(Nm(126)));

        let vid = grid.insert_via(Point::mm(1.5, 1.5), Nm(601), Nm(300), 1, 2, NetId(2));
        assert_eq!(grid.max_via_radius_nm(), 301);
        let via = grid.via(vid).expect("live via should be retrievable");
        assert!(via.is_alive());

        // Via span [1, 2] boundary checks.
        assert!(!via.spans_layer(0));
        assert!(via.spans_layer(1));
        assert!(via.spans_layer(2));
        assert!(!via.spans_layer(3));

        assert!(!via.spans_overlap(0, 0));
        assert!(via.spans_overlap(0, 1));
        assert!(via.spans_overlap(1, 2));
        assert!(via.spans_overlap(2, 3));
        assert!(!via.spans_overlap(3, 3));

        assert!(grid.remove_track(tid));
        assert!(grid.track(tid).is_none());
        assert!(!grid.tracks[tid.0 as usize].is_alive());

        assert!(grid.remove_via(vid));
        assert!(grid.via(vid).is_none());
        assert!(!grid.vias[vid.0 as usize].is_alive());
    }

    #[test]
    fn coarse_bin_grid_targeted_queries_disjoint_filtering_and_shared_bin_removal() {
        // Non-square 4x3 bin grid across 3 layers so layer_off and row_off strides are distinct.
        let outline = Rect::from_mm(0.0, 0.0, 12.0, 9.0);
        let mut grid = CoarseBinGrid::with_default_bin_size(outline, 3);
        assert_eq!(grid.grid_dims(), (4, 3));

        // Track and via strictly inside bin (2, 2) => x in [6..9 mm], y in [6..9 mm].
        let tid_l1 = grid.insert_track(
            Segment::new(Point::mm(7.0, 7.0), Point::mm(8.0, 7.0)),
            Nm::from_um(200),
            1,
            NetId(1),
        );
        let vid_b22 = grid.insert_via(
            Point::mm(7.5, 7.5),
            Nm::from_um(400),
            Nm::from_um(200),
            0,
            2,
            NetId(1),
        );

        let bin22_rect = Rect::from_mm(6.5, 6.5, 8.5, 8.5);
        let mut hits_t = Vec::new();
        grid.query_tracks(1, bin22_rect, |id, _| hits_t.push(id));
        assert_eq!(hits_t, vec![tid_l1]);

        let mut hits_v = Vec::new();
        grid.query_vias(bin22_rect, |id, _| hits_v.push(id));
        assert_eq!(hits_v, vec![vid_b22]);

        // Two tracks and two vias sharing bin (0, 0); verify disjoint bbox filtering and
        // exact slot removal (removing the first must leave the second intact).
        let t1 = grid.insert_track(
            Segment::new(Point::mm(0.4, 0.4), Point::mm(0.8, 0.4)),
            Nm::from_um(200),
            0,
            NetId(1),
        );
        let t2 = grid.insert_track(
            Segment::new(Point::mm(0.4, 1.0), Point::mm(0.8, 1.0)),
            Nm::from_um(200),
            0,
            NetId(2),
        );
        let v1 = grid.insert_via(
            Point::mm(0.5, 0.5),
            Nm::from_um(400),
            Nm::from_um(200),
            0,
            1,
            NetId(1),
        );
        let v2 = grid.insert_via(
            Point::mm(0.5, 1.2),
            Nm::from_um(400),
            Nm::from_um(200),
            0,
            1,
            NetId(2),
        );

        // Query inside bin (0, 0) but disjoint from all item bboxes in that bin.
        let disjoint_in_bin00 = Rect::from_mm(2.0, 2.0, 2.5, 2.5);
        hits_t.clear();
        grid.query_tracks(0, disjoint_in_bin00, |id, _| hits_t.push(id));
        assert!(hits_t.is_empty());

        hits_v.clear();
        grid.query_vias(disjoint_in_bin00, |id, _| hits_v.push(id));
        assert!(hits_v.is_empty());

        // Remove first item in bin (0, 0); second item must remain queryable.
        assert!(grid.remove_track(t1));
        hits_t.clear();
        grid.query_tracks(0, Rect::from_mm(0.0, 0.0, 2.9, 2.9), |id, _| {
            hits_t.push(id);
        });
        assert_eq!(hits_t, vec![t2]);

        assert!(grid.remove_via(v1));
        hits_v.clear();
        grid.query_vias(Rect::from_mm(0.0, 0.0, 2.9, 2.9), |id, _| hits_v.push(id));
        assert_eq!(hits_v, vec![v2]);
    }

    #[test]
    fn coarse_bin_grid_history_bounds_and_non_zero_layer_indexing() {
        // 4 layers x 4x4 bins = 64 bits (1 word), so any single out-of-bounds coordinate
        // either panics or aliases a distinct in-bounds bit.
        let outline = Rect::from_mm(0.0, 0.0, 12.0, 12.0);
        let mut grid = CoarseBinGrid::with_default_bin_size(outline, 4);
        assert_eq!(grid.grid_dims(), (4, 4));

        // Out-of-bounds marks must be ignored without panicking or aliasing adjacent bins.
        grid.mark_bin_history(4, 0, 0);
        grid.mark_bin_history(0, 4, 0); // would alias (0, 0, 1)
        grid.mark_bin_history(0, 0, 4); // would alias (1, 0, 0)
        assert!(!grid.bin_has_history(0, 0, 1));
        assert!(!grid.bin_has_history(1, 0, 0));

        // Mark the aliased in-bounds bins, then verify out-of-bounds reads return false.
        grid.mark_bin_history(0, 0, 1);
        grid.mark_bin_history(1, 0, 0);
        assert!(!grid.bin_has_history(4, 0, 0));
        assert!(!grid.bin_has_history(0, 4, 0));
        assert!(!grid.bin_has_history(0, 0, 4));

        // Non-square 4x3 grid across 3 layers: verify layer_idx > 0 indexing for
        // mark_bin_history and rect_has_history.
        let rect_outline = Rect::from_mm(0.0, 0.0, 12.0, 9.0);
        let mut grid2 = CoarseBinGrid::with_default_bin_size(rect_outline, 3);
        grid2.mark_bin_history(1, 2, 1);
        assert!(grid2.bin_has_history(1, 2, 1));
        assert!(!grid2.bin_has_history(0, 2, 1));
        assert!(!grid2.bin_has_history(2, 2, 1));

        let bin21_rect = Rect::from_mm(6.5, 3.5, 8.5, 5.5);
        assert!(grid2.rect_has_history(1, bin21_rect));
        assert!(!grid2.rect_has_history(0, bin21_rect));
    }

    #[test]
    fn static_index_seed_ripup_policy_drills_outline_poly_and_odd_track_width() {
        let outline_poly = pcb_core::Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 15.0),
            Point::mm(0.0, 20.0),
        ]);
        let mut b = Board::builder("static_seed_policy", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .outline_polygon(outline_poly);
        let n1 = b.add_net("SIG1");
        let n2 = b.add_net("SIG2");
        let n_single = b.add_net("SINGLE");
        b.add_tht_pad(
            "J1.1",
            Point::mm(3.0, 3.0),
            Nm::from_mm(1.6),
            Nm::from_um(800),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "J1.2",
            Point::mm(6.0, 3.0),
            Nm::from_um(600),
            pcb_core::LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "J2.1",
            Point::mm(10.0, 3.0),
            Nm::from_um(600),
            pcb_core::LayerId(0),
            Some(n2),
        );
        b.add_smd_circle_pad(
            "J2.2",
            Point::mm(14.0, 3.0),
            Nm::from_um(600),
            pcb_core::LayerId(0),
            Some(n2),
        );
        b.add_smd_circle_pad(
            "J3.1",
            Point::mm(16.0, 3.0),
            Nm::from_um(600),
            pcb_core::LayerId(0),
            Some(n_single),
        );
        let board = b.build();

        let track_n1 = pcb_core::Track {
            net: n1,
            layer: pcb_core::LayerId(0),
            start: Point::mm(5.0, 5.0),
            end: Point::mm(5.0, 6.0),
            width: Nm(251), // half_w = ceil(251 / 2) = 126 nm
        };
        let track_n2 = pcb_core::Track {
            net: n2,
            layer: pcb_core::LayerId(0),
            start: Point::mm(10.0, 5.0),
            end: Point::mm(10.0, 6.0),
            width: Nm::from_um(200),
        };
        let via_n1 = pcb_core::Via {
            net: n1,
            position: Point::mm(7.0, 7.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: pcb_core::LayerId(0),
            end_layer: pcb_core::LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let via_n2 = pcb_core::Via {
            net: n2,
            position: Point::mm(12.0, 7.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(250),
            start_layer: pcb_core::LayerId(0),
            end_layer: pcb_core::LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };

        // Case A: allow_ripup = false, skip_nets empty -> all existing tracks/vias become locked.
        let seed_no_ripup = RouteSeed {
            existing_tracks: vec![track_n1.clone()],
            existing_vias: vec![via_n1.clone()],
            allow_ripup: false,
            ..Default::default()
        };
        let idx_a = StaticIndex::build(&board, &seed_no_ripup).expect("valid index A");
        assert!(idx_a.outline_poly().is_some());
        assert_eq!(idx_a.max_pad_drill_nm(), 800_000);
        assert_eq!(idx_a.max_locked_via_drill_nm(), 300_000);
        assert_eq!(idx_a.locked_tracks().len(), 1);
        assert_eq!(idx_a.locked_vias().len(), 1);

        // Verify exact odd-width ceiling half-width (126 nm) in locked_track_trees[0].
        let mut hits = Vec::new();
        idx_a.locked_track_trees()[0].query(
            Rect::new(
                Point::nm(5_000_126, 5_000_000),
                Point::nm(5_000_200, 6_000_000),
            ),
            |i| hits.push(i),
        );
        assert_eq!(hits, vec![0]);

        hits.clear();
        idx_a.locked_track_trees()[0].query(
            Rect::new(
                Point::nm(5_000_127, 5_000_000),
                Point::nm(5_000_200, 6_000_000),
            ),
            |i| hits.push(i),
        );
        assert!(hits.is_empty());

        // Case B: allow_ripup = true, skip_nets = [n1] -> skipped net n1 and <2-pad net n_single
        // enter static index; 2-pad non-skipped net n2 stays ripupable.
        let track_single = pcb_core::Track {
            net: n_single,
            layer: pcb_core::LayerId(0),
            start: Point::mm(15.0, 5.0),
            end: Point::mm(15.0, 6.0),
            width: Nm::from_um(200),
        };
        let via_single = pcb_core::Via {
            net: n_single,
            position: Point::mm(16.0, 7.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(250),
            start_layer: pcb_core::LayerId(0),
            end_layer: pcb_core::LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let seed_skip_n1 = RouteSeed {
            existing_tracks: vec![track_n1, track_n2, track_single],
            existing_vias: vec![via_n1, via_n2, via_single],
            allow_ripup: true,
            skip_nets: vec![n1],
            ..Default::default()
        };
        let idx_b = StaticIndex::build(&board, &seed_skip_n1).expect("valid index B");
        let locked_track_nets: Vec<NetId> = idx_b
            .locked_tracks()
            .iter()
            .map(|it| it.track.net)
            .collect();
        let locked_via_nets: Vec<NetId> = idx_b.locked_vias().iter().map(|iv| iv.via.net).collect();
        assert_eq!(locked_track_nets, vec![n1, n_single]);
        assert_eq!(locked_via_nets, vec![n1, n_single]);
    }

    #[test]
    fn static_index_effective_clearance_matches_board_across_uniform_dense_and_overflow_nets() {
        // 1. Uniform clearance fast path (no per-net overrides).
        let mut b_uniform = Board::builder("clr_uniform", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let u1 = b_uniform.add_net("U1");
        let u2 = b_uniform.add_net("U2");
        let mut board_u = b_uniform.build();
        board_u.rules.clearance = Nm::from_um(200);
        board_u.rules.min_clearance = Some(Nm::from_um(250));
        let idx_u = StaticIndex::build(&board_u, &RouteSeed::default()).expect("uniform index");
        assert_eq!(idx_u.uniform_clearance_nm, Some(250_000));
        assert!(idx_u.net_clearances.is_empty());
        assert!(idx_u.net_clearances_overflow.is_empty());
        assert_eq!(idx_u.effective_clearance_nm(Some(u1), Some(u2)), 250_000);
        assert_eq!(idx_u.effective_clearance_nm(Some(u1), None), 250_000);

        // 2. Per-net overrides including smaller-than-default, larger-than-default, and exact
        //    dense/overflow boundary (`65_536`).
        let mut b_var = Board::builder("clr_var", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let n_default = b_var.add_net("DEF");
        let n_wide = b_var.add_net("HV");
        let n_narrow = b_var.add_net("FINE");
        let mut board_v = b_var.build();
        board_v.rules.clearance = Nm::from_um(200);
        board_v.rules.min_clearance = Some(Nm::from_um(150));
        board_v
            .nets
            .iter_mut()
            .find(|n| n.id == n_wide)
            .unwrap()
            .clearance = Some(Nm::from_um(400));
        board_v
            .nets
            .iter_mut()
            .find(|n| n.id == n_narrow)
            .unwrap()
            .clearance = Some(Nm::from_um(100)); // clamped by min_clearance=150um
        let n_boundary = NetId(65_536);
        board_v.nets.push(pcb_core::Net {
            id: n_boundary,
            name: "BOUNDARY_ID".to_string(),
            trace_width: None,
            min_trace_width: None,
            clearance: Some(Nm::from_um(350)),
            via_diameter: None,
            via_drill: None,
        });

        let idx_v = StaticIndex::build(&board_v, &RouteSeed::default()).expect("variable index");
        assert_eq!(idx_v.uniform_clearance_nm, None);
        assert_eq!(idx_v.net_clearances.len(), (n_narrow.0 as usize) + 1);
        assert_eq!(idx_v.net_clearances[n_wide.0 as usize], 400_000);
        assert!(!idx_v.net_clearances_overflow.contains_key(&n_wide));
        assert_eq!(
            idx_v.net_clearances_overflow.get(&n_boundary),
            Some(&350_000)
        );
        let probes = [
            None,
            Some(n_default),
            Some(n_wide),
            Some(n_narrow),
            Some(NetId(idx_v.net_clearances.len() as u32)),
            Some(n_boundary),
            Some(NetId(99_999)),
        ];
        for a in probes {
            for b in probes {
                assert_eq!(
                    idx_v.effective_clearance_nm(a, b),
                    board_v.effective_clearance(a, b).0,
                    "mismatch for ({a:?}, {b:?})"
                );
            }
        }
        assert_eq!(idx_v.max_board_clearance_nm(), 400_000);
    }

    #[test]
    fn static_index_reports_min_hole_clearance_and_min_hole_to_hole() {
        let mut board = Board::builder("hole_rules", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
        let idx_none = StaticIndex::build(&board, &RouteSeed::default()).expect("idx_none");
        assert_eq!(idx_none.min_hole_clearance_nm(), 0);
        assert_eq!(idx_none.min_hole_to_hole_nm(), 0);

        board.rules.min_hole_clearance = Some(Nm::from_um(500));
        board.rules.min_hole_to_hole = Some(Nm::from_um(400));
        let idx_set = StaticIndex::build(&board, &RouteSeed::default()).expect("idx_set");
        assert_eq!(idx_set.min_hole_clearance_nm(), 500_000);
        assert_eq!(idx_set.min_hole_to_hole_nm(), 400_000);
    }
}
