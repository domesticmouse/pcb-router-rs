use std::collections::BinaryHeap;
use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_indexed_board_margin_closest_nm, point_to_keepout_distance_nm,
    point_to_outline_margin_nm, segment_to_keepout_distance_nm, segment_to_outline_margin_nm,
    segment_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedPolygon};
use pcb_core::{Board, NetId, Nm, Point, Rect, RouteError, Segment};

use crate::GridConfig;
use crate::astar::HeapItem;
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

/// A resolved pad entry cell recorded on a routed net for contact-only off-grid stub emission.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct ResolvedPadEntry {
    pub(crate) pad_idx: usize,
    pub(crate) cell_idx: usize,
    pub(crate) is_tier3: bool,
}

#[derive(Clone, Debug)]
pub(crate) struct NetRoute {
    pub(crate) net_id: NetId,
    /// Index into `GridEngine::rule_halos` for this net's `(trace_width, clearance)`.
    pub(crate) rule_idx: usize,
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
    /// Resolved legal pad-entry candidates for this net's pads (used by contact-only stub emission).
    pub(crate) pad_entries: Vec<ResolvedPadEntry>,
}

/// Precomputed base-anchored halo tables for a single distinct `(trace_width, clearance)` rule class.
///
/// Net `A` with `(w_A, c_A)` stamps against the board-minimum base rule `(base_w, base_c)`:
/// - `r_tt = w_A/2 + base_w/2 + c_A`
/// - `r_tv = w_A/2 + via_d/2 + c_A`
/// - `r_vt = via_d/2 + base_w/2 + c_A`
/// - `r_vv = via_d + c_A`
pub(crate) struct NetRuleHalos {
    pub(crate) trace_width: Nm,
    pub(crate) clearance: Nm,
    pub(crate) r_tt: f64,
    pub(crate) r_tv: f64,
    pub(crate) r_vt: f64,
    pub(crate) r_vv: f64,
    pub(crate) halo_tt: Vec<(i32, i32)>,
    pub(crate) halo_tv: Vec<(i32, i32)>,
    pub(crate) halo_vt: Vec<(i32, i32)>,
    pub(crate) halo_vv: Vec<(i32, i32)>,
    pub(crate) halo_slash_to_track: Vec<(i32, i32)>,
    pub(crate) halo_track_to_slash: Vec<(i32, i32)>,
    pub(crate) halo_bslash_to_track: Vec<(i32, i32)>,
    pub(crate) halo_track_to_bslash: Vec<(i32, i32)>,
    pub(crate) halo_slash_to_via: Vec<(i32, i32)>,
    pub(crate) halo_via_to_slash: Vec<(i32, i32)>,
    pub(crate) halo_bslash_to_via: Vec<(i32, i32)>,
    pub(crate) halo_via_to_bslash: Vec<(i32, i32)>,
}

impl NetRuleHalos {
    fn new(trace_width: Nm, clearance: Nm, base_w: Nm, via_d: Nm, pitch_f: f64) -> Self {
        let r_tt = trace_width.half_f64() + base_w.half_f64() + clearance.0 as f64;
        let r_tv = trace_width.half_f64() + via_d.half_f64() + clearance.0 as f64;
        let r_vt = via_d.half_f64() + base_w.half_f64() + clearance.0 as f64;
        let r_vv = via_d.0 as f64 + clearance.0 as f64;

        let halo_tt = build_disk_halo(r_tt, pitch_f);
        let halo_tv = build_disk_halo(r_tv, pitch_f);
        let halo_vt = build_disk_halo(r_vt, pitch_f);
        let halo_vv = build_disk_halo(r_vv, pitch_f);

        let halo_slash_to_track = build_diag_to_point_halo(r_tt, pitch_f, true);
        let halo_track_to_slash = invert_halo(&halo_slash_to_track);
        let halo_bslash_to_track = build_diag_to_point_halo(r_tt, pitch_f, false);
        let halo_track_to_bslash = invert_halo(&halo_bslash_to_track);

        let halo_slash_to_via = build_diag_to_point_halo(r_tv, pitch_f, true);
        let halo_bslash_to_via = build_diag_to_point_halo(r_tv, pitch_f, false);
        let halo_via_to_slash = invert_halo(&build_diag_to_point_halo(r_vt, pitch_f, true));
        let halo_via_to_bslash = invert_halo(&build_diag_to_point_halo(r_vt, pitch_f, false));

        Self {
            trace_width,
            clearance,
            r_tt,
            r_tv,
            r_vt,
            r_vv,
            halo_tt,
            halo_tv,
            halo_vt,
            halo_vv,
            halo_slash_to_track,
            halo_track_to_slash,
            halo_bslash_to_track,
            halo_track_to_bslash,
            halo_slash_to_via,
            halo_via_to_slash,
            halo_bslash_to_via,
            halo_via_to_bslash,
        }
    }

    fn heap_bytes(&self) -> usize {
        let entry = std::mem::size_of::<(i32, i32)>();
        (self.halo_tt.capacity()
            + self.halo_tv.capacity()
            + self.halo_vt.capacity()
            + self.halo_vv.capacity()
            + self.halo_slash_to_track.capacity()
            + self.halo_track_to_slash.capacity()
            + self.halo_bslash_to_track.capacity()
            + self.halo_track_to_bslash.capacity()
            + self.halo_slash_to_via.capacity()
            + self.halo_via_to_slash.capacity()
            + self.halo_bslash_to_via.capacity()
            + self.halo_via_to_bslash.capacity())
            * entry
    }
}

/// Positive outer annular halo offsets `[r_base(A), r_exact(A, B))` temporarily stamped
/// from already-routed net `A` when routing a wider or higher-clearance net `B`.
pub(crate) struct PairwiseAnnulusHalos {
    pub(crate) is_empty: bool,
    pub(crate) tt: Vec<(i32, i32)>,
    pub(crate) tv: Vec<(i32, i32)>,
    pub(crate) vt: Vec<(i32, i32)>,
    pub(crate) vv: Vec<(i32, i32)>,
    pub(crate) slash_to_track: Vec<(i32, i32)>,
    pub(crate) track_to_slash: Vec<(i32, i32)>,
    pub(crate) bslash_to_track: Vec<(i32, i32)>,
    pub(crate) track_to_bslash: Vec<(i32, i32)>,
    pub(crate) slash_to_via: Vec<(i32, i32)>,
    pub(crate) via_to_slash: Vec<(i32, i32)>,
    pub(crate) bslash_to_via: Vec<(i32, i32)>,
    pub(crate) via_to_bslash: Vec<(i32, i32)>,
}

impl PairwiseAnnulusHalos {
    fn new(a: &NetRuleHalos, b: &NetRuleHalos, via_d: Nm, pitch_f: f64) -> Self {
        let eff_c = a.clearance.max(b.clearance).0 as f64;
        let req_tt = a.trace_width.half_f64() + b.trace_width.half_f64() + eff_c;
        let req_tv = a.trace_width.half_f64() + via_d.half_f64() + eff_c;
        let req_vt = via_d.half_f64() + b.trace_width.half_f64() + eff_c;
        let req_vv = via_d.0 as f64 + eff_c;

        let tt = build_disk_annulus(a.r_tt, req_tt, pitch_f);
        let tv = build_disk_annulus(a.r_tv, req_tv, pitch_f);
        let vt = build_disk_annulus(a.r_vt, req_vt, pitch_f);
        let vv = build_disk_annulus(a.r_vv, req_vv, pitch_f);

        let slash_to_track = build_diag_to_point_annulus(a.r_tt, req_tt, pitch_f, true);
        let track_to_slash = invert_halo(&slash_to_track);
        let bslash_to_track = build_diag_to_point_annulus(a.r_tt, req_tt, pitch_f, false);
        let track_to_bslash = invert_halo(&bslash_to_track);

        let slash_to_via = build_diag_to_point_annulus(a.r_tv, req_tv, pitch_f, true);
        let bslash_to_via = build_diag_to_point_annulus(a.r_tv, req_tv, pitch_f, false);
        let via_to_slash = invert_halo(&build_diag_to_point_annulus(a.r_vt, req_vt, pitch_f, true));
        let via_to_bslash =
            invert_halo(&build_diag_to_point_annulus(a.r_vt, req_vt, pitch_f, false));

        let is_empty = tt.is_empty()
            && tv.is_empty()
            && vt.is_empty()
            && vv.is_empty()
            && slash_to_track.is_empty()
            && bslash_to_track.is_empty()
            && slash_to_via.is_empty()
            && bslash_to_via.is_empty()
            && via_to_slash.is_empty()
            && via_to_bslash.is_empty();

        Self {
            is_empty,
            tt,
            tv,
            vt,
            vv,
            slash_to_track,
            track_to_slash,
            bslash_to_track,
            track_to_bslash,
            slash_to_via,
            via_to_slash,
            bslash_to_via,
            via_to_bslash,
        }
    }

    fn heap_bytes(&self) -> usize {
        let entry = std::mem::size_of::<(i32, i32)>();
        (self.tt.capacity()
            + self.tv.capacity()
            + self.vt.capacity()
            + self.vv.capacity()
            + self.slash_to_track.capacity()
            + self.track_to_slash.capacity()
            + self.bslash_to_track.capacity()
            + self.track_to_bslash.capacity()
            + self.slash_to_via.capacity()
            + self.via_to_slash.capacity()
            + self.bslash_to_via.capacity()
            + self.via_to_bslash.capacity())
            * entry
    }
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
    /// Bit-packed static obstacle flags populated at base `board.rules.trace_width`.
    pub(crate) static_flags: Vec<u8>,
    /// Per-layer BVH of `tracks`-blocking keepouts for on-demand override & Tier-2 stub checks.
    pub(crate) track_keepout_trees: Vec<AabbTree>,
    /// Per-layer BVH of board pads for Tier-2 stub foreign-pad verification.
    pub(crate) pad_trees: Vec<AabbTree>,
    /// Pre-indexed non-rectangular outer board outline polygon (if any).
    pub(crate) outline_indexed: Option<IndexedPolygon<'a>>,
    /// Pre-indexed interior board cutouts (if any).
    pub(crate) cutouts_indexed: Vec<IndexedPolygon<'a>>,
    /// Minimum net trace width across all nets (anchor for asymmetric inter-net stamping).
    pub(crate) base_w: Nm,
    /// Minimum net clearance across all nets (anchor for asymmetric inter-net stamping).
    pub(crate) base_c: Nm,
    /// Maximum clearance across all nets (for conservative Tier-2 foreign-pad BVH query padding).
    pub(crate) max_clr: Nm,
    /// Cached base-anchored halos per distinct `(trace_width, clearance)` rule class.
    pub(crate) rule_halos: Vec<NetRuleHalos>,
    /// Cached pairwise outer annular deltas indexed `[rule_a][rule_b]`.
    pub(crate) pairwise_annuli: Vec<Vec<PairwiseAnnulusHalos>>,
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
    /// Temporary wide/HV outer-ring stamps recorded for exact rollback on net exit.
    pub(crate) temp_net_occ_t: Vec<u32>,
    pub(crate) temp_net_occ_v: Vec<u32>,
    pub(crate) temp_net_occ_slash: Vec<u32>,
    pub(crate) temp_net_occ_bslash: Vec<u32>,
    /// Reusable per-net stamping and congestion scratch buffers (`Vec<u32>`).
    pub(crate) stamped_t: Vec<u32>,
    pub(crate) stamped_v: Vec<u32>,
    pub(crate) stamped_slash: Vec<u32>,
    pub(crate) stamped_bslash: Vec<u32>,
    pub(crate) congested_cells: Vec<u32>,
    pub(crate) congested_diag: Vec<u32>,
    /// Accumulated PathFinder history cost at `idx` (tracks and vias).
    pub(crate) history: Vec<u32>,
    /// Accumulated PathFinder history cost for diagonal steps in unit square `sq`.
    pub(crate) history_diag: Vec<u32>,
    /// Reusable A* open-set binary heap (`HeapItem` packed to 16 B with `idx: u32`).
    pub(crate) heap: BinaryHeap<HeapItem>,
    /// Reusable A* scratch buffers (`parent` packed to `u32`, sentinel `u32::MAX`).
    pub(crate) g_score: Vec<u32>,
    pub(crate) parent: Vec<u32>,
    pub(crate) seen_gen: Vec<u32>,
    pub(crate) cur_gen: u32,
    /// Generation-stamped multi-pin tree membership table (`tree_gen[id] == tree_epoch`).
    pub(crate) tree_gen: Vec<u32>,
    pub(crate) tree_epoch: u32,
    /// Deterministic counter of initial A* heap seeds pushed across `astar_search_to_tree` calls.
    #[cfg(test)]
    pub(crate) total_astar_heap_seeds: u64,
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

        // Minimum-base anchor across all nets so every net satisfies w_A >= base_w, c_A >= base_c.
        let mut base_w = board.rules.trace_width;
        let mut base_c = board.rules.clearance;
        let mut max_clr = board.rules.clearance;
        let mut distinct_rules: Vec<(Nm, Nm)> =
            vec![(board.rules.trace_width, board.rules.clearance)];
        for net in &board.nets {
            let w = board.effective_trace_width(net.id);
            let c = board.effective_clearance(Some(net.id), None);
            base_w = base_w.min(w);
            base_c = base_c.min(c);
            max_clr = max_clr.max(c);
            if !distinct_rules.contains(&(w, c)) {
                distinct_rules.push((w, c));
            }
        }
        let via_d = board.rules.via_diameter;
        let pitch_f = pitch as f64;

        let rule_halos: Vec<NetRuleHalos> = distinct_rules
            .iter()
            .map(|&(w, c)| NetRuleHalos::new(w, c, base_w, via_d, pitch_f))
            .collect();
        let pairwise_annuli: Vec<Vec<PairwiseAnnulusHalos>> = rule_halos
            .iter()
            .map(|a| {
                rule_halos
                    .iter()
                    .map(|b| PairwiseAnnulusHalos::new(a, b, via_d, pitch_f))
                    .collect()
            })
            .collect();

        let mut halo_via_drill = build_disk_halo(board.rules.via_drill.0 as f64, pitch_f);
        halo_via_drill.retain(|&(dx, dy)| dx != 0 || dy != 0);

        // Build per-layer BVHs for tracks-blocking keepouts and pads (for on-demand override & Tier-2 stub checks).
        let mut ko_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl as usize];
        for (ki, ko) in board.keepouts.iter().enumerate() {
            if !ko.restrictions.tracks {
                continue;
            }
            let entry = AabbEntry {
                bbox: ko.rect,
                index: ki as u32,
            };
            for l in 0..nl {
                if ko.layers.contains(board.layers[l as usize].id) {
                    ko_entries_by_layer[l as usize].push(entry);
                }
            }
        }
        let track_keepout_trees: Vec<AabbTree> = ko_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();

        let mut pad_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl as usize];
        for (pi, pad) in board.pads.iter().enumerate() {
            let entry = AabbEntry {
                bbox: pad.bbox(),
                index: pi as u32,
            };
            for l in 0..nl {
                if pad.layers.contains(board.layers[l as usize].id) {
                    pad_entries_by_layer[l as usize].push(entry);
                }
            }
        }
        let pad_trees: Vec<AabbTree> = pad_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();

        let outline_indexed = board.outline_polygon.as_ref().map(IndexedPolygon::new);
        let cutouts_indexed: Vec<IndexedPolygon<'a>> =
            board.cutouts.iter().map(IndexedPolygon::new).collect();

        let pad_obstacles = PadObstacleGrid::new(geom, board)?;

        let mut engine = Self {
            board,
            cfg,
            geom,
            pad_obstacles,
            static_flags: vec![0; total],
            track_keepout_trees,
            pad_trees,
            outline_indexed,
            cutouts_indexed,
            base_w,
            base_c,
            max_clr,
            rule_halos,
            pairwise_annuli,
            halo_via_drill,
            occ_track: vec![0; total],
            occ_via: vec![0; total],
            occ_diag_slash: vec![0; total],
            occ_diag_bslash: vec![0; total],
            temp_net_occ_t: Vec::new(),
            temp_net_occ_v: Vec::new(),
            temp_net_occ_slash: Vec::new(),
            temp_net_occ_bslash: Vec::new(),
            stamped_t: Vec::new(),
            stamped_v: Vec::new(),
            stamped_slash: Vec::new(),
            stamped_bslash: Vec::new(),
            congested_cells: Vec::new(),
            congested_diag: Vec::new(),
            history: vec![0; total],
            history_diag: vec![0; total],
            heap: BinaryHeap::new(),
            g_score: vec![u32::MAX; total],
            parent: vec![u32::MAX; total],
            seen_gen: vec![0; total],
            cur_gen: 0,
            tree_gen: vec![0; total],
            tree_epoch: 0,
            #[cfg(test)]
            total_astar_heap_seeds: 0,
        };

        // Populate static_flags at base `board.rules.trace_width` (not global max_trace_w).
        engine.populate_static_obstacles(board.rules.trace_width, via_d);
        Ok(engine)
    }

    #[inline]
    pub(crate) fn next_tree_epoch(&mut self) -> u32 {
        self.tree_epoch = self.tree_epoch.wrapping_add(1);
        if self.tree_epoch == 0 {
            self.tree_gen.fill(0);
            self.tree_epoch = 1;
        }
        self.tree_epoch
    }

    #[inline]
    pub(crate) fn rule_index_for_net(&self, net_id: NetId) -> usize {
        let w = self.board.effective_trace_width(net_id);
        let c = self.board.effective_clearance(Some(net_id), None);
        self.rule_halos
            .iter()
            .position(|r| r.trace_width == w && r.clearance == c)
            .unwrap_or(0)
    }

    #[inline]
    pub(crate) fn is_wide_or_hv_rule(&self, rule_idx: usize) -> bool {
        let r = &self.rule_halos[rule_idx];
        r.trace_width > self.base_w || r.clearance > self.base_c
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

    /// Per-net static track-cell blocking check (board edges/cutouts + `tracks`-blocking keepouts).
    ///
    /// Uses `static_flags` in `O(1)` when `active_w == board.rules.trace_width`, and runs
    /// monotonicity-filtered on-demand `pcb_core::spatial` checks for wider or neckdown nets.
    #[inline]
    pub(crate) fn is_track_cell_statically_blocked(
        &self,
        x: u32,
        y: u32,
        l: u8,
        idx: usize,
        active_w: Nm,
    ) -> bool {
        let base_flag = self.is_static_track_blocked(idx);
        let base_w = self.board.rules.trace_width;
        if active_w == base_w {
            return base_flag;
        }
        if active_w > base_w {
            if base_flag {
                return true;
            }
        } else if !base_flag {
            return false;
        }
        let pt = self.cell_point(x, y);
        let half_t = active_w.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        let margin = if self.outline_indexed.is_none() && self.cutouts_indexed.is_empty() {
            point_to_outline_margin_nm(pt, self.board.outline)
        } else {
            point_to_indexed_board_margin_closest_nm(
                pt,
                self.board,
                self.outline_indexed.as_ref(),
                &self.cutouts_indexed,
            )
            .margin_nm
        };
        if margin < edge_t {
            return true;
        }
        let q = Rect::from_center_size(pt, active_w + Nm(4), active_w + Nm(4));
        self.track_keepout_trees[l as usize]
            .query_while(q, |ki| {
                let ko = &self.board.keepouts[ki as usize];
                if point_to_keepout_distance_nm(pt, ko) < half_t {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// Per-net static diagonal-edge blocking check (non-rectangular board edges/cutouts +
    /// `tracks`-blocking keepouts).
    #[inline]
    pub(crate) fn is_diag_statically_blocked(
        &self,
        sx: u32,
        sy: u32,
        l: u8,
        sq: usize,
        is_slash: bool,
        active_w: Nm,
    ) -> bool {
        let base_flag = self.is_static_diag_blocked(sq, is_slash);
        let base_w = self.board.rules.trace_width;
        if active_w == base_w {
            return base_flag;
        }
        if active_w > base_w {
            if base_flag {
                return true;
            }
        } else if !base_flag {
            return false;
        }
        let seg = if is_slash {
            Segment::new(self.cell_point(sx, sy), self.cell_point(sx + 1, sy + 1))
        } else {
            Segment::new(self.cell_point(sx + 1, sy), self.cell_point(sx, sy + 1))
        };
        let half_t = active_w.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        if (self.outline_indexed.is_some() || !self.cutouts_indexed.is_empty())
            && !self.is_segment_board_margin_at_least(seg, edge_t)
        {
            return true;
        }
        let q = seg.bbox().expand(Nm(active_w.half().0 + 4));
        self.track_keepout_trees[l as usize]
            .query_while(q, |ki| {
                let ko = &self.board.keepouts[ki as usize];
                if segment_to_keepout_distance_nm(seg, ko) < half_t {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// BVH-accelerated check that `segment_to_board_margin_nm(seg, board) >= min_margin_nm`.
    pub(crate) fn is_segment_board_margin_at_least(
        &self,
        seg: Segment,
        min_margin_nm: f64,
    ) -> bool {
        if self.outline_indexed.is_none() && self.cutouts_indexed.is_empty() {
            return segment_to_outline_margin_nm(seg, self.board.outline) >= min_margin_nm;
        }
        let ma = point_to_indexed_board_margin_closest_nm(
            seg.start,
            self.board,
            self.outline_indexed.as_ref(),
            &self.cutouts_indexed,
        )
        .margin_nm;
        if ma < min_margin_nm {
            return false;
        }
        let mb = point_to_indexed_board_margin_closest_nm(
            seg.end,
            self.board,
            self.outline_indexed.as_ref(),
            &self.cutouts_indexed,
        )
        .margin_nm;
        if mb < min_margin_nm {
            return false;
        }
        let pad = Nm((min_margin_nm.ceil() as i64).max(0).saturating_add(2));
        let q = seg.bbox().expand(pad);
        for bpoly in self.outline_indexed.iter().chain(&self.cutouts_indexed) {
            let hit = bpoly
                .query_edges_while(q, |edge| {
                    if segment_to_segment_distance_nm(seg, edge) < min_margin_nm {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if hit {
                return false;
            }
        }
        true
    }

    /// Deterministic structural heap usage across all owned buffers in bytes.
    pub(crate) fn heap_bytes(&self) -> usize {
        let rule_halos_bytes: usize = self.rule_halos.iter().map(NetRuleHalos::heap_bytes).sum();
        let annuli_bytes: usize = self
            .pairwise_annuli
            .iter()
            .flat_map(|row| row.iter())
            .map(PairwiseAnnulusHalos::heap_bytes)
            .sum();
        let keepout_trees_bytes: usize = self
            .track_keepout_trees
            .iter()
            .map(AabbTree::heap_bytes)
            .sum();
        let pad_trees_bytes: usize = self.pad_trees.iter().map(AabbTree::heap_bytes).sum();
        let outline_bytes = self
            .outline_indexed
            .as_ref()
            .map_or(0, IndexedPolygon::heap_bytes);
        let cutouts_bytes: usize = self
            .cutouts_indexed
            .iter()
            .map(IndexedPolygon::heap_bytes)
            .sum();

        self.pad_obstacles.heap_bytes()
            + self.static_flags.capacity() * std::mem::size_of::<u8>()
            + self.rule_halos.capacity() * std::mem::size_of::<NetRuleHalos>()
            + rule_halos_bytes
            + annuli_bytes
            + keepout_trees_bytes
            + pad_trees_bytes
            + outline_bytes
            + cutouts_bytes
            + self.halo_via_drill.capacity() * std::mem::size_of::<(i32, i32)>()
            + self.occ_track.capacity() * std::mem::size_of::<u16>()
            + self.occ_via.capacity() * std::mem::size_of::<u16>()
            + self.occ_diag_slash.capacity() * std::mem::size_of::<u16>()
            + self.occ_diag_bslash.capacity() * std::mem::size_of::<u16>()
            + self.temp_net_occ_t.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_occ_v.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_occ_slash.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_occ_bslash.capacity() * std::mem::size_of::<u32>()
            + self.stamped_t.capacity() * std::mem::size_of::<u32>()
            + self.stamped_v.capacity() * std::mem::size_of::<u32>()
            + self.stamped_slash.capacity() * std::mem::size_of::<u32>()
            + self.stamped_bslash.capacity() * std::mem::size_of::<u32>()
            + self.congested_cells.capacity() * std::mem::size_of::<u32>()
            + self.congested_diag.capacity() * std::mem::size_of::<u32>()
            + self.history.capacity() * std::mem::size_of::<u32>()
            + self.history_diag.capacity() * std::mem::size_of::<u32>()
            + self.heap.capacity() * std::mem::size_of::<HeapItem>()
            + self.g_score.capacity() * std::mem::size_of::<u32>()
            + self.parent.capacity() * std::mem::size_of::<u32>()
            + self.seen_gen.capacity() * std::mem::size_of::<u32>()
            + self.tree_gen.capacity() * std::mem::size_of::<u32>()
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

    /// Stamp (+1) or unstamp (-1) a routed net's base-anchored clearance halos into the
    /// PathFinder occupancy grids using its per-net `(trace_width, clearance)` halo table.
    pub(crate) fn stamp_net(&mut self, route: &NetRoute, delta: i32) {
        let apply = |grid: &mut [u16], idx: usize, delta: i32| {
            if delta > 0 {
                grid[idx] = grid[idx].saturating_add(1);
            } else {
                grid[idx] = grid[idx].saturating_sub(1);
            }
        };

        let geom = self.geom;
        let halos = &self.rule_halos[route.rule_idx];

        self.stamped_t.clear();
        self.stamped_v.clear();
        self.stamped_slash.clear();
        self.stamped_bslash.clear();

        for &idx in &route.track_cells {
            let c = geom.cell_of(idx);
            for &(dx, dy) in &halos.halo_tt {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    self.stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &halos.halo_tv {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    self.stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &halos.halo_track_to_slash {
                if let Some((sx, sy)) = geom.offset_diag_xy(c.x, c.y, dx, dy) {
                    self.stamped_slash.push(geom.idx(sx, sy, c.l) as u32);
                }
            }
            for &(dx, dy) in &halos.halo_track_to_bslash {
                if let Some((sx, sy)) = geom.offset_diag_xy(c.x, c.y, dx, dy) {
                    self.stamped_bslash.push(geom.idx(sx, sy, c.l) as u32);
                }
            }
        }

        for &sq in &route.diag_slash_cells {
            self.stamped_slash.push(sq as u32);
            self.stamped_bslash.push(sq as u32);
            let c = geom.cell_of(sq);
            for &(dx, dy) in &halos.halo_slash_to_track {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    self.stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &halos.halo_slash_to_via {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    self.stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
        }

        for &sq in &route.diag_bslash_cells {
            self.stamped_slash.push(sq as u32);
            self.stamped_bslash.push(sq as u32);
            let c = geom.cell_of(sq);
            for &(dx, dy) in &halos.halo_bslash_to_track {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    self.stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &halos.halo_bslash_to_via {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    self.stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
        }

        for &(vx, vy, l_lo, l_hi) in &route.vias {
            for l in l_lo..=l_hi {
                for &(dx, dy) in &halos.halo_vt {
                    if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                        self.stamped_t.push(geom.idx(nx, ny, l) as u32);
                    }
                }
                for &(dx, dy) in &halos.halo_vv {
                    if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                        self.stamped_v.push(geom.idx(nx, ny, l) as u32);
                    }
                }
                for &(dx, dy) in &halos.halo_via_to_slash {
                    if let Some((sx, sy)) = geom.offset_diag_xy(vx, vy, dx, dy) {
                        self.stamped_slash.push(geom.idx(sx, sy, l) as u32);
                    }
                }
                for &(dx, dy) in &halos.halo_via_to_bslash {
                    if let Some((sx, sy)) = geom.offset_diag_xy(vx, vy, dx, dy) {
                        self.stamped_bslash.push(geom.idx(sx, sy, l) as u32);
                    }
                }
            }
        }

        self.stamped_t.sort_unstable();
        self.stamped_t.dedup();
        for &id in &self.stamped_t {
            apply(&mut self.occ_track, id as usize, delta);
        }

        self.stamped_v.sort_unstable();
        self.stamped_v.dedup();
        for &id in &self.stamped_v {
            apply(&mut self.occ_via, id as usize, delta);
        }

        self.stamped_slash.sort_unstable();
        self.stamped_slash.dedup();
        for &sq in &self.stamped_slash {
            apply(&mut self.occ_diag_slash, sq as usize, delta);
        }

        self.stamped_bslash.sort_unstable();
        self.stamped_bslash.dedup();
        for &sq in &self.stamped_bslash {
            apply(&mut self.occ_diag_bslash, sq as usize, delta);
        }
    }

    /// Temporarily stamp the positive outer annular deltas `[r_base(A), r_exact(A, B))`
    /// from all currently routed nets `A != skip_slot` into `occ_*` before checking conflicts
    /// or routing a wider / higher-clearance net `B` (`active_rule_idx`).
    ///
    /// Must be paired with [`Self::rollback_wide_net_deltas`] on every exit path.
    pub(crate) fn apply_wide_net_deltas(
        &mut self,
        routes: &[Option<NetRoute>],
        skip_slot: usize,
        active_rule_idx: usize,
    ) {
        debug_assert!(self.temp_net_occ_t.is_empty());
        debug_assert!(self.temp_net_occ_v.is_empty());
        debug_assert!(self.temp_net_occ_slash.is_empty());
        debug_assert!(self.temp_net_occ_bslash.is_empty());

        if !self.is_wide_or_hv_rule(active_rule_idx) {
            return;
        }

        let geom = self.geom;

        for (slot, maybe_route) in routes.iter().enumerate() {
            if slot == skip_slot {
                continue;
            }
            let Some(other) = maybe_route else {
                continue;
            };
            let ann = &self.pairwise_annuli[other.rule_idx][active_rule_idx];
            if ann.is_empty {
                continue;
            }

            // Reuse hoisted `stamped_*` scratch vectors for per-net deduplication.
            self.stamped_t.clear();
            self.stamped_v.clear();
            self.stamped_slash.clear();
            self.stamped_bslash.clear();

            for &idx in &other.track_cells {
                let c = geom.cell_of(idx);
                for &(dx, dy) in &ann.tt {
                    if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                        self.stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                    }
                }
                for &(dx, dy) in &ann.tv {
                    if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                        self.stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                    }
                }
                for &(dx, dy) in &ann.track_to_slash {
                    if let Some((sx, sy)) = geom.offset_diag_xy(c.x, c.y, dx, dy) {
                        self.stamped_slash.push(geom.idx(sx, sy, c.l) as u32);
                    }
                }
                for &(dx, dy) in &ann.track_to_bslash {
                    if let Some((sx, sy)) = geom.offset_diag_xy(c.x, c.y, dx, dy) {
                        self.stamped_bslash.push(geom.idx(sx, sy, c.l) as u32);
                    }
                }
            }

            for &sq in &other.diag_slash_cells {
                let c = geom.cell_of(sq);
                for &(dx, dy) in &ann.slash_to_track {
                    if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                        self.stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                    }
                }
                for &(dx, dy) in &ann.slash_to_via {
                    if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                        self.stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                    }
                }
            }

            for &sq in &other.diag_bslash_cells {
                let c = geom.cell_of(sq);
                for &(dx, dy) in &ann.bslash_to_track {
                    if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                        self.stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                    }
                }
                for &(dx, dy) in &ann.bslash_to_via {
                    if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                        self.stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                    }
                }
            }

            for &(vx, vy, l_lo, l_hi) in &other.vias {
                for l in l_lo..=l_hi {
                    for &(dx, dy) in &ann.vt {
                        if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                            self.stamped_t.push(geom.idx(nx, ny, l) as u32);
                        }
                    }
                    for &(dx, dy) in &ann.vv {
                        if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                            self.stamped_v.push(geom.idx(nx, ny, l) as u32);
                        }
                    }
                    for &(dx, dy) in &ann.via_to_slash {
                        if let Some((sx, sy)) = geom.offset_diag_xy(vx, vy, dx, dy) {
                            self.stamped_slash.push(geom.idx(sx, sy, l) as u32);
                        }
                    }
                    for &(dx, dy) in &ann.via_to_bslash {
                        if let Some((sx, sy)) = geom.offset_diag_xy(vx, vy, dx, dy) {
                            self.stamped_bslash.push(geom.idx(sx, sy, l) as u32);
                        }
                    }
                }
            }

            self.stamped_t.sort_unstable();
            self.stamped_t.dedup();
            for &id in &self.stamped_t {
                self.occ_track[id as usize] = self.occ_track[id as usize].saturating_add(1);
                self.temp_net_occ_t.push(id);
            }

            self.stamped_v.sort_unstable();
            self.stamped_v.dedup();
            for &id in &self.stamped_v {
                self.occ_via[id as usize] = self.occ_via[id as usize].saturating_add(1);
                self.temp_net_occ_v.push(id);
            }

            self.stamped_slash.sort_unstable();
            self.stamped_slash.dedup();
            for &sq in &self.stamped_slash {
                self.occ_diag_slash[sq as usize] =
                    self.occ_diag_slash[sq as usize].saturating_add(1);
                self.temp_net_occ_slash.push(sq);
            }

            self.stamped_bslash.sort_unstable();
            self.stamped_bslash.dedup();
            for &sq in &self.stamped_bslash {
                self.occ_diag_bslash[sq as usize] =
                    self.occ_diag_bslash[sq as usize].saturating_add(1);
                self.temp_net_occ_bslash.push(sq);
            }
        }
    }

    /// Exact rollback of all temporary stamps applied by [`Self::apply_wide_net_deltas`].
    pub(crate) fn rollback_wide_net_deltas(&mut self) {
        for id in self.temp_net_occ_t.drain(..) {
            self.occ_track[id as usize] = self.occ_track[id as usize].saturating_sub(1);
        }
        for id in self.temp_net_occ_v.drain(..) {
            self.occ_via[id as usize] = self.occ_via[id as usize].saturating_sub(1);
        }
        for sq in self.temp_net_occ_slash.drain(..) {
            self.occ_diag_slash[sq as usize] = self.occ_diag_slash[sq as usize].saturating_sub(1);
        }
        for sq in self.temp_net_occ_bslash.drain(..) {
            self.occ_diag_bslash[sq as usize] = self.occ_diag_bslash[sq as usize].saturating_sub(1);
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

/// Precompute integer grid offsets `(dx, dy)` lying strictly in the outer annulus
/// `[inner_nm, outer_nm)` such that `build_disk_halo(inner) ⊔ build_disk_annulus(inner, outer)
/// == build_disk_halo(outer)`.
pub(crate) fn build_disk_annulus(inner_nm: f64, outer_nm: f64, pitch_nm: f64) -> Vec<(i32, i32)> {
    if outer_nm <= inner_nm + 1e-6 {
        return Vec::new();
    }
    let r = (outer_nm / pitch_nm).ceil() as i32;
    let inner_sq = inner_nm * inner_nm;
    let outer_sq = outer_nm * outer_nm;
    let mut offsets = Vec::new();
    for dy in -r..=r {
        for dx in -r..=r {
            let dist_sq = ((dx as f64) * pitch_nm).powi(2) + ((dy as f64) * pitch_nm).powi(2);
            if dist_sq + 1.0 >= inner_sq && dist_sq + 1.0 < outer_sq {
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
    build_diag_to_point_annulus(0.0, required_nm, pitch_nm, is_slash)
}

/// Precompute integer offsets `(dx, dy)` from a diagonal unit square `(sx, sy)` to a grid point
/// `(sx + dx, sy + dy)` whose exact Euclidean distance to the unit diagonal segment lies in
/// `[inner_nm, outer_nm)`.
pub(crate) fn build_diag_to_point_annulus(
    inner_nm: f64,
    outer_nm: f64,
    pitch_nm: f64,
    is_slash: bool,
) -> Vec<(i32, i32)> {
    if outer_nm <= inner_nm + 1e-6 {
        return Vec::new();
    }
    let r = (outer_nm / pitch_nm).ceil() as i32 + 1;
    let inner_sq = inner_nm * inner_nm;
    let outer_sq = outer_nm * outer_nm;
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
            let above_inner = inner_nm <= 0.0 || dist_sq + 1.0 >= inner_sq;
            if above_inner && dist_sq + 1.0 < outer_sq {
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
            rule_idx: engine.rule_index_for_net(n1),
            paths: vec![],
            track_cells: vec![engine.idx(6, 6, 0), engine.idx(7, 7, 0)],
            diag_slash_cells: vec![sq],
            diag_bslash_cells: vec![],
            vias: vec![],
            pad_entries: vec![],
        };
        let r_bslash = NetRoute {
            net_id: n2,
            rule_idx: engine.rule_index_for_net(n2),
            paths: vec![],
            track_cells: vec![engine.idx(7, 6, 0), engine.idx(6, 7, 0)],
            diag_slash_cells: vec![],
            diag_bslash_cells: vec![sq],
            vias: vec![],
            pad_entries: vec![],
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
