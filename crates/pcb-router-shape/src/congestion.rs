//! Decoupled PathFinder negotiated congestion: live geometric present congestion,
//! sparse `0.5 mm` per-layer spatial history map ([`SparseHistoryMap`]), exact conflict
//! detection, and 1-hop stagnation neighbor discovery (ADR-0015 / #176, #179, #185).

use std::mem::size_of;

use pcb_core::distance::{point_to_segment_distance_nm, segment_to_segment_distance_nm};
use pcb_core::{DebugLayer, DebugPrimitive, NetId, Nm, Point, Rect, Segment};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::astar::{DynamicCostHook, DynamicEval};
use crate::pour_penalties::{PourCrossScratch, PourPenalties};
use crate::spatial::{CoarseBinGrid, DynTrackId, DynViaId, DynamicSpatialIndex, StaticIndex};

/// Sparse spatial history cell pitch (`0.5 mm` = `500_000 nm`, ADR-0015 / #176).
pub const HISTORY_CELL_PITCH_NM: i64 = 500_000;

/// Base present-congestion penalty for a track crossing a foreign dynamic track or via
/// (`1.0 mm`, ADR-0015 / #176).
pub const CROSSING_BASE_NM: u64 = 1_000_000;

/// Base present-congestion penalty for a via conflicting with a foreign dynamic track or via
/// (`2.0 mm`, ADR-0015 / #176).
pub const VIA_CONFLICT_BASE_NM: u64 = 2_000_000;

/// Base historical congestion increment (`0.50 mm`, ADR-0015 / #176).
pub const HISTORY_INC_BASE_NM: u64 = 500_000;

/// Per-iteration historical congestion step (`0.25 mm`, ADR-0015 / #176).
pub const HISTORY_INC_STEP_NM: u64 = 250_000;

/// Radius (`2.0 mm`) around persistent conflicts for 1-hop neighbor rip-up during stagnation
/// recovery (ADR-0015 / #176).
pub const STAGNATION_NEIGHBOR_RADIUS_NM: i64 = 2_000_000;

/// Scale a base present-congestion penalty by `present_scale(iter) = (4 + 3 * (iter - 1)) / 4`
/// (`1.0×` on iteration 1, `+0.75×` per iteration, exact integer arithmetic).
#[inline]
pub fn scale_present_cost(base_nm: u64, iteration: u32) -> u64 {
    let step = iteration.saturating_sub(1) as u128;
    let num = 4u128 + 3u128 * step;
    let scaled = (base_nm as u128).saturating_mul(num) / 4;
    u64::try_from(scaled).unwrap_or(u64::MAX)
}

/// Compute the per-cell historical congestion increment for 1-based `iteration`:
/// `0.50 mm + iter * 0.25 mm` (`0.75 mm` on iter 1, `+0.25 mm`/iter), doubled (`2×`) when
/// `stagnation_boost` is active (ADR-0015 / #176).
#[inline]
pub const fn history_increment_nm(iteration: u32, stagnation_boost: bool) -> u64 {
    let base =
        HISTORY_INC_BASE_NM.saturating_add(HISTORY_INC_STEP_NM.saturating_mul(iteration as u64));
    if stagnation_boost {
        base.saturating_mul(2)
    } else {
        base
    }
}

/// O(1) axis-projected overlap span between candidate segment `cand` and foreign segment `other`
/// with required centerline separation `req_center_dist_nm`, clamped to `[0, cand.length]`.
#[inline]
pub fn track_track_overlap_span_nm(cand: Segment, other: Segment, req_center_dist_nm: f64) -> u64 {
    let dx = (cand.end.x.0 - cand.start.x.0) as f64;
    let dy = (cand.end.y.0 - cand.start.y.0) as f64;
    let len = dx.hypot(dy);
    if len <= 0.0 {
        return 0;
    }
    let inv_len = 1.0 / len;
    let ux = dx * inv_len;
    let uy = dy * inv_len;
    let tc = (other.start.x.0 - cand.start.x.0) as f64 * ux
        + (other.start.y.0 - cand.start.y.0) as f64 * uy;
    let td =
        (other.end.x.0 - cand.start.x.0) as f64 * ux + (other.end.y.0 - cand.start.y.0) as f64 * uy;
    let lo = (tc.min(td) - req_center_dist_nm).clamp(0.0, len);
    let hi = (tc.max(td) + req_center_dist_nm).clamp(0.0, len);
    (hi - lo).max(0.0).round() as u64
}

/// O(1) overlap span for a candidate segment conflicting with a foreign via:
/// `min(cand.length, 2 * req_center_dist_nm)` (ADR-0015 / #176).
#[inline]
pub fn track_via_overlap_span_nm(cand: Segment, req_center_dist_nm: f64) -> u64 {
    let len = cand.length_nm();
    len.min((2.0 * req_center_dist_nm).max(0.0)).round() as u64
}

/// Map a nanometer coordinate to its `0.5 mm` history cell index using Euclidean division.
#[inline]
pub const fn history_cell_coord(nm: i64) -> i32 {
    nm.div_euclid(HISTORY_CELL_PITCH_NM) as i32
}

/// Return the world-space bounding rectangle of history cell `(cx, cy)`.
#[inline]
pub const fn history_cell_rect(cx: i32, cy: i32) -> Rect {
    let x0 = (cx as i64) * HISTORY_CELL_PITCH_NM;
    let y0 = (cy as i64) * HISTORY_CELL_PITCH_NM;
    Rect {
        min: Point::nm(x0, y0),
        max: Point::nm(x0 + HISTORY_CELL_PITCH_NM, y0 + HISTORY_CELL_PITCH_NM),
    }
}

#[inline]
fn rect_intersection(a: Rect, b: Rect) -> Option<Rect> {
    let min_x = a.min.x.0.max(b.min.x.0);
    let min_y = a.min.y.0.max(b.min.y.0);
    let max_x = a.max.x.0.min(b.max.x.0);
    let max_y = a.max.y.0.min(b.max.y.0);
    if min_x <= max_x && min_y <= max_y {
        Some(Rect {
            min: Point::nm(min_x, min_y),
            max: Point::nm(max_x, max_y),
        })
    } else {
        None
    }
}

#[inline]
fn rect_center(r: Rect) -> Point {
    Point::nm(
        r.min.x.0 + (r.max.x.0 - r.min.x.0) / 2,
        r.min.y.0 + (r.max.y.0 - r.min.y.0) / 2,
    )
}

/// Sparse per-layer `0.5 mm` spatial historical congestion map paired with
/// [`CoarseBinGrid`]'s `3 mm` `has_history` bitset for O(1) uncongested fast-skip
/// (ADR-0015 / #176, #179).
#[derive(Clone, Debug, Default)]
pub struct SparseHistoryMap {
    cells: FxHashMap<(u8, i32, i32), u64>,
}

impl SparseHistoryMap {
    /// Create a new empty [`SparseHistoryMap`].
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of populated `0.5 mm` history cells.
    #[inline]
    pub fn len(&self) -> usize {
        self.cells.len()
    }

    /// Returns `true` if no historical congestion has been recorded yet.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// Look up accumulated historical congestion in nm-equivalent units for `(layer_idx, cx, cy)`.
    #[inline]
    pub fn get(&self, layer_idx: u8, cx: i32, cy: i32) -> u64 {
        self.cells.get(&(layer_idx, cx, cy)).copied().unwrap_or(0)
    }

    /// Stamp every `0.5 mm` cell intersecting `bbox` on `layer_idx` by `increment_nm`,
    /// deduplicating via `stamped_this_iter` so each `(layer_idx, cx, cy)` cell is incremented
    /// at most once per iteration, and mark touched `3 mm` bins in `dyn_idx`.
    pub fn stamp_conflict_bbox(
        &mut self,
        dyn_idx: &mut CoarseBinGrid,
        layer_idx: u8,
        bbox: Rect,
        increment_nm: u64,
        stamped_this_iter: &mut FxHashSet<(u8, i32, i32)>,
    ) {
        if increment_nm == 0 {
            return;
        }
        let cx0 = history_cell_coord(bbox.min.x.0);
        let cx1 = history_cell_coord(bbox.max.x.0);
        let cy0 = history_cell_coord(bbox.min.y.0);
        let cy1 = history_cell_coord(bbox.max.y.0);

        let mut stamped_any = false;
        for cy in cy0..=cy1 {
            for cx in cx0..=cx1 {
                let key = (layer_idx, cx, cy);
                if stamped_this_iter.insert(key) {
                    let entry = self.cells.entry(key).or_insert(0);
                    *entry = entry.saturating_add(increment_nm);
                    stamped_any = true;
                }
            }
        }
        if stamped_any {
            dyn_idx.mark_rect_history(layer_idx, bbox);
        }
    }

    /// Sum historical congestion along `seg` on `layer_idx` using exact integer Amanatides-Woo
    /// DDA over touched `0.5 mm` cells, short-circuiting in O(1) via `dyn_idx.rect_has_history`.
    pub fn segment_history_cost(
        &self,
        dyn_idx: &CoarseBinGrid,
        layer_idx: u8,
        seg: Segment,
    ) -> u64 {
        if !dyn_idx.rect_has_history(layer_idx, seg.bbox()) {
            return 0;
        }

        let mut cx = history_cell_coord(seg.start.x.0);
        let mut cy = history_cell_coord(seg.start.y.0);
        let tx = history_cell_coord(seg.end.x.0);
        let ty = history_cell_coord(seg.end.y.0);

        if cy == ty {
            let mut total = 0u64;
            for x in cx.min(tx)..=cx.max(tx) {
                total = total.saturating_add(self.get(layer_idx, x, cy));
            }
            return total;
        }

        if cx == tx {
            let mut total = 0u64;
            for y in cy.min(ty)..=cy.max(ty) {
                total = total.saturating_add(self.get(layer_idx, cx, y));
            }
            return total;
        }

        let mut total = self.get(layer_idx, cx, cy);

        let sx = (tx - cx).signum();
        let sy = (ty - cy).signum();
        let adx = (seg.end.x.0 - seg.start.x.0).unsigned_abs() as u128;
        let ady = (seg.end.y.0 - seg.start.y.0).unsigned_abs() as u128;
        let pitch = HISTORY_CELL_PITCH_NM as u128;

        let dist_x = if sx == 1 {
            (((cx as i64) + 1) * HISTORY_CELL_PITCH_NM - seg.start.x.0).max(0) as u128
        } else {
            (seg.start.x.0 - (cx as i64) * HISTORY_CELL_PITCH_NM).max(0) as u128
        };
        let dist_y = if sy == 1 {
            (((cy as i64) + 1) * HISTORY_CELL_PITCH_NM - seg.start.y.0).max(0) as u128
        } else {
            (seg.start.y.0 - (cy as i64) * HISTORY_CELL_PITCH_NM).max(0) as u128
        };

        let mut tx_num = dist_x * ady;
        let mut ty_num = dist_y * adx;
        let step_x = pitch * ady;
        let step_y = pitch * adx;

        let max_steps = tx.abs_diff(cx) + ty.abs_diff(cy);
        for _ in 0..max_steps {
            if cx == tx && cy == ty {
                break;
            }
            if cx == tx {
                cy += sy;
            } else if cy == ty {
                cx += sx;
            } else if tx_num < ty_num {
                cx += sx;
                tx_num += step_x;
            } else if ty_num < tx_num {
                cy += sy;
                ty_num += step_y;
            } else {
                cx += sx;
                cy += sy;
                tx_num += step_x;
                ty_num += step_y;
            }
            total = total.saturating_add(self.get(layer_idx, cx, cy));
        }
        total
    }

    /// Sum historical congestion for a via at `pos` across every layer in `lo_layer..=hi_layer`,
    /// short-circuiting uncongested layers via `dyn_idx.bin_has_history`.
    pub fn via_history_cost(
        &self,
        dyn_idx: &CoarseBinGrid,
        pos: Point,
        lo_layer: u8,
        hi_layer: u8,
    ) -> u64 {
        if self.cells.is_empty() {
            return 0;
        }
        let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
        let (bx, by) = dyn_idx.bin_coords(pos);
        let cx = history_cell_coord(pos.x.0);
        let cy = history_cell_coord(pos.y.0);
        let mut total = 0u64;
        for li in lo..=hi {
            if dyn_idx.bin_has_history(li, bx, by) {
                total = total.saturating_add(self.get(li, cx, cy));
            }
        }
        total
    }

    /// Allocated heap bytes owned by this sparse history map (including 1-byte SwissTable
    /// control tags per capacity slot, ADR-0015 / #179).
    pub fn heap_bytes(&self) -> usize {
        self.cells.capacity() * (size_of::<((u8, i32, i32), u64)>() + 1)
    }

    /// Build the `"pathfinder-congestion"` [`DebugLayer`] (`0.5 mm` `#f59e0b` `Rect`s with
    /// opacity `0.12..=0.55`, deterministically sorted by `(layer_idx, cx, cy)`).
    pub fn to_debug_layer(&self) -> DebugLayer {
        let mut layer = DebugLayer::new("pathfinder-congestion");
        if self.cells.is_empty() {
            return layer;
        }
        let mut entries: Vec<((u8, i32, i32), u64)> =
            self.cells.iter().map(|(&k, &v)| (k, v)).collect();
        entries.sort_unstable_by_key(|&(k, _)| k);
        let max_val = entries.iter().map(|&(_, v)| v).max().unwrap_or(1).max(1) as f64;
        layer.primitives.reserve(entries.len());
        for ((_, cx, cy), val) in entries {
            let ratio = ((val as f64) / max_val).clamp(0.0, 1.0) as f32;
            let opacity = 0.12 + 0.43 * ratio;
            layer.primitives.push(DebugPrimitive::Rect {
                rect: history_cell_rect(cx, cy),
                fill: "#f59e0b".to_string(),
                opacity,
            });
        }
        layer
    }
}

/// PathFinder [`DynamicCostHook`] charging live geometric present congestion against
/// [`CoarseBinGrid`] plus sparse historical congestion from [`SparseHistoryMap`]
/// (ADR-0015 / #176).
///
/// Dynamic foreign clearance violations are negotiable (`DynamicEval::Allow { extra_cost_nm }`),
/// while **Drill Overlap** across overlapping via spans remains strictly hard-blocked.
pub struct PathFinderDynamicEvaluator<'a> {
    static_idx: &'a StaticIndex<'a>,
    dyn_idx: &'a mut CoarseBinGrid,
    history: &'a SparseHistoryMap,
    pour_penalties: Option<&'a PourPenalties<'a>>,
    pour_scratch: PourCrossScratch,
    iteration: u32,
    /// Number of dynamic broadphase candidates inspected.
    pub dyn_candidates: u64,
    /// Number of exact `pcb_core::distance` calls executed against dynamic copper.
    pub dist_calls: u64,
}

impl<'a> PathFinderDynamicEvaluator<'a> {
    /// Create a new PathFinder dynamic cost evaluator for 1-based `iteration`.
    pub fn new(
        static_idx: &'a StaticIndex<'a>,
        dyn_idx: &'a mut CoarseBinGrid,
        history: &'a SparseHistoryMap,
        iteration: u32,
    ) -> Self {
        Self::with_pour_penalties(static_idx, dyn_idx, history, None, iteration)
    }

    /// Create a new PathFinder dynamic cost evaluator with optional continuous ADR-0011
    /// [`PourPenalties`] for 1-based `iteration`.
    pub fn with_pour_penalties(
        static_idx: &'a StaticIndex<'a>,
        dyn_idx: &'a mut CoarseBinGrid,
        history: &'a SparseHistoryMap,
        pour_penalties: Option<&'a PourPenalties<'a>>,
        iteration: u32,
    ) -> Self {
        Self {
            static_idx,
            dyn_idx,
            history,
            pour_penalties,
            pour_scratch: PourCrossScratch::new(),
            iteration: iteration.max(1),
            dyn_candidates: 0,
            dist_calls: 0,
        }
    }
}

impl DynamicCostHook for PathFinderDynamicEvaluator<'_> {
    fn eval_segment(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynamicEval {
        let mut extra_cost = self
            .history
            .segment_history_cost(self.dyn_idx, layer_idx, seg);
        if let Some(pp) = self.pour_penalties {
            extra_cost = extra_cost.saturating_add(pp.pour_cross_penalty_nm_with_scratch(
                seg,
                layer_idx,
                net,
                &mut self.pour_scratch,
            ));
        }

        if self.dyn_idx.live_track_count() == 0 && self.dyn_idx.live_via_count() == 0 {
            return DynamicEval::Allow {
                extra_cost_nm: extra_cost,
            };
        }

        let half_w = width.half_f64();
        let half_w_ceil = width.half_ceil().0.max(0);
        let max_clr = self.static_idx.max_board_clearance_nm();
        let sbb = seg.bbox();
        let iter = self.iteration;
        // `DynTrack.bbox` and `DynVia.bbox` are already copper-inflated, so expanding `sbb`
        // by `half_w_ceil + max_clr + 2` is sound without double-counting dynamic radii.
        let q = sbb.expand_saturating(Nm(half_w_ceil.saturating_add(max_clr).saturating_add(2)));

        // 1. Live present congestion against foreign dynamic tracks on `layer_idx`.
        if self.dyn_idx.live_track_count() != 0 {
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_tracks(layer_idx, q, |_, dt| {
                cands += 1;
                if dt.net == net {
                    return;
                }
                dcalls += 1;
                let clr = self
                    .static_idx
                    .effective_clearance_nm(Some(net), Some(dt.net));
                let dt_hw_f = dt.width.half_f64();
                let actual = segment_to_segment_distance_nm(seg, dt.seg) - half_w - dt_hw_f;
                if actual < clr as f64 {
                    let req_center = half_w + dt_hw_f + clr as f64;
                    let overlap = track_track_overlap_span_nm(seg, dt.seg, req_center);
                    let pen = scale_present_cost(CROSSING_BASE_NM.saturating_add(overlap), iter);
                    extra_cost = extra_cost.saturating_add(pen);
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
        }

        // 2. Live present congestion against foreign dynamic vias spanning `layer_idx`.
        let min_hole_clr = self.static_idx.min_hole_clearance_nm() as f64;
        if self.dyn_idx.live_via_count() != 0 {
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                if dv.net == net || !dv.spans_layer(layer_idx) {
                    return;
                }
                dcalls += 1;
                let clr = self
                    .static_idx
                    .effective_clearance_nm(Some(net), Some(dv.net));
                let dv_r_f = dv.diameter.half_f64();
                let dist = point_to_segment_distance_nm(dv.pos, seg);
                let cu_req_center = half_w + dv_r_f + clr as f64;
                let hole_req_center = if min_hole_clr > 0.0 {
                    half_w + dv.drill.half_f64() + min_hole_clr
                } else {
                    0.0
                };
                let req_center = cu_req_center.max(hole_req_center);
                if dist < req_center {
                    let overlap = track_via_overlap_span_nm(seg, req_center);
                    let pen = scale_present_cost(CROSSING_BASE_NM.saturating_add(overlap), iter);
                    extra_cost = extra_cost.saturating_add(pen);
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
        }

        DynamicEval::Allow {
            extra_cost_nm: extra_cost,
        }
    }

    fn eval_via(
        &mut self,
        pos: Point,
        diameter: Nm,
        drill: Nm,
        lo_layer: u8,
        hi_layer: u8,
        net: NetId,
    ) -> DynamicEval {
        let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
        let mut extra_cost = self.history.via_history_cost(self.dyn_idx, pos, lo, hi);
        if let Some(pp) = self.pour_penalties {
            extra_cost = extra_cost.saturating_add(pp.antipad_web_penalty_nm(
                self.static_idx,
                self.dyn_idx,
                pos,
                diameter,
                lo,
                hi,
                net,
                &[],
            ));
        }

        if self.dyn_idx.live_track_count() == 0 && self.dyn_idx.live_via_count() == 0 {
            return DynamicEval::Allow {
                extra_cost_nm: extra_cost,
            };
        }

        let via_r = diameter.half_f64();
        let via_r_ceil = diameter.max(drill).half_ceil().0.max(0);
        let via_drill_r = drill.half_f64();
        let max_clr = self.static_idx.max_board_clearance_nm();
        let pbb = Rect::new(pos, pos);
        let via_pen = scale_present_cost(VIA_CONFLICT_BASE_NM, self.iteration);
        let q = pbb.expand_saturating(Nm(via_r_ceil.saturating_add(max_clr).saturating_add(2)));

        // 1. Dynamic vias with overlapping spans: hard-block Drill Overlap & Hole-to-Hole; negotiate clearance.
        let min_hole_clr = self.static_idx.min_hole_clearance_nm() as f64;
        let min_hole_to_hole = self.static_idx.min_hole_to_hole_nm() as f64;
        if self.dyn_idx.live_via_count() != 0 {
            let mut drill_blocked = false;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                if drill_blocked || !dv.spans_overlap(lo, hi) {
                    return;
                }
                dcalls += 1;
                let center_dist = pos.distance_nm(dv.pos);
                let min_drill_overlap = via_drill_r + dv.drill.half_f64();
                if center_dist < min_drill_overlap {
                    drill_blocked = true;
                    return;
                }
                if dv.net == net {
                    if center_dist < min_drill_overlap + min_hole_to_hole {
                        drill_blocked = true;
                    }
                } else {
                    let clr = self
                        .static_idx
                        .effective_clearance_nm(Some(net), Some(dv.net))
                        as f64;
                    let cu_violated = center_dist - via_r - dv.diameter.half_f64() < clr;
                    let hole_violated = min_hole_clr > 0.0
                        && ((center_dist - via_drill_r - dv.diameter.half_f64())
                            .min(center_dist - via_r - dv.drill.half_f64())
                            < min_hole_clr);
                    let h2h_violated = center_dist < min_drill_overlap + min_hole_to_hole;
                    if cu_violated || hole_violated || h2h_violated {
                        extra_cost = extra_cost.saturating_add(via_pen);
                    }
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
            if drill_blocked {
                return DynamicEval::Block(None);
            }
        }

        // 2. Foreign dynamic tracks on every spanned layer.
        if self.dyn_idx.live_track_count() != 0 {
            for li in lo..=hi {
                let mut cands = 0u64;
                let mut dcalls = 0u64;
                self.dyn_idx.query_tracks(li, q, |_, dt| {
                    cands += 1;
                    if dt.net == net {
                        return;
                    }
                    dcalls += 1;
                    let clr = self
                        .static_idx
                        .effective_clearance_nm(Some(net), Some(dt.net))
                        as f64;
                    let dist = point_to_segment_distance_nm(pos, dt.seg);
                    let dt_hw = dt.width.half_f64();
                    let cu_violated = dist - via_r - dt_hw < clr;
                    let hole_violated =
                        min_hole_clr > 0.0 && (dist - via_drill_r - dt_hw < min_hole_clr);
                    if cu_violated || hole_violated {
                        extra_cost = extra_cost.saturating_add(via_pen);
                    }
                });
                self.dyn_candidates += cands;
                self.dist_calls += dcalls;
            }
        }

        DynamicEval::Allow {
            extra_cost_nm: extra_cost,
        }
    }
}

/// A single exact-geometry dynamic clearance or drill-overlap conflict detected between two
/// live dynamic primitives at the end of a PathFinder iteration.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DynamicConflict {
    /// First conflicting net.
    pub net_a: NetId,
    /// Second conflicting net.
    pub net_b: NetId,
    /// Lowest shared stackup layer index of the conflict.
    pub lo_layer: u8,
    /// Highest shared stackup layer index of the conflict.
    pub hi_layer: u8,
    /// Overlapping clearance-inflated bounding box for localized `0.5 mm` history stamping.
    pub overlap_bbox: Rect,
    /// Center point of the conflict region (used for `2.0 mm` stagnation neighbor rip-up).
    pub center: Point,
}

/// End-of-iteration exact dynamic conflict report.
#[derive(Clone, Debug, Default)]
pub struct ConflictReport {
    /// All detected exact dynamic conflicts in deterministic order.
    pub conflicts: Vec<DynamicConflict>,
    /// Set of all nets involved in at least one dynamic conflict.
    pub conflicting_nets: FxHashSet<NetId>,
}

impl ConflictReport {
    /// Total number of pairwise dynamic conflicts detected.
    #[inline]
    pub fn count(&self) -> usize {
        self.conflicts.len()
    }

    /// Build the conditional `"shape-conflicts"` [`DebugLayer`] (`#ef4444` `Rect`s, opacity `0.35`).
    pub fn to_debug_layer(&self) -> DebugLayer {
        let mut layer = DebugLayer::new("shape-conflicts");
        for c in &self.conflicts {
            layer.primitives.push(DebugPrimitive::Rect {
                rect: c.overlap_bbox,
                fill: "#ef4444".to_string(),
                opacity: 0.35,
            });
        }
        layer
    }
}

/// Verify all live dynamic tracks and vias via exact `pcb_core::distance` (`actual >= required`
/// for `Board::effective_clearance` + **Drill Overlap**), returning `(report, dyn_candidates, dist_calls)`.
pub fn detect_dynamic_conflicts(
    static_idx: &StaticIndex<'_>,
    dyn_idx: &mut CoarseBinGrid,
    live_track_ids: &[DynTrackId],
    live_via_ids: &[DynViaId],
) -> (ConflictReport, u64, u64) {
    let max_clr = static_idx.max_board_clearance_nm();
    let min_hole_clr_nm = static_idx.min_hole_clearance_nm();
    let min_hole_clr = min_hole_clr_nm as f64;
    let min_hole_to_hole_nm = static_idx.min_hole_to_hole_nm();
    let min_hole_to_hole = min_hole_to_hole_nm as f64;
    let max_track_hw = dyn_idx.max_track_half_w_nm();
    let max_via_r = dyn_idx.max_via_radius_nm();

    let mut report = ConflictReport::default();
    let mut total_cands = 0u64;
    let mut total_dcalls = 0u64;

    // 1. Track-vs-Track and Track-vs-Via.
    for &tid in live_track_ids {
        let Some(&t1) = dyn_idx.track(tid) else {
            continue;
        };
        let t1_hw_f = t1.width.half_f64();

        // 1a. Foreign tracks on the same layer (dedup via `tid.0 < other_id.0`).
        let q_tr = t1
            .bbox
            .expand_saturating(Nm(max_track_hw.saturating_add(max_clr).saturating_add(1)));
        let mut cands = 0u64;
        let mut dcalls = 0u64;
        dyn_idx.query_tracks(t1.layer_idx, q_tr, |other_id, t2| {
            cands += 1;
            if other_id.0 <= tid.0 || t2.net == t1.net {
                return;
            }
            dcalls += 1;
            let clr = static_idx.effective_clearance_nm(Some(t1.net), Some(t2.net));
            let actual =
                segment_to_segment_distance_nm(t1.seg, t2.seg) - t1_hw_f - t2.width.half_f64();
            if actual < clr as f64 {
                let overlap_bbox = rect_intersection(
                    t1.bbox.expand_saturating(Nm(clr)),
                    t2.bbox.expand_saturating(Nm(clr)),
                )
                .unwrap_or(t1.bbox);
                report.conflicting_nets.insert(t1.net);
                report.conflicting_nets.insert(t2.net);
                report.conflicts.push(DynamicConflict {
                    net_a: t1.net,
                    net_b: t2.net,
                    lo_layer: t1.layer_idx,
                    hi_layer: t1.layer_idx,
                    overlap_bbox,
                    center: rect_center(overlap_bbox),
                });
            }
        });
        total_cands += cands;
        total_dcalls += dcalls;

        // 1b. Foreign vias spanning `t1.layer_idx`.
        if dyn_idx.live_via_count() != 0 {
            let q_via = t1
                .bbox
                .expand_saturating(Nm(max_via_r.saturating_add(max_clr).saturating_add(1)));
            let mut vcands = 0u64;
            let mut vdcalls = 0u64;
            dyn_idx.query_vias(q_via, |_, v| {
                vcands += 1;
                if v.net == t1.net || !v.spans_layer(t1.layer_idx) {
                    return;
                }
                vdcalls += 1;
                let clr = static_idx.effective_clearance_nm(Some(t1.net), Some(v.net));
                let dist = point_to_segment_distance_nm(v.pos, t1.seg);
                let cu_conflict = dist - t1_hw_f - v.diameter.half_f64() < clr as f64;
                let hole_conflict =
                    min_hole_clr > 0.0 && (dist - t1_hw_f - v.drill.half_f64() < min_hole_clr);
                if cu_conflict || hole_conflict {
                    let annular = (v.diameter.0 - v.drill.0).max(0) / 2;
                    let expand_clr = clr.max(min_hole_clr_nm.saturating_sub(annular));
                    let overlap_bbox = rect_intersection(
                        t1.bbox.expand_saturating(Nm(expand_clr)),
                        v.bbox.expand_saturating(Nm(expand_clr)),
                    )
                    .unwrap_or(v.bbox);
                    report.conflicting_nets.insert(t1.net);
                    report.conflicting_nets.insert(v.net);
                    report.conflicts.push(DynamicConflict {
                        net_a: t1.net,
                        net_b: v.net,
                        lo_layer: t1.layer_idx,
                        hi_layer: t1.layer_idx,
                        overlap_bbox,
                        center: rect_center(overlap_bbox),
                    });
                }
            });
            total_cands += vcands;
            total_dcalls += vdcalls;
        }
    }

    // 2. Via-vs-Via (dedup via `vid.0 < other_id.0`).
    for &vid in live_via_ids {
        let Some(&v1) = dyn_idx.via(vid) else {
            continue;
        };
        let v1_r = v1.diameter.half_f64();
        let v1_drill_r = v1.drill.half_f64();
        let q = v1
            .bbox
            .expand_saturating(Nm(max_via_r.saturating_add(max_clr).saturating_add(1)));
        let mut cands = 0u64;
        let mut dcalls = 0u64;
        dyn_idx.query_vias(q, |other_id, v2| {
            cands += 1;
            if other_id.0 <= vid.0 || !v1.spans_overlap(v2.lo_layer, v2.hi_layer) {
                return;
            }
            dcalls += 1;
            let center_dist = v1.pos.distance_nm(v2.pos);
            let drill_conflict = center_dist < v1_drill_r + v2.drill.half_f64() + min_hole_to_hole;
            let clr = if v1.net != v2.net {
                static_idx.effective_clearance_nm(Some(v1.net), Some(v2.net))
            } else {
                0
            };
            let copper_conflict =
                v1.net != v2.net && (center_dist - v1_r - v2.diameter.half_f64() < clr as f64);
            let hole_conflict = v1.net != v2.net
                && min_hole_clr > 0.0
                && ((center_dist - v1_drill_r - v2.diameter.half_f64())
                    .min(center_dist - v1_r - v2.drill.half_f64())
                    < min_hole_clr);
            if drill_conflict || copper_conflict || hole_conflict {
                let lo = v1.lo_layer.max(v2.lo_layer);
                let hi = v1.hi_layer.min(v2.hi_layer);
                let annular1 = (v1.diameter.0 - v1.drill.0).max(0) / 2;
                let annular2 = (v2.diameter.0 - v2.drill.0).max(0) / 2;
                let min_annular = annular1.min(annular2);
                let expand_clr = clr
                    .max(min_hole_clr_nm.saturating_sub(min_annular))
                    .max(min_hole_to_hole_nm.saturating_sub(annular1 + annular2))
                    .max(1);
                let overlap_bbox = rect_intersection(
                    v1.bbox.expand_saturating(Nm(expand_clr)),
                    v2.bbox.expand_saturating(Nm(expand_clr)),
                )
                .unwrap_or(v1.bbox);
                report.conflicting_nets.insert(v1.net);
                report.conflicting_nets.insert(v2.net);
                report.conflicts.push(DynamicConflict {
                    net_a: v1.net,
                    net_b: v2.net,
                    lo_layer: lo,
                    hi_layer: hi,
                    overlap_bbox,
                    center: rect_center(overlap_bbox),
                });
            }
        });
        total_cands += cands;
        total_dcalls += dcalls;
    }

    (report, total_cands, total_dcalls)
}

/// Find all nets with live dynamic copper within `radius_nm` (`2.0 mm`) of any persistent
/// conflict point for 1-hop stagnation rip-up recovery (ADR-0015 / #176).
pub fn find_stagnation_neighbor_nets(
    dyn_idx: &mut CoarseBinGrid,
    conflicts: &[DynamicConflict],
    radius_nm: i64,
) -> FxHashSet<NetId> {
    let mut neighbors = FxHashSet::default();
    let num_layers = dyn_idx.layer_count();
    for c in conflicts {
        let q = Rect::new(c.center, c.center).expand_saturating(Nm(radius_nm));
        for li in 0..num_layers {
            dyn_idx.query_tracks(li as u8, q, |_, dt| {
                if point_to_segment_distance_nm(c.center, dt.seg) - dt.width.half_f64()
                    <= radius_nm as f64
                {
                    neighbors.insert(dt.net);
                }
            });
        }
        dyn_idx.query_vias(q, |_, dv| {
            if c.center.distance_nm(dv.pos) - dv.diameter.half_f64() <= radius_nm as f64 {
                neighbors.insert(dv.net);
            }
        });
    }
    neighbors
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{Board, DesignRules, LayerId, RouteSeed};

    fn two_net_board() -> (Board, NetId, NetId) {
        let mut b =
            Board::builder("cong_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        (b.build(), n1, n2)
    }

    #[test]
    fn present_scale_and_history_increment_match_issue_176_schedule() {
        // Iter 1: 4/4 = 1.0x; iter 2: 7/4 = 1.75x; iter 3: 10/4 = 2.50x.
        assert_eq!(scale_present_cost(1_000_000, 0), 1_000_000);
        assert_eq!(scale_present_cost(1_000_000, 1), 1_000_000);
        assert_eq!(scale_present_cost(1_000_000, 2), 1_750_000);
        assert_eq!(scale_present_cost(1_000_000, 3), 2_500_000);
        assert_eq!(scale_present_cost(u64::MAX, 5), u64::MAX);

        // History inc: 0.50 + 0.25 * iter mm (doubled on stagnation boost).
        assert_eq!(history_increment_nm(1, false), 750_000);
        assert_eq!(history_increment_nm(2, false), 1_000_000);
        assert_eq!(history_increment_nm(3, false), 1_250_000);
        assert_eq!(history_increment_nm(3, true), 2_500_000);
    }

    #[test]
    fn overlap_span_projections_cover_parallel_crossing_zero_len_and_via() {
        // Zero-length candidate returns 0.
        let zero = Segment::new(Point::mm(5.0, 5.0), Point::mm(5.0, 5.0));
        let other = Segment::new(Point::mm(2.0, 5.0), Point::mm(8.0, 5.0));
        assert_eq!(track_track_overlap_span_nm(zero, other, 350_000.0), 0);

        // Parallel full overlap: cand [0, 10mm] vs other [2, 6mm], req=0.35mm -> [1.65, 6.35] = 4.7mm.
        let cand = Segment::new(Point::mm(0.0, 5.0), Point::mm(10.0, 5.0));
        let sub = Segment::new(Point::mm(2.0, 5.1), Point::mm(6.0, 5.1));
        assert_eq!(track_track_overlap_span_nm(cand, sub, 350_000.0), 4_700_000);

        // Perpendicular crossing at x=5mm: projection is [5-0.35, 5+0.35] = 0.7mm.
        let cross = Segment::new(Point::mm(5.0, 0.0), Point::mm(5.0, 10.0));
        assert_eq!(track_track_overlap_span_nm(cand, cross, 350_000.0), 700_000);

        // Track-vs-via: min(seg_len, 2 * req_center_dist).
        assert_eq!(track_via_overlap_span_nm(cand, 550_000.0), 1_100_000);
        let short = Segment::new(Point::mm(0.0, 5.0), Point::mm(0.4, 5.0));
        assert_eq!(track_via_overlap_span_nm(short, 550_000.0), 400_000);
    }

    #[test]
    fn sparse_history_map_stamp_dedup_dda_via_and_heap_bytes() {
        let mut grid = CoarseBinGrid::with_default_bin_size(Rect::from_mm(0.0, 0.0, 20.0, 20.0), 2);
        let mut hist = SparseHistoryMap::new();
        assert!(hist.is_empty());
        assert_eq!(hist.len(), 0);
        assert_eq!(hist.heap_bytes(), 0);

        // Zero-history fast-skip.
        let seg_h = Segment::new(Point::mm(1.0, 1.0), Point::mm(3.0, 1.0));
        assert_eq!(hist.segment_history_cost(&grid, 0, seg_h), 0);
        assert_eq!(hist.via_history_cost(&grid, Point::mm(1.0, 1.0), 0, 1), 0);

        // Stamp a 0.2mm x 0.2mm box inside cell (2, 2) = [1.0, 1.5] x [1.0, 1.5].
        let mut stamped = FxHashSet::default();
        let bbox = Rect::from_mm(1.1, 1.1, 1.3, 1.3);
        hist.stamp_conflict_bbox(&mut grid, 0, bbox, 750_000, &mut stamped);
        // Second stamp in same iteration is deduplicated!
        hist.stamp_conflict_bbox(&mut grid, 0, bbox, 750_000, &mut stamped);
        assert_eq!(hist.len(), 1);
        assert_eq!(hist.get(0, 2, 2), 750_000);
        assert!(hist.heap_bytes() > 0);
        assert!(grid.bin_has_history(0, 0, 0));
        assert!(!grid.bin_has_history(1, 0, 0));

        // Horizontal, vertical, diagonal, and single-cell DDA reads all hit cell (2, 2).
        assert_eq!(hist.segment_history_cost(&grid, 0, seg_h), 750_000);
        let seg_v = Segment::new(Point::mm(1.2, 0.2), Point::mm(1.2, 2.2));
        assert_eq!(hist.segment_history_cost(&grid, 0, seg_v), 750_000);
        let seg_d = Segment::new(Point::mm(0.2, 0.2), Point::mm(2.2, 2.2));
        assert_eq!(hist.segment_history_cost(&grid, 0, seg_d), 750_000);
        let seg_pt = Segment::new(Point::mm(1.2, 1.2), Point::mm(1.2, 1.2));
        assert_eq!(hist.segment_history_cost(&grid, 0, seg_pt), 750_000);
        // Different layer has 0 history.
        assert_eq!(hist.segment_history_cost(&grid, 1, seg_h), 0);

        // Via sums across spanned layers.
        assert_eq!(
            hist.via_history_cost(&grid, Point::mm(1.2, 1.2), 0, 1),
            750_000
        );

        // Debug layer emits deterministic Rects.
        let dl = hist.to_debug_layer();
        assert_eq!(dl.name, "pathfinder-congestion");
        assert_eq!(dl.primitives.len(), 1);
    }

    #[test]
    fn pathfinder_evaluator_negotiates_copper_and_hard_blocks_drill_overlap() {
        let (board, n1, n2) = two_net_board();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let hist = SparseHistoryMap::new();

        // Insert N1 track and via.
        dyn_idx.insert_track(
            Segment::new(Point::mm(5.0, 2.0), Point::mm(5.0, 10.0)),
            Nm::from_um(200),
            0,
            n1,
        );
        dyn_idx.insert_via(
            Point::mm(12.0, 5.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1,
        );

        let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &hist, 2);

        // N2 crossing N1 track: negotiable with present_scale(2) = 7/4 and walkaround envelope.
        let crossing = Segment::new(Point::mm(2.0, 5.0), Point::mm(8.0, 5.0));
        let res = eval.eval_segment(crossing, Nm::from_um(200), 0, n2);
        match res {
            DynamicEval::Allow { extra_cost_nm } => {
                // crossing_base (1_000_000) + overlap (700_000) = 1_700_000 * 7 / 4 = 2_975_000.
                assert_eq!(extra_cost_nm, 2_975_000);
            }
            DynamicEval::Block(_) => panic!("foreign dynamic track must be negotiable"),
        }

        // N2 via overlapping N1 via drill: hard-blocked!
        let drill_res = eval.eval_via(
            Point::mm(12.0, 5.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n2,
        );
        assert!(matches!(drill_res, DynamicEval::Block(None)));

        // N2 via clear of drill (0.4 mm >= 0.3 mm) but violating copper clearance (0.4 - 0.6 = -0.2 < 0.15):
        // negotiable with present_scale(2) * 2_000_000 = 3_500_000.
        let copper_res = eval.eval_via(
            Point::mm(12.4, 5.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n2,
        );
        assert_eq!(
            copper_res,
            DynamicEval::Allow {
                extra_cost_nm: 3_500_000
            }
        );
    }

    #[test]
    fn detect_dynamic_conflicts_and_stagnation_neighbors_exact() {
        let (board, n1, n2) = two_net_board();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());

        let t1 = dyn_idx.insert_track(
            Segment::new(Point::mm(5.0, 2.0), Point::mm(5.0, 10.0)),
            Nm::from_um(200),
            0,
            n1,
        );
        let t2 = dyn_idx.insert_track(
            Segment::new(Point::mm(2.0, 5.0), Point::mm(8.0, 5.0)),
            Nm::from_um(200),
            0,
            n2,
        );
        let v1 = dyn_idx.insert_via(
            Point::mm(15.0, 15.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1,
        );
        let v2 = dyn_idx.insert_via(
            Point::mm(15.4, 15.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n2,
        );

        let (report, cands, dcalls) =
            detect_dynamic_conflicts(&static_idx, &mut dyn_idx, &[t1, t2], &[v1, v2]);
        assert_eq!(report.count(), 2);
        assert!(report.conflicting_nets.contains(&n1));
        assert!(report.conflicting_nets.contains(&n2));
        assert!(cands > 0);
        assert!(dcalls > 0);
        let conf_layer = report.to_debug_layer();
        assert_eq!(conf_layer.name, "shape-conflicts");
        assert_eq!(conf_layer.primitives.len(), 2);
        for p in &conf_layer.primitives {
            match p {
                DebugPrimitive::Rect { fill, opacity, .. } => {
                    assert_eq!(fill, "#ef4444");
                    assert!((*opacity - 0.35).abs() < 1e-6);
                }
                other => panic!("expected Rect in shape-conflicts, got {other:?}"),
            }
        }

        let neighbors = find_stagnation_neighbor_nets(
            &mut dyn_idx,
            &report.conflicts[..1],
            STAGNATION_NEIGHBOR_RADIUS_NM,
        );
        assert!(neighbors.contains(&n1));
        assert!(neighbors.contains(&n2));
    }

    #[test]
    fn scale_present_cost_u64_max_boundary() {
        assert_eq!(scale_present_cost(u64::MAX, 1), u64::MAX);
        assert_eq!(scale_present_cost(u64::MAX - 1, 1), u64::MAX - 1);
    }

    #[test]
    fn helper_math_rect_intersection_and_center() {
        let a = Rect::from_mm(2.0, 4.0, 8.0, 10.0);
        assert_eq!(rect_center(a), Point::mm(5.0, 7.0));

        // Overlapping
        let b = Rect::from_mm(6.0, 8.0, 12.0, 14.0);
        assert_eq!(
            rect_intersection(a, b),
            Some(Rect::from_mm(6.0, 8.0, 8.0, 10.0))
        );
        // Touching edge (min == max)
        let touch_x = Rect::from_mm(8.0, 4.0, 10.0, 10.0);
        assert_eq!(
            rect_intersection(a, touch_x),
            Some(Rect::from_mm(8.0, 4.0, 8.0, 10.0))
        );
        // Disjoint in X only
        let disj_x = Rect::from_mm(9.0, 4.0, 11.0, 10.0);
        assert_eq!(rect_intersection(a, disj_x), None);
        // Disjoint in Y only
        let disj_y = Rect::from_mm(2.0, 11.0, 8.0, 13.0);
        assert_eq!(rect_intersection(a, disj_y), None);
    }

    #[test]
    fn diagonal_overlap_span_exercises_both_axes() {
        // 45° diagonal from (1, 2) to (5, 6), length = 4 * sqrt(2) mm ≈ 5.656854 mm.
        let cand = Segment::new(Point::mm(1.0, 2.0), Point::mm(5.0, 6.0));
        // Foreign segment from (2, 3) to (4, 5): projections tc = sqrt(2), td = 3*sqrt(2).
        // With req = 0.5mm: [sqrt(2)-0.5, 3*sqrt(2)+0.5] -> span = 2*sqrt(2) + 1.0 ≈ 3.828427 mm.
        let other = Segment::new(Point::mm(2.0, 3.0), Point::mm(4.0, 5.0));
        let span = track_track_overlap_span_nm(cand, other, 500_000.0);
        assert!((span as i64 - 3_828_427).abs() <= 2, "got {span}");

        // Asymmetric endpoints (non-parallel): (2, 5) -> (4, 2).
        // t_c = ((1)*1 + (3)*1)/sqrt(2) = 4/sqrt(2) = 2*sqrt(2) ≈ 2.828427 mm.
        // t_d = ((3)*1 + (0)*1)/sqrt(2) = 3/sqrt(2) ≈ 2.121320 mm.
        // With req = 0.2mm: span = (2.828427 - 2.121320) + 0.4 = 1.107107 mm.
        let skew = Segment::new(Point::mm(2.0, 5.0), Point::mm(4.0, 2.0));
        let span2 = track_track_overlap_span_nm(cand, skew, 200_000.0);
        assert!((span2 as i64 - 1_107_107).abs() <= 2, "got {span2}");
    }

    #[test]
    fn sparse_history_dda_all_quadrants_non_corner_steps_and_debug_opacity() {
        let mut grid = CoarseBinGrid::with_default_bin_size(Rect::from_mm(0.0, 0.0, 20.0, 20.0), 2);
        let mut hist = SparseHistoryMap::new();
        let mut stamped = FxHashSet::default();

        // Stamp specific 0.5mm cells with distinct values so every DDA step is uniquely verifiable.
        // Cell (cx, cy) covers [cx*0.5, (cx+1)*0.5) x [cy*0.5, (cy+1)*0.5).
        // Stamp (2, 2) = 100, (3, 2) = 200, (3, 3) = 400, (4, 3) = 800, (4, 4) = 1600.
        for ((cx, cy), val) in [
            ((2, 2), 100u64),
            ((3, 2), 200),
            ((3, 3), 400),
            ((4, 3), 800),
            ((4, 4), 1600),
            ((2, 3), 3200),
            ((2, 4), 6400),
        ] {
            let r = Rect::from_mm(
                cx as f64 * 0.5 + 0.1,
                cy as f64 * 0.5 + 0.1,
                cx as f64 * 0.5 + 0.2,
                cy as f64 * 0.5 + 0.2,
            );
            hist.stamp_conflict_bbox(&mut grid, 0, r, val, &mut stamped);
        }
        assert!(!hist.is_empty());

        // 1. +x, +y where X crosses before Y: (1.4, 1.1) -> (2.4, 2.1)
        //    Path cells: (2,2)=100 -> (3,2)=200 -> (3,3)=400 -> (4,3)=800 -> (4,4)=1600 = 3100.
        let s_pp = Segment::new(Point::mm(1.4, 1.1), Point::mm(2.4, 2.1));
        assert_eq!(hist.segment_history_cost(&grid, 0, s_pp), 3100);

        // 2. -x, -y reverse of s_pp: (2.4, 2.1) -> (1.4, 1.1)
        //    Exact same cells in reverse: 3100.
        let s_mm = Segment::new(Point::mm(2.4, 2.1), Point::mm(1.4, 1.1));
        assert_eq!(hist.segment_history_cost(&grid, 0, s_mm), 3100);

        // 3. +x, +y where Y crosses before X: (1.1, 1.4) -> (2.1, 2.4)
        //    Path cells: (2,2)=100 -> (2,3)=3200 -> (3,3)=400 -> (3,4)=0 -> (4,4)=1600 = 5300.
        let s_yfirst = Segment::new(Point::mm(1.1, 1.4), Point::mm(2.1, 2.4));
        assert_eq!(hist.segment_history_cost(&grid, 0, s_yfirst), 5300);

        // 4. +x, -y quadrant: (1.1, 2.1) -> (2.1, 1.1)
        //    From (2,4)=6400 -> (2,3)=3200 -> (3,3)=400 -> (3,2)=200 -> (4,2)=0 = 10200.
        let s_pm = Segment::new(Point::mm(1.1, 2.1), Point::mm(2.1, 1.1));
        assert_eq!(hist.segment_history_cost(&grid, 0, s_pm), 10200);

        // 5. -x, +y quadrant: (2.1, 1.1) -> (1.1, 2.1) -> reverse of s_pm = 10200.
        let s_mp = Segment::new(Point::mm(2.1, 1.1), Point::mm(1.1, 2.1));
        assert_eq!(hist.segment_history_cost(&grid, 0, s_mp), 10200);

        // 6. Exact corner crossing (+x/+y): (1.25, 1.25) -> (2.25, 2.25):
        //    (2,2)=100 -> (3,3)=400 -> (4,4)=1600 = 2100.
        let s_corner = Segment::new(Point::mm(1.25, 1.25), Point::mm(2.25, 2.25));
        assert_eq!(hist.segment_history_cost(&grid, 0, s_corner), 2100);

        // 6b. 1x1 cell diagonal step (|tx - cx| == 1, |ty - cy| == 1): 1+1=2 steps vs 1*1=1 step!
        let s_1x1 = Segment::new(Point::mm(1.4, 1.1), Point::mm(1.9, 1.6));
        assert_eq!(hist.segment_history_cost(&grid, 0, s_1x1), 100 + 200 + 400);

        // 6c. Negative-to-positive symmetric cells (cx = -1, tx = 1 => tx + cx == 0 vs |tx - cx| == 2).
        let mut neg_grid =
            CoarseBinGrid::with_default_bin_size(Rect::from_mm(-5.0, -5.0, 5.0, 5.0), 1);
        let mut neg_hist = SparseHistoryMap::new();
        let mut neg_stamped = FxHashSet::default();
        neg_hist.stamp_conflict_bbox(
            &mut neg_grid,
            0,
            Rect::from_mm(0.6, 0.6, 0.7, 0.7), // cell (1, 1)
            500,
            &mut neg_stamped,
        );
        let s_sym = Segment::new(Point::mm(-0.25, -0.25), Point::mm(0.75, 0.75));
        assert_eq!(neg_hist.segment_history_cost(&neg_grid, 0, s_sym), 500);

        // 7. Debug layer opacity scaling: min cell (100/6400) vs max cell (6400/6400 -> 0.55).
        let dl = hist.to_debug_layer();
        assert_eq!(dl.primitives.len(), 7);
        let mut opacities: Vec<f32> = dl
            .primitives
            .iter()
            .map(|p| match p {
                DebugPrimitive::Rect { opacity, .. } => *opacity,
                _ => panic!("expected Rect"),
            })
            .collect();
        opacities.sort_by(|a, b| a.total_cmp(b));
        let expected_min = 0.12 + 0.43 * (100.0 / 6400.0);
        assert!((opacities[0] - expected_min).abs() < 1e-5);
        assert!((*opacities.last().unwrap() - 0.55).abs() < 1e-5);
    }

    #[test]
    fn pathfinder_evaluator_exact_boundaries_track_via_and_counters() {
        let (board, n1, n2) = two_net_board();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let hist = SparseHistoryMap::new();

        // Case A: empty dynamic index returns 0 for both segment and via.
        {
            let mut empty_grid =
                CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut empty_grid, &hist, 1);
            assert_eq!(
                eval.eval_segment(
                    Segment::new(Point::mm(2.0, 2.0), Point::mm(4.0, 2.0)),
                    Nm::from_um(200),
                    0,
                    n2,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval.eval_via(
                    Point::mm(2.0, 2.0),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n2,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }

        // Case B: only tracks present (live_via_count == 0).
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            grid.insert_track(
                Segment::new(Point::mm(5.0, 5.0), Point::mm(10.0, 5.0)),
                Nm::from_um(200),
                0,
                n1,
            );
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut grid, &hist, 1);

            // Track-vs-track exact boundary: half_w(0.1) + half_w(0.1) + clr(0.15) = 0.35 mm.
            let seg_ok = Segment::new(Point::mm(5.0, 5.35), Point::mm(10.0, 5.35));
            assert_eq!(
                eval.eval_segment(seg_ok, Nm::from_um(200), 0, n2),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 1);
            assert_eq!(eval.dist_calls, 1);

            // 1 nm closer -> conflict!
            let seg_bad = Segment::new(
                Point::nm(5_000_000, 5_349_999),
                Point::nm(10_000_000, 5_349_999),
            );
            match eval.eval_segment(seg_bad, Nm::from_um(200), 0, n2) {
                DynamicEval::Allow { extra_cost_nm } => assert!(extra_cost_nm > CROSSING_BASE_NM),
                DynamicEval::Block(_) => panic!("must be negotiable"),
            }
            assert_eq!(eval.dyn_candidates, 2);
            assert_eq!(eval.dist_calls, 2);

            // Via-vs-track: via_r(0.3) + half_w(0.1) + clr(0.15) = 0.55 mm.
            // Same-net via at (7.0, 5.0) -> 0 penalty, 0 dist_calls.
            assert_eq!(
                eval.eval_via(
                    Point::mm(7.0, 5.0),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 3);
            assert_eq!(eval.dist_calls, 2);

            // Foreign via at exact 0.55 mm -> 0 penalty.
            assert_eq!(
                eval.eval_via(
                    Point::mm(7.0, 5.55),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n2,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 4);
            assert_eq!(eval.dist_calls, 3);

            // Foreign via 1 nm closer -> VIA_CONFLICT_BASE_NM (2_000_000).
            assert_eq!(
                eval.eval_via(
                    Point::nm(7_000_000, 5_549_999),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n2,
                ),
                DynamicEval::Allow {
                    extra_cost_nm: VIA_CONFLICT_BASE_NM
                }
            );
            assert_eq!(eval.dyn_candidates, 5);
            assert_eq!(eval.dist_calls, 4);
        }

        // Case C: only vias present (live_track_count == 0).
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
            // Via on layer 0 only (blind span 0..=0) at (10, 10).
            grid.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1,
            );
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut grid, &hist, 1);

            // Track on layer 1 (not spanned by via) -> 0 penalty, 0 dist_calls.
            assert_eq!(
                eval.eval_segment(
                    Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
                    Nm::from_um(200),
                    1,
                    n2,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 1);
            assert_eq!(eval.dist_calls, 0);

            // Same-net track on layer 0 -> 0 penalty, 0 dist_calls.
            assert_eq!(
                eval.eval_segment(
                    Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
                    Nm::from_um(200),
                    0,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 2);
            assert_eq!(eval.dist_calls, 0);

            // Foreign track on layer 0 at exact 0.55 mm -> 0 penalty.
            assert_eq!(
                eval.eval_segment(
                    Segment::new(Point::mm(8.0, 10.55), Point::mm(12.0, 10.55)),
                    Nm::from_um(200),
                    0,
                    n2,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, 3);
            assert_eq!(eval.dist_calls, 1);

            // Foreign track on layer 0 1 nm closer -> crossing_base + 2 * 0.55mm = 2.1mm.
            assert_eq!(
                eval.eval_segment(
                    Segment::new(
                        Point::nm(8_000_000, 10_549_999),
                        Point::nm(12_000_000, 10_549_999),
                    ),
                    Nm::from_um(200),
                    0,
                    n2,
                ),
                DynamicEval::Allow {
                    extra_cost_nm: 2_100_000
                }
            );
            assert_eq!(eval.dyn_candidates, 4);
            assert_eq!(eval.dist_calls, 2);

            // Via-vs-via: exact drill boundary (0.30 mm) is NOT drill-blocked, charges copper pen.
            assert_eq!(
                eval.eval_via(
                    Point::mm(10.3, 10.0),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n2,
                ),
                DynamicEval::Allow {
                    extra_cost_nm: VIA_CONFLICT_BASE_NM
                }
            );
            // Via-vs-via: exact copper boundary (0.75 mm) -> 0 penalty, exact counter check.
            let prev_cands = eval.dyn_candidates;
            let prev_dcalls = eval.dist_calls;
            assert_eq!(
                eval.eval_via(
                    Point::mm(10.75, 10.0),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n2,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dyn_candidates, prev_cands + 1);
            assert_eq!(eval.dist_calls, prev_dcalls + 1);
            // Via-vs-via: non-overlapping span (1..=1) at same center -> 0 penalty, 0 dist_calls.
            let prev_dcalls = eval.dist_calls;
            assert_eq!(
                eval.eval_via(
                    Point::mm(10.0, 10.0),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    1,
                    1,
                    n2,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(eval.dist_calls, prev_dcalls);
        }
    }

    #[test]
    fn detect_dynamic_conflicts_exact_boundaries_and_stagnation_radius_boundaries() {
        let (board, n1, n2) = two_net_board();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());

        // 1. Track-vs-track at exact clearance (0.35 mm): 0 conflicts.
        let t1 = grid.insert_track(
            Segment::new(Point::mm(2.0, 2.0), Point::mm(6.0, 2.0)),
            Nm::from_um(200),
            0,
            n1,
        );
        let t2 = grid.insert_track(
            Segment::new(Point::mm(2.0, 2.35), Point::mm(6.0, 2.35)),
            Nm::from_um(200),
            0,
            n2,
        );
        let (rep0, c0, d0) = detect_dynamic_conflicts(&static_idx, &mut grid, &[t1, t2], &[]);
        assert_eq!(rep0.count(), 0);
        assert_eq!(c0, 4);
        assert_eq!(d0, 1);

        // 1b. Track-vs-track 1 nm inside clearance (0.349999 mm), querying only &[t1] (t1.0 < t3.0)
        //     so `other_id.0 <= tid.0` is strictly distinguished from `>`.
        let t3 = grid.insert_track(
            Segment::new(
                Point::nm(2_000_000, 2_349_999),
                Point::nm(6_000_000, 2_349_999),
            ),
            Nm::from_um(200),
            0,
            n2,
        );
        let (rep_tt, _, _) = detect_dynamic_conflicts(&static_idx, &mut grid, &[t1], &[]);
        assert_eq!(rep_tt.count(), 1);
        assert_eq!(rep_tt.conflicts[0].net_a, n1);
        assert_eq!(rep_tt.conflicts[0].net_b, n2);
        grid.remove_track(t3);

        // 2. Track-vs-via: blind via on layer 0 at (10, 10), foreign track on layer 1 (no conflict)
        //    and foreign track on layer 0 at exact 0.55 mm (no conflict) and 1 nm closer (conflict!).
        let v_blind = grid.insert_via(
            Point::mm(10.0, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            0,
            n1,
        );
        let t_l1 = grid.insert_track(
            Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
            Nm::from_um(200),
            1,
            n2,
        );
        let t_same = grid.insert_track(
            Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
            Nm::from_um(200),
            0,
            n1,
        );
        let t_exact = grid.insert_track(
            Segment::new(Point::mm(8.0, 10.55), Point::mm(12.0, 10.55)),
            Nm::from_um(200),
            0,
            n2,
        );
        let (rep_ok, _, _) =
            detect_dynamic_conflicts(&static_idx, &mut grid, &[t_l1, t_same, t_exact], &[v_blind]);
        assert_eq!(rep_ok.count(), 0);

        let t_hit = grid.insert_track(
            Segment::new(
                Point::nm(8_000_000, 10_549_999),
                Point::nm(12_000_000, 10_549_999),
            ),
            Nm::from_um(200),
            0,
            n2,
        );
        let (rep_tv, c_tv, d_tv) =
            detect_dynamic_conflicts(&static_idx, &mut grid, &[t_hit], &[v_blind]);
        assert_eq!(rep_tv.count(), 1);
        assert_eq!(rep_tv.conflicts[0].lo_layer, 0);
        assert_eq!(rep_tv.conflicts[0].hi_layer, 0);
        assert_eq!(c_tv, 4);
        assert_eq!(d_tv, 1);

        // 3. Via-vs-via exact boundaries:
        //    - Same-net at exact drill boundary (0.30 mm) -> 0 conflicts.
        //    - Same-net 1 nm inside drill boundary -> 1 conflict (drill overlap).
        //    - Foreign at exact copper boundary (0.75 mm) -> 0 conflicts.
        let mut vgrid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let va = vgrid.insert_via(
            Point::mm(10.0, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1,
        );
        let vb_same_ok = vgrid.insert_via(
            Point::mm(10.3, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1,
        );
        let vc_for_ok = vgrid.insert_via(
            Point::mm(9.25, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n2,
        );
        let (rep_vok, _, _) =
            detect_dynamic_conflicts(&static_idx, &mut vgrid, &[], &[va, vb_same_ok, vc_for_ok]);
        assert_eq!(rep_vok.count(), 0);

        let vd_same_drill = vgrid.insert_via(
            Point::nm(10_299_999, 10_000_000),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1,
        );
        let (rep_vdrill, c_vd, d_vd) =
            detect_dynamic_conflicts(&static_idx, &mut vgrid, &[], &[va, vd_same_drill]);
        assert_eq!(rep_vdrill.count(), 1);
        assert_eq!(c_vd, 8);
        assert_eq!(d_vd, 3);
        // Same-net drill overlap uses clr = 0 (expanded by 1 nm), not foreign clearance (150_000 nm).
        assert_eq!(
            rep_vdrill.conflicts[0].overlap_bbox,
            Rect {
                min: Point::nm(9_999_998, 9_699_999),
                max: Point::nm(10_300_001, 10_300_001),
            }
        );

        // 4. Stagnation neighbor exact radius boundary (radius = 1.0 mm):
        //    - Track with width 0.2mm (half_w = 0.1mm): centerline at 1.1mm -> edge dist 1.0mm (IN),
        //      centerline at 1.100001mm -> edge dist > 1.0mm (OUT).
        //    - Via with diam 0.6mm (r = 0.3mm): center at 1.3mm -> edge dist 1.0mm (IN),
        //      center at 1.300001mm -> edge dist > 1.0mm (OUT).
        let mut ngrid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let n3 = NetId(3);
        let n4 = NetId(4);
        ngrid.insert_track(
            Segment::new(Point::mm(5.0, 11.1), Point::mm(15.0, 11.1)),
            Nm::from_um(200),
            0,
            n1,
        );
        ngrid.insert_track(
            Segment::new(Point::mm(10.85, 10.85), Point::mm(11.5, 11.5)),
            Nm::from_um(200),
            0,
            n2,
        );
        ngrid.insert_via(
            Point::mm(10.0, 8.7),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n3,
        );
        ngrid.insert_via(
            Point::mm(10.95, 10.95),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n4,
        );
        let conflict = DynamicConflict {
            net_a: NetId(99),
            net_b: NetId(100),
            lo_layer: 0,
            hi_layer: 0,
            overlap_bbox: Rect::from_mm(9.9, 9.9, 10.1, 10.1),
            center: Point::mm(10.0, 10.0),
        };
        let neighbors = find_stagnation_neighbor_nets(&mut ngrid, &[conflict], 1_000_000);
        assert!(neighbors.contains(&n1));
        assert!(!neighbors.contains(&n2));
        assert!(neighbors.contains(&n3));
        assert!(!neighbors.contains(&n4));
    }

    #[test]
    fn history_cell_helpers_handle_negative_coords() {
        assert_eq!(history_cell_coord(0), 0);
        assert_eq!(history_cell_coord(499_999), 0);
        assert_eq!(history_cell_coord(500_000), 1);
        assert_eq!(history_cell_coord(-1), -1);
        assert_eq!(history_cell_coord(-500_000), -1);
        assert_eq!(history_cell_coord(-500_001), -2);
        let r = history_cell_rect(-1, 2);
        assert_eq!(r.min, Point::nm(-500_000, 1_000_000));
        assert_eq!(r.max, Point::nm(0, 1_500_000));
        let _ = LayerId::TOP;
    }

    #[test]
    fn pathfinder_eval_and_detect_conflicts_hole_clearance_and_h2h_boundaries() {
        let make_board = |min_hole_clr: Option<i64>, min_h2h: Option<i64>| {
            let mut bb =
                Board::builder("pf_hole", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).rules(DesignRules {
                    clearance: Nm::from_um(150),
                    trace_width: Nm::from_um(200),
                    via_diameter: Nm::from_um(600),
                    via_drill: Nm::from_um(300),
                    edge_clearance: Nm::from_um(250),
                    min_hole_clearance: min_hole_clr.map(Nm),
                    min_hole_to_hole: min_h2h.map(Nm),
                    ..DesignRules::default()
                });
            let n1 = bb.add_net("N1");
            let n2 = bb.add_net("N2");
            (bb.build(), n1, n2)
        };

        // 1. PathFinderDynamicEvaluator::eval_segment vs foreign dynamic via (lines 461-462).
        {
            let (board, n1, n2) = make_board(Some(500_000), None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_idx.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(400),
                0,
                1,
                n2,
            );
            let history = SparseHistoryMap::default();
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &history, 0);

            // half_w=100k, dv_r=300k, dv_drill_r=200k, clr=150k, min_hole_clr=500k.
            // cu_req_center = 550k, hole_req_center = 800k.
            let seg_hit = Segment::new(
                Point::nm(8_000_000, 10_799_000),
                Point::nm(12_000_000, 10_799_000),
            );
            match eval.eval_segment(seg_hit, Nm::from_um(200), 0, n1) {
                DynamicEval::Allow { extra_cost_nm } => assert!(extra_cost_nm > 0),
                other => panic!("expected Allow with penalty, got {other:?}"),
            }
            let seg_ok = Segment::new(
                Point::nm(8_000_000, 10_800_000),
                Point::nm(12_000_000, 10_800_000),
            );
            assert_eq!(
                eval.eval_segment(seg_ok, Nm::from_um(200), 0, n1),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }
        {
            // min_hole_clr == 0 with drill > diameter (kills line 461 > -> >=).
            let (board, n1, n2) = make_board(None, None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_idx.insert_via(Point::mm(10.0, 10.0), Nm::ZERO, Nm::from_um(800), 0, 1, n2);
            let history = SparseHistoryMap::default();
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &history, 0);
            let seg_ok = Segment::new(
                Point::nm(8_000_000, 10_300_000),
                Point::nm(12_000_000, 10_300_000),
            );
            assert_eq!(
                eval.eval_segment(seg_ok, Nm::from_um(200), 0, n1),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }

        // 2. PathFinderDynamicEvaluator::eval_via same-net h2h (line 540).
        {
            let (board, n1, _) = make_board(None, Some(400_000));
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_idx.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
            );
            let history = SparseHistoryMap::default();
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &history, 0);
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_699_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Block(None)
            );
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_700_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_750_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }

        // 3. PathFinderDynamicEvaluator::eval_via foreign via h2h (lines 554-556).
        {
            let (board, n1, n2) = make_board(None, Some(800_000));
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_idx.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n2,
            );
            let history = SparseHistoryMap::default();
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &history, 0);
            // cu_req = 750k, h2h_req = 150k + 150k + 800k = 1_100k.
            match eval.eval_via(
                Point::nm(11_099_000, 10_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
            ) {
                DynamicEval::Allow { extra_cost_nm } => assert!(extra_cost_nm > 0),
                other => panic!("expected Allow with penalty, got {other:?}"),
            }
            assert_eq!(
                eval.eval_via(
                    Point::nm(11_100_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval.eval_via(
                    Point::nm(11_200_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }

        // 4. PathFinderDynamicEvaluator::eval_via foreign via asymmetric hole_clr (lines 550-553).
        {
            let (board, n1, n2) = make_board(Some(500_000), None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let history = SparseHistoryMap::default();

            let mut dyn_a = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_a.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(1000),
                Nm::from_um(200),
                0,
                1,
                n2,
            );
            let mut eval_a = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_a, &history, 0);
            match eval_a.eval_via(
                Point::nm(11_149_000, 10_000_000),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n1,
            ) {
                DynamicEval::Allow { extra_cost_nm } => assert!(extra_cost_nm > 0),
                other => panic!("expected Allow with penalty, got {other:?}"),
            }
            assert_eq!(
                eval_a.eval_via(
                    Point::nm(11_150_000, 10_000_000),
                    Nm::from_um(400),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval_a.eval_via(
                    Point::nm(11_200_000, 10_000_000),
                    Nm::from_um(400),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );

            let mut dyn_b = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_b.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n2,
            );
            let mut eval_b = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_b, &history, 0);
            match eval_b.eval_via(
                Point::nm(11_149_000, 10_000_000),
                Nm::from_um(1000),
                Nm::from_um(200),
                0,
                1,
                n1,
            ) {
                DynamicEval::Allow { extra_cost_nm } => assert!(extra_cost_nm > 0),
                other => panic!("expected Allow with penalty, got {other:?}"),
            }
            assert_eq!(
                eval_b.eval_via(
                    Point::nm(11_150_000, 10_000_000),
                    Nm::from_um(1000),
                    Nm::from_um(200),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }
        {
            // min_hole_clr == 0 with candidate drill > diameter (kills line 550 > -> >=).
            let (board, n1, n2) = make_board(None, None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_idx.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(400),
                Nm::from_um(100),
                0,
                1,
                n2,
            );
            let history = SparseHistoryMap::default();
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &history, 0);
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_400_000, 10_000_000),
                    Nm::ZERO,
                    Nm::from_um(600),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }

        // 5. PathFinderDynamicEvaluator::eval_via vs foreign track hole_clr (line 587).
        {
            let (board, n1, n2) = make_board(Some(500_000), None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_idx.insert_track(
                Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
                Nm::from_um(200),
                0,
                n2,
            );
            let history = SparseHistoryMap::default();
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &history, 0);
            match eval.eval_via(
                Point::nm(10_000_000, 10_799_000),
                Nm::from_um(600),
                Nm::from_um(400),
                0,
                1,
                n1,
            ) {
                DynamicEval::Allow { extra_cost_nm } => assert!(extra_cost_nm > 0),
                other => panic!("expected Allow with penalty, got {other:?}"),
            }
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_000_000, 10_800_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_000_000, 10_850_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }
        {
            // min_hole_clr == 0 with candidate drill > diameter (kills line 587 > -> >=).
            let (board, n1, n2) = make_board(None, None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            dyn_idx.insert_track(
                Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
                Nm::from_um(200),
                0,
                n2,
            );
            let history = SparseHistoryMap::default();
            let mut eval = PathFinderDynamicEvaluator::new(&static_idx, &mut dyn_idx, &history, 0);
            assert_eq!(
                eval.eval_via(
                    Point::nm(10_000_000, 10_300_000),
                    Nm::ZERO,
                    Nm::from_um(800),
                    0,
                    1,
                    n1,
                ),
                DynamicEval::Allow { extra_cost_nm: 0 }
            );
        }

        // 6. detect_dynamic_conflicts: track-vs-via hole_clr + exact overlap_bbox (lines 731-733).
        {
            let (board, n1, n2) = make_board(Some(500_000), None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();

            let mut g_hit = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let t_id = g_hit.insert_track(
                Segment::new(
                    Point::nm(8_000_000, 10_799_000),
                    Point::nm(12_000_000, 10_799_000),
                ),
                Nm::from_um(200),
                0,
                n1,
            );
            let v_id = g_hit.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(400),
                0,
                1,
                n2,
            );
            let t_bb = g_hit.track(t_id).unwrap().bbox;
            let v_bb = g_hit.via(v_id).unwrap().bbox;
            let (rep, _, _) = detect_dynamic_conflicts(&static_idx, &mut g_hit, &[t_id], &[v_id]);
            assert_eq!(rep.count(), 1);
            // annular = (600k - 400k)/2 = 100k; expand_clr = max(150k, 500k - 100k) = 400k.
            let expected_bb = rect_intersection(
                t_bb.expand_saturating(Nm(400_000)),
                v_bb.expand_saturating(Nm(400_000)),
            )
            .unwrap();
            assert_eq!(rep.conflicts[0].overlap_bbox, expected_bb);

            for dist in [800_000_i64, 850_000_i64] {
                let mut g_ok = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let tid = g_ok.insert_track(
                    Segment::new(
                        Point::nm(8_000_000, 10_000_000 + dist),
                        Point::nm(12_000_000, 10_000_000 + dist),
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                );
                let vid = g_ok.insert_via(
                    Point::mm(10.0, 10.0),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n2,
                );
                let (rep, _, _) = detect_dynamic_conflicts(&static_idx, &mut g_ok, &[tid], &[vid]);
                assert_eq!(rep.count(), 0, "dist={dist} should be conflict-free");
            }
        }
        {
            // min_hole_clr == 0 with drill > diameter (kills line 731 > -> >=).
            let (board, n1, n2) = make_board(None, None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut g = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let tid = g.insert_track(
                Segment::new(
                    Point::nm(8_000_000, 10_300_000),
                    Point::nm(12_000_000, 10_300_000),
                ),
                Nm::from_um(200),
                0,
                n1,
            );
            let vid = g.insert_via(Point::mm(10.0, 10.0), Nm::ZERO, Nm::from_um(800), 0, 1, n2);
            let (rep, _, _) = detect_dynamic_conflicts(&static_idx, &mut g, &[tid], &[vid]);
            assert_eq!(rep.count(), 0);
        }

        // 7. detect_dynamic_conflicts: via-vs-via h2h + exact overlap_bbox (lines 776, 792-797).
        {
            let (board, n1, _) = make_board(None, Some(600_000));
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut g = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            // annular1 = (500k - 300k)/2 = 100k, annular2 = (400k - 300k)/2 = 50k.
            // h2h_sep = 150k + 150k + 600k = 900k; expand_clr = 600k - (100k + 50k) = 450k.
            let v1 = g.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(500),
                Nm::from_um(300),
                0,
                1,
                n1,
            );
            let v2 = g.insert_via(
                Point::nm(10_899_000, 10_000_000),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n1,
            );
            let bb1 = g.via(v1).unwrap().bbox;
            let bb2 = g.via(v2).unwrap().bbox;
            let (rep, _, _) = detect_dynamic_conflicts(&static_idx, &mut g, &[], &[v1, v2]);
            assert_eq!(rep.count(), 1);
            let expected_bb = rect_intersection(
                bb1.expand_saturating(Nm(450_000)),
                bb2.expand_saturating(Nm(450_000)),
            )
            .unwrap();
            assert_eq!(rep.conflicts[0].overlap_bbox, expected_bb);
        }

        // 8. detect_dynamic_conflicts: via-vs-via foreign asymmetric hole_clr + same-net guard (lines 784-794).
        {
            let (board, n1, n2) = make_board(Some(500_000), None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();

            // Branch A: v1=(400k, 300k) annular1=50k, v2=(1000k, 200k) annular2=400k.
            let mut ga = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let v1 = ga.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n1,
            );
            let v2 = ga.insert_via(
                Point::nm(11_149_000, 10_000_000),
                Nm::from_um(1000),
                Nm::from_um(200),
                0,
                1,
                n2,
            );
            let bb1 = ga.via(v1).unwrap().bbox;
            let bb2 = ga.via(v2).unwrap().bbox;
            let (rep, _, _) = detect_dynamic_conflicts(&static_idx, &mut ga, &[], &[v1, v2]);
            assert_eq!(rep.count(), 1);
            let expected_bb = rect_intersection(
                bb1.expand_saturating(Nm(450_000)),
                bb2.expand_saturating(Nm(450_000)),
            )
            .unwrap();
            assert_eq!(rep.conflicts[0].overlap_bbox, expected_bb);

            for dist in [1_150_000_i64, 1_200_000_i64] {
                let mut g_ok = CoarseBinGrid::with_default_bin_size(board.outline, 2);
                let va = g_ok.insert_via(
                    Point::mm(10.0, 10.0),
                    Nm::from_um(400),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                );
                let vb = g_ok.insert_via(
                    Point::nm(10_000_000 + dist, 10_000_000),
                    Nm::from_um(1000),
                    Nm::from_um(200),
                    0,
                    1,
                    n2,
                );
                let (rep, _, _) = detect_dynamic_conflicts(&static_idx, &mut g_ok, &[], &[va, vb]);
                assert_eq!(rep.count(), 0);
            }

            // Branch B: v1=(1000k, 200k) annular1=400k, v2=(400k, 300k) annular2=50k.
            let mut gb = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let v1b = gb.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(1000),
                Nm::from_um(200),
                0,
                1,
                n1,
            );
            let v2b = gb.insert_via(
                Point::nm(11_149_000, 10_000_000),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n2,
            );
            let bb1b = gb.via(v1b).unwrap().bbox;
            let bb2b = gb.via(v2b).unwrap().bbox;
            let (rep_b, _, _) = detect_dynamic_conflicts(&static_idx, &mut gb, &[], &[v1b, v2b]);
            assert_eq!(rep_b.count(), 1);
            let expected_bbb = rect_intersection(
                bb1b.expand_saturating(Nm(450_000)),
                bb2b.expand_saturating(Nm(450_000)),
            )
            .unwrap();
            assert_eq!(rep_b.conflicts[0].overlap_bbox, expected_bbb);

            // Same-net vias within hole_clr must NOT report hole_conflict (kills line 784 != -> ==).
            let mut g_same = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let vs1 = g_same.insert_via(
                Point::mm(10.0, 10.0),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n1,
            );
            let vs2 = g_same.insert_via(
                Point::nm(11_000_000, 10_000_000),
                Nm::from_um(1000),
                Nm::from_um(200),
                0,
                1,
                n1,
            );
            let (rep_s, _, _) =
                detect_dynamic_conflicts(&static_idx, &mut g_same, &[], &[vs1, vs2]);
            assert_eq!(rep_s.count(), 0);
        }
        {
            // Foreign vias with min_hole_clr == 0 and drill > diameter (kills line 785 > -> >=).
            let (board, n1, n2) = make_board(None, None);
            let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let mut g = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let v1 = g.insert_via(Point::mm(10.0, 10.0), Nm::ZERO, Nm::from_um(600), 0, 1, n1);
            let v2 = g.insert_via(
                Point::nm(10_400_000, 10_000_000),
                Nm::from_um(400),
                Nm::from_um(100),
                0,
                1,
                n2,
            );
            let (rep, _, _) = detect_dynamic_conflicts(&static_idx, &mut g, &[], &[v1, v2]);
            assert_eq!(rep.count(), 0);
        }
    }
}
