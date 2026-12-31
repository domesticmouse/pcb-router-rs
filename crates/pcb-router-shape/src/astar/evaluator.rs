//! Pluggable dynamic copper legality/cost hooks for Hybrid C2 A\*.

use pcb_core::distance::{point_to_segment_distance_nm, segment_to_segment_distance_nm};
use pcb_core::{NetId, Nm, Point, Rect, Segment};

use crate::inflation::OctEnvelope;
use crate::spatial::{DynamicSpatialIndex, StaticIndex};

/// Outcome of evaluating dynamic (non-static) cost and legality for a candidate A\* move.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DynamicEval {
    /// Move is allowed with `extra_cost_nm` added to `g` (e.g., PathFinder present + history
    /// congestion, pour-crossing penalty, antipad-web penalty).
    Allow {
        /// Additional exact nm-equivalent cost charged to this move.
        extra_cost_nm: u64,
    },
    /// Move is hard-blocked by dynamic copper (used in Slice 3 single-pass mode and for
    /// hard same-net **Drill Overlap**). Optionally supplies an inflated [`OctEnvelope`]
    /// around the blocking dynamic primitive for clearance-hugging walkaround.
    Block(Option<OctEnvelope>),
}

/// Pluggable dynamic-cost and dynamic-clearance callback for Hybrid C2 A\*.
///
/// Slice 3 supplies [`StrictDynamicEvaluator`] (hard-blocking any dynamic conflict and
/// returning the blocking primitive's inflated [`OctEnvelope`]).
/// Slice 4 plugs in a PathFinder evaluator returning `DynamicEval::Allow { extra_cost_nm }`
/// from live present congestion + `SparseHistoryMap` without modifying A\*.
pub trait DynamicCostHook {
    /// Evaluate dynamic cost or blocking for a candidate track segment on `layer_idx`.
    fn eval_segment(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynamicEval;

    /// Evaluate dynamic cost or blocking for a candidate via at `pos` spanning
    /// `lo_layer..=hi_layer`.
    fn eval_via(
        &mut self,
        pos: Point,
        diameter: Nm,
        drill: Nm,
        lo_layer: u8,
        hi_layer: u8,
        net: NetId,
    ) -> DynamicEval;
}

/// Strict single-pass [`DynamicCostHook`] that hard-blocks any dynamic copper clearance or
/// **Drill Overlap** violation against `dyn_idx` and synthesizes an [`OctEnvelope`] around
/// the blocking track or via for Hybrid C2 walkaround.
pub struct StrictDynamicEvaluator<'a, D: DynamicSpatialIndex> {
    static_idx: &'a StaticIndex<'a>,
    dyn_idx: &'a mut D,
    /// Number of dynamic broadphase candidates inspected.
    pub dyn_candidates: u64,
    /// Number of exact `pcb_core::distance` calls executed against dynamic copper.
    pub dist_calls: u64,
}

impl<'a, D: DynamicSpatialIndex> StrictDynamicEvaluator<'a, D> {
    /// Create a new strict dynamic evaluator over `static_idx` and `dyn_idx`.
    pub fn new(static_idx: &'a StaticIndex<'a>, dyn_idx: &'a mut D) -> Self {
        Self {
            static_idx,
            dyn_idx,
            dyn_candidates: 0,
            dist_calls: 0,
        }
    }
}

impl<D: DynamicSpatialIndex> DynamicCostHook for StrictDynamicEvaluator<'_, D> {
    fn eval_segment(&mut self, seg: Segment, width: Nm, layer_idx: u8, net: NetId) -> DynamicEval {
        if self.dyn_idx.live_track_count() == 0 && self.dyn_idx.live_via_count() == 0 {
            return DynamicEval::Allow { extra_cost_nm: 0 };
        }
        let half_w = width.half_f64();
        let half_w_ceil = width.half_ceil().0.max(0);
        let max_clr = self.static_idx.max_board_clearance_nm();
        let sbb = seg.bbox();
        let q = sbb.expand_saturating(Nm(half_w_ceil.saturating_add(max_clr).saturating_add(2)));

        // 1. Dynamic tracks on layer_idx.
        if self.dyn_idx.live_track_count() != 0 {
            let mut blocked_env: Option<OctEnvelope> = None;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_tracks(layer_idx, q, |_, dt| {
                cands += 1;
                if blocked_env.is_some() || dt.net == net {
                    return;
                }
                dcalls += 1;
                let clr = self
                    .static_idx
                    .effective_clearance_nm(Some(net), Some(dt.net));
                let actual =
                    segment_to_segment_distance_nm(seg, dt.seg) - half_w - dt.width.half_f64();
                if actual < clr as f64 {
                    let dt_hw = dt.width.half_ceil().0.max(0);
                    blocked_env = Some(OctEnvelope::from_segment(
                        dt.seg,
                        Nm(dt_hw),
                        Nm(half_w_ceil.saturating_add(clr)),
                    ));
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
            if blocked_env.is_some() {
                return DynamicEval::Block(blocked_env);
            }
        }

        // 2. Dynamic vias spanning layer_idx.
        let min_hole_clr_nm = self.static_idx.min_hole_clearance_nm();
        let min_hole_clr = min_hole_clr_nm as f64;
        if self.dyn_idx.live_via_count() != 0 {
            let mut blocked_env: Option<OctEnvelope> = None;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                if blocked_env.is_some() || dv.net == net || !dv.spans_layer(layer_idx) {
                    return;
                }
                dcalls += 1;
                let clr = self
                    .static_idx
                    .effective_clearance_nm(Some(net), Some(dv.net));
                let dist = point_to_segment_distance_nm(dv.pos, seg);
                let actual = dist - half_w - dv.diameter.half_f64();
                let hole_violated =
                    min_hole_clr > 0.0 && (dist - half_w - dv.drill.half_f64() < min_hole_clr);
                if actual < clr as f64 || hole_violated {
                    let dv_r = dv.diameter.half_ceil().0.max(0);
                    let cu_off = dv_r.saturating_add(clr);
                    let hole_off = if min_hole_clr_nm > 0 {
                        dv.drill
                            .half_ceil()
                            .0
                            .max(0)
                            .saturating_add(min_hole_clr_nm)
                    } else {
                        0
                    };
                    let eff_r = cu_off.max(hole_off);
                    blocked_env =
                        Some(OctEnvelope::from_circle(dv.pos, Nm(eff_r), Nm(half_w_ceil)));
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
            if blocked_env.is_some() {
                return DynamicEval::Block(blocked_env);
            }
        }

        DynamicEval::Allow { extra_cost_nm: 0 }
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
        if self.dyn_idx.live_track_count() == 0 && self.dyn_idx.live_via_count() == 0 {
            return DynamicEval::Allow { extra_cost_nm: 0 };
        }
        let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
        let via_r = diameter.half_f64();
        let via_r_ceil = diameter.max(drill).half_ceil().0.max(0);
        let via_drill_r = drill.half_f64();
        let max_clr = self.static_idx.max_board_clearance_nm();
        let pbb = Rect::new(pos, pos);
        let q = pbb.expand_saturating(Nm(via_r_ceil.saturating_add(max_clr).saturating_add(2)));

        // 1. Dynamic vias with overlapping Via Spans (drill overlap / hole-to-hole for ANY net + foreign clearance / hole clearance).
        let min_hole_clr = self.static_idx.min_hole_clearance_nm() as f64;
        let min_hole_to_hole = self.static_idx.min_hole_to_hole_nm() as f64;
        if self.dyn_idx.live_via_count() != 0 {
            let mut blocked = false;
            let mut cands = 0u64;
            let mut dcalls = 0u64;
            self.dyn_idx.query_vias(q, |_, dv| {
                cands += 1;
                if blocked || !dv.spans_overlap(lo, hi) {
                    return;
                }
                dcalls += 1;
                let center_dist = pos.distance_nm(dv.pos);
                if center_dist < via_drill_r + dv.drill.half_f64() + min_hole_to_hole {
                    blocked = true;
                    return;
                }
                if dv.net != net {
                    let clr = self
                        .static_idx
                        .effective_clearance_nm(Some(net), Some(dv.net))
                        as f64;
                    let cu_violated = center_dist - via_r - dv.diameter.half_f64() < clr;
                    let hole_violated = min_hole_clr > 0.0
                        && ((center_dist - via_drill_r - dv.diameter.half_f64())
                            .min(center_dist - via_r - dv.drill.half_f64())
                            < min_hole_clr);
                    if cu_violated || hole_violated {
                        blocked = true;
                    }
                }
            });
            self.dyn_candidates += cands;
            self.dist_calls += dcalls;
            if blocked {
                return DynamicEval::Block(None);
            }
        }

        // 2. Dynamic foreign tracks on every spanned layer.
        if self.dyn_idx.live_track_count() != 0 {
            for li in lo..=hi {
                let mut blocked = false;
                let mut cands = 0u64;
                let mut dcalls = 0u64;
                self.dyn_idx.query_tracks(li, q, |_, dt| {
                    cands += 1;
                    if blocked || dt.net == net {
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
                        blocked = true;
                    }
                });
                self.dyn_candidates += cands;
                self.dist_calls += dcalls;
                if blocked {
                    return DynamicEval::Block(None);
                }
            }
        }

        DynamicEval::Allow { extra_cost_nm: 0 }
    }
}
