//! Stage 3: Toggleable trace spreading / corridor centering and targeted crosstalk-relief
//! spreading/jogging for post-routing optimization (ADR-0015 / #178, #418).
//!
//! Performs up to `2` passes of exact integer octilinear slides via `8`-step 3-segment binary
//! search capped at `min(2 * clearance, 1.0 mm)`, accepting moves `>= 10 µm` (`10_000 nm`) that
//! improve corridor centering without regressing wirelength or ADR-0011 pour-crossing penalty.
//! For `target_width` segments with a same-layer, different-net, non-poured parallel foreign
//! track (`|u · v| >= 0.999`, Edge-to-Edge Clearance `< min(2 * pair_clearance, pair_clearance + 1.0 mm)`,
//! axial overlap `>= 2.0 mm`), runs targeted crosstalk-relief mode: bounded-wirelength outward
//! triplet slides and exact-integer octilinear local jog insertion (45° chamfers for H/V, H/V
//! chamfers for 45°), followed by zero-length removal and collinear merge only.

use std::f64::consts::SQRT_2;
use std::ops::ControlFlow;

use pcb_core::distance::segment_to_segment_distance_nm;
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{LayerRole, NetId, Nm, Point, Segment, Track, is_octilinear};
use rustc_hash::{FxHashMap, FxHashSet};

use super::cleanup::merge_collinear_edges;
use super::{
    OptEdge, OptVia, PostOptContext, PostOptStats, TRACE_SPREAD_MAX_CAP_NM,
    TRACE_SPREAD_MIN_MOVE_NM, build_adjacency, compute_net_anchors, other_endpoint,
    remove_zero_and_duplicate_edges,
};
use crate::pour_penalties::{PourCrossScratch, PourPenalties};
use crate::spatial::{CoarseBinGrid, DynamicSpatialIndex};

/// Number of binary search steps per side during trace spreading (`7–8` steps per #178).
const TRACE_SPREAD_BSEARCH_STEPS: usize = 8;

/// Maximum trace-spreading passes (global passes in two-phase `run_post_optimization` or
/// per-net passes in `optimize_net`; ADR-0015 / #178, #418).
pub(super) const TRACE_SPREAD_MAX_PASSES: usize = 2;

/// Minimum `|u · v|` cosine threshold for parallel segment detection (`XT-001` / #418).
const PARALLEL_COS_THRESHOLD: f64 = 0.999;

/// Minimum axial overlap length (`2.0 mm`) to trigger targeted crosstalk-relief spreading (#418).
const CROSSTALK_MIN_OVERLAP_NM: f64 = 2_000_000.0;

/// Four consecutive vertices `[P, A, B, Q]` defining a 3-segment slide triplet
/// `(P -> A, A -> B, B -> Q)`.
pub(super) type TripletEndpoints = [Point; 4];

/// Exact integer parameterization for sliding an octilinear segment `A -> B` perpendicularly
/// along its adjacent octilinear neighbors `P -> A` and `B -> Q`.
#[derive(Copy, Clone, Debug)]
pub(super) struct SlideGeometry {
    a: Point,
    b: Point,
    /// Change in `a` per unit `k`: `a'(k) = a + k * (da_x, da_y)`.
    da_x: i64,
    da_y: i64,
    /// Change in `b` per unit `k`: `b'(k) = b + k * (db_x, db_y)`.
    db_x: i64,
    db_y: i64,
    /// `true` if `A -> B` is a 45° diagonal (Euclidean shift per unit `k` is `sqrt(2)`).
    is_diagonal: bool,
    /// Maximum legal positive `k` (`>= 0`, clamped by neighbor non-reversal and cap).
    k_pos_max: i64,
    /// Maximum legal negative `k` magnitude (`>= 0`, so `k in [-k_neg_max, +k_pos_max]`).
    k_neg_max: i64,
}

impl SlideGeometry {
    /// Compute exact octilinear slide geometry for `P -> A -> B -> Q`, capped at `cap_nm`.
    /// Returns `None` if `A -> B` or either neighbor cannot slide cleanly without breaking
    /// octilinearity.
    pub(super) fn new(p: Point, a: Point, b: Point, q: Point, cap_nm: i64) -> Option<Self> {
        if cap_nm <= 0 || a == b || p == a || b == q || p == q {
            return None;
        }
        if !is_octilinear(p, a) || !is_octilinear(a, b) || !is_octilinear(b, q) {
            return None;
        }

        let dx = b.x.0 - a.x.0;
        let dy = b.y.0 - a.y.0;
        let ux_p = (a.x.0 - p.x.0).signum();
        let uy_p = (a.y.0 - p.y.0).signum();
        let ux_q = (b.x.0 - q.x.0).signum();
        let uy_q = (b.y.0 - q.y.0).signum();

        let (da_x, da_y, db_x, db_y, is_diagonal, k_cap) = if dy == 0 {
            // Horizontal A -> B: slide in Y by k.
            if uy_p == 0 || uy_q == 0 {
                return None;
            }
            (ux_p * uy_p, 1, ux_q * uy_q, 1, false, cap_nm)
        } else if dx == 0 {
            // Vertical A -> B: slide in X by k.
            if ux_p == 0 || ux_q == 0 {
                return None;
            }
            (1, ux_p * uy_p, 1, ux_q * uy_q, false, cap_nm)
        } else {
            // 45° diagonal A -> B: normal (nx, ny) = (-sy, sx), slide by k * (nx, ny).
            let sx = dx.signum();
            let sy = dy.signum();
            let nx = -sy;
            let ny = sx;

            // Neighbor P -> A slide per unit k.
            let (da_x, da_y) = if uy_p == 0 {
                // Horizontal P -> A: slides by 2*k*nx in X.
                (2 * nx, 0)
            } else if ux_p == 0 {
                // Vertical P -> A: slides by 2*k*ny in Y.
                (0, 2 * ny)
            } else if ux_p * sx + uy_p * sy == 0 {
                // Perpendicular 45° P -> A: slides by k*(nx, ny).
                (nx, ny)
            } else {
                // Collinear 45° P -> A.
                return None;
            };

            // Neighbor Q -> B slide per unit k.
            let (db_x, db_y) = if uy_q == 0 {
                (2 * nx, 0)
            } else if ux_q == 0 {
                (0, 2 * ny)
            } else if ux_q * sx + uy_q * sy == 0 {
                (nx, ny)
            } else {
                return None;
            };

            let k_cap = ((cap_nm as f64) / SQRT_2).floor() as i64;
            (da_x, da_y, db_x, db_y, true, k_cap)
        };

        if k_cap <= 0 {
            return None;
        }

        // Compute non-reversal bounds on k for P->A', B'->Q, and A'->B'.
        let mut k_min = -k_cap;
        let mut k_max = k_cap;

        // Helper: enforce `init_len + k * rate >= 0` (where `init_len >= 0`).
        let mut clamp_non_neg = |init_len: i64, rate: i64| {
            if rate > 0 {
                // k >= -floor(init_len / rate)
                k_min = k_min.max(-(init_len / rate));
            } else if rate < 0 {
                // k <= floor(init_len / (-rate))
                k_max = k_max.min(init_len / (-rate));
            }
        };

        // 1. Non-reversal of P -> A': project onto unit-like direction (ux_p, uy_p).
        if ux_p != 0 {
            clamp_non_neg((a.x.0 - p.x.0).abs(), da_x * ux_p);
        } else {
            clamp_non_neg((a.y.0 - p.y.0).abs(), da_y * uy_p);
        }

        // 2. Non-reversal of Q -> B': project onto (ux_q, uy_q).
        if ux_q != 0 {
            clamp_non_neg((b.x.0 - q.x.0).abs(), db_x * ux_q);
        } else {
            clamp_non_neg((b.y.0 - q.y.0).abs(), db_y * uy_q);
        }

        // 3. Non-reversal of A' -> B': project onto (dx.signum(), dy.signum()).
        if dx != 0 {
            let sx = dx.signum();
            clamp_non_neg(dx.abs(), (db_x - da_x) * sx);
        } else {
            let sy = dy.signum();
            clamp_non_neg(dy.abs(), (db_y - da_y) * sy);
        }

        let k_pos_max = k_max.max(0);
        let k_neg_max = (-k_min).max(0);
        if k_pos_max == 0 && k_neg_max == 0 {
            return None;
        }

        Some(Self {
            a,
            b,
            da_x,
            da_y,
            db_x,
            db_y,
            is_diagonal,
            k_pos_max,
            k_neg_max,
        })
    }

    #[inline]
    pub(super) fn shifted_points(&self, k: i64) -> (Point, Point) {
        let a_p = Point::nm(
            self.a.x.0.saturating_add(k.saturating_mul(self.da_x)),
            self.a.y.0.saturating_add(k.saturating_mul(self.da_y)),
        );
        let b_p = Point::nm(
            self.b.x.0.saturating_add(k.saturating_mul(self.db_x)),
            self.b.y.0.saturating_add(k.saturating_mul(self.db_y)),
        );
        (a_p, b_p)
    }

    #[inline]
    pub(super) fn shift_magnitude_nm(&self, k: i64) -> i64 {
        let ak = k.abs();
        if self.is_diagonal {
            (ak as f64 * SQRT_2).round() as i64
        } else {
            ak
        }
    }
}

/// Check legality of the 3-segment shifted triplet `(P -> A', A' -> B', B' -> Q)`.
fn is_triplet_legal(
    ctx: &mut PostOptContext<'_, '_>,
    pts: TripletEndpoints,
    width: Nm,
    layer_idx: u8,
    net: NetId,
) -> bool {
    let [p, a_p, b_p, q] = pts;
    for (u, v) in [(p, a_p), (a_p, b_p), (b_p, q)] {
        if u != v && !ctx.is_segment_fully_legal(Segment::new(u, v), width, layer_idx, net) {
            return false;
        }
    }
    true
}

#[inline]
pub(super) fn triplet_length_nm(pts: TripletEndpoints) -> u64 {
    let [p, a, b, q] = pts;
    let mut total = 0u64;
    for (u, v) in [(p, a), (a, b), (b, q)] {
        if u != v {
            total = total.saturating_add(Segment::new(u, v).length_nm().round() as u64);
        }
    }
    total
}

#[inline]
pub(super) fn triplet_pour_penalty(
    pour_penalties: &PourPenalties<'_>,
    pour_scratch: &mut PourCrossScratch,
    pts: TripletEndpoints,
    layer_idx: u8,
    net: NetId,
) -> u64 {
    let [p, a, b, q] = pts;
    let mut total = 0u64;
    for (u, v) in [(p, a), (a, b), (b, q)] {
        if u != v {
            total = total.saturating_add(pour_penalties.pour_cross_penalty_nm_with_scratch(
                Segment::new(u, v),
                layer_idx,
                net,
                pour_scratch,
            ));
        }
    }
    total
}

/// Bounded 8-step binary search for the maximum legal slide magnitude in `[0, max_k]`.
pub(super) fn bsearch_slide_limit(max_k: i64, mut is_legal: impl FnMut(i64) -> bool) -> i64 {
    let mut lo = 0i64;
    let mut hi = max_k;
    for _ in 0..TRACE_SPREAD_BSEARCH_STEPS {
        if lo >= hi {
            break;
        }
        let mid = lo + (hi - lo + 1) / 2;
        if is_legal(mid) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }
    lo
}

/// Closest offending same-layer parallel foreign non-poured segment for targeted crosstalk relief.
#[derive(Copy, Clone, Debug)]
pub(super) struct ParallelOffender {
    pub(super) edge_clearance_nm: f64,
    pub(super) target_gap_nm: i64,
    pub(super) pair_cap_nm: i64,
    /// `+1` or `-1` along `SlideGeometry`'s `+k` normal direction to move away from the offender.
    pub(super) away_sign: i64,
    /// Axial overlap interval `[t_lo, t_hi]` along `A -> B` in nm.
    pub(super) t_lo: f64,
    pub(super) t_hi: f64,
}

#[inline]
pub(super) fn is_parallel_cos(u: (f64, f64), v: (f64, f64)) -> bool {
    (u.0 * v.0 + u.1 * v.1).abs() >= PARALLEL_COS_THRESHOLD
}

/// Unit direction `u`, unit `+k` normal `n` (matching [`SlideGeometry`]'s `+k` convention),
/// and Euclidean length in nm for an octilinear segment.
#[derive(Copy, Clone, Debug)]
pub(super) struct OctilinearFrame {
    pub(super) u: (f64, f64),
    pub(super) n: (f64, f64),
    pub(super) len_nm: f64,
}

pub(super) fn octilinear_frame(a: Point, b: Point) -> Option<OctilinearFrame> {
    if a == b || !is_octilinear(a, b) {
        return None;
    }
    let dx = b.x.0 - a.x.0;
    let dy = b.y.0 - a.y.0;
    let len_f = Segment::new(a, b).length_nm();
    if len_f <= 0.0 {
        return None;
    }
    let u = (dx as f64 / len_f, dy as f64 / len_f);
    let n = if dy == 0 {
        (0.0, 1.0)
    } else if dx == 0 {
        (1.0, 0.0)
    } else {
        let sx = dx.signum();
        let sy = dy.signum();
        (-sy as f64 / SQRT_2, sx as f64 / SQRT_2)
    };
    Some(OctilinearFrame {
        u,
        n,
        len_nm: len_f,
    })
}

/// Visit every same-layer, different-net, non-poured parallel foreign segment overlapping
/// `a -> b` by `>= min_overlap_nm` within the broadphase crosstalk margin.
#[expect(
    clippy::too_many_arguments,
    reason = "shared parallel-foreign-track visitor for offender lookup and clearance check"
)]
fn for_each_parallel_foreign_track(
    ctx: &mut PostOptContext<'_, '_>,
    poured_nets: &FxHashSet<NetId>,
    a: Point,
    b: Point,
    width: Nm,
    layer_idx: u8,
    net: NetId,
    min_overlap_nm: f64,
    mut visit: impl FnMut(Segment, NetId, f64, f64, f64, OctilinearFrame),
) {
    let Some(frame) = octilinear_frame(a, b) else {
        return;
    };
    if frame.len_nm < min_overlap_nm {
        return;
    }

    let seg_a = Segment::new(a, b);
    let half_w_a = width.half_f64();
    let max_clr = ctx.static_idx.max_board_clearance_nm();
    let max_target_gap =
        (max_clr.saturating_mul(2)).min(max_clr.saturating_add(TRACE_SPREAD_MAX_CAP_NM));
    let query_margin = Nm(width
        .half_ceil()
        .0
        .saturating_add(max_target_gap)
        .saturating_add(ctx.dyn_idx.max_track_half_w_nm().max(1_000_000)));
    let query_bb = seg_a.bbox().expand(query_margin);

    let mut inspect = |other_seg: Segment, other_width: Nm, other_net: NetId| {
        if other_net == net || poured_nets.contains(&other_net) {
            return;
        }
        let len_b = other_seg.length_nm();
        if len_b <= 0.0 {
            return;
        }
        let vx = (other_seg.end.x.0 - other_seg.start.x.0) as f64 / len_b;
        let vy = (other_seg.end.y.0 - other_seg.start.y.0) as f64 / len_b;
        if !is_parallel_cos(frame.u, (vx, vy)) {
            return;
        }
        let t0 = (other_seg.start.x.0 - a.x.0) as f64 * frame.u.0
            + (other_seg.start.y.0 - a.y.0) as f64 * frame.u.1;
        let t1 = (other_seg.end.x.0 - a.x.0) as f64 * frame.u.0
            + (other_seg.end.y.0 - a.y.0) as f64 * frame.u.1;
        let t_lo = t0.min(t1).max(0.0);
        let t_hi = t0.max(t1).min(frame.len_nm);
        if t_hi - t_lo < min_overlap_nm {
            return;
        }
        let edge_clr =
            segment_to_segment_distance_nm(seg_a, other_seg) - half_w_a - other_width.half_f64();
        visit(other_seg, other_net, edge_clr, t_lo, t_hi, frame);
    };

    if ctx.dyn_idx.live_track_count() != 0 {
        ctx.dyn_idx.query_tracks(layer_idx, query_bb, |_, dt| {
            inspect(dt.seg, dt.width, dt.net);
        });
    }
    let lt_tree = &ctx.static_idx.locked_track_trees()[layer_idx as usize];
    if !lt_tree.is_empty() {
        let locked = ctx.static_idx.locked_tracks();
        let _ = lt_tree.query_while(query_bb, |ti_u32| {
            let lt = &locked[ti_u32 as usize];
            inspect(lt.track.segment(), lt.track.width, lt.track.net);
            ControlFlow::Continue(())
        });
    }
}

/// Find the closest offending same-layer, different-net, non-poured parallel foreign segment
/// overlapping `a -> b` by `>= 2.0 mm` with **Edge-to-Edge Clearance** `< target_gap`.
pub(super) fn find_closest_parallel_offender(
    ctx: &mut PostOptContext<'_, '_>,
    poured_nets: &FxHashSet<NetId>,
    a: Point,
    b: Point,
    width: Nm,
    layer_idx: u8,
    net: NetId,
) -> Option<ParallelOffender> {
    let board = ctx.static_idx.board();
    if poured_nets.contains(&net)
        || !matches!(
            board.layers[layer_idx as usize].role,
            LayerRole::Signal | LayerRole::Mixed
        )
    {
        return None;
    }

    let static_idx = ctx.static_idx;
    let mut best: Option<(ParallelOffender, NetId, [i64; 4])> = None;

    for_each_parallel_foreign_track(
        ctx,
        poured_nets,
        a,
        b,
        width,
        layer_idx,
        net,
        CROSSTALK_MIN_OVERLAP_NM,
        |other_seg, other_net, edge_clr, t_lo, t_hi, frame| {
            let pair_clr = static_idx.effective_clearance_nm(Some(net), Some(other_net));
            let target_gap =
                (pair_clr.saturating_mul(2)).min(pair_clr.saturating_add(TRACE_SPREAD_MAX_CAP_NM));
            if edge_clr >= target_gap as f64 {
                return;
            }
            let mid_bx = 0.5 * (other_seg.start.x.0 as f64 + other_seg.end.x.0 as f64);
            let mid_by = 0.5 * (other_seg.start.y.0 as f64 + other_seg.end.y.0 as f64);
            let signed_dist =
                (mid_bx - a.x.0 as f64) * frame.n.0 + (mid_by - a.y.0 as f64) * frame.n.1;
            if signed_dist == 0.0 {
                return;
            }
            let away_sign = if signed_dist.is_sign_negative() {
                1
            } else {
                -1
            };
            let pair_cap_nm = (pair_clr.saturating_mul(2)).clamp(0, TRACE_SPREAD_MAX_CAP_NM);
            let cand = ParallelOffender {
                edge_clearance_nm: edge_clr,
                target_gap_nm: target_gap,
                pair_cap_nm,
                away_sign,
                t_lo,
                t_hi,
            };
            let tie_key = [
                other_seg.start.x.0.min(other_seg.end.x.0),
                other_seg.start.y.0.min(other_seg.end.y.0),
                other_seg.start.x.0.max(other_seg.end.x.0),
                other_seg.start.y.0.max(other_seg.end.y.0),
            ];
            let replace = best.is_none_or(|(b_off, b_net, b_key)| {
                edge_clr
                    .total_cmp(&b_off.edge_clearance_nm)
                    .then_with(|| (other_net, tie_key).cmp(&(b_net, b_key)))
                    .is_lt()
            });
            if replace {
                best = Some((cand, other_net, tie_key));
            }
        },
    );

    best.map(|(off, _, _)| off)
}

/// Minimum **Edge-to-Edge Clearance** from candidate segment `a -> b` to any parallel non-poured
/// foreign segment overlapping by `>= min_overlap_nm` (returns `f64::INFINITY` if none within
/// query range).
#[expect(
    clippy::too_many_arguments,
    reason = "internal parallel-clearance probe over live spatial indices"
)]
fn min_parallel_edge_clearance_nm(
    ctx: &mut PostOptContext<'_, '_>,
    poured_nets: &FxHashSet<NetId>,
    a: Point,
    b: Point,
    width: Nm,
    layer_idx: u8,
    net: NetId,
    min_overlap_nm: f64,
) -> f64 {
    let mut min_gap = f64::INFINITY;
    for_each_parallel_foreign_track(
        ctx,
        poured_nets,
        a,
        b,
        width,
        layer_idx,
        net,
        min_overlap_nm,
        |_, _, edge_clr, _, _, _| {
            min_gap = min_gap.min(edge_clr);
        },
    );
    min_gap
}

/// Build the 6-vertex exact-integer octilinear local jog `[A, J0, J1, J2, J3, B]` spanning
/// `[t_lo, t_hi]` along `a -> b` shifted by `k > 0` in direction `away_sign`.
///
/// Uses 45° chamfers for cardinal (H/V) segments and H/V chamfers for 45° segments.
/// Returns `Some((pts, shift_nm))` or `None` if `k` cannot fit within `a -> b`.
pub(super) fn build_octilinear_jog_points(
    a: Point,
    b: Point,
    away_sign: i64,
    k: i64,
    t_lo: f64,
    t_hi: f64,
) -> Option<([Point; 6], f64)> {
    if k <= 0 || a == b || !is_octilinear(a, b) {
        return None;
    }
    let dx = b.x.0 - a.x.0;
    let dy = b.y.0 - a.y.0;

    if dy == 0 {
        let sx = dx.signum();
        let seg_len = dx.abs();
        if k.saturating_mul(2) > seg_len {
            return None;
        }
        let dk = away_sign.saturating_mul(k);
        let p0 = (t_lo.round() as i64 - k).clamp(0, seg_len - 2 * k);
        let p3 = (t_hi.round() as i64 + k).clamp(p0 + 2 * k, seg_len);
        let j0 = Point::nm(a.x.0 + sx * p0, a.y.0);
        let j1 = Point::nm(a.x.0 + sx * (p0 + k), a.y.0 + dk);
        let j2 = Point::nm(a.x.0 + sx * (p3 - k), a.y.0 + dk);
        let j3 = Point::nm(a.x.0 + sx * p3, a.y.0);
        Some(([a, j0, j1, j2, j3, b], k as f64))
    } else if dx == 0 {
        let sy = dy.signum();
        let seg_len = dy.abs();
        if k.saturating_mul(2) > seg_len {
            return None;
        }
        let dk = away_sign.saturating_mul(k);
        let p0 = (t_lo.round() as i64 - k).clamp(0, seg_len - 2 * k);
        let p3 = (t_hi.round() as i64 + k).clamp(p0 + 2 * k, seg_len);
        let j0 = Point::nm(a.x.0, a.y.0 + sy * p0);
        let j1 = Point::nm(a.x.0 + dk, a.y.0 + sy * (p0 + k));
        let j2 = Point::nm(a.x.0 + dk, a.y.0 + sy * (p3 - k));
        let j3 = Point::nm(a.x.0, a.y.0 + sy * p3);
        Some(([a, j0, j1, j2, j3, b], k as f64))
    } else {
        // 45° diagonal: M = |dx| = |dy|, normal (nx, ny) = (-sy, sx), H/V chamfers of length 2*k.
        let sx = dx.signum();
        let sy = dy.signum();
        let m_len = dx.abs();
        if k.saturating_mul(2) > m_len {
            return None;
        }
        let dk_x = away_sign.saturating_mul(k).saturating_mul(-sy);
        let dk_y = away_sign.saturating_mul(k).saturating_mul(sx);
        let m_lo = (t_lo / SQRT_2).round() as i64;
        let m_hi = (t_hi / SQRT_2).round() as i64;
        let m0 = (m_lo - k).clamp(0, m_len - 2 * k);
        let m3 = (m_hi + k).clamp(m0 + 2 * k, m_len);
        let j0 = Point::nm(a.x.0 + sx * m0, a.y.0 + sy * m0);
        let j1 = Point::nm(a.x.0 + sx * (m0 + k) + dk_x, a.y.0 + sy * (m0 + k) + dk_y);
        let j2 = Point::nm(a.x.0 + sx * (m3 - k) + dk_x, a.y.0 + sy * (m3 - k) + dk_y);
        let j3 = Point::nm(a.x.0 + sx * m3, a.y.0 + sy * m3);
        Some(([a, j0, j1, j2, j3, b], k as f64 * SQRT_2))
    }
}

/// Check legality of all non-zero segments in a 6-vertex jog polyline.
fn is_jog_legal(
    ctx: &mut PostOptContext<'_, '_>,
    pts: &[Point; 6],
    width: Nm,
    layer_idx: u8,
    net: NetId,
) -> bool {
    pts.windows(2).all(|w| {
        w[0] == w[1] || ctx.is_segment_fully_legal(Segment::new(w[0], w[1]), width, layer_idx, net)
    })
}

/// Attempt targeted crosstalk-relief local jog insertion on segment `ei` (`a -> b`).
#[expect(
    clippy::too_many_arguments,
    reason = "internal in-place local jog mutator sharing pass state"
)]
fn try_crosstalk_local_jog(
    ctx: &mut PostOptContext<'_, '_>,
    poured_nets: &FxHashSet<NetId>,
    pour_scratch: &mut PourCrossScratch,
    adj: &mut FxHashMap<(Point, u8), Vec<usize>>,
    edges: &mut Vec<OptEdge>,
    ei: usize,
    offender: ParallelOffender,
    target_width: Nm,
    cap_nm: i64,
    net: NetId,
) -> bool {
    let li = edges[ei].layer_idx;
    let layer_id = edges[ei].track.layer;
    let a = edges[ei].track.start;
    let b = edges[ei].track.end;
    if !is_octilinear(a, b) {
        return false;
    }

    let is_diag = a.x != b.x && a.y != b.y;
    let eff_cap = cap_nm.max(offender.pair_cap_nm);
    let needed_shift_nm =
        (offender.target_gap_nm as f64 - offender.edge_clearance_nm).ceil() as i64;
    let shift_cap = needed_shift_nm.min(eff_cap);
    let k_limit = if is_diag {
        ((shift_cap as f64) / SQRT_2).floor() as i64
    } else {
        shift_cap
    };
    if k_limit <= 0 {
        return false;
    }

    let old_seg = Segment::new(a, b);
    let old_pour =
        ctx.pour_penalties
            .pour_cross_penalty_nm_with_scratch(old_seg, li, net, pour_scratch);

    // Candidate overlap intervals: full `[t_lo, t_hi]` first; if a mid-span obstacle (e.g., a
    // THT pad pair) pinches the middle of a long run, fall back to the open left/right halves.
    let span = offender.t_hi - offender.t_lo;
    let t_mid = 0.5 * (offender.t_lo + offender.t_hi);
    let intervals: [(f64, f64); 3] = [
        (offender.t_lo, offender.t_hi),
        (offender.t_lo, t_mid),
        (t_mid, offender.t_hi),
    ];
    let n_intervals = if span >= 2.0 * CROSSTALK_MIN_OVERLAP_NM {
        3
    } else {
        1
    };

    for &(sub_lo, sub_hi) in &intervals[..n_intervals] {
        let k_best = bsearch_slide_limit(k_limit, |mid| {
            let Some((pts, _)) =
                build_octilinear_jog_points(a, b, offender.away_sign, mid, sub_lo, sub_hi)
            else {
                return false;
            };
            is_jog_legal(ctx, &pts, target_width, li, net)
        });
        if k_best <= 0 {
            continue;
        }

        // Try full `k_best`, falling back to `k_best / 2` if full jog hugs a closer far-side parallel track.
        for k_cand in [k_best, k_best / 2] {
            if k_cand <= 0 {
                continue;
            }
            let Some((pts, shift_nm_f)) =
                build_octilinear_jog_points(a, b, offender.away_sign, k_cand, sub_lo, sub_hi)
            else {
                continue;
            };
            if (shift_nm_f.round() as i64) < TRACE_SPREAD_MIN_MOVE_NM {
                continue;
            }
            if !is_jog_legal(ctx, &pts, target_width, li, net) {
                continue;
            }
            debug_assert!({
                let old_len_f = old_seg.length_nm();
                let new_len_f: f64 = pts
                    .windows(2)
                    .filter(|w| w[0] != w[1])
                    .map(|w| Segment::new(w[0], w[1]).length_nm())
                    .sum();
                new_len_f - old_len_f <= 2.0 * shift_nm_f * (SQRT_2 - 1.0) + 4.0
            });
            let new_pour: u64 = pts
                .windows(2)
                .filter(|w| w[0] != w[1])
                .fold(0u64, |acc, w| {
                    acc.saturating_add(ctx.pour_penalties.pour_cross_penalty_nm_with_scratch(
                        Segment::new(w[0], w[1]),
                        li,
                        net,
                        pour_scratch,
                    ))
                });
            if new_pour > old_pour {
                continue;
            }
            // Verify the shifted plateau strictly increases Edge-to-Edge Clearance vs the offender.
            let plateau_gap = if pts[2] != pts[3] {
                let plateau_len = Segment::new(pts[2], pts[3]).length_nm();
                let check_overlap = plateau_len.min(CROSSTALK_MIN_OVERLAP_NM);
                min_parallel_edge_clearance_nm(
                    ctx,
                    poured_nets,
                    pts[2],
                    pts[3],
                    target_width,
                    li,
                    net,
                    check_overlap,
                )
            } else {
                f64::INFINITY
            };
            if plateau_gap <= offender.edge_clearance_nm {
                continue;
            }

            // Apply jog in place: remove old edge `ei` and insert each non-zero replacement segment.
            if let Some(old_tid) = edges[ei].tid.take() {
                ctx.dyn_idx.remove_track(old_tid);
                adj_remove_edge(adj, a, li, ei);
                adj_remove_edge(adj, b, li, ei);
            }
            for w in pts.windows(2) {
                if w[0] == w[1] {
                    continue;
                }
                let seg = Segment::new(w[0], w[1]);
                let tid = ctx.dyn_idx.insert_track(seg, target_width, li, net);
                let new_ei = edges.len();
                edges.push(OptEdge {
                    track: Track {
                        net,
                        layer: layer_id,
                        start: w[0],
                        end: w[1],
                        width: target_width,
                    },
                    layer_idx: li,
                    tid: Some(tid),
                });
                adj.entry((w[0], li)).or_default().push(new_ei);
                adj.entry((w[1], li)).or_default().push(new_ei);
            }
            return true;
        }
    }

    false
}

/// Stage 3 (single pass): Toggleable trace spreading / corridor centering and targeted
/// crosstalk-relief spreading/jogging.
///
/// Builds vertex adjacency once per pass and updates moved/collapsed endpoints in place (`O(E)`
/// per pass). Returns the number of accepted spreading moves in this pass.
pub(super) fn run_trace_spreading_pass(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &[OptVia],
    stats: &mut PostOptStats,
) {
    let board = ctx.static_idx.board();
    let cap_nm = (board.rules.clearance.0.saturating_mul(2)).clamp(0, TRACE_SPREAD_MAX_CAP_NM);
    let mut pour_scratch = PourCrossScratch::new();
    let poured_nets: FxHashSet<NetId> = board.zones.iter().map(|z| z.net).collect();

    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);
    let mut adj = build_adjacency(edges);

    // Deterministic edge order by (layer_idx, min_x, min_y, max_x, max_y).
    let mut edge_order: Vec<usize> = (0..edges.len())
        .filter(|&i| edges[i].track.width == target_width)
        .collect();
    edge_order.sort_unstable_by_key(|&i| {
        let e = &edges[i];
        let s = e.track.start;
        let t = e.track.end;
        (
            e.layer_idx,
            s.x.0.min(t.x.0),
            s.y.0.min(t.y.0),
            s.x.0.max(t.x.0),
            s.y.0.max(t.y.0),
        )
    });

    for ei in edge_order {
        if edges[ei].tid.is_none() {
            continue;
        }
        let li = edges[ei].layer_idx;
        let a = edges[ei].track.start;
        let b = edges[ei].track.end;

        // Check if this segment has a close parallel non-poured foreign track (crosstalk-relief mode).
        let offender =
            find_closest_parallel_offender(ctx, &poured_nets, a, b, target_width, li, net);

        // Try 3-segment triplet slide when both endpoints are unanchored and degree 2.
        let mut triplet_applied = false;
        if !anchors.contains(&(a, li))
            && !anchors.contains(&(b, li))
            && let (Some(inc_a), Some(inc_b)) = (adj.get(&(a, li)), adj.get(&(b, li)))
            && inc_a.len() == 2
            && inc_b.len() == 2
        {
            let e_prev = if inc_a[0] == ei { inc_a[1] } else { inc_a[0] };
            let e_next = if inc_b[0] == ei { inc_b[1] } else { inc_b[0] };

            let p = other_endpoint(&edges[e_prev].track, a);
            let q = other_endpoint(&edges[e_next].track, b);
            let eff_cap = offender.map_or(cap_nm, |off| cap_nm.max(off.pair_cap_nm));
            if let Some(geom) = SlideGeometry::new(p, a, b, q, eff_cap) {
                if let Some(off) = offender {
                    // Targeted crosstalk-relief triplet slide: move away from offender up to
                    // `target_gap`, allowing bounded wirelength increase (`<= 2 * eff_cap`).
                    let needed_shift_nm =
                        (off.target_gap_nm as f64 - off.edge_clearance_nm).ceil() as i64;
                    let k_target = if geom.is_diagonal {
                        ((needed_shift_nm as f64) / SQRT_2).ceil() as i64
                    } else {
                        needed_shift_nm
                    };
                    let k_max_dir = if off.away_sign.is_positive() {
                        geom.k_pos_max.min(k_target)
                    } else {
                        geom.k_neg_max.min(k_target)
                    };
                    let d_away = bsearch_slide_limit(k_max_dir, |mid| {
                        let (a_p, b_p) = geom.shifted_points(off.away_sign * mid);
                        is_triplet_legal(ctx, [p, a_p, b_p, q], target_width, li, net)
                    });
                    let old_pts = [p, a, b, q];
                    let old_pour = triplet_pour_penalty(
                        ctx.pour_penalties,
                        &mut pour_scratch,
                        old_pts,
                        li,
                        net,
                    );

                    for k_mag in [d_away, d_away / 2] {
                        let k_cand = off.away_sign * k_mag;
                        if geom.shift_magnitude_nm(k_cand) < TRACE_SPREAD_MIN_MOVE_NM {
                            continue;
                        }
                        let (a_new, b_new) = geom.shifted_points(k_cand);
                        let new_pts = [p, a_new, b_new, q];
                        if !is_triplet_legal(ctx, new_pts, target_width, li, net) {
                            continue;
                        }
                        debug_assert!(
                            triplet_length_nm(new_pts)
                                <= triplet_length_nm(old_pts)
                                    .saturating_add((eff_cap as u64).saturating_mul(2))
                        );
                        let new_pour = triplet_pour_penalty(
                            ctx.pour_penalties,
                            &mut pour_scratch,
                            new_pts,
                            li,
                            net,
                        );
                        if new_pour > old_pour {
                            continue;
                        }
                        let new_min_gap = min_parallel_edge_clearance_nm(
                            ctx,
                            &poured_nets,
                            a_new,
                            b_new,
                            target_width,
                            li,
                            net,
                            CROSSTALK_MIN_OVERLAP_NM,
                        );
                        if new_min_gap <= off.edge_clearance_nm {
                            continue;
                        }
                        update_edge_endpoints_with_adj(
                            ctx.dyn_idx,
                            &mut adj,
                            edges,
                            e_prev,
                            p,
                            a_new,
                            net,
                        );
                        update_edge_endpoints_with_adj(
                            ctx.dyn_idx,
                            &mut adj,
                            edges,
                            ei,
                            a_new,
                            b_new,
                            net,
                        );
                        update_edge_endpoints_with_adj(
                            ctx.dyn_idx,
                            &mut adj,
                            edges,
                            e_next,
                            b_new,
                            q,
                            net,
                        );
                        stats.spread_moves += 1;
                        triplet_applied = true;
                        break;
                    }
                } else {
                    // General corridor centering (unchanged: zero wirelength regression).
                    let d_pos = bsearch_slide_limit(geom.k_pos_max, |mid| {
                        let (a_p, b_p) = geom.shifted_points(mid);
                        is_triplet_legal(ctx, [p, a_p, b_p, q], target_width, li, net)
                    });
                    let d_neg = bsearch_slide_limit(geom.k_neg_max, |mid| {
                        let (a_p, b_p) = geom.shifted_points(-mid);
                        is_triplet_legal(ctx, [p, a_p, b_p, q], target_width, li, net)
                    });

                    let k_mid = (d_pos - d_neg) / 2;
                    if geom.shift_magnitude_nm(k_mid) >= TRACE_SPREAD_MIN_MOVE_NM {
                        let (a_new, b_new) = geom.shifted_points(k_mid);
                        let new_pts = [p, a_new, b_new, q];
                        if is_triplet_legal(ctx, new_pts, target_width, li, net) {
                            let old_pts = [p, a, b, q];
                            let old_len = triplet_length_nm(old_pts);
                            let new_len = triplet_length_nm(new_pts);
                            if new_len <= old_len {
                                let old_pour = triplet_pour_penalty(
                                    ctx.pour_penalties,
                                    &mut pour_scratch,
                                    old_pts,
                                    li,
                                    net,
                                );
                                let new_pour = triplet_pour_penalty(
                                    ctx.pour_penalties,
                                    &mut pour_scratch,
                                    new_pts,
                                    li,
                                    net,
                                );
                                if new_pour <= old_pour {
                                    update_edge_endpoints_with_adj(
                                        ctx.dyn_idx,
                                        &mut adj,
                                        edges,
                                        e_prev,
                                        p,
                                        a_new,
                                        net,
                                    );
                                    update_edge_endpoints_with_adj(
                                        ctx.dyn_idx,
                                        &mut adj,
                                        edges,
                                        ei,
                                        a_new,
                                        b_new,
                                        net,
                                    );
                                    update_edge_endpoints_with_adj(
                                        ctx.dyn_idx,
                                        &mut adj,
                                        edges,
                                        e_next,
                                        b_new,
                                        q,
                                        net,
                                    );
                                    stats.spread_moves += 1;
                                    triplet_applied = true;
                                }
                            }
                        }
                    }
                }
            }
        }

        // Targeted crosstalk-relief local jog fallback for anchored, non-degree-2, or
        // unslidable segments with a close parallel foreign track.
        if !triplet_applied
            && let Some(off) = offender
            && try_crosstalk_local_jog(
                ctx,
                &poured_nets,
                &mut pour_scratch,
                &mut adj,
                edges,
                ei,
                off,
                target_width,
                cap_nm,
                net,
            )
        {
            stats.spread_moves += 1;
        }
    }

    // Finalize any collapsed zero-length segments and merge collinear runs (no re-shortcutting).
    remove_zero_and_duplicate_edges(ctx.dyn_idx, edges);
    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);
    merge_collinear_edges(ctx.dyn_idx, net, target_width, &anchors, edges, stats);
}

/// Stage 3: Toggleable trace spreading / corridor centering (up to `TRACE_SPREAD_MAX_PASSES`
/// per-net passes, used by single-net `optimize_net` and legacy tests).
#[cfg(test)]
pub(super) fn run_trace_spreading(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &[OptVia],
    stats: &mut PostOptStats,
) {
    for _pass in 0..TRACE_SPREAD_MAX_PASSES {
        let before = stats.spread_moves;
        run_trace_spreading_pass(ctx, net, target_width, trunks, edges, vias, stats);
        if stats.spread_moves == before {
            break;
        }
    }
}

#[inline]
fn adj_remove_edge(adj: &mut FxHashMap<(Point, u8), Vec<usize>>, p: Point, li: u8, ei: usize) {
    if let Some(inc) = adj.get_mut(&(p, li)) {
        if let Some(pos) = inc.iter().position(|&x| x == ei) {
            inc.swap_remove(pos);
        }
        if inc.is_empty() {
            adj.remove(&(p, li));
        }
    }
}

/// Update an edge's endpoints, synchronize its [`DynTrackId`] in `dyn_idx`, and keep the
/// mutable vertex adjacency map `adj` in exact lockstep (`O(1)` per moved edge).
pub(super) fn update_edge_endpoints_with_adj(
    dyn_idx: &mut CoarseBinGrid,
    adj: &mut FxHashMap<(Point, u8), Vec<usize>>,
    edges: &mut [OptEdge],
    ei: usize,
    new_start: Point,
    new_end: Point,
    net: NetId,
) {
    let li = edges[ei].layer_idx;
    if edges[ei].tid.is_some() {
        let old_start = edges[ei].track.start;
        let old_end = edges[ei].track.end;
        adj_remove_edge(adj, old_start, li, ei);
        adj_remove_edge(adj, old_end, li, ei);
    }
    update_edge_endpoints(dyn_idx, &mut edges[ei], new_start, new_end, net);
    if edges[ei].tid.is_some() {
        adj.entry((new_start, li)).or_default().push(ei);
        adj.entry((new_end, li)).or_default().push(ei);
    }
}

/// Update an edge's endpoints and synchronize its [`DynTrackId`] in `dyn_idx`.
/// If `new_start == new_end`, removes the track from `dyn_idx` and clears `edge.tid`.
fn update_edge_endpoints(
    dyn_idx: &mut CoarseBinGrid,
    edge: &mut OptEdge,
    new_start: Point,
    new_end: Point,
    net: NetId,
) {
    if let Some(old_tid) = edge.tid.take() {
        dyn_idx.remove_track(old_tid);
    }
    edge.track.start = new_start;
    edge.track.end = new_end;
    if new_start != new_end {
        let new_tid = dyn_idx.insert_track(
            Segment::new(new_start, new_end),
            edge.track.width,
            edge.layer_idx,
            net,
        );
        edge.tid = Some(new_tid);
    }
}
