//! Stage 3: Toggleable trace spreading / corridor centering for post-routing optimization.
//!
//! Performs up to `2` passes of exact integer octilinear slides via `8`-step 3-segment binary
//! search capped at `min(2 * clearance, 1.0 mm)`, accepting moves `>= 10 µm` (`10_000 nm`) that
//! improve corridor centering without regressing wirelength or ADR-0011 pour-crossing penalty,
//! followed by zero-length removal and collinear merge only.

use std::f64::consts::SQRT_2;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{NetId, Nm, Point, Segment};
use rustc_hash::FxHashMap;

use super::cleanup::merge_collinear_edges;
use super::{
    OptEdge, OptVia, PostOptContext, PostOptStats, TRACE_SPREAD_MAX_CAP_NM,
    TRACE_SPREAD_MIN_MOVE_NM, build_adjacency, compute_net_anchors, other_endpoint,
    remove_zero_and_duplicate_edges,
};
use crate::inflation::is_octilinear;
use crate::pour_penalties::{PourCrossScratch, PourPenalties};
use crate::spatial::{CoarseBinGrid, DynamicSpatialIndex};

/// Number of binary search steps per side during trace spreading (`7–8` steps per #178).
const TRACE_SPREAD_BSEARCH_STEPS: usize = 8;

/// Maximum trace-spreading passes per net (ADR-0015 / #178).
const TRACE_SPREAD_MAX_PASSES: usize = 2;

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

/// Stage 3: Toggleable trace spreading / corridor centering.
///
/// Builds vertex adjacency once per pass and updates moved/collapsed endpoints in place (`O(E)`
/// per pass).
pub(super) fn run_trace_spreading(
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

    for _pass in 0..TRACE_SPREAD_MAX_PASSES {
        let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);
        let mut adj = build_adjacency(edges);
        let mut moves_this_pass = 0u64;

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
            if anchors.contains(&(a, li)) || anchors.contains(&(b, li)) {
                continue;
            }

            // O(1) lookup of unique adjacent edges at `a` and `b` on `li` (must both be degree 2).
            let (Some(inc_a), Some(inc_b)) = (adj.get(&(a, li)), adj.get(&(b, li))) else {
                continue;
            };
            if inc_a.len() != 2 || inc_b.len() != 2 {
                continue;
            }
            let e_prev = if inc_a[0] == ei { inc_a[1] } else { inc_a[0] };
            let e_next = if inc_b[0] == ei { inc_b[1] } else { inc_b[0] };

            let p = other_endpoint(&edges[e_prev].track, a);
            let q = other_endpoint(&edges[e_next].track, b);
            let Some(geom) = SlideGeometry::new(p, a, b, q, cap_nm) else {
                continue;
            };

            let d_pos = bsearch_slide_limit(geom.k_pos_max, |mid| {
                let (a_p, b_p) = geom.shifted_points(mid);
                is_triplet_legal(ctx, [p, a_p, b_p, q], target_width, li, net)
            });
            let d_neg = bsearch_slide_limit(geom.k_neg_max, |mid| {
                let (a_p, b_p) = geom.shifted_points(-mid);
                is_triplet_legal(ctx, [p, a_p, b_p, q], target_width, li, net)
            });

            let k_mid = (d_pos - d_neg) / 2;
            if geom.shift_magnitude_nm(k_mid) < TRACE_SPREAD_MIN_MOVE_NM {
                continue;
            }

            let (a_new, b_new) = geom.shifted_points(k_mid);
            let new_pts = [p, a_new, b_new, q];
            if !is_triplet_legal(ctx, new_pts, target_width, li, net) {
                continue;
            }

            let old_pts = [p, a, b, q];
            let old_len = triplet_length_nm(old_pts);
            let new_len = triplet_length_nm(new_pts);
            if new_len > old_len {
                continue;
            }

            let old_pour =
                triplet_pour_penalty(ctx.pour_penalties, &mut pour_scratch, old_pts, li, net);
            let new_pour =
                triplet_pour_penalty(ctx.pour_penalties, &mut pour_scratch, new_pts, li, net);
            if new_pour > old_pour {
                continue;
            }

            // Apply slide in place and update both CoarseBinGrid and vertex adjacency incrementally.
            update_edge_endpoints_with_adj(ctx.dyn_idx, &mut adj, edges, e_prev, p, a_new, net);
            update_edge_endpoints_with_adj(ctx.dyn_idx, &mut adj, edges, ei, a_new, b_new, net);
            update_edge_endpoints_with_adj(ctx.dyn_idx, &mut adj, edges, e_next, b_new, q, net);

            moves_this_pass += 1;
            stats.spread_moves += 1;
        }

        // Finalize any collapsed zero-length segments before next pass or exit.
        remove_zero_and_duplicate_edges(ctx.dyn_idx, edges);
        if moves_this_pass == 0 {
            break;
        }
    }

    // Final collinear merge ONLY (no re-shortcutting, preserving centering).
    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);
    merge_collinear_edges(ctx.dyn_idx, net, target_width, &anchors, edges, stats);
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
