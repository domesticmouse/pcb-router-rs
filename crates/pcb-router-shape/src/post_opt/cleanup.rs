//! Stage 1: Always-on local geometry cleanup for post-routing optimization.
//!
//! Performs exact integer collinear merging, topological leaf-peeling dangling-spur pruning,
//! and farthest-first 1- and 2-segment exact octilinear shortcutting along unanchored
//! degree-2 chains while preserving anchors, width boundaries, and ADR-0011 non-regression.

use std::collections::VecDeque;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{NetId, Nm, Point, Segment, Track};
use rustc_hash::FxHashSet;

use super::{
    OptEdge, OptVia, PostOptContext, PostOptStats, are_collinear_same_direction, build_adjacency,
    compute_net_anchors, other_endpoint, remove_zero_and_duplicate_edges,
};
use crate::inflation::octilinear_doglegs;
use crate::pour_penalties::PourCrossScratch;
use crate::spatial::{CoarseBinGrid, DynamicSpatialIndex};
use pcb_core::is_octilinear;

/// Stage 1: Always-on local geometry cleanup.
pub(super) fn run_local_cleanup(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    trunks: &[(u8, &[IndexedFilledPolygon<'_>])],
    edges: &mut Vec<OptEdge>,
    vias: &[OptVia],
    stats: &mut PostOptStats,
) {
    remove_zero_and_duplicate_edges(ctx.dyn_idx, edges);
    if edges.is_empty() {
        return;
    }

    let anchors = compute_net_anchors(ctx.static_idx, net, target_width, trunks, edges, vias);

    // 1a. Exact integer collinear merge.
    merge_collinear_edges(ctx.dyn_idx, net, target_width, &anchors, edges, stats);

    // 1b. Iterative dangling-spur pruning.
    prune_dangling_spurs(ctx.dyn_idx, target_width, &anchors, edges, stats);

    // 1c. Farthest-first 1- and 2-segment exact octilinear shortcutting.
    shortcut_unanchored_chains(ctx, net, target_width, &anchors, edges, stats);

    // 1d. Final zero-length/duplicate cleanup + collinear merge.
    remove_zero_and_duplicate_edges(ctx.dyn_idx, edges);
    merge_collinear_edges(ctx.dyn_idx, net, target_width, &anchors, edges, stats);
}

/// Exact integer collinear merge across unanchored degree-2 vertices of uniform `target_width`.
///
/// Builds mutable vertex adjacency once and sweeps sorted degree-2 candidate vertices in a single
/// pass (`O(E log E)`), deferring `dyn_idx` re-insertion of merged surviving edges until the end
/// of the pass.
pub(super) fn merge_collinear_edges(
    dyn_idx: &mut CoarseBinGrid,
    net: NetId,
    target_width: Nm,
    anchors: &FxHashSet<(Point, u8)>,
    edges: &mut Vec<OptEdge>,
    stats: &mut PostOptStats,
) {
    let mut adj = build_adjacency(edges);
    let mut candidates: Vec<(Point, u8)> = adj
        .iter()
        .filter(|&(key, inc)| inc.len() == 2 && !anchors.contains(key))
        .map(|(&key, _)| key)
        .collect();
    candidates.sort_unstable_by_key(|&(p, li)| (li, p.x.0, p.y.0));

    let mut dirty = vec![false; edges.len()];
    let mut merged_any = false;

    for key in candidates {
        let Some(inc) = adj.get(&key) else {
            continue;
        };
        if inc.len() != 2 {
            continue;
        }
        let (e1_idx, e2_idx) = (inc[0].min(inc[1]), inc[0].max(inc[1]));
        let w = edges[e1_idx].track.width;
        if w != target_width || edges[e2_idx].track.width != target_width {
            continue;
        }
        let (p, li) = key;
        let a = other_endpoint(&edges[e1_idx].track, p);
        let b = other_endpoint(&edges[e2_idx].track, p);
        if !are_collinear_same_direction(a, p, b) {
            continue;
        }

        if let Some(tid2) = edges[e2_idx].tid.take() {
            dyn_idx.remove_track(tid2);
        }
        edges[e1_idx].track.start = a;
        edges[e1_idx].track.end = b;
        dirty[e1_idx] = true;

        adj.remove(&key);
        if let Some(inc_b) = adj.get_mut(&(b, li))
            && let Some(slot) = inc_b.iter_mut().find(|slot| **slot == e2_idx)
        {
            *slot = e1_idx;
        }

        stats.collinear_merges += 1;
        merged_any = true;
    }

    if merged_any {
        for (idx, e) in edges.iter_mut().enumerate() {
            if dirty[idx]
                && let Some(old_tid) = e.tid
            {
                dyn_idx.remove_track(old_tid);
                let new_tid =
                    dyn_idx.insert_track(e.track.segment(), e.track.width, e.layer_idx, net);
                e.tid = Some(new_tid);
            }
        }
        edges.retain(|e| e.tid.is_some());
    }
}

/// Iteratively prune unanchored degree-1 leaf edges (dangling spurs) via topological leaf peeling
/// (`O(E)`).
pub(super) fn prune_dangling_spurs(
    dyn_idx: &mut CoarseBinGrid,
    target_width: Nm,
    anchors: &FxHashSet<(Point, u8)>,
    edges: &mut Vec<OptEdge>,
    stats: &mut PostOptStats,
) {
    let mut adj = build_adjacency(edges);
    let mut queue: VecDeque<(Point, u8)> = VecDeque::new();
    for e in edges.iter() {
        let Some(_) = e.tid else {
            continue;
        };
        if e.track.width != target_width {
            continue;
        }
        for p in [e.track.start, e.track.end] {
            let key = (p, e.layer_idx);
            if !anchors.contains(&key) && adj.get(&key).is_some_and(|inc| inc.len() == 1) {
                queue.push_back(key);
            }
        }
    }

    let mut pruned_any = false;
    while let Some(key) = queue.pop_front() {
        let Some(inc) = adj.get(&key) else {
            continue;
        };
        if inc.len() != 1 {
            continue;
        }
        let ei = inc[0];
        if edges[ei].track.width != target_width {
            continue;
        }
        let Some(tid) = edges[ei].tid.take() else {
            continue;
        };
        dyn_idx.remove_track(tid);
        stats.spurs_pruned += 1;
        pruned_any = true;

        let (p, li) = key;
        let other = other_endpoint(&edges[ei].track, p);
        adj.remove(&key);
        let other_key = (other, li);
        if !anchors.contains(&other_key)
            && let Some(inc_other) = adj.get_mut(&other_key)
        {
            if let Some(pos) = inc_other.iter().position(|&x| x == ei) {
                inc_other.swap_remove(pos);
            }
            if inc_other.len() == 1 {
                queue.push_back(other_key);
            }
        }
    }

    if pruned_any {
        edges.retain(|e| e.tid.is_some());
    }
}

/// Decompose the graph into maximal unanchored degree-2 chains of uniform `target_width`
/// and apply farthest-first 1- and 2-segment exact octilinear shortcutting.
fn shortcut_unanchored_chains(
    ctx: &mut PostOptContext<'_, '_>,
    net: NetId,
    target_width: Nm,
    anchors: &FxHashSet<(Point, u8)>,
    edges: &mut Vec<OptEdge>,
    stats: &mut PostOptStats,
) {
    let adj = build_adjacency(edges);
    let is_interior = |v: (Point, u8)| -> bool {
        !anchors.contains(&v) && adj.get(&v).is_some_and(|inc| inc.len() == 2)
    };

    let mut visited_edge = vec![false; edges.len()];
    let mut endpoints: Vec<(Point, u8)> =
        adj.keys().copied().filter(|&v| !is_interior(v)).collect();
    endpoints.sort_unstable_by_key(|&(p, li)| (li, p.x.0, p.y.0));

    // Extract maximal chains `(layer_idx, points, edge_indices)`.
    let mut chains: Vec<(u8, Vec<Point>, Vec<usize>)> = Vec::new();
    for start_v in endpoints {
        let Some(inc) = adj.get(&start_v) else {
            continue;
        };
        let mut sorted_inc = inc.clone();
        sorted_inc.sort_unstable();
        for first_ei in sorted_inc {
            if visited_edge[first_ei] {
                continue;
            }
            visited_edge[first_ei] = true;
            let li = start_v.1;
            let mut pts = vec![start_v.0];
            let mut chain_edges = vec![first_ei];
            let mut cur_p = other_endpoint(&edges[first_ei].track, start_v.0);
            pts.push(cur_p);

            while is_interior((cur_p, li)) {
                let inc_cur = &adj[&(cur_p, li)];
                let next_ei = if inc_cur[0] == *chain_edges.last().unwrap() {
                    inc_cur[1]
                } else {
                    inc_cur[0]
                };
                if visited_edge[next_ei] {
                    break;
                }
                visited_edge[next_ei] = true;
                chain_edges.push(next_ei);
                cur_p = other_endpoint(&edges[next_ei].track, cur_p);
                pts.push(cur_p);
            }

            if chain_edges.len() >= 2 {
                chains.push((li, pts, chain_edges));
            }
        }
    }

    let board = ctx.static_idx.board();
    let mut pour_scratch = PourCrossScratch::new();
    for (li, mut pts, mut chain_edges) in chains {
        let layer_id = board.layers[li as usize].id;
        let max_steps = pts.len();
        let mut i = 0usize;
        for _ in 0..max_steps {
            if i + 2 >= pts.len() {
                break;
            }
            for j in (i + 2..pts.len()).rev() {
                let a = pts[i];
                let b = pts[j];
                let old_segs = pts[i..=j].windows(2).len();
                let mut old_len_nm = 0u64;
                let mut old_pour_pen = 0u64;
                for w in pts[i..=j].windows(2) {
                    let seg = Segment::new(w[0], w[1]);
                    old_len_nm = old_len_nm.saturating_add(seg.length_nm().round() as u64);
                    old_pour_pen = old_pour_pen.saturating_add(
                        ctx.pour_penalties.pour_cross_penalty_nm_with_scratch(
                            seg,
                            li,
                            net,
                            &mut pour_scratch,
                        ),
                    );
                }

                // Build candidate 1-seg or 2-seg exact octilinear shortcuts.
                let mut candidates: Vec<Vec<Point>> = Vec::with_capacity(2);
                if a == b {
                    candidates.push(vec![a]);
                } else if is_octilinear(a, b) {
                    candidates.push(vec![a, b]);
                } else {
                    for mid in octilinear_doglegs(a, b).into_iter().flatten() {
                        candidates.push(vec![a, mid, b]);
                    }
                }

                let mut best_cand: Option<(u64, u64, usize, Vec<Point>)> = None;
                for cand in candidates {
                    let new_segs = cand.windows(2).len();
                    let mut new_len_nm = 0u64;
                    let mut new_pour_pen = 0u64;
                    for w in cand.windows(2) {
                        let seg = Segment::new(w[0], w[1]);
                        new_len_nm = new_len_nm.saturating_add(seg.length_nm().round() as u64);
                        new_pour_pen = new_pour_pen.saturating_add(
                            ctx.pour_penalties.pour_cross_penalty_nm_with_scratch(
                                seg,
                                li,
                                net,
                                &mut pour_scratch,
                            ),
                        );
                    }
                    // Strictly fewer segments or strictly shorter wirelength, without
                    // regressing wirelength or ADR-0011 pour-crossing penalty.
                    let improved = new_segs < old_segs || new_len_nm < old_len_nm;
                    if !improved || new_pour_pen > old_pour_pen {
                        continue;
                    }
                    let all_legal = cand.windows(2).all(|w| {
                        ctx.is_segment_fully_legal(Segment::new(w[0], w[1]), target_width, li, net)
                    });
                    if !all_legal {
                        continue;
                    }
                    let key = (new_pour_pen, new_len_nm, new_segs);
                    if best_cand.as_ref().is_none_or(|b| key < (b.0, b.1, b.2)) {
                        best_cand = Some((new_pour_pen, new_len_nm, new_segs, cand));
                    }
                }

                if let Some((_, _, new_segs, cand)) = best_cand {
                    // Remove old edges in i..j from dyn_idx and mark dead.
                    for &ei in &chain_edges[i..j] {
                        if let Some(tid) = edges[ei].tid.take() {
                            ctx.dyn_idx.remove_track(tid);
                        }
                    }
                    // Insert replacement edges into dyn_idx and edges vec.
                    let mut new_edge_indices = Vec::with_capacity(new_segs);
                    for w in cand.windows(2) {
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
                        new_edge_indices.push(new_ei);
                    }
                    pts.splice(i..=j, cand);
                    chain_edges.splice(i..j, new_edge_indices);
                    stats.shortcuts_accepted += 1;
                    break;
                }
            }
            i += 1;
        }
    }

    edges.retain(|e| e.tid.is_some());
}
