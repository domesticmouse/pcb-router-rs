use std::collections::BTreeMap;

use crate::board::{Board, DiffPair};
use crate::connectivity::prim_mst_edges;
use crate::geom::Point;
use crate::units::Nm;

/// Maximum pad-to-pad separation for pairing a `(pad_p, pad_n)` coupled cluster (`6.0 mm`, ADR 0026).
pub const MAX_PAIR_PAD_SEPARATION: Nm = Nm::from_um(6_000);

/// Maximum midpoint separation for collapsing co-located/interleaved intra-footprint pairs into
/// one canonical coupled cluster (`2.0 mm`, ADR 0026).
pub const INTRA_FOOTPRINT_COLLAPSE_DIST: Nm = Nm::from_um(2_000);

/// A canonical coupled terminal pair `(pad_p, pad_n)` with any collapsed co-located/interleaved
/// local bridge pads on the same footprint (e.g., USB-C `J2.A6`/`J2.B7`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CoupledPadCluster {
    /// Index into `board.pads` for the canonical positive-leg pad.
    pub pad_p_idx: usize,
    /// Index into `board.pads` for the canonical negative-leg pad.
    pub pad_n_idx: usize,
    /// Geometric midpoint of `(board.pads[pad_p_idx].position, board.pads[pad_n_idx].position)`.
    pub midpoint: Point,
    /// Extra positive-leg pad indices on the same footprint collapsed into this cluster
    /// (to be routed as single-ended local bridges to `pad_p_idx`).
    pub local_bridge_pads_p: Vec<usize>,
    /// Extra negative-leg pad indices on the same footprint collapsed into this cluster
    /// (to be routed as single-ended local bridges to `pad_n_idx`).
    pub local_bridge_pads_n: Vec<usize>,
}

/// Deterministic multi-pad decomposition of a [`DiffPair`] into coupled clusters, a coupled
/// cluster MST, and remaining single-ended tail branches (ADR 0026).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DiffPairPadDecomposition {
    /// Canonical coupled `(pad_p, pad_n)` clusters, sorted deterministically by `(pad_p_idx, pad_n_idx)`.
    pub clusters: Vec<CoupledPadCluster>,
    /// Minimum spanning tree edges `(cluster_a, cluster_b)` connecting `clusters` by midpoint distance.
    pub mst_edges: Vec<(usize, usize)>,
    /// Unpaired positive-leg pad indices (e.g., single-sided pull-up resistor `R1.1`) to be routed
    /// as single-ended tail branches attached to `dp.pos`'s routed tree.
    pub tail_pads_p: Vec<usize>,
    /// Unpaired negative-leg pad indices to be routed as single-ended tail branches attached to
    /// `dp.neg`'s routed tree.
    pub tail_pads_n: Vec<usize>,
}

#[inline]
const fn point_midpoint(a: Point, b: Point) -> Point {
    Point::nm(a.x.0.midpoint(b.x.0), a.y.0.midpoint(b.y.0))
}

/// Deterministically decompose all pads of `dp` on `board` into coupled terminal clusters, a
/// coupled-cluster MST, local bridge pads, and single-ended tail branches (ADR 0026).
///
/// Algorithm:
/// 1. Greedily pair intra-footprint `(pad_p, pad_n)` within [`MAX_PAIR_PAD_SEPARATION`] (`6.0 mm`),
///    ordered by `(dist_sq, pad_p_idx, pad_n_idx)`.
/// 2. Collapse co-located/interleaved intra-footprint pairs whose midpoints lie within
///    [`INTRA_FOOTPRINT_COLLAPSE_DIST`] (`2.0 mm`) into one canonical cluster (marking extra pins
///    as `local_bridge_pads_p` / `local_bridge_pads_n` while preserving opposite-side pass-through
///    pairs such as `U5.1/3` and `U5.6/4`).
/// 3. Greedily pair remaining cross-footprint `(pad_p, pad_n)` within [`MAX_PAIR_PAD_SEPARATION`]
///    (`6.0 mm`), ordered by `(dist_sq, pad_p_idx, pad_n_idx)`.
/// 4. Build a deterministic Prim MST over the resulting coupled clusters.
/// 5. Classify all remaining unpaired pads as single-ended tail branches (`tail_pads_p`, `tail_pads_n`).
#[must_use]
pub fn decompose_diff_pair_pads(board: &Board, dp: &DiffPair) -> DiffPairPadDecomposition {
    let max_sep_sq: i128 =
        (MAX_PAIR_PAD_SEPARATION.0 as i128) * (MAX_PAIR_PAD_SEPARATION.0 as i128);
    let collapse_sq: i128 =
        (INTRA_FOOTPRINT_COLLAPSE_DIST.0 as i128) * (INTRA_FOOTPRINT_COLLAPSE_DIST.0 as i128);

    let mut pads_p: Vec<usize> = Vec::new();
    let mut pads_n: Vec<usize> = Vec::new();
    for (idx, pad) in board.pads.iter().enumerate() {
        if pad.net == Some(dp.pos) {
            pads_p.push(idx);
        } else if pad.net == Some(dp.neg) {
            pads_n.push(idx);
        }
    }

    let mut used_p = vec![false; pads_p.len()];
    let mut used_n = vec![false; pads_n.len()];

    // Step 1: Greedily pair intra-footprint (pad_p, pad_n) within 6.0 mm.
    let mut intra_candidates: Vec<(i128, usize, usize, usize, usize)> = Vec::new();
    for (pi, &pad_p_idx) in pads_p.iter().enumerate() {
        let Some(id_p) = board.pads[pad_p_idx].identity.as_ref() else {
            continue;
        };
        for (ni, &pad_n_idx) in pads_n.iter().enumerate() {
            let Some(id_n) = board.pads[pad_n_idx].identity.as_ref() else {
                continue;
            };
            if id_p.refdes != id_n.refdes {
                continue;
            }
            let d2 = board.pads[pad_p_idx]
                .position
                .distance_sq_i128(board.pads[pad_n_idx].position);
            if d2 <= max_sep_sq {
                intra_candidates.push((d2, pad_p_idx, pad_n_idx, pi, ni));
            }
        }
    }
    intra_candidates.sort_unstable_by_key(|&(d2, p_idx, n_idx, _, _)| (d2, p_idx, n_idx));

    let mut intra_by_refdes: BTreeMap<&str, Vec<(usize, usize)>> = BTreeMap::new();
    for &(_, pad_p_idx, pad_n_idx, pi, ni) in &intra_candidates {
        if used_p[pi] || used_n[ni] {
            continue;
        }
        used_p[pi] = true;
        used_n[ni] = true;
        let refdes = board.pads[pad_p_idx]
            .identity
            .as_ref()
            .unwrap()
            .refdes
            .as_str();
        intra_by_refdes
            .entry(refdes)
            .or_default()
            .push((pad_p_idx, pad_n_idx));
    }

    // Step 2: Collapse co-located/interleaved intra-footprint pairs within <= 2.0 mm.
    let mut clusters: Vec<CoupledPadCluster> = Vec::new();
    for mut pairs in intra_by_refdes.into_values() {
        pairs.sort_unstable();
        let mut fp_clusters: Vec<CoupledPadCluster> = Vec::new();
        for (pad_p_idx, pad_n_idx) in pairs {
            let mid = point_midpoint(
                board.pads[pad_p_idx].position,
                board.pads[pad_n_idx].position,
            );
            if let Some(existing) = fp_clusters
                .iter_mut()
                .find(|c| c.midpoint.distance_sq_i128(mid) <= collapse_sq)
            {
                existing.local_bridge_pads_p.push(pad_p_idx);
                existing.local_bridge_pads_n.push(pad_n_idx);
            } else {
                fp_clusters.push(CoupledPadCluster {
                    pad_p_idx,
                    pad_n_idx,
                    midpoint: mid,
                    local_bridge_pads_p: Vec::new(),
                    local_bridge_pads_n: Vec::new(),
                });
            }
        }
        clusters.extend(fp_clusters);
    }

    // Step 3: Greedily pair remaining cross-footprint pads within 6.0 mm.
    let mut cross_candidates: Vec<(i128, usize, usize, usize, usize)> = Vec::new();
    for (pi, &pad_p_idx) in pads_p.iter().enumerate() {
        if used_p[pi] {
            continue;
        }
        for (ni, &pad_n_idx) in pads_n.iter().enumerate() {
            if used_n[ni] {
                continue;
            }
            let d2 = board.pads[pad_p_idx]
                .position
                .distance_sq_i128(board.pads[pad_n_idx].position);
            if d2 <= max_sep_sq {
                cross_candidates.push((d2, pad_p_idx, pad_n_idx, pi, ni));
            }
        }
    }
    cross_candidates.sort_unstable_by_key(|&(d2, p_idx, n_idx, _, _)| (d2, p_idx, n_idx));

    for &(_, pad_p_idx, pad_n_idx, pi, ni) in &cross_candidates {
        if used_p[pi] || used_n[ni] {
            continue;
        }
        used_p[pi] = true;
        used_n[ni] = true;
        let mid = point_midpoint(
            board.pads[pad_p_idx].position,
            board.pads[pad_n_idx].position,
        );
        clusters.push(CoupledPadCluster {
            pad_p_idx,
            pad_n_idx,
            midpoint: mid,
            local_bridge_pads_p: Vec::new(),
            local_bridge_pads_n: Vec::new(),
        });
    }

    // Deterministic cluster ordering by (pad_p_idx, pad_n_idx).
    clusters.sort_unstable_by_key(|c| (c.pad_p_idx, c.pad_n_idx));

    // Step 4: Coupled cluster MST.
    let mst_edges = if clusters.len() >= 2 {
        prim_mst_edges(clusters.len(), 0, |i, j| {
            clusters[i].midpoint.distance_nm(clusters[j].midpoint)
        })
    } else {
        Vec::new()
    };

    // Step 5: Remaining single-sided taps -> single-ended tail branches.
    let tail_pads_p: Vec<usize> = pads_p
        .iter()
        .enumerate()
        .filter_map(|(i, &idx)| (!used_p[i]).then_some(idx))
        .collect();
    let tail_pads_n: Vec<usize> = pads_n
        .iter()
        .enumerate()
        .filter_map(|(i, &idx)| (!used_n[i]).then_some(idx))
        .collect();

    DiffPairPadDecomposition {
        clusters,
        mst_edges,
        tail_pads_p,
        tail_pads_n,
    }
}
