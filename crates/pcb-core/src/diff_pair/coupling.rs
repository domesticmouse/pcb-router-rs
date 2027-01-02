use std::collections::BTreeMap;

use crate::board::{Board, DiffPair, RuleSeverity};
use crate::distance::{
    point_to_copper_graphic_distance_nm, point_to_pad_distance_nm, point_to_polygon_distance_nm,
    segment_to_copper_graphic_distance_nm, segment_to_pad_distance_nm,
    segment_to_pad_drill_distance_nm, segment_to_polygon_distance_nm,
    segment_to_segment_distance_nm,
};
use crate::geom::{Point, Polygon, Rect, Segment};
use crate::ids::LayerId;
use crate::legality::is_barrel_only_on_layer;
use crate::solution::{Track, Via};
use crate::units::Nm;

/// Minimum cosine similarity `|u · v|` for two same-layer segments to be treated as parallel
/// (ADR 0025, ADR 0027).
pub const PARALLEL_COS_THRESHOLD: f64 = 0.999;

/// Minimum 1D projected overlap length in nanometers for two parallel segments to form a
/// coupled run (`> 1_000 nm`, ADR 0025, ADR 0027).
pub const MIN_COUPLED_OVERLAP_NM: f64 = 1_000.0;

/// KiCad `DRCEpsilon` gap tolerance in nanometers (`500 nm`, ADR 0025).
pub const DRC_GAP_EPSILON_NM: f64 = 500.0;

/// Minimum target-only **Coupled Gap** tolerance floor (`0.05 mm`, ADR 0025).
pub const TARGET_ONLY_GAP_TOL_MIN_NM: i64 = 50_000;

/// Target-only **Coupled Gap** tolerance: `max(0.05 mm, 0.25 * coupled_gap)` (ADR 0025).
#[inline]
#[must_use]
pub fn target_only_gap_tolerance(coupled_gap: Nm) -> Nm {
    Nm((coupled_gap.0.max(0) / 4).max(TARGET_ONLY_GAP_TOL_MIN_NM))
}

/// Resolved active **Coupled Gap** bounds for a [`DiffPair`] on a specific copper layer
/// (ADR 0025, ADR 0027).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CoupledGapBounds {
    /// Active minimum **Coupled Gap** in nanometers (before `DRC_GAP_EPSILON_NM`).
    pub min_nm: f64,
    /// Active maximum **Coupled Gap** in nanometers (before `DRC_GAP_EPSILON_NM`).
    pub max_nm: f64,
    /// Whether an active (non-ignored) `DiffPairGapRule` with a `min` bound covers this layer.
    pub has_hard_min: bool,
    /// Whether an active (non-ignored) `DiffPairGapRule` with a `max` bound covers this layer.
    pub has_hard_max: bool,
    /// Whether an active (non-ignored) `DiffPairUncoupledRule` covers this layer.
    pub has_uncoupled_rule: bool,
}

impl CoupledGapBounds {
    /// Returns `true` when `gap_nm` falls within `[min_nm - 500 nm, max_nm + 500 nm]`.
    #[inline]
    #[must_use]
    pub fn is_within_coupling_bounds(&self, gap_nm: f64) -> bool {
        gap_nm >= self.min_nm - DRC_GAP_EPSILON_NM && gap_nm <= self.max_nm + DRC_GAP_EPSILON_NM
    }

    /// Returns `true` when `gap_nm` violates the lower bound (`gap_nm < min_nm - 500 nm`).
    #[inline]
    #[must_use]
    pub fn violates_min(&self, gap_nm: f64) -> bool {
        gap_nm < self.min_nm - DRC_GAP_EPSILON_NM
    }

    /// Returns `true` when `gap_nm` exceeds the upper bound (`gap_nm > max_nm + 500 nm`).
    #[inline]
    #[must_use]
    pub fn violates_max(&self, gap_nm: f64) -> bool {
        gap_nm > self.max_nm + DRC_GAP_EPSILON_NM
    }
}

/// Resolve the active **Coupled Gap** bounds for `dp` on `layer` following ADR 0025:
///
/// - Active `DiffPairGapRule`s on `layer` supply hard `min` (tightest/largest `min`) and hard
///   `max` (tightest/smallest `max`).
/// - When `max` is unset (target-only pair or min-only gap rule), the upper bound falls back to
///   `coupled_gap + max(0.05 mm, 0.25 * coupled_gap)`.
/// - When `min` is unset (target-only pair or max-only gap rule), the lower bound falls back to
///   `max(effective_intra_clearance, coupled_gap - max(0.05 mm, 0.25 * coupled_gap))`.
#[must_use]
pub fn active_coupled_gap_bounds(board: &Board, dp: &DiffPair, layer: LayerId) -> CoupledGapBounds {
    let mut hard_min: Option<Nm> = None;
    let mut hard_max: Option<Nm> = None;
    for rule in &dp.gap_rules {
        if rule.severity == RuleSeverity::Ignore || !rule.layers.contains(layer) {
            continue;
        }
        if let Some(m) = rule.min {
            hard_min = Some(hard_min.map_or(m, |cur| cur.max(m)));
        }
        if let Some(m) = rule.max {
            hard_max = Some(hard_max.map_or(m, |cur| cur.min(m)));
        }
    }

    let has_uncoupled_rule = dp
        .uncoupled_rules
        .iter()
        .any(|r| r.severity != RuleSeverity::Ignore && r.layers.contains(layer));

    let tol = target_only_gap_tolerance(dp.coupled_gap).0;
    let intra_clr = board
        .effective_clearance_on_layer(Some(dp.pos), Some(dp.neg), layer)
        .0;
    let fallback_min = if hard_max.is_some() {
        intra_clr
    } else {
        intra_clr.max(dp.coupled_gap.0.saturating_sub(tol))
    };
    let fallback_max = dp.coupled_gap.0.saturating_add(tol);

    CoupledGapBounds {
        min_nm: hard_min.map_or(fallback_min, |m| m.0) as f64,
        max_nm: hard_max.map_or(fallback_max, |m| m.0) as f64,
        has_hard_min: hard_min.is_some(),
        has_hard_max: hard_max.is_some(),
        has_uncoupled_rule,
    }
}

/// A single matched parallel sub-run between a positive-leg track and a negative-leg track on the
/// same copper layer, with clear line-of-sight and mutual-nearest pairing.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CoupledRun {
    /// Copper layer carrying both tracks.
    pub layer: LayerId,
    /// Index of the positive-leg [`Track`] in the caller's `tracks` slice.
    pub track_p_idx: usize,
    /// Index of the negative-leg [`Track`] in the caller's `tracks` slice.
    pub track_n_idx: usize,
    /// Projected sub-segment on the positive-leg track (oriented along the shared run axis).
    pub proj_p: Segment,
    /// Projected sub-segment on the negative-leg track (oriented along the same axis as `proj_p`).
    pub proj_n: Segment,
    /// Reconstructed virtual centerline segment midway between `proj_p` and `proj_n`.
    pub virtual_centerline: Segment,
    /// Projected 1D overlap length in nanometers (`> 1_000 nm`).
    pub overlap_nm: f64,
    /// Measured **Coupled Gap** in nanometers (`segment_to_segment_distance(proj_p, proj_n) - (w_p + w_n) / 2`).
    pub gap_nm: f64,
    /// `true` when `gap_nm` lies within the layer's active [`CoupledGapBounds`] (`±500 nm`).
    pub within_gap_bounds: bool,
}

/// Complete parallel coupled-run matching analysis for a [`DiffPair`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CoupledPairAnalysis {
    /// All mutual-nearest, line-of-sight-clear parallel runs sorted deterministically by
    /// `(layer, track_p_idx, track_n_idx)`.
    pub runs: Vec<CoupledRun>,
    /// Total positive-leg track centerline length per layer (in nm).
    pub leg_p_length_by_layer: BTreeMap<LayerId, f64>,
    /// Total negative-leg track centerline length per layer (in nm).
    pub leg_n_length_by_layer: BTreeMap<LayerId, f64>,
    /// Coalesced in-bounds coupled length per layer (in nm, never double-counting split segments).
    pub coupled_length_by_layer: BTreeMap<LayerId, f64>,
}

impl CoupledPairAnalysis {
    /// Total uncoupled length across all layers matching `layers`:
    /// `max(sum(len_p), sum(len_n)) - sum(coupled)` clamped `>= 0.0`.
    #[must_use]
    pub fn uncoupled_length_nm(&self, layers: &crate::board::LayerSet) -> f64 {
        let len_p: f64 = self
            .leg_p_length_by_layer
            .iter()
            .filter(|(l, _)| layers.contains(**l))
            .map(|(_, &v)| v)
            .sum();
        let len_n: f64 = self
            .leg_n_length_by_layer
            .iter()
            .filter(|(l, _)| layers.contains(**l))
            .map(|(_, &v)| v)
            .sum();
        let coupled: f64 = self
            .coupled_length_by_layer
            .iter()
            .filter(|(l, _)| layers.contains(**l))
            .map(|(_, &v)| v)
            .sum();
        (len_p.max(len_n) - coupled).max(0.0)
    }

    /// Overall coupling percentage across all layers (`100.0 * coupled / max(len_p, len_n)`),
    /// or `None` if either leg has zero routed track length.
    #[must_use]
    pub fn coupling_pct(&self) -> Option<f64> {
        let len_p: f64 = self.leg_p_length_by_layer.values().sum();
        let len_n: f64 = self.leg_n_length_by_layer.values().sum();
        if len_p <= 0.0 || len_n <= 0.0 {
            return None;
        }
        let coupled: f64 = self.coupled_length_by_layer.values().sum();
        Some((100.0 * coupled / len_p.max(len_n)).clamp(0.0, 100.0))
    }
}

/// Pure same-layer parallel coupled-run matcher shared between `pcb-drc` and `pcb-tune`
/// (ADR 0025, ADR 0027).
///
/// Matches same-layer segments of `dp.pos` and `dp.neg` that satisfy:
/// 1. Parallel alignment: `|u · v| >= 0.999`.
/// 2. 1D projected overlap `> 1_000 nm`.
/// 3. Clear line-of-sight: no foreign track, via, pad, or copper graphic intersects the corridor
///    between the projected spans.
/// 4. Mutual-nearest opposite-leg assignment across elementary 1D sub-intervals with interval
///    coalescing so split segments never double-count.
#[must_use]
pub fn match_coupled_runs(
    board: &Board,
    dp: &DiffPair,
    tracks: &[Track],
    vias: &[Via],
) -> CoupledPairAnalysis {
    let mut analysis = CoupledPairAnalysis::default();

    // Group pair tracks by layer (preserving original indices into `tracks`).
    let mut p_by_layer: BTreeMap<LayerId, Vec<usize>> = BTreeMap::new();
    let mut n_by_layer: BTreeMap<LayerId, Vec<usize>> = BTreeMap::new();
    let mut foreign_by_layer: BTreeMap<LayerId, Vec<usize>> = BTreeMap::new();

    for (idx, tr) in tracks.iter().enumerate() {
        let len = tr.length_nm();
        if len <= 0.0 {
            continue;
        }
        if tr.net == dp.pos {
            p_by_layer.entry(tr.layer).or_default().push(idx);
            *analysis
                .leg_p_length_by_layer
                .entry(tr.layer)
                .or_insert(0.0) += len;
        } else if tr.net == dp.neg {
            n_by_layer.entry(tr.layer).or_default().push(idx);
            *analysis
                .leg_n_length_by_layer
                .entry(tr.layer)
                .or_insert(0.0) += len;
        } else {
            foreign_by_layer.entry(tr.layer).or_default().push(idx);
        }
    }

    for (&layer, p_indices) in &p_by_layer {
        let Some(n_indices) = n_by_layer.get(&layer) else {
            continue;
        };
        let bounds = active_coupled_gap_bounds(board, dp, layer);
        let foreign_tracks = foreign_by_layer
            .get(&layer)
            .map(Vec::as_slice)
            .unwrap_or(&[]);

        // Step 1: Collect all parallel, overlapping, line-of-sight-clear candidate pairs.
        // Store per-P-track and per-N-track candidate intervals.
        let mut p_candidates: Vec<Vec<CandidateSpan>> = vec![Vec::new(); p_indices.len()];
        let mut n_candidates: Vec<Vec<CandidateSpan>> = vec![Vec::new(); n_indices.len()];

        for (pi, &tp_idx) in p_indices.iter().enumerate() {
            let tp = &tracks[tp_idx];
            let seg_p = tp.segment();
            let len_p = tp.length_nm();
            let (ux, uy) = unit_dir(seg_p, len_p);

            for (ni, &tn_idx) in n_indices.iter().enumerate() {
                let tn = &tracks[tn_idx];
                let seg_n = tn.segment();
                let len_n = tn.length_nm();
                let (vx, vy) = unit_dir(seg_n, len_n);

                if (ux * vx + uy * vy).abs() < PARALLEL_COS_THRESHOLD {
                    continue;
                }

                // Project seg_n onto seg_p's axis u.
                let (t0, t1) = project_endpoints(seg_p.start, ux, uy, seg_n);
                let p_lo = t0.min(t1).max(0.0);
                let p_hi = t0.max(t1).min(len_p);
                let overlap = p_hi - p_lo;
                if overlap <= MIN_COUPLED_OVERLAP_NM {
                    continue;
                }

                let (proj_p, proj_n) = projected_pair(seg_p, ux, uy, seg_n, t0, t1, p_lo, p_hi);
                if !corridor_has_clear_line_of_sight(
                    board,
                    dp,
                    layer,
                    proj_p,
                    proj_n,
                    tracks,
                    foreign_tracks,
                    vias,
                ) {
                    continue;
                }

                let gap_nm = segment_to_segment_distance_nm(proj_p, proj_n)
                    - (tp.width.half_f64() + tn.width.half_f64());

                // Project seg_p onto seg_n's axis v for symmetric N-side nearest-partner sweep.
                let (s0, s1) = project_endpoints(seg_n.start, vx, vy, seg_p);
                let n_lo = s0.min(s1).max(0.0);
                let n_hi = s0.max(s1).min(len_n);

                p_candidates[pi].push(CandidateSpan {
                    partner_local: ni,
                    partner_track_idx: tn_idx,
                    lo: p_lo,
                    hi: p_hi,
                    gap_nm,
                });
                n_candidates[ni].push(CandidateSpan {
                    partner_local: pi,
                    partner_track_idx: tp_idx,
                    lo: n_lo,
                    hi: n_hi,
                    gap_nm,
                });
            }
        }

        // Step 2: Resolve nearest opposite-leg partner on elementary 1D intervals for both legs.
        let p_winners: Vec<Vec<(usize, f64, f64)>> = p_candidates
            .iter()
            .map(|cands| resolve_nearest_intervals(cands))
            .collect();
        let n_winners: Vec<Vec<(usize, f64, f64)>> = n_candidates
            .iter()
            .map(|cands| resolve_nearest_intervals(cands))
            .collect();

        // Step 3: Emit mutual-nearest CoupledRuns and accumulate coalesced coupled length.
        let mut layer_coupled = 0.0_f64;
        for (pi, wins) in p_winners.iter().enumerate() {
            let tp_idx = p_indices[pi];
            let tp = &tracks[tp_idx];
            let seg_p = tp.segment();
            let len_p = tp.length_nm();
            let (ux, uy) = unit_dir(seg_p, len_p);

            for &(ni, p_lo, p_hi) in wins {
                let tn_idx = n_indices[ni];
                let tn = &tracks[tn_idx];
                let seg_n = tn.segment();
                let len_n = tn.length_nm();
                let (vx, vy) = unit_dir(seg_n, len_n);

                // Intersect with N-side intervals where `pi` is also `ni`'s nearest partner.
                let (t0, t1) = project_endpoints(seg_p.start, ux, uy, seg_n);

                for &(win_pi, n_lo, n_hi) in &n_winners[ni] {
                    if win_pi != pi {
                        continue;
                    }
                    // Map N's [n_lo, n_hi] back onto P's axis u.
                    let n_pt_lo = Point::nm(
                        (seg_n.start.x.0 as f64 + vx * n_lo).round() as i64,
                        (seg_n.start.y.0 as f64 + vy * n_lo).round() as i64,
                    );
                    let n_pt_hi = Point::nm(
                        (seg_n.start.x.0 as f64 + vx * n_hi).round() as i64,
                        (seg_n.start.y.0 as f64 + vy * n_hi).round() as i64,
                    );
                    let (m0, m1) =
                        project_endpoints(seg_p.start, ux, uy, Segment::new(n_pt_lo, n_pt_hi));
                    let lo = p_lo.max(m0.min(m1));
                    let hi = p_hi.min(m0.max(m1));
                    let overlap = hi - lo;
                    if overlap <= MIN_COUPLED_OVERLAP_NM {
                        continue;
                    }

                    let (proj_p, proj_n) = projected_pair(seg_p, ux, uy, seg_n, t0, t1, lo, hi);
                    let gap_nm = segment_to_segment_distance_nm(proj_p, proj_n)
                        - (tp.width.half_f64() + tn.width.half_f64());
                    let within_gap_bounds = bounds.is_within_coupling_bounds(gap_nm);
                    let virtual_centerline = Segment::new(
                        Point::nm(
                            proj_p.start.x.0.midpoint(proj_n.start.x.0),
                            proj_p.start.y.0.midpoint(proj_n.start.y.0),
                        ),
                        Point::nm(
                            proj_p.end.x.0.midpoint(proj_n.end.x.0),
                            proj_p.end.y.0.midpoint(proj_n.end.y.0),
                        ),
                    );
                    if within_gap_bounds {
                        layer_coupled += overlap;
                    }
                    analysis.runs.push(CoupledRun {
                        layer,
                        track_p_idx: tp_idx,
                        track_n_idx: tn_idx,
                        proj_p,
                        proj_n,
                        virtual_centerline,
                        overlap_nm: overlap,
                        gap_nm,
                        within_gap_bounds,
                    });
                }
            }
        }
        if layer_coupled > 0.0 {
            analysis
                .coupled_length_by_layer
                .insert(layer, layer_coupled);
        }
    }

    analysis
        .runs
        .sort_by_key(|r| (r.layer, r.track_p_idx, r.track_n_idx));
    analysis
}

#[inline]
fn unit_dir(seg: Segment, len: f64) -> (f64, f64) {
    (
        (seg.end.x.0 - seg.start.x.0) as f64 / len,
        (seg.end.y.0 - seg.start.y.0) as f64 / len,
    )
}

#[inline]
fn project_endpoints(origin: Point, ux: f64, uy: f64, seg: Segment) -> (f64, f64) {
    let t0 =
        ((seg.start.x.0 - origin.x.0) as f64) * ux + ((seg.start.y.0 - origin.y.0) as f64) * uy;
    let t1 = ((seg.end.x.0 - origin.x.0) as f64) * ux + ((seg.end.y.0 - origin.y.0) as f64) * uy;
    (t0, t1)
}

#[derive(Copy, Clone, Debug)]
struct CandidateSpan {
    partner_local: usize,
    partner_track_idx: usize,
    lo: f64,
    hi: f64,
    gap_nm: f64,
}

/// Partition 1D candidate spans into elementary sub-intervals, pick the nearest partner
/// (lowest `gap_nm`, tie-breaking by `partner_track_idx`) on each sub-interval, and coalesce
/// adjacent sub-intervals with the same partner.
fn resolve_nearest_intervals(cands: &[CandidateSpan]) -> Vec<(usize, f64, f64)> {
    if cands.is_empty() {
        return Vec::new();
    }
    let mut coords: Vec<f64> = Vec::with_capacity(cands.len() * 2);
    for c in cands {
        coords.push(c.lo);
        coords.push(c.hi);
    }
    coords.sort_by(f64::total_cmp);
    coords.dedup();

    let mut out: Vec<(usize, f64, f64)> = Vec::new();
    for w in coords.windows(2) {
        let a = w[0];
        let b = w[1];
        let mid = 0.5 * (a + b);
        let mut best: Option<&CandidateSpan> = None;
        for c in cands {
            if c.lo <= mid && mid <= c.hi {
                let better = best.is_none_or(|cur| {
                    c.gap_nm
                        .total_cmp(&cur.gap_nm)
                        .then(c.partner_track_idx.cmp(&cur.partner_track_idx))
                        .is_lt()
                });
                if better {
                    best = Some(c);
                }
            }
        }
        if let Some(win) = best {
            if let Some(last) = out.last_mut()
                && last.0 == win.partner_local
                && last.2 == a
            {
                last.2 = b;
            } else {
                out.push((win.partner_local, a, b));
            }
        }
    }
    out
}

#[expect(clippy::too_many_arguments)]
fn projected_pair(
    seg_p: Segment,
    ux: f64,
    uy: f64,
    seg_n: Segment,
    t0: f64,
    t1: f64,
    lo: f64,
    hi: f64,
) -> (Segment, Segment) {
    let p_start = Point::nm(
        (seg_p.start.x.0 as f64 + ux * lo).round() as i64,
        (seg_p.start.y.0 as f64 + uy * lo).round() as i64,
    );
    let p_end = Point::nm(
        (seg_p.start.x.0 as f64 + ux * hi).round() as i64,
        (seg_p.start.y.0 as f64 + uy * hi).round() as i64,
    );

    let denom = t1 - t0;
    let s_lo = ((lo - t0) / denom).clamp(0.0, 1.0);
    let s_hi = ((hi - t0) / denom).clamp(0.0, 1.0);
    let n_dx = (seg_n.end.x.0 - seg_n.start.x.0) as f64;
    let n_dy = (seg_n.end.y.0 - seg_n.start.y.0) as f64;
    let n_start = Point::nm(
        (seg_n.start.x.0 as f64 + n_dx * s_lo).round() as i64,
        (seg_n.start.y.0 as f64 + n_dy * s_lo).round() as i64,
    );
    let n_end = Point::nm(
        (seg_n.start.x.0 as f64 + n_dx * s_hi).round() as i64,
        (seg_n.start.y.0 as f64 + n_dy * s_hi).round() as i64,
    );

    (Segment::new(p_start, p_end), Segment::new(n_start, n_end))
}

#[expect(clippy::too_many_arguments)]
fn corridor_has_clear_line_of_sight(
    board: &Board,
    dp: &DiffPair,
    layer: LayerId,
    proj_p: Segment,
    proj_n: Segment,
    tracks: &[Track],
    foreign_tracks: &[usize],
    vias: &[Via],
) -> bool {
    let corridor = Polygon::new(vec![proj_p.start, proj_p.end, proj_n.end, proj_n.start]);
    if corridor.is_degenerate() {
        return true;
    }
    let Some(corridor_bbox) = corridor.bbox() else {
        return true;
    };
    let edges = [
        Segment::new(proj_p.start, proj_p.end),
        Segment::new(proj_p.end, proj_n.end),
        Segment::new(proj_n.end, proj_n.start),
        Segment::new(proj_n.start, proj_p.start),
    ];

    // 1. Foreign tracks on the same layer.
    for &idx in foreign_tracks {
        let ft = &tracks[idx];
        let half_w = ft.width.half_f64();
        let ft_bbox = ft.segment().bbox().expand(Nm(half_w.ceil() as i64));
        if !corridor_bbox.intersects(ft_bbox) {
            continue;
        }
        if segment_to_polygon_distance_nm(ft.segment(), &corridor) < half_w {
            return false;
        }
    }

    // 2. Foreign vias spanning this layer.
    for via in vias {
        if via.net == dp.pos || via.net == dp.neg || !via.spans_layer(layer) {
            continue;
        }
        let dia = via.copper_diameter_on(layer).max(via.drill);
        let v_bbox = Rect::from_center_size(via.position, dia, dia);
        if !corridor_bbox.intersects(v_bbox) {
            continue;
        }
        if point_to_polygon_distance_nm(via.position, &corridor) < dia.half_f64() {
            return false;
        }
    }

    // 3. Foreign pads on this layer (or drilled barrels piercing this layer).
    for pad in &board.pads {
        if pad.net == Some(dp.pos) || pad.net == Some(dp.neg) {
            continue;
        }
        let barrel_only = is_barrel_only_on_layer(pad, layer);
        if !barrel_only && !pad.layers.contains(layer) {
            continue;
        }
        let pad_bbox = pad.bbox();
        if !corridor_bbox.intersects(pad_bbox) {
            continue;
        }
        if barrel_only {
            if corridor.contains_point(pad.position)
                || edges
                    .iter()
                    .any(|&e| segment_to_pad_drill_distance_nm(e, pad).is_some_and(|d| d <= 0.0))
            {
                return false;
            }
        } else if corridor.contains_point(pad.copper_center())
            || corridor
                .vertices
                .iter()
                .any(|&v| point_to_pad_distance_nm(v, pad) <= 0.0)
            || edges
                .iter()
                .any(|&e| segment_to_pad_distance_nm(e, pad) <= 0.0)
        {
            return false;
        }
    }

    // 4. Netless copper graphics on this layer.
    for cg in &board.copper_graphics {
        if cg.layer != layer {
            continue;
        }
        let Some(cg_bbox) = cg.bbox() else {
            continue;
        };
        if !corridor_bbox.intersects(cg_bbox) {
            continue;
        }
        if corridor.contains_point(cg_bbox.center())
            || corridor
                .vertices
                .iter()
                .any(|&v| point_to_copper_graphic_distance_nm(v, cg) <= 0.0)
            || edges
                .iter()
                .any(|&e| segment_to_copper_graphic_distance_nm(e, cg) <= 0.0)
        {
            return false;
        }
    }

    true
}
