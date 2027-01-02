//! Differential-pair coupling, gap, uncoupled-length, net-length, and skew DRC rules
//! plus board-conditional differential-pair / length-match `RouteMetrics` (ADR 0025).

use std::ops::ControlFlow;

use pcb_core::distance::{
    indexed_filled_polygon_within_polygon_nm, pad_to_polygon_distance_nm,
    point_to_polygon_distance_nm, polygon_to_polygon_distance_nm, segment_to_polygon_distance_nm,
    segment_to_segment_distance_nm,
};
use pcb_core::length::effective_net_length;
use pcb_core::spatial::AabbTree;
use pcb_core::{
    CopperGraphicShape, DiffPair, DiffPairGapRule, LayerId, LayerSet, NetId, Nm, Point, Polygon,
    RuleSeverity, Segment, SkewScope, Track,
};
use rustc_hash::FxHashMap;

use crate::spatial::IndexedZonePoly;
use crate::{
    DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity, ViolationKind,
};

/// KiCad's `DRCEpsilon` tolerance (`0.0005 mm = 500 nm`) applied to **Coupled Gap** bounds.
const DRC_EPSILON_NM: f64 = 500.0;
/// Minimum `|u · v|` cosine threshold for same-layer parallel segment matching.
const PARALLEL_COS_THRESHOLD: f64 = 0.999;
/// Minimum 1D overlap length (`1_000 nm = 1 µm`) for a parallel segment pair to be considered.
const MIN_OVERLAP_NM: f64 = 1_000.0;
/// Floating-point rounding guard (`1 nm`) for **Uncoupled Length** threshold comparisons.
const UNCOUPLED_ROUNDING_EPS_NM: f64 = 1.0;
/// Minimum tolerance floor (`0.05 mm = 50_000 nm`) for target-only coupled-gap bounds.
const TARGET_GAP_MIN_TOL_NM: f64 = 50_000.0;
/// Fractional tolerance (`25%`) of `coupled_gap` for target-only coupled-gap bounds.
const TARGET_GAP_TOL_FRAC: f64 = 0.25;

/// Board-conditional differential-pair and length-match quality metrics surfaced on `RouteMetrics`.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub(crate) struct DiffPairQualityMetrics {
    pub(crate) max_intra_pair_skew_mm: Option<f64>,
    pub(crate) min_diff_pair_coupling_pct: Option<f64>,
    pub(crate) max_group_skew_mm: Option<f64>,
}

#[inline]
fn map_rule_severity(sev: RuleSeverity) -> Option<Severity> {
    match sev {
        RuleSeverity::Error => Some(Severity::Error),
        RuleSeverity::Warning => Some(Severity::Warning),
        RuleSeverity::Ignore => None,
    }
}

#[inline]
fn is_parallel_cos(u: (f64, f64), v: (f64, f64)) -> bool {
    (u.0 * v.0 + u.1 * v.1).abs() >= PARALLEL_COS_THRESHOLD
}

/// Target-only tolerance `max(0.05 mm, 0.25 * coupled_gap)` in nm.
#[inline]
fn target_gap_tolerance_nm(coupled_gap: Nm) -> f64 {
    TARGET_GAP_MIN_TOL_NM.max(TARGET_GAP_TOL_FRAC * coupled_gap.0.max(0) as f64)
}

/// Active coupled-gap bounds `[lo_nm, hi_nm]` on `layer` for a differential pair,
/// incorporating KiCad's `500 nm` `DRCEpsilon`.
fn coupled_gap_bounds_on_layer(
    ctx: &DrcContext<'_>,
    dp: &DiffPair,
    layer: LayerId,
    active_gap_rule: Option<&DiffPairGapRule>,
) -> (f64, f64) {
    let tol = target_gap_tolerance_nm(dp.coupled_gap);
    let target_upper = dp.coupled_gap.0 as f64 + tol + DRC_EPSILON_NM;
    if let Some(rule) = active_gap_rule {
        let lo = rule
            .min
            .map_or(f64::NEG_INFINITY, |m| m.0 as f64 - DRC_EPSILON_NM);
        let hi = rule
            .max
            .map_or(target_upper, |m| m.0 as f64 + DRC_EPSILON_NM);
        (lo, hi)
    } else {
        let eff_intra = ctx
            .net_index
            .effective_clearance_on_layer(Some(dp.pos), Some(dp.neg), layer)
            .0 as f64;
        let lo = eff_intra.max(dp.coupled_gap.0 as f64 - tol) - DRC_EPSILON_NM;
        (lo, target_upper)
    }
}

/// Last active (non-`Ignore`) `DiffPairGapRule` on `dp` covering `layer` (KiCad later-rule-wins).
fn active_gap_rule_on_layer(dp: &DiffPair, layer: LayerId) -> Option<&DiffPairGapRule> {
    dp.gap_rules
        .iter()
        .rev()
        .find(|r| r.severity != RuleSeverity::Ignore && r.layers.contains(layer))
}

/// Returns `true` if any active (non-`Ignore`) `DiffPairUncoupledRule` on `dp` covers `layer`.
fn has_active_uncoupled_rule_on_layer(dp: &DiffPair, layer: LayerId) -> bool {
    dp.uncoupled_rules
        .iter()
        .any(|r| r.severity != RuleSeverity::Ignore && r.layers.contains(layer))
}

/// One matched 1D sub-interval on a positive-leg track paired with its nearest visible
/// negative-leg partner.
#[derive(Copy, Clone, Debug)]
struct MatchedInterval {
    track_p_idx: usize,
    track_n_idx: usize,
    /// Length of the 1D overlap interval along the positive leg (in nm).
    overlap_len_nm: f64,
    /// Measured edge-to-edge gap (in nm).
    gap_nm: f64,
    /// Representative board coordinate for violation callouts.
    location: Point,
}

/// Per-layer coupling analysis summary for a single differential pair.
struct LayerCouplingAnalysis {
    len_p_nm: f64,
    len_n_nm: f64,
    /// Nearest-visible matched intervals along `pos` tracks.
    intervals_p: Vec<MatchedInterval>,
    /// Nearest-visible matched intervals along `neg` tracks (for symmetric clamping).
    intervals_n: Vec<MatchedInterval>,
}

fn sum_coupled_intervals(intervals: &[MatchedInterval], lo_gap: f64, hi_gap: f64) -> f64 {
    intervals
        .iter()
        .filter(|m| m.gap_nm >= lo_gap && m.gap_nm <= hi_gap)
        .map(|m| m.overlap_len_nm)
        .sum()
}

impl LayerCouplingAnalysis {
    /// Total coupled length on this layer for intervals whose `gap_nm` falls within `[lo_gap, hi_gap]`.
    fn coupled_length_nm(&self, lo_gap: f64, hi_gap: f64) -> f64 {
        let coupled_p = sum_coupled_intervals(&self.intervals_p, lo_gap, hi_gap);
        let coupled_n = sum_coupled_intervals(&self.intervals_n, lo_gap, hi_gap);
        coupled_p
            .min(coupled_n)
            .min(self.len_p_nm.min(self.len_n_nm))
    }
}

/// Point along `track` at signed distance `t_nm` from `track.start` along unit vector `(ux, uy)`.
#[inline]
fn point_along_track(track: &Track, ux: f64, uy: f64, t_nm: f64) -> Point {
    Point::nm(
        (track.start.x.0 as f64 + ux * t_nm).round() as i64,
        (track.start.y.0 as f64 + uy * t_nm).round() as i64,
    )
}

/// Returns `true` iff no foreign copper feature (track, pad, via, filled zone, or copper graphic)
/// on `layer_slot` intersects the corridor between `proj_p` and `proj_n`.
#[expect(clippy::too_many_arguments)]
fn has_clear_line_of_sight(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_trees: &[AabbTree],
    layer: LayerId,
    layer_slot: usize,
    net_p: NetId,
    net_n: NetId,
    p0: Point,
    p1: Point,
    n0: Point,
    n1: Point,
) -> bool {
    let corridor = Polygon::new(vec![p0, p1, n1, n0]);
    if corridor.twice_signed_area_i128() == 0 {
        return true;
    }
    let Some(corridor_bb) = corridor.bbox() else {
        return true;
    };

    // 1. Foreign tracks on this layer.
    let track_hit = feature_trees.track_trees[layer_slot].query_while(corridor_bb, |ti_u32| {
        let ft = &ctx.solution.tracks[ti_u32 as usize];
        if ft.net == net_p || ft.net == net_n {
            return ControlFlow::Continue(());
        }
        if segment_to_polygon_distance_nm(ft.segment(), &corridor) <= ft.width.half_f64() {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    });
    if track_hit.is_break() {
        return false;
    }

    // 2. Foreign pads on this layer.
    let pad_hit = feature_trees.pad_trees[layer_slot].query_while(corridor_bb, |pi_u32| {
        let pad = &ctx.board.pads[pi_u32 as usize];
        if pad.net == Some(net_p) || pad.net == Some(net_n) {
            return ControlFlow::Continue(());
        }
        if pad.layers.contains(layer) && pad_to_polygon_distance_nm(pad, &corridor) <= 0.0 {
            return ControlFlow::Break(());
        }
        ControlFlow::Continue(())
    });
    if pad_hit.is_break() {
        return false;
    }

    // 3. Foreign vias spanning this layer (`via_trees[layer_slot]` only indexes spanning vias).
    let via_hit = feature_trees.via_trees[layer_slot].query_while(corridor_bb, |vi_u32| {
        let via = &ctx.solution.vias[vi_u32 as usize];
        if via.net == net_p || via.net == net_n {
            return ControlFlow::Continue(());
        }
        let r = via.copper_diameter_on(layer).max(via.drill).half_f64();
        if point_to_polygon_distance_nm(via.position, &corridor) <= r {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    });
    if via_hit.is_break() {
        return false;
    }

    // 4. Foreign filled copper zones on this layer.
    if let Some(ztree) = zone_trees.get(layer_slot) {
        let zone_hit = ztree.query_while(corridor_bb, |zi_u32| {
            let za = &indexed_zones[zi_u32 as usize];
            if za.net == net_p || za.net == net_n {
                return ControlFlow::Continue(());
            }
            if indexed_filled_polygon_within_polygon_nm(&za.indexed, &corridor, 0.0) {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        });
        if zone_hit.is_break() {
            return false;
        }
    }

    // 5. Netless copper graphics on this layer.
    let cg_hit = ctx.copper_graphic_trees[layer_slot].query_while(corridor_bb, |cgi_u32| {
        let cg = &ctx.board.copper_graphics[cgi_u32 as usize];
        let blocked = match &cg.shape {
            CopperGraphicShape::Segment { start, end, width } => {
                segment_to_polygon_distance_nm(Segment::new(*start, *end), &corridor)
                    <= width.half_f64()
            }
            CopperGraphicShape::Polygon(poly) => {
                polygon_to_polygon_distance_nm(poly, &corridor) <= 0.0
            }
        };
        if blocked {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    });
    cg_hit.is_continue()
}

/// Candidate parallel visible opposite-leg span along one host segment.
#[derive(Copy, Clone, Debug)]
struct CandidateSpan {
    lo: f64,
    hi: f64,
    gap_nm: f64,
    other_idx: usize,
    location: Point,
}

/// Compute nearest-visible matched intervals for every segment in `primary` against `secondary`.
///
/// When `primary_is_pos` is `true`, `track_p_idx` is the primary index and `track_n_idx` is the
/// secondary index; when `false`, they are swapped.
#[expect(clippy::too_many_arguments)]
fn match_nearest_visible_intervals(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_trees: &[AabbTree],
    layer: LayerId,
    layer_slot: usize,
    net_p: NetId,
    net_n: NetId,
    primary: &[(usize, &Track)],
    secondary: &[(usize, &Track)],
    primary_is_pos: bool,
) -> Vec<MatchedInterval> {
    let mut out = Vec::new();
    let mut candidates: Vec<CandidateSpan> = Vec::new();
    let mut breakpoints: Vec<f64> = Vec::new();

    for &(pi, track_a) in primary {
        let len_a = track_a.length_nm();
        if len_a <= MIN_OVERLAP_NM {
            continue;
        }
        let ux = (track_a.end.x.0 - track_a.start.x.0) as f64 / len_a;
        let uy = (track_a.end.y.0 - track_a.start.y.0) as f64 / len_a;

        candidates.clear();
        for &(si, track_b) in secondary {
            let len_b = track_b.length_nm();
            if len_b <= MIN_OVERLAP_NM {
                continue;
            }
            let vx = (track_b.end.x.0 - track_b.start.x.0) as f64 / len_b;
            let vy = (track_b.end.y.0 - track_b.start.y.0) as f64 / len_b;
            if !is_parallel_cos((ux, uy), (vx, vy)) {
                continue;
            }

            // 1D overlap of track_b projected onto track_a's axis [0, len_a].
            let t0 = (track_b.start.x.0 - track_a.start.x.0) as f64 * ux
                + (track_b.start.y.0 - track_a.start.y.0) as f64 * uy;
            let t1 = (track_b.end.x.0 - track_a.start.x.0) as f64 * ux
                + (track_b.end.y.0 - track_a.start.y.0) as f64 * uy;
            let lo = t0.min(t1).max(0.0);
            let hi = t0.max(t1).min(len_a);
            if hi - lo <= MIN_OVERLAP_NM {
                continue;
            }

            let a0 = point_along_track(track_a, ux, uy, lo);
            let a1 = point_along_track(track_a, ux, uy, hi);

            // Project a0 and a1 onto track_b's axis [0, len_b] so b0 corresponds to a0 and b1 to a1.
            let sb0 = ((a0.x.0 - track_b.start.x.0) as f64 * vx
                + (a0.y.0 - track_b.start.y.0) as f64 * vy)
                .clamp(0.0, len_b);
            let sb1 = ((a1.x.0 - track_b.start.x.0) as f64 * vx
                + (a1.y.0 - track_b.start.y.0) as f64 * vy)
                .clamp(0.0, len_b);
            let b0 = point_along_track(track_b, vx, vy, sb0);
            let b1 = point_along_track(track_b, vx, vy, sb1);

            if !has_clear_line_of_sight(
                ctx,
                feature_trees,
                indexed_zones,
                zone_trees,
                layer,
                layer_slot,
                net_p,
                net_n,
                a0,
                a1,
                b0,
                b1,
            ) {
                continue;
            }

            let center_dist =
                segment_to_segment_distance_nm(Segment::new(a0, a1), Segment::new(b0, b1));
            let gap_nm = center_dist - (track_a.width.0 + track_b.width.0) as f64 * 0.5;
            let mid_a = Point::nm(a0.x.0.midpoint(a1.x.0), a0.y.0.midpoint(a1.y.0));
            let mid_b = Point::nm(b0.x.0.midpoint(b1.x.0), b0.y.0.midpoint(b1.y.0));
            let location = Point::nm(mid_a.x.0.midpoint(mid_b.x.0), mid_a.y.0.midpoint(mid_b.y.0));

            candidates.push(CandidateSpan {
                lo,
                hi,
                gap_nm,
                other_idx: si,
                location,
            });
        }

        if candidates.is_empty() {
            continue;
        }

        // Partition [0, len_a] at all candidate endpoints and pick the nearest visible partner
        // for each elementary sub-interval (no double-counting across overlapping segments).
        breakpoints.clear();
        for c in &candidates {
            breakpoints.push(c.lo);
            breakpoints.push(c.hi);
        }
        breakpoints.sort_unstable_by(f64::total_cmp);

        for win in breakpoints.windows(2) {
            let sub_lo = win[0];
            let sub_hi = win[1];
            if sub_hi <= sub_lo {
                continue;
            }
            let sub_mid = 0.5 * (sub_lo + sub_hi);
            if let Some(best_c) = candidates
                .iter()
                .filter(|c| c.lo <= sub_mid && sub_mid <= c.hi)
                .min_by(|a, b| {
                    a.gap_nm
                        .total_cmp(&b.gap_nm)
                        .then_with(|| a.other_idx.cmp(&b.other_idx))
                })
            {
                let (track_p_idx, track_n_idx) = if primary_is_pos {
                    (pi, best_c.other_idx)
                } else {
                    (best_c.other_idx, pi)
                };
                out.push(MatchedInterval {
                    track_p_idx,
                    track_n_idx,
                    overlap_len_nm: sub_hi - sub_lo,
                    gap_nm: best_c.gap_nm,
                    location: best_c.location,
                });
            }
        }
    }

    out
}

/// Analyze coupling for `dp` on a single valid copper `layer`.
#[expect(clippy::too_many_arguments)]
fn analyze_layer_coupling(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_trees: &[AabbTree],
    dp: &DiffPair,
    layer: LayerId,
    layer_slot: usize,
    tracks_p: &[(usize, &Track)],
    tracks_n: &[(usize, &Track)],
) -> LayerCouplingAnalysis {
    let len_p_nm: f64 = tracks_p.iter().map(|(_, t)| t.length_nm()).sum();
    let len_n_nm: f64 = tracks_n.iter().map(|(_, t)| t.length_nm()).sum();

    let intervals_p = match_nearest_visible_intervals(
        ctx,
        feature_trees,
        indexed_zones,
        zone_trees,
        layer,
        layer_slot,
        dp.pos,
        dp.neg,
        tracks_p,
        tracks_n,
        true,
    );
    let intervals_n = match_nearest_visible_intervals(
        ctx,
        feature_trees,
        indexed_zones,
        zone_trees,
        layer,
        layer_slot,
        dp.pos,
        dp.neg,
        tracks_n,
        tracks_p,
        false,
    );

    LayerCouplingAnalysis {
        len_p_nm,
        len_n_nm,
        intervals_p,
        intervals_n,
    }
}

/// Representative anchor location for a net on `layers` (midpoint of first matched track,
/// falling back to board outline center).
fn representative_net_location(ctx: &DrcContext<'_>, net: NetId, layers: &LayerSet) -> Point {
    if let Some(track) = ctx
        .solution
        .tracks
        .iter()
        .find(|t| t.net == net && layers.contains(t.layer) && t.start != t.end)
    {
        return Point::nm(
            track.start.x.0.midpoint(track.end.x.0),
            track.start.y.0.midpoint(track.end.y.0),
        );
    }
    ctx.board.outline.center()
}

/// Returns `true` if `net` has at least one non-zero-length track on `layers`.
fn net_has_tracks_on_layers(ctx: &DrcContext<'_>, net: NetId, layers: &LayerSet) -> bool {
    ctx.solution
        .tracks
        .iter()
        .any(|t| t.net == net && layers.contains(t.layer) && t.start != t.end)
}

/// Look up human-readable net name (falling back to `Display` of `NetId`).
fn net_name(ctx: &DrcContext<'_>, net: NetId) -> String {
    ctx.board
        .net(net)
        .map_or_else(|| net.to_string(), |n| n.name.clone())
}

/// Run all differential-pair coupling, gap, uncoupled-length, length, and skew DRC checks
/// and compute the 3 board-conditional `RouteMetrics` fields (ADR 0025).
///
/// Zero-overhead fast path when `board.diff_pairs`, `board.length_rules`, and `board.skew_rules`
/// are all empty.
pub(crate) fn check_diff_pairs_length_and_skew(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_trees: &[AabbTree],
    violations: &mut Vec<DrcViolation>,
) -> DiffPairQualityMetrics {
    let board = ctx.board;
    if board.diff_pairs.is_empty() && board.length_rules.is_empty() && board.skew_rules.is_empty() {
        return DiffPairQualityMetrics::default();
    }

    let mut metrics = DiffPairQualityMetrics::default();
    let layer_count = ctx.valid_layers.len();

    // Index non-zero-length tracks by `(NetId, layer_slot)` once for all diff-pair checks.
    let mut tracks_by_net_layer: FxHashMap<(NetId, usize), Vec<(usize, &Track)>> =
        FxHashMap::default();
    if !board.diff_pairs.is_empty() {
        for (ti, track) in ctx.solution.tracks.iter().enumerate() {
            if track.start == track.end {
                continue;
            }
            let slot = ctx.layer_slot_by_id[track.layer.0 as usize];
            if slot == INVALID_LAYER_SLOT {
                continue;
            }
            tracks_by_net_layer
                .entry((track.net, slot as usize))
                .or_default()
                .push((ti, track));
        }
    }

    // 1. Differential pair coupling, gap, uncoupled length, and pair metrics.
    let mut gap_violations: Vec<((u32, u8, usize, usize), DrcViolation)> = Vec::new();
    let mut max_intra_skew_nm: Option<i64> = None;
    let mut min_coupling_pct: Option<f64> = None;

    for dp in &board.diff_pairs {
        let mut per_layer: Vec<LayerCouplingAnalysis> = Vec::with_capacity(layer_count);
        let mut total_tracks_p = 0usize;
        let mut total_tracks_n = 0usize;

        for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
            let tp = tracks_by_net_layer
                .get(&(dp.pos, l_idx))
                .map_or(&[][..], Vec::as_slice);
            let tn = tracks_by_net_layer
                .get(&(dp.neg, l_idx))
                .map_or(&[][..], Vec::as_slice);
            total_tracks_p += tp.len();
            total_tracks_n += tn.len();
            per_layer.push(analyze_layer_coupling(
                ctx,
                feature_trees,
                indexed_zones,
                zone_trees,
                dp,
                layer,
                l_idx,
                tp,
                tn,
            ));
        }

        // 1a. DiffPairGapRule enforcement.
        for rule in &dp.gap_rules {
            let Some(sev) = map_rule_severity(rule.severity) else {
                continue;
            };
            for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
                if !rule.layers.contains(layer) {
                    continue;
                }
                let has_uncoupled = has_active_uncoupled_rule_on_layer(dp, layer);
                // Deduplicate per `(track_p_idx, track_n_idx)`.
                let mut pair_worst: FxHashMap<(usize, usize), (f64, Point)> = FxHashMap::default();
                for iv in &per_layer[l_idx].intervals_p {
                    let too_tight = rule
                        .min
                        .is_some_and(|min_nm| iv.gap_nm < min_nm.0 as f64 - DRC_EPSILON_NM);
                    let too_wide = !has_uncoupled
                        && rule
                            .max
                            .is_some_and(|max_nm| iv.gap_nm > max_nm.0 as f64 + DRC_EPSILON_NM);
                    if !too_tight && !too_wide {
                        continue;
                    }
                    pair_worst
                        .entry((iv.track_p_idx, iv.track_n_idx))
                        .or_insert((iv.gap_nm, iv.location));
                }

                for ((tp_idx, tn_idx), (gap_nm, location)) in pair_worst {
                    let actual_gap_nm = gap_nm.round() as i64;
                    let item_p = format!("track#{tp_idx}({})", dp.pos);
                    let item_n = format!("track#{tn_idx}({})", dp.neg);
                    let message = format!(
                        "diff pair '{}' ({}) gap {:.4}mm out of range for rule '{}' on {layer}",
                        dp.name,
                        dp.id,
                        actual_gap_nm as f64 / 1e6,
                        rule.name,
                    );
                    gap_violations.push((
                        (dp.id.0, layer.0, tp_idx, tn_idx),
                        DrcViolation {
                            severity: sev,
                            kind: ViolationKind::DiffPairGapOutOfRange {
                                pair_id: dp.id,
                                pair_name: dp.name.clone(),
                                rule_name: rule.name.clone(),
                                layer,
                                actual_gap_nm,
                                min_nm: rule.min.map(|m| m.0),
                                max_nm: rule.max.map(|m| m.0),
                                item_p,
                                item_n,
                            },
                            location,
                            message,
                        },
                    ));
                }
            }
        }

        // 1b. DiffPairUncoupledRule enforcement.
        for rule in &dp.uncoupled_rules {
            let Some(sev) = map_rule_severity(rule.severity) else {
                continue;
            };
            let mut matched_p = false;
            let mut matched_n = false;
            let mut len_p = 0.0_f64;
            let mut len_n = 0.0_f64;
            let mut total_coupled = 0.0_f64;

            for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
                if !rule.layers.contains(layer) {
                    continue;
                }
                let analysis = &per_layer[l_idx];
                if analysis.len_p_nm > 0.0 {
                    matched_p = true;
                }
                if analysis.len_n_nm > 0.0 {
                    matched_n = true;
                }
                len_p += analysis.len_p_nm;
                len_n += analysis.len_n_nm;
                let active_gap = active_gap_rule_on_layer(dp, layer);
                let (lo_gap, hi_gap) = coupled_gap_bounds_on_layer(ctx, dp, layer, active_gap);
                total_coupled += analysis.coupled_length_nm(lo_gap, hi_gap);
            }

            if !matched_p || !matched_n {
                continue;
            }

            let actual_uncoupled = (len_p.max(len_n) - total_coupled).max(0.0);
            if actual_uncoupled > rule.max.0 as f64 + UNCOUPLED_ROUNDING_EPS_NM {
                let actual_uncoupled_nm = actual_uncoupled.round() as i64;
                let location = representative_net_location(ctx, dp.pos, &rule.layers);
                violations.push(DrcViolation {
                    severity: sev,
                    kind: ViolationKind::DiffPairUncoupledLength {
                        pair_id: dp.id,
                        pair_name: dp.name.clone(),
                        rule_name: rule.name.clone(),
                        actual_uncoupled_nm,
                        max_nm: rule.max.0,
                    },
                    location,
                    message: format!(
                        "diff pair '{}' ({}) uncoupled length {:.4}mm > max {:.4}mm for rule '{}'",
                        dp.name,
                        dp.id,
                        actual_uncoupled_nm as f64 / 1e6,
                        rule.max.0 as f64 / 1e6,
                        rule.name,
                    ),
                });
            }
        }

        // 1c. Board-conditional pair metrics (only when both legs have routed tracks).
        if total_tracks_p > 0 && total_tracks_n > 0 {
            let eff_p = effective_net_length(
                board,
                &ctx.solution.tracks,
                &ctx.solution.vias,
                &ctx.solution.zones,
                dp.pos,
                &LayerSet::All,
            );
            let eff_n = effective_net_length(
                board,
                &ctx.solution.tracks,
                &ctx.solution.vias,
                &ctx.solution.zones,
                dp.neg,
                &LayerSet::All,
            );
            let skew_nm = (eff_p.0 - eff_n.0).abs();
            max_intra_skew_nm = Some(max_intra_skew_nm.map_or(skew_nm, |cur| cur.max(skew_nm)));

            let mut all_len_p = 0.0_f64;
            let mut all_len_n = 0.0_f64;
            let mut all_coupled = 0.0_f64;
            for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
                let analysis = &per_layer[l_idx];
                all_len_p += analysis.len_p_nm;
                all_len_n += analysis.len_n_nm;
                let active_gap = active_gap_rule_on_layer(dp, layer);
                let (lo_gap, hi_gap) = coupled_gap_bounds_on_layer(ctx, dp, layer, active_gap);
                all_coupled += analysis.coupled_length_nm(lo_gap, hi_gap);
            }
            let denom = all_len_p.max(all_len_n);
            let pct = (100.0 * all_coupled / denom).clamp(0.0, 100.0);
            min_coupling_pct = Some(min_coupling_pct.map_or(pct, |cur| cur.min(pct)));
        }
    }

    // Deterministic sort for DiffPairGapOutOfRange: (pair_id, layer, track_p_idx, track_n_idx).
    gap_violations.sort_unstable_by_key(|(key, _)| *key);
    for (_, v) in gap_violations {
        violations.push(v);
    }

    metrics.max_intra_pair_skew_mm = max_intra_skew_nm.map(|nm| nm as f64 / 1e6);
    metrics.min_diff_pair_coupling_pct = min_coupling_pct;

    // 2. LengthRule enforcement.
    for rule in &board.length_rules {
        let Some(sev) = map_rule_severity(rule.severity) else {
            continue;
        };
        for &net in &rule.nets {
            if !net_has_tracks_on_layers(ctx, net, &rule.layers) {
                continue;
            }
            let actual = effective_net_length(
                board,
                &ctx.solution.tracks,
                &ctx.solution.vias,
                &ctx.solution.zones,
                net,
                &rule.layers,
            );
            let too_short = rule.min.is_some_and(|min_nm| actual < min_nm);
            let too_long = rule.max.is_some_and(|max_nm| actual > max_nm);
            if too_short || too_long {
                let n_name = net_name(ctx, net);
                let location = representative_net_location(ctx, net, &rule.layers);
                violations.push(DrcViolation {
                    severity: sev,
                    kind: ViolationKind::LengthOutOfRange {
                        net,
                        net_name: n_name.clone(),
                        rule_name: rule.name.clone(),
                        actual_length_nm: actual.0,
                        min_nm: rule.min.map(|m| m.0),
                        max_nm: rule.max.map(|m| m.0),
                    },
                    location,
                    message: format!(
                        "net '{}' ({net}) length {:.4}mm out of range for rule '{}'",
                        n_name,
                        actual.0 as f64 / 1e6,
                        rule.name,
                    ),
                });
            }
        }
    }

    // 3. SkewRule enforcement (IntraPair and Group) + max_group_skew_mm metric.
    let mut max_group_skew_nm: Option<i64> = None;
    for rule in &board.skew_rules {
        let Some(sev) = map_rule_severity(rule.severity) else {
            continue;
        };

        let (pair_id, routed_nets): (Option<pcb_core::DiffPairId>, Vec<(NetId, Nm)>) =
            match &rule.scope {
                SkewScope::IntraPair(dp_id) => {
                    let Some(dp) = board.diff_pairs.iter().find(|d| d.id == *dp_id) else {
                        continue;
                    };
                    if !net_has_tracks_on_layers(ctx, dp.pos, &rule.layers)
                        || !net_has_tracks_on_layers(ctx, dp.neg, &rule.layers)
                    {
                        continue;
                    }
                    let lp = effective_net_length(
                        board,
                        &ctx.solution.tracks,
                        &ctx.solution.vias,
                        &ctx.solution.zones,
                        dp.pos,
                        &rule.layers,
                    );
                    let ln = effective_net_length(
                        board,
                        &ctx.solution.tracks,
                        &ctx.solution.vias,
                        &ctx.solution.zones,
                        dp.neg,
                        &rule.layers,
                    );
                    (Some(*dp_id), vec![(dp.pos, lp), (dp.neg, ln)])
                }
                SkewScope::Group(nets) => {
                    let mut group = Vec::with_capacity(nets.len());
                    for &net in nets {
                        if !net_has_tracks_on_layers(ctx, net, &rule.layers) {
                            continue;
                        }
                        let len = effective_net_length(
                            board,
                            &ctx.solution.tracks,
                            &ctx.solution.vias,
                            &ctx.solution.zones,
                            net,
                            &rule.layers,
                        );
                        group.push((net, len));
                    }
                    if group.len() < 2 {
                        continue;
                    }
                    (None, group)
                }
            };

        // Reference net: maximum effective length, tie-breaking by lowest NetId.
        let (ref_net, ref_length) = routed_nets
            .iter()
            .copied()
            .max_by(|a, b| a.1.cmp(&b.1).then_with(|| b.0.cmp(&a.0)))
            .expect("routed_nets has >= 2 entries");

        if pair_id.is_none() {
            let min_len = routed_nets
                .iter()
                .map(|(_, l)| l.0)
                .min()
                .unwrap_or(ref_length.0);
            let spread = ref_length.0 - min_len;
            max_group_skew_nm = Some(max_group_skew_nm.map_or(spread, |cur| cur.max(spread)));
        }

        let ref_net_name = net_name(ctx, ref_net);
        for &(net, actual) in &routed_nets {
            let actual_skew_nm = ref_length.0 - actual.0;
            let exceeds_max = rule.max.is_some_and(|max_nm| actual_skew_nm > max_nm.0);
            let below_min =
                net != ref_net && rule.min.is_some_and(|min_nm| actual_skew_nm < min_nm.0);
            if exceeds_max || below_min {
                let n_name = net_name(ctx, net);
                let location = representative_net_location(ctx, net, &rule.layers);
                violations.push(DrcViolation {
                    severity: sev,
                    kind: ViolationKind::SkewOutOfRange {
                        net,
                        net_name: n_name.clone(),
                        ref_net,
                        ref_net_name: ref_net_name.clone(),
                        rule_name: rule.name.clone(),
                        pair_id,
                        actual_skew_nm,
                        actual_length_nm: actual.0,
                        ref_length_nm: ref_length.0,
                        min_nm: rule.min.map(|m| m.0),
                        max_nm: rule.max.map(|m| m.0),
                    },
                    location,
                    message: format!(
                        "net '{}' ({net}) skew {:.4}mm vs ref '{}' ({ref_net}) out of range for rule '{}'",
                        n_name,
                        actual_skew_nm as f64 / 1e6,
                        ref_net_name,
                        rule.name,
                    ),
                });
            }
        }
    }

    metrics.max_group_skew_mm = max_group_skew_nm.map(|nm| nm as f64 / 1e6);
    metrics
}

#[cfg(test)]
mod tests {
    use super::{PARALLEL_COS_THRESHOLD, is_parallel_cos};
    use pcb_core::{
        Board, CopperGraphic, CopperGraphicShape, DiffPair, DiffPairGapRule, DiffPairId,
        DiffPairUncoupledRule, FilledPolygon, FilledZone, FilledZoneKind, LayerId, LayerSet,
        LengthRule, NetId, Nm, Point, Polygon, Rect, RoutingSolution, RuleSeverity, SkewRule,
        SkewScope, Track, Via,
    };

    use crate::{Severity, ViolationKind, check_drc};

    fn make_dp_board() -> (Board, NetId, NetId, NetId) {
        let mut b = Board::builder("dp_test", Rect::from_mm(0.0, 0.0, 40.0, 20.0));
        let n_p = b.add_net("DP_P");
        let n_n = b.add_net("DP_N");
        let n_other = b.add_net("OTHER");

        // Place pads far apart at ends so tracks connect cleanly.
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 10.0),
            Nm::from_mm(0.4),
            LayerId::TOP,
            Some(n_p),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(25.0, 10.0),
            Nm::from_mm(0.4),
            LayerId::TOP,
            Some(n_p),
        );
        b.add_smd_circle_pad(
            "N1",
            Point::mm(5.0, 10.4),
            Nm::from_mm(0.4),
            LayerId::TOP,
            Some(n_n),
        );
        b.add_smd_circle_pad(
            "N2",
            Point::mm(25.0, 10.4),
            Nm::from_mm(0.4),
            LayerId::TOP,
            Some(n_n),
        );
        b.add_smd_circle_pad(
            "O1",
            Point::mm(5.0, 15.0),
            Nm::from_mm(0.4),
            LayerId::TOP,
            Some(n_other),
        );
        b.add_smd_circle_pad(
            "O2",
            Point::mm(25.0, 15.0),
            Nm::from_mm(0.4),
            LayerId::TOP,
            Some(n_other),
        );

        let mut board = b.build();
        board.rules.trace_width = Nm::from_mm(0.2);
        board.rules.clearance = Nm::from_mm(0.25);
        board.rules.min_clearance = Some(Nm::from_mm(0.10));
        board.diff_pairs.push(DiffPair {
            id: DiffPairId(0),
            name: "DP".to_string(),
            pos: n_p,
            neg: n_n,
            trace_width: Nm::from_mm(0.2),
            coupled_gap: Nm::from_mm(0.2),
            via_gap: Nm::from_mm(0.25),
            intra_pair_clearance: Some(Nm::from_mm(0.15)),
            gap_rules: Vec::new(),
            uncoupled_rules: Vec::new(),
        });
        (board, n_p, n_n, n_other)
    }

    #[test]
    fn non_diff_pair_board_has_none_metrics() {
        let mut b = Board::builder("plain", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 5.0),
            Nm::from_mm(0.5),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(17.0, 5.0),
            Nm::from_mm(0.5),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        let sol = RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 5.0),
                end: Point::mm(17.0, 5.0),
                width: board.rules.trace_width,
            }],
            vias: vec![],
            zones: vec![],
        };
        let report = check_drc(&board, &sol);
        assert!(report.is_clean());
        assert_eq!(report.metrics.max_intra_pair_skew_mm, None);
        assert_eq!(report.metrics.min_diff_pair_coupling_pct, None);
        assert_eq!(report.metrics.max_group_skew_mm, None);
    }

    #[test]
    fn xt001_exempts_complementary_diff_pair_legs_but_measures_unrelated_nets() {
        let (mut board, n_p, n_n, n_other) = make_dp_board();
        // Keep standard clearance (0.25mm) so 0.20mm gap < 1.25 * 0.25mm = 0.3125mm WOULD trigger
        // XT-001 if complementary legs were not exempted.
        board.diff_pairs[0].intra_pair_clearance = None;
        // DP_P at y=10.0, DP_N at y=10.4 (gap=0.20mm < 1.25 * 0.25mm) over 20mm.
        // Without XT-001 exemption this would report 20.0mm close parallel run.
        let sol_dp_only = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(25.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.4),
                    end: Point::mm(25.0, 10.4),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let rep1 = check_drc(&board, &sol_dp_only);
        assert_eq!(rep1.metrics.close_parallel_run_mm, 0.0);

        // Add an unrelated net parallel to DP_N at y=10.88 (gap=0.28mm < 1.25 * 0.25mm = 0.3125mm)
        // over 10mm -> must be measured as 10.0mm!
        let mut sol_with_other = sol_dp_only;
        sol_with_other.tracks.push(Track {
            net: n_other,
            layer: LayerId::TOP,
            start: Point::mm(5.0, 10.88),
            end: Point::mm(15.0, 10.88),
            width: Nm::from_mm(0.2),
        });
        let rep2 = check_drc(&board, &sol_with_other);
        assert!(
            (rep2.metrics.close_parallel_run_mm - 10.0).abs() < 1e-6,
            "expected 10.0mm close parallel run against unrelated net, got {}",
            rep2.metrics.close_parallel_run_mm
        );
    }

    #[test]
    fn gap_rule_respects_500nm_epsilon_and_deterministic_sort() {
        let (mut board, n_p, n_n, _) = make_dp_board();
        board.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "dp_gap".to_string(),
            layers: LayerSet::All,
            min: Some(Nm::from_mm(0.200)),
            opt: Some(Nm::from_mm(0.250)),
            max: Some(Nm::from_mm(0.300)),
            severity: RuleSeverity::Error,
        });

        // Helper: track width 0.2mm, so center_dist = 0.2mm + gap.
        let run_gap = |gap_nm: i64| {
            let y_n = 10_000_000 + 200_000 + gap_nm;
            let sol = RoutingSolution {
                tracks: vec![
                    Track {
                        net: n_p,
                        layer: LayerId::TOP,
                        start: Point::mm(5.0, 10.0),
                        end: Point::mm(25.0, 10.0),
                        width: Nm::from_mm(0.2),
                    },
                    Track {
                        net: n_n,
                        layer: LayerId::TOP,
                        start: Point::nm(5_000_000, y_n),
                        end: Point::nm(25_000_000, y_n),
                        width: Nm::from_mm(0.2),
                    },
                ],
                vias: vec![],
                zones: vec![],
            };
            check_drc(&board, &sol)
        };

        // 0.1995 mm (exact min - 500 nm) -> passes!
        let r_min_exact = run_gap(199_500);
        assert!(
            !r_min_exact
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairGapOutOfRange { .. })),
            "exact min - 500nm should pass"
        );

        // 0.1996 mm (min - 400 nm) -> passes!
        let r_min_pass = run_gap(199_600);
        assert!(
            !r_min_pass
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairGapOutOfRange { .. })),
            "min - 400nm should pass: {:?}",
            r_min_pass.violations
        );

        // 0.1994 mm (min - 600 nm) -> fails!
        let r_min_fail = run_gap(199_400);
        assert!(r_min_fail.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::DiffPairGapOutOfRange {
                actual_gap_nm: 199_400,
                min_nm: Some(200_000),
                max_nm: Some(300_000),
                ..
            }
        )));

        // 0.3005 mm (exact max + 500 nm) -> passes!
        let r_max_exact = run_gap(300_500);
        assert!(
            !r_max_exact
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairGapOutOfRange { .. })),
            "exact max + 500nm should pass"
        );

        // 0.3004 mm (max + 400 nm) -> passes!
        let r_max_pass = run_gap(300_400);
        assert!(
            !r_max_pass
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairGapOutOfRange { .. })),
        );

        // 0.3006 mm (max + 600 nm) -> fails!
        let r_max_fail = run_gap(300_600);
        assert!(r_max_fail.violations.iter().any(|v| matches!(
            &v.kind,
            ViolationKind::DiffPairGapOutOfRange {
                actual_gap_nm: 300_600,
                ..
            }
        )));
    }

    #[test]
    fn combined_gap_and_uncoupled_rules_follow_clean_intended_semantics() {
        let (mut board, n_p, n_n, _) = make_dp_board();
        board.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "dp_combo".to_string(),
            layers: LayerSet::All,
            min: Some(Nm::from_mm(0.20)),
            opt: Some(Nm::from_mm(0.25)),
            max: Some(Nm::from_mm(0.30)),
            severity: RuleSeverity::Error,
        });
        board.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "dp_combo".to_string(),
                layers: LayerSet::All,
                max: Nm::from_mm(2.0),
                severity: RuleSeverity::Error,
            });

        // 18 mm coupled at gap 0.25 mm + 1.5 mm breakout at gap 0.60 mm (> max 0.30 mm).
        // Since uncoupled = 1.5 mm <= 2.0 mm, NEITHER gap nor uncoupled should fire!
        let sol_pass = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(23.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(23.0, 10.0),
                    end: Point::mm(24.5, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.45),
                    end: Point::mm(23.0, 10.45),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(23.0, 10.80),
                    end: Point::mm(24.5, 10.80),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_pass = check_drc(&board, &sol_pass);
        assert!(
            !r_pass.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::DiffPairGapOutOfRange { .. }
                    | ViolationKind::DiffPairUncoupledLength { .. }
            )),
            "combined gap+uncoupled within max should have 0 DP violations: {:?}",
            r_pass.violations
        );

        // Increase wide breakout to 3.0 mm (> max 2.0 mm):
        // Should fire DiffPairUncoupledLength ONLY (not DiffPairGapOutOfRange on gap > max).
        let mut sol_uncoupled_fail = sol_pass.clone();
        sol_uncoupled_fail.tracks[1].end = Point::mm(26.0, 10.0);
        sol_uncoupled_fail.tracks[3].end = Point::mm(26.0, 10.80);
        let r_fail = check_drc(&board, &sol_uncoupled_fail);
        assert!(
            r_fail.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::DiffPairUncoupledLength {
                    actual_uncoupled_nm: 3_000_000,
                    max_nm: 2_000_000,
                    ..
                }
            )),
            "expected DiffPairUncoupledLength=3.0mm: {:?}",
            r_fail.violations
        );
        assert!(
            !r_fail
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairGapOutOfRange { .. })),
            "gap > max should not fire DiffPairGapOutOfRange when uncoupled rule covers layer"
        );

        // Now add a too-tight segment (gap 0.16 mm < min 0.20 mm):
        // gap < min - 500nm MUST STILL fire DiffPairGapOutOfRange even with uncoupled rule!
        let mut sol_tight = sol_pass;
        sol_tight.tracks[2].start.y = Nm::from_mm(10.36);
        sol_tight.tracks[2].end.y = Nm::from_mm(10.36);
        let r_tight = check_drc(&board, &sol_tight);
        assert!(
            r_tight.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::DiffPairGapOutOfRange {
                    actual_gap_nm: 160_000,
                    ..
                }
            )),
            "gap < min must always fire DiffPairGapOutOfRange: {:?}",
            r_tight.violations
        );
    }

    #[test]
    fn line_of_sight_blocked_by_foreign_copper_prevents_coupling() {
        let (mut board, n_p, n_n, n_other) = make_dp_board();
        board.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "los_uncoupled".to_string(),
                layers: LayerSet::All,
                max: Nm::from_mm(1.0),
                severity: RuleSeverity::Error,
            });
        // Couple at gap 0.25mm? Wait, place a foreign track between DP_P (y=10.0) and DP_N (y=11.0).
        // With gap=0.80mm and coupled_gap=0.80mm, without foreign track they'd be 100% coupled.
        board.diff_pairs[0].coupled_gap = Nm::from_mm(0.80);
        let sol_clear = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(25.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 11.0),
                    end: Point::mm(25.0, 11.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_clear = check_drc(&board, &sol_clear);
        assert_eq!(r_clear.metrics.min_diff_pair_coupling_pct, Some(100.0));

        // 1. Foreign track running right between them at y=10.5 blocks line of sight -> 0% coupled.
        let mut sol_blocked_track = sol_clear.clone();
        sol_blocked_track.tracks.push(Track {
            net: n_other,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.5),
            end: Point::mm(15.0, 10.5),
            width: Nm::from_mm(0.2),
        });
        let r_blocked_track = check_drc(&board, &sol_blocked_track);
        assert_eq!(
            r_blocked_track.metrics.min_diff_pair_coupling_pct,
            Some(0.0)
        );
        assert!(
            r_blocked_track
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairUncoupledLength { .. }))
        );

        // 2. Foreign via at (15.0, 10.5) blocks line of sight.
        let mut sol_blocked_via = sol_clear.clone();
        sol_blocked_via.vias.push(Via::standard(
            n_other,
            Point::mm(15.0, 10.5),
            Nm::from_mm(0.4),
            Nm::from_mm(0.2),
            LayerId::TOP,
            LayerId::BOTTOM,
        ));
        let r_blocked_via = check_drc(&board, &sol_blocked_via);
        assert_eq!(r_blocked_via.metrics.min_diff_pair_coupling_pct, Some(0.0));

        // 3. Foreign filled zone in the corridor blocks line of sight.
        let mut sol_blocked_zone = sol_clear.clone();
        sol_blocked_zone.zones.push(FilledZone {
            net: n_other,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon {
                outer: Polygon::new(vec![
                    Point::mm(12.0, 10.35),
                    Point::mm(14.0, 10.35),
                    Point::mm(14.0, 10.65),
                    Point::mm(12.0, 10.65),
                ]),
                holes: vec![],
            }],
        });
        let r_blocked_zone = check_drc(&board, &sol_blocked_zone);
        assert_eq!(r_blocked_zone.metrics.min_diff_pair_coupling_pct, Some(0.0));

        // 4. Netless copper graphic in the corridor blocks line of sight.
        let mut board_cg = board.clone();
        board_cg.copper_graphics.push(CopperGraphic {
            layer: LayerId::TOP,
            shape: CopperGraphicShape::Segment {
                start: Point::mm(12.0, 10.5),
                end: Point::mm(14.0, 10.5),
                width: Nm::from_mm(0.2),
            },
        });
        let r_blocked_cg = check_drc(&board_cg, &sol_clear);
        assert_eq!(r_blocked_cg.metrics.min_diff_pair_coupling_pct, Some(0.0));
    }

    #[test]
    fn length_and_skew_rules_severity_mapping_tie_break_and_metrics() {
        let (mut board, n_p, n_n, n_other) = make_dp_board();
        // Length rule (Warning): min 22 mm on DP_P & DP_N.
        board.length_rules.push(LengthRule {
            name: "len_warn".to_string(),
            nets: vec![n_p, n_n],
            layers: LayerSet::All,
            min: Some(Nm::from_mm(22.0)),
            opt: None,
            max: Some(Nm::from_mm(30.0)),
            severity: RuleSeverity::Warning,
        });
        // Ignored length rule (should never fire).
        board.length_rules.push(LengthRule {
            name: "len_ignore".to_string(),
            nets: vec![n_other],
            layers: LayerSet::All,
            min: Some(Nm::from_mm(100.0)),
            opt: None,
            max: None,
            severity: RuleSeverity::Ignore,
        });
        // Intra-pair skew rule (Error): max 0.5 mm.
        board.skew_rules.push(SkewRule {
            name: "intra_err".to_string(),
            scope: SkewScope::IntraPair(DiffPairId(0)),
            layers: LayerSet::All,
            min: None,
            opt: None,
            max: Some(Nm::from_mm(0.5)),
            severity: RuleSeverity::Error,
        });
        // Group skew rule (Error): min 0.2 mm, max 1.5 mm across [n_p, n_n, n_other].
        board.skew_rules.push(SkewRule {
            name: "group_err".to_string(),
            scope: SkewScope::Group(vec![n_p, n_n, n_other]),
            layers: LayerSet::All,
            min: Some(Nm::from_mm(0.2)),
            opt: None,
            max: Some(Nm::from_mm(1.5)),
            severity: RuleSeverity::Error,
        });
        // Ignored group skew rule (must be excluded from max_group_skew_mm).
        board.skew_rules.push(SkewRule {
            name: "group_ignore".to_string(),
            scope: SkewScope::Group(vec![n_p, n_other]),
            layers: LayerSet::All,
            min: None,
            opt: None,
            max: Some(Nm::from_mm(0.01)),
            severity: RuleSeverity::Ignore,
        });

        // Lengths: n_p = 20.0 mm, n_n = 19.0 mm (skew 1.0 mm > 0.5 mm), n_other = 20.0 mm (ties n_p!).
        // Lowest NetId tie-break: n_p < n_other, so ref_net for group is n_p (20.0 mm).
        // n_other has skew 0.0 mm < min 0.2 mm (non-ref net!) -> SkewOutOfRange!
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(25.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.4),
                    end: Point::mm(24.0, 10.4),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_other,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 15.0),
                    end: Point::mm(25.0, 15.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };

        let report = check_drc(&board, &sol);
        // 2 Warning length violations (n_p and n_n), 0 for n_other (ignored).
        let len_viols: Vec<_> = report
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::LengthOutOfRange { .. }))
            .collect();
        assert_eq!(len_viols.len(), 2);
        assert!(len_viols.iter().all(|v| v.severity == Severity::Warning));
        assert!(report.metrics.drc_warnings >= 2);

        // Intra-pair skew violation on n_n (1.0 mm > 0.5 mm).
        assert!(report.violations.iter().any(|v| {
            v.severity == Severity::Error
                && matches!(
                    &v.kind,
                    ViolationKind::SkewOutOfRange {
                        net,
                        ref_net,
                        pair_id: Some(DiffPairId(0)),
                        actual_skew_nm: 1_000_000,
                        ..
                    } if *net == n_n && *ref_net == n_p
                )
        }));

        // Group skew min violation on n_other (0.0 mm < 0.2 mm, ref_net = n_p by lowest-NetId tie-break).
        assert!(report.violations.iter().any(|v| {
            v.severity == Severity::Error
                && matches!(
                    &v.kind,
                    ViolationKind::SkewOutOfRange {
                        net,
                        ref_net,
                        pair_id: None,
                        actual_skew_nm: 0,
                        min_nm: Some(200_000),
                        ..
                    } if *net == n_other && *ref_net == n_p
                )
        }));

        // Metrics: max_intra_pair_skew_mm = 1.0, max_group_skew_mm = 1.0, min_diff_pair_coupling_pct = 95.0 (19/20).
        assert_eq!(report.metrics.max_intra_pair_skew_mm, Some(1.0));
        assert_eq!(report.metrics.max_group_skew_mm, Some(1.0));
        assert!((report.metrics.min_diff_pair_coupling_pct.unwrap() - 95.0).abs() < 1e-6);
    }

    #[test]
    fn min_only_gap_rule_with_uncoupled_uses_target_upper_bound() {
        let (mut board, n_p, n_n, _) = make_dp_board();
        // coupled_gap = 0.20 mm -> tol = max(0.05, 0.05) = 0.05 mm -> upper = 0.2505 mm.
        board.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "min_only".to_string(),
            layers: LayerSet::All,
            min: Some(Nm::from_mm(0.15)),
            opt: None,
            max: None,
            severity: RuleSeverity::Error,
        });
        board.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "unc".to_string(),
                layers: LayerSet::All,
                max: Nm::from_mm(1.0),
                severity: RuleSeverity::Error,
            });

        // Gap = 0.35 mm (> 0.2505 mm target upper bound) over 20 mm -> uncoupled = 20 mm > 1 mm -> fails!
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(25.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.55),
                    end: Point::mm(25.0, 10.55),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let rep = check_drc(&board, &sol);
        assert!(rep.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::DiffPairUncoupledLength {
                actual_uncoupled_nm: 20_000_000,
                ..
            }
        )));
    }

    #[test]
    fn xt001_exempts_diff_pair_when_pos_id_exceeds_neg_id() {
        let mut b = Board::builder("dp_rev", Rect::from_mm(0.0, 0.0, 40.0, 20.0));
        let n_neg = b.add_net("DP_N"); // NetId(1)
        let n_pos = b.add_net("DP_P"); // NetId(2) -> pos > neg
        let mut board = b.build();
        board.rules.trace_width = Nm::from_mm(0.2);
        board.rules.clearance = Nm::from_mm(0.25);
        board.rules.min_clearance = Some(Nm::from_mm(0.10));
        board.diff_pairs.push(DiffPair {
            id: DiffPairId(0),
            name: "DP".into(),
            pos: n_pos,
            neg: n_neg,
            trace_width: Nm::from_mm(0.2),
            coupled_gap: Nm::from_mm(0.2),
            via_gap: Nm::from_mm(0.25),
            intra_pair_clearance: None,
            gap_rules: vec![],
            uncoupled_rules: vec![],
        });
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_pos,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(25.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_neg,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.4),
                    end: Point::mm(25.0, 10.4),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let rep = check_drc(&board, &sol);
        assert_eq!(rep.metrics.close_parallel_run_mm, 0.0);
    }

    #[test]
    fn diagonal_antiparallel_partial_overlap_and_nearest_partner_shadowing() {
        let (mut board, n_p, n_n, _) = make_dp_board();
        board.diff_pairs[0].coupled_gap = Nm::from_mm(0.40);
        // target_gap_tolerance_nm(0.40mm) = max(0.05, 0.25 * 0.40) = 0.10mm -> bounds [0.2995, 0.5005] mm.
        // 45-deg diagonal tracks: P from (5,5) to (15,15) (len = 10*sqrt(2) = 14.142136 mm).
        // N1 anti-parallel from (13.424264, 12.575736) to (7.424264, 6.575736):
        //   perpendicular offset = 0.60mm center-to-center -> gap = 0.40mm (within [0.2995, 0.5005]),
        //   overlap = 6*sqrt(2) = 8.485281 mm (60% of P).
        // N2 farther parallel from (15.707107, 14.292893) to (5.707107, 4.292893):
        //   perpendicular offset = 1.00mm -> gap = 0.80mm (outside coupled bounds).
        //   Over the middle 60%, N1 is closer and shadows N2!
        // Plus a perpendicular non-parallel N segment (should be ignored).
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 5.0),
                    end: Point::mm(15.0, 15.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(13.424264, 12.575736),
                    end: Point::mm(7.424264, 6.575736),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(15.707107, 14.292893),
                    end: Point::mm(5.707107, 4.292893),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 12.0),
                    end: Point::mm(12.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let rep = check_drc(&board, &sol);
        let pct = rep.metrics.min_diff_pair_coupling_pct.unwrap();
        // Coupled = 8.485281 mm; len_n = 8.485281 + 14.142136 + 2.828427 = 25.455844 mm -> 33.333%
        assert!(
            (pct - (100.0 / 3.0)).abs() < 0.2,
            "expected ~33.33% coupling on diagonal shadowed pair, got {pct}"
        );
    }

    #[test]
    fn target_only_bounds_exact_500nm_tolerance_and_gap_rule_filtering() {
        let (mut board, n_p, n_n, _) = make_dp_board();
        // coupled_gap = 0.40 mm -> tol = 0.10 mm -> target bounds [0.2995 mm, 0.5005 mm].
        board.diff_pairs[0].coupled_gap = Nm::from_mm(0.40);
        // Add an IGNORED gap rule and a BOTTOM-only gap rule (neither should override TOP!).
        board.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "ignored_gap".into(),
            layers: LayerSet::All,
            min: Some(Nm::from_mm(0.90)),
            opt: None,
            max: Some(Nm::from_mm(1.00)),
            severity: RuleSeverity::Ignore,
        });
        board.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "bottom_only".into(),
            layers: LayerSet::Single(LayerId::BOTTOM),
            min: Some(Nm::from_mm(0.90)),
            opt: None,
            max: Some(Nm::from_mm(1.00)),
            severity: RuleSeverity::Error,
        });
        // Add an IGNORED uncoupled rule and a BOTTOM-only uncoupled rule.
        board.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "ignored_unc".into(),
                layers: LayerSet::All,
                max: Nm::from_mm(0.01),
                severity: RuleSeverity::Ignore,
            });
        board.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "bottom_unc".into(),
                layers: LayerSet::Single(LayerId::BOTTOM),
                max: Nm::from_mm(0.01),
                severity: RuleSeverity::Error,
            });

        let eval_gap_pct = |b: &Board, gap_nm: i64| -> f64 {
            let y_n = 10_000_000 + 200_000 + gap_nm;
            let sol = RoutingSolution {
                tracks: vec![
                    Track {
                        net: n_p,
                        layer: LayerId::TOP,
                        start: Point::mm(5.0, 10.0),
                        end: Point::mm(25.0, 10.0),
                        width: Nm::from_mm(0.2),
                    },
                    Track {
                        net: n_n,
                        layer: LayerId::TOP,
                        start: Point::nm(5_000_000, y_n),
                        end: Point::nm(25_000_000, y_n),
                        width: Nm::from_mm(0.2),
                    },
                ],
                vias: vec![],
                zones: vec![],
            };
            check_drc(b, &sol)
                .metrics
                .min_diff_pair_coupling_pct
                .unwrap()
        };

        // Lower boundary: 299_500 nm -> 100%, 299_400 nm -> 0%.
        assert_eq!(eval_gap_pct(&board, 299_500), 100.0);
        assert_eq!(eval_gap_pct(&board, 299_400), 0.0);
        // Upper boundary: 500_500 nm -> 100%, 500_600 nm -> 0%.
        assert_eq!(eval_gap_pct(&board, 500_500), 100.0);
        assert_eq!(eval_gap_pct(&board, 500_600), 0.0);

        // Now add an active TOP gap rule [0.20, 0.30] -> bounds [199_500, 300_500] nm!
        board.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "top_active".into(),
            layers: LayerSet::Single(LayerId::TOP),
            min: Some(Nm::from_mm(0.20)),
            opt: None,
            max: Some(Nm::from_mm(0.30)),
            severity: RuleSeverity::Error,
        });
        assert_eq!(eval_gap_pct(&board, 199_500), 100.0);
        assert_eq!(eval_gap_pct(&board, 199_400), 0.0);
        assert_eq!(eval_gap_pct(&board, 300_500), 100.0);
        assert_eq!(eval_gap_pct(&board, 300_600), 0.0);
    }

    #[test]
    fn line_of_sight_pad_polygon_graphic_and_same_pair_non_blockers() {
        let (mut board, n_p, n_n, n_other) = make_dp_board();
        board.diff_pairs[0].coupled_gap = Nm::from_mm(0.80);
        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(25.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 11.0),
                    end: Point::mm(25.0, 11.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };

        // 1. Same-pair via and same-pair zone inside corridor do NOT block line-of-sight.
        let mut sol_same_pair = sol.clone();
        sol_same_pair.vias.push(Via::standard(
            n_p,
            Point::mm(12.0, 10.5),
            Nm::from_mm(0.4),
            Nm::from_mm(0.2),
            LayerId::TOP,
            LayerId::BOTTOM,
        ));
        sol_same_pair.zones.push(FilledZone {
            net: n_n,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon {
                outer: Polygon::new(vec![
                    Point::mm(16.0, 10.3),
                    Point::mm(18.0, 10.3),
                    Point::mm(18.0, 10.7),
                    Point::mm(16.0, 10.7),
                ]),
                holes: vec![],
            }],
        });
        // Also a foreign via that does NOT span TOP (only BOTTOM..BOTTOM) does NOT block!
        sol_same_pair.vias.push(Via::standard(
            n_other,
            Point::mm(20.0, 10.5),
            Nm::from_mm(0.4),
            Nm::from_mm(0.2),
            LayerId::BOTTOM,
            LayerId::BOTTOM,
        ));
        assert_eq!(
            check_drc(&board, &sol_same_pair)
                .metrics
                .min_diff_pair_coupling_pct,
            Some(100.0)
        );

        // 2. Foreign SMD pad on BOTTOM at (15, 10.5) does NOT block TOP; on TOP DOES block!
        let mut b_pad_bot = board.clone();
        let mut fpad = b_pad_bot.pads.last().unwrap().clone();
        fpad.id = pcb_core::PadId(99);
        fpad.name = "FBOT".into();
        fpad.position = Point::mm(15.0, 10.5);
        fpad.layers = LayerSet::Single(LayerId::BOTTOM);
        fpad.net = Some(n_other);
        b_pad_bot.pads.push(fpad);
        assert_eq!(
            check_drc(&b_pad_bot, &sol)
                .metrics
                .min_diff_pair_coupling_pct,
            Some(100.0)
        );

        let mut b_pad_top = b_pad_bot;
        b_pad_top.pads.last_mut().unwrap().layers = LayerSet::Single(LayerId::TOP);
        assert_eq!(
            check_drc(&b_pad_top, &sol)
                .metrics
                .min_diff_pair_coupling_pct,
            Some(0.0)
        );

        // 3. Polygon copper graphic inside corridor blocks; outside corridor does NOT block.
        let mut b_cg_out = board.clone();
        b_cg_out.copper_graphics.push(CopperGraphic {
            layer: LayerId::TOP,
            shape: CopperGraphicShape::Polygon(Polygon::new(vec![
                Point::mm(12.0, 14.0),
                Point::mm(14.0, 14.0),
                Point::mm(14.0, 15.0),
                Point::mm(12.0, 15.0),
            ])),
        });
        assert_eq!(
            check_drc(&b_cg_out, &sol)
                .metrics
                .min_diff_pair_coupling_pct,
            Some(100.0)
        );

        let mut b_cg_in = board;
        b_cg_in.copper_graphics.push(CopperGraphic {
            layer: LayerId::TOP,
            shape: CopperGraphicShape::Polygon(Polygon::new(vec![
                Point::mm(12.0, 10.3),
                Point::mm(14.0, 10.3),
                Point::mm(14.0, 10.7),
                Point::mm(12.0, 10.7),
            ])),
        });
        assert_eq!(
            check_drc(&b_cg_in, &sol).metrics.min_diff_pair_coupling_pct,
            Some(0.0)
        );
    }

    #[test]
    fn boundary_guards_unrouted_skips_locations_and_multilayer_uncoupled() {
        let (mut board, n_p, n_n, n_other) = make_dp_board();
        board.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "unc_exact".into(),
                layers: LayerSet::All,
                max: Nm::from_mm(5.0),
                severity: RuleSeverity::Error,
            });
        board.length_rules.push(LengthRule {
            name: "len_exact".into(),
            nets: vec![n_p, n_n, n_other],
            layers: LayerSet::Single(LayerId::TOP),
            min: Some(Nm::from_mm(10.0)),
            opt: None,
            max: Some(Nm::from_mm(20.0)),
            severity: RuleSeverity::Error,
        });
        board.skew_rules.push(SkewRule {
            name: "intra_exact".into(),
            scope: SkewScope::IntraPair(DiffPairId(0)),
            layers: LayerSet::All,
            min: Some(Nm::from_mm(1.0)),
            opt: None,
            max: Some(Nm::from_mm(5.0)),
            severity: RuleSeverity::Error,
        });
        board.skew_rules.push(SkewRule {
            name: "grp_exact".into(),
            scope: SkewScope::Group(vec![n_p, n_n, n_other]),
            layers: LayerSet::Single(LayerId::TOP),
            min: Some(Nm::from_mm(1.0)),
            opt: None,
            max: Some(Nm::from_mm(5.0)),
            severity: RuleSeverity::Error,
        });

        // 1. Only n_p routed (n_n has 0 tracks, n_other has 0 tracks):
        //    - Uncoupled rule skipped, IntraPair skew skipped, Group skew skipped (<2 routed nets),
        //    - Metrics for diff pair & group are None!
        //    - Length rule checked for n_p (exact min 10.0mm -> pass!) and skipped for n_n/n_other.
        let sol_single = RoutingSolution {
            tracks: vec![Track {
                net: n_p,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 10.0),
                end: Point::mm(15.0, 10.0),
                width: Nm::from_mm(0.2),
            }],
            vias: vec![],
            zones: vec![],
        };
        let r_single = check_drc(&board, &sol_single);
        assert_eq!(r_single.metrics.max_intra_pair_skew_mm, None);
        assert_eq!(r_single.metrics.min_diff_pair_coupling_pct, None);
        assert_eq!(r_single.metrics.max_group_skew_mm, None);
        assert!(!r_single.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::DiffPairUncoupledLength { .. }
                | ViolationKind::LengthOutOfRange { .. }
                | ViolationKind::SkewOutOfRange { .. }
        )));

        // 2. Exact boundaries:
        //    n_p: 15.0 mm on TOP + 5.0 mm on BOTTOM = 20.0 mm total (TOP = 15.0 mm)
        //    n_n: 10.0 mm on TOP + 5.0 mm on BOTTOM = 15.0 mm total (TOP = 10.0 mm), coupled on TOP for 10.0 mm & BOTTOM for 5.0 mm
        //    -> uncoupled = 20.0 - 15.0 = 5.0 mm == max 5.0 mm (within 1 nm guard -> PASS!)
        //    -> intra skew = 20.0 - 15.0 = 5.0 mm == max 5.0 mm (PASS!)
        //    -> group skew on TOP: n_p=15.0, n_n=10.0 (skew=5.0 == max -> PASS!), n_other=14.0 (skew=1.0 == min -> PASS!)
        let sol_exact = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(20.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_p,
                    layer: LayerId::BOTTOM,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(10.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.4),
                    end: Point::mm(15.0, 10.4),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::BOTTOM,
                    start: Point::mm(5.0, 10.4),
                    end: Point::mm(10.0, 10.4),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_other,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 15.0),
                    end: Point::mm(19.0, 15.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_exact = check_drc(&board, &sol_exact);
        assert!(
            !r_exact.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::DiffPairUncoupledLength { .. }
                    | ViolationKind::LengthOutOfRange { .. }
                    | ViolationKind::SkewOutOfRange { .. }
            )),
            "exact boundaries must pass: {:?}",
            r_exact.violations
        );

        // 3. Push n_p on TOP by +2 nm (uncoupled = 5_000_002 nm > 5_000_000 + 1 nm -> FAIL!)
        //    and push n_other on TOP to 20.001 mm (> max 20.0 mm -> LengthOutOfRange FAIL!)
        //    Verify net_name and location are populated accurately!
        let mut sol_over = sol_exact;
        sol_over.tracks[0].end = Point::nm(20_000_002, 10_000_000);
        sol_over.tracks[4].end = Point::nm(25_001_000, 15_000_000);
        let r_over = check_drc(&board, &sol_over);

        let unc_v = r_over
            .violations
            .iter()
            .find(|v| matches!(v.kind, ViolationKind::DiffPairUncoupledLength { .. }))
            .expect("uncoupled 5_000_002 nm must fail");
        assert_eq!(unc_v.location, Point::nm(12_500_001, 10_000_000));

        let len_v = r_over
            .violations
            .iter()
            .find(|v| matches!(&v.kind, ViolationKind::LengthOutOfRange { net_name, .. } if net_name == "OTHER"))
            .expect("OTHER length > 20mm must fail with net_name='OTHER'");
        assert_eq!(len_v.location, Point::nm(15_000_500, 15_000_000));
    }

    #[test]
    fn final_mutant_killing_boundaries_and_projection_precision() {
        let (mut board, n_p, n_n, n_other) = make_dp_board();

        // 1. Exact uncoupled +1 nm guard passes, +2 nm fails; also test len_n > len_p,
        //    only-n_n routed skip, exact LengthRule max pass, and 2-net SkewScope::Group violation.
        board.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "unc_1nm".into(),
                layers: LayerSet::All,
                max: Nm::from_mm(5.0),
                severity: RuleSeverity::Error,
            });
        board.length_rules.push(LengthRule {
            name: "len_max".into(),
            nets: vec![n_other],
            layers: LayerSet::All,
            min: None,
            opt: None,
            max: Some(Nm::from_mm(20.0)),
            severity: RuleSeverity::Error,
        });
        board.skew_rules.push(SkewRule {
            name: "grp_two".into(),
            scope: SkewScope::Group(vec![n_p, n_other]),
            layers: LayerSet::All,
            min: None,
            opt: None,
            max: Some(Nm::from_mm(1.0)),
            severity: RuleSeverity::Error,
        });

        // Only n_n routed (n_p has 0 tracks) -> uncoupled skipped, metrics None.
        let sol_only_n = RoutingSolution {
            tracks: vec![Track {
                net: n_n,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 10.4),
                end: Point::mm(20.0, 10.4),
                width: Nm::from_mm(0.2),
            }],
            vias: vec![],
            zones: vec![],
        };
        let r_only_n = check_drc(&board, &sol_only_n);
        assert_eq!(r_only_n.metrics.max_intra_pair_skew_mm, None);
        assert!(
            !r_only_n
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairUncoupledLength { .. }))
        );

        // len_n (15_000_001 nm) > len_p (10_000_000 nm): uncoupled = 5_000_001 nm == max + 1 nm -> PASS!
        // n_other = exact 20_000_000 nm == max -> LengthRule PASS!
        // grp_two has exactly 2 routed nets (n_p=10mm, n_other=20mm, skew=10mm > 1mm) -> SkewOutOfRange!
        let sol_n_longer = RoutingSolution {
            tracks: vec![
                Track {
                    net: n_p,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_n,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.4),
                    end: Point::nm(20_000_001, 10_400_000),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n_other,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 15.0),
                    end: Point::mm(25.0, 15.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_n_longer = check_drc(&board, &sol_n_longer);
        assert!(
            !r_n_longer.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::DiffPairUncoupledLength { .. }
                    | ViolationKind::LengthOutOfRange { .. }
            )),
            "exact max+1nm uncoupled and exact max length must pass: {:?}",
            r_n_longer.violations
        );
        assert!(r_n_longer.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::SkewOutOfRange {
                pair_id: None,
                actual_skew_nm: 10_000_000,
                ..
            }
        )));

        // Push n_n by +1 nm to 15_000_002 nm -> uncoupled = 5_000_002 nm -> FAIL!
        let mut sol_n_fail = sol_n_longer;
        sol_n_fail.tracks[1].end = Point::nm(20_000_002, 10_400_000);
        let r_n_fail = check_drc(&board, &sol_n_fail);
        assert!(r_n_fail.violations.iter().any(|v| matches!(
            v.kind,
            ViolationKind::DiffPairUncoupledLength {
                actual_uncoupled_nm: 5_000_002,
                ..
            }
        )));

        // 2. Ignored uncoupled rule on TOP does NOT suppress DiffPairGapOutOfRange on gap > max.
        let (mut b_ign, p2, n2, _) = make_dp_board();
        b_ign.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "g_max".into(),
            layers: LayerSet::Single(LayerId::TOP),
            min: Some(Nm::from_mm(0.15)),
            opt: None,
            max: Some(Nm::from_mm(0.25)),
            severity: RuleSeverity::Error,
        });
        b_ign.diff_pairs[0]
            .uncoupled_rules
            .push(DiffPairUncoupledRule {
                name: "u_ign".into(),
                layers: LayerSet::Single(LayerId::TOP),
                max: Nm::from_mm(10.0),
                severity: RuleSeverity::Ignore,
            });
        let sol_wide = RoutingSolution {
            tracks: vec![
                Track {
                    net: p2,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: n2,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.6),
                    end: Point::mm(15.0, 10.6),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_ign = check_drc(&b_ign, &sol_wide);
        assert!(
            r_ign
                .violations
                .iter()
                .any(|v| matches!(v.kind, ViolationKind::DiffPairGapOutOfRange { .. }))
        );

        // 3. Diagonal sb0/sb1 projection precision, foreign pad outside diagonal corridor (bbox
        //    overlaps corridor_bb without touching corridor polygon), 3-deg non-parallel rejection,
        //    exact 0.999 cosine boundary, <= 1_000 nm overlap at end of P, and disjoint N shadowing.
        assert!(is_parallel_cos((1.0, 0.0), (PARALLEL_COS_THRESHOLD, 0.0)));
        assert!(!is_parallel_cos((1.0, 0.0), (0.9989, 0.0)));

        let (mut b_diag, pd, nd, od) = make_dp_board();
        b_diag.diff_pairs[0].coupled_gap = Nm::from_mm(0.40);
        b_diag.diff_pairs[0].gap_rules.push(DiffPairGapRule {
            name: "diag_gap".into(),
            layers: LayerSet::Single(LayerId::TOP),
            min: Some(Nm::from_mm(0.20)),
            opt: None,
            max: Some(Nm::from_mm(0.30)),
            severity: RuleSeverity::Error,
        });
        // Add a foreign pad on TOP at (14.0, 10.5): INSIDE the AABB [10..15]x[9.5..15] of the
        // diagonal corridor, but far outside the thin diagonal corridor polygon itself!
        let mut fpad = b_diag.pads.last().unwrap().clone();
        fpad.id = pcb_core::PadId(101);
        fpad.name = "DIAG_OUT".into();
        fpad.position = Point::mm(14.0, 10.5);
        fpad.layers = LayerSet::Single(LayerId::TOP);
        fpad.net = Some(od);
        b_diag.pads.push(fpad);

        // P: diagonal (10,10)->(15,15).
        // N: diagonal (8.5, 7.5)->(19.5, 18.5) so BOTH sb0 > 0 and sb1 < len_n are strictly interior!
        //    Gap ~ 0.507 mm > 0.30mm -> DiffPairGapOutOfRange at ~(12.75, 12.25) mm.
        // Plus a 500 nm overlap at the END of P (lo > 0, hi - lo <= 1_000 nm, hi + lo > 1_000 nm)
        // -> must be skipped!
        // Plus a 3-deg tilted N segment -> must be skipped!
        // Plus a foreign track outside the [10,15] overlap corridor -> must NOT block!
        let sol_diag = RoutingSolution {
            tracks: vec![
                Track {
                    net: pd,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(15.0, 15.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::mm(8.5, 7.5),
                    end: Point::mm(19.5, 18.5),
                    width: Nm::from_mm(0.2),
                },
                // 3-deg tilted relative to 45-deg (48 deg: cos(3 deg) = 0.9986 < 0.999)
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 9.0),
                    end: Point::mm(16.691, 16.431),
                    width: Nm::from_mm(0.2),
                },
                // 500 nm overlap at END of P (lo > 0, hi - lo = 500 <= 1_000, hi + lo > 1_000)
                // placed at tighter gap (0.15mm < N1's 0.507mm) so if `-` -> `+` it beats N1!
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::nm(15_247_130, 14_752_163),
                    end: Point::mm(18.247, 17.752),
                    width: Nm::from_mm(0.2),
                },
                // Foreign track outside the [10,15] overlap corridor (near N's upper extension)
                Track {
                    net: od,
                    layer: LayerId::TOP,
                    start: Point::mm(16.0, 16.0),
                    end: Point::mm(18.0, 18.0),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_diag = check_drc(&b_diag, &sol_diag);
        let gap_v: Vec<_> = r_diag
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::DiffPairGapOutOfRange { .. }))
            .collect();
        assert_eq!(
            gap_v.len(),
            1,
            "expected exactly 1 diagonal gap violation (tilted & 500nm-overlap ignored, outside pad/track non-blocking): {gap_v:?}"
        );
        assert!(
            (gap_v[0].location.x.0 - 12_750_000).abs() < 5_000
                && (gap_v[0].location.y.0 - 12_250_000).abs() < 5_000,
            "unexpected diagonal gap location: {:?}",
            gap_v[0].location
        );

        // 4. Two disjoint N segments along one P track (remove DIAG_OUT pad so horizontal corridor is clear):
        b_diag.pads.pop();
        //    N1 on [5, 9] at gap 0.25mm (in-range), N2 on [11, 15] at gap 0.60mm (out-of-range).
        //    Kills `c.lo <= sub_mid && sub_mid <= c.hi` (`&&` -> `||`) because with `||`, N1 would
        //    falsely shadow N2 on [11, 15] and suppress DiffPairGapOutOfRange!
        //    Also test coupling pct when N2 is at gap 0.25mm on [11, 15] (sub_lo=6mm, sub_hi=10mm):
        //    coupled = 4 + 4 = 8mm out of 10mm (80%), killing `sub_hi - sub_lo` -> `sub_hi + sub_lo`!
        let sol_disjoint_gap = RoutingSolution {
            tracks: vec![
                Track {
                    net: pd,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.45),
                    end: Point::mm(9.0, 10.45),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::mm(11.0, 10.80),
                    end: Point::mm(15.0, 10.80),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_disj = check_drc(&b_diag, &sol_disjoint_gap);
        assert!(
            r_disj.violations.iter().any(|v| matches!(
                v.kind,
                ViolationKind::DiffPairGapOutOfRange {
                    actual_gap_nm: 600_000,
                    ..
                }
            )),
            "disjoint wide segment N2 must not be shadowed by N1"
        );
        // Coupling with only N1 in-range: 4mm / 10mm = 40.0%.
        assert!(
            (r_disj.metrics.min_diff_pair_coupling_pct.unwrap() - 40.0).abs() < 1e-6,
            "expected 40.0% coupling on disjoint pair, got {:?}",
            r_disj.metrics.min_diff_pair_coupling_pct
        );

        // Move N2 to in-range (gap 0.25mm) on [11, 15] -> 4mm + 4mm = 8mm / 10mm = 80.0%.
        // Wait: to kill `sub_hi - sub_lo` -> `sub_hi + sub_lo` when `coupled_p.min(coupled_n)` is used,
        // make N2 longer than P (or add a second segment) so `coupled_n` does not clamp to 8mm,
        // OR simply have N1 on [11, 15] (sub_lo=6, sub_hi=10 on P; sub_lo=0, sub_hi=4 on N1) ->
        // on P: sub_hi - sub_lo = 4, sub_hi + sub_lo = 16; on N1: sub_hi - sub_lo = 4, sub_hi + sub_lo = 4!
        // With N on [10, 15] and P on [11, 15] (both have sub_lo > 0 when N starts at 10 and P starts at 5,
        // and N ends at 20 -> on P: [6, 10] => sub_hi+sub_lo=16, on N: [1, 5] => sub_hi+sub_lo=6 > 4!).
        let sol_sub_hi_plus = RoutingSolution {
            tracks: vec![
                Track {
                    net: pd,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 10.45),
                    end: Point::mm(20.0, 10.45),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_sub = check_drc(&b_diag, &sol_sub_hi_plus);
        // Overlap is [10, 15] = 5mm out of max(10, 10) = 10mm -> 50.0% (if sub_hi + sub_lo, min(15, 5)...
        // wait: on N, [0, 5] has sub_lo=0! Shift N to [10, 15] and add a second P? No:
        // P=[5,15], N=[10,20] -> on P overlap is [5,10], on N overlap is [0,5].
        // To have sub_lo > 0 on BOTH P and N, make N=[11,15] and P=[5,15]? No, N has sub_lo=0.
        // How can BOTH P and N have sub_lo > 0? Easy: P=[5, 15] (len 10) and N=[20, 10] (anti-parallel, len 10)!
        // Then on P: overlap is [5, 10] (sub_lo=5 > 0, sub_hi=10), AND on N: overlap is [5, 10] (sub_lo=5 > 0, sub_hi=10)!
        let _ = r_sub;
        let sol_both_sub_lo = RoutingSolution {
            tracks: vec![
                Track {
                    net: pd,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::mm(20.0, 10.45),
                    end: Point::mm(10.0, 10.45),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_both = check_drc(&b_diag, &sol_both_sub_lo);
        assert!(
            (r_both.metrics.min_diff_pair_coupling_pct.unwrap() - 50.0).abs() < 1e-6,
            "expected 50.0% coupling on anti-parallel partial overlap, got {:?}",
            r_both.metrics.min_diff_pair_coupling_pct
        );

        // Also verify diagonal t0 strictly interior (kills `t0` `* ux` -> `/ ux`).
        let sol_diag_t0 = RoutingSolution {
            tracks: vec![
                Track {
                    net: pd,
                    layer: LayerId::TOP,
                    start: Point::mm(5.0, 5.0),
                    end: Point::mm(15.0, 15.0),
                    width: Nm::from_mm(0.2),
                },
                Track {
                    net: nd,
                    layer: LayerId::TOP,
                    start: Point::mm(7.3, 6.7),
                    end: Point::mm(15.3, 14.7),
                    width: Nm::from_mm(0.2),
                },
            ],
            vias: vec![],
            zones: vec![],
        };
        let r_diag_t0 = check_drc(&b_diag, &sol_diag_t0);
        // Overlap = 8*sqrt(2) / (10*sqrt(2)) = 80.0% (gap = 0.3*sqrt(2) - 0.2 = 0.224mm in [0.20, 0.30]).
        assert!(
            (r_diag_t0.metrics.min_diff_pair_coupling_pct.unwrap() - 80.0).abs() < 0.2,
            "expected 80.0% coupling on diagonal interior t0, got {:?}",
            r_diag_t0.metrics.min_diff_pair_coupling_pct
        );
    }
}
