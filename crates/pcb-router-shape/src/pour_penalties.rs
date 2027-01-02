//! Continuous ADR-0011 pour-aware signal routing penalties for `pcb-router-shape`
//! (ADR-0015 / #171, #186).
//!
//! Provides two independently toggleable, zero-grid continuous penalties:
//! 1. **Pour-crossing penalty** (`pour_cross_cost_factor`, default `0.40`): exact 1D parametric
//!    interval clipping (`t in [0, 1]`) of candidate track segments against AABB-overlapping
//!    **Zone Outlines** on `Signal`/`Mixed` layers sorted in `(Reverse(priority), zone_index)`
//!    order, using `pcb_core::penalized_pour_zone_flags` (ADR-0011 three-case reference-layer
//!    selection).
//! 2. **Anti-Pad web-preservation penalty** (`antipad_web_cost`, default `0.375 mm` per
//!    offending neighbor, capped at `2x = 0.75 mm`): scoped strictly to `LayerRole::Power`
//!    layers with **Zone Outlines**, evaluated per candidate **Through-Via** on the winning
//!    `Power`-layer zone at `via.position` via local `StaticIndex` + `CoarseBinGrid` queries
//!    using exact `pcb_core::distance` against foreign **THT**/**NPTH** pads, locked vias, and
//!    dynamic vias.
//!
//! Both mechanisms allocate `0` bytes and incur zero query overhead when disabled (`0`) or
//! when the board has no applicable zones.

use std::cmp::Reverse;
use std::mem::size_of;
use std::ops::ControlFlow;

use pcb_core::distance::{point_to_pad_distance_nm, point_to_polygon_distance_nm};
use pcb_core::spatial::IndexedPolygon;
use pcb_core::{
    Board, LayerRole, NetId, Nm, PadConnection, Point, PourZonePenaltyKind, Rect, Segment,
    pour_zone_penalty_kinds,
};

use crate::spatial::{CoarseBinGrid, DynViaId, DynamicSpatialIndex, StaticIndex};

/// Default fractional length surcharge for foreign-net segments crossing a Case-2 partial-layer
/// penalized **Zone Outline** (`0.40` = `+40%`, matching ADR-0011 / #171).
pub const DEFAULT_POUR_CROSS_COST_FACTOR: f64 = 0.40;

/// Default fractional length surcharge for foreign-net segments crossing a Case-3 all-layer
/// dual-pour **Reference Plane** **Zone Outline** (`0.22` = `+22%`, ADR-0011 / #417).
pub const DEFAULT_CASE3_POUR_CROSS_COST_FACTOR: f64 = 0.22;

/// Default **Anti-Pad** web-preservation penalty per offending neighbor on `LayerRole::Power`
/// layers (`0.375 mm` = `375_000 nm`, capped at `2x = 0.75 mm`, matching ADR-0011 / #171).
pub const DEFAULT_ANTIPAD_WEB_COST_NM: i64 = 375_000;

/// Tolerance for deduplicating parametric intersection splits along `t in [0, 1]`.
const PARAM_EPS: f64 = 1e-9;

/// Reusable scratch buffers for allocation-free continuous pour-crossing evaluation.
///
/// Reusing a single `PourCrossScratch` across [`PourPenalties::pour_cross_penalty_nm_with_scratch`]
/// calls eliminates per-segment `Vec` allocations for claimed intervals, parametric split points,
/// and polygon-clipped segment intervals.
#[derive(Clone, Debug, Default)]
pub struct PourCrossScratch {
    claimed: Vec<(f64, f64)>,
    ts: Vec<f64>,
    seg_intervals: Vec<(f64, f64)>,
}

impl PourCrossScratch {
    /// Create an empty reusable scratch buffer (allocates `0` bytes until first use).
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }
}

struct PourCrossZone<'a> {
    net: NetId,
    /// Per-zone fractional length surcharge (`0.0` if unpenalized).
    cost_factor: f64,
    bbox: Rect,
    poly: IndexedPolygon<'a>,
}

struct PowerZoneEntry<'a> {
    zone_index: usize,
    net: NetId,
    clearance: Nm,
    min_thickness: Nm,
    pad_connection: PadConnection,
    poly: IndexedPolygon<'a>,
}

struct PowerPlaneZones<'a> {
    layer_idx: u8,
    zones: Vec<PowerZoneEntry<'a>>,
    max_zone_clearance_nm: i64,
    max_min_thickness_nm: i64,
}

/// Precomputed continuous ADR-0011 pour-aware penalty evaluator.
///
/// Allocates `0` bytes when both penalties are disabled or when no board zones qualify.
pub struct PourPenalties<'a> {
    /// Per-layer zone lists (indexed by stackup layer index) sorted in
    /// `(Reverse(priority), zone_index)` order. Empty when pour-crossing penalty is inactive.
    cross_layers: Vec<Vec<PourCrossZone<'a>>>,
    antipad_web_cost_nm: u64,
    /// `Power`-layer zone lists sorted in `(Reverse(priority), zone_index)` order.
    /// Empty when antipad-web penalty is inactive.
    power_planes: Vec<PowerPlaneZones<'a>>,
    /// Upper bound on outer copper radius of any drilled pad on the board (for sound AABB query).
    max_drilled_pad_radius_nm: i64,
    /// Upper bound on outer radius of any locked via on the board (for sound AABB query).
    max_locked_via_radius_nm: i64,
}

fn sanitize_pour_factor(factor: f64) -> f64 {
    if factor.is_finite() {
        factor.max(0.0)
    } else {
        0.0
    }
}

impl<'a> PourPenalties<'a> {
    /// Build a continuous ADR-0011 penalty evaluator for `board` and `static_idx`, applying the
    /// same `pour_cross_cost_factor` to both Case-2 and Case-3 penalized **Zone Outlines**.
    #[cfg(test)]
    pub fn new(
        board: &'a Board,
        static_idx: &StaticIndex<'a>,
        pour_cross_cost_factor: f64,
        antipad_web_cost: Nm,
    ) -> Self {
        Self::with_case3_factor(
            board,
            static_idx,
            pour_cross_cost_factor,
            pour_cross_cost_factor,
            antipad_web_cost,
        )
    }

    /// Build a continuous ADR-0011 penalty evaluator for `board` and `static_idx` with distinct
    /// Case-2 partial-layer (`pour_cross_cost_factor`) and Case-3 all-layer dual-pour
    /// (`case3_pour_cross_cost_factor`) surcharges.
    ///
    /// Pass `<= 0.0` for either factor to disable that tier and `antipad_web_cost <= Nm(0)` to
    /// disable **Anti-Pad** web penalties.
    pub fn with_case3_factor(
        board: &'a Board,
        static_idx: &StaticIndex<'a>,
        pour_cross_cost_factor: f64,
        case3_pour_cross_cost_factor: f64,
        antipad_web_cost: Nm,
    ) -> Self {
        let case2_factor = sanitize_pour_factor(pour_cross_cost_factor);
        let case3_factor = sanitize_pour_factor(case3_pour_cross_cost_factor);
        let antipad_cost_nm = antipad_web_cost.0.max(0) as u64;

        // 1. Pour-crossing zones on Signal / Mixed layers.
        let mut cross_layers: Vec<Vec<PourCrossZone<'a>>> = Vec::new();
        if case2_factor != 0.0 || case3_factor != 0.0 {
            let kinds = pour_zone_penalty_kinds(board);
            let zone_factors: Vec<f64> = kinds
                .iter()
                .map(|&kind| match kind {
                    PourZonePenaltyKind::None => 0.0,
                    PourZonePenaltyKind::PartialLayer => case2_factor,
                    PourZonePenaltyKind::AllLayerReference => case3_factor,
                })
                .collect();
            if zone_factors.iter().any(|&f| f != 0.0) {
                cross_layers = (0..board.layers.len()).map(|_| Vec::new()).collect();
                for (li, layer) in board.layers.iter().enumerate() {
                    if !matches!(layer.role, LayerRole::Signal | LayerRole::Mixed) {
                        continue;
                    }
                    let mut layer_zone_indices: Vec<usize> = board
                        .zones
                        .iter()
                        .enumerate()
                        .filter(|(_, z)| z.layer == layer.id)
                        .map(|(zi, _)| zi)
                        .collect();
                    if !layer_zone_indices.iter().any(|&zi| zone_factors[zi] != 0.0) {
                        continue;
                    }
                    layer_zone_indices
                        .sort_unstable_by_key(|&zi| (Reverse(board.zones[zi].priority), zi));
                    // Drop trailing unpenalized zones that cannot shadow any lower-priority
                    // penalized zone.
                    while let Some(&last_zi) = layer_zone_indices.last() {
                        if zone_factors[last_zi] == 0.0 {
                            layer_zone_indices.pop();
                        } else {
                            break;
                        }
                    }
                    let mut entries = Vec::with_capacity(layer_zone_indices.len());
                    for zi in layer_zone_indices {
                        let zone = &board.zones[zi];
                        let Some(bbox) = zone.outline.bbox() else {
                            continue;
                        };
                        entries.push(PourCrossZone {
                            net: zone.net,
                            cost_factor: zone_factors[zi],
                            bbox,
                            poly: IndexedPolygon::new(&zone.outline),
                        });
                    }
                    cross_layers[li] = entries;
                }
                if cross_layers.iter().all(Vec::is_empty) {
                    cross_layers.clear();
                }
            }
        }

        // 2. Power-layer zones for Anti-Pad web preservation.
        let mut power_planes: Vec<PowerPlaneZones<'a>> = Vec::new();
        let mut max_drilled_pad_radius_nm = 0i64;
        let mut max_locked_via_radius_nm = 0i64;
        if antipad_cost_nm > 0 {
            for (li, layer) in board.layers.iter().enumerate() {
                if layer.role != LayerRole::Power {
                    continue;
                }
                let mut layer_zone_indices: Vec<usize> = board
                    .zones
                    .iter()
                    .enumerate()
                    .filter(|(_, z)| z.layer == layer.id)
                    .map(|(zi, _)| zi)
                    .collect();
                if layer_zone_indices.is_empty() {
                    continue;
                }
                layer_zone_indices
                    .sort_unstable_by_key(|&zi| (Reverse(board.zones[zi].priority), zi));

                let mut zones = Vec::with_capacity(layer_zone_indices.len());
                let mut max_zone_clearance_nm = 0i64;
                let mut max_min_thickness_nm = 0i64;
                for zi in layer_zone_indices {
                    let zone = &board.zones[zi];
                    if zone.outline.bbox().is_none() {
                        continue;
                    }
                    max_zone_clearance_nm = max_zone_clearance_nm.max(zone.clearance.0);
                    max_min_thickness_nm = max_min_thickness_nm.max(zone.min_thickness.0);
                    zones.push(PowerZoneEntry {
                        zone_index: zi,
                        net: zone.net,
                        clearance: zone.clearance,
                        min_thickness: zone.min_thickness,
                        pad_connection: zone.pad_connection,
                        poly: IndexedPolygon::new(&zone.outline),
                    });
                }
                if !zones.is_empty() {
                    power_planes.push(PowerPlaneZones {
                        layer_idx: li as u8,
                        zones,
                        max_zone_clearance_nm,
                        max_min_thickness_nm,
                    });
                }
            }

            if !power_planes.is_empty() {
                for pad in &board.pads {
                    if let Some(drill) = pad.drill {
                        let r = (pad.shape.bounding_radius_nm().ceil() as i64)
                            .max((drill.max_extent().0.max(0) + 1) / 2);
                        max_drilled_pad_radius_nm = max_drilled_pad_radius_nm.max(r);
                    }
                }
                for lv in static_idx.locked_vias() {
                    let r = (lv.via.diameter.0.max(0) + 1) / 2;
                    max_locked_via_radius_nm = max_locked_via_radius_nm.max(r);
                }
            }
        }

        Self {
            cross_layers,
            antipad_web_cost_nm: antipad_cost_nm,
            power_planes,
            max_drilled_pad_radius_nm,
            max_locked_via_radius_nm,
        }
    }

    /// Returns `true` if pour-crossing penalties are active for at least one layer.
    #[cfg(test)]
    #[inline]
    pub fn is_pour_cross_active(&self) -> bool {
        !self.cross_layers.is_empty()
    }

    /// Returns `true` if **Anti-Pad** web-preservation penalties are active for at least one
    /// `LayerRole::Power` layer.
    #[cfg(test)]
    #[inline]
    pub fn is_antipad_active(&self) -> bool {
        !self.power_planes.is_empty()
    }

    /// Exact continuous pour-crossing penalty in nm-equivalent cost for candidate segment `seg`
    /// on `layer_idx` belonging to `active_net`.
    ///
    /// For allocation-free hot loops, prefer [`Self::pour_cross_penalty_nm_with_scratch`].
    #[cfg(test)]
    pub fn pour_cross_penalty_nm(&self, seg: Segment, layer_idx: u8, active_net: NetId) -> u64 {
        let mut scratch = PourCrossScratch::new();
        self.pour_cross_penalty_nm_with_scratch(seg, layer_idx, active_net, &mut scratch)
    }

    /// Exact continuous pour-crossing penalty in nm-equivalent cost for candidate segment `seg`
    /// on `layer_idx` belonging to `active_net`, reusing caller-owned `scratch` buffers to avoid
    /// per-segment heap allocations.
    pub fn pour_cross_penalty_nm_with_scratch(
        &self,
        seg: Segment,
        layer_idx: u8,
        active_net: NetId,
        scratch: &mut PourCrossScratch,
    ) -> u64 {
        let Some(zones) = self.cross_layers.get(layer_idx as usize) else {
            return 0;
        };
        if zones.is_empty() {
            return 0;
        }
        let seg_len = seg.length_nm();
        if seg_len <= 0.0 {
            return 0;
        }
        let seg_bbox = seg.bbox();

        scratch.claimed.clear();
        let mut weighted_penalized_t = 0.0f64;

        for zone in zones {
            if is_full_interval(&scratch.claimed) {
                break;
            }
            if !zone.bbox.intersects(seg_bbox) {
                continue;
            }
            clip_segment_to_polygon_into(
                seg,
                &zone.poly,
                &mut scratch.ts,
                &mut scratch.seg_intervals,
            );
            if scratch.seg_intervals.is_empty() {
                continue;
            }
            let factor = if zone.net != active_net {
                zone.cost_factor
            } else {
                0.0
            };
            for &(a, b) in &scratch.seg_intervals {
                if factor != 0.0 {
                    weighted_penalized_t += uncovered_length(a, b, &scratch.claimed) * factor;
                }
                union_interval(&mut scratch.claimed, a, b);
            }
        }

        if weighted_penalized_t <= 0.0 {
            return 0;
        }
        (seg_len * weighted_penalized_t).round() as u64
    }

    /// Exact local **Anti-Pad** web-preservation penalty in nm-equivalent cost for placing a
    /// candidate via of `active_net` at `pos` with outer `via_diam` spanning `lo_layer..=hi_layer`.
    ///
    /// Dynamic vias listed in `exclude_vias` (for example, live candidate vias under evaluation
    /// during post-opt promotion) are ignored so they are never self-counted.
    /// Capped at `2 * antipad_web_cost` per via (ADR-0011).
    #[expect(clippy::too_many_arguments)]
    pub fn antipad_web_penalty_nm(
        &self,
        static_idx: &StaticIndex<'_>,
        dyn_idx: &mut CoarseBinGrid,
        pos: Point,
        via_diam: Nm,
        lo_layer: u8,
        hi_layer: u8,
        active_net: NetId,
        exclude_vias: &[DynViaId],
    ) -> u64 {
        if self.power_planes.is_empty() {
            return 0;
        }
        let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
        let board = static_idx.board();
        let half_cand = via_diam.half_f64();
        let max_board_clr = static_idx.max_board_clearance_nm();
        let pbb = Rect::new(pos, pos);
        let mut total_neighbors = 0u32;

        for plane in &self.power_planes {
            if plane.layer_idx < lo || plane.layer_idx > hi {
                continue;
            }
            let Some(zone) = plane.zones.iter().find(|z| z.poly.contains_point(pos)) else {
                continue;
            };
            if zone.net == active_net {
                continue;
            }

            let layer_id = board.layers[plane.layer_idx as usize].id;
            let eff_clr_cand = zone
                .clearance
                .0
                .max(static_idx.effective_clearance_nm(Some(zone.net), Some(active_net)))
                as f64;
            let r_antipad_cand = half_cand + eff_clr_cand;
            let min_thick = zone.min_thickness.0 as f64;
            let max_clr = max_board_clr.max(plane.max_zone_clearance_nm);
            let base_expand = (r_antipad_cand.ceil() as i64)
                .saturating_add(plane.max_min_thickness_nm)
                .saturating_add(max_clr)
                .saturating_add(2);

            // 1. Static drilled pads (THT / NPTH) punching an Anti-Pad in `zone`.
            if !static_idx.drill_tree().is_empty() {
                let q = pbb.expand(Nm(
                    base_expand.saturating_add(self.max_drilled_pad_radius_nm)
                ));
                let _ = static_idx.drill_tree().query_while(q, |pi_u32| {
                    let pad = &board.pads[pi_u32 as usize];
                    let Some(pad_drill) = pad.drill else {
                        return ControlFlow::Continue(());
                    };
                    let connects_to_zone = pad.net == Some(zone.net)
                        && pad.zone_connect != Some(PadConnection::None)
                        && zone.pad_connection != PadConnection::None;
                    if connects_to_zone {
                        return ControlFlow::Continue(());
                    }

                    let eff_clr_pad = board
                        .effective_pad_zone_clearance(pad, zone.net, Some(zone.clearance))
                        .0 as f64;
                    let pad_on_layer = pad.layers.contains(layer_id);
                    let edge_dist = if pad_on_layer {
                        point_to_pad_distance_nm(pos, pad)
                    } else {
                        pcb_core::distance::point_to_pad_drill_distance_nm(pos, pad)
                            .unwrap_or(f64::INFINITY)
                    };
                    let edge_thresh = eff_clr_pad + r_antipad_cand + min_thick;
                    if edge_dist < edge_thresh {
                        let pad_outer_r = if pad_on_layer {
                            pad.shape.bounding_radius_nm()
                        } else {
                            pad_drill.bounding_radius_nm()
                        };
                        let anchor_pt = if pad_on_layer {
                            pad.copper_center()
                        } else {
                            pad.position
                        };
                        let r_antipad_pad = pad_outer_r + eff_clr_pad;
                        if point_punches_zone(anchor_pt, zone, r_antipad_pad, board) {
                            total_neighbors = total_neighbors.saturating_add(1);
                            if total_neighbors >= 2 {
                                return ControlFlow::Break(());
                            }
                        }
                    }
                    ControlFlow::Continue(())
                });
                if total_neighbors >= 2 {
                    return self.antipad_web_cost_nm.saturating_mul(2);
                }
            }

            // 2. Static locked / fixed vias spanning `plane.layer_idx`.
            if !static_idx.locked_via_tree().is_empty() {
                let q = pbb.expand(Nm(base_expand.saturating_add(self.max_locked_via_radius_nm)));
                let _ = static_idx.locked_via_tree().query_while(q, |vi_u32| {
                    let lv = &static_idx.locked_vias()[vi_u32 as usize];
                    if lv.via.net == zone.net || plane.layer_idx < lv.lo || plane.layer_idx > lv.hi
                    {
                        return ControlFlow::Continue(());
                    }
                    let eff_clr_via =
                        zone.clearance.0.max(
                            static_idx.effective_clearance_nm(Some(zone.net), Some(lv.via.net)),
                        ) as f64;
                    let r_antipad_via = lv.via.diameter.half_f64() + eff_clr_via;
                    let thresh = r_antipad_via + r_antipad_cand + min_thick;
                    if pos.distance_nm(lv.via.position) < thresh
                        && point_punches_zone(lv.via.position, zone, r_antipad_via, board)
                    {
                        total_neighbors = total_neighbors.saturating_add(1);
                        if total_neighbors >= 2 {
                            return ControlFlow::Break(());
                        }
                    }
                    ControlFlow::Continue(())
                });
                if total_neighbors >= 2 {
                    return self.antipad_web_cost_nm.saturating_mul(2);
                }
            }

            // 3. Dynamic vias spanning `plane.layer_idx`.
            if dyn_idx.live_via_count() != 0 {
                let q = pbb.expand(Nm(base_expand.saturating_add(dyn_idx.max_via_radius_nm())));
                dyn_idx.query_vias(q, |vid, dv| {
                    if total_neighbors >= 2
                        || exclude_vias.contains(&vid)
                        || dv.net == zone.net
                        || !dv.spans_layer(plane.layer_idx)
                    {
                        return;
                    }
                    let eff_clr_via = zone
                        .clearance
                        .0
                        .max(static_idx.effective_clearance_nm(Some(zone.net), Some(dv.net)))
                        as f64;
                    let r_antipad_via = dv.diameter.half_f64() + eff_clr_via;
                    let thresh = r_antipad_via + r_antipad_cand + min_thick;
                    if pos.distance_nm(dv.pos) < thresh
                        && point_punches_zone(dv.pos, zone, r_antipad_via, board)
                    {
                        total_neighbors = total_neighbors.saturating_add(1);
                    }
                });
                if total_neighbors >= 2 {
                    return self.antipad_web_cost_nm.saturating_mul(2);
                }
            }
        }

        u64::from(total_neighbors.min(2)).saturating_mul(self.antipad_web_cost_nm)
    }

    /// Allocated heap memory owned by this penalty evaluator in bytes.
    pub fn heap_bytes(&self) -> usize {
        let cross_bytes = self.cross_layers.capacity() * size_of::<Vec<PourCrossZone<'a>>>()
            + self
                .cross_layers
                .iter()
                .map(|layer| {
                    layer.capacity() * size_of::<PourCrossZone<'a>>()
                        + layer.iter().map(|z| z.poly.heap_bytes()).sum::<usize>()
                })
                .sum::<usize>();
        let power_bytes = self.power_planes.capacity() * size_of::<PowerPlaneZones<'a>>()
            + self
                .power_planes
                .iter()
                .map(|plane| {
                    plane.zones.capacity() * size_of::<PowerZoneEntry<'a>>()
                        + plane
                            .zones
                            .iter()
                            .map(|z| z.poly.heap_bytes())
                            .sum::<usize>()
                })
                .sum::<usize>();
        cross_bytes + power_bytes
    }
}

#[inline]
fn point_punches_zone(pt: Point, zone: &PowerZoneEntry<'_>, r_antipad: f64, board: &Board) -> bool {
    zone.poly.contains_point(pt)
        || point_to_polygon_distance_nm(pt, &board.zones[zone.zone_index].outline) <= r_antipad
}

#[inline]
fn is_full_interval(claimed: &[(f64, f64)]) -> bool {
    claimed.len() == 1 && claimed[0].0 <= PARAM_EPS && claimed[0].1 >= 1.0 - PARAM_EPS
}

/// Compute the total length of `[a, b]` not already covered by sorted disjoint `claimed` intervals.
fn uncovered_length(a: f64, b: f64, claimed: &[(f64, f64)]) -> f64 {
    let mut cur = a;
    let mut total = 0.0f64;
    for &(ca, cb) in claimed {
        if cb <= cur {
            continue;
        }
        if ca >= b {
            break;
        }
        total += (ca - cur).max(0.0);
        cur = cb.min(b);
        if cur >= b {
            return total;
        }
    }
    total + (b - cur).max(0.0)
}

/// Insert `[a, b]` into a sorted, disjoint interval list in place, merging overlapping or
/// touching intervals without allocating an intermediate `Vec`.
fn union_interval(intervals: &mut Vec<(f64, f64)>, mut a: f64, mut b: f64) {
    if b <= a + PARAM_EPS {
        return;
    }
    let start = intervals.partition_point(|&(_, ib)| ib < a - PARAM_EPS);
    let end = start + intervals[start..].partition_point(|&(ia, _)| ia <= b + PARAM_EPS);
    if start == end {
        intervals.insert(start, (a, b));
    } else {
        a = a.min(intervals[start].0);
        b = b.max(intervals[end - 1].1);
        intervals[start] = (a, b);
        intervals.drain((start + 1)..end);
    }
}

/// Exact 1D parametric clipping of `seg` (`P(t) = start + t * (end - start)`, `t in [0, 1]`)
/// against a general (possibly concave) [`IndexedPolygon`].
///
/// Returns sorted, merged `[t0, t1]` intervals where `seg` lies inside or on the boundary of `poly`.
/// For allocation-free hot loops, prefer [`clip_segment_to_polygon_into`].
#[cfg(test)]
pub fn clip_segment_to_polygon(seg: Segment, poly: &IndexedPolygon<'_>) -> Vec<(f64, f64)> {
    let mut ts = Vec::new();
    let mut out = Vec::new();
    clip_segment_to_polygon_into(seg, poly, &mut ts, &mut out);
    out
}

/// Exact 1D parametric clipping of `seg` (`P(t) = start + t * (end - start)`, `t in [0, 1]`)
/// against a general (possibly concave) [`IndexedPolygon`], writing sorted, merged `[t0, t1]`
/// intervals into `out` while reusing `ts_buf` without per-call heap allocations.
pub fn clip_segment_to_polygon_into(
    seg: Segment,
    poly: &IndexedPolygon<'_>,
    ts_buf: &mut Vec<f64>,
    out: &mut Vec<(f64, f64)>,
) {
    out.clear();
    if seg.start == seg.end {
        return;
    }
    let rx = (seg.end.x.0 - seg.start.x.0) as f64;
    let ry = (seg.end.y.0 - seg.start.y.0) as f64;

    ts_buf.clear();
    ts_buf.push(0.0);
    ts_buf.push(1.0);

    let ax = seg.start.x.0 as f64;
    let ay = seg.start.y.0 as f64;
    let seg_bbox = seg.bbox();

    let _ = poly.query_edges_while(seg_bbox, |edge| {
        let cx = edge.start.x.0 as f64;
        let cy = edge.start.y.0 as f64;
        let sx = (edge.end.x.0 - edge.start.x.0) as f64;
        let sy = (edge.end.y.0 - edge.start.y.0) as f64;
        let qpx = cx - ax;
        let qpy = cy - ay;
        let denom = rx * sy - ry * sx;

        if denom != 0.0 {
            let t = (qpx * sy - qpy * sx) / denom;
            let u = (qpx * ry - qpy * rx) / denom;
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                ts_buf.push(t);
            }
        }
        ControlFlow::Continue(())
    });

    ts_buf.sort_unstable_by(f64::total_cmp);
    ts_buf.dedup();

    for pair in ts_buf.windows(2) {
        let t0 = pair[0];
        let t1 = pair[1];
        let t_mid = 0.5 * (t0 + t1);
        let mid = Point::nm(
            (ax + t_mid * rx).round() as i64,
            (ay + t_mid * ry).round() as i64,
        );
        if poly.contains_point(mid) {
            if let Some(last) = out.last_mut()
                && last.1 == t0
            {
                last.1 = t1;
            } else {
                out.push((t0, t1));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{DesignRules, Layer, LayerId, Polygon, RouteSeed, Via, ZoneOutline};

    fn rect_poly_mm(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::from_rect(Rect::from_mm(x0, y0, x1, y1))
    }

    #[test]
    fn disabled_or_unpoured_allocates_zero_bytes_and_returns_zero() {
        let mut b = Board::builder("unpoured", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let board_no_zones = b.build();
        let sidx = StaticIndex::build(&board_no_zones, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(
            &board_no_zones,
            &sidx,
            DEFAULT_POUR_CROSS_COST_FACTOR,
            Nm(DEFAULT_ANTIPAD_WEB_COST_NM),
        );
        assert!(!pp.is_pour_cross_active());
        assert!(!pp.is_antipad_active());
        assert_eq!(pp.heap_bytes(), 0);
        assert_eq!(
            pp.pour_cross_penalty_nm(
                Segment::new(Point::mm(2.0, 2.0), Point::mm(10.0, 2.0)),
                1,
                sig
            ),
            0
        );

        let mut b2 = Board::builder("disabled", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let gnd2 = b2.add_net("GND");
        let sig2 = b2.add_net("SIG");
        b2.add_zone_outline(ZoneOutline::new(
            gnd2,
            LayerId::BOTTOM,
            rect_poly_mm(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(400),
        ));
        let board2 = b2.build();
        let sidx2 = StaticIndex::build(&board2, &RouteSeed::default()).unwrap();
        let pp_off = PourPenalties::new(&board2, &sidx2, 0.0, Nm(0));
        assert!(!pp_off.is_pour_cross_active());
        assert!(!pp_off.is_antipad_active());
        assert_eq!(pp_off.heap_bytes(), 0);
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board2.outline, 2);
        assert_eq!(
            pp_off.pour_cross_penalty_nm(
                Segment::new(Point::mm(2.0, 2.0), Point::mm(10.0, 2.0)),
                1,
                sig2
            ),
            0
        );
        assert_eq!(
            pp_off.antipad_web_penalty_nm(
                &sidx2,
                &mut dyn_idx,
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                0,
                1,
                gnd,
                &[]
            ),
            0
        );
    }

    #[test]
    fn pour_cross_exact_clipping_priority_shadowing_and_own_net_exemption() {
        // 3-layer board: F.Cu (Signal), In1.Cu (Power), B.Cu (Signal).
        // GND has only a B.Cu zone (Case 2 -> penalized).
        // VCC has an In1.Cu Power zone AND a higher-priority B.Cu window [5..15, 5..15]
        // (Case 1 -> unpenalized, shadows GND inside [5..15]).
        let mut b =
            Board::builder("prio_clip", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let sig = b.add_net("SIG");

        let mut z_gnd = ZoneOutline::new(
            gnd,
            LayerId(2),
            rect_poly_mm(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(400),
        );
        z_gnd.priority = 0;
        let mut z_vcc_b = ZoneOutline::new(
            vcc,
            LayerId(2),
            rect_poly_mm(5.0, 5.0, 15.0, 15.0),
            Nm::from_um(400),
        );
        z_vcc_b.priority = 2;
        let z_vcc_pwr = ZoneOutline::new(
            vcc,
            LayerId(1),
            rect_poly_mm(0.0, 0.0, 20.0, 20.0),
            Nm::from_um(400),
        );
        b.add_zone_outline(z_gnd);
        b.add_zone_outline(z_vcc_b);
        b.add_zone_outline(z_vcc_pwr);
        let board = b.build();

        let sidx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &sidx, DEFAULT_POUR_CROSS_COST_FACTOR, Nm(0));
        assert!(pp.is_pour_cross_active());
        assert!(pp.heap_bytes() > 0);

        // Segment from x=0 to x=20 at y=10 on B.Cu (layer 2):
        // [0..5] and [15..20] = 10 mm in GND (penalized); [5..15] = 10 mm shadowed by VCC (0).
        // Expected penalty = 10_000_000 * 0.40 = 4_000_000 nm.
        let seg = Segment::new(Point::mm(0.0, 10.0), Point::mm(20.0, 10.0));
        assert_eq!(pp.pour_cross_penalty_nm(seg, 2, sig), 4_000_000);
        // Active net GND is exempt from its own zone.
        assert_eq!(pp.pour_cross_penalty_nm(seg, 2, gnd), 0);
        // Unpenalized F.Cu (layer 0) has 0 penalty.
        assert_eq!(pp.pour_cross_penalty_nm(seg, 0, sig), 0);
    }

    #[test]
    fn pour_cross_distinguishes_case2_and_case3_factors_and_zero_disables() {
        // 2-layer board with Case-3 GND (F.Cu + B.Cu, SMD on B.Cu -> F.Cu penalized at case3_factor)
        // and Case-2 VCC (B.Cu only -> B.Cu penalized at case2_factor).
        let mut b = Board::builder("c2_c3_shape", Rect::from_mm(0.0, 0.0, 20.0, 40.0)).layers(2);
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "S1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(vcc),
        );
        b.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly_mm(0.0, 0.0, 20.0, 40.0),
            Nm::from_um(400),
        ));
        b.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId::BOTTOM,
            rect_poly_mm(0.0, 0.0, 20.0, 40.0),
            Nm::from_um(400),
        ));
        let mut z_vcc = ZoneOutline::new(
            vcc,
            LayerId::BOTTOM,
            rect_poly_mm(0.0, 0.0, 20.0, 40.0),
            Nm::from_um(400),
        );
        z_vcc.priority = 2;
        b.add_zone_outline(z_vcc);
        let board = b.build();

        let sidx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::with_case3_factor(
            &board,
            &sidx,
            DEFAULT_POUR_CROSS_COST_FACTOR,
            DEFAULT_CASE3_POUR_CROSS_COST_FACTOR,
            Nm::ZERO,
        );
        let seg = Segment::new(Point::mm(2.0, 10.0), Point::mm(12.0, 10.0)); // 10 mm
        // F.Cu (layer 0): Case-3 GND zone -> 10_000_000 * 0.22 = 2_200_000 nm.
        assert_eq!(pp.pour_cross_penalty_nm(seg, 0, sig), 2_200_000);
        // B.Cu (layer 1): Case-2 VCC zone (priority 2) -> 10_000_000 * 0.40 = 4_000_000 nm.
        assert_eq!(pp.pour_cross_penalty_nm(seg, 1, sig), 4_000_000);

        // Disabling both factors allocates 0 bytes.
        let pp_off = PourPenalties::with_case3_factor(&board, &sidx, 0.0, 0.0, Nm::ZERO);
        assert!(!pp_off.is_pour_cross_active());
        assert_eq!(pp_off.heap_bytes(), 0);
        assert_eq!(pp_off.pour_cross_penalty_nm(seg, 0, sig), 0);
        assert_eq!(pp_off.pour_cross_penalty_nm(seg, 1, sig), 0);

        // Disabling only Case-3 disables F.Cu while keeping Case-2 on B.Cu.
        let pp_no_c3 = PourPenalties::with_case3_factor(
            &board,
            &sidx,
            DEFAULT_POUR_CROSS_COST_FACTOR,
            0.0,
            Nm::ZERO,
        );
        assert_eq!(pp_no_c3.pour_cross_penalty_nm(seg, 0, sig), 0);
        assert_eq!(pp_no_c3.pour_cross_penalty_nm(seg, 1, sig), 4_000_000);

        // Disabling only Case-2 disables B.Cu while keeping Case-3 on F.Cu.
        let pp_no_c2 = PourPenalties::with_case3_factor(
            &board,
            &sidx,
            0.0,
            DEFAULT_CASE3_POUR_CROSS_COST_FACTOR,
            Nm::ZERO,
        );
        assert_eq!(pp_no_c2.pour_cross_penalty_nm(seg, 0, sig), 2_200_000);
        assert_eq!(pp_no_c2.pour_cross_penalty_nm(seg, 1, sig), 0);

        // Non-finite or negative factors sanitize to 0.0 with zero allocation.
        for (c2, c3) in [
            (f64::NAN, -0.5),
            (f64::INFINITY, f64::NEG_INFINITY),
            (-0.1, f64::NAN),
        ] {
            let pp_bad = PourPenalties::with_case3_factor(&board, &sidx, c2, c3, Nm::ZERO);
            assert!(!pp_bad.is_pour_cross_active());
            assert_eq!(pp_bad.heap_bytes(), 0);
        }
    }

    #[test]
    fn clip_segment_to_concave_u_shaped_polygon() {
        // U-shaped polygon: legs at x=[0..4] and x=[6..10], bridge at y=[0..3], notch at x=[4..6], y=[3..10].
        let u_poly = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(6.0, 10.0),
            Point::mm(6.0, 3.0),
            Point::mm(4.0, 3.0),
            Point::mm(4.0, 10.0),
            Point::mm(0.0, 10.0),
        ]);
        let ip = IndexedPolygon::new(&u_poly);
        let seg = Segment::new(Point::mm(0.0, 6.0), Point::mm(10.0, 6.0));
        let ivs = clip_segment_to_polygon(seg, &ip);
        assert_eq!(ivs.len(), 2);
        assert!((ivs[0].0 - 0.0).abs() < 1e-6 && (ivs[0].1 - 0.4).abs() < 1e-6);
        assert!((ivs[1].0 - 0.6).abs() < 1e-6 && (ivs[1].1 - 1.0).abs() < 1e-6);
    }

    #[test]
    fn antipad_web_counts_static_tht_locked_via_and_dynamic_via_capped_at_2x() {
        let mut b = Board::builder("antipad", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                clearance: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let gnd = b.add_net("GND");
        let sig1 = b.add_net("SIG1");
        let sig2 = b.add_net("SIG2");

        // Foreign THT pad at (10, 10), diam 1.2mm, drill 0.6mm.
        b.add_tht_pad(
            "T1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(sig2),
        );
        // Same-net GND THT pad at (20, 10) -> connects to GND plane, must NOT trigger penalty.
        b.add_tht_pad(
            "G1",
            Point::mm(20.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );

        let mut z = ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly_mm(0.0, 0.0, 30.0, 20.0),
            Nm::from_um(300),
        );
        z.min_thickness = Nm::from_um(250);
        b.add_zone_outline(z);
        let board = b.build();

        // Add a locked foreign via at (12.0, 10.0) spanning In1.Cu.
        let seed = RouteSeed {
            locked_vias: vec![Via {
                net: sig2,
                position: Point::mm(12.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            }],
            ..Default::default()
        };
        let sidx = StaticIndex::build(&board, &seed).unwrap();
        let pp = PourPenalties::new(&board, &sidx, 0.0, Nm(DEFAULT_ANTIPAD_WEB_COST_NM));
        assert!(pp.is_antipad_active());
        assert!(pp.heap_bytes() > 0);

        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 3);

        // Far from all neighbors -> 0.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(4.0, 4.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[]
            ),
            0
        );
        // Near same-net GND THT pad -> 0 (GND pad doesn't punch an antipad).
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(21.1, 10.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[]
            ),
            0
        );
        // Candidate via of GND itself -> 0 (connects to GND plane).
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(11.1, 10.0),
                Nm::from_um(600),
                0,
                2,
                gnd,
                &[]
            ),
            0
        );
        // Near THT pad T1 only (distance 1.4mm from (10,10); edge_dist = 0.8mm < 0.3+0.6+0.25 = 1.15mm): 1x.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(8.6, 10.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[]
            ),
            DEFAULT_ANTIPAD_WEB_COST_NM as u64
        );
        // Between T1 (10,10) and locked via (12,10) at (11,10): 2 neighbors -> capped at 2x.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(11.0, 10.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[]
            ),
            (DEFAULT_ANTIPAD_WEB_COST_NM as u64) * 2
        );
        // Dynamic via at (4.0, 5.0) triggers 1x at (4.0, 4.0) (dist 1.0mm < 0.6+0.6+0.25 = 1.45mm).
        let dyn_v1 = dyn_idx.insert_via(
            Point::mm(4.0, 5.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            2,
            sig2,
        );
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(4.0, 4.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[]
            ),
            DEFAULT_ANTIPAD_WEB_COST_NM as u64
        );
        // Excluding `dyn_v1` drops the penalty back to 0 (prevents live-via self-counting).
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(4.0, 4.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[dyn_v1]
            ),
            0
        );
        // A second dynamic via at (5.0, 4.0) brings it to 2x; a third stays capped at 2x.
        let dyn_v2 = dyn_idx.insert_via(
            Point::mm(5.0, 4.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            2,
            sig2,
        );
        dyn_idx.insert_via(
            Point::mm(3.0, 4.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            2,
            sig2,
        );
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(4.0, 4.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[]
            ),
            (DEFAULT_ANTIPAD_WEB_COST_NM as u64) * 2
        );
        // Excluding two of the three nearby dynamic vias leaves exactly 1 neighbor (1x).
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(4.0, 4.0),
                Nm::from_um(600),
                0,
                2,
                sig1,
                &[dyn_v1, dyn_v2]
            ),
            DEFAULT_ANTIPAD_WEB_COST_NM as u64
        );
        // Layer span (0..=0) not spanning Power layer In1.Cu (1) -> 0.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(11.0, 10.0),
                Nm::from_um(600),
                0,
                0,
                sig1,
                &[]
            ),
            0
        );
    }

    #[test]
    fn interval_helpers_and_clip_segment_cover_diagonal_collinear_and_boundaries() {
        // Direct tests for is_full_interval, uncovered_length, union_interval.
        assert!(!is_full_interval(&[]));
        assert!(is_full_interval(&[(0.0, 1.0)]));
        assert!(!is_full_interval(&[(0.01, 1.0)]));
        assert!(!is_full_interval(&[(0.0, 0.99)]));
        assert!(is_full_interval(&[(PARAM_EPS, 1.0 - PARAM_EPS)]));
        assert!(!is_full_interval(&[(PARAM_EPS * 2.0, 1.0)]));
        assert!(!is_full_interval(&[(0.0, 1.0 - PARAM_EPS * 2.0)]));

        assert!((uncovered_length(0.0, 1.0, &[(0.2, 0.5), (0.7, 0.9)]) - 0.5).abs() < 1e-9);
        assert!((uncovered_length(0.2, 0.5, &[(0.2, 0.5)]) - 0.0).abs() < 1e-9);
        assert!((uncovered_length(0.1, 0.2, &[(0.5, 0.8)]) - 0.1).abs() < 1e-9);
        assert!((uncovered_length(0.1, 0.2, &[(0.0, 0.1)]) - 0.1).abs() < 1e-9);

        let mut ivs: Vec<(f64, f64)> = Vec::new();
        // Degenerate interval ignored.
        union_interval(&mut ivs, 0.5, 0.5 + PARAM_EPS * 0.5);
        assert!(ivs.is_empty());
        // Insert out of order, disjoint, then merge bridge.
        union_interval(&mut ivs, 0.6, 0.8);
        union_interval(&mut ivs, 0.1, 0.3);
        assert_eq!(ivs, vec![(0.1, 0.3), (0.6, 0.8)]);
        // Insert after all existing.
        union_interval(&mut ivs, 0.9, 1.0);
        assert_eq!(ivs, vec![(0.1, 0.3), (0.6, 0.8), (0.9, 1.0)]);
        // Insert overlapping middle intervals.
        union_interval(&mut ivs, 0.25, 0.65);
        assert_eq!(ivs, vec![(0.1, 0.8), (0.9, 1.0)]);
        // Insert touching boundary within PARAM_EPS.
        union_interval(&mut ivs, 0.8, 0.9);
        assert_eq!(ivs, vec![(0.1, 1.0)]);
        // Insert strictly before existing without overlap (test ia > b + PARAM_EPS branch).
        let mut ivs2 = vec![(0.5, 0.7)];
        union_interval(&mut ivs2, 0.1, 0.2);
        assert_eq!(ivs2, vec![(0.1, 0.2), (0.5, 0.7)]);
        // Insert strictly after existing without overlap (test ib < a - PARAM_EPS branch).
        union_interval(&mut ivs2, 0.8, 0.9);
        assert_eq!(ivs2, vec![(0.1, 0.2), (0.5, 0.7), (0.8, 0.9)]);
        // Exact PARAM_EPS boundary on both sides must merge (kills `<` -> `<=` and `>` -> `>=`).
        let mut ivs_lo = vec![(0.1, 0.2)];
        union_interval(&mut ivs_lo, 0.2 + PARAM_EPS, 0.4);
        assert_eq!(ivs_lo, vec![(0.1, 0.4)]);
        let mut ivs_hi = vec![(0.5, 0.7)];
        union_interval(&mut ivs_hi, 0.2, 0.5 - PARAM_EPS);
        assert_eq!(ivs_hi, vec![(0.2, 0.7)]);

        // Zero-length segment clips to empty.
        let rect = rect_poly_mm(2.0, 2.0, 8.0, 8.0);
        let ip_rect = IndexedPolygon::new(&rect);
        assert!(
            clip_segment_to_polygon(
                Segment::new(Point::mm(4.0, 4.0), Point::mm(4.0, 4.0)),
                &ip_rect
            )
            .is_empty()
        );

        // Diagonal segment crossing rotated diamond (exercises rx!=0, ry!=0, denom!=0, t & u bounds).
        let diamond = Polygon::new(vec![
            Point::mm(5.0, 1.0),
            Point::mm(9.0, 5.0),
            Point::mm(5.0, 9.0),
            Point::mm(1.0, 5.0),
        ]);
        let ip_dia = IndexedPolygon::new(&diamond);
        // Diagonal segment from (1, 1) to (9, 9) enters at (3, 3) (t=0.25) and exits at (7, 7) (t=0.75).
        let diag_ivs = clip_segment_to_polygon(
            Segment::new(Point::mm(1.0, 1.0), Point::mm(9.0, 9.0)),
            &ip_dia,
        );
        assert_eq!(diag_ivs.len(), 1);
        assert!((diag_ivs[0].0 - 0.25).abs() < 1e-6);
        assert!((diag_ivs[0].1 - 0.75).abs() < 1e-6);

        // Diagonal segment collinear with diamond edge (5,1)->(9,5): extends from (3,-1) to (11,7).
        // Edge covers t in [0.25, 0.75], both endpoints strictly outside -> exercises collinear tc & td!
        let col_ivs = clip_segment_to_polygon(
            Segment::new(Point::mm(3.0, -1.0), Point::mm(11.0, 7.0)),
            &ip_dia,
        );
        assert_eq!(col_ivs.len(), 1);
        assert!((col_ivs[0].0 - 0.25).abs() < 1e-6);
        assert!((col_ivs[0].1 - 0.75).abs() < 1e-6);

        // Parallel but non-collinear diagonal outside diamond: (4,-1)->(12,7) -> empty.
        let par_out = clip_segment_to_polygon(
            Segment::new(Point::mm(4.0, -1.0), Point::mm(12.0, 7.0)),
            &ip_dia,
        );
        assert!(par_out.is_empty());

        // Segment strictly outside u range of an edge (parallel-ish ray missing finite edge).
        let miss_u = clip_segment_to_polygon(
            Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.5)),
            &ip_dia,
        );
        assert!(miss_u.is_empty());

        // Segment whose line crosses a polygon edge at t in [0,1] but u outside [0,1]
        // (kills && -> || on t/u bounds) and vice versa.
        let tri = Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(6.0, 2.0),
            Point::mm(4.0, 6.0),
        ]);
        let ip_tri = IndexedPolygon::new(&tri);
        let seg_u_miss = Segment::new(Point::mm(2.0, 6.0), Point::mm(3.5, 5.5));
        assert!(clip_segment_to_polygon(seg_u_miss, &ip_tri).is_empty());

        // Short segment strictly inside diamond whose bbox overlaps edge (1,5)->(5,1):
        // line hits edge at t = -4.0 (u = 0.25 in [0,1]); kills `&&` -> `||` on t/u bounds.
        let seg_t_miss = Segment::new(Point::mm(4.0, 4.0), Point::mm(4.5, 4.0));
        let t_miss_ivs = clip_segment_to_polygon(seg_t_miss, &ip_dia);
        assert_eq!(t_miss_ivs.len(), 1);
        assert!((t_miss_ivs[0].0 - 0.0).abs() < 1e-6);
        assert!((t_miss_ivs[0].1 - 1.0).abs() < 1e-6);

        // Diagonal (0,0)->(10,10) crossing right edge of rect [5..8, 6..9] at (8,8):
        // qpx*ry = 80e12 > denom = 30e12, so true u = (80e12 - 60e12)/30e12 = 0.667 in [0,1],
        // while mutating `qpy * rx` -> `qpy / rx` yields u = 2.667 > 1 (misses exit at t=0.8).
        let rect_u = rect_poly_mm(5.0, 6.0, 8.0, 9.0);
        let ip_u = IndexedPolygon::new(&rect_u);
        let seg_u = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 10.0));
        let u_ivs = clip_segment_to_polygon(seg_u, &ip_u);
        assert_eq!(u_ivs.len(), 1);
        assert!((u_ivs[0].0 - 0.6).abs() < 1e-6);
        assert!((u_ivs[0].1 - 0.8).abs() < 1e-6);

        // Segment passing through a vertex so two adjacent sub-intervals both lie inside and merge.
        let notch_touch = clip_segment_to_polygon(
            Segment::new(Point::mm(1.0, 5.0), Point::mm(9.0, 5.0)),
            &ip_dia,
        );
        assert_eq!(notch_touch.len(), 1);
        assert!((notch_touch[0].0 - 0.0).abs() < 1e-6);
        assert!((notch_touch[0].1 - 1.0).abs() < 1e-6);
    }

    #[test]
    fn antipad_web_exact_boundaries_unflashed_tht_spans_and_edge_punch() {
        use pcb_core::{LayerSet, Pad, PadId, PadShape};

        // 4-layer board: F.Cu (0), In1.Cu (1, Power), In2.Cu (2, Signal), B.Cu (3, Signal).
        let mut b = Board::builder("antipad_bounds", Rect::from_mm(0.0, 0.0, 40.0, 30.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ])
            .rules(DesignRules {
                clearance: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let gnd = b.add_net("GND");
        let sig1 = b.add_net("SIG1");
        let sig2 = b.add_net("SIG2");

        // Zone on In1.Cu covering [10..30, 5..25], clearance=300um, min_thickness=250um.
        // For candidate via (diam=600um, half=300um): r_antipad_cand = 300 + 300 = 600um.
        let mut z = ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly_mm(10.0, 5.0, 30.0, 25.0),
            Nm::from_um(300),
        );
        z.min_thickness = Nm::from_um(250);
        b.add_zone_outline(z);
        let mut board = b.build();

        // 1. Unflashed THT pad at (15.0, 10.0), drill=600um (half=300um), layers=[F.Cu, B.Cu] (NOT In1.Cu!).
        // edge_thresh = eff_clr_pad(300) + r_antipad_cand(600) + min_thick(250) = 1150um.
        // Center dist for edge_dist == 1150um is 300 + 1150 = 1450um.
        board.pads.push(Pad {
            id: PadId(0),
            name: "UNFL1".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(15.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            net: Some(sig2),
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_um(600))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // 2. Second unflashed THT pad at (17.0, 10.0) so (16.0, 10.0) sees 2 THT pads (kills >= -> <).
        board.pads.push(Pad {
            id: PadId(1),
            name: "UNFL2".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(17.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            net: Some(sig2),
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_um(600))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // 3. THT pad OUTSIDE zone at (9.6, 15.0) (0.4mm outside x=10), flashed on In1.Cu, diam=600um ->
        // r_antipad_pad = 300 + 300 = 600um >= 400um -> punches zone!
        board.pads.push(Pad {
            id: PadId(2),
            name: "EDGE_IN".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(9.6, 15.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_um(600),
            },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net: Some(sig2),
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_um(300))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // 4. THT pad OUTSIDE zone at (9.3, 20.0) (0.7mm outside x=10), flashed on In1.Cu, diam=600um ->
        // r_antipad_pad = 600um < 700um -> does NOT punch zone!
        board.pads.push(Pad {
            id: PadId(3),
            name: "EDGE_OUT".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(9.3, 20.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_um(600),
            },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net: Some(sig2),
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_um(300))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        // Locked vias:
        // - two foreign vias at (25.0, 10.0) and (27.0, 10.0) spanning 1..=1 (exact layer_idx match)
        // - one same-net GND via at (25.0, 15.0) spanning 0..=3 (must be skipped)
        // - one foreign via at (25.0, 20.0) spanning 0..=0 (hi < 1 -> skipped)
        // - one foreign via at (25.0, 22.0) spanning 2..=3 (lo > 1 -> skipped)
        // - one foreign via OUTSIDE zone at (9.2, 23.0) (dist 800um > r_antipad 600um -> no punch)
        let seed = RouteSeed {
            locked_vias: vec![
                Via {
                    net: sig2,
                    position: Point::mm(25.0, 10.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(1),
                    end_layer: LayerId(1),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Via {
                    net: sig2,
                    position: Point::mm(27.0, 10.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(1),
                    end_layer: LayerId(1),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Via {
                    net: gnd,
                    position: Point::mm(25.0, 15.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(3),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Via {
                    net: sig2,
                    position: Point::mm(25.0, 20.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(0),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Via {
                    net: sig2,
                    position: Point::mm(25.0, 22.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(2),
                    end_layer: LayerId(3),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Via {
                    net: sig2,
                    position: Point::mm(9.2, 23.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(3),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
            ],
            ..Default::default()
        };
        let sidx = StaticIndex::build(&board, &seed).unwrap();
        let pp = PourPenalties::new(&board, &sidx, 0.0, Nm(DEFAULT_ANTIPAD_WEB_COST_NM));
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 4);
        let cost1 = DEFAULT_ANTIPAD_WEB_COST_NM as u64;

        // Unflashed THT exact boundary: center dist = 1450um -> edge_dist == edge_thresh (1150) -> 0.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::nm(15_000_000 - 1_450_000, 10_000_000),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            0
        );
        // Center dist = 1449um -> edge_dist = 1149 < 1150 -> 1x.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::nm(15_000_000 - 1_449_000, 10_000_000),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            cost1
        );
        // Between UNFL1 and UNFL2 at (16.0, 10.0) -> 2x.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(16.0, 10.0),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            cost1 * 2
        );
        // Candidate span lo=2..=3 does NOT span In1.Cu (1) -> 0 (kills < -> == / <=).
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(16.0, 10.0),
                Nm::from_um(600),
                2,
                3,
                sig1,
                &[]
            ),
            0
        );

        // Outside-zone pad EDGE_IN (9.6, 15.0) punches zone -> candidate at (10.5, 15.0) gets 1x.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(10.5, 15.0),
                Nm::from_um(600),
                0,
                3,
                sig1,
                &[]
            ),
            cost1
        );
        // Outside-zone pad EDGE_OUT (9.3, 20.0) does NOT punch zone -> candidate at (10.1, 20.0) gets 0.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(10.1, 20.0),
                Nm::from_um(600),
                0,
                3,
                sig1,
                &[]
            ),
            0
        );

        // Locked via exact boundary: thresh = 600 + 600 + 250 = 1450um.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::nm(25_000_000 - 1_450_000, 10_000_000),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            0
        );
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::nm(25_000_000 - 1_449_000, 10_000_000),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            cost1
        );
        // Between two locked vias at (26.0, 10.0) -> 2x.
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::mm(26.0, 10.0),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            cost1 * 2
        );
        // Near same-net GND locked via (25, 15), non-spanning locked vias (25, 20) & (25, 22),
        // and non-punching outside locked via (9.2, 23) -> all 0.
        for pt in [
            Point::mm(25.5, 15.0),
            Point::mm(25.5, 20.0),
            Point::mm(25.5, 22.0),
            Point::mm(10.1, 23.0),
        ] {
            assert_eq!(
                pp.antipad_web_penalty_nm(
                    &sidx,
                    &mut dyn_idx,
                    pt,
                    Nm::from_um(600),
                    1,
                    1,
                    sig1,
                    &[]
                ),
                0
            );
        }

        // Dynamic vias: exact boundary, same-net skip, non-spanning skip, outside non-punching skip.
        dyn_idx.insert_via(
            Point::mm(20.0, 18.0),
            Nm::from_um(600),
            Nm::from_um(300),
            1,
            1,
            sig2,
        );
        dyn_idx.insert_via(
            Point::mm(20.0, 22.0),
            Nm::from_um(600),
            Nm::from_um(300),
            1,
            1,
            gnd, // same net as zone -> skip
        );
        dyn_idx.insert_via(
            Point::mm(20.0, 14.0),
            Nm::from_um(600),
            Nm::from_um(300),
            2,
            3, // does not span layer 1 -> skip
            sig2,
        );
        dyn_idx.insert_via(
            Point::mm(9.2, 8.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            3, // outside zone > r_antipad -> does not punch
            sig2,
        );
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::nm(20_000_000 - 1_450_000, 18_000_000),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            0
        );
        assert_eq!(
            pp.antipad_web_penalty_nm(
                &sidx,
                &mut dyn_idx,
                Point::nm(20_000_000 - 1_449_000, 18_000_000),
                Nm::from_um(600),
                1,
                1,
                sig1,
                &[]
            ),
            cost1
        );
        for pt in [
            Point::mm(20.5, 22.0),
            Point::mm(20.5, 14.0),
            Point::mm(10.1, 8.0),
        ] {
            assert_eq!(
                pp.antipad_web_penalty_nm(
                    &sidx,
                    &mut dyn_idx,
                    pt,
                    Nm::from_um(600),
                    1,
                    1,
                    sig1,
                    &[]
                ),
                0
            );
        }
    }

    #[test]
    fn pour_cross_scratch_parity_and_in_place_union_interval() {
        // 1. In-place union_interval exhaustive cases (degenerate, empty, prepend, append,
        //    middle insert, overlap extend, multi-interval bridge, PARAM_EPS touch boundary).
        let mut ivs: Vec<(f64, f64)> = Vec::new();
        union_interval(&mut ivs, 0.5, 0.5 + 0.5 * PARAM_EPS);
        assert!(ivs.is_empty(), "degenerate interval must be ignored");

        union_interval(&mut ivs, 0.4, 0.5);
        assert_eq!(ivs, vec![(0.4, 0.5)]);

        // Prepend & append disjoint.
        union_interval(&mut ivs, 0.1, 0.2);
        union_interval(&mut ivs, 0.8, 0.9);
        assert_eq!(ivs, vec![(0.1, 0.2), (0.4, 0.5), (0.8, 0.9)]);

        // Disjoint middle insert.
        union_interval(&mut ivs, 0.6, 0.7);
        assert_eq!(ivs, vec![(0.1, 0.2), (0.4, 0.5), (0.6, 0.7), (0.8, 0.9)]);

        // Single-interval overlap extending both ends without draining neighbors.
        union_interval(&mut ivs, 0.35, 0.55);
        assert_eq!(ivs, vec![(0.1, 0.2), (0.35, 0.55), (0.6, 0.7), (0.8, 0.9)]);

        // Multi-interval bridge spanning 3 existing intervals (drains 2 slots in place).
        union_interval(&mut ivs, 0.15, 0.65);
        assert_eq!(ivs, vec![(0.1, 0.7), (0.8, 0.9)]);

        // Touching within PARAM_EPS merges cleanly on both sides.
        union_interval(&mut ivs, 0.7 + 0.5 * PARAM_EPS, 0.8 - 0.5 * PARAM_EPS);
        assert_eq!(ivs, vec![(0.1, 0.9)]);

        // Exact boundary equality: `ib == a - PARAM_EPS` and `ia == b + PARAM_EPS` merge,
        // while intervals strictly beyond `PARAM_EPS` remain disjoint.
        let mut exact_ivs = vec![(0.0, 0.25), (0.75, 1.0)];
        union_interval(&mut exact_ivs, 0.25 + PARAM_EPS, 0.75 - PARAM_EPS);
        assert_eq!(exact_ivs, vec![(0.0, 1.0)]);

        // 2. Reusable PourCrossScratch parity across multiple zones, concave U-shape,
        //    shadowing priority, own-net exemption, and dirty-buffer clearing.
        let mut b = Board::builder("scratch_parity", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let sig = b.add_net("SIG");

        // Concave U-shaped penalized GND zone on B.Cu.
        let u_poly = Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(18.0, 2.0),
            Point::mm(18.0, 16.0),
            Point::mm(13.0, 16.0),
            Point::mm(13.0, 7.0),
            Point::mm(7.0, 7.0),
            Point::mm(7.0, 16.0),
            Point::mm(2.0, 16.0),
        ]);
        let mut z_gnd = ZoneOutline::new(gnd, LayerId(2), u_poly.clone(), Nm::from_um(300));
        z_gnd.priority = 0;

        // Higher-priority unpenalized VCC window shadowing part of the right arm of the U.
        let mut z_vcc_b = ZoneOutline::new(
            vcc,
            LayerId(2),
            rect_poly_mm(14.0, 10.0, 20.0, 16.0),
            Nm::from_um(300),
        );
        z_vcc_b.priority = 2;
        let z_vcc_pwr = ZoneOutline::new(
            vcc,
            LayerId(1),
            rect_poly_mm(0.0, 0.0, 30.0, 20.0),
            Nm::from_um(300),
        );

        // Second disjoint penalized GND zone on B.Cu.
        let mut z_gnd_right = ZoneOutline::new(
            gnd,
            LayerId(2),
            rect_poly_mm(22.0, 4.0, 28.0, 16.0),
            Nm::from_um(300),
        );
        z_gnd_right.priority = 0;

        b.add_zone_outline(z_gnd);
        b.add_zone_outline(z_vcc_b);
        b.add_zone_outline(z_vcc_pwr);
        b.add_zone_outline(z_gnd_right);
        let board = b.build();
        let sidx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &sidx, DEFAULT_POUR_CROSS_COST_FACTOR, Nm::ZERO);

        let segments = [
            Segment::new(Point::mm(0.0, 12.0), Point::mm(29.0, 12.0)),
            Segment::new(Point::mm(2.0, 4.0), Point::mm(26.0, 15.0)),
            Segment::new(Point::mm(15.0, 11.0), Point::mm(17.0, 15.0)),
            Segment::new(Point::mm(0.0, 19.0), Point::mm(29.0, 19.0)),
            Segment::new(Point::mm(5.0, 5.0), Point::mm(5.0, 5.0)),
        ];

        let mut scratch = PourCrossScratch::new();
        for pass in 0..3 {
            for &seg in &segments {
                for layer_idx in [0u8, 2u8, 9u8] {
                    for net in [sig, gnd, vcc] {
                        let expected = pp.pour_cross_penalty_nm(seg, layer_idx, net);
                        let actual = pp.pour_cross_penalty_nm_with_scratch(
                            seg,
                            layer_idx,
                            net,
                            &mut scratch,
                        );
                        assert_eq!(
                            actual, expected,
                            "scratch parity mismatch on pass {pass} seg {seg:?} layer {layer_idx} net {net:?}"
                        );
                    }
                }
            }
        }

        // Verify clip_segment_to_polygon_into clears pre-populated dirty buffers cleanly.
        let ip = IndexedPolygon::new(&u_poly);
        let mut ts_buf = vec![-99.0, 42.0, 123.0];
        let mut out = vec![(0.9, 1.0)];
        let seg = Segment::new(Point::mm(0.0, 12.0), Point::mm(20.0, 12.0));
        clip_segment_to_polygon_into(seg, &ip, &mut ts_buf, &mut out);
        assert_eq!(out, clip_segment_to_polygon(seg, &ip));
        assert_eq!(out.len(), 2);
    }
}
