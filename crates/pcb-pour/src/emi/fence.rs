//! Pass 2 EMI stitching: closed-loop outer-perimeter and cutout **Via Fence**.

use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::{Board, NetId, Point, Rect};

use super::index::has_same_net_contact_within;
use super::{EmiContext, EmiPassKind, EmiPassState, budget_exhausted};
use crate::PourError;
use crate::config::{DEFAULT_VIA_FENCE_EXTRA_INSET, EmiStitchingConfig, ViaFenceConfig};
use crate::geom::{
    effective_via_copper_radius_nm, offset_shapes_inward_conservative,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, rect_to_ccw_contour,
};
use crate::legality::LEGAL_SAFETY_EPS_NM;
use crate::stitch::make_through_via;

/// Number of bounded slide steps in each direction (`±spacing / 4`) along a **Via Fence** contour.
pub(super) const FENCE_SLIDE_STEPS: usize = 8;

// =============================================================================
// Pass 2: Outer-Perimeter Via Fence
// =============================================================================

/// Normalize a closed contour's vertex rotation so its lexicographically smallest `(x, y)`
/// vertex is at index 0, ensuring deterministic arc-length sampling.
pub(super) fn normalize_contour_start(contour: &IntContour<i64>) -> Vec<Point> {
    if contour.is_empty() {
        return Vec::new();
    }
    let mut best_idx = 0usize;
    for i in 1..contour.len() {
        if (contour[i].x, contour[i].y) < (contour[best_idx].x, contour[best_idx].y) {
            best_idx = i;
        }
    }
    let mut pts = Vec::with_capacity(contour.len());
    for i in 0..contour.len() {
        let p = contour[(best_idx + i) % contour.len()];
        pts.push(Point::nm(p.x, p.y));
    }
    pts
}

/// Precomputed arc-length parameterization of a closed polyline loop.
pub(super) struct ClosedLoop {
    pub(super) pts: Vec<Point>,
    cum_len: Vec<f64>,
    pub(super) total_len: f64,
}

impl ClosedLoop {
    pub(super) fn from_contour(contour: &IntContour<i64>) -> Option<Self> {
        let pts = normalize_contour_start(contour);
        if pts.len() < 3 {
            return None;
        }
        let mut cum_len = Vec::with_capacity(pts.len() + 1);
        cum_len.push(0.0);
        let mut total = 0.0;
        for i in 0..pts.len() {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            total += a.distance_nm(b);
            cum_len.push(total);
        }
        if total == 0.0 {
            return None;
        }
        Some(Self {
            pts,
            cum_len,
            total_len: total,
        })
    }

    /// Sample the point at arc-length `s` (wrapped modulo `total_len`).
    pub(super) fn sample(&self, s: f64) -> Point {
        let wrapped = s.rem_euclid(self.total_len);
        // Binary search for edge `lo` with `cum_len[lo] <= wrapped <= cum_len[lo + 1]`.
        let lo = self
            .cum_len
            .partition_point(|&c| c <= wrapped)
            .saturating_sub(1)
            .min(self.pts.len() - 1);
        let a = self.pts[lo];
        let b = self.pts[(lo + 1) % self.pts.len()];
        let seg_start = self.cum_len[lo];
        let seg_len = (self.cum_len[lo + 1] - seg_start).max(1e-9);
        let t = ((wrapped - seg_start) / seg_len).clamp(0.0, 1.0);
        let x = a.x.0 as f64 + t * (b.x.0 - a.x.0) as f64;
        let y = a.y.0 as f64 + t * (b.y.0 - a.y.0) as f64;
        Point::nm(x.round() as i64, y.round() as i64)
    }
}

/// Compute the fence perimeter loops (outer `Edge.Cuts` inset inward, plus optionally
/// interior cutouts offset outward) at the clamped ADR-0010 inset.
pub(super) fn build_fence_loops(
    board: &Board,
    net_id: NetId,
    emi_cfg: &EmiStitchingConfig,
    fence_cfg: &ViaFenceConfig,
) -> Result<Vec<ClosedLoop>, PourError> {
    let via_copper_r = effective_via_copper_radius_nm(board, net_id);
    let min_edge = board.rules.edge_clearance.0.max(0);
    let extra = emi_cfg.extra_clearance.0.max(0);
    // Clamped legal minimum includes safety epsilon so rectangular outlines at exact
    // `legal_min_inset` pass `is_emi_via_legal` without rounding loss.
    let legal_min_inset = min_edge
        .max(extra)
        .saturating_add(via_copper_r)
        .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64 * 2);
    let default_inset = min_edge
        .max(extra)
        .saturating_add(via_copper_r)
        .saturating_add(DEFAULT_VIA_FENCE_EXTRA_INSET.0);
    let inset = fence_cfg
        .perimeter_offset
        .map_or(default_inset, |ov| ov.0.max(legal_min_inset));

    let mut loops = Vec::new();

    // Outer Edge.Cuts perimeter inset inward by `inset`.
    let outer_shapes: IntShapes<i64> = if let Some(ref poly) = board.outline_polygon {
        if let Some(c) = polygon_to_ccw_contour(poly) {
            offset_shapes_inward_conservative(&vec![vec![c]], inset)?
        } else {
            Vec::new()
        }
    } else {
        let shrunk = Rect {
            min: Point::nm(
                board.outline.min.x.0.saturating_add(inset),
                board.outline.min.y.0.saturating_add(inset),
            ),
            max: Point::nm(
                board.outline.max.x.0.saturating_sub(inset),
                board.outline.max.y.0.saturating_sub(inset),
            ),
        };
        match rect_to_ccw_contour(shrunk) {
            Some(c) => vec![vec![c]],
            None => Vec::new(),
        }
    };

    for shape in &outer_shapes {
        if let Some(outer_contour) = shape.first()
            && let Some(lp) = ClosedLoop::from_contour(outer_contour)
        {
            loops.push(lp);
        }
    }

    // Optional interior cutouts offset outward by `inset`.
    if fence_cfg.include_cutouts && !board.cutouts.is_empty() {
        let mut cutout_shapes: IntShapes<i64> = Vec::with_capacity(board.cutouts.len());
        for cutout in &board.cutouts {
            if let Some(c) = polygon_to_ccw_contour(cutout) {
                cutout_shapes.push(vec![c]);
            }
        }
        if !cutout_shapes.is_empty() {
            let expanded = offset_shapes_outward_conservative(&cutout_shapes, inset)?;
            for shape in &expanded {
                if let Some(outer_contour) = shape.first()
                    && let Some(lp) = ClosedLoop::from_contour(outer_contour)
                {
                    loops.push(lp);
                }
            }
        }
    }

    Ok(loops)
}

/// Compute uniform closed-loop subdivision `(station_count, effective_step, max_slide, dedup_r)`
/// for a **Via Fence** perimeter of length `total_len` and target spacing `spacing_f`.
pub(super) fn fence_loop_subdivision(
    total_len: f64,
    spacing_f: f64,
) -> Option<(usize, f64, f64, f64)> {
    let raw_n = (total_len / spacing_f).ceil();
    if !raw_n.is_finite() || raw_n <= 0.0 || raw_n >= (usize::MAX as f64) {
        return None;
    }
    let n = (raw_n as usize).max(1);
    let effective_step = total_len / (n as f64);
    debug_assert!(
        n == 1 || effective_step > spacing_f * 0.5,
        "uniform ceil subdivision invariant violated: n={n} eff={effective_step} spacing={spacing_f}"
    );
    let max_slide = effective_step * 0.25;
    let dedup_r = if n == 1 {
        spacing_f * 0.5
    } else {
        effective_step * 0.5
    };
    Some((n, effective_step, max_slide, dedup_r))
}

/// Deterministic perimeter slide offsets: `0, +step, -step, +2*step, -2*step, ...` up to `±max_slide`.
pub(super) fn fence_slide_deltas(max_slide: f64) -> [f64; 1 + 2 * FENCE_SLIDE_STEPS] {
    let mut slide_deltas = [0.0f64; 1 + 2 * FENCE_SLIDE_STEPS];
    for step in 1..=FENCE_SLIDE_STEPS {
        let d = max_slide * (step as f64) / (FENCE_SLIDE_STEPS as f64);
        slide_deltas[2 * step - 1] = d;
        slide_deltas[2 * step] = -d;
    }
    slide_deltas
}

pub(super) fn run_via_fence_pass(
    ctx: &EmiContext<'_>,
    fence_cfg: &ViaFenceConfig,
    pass_state: &mut EmiPassState,
) -> Result<(), PourError> {
    let EmiContext {
        board,
        tracks,
        target_nets,
        pour_index,
        power_web_index,
        legality,
        config: emi_cfg,
        ..
    } = *ctx;
    if fence_cfg.spacing.0 <= 0 {
        return Ok(());
    }

    let spacing_f = fence_cfg.spacing.0 as f64;
    let extra = emi_cfg.extra_clearance.0.max(0);
    let mut placed = 0usize;

    'outer: for &net_id in target_nets {
        let loops = build_fence_loops(board, net_id, emi_cfg, fence_cfg)?;
        if loops.is_empty() {
            continue;
        }
        for lp in &loops {
            let Some((n, effective_step, max_slide, dedup_r)) =
                fence_loop_subdivision(lp.total_len, spacing_f)
            else {
                continue;
            };

            let slide_deltas = fence_slide_deltas(max_slide);

            for k in 0..n {
                if budget_exhausted(placed, fence_cfg.max_vias)
                    || budget_exhausted(pass_state.newly_placed.len(), emi_cfg.max_vias)
                {
                    break 'outer;
                }

                let s_nom = (k as f64) * effective_step;
                let nominal_pt = lp.sample(s_nom);
                let nom_mask = pour_index.covered_layer_mask(net_id, nominal_pt);

                // If nominal station is already satisfied within `dedup_r` by an existing same-net
                // via or THT pad (covering all poured layers at `nominal_pt` when >= 2, or >= 2
                // poured layers when `nominal_pt` sits in a local gap), skip without sliding.
                let nom_satisfied = if nom_mask.count() >= 2 {
                    has_same_net_contact_within(
                        board,
                        net_id,
                        nominal_pt,
                        &pass_state.vias,
                        legality,
                        &pass_state.dynamic,
                        &pass_state.contact_masks,
                        dedup_r,
                        |m| m.contains_all(&nom_mask),
                    )
                } else {
                    has_same_net_contact_within(
                        board,
                        net_id,
                        nominal_pt,
                        &pass_state.vias,
                        legality,
                        &pass_state.dynamic,
                        &pass_state.contact_masks,
                        dedup_r,
                        |m| m.count() >= 2,
                    )
                };
                if nom_satisfied {
                    continue;
                }

                // Try nominal position, then bounded `±effective_step / 4` local slide along the
                // perimeter.
                for &delta in &slide_deltas {
                    let (pt, pt_mask) = if delta == 0.0 {
                        (nominal_pt, nom_mask.clone())
                    } else {
                        let p = lp.sample(s_nom + delta);
                        (p, pour_index.covered_layer_mask(net_id, p))
                    };

                    if pt_mask.count() < 2 {
                        continue;
                    }
                    if delta != 0.0
                        && has_same_net_contact_within(
                            board,
                            net_id,
                            pt,
                            &pass_state.vias,
                            legality,
                            &pass_state.dynamic,
                            &pass_state.contact_masks,
                            dedup_r,
                            |m| m.contains_all(&pt_mask),
                        )
                    {
                        continue;
                    }
                    if !legality.is_via_legal_indexed(
                        board,
                        net_id,
                        pt,
                        crate::legality::IndexedCopperView {
                            tracks,
                            vias: &pass_state.vias,
                            dynamic: &pass_state.dynamic,
                        },
                        extra,
                    ) {
                        continue;
                    }
                    if !power_web_index.is_safe(
                        board,
                        net_id,
                        pt,
                        &pass_state.vias,
                        pass_state.base_vias_len,
                        legality,
                        &pass_state.dynamic,
                    ) {
                        continue;
                    }

                    if let Some(via) = make_through_via(board, net_id, pt) {
                        pass_state.record_via(via, pt_mask, EmiPassKind::Fence);
                        placed += 1;
                    }
                    break;
                }
            }
        }
    }

    Ok(())
}
