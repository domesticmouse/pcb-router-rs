//! EMI and return-path **Stitching Via** policies (ADR-0010).
//!
//! Executes strictly best-effort after baseline connectivity & large-island stitching
//! (ADR-0008/ADR-0009) and before the final `pcb-pour` pass in fixed descending
//! electrical-value order:
//! 1. **Return-Path Vias** near layer-transitioning signal **Through-Vias** (enabled by default)
//! 2. Outer-perimeter **Via Fence** (optionally including interior cutouts; opt-in)
//! 3. Periodic stitching grid (`GridPattern::Staggered` default, `Orthogonal` optional; opt-in)
//! 4. Sparse-board **Stitching Via** floor (`min_vias = 4`, `min_spacing = 5.0 mm`; enabled by default)
//!
//! Every candidate enforces exact DRC legality (with optional `extra_clearance`),
//! same-net via/THT deduplication, multi-layer same-net pour coverage, and a hard
//! `foreign_zone.min_thickness` **Anti-Pad** web check on foreign `LayerRole::Power`
//! layers.

mod fence;
mod index;
mod return_path;
mod sparse_floor;
#[cfg(test)]
mod tests;

use std::cmp::Reverse;
use std::collections::HashSet;

use i_overlay::i_shape::int::shape::IntShapes;
use pcb_core::{Board, FilledZoneKind, LayerId, NetId, Point, Track, Via};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::config::{EmiStitchingConfig, GridPattern, StitchGridConfig};
use crate::legality::{DynamicCopperIndex, StaticLegalityIndex};
use crate::stitch::make_through_via;
use crate::{PourError, PourResult};

use fence::run_via_fence_pass;
use index::{
    ContactMaskTable, ForeignPowerZoneIndex, LayerMask, NetPourIndex, has_same_net_contact_within,
};
use return_path::run_return_path_pass;
use sparse_floor::run_sparse_floor_pass;

/// Originating EMI pass for a placed **Stitching Via** so post-pruning telemetry stays exact.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum EmiPassKind {
    ReturnPath,
    Fence,
    Grid,
    SparseFloor,
}

/// Newly placed EMI **Stitching Via** tagged with its originating pass.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct TaggedEmiVia {
    pub(crate) via: Via,
    pub(crate) pass: EmiPassKind,
}

/// Outcome of running EMI and return-path stitching passes.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct EmiStitchOutcome {
    /// **Return-Path Vias** placed in Pass 1.
    pub(crate) return_path_vias: usize,
    /// **Via Fence** vias placed in Pass 2.
    pub(crate) fence_vias: usize,
    /// Periodic stitching grid vias placed in Pass 3.
    pub(crate) grid_vias: usize,
    /// Sparse-board stitching floor vias placed in Pass 4.
    pub(crate) sparse_floor_vias: usize,
}

impl EmiStitchOutcome {
    /// Total EMI **Stitching Vias** placed across all enabled passes.
    #[cfg(test)]
    pub(crate) const fn total_placed(&self) -> usize {
        self.return_path_vias + self.fence_vias + self.grid_vias + self.sparse_floor_vias
    }

    /// Tally per-pass counts from a final committed slice of [`TaggedEmiVia`]s.
    pub(crate) fn from_tagged(placed: &[TaggedEmiVia]) -> Self {
        let mut out = Self::default();
        for item in placed {
            match item.pass {
                EmiPassKind::ReturnPath => out.return_path_vias += 1,
                EmiPassKind::Fence => out.fence_vias += 1,
                EmiPassKind::Grid => out.grid_vias += 1,
                EmiPassKind::SparseFloor => out.sparse_floor_vias += 1,
            }
        }
        out
    }
}

/// Mutable state threaded through the three sequential EMI stitching passes.
struct EmiPassState {
    vias: Vec<Via>,
    base_vias_len: usize,
    dynamic: DynamicCopperIndex,
    contact_masks: ContactMaskTable,
    newly_placed: Vec<TaggedEmiVia>,
}

impl EmiPassState {
    fn record_via(&mut self, via: Via, covered_mask: LayerMask, pass: EmiPassKind) {
        let vi = self.vias.len();
        self.vias.push(via.clone());
        self.dynamic.push_via(vi, &self.vias[vi]);
        self.contact_masks.via_masks.push(covered_mask);
        self.newly_placed.push(TaggedEmiVia { via, pass });
    }
}

/// Run all enabled EMI stitching passes in fixed ADR-0010 order:
/// (1) **Return-Path Vias** → (2) **Via Fence** → (3) Periodic stitching grid →
/// (4) Sparse-board **Stitching Via** floor.
///
/// Leaves `base_vias` unmodified and returns newly placed full-stackup **Through-Vias** tagged
/// with their originating pass so callers can gate connectivity before committing.
pub(crate) fn run_emi_stitching_tagged(
    board: &Board,
    pour: &PourResult,
    tracks: &[Track],
    base_vias: &[Via],
    config: &EmiStitchingConfig,
    legality: &StaticLegalityIndex,
    via_substrate: &IntShapes<i64>,
) -> Result<Vec<TaggedEmiVia>, PourError> {
    if !config.is_enabled() {
        return Ok(Vec::new());
    }
    if config.max_vias == Some(0) {
        return Ok(Vec::new());
    }

    let target_nets = resolve_target_nets(board, pour, config);
    if target_nets.is_empty() {
        return Ok(Vec::new());
    }

    let pour_index = NetPourIndex::build(board, pour, &target_nets);
    let power_web_index = ForeignPowerZoneIndex::build(board, pour);
    let ctx = EmiContext {
        board,
        pour,
        tracks,
        target_nets: &target_nets,
        pour_index: &pour_index,
        power_web_index: &power_web_index,
        legality,
        via_substrate,
        config,
    };

    let contact_masks = ContactMaskTable::build(board, base_vias, &pour_index);
    let dynamic = DynamicCopperIndex::new(board, tracks, base_vias);
    let mut pass_state = EmiPassState {
        vias: base_vias.to_vec(),
        base_vias_len: base_vias.len(),
        dynamic,
        contact_masks,
        newly_placed: Vec::new(),
    };

    // Pass 1: Return-Path Vias
    if let Some(ref rp_cfg) = config.return_path {
        run_return_path_pass(&ctx, rp_cfg, &mut pass_state);
    }

    // Pass 2: Outer-perimeter Via Fence (optionally including cutouts)
    if let Some(ref fence_cfg) = config.edge_fence
        && !budget_exhausted(pass_state.newly_placed.len(), config.max_vias)
    {
        run_via_fence_pass(&ctx, fence_cfg, &mut pass_state)?;
    }

    // Pass 3: Periodic stitching grid
    if let Some(ref grid_cfg) = config.grid
        && !budget_exhausted(pass_state.newly_placed.len(), config.max_vias)
    {
        run_stitch_grid_pass(&ctx, grid_cfg, &mut pass_state);
    }

    // Pass 4: Sparse-board Stitching Via floor
    if let Some(ref floor_cfg) = config.sparse_floor
        && !budget_exhausted(pass_state.newly_placed.len(), config.max_vias)
    {
        run_sparse_floor_pass(&ctx, floor_cfg, &mut pass_state)?;
    }

    Ok(pass_state.newly_placed)
}

/// Shared read-only context for the sequential EMI stitching passes.
struct EmiContext<'a> {
    board: &'a Board,
    pour: &'a PourResult,
    tracks: &'a [Track],
    target_nets: &'a [NetId],
    pour_index: &'a NetPourIndex<'a>,
    power_web_index: &'a ForeignPowerZoneIndex<'a>,
    legality: &'a StaticLegalityIndex,
    via_substrate: &'a IntShapes<i64>,
    config: &'a EmiStitchingConfig,
}

#[inline]
fn budget_exhausted(placed: usize, cap: Option<usize>) -> bool {
    cap.is_some_and(|limit| placed >= limit)
}

/// Resolve eligible target nets for EMI stitching:
/// - Default (`target_nets: None`): every net with poured **Filled Copper Zones** on `>= 2`
///   distinct valid copper layers.
/// - Allowlist (`target_nets: Some(names)`): intersection of allowlisted net names with the
///   `>= 2` distinct poured-layer nets.
///
/// Returned in deterministic `(Reverse(max_zone_priority), net_id)` order.
fn resolve_target_nets(
    board: &Board,
    pour: &PourResult,
    config: &EmiStitchingConfig,
) -> Vec<NetId> {
    let valid_layers: FxHashSet<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut layers_by_net: FxHashMap<NetId, FxHashSet<LayerId>> = FxHashMap::default();

    for zone in &pour.zones {
        if zone.kind != FilledZoneKind::Pour || !valid_layers.contains(&zone.layer) {
            continue;
        }
        if zone.polygons.iter().any(|p| p.is_valid()) {
            layers_by_net
                .entry(zone.net)
                .or_default()
                .insert(zone.layer);
        }
    }

    let allowlist: Option<HashSet<&str>> = config
        .target_nets
        .as_ref()
        .map(|names| names.iter().map(String::as_str).collect());

    let mut max_prio: FxHashMap<NetId, u32> = FxHashMap::default();
    for z in &board.zones {
        max_prio
            .entry(z.net)
            .and_modify(|p| *p = (*p).max(z.priority))
            .or_insert(z.priority);
    }

    let mut eligible: Vec<NetId> = layers_by_net
        .into_iter()
        .filter(|(_, layers)| layers.len() >= 2)
        .map(|(net, _)| net)
        .filter(|&net_id| {
            let Some(ref allowed) = allowlist else {
                return true;
            };
            board
                .nets
                .iter()
                .find(|n| n.id == net_id)
                .is_some_and(|net| allowed.contains(net.name.as_str()))
        })
        .collect();

    eligible.sort_by_key(|&net_id| (Reverse(max_prio.get(&net_id).copied().unwrap_or(0)), net_id));
    eligible
}

// =============================================================================
// Pass 3: Periodic Stitching Grid
// =============================================================================

fn run_stitch_grid_pass(
    ctx: &EmiContext<'_>,
    grid_cfg: &StitchGridConfig,
    pass_state: &mut EmiPassState,
) {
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
    if grid_cfg.pitch.0 <= 0 || grid_cfg.max_vias == Some(0) {
        return;
    }

    let pitch = grid_cfg.pitch.0;
    let half_pitch = pitch / 2;
    let dedup_r = (pitch as f64) * 0.5;
    let extra = emi_cfg.extra_clearance.0.max(0);

    let ox = board.outline.min.x.0;
    let oy = board.outline.min.y.0;
    let max_x = board.outline.max.x.0;
    let max_y = board.outline.max.y.0;
    let mut placed = 0usize;

    let Ok(pitch_step) = usize::try_from(pitch) else {
        return;
    };
    'outer: for &net_id in target_nets {
        for (row, y) in (oy..=max_y).step_by(pitch_step).enumerate() {
            let x_offset = match grid_cfg.pattern {
                GridPattern::Orthogonal => 0,
                GridPattern::Staggered if row % 2 != 0 => half_pitch,
                GridPattern::Staggered => 0,
            };
            let start_x = ox.saturating_add(x_offset);
            for x in (start_x..=max_x).step_by(pitch_step) {
                if budget_exhausted(placed, grid_cfg.max_vias)
                    || budget_exhausted(pass_state.newly_placed.len(), emi_cfg.max_vias)
                {
                    break 'outer;
                }

                let pt = Point::nm(x, y);
                let pt_mask = pour_index.covered_layer_mask(net_id, pt);
                // Strict skip on blocked lattice points (no sliding).
                if pt_mask.count() >= 2
                    && !has_same_net_contact_within(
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
                    && legality.is_via_legal_indexed(
                        board,
                        net_id,
                        pt,
                        crate::legality::IndexedCopperView {
                            tracks,
                            vias: &pass_state.vias,
                            dynamic: &pass_state.dynamic,
                        },
                        extra,
                    )
                    && power_web_index.is_safe(
                        board,
                        net_id,
                        pt,
                        &pass_state.vias,
                        pass_state.base_vias_len,
                        legality,
                        &pass_state.dynamic,
                    )
                    && let Some(via) = make_through_via(board, net_id, pt)
                {
                    pass_state.record_via(via, pt_mask, EmiPassKind::Grid);
                    placed += 1;
                }
            }
        }
    }
}
