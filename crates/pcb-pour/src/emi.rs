//! Optional EMI and return-path **Stitching Via** policies (ADR-0010).
//!
//! Executes strictly best-effort after baseline connectivity & large-island stitching
//! (ADR-0008/ADR-0009) and before the final `pcb-pour` pass in fixed descending
//! electrical-value order:
//! 1. **Return-Path Vias** near layer-transitioning signal **Through-Vias**
//! 2. Outer-perimeter **Via Fence** (optionally including interior cutouts)
//! 3. Periodic stitching grid (`GridPattern::Staggered` default, `Orthogonal` optional)
//!
//! Every candidate enforces exact DRC legality (with optional `extra_clearance_nm`),
//! same-net via/THT deduplication, multi-layer same-net pour coverage, and a hard
//! `foreign_zone.min_thickness` **Anti-Pad** web check on foreign `LayerRole::Power`
//! layers.

use std::cmp::Reverse;
use std::collections::HashSet;
use std::f64::consts::PI;
use std::ops::ControlFlow;

use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::distance::point_to_segment_distance_nm;
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{Board, FilledZoneKind, LayerId, LayerRole, NetId, Nm, Point, Rect, Track, Via};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::config::{
    DEFAULT_VIA_FENCE_EXTRA_INSET_NM, EmiStitchingConfig, GridPattern, ReturnPathStitchConfig,
    StitchGridConfig, ViaFenceConfig,
};
use crate::connectivity::{
    CONTACT_EPS_NM, pad_connectivity_bbox, pad_touches_zone_poly, via_connectivity_bbox,
    via_touches_zone_poly,
};
use crate::geom::{
    CIRCLE_SIDES, circumscribed_radius, offset_shapes_inward_conservative,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, rect_to_ccw_contour,
};
use crate::legality::{DynamicCopperIndex, LEGAL_SAFETY_EPS_NM, StaticLegalityIndex};
use crate::stitch::make_through_via;
use crate::{PourError, PourResult};

/// Contact epsilon (in nm) for checking whether a track connects to a signal **Through-Via**.
const TRACK_VIA_CONTACT_EPS_NM: f64 = 16.0;

/// Radial ring step (in nm) used when searching for the closest legal **Return-Path Via** site.
const RETURN_PATH_RING_STEP_NM: i64 = 100_000;

/// Angular samples per concentric ring during **Return-Path Via** placement.
const RETURN_PATH_ANGLE_SAMPLES: usize = 32;

/// Number of bounded slide steps in each direction (`±spacing / 4`) along a **Via Fence** contour.
const FENCE_SLIDE_STEPS: usize = 8;

/// Originating EMI pass for a placed **Stitching Via** so post-pruning telemetry stays exact.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum EmiPassKind {
    ReturnPath,
    Fence,
    Grid,
}

/// Newly placed EMI **Stitching Via** tagged with its originating pass.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct TaggedEmiVia {
    pub(crate) via: Via,
    pub(crate) pass: EmiPassKind,
}

/// Outcome of running optional EMI and return-path stitching passes.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct EmiStitchOutcome {
    /// **Return-Path Vias** placed in Pass 1.
    pub(crate) return_path_vias: usize,
    /// **Via Fence** vias placed in Pass 2.
    pub(crate) fence_vias: usize,
    /// Periodic stitching grid vias placed in Pass 3.
    pub(crate) grid_vias: usize,
}

impl EmiStitchOutcome {
    /// Total EMI **Stitching Vias** placed across all enabled passes.
    #[cfg(test)]
    pub(crate) const fn total_placed(&self) -> usize {
        self.return_path_vias + self.fence_vias + self.grid_vias
    }

    /// Tally per-pass counts from a final committed slice of [`TaggedEmiVia`]s.
    pub(crate) fn from_tagged(placed: &[TaggedEmiVia]) -> Self {
        let mut out = Self::default();
        for item in placed {
            match item.pass {
                EmiPassKind::ReturnPath => out.return_path_vias += 1,
                EmiPassKind::Fence => out.fence_vias += 1,
                EmiPassKind::Grid => out.grid_vias += 1,
            }
        }
        out
    }
}

/// Compact copper-layer bitset indexed by board stackup position (`0..board.layers.len()`).
///
/// Stores layers `0..64` inline with zero heap allocation and falls back to `high` words for
/// boards with more than 64 copper layers.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct LayerMask {
    low: u64,
    high: Vec<u64>,
}

impl LayerMask {
    #[inline]
    fn insert(&mut self, layer_idx: usize) {
        if layer_idx < 64 {
            self.low |= 1u64 << layer_idx;
        } else {
            let bit_idx = layer_idx - 64;
            let word = bit_idx / 64;
            let bit = bit_idx % 64;
            if self.high.len() <= word {
                self.high.resize(word + 1, 0);
            }
            self.high[word] |= 1u64 << bit;
        }
    }

    #[inline]
    fn count(&self) -> usize {
        self.low.count_ones() as usize
            + self
                .high
                .iter()
                .map(|w| w.count_ones() as usize)
                .sum::<usize>()
    }

    #[inline]
    fn intersects(&self, other: &Self) -> bool {
        if (self.low & other.low) != 0 {
            return true;
        }
        self.high
            .iter()
            .zip(other.high.iter())
            .any(|(&a, &b)| (a & b) != 0)
    }

    #[inline]
    fn contains_all(&self, required: &Self) -> bool {
        if (self.low & required.low) != required.low {
            return false;
        }
        for (i, &req_w) in required.high.iter().enumerate() {
            if (self.high.get(i).copied().unwrap_or(0) & req_w) != req_w {
                return false;
            }
        }
        true
    }
}

/// Precomputed live-pour **Electrical Contact** layer masks for baseline + newly placed vias and
/// baseline **Through-Hole Pads (THT)**.
struct ContactMaskTable {
    via_masks: Vec<LayerMask>,
    pad_masks: Vec<LayerMask>,
}

impl ContactMaskTable {
    fn build(board: &Board, base_vias: &[Via], pour_index: &NetPourIndex<'_>) -> Self {
        let eps = Nm(CONTACT_EPS_NM.ceil() as i64);

        let mut via_masks = Vec::with_capacity(base_vias.len());
        for via in base_vias {
            let mut mask = LayerMask::default();
            if pour_index.is_valid_layer(via.start_layer)
                && pour_index.is_valid_layer(via.end_layer)
                && let Some(layers) = pour_index.by_net.get(&via.net)
            {
                let via_bb = via_connectivity_bbox(via, eps);
                for (&layer_id, layer_polys) in layers {
                    if !via.spans_layer(layer_id) {
                        continue;
                    }
                    if layer_polys.polys.iter().any(|(ipoly, bb)| {
                        bb.expand(eps).intersects(via_bb)
                            && via_touches_zone_poly(via, via_bb, layer_id, ipoly)
                    }) {
                        mask.insert(layer_polys.layer_idx);
                    }
                }
            }
            via_masks.push(mask);
        }

        let mut pad_masks = Vec::with_capacity(board.pads.len());
        for pad in &board.pads {
            let mut mask = LayerMask::default();
            if pad.drill.is_some()
                && let Some(net_id) = pad.net
                && let Some(layers) = pour_index.by_net.get(&net_id)
            {
                let pad_bb = pad_connectivity_bbox(pad, eps);
                for (&layer_id, layer_polys) in layers {
                    if layer_polys.polys.iter().any(|(ipoly, bb)| {
                        bb.expand(eps).intersects(pad_bb)
                            && pad_touches_zone_poly(pad, pad_bb, layer_id, ipoly)
                    }) {
                        mask.insert(layer_polys.layer_idx);
                    }
                }
            }
            pad_masks.push(mask);
        }

        Self {
            via_masks,
            pad_masks,
        }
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

/// Run all enabled optional EMI stitching passes in fixed ADR-0010 order:
/// (1) **Return-Path Vias** → (2) **Via Fence** → (3) Periodic stitching grid.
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
        tracks,
        target_nets: &target_nets,
        pour_index: &pour_index,
        power_web_index: &power_web_index,
        legality,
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

    Ok(pass_state.newly_placed)
}

/// Shared read-only context for the three sequential EMI stitching passes.
struct EmiContext<'a> {
    board: &'a Board,
    tracks: &'a [Track],
    target_nets: &'a [NetId],
    pour_index: &'a NetPourIndex<'a>,
    power_web_index: &'a ForeignPowerZoneIndex<'a>,
    legality: &'a StaticLegalityIndex,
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

/// Indexed polygons on a single poured layer alongside its stackup position.
struct LayerPourPolys<'a> {
    layer_idx: usize,
    polys: Vec<(IndexedFilledPolygon<'a>, Rect)>,
}

/// Indexed poured **Filled Copper Zones** per target net and layer for fast containment
/// and neighborhood queries.
struct NetPourIndex<'a> {
    /// Stackup index lookup for valid board layers.
    layer_idx_map: FxHashMap<LayerId, usize>,
    /// `by_net[net_id]` maps `LayerId` -> indexed polygons + bounding boxes on that layer.
    by_net: FxHashMap<NetId, FxHashMap<LayerId, LayerPourPolys<'a>>>,
}

impl<'a> NetPourIndex<'a> {
    fn build(board: &Board, pour: &'a PourResult, target_nets: &[NetId]) -> Self {
        let layer_idx_map: FxHashMap<LayerId, usize> = board
            .layers
            .iter()
            .enumerate()
            .map(|(i, l)| (l.id, i))
            .collect();
        let target_set: FxHashSet<NetId> = target_nets.iter().copied().collect();
        let mut by_net: FxHashMap<NetId, FxHashMap<LayerId, LayerPourPolys<'a>>> =
            FxHashMap::default();

        for zone in &pour.zones {
            let Some(&layer_idx) = layer_idx_map.get(&zone.layer) else {
                continue;
            };
            if zone.kind != FilledZoneKind::Pour || !target_set.contains(&zone.net) {
                continue;
            }
            for poly in &zone.polygons {
                if !poly.is_valid() {
                    continue;
                }
                let ipoly = IndexedFilledPolygon::new(poly);
                if let Some(bb) = ipoly.bbox() {
                    by_net
                        .entry(zone.net)
                        .or_default()
                        .entry(zone.layer)
                        .or_insert_with(|| LayerPourPolys {
                            layer_idx,
                            polys: Vec::new(),
                        })
                        .polys
                        .push((ipoly, bb));
                }
            }
        }

        Self {
            layer_idx_map,
            by_net,
        }
    }

    #[inline]
    fn is_valid_layer(&self, layer: LayerId) -> bool {
        self.layer_idx_map.contains_key(&layer)
    }

    #[inline]
    fn layer_index(&self, layer: LayerId) -> Option<usize> {
        self.layer_idx_map.get(&layer).copied()
    }

    /// Returns `true` if `net_id` has a poured polygon on `layer` containing `pt`.
    #[cfg(test)]
    fn contains_on_layer(&self, net_id: NetId, layer: LayerId, pt: Point) -> bool {
        let Some(layers) = self.by_net.get(&net_id) else {
            return false;
        };
        let Some(layer_polys) = layers.get(&layer) else {
            return false;
        };
        layer_polys
            .polys
            .iter()
            .any(|(ipoly, bb)| bb.contains_point(pt) && ipoly.contains_point(pt))
    }

    /// Returns the bitset of stackup layers on which `net_id` has a poured polygon containing `pt`.
    fn covered_layer_mask(&self, net_id: NetId, pt: Point) -> LayerMask {
        let mut mask = LayerMask::default();
        let Some(layers) = self.by_net.get(&net_id) else {
            return mask;
        };
        for layer_polys in layers.values() {
            if layer_polys
                .polys
                .iter()
                .any(|(ipoly, bb)| bb.contains_point(pt) && ipoly.contains_point(pt))
            {
                mask.insert(layer_polys.layer_idx);
            }
        }
        mask
    }

    /// Returns the number of distinct layers on which `net_id` has a poured polygon
    /// containing `pt`.
    #[cfg(test)]
    fn covered_layer_count(&self, net_id: NetId, pt: Point) -> usize {
        self.covered_layer_mask(net_id, pt).count()
    }

    /// Returns `true` if `net_id` has any poured polygon on `layer` whose bounding box
    /// inflated by `margin_nm` contains `pt`.
    fn has_pour_near_on_layer(
        &self,
        net_id: NetId,
        layer: LayerId,
        pt: Point,
        margin_nm: i64,
    ) -> bool {
        let Some(layers) = self.by_net.get(&net_id) else {
            return false;
        };
        let Some(layer_polys) = layers.get(&layer) else {
            return false;
        };
        let m = Nm(margin_nm.max(0));
        layer_polys
            .polys
            .iter()
            .any(|(_, bb)| bb.expand(m).contains_point(pt))
    }
}

/// Pre-indexed **Filled Copper Zones** on `LayerRole::Power` layers for enforcing the hard
/// `foreign_zone.min_thickness` **Anti-Pad** web check (ADR-0010).
struct PowerZoneRecord<'a> {
    layer: LayerId,
    net: NetId,
    clearance_nm: i64,
    min_thickness_nm: i64,
    polys: Vec<(IndexedFilledPolygon<'a>, Rect)>,
}

struct ForeignPowerZoneIndex<'a> {
    zones: Vec<PowerZoneRecord<'a>>,
}

impl<'a> ForeignPowerZoneIndex<'a> {
    fn build(board: &Board, pour: &'a PourResult) -> Self {
        let power_layers: FxHashSet<LayerId> = board
            .layers
            .iter()
            .filter(|l| l.role == LayerRole::Power)
            .map(|l| l.id)
            .collect();

        if power_layers.is_empty() {
            return Self { zones: Vec::new() };
        }

        // Resolve conservative `(max clearance, max min_thickness)` per `(layer, net)` from
        // declared ZoneOutlines on `LayerRole::Power` layers.
        let mut rules_by_layer_net: FxHashMap<(LayerId, NetId), (i64, i64)> = FxHashMap::default();
        for z in &board.zones {
            if !power_layers.contains(&z.layer) {
                continue;
            }
            rules_by_layer_net
                .entry((z.layer, z.net))
                .and_modify(|(clr, min_t)| {
                    *clr = (*clr).max(z.clearance.0.max(0));
                    *min_t = (*min_t).max(z.min_thickness.0.max(0));
                })
                .or_insert((z.clearance.0.max(0), z.min_thickness.0.max(0)));
        }

        let mut zones = Vec::new();
        for fz in &pour.zones {
            if fz.kind != FilledZoneKind::Pour || !power_layers.contains(&fz.layer) {
                continue;
            }
            let (clr, min_t) = rules_by_layer_net
                .get(&(fz.layer, fz.net))
                .copied()
                .unwrap_or_else(|| {
                    (
                        fz.clearance.map_or(board.rules.clearance.0, |c| c.0).max(0),
                        board.rules.effective_min_trace_width().0.max(0),
                    )
                });
            let mut polys = Vec::new();
            for poly in &fz.polygons {
                if !poly.is_valid() {
                    continue;
                }
                let ipoly = IndexedFilledPolygon::new(poly);
                if let Some(bb) = ipoly.bbox() {
                    polys.push((ipoly, bb));
                }
            }
            if !polys.is_empty() {
                zones.push(PowerZoneRecord {
                    layer: fz.layer,
                    net: fz.net,
                    clearance_nm: clr,
                    min_thickness_nm: min_t,
                    polys,
                });
            }
        }

        Self { zones }
    }

    /// Hard ADR-0010 Anti-Pad web check: returns `true` iff placing a full-stackup
    /// **Through-Via** of `cand_net` at `pos` does NOT leave less than
    /// `foreign_zone.min_thickness` of copper web against any existing foreign **Anti-Pad**,
    /// boundary, or earlier newly-placed EMI via **Anti-Pad** on any foreign
    /// `LayerRole::Power` zone.
    #[expect(clippy::too_many_arguments)]
    fn is_safe(
        &self,
        board: &Board,
        cand_net: NetId,
        pos: Point,
        vias: &[Via],
        base_vias_len: usize,
        legality: &StaticLegalityIndex,
        dynamic: &DynamicCopperIndex,
    ) -> bool {
        if self.zones.is_empty() {
            return true;
        }

        let cand_copper_r = (board.rules.via_diameter.max(board.rules.via_drill).0 + 1) / 2;

        for pz in &self.zones {
            if pz.net == cand_net {
                continue;
            }

            let eff_clr = legality
                .net_clearances()
                .effective_clearance(Some(pz.net), Some(cand_net))
                .0
                .max(pz.clearance_nm);
            // Match filler.rs's outward-conservative circumscribed Anti-Pad radius.
            let cand_antipad_r_nm =
                circumscribed_radius(cand_copper_r.saturating_add(eff_clr), CIRCLE_SIDES);
            let cand_antipad_r = cand_antipad_r_nm as f64;
            let min_web = pz.min_thickness_nm as f64;
            let check_radius_nm = cand_antipad_r_nm
                .saturating_add(pz.min_thickness_nm)
                .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64);
            let check_radius_f = cand_antipad_r + min_web + LEGAL_SAFETY_EPS_NM;

            let mut interacts_with_zone = false;

            for (ipoly, bb) in &pz.polys {
                if !bb.expand(Nm(check_radius_nm)).contains_point(pos) {
                    continue;
                }

                let inside = ipoly.contains_point(pos);
                let query = Rect::new(
                    Point::nm(
                        pos.x.0.saturating_sub(check_radius_nm),
                        pos.y.0.saturating_sub(check_radius_nm),
                    ),
                    Point::nm(
                        pos.x.0.saturating_add(check_radius_nm),
                        pos.y.0.saturating_add(check_radius_nm),
                    ),
                );

                let threshold = if inside {
                    check_radius_f
                } else {
                    cand_antipad_r + LEGAL_SAFETY_EPS_NM
                };

                let too_close = ipoly
                    .query_all_edges_while(query, |edge| {
                        if point_to_segment_distance_nm(pos, edge) < threshold {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break();

                if too_close {
                    return false;
                }
                if inside {
                    interacts_with_zone = true;
                }
            }

            // Also enforce the `min_thickness` web check against every earlier newly-placed
            // EMI via (which has not yet been punched into `pour.zones`), queried via
            // `DynamicCopperIndex` filtered to `via_idx >= base_vias_len`.
            if interacts_with_zone {
                let max_other_clr = legality.max_board_clr().max(pz.clearance_nm);
                let max_other_antipad_r = circumscribed_radius(
                    dynamic.max_via_copper_r().saturating_add(max_other_clr),
                    CIRCLE_SIDES,
                );
                let via_query_r = cand_antipad_r_nm
                    .saturating_add(max_other_antipad_r)
                    .saturating_add(pz.min_thickness_nm)
                    .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64);
                let via_query = Rect::new(pos, pos).expand(Nm(via_query_r));
                let pinched = dynamic
                    .query_vias_while(via_query, |vi| {
                        let idx = vi as usize;
                        if idx < base_vias_len {
                            return ControlFlow::Continue(());
                        }
                        let other = &vias[idx];
                        if other.net == pz.net || !other.spans_layer(pz.layer) {
                            return ControlFlow::Continue(());
                        }
                        let other_copper_r = (other.diameter.max(other.drill).0 + 1) / 2;
                        let other_clr = legality
                            .net_clearances()
                            .effective_clearance(Some(pz.net), Some(other.net))
                            .0
                            .max(pz.clearance_nm);
                        let other_antipad_r = circumscribed_radius(
                            other_copper_r.saturating_add(other_clr),
                            CIRCLE_SIDES,
                        ) as f64;
                        let req_dist =
                            cand_antipad_r + other_antipad_r + min_web + LEGAL_SAFETY_EPS_NM;
                        if pos.distance_nm(other.position) < req_dist {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break();
                if pinched {
                    return false;
                }
            }
        }

        true
    }
}

/// Returns `true` if any existing same-net (`net_id`) via or **Through-Hole Pad (THT)**
/// lies strictly within `dedup_radius_nm` **Centerline Distance** of `pos` AND its precomputed
/// live-pour **Electrical Contact** `LayerMask` satisfies `predicate`.
#[expect(clippy::too_many_arguments)]
fn has_same_net_contact_within(
    board: &Board,
    net_id: NetId,
    pos: Point,
    vias: &[Via],
    legality: &StaticLegalityIndex,
    dynamic: &DynamicCopperIndex,
    contact_masks: &ContactMaskTable,
    dedup_radius_nm: f64,
    predicate: impl Fn(&LayerMask) -> bool,
) -> bool {
    if dedup_radius_nm <= 0.0 || !dedup_radius_nm.is_finite() {
        return false;
    }
    let query = Rect::new(pos, pos).expand(Nm(dedup_radius_nm.ceil() as i64));

    if dynamic
        .query_vias_while(query, |vi| {
            let idx = vi as usize;
            let via = &vias[idx];
            if via.net == net_id
                && pos.distance_nm(via.position) < dedup_radius_nm
                && predicate(&contact_masks.via_masks[idx])
            {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        })
        .is_break()
    {
        return true;
    }

    legality
        .pad_tree()
        .query_while(query, |pi| {
            let idx = pi as usize;
            let pad = &board.pads[idx];
            if pad.net == Some(net_id)
                && pad.drill.is_some()
                && pos.distance_nm(pad.position) < dedup_radius_nm
                && predicate(&contact_masks.pad_masks[idx])
            {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        })
        .is_break()
}

// =============================================================================
// Pass 1: Return-Path Vias
// =============================================================================

/// Compute the adjacent reference pour layer(s) of `ref_net` for signal layer at stackup
/// index `sig_idx` near `pos` (within `search_margin_nm`).
fn adjacent_reference_layers(
    board: &Board,
    pour_index: &NetPourIndex<'_>,
    ref_net: NetId,
    sig_idx: usize,
    pos: Point,
    search_margin_nm: i64,
) -> Vec<LayerId> {
    let n = board.layers.len();
    let mut immediate = Vec::new();
    if sig_idx > 0 {
        let l = board.layers[sig_idx - 1].id;
        if pour_index.has_pour_near_on_layer(ref_net, l, pos, search_margin_nm) {
            immediate.push(l);
        }
    }
    if sig_idx + 1 < n {
        let l = board.layers[sig_idx + 1].id;
        if pour_index.has_pour_near_on_layer(ref_net, l, pos, search_margin_nm) {
            immediate.push(l);
        }
    }
    if !immediate.is_empty() {
        return immediate;
    }

    // Coplanar reference pour on the signal layer itself (e.g., B.Cu GND pour when In2.Cu
    // is a foreign power plane).
    let self_layer = board.layers[sig_idx].id;
    if pour_index.has_pour_near_on_layer(ref_net, self_layer, pos, search_margin_nm) {
        return vec![self_layer];
    }

    // Fallback: nearest stackup layer(s) carrying `ref_net` pour near `pos`.
    let mut best_dist = usize::MAX;
    let mut nearest = Vec::new();
    for (idx, layer) in board.layers.iter().enumerate() {
        if idx == sig_idx {
            continue;
        }
        if !pour_index.has_pour_near_on_layer(ref_net, layer.id, pos, search_margin_nm) {
            continue;
        }
        let d = idx.abs_diff(sig_idx);
        if d < best_dist {
            best_dist = d;
            nearest.clear();
            nearest.push(layer.id);
        } else if d == best_dist {
            nearest.push(layer.id);
        }
    }
    nearest
}

fn run_return_path_pass(
    ctx: &EmiContext<'_>,
    rp_cfg: &ReturnPathStitchConfig,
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
    } = *ctx;
    let (Some(top_layer), Some(bottom_layer)) = (board.top_layer(), board.bottom_layer()) else {
        return;
    };

    // Index tracks by net for fast lookup of tracks touching each signal Through-Via.
    let mut tracks_by_net: FxHashMap<NetId, Vec<&Track>> = FxHashMap::default();
    for tr in tracks {
        tracks_by_net.entry(tr.net).or_default().push(tr);
    }

    struct ReturnPathTask {
        sig_pos: Point,
        sig_net: NetId,
        sig_copper_r: i64,
        ref_net: NetId,
        ref_mask_a: LayerMask,
        ref_mask_b: LayerMask,
    }

    let mut tasks: Vec<ReturnPathTask> = Vec::new();
    let max_dist = rp_cfg.max_distance_nm;

    // Examine all baseline signal Through-Vias (before EMI vias are added).
    for via in &pass_state.vias[..pass_state.base_vias_len] {
        // Must be a full-stackup Through-Via (normalizing reversed start_layer = bottom spans).
        if !via.is_through(top_layer, bottom_layer) {
            continue;
        }
        let Some(net_tracks) = tracks_by_net.get(&via.net) else {
            continue;
        };

        let via_r = via.diameter.max(via.drill).half_f64();
        let mut connected_layers: Vec<LayerId> = Vec::new();
        for tr in net_tracks {
            if !via.spans_layer(tr.layer) {
                continue;
            }
            let contact_r = via_r + tr.width.half_f64() + TRACK_VIA_CONTACT_EPS_NM;
            if point_to_segment_distance_nm(via.position, tr.segment()) <= contact_r
                && !connected_layers.contains(&tr.layer)
            {
                connected_layers.push(tr.layer);
            }
        }
        let sig_copper_r = (via.diameter.max(via.drill).0 + 1) / 2;

        for &ref_net in target_nets {
            if ref_net == via.net {
                continue;
            }
            // Check whether any pair of connected track layers references disjoint `ref_net`
            // pours/planes (ADR-0010 topological layer-transition filter).
            let mut found_pair: Option<(Vec<LayerId>, Vec<LayerId>)> = None;
            let mut remaining = connected_layers.as_slice();
            'pairs: while let Some((&layer_a, rest)) = remaining.split_first() {
                remaining = rest;
                let Some(idx_a) = pour_index.layer_index(layer_a) else {
                    continue;
                };
                let refs_a = adjacent_reference_layers(
                    board,
                    pour_index,
                    ref_net,
                    idx_a,
                    via.position,
                    max_dist,
                );
                if refs_a.is_empty() {
                    continue;
                }
                for &layer_b in rest {
                    let Some(idx_b) = pour_index.layer_index(layer_b) else {
                        continue;
                    };
                    let refs_b = adjacent_reference_layers(
                        board,
                        pour_index,
                        ref_net,
                        idx_b,
                        via.position,
                        max_dist,
                    );
                    if refs_b.is_empty() {
                        continue;
                    }
                    let disjoint = refs_a.iter().all(|la| !refs_b.contains(la));
                    if disjoint {
                        found_pair = Some((refs_a, refs_b));
                        break 'pairs;
                    }
                }
            }

            if let Some((ref_layers_a, ref_layers_b)) = found_pair {
                let mut ref_mask_a = LayerMask::default();
                for l in ref_layers_a {
                    if let Some(idx) = pour_index.layer_index(l) {
                        ref_mask_a.insert(idx);
                    }
                }
                let mut ref_mask_b = LayerMask::default();
                for l in ref_layers_b {
                    if let Some(idx) = pour_index.layer_index(l) {
                        ref_mask_b.insert(idx);
                    }
                }
                tasks.push(ReturnPathTask {
                    sig_pos: via.position,
                    sig_net: via.net,
                    sig_copper_r,
                    ref_net,
                    ref_mask_a,
                    ref_mask_b,
                });
            }
        }
    }

    // Deterministic `(x, y, net_id)` order (ADR-0010).
    tasks.sort_by_key(|t| (t.sig_pos.x, t.sig_pos.y, t.ref_net, t.sig_net));

    let cand_copper_r = (board.rules.via_diameter.max(board.rules.via_drill).0 + 1) / 2;
    let extra = emi_cfg.extra_clearance_nm.max(0);
    let max_dist_f = max_dist as f64;
    let mut placed = 0usize;

    for task in tasks {
        if budget_exhausted(placed, rp_cfg.max_vias)
            || budget_exhausted(pass_state.newly_placed.len(), emi_cfg.max_vias)
        {
            break;
        }

        // Greedy cluster sharing & deduplication: satisfied only if a nearby same-net via or THT
        // pad makes live-pour Electrical Contact with >= 1 layer in `ref_mask_a` AND >= 1 in
        // `ref_mask_b`.
        if has_same_net_contact_within(
            board,
            task.ref_net,
            task.sig_pos,
            &pass_state.vias,
            legality,
            &pass_state.dynamic,
            &pass_state.contact_masks,
            max_dist_f + 1.0,
            |m| m.intersects(&task.ref_mask_a) && m.intersects(&task.ref_mask_b),
        ) {
            continue;
        }

        let eff_clr = legality
            .net_clearances()
            .effective_clearance(Some(task.ref_net), Some(task.sig_net))
            .0
            .max(0);
        let r_min = cand_copper_r
            .saturating_add(task.sig_copper_r)
            .saturating_add(eff_clr)
            .saturating_add(extra)
            .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64)
            .max(1);

        if r_min > max_dist {
            continue;
        }

        // Concentric ring search from `r_min` to `max_dist` for the closest legal companion via.
        let mut best_pt: Option<(Point, f64, LayerMask)> = None;
        let mut radii: Vec<i64> = (r_min..max_dist)
            .step_by(RETURN_PATH_RING_STEP_NM as usize)
            .collect();
        radii.push(max_dist);
        for r in radii {
            let rf = r as f64;
            for k in 0..RETURN_PATH_ANGLE_SAMPLES {
                let angle = (k as f64) * (2.0 * PI / RETURN_PATH_ANGLE_SAMPLES as f64);
                let pt = Point::nm(
                    task.sig_pos
                        .x
                        .0
                        .saturating_add((rf * angle.cos()).round() as i64),
                    task.sig_pos
                        .y
                        .0
                        .saturating_add((rf * angle.sin()).round() as i64),
                );
                let d = pt.distance_nm(task.sig_pos);
                if d > max_dist_f {
                    continue;
                }

                // Must stitch at least one layer from `ref_layers_a` and one from `ref_layers_b`.
                let pt_mask = pour_index.covered_layer_mask(task.ref_net, pt);
                if !pt_mask.intersects(&task.ref_mask_a) || !pt_mask.intersects(&task.ref_mask_b) {
                    continue;
                }

                if !legality.is_via_legal_indexed(
                    board,
                    task.ref_net,
                    pt,
                    tracks,
                    &pass_state.vias,
                    &pass_state.dynamic,
                    extra,
                ) {
                    continue;
                }
                if !power_web_index.is_safe(
                    board,
                    task.ref_net,
                    pt,
                    &pass_state.vias,
                    pass_state.base_vias_len,
                    legality,
                    &pass_state.dynamic,
                ) {
                    continue;
                }

                let is_better = match best_pt {
                    None => true,
                    Some((bp, bd, _)) => {
                        d.total_cmp(&bd)
                            .then_with(|| (pt.x, pt.y).cmp(&(bp.x, bp.y)))
                            == std::cmp::Ordering::Less
                    }
                };
                if is_better {
                    best_pt = Some((pt, d, pt_mask));
                }
            }

            if best_pt.is_some() {
                break;
            }
        }

        if let Some((pt, _, pt_mask)) = best_pt
            && let Some(via) = make_through_via(board, task.ref_net, pt)
        {
            pass_state.record_via(via, pt_mask, EmiPassKind::ReturnPath);
            placed += 1;
        }
    }
}

// =============================================================================
// Pass 2: Outer-Perimeter Via Fence
// =============================================================================

/// Normalize a closed contour's vertex rotation so its lexicographically smallest `(x, y)`
/// vertex is at index 0, ensuring deterministic arc-length sampling.
fn normalize_contour_start(contour: &IntContour<i64>) -> Vec<Point> {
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
struct ClosedLoop {
    pts: Vec<Point>,
    cum_len: Vec<f64>,
    total_len: f64,
}

impl ClosedLoop {
    fn from_contour(contour: &IntContour<i64>) -> Option<Self> {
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
    fn sample(&self, s: f64) -> Point {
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
fn build_fence_loops(
    board: &Board,
    emi_cfg: &EmiStitchingConfig,
    fence_cfg: &ViaFenceConfig,
) -> Result<Vec<ClosedLoop>, PourError> {
    let via_copper_r = (board.rules.via_diameter.max(board.rules.via_drill).0 + 1) / 2;
    let min_edge = board.rules.edge_clearance.0.max(0);
    let extra = emi_cfg.extra_clearance_nm.max(0);
    // Clamped legal minimum includes safety epsilon so rectangular outlines at exact
    // `legal_min_inset` pass `is_emi_via_legal` without rounding loss.
    let legal_min_inset = min_edge
        .max(extra)
        .saturating_add(via_copper_r)
        .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64 * 2);
    let default_inset = min_edge
        .max(extra)
        .saturating_add(via_copper_r)
        .saturating_add(DEFAULT_VIA_FENCE_EXTRA_INSET_NM);
    let inset = fence_cfg
        .perimeter_offset_nm
        .map_or(default_inset, |ov| ov.max(legal_min_inset));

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
fn fence_loop_subdivision(total_len: f64, spacing_f: f64) -> Option<(usize, f64, f64, f64)> {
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
fn fence_slide_deltas(max_slide: f64) -> [f64; 1 + 2 * FENCE_SLIDE_STEPS] {
    let mut slide_deltas = [0.0f64; 1 + 2 * FENCE_SLIDE_STEPS];
    for step in 1..=FENCE_SLIDE_STEPS {
        let d = max_slide * (step as f64) / (FENCE_SLIDE_STEPS as f64);
        slide_deltas[2 * step - 1] = d;
        slide_deltas[2 * step] = -d;
    }
    slide_deltas
}

fn run_via_fence_pass(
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
    } = *ctx;
    if fence_cfg.spacing_nm <= 0 {
        return Ok(());
    }

    let loops = build_fence_loops(board, emi_cfg, fence_cfg)?;
    if loops.is_empty() {
        return Ok(());
    }

    let spacing_f = fence_cfg.spacing_nm as f64;
    let extra = emi_cfg.extra_clearance_nm.max(0);
    let mut placed = 0usize;

    'outer: for &net_id in target_nets {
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
                        tracks,
                        &pass_state.vias,
                        &pass_state.dynamic,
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
    } = *ctx;
    if grid_cfg.pitch_nm <= 0 || grid_cfg.max_vias == Some(0) {
        return;
    }

    let pitch = grid_cfg.pitch_nm;
    let half_pitch = pitch / 2;
    let dedup_r = (pitch as f64) * 0.5;
    let extra = emi_cfg.extra_clearance_nm.max(0);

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
                        tracks,
                        &pass_state.vias,
                        &pass_state.dynamic,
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

#[cfg(test)]
mod tests {
    use pcb_core::distance::point_to_board_margin_nm;
    use pcb_core::{Board, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect, Track, Via};

    use super::*;
    use crate::filler::fill_zones;

    fn run_emi_stitching(
        board: &Board,
        pour: &PourResult,
        tracks: &[Track],
        vias: &mut Vec<Via>,
        config: &EmiStitchingConfig,
    ) -> Result<EmiStitchOutcome, PourError> {
        let legality = StaticLegalityIndex::new(board);
        let tagged = run_emi_stitching_tagged(board, pour, tracks, vias, config, &legality)?;
        let out = EmiStitchOutcome::from_tagged(&tagged);
        vias.extend(tagged.into_iter().map(|t| t.via));
        Ok(out)
    }

    fn web_idx_is_safe(
        web_idx: &ForeignPowerZoneIndex<'_>,
        board: &Board,
        cand_net: NetId,
        pos: Point,
        newly_placed: &[Via],
    ) -> bool {
        let legality = StaticLegalityIndex::new(board);
        let dynamic = DynamicCopperIndex::new(board, &[], newly_placed);
        web_idx.is_safe(board, cand_net, pos, newly_placed, 0, &legality, &dynamic)
    }

    fn has_same_net_via_or_tht_within(
        board: &Board,
        net_id: NetId,
        pos: Point,
        vias: &[Via],
        dedup_radius_nm: f64,
    ) -> bool {
        let legality = StaticLegalityIndex::new(board);
        let dynamic = DynamicCopperIndex::new(board, &[], vias);
        let mut all_mask = LayerMask::default();
        all_mask.insert(0);
        all_mask.insert(1);
        let contact_masks = ContactMaskTable {
            via_masks: vec![all_mask.clone(); vias.len()],
            pad_masks: vec![all_mask; board.pads.len()],
        };
        has_same_net_contact_within(
            board,
            net_id,
            pos,
            vias,
            &legality,
            &dynamic,
            &contact_masks,
            dedup_radius_nm,
            |m| m.count() >= 2,
        )
    }

    fn is_emi_via_legal(
        board: &Board,
        net_id: NetId,
        pos: Point,
        tracks: &[Track],
        vias: &[Via],
        extra_clearance_nm: i64,
    ) -> bool {
        StaticLegalityIndex::new(board).is_via_legal(
            board,
            net_id,
            pos,
            tracks,
            vias,
            extra_clearance_nm,
        )
    }

    /// Build a simple 2-layer board with full F.Cu + B.Cu GND pours and 2 GND THT pads
    /// at the left edge so the pours are live.
    fn make_dual_gnd_board(w_mm: f64, h_mm: f64) -> (Board, NetId) {
        let mut b = Board::builder("dual_gnd", Rect::from_mm(0.0, 0.0, w_mm, h_mm));
        let gnd = b.add_net("GND");
        b.add_tht_pad(
            "G1",
            Point::mm(2.5, 2.5),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b.add_tht_pad(
            "G2",
            Point::mm(2.5, h_mm - 2.5),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, w_mm - 0.4, h_mm - 0.4));
        b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
        (b.build(), gnd)
    }

    #[test]
    fn default_emi_config_is_noop() {
        let (board, _) = make_dual_gnd_board(20.0, 20.0);
        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let mut vias = Vec::new();
        let out = run_emi_stitching(
            &board,
            &pour,
            &[],
            &mut vias,
            &EmiStitchingConfig::default(),
        )
        .expect("emi");
        assert_eq!(out.total_placed(), 0);
        assert!(vias.is_empty());
    }

    #[test]
    fn target_nets_defaults_to_multi_layer_pours_and_respects_allowlist() {
        let mut b = Board::builder("target_nets", Rect::from_mm(0.0, 0.0, 24.0, 16.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let aux = b.add_net("AUX");
        b.add_tht_pad(
            "G1",
            Point::mm(3.0, 8.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b.add_tht_pad(
            "V1",
            Point::mm(12.0, 8.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(vcc),
        );
        b.add_tht_pad(
            "A1",
            Point::mm(21.0, 8.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(aux),
        );

        // GND: 2 layers (eligible)
        b.add_zone(
            gnd,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 7.5, 15.5)),
            Nm::from_um(250),
        );
        b.add_zone(
            gnd,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 7.5, 15.5)),
            Nm::from_um(250),
        );
        // VCC: 1 layer only (NOT eligible)
        b.add_zone(
            vcc,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(9.0, 0.5, 15.0, 15.5)),
            Nm::from_um(250),
        );
        // AUX: 2 layers (eligible)
        b.add_zone(
            aux,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(16.5, 0.5, 23.5, 15.5)),
            Nm::from_um(250),
        );
        b.add_zone(
            aux,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(16.5, 0.5, 23.5, 15.5)),
            Nm::from_um(250),
        );

        let mut board = b.build();
        board.rules.via_diameter = Nm::from_um(800);
        board.rules.via_drill = Nm::from_um(400);
        let pour = fill_zones(&board, &[], &[]).expect("fill");

        let default_targets = resolve_target_nets(&board, &pour, &EmiStitchingConfig::default());
        assert_eq!(default_targets, vec![gnd, aux]);

        let filtered = resolve_target_nets(
            &board,
            &pour,
            &EmiStitchingConfig {
                target_nets: Some(vec!["AUX".to_string(), "VCC".to_string()]),
                ..EmiStitchingConfig::default()
            },
        );
        assert_eq!(filtered, vec![aux]);
    }

    #[test]
    fn return_path_detects_reference_plane_jumps_clusters_and_skips_shared_plane() {
        // 4-layer Sig(0) - GND(1) - Sig(2) - GND(3)
        // Signal via V_SKIP transitions F.Cu(0) -> In2.Cu(2): both adjacent to In1.Cu(1) GND -> SKIP!
        // Signal vias V_JUMP1 (10, 10) and V_JUMP2 (11.2, 10) transition F.Cu(0) -> B.Cu(3):
        // F.Cu references In1.Cu(1), B.Cu references B.Cu(3) (disjoint!) -> QUALIFY!
        // Because V_JUMP2 is 1.2 mm from V_JUMP1, greedy cluster sharing should satisfy both
        // with 1 companion via (if placed between them or within 2.0 mm of both).
        let mut b =
            Board::builder("rp_4l", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let sig1 = b.add_net("SIG1");
        let sig2 = b.add_net("SIG2");
        let sig3 = b.add_net("SIG3");

        b.add_tht_pad(
            "G1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 29.6, 19.6));
        b.add_zone(gnd, LayerId(1), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(3), full, Nm::from_um(250));
        let board = b.build();

        let make_sig_via = |net: NetId, pt: Point| Via {
            net,
            position: pt,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        let make_tr = |net: NetId, layer: LayerId, a: Point, c: Point| Track {
            net,
            layer,
            start: a,
            end: c,
            width: Nm::from_um(250),
        };

        let p_skip = Point::mm(24.0, 10.0);
        let p_jump1 = Point::mm(10.0, 10.0);
        let p_jump2 = Point::mm(11.0, 10.0); // 1.0 mm away from p_jump1

        let tracks = vec![
            // V_SKIP: F.Cu(0) -> In2.Cu(2) (shares In1.Cu GND reference)
            make_tr(sig1, LayerId(0), Point::mm(22.0, 10.0), p_skip),
            make_tr(sig1, LayerId(2), p_skip, Point::mm(26.0, 10.0)),
            // V_JUMP1: F.Cu(0) -> B.Cu(3) (jumps In1.Cu -> B.Cu)
            make_tr(sig2, LayerId(0), Point::mm(8.0, 10.0), p_jump1),
            make_tr(sig2, LayerId(3), p_jump1, Point::mm(10.0, 12.5)),
            // V_JUMP2: F.Cu(0) -> B.Cu(3) (jumps In1.Cu -> B.Cu, clustered near V_JUMP1)
            make_tr(sig3, LayerId(0), Point::mm(11.0, 7.5), p_jump2),
            make_tr(sig3, LayerId(3), p_jump2, Point::mm(13.0, 10.0)),
        ];
        let mut vias = vec![
            make_sig_via(sig1, p_skip),
            make_sig_via(sig2, p_jump1),
            make_sig_via(sig3, p_jump2),
        ];

        let pour = fill_zones(&board, &tracks, &vias).expect("fill");
        let cfg = EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let out = run_emi_stitching(&board, &pour, &tracks, &mut vias, &cfg).expect("emi");

        // V_SKIP must get 0 companion vias; V_JUMP1 gets 1 within 2.0 mm, and if it is
        // within 2.0 mm of V_JUMP2 as well, V_JUMP2 shares it (total 1 or at most 2 if
        // placed on the far side of V_JUMP1 > 2.0 mm from V_JUMP2).
        let gnd_vias: Vec<&Via> = vias.iter().filter(|v| v.net == gnd).collect();
        assert_eq!(out.return_path_vias, gnd_vias.len());
        assert!(!gnd_vias.is_empty());
        // No GND via placed near V_SKIP!
        assert!(
            gnd_vias
                .iter()
                .all(|v| v.position.distance_nm(p_skip) > 5_000_000.0),
            "V_SKIP shares In1.Cu reference plane and must not receive a return-path via"
        );
        // Every qualifying jump via has a GND companion within 2.0 mm.
        assert!(
            gnd_vias
                .iter()
                .any(|v| v.position.distance_nm(p_jump1) <= 2_000_000.0)
        );
        assert!(
            gnd_vias
                .iter()
                .any(|v| v.position.distance_nm(p_jump2) <= 2_000_000.0)
        );
        // Cluster sharing: since p_jump1 and p_jump2 are 1.0 mm apart and ring search tries
        // angle 0 (+X) first (or ±Y), the first via near p_jump1 is <= 2.0 mm from p_jump2!
        assert_eq!(
            gnd_vias.len(),
            1,
            "expected greedy cluster sharing to satisfy both 1.0 mm-apart vias with 1 companion via"
        );
    }

    #[test]
    fn via_fence_respects_inset_clamping_spacing_dedup_slide_and_cutouts() {
        let mut b = Board::builder("fence", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_tht_pad(
            "G1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        // Add a cutout in the middle of the board (7..13, 7..13).
        b.add_cutout(Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0)));
        // Place a blocking foreign SMD pad right on the bottom fence line at (3.95, 0.95)
        // to exercise bounded ±spacing/4 local slide!
        b.add_smd_circle_pad(
            "BLK",
            Point::mm(3.95, 0.95),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(sig),
        );
        let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
        b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
        let board = b.build();

        let pour = fill_zones(&board, &[], &[]).expect("fill");

        // 1. Default include_cutouts: false, clamped perimeter_offset_nm: Some(0)
        let mut vias_outer_only = Vec::new();
        let cfg_outer = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig {
                spacing_nm: 3_000_000,
                perimeter_offset_nm: Some(0), // must clamp to legal minimum!
                include_cutouts: false,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_outer =
            run_emi_stitching(&board, &pour, &[], &mut vias_outer_only, &cfg_outer).expect("emi");
        assert!(out_outer.fence_vias >= 12);

        // Every placed via must respect edge clearance (clamping worked) and effective_step/2 dedup.
        let loops_outer =
            build_fence_loops(&board, &cfg_outer, cfg_outer.edge_fence.as_ref().unwrap())
                .expect("loops");
        let (_, _, _, dedup_r_outer) =
            fence_loop_subdivision(loops_outer[0].total_len, 3_000_000.0).expect("subdiv");
        let min_edge_req =
            board.rules.edge_clearance.0 as f64 + board.rules.via_diameter.half_f64();
        for (i, v) in vias_outer_only.iter().enumerate() {
            assert!(
                point_to_board_margin_nm(v.position, &board) >= min_edge_req,
                "clamped fence via {i} violated board edge clearance"
            );
            for (j, other) in vias_outer_only.iter().enumerate().skip(i + 1) {
                assert!(
                    v.position.distance_nm(other.position) >= dedup_r_outer - 1_000.0,
                    "fence vias {i} and {j} violated effective_step/2 deduplication"
                );
            }
        }

        // 2. With include_cutouts: true, strictly more fence vias are placed around the cutout.
        let mut vias_with_cutouts = Vec::new();
        let cfg_cutouts = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig {
                spacing_nm: 3_000_000,
                perimeter_offset_nm: None,
                include_cutouts: true,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_cutouts =
            run_emi_stitching(&board, &pour, &[], &mut vias_with_cutouts, &cfg_cutouts)
                .expect("emi");
        assert!(
            out_cutouts.fence_vias > out_outer.fence_vias,
            "include_cutouts=true should add fence vias around the interior cutout ({} vs {})",
            out_cutouts.fence_vias,
            out_outer.fence_vias
        );
    }

    #[test]
    fn periodic_grid_staggered_vs_orthogonal_pitch_dedup_and_strict_skip() {
        let (board, gnd) = make_dual_gnd_board(20.0, 20.0);
        let pour = fill_zones(&board, &[], &[]).expect("fill");

        // Orthogonal 5.0 mm grid anchored at (0, 0)
        let mut vias_ortho = Vec::new();
        let cfg_ortho = EmiStitchingConfig {
            grid: Some(StitchGridConfig {
                pitch_nm: 5_000_000,
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_ortho =
            run_emi_stitching(&board, &pour, &[], &mut vias_ortho, &cfg_ortho).expect("ortho");
        assert!(out_ortho.grid_vias >= 6);
        for v in &vias_ortho {
            assert_eq!(v.net, gnd);
            assert_eq!(
                v.position.x.0 % 5_000_000,
                0,
                "orthogonal x must be on 5mm lattice"
            );
            assert_eq!(
                v.position.y.0 % 5_000_000,
                0,
                "orthogonal y must be on 5mm lattice"
            );
        }

        // Staggered 5.0 mm grid anchored at (0, 0): odd rows (y=5, 15) must have x % 5mm == 2.5mm
        let mut vias_stag = Vec::new();
        let cfg_stag = EmiStitchingConfig {
            grid: Some(StitchGridConfig {
                pitch_nm: 5_000_000,
                pattern: GridPattern::Staggered,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_stag =
            run_emi_stitching(&board, &pour, &[], &mut vias_stag, &cfg_stag).expect("stag");
        assert!(out_stag.grid_vias >= 6);
        let mut saw_staggered_row = false;
        for v in &vias_stag {
            let row = v.position.y.0 / 5_000_000;
            if row % 2 == 1 {
                assert_eq!(
                    v.position.x.0 % 5_000_000,
                    2_500_000,
                    "staggered odd row must be offset by pitch/2 (2.5 mm)"
                );
                saw_staggered_row = true;
            } else {
                assert_eq!(v.position.x.0 % 5_000_000, 0);
            }
        }
        assert!(saw_staggered_row);

        // Strict skip: place a foreign track right through (10, 10) -> (10, 10) must be skipped
        // without sliding off-lattice!
        let sig = NetId(99);
        let blocker = vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(9.0, 10.0),
            end: Point::mm(11.0, 10.0),
            width: Nm::from_um(300),
        }];
        let mut vias_blocked = Vec::new();
        let _ = run_emi_stitching(&board, &pour, &blocker, &mut vias_blocked, &cfg_ortho)
            .expect("blocked");
        assert!(
            vias_blocked
                .iter()
                .all(|v| v.position != Point::mm(10.0, 10.0)),
            "blocked lattice point (10, 10) must be strictly skipped"
        );
        assert!(
            vias_blocked
                .iter()
                .all(|v| v.position.x.0 % 5_000_000 == 0 && v.position.y.0 % 5_000_000 == 0),
            "grid must never slide off lattice points"
        );
    }

    #[test]
    fn max_vias_and_extra_clearance_are_enforced() {
        let (board, _) = make_dual_gnd_board(25.0, 25.0);
        let pour = fill_zones(&board, &[], &[]).expect("fill");

        // Per-sub-config cap
        let mut vias_sub = Vec::new();
        let cfg_sub = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig {
                max_vias: Some(3),
                ..ViaFenceConfig::default()
            }),
            grid: Some(StitchGridConfig {
                max_vias: Some(2),
                ..StitchGridConfig::default()
            }),
            ..EmiStitchingConfig::default()
        };
        let out_sub =
            run_emi_stitching(&board, &pour, &[], &mut vias_sub, &cfg_sub).expect("sub cap");
        assert_eq!(out_sub.fence_vias, 3);
        assert_eq!(out_sub.grid_vias, 2);
        assert_eq!(vias_sub.len(), 5);

        // Global cap overrides combined sub-config budgets
        let mut vias_global = Vec::new();
        let cfg_global = EmiStitchingConfig {
            max_vias: Some(4),
            edge_fence: Some(ViaFenceConfig::default()),
            grid: Some(StitchGridConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let out_global = run_emi_stitching(&board, &pour, &[], &mut vias_global, &cfg_global)
            .expect("global cap");
        assert_eq!(out_global.total_placed(), 4);
        assert_eq!(vias_global.len(), 4);

        // Extra clearance pushes fence inward and blocks candidates near foreign tracks
        let sig = NetId(99);
        let blocker = vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 9.0),
            end: Point::mm(10.0, 11.0),
            width: Nm::from_um(250),
        }];
        // Lattice point (10, 10) is on the track, while (10, 15) is 4 mm away; with
        // extra_clearance_nm = 5 mm, even (10, 15) is blocked!
        let mut vias_extra = Vec::new();
        let cfg_extra = EmiStitchingConfig {
            extra_clearance_nm: 5_000_000,
            grid: Some(StitchGridConfig {
                pitch_nm: 5_000_000,
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let _ = run_emi_stitching(&board, &pour, &blocker, &mut vias_extra, &cfg_extra)
            .expect("extra clr");
        assert!(
            vias_extra.iter().all(|v| point_to_segment_distance_nm(
                v.position,
                blocker[0].segment()
            ) >= 5_000_000.0)
        );
    }

    #[test]
    fn foreign_power_layer_antipad_web_check_rejects_pinch_candidates() {
        // 4-layer board: F.Cu(0) GND, In1.Cu(1) GND Power, In2.Cu(2) +3V3 Power (narrow 2.2 mm
        // strip from y=9..11.2!), B.Cu(3) GND.
        // With via_diameter=0.8 mm (r=0.4), clearance=0.25 mm -> Anti-Pad r ≈ 0.66 mm (diam 1.32 mm).
        // Inside a 2.2 mm wide +3V3 strip (half-width 1.1 mm), a GND via at y=10.0 leaves
        // (1.1 - 0.66) = 0.44 mm web >= 0.25 mm min_thickness -> ALLOWED if alone,
        // whereas at y=10.5 (0.7 mm from strip top edge) it leaves 0.7 - 0.66 = 0.04 mm < 0.25 mm -> REJECTED!
        // And two adjacent GND vias 1.5 mm apart inside the strip have 1.5 - 2*0.66 = 0.18 mm < 0.25 mm -> 2nd REJECTED!
        let mut b =
            Board::builder("web_check", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let v33 = b.add_net("+3V3");

        b.add_tht_pad(
            "G1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b.add_tht_pad(
            "V1",
            Point::mm(2.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(v33),
        );

        let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
        b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(1), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(3), full, Nm::from_um(250));

        // Narrow +3V3 Power Layer strip: x=1..19, y=8.9..11.1 (width 2.2 mm, min_thickness 0.25 mm).
        let mut z_v33 = pcb_core::ZoneOutline::new(
            v33,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(1.0, 8.9, 19.0, 11.1)),
            Nm::from_um(250),
        );
        z_v33.min_thickness = Nm::from_um(250);
        b.add_zone_outline(z_v33);

        let mut board = b.build();
        board.rules.via_diameter = Nm::from_um(800);
        board.rules.via_drill = Nm::from_um(400);
        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let web_idx = ForeignPowerZoneIndex::build(&board, &pour);

        // Center of strip at (10.0, 10.0): distance to top/bottom edge is 1.1 mm > 0.66 + 0.25 = 0.91 mm -> SAFE.
        assert!(
            web_idx_is_safe(&web_idx, &board, gnd, Point::mm(10.0, 10.0), &[]),
            "center of 2.2 mm strip should leave >= 0.25 mm web"
        );
        // Near edge of strip at (10.0, 10.5): distance to top edge is 0.6 mm < 0.91 mm -> REJECTED!
        assert!(
            !web_idx_is_safe(&web_idx, &board, gnd, Point::mm(10.0, 10.5), &[]),
            "candidate leaving < min_thickness web to foreign Power Layer boundary must be rejected"
        );
        // Second EMI via 1.5 mm away at (11.5, 10.0) when (10.0, 10.0) was already placed:
        // web between Anti-Pads is 1.5 - 2*0.66 = 0.18 mm < 0.25 mm -> REJECTED!
        let first_via = make_through_via(&board, gnd, Point::mm(10.0, 10.0)).unwrap();
        assert!(
            !web_idx_is_safe(
                &web_idx,
                &board,
                gnd,
                Point::mm(11.5, 10.0),
                std::slice::from_ref(&first_via)
            ),
            "candidate pinching web between two foreign Anti-Pads must be rejected"
        );
        // Second EMI via 2.0 mm away at (12.0, 10.0): web is 2.0 - 2*0.66 = 0.68 mm >= 0.25 mm -> SAFE!
        assert!(
            web_idx_is_safe(&web_idx, &board, gnd, Point::mm(12.0, 10.0), &[first_via]),
            "candidate leaving >= min_thickness web between Anti-Pads should be allowed"
        );
        // Far outside the +3V3 strip at (10.0, 4.0): does not touch +3V3 at all -> SAFE!
        assert!(web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::mm(10.0, 4.0),
            &[]
        ));
    }

    #[test]
    fn execution_order_is_return_path_then_fence_then_grid() {
        // 2-layer dual-GND board with a layer-changing signal Through-Via in the interior.
        let (board, _) = make_dual_gnd_board(24.0, 20.0);
        let sig = NetId(42);
        let sig_pos = Point::mm(12.0, 10.0);
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: sig_pos,
                width: Nm::from_um(250),
            },
            Track {
                net: sig,
                layer: LayerId::BOTTOM,
                start: sig_pos,
                end: Point::mm(14.0, 10.0),
                width: Nm::from_um(250),
            },
        ];
        let base_vias = vec![Via {
            net: sig,
            position: sig_pos,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        }];
        let pour = fill_zones(&board, &tracks, &base_vias).expect("fill");

        // Budget of 1 with all three enabled -> Pass 1 (Return-Path) wins.
        let mut vias1 = base_vias.clone();
        let cfg1 = EmiStitchingConfig {
            max_vias: Some(1),
            ..EmiStitchingConfig::recommended()
        };
        let out1 = run_emi_stitching(&board, &pour, &tracks, &mut vias1, &cfg1).expect("order 1");
        assert_eq!(out1.return_path_vias, 1);
        assert_eq!(out1.fence_vias, 0);
        assert_eq!(out1.grid_vias, 0);

        // Budget of 1 with Return-Path disabled -> Pass 2 (Via Fence) wins over Pass 3 (Grid).
        let mut vias2 = base_vias.clone();
        let cfg2 = EmiStitchingConfig {
            max_vias: Some(1),
            return_path: None,
            edge_fence: Some(ViaFenceConfig::default()),
            grid: Some(StitchGridConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let out2 = run_emi_stitching(&board, &pour, &tracks, &mut vias2, &cfg2).expect("order 2");
        assert_eq!(out2.return_path_vias, 0);
        assert_eq!(out2.fence_vias, 1);
        assert_eq!(out2.grid_vias, 0);
    }

    #[test]
    fn via_fence_local_slide_recovers_blocked_station_within_quarter_spacing() {
        // 20x20 mm dual-GND board. With default via_diameter=0.6 mm (r=0.3) and
        // edge_clearance=0.25 mm (or whatever Board::builder default is), compute the exact
        // nominal fence point at station k=1 on the bottom edge and block ONLY that exact
        // nominal point with a small foreign SMD pad. Local slide (±spacing/4 = ±0.75 mm)
        // must still place a fence via within 0.75 mm of that station.
        let mut b = Board::builder("fence_slide", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_tht_pad(
            "G1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let zone_poly = Polygon::from_rect(Rect::from_mm(0.3, 0.3, 19.7, 19.7));
        b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
        let mut board_probe = b.build();

        let emi_cfg = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let fence_cfg = emi_cfg.edge_fence.as_ref().unwrap();
        let loops = build_fence_loops(&board_probe, &emi_cfg, fence_cfg).expect("loops");
        let (_, effective_step, max_slide, _) =
            fence_loop_subdivision(loops[0].total_len, fence_cfg.spacing_nm as f64)
                .expect("subdiv");
        let blocked_nom = loops[0].sample(effective_step);

        // Place a small foreign SMD pad right on `blocked_nom` so delta=0 is illegal,
        // while sliding along the perimeter within ±effective_step/4 is legal!
        board_probe.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(99),
            name: "BLK".to_string(),
            position: blocked_nom,
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_um(300),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: pcb_core::LayerSet::Single(LayerId::TOP),
            net: Some(sig),
            zone_connect: None,
        });
        let board = board_probe;

        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let mut vias = Vec::new();
        let out = run_emi_stitching(&board, &pour, &[], &mut vias, &emi_cfg).expect("slide");
        assert!(out.fence_vias >= 12);

        // Verify a fence via was slid near `blocked_nom` (not at exact `blocked_nom`, but
        // within ±effective_step/4).
        let nearest = vias
            .iter()
            .map(|v| v.position.distance_nm(blocked_nom))
            .fold(f64::INFINITY, f64::min);
        assert!(
            nearest > 100_000.0 && nearest <= max_slide + 5_000.0,
            "expected slid fence via within (0.1 mm, {:.3} mm] of blocked station, got {:.3} mm",
            max_slide / 1_000_000.0,
            nearest / 1_000_000.0
        );
    }

    #[test]
    fn outcome_total_placed_and_single_layer_and_pour_index_filtering() {
        let out = EmiStitchOutcome {
            return_path_vias: 2,
            fence_vias: 3,
            grid_vias: 5,
        };
        assert_eq!(out.total_placed(), 10);

        // Single-layer board with enabled config -> early return 0
        let mut b1 =
            Board::builder("one_layer", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            ]);
        let g1 = b1.add_net("GND");
        b1.add_tht_pad(
            "G1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(g1),
        );
        b1.add_zone(
            g1,
            LayerId(0),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
            Nm::from_um(250),
        );
        let board1 = b1.build();
        let pour1 = fill_zones(&board1, &[], &[]).expect("fill");
        let mut vias1 = Vec::new();
        let res1 = run_emi_stitching(
            &board1,
            &pour1,
            &[],
            &mut vias1,
            &EmiStitchingConfig::recommended(),
        )
        .expect("emi");
        assert_eq!(res1.total_placed(), 0);

        // resolve_target_nets & NetPourIndex::build filtering:
        // - invalid layer, Teardrop kind, non-target net must be ignored
        // - L-shaped polygon: point inside bbox but outside polygon must return false / count 0
        let (board, gnd) = make_dual_gnd_board(20.0, 20.0);
        let other = NetId(77);
        let l_shape = pcb_core::FilledPolygon::new(
            Polygon::new(vec![
                Point::mm(2.0, 2.0),
                Point::mm(10.0, 2.0),
                Point::mm(10.0, 6.0),
                Point::mm(6.0, 6.0),
                Point::mm(6.0, 10.0),
                Point::mm(2.0, 10.0),
            ]),
            Vec::new(),
        );
        let synth_pour = PourResult {
            zones: vec![
                // Valid Pour on TOP for gnd
                pcb_core::FilledZone {
                    net: gnd,
                    layer: LayerId::TOP,
                    polygons: vec![l_shape.clone()],
                    clearance: None,
                    kind: FilledZoneKind::Pour,
                },
                // Invalid layer (LayerId(99)) Pour for gnd -> must NOT make gnd 2-layer eligible!
                pcb_core::FilledZone {
                    net: gnd,
                    layer: LayerId(99),
                    polygons: vec![l_shape.clone()],
                    clearance: None,
                    kind: FilledZoneKind::Pour,
                },
                // Teardrop on BOTTOM for gnd -> must NOT make gnd 2-layer eligible!
                pcb_core::FilledZone {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    polygons: vec![l_shape.clone()],
                    clearance: None,
                    kind: FilledZoneKind::Teardrop,
                },
                // Non-target net Pour on TOP
                pcb_core::FilledZone {
                    net: other,
                    layer: LayerId::TOP,
                    polygons: vec![l_shape],
                    clearance: None,
                    kind: FilledZoneKind::Pour,
                },
            ],
            ..PourResult::default()
        };
        assert!(
            resolve_target_nets(&board, &synth_pour, &EmiStitchingConfig::default()).is_empty(),
            "gnd only has 1 valid Pour layer (LayerId(99) and Teardrop must be ignored)"
        );

        let idx = NetPourIndex::build(&board, &synth_pour, &[gnd]);
        // Inside L-shape at (4, 4) -> true on TOP, false on invalid LayerId(99), false on Teardrop BOTTOM, false for non-target net
        assert!(idx.contains_on_layer(gnd, LayerId::TOP, Point::mm(4.0, 4.0)));
        assert!(!idx.contains_on_layer(gnd, LayerId(99), Point::mm(4.0, 4.0)));
        assert!(!idx.contains_on_layer(gnd, LayerId::BOTTOM, Point::mm(4.0, 4.0)));
        assert!(!idx.contains_on_layer(other, LayerId::TOP, Point::mm(4.0, 4.0)));
        assert_eq!(idx.covered_layer_count(gnd, Point::mm(4.0, 4.0)), 1);

        // Inside L-shape bbox (2..10, 2..10) but OUTSIDE the L-shape notch at (8, 8)
        assert!(!idx.contains_on_layer(gnd, LayerId::TOP, Point::mm(8.0, 8.0)));
        assert_eq!(idx.covered_layer_count(gnd, Point::mm(8.0, 8.0)), 0);
    }

    #[test]
    fn foreign_power_zone_index_exact_boundaries_and_filtering() {
        // 4-layer: F.Cu(0) Signal, In1.Cu(1) Power (+3V3, min_thickness=400um), In2.Cu(2) Signal (+5V), B.Cu(3) Signal
        let mut b =
            Board::builder("web_exact", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let v33 = b.add_net("+3V3");
        let v5 = b.add_net("+5V");
        b.add_tht_pad(
            "V33",
            Point::mm(2.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(v33),
        );
        b.add_tht_pad(
            "V5",
            Point::mm(2.0, 4.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(v5),
        );

        // +3V3 Power zone on In1.Cu: x=1..19, y=8..14, clearance=250um, min_thickness=400um (distinct from default 250um!)
        let mut z_v33 = pcb_core::ZoneOutline::new(
            v33,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 8.0, 19.0, 14.0)),
            Nm::from_um(250),
        );
        z_v33.min_thickness = Nm::from_um(400);
        b.add_zone_outline(z_v33);

        // +5V Signal zone on In2.Cu: must NOT be added to ForeignPowerZoneIndex!
        b.add_zone(
            v5,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 6.0)),
            Nm::from_um(250),
        );

        let mut board = b.build();
        // Odd via_diameter = 800_001 nm so (d + 1)/2 = 400_001 vs (d - 1)/2 = 400_000!
        board.rules.via_diameter = Nm(800_001);
        board.rules.via_drill = Nm(400_000);
        board.rules.clearance = Nm(200_000);

        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let web_idx = ForeignPowerZoneIndex::build(&board, &pour);

        // Signal-layer foreign zone (+5V on In2.Cu) must be ignored -> safe right on its edge (10, 1.1)!
        assert!(web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::mm(10.0, 1.1),
            &[]
        ));

        // Compute exact thresholds for +3V3 Power zone (top edge at y = 14_000_000, bottom edge at y = 8_000_000):
        // cand_copper_r = (800_001 + 1) / 2 = 400_001
        // eff_clr = max(200_000, 250_000) = 250_000
        let cand_antipad_r = circumscribed_radius(400_001 + 250_000, CIRCLE_SIDES);
        let inside_req = cand_antipad_r + 400_000 + 16;
        let outside_req = cand_antipad_r + 16;

        // Inside +3V3 near top edge y=14_000_000:
        assert!(web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::nm(10_000_000, 14_000_000 - inside_req),
            &[]
        ));
        assert!(!web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::nm(10_000_000, 14_000_000 - inside_req + 1),
            &[]
        ));

        // Outside +3V3 above top edge y=14_000_000:
        assert!(web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::nm(10_000_000, 14_000_000 + outside_req),
            &[]
        ));
        assert!(!web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::nm(10_000_000, 14_000_000 + outside_req - 1),
            &[]
        ));

        // Newly-placed EMI vias check:
        let base_pt = Point::nm(10_000_000, 11_000_000);
        // Same-net-as-power-plane via right on top of base_pt -> ignored (safe)
        let same_as_power = Via {
            net: v33,
            position: base_pt,
            diameter: Nm(800_001),
            drill: Nm(400_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        // Foreign blind via NOT spanning In1.Cu(1) right on top of base_pt -> ignored (safe)
        let foreign_non_spanning = Via {
            net: gnd,
            position: base_pt,
            diameter: Nm(800_001),
            drill: Nm(400_000),
            start_layer: LayerId(2),
            end_layer: LayerId(3),
        };
        assert!(web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            base_pt,
            &[same_as_power, foreign_non_spanning]
        ));

        // Foreign spanning via with odd diameter 800_001: req_dist = 2*cand_antipad_r + 400_000 + 16
        let foreign_spanning = Via {
            net: gnd,
            position: base_pt,
            diameter: Nm(800_001),
            drill: Nm(400_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        let req_dist = cand_antipad_r * 2 + 400_000 + 16;
        assert!(web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::nm(base_pt.x.0 + req_dist, base_pt.y.0),
            std::slice::from_ref(&foreign_spanning)
        ));
        assert!(!web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::nm(base_pt.x.0 + req_dist - 1, base_pt.y.0),
            std::slice::from_ref(&foreign_spanning)
        ));

        // Explicit `base_vias_len` filter check: baseline via at index 0 (< base_vias_len=1)
        // right on top of `base_pt` must be ignored, whereas newly-placed via at index 1
        // (>= base_vias_len=1) must enforce the web check!
        let legality = StaticLegalityIndex::new(&board);
        let base_only = vec![foreign_spanning.clone()];
        let dyn_base = DynamicCopperIndex::new(&board, &[], &base_only);
        assert!(
            web_idx.is_safe(&board, gnd, base_pt, &base_only, 1, &legality, &dyn_base),
            "baseline via with idx < base_vias_len must be skipped by is_safe"
        );
        let base_plus_new = vec![
            foreign_spanning.clone(),
            Via {
                position: Point::nm(base_pt.x.0 + req_dist - 1, base_pt.y.0),
                ..foreign_spanning
            },
        ];
        let dyn_both = DynamicCopperIndex::new(&board, &[], &base_plus_new);
        assert!(
            !web_idx.is_safe(
                &board,
                gnd,
                base_pt,
                &base_plus_new,
                1,
                &legality,
                &dyn_both
            ),
            "newly placed EMI via with idx >= base_vias_len must be checked by is_safe"
        );
    }

    #[test]
    fn is_emi_via_legal_and_dedup_exact_boundaries() {
        let mut b = Board::builder("emi_leg", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.rules.edge_clearance = Nm(250_000);
        board.rules.clearance = Nm(200_000);
        board.rules.via_diameter = Nm(600_000); // copper_r = 300_000
        board.rules.via_drill = Nm(300_000); // drill_r = 150_000
        board.rules.allow_via_in_pad = false;
        let extra: i64 = 50_000;

        // 1. Board edge margin: edge_clr = max(250k, 50k) = 250k; req = 250k + 300k + 16 = 550_016
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(550_016, 10_000_000),
            &[],
            &[],
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(550_015, 10_000_000),
            &[],
            &[],
            extra
        ));

        // 2. Keepout: vias=false ignored; vias=true req = 300k + 50k + 16 = 350_016
        board.keepouts.push(pcb_core::Keepout {
            name: "K_NO_VIA".into(),
            rect: Rect::new(
                Point::nm(5_000_000, 9_000_000),
                Point::nm(6_000_000, 11_000_000),
            ),
            polygon: None,
            layers: pcb_core::LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        });
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(5_500_000, 10_000_000),
            &[],
            &[],
            extra
        ));
        board.keepouts[0].restrictions.vias = true;
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(6_350_016, 10_000_000),
            &[],
            &[],
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(6_350_015, 10_000_000),
            &[],
            &[],
            extra
        ));
        board.keepouts.clear();

        // 3a. Same-net THT pad: 150k + 300k + 16 = 450_016
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(1),
            name: "STHT".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(800_000),
            },
            rotation_mdeg: 0,
            drill: Some(Nm(600_000)),
            layers: pcb_core::LayerSet::All,
            net: Some(gnd),
            zone_connect: None,
        });
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_450_016, 10_000_000),
            &[],
            &[],
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_450_015, 10_000_000),
            &[],
            &[],
            extra
        ));

        // Dedup helper on THT pad: strict `<` plus <= 0.0 and non-finite guards
        assert!(!has_same_net_via_or_tht_within(
            &board,
            gnd,
            Point::nm(10_000_000, 10_000_000),
            &[],
            0.0
        ));
        assert!(!has_same_net_via_or_tht_within(
            &board,
            gnd,
            Point::nm(10_000_000, 10_000_000),
            &[],
            f64::NAN
        ));
        assert!(!has_same_net_via_or_tht_within(
            &board,
            gnd,
            Point::nm(10_000_000, 10_000_000),
            &[],
            f64::INFINITY
        ));
        assert!(!has_same_net_via_or_tht_within(
            &board,
            gnd,
            Point::nm(10_500_000, 10_000_000),
            &[],
            500_000.0
        ));
        assert!(has_same_net_via_or_tht_within(
            &board,
            gnd,
            Point::nm(10_499_999, 10_000_000),
            &[],
            500_000.0
        ));
        assert!(!has_same_net_via_or_tht_within(
            &board,
            sig,
            Point::nm(10_000_000, 10_000_000),
            &[],
            500_000.0
        ));
        board.pads.clear();

        // 3b. Same-net SMD pad: allow_via_in_pad=false -> pad_r=500k + 300k + 16 = 800_016; true -> allowed at center
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(2),
            name: "SSMD".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: pcb_core::LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
        });
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_800_016, 10_000_000),
            &[],
            &[],
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_800_015, 10_000_000),
            &[],
            &[],
            extra
        ));
        board.rules.allow_via_in_pad = true;
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_000_000, 10_000_000),
            &[],
            &[],
            extra
        ));
        board.rules.allow_via_in_pad = false;

        // 3c. Foreign SMD pad: pad_r=500k + copper_r=300k + clr=200k + extra=50k + 16 = 1_050_016
        board.pads[0].net = Some(sig);
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(11_050_016, 10_000_000),
            &[],
            &[],
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(11_050_015, 10_000_000),
            &[],
            &[],
            extra
        ));
        board.pads.clear();

        // 3d. Foreign NPTH drill > copper: drill_r=500k + 300k + 200k + 50k + 16 = 1_050_016
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(3),
            name: "NPTH".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(Nm(1_000_000)),
            layers: pcb_core::LayerSet::All,
            net: None,
            zone_connect: None,
        });
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(11_050_016, 10_000_000),
            &[],
            &[],
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(11_050_015, 10_000_000),
            &[],
            &[],
            extra
        ));
        board.pads.clear();

        // 4. Foreign track: copper_r=300k + half_w=100k + clr=200k + extra=50k + 16 = 650_016
        let tr = Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::nm(10_000_000, 9_000_000),
            end: Point::nm(10_000_000, 11_000_000),
            width: Nm(200_000),
        };
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_650_016, 10_000_000),
            std::slice::from_ref(&tr),
            &[],
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_650_015, 10_000_000),
            &[tr],
            &[],
            extra
        ));

        // 5. Existing vias: same-net drill = 150k + 150k + 16 = 300_016; foreign = 300k + 300k + 200k + 50k + 16 = 850_016
        let same_v = Via {
            net: gnd,
            position: Point::nm(10_000_000, 10_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_300_016, 10_000_000),
            &[],
            std::slice::from_ref(&same_v),
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_300_015, 10_000_000),
            &[],
            std::slice::from_ref(&same_v),
            extra
        ));
        assert!(!has_same_net_via_or_tht_within(
            &board,
            gnd,
            Point::nm(10_500_000, 10_000_000),
            std::slice::from_ref(&same_v),
            500_000.0
        ));
        assert!(has_same_net_via_or_tht_within(
            &board,
            gnd,
            Point::nm(10_499_999, 10_000_000),
            &[same_v],
            500_000.0
        ));

        let foreign_v = Via {
            net: sig,
            position: Point::nm(10_000_000, 10_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        };
        assert!(is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_850_016, 10_000_000),
            &[],
            std::slice::from_ref(&foreign_v),
            extra
        ));
        assert!(!is_emi_via_legal(
            &board,
            gnd,
            Point::nm(10_850_015, 10_000_000),
            &[],
            &[foreign_v],
            extra
        ));
    }

    #[test]
    fn adjacent_reference_layers_fallback_selects_nearest_stackup_layers() {
        // 6-layer board with GND pours on L0, L4, L5 (none on L1, L2, L3)
        let mut b =
            Board::builder("adj_6l", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "L0", LayerRole::Signal),
                Layer::with_role(LayerId(1), "L1", LayerRole::Signal),
                Layer::with_role(LayerId(2), "L2", LayerRole::Signal),
                Layer::with_role(LayerId(3), "L3", LayerRole::Signal),
                Layer::with_role(LayerId(4), "L4", LayerRole::Signal),
                Layer::with_role(LayerId(5), "L5", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        b.add_tht_pad(
            "G1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let full = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
        b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(4), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(5), full, Nm::from_um(250));
        let board = b.build();
        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let idx = NetPourIndex::build(&board, &pour, &[gnd]);

        // For sig_idx=2 (L2): L1 and L3 have no pour, L2 has no pour -> fallback picks L0 (d=2) and L4 (d=2), NOT L5 (d=3)
        let refs_2 =
            adjacent_reference_layers(&board, &idx, gnd, 2, Point::mm(10.0, 10.0), 1_000_000);
        assert_eq!(refs_2, vec![LayerId(0), LayerId(4)]);

        // Now test fallback when a strictly closer layer appears AFTER a farther layer:
        // L0 (d=3) vs L5 (d=2) for sig_idx=3? Wait: L4 is immediate neighbor of L3.
        // Build 6-layer with pours only on L0 and L5, query sig_idx=3 -> L0 (d=3), then L5 (d=2 < 3) replaces L0!
        let mut b2 =
            Board::builder("adj_6l_2", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "L0", LayerRole::Signal),
                Layer::with_role(LayerId(1), "L1", LayerRole::Signal),
                Layer::with_role(LayerId(2), "L2", LayerRole::Signal),
                Layer::with_role(LayerId(3), "L3", LayerRole::Signal),
                Layer::with_role(LayerId(4), "L4", LayerRole::Signal),
                Layer::with_role(LayerId(5), "L5", LayerRole::Signal),
            ]);
        let g2 = b2.add_net("GND");
        b2.add_tht_pad(
            "G1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(g2),
        );
        let full2 = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
        b2.add_zone(g2, LayerId(0), full2.clone(), Nm::from_um(250));
        b2.add_zone(g2, LayerId(5), full2, Nm::from_um(250));
        let board2 = b2.build();
        let pour2 = fill_zones(&board2, &[], &[]).expect("fill");
        let idx2 = NetPourIndex::build(&board2, &pour2, &[g2]);
        let refs_3 =
            adjacent_reference_layers(&board2, &idx2, g2, 3, Point::mm(10.0, 10.0), 1_000_000);
        assert_eq!(refs_3, vec![LayerId(5)]);
    }

    #[test]
    fn return_path_edge_cases_exact_r_min_angles_budgets_and_dedup() {
        let (mut board, gnd) = make_dual_gnd_board(30.0, 20.0);
        // Odd diameter 700_001 nm (not multiple of 100k ring step!) -> (700_001+1)/2 = 350_001
        board.rules.via_diameter = Nm(700_001);
        board.rules.via_drill = Nm(300_000);
        board.rules.clearance = Nm(200_000);
        let sig1 = NetId(51);
        let sig2 = NetId(52);
        let sig_blind = NetId(53);
        let sig_1layer = NetId(54);

        let p1 = Point::mm(10.0, 10.0);
        let p2 = Point::mm(20.0, 10.0);
        let p_blind = Point::mm(15.0, 15.0);
        let p_1layer = Point::mm(15.0, 5.0);

        // Exact contact_r = 350_000.5 + 100_000 + 16 = 450_016.5 nm
        // Put sig1's BOTTOM track ending at exact distance 450_016 nm from p1 (must connect!),
        // and sig_1layer's BOTTOM track at distance 1_000_000 nm from p_1layer (must NOT connect!).
        let tracks = vec![
            Track {
                net: sig1,
                layer: LayerId::TOP,
                start: Point::mm(8.0, 10.0),
                end: p1,
                width: Nm(200_000),
            },
            Track {
                net: sig1,
                layer: LayerId::BOTTOM,
                start: Point::nm(p1.x.0 + 450_016, p1.y.0),
                end: Point::mm(12.0, 10.0),
                width: Nm(200_000),
            },
            Track {
                net: sig2,
                layer: LayerId::TOP,
                start: Point::mm(18.0, 10.0),
                end: p2,
                width: Nm(200_000),
            },
            Track {
                net: sig2,
                layer: LayerId::BOTTOM,
                start: p2,
                end: Point::mm(22.0, 10.0),
                width: Nm(200_000),
            },
            Track {
                net: sig_blind,
                layer: LayerId::TOP,
                start: Point::mm(13.0, 15.0),
                end: p_blind,
                width: Nm(200_000),
            },
            Track {
                net: sig_blind,
                layer: LayerId::BOTTOM,
                start: p_blind,
                end: Point::mm(17.0, 15.0),
                width: Nm(200_000),
            },
            Track {
                net: sig_1layer,
                layer: LayerId::TOP,
                start: Point::mm(13.0, 5.0),
                end: p_1layer,
                width: Nm(200_000),
            },
            Track {
                net: sig_1layer,
                layer: LayerId::BOTTOM,
                start: Point::nm(p_1layer.x.0 + 1_000_000, p_1layer.y.0),
                end: Point::mm(17.0, 5.0),
                width: Nm(200_000),
            },
        ];
        let base_vias = vec![
            Via {
                net: sig1,
                position: p1,
                diameter: Nm(700_001),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            Via {
                net: sig2,
                position: p2,
                diameter: Nm(700_001),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            // Blind via (end_layer != BOTTOM) -> skipped
            Via {
                net: sig_blind,
                position: p_blind,
                diameter: Nm(700_001),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::TOP,
            },
            // Single-layer connected via -> skipped
            Via {
                net: sig_1layer,
                position: p_1layer,
                diameter: Nm(700_001),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
        ];
        let pour = fill_zones(&board, &tracks, &base_vias).expect("fill");

        // 1. max_distance_nm = 0 and max_vias = Some(0) both return 0
        let mut v_zero = base_vias.clone();
        let o_zero_d = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut v_zero,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig {
                    max_distance_nm: 0,
                    max_vias: None,
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert_eq!(o_zero_d.return_path_vias, 0);
        let o_zero_cap = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut v_zero,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig {
                    max_distance_nm: 2_000_000,
                    max_vias: Some(0),
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert_eq!(o_zero_cap.return_path_vias, 0);

        // 2. Exact r_min = 350_001 + 350_001 + 200_000 + 16 = 900_018:
        // With max_distance_nm = 1_500_000 (NOT aligned with r_min!), both sig1 and sig2 MUST
        // place a via on ring 0 at exact radius r_min = 900_018 (kills sig_copper_r / cand_copper_r
        // `(d + 1) / 2` mutations AND exact angle/tie-breaker mutations!).
        let r_min = 900_018;
        let mut v_ring0 = base_vias.clone();
        let o_ring0 = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut v_ring0,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig {
                    max_distance_nm: 1_500_000,
                    max_vias: None,
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert_eq!(
            o_ring0.return_path_vias, 2,
            "only sig1 and sig2 should get return-path vias"
        );
        let placed_gnd: Vec<&Via> = v_ring0.iter().filter(|v| v.net == gnd).collect();
        assert_eq!(placed_gnd.len(), 2);
        // On ring r_min = 900_018 around p2 = (20_000_000, 10_000_000), horizontal tracks block
        // angles near 0 and PI; among the 32 samples, compute the exact expected best point.
        let p2_via = placed_gnd
            .iter()
            .find(|v| v.position.distance_nm(p2) < 2_000_000.0)
            .expect("via near p2");
        let dist_p2 = p2_via.position.distance_nm(p2);
        assert!(
            (dist_p2 - r_min as f64).abs() < 0.6,
            "expected ring 0 placement at exact r_min={r_min}, got dist={dist_p2}"
        );
        // Verify exact angle & tie-breaker: on ring r_min=900_018 around p2=(20_000_000, 10_000_000),
        // k=23 has dx=-175_585, dy=-882_724 (hypot = 900_017.64 < 900_018.0), exercising both
        // cos(angle), sin(angle), exact r_min, and `total_cmp == Ordering::Less`.
        assert_eq!(
            p2_via.position,
            Point::nm(19_824_415, 9_117_276),
            "exact angle/tie-breaker must pick k=23 on ring r_min=900_018"
        );

        // 2b. Exact `d > max_dist_f` boundary (kills `>` -> `==` and `>` -> `>=`):
        // With `max_distance_nm = r_min` and vertical keepouts blocking all angles except +Y/-Y
        // (where `d == max_dist_f` EXACTLY), must still place a via at `(p2.x, p2.y - r_min)`!
        let mut board_narrow = board.clone();
        board_narrow.keepouts.push(pcb_core::Keepout {
            name: "BLK_LEFT".into(),
            rect: Rect::new(
                Point::nm(p2.x.0 - 1_500_000, p2.y.0 - 1_500_000),
                Point::nm(p2.x.0 - 400_000, p2.y.0 + 1_500_000),
            ),
            polygon: None,
            layers: pcb_core::LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });
        board_narrow.keepouts.push(pcb_core::Keepout {
            name: "BLK_RIGHT".into(),
            rect: Rect::new(
                Point::nm(p2.x.0 + 400_000, p2.y.0 - 1_500_000),
                Point::nm(p2.x.0 + 1_500_000, p2.y.0 + 1_500_000),
            ),
            polygon: None,
            layers: pcb_core::LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });
        let mut v_exact = base_vias.clone();
        let o_exact = run_emi_stitching(
            &board_narrow,
            &pour,
            &tracks,
            &mut v_exact,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig {
                    max_distance_nm: r_min,
                    max_vias: None,
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert!(
            v_exact
                .iter()
                .any(|v| v.net == gnd && v.position == Point::nm(p2.x.0, p2.y.0 - r_min)),
            "exact d == max_dist_f at k=24 must be accepted (placed={})",
            o_exact.return_path_vias
        );

        // 3. Global max_vias = Some(1) with rp_cfg.max_vias = None stops at 1 (kills global_placed_before + placed -> *)
        let mut v_gcap = base_vias.clone();
        let o_gcap = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut v_gcap,
            &EmiStitchingConfig {
                max_vias: Some(1),
                return_path: Some(ReturnPathStitchConfig {
                    max_distance_nm: 2_000_000,
                    max_vias: None,
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert_eq!(o_gcap.return_path_vias, 1);

        // 4. Sub-config rp_cfg.max_vias = Some(1) with global None stops at 1
        let mut v_scap = base_vias.clone();
        let o_scap = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut v_scap,
            &EmiStitchingConfig {
                max_vias: None,
                return_path: Some(ReturnPathStitchConfig {
                    max_distance_nm: 2_000_000,
                    max_vias: Some(1),
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert_eq!(o_scap.return_path_vias, 1);

        // 5. Dedup boundary: existing GND via at diagonal (1mm, 1mm) from p1 (dist = 1_414_213.562 nm)
        // with max_distance_nm = 1_414_213 -> must satisfy p1 via `max_dist_f + 1.0`!
        let mut v_dedup = base_vias.clone();
        v_dedup.push(Via {
            net: gnd,
            position: Point::nm(p1.x.0 + 1_000_000, p1.y.0 + 1_000_000),
            diameter: Nm(700_001),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        });
        let o_dedup = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut v_dedup,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig {
                    max_distance_nm: 1_414_213,
                    max_vias: None,
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert_eq!(
            o_dedup.return_path_vias, 1,
            "p1 is already satisfied by diagonal GND via; only p2 needs one"
        );
    }

    #[test]
    fn closed_loop_and_build_fence_loops_exact_geometry() {
        use i_overlay::i_float::int::point::IntPoint;

        // normalize_contour_start: min vertex at index 2; duplicate min keeps first occurrence
        let raw = vec![
            IntPoint::new(1000, 2000),
            IntPoint::new(1000, 0),
            IntPoint::new(0, 0),
            IntPoint::new(0, 2000),
        ];
        let norm = normalize_contour_start(&raw);
        assert_eq!(
            norm,
            vec![
                Point::nm(0, 0),
                Point::nm(0, 2000),
                Point::nm(1000, 2000),
                Point::nm(1000, 0),
            ]
        );
        let dup_min = vec![
            IntPoint::new(0, 0),
            IntPoint::new(100, 0),
            IntPoint::new(0, 0),
            IntPoint::new(0, 100),
        ];
        assert_eq!(
            normalize_contour_start(&dup_min),
            vec![
                Point::nm(0, 0),
                Point::nm(100, 0),
                Point::nm(0, 0),
                Point::nm(0, 100),
            ]
        );

        // ClosedLoop::from_contour: < 3 pts -> None; 3 zero-len pts -> None; valid triangle -> Some
        assert!(
            ClosedLoop::from_contour(&vec![IntPoint::new(0, 0), IntPoint::new(100, 0)]).is_none()
        );
        assert!(
            ClosedLoop::from_contour(&vec![
                IntPoint::new(5, 5),
                IntPoint::new(5, 5),
                IntPoint::new(5, 5),
            ])
            .is_none()
        );
        let tri = ClosedLoop::from_contour(&vec![
            IntPoint::new(0, 0),
            IntPoint::new(3000, 0),
            IntPoint::new(0, 4000),
        ])
        .expect("valid triangle");
        assert!((tri.total_len - 12_000.0).abs() < 1e-6);

        // ClosedLoop::sample on rectangle (0,0)-(1000,0)-(1000,2000)-(0,2000) (total_len = 6000)
        let rect_loop = ClosedLoop::from_contour(&vec![
            IntPoint::new(0, 0),
            IntPoint::new(1000, 0),
            IntPoint::new(1000, 2000),
            IntPoint::new(0, 2000),
        ])
        .expect("rect loop");
        assert_eq!(rect_loop.sample(0.0), Point::nm(0, 0));
        assert_eq!(rect_loop.sample(500.0), Point::nm(500, 0));
        assert_eq!(rect_loop.sample(1500.0), Point::nm(1000, 500));
        assert_eq!(rect_loop.sample(3500.0), Point::nm(500, 2000));
        assert_eq!(rect_loop.sample(5000.0), Point::nm(0, 1000));
        assert_eq!(rect_loop.sample(-500.0), Point::nm(0, 500));
        // Tiny negative s wraps to exact total_len in f64; `.min(self.pts.len() - 1)` prevents OOB
        assert_eq!(rect_loop.sample(-1e-15), Point::nm(0, 0));

        // build_fence_loops with odd via_diameter = 800_001 and perimeter_offset_nm = Some(0):
        // legal_min_inset = 250_000 + 400_001 + 32 = 650_033
        let (mut board, _) = make_dual_gnd_board(20.0, 20.0);
        board.rules.via_diameter = Nm(800_001);
        board.rules.via_drill = Nm(400_000);
        board.rules.edge_clearance = Nm(250_000);
        let emi_cfg = EmiStitchingConfig::default();
        let fence_cfg = ViaFenceConfig {
            perimeter_offset_nm: Some(0),
            ..ViaFenceConfig::default()
        };
        let loops = build_fence_loops(&board, &emi_cfg, &fence_cfg).expect("loops");
        assert_eq!(loops.len(), 1);
        assert_eq!(
            loops[0].pts,
            vec![
                Point::nm(650_033, 650_033),
                Point::nm(19_349_967, 650_033),
                Point::nm(19_349_967, 19_349_967),
                Point::nm(650_033, 19_349_967),
            ]
        );
    }

    #[test]
    fn fence_and_grid_edge_cases_slide_direction_dedup_and_global_budget() {
        let (mut board, gnd) = make_dual_gnd_board(20.0, 20.0);
        let sig = NetId(88);
        let pour = fill_zones(&board, &[], &[]).expect("fill");

        // Zero spacing / zero pitch / zero max_vias -> 0 placed
        let mut v = Vec::new();
        assert_eq!(
            run_emi_stitching(
                &board,
                &pour,
                &[],
                &mut v,
                &EmiStitchingConfig {
                    edge_fence: Some(ViaFenceConfig {
                        spacing_nm: 0,
                        ..ViaFenceConfig::default()
                    }),
                    grid: Some(StitchGridConfig {
                        pitch_nm: 0,
                        ..StitchGridConfig::default()
                    }),
                    ..EmiStitchingConfig::default()
                }
            )
            .unwrap()
            .total_placed(),
            0
        );
        assert_eq!(
            run_emi_stitching(
                &board,
                &pour,
                &[],
                &mut v,
                &EmiStitchingConfig {
                    edge_fence: Some(ViaFenceConfig {
                        max_vias: Some(0),
                        ..ViaFenceConfig::default()
                    }),
                    grid: Some(StitchGridConfig {
                        max_vias: Some(0),
                        ..StitchGridConfig::default()
                    }),
                    ..EmiStitchingConfig::default()
                }
            )
            .unwrap()
            .total_placed(),
            0
        );

        // Global budget across fence (max 2) + grid with global max 3 -> grid places EXACTLY 1
        // (kills global_placed_before + placed -> * in run_stitch_grid_pass!)
        let mut v_combo = Vec::new();
        let o_combo = run_emi_stitching(
            &board,
            &pour,
            &[],
            &mut v_combo,
            &EmiStitchingConfig {
                max_vias: Some(3),
                edge_fence: Some(ViaFenceConfig {
                    max_vias: Some(2),
                    ..ViaFenceConfig::default()
                }),
                grid: Some(StitchGridConfig {
                    pitch_nm: 5_000_000,
                    pattern: GridPattern::Orthogonal,
                    max_vias: None,
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .unwrap();
        assert_eq!(o_combo.fence_vias, 2);
        assert_eq!(o_combo.grid_vias, 1);

        // Fence negative slide & slid-point dedup using uniform closed-loop subdivision:
        // Block nominal station k=1 AND all +delta up to +max_slide with a foreign track,
        // so fence MUST slide in the NEGATIVE (-delta) direction!
        let fence_cfg = ViaFenceConfig {
            spacing_nm: 3_000_000,
            perimeter_offset_nm: None,
            include_cutouts: false,
            max_vias: None,
        };
        let emi_cfg = EmiStitchingConfig {
            edge_fence: Some(fence_cfg.clone()),
            ..EmiStitchingConfig::default()
        };
        let loops = build_fence_loops(&board, &emi_cfg, &fence_cfg).expect("loops");
        let (_, effective_step, max_slide, dedup_r) =
            fence_loop_subdivision(loops[0].total_len, fence_cfg.spacing_nm as f64)
                .expect("subdiv");
        let nom_k1 = loops[0].sample(effective_step);
        let pos_k1 = loops[0].sample(effective_step + 400_000.0);
        // Foreign track covering [nom_k1, nom_k1 + 0.8mm] blocks delta=0 and all +delta!
        let blocker = vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: nom_k1,
            end: Point::nm(pos_k1.x.0 + 400_000, pos_k1.y.0),
            width: Nm(200_000),
        }];
        // Existing same-net via at s = 3*effective_step + 0.6*effective_step (> dedup_r)
        let nom_k3 = loops[0].sample(3.0 * effective_step);
        let nearby_ok = loops[0].sample(3.6 * effective_step);
        let mut vias_slide = vec![Via {
            net: gnd,
            position: nearby_ok,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        }];
        let _ =
            run_emi_stitching(&board, &pour, &blocker, &mut vias_slide, &emi_cfg).expect("slide");

        // Must have placed a via in the NEGATIVE (-X) direction from nom_k1, within max_slide!
        assert!(
            vias_slide.iter().any(|v| {
                v.position.y == nom_k1.y
                    && v.position.x.0 < nom_k1.x.0
                    && ((nom_k1.x.0 - v.position.x.0) as f64) <= max_slide + 1.0
            }),
            "expected fence via slid in negative direction within effective_step/4 of nom_k1"
        );
        // Must have placed a via at exact nom_k3 (0.6*effective_step > dedup_r from nearby_ok)
        assert!(
            vias_slide.iter().any(|v| v.position == nom_k3),
            "station 0.6*effective_step from existing via must NOT be deduped when dedup_r = 0.5*effective_step"
        );

        // Also test slid-point dedup (delta != 0.0 && has_same_net_contact_within):
        // Block exact nom_k2 with a tiny foreign pad, and put an existing same-net via at
        // s = 2*effective_step + dedup_r + 100um (so nom_k2 is NOT deduped at delta=0, while
        // +delta moves closer than dedup_r -> MUST be deduped so it slides to -delta instead!).
        let nom_k2 = loops[0].sample(2.0 * effective_step);
        let dedup_v_pos = loops[0].sample(2.0 * effective_step + dedup_r + 100_000.0);
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(99),
            name: "TINY".into(),
            position: nom_k2,
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(100_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: pcb_core::LayerSet::Single(LayerId::TOP),
            net: Some(sig),
            zone_connect: None,
        });
        let pour2 = fill_zones(&board, &[], &[]).expect("fill");
        let mut vias_sd = vec![Via {
            net: gnd,
            position: dedup_v_pos,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        }];
        let _ = run_emi_stitching(&board, &pour2, &[], &mut vias_sd, &emi_cfg).expect("slid dedup");
        // Every placed via must respect dedup_r from dedup_v_pos!
        for placed_v in &vias_sd[1..] {
            assert!(
                placed_v.position.distance_nm(dedup_v_pos) >= dedup_r - 1.0,
                "slid fence via must respect effective_step/2 dedup against existing same-net via"
            );
        }

        // Positive-slide preference (+delta before -delta), intermediate slide step (< max_slide),
        // and max_slide = effective_step * 0.25 cap (wide blocker > ±max_slide must NOT slide past):
        let nom_k4 = loops[0].sample(4.0 * effective_step);
        let wide_blk = vec![
            // Wide blocker centered on nom_k4 covering [-0.8mm, +0.8mm] -> blocks entire ±max_slide!
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::nm(nom_k4.x.0 - 800_000, nom_k4.y.0),
                end: Point::nm(nom_k4.x.0 + 800_000, nom_k4.y.0),
                width: Nm(200_000),
            },
        ];
        // Tiny 100um pad on nom_k2 (already in `board.pads`) has NO dedup via now ->
        // both +delta and -delta are legal, and +delta MUST win at an intermediate step < 650um!
        let mut vias_pref = Vec::new();
        let _ =
            run_emi_stitching(&board, &pour2, &wide_blk, &mut vias_pref, &emi_cfg).expect("pref");
        let slid_k2 = vias_pref
            .iter()
            .min_by(|a, b| {
                a.position
                    .distance_nm(nom_k2)
                    .total_cmp(&b.position.distance_nm(nom_k2))
            })
            .expect("slid via near nom_k2");
        assert!(
            slid_k2.position.x.0 > nom_k2.x.0,
            "symmetric blocker must prefer +delta over -delta (got {:?} vs nom {:?})",
            slid_k2.position,
            nom_k2
        );
        let slid_k2_dist = slid_k2.position.distance_nm(nom_k2);
        assert!(
            slid_k2_dist < 650_000.0,
            "intermediate slide step must place closer than max_slide={max_slide}, got {slid_k2_dist}"
        );
        // Wide blocker at nom_k4 must prevent ANY via within 1.4mm of nom_k4 (kills max_slide * 0.25 -> + 0.25!)
        assert!(
            vias_pref
                .iter()
                .all(|v| v.position.distance_nm(nom_k4) > 1_400_000.0),
            "wide ±0.8mm blocker must not be bypassed by sliding past effective_step/4={max_slide}"
        );

        // Single-layer coverage rejection in run_via_fence_pass (kills covered_layer_count < 2 -> > 2):
        let mut b_half = Board::builder("half_pour", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gh = b_half.add_net("GND");
        b_half.add_tht_pad(
            "G1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gh),
        );
        // TOP pour covers only x=0.4..10.0; BOTTOM pour covers full x=0.4..19.6
        b_half.add_zone(
            gh,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(0.4, 0.4, 10.0, 19.6)),
            Nm::from_um(250),
        );
        b_half.add_zone(
            gh,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6)),
            Nm::from_um(250),
        );
        let board_half = b_half.build();
        let pour_half = fill_zones(&board_half, &[], &[]).expect("fill");
        let mut vias_half = Vec::new();
        let _ = run_emi_stitching(&board_half, &pour_half, &[], &mut vias_half, &emi_cfg)
            .expect("half");
        assert!(!vias_half.is_empty());
        assert!(
            vias_half.iter().all(|v| v.position.x.0 <= 10_000_000),
            "fence must not place vias where only 1 layer has pour coverage"
        );
    }

    #[test]
    fn build_fence_loops_handles_extreme_perimeter_offset_without_overflow() {
        let mut b = Board::builder("fence_overflow", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let _ = b.add_net("GND");
        let board = b.build();

        let emi_cfg = EmiStitchingConfig::default();
        let fence_cfg = ViaFenceConfig {
            perimeter_offset_nm: Some(i64::MAX),
            ..ViaFenceConfig::default()
        };
        let loops = build_fence_loops(&board, &emi_cfg, &fence_cfg).expect("no overflow");
        assert!(loops.is_empty());
    }

    #[test]
    fn return_path_accepts_reversed_through_via_and_ignores_invalid_track_layers() {
        let (board, gnd) = make_dual_gnd_board(24.0, 20.0);
        let sig = NetId(55);
        let sig_pos = Point::mm(12.0, 10.0);
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(9.0, 10.0),
                end: sig_pos,
                width: Nm::from_um(250),
            },
            Track {
                net: sig,
                layer: LayerId::BOTTOM,
                start: sig_pos,
                end: Point::mm(15.0, 10.0),
                width: Nm::from_um(250),
            },
            // Invalid layer track should be ignored cleanly.
            Track {
                net: sig,
                layer: LayerId(99),
                start: sig_pos,
                end: Point::mm(12.0, 13.0),
                width: Nm::from_um(250),
            },
        ];
        // Reversed Through-Via: start_layer = BOTTOM, end_layer = TOP!
        let mut vias = vec![Via {
            net: sig,
            position: sig_pos,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId::BOTTOM,
            end_layer: LayerId::TOP,
        }];
        let pour = fill_zones(&board, &tracks, &vias).expect("fill");
        let cfg = EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let out = run_emi_stitching(&board, &pour, &tracks, &mut vias, &cfg).expect("emi");
        assert_eq!(
            out.return_path_vias, 1,
            "reversed Through-Via (start=BOTTOM, end=TOP) must receive a Return-Path Via"
        );
        let gnd_via = vias.iter().find(|v| v.net == gnd).expect("placed GND via");
        assert!(gnd_via.position.distance_nm(sig_pos) <= 2_000_000.0);
    }

    #[test]
    fn dedup_honors_pad_connection_none_via_spans_unflashed_tht_and_clipped_spokes() {
        // 4-layer stackup: L0(F.Cu) GND, L1(In1.Cu) GND, L2(In2.Cu) Signal, L3(B.Cu) GND
        // Tests:
        // 1. THT pad with PadConnection::None does NOT contact live pours -> MUST NOT deduplicate
        //    Pass 1 (Return-Path), Pass 2 (Fence), or Pass 3 (Grid)!
        // 2. Blind GND via spanning L0..L1 only contacts {L0, L1}, NOT L3 -> MUST NOT deduplicate
        //    a Pass 1 jump between L1 and L3, nor Pass 3 grid site covering {L0, L1, L3}!
        // 3. Unflashed THT pad solid-flooded on L0/L1/L3 DOES make Electrical Contact -> DOES deduplicate!
        // 4. THT pad with Thermal spokes completely clipped on L3 (via copper-pour keepout) contacts
        //    only {L0, L1} -> MUST NOT deduplicate a Pass 3 site covering {L0, L1, L3}!
        let mut b = Board::builder("dedup_sound", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");

        // Anchor live THT pad far at (2, 2) so all 3 GND pours are live.
        b.add_tht_pad(
            "G_ANCHOR",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );

        let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 29.6, 19.6));
        for layer in [LayerId(0), LayerId(1), LayerId(3)] {
            let mut zo = pcb_core::ZoneOutline::new(gnd, layer, full.clone(), Nm::from_um(250));
            zo.pad_connection = pcb_core::PadConnection::Solid;
            b.add_zone_outline(zo);
        }
        let mut board = b.build();

        // Pad A at (10, 10): GND THT with PadConnection::None (Anti-Pad carved on all 3 layers!).
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(10),
            name: "G_NONE".into(),
            position: Point::mm(10.0, 10.0),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            drill: Some(Nm::from_mm(0.5)),
            layers: pcb_core::LayerSet::All,
            net: Some(gnd),
            zone_connect: Some(pcb_core::PadConnection::None),
        });

        // Pad B at (20, 10): Unflashed GND THT (flashed on L0 only, drill pierces L1 & L3 with Solid flood!).
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(11),
            name: "G_UNFLASHED".into(),
            position: Point::mm(20.0, 10.0),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            drill: Some(Nm::from_mm(0.5)),
            layers: pcb_core::LayerSet::Single(LayerId(0)),
            net: Some(gnd),
            zone_connect: Some(pcb_core::PadConnection::Solid),
        });

        // Pad C at (25, 10): GND THT with Thermal spokes clipped on L3 by a local copper_pours keepout.
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(12),
            name: "G_CLIPPED".into(),
            position: Point::mm(25.0, 10.0),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            drill: Some(Nm::from_mm(0.5)),
            layers: pcb_core::LayerSet::All,
            net: Some(gnd),
            zone_connect: Some(pcb_core::PadConnection::Thermal),
        });
        board.keepouts.push(pcb_core::Keepout {
            name: "CLIP_L3".into(),
            rect: Rect::from_mm(24.2, 9.2, 25.8, 10.8),
            polygon: None,
            layers: pcb_core::LayerSet::Single(LayerId(3)),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });

        // Signal Through-Via at (10.0, 11.4) near G_NONE (dist 1.4 mm < 2.0 mm): jumps F.Cu(0)->B.Cu(3).
        let sig_pos = Point::mm(10.0, 11.4);
        // Blind GND via at (15.0, 10.0) spanning L0..L1 ONLY (misses L3!).
        let blind_pos = Point::mm(15.0, 10.0);
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(8.0, 11.4),
                end: sig_pos,
                width: Nm::from_um(250),
            },
            Track {
                net: sig,
                layer: LayerId(3),
                start: sig_pos,
                end: Point::mm(12.0, 11.4),
                width: Nm::from_um(250),
            },
        ];
        let base_vias = vec![
            Via {
                net: sig,
                position: sig_pos,
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(3),
            },
            Via {
                net: gnd,
                position: blind_pos,
                diameter: board.rules.via_diameter,
                drill: board.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            },
        ];
        let pour = fill_zones(&board, &tracks, &base_vias).expect("fill");

        // Verify ContactMaskTable precomputation directly:
        let pour_index = NetPourIndex::build(&board, &pour, &[gnd]);
        let masks = ContactMaskTable::build(&board, &base_vias, &pour_index);
        // Blind via contacts L0 & L1 only (count == 2, does NOT contact L3).
        let mut mask_all3 = LayerMask::default();
        mask_all3.insert(0);
        mask_all3.insert(1);
        mask_all3.insert(3);
        assert_eq!(masks.via_masks[1].count(), 2);
        assert!(!masks.via_masks[1].contains_all(&mask_all3));
        // Pad A (G_NONE) has 0 live-pour contacts!
        let idx_none = board.pads.iter().position(|p| p.name == "G_NONE").unwrap();
        assert_eq!(masks.pad_masks[idx_none].count(), 0);
        // Pad B (G_UNFLASHED) contacts all 3 layers via solid-flood barrel!
        let idx_unfl = board
            .pads
            .iter()
            .position(|p| p.name == "G_UNFLASHED")
            .unwrap();
        assert!(masks.pad_masks[idx_unfl].contains_all(&mask_all3));
        // Pad C (G_CLIPPED) contacts L0 & L1 only (L3 clipped by keepout)!
        let idx_clip = board
            .pads
            .iter()
            .position(|p| p.name == "G_CLIPPED")
            .unwrap();
        assert_eq!(masks.pad_masks[idx_clip].count(), 2);
        assert!(!masks.pad_masks[idx_clip].contains_all(&mask_all3));

        // Pass 1 (Return-Path): G_NONE is 1.4 mm from sig_pos, but has 0 contacts -> MUST still place!
        let mut vias_rp = base_vias.clone();
        let out_rp = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut vias_rp,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig::default()),
                ..EmiStitchingConfig::default()
            },
        )
        .expect("rp");
        assert_eq!(
            out_rp.return_path_vias, 1,
            "PadConnection::None THT pad must not deduplicate Return-Path Via"
        );

        // Pass 3 (Orthogonal 5mm grid):
        // - Site (15, 10) is offset to (15, 11)? Check lattice (15, 10) vs (15, 5):
        //   Put blind via at (15.0, 11.2) (1.2 mm from lattice (15, 10), < 2.5 mm dedup_r):
        //   blind via only covers {L0, L1} while (15, 10) covers {L0, L1, L3} -> (15, 10) MUST be placed!
        // - Unflashed THT at (20, 10) covers {L0, L1, L3} -> lattice (20, 10) is deduped (and drill-occupied),
        //   and if we shift G_UNFLASHED to (20.0, 11.2), lattice (20, 10) IS deduplicated!
        let mut board_grid = board.clone();
        board_grid
            .pads
            .iter_mut()
            .find(|p| p.name == "G_NONE")
            .unwrap()
            .position = Point::mm(10.0, 11.2);
        board_grid
            .pads
            .iter_mut()
            .find(|p| p.name == "G_UNFLASHED")
            .unwrap()
            .position = Point::mm(20.0, 11.2);
        board_grid
            .pads
            .iter_mut()
            .find(|p| p.name == "G_CLIPPED")
            .unwrap()
            .position = Point::mm(25.0, 11.2);
        board_grid.keepouts[0].rect = Rect::from_mm(24.2, 10.4, 25.8, 12.0);
        let base_grid_vias = vec![Via {
            net: gnd,
            position: Point::mm(15.0, 11.2),
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        }];
        let pour_grid = fill_zones(&board_grid, &[], &base_grid_vias).expect("fill grid");
        let mut vias_grid = base_grid_vias;
        let _ = run_emi_stitching(
            &board_grid,
            &pour_grid,
            &[],
            &mut vias_grid,
            &EmiStitchingConfig {
                grid: Some(StitchGridConfig {
                    pitch_nm: 5_000_000,
                    pattern: GridPattern::Orthogonal,
                    max_vias: None,
                }),
                ..EmiStitchingConfig::default()
            },
        )
        .expect("grid");
        assert!(
            vias_grid
                .iter()
                .any(|v| v.position == Point::mm(10.0, 10.0)),
            "PadConnection::None THT pad 1.2mm away must NOT dedup lattice (10, 10)"
        );
        assert!(
            vias_grid
                .iter()
                .any(|v| v.position == Point::mm(15.0, 10.0)),
            "blind via missing L3 1.2mm away must NOT dedup lattice (15, 10)"
        );
        assert!(
            !vias_grid
                .iter()
                .any(|v| v.position == Point::mm(20.0, 10.0)),
            "unflashed THT solid-flooded on all 3 layers 1.2mm away MUST dedup lattice (20, 10)"
        );
        assert!(
            vias_grid
                .iter()
                .any(|v| v.position == Point::mm(25.0, 10.0)),
            "clipped-spoke THT missing L3 1.2mm away must NOT dedup lattice (25, 10)"
        );
    }

    #[test]
    fn via_fence_uniform_subdivision_closes_seam_gap_and_handles_single_station_loop() {
        // 1. Seam gap closure on an unobstructed 20x20 mm dual-GND perimeter with spacing = 3.0 mm:
        //    Place the live anchor THT pad at the center (10, 10) so no perimeter station is
        //    deduplicated by a nearby pad. Every consecutive pair of fence vias around the
        //    perimeter (including wrap-around between last and first!) must have Euclidean
        //    distance <= spacing_nm + 1 um!
        let mut b = Board::builder("seam_closure", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        b.add_tht_pad(
            "G_CENTER",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
        b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
        let board = b.build();

        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let fence_cfg = ViaFenceConfig {
            spacing_nm: 3_000_000,
            perimeter_offset_nm: None,
            include_cutouts: false,
            max_vias: None,
        };
        let emi_cfg = EmiStitchingConfig {
            edge_fence: Some(fence_cfg.clone()),
            ..EmiStitchingConfig::default()
        };
        let loops = build_fence_loops(&board, &emi_cfg, &fence_cfg).expect("loops");
        let (n, eff_step, _, _) =
            fence_loop_subdivision(loops[0].total_len, 3_000_000.0).expect("subdiv");
        assert!(n >= 24 && eff_step <= 3_000_000.0);

        let mut vias = Vec::new();
        let out = run_emi_stitching(&board, &pour, &[], &mut vias, &emi_cfg).expect("fence");
        assert_eq!(
            out.fence_vias, n,
            "unobstructed uniform closed loop must place all {n} stations with zero seam gap"
        );
        for i in 0..vias.len() {
            let next = (i + 1) % vias.len();
            let d = vias[i].position.distance_nm(vias[next].position);
            assert!(
                d <= 3_000_000.0 + 1_000.0,
                "wrap-around/adjacent fence gap between via {i} and {next} exceeded spacing_nm: {:.3} mm",
                d / 1_000_000.0
            );
        }

        // 2. Single-station tiny loop (n == 1) uses dedup_r = spacing / 2:
        let (n1, eff1, slide1, dedup1) =
            fence_loop_subdivision(1_200_000.0, 3_000_000.0).expect("n==1");
        assert_eq!(n1, 1);
        assert!((eff1 - 1_200_000.0).abs() < 1e-6);
        assert!((slide1 - 300_000.0).abs() < 1e-6);
        assert!((dedup1 - 1_500_000.0).abs() < 1e-6);
        assert!(fence_loop_subdivision(f64::NAN, 3_000_000.0).is_none());
        assert!(fence_loop_subdivision(0.0, 3_000_000.0).is_none());
        assert!(fence_loop_subdivision(usize::MAX as f64, 1.0).is_none());
        assert!(fence_loop_subdivision(1e30, 1.0).is_none());

        // 3. Exact alternating slide deltas order: 0, +1/8, -1/8, +2/8, -2/8, ..., +1, -1
        let deltas = fence_slide_deltas(800_000.0);
        assert_eq!(deltas[0], 0.0);
        for step in 1..=FENCE_SLIDE_STEPS {
            let expected = 100_000.0 * (step as f64);
            assert!((deltas[2 * step - 1] - expected).abs() < 1e-6);
            assert!((deltas[2 * step] + expected).abs() < 1e-6);
        }
    }

    #[test]
    fn layer_mask_supports_more_than_64_layers() {
        let mut a = LayerMask::default();
        a.insert(0);
        a.insert(63);
        a.insert(64); // bit_idx=0 -> word=0, bit=0
        a.insert(65); // bit_idx=1 -> word=0, bit=1 (kills / -> % and / -> *)
        a.insert(130); // bit_idx=66 -> word=1, bit=2 (kills - -> +)
        assert_eq!(a.count(), 5);
        assert_eq!(a.low, 1u64 | (1u64 << 63));
        assert_eq!(a.high, vec![0b11u64, 1u64 << 2]);

        let mut req = LayerMask::default();
        req.insert(63);
        req.insert(130);
        assert!(a.contains_all(&req));
        assert!(a.intersects(&req));

        req.insert(131);
        assert!(!a.contains_all(&req));
        assert!(a.intersects(&req));

        let mut disjoint = LayerMask::default();
        disjoint.insert(66);
        disjoint.insert(131);
        assert!(!a.intersects(&disjoint));
    }

    #[test]
    fn contact_mask_and_pass1_pass2_edge_predicates_are_exact() {
        // 1. ContactMaskTable::build: invalid via layer & inside-bbox-but-outside-L-notch via
        //    must both produce empty contact masks.
        let (board2, gnd2) = make_dual_gnd_board(20.0, 20.0);
        let l_shape = pcb_core::FilledPolygon::new(
            Polygon::new(vec![
                Point::mm(2.0, 2.0),
                Point::mm(10.0, 2.0),
                Point::mm(10.0, 6.0),
                Point::mm(6.0, 6.0),
                Point::mm(6.0, 10.0),
                Point::mm(2.0, 10.0),
            ]),
            Vec::new(),
        );
        let synth_pour = PourResult {
            zones: vec![
                pcb_core::FilledZone {
                    net: gnd2,
                    layer: LayerId::TOP,
                    polygons: vec![l_shape.clone()],
                    clearance: None,
                    kind: FilledZoneKind::Pour,
                },
                pcb_core::FilledZone {
                    net: gnd2,
                    layer: LayerId::BOTTOM,
                    polygons: vec![l_shape],
                    clearance: None,
                    kind: FilledZoneKind::Pour,
                },
            ],
            ..PourResult::default()
        };
        let pidx = NetPourIndex::build(&board2, &synth_pour, &[gnd2]);
        let test_vias = vec![
            // Inside L-shape bbox (2..10, 2..10) but in the empty notch at (8, 8):
            Via {
                net: gnd2,
                position: Point::mm(8.0, 8.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            // Invalid layer LayerId(99) at (4, 4) inside L-shape:
            Via {
                net: gnd2,
                position: Point::mm(4.0, 4.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId::TOP,
                end_layer: LayerId(99),
            },
        ];
        let masks = ContactMaskTable::build(&board2, &test_vias, &pidx);
        assert_eq!(
            masks.via_masks[0].count(),
            0,
            "via inside polygon bbox notch must not count as contacting"
        );
        assert_eq!(
            masks.via_masks[1].count(),
            0,
            "via with invalid end_layer must not count as contacting"
        );

        // 2. Pass 1 dedup (`intersects(a) && intersects(b)`) & candidate site check
        //    (`!intersects(a) || !intersects(b)`):
        //    4-layer board: L0(Signal), L1(Power GND full), L2(Signal), L3(Signal GND right-half x>=10.6).
        //    Signal via at (10.0, 10.0) jumps L0->L3 (ref_a={L1}, ref_b={L3}).
        //    - Blind GND via at (10.0, 11.2) spans L0..L1 ONLY (touches ref_a={L1}, NOT ref_b={L3}):
        //      must NOT deduplicate the Return-Path Via!
        //    - Candidate points on the left (x < 10.6) touch ONLY ref_a={L1}, NOT ref_b={L3}, so
        //      the placed Return-Path Via MUST land on the right (x >= 10.6) where BOTH layers exist!
        let mut b4 =
            Board::builder("rp_asym", Rect::from_mm(0.0, 0.0, 24.0, 20.0)).custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gnd4 = b4.add_net("GND");
        let sig4 = b4.add_net("SIG");
        b4.add_tht_pad(
            "G1",
            Point::mm(18.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd4),
        );
        b4.add_zone(
            gnd4,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.4, 0.4, 23.6, 19.6)),
            Nm::from_um(250),
        );
        b4.add_zone(
            gnd4,
            LayerId(3),
            Polygon::from_rect(Rect::from_mm(10.6, 0.4, 23.6, 19.6)),
            Nm::from_um(250),
        );
        let board4 = b4.build();
        let sig_pt = Point::mm(10.0, 10.0);
        let tracks4 = vec![
            Track {
                net: sig4,
                layer: LayerId(0),
                start: Point::mm(7.0, 10.0),
                end: sig_pt,
                width: Nm::from_um(250),
            },
            Track {
                net: sig4,
                layer: LayerId(3),
                start: sig_pt,
                end: Point::mm(10.0, 13.0),
                width: Nm::from_um(250),
            },
        ];
        let mut vias4 = vec![
            Via {
                net: sig4,
                position: sig_pt,
                diameter: board4.rules.via_diameter,
                drill: board4.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(3),
            },
            // Blind GND via 1.2mm away touching L1 ONLY (not L3!):
            Via {
                net: gnd4,
                position: Point::mm(10.0, 8.8),
                diameter: board4.rules.via_diameter,
                drill: board4.rules.via_drill,
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            },
        ];
        let pour4 = fill_zones(&board4, &tracks4, &vias4).expect("fill4");
        let out4 = run_emi_stitching(
            &board4,
            &pour4,
            &tracks4,
            &mut vias4,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig::default()),
                ..EmiStitchingConfig::default()
            },
        )
        .expect("rp4");
        assert_eq!(
            out4.return_path_vias, 1,
            "blind via touching only ref_mask_a must NOT dedup Pass 1"
        );
        let placed_rp = vias4.last().unwrap();
        assert!(
            placed_rp.position.x >= Nm::from_mm(10.6),
            "Return-Path Via must touch BOTH ref_mask_a and ref_mask_b, got {:?}",
            placed_rp.position
        );

        // 3. Pass 2 nominal_pt branch checks (`nom_mask.count() >= 2` vs local gap `m.count() >= 2`):
        //    3-layer board (L0, L1, L2 all GND pours).
        //    - Near station k=1 (3-layer pour), place a blind L0..L1 via 0.8mm away:
        //      nom_mask has 3 layers, blind via only has 2 -> MUST NOT dedup station k=1!
        //    - On station k=3, place a tiny copper_pours keepout so nominal_pt sits in a 0-layer
        //      local gap (`nom_mask.count() == 0 < 2`), while a full 3-layer GND via sits 0.9mm away
        //      from nominal_pt (within dedup_r): `m.count() >= 2` is true so station k=3 MUST skip
        //      sliding (placing NO via within 1.4mm of nominal_pt)!
        let mut b3 = Board::builder("fence_masks", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let gnd3 = b3.add_net("GND");
        b3.add_tht_pad(
            "G_CTR",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd3),
        );
        let full3 = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
        for lid in [LayerId(0), LayerId(1), LayerId(2)] {
            b3.add_zone(gnd3, lid, full3.clone(), Nm::from_um(250));
        }
        let mut board3 = b3.build();
        let fence_cfg3 = ViaFenceConfig::default();
        let emi_cfg3 = EmiStitchingConfig {
            edge_fence: Some(fence_cfg3.clone()),
            ..EmiStitchingConfig::default()
        };
        let loops3 = build_fence_loops(&board3, &emi_cfg3, &fence_cfg3).expect("loops3");
        let (_, eff3, _, _) =
            fence_loop_subdivision(loops3[0].total_len, fence_cfg3.spacing_nm as f64)
                .expect("subdiv3");
        let nom1 = loops3[0].sample(eff3);
        let nom3 = loops3[0].sample(3.0 * eff3);

        // Local copper-pour-only keepout right on nom3 (0.3mm wide -> slides within ±0.73mm still land in copper!)
        board3.keepouts.push(pcb_core::Keepout {
            name: "GAP_NOM3".into(),
            rect: Rect::from_center_size(nom3, Nm::from_um(300), Nm::from_um(300)),
            polygon: None,
            layers: pcb_core::LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });

        let blind_near_nom1 = Via {
            net: gnd3,
            position: Point::nm(nom1.x.0, nom1.y.0 + 800_000),
            diameter: board3.rules.via_diameter,
            drill: board3.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(1), // misses LayerId(2)!
        };
        // Place `full_near_nom3` at 1.3 mm along -X from `nom3` (< dedup_r ≈ 1.472 mm so `nom3`
        // is satisfied, while sliding +X by +0.5 mm moves to 1.8 mm > dedup_r!). Thus if the
        // local-gap `m.count() >= 2` predicate fails, station k=3 slides +X and places a via!
        let full_near_nom3 = Via {
            net: gnd3,
            position: Point::nm(nom3.x.0 - 1_300_000, nom3.y.0),
            diameter: board3.rules.via_diameter,
            drill: board3.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(2), // covers all 3 layers!
        };
        let mut vias3 = vec![blind_near_nom1, full_near_nom3];
        let pour3 = fill_zones(&board3, &[], &vias3).expect("fill3");
        let _ = run_emi_stitching(&board3, &pour3, &[], &mut vias3, &emi_cfg3).expect("fence3");
        let added3 = &vias3[2..];
        assert!(
            added3.iter().any(|v| v.position == nom1),
            "2-layer blind via near 3-layer nom1 must NOT dedup station k=1"
        );
        assert!(
            added3
                .iter()
                .all(|v| v.position.distance_nm(nom3) > 1_200_000.0),
            "full 3-layer via within dedup_r of local-gap nom3 MUST skip sliding at station k=3"
        );
    }
}
