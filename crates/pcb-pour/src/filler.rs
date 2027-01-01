//! Core zone-filling algorithm implementing ADR-0006.

#[cfg(test)]
mod tests;
mod thermals;

use std::cmp::Reverse;
use std::mem::size_of;
use std::sync::Arc;

use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShape, IntShapes};
use pcb_core::{
    Board, CopperGraphicShape, FilledPolygon, FilledZone, IslandRemoval, Layer, LayerId, NetId, Nm,
    Pad, PadConnection, Point, Polygon, Track, Via, ZoneOutline,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::connectivity::{CandidateZone, extract_and_prune_dead_copper};
use crate::geom::{
    board_substrate_inset, board_substrate_inset_by, ceil_half_i64, circumscribed_capsule,
    circumscribed_circle, circumscribed_pad_drill_halo, circumscribed_track_halo,
    difference_shapes, difference_with_contours, int_shapes_to_filled_polygons, intersect_shapes,
    morphological_opening, offset_shapes_outward_conservative, polygon_to_ccw_contour,
    push_pad_halo, rect_to_ccw_contour, union_contours, validate_board_coordinates,
};
use crate::legality::{LEGAL_SAFETY_EPS_NM, StaticLegalityIndex};
use crate::{DeadCopperIsland, PourError, PourResult, StarvedThermalPad, par_try_map};
use pcb_core::legality::NetClearanceIndex;

/// Fill all declared **Zone Outlines** (`board.zones`) against the board's substrate,
/// pads, **Keepouts**, and existing routed `tracks` and `vias`.
///
/// Validates all expanded coordinates against `i_overlay`'s safe `±2^62 nm` range upfront,
/// applies `(Reverse(priority), zone_index)` precedence, runs morphological opening for
/// `min_thickness` before **Thermal Relief** spoke union, and exposes both resulting
/// **Filled Copper Zones** and **Dead Copper** islands in [`PourResult`].
pub fn fill_zones(board: &Board, tracks: &[Track], vias: &[Via]) -> Result<PourResult, PourError> {
    let candidates = fill_candidate_zones(board, tracks, vias)?;
    if candidates.is_empty() {
        return Ok(PourResult::default());
    }

    // Multi-layer connectivity check and Dead Copper extraction / pruning.
    Ok(extract_and_prune_dead_copper(
        board,
        tracks,
        vias,
        std::slice::from_ref(&candidates),
    ))
}

/// Validate all declared **Zone Outlines** (`board.zones`) upfront so `PourError` parity is
/// preserved regardless of which layers are included in a fill pass.
fn validate_zone_outlines(board: &Board) -> Result<(), PourError> {
    for (zi, zone) in board.zones.iter().enumerate() {
        if !board.layers.iter().any(|l| l.id == zone.layer) {
            return Err(PourError::InvalidLayer { layer: zone.layer });
        }
        if zone.outline.vertices.len() < 3 || zone.outline.twice_signed_area_i128() == 0 {
            return Err(PourError::InvalidZoneOutline {
                zone_index: zi,
                reason: "outline polygon must have >= 3 vertices and non-zero area".to_string(),
            });
        }
        if zone.clearance < Nm::ZERO {
            return Err(PourError::InvalidZoneOutline {
                zone_index: zi,
                reason: "clearance must be non-negative".to_string(),
            });
        }
        if zone.min_thickness <= Nm::ZERO {
            return Err(PourError::InvalidZoneOutline {
                zone_index: zi,
                reason: "min_thickness must be positive".to_string(),
            });
        }
        if zone.thermal_gap < Nm::ZERO {
            return Err(PourError::InvalidZoneOutline {
                zone_index: zi,
                reason: "thermal_gap must be non-negative".to_string(),
            });
        }
        if zone.thermal_bridge_width <= Nm::ZERO {
            return Err(PourError::InvalidZoneOutline {
                zone_index: zi,
                reason: "thermal_bridge_width must be positive".to_string(),
            });
        }
    }
    Ok(())
}

/// Fill all declared **Zone Outlines** (`board.zones`) into candidate **Filled Copper Zones**
/// with `(Reverse(priority), zone_index)` precedence, board-edge/cutout insets, **Keepouts**,
/// obstacle halos, morphological opening, and **Thermal Relief** spokes, *without* running
/// **Dead Copper** pruning.
pub(crate) fn fill_candidate_zones(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
) -> Result<Vec<CandidateZone>, PourError> {
    fill_candidate_zones_for_layers(board, tracks, vias, |_| true)
}

/// Layer-filtered variant of [`fill_candidate_zones`] that still validates all `board.zones`
/// upfront (`PourError` parity), fills only copper layers matching `include_layer`, executes
/// independent layers in parallel under a multi-threaded caller Rayon pool, and collects
/// results in deterministic board stackup order.
pub(crate) fn fill_candidate_zones_for_layers(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
    include_layer: impl Fn(&Layer) -> bool + Sync,
) -> Result<Vec<CandidateZone>, PourError> {
    if board.zones.is_empty() {
        return Ok(Vec::new());
    }

    // 1. Validate zone outlines and layers upfront across all `board.zones`.
    validate_zone_outlines(board)?;

    // 2. Upfront coordinate bounds check against ±2^62 nm.
    validate_board_coordinates(board, tracks, vias)?;

    // 3. Compute the inward-conservative legal Board Substrate once (shared across all layers).
    let legal_substrate = board_substrate_inset(board)?;
    if legal_substrate.is_empty() {
        return Ok(Vec::new());
    }

    let net_clearances = NetClearanceIndex::new(board);

    let ctx = LayerFillContext {
        board,
        legal_substrate: &legal_substrate,
        net_clearances: &net_clearances,
        tracks,
        vias,
    };

    // 4. Collect included zoned layers in deterministic board stackup order.
    let mut layer_tasks: Vec<(LayerId, Vec<(usize, &ZoneOutline)>)> = Vec::new();
    for layer in &board.layers {
        if !include_layer(layer) {
            continue;
        }
        let layer_zones: Vec<(usize, &ZoneOutline)> = board
            .zones
            .iter()
            .enumerate()
            .filter(|(_, z)| z.layer == layer.id)
            .collect();
        if !layer_zones.is_empty() {
            layer_tasks.push((layer.id, layer_zones));
        }
    }
    if layer_tasks.is_empty() {
        return Ok(Vec::new());
    }

    let per_layer: Vec<Vec<CandidateZone>> =
        par_try_map(&layer_tasks, |(layer_id, layer_zones)| {
            let mut layer_out = Vec::new();
            fill_layer_zones(&ctx, *layer_id, layer_zones, &mut layer_out)?;
            Ok(layer_out)
        })?;

    let mut candidates = Vec::new();
    for layer_cands in per_layer {
        candidates.extend(layer_cands);
    }

    Ok(candidates)
}

/// Value-typed pour state pairing per-layer candidate zones with their extracted [`PourResult`].
///
/// Passed by value / `&mut` across stitching and Tier 1–3 recovery so rejected speculative
/// candidates can be dropped immediately without mutable rollback state.
pub(crate) struct PourState {
    /// Candidate zones indexed by board stackup layer position (`0..board.layers.len()`).
    ///
    /// Wrapped in `Arc<[CandidateZone]>` so clean layers share polygon buffers in `O(1)` across
    /// `PourContext::refill_for_changes` without cloning untouched `FilledPolygon`s.
    pub(crate) candidates_by_layer: Vec<Arc<[CandidateZone]>>,
    /// Live zones and dead-copper islands extracted from `candidates_by_layer`.
    pub(crate) result: PourResult,
}

impl PourState {
    /// Estimated live heap allocation of this pour state in bytes.
    pub(crate) fn heap_bytes(&self) -> usize {
        let poly_bytes = |p: &FilledPolygon| -> usize {
            p.outer.vertices.capacity() * size_of::<Point>()
                + p.holes.capacity() * size_of::<Polygon>()
                + p.holes
                    .iter()
                    .map(|h| h.vertices.capacity() * size_of::<Point>())
                    .sum::<usize>()
        };
        let cand_bytes: usize = self.candidates_by_layer.capacity()
            * size_of::<Arc<[CandidateZone]>>()
            + self
                .candidates_by_layer
                .iter()
                .map(|layer| {
                    layer.len() * size_of::<CandidateZone>()
                        + layer
                            .iter()
                            .map(|c| {
                                c.polygons.capacity() * size_of::<FilledPolygon>()
                                    + c.polygons.iter().map(poly_bytes).sum::<usize>()
                                    + c.starved_thermals.capacity() * size_of::<StarvedThermalPad>()
                            })
                            .sum::<usize>()
                })
                .sum::<usize>();
        let zone_bytes: usize = self.result.zones.capacity() * size_of::<FilledZone>()
            + self
                .result
                .zones
                .iter()
                .map(|z| {
                    z.polygons.capacity() * size_of::<FilledPolygon>()
                        + z.polygons.iter().map(poly_bytes).sum::<usize>()
                })
                .sum::<usize>();
        let dead_bytes: usize = self.result.dead_copper.capacity() * size_of::<DeadCopperIsland>()
            + self
                .result
                .dead_copper
                .iter()
                .map(|dc| poly_bytes(&dc.polygon))
                .sum::<usize>();
        let starved_bytes: usize =
            self.result.starved_thermals.capacity() * size_of::<StarvedThermalPad>();
        cand_bytes + zone_bytes + dead_bytes + starved_bytes
    }
}

/// Lightweight, immutable (`Sync`) board-invariant pour context constructed once at Stage 2
/// and shared across `PourPipeline` and `PostPourRouter`.
pub(crate) struct PourContext {
    pub(crate) legal_substrate: IntShapes<i64>,
    pub(crate) via_substrate: IntShapes<i64>,
    pub(crate) legality: StaticLegalityIndex,
    pub(crate) layer_zone_nets: Vec<FxHashSet<NetId>>,
}

impl PourContext {
    /// Build board-invariant substrates, static legality index, and per-layer zone-net metadata.
    pub(crate) fn new(board: &Board) -> Result<Self, PourError> {
        validate_zone_outlines(board)?;
        validate_board_coordinates(board, &[], &[])?;

        let legal_substrate = board_substrate_inset(board)?;
        let copper_d = board.rules.via_diameter.max(board.rules.via_drill).0;
        let via_r = ceil_half_i64(copper_d);
        let edge_margin = board
            .rules
            .edge_clearance
            .0
            .max(0)
            .saturating_add(via_r)
            .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64);
        let via_substrate = board_substrate_inset_by(board, edge_margin)?;
        let legality = StaticLegalityIndex::new(board);

        let mut layer_zone_nets: Vec<FxHashSet<NetId>> = (0..board.layers.len())
            .map(|_| FxHashSet::default())
            .collect();
        for z in &board.zones {
            if let Some(li) = board.layers.iter().position(|l| l.id == z.layer) {
                layer_zone_nets[li].insert(z.net);
            }
        }

        Ok(Self {
            legal_substrate,
            via_substrate,
            legality,
            layer_zone_nets,
        })
    }

    /// Fill all zoned layers for the initial Stage 2 pour and extract live/dead copper.
    pub(crate) fn fill_initial(
        &self,
        board: &Board,
        tracks: &[Track],
        vias: &[Via],
    ) -> Result<PourState, PourError> {
        if board.zones.is_empty() {
            return Ok(PourState {
                candidates_by_layer: vec![Arc::from([]); board.layers.len()],
                result: PourResult::default(),
            });
        }
        validate_board_coordinates(board, tracks, vias)?;
        if self.legal_substrate.is_empty() {
            return Ok(PourState {
                candidates_by_layer: vec![Arc::from([]); board.layers.len()],
                result: PourResult::default(),
            });
        }

        let all_dirty = vec![true; board.layers.len()];
        let candidates_by_layer =
            self.fill_selected_layers(board, None, &all_dirty, tracks, vias)?;
        let result = extract_and_prune_dead_copper(board, tracks, vias, &candidates_by_layer);
        Ok(PourState {
            candidates_by_layer,
            result,
        })
    }

    /// Re-extract or selectively refill dirty layers after dynamic copper mutations.
    ///
    /// Returns `(next_state, did_fill)` where `did_fill == false` means the zero-`i_overlay`
    /// `re_extract_only` fast path ran because no mutated `(net, layer)` touched a foreign zone.
    pub(crate) fn refill_for_changes(
        &self,
        board: &Board,
        prev: &PourState,
        dirty_layers: &[bool],
        tracks: &[Track],
        vias: &[Via],
    ) -> Result<(PourState, bool), PourError> {
        let has_dirty_zoned_layer = (0..board.layers.len()).any(|li| {
            dirty_layers.get(li).copied().unwrap_or(false) && !self.layer_zone_nets[li].is_empty()
        });

        if !has_dirty_zoned_layer || self.legal_substrate.is_empty() {
            let result =
                extract_and_prune_dead_copper(board, tracks, vias, &prev.candidates_by_layer);
            return Ok((
                PourState {
                    candidates_by_layer: prev.candidates_by_layer.clone(),
                    result,
                },
                false,
            ));
        }

        validate_board_coordinates(board, tracks, vias)?;
        let candidates_by_layer = self.fill_selected_layers(
            board,
            Some(&prev.candidates_by_layer),
            dirty_layers,
            tracks,
            vias,
        )?;
        let result = extract_and_prune_dead_copper(board, tracks, vias, &candidates_by_layer);
        Ok((
            PourState {
                candidates_by_layer,
                result,
            },
            true,
        ))
    }

    /// Compute the per-stackup-layer dirty mask for a set of mutated `(net, layer)` pairs.
    ///
    /// Layer `li` is dirty iff `layer_zone_nets[li]` contains any `zone_net != changed_net`.
    pub(crate) fn dirty_layers_for_nets(
        &self,
        board: &Board,
        changed_net_layers: &[(NetId, LayerId)],
    ) -> Vec<bool> {
        let mut dirty = vec![false; board.layers.len()];
        for &(changed_net, layer_id) in changed_net_layers {
            if let Some(li) = board.layers.iter().position(|l| l.id == layer_id)
                && !dirty[li]
                && self.layer_zone_nets[li]
                    .iter()
                    .any(|&zone_net| zone_net != changed_net)
            {
                dirty[li] = true;
            }
        }
        dirty
    }

    /// Compute the dirty-layer mask for newly added tracks and vias (convenience helper for
    /// stitching, Tier 1, and EMI stages).
    pub(crate) fn dirty_layers_for_copper(
        &self,
        board: &Board,
        changed_tracks: &[Track],
        changed_vias: &[Via],
    ) -> Vec<bool> {
        let mut dirty = vec![false; board.layers.len()];
        for tr in changed_tracks {
            if let Some(li) = board.layers.iter().position(|l| l.id == tr.layer)
                && !dirty[li]
                && self.layer_zone_nets[li]
                    .iter()
                    .any(|&zone_net| zone_net != tr.net)
            {
                dirty[li] = true;
            }
        }
        for v in changed_vias {
            for (li, layer) in board.layers.iter().enumerate() {
                if !dirty[li]
                    && v.spans_layer(layer.id)
                    && self.layer_zone_nets[li]
                        .iter()
                        .any(|&zone_net| zone_net != v.net)
                {
                    dirty[li] = true;
                }
            }
        }
        dirty
    }

    /// Estimated live heap allocation of this context in bytes.
    pub(crate) fn heap_bytes(&self) -> usize {
        let shapes_bytes = |shapes: &IntShapes<i64>| -> usize {
            shapes.capacity() * size_of::<IntShape<i64>>()
                + shapes
                    .iter()
                    .map(|sh| {
                        sh.capacity() * size_of::<IntContour<i64>>()
                            + sh.iter()
                                .map(|c| c.capacity() * size_of::<IntPoint<i64>>())
                                .sum::<usize>()
                    })
                    .sum::<usize>()
        };
        let layer_net_bytes: usize = self.layer_zone_nets.capacity()
            * size_of::<FxHashSet<NetId>>()
            + self
                .layer_zone_nets
                .iter()
                .map(|s| s.capacity() * (size_of::<NetId>() + 1))
                .sum::<usize>();
        shapes_bytes(&self.legal_substrate)
            + shapes_bytes(&self.via_substrate)
            + self.legality.heap_bytes()
            + layer_net_bytes
    }

    /// Simultaneous live pour residency (`PourContext` + committed `PourState`) in bytes.
    #[inline]
    pub(crate) fn live_heap_bytes(&self, state: &PourState) -> u64 {
        (self.heap_bytes() + state.heap_bytes()) as u64
    }

    fn fill_selected_layers(
        &self,
        board: &Board,
        prev_by_layer: Option<&[Arc<[CandidateZone]>]>,
        dirty_layers: &[bool],
        tracks: &[Track],
        vias: &[Via],
    ) -> Result<Vec<Arc<[CandidateZone]>>, PourError> {
        let ctx = LayerFillContext {
            board,
            legal_substrate: &self.legal_substrate,
            net_clearances: self.legality.net_clearances(),
            tracks,
            vias,
        };

        type LayerFillTask<'a> = (usize, LayerId, Vec<(usize, &'a ZoneOutline)>);
        let mut dirty_tasks: Vec<LayerFillTask<'_>> = Vec::new();
        for (li, layer) in board.layers.iter().enumerate() {
            if !dirty_layers.get(li).copied().unwrap_or(false) {
                continue;
            }
            let layer_zones: Vec<(usize, &ZoneOutline)> = board
                .zones
                .iter()
                .enumerate()
                .filter(|(_, z)| z.layer == layer.id)
                .collect();
            if !layer_zones.is_empty() {
                dirty_tasks.push((li, layer.id, layer_zones));
            }
        }

        let computed: Vec<(usize, Vec<CandidateZone>)> =
            par_try_map(&dirty_tasks, |(li, layer_id, layer_zones)| {
                let mut out = Vec::new();
                fill_layer_zones(&ctx, *layer_id, layer_zones, &mut out)?;
                Ok((*li, out))
            })?;

        let empty_layer: Arc<[CandidateZone]> = Arc::from([]);
        let mut next: Vec<Arc<[CandidateZone]>> = match prev_by_layer {
            Some(prev) => (0..board.layers.len())
                .map(|li| {
                    if dirty_layers.get(li).copied().unwrap_or(false) {
                        Arc::clone(&empty_layer)
                    } else {
                        prev.get(li)
                            .map_or_else(|| Arc::clone(&empty_layer), Arc::clone)
                    }
                })
                .collect(),
            None => vec![Arc::clone(&empty_layer); board.layers.len()],
        };
        for (li, layer_cands) in computed {
            next[li] = Arc::from(layer_cands);
        }
        Ok(next)
    }
}

/// Key determining whether equal-priority same-net **Zone Outlines** on a layer may be
/// merged into a single fill group (ADR-0006: merge only when clearances and pour rules match).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
struct MergeKey {
    priority: u32,
    net: NetId,
    clearance: Nm,
    pad_connection: PadConnection,
    min_thickness: Nm,
    thermal_gap: Nm,
    thermal_bridge_width: Nm,
    island_removal: IslandRemoval,
    min_resolved_spokes: Option<u8>,
}

impl MergeKey {
    fn from_zone(z: &ZoneOutline) -> Self {
        Self {
            priority: z.priority,
            net: z.net,
            clearance: z.clearance,
            pad_connection: z.pad_connection,
            min_thickness: z.min_thickness,
            thermal_gap: z.thermal_gap,
            thermal_bridge_width: z.thermal_bridge_width,
            island_removal: z.island_removal,
            min_resolved_spokes: z.min_resolved_spokes,
        }
    }
}

struct FillGroup<'a> {
    priority: u32,
    first_zone_index: usize,
    net: NetId,
    clearance: Nm,
    min_thickness: Nm,
    thermal_gap: Nm,
    thermal_bridge_width: Nm,
    island_removal: IslandRemoval,
    outlines: Vec<&'a ZoneOutline>,
}

struct FilledLayerRecord {
    net: NetId,
    clearance: Nm,
    shapes: IntShapes<i64>,
}

struct LayerFillContext<'a> {
    board: &'a Board,
    legal_substrate: &'a IntShapes<i64>,
    net_clearances: &'a NetClearanceIndex,
    tracks: &'a [Track],
    vias: &'a [Via],
}

/// Sort layer zone outlines by `(Reverse(priority), zone_index)` and merge equal-priority
/// same-net outlines only when clearances and pour rules match (ADR-0006).
fn group_layer_outlines<'a>(layer_zones: &[(usize, &'a ZoneOutline)]) -> Vec<FillGroup<'a>> {
    let mut sorted: Vec<(usize, &'a ZoneOutline)> = layer_zones.to_vec();
    sorted.sort_by_key(|&(zi, z)| (Reverse(z.priority), zi));

    let mut groups: Vec<FillGroup<'a>> = Vec::new();
    let mut group_by_key: FxHashMap<MergeKey, usize> = FxHashMap::default();
    for (zi, z) in sorted {
        let key = MergeKey::from_zone(z);
        if let Some(&gi) = group_by_key.get(&key) {
            groups[gi].outlines.push(z);
        } else {
            let gi = groups.len();
            group_by_key.insert(key, gi);
            groups.push(FillGroup {
                priority: z.priority,
                first_zone_index: zi,
                net: z.net,
                clearance: z.clearance,
                min_thickness: z.min_thickness,
                thermal_gap: z.thermal_gap,
                thermal_bridge_width: z.thermal_bridge_width,
                island_removal: z.island_removal,
                outlines: vec![z],
            });
        }
    }
    groups.sort_by_key(|g| (Reverse(g.priority), g.first_zone_index));
    groups
}

/// Remaining pourable geometry and same-net thermal pads after obstacle subtraction.
struct ClearedGroupRegion<'a> {
    legal_region: IntShapes<i64>,
    thermal_pads: Vec<&'a Pad>,
}

/// Subtract foreign tracks, vias, pads, **Copper Graphics**, same-net `PadConnection::None` pads,
/// and higher-priority filled zones from `legal_region`, returning the remaining region and the
/// list of same-net pads requiring **Thermal Relief** voids and spokes.
fn subtract_group_obstacles<'a>(
    ctx: &LayerFillContext<'a>,
    layer: LayerId,
    group: &FillGroup<'a>,
    mut legal_region: IntShapes<i64>,
    higher_priority_filled: &[FilledLayerRecord],
) -> Result<Option<ClearedGroupRegion<'a>>, PourError> {
    let board = ctx.board;
    let net_clearances = ctx.net_clearances;
    let tracks = ctx.tracks;
    let vias = ctx.vias;

    let mut obstacle_contours: Vec<IntContour<i64>> = Vec::new();
    let mut thermal_pads: Vec<&'a Pad> = Vec::new();

    // Foreign tracks on this layer.
    for track in tracks {
        if track.layer != layer || track.net == group.net {
            continue;
        }
        let req = net_clearances
            .effective_clearance(Some(group.net), Some(track.net))
            .max(group.clearance);
        obstacle_contours.push(circumscribed_track_halo(track, req.0));
    }

    // Foreign vias spanning this layer (same-net vias connect solidly!).
    let min_hole_clr = board.rules.effective_min_hole_clearance();
    for via in vias {
        if !via.spans_layer(layer) || via.net == group.net {
            continue;
        }
        let req = net_clearances
            .effective_clearance(Some(group.net), Some(via.net))
            .max(group.clearance);
        if !via.is_flashed_on(layer) {
            let r = ceil_half_i64(via.drill.0.max(0)).saturating_add(req.max(min_hole_clr).0);
            obstacle_contours.push(circumscribed_circle(via.position, r));
        } else {
            let cu_r = ceil_half_i64(via.diameter.max(via.drill).0.max(0)).saturating_add(req.0);
            let drill_r = ceil_half_i64(via.drill.0.max(0)).saturating_add(min_hole_clr.0.max(0));
            obstacle_contours.push(circumscribed_circle(via.position, cu_r.max(drill_r)));
        }
    }

    // Pads (flashed pads, unflashed THT drill barrels, and NPTH drill barrels).
    let mut poly_obstacle_shapes: Vec<IntShapes<i64>> = Vec::new();
    for pad in &board.pads {
        let flashed = pad.layers.contains(layer);
        if pad.net == Some(group.net) {
            let effective_conn = group.outlines[0].effective_pad_connection(pad);
            if !flashed {
                // Unflashed same-net THT barrel: clear only if PadConnection::None,
                // otherwise solid-flood over the plated barrel (ADR-0007).
                if let Some(drill) = pad.drill
                    && effective_conn == PadConnection::None
                {
                    let req =
                        board.effective_pad_zone_clearance(pad, group.net, Some(group.clearance));
                    obstacle_contours.push(circumscribed_pad_drill_halo(pad, drill, req.0));
                }
                continue;
            }
            match effective_conn {
                PadConnection::Solid => {
                    // Solid flood directly over same-net pad.
                }
                PadConnection::None => {
                    let req =
                        board.effective_pad_zone_clearance(pad, group.net, Some(group.clearance));
                    push_pad_halo(
                        pad,
                        req.0,
                        &mut obstacle_contours,
                        &mut poly_obstacle_shapes,
                    )?;
                    if let Some(drill) = pad.drill {
                        obstacle_contours.push(circumscribed_pad_drill_halo(pad, drill, req.0));
                    }
                }
                PadConnection::Thermal => {
                    if group.thermal_gap > Nm::ZERO {
                        thermal_pads.push(pad);
                    }
                    // When thermal_gap == 0, solid flood over pad.
                }
                PadConnection::ThruHoleOnly => unreachable!("resolved above"),
            }
        } else {
            // Foreign, unconnected, or NPTH pad.
            if !flashed && pad.drill.is_none() {
                continue;
            }
            let req = board.effective_pad_zone_clearance(pad, group.net, Some(group.clearance));
            if flashed {
                push_pad_halo(
                    pad,
                    req.0,
                    &mut obstacle_contours,
                    &mut poly_obstacle_shapes,
                )?;
                if board.pad_has_teardrops(pad.id)
                    && let Some(pad_net) = pad.net
                {
                    push_foreign_pad_teardrop_halos(
                        pad,
                        pad_net,
                        layer,
                        tracks,
                        req.0,
                        &mut poly_obstacle_shapes,
                    )?;
                }
            }
            if let Some(drill) = pad.drill {
                let mut drill_req = req.max(min_hole_clr);
                if pad.is_npth_oval_slot() {
                    drill_req = drill_req.max(board.rules.edge_clearance);
                }
                obstacle_contours.push(circumscribed_pad_drill_halo(pad, drill, drill_req.0));
            }
        }
    }

    // Fixed, netless Copper Graphics on this layer (Anti-Pads).
    for cg in &board.copper_graphics {
        if cg.layer != layer {
            continue;
        }
        let req = net_clearances
            .effective_clearance(Some(group.net), None)
            .max(group.clearance);
        match &cg.shape {
            CopperGraphicShape::Segment { start, end, width } => {
                let r = ceil_half_i64(width.0.max(0)).saturating_add(req.0);
                obstacle_contours.push(circumscribed_capsule(*start, *end, r));
            }
            CopperGraphicShape::Polygon(poly) => {
                if let Some(contour) = polygon_to_ccw_contour(poly) {
                    let shapes = vec![vec![contour]];
                    let halo = offset_shapes_outward_conservative(&shapes, req.0)?;
                    if !halo.is_empty() {
                        poly_obstacle_shapes.push(halo);
                    }
                }
            }
        }
    }

    if !obstacle_contours.is_empty() {
        legal_region = difference_with_contours(&legal_region, &obstacle_contours);
        if legal_region.is_empty() {
            return Ok(None);
        }
    }
    for halo in &poly_obstacle_shapes {
        legal_region = difference_shapes(&legal_region, halo);
        if legal_region.is_empty() {
            return Ok(None);
        }
    }

    // Subtract higher-priority (or earlier) filled zones on this layer.
    for prev in higher_priority_filled {
        if prev.net == group.net {
            // Same-net earlier zone: subtract exact filled area so we don't duplicate copper.
            legal_region = difference_shapes(&legal_region, &prev.shapes);
        } else {
            let req = net_clearances
                .effective_clearance(Some(group.net), Some(prev.net))
                .max(group.clearance)
                .max(prev.clearance);
            let halo = offset_shapes_outward_conservative(&prev.shapes, req.0)?;
            legal_region = difference_shapes(&legal_region, &halo);
        }
        if legal_region.is_empty() {
            return Ok(None);
        }
    }

    Ok(Some(ClearedGroupRegion {
        legal_region,
        thermal_pads,
    }))
}

/// Cut thermal-relief air-gap voids for same-net Thermal pads (using `pad.shape ∪ drill`
/// when flashed THT).
fn carve_thermal_voids(
    legal_region: &IntShapes<i64>,
    thermal_pads: &[&Pad],
    thermal_gap: Nm,
) -> Result<IntShapes<i64>, PourError> {
    if thermal_pads.is_empty() {
        return Ok(legal_region.clone());
    }
    let mut thermal_voids: Vec<IntContour<i64>> = Vec::with_capacity(thermal_pads.len());
    let mut poly_thermal_voids: Vec<IntShapes<i64>> = Vec::new();
    for pad in thermal_pads {
        push_pad_halo(
            pad,
            thermal_gap.0,
            &mut thermal_voids,
            &mut poly_thermal_voids,
        )?;
        if let Some(drill) = pad.drill {
            thermal_voids.push(circumscribed_pad_drill_halo(pad, drill, thermal_gap.0));
        }
    }
    let mut carved = if thermal_voids.is_empty() {
        legal_region.clone()
    } else {
        difference_with_contours(legal_region, &thermal_voids)
    };
    for void_shapes in &poly_thermal_voids {
        carved = difference_shapes(&carved, void_shapes);
        if carved.is_empty() {
            break;
        }
    }
    Ok(carved)
}

fn fill_layer_zones(
    ctx: &LayerFillContext<'_>,
    layer: LayerId,
    layer_zones: &[(usize, &ZoneOutline)],
    candidates: &mut Vec<CandidateZone>,
) -> Result<(), PourError> {
    let groups = group_layer_outlines(layer_zones);

    // Pre-extract exact copper-pour Keepout contours on this layer.
    let mut keepout_contours: Vec<IntContour<i64>> = Vec::new();
    for ko in &ctx.board.keepouts {
        if !ko.restrictions.copper_pours || !ko.layers.contains(layer) {
            continue;
        }
        let contour = if let Some(ref poly) = ko.polygon {
            polygon_to_ccw_contour(poly)
        } else {
            rect_to_ccw_contour(ko.rect)
        };
        if let Some(c) = contour {
            keepout_contours.push(c);
        }
    }

    let mut higher_priority_filled: Vec<FilledLayerRecord> = Vec::new();
    let mut higher_priority_outlines: Vec<(NetId, IntShapes<i64>)> = Vec::new();

    for group in groups {
        // Union group's zone outlines and clip to the legal inset Board Substrate.
        let outline_contours: Vec<IntContour<i64>> = group
            .outlines
            .iter()
            .filter_map(|z| polygon_to_ccw_contour(&z.outline))
            .collect();
        if outline_contours.is_empty() {
            continue;
        }
        let outline_shapes = union_contours(&outline_contours);
        let mut legal_region = intersect_shapes(&outline_shapes, ctx.legal_substrate);
        if legal_region.is_empty() {
            continue;
        }

        // Subtract exact copper-pour Keepouts.
        if !keepout_contours.is_empty() {
            legal_region = difference_with_contours(&legal_region, &keepout_contours);
            if legal_region.is_empty() {
                continue;
            }
        }

        let Some(ClearedGroupRegion {
            legal_region,
            thermal_pads,
        }) = subtract_group_obstacles(ctx, layer, &group, legal_region, &higher_priority_filled)?
        else {
            continue;
        };

        let mut main_pour = carve_thermal_voids(&legal_region, &thermal_pads, group.thermal_gap)?;

        // Run morphological opening for `min_thickness` BEFORE unioning thermal spokes (ADR-0006).
        main_pour = morphological_opening(&main_pour, group.min_thickness)?;
        if main_pour.is_empty() {
            continue;
        }

        let geom = thermals::ThermalGroupGeometry {
            outline_shapes: &outline_shapes,
            legal_region: &legal_region,
            higher_priority_outlines: &higher_priority_outlines,
        };
        let thermals::ThermalSpokeOutcome {
            final_shapes,
            starved_thermals: group_starved_thermals,
            isolated_thermal_islands: group_isolated_thermal_islands,
        } = thermals::resolve_thermal_spokes(ctx, layer, &group, &geom, main_pour, &thermal_pads)?;

        if final_shapes.is_empty() {
            continue;
        }

        let polygons = int_shapes_to_filled_polygons(&final_shapes);
        if !polygons.is_empty() {
            higher_priority_filled.push(FilledLayerRecord {
                net: group.net,
                clearance: group.clearance,
                shapes: final_shapes,
            });
            higher_priority_outlines.push((group.net, outline_shapes));
            candidates.push(CandidateZone {
                net: group.net,
                layer,
                clearance: Some(group.clearance),
                island_removal: group.island_removal,
                polygons,
                starved_thermals: group_starved_thermals,
                isolated_thermal_islands: group_isolated_thermal_islands,
            });
        }
    }

    Ok(())
}

/// Push conservative foreign-clearance halos for KiCad auto-generated **Teardrops** on a
/// flashed foreign pad (`(teardrops ... (enabled yes))`) for each same-net track touching it
/// on `layer`. Mirrors KiCad 10's default teardrop envelope (`best_length_ratio = 0.5`,
/// `max_length = 1.0 mm`, `best_width_ratio = 1.0`) so `pcb-pour` severs narrow necks that
/// `kicad-cli --refill-zones` will sever when regenerating teardrops.
fn push_foreign_pad_teardrop_halos(
    pad: &Pad,
    pad_net: NetId,
    layer: LayerId,
    tracks: &[Track],
    clearance_nm: i64,
    poly_obstacle_shapes: &mut Vec<IntShapes<i64>>,
) -> Result<(), PourError> {
    let pad_center = pad.copper_center();
    if pad.shape.min_extent().0 <= 0 {
        return Ok(());
    }
    let pad_max_r = (pad.shape.max_extent().0 as f64) * 0.5;
    let td_extra = pad_max_r.min(1_000_000.0);

    for tr in tracks {
        if tr.layer != layer || tr.net != pad_net {
            continue;
        }
        let (near, far) = if pcb_core::distance::point_to_pad_distance_nm(tr.start, pad) <= 1.0 {
            (tr.start, tr.end)
        } else if pcb_core::distance::point_to_pad_distance_nm(tr.end, pad) <= 1.0 {
            (tr.end, tr.start)
        } else {
            continue;
        };
        let dx = (far.x.0 - near.x.0) as f64;
        let dy = (far.y.0 - near.y.0) as f64;
        let dist = dx.hypot(dy);
        if dist <= 1.0 {
            continue;
        }
        let ux = dx / dist;
        let uy = dy / dist;
        let px = -uy;
        let py = ux;
        // KiCad 10 teardrops anchor on the track exiting the pad and reach up to
        // `pad_max_r + min(1.0 mm, pad_max_extent * 0.5)` from the pad edge / entry point.
        let reach = (pad_max_r * 0.5 + td_extra).min(dist);
        let half_w = ((tr.width.0 as f64) * 0.5).max(1.0);
        // For rectangular/roundrect pads, the diagonal shoulder can extend up to ~1.15 * max_r.
        let shoulder_scale = match pad.shape {
            pcb_core::PadShape::Circle { .. } => 1.0,
            _ => 1.15,
        };
        let shoulder_r = (pad_max_r * shoulder_scale).max(half_w);

        let cx = pad_center.x.0 as f64;
        let cy = pad_center.y.0 as f64;
        let tx = (near.x.0 as f64) + ux * reach;
        let ty = (near.y.0 as f64) + uy * reach;

        let contour = vec![
            i_overlay::i_float::int::point::IntPoint::new(
                (cx - px * shoulder_r).round() as i64,
                (cy - py * shoulder_r).round() as i64,
            ),
            i_overlay::i_float::int::point::IntPoint::new(
                (tx - px * half_w).round() as i64,
                (ty - py * half_w).round() as i64,
            ),
            i_overlay::i_float::int::point::IntPoint::new(
                (tx + px * half_w).round() as i64,
                (ty + py * half_w).round() as i64,
            ),
            i_overlay::i_float::int::point::IntPoint::new(
                (cx + px * shoulder_r).round() as i64,
                (cy + py * shoulder_r).round() as i64,
            ),
        ];
        let shape: IntShapes<i64> = vec![vec![contour]];
        let inflated = offset_shapes_outward_conservative(&shape, clearance_nm)?;
        if !inflated.is_empty() {
            poly_obstacle_shapes.push(inflated);
        }
    }
    Ok(())
}
