//! Core zone-filling algorithm implementing ADR-0006.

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
    IntBbox, board_substrate_inset, board_substrate_inset_by, ceil_half_i64, circumscribed_capsule,
    circumscribed_circle, circumscribed_pad_drill_halo, circumscribed_pad_halo_shapes,
    circumscribed_track_halo, difference_shapes, difference_with_contours,
    int_shapes_to_filled_polygons, intersect_shapes, morphological_opening,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, push_pad_halo, rect_to_ccw_contour,
    thermal_spokes_for_pad, union_contours, union_shapes, validate_board_coordinates,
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

fn fill_layer_zones(
    ctx: &LayerFillContext<'_>,
    layer: LayerId,
    layer_zones: &[(usize, &ZoneOutline)],
    candidates: &mut Vec<CandidateZone>,
) -> Result<(), PourError> {
    let LayerFillContext {
        board,
        legal_substrate,
        net_clearances,
        tracks,
        vias,
    } = *ctx;
    // Sort by `(Reverse(priority), zone_index)` and merge equal-priority same-net outlines
    // only when clearances (and pour rules) match.
    let mut sorted: Vec<(usize, &ZoneOutline)> = layer_zones.to_vec();
    sorted.sort_by_key(|&(zi, z)| (Reverse(z.priority), zi));

    let mut groups: Vec<FillGroup<'_>> = Vec::new();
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

    // Pre-extract exact copper-pour Keepout contours on this layer.
    let mut keepout_contours: Vec<IntContour<i64>> = Vec::new();
    for ko in &board.keepouts {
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
        let mut legal_region = intersect_shapes(&outline_shapes, legal_substrate);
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

        // Collect foreign obstacle halos + same-net PadConnection::None halos.
        let mut obstacle_contours: Vec<IntContour<i64>> = Vec::new();
        let mut thermal_pads: Vec<&Pad> = Vec::new();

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
                let cu_r =
                    ceil_half_i64(via.diameter.max(via.drill).0.max(0)).saturating_add(req.0);
                let drill_r =
                    ceil_half_i64(via.drill.0.max(0)).saturating_add(min_hole_clr.0.max(0));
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
                        let req = board.effective_pad_zone_clearance(
                            pad,
                            group.net,
                            Some(group.clearance),
                        );
                        obstacle_contours.push(circumscribed_pad_drill_halo(pad, drill, req.0));
                    }
                    continue;
                }
                match effective_conn {
                    PadConnection::Solid => {
                        // Solid flood directly over same-net pad.
                    }
                    PadConnection::None => {
                        let req = board.effective_pad_zone_clearance(
                            pad,
                            group.net,
                            Some(group.clearance),
                        );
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
                continue;
            }
        }
        for halo in &poly_obstacle_shapes {
            legal_region = difference_shapes(&legal_region, halo);
            if legal_region.is_empty() {
                break;
            }
        }
        if legal_region.is_empty() {
            continue;
        }

        // Subtract higher-priority (or earlier) filled zones on this layer.
        for prev in &higher_priority_filled {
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
                break;
            }
        }
        if legal_region.is_empty() {
            continue;
        }

        // Cut thermal-relief air-gap voids for same-net Thermal pads (using `pad.shape ∪ drill`
        // when flashed THT).
        let mut main_pour = if thermal_pads.is_empty() {
            legal_region.clone()
        } else {
            let mut thermal_voids: Vec<IntContour<i64>> = Vec::with_capacity(thermal_pads.len());
            let mut poly_thermal_voids: Vec<IntShapes<i64>> = Vec::new();
            for pad in &thermal_pads {
                push_pad_halo(
                    pad,
                    group.thermal_gap.0,
                    &mut thermal_voids,
                    &mut poly_thermal_voids,
                )?;
                if let Some(drill) = pad.drill {
                    thermal_voids.push(circumscribed_pad_drill_halo(
                        pad,
                        drill,
                        group.thermal_gap.0,
                    ));
                }
            }
            let mut carved = if thermal_voids.is_empty() {
                legal_region.clone()
            } else {
                difference_with_contours(&legal_region, &thermal_voids)
            };
            for void_shapes in &poly_thermal_voids {
                carved = difference_shapes(&carved, void_shapes);
                if carved.is_empty() {
                    break;
                }
            }
            carved
        };

        // Run morphological opening for `min_thickness` BEFORE unioning thermal spokes (ADR-0006).
        main_pour = morphological_opening(&main_pour, group.min_thickness)?;
        if main_pour.is_empty() {
            continue;
        }

        // Union 4 Thermal Relief spokes (floored by `min_thickness`; 45° for Circle pads,
        // 0°/90° for all other shapes), clipped to `legal_region` so spokes can never violate
        // clearances, keepouts, or board edge, validated through `min_thickness` morphological
        // opening, and retaining only spokes that actually bridge into `main_pour`.
        let required_spokes = group.outlines[0].effective_min_resolved_spokes(&board.rules);
        // Subtract 4 nm from `min_thickness` when opening individual clipped spokes so an
        // un-pinched spoke with `thermal_bridge_width == min_thickness` (including ±1 nm
        // integer rounding on 45° rotated spokes) survives erosion cleanly while any spoke
        // pinched below `min_thickness` is severed.
        let spoke_opening_thickness = Nm(group.min_thickness.0.saturating_sub(4));
        let mut group_starved_thermals: Vec<StarvedThermalPad> = Vec::new();
        let mut group_isolated_thermal_islands: Vec<crate::IsolatedThermalIsland> = Vec::new();

        let final_shapes = if thermal_pads.is_empty() {
            main_pour
        } else {
            // Pre-clip `legal_region` and `main_pour` once against the union of all thermal
            // pads' spoke bounding boxes (`pad_window`). Because every spoke lies strictly
            // inside `pad_window`, `spoke ∩ legal_region == spoke ∩ (legal_region ∩ pad_window)`
            // and `piece ∩ main_pour == piece ∩ (main_pour ∩ pad_window)`, reducing O(P * V)
            // full-board sweeps to 2 board sweeps + O(P) local sweeps.
            let mut pad_spokes: Vec<(&Pad, [IntContour<i64>; 4])> =
                Vec::with_capacity(thermal_pads.len());
            let mut pad_box_contours: Vec<IntContour<i64>> = Vec::with_capacity(thermal_pads.len());
            for &pad in &thermal_pads {
                let raw_spokes = thermal_spokes_for_pad(
                    pad,
                    group.thermal_gap,
                    group.thermal_bridge_width,
                    group.min_thickness,
                );
                let mut pad_bb: Option<IntBbox> = None;
                for spoke in &raw_spokes {
                    if let Some(sbb) = IntBbox::from_contour(spoke) {
                        pad_bb = Some(match pad_bb {
                            Some(cur) => cur.union(sbb),
                            None => sbb,
                        });
                    }
                }
                if let Some(bb) = pad_bb
                    && let Some(rect_c) = bb.expand(1_000).to_ccw_contour()
                {
                    pad_box_contours.push(rect_c);
                    pad_spokes.push((pad, raw_spokes));
                }
            }

            let mut valid_spoke_shapes: IntShapes<i64> = Vec::new();
            let mut pad_valid_spokes: Vec<(&Pad, IntBbox, Vec<IntShapes<i64>>)> = Vec::new();
            if !pad_box_contours.is_empty() {
                let pad_window = union_contours(&pad_box_contours);
                let local_legal = intersect_shapes(&legal_region, &pad_window);
                let local_pour = intersect_shapes(&main_pour, &pad_window);

                let local_legal_indexed: Vec<(IntBbox, usize)> = local_legal
                    .iter()
                    .enumerate()
                    .filter_map(|(i, s)| IntBbox::from_shape(s).map(|bb| (bb, i)))
                    .collect();
                let local_pour_indexed: Vec<(IntBbox, usize)> = local_pour
                    .iter()
                    .enumerate()
                    .filter_map(|(i, s)| IntBbox::from_shape(s).map(|bb| (bb, i)))
                    .collect();

                let mut nearby_legal: IntShapes<i64> = Vec::new();
                let mut nearby_pour: IntShapes<i64> = Vec::new();

                for (pad, raw_spokes) in pad_spokes {
                    let mut pad_core: Option<IntShapes<i64>> = None;
                    let mut resolved_spokes = 0u8;
                    let mut this_pad_spokes: Vec<IntShapes<i64>> = Vec::new();
                    let pad_rad = pad.rotation_rad()
                        + crate::geom::default_thermal_spoke_angle_rad(&pad.shape);
                    let pad_center = pad.copper_center();
                    let spoke_tip_r =
                        pad_spoke_tip_radii(pad, group.thermal_gap, group.min_thickness);
                    for (spoke_idx, spoke) in raw_spokes.into_iter().enumerate() {
                        let Some(spoke_bb) = IntBbox::from_contour(&spoke) else {
                            continue;
                        };
                        nearby_legal.clear();
                        for &(bb, idx) in &local_legal_indexed {
                            if bb.intersects(spoke_bb) {
                                nearby_legal.push(local_legal[idx].clone());
                            }
                        }
                        if nearby_legal.is_empty() {
                            continue;
                        }
                        let spoke_shapes: IntShapes<i64> = vec![vec![spoke]];
                        let clipped = intersect_shapes(&spoke_shapes, &nearby_legal);
                        if clipped.is_empty() {
                            continue;
                        }
                        let opened = morphological_opening(&clipped, spoke_opening_thickness)?;
                        // `thermal_spokes_for_pad` emits spokes in `[+X, -X, +Y, -Y]` order.
                        let (dir_angle, tip_r) = match spoke_idx {
                            0 => (pad_rad, spoke_tip_r[0]),
                            1 => (pad_rad + std::f64::consts::PI, spoke_tip_r[1]),
                            2 => (pad_rad + std::f64::consts::FRAC_PI_2, spoke_tip_r[2]),
                            _ => (pad_rad - std::f64::consts::FRAC_PI_2, spoke_tip_r[3]),
                        };
                        let (sin_d, cos_d) = dir_angle.sin_cos();
                        let perp_x = -sin_d;
                        let perp_y = cos_d;
                        let spoke_w = group.thermal_bridge_width.max(group.min_thickness).0 as f64;
                        let shift = ((spoke_w - (group.min_thickness.0 as f64)) * 0.5).max(0.0);
                        let tip_cx = (pad_center.x.0 as f64) + tip_r * cos_d;
                        let tip_cy = (pad_center.y.0 as f64) + tip_r * sin_d;
                        let tip_in_pour = |pour_shapes: &IntShapes<i64>| -> bool {
                            let c = i_overlay::i_float::int::point::IntPoint::new(
                                tip_cx.round() as i64,
                                tip_cy.round() as i64,
                            );
                            if crate::geom::int_shapes_contains_point(pour_shapes, c) {
                                return true;
                            }
                            let p1 = i_overlay::i_float::int::point::IntPoint::new(
                                (tip_cx + perp_x * shift).round() as i64,
                                (tip_cy + perp_y * shift).round() as i64,
                            );
                            let p2 = i_overlay::i_float::int::point::IntPoint::new(
                                (tip_cx - perp_x * shift).round() as i64,
                                (tip_cy - perp_y * shift).round() as i64,
                            );
                            crate::geom::int_shapes_contains_point(pour_shapes, p1)
                                || crate::geom::int_shapes_contains_point(pour_shapes, p2)
                        };
                        let track_spokes = required_spokes != 0;
                        let mut spoke_resolved = false;
                        let mut this_spoke_pieces: IntShapes<i64> = Vec::new();
                        for piece in opened {
                            let Some(piece_bb) = IntBbox::from_shape(&piece) else {
                                continue;
                            };
                            let single: IntShapes<i64> = vec![piece];
                            let core = pad_core.get_or_insert_with(|| build_pad_core_shapes(pad));
                            if intersect_shapes(&single, core).is_empty() {
                                continue;
                            }
                            nearby_pour.clear();
                            for &(bb, idx) in &local_pour_indexed {
                                if bb.intersects(piece_bb) {
                                    nearby_pour.push(local_pour[idx].clone());
                                }
                            }
                            if nearby_pour.is_empty() {
                                continue;
                            }
                            let in_pour = intersect_shapes(&single, &nearby_pour);
                            if !in_pour.is_empty() && tip_in_pour(&nearby_pour) {
                                if track_spokes {
                                    this_spoke_pieces.extend(single.iter().cloned());
                                }
                                valid_spoke_shapes.extend(single);
                                spoke_resolved = true;
                            }
                        }
                        if spoke_resolved {
                            resolved_spokes += 1;
                            if !this_spoke_pieces.is_empty() {
                                this_pad_spokes.push(this_spoke_pieces);
                            }
                        }
                    }

                    if !this_pad_spokes.is_empty() {
                        let mut union_bb: Option<IntBbox> = None;
                        for sp in &this_pad_spokes {
                            if let Some(bb) = IntBbox::from_shapes(sp) {
                                union_bb = Some(match union_bb {
                                    Some(cur) => cur.union(bb),
                                    None => bb,
                                });
                            }
                        }
                        if let Some(sp_bb) = union_bb {
                            pad_valid_spokes.push((pad, sp_bb, this_pad_spokes));
                        }
                    }

                    if resolved_spokes < required_spokes {
                        let core = pad_core.get_or_insert_with(|| build_pad_core_shapes(pad));
                        let overlaps_outline = !intersect_shapes(core, &outline_shapes).is_empty();
                        let covered_by_higher_same_net =
                            higher_priority_outlines
                                .iter()
                                .any(|(prev_net, prev_outline)| {
                                    *prev_net == group.net
                                        && !intersect_shapes(core, prev_outline).is_empty()
                                });
                        if overlaps_outline && !covered_by_higher_same_net {
                            group_starved_thermals.push(StarvedThermalPad {
                                pad: pad.id,
                                layer,
                                net: group.net,
                                resolved_spokes,
                                required_spokes,
                            });
                        }
                    }
                }
            }
            if !pad_valid_spokes.is_empty() {
                collect_isolated_thermal_islands(
                    board,
                    group.net,
                    layer,
                    required_spokes,
                    tracks,
                    vias,
                    &main_pour,
                    &pad_valid_spokes,
                    &mut group_isolated_thermal_islands,
                );
            }
            if valid_spoke_shapes.is_empty() {
                main_pour
            } else {
                union_shapes(&main_pour, &valid_spoke_shapes)
            }
        };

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

/// Detect pre-union `main_pour` islands that connect via thermal relief spokes to **only one**
/// same-net pad on `layer` and touch zero same-net vias, tracks, or other pads on `layer`,
/// **only** when that pad has fewer than `required_spokes` spokes into non-isolated pour shapes.
///
/// Must run *before* `union_shapes(&main_pour, &valid_spoke_shapes)` fuses separate islands
/// together through the pad's spoke cross; mirrors KiCad 10's `starved_thermal`
/// (`N spokes connected to isolated island`) check.
#[expect(
    clippy::too_many_arguments,
    reason = "borrows zone-group context (board, net, layer, required_spokes, copper, pre-union pour, spokes, output)"
)]
fn collect_isolated_thermal_islands(
    board: &Board,
    net_id: NetId,
    layer: LayerId,
    required_spokes: u8,
    tracks: &[Track],
    vias: &[Via],
    main_pour: &IntShapes<i64>,
    pad_valid_spokes: &[(&Pad, IntBbox, Vec<IntShapes<i64>>)],
    out: &mut Vec<crate::IsolatedThermalIsland>,
) {
    let eps = Nm(crate::connectivity::CONTACT_EPS_NM.ceil() as i64);
    let mut is_isolated_shape = vec![false; main_pour.len()];
    let mut isolated_candidates: Vec<(usize, pcb_core::PadId, FilledPolygon)> = Vec::new();

    for (s_idx, shape) in main_pour.iter().enumerate() {
        let Some(sbb) = IntBbox::from_shape(shape) else {
            continue;
        };
        let shape_slice = std::slice::from_ref(shape);
        let mut touching_pad: Option<pcb_core::PadId> = None;
        let mut multi_pad = false;
        for (pad, sp_bb, sp_list) in pad_valid_spokes {
            if !sbb.intersects(*sp_bb) {
                continue;
            }
            if sp_list
                .iter()
                .any(|sp| !intersect_shapes(shape_slice, sp).is_empty())
            {
                if touching_pad.is_some() {
                    multi_pad = true;
                    break;
                }
                touching_pad = Some(pad.id);
            }
        }
        let Some(sole_pad_id) = touching_pad else {
            continue;
        };
        if multi_pad {
            continue;
        }
        // Only THT pads can be electrically live on another layer while sitting in an isolated
        // thermal island on `layer` (SMD pads in isolated islands are disconnected components
        // already handled by Phase A stitching and Tier 1-3 stranded-pad recovery).
        let is_tht = board
            .pads
            .iter()
            .find(|p| p.id == sole_pad_id)
            .is_some_and(|p| p.drill.is_some());
        if !is_tht {
            continue;
        }

        let Some(poly) = crate::geom::int_shape_to_filled_polygon(shape) else {
            continue;
        };
        let Some(poly_bb) = poly.bbox() else {
            continue;
        };
        let indexed = pcb_core::spatial::IndexedFilledPolygon::new(&poly);

        let has_via = vias.iter().any(|v| {
            let vbb = crate::connectivity::via_connectivity_bbox(v, eps);
            v.net == net_id
                && v.spans_layer(layer)
                && vbb.intersects(poly_bb)
                && crate::connectivity::via_touches_zone_poly(v, vbb, layer, &indexed)
        });
        if has_via {
            continue;
        }

        let has_track = tracks.iter().any(|t| {
            let tbb = pcb_core::connectivity::track_connectivity_bbox(t, eps);
            t.net == net_id
                && t.layer == layer
                && tbb.intersects(poly_bb)
                && pcb_core::connectivity::track_touches_zone_poly(t, tbb, layer, &indexed)
        });
        if has_track {
            continue;
        }

        let has_other_pad = board.pads.iter().any(|p| {
            if p.id == sole_pad_id || p.net != Some(net_id) || !p.layers.contains(layer) {
                return false;
            }
            let pbb = crate::connectivity::pad_connectivity_bbox(p, eps);
            pbb.intersects(poly_bb)
                && crate::connectivity::pad_touches_zone_poly(p, pbb, layer, &indexed)
        });
        if has_other_pad {
            continue;
        }

        is_isolated_shape[s_idx] = true;
        isolated_candidates.push((s_idx, sole_pad_id, poly));
    }

    if isolated_candidates.is_empty() {
        return;
    }

    // Collect bboxes of non-isolated `main_pour` shapes once.
    let non_isolated: Vec<(IntBbox, usize)> = main_pour
        .iter()
        .enumerate()
        .filter(|(idx, _)| !is_isolated_shape[*idx])
        .filter_map(|(idx, s)| IntBbox::from_shape(s).map(|bb| (bb, idx)))
        .collect();

    // Only emit isolated thermal islands for pads that lack `required_spokes` spokes into
    // non-isolated copper (matching KiCad 10's `starved_thermal` gating).
    for (_s_idx, sole_pad_id, poly) in isolated_candidates {
        let non_isolated_spokes = pad_valid_spokes
            .iter()
            .find(|(p, _, _)| p.id == sole_pad_id)
            .map(|(_, sp_bb, sp_list)| {
                let mut count = 0u8;
                for sp in sp_list {
                    let touches_non_iso = non_isolated.iter().any(|&(nbb, n_idx)| {
                        nbb.intersects(*sp_bb)
                            && !intersect_shapes(std::slice::from_ref(&main_pour[n_idx]), sp)
                                .is_empty()
                    });
                    if touches_non_iso {
                        count += 1;
                    }
                }
                count
            })
            .unwrap_or(0);
        if non_isolated_spokes < required_spokes {
            out.push(crate::IsolatedThermalIsland {
                net: net_id,
                layer,
                pad: sole_pad_id,
                polygon: poly,
            });
        }
    }
}

/// Centerline tip radius `[+X, -X, +Y, -Y]` just outside the thermal relief gap (`gap + overlap/2`).
fn pad_spoke_tip_radii(pad: &Pad, thermal_gap: Nm, min_thickness: Nm) -> [f64; 4] {
    let (neg_x, pos_x, neg_y, pos_y) = crate::geom::pad_local_half_extents(&pad.shape);
    let (drill_hx, drill_hy) = match pad.drill {
        Some(pcb_core::DrillShape::Circle(d)) => {
            let r = crate::geom::ceil_half_i64(d.0) as f64;
            (r, r)
        }
        Some(pcb_core::DrillShape::Oval { width, height }) => (
            crate::geom::ceil_half_i64(width.0) as f64,
            crate::geom::ceil_half_i64(height.0) as f64,
        ),
        None => (0.0, 0.0),
    };
    let gap_circ =
        crate::geom::circumscribed_radius(thermal_gap.0.max(0), crate::geom::CIRCLE_SIDES) as f64;
    let tip_overlap = (((min_thickness.0 / 2).max(50_000)) as f64) * 0.95;
    [
        pos_x.max(drill_hx) + gap_circ + tip_overlap,
        neg_x.max(drill_hx) + gap_circ + tip_overlap,
        pos_y.max(drill_hy) + gap_circ + tip_overlap,
        neg_y.max(drill_hy) + gap_circ + tip_overlap,
    ]
}

fn build_pad_core_shapes(pad: &Pad) -> IntShapes<i64> {
    let mut base = circumscribed_pad_halo_shapes(pad, 0).unwrap_or_default();
    if let Some(drill) = pad.drill {
        let drill_shapes = vec![vec![circumscribed_pad_drill_halo(pad, drill, 0)]];
        base = union_shapes(&base, &drill_shapes);
    }
    base
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, DesignRules, IslandRemoval, LayerId, LayerSet, NetId, Nm, Pad, PadConnection, PadId,
        PadShape, Point, Polygon, Rect, ZoneOutline,
    };

    use super::*;

    fn base_board() -> (Board, NetId, NetId) {
        let mut b = Board::builder("filler_unit", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.rules = DesignRules {
            clearance: Nm(200_000),
            min_clearance: Some(Nm(150_000)),
            edge_clearance: Nm(500_000),
            ..DesignRules::default()
        };
        board
            .nets
            .iter_mut()
            .find(|n| n.id == gnd)
            .unwrap()
            .clearance = Some(Nm(300_000));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == sig)
            .unwrap()
            .clearance = Some(Nm(500_000));
        (board, gnd, sig)
    }

    fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::new(vec![
            Point::mm(x0, y0),
            Point::mm(x1, y0),
            Point::mm(x1, y1),
            Point::mm(x0, y1),
        ])
    }

    #[test]
    fn net_clearance_lookup_uses_per_net_and_default_clearances() {
        let (board, gnd, sig) = base_board();
        let lookup = NetClearanceIndex::new(&board);
        assert_eq!(lookup.clearance(None), Nm(200_000));
        assert_eq!(lookup.clearance(Some(gnd)), Nm(300_000));
        assert_eq!(lookup.clearance(Some(sig)), Nm(500_000));
        assert_eq!(
            lookup.effective_clearance(Some(gnd), Some(sig)),
            Nm(500_000)
        );
        assert_eq!(lookup.effective_clearance(Some(gnd), None), Nm(300_000));
    }

    #[test]
    fn fill_candidate_zones_boundary_validation() {
        let f_cu = LayerId::TOP;

        // Valid 3-vertex triangle with clearance == 0 and thermal_gap == 0.
        let (mut board, gnd, _) = base_board();
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: f_cu,
            outline: Polygon::new(vec![
                Point::mm(2.0, 2.0),
                Point::mm(18.0, 2.0),
                Point::mm(10.0, 18.0),
            ]),
            priority: 0,
            clearance: Nm::ZERO,
            pad_connection: PadConnection::Thermal,
            min_thickness: Nm(100_000),
            thermal_gap: Nm::ZERO,
            thermal_bridge_width: Nm(200_000),
            island_removal: IslandRemoval::Never,
            min_resolved_spokes: None,
        });
        // Add a same-net pad inside the triangle to verify thermal_gap == 0 solid-floods (no holes).
        board.pads.push(Pad {
            id: PadId(0),
            name: "U1.1".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.0, 6.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(f_cu),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        let cands = fill_candidate_zones(&board, &[], &[]).unwrap();
        assert_eq!(cands.len(), 1);
        assert_eq!(cands[0].polygons.len(), 1);
        assert!(
            cands[0].polygons[0].holes.is_empty(),
            "thermal_gap == 0 must solid-flood without cutting thermal voids"
        );

        // Degenerate 3-vertex collinear outline (len == 3, area == 0) must be rejected.
        let (mut col_board, gnd, _) = base_board();
        col_board.zones.push(ZoneOutline {
            net: gnd,
            layer: f_cu,
            outline: Polygon::new(vec![
                Point::mm(2.0, 2.0),
                Point::mm(10.0, 2.0),
                Point::mm(18.0, 2.0),
            ]),
            priority: 0,
            clearance: Nm::ZERO,
            pad_connection: PadConnection::Solid,
            min_thickness: Nm(100_000),
            thermal_gap: Nm::ZERO,
            thermal_bridge_width: Nm(200_000),
            island_removal: IslandRemoval::Never,
            min_resolved_spokes: None,
        });
        assert!(matches!(
            fill_candidate_zones(&col_board, &[], &[]),
            Err(PourError::InvalidZoneOutline { zone_index: 0, .. })
        ));
    }

    #[test]
    fn drill_barrel_cutout_radii_are_exact_for_all_pad_modes() {
        let f_cu = LayerId::TOP;
        let b_cu = LayerId::BOTTOM;

        // Use an odd drill diameter so `(drill + 1) / 2` differs from `(drill - 1) / 2` and `(drill * 1) / 2`.
        let drill = Nm(1_000_001);
        let req_same_net = Nm(300_000); // GND net clearance > zone clearance (100_000)
        let req_foreign = Nm(500_000); // SIG net clearance > GND clearance

        let run_single_pad = |pad: Pad| -> (i64, i64) {
            let (mut board, gnd, _) = base_board();
            board.pads.push(pad);
            board.zones.push(ZoneOutline {
                net: gnd,
                layer: f_cu,
                outline: rect_poly(1.0, 1.0, 19.0, 19.0),
                priority: 0,
                clearance: Nm(100_000),
                pad_connection: PadConnection::None,
                min_thickness: Nm(100_000),
                thermal_gap: Nm(200_000),
                thermal_bridge_width: Nm(200_000),
                island_removal: IslandRemoval::Never,
                min_resolved_spokes: None,
            });
            let cands = fill_candidate_zones(&board, &[], &[]).unwrap();
            assert_eq!(cands.len(), 1);
            assert_eq!(cands[0].polygons.len(), 1);
            assert_eq!(cands[0].polygons[0].holes.len(), 1);
            let hole = &cands[0].polygons[0].holes[0];
            let min_x = hole.vertices.iter().map(|p| p.x.0).min().unwrap();
            let max_x = hole.vertices.iter().map(|p| p.x.0).max().unwrap();
            (min_x, max_x)
        };

        let (_, gnd, sig) = base_board();
        let center = Point::mm(10.0, 10.0);

        // 1. Unflashed same-net THT barrel with PadConnection::None.
        let (min_x, max_x) = run_single_pad(Pad {
            id: PadId(0),
            name: "J1.1".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: center,
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(drill)),
            layers: LayerSet::Single(b_cu), // not flashed on f_cu
            net: Some(gnd),
            zone_connect: Some(PadConnection::None),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        let expected_r_same = (drill.0 + 1) / 2 + req_same_net.0;
        let expected_circle = circumscribed_circle(center, expected_r_same);
        let exp_min_x = expected_circle.iter().map(|p| p.x).min().unwrap();
        let exp_max_x = expected_circle.iter().map(|p| p.x).max().unwrap();
        assert_eq!((min_x, max_x), (exp_min_x, exp_max_x));

        // 2. Flashed same-net THT pad with PadConnection::None where drill > pad size.
        let (min_x, max_x) = run_single_pad(Pad {
            id: PadId(1),
            name: "J1.2".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: center,
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(drill)),
            layers: LayerSet::Single(f_cu), // flashed on f_cu
            net: Some(gnd),
            zone_connect: Some(PadConnection::None),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        assert_eq!((min_x, max_x), (exp_min_x, exp_max_x));

        // 3. Unflashed foreign THT barrel.
        let (min_x, max_x) = run_single_pad(Pad {
            id: PadId(2),
            name: "J1.3".to_string(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: center,
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(drill)),
            layers: LayerSet::Single(b_cu), // not flashed on f_cu
            net: Some(sig),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        let expected_r_foreign = (drill.0 + 1) / 2 + req_foreign.0;
        let expected_foreign_circle = circumscribed_circle(center, expected_r_foreign);
        let exp_f_min_x = expected_foreign_circle.iter().map(|p| p.x).min().unwrap();
        let exp_f_max_x = expected_foreign_circle.iter().map(|p| p.x).max().unwrap();
        assert_eq!((min_x, max_x), (exp_f_min_x, exp_f_max_x));
    }

    #[test]
    fn fill_candidate_zones_for_layers_validates_excluded_layers() {
        // 1. InvalidLayer on a zone excluded by `layer_predicate` must still return InvalidLayer.
        let (mut board_bad_layer, gnd, _) = base_board();
        board_bad_layer.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId(99),
            outline: rect_poly(2.0, 2.0, 18.0, 18.0),
            priority: 0,
            clearance: Nm(200_000),
            pad_connection: PadConnection::Solid,
            min_thickness: Nm(100_000),
            thermal_gap: Nm(200_000),
            thermal_bridge_width: Nm(200_000),
            island_removal: IslandRemoval::Never,
            min_resolved_spokes: None,
        });
        assert_eq!(
            fill_candidate_zones_for_layers(&board_bad_layer, &[], &[], |l| l.id == LayerId::TOP),
            Err(PourError::InvalidLayer { layer: LayerId(99) })
        );

        // 2. InvalidZoneOutline on an excluded layer (F.Cu when predicate only includes B.Cu)
        // must still be rejected upfront.
        let (mut board_bad_outline, gnd, _) = base_board();
        board_bad_outline.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId::TOP,
            outline: Polygon::new(vec![Point::mm(2.0, 2.0), Point::mm(10.0, 2.0)]),
            priority: 0,
            clearance: Nm(200_000),
            pad_connection: PadConnection::Solid,
            min_thickness: Nm(100_000),
            thermal_gap: Nm(200_000),
            thermal_bridge_width: Nm(200_000),
            island_removal: IslandRemoval::Never,
            min_resolved_spokes: None,
        });
        assert!(matches!(
            fill_candidate_zones_for_layers(&board_bad_outline, &[], &[], |l| {
                l.id == LayerId::BOTTOM
            }),
            Err(PourError::InvalidZoneOutline { zone_index: 0, .. })
        ));
    }

    #[test]
    fn pour_context_refill_for_changes_matches_uncached_fill_zones() {
        use pcb_core::LayerRole;
        use std::num::NonZeroUsize;

        let mk_zone =
            |net: NetId, layer: LayerId, priority: u32, x0: f64, y0: f64, x1: f64, y1: f64| {
                ZoneOutline {
                    net,
                    layer,
                    outline: rect_poly(x0, y0, x1, y1),
                    priority,
                    clearance: Nm(200_000),
                    pad_connection: PadConnection::Thermal,
                    min_thickness: Nm(100_000),
                    thermal_gap: Nm(200_000),
                    thermal_bridge_width: Nm(250_000),
                    island_removal: IslandRemoval::Always,
                    min_resolved_spokes: None,
                }
            };

        // (a) Single-layer zone: fill_initial, same-net track -> re_extract_only,
        // unpoured-layer track -> re_extract_only, foreign track on poured layer -> dirty refill.
        {
            let (mut board, gnd, sig) = base_board();
            board.pads.push(Pad {
                id: PadId(0),
                name: "U1.1".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(5.0, 10.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(gnd),
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            board
                .zones
                .push(mk_zone(gnd, LayerId::TOP, 0, 1.0, 1.0, 19.0, 19.0));

            let ctx = PourContext::new(&board).unwrap();
            assert!(ctx.heap_bytes() > 0);
            let mut state = ctx.fill_initial(&board, &[], &[]).unwrap();
            assert_eq!(state.result, fill_zones(&board, &[], &[]).unwrap());
            assert!(state.heap_bytes() > 0);
            assert_eq!(
                ctx.live_heap_bytes(&state),
                (ctx.heap_bytes() + state.heap_bytes()) as u64
            );

            // Same-net track on F.Cu does not dirty any foreign zone -> did_fill == false.
            let t_same = vec![Track {
                net: gnd,
                layer: LayerId::TOP,
                start: Point::mm(5.0, 10.0),
                end: Point::mm(12.0, 10.0),
                width: Nm(250_000),
            }];
            let dirty_same = ctx.dirty_layers_for_copper(&board, &t_same, &[]);
            assert!(dirty_same.iter().all(|&d| !d));
            let (next_same, did_fill) = ctx
                .refill_for_changes(&board, &state, &dirty_same, &t_same, &[])
                .unwrap();
            assert!(!did_fill);
            assert_eq!(next_same.result, fill_zones(&board, &t_same, &[]).unwrap());
            state = next_same;

            // Foreign track on unpoured B.Cu -> did_fill == false.
            let t_bot = vec![
                t_same[0].clone(),
                Track {
                    net: sig,
                    layer: LayerId::BOTTOM,
                    start: Point::mm(4.0, 4.0),
                    end: Point::mm(16.0, 4.0),
                    width: Nm(250_000),
                },
            ];
            let dirty_bot = ctx.dirty_layers_for_copper(&board, &t_bot[1..], &[]);
            assert!(dirty_bot.iter().all(|&d| !d));
            let (next_bot, did_fill) = ctx
                .refill_for_changes(&board, &state, &dirty_bot, &t_bot, &[])
                .unwrap();
            assert!(!did_fill);
            assert_eq!(next_bot.result, fill_zones(&board, &t_bot, &[]).unwrap());
            state = next_bot;

            // Foreign track on poured F.Cu -> did_fill == true and matches uncached fill_zones.
            let mut t_foreign = t_bot;
            t_foreign.push(Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 2.0),
                end: Point::mm(10.0, 18.0),
                width: Nm(400_000),
            });
            let dirty_top = ctx.dirty_layers_for_copper(&board, &t_foreign[2..], &[]);
            assert_eq!(dirty_top, vec![true, false]);
            let (next_top, did_fill) = ctx
                .refill_for_changes(&board, &state, &dirty_top, &t_foreign, &[])
                .unwrap();
            assert!(did_fill);
            assert_eq!(
                next_top.result,
                fill_zones(&board, &t_foreign, &[]).unwrap()
            );
        }

        // (b) Multi-priority same-layer cascading zones (high-priority VCC inside lower-priority GND).
        {
            let mut b = Board::builder("multi_prio", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
            let gnd = b.add_net("GND");
            let vcc = b.add_net("VCC");
            let sig = b.add_net("SIG");
            let mut board = b.build();
            board.pads = vec![
                Pad {
                    id: PadId(0),
                    name: "P_GND".into(),
                    identity: None,
                    property: pcb_core::PadProperty::None,
                    mask_layers: pcb_core::PadMaskSides::default(),
                    position: Point::mm(4.0, 10.0),
                    copper_offset: pcb_core::Point::ORIGIN,
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::TOP),
                    net: Some(gnd),
                    zone_connect: None,
                    clearance: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Pad {
                    id: PadId(1),
                    name: "P_VCC".into(),
                    identity: None,
                    property: pcb_core::PadProperty::None,
                    mask_layers: pcb_core::PadMaskSides::default(),
                    position: Point::mm(12.0, 10.0),
                    copper_offset: pcb_core::Point::ORIGIN,
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::TOP),
                    net: Some(vcc),
                    zone_connect: None,
                    clearance: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
            ];
            board.zones = vec![
                mk_zone(gnd, LayerId::TOP, 0, 1.0, 1.0, 19.0, 19.0),
                mk_zone(vcc, LayerId::TOP, 2, 8.0, 4.0, 16.0, 16.0),
            ];

            let ctx = PourContext::new(&board).unwrap();
            let state0 = ctx.fill_initial(&board, &[], &[]).unwrap();
            assert_eq!(state0.result, fill_zones(&board, &[], &[]).unwrap());

            // Adding a VCC track on F.Cu is foreign to GND on F.Cu -> F.Cu is dirty, cascading both zones.
            let tracks = vec![
                Track {
                    net: vcc,
                    layer: LayerId::TOP,
                    start: Point::mm(12.0, 10.0),
                    end: Point::mm(15.0, 10.0),
                    width: Nm(300_000),
                },
                Track {
                    net: sig,
                    layer: LayerId::TOP,
                    start: Point::mm(10.0, 2.0),
                    end: Point::mm(10.0, 18.0),
                    width: Nm(300_000),
                },
            ];
            let dirty = ctx.dirty_layers_for_copper(&board, &tracks, &[]);
            assert_eq!(dirty, vec![true, false]);
            let (state1, did_fill) = ctx
                .refill_for_changes(&board, &state0, &dirty, &tracks, &[])
                .unwrap();
            assert!(did_fill);
            assert_eq!(state1.result, fill_zones(&board, &tracks, &[]).unwrap());
        }

        // (c) 2-layer GND-only board: same-net stitch via + Tier 1 dogbone track -> re_extract_only!
        {
            let (mut board, gnd, _) = base_board();
            board.pads = vec![
                Pad {
                    id: PadId(0),
                    name: "P1".into(),
                    identity: None,
                    property: pcb_core::PadProperty::None,
                    mask_layers: pcb_core::PadMaskSides::default(),
                    position: Point::mm(4.0, 10.0),
                    copper_offset: pcb_core::Point::ORIGIN,
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::TOP),
                    net: Some(gnd),
                    zone_connect: None,
                    clearance: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Pad {
                    id: PadId(1),
                    name: "P2".into(),
                    identity: None,
                    property: pcb_core::PadProperty::None,
                    mask_layers: pcb_core::PadMaskSides::default(),
                    position: Point::mm(16.0, 10.0),
                    copper_offset: pcb_core::Point::ORIGIN,
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::BOTTOM),
                    net: Some(gnd),
                    zone_connect: None,
                    clearance: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
            ];
            board.zones = vec![
                mk_zone(gnd, LayerId::TOP, 0, 1.0, 1.0, 19.0, 19.0),
                mk_zone(gnd, LayerId::BOTTOM, 0, 1.0, 1.0, 19.0, 19.0),
            ];

            let ctx = PourContext::new(&board).unwrap();
            let state0 = ctx.fill_initial(&board, &[], &[]).unwrap();
            assert_eq!(state0.result, fill_zones(&board, &[], &[]).unwrap());

            let added_tracks = vec![Track {
                net: gnd,
                layer: LayerId::TOP,
                start: Point::mm(4.0, 10.0),
                end: Point::mm(6.0, 10.0),
                width: Nm(250_000),
            }];
            let added_vias = vec![Via {
                net: gnd,
                position: Point::mm(10.0, 10.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            }];
            let dirty = ctx.dirty_layers_for_copper(&board, &added_tracks, &added_vias);
            assert_eq!(dirty, vec![false, false]);
            let (state1, did_fill) = ctx
                .refill_for_changes(&board, &state0, &dirty, &added_tracks, &added_vias)
                .unwrap();
            assert!(!did_fill);
            assert_eq!(
                state1.result,
                fill_zones(&board, &added_tracks, &added_vias).unwrap()
            );
        }

        // (d) 4-layer mixed-zone split planes + parallel caller-pool parity.
        {
            let mut b = Board::builder("four_layer_split", Rect::from_mm(0.0, 0.0, 24.0, 24.0));
            let gnd = b.add_net("GND");
            let vcc = b.add_net("VCC");
            let v33 = b.add_net("3V3");
            let sig = b.add_net("SIG");
            let mut board = b.build();
            board.layers = vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ];
            board.pads = vec![
                Pad {
                    id: PadId(0),
                    name: "J1.1".into(),
                    identity: None,
                    property: pcb_core::PadProperty::None,
                    mask_layers: pcb_core::PadMaskSides::default(),
                    position: Point::mm(5.0, 12.0),
                    copper_offset: pcb_core::Point::ORIGIN,
                    shape: PadShape::Circle {
                        diameter: Nm(1_200_000),
                    },
                    rotation_mdeg: 0,
                    drill: Some(pcb_core::DrillShape::Circle(Nm(600_000))),
                    layers: LayerSet::All,
                    net: Some(gnd),
                    zone_connect: None,
                    clearance: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Pad {
                    id: PadId(1),
                    name: "J1.2".into(),
                    identity: None,
                    property: pcb_core::PadProperty::None,
                    mask_layers: pcb_core::PadMaskSides::default(),
                    position: Point::mm(10.0, 12.0),
                    copper_offset: pcb_core::Point::ORIGIN,
                    shape: PadShape::Circle {
                        diameter: Nm(1_200_000),
                    },
                    rotation_mdeg: 0,
                    drill: Some(pcb_core::DrillShape::Circle(Nm(600_000))),
                    layers: LayerSet::All,
                    net: Some(vcc),
                    zone_connect: None,
                    clearance: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Pad {
                    id: PadId(2),
                    name: "J1.3".into(),
                    identity: None,
                    property: pcb_core::PadProperty::None,
                    mask_layers: pcb_core::PadMaskSides::default(),
                    position: Point::mm(18.0, 12.0),
                    copper_offset: pcb_core::Point::ORIGIN,
                    shape: PadShape::Circle {
                        diameter: Nm(1_200_000),
                    },
                    rotation_mdeg: 0,
                    drill: Some(pcb_core::DrillShape::Circle(Nm(600_000))),
                    layers: LayerSet::All,
                    net: Some(v33),
                    zone_connect: None,
                    clearance: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
            ];
            board.zones = vec![
                mk_zone(gnd, LayerId(0), 0, 1.0, 1.0, 23.0, 23.0),
                mk_zone(gnd, LayerId(1), 0, 1.0, 1.0, 23.0, 23.0),
                mk_zone(vcc, LayerId(2), 0, 1.0, 1.0, 13.0, 23.0),
                mk_zone(v33, LayerId(2), 0, 14.0, 1.0, 23.0, 23.0),
                mk_zone(gnd, LayerId(3), 0, 1.0, 1.0, 23.0, 23.0),
            ];

            let ctx = PourContext::new(&board).unwrap();
            let state0 = ctx.fill_initial(&board, &[], &[]).unwrap();
            assert_eq!(state0.result, fill_zones(&board, &[], &[]).unwrap());

            // 1. GND via dirties ONLY In2.Cu (foreign to VCC and 3V3; same-net on F.Cu/In1/B.Cu).
            let via_gnd = vec![Via {
                net: gnd,
                position: Point::mm(11.0, 6.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            }];
            let dirty_via = ctx.dirty_layers_for_copper(&board, &[], &via_gnd);
            assert_eq!(dirty_via, vec![false, false, true, false]);
            let (state1, did_fill) = ctx
                .refill_for_changes(&board, &state0, &dirty_via, &[], &via_gnd)
                .unwrap();
            assert!(did_fill);
            assert_eq!(state1.result, fill_zones(&board, &[], &via_gnd).unwrap());

            // 2. SIG track on F.Cu dirties ONLY F.Cu.
            let tracks_sig = vec![Track {
                net: sig,
                layer: LayerId(0),
                start: Point::mm(3.0, 4.0),
                end: Point::mm(20.0, 4.0),
                width: Nm(300_000),
            }];
            let dirty_sig = ctx.dirty_layers_for_copper(&board, &tracks_sig, &[]);
            assert_eq!(dirty_sig, vec![true, false, false, false]);
            let (state2, did_fill) = ctx
                .refill_for_changes(&board, &state1, &dirty_sig, &tracks_sig, &via_gnd)
                .unwrap();
            assert!(did_fill);
            assert_eq!(
                state2.result,
                fill_zones(&board, &tracks_sig, &via_gnd).unwrap()
            );

            // 3. `dirty_layers_for_nets` with `changed_net_layers` dirties only matching layers.
            let dirty_net = ctx.dirty_layers_for_nets(&board, &[(gnd, LayerId(2))]);
            assert_eq!(dirty_net, vec![false, false, true, false]);

            // 4. Parallel 4-thread caller pool produces bit-identical initial + incremental results.
            let parallel_res = pcb_harness::with_thread_pool(NonZeroUsize::new(4), || {
                let p_ctx = PourContext::new(&board).unwrap();
                let p_s0 = p_ctx.fill_initial(&board, &[], &[]).unwrap();
                let (p_s1, df1) = p_ctx
                    .refill_for_changes(&board, &p_s0, &dirty_via, &[], &via_gnd)
                    .unwrap();
                assert!(df1);
                let (p_s2, df2) = p_ctx
                    .refill_for_changes(&board, &p_s1, &dirty_sig, &tracks_sig, &via_gnd)
                    .unwrap();
                assert!(df2);
                (p_s0.result, p_s2.result)
            });
            assert_eq!(parallel_res.0, state0.result);
            assert_eq!(parallel_res.1, state2.result);
        }
    }

    #[test]
    fn thermal_spoke_preserves_enclosed_interior_holes() {
        let (mut board, gnd, sig) = base_board();
        board.rules.clearance = Nm(150_000);
        board.rules.min_clearance = Some(Nm(150_000));
        board.rules.edge_clearance = Nm(300_000);
        for net in &mut board.nets {
            net.clearance = Some(Nm(150_000));
        }

        // Two GND pads: P1 uses wide Thermal Relief spokes; P2 anchors the main pour.
        board.pads.push(Pad {
            id: PadId(0),
            name: "G1".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(8.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm(2_000_000),
                height: Nm(2_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Thermal),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        board.pads.push(Pad {
            id: PadId(1),
            name: "G2".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(17.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        // Block -X, +Y, and -Y spokes with copper-pour Keepouts so ONLY the wide +X spoke
        // bridges G1 into the surrounding pour.
        for (name, rect) in [
            ("blk_nx", Rect::from_mm(4.0, 7.5, 7.0, 12.5)),
            ("blk_py", Rect::from_mm(5.5, 11.0, 10.5, 14.0)),
            ("blk_ny", Rect::from_mm(5.5, 6.0, 10.5, 9.0)),
        ] {
            board.keepouts.push(pcb_core::Keepout {
                name: name.into(),
                rect,
                polygon: None,
                layers: LayerSet::Single(LayerId::TOP),
                restrictions: pcb_core::KeepoutRestrictions {
                    tracks: false,
                    vias: false,
                    copper_pours: true,
                },
            });
        }

        // Small copper-pour Keepout strictly inside the wide +X spoke [8.0..12.6, 8.0..12.0].
        let inner_ko_center = Point::mm(10.0, 9.2);
        board.keepouts.push(pcb_core::Keepout {
            name: "spoke_hole_ko".into(),
            rect: Rect::from_mm(9.8, 9.0, 10.2, 9.4),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });

        // DRC-legal foreign SIG via (0.6 mm diam / 0.3 mm drill) strictly inside the same wide
        // +X spoke at (10.0, 10.6): clearance to G1 right edge (x = 9.0) is 1.0 - 0.3 = 0.7 mm
        // (> 0.15 mm), and its Anti-Pad (r = 0.45 mm) lies completely inside the 4.0 mm wide spoke.
        let foreign_via = Via {
            net: sig,
            position: Point::mm(10.0, 10.6),
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };

        // Wide thermal spoke (4.0 mm) spanning thermal_gap (2.0 mm) completely surrounds both
        // interior obstacles on the +X side of G1.
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId::TOP,
            outline: Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
            priority: 0,
            clearance: Nm(150_000),
            pad_connection: PadConnection::Thermal,
            min_thickness: Nm(200_000),
            thermal_gap: Nm(2_000_000),
            thermal_bridge_width: Nm(4_000_000),
            island_removal: IslandRemoval::Always,
            min_resolved_spokes: None,
        });

        let pour = fill_zones(&board, &[], std::slice::from_ref(&foreign_via)).expect("fill_zones");
        assert!(!pour.zones.is_empty());

        // Neither enclosed obstacle center may be flooded over by the unioned spoke!
        for z in &pour.zones {
            for poly in &z.polygons {
                assert!(
                    !poly.contains_point(foreign_via.position),
                    "clipped thermal spoke flooded over enclosed foreign via Anti-Pad"
                );
                assert!(
                    !poly.contains_point(inner_ko_center),
                    "clipped thermal spoke flooded over enclosed copper-pour Keepout"
                );
            }
        }

        // Full DRC + connectivity check: 0 violations AND G1 stays connected through the holed spoke.
        let sol = pcb_core::RoutingSolution {
            tracks: Vec::new(),
            vias: vec![foreign_via],
            zones: pour.zones,
        };
        let drc = pcb_drc::check_drc(&board, &sol);
        assert_eq!(
            drc.error_count(),
            0,
            "holed thermal spoke must be DRC-clean, got: {:?}",
            drc.violations
        );
        assert!(
            drc.ratsnest.is_empty(),
            "G1 must remain connected to G2 through the holed +X spoke: {:?}",
            drc.ratsnest
        );
    }

    #[test]
    fn flashed_tht_pad_with_drill_larger_than_shape_uses_union_for_void_spokes_and_core() {
        let (mut board, gnd, _sig) = base_board();
        board.rules.clearance = Nm(150_000);
        board.rules.min_clearance = Some(Nm(150_000));
        board.rules.edge_clearance = Nm(300_000);

        // Flashed THT pad whose drill (1.2 mm, r = 0.6 mm) is strictly larger than pad.shape
        // (0.4 mm circle, r = 0.2 mm).
        let p1_pos = Point::mm(10.0, 10.0);
        board.pads.push(Pad {
            id: PadId(0),
            name: "THT1".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: p1_pos,
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(400_000),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(Nm(1_200_000))),
            layers: LayerSet::All,
            net: Some(gnd),
            zone_connect: Some(PadConnection::Thermal),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        board.pads.push(Pad {
            id: PadId(1),
            name: "G2".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(16.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId::TOP,
            outline: Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
            priority: 0,
            clearance: Nm(150_000),
            pad_connection: PadConnection::Thermal,
            min_thickness: Nm(200_000),
            thermal_gap: Nm(300_000),
            thermal_bridge_width: Nm(250_000),
            island_removal: IslandRemoval::Always,
            min_resolved_spokes: None,
        });

        let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
        let top_zone = pour
            .zones
            .iter()
            .find(|z| z.net == gnd && z.layer == LayerId::TOP)
            .expect("top GND zone");

        // 1. Thermal air-gap void must clear around the 0.6 mm drill barrel + 0.3 mm gap = 0.9 mm.
        //    Circle pads use 45°/135°/225°/315° default spokes (ADR 0021), so along +X (0°)
        //    at r = 0.75 mm (> pad.shape 0.2 + 0.3 = 0.5 mm, < drill_r 0.6 + 0.3 = 0.9 mm),
        //    there must be NO copper.
        let void_pt = Point::nm(p1_pos.x.0 + 750_000, p1_pos.y.0);
        assert!(
            !top_zone.polygons.iter().any(|p| p.contains_point(void_pt)),
            "thermal void must use drill barrel radius, not smaller pad.shape"
        );

        // 2. Spoke reach must bridge across [0.6 mm, 0.9 mm] along 45° diagonal.
        let spoke_pt = Point::nm(
            p1_pos.x.0 + (750_000.0 * std::f64::consts::FRAC_1_SQRT_2) as i64,
            p1_pos.y.0 + (750_000.0 * std::f64::consts::FRAC_1_SQRT_2) as i64,
        );
        assert!(
            top_zone.polygons.iter().any(|p| p.contains_point(spoke_pt)),
            "thermal spoke must reach past drill+gap along 45° for circle pad"
        );

        // 3. DRC & connectivity: THT1 connects cleanly to G2 with 0 violations.
        let sol = pcb_core::RoutingSolution {
            tracks: Vec::new(),
            vias: Vec::new(),
            zones: pour.zones,
        };
        let drc = pcb_drc::check_drc(&board, &sol);
        assert_eq!(drc.error_count(), 0, "DRC errors: {:?}", drc.violations);
        assert!(
            drc.ratsnest.is_empty(),
            "THT1 should connect to G2 through thermal spokes: {:?}",
            drc.ratsnest
        );

        // 4. `pad_core` contact check: add a copper-pour Keepout covering `pad.shape` (r = 0.2 mm)
        //    inside the drill barrel (r = 0.6 mm) so clipped spokes ONLY intersect the drill barrel,
        //    NEVER `pad.shape`. Spokes must STILL be retained via `pad_core = pad.shape ∪ drill`!
        board.keepouts.push(pcb_core::Keepout {
            name: "cover_small_shape".into(),
            rect: Rect::from_mm(9.75, 9.75, 10.25, 10.25),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
        let pour_ko = fill_zones(&board, &[], &[]).expect("fill_zones with core keepout");
        let top_ko = pour_ko
            .zones
            .iter()
            .find(|z| z.net == gnd && z.layer == LayerId::TOP)
            .expect("top GND zone with core keepout");
        assert!(
            top_ko.polygons.iter().any(|p| p.contains_point(spoke_pt)),
            "spoke touching drill barrel (outside pad.shape) must pass pad_core union check"
        );
    }

    #[test]
    fn pour_context_via_substrate_includes_legal_safety_eps() {
        let (mut board, _gnd, _sig) = base_board();
        board.rules.edge_clearance = Nm(500_000);
        board.rules.via_diameter = Nm(600_001);
        board.rules.via_drill = Nm(300_001);

        let ctx = PourContext::new(&board).expect("PourContext::new");
        let min_x = ctx
            .via_substrate
            .iter()
            .flat_map(|s| s[0].iter().map(|p| p.x))
            .min()
            .expect("non-empty via_substrate");
        // edge_clearance (500_000) + ceil(via_diameter / 2) (300_001) + LEGAL_SAFETY_EPS_NM (16)
        assert_eq!(min_x, 800_017);
    }

    #[test]
    fn refill_for_changes_shares_clean_layers_via_arc_without_cloning() {
        let (mut board, gnd, sig) = base_board();
        let rect = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId::TOP,
            outline: rect.clone(),
            priority: 0,
            clearance: Nm(200_000),
            pad_connection: PadConnection::Solid,
            min_thickness: Nm(100_000),
            thermal_gap: Nm(200_000),
            thermal_bridge_width: Nm(300_000),
            island_removal: IslandRemoval::Always,
            min_resolved_spokes: None,
        });
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId::BOTTOM,
            outline: rect,
            priority: 0,
            clearance: Nm(200_000),
            pad_connection: PadConnection::Solid,
            min_thickness: Nm(100_000),
            thermal_gap: Nm(200_000),
            thermal_bridge_width: Nm(300_000),
            island_removal: IslandRemoval::Always,
            min_resolved_spokes: None,
        });
        board.pads.push(Pad {
            id: PadId(0),
            name: "G1".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(3.0, 3.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(Nm(500_000))),
            layers: LayerSet::All,
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        let ctx = PourContext::new(&board).expect("PourContext::new");
        let initial = ctx.fill_initial(&board, &[], &[]).expect("fill_initial");
        assert_eq!(initial.candidates_by_layer.len(), 2);
        assert!(initial.heap_bytes() > 0);

        // 1. Clean `re_extract_only` fast path shares BOTH layer Arcs with zero cloning.
        let (re_extracted, did_fill) = ctx
            .refill_for_changes(&board, &initial, &[false, false], &[], &[])
            .expect("re_extract_only");
        assert!(!did_fill);
        assert!(Arc::ptr_eq(
            &initial.candidates_by_layer[0],
            &re_extracted.candidates_by_layer[0]
        ));
        assert!(Arc::ptr_eq(
            &initial.candidates_by_layer[1],
            &re_extracted.candidates_by_layer[1]
        ));

        // 2. Dirtying only TOP (layer 0) via a foreign track rebuilds TOP Arc and shares BOTTOM Arc.
        let foreign_track = Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(8.0, 8.0),
            end: Point::mm(12.0, 8.0),
            width: Nm(300_000),
        };
        let dirty = ctx.dirty_layers_for_copper(&board, std::slice::from_ref(&foreign_track), &[]);
        assert_eq!(dirty, vec![true, false]);
        let (partial, did_fill) = ctx
            .refill_for_changes(
                &board,
                &initial,
                &dirty,
                std::slice::from_ref(&foreign_track),
                &[],
            )
            .expect("partial refill");
        assert!(did_fill);
        assert!(
            !Arc::ptr_eq(
                &initial.candidates_by_layer[0],
                &partial.candidates_by_layer[0]
            ),
            "dirty TOP layer must allocate fresh Arc<[CandidateZone]>"
        );
        assert!(
            Arc::ptr_eq(
                &initial.candidates_by_layer[1],
                &partial.candidates_by_layer[1]
            ),
            "clean BOTTOM layer must be shared in O(1) via Arc::clone"
        );
        assert!(partial.heap_bytes() > 0);
    }

    #[test]
    fn fill_zones_and_legality_enforce_min_hole_clearance_and_min_hole_to_hole() {
        let mut b = Board::builder("pour_hole_clr", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                trace_width: Nm::from_mm(0.20),
                clearance: Nm::from_mm(0.15),
                via_diameter: Nm::from_mm(0.60),
                via_drill: Nm::from_mm(0.30),
                edge_clearance: Nm::from_mm(0.50),
                min_hole_clearance: Some(Nm::from_mm(0.45)),
                min_hole_to_hole: Some(Nm::from_mm(0.40)),
                ..pcb_core::DesignRules::default()
            });
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_tht_pad(
            "S_THT",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.8),
            Some(sig),
        );
        b.add_pad(
            "NPTH",
            Point::mm(15.0, 10.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            pcb_core::LayerSet::All,
            None,
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(1.0))),
        );
        b.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
            Nm::from_mm(0.15),
        ));
        let board = b.build();

        let foreign_via = Via {
            net: sig,
            position: Point::mm(10.0, 15.0),
            diameter: Nm::from_mm(0.60),
            drill: Nm::from_mm(0.30),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let poured = fill_zones(&board, &[], std::slice::from_ref(&foreign_via)).unwrap();
        let sol = pcb_core::RoutingSolution {
            tracks: vec![],
            vias: vec![foreign_via],
            zones: poured.zones,
        };
        let report = pcb_drc::check_drc(&board, &sol);
        assert!(
            report.is_clean(),
            "filled zones must clear foreign drilled pads, NPTH, and foreign vias by min_hole_clearance: {:?}",
            report.violations
        );

        // Verify StaticLegalityIndex enforces min_hole_to_hole on same-net and foreign vias.
        let legality = StaticLegalityIndex::new(&board);
        // Same-net via at 0.50mm from S_THT (drill_r_sum = 0.40 + 0.15 = 0.55mm; + h2h 0.40 = 0.95mm):
        // At 0.80mm: barrels don't overlap (0.80 > 0.55), but sep = 0.25mm < 0.40mm -> illegal!
        assert!(!legality.is_via_legal(&board, sig, Point::mm(10.80, 10.0), &[], &[], 0));
        // At 1.00mm: barrel sep = 0.45mm >= 0.40mm -> legal!
        assert!(legality.is_via_legal(&board, sig, Point::mm(11.00, 10.0), &[], &[], 0));
    }

    #[test]
    fn circle_pad_uses_45_degree_spokes_and_rect_reports_starved_without_solid_fallback() {
        let (mut board, gnd, sig) = base_board();
        board.rules.clearance = Nm::from_mm(0.2);
        board.rules.min_clearance = Some(Nm::from_mm(0.2));
        board.rules.min_resolved_spokes = Some(2);

        // Rect pad at (6, 10) and Circle pad at (14, 10), both surrounded on 3 orthogonal sides
        // (-X, +X, +Y) by foreign SIG tracks.
        board.pads.push(Pad {
            id: PadId(0),
            name: "TP_RECT".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(6.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        board.pads.push(Pad {
            id: PadId(1),
            name: "TP_CIRCLE".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(14.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_mm(0.3),
        );
        zone.min_thickness = Nm::from_mm(0.25);
        zone.thermal_gap = Nm::from_mm(0.5);
        zone.thermal_bridge_width = Nm::from_mm(0.4);
        board.zones.push(zone);

        // U-shaped foreign fences around both pads (leaving -Y open).
        let tracks = vec![
            // Around TP_RECT (6, 10)
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(4.5, 8.5),
                end: Point::mm(4.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(7.5, 8.5),
                end: Point::mm(7.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(4.5, 11.5),
                end: Point::mm(7.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            // Around TP_CIRCLE (14, 10)
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(12.5, 8.5),
                end: Point::mm(12.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(15.5, 8.5),
                end: Point::mm(15.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(12.5, 11.5),
                end: Point::mm(15.5, 11.5),
                width: Nm::from_mm(0.3),
            },
        ];

        let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
        assert_eq!(
            pour.starved_thermals.len(),
            1,
            "only TP_RECT (1 spoke) should be starved; TP_CIRCLE escapes via 2 diagonal 45° spokes: {:?}",
            pour.starved_thermals
        );
        assert_eq!(
            pour.starved_thermals[0],
            StarvedThermalPad {
                pad: PadId(0),
                layer: LayerId::TOP,
                net: gnd,
                resolved_spokes: 1,
                required_spokes: 2,
            }
        );

        // Verify no silent fallback to solid flood on TP_RECT: the open -Y corner void must remain clear.
        let void_corner = Point::mm(6.0 + 0.85, 10.0 - 0.85);
        assert!(
            !pour.zones[0]
                .polygons
                .iter()
                .any(|p| p.contains_point(void_corner)),
            "starved pad must NOT silently fall back to solid flood"
        );
    }

    #[test]
    fn clipped_spoke_morphological_opening_rejects_pinched_spoke_and_keeps_exact_min_thickness() {
        let (mut board, gnd, sig) = base_board();
        board.rules.clearance = Nm::from_mm(0.2);
        board.rules.min_clearance = Some(Nm::from_mm(0.2));
        board.rules.min_resolved_spokes = Some(2);

        // Pad 0: Rect pad where thermal_bridge_width == min_thickness (0.25 mm), unobstructed -> 4 spokes survive.
        board.pads.push(Pad {
            id: PadId(0),
            name: "EXACT_W".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(5.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // Pad 1: Circle pad where thermal_bridge_width == min_thickness (0.25 mm), unobstructed -> 4 diagonal spokes survive.
        board.pads.push(Pad {
            id: PadId(1),
            name: "EXACT_CIRCLE".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(10.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // Pad 2: Rect pad with -X and +Y blocked, -Y open (1 spoke), and +X pinched to 0.15 mm (< min_thickness 0.25 mm).
        board.pads.push(Pad {
            id: PadId(2),
            name: "PINCHED".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(15.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_mm(0.3),
        );
        zone.min_thickness = Nm::from_mm(0.25);
        zone.thermal_gap = Nm::from_mm(0.5);
        zone.thermal_bridge_width = Nm::from_mm(0.25); // exact == min_thickness
        board.zones.push(zone);

        // Block -X and +Y around PINCHED (15, 10), and pinch +X spoke between two tracks
        // leaving only 0.15 mm clear opening (< 0.25 mm min_thickness):
        // track width = 0.2 mm (r = 0.1 mm), clearance = 0.3 mm -> halo half-width = 0.4 mm.
        // Placing tracks at y = 10 ± 0.475 mm leaves 2 * (0.475 - 0.4) = 0.15 mm clear slot!
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(13.5, 8.5),
                end: Point::mm(13.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(13.5, 11.5),
                end: Point::mm(16.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            // Upper and lower pinch tracks on +X side of PINCHED at x = 15.85 (mid-gap)
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(15.85, 10.475),
                end: Point::mm(16.8, 10.475),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(15.85, 9.525),
                end: Point::mm(16.8, 9.525),
                width: Nm::from_mm(0.2),
            },
        ];

        let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
        assert_eq!(
            pour.starved_thermals,
            vec![StarvedThermalPad {
                pad: PadId(2),
                layer: LayerId::TOP,
                net: gnd,
                resolved_spokes: 1,
                required_spokes: 2,
            }],
            "EXACT_W and EXACT_CIRCLE must survive exact min_thickness opening, while PINCHED must lose its 0.15 mm pinched spoke"
        );
    }

    #[test]
    fn starved_thermals_honors_zone_override_solid_exemption_and_outside_outline_pads() {
        let (mut board, gnd, sig) = base_board();
        board.rules.clearance = Nm::from_mm(0.2);
        board.rules.min_clearance = Some(Nm::from_mm(0.2));
        board.rules.min_resolved_spokes = Some(2);

        // Pad 0: Thermal pad inside zone, completely boxed in (0 spokes).
        board.pads.push(Pad {
            id: PadId(0),
            name: "BOXED".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(6.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // Pad 1: Solid pad inside zone, completely boxed in -> exempt.
        board.pads.push(Pad {
            id: PadId(1),
            name: "SOLID_PAD".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(12.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        // Pad 2: Thermal pad OUTSIDE zone outline -> must NOT be reported as starved.
        board.pads.push(Pad {
            id: PadId(2),
            name: "OUTSIDE".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(18.0, 10.0),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(1.2),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });

        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 15.0, 19.0),
            Nm::from_mm(0.3),
        );
        zone.min_thickness = Nm::from_mm(0.25);
        zone.thermal_gap = Nm::from_mm(0.5);
        zone.thermal_bridge_width = Nm::from_mm(0.4);
        board.zones.push(zone);

        // Box around BOXED (6, 10) on all 4 sides -> 0 spokes.
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(4.5, 8.5),
                end: Point::mm(4.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(7.5, 8.5),
                end: Point::mm(7.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(4.5, 11.5),
                end: Point::mm(7.5, 11.5),
                width: Nm::from_mm(0.3),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(4.5, 8.5),
                end: Point::mm(7.5, 8.5),
                width: Nm::from_mm(0.3),
            },
        ];

        let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
        assert_eq!(
            pour.starved_thermals,
            vec![StarvedThermalPad {
                pad: PadId(0),
                layer: LayerId::TOP,
                net: gnd,
                resolved_spokes: 0,
                required_spokes: 2,
            }]
        );

        // Per-zone min_resolved_spokes = Some(0) disables starvation reporting for this zone.
        board.zones[0].min_resolved_spokes = Some(0);
        let pour_disabled = fill_zones(&board, &tracks, &[]).expect("fill_zones disabled");
        assert!(pour_disabled.starved_thermals.is_empty());
    }

    #[test]
    fn fill_zones_honors_local_pad_clearance_for_antipads_and_ignores_same_net_thermal_solid() {
        // Board: default clearance = 0.25mm, min_clearance = 0.10mm, zone clearance = 0.30mm,
        // min_hole_clearance = 0.25mm.
        let mut b = Board::builder("local_clr_pour", Rect::from_mm(0.0, 0.0, 36.0, 12.0))
            .layers(2)
            .rules(DesignRules {
                clearance: Nm::from_mm(0.25),
                min_clearance: Some(Nm::from_mm(0.10)),
                min_hole_clearance: Some(Nm::from_mm(0.25)),
                edge_clearance: Nm::from_mm(0.25),
                ..Default::default()
            });
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");

        // 0: Foreign SMD tightened to 0.12mm (< zone 0.30mm) at (6, 6), diam 1.0 (r=0.5)
        b.add_smd_circle_pad(
            "F_TIGHT",
            Point::mm(6.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        // 1: Foreign SMD enlarged to 0.60mm (> zone 0.30mm) at (12, 6), diam 1.0 (r=0.5)
        b.add_smd_circle_pad(
            "F_BIG",
            Point::mm(12.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
        // 2: Same-net PadConnection::None enlarged to 0.60mm at (18, 6), diam 1.0 (r=0.5)
        b.add_smd_circle_pad(
            "SAME_NONE",
            Point::mm(18.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        // 3: Same-net Solid with enlarged 0.80mm clearance (MUST be ignored -> flooded solid!) at (24, 6)
        b.add_smd_circle_pad(
            "SAME_SOLID",
            Point::mm(24.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        // 4: Same-net Thermal with enlarged 0.80mm clearance (MUST be ignored -> thermal_gap 0.30mm!) at (30, 6)
        b.add_smd_circle_pad(
            "SAME_THERM",
            Point::mm(30.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );

        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 35.0, 11.0)),
            Nm::from_mm(0.30),
        );
        zone.pad_connection = PadConnection::Thermal;
        zone.thermal_gap = Nm::from_mm(0.30);
        zone.thermal_bridge_width = Nm::from_mm(0.30);

        let mut board = b.build();
        board.zones.push(zone);
        board.pads[0].clearance = Some(Nm::from_mm(0.12));
        board.pads[1].clearance = Some(Nm::from_mm(0.60));
        board.pads[2].zone_connect = Some(PadConnection::None);
        board.pads[2].clearance = Some(Nm::from_mm(0.60));
        board.pads[3].zone_connect = Some(PadConnection::Solid);
        board.pads[3].clearance = Some(Nm::from_mm(0.80));
        board.pads[4].zone_connect = Some(PadConnection::Thermal);
        board.pads[4].clearance = Some(Nm::from_mm(0.80));

        let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
        assert_eq!(pour.zones.len(), 1);
        let filled = &pour.zones[0];

        let has_copper = |x_mm: f64, y_mm: f64| -> bool {
            let p = Point::mm(x_mm, y_mm);
            filled.polygons.iter().any(|fp| fp.contains_point(p))
        };

        // F_TIGHT (x=6, r=0.5, clr=0.12 -> antipad edge ~6.62):
        // x=6.58 inside void, x=6.70 inside copper (well below zone clearance 0.30mm -> 6.80)!
        assert!(!has_copper(6.58, 6.0));
        assert!(has_copper(6.70, 6.0));

        // F_BIG (x=12, r=0.5, clr=0.60 -> antipad edge ~13.10):
        // x=13.00 inside void (well above zone clearance 0.30mm -> 12.80), x=13.20 inside copper.
        assert!(!has_copper(13.00, 6.0));
        assert!(has_copper(13.20, 6.0));

        // SAME_NONE (x=18, r=0.5, clr=0.60 -> antipad edge ~19.10):
        assert!(!has_copper(19.00, 6.0));
        assert!(has_copper(19.20, 6.0));

        // SAME_SOLID (x=24, r=0.5, clr=0.80 ignored -> solid copper right at pad center and edge!):
        assert!(has_copper(24.0, 6.0));
        assert!(has_copper(24.70, 6.0));

        // SAME_THERM (x=30, r=0.5, thermal_gap=0.30, clr=0.80 ignored -> copper present at 0.50mm outside pad edge):
        // Diagonal 45deg off-spoke at distance 0.5+0.45 = 0.95mm from center (well inside 0.5+0.80=1.30mm!).
        let d = 0.95 / std::f64::consts::SQRT_2;
        assert!(
            has_copper(30.0 + d, 6.0 + d),
            "same-net Thermal pad must ignore 0.80mm local clearance and use 0.30mm thermal_gap"
        );
    }

    #[test]
    fn fill_zones_cuts_unflashed_foreign_via_antipad_from_drill_radius() {
        let mut b = Board::builder("unflashed_via_pour", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(gnd),
        );
        let mut board = b.build();
        board.layers = vec![
            pcb_core::Layer::new(LayerId(0), "F.Cu"),
            pcb_core::Layer::new(LayerId(1), "In1.Cu"),
            pcb_core::Layer::new(LayerId(2), "In2.Cu"),
            pcb_core::Layer::new(LayerId(3), "B.Cu"),
        ];
        board.rules.clearance = Nm::from_mm(0.20);
        board.rules.min_hole_clearance = Some(Nm::from_mm(0.25));
        let mut z = ZoneOutline::new(
            gnd,
            LayerId(1),
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_mm(0.20),
        );
        z.pad_connection = PadConnection::Solid;
        board.zones.push(z);

        // Foreign through-via at (10, 10) with big annular ring (diameter 1.4mm -> r=0.7mm)
        // and small drill (0.3mm -> r=0.15mm), flashed only on outer layers F.Cu & B.Cu.
        // On unflashed In1.Cu, anti-pad radius = 0.15 + max(0.20, 0.25) = 0.40mm,
        // so point (10.55, 10.0) (dist 0.55mm < 0.70mm flashed ring) MUST be solid copper!
        let mut via = Via::standard(
            sig,
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.4),
            Nm::from_mm(0.3),
            LayerId(0),
            LayerId(3),
        );
        via.flashed_layers = Some(LayerSet::Some(vec![LayerId(0), LayerId(3)]));
        via.remove_unused_layers = true;
        via.keep_end_layers = true;

        let pour = fill_zones(&board, &[], &[via.clone()]).expect("fill_zones");
        assert_eq!(pour.zones.len(), 1);
        let poly = &pour.zones[0].polygons[0];
        assert!(
            poly.contains_point(Point::mm(10.55, 10.0)),
            "unflashed In1.Cu anti-pad must use drill radius (0.40mm), not flashed ring (0.90mm)"
        );
        assert!(
            !poly.contains_point(Point::mm(10.30, 10.0)),
            "point inside drill_r + min_hole_clearance (0.40mm) must be cleared"
        );

        let sol = pcb_core::RoutingSolution {
            tracks: Vec::new(),
            vias: vec![via],
            zones: pour.zones,
        };
        let drc = pcb_drc::check_drc(&board, &sol);
        assert!(
            drc.is_clean(),
            "poured board with unflashed foreign via must pass DRC cleanly: {:?}",
            drc.violations
        );
    }

    #[test]
    fn fill_zones_cuts_antipads_around_copper_graphics_and_passes_drc() {
        let mut b =
            Board::builder("cg-pour", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(DesignRules {
                clearance: Nm::from_um(250),
                edge_clearance: Nm::from_um(500),
                ..DesignRules::default()
            });
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.2),
            LayerId::TOP,
            Some(gnd),
        );
        // Segment Copper Graphic inside the GND zone.
        b.add_copper_graphic_segment(
            LayerId::TOP,
            Point::mm(10.0, 8.0),
            Point::mm(10.0, 12.0),
            Nm::from_um(400),
        );
        // Filled Polygon Copper Graphic inside the GND zone.
        b.add_copper_graphic_polygon(LayerId::TOP, rect_poly(16.0, 8.0, 20.0, 12.0));
        b.add_zone(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 29.0, 19.0),
            Nm::from_um(350),
        );
        let board = b.build();

        let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
        assert_eq!(pour.zones.len(), 1);
        // Both Copper Graphics must cut interior anti-pad holes into the poured GND polygon.
        let total_holes: usize = pour.zones[0].polygons.iter().map(|p| p.holes.len()).sum();
        assert!(
            total_holes >= 2,
            "expected >= 2 anti-pad holes for Segment + Polygon copper graphics, got {total_holes}"
        );

        let sol = pcb_core::RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: pour.zones,
        };
        let drc = pcb_drc::check_drc(&board, &sol);
        assert!(
            drc.is_clean(),
            "poured zone around copper graphics must pass pcb-drc cleanly: {:?}",
            drc.violations
        );
    }

    #[test]
    fn foreign_pad_teardrop_envelope_severs_narrow_neck_matching_kicad() {
        let mut b =
            Board::builder("td-neck", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
                clearance: Nm::from_um(200),
                edge_clearance: Nm::from_um(300),
                ..DesignRules::default()
            });
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        let sw_pad_id = b.add_tht_pad(
            "SW.1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.9),
            Nm::from_mm(1.1),
            Some(sig),
        );
        let mut board = b.build();
        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_um(200),
        );
        zone.min_thickness = Nm::from_um(200);
        board.zones.push(zone);

        // Diagonal SIG track leaving SW.1 downward-left; foreign via sits just above-left of
        // the track so a ~0.35 mm gap remains without teardrops, but KiCad's teardrop severs it.
        let tracks = vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(9.5, 9.5),
            end: Point::mm(4.0, 4.0),
            width: Nm::from_um(250),
        }];
        let vias = vec![Via::standard(
            sig,
            Point::mm(7.75, 9.50),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId::TOP,
            LayerId::BOTTOM,
        )];

        // Without teardrop_pads: copper exists at (8.75, 9.45) just above the track entry.
        let pour_no_td = fill_zones(&board, &tracks, &vias).expect("fill without teardrop");
        let probe = Point::mm(8.75, 9.45);
        assert!(
            pour_no_td.zones[0]
                .polygons
                .iter()
                .any(|p| p.contains_point(probe)),
            "without teardrops, copper must fill the gap at {probe:?}"
        );

        // With sw_pad_id in teardrop_pads: teardrop envelope clears the probe point.
        board.teardrop_pads.push(sw_pad_id);
        let pour_td = fill_zones(&board, &tracks, &vias).expect("fill with teardrop");
        assert!(
            !pour_td.zones[0]
                .polygons
                .iter()
                .any(|p| p.contains_point(probe)),
            "with teardrops enabled on SW.1, teardrop halo must clear copper at {probe:?}"
        );
    }

    #[test]
    fn collects_pre_union_isolated_thermal_island_for_single_pad_island() {
        let mut b =
            Board::builder("iso-thermal", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
                clearance: Nm::from_um(200),
                edge_clearance: Nm::from_um(300),
                min_resolved_spokes: Some(2),
                ..DesignRules::default()
            });
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let p_main = b.add_tht_pad(
            "G_MAIN",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(gnd),
        );
        b.add_tht_pad(
            "G_MAIN2",
            Point::mm(3.0, 15.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(gnd),
        );
        let p_iso = b.add_tht_pad(
            "G_ISO",
            Point::mm(13.0, 10.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(gnd),
        );
        let mut board = b.build();
        let mut z_top = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_um(200),
        );
        z_top.min_thickness = Nm::from_um(200);
        z_top.thermal_gap = Nm::from_um(200);
        z_top.thermal_bridge_width = Nm::from_um(250);
        let z_bot = ZoneOutline::new(
            gnd,
            LayerId::BOTTOM,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_um(200),
        );
        board.zones.push(z_top);
        board.zones.push(z_bot);

        // Surround G_ISO on TOP with a closed ring of foreign SIG tracks forming a 4x4 mm
        // pocket that touches ONLY G_ISO on TOP (while G_ISO stays connected to G_MAIN via BOTTOM).
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 7.0),
                end: Point::mm(16.0, 7.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(16.0, 7.0),
                end: Point::mm(16.0, 13.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(16.0, 13.0),
                end: Point::mm(10.0, 13.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 13.0),
                end: Point::mm(10.0, 7.0),
                width: Nm::from_um(300),
            },
        ];

        let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones");
        assert!(
            pour.isolated_thermal_islands
                .iter()
                .any(|isl| isl.net == gnd && isl.layer == LayerId::TOP && isl.pad == p_iso),
            "expected pre-union isolated thermal island for G_ISO on TOP: {:?}",
            pour.isolated_thermal_islands
                .iter()
                .map(|isl| (isl.net, isl.layer, isl.pad))
                .collect::<Vec<_>>()
        );
        assert!(
            !pour
                .isolated_thermal_islands
                .iter()
                .any(|isl| isl.pad == p_main),
            "G_MAIN on main pour must not be flagged as isolated"
        );
    }

    #[test]
    fn grazing_spoke_tip_without_full_bridge_is_reported_as_starved_thermal() {
        // Place a square SMD pad with 3 spokes blocked by copper-pour keepouts and the 4th (+X)
        // spoke terminated right past the thermal gap so only a sub-min_thickness grazing sliver
        // touches `main_pour`. The shifted centerline-tip check must reject that grazing touch and
        // report the pad in `starved_thermals`.
        let mut b = Board::builder(
            "grazing-spoke-tip",
            Rect::new(Point::mm(0.0, 0.0), Point::mm(20.0, 20.0)),
        )
        .layers(1)
        .rules(DesignRules::default());
        let gnd = b.add_net("GND");
        let _p_main = b.add_pad(
            "G_MAIN",
            Point::mm(4.0, 10.0),
            PadShape::Rect {
                width: Nm::from_mm(1.5),
                height: Nm::from_mm(1.5),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        let p_starved = b.add_pad(
            "G_STARVED",
            Point::mm(10.0, 10.0),
            PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        let mut board = b.build();
        // Block -X, +Y, -Y; on +X, put a keepout covering ONLY the north half from x=11.18..13.0, y=9.99..12.0
        // (with thermal_bridge_width = min_thickness = 250um so shift = 0 and tip is at (11.221, 10.0)).
        // Then the south half of the +X spoke (y=9.875..9.99) intersects the intact south pour (`!in_pour.is_empty() == true`)
        // while the tip (11.221, 10.0) is inside the keepout (`tip_in_pour == false`), killing `1029:52 && -> ||`!
        for (name, min, max) in [
            ("block_west", Point::mm(8.0, 8.0), Point::mm(9.3, 12.0)),
            ("block_north", Point::mm(8.0, 10.7), Point::mm(10.8, 12.0)),
            ("block_south", Point::mm(8.0, 8.0), Point::mm(10.8, 9.3)),
            (
                "block_east_tip_only",
                Point::mm(11.18, 9.99),
                Point::mm(13.0, 12.0),
            ),
        ] {
            board.keepouts.push(pcb_core::Keepout {
                name: name.into(),
                rect: Rect::new(min, max),
                polygon: None,
                layers: LayerSet::Single(LayerId::TOP),
                restrictions: pcb_core::KeepoutRestrictions {
                    tracks: false,
                    vias: false,
                    copper_pours: true,
                },
            });
        }
        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_um(250),
        );
        zone.min_thickness = Nm::from_um(250);
        zone.thermal_gap = Nm::from_um(500);
        zone.thermal_bridge_width = Nm::from_um(250);
        zone.min_resolved_spokes = Some(2);
        board.zones.push(zone);
        let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
        let st = pour
            .starved_thermals
            .iter()
            .find(|s| s.pad == p_starved && s.layer == LayerId::TOP)
            .expect("G_STARVED must be reported in starved_thermals");
        assert_eq!(
            st.resolved_spokes, 0,
            "expected 0 resolved spokes for grazing tip, got {}",
            st.resolved_spokes
        );
    }

    #[test]
    fn pad_spoke_tip_radii_exact_asymmetric_values() {
        let mut b = Board::builder("tip_radii", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let gnd = b.add_net("GND");
        b.add_pad(
            "P1",
            Point::mm(5.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(0.8),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        let board = b.build();
        let radii = pad_spoke_tip_radii(&board.pads[0], Nm::from_um(200), Nm::from_um(300));
        let gap_circ = crate::geom::circumscribed_radius(200_000, crate::geom::CIRCLE_SIDES) as f64;
        let expected_overlap = 150_000.0 * 0.95; // 142_500.0
        assert!((radii[0] - (600_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
        assert!((radii[1] - (600_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
        assert!((radii[2] - (400_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
        assert!((radii[3] - (400_000.0 + gap_circ + expected_overlap)).abs() < 1e-6);
    }

    #[test]
    fn push_foreign_pad_teardrop_halos_exact_geometry_and_filters() {
        let mut b = Board::builder("td_halos", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
        let sig = b.add_net("SIG");
        let other = b.add_net("OTHER");
        b.add_smd_circle_pad(
            "C1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0), // max_r = 500_000
            LayerId::TOP,
            Some(sig),
        );
        b.add_smd_rect_pad(
            "R1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.6), // max_r = 500_000, shoulder_scale = 1.15 -> 575_000
            LayerId::TOP,
            Some(sig),
        );
        let board = b.build();

        // Diagonal track touching at `end` (not `start`) so `tr.end` branch & dy/dist are exercised,
        // plus distractors on wrong layer, wrong net, and non-touching.
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::BOTTOM, // wrong layer
                start: Point::mm(10.0, 10.0),
                end: Point::mm(13.0, 14.0),
                width: Nm::from_um(200),
            },
            Track {
                net: other, // wrong net
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(13.0, 14.0),
                width: Nm::from_um(200),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 2.0), // non-touching
                end: Point::mm(4.0, 2.0),
                width: Nm::from_um(200),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(13.0, 14.0), // far
                end: Point::mm(10.0, 10.0),   // near (touches pad at `end`!)
                width: Nm::from_um(200),      // half_w = 100_000
            },
        ];

        let mut circle_shapes = Vec::new();
        push_foreign_pad_teardrop_halos(
            &board.pads[0],
            sig,
            LayerId::TOP,
            &tracks,
            0,
            &mut circle_shapes,
        )
        .expect("circle td");
        assert_eq!(
            circle_shapes.len(),
            1,
            "only matching touching track emits halo"
        );
        let cbb = IntBbox::from_shapes(&circle_shapes[0]).expect("cbb");
        // dx = 3mm, dy = 4mm, dist = 5mm -> ux = 0.6, uy = 0.8, px = -0.8, py = 0.6.
        // reach = 500_000 * 0.5 + 500_000 = 750_000 -> tx = 10_000_000 + 450_000 = 10_450_000,
        // ty = 10_000_000 + 600_000 = 10_600_000.
        // Tip corners: (tx ± px*100_000, ty ± py*100_000) -> max_y = 10_660_000, max_x = 10_530_000.
        // Circle shoulder_r = 500_000 -> base corners: (10_000_000 ± 400_000, 10_000_000 ∓ 300_000) -> min_x = 9_600_000, min_y = 9_700_000.
        assert!(
            (cbb.max_y - 10_660_000).abs() <= 2_000,
            "circle max_y={}",
            cbb.max_y
        );
        assert!(
            (cbb.max_x - 10_530_000).abs() <= 2_000,
            "circle max_x={}",
            cbb.max_x
        );
        assert!(
            (cbb.min_x - 9_600_000).abs() <= 2_000,
            "circle min_x={}",
            cbb.min_x
        );
        assert!(
            (cbb.min_y - 9_700_000).abs() <= 2_000,
            "circle min_y={}",
            cbb.min_y
        );

        let mut rect_shapes = Vec::new();
        push_foreign_pad_teardrop_halos(
            &board.pads[1],
            sig,
            LayerId::TOP,
            &tracks,
            0,
            &mut rect_shapes,
        )
        .expect("rect td");
        assert_eq!(rect_shapes.len(), 1);
        let rbb = IntBbox::from_shapes(&rect_shapes[0]).expect("rbb");
        // Rect shoulder_r = 500_000 * 1.15 = 575_000 -> base min_x = 10_000_000 - 460_000 = 9_540_000!
        assert!(
            rbb.min_x < cbb.min_x - 40_000,
            "rect teardrop shoulder must be wider than circle: rect={} vs circle={}",
            rbb.min_x,
            cbb.min_x
        );
    }

    #[test]
    fn thermal_spoke_plus_y_only_shifted_tip_and_higher_priority_same_net() {
        // 1. Pad with ONLY +Y spoke open, plus a centerline-blocked wide spoke (shift > 0) on +Y:
        //    kills match arm 2 deletion, `+` -> `-`/`*` on FRAC_PI_2, and shift arithmetic.
        let mut b = Board::builder("plus_y_shift", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let p_y = b.add_pad(
            "P_Y",
            Point::mm(10.0, 10.0),
            PadShape::Rect {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(1.0),
            },
            0,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        let mut board = b.build();
        // Block -X, +X, and -Y completely; leave ONLY a narrow strip at x=[9.65..9.95] on +Y open
        // so centerline `c` (x=10.0) and `p2` (x=10.2) are blocked while `p1` (x=9.8, shift=200um)
        // is inside pour! (Kills `shift * 0.5` -> `+ 0.5` and `perp_x * shift` -> `perp_x + shift`.)
        for (name, min, max) in [
            ("block_west", Point::mm(8.0, 8.0), Point::mm(9.4, 12.0)),
            ("block_east", Point::mm(10.6, 8.0), Point::mm(12.0, 12.0)),
            ("block_south", Point::mm(8.0, 8.0), Point::mm(12.0, 9.4)),
            (
                "block_north_right",
                Point::mm(9.95, 10.75),
                Point::mm(11.0, 11.5),
            ),
            (
                "block_north_far_left",
                Point::mm(9.0, 10.75),
                Point::mm(9.65, 11.5),
            ),
        ] {
            board.keepouts.push(pcb_core::Keepout {
                name: name.into(),
                rect: Rect::new(min, max),
                polygon: None,
                layers: LayerSet::Single(LayerId::TOP),
                restrictions: pcb_core::KeepoutRestrictions {
                    tracks: false,
                    vias: false,
                    copper_pours: true,
                },
            });
        }
        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 19.0, 19.0),
            Nm::from_um(200),
        );
        zone.min_thickness = Nm::from_um(200);
        zone.thermal_gap = Nm::from_um(200);
        zone.thermal_bridge_width = Nm::from_um(600); // shift = (600 - 200) * 0.5 = 200um
        zone.min_resolved_spokes = Some(2);
        board.zones.push(zone);

        let pour = fill_zones(&board, &[], &[]).expect("fill plus_y");
        let st = pour
            .starved_thermals
            .iter()
            .find(|s| s.pad == p_y)
            .expect("P_Y should be starved (1 of 2 spokes)");
        assert_eq!(
            st.resolved_spokes, 1,
            "+Y spoke must resolve via shifted tip even with centerline notched"
        );

        // 2. Higher-priority overlapping zones:
        //    - Higher-priority FOREIGN zone overlapping P_Y must NOT suppress starved thermal.
        //    - Higher-priority SAME-NET zone NOT overlapping P_Y must NOT suppress starved thermal.
        //    - Higher-priority SAME-NET zone overlapping P_Y MUST suppress starved thermal from lower zone.
        let mut board_hi_foreign = board.clone();
        let mut z_vcc_hi = ZoneOutline::new(
            vcc,
            LayerId::TOP,
            rect_poly(9.0, 9.0, 11.0, 11.0),
            Nm::from_um(200),
        );
        z_vcc_hi.priority = 5;
        board_hi_foreign.zones.push(z_vcc_hi);
        // Add a non-overlapping higher-priority GND zone far away at [1.5..4.0, 1.5..4.0].
        let mut z_gnd_far = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.5, 1.5, 4.0, 4.0),
            Nm::from_um(200),
        );
        z_gnd_far.priority = 4;
        board_hi_foreign.zones.push(z_gnd_far);
        let pour_hi_f = fill_zones(&board_hi_foreign, &[], &[]).expect("hi foreign");
        assert!(
            pour_hi_f.starved_thermals.iter().any(|s| s.pad == p_y),
            "foreign overlapping or non-overlapping same-net higher-priority zone must not suppress starved thermal"
        );
    }

    #[test]
    fn collect_isolated_thermal_islands_filters_and_non_isolated_spoke_threshold() {
        // Board with SMD pad (index 0) and THT pad G_ISO (index 1) enclosed by a signal ring,
        // plus a second THT pad G_MAIN outside.
        let mut b = Board::builder("iso_filters", Rect::from_mm(0.0, 0.0, 24.0, 20.0)).layers(2);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        // Pad 0: SMD pad (non-THT) on GND -> forces `find(|p| p.id == sole_pad_id)` past index 0!
        b.add_smd_circle_pad(
            "G_SMD",
            Point::mm(3.0, 3.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        // Pad 1: THT pad inside isolated ring on TOP.
        let p_iso = b.add_tht_pad(
            "G_ISO",
            Point::mm(13.0, 10.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(gnd),
        );
        // Pad 2: THT pad on GND in main pour.
        b.add_tht_pad(
            "G_MAIN",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(gnd),
        );
        // Pad 3: Foreign SMD pad inside the ring (must NOT trigger `has_other_pad`).
        b.add_smd_circle_pad(
            "S_IN",
            Point::mm(15.0, 10.0),
            Nm::from_um(400),
            LayerId::TOP,
            Some(sig),
        );
        // Pad 4: Same-net SMD pad on BOTTOM inside the ring's XY bbox (must NOT trigger `has_other_pad` on TOP).
        b.add_smd_circle_pad(
            "G_BOT_ONLY",
            Point::mm(11.5, 11.5),
            Nm::from_um(400),
            LayerId::BOTTOM,
            Some(gnd),
        );

        let mut board = b.build();
        let mut z_top = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 23.0, 19.0),
            Nm::from_um(200),
        );
        z_top.min_thickness = Nm::from_um(200);
        z_top.thermal_gap = Nm::from_um(200);
        z_top.thermal_bridge_width = Nm::from_um(250);
        z_top.min_resolved_spokes = Some(2);
        let z_bot = ZoneOutline::new(
            gnd,
            LayerId::BOTTOM,
            rect_poly(1.0, 1.0, 23.0, 19.0),
            Nm::from_um(200),
        );
        board.zones.push(z_top);
        board.zones.push(z_bot);

        let ring_tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 7.0),
                end: Point::mm(16.0, 7.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(16.0, 7.0),
                end: Point::mm(16.0, 13.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(16.0, 13.0),
                end: Point::mm(10.0, 13.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 13.0),
                end: Point::mm(10.0, 7.0),
                width: Nm::from_um(300),
            },
            // Distractor tracks: same-net on BOTTOM inside ring, same-net on TOP outside ring.
            Track {
                net: gnd,
                layer: LayerId::BOTTOM,
                start: Point::mm(11.0, 8.5),
                end: Point::mm(15.0, 8.5),
                width: Nm::from_um(250),
            },
            Track {
                net: gnd,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 16.0),
                end: Point::mm(6.0, 16.0),
                width: Nm::from_um(250),
            },
        ];
        // Distractor vias: foreign via inside ring, non-spanning blind via inside ring, distant same-net via.
        let distractor_vias = vec![
            Via::standard(
                sig,
                Point::mm(11.2, 8.2),
                Nm::from_um(500),
                Nm::from_um(250),
                LayerId::TOP,
                LayerId::BOTTOM,
            ),
            Via::standard(
                gnd,
                Point::mm(14.8, 8.2),
                Nm::from_um(500),
                Nm::from_um(250),
                LayerId::BOTTOM,
                LayerId::BOTTOM,
            ),
            Via::standard(
                gnd,
                Point::mm(3.0, 15.0),
                Nm::from_um(500),
                Nm::from_um(250),
                LayerId::TOP,
                LayerId::BOTTOM,
            ),
        ];

        // With only distractors, G_ISO's island MUST still be reported as isolated.
        let pour = fill_zones(&board, &ring_tracks, &distractor_vias).expect("fill distractors");
        assert!(
            pour.isolated_thermal_islands
                .iter()
                .any(|i| i.pad == p_iso && i.layer == LayerId::TOP),
            "distractors must not suppress isolated thermal island for G_ISO"
        );

        // Adding a same-net TOP track touching the island suppresses it.
        let mut tracks_with_tie = ring_tracks.clone();
        tracks_with_tie.push(Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(11.5, 9.0),
            end: Point::mm(12.0, 9.0),
            width: Nm::from_um(250),
        });
        let pour_tr = fill_zones(&board, &tracks_with_tie, &distractor_vias).expect("fill tr");
        assert!(
            pour_tr.isolated_thermal_islands.is_empty(),
            "same-net TOP track touching island must suppress isolated thermal island"
        );

        // With thermal_gap = 5 nm (<= CONTACT_EPS_NM, so `pad_touches_zone_poly(sole_pad)` is true!)
        // AND an unflashed same-net THT pad on BOTTOM-only inside the TOP island (whose barrel touches
        // main_pour), `p.id == sole_pad_id || p.net != Some(net_id) || !p.layers.contains(layer)`
        // must STILL return false for both (kills `1310:36` and `1310:61` `|| -> &&`)!
        let mut board_zero_gap = board.clone();
        board_zero_gap.zones[0].thermal_gap = Nm(5);
        // Use an axis-aligned Rect pad for G_ISO so `circumscribed_pad_halo(pad, 5)` is exact (+5nm <= CONTACT_EPS_NM)
        // and `pad_touches_zone_poly(G_ISO)` returns true (forcing `p.id == sole_pad_id` to skip it, killing `1310:36`!).
        board_zero_gap.pads[1].shape = PadShape::Rect {
            width: Nm::from_mm(1.6),
            height: Nm::from_mm(1.6),
        };
        board_zero_gap.pads.push(Pad {
            id: pcb_core::PadId(101),
            name: "G_UNFLASHED_THT".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(11.5, 9.0),
            copper_offset: Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_um(400),
            },
            rotation_mdeg: 0,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_um(300))),
            layers: LayerSet::Single(LayerId::BOTTOM), // NOT flashed on TOP!
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        let pour_zg =
            fill_zones(&board_zero_gap, &ring_tracks, &distractor_vias).expect("fill zero gap");
        assert!(
            pour_zg
                .isolated_thermal_islands
                .iter()
                .any(|i| i.pad == p_iso && i.layer == LayerId::TOP),
            "sole_pad (thermal_gap=0) and unflashed BOTTOM-only THT pad must not trigger has_other_pad"
        );
        let mut board_with_pad = board.clone();
        board_with_pad.pads.push(Pad {
            id: pcb_core::PadId(99),
            name: "G_IN".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(11.5, 9.0),
            copper_offset: Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_um(400),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        let pour_pad =
            fill_zones(&board_with_pad, &ring_tracks, &distractor_vias).expect("fill pad");
        assert!(
            pour_pad.isolated_thermal_islands.is_empty(),
            "second same-net solid pad on TOP touching island must suppress isolated thermal island"
        );

        // Concave (L-shaped) isolated island with a copper-pour keepout cutting out its NW corner
        // [10.0..12.2, 10.8..13.0]: a same-net via, track, and solid pad placed INSIDE `poly_bb`
        // at (11.0, 12.0) (in the cut-out corner, NOT touching the island polygon) must NOT
        // suppress the isolated thermal island (kills `intersects && touches` -> `||` for via/track/pad!).
        let mut board_l = board.clone();
        board_l.keepouts.push(pcb_core::Keepout {
            name: "cut_nw_corner".into(),
            rect: Rect::from_mm(10.0, 10.8, 12.2, 13.0),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
        board_l.pads.push(Pad {
            id: pcb_core::PadId(100),
            name: "G_CORNER_OUT".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(11.0, 12.0),
            copper_offset: Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_um(300),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        let mut l_tracks = ring_tracks.clone();
        l_tracks.push(Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::mm(10.8, 12.0),
            end: Point::mm(11.2, 12.0),
            width: Nm::from_um(200),
        });
        let mut l_vias = distractor_vias.clone();
        l_vias.push(Via::standard(
            gnd,
            Point::mm(11.0, 12.2),
            Nm::from_um(400),
            Nm::from_um(200),
            LayerId::TOP,
            LayerId::BOTTOM,
        ));
        let pour_l = fill_zones(&board_l, &l_tracks, &l_vias).expect("fill concave L");
        assert!(
            pour_l
                .isolated_thermal_islands
                .iter()
                .any(|i| i.pad == p_iso && i.layer == LayerId::TOP),
            "same-net via/track/pad inside poly_bb cutout but not touching polygon must not suppress isolated island"
        );

        // When a Rect THT pad has 2 spokes (-X, +Y) into non-isolated main pour (= required_spokes)
        // AND 1 spoke (+X) into a small isolated pocket (and -Y blocked), `non_isolated_spokes == required_spokes`
        // must NOT emit an isolated thermal island (kills `count += 1` and `<` -> `<=`).
        let mut b_part =
            Board::builder("iso_partial", Rect::from_mm(0.0, 0.0, 24.0, 20.0)).layers(2);
        let g_p = b_part.add_net("GND");
        let s_p = b_part.add_net("SIG");
        b_part.add_pad(
            "G_RECT_THT",
            Point::mm(10.0, 10.0),
            PadShape::Rect {
                width: Nm::from_mm(1.6),
                height: Nm::from_mm(1.6),
            },
            0,
            LayerSet::All,
            Some(g_p),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        );
        b_part.add_tht_pad(
            "G_MAIN2",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(g_p),
        );
        let mut board_part = b_part.build();
        // Block -Y spoke with a copper pour keepout.
        board_part.keepouts.push(pcb_core::Keepout {
            name: "block_south".into(),
            rect: Rect::from_mm(8.5, 7.5, 11.5, 9.1),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
        let mut zp_top = ZoneOutline::new(
            g_p,
            LayerId::TOP,
            rect_poly(1.0, 1.0, 23.0, 19.0),
            Nm::from_um(200),
        );
        zp_top.min_thickness = Nm::from_um(200);
        zp_top.thermal_gap = Nm::from_um(200);
        zp_top.thermal_bridge_width = Nm::from_um(250);
        zp_top.min_resolved_spokes = Some(2);
        board_part.zones.push(zp_top);
        board_part.zones.push(ZoneOutline::new(
            g_p,
            LayerId::BOTTOM,
            rect_poly(1.0, 1.0, 23.0, 19.0),
            Nm::from_um(200),
        ));
        // C-shaped signal fence enclosing a pocket to the +X of G_RECT_THT (x=[11.0..15.0], y=[9.0..11.0]):
        // Its top/bottom rails pass right at the pad's NE/SE thermal gap corners (10.9, 10.9) and (10.9, 9.1),
        // completely isolating the +X pocket while +X spoke connects into it and -X/+Y connect to main pour!
        let partial_fence = vec![
            Track {
                net: s_p,
                layer: LayerId::TOP,
                start: Point::mm(10.85, 10.95),
                end: Point::mm(15.0, 10.95),
                width: Nm::from_um(250),
            },
            Track {
                net: s_p,
                layer: LayerId::TOP,
                start: Point::mm(15.0, 10.95),
                end: Point::mm(15.0, 9.05),
                width: Nm::from_um(250),
            },
            Track {
                net: s_p,
                layer: LayerId::TOP,
                start: Point::mm(15.0, 9.05),
                end: Point::mm(10.85, 9.05),
                width: Nm::from_um(250),
            },
        ];
        let pour_partial = fill_zones(&board_part, &partial_fence, &[]).expect("fill partial");
        assert!(
            pour_partial.isolated_thermal_islands.is_empty(),
            "pad with non_isolated_spokes == required_spokes (2) must not emit isolated island"
        );
        // Raising `min_resolved_spokes` to 3 on the exact same geometry proves the +X pocket IS
        // an isolated pre-union shape with `non_isolated_spokes == 2 < 3` (kills `count += 1` & `<` -> `<=`).
        board_part.zones[0].min_resolved_spokes = Some(3);
        let pour_partial_3 = fill_zones(&board_part, &partial_fence, &[]).expect("fill partial 3");
        assert_eq!(
            pour_partial_3.isolated_thermal_islands.len(),
            1,
            "with required_spokes=3, non_isolated_spokes=2 must emit the isolated +X pocket"
        );
    }
}
