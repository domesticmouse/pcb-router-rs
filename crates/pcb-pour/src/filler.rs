//! Core zone-filling algorithm implementing ADR-0006.

use std::cmp::Reverse;
use std::mem::size_of;
use std::sync::Arc;

use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShape, IntShapes};
use pcb_core::{
    Board, FilledPolygon, FilledZone, IslandRemoval, Layer, LayerId, NetId, Nm, Pad, PadConnection,
    Point, Polygon, Track, Via, ZoneOutline,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::connectivity::{CandidateZone, extract_and_prune_dead_copper};
use crate::geom::{
    IntBbox, board_substrate_inset, board_substrate_inset_by, ceil_half_i64, circumscribed_circle,
    circumscribed_pad_halo, circumscribed_track_halo, circumscribed_via_halo, difference_shapes,
    difference_with_contours, int_shapes_to_filled_polygons, intersect_shapes,
    morphological_opening, offset_shapes_outward_conservative, polygon_to_ccw_contour,
    rect_to_ccw_contour, thermal_spokes_for_pad, union_contours, union_shapes,
    validate_board_coordinates,
};
use crate::legality::{LEGAL_SAFETY_EPS_NM, NetClearanceLookup, StaticLegalityIndex};
use crate::{DeadCopperIsland, PourError, PourResult, par_try_map};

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

    let net_clearances = NetClearanceLookup::new(board);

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
        cand_bytes + zone_bytes + dead_bytes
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
        }
    }
}

struct FillGroup<'a> {
    priority: u32,
    first_zone_index: usize,
    net: NetId,
    clearance: Nm,
    pad_connection: PadConnection,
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
    net_clearances: &'a NetClearanceLookup,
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
                pad_connection: z.pad_connection,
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
        for via in vias {
            if !via.spans_layer(layer) || via.net == group.net {
                continue;
            }
            let req = net_clearances
                .effective_clearance(Some(group.net), Some(via.net))
                .max(group.clearance);
            obstacle_contours.push(circumscribed_via_halo(via, req.0));
        }

        // Pads (flashed pads, unflashed THT drill barrels, and NPTH drill barrels).
        for pad in &board.pads {
            let flashed = pad.layers.contains(layer);
            if pad.net == Some(group.net) {
                let effective_conn = resolve_pad_connection(pad, group.pad_connection);
                if !flashed {
                    // Unflashed same-net THT barrel: clear only if PadConnection::None,
                    // otherwise solid-flood over the plated barrel (ADR-0007).
                    if let Some(drill) = pad.drill
                        && effective_conn == PadConnection::None
                    {
                        let req = net_clearances
                            .effective_clearance(Some(group.net), Some(group.net))
                            .max(group.clearance);
                        let r = (drill.0 + 1) / 2 + req.0;
                        obstacle_contours.push(circumscribed_circle(pad.position, r));
                    }
                    continue;
                }
                match effective_conn {
                    PadConnection::Solid => {
                        // Solid flood directly over same-net pad.
                    }
                    PadConnection::None => {
                        let req = net_clearances
                            .effective_clearance(Some(group.net), Some(group.net))
                            .max(group.clearance);
                        obstacle_contours.push(circumscribed_pad_halo(pad, req.0));
                        if let Some(drill) = pad.drill {
                            let r = (drill.0 + 1) / 2 + req.0;
                            obstacle_contours.push(circumscribed_circle(pad.position, r));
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
                let req = net_clearances
                    .effective_clearance(Some(group.net), pad.net)
                    .max(group.clearance);
                if flashed {
                    obstacle_contours.push(circumscribed_pad_halo(pad, req.0));
                }
                if let Some(drill) = pad.drill {
                    let r = (drill.0 + 1) / 2 + req.0;
                    obstacle_contours.push(circumscribed_circle(pad.position, r));
                }
            }
        }

        if !obstacle_contours.is_empty() {
            legal_region = difference_with_contours(&legal_region, &obstacle_contours);
            if legal_region.is_empty() {
                continue;
            }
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
            for pad in &thermal_pads {
                thermal_voids.push(circumscribed_pad_halo(pad, group.thermal_gap.0));
                if let Some(drill) = pad.drill {
                    let r = ceil_half_i64(drill.0).saturating_add(group.thermal_gap.0.max(0));
                    thermal_voids.push(circumscribed_circle(pad.position, r));
                }
            }
            difference_with_contours(&legal_region, &thermal_voids)
        };

        // Run morphological opening for `min_thickness` BEFORE unioning thermal spokes (ADR-0006).
        main_pour = morphological_opening(&main_pour, group.min_thickness)?;
        if main_pour.is_empty() {
            continue;
        }

        // Union 4 pad-axis Thermal Relief spokes (floored by `min_thickness`), clipped to
        // `legal_region` so spokes can never violate clearances, keepouts, or board edge,
        // and retaining only spokes that actually bridge into `main_pour`.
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
                    for spoke in raw_spokes {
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
                        for piece in clipped {
                            let Some(piece_bb) = IntBbox::from_shape(&piece) else {
                                continue;
                            };
                            let single: IntShapes<i64> = vec![piece];
                            let core = pad_core.get_or_insert_with(|| {
                                if let Some(drill) = pad.drill {
                                    union_contours(&[
                                        circumscribed_pad_halo(pad, 0),
                                        circumscribed_circle(pad.position, ceil_half_i64(drill.0)),
                                    ])
                                } else {
                                    vec![vec![circumscribed_pad_halo(pad, 0)]]
                                }
                            });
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
                            if !intersect_shapes(&single, &nearby_pour).is_empty() {
                                valid_spoke_shapes.extend(single);
                            }
                        }
                    }
                }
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
            candidates.push(CandidateZone {
                net: group.net,
                layer,
                clearance: Some(group.clearance),
                island_removal: group.island_removal,
                polygons,
            });
        }
    }

    Ok(())
}

/// Resolve a pad's effective connection mode against a zone's default `pad_connection`.
fn resolve_pad_connection(pad: &Pad, zone_default: PadConnection) -> PadConnection {
    match pad.zone_connect.unwrap_or(zone_default) {
        PadConnection::Thermal => PadConnection::Thermal,
        PadConnection::Solid => PadConnection::Solid,
        PadConnection::ThruHoleOnly => {
            if pad.drill.is_some() {
                PadConnection::Thermal
            } else {
                PadConnection::Solid
            }
        }
        PadConnection::None => PadConnection::None,
    }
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
        let lookup = NetClearanceLookup::new(&board);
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
        });
        // Add a same-net pad inside the triangle to verify thermal_gap == 0 solid-floods (no holes).
        board.pads.push(Pad {
            id: PadId(0),
            name: "U1.1".to_string(),
            position: Point::mm(10.0, 6.0),
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(f_cu),
            net: Some(gnd),
            zone_connect: None,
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
            position: center,
            shape: PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(drill),
            layers: LayerSet::Single(b_cu), // not flashed on f_cu
            net: Some(gnd),
            zone_connect: Some(PadConnection::None),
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
            position: center,
            shape: PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(drill),
            layers: LayerSet::Single(f_cu), // flashed on f_cu
            net: Some(gnd),
            zone_connect: Some(PadConnection::None),
        });
        assert_eq!((min_x, max_x), (exp_min_x, exp_max_x));

        // 3. Unflashed foreign THT barrel.
        let (min_x, max_x) = run_single_pad(Pad {
            id: PadId(2),
            name: "J1.3".to_string(),
            position: center,
            shape: PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(drill),
            layers: LayerSet::Single(b_cu), // not flashed on f_cu
            net: Some(sig),
            zone_connect: None,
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
                }
            };

        // (a) Single-layer zone: fill_initial, same-net track -> re_extract_only,
        // unpoured-layer track -> re_extract_only, foreign track on poured layer -> dirty refill.
        {
            let (mut board, gnd, sig) = base_board();
            board.pads.push(Pad {
                id: PadId(0),
                name: "U1.1".into(),
                position: Point::mm(5.0, 10.0),
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(gnd),
                zone_connect: None,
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
                    position: Point::mm(4.0, 10.0),
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::TOP),
                    net: Some(gnd),
                    zone_connect: None,
                },
                Pad {
                    id: PadId(1),
                    name: "P_VCC".into(),
                    position: Point::mm(12.0, 10.0),
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::TOP),
                    net: Some(vcc),
                    zone_connect: None,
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
                    position: Point::mm(4.0, 10.0),
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::TOP),
                    net: Some(gnd),
                    zone_connect: None,
                },
                Pad {
                    id: PadId(1),
                    name: "P2".into(),
                    position: Point::mm(16.0, 10.0),
                    shape: PadShape::Circle {
                        diameter: Nm(1_000_000),
                    },
                    rotation_mdeg: 0,
                    drill: None,
                    layers: LayerSet::Single(LayerId::BOTTOM),
                    net: Some(gnd),
                    zone_connect: None,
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
                    position: Point::mm(5.0, 12.0),
                    shape: PadShape::Circle {
                        diameter: Nm(1_200_000),
                    },
                    rotation_mdeg: 0,
                    drill: Some(Nm(600_000)),
                    layers: LayerSet::All,
                    net: Some(gnd),
                    zone_connect: None,
                },
                Pad {
                    id: PadId(1),
                    name: "J1.2".into(),
                    position: Point::mm(10.0, 12.0),
                    shape: PadShape::Circle {
                        diameter: Nm(1_200_000),
                    },
                    rotation_mdeg: 0,
                    drill: Some(Nm(600_000)),
                    layers: LayerSet::All,
                    net: Some(vcc),
                    zone_connect: None,
                },
                Pad {
                    id: PadId(2),
                    name: "J1.3".into(),
                    position: Point::mm(18.0, 12.0),
                    shape: PadShape::Circle {
                        diameter: Nm(1_200_000),
                    },
                    rotation_mdeg: 0,
                    drill: Some(Nm(600_000)),
                    layers: LayerSet::All,
                    net: Some(v33),
                    zone_connect: None,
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
            position: Point::mm(8.0, 10.0),
            shape: PadShape::Rect {
                width: Nm(2_000_000),
                height: Nm(2_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Thermal),
        });
        board.pads.push(Pad {
            id: PadId(1),
            name: "G2".into(),
            position: Point::mm(17.0, 10.0),
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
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
            position: p1_pos,
            shape: PadShape::Circle {
                diameter: Nm(400_000),
            },
            rotation_mdeg: 0,
            drill: Some(Nm(1_200_000)),
            layers: LayerSet::All,
            net: Some(gnd),
            zone_connect: Some(PadConnection::Thermal),
        });
        board.pads.push(Pad {
            id: PadId(1),
            name: "G2".into(),
            position: Point::mm(16.0, 10.0),
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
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
        });

        let pour = fill_zones(&board, &[], &[]).expect("fill_zones");
        let top_zone = pour
            .zones
            .iter()
            .find(|z| z.net == gnd && z.layer == LayerId::TOP)
            .expect("top GND zone");

        // 1. Thermal air-gap void must clear around the 0.6 mm drill barrel + 0.3 mm gap = 0.9 mm.
        //    Along the 45-degree diagonal at r = 0.75 mm (> pad.shape 0.2 + 0.3 = 0.5 mm, but
        //    < drill_r 0.6 + 0.3 = 0.9 mm), there must be NO copper.
        let diag_pt = Point::nm(
            p1_pos.x.0 + (750_000.0 * std::f64::consts::FRAC_1_SQRT_2) as i64,
            p1_pos.y.0 + (750_000.0 * std::f64::consts::FRAC_1_SQRT_2) as i64,
        );
        assert!(
            !top_zone.polygons.iter().any(|p| p.contains_point(diag_pt)),
            "thermal void must use drill barrel radius, not smaller pad.shape"
        );

        // 2. Spoke reach must bridge across [0.6 mm, 0.9 mm] along +X.
        let spoke_pt = Point::nm(p1_pos.x.0 + 750_000, p1_pos.y.0);
        assert!(
            top_zone.polygons.iter().any(|p| p.contains_point(spoke_pt)),
            "thermal spoke must reach past drill+gap"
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
        });
        board.pads.push(Pad {
            id: PadId(0),
            name: "G1".into(),
            position: Point::mm(3.0, 3.0),
            shape: PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: Some(Nm(500_000)),
            layers: LayerSet::All,
            net: Some(gnd),
            zone_connect: Some(PadConnection::Solid),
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
}
