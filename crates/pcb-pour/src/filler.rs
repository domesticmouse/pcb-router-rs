//! Core zone-filling algorithm implementing ADR-0006.

use std::cmp::Reverse;

use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::{
    Board, IslandRemoval, LayerId, NetId, Nm, Pad, PadConnection, Track, Via, ZoneOutline,
};
use rustc_hash::FxHashMap;

use crate::connectivity::{CandidateZone, extract_and_prune_dead_copper};
use crate::geom::{
    IntBbox, board_substrate_inset, circumscribed_circle, circumscribed_pad_halo,
    circumscribed_track_halo, circumscribed_via_halo, difference_shapes, difference_with_contours,
    int_shapes_to_filled_polygons, intersect_shapes, morphological_opening,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, rect_to_ccw_contour,
    thermal_spokes_for_pad, union_contours, union_shapes_and_contours, validate_board_coordinates,
};
use crate::{PourError, PourResult};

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
        board, tracks, vias, candidates,
    ))
}

/// Fill all declared **Zone Outlines** (`board.zones`) into candidate **Filled Copper Zones**
/// with `(Reverse(priority), zone_index)` precedence, board-edge/cutout insets, **Keepouts**,
/// obstacle halos, morphological opening, and **Thermal Relief** spokes, *without* running
/// **Dead Copper** pruning.
///
/// Used by pre-route **Plane Fanout** and **Split Plane** `PlaneTrunk` construction (ADR-0009),
/// where inner planes have not yet received outer-layer fanout vias.
pub(crate) fn fill_candidate_zones(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
) -> Result<Vec<CandidateZone>, PourError> {
    if board.zones.is_empty() {
        return Ok(Vec::new());
    }

    // 1. Validate zone outlines and layers upfront.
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

    // 4. Fill each copper layer independently in board stackup order.
    let mut candidates: Vec<CandidateZone> = Vec::new();
    for layer in &board.layers {
        let layer_zones: Vec<(usize, &ZoneOutline)> = board
            .zones
            .iter()
            .enumerate()
            .filter(|(_, z)| z.layer == layer.id)
            .collect();
        if layer_zones.is_empty() {
            continue;
        }
        fill_layer_zones(&ctx, layer.id, &layer_zones, &mut candidates)?;
    }

    Ok(candidates)
}

/// Fast net-clearance resolver matching `pcb-drc::spatial::NetIndex`.
struct NetClearanceLookup {
    default_clearance: Nm,
    per_net: FxHashMap<NetId, Nm>,
}

impl NetClearanceLookup {
    fn new(board: &Board) -> Self {
        let base = board.rules.effective_min_clearance();
        let default_clearance = board.rules.clearance.max(base);
        let mut per_net = FxHashMap::with_capacity_and_hasher(board.nets.len(), Default::default());
        for net in &board.nets {
            per_net
                .entry(net.id)
                .or_insert_with(|| net.clearance.unwrap_or(board.rules.clearance).max(base));
        }
        Self {
            default_clearance,
            per_net,
        }
    }

    #[inline]
    fn clearance(&self, net: Option<NetId>) -> Nm {
        net.and_then(|n| self.per_net.get(&n).copied())
            .unwrap_or(self.default_clearance)
    }

    #[inline]
    fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        self.clearance(a).max(self.clearance(b))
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

        // Cut thermal-relief air-gap voids for same-net Thermal pads.
        let mut main_pour = if thermal_pads.is_empty() {
            legal_region.clone()
        } else {
            let thermal_voids: Vec<IntContour<i64>> = thermal_pads
                .iter()
                .map(|pad| circumscribed_pad_halo(pad, group.thermal_gap.0))
                .collect();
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

            let mut valid_spoke_contours: Vec<IntContour<i64>> = Vec::new();
            if !pad_box_contours.is_empty() {
                let pad_window = union_contours(&pad_box_contours);
                let local_legal = intersect_shapes(&legal_region, &pad_window);
                let local_pour = intersect_shapes(&main_pour, &pad_window);

                if !local_legal.is_empty() && !local_pour.is_empty() {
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
                                    vec![vec![circumscribed_pad_halo(pad, 0)]]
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
                                if !intersect_shapes(&single, &nearby_pour).is_empty()
                                    && let Some(outer) =
                                        single.into_iter().next().and_then(|s| s.into_iter().next())
                                {
                                    valid_spoke_contours.push(outer);
                                }
                            }
                        }
                    }
                }
            }
            if valid_spoke_contours.is_empty() {
                main_pour
            } else {
                union_shapes_and_contours(&main_pour, &valid_spoke_contours)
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
}
