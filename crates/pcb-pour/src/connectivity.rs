//! Multi-layer electrical connectivity analysis and **Dead Copper** island extraction/pruning.
//!
//! Delegates single-net **Electrical Contact** graph construction to
//! [`pcb_core::connectivity::build_net_connectivity`] so islands classified as live by
//! `pcb-pour` are guaranteed connected in `pcb-drc`, and islands classified as **Dead Copper**
//! are exposed in [`PourResult::dead_copper`] (both pruned and retained per
//! `ZoneOutline::island_removal`).

use pcb_core::connectivity::build_net_connectivity;
pub(crate) use pcb_core::connectivity::{
    CONTACT_EPS_NM, pad_connectivity_bbox, pad_touches_zone_poly, via_connectivity_bbox,
    via_touches_zone_poly,
};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, FilledPolygon, FilledZone, FilledZoneKind, IslandRemoval, LayerId, NetId, Nm, Pad,
    Track, Via,
};

use crate::{
    DeadCopperIsland, IsolatedThermalIsland, PourResult, StarvedThermalPad, par_filter_map, par_map,
};

/// A candidate filled zone group before dead-copper pruning.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct CandidateZone {
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) clearance: Option<Nm>,
    pub(crate) island_removal: IslandRemoval,
    pub(crate) polygons: Vec<FilledPolygon>,
    pub(crate) starved_thermals: Vec<StarvedThermalPad>,
    pub(crate) isolated_thermal_islands: Vec<IsolatedThermalIsland>,
}

/// Partition `candidates_by_layer` into live **Filled Copper Zones** and **Dead Copper** islands
/// (applying each candidate zone's `island_removal` policy while exposing both pruned
/// and retained dead islands in [`PourResult::dead_copper`]).
///
/// When executing inside a multi-threaded caller Rayon pool, builds [`IndexedFilledPolygon`]s
/// and runs per-net connectivity analysis in parallel while collecting results in deterministic
/// candidate/polygon and first-seen `zone_nets` order.
pub(crate) fn extract_and_prune_dead_copper<S: AsRef<[CandidateZone]>>(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
    candidates_by_layer: &[S],
) -> PourResult {
    let candidates: Vec<&CandidateZone> = candidates_by_layer
        .iter()
        .flat_map(|layer_cands| layer_cands.as_ref().iter())
        .collect();
    if candidates.is_empty() {
        return PourResult::default();
    }

    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();

    // Flat index of every candidate polygon across all candidate zones.
    struct FlatPoly<'a> {
        cand_idx: usize,
        poly_idx: usize,
        net: NetId,
        layer: LayerId,
        island_removal: IslandRemoval,
        indexed: IndexedFilledPolygon<'a>,
    }

    let mut poly_tasks: Vec<(usize, usize, &CandidateZone, &FilledPolygon)> = Vec::new();
    for (ci, &cand) in candidates.iter().enumerate() {
        for (pi, poly) in cand.polygons.iter().enumerate() {
            if poly.is_valid() {
                poly_tasks.push((ci, pi, cand, poly));
            }
        }
    }

    fn build_flat_poly<'a>(
        &(ci, pi, cand, poly): &(usize, usize, &'a CandidateZone, &'a FilledPolygon),
    ) -> Option<FlatPoly<'a>> {
        let indexed = IndexedFilledPolygon::new(poly);
        indexed.bbox()?;
        Some(FlatPoly {
            cand_idx: ci,
            poly_idx: pi,
            net: cand.net,
            layer: cand.layer,
            island_removal: cand.island_removal,
            indexed,
        })
    }

    let flat_polys: Vec<FlatPoly<'_>> = par_filter_map(&poly_tasks, build_flat_poly);

    // Track per-candidate-polygon disposition: `keep[cand_idx][poly_idx]`.
    let mut keep: Vec<Vec<bool>> = candidates
        .iter()
        .map(|c| vec![true; c.polygons.len()])
        .collect();

    // Collect distinct nets present in candidate zones in deterministic first-seen order.
    let mut zone_nets: Vec<NetId> = Vec::new();
    for &cand in &candidates {
        if !zone_nets.contains(&cand.net) {
            zone_nets.push(cand.net);
        }
    }

    let analyze_net = |&net_id: &NetId| -> Vec<(usize, usize, DeadCopperIsland)> {
        let pads: Vec<&Pad> = board
            .pads
            .iter()
            .filter(|p| p.net == Some(net_id))
            .collect();

        // Consistent with ADR-0007 / pcb-drc: 0-pad nets have no pad-based connectivity
        // requirement and are not flagged as Dead Copper.
        if pads.is_empty() {
            return Vec::new();
        }

        let net_tracks: Vec<&Track> = tracks.iter().filter(|t| t.net == net_id).collect();
        let net_vias: Vec<&Via> = vias.iter().filter(|v| v.net == net_id).collect();
        let net_polys: Vec<usize> = flat_polys
            .iter()
            .enumerate()
            .filter(|(_, fp)| fp.net == net_id)
            .map(|(i, _)| i)
            .collect();

        if net_polys.is_empty() {
            return Vec::new();
        }

        let poly_entries: Vec<(LayerId, Option<&IndexedFilledPolygon<'_>>)> = net_polys
            .iter()
            .map(|&flat_i| {
                let fp = &flat_polys[flat_i];
                (fp.layer, Some(&fp.indexed))
            })
            .collect();

        let mut graph =
            build_net_connectivity(&pads, &net_tracks, &net_vias, &poly_entries, &layer_ids);

        // Mark roots reachable from at least one same-net pad.
        let mut root_has_pad = vec![false; graph.total_nodes];
        for pi in 0..pads.len() {
            let r = graph.uf.find(pi);
            root_has_pad[r] = true;
        }

        // Extract every dead copper island and decide pruning per `island_removal`.
        let mut net_dead = Vec::new();
        for (local_i, &flat_i) in net_polys.iter().enumerate() {
            let root = graph.uf.find(graph.zone_offset + local_i);
            if root_has_pad[root] {
                continue;
            }
            let fp = &flat_polys[flat_i];
            let area_nm2 = fp.indexed.filled_polygon().area_nm2();
            let pruned = match fp.island_removal {
                IslandRemoval::Always => true,
                IslandRemoval::Never => false,
                IslandRemoval::MinArea(min_area) => area_nm2 < min_area,
            };
            net_dead.push((
                fp.cand_idx,
                fp.poly_idx,
                DeadCopperIsland {
                    net: fp.net,
                    layer: fp.layer,
                    polygon: candidates[fp.cand_idx].polygons[fp.poly_idx].clone(),
                    area_nm2,
                    pruned,
                },
            ));
        }
        net_dead
    };

    let per_net_dead: Vec<Vec<(usize, usize, DeadCopperIsland)>> = par_map(&zone_nets, analyze_net);

    let mut dead_copper: Vec<DeadCopperIsland> = Vec::new();
    for net_dead in per_net_dead {
        for (ci, pi, island) in net_dead {
            if island.pruned {
                keep[ci][pi] = false;
            }
            dead_copper.push(island);
        }
    }

    drop(flat_polys);

    let mut zones = Vec::with_capacity(candidates.len());
    let mut starved_thermals = Vec::new();
    let mut isolated_thermal_islands = Vec::new();
    for (ci, &cand) in candidates.iter().enumerate() {
        starved_thermals.extend(cand.starved_thermals.iter().cloned());
        isolated_thermal_islands.extend(cand.isolated_thermal_islands.iter().cloned());
        let polygons: Vec<FilledPolygon> = cand
            .polygons
            .iter()
            .enumerate()
            .filter(|(pi, _)| keep[ci][*pi])
            .map(|(_, p)| p.clone())
            .collect();
        if !polygons.is_empty() {
            zones.push(FilledZone {
                net: cand.net,
                layer: cand.layer,
                kind: FilledZoneKind::Pour,
                clearance: cand.clearance,
                polygons,
            });
        }
    }

    PourResult {
        zones,
        dead_copper,
        starved_thermals,
        isolated_thermal_islands,
    }
}

/// Reference to a single copper island (live poured polygon or pruned **Dead Copper** island)
/// belonging to a net on a specific copper layer.
pub(crate) struct NetIslandRef<'a> {
    pub(crate) layer: LayerId,
    pub(crate) polygon: &'a FilledPolygon,
    pub(crate) area_nm2: u128,
}

/// Result of multi-layer electrical connectivity analysis for a single net across its pads,
/// tracks, vias, and copper islands.
pub(crate) struct NetComponentAnalysis {
    /// Compact component ID (`0..component_count`) for each same-net pad (in `board.pads` order).
    pub(crate) pad_comp: Vec<usize>,
    /// Compact component ID (`0..component_count`) for each island in the input `islands` slice.
    pub(crate) island_comp: Vec<usize>,
    /// Whether each component (`0..component_count`) contains at least one same-net pad.
    pub(crate) comp_has_pad: Vec<bool>,
    /// Number of distinct components (`>= 0`).
    pub(crate) component_count: usize,
    /// Number of distinct pad-bearing components.
    pub(crate) pad_bearing_count: usize,
}

/// Analyze multi-layer **Electrical Contact** for `net_id` across its pads, tracks, vias,
/// and `islands` using [`pcb_core::connectivity::build_net_connectivity`].
pub(crate) fn analyze_net_components(
    board: &Board,
    net_id: NetId,
    tracks: &[Track],
    vias: &[Via],
    islands: &[NetIslandRef<'_>],
) -> NetComponentAnalysis {
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();

    let pads: Vec<&Pad> = board
        .pads
        .iter()
        .filter(|p| p.net == Some(net_id))
        .collect();
    let net_tracks: Vec<&Track> = tracks.iter().filter(|t| t.net == net_id).collect();
    let net_vias: Vec<&Via> = vias.iter().filter(|v| v.net == net_id).collect();

    let indexed_islands: Vec<Option<IndexedFilledPolygon<'_>>> = islands
        .iter()
        .map(|isl| {
            isl.polygon
                .is_valid()
                .then(|| IndexedFilledPolygon::new(isl.polygon))
        })
        .collect();

    let poly_entries: Vec<(LayerId, Option<&IndexedFilledPolygon<'_>>)> = islands
        .iter()
        .zip(indexed_islands.iter())
        .map(|(isl, idx)| (isl.layer, idx.as_ref()))
        .collect();

    let mut graph =
        build_net_connectivity(&pads, &net_tracks, &net_vias, &poly_entries, &layer_ids);

    // Assign compact component IDs to all roots referenced by pads or islands.
    let mut root_to_comp: Vec<Option<usize>> = vec![None; graph.total_nodes];
    let mut comp_has_pad: Vec<bool> = Vec::new();
    let mut pad_comp = Vec::with_capacity(pads.len());

    for i in 0..pads.len() {
        let r = graph.uf.find(i);
        let cid = if let Some(cid) = root_to_comp[r] {
            cid
        } else {
            let cid = comp_has_pad.len();
            root_to_comp[r] = Some(cid);
            comp_has_pad.push(true);
            cid
        };
        pad_comp.push(cid);
    }

    let mut island_comp = Vec::with_capacity(islands.len());
    for i in 0..islands.len() {
        let r = graph.uf.find(graph.zone_offset + i);
        let cid = if let Some(cid) = root_to_comp[r] {
            cid
        } else {
            let cid = comp_has_pad.len();
            root_to_comp[r] = Some(cid);
            comp_has_pad.push(false);
            cid
        };
        island_comp.push(cid);
    }

    let component_count = comp_has_pad.len();
    let pad_bearing_count = comp_has_pad.iter().filter(|&&has| has).count();

    NetComponentAnalysis {
        pad_comp,
        island_comp,
        comp_has_pad,
        component_count,
        pad_bearing_count,
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, FilledPolygon, IslandRemoval, LayerId, LayerSet, NetId, Nm, Pad, PadId, PadShape,
        Point, Polygon, Rect, Track, Via,
    };

    use super::*;

    fn mk_pad(
        id: u32,
        x: i64,
        y: i64,
        size: i64,
        layers: LayerSet,
        drill: Option<i64>,
        net: NetId,
    ) -> Pad {
        Pad {
            id: PadId(id),
            name: format!("U1.{id}"),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::new(Nm(x), Nm(y)),
            copper_offset: pcb_core::Point::ORIGIN,
            shape: PadShape::Circle { diameter: Nm(size) },
            rotation_mdeg: 0,
            drill: drill.map(Nm).map(pcb_core::DrillShape::Circle),
            layers,
            net: Some(net),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    fn mk_track(
        x0: i64,
        y0: i64,
        x1: i64,
        y1: i64,
        width: i64,
        layer: LayerId,
        net: NetId,
    ) -> Track {
        Track {
            start: Point::new(Nm(x0), Nm(y0)),
            end: Point::new(Nm(x1), Nm(y1)),
            width: Nm(width),
            layer,
            net,
        }
    }

    fn mk_via(x: i64, y: i64, diameter: i64, start: LayerId, end: LayerId, net: NetId) -> Via {
        Via::standard(
            net,
            Point::new(Nm(x), Nm(y)),
            Nm(diameter),
            Nm(diameter / 2),
            start,
            end,
        )
    }

    fn mk_square(x0: i64, y0: i64, x1: i64, y1: i64) -> FilledPolygon {
        FilledPolygon::new(
            Polygon::new(vec![
                Point::new(Nm(x0), Nm(y0)),
                Point::new(Nm(x1), Nm(y0)),
                Point::new(Nm(x1), Nm(y1)),
                Point::new(Nm(x0), Nm(y1)),
            ]),
            Vec::new(),
        )
    }

    fn mk_board(pads: Vec<Pad>) -> (Board, NetId) {
        let mut b = Board::builder(
            "conn_test",
            Rect::new(Point::nm(0, 0), Point::nm(100_000, 100_000)),
        );
        let gnd = b.add_net("GND");
        let mut board = b.build();
        board.pads = pads;
        (board, gnd)
    }

    #[test]
    fn build_net_connectivity_covers_all_element_chains_and_non_contacts() {
        let l0 = LayerId::TOP;
        let l1 = LayerId::BOTTOM;

        let (mut board, gnd) = mk_board(Vec::new());

        // Use non-zero indices (>=1) for every Track-Track, Track-Via, Pad-Via contact so
        // `off + idx` != `off - idx` in every loop, and attach observable pads/islands to
        // every overlapping-bbox different-layer decoy so `&& -> ||` is always caught.
        board.pads = vec![
            // Pad 0 (l0) touches Pad 1 (l0) directly.
            mk_pad(0, 1_000, 1_000, 200, LayerSet::Single(l0), None, gnd),
            mk_pad(1, 1_150, 1_000, 200, LayerSet::Single(l0), None, gnd),
            // Pad 2 (l1) overlaps Pad 0's bbox on l1 -> must NOT connect to Pad 0.
            mk_pad(2, 1_000, 1_000, 200, LayerSet::Single(l1), None, gnd),
            // Pad 3 (l0) -> Track 1 (l0) -> Track 2 (l0) -> Via 1 (l0..l0) -> Via 2 (l0..l1) -> Island 0 (l1) -> Island 1 (l1).
            mk_pad(3, 10_000, 1_000, 200, LayerSet::Single(l0), None, gnd),
            // Pad 4 (l0) -> Via 3 (l0..l1) -> Island 2 (l1) (no l0 island at Pad 4!).
            mk_pad(4, 30_000, 1_000, 200, LayerSet::Single(l0), None, gnd),
            // Pad 5 (l0) -> zero-width Track 3 (l0) at dist 5nm -> Island 3 (l0).
            mk_pad(5, 50_000, 1_000, 200, LayerSet::Single(l0), None, gnd),
            // Pad 6 (l0) -> Island 5 (l0) directly.
            mk_pad(6, 70_000, 1_000, 200, LayerSet::Single(l0), None, gnd),
            // Pad 7 (l1) -> Track 4 (l1, overlaps Pad 3 & Track 1 on l1) -> must NOT connect to Pad 3!
            mk_pad(7, 10_000, 1_000, 200, LayerSet::Single(l1), None, gnd),
            // Pad 8 (l1) -> Via 4 (l1..l1, overlaps Track 2 & Via 1 on l1) -> must NOT connect to Pad 3!
            mk_pad(8, 13_700, 1_000, 200, LayerSet::Single(l1), None, gnd),
            // Pad 9 (l1) -> Via 5 (l1..l1, overlaps Pad 4 on l1) -> must NOT connect to Pad 4!
            mk_pad(9, 29_700, 1_000, 200, LayerSet::Single(l1), None, gnd),
        ];

        let tracks = vec![
            // Track 0 (dummy isolated track so active chain starts at index 1).
            mk_track(90_000, 90_000, 91_000, 90_000, 200, l0, gnd),
            // Track 1 (l0) touches Pad 3 and Track 2.
            mk_track(10_000, 1_000, 12_000, 1_000, 200, l0, gnd),
            // Track 2 (l0) touches Track 1 and Via 1 (clear of Via 2 at x=14_180).
            mk_track(12_000, 1_000, 13_900, 1_000, 200, l0, gnd),
            // Track 3 (l0, width=0) touches Pad 5 and is 5 nm from Island 3.
            mk_track(50_000, 1_000, 52_000, 1_000, 0, l0, gnd),
            // Track 4 (l1) touches Pad 7 and overlaps Pad 3 & Track 1 bboxes on l1.
            mk_track(10_000, 1_000, 12_000, 1_000, 200, l1, gnd),
        ];

        let vias = vec![
            // Via 0 (dummy isolated via so active chain starts at index 1).
            mk_via(95_000, 95_000, 400, l0, l0, gnd),
            // Via 1 (l0..l0) touches Track 2 and Via 2.
            mk_via(14_000, 1_000, 200, l0, l0, gnd),
            // Via 2 (l0..l1) touches Via 1 and Island 0 (l1).
            mk_via(14_180, 1_000, 200, l0, l1, gnd),
            // Via 3 (l0..l1) touches Pad 4 and Island 2 (l1).
            mk_via(30_180, 1_000, 200, l0, l1, gnd),
            // Via 4 (l1..l1) touches Pad 8 and overlaps Track 2 & Via 1 on l1 (clear of Via 2).
            mk_via(13_820, 1_000, 200, l1, l1, gnd),
            // Via 5 (l1..l1) touches Pad 9 and overlaps Pad 4 on l1 (clear of Via 3 & isl2).
            mk_via(29_820, 1_000, 200, l1, l1, gnd),
        ];

        let isl0 = mk_square(14_250, 800, 16_000, 1_200); // l1: touched by Via 2
        let isl1 = mk_square(16_005, 800, 18_000, 1_200); // l1: within 5 nm of isl0 -> connects to isl0
        let isl2 = mk_square(30_250, 800, 31_000, 1_200); // l1: touched by Via 3 (not Pad 4 directly!)
        let isl3 = mk_square(52_005, 800, 54_000, 1_200); // l0: 5 nm from Track 3 (width 0)
        let isl4 = mk_square(16_005, 800, 18_000, 1_200); // l0: overlaps isl1 on l0 -> must NOT connect to isl1!
        let isl5 = mk_square(69_800, 800, 71_000, 1_200); // l0: touched by Pad 6 directly

        let islands = vec![
            NetIslandRef {
                layer: l1,
                polygon: &isl0,
                area_nm2: isl0.area_nm2(),
            },
            NetIslandRef {
                layer: l1,
                polygon: &isl1,
                area_nm2: isl1.area_nm2(),
            },
            NetIslandRef {
                layer: l1,
                polygon: &isl2,
                area_nm2: isl2.area_nm2(),
            },
            NetIslandRef {
                layer: l0,
                polygon: &isl3,
                area_nm2: isl3.area_nm2(),
            },
            NetIslandRef {
                layer: l0,
                polygon: &isl4,
                area_nm2: isl4.area_nm2(),
            },
            NetIslandRef {
                layer: l0,
                polygon: &isl5,
                area_nm2: isl5.area_nm2(),
            },
        ];

        let analysis = analyze_net_components(&board, gnd, &tracks, &vias, &islands);

        // Pad 0 and Pad 1 are in the same component; Pad 2 (l1) is separate.
        assert_eq!(analysis.pad_comp[0], analysis.pad_comp[1]);
        assert_ne!(analysis.pad_comp[0], analysis.pad_comp[2]);

        // Pad 3 -> Track 1 -> Track 2 -> Via 1 -> Via 2 -> Island 0 -> Island 1.
        assert_eq!(analysis.pad_comp[3], analysis.island_comp[0]);
        assert_eq!(analysis.pad_comp[3], analysis.island_comp[1]);
        // Decoys on l1 (Pad 7 via Track 4, Pad 8 via Via 4) must NOT merge with Pad 3!
        assert_ne!(analysis.pad_comp[3], analysis.pad_comp[7]);
        assert_ne!(analysis.pad_comp[3], analysis.pad_comp[8]);

        // Pad 4 -> Via 3 -> Island 2 (l1); decoy Pad 9 (via Via 5 on l1) must NOT merge with Pad 4!
        assert_eq!(analysis.pad_comp[4], analysis.island_comp[2]);
        assert_ne!(analysis.pad_comp[4], analysis.pad_comp[9]);

        // Pad 5 -> Track 3 (width=0) -> Island 3 (5 nm away).
        assert_eq!(analysis.pad_comp[5], analysis.island_comp[3]);

        // Pad 6 -> Island 5 (l0) directly.
        assert_eq!(analysis.pad_comp[6], analysis.island_comp[5]);

        // Island 4 (l0, overlapping isl1 on l1) is NOT connected to Pad 3 or any pad.
        assert_ne!(analysis.island_comp[4], analysis.island_comp[1]);
        assert!(!analysis.comp_has_pad[analysis.island_comp[4]]);

        // Also test MinArea boundary (`area_nm2 == min_area` must NOT be pruned).
        let exact_area = isl4.area_nm2();
        let res = extract_and_prune_dead_copper(
            &board,
            &tracks,
            &vias,
            &[vec![CandidateZone {
                net: gnd,
                layer: l0,
                clearance: None,
                island_removal: IslandRemoval::MinArea(exact_area),
                polygons: vec![isl4.clone()],
                starved_thermals: Vec::new(),
                isolated_thermal_islands: Vec::new(),
            }]],
        );
        assert_eq!(res.dead_copper.len(), 1);
        assert!(
            !res.dead_copper[0].pruned,
            "island with area == min_area must be retained (< not <=)"
        );
        assert_eq!(res.zones.len(), 1);
    }
}
