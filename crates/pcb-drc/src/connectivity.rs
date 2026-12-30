use std::ops::ControlFlow;

use pcb_core::connectivity::{
    CONTACT_EPS_NM, build_net_connectivity, pad_connectivity_bbox, pad_touches_via, prim_mst_edges,
    track_connectivity_bbox, track_touches_via, via_connectivity_bbox, via_touches_zone_poly,
};
use pcb_core::distance::indexed_filled_polygon_within_polygon_nm;
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon};
use pcb_core::{
    Board, FilledZoneKind, IslandRemoval, LayerId, NetId, Nm, Pad, Point, Rect, RoutingSolution,
    Track, Via,
};

use crate::Severity;
use crate::spatial::{IndexedZonePoly, NetIndex};

/// Result of checking connectivity for a single net.
#[derive(Clone, Debug)]
pub struct NetConnectivity {
    /// Identifier of the checked net.
    pub net: NetId,
    /// Name of the checked net.
    pub net_name: String,
    /// Total number of pads assigned to this net.
    pub total_pads: usize,
    /// Number of electrically connected pad components (`1` when fully connected).
    pub component_count: usize,
    /// Unrouted ratsnest links connecting disconnected pad components (via MST).
    pub missing_links: Vec<(Point, Point)>,
}

impl NetConnectivity {
    /// Returns `true` when all pads on this net belong to a single connected component.
    pub fn is_connected(&self) -> bool {
        self.missing_links.is_empty()
    }
}

/// Detected isolated **Dead Copper** island with its resolved severity and witness point.
pub(crate) struct DeadCopperIslandInfo {
    pub(crate) zone_idx: usize,
    pub(crate) poly_idx: usize,
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) area_nm2: u128,
    pub(crate) location: Point,
    pub(crate) severity: Severity,
}

fn classify_dead_island_severity(
    board: &Board,
    net: NetId,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    area_nm2: u128,
) -> Severity {
    for zo in &board.zones {
        if zo.layer != layer || zo.net != net {
            continue;
        }
        if !indexed_filled_polygon_within_polygon_nm(poly, &zo.outline, CONTACT_EPS_NM) {
            continue;
        }
        let permitted = match zo.island_removal {
            IslandRemoval::Always => false,
            IslandRemoval::Never => true,
            IslandRemoval::MinArea(min_area_nm2) => area_nm2 >= min_area_nm2,
        };
        if permitted {
            return Severity::Warning;
        }
    }
    Severity::Error
}

fn island_witness_point(poly: &IndexedFilledPolygon<'_>, bbox: Rect) -> Point {
    let center = bbox.center();
    if poly.contains_point(center) {
        center
    } else {
        poly.outer()
            .polygon()
            .vertices
            .first()
            .copied()
            .unwrap_or(center)
    }
}

fn build_bbox_tree(bboxes: &[Rect]) -> AabbTree {
    let entries = bboxes
        .iter()
        .enumerate()
        .map(|(i, &bbox)| AabbEntry {
            bbox,
            index: i as u32,
        })
        .collect();
    AabbTree::build(entries)
}

/// Verify electrical connectivity for every multi-pin net on `board`.
pub fn check_connectivity(board: &Board, solution: &RoutingSolution) -> Vec<NetConnectivity> {
    let net_index = NetIndex::new(board);
    check_connectivity_and_dead_copper_with_index(board, solution, &net_index, None).0
}

#[derive(Copy, Clone)]
struct ZonePolyRef<'a> {
    zone_idx: usize,
    poly_idx: usize,
    layer: LayerId,
    kind: FilledZoneKind,
    poly: &'a IndexedFilledPolygon<'a>,
    raw_bbox: Rect,
}

fn closest_component_pair(comp_a: &[Point], comp_b: &[Point]) -> (f64, Point, Point) {
    let mut best_d = f64::INFINITY;
    let mut best_pair = (Point::default(), Point::default());
    for &pa in comp_a {
        for &pb in comp_b {
            let d = pa.distance_nm(pb);
            if d < best_d {
                best_d = d;
                best_pair = (pa, pb);
            }
        }
    }
    (best_d, best_pair.0, best_pair.1)
}

pub(crate) fn check_connectivity_and_dead_copper_with_index(
    board: &Board,
    solution: &RoutingSolution,
    net_index: &NetIndex,
    preindexed_zones: Option<&[IndexedZonePoly<'_>]>,
) -> (Vec<NetConnectivity>, Vec<DeadCopperIslandInfo>) {
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let num_nets = board.nets.len();

    // Single-pass per-net bucketing eliminates O(N_nets * (P + T + V + Z)) rescans.
    let mut pads_by_net: Vec<Vec<&Pad>> = vec![Vec::new(); num_nets];
    for pad in &board.pads {
        if let Some(net_id) = pad.net
            && let Some(slot) = net_index.slot(net_id)
        {
            pads_by_net[slot].push(pad);
        }
    }

    // Track which 1-pad nets have at least one poured FilledZone so Dead Copper detection
    // covers 1-pad nets while skipping 0-pad nets.
    let mut net_has_pour: Vec<bool> = vec![false; num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if z.kind == FilledZoneKind::Pour
                && let Some(slot) = net_index.slot(z.net)
            {
                net_has_pour[slot] = true;
            }
        }
    } else {
        for fz in &solution.zones {
            if fz.kind == FilledZoneKind::Pour
                && layer_ids.contains(&fz.layer)
                && let Some(slot) = net_index.slot(fz.net)
            {
                net_has_pour[slot] = true;
            }
        }
    }

    let should_analyze_net = |slot: usize| -> bool {
        pads_by_net[slot].len() >= 2 || (pads_by_net[slot].len() == 1 && net_has_pour[slot])
    };

    let mut tracks_by_net: Vec<Vec<&Track>> = vec![Vec::new(); num_nets];
    for track in &solution.tracks {
        if let Some(slot) = net_index.slot(track.net)
            && should_analyze_net(slot)
        {
            tracks_by_net[slot].push(track);
        }
    }

    let mut vias_by_net: Vec<Vec<&Via>> = vec![Vec::new(); num_nets];
    for via in &solution.vias {
        if let Some(slot) = net_index.slot(via.net)
            && should_analyze_net(slot)
        {
            vias_by_net[slot].push(via);
        }
    }

    // Build owned IndexedFilledPolygons only when called standalone (outside `check_drc`).
    let owned_zones: Vec<(
        usize,
        usize,
        LayerId,
        NetId,
        FilledZoneKind,
        IndexedFilledPolygon<'_>,
        Rect,
    )> = if preindexed_zones.is_some() {
        Vec::new()
    } else {
        let mut out = Vec::new();
        for (zi, fz) in solution.zones.iter().enumerate() {
            if !layer_ids.contains(&fz.layer) {
                continue;
            }
            if let Some(slot) = net_index.slot(fz.net)
                && should_analyze_net(slot)
            {
                for (pi, poly) in fz.polygons.iter().enumerate() {
                    if poly.is_valid() {
                        let ipoly = IndexedFilledPolygon::new(poly);
                        if let Some(zbb) = ipoly.bbox() {
                            out.push((zi, pi, fz.layer, fz.net, fz.kind, ipoly, zbb));
                        }
                    }
                }
            }
        }
        out
    };

    let mut zones_by_net: Vec<Vec<ZonePolyRef<'_>>> = vec![Vec::new(); num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if let Some(slot) = net_index.slot(z.net)
                && should_analyze_net(slot)
            {
                zones_by_net[slot].push(ZonePolyRef {
                    zone_idx: z.zone_idx,
                    poly_idx: z.poly_idx,
                    layer: z.layer,
                    kind: z.kind,
                    poly: &z.indexed,
                    raw_bbox: z.bbox,
                });
            }
        }
    } else {
        for (zi, pi, layer, net, kind, ipoly, raw_bb) in &owned_zones {
            if let Some(slot) = net_index.slot(*net)
                && should_analyze_net(slot)
            {
                zones_by_net[slot].push(ZonePolyRef {
                    zone_idx: *zi,
                    poly_idx: *pi,
                    layer: *layer,
                    kind: *kind,
                    poly: ipoly,
                    raw_bbox: *raw_bb,
                });
            }
        }
    }

    let mut results = Vec::new();
    let mut dead_islands = Vec::new();

    for (slot, net) in board.nets.iter().enumerate() {
        if !should_analyze_net(slot) {
            continue;
        }
        let pads = &pads_by_net[slot];
        let tracks = &tracks_by_net[slot];
        let vias = &vias_by_net[slot];
        let zone_polys = &zones_by_net[slot];

        let zone_inputs: Vec<(LayerId, Option<&IndexedFilledPolygon<'_>>)> =
            zone_polys.iter().map(|z| (z.layer, Some(z.poly))).collect();
        let mut graph = build_net_connectivity(pads, tracks, vias, &zone_inputs, &layer_ids);

        // Group pads by connected component using an O(1) root-to-component map.
        let mut root_to_comp = vec![usize::MAX; graph.total_nodes];
        let mut comp_pads: Vec<Vec<Point>> = Vec::new();
        for (pi, pad) in pads.iter().enumerate() {
            let root = graph.uf.find(pi);
            let cid = if root_to_comp[root] == usize::MAX {
                let id = comp_pads.len();
                root_to_comp[root] = id;
                comp_pads.push(Vec::new());
                id
            } else {
                root_to_comp[root]
            };
            comp_pads[cid].push(pad.position);
        }
        let comp_count = comp_pads.len();

        // Dead Copper island detection: poured zone islands whose multi-layer component
        // contains no same-net pad (excludes Teardrops; 0-pad nets already skipped).
        for (zi, zp) in zone_polys.iter().enumerate() {
            if zp.kind != FilledZoneKind::Pour {
                continue;
            }
            let root = graph.uf.find(graph.zone_offset + zi);
            if root_to_comp[root] == usize::MAX {
                let area_nm2 = zp.poly.filled_polygon().area_nm2();
                let severity =
                    classify_dead_island_severity(board, net.id, zp.layer, zp.poly, area_nm2);
                let location = island_witness_point(zp.poly, zp.raw_bbox);
                dead_islands.push(DeadCopperIslandInfo {
                    zone_idx: zp.zone_idx,
                    poly_idx: zp.poly_idx,
                    net: net.id,
                    layer: zp.layer,
                    area_nm2,
                    location,
                    severity,
                });
            }
        }

        if pads.len() < 2 {
            continue;
        }

        // Prim's MST over components to generate clean visual ratsnest edges.
        let missing_links: Vec<(Point, Point)> = prim_mst_edges(comp_count, 0, |u, v| {
            closest_component_pair(&comp_pads[u], &comp_pads[v]).0
        })
        .into_iter()
        .map(|(u, v)| {
            let (_, pa, pb) = closest_component_pair(&comp_pads[u], &comp_pads[v]);
            (pa, pb)
        })
        .collect();

        results.push(NetConnectivity {
            net: net.id,
            net_name: net.name.clone(),
            total_pads: pads.len(),
            component_count: comp_count,
            missing_links,
        });
    }

    dead_islands.sort_unstable_by_key(|d| (d.zone_idx, d.poly_idx));
    (results, dead_islands)
}

/// Classify each via in `solution.vias` as a **Stitching Via** (`true`) or signal/fanout via
/// (`false`).
///
/// A via is classified as a **Stitching Via** when:
/// 1. It belongs to a poured net (has a same-net poured **Filled Copper Zone**),
/// 2. It makes no **Electrical Contact** with any same-net track or pad on any valid layer, and
/// 3. It makes **Electrical Contact** with same-net poured **Filled Copper Zones**
///    (`FilledZoneKind::Pour`) on at least two distinct valid copper layers.
///
/// Returns a `Vec<bool>` parallel to `solution.vias`.
pub fn classify_stitching_vias(board: &Board, solution: &RoutingSolution) -> Vec<bool> {
    if solution.vias.is_empty() {
        return Vec::new();
    }
    if solution.zones.is_empty() {
        return vec![false; solution.vias.len()];
    }
    let net_index = NetIndex::new(board);
    classify_stitching_vias_with_index(board, solution, &net_index, None)
}

pub(crate) fn classify_stitching_vias_with_index(
    board: &Board,
    solution: &RoutingSolution,
    net_index: &NetIndex,
    preindexed_zones: Option<&[IndexedZonePoly<'_>]>,
) -> Vec<bool> {
    let mut is_stitching = vec![false; solution.vias.len()];
    if solution.vias.is_empty() {
        return is_stitching;
    }
    if solution.zones.is_empty() {
        return is_stitching;
    }

    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let num_nets = board.nets.len();

    // Determine which nets have poured zones on >= 2 distinct valid layers AND at least one via.
    let mut pour_layers_by_net: Vec<Vec<LayerId>> = vec![Vec::new(); num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if z.kind == FilledZoneKind::Pour
                && let Some(slot) = net_index.slot(z.net)
                && !pour_layers_by_net[slot].contains(&z.layer)
            {
                pour_layers_by_net[slot].push(z.layer);
            }
        }
    } else {
        for fz in &solution.zones {
            if fz.kind == FilledZoneKind::Pour
                && layer_ids.contains(&fz.layer)
                && !fz.polygons.is_empty()
                && let Some(slot) = net_index.slot(fz.net)
                && !pour_layers_by_net[slot].contains(&fz.layer)
            {
                pour_layers_by_net[slot].push(fz.layer);
            }
        }
    }

    let mut vias_by_net: Vec<Vec<usize>> = vec![Vec::new(); num_nets];
    let mut any_candidate = false;
    for (vi, via) in solution.vias.iter().enumerate() {
        if !layer_ids.contains(&via.start_layer) || !layer_ids.contains(&via.end_layer) {
            continue;
        }
        if let Some(slot) = net_index.slot(via.net)
            && pour_layers_by_net[slot].len() >= 2
        {
            vias_by_net[slot].push(vi);
            any_candidate = true;
        }
    }
    if !any_candidate {
        return is_stitching;
    }

    let active_net = |slot: usize| -> bool { !vias_by_net[slot].is_empty() };

    let mut pads_by_net: Vec<Vec<&Pad>> = vec![Vec::new(); num_nets];
    for pad in &board.pads {
        if let Some(net_id) = pad.net
            && let Some(slot) = net_index.slot(net_id)
            && active_net(slot)
        {
            pads_by_net[slot].push(pad);
        }
    }

    let mut tracks_by_net: Vec<Vec<&Track>> = vec![Vec::new(); num_nets];
    for track in &solution.tracks {
        if layer_ids.contains(&track.layer)
            && let Some(slot) = net_index.slot(track.net)
            && active_net(slot)
        {
            tracks_by_net[slot].push(track);
        }
    }

    let owned_pours: Vec<(LayerId, NetId, IndexedFilledPolygon<'_>, Rect)> =
        if preindexed_zones.is_some() {
            Vec::new()
        } else {
            let mut out = Vec::new();
            for fz in &solution.zones {
                if fz.kind != FilledZoneKind::Pour || !layer_ids.contains(&fz.layer) {
                    continue;
                }
                if let Some(slot) = net_index.slot(fz.net)
                    && active_net(slot)
                {
                    for poly in &fz.polygons {
                        if poly.is_valid() {
                            let ipoly = IndexedFilledPolygon::new(poly);
                            if let Some(zbb) = ipoly.bbox() {
                                out.push((fz.layer, fz.net, ipoly, zbb.expand(eps)));
                            }
                        }
                    }
                }
            }
            out
        };

    let mut pours_by_net: Vec<Vec<(LayerId, &IndexedFilledPolygon<'_>, Rect)>> =
        vec![Vec::new(); num_nets];
    if let Some(pre) = preindexed_zones {
        for z in pre {
            if z.kind == FilledZoneKind::Pour
                && let Some(slot) = net_index.slot(z.net)
                && active_net(slot)
            {
                pours_by_net[slot].push((z.layer, &z.indexed, z.bbox.expand(eps)));
            }
        }
    } else {
        for (layer, net, ipoly, zbb) in &owned_pours {
            if let Some(slot) = net_index.slot(*net)
                && active_net(slot)
            {
                pours_by_net[slot].push((*layer, ipoly, *zbb));
            }
        }
    }

    for slot in 0..num_nets {
        if vias_by_net[slot].is_empty() {
            continue;
        }
        let pads = &pads_by_net[slot];
        let tracks = &tracks_by_net[slot];
        let pours = &pours_by_net[slot];

        let pad_bboxes: Vec<Rect> = pads.iter().map(|p| pad_connectivity_bbox(p, eps)).collect();
        let track_bboxes: Vec<Rect> = tracks
            .iter()
            .map(|t| track_connectivity_bbox(t, eps))
            .collect();
        let pour_entries: Vec<AabbEntry> = pours
            .iter()
            .enumerate()
            .map(|(i, &(_, _, bbox))| AabbEntry {
                bbox,
                index: i as u32,
            })
            .collect();

        let pad_tree = build_bbox_tree(&pad_bboxes);
        let track_tree = build_bbox_tree(&track_bboxes);
        let pour_tree = AabbTree::build(pour_entries);

        for &vi in &vias_by_net[slot] {
            let via = &solution.vias[vi];
            let vbb = via_connectivity_bbox(via, eps);

            // Must not touch any same-net pad on any valid layer.
            let touches_pad = pad_tree
                .query_while(vbb, |pi_u32| {
                    let pi = pi_u32 as usize;
                    if pad_touches_via(pads[pi], via, &layer_ids) {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if touches_pad {
                continue;
            }

            // Must not touch any same-net track on any valid layer.
            let touches_track = track_tree
                .query_while(vbb, |ti_u32| {
                    let ti = ti_u32 as usize;
                    if track_touches_via(tracks[ti], via) {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if touches_track {
                continue;
            }

            // Must form Electrical Contact with same-net poured zones on >= 2 distinct layers.
            let mut first_layer: Option<LayerId> = None;
            let touches_two_layers = pour_tree
                .query_while(vbb, |zi_u32| {
                    let (zlayer, zpoly, _zbb) = pours[zi_u32 as usize];
                    if first_layer == Some(zlayer) {
                        return ControlFlow::Continue(());
                    }
                    if via_touches_zone_poly(via, vbb, zlayer, zpoly) {
                        if first_layer.is_some() {
                            return ControlFlow::Break(());
                        }
                        first_layer = Some(zlayer);
                    }
                    ControlFlow::Continue(())
                })
                .is_break();
            if touches_two_layers {
                is_stitching[vi] = true;
            }
        }
    }

    is_stitching
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::{Board, FilledPolygon, FilledZone, Polygon};

    #[test]
    fn check_connectivity_chains_tracks_vias_and_zones() {
        let mut b = Board::builder("chain", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(2);
        let n1 = b.add_net("SIG");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(25.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(n1),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                Track {
                    net: n1,
                    layer: LayerId(0),
                    start: Point::mm(2.0, 5.0),
                    end: Point::mm(8.0, 5.0),
                    width: Nm::from_mm(0.3),
                },
                Track {
                    net: n1,
                    layer: LayerId(0),
                    start: Point::mm(8.0, 5.0),
                    end: Point::mm(12.0, 5.0),
                    width: Nm::from_mm(0.3),
                },
            ],
            vias: vec![
                Via {
                    net: n1,
                    position: Point::mm(12.0, 5.0),
                    diameter: Nm::from_mm(0.6),
                    drill: Nm::from_mm(0.3),
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
                Via {
                    net: n1,
                    position: Point::mm(12.5, 5.0),
                    diameter: Nm::from_mm(0.6),
                    drill: Nm::from_mm(0.3),
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                },
            ],
            zones: vec![FilledZone {
                net: n1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    12.4, 3.0, 26.0, 7.0,
                )))],
            }],
        };
        let res = check_connectivity(&board, &sol);
        assert_eq!(res.len(), 1);
        assert_eq!(res[0].component_count, 1);
        assert!(res[0].missing_links.is_empty());
    }

    #[test]
    fn check_connectivity_and_dead_copper_standalone_detects_single_pad_pour_dead_island() {
        let mut b = Board::builder(
            "single_pad_dead_island",
            Rect::from_mm(0.0, 0.0, 20.0, 20.0),
        )
        .layers(2);
        let n1 = b.add_net("SINGLE");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![FilledZone {
                net: n1,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    12.0, 12.0, 16.0, 16.0,
                )))],
            }],
        };
        let net_index = NetIndex::new(&board);
        let (conn, dead) =
            check_connectivity_and_dead_copper_with_index(&board, &sol, &net_index, None);
        assert!(
            conn.is_empty(),
            "1-pad net is not reported in NetConnectivity"
        );
        assert_eq!(
            dead.len(),
            1,
            "standalone dead-copper check must detect isolated Pour island on 1-pad net"
        );
    }

    #[test]
    fn check_connectivity_rejects_invalid_layer_bridges_and_computes_mst_missing_links() {
        let mut b =
            Board::builder("invalid_and_mst", Rect::from_mm(0.0, 0.0, 40.0, 20.0)).layers(2);
        let n1 = b.add_net("SIG");
        // Component 0: P1 + P2 connected by a valid track on F.Cu.
        b.add_tht_pad(
            "P1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(n1),
        );
        b.add_tht_pad(
            "P2",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(n1),
        );
        // Component 1: P3 (closest to P2 at 4 mm, not P1 at 12 mm).
        b.add_tht_pad(
            "P3",
            Point::mm(14.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.5),
            Some(n1),
        );
        // Component 2: P4 (closest to P3 at 6 mm) on B.Cu only.
        b.add_smd_circle_pad(
            "P4",
            Point::mm(20.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(n1),
        );
        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                // Valid track linking P1 and P2.
                Track {
                    net: n1,
                    layer: LayerId(0),
                    start: Point::mm(2.0, 5.0),
                    end: Point::mm(10.0, 5.0),
                    width: Nm::from_mm(0.3),
                },
                // Invalid-layer track bridging P2 and P3 — must be ignored!
                Track {
                    net: n1,
                    layer: LayerId(99),
                    start: Point::mm(10.0, 5.0),
                    end: Point::mm(14.0, 5.0),
                    width: Nm::from_mm(0.3),
                },
                // Valid track from P3 to (20, 5) on F.Cu — only an invalid via tries to drop to P4.
                Track {
                    net: n1,
                    layer: LayerId(0),
                    start: Point::mm(14.0, 5.0),
                    end: Point::mm(20.0, 5.0),
                    width: Nm::from_mm(0.3),
                },
            ],
            vias: vec![Via {
                net: n1,
                position: Point::mm(20.0, 5.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(99),
            }],
            zones: vec![],
        };

        let res = check_connectivity(&board, &sol);
        assert_eq!(res.len(), 1);
        assert_eq!(res[0].component_count, 3);
        // MST connects comp 0 (via P2, closer than P1) -> comp 1 (P3) -> comp 2 (P4).
        assert_eq!(
            res[0].missing_links,
            vec![
                (Point::mm(10.0, 5.0), Point::mm(14.0, 5.0)),
                (Point::mm(14.0, 5.0), Point::mm(20.0, 5.0)),
            ]
        );

        // Equidistant tie-break in closest_component_pair keeps the first pad pair (`<`, not `<=`).
        let (_, pa, pb) = closest_component_pair(
            &[Point::mm(0.0, 0.0), Point::mm(0.0, 10.0)],
            &[Point::mm(5.0, 5.0)],
        );
        assert_eq!((pa, pb), (Point::mm(0.0, 0.0), Point::mm(5.0, 5.0)));
    }
}
