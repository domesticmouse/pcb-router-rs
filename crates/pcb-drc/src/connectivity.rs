use std::ops::ControlFlow;

use pcb_core::connectivity::{
    CONTACT_EPS_NM, build_net_connectivity, pad_connectivity_bbox, pad_touches_via, prim_mst_edges,
    track_connectivity_bbox, track_touches_via, via_connectivity_bbox, via_touches_zone_poly,
};
use pcb_core::distance::{
    indexed_filled_polygon_within_polygon_nm, point_to_indexed_filled_polygon_closest_within_nm,
    point_to_pad_distance_nm, point_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon};
use pcb_core::{
    Board, FilledZoneKind, IslandRemoval, LayerId, NetId, Nm, Pad, Point, Rect, RoutingSolution,
    Track, Via,
};

use crate::spatial::{IndexedZonePoly, NetIndex};
use crate::{
    DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity, ViolationKind,
};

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

/// Check KiCad 10-parity `TrackDangling` and `ViaDangling` diagnostics (`Severity::Warning`,
/// ADR-0022).
///
/// - `TrackDangling`: tests each valid-layer track's `start` and `end` endpoints (radius
///   `width / 2 + CONTACT_EPS_NM`) against same-net copper on the track's layer (pads, vias,
///   filled copper zones including teardrops, and other tracks; `pcb_core::CopperGraphic` is
///   strictly netless per `GLOSSARY.md` and cannot form same-net contact). Exempts tracks whose
///   endpoints both hit a single same-net pad, via, or filled zone (`aIgnoreTracksInPads = true`);
///   when both endpoints hit a single neighbor track, credits only the closer endpoint so
///   overhanging stubs still fire.
/// - `ViaDangling`: fires when a valid-layer via has **Electrical Contact** with same-net copper
///   (tracks, pads, filled zones, or overlapping vias) on `<= 1` copper layer (exempting
///   isolated no-net `NetId(0)` vias not present in `board.nets`, matching KiCad 10).
pub(crate) fn check_dangling_tracks_and_vias(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    zone_trees: &[AabbTree],
    violations: &mut Vec<DrcViolation>,
) {
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);

    #[derive(Default)]
    struct TrackEndpointState {
        start_connected: bool,
        end_connected: bool,
        exempt: bool,
    }

    impl TrackEndpointState {
        #[inline]
        fn is_resolved(&self) -> bool {
            self.exempt || (self.start_connected && self.end_connected)
        }

        #[inline]
        fn record_containment_hit(&mut self, hit_s: bool, hit_e: bool) -> ControlFlow<()> {
            if hit_s && hit_e {
                self.exempt = true;
                return ControlFlow::Break(());
            }
            self.start_connected |= hit_s;
            self.end_connected |= hit_e;
            if self.is_resolved() {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        }
    }

    // 1. TrackDangling.
    for (ti, track) in ctx.solution.tracks.iter().enumerate() {
        let l_slot = ctx.layer_slot_by_id[track.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let l_idx = l_slot as usize;
        let radius = track.width.half_f64() + CONTACT_EPS_NM;
        let query_bb = ctx.track_bboxes[ti].expand(eps);
        let mut state = TrackEndpointState::default();

        // Same-net pads on track.layer (single-pad containment exempts the track).
        let _ = feature_trees.pad_trees[l_idx].query_while(query_bb, |pi_u32| {
            let pad = &ctx.board.pads[pi_u32 as usize];
            if pad.net != Some(track.net) || !pad.layers.contains(track.layer) {
                return ControlFlow::Continue(());
            }
            let hit_s = point_to_pad_distance_nm(track.start, pad) <= radius;
            let hit_e = point_to_pad_distance_nm(track.end, pad) <= radius;
            state.record_containment_hit(hit_s, hit_e)
        });

        // Same-net vias spanning track.layer (single-via containment exempts the track).
        if !state.is_resolved() {
            let _ = feature_trees.via_trees[l_idx].query_while(query_bb, |vi_u32| {
                let via = &ctx.solution.vias[vi_u32 as usize];
                if via.net != track.net {
                    return ControlFlow::Continue(());
                }
                let thresh = radius + via.copper_diameter_on(track.layer).half_f64();
                let hit_s = track.start.distance_nm(via.position) <= thresh;
                let hit_e = track.end.distance_nm(via.position) <= thresh;
                state.record_containment_hit(hit_s, hit_e)
            });
        }

        // Same-net Filled Copper Zones (Pour and Teardrop) on track.layer (single-zone
        // containment exempts the track).
        if !state.is_resolved() && !zone_trees.is_empty() {
            let _ = zone_trees[l_idx].query_while(query_bb, |zi_u32| {
                let zp = &indexed_zones[zi_u32 as usize];
                if zp.net != track.net || zp.layer != track.layer {
                    return ControlFlow::Continue(());
                }
                let hit_s = point_to_indexed_filled_polygon_closest_within_nm(
                    track.start,
                    &zp.indexed,
                    radius,
                )
                .is_some();
                let hit_e = point_to_indexed_filled_polygon_closest_within_nm(
                    track.end,
                    &zp.indexed,
                    radius,
                )
                .is_some();
                state.record_containment_hit(hit_s, hit_e)
            });
        }

        // Same-net neighbor tracks on track.layer (when both endpoints overlap one neighbor
        // track, credit ONLY the closer endpoint so overhanging stubs still fire).
        if !state.is_resolved() {
            let _ = feature_trees.track_trees[l_idx].query_while(query_bb, |other_u32| {
                let other_idx = other_u32 as usize;
                if other_idx == ti {
                    return ControlFlow::Continue(());
                }
                let other = &ctx.solution.tracks[other_idx];
                if other.net != track.net || other.layer != track.layer {
                    return ControlFlow::Continue(());
                }
                let thresh = radius + other.width.half_f64();
                let ds = point_to_segment_distance_nm(track.start, other.segment());
                let de = point_to_segment_distance_nm(track.end, other.segment());
                let hit_s = ds <= thresh;
                let hit_e = de <= thresh;
                if hit_s || hit_e {
                    if ds <= de {
                        state.start_connected = true;
                    } else {
                        state.end_connected = true;
                    }
                }
                if state.is_resolved() {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            });
        }

        if !state.is_resolved() {
            let loc = if !state.start_connected {
                track.start
            } else {
                track.end
            };
            let label = format!("track#{ti}({})", track.net);
            violations.push(DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::TrackDangling {
                    layer: track.layer,
                    net: track.net,
                    item: label.clone(),
                },
                location: loc,
                message: format!("{label} on {} has an unconnected end", track.layer),
            });
        }
    }

    // 2. ViaDangling.
    for (vi, via) in ctx.solution.vias.iter().enumerate() {
        if ctx.layer_slot_by_id[via.start_layer.0 as usize] == INVALID_LAYER_SLOT
            || ctx.layer_slot_by_id[via.end_layer.0 as usize] == INVALID_LAYER_SLOT
        {
            continue;
        }
        let vbb = via_connectivity_bbox(via, eps);
        let mut connected_layers = 0usize;

        for (l_idx, &layer) in ctx.valid_layers.iter().enumerate() {
            if !via.spans_layer(layer) {
                continue;
            }
            let via_r = via.copper_diameter_on(layer).half_f64();

            let mut layer_connected = feature_trees.track_trees[l_idx]
                .query_while(vbb, |ti_u32| {
                    let track = &ctx.solution.tracks[ti_u32 as usize];
                    if track.net == via.net
                        && track.layer == layer
                        && point_to_segment_distance_nm(via.position, track.segment())
                            <= track.width.half_f64() + via_r + CONTACT_EPS_NM
                    {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();

            if !layer_connected {
                layer_connected = feature_trees.pad_trees[l_idx]
                    .query_while(vbb, |pi_u32| {
                        let pad = &ctx.board.pads[pi_u32 as usize];
                        if pad.net == Some(via.net)
                            && pad.layers.contains(layer)
                            && point_to_pad_distance_nm(via.position, pad) <= via_r + CONTACT_EPS_NM
                        {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break();
            }

            if !layer_connected && !zone_trees.is_empty() {
                layer_connected = zone_trees[l_idx]
                    .query_while(vbb, |zi_u32| {
                        let zp = &indexed_zones[zi_u32 as usize];
                        if zp.net == via.net
                            && zp.layer == layer
                            && via_touches_zone_poly(via, vbb, layer, &zp.indexed)
                        {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break();
            }

            if !layer_connected {
                layer_connected = feature_trees.via_trees[l_idx]
                    .query_while(vbb, |other_u32| {
                        let other_idx = other_u32 as usize;
                        if other_idx == vi {
                            return ControlFlow::Continue(());
                        }
                        let other = &ctx.solution.vias[other_idx];
                        if other.net == via.net
                            && other.spans_layer(layer)
                            && via.position.distance_nm(other.position)
                                <= via_r
                                    + other.copper_diameter_on(layer).half_f64()
                                    + CONTACT_EPS_NM
                        {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break();
            }

            if layer_connected {
                connected_layers += 1;
                if connected_layers >= 2 {
                    break;
                }
            }
        }

        if connected_layers <= 1 {
            // KiCad 10 does not flag isolated no-net (net 0) vias as via_dangling.
            if connected_layers == 0
                && via.net == NetId(0)
                && ctx.net_index.slot(NetId(0)).is_none()
            {
                continue;
            }
            let label = format!("via#{vi}({})", via.net);
            violations.push(DrcViolation {
                severity: Severity::Warning,
                kind: ViolationKind::ViaDangling {
                    net: via.net,
                    item: label.clone(),
                    connected_layers,
                },
                location: via.position,
                message: format!("{label} is dangling (connected on {connected_layers} layer(s))"),
            });
        }
    }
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
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                Via {
                    net: n1,
                    position: Point::mm(12.5, 5.0),
                    diameter: Nm::from_mm(0.6),
                    drill: Nm::from_mm(0.3),
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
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
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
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

    fn std_via(net: NetId, pos: Point) -> Via {
        Via {
            net,
            position: pos,
            diameter: Nm::from_mm(0.6),
            drill: Nm::from_mm(0.3),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    #[test]
    fn track_dangling_flags_free_end_and_overhanging_stub_and_exempts_single_pad_via_zone() {
        use crate::{ViolationKind, check_drc};

        let mut b = Board::builder("track_dangling", Rect::from_mm(0.0, 0.0, 40.0, 30.0)).layers(2);
        let n_free = b.add_net("FREE");
        let n_stub = b.add_net("STUB");
        let n_exempt = b.add_net("EXEMPT");
        let n_clean = b.add_net("CLEAN");

        // FREE: 1 pad + track with unconnected end at (10, 5).
        b.add_smd_circle_pad(
            "P_FREE",
            Point::mm(4.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_free),
        );

        // STUB: horizontal trunk from P_S1 (4, 10) to P_S2 (16, 10), plus a short overhanging
        // stub from (10, 10) to (10, 10.2) whose BOTH endpoints fall within width/2 + trunk_w/2
        // of the trunk — crediting only the closer endpoint must still flag the overhanging end!
        b.add_smd_circle_pad(
            "P_S1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_stub),
        );
        b.add_smd_circle_pad(
            "P_S2",
            Point::mm(16.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_stub),
        );

        // EXEMPT: pad (4, 16) containing a short internal track, plus a zone containing a track
        // whose both ends lie inside the zone, plus a via containing a short internal track.
        b.add_smd_circle_pad(
            "P_EX",
            Point::mm(4.0, 16.0),
            Nm::from_mm(2.0),
            LayerId(0),
            Some(n_exempt),
        );
        b.add_smd_circle_pad(
            "P_EX2",
            Point::mm(18.0, 16.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(n_exempt),
        );

        // CLEAN: pad-to-pad with T-junction branch into a teardrop + grazing pad edge within w/2.
        b.add_smd_circle_pad(
            "P_C1",
            Point::mm(4.0, 24.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_clean),
        );
        b.add_smd_circle_pad(
            "P_C2",
            Point::mm(16.0, 24.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_clean),
        );

        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                // track#0: FREE dangling track -> flags at (10, 5)
                Track {
                    net: n_free,
                    layer: LayerId(0),
                    start: Point::mm(4.0, 5.0),
                    end: Point::mm(10.0, 5.0),
                    width: Nm::from_mm(0.25),
                },
                // track#1: STUB trunk (clean)
                Track {
                    net: n_stub,
                    layer: LayerId(0),
                    start: Point::mm(4.0, 10.0),
                    end: Point::mm(16.0, 10.0),
                    width: Nm::from_mm(0.3),
                },
                // track#2: STUB short overhanging stub -> both ends within 0.3 mm of trunk,
                // start is at 0 mm, end is at 0.2 mm -> flags at (10, 10.2)!
                Track {
                    net: n_stub,
                    layer: LayerId(0),
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(10.0, 10.2),
                    width: Nm::from_mm(0.3),
                },
                // track#3: EXEMPT short segment entirely inside P_EX (both ends hit P_EX)
                Track {
                    net: n_exempt,
                    layer: LayerId(0),
                    start: Point::mm(3.6, 16.0),
                    end: Point::mm(4.4, 16.0),
                    width: Nm::from_mm(0.25),
                },
                // track#4: EXEMPT track with both ends inside a same-net filled zone
                Track {
                    net: n_exempt,
                    layer: LayerId(0),
                    start: Point::mm(11.0, 16.0),
                    end: Point::mm(14.0, 16.0),
                    width: Nm::from_mm(0.25),
                },
                // track#5: EXEMPT short segment entirely inside a same-net via
                Track {
                    net: n_exempt,
                    layer: LayerId(0),
                    start: Point::mm(14.9, 16.0),
                    end: Point::mm(15.1, 16.0),
                    width: Nm::from_mm(0.25),
                },
                // track#6: CLEAN track connecting P_EX to zone on F.Cu
                Track {
                    net: n_exempt,
                    layer: LayerId(0),
                    start: Point::mm(4.0, 16.0),
                    end: Point::mm(11.0, 16.0),
                    width: Nm::from_mm(0.25),
                },
                // track#7: CLEAN B.Cu track connecting via#0 to P_EX2
                Track {
                    net: n_exempt,
                    layer: LayerId(1),
                    start: Point::mm(15.0, 16.0),
                    end: Point::mm(18.0, 16.0),
                    width: Nm::from_mm(0.25),
                },
                // track#8: CLEAN track grazing P_C2 edge (pad radius 0.5 mm, track w/2 = 0.125 mm,
                // endpoint 0.55 mm from pad center -> 0.05 mm gap < 0.125 mm -> connected!)
                Track {
                    net: n_clean,
                    layer: LayerId(0),
                    start: Point::mm(4.0, 24.0),
                    end: Point::mm(15.45, 24.0),
                    width: Nm::from_mm(0.25),
                },
                // track#9: CLEAN T-junction from track#8 into a same-net Teardrop zone
                Track {
                    net: n_clean,
                    layer: LayerId(0),
                    start: Point::mm(10.0, 24.0),
                    end: Point::mm(10.0, 26.5),
                    width: Nm::from_mm(0.25),
                },
            ],
            vias: vec![
                // Connects EXEMPT zone on F.Cu to P_EX2 on B.Cu (2 layers -> not dangling).
                std_via(n_exempt, Point::mm(15.0, 16.0)),
            ],
            zones: vec![
                FilledZone {
                    net: n_exempt,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                        10.0, 14.5, 16.0, 17.5,
                    )))],
                },
                FilledZone {
                    net: n_clean,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Teardrop,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                        9.5, 26.0, 10.5, 27.0,
                    )))],
                },
            ],
        };

        let rep = check_drc(&board, &sol);
        assert!(
            rep.is_clean(),
            "TrackDangling must be Severity::Warning and keep is_clean() == true: {:?}",
            rep.violations
        );

        let dangling: Vec<_> = rep
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::TrackDangling { .. }))
            .collect();
        assert_eq!(
            dangling.len(),
            2,
            "expected exactly 2 TrackDangling warnings (track#0 free end + track#2 overhanging stub): {:?}",
            rep.violations
        );
        assert!(dangling.iter().all(|v| v.severity == Severity::Warning));
        assert!(dangling.iter().any(|v| {
            matches!(&v.kind, ViolationKind::TrackDangling { net, item, .. }
                if *net == n_free && item == "track#0(N1)")
                && v.location == Point::mm(10.0, 5.0)
        }));
        assert!(dangling.iter().any(|v| {
            matches!(&v.kind, ViolationKind::TrackDangling { net, item, .. }
                if *net == n_stub && item == "track#2(N2)")
                && v.location == Point::mm(10.0, 10.2)
        }));
        assert!(rep.metrics.drc_warnings >= 2);
    }

    #[test]
    fn via_dangling_counts_distinct_connected_layers_and_exempts_multilayer_contacts() {
        use crate::{ViolationKind, check_drc};

        let mut b = Board::builder("via_dangling", Rect::from_mm(0.0, 0.0, 40.0, 30.0)).layers(2);
        let n_zero = b.add_net("ZERO_LAYERS");
        let n_one = b.add_net("ONE_LAYER");
        let n_two_tracks = b.add_net("TWO_TRACKS");
        let n_stitch = b.add_net("STITCH");

        b.add_smd_circle_pad(
            "P_ONE",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_one),
        );
        b.add_smd_circle_pad(
            "P_T1",
            Point::mm(4.0, 16.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_two_tracks),
        );
        b.add_smd_circle_pad(
            "P_T2",
            Point::mm(16.0, 16.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(n_two_tracks),
        );
        b.add_smd_circle_pad(
            "P_ST",
            Point::mm(25.0, 22.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_stitch),
        );

        let board = b.build();

        let sol = RoutingSolution {
            tracks: vec![
                // ONE_LAYER: connects P_ONE to via#1 on F.Cu only
                Track {
                    net: n_one,
                    layer: LayerId(0),
                    start: Point::mm(4.0, 10.0),
                    end: Point::mm(10.0, 10.0),
                    width: Nm::from_mm(0.25),
                },
                // TWO_TRACKS: F.Cu to via#2, B.Cu from via#2 to P_T2 (2 layers -> clean)
                Track {
                    net: n_two_tracks,
                    layer: LayerId(0),
                    start: Point::mm(4.0, 16.0),
                    end: Point::mm(10.0, 16.0),
                    width: Nm::from_mm(0.25),
                },
                Track {
                    net: n_two_tracks,
                    layer: LayerId(1),
                    start: Point::mm(10.0, 16.0),
                    end: Point::mm(16.0, 16.0),
                    width: Nm::from_mm(0.25),
                },
            ],
            vias: vec![
                // via#0: isolated (0 connected layers) -> ViaDangling { connected_layers: 0 }
                std_via(n_zero, Point::mm(10.0, 5.0)),
                // via#1: connected only on F.Cu -> ViaDangling { connected_layers: 1 }
                std_via(n_one, Point::mm(10.0, 10.0)),
                // via#2: connected on F.Cu and B.Cu -> clean
                std_via(n_two_tracks, Point::mm(10.0, 16.0)),
                // via#3: stitching via between F.Cu and B.Cu zones -> clean
                std_via(n_stitch, Point::mm(28.0, 22.0)),
                // via#4: no-net isolated via (NetId(0), not in board.nets) -> KiCad exempts!
                std_via(NetId(0), Point::mm(34.0, 5.0)),
            ],
            zones: vec![
                FilledZone {
                    net: n_stitch,
                    layer: LayerId(0),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                        24.0, 20.0, 30.0, 24.0,
                    )))],
                },
                FilledZone {
                    net: n_stitch,
                    layer: LayerId(1),
                    kind: FilledZoneKind::Pour,
                    clearance: None,
                    polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                        24.0, 20.0, 30.0, 24.0,
                    )))],
                },
            ],
        };

        let rep = check_drc(&board, &sol);
        assert!(
            rep.is_clean(),
            "ViaDangling must be Severity::Warning and keep is_clean() == true: {:?}",
            rep.violations
        );

        let dangling: Vec<_> = rep
            .violations
            .iter()
            .filter(|v| matches!(v.kind, ViolationKind::ViaDangling { .. }))
            .collect();
        assert_eq!(
            dangling.len(),
            2,
            "expected exactly 2 ViaDangling warnings (via#0 @ 0 layers, via#1 @ 1 layer): {:?}",
            rep.violations
        );
        assert!(dangling.iter().all(|v| v.severity == Severity::Warning));
        assert!(dangling.iter().any(|v| {
            matches!(
                &v.kind,
                ViolationKind::ViaDangling {
                    net,
                    item,
                    connected_layers: 0,
                } if *net == n_zero && item == "via#0(N1)"
            ) && v.location == Point::mm(10.0, 5.0)
        }));
        assert!(dangling.iter().any(|v| {
            matches!(
                &v.kind,
                ViolationKind::ViaDangling {
                    net,
                    item,
                    connected_layers: 1,
                } if *net == n_one && item == "via#1(N2)"
            ) && v.location == Point::mm(10.0, 10.0)
        }));
    }

    #[test]
    fn via_dangling_contact_epsilon_and_near_miss_boundaries() {
        use crate::check_drc;

        let mut b = Board::builder(
            "via-dangling-boundaries",
            Rect::from_mm(0.0, 0.0, 30.0, 20.0),
        )
        .layers(2);
        let n_tangent = b.add_net("TANGENT");
        let n_near_pad = b.add_net("NEAR_PAD");
        let n_near_vias = b.add_net("NEAR_VIAS");

        // Circular pad on L1 at (5.0, 5.0), radius 0.5mm. Via at (5.7, 5.0) with radius 0.2mm
        // is at exact tangency (dist = 0.7mm - 0.5mm = 0.2mm == via_r).
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(1),
            Some(n_tangent),
        );
        // Circular pad on L0 at (15.0, 5.0), radius 0.5mm. Via at (15.5, 5.5) with radius 0.2mm
        // has overlapping bbox, but point_to_pad_distance = 0.5*(sqrt(2)-1) ≈ 0.2071mm > 0.20001mm.
        b.add_smd_circle_pad(
            "U2.1",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n_near_pad),
        );

        let mut board = b.build();
        board.rules.min_via_diameter = Some(Nm::from_mm(0.4));
        board.rules.min_via_drill = Some(Nm::from_mm(0.2));

        let sol = RoutingSolution {
            tracks: vec![
                // Track on L0 at y=5.3, width 0.2mm (half_w=0.1mm).
                // Via#0 at (5.7, 5.0) has radius 0.2mm, so dist = 0.3mm == half_w + via_r (exact tangency).
                Track {
                    net: n_tangent,
                    layer: LayerId(0),
                    width: Nm::from_mm(0.2),
                    start: Point::mm(4.0, 5.3),
                    end: Point::mm(7.0, 5.3),
                },
            ],
            vias: vec![
                // via#0: exact tangency to track on L0 and pad on L1 -> NOT dangling.
                Via::standard(
                    n_tangent,
                    Point::mm(5.7, 5.0),
                    Nm::from_mm(0.4),
                    Nm::from_mm(0.2),
                    LayerId(0),
                    LayerId(1),
                ),
                // via#1: bbox overlaps circular pad on L0, but gap > CONTACT_EPS_NM -> 0 connected layers.
                Via::standard(
                    n_near_pad,
                    Point::mm(15.5, 5.5),
                    Nm::from_mm(0.4),
                    Nm::from_mm(0.2),
                    LayerId(0),
                    LayerId(1),
                ),
                // via#2 and via#3: bboxes overlap at diagonal offset (0.35, 0.35), center dist ≈ 0.495mm
                // > 0.2 + 0.2 + 0.00001mm -> neither connects to the other (0 connected layers each).
                Via::standard(
                    n_near_vias,
                    Point::mm(22.0, 5.0),
                    Nm::from_mm(0.4),
                    Nm::from_mm(0.2),
                    LayerId(0),
                    LayerId(1),
                ),
                Via::standard(
                    n_near_vias,
                    Point::mm(22.35, 5.35),
                    Nm::from_mm(0.4),
                    Nm::from_mm(0.2),
                    LayerId(0),
                    LayerId(1),
                ),
            ],
            zones: vec![],
        };

        let rep = check_drc(&board, &sol);
        let dangling_vias: Vec<(NetId, usize)> = rep
            .violations
            .iter()
            .filter_map(|v| match v.kind {
                ViolationKind::ViaDangling {
                    net,
                    connected_layers,
                    ..
                } => Some((net, connected_layers)),
                _ => None,
            })
            .collect();

        assert!(
            !dangling_vias.iter().any(|&(net, _)| net == n_tangent),
            "exact-tangency via on L0 (track) + L1 (pad) must not be ViaDangling: {dangling_vias:?}"
        );
        assert!(
            dangling_vias.contains(&(n_near_pad, 0)),
            "via near circular pad corner must not connect on L0: {dangling_vias:?}"
        );
        assert_eq!(
            dangling_vias
                .iter()
                .filter(|&&(net, layers)| net == n_near_vias && layers == 0)
                .count(),
            2,
            "two near-miss vias must both report 0 connected layers: {dangling_vias:?}"
        );
    }
}
