//! Two-phase **Stitching Via** placement (ADR-0008 / ADR-0009):
//!
//! - **Phase A**: Unifies disconnected pad-bearing components via a minimum-via spanning
//!   forest of maximum-margin **Stitching Vias** (allowing padless **Dead Copper** islands
//!   to serve as stepping-stone bridges).
//! - **Phase B**: Rescues and multi-stitches padless **Dead Copper** islands
//!   `>= config.min_rescue_island_area_nm2` (`10 mm²` default) at
//!   `config.island_stitch_spacing_nm` (`5.0 mm` default) minimum spacing, with a 1-via
//!   fallback when only a single legal site fits.

use std::cmp::Reverse;
use std::collections::VecDeque;

use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::distance::{
    point_to_board_margin_nm, point_to_keepout_distance_nm, point_to_pad_distance_nm,
    point_to_segment_distance_nm, segment_to_board_margin_nm, segment_to_keepout_distance_nm,
    segment_to_pad_distance_nm, segment_to_segment_distance_nm,
};
use pcb_core::{Board, NetId, Point, Track, Via};

use crate::config::PourPipelineConfig;
use crate::connectivity::{NetIslandRef, analyze_net_components};
use crate::geom::{
    board_substrate_inset_by, circumscribed_circle, circumscribed_pad_halo,
    circumscribed_track_halo, circumscribed_via_halo, difference_shapes, difference_with_contours,
    filled_polygon_to_int_shape, intersect_shapes, max_margin_interior_point,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, rect_to_ccw_contour, union_shapes,
};
use crate::{PourError, PourResult};

/// Extra safety margin (in nm) added to exact DRC checks so floating-point rounding never
/// produces a hairline violation.
const LEGAL_SAFETY_EPS_NM: f64 = 16.0;

/// Outcome of running Phase A + Phase B stitching on a single poured net.
#[derive(Clone, Debug, Default)]
pub(crate) struct StitchOutcome {
    /// Newly placed **Stitching Vias** (already appended to the caller's `vias` vector).
    pub(crate) placed_vias: usize,
    /// Number of padless **Dead Copper** islands rescued in Phase B.
    pub(crate) rescued_islands: usize,
}

/// Construct a full-stackup **Through-Via** for `net_id` at `position` using the board's
/// **Routing Target** via dimensions (`board.rules.via_diameter`, `board.rules.via_drill`).
pub(crate) fn make_through_via(board: &Board, net_id: NetId, position: Point) -> Option<Via> {
    let start_layer = board.top_layer()?;
    let end_layer = board.bottom_layer()?;
    Some(Via {
        net: net_id,
        position,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer,
        end_layer,
    })
}

/// Exact DRC-matching legality check for placing a full-stackup **Through-Via** of `net_id`
/// at `pos` with **Routing Target** dimensions (`via_diameter`, `via_drill`).
pub(crate) fn is_via_legal(
    board: &Board,
    net_id: NetId,
    pos: Point,
    tracks: &[Track],
    vias: &[Via],
) -> bool {
    let via_r = board.rules.via_diameter.half_f64();
    let drill_r = board.rules.via_drill.half_f64();
    let copper_r = via_r.max(drill_r);

    // 1. Board edge & interior cutouts margin.
    let edge_req = board.rules.edge_clearance.0 as f64 + copper_r + LEGAL_SAFETY_EPS_NM;
    if point_to_board_margin_nm(pos, board) < edge_req {
        return false;
    }

    // 2. Via keepouts on any spanned layer (Through-Via spans all layers).
    for ko in &board.keepouts {
        if !ko.restrictions.vias {
            continue;
        }
        if point_to_keepout_distance_nm(pos, ko) < copper_r + LEGAL_SAFETY_EPS_NM {
            return false;
        }
    }

    // 3. Pads (foreign clearances, NPTH drills, same-net THT drill overlap, same-net SMD via-in-pad).
    for pad in &board.pads {
        if pad.net == Some(net_id) {
            if let Some(drill) = pad.drill {
                let min_drill_dist = drill_r + drill.half_f64() + LEGAL_SAFETY_EPS_NM;
                if pos.distance_nm(pad.position) < min_drill_dist {
                    return false;
                }
            } else if !board.rules.allow_via_in_pad
                && point_to_pad_distance_nm(pos, pad) < copper_r + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        } else {
            let clr = board.effective_clearance(Some(net_id), pad.net).0 as f64;
            if point_to_pad_distance_nm(pos, pad) < copper_r + clr + LEGAL_SAFETY_EPS_NM {
                return false;
            }
            if let Some(drill) = pad.drill {
                let min_d = drill.half_f64() + copper_r + clr + LEGAL_SAFETY_EPS_NM;
                if pos.distance_nm(pad.position) < min_d {
                    return false;
                }
            }
        }
    }

    // 4. Foreign tracks on any layer.
    for track in tracks {
        if track.net == net_id {
            continue;
        }
        let clr = board
            .effective_clearance(Some(net_id), Some(track.net))
            .0 as f64;
        let req = copper_r + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
        if point_to_segment_distance_nm(pos, track.segment()) < req {
            return false;
        }
    }

    // 5. Existing vias (foreign clearance + same-net drill overlap).
    for via in vias {
        let dist = pos.distance_nm(via.position);
        if via.net == net_id {
            let min_drill = drill_r + via.drill.half_f64() + LEGAL_SAFETY_EPS_NM;
            if dist < min_drill {
                return false;
            }
        } else {
            let clr = board
                .effective_clearance(Some(net_id), Some(via.net))
                .0 as f64;
            let other_r = via.diameter.max(via.drill).half_f64();
            let req = copper_r + other_r + clr + LEGAL_SAFETY_EPS_NM;
            if dist < req {
                return false;
            }
        }
    }

    true
}

/// Exact DRC-matching legality check for placing a straight track segment `candidate`.
pub(crate) fn is_track_legal(
    board: &Board,
    candidate: &Track,
    tracks: &[Track],
    vias: &[Via],
) -> bool {
    let net_id = candidate.net;
    let layer = candidate.layer;
    let seg = candidate.segment();
    let half_w = candidate.width.half_f64();

    // 1. Board edge & interior cutouts margin.
    let edge_req = board.rules.edge_clearance.0 as f64 + half_w + LEGAL_SAFETY_EPS_NM;
    if segment_to_board_margin_nm(seg, board) < edge_req {
        return false;
    }

    // 2. Track keepouts on `layer`.
    for ko in &board.keepouts {
        if !ko.restrictions.tracks || !ko.layers.contains(layer) {
            continue;
        }
        if segment_to_keepout_distance_nm(seg, ko) < half_w + LEGAL_SAFETY_EPS_NM {
            return false;
        }
    }

    // 3. Foreign / unconnected / NPTH pads on `layer` (and all-layer drill barrels).
    for pad in &board.pads {
        if pad.net == Some(net_id) {
            continue;
        }
        let flashed = pad.layers.contains(layer);
        if !flashed && pad.drill.is_none() {
            continue;
        }
        let clr = board.effective_clearance(Some(net_id), pad.net).0 as f64;
        if flashed
            && segment_to_pad_distance_nm(seg, pad) < half_w + clr + LEGAL_SAFETY_EPS_NM
        {
            return false;
        }
        if let Some(drill) = pad.drill {
            let req = half_w + drill.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
            if point_to_segment_distance_nm(pad.position, seg) < req {
                return false;
            }
        }
    }

    // 4. Foreign tracks on `layer`.
    for track in tracks {
        if track.layer != layer || track.net == net_id {
            continue;
        }
        let clr = board
            .effective_clearance(Some(net_id), Some(track.net))
            .0 as f64;
        let req = half_w + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
        if segment_to_segment_distance_nm(seg, track.segment()) < req {
            return false;
        }
    }

    // 5. Foreign vias spanning `layer`.
    for via in vias {
        if !via.spans_layer(layer) || via.net == net_id {
            continue;
        }
        let clr = board
            .effective_clearance(Some(net_id), Some(via.net))
            .0 as f64;
        let other_r = via.diameter.max(via.drill).half_f64();
        let req = half_w + other_r + clr + LEGAL_SAFETY_EPS_NM;
        if point_to_segment_distance_nm(via.position, seg) < req {
            return false;
        }
    }

    true
}

/// Compute the conservative exact-integer polygon of all DRC-legal center points for a
/// full-stackup **Through-Via** of `net_id` at **Routing Target** dimensions.
pub(crate) fn legal_via_region(
    board: &Board,
    net_id: NetId,
    tracks: &[Track],
    vias: &[Via],
) -> Result<IntShapes<i64>, PourError> {
    let copper_d = board.rules.via_diameter.max(board.rules.via_drill).0;
    let via_r = (copper_d + 1) / 2;
    let drill_r = (board.rules.via_drill.0 + 1) / 2;
    let edge_margin = board.rules.edge_clearance.0.max(0).saturating_add(via_r);

    let mut region = board_substrate_inset_by(board, edge_margin)?;
    if region.is_empty() {
        return Ok(region);
    }

    // Subtract via Keepouts expanded outward by via_r.
    let mut ko_shapes: IntShapes<i64> = Vec::new();
    for ko in &board.keepouts {
        if !ko.restrictions.vias {
            continue;
        }
        let contour = if let Some(ref poly) = ko.polygon {
            polygon_to_ccw_contour(poly)
        } else {
            rect_to_ccw_contour(ko.rect)
        };
        if let Some(c) = contour {
            ko_shapes.push(vec![c]);
        }
    }
    if !ko_shapes.is_empty() {
        let expanded_ko = offset_shapes_outward_conservative(&ko_shapes, via_r)?;
        region = difference_shapes(&region, &expanded_ko);
        if region.is_empty() {
            return Ok(region);
        }
    }

    // Collect circular / capsule obstacle halos for tracks, vias, and pads.
    let mut obstacles: Vec<IntContour<i64>> = Vec::new();

    for track in tracks {
        if track.net == net_id {
            continue;
        }
        let req = board
            .effective_clearance(Some(net_id), Some(track.net))
            .0
            .saturating_add(via_r);
        obstacles.push(circumscribed_track_halo(track, req));
    }

    for via in vias {
        if via.net == net_id {
            let min_drill = drill_r.saturating_add((via.drill.0 + 1) / 2);
            obstacles.push(circumscribed_circle(via.position, min_drill));
        } else {
            let req = board
                .effective_clearance(Some(net_id), Some(via.net))
                .0
                .saturating_add(via_r);
            obstacles.push(circumscribed_via_halo(via, req));
        }
    }

    for pad in &board.pads {
        if pad.net == Some(net_id) {
            if let Some(drill) = pad.drill {
                let min_drill = drill_r.saturating_add((drill.0 + 1) / 2);
                obstacles.push(circumscribed_circle(pad.position, min_drill));
            } else if !board.rules.allow_via_in_pad {
                obstacles.push(circumscribed_pad_halo(pad, via_r));
            }
        } else {
            let req = board
                .effective_clearance(Some(net_id), pad.net)
                .0
                .saturating_add(via_r);
            obstacles.push(circumscribed_pad_halo(pad, req));
            if let Some(drill) = pad.drill {
                let r = ((drill.0 + 1) / 2).saturating_add(req);
                obstacles.push(circumscribed_circle(pad.position, r));
            }
        }
    }

    if !obstacles.is_empty() {
        region = difference_with_contours(&region, &obstacles);
    }

    Ok(region)
}

/// Run Phase A (minimum-via spanning forest unifying pad-bearing components) and Phase B
/// (rescue and multi-stitch padless **Dead Copper** islands `>= min_rescue_island_area_nm2`
/// at `island_stitch_spacing_nm` min spacing with 1-via fallback) for `net_id`.
pub(crate) fn stitch_net_pours(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    tracks: &[Track],
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
) -> Result<StitchOutcome, PourError> {
    if board.layers.len() < 2 {
        return Ok(StitchOutcome::default());
    }

    // Collect all unique copper islands of `net_id`: all polygons in `pour.zones` plus
    // pruned polygons in `pour.dead_copper` (retained dead islands are already in `pour.zones`).
    let mut islands: Vec<NetIslandRef<'_>> = Vec::new();
    for zone in &pour.zones {
        if zone.net != net_id {
            continue;
        }
        for poly in &zone.polygons {
            if poly.is_valid() {
                islands.push(NetIslandRef {
                    layer: zone.layer,
                    polygon: poly,
                    area_nm2: poly.area_nm2(),
                });
            }
        }
    }
    for dc in &pour.dead_copper {
        if dc.net == net_id && dc.pruned && dc.polygon.is_valid() {
            islands.push(NetIslandRef {
                layer: dc.layer,
                polygon: &dc.polygon,
                area_nm2: dc.area_nm2,
            });
        }
    }

    if islands.len() < 2 {
        return Ok(StitchOutcome::default());
    }

    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    let has_multi_pad_comps = analysis.pad_bearing_count >= 2;
    let has_large_dead_islands = islands.iter().enumerate().any(|(i, isl)| {
        !analysis.comp_has_pad[analysis.island_comp[i]]
            && isl.area_nm2 >= config.min_rescue_island_area_nm2
    });

    if !has_multi_pad_comps && !has_large_dead_islands {
        return Ok(StitchOutcome::default());
    }

    // Precompute island `IntShapes` and bounding boxes.
    let island_shapes: Vec<Option<IntShapes<i64>>> = islands
        .iter()
        .map(|isl| filled_polygon_to_int_shape(isl.polygon).map(|s| vec![s]))
        .collect();
    let island_bboxes: Vec<Option<pcb_core::Rect>> =
        islands.iter().map(|isl| isl.polygon.bbox()).collect();

    let mut legal_region = legal_via_region(board, net_id, tracks, vias)?;
    if legal_region.is_empty() {
        return Ok(StitchOutcome::default());
    }

    let drill_overlap_r = board.rules.via_drill.0.max(1);
    let mut comp_parent: Vec<usize> = (0..analysis.component_count).collect();
    let mut comp_is_live: Vec<bool> = analysis.comp_has_pad.clone();

    let find = |parent: &mut [usize], mut x: usize| -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };
    let union = |parent: &mut [usize], live: &mut [bool], a: usize, b: usize| {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            let is_live = live[ra] || live[rb];
            parent[rb] = ra;
            live[ra] = is_live;
        }
    };

    let mut outcome = StitchOutcome::default();

    // Helper: record a newly placed stitching via, update legal_region, and merge all
    // components whose islands contain `pt`.
    let place_stitch_via = |pt: Point,
                            vias: &mut Vec<Via>,
                            legal_region: &mut IntShapes<i64>,
                            comp_parent: &mut [usize],
                            comp_is_live: &mut [bool],
                            outcome: &mut StitchOutcome|
     -> bool {
        if !is_via_legal(board, net_id, pt, tracks, vias) {
            return false;
        }
        let Some(via) = make_through_via(board, net_id, pt) else {
            return false;
        };
        vias.push(via);
        outcome.placed_vias += 1;

        // Subtract drill-overlap zone around the new via from `legal_region`.
        let block = circumscribed_circle(pt, drill_overlap_r);
        *legal_region = difference_with_contours(legal_region, &[block]);

        // Merge every component whose island contains `pt` (handles N-layer simultaneously).
        let mut first_comp: Option<usize> = None;
        for (idx, isl) in islands.iter().enumerate() {
            if isl.polygon.contains_point(pt) {
                let c = analysis.island_comp[idx];
                if let Some(fc) = first_comp {
                    union(comp_parent, comp_is_live, fc, c);
                } else {
                    first_comp = Some(c);
                }
            }
        }
        true
    };

    // =========================================================================
    // Phase A: Minimum-via spanning forest unifying pad-bearing components
    // =========================================================================
    if has_multi_pad_comps {
        #[derive(Clone)]
        struct BridgeEdge {
            comp_a: usize,
            comp_b: usize,
            point: Point,
            margin: f64,
        }

        let mut edges: Vec<BridgeEdge> = Vec::new();
        for i in 0..islands.len() {
            let (Some(sh_a), Some(bb_a)) = (&island_shapes[i], island_bboxes[i]) else {
                continue;
            };
            let ca = analysis.island_comp[i];
            for j in (i + 1)..islands.len() {
                if islands[i].layer == islands[j].layer {
                    continue;
                }
                let cb = analysis.island_comp[j];
                if ca == cb {
                    continue;
                }
                let (Some(sh_b), Some(bb_b)) = (&island_shapes[j], island_bboxes[j]) else {
                    continue;
                };
                if !bb_a.intersects(bb_b) {
                    continue;
                }
                let overlap = intersect_shapes(sh_a, sh_b);
                if overlap.is_empty() {
                    continue;
                }
                let legal_overlap = intersect_shapes(&overlap, &legal_region);
                if let Some((pt, margin)) = max_margin_interior_point(&legal_overlap) {
                    edges.push(BridgeEdge {
                        comp_a: ca,
                        comp_b: cb,
                        point: pt,
                        margin,
                    });
                }
            }
        }

        // Deterministic sort: highest margin first, then coordinate tie-break.
        edges.sort_by(|a, b| {
            b.margin
                .total_cmp(&a.margin)
                .then_with(|| a.point.x.cmp(&b.point.x))
                .then_with(|| a.point.y.cmp(&b.point.y))
        });

        // 1. Greedy direct merges between distinct pad-bearing components (1 via each).
        for edge in &edges {
            let ra = find(&mut comp_parent, edge.comp_a);
            let rb = find(&mut comp_parent, edge.comp_b);
            if ra != rb && comp_is_live[ra] && comp_is_live[rb] {
                place_stitch_via(
                    edge.point,
                    vias,
                    &mut legal_region,
                    &mut comp_parent,
                    &mut comp_is_live,
                    &mut outcome,
                );
            }
        }

        // 2. Stepping-stone BFS merges through padless islands if distinct pad-bearing
        //    components remain.
        loop {
            let mut live_roots: Vec<usize> = Vec::new();
            for c in 0..analysis.component_count {
                let r = find(&mut comp_parent, c);
                if comp_is_live[r] && !live_roots.contains(&r) {
                    live_roots.push(r);
                }
            }
            if live_roots.len() < 2 {
                break;
            }

            // Build adjacency over current component roots.
            let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); analysis.component_count];
            for (ei, edge) in edges.iter().enumerate() {
                let ra = find(&mut comp_parent, edge.comp_a);
                let rb = find(&mut comp_parent, edge.comp_b);
                if ra != rb {
                    adj[ra].push((rb, ei));
                    adj[rb].push((ra, ei));
                }
            }

            // Find shortest-hop path connecting any two distinct live roots.
            let mut best_path: Option<(usize, f64, Vec<usize>)> = None;
            for &start in &live_roots {
                let mut dist = vec![usize::MAX; analysis.component_count];
                let mut prev_node = vec![usize::MAX; analysis.component_count];
                let mut prev_edge = vec![usize::MAX; analysis.component_count];
                let mut q = VecDeque::new();
                dist[start] = 0;
                q.push_back(start);

                while let Some(u) = q.pop_front() {
                    if u != start && comp_is_live[u] {
                        let hops = dist[u];
                        let mut path_edges = Vec::with_capacity(hops);
                        let mut cur = u;
                        let mut min_margin = f64::INFINITY;
                        while cur != start {
                            let ei = prev_edge[cur];
                            min_margin = min_margin.min(edges[ei].margin);
                            path_edges.push(ei);
                            cur = prev_node[cur];
                        }
                        let better = match &best_path {
                            None => true,
                            Some((bh, bm, _)) => {
                                hops < *bh || (hops == *bh && min_margin > *bm)
                            }
                        };
                        if better {
                            best_path = Some((hops, min_margin, path_edges));
                        }
                        break;
                    }
                    if let Some((bh, _, _)) = &best_path
                        && dist[u] >= *bh
                    {
                        continue;
                    }
                    for &(v, ei) in &adj[u] {
                        if dist[v] == usize::MAX {
                            dist[v] = dist[u] + 1;
                            prev_node[v] = u;
                            prev_edge[v] = ei;
                            q.push_back(v);
                        }
                    }
                }
            }

            let Some((_, _, path_edges)) = best_path else {
                break;
            };
            let mut any_placed = false;
            for ei in path_edges {
                if place_stitch_via(
                    edges[ei].point,
                    vias,
                    &mut legal_region,
                    &mut comp_parent,
                    &mut comp_is_live,
                    &mut outcome,
                ) {
                    any_placed = true;
                }
            }
            if !any_placed {
                break;
            }
        }
    }

    // =========================================================================
    // Phase B: Rescue & multi-stitch large padless Dead Copper islands
    // =========================================================================
    let mut dead_indices: Vec<usize> = (0..islands.len())
        .filter(|&i| {
            let r = find(&mut comp_parent, analysis.island_comp[i]);
            !comp_is_live[r] && islands[i].area_nm2 >= config.min_rescue_island_area_nm2
        })
        .collect();

    // Deterministic order: largest area first, then layer, then bbox origin.
    dead_indices.sort_by_key(|&i| {
        let bb = island_bboxes[i].map(|r| (r.min.x, r.min.y));
        (Reverse(islands[i].area_nm2), islands[i].layer, bb)
    });

    let spacing = config.island_stitch_spacing_nm.max(drill_overlap_r);

    for i in dead_indices {
        if legal_region.is_empty() {
            break;
        }
        let r = find(&mut comp_parent, analysis.island_comp[i]);
        if comp_is_live[r] {
            continue;
        }
        let (Some(sh_dead), Some(bb_dead)) = (&island_shapes[i], island_bboxes[i]) else {
            continue;
        };

        // Union all live islands on opposite layers that overlap this dead island's bbox.
        let mut live_opposite: IntShapes<i64> = Vec::new();
        for j in 0..islands.len() {
            if islands[j].layer == islands[i].layer {
                continue;
            }
            let rj = find(&mut comp_parent, analysis.island_comp[j]);
            if !comp_is_live[rj] {
                continue;
            }
            let (Some(sh_live), Some(bb_live)) = (&island_shapes[j], island_bboxes[j]) else {
                continue;
            };
            if !bb_dead.intersects(bb_live) {
                continue;
            }
            let ov = intersect_shapes(sh_dead, sh_live);
            if !ov.is_empty() {
                live_opposite = union_shapes(&live_opposite, &ov);
            }
        }

        if live_opposite.is_empty() {
            continue;
        }

        let mut candidate_region = intersect_shapes(&live_opposite, &legal_region);
        let mut vias_for_island = 0usize;

        while let Some((pt, _margin)) = max_margin_interior_point(&candidate_region) {
            if place_stitch_via(
                pt,
                vias,
                &mut legal_region,
                &mut comp_parent,
                &mut comp_is_live,
                &mut outcome,
            ) {
                vias_for_island += 1;
            }
            // Enforce `island_stitch_spacing_nm` minimum spacing between multi-stitch vias
            // inside this rescued island (if only 1 legal site fits, loop ends with 1 via).
            let spacing_disk = circumscribed_circle(pt, spacing);
            candidate_region = difference_with_contours(&candidate_region, &[spacing_disk]);
            if candidate_region.is_empty() {
                break;
            }
        }

        if vias_for_island > 0 {
            outcome.rescued_islands += 1;
        }
    }

    Ok(outcome)
}
