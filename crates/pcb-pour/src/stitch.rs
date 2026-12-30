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
use pcb_core::{Board, NetId, Point, Rect, Track, UnionFind, Via};

use crate::config::PourPipelineConfig;
use crate::connectivity::{NetIslandRef, analyze_net_components};
use crate::filler::PourContext;
use crate::geom::{
    CIRCLE_SIDES, IntBbox, circumscribed_circle, circumscribed_pad_halo, circumscribed_radius,
    circumscribed_track_halo, circumscribed_via_halo, difference_shapes, difference_with_contours,
    filled_polygon_to_int_shape, intersect_shapes, max_margin_interior_point,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, rect_to_ccw_contour,
    union_all_shapes,
};
use crate::legality::{DynamicCopperIndex, StaticLegalityIndex};
use crate::{PourError, PourResult};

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
///
/// Returns `None` on 1-layer (or empty-stackup) boards where `start_layer == end_layer`.
pub(crate) fn make_through_via(board: &Board, net_id: NetId, position: Point) -> Option<Via> {
    let start_layer = board.top_layer()?;
    let end_layer = board.bottom_layer()?;
    if start_layer == end_layer {
        return None;
    }
    Some(Via {
        net: net_id,
        position,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer,
        end_layer,
    })
}

/// Compute the conservative exact-integer polygon of DRC-legal center points for a full-stackup
/// **Through-Via** of `net_id` strictly scoped to `candidate_area ∩ via_substrate`.
///
/// Queries `legality.ko_tree()` / `legality.pad_tree()` and culls dynamic `tracks`/`vias`
/// against the expanded `region` bounding box (`circumscribed_radius(feature_half_r + req,
/// CIRCLE_SIDES) + 1`), producing exact parity with full-board `legal_via_region ∩ candidate_area`
/// while avoiding full-board `i_overlay` sweeps.
#[expect(clippy::too_many_arguments)]
pub(crate) fn legal_via_region_for_area(
    board: &Board,
    net_id: NetId,
    candidate_area: &IntShapes<i64>,
    via_substrate: &IntShapes<i64>,
    legality: &StaticLegalityIndex,
    dynamic: &DynamicCopperIndex,
    tracks: &[Track],
    vias: &[Via],
) -> Result<IntShapes<i64>, PourError> {
    if candidate_area.is_empty() {
        return Ok(Vec::new());
    }

    let mut region = intersect_shapes(candidate_area, via_substrate);
    if region.is_empty() {
        return Ok(region);
    }

    let Some(area_bb) = IntBbox::from_shapes(&region) else {
        return Ok(Vec::new());
    };

    let copper_d = board.rules.via_diameter.max(board.rules.via_drill).0;
    let via_r = (copper_d + 1) / 2;
    let drill_r = (board.rules.via_drill.0 + 1) / 2;
    let net_clearances = legality.net_clearances();

    // 1. Subtract intersecting via Keepouts expanded outward by via_r.
    let ko_expand = circumscribed_radius(via_r, CIRCLE_SIDES).saturating_add(1);
    let ko_query_bb = area_bb.expand(ko_expand);
    let ko_query = Rect::new(
        Point::nm(ko_query_bb.min_x, ko_query_bb.min_y),
        Point::nm(ko_query_bb.max_x, ko_query_bb.max_y),
    );
    let mut ko_shapes: IntShapes<i64> = Vec::new();
    legality.ko_tree().query(ko_query, |ki| {
        let ko = &board.keepouts[ki as usize];
        if !ko.restrictions.vias {
            return;
        }
        let contour = if let Some(ref poly) = ko.polygon {
            polygon_to_ccw_contour(poly)
        } else {
            rect_to_ccw_contour(ko.rect)
        };
        if let Some(c) = contour {
            ko_shapes.push(vec![c]);
        }
    });
    if !ko_shapes.is_empty() {
        let expanded_ko = offset_shapes_outward_conservative(&ko_shapes, via_r)?;
        region = difference_shapes(&region, &expanded_ko);
        if region.is_empty() {
            return Ok(region);
        }
    }

    let Some(area_bb) = IntBbox::from_shapes(&region) else {
        return Ok(Vec::new());
    };

    // 2. Collect obstacle halos for tracks, vias, and pads intersecting the expanded area bbox.
    let mut obstacles: Vec<IntContour<i64>> = Vec::new();

    let track_query_expand = circumscribed_radius(
        dynamic
            .max_track_half_w()
            .saturating_add(legality.max_board_clr())
            .saturating_add(via_r),
        CIRCLE_SIDES,
    )
    .saturating_add(2);
    let track_query_bb = area_bb.expand(track_query_expand);
    let track_query = Rect::new(
        Point::nm(track_query_bb.min_x, track_query_bb.min_y),
        Point::nm(track_query_bb.max_x, track_query_bb.max_y),
    );
    dynamic.query_all_tracks(track_query, |ti| {
        let track = &tracks[ti as usize];
        if track.net == net_id {
            return;
        }
        let req = net_clearances
            .effective_clearance(Some(net_id), Some(track.net))
            .0
            .saturating_add(via_r);
        let cull_r = track
            .width
            .0
            .saturating_add(circumscribed_radius(req, CIRCLE_SIDES))
            .saturating_add(2);
        let tr_bb = IntBbox {
            min_x: track.start.x.0.min(track.end.x.0),
            min_y: track.start.y.0.min(track.end.y.0),
            max_x: track.start.x.0.max(track.end.x.0),
            max_y: track.start.y.0.max(track.end.y.0),
        };
        if tr_bb.expand(cull_r).intersects(area_bb) {
            obstacles.push(circumscribed_track_halo(track, req));
        }
    });

    let via_query_expand = circumscribed_radius(
        dynamic
            .max_via_copper_r()
            .saturating_add(legality.max_board_clr())
            .saturating_add(via_r),
        CIRCLE_SIDES,
    )
    .saturating_add(2);
    let via_query_bb = area_bb.expand(via_query_expand);
    let via_query = Rect::new(
        Point::nm(via_query_bb.min_x, via_query_bb.min_y),
        Point::nm(via_query_bb.max_x, via_query_bb.max_y),
    );
    dynamic.query_vias(via_query, |vi| {
        let via = &vias[vi as usize];
        if via.net == net_id {
            let min_drill = drill_r.saturating_add((via.drill.0 + 1) / 2);
            let cull_r = circumscribed_radius(min_drill, CIRCLE_SIDES).saturating_add(1);
            let v_bb = IntBbox {
                min_x: via.position.x.0,
                min_y: via.position.y.0,
                max_x: via.position.x.0,
                max_y: via.position.y.0,
            };
            if v_bb.expand(cull_r).intersects(area_bb) {
                obstacles.push(circumscribed_circle(via.position, min_drill));
            }
        } else {
            let req = net_clearances
                .effective_clearance(Some(net_id), Some(via.net))
                .0
                .saturating_add(via_r);
            let cull_r = via
                .diameter
                .max(via.drill)
                .0
                .saturating_add(circumscribed_radius(req, CIRCLE_SIDES))
                .saturating_add(2);
            let v_bb = IntBbox {
                min_x: via.position.x.0,
                min_y: via.position.y.0,
                max_x: via.position.x.0,
                max_y: via.position.y.0,
            };
            if v_bb.expand(cull_r).intersects(area_bb) {
                obstacles.push(circumscribed_via_halo(via, req));
            }
        }
    });

    // Query `pad_tree` with conservative expansion covering circumscribed pad/drill radii + max clearance.
    let pad_query_expand = circumscribed_radius(
        legality
            .max_pad_extent()
            .saturating_add(legality.max_board_clr())
            .saturating_add(via_r),
        CIRCLE_SIDES,
    )
    .saturating_add(1);
    let pad_query_bb = area_bb.expand(pad_query_expand);
    let pad_query = Rect::new(
        Point::nm(pad_query_bb.min_x, pad_query_bb.min_y),
        Point::nm(pad_query_bb.max_x, pad_query_bb.max_y),
    );
    legality.pad_tree().query(pad_query, |pi| {
        let pad = &board.pads[pi as usize];
        if pad.net == Some(net_id) {
            if let Some(drill) = pad.drill {
                let min_drill = drill_r.saturating_add((drill.0 + 1) / 2);
                obstacles.push(circumscribed_circle(pad.position, min_drill));
            } else if !board.rules.allow_via_in_pad {
                obstacles.push(circumscribed_pad_halo(pad, via_r));
            }
        } else {
            let req = net_clearances
                .effective_clearance(Some(net_id), pad.net)
                .0
                .saturating_add(via_r);
            obstacles.push(circumscribed_pad_halo(pad, req));
            if let Some(drill) = pad.drill {
                let r = ((drill.0 + 1) / 2).saturating_add(req);
                obstacles.push(circumscribed_circle(pad.position, r));
            }
        }
    });

    if !obstacles.is_empty() {
        region = difference_with_contours(&region, &obstacles);
    }

    Ok(region)
}

/// Legacy unculled full-board legal via region retained in tests as an exact equivalence oracle.
#[cfg(test)]
pub(crate) fn legal_via_region(
    board: &Board,
    net_id: NetId,
    tracks: &[Track],
    vias: &[Via],
) -> Result<IntShapes<i64>, PourError> {
    let copper_d = board.rules.via_diameter.max(board.rules.via_drill).0;
    let via_r = crate::geom::ceil_half_i64(copper_d);
    let drill_r = crate::geom::ceil_half_i64(board.rules.via_drill.0);
    let edge_margin = board
        .rules
        .edge_clearance
        .0
        .max(0)
        .saturating_add(via_r)
        .saturating_add(crate::legality::LEGAL_SAFETY_EPS_NM.ceil() as i64);

    let mut region = crate::geom::board_substrate_inset_by(board, edge_margin)?;
    if region.is_empty() {
        return Ok(region);
    }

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
    ctx: &PourContext,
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
    let has_large_dead_islands = islands
        .iter()
        .enumerate()
        .filter(|&(i, _)| !analysis.comp_has_pad[analysis.island_comp[i]])
        .any(|(_, isl)| isl.area_nm2 >= config.min_rescue_island_area_nm2);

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

    let drill_overlap_r = board.rules.via_drill.0.max(1);
    let mut comp_uf = UnionFind::new(analysis.component_count);
    let mut comp_is_live: Vec<bool> = analysis.comp_has_pad.clone();
    let mut dynamic = DynamicCopperIndex::new(board, tracks, vias);

    let mut outcome = StitchOutcome::default();

    // Helper: record a newly placed stitching via and merge all components whose islands contain `pt`.
    let place_stitch_via = |pt: Point,
                            vias: &mut Vec<Via>,
                            dynamic: &mut DynamicCopperIndex,
                            comp_uf: &mut UnionFind,
                            comp_is_live: &mut [bool],
                            outcome: &mut StitchOutcome|
     -> bool {
        if !ctx
            .legality
            .is_via_legal_indexed(board, net_id, pt, tracks, vias, dynamic, 0)
        {
            return false;
        }
        let Some(via) = make_through_via(board, net_id, pt) else {
            return false;
        };
        let vi = vias.len();
        vias.push(via);
        dynamic.push_via(vi, &vias[vi]);
        outcome.placed_vias += 1;

        // Merge every component whose island contains `pt` (handles N-layer simultaneously).
        let mut first_comp: Option<usize> = None;
        for (idx, isl) in islands.iter().enumerate() {
            if isl.polygon.contains_point(pt) {
                let c = analysis.island_comp[idx];
                if let Some(fc) = first_comp {
                    if let Some((kept, absorbed)) = comp_uf.union(fc, c) {
                        comp_is_live[kept] |= comp_is_live[absorbed];
                    }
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
        struct RawOverlap {
            comp_a: usize,
            comp_b: usize,
            overlap: IntShapes<i64>,
        }

        let mut raw_overlaps: Vec<RawOverlap> = Vec::new();
        for i in 0..islands.len() {
            let (Some(sh_a), Some(bb_a)) = (&island_shapes[i], island_bboxes[i]) else {
                continue;
            };
            let ca = analysis.island_comp[i];
            for j in 0..i {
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
                if !overlap.is_empty() {
                    raw_overlaps.push(RawOverlap {
                        comp_a: ca,
                        comp_b: cb,
                        overlap,
                    });
                }
            }
        }

        if !raw_overlaps.is_empty() {
            let overlap_slices: Vec<IntShapes<i64>> =
                raw_overlaps.iter().map(|r| r.overlap.clone()).collect();
            let phase_a_area = union_all_shapes(&overlap_slices);
            let phase_a_legal = legal_via_region_for_area(
                board,
                net_id,
                &phase_a_area,
                &ctx.via_substrate,
                &ctx.legality,
                &dynamic,
                tracks,
                vias,
            )?;

            #[derive(Clone)]
            struct BridgeEdge {
                raw_idx: usize,
                comp_a: usize,
                comp_b: usize,
                point: Point,
                margin: f64,
            }

            let mut edges: Vec<BridgeEdge> = Vec::new();
            if !phase_a_legal.is_empty() {
                for (raw_idx, ro) in raw_overlaps.iter().enumerate() {
                    let legal_overlap = intersect_shapes(&ro.overlap, &phase_a_legal);
                    if let Some((pt, margin)) = max_margin_interior_point(&legal_overlap) {
                        edges.push(BridgeEdge {
                            raw_idx,
                            comp_a: ro.comp_a,
                            comp_b: ro.comp_b,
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

            // Stepping-stone BFS merges (handles both 1-hop direct bridges and multi-hop
            // stepping-stone paths through padless islands, preferring fewer hops then wider margin).
            let max_phase_a_rounds = raw_overlaps
                .len()
                .saturating_add(1)
                .saturating_mul(analysis.component_count.saturating_add(1));
            for _ in 0..max_phase_a_rounds {
                let mut live_roots: Vec<usize> = Vec::new();
                for c in 0..analysis.component_count {
                    let r = comp_uf.find(c);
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
                    let ra = comp_uf.find(edge.comp_a);
                    let rb = comp_uf.find(edge.comp_b);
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
                let mut failed_edges: Vec<usize> = Vec::new();
                for ei in path_edges {
                    if !place_stitch_via(
                        edges[ei].point,
                        vias,
                        &mut dynamic,
                        &mut comp_uf,
                        &mut comp_is_live,
                        &mut outcome,
                    ) {
                        failed_edges.push(ei);
                    }
                }
                if !failed_edges.is_empty() {
                    let mut to_remove: Vec<usize> = Vec::new();
                    for ei in failed_edges {
                        let raw_idx = edges[ei].raw_idx;
                        let recomputed = legal_via_region_for_area(
                            board,
                            net_id,
                            &raw_overlaps[raw_idx].overlap,
                            &ctx.via_substrate,
                            &ctx.legality,
                            &dynamic,
                            tracks,
                            vias,
                        )?;
                        if let Some((pt, margin)) = max_margin_interior_point(&recomputed)
                            && ctx
                                .legality
                                .is_via_legal_indexed(board, net_id, pt, tracks, vias, &dynamic, 0)
                            && make_through_via(board, net_id, pt).is_some()
                        {
                            edges[ei].point = pt;
                            edges[ei].margin = margin;
                        } else {
                            to_remove.push(ei);
                        }
                    }
                    to_remove.sort_unstable_by(|a, b| b.cmp(a));
                    to_remove.dedup();
                    for ei in to_remove {
                        edges.remove(ei);
                    }
                    edges.sort_by(|a, b| {
                        b.margin
                            .total_cmp(&a.margin)
                            .then_with(|| a.point.x.cmp(&b.point.x))
                            .then_with(|| a.point.y.cmp(&b.point.y))
                    });
                }
            }
        }
    }

    // =========================================================================
    // Phase B: Rescue & multi-stitch large padless Dead Copper islands
    // =========================================================================
    let mut dead_indices: Vec<usize> = (0..islands.len())
        .filter(|&i| {
            let r = comp_uf.find(analysis.island_comp[i]);
            !comp_is_live[r] && islands[i].area_nm2 >= config.min_rescue_island_area_nm2
        })
        .collect();

    // Deterministic order: largest area first, then layer, then bbox origin.
    dead_indices.sort_by_key(|&i| {
        let bb = island_bboxes[i].map(|r| (r.min.x, r.min.y));
        (Reverse(islands[i].area_nm2), islands[i].layer, bb)
    });

    let spacing = config.island_stitch_spacing_nm.max(drill_overlap_r);

    for _ in 0..dead_indices.len() {
        let mut rescued_in_pass = 0usize;

        for &i in &dead_indices {
            let r = comp_uf.find(analysis.island_comp[i]);
            if comp_is_live[r] {
                continue;
            }
            let (Some(sh_dead), Some(bb_dead)) = (&island_shapes[i], island_bboxes[i]) else {
                continue;
            };

            // Batch-union all live islands on opposite layers that overlap this dead island's bbox.
            let mut live_overlaps: Vec<IntShapes<i64>> = Vec::new();
            for j in 0..islands.len() {
                if islands[j].layer == islands[i].layer {
                    continue;
                }
                let rj = comp_uf.find(analysis.island_comp[j]);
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
                    live_overlaps.push(ov);
                }
            }

            if live_overlaps.is_empty() {
                continue;
            }

            let live_opposite = union_all_shapes(&live_overlaps);
            if live_opposite.is_empty() {
                continue;
            }

            let mut candidate_region = legal_via_region_for_area(
                board,
                net_id,
                &live_opposite,
                &ctx.via_substrate,
                &ctx.legality,
                &dynamic,
                tracks,
                vias,
            )?;
            let mut vias_for_island = 0usize;

            while let Some((pt, _margin)) = max_margin_interior_point(&candidate_region) {
                if !place_stitch_via(
                    pt,
                    vias,
                    &mut dynamic,
                    &mut comp_uf,
                    &mut comp_is_live,
                    &mut outcome,
                ) {
                    break;
                }
                vias_for_island += 1;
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
                rescued_in_pass += 1;
            }
        }

        if rescued_in_pass == 0 {
            break;
        }
    }

    Ok(outcome)
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        FilledPolygon, FilledZone, FilledZoneKind, Keepout, KeepoutRestrictions, Layer, LayerId,
        LayerRole, LayerSet, Nm, Pad, PadId, PadShape, Polygon, Rect, Track, Via,
    };

    use crate::{DeadCopperIsland, PourResult};

    use super::*;

    fn is_via_legal(
        board: &Board,
        net_id: NetId,
        pos: Point,
        tracks: &[Track],
        vias: &[Via],
    ) -> bool {
        StaticLegalityIndex::new(board).is_via_legal(board, net_id, pos, tracks, vias, 0)
    }

    fn is_track_legal(board: &Board, candidate: &Track, tracks: &[Track], vias: &[Via]) -> bool {
        StaticLegalityIndex::new(board).is_track_legal(
            board,
            candidate.net,
            candidate.layer,
            candidate.start,
            candidate.end,
            candidate.width,
            tracks,
            vias,
        )
    }

    fn stitch_net_pours(
        board: &Board,
        net_id: NetId,
        pour: &PourResult,
        tracks: &[Track],
        vias: &mut Vec<Via>,
        config: &PourPipelineConfig,
    ) -> Result<StitchOutcome, PourError> {
        let ctx = PourContext::new(board)?;
        super::stitch_net_pours(board, net_id, pour, &ctx, tracks, vias, config)
    }

    fn pt(x: i64, y: i64) -> Point {
        Point::new(Nm(x), Nm(y))
    }

    fn push_circle_pad(
        board: &mut Board,
        name: &str,
        position: Point,
        diameter: i64,
        layers: LayerSet,
        net: Option<NetId>,
        drill: Option<i64>,
    ) {
        let id = PadId(board.pads.len() as u32);
        board.pads.push(Pad {
            id,
            name: name.to_string(),
            position,
            shape: PadShape::Circle {
                diameter: Nm(diameter),
            },
            rotation_mdeg: 0,
            layers,
            net,
            drill: drill.map(Nm),
            zone_connect: None,
        });
    }

    fn make_base_board() -> (Board, NetId, NetId) {
        let mut b = Board::builder("stitch_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.rules.edge_clearance = Nm(500_000);
        board.rules.clearance = Nm(200_000);
        board.rules.via_diameter = Nm(600_000);
        board.rules.via_drill = Nm(300_000);
        board.rules.allow_via_in_pad = false;
        (board, gnd, sig)
    }

    #[test]
    fn is_via_legal_checks_exact_boundaries_for_all_obstacle_types() {
        let (mut board, gnd, sig) = make_base_board();

        // 1. Board edge margin: edge_clearance(500_000) + copper_r(300_000) + eps(16) = 800_016.
        assert!(is_via_legal(&board, gnd, pt(800_016, 10_000_000), &[], &[]));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(800_015, 10_000_000),
            &[],
            &[]
        ));

        // 2. Keepouts: tracks-only keepout allows vias; vias keepout blocks within copper_r + 16.
        board.keepouts.push(Keepout {
            name: "tracks_only".to_string(),
            rect: Rect::new(pt(1_500_000, 9_000_000), pt(2_500_000, 11_000_000)),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        });
        assert!(is_via_legal(
            &board,
            gnd,
            pt(2_000_000, 10_000_000),
            &[],
            &[]
        ));

        board.keepouts.push(Keepout {
            name: "vias_ko".to_string(),
            rect: Rect::new(pt(4_000_000, 9_000_000), pt(5_000_000, 11_000_000)),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });
        // Distance to rect x=5_000_000: req = 300_000 + 16 = 300_016.
        assert!(is_via_legal(
            &board,
            gnd,
            pt(5_300_016, 10_000_000),
            &[],
            &[]
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(5_300_015, 10_000_000),
            &[],
            &[]
        ));

        // 3a. Same-net THT pad: drill_r(150_000) + pad_drill_r(300_000) + 16 = 450_016.
        push_circle_pad(
            &mut board,
            "GND_THT",
            pt(8_000_000, 10_000_000),
            1_000_000,
            LayerSet::All,
            Some(gnd),
            Some(600_000),
        );
        assert!(is_via_legal(
            &board,
            gnd,
            pt(8_450_016, 10_000_000),
            &[],
            &[]
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(8_450_015, 10_000_000),
            &[],
            &[]
        ));

        // 3b. Same-net SMD pad: when allow_via_in_pad == false, req = copper_r(300_000) + 16.
        push_circle_pad(
            &mut board,
            "GND_SMD",
            pt(11_000_000, 10_000_000),
            400_000,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        // Edge of pad is at x = 11_200_000; legal at 11_200_000 + 300_016 = 11_500_016.
        assert!(is_via_legal(
            &board,
            gnd,
            pt(11_500_016, 10_000_000),
            &[],
            &[]
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(11_500_015, 10_000_000),
            &[],
            &[]
        ));

        board.rules.allow_via_in_pad = true;
        assert!(is_via_legal(
            &board,
            gnd,
            pt(11_000_000, 10_000_000),
            &[],
            &[]
        ));
        board.rules.allow_via_in_pad = false;

        // 3c. Foreign SMD pad: copper_r(300_000) + clr(200_000) + 16 = 500_016 from pad edge.
        push_circle_pad(
            &mut board,
            "SIG_SMD",
            pt(14_000_000, 10_000_000),
            400_000,
            LayerSet::Single(LayerId::TOP),
            Some(sig),
            None,
        );
        assert!(is_via_legal(
            &board,
            gnd,
            pt(14_700_016, 10_000_000),
            &[],
            &[]
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(14_700_015, 10_000_000),
            &[],
            &[]
        ));

        // 3d. Foreign pad with drill larger than copper so drill check governs:
        // min_d = drill_r(500_000) + copper_r(300_000) + clr(200_000) + 16 = 1_000_016.
        push_circle_pad(
            &mut board,
            "NPTH",
            pt(10_000_000, 5_000_000),
            200_000,
            LayerSet::All,
            None,
            Some(1_000_000),
        );
        assert!(is_via_legal(
            &board,
            gnd,
            pt(11_000_016, 5_000_000),
            &[],
            &[]
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(11_000_015, 5_000_000),
            &[],
            &[]
        ));

        // 4. Tracks: same-net track ignored; foreign track req = 300_000 + 100_000 + 200_000 + 16 = 600_016.
        let tracks = vec![
            Track {
                net: gnd,
                layer: LayerId::TOP,
                start: pt(2_000_000, 15_000_000),
                end: pt(4_000_000, 15_000_000),
                width: Nm(200_000),
            },
            Track {
                net: sig,
                layer: LayerId::BOTTOM,
                start: pt(8_000_000, 15_000_000),
                end: pt(10_000_000, 15_000_000),
                width: Nm(200_000),
            },
        ];
        assert!(is_via_legal(
            &board,
            gnd,
            pt(3_000_000, 15_000_000),
            &tracks,
            &[]
        ));
        assert!(is_via_legal(
            &board,
            gnd,
            pt(9_000_000, 15_600_016),
            &tracks,
            &[]
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(9_000_000, 15_600_015),
            &tracks,
            &[]
        ));

        // 5. Vias: same-net drill overlap = 150_000 + 150_000 + 16 = 300_016;
        //    foreign via req = 300_000 + 300_000 + 200_000 + 16 = 800_016.
        let vias = vec![
            Via {
                net: gnd,
                position: pt(5_000_000, 5_000_000),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            Via {
                net: sig,
                position: pt(15_000_000, 5_000_000),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
        ];
        assert!(is_via_legal(
            &board,
            gnd,
            pt(5_300_016, 5_000_000),
            &[],
            &vias
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(5_300_015, 5_000_000),
            &[],
            &vias
        ));
        assert!(is_via_legal(
            &board,
            gnd,
            pt(15_800_016, 5_000_000),
            &[],
            &vias
        ));
        assert!(!is_via_legal(
            &board,
            gnd,
            pt(15_800_015, 5_000_000),
            &[],
            &vias
        ));
    }

    #[test]
    fn is_track_legal_checks_exact_boundaries_for_all_obstacle_types() {
        let mut b = Board::builder("track_legal", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId::TOP, "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ];
        board.rules.edge_clearance = Nm(500_000);
        board.rules.clearance = Nm(200_000);

        let mk = |layer: LayerId, x0: i64, y0: i64, x1: i64, y1: i64| Track {
            net: gnd,
            layer,
            start: pt(x0, y0),
            end: pt(x1, y1),
            width: Nm(200_000), // half_w = 100_000
        };

        // 1. Board edge: 500_000 + 100_000 + 16 = 600_016.
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 600_016, 8_000_000, 600_016, 12_000_000),
            &[],
            &[]
        ));
        assert!(!is_track_legal(
            &board,
            &mk(LayerId::TOP, 600_015, 8_000_000, 600_015, 12_000_000),
            &[],
            &[]
        ));

        // 2. Keepouts: vias-only ignored; different-layer ignored; same-layer blocks within half_w + 16.
        board.keepouts.push(Keepout {
            name: "vias_only".to_string(),
            rect: Rect::new(pt(1_500_000, 9_000_000), pt(2_500_000, 11_000_000)),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });
        board.keepouts.push(Keepout {
            name: "bottom_tracks_ko".to_string(),
            rect: Rect::new(pt(1_500_000, 9_000_000), pt(2_500_000, 11_000_000)),
            polygon: None,
            layers: LayerSet::Single(LayerId(2)),
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        });
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 1_800_000, 10_000_000, 2_200_000, 10_000_000),
            &[],
            &[]
        ));

        board.keepouts.push(Keepout {
            name: "top_tracks_ko".to_string(),
            rect: Rect::new(pt(4_000_000, 9_000_000), pt(5_000_000, 11_000_000)),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        });
        // half_w(100_000) + 16 = 100_016 from x=5_000_000.
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 5_100_016, 9_500_000, 5_100_016, 10_500_000),
            &[],
            &[]
        ));
        assert!(!is_track_legal(
            &board,
            &mk(LayerId::TOP, 5_100_015, 9_500_000, 5_100_015, 10_500_000),
            &[],
            &[]
        ));

        // 3. Pads: same-net ignored; foreign SMD on other layer ignored; foreign SMD on same layer checked;
        //    foreign drill-only (not flashed on TOP) checked by drill radius.
        push_circle_pad(
            &mut board,
            "GND_PAD",
            pt(7_000_000, 10_000_000),
            600_000,
            LayerSet::All,
            Some(gnd),
            Some(400_000),
        );
        push_circle_pad(
            &mut board,
            "SIG_BOT_SMD",
            pt(7_000_000, 10_000_000),
            600_000,
            LayerSet::Single(LayerId(2)),
            Some(sig),
            None,
        );
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 6_500_000, 10_000_000, 7_500_000, 10_000_000),
            &[],
            &[]
        ));

        push_circle_pad(
            &mut board,
            "SIG_TOP_SMD",
            pt(10_000_000, 10_000_000),
            400_000,
            LayerSet::Single(LayerId::TOP),
            Some(sig),
            None,
        );
        // pad_r(200_000) + half_w(100_000) + clr(200_000) + 16 = 500_016 from center.
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 10_500_016, 9_500_000, 10_500_016, 10_500_000),
            &[],
            &[]
        ));
        assert!(!is_track_legal(
            &board,
            &mk(LayerId::TOP, 10_500_015, 9_500_000, 10_500_015, 10_500_000),
            &[],
            &[]
        ));

        // Foreign pad flashed only on bottom, with drill=1_000_000 (radius 500_000) ->
        // req = half_w(100_000) + drill_r(500_000) + clr(200_000) + 16 = 800_016.
        push_circle_pad(
            &mut board,
            "SIG_DRILL_ONLY",
            pt(14_000_000, 10_000_000),
            1_600_000,
            LayerSet::Single(LayerId(2)),
            Some(sig),
            Some(1_000_000),
        );
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 14_800_016, 9_500_000, 14_800_016, 10_500_000),
            &[],
            &[]
        ));
        assert!(!is_track_legal(
            &board,
            &mk(LayerId::TOP, 14_800_015, 9_500_000, 14_800_015, 10_500_000),
            &[],
            &[]
        ));

        // 4. Tracks: same-net and other-layer ignored; foreign same-layer req = 100_000 + 100_000 + 200_000 + 16 = 400_016.
        let tracks = vec![
            Track {
                net: gnd,
                layer: LayerId::TOP,
                start: pt(3_000_000, 15_000_000),
                end: pt(5_000_000, 15_000_000),
                width: Nm(200_000),
            },
            Track {
                net: sig,
                layer: LayerId(2),
                start: pt(3_000_000, 15_000_000),
                end: pt(5_000_000, 15_000_000),
                width: Nm(200_000),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: pt(8_000_000, 15_000_000),
                end: pt(10_000_000, 15_000_000),
                width: Nm(200_000),
            },
        ];
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 3_500_000, 15_000_000, 4_500_000, 15_000_000),
            &tracks,
            &[]
        ));
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 8_000_000, 15_400_016, 10_000_000, 15_400_016),
            &tracks,
            &[]
        ));
        assert!(!is_track_legal(
            &board,
            &mk(LayerId::TOP, 8_000_000, 15_400_015, 10_000_000, 15_400_015),
            &tracks,
            &[]
        ));

        // 5. Vias: same-net and non-spanning blind via ignored; foreign spanning via req = 100_000 + 300_000 + 200_000 + 16 = 600_016.
        let vias = vec![
            Via {
                net: gnd,
                position: pt(4_000_000, 5_000_000),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId(2),
            },
            Via {
                net: sig,
                position: pt(4_000_000, 5_000_000),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
            },
            Via {
                net: sig,
                position: pt(12_000_000, 5_000_000),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId(2),
            },
        ];
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 3_500_000, 5_000_000, 4_500_000, 5_000_000),
            &[],
            &vias
        ));
        assert!(is_track_legal(
            &board,
            &mk(LayerId::TOP, 11_000_000, 5_600_016, 13_000_000, 5_600_016),
            &[],
            &vias
        ));
        assert!(!is_track_legal(
            &board,
            &mk(LayerId::TOP, 11_000_000, 5_600_015, 13_000_000, 5_600_015),
            &[],
            &vias
        ));
    }

    fn shapes_contain(shapes: &IntShapes<i64>, p: Point) -> bool {
        shapes.iter().any(|sh| {
            crate::geom::int_shape_to_filled_polygon(sh).is_some_and(|poly| poly.contains_point(p))
        })
    }

    #[test]
    fn legal_via_region_handles_odd_diameters_keepouts_and_all_obstacles() {
        let (mut board, gnd, sig) = make_base_board();
        // Odd via_diameter (600_001 -> via_r = 300_001) and odd via_drill (300_001 -> drill_r = 150_001).
        board.rules.via_diameter = Nm(600_001);
        board.rules.via_drill = Nm(300_001);

        // Check exact edge inset: 500_000 + 300_001 + 16 (LEGAL_SAFETY_EPS_NM) = 800_017.
        let base_region = legal_via_region(&board, gnd, &[], &[]).expect("legal region");
        let min_x = base_region
            .iter()
            .flat_map(|s| s[0].iter().map(|p| p.x))
            .min()
            .unwrap();
        assert_eq!(min_x, 800_017);

        // Add keepouts: tracks-only (must NOT subtract) and vias (must subtract).
        board.keepouts.push(Keepout {
            name: "ko_tracks".to_string(),
            rect: Rect::new(pt(2_000_000, 2_000_000), pt(3_000_000, 3_000_000)),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        });
        board.keepouts.push(Keepout {
            name: "ko_vias".to_string(),
            rect: Rect::new(pt(5_000_000, 2_000_000), pt(6_000_000, 3_000_000)),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });

        // Add same-net THT pad (odd drill 300_001), same-net SMD pad, foreign pad with odd large drill (900_001).
        push_circle_pad(
            &mut board,
            "GND_THT",
            pt(4_000_000, 8_000_000),
            800_000,
            LayerSet::All,
            Some(gnd),
            Some(300_001),
        );
        push_circle_pad(
            &mut board,
            "GND_SMD",
            pt(8_000_000, 8_000_000),
            600_000,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        push_circle_pad(
            &mut board,
            "NPTH_ODD",
            pt(14_000_000, 8_000_000),
            200_000,
            LayerSet::All,
            None,
            Some(900_001),
        );

        // Tracks: same-net (must NOT subtract) and foreign (must subtract).
        let tracks = vec![
            Track {
                net: gnd,
                layer: LayerId::TOP,
                start: pt(2_000_000, 14_000_000),
                end: pt(4_000_000, 14_000_000),
                width: Nm(200_000),
            },
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: pt(8_000_000, 14_000_000),
                end: pt(10_000_000, 14_000_000),
                width: Nm(200_000),
            },
        ];

        // Vias: same-net (odd drill 300_001 -> min_drill = 300_002) and foreign.
        let vias = vec![
            Via {
                net: gnd,
                position: pt(4_000_000, 17_000_000),
                diameter: Nm(600_001),
                drill: Nm(300_001),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            Via {
                net: sig,
                position: pt(12_000_000, 17_000_000),
                diameter: Nm(600_001),
                drill: Nm(300_001),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
        ];

        let reg = legal_via_region(&board, gnd, &tracks, &vias).expect("legal region");
        // Tracks-only keepout and same-net track remain legal.
        assert!(shapes_contain(&reg, pt(2_500_000, 2_500_000)));
        assert!(shapes_contain(&reg, pt(3_000_000, 14_000_000)));
        // Vias keepout, foreign track, foreign via, same-net SMD (allow_via_in_pad=false) are blocked.
        assert!(!shapes_contain(&reg, pt(5_500_000, 2_500_000)));
        assert!(!shapes_contain(&reg, pt(9_000_000, 14_000_000)));
        assert!(!shapes_contain(&reg, pt(12_000_000, 17_000_000)));
        assert!(!shapes_contain(&reg, pt(8_000_000, 8_000_000)));

        // Verify exact hole radii for odd drills by comparing with circumscribed_circle directly:
        // Same-net THT pad hole radius = 150_001 + 150_001 = 300_002.
        let expected_same_hole = circumscribed_circle(pt(4_000_000, 8_000_000), 300_002);
        let expected_same_max_x = expected_same_hole.iter().map(|p| p.x).max().unwrap();
        let actual_tht_max_x = reg
            .iter()
            .flat_map(|s| s.iter().skip(1))
            .filter(|h| {
                h.iter()
                    .any(|p| (p.x - 4_000_000).abs() < 500_000 && (p.y - 8_000_000).abs() < 500_000)
            })
            .flat_map(|h| h.iter().map(|p| p.x))
            .max()
            .unwrap();
        assert_eq!(actual_tht_max_x, expected_same_max_x);

        // Same-net via hole radius = 300_002.
        let expected_via_hole = circumscribed_circle(pt(4_000_000, 17_000_000), 300_002);
        let expected_via_max_x = expected_via_hole.iter().map(|p| p.x).max().unwrap();
        let actual_via_max_x = reg
            .iter()
            .flat_map(|s| s.iter().skip(1))
            .filter(|h| {
                h.iter().any(|p| {
                    (p.x - 4_000_000).abs() < 500_000 && (p.y - 17_000_000).abs() < 500_000
                })
            })
            .flat_map(|h| h.iter().map(|p| p.x))
            .max()
            .unwrap();
        assert_eq!(actual_via_max_x, expected_via_max_x);

        // Foreign NPTH pad drill hole radius = (900_001 + 1)/2 + (200_000 + 300_001) = 450_001 + 500_001 = 950_002.
        let expected_npth_hole = circumscribed_circle(pt(14_000_000, 8_000_000), 950_002);
        let expected_npth_max_x = expected_npth_hole.iter().map(|p| p.x).max().unwrap();
        let actual_npth_max_x = reg
            .iter()
            .flat_map(|s| s.iter().skip(1))
            .filter(|h| {
                h.iter().any(|p| {
                    (p.x - 14_000_000).abs() < 1_500_000 && (p.y - 8_000_000).abs() < 1_500_000
                })
            })
            .flat_map(|h| h.iter().map(|p| p.x))
            .max()
            .unwrap();
        assert_eq!(actual_npth_max_x, expected_npth_max_x);

        // When allow_via_in_pad == true, same-net SMD pad center becomes legal.
        board.rules.allow_via_in_pad = true;
        let reg_vip = legal_via_region(&board, gnd, &tracks, &vias).expect("legal region vip");
        assert!(shapes_contain(&reg_vip, pt(8_000_000, 8_000_000)));
    }

    fn rect_poly(x0_mm: f64, y0_mm: f64, x1_mm: f64, y1_mm: f64) -> FilledPolygon {
        FilledPolygon {
            outer: Polygon::from_rect(Rect::from_mm(x0_mm, y0_mm, x1_mm, y1_mm)),
            holes: Vec::new(),
        }
    }

    fn filled_zone(net: NetId, layer: LayerId, polygons: Vec<FilledPolygon>) -> FilledZone {
        FilledZone {
            net,
            layer,
            clearance: Some(Nm(200_000)),
            kind: FilledZoneKind::Pour,
            polygons,
        }
    }

    #[test]
    fn stitch_phase_a_direct_merge_on_four_layer_board() {
        let mut b = Board::builder("phase_a_4l", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(17.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(3),
            Some(gnd),
        );
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId::TOP, "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ];

        // Two overlapping pad-bearing islands (TOP and BOTTOM) + one small dead island on In1.
        // No large dead islands -> tests Phase A without Phase B.
        let pour = PourResult {
            zones: vec![
                filled_zone(gnd, LayerId::TOP, vec![rect_poly(1.5, 8.0, 12.0, 12.0)]),
                filled_zone(gnd, LayerId(3), vec![rect_poly(8.0, 8.0, 18.5, 12.0)]),
                filled_zone(gnd, LayerId(1), vec![rect_poly(9.0, 14.0, 11.0, 16.0)]),
            ],
            dead_copper: Vec::new(),
        };

        let mut vias = Vec::new();
        let cfg = PourPipelineConfig::default();
        let out = stitch_net_pours(&board, gnd, &pour, &[], &mut vias, &cfg).expect("stitch");
        assert_eq!(out.placed_vias, 1);
        assert_eq!(out.rescued_islands, 0);
        assert_eq!(vias.len(), 1);
        assert!(vias[0].position.x >= Nm(8_000_000) && vias[0].position.x <= Nm(12_000_000));

        // Exactly 2 islands (kills `islands.len() < 2` -> `==` / `<=`).
        let pour_two = PourResult {
            zones: vec![
                filled_zone(gnd, LayerId::TOP, vec![rect_poly(1.5, 8.0, 12.0, 12.0)]),
                filled_zone(gnd, LayerId(3), vec![rect_poly(8.0, 8.0, 18.5, 12.0)]),
            ],
            dead_copper: Vec::new(),
        };
        let mut vias_two = Vec::new();
        let out_two =
            stitch_net_pours(&board, gnd, &pour_two, &[], &mut vias_two, &cfg).expect("stitch 2");
        assert_eq!(out_two.placed_vias, 1);
    }

    #[test]
    fn stitch_phase_a_stepping_stone_bfs_prefers_fewer_hops_and_wider_margin_across_rounds() {
        // Components in `live_roots` order:
        //   C0 (TOP, left) <-> C4 (BOTTOM, far-left): 3-hop path with HUGE margin (2.0 mm).
        //   C1 (TOP, mid-left) <-> C2 (TOP, mid): 2-hop path with NARROW margin (0.4 mm).
        //   C2 (TOP, mid) <-> C3 (TOP, right): 2-hop path with MEDIUM margin (1.25 mm).
        // First BFS round visits start=C0 (best=(3, 2.0)), then start=C1 (beats 3-hop -> (2, 0.4)),
        // then start=C2 (beats (2, 0.4) -> (2, 1.25), placing C3-side via first), then start=C3
        // (ties (2, 1.25) -> must NOT overwrite because strict `>`).
        let mut b = Board::builder("bfs_test", Rect::from_mm(0.0, 0.0, 44.0, 24.0));
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "P0",
            Point::mm(2.5, 12.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P1",
            Point::mm(13.5, 12.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(23.5, 12.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P3",
            Point::mm(38.5, 12.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "P4",
            Point::mm(2.5, 21.5),
            Nm::from_mm(0.8),
            LayerId::BOTTOM,
            Some(gnd),
        );
        let board = b.build();

        let pour = PourResult {
            zones: vec![
                filled_zone(
                    gnd,
                    LayerId::TOP,
                    vec![
                        rect_poly(1.5, 1.5, 6.5, 13.0),   // C0 (comp 0)
                        rect_poly(12.0, 1.5, 16.0, 13.0), // C1 (comp 1)
                        rect_poly(22.0, 1.5, 27.0, 13.0), // C2 (comp 2)
                        rect_poly(35.0, 1.5, 41.0, 13.0), // C3 (comp 3)
                        // TOP stepping stone for 3-hop C0 -> b_3hop -> t_3hop -> C4 (overlap 4mm x 4mm -> margin 2mm)
                        rect_poly(1.5, 13.5, 11.0, 22.5),
                    ],
                ),
                filled_zone(
                    gnd,
                    LayerId::BOTTOM,
                    vec![
                        // C4 (comp 4, pad-bearing on BOTTOM, disjoint from b_3hop, overlaps t_3hop in 4.5mm x 4.5mm)
                        rect_poly(1.5, 18.0, 6.0, 22.5),
                        // BOTTOM stepping stone for 3-hop C0 -> b_3hop -> t_3hop (margin 2mm on both overlaps)
                        rect_poly(2.0, 2.0, 11.0, 17.5),
                        // Narrow 2-hop bridge C1 <-> C2 (height 0.8mm -> margin 0.4mm)
                        rect_poly(14.0, 2.0, 24.0, 2.8),
                        // Medium 2-hop bridge C2 <-> C3 (x overlap 2.5mm, height 5mm -> margin 1.25mm)
                        rect_poly(24.5, 5.0, 37.5, 10.0),
                    ],
                ),
            ],
            dead_copper: Vec::new(),
        };

        let mut vias = Vec::new();
        let cfg = PourPipelineConfig {
            min_rescue_island_area_nm2: u128::MAX,
            ..PourPipelineConfig::default()
        };
        let out = stitch_net_pours(&board, gnd, &pour, &[], &mut vias, &cfg).expect("bfs stitch");
        // Round 1: C2<->C3 (2 vias, medium margin 1.25mm, C3-side via placed first).
        // Round 2: C1<->C2 (2 vias, narrow margin 0.4mm).
        // Round 3: C0<->C4 (3 vias, 3-hop huge margin 2.0mm).
        assert_eq!(out.placed_vias, 7);
        assert_eq!(out.rescued_islands, 0);
        // vias[0] must be the C3-side via of C2<->C3 (x in [35, 37.5] mm) and vias[1] the C2-side via (x in [24.5, 27] mm).
        assert!(
            vias[0].position.x >= Nm(35_000_000) && vias[0].position.x <= Nm(37_500_000),
            "expected vias[0] at C3-side of medium 2-hop bridge, got: {:?}",
            vias[0]
        );
        assert!(
            vias[1].position.x >= Nm(24_500_000) && vias[1].position.x <= Nm(27_000_000),
            "expected vias[1] at C2-side of medium 2-hop bridge, got: {:?}",
            vias[1]
        );
    }

    #[test]
    fn stitch_phase_b_rescues_large_pruned_islands_ignores_small_foreign_and_blocked() {
        let mut b = Board::builder("phase_b", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        // Small live pad-bearing island (< min_rescue_island_area_nm2 = 10 mm^2) so
        // `comp_has_pad` is true ONLY on a small island (kills deleting `!` in has_large_dead_islands).
        b.add_smd_circle_pad(
            "G1",
            Point::mm(3.0, 10.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(gnd),
        );
        let mut board = b.build();
        // Via keepout covering the unrescuable dead island at x=[22,28], y=[11.5,18].
        board.keepouts.push(Keepout {
            name: "block_dead".to_string(),
            rect: Rect::from_mm(21.0, 11.0, 29.0, 19.0),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });

        // Live island on TOP: 3mm x 3mm = 9 mm^2 (< 10 mm^2 threshold).
        let live_top = rect_poly(2.0, 8.0, 5.0, 11.0);
        // Large pruned dead island #1 on BOTTOM: 11mm x 9mm = 99 mm^2 (largest -> rescued 1st),
        // overlaps live_top at y=[9.8, 11.0] and is disjoint from foreign_dead.
        let dead_large_1 = rect_poly(3.0, 9.8, 14.0, 18.8);
        // Large pruned dead island #2 on TOP: 15mm x 4mm = 60 mm^2 (rescued 2nd, cascading via dead_large_1!).
        // This requires union(live, dead_large_1) to mark dead_large_1 as live (`live[ra] || live[rb]`).
        let dead_large_2 = rect_poly(10.0, 11.0, 25.0, 15.0);
        // Small dead island on BOTTOM: 2mm x 1.4mm = 2.8 mm^2 (< 10 mm^2), disjoint from dead_large_1,
        // overlaps live_top at x=[2.0, 3.5], y=[8.0, 9.4] -> must NOT be rescued.
        let dead_small = rect_poly(1.5, 8.0, 3.5, 9.4);
        // Foreign-net large pruned dead island on BOTTOM: disjoint from dead_large_1 and dead_small,
        // overlaps live_top at x=[3.8, 5.0], y=[8.0, 9.4] -> must NOT be rescued.
        let foreign_dead = rect_poly(3.8, 1.5, 11.8, 9.4);
        // Large blocked dead island on BOTTOM overlapping dead_large_2 inside the keepout -> 0 vias placed.
        let dead_blocked = rect_poly(22.0, 11.5, 28.0, 18.0);

        // Also test Phase B with NO small dead islands (kills `>=` -> `<` in has_large_dead_islands).
        let pour_large_only = PourResult {
            zones: vec![filled_zone(gnd, LayerId::TOP, vec![live_top.clone()])],
            dead_copper: vec![DeadCopperIsland {
                net: gnd,
                layer: LayerId::BOTTOM,
                area_nm2: dead_large_1.area_nm2(),
                polygon: dead_large_1.clone(),
                pruned: true,
            }],
        };
        let mut vias_only = Vec::new();
        let cfg = PourPipelineConfig {
            min_rescue_island_area_nm2: 10_000_000_000_000, // 10 mm^2
            island_stitch_spacing_nm: 20_000_000,           // 20 mm -> 1 via per rescued island
            ..PourPipelineConfig::default()
        };
        let out_only = stitch_net_pours(&board, gnd, &pour_large_only, &[], &mut vias_only, &cfg)
            .expect("phase b large only");
        assert_eq!(out_only.rescued_islands, 1);
        assert_eq!(out_only.placed_vias, 1);

        let pour = PourResult {
            zones: vec![filled_zone(gnd, LayerId::TOP, vec![live_top])],
            dead_copper: vec![
                DeadCopperIsland {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    area_nm2: dead_large_1.area_nm2(),
                    polygon: dead_large_1,
                    pruned: true,
                },
                DeadCopperIsland {
                    net: gnd,
                    layer: LayerId::TOP,
                    area_nm2: dead_large_2.area_nm2(),
                    polygon: dead_large_2,
                    pruned: true,
                },
                DeadCopperIsland {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    area_nm2: dead_small.area_nm2(),
                    polygon: dead_small,
                    pruned: true,
                },
                DeadCopperIsland {
                    net: vcc,
                    layer: LayerId::BOTTOM,
                    area_nm2: foreign_dead.area_nm2(),
                    polygon: foreign_dead,
                    pruned: true,
                },
                DeadCopperIsland {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    area_nm2: dead_blocked.area_nm2(),
                    polygon: dead_blocked,
                    pruned: true,
                },
            ],
        };

        let mut vias = Vec::new();
        let out = stitch_net_pours(&board, gnd, &pour, &[], &mut vias, &cfg).expect("phase b");
        assert_eq!(out.rescued_islands, 2);
        assert_eq!(out.placed_vias, 2);
    }

    #[test]
    fn legal_via_region_for_area_matches_unculled_legal_via_region_inside_area() {
        let mut b = Board::builder("lvr_parity", Rect::from_mm(0.0, 0.0, 24.0, 24.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        let hv = b.add_net("HV");
        let mut board = b.build();
        board.rules.edge_clearance = Nm(500_000);
        board.rules.clearance = Nm(200_000);
        // Use odd diameters/drills so `(d + 1) / 2` differs from `(d * 1) / 2`.
        board.rules.via_diameter = Nm(600_001);
        board.rules.via_drill = Nm(300_001);
        board
            .nets
            .iter_mut()
            .find(|n| n.id == hv)
            .unwrap()
            .clearance = Some(Nm(450_000));

        // Rect + polygon keepouts (one inside candidate area, one far away, one tracks-only).
        board.keepouts = vec![
            Keepout {
                name: "ko_in".into(),
                rect: Rect::from_mm(4.0, 4.0, 6.0, 6.0),
                polygon: None,
                layers: LayerSet::All,
                restrictions: KeepoutRestrictions {
                    tracks: false,
                    vias: true,
                    copper_pours: false,
                },
            },
            Keepout {
                name: "ko_poly_edge".into(),
                rect: Rect::from_mm(0.0, 0.0, 0.0, 0.0),
                polygon: Some(Polygon::new(vec![
                    Point::mm(9.5, 9.5),
                    Point::mm(12.0, 9.5),
                    Point::mm(11.0, 12.0),
                ])),
                layers: LayerSet::All,
                restrictions: KeepoutRestrictions {
                    tracks: false,
                    vias: true,
                    copper_pours: false,
                },
            },
            Keepout {
                name: "ko_far".into(),
                rect: Rect::from_mm(18.0, 18.0, 21.0, 21.0),
                polygon: None,
                layers: LayerSet::All,
                restrictions: KeepoutRestrictions {
                    tracks: false,
                    vias: true,
                    copper_pours: false,
                },
            },
            Keepout {
                name: "ko_tracks_only".into(),
                rect: Rect::from_mm(5.0, 7.0, 7.0, 9.0),
                polygon: None,
                layers: LayerSet::All,
                restrictions: KeepoutRestrictions {
                    tracks: true,
                    vias: false,
                    copper_pours: false,
                },
            },
        ];

        // Pads inside, straddling, and outside candidate area: SMD, rotated rect, THT, NPTH.
        board.pads = vec![
            Pad {
                id: PadId(0),
                name: "GND_SMD".into(),
                position: Point::mm(6.0, 8.0),
                shape: PadShape::Circle {
                    diameter: Nm(800_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(gnd),
                zone_connect: None,
            },
            Pad {
                id: PadId(1),
                name: "GND_THT".into(),
                position: Point::mm(8.0, 5.0),
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: Some(Nm(500_001)),
                layers: LayerSet::All,
                net: Some(gnd),
                zone_connect: None,
            },
            Pad {
                id: PadId(2),
                name: "HV_ROT_STRADDLE".into(),
                position: Point::mm(10.6, 5.5),
                shape: PadShape::Rect {
                    width: Nm(1_200_000),
                    height: Nm(500_000),
                },
                rotation_mdeg: 30_000,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(hv),
                zone_connect: None,
            },
            Pad {
                id: PadId(3),
                name: "NPTH_LARGE_DRILL".into(),
                position: Point::mm(7.0, 10.5),
                shape: PadShape::Circle {
                    diameter: Nm(400_000),
                },
                rotation_mdeg: 0,
                drill: Some(Nm(1_600_001)),
                layers: LayerSet::All,
                net: None,
                zone_connect: None,
            },
            Pad {
                id: PadId(4),
                name: "SIG_FAR".into(),
                position: Point::mm(20.0, 20.0),
                shape: PadShape::Circle {
                    diameter: Nm(1_000_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(sig),
                zone_connect: None,
            },
        ];

        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 7.0),
                end: Point::mm(9.0, 7.0),
                width: Nm(300_000),
            },
            Track {
                net: gnd,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 3.0),
                end: Point::mm(8.0, 8.0),
                width: Nm(300_000),
            },
            Track {
                net: hv,
                layer: LayerId::BOTTOM,
                start: Point::mm(18.0, 2.0),
                end: Point::mm(22.0, 2.0),
                width: Nm(300_000),
            },
        ];
        let vias = vec![
            Via {
                net: gnd,
                position: Point::mm(4.0, 9.0),
                diameter: Nm(600_001),
                drill: Nm(300_001),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            Via {
                net: hv,
                position: Point::mm(10.2, 8.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
            Via {
                net: sig,
                position: Point::mm(20.0, 4.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
            },
        ];

        // Candidate area covering [2..10, 2..10] plus a second disjoint island [14..16, 14..16].
        let candidate_area = vec![
            vec![vec![
                i_overlay::i_float::int::point::IntPoint::new(2_000_000, 2_000_000),
                i_overlay::i_float::int::point::IntPoint::new(10_000_000, 2_000_000),
                i_overlay::i_float::int::point::IntPoint::new(10_000_000, 10_000_000),
                i_overlay::i_float::int::point::IntPoint::new(2_000_000, 10_000_000),
            ]],
            vec![vec![
                i_overlay::i_float::int::point::IntPoint::new(14_000_000, 14_000_000),
                i_overlay::i_float::int::point::IntPoint::new(16_000_000, 14_000_000),
                i_overlay::i_float::int::point::IntPoint::new(16_000_000, 16_000_000),
                i_overlay::i_float::int::point::IntPoint::new(14_000_000, 16_000_000),
            ]],
        ];

        for allow_vip in [false, true] {
            board.rules.allow_via_in_pad = allow_vip;
            let ctx = PourContext::new(&board).unwrap();
            let dynamic = DynamicCopperIndex::new(&board, &tracks, &vias);
            let scoped = legal_via_region_for_area(
                &board,
                gnd,
                &candidate_area,
                &ctx.via_substrate,
                &ctx.legality,
                &dynamic,
                &tracks,
                &vias,
            )
            .unwrap();
            let unculled = legal_via_region(&board, gnd, &tracks, &vias).unwrap();
            let expected = intersect_shapes(&unculled, &candidate_area);

            let scoped_polys = crate::geom::int_shapes_to_filled_polygons(&scoped);
            let expected_polys = crate::geom::int_shapes_to_filled_polygons(&expected);
            assert_eq!(
                scoped_polys, expected_polys,
                "overlap-scoped legal_via_region diverged (allow_via_in_pad={allow_vip})"
            );
            assert!(
                !scoped_polys.is_empty(),
                "test board should produce non-empty legal via region"
            );
        }

        // Empty candidate area short-circuits to empty.
        let ctx = PourContext::new(&board).unwrap();
        let dynamic = DynamicCopperIndex::new(&board, &tracks, &vias);
        let empty_area: IntShapes<i64> = Vec::new();
        assert!(
            legal_via_region_for_area(
                &board,
                gnd,
                &empty_area,
                &ctx.via_substrate,
                &ctx.legality,
                &dynamic,
                &tracks,
                &vias,
            )
            .unwrap()
            .is_empty()
        );
    }

    #[test]
    fn make_through_via_returns_none_on_single_layer_board() {
        let mut board = Board::builder("one_layer", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
        board.layers = vec![Layer {
            id: LayerId(0),
            name: "F.Cu".into(),
            role: LayerRole::Signal,
        }];
        assert!(make_through_via(&board, NetId(0), Point::mm(5.0, 5.0)).is_none());

        // 2-layer board produces a valid Through-Via with distinct start/end layers.
        let (board2, gnd, _) = make_base_board();
        let via = make_through_via(&board2, gnd, Point::mm(5.0, 5.0)).expect("2-layer via");
        assert_ne!(via.start_layer, via.end_layer);
    }

    #[test]
    fn stitch_phase_a_recomputes_or_removes_stale_edges_and_continues() {
        let (mut board, gnd, _sig) = make_base_board();
        board.rules.via_diameter = Nm(600_000);
        board.rules.via_drill = Nm(400_000);
        board.rules.edge_clearance = Nm(300_000);
        board.rules.allow_via_in_pad = false;

        // C0 on TOP spans the board; three disconnected BOTTOM components C1, C2, C3 sit
        // right next to each other so placing C1's stitch via blocks C2's and C3's initial
        // precomputed sites via Drill Overlap (< 400_000 nm).
        // - C1: 0.36 x 0.36 mm square [4.90..5.26, 4.90..5.26] (margin ~0.18 mm, placed FIRST
        //   at ~(5.08, 5.08)), connected to pad P1 far from the bridge pocket.
        // - C3: small 0.26 x 0.26 mm square [4.60..4.86, 4.95..5.21] (center ~(4.73, 5.08),
        //   dist 0.35 mm < 0.40 mm drill overlap -> ENTIRE overlap blocked by C1's via, must be
        //   REMOVED cleanly without aborting Phase A!).
        // - C2: 0.30 x 0.30 mm pocket [5.30..5.60, 4.95..5.25] (center ~(5.45, 5.10), dist
        //   0.37 mm < 0.40 mm drill overlap -> initial site blocked by C1's via) PLUS a
        //   secondary arm [5.60..9.00, 4.98..5.22] so recomputation finds a fresh legal site!
        push_circle_pad(
            &mut board,
            "P0",
            Point::mm(2.5, 2.5),
            400_000,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );
        push_circle_pad(
            &mut board,
            "P1",
            Point::mm(3.0, 5.08),
            400_000,
            LayerSet::Single(LayerId::BOTTOM),
            Some(gnd),
            None,
        );
        push_circle_pad(
            &mut board,
            "P2",
            Point::mm(8.6, 5.10),
            400_000,
            LayerSet::Single(LayerId::BOTTOM),
            Some(gnd),
            None,
        );
        push_circle_pad(
            &mut board,
            "P3",
            Point::mm(4.73, 7.5),
            400_000,
            LayerSet::Single(LayerId::BOTTOM),
            Some(gnd),
            None,
        );

        // C0 on TOP: anchored by P0 at (2.5, 2.5) and spanning [2..10, 4.5..5.5].
        let c0_poly = FilledPolygon::solid(Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(3.0, 2.0),
            Point::mm(3.0, 4.5),
            Point::mm(10.0, 4.5),
            Point::mm(10.0, 5.5),
            Point::mm(2.0, 5.5),
        ]));

        // C1 on BOTTOM: arm from P1 (3.0, 5.08) into wider square [4.90..5.26, 4.90..5.26].
        let c1_poly = FilledPolygon::solid(Polygon::new(vec![
            Point::mm(2.7, 5.02),
            Point::mm(4.90, 5.02),
            Point::mm(4.90, 4.90),
            Point::mm(5.26, 4.90),
            Point::mm(5.26, 5.26),
            Point::mm(4.90, 5.26),
            Point::mm(4.90, 5.14),
            Point::mm(2.7, 5.14),
        ]));

        // C2 on BOTTOM: pocket [5.30..5.60, 4.95..5.25] + long arm [5.60..9.00, 4.98..5.22].
        let c2_poly = FilledPolygon::solid(Polygon::new(vec![
            Point::mm(5.30, 4.95),
            Point::mm(5.60, 4.95),
            Point::mm(5.60, 4.98),
            Point::mm(9.00, 4.98),
            Point::mm(9.00, 5.22),
            Point::mm(5.60, 5.22),
            Point::mm(5.60, 5.25),
            Point::mm(5.30, 5.25),
        ]));

        // C3 on BOTTOM: pocket [4.74..4.86, 4.95..5.21] (entirely within 0.34 mm < 0.40 mm
        // drill overlap of C1's via at ~(5.08, 5.08)) + stem going north to P3 at (4.73, 7.5).
        // A via Keepout over y in [5.22, 5.60] ensures C3's stem has no legal via site.
        let c3_poly = FilledPolygon::solid(Polygon::new(vec![
            Point::mm(4.74, 4.95),
            Point::mm(4.86, 4.95),
            Point::mm(4.86, 5.21),
            Point::mm(4.80, 5.21),
            Point::mm(4.80, 7.80),
            Point::mm(4.66, 7.80),
            Point::mm(4.66, 5.52),
            Point::mm(4.74, 5.52),
        ]));
        board.keepouts.push(Keepout {
            name: "block_c3_stem".into(),
            rect: Rect::from_mm(4.50, 5.22, 4.88, 5.60),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });

        let pour = PourResult {
            zones: vec![
                FilledZone {
                    net: gnd,
                    layer: LayerId::TOP,
                    polygons: vec![c0_poly],
                    clearance: None,
                    kind: FilledZoneKind::Pour,
                },
                FilledZone {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    polygons: vec![c1_poly, c2_poly, c3_poly],
                    clearance: None,
                    kind: FilledZoneKind::Pour,
                },
            ],
            dead_copper: Vec::new(),
        };

        let mut vias = Vec::new();
        let outcome = stitch_net_pours(
            &board,
            gnd,
            &pour,
            &[],
            &mut vias,
            &PourPipelineConfig::default(),
        )
        .expect("stitch_net_pours");

        // C1 placed first, C3's stale edge removed, C2's stale edge recomputed and placed!
        assert_eq!(
            outcome.placed_vias, 2,
            "expected vias for C1 and recomputed C2"
        );
        assert_eq!(vias.len(), 2);
        // Every placed via must be DRC-legal against all earlier vias (no Drill Overlap!).
        for i in 0..vias.len() {
            let prior = &vias[..i];
            assert!(
                is_via_legal(&board, gnd, vias[i].position, &[], prior),
                "via {i} at {:?} violates legality against prior vias",
                vias[i].position
            );
        }
        // Verify C0, C1, and C2 are all electrically connected after stitching.
        let islands: Vec<NetIslandRef<'_>> = pour
            .zones
            .iter()
            .flat_map(|z| {
                z.polygons.iter().map(|p| NetIslandRef {
                    layer: z.layer,
                    polygon: p,
                    area_nm2: p.area_nm2(),
                })
            })
            .collect();
        let after = analyze_net_components(&board, gnd, &[], &vias, &islands);
        assert_eq!(
            after.pad_comp[0], after.pad_comp[1],
            "P0 and P1 must be unified"
        );
        assert_eq!(
            after.pad_comp[0], after.pad_comp[2],
            "P0 and P2 must be unified via recomputed stale BridgeEdge"
        );
    }

    #[test]
    fn stitch_phase_b_cascades_rescues_across_multiple_passes() {
        let (mut board, gnd, _sig) = make_base_board();
        board.rules.via_diameter = Nm(600_000);
        board.rules.via_drill = Nm(300_000);
        board.rules.edge_clearance = Nm(300_000);

        // L0 (TOP): [2..7, 2..12] anchored by SMD pad P0 at (3.0, 3.0).
        // D1 (BOTTOM): [5..11, 2..5] (18 mm² >= 10 mm²), overlaps L0 on [5..7, 2..5] AND D2 on [9..11, 2..5].
        // D2 (TOP): [9..18, 2..8] (54 mm² > 18 mm² -> sorted BEFORE D1 in dead_indices!),
        //           overlaps ONLY D1 (not L0).
        // Single-pass Phase B visits D2 first (no live opposite overlap -> skipped) and rescues
        // only D1; the fixpoint loop must run a second pass to cascade-rescue D2!
        push_circle_pad(
            &mut board,
            "P0",
            Point::mm(3.0, 3.0),
            600_000,
            LayerSet::Single(LayerId::TOP),
            Some(gnd),
            None,
        );

        let l0 = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(2.0, 2.0, 7.0, 12.0)));
        let d1 = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(5.0, 2.0, 11.0, 5.0)));
        let d2 = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(9.0, 2.0, 18.0, 8.0)));
        let d1_area = d1.area_nm2();
        let d2_area = d2.area_nm2();
        assert!(d2_area > d1_area && d1_area >= 10_000_000_000_000);

        let pour = PourResult {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                polygons: vec![l0],
                clearance: None,
                kind: FilledZoneKind::Pour,
            }],
            dead_copper: vec![
                DeadCopperIsland {
                    net: gnd,
                    layer: LayerId::BOTTOM,
                    polygon: d1,
                    area_nm2: d1_area,
                    pruned: true,
                },
                DeadCopperIsland {
                    net: gnd,
                    layer: LayerId::TOP,
                    polygon: d2,
                    area_nm2: d2_area,
                    pruned: true,
                },
            ],
        };

        let mut vias = Vec::new();
        let outcome = stitch_net_pours(
            &board,
            gnd,
            &pour,
            &[],
            &mut vias,
            &PourPipelineConfig::default(),
        )
        .expect("stitch_net_pours");

        assert_eq!(
            outcome.rescued_islands, 2,
            "Phase B fixpoint loop must cascade-rescue both D1 and D2"
        );
        assert!(outcome.placed_vias >= 2);
        for i in 0..vias.len() {
            assert!(is_via_legal(&board, gnd, vias[i].position, &[], &vias[..i]));
        }

        // Verify all 3 islands (L0, D1, D2) now belong to a single live connected component.
        let mut islands: Vec<NetIslandRef<'_>> = vec![NetIslandRef {
            layer: LayerId::TOP,
            polygon: &pour.zones[0].polygons[0],
            area_nm2: pour.zones[0].polygons[0].area_nm2(),
        }];
        for dc in &pour.dead_copper {
            islands.push(NetIslandRef {
                layer: dc.layer,
                polygon: &dc.polygon,
                area_nm2: dc.area_nm2,
            });
        }
        let after = analyze_net_components(&board, gnd, &[], &vias, &islands);
        assert_eq!(after.island_comp[0], after.island_comp[1]);
        assert_eq!(after.island_comp[0], after.island_comp[2]);
    }
}
