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
use pcb_core::{Board, CopperGraphicShape, NetId, Point, Rect, Track, UnionFind, Via};

use crate::config::PourPipelineConfig;
use crate::connectivity::{NetComponentAnalysis, NetIslandRef, analyze_net_components};
use crate::filler::PourContext;
use crate::geom::{
    CIRCLE_SIDES, IntBbox, board_substrate_inset_by, ceil_half_i64, circumscribed_capsule,
    circumscribed_circle, circumscribed_pad_drill_halo, circumscribed_radius,
    circumscribed_track_halo, difference_shapes, difference_with_contours,
    filled_polygon_to_int_shape, intersect_shapes, max_margin_interior_point,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, push_pad_halo, rect_to_ccw_contour,
    union_all_shapes,
};
use crate::legality::{DynamicCopperIndex, LEGAL_SAFETY_EPS_NM, StaticLegalityIndex};
use crate::{PourError, PourResult};

/// Outcome of running Phase A + Phase B stitching on a single poured net.
#[derive(Clone, Debug, Default)]
pub(crate) struct StitchOutcome {
    /// Newly placed **Stitching Vias** (already appended to the caller's `vias` vector).
    pub(crate) placed_vias: usize,
    /// Number of padless **Dead Copper** islands rescued in Phase B.
    pub(crate) rescued_islands: usize,
}

/// Construct a full-stackup **Through-Via** for `net_id` at `position` using the net's
/// effective **Routing Target** via dimensions (`effective_via_diameter`, `effective_via_drill`).
///
/// Returns `None` on 1-layer (or empty-stackup) boards where `start_layer == end_layer`.
pub(crate) fn make_through_via(board: &Board, net_id: NetId, position: Point) -> Option<Via> {
    let start_layer = board.top_layer()?;
    let end_layer = board.bottom_layer()?;
    if start_layer == end_layer {
        return None;
    }
    Some(Via::standard(
        net_id,
        position,
        board.effective_via_diameter(net_id),
        board.effective_via_drill(net_id),
        start_layer,
        end_layer,
    ))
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

    let eff_via_d = board.effective_via_diameter(net_id);
    let eff_via_drill = board.effective_via_drill(net_id);
    let copper_d = eff_via_d.max(eff_via_drill).0;
    let board_copper_d = board.rules.via_diameter.max(board.rules.via_drill).0;
    let via_r = ceil_half_i64(copper_d);
    let drill_r = ceil_half_i64(eff_via_drill.0);

    let net_via_substrate;
    let effective_via_substrate = if copper_d != board_copper_d {
        let edge_margin = board
            .rules
            .edge_clearance
            .0
            .max(0)
            .saturating_add(via_r)
            .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64);
        net_via_substrate = board_substrate_inset_by(board, edge_margin)?;
        &net_via_substrate
    } else {
        via_substrate
    };

    let mut region = intersect_shapes(candidate_area, effective_via_substrate);
    if region.is_empty() {
        return Ok(region);
    }

    let Some(area_bb) = IntBbox::from_shapes(&region) else {
        return Ok(Vec::new());
    };

    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0);
    let min_hole_to_hole = board.rules.effective_min_hole_to_hole().0.max(0);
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
        let cu_req = net_clearances
            .effective_clearance(Some(net_id), Some(track.net))
            .0
            .saturating_add(via_r);
        let hole_req = if min_hole_clr > 0 {
            min_hole_clr.saturating_add(drill_r)
        } else {
            0
        };
        let req = cu_req.max(hole_req);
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

    // Fixed netless Copper Graphics (any layer, since stitching vias are Through-Vias).
    let mut cg_poly_halos: Vec<IntShapes<i64>> = Vec::new();
    let mut cg_offset_err: Option<PourError> = None;
    if !legality.cg_tree().is_empty() {
        let clr = legality
            .net_clearances()
            .effective_clearance(Some(net_id), None)
            .0;
        let cu_req = clr.saturating_add(via_r);
        let hole_req = if min_hole_clr > 0 {
            min_hole_clr.saturating_add(drill_r)
        } else {
            0
        };
        let req = cu_req.max(hole_req);
        let cg_query_bb = area_bb.expand(circumscribed_radius(req, CIRCLE_SIDES).saturating_add(2));
        let cg_query = Rect::new(
            Point::nm(cg_query_bb.min_x, cg_query_bb.min_y),
            Point::nm(cg_query_bb.max_x, cg_query_bb.max_y),
        );
        legality.cg_tree().query(cg_query, |cgi| {
            if cg_offset_err.is_some() {
                return;
            }
            let cg = &board.copper_graphics[cgi as usize];
            match &cg.shape {
                CopperGraphicShape::Segment { start, end, width } => {
                    let r = ceil_half_i64(width.0.max(0)).saturating_add(req);
                    obstacles.push(circumscribed_capsule(*start, *end, r));
                }
                CopperGraphicShape::Polygon(poly) => {
                    if let Some(contour) = polygon_to_ccw_contour(poly) {
                        let shapes = vec![vec![contour]];
                        match offset_shapes_outward_conservative(&shapes, req) {
                            Ok(halo) if !halo.is_empty() => cg_poly_halos.push(halo),
                            Ok(_) => {}
                            Err(err) => cg_offset_err = Some(err),
                        }
                    }
                }
            }
        });
    }
    if let Some(err) = cg_offset_err {
        return Err(err);
    }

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
        let other_drill_r = (via.drill.0 + 1) / 2;
        let min_h2h = drill_r
            .saturating_add(other_drill_r)
            .saturating_add(min_hole_to_hole);
        if via.net == net_id {
            let cull_r = circumscribed_radius(min_h2h, CIRCLE_SIDES).saturating_add(1);
            let v_bb = IntBbox {
                min_x: via.position.x.0,
                min_y: via.position.y.0,
                max_x: via.position.x.0,
                max_y: via.position.y.0,
            };
            if v_bb.expand(cull_r).intersects(area_bb) {
                obstacles.push(circumscribed_circle(via.position, min_h2h));
            }
        } else {
            let other_r = (via.diameter.max(via.drill).0 + 1) / 2;
            let cu_r = other_r
                .saturating_add(
                    net_clearances
                        .effective_clearance(Some(net_id), Some(via.net))
                        .0,
                )
                .saturating_add(via_r);
            let hole_r = if min_hole_clr > 0 {
                (drill_r.saturating_add(other_r))
                    .max(via_r.saturating_add(other_drill_r))
                    .saturating_add(min_hole_clr)
            } else {
                0
            };
            let total_r = cu_r.max(hole_r).max(min_h2h);
            let cull_r = circumscribed_radius(total_r, CIRCLE_SIDES).saturating_add(2);
            let v_bb = IntBbox {
                min_x: via.position.x.0,
                min_y: via.position.y.0,
                max_x: via.position.x.0,
                max_y: via.position.y.0,
            };
            if v_bb.expand(cull_r).intersects(area_bb) {
                obstacles.push(circumscribed_circle(via.position, total_r));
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
    let mut pad_offset_err: Option<PourError> = None;
    legality.pad_tree().query(pad_query, |pi| {
        if pad_offset_err.is_some() {
            return;
        }
        let pad = &board.pads[pi as usize];
        if pad.net == Some(net_id) {
            if let Some(drill) = pad.drill {
                let extra = drill_r.saturating_add(min_hole_to_hole);
                obstacles.push(circumscribed_pad_drill_halo(pad, drill, extra));
            } else if !board.allows_via_in_pad(
                pad,
                legality.is_exposed_thermal_pad(pi as usize),
                None,
            ) && let Err(err) =
                push_pad_halo(pad, via_r, &mut obstacles, &mut cg_poly_halos)
            {
                pad_offset_err = Some(err);
            }
        } else {
            let clr = board.effective_pad_clearance(pad, Some(net_id)).0;
            let cu_req = clr.saturating_add(via_r);
            let hole_pad_req = if min_hole_clr > 0 {
                min_hole_clr.saturating_add(drill_r)
            } else {
                0
            };
            let req = cu_req.max(hole_pad_req);
            if let Err(err) = push_pad_halo(pad, req, &mut obstacles, &mut cg_poly_halos) {
                pad_offset_err = Some(err);
                return;
            }
            if let Some(drill) = pad.drill {
                let mut drill_clr = clr.max(min_hole_clr);
                if pad.is_npth_oval_slot() {
                    drill_clr = drill_clr.max(board.rules.edge_clearance.0);
                }
                let r_cu_drill = drill_clr.saturating_add(via_r);
                let r_h2h = drill_r.saturating_add(min_hole_to_hole);
                obstacles.push(circumscribed_pad_drill_halo(
                    pad,
                    drill,
                    r_cu_drill.max(r_h2h),
                ));
            }
        }
    });
    if let Some(err) = pad_offset_err {
        return Err(err);
    }

    if !obstacles.is_empty() {
        region = difference_with_contours(&region, &obstacles);
    }
    for halo in &cg_poly_halos {
        if region.is_empty() {
            break;
        }
        region = difference_shapes(&region, halo);
    }

    Ok(region)
}

/// Shared per-net stitching state across Phase A (spanning forest) and Phase B (island rescue).
struct StitchSession<'a> {
    board: &'a Board,
    net_id: NetId,
    ctx: &'a PourContext,
    tracks: &'a [Track],
    config: &'a PourPipelineConfig,
    islands: &'a [NetIslandRef<'a>],
    analysis: &'a NetComponentAnalysis,
    island_shapes: &'a [Option<IntShapes<i64>>],
    island_bboxes: &'a [Option<Rect>],
    vias: &'a mut Vec<Via>,
    dynamic: DynamicCopperIndex,
    comp_uf: UnionFind,
    comp_is_live: Vec<bool>,
    outcome: StitchOutcome,
}

impl StitchSession<'_> {
    /// Record a newly placed stitching via and merge all components whose islands contain `pt`.
    fn place_stitch_via(&mut self, pt: Point) -> bool {
        if !self.ctx.legality.is_via_legal_indexed(
            self.board,
            self.net_id,
            pt,
            self.tracks,
            self.vias,
            &self.dynamic,
            0,
        ) {
            return false;
        }
        let Some(via) = make_through_via(self.board, self.net_id, pt) else {
            return false;
        };
        let vi = self.vias.len();
        self.vias.push(via);
        self.dynamic.push_via(vi, &self.vias[vi]);
        self.outcome.placed_vias += 1;

        // Merge every component whose island contains `pt` (handles N-layer simultaneously).
        let mut first_comp: Option<usize> = None;
        for (idx, isl) in self.islands.iter().enumerate() {
            if isl.polygon.contains_point(pt) {
                let c = self.analysis.island_comp[idx];
                if let Some(fc) = first_comp {
                    if let Some((kept, absorbed)) = self.comp_uf.union(fc, c) {
                        self.comp_is_live[kept] |= self.comp_is_live[absorbed];
                    }
                } else {
                    first_comp = Some(c);
                }
            }
        }
        true
    }
}

/// Phase A: Minimum-via spanning forest unifying pad-bearing components.
fn run_phase_a_spanning_forest(session: &mut StitchSession<'_>) -> Result<(), PourError> {
    struct RawOverlap {
        comp_a: usize,
        comp_b: usize,
        overlap: IntShapes<i64>,
    }

    let mut raw_overlaps: Vec<RawOverlap> = Vec::new();
    for i in 0..session.islands.len() {
        let (Some(sh_a), Some(bb_a)) = (&session.island_shapes[i], session.island_bboxes[i]) else {
            continue;
        };
        let ca = session.analysis.island_comp[i];
        for j in 0..i {
            if session.islands[i].layer == session.islands[j].layer {
                continue;
            }
            let cb = session.analysis.island_comp[j];
            if ca == cb {
                continue;
            }
            let (Some(sh_b), Some(bb_b)) = (&session.island_shapes[j], session.island_bboxes[j])
            else {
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

    if raw_overlaps.is_empty() {
        return Ok(());
    }

    let overlap_slices: Vec<IntShapes<i64>> =
        raw_overlaps.iter().map(|r| r.overlap.clone()).collect();
    let phase_a_area = union_all_shapes(&overlap_slices);
    let phase_a_legal = legal_via_region_for_area(
        session.board,
        session.net_id,
        &phase_a_area,
        &session.ctx.via_substrate,
        &session.ctx.legality,
        &session.dynamic,
        session.tracks,
        session.vias,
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
        .saturating_mul(session.analysis.component_count.saturating_add(1));
    for _ in 0..max_phase_a_rounds {
        let mut live_roots: Vec<usize> = Vec::new();
        for c in 0..session.analysis.component_count {
            let r = session.comp_uf.find(c);
            if session.comp_is_live[r] && !live_roots.contains(&r) {
                live_roots.push(r);
            }
        }
        if live_roots.len() < 2 {
            break;
        }

        // Build adjacency over current component roots.
        let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); session.analysis.component_count];
        for (ei, edge) in edges.iter().enumerate() {
            let ra = session.comp_uf.find(edge.comp_a);
            let rb = session.comp_uf.find(edge.comp_b);
            if ra != rb {
                adj[ra].push((rb, ei));
                adj[rb].push((ra, ei));
            }
        }

        // Find shortest-hop path connecting any two distinct live roots.
        let mut best_path: Option<(usize, f64, Vec<usize>)> = None;
        for &start in &live_roots {
            let mut dist = vec![usize::MAX; session.analysis.component_count];
            let mut prev_node = vec![usize::MAX; session.analysis.component_count];
            let mut prev_edge = vec![usize::MAX; session.analysis.component_count];
            let mut q = VecDeque::new();
            dist[start] = 0;
            q.push_back(start);

            while let Some(u) = q.pop_front() {
                if u != start && session.comp_is_live[u] {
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
                        Some((bh, bm, _)) => hops < *bh || (hops == *bh && min_margin > *bm),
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
            if !session.place_stitch_via(edges[ei].point) {
                failed_edges.push(ei);
            }
        }
        if !failed_edges.is_empty() {
            let mut to_remove: Vec<usize> = Vec::new();
            for ei in failed_edges {
                let raw_idx = edges[ei].raw_idx;
                let recomputed = legal_via_region_for_area(
                    session.board,
                    session.net_id,
                    &raw_overlaps[raw_idx].overlap,
                    &session.ctx.via_substrate,
                    &session.ctx.legality,
                    &session.dynamic,
                    session.tracks,
                    session.vias,
                )?;
                if let Some((pt, margin)) = max_margin_interior_point(&recomputed)
                    && session.ctx.legality.is_via_legal_indexed(
                        session.board,
                        session.net_id,
                        pt,
                        session.tracks,
                        session.vias,
                        &session.dynamic,
                        0,
                    )
                    && make_through_via(session.board, session.net_id, pt).is_some()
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

    Ok(())
}

/// Phase B: Rescue & multi-stitch large padless Dead Copper islands in a fixpoint loop.
fn run_phase_b_rescue_fixpoint(session: &mut StitchSession<'_>) -> Result<(), PourError> {
    let drill_overlap_r = session
        .board
        .effective_via_drill(session.net_id)
        .0
        .saturating_add(session.board.rules.effective_min_hole_to_hole().0.max(0))
        .max(1);
    let mut dead_indices: Vec<usize> = (0..session.islands.len())
        .filter(|&i| {
            let r = session.comp_uf.find(session.analysis.island_comp[i]);
            !session.comp_is_live[r]
                && session.islands[i].area_nm2 >= session.config.min_rescue_island_area_nm2
        })
        .collect();

    // Deterministic order: largest area first, then layer, then bbox origin.
    dead_indices.sort_by_key(|&i| {
        let bb = session.island_bboxes[i].map(|r| (r.min.x, r.min.y));
        (
            Reverse(session.islands[i].area_nm2),
            session.islands[i].layer,
            bb,
        )
    });

    let spacing = session.config.island_stitch_spacing_nm.max(drill_overlap_r);

    for _ in 0..dead_indices.len() {
        let mut rescued_in_pass = 0usize;

        for &i in &dead_indices {
            let r = session.comp_uf.find(session.analysis.island_comp[i]);
            if session.comp_is_live[r] {
                continue;
            }
            let (Some(sh_dead), Some(bb_dead)) =
                (&session.island_shapes[i], session.island_bboxes[i])
            else {
                continue;
            };

            // Batch-union all live islands on opposite layers that overlap this dead island's bbox.
            let mut live_overlaps: Vec<IntShapes<i64>> = Vec::new();
            for j in 0..session.islands.len() {
                if session.islands[j].layer == session.islands[i].layer {
                    continue;
                }
                let rj = session.comp_uf.find(session.analysis.island_comp[j]);
                if !session.comp_is_live[rj] {
                    continue;
                }
                let (Some(sh_live), Some(bb_live)) =
                    (&session.island_shapes[j], session.island_bboxes[j])
                else {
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
                session.board,
                session.net_id,
                &live_opposite,
                &session.ctx.via_substrate,
                &session.ctx.legality,
                &session.dynamic,
                session.tracks,
                session.vias,
            )?;
            let mut vias_for_island = 0usize;

            while let Some((pt, _margin)) = max_margin_interior_point(&candidate_region) {
                if !session.place_stitch_via(pt) {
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
                session.outcome.rescued_islands += 1;
                rescued_in_pass += 1;
            }
        }

        if rescued_in_pass == 0 {
            break;
        }
    }

    Ok(())
}

/// Phase C: Stitch pre-union single-pad isolated thermal-relief islands on layers enforcing
/// `min_resolved_spokes > 0`.
///
/// In KiCad 10 (`DRC_TEST_PROVIDER_ZONE_CONNECTIONS`), a pour island on layer `L` that touches
/// only a single same-net pad (and zero other pads, vias, or tracks on `L`) triggers
/// `starved_thermal` (`N spokes connected to isolated island`) even when the pad is connected to
/// the net on another layer. Placing one **Stitching Via** inside the island into an opposite-layer
/// live pour ties the island to the main net on `L`.
fn run_phase_c_single_pad_island_stitch(
    session: &mut StitchSession<'_>,
    isolated_thermal_islands: &[crate::IsolatedThermalIsland],
) -> Result<(), PourError> {
    let eps = pcb_core::Nm(crate::connectivity::CONTACT_EPS_NM.ceil() as i64);
    for isl in isolated_thermal_islands {
        if isl.net != session.net_id {
            continue;
        }
        let layer_iso = isl.layer;
        let poly = &isl.polygon;
        let Some(bb_iso) = poly.bbox() else {
            continue;
        };
        // Skip islands that Phase A or Phase B already stitched in this session.
        let indexed_iso = pcb_core::spatial::IndexedFilledPolygon::new(poly);
        let already_stitched = session.vias.iter().any(|v| {
            let vbb = crate::connectivity::via_connectivity_bbox(v, eps);
            v.net == session.net_id
                && v.spans_layer(layer_iso)
                && vbb.intersects(bb_iso)
                && crate::connectivity::via_touches_zone_poly(v, vbb, layer_iso, &indexed_iso)
        });
        if already_stitched {
            continue;
        }
        let Some(sh_iso_single) = filled_polygon_to_int_shape(poly) else {
            continue;
        };
        let sh_iso: IntShapes<i64> = vec![sh_iso_single];

        let mut live_overlaps: Vec<IntShapes<i64>> = Vec::new();
        for (j, other) in session.islands.iter().enumerate() {
            if other.layer == layer_iso {
                continue;
            }
            let rj = session.comp_uf.find(session.analysis.island_comp[j]);
            if !session.comp_is_live[rj] {
                continue;
            }
            let (Some(sh_live), Some(bb_live)) =
                (&session.island_shapes[j], session.island_bboxes[j])
            else {
                continue;
            };
            if !bb_iso.intersects(bb_live) {
                continue;
            }
            let ov = intersect_shapes(&sh_iso, sh_live);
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

        let candidate_region = legal_via_region_for_area(
            session.board,
            session.net_id,
            &live_opposite,
            &session.ctx.via_substrate,
            &session.ctx.legality,
            &session.dynamic,
            session.tracks,
            session.vias,
        )?;
        if let Some((pt, _margin)) = max_margin_interior_point(&candidate_region) {
            let _ = session.place_stitch_via(pt);
        }
    }

    Ok(())
}

/// Collect unique copper islands for `net_id` from `pour.zones` (and optionally pruned
/// `pour.dead_copper` islands).
fn collect_net_islands<'a>(
    pour: &'a PourResult,
    net_id: NetId,
    include_pruned_dead: bool,
) -> Vec<NetIslandRef<'a>> {
    let mut islands = Vec::new();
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
    if include_pruned_dead {
        for dc in &pour.dead_copper {
            if dc.net == net_id && dc.pruned && dc.polygon.is_valid() {
                islands.push(NetIslandRef {
                    layer: dc.layer,
                    polygon: &dc.polygon,
                    area_nm2: dc.area_nm2,
                });
            }
        }
    }
    islands
}

/// Build a [`StitchSession`] over `islands` and invoke `f`.
#[expect(
    clippy::too_many_arguments,
    reason = "shared session setup across Phase A/B/C and standalone Phase C stitching"
)]
fn run_with_stitch_session<F>(
    board: &Board,
    net_id: NetId,
    ctx: &PourContext,
    tracks: &[Track],
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
    islands: &[NetIslandRef<'_>],
    analysis: &NetComponentAnalysis,
    f: F,
) -> Result<StitchOutcome, PourError>
where
    F: FnOnce(&mut StitchSession<'_>) -> Result<(), PourError>,
{
    let island_shapes: Vec<Option<IntShapes<i64>>> = islands
        .iter()
        .map(|isl| filled_polygon_to_int_shape(isl.polygon).map(|s| vec![s]))
        .collect();
    let island_bboxes: Vec<Option<pcb_core::Rect>> =
        islands.iter().map(|isl| isl.polygon.bbox()).collect();
    let comp_uf = UnionFind::new(analysis.component_count);
    let comp_is_live: Vec<bool> = analysis.comp_has_pad.clone();
    let dynamic = DynamicCopperIndex::new(board, tracks, vias);

    let mut session = StitchSession {
        board,
        net_id,
        ctx,
        tracks,
        config,
        islands,
        analysis,
        island_shapes: &island_shapes,
        island_bboxes: &island_bboxes,
        vias,
        dynamic,
        comp_uf,
        comp_is_live,
        outcome: StitchOutcome::default(),
    };
    f(&mut session)?;
    Ok(session.outcome)
}

/// Standalone Phase C stitching pass for isolated single-pad thermal islands of `net_id`,
/// used by `recover_starved_thermals` without re-running Phase B multi-stitching.
pub(crate) fn stitch_isolated_thermal_islands(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    ctx: &PourContext,
    tracks: &[Track],
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
) -> Result<usize, PourError> {
    if board.layers.len() < 2
        || !pour
            .isolated_thermal_islands
            .iter()
            .any(|isl| isl.net == net_id)
    {
        return Ok(0);
    }
    let islands = collect_net_islands(pour, net_id, false);
    if islands.len() < 2 {
        return Ok(0);
    }
    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    let outcome = run_with_stitch_session(
        board,
        net_id,
        ctx,
        tracks,
        vias,
        config,
        &islands,
        &analysis,
        |session| run_phase_c_single_pad_island_stitch(session, &pour.isolated_thermal_islands),
    )?;
    Ok(outcome.placed_vias)
}

/// Run Phase A (minimum-via spanning forest unifying pad-bearing components), Phase B
/// (rescue and multi-stitch padless **Dead Copper** islands `>= min_rescue_island_area_nm2`
/// at `island_stitch_spacing_nm` min spacing with 1-via fallback), and Phase C (stitch
/// single-pad isolated thermal islands when `min_resolved_spokes > 0`) for `net_id`.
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

    let islands = collect_net_islands(pour, net_id, true);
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

    let has_isolated_thermal_islands = pour
        .isolated_thermal_islands
        .iter()
        .any(|isl| isl.net == net_id);

    if !has_multi_pad_comps && !has_large_dead_islands && !has_isolated_thermal_islands {
        return Ok(StitchOutcome::default());
    }

    run_with_stitch_session(
        board,
        net_id,
        ctx,
        tracks,
        vias,
        config,
        &islands,
        &analysis,
        |session| {
            if has_multi_pad_comps {
                run_phase_a_spanning_forest(session)?;
            }
            run_phase_b_rescue_fixpoint(session)?;
            if has_isolated_thermal_islands {
                run_phase_c_single_pad_island_stitch(session, &pour.isolated_thermal_islands)?;
            }
            Ok(())
        },
    )
}

#[cfg(test)]
mod tests;
