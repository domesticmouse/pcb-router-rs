//! Strict zero-slack (`actual >= required`) `pcb_core::distance` narrowphase legality checks.
//!
//! Enforces every static hard-blocked rule (ADR-0015 / #170):
//! - **Signed Board Margin** (`edge_clearance` on outer `Edge.Cuts` and interior cutouts)
//! - Typed **Keepouts** (`restrictions.tracks` for tracks; `restrictions.vias` for vias)
//! - Foreign and unconnected (`net: None`) pads (**SMD**, **THT**, **NPTH**) on shared layers
//! - **Drill Overlap** against all drilled pads (**THT**/**NPTH**, any net, full stackup)
//!   and overlapping-span locked vias
//! - Same-net **SMD** via-in-pad gating (`!board.rules.allow_via_in_pad`)
//! - Locked / non-ripup seed tracks, vias, and filled zones

use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_indexed_board_margin_closest_nm, point_to_indexed_filled_polygon_closest_within_nm,
    point_to_indexed_polygon_closest_within_nm, point_to_keepout_distance_nm,
    point_to_outline_margin_nm, point_to_pad_distance_nm, point_to_pad_drill_distance_nm,
    point_to_pad_drill_signed_margin_nm, point_to_polygon_distance_nm,
    point_to_segment_distance_nm, segment_to_indexed_filled_polygon_closest_within_nm,
    segment_to_indexed_polygon_closest_within_nm, segment_to_keepout_distance_nm,
    segment_to_outline_margin_nm, segment_to_pad_distance_nm, segment_to_pad_drill_distance_nm,
    segment_to_polygon_distance_nm, segment_to_segment_distance_nm,
    via_drill_to_pad_drill_separation_nm,
};
use pcb_core::spatial::IndexedPolygon;
use pcb_core::{CopperGraphicShape, NetId, Nm, Point, Rect, Segment};

use crate::spatial::StaticIndex;

/// Reason a candidate track segment or via failed static narrowphase legality.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum StaticBlocker {
    /// Violated outer `Edge.Cuts` **Signed Board Margin** (`edge_clearance`).
    BoardEdge,
    /// Violated interior cutout `index` **Signed Board Margin** (`edge_clearance`).
    Cutout(usize),
    /// Intruded into **Keepout** `index` on a restricted layer.
    Keepout(usize),
    /// Violated copper **Edge-to-Edge Clearance** to foreign/unconnected pad `index`.
    Pad(usize),
    /// Violated **Drill Overlap** with drilled pad `index` (**THT** or **NPTH**).
    DrillOverlapPad(usize),
    /// Violated `!board.rules.allow_via_in_pad` against same-net **SMD** pad `index`.
    ViaInPad(usize),
    /// Violated copper clearance to foreign locked/non-ripup seed track `index`.
    LockedTrack(usize),
    /// Violated copper clearance to foreign locked/non-ripup seed via `index`.
    LockedVia(usize),
    /// Violated **Drill Overlap** with overlapping-span locked/non-ripup seed via `index`.
    DrillOverlapLockedVia(usize),
    /// Violated copper clearance to foreign locked filled zone island `index`.
    LockedZone(usize),
    /// Violated copper or hole clearance to fixed netless **Copper Graphic** `index`.
    CopperGraphic(usize),
}

/// Lightweight always-on narrowphase telemetry counters (ADR-0015 / #179).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct NarrowphaseCounters {
    /// Number of `AabbTree` broadphase queries executed.
    pub aabb_queries: u64,
    /// Number of exact `pcb_core::distance` narrowphase evaluations executed.
    pub dist_calls: u64,
}

/// Check outer `Edge.Cuts` and interior cutout **Signed Board Margin** for a segment.
fn check_segment_board_margin(
    static_idx: &StaticIndex<'_>,
    seg: Segment,
    sbb: Rect,
    half_w: f64,
    half_w_ceil: i64,
    counters: &mut NarrowphaseCounters,
) -> Result<(), StaticBlocker> {
    let board = static_idx.board();
    let edge_clr = board.rules.edge_clearance.0;
    let edge_req = edge_clr as f64 + half_w;
    let edge_req_ceil = edge_clr.saturating_add(half_w_ceil).saturating_add(1);

    // 1. Outer outline check.
    if let Some(outline_poly) = static_idx.outline_poly() {
        let poly = outline_poly.polygon();
        if !poly.contains_point(seg.start) || !poly.contains_point(seg.end) {
            return Err(StaticBlocker::BoardEdge);
        }
        counters.dist_calls += 1;
        if segment_within_polygon_boundary(seg, outline_poly, edge_req) {
            return Err(StaticBlocker::BoardEdge);
        }
    } else {
        let inner_min_x = board.outline.min.x.0.saturating_add(edge_req_ceil);
        let inner_max_x = board.outline.max.x.0.saturating_sub(edge_req_ceil);
        let inner_min_y = board.outline.min.y.0.saturating_add(edge_req_ceil);
        let inner_max_y = board.outline.max.y.0.saturating_sub(edge_req_ceil);
        if sbb.min.x.0 < inner_min_x
            || sbb.max.x.0 > inner_max_x
            || sbb.min.y.0 < inner_min_y
            || sbb.max.y.0 > inner_max_y
        {
            counters.dist_calls += 1;
            if segment_to_outline_margin_nm(seg, board.outline) < edge_req {
                return Err(StaticBlocker::BoardEdge);
            }
        }
    }

    // 2. Interior cutouts (pruned by cutout_tree BVH).
    if !static_idx.cutout_tree().is_empty() {
        counters.aabb_queries += 1;
        let q = sbb.expand_saturating(Nm(edge_req_ceil));
        let mut blocked = None;
        let _ = static_idx.cutout_tree().query_while(q, |ci_u32| {
            let ci = ci_u32 as usize;
            let cutout = &static_idx.cutout_polys()[ci];
            counters.dist_calls += 1;
            if let Some(cp) = segment_to_indexed_polygon_closest_within_nm(seg, cutout, edge_req)
                && cp.distance_nm < edge_req
            {
                blocked = Some(StaticBlocker::Cutout(ci));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    let drill_tree = static_idx.drill_tree();
    if !drill_tree.is_empty() {
        let q_slot = sbb.expand_saturating(Nm(edge_req_ceil));
        let mut slot_hit = Ok(());
        let _ = drill_tree.query_while(q_slot, |pi_u32| {
            let pad = &board.pads[pi_u32 as usize];
            if !pad.is_npth_oval_slot() {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            if segment_to_pad_drill_distance_nm(seg, pad).is_some_and(|d| d < edge_req) {
                slot_hit = Err(StaticBlocker::BoardEdge);
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        slot_hit?;
    }

    Ok(())
}

/// Returns `true` if `seg` comes strictly closer than `threshold` to any perimeter edge of `poly`.
fn segment_within_polygon_boundary(
    seg: Segment,
    poly: &IndexedPolygon<'_>,
    threshold: f64,
) -> bool {
    let mut hit = false;
    let pad = Nm((threshold.ceil() as i64).max(0).saturating_add(2));
    let q = seg.bbox().expand(pad);
    let _ = poly.query_edges_while(q, |edge| {
        if segment_to_segment_distance_nm(seg, edge) < threshold {
            hit = true;
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    });
    hit
}

/// Check outer `Edge.Cuts` and interior cutout **Signed Board Margin** for a via center.
fn check_via_board_margin(
    static_idx: &StaticIndex<'_>,
    pos: Point,
    via_radius: f64,
    via_radius_ceil: i64,
    counters: &mut NarrowphaseCounters,
) -> Result<(), StaticBlocker> {
    let board = static_idx.board();
    let edge_clr = board.rules.edge_clearance.0;
    let edge_req = edge_clr as f64 + via_radius;
    let edge_req_ceil = edge_clr.saturating_add(via_radius_ceil).saturating_add(1);

    if let Some(outline_poly) = static_idx.outline_poly() {
        counters.dist_calls += 1;
        let margin = point_to_indexed_board_margin_closest_nm(pos, board, Some(outline_poly), &[]);
        if margin.margin_nm < edge_req {
            return Err(StaticBlocker::BoardEdge);
        }
    } else {
        let inner_min_x = board.outline.min.x.0.saturating_add(edge_req_ceil);
        let inner_max_x = board.outline.max.x.0.saturating_sub(edge_req_ceil);
        let inner_min_y = board.outline.min.y.0.saturating_add(edge_req_ceil);
        let inner_max_y = board.outline.max.y.0.saturating_sub(edge_req_ceil);
        if pos.x.0 < inner_min_x
            || pos.x.0 > inner_max_x
            || pos.y.0 < inner_min_y
            || pos.y.0 > inner_max_y
        {
            counters.dist_calls += 1;
            if point_to_outline_margin_nm(pos, board.outline) < edge_req {
                return Err(StaticBlocker::BoardEdge);
            }
        }
    }

    if !static_idx.cutout_tree().is_empty() {
        counters.aabb_queries += 1;
        let q = Rect::new(pos, pos).expand_saturating(Nm(edge_req_ceil));
        let mut blocked = None;
        let _ = static_idx.cutout_tree().query_while(q, |ci_u32| {
            let ci = ci_u32 as usize;
            let cutout = &static_idx.cutout_polys()[ci];
            counters.dist_calls += 1;
            if let Some(cp) = point_to_indexed_polygon_closest_within_nm(pos, cutout, edge_req)
                && cp.distance_nm < edge_req
            {
                blocked = Some(StaticBlocker::Cutout(ci));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    let drill_tree = static_idx.drill_tree();
    if !drill_tree.is_empty() {
        let q_slot = Rect::new(pos, pos).expand_saturating(Nm(edge_req_ceil));
        let mut slot_hit = Ok(());
        let _ = drill_tree.query_while(q_slot, |pi_u32| {
            let pad = &board.pads[pi_u32 as usize];
            if !pad.is_npth_oval_slot() {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            if point_to_pad_drill_signed_margin_nm(pos, pad).is_some_and(|m| m < edge_req) {
                slot_hit = Err(StaticBlocker::BoardEdge);
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        slot_hit?;
    }

    Ok(())
}

/// Evaluate all static hard-block legality rules for a candidate track segment on `layer_idx`,
/// recording broadphase and distance telemetry in `counters`.
///
/// Enforces strict zero-slack `actual >= required` checks across **Signed Board Margin**,
/// track **Keepouts**, foreign/unconnected pads (**SMD**, **THT**, **NPTH**), and locked
/// tracks, vias, and filled zones.
pub fn check_segment_static_counted(
    static_idx: &StaticIndex<'_>,
    seg: Segment,
    width: Nm,
    layer_idx: u8,
    net: NetId,
    counters: &mut NarrowphaseCounters,
) -> Result<(), StaticBlocker> {
    let board = static_idx.board();
    let li = layer_idx as usize;
    let half_w = width.half_f64();
    let half_w_ceil = (width.0.max(0) + 1) / 2;
    let sbb = seg.bbox();

    // 1. Signed Board Margin (outer outline & interior cutouts).
    check_segment_board_margin(static_idx, seg, sbb, half_w, half_w_ceil, counters)?;

    // 2. Track Keepouts on layer_idx.
    let ko_tree = &static_idx.keepout_trees()[li];
    if !ko_tree.is_empty() {
        counters.aabb_queries += 1;
        let q = sbb.expand_saturating(Nm(half_w_ceil + 1));
        let mut blocked = None;
        let _ = ko_tree.query_while(q, |ki_u32| {
            let ki = ki_u32 as usize;
            let ko = &board.keepouts[ki];
            if !ko.restrictions.tracks {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let dist = if let Some(ip) = &static_idx.keepout_polys()[ki]
                && ip.is_indexed()
            {
                segment_to_indexed_polygon_closest_within_nm(seg, ip, half_w)
                    .map_or(f64::INFINITY, |cp| cp.distance_nm)
            } else {
                segment_to_keepout_distance_nm(seg, ko)
            };
            if dist < half_w {
                blocked = Some(StaticBlocker::Keepout(ki));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    let clr_expand = half_w_ceil
        .saturating_add(static_idx.max_board_clearance_nm())
        .saturating_add(1);
    let q_clr = sbb.expand_saturating(Nm(clr_expand));
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;

    // 3. Foreign & unconnected pads (SMD, THT, NPTH) and unflashed drill barrels on layer_idx.
    let layer_id = board.layers[li].id;
    let pad_tree = &static_idx.pad_trees()[li];
    if !pad_tree.is_empty() {
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = pad_tree.query_while(q_clr, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];
            if pad.net == Some(net) {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let req = board.effective_pad_clearance(pad, Some(net)).0 as f64;
            if pad.layers.contains(layer_id) && segment_to_pad_distance_nm(seg, pad) - half_w < req
            {
                blocked = Some(StaticBlocker::Pad(pi));
                return ControlFlow::Break(());
            }
            if let Some(drill_dist) = segment_to_pad_drill_distance_nm(seg, pad) {
                let drill_req = req.max(min_hole_clr);
                if drill_dist - half_w < drill_req {
                    blocked = Some(StaticBlocker::Pad(pi));
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 3b. Fixed netless Copper Graphics on layer_idx.
    let cg_tree = &static_idx.copper_graphic_trees()[li];
    if !cg_tree.is_empty() {
        counters.aabb_queries += 1;
        let req = static_idx.effective_clearance_nm(Some(net), None) as f64;
        let poly_thresh = (half_w + req).max(0.0);
        let mut blocked = None;
        let _ = cg_tree.query_while(q_clr, |cgi_u32| {
            let cgi = cgi_u32 as usize;
            let cg = &board.copper_graphics[cgi];
            counters.dist_calls += 1;
            let actual = match &cg.shape {
                CopperGraphicShape::Segment { start, end, width } => {
                    segment_to_segment_distance_nm(seg, Segment::new(*start, *end))
                        - width.half_f64()
                        - half_w
                }
                CopperGraphicShape::Polygon(poly) => {
                    let dist = if let Some(ip) = &static_idx.copper_graphic_polys()[cgi]
                        && ip.is_indexed()
                    {
                        segment_to_indexed_polygon_closest_within_nm(seg, ip, poly_thresh)
                            .map_or(f64::INFINITY, |cp| cp.distance_nm)
                    } else {
                        segment_to_polygon_distance_nm(seg, poly)
                    };
                    dist - half_w
                }
            };
            if actual < req {
                blocked = Some(StaticBlocker::CopperGraphic(cgi));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 4. Foreign locked / non-ripup seed tracks on layer_idx.
    let lt_tree = &static_idx.locked_track_trees()[li];
    if !lt_tree.is_empty() {
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = lt_tree.query_while(q_clr, |ti_u32| {
            let ti = ti_u32 as usize;
            let lt = &static_idx.locked_tracks()[ti];
            if lt.track.net == net {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let req = static_idx.effective_clearance_nm(Some(net), Some(lt.track.net)) as f64;
            let actual = segment_to_segment_distance_nm(seg, lt.track.segment())
                - half_w
                - lt.track.width.half_f64();
            if actual < req {
                blocked = Some(StaticBlocker::LockedTrack(ti));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 5. Foreign locked / non-ripup seed vias spanning layer_idx.
    let lv_tree = static_idx.locked_via_tree();
    if !lv_tree.is_empty() {
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = lv_tree.query_while(q_clr, |vi_u32| {
            let vi = vi_u32 as usize;
            let lv = &static_idx.locked_vias()[vi];
            if lv.via.net == net || layer_idx < lv.lo || layer_idx > lv.hi {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let req = static_idx.effective_clearance_nm(Some(net), Some(lv.via.net)) as f64;
            let dist = point_to_segment_distance_nm(lv.via.position, seg);
            let actual = dist - half_w - lv.via.diameter.half_f64();
            let hole_violated =
                min_hole_clr > 0.0 && (dist - half_w - lv.via.drill.half_f64() < min_hole_clr);
            if actual < req || hole_violated {
                blocked = Some(StaticBlocker::LockedVia(vi));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 6. Foreign locked filled zones on layer_idx (if present).
    let lz_tree = &static_idx.locked_zone_trees()[li];
    if !lz_tree.is_empty() {
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = lz_tree.query_while(q_clr, |zi_u32| {
            let zi = zi_u32 as usize;
            let lz = &static_idx.locked_zones()[zi];
            if lz.net == net {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let req = static_idx
                .effective_clearance_nm(Some(net), Some(lz.net))
                .max(lz.clearance.map_or(0, |c| c.0)) as f64;
            let threshold = req + half_w;
            if let Some(cp) =
                segment_to_indexed_filled_polygon_closest_within_nm(seg, &lz.poly, threshold)
                && cp.distance_nm - half_w < req
            {
                blocked = Some(StaticBlocker::LockedZone(zi));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    Ok(())
}

/// Evaluate all static hard-block legality rules for a candidate track segment on `layer_idx`.
#[inline]
pub fn check_segment_static(
    static_idx: &StaticIndex<'_>,
    seg: Segment,
    width: Nm,
    layer_idx: u8,
    net: NetId,
) -> Result<(), StaticBlocker> {
    let mut counters = NarrowphaseCounters::default();
    check_segment_static_counted(static_idx, seg, width, layer_idx, net, &mut counters)
}

/// Returns `true` if the candidate track segment passes all static hard-block rules.
#[inline]
pub fn is_segment_statically_legal(
    static_idx: &StaticIndex<'_>,
    seg: Segment,
    width: Nm,
    layer_idx: u8,
    net: NetId,
) -> bool {
    check_segment_static(static_idx, seg, width, layer_idx, net).is_ok()
}

/// Evaluate all static hard-block legality rules for a candidate via at `pos` with inclusive
/// **Via Span** `lo_layer..=hi_layer`, recording telemetry in `counters`.
///
/// Enforces strict zero-slack `actual >= required` checks across **Signed Board Margin**,
/// via **Keepouts**, **Drill Overlap** against all drilled pads and overlapping-span locked
/// vias, foreign/unconnected pad copper clearance, same-net **SMD** via-in-pad gating, and
/// locked tracks, vias, and filled zones.
#[expect(clippy::too_many_arguments)]
pub fn check_via_static_counted(
    static_idx: &StaticIndex<'_>,
    pos: Point,
    diameter: Nm,
    drill: Nm,
    lo_layer: u8,
    hi_layer: u8,
    net: NetId,
    counters: &mut NarrowphaseCounters,
) -> Result<(), StaticBlocker> {
    let board = static_idx.board();
    let (lo, hi) = (lo_layer.min(hi_layer), lo_layer.max(hi_layer));
    let via_radius = diameter.half_f64();
    let via_radius_ceil = (diameter.0.max(0) + 1) / 2;
    let via_drill_radius = drill.half_f64();
    let via_drill_radius_ceil = (drill.0.max(0) + 1) / 2;
    let pos_rect = Rect::new(pos, pos);

    // 1. Signed Board Margin (outer outline & interior cutouts).
    check_via_board_margin(static_idx, pos, via_radius, via_radius_ceil, counters)?;

    // 2. Via Keepouts on any layer in lo..=hi.
    let q_via = pos_rect.expand_saturating(Nm(via_radius_ceil + 1));
    for li in (lo as usize)..=(hi as usize) {
        let ko_tree = &static_idx.keepout_trees()[li];
        if ko_tree.is_empty() {
            continue;
        }
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = ko_tree.query_while(q_via, |ki_u32| {
            let ki = ki_u32 as usize;
            let ko = &board.keepouts[ki];
            if !ko.restrictions.vias {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let dist = if let Some(ip) = &static_idx.keepout_polys()[ki]
                && ip.is_indexed()
            {
                point_to_indexed_polygon_closest_within_nm(pos, ip, via_radius)
                    .map_or(f64::INFINITY, |cp| cp.distance_nm)
            } else {
                point_to_keepout_distance_nm(pos, ko)
            };
            if dist < via_radius {
                blocked = Some(StaticBlocker::Keepout(ki));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 3. Drill Overlap & Hole-to-Hole Clearance against ALL drilled pads (THT & NPTH, any net, full stackup).
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let min_hole_to_hole_nm = board.rules.effective_min_hole_to_hole().0.max(0);
    let min_hole_to_hole = min_hole_to_hole_nm as f64;
    let drill_tree = static_idx.drill_tree();
    if !drill_tree.is_empty() {
        counters.aabb_queries += 1;
        let q_drill = pos_rect.expand_saturating(Nm(via_drill_radius_ceil
            .saturating_add(min_hole_to_hole_nm)
            .saturating_add(1)));
        let mut blocked = None;
        let _ = drill_tree.query_while(q_drill, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];
            if let Some((sep, _)) = via_drill_to_pad_drill_separation_nm(pos, drill, pad) {
                counters.dist_calls += 1;
                if sep < min_hole_to_hole {
                    blocked = Some(StaticBlocker::DrillOverlapPad(pi));
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    let clr_expand = via_radius_ceil
        .saturating_add(static_idx.max_board_clearance_nm())
        .saturating_add(1);
    let q_clr = pos_rect.expand_saturating(Nm(clr_expand));

    // 4. Pads on each spanned layer: foreign/unconnected clearance (flashed shape ∪ drill
    //    and unflashed drilled barrels), Hole-to-Copper Clearance, + same-net SMD via-in-pad.
    for li in (lo as usize)..=(hi as usize) {
        let layer_id = board.layers[li].id;
        let pad_tree = &static_idx.pad_trees()[li];
        if pad_tree.is_empty() {
            continue;
        }
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = pad_tree.query_while(q_clr, |pi_u32| {
            let pi = pi_u32 as usize;
            let pad = &board.pads[pi];
            if pad.net == Some(net) {
                if pad.is_smd()
                    && !board.allows_via_in_pad(pad, static_idx.is_exposed_thermal_pad(pi), None)
                {
                    counters.dist_calls += 1;
                    if point_to_pad_distance_nm(pos, pad) < via_radius {
                        blocked = Some(StaticBlocker::ViaInPad(pi));
                        return ControlFlow::Break(());
                    }
                }
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let req = board.effective_pad_clearance(pad, Some(net)).0 as f64;
            if pad.layers.contains(layer_id) {
                let shape_d = point_to_pad_distance_nm(pos, pad);
                if shape_d - via_radius < req
                    || (min_hole_clr > 0.0 && shape_d - via_drill_radius < min_hole_clr)
                {
                    blocked = Some(StaticBlocker::Pad(pi));
                    return ControlFlow::Break(());
                }
            }
            if let Some(drill_dist) = point_to_pad_drill_distance_nm(pos, pad) {
                let drill_req = req.max(min_hole_clr);
                if drill_dist - via_radius < drill_req {
                    blocked = Some(StaticBlocker::Pad(pi));
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 4b. Fixed netless Copper Graphics on each spanned layer (copper + Hole-to-Copper Clearance).
    let cg_cu_req = static_idx.effective_clearance_nm(Some(net), None) as f64;
    let cg_thresh = (via_radius + cg_cu_req)
        .max(via_drill_radius + min_hole_clr)
        .max(0.0);
    for li in (lo as usize)..=(hi as usize) {
        let cg_tree = &static_idx.copper_graphic_trees()[li];
        if cg_tree.is_empty() {
            continue;
        }
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = cg_tree.query_while(q_clr, |cgi_u32| {
            let cgi = cgi_u32 as usize;
            let cg = &board.copper_graphics[cgi];
            counters.dist_calls += 1;
            let dist_edge = match &cg.shape {
                CopperGraphicShape::Segment { start, end, width } => {
                    point_to_segment_distance_nm(pos, Segment::new(*start, *end)) - width.half_f64()
                }
                CopperGraphicShape::Polygon(poly) => {
                    if let Some(ip) = &static_idx.copper_graphic_polys()[cgi]
                        && ip.is_indexed()
                    {
                        point_to_indexed_polygon_closest_within_nm(pos, ip, cg_thresh)
                            .map_or(f64::INFINITY, |cp| cp.distance_nm)
                    } else {
                        point_to_polygon_distance_nm(pos, poly)
                    }
                }
            };
            if dist_edge - via_radius < cg_cu_req
                || (min_hole_clr > 0.0 && dist_edge - via_drill_radius < min_hole_clr)
            {
                blocked = Some(StaticBlocker::CopperGraphic(cgi));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 5. Foreign locked / non-ripup seed tracks on each spanned layer.
    for li in (lo as usize)..=(hi as usize) {
        let lt_tree = &static_idx.locked_track_trees()[li];
        if lt_tree.is_empty() {
            continue;
        }
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = lt_tree.query_while(q_clr, |ti_u32| {
            let ti = ti_u32 as usize;
            let lt = &static_idx.locked_tracks()[ti];
            if lt.track.net == net {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let req = static_idx.effective_clearance_nm(Some(net), Some(lt.track.net)) as f64;
            let dist = point_to_segment_distance_nm(pos, lt.track.segment());
            let lt_hw = lt.track.width.half_f64();
            let actual = dist - via_radius - lt_hw;
            let hole_violated =
                min_hole_clr > 0.0 && (dist - via_drill_radius - lt_hw < min_hole_clr);
            if actual < req || hole_violated {
                blocked = Some(StaticBlocker::LockedTrack(ti));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 6. Locked / non-ripup seed vias with overlapping Via Spans.
    let lv_tree = static_idx.locked_via_tree();
    if !lv_tree.is_empty() {
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = lv_tree.query_while(q_clr, |vi_u32| {
            let vi = vi_u32 as usize;
            let lv = &static_idx.locked_vias()[vi];
            if hi < lv.lo || lo > lv.hi {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let center_dist = pos.distance_nm(lv.via.position);
            let min_drill_sep = via_drill_radius + lv.via.drill.half_f64() + min_hole_to_hole;
            if center_dist < min_drill_sep {
                blocked = Some(StaticBlocker::DrillOverlapLockedVia(vi));
                return ControlFlow::Break(());
            }
            if lv.via.net != net {
                let req = static_idx.effective_clearance_nm(Some(net), Some(lv.via.net)) as f64;
                let actual = center_dist - via_radius - lv.via.diameter.half_f64();
                let hole_violated = min_hole_clr > 0.0
                    && ((center_dist - via_drill_radius - lv.via.diameter.half_f64())
                        .min(center_dist - via_radius - lv.via.drill.half_f64())
                        < min_hole_clr);
                if actual < req || hole_violated {
                    blocked = Some(StaticBlocker::LockedVia(vi));
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    // 7. Foreign locked filled zones on each spanned layer (if present).
    for li in (lo as usize)..=(hi as usize) {
        let lz_tree = &static_idx.locked_zone_trees()[li];
        if lz_tree.is_empty() {
            continue;
        }
        counters.aabb_queries += 1;
        let mut blocked = None;
        let _ = lz_tree.query_while(q_clr, |zi_u32| {
            let zi = zi_u32 as usize;
            let lz = &static_idx.locked_zones()[zi];
            if lz.net == net {
                return ControlFlow::Continue(());
            }
            counters.dist_calls += 1;
            let req = static_idx
                .effective_clearance_nm(Some(net), Some(lz.net))
                .max(lz.clearance.map_or(0, |c| c.0)) as f64;
            let threshold = (req + via_radius).max(min_hole_clr + via_drill_radius);
            if let Some(cp) =
                point_to_indexed_filled_polygon_closest_within_nm(pos, &lz.poly, threshold)
                && (cp.distance_nm - via_radius < req
                    || (min_hole_clr > 0.0 && cp.distance_nm - via_drill_radius < min_hole_clr))
            {
                blocked = Some(StaticBlocker::LockedZone(zi));
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(b) = blocked {
            return Err(b);
        }
    }

    Ok(())
}

/// Evaluate all static hard-block legality rules for a candidate via at `pos` with inclusive
/// **Via Span** `lo_layer..=hi_layer`.
#[inline]
pub fn check_via_static(
    static_idx: &StaticIndex<'_>,
    pos: Point,
    diameter: Nm,
    drill: Nm,
    lo_layer: u8,
    hi_layer: u8,
    net: NetId,
) -> Result<(), StaticBlocker> {
    let mut counters = NarrowphaseCounters::default();
    check_via_static_counted(
        static_idx,
        pos,
        diameter,
        drill,
        lo_layer,
        hi_layer,
        net,
        &mut counters,
    )
}

/// Returns `true` if the candidate via passes all static hard-block rules.
#[inline]
pub fn is_via_statically_legal(
    static_idx: &StaticIndex<'_>,
    pos: Point,
    diameter: Nm,
    drill: Nm,
    lo_layer: u8,
    hi_layer: u8,
    net: NetId,
) -> bool {
    check_via_static(static_idx, pos, diameter, drill, lo_layer, hi_layer, net).is_ok()
}

/// Returns `true` if `pos` is the exact center of a same-net **Through-Hole Pad (THT)**,
/// which provides a free inter-layer transition without synthesizing a via (ADR-0015 / #170).
pub fn has_same_net_tht_pad(static_idx: &StaticIndex<'_>, pos: Point, net: NetId) -> bool {
    has_same_net_tht_pad_covering_layers(static_idx, pos, net, &[])
}

/// Returns `true` if `pos` is the exact center of a same-net **Through-Hole Pad (THT)**
/// whose flashed `pad.layers` cover every stackup layer index in `layer_indices`.
pub fn has_same_net_tht_pad_covering_layers(
    static_idx: &StaticIndex<'_>,
    pos: Point,
    net: NetId,
    layer_indices: &[u8],
) -> bool {
    let board = static_idx.board();
    let mut found = false;
    let _ = static_idx
        .drill_tree()
        .query_while(Rect::new(pos, pos), |pi_u32| {
            let pad = &board.pads[pi_u32 as usize];
            if pad.net == Some(net)
                && pad.drill.is_some()
                && (pad.position == pos || pad.copper_center() == pos)
                && layer_indices
                    .iter()
                    .all(|&li| pad.layers.contains(board.layers[li as usize].id))
            {
                found = true;
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
    found
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, DesignRules, FilledPolygon, FilledZone, FilledZoneKind, KeepoutRestrictions,
        LayerId, LayerSet, Polygon, RouteSeed, Track, Via,
    };

    use super::*;

    fn test_rules() -> DesignRules {
        DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(200),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            edge_clearance: Nm::from_um(500),
            via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
            ..Default::default()
        }
    }

    #[test]
    fn segment_and_via_boundary_equality_actual_ge_required_vs_lt() {
        // 20x20 mm board, 0.5 mm edge clearance, 0.2 mm clearance, 0.2 mm trace width (0.1 mm half-w).
        let mut b =
            Board::builder("boundary", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // Foreign circular SMD pad at (10, 10) mm, diameter 1.0 mm (radius 0.5 mm).
        b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n2),
        );
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Pad edge is at y = 10.5 mm. Track half-width = 0.1 mm, clearance = 0.2 mm.
        // Exact boundary centerline y = 10.5 + 0.1 + 0.2 = 10.8 mm => actual == required (LEGAL).
        let y_exact = Nm::from_mm(10.8).0;
        let seg_exact = Segment::new(
            Point::nm(8_000_000, y_exact),
            Point::nm(12_000_000, y_exact),
        );
        assert_eq!(
            check_segment_static(&idx, seg_exact, Nm::from_um(200), 0, n1),
            Ok(())
        );
        assert!(is_segment_statically_legal(
            &idx,
            seg_exact,
            Nm::from_um(200),
            0,
            n1
        ));

        // 1 nm closer => actual < required (STRICTLY ILLEGAL, zero slack).
        let seg_fail = Segment::new(
            Point::nm(8_000_000, y_exact - 1),
            Point::nm(12_000_000, y_exact - 1),
        );
        assert_eq!(
            check_segment_static(&idx, seg_fail, Nm::from_um(200), 0, n1),
            Err(StaticBlocker::Pad(0))
        );
        assert!(!is_segment_statically_legal(
            &idx,
            seg_fail,
            Nm::from_um(200),
            0,
            n1
        ));

        // Same-net pad is allowed.
        assert_eq!(
            check_segment_static(&idx, seg_fail, Nm::from_um(200), 0, n2),
            Ok(())
        );

        // Board edge boundary: edge_clearance = 0.5 mm, half_w = 0.1 mm => exact x = 0.6 mm.
        let x_edge = Nm::from_mm(0.6).0;
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::nm(x_edge, 2_000_000), Point::nm(x_edge, 4_000_000)),
                Nm::from_um(200),
                0,
                n1
            ),
            Ok(())
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(
                    Point::nm(x_edge - 1, 2_000_000),
                    Point::nm(x_edge - 1, 4_000_000)
                ),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::BoardEdge)
        );
    }

    #[test]
    fn keepout_restrictions_honor_tracks_vias_and_layers() {
        let mut b =
            Board::builder("keepouts", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        // Track-only keepout on layer 0 at [4..6] x [4..6] mm.
        b.add_keepout_with_restrictions(
            "track_only",
            Rect::from_mm(4.0, 4.0, 6.0, 6.0),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        // Via-only keepout on layer 1 at [10..12] x [10..12] mm.
        b.add_keepout_with_restrictions(
            "via_only",
            Rect::from_mm(10.0, 10.0, 12.0, 12.0),
            LayerSet::Single(LayerId(1)),
            KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        // Pour-only keepout at [14..16] x [14..16] mm (must NOT block tracks or vias).
        b.add_keepout_with_restrictions(
            "pour_only",
            Rect::from_mm(14.0, 14.0, 16.0, 16.0),
            LayerSet::All,
            KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        );
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Track-only keepout blocks track on layer 0, allows track on layer 1, allows via.
        let seg_ko0 = Segment::new(Point::mm(3.0, 5.0), Point::mm(7.0, 5.0));
        assert_eq!(
            check_segment_static(&idx, seg_ko0, Nm::from_um(200), 0, n1),
            Err(StaticBlocker::Keepout(0))
        );
        assert_eq!(
            check_segment_static(&idx, seg_ko0, Nm::from_um(200), 1, n1),
            Ok(())
        );
        assert!(is_via_statically_legal(
            &idx,
            Point::mm(5.0, 5.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1
        ));

        // Via-only keepout allows track on layer 1, blocks through-via spanning 0..=1.
        let seg_ko1 = Segment::new(Point::mm(9.0, 11.0), Point::mm(13.0, 11.0));
        assert_eq!(
            check_segment_static(&idx, seg_ko1, Nm::from_um(200), 1, n1),
            Ok(())
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(11.0, 11.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::Keepout(1))
        );

        // Pour-only keepout allows both tracks and vias.
        assert!(is_segment_statically_legal(
            &idx,
            Segment::new(Point::mm(14.0, 15.0), Point::mm(16.0, 15.0)),
            Nm::from_um(200),
            0,
            n1
        ));
        assert!(is_via_statically_legal(
            &idx,
            Point::mm(15.0, 15.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1
        ));
    }

    #[test]
    fn cutout_signed_board_margin_blocks_tracks_and_vias() {
        let mut b =
            Board::builder("cutout", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        b.add_cutout(Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0)));
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Segment crossing cutout is blocked.
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(6.0, 10.0), Point::mm(14.0, 10.0)),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::Cutout(0))
        );

        // Segment at y = 12.6 mm (cutout edge 12.0 + edge_clearance 0.5 + half_w 0.1) is legal;
        // 1 nm closer is illegal.
        let y_ok = Nm::from_mm(12.6).0;
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::nm(6_000_000, y_ok), Point::nm(14_000_000, y_ok)),
                Nm::from_um(200),
                0,
                n1
            ),
            Ok(())
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(
                    Point::nm(6_000_000, y_ok - 1),
                    Point::nm(14_000_000, y_ok - 1)
                ),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::Cutout(0))
        );

        // Via inside cutout or too close to cutout edge is blocked.
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::Cutout(0))
        );
        // Via center at (10.0, 12.8) mm: 12.0 + 0.5 edge + 0.3 radius = 12.8 mm => legal.
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.0, 12.8),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Ok(())
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(10_000_000, Nm::from_mm(12.8).0 - 1),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::Cutout(0))
        );
    }

    #[test]
    fn drill_overlap_npth_tht_and_via_in_pad_gating() {
        let mut b = Board::builder("drills_and_vip", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .rules(test_rules());
        let n1 = b.add_net("N1");
        // Pad 0: same-net SMD pad at (5, 5) mm.
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        // Pad 1: same-net THT pad at (10, 5) mm, drill 0.8 mm, outer 1.6 mm.
        b.add_tht_pad(
            "J1.1",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(n1),
        );
        // Pad 2: NPTH mounting hole at (15, 5) mm, drill 2.0 mm (unconnected).
        b.add_tht_pad(
            "H1",
            Point::mm(15.0, 5.0),
            Nm::from_mm(2.0),
            Nm::from_mm(2.0),
            None,
        );
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Same-net SMD via-in-pad is blocked when allow_via_in_pad = false.
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::ViaInPad(0))
        );

        // Same-net THT pad provides free inter-layer transition, while placing a separate
        // via inside its drill radius (0.4 + 0.15 = 0.55 mm) is a DrillOverlapPad.
        assert!(has_same_net_tht_pad(&idx, Point::mm(10.0, 5.0), n1));
        assert!(!has_same_net_tht_pad(&idx, Point::mm(5.0, 5.0), n1));
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.3, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::DrillOverlapPad(1))
        );
        // At x = 10.55 mm (exact sum of drill radii 0.4 + 0.15 mm) on same-net THT => legal!
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.55, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Ok(())
        );

        // NPTH blocks both tracks (copper clearance) and vias (drill overlap / clearance).
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(13.0, 5.0), Point::mm(17.0, 5.0)),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::Pad(2))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(15.5, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::DrillOverlapPad(2))
        );

        // With AllowAll, same-net SMD via-in-pad is permitted.
        let mut board_vip = board;
        board_vip.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
        let idx_vip = StaticIndex::build(&board_vip, &RouteSeed::default()).expect("static index");
        assert_eq!(
            check_via_static(
                &idx_vip,
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Ok(())
        );

        // With ThermalPadsOnly, an Exposed Thermal Pad (Heatsink) permits via-in-pad while a regular SMD pad is blocked.
        let mut board_tp = board_vip.clone();
        board_tp.rules.via_in_pad = pcb_core::ViaInPadPolicy::ThermalPadsOnly;
        board_tp.pads[0].property = pcb_core::PadProperty::Heatsink;
        let idx_tp = StaticIndex::build(&board_tp, &RouteSeed::default()).expect("static index");
        assert_eq!(
            check_via_static(
                &idx_tp,
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Ok(())
        );

        // With AllowFilledAndCapped on a regular SMD pad, permitted iff board default is filled && capped.
        board_tp.pads[0].property = pcb_core::PadProperty::None;
        board_tp.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowFilledAndCapped;
        let idx_fc_off =
            StaticIndex::build(&board_tp, &RouteSeed::default()).expect("static index");
        assert_eq!(
            check_via_static(
                &idx_fc_off,
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::ViaInPad(0))
        );
        board_tp.rules.via_protection.filled = true;
        board_tp.rules.via_protection.capped = true;
        let idx_fc_on = StaticIndex::build(&board_tp, &RouteSeed::default()).expect("static index");
        assert_eq!(
            check_via_static(
                &idx_fc_on,
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Ok(())
        );
    }

    #[test]
    fn locked_tracks_vias_with_spans_and_locked_zones_enforced() {
        // 4-layer board to test partial Via Spans on locked vias.
        let mut b = Board::builder("locked_seed", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(4)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let board = b.build();

        let seed = RouteSeed {
            locked_tracks: vec![Track {
                net: n2,
                layer: LayerId(0),
                start: Point::mm(2.0, 5.0),
                end: Point::mm(8.0, 5.0),
                width: Nm::from_um(200),
            }],
            locked_vias: vec![
                // Blind via on layers 0..=1 belonging to N2 at (10, 5) mm.
                Via {
                    net: n2,
                    position: Point::mm(10.0, 5.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(0),
                    end_layer: LayerId(1),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                // Same-net locked via on layers 2..=3 belonging to N1 at (14, 5) mm.
                Via {
                    net: n1,
                    position: Point::mm(14.0, 5.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(2),
                    end_layer: LayerId(3),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
            ],
            ..Default::default()
        };

        let locked_zones = vec![FilledZone {
            net: n2,
            layer: LayerId(0),
            clearance: Some(Nm::from_um(200)),
            kind: FilledZoneKind::Pour,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                3.0, 12.0, 7.0, 16.0,
            )))],
        }];

        let idx = StaticIndex::build_with_zones(&board, &seed, &locked_zones)
            .expect("static index with zones");

        // Foreign locked track on layer 0 blocks N1 track on layer 0, allows layer 1.
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(5.0, 3.0), Point::mm(5.0, 7.0)),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::LockedTrack(0))
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(5.0, 3.0), Point::mm(5.0, 7.0)),
                Nm::from_um(200),
                1,
                n1
            ),
            Ok(())
        );

        // Blind locked via on 0..=1 blocks N1 track on layer 1, allows layer 2.
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(10.0, 3.0), Point::mm(10.0, 7.0)),
                Nm::from_um(200),
                1,
                n1
            ),
            Err(StaticBlocker::LockedVia(0))
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(10.0, 3.0), Point::mm(10.0, 7.0)),
                Nm::from_um(200),
                2,
                n1
            ),
            Ok(())
        );

        // Same-net locked via on 2..=3 blocks overlapping-span N1 via (drill overlap),
        // but allows non-overlapping blind via on 0..=1.
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(14.1, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                3,
                n1
            ),
            Err(StaticBlocker::DrillOverlapLockedVia(1))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(14.1, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Ok(())
        );

        // Foreign locked filled zone on layer 0 blocks N1 tracks & vias on layer 0, allows N2.
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(4.0, 14.0), Point::mm(6.0, 14.0)),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::LockedZone(0))
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(4.0, 14.0), Point::mm(6.0, 14.0)),
                Nm::from_um(200),
                0,
                n2
            ),
            Ok(())
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(5.0, 14.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                3,
                n1
            ),
            Err(StaticBlocker::LockedZone(0))
        );
    }

    #[test]
    fn narrowphase_legality_agrees_with_pcb_drc_at_boundary() {
        let mut b =
            Board::builder("drc_agree", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n2),
        );
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Legal segment passing at exact clearance (y = 10.8 mm) above P2.
        let seg = Segment::new(Point::mm(8.0, 10.8), Point::mm(12.0, 10.8));
        assert!(is_segment_statically_legal(
            &idx,
            seg,
            Nm::from_um(200),
            0,
            n1
        ));

        let sol = pcb_core::RoutingSolution {
            tracks: vec![Track {
                net: n1,
                layer: LayerId(0),
                start: seg.start,
                end: seg.end,
                width: Nm::from_um(200),
            }],
            vias: Vec::new(),
            zones: Vec::new(),
        };
        let drc = pcb_drc::check_drc(&board, &sol);
        let non_conn_errors: Vec<_> = drc
            .violations
            .iter()
            .filter(|v| {
                v.severity == pcb_drc::Severity::Error
                    && !matches!(v.kind, pcb_drc::ViolationKind::UnconnectedNet { .. })
            })
            .collect();
        assert!(
            non_conn_errors.is_empty(),
            "statically legal segment produced DRC errors: {non_conn_errors:?}"
        );
    }

    #[test]
    fn polygon_outline_signed_board_margin_and_counters() {
        let mut b =
            Board::builder("poly_outline", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        let mut board = b.build();
        board.outline_polygon = Some(Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0)));
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Segment well inside polygon outline: legal, 1 dist_call.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(5.0, 5.0), Point::mm(15.0, 5.0)),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 0,
                dist_calls: 1,
            }
        );

        // Segment with start outside, end inside -> BoardEdge before distance check.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(-1.0, 5.0), Point::mm(5.0, 5.0)),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Err(StaticBlocker::BoardEdge)
        );
        assert_eq!(c.dist_calls, 0);

        // Segment with start inside, end outside -> BoardEdge before distance check.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(5.0, 5.0), Point::mm(21.0, 5.0)),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Err(StaticBlocker::BoardEdge)
        );
        assert_eq!(c.dist_calls, 0);

        // Segment at exact boundary x = 0.6 mm (0.5 edge + 0.1 half-w) -> legal; 1 nm closer -> BoardEdge.
        let x_seg_ok = Nm::from_mm(0.6).0;
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(
                    Point::nm(x_seg_ok, 4_000_000),
                    Point::nm(x_seg_ok, 8_000_000)
                ),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 1);
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(
                    Point::nm(x_seg_ok - 1, 4_000_000),
                    Point::nm(x_seg_ok - 1, 8_000_000)
                ),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::BoardEdge)
        );

        // Via well inside polygon outline: legal, 1 dist_call.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(10.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 0,
                dist_calls: 1,
            }
        );

        // Via at exact boundary x = 0.8 mm (0.5 edge + 0.3 radius) -> legal; 1 nm closer -> BoardEdge.
        let x_via_ok = Nm::from_mm(0.8).0;
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(x_via_ok, 10_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Ok(())
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(x_via_ok - 1, 10_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::BoardEdge)
        );
    }

    #[test]
    fn rect_outline_four_edges_pruning_fast_path_and_odd_sizes() {
        let mut b =
            Board::builder("rect_outline", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Segment width = 200_000 nm -> half_w_ceil = 100_000, edge_req_ceil = 600_001.
        // Inner safe box: [600_001 .. 19_399_999] x [600_001 .. 19_399_999].
        let seg_inner_min = 600_001;
        let seg_inner_max = 20_000_000 - 600_001;
        for seg in [
            Segment::new(
                Point::nm(seg_inner_min, 5_000_000),
                Point::nm(seg_inner_min, 10_000_000),
            ),
            Segment::new(
                Point::nm(seg_inner_max, 5_000_000),
                Point::nm(seg_inner_max, 10_000_000),
            ),
            Segment::new(
                Point::nm(5_000_000, seg_inner_min),
                Point::nm(10_000_000, seg_inner_min),
            ),
            Segment::new(
                Point::nm(5_000_000, seg_inner_max),
                Point::nm(10_000_000, seg_inner_max),
            ),
        ] {
            let mut c = NarrowphaseCounters::default();
            assert_eq!(
                check_segment_static_counted(&idx, seg, Nm::from_um(200), 0, n1, &mut c),
                Ok(())
            );
            assert_eq!(c.dist_calls, 0);
        }

        // Violate each of the 4 rectangular edges individually by 1 nm.
        for seg in [
            Segment::new(
                Point::nm(599_999, 5_000_000),
                Point::nm(599_999, 10_000_000),
            ),
            Segment::new(
                Point::nm(19_400_001, 5_000_000),
                Point::nm(19_400_001, 10_000_000),
            ),
            Segment::new(
                Point::nm(5_000_000, 599_999),
                Point::nm(10_000_000, 599_999),
            ),
            Segment::new(
                Point::nm(5_000_000, 19_400_001),
                Point::nm(10_000_000, 19_400_001),
            ),
        ] {
            let mut c = NarrowphaseCounters::default();
            assert_eq!(
                check_segment_static_counted(&idx, seg, Nm::from_um(200), 0, n1, &mut c),
                Err(StaticBlocker::BoardEdge)
            );
            assert_eq!(c.dist_calls, 1);
        }

        // Odd segment width = 200_001 nm -> half_w_ceil = 100_001, edge_req_ceil = 600_002.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(
                    Point::nm(600_001, 5_000_000),
                    Point::nm(600_001, 10_000_000)
                ),
                Nm(200_001),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 1);
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(
                    Point::nm(600_002, 5_000_000),
                    Point::nm(600_002, 10_000_000)
                ),
                Nm(200_001),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 0);

        // Via diameter = 600_000 nm -> via_radius_ceil = 300_000, edge_req_ceil = 800_001.
        let via_inner_min = 800_001;
        let via_inner_max = 20_000_000 - 800_001;
        for pos in [
            Point::nm(via_inner_min, 10_000_000),
            Point::nm(via_inner_max, 10_000_000),
            Point::nm(10_000_000, via_inner_min),
            Point::nm(10_000_000, via_inner_max),
        ] {
            let mut c = NarrowphaseCounters::default();
            assert_eq!(
                check_via_static_counted(
                    &idx,
                    pos,
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                    &mut c
                ),
                Ok(())
            );
            assert_eq!(c.dist_calls, 0);
        }

        // Via at exact legal boundary x = 800_000 triggers exact check and passes.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(800_000, 10_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 1);

        // Violate each of the 4 rectangular edges individually for a via.
        for pos in [
            Point::nm(799_999, 10_000_000),
            Point::nm(19_200_001, 10_000_000),
            Point::nm(10_000_000, 799_999),
            Point::nm(10_000_000, 19_200_001),
        ] {
            let mut c = NarrowphaseCounters::default();
            assert_eq!(
                check_via_static_counted(
                    &idx,
                    pos,
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                    &mut c
                ),
                Err(StaticBlocker::BoardEdge)
            );
            assert_eq!(c.dist_calls, 1);
            assert!(!is_via_statically_legal(
                &idx,
                pos,
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ));
        }

        // Odd via diameter = 600_001 nm -> via_radius_ceil = 300_001, edge_req_ceil = 800_002.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(800_001, 10_000_000),
                Nm(600_001),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 1);
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(800_002, 10_000_000),
                Nm(600_001),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 0);
    }

    #[test]
    fn cutout_and_keepout_boundaries_and_counters() {
        // Cutout counters for segment and via.
        let mut b =
            Board::builder("cutout_cnt", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        b.add_cutout(Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0)));
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(6.0, 12.6), Point::mm(14.0, 12.6)),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 1,
                dist_calls: 1,
            }
        );

        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(10.0, 12.8),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 1,
                dist_calls: 1,
            }
        );

        // Keepout boundaries and broadphase query expansion counters.
        let mut kb =
            Board::builder("ko_cnt", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let kn1 = kb.add_net("N1");
        kb.add_keepout_with_restrictions(
            "track_ko",
            Rect::from_mm(4.0, 4.0, 6.0, 6.0),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        kb.add_keepout_with_restrictions(
            "via_ko",
            Rect::from_mm(10.0, 10.0, 12.0, 12.0),
            LayerSet::Single(LayerId(1)),
            KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        let kboard = kb.build();
        let kidx = StaticIndex::build(&kboard, &RouteSeed::default()).expect("static index");

        // Segment exact boundary at y = 6.1 mm (keepout max_y 6.0 + half_w 0.1): legal.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &kidx,
                Segment::new(
                    Point::nm(4_000_000, 6_100_000),
                    Point::nm(6_000_000, 6_100_000)
                ),
                Nm::from_um(200),
                0,
                kn1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 1,
                dist_calls: 1,
            }
        );

        // 1 nm past exact boundary (y = 6_100_001) still intersects broadphase query (half_w_ceil + 1).
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &kidx,
                Segment::new(
                    Point::nm(4_000_000, 6_100_001),
                    Point::nm(6_000_000, 6_100_001)
                ),
                Nm::from_um(200),
                0,
                kn1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 1);

        // Via exact boundary at x = 12.3 mm (keepout max_x 12.0 + via_radius 0.3): legal.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &kidx,
                Point::nm(12_300_000, 11_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                1,
                kn1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 1,
                dist_calls: 1,
            }
        );

        // 1 nm past exact boundary (x = 12_300_001) still intersects broadphase query (via_radius_ceil + 1).
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &kidx,
                Point::nm(12_300_001, 11_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                1,
                kn1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 1);
    }

    #[test]
    fn pad_drill_and_via_in_pad_boundaries_and_counters() {
        let mut b =
            Board::builder("pads_drills", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // Pad 0: foreign circular SMD pad at (10, 10) mm, radius 0.5 mm.
        b.add_smd_circle_pad(
            "P0",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n2),
        );
        // Pad 1: same-net rectangular SMD pad at (5, 5) mm, 1.0 x 1.0 mm ([4.5..5.5]).
        b.add_smd_rect_pad(
            "P1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(n1),
        );
        // Pad 2: same-net THT pad at (15, 5) mm, outer 1.6 mm, drill 0.8 mm (drill max_x = 15.4 mm).
        b.add_tht_pad(
            "P2",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(n1),
        );
        // Pad 3: foreign THT pad at (15, 15) mm, outer 1.6 mm, drill 0.8 mm.
        b.add_tht_pad(
            "P3",
            Point::mm(15.0, 15.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(n2),
        );
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");

        // Segment vs foreign pad counters.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(8.0, 10.8), Point::mm(12.0, 10.8)),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 1,
                dist_calls: 1,
            }
        );

        // Via vs foreign SMD pad: exact boundary x = 10.0 + 0.5 + 0.3 + 0.2 = 11.0 mm.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(11.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 2, // drill_tree + pad_tree[0]
                dist_calls: 1,
            }
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(11_000_000 - 1, 10_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1
            ),
            Err(StaticBlocker::Pad(0))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(11.5, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1
            ),
            Ok(())
        );

        // Via vs same-net SMD via-in-pad: exact boundary x = 5.5 + 0.3 = 5.8 mm.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(5.8, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 1);
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(5_800_000 - 1, 5_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1
            ),
            Err(StaticBlocker::ViaInPad(1))
        );

        // Via with odd drill = 300_001 nm -> via_drill_radius_ceil = 150_001, q_drill expands by 150_002.
        // Same-net THT Pad 2 has drill max_x = 15_400_000 and is skipped in pad_tree, so dist_calls
        // comes purely from drill_tree.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(15_400_000 + 150_002, 5_000_000),
                Nm::from_um(600),
                Nm(300_001),
                0,
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 2,
                dist_calls: 1,
            }
        );
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(15_400_000 + 150_003, 5_000_000),
                Nm::from_um(600),
                Nm(300_001),
                0,
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 0);

        // has_same_net_tht_pad: exact center vs off-center vs foreign THT.
        assert!(has_same_net_tht_pad(&idx, Point::mm(15.0, 5.0), n1));
        assert!(!has_same_net_tht_pad(&idx, Point::mm(15.1, 5.0), n1));
        assert!(!has_same_net_tht_pad(&idx, Point::mm(15.0, 15.0), n1));
    }

    #[test]
    fn locked_tracks_vias_and_zones_boundaries_and_counters() {
        let mut b = Board::builder("locked_bounds", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(4)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let board = b.build();

        let seed = RouteSeed {
            locked_tracks: vec![Track {
                net: n2,
                layer: LayerId(0),
                start: Point::mm(2.0, 5.0),
                end: Point::mm(8.0, 5.0),
                width: Nm::from_um(200),
            }],
            locked_vias: vec![
                // Interior-span foreign buried via on layers 1..=2.
                Via {
                    net: n2,
                    position: Point::mm(12.0, 5.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(1),
                    end_layer: LayerId(2),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
                // Interior-span same-net buried via on layers 1..=2.
                Via {
                    net: n1,
                    position: Point::mm(16.0, 5.0),
                    diameter: Nm::from_um(600),
                    drill: Nm::from_um(300),
                    start_layer: LayerId(1),
                    end_layer: LayerId(2),
                    protection: None,
                    kind: pcb_core::ViaKind::Standard,
                    flashed_layers: None,
                    remove_unused_layers: false,
                    keep_end_layers: false,
                },
            ],
            ..Default::default()
        };
        let locked_zones = vec![FilledZone {
            net: n2,
            layer: LayerId(0),
            clearance: Some(Nm::from_um(200)),
            kind: FilledZoneKind::Pour,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                3.0, 12.0, 7.0, 16.0,
            )))],
        }];
        let idx = StaticIndex::build_with_zones(&board, &seed, &locked_zones)
            .expect("static index with zones");

        // 1. Segment vs foreign locked track (y = 5.0, width 0.2 -> boundary y = 5.4 mm).
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(3.0, 5.4), Point::mm(7.0, 5.4)),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 3, // lt + lv + lz
                dist_calls: 1,
            }
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(
                    Point::nm(3_000_000, 5_400_000 - 1),
                    Point::nm(7_000_000, 5_400_000 - 1)
                ),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::LockedTrack(0))
        );

        // 2. Segment vs foreign buried locked via (span 1..=2, pos (12, 5), boundary y = 5.6 mm).
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(11.0, 5.0), Point::mm(13.0, 5.0)),
                Nm::from_um(200),
                0,
                n1
            ),
            Ok(())
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(11.0, 5.0), Point::mm(13.0, 5.0)),
                Nm::from_um(200),
                3,
                n1
            ),
            Ok(())
        );
        // Same-net segment on spanned layer 1 is allowed without distance check.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(11.0, 5.0), Point::mm(13.0, 5.0)),
                Nm::from_um(200),
                1,
                n2,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 0);
        // Foreign segment on spanned layer 1 at exact boundary y = 5.6 mm vs 1 nm closer.
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(11.0, 5.6), Point::mm(13.0, 5.6)),
                Nm::from_um(200),
                1,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 1, // lv_tree only on layer 1
                dist_calls: 1,
            }
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(
                    Point::nm(11_000_000, 5_600_000 - 1),
                    Point::nm(13_000_000, 5_600_000 - 1)
                ),
                Nm::from_um(200),
                1,
                n1
            ),
            Err(StaticBlocker::LockedVia(0))
        );

        // 3. Segment vs foreign locked zone ([3..7] x [12..16], clearance 0.2, boundary y = 16.3 mm).
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(Point::mm(4.0, 16.3), Point::mm(6.0, 16.3)),
                Nm::from_um(200),
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 3,
                dist_calls: 1,
            }
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(
                    Point::nm(4_000_000, 16_300_000 - 1),
                    Point::nm(6_000_000, 16_300_000 - 1)
                ),
                Nm::from_um(200),
                0,
                n1
            ),
            Err(StaticBlocker::LockedZone(0))
        );
        // Zero-width segment inside zone clearance still rejected (threshold = req + 0, not req * 0).
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(4.0, 16.1), Point::mm(6.0, 16.1)),
                Nm::ZERO,
                0,
                n1
            ),
            Err(StaticBlocker::LockedZone(0))
        );

        // 4. Via vs locked track (y = 5.0, width 0.2, via radius 0.3, clr 0.2 -> boundary y = 5.6 mm).
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n2,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(c.dist_calls, 0);
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(5.0, 5.6),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 3,
                dist_calls: 1,
            }
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(5_000_000, 5_600_000 - 1),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1
            ),
            Err(StaticBlocker::LockedTrack(0))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(5.0, 5.8),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1
            ),
            Ok(())
        );

        // 5. Via vs locked vias (span overlap boundaries, drill boundary, foreign copper boundary).
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(12.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1
            ),
            Ok(())
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(12.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            Err(StaticBlocker::DrillOverlapLockedVia(0))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(12.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                2,
                3,
                n1
            ),
            Err(StaticBlocker::DrillOverlapLockedVia(0))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(12.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                3,
                3,
                n1
            ),
            Ok(())
        );
        // Same-net locked via 1 at (16, 5): exact drill boundary at x = 16.3 mm (0.15 + 0.15).
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(16.3, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                1,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 1,
                dist_calls: 1,
            }
        );
        // Foreign locked via 0 at (12, 5): exact copper boundary at x = 12.8 mm (0.3 + 0.3 + 0.2).
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(12.8, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                1,
                n1
            ),
            Ok(())
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(12_800_000 - 1, 5_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                1,
                n1
            ),
            Err(StaticBlocker::LockedVia(0))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(12.9, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                1,
                n1
            ),
            Ok(())
        );

        // 6. Via vs foreign locked zone (boundary y = 16.0 + 0.2 + 0.3 = 16.5 mm).
        let mut c = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::mm(5.0, 16.5),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1,
                &mut c
            ),
            Ok(())
        );
        assert_eq!(
            c,
            NarrowphaseCounters {
                aabb_queries: 3,
                dist_calls: 1,
            }
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::nm(5_000_000, 16_500_000 - 1),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1
            ),
            Err(StaticBlocker::LockedZone(0))
        );
        // Zero-diameter via inside zone clearance still rejected (threshold = req + 0, not req * 0).
        assert_eq!(
            check_via_static(&idx, Point::mm(5.0, 16.1), Nm::ZERO, Nm::ZERO, 0, 0, n1),
            Err(StaticBlocker::LockedZone(0))
        );
    }

    #[test]
    fn unflashed_tht_barrel_and_drill_gt_shape_clearance_and_covering_layers() {
        let mut b = Board::builder("shape_unflashed_tht", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .layers(4)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");

        // Pad 0: Foreign partial-layer THT (flashed on L0 & L3 only, shape=1.4mm, drill=0.8mm).
        b.add_pad(
            "F_PARTIAL",
            Point::mm(10.0, 10.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.4),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n2),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        );
        // Pad 1: Foreign flashed THT with drill (0.8mm) > shape (0.6mm).
        b.add_pad(
            "F_DRILL_GT",
            Point::mm(20.0, 10.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(0.6),
            },
            0,
            LayerSet::All,
            Some(n2),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        );
        // Pad 2: Same-net partial-layer THT (flashed on L0 & L3 only).
        b.add_pad(
            "S_PARTIAL",
            Point::mm(5.0, 5.0),
            pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Some(vec![LayerId(0), LayerId(3)]),
            Some(n1),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );
        let board = b.build();
        let idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();

        // 1. Track on unflashed L1 vs F_PARTIAL (drill r=0.4, half_w=0.1, clr=0.2 -> boundary 0.70mm):
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(8.0, 10.699), Point::mm(12.0, 10.699)),
                Nm::from_um(200),
                1,
                n1,
            ),
            Err(StaticBlocker::Pad(0))
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(8.0, 10.700), Point::mm(12.0, 10.700)),
                Nm::from_um(200),
                1,
                n1,
            ),
            Ok(())
        );

        // 2. Track on flashed L0 vs F_DRILL_GT (shape r=0.3 -> clr 0.60mm; drill r=0.4 -> clr 0.70mm):
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(18.0, 10.650), Point::mm(22.0, 10.650)),
                Nm::from_um(200),
                0,
                n1,
            ),
            Err(StaticBlocker::Pad(1))
        );
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(18.0, 10.700), Point::mm(22.0, 10.700)),
                Nm::from_um(200),
                0,
                n1,
            ),
            Ok(())
        );

        // 3. Buried via on L1..=L2 vs F_PARTIAL: outside drill overlap (0.4 + 0.15 = 0.55 mm)
        //    yet inside copper-to-barrel clearance (0.4 + 0.3 + 0.2 = 0.90 mm) -> Pad(0)!
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.70, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                2,
                n1,
            ),
            Err(StaticBlocker::Pad(0))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.90, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                1,
                2,
                n1,
            ),
            Ok(())
        );

        // 4. Via on flashed L0 vs F_DRILL_GT (shape clr 0.80mm vs drill clr 0.90mm):
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(20.85, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1,
            ),
            Err(StaticBlocker::Pad(1))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(20.90, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                0,
                n1,
            ),
            Ok(())
        );

        // 5. has_same_net_tht_pad_covering_layers checks flashed coverage of all requested layers:
        assert!(has_same_net_tht_pad_covering_layers(
            &idx,
            Point::mm(5.0, 5.0),
            n1,
            &[0, 3],
        ));
        assert!(!has_same_net_tht_pad_covering_layers(
            &idx,
            Point::mm(5.0, 5.0),
            n1,
            &[0, 1],
        ));
        assert!(!has_same_net_tht_pad_covering_layers(
            &idx,
            Point::mm(10.0, 10.0),
            n1,
            &[0, 3],
        ));
    }

    #[test]
    fn narrowphase_enforces_min_hole_clearance_and_min_hole_to_hole() {
        let mut b = Board::builder("shape_hole_clr", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_um(200),
                clearance: Nm::from_um(150),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(500),
                min_hole_clearance: Some(Nm::from_um(400)),
                min_hole_to_hole: Some(Nm::from_um(350)),
                ..DesignRules::default()
            });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // Flashed THT pad at (10, 10): copper r=0.50mm, drill r=0.40mm.
        b.add_tht_pad(
            "THT",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.8),
            Some(n2),
        );
        let board = b.build();
        let idx = StaticIndex::build(&board, &pcb_core::RouteSeed::default()).unwrap();

        // 1. Track (w=0.20mm -> half=0.10mm) at y=10.85mm from THT:
        //    copper sep = 0.85 - 0.10 - 0.50 = 0.25mm (>= 0.15mm copper clr)
        //    hole sep   = 0.85 - 0.10 - 0.40 = 0.35mm (< 0.40mm min_hole_clearance -> blocked!)
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(8.0, 10.85), Point::mm(12.0, 10.85)),
                Nm::from_um(200),
                0,
                n1,
            ),
            Err(StaticBlocker::Pad(0))
        );
        // At y=10.90mm: hole sep = 0.40mm >= 0.40mm -> legal!
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(8.0, 10.90), Point::mm(12.0, 10.90)),
                Nm::from_um(200),
                0,
                n1,
            ),
            Ok(())
        );

        // 2. Same-net via (drill r=0.15mm) near THT (drill r=0.40mm):
        //    min center dist = 0.40 + 0.15 + 0.35 = 0.90mm.
        //    At 0.85mm: blocked by DrillOverlapPad(0); at 0.90mm: legal!
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.85, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n2,
            ),
            Err(StaticBlocker::DrillOverlapPad(0))
        );
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(10.90, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n2,
            ),
            Ok(())
        );
    }

    #[test]
    fn narrowphase_enforces_local_pad_clearance_tier_override_and_hole_independence() {
        let mut b = Board::builder("shape_local_clr", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .layers(2)
            .rules(pcb_core::DesignRules {
                clearance: Nm::from_mm(0.25),
                min_clearance: Some(Nm::from_mm(0.10)),
                min_hole_clearance: Some(Nm::from_mm(0.25)),
                ..Default::default()
            });
        let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.50)));
        let n_sig = b.add_net("SIG");

        // 0: Tightened SMD (0.12mm < HV 0.50mm) at (6, 10), diam 1.0 (r=0.5)
        b.add_smd_circle_pad(
            "TIGHT_SMD",
            Point::mm(6.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n_sig),
        );
        // 1: Enlarged fiducial SMD (0.65mm > HV 0.50mm) at (15, 10), diam 1.0 (r=0.5)
        b.add_smd_circle_pad(
            "BIG_FID",
            Point::mm(15.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        // 2: Tightened THT (0.12mm, diam 1.0, drill 0.8 -> r_cu=0.5, r_drill=0.4) at (24, 10)
        b.add_tht_pad(
            "TIGHT_THT",
            Point::mm(24.0, 10.0),
            Nm::from_mm(1.0),
            Nm::from_mm(0.8),
            Some(n_sig),
        );
        let mut board = b.build();
        board.pads[0].clearance = Some(Nm::from_mm(0.12));
        board.pads[1].clearance = Some(Nm::from_mm(0.65));
        board.pads[2].clearance = Some(Nm::from_mm(0.12));

        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");
        assert_eq!(idx.max_board_clearance_nm(), 650_000);

        // HV track (w=0.20, half=0.10) at 0.14mm gap from TIGHT_SMD (y=10.74): legal!
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(4.0, 10.74), Point::mm(8.0, 10.74)),
                Nm::from_mm(0.20),
                0,
                n_hv,
            ),
            Ok(())
        );
        // HV track at 0.10mm gap from TIGHT_SMD (y=10.70): blocked (< 0.12mm)!
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(4.0, 10.70), Point::mm(8.0, 10.70)),
                Nm::from_mm(0.20),
                0,
                n_hv,
            ),
            Err(StaticBlocker::Pad(0))
        );
        // HV track at 0.60mm gap from BIG_FID (y=11.20): blocked (< 0.65mm)!
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(13.0, 11.20), Point::mm(17.0, 11.20)),
                Nm::from_mm(0.20),
                0,
                n_hv,
            ),
            Err(StaticBlocker::Pad(1))
        );
        // HV via (diam=0.60, r=0.30) at 0.60mm gap from BIG_FID (y=11.40): blocked (< 0.65mm)!
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(15.0, 11.40),
                Nm::from_mm(0.60),
                Nm::from_mm(0.30),
                0,
                1,
                n_hv,
            ),
            Err(StaticBlocker::Pad(1))
        );
        // HV track at 0.13mm copper gap from TIGHT_THT (y=10.73 -> hole gap 0.23 < 0.25): blocked!
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(22.0, 10.73), Point::mm(26.0, 10.73)),
                Nm::from_mm(0.20),
                0,
                n_hv,
            ),
            Err(StaticBlocker::Pad(2))
        );
        // HV track at 0.16mm copper gap from TIGHT_THT (y=10.76 -> hole gap 0.26 >= 0.25): legal!
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(22.0, 10.76), Point::mm(26.0, 10.76)),
                Nm::from_mm(0.20),
                0,
                n_hv,
            ),
            Ok(())
        );
    }

    #[test]
    fn shape_router_and_narrowphase_enforce_copper_graphics() {
        use pcb_core::{DesignRules, LayerId, Polygon, Router};

        let mut b =
            Board::builder("shape-cg", Rect::from_mm(0.0, 0.0, 24.0, 14.0)).rules(DesignRules {
                trace_width: Nm::from_um(250),
                clearance: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(500),
                min_hole_clearance: Some(Nm::from_um(400)),
                ..DesignRules::default()
            });
        let n1 = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(3.0, 7.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "U2.1",
            Point::mm(21.0, 7.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        // 0: Vertical Segment wall blocking the direct path on F.Cu.
        b.add_copper_graphic_segment(
            LayerId::TOP,
            Point::mm(9.0, 4.0),
            Point::mm(9.0, 10.0),
            Nm::from_um(400),
        );
        // 1: Filled Polygon block on F.Cu further along the direct path.
        b.add_copper_graphic_polygon(
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(14.0, 5.0, 16.0, 9.0)),
        );
        let board = b.build();

        let idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");
        // Narrowphase rejects segment crossing CopperGraphic(0) and via violating HoleClearance vs CopperGraphic(1).
        assert_eq!(
            check_segment_static(
                &idx,
                Segment::new(Point::mm(7.0, 7.0), Point::mm(11.0, 7.0)),
                Nm::from_um(250),
                0,
                n1,
            ),
            Err(StaticBlocker::CopperGraphic(0))
        );
        // Via at (16.51, 7.0): copper dist = 0.51 - 0.30 = 0.21 >= 0.20, but hole dist = 0.51 - 0.15 = 0.36 < 0.40!
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(16.51, 7.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
            ),
            Err(StaticBlocker::CopperGraphic(1))
        );
        // Via at (16.56, 7.0): hole dist = 0.56 - 0.15 = 0.41 >= 0.40 -> Ok!
        assert_eq!(
            check_via_static(
                &idx,
                Point::mm(16.56, 7.0),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
            ),
            Ok(())
        );

        let router = crate::ShapeRouter::default();
        let out = router
            .route(&board)
            .expect("ShapeRouter should route around copper graphics");
        assert!(!out.solution.tracks.is_empty());
        let drc = pcb_drc::check_drc(&board, &out.solution);
        assert!(
            drc.is_clean(),
            "ShapeRouter output around copper graphics must be DRC clean: {:?}",
            drc.violations
        );
    }

    fn regular_polygon(center: Point, radius_nm: i64, sides: usize) -> Polygon {
        let mut verts = Vec::with_capacity(sides);
        for i in 0..sides {
            let angle = std::f64::consts::TAU * (i as f64) / (sides as f64);
            let x = center.x.0 + (radius_nm as f64 * angle.cos()).round() as i64;
            let y = center.y.0 + (radius_nm as f64 * angle.sin()).round() as i64;
            verts.push(Point::nm(x, y));
        }
        Polygon::new(verts)
    }

    #[test]
    fn narrowphase_npth_oval_slot_board_margin_boundaries_and_counters() {
        let mut bb =
            Board::builder("npth_slot", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).rules(DesignRules {
                clearance: Nm::from_um(150),
                trace_width: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(500),
                ..DesignRules::default()
            });
        let n1 = bb.add_net("N1");
        let mut board = bb.build();
        // Horizontal NPTH oval slot centered at (15mm, 15mm): width=4mm (x=13..17mm), height=1mm (y=14.5..15.5mm).
        board.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(0),
            name: "SLOT".into(),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: Point::mm(15.0, 15.0),
            copper_offset: Point::ORIGIN,
            shape: pcb_core::PadShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            layers: LayerSet::Some(Vec::new()),
            net: None,
            drill: Some(pcb_core::DrillShape::Oval {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(1.0),
            }),
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        assert!(board.pads[0].is_npth_oval_slot());
        let idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();

        // Segment: half_w=100k, edge_clr=500k -> edge_req = 600k from slot edge (y=15.5mm -> y=16.1mm).
        let mut c_hit = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(
                    Point::nm(14_000_000, 16_099_000),
                    Point::nm(16_000_000, 16_099_000)
                ),
                Nm::from_um(200),
                0,
                n1,
                &mut c_hit,
            ),
            Err(StaticBlocker::BoardEdge)
        );
        assert_eq!(c_hit.dist_calls, 1);

        let mut c_eq = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(
                    Point::nm(14_000_000, 16_100_000),
                    Point::nm(16_000_000, 16_100_000)
                ),
                Nm::from_um(200),
                0,
                n1,
                &mut c_eq,
            ),
            Ok(())
        );
        assert!(c_eq.dist_calls >= 1);

        let mut c_far = NarrowphaseCounters::default();
        assert_eq!(
            check_segment_static_counted(
                &idx,
                Segment::new(
                    Point::nm(14_000_000, 16_150_000),
                    Point::nm(16_000_000, 16_150_000)
                ),
                Nm::from_um(200),
                0,
                n1,
                &mut c_far,
            ),
            Ok(())
        );

        // Via: via_r=300k, edge_clr=500k -> edge_req = 800k from slot edge (y=15.5mm -> y=16.3mm).
        let mut vc_hit = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(15_000_000, 16_299_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut vc_hit,
            ),
            Err(StaticBlocker::BoardEdge)
        );
        assert_eq!(vc_hit.dist_calls, 1);

        let mut vc_eq = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(15_000_000, 16_300_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut vc_eq,
            ),
            Ok(())
        );
        assert!(vc_eq.dist_calls >= 1);

        let mut vc_far = NarrowphaseCounters::default();
        assert_eq!(
            check_via_static_counted(
                &idx,
                Point::nm(15_000_000, 16_350_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1,
                &mut vc_far,
            ),
            Ok(())
        );
    }

    #[test]
    fn narrowphase_copper_graphics_exact_boundaries_counters_and_indexed_poly() {
        // 1. Segment copper graphic: exact clearance boundary & counters.
        {
            let mut bb =
                Board::builder("cg_seg", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).rules(DesignRules {
                    clearance: Nm::from_um(200),
                    trace_width: Nm::from_um(200),
                    via_diameter: Nm::from_um(600),
                    via_drill: Nm::from_um(300),
                    edge_clearance: Nm::from_um(250),
                    ..DesignRules::default()
                });
            let n1 = bb.add_net("N1");
            let mut board = bb.build();
            board.copper_graphics.push(pcb_core::CopperGraphic {
                layer: LayerId::TOP,
                shape: pcb_core::CopperGraphicShape::Segment {
                    start: Point::mm(10.0, 10.0),
                    end: Point::mm(16.0, 10.0),
                    width: Nm::from_um(400),
                },
            });
            let idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();

            // Segment: cg_hw=200k, half_w=100k, clr=200k -> req center dist = 500k.
            let mut c_hit = NarrowphaseCounters::default();
            assert_eq!(
                check_segment_static_counted(
                    &idx,
                    Segment::new(
                        Point::nm(11_000_000, 10_499_000),
                        Point::nm(15_000_000, 10_499_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                    &mut c_hit,
                ),
                Err(StaticBlocker::CopperGraphic(0))
            );
            assert_eq!(c_hit.aabb_queries, 1);
            assert_eq!(c_hit.dist_calls, 1);

            let mut c_eq = NarrowphaseCounters::default();
            assert_eq!(
                check_segment_static_counted(
                    &idx,
                    Segment::new(
                        Point::nm(11_000_000, 10_500_000),
                        Point::nm(15_000_000, 10_500_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                    &mut c_eq,
                ),
                Ok(())
            );
            assert_eq!(c_eq.aabb_queries, 1);
            assert_eq!(c_eq.dist_calls, 1);

            // Via: cg_hw=200k, via_r=300k, clr=200k -> req center dist = 700k.
            let mut vc_hit = NarrowphaseCounters::default();
            assert_eq!(
                check_via_static_counted(
                    &idx,
                    Point::nm(13_000_000, 10_699_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                    &mut vc_hit,
                ),
                Err(StaticBlocker::CopperGraphic(0))
            );
            assert_eq!(vc_hit.aabb_queries, 1);
            assert_eq!(vc_hit.dist_calls, 1);

            let mut vc_eq = NarrowphaseCounters::default();
            assert_eq!(
                check_via_static_counted(
                    &idx,
                    Point::nm(13_000_000, 10_700_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                    &mut vc_eq,
                ),
                Ok(())
            );
            assert_eq!(vc_eq.aabb_queries, 1);
            assert_eq!(vc_eq.dist_calls, 1);
        }

        // 2. Indexed (40-vertex) Polygon copper graphic: exact boundary + zero-width/zero-dia threshold tests.
        {
            let mut bb =
                Board::builder("cg_poly", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).rules(DesignRules {
                    clearance: Nm::from_um(200),
                    trace_width: Nm::from_um(200),
                    via_diameter: Nm::from_um(600),
                    via_drill: Nm::from_um(300),
                    edge_clearance: Nm::from_um(250),
                    min_hole_clearance: Some(Nm::from_um(500)),
                    ..DesignRules::default()
                });
            let n1 = bb.add_net("N1");
            let mut board = bb.build();
            // 80-vertex regular polygon centered at (15mm, 15mm), radius 2mm -> vertex at (17mm, 15mm).
            let poly = regular_polygon(Point::mm(15.0, 15.0), 2_000_000, 80);
            board.copper_graphics.push(pcb_core::CopperGraphic {
                layer: LayerId::TOP,
                shape: pcb_core::CopperGraphicShape::Polygon(poly),
            });
            let idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            assert!(
                idx.copper_graphic_polys()[0]
                    .as_ref()
                    .is_some_and(|ip| ip.is_indexed()),
                "80-vertex polygon must be indexed"
            );

            // Segment at x = 17mm + d (vertical segment centered at y=15mm).
            // half_w=100k, clr=200k -> req dist = 300k (x = 17.3mm).
            assert_eq!(
                check_segment_static(
                    &idx,
                    Segment::new(
                        Point::nm(17_299_000, 14_900_000),
                        Point::nm(17_299_000, 15_100_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                ),
                Err(StaticBlocker::CopperGraphic(0))
            );
            assert_eq!(
                check_segment_static(
                    &idx,
                    Segment::new(
                        Point::nm(17_300_000, 14_900_000),
                        Point::nm(17_300_000, 15_100_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                ),
                Ok(())
            );
            // Zero-width segment at d=100k (< 200k): kills poly_thresh `+` -> `*` (0 * 200k = 0).
            assert_eq!(
                check_segment_static(
                    &idx,
                    Segment::new(
                        Point::nm(17_100_000, 14_900_000),
                        Point::nm(17_100_000, 15_100_000)
                    ),
                    Nm::ZERO,
                    0,
                    n1,
                ),
                Err(StaticBlocker::CopperGraphic(0))
            );

            // Via hole_clr boundary: via=(600k, 400k) -> cu_req=500k, hole_req=700k (x=17.7mm).
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(17_699_000, 15_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::CopperGraphic(0))
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(17_700_000, 15_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
            // Zero-dia, zero-drill via at d=400k (< 500k): kills cg_thresh `via_drill_radius + min_hole_clr` `+` -> `*`.
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(17_400_000, 15_000_000),
                    Nm::ZERO,
                    Nm::ZERO,
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::CopperGraphic(0))
            );

            // min_hole_clr == 0 tests: zero-dia via kills `via_radius + cg_cu_req` `+` -> `*`,
            // and drill > diameter kills line 680 `min_hole_clr > 0.0` `>` -> `>=`.
            // Add a wide-clearance dummy net so `q_clr` reaches the polygon even with via_r=0.
            board.rules.min_hole_clearance = None;
            board.nets.push(pcb_core::Net {
                id: NetId(99),
                name: "WIDE".into(),
                trace_width: None,
                min_trace_width: None,
                clearance: Some(Nm::from_um(600)),
                via_diameter: None,
                via_drill: None,
            });
            let idx0 = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            assert_eq!(
                check_via_static(
                    &idx0,
                    Point::nm(17_100_000, 15_000_000),
                    Nm::ZERO,
                    Nm::ZERO,
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::CopperGraphic(0))
            );
            assert_eq!(
                check_via_static(
                    &idx0,
                    Point::nm(17_250_000, 15_000_000),
                    Nm::ZERO,
                    Nm::from_um(800),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
        }
    }

    #[test]
    fn narrowphase_hole_clearance_and_h2h_across_pads_locked_prims_and_zones() {
        let make_board = |min_hole_clr: Option<i64>, min_h2h: Option<i64>| {
            let mut bb =
                Board::builder("np_hole", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).rules(DesignRules {
                    clearance: Nm::from_um(150),
                    trace_width: Nm::from_um(200),
                    via_diameter: Nm::from_um(600),
                    via_drill: Nm::from_um(300),
                    edge_clearance: Nm::from_um(250),
                    min_hole_clearance: min_hole_clr.map(Nm),
                    min_hole_to_hole: min_h2h.map(Nm),
                    ..DesignRules::default()
                });
            let n1 = bb.add_net("N1");
            let n2 = bb.add_net("N2");
            let mut board = bb.build();
            // Dummy high-clearance net ensures `q_clr` broadphase visits targets even when via_r == 0.
            board.nets.push(pcb_core::Net {
                id: NetId(99),
                name: "WIDE".into(),
                trace_width: None,
                min_trace_width: None,
                clearance: Some(Nm::from_um(600)),
                via_diameter: None,
                via_drill: None,
            });
            (board, n1, n2)
        };

        // 1. Segment vs foreign LockedVia hole_violated (line 427).
        {
            let (board, n1, n2) = make_board(Some(500_000), None);
            let mut seed = RouteSeed::default();
            seed.locked_vias.push(Via {
                net: n2,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(400),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx = StaticIndex::build(&board, &seed).unwrap();
            assert_eq!(
                check_segment_static(
                    &idx,
                    Segment::new(
                        Point::nm(8_000_000, 10_799_000),
                        Point::nm(12_000_000, 10_799_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                ),
                Err(StaticBlocker::LockedVia(0))
            );
            assert_eq!(
                check_segment_static(
                    &idx,
                    Segment::new(
                        Point::nm(8_000_000, 10_800_000),
                        Point::nm(12_000_000, 10_800_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                ),
                Ok(())
            );
            assert_eq!(
                check_segment_static(
                    &idx,
                    Segment::new(
                        Point::nm(8_000_000, 10_850_000),
                        Point::nm(12_000_000, 10_850_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                ),
                Ok(())
            );
        }
        {
            let (board, n1, n2) = make_board(None, None);
            let mut seed = RouteSeed::default();
            seed.locked_vias.push(Via {
                net: n2,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::ZERO,
                drill: Nm::from_um(800),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx = StaticIndex::build(&board, &seed).unwrap();
            assert_eq!(
                check_segment_static(
                    &idx,
                    Segment::new(
                        Point::nm(8_000_000, 10_300_000),
                        Point::nm(12_000_000, 10_300_000)
                    ),
                    Nm::from_um(200),
                    0,
                    n1,
                ),
                Ok(())
            );
        }

        // 2. Via vs foreign SMD pad hole_clr (line 624).
        {
            let (mut board, n1, n2) = make_board(Some(500_000), None);
            board.pads.push(pcb_core::Pad {
                id: pcb_core::PadId(0),
                name: "P0".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(10.0, 10.0),
                copper_offset: Point::ORIGIN,
                shape: pcb_core::PadShape::Circle {
                    diameter: Nm::from_mm(1.0),
                },
                rotation_mdeg: 0,
                layers: LayerSet::Single(LayerId::TOP),
                net: Some(n2),
                drill: None,
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            // pad_r=500k, via_r=300k, via_drill_r=200k, clr=150k, min_hole_clr=500k.
            // cu center req = 950k, hole center req = 1_200k.
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(11_199_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::Pad(0))
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(11_200_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(11_250_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );

            board.rules.min_hole_clearance = None;
            let idx0 = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            assert_eq!(
                check_via_static(
                    &idx0,
                    Point::nm(10_750_000, 10_000_000),
                    Nm::ZERO,
                    Nm::from_um(800),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
        }

        // 3. Via vs foreign LockedTrack hole_violated (line 712).
        {
            let (mut board, n1, n2) = make_board(Some(500_000), None);
            let mut seed = RouteSeed::default();
            seed.locked_tracks.push(Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(8.0, 10.0),
                end: Point::mm(12.0, 10.0),
                width: Nm::from_um(200),
            });
            let idx = StaticIndex::build(&board, &seed).unwrap();
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_000_000, 10_799_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::LockedTrack(0))
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_000_000, 10_800_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_000_000, 10_850_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );

            board.rules.min_hole_clearance = None;
            let idx0 = StaticIndex::build(&board, &seed).unwrap();
            assert_eq!(
                check_via_static(
                    &idx0,
                    Point::nm(10_000_000, 10_300_000),
                    Nm::ZERO,
                    Nm::from_um(800),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
        }

        // 4. Via vs LockedVia h2h & both asymmetric hole_clr branches (lines 737, 745-748).
        {
            let (board, n1, _) = make_board(None, Some(400_000));
            let mut seed = RouteSeed::default();
            seed.locked_vias.push(Via {
                net: n1,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx = StaticIndex::build(&board, &seed).unwrap();
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_699_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::DrillOverlapLockedVia(0))
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_700_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
        }
        {
            let (mut board, n1, n2) = make_board(Some(500_000), None);
            let mut seed_a = RouteSeed::default();
            seed_a.locked_vias.push(Via {
                net: n2,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(1000),
                drill: Nm::from_um(200),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx_a = StaticIndex::build(&board, &seed_a).unwrap();
            assert_eq!(
                check_via_static(
                    &idx_a,
                    Point::nm(11_149_000, 10_000_000),
                    Nm::from_um(400),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::LockedVia(0))
            );
            assert_eq!(
                check_via_static(
                    &idx_a,
                    Point::nm(11_150_000, 10_000_000),
                    Nm::from_um(400),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
            assert_eq!(
                check_via_static(
                    &idx_a,
                    Point::nm(11_200_000, 10_000_000),
                    Nm::from_um(400),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );

            let mut seed_b = RouteSeed::default();
            seed_b.locked_vias.push(Via {
                net: n2,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(400),
                drill: Nm::from_um(300),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx_b = StaticIndex::build(&board, &seed_b).unwrap();
            assert_eq!(
                check_via_static(
                    &idx_b,
                    Point::nm(11_149_000, 10_000_000),
                    Nm::from_um(1000),
                    Nm::from_um(200),
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::LockedVia(0))
            );
            assert_eq!(
                check_via_static(
                    &idx_b,
                    Point::nm(11_150_000, 10_000_000),
                    Nm::from_um(1000),
                    Nm::from_um(200),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );

            board.rules.min_hole_clearance = None;
            let mut seed_0 = RouteSeed::default();
            seed_0.locked_vias.push(Via {
                net: n2,
                position: Point::mm(10.0, 10.0),
                diameter: Nm::from_um(400),
                drill: Nm::from_um(100),
                start_layer: LayerId::TOP,
                end_layer: LayerId::BOTTOM,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx_0 = StaticIndex::build(&board, &seed_0).unwrap();
            assert_eq!(
                check_via_static(
                    &idx_0,
                    Point::nm(10_400_000, 10_000_000),
                    Nm::ZERO,
                    Nm::from_um(600),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
        }

        // 5. Via vs foreign LockedZone hole_clr (lines 779-787).
        {
            let (mut board, n1, n2) = make_board(Some(500_000), None);
            let seed = RouteSeed::default();
            let locked_zones = vec![FilledZone {
                net: n2,
                layer: LayerId::TOP,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    4.0, 4.0, 10.0, 16.0,
                )))],
            }];
            let idx = StaticIndex::build_with_zones(&board, &seed, &locked_zones).unwrap();
            // Zone right edge at x=10mm. via=(600k, 400k), clr=150k, min_hole_clr=500k.
            // cu req = 450k, hole req = 700k (x=10.7mm).
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_699_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::LockedZone(0))
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_700_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_750_000, 10_000_000),
                    Nm::from_um(600),
                    Nm::from_um(400),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
            // Zero-dia, zero-drill via at d=400k (< 500k): kills line 780 `+` -> `*`.
            assert_eq!(
                check_via_static(
                    &idx,
                    Point::nm(10_400_000, 10_000_000),
                    Nm::ZERO,
                    Nm::ZERO,
                    0,
                    1,
                    n1,
                ),
                Err(StaticBlocker::LockedZone(0))
            );

            board.rules.min_hole_clearance = None;
            let idx0 = StaticIndex::build_with_zones(&board, &seed, &locked_zones).unwrap();
            assert_eq!(
                check_via_static(
                    &idx0,
                    Point::nm(10_250_000, 10_000_000),
                    Nm::ZERO,
                    Nm::from_um(800),
                    0,
                    1,
                    n1,
                ),
                Ok(())
            );
        }

        // 6. has_same_net_tht_pad_covering_layers with non-zero copper_offset (line 863 || -> &&).
        {
            let (mut board, n1, _) = make_board(None, None);
            let pad_pos = Point::mm(10.0, 10.0);
            board.pads.push(pcb_core::Pad {
                id: pcb_core::PadId(0),
                name: "OFF_THT".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: pad_pos,
                copper_offset: Point::mm(0.2, 0.0),
                shape: pcb_core::PadShape::Circle {
                    diameter: Nm::from_mm(1.6),
                },
                rotation_mdeg: 0,
                layers: LayerSet::All,
                net: Some(n1),
                drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
                zone_connect: None,
                clearance: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
            let idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
            let copper_c = board.pads[0].copper_center();
            assert_ne!(copper_c, pad_pos);
            assert!(has_same_net_tht_pad_covering_layers(
                &idx,
                pad_pos,
                n1,
                &[0, 1]
            ));
            assert!(has_same_net_tht_pad_covering_layers(
                &idx,
                copper_c,
                n1,
                &[0, 1]
            ));
        }
    }
}
