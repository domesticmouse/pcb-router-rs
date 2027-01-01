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
        let q = sbb.expand(Nm(edge_req_ceil));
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
        let q_slot = sbb.expand(Nm(edge_req_ceil));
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
        let q = Rect::new(pos, pos).expand(Nm(edge_req_ceil));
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
        let q_slot = Rect::new(pos, pos).expand(Nm(edge_req_ceil));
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
        let q = sbb.expand(Nm(half_w_ceil + 1));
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
    let q_clr = sbb.expand(Nm(clr_expand));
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
#[cfg(test)]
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
#[cfg(test)]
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
    let q_via = pos_rect.expand(Nm(via_radius_ceil + 1));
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
        let q_drill = pos_rect.expand(Nm(via_drill_radius_ceil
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
    let q_clr = pos_rect.expand(Nm(clr_expand));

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
#[cfg(test)]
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
#[cfg(test)]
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
#[cfg(test)]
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
mod tests;
