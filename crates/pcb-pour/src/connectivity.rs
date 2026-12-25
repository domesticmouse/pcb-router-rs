//! Multi-layer electrical connectivity analysis and **Dead Copper** island extraction/pruning.
//!
//! Mirrors `pcb-drc`'s exact `Electrical Contact` rules so islands classified as live by
//! `pcb-pour` are guaranteed connected in `pcb-drc`, and islands classified as **Dead Copper**
//! are exposed in [`PourResult::dead_copper`] (both pruned and retained per
//! `ZoneOutline::island_removal`).

use std::ops::ControlFlow;

use pcb_core::distance::{
    indexed_filled_polygons_within_distance_nm, pad_to_pad_distance_nm, point_to_pad_distance_nm,
    point_to_segment_distance_nm, segment_to_pad_distance_nm, segment_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon};
use pcb_core::{
    Board, FilledPolygon, FilledZone, FilledZoneKind, IslandRemoval, LayerId, NetId, Nm, Pad,
    Point, Rect, Track, Via,
};

use crate::{DeadCopperIsland, PourResult};

/// Contact tolerance (10 nm) matching `pcb-drc::connectivity::CONTACT_EPS_NM`.
const CONTACT_EPS_NM: f64 = 10.0;

/// A candidate filled zone group before dead-copper pruning.
pub(crate) struct CandidateZone {
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) clearance: Option<Nm>,
    pub(crate) island_removal: IslandRemoval,
    pub(crate) polygons: Vec<FilledPolygon>,
}

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[ra] = rb;
        }
    }
}

fn pad_connectivity_bbox(pad: &Pad, eps: Nm) -> Rect {
    let mut bb = pad.bbox();
    if let Some(drill) = pad.drill {
        let drill_bb = Rect::from_center_size(pad.position, drill, drill);
        bb = Rect {
            min: Point::new(bb.min.x.min(drill_bb.min.x), bb.min.y.min(drill_bb.min.y)),
            max: Point::new(bb.max.x.max(drill_bb.max.x), bb.max.y.max(drill_bb.max.y)),
        };
    }
    bb.expand(eps)
}

fn pad_touches_pad(a: &Pad, a_bbox: Rect, b: &Pad, b_bbox: Rect, layers: &[LayerId]) -> bool {
    if !a_bbox.intersects(b_bbox) {
        return false;
    }
    if !layers
        .iter()
        .any(|&l| a.layers.contains(l) && b.layers.contains(l))
    {
        return false;
    }
    pad_to_pad_distance_nm(a, b) <= CONTACT_EPS_NM
}

fn pad_touches_track(pad: &Pad, pad_bbox: Rect, track: &Track, track_bbox: Rect) -> bool {
    if !pad.layers.contains(track.layer) || !pad_bbox.intersects(track_bbox) {
        return false;
    }
    segment_to_pad_distance_nm(track.segment(), pad) <= track.width.half_f64() + CONTACT_EPS_NM
}

fn pad_touches_via(
    pad: &Pad,
    pad_bbox: Rect,
    via: &Via,
    via_bbox: Rect,
    layers: &[LayerId],
) -> bool {
    if !pad_bbox.intersects(via_bbox) {
        return false;
    }
    if !layers
        .iter()
        .any(|&l| pad.layers.contains(l) && via.spans_layer(l))
    {
        return false;
    }
    point_to_pad_distance_nm(via.position, pad) <= via.diameter.half_f64() + CONTACT_EPS_NM
}

fn track_touches_track(a: &Track, a_bbox: Rect, b: &Track, b_bbox: Rect) -> bool {
    if a.layer != b.layer || !a_bbox.intersects(b_bbox) {
        return false;
    }
    segment_to_segment_distance_nm(a.segment(), b.segment())
        <= a.width.half_f64() + b.width.half_f64() + CONTACT_EPS_NM
}

fn track_touches_via(track: &Track, track_bbox: Rect, via: &Via, via_bbox: Rect) -> bool {
    if !via.spans_layer(track.layer) || !track_bbox.intersects(via_bbox) {
        return false;
    }
    point_to_segment_distance_nm(via.position, track.segment())
        <= track.width.half_f64() + via.diameter.half_f64() + CONTACT_EPS_NM
}

fn via_touches_via(a: &Via, a_bbox: Rect, b: &Via, b_bbox: Rect, layers: &[LayerId]) -> bool {
    if !a_bbox.intersects(b_bbox) {
        return false;
    }
    if !layers.iter().any(|&l| a.spans_layer(l) && b.spans_layer(l)) {
        return false;
    }
    a.position.distance_nm(b.position)
        <= a.diameter.half_f64() + b.diameter.half_f64() + CONTACT_EPS_NM
}

fn pad_touches_zone_poly(
    pad: &Pad,
    pad_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    poly_bbox: Rect,
) -> bool {
    if !pad_bbox.intersects(poly_bbox) {
        return false;
    }
    if pad.layers.contains(layer) {
        if poly.contains_point(pad.position) {
            return true;
        }
        let edge_query = pad_bbox.expand(Nm(1));
        return poly
            .query_all_edges_while(edge_query, |edge| {
                if segment_to_pad_distance_nm(edge, pad) <= CONTACT_EPS_NM {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break();
    }
    if let Some(drill) = pad.drill {
        if poly.contains_point(pad.position) {
            return true;
        }
        let threshold = drill.half_f64() + CONTACT_EPS_NM;
        let edge_query = pad_bbox.expand(Nm(1));
        return poly
            .query_all_edges_while(edge_query, |edge| {
                if point_to_segment_distance_nm(pad.position, edge) <= threshold {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break();
    }
    false
}

fn track_touches_zone_poly(
    track: &Track,
    track_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    poly_bbox: Rect,
) -> bool {
    if track.layer != layer || !track_bbox.intersects(poly_bbox) {
        return false;
    }
    let seg = track.segment();
    if poly.contains_point(seg.start) || poly.contains_point(seg.end) {
        return true;
    }
    let threshold = track.width.half_f64() + CONTACT_EPS_NM;
    poly.query_all_edges_while(track_bbox, |edge| {
        if segment_to_segment_distance_nm(seg, edge) <= threshold {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

fn via_touches_zone_poly(
    via: &Via,
    via_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
    poly_bbox: Rect,
) -> bool {
    if !via.spans_layer(layer) || !via_bbox.intersects(poly_bbox) {
        return false;
    }
    if poly.contains_point(via.position) {
        return true;
    }
    let threshold = via.diameter.half_f64() + CONTACT_EPS_NM;
    let edge_query = via_bbox.expand(Nm(1));
    poly.query_all_edges_while(edge_query, |edge| {
        if point_to_segment_distance_nm(via.position, edge) <= threshold {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

/// Partition `candidates` into live **Filled Copper Zones** and **Dead Copper** islands
/// (applying each candidate zone's `island_removal` policy while exposing both pruned
/// and retained dead islands in [`PourResult::dead_copper`]).
pub(crate) fn extract_and_prune_dead_copper(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
    candidates: Vec<CandidateZone>,
) -> PourResult {
    if candidates.is_empty() {
        return PourResult::default();
    }

    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();

    // Flat index of every candidate polygon across all candidate zones.
    struct FlatPoly<'a> {
        cand_idx: usize,
        poly_idx: usize,
        net: NetId,
        layer: LayerId,
        island_removal: IslandRemoval,
        indexed: IndexedFilledPolygon<'a>,
        bbox: Rect,
    }

    let mut flat_polys: Vec<FlatPoly<'_>> = Vec::new();
    for (ci, cand) in candidates.iter().enumerate() {
        for (pi, poly) in cand.polygons.iter().enumerate() {
            if !poly.is_valid() {
                continue;
            }
            let indexed = IndexedFilledPolygon::new(poly);
            let Some(raw_bbox) = indexed.bbox() else {
                continue;
            };
            flat_polys.push(FlatPoly {
                cand_idx: ci,
                poly_idx: pi,
                net: cand.net,
                layer: cand.layer,
                island_removal: cand.island_removal,
                indexed,
                bbox: raw_bbox.expand(eps),
            });
        }
    }

    // Track per-candidate-polygon disposition: `keep[cand_idx][poly_idx]`.
    let mut keep: Vec<Vec<bool>> = candidates
        .iter()
        .map(|c| vec![true; c.polygons.len()])
        .collect();
    let mut dead_copper: Vec<DeadCopperIsland> = Vec::new();

    // Collect distinct nets present in candidate zones in deterministic order.
    let mut zone_nets: Vec<NetId> = Vec::new();
    for cand in &candidates {
        if !zone_nets.contains(&cand.net) {
            zone_nets.push(cand.net);
        }
    }

    for net_id in zone_nets {
        let pads: Vec<&Pad> = board
            .pads
            .iter()
            .filter(|p| p.net == Some(net_id))
            .collect();

        // Consistent with ADR-0007 / pcb-drc: 0-pad nets have no pad-based connectivity
        // requirement and are not flagged as Dead Copper.
        if pads.is_empty() {
            continue;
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
            continue;
        }

        let pad_bboxes: Vec<Rect> = pads.iter().map(|p| pad_connectivity_bbox(p, eps)).collect();
        let track_bboxes: Vec<Rect> = net_tracks
            .iter()
            .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + eps.0 + 1)))
            .collect();
        let via_bboxes: Vec<Rect> = net_vias
            .iter()
            .map(|v| {
                let size = v.diameter.max(v.drill);
                Rect::from_center_size(v.position, size, size).expand(eps)
            })
            .collect();

        let p_off = 0usize;
        let t_off = pads.len();
        let v_off = t_off + net_tracks.len();
        let z_off = v_off + net_vias.len();
        let total = z_off + net_polys.len();
        let mut uf = UnionFind::new(total);

        let pad_tree = AabbTree::build(
            pad_bboxes
                .iter()
                .enumerate()
                .map(|(i, &bbox)| AabbEntry {
                    bbox,
                    index: i as u32,
                })
                .collect(),
        );
        let track_tree = AabbTree::build(
            track_bboxes
                .iter()
                .enumerate()
                .map(|(i, &bbox)| AabbEntry {
                    bbox,
                    index: i as u32,
                })
                .collect(),
        );
        let via_tree = AabbTree::build(
            via_bboxes
                .iter()
                .enumerate()
                .map(|(i, &bbox)| AabbEntry {
                    bbox,
                    index: i as u32,
                })
                .collect(),
        );
        let zone_tree = AabbTree::build(
            net_polys
                .iter()
                .enumerate()
                .map(|(local_i, &flat_i)| AabbEntry {
                    bbox: flat_polys[flat_i].bbox,
                    index: local_i as u32,
                })
                .collect(),
        );

        // Pad <-> Pad, Track, Via, Zone
        for (i, &pa) in pads.iter().enumerate() {
            let abb = pad_bboxes[i];
            pad_tree.query(abb, |j_u32| {
                let j = j_u32 as usize;
                if j > i
                    && uf.find(p_off + i) != uf.find(p_off + j)
                    && pad_touches_pad(pa, abb, pads[j], pad_bboxes[j], &layer_ids)
                {
                    uf.union(p_off + i, p_off + j);
                }
            });
            track_tree.query(abb, |ti_u32| {
                let ti = ti_u32 as usize;
                if uf.find(p_off + i) != uf.find(t_off + ti)
                    && pad_touches_track(pa, abb, net_tracks[ti], track_bboxes[ti])
                {
                    uf.union(p_off + i, t_off + ti);
                }
            });
            via_tree.query(abb, |vi_u32| {
                let vi = vi_u32 as usize;
                if uf.find(p_off + i) != uf.find(v_off + vi)
                    && pad_touches_via(pa, abb, net_vias[vi], via_bboxes[vi], &layer_ids)
                {
                    uf.union(p_off + i, v_off + vi);
                }
            });
            zone_tree.query(abb, |zi_u32| {
                let zi = zi_u32 as usize;
                if uf.find(p_off + i) != uf.find(z_off + zi) {
                    let fp = &flat_polys[net_polys[zi]];
                    if pad_touches_zone_poly(pa, abb, fp.layer, &fp.indexed, fp.bbox) {
                        uf.union(p_off + i, z_off + zi);
                    }
                }
            });
        }

        // Track <-> Track, Via, Zone
        for (i, &ta) in net_tracks.iter().enumerate() {
            let abb = track_bboxes[i];
            track_tree.query(abb, |j_u32| {
                let j = j_u32 as usize;
                if j > i
                    && uf.find(t_off + i) != uf.find(t_off + j)
                    && track_touches_track(ta, abb, net_tracks[j], track_bboxes[j])
                {
                    uf.union(t_off + i, t_off + j);
                }
            });
            via_tree.query(abb, |vi_u32| {
                let vi = vi_u32 as usize;
                if uf.find(t_off + i) != uf.find(v_off + vi)
                    && track_touches_via(ta, abb, net_vias[vi], via_bboxes[vi])
                {
                    uf.union(t_off + i, v_off + vi);
                }
            });
            zone_tree.query(abb, |zi_u32| {
                let zi = zi_u32 as usize;
                if uf.find(t_off + i) != uf.find(z_off + zi) {
                    let fp = &flat_polys[net_polys[zi]];
                    if track_touches_zone_poly(ta, abb, fp.layer, &fp.indexed, fp.bbox) {
                        uf.union(t_off + i, z_off + zi);
                    }
                }
            });
        }

        // Via <-> Via, Zone
        for (i, &va) in net_vias.iter().enumerate() {
            let abb = via_bboxes[i];
            via_tree.query(abb, |j_u32| {
                let j = j_u32 as usize;
                if j > i
                    && uf.find(v_off + i) != uf.find(v_off + j)
                    && via_touches_via(va, abb, net_vias[j], via_bboxes[j], &layer_ids)
                {
                    uf.union(v_off + i, v_off + j);
                }
            });
            zone_tree.query(abb, |zi_u32| {
                let zi = zi_u32 as usize;
                if uf.find(v_off + i) != uf.find(z_off + zi) {
                    let fp = &flat_polys[net_polys[zi]];
                    if via_touches_zone_poly(va, abb, fp.layer, &fp.indexed, fp.bbox) {
                        uf.union(v_off + i, z_off + zi);
                    }
                }
            });
        }

        // Zone <-> Zone (same layer)
        for (local_a, &flat_a) in net_polys.iter().enumerate() {
            let fa = &flat_polys[flat_a];
            zone_tree.query(fa.bbox, |local_b_u32| {
                let local_b = local_b_u32 as usize;
                if local_b > local_a && uf.find(z_off + local_a) != uf.find(z_off + local_b) {
                    let fb = &flat_polys[net_polys[local_b]];
                    if fa.layer == fb.layer
                        && fa.bbox.intersects(fb.bbox)
                        && indexed_filled_polygons_within_distance_nm(
                            &fa.indexed,
                            &fb.indexed,
                            CONTACT_EPS_NM,
                        )
                    {
                        uf.union(z_off + local_a, z_off + local_b);
                    }
                }
            });
        }

        // Mark roots reachable from at least one same-net pad.
        let mut root_has_pad = vec![false; total];
        for pi in 0..pads.len() {
            let r = uf.find(p_off + pi);
            root_has_pad[r] = true;
        }

        // Extract every dead copper island and decide pruning per `island_removal`.
        for (local_i, &flat_i) in net_polys.iter().enumerate() {
            let root = uf.find(z_off + local_i);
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
            if pruned {
                keep[fp.cand_idx][fp.poly_idx] = false;
            }
            dead_copper.push(DeadCopperIsland {
                net: fp.net,
                layer: fp.layer,
                polygon: candidates[fp.cand_idx].polygons[fp.poly_idx].clone(),
                area_nm2,
                pruned,
            });
        }
    }

    drop(flat_polys);

    let mut zones = Vec::with_capacity(candidates.len());
    for (ci, cand) in candidates.into_iter().enumerate() {
        let polygons: Vec<FilledPolygon> = cand
            .polygons
            .into_iter()
            .enumerate()
            .filter(|(pi, _)| keep[ci][*pi])
            .map(|(_, p)| p)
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

    PourResult { zones, dead_copper }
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
/// and `islands` (using the exact same `CONTACT_EPS_NM` contact rules as `pcb-drc`).
pub(crate) fn analyze_net_components(
    board: &Board,
    net_id: NetId,
    tracks: &[Track],
    vias: &[Via],
    islands: &[NetIslandRef<'_>],
) -> NetComponentAnalysis {
    let eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let layer_ids: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();

    let pads: Vec<&Pad> = board
        .pads
        .iter()
        .filter(|p| p.net == Some(net_id))
        .collect();
    let net_tracks: Vec<&Track> = tracks.iter().filter(|t| t.net == net_id).collect();
    let net_vias: Vec<&Via> = vias.iter().filter(|v| v.net == net_id).collect();

    let pad_bboxes: Vec<Rect> = pads.iter().map(|p| pad_connectivity_bbox(p, eps)).collect();
    let track_bboxes: Vec<Rect> = net_tracks
        .iter()
        .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + eps.0 + 1)))
        .collect();
    let via_bboxes: Vec<Rect> = net_vias
        .iter()
        .map(|v| {
            let size = v.diameter.max(v.drill);
            Rect::from_center_size(v.position, size, size).expand(eps)
        })
        .collect();

    let indexed_islands: Vec<(Option<IndexedFilledPolygon<'_>>, Option<Rect>)> = islands
        .iter()
        .map(|isl| {
            if isl.polygon.is_valid() {
                let idx = IndexedFilledPolygon::new(isl.polygon);
                let bb = idx.bbox().map(|r| r.expand(eps));
                (Some(idx), bb)
            } else {
                (None, None)
            }
        })
        .collect();

    let p_off = 0usize;
    let t_off = pads.len();
    let v_off = t_off + net_tracks.len();
    let z_off = v_off + net_vias.len();
    let total = z_off + islands.len();
    let mut uf = UnionFind::new(total);

    let pad_tree = AabbTree::build(
        pad_bboxes
            .iter()
            .enumerate()
            .map(|(i, &bbox)| AabbEntry {
                bbox,
                index: i as u32,
            })
            .collect(),
    );
    let track_tree = AabbTree::build(
        track_bboxes
            .iter()
            .enumerate()
            .map(|(i, &bbox)| AabbEntry {
                bbox,
                index: i as u32,
            })
            .collect(),
    );
    let via_tree = AabbTree::build(
        via_bboxes
            .iter()
            .enumerate()
            .map(|(i, &bbox)| AabbEntry {
                bbox,
                index: i as u32,
            })
            .collect(),
    );
    let zone_tree = AabbTree::build(
        indexed_islands
            .iter()
            .enumerate()
            .filter_map(|(i, (_, bb))| {
                bb.map(|bbox| AabbEntry {
                    bbox,
                    index: i as u32,
                })
            })
            .collect(),
    );

    // Pad <-> Pad, Track, Via, Island
    for (i, &pa) in pads.iter().enumerate() {
        let abb = pad_bboxes[i];
        pad_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            if j > i
                && uf.find(p_off + i) != uf.find(p_off + j)
                && pad_touches_pad(pa, abb, pads[j], pad_bboxes[j], &layer_ids)
            {
                uf.union(p_off + i, p_off + j);
            }
        });
        track_tree.query(abb, |ti_u32| {
            let ti = ti_u32 as usize;
            if uf.find(p_off + i) != uf.find(t_off + ti)
                && pad_touches_track(pa, abb, net_tracks[ti], track_bboxes[ti])
            {
                uf.union(p_off + i, t_off + ti);
            }
        });
        via_tree.query(abb, |vi_u32| {
            let vi = vi_u32 as usize;
            if uf.find(p_off + i) != uf.find(v_off + vi)
                && pad_touches_via(pa, abb, net_vias[vi], via_bboxes[vi], &layer_ids)
            {
                uf.union(p_off + i, v_off + vi);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            if uf.find(p_off + i) != uf.find(z_off + zi)
                && let (Some(idx), Some(zbb)) = &indexed_islands[zi]
                && pad_touches_zone_poly(pa, abb, islands[zi].layer, idx, *zbb)
            {
                uf.union(p_off + i, z_off + zi);
            }
        });
    }

    // Track <-> Track, Via, Island
    for (i, &ta) in net_tracks.iter().enumerate() {
        let abb = track_bboxes[i];
        track_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            if j > i
                && uf.find(t_off + i) != uf.find(t_off + j)
                && track_touches_track(ta, abb, net_tracks[j], track_bboxes[j])
            {
                uf.union(t_off + i, t_off + j);
            }
        });
        via_tree.query(abb, |vi_u32| {
            let vi = vi_u32 as usize;
            if uf.find(t_off + i) != uf.find(v_off + vi)
                && track_touches_via(ta, abb, net_vias[vi], via_bboxes[vi])
            {
                uf.union(t_off + i, v_off + vi);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            if uf.find(t_off + i) != uf.find(z_off + zi)
                && let (Some(idx), Some(zbb)) = &indexed_islands[zi]
                && track_touches_zone_poly(ta, abb, islands[zi].layer, idx, *zbb)
            {
                uf.union(t_off + i, z_off + zi);
            }
        });
    }

    // Via <-> Via, Island
    for (i, &va) in net_vias.iter().enumerate() {
        let abb = via_bboxes[i];
        via_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            if j > i
                && uf.find(v_off + i) != uf.find(v_off + j)
                && via_touches_via(va, abb, net_vias[j], via_bboxes[j], &layer_ids)
            {
                uf.union(v_off + i, v_off + j);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            if uf.find(v_off + i) != uf.find(z_off + zi)
                && let (Some(idx), Some(zbb)) = &indexed_islands[zi]
                && via_touches_zone_poly(va, abb, islands[zi].layer, idx, *zbb)
            {
                uf.union(v_off + i, z_off + zi);
            }
        });
    }

    // Island <-> Island (same layer)
    for (i, (idx_a, bb_a)) in indexed_islands.iter().enumerate() {
        let (Some(idx_a), Some(bb_a)) = (idx_a, bb_a) else {
            continue;
        };
        zone_tree.query(*bb_a, |j_u32| {
            let j = j_u32 as usize;
            if j > i
                && uf.find(z_off + i) != uf.find(z_off + j)
                && islands[i].layer == islands[j].layer
                && let (Some(idx_b), Some(bb_b)) = &indexed_islands[j]
                && bb_a.intersects(*bb_b)
                && indexed_filled_polygons_within_distance_nm(idx_a, idx_b, CONTACT_EPS_NM)
            {
                uf.union(z_off + i, z_off + j);
            }
        });
    }

    // Assign compact component IDs to all roots referenced by pads or islands.
    let mut root_to_comp: Vec<Option<usize>> = vec![None; total];
    let mut comp_has_pad: Vec<bool> = Vec::new();
    let mut pad_comp = Vec::with_capacity(pads.len());

    for i in 0..pads.len() {
        let r = uf.find(p_off + i);
        let cid = if let Some(cid) = root_to_comp[r] {
            comp_has_pad[cid] = true;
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
        let r = uf.find(z_off + i);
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
