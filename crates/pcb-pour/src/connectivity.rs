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
#[cfg(feature = "parallel")]
use rayon::prelude::*;

#[cfg(feature = "parallel")]
use crate::should_parallelize;
use crate::{DeadCopperIsland, PourResult};

/// Contact tolerance (10 nm) matching `pcb-drc::connectivity::CONTACT_EPS_NM`.
const CONTACT_EPS_NM: f64 = 10.0;

/// A candidate filled zone group before dead-copper pruning.
#[derive(Clone, Debug, PartialEq, Eq)]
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
        for _ in 0..self.parent.len() {
            let p = self.parent[x];
            if p == x {
                return x;
            }
            self.parent[x] = self.parent[p];
            x = self.parent[x];
        }
        unreachable!("UnionFind parent cycle")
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

fn pad_touches_pad(a: &Pad, b: &Pad, layers: &[LayerId]) -> bool {
    layers
        .iter()
        .any(|&l| a.layers.contains(l) && b.layers.contains(l))
        && pad_to_pad_distance_nm(a, b) <= CONTACT_EPS_NM
}

fn pad_touches_track(pad: &Pad, track: &Track) -> bool {
    pad.layers.contains(track.layer)
        && segment_to_pad_distance_nm(track.segment(), pad)
            <= track.width.half_f64() + CONTACT_EPS_NM
}

fn pad_touches_via(pad: &Pad, via: &Via, layers: &[LayerId]) -> bool {
    layers
        .iter()
        .any(|&l| pad.layers.contains(l) && via.spans_layer(l))
        && point_to_pad_distance_nm(via.position, pad) <= via.diameter.half_f64() + CONTACT_EPS_NM
}

fn track_touches_track(a: &Track, b: &Track) -> bool {
    a.layer == b.layer
        && segment_to_segment_distance_nm(a.segment(), b.segment())
            <= a.width.half_f64() + b.width.half_f64() + CONTACT_EPS_NM
}

fn track_touches_via(track: &Track, via: &Via) -> bool {
    via.spans_layer(track.layer)
        && point_to_segment_distance_nm(via.position, track.segment())
            <= track.width.half_f64() + via.diameter.half_f64() + CONTACT_EPS_NM
}

fn via_touches_via(a: &Via, b: &Via, layers: &[LayerId]) -> bool {
    layers.iter().any(|&l| a.spans_layer(l) && b.spans_layer(l))
        && a.position.distance_nm(b.position)
            <= a.diameter.half_f64() + b.diameter.half_f64() + CONTACT_EPS_NM
}

fn pad_touches_zone_poly(
    pad: &Pad,
    pad_bbox: Rect,
    layer: LayerId,
    poly: &IndexedFilledPolygon<'_>,
) -> bool {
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
) -> bool {
    if track.layer != layer {
        return false;
    }
    let seg = track.segment();
    if poly.contains_point(seg.start) {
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
) -> bool {
    if !via.spans_layer(layer) {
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

/// Build the multi-layer electrical contact `UnionFind` for a single net's pads, tracks, vias,
/// and indexed copper polygons.
///
/// Node layout in the returned `UnionFind`:
/// - `0..pads.len()` — pads
/// - `t_off..v_off` — tracks
/// - `v_off..z_off` — vias
/// - `z_off..total` — polygons
///
/// Returns `(uf, z_off, total)`.
fn build_net_connectivity(
    pads: &[&Pad],
    net_tracks: &[&Track],
    net_vias: &[&Via],
    polys: &[(LayerId, Option<(&IndexedFilledPolygon<'_>, Rect)>)],
    layer_ids: &[LayerId],
    eps: Nm,
) -> (UnionFind, usize, usize) {
    let pad_bboxes: Vec<Rect> = pads.iter().map(|p| pad_connectivity_bbox(p, eps)).collect();
    let track_bboxes: Vec<Rect> = net_tracks
        .iter()
        .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + eps.0)))
        .collect();
    let via_bboxes: Vec<Rect> = net_vias
        .iter()
        .map(|v| {
            let size = v.diameter.max(v.drill);
            Rect::from_center_size(v.position, size, size).expand(eps)
        })
        .collect();

    let t_off = pads.len();
    let v_off = t_off + net_tracks.len();
    let z_off = v_off + net_vias.len();
    let total = z_off + polys.len();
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
        polys
            .iter()
            .enumerate()
            .filter_map(|(i, &(_, entry))| {
                entry.map(|(_, bbox)| AabbEntry {
                    bbox,
                    index: i as u32,
                })
            })
            .collect(),
    );

    // Pad <-> Pad, Track, Via, Zone
    for (i, &pa) in pads.iter().enumerate() {
        let abb = pad_bboxes[i];
        pad_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            if uf.find(i) != uf.find(j) && pad_touches_pad(pa, pads[j], layer_ids) {
                uf.union(i, j);
            }
        });
        track_tree.query(abb, |ti_u32| {
            let ti = ti_u32 as usize;
            let t_node = t_off + ti;
            if uf.find(i) != uf.find(t_node) && pad_touches_track(pa, net_tracks[ti]) {
                uf.union(i, t_node);
            }
        });
        via_tree.query(abb, |vi_u32| {
            let vi = vi_u32 as usize;
            let v_node = v_off + vi;
            if uf.find(i) != uf.find(v_node) && pad_touches_via(pa, net_vias[vi], layer_ids) {
                uf.union(i, v_node);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            let z_node = z_off + zi;
            if uf.find(i) != uf.find(z_node)
                && let (layer, Some((idx, _))) = polys[zi]
                && pad_touches_zone_poly(pa, abb, layer, idx)
            {
                uf.union(i, z_node);
            }
        });
    }

    // Track <-> Track, Via, Zone
    for (i, &ta) in net_tracks.iter().enumerate() {
        let abb = track_bboxes[i];
        let ta_node = t_off + i;
        track_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            let tb_node = t_off + j;
            if uf.find(ta_node) != uf.find(tb_node) && track_touches_track(ta, net_tracks[j]) {
                uf.union(ta_node, tb_node);
            }
        });
        via_tree.query(abb, |vi_u32| {
            let vi = vi_u32 as usize;
            let v_node = v_off + vi;
            if uf.find(ta_node) != uf.find(v_node) && track_touches_via(ta, net_vias[vi]) {
                uf.union(ta_node, v_node);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            let z_node = z_off + zi;
            if uf.find(ta_node) != uf.find(z_node)
                && let (layer, Some((idx, _))) = polys[zi]
                && track_touches_zone_poly(ta, abb, layer, idx)
            {
                uf.union(ta_node, z_node);
            }
        });
    }

    // Via <-> Via, Zone
    for (i, &va) in net_vias.iter().enumerate() {
        let abb = via_bboxes[i];
        let va_node = v_off + i;
        via_tree.query(abb, |j_u32| {
            let j = j_u32 as usize;
            let vb_node = v_off + j;
            if uf.find(va_node) != uf.find(vb_node) && via_touches_via(va, net_vias[j], layer_ids) {
                uf.union(va_node, vb_node);
            }
        });
        zone_tree.query(abb, |zi_u32| {
            let zi = zi_u32 as usize;
            let z_node = z_off + zi;
            if uf.find(va_node) != uf.find(z_node)
                && let (layer, Some((idx, _))) = polys[zi]
                && via_touches_zone_poly(va, abb, layer, idx)
            {
                uf.union(va_node, z_node);
            }
        });
    }

    // Zone <-> Zone (same layer)
    for (i, &(layer_a, entry_a)) in polys.iter().enumerate() {
        let Some((idx_a, bb_a)) = entry_a else {
            continue;
        };
        let za_node = z_off + i;
        zone_tree.query(bb_a, |j_u32| {
            let j = j_u32 as usize;
            let zb_node = z_off + j;
            if uf.find(za_node) != uf.find(zb_node)
                && let (layer_b, Some((idx_b, _))) = polys[j]
                && layer_a == layer_b
                && indexed_filled_polygons_within_distance_nm(idx_a, idx_b, CONTACT_EPS_NM)
            {
                uf.union(za_node, zb_node);
            }
        });
    }

    (uf, z_off, total)
}

/// Partition `candidates_by_layer` into live **Filled Copper Zones** and **Dead Copper** islands
/// (applying each candidate zone's `island_removal` policy while exposing both pruned
/// and retained dead islands in [`PourResult::dead_copper`]).
///
/// When executing inside a multi-threaded caller Rayon pool, builds [`IndexedFilledPolygon`]s
/// and runs per-net connectivity analysis in parallel while collecting results in deterministic
/// candidate/polygon and first-seen `zone_nets` order.
pub(crate) fn extract_and_prune_dead_copper(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
    candidates_by_layer: &[Vec<CandidateZone>],
) -> PourResult {
    let candidates: Vec<&CandidateZone> = candidates_by_layer
        .iter()
        .flat_map(|layer_cands| layer_cands.iter())
        .collect();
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
        eps: Nm,
    ) -> Option<FlatPoly<'a>> {
        let indexed = IndexedFilledPolygon::new(poly);
        let raw_bbox = indexed.bbox()?;
        Some(FlatPoly {
            cand_idx: ci,
            poly_idx: pi,
            net: cand.net,
            layer: cand.layer,
            island_removal: cand.island_removal,
            indexed,
            bbox: raw_bbox.expand(eps),
        })
    }

    #[cfg(feature = "parallel")]
    let flat_polys: Vec<FlatPoly<'_>> = if should_parallelize(poly_tasks.len()) {
        poly_tasks
            .par_iter()
            .filter_map(|task| build_flat_poly(task, eps))
            .collect()
    } else {
        poly_tasks
            .iter()
            .filter_map(|task| build_flat_poly(task, eps))
            .collect()
    };
    #[cfg(not(feature = "parallel"))]
    let flat_polys: Vec<FlatPoly<'_>> = poly_tasks
        .iter()
        .filter_map(|task| build_flat_poly(task, eps))
        .collect();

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

        let poly_entries: Vec<(LayerId, Option<(&IndexedFilledPolygon<'_>, Rect)>)> = net_polys
            .iter()
            .map(|&flat_i| {
                let fp = &flat_polys[flat_i];
                (fp.layer, Some((&fp.indexed, fp.bbox)))
            })
            .collect();

        let (mut uf, z_off, total) = build_net_connectivity(
            &pads,
            &net_tracks,
            &net_vias,
            &poly_entries,
            &layer_ids,
            eps,
        );

        // Mark roots reachable from at least one same-net pad.
        let mut root_has_pad = vec![false; total];
        for pi in 0..pads.len() {
            let r = uf.find(pi);
            root_has_pad[r] = true;
        }

        // Extract every dead copper island and decide pruning per `island_removal`.
        let mut net_dead = Vec::new();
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

    #[cfg(feature = "parallel")]
    let per_net_dead: Vec<Vec<(usize, usize, DeadCopperIsland)>> =
        if should_parallelize(zone_nets.len()) {
            zone_nets.par_iter().map(analyze_net).collect()
        } else {
            zone_nets.iter().map(analyze_net).collect()
        };
    #[cfg(not(feature = "parallel"))]
    let per_net_dead: Vec<Vec<(usize, usize, DeadCopperIsland)>> =
        zone_nets.iter().map(analyze_net).collect();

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
    for (ci, &cand) in candidates.iter().enumerate() {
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

    let poly_entries: Vec<(LayerId, Option<(&IndexedFilledPolygon<'_>, Rect)>)> = islands
        .iter()
        .zip(indexed_islands.iter())
        .map(|(isl, (idx, bb))| {
            let entry = idx.as_ref().zip(*bb);
            (isl.layer, entry)
        })
        .collect();

    let (mut uf, z_off, total) = build_net_connectivity(
        &pads,
        &net_tracks,
        &net_vias,
        &poly_entries,
        &layer_ids,
        eps,
    );

    // Assign compact component IDs to all roots referenced by pads or islands.
    let mut root_to_comp: Vec<Option<usize>> = vec![None; total];
    let mut comp_has_pad: Vec<bool> = Vec::new();
    let mut pad_comp = Vec::with_capacity(pads.len());

    for i in 0..pads.len() {
        let r = uf.find(i);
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
            position: Point::new(Nm(x), Nm(y)),
            shape: PadShape::Circle { diameter: Nm(size) },
            rotation_mdeg: 0,
            drill: drill.map(Nm),
            layers,
            net: Some(net),
            zone_connect: None,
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
        Via {
            position: Point::new(Nm(x), Nm(y)),
            diameter: Nm(diameter),
            drill: Nm(diameter / 2),
            start_layer: start,
            end_layer: end,
            net,
        }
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
    fn contact_predicates_enforce_layers_and_exact_thresholds() {
        let l0 = LayerId::TOP;
        let l1 = LayerId::BOTTOM;
        let layers = [l0, l1];
        let eps = Nm(10);
        let net = NetId(1);

        // pad_touches_pad: same layer within 10 nm, outside 10 nm, and different layers overlapping.
        let p0 = mk_pad(0, 0, 0, 100, LayerSet::Single(l0), None, net);
        let p_touch = mk_pad(1, 105, 0, 100, LayerSet::Single(l0), None, net); // dist 5 <= 10
        let p_far = mk_pad(2, 115, 0, 100, LayerSet::Single(l0), None, net); // dist 15 > 10
        let p_other_layer = mk_pad(3, 0, 0, 100, LayerSet::Single(l1), None, net);
        assert!(pad_touches_pad(&p0, &p_touch, &layers));
        assert!(!pad_touches_pad(&p0, &p_far, &layers));
        assert!(!pad_touches_pad(&p0, &p_other_layer, &layers));

        // pad_touches_track: width=100 -> half=50, threshold=60 from pad edge (pad radius=50 => center dist 110).
        let t_touch = mk_track(105, 0, 200, 0, 100, l0, net); // seg-to-pad dist = 55 <= 60
        let t_far = mk_track(115, 0, 200, 0, 100, l0, net); // seg-to-pad dist = 65 > 60
        let t_other = mk_track(0, 0, 100, 0, 100, l1, net);
        assert!(pad_touches_track(&p0, &t_touch));
        assert!(!pad_touches_track(&p0, &t_far));
        assert!(!pad_touches_track(&p0, &t_other));

        // pad_touches_via: via diameter=100 -> half=50, threshold=60 from pad edge.
        let v_touch = mk_via(105, 0, 100, l0, l1, net); // point-to-pad = 55 <= 60
        let v_far = mk_via(115, 0, 100, l0, l1, net); // point-to-pad = 65 > 60
        let v_other = mk_via(0, 0, 100, l1, l1, net);
        assert!(pad_touches_via(&p0, &v_touch, &layers));
        assert!(!pad_touches_via(&p0, &v_far, &layers));
        assert!(!pad_touches_via(&p0, &v_other, &layers));

        // track_touches_track: widths 100 + 100 -> halves 50+50=100, threshold=110.
        let ta = mk_track(0, 0, 100, 0, 100, l0, net);
        let tb_touch = mk_track(0, 105, 100, 105, 100, l0, net); // dist 105 <= 110
        let tb_far = mk_track(0, 115, 100, 115, 100, l0, net); // dist 115 > 110
        let tb_other = mk_track(0, 0, 100, 0, 100, l1, net);
        assert!(track_touches_track(&ta, &tb_touch));
        assert!(!track_touches_track(&ta, &tb_far));
        assert!(!track_touches_track(&ta, &tb_other));

        // track_touches_via: track width 100 + via diam 100 -> threshold=110.
        let vt_touch = mk_via(50, 105, 100, l0, l1, net);
        let vt_far = mk_via(50, 115, 100, l0, l1, net);
        let vt_other = mk_via(50, 0, 100, l1, l1, net);
        assert!(track_touches_via(&ta, &vt_touch));
        assert!(!track_touches_via(&ta, &vt_far));
        assert!(!track_touches_via(&ta, &vt_other));

        // via_touches_via: diam 100 + diam 100 -> threshold=110.
        let va = mk_via(0, 0, 100, l0, l0, net);
        let vb_touch = mk_via(105, 0, 100, l0, l1, net);
        let vb_far = mk_via(115, 0, 100, l0, l1, net);
        let vb_other = mk_via(0, 0, 100, l1, l1, net);
        assert!(via_touches_via(&va, &vb_touch, &layers));
        assert!(!via_touches_via(&va, &vb_far, &layers));
        assert!(!via_touches_via(&va, &vb_other, &layers));

        // Zone polygon at [0..1000, 0..1000] on l0.
        let poly = mk_square(0, 0, 1000, 1000);
        let idx = IndexedFilledPolygon::new(&poly);

        // pad_touches_zone_poly: flashed pad outside edge (dist 5 vs 15).
        let pf_touch = mk_pad(4, 1055, 500, 100, LayerSet::Single(l0), None, net); // edge dist 5 <= 10
        let pf_far = mk_pad(5, 1065, 500, 100, LayerSet::Single(l0), None, net); // edge dist 15 > 10
        assert!(pad_touches_zone_poly(
            &pf_touch,
            pad_connectivity_bbox(&pf_touch, eps),
            l0,
            &idx
        ));
        assert!(!pad_touches_zone_poly(
            &pf_far,
            pad_connectivity_bbox(&pf_far, eps),
            l0,
            &idx
        ));

        // pad_touches_zone_poly: unflashed THT drill barrel (drill=100 -> threshold=60).
        let pd_touch = mk_pad(6, 1055, 500, 40, LayerSet::Single(l1), Some(100), net); // dist 55 <= 60
        // Place pd_far diagonally outside corner (1000, 1000) so edge_query hits the edges
        // while Euclidean distance is 50*sqrt(2) ≈ 70.71 > 60 (kills `+ -> *` in threshold).
        let pd_far = mk_pad(7, 1050, 1050, 40, LayerSet::Single(l1), Some(100), net);
        assert!(pad_touches_zone_poly(
            &pd_touch,
            pad_connectivity_bbox(&pd_touch, eps),
            l0,
            &idx
        ));
        assert!(!pad_touches_zone_poly(
            &pd_far,
            pad_connectivity_bbox(&pd_far, eps),
            l0,
            &idx
        ));

        // track_touches_zone_poly: track width=100 -> threshold=60 (dist 55 vs 65).
        let tz_touch = mk_track(1055, 200, 1055, 800, 100, l0, net);
        let tz_far = mk_track(1065, 200, 1065, 800, 100, l0, net);
        let tz_other = mk_track(500, 200, 500, 800, 100, l1, net);
        let tb = |t: &Track| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + eps.0));
        assert!(track_touches_zone_poly(&tz_touch, tb(&tz_touch), l0, &idx));
        assert!(!track_touches_zone_poly(&tz_far, tb(&tz_far), l0, &idx));
        assert!(!track_touches_zone_poly(&tz_other, tb(&tz_other), l0, &idx));

        // via_touches_zone_poly: via diam=100 -> threshold=60.
        // Place vz_far diagonally outside corner (1000, 1000) so edge_query hits the edges
        // while Euclidean distance is 50*sqrt(2) ≈ 70.71 > 60 (kills `+ -> *` in threshold).
        let vz_touch = mk_via(1055, 500, 100, l0, l1, net);
        let vz_far = mk_via(1050, 1050, 100, l0, l1, net);
        let vz_other = mk_via(500, 500, 100, l1, l1, net);
        let vb = |v: &Via| Rect::from_center_size(v.position, v.diameter, v.diameter).expand(eps);
        assert!(via_touches_zone_poly(&vz_touch, vb(&vz_touch), l0, &idx));
        assert!(!via_touches_zone_poly(&vz_far, vb(&vz_far), l0, &idx));
        assert!(!via_touches_zone_poly(&vz_other, vb(&vz_other), l0, &idx));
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
