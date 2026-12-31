//! Spatial pour indices, foreign power-plane anti-pad web checks, and live-pour
//! **Electrical Contact** `LayerMask` caches for EMI stitching.

use std::ops::ControlFlow;

use pcb_core::distance::point_to_segment_distance_nm;
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{Board, FilledZoneKind, LayerId, LayerRole, NetId, Nm, Point, Rect, Via};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::PourResult;
use crate::connectivity::{
    CONTACT_EPS_NM, pad_connectivity_bbox, pad_touches_zone_poly, via_connectivity_bbox,
    via_touches_zone_poly,
};
use crate::geom::{CIRCLE_SIDES, circumscribed_radius};
use crate::legality::{DynamicCopperIndex, LEGAL_SAFETY_EPS_NM, StaticLegalityIndex};

/// Compact copper-layer bitset indexed by board stackup position (`0..board.layers.len()`).
///
/// Stores layers `0..64` inline with zero heap allocation and falls back to `high` words for
/// boards with more than 64 copper layers.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(super) struct LayerMask {
    pub(super) low: u64,
    pub(super) high: Vec<u64>,
}

impl LayerMask {
    #[inline]
    pub(super) fn insert(&mut self, layer_idx: usize) {
        if layer_idx < 64 {
            self.low |= 1u64 << layer_idx;
        } else {
            let bit_idx = layer_idx - 64;
            let word = bit_idx / 64;
            let bit = bit_idx % 64;
            if self.high.len() <= word {
                self.high.resize(word + 1, 0);
            }
            self.high[word] |= 1u64 << bit;
        }
    }

    #[inline]
    pub(super) fn count(&self) -> usize {
        self.low.count_ones() as usize
            + self
                .high
                .iter()
                .map(|w| w.count_ones() as usize)
                .sum::<usize>()
    }

    #[inline]
    pub(super) fn intersects(&self, other: &Self) -> bool {
        if (self.low & other.low) != 0 {
            return true;
        }
        self.high
            .iter()
            .zip(other.high.iter())
            .any(|(&a, &b)| (a & b) != 0)
    }

    #[inline]
    pub(super) fn contains_all(&self, required: &Self) -> bool {
        if (self.low & required.low) != required.low {
            return false;
        }
        for (i, &req_w) in required.high.iter().enumerate() {
            if (self.high.get(i).copied().unwrap_or(0) & req_w) != req_w {
                return false;
            }
        }
        true
    }
}

/// Precomputed live-pour **Electrical Contact** layer masks for baseline + newly placed vias and
/// baseline **Through-Hole Pads (THT)**.
pub(super) struct ContactMaskTable {
    pub(super) via_masks: Vec<LayerMask>,
    pub(super) pad_masks: Vec<LayerMask>,
}

impl ContactMaskTable {
    pub(super) fn build(board: &Board, base_vias: &[Via], pour_index: &NetPourIndex<'_>) -> Self {
        let eps = Nm(CONTACT_EPS_NM.ceil() as i64);

        let mut via_masks = Vec::with_capacity(base_vias.len());
        for via in base_vias {
            let mut mask = LayerMask::default();
            if pour_index.is_valid_layer(via.start_layer)
                && pour_index.is_valid_layer(via.end_layer)
                && let Some(layers) = pour_index.by_net.get(&via.net)
            {
                let via_bb = via_connectivity_bbox(via, eps);
                for (&layer_id, layer_polys) in layers {
                    if !via.spans_layer(layer_id) {
                        continue;
                    }
                    if layer_polys.polys.iter().any(|(ipoly, bb)| {
                        bb.expand(eps).intersects(via_bb)
                            && via_touches_zone_poly(via, via_bb, layer_id, ipoly)
                    }) {
                        mask.insert(layer_polys.layer_idx);
                    }
                }
            }
            via_masks.push(mask);
        }

        let mut pad_masks = Vec::with_capacity(board.pads.len());
        for pad in &board.pads {
            let mut mask = LayerMask::default();
            if pad.drill.is_some()
                && let Some(net_id) = pad.net
                && let Some(layers) = pour_index.by_net.get(&net_id)
            {
                let pad_bb = pad_connectivity_bbox(pad, eps);
                for (&layer_id, layer_polys) in layers {
                    if layer_polys.polys.iter().any(|(ipoly, bb)| {
                        bb.expand(eps).intersects(pad_bb)
                            && pad_touches_zone_poly(pad, pad_bb, layer_id, ipoly)
                    }) {
                        mask.insert(layer_polys.layer_idx);
                    }
                }
            }
            pad_masks.push(mask);
        }

        Self {
            via_masks,
            pad_masks,
        }
    }
}

/// Indexed polygons on a single poured layer alongside its stackup position.
struct LayerPourPolys<'a> {
    layer_idx: usize,
    polys: Vec<(IndexedFilledPolygon<'a>, Rect)>,
}

/// Indexed poured **Filled Copper Zones** per target net and layer for fast containment
/// and neighborhood queries.
pub(super) struct NetPourIndex<'a> {
    /// Stackup index lookup for valid board layers.
    layer_idx_map: FxHashMap<LayerId, usize>,
    /// `by_net[net_id]` maps `LayerId` -> indexed polygons + bounding boxes on that layer.
    by_net: FxHashMap<NetId, FxHashMap<LayerId, LayerPourPolys<'a>>>,
}

impl<'a> NetPourIndex<'a> {
    pub(super) fn build(board: &Board, pour: &'a PourResult, target_nets: &[NetId]) -> Self {
        let layer_idx_map: FxHashMap<LayerId, usize> = board
            .layers
            .iter()
            .enumerate()
            .map(|(i, l)| (l.id, i))
            .collect();
        let target_set: FxHashSet<NetId> = target_nets.iter().copied().collect();
        let mut by_net: FxHashMap<NetId, FxHashMap<LayerId, LayerPourPolys<'a>>> =
            FxHashMap::default();

        for zone in &pour.zones {
            let Some(&layer_idx) = layer_idx_map.get(&zone.layer) else {
                continue;
            };
            if zone.kind != FilledZoneKind::Pour || !target_set.contains(&zone.net) {
                continue;
            }
            for poly in &zone.polygons {
                if !poly.is_valid() {
                    continue;
                }
                let ipoly = IndexedFilledPolygon::new(poly);
                if let Some(bb) = ipoly.bbox() {
                    by_net
                        .entry(zone.net)
                        .or_default()
                        .entry(zone.layer)
                        .or_insert_with(|| LayerPourPolys {
                            layer_idx,
                            polys: Vec::new(),
                        })
                        .polys
                        .push((ipoly, bb));
                }
            }
        }

        Self {
            layer_idx_map,
            by_net,
        }
    }

    #[inline]
    fn is_valid_layer(&self, layer: LayerId) -> bool {
        self.layer_idx_map.contains_key(&layer)
    }

    #[inline]
    pub(super) fn layer_index(&self, layer: LayerId) -> Option<usize> {
        self.layer_idx_map.get(&layer).copied()
    }

    /// Returns `true` if `net_id` has a poured polygon on `layer` containing `pt`.
    #[cfg(test)]
    pub(super) fn contains_on_layer(&self, net_id: NetId, layer: LayerId, pt: Point) -> bool {
        let Some(layers) = self.by_net.get(&net_id) else {
            return false;
        };
        let Some(layer_polys) = layers.get(&layer) else {
            return false;
        };
        layer_polys
            .polys
            .iter()
            .any(|(ipoly, bb)| bb.contains_point(pt) && ipoly.contains_point(pt))
    }

    /// Returns the bitset of stackup layers on which `net_id` has a poured polygon containing `pt`.
    pub(super) fn covered_layer_mask(&self, net_id: NetId, pt: Point) -> LayerMask {
        let mut mask = LayerMask::default();
        let Some(layers) = self.by_net.get(&net_id) else {
            return mask;
        };
        for layer_polys in layers.values() {
            if layer_polys
                .polys
                .iter()
                .any(|(ipoly, bb)| bb.contains_point(pt) && ipoly.contains_point(pt))
            {
                mask.insert(layer_polys.layer_idx);
            }
        }
        mask
    }

    /// Returns the number of distinct layers on which `net_id` has a poured polygon
    /// containing `pt`.
    #[cfg(test)]
    pub(super) fn covered_layer_count(&self, net_id: NetId, pt: Point) -> usize {
        self.covered_layer_mask(net_id, pt).count()
    }

    /// Returns `true` if `net_id` has any poured polygon on `layer` whose bounding box
    /// inflated by `margin_nm` contains `pt`.
    pub(super) fn has_pour_near_on_layer(
        &self,
        net_id: NetId,
        layer: LayerId,
        pt: Point,
        margin_nm: i64,
    ) -> bool {
        let Some(layers) = self.by_net.get(&net_id) else {
            return false;
        };
        let Some(layer_polys) = layers.get(&layer) else {
            return false;
        };
        let m = Nm(margin_nm.max(0));
        layer_polys
            .polys
            .iter()
            .any(|(_, bb)| bb.expand(m).contains_point(pt))
    }
}

/// Pre-indexed **Filled Copper Zones** on `LayerRole::Power` layers for enforcing the hard
/// `foreign_zone.min_thickness` **Anti-Pad** web check (ADR-0010).
struct PowerZoneRecord<'a> {
    layer: LayerId,
    net: NetId,
    clearance_nm: i64,
    min_thickness_nm: i64,
    polys: Vec<(IndexedFilledPolygon<'a>, Rect)>,
}

pub(super) struct ForeignPowerZoneIndex<'a> {
    zones: Vec<PowerZoneRecord<'a>>,
}

impl<'a> ForeignPowerZoneIndex<'a> {
    pub(super) fn build(board: &Board, pour: &'a PourResult) -> Self {
        let power_layers: FxHashSet<LayerId> = board
            .layers
            .iter()
            .filter(|l| l.role == LayerRole::Power)
            .map(|l| l.id)
            .collect();

        if power_layers.is_empty() {
            return Self { zones: Vec::new() };
        }

        // Resolve conservative `(max clearance, max min_thickness)` per `(layer, net)` from
        // declared ZoneOutlines on `LayerRole::Power` layers.
        let mut rules_by_layer_net: FxHashMap<(LayerId, NetId), (i64, i64)> = FxHashMap::default();
        for z in &board.zones {
            if !power_layers.contains(&z.layer) {
                continue;
            }
            rules_by_layer_net
                .entry((z.layer, z.net))
                .and_modify(|(clr, min_t)| {
                    *clr = (*clr).max(z.clearance.0.max(0));
                    *min_t = (*min_t).max(z.min_thickness.0.max(0));
                })
                .or_insert((z.clearance.0.max(0), z.min_thickness.0.max(0)));
        }

        let mut zones = Vec::new();
        for fz in &pour.zones {
            if fz.kind != FilledZoneKind::Pour || !power_layers.contains(&fz.layer) {
                continue;
            }
            let (clr, min_t) = rules_by_layer_net
                .get(&(fz.layer, fz.net))
                .copied()
                .unwrap_or_else(|| {
                    (
                        fz.clearance.map_or(board.rules.clearance.0, |c| c.0).max(0),
                        board.rules.effective_min_trace_width().0.max(0),
                    )
                });
            let mut polys = Vec::new();
            for poly in &fz.polygons {
                if !poly.is_valid() {
                    continue;
                }
                let ipoly = IndexedFilledPolygon::new(poly);
                if let Some(bb) = ipoly.bbox() {
                    polys.push((ipoly, bb));
                }
            }
            if !polys.is_empty() {
                zones.push(PowerZoneRecord {
                    layer: fz.layer,
                    net: fz.net,
                    clearance_nm: clr,
                    min_thickness_nm: min_t,
                    polys,
                });
            }
        }

        Self { zones }
    }

    /// Hard ADR-0010 Anti-Pad web check: returns `true` iff placing a full-stackup
    /// **Through-Via** of `cand_net` at `pos` does NOT leave less than
    /// `foreign_zone.min_thickness` of copper web against any existing foreign **Anti-Pad**,
    /// boundary, or earlier newly-placed EMI via **Anti-Pad** on any foreign
    /// `LayerRole::Power` zone.
    #[expect(clippy::too_many_arguments)]
    pub(super) fn is_safe(
        &self,
        board: &Board,
        cand_net: NetId,
        pos: Point,
        vias: &[Via],
        base_vias_len: usize,
        legality: &StaticLegalityIndex,
        dynamic: &DynamicCopperIndex,
    ) -> bool {
        if self.zones.is_empty() {
            return true;
        }

        let cand_copper_r = crate::geom::effective_via_copper_radius_nm(board, cand_net);
        let cand_drill_r = crate::geom::ceil_half_i64(board.effective_via_drill(cand_net).0);
        let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0);

        for pz in &self.zones {
            if pz.net == cand_net {
                continue;
            }

            let eff_clr = legality
                .net_clearances()
                .effective_clearance(Some(pz.net), Some(cand_net))
                .0
                .max(pz.clearance_nm);
            // Match filler.rs's outward-conservative circumscribed Anti-Pad radius.
            let raw_antipad_r = cand_copper_r
                .saturating_add(eff_clr)
                .max(if min_hole_clr > 0 {
                    cand_drill_r.saturating_add(min_hole_clr)
                } else {
                    0
                });
            let cand_antipad_r_nm = circumscribed_radius(raw_antipad_r, CIRCLE_SIDES);
            let cand_antipad_r = cand_antipad_r_nm as f64;
            let min_web = pz.min_thickness_nm as f64;
            let check_radius_nm = cand_antipad_r_nm
                .saturating_add(pz.min_thickness_nm)
                .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64);
            let check_radius_f = cand_antipad_r + min_web + LEGAL_SAFETY_EPS_NM;

            let mut interacts_with_zone = false;

            for (ipoly, bb) in &pz.polys {
                if !bb.expand(Nm(check_radius_nm)).contains_point(pos) {
                    continue;
                }

                let inside = ipoly.contains_point(pos);
                let query = Rect::new(
                    Point::nm(
                        pos.x.0.saturating_sub(check_radius_nm),
                        pos.y.0.saturating_sub(check_radius_nm),
                    ),
                    Point::nm(
                        pos.x.0.saturating_add(check_radius_nm),
                        pos.y.0.saturating_add(check_radius_nm),
                    ),
                );

                let threshold = if inside {
                    check_radius_f
                } else {
                    cand_antipad_r + LEGAL_SAFETY_EPS_NM
                };

                let too_close = ipoly
                    .query_all_edges_while(query, |edge| {
                        if point_to_segment_distance_nm(pos, edge) < threshold {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break();

                if too_close {
                    return false;
                }
                if inside {
                    interacts_with_zone = true;
                }
            }

            // Also enforce the `min_thickness` web check against every earlier newly-placed
            // EMI via (which has not yet been punched into `pour.zones`), queried via
            // `DynamicCopperIndex` filtered to `via_idx >= base_vias_len`.
            if interacts_with_zone {
                let max_other_clr = legality.max_board_clr().max(pz.clearance_nm);
                let max_other_antipad_r = circumscribed_radius(
                    dynamic.max_via_copper_r().saturating_add(max_other_clr),
                    CIRCLE_SIDES,
                );
                let via_query_r = cand_antipad_r_nm
                    .saturating_add(max_other_antipad_r)
                    .saturating_add(pz.min_thickness_nm)
                    .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64);
                let via_query = Rect::new(pos, pos).expand(Nm(via_query_r));
                let pinched = dynamic
                    .query_vias_while(via_query, |vi| {
                        let idx = vi as usize;
                        if idx < base_vias_len {
                            return ControlFlow::Continue(());
                        }
                        let other = &vias[idx];
                        if other.net == pz.net || !other.spans_layer(pz.layer) {
                            return ControlFlow::Continue(());
                        }
                        let other_copper_r = (other.diameter.max(other.drill).0 + 1) / 2;
                        let other_drill_r = (other.drill.0 + 1) / 2;
                        let other_clr = legality
                            .net_clearances()
                            .effective_clearance(Some(pz.net), Some(other.net))
                            .0
                            .max(pz.clearance_nm);
                        let raw_other_antipad_r =
                            other_copper_r
                                .saturating_add(other_clr)
                                .max(if min_hole_clr > 0 {
                                    other_drill_r.saturating_add(min_hole_clr)
                                } else {
                                    0
                                });
                        let other_antipad_r =
                            circumscribed_radius(raw_other_antipad_r, CIRCLE_SIDES) as f64;
                        let req_dist =
                            cand_antipad_r + other_antipad_r + min_web + LEGAL_SAFETY_EPS_NM;
                        if pos.distance_nm(other.position) < req_dist {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_break();
                if pinched {
                    return false;
                }
            }
        }

        true
    }
}

/// Returns `true` if any existing same-net (`net_id`) via or **Through-Hole Pad (THT)**
/// lies strictly within `dedup_radius_nm` **Centerline Distance** of `pos` AND its precomputed
/// live-pour **Electrical Contact** `LayerMask` satisfies `predicate`.
#[expect(clippy::too_many_arguments)]
pub(super) fn has_same_net_contact_within(
    board: &Board,
    net_id: NetId,
    pos: Point,
    vias: &[Via],
    legality: &StaticLegalityIndex,
    dynamic: &DynamicCopperIndex,
    contact_masks: &ContactMaskTable,
    dedup_radius_nm: f64,
    predicate: impl Fn(&LayerMask) -> bool,
) -> bool {
    if dedup_radius_nm <= 0.0 || !dedup_radius_nm.is_finite() {
        return false;
    }
    let query = Rect::new(pos, pos).expand(Nm(dedup_radius_nm.ceil() as i64));

    if dynamic
        .query_vias_while(query, |vi| {
            let idx = vi as usize;
            let via = &vias[idx];
            if via.net == net_id
                && pos.distance_nm(via.position) < dedup_radius_nm
                && predicate(&contact_masks.via_masks[idx])
            {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        })
        .is_break()
    {
        return true;
    }

    legality
        .pad_tree()
        .query_while(query, |pi| {
            let idx = pi as usize;
            let pad = &board.pads[idx];
            if pad.net == Some(net_id)
                && pad.drill.is_some()
                && pos.distance_nm(pad.position) < dedup_radius_nm
                && predicate(&contact_masks.pad_masks[idx])
            {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        })
        .is_break()
}
