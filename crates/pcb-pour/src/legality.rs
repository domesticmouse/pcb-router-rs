//! Unified immutable static legality index and exact DRC-matching via/track checks shared by
//! `fanout.rs`, `stitch.rs`, `recovery.rs`, and `emi.rs`.

use std::mem::size_of;
use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_board_margin_nm, point_to_keepout_distance_nm, point_to_pad_distance_nm,
    point_to_segment_distance_nm, segment_to_board_margin_nm, segment_to_keepout_distance_nm,
    segment_to_pad_distance_nm, segment_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{Board, LayerId, NetId, Nm, Point, Rect, Segment, Track, Via};
use rustc_hash::FxHashMap;

/// Extra safety margin (in nm) added to exact DRC checks so floating-point rounding never
/// produces a hairline violation.
pub(crate) const LEGAL_SAFETY_EPS_NM: f64 = 16.0;

/// Fast net-clearance resolver matching `pcb-drc::spatial::NetIndex`.
pub(crate) struct NetClearanceLookup {
    default_clearance: Nm,
    per_net: FxHashMap<NetId, Nm>,
}

impl NetClearanceLookup {
    pub(crate) fn new(board: &Board) -> Self {
        let base = board.rules.effective_min_clearance();
        let default_clearance = board.rules.clearance.max(base);
        let mut per_net = FxHashMap::with_capacity_and_hasher(board.nets.len(), Default::default());
        for net in &board.nets {
            per_net
                .entry(net.id)
                .or_insert_with(|| net.clearance.unwrap_or(board.rules.clearance).max(base));
        }
        Self {
            default_clearance,
            per_net,
        }
    }

    #[inline]
    pub(crate) fn clearance(&self, net: Option<NetId>) -> Nm {
        net.and_then(|n| self.per_net.get(&n).copied())
            .unwrap_or(self.default_clearance)
    }

    #[inline]
    pub(crate) fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        self.clearance(a).max(self.clearance(b))
    }

    #[inline]
    pub(crate) fn heap_bytes(&self) -> usize {
        self.per_net.capacity() * (size_of::<NetId>() + size_of::<Nm>() + 1)
    }
}

/// Immutable, `Sync` board-static spatial index for pad and keepout DRC legality queries.
///
/// Dynamic copper (`tracks` and `vias`) is passed directly as plain slices so callers require
/// zero mutable rollback state across speculative recovery iterations.
pub(crate) struct StaticLegalityIndex {
    pad_tree: AabbTree,
    ko_tree: AabbTree,
    net_clearances: NetClearanceLookup,
    max_board_clr: i64,
    max_pad_extent: i64,
}

impl StaticLegalityIndex {
    /// Build immutable pad and keepout BVHs and net-clearance lookup tables for `board`.
    pub(crate) fn new(board: &Board) -> Self {
        let pad_entries: Vec<AabbEntry> = board
            .pads
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let mut bb = p.bbox();
                if let Some(drill) = p.drill {
                    let dbb = Rect::from_center_size(p.position, drill, drill);
                    bb = Rect {
                        min: Point::new(bb.min.x.min(dbb.min.x), bb.min.y.min(dbb.min.y)),
                        max: Point::new(bb.max.x.max(dbb.max.x), bb.max.y.max(dbb.max.y)),
                    };
                }
                AabbEntry {
                    bbox: bb,
                    index: i as u32,
                }
            })
            .collect();
        let pad_tree = AabbTree::build(pad_entries);

        let ko_entries: Vec<AabbEntry> = board
            .keepouts
            .iter()
            .enumerate()
            .map(|(i, ko)| AabbEntry {
                bbox: ko
                    .polygon
                    .as_ref()
                    .and_then(|p| p.bbox())
                    .unwrap_or(ko.rect),
                index: i as u32,
            })
            .collect();
        let ko_tree = AabbTree::build(ko_entries);

        let net_clearances = NetClearanceLookup::new(board);
        let max_board_clr = board
            .nets
            .iter()
            .filter_map(|n| n.clearance)
            .fold(
                board
                    .rules
                    .clearance
                    .max(board.rules.effective_min_clearance()),
                |a, b| a.max(b),
            )
            .0
            .max(0);

        let max_pad_extent = board.pads.iter().fold(0i64, |acc, p| {
            let d = p.drill.map_or(0, |dr| dr.0.max(0));
            acc.max(p.shape.max_extent().0.max(0)).max(d)
        });

        Self {
            pad_tree,
            ko_tree,
            net_clearances,
            max_board_clr,
            max_pad_extent,
        }
    }

    #[inline]
    pub(crate) fn pad_tree(&self) -> &AabbTree {
        &self.pad_tree
    }

    #[inline]
    pub(crate) fn ko_tree(&self) -> &AabbTree {
        &self.ko_tree
    }

    #[inline]
    pub(crate) fn net_clearances(&self) -> &NetClearanceLookup {
        &self.net_clearances
    }

    #[inline]
    pub(crate) fn max_board_clr(&self) -> i64 {
        self.max_board_clr
    }

    #[inline]
    pub(crate) fn max_pad_extent(&self) -> i64 {
        self.max_pad_extent
    }

    #[inline]
    pub(crate) fn heap_bytes(&self) -> usize {
        self.pad_tree.heap_bytes() + self.ko_tree.heap_bytes() + self.net_clearances.heap_bytes()
    }

    /// Exact DRC-matching legality check for placing a full-stackup **Through-Via** of `net_id`
    /// at `pos` with **Routing Target** dimensions (`via_diameter`, `via_drill`), optionally
    /// adding `extra_clearance_nm` (used by EMI stitching; pass `0` for standard stitching,
    /// fanout, and recovery).
    pub(crate) fn is_via_legal(
        &self,
        board: &Board,
        net_id: NetId,
        pos: Point,
        tracks: &[Track],
        vias: &[Via],
        extra_clearance_nm: i64,
    ) -> bool {
        let via_r = board.rules.via_diameter.half_f64();
        let drill_r = board.rules.via_drill.half_f64();
        let copper_r = via_r.max(drill_r);
        let extra_nm = extra_clearance_nm.max(0);
        let extra = extra_nm as f64;
        let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;
        let copper_r_i64 = copper_r.ceil() as i64;

        // 1. Board edge & interior cutouts margin.
        let edge_clr = board.rules.edge_clearance.0.max(0).max(extra_nm) as f64;
        let edge_req = edge_clr + copper_r + LEGAL_SAFETY_EPS_NM;
        if point_to_board_margin_nm(pos, board) < edge_req {
            return false;
        }

        // 2. Via keepouts on any spanned layer (Through-Via spans all layers).
        let ko_margin = Nm(copper_r_i64
            .saturating_add(extra_nm)
            .saturating_add(eps_i64));
        let ko_query = Rect::new(pos, pos).expand(ko_margin);
        let ko_req = copper_r + extra + LEGAL_SAFETY_EPS_NM;
        if self
            .ko_tree
            .query_while(ko_query, |ki| {
                let ko = &board.keepouts[ki as usize];
                if ko.restrictions.vias && point_to_keepout_distance_nm(pos, ko) < ko_req {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }

        // 3. Pads (foreign clearances + extra, NPTH drills, same-net THT drill overlap, via-in-pad).
        let pad_margin = Nm(copper_r_i64
            .saturating_add(self.max_board_clr)
            .saturating_add(extra_nm)
            .saturating_add(eps_i64));
        let pad_query = Rect::new(pos, pos).expand(pad_margin);
        if self
            .pad_tree
            .query_while(pad_query, |pi| {
                let pad = &board.pads[pi as usize];
                if pad.net == Some(net_id) {
                    if let Some(drill) = pad.drill {
                        let min_drill_dist = drill_r + drill.half_f64() + LEGAL_SAFETY_EPS_NM;
                        if pos.distance_nm(pad.position) < min_drill_dist {
                            return ControlFlow::Break(());
                        }
                    } else if !board.rules.allow_via_in_pad
                        && point_to_pad_distance_nm(pos, pad) < copper_r + LEGAL_SAFETY_EPS_NM
                    {
                        return ControlFlow::Break(());
                    }
                } else {
                    let clr = self
                        .net_clearances
                        .effective_clearance(Some(net_id), pad.net)
                        .0 as f64
                        + extra;
                    if point_to_pad_distance_nm(pos, pad) < copper_r + clr + LEGAL_SAFETY_EPS_NM {
                        return ControlFlow::Break(());
                    }
                    if let Some(drill) = pad.drill {
                        let min_d = drill.half_f64() + copper_r + clr + LEGAL_SAFETY_EPS_NM;
                        if pos.distance_nm(pad.position) < min_d {
                            return ControlFlow::Break(());
                        }
                    }
                }
                ControlFlow::Continue(())
            })
            .is_break()
        {
            return false;
        }

        // 4. Foreign tracks on any layer.
        for track in tracks {
            if track.net == net_id {
                continue;
            }
            let clr = self
                .net_clearances
                .effective_clearance(Some(net_id), Some(track.net))
                .0 as f64
                + extra;
            let req = copper_r + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
            if point_to_segment_distance_nm(pos, track.segment()) < req {
                return false;
            }
        }

        // 5. Existing vias (foreign clearance + extra; same-net drill overlap).
        for via in vias {
            let dist = pos.distance_nm(via.position);
            if via.net == net_id {
                let min_drill = drill_r + via.drill.half_f64() + LEGAL_SAFETY_EPS_NM;
                if dist < min_drill {
                    return false;
                }
            } else {
                let clr = self
                    .net_clearances
                    .effective_clearance(Some(net_id), Some(via.net))
                    .0 as f64
                    + extra;
                let other_r = via.diameter.max(via.drill).half_f64();
                let req = copper_r + other_r + clr + LEGAL_SAFETY_EPS_NM;
                if dist < req {
                    return false;
                }
            }
        }

        true
    }

    /// Exact DRC-matching legality check for placing a straight track segment on `layer`.
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn is_track_legal(
        &self,
        board: &Board,
        net_id: NetId,
        layer: LayerId,
        start: Point,
        end: Point,
        width: Nm,
        tracks: &[Track],
        vias: &[Via],
    ) -> bool {
        let seg = Segment::new(start, end);
        let half_w = width.half_f64();
        let half_w_i64 = half_w.ceil() as i64;
        let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;

        // 1. Board edge & interior cutouts margin.
        let edge_req = board.rules.edge_clearance.0 as f64 + half_w + LEGAL_SAFETY_EPS_NM;
        if segment_to_board_margin_nm(seg, board) < edge_req {
            return false;
        }

        let seg_bbox = Rect::new(start, end);

        // 2. Track keepouts on `layer`.
        let ko_margin = Nm(half_w_i64.saturating_add(eps_i64));
        let ko_query = seg_bbox.expand(ko_margin);
        let ko_req = half_w + LEGAL_SAFETY_EPS_NM;
        if self
            .ko_tree
            .query_while(ko_query, |ki| {
                let ko = &board.keepouts[ki as usize];
                if ko.restrictions.tracks
                    && ko.layers.contains(layer)
                    && segment_to_keepout_distance_nm(seg, ko) < ko_req
                {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return false;
        }

        // 3. Foreign / unconnected / NPTH pads on `layer` (and all-layer drill barrels).
        let pad_margin = Nm(half_w_i64
            .saturating_add(self.max_board_clr)
            .saturating_add(eps_i64));
        let pad_query = seg_bbox.expand(pad_margin);
        if self
            .pad_tree
            .query_while(pad_query, |pi| {
                let pad = &board.pads[pi as usize];
                if pad.net == Some(net_id) {
                    return ControlFlow::Continue(());
                }
                let flashed = pad.layers.contains(layer);
                if !flashed && pad.drill.is_none() {
                    return ControlFlow::Continue(());
                }
                let clr = self
                    .net_clearances
                    .effective_clearance(Some(net_id), pad.net)
                    .0 as f64;
                if flashed
                    && segment_to_pad_distance_nm(seg, pad) < half_w + clr + LEGAL_SAFETY_EPS_NM
                {
                    return ControlFlow::Break(());
                }
                if let Some(drill) = pad.drill {
                    let req = half_w + drill.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
                    if point_to_segment_distance_nm(pad.position, seg) < req {
                        return ControlFlow::Break(());
                    }
                }
                ControlFlow::Continue(())
            })
            .is_break()
        {
            return false;
        }

        // 4. Foreign tracks on `layer`.
        for track in tracks {
            if track.layer != layer || track.net == net_id {
                continue;
            }
            let clr = self
                .net_clearances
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
            let clr = self
                .net_clearances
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
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Keepout, KeepoutRestrictions, Layer, LayerRole, LayerSet, Pad, PadId, PadShape, Polygon,
    };

    use super::*;

    /// Legacy unindexed linear oracle for `is_via_legal` (exact pre-Milestone-1 logic).
    fn linear_is_via_legal(
        board: &Board,
        net_id: NetId,
        pos: Point,
        tracks: &[Track],
        vias: &[Via],
        extra_clearance_nm: i64,
    ) -> bool {
        let net_clr = NetClearanceLookup::new(board);
        let via_r = board.rules.via_diameter.half_f64();
        let drill_r = board.rules.via_drill.half_f64();
        let copper_r = via_r.max(drill_r);
        let extra = extra_clearance_nm.max(0) as f64;

        let edge_clr = board
            .rules
            .edge_clearance
            .0
            .max(0)
            .max(extra_clearance_nm.max(0)) as f64;
        if point_to_board_margin_nm(pos, board) < edge_clr + copper_r + LEGAL_SAFETY_EPS_NM {
            return false;
        }
        for ko in &board.keepouts {
            if ko.restrictions.vias
                && point_to_keepout_distance_nm(pos, ko) < copper_r + extra + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for pad in &board.pads {
            if pad.net == Some(net_id) {
                if let Some(drill) = pad.drill {
                    if pos.distance_nm(pad.position)
                        < drill_r + drill.half_f64() + LEGAL_SAFETY_EPS_NM
                    {
                        return false;
                    }
                } else if !board.rules.allow_via_in_pad
                    && point_to_pad_distance_nm(pos, pad) < copper_r + LEGAL_SAFETY_EPS_NM
                {
                    return false;
                }
            } else {
                let clr = net_clr.effective_clearance(Some(net_id), pad.net).0 as f64 + extra;
                if point_to_pad_distance_nm(pos, pad) < copper_r + clr + LEGAL_SAFETY_EPS_NM {
                    return false;
                }
                if let Some(drill) = pad.drill
                    && pos.distance_nm(pad.position)
                        < drill.half_f64() + copper_r + clr + LEGAL_SAFETY_EPS_NM
                {
                    return false;
                }
            }
        }
        for track in tracks {
            if track.net == net_id {
                continue;
            }
            let clr = net_clr.effective_clearance(Some(net_id), Some(track.net)).0 as f64 + extra;
            if point_to_segment_distance_nm(pos, track.segment())
                < copper_r + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for via in vias {
            let dist = pos.distance_nm(via.position);
            if via.net == net_id {
                if dist < drill_r + via.drill.half_f64() + LEGAL_SAFETY_EPS_NM {
                    return false;
                }
            } else {
                let clr = net_clr.effective_clearance(Some(net_id), Some(via.net)).0 as f64 + extra;
                let other_r = via.diameter.max(via.drill).half_f64();
                if dist < copper_r + other_r + clr + LEGAL_SAFETY_EPS_NM {
                    return false;
                }
            }
        }
        true
    }

    /// Legacy unindexed linear oracle for `is_track_legal` (exact pre-Milestone-1 logic).
    #[expect(clippy::too_many_arguments)]
    fn linear_is_track_legal(
        board: &Board,
        net_id: NetId,
        layer: LayerId,
        start: Point,
        end: Point,
        width: Nm,
        tracks: &[Track],
        vias: &[Via],
    ) -> bool {
        let net_clr = NetClearanceLookup::new(board);
        let seg = Segment::new(start, end);
        let half_w = width.half_f64();
        if segment_to_board_margin_nm(seg, board)
            < board.rules.edge_clearance.0 as f64 + half_w + LEGAL_SAFETY_EPS_NM
        {
            return false;
        }
        for ko in &board.keepouts {
            if ko.restrictions.tracks
                && ko.layers.contains(layer)
                && segment_to_keepout_distance_nm(seg, ko) < half_w + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for pad in &board.pads {
            if pad.net == Some(net_id) {
                continue;
            }
            let flashed = pad.layers.contains(layer);
            if !flashed && pad.drill.is_none() {
                continue;
            }
            let clr = net_clr.effective_clearance(Some(net_id), pad.net).0 as f64;
            if flashed && segment_to_pad_distance_nm(seg, pad) < half_w + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
            if let Some(drill) = pad.drill
                && point_to_segment_distance_nm(pad.position, seg)
                    < half_w + drill.half_f64() + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for track in tracks {
            if track.layer != layer || track.net == net_id {
                continue;
            }
            let clr = net_clr.effective_clearance(Some(net_id), Some(track.net)).0 as f64;
            if segment_to_segment_distance_nm(seg, track.segment())
                < half_w + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        for via in vias {
            if !via.spans_layer(layer) || via.net == net_id {
                continue;
            }
            let clr = net_clr.effective_clearance(Some(net_id), Some(via.net)).0 as f64;
            let other_r = via.diameter.max(via.drill).half_f64();
            if point_to_segment_distance_nm(via.position, seg)
                < half_w + other_r + clr + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        }
        true
    }

    #[test]
    fn static_legality_index_matches_linear_oracle_across_all_boundaries() {
        let mut b = Board::builder("legality_parity", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let hv = b.add_net("HV");
        let sig = b.add_net("SIG");
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ];
        board.rules.edge_clearance = Nm(400_000);
        board.rules.clearance = Nm(200_000);
        board.rules.via_diameter = Nm(600_000);
        board.rules.via_drill = Nm(300_000);
        board
            .nets
            .iter_mut()
            .find(|n| n.id == hv)
            .unwrap()
            .clearance = Some(Nm(500_000));

        // Rect keepout (vias + tracks on F.Cu) and polygon keepout (vias only).
        board.keepouts.push(Keepout {
            name: "rect_ko".to_string(),
            rect: Rect::from_mm(3.0, 3.0, 4.5, 4.5),
            polygon: None,
            layers: LayerSet::Single(LayerId(0)),
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: true,
                copper_pours: false,
            },
        });
        board.keepouts.push(Keepout {
            name: "poly_ko".to_string(),
            rect: Rect::from_mm(0.0, 0.0, 0.0, 0.0),
            polygon: Some(Polygon::new(vec![
                Point::mm(6.0, 3.0),
                Point::mm(7.5, 3.0),
                Point::mm(7.0, 4.5),
            ])),
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        });

        // Pads: same-net SMD, same-net THT, foreign high-clearance rotated rect, foreign drill-only, NPTH.
        board.pads = vec![
            Pad {
                id: PadId(0),
                name: "GND_SMD".into(),
                position: Point::mm(10.0, 10.0),
                shape: PadShape::Circle {
                    diameter: Nm(500_000),
                },
                rotation_mdeg: 0,
                drill: None,
                layers: LayerSet::Single(LayerId(0)),
                net: Some(gnd),
                zone_connect: None,
            },
            Pad {
                id: PadId(1),
                name: "GND_THT".into(),
                position: Point::mm(12.0, 10.0),
                shape: PadShape::Circle {
                    diameter: Nm(900_000),
                },
                rotation_mdeg: 0,
                drill: Some(Nm(450_000)),
                layers: LayerSet::All,
                net: Some(gnd),
                zone_connect: None,
            },
            Pad {
                id: PadId(2),
                name: "HV_RECT".into(),
                position: Point::mm(15.0, 10.0),
                shape: PadShape::Rect {
                    width: Nm(800_000),
                    height: Nm(400_000),
                },
                rotation_mdeg: 45_000,
                drill: None,
                layers: LayerSet::Single(LayerId(0)),
                net: Some(hv),
                zone_connect: None,
            },
            Pad {
                id: PadId(3),
                name: "SIG_UNFLASHED_THT".into(),
                position: Point::mm(10.0, 15.0),
                shape: PadShape::Circle {
                    diameter: Nm(300_000),
                },
                rotation_mdeg: 0,
                drill: Some(Nm(1_100_000)),
                layers: LayerSet::Single(LayerId(2)),
                net: Some(sig),
                zone_connect: None,
            },
            Pad {
                id: PadId(4),
                name: "NPTH".into(),
                position: Point::mm(15.0, 15.0),
                shape: PadShape::Circle {
                    diameter: Nm(200_000),
                },
                rotation_mdeg: 0,
                drill: Some(Nm(1_000_000)),
                layers: LayerSet::All,
                net: None,
                zone_connect: None,
            },
        ];

        let tracks = vec![
            Track {
                net: gnd,
                layer: LayerId(0),
                start: Point::mm(2.0, 10.0),
                end: Point::mm(5.0, 10.0),
                width: Nm(250_000),
            },
            Track {
                net: hv,
                layer: LayerId(0),
                start: Point::mm(2.0, 14.0),
                end: Point::mm(5.0, 14.0),
                width: Nm(250_000),
            },
            Track {
                net: sig,
                layer: LayerId(2),
                start: Point::mm(2.0, 16.0),
                end: Point::mm(5.0, 16.0),
                width: Nm(250_000),
            },
        ];
        let vias = vec![
            Via {
                net: gnd,
                position: Point::mm(8.0, 8.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
            },
            Via {
                net: hv,
                position: Point::mm(12.0, 6.0),
                diameter: Nm(600_000),
                drill: Nm(300_000),
                start_layer: LayerId(0),
                end_layer: LayerId(1),
            },
        ];

        let index = StaticLegalityIndex::new(&board);
        assert_eq!(index.max_board_clr(), 500_000);
        assert_eq!(index.max_pad_extent(), 1_100_000);
        assert!(index.heap_bytes() > 0);

        // Edge-clearance boundary probes including `extra_clearance_nm > edge_clearance`.
        let edge_probes = [
            // extra == 0: 400_000 + 300_000 + 16 = 700_016
            (Point::nm(700_016, 10_000_000), 0),
            (Point::nm(700_015, 10_000_000), 0),
            // extra == 600_000 (> edge_clearance 400_000): 600_000 + 300_000 + 16 = 900_016
            (Point::nm(900_016, 10_000_000), 600_000),
            (Point::nm(900_015, 10_000_000), 600_000),
            // extra == 150_000 (< edge_clearance 400_000): 400_000 + 300_000 + 16 = 700_016
            (Point::nm(700_016, 10_000_000), 150_000),
            (Point::nm(700_015, 10_000_000), 150_000),
            // negative extra clamps to 0
            (Point::nm(700_016, 10_000_000), -50_000),
        ];
        for (pt, extra) in edge_probes {
            assert_eq!(
                index.is_via_legal(&board, gnd, pt, &tracks, &vias, extra),
                linear_is_via_legal(&board, gnd, pt, &tracks, &vias, extra),
                "via edge mismatch at {pt:?} extra={extra}"
            );
        }

        // Dense grid parity across the full board for extra = 0 and extra = 250_000,
        // under both `allow_via_in_pad = false` and `true`.
        for allow_vip in [false, true] {
            board.rules.allow_via_in_pad = allow_vip;
            for extra in [0i64, 250_000] {
                for ix in 0..=20 {
                    for iy in 0..=20 {
                        let p = Point::nm(ix * 1_000_000, iy * 1_000_000);
                        assert_eq!(
                            index.is_via_legal(&board, gnd, p, &tracks, &vias, extra),
                            linear_is_via_legal(&board, gnd, p, &tracks, &vias, extra),
                            "via parity mismatch at {p:?} extra={extra} vip={allow_vip}"
                        );
                    }
                }
            }
        }
        board.rules.allow_via_in_pad = false;

        // Track legality parity across all 3 layers (including edge, keepout, flashed/unflashed pads,
        // and blind vs through vias).
        let segments = [
            // Edge boundary: 400_000 + 100_000 + 16 = 500_016
            (
                Point::nm(500_016, 8_000_000),
                Point::nm(500_016, 12_000_000),
            ),
            (
                Point::nm(500_015, 8_000_000),
                Point::nm(500_015, 12_000_000),
            ),
            // Across rect_ko on F.Cu vs clear on In1/B.Cu
            (Point::mm(2.5, 3.75), Point::mm(5.0, 3.75)),
            // Across poly_ko (vias-only -> legal for tracks)
            (Point::mm(6.0, 3.75), Point::mm(7.5, 3.75)),
            // Near HV_RECT pad (flashed on F.Cu only)
            (Point::mm(14.0, 10.0), Point::mm(16.0, 10.0)),
            // Near SIG_UNFLASHED_THT (drill affects all layers!)
            (Point::mm(9.5, 15.0), Point::mm(10.5, 15.0)),
            // Near NPTH drill
            (Point::mm(14.5, 15.0), Point::mm(15.5, 15.0)),
            // Near HV blind via (spans L0..L1, not L2)
            (Point::mm(11.5, 6.0), Point::mm(12.5, 6.0)),
            // Near HV track on F.Cu and SIG track on B.Cu
            (Point::mm(3.0, 13.5), Point::mm(4.0, 14.5)),
            (Point::mm(3.0, 15.5), Point::mm(4.0, 16.5)),
            // Clearly open area
            (Point::mm(17.5, 2.0), Point::mm(18.5, 2.0)),
        ];
        for layer in [LayerId(0), LayerId(1), LayerId(2)] {
            for (s, e) in segments {
                assert_eq!(
                    index.is_track_legal(&board, gnd, layer, s, e, Nm(200_000), &tracks, &vias),
                    linear_is_track_legal(&board, gnd, layer, s, e, Nm(200_000), &tracks, &vias),
                    "track parity mismatch on {layer:?} {s:?}->{e:?}"
                );
            }
        }
    }
}
