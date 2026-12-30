//! Pre-route **Plane Fanout** and **Split Plane** `PlaneTrunk` construction (ADR-0009).
//!
//! Before signal routing begins on 4-layer and N-layer boards with inner **Zone Outlines**:
//! 1. Resolves effective zone geometry on all layers via `(Reverse(priority), zone_index)`
//!    precedence without **Dead Copper** pruning.
//! 2. Runs deterministic pre-route **Plane Fanout** for outer-layer **Surface-Mount Pads (SMD)**
//!    projecting onto:
//!    - an effective inner `LayerRole::Power`-layer **Zone Outline** (unconditionally, even
//!      when the outer layer also carries a pour), or
//!    - an effective inner `LayerRole::Signal`/`Mixed` **Zone Outline** when the pad has no
//!      same-layer pour.
//!
//!    Skips **Through-Hole Pads (THT)** and `PadConnection::None` pads.
//! 3. Prefers 1 dedicated **Through-Via** per SMD pad within `fanout_max_radius_nm` (default
//!    `2 * (via_diameter + effective_clearance)`), uses via-in-pad when `allow_via_in_pad == true`,
//!    falls back to sharing a nearby same-net fanout via or THT pad when constrained, and leaves
//!    un-fannable pads un-fanned without failing.
//! 4. Constructs `Vec<PlaneTrunk>` for effective inner `LayerRole::Power` pours (with foreign
//!    fanout via **Anti-Pads** already cut out) so signal routing routes only out-of-zone and
//!    un-fannable power pads on `Signal`/`Mixed` layers.

use std::cmp::Reverse;
use std::f64::consts::PI;
use std::ops::ControlFlow;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, FilledPolygon, LayerId, LayerRole, NetId, Nm, Pad, PadConnection, PlaneTrunk, Point,
    Rect, Track, Via, ZoneOutline,
};
use rustc_hash::FxHashMap;

use crate::PourError;
use crate::config::{PourPipelineConfig, resolve_escape_max_radius_nm};
use crate::filler::fill_candidate_zones_for_layers;
use crate::legality::{DynamicCopperIndex, LEGAL_SAFETY_EPS_NM, StaticLegalityIndex};
use crate::stitch::make_through_via;

/// Radial ring step (0.1 mm) for concentric escape-via search.
const RING_STEP_NM: i64 = 100_000;

/// 16 search angles ordered: 4 cardinals, 4 diagonals (45°), then 8 half-angles (22.5°).
const SEARCH_ANGLES_RAD: [f64; 16] = [
    0.0,
    PI * 0.5,
    PI,
    PI * 1.5,
    PI * 0.25,
    PI * 0.75,
    PI * 1.25,
    PI * 1.75,
    PI * 0.125,
    PI * 0.375,
    PI * 0.625,
    PI * 0.875,
    PI * 1.125,
    PI * 1.375,
    PI * 1.625,
    PI * 1.875,
];

/// Output of pre-route **Plane Fanout** and **Split Plane** trunk construction.
#[derive(Clone, Debug, Default)]
pub(crate) struct PlaneFanoutOutput {
    /// Locked escape stub tracks emitted by pre-route **Plane Fanout**.
    pub(crate) tracks: Vec<Track>,
    /// Locked full-stackup **Through-Vias** emitted by pre-route **Plane Fanout**.
    pub(crate) vias: Vec<Via>,
    /// Effective inner `LayerRole::Power`-layer pour regions supplied as `RouteSeed::plane_trunks`.
    pub(crate) plane_trunks: Vec<PlaneTrunk>,
    /// Number of SMD pads fanned out with a dedicated **Through-Via** (or via-in-pad).
    pub(crate) dedicated_count: usize,
    /// Number of SMD pads fanned out by sharing a nearby same-net fanout via or THT pad.
    pub(crate) shared_count: usize,
    /// Number of qualifying SMD pads that could not be fanned out (handed off to signal routing).
    pub(crate) unfanned_count: usize,
    /// Number of `fill_candidate_zones` (`i_overlay`) passes executed during Stage 0 fanout.
    pub(crate) fill_calls: u32,
}

fn layer_role(board: &Board, layer_id: LayerId) -> LayerRole {
    board
        .layers
        .iter()
        .find(|l| l.id == layer_id)
        .map(|l| l.role)
        .unwrap_or(LayerRole::Signal)
}

fn layer_allows_tracks(board: &Board, layer_id: LayerId, allow_power_tracks: bool) -> bool {
    match layer_role(board, layer_id) {
        LayerRole::Signal | LayerRole::Mixed => true,
        LayerRole::Power => allow_power_tracks,
        LayerRole::Jumper => false,
    }
}

/// Resolve the winning **Zone Outline** at `pt` on `layer_id` using `(Reverse(priority), zone_index)`.
fn winning_zone_at<'a>(
    sorted_layer_zones: &FxHashMap<LayerId, Vec<&'a ZoneOutline>>,
    layer_id: LayerId,
    pt: Point,
) -> Option<&'a ZoneOutline> {
    let zones = sorted_layer_zones.get(&layer_id)?;
    zones.iter().copied().find(|z| z.outline.contains_point(pt))
}

fn effective_pad_connection(pad: &Pad, zone_default: PadConnection) -> PadConnection {
    match pad.zone_connect.unwrap_or(zone_default) {
        PadConnection::Thermal => PadConnection::Thermal,
        PadConnection::Solid => PadConnection::Solid,
        PadConnection::ThruHoleOnly => {
            if pad.drill.is_some() {
                PadConnection::Thermal
            } else {
                PadConnection::Solid
            }
        }
        PadConnection::None => PadConnection::None,
    }
}

/// Run deterministic pre-route **Plane Fanout** and construct effective inner `Power`-layer
/// `PlaneTrunk`s (ADR-0009).
pub(crate) fn run_plane_fanout(
    board: &Board,
    config: &PourPipelineConfig,
) -> Result<PlaneFanoutOutput, PourError> {
    let (Some(top_layer), Some(bottom_layer)) = (board.top_layer(), board.bottom_layer()) else {
        return Ok(PlaneFanoutOutput::default());
    };

    let is_inner = |layer_id: LayerId| layer_id != top_layer && layer_id != bottom_layer;

    if !board.zones.iter().any(|z| is_inner(z.layer)) {
        return Ok(PlaneFanoutOutput::default());
    }

    // 1. Compute effective zones on inner layers only with (Reverse(priority), zone_index)
    //    precedence, without dead-copper pruning (skipping unused outer-layer pours).
    let pre_candidates = fill_candidate_zones_for_layers(board, &[], &[], |l| is_inner(l.id))?;
    if pre_candidates.is_empty() {
        return Ok(PlaneFanoutOutput {
            fill_calls: 1,
            ..PlaneFanoutOutput::default()
        });
    }

    // Group zone outlines per layer sorted by `(Reverse(priority), zone_index)`.
    let mut sorted_layer_zones: FxHashMap<LayerId, Vec<&ZoneOutline>> = FxHashMap::default();
    let mut indexed_zones: Vec<(usize, &ZoneOutline)> = board.zones.iter().enumerate().collect();
    indexed_zones.sort_by_key(|&(zi, z)| (Reverse(z.priority), zi));
    for (_, z) in indexed_zones {
        sorted_layer_zones.entry(z.layer).or_default().push(z);
    }

    // Compute max priority per net for deterministic ordering.
    let mut max_priority_by_net: FxHashMap<NetId, u32> = FxHashMap::default();
    for z in &board.zones {
        max_priority_by_net
            .entry(z.net)
            .and_modify(|p| *p = (*p).max(z.priority))
            .or_insert(z.priority);
    }

    // Collect effective polygons per `(net, layer)` on inner layers.
    let mut inner_polys_by_net_layer: FxHashMap<(NetId, LayerId), Vec<FilledPolygon>> =
        FxHashMap::default();
    for cand in &pre_candidates {
        if !is_inner(cand.layer) {
            continue;
        }
        let role = layer_role(board, cand.layer);
        if role == LayerRole::Jumper {
            continue;
        }
        let entry = inner_polys_by_net_layer
            .entry((cand.net, cand.layer))
            .or_default();
        for poly in &cand.polygons {
            if poly.is_valid() {
                entry.push(poly.clone());
            }
        }
    }

    // Build spatial indices for inner polygons for fast point-in-polygon queries.
    let indexed_inner_polys: FxHashMap<(NetId, LayerId), Vec<IndexedFilledPolygon<'_>>> =
        inner_polys_by_net_layer
            .iter()
            .map(|(&key, polys)| {
                let idx = polys.iter().map(IndexedFilledPolygon::new).collect();
                (key, idx)
            })
            .collect();

    // Inner layers partitioned by role.
    let (inner_power_layers, inner_sig_mixed_layers): (Vec<LayerId>, Vec<LayerId>) = board
        .layers
        .iter()
        .filter(|l| is_inner(l.id))
        .map(|l| l.id)
        .partition(|&id| layer_role(board, id) == LayerRole::Power);

    // 2. Collect qualifying outer-layer SMD pads and their target inner layer(s).
    struct FanoutTask {
        net_priority: u32,
        track_w: Nm,
        net_id: NetId,
        pad_idx: usize,
        pad_layer: LayerId,
        target_layers: Vec<LayerId>,
    }

    let mut tasks: Vec<FanoutTask> = Vec::new();
    for (pad_idx, pad) in board.pads.iter().enumerate() {
        // Skip THT / NPTH pads and unconnected pads.
        if pad.drill.is_some() {
            continue;
        }
        let Some(net_id) = pad.net else {
            continue;
        };
        if pad.zone_connect == Some(PadConnection::None) {
            continue;
        }

        // Must be an outer-layer SMD pad.
        let pad_layer = if pad.layers.contains(top_layer) {
            top_layer
        } else if pad.layers.contains(bottom_layer) {
            bottom_layer
        } else {
            continue;
        };

        let mut target_layers: Vec<LayerId> = Vec::new();

        // (a) Unconditionally qualify for inner Power-layer zones projecting under `pad`
        //     (even when `pad_layer` also carries a same-net pour).
        for &l in &inner_power_layers {
            if let Some(win) = winning_zone_at(&sorted_layer_zones, l, pad.position)
                && win.net == net_id
                && effective_pad_connection(pad, win.pad_connection) != PadConnection::None
                && indexed_inner_polys
                    .get(&(net_id, l))
                    .is_some_and(|v| !v.is_empty())
            {
                target_layers.push(l);
            }
        }

        // (b) Qualify for inner Signal/Mixed zones ONLY when the pad has NO same-layer pour.
        let has_same_layer_pour = winning_zone_at(&sorted_layer_zones, pad_layer, pad.position)
            .is_some_and(|win| {
                win.net == net_id
                    && effective_pad_connection(pad, win.pad_connection) != PadConnection::None
            });
        if !has_same_layer_pour {
            for &l in &inner_sig_mixed_layers {
                if let Some(win) = winning_zone_at(&sorted_layer_zones, l, pad.position)
                    && win.net == net_id
                    && effective_pad_connection(pad, win.pad_connection) != PadConnection::None
                    && indexed_inner_polys
                        .get(&(net_id, l))
                        .is_some_and(|v| !v.is_empty())
                {
                    target_layers.push(l);
                }
            }
        }

        if !target_layers.is_empty() {
            let net_priority = max_priority_by_net.get(&net_id).copied().unwrap_or(0);
            let track_w = board.effective_trace_width(net_id);
            tasks.push(FanoutTask {
                net_priority,
                track_w,
                net_id,
                pad_idx,
                pad_layer,
                target_layers,
            });
        }
    }

    // Deterministic ordering: descending net priority, descending track width, net_id,
    // pad coordinates, pad_idx (ADR-0014).
    tasks.sort_by_key(|t| {
        let p = board.pads[t.pad_idx].position;
        (
            Reverse(t.net_priority),
            Reverse(t.track_w),
            t.net_id,
            p.x.0,
            p.y.0,
            t.pad_idx,
        )
    });

    // Build stage-local immutable static legality index + ephemeral dynamic copper index.
    let legality = StaticLegalityIndex::new(board);
    let mut dynamic = DynamicCopperIndex::new(board, &[], &[]);

    let mut out = PlaneFanoutOutput {
        fill_calls: 1,
        ..PlaneFanoutOutput::default()
    };
    let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;

    for task in &tasks {
        let pad = &board.pads[task.pad_idx];
        let net_id = task.net_id;
        let pad_layer = task.pad_layer;

        let eff_clr = board.effective_clearance(Some(net_id), None);
        let via_d = board.rules.via_diameter.0;
        let track_w = task.track_w;
        let max_radius = resolve_escape_max_radius_nm(
            config.fanout_max_radius_nm,
            board.rules.via_diameter,
            track_w,
            eff_clr,
        );

        let pad_layer_trackable =
            layer_allows_tracks(board, pad_layer, config.allow_power_layer_tracks);

        let hits_target = |pt: Point, placed_vias: &[Via], dyn_idx: &DynamicCopperIndex| -> bool {
            task.target_layers.iter().any(|&l| {
                let in_pre_poly = indexed_inner_polys
                    .get(&(net_id, l))
                    .is_some_and(|polys| polys.iter().any(|p| p.contains_point(pt)));
                if !in_pre_poly {
                    return false;
                }
                let zone_clr =
                    winning_zone_at(&sorted_layer_zones, l, pt).map_or(Nm::ZERO, |z| z.clearance);
                let query_margin = Nm(legality
                    .max_board_clr()
                    .max(zone_clr.0.max(0))
                    .saturating_add(eps_i64));
                let query_rect = Rect::new(pt, pt).expand(query_margin);
                // Reject points falling inside an already-placed foreign fanout via's effective
                // Anti-Pad on layer `l` (every Stage 0 fanout via is a full-stackup Through-Via).
                dyn_idx
                    .query_vias_while(query_rect, |vi| {
                        let v = &placed_vias[vi as usize];
                        if v.net == net_id {
                            return ControlFlow::Continue(());
                        }
                        let foreign_via_r = v.diameter.max(v.drill).half_f64();
                        let clr = legality
                            .net_clearances()
                            .effective_clearance(Some(net_id), Some(v.net))
                            .max(zone_clr)
                            .0 as f64;
                        if pt.distance_nm(v.position) < foreign_via_r + clr + LEGAL_SAFETY_EPS_NM {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_continue()
            })
        };

        // Priority 1: Via-in-pad when `allow_via_in_pad == true`.
        if board.rules.allow_via_in_pad
            && hits_target(pad.position, &out.vias, &dynamic)
            && legality.is_via_legal_indexed(
                board,
                net_id,
                pad.position,
                &out.tracks,
                &out.vias,
                &dynamic,
                0,
            )
            && let Some(via) = make_through_via(board, net_id, pad.position)
        {
            let vi = out.vias.len();
            out.vias.push(via);
            dynamic.push_via(vi, &out.vias[vi]);
            out.dedicated_count += 1;
            continue;
        }

        // Priority 2/3: Width-first down `board.neckdown_width_ladder(net_id, pad)` (ADR-0014):
        // at each width `w`, try dedicated Through-Via + escape stub across concentric rings
        // (shortest clear ring wins), then fallback to sharing a nearby same-net fanout via or
        // THT pad within `max_radius` (nearest target wins). Step narrower only if neither fits.
        let mut placed = false;
        if pad_layer_trackable {
            let width_ladder = board.neckdown_width_ladder(net_id, pad);
            let mut radii: Vec<i64> = (RING_STEP_NM..max_radius)
                .step_by(RING_STEP_NM as usize)
                .collect();
            radii.push(max_radius);

            let max_r_f64 = max_radius as f64 + 1.0;
            let mut share_targets: Vec<(f64, Point)> = Vec::new();

            // Nearby already-placed same-net fanout vias that hit our target inner layer(s).
            let via_share_query =
                Rect::new(pad.position, pad.position).expand(Nm(max_radius.saturating_add(1)));
            dynamic.query_vias(via_share_query, |vi| {
                let v = &out.vias[vi as usize];
                if v.net != net_id {
                    return;
                }
                let d = pad.position.distance_nm(v.position);
                if d <= max_r_f64 && hits_target(v.position, &out.vias, &dynamic) {
                    share_targets.push((d, v.position));
                }
            });

            // Nearby same-net THT pads piercing our target inner layer(s).
            let query_margin = Nm(max_radius
                .saturating_add(via_d.max(track_w.0))
                .saturating_add(legality.max_board_clr())
                .saturating_add(100_000));
            let search_bbox = Rect::new(pad.position, pad.position).expand(query_margin);
            legality.pad_tree().query(search_bbox, |id| {
                let other = &board.pads[id as usize];
                if other.net != Some(net_id)
                    || other.drill.is_none()
                    || !other.layers.contains(pad_layer)
                    || other.zone_connect == Some(PadConnection::None)
                {
                    return;
                }
                let d = pad.position.distance_nm(other.position);
                if d <= max_r_f64 && hits_target(other.position, &out.vias, &dynamic) {
                    share_targets.push((d, other.position));
                }
            });

            share_targets.sort_by(|a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.x.cmp(&b.1.x))
                    .then_with(|| a.1.y.cmp(&b.1.y))
            });

            'width: for w in width_ladder {
                // Priority 2: Dedicated Through-Via + escape stub at width `w`.
                for &r in &radii {
                    for &angle in &SEARCH_ANGLES_RAD {
                        let cx = pad.position.x.0 + ((r as f64) * angle.cos()).round() as i64;
                        let cy = pad.position.y.0 + ((r as f64) * angle.sin()).round() as i64;
                        let pt = Point::nm(cx, cy);
                        if !hits_target(pt, &out.vias, &dynamic) {
                            continue;
                        }
                        if !legality.is_via_legal_indexed(
                            board,
                            net_id,
                            pt,
                            &out.tracks,
                            &out.vias,
                            &dynamic,
                            0,
                        ) {
                            continue;
                        }
                        if !legality.is_track_legal_indexed(
                            board,
                            net_id,
                            pad_layer,
                            pad.position,
                            pt,
                            w,
                            &out.tracks,
                            &out.vias,
                            &dynamic,
                        ) {
                            continue;
                        }
                        if let Some(via) = make_through_via(board, net_id, pt) {
                            let ti = out.tracks.len();
                            out.tracks.push(Track {
                                net: net_id,
                                layer: pad_layer,
                                start: pad.position,
                                end: pt,
                                width: w,
                            });
                            dynamic.push_track(ti, &out.tracks[ti]);
                            let vi = out.vias.len();
                            out.vias.push(via);
                            dynamic.push_via(vi, &out.vias[vi]);
                            out.dedicated_count += 1;
                            placed = true;
                            break 'width;
                        }
                    }
                }

                // Priority 3: Fallback to sharing a nearby same-net fanout via or THT pad at `w`.
                for &(_, target_pt) in &share_targets {
                    if legality.is_track_legal_indexed(
                        board,
                        net_id,
                        pad_layer,
                        pad.position,
                        target_pt,
                        w,
                        &out.tracks,
                        &out.vias,
                        &dynamic,
                    ) {
                        let ti = out.tracks.len();
                        out.tracks.push(Track {
                            net: net_id,
                            layer: pad_layer,
                            start: pad.position,
                            end: target_pt,
                            width: w,
                        });
                        dynamic.push_track(ti, &out.tracks[ti]);
                        out.shared_count += 1;
                        placed = true;
                        break 'width;
                    }
                }
            }
        }

        if !placed {
            out.unfanned_count += 1;
        }
    }

    // 3. Build `PlaneTrunk`s from effective inner `LayerRole::Power`-layer pours
    //    (recomputed with fanout vias/tracks so foreign fanout Anti-Pads are already carved out,
    //    skipping non-Power layers).
    if !inner_power_layers.is_empty() {
        let trunk_candidates = if out.tracks.is_empty() && out.vias.is_empty() {
            pre_candidates
                .into_iter()
                .filter(|c| layer_role(board, c.layer) == LayerRole::Power)
                .collect()
        } else {
            out.fill_calls += 1;
            fill_candidate_zones_for_layers(board, &out.tracks, &out.vias, |l| {
                is_inner(l.id) && l.role == LayerRole::Power
            })?
        };
        for cand in trunk_candidates {
            for poly in cand.polygons {
                if poly.is_valid() {
                    out.plane_trunks.push(PlaneTrunk {
                        net: cand.net,
                        layer: cand.layer,
                        polygons: vec![poly],
                    });
                }
            }
        }
    }

    Ok(out)
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, Keepout, Layer, LayerId, LayerRole, LayerSet, Nm, PadConnection, Point, Polygon,
        Rect, ZoneOutline,
    };

    use super::*;

    fn is_via_legal_local(
        board: &Board,
        net_id: NetId,
        pos: Point,
        nearby_pads: &[&Pad],
        nearby_keepouts: &[&Keepout],
        tracks: &[Track],
        vias: &[Via],
    ) -> bool {
        let mut b = board.clone();
        b.pads = nearby_pads.iter().map(|p| (*p).clone()).collect();
        b.keepouts = nearby_keepouts.iter().map(|k| (*k).clone()).collect();
        StaticLegalityIndex::new(&b).is_via_legal(&b, net_id, pos, tracks, vias, 0)
    }

    fn is_track_legal_local(
        board: &Board,
        candidate: &Track,
        nearby_pads: &[&Pad],
        nearby_keepouts: &[&Keepout],
        tracks: &[Track],
        vias: &[Via],
    ) -> bool {
        let mut b = board.clone();
        b.pads = nearby_pads.iter().map(|p| (*p).clone()).collect();
        b.keepouts = nearby_keepouts.iter().map(|k| (*k).clone()).collect();
        StaticLegalityIndex::new(&b).is_track_legal(
            &b,
            candidate.net,
            candidate.layer,
            candidate.start,
            candidate.end,
            candidate.width,
            tracks,
            vias,
        )
    }

    fn four_layer_stackup(in1_role: LayerRole, in2_role: LayerRole) -> Vec<Layer> {
        vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", in1_role),
            Layer::with_role(LayerId(2), "In2.Cu", in2_role),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]
    }

    #[test]
    fn fans_out_outer_smd_over_inner_power_even_with_outer_pour_and_skips_tht_and_none() {
        let mut b = Board::builder("fanout_basic", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd = b.add_net("GND");

        // Qualifying F.Cu SMD pad (even though F.Cu also has a GND pour!).
        b.add_smd_circle_pad(
            "G_SMD",
            Point::mm(6.0, 8.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        // THT pad -> must be skipped by Plane Fanout.
        b.add_tht_pad(
            "G_THT",
            Point::mm(12.0, 8.0),
            Nm::from_mm(1.4),
            Nm::from_mm(0.7),
            Some(gnd),
        );
        // PadConnection::None SMD pad -> must be skipped by Plane Fanout.
        b.add_smd_circle_pad(
            "G_NONE",
            Point::mm(18.0, 8.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );

        let full = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5));
        b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250)); // outer F.Cu pour
        b.add_zone(gnd, LayerId(1), full, Nm::from_um(250)); // inner Power In1.Cu pour

        let mut board = b.build();
        board
            .pads
            .iter_mut()
            .find(|p| p.name == "G_NONE")
            .unwrap()
            .zone_connect = Some(PadConnection::None);

        let res =
            run_plane_fanout(&board, &PourPipelineConfig::default()).expect("fanout succeeds");
        assert_eq!(res.dedicated_count, 1, "only G_SMD should fan out");
        assert_eq!(res.shared_count, 0);
        assert_eq!(res.unfanned_count, 0);
        assert_eq!(res.vias.len(), 1);
        assert_eq!(res.tracks.len(), 1);
        assert_eq!(res.vias[0].start_layer, LayerId(0));
        assert_eq!(res.vias[0].end_layer, LayerId(3));
        assert_eq!(res.tracks[0].start, Point::mm(6.0, 8.0));
        assert_eq!(res.tracks[0].end, res.vias[0].position);
        assert_eq!(res.plane_trunks.len(), 1);
        assert_eq!(res.plane_trunks[0].layer, LayerId(1));
    }

    #[test]
    fn inner_signal_mixed_zone_fans_out_only_when_no_same_layer_pour() {
        let mut b = Board::builder("inner_mixed", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Mixed, LayerRole::Signal));
        let gnd = b.add_net("GND");

        // Left pad has NO F.Cu pour -> MUST fan out to inner Mixed zone.
        b.add_smd_circle_pad(
            "G_NO_OUTER",
            Point::mm(6.0, 8.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        // Right pad HAS an F.Cu pour -> must NOT fan out to inner Mixed zone.
        b.add_smd_circle_pad(
            "G_HAS_OUTER",
            Point::mm(18.0, 8.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );

        b.add_zone(
            gnd,
            LayerId(0),
            Polygon::from_rect(Rect::from_mm(14.0, 2.0, 23.0, 14.0)),
            Nm::from_um(250),
        );
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5)),
            Nm::from_um(250),
        );
        let board = b.build();

        let res =
            run_plane_fanout(&board, &PourPipelineConfig::default()).expect("fanout succeeds");
        assert_eq!(res.dedicated_count, 1);
        assert_eq!(res.vias.len(), 1);
        assert_eq!(res.tracks[0].start, Point::mm(6.0, 8.0));
        // Inner Mixed layer is NOT a Power layer -> no Power plane_trunks.
        assert!(res.plane_trunks.is_empty());
    }

    #[test]
    fn via_in_pad_places_via_at_pad_center_with_no_stub() {
        let mut b = Board::builder("vip", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.2),
            LayerId(0),
            Some(gnd),
        );
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 19.5, 13.5)),
            Nm::from_um(250),
        );
        let mut board = b.build();
        board.rules.allow_via_in_pad = true;

        let res =
            run_plane_fanout(&board, &PourPipelineConfig::default()).expect("fanout succeeds");
        assert_eq!(res.dedicated_count, 1);
        assert_eq!(res.vias.len(), 1);
        assert_eq!(res.vias[0].position, Point::mm(10.0, 7.0));
        assert!(
            res.tracks.is_empty(),
            "via-in-pad should emit 0 escape stubs"
        );
    }

    #[test]
    fn falls_back_to_sharing_nearby_same_net_tht_pad_when_via_blocked() {
        let mut b = Board::builder("share_tht", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd = b.add_net("GND");

        // SMD pad at (10, 8) and same-net THT pad 1.3 mm away at (11.3, 8).
        b.add_smd_circle_pad(
            "G_SMD",
            Point::mm(10.0, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd),
        );
        b.add_tht_pad(
            "G_THT",
            Point::mm(11.3, 8.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );

        // Via-only keepout covering the search radius around G_SMD so no dedicated via can be placed,
        // while tracks remain allowed to reach G_THT!
        b.add_keepout_with_restrictions(
            "NO_VIA",
            Rect::from_mm(7.0, 5.0, 13.0, 11.0),
            LayerSet::All,
            pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5)),
            Nm::from_um(250),
        );
        let board = b.build();

        let res =
            run_plane_fanout(&board, &PourPipelineConfig::default()).expect("fanout succeeds");
        assert_eq!(res.dedicated_count, 0);
        assert_eq!(res.shared_count, 1, "should share nearby same-net THT pad");
        assert_eq!(res.unfanned_count, 0);
        assert!(res.vias.is_empty());
        assert_eq!(res.tracks.len(), 1);
        assert_eq!(res.tracks[0].start, Point::mm(10.0, 8.0));
        assert_eq!(res.tracks[0].end, Point::mm(11.3, 8.0));
    }

    #[test]
    fn unfannable_pad_hands_off_gracefully_without_error() {
        let mut b = Board::builder("unfannable", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        b.add_keepout("ALL_KO", Rect::from_mm(7.0, 4.0, 13.0, 10.0), LayerSet::All);
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 19.5, 13.5)),
            Nm::from_um(250),
        );
        let board = b.build();

        let res = run_plane_fanout(&board, &PourPipelineConfig::default())
            .expect("un-fannable pad must not error");
        assert_eq!(res.dedicated_count, 0);
        assert_eq!(res.shared_count, 0);
        assert_eq!(res.unfanned_count, 1);
        assert!(res.vias.is_empty());
        assert!(res.tracks.is_empty());
    }

    #[test]
    fn priority3_share_via_enforces_euclidean_max_radius_not_bbox_corners() {
        // Place pad1 at (8, 8) (fans out a dedicated via near (8.9, 8.9)? Better: allow_via_in_pad
        // places pad1's via at exact (8.0, 8.0), and pad2 is at (9.6, 9.6) with a via-only keepout
        // around pad2 and fanout_max_radius_nm = Some(2.0 mm):
        // dx = 1.6 mm <= 2.0 mm and dy = 1.6 mm <= 2.0 mm (so pad1's via lies INSIDE pad2's square
        // `via_share_query` bbox!), yet Euclidean dist = 1.6*sqrt(2) = 2.263 mm > 2.0 mm!
        // Therefore pad2 must NOT share pad1's via.
        let mut b = Board::builder("share_euclid", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(8.0, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "G2",
            Point::mm(9.6, 9.6),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd),
        );
        // Two via-only keepouts covering `x >= 8.35` and `y >= 8.35`: with via_r = 0.3 mm,
        // any via with `x > 8.05` or `y > 8.05` is blocked (and every point with `x <= 8.05` AND
        // `y <= 8.05` is >= 1.55*sqrt(2) = 2.19 mm > 2.0 mm from G2), while G1 at (8.0, 8.0) has
        // 0.35 mm > 0.300016 mm clearance!
        b.add_keepout_with_restrictions(
            "NO_VIA_G2_R",
            Rect::from_mm(8.35, 7.0, 12.5, 12.5),
            LayerSet::All,
            pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        b.add_keepout_with_restrictions(
            "NO_VIA_G2_T",
            Rect::from_mm(7.0, 8.35, 12.5, 12.5),
            LayerSet::All,
            pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 19.5, 19.5)),
            Nm::from_um(250),
        );
        let mut board = b.build();
        board.rules.allow_via_in_pad = true;

        let cfg = PourPipelineConfig {
            fanout_max_radius_nm: Some(2_000_000),
            ..PourPipelineConfig::default()
        };
        let res = run_plane_fanout(&board, &cfg).expect("fanout");
        assert_eq!(res.dedicated_count, 1);
        assert_eq!(
            res.shared_count, 0,
            "via inside square query bbox but beyond Euclidean max_radius must not be shared"
        );
        assert_eq!(res.unfanned_count, 1);
    }

    #[test]
    fn split_plane_precedence_resolves_priority_and_builds_plane_trunks() {
        let mut b = Board::builder("split_prio", Rect::from_mm(0.0, 0.0, 30.0, 18.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        let v33 = b.add_net("+3V3");
        let v5 = b.add_net("+5V");

        // +3V3 pad inside +3V3-only region -> fans out.
        b.add_smd_circle_pad(
            "P33_IN",
            Point::mm(5.0, 9.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(v33),
        );
        // +3V3 pad inside +5V higher-priority overlap -> NOT over effective +3V3, so NOT fanned out.
        b.add_smd_circle_pad(
            "P33_OVERLAP",
            Point::mm(16.0, 9.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(v33),
        );
        // +5V pad inside overlap -> fans out to +5V.
        b.add_smd_circle_pad(
            "P5_IN",
            Point::mm(22.0, 9.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(v5),
        );

        let mut z33 = ZoneOutline::new(
            v33,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 20.0, 17.0)),
            Nm::from_um(250),
        );
        z33.priority = 0;
        b.add_zone_outline(z33);

        let mut z5 = ZoneOutline::new(
            v5,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(13.0, 1.0, 29.0, 17.0)),
            Nm::from_um(250),
        );
        z5.priority = 1;
        b.add_zone_outline(z5);

        let board = b.build();
        let res = run_plane_fanout(&board, &PourPipelineConfig::default())
            .expect("split plane fanout succeeds");
        assert_eq!(
            res.dedicated_count, 2,
            "P33_IN and P5_IN should fan out; P33_OVERLAP must not"
        );
        assert_eq!(res.vias.len(), 2);
        assert!(res.vias.iter().any(|v| v.net == v33));
        assert!(res.vias.iter().any(|v| v.net == v5));

        // Verify plane_trunks exist for both +3V3 and +5V on In2.Cu, and +5V owns (16, 9).
        let v33_trunks: Vec<_> = res.plane_trunks.iter().filter(|t| t.net == v33).collect();
        let v5_trunks: Vec<_> = res.plane_trunks.iter().filter(|t| t.net == v5).collect();
        assert!(!v33_trunks.is_empty());
        assert!(!v5_trunks.is_empty());
        assert!(
            v5_trunks.iter().any(|t| t
                .polygons
                .iter()
                .any(|p| p.contains_point(Point::mm(16.0, 9.0)))),
            "+5V (priority 1) must own the overlap point (16, 9)"
        );
        assert!(
            !v33_trunks.iter().any(|t| t
                .polygons
                .iter()
                .any(|p| p.contains_point(Point::mm(16.0, 9.0)))),
            "+3V3 (priority 0) must yield the overlap point (16, 9)"
        );
    }

    #[test]
    fn search_angles_rad_exact_order_and_values() {
        let expected_pi_fracs: [f64; 16] = [
            0.0, 0.5, 1.0, 1.5, 0.25, 0.75, 1.25, 1.75, 0.125, 0.375, 0.625, 0.875, 1.125, 1.375,
            1.625, 1.875,
        ];
        for (idx, (&actual, &frac)) in SEARCH_ANGLES_RAD
            .iter()
            .zip(expected_pi_fracs.iter())
            .enumerate()
        {
            let expected = PI * frac;
            assert!(
                (actual - expected).abs() < 1e-12,
                "angle[{idx}] mismatch: actual={actual}, expected={expected}"
            );
        }
    }

    #[test]
    fn layer_allows_tracks_and_effective_pad_connection_cover_all_variants() {
        let b = Board::builder("roles", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Mixed),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Jumper),
        ]);
        let board = b.build();
        assert!(layer_allows_tracks(&board, LayerId(0), false));
        assert!(!layer_allows_tracks(&board, LayerId(1), false));
        assert!(layer_allows_tracks(&board, LayerId(1), true));
        assert!(layer_allows_tracks(&board, LayerId(2), false));
        assert!(!layer_allows_tracks(&board, LayerId(3), false));
        assert!(!layer_allows_tracks(&board, LayerId(3), true));

        let smd_pad = Pad {
            id: pcb_core::PadId(0),
            name: "S".into(),
            position: Point::mm(5.0, 5.0),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId(0)),
            net: None,
            zone_connect: None,
        };
        let tht_pad = Pad {
            drill: Some(Nm::from_mm(0.5)),
            ..smd_pad.clone()
        };
        assert_eq!(
            effective_pad_connection(&smd_pad, PadConnection::Thermal),
            PadConnection::Thermal
        );
        assert_eq!(
            effective_pad_connection(&smd_pad, PadConnection::Solid),
            PadConnection::Solid
        );
        assert_eq!(
            effective_pad_connection(&smd_pad, PadConnection::ThruHoleOnly),
            PadConnection::Solid
        );
        assert_eq!(
            effective_pad_connection(&tht_pad, PadConnection::ThruHoleOnly),
            PadConnection::Thermal
        );
        assert_eq!(
            effective_pad_connection(&smd_pad, PadConnection::None),
            PadConnection::None
        );
    }

    #[test]
    fn is_via_legal_local_exact_boundaries() {
        let mut b = Board::builder("via_leg", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let net_a = b.add_net("A");
        let net_b = b.add_net("B");
        let mut board = b.build();
        board.rules.edge_clearance = Nm(250_000);
        board.rules.clearance = Nm(200_000);
        board.rules.via_diameter = Nm(600_000); // copper_r = 300_000
        board.rules.via_drill = Nm(300_000); // drill_r = 150_000
        board.rules.allow_via_in_pad = false;

        // 1. Board edge margin: edge_req = 250_000 + 300_000 + 16 = 550_016
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(550_016, 10_000_000),
            &[],
            &[],
            &[],
            &[]
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(550_015, 10_000_000),
            &[],
            &[],
            &[],
            &[]
        ));

        // 2. Via keepout: threshold = 300_000 + 16 = 300_016
        let ko = Keepout {
            name: "K".into(),
            rect: Rect::new(
                Point::nm(5_000_000, 9_000_000),
                Point::nm(6_000_000, 11_000_000),
            ),
            polygon: None,
            layers: LayerSet::All,
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(6_300_016, 10_000_000),
            &[],
            &[&ko],
            &[],
            &[]
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(6_300_015, 10_000_000),
            &[],
            &[&ko],
            &[],
            &[]
        ));

        // 3a. Same-net THT pad drill overlap: 150_000 + 300_000 + 16 = 450_016
        let same_tht = Pad {
            id: pcb_core::PadId(1),
            name: "STHT".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(800_000),
            },
            rotation_mdeg: 0,
            drill: Some(Nm(600_000)),
            layers: LayerSet::All,
            net: Some(net_a),
            zone_connect: None,
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_450_016, 10_000_000),
            &[&same_tht],
            &[],
            &[],
            &[]
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_450_015, 10_000_000),
            &[&same_tht],
            &[],
            &[],
            &[]
        ));

        // 3b. Same-net SMD pad when !allow_via_in_pad: pad edge at +500_000, +300_000 + 16 = 800_016
        let same_smd = Pad {
            id: pcb_core::PadId(2),
            name: "SSMD".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId(0)),
            net: Some(net_a),
            zone_connect: None,
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_800_016, 10_000_000),
            &[&same_smd],
            &[],
            &[],
            &[]
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_800_015, 10_000_000),
            &[&same_smd],
            &[],
            &[],
            &[]
        ));

        // 3c. Foreign SMD pad: pad_r=500k + copper_r=300k + clr=200k + 16 = 1_000_016
        let foreign_smd = Pad {
            net: Some(net_b),
            ..same_smd.clone()
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(11_000_016, 10_000_000),
            &[&foreign_smd],
            &[],
            &[],
            &[]
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(11_000_015, 10_000_000),
            &[&foreign_smd],
            &[],
            &[],
            &[]
        ));

        // 3d. Foreign NPTH drill larger than copper: drill_r=500k + copper_r=300k + clr=200k + 16 = 1_000_016
        let foreign_npth = Pad {
            id: pcb_core::PadId(3),
            name: "NPTH".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(Nm(1_000_000)),
            layers: LayerSet::All,
            net: None,
            zone_connect: None,
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(11_000_016, 10_000_000),
            &[&foreign_npth],
            &[],
            &[],
            &[]
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(11_000_015, 10_000_000),
            &[&foreign_npth],
            &[],
            &[],
            &[]
        ));

        // 4. Tracks: same-net allowed, foreign req = 300k + 100k + 200k + 16 = 600_016
        let same_tr = Track {
            net: net_a,
            layer: LayerId(0),
            start: Point::nm(10_000_000, 9_000_000),
            end: Point::nm(10_000_000, 11_000_000),
            width: Nm(200_000),
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_000_000, 10_000_000),
            &[],
            &[],
            std::slice::from_ref(&same_tr),
            &[]
        ));
        let foreign_tr = Track {
            net: net_b,
            ..same_tr
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_600_016, 10_000_000),
            &[],
            &[],
            std::slice::from_ref(&foreign_tr),
            &[]
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_600_015, 10_000_000),
            &[],
            &[],
            &[foreign_tr],
            &[]
        ));

        // 5. Existing vias: same-net drill = 150k + 150k + 16 = 300_016; foreign = 300k + 300k + 200k + 16 = 800_016
        let same_via = Via {
            net: net_a,
            position: Point::nm(10_000_000, 10_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_300_016, 10_000_000),
            &[],
            &[],
            &[],
            std::slice::from_ref(&same_via)
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_300_015, 10_000_000),
            &[],
            &[],
            &[],
            &[same_via]
        ));
        let foreign_via = Via {
            net: net_b,
            position: Point::nm(10_000_000, 10_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        assert!(is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_800_016, 10_000_000),
            &[],
            &[],
            &[],
            std::slice::from_ref(&foreign_via)
        ));
        assert!(!is_via_legal_local(
            &board,
            net_a,
            Point::nm(10_800_015, 10_000_000),
            &[],
            &[],
            &[],
            &[foreign_via]
        ));
    }

    #[test]
    fn is_track_legal_local_exact_boundaries() {
        let mut b = Board::builder("trk_leg", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let net_a = b.add_net("A");
        let net_b = b.add_net("B");
        let mut board = b.build();
        board.rules.edge_clearance = Nm(250_000);
        board.rules.clearance = Nm(200_000);

        let make_cand = |x: i64| Track {
            net: net_a,
            layer: LayerId(0),
            start: Point::nm(x, 9_000_000),
            end: Point::nm(x, 11_000_000),
            width: Nm(200_000), // half_w = 100_000
        };

        // 1. Board edge margin: edge_req = 250k + 100k + 16 = 350_016
        assert!(is_track_legal_local(
            &board,
            &make_cand(350_016),
            &[],
            &[],
            &[],
            &[]
        ));
        assert!(!is_track_legal_local(
            &board,
            &make_cand(350_015),
            &[],
            &[],
            &[],
            &[]
        ));

        // 2. Keepout: different layer allowed; same layer req = 100k + 16 = 100_016
        let ko_other = Keepout {
            name: "K_OTHER".into(),
            rect: Rect::new(
                Point::nm(9_000_000, 9_000_000),
                Point::nm(11_000_000, 11_000_000),
            ),
            polygon: None,
            layers: LayerSet::Single(LayerId(3)),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_000_000),
            &[],
            &[&ko_other],
            &[],
            &[]
        ));
        let ko_same = Keepout {
            layers: LayerSet::Single(LayerId(0)),
            ..ko_other
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(11_100_016),
            &[],
            &[&ko_same],
            &[],
            &[]
        ));
        assert!(!is_track_legal_local(
            &board,
            &make_cand(11_100_015),
            &[],
            &[&ko_same],
            &[],
            &[]
        ));

        // 3. Foreign pads:
        // 3a. Foreign SMD on different layer -> allowed
        let foreign_other_smd = Pad {
            id: pcb_core::PadId(1),
            name: "FOSMD".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId(3)),
            net: Some(net_b),
            zone_connect: None,
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_000_000),
            &[&foreign_other_smd],
            &[],
            &[],
            &[]
        ));
        // 3b. Foreign SMD on same layer: pad_r=500k + half_w=100k + clr=200k + 16 = 800_016
        let foreign_same_smd = Pad {
            layers: LayerSet::Single(LayerId(0)),
            ..foreign_other_smd.clone()
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_800_016),
            &[&foreign_same_smd],
            &[],
            &[],
            &[]
        ));
        assert!(!is_track_legal_local(
            &board,
            &make_cand(10_800_015),
            &[&foreign_same_smd],
            &[],
            &[],
            &[]
        ));
        // 3c. Foreign NPTH drill on different layer (not flashed on LayerId(0)): drill_r=500k + 100k + 200k + 16 = 800_016
        let foreign_drill = Pad {
            id: pcb_core::PadId(2),
            name: "FDRL".into(),
            position: Point::nm(10_000_000, 10_000_000),
            shape: pcb_core::PadShape::Circle {
                diameter: Nm(200_000),
            },
            rotation_mdeg: 0,
            drill: Some(Nm(1_000_000)),
            layers: LayerSet::Single(LayerId(3)),
            net: None,
            zone_connect: None,
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_800_016),
            &[&foreign_drill],
            &[],
            &[],
            &[]
        ));
        assert!(!is_track_legal_local(
            &board,
            &make_cand(10_800_015),
            &[&foreign_drill],
            &[],
            &[],
            &[]
        ));

        // 4. Existing tracks: same-net & other-layer allowed; foreign same-layer req = 100k + 100k + 200k + 16 = 400_016
        let same_tr = make_cand(10_000_000);
        let foreign_other_tr = Track {
            net: net_b,
            layer: LayerId(3),
            ..same_tr.clone()
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_000_000),
            &[],
            &[],
            &[same_tr.clone(), foreign_other_tr],
            &[]
        ));
        let foreign_same_tr = Track {
            net: net_b,
            layer: LayerId(0),
            ..same_tr
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_400_016),
            &[],
            &[],
            std::slice::from_ref(&foreign_same_tr),
            &[]
        ));
        assert!(!is_track_legal_local(
            &board,
            &make_cand(10_400_015),
            &[],
            &[],
            &[foreign_same_tr],
            &[]
        ));

        // 5. Existing vias: same-net & non-spanning blind via allowed; foreign spanning req = 100k + 300k + 200k + 16 = 600_016
        let same_via = Via {
            net: net_a,
            position: Point::nm(10_000_000, 10_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        let blind_other = Via {
            net: net_b,
            start_layer: LayerId(2),
            end_layer: LayerId(3),
            ..same_via.clone()
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_000_000),
            &[],
            &[],
            &[],
            &[same_via, blind_other]
        ));
        let foreign_via = Via {
            net: net_b,
            position: Point::nm(10_000_000, 10_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        assert!(is_track_legal_local(
            &board,
            &make_cand(10_600_016),
            &[],
            &[],
            &[],
            std::slice::from_ref(&foreign_via)
        ));
        assert!(!is_track_legal_local(
            &board,
            &make_cand(10_600_015),
            &[],
            &[],
            &[],
            &[foreign_via]
        ));
    }

    #[test]
    fn fanout_layer_counts_outer_power_and_radius_edge_cases() {
        // 2-layer board with zones -> early return (no inner layers)
        let mut b2 = Board::builder("two_layer", Rect::from_mm(0.0, 0.0, 20.0, 14.0));
        let g2 = b2.add_net("GND");
        b2.add_smd_circle_pad(
            "P1",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(g2),
        );
        b2.add_zone(
            g2,
            LayerId::TOP,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0)),
            Nm::from_um(250),
        );
        let res2 = run_plane_fanout(&b2.build(), &PourPipelineConfig::default()).unwrap();
        assert_eq!(res2.dedicated_count, 0);
        assert!(res2.plane_trunks.is_empty());

        // 3-layer board with inner Power zone -> MUST fan out (tests layers.len() < 3 vs <= 3)
        let mut b3 = Board::builder("three_layer", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let g3 = b3.add_net("GND");
        b3.add_smd_circle_pad(
            "P1",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(g3),
        );
        b3.add_zone(
            g3,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0)),
            Nm::from_um(250),
        );
        let board3 = b3.build();
        let res3 = run_plane_fanout(&board3, &PourPipelineConfig::default()).unwrap();
        assert_eq!(res3.dedicated_count, 1);
        assert_eq!(res3.plane_trunks.len(), 1);
        // Exact +X placement (angle=0, cos=1, sin=0): via.x > pad.x and via.y == pad.y
        assert!(res3.vias[0].position.x > Point::mm(10.0, 7.0).x);
        assert_eq!(res3.vias[0].position.y, Point::mm(10.0, 7.0).y);
        assert_eq!(
            res3.vias[0].position.x.0 - Point::mm(10.0, 7.0).x.0,
            900_000,
            "expected first legal ring step at 0.9mm (+X)"
        );

        // 4-layer board with NO zones -> early return
        let b4_empty = Board::builder("no_zones", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal))
            .build();
        let res_empty = run_plane_fanout(&b4_empty, &PourPipelineConfig::default()).unwrap();
        assert_eq!(res_empty.dedicated_count, 0);

        // 4-layer board with outer F.Cu as Power layer + inner In1.Cu as Power layer:
        // - outer F.Cu Power zone must NOT appear in plane_trunks (is_inner && role==Power)
        // - B.Cu GND pad must NOT fan out to outer F.Cu
        let mut b_outer = Board::builder("outer_power", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Power),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gnd = b_outer.add_net("GND");
        let vcc = b_outer.add_net("VCC");
        b_outer.add_smd_circle_pad(
            "B_GND",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.0),
            LayerId(3),
            Some(gnd),
        );
        b_outer.add_zone(
            gnd,
            LayerId(0),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0)),
            Nm::from_um(250),
        );
        b_outer.add_zone(
            vcc,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0)),
            Nm::from_um(250),
        );
        let res_outer = run_plane_fanout(&b_outer.build(), &PourPipelineConfig::default()).unwrap();
        assert_eq!(res_outer.dedicated_count, 0);
        assert_eq!(res_outer.plane_trunks.len(), 1);
        assert!(res_outer.plane_trunks.iter().all(|t| t.layer == LayerId(1)));

        // fanout_max_radius_nm = Some(0) disables dedicated & shared fanout (becomes unfanned)
        let cfg_zero = PourPipelineConfig {
            fanout_max_radius_nm: Some(0),
            ..Default::default()
        };
        let res_zero = run_plane_fanout(&board3, &cfg_zero).unwrap();
        assert_eq!(res_zero.dedicated_count, 0);
        assert_eq!(res_zero.shared_count, 0);
        assert_eq!(res_zero.unfanned_count, 1);

        // Outer F.Cu Power layer with allow_power_layer_tracks=false blocks stub tracks
        let mut b_pow_top = Board::builder("pow_top", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Power),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
            ]);
        let gp = b_pow_top.add_net("GND");
        b_pow_top.add_smd_circle_pad(
            "P1",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gp),
        );
        // Nearby THT pad within max_radius must ALSO not be shared when allow_power_layer_tracks=false
        b_pow_top.add_tht_pad(
            "P1_THT",
            Point::mm(11.0, 7.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gp),
        );
        b_pow_top.add_zone(
            gp,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0)),
            Nm::from_um(250),
        );
        let cfg_no_pow = PourPipelineConfig {
            allow_power_layer_tracks: false,
            ..Default::default()
        };
        let res_no_pow = run_plane_fanout(&b_pow_top.build(), &cfg_no_pow).unwrap();
        assert_eq!(res_no_pow.dedicated_count, 0);
        assert_eq!(res_no_pow.shared_count, 0);
        assert_eq!(res_no_pow.unfanned_count, 1);
    }

    #[test]
    fn fanout_foreign_outer_zone_still_fans_out_and_y_direction_placement() {
        // Foreign outer zone covering GND pad must NOT count as same-layer pour for GND.
        // Also block +X direction with a keepout so placement must use +Y (angle = PI*0.5),
        // exercising cy = pad.y + (r * sin(angle)).
        let mut b = Board::builder("foreign_outer_and_y", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Mixed, LayerRole::Signal));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(10.0, 8.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        // Foreign VCC zone on F.Cu covering G1
        b.add_zone(
            vcc,
            LayerId(0),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 23.0, 15.0)),
            Nm::from_um(250),
        );
        // Inner Mixed GND zone
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 23.0, 15.0)),
            Nm::from_um(250),
        );
        // Block +X of (10, 8) with a keepout so +Y (angle PI*0.5) is chosen
        b.add_keepout("BLK_X", Rect::from_mm(10.4, 7.5, 14.0, 8.5), LayerSet::All);
        let board = b.build();

        let res = run_plane_fanout(&board, &PourPipelineConfig::default()).unwrap();
        assert_eq!(res.dedicated_count, 1);
        assert_eq!(res.vias[0].position.x, Point::mm(10.0, 8.0).x);
        assert_eq!(
            res.vias[0].position.y.0 - Point::mm(10.0, 8.0).y.0,
            900_000,
            "expected +Y ring placement at 0.9mm"
        );
    }

    #[test]
    fn fanout_via_in_pad_recomputes_foreign_power_trunk_antipad() {
        // Via-in-pad emits 1 via and 0 tracks; foreign Power plane trunk MUST have Anti-Pad carved!
        let mut b = Board::builder("vip_antipad", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        b.add_smd_circle_pad(
            "G1",
            Point::mm(10.0, 7.0),
            Nm::from_mm(1.2),
            LayerId(0),
            Some(gnd),
        );
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0)),
            Nm::from_um(250),
        );
        b.add_zone(
            vcc,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0)),
            Nm::from_um(250),
        );
        let mut board = b.build();
        board.rules.allow_via_in_pad = true;

        let res = run_plane_fanout(&board, &PourPipelineConfig::default()).unwrap();
        assert_eq!(res.dedicated_count, 1);
        assert!(res.tracks.is_empty());
        assert_eq!(res.vias.len(), 1);
        let vcc_trunks: Vec<_> = res.plane_trunks.iter().filter(|t| t.net == vcc).collect();
        assert!(!vcc_trunks.is_empty());
        assert!(
            !vcc_trunks.iter().any(|t| t
                .polygons
                .iter()
                .any(|p| p.contains_point(Point::mm(10.0, 7.0)))),
            "foreign VCC Power trunk must have Anti-Pad carved at GND via-in-pad"
        );
    }

    #[test]
    fn fanout_shares_nearby_fanout_via_and_enforces_share_radius_and_target_membership() {
        let mut b = Board::builder("share_via", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");

        // Pad 1 (GND) at (8.0, 10.0): gets dedicated fanout via at (8.9, 10.0)
        b.add_smd_circle_pad(
            "G1",
            Point::mm(8.0, 10.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        // Pad 2 (GND) at (10.0, 10.0): inside via-only keepout, shares G1's via at (8.9, 10.0) (dist 1.1mm)
        b.add_smd_circle_pad(
            "G2",
            Point::mm(10.0, 10.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd),
        );
        // Pad 3 (VCC) at (11.2, 10.0): foreign net fanout via must NOT be shared by G2
        b.add_smd_circle_pad(
            "V1",
            Point::mm(11.2, 10.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(vcc),
        );
        // Pad 4 (GND) at (22.0, 10.0): inside via-only keepout, with a same-net THT pad at (23.0, 11.0)
        // at exact diagonal distance hypot(1_000_000, 1_000_000) = 1_414_213.562 nm
        b.add_smd_circle_pad(
            "G4",
            Point::mm(22.0, 10.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd),
        );
        b.add_tht_pad(
            "G4_THT",
            Point::mm(23.0, 11.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        // Pad 5 (GND) at (22.0, 4.0): inside via-only keepout, with a same-net THT pad at (23.0, 4.0)
        // that is OUTSIDE the GND zone (zone only covers y >= 5.0 -> THT at y=4.0 does NOT hit target!)
        // Wait: G5 itself must be inside GND zone to qualify, so place G5 at (22.0, 5.5) and THT at (22.0, 4.5)
        // where GND zone starts at y=5.0!
        b.add_smd_circle_pad(
            "G5",
            Point::mm(22.0, 5.5),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd),
        );
        b.add_tht_pad(
            "G5_THT_OUT",
            Point::mm(22.0, 4.5),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );

        // Via-only keepouts covering G2, V1, G4, G5 (leaving only G1's via spot at (8.9, 10.0) open)
        let via_ko_restr = pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        };
        b.add_keepout_with_restrictions(
            "KO_G2",
            Rect::from_mm(9.25, 8.0, 14.0, 12.0),
            LayerSet::All,
            via_ko_restr,
        );
        b.add_keepout_with_restrictions(
            "KO_G2_LO",
            Rect::from_mm(6.0, 8.0, 9.3, 9.65),
            LayerSet::All,
            via_ko_restr,
        );
        b.add_keepout_with_restrictions(
            "KO_G2_HI",
            Rect::from_mm(6.0, 10.35, 9.3, 12.0),
            LayerSet::All,
            via_ko_restr,
        );
        b.add_keepout_with_restrictions(
            "KO_G4",
            Rect::from_mm(20.0, 8.0, 24.5, 12.0),
            LayerSet::All,
            via_ko_restr,
        );
        b.add_keepout_with_restrictions(
            "KO_G5",
            Rect::from_mm(20.0, 3.5, 24.5, 7.5),
            LayerSet::All,
            via_ko_restr,
        );

        // GND zone on In1.Cu covers y=5.0..19.0; VCC zone on In2.Cu covers x=1.0..29.0, y=1.0..19.0
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 5.0, 29.0, 19.0)),
            Nm::from_um(250),
        );
        b.add_zone(
            vcc,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0)),
            Nm::from_um(250),
        );
        let board = b.build();

        // max_radius = 1_414_213 nm:
        // - G1 dedicated (via at 8.9, 10.0)
        // - G2 shares G1's via (dist 1.1mm <= 1.414214mm)
        // - V1 unfanned (inside KO_G2, no VCC share target)
        // - G4 shares G4_THT (dist 1_414_213.562 <= 1_414_213 + 1.0, exercises max_radius + 1.0!)
        // - G5 unfanned (G5_THT_OUT is 1.0mm away but outside GND zone -> !hits_target!)
        let cfg = PourPipelineConfig {
            fanout_max_radius_nm: Some(1_414_213),
            ..Default::default()
        };
        let res = run_plane_fanout(&board, &cfg).unwrap();
        assert_eq!(res.dedicated_count, 1);
        assert_eq!(
            res.shared_count, 2,
            "G2 should share G1 via and G4 should share G4_THT"
        );
        assert_eq!(res.unfanned_count, 2, "V1 and G5 should be unfanned");
        assert!(
            res.tracks
                .iter()
                .any(|t| t.start == Point::mm(10.0, 10.0) && t.end == res.vias[0].position),
            "G2 must connect to G1's nearby fanout via"
        );
        assert!(
            !res.tracks.iter().any(|t| t.start == Point::mm(22.0, 5.5)),
            "G5 must remain unfanned"
        );
    }

    #[test]
    fn width_first_neckdown_fans_out_wide_net_from_narrow_flanked_smd_pad() {
        let mut b = Board::builder("fanout_neckdown", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let pwr = b.add_net("PWR");
        let sig = b.add_net("SIG");

        // Narrow 0.3 mm x 0.8 mm SMD pad on F.Cu over inner Power Split Plane.
        b.add_smd_rect_pad(
            "P_PWR",
            Point::mm(10.0, 8.0),
            Nm::from_mm(0.3),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(pwr),
        );
        // Flanking foreign pads leaving a 1.10 mm horizontal gap (x in [9.45, 10.55]):
        // 0.8 mm stub needs 0.4 + 0.2 = 0.60 mm each side (1.20 mm gap) -> illegal;
        // 0.3 mm stub needs 0.15 + 0.2 = 0.35 mm each side (0.70 mm gap) -> legal!
        b.add_smd_rect_pad(
            "FLANK_L",
            Point::mm(9.30, 8.0),
            Nm::from_mm(0.3),
            Nm::from_mm(2.0),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_rect_pad(
            "FLANK_R",
            Point::mm(10.70, 8.0),
            Nm::from_mm(0.3),
            Nm::from_mm(2.0),
            LayerId(0),
            Some(sig),
        );

        let full = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5));
        b.add_zone(pwr, LayerId(1), full, Nm::from_um(250));

        let mut board = b.build();
        board.rules.trace_width = Nm::from_mm(0.25);
        board.rules.clearance = Nm::from_mm(0.2);
        board.rules.min_clearance = Some(Nm::from_mm(0.2));
        board.rules.via_diameter = Nm::from_mm(0.5);
        board.rules.via_drill = Nm::from_mm(0.25);
        board.rules.allow_via_in_pad = false;
        let pwr_net = board.nets.iter_mut().find(|n| n.id == pwr).unwrap();
        pwr_net.trace_width = Some(Nm::from_mm(0.8));
        pwr_net.min_trace_width = Some(Nm::from_mm(0.2));

        let res = run_plane_fanout(&board, &PourPipelineConfig::default()).unwrap();
        assert_eq!(
            res.dedicated_count, 1,
            "flanked pad should fan out via neckdown"
        );
        assert_eq!(res.unfanned_count, 0);
        assert_eq!(res.tracks.len(), 1);
        let stub_w = res.tracks[0].width;
        assert!(
            stub_w < Nm::from_mm(0.8) && stub_w >= Nm::from_mm(0.2),
            "expected necked stub width in [0.2 mm, 0.8 mm), got {stub_w:?}"
        );
        assert_eq!(
            stub_w,
            Nm::from_mm(0.3),
            "width-first ladder should pick pad min_extent 0.3 mm before narrower steps"
        );
    }

    #[test]
    fn dynamic_max_radius_scales_for_wide_traces_and_respects_explicit_override() {
        use pcb_core::KeepoutRestrictions;

        let mut b = Board::builder("fanout_max_radius", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let pwr = b.add_net("PWR");

        b.add_smd_circle_pad(
            "P_PWR",
            Point::mm(12.0, 8.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(pwr),
        );
        // Via keepout around the pad blocking all vias within radius ~1.65 mm
        // (old default for via_d=0.5, clr=0.2 was 2*(0.5+0.2) = 1.4 mm;
        //  new default for track_w=1.0, via_d=0.5, clr=0.2 is 2*(1.0+0.2) = 2.4 mm).
        let via_ko = KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        };
        b.add_keepout_with_restrictions(
            "KO_VIA",
            Rect::from_mm(10.6, 6.6, 13.4, 9.4),
            LayerSet::All,
            via_ko,
        );
        b.add_zone(
            pwr,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5)),
            Nm::from_um(250),
        );

        let mut board = b.build();
        board.rules.clearance = Nm::from_mm(0.2);
        board.rules.min_clearance = Some(Nm::from_mm(0.2));
        board.rules.via_diameter = Nm::from_mm(0.5);
        board.rules.via_drill = Nm::from_mm(0.25);
        board.rules.allow_via_in_pad = false;
        board
            .nets
            .iter_mut()
            .find(|n| n.id == pwr)
            .unwrap()
            .trace_width = Some(Nm::from_mm(1.0));

        // Default None scales max_radius to 2 * (1.0 + 0.2) = 2.4 mm -> succeeds past keepout.
        let res_default = run_plane_fanout(&board, &PourPipelineConfig::default()).unwrap();
        assert_eq!(
            res_default.dedicated_count, 1,
            "dynamic max_radius should reach past the 1.4 mm keepout for a 1.0 mm trace"
        );
        assert!(
            res_default.vias[0]
                .position
                .distance_nm(Point::mm(12.0, 8.0))
                > 1_400_000.0
        );

        // Explicit Some(1.4 mm) overrides verbatim -> cannot reach past keepout.
        let cfg_override = PourPipelineConfig {
            fanout_max_radius_nm: Some(1_400_000),
            ..Default::default()
        };
        let res_override = run_plane_fanout(&board, &cfg_override).unwrap();
        assert_eq!(res_override.dedicated_count, 0);
        assert_eq!(res_override.unfanned_count, 1);
    }

    #[test]
    fn equal_priority_fanout_orders_wider_trace_net_before_narrower_net() {
        use pcb_core::KeepoutRestrictions;

        let mut b = Board::builder("fanout_wide_first", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        // NARROW has lower NetId than WIDE, both have equal zone priority 0.
        let narrow = b.add_net("NARROW");
        let wide = b.add_net("WIDE");

        b.add_smd_circle_pad(
            "P_NARROW",
            Point::mm(10.0, 8.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(narrow),
        );
        b.add_smd_circle_pad(
            "P_WIDE",
            Point::mm(12.0, 8.0),
            Nm::from_mm(0.6),
            LayerId(0),
            Some(wide),
        );

        // Surround everything except a tiny window around (11.0, 8.0) with via keepouts so
        // only ONE of the two pads can place a via in the contested slot.
        let via_ko = KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        };
        b.add_keepout_with_restrictions(
            "KO_L",
            Rect::from_mm(0.0, 0.0, 10.65, 16.0),
            LayerSet::All,
            via_ko,
        );
        b.add_keepout_with_restrictions(
            "KO_R",
            Rect::from_mm(11.35, 0.0, 24.0, 16.0),
            LayerSet::All,
            via_ko,
        );
        b.add_keepout_with_restrictions(
            "KO_T",
            Rect::from_mm(10.65, 0.0, 11.35, 7.65),
            LayerSet::All,
            via_ko,
        );
        b.add_keepout_with_restrictions(
            "KO_B",
            Rect::from_mm(10.65, 8.35, 11.35, 16.0),
            LayerSet::All,
            via_ko,
        );

        let full = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5));
        b.add_zone(narrow, LayerId(1), full.clone(), Nm::from_um(250));
        b.add_zone(wide, LayerId(2), full, Nm::from_um(250));

        let mut board = b.build();
        board.rules.clearance = Nm::from_mm(0.2);
        board.rules.min_clearance = Some(Nm::from_mm(0.2));
        board.rules.via_diameter = Nm::from_mm(0.5);
        board.rules.via_drill = Nm::from_mm(0.25);
        board.rules.allow_via_in_pad = false;
        board
            .nets
            .iter_mut()
            .find(|n| n.id == narrow)
            .unwrap()
            .trace_width = Some(Nm::from_mm(0.2));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == wide)
            .unwrap()
            .trace_width = Some(Nm::from_mm(0.8));
        board
            .nets
            .iter_mut()
            .find(|n| n.id == wide)
            .unwrap()
            .min_trace_width = Some(Nm::from_mm(0.2));

        let res = run_plane_fanout(&board, &PourPipelineConfig::default()).unwrap();
        assert_eq!(
            res.dedicated_count, 1,
            "only one via fits in the contested slot"
        );
        assert_eq!(
            res.vias[0].net, wide,
            "wider equal-priority net must claim the contested fanout via before narrower net"
        );
        assert_eq!(
            res.fill_calls, 2,
            "inner Power layer with placed fanout via must execute 2 fill_candidate_zones passes"
        );
    }

    #[test]
    fn fanout_fill_calls_counts_zero_one_and_two_passes() {
        // 0 passes: 2-layer board has no inner layers.
        let mut b0 = Board::builder("two_layer_no_inner", Rect::from_mm(0.0, 0.0, 16.0, 12.0));
        let gnd0 = b0.add_net("GND");
        b0.add_zone(
            gnd0,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 15.0, 11.0)),
            Nm::from_um(250),
        );
        let res0 = run_plane_fanout(&b0.build(), &PourPipelineConfig::default()).unwrap();
        assert_eq!(res0.fill_calls, 0);

        // 1 pass: 4-layer board with inner Power zone, no qualifying SMD pads -> reuses pre_candidates.
        let mut b1 = Board::builder("inner_no_smd", Rect::from_mm(0.0, 0.0, 16.0, 12.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd1 = b1.add_net("GND");
        b1.add_tht_pad(
            "G1",
            Point::mm(8.0, 6.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd1),
        );
        b1.add_zone(
            gnd1,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 15.0, 11.0)),
            Nm::from_um(250),
        );
        let res1 = run_plane_fanout(&b1.build(), &PourPipelineConfig::default()).unwrap();
        assert_eq!(res1.fill_calls, 1);

        // 1 pass (early empty pre_candidates): inner zone shrunk smaller than min_thickness.
        let mut b_empty = Board::builder("inner_empty_cand", Rect::from_mm(0.0, 0.0, 16.0, 12.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd_e = b_empty.add_net("GND");
        let mut tiny = ZoneOutline::new(
            gnd_e,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.05, 0.05, 0.15, 0.15)),
            Nm::from_um(250),
        );
        tiny.min_thickness = Nm::from_mm(1.0);
        b_empty.add_zone_outline(tiny);
        let res_empty = run_plane_fanout(&b_empty.build(), &PourPipelineConfig::default()).unwrap();
        assert_eq!(res_empty.fill_calls, 1);
    }

    #[test]
    fn plane_trunks_exclude_outer_power_and_inner_signal_after_fanout() {
        let mut b = Board::builder("trunk_layer_filter", Rect::from_mm(0.0, 0.0, 16.0, 12.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(3), "B.Cu", LayerRole::Power),
            ]);
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(8.0, 6.0),
            Nm::from_mm(1.0),
            LayerId(0),
            Some(gnd),
        );
        let rect = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 15.0, 11.0));
        b.add_zone(gnd, LayerId(1), rect.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(2), rect.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(3), rect, Nm::from_um(250));

        let res = run_plane_fanout(&b.build(), &PourPipelineConfig::default()).unwrap();
        assert_eq!(res.fill_calls, 2);
        assert!(!res.vias.is_empty());
        assert!(!res.plane_trunks.is_empty());
        assert!(
            res.plane_trunks.iter().all(|t| t.layer == LayerId(1)),
            "only inner Power layers (In1.Cu) may emit PlaneTrunks, got {:?}",
            res.plane_trunks.iter().map(|t| t.layer).collect::<Vec<_>>()
        );
    }

    #[test]
    fn plane_fanout_priority3_skips_unflashed_tht_on_smd_pad_layer() {
        let make_board = |tht_layers: LayerSet| {
            let mut b = Board::builder("fanout_p3_tht", Rect::from_mm(0.0, 0.0, 20.0, 14.0))
                .custom_layers(vec![
                    Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                    Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                    Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
                    Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
                ]);
            let gnd = b.add_net("GND");
            // Outer-layer SMD pad on F.Cu
            b.add_smd_circle_pad(
                "SMD1",
                Point::mm(8.0, 7.0),
                Nm::from_mm(0.8),
                LayerId(0),
                Some(gnd),
            );
            // Nearby same-net THT pad at (9.2, 7.0) (1.2 mm <= 1.5 mm default max_radius) inside the inner GND plane.
            b.add_pad(
                "THT1",
                Point::mm(9.2, 7.0),
                pcb_core::PadShape::Circle {
                    diameter: Nm::from_mm(1.2),
                },
                0,
                tht_layers,
                Some(gnd),
                Some(Nm::from_mm(0.6)),
            );
            // Via-only keepout covering the entire search area around SMD1 so Priority 2 dedicated
            // vias cannot be placed, forcing Priority 3 shared-THT fallback!
            b.add_keepout_with_restrictions(
                "NO_VIAS",
                Rect::from_mm(2.0, 2.0, 18.0, 12.0),
                LayerSet::All,
                pcb_core::KeepoutRestrictions {
                    tracks: false,
                    vias: true,
                    copper_pours: false,
                },
            );
            let plane = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 13.0));
            b.add_zone(gnd, LayerId(1), plane, Nm::from_um(250));
            b.build()
        };

        // 1. THT1 flashed ONLY on B.Cu (unflashed on F.Cu) -> Priority 3 MUST NOT share THT1!
        let b_unflashed = make_board(LayerSet::Single(LayerId(3)));
        let out_unflashed = run_plane_fanout(&b_unflashed, &PourPipelineConfig::default()).unwrap();
        assert_eq!(
            out_unflashed.shared_count, 0,
            "must not share a THT pad unflashed on the SMD pad's layer"
        );
        assert!(out_unflashed.tracks.is_empty());

        // 2. Positive control: THT1 flashed on F.Cu -> Priority 3 DOES share THT1!
        let b_flashed = make_board(LayerSet::Some(vec![LayerId(0), LayerId(3)]));
        let out_flashed = run_plane_fanout(&b_flashed, &PourPipelineConfig::default()).unwrap();
        assert_eq!(out_flashed.shared_count, 1);
        assert_eq!(out_flashed.tracks.len(), 1);
    }

    #[test]
    fn run_plane_fanout_incrementally_rejects_points_inside_foreign_fanout_antipad() {
        // 4-layer board: F.Cu (Signal), In1.Cu (Power - GND, large 1.5 mm zone clearance),
        // In2.Cu (Power - VCC, priority 1 so VCC fans out first), B.Cu (Signal).
        let mut b = Board::builder("fanout_antipad_inc", Rect::from_mm(0.0, 0.0, 26.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");

        // VCC SMD pad at (10.0, 8.0) -> fans out first via VIP (via_diameter=0.6mm -> r=0.3mm).
        b.add_smd_circle_pad(
            "V1",
            Point::mm(10.0, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(vcc),
        );
        // GND SMD pad at (11.4, 8.0) (1.4 mm east of V1):
        // - `is_via_legal` alone would allow a GND via at (11.4, 8.0) because
        //   via_r + foreign_via_r + eff_clr = 0.3 + 0.3 + 0.2 = 0.8 mm < 1.4 mm.
        // - `pre_candidates` (filled with no vias) covers (11.4, 8.0).
        // - But VCC's already-placed fanout via at (10.0, 8.0) carves an Anti-Pad of radius
        //   foreign_via_r (0.3 mm) + zone.clearance (1.5 mm) + LEGAL_SAFETY_EPS_NM (16 nm) = 1.800016 mm
        //   out of GND's In1.Cu zone!
        // Therefore `hits_target` MUST reject (11.4, 8.0) and push GND's via outside 1.800016 mm.
        b.add_smd_circle_pad(
            "G1",
            Point::mm(11.4, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd),
        );
        // Anchor pads so neither zone is pruned as dead copper during fill_zones verification.
        b.add_tht_pad(
            "G_ANCHOR",
            Point::mm(22.0, 8.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b.add_tht_pad(
            "V_ANCHOR",
            Point::mm(4.0, 8.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(vcc),
        );

        let full = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 25.5, 15.5));
        let mut z_gnd = ZoneOutline::new(gnd, LayerId(1), full.clone(), Nm::from_mm(1.5));
        z_gnd.priority = 0;
        let mut z_vcc = ZoneOutline::new(vcc, LayerId(2), full, Nm::from_um(200));
        z_vcc.priority = 1;
        b.add_zone_outline(z_gnd);
        b.add_zone_outline(z_vcc);

        let mut board = b.build();
        board.rules.clearance = Nm::from_um(200);
        board.rules.via_diameter = Nm::from_um(600);
        board.rules.via_drill = Nm::from_um(300);
        board.rules.allow_via_in_pad = true;

        let res = run_plane_fanout(&board, &PourPipelineConfig::default()).expect("fanout ok");
        assert_eq!(res.dedicated_count, 2, "both VCC and GND must fan out");
        assert_eq!(res.vias.len(), 2);

        let vcc_via = res.vias.iter().find(|v| v.net == vcc).expect("vcc via");
        let gnd_via = res.vias.iter().find(|v| v.net == gnd).expect("gnd via");
        assert_eq!(vcc_via.position, Point::mm(10.0, 8.0));
        assert_ne!(
            gnd_via.position,
            Point::mm(11.4, 8.0),
            "GND via must NOT be placed via VIP inside VCC's 1.8 mm Anti-Pad"
        );
        let min_antipad_r = 300_000.0 + 1_500_000.0 + LEGAL_SAFETY_EPS_NM;
        let actual_dist = gnd_via.position.distance_nm(vcc_via.position);
        assert!(
            actual_dist >= min_antipad_r,
            "GND fanout via must lie outside VCC Anti-Pad ({actual_dist} < {min_antipad_r})"
        );
        // Verify the placed GND via actually lands in solid copper of the post-fanout GND plane!
        let poured = crate::fill_zones(&board, &res.tracks, &res.vias).expect("fill_zones ok");
        let gnd_zone = poured
            .zones
            .iter()
            .find(|z| z.net == gnd && z.layer == LayerId(1))
            .expect("gnd zone filled");
        assert!(
            gnd_zone
                .polygons
                .iter()
                .any(|p| p.contains_point(gnd_via.position)),
            "GND fanout via must land inside post-fanout GND copper, not inside VCC Anti-Pad"
        );

        // Case 2: Exact boundary + same-net via non-rejection + Priority 3 THT rejection when
        // THT lies inside foreign fanout Anti-Pad (also kills `v.net == net_id` and `<` -> `<=`).
        let mut b2 = Board::builder("fanout_antipad_p3", Rect::from_mm(0.0, 0.0, 26.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        let gnd2 = b2.add_net("GND");
        let vcc2 = b2.add_net("VCC");

        // VCC fans out first via VIP at (10.0, 8.0) (r=0.3 mm).
        b2.add_smd_circle_pad(
            "V1",
            Point::mm(10.0, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(vcc2),
        );
        // GND THT pad at (11.5, 8.0) (dist 1.5 mm < 0.3 + 1.5 + eps = 1.800016 mm -> inside VCC Anti-Pad!).
        b2.add_tht_pad(
            "G_THT_VOID",
            Point::mm(11.5, 8.0),
            Nm::from_mm(0.8),
            Nm::from_mm(0.4),
            Some(gnd2),
        );
        // GND SMD pad at (12.2, 8.0): via-keepout blocks dedicated vias around G1, so Priority 3
        // tries sharing G_THT_VOID (0.7 mm away), which MUST be rejected by `hits_target`!
        b2.add_smd_circle_pad(
            "G1",
            Point::mm(12.2, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd2),
        );
        // Second GND SMD pad at (19.0, 8.0) + third GND SMD pad at (20.5, 8.0) (same-net via sharing):
        // verifies same-net fanout via does NOT reject `hits_target`.
        b2.add_smd_circle_pad(
            "G2",
            Point::mm(19.0, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd2),
        );
        b2.add_smd_circle_pad(
            "G3",
            Point::mm(20.45, 8.0),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd2),
        );
        // Via keepout around G1 ([10.2..14.5, 5.5..10.5]) and G3 ([19.32..23.0, 5.5..10.5]),
        // leaving G2 at (19.0, 8.0) just outside NO_VIA_G3 (0.32 mm > 0.3 mm via_r) so G2 gets
        // a dedicated VIP while G3 must share G2's same-net fanout via.
        b2.add_keepout_with_restrictions(
            "NO_VIA_G1",
            Rect::from_mm(10.2, 5.5, 14.5, 10.5),
            LayerSet::All,
            pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        b2.add_keepout_with_restrictions(
            "NO_VIA_G3",
            Rect::from_mm(19.32, 5.5, 23.0, 10.5),
            LayerSet::All,
            pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        let full2 = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 25.5, 15.5));
        let mut z_gnd2 = ZoneOutline::new(gnd2, LayerId(1), full2.clone(), Nm::from_mm(1.5));
        z_gnd2.priority = 0;
        let mut z_vcc2 = ZoneOutline::new(vcc2, LayerId(2), full2, Nm::from_um(200));
        z_vcc2.priority = 1;
        b2.add_zone_outline(z_gnd2);
        b2.add_zone_outline(z_vcc2);

        let mut board2 = b2.build();
        board2.rules.clearance = Nm::from_um(200);
        board2.rules.via_diameter = Nm::from_um(600);
        board2.rules.via_drill = Nm::from_um(300);
        board2.rules.allow_via_in_pad = true;

        let cfg2 = PourPipelineConfig {
            fanout_max_radius_nm: Some(1_450_000),
            ..PourPipelineConfig::default()
        };
        let res2 = run_plane_fanout(&board2, &cfg2).expect("fanout2 ok");
        // V1 (dedicated VIP) + G2 (dedicated VIP) = 2 dedicated;
        // G3 shares G2's same-net fanout via (shared_count == 1);
        // G1 cannot share G_THT_VOID (inside VCC Anti-Pad) and has via keepout -> unfanned (1)!
        assert_eq!(res2.dedicated_count, 2);
        assert_eq!(res2.shared_count, 1, "G3 must share G2's same-net via");
        assert_eq!(
            res2.unfanned_count, 1,
            "G1 must NOT share G_THT_VOID inside VCC's Anti-Pad"
        );

        // Case 3: Exact boundary `dist == foreign_via_r + clr + LEGAL_SAFETY_EPS_NM` (1_800_016 nm)
        // must be accepted via VIP (kills `<` -> `<=` mutant).
        let mut b3 = Board::builder("fanout_antipad_exact", Rect::from_mm(0.0, 0.0, 26.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        let gnd3 = b3.add_net("GND");
        let vcc3 = b3.add_net("VCC");
        b3.add_smd_circle_pad(
            "V1",
            Point::nm(10_000_000, 8_000_000),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(vcc3),
        );
        let exact_boundary_pt = Point::nm(10_000_000 + 300_000 + 1_500_000 + 16, 8_000_000);
        b3.add_smd_circle_pad(
            "G_EXACT",
            exact_boundary_pt,
            Nm::from_mm(0.8),
            LayerId(0),
            Some(gnd3),
        );
        let full3 = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 25.5, 15.5));
        let mut z_gnd3 = ZoneOutline::new(gnd3, LayerId(1), full3.clone(), Nm::from_mm(1.5));
        z_gnd3.priority = 0;
        let mut z_vcc3 = ZoneOutline::new(vcc3, LayerId(2), full3, Nm::from_um(200));
        z_vcc3.priority = 1;
        b3.add_zone_outline(z_gnd3);
        b3.add_zone_outline(z_vcc3);
        let mut board3 = b3.build();
        board3.rules.clearance = Nm::from_um(200);
        board3.rules.via_diameter = Nm::from_um(600);
        board3.rules.via_drill = Nm::from_um(300);
        board3.rules.allow_via_in_pad = true;

        let res3 = run_plane_fanout(&board3, &PourPipelineConfig::default()).expect("fanout3 ok");
        let gnd3_via = res3.vias.iter().find(|v| v.net == gnd3).expect("gnd3 via");
        assert_eq!(
            gnd3_via.position, exact_boundary_pt,
            "dist == foreign_via_r + clr + LEGAL_SAFETY_EPS_NM must NOT be rejected"
        );
        assert!(
            res3.tracks.is_empty(),
            "exact boundary pad should fan out via VIP without a stub"
        );
    }
}
