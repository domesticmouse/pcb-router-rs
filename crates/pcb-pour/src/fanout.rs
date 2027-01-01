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
//! 3. Prefers 1 dedicated **Through-Via** per SMD pad within `fanout_max_radius` (default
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
use crate::connectivity::CandidateZone;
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

/// Precomputed inner-layer effective pours and zone-precedence tables for Stage 0 fanout.
struct EffectiveInnerZones<'a> {
    pre_candidates: Vec<CandidateZone>,
    sorted_layer_zones: FxHashMap<LayerId, Vec<&'a ZoneOutline>>,
    max_priority_by_net: FxHashMap<NetId, u32>,
    inner_polys_by_net_layer: FxHashMap<(NetId, LayerId), Vec<FilledPolygon>>,
    inner_power_layers: Vec<LayerId>,
    inner_sig_mixed_layers: Vec<LayerId>,
}

/// Phase 1: Compute effective zones on inner layers with `(Reverse(priority), zone_index)`
/// precedence and without dead-copper pruning.
fn collect_effective_inner_zones(
    board: &Board,
    top_layer: LayerId,
    bottom_layer: LayerId,
) -> Result<Option<EffectiveInnerZones<'_>>, PourError> {
    let is_inner = |layer_id: LayerId| layer_id != top_layer && layer_id != bottom_layer;

    let pre_candidates = fill_candidate_zones_for_layers(board, &[], &[], |l| is_inner(l.id))?;
    if pre_candidates.is_empty() {
        return Ok(None);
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

    // Inner layers partitioned by role.
    let (inner_power_layers, inner_sig_mixed_layers): (Vec<LayerId>, Vec<LayerId>) = board
        .layers
        .iter()
        .filter(|l| is_inner(l.id))
        .map(|l| l.id)
        .partition(|&id| layer_role(board, id) == LayerRole::Power);

    Ok(Some(EffectiveInnerZones {
        pre_candidates,
        sorted_layer_zones,
        max_priority_by_net,
        inner_polys_by_net_layer,
        inner_power_layers,
        inner_sig_mixed_layers,
    }))
}

/// Phase 2: Collect qualifying outer-layer SMD pads and place deterministic fanout stubs/vias.
fn place_smd_fanout_vias(
    board: &Board,
    config: &PourPipelineConfig,
    top_layer: LayerId,
    bottom_layer: LayerId,
    zones: &EffectiveInnerZones<'_>,
    out: &mut PlaneFanoutOutput,
) {
    // Build spatial indices for inner polygons for fast point-in-polygon queries.
    let indexed_inner_polys: FxHashMap<(NetId, LayerId), Vec<IndexedFilledPolygon<'_>>> = zones
        .inner_polys_by_net_layer
        .iter()
        .map(|(&key, polys)| {
            let idx = polys.iter().map(IndexedFilledPolygon::new).collect();
            (key, idx)
        })
        .collect();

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
        for &l in &zones.inner_power_layers {
            if let Some(win) = winning_zone_at(&zones.sorted_layer_zones, l, pad.position)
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
        let has_same_layer_pour =
            winning_zone_at(&zones.sorted_layer_zones, pad_layer, pad.position).is_some_and(
                |win| {
                    win.net == net_id
                        && effective_pad_connection(pad, win.pad_connection) != PadConnection::None
                },
            );
        if !has_same_layer_pour {
            for &l in &zones.inner_sig_mixed_layers {
                if let Some(win) = winning_zone_at(&zones.sorted_layer_zones, l, pad.position)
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
            let net_priority = zones.max_priority_by_net.get(&net_id).copied().unwrap_or(0);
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
    let eps_i64 = LEGAL_SAFETY_EPS_NM.ceil() as i64;

    for task in &tasks {
        let pad = &board.pads[task.pad_idx];
        let net_id = task.net_id;
        let pad_layer = task.pad_layer;

        let eff_clr = board.effective_clearance(Some(net_id), None);
        let eff_via_d = board.effective_via_diameter(net_id);
        let via_d = eff_via_d.0;
        let track_w = task.track_w;
        let max_radius =
            resolve_escape_max_radius_nm(config.fanout_max_radius, eff_via_d, track_w, eff_clr);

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
                let zone_clr = winning_zone_at(&zones.sorted_layer_zones, l, pt)
                    .map_or(Nm::ZERO, |z| z.clearance);
                let query_margin = Nm(legality
                    .max_board_clr()
                    .max(zone_clr.0.max(0))
                    .saturating_add(eps_i64));
                let query_rect = Rect::new(pt, pt).expand(query_margin);
                // Reject points falling inside an already-placed foreign fanout via's effective
                // Anti-Pad on layer `l` (every Stage 0 fanout via is a full-stackup Through-Via).
                // Note: `min_hole_clearance` is already enforced strictly more tightly by
                // `is_via_legal_indexed` (which adds the second copper/drill radius), so only
                // zone-clearance-enlarged `cu_req` can reject points here.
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
                        let cu_req = foreign_via_r + clr + LEGAL_SAFETY_EPS_NM;
                        if pt.distance_nm(v.position) < cu_req {
                            ControlFlow::Break(())
                        } else {
                            ControlFlow::Continue(())
                        }
                    })
                    .is_continue()
            })
        };

        // Priority 1: Via-in-pad when permitted by `Board::allows_via_in_pad`.
        if board.allows_via_in_pad(pad, legality.is_exposed_thermal_pad(task.pad_idx), None)
            && hits_target(pad.position, &out.vias, &dynamic)
            && legality.is_via_legal_indexed(
                board,
                net_id,
                pad.position,
                crate::legality::IndexedCopperView {
                    tracks: &out.tracks,
                    vias: &out.vias,
                    dynamic: &dynamic,
                },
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
                        let copper = crate::legality::IndexedCopperView {
                            tracks: &out.tracks,
                            vias: &out.vias,
                            dynamic: &dynamic,
                        };
                        if !legality.is_via_legal_indexed(board, net_id, pt, copper, 0) {
                            continue;
                        }
                        if !legality.is_track_legal_indexed(
                            board,
                            crate::legality::TrackProbe {
                                net: net_id,
                                layer: pad_layer,
                                start: pad.position,
                                end: pt,
                                width: w,
                            },
                            copper,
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
                        crate::legality::TrackProbe {
                            net: net_id,
                            layer: pad_layer,
                            start: pad.position,
                            end: target_pt,
                            width: w,
                        },
                        crate::legality::IndexedCopperView {
                            tracks: &out.tracks,
                            vias: &out.vias,
                            dynamic: &dynamic,
                        },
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
}

/// Phase 3: Build `PlaneTrunk`s from effective inner `LayerRole::Power`-layer pours
/// (recomputed with fanout vias/tracks so foreign fanout Anti-Pads are already carved out,
/// skipping non-Power layers).
fn build_plane_trunks(
    board: &Board,
    top_layer: LayerId,
    bottom_layer: LayerId,
    inner_power_layers: &[LayerId],
    pre_candidates: Vec<CandidateZone>,
    out: &mut PlaneFanoutOutput,
) -> Result<(), PourError> {
    if inner_power_layers.is_empty() {
        return Ok(());
    }

    let is_inner = |layer_id: LayerId| layer_id != top_layer && layer_id != bottom_layer;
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

    Ok(())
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
    let Some(zones) = collect_effective_inner_zones(board, top_layer, bottom_layer)? else {
        return Ok(PlaneFanoutOutput {
            fill_calls: 1,
            ..PlaneFanoutOutput::default()
        });
    };

    let mut out = PlaneFanoutOutput {
        fill_calls: 1,
        ..PlaneFanoutOutput::default()
    };

    // 2. Collect qualifying outer-layer SMD pads and place fanout stubs/vias.
    place_smd_fanout_vias(board, config, top_layer, bottom_layer, &zones, &mut out);

    // 3. Build `PlaneTrunk`s from effective inner `LayerRole::Power`-layer pours.
    build_plane_trunks(
        board,
        top_layer,
        bottom_layer,
        &zones.inner_power_layers,
        zones.pre_candidates,
        &mut out,
    )?;

    Ok(out)
}

#[cfg(test)]
mod tests;
