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
use std::collections::HashMap;
use std::f64::consts::PI;

use pcb_core::distance::{
    point_to_board_margin_nm, point_to_keepout_distance_nm, point_to_pad_distance_nm,
    point_to_segment_distance_nm, segment_to_board_margin_nm, segment_to_keepout_distance_nm,
    segment_to_pad_distance_nm, segment_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon};
use pcb_core::{
    Board, FilledPolygon, Keepout, LayerId, LayerRole, NetId, Nm, Pad, PadConnection, PlaneTrunk,
    Point, Rect, Track, Via, ZoneOutline,
};

use crate::config::PourPipelineConfig;
use crate::filler::fill_candidate_zones;
use crate::stitch::make_through_via;
use crate::PourError;

/// Extra safety margin (in nm) matching `stitch::LEGAL_SAFETY_EPS_NM`.
const LEGAL_SAFETY_EPS_NM: f64 = 16.0;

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
    sorted_layer_zones: &HashMap<LayerId, Vec<&'a ZoneOutline>>,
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

/// Exact DRC-matching legality check for placing a full-stackup **Through-Via** at `pos`,
/// accelerated by pre-queried local `nearby_pads` and `nearby_keepouts`.
fn is_via_legal_local(
    board: &Board,
    net_id: NetId,
    pos: Point,
    nearby_pads: &[&Pad],
    nearby_keepouts: &[&Keepout],
    tracks: &[Track],
    vias: &[Via],
) -> bool {
    let via_r = board.rules.via_diameter.half_f64();
    let drill_r = board.rules.via_drill.half_f64();
    let copper_r = via_r.max(drill_r);

    // 1. Board edge & interior cutouts margin.
    let edge_req = board.rules.edge_clearance.0 as f64 + copper_r + LEGAL_SAFETY_EPS_NM;
    if point_to_board_margin_nm(pos, board) < edge_req {
        return false;
    }

    // 2. Via keepouts on any spanned layer (Through-Via spans all layers).
    for &ko in nearby_keepouts {
        if !ko.restrictions.vias {
            continue;
        }
        if point_to_keepout_distance_nm(pos, ko) < copper_r + LEGAL_SAFETY_EPS_NM {
            return false;
        }
    }

    // 3. Nearby pads.
    for &pad in nearby_pads {
        if pad.net == Some(net_id) {
            if let Some(drill) = pad.drill {
                let min_drill_dist = drill_r + drill.half_f64() + LEGAL_SAFETY_EPS_NM;
                if pos.distance_nm(pad.position) < min_drill_dist {
                    return false;
                }
            } else if !board.rules.allow_via_in_pad
                && point_to_pad_distance_nm(pos, pad) < copper_r + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        } else {
            let clr = board.effective_clearance(Some(net_id), pad.net).0 as f64;
            if point_to_pad_distance_nm(pos, pad) < copper_r + clr + LEGAL_SAFETY_EPS_NM {
                return false;
            }
            if let Some(drill) = pad.drill {
                let min_d = drill.half_f64() + copper_r + clr + LEGAL_SAFETY_EPS_NM;
                if pos.distance_nm(pad.position) < min_d {
                    return false;
                }
            }
        }
    }

    // 4. Foreign fanout tracks on any layer.
    for track in tracks {
        if track.net == net_id {
            continue;
        }
        let clr = board
            .effective_clearance(Some(net_id), Some(track.net))
            .0 as f64;
        let req = copper_r + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
        if point_to_segment_distance_nm(pos, track.segment()) < req {
            return false;
        }
    }

    // 5. Existing fanout vias (foreign clearance + same-net drill overlap).
    for via in vias {
        let dist = pos.distance_nm(via.position);
        if via.net == net_id {
            let min_drill = drill_r + via.drill.half_f64() + LEGAL_SAFETY_EPS_NM;
            if dist < min_drill {
                return false;
            }
        } else {
            let clr = board
                .effective_clearance(Some(net_id), Some(via.net))
                .0 as f64;
            let other_r = via.diameter.max(via.drill).half_f64();
            let req = copper_r + other_r + clr + LEGAL_SAFETY_EPS_NM;
            if dist < req {
                return false;
            }
        }
    }

    true
}

/// Exact DRC-matching legality check for placing a straight escape stub `candidate`,
/// accelerated by pre-queried local `nearby_pads` and `nearby_keepouts`.
fn is_track_legal_local(
    board: &Board,
    candidate: &Track,
    nearby_pads: &[&Pad],
    nearby_keepouts: &[&Keepout],
    tracks: &[Track],
    vias: &[Via],
) -> bool {
    let net_id = candidate.net;
    let layer = candidate.layer;
    let seg = candidate.segment();
    let half_w = candidate.width.half_f64();

    // 1. Board edge & interior cutouts margin.
    let edge_req = board.rules.edge_clearance.0 as f64 + half_w + LEGAL_SAFETY_EPS_NM;
    if segment_to_board_margin_nm(seg, board) < edge_req {
        return false;
    }

    // 2. Track keepouts on `layer`.
    for &ko in nearby_keepouts {
        if !ko.restrictions.tracks || !ko.layers.contains(layer) {
            continue;
        }
        if segment_to_keepout_distance_nm(seg, ko) < half_w + LEGAL_SAFETY_EPS_NM {
            return false;
        }
    }

    // 3. Foreign / unconnected / NPTH pads on `layer` (and all-layer drill barrels).
    for &pad in nearby_pads {
        if pad.net == Some(net_id) {
            continue;
        }
        let flashed = pad.layers.contains(layer);
        if !flashed && pad.drill.is_none() {
            continue;
        }
        let clr = board.effective_clearance(Some(net_id), pad.net).0 as f64;
        if flashed && segment_to_pad_distance_nm(seg, pad) < half_w + clr + LEGAL_SAFETY_EPS_NM {
            return false;
        }
        if let Some(drill) = pad.drill {
            let req = half_w + drill.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
            if point_to_segment_distance_nm(pad.position, seg) < req {
                return false;
            }
        }
    }

    // 4. Foreign tracks on `layer`.
    for track in tracks {
        if track.layer != layer || track.net == net_id {
            continue;
        }
        let clr = board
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
        let clr = board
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

/// Run deterministic pre-route **Plane Fanout** and construct effective inner `Power`-layer
/// `PlaneTrunk`s (ADR-0009).
pub(crate) fn run_plane_fanout(
    board: &Board,
    config: &PourPipelineConfig,
) -> Result<PlaneFanoutOutput, PourError> {
    if board.layers.len() < 3 || board.zones.is_empty() {
        return Ok(PlaneFanoutOutput::default());
    }

    let (Some(top_layer), Some(bottom_layer)) = (board.top_layer(), board.bottom_layer()) else {
        return Ok(PlaneFanoutOutput::default());
    };

    let is_inner = |layer_id: LayerId| layer_id != top_layer && layer_id != bottom_layer;

    if !board.zones.iter().any(|z| is_inner(z.layer)) {
        return Ok(PlaneFanoutOutput::default());
    }

    // 1. Compute effective zones across all layers with (Reverse(priority), zone_index)
    //    precedence, without dead-copper pruning.
    let pre_candidates = fill_candidate_zones(board, &[], &[])?;
    if pre_candidates.is_empty() {
        return Ok(PlaneFanoutOutput::default());
    }

    // Group zone outlines per layer sorted by `(Reverse(priority), zone_index)`.
    let mut sorted_layer_zones: HashMap<LayerId, Vec<&ZoneOutline>> = HashMap::new();
    let mut indexed_zones: Vec<(usize, &ZoneOutline)> = board.zones.iter().enumerate().collect();
    indexed_zones.sort_by_key(|&(zi, z)| (Reverse(z.priority), zi));
    for (_, z) in indexed_zones {
        sorted_layer_zones.entry(z.layer).or_default().push(z);
    }

    // Compute max priority per net for deterministic ordering.
    let mut max_priority_by_net: HashMap<NetId, u32> = HashMap::new();
    for z in &board.zones {
        max_priority_by_net
            .entry(z.net)
            .and_modify(|p| *p = (*p).max(z.priority))
            .or_insert(z.priority);
    }

    // Collect effective polygons per `(net, layer)` on inner layers.
    let mut inner_polys_by_net_layer: HashMap<(NetId, LayerId), Vec<FilledPolygon>> =
        HashMap::new();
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
    let indexed_inner_polys: HashMap<(NetId, LayerId), Vec<IndexedFilledPolygon<'_>>> =
        inner_polys_by_net_layer
            .iter()
            .map(|(&key, polys)| {
                let idx = polys.iter().map(IndexedFilledPolygon::new).collect();
                (key, idx)
            })
            .collect();

    // Inner layers partitioned by role.
    let inner_power_layers: Vec<LayerId> = board
        .layers
        .iter()
        .filter(|l| is_inner(l.id) && l.role == LayerRole::Power)
        .map(|l| l.id)
        .collect();
    let inner_sig_mixed_layers: Vec<LayerId> = board
        .layers
        .iter()
        .filter(|l| {
            is_inner(l.id) && matches!(l.role, LayerRole::Signal | LayerRole::Mixed)
        })
        .map(|l| l.id)
        .collect();

    // 2. Collect qualifying outer-layer SMD pads and their target inner layer(s).
    struct FanoutTask {
        net_priority: u32,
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
            tasks.push(FanoutTask {
                net_priority,
                net_id,
                pad_idx,
                pad_layer,
                target_layers,
            });
        }
    }

    // Deterministic ordering: descending net priority, net_id, pad coordinates, pad_idx.
    tasks.sort_by_key(|t| {
        let p = board.pads[t.pad_idx].position;
        (Reverse(t.net_priority), t.net_id, p.x.0, p.y.0, t.pad_idx)
    });

    // Build AabbTrees for pads and keepouts for fast local legality queries.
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
            bbox: ko.polygon.as_ref().and_then(|p| p.bbox()).unwrap_or(ko.rect),
            index: i as u32,
        })
        .collect();
    let ko_tree = AabbTree::build(ko_entries);

    let max_board_clr = board
        .nets
        .iter()
        .filter_map(|n| n.clearance)
        .fold(board.rules.clearance.max(board.rules.effective_min_clearance()), |a, b| a.max(b))
        .0;

    let mut out = PlaneFanoutOutput::default();
    let mut nearby_pads: Vec<&Pad> = Vec::new();
    let mut nearby_keepouts: Vec<&Keepout> = Vec::new();

    for task in &tasks {
        let pad = &board.pads[task.pad_idx];
        let net_id = task.net_id;
        let pad_layer = task.pad_layer;

        let eff_clr = board.effective_clearance(Some(net_id), None).0;
        let via_d = board.rules.via_diameter.0;
        let via_r = (via_d + 1) / 2;
        let track_w = board.effective_trace_width(net_id);
        let max_radius = config
            .fanout_max_radius_nm
            .unwrap_or_else(|| 2_i64.saturating_mul(via_d.saturating_add(eff_clr)))
            .max(0);

        let pad_layer_trackable =
            layer_allows_tracks(board, pad_layer, config.allow_power_layer_tracks);

        // Gather local pads and keepouts within interaction distance of the search disk.
        let query_margin = Nm(max_radius
            .saturating_add(via_r.max(track_w.0 / 2))
            .saturating_add(max_board_clr)
            .saturating_add(100_000));
        let search_bbox = Rect::new(pad.position, pad.position).expand(query_margin);

        nearby_pads.clear();
        pad_tree.query(search_bbox, |id| {
            nearby_pads.push(&board.pads[id as usize]);
        });
        nearby_keepouts.clear();
        ko_tree.query(search_bbox, |id| {
            nearby_keepouts.push(&board.keepouts[id as usize]);
        });

        let hits_target = |pt: Point| -> bool {
            task.target_layers.iter().any(|&l| {
                indexed_inner_polys
                    .get(&(net_id, l))
                    .is_some_and(|polys| polys.iter().any(|p| p.contains_point(pt)))
            })
        };

        // Priority 1: Via-in-pad when `allow_via_in_pad == true`.
        if board.rules.allow_via_in_pad
            && hits_target(pad.position)
            && is_via_legal_local(
                board,
                net_id,
                pad.position,
                &nearby_pads,
                &nearby_keepouts,
                &out.tracks,
                &out.vias,
            )
            && let Some(via) = make_through_via(board, net_id, pad.position)
        {
            out.vias.push(via);
            out.dedicated_count += 1;
            continue;
        }

        // Priority 2: Dedicated Through-Via within `max_radius`.
        let mut placed_dedicated = false;
        if pad_layer_trackable && max_radius > 0 {
            let mut radii: Vec<i64> = Vec::new();
            let mut r = RING_STEP_NM;
            while r < max_radius {
                radii.push(r);
                r = r.saturating_add(RING_STEP_NM);
            }
            if radii.last().copied() != Some(max_radius) {
                radii.push(max_radius);
            }

            'ring: for r in radii {
                for &angle in &SEARCH_ANGLES_RAD {
                    let cx = pad.position.x.0 + ((r as f64) * angle.cos()).round() as i64;
                    let cy = pad.position.y.0 + ((r as f64) * angle.sin()).round() as i64;
                    let pt = Point::nm(cx, cy);
                    if !hits_target(pt) {
                        continue;
                    }
                    if !is_via_legal_local(
                        board,
                        net_id,
                        pt,
                        &nearby_pads,
                        &nearby_keepouts,
                        &out.tracks,
                        &out.vias,
                    ) {
                        continue;
                    }
                    let stub = Track {
                        net: net_id,
                        layer: pad_layer,
                        start: pad.position,
                        end: pt,
                        width: track_w,
                    };
                    if !is_track_legal_local(
                        board,
                        &stub,
                        &nearby_pads,
                        &nearby_keepouts,
                        &out.tracks,
                        &out.vias,
                    ) {
                        continue;
                    }
                    if let Some(via) = make_through_via(board, net_id, pt) {
                        out.tracks.push(stub);
                        out.vias.push(via);
                        out.dedicated_count += 1;
                        placed_dedicated = true;
                        break 'ring;
                    }
                }
            }
        }
        if placed_dedicated {
            continue;
        }

        // Priority 3: Fallback to sharing a nearby same-net fanout via or THT pad within `max_radius`.
        let mut placed_shared = false;
        if pad_layer_trackable && max_radius > 0 {
            let max_r_f64 = max_radius as f64 + 1.0;
            let mut share_targets: Vec<(f64, Point)> = Vec::new();

            // Nearby already-placed same-net fanout vias that hit our target inner layer(s).
            for v in &out.vias {
                if v.net != net_id {
                    continue;
                }
                let d = pad.position.distance_nm(v.position);
                if d <= max_r_f64 && hits_target(v.position) {
                    share_targets.push((d, v.position));
                }
            }

            // Nearby same-net THT pads piercing our target inner layer(s).
            for &other in &nearby_pads {
                if other.net != Some(net_id)
                    || other.drill.is_none()
                    || other.zone_connect == Some(PadConnection::None)
                {
                    continue;
                }
                let d = pad.position.distance_nm(other.position);
                if d <= max_r_f64 && hits_target(other.position) {
                    share_targets.push((d, other.position));
                }
            }

            share_targets.sort_by(|a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.x.cmp(&b.1.x))
                    .then_with(|| a.1.y.cmp(&b.1.y))
            });

            for (_, target_pt) in share_targets {
                let stub = Track {
                    net: net_id,
                    layer: pad_layer,
                    start: pad.position,
                    end: target_pt,
                    width: track_w,
                };
                if is_track_legal_local(
                    board,
                    &stub,
                    &nearby_pads,
                    &nearby_keepouts,
                    &out.tracks,
                    &out.vias,
                ) {
                    out.tracks.push(stub);
                    out.shared_count += 1;
                    placed_shared = true;
                    break;
                }
            }
        }

        if !placed_shared {
            out.unfanned_count += 1;
        }
    }

    // 3. Build `PlaneTrunk`s from effective inner `LayerRole::Power`-layer pours
    //    (recomputed with fanout vias/tracks so foreign fanout Anti-Pads are already carved out).
    if !inner_power_layers.is_empty() {
        let trunk_candidates = if out.tracks.is_empty() && out.vias.is_empty() {
            pre_candidates
        } else {
            fill_candidate_zones(board, &out.tracks, &out.vias)?
        };
        for cand in trunk_candidates {
            if is_inner(cand.layer) && layer_role(board, cand.layer) == LayerRole::Power {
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
    }

    Ok(out)
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, Layer, LayerId, LayerRole, LayerSet, Nm, PadConnection, Point, Polygon, Rect, ZoneOutline};

    use super::*;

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
        b.add_smd_circle_pad("G_SMD", Point::mm(6.0, 8.0), Nm::from_mm(1.0), LayerId(0), Some(gnd));
        // THT pad -> must be skipped by Plane Fanout.
        b.add_tht_pad("G_THT", Point::mm(12.0, 8.0), Nm::from_mm(1.4), Nm::from_mm(0.7), Some(gnd));
        // PadConnection::None SMD pad -> must be skipped by Plane Fanout.
        b.add_smd_circle_pad("G_NONE", Point::mm(18.0, 8.0), Nm::from_mm(1.0), LayerId(0), Some(gnd));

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

        let res = run_plane_fanout(&board, &PourPipelineConfig::default())
            .expect("fanout succeeds");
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
        b.add_smd_circle_pad("G_NO_OUTER", Point::mm(6.0, 8.0), Nm::from_mm(1.0), LayerId(0), Some(gnd));
        // Right pad HAS an F.Cu pour -> must NOT fan out to inner Mixed zone.
        b.add_smd_circle_pad("G_HAS_OUTER", Point::mm(18.0, 8.0), Nm::from_mm(1.0), LayerId(0), Some(gnd));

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

        let res = run_plane_fanout(&board, &PourPipelineConfig::default())
            .expect("fanout succeeds");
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
        b.add_smd_circle_pad("G1", Point::mm(10.0, 7.0), Nm::from_mm(1.2), LayerId(0), Some(gnd));
        b.add_zone(
            gnd,
            LayerId(1),
            Polygon::from_rect(Rect::from_mm(0.5, 0.5, 19.5, 13.5)),
            Nm::from_um(250),
        );
        let mut board = b.build();
        board.rules.allow_via_in_pad = true;

        let res = run_plane_fanout(&board, &PourPipelineConfig::default())
            .expect("fanout succeeds");
        assert_eq!(res.dedicated_count, 1);
        assert_eq!(res.vias.len(), 1);
        assert_eq!(res.vias[0].position, Point::mm(10.0, 7.0));
        assert!(res.tracks.is_empty(), "via-in-pad should emit 0 escape stubs");
    }

    #[test]
    fn falls_back_to_sharing_nearby_same_net_tht_pad_when_via_blocked() {
        let mut b = Board::builder("share_tht", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Signal));
        let gnd = b.add_net("GND");

        // SMD pad at (10, 8) and same-net THT pad 1.3 mm away at (11.3, 8).
        b.add_smd_circle_pad("G_SMD", Point::mm(10.0, 8.0), Nm::from_mm(0.8), LayerId(0), Some(gnd));
        b.add_tht_pad("G_THT", Point::mm(11.3, 8.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(gnd));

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

        let res = run_plane_fanout(&board, &PourPipelineConfig::default())
            .expect("fanout succeeds");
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
        b.add_smd_circle_pad("G1", Point::mm(10.0, 7.0), Nm::from_mm(1.0), LayerId(0), Some(gnd));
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
    fn split_plane_precedence_resolves_priority_and_builds_plane_trunks() {
        let mut b = Board::builder("split_prio", Rect::from_mm(0.0, 0.0, 30.0, 18.0))
            .custom_layers(four_layer_stackup(LayerRole::Power, LayerRole::Power));
        let v33 = b.add_net("+3V3");
        let v5 = b.add_net("+5V");

        // +3V3 pad inside +3V3-only region -> fans out.
        b.add_smd_circle_pad("P33_IN", Point::mm(5.0, 9.0), Nm::from_mm(1.0), LayerId(0), Some(v33));
        // +3V3 pad inside +5V higher-priority overlap -> NOT over effective +3V3, so NOT fanned out.
        b.add_smd_circle_pad("P33_OVERLAP", Point::mm(16.0, 9.0), Nm::from_mm(1.0), LayerId(0), Some(v33));
        // +5V pad inside overlap -> fans out to +5V.
        b.add_smd_circle_pad("P5_IN", Point::mm(22.0, 9.0), Nm::from_mm(1.0), LayerId(0), Some(v5));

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
        assert_eq!(res.dedicated_count, 2, "P33_IN and P5_IN should fan out; P33_OVERLAP must not");
        assert_eq!(res.vias.len(), 2);
        assert!(res.vias.iter().any(|v| v.net == v33));
        assert!(res.vias.iter().any(|v| v.net == v5));

        // Verify plane_trunks exist for both +3V3 and +5V on In2.Cu, and +5V owns (16, 9).
        let v33_trunks: Vec<_> = res.plane_trunks.iter().filter(|t| t.net == v33).collect();
        let v5_trunks: Vec<_> = res.plane_trunks.iter().filter(|t| t.net == v5).collect();
        assert!(!v33_trunks.is_empty());
        assert!(!v5_trunks.is_empty());
        assert!(
            v5_trunks
                .iter()
                .any(|t| t.polygons.iter().any(|p| p.contains_point(Point::mm(16.0, 9.0)))),
            "+5V (priority 1) must own the overlap point (16, 9)"
        );
        assert!(
            !v33_trunks
                .iter()
                .any(|t| t.polygons.iter().any(|p| p.contains_point(Point::mm(16.0, 9.0)))),
            "+3V3 (priority 0) must yield the overlap point (16, 9)"
        );
    }
}
