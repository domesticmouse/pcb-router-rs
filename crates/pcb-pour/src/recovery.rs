//! Three-tier stranded pad / component recovery ladder (ADR-0008):
//!
//! - **Tier 1**: Off-grid dog-bone fanout (short escape stub + **Through-Via** or direct
//!   same-layer pour tie) for stranded **Surface-Mount Pads (SMD)** or `PadConnection::None` pads.
//! - **Tier 2**: Pour-aware fallback trace via [`SeededRouter::route_seeded`] with live
//!   **Filled Copper Zones** supplied as [`PlaneTrunk`]s (`allow_ripup: false`).
//! - **Tier 3**: Bounded targeted rip-up-and-reroute (`max_recovery_iterations`, default `3`)
//!   that negotiates blocking foreign signal nets alongside the stranded poured net, returning
//!   the best partial solution rather than aborting.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

use pcb_core::distance::{point_to_segment_distance_nm, segment_to_pad_distance_nm};
use pcb_core::{
    Board, LayerId, LayerRole, NetId, Pad, PlaneTrunk, Point, RouteSeed, SeededRouter, Track, Via,
};

use crate::config::PourPipelineConfig;
use crate::connectivity::{NetIslandRef, analyze_net_components};
use crate::filler::fill_zones;
use crate::stitch::{is_track_legal, is_via_legal, make_through_via, stitch_net_pours};
use crate::{PourError, PourResult};

/// Telemetry accumulated during Tier 1–3 recovery for a poured net.
#[derive(Clone, Debug, Default)]
pub(crate) struct RecoveryStats {
    pub(crate) tier1_tracks: usize,
    pub(crate) tier1_vias: usize,
    pub(crate) tier2_runs: u32,
    pub(crate) tier3_iters: u32,
    pub(crate) inner_iterations: u32,
    pub(crate) peak_heap_bytes: Option<u64>,
    pub(crate) modified: bool,
}

impl RecoveryStats {
    fn record_heap(&mut self, heap: Option<u64>) {
        if let Some(h) = heap {
            self.peak_heap_bytes = Some(self.peak_heap_bytes.map_or(h, |cur| cur.max(h)));
        }
    }
}

/// Collect live poured islands for `net_id` from `pour.zones`.
fn live_islands_for_net<'a>(pour: &'a PourResult, net_id: NetId) -> Vec<NetIslandRef<'a>> {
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
    islands
}

/// Count how many missing links remain to connect all pad-bearing components of `net_id`.
pub(crate) fn missing_pad_connections(
    board: &Board,
    net_id: NetId,
    tracks: &[Track],
    vias: &[Via],
    pour: &PourResult,
) -> usize {
    let islands = live_islands_for_net(pour, net_id);
    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    analysis.pad_bearing_count.saturating_sub(1)
}

/// Build one [`PlaneTrunk`] per live `FilledPolygon` island of `net_id` so disconnected
/// same-layer islands are never falsely unified into a single trunk component.
fn plane_trunks_for_net(pour: &PourResult, net_id: NetId) -> Vec<PlaneTrunk> {
    let mut trunks = Vec::new();
    for zone in &pour.zones {
        if zone.net != net_id {
            continue;
        }
        for poly in &zone.polygons {
            if poly.is_valid() {
                trunks.push(PlaneTrunk {
                    net: net_id,
                    layer: zone.layer,
                    polygons: vec![poly.clone()],
                });
            }
        }
    }
    trunks
}

/// Determine the primary routable copper layer on which a dog-bone stub can exit `pad`,
/// respecting the `LayerRole::Power` / `LayerRole::Jumper` track ban (ADR-0009).
fn pad_primary_layer(board: &Board, pad: &Pad, allow_power_layer_tracks: bool) -> Option<LayerId> {
    for layer in &board.layers {
        if !pad.layers.contains(layer.id) {
            continue;
        }
        let routable = match layer.role {
            LayerRole::Signal | LayerRole::Mixed => true,
            LayerRole::Power => allow_power_layer_tracks,
            LayerRole::Jumper => false,
        };
        if routable {
            return Some(layer.id);
        }
    }
    None
}

/// Tier 1: Off-grid dog-bone fanout for stranded pads on `net_id`.
///
/// For each pad in a minority pad-bearing component, searches concentric off-grid rings
/// within `dogbone_max_radius_nm` (default `2 * (via_diameter + eff_clearance)`) for the
/// shortest DRC-legal escape stub + **Through-Via** (or direct via-in-pad when permitted,
/// or direct same-layer stub into a live pour) that joins it to another pad-bearing component.
pub(crate) fn recover_tier1_dogbone(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
) {
    let islands = live_islands_for_net(pour, net_id);
    if islands.is_empty() {
        return;
    }

    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    if analysis.pad_bearing_count < 2 {
        return;
    }

    let pads: Vec<&Pad> = board
        .pads
        .iter()
        .filter(|p| p.net == Some(net_id))
        .collect();
    if pads.len() < 2 {
        return;
    }

    // Track component merges as dog-bones are placed.
    let mut parent: Vec<usize> = (0..analysis.component_count).collect();
    let find = |parent: &mut [usize], mut x: usize| -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };
    let union = |parent: &mut [usize], a: usize, b: usize| {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            parent[rb] = ra;
        }
    };

    // Identify the largest pad-bearing component (preferring most pads, then largest pour area).
    let mut comp_pad_count = vec![0usize; analysis.component_count];
    for &c in &analysis.pad_comp {
        comp_pad_count[c] += 1;
    }
    let mut comp_area = vec![0u128; analysis.component_count];
    for (idx, isl) in islands.iter().enumerate() {
        comp_area[analysis.island_comp[idx]] =
            comp_area[analysis.island_comp[idx]].saturating_add(isl.area_nm2);
    }

    let primary_comp = (0..analysis.component_count)
        .filter(|&c| analysis.comp_has_pad[c])
        .max_by_key(|&c| (comp_pad_count[c], comp_area[c]))
        .unwrap_or(0);

    let eff_clr = board.effective_clearance(Some(net_id), None).0;
    let via_d = board.rules.via_diameter.0;
    let via_r = (via_d + 1) / 2;
    let track_w = board.effective_trace_width(net_id);
    let max_radius = config
        .dogbone_max_radius_nm
        .unwrap_or_else(|| 2_i64.saturating_mul(via_d.saturating_add(eff_clr)))
        .max(via_d);

    const RING_STEP_NM: i64 = 125_000; // 0.125 mm
    const NUM_ANGLES: usize = 16; // includes all 8 octilinear directions

    // Try every pad not yet in `primary_comp` (and if primary_comp has no islands, try all).
    for (pi, &pad) in pads.iter().enumerate() {
        let my_root = find(&mut parent, analysis.pad_comp[pi]);
        let target_root = find(&mut parent, primary_comp);
        if my_root == target_root {
            continue;
        }

        let Some(pad_layer) = pad_primary_layer(board, pad, config.allow_power_layer_tracks) else {
            continue;
        };

        // Helper: find which different pad-bearing component (if any) a via at `pt` reaches.
        let via_hits_other_comp = |pt: Point, parent: &mut [usize]| -> Option<usize> {
            let cur_my = find(parent, analysis.pad_comp[pi]);
            for (idx, isl) in islands.iter().enumerate() {
                if isl.polygon.contains_point(pt) {
                    let rc = find(parent, analysis.island_comp[idx]);
                    if rc != cur_my && analysis.comp_has_pad[analysis.island_comp[idx]] {
                        return Some(rc);
                    }
                }
            }
            None
        };

        // 1. Direct via-in-pad when permitted.
        if board.rules.allow_via_in_pad
            && pad.drill.is_none()
            && is_via_legal(board, net_id, pad.position, tracks, vias)
            && let Some(hit_comp) = via_hits_other_comp(pad.position, &mut parent)
            && let Some(via) = make_through_via(board, net_id, pad.position)
        {
            vias.push(via);
            stats.tier1_vias += 1;
            stats.modified = true;
            union(&mut parent, analysis.pad_comp[pi], hit_comp);
            continue;
        }

        // 2. Search concentric off-grid rings for the shortest legal dog-bone stub + via
        //    (or direct same-layer stub into a live pour on `pad_layer`).
        let pad_r = pad.shape.bounding_radius_nm().ceil() as i64;
        let min_via_r = if board.rules.allow_via_in_pad && pad.drill.is_none() {
            RING_STEP_NM
        } else {
            pad_r.saturating_add(via_r).saturating_add(25_000)
        };

        let mut best_via_candidate: Option<(i64, Point, usize)> = None;
        let mut best_stub_only: Option<(i64, Point, usize)> = None;

        let mut r = RING_STEP_NM;
        while r <= max_radius {
            for k in 0..NUM_ANGLES {
                let angle = (k as f64) * (2.0 * PI / (NUM_ANGLES as f64));
                let cx = pad.position.x.0 + ((r as f64) * angle.cos()).round() as i64;
                let cy = pad.position.y.0 + ((r as f64) * angle.sin()).round() as i64;
                let pt = Point::nm(cx, cy);

                // Check direct same-layer stub to live pour (no via needed!).
                if best_stub_only.is_none() {
                    let cur_my = find(&mut parent, analysis.pad_comp[pi]);
                    let mut same_layer_hit = None;
                    for (idx, isl) in islands.iter().enumerate() {
                        if isl.layer == pad_layer && isl.polygon.contains_point(pt) {
                            let rc = find(&mut parent, analysis.island_comp[idx]);
                            if rc != cur_my && analysis.comp_has_pad[analysis.island_comp[idx]] {
                                same_layer_hit = Some(rc);
                                break;
                            }
                        }
                    }
                    if let Some(hit_comp) = same_layer_hit {
                        let cand = Track {
                            net: net_id,
                            layer: pad_layer,
                            start: pad.position,
                            end: pt,
                            width: track_w,
                        };
                        if is_track_legal(board, &cand, tracks, vias) {
                            best_stub_only = Some((r, pt, hit_comp));
                        }
                    }
                }

                // Check dog-bone stub + Through-Via.
                if r >= min_via_r
                    && best_via_candidate.is_none()
                    && let Some(hit_comp) = via_hits_other_comp(pt, &mut parent)
                    && is_via_legal(board, net_id, pt, tracks, vias)
                {
                    let cand = Track {
                        net: net_id,
                        layer: pad_layer,
                        start: pad.position,
                        end: pt,
                        width: track_w,
                    };
                    if is_track_legal(board, &cand, tracks, vias) {
                        best_via_candidate = Some((r, pt, hit_comp));
                    }
                }
            }

            if best_stub_only.is_some() || best_via_candidate.is_some() {
                break;
            }
            r = r.saturating_add(RING_STEP_NM);
        }

        if let Some((_, pt, hit_comp)) = best_stub_only {
            tracks.push(Track {
                net: net_id,
                layer: pad_layer,
                start: pad.position,
                end: pt,
                width: track_w,
            });
            stats.tier1_tracks += 1;
            stats.modified = true;
            union(&mut parent, analysis.pad_comp[pi], hit_comp);
        } else if let Some((_, pt, hit_comp)) = best_via_candidate
            && let Some(via) = make_through_via(board, net_id, pt)
        {
            tracks.push(Track {
                net: net_id,
                layer: pad_layer,
                start: pad.position,
                end: pt,
                width: track_w,
            });
            vias.push(via);
            stats.tier1_tracks += 1;
            stats.tier1_vias += 1;
            stats.modified = true;
            union(&mut parent, analysis.pad_comp[pi], hit_comp);
        }
    }
}

/// Tier 2: Pour-aware fallback trace via `inner.route_seeded` with `PlaneTrunk`s and
/// `allow_ripup: false`.
#[expect(clippy::too_many_arguments)]
pub(crate) fn recover_tier2_pour_aware<R: SeededRouter>(
    inner: &R,
    board: &Board,
    net_id: NetId,
    pour: &mut PourResult,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
) -> Result<(), PourError> {
    let before_missing = missing_pad_connections(board, net_id, tracks, vias, pour);
    if before_missing == 0 {
        return Ok(());
    }

    let skip_nets: Vec<NetId> = board
        .nets
        .iter()
        .map(|n| n.id)
        .filter(|&id| id != net_id)
        .collect();
    let plane_trunks = plane_trunks_for_net(pour, net_id);

    let seed = RouteSeed {
        locked_tracks: tracks.clone(),
        locked_vias: vias.clone(),
        existing_tracks: Vec::new(),
        existing_vias: Vec::new(),
        skip_nets,
        plane_trunks,
        allow_power_layer_tracks: config.allow_power_layer_tracks,
        allow_ripup: false,
    };

    stats.tier2_runs += 1;
    let Ok(out) = inner.route_seeded(board, &seed) else {
        return Ok(());
    };
    stats.inner_iterations = stats.inner_iterations.saturating_add(out.stats.iterations);
    stats.record_heap(out.stats.estimated_heap_bytes);

    let new_pour = fill_zones(board, &out.solution.tracks, &out.solution.vias)?;
    let after_missing =
        missing_pad_connections(board, net_id, &out.solution.tracks, &out.solution.vias, &new_pour);
    if after_missing < before_missing {
        *tracks = out.solution.tracks;
        *vias = out.solution.vias;
        *pour = new_pour;
        stats.modified = true;
    }

    Ok(())
}

/// Select up to `per_pad_count` closest blocking foreign routed nets for EACH stranded pad
/// of `net_id` (excluding nets in `higher_priority_nets`).
fn select_blocking_foreign_nets_per_pad(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    tracks: &[Track],
    vias: &[Via],
    higher_priority_nets: &HashSet<NetId>,
    per_pad_count: usize,
) -> HashSet<NetId> {
    let islands = live_islands_for_net(pour, net_id);
    let analysis = analyze_net_components(board, net_id, tracks, vias, &islands);
    if analysis.pad_bearing_count < 2 {
        return HashSet::new();
    }

    let pads: Vec<&Pad> = board
        .pads
        .iter()
        .filter(|p| p.net == Some(net_id))
        .collect();

    let mut comp_counts = vec![0usize; analysis.component_count];
    for &c in &analysis.pad_comp {
        comp_counts[c] += 1;
    }
    let primary_comp = (0..analysis.component_count)
        .filter(|&c| analysis.comp_has_pad[c])
        .max_by_key(|&c| comp_counts[c])
        .unwrap_or(0);

    let stranded_pads: Vec<&Pad> = pads
        .iter()
        .enumerate()
        .filter(|&(i, _)| analysis.pad_comp[i] != primary_comp)
        .map(|(_, &p)| p)
        .collect();
    if stranded_pads.is_empty() {
        return HashSet::new();
    }

    let mut selected = HashSet::new();
    for &pad in &stranded_pads {
        let mut min_dist_by_net: HashMap<NetId, f64> = HashMap::new();
        for tr in tracks {
            if tr.net == net_id || higher_priority_nets.contains(&tr.net) {
                continue;
            }
            let d = segment_to_pad_distance_nm(tr.segment(), pad);
            min_dist_by_net
                .entry(tr.net)
                .and_modify(|cur| *cur = cur.min(d))
                .or_insert(d);
        }
        for v in vias {
            if v.net == net_id || higher_priority_nets.contains(&v.net) {
                continue;
            }
            let d = point_to_segment_distance_nm(
                v.position,
                pcb_core::Segment::new(pad.position, pad.position),
            );
            min_dist_by_net
                .entry(v.net)
                .and_modify(|cur| *cur = cur.min(d))
                .or_insert(d);
        }

        let mut ranked: Vec<(NetId, f64)> = min_dist_by_net.into_iter().collect();
        ranked.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)));
        for (bn, _) in ranked.into_iter().take(per_pad_count) {
            selected.insert(bn);
        }
    }

    selected
}

/// Tier 3: Bounded targeted rip-up-and-reroute (`config.max_recovery_iterations`, default `3`).
///
/// Rips up the closest blocking foreign signal nets around each stranded pad alongside `net_id`,
/// re-routes them via `inner.route_seeded(..., allow_ripup: true)`, re-pours, re-stitches, and
/// returns the best partial solution seen across iterations without ever aborting.
#[expect(clippy::too_many_arguments)]
pub(crate) fn recover_tier3_bounded_ripup<R: SeededRouter>(
    inner: &R,
    board: &Board,
    net_id: NetId,
    pour: &mut PourResult,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    locked_fanout_tracks: &HashSet<(NetId, LayerId, Point, Point)>,
    higher_priority_nets: &HashSet<NetId>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
) -> Result<(), PourError> {
    if config.max_recovery_iterations == 0 {
        return Ok(());
    }

    let initial_missing = missing_pad_connections(board, net_id, tracks, vias, pour);
    if initial_missing == 0 {
        return Ok(());
    }

    let mut best_missing = initial_missing;
    let mut best_wirelength: f64 = tracks.iter().map(Track::length_nm).sum();
    let mut best_tracks = tracks.clone();
    let mut best_vias = vias.clone();
    let mut best_pour = pour.clone();

    for iter in 0..config.max_recovery_iterations {
        let per_pad_count = ((iter as usize) + 1) * 2;
        let selected_blockers = select_blocking_foreign_nets_per_pad(
            board,
            net_id,
            &best_pour,
            &best_tracks,
            &best_vias,
            higher_priority_nets,
            per_pad_count,
        );
        if selected_blockers.is_empty() {
            break;
        }
        stats.tier3_iters += 1;

        let mut locked_tracks = Vec::new();
        let mut existing_tracks = Vec::new();
        for tr in &best_tracks {
            let is_locked_fanout =
                locked_fanout_tracks.contains(&(tr.net, tr.layer, tr.start, tr.end));
            if !is_locked_fanout && (selected_blockers.contains(&tr.net) || tr.net == net_id) {
                existing_tracks.push(tr.clone());
            } else {
                locked_tracks.push(tr.clone());
            }
        }

        let mut locked_vias = Vec::new();
        let mut existing_vias = Vec::new();
        for v in &best_vias {
            if selected_blockers.contains(&v.net) {
                existing_vias.push(v.clone());
            } else {
                // Keep stitching vias of `net_id` and all other nets locked.
                locked_vias.push(v.clone());
            }
        }

        let skip_nets: Vec<NetId> = board
            .nets
            .iter()
            .map(|n| n.id)
            .filter(|id| *id != net_id && !selected_blockers.contains(id))
            .collect();

        // Supply live pours of `net_id` as PlaneTrunks so `net_id` only needs to route its
        // stranded components into the pour while blocking signal nets shift out of the way.
        let plane_trunks = plane_trunks_for_net(&best_pour, net_id);

        let seed = RouteSeed {
            locked_tracks,
            locked_vias,
            existing_tracks,
            existing_vias,
            skip_nets,
            plane_trunks,
            allow_power_layer_tracks: config.allow_power_layer_tracks,
            allow_ripup: true,
        };

        let Ok(out) = inner.route_seeded(board, &seed) else {
            continue;
        };
        stats.inner_iterations = stats.inner_iterations.saturating_add(out.stats.iterations);
        stats.record_heap(out.stats.estimated_heap_bytes);

        let mut cand_tracks = out.solution.tracks;
        let mut cand_vias = out.solution.vias;
        let mut cand_pour = fill_zones(board, &cand_tracks, &cand_vias)?;

        // Re-stitch and try Tier 1 dog-bone on the newly opened space.
        let stitch_out = stitch_net_pours(
            board,
            net_id,
            &cand_pour,
            &cand_tracks,
            &mut cand_vias,
            config,
        )?;
        if stitch_out.placed_vias > 0 {
            cand_pour = fill_zones(board, &cand_tracks, &cand_vias)?;
        }
        let mut tmp_stats = RecoveryStats::default();
        recover_tier1_dogbone(
            board,
            net_id,
            &cand_pour,
            &mut cand_tracks,
            &mut cand_vias,
            config,
            &mut tmp_stats,
        );
        if tmp_stats.modified {
            cand_pour = fill_zones(board, &cand_tracks, &cand_vias)?;
        }

        // Verify none of the ripped-up blocking nets became disconnected.
        let blocker_missing: usize = selected_blockers
            .iter()
            .map(|&bn| missing_pad_connections(board, bn, &cand_tracks, &cand_vias, &cand_pour))
            .sum();
        let net_missing =
            missing_pad_connections(board, net_id, &cand_tracks, &cand_vias, &cand_pour);
        let total_missing = net_missing + blocker_missing;
        let cand_wl: f64 = cand_tracks.iter().map(Track::length_nm).sum();

        if total_missing < best_missing
            || (total_missing == best_missing && cand_wl + 1.0 < best_wirelength)
        {
            best_missing = total_missing;
            best_wirelength = cand_wl;
            best_tracks = cand_tracks;
            best_vias = cand_vias;
            best_pour = cand_pour;
            stats.modified = true;
            if best_missing == 0 {
                break;
            }
        }
    }

    if stats.modified {
        *tracks = best_tracks;
        *vias = best_vias;
        *pour = best_pour;
    }

    Ok(())
}
