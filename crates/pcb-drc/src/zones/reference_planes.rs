use std::cmp::Reverse;

use pcb_core::distance::{
    point_to_indexed_filled_polygon_closest_within_nm, point_to_pad_distance_nm,
    point_to_pad_drill_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree};
use pcb_core::{FilledZoneKind, LayerRole, NetId, Nm, Point, Rect};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::spatial::IndexedZonePoly;
use crate::{
    CLEARANCE_EPS_NM, DrcContext, DrcViolation, INVALID_LAYER_SLOT, LayerFeatureTrees, Severity,
    ViolationKind,
};

/// Minimum signal track length (0.1 mm) eligible for adjacent **Reference Plane** diagnostics.
const REF_PLANE_MIN_TRACK_LEN_NM: f64 = 100_000.0;
/// Sampling interval (2.0 mm) along signal tracks for adjacent **Reference Plane** checks.
const REF_PLANE_SAMPLE_INTERVAL_NM: f64 = 2_000_000.0;
/// Search radius (0.5 mm) for poured **Reference Plane** copper beneath a signal sample.
const REF_PLANE_SEARCH_RADIUS_NM: f64 = 500_000.0;
/// Minimum via **Anti-Pad** exemption clearance margin (0.2 mm).
const REF_PLANE_MIN_ANTIPAD_MARGIN_NM: i64 = 200_000;
/// Minimum contiguous covered run length (2.0 mm, with 1 nm float tolerance) on each side of a
/// **Split Plane** boundary to emit `ReferencePlaneSplitCrossing`.
pub(super) const REF_PLANE_MIN_SPLIT_RUN_NM: f64 = 2_000_000.0 - 1.0;
/// Endpoint snapping tolerance (0.001 mm = 1000 nm) for connecting signal segments across junctions.
const REF_PLANE_ENDPOINT_SNAP_NM: i64 = 1_000;

#[inline]
pub(super) fn antipad_query_expand(margin_nm: i64) -> Nm {
    Nm(margin_nm + 1)
}

#[derive(Default)]
struct SplitGroup {
    tracks: Vec<SplitTrackSamples>,
    samples: Vec<SplitSample>,
}

struct SplitTrackSamples {
    track_idx: usize,
    step_nm: f64,
    start_sample: usize,
    sample_count: usize,
}

#[derive(Copy, Clone)]
struct SplitSample {
    pt: Point,
    plane_net: Option<NetId>,
}

#[derive(Copy, Clone)]
struct SplitEndpointRef {
    local_track: usize,
    is_end: bool,
    sample_idx: usize,
    pt: Point,
}

pub(super) struct SplitRunDsu {
    parent: Vec<usize>,
    pub(super) run_len_nm: Vec<f64>,
}

impl SplitRunDsu {
    pub(super) fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
            run_len_nm: vec![0.0; n],
        }
    }

    pub(super) fn find(&mut self, mut x: usize) -> usize {
        for _ in 0..self.parent.len() {
            let p = self.parent[x];
            if p == x {
                break;
            }
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    pub(super) fn union_with_len(&mut self, a: usize, b: usize, edge_len_nm: f64) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            self.run_len_nm[ra] += edge_len_nm;
        } else {
            self.parent[rb] = ra;
            self.run_len_nm[ra] += self.run_len_nm[rb] + edge_len_nm;
        }
    }
}

pub(super) fn check_reference_planes(
    ctx: &DrcContext<'_>,
    feature_trees: &LayerFeatureTrees,
    indexed_zones: &[IndexedZonePoly<'_>],
    violations: &mut Vec<DrcViolation>,
) {
    let board = ctx.board;
    let solution = ctx.solution;
    let layer_count = ctx.valid_layers.len();
    if layer_count < 2 {
        return;
    }
    if solution.tracks.is_empty() {
        return;
    }

    // 1. Identify poured reference layers (actual `FilledZoneKind::Pour` coverage, excluding
    //    Teardrops) and build per-layer poured-zone BVHs + max effective zone clearance.
    let mut pour_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut max_zone_clearance_by_layer: Vec<i64> = vec![0; layer_count];
    let mut poured_nets_by_layer: Vec<FxHashSet<NetId>> = vec![FxHashSet::default(); layer_count];
    let mut poured_nets: FxHashSet<NetId> = FxHashSet::default();
    for zo in &board.zones {
        poured_nets.insert(zo.net);
    }
    for (flat_i, za) in indexed_zones.iter().enumerate() {
        if za.kind != FilledZoneKind::Pour {
            continue;
        }
        poured_nets.insert(za.net);
        let l_idx = za.layer_slot as usize;
        poured_nets_by_layer[l_idx].insert(za.net);
        pour_entries_by_layer[l_idx].push(AabbEntry {
            bbox: za.bbox,
            index: flat_i as u32,
        });
        let zc = ctx.net_index.zone_clearance(za.net, za.clearance).0;
        max_zone_clearance_by_layer[l_idx] = max_zone_clearance_by_layer[l_idx].max(zc);
    }

    let poured_layers: Vec<usize> = pour_entries_by_layer
        .iter()
        .enumerate()
        .filter_map(|(idx, entries)| (!entries.is_empty()).then_some(idx))
        .collect();
    if poured_layers.is_empty() {
        return;
    }

    // 2. Map each copper layer to its nearest other poured layer by stackup index adjacency,
    //    breaking ties by `LayerRole::Power` first, then below-layer (`r > s`).
    let mut ref_layer_for: Vec<Option<usize>> = vec![None; layer_count];
    for (s, slot) in ref_layer_for.iter_mut().enumerate() {
        *slot = poured_layers
            .iter()
            .copied()
            .filter(|&r| r != s)
            .min_by_key(|&r| {
                (
                    s.abs_diff(r),
                    board.layers[r].role != LayerRole::Power,
                    Reverse(r),
                )
            });
    }

    let pour_trees: Vec<AabbTree> = pour_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();

    let search_expand = Nm(REF_PLANE_SEARCH_RADIUS_NM.ceil() as i64);

    // Split-plane sample groups keyed by `(signal_net, layer_slot)` — only populated when
    // the mapped reference layer carries >= 2 distinct poured nets.
    let mut split_groups: FxHashMap<(NetId, usize), SplitGroup> = FxHashMap::default();
    let mut split_group_order: Vec<(NetId, usize)> = Vec::new();

    // 3. Sample non-plane signal tracks (length >= 0.1 mm) every <= 2.0 mm.
    for (ti, track) in solution.tracks.iter().enumerate() {
        if poured_nets.contains(&track.net) {
            continue;
        }
        let l_slot = ctx.layer_slot_by_id[track.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        let l_idx = l_slot as usize;
        let Some(ref_slot) = ref_layer_for[l_idx] else {
            continue;
        };
        let len_nm = track.length_nm();
        if len_nm < REF_PLANE_MIN_TRACK_LEN_NM {
            continue;
        }

        let n = ((len_nm.ceil() as u64).div_ceil(REF_PLANE_SAMPLE_INTERVAL_NM as u64) as usize + 1)
            .max(2);
        let step_nm = len_nm / (n - 1) as f64;
        let antipad_margin_i64 =
            REF_PLANE_MIN_ANTIPAD_MARGIN_NM.max(max_zone_clearance_by_layer[ref_slot]);
        let antipad_margin_f64 = antipad_margin_i64 as f64;
        let antipad_expand = antipad_query_expand(antipad_margin_i64);
        let is_split_plane = poured_nets_by_layer[ref_slot].len() >= 2;

        let mut void_run_start: Option<Point> = None;
        let mut void_run_end: Point = track.start;
        let mut flush_void_run = |start_pt: Point, end_pt: Point| {
            push_ref_plane_void(
                board,
                ti,
                track.net,
                l_idx,
                ref_slot,
                Point::nm(
                    start_pt.x.0.midpoint(end_pt.x.0),
                    start_pt.y.0.midpoint(end_pt.y.0),
                ),
                violations,
            );
        };

        let (mut split_group, split_start_idx) = if is_split_plane {
            let key = (track.net, l_idx);
            if !split_groups.contains_key(&key) {
                split_group_order.push(key);
            }
            let entry = split_groups.entry(key).or_default();
            let start_idx = entry.samples.len();
            (Some(entry), start_idx)
        } else {
            (None, 0)
        };

        for i in 0..n {
            let t = i as f64 / (n - 1) as f64;
            let pt = Point::nm(
                (track.start.x.0 as f64 + t * (track.end.x.0 - track.start.x.0) as f64).round()
                    as i64,
                (track.start.y.0 as f64 + t * (track.end.y.0 - track.start.y.0) as f64).round()
                    as i64,
            );

            // Check poured reference-plane copper within 0.5 mm (and unique direct net if split plane).
            let mut has_pour = false;
            let mut direct_net: Option<NetId> = None;
            let mut ambiguous_direct = false;
            let query_bb = Rect::new(pt, pt).expand(search_expand);
            let _ = pour_trees[ref_slot].query_while(query_bb, |flat_u32| {
                let za = &indexed_zones[flat_u32 as usize];
                if let Some(cp) = point_to_indexed_filled_polygon_closest_within_nm(
                    pt,
                    &za.indexed,
                    REF_PLANE_SEARCH_RADIUS_NM,
                ) {
                    has_pour = true;
                    if !is_split_plane {
                        return std::ops::ControlFlow::Break(());
                    }
                    if cp.distance_nm <= CLEARANCE_EPS_NM {
                        match direct_net {
                            None => direct_net = Some(za.net),
                            Some(prev) if prev != za.net => ambiguous_direct = true,
                            Some(_) => {}
                        }
                    }
                }
                std::ops::ControlFlow::Continue(())
            });

            if let Some(group) = split_group.as_deref_mut() {
                let plane_net = if ambiguous_direct { None } else { direct_net };
                group.samples.push(SplitSample { pt, plane_net });
            }

            // Via and same-net THT Anti-Pad exemption if no poured copper was found within 0.5 mm.
            let mut antipad_exempt = false;
            if !has_pour {
                let antipad_query_bb = Rect::new(pt, pt).expand(antipad_expand);
                let _ = feature_trees.via_trees[ref_slot].query_while(antipad_query_bb, |vi_u32| {
                    let via = &solution.vias[vi_u32 as usize];
                    let via_radius = via.diameter.max(via.drill).half_f64();
                    let thresh = via_radius + antipad_margin_f64;
                    let dx = (pt.x.0 - via.position.x.0) as f64;
                    let dy = (pt.y.0 - via.position.y.0) as f64;
                    if dx * dx + dy * dy <= thresh * thresh {
                        antipad_exempt = true;
                        return std::ops::ControlFlow::Break(());
                    }
                    std::ops::ControlFlow::Continue(())
                });
                if !antipad_exempt {
                    let ref_layer_id = board.layers[ref_slot].id;
                    let _ =
                        feature_trees.pad_trees[ref_slot].query_while(antipad_query_bb, |pi_u32| {
                            let pad = &board.pads[pi_u32 as usize];
                            if pad.drill.is_none() || pad.net != Some(track.net) {
                                return std::ops::ControlFlow::Continue(());
                            }
                            let dist_nm = if pad.layers.contains(ref_layer_id) {
                                Some(point_to_pad_distance_nm(pt, pad))
                            } else {
                                point_to_pad_drill_distance_nm(pt, pad)
                            };
                            if dist_nm.is_some_and(|d| d <= antipad_margin_f64) {
                                antipad_exempt = true;
                                return std::ops::ControlFlow::Break(());
                            }
                            std::ops::ControlFlow::Continue(())
                        });
                }
            }

            let is_void = !has_pour && !antipad_exempt;
            if is_void {
                if void_run_start.is_none() {
                    void_run_start = Some(pt);
                }
                void_run_end = pt;
            } else if let Some(start_pt) = void_run_start.take() {
                flush_void_run(start_pt, void_run_end);
            }
        }
        if let Some(start_pt) = void_run_start {
            flush_void_run(start_pt, void_run_end);
        }

        if let Some(group) = split_group {
            group.tracks.push(SplitTrackSamples {
                track_idx: ti,
                step_nm,
                start_sample: split_start_idx,
                sample_count: n,
            });
        }
    }

    // 4. Detect Split Plane net transitions across contiguous covered runs (>= 2.0 mm on each side).
    for (sig_net, l_idx) in split_group_order {
        let Some(group) = split_groups.get(&(sig_net, l_idx)) else {
            continue;
        };
        let Some(ref_slot) = ref_layer_for[l_idx] else {
            continue;
        };
        detect_split_plane_crossings(board, sig_net, (l_idx, ref_slot), group, violations);
    }
}

fn detect_split_plane_crossings(
    board: &pcb_core::Board,
    sig_net: NetId,
    (l_idx, ref_slot): (usize, usize),
    group: &SplitGroup,
    violations: &mut Vec<DrcViolation>,
) {
    let tracks = &group.tracks;
    let samples = &group.samples;
    let mut dsu = SplitRunDsu::new(samples.len());
    let mut endpoint_buckets: FxHashMap<(i64, i64), Vec<SplitEndpointRef>> = FxHashMap::default();

    for (local_ti, st) in tracks.iter().enumerate() {
        let base = st.start_sample;
        for k in 0..st.sample_count.saturating_sub(1) {
            let u = base + k;
            let v = u + 1;
            if samples[u].plane_net.is_some() && samples[u].plane_net == samples[v].plane_net {
                dsu.union_with_len(u, v, st.step_nm);
            }
        }
        for &(is_end, sample_idx) in &[(false, base), (true, base + st.sample_count - 1)] {
            let pt = samples[sample_idx].pt;
            let cell = (
                pt.x.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
                pt.y.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
            );
            endpoint_buckets
                .entry(cell)
                .or_default()
                .push(SplitEndpointRef {
                    local_track: local_ti,
                    is_end,
                    sample_idx,
                    pt,
                });
        }
    }

    // Connect matching endpoints across tracks within 0.001 mm snap tolerance.
    let mut junctions: Vec<(SplitEndpointRef, SplitEndpointRef)> = Vec::new();
    for (&(cx, cy), bucket) in &endpoint_buckets {
        for &ea in bucket {
            for nx in (cx - 1)..=(cx + 1) {
                for ny in (cy - 1)..=(cy + 1) {
                    let Some(other_bucket) = endpoint_buckets.get(&(nx, ny)) else {
                        continue;
                    };
                    for &eb in other_bucket {
                        if ea.local_track >= eb.local_track {
                            continue;
                        }
                        if (ea.pt.x.0 - eb.pt.x.0).abs() <= REF_PLANE_ENDPOINT_SNAP_NM
                            && (ea.pt.y.0 - eb.pt.y.0).abs() <= REF_PLANE_ENDPOINT_SNAP_NM
                        {
                            junctions.push((ea, eb));
                            if samples[ea.sample_idx].plane_net.is_some()
                                && samples[ea.sample_idx].plane_net
                                    == samples[eb.sample_idx].plane_net
                            {
                                dsu.union_with_len(ea.sample_idx, eb.sample_idx, 0.0);
                            }
                        }
                    }
                }
            }
        }
    }

    // Evaluate retained samples (contiguous run length >= 2.0 mm) and intra-track crossings.
    let mut track_first_retained: Vec<Option<NetId>> = vec![None; tracks.len()];
    let mut track_last_retained: Vec<Option<NetId>> = vec![None; tracks.len()];

    for (local_ti, st) in tracks.iter().enumerate() {
        let mut prev_retained: Option<(Point, NetId)> = None;
        for k in 0..st.sample_count {
            let u = st.start_sample + k;
            let Some(rnet) = samples[u].plane_net else {
                continue;
            };
            let root = dsu.find(u);
            if dsu.run_len_nm[root] < REF_PLANE_MIN_SPLIT_RUN_NM {
                continue;
            }
            if track_first_retained[local_ti].is_none() {
                track_first_retained[local_ti] = Some(rnet);
            }
            track_last_retained[local_ti] = Some(rnet);
            if let Some((prev_pt, prev_net)) = prev_retained
                && prev_net != rnet
            {
                let loc = Point::nm(
                    prev_pt.x.0.midpoint(samples[u].pt.x.0),
                    prev_pt.y.0.midpoint(samples[u].pt.y.0),
                );
                push_ref_plane_split_crossing(
                    board,
                    st.track_idx,
                    sig_net,
                    (prev_net, rnet),
                    (l_idx, ref_slot),
                    loc,
                    violations,
                );
            }
            prev_retained = Some((samples[u].pt, rnet));
        }
    }

    // Evaluate inter-track junction crossings (e.g. when a vertex lands inside a split gap).
    junctions
        .sort_unstable_by_key(|(ea, eb)| (ea.local_track, eb.local_track, ea.is_end, eb.is_end));
    let mut emitted_junctions: FxHashSet<(i64, i64, NetId, NetId)> = FxHashSet::default();
    let mut adj: Vec<Vec<(usize, bool, Point)>> = vec![Vec::new(); tracks.len()];
    for &(ea, eb) in &junctions {
        let loc = Point::nm(ea.pt.x.0.midpoint(eb.pt.x.0), ea.pt.y.0.midpoint(eb.pt.y.0));
        adj[ea.local_track].push((eb.local_track, eb.is_end, loc));
        adj[eb.local_track].push((ea.local_track, ea.is_end, loc));

        let net_a = if ea.is_end {
            track_last_retained[ea.local_track]
        } else {
            track_first_retained[ea.local_track]
        };
        let net_b = if eb.is_end {
            track_last_retained[eb.local_track]
        } else {
            track_first_retained[eb.local_track]
        };
        let (Some(na), Some(nb)) = (net_a, net_b) else {
            continue;
        };
        if na == nb {
            continue;
        }
        let key = (
            loc.x.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
            loc.y.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
            na.min(nb),
            na.max(nb),
        );
        if emitted_junctions.insert(key) {
            push_ref_plane_split_crossing(
                board,
                tracks[ea.local_track].track_idx,
                sig_net,
                (na, nb),
                (l_idx, ref_slot),
                loc,
                violations,
            );
        }
    }

    // Evaluate crossings bridged by one or more short unretained segments wholly inside a split gap.
    let mut visited_unretained: FxHashSet<usize> = FxHashSet::default();
    let mut queue = std::collections::VecDeque::new();
    for start_ti in 0..tracks.len() {
        if track_first_retained[start_ti].is_some() || !visited_unretained.insert(start_ti) {
            continue;
        }
        queue.clear();
        queue.push_back(start_ti);
        let mut boundary_hits: Vec<(NetId, Point, usize)> = Vec::new();
        while let Some(u) = queue.pop_front() {
            for &(v, v_is_end, j_loc) in &adj[u] {
                if let Some(vnet) = if v_is_end {
                    track_last_retained[v]
                } else {
                    track_first_retained[v]
                } {
                    boundary_hits.push((vnet, j_loc, tracks[u].track_idx));
                } else if visited_unretained.insert(v) {
                    queue.push_back(v);
                }
            }
        }
        if let Some(&(na, pt_a, bridge_ti)) = boundary_hits.first()
            && let Some(&(nb, pt_b, _)) = boundary_hits.iter().find(|&&(net, _, _)| net != na)
        {
            let loc = Point::nm(pt_a.x.0.midpoint(pt_b.x.0), pt_a.y.0.midpoint(pt_b.y.0));
            let key = (
                loc.x.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
                loc.y.0.div_euclid(REF_PLANE_ENDPOINT_SNAP_NM),
                na.min(nb),
                na.max(nb),
            );
            if emitted_junctions.insert(key) {
                push_ref_plane_split_crossing(
                    board,
                    bridge_ti,
                    sig_net,
                    (na, nb),
                    (l_idx, ref_slot),
                    loc,
                    violations,
                );
            }
        }
    }
}

fn push_ref_plane_split_crossing(
    board: &pcb_core::Board,
    track_idx: usize,
    net: NetId,
    (ref_net_a, ref_net_b): (NetId, NetId),
    (l_slot, ref_slot): (usize, usize),
    loc: Point,
    violations: &mut Vec<DrcViolation>,
) {
    let label = format!("track#{track_idx}({net})");
    let layer = board.layers[l_slot].id;
    let reference_layer = board.layers[ref_slot].id;
    violations.push(DrcViolation {
        severity: Severity::Warning,
        kind: ViolationKind::ReferencePlaneSplitCrossing {
            layer,
            reference_layer,
            net,
            ref_net_a,
            ref_net_b,
            item: label.clone(),
        },
        location: loc,
        message: format!(
            "{label} on {} crosses split reference plane on {} ({ref_net_a} -> {ref_net_b})",
            board.layers[l_slot].name, board.layers[ref_slot].name
        ),
    });
}

fn push_ref_plane_void(
    board: &pcb_core::Board,
    track_idx: usize,
    net: NetId,
    l_slot: usize,
    ref_slot: usize,
    loc: Point,
    violations: &mut Vec<DrcViolation>,
) {
    let label = format!("track#{track_idx}({net})");
    let layer = board.layers[l_slot].id;
    let reference_layer = board.layers[ref_slot].id;
    violations.push(DrcViolation {
        severity: Severity::Warning,
        kind: ViolationKind::ReferencePlaneVoid {
            layer,
            reference_layer,
            net,
            item: label.clone(),
        },
        location: loc,
        message: format!(
            "{label} on {} lacks adjacent reference plane copper on {} (no pour within 0.500mm)",
            board.layers[l_slot].name, board.layers[ref_slot].name
        ),
    });
}
