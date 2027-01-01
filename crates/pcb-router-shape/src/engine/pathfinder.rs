//! Decoupled PathFinder negotiated-congestion rip-up-and-reroute loop, snapshot tracking,
//! warm-start / rip-up / restore helpers, and post-routing optimization dispatch for
//! [`ShapeEngine`] (ADR-0015 / #176, #178, #185, #187).

use std::mem::size_of;

use pcb_core::observe::{
    TrackMultiKey, ViaMultiKey, check_cancelled, emit_event, track_multi_key, via_multi_key,
    wants_events,
};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::time::ElapsedTimer;
use pcb_core::{
    NetId, Pad, RouteError, RouteEvent, RouteObserver, RoutePhase, RouteSeed, RoutingSolution,
    SeededComponent, Track, Via, build_net_components, ordered_routable_nets, resolve_layer_index,
    resolve_via_span_indices,
};
use rustc_hash::{FxHashMap, FxHashSet};

use super::ShapeEngine;
use super::trunks::{build_net_prim_order, prim_mst_component_order, select_start_component};
use crate::congestion::{
    ConflictReport, STAGNATION_NEIGHBOR_RADIUS_NM, detect_dynamic_conflicts,
    find_stagnation_neighbor_nets, history_increment_nm,
};
use crate::escape::{PadEscapeSet, compute_pad_escapes};
use crate::post_opt::{
    NetRouteBundle, PostOptConfig, PostOptContext, TRACE_SPREAD_GLOBAL_PASSES,
    canonicalize_solution_with_verbatim, optimize_net_cleanup_and_vias, optimize_net_spread_pass,
};
use crate::spatial::{DynTrackId, DynViaId, DynamicSpatialIndex};

/// Phase selector for [`ShapeEngine::run_post_opt_net_step`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum PostOptStep {
    CleanupAndVias,
    SpreadPass,
}

/// Consecutive non-improving iterations before triggering stagnation recovery (ADR-0015 / #176).
pub(super) const STAGNATION_THRESHOLD: u32 = 3;

pub(super) struct NetRouteState {
    pub(super) net: NetId,
    pub(super) pad_indices: Vec<usize>,
    pub(super) pad_escapes: Vec<PadEscapeSet>,
    pub(super) components: Vec<SeededComponent>,
    pub(super) component_order: Vec<usize>,
    /// Verbatim warm-started geometry when `seed.allow_ripup == true` and this net was already
    /// fully connected by `existing_*` copper. Cleared to `None` if the net is ever ripped up.
    pub(super) seeded_geometry: Option<(Vec<Track>, Vec<Via>)>,
    pub(super) tracks: Vec<Track>,
    pub(super) vias: Vec<Via>,
    pub(super) track_ids: Vec<DynTrackId>,
    pub(super) via_ids: Vec<DynViaId>,
    pub(super) unrouted_connections: usize,
    pub(super) had_route: bool,
}

impl NetRouteState {
    pub(super) fn heap_bytes(&self) -> usize {
        let seeded_bytes = self
            .seeded_geometry
            .as_ref()
            .map_or(0, |(t, v)| route_storage_bytes(t.capacity(), v.capacity()));
        self.pad_indices.capacity() * size_of::<usize>()
            + self.tracks.capacity() * size_of::<Track>()
            + self.vias.capacity() * size_of::<Via>()
            + self.track_ids.capacity() * size_of::<DynTrackId>()
            + self.via_ids.capacity() * size_of::<DynViaId>()
            + seeded_bytes
    }
}

pub(super) struct NetSnapshot {
    pub(super) tracks: Vec<Track>,
    pub(super) vias: Vec<Via>,
    pub(super) seeded_geometry: Option<(Vec<Track>, Vec<Via>)>,
    pub(super) unrouted_connections: usize,
}

impl NetSnapshot {
    pub(super) fn heap_bytes(&self) -> usize {
        let seeded_bytes = self
            .seeded_geometry
            .as_ref()
            .map_or(0, |(t, v)| route_storage_bytes(t.capacity(), v.capacity()));
        route_storage_bytes(self.tracks.capacity(), self.vias.capacity()) + seeded_bytes
    }
}

pub(super) struct BestSnapshot {
    pub(super) conflict_count: usize,
    pub(super) unrouted_connections: usize,
    pub(super) total_wirelength_nm: u128,
    pub(super) nets: Vec<NetSnapshot>,
    pub(super) conflicts: ConflictReport,
}

impl BestSnapshot {
    pub(super) fn key(&self) -> (usize, usize, u128) {
        (
            self.conflict_count,
            self.unrouted_connections,
            self.total_wirelength_nm,
        )
    }

    pub(super) fn heap_bytes(&self) -> usize {
        self.nets.capacity() * size_of::<NetSnapshot>()
            + self.nets.iter().map(NetSnapshot::heap_bytes).sum::<usize>()
    }
}

pub(super) struct PathFinderOutcome {
    pub(super) solution: RoutingSolution,
    pub(super) iterations: u32,
    pub(super) final_conflicts: ConflictReport,
    pub(super) final_unrouted: usize,
    pub(super) pathfinder_ms: f64,
    pub(super) post_opt_ms: f64,
}

pub(super) fn subtract_locked_copper(
    tracks: &[Track],
    all_vias: &[Via],
    locked_tracks: &[pcb_core::IndexedTrack],
    locked_vias: &[pcb_core::IndexedVia],
) -> (FxHashMap<NetId, Vec<Track>>, FxHashMap<NetId, Vec<Via>>) {
    let mut locked_track_counts: FxHashMap<TrackMultiKey, usize> = FxHashMap::default();
    for it in locked_tracks {
        *locked_track_counts
            .entry(track_multi_key(&it.track))
            .or_insert(0) += 1;
    }
    let mut locked_via_counts: FxHashMap<ViaMultiKey, usize> = FxHashMap::default();
    for iv in locked_vias {
        *locked_via_counts.entry(via_multi_key(&iv.via)).or_insert(0) += 1;
    }

    let mut final_tracks_by_net: FxHashMap<NetId, Vec<Track>> = FxHashMap::default();
    for tr in tracks {
        let key = track_multi_key(tr);
        if let Some(cnt) = locked_track_counts.get_mut(&key)
            && *cnt > 0
        {
            *cnt -= 1;
            continue;
        }
        final_tracks_by_net
            .entry(tr.net)
            .or_default()
            .push(tr.clone());
    }

    let mut final_vias_by_net: FxHashMap<NetId, Vec<Via>> = FxHashMap::default();
    for v in all_vias {
        let key = via_multi_key(v);
        if let Some(cnt) = locked_via_counts.get_mut(&key)
            && *cnt > 0
        {
            *cnt -= 1;
            continue;
        }
        final_vias_by_net.entry(v.net).or_default().push(v.clone());
    }

    (final_tracks_by_net, final_vias_by_net)
}

impl ShapeEngine<'_> {
    pub(super) fn run_pathfinder(
        &mut self,
        seed: &RouteSeed,
        mut observer: Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<PathFinderOutcome, RouteError> {
        let pf_start = ElapsedTimer::start();
        check_cancelled(&observer)?;
        if wants_events(&observer) {
            emit_event(
                &mut observer,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                },
            )?;
        }
        if self.routable_layers.is_empty() {
            return Ok(PathFinderOutcome {
                solution: self.locked_solution(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        }

        let base_net_order: Vec<NetId> = ordered_routable_nets(self.board)
            .into_iter()
            .filter(|net| !self.skip_nets.contains(net))
            .collect();
        if base_net_order.is_empty() {
            return Ok(PathFinderOutcome {
                solution: self.locked_solution(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        }

        // Precompute SeededComponents, Prim component order, static pad escapes, and optional
        // warm-started ripupable routes once per net.
        let mut net_states: Vec<NetRouteState> = Vec::with_capacity(base_net_order.len());
        for &net in &base_net_order {
            let pad_indices = build_net_prim_order(self.board, net);
            let pads: Vec<&Pad> = pad_indices.iter().map(|&pi| &self.board.pads[pi]).collect();
            let components = build_net_components(
                self.board,
                net,
                &pads,
                self.static_idx.locked_tracks(),
                self.static_idx.locked_vias(),
                &self.plane_trunks,
                &[],
                &[],
            );
            if components.len() < 2 {
                // Already fully connected by touching pads, locked copper, and/or plane trunks.
                // When `seed.allow_ripup == true`, still warm-start any `existing_*` copper for
                // this net so it stays collision-checked, emitted verbatim if unconflicted, and
                // ripupable if it blocks another net (matching `pcb-router-grid`).
                if seed.allow_ripup {
                    let net_tracks: Vec<Track> = seed
                        .existing_tracks
                        .iter()
                        .filter(|t| t.net == net)
                        .cloned()
                        .collect();
                    let net_vias: Vec<Via> = seed
                        .existing_vias
                        .iter()
                        .filter(|v| v.net == net)
                        .cloned()
                        .collect();
                    if !net_tracks.is_empty() || !net_vias.is_empty() {
                        let mut state = NetRouteState {
                            net,
                            pad_indices,
                            pad_escapes: Vec::new(),
                            components,
                            component_order: Vec::new(),
                            seeded_geometry: None,
                            tracks: Vec::new(),
                            vias: Vec::new(),
                            track_ids: Vec::new(),
                            via_ids: Vec::new(),
                            unrouted_connections: 0,
                            had_route: false,
                        };
                        self.warm_start_net(&mut state, net_tracks, net_vias)?;
                        if wants_events(&observer) {
                            emit_event(
                                &mut observer,
                                RouteEvent::NetRouted {
                                    net,
                                    tracks: state.tracks.clone(),
                                    vias: state.vias.clone(),
                                },
                            )?;
                        }
                        check_cancelled(&observer)?;
                        net_states.push(state);
                    }
                }
                continue;
            }

            let start_comp = select_start_component(&components);
            let component_order =
                prim_mst_component_order(&pads, &components, &self.trunk_accels, start_comp);

            let mut pad_escapes = Vec::with_capacity(pad_indices.len());
            for &pi in &pad_indices {
                pad_escapes.push(compute_pad_escapes(
                    &self.static_idx,
                    &self.board.pads[pi],
                    net,
                    &self.routable_layers,
                    self.config.max_neckdown_length,
                    &mut self.counters.narrowphase,
                ));
            }

            let mut state = NetRouteState {
                net,
                pad_indices,
                pad_escapes,
                components,
                component_order,
                seeded_geometry: None,
                tracks: Vec::new(),
                vias: Vec::new(),
                track_ids: Vec::new(),
                via_ids: Vec::new(),
                unrouted_connections: 0,
                had_route: false,
            };

            // Warm-start connected existing routes when `seed.allow_ripup == true`.
            if seed.allow_ripup {
                let net_tracks: Vec<Track> = seed
                    .existing_tracks
                    .iter()
                    .filter(|t| t.net == net)
                    .cloned()
                    .collect();
                let net_vias: Vec<Via> = seed
                    .existing_vias
                    .iter()
                    .filter(|v| v.net == net)
                    .cloned()
                    .collect();
                if !net_tracks.is_empty() || !net_vias.is_empty() {
                    let full_comps = build_net_components(
                        self.board,
                        net,
                        &pads,
                        self.static_idx.locked_tracks(),
                        self.static_idx.locked_vias(),
                        &self.plane_trunks,
                        &net_tracks,
                        &net_vias,
                    );
                    if full_comps.len() <= 1 {
                        self.warm_start_net(&mut state, net_tracks, net_vias)?;
                        if wants_events(&observer) {
                            emit_event(
                                &mut observer,
                                RouteEvent::NetRouted {
                                    net,
                                    tracks: state.tracks.clone(),
                                    vias: state.vias.clone(),
                                },
                            )?;
                        }
                    }
                }
            }

            check_cancelled(&observer)?;
            net_states.push(state);
        }

        if net_states.is_empty() {
            return Ok(PathFinderOutcome {
                solution: self.locked_solution(),
                iterations: 0,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        }

        let max_iters = self.config.max_iterations;
        let mut best: Option<BestSnapshot> = None;
        let mut best_is_current = false;
        let mut current_conflicts = ConflictReport::default();
        let mut current_unrouted = 0usize;
        let mut best_progress_key = (usize::MAX, usize::MAX);
        let mut stagnation_count: u32 = 0;
        let mut rotation_step: usize = 0;
        let mut last_conflicts = ConflictReport::default();
        let mut stamped_this_iter: FxHashSet<(u8, i32, i32)> = FxHashSet::default();
        let mut iterations_run: u32 = 0;

        for iter in 1..=max_iters {
            check_cancelled(&observer)?;
            iterations_run = iter;
            let stagnating = stagnation_count >= STAGNATION_THRESHOLD;
            let pop_cap = adaptive_pop_cap(iter, stagnating, self.config.max_pops_per_connection);
            let h_weight = if stagnating {
                1.0
            } else {
                self.config.heuristic_weight
            };

            // Determine which nets to route in this iteration.
            let nets_to_route: Vec<usize> = if iter == 1 {
                // Route all nets not already warm-started from `existing_*`.
                (0..net_states.len())
                    .filter(|&i| net_states[i].seeded_geometry.is_none())
                    .collect()
            } else {
                let mut ripup_set: FxHashSet<NetId> = last_conflicts.conflicting_nets.clone();
                for ns in &net_states {
                    if ns.unrouted_connections > 0 {
                        ripup_set.insert(ns.net);
                    }
                }
                if stagnating {
                    let radius = stagnation_neighbor_radius_nm(stagnation_count);
                    let neighbors = find_stagnation_neighbor_nets(
                        &mut self.dyn_idx,
                        &last_conflicts.conflicts,
                        radius,
                    );
                    ripup_set.extend(neighbors);
                }

                let mut ordered: Vec<usize> = (0..net_states.len())
                    .filter(|&i| ripup_set.contains(&net_states[i].net))
                    .collect();
                rotate_ripup_order(&mut ordered, rotation_step);
                rotation_step = rotation_step.wrapping_add(1);
                ordered
            };

            if wants_events(&observer) {
                let (conflicting_nets, unrouted_nets) = if iter == 1 {
                    (0, nets_to_route.len())
                } else {
                    (
                        last_conflicts.conflicting_nets.len(),
                        net_states
                            .iter()
                            .filter(|ns| ns.unrouted_connections > 0)
                            .count(),
                    )
                };
                emit_event(
                    &mut observer,
                    RouteEvent::IterationStarted {
                        iteration: iter,
                        conflicting_nets,
                        unrouted_nets,
                    },
                )?;
            }

            for &ni in &nets_to_route {
                check_cancelled(&observer)?;
                if iter > 1 {
                    let backup_tracks = std::mem::take(&mut net_states[ni].tracks);
                    let backup_vias = std::mem::take(&mut net_states[ni].vias);
                    let backup_seeded = net_states[ni].seeded_geometry.take();
                    let backup_unrouted = net_states[ni].unrouted_connections;
                    let backup_had_route = net_states[ni].had_route;

                    self.rip_up_net(&mut net_states[ni]);
                    self.total_ripups += 1;
                    if wants_events(&observer) {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRippedUp {
                                net: net_states[ni].net,
                            },
                        )?;
                    }

                    self.route_net_pathfinder(
                        &mut net_states[ni],
                        iter,
                        pop_cap,
                        h_weight,
                        observer.as_deref(),
                    )?;

                    // Pop-cap fallback: retain prior statically-legal route if reroute regressed.
                    if should_restore_backup(
                        backup_had_route,
                        net_states[ni].unrouted_connections,
                        backup_unrouted,
                    ) {
                        self.rip_up_net(&mut net_states[ni]);
                        self.restore_net(
                            &mut net_states[ni],
                            backup_tracks,
                            backup_vias,
                            backup_seeded,
                            backup_unrouted,
                        );
                    }
                    if wants_events(&observer) {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRouted {
                                net: net_states[ni].net,
                                tracks: net_states[ni].tracks.clone(),
                                vias: net_states[ni].vias.clone(),
                            },
                        )?;
                    }
                } else {
                    self.route_net_pathfinder(
                        &mut net_states[ni],
                        iter,
                        pop_cap,
                        h_weight,
                        observer.as_deref(),
                    )?;
                    if wants_events(&observer) {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRouted {
                                net: net_states[ni].net,
                                tracks: net_states[ni].tracks.clone(),
                                vias: net_states[ni].vias.clone(),
                            },
                        )?;
                    }
                }
            }

            // Collect live dynamic primitive handles in deterministic order and verify exact conflicts.
            let mut all_tids = Vec::new();
            let mut all_vids = Vec::new();
            let mut total_unrouted = 0usize;
            let mut total_wirelength_nm = 0u128;
            for ns in &net_states {
                all_tids.extend_from_slice(&ns.track_ids);
                all_vids.extend_from_slice(&ns.via_ids);
                total_unrouted += ns.unrouted_connections;
                for tr in &ns.tracks {
                    total_wirelength_nm = total_wirelength_nm
                        .saturating_add(tr.segment().length_nm().round() as u128);
                }
            }

            let (conflicts, cands, dcalls) =
                detect_dynamic_conflicts(&self.static_idx, &mut self.dyn_idx, &all_tids, &all_vids);
            self.dyn_candidates += cands;
            self.dyn_dist_calls += dcalls;

            let conflict_count = conflicts.count();
            let cand_key = (conflict_count, total_unrouted, total_wirelength_nm);
            let will_break_converged = conflict_count == 0 && (total_unrouted == 0 || iter >= 2);
            if is_better_snapshot(cand_key, best.as_ref().map(BestSnapshot::key)) {
                if will_break_converged {
                    // Converging on the live state: no need to clone all nets into
                    // `BestSnapshot` or rip-up/restore them after the loop.
                    best = None;
                    best_is_current = true;
                    current_conflicts = conflicts;
                    current_unrouted = total_unrouted;
                    let route_bytes = total_route_heap_bytes(&net_states, best.as_ref());
                    self.sample_heap(route_bytes);
                    break;
                }
                best_is_current = true;
                let nets: Vec<NetSnapshot> = net_states
                    .iter()
                    .map(|ns| NetSnapshot {
                        tracks: ns.tracks.clone(),
                        vias: ns.vias.clone(),
                        seeded_geometry: ns.seeded_geometry.clone(),
                        unrouted_connections: ns.unrouted_connections,
                    })
                    .collect();
                best = Some(BestSnapshot {
                    conflict_count,
                    unrouted_connections: total_unrouted,
                    total_wirelength_nm,
                    nets,
                    conflicts: conflicts.clone(),
                });
            } else {
                best_is_current = false;
            }

            let route_bytes = total_route_heap_bytes(&net_states, best.as_ref());
            self.sample_heap(route_bytes);
            if will_break_converged {
                break;
            }

            let progress_key = (conflict_count, total_unrouted);
            if progress_key < best_progress_key {
                best_progress_key = progress_key;
                stagnation_count = 0;
            } else {
                stagnation_count = stagnation_count.saturating_add(1);
            }

            if conflict_count == 0 {
                stagnation_count = STAGNATION_THRESHOLD;
            }

            // Stamp localized conflict bboxes into sparse 0.5 mm history map.
            let hist_inc = history_increment_nm(iter, stagnation_count >= STAGNATION_THRESHOLD);
            stamped_this_iter.clear();
            for c in &conflicts.conflicts {
                for li in c.lo_layer..=c.hi_layer {
                    self.history.stamp_conflict_bbox(
                        &mut self.dyn_idx,
                        li,
                        c.overlap_bbox,
                        hist_inc,
                        &mut stamped_this_iter,
                    );
                }
            }
            let route_bytes = total_route_heap_bytes(&net_states, best.as_ref());
            self.sample_heap(route_bytes);

            last_conflicts = conflicts;
        }

        // Synchronize live `net_states` and `dyn_idx` with `best` before post-opt when
        // the live state is not already the best observed snapshot.
        let (final_conflicts, final_unrouted) = if let Some(best_snap) = best {
            if best_is_current {
                // Live `net_states` and `dyn_idx` already match `best_snap`.
            } else {
                self.restore_best_snapshot(&mut net_states, best_snap.nets, &mut observer)?;
            }
            (best_snap.conflicts, best_snap.unrouted_connections)
        } else if best_is_current {
            (current_conflicts, current_unrouted)
        } else {
            let (tracks, all_vias) = self.assemble_solution(&net_states);
            return Ok(PathFinderOutcome {
                solution: RoutingSolution {
                    tracks,
                    vias: all_vias,
                    zones: Vec::new(),
                },
                iterations: iterations_run,
                final_conflicts: ConflictReport::default(),
                final_unrouted: 0,
                pathfinder_ms: pf_start.elapsed_ms(),
                post_opt_ms: 0.0,
            });
        };
        let pathfinder_ms = pf_start.elapsed_ms();

        // Run single-pass post-routing optimization once after PathFinder finishes, in
        // deterministic ascending `NetId` order (ADR-0015 / #178, #187).
        let post_opt_start = ElapsedTimer::start();
        self.run_post_optimization(&mut net_states, &final_conflicts, &mut observer)?;
        let post_route_bytes = total_route_heap_bytes(&net_states, None);
        self.sample_heap(post_route_bytes);

        // Assemble canonical `RoutingSolution`: normalize newly routed tracks, preserve
        // `locked_*` and untouched verbatim `seeded_geometry` unmodified, `zones: Vec::new()`.
        let (tracks, all_vias) = self.assemble_solution(&net_states);

        if wants_events(&observer) {
            let (mut final_tracks_by_net, mut final_vias_by_net) = subtract_locked_copper(
                &tracks,
                &all_vias,
                self.static_idx.locked_tracks(),
                self.static_idx.locked_vias(),
            );

            for ns in &net_states {
                let canon_tracks = final_tracks_by_net.remove(&ns.net).unwrap_or_default();
                let canon_vias = final_vias_by_net.remove(&ns.net).unwrap_or_default();
                if canon_tracks != ns.tracks || canon_vias != ns.vias {
                    emit_event(
                        &mut observer,
                        RouteEvent::NetRouted {
                            net: ns.net,
                            tracks: canon_tracks,
                            vias: canon_vias,
                        },
                    )?;
                }
            }
        }
        let post_opt_ms = post_opt_start.elapsed_ms();

        Ok(PathFinderOutcome {
            solution: RoutingSolution {
                tracks,
                vias: all_vias,
                zones: Vec::new(),
            },
            iterations: iterations_run,
            final_conflicts,
            final_unrouted,
            pathfinder_ms,
            post_opt_ms,
        })
    }

    pub(super) fn restore_best_snapshot(
        &mut self,
        net_states: &mut [NetRouteState],
        best_nets: Vec<NetSnapshot>,
        observer: &mut Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<(), RouteError> {
        for (ns, snap) in net_states.iter_mut().zip(best_nets) {
            check_cancelled(observer)?;
            let changed =
                wants_events(observer) && (&ns.tracks, &ns.vias) != (&snap.tracks, &snap.vias);
            self.rip_up_net(ns);
            self.restore_net(
                ns,
                snap.tracks,
                snap.vias,
                snap.seeded_geometry,
                snap.unrouted_connections,
            );
            if changed {
                emit_event(
                    observer,
                    RouteEvent::NetRouted {
                        net: ns.net,
                        tracks: ns.tracks.clone(),
                        vias: ns.vias.clone(),
                    },
                )?;
            }
        }
        Ok(())
    }

    fn assemble_solution(&self, net_states: &[NetRouteState]) -> (Vec<Track>, Vec<Via>) {
        let mut newly_routed_tracks = Vec::new();
        let mut verbatim_tracks = Vec::new();
        let mut all_vias = Vec::new();

        for ns in net_states {
            if let Some((st, sv)) = &ns.seeded_geometry {
                verbatim_tracks.extend_from_slice(st);
                all_vias.extend_from_slice(sv);
            } else {
                newly_routed_tracks.extend_from_slice(&ns.tracks);
                all_vias.extend_from_slice(&ns.vias);
            }
        }
        for it in self.static_idx.locked_tracks() {
            verbatim_tracks.push(it.track.clone());
        }
        for iv in self.static_idx.locked_vias() {
            all_vias.push(iv.via.clone());
        }

        let tracks = canonicalize_solution_with_verbatim(
            &mut newly_routed_tracks,
            &verbatim_tracks,
            &mut all_vias,
        );
        (tracks, all_vias)
    }

    pub(super) fn run_post_optimization(
        &mut self,
        net_states: &mut [NetRouteState],
        final_conflicts: &ConflictReport,
        observer: &mut Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<(), RouteError> {
        check_cancelled(observer)?;
        if wants_events(observer) {
            emit_event(
                observer,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::PostOpt,
                },
            )?;
        }

        // Strictly skip untouched verbatim `seeded_geometry` and nets with residual conflicts.
        let mut eligible_order: Vec<usize> = (0..net_states.len())
            .filter(|&ni| {
                net_states[ni].seeded_geometry.is_none()
                    && !final_conflicts
                        .conflicting_nets
                        .contains(&net_states[ni].net)
            })
            .collect();
        eligible_order.sort_unstable_by_key(|&ni| net_states[ni].net);

        // Phase A: Stage 1 (local cleanup) + Stage 2 (via minimization + re-cleanup) across all
        // eligible nets in ascending `NetId` order.
        for &ni in &eligible_order {
            check_cancelled(observer)?;
            self.run_post_opt_net_step(&mut net_states[ni], observer, PostOptStep::CleanupAndVias)?;
        }

        // Phase B: `TRACE_SPREAD_GLOBAL_PASSES` (2) global passes of Stage 3 trace spreading
        // across all eligible nets in ascending `NetId` order.
        if self.config.enable_trace_spreading {
            for _pass in 0..TRACE_SPREAD_GLOBAL_PASSES {
                for &ni in &eligible_order {
                    check_cancelled(observer)?;
                    self.run_post_opt_net_step(
                        &mut net_states[ni],
                        observer,
                        PostOptStep::SpreadPass,
                    )?;
                }
            }
        }
        Ok(())
    }

    fn run_post_opt_net_step(
        &mut self,
        ns: &mut NetRouteState,
        observer: &mut Option<&mut (dyn RouteObserver + '_)>,
        step: PostOptStep,
    ) -> Result<(), RouteError> {
        let opt_cfg = PostOptConfig {
            enable_via_minimization: self.config.enable_via_minimization,
            #[cfg(test)]
            enable_trace_spreading: self.config.enable_trace_spreading,
            via_cost_nm: self.config.via_cost.0.max(0) as u64,
            bend_cost_nm: self.config.bend_cost.0.max(0) as u64,
            layer_bias_factor: self.config.layer_bias_factor.max(0.0),
            power_layer_surcharge_factor: self.config.power_layer_track_surcharge.max(0.0),
            steiner_pitch_nm: self.config.steiner_pitch.0.max(100_000),
            local_steiner_pitch_nm: self.config.local_steiner_pitch.0.max(50_000),
            routable_layers: &self.routable_layers,
            power_layer_mask: &self.power_layer_mask,
        };
        let net_trunks: Vec<(u8, &[IndexedFilledPolygon<'_>])> = self
            .plane_trunks
            .iter()
            .zip(self.trunk_accels.iter())
            .filter(|(pt, _)| pt.trunk.net == ns.net)
            .map(|(_, accel)| (accel.layer_idx, accel.polys.as_slice()))
            .collect();

        let before = if wants_events(observer) {
            Some((ns.tracks.clone(), ns.vias.clone()))
        } else {
            None
        };

        let mut ctx = PostOptContext {
            static_idx: &self.static_idx,
            pour_penalties: &self.pour_penalties,
            rails: &self.rails,
            dyn_idx: &mut self.dyn_idx,
            scratch: &mut self.scratch,
            cfg: &opt_cfg,
            counters: &mut self.counters,
            dyn_candidates: &mut self.dyn_candidates,
            dyn_dist_calls: &mut self.dyn_dist_calls,
            observer: observer.as_deref(),
        };
        let mut bundle = NetRouteBundle {
            net: ns.net,
            tracks: &mut ns.tracks,
            track_ids: &mut ns.track_ids,
            vias: &mut ns.vias,
            via_ids: &mut ns.via_ids,
            trunks: &net_trunks,
        };
        let _ = match step {
            PostOptStep::CleanupAndVias => optimize_net_cleanup_and_vias(&mut ctx, &mut bundle)?,
            PostOptStep::SpreadPass => optimize_net_spread_pass(&mut ctx, &mut bundle)?,
        };

        if let Some((before_tracks, before_vias)) = before
            && (ns.tracks != before_tracks || ns.vias != before_vias)
        {
            if ns.tracks.is_empty() && ns.vias.is_empty() {
                emit_event(observer, RouteEvent::NetRippedUp { net: ns.net })?;
            } else {
                emit_event(
                    observer,
                    RouteEvent::NetRouted {
                        net: ns.net,
                        tracks: ns.tracks.clone(),
                        vias: ns.vias.clone(),
                    },
                )?;
            }
        }
        Ok(())
    }

    pub(super) fn warm_start_net(
        &mut self,
        state: &mut NetRouteState,
        tracks: Vec<Track>,
        vias: Vec<Via>,
    ) -> Result<(), RouteError> {
        for tr in &tracks {
            let li = resolve_layer_index(self.board, tr.layer)?;
            let tid = self
                .dyn_idx
                .insert_track(tr.segment(), tr.width, li, tr.net);
            state.track_ids.push(tid);
        }
        for v in &vias {
            let (lo, hi) = resolve_via_span_indices(self.board, v)?;
            let vid = self
                .dyn_idx
                .insert_via(v.position, v.diameter, v.drill, lo, hi, v.net);
            state.via_ids.push(vid);
        }
        state.seeded_geometry = Some((tracks.clone(), vias.clone()));
        state.tracks = tracks;
        state.vias = vias;
        state.unrouted_connections = 0;
        state.had_route = true;
        Ok(())
    }

    pub(super) fn rip_up_net(&mut self, state: &mut NetRouteState) {
        for tid in state.track_ids.drain(..) {
            self.dyn_idx.remove_track(tid);
        }
        for vid in state.via_ids.drain(..) {
            self.dyn_idx.remove_via(vid);
        }
        state.seeded_geometry = None;
        state.tracks.clear();
        state.vias.clear();
        state.unrouted_connections = 0;
    }

    pub(super) fn restore_net(
        &mut self,
        state: &mut NetRouteState,
        tracks: Vec<Track>,
        vias: Vec<Via>,
        seeded_geometry: Option<(Vec<Track>, Vec<Via>)>,
        unrouted_connections: usize,
    ) {
        for tr in &tracks {
            if let Ok(li) = resolve_layer_index(self.board, tr.layer) {
                let tid = self
                    .dyn_idx
                    .insert_track(tr.segment(), tr.width, li, tr.net);
                state.track_ids.push(tid);
            }
        }
        let last_layer = (self.board.layers.len().saturating_sub(1)) as u8;
        for v in &vias {
            let lo = resolve_layer_index(self.board, v.start_layer).unwrap_or(0);
            let hi = resolve_layer_index(self.board, v.end_layer).unwrap_or(last_layer);
            let vid = self
                .dyn_idx
                .insert_via(v.position, v.diameter, v.drill, lo, hi, v.net);
            state.via_ids.push(vid);
        }
        state.seeded_geometry = seeded_geometry;
        state.tracks = tracks;
        state.vias = vias;
        state.unrouted_connections = unrouted_connections;
        state.had_route = !state.tracks.is_empty() || !state.vias.is_empty();
    }
}

#[inline]
pub(super) const fn stagnation_neighbor_radius_nm(stagnation_count: u32) -> i64 {
    if stagnation_count >= STAGNATION_THRESHOLD * 2 {
        STAGNATION_NEIGHBOR_RADIUS_NM * 2
    } else {
        STAGNATION_NEIGHBOR_RADIUS_NM
    }
}

pub(super) fn rotate_ripup_order(ordered: &mut [usize], rotation_step: usize) {
    if !ordered.is_empty() {
        let rot = rotation_step % ordered.len();
        ordered.rotate_left(rot);
    }
}

#[inline]
pub(super) const fn should_restore_backup(
    backup_had_route: bool,
    new_unrouted: usize,
    backup_unrouted: usize,
) -> bool {
    backup_had_route && new_unrouted > backup_unrouted
}

#[inline]
pub(super) fn is_better_snapshot(
    cand: (usize, usize, u128),
    best: Option<(usize, usize, u128)>,
) -> bool {
    best.is_none_or(|b| cand < b)
}

pub(super) fn total_route_heap_bytes(
    net_states: &[NetRouteState],
    best: Option<&BestSnapshot>,
) -> usize {
    let net_bytes: usize = net_states.iter().map(NetRouteState::heap_bytes).sum();
    net_bytes + best.map_or(0, BestSnapshot::heap_bytes)
}

/// Adaptive per-connection A\* pop cap scaling from `25_000` (iters 1–3) up to `200_000`
/// (late or stagnant iterations), clamped to `max_cap` (ADR-0015 / #176).
pub(super) fn adaptive_pop_cap(iteration: u32, stagnating: bool, max_cap: u64) -> u64 {
    let target = if stagnating || iteration > 12 {
        200_000
    } else if iteration > 6 {
        100_000
    } else if iteration > 3 {
        50_000
    } else {
        25_000
    };
    target.min(max_cap).max(1)
}

pub(super) const fn route_storage_bytes(track_cap: usize, via_cap: usize) -> usize {
    track_cap * size_of::<Track>() + via_cap * size_of::<Via>()
}
