//! Neighbor-expansion phases and walkaround / Steiner / trunk predicates for Hybrid C2 A\*.

use pcb_core::{Board, LayerSet, NetId, Nm, Point, Rect, Segment};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::inflation::{
    DIRS8, OctEnvelope, OffsetSide, is_polygon_convex, octilinear_distance_nm, octilinear_doglegs,
    polygon_walkaround_vertices,
};
use crate::narrowphase::{StaticBlocker, check_segment_static_counted, check_via_static_counted};
use crate::rails::emit_corridor_rail_hops;
use crate::spatial::StaticIndex;
use pcb_core::is_octilinear;

use super::search::{AstarSearch, can_improve};
use super::{
    AstarParams, DynamicCostHook, DynamicEval, HeapItem, SearchNode, TrunkTarget,
    octilinear_dist_to_rect_nm,
};

/// Distance threshold (`3.0 mm`) below which Steiner steps tighten to `local_steiner_pitch`.
pub(super) const LOCAL_STEP_THRESHOLD_NM: f64 = 3_000_000.0;

/// Maximum walkaround corners queued per A\* pop from `LockedTrack` / `LockedVia` blockers
/// (prevents O(locked_tracks) walkaround blowup in dense Tier 2/3 seeded recovery without
/// restricting pad/keepout/cutout walkaround).
const MAX_LOCKED_WALKAROUND_POINTS_PER_POP: usize = 32;

impl<H: DynamicCostHook> AstarSearch<'_, H> {
    /// Phase 1: Direct goal-directed 1- or 2-segment octilinear doglegs to targets,
    /// with complete 2-segment verification and pre-query `best_g` pruning.
    ///
    /// Skips long-range (`> 12 mm`) doglegs after pop 1 so huge diagonal AABBs do not
    /// scan the entire `CoarseBinGrid` on every pop; Steiner steps close the gap first.
    pub(super) fn expand_direct_doglegs(
        &mut self,
        cur_node_idx: u32,
        cur: SearchNode,
        local_pops: u64,
    ) {
        let targets = self.query.targets;
        let routable_layers = self.query.routable_layers;
        let static_idx = self.query.static_idx;
        let active_w = self.query.active_w;
        let net = self.query.net;

        for t in targets {
            let tp = t.pos;
            if skip_direct_dogleg(local_pops, cur.pos, tp) {
                continue;
            }
            if is_octilinear(cur.pos, tp) {
                if tp != cur.pos {
                    self.scratch
                        .candidates
                        .push((tp, cur.layer_idx, dir_of(cur.pos, tp)));
                }
            } else {
                for mid_opt in octilinear_doglegs(cur.pos, tp) {
                    let Some(mid) = mid_opt else { continue };
                    let target_on_non_routable = !routable_layers.contains(&t.layer_idx);
                    if t.layer_idx == cur.layer_idx || target_on_non_routable {
                        let d1 = dir_of(cur.pos, mid);
                        let d2 = dir_of(mid, tp);
                        let cost1 =
                            self.segment_base_cost(cur.pos, mid, cur.layer_idx, cur.dir, d1);
                        let cost2 = self.segment_base_cost(mid, tp, cur.layer_idx, d1, d2);
                        let g_lb = cur.g.saturating_add(cost1).saturating_add(cost2);
                        let tkey = (tp.x.0, tp.y.0, cur.layer_idx);
                        if !can_improve(&self.scratch.best_g, tkey, g_lb) {
                            continue;
                        }

                        let s1 = Segment::new(cur.pos, mid);
                        match check_segment_static_counted(
                            static_idx,
                            s1,
                            active_w,
                            cur.layer_idx,
                            net,
                            &mut self.counters.narrowphase,
                        ) {
                            Ok(()) => {
                                let dyn1 = self.dynamic_hook.eval_segment(
                                    s1,
                                    active_w,
                                    cur.layer_idx,
                                    net,
                                );
                                let extra1 = match dyn1 {
                                    DynamicEval::Allow { extra_cost_nm } => extra_cost_nm,
                                    DynamicEval::Block(env_opt) => {
                                        if let Some(env) = env_opt {
                                            push_envelope_walkaround(
                                                &env,
                                                cur.layer_idx,
                                                &mut self.scratch.seen_walkaround,
                                                &mut self.scratch.walkaround_points,
                                            );
                                        }
                                        continue;
                                    }
                                };
                                let ng1 = cur.g.saturating_add(cost1).saturating_add(extra1);
                                if !can_improve(
                                    &self.scratch.best_g,
                                    tkey,
                                    ng1.saturating_add(cost2),
                                ) {
                                    continue;
                                }

                                let s2 = Segment::new(mid, tp);
                                match check_segment_static_counted(
                                    static_idx,
                                    s2,
                                    active_w,
                                    cur.layer_idx,
                                    net,
                                    &mut self.counters.narrowphase,
                                ) {
                                    Ok(()) => {
                                        let dyn2 = self.dynamic_hook.eval_segment(
                                            s2,
                                            active_w,
                                            cur.layer_idx,
                                            net,
                                        );
                                        let extra2 = match dyn2 {
                                            DynamicEval::Allow { extra_cost_nm } => extra_cost_nm,
                                            DynamicEval::Block(env_opt) => {
                                                if let Some(env) = env_opt {
                                                    push_envelope_walkaround(
                                                        &env,
                                                        cur.layer_idx,
                                                        &mut self.scratch.seen_walkaround,
                                                        &mut self.scratch.walkaround_points,
                                                    );
                                                }
                                                continue;
                                            }
                                        };
                                        let ng2 = ng1.saturating_add(cost2).saturating_add(extra2);
                                        if can_improve(&self.scratch.best_g, tkey, ng2) {
                                            self.scratch.best_g.insert(tkey, ng2);
                                            let mid_idx = self.scratch.nodes.len() as u32;
                                            self.scratch.nodes.push(SearchNode {
                                                pos: mid,
                                                layer_idx: cur.layer_idx,
                                                parent: cur_node_idx,
                                                g: ng1,
                                                dir: d1,
                                            });
                                            let tp_idx = self.scratch.nodes.len() as u32;
                                            self.scratch.nodes.push(SearchNode {
                                                pos: tp,
                                                layer_idx: cur.layer_idx,
                                                parent: mid_idx,
                                                g: ng2,
                                                dir: d2,
                                            });
                                            let f = ng2
                                                .saturating_add(self.heuristic(tp, cur.layer_idx));
                                            self.scratch.push_open(
                                                HeapItem {
                                                    f,
                                                    g: ng2,
                                                    node_idx: tp_idx,
                                                },
                                                self.counters,
                                            );
                                        }
                                    }
                                    Err(blk) => {
                                        push_static_blocker_walkaround(
                                            static_idx,
                                            blk,
                                            active_w,
                                            net,
                                            cur.layer_idx,
                                            &mut self.scratch.seen_walkaround,
                                            &mut self.scratch.walkaround_points,
                                        );
                                    }
                                }
                            }
                            Err(blk) => {
                                push_static_blocker_walkaround(
                                    static_idx,
                                    blk,
                                    active_w,
                                    net,
                                    cur.layer_idx,
                                    &mut self.scratch.seen_walkaround,
                                    &mut self.scratch.walkaround_points,
                                );
                            }
                        }
                    } else {
                        // Cross-layer alignment: only emit `mid` from root/via/lattice nodes
                        // (preventing exponential off-lattice `mid -> mid'` chaining when there
                        // are many multi-target endpoints) and only when a via at `mid` and
                        // `mid -> tp` on `t.layer_idx` are both statically legal.
                        let d1 = dir_of(cur.pos, mid);
                        let cost1 =
                            self.segment_base_cost(cur.pos, mid, cur.layer_idx, cur.dir, d1);
                        let mkey = (mid.x.0, mid.y.0, cur.layer_idx);
                        let has_tht_transition_at_mid = tht_covers_layer_pair(
                            self.board,
                            &self.tht_layers,
                            mid,
                            cur.layer_idx,
                            t.layer_idx,
                        );
                        let allow_mid = allow_cross_layer_dogleg_mid(
                            targets.len(),
                            local_pops,
                            cur.dir,
                            cur.pos,
                            self.query.params.local_steiner_pitch_nm,
                            has_tht_transition_at_mid
                                || check_via_static_counted(
                                    static_idx,
                                    mid,
                                    self.via_diam,
                                    self.via_drill,
                                    0,
                                    self.last_layer,
                                    net,
                                    &mut self.counters.narrowphase,
                                )
                                .is_ok(),
                        );
                        if allow_mid
                            && can_improve(&self.scratch.best_g, mkey, cur.g.saturating_add(cost1))
                            && check_segment_static_counted(
                                static_idx,
                                Segment::new(mid, tp),
                                active_w,
                                t.layer_idx,
                                net,
                                &mut self.counters.narrowphase,
                            )
                            .is_ok()
                        {
                            self.scratch.candidates.push((mid, cur.layer_idx, d1));
                        }
                    }
                }
            }
        }
    }

    /// Phase 2: Lattice-aligned coarse/local open-space Steiner steps in 8 directions.
    pub(super) fn expand_steiner_steps(&mut self, cur: SearchNode) -> i64 {
        let local_step =
            steiner_step_for_dist(self.min_dist_to_targets(cur.pos), self.query.params);
        emit_steiner_candidates(
            cur.pos,
            cur.layer_idx,
            local_step,
            &mut self.scratch.candidates,
        );
        local_step
    }

    /// Phase 3: Sparse obstacle-derived corridor escape rails (keepouts, cutouts, board margins).
    ///
    /// Only hops to corridor rails from lattice-aligned or root nodes to avoid a Cartesian
    /// product between off-grid walkaround corners and corridor rails.
    pub(super) fn expand_escape_rails(
        &mut self,
        cur: SearchNode,
        local_pops: u64,
        local_step: i64,
    ) {
        if local_pops == 1
            || (cur.pos.x.0.rem_euclid(local_step) == 0 && cur.pos.y.0.rem_euclid(local_step) == 0)
        {
            let layer_rails = self.query.rails.layer(cur.layer_idx);
            emit_corridor_rail_hops(
                layer_rails,
                cur.pos,
                local_step.saturating_mul(2),
                |p, d| {
                    self.scratch.candidates.push((p, cur.layer_idx, d));
                },
            );
        }
    }

    /// Evaluate all planar candidates collected by Phases 1–3 with pre-query `best_g` pruning.
    pub(super) fn evaluate_planar_candidates(&mut self, cur_node_idx: u32, cur: SearchNode) {
        let static_idx = self.query.static_idx;
        let active_w = self.query.active_w;
        let net = self.query.net;

        let num_cands = self.scratch.candidates.len();
        for ci in 0..num_cands {
            let (cand_p, cand_layer, cand_dir) = self.scratch.candidates[ci];
            let base_cost = self.segment_base_cost(cur.pos, cand_p, cand_layer, cur.dir, cand_dir);
            let g_lb = cur.g.saturating_add(base_cost);
            let nkey = (cand_p.x.0, cand_p.y.0, cand_layer);
            if !can_improve(&self.scratch.best_g, nkey, g_lb) {
                continue;
            }

            let seg = Segment::new(cur.pos, cand_p);
            match check_segment_static_counted(
                static_idx,
                seg,
                active_w,
                cand_layer,
                net,
                &mut self.counters.narrowphase,
            ) {
                Ok(()) => match self
                    .dynamic_hook
                    .eval_segment(seg, active_w, cand_layer, net)
                {
                    DynamicEval::Allow { extra_cost_nm } => {
                        let ng = g_lb.saturating_add(extra_cost_nm);
                        if can_improve(&self.scratch.best_g, nkey, ng) {
                            self.scratch.best_g.insert(nkey, ng);
                            let nidx = self.scratch.nodes.len() as u32;
                            self.scratch.nodes.push(SearchNode {
                                pos: cand_p,
                                layer_idx: cand_layer,
                                parent: cur_node_idx,
                                g: ng,
                                dir: cand_dir,
                            });
                            let f = ng.saturating_add(self.heuristic(cand_p, cand_layer));
                            self.scratch.push_open(
                                HeapItem {
                                    f,
                                    g: ng,
                                    node_idx: nidx,
                                },
                                self.counters,
                            );
                        }
                    }
                    DynamicEval::Block(env_opt) => {
                        if let Some(env) = env_opt {
                            push_envelope_walkaround(
                                &env,
                                cand_layer,
                                &mut self.scratch.seen_walkaround,
                                &mut self.scratch.walkaround_points,
                            );
                        }
                    }
                },
                Err(blk) => {
                    push_static_blocker_walkaround(
                        static_idx,
                        blk,
                        active_w,
                        net,
                        cand_layer,
                        &mut self.scratch.seen_walkaround,
                        &mut self.scratch.walkaround_points,
                    );
                }
            }
        }
    }

    /// Phase 4: Dynamic clearance-hugging walkaround corners (deterministically sorted by `(x, y)`).
    pub(super) fn expand_walkaround_corners(&mut self, cur_node_idx: u32, cur: SearchNode) {
        if self.scratch.walkaround_points.is_empty() {
            return;
        }
        let static_idx = self.query.static_idx;
        let active_w = self.query.active_w;
        let net = self.query.net;

        self.scratch
            .walkaround_points
            .sort_unstable_by_key(|&(p, l)| (p.x.0, p.y.0, l));
        let num_wp = self.scratch.walkaround_points.len();
        for wi in 0..num_wp {
            let (wp, wl) = self.scratch.walkaround_points[wi];
            if wp == cur.pos {
                continue;
            }
            let wkey = (wp.x.0, wp.y.0, wl);
            if is_octilinear(cur.pos, wp) {
                let d = dir_of(cur.pos, wp);
                let base_cost = self.segment_base_cost(cur.pos, wp, wl, cur.dir, d);
                let g_lb = cur.g.saturating_add(base_cost);
                if !can_improve(&self.scratch.best_g, wkey, g_lb) {
                    continue;
                }
                let seg = Segment::new(cur.pos, wp);
                if check_segment_static_counted(
                    static_idx,
                    seg,
                    active_w,
                    wl,
                    net,
                    &mut self.counters.narrowphase,
                )
                .is_ok()
                    && let DynamicEval::Allow { extra_cost_nm } =
                        self.dynamic_hook.eval_segment(seg, active_w, wl, net)
                {
                    let ng = g_lb.saturating_add(extra_cost_nm);
                    if can_improve(&self.scratch.best_g, wkey, ng) {
                        self.scratch.best_g.insert(wkey, ng);
                        let nidx = self.scratch.nodes.len() as u32;
                        self.scratch.nodes.push(SearchNode {
                            pos: wp,
                            layer_idx: wl,
                            parent: cur_node_idx,
                            g: ng,
                            dir: d,
                        });
                        let f = ng.saturating_add(self.heuristic(wp, wl));
                        self.scratch.push_open(
                            HeapItem {
                                f,
                                g: ng,
                                node_idx: nidx,
                            },
                            self.counters,
                        );
                    }
                }
            } else {
                for mid_opt in octilinear_doglegs(cur.pos, wp) {
                    let Some(mid) = mid_opt else { continue };
                    let d1 = dir_of(cur.pos, mid);
                    let d2 = dir_of(mid, wp);
                    let cost1 = self.segment_base_cost(cur.pos, mid, wl, cur.dir, d1);
                    let cost2 = self.segment_base_cost(mid, wp, wl, d1, d2);
                    let g_lb = cur.g.saturating_add(cost1).saturating_add(cost2);
                    if !can_improve(&self.scratch.best_g, wkey, g_lb) {
                        continue;
                    }
                    let s1 = Segment::new(cur.pos, mid);
                    let s2 = Segment::new(mid, wp);
                    if check_segment_static_counted(
                        static_idx,
                        s1,
                        active_w,
                        wl,
                        net,
                        &mut self.counters.narrowphase,
                    )
                    .is_err()
                        || check_segment_static_counted(
                            static_idx,
                            s2,
                            active_w,
                            wl,
                            net,
                            &mut self.counters.narrowphase,
                        )
                        .is_err()
                    {
                        continue;
                    }
                    let DynamicEval::Allow {
                        extra_cost_nm: extra1,
                    } = self.dynamic_hook.eval_segment(s1, active_w, wl, net)
                    else {
                        continue;
                    };
                    let DynamicEval::Allow {
                        extra_cost_nm: extra2,
                    } = self.dynamic_hook.eval_segment(s2, active_w, wl, net)
                    else {
                        continue;
                    };
                    let ng1 = cur.g.saturating_add(cost1).saturating_add(extra1);
                    let ng2 = ng1.saturating_add(cost2).saturating_add(extra2);
                    if can_improve(&self.scratch.best_g, wkey, ng2) {
                        self.scratch.best_g.insert(wkey, ng2);
                        let mid_idx = self.scratch.nodes.len() as u32;
                        self.scratch.nodes.push(SearchNode {
                            pos: mid,
                            layer_idx: wl,
                            parent: cur_node_idx,
                            g: ng1,
                            dir: d1,
                        });
                        let wp_idx = self.scratch.nodes.len() as u32;
                        self.scratch.nodes.push(SearchNode {
                            pos: wp,
                            layer_idx: wl,
                            parent: mid_idx,
                            g: ng2,
                            dir: d2,
                        });
                        let f = ng2.saturating_add(self.heuristic(wp, wl));
                        self.scratch.push_open(
                            HeapItem {
                                f,
                                g: ng2,
                                node_idx: wp_idx,
                            },
                            self.counters,
                        );
                    }
                }
            }
        }
    }

    /// Phase 5: Layer transitions (free same-net THT pad transition or legal Through-Via),
    /// including cross-layer drop-via transitions into any matching `TrunkTarget`.
    pub(super) fn expand_layer_transitions(&mut self, cur_node_idx: u32, cur: SearchNode) {
        let routable_layers = self.query.routable_layers;
        let trunk_targets = self.trunk_targets;
        let static_idx = self.query.static_idx;
        let active_w = self.query.active_w;
        let net = self.query.net;

        let has_cross_layer_trunk = trunk_targets.iter().any(|tr| {
            is_cross_layer_non_routable_trunk(tr, cur.layer_idx, cur.pos, routable_layers)
        });
        if !(self.multi_layer || has_cross_layer_trunk) {
            return;
        }

        let cur_layer_id = self.board.layers[cur.layer_idx as usize].id;
        if let Some(pad_layers) = self.tht_layers.get(&(cur.pos.x.0, cur.pos.y.0))
            && pad_layers.contains(cur_layer_id)
        {
            for &other_l in routable_layers {
                if other_l == cur.layer_idx
                    || !pad_layers.contains(self.board.layers[other_l as usize].id)
                {
                    continue;
                }
                let nkey = (cur.pos.x.0, cur.pos.y.0, other_l);
                if can_improve(&self.scratch.best_g, nkey, cur.g) {
                    self.scratch.best_g.insert(nkey, cur.g);
                    let nidx = self.scratch.nodes.len() as u32;
                    self.scratch.nodes.push(SearchNode {
                        pos: cur.pos,
                        layer_idx: other_l,
                        parent: cur_node_idx,
                        g: cur.g,
                        dir: 8,
                    });
                    let f = cur.g.saturating_add(self.heuristic(cur.pos, other_l));
                    self.scratch.push_open(
                        HeapItem {
                            f,
                            g: cur.g,
                            node_idx: nidx,
                        },
                        self.counters,
                    );
                }
            }
            if has_cross_layer_trunk {
                for tr in trunk_targets {
                    if !is_cross_layer_non_routable_trunk(
                        tr,
                        cur.layer_idx,
                        cur.pos,
                        routable_layers,
                    ) {
                        continue;
                    }
                    let nkey = (cur.pos.x.0, cur.pos.y.0, tr.layer_idx);
                    if can_improve(&self.scratch.best_g, nkey, cur.g) {
                        self.scratch.best_g.insert(nkey, cur.g);
                        let nidx = self.scratch.nodes.len() as u32;
                        self.scratch.nodes.push(SearchNode {
                            pos: cur.pos,
                            layer_idx: tr.layer_idx,
                            parent: cur_node_idx,
                            g: cur.g,
                            dir: 8,
                        });
                        self.scratch.push_open(
                            HeapItem {
                                f: cur.g,
                                g: cur.g,
                                node_idx: nidx,
                            },
                            self.counters,
                        );
                    }
                }
            }
        } else {
            // Check if any layer transition could improve best_g before running via narrowphase.
            let min_ng = cur.g.saturating_add(self.query.params.via_cost_nm);
            let any_routable_beneficial = routable_layers.iter().any(|&other_l| {
                other_l != cur.layer_idx
                    && can_improve(
                        &self.scratch.best_g,
                        (cur.pos.x.0, cur.pos.y.0, other_l),
                        min_ng,
                    )
            });
            let any_trunk_beneficial = trunk_targets.iter().any(|tr| {
                is_cross_layer_non_routable_trunk(tr, cur.layer_idx, cur.pos, routable_layers)
                    && can_improve(
                        &self.scratch.best_g,
                        (cur.pos.x.0, cur.pos.y.0, tr.layer_idx),
                        min_ng,
                    )
            });
            if any_routable_beneficial || any_trunk_beneficial {
                match check_via_static_counted(
                    static_idx,
                    cur.pos,
                    self.via_diam,
                    self.via_drill,
                    0,
                    self.last_layer,
                    net,
                    &mut self.counters.narrowphase,
                ) {
                    Ok(()) => {
                        if let DynamicEval::Allow { extra_cost_nm } = self.dynamic_hook.eval_via(
                            cur.pos,
                            self.via_diam,
                            self.via_drill,
                            0,
                            self.last_layer,
                            net,
                        ) {
                            let ng = min_ng.saturating_add(extra_cost_nm);
                            for &other_l in routable_layers {
                                if other_l == cur.layer_idx {
                                    continue;
                                }
                                let nkey = (cur.pos.x.0, cur.pos.y.0, other_l);
                                if can_improve(&self.scratch.best_g, nkey, ng) {
                                    self.scratch.best_g.insert(nkey, ng);
                                    let nidx = self.scratch.nodes.len() as u32;
                                    self.scratch.nodes.push(SearchNode {
                                        pos: cur.pos,
                                        layer_idx: other_l,
                                        parent: cur_node_idx,
                                        g: ng,
                                        dir: 8,
                                    });
                                    let f = ng.saturating_add(self.heuristic(cur.pos, other_l));
                                    self.scratch.push_open(
                                        HeapItem {
                                            f,
                                            g: ng,
                                            node_idx: nidx,
                                        },
                                        self.counters,
                                    );
                                }
                            }
                            if any_trunk_beneficial {
                                for tr in trunk_targets {
                                    if !is_cross_layer_non_routable_trunk(
                                        tr,
                                        cur.layer_idx,
                                        cur.pos,
                                        routable_layers,
                                    ) {
                                        continue;
                                    }
                                    let nkey = (cur.pos.x.0, cur.pos.y.0, tr.layer_idx);
                                    if can_improve(&self.scratch.best_g, nkey, ng) {
                                        self.scratch.best_g.insert(nkey, ng);
                                        let nidx = self.scratch.nodes.len() as u32;
                                        self.scratch.nodes.push(SearchNode {
                                            pos: cur.pos,
                                            layer_idx: tr.layer_idx,
                                            parent: cur_node_idx,
                                            g: ng,
                                            dir: 8,
                                        });
                                        self.scratch.push_open(
                                            HeapItem {
                                                f: ng,
                                                g: ng,
                                                node_idx: nidx,
                                            },
                                            self.counters,
                                        );
                                    }
                                }
                            }
                        }
                    }
                    Err(StaticBlocker::ViaInPad(pi)) => {
                        // If via-in-pad blocked a needed layer drop right at the pad center,
                        // offer the 8 strictly octilinear ray exits onto the SMD pad's
                        // via-clearance envelope (e.g. diagonal BGA dog-bone interstitial via
                        // sites). Guard on `cur.pos == pad.position` so boundary points never
                        // re-trigger infinite ray bounces around the same pad envelope.
                        let pad = &self.board.pads[pi];
                        if !allow_via_in_pad_escape(cur.pos, pad.copper_center()) {
                            return;
                        }
                        let via_r_ceil = self.via_diam.half_ceil().0.max(0);
                        let env = OctEnvelope::from_pad(pad, Nm(via_r_ceil));
                        let mut via_escape_points = via_in_pad_escape_points(cur.pos, &env);
                        via_escape_points.sort_unstable_by_key(|p| (p.x.0, p.y.0));
                        for vp in via_escape_points {
                            if vp == cur.pos {
                                continue;
                            }
                            let d = dir_of(cur.pos, vp);
                            let base_cost =
                                self.segment_base_cost(cur.pos, vp, cur.layer_idx, cur.dir, d);
                            let g_lb = cur.g.saturating_add(base_cost);
                            let vkey = (vp.x.0, vp.y.0, cur.layer_idx);
                            if !can_improve(&self.scratch.best_g, vkey, g_lb) {
                                continue;
                            }
                            let seg = Segment::new(cur.pos, vp);
                            if check_segment_static_counted(
                                static_idx,
                                seg,
                                active_w,
                                cur.layer_idx,
                                net,
                                &mut self.counters.narrowphase,
                            )
                            .is_ok()
                                && let DynamicEval::Allow { extra_cost_nm } = self
                                    .dynamic_hook
                                    .eval_segment(seg, active_w, cur.layer_idx, net)
                            {
                                let ng = g_lb.saturating_add(extra_cost_nm);
                                if can_improve(&self.scratch.best_g, vkey, ng) {
                                    self.scratch.best_g.insert(vkey, ng);
                                    let nidx = self.scratch.nodes.len() as u32;
                                    self.scratch.nodes.push(SearchNode {
                                        pos: vp,
                                        layer_idx: cur.layer_idx,
                                        parent: cur_node_idx,
                                        g: ng,
                                        dir: d,
                                    });
                                    let f = ng.saturating_add(self.heuristic(vp, cur.layer_idx));
                                    self.scratch.push_open(
                                        HeapItem {
                                            f,
                                            g: ng,
                                            node_idx: nidx,
                                        },
                                        self.counters,
                                    );
                                }
                            }
                        }
                    }
                    Err(_) => {}
                }
            }
        }
    }
}

#[inline]
pub(super) fn tht_covers_layer_pair(
    board: &Board,
    tht_layers: &FxHashMap<(i64, i64), LayerSet>,
    pos: Point,
    from_layer: u8,
    to_layer: u8,
) -> bool {
    let from_id = board.layers[from_layer as usize].id;
    let to_id = board.layers[to_layer as usize].id;
    tht_layers
        .get(&(pos.x.0, pos.y.0))
        .is_some_and(|ls| ls.contains(from_id) && ls.contains(to_id))
}

#[inline]
pub(super) fn skip_direct_dogleg(local_pops: u64, cur: Point, target: Point) -> bool {
    const DIRECT_DOGLEG_MAX_DIST_NM: f64 = 12_000_000.0;
    local_pops > 1 && octilinear_distance_nm(cur, target) > DIRECT_DOGLEG_MAX_DIST_NM
}

#[inline]
pub(super) fn allow_via_in_pad_escape(cur_pos: Point, pad_pos: Point) -> bool {
    cur_pos == pad_pos
}

#[inline]
pub(super) fn trunk_bbox_dist_if_applicable(
    p: Point,
    bbox: Rect,
    has_explicit_targets: bool,
) -> Option<f64> {
    let d = octilinear_dist_to_rect_nm(p, bbox);
    if !has_explicit_targets || d > 0.0 {
        Some(d)
    } else {
        None
    }
}

#[inline]
pub(super) const fn trunk_heuristic_layer_penalty(
    trunk_layer: u8,
    cur_layer: u8,
    allow_same_layer_entry: bool,
    on_tht: bool,
    via_cost_nm: u64,
) -> u64 {
    if (trunk_layer == cur_layer && allow_same_layer_entry) || on_tht {
        0
    } else {
        via_cost_nm
    }
}

#[inline]
pub(super) fn is_cross_layer_non_routable_trunk(
    tr: &TrunkTarget<'_>,
    cur_layer: u8,
    cur_pos: Point,
    routable_layers: &[u8],
) -> bool {
    tr.layer_idx != cur_layer
        && !routable_layers.contains(&tr.layer_idx)
        && tr.contains_point(cur_pos)
}

#[inline]
pub(super) fn allow_cross_layer_dogleg_mid(
    targets_len: usize,
    local_pops: u64,
    cur_dir: u8,
    cur_pos: Point,
    local_pitch: i64,
    mid_can_transition: bool,
) -> bool {
    targets_len <= 4
        || ((local_pops == 1
            || cur_dir == 8
            || (cur_pos.x.0.rem_euclid(local_pitch) == 0
                && cur_pos.y.0.rem_euclid(local_pitch) == 0))
            && mid_can_transition)
}

#[inline]
pub(super) fn steiner_step_for_dist(dist_to_dst: f64, params: &AstarParams) -> i64 {
    if dist_to_dst < LOCAL_STEP_THRESHOLD_NM {
        params.local_steiner_pitch_nm
    } else {
        params.steiner_pitch_nm
    }
}

pub(super) fn emit_steiner_candidates(
    cur_pos: Point,
    layer_idx: u8,
    local_step: i64,
    out: &mut Vec<(Point, u8, u8)>,
) {
    let next_pos_grid = |v: i64, s: i64| -> i64 { (v.div_euclid(s) + 1) * s };
    let prev_pos_grid = |v: i64, s: i64| -> i64 { (v - 1).div_euclid(s) * s };

    let on_x = cur_pos.x.0.rem_euclid(local_step) == 0;
    let on_y = cur_pos.y.0.rem_euclid(local_step) == 0;
    for (di, &(dx, dy)) in DIRS8.iter().enumerate() {
        let next_p = if dx != 0 && dy == 0 {
            // If X is already lattice-aligned while Y is off-lattice, only emit Y-snapping
            // steps so off-lattice walkaround coordinates merge onto the lattice in 1 hop
            // instead of spawning parallel off-lattice shadow grids across the board.
            if on_x && !on_y {
                continue;
            }
            let tx = if dx == 1 {
                next_pos_grid(cur_pos.x.0, local_step)
            } else {
                prev_pos_grid(cur_pos.x.0, local_step)
            };
            Point::nm(tx, cur_pos.y.0)
        } else if dx == 0 && dy != 0 {
            if !on_x && on_y {
                continue;
            }
            let ty = if dy == 1 {
                next_pos_grid(cur_pos.y.0, local_step)
            } else {
                prev_pos_grid(cur_pos.y.0, local_step)
            };
            Point::nm(cur_pos.x.0, ty)
        } else {
            // Only emit 45° diagonal Steiner steps to exact lattice intersections
            // (when cur_pos is already on the lattice, or when step_x == step_y) so
            // off-lattice walkaround/pad nodes merge cleanly onto the lattice instead of
            // spawning shifted off-lattice sub-grids.
            if on_x && on_y {
                Point::nm(cur_pos.x.0 + dx * local_step, cur_pos.y.0 + dy * local_step)
            } else {
                let step_x = if dx == 1 {
                    next_pos_grid(cur_pos.x.0, local_step) - cur_pos.x.0
                } else {
                    cur_pos.x.0 - prev_pos_grid(cur_pos.x.0, local_step)
                };
                let step_y = if dy == 1 {
                    next_pos_grid(cur_pos.y.0, local_step) - cur_pos.y.0
                } else {
                    cur_pos.y.0 - prev_pos_grid(cur_pos.y.0, local_step)
                };
                if step_x == step_y {
                    Point::nm(cur_pos.x.0 + dx * step_x, cur_pos.y.0 + dy * step_y)
                } else {
                    continue;
                }
            }
        };
        out.push((next_p, layer_idx, di as u8));
    }
}

pub(super) fn via_in_pad_escape_points(cur_pos: Point, env: &OctEnvelope) -> [Point; 8] {
    let cx = cur_pos.x.0;
    let cy = cur_pos.y.0;
    let d_ne = Nm(env.u_max - (cx + cy)).half_ceil().0.max(0);
    let d_sw = Nm((cx + cy) - env.u_min).half_ceil().0.max(0);
    let d_se = Nm(env.v_max - (cx - cy)).half_ceil().0.max(0);
    let d_nw = Nm((cx - cy) - env.v_min).half_ceil().0.max(0);
    [
        Point::nm(env.x_max, cy),
        Point::nm(env.x_min, cy),
        Point::nm(cx, env.y_max),
        Point::nm(cx, env.y_min),
        Point::nm(cx + d_ne, cy + d_ne),
        Point::nm(cx - d_sw, cy - d_sw),
        Point::nm(cx + d_se, cy - d_se),
        Point::nm(cx - d_nw, cy + d_nw),
    ]
}

#[inline]
pub(super) fn dir_of(a: Point, b: Point) -> u8 {
    let sx = (b.x.0 - a.x.0).signum();
    let sy = (b.y.0 - a.y.0).signum();
    for (i, &(dx, dy)) in DIRS8.iter().enumerate() {
        if dx == sx && dy == sy {
            return i as u8;
        }
    }
    8
}

pub(super) fn push_envelope_walkaround(
    env: &OctEnvelope,
    layer_idx: u8,
    seen: &mut FxHashSet<(i64, i64)>,
    out: &mut Vec<(Point, u8)>,
) {
    for corner in env.unique_corners() {
        if seen.insert((corner.x.0, corner.y.0)) {
            out.push((corner, layer_idx));
        }
    }
}

pub(super) fn push_static_blocker_walkaround(
    static_idx: &StaticIndex<'_>,
    blocker: StaticBlocker,
    width: Nm,
    net: NetId,
    layer_idx: u8,
    seen: &mut FxHashSet<(i64, i64)>,
    out: &mut Vec<(Point, u8)>,
) {
    let board = static_idx.board();
    let half_w_ceil = width.half_ceil().0.max(0);
    let edge_clr = board.rules.edge_clearance.0;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0);

    match blocker {
        StaticBlocker::Pad(pi) => {
            let pad = &board.pads[pi];
            let clr = board.effective_pad_clearance(pad, Some(net)).0;
            let layer_id = board.layers[layer_idx as usize].id;
            let drill_clr = clr.max(min_hole_clr);
            let drill_exceeds_copper = pad.drill.is_some_and(|drill| {
                !pad.layers.contains(layer_id)
                    || pad.copper_offset != Point::ORIGIN
                    || drill.max_extent().half_ceil().0.saturating_add(drill_clr)
                        > pad.shape.min_extent().half_ceil().0.saturating_add(clr)
            });
            if pad.layers.contains(layer_id)
                && let Some(env) = OctEnvelope::from_pad_on_layer(
                    pad,
                    layer_id,
                    Nm(half_w_ceil.saturating_add(clr)),
                )
            {
                push_envelope_walkaround(&env, layer_idx, seen, out);
            }
            if drill_exceeds_copper && let Some(drill) = pad.drill {
                let env = OctEnvelope::from_pad_drill(
                    pad,
                    drill,
                    Nm(half_w_ceil.saturating_add(drill_clr)),
                );
                push_envelope_walkaround(&env, layer_idx, seen, out);
            }
        }
        StaticBlocker::Keepout(ki) => {
            let ko = &board.keepouts[ki];
            if let Some(poly) = &ko.polygon {
                if is_polygon_convex(poly) {
                    if let Some(env) = OctEnvelope::from_convex_polygon(poly, Nm(half_w_ceil)) {
                        push_envelope_walkaround(&env, layer_idx, seen, out);
                    }
                } else {
                    for v in polygon_walkaround_vertices(poly, Nm(half_w_ceil), OffsetSide::Outward)
                    {
                        if seen.insert((v.x.0, v.y.0)) {
                            out.push((v, layer_idx));
                        }
                    }
                }
            } else {
                let env = OctEnvelope::from_rect(ko.rect, Nm(half_w_ceil));
                push_envelope_walkaround(&env, layer_idx, seen, out);
            }
        }
        StaticBlocker::Cutout(ci) => {
            let poly = &board.cutouts[ci];
            let offset = Nm(edge_clr.saturating_add(half_w_ceil));
            if is_polygon_convex(poly) {
                if let Some(env) = OctEnvelope::from_convex_polygon(poly, offset) {
                    push_envelope_walkaround(&env, layer_idx, seen, out);
                }
            } else {
                for v in polygon_walkaround_vertices(poly, offset, OffsetSide::Outward) {
                    if seen.insert((v.x.0, v.y.0)) {
                        out.push((v, layer_idx));
                    }
                }
            }
        }
        StaticBlocker::BoardEdge => {
            let offset = Nm(edge_clr.saturating_add(half_w_ceil));
            if let Some(poly) = &board.outline_polygon {
                for v in polygon_walkaround_vertices(poly, offset, OffsetSide::Inward) {
                    if seen.insert((v.x.0, v.y.0)) {
                        out.push((v, layer_idx));
                    }
                }
            }
            for pad in &board.pads {
                if pad.is_npth_oval_slot()
                    && let Some(drill) = pad.drill
                {
                    let env = OctEnvelope::from_pad_drill(pad, drill, offset);
                    push_envelope_walkaround(&env, layer_idx, seen, out);
                }
            }
        }
        StaticBlocker::LockedTrack(ti) => {
            if out.len() >= MAX_LOCKED_WALKAROUND_POINTS_PER_POP {
                return;
            }
            let lt = &static_idx.locked_tracks()[ti];
            let clr = static_idx.effective_clearance_nm(Some(net), Some(lt.track.net));
            let lt_hw = lt.track.width.half_ceil().0.max(0);
            let env = OctEnvelope::from_segment(
                lt.track.segment(),
                Nm(lt_hw),
                Nm(half_w_ceil.saturating_add(clr)),
            );
            push_envelope_walkaround(&env, layer_idx, seen, out);
        }
        StaticBlocker::LockedVia(vi) => {
            if out.len() >= MAX_LOCKED_WALKAROUND_POINTS_PER_POP {
                return;
            }
            let lv = &static_idx.locked_vias()[vi];
            let clr = static_idx.effective_clearance_nm(Some(net), Some(lv.via.net));
            let lv_r = lv.via.diameter.half_ceil().0.max(0);
            let cu_off = lv_r.saturating_add(clr);
            let hole_off = if min_hole_clr > 0 {
                lv.via
                    .drill
                    .half_ceil()
                    .0
                    .max(0)
                    .saturating_add(min_hole_clr)
            } else {
                0
            };
            let env = OctEnvelope::from_circle(
                lv.via.position,
                Nm(cu_off.max(hole_off)),
                Nm(half_w_ceil),
            );
            push_envelope_walkaround(&env, layer_idx, seen, out);
        }
        StaticBlocker::CopperGraphic(cgi) => {
            let cg = &board.copper_graphics[cgi];
            let clr = static_idx.effective_clearance_nm(Some(net), None);
            let offset = Nm(half_w_ceil.saturating_add(clr));
            match &cg.shape {
                pcb_core::CopperGraphicShape::Segment { start, end, width } => {
                    let cg_hw = width.half_ceil().0.max(0);
                    let env =
                        OctEnvelope::from_segment(Segment::new(*start, *end), Nm(cg_hw), offset);
                    push_envelope_walkaround(&env, layer_idx, seen, out);
                }
                pcb_core::CopperGraphicShape::Polygon(poly) => {
                    if is_polygon_convex(poly) {
                        if let Some(env) = OctEnvelope::from_convex_polygon(poly, offset) {
                            push_envelope_walkaround(&env, layer_idx, seen, out);
                        }
                    } else {
                        for v in polygon_walkaround_vertices(poly, offset, OffsetSide::Outward) {
                            if seen.insert((v.x.0, v.y.0)) {
                                out.push((v, layer_idx));
                            }
                        }
                    }
                }
            }
        }
        StaticBlocker::DrillOverlapPad(_)
        | StaticBlocker::ViaInPad(_)
        | StaticBlocker::DrillOverlapLockedVia(_)
        | StaticBlocker::LockedZone(_) => {}
    }
}
