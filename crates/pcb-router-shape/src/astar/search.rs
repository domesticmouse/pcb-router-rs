//! Private Hybrid C2 A\* search driver: main pop loop, cooperative cancellation polling,
//! goal detection, heuristic/cost evaluation, and path reconstruction.

use std::borrow::Cow;

use pcb_core::{Board, LayerSet, Nm, Point, RouteObserver};
use rustc_hash::FxHashMap;

use crate::inflation::octilinear_distance_nm;

use super::expand::{
    is_cross_layer_non_routable_trunk, trunk_bbox_dist_if_applicable, trunk_heuristic_layer_penalty,
};
use super::{
    AstarCounters, AstarFailReason, AstarPath, AstarQuery, AstarScratch, DynamicCostHook, HeapItem,
    SearchNode, StateKey, TrunkTarget,
};

#[inline]
pub(super) fn can_improve(best_g: &FxHashMap<StateKey, u64>, key: StateKey, cand_g: u64) -> bool {
    cand_g < best_g.get(&key).copied().unwrap_or(u64::MAX)
}

#[inline]
pub(super) fn weighted_heuristic(dist_nm: f64, weight: f64) -> u64 {
    (dist_nm * weight).round() as u64
}

#[inline]
pub(super) fn should_suppress_via_at_tht(
    board: &Board,
    tht_layers: &FxHashMap<(i64, i64), LayerSet>,
    trunk_targets: &[TrunkTarget<'_>],
    routable_layers: &[u8],
    pos: Point,
    from_layer: u8,
    to_layer: u8,
) -> bool {
    tht_layers.get(&(pos.x.0, pos.y.0)).is_some_and(|ls| {
        let id0 = board.layers[from_layer as usize].id;
        let id1 = board.layers[to_layer as usize].id;
        ls.contains(id0)
            && (ls.contains(id1)
                || trunk_targets.iter().any(|tr| {
                    is_cross_layer_non_routable_trunk(tr, from_layer, pos, routable_layers)
                        && tr.layer_idx == to_layer
                }))
    })
}

pub(super) struct AstarSearch<'a, H> {
    pub(super) query: &'a AstarQuery<'a>,
    pub(super) trunk_targets: &'a [TrunkTarget<'a>],
    pub(super) scratch: &'a mut AstarScratch,
    pub(super) dynamic_hook: &'a mut H,
    pub(super) counters: &'a mut AstarCounters,
    pub(super) observer: Option<&'a dyn RouteObserver>,
    pub(super) board: &'a Board,
    pub(super) last_layer: u8,
    pub(super) via_diam: Nm,
    pub(super) via_drill: Nm,
    pub(super) multi_layer: bool,
    pub(super) tht_layers: FxHashMap<(i64, i64), LayerSet>,
    pub(super) layer_prefer_horiz: Cow<'a, [bool]>,
    pub(super) has_explicit_targets: bool,
    pub(super) source_tags: FxHashMap<StateKey, usize>,
}

pub(super) fn run_search<H: DynamicCostHook>(
    query: &AstarQuery<'_>,
    trunk_targets: &[TrunkTarget<'_>],
    scratch: &mut AstarScratch,
    dynamic_hook: &mut H,
    counters: &mut AstarCounters,
    observer: Option<&dyn RouteObserver>,
) -> Result<AstarPath, AstarFailReason> {
    if query.sources.is_empty() || (query.targets.is_empty() && trunk_targets.is_empty()) {
        return Err(AstarFailReason::NoEndpoints);
    }

    let mut search = AstarSearch::new(
        query,
        trunk_targets,
        scratch,
        dynamic_hook,
        counters,
        observer,
    );
    search.run()
}

impl<'a, H: DynamicCostHook> AstarSearch<'a, H> {
    pub(super) fn new(
        query: &'a AstarQuery<'a>,
        trunk_targets: &'a [TrunkTarget<'a>],
        scratch: &'a mut AstarScratch,
        dynamic_hook: &'a mut H,
        counters: &'a mut AstarCounters,
        observer: Option<&'a dyn RouteObserver>,
    ) -> Self {
        let board = query.static_idx.board();
        let num_layers = board.layers.len();
        let last_layer = (num_layers.saturating_sub(1)) as u8;
        let via_diam = board.effective_via_diameter(query.net);
        let via_drill = board.effective_via_drill(query.net);
        let multi_layer = query.routable_layers.len() > 1;

        scratch.clear_for_next_search();

        // Index target states for O(1) goal detection.
        for (ti, t) in query.targets.iter().enumerate() {
            scratch
                .target_set
                .entry((t.pos.x.0, t.pos.y.0, t.layer_idx))
                .or_insert(ti);
        }

        // Precompute same-net THT pad positions and their layer sets for free inter-layer transitions.
        let mut tht_layers: FxHashMap<(i64, i64), LayerSet> = FxHashMap::default();
        for pad in board.pads_on_net(query.net) {
            if pad.drill.is_some() {
                let c = pad.copper_center();
                tht_layers.insert((c.x.0, c.y.0), pad.layers.clone());
                if c != pad.position {
                    tht_layers.insert((pad.position.x.0, pad.position.y.0), pad.layers.clone());
                }
            }
        }

        // Precompute per-layer preferred direction on multi-layer boards:
        // ADR-0011 Case-3 dual-pour boards align the penalized Reference Plane layer with the
        // Board Outline's long axis; all other boards alternate H/V over `routable_layers`.
        let layer_prefer_horiz =
            if let Some(case3_horiz) = query.static_idx.case3_layer_prefer_horiz() {
                Cow::Borrowed(case3_horiz)
            } else {
                let mut flags = vec![true; num_layers];
                for (rank, &li) in query.routable_layers.iter().enumerate() {
                    flags[li as usize] = rank % 2 == 0;
                }
                Cow::Owned(flags)
            };

        let has_explicit_targets = !query.targets.is_empty();

        Self {
            query,
            trunk_targets,
            scratch,
            dynamic_hook,
            counters,
            observer,
            board,
            last_layer,
            via_diam,
            via_drill,
            multi_layer,
            tht_layers,
            layer_prefer_horiz,
            has_explicit_targets,
            source_tags: FxHashMap::default(),
        }
    }

    pub(super) fn min_dist_to_targets(&self, p: Point) -> f64 {
        let mut best = f64::INFINITY;
        for t in self.query.targets {
            best = best.min(octilinear_distance_nm(p, t.pos));
        }
        for tr in self.trunk_targets {
            if let Some(d) = trunk_bbox_dist_if_applicable(p, tr.bbox, self.has_explicit_targets) {
                best = best.min(d);
            }
        }
        best
    }

    pub(super) fn heuristic(&self, p: Point, layer_idx: u8) -> u64 {
        let on_tht = self.tht_layers.contains_key(&(p.x.0, p.y.0));
        let mut best = u64::MAX;
        for t in self.query.targets {
            let base = weighted_heuristic(
                octilinear_distance_nm(p, t.pos),
                self.query.params.heuristic_weight,
            );
            let layer_pen = if t.layer_idx == layer_idx || on_tht {
                0
            } else {
                self.query.params.via_cost_nm
            };
            best = best.min(base.saturating_add(layer_pen));
        }
        for tr in self.trunk_targets {
            if let Some(d) = trunk_bbox_dist_if_applicable(p, tr.bbox, self.has_explicit_targets) {
                let base = weighted_heuristic(d, self.query.params.heuristic_weight);
                let layer_pen = trunk_heuristic_layer_penalty(
                    tr.layer_idx,
                    layer_idx,
                    tr.allow_same_layer_entry,
                    on_tht,
                    self.query.params.via_cost_nm,
                );
                best = best.min(base.saturating_add(layer_pen));
            }
        }
        best
    }

    #[inline]
    pub(super) fn segment_base_cost(
        &self,
        a: Point,
        b: Point,
        layer_idx: u8,
        prev_dir: u8,
        next_dir: u8,
    ) -> u64 {
        let mut dist = octilinear_distance_nm(a, b);
        if self.multi_layer {
            let is_horiz = a.y.0 == b.y.0;
            let is_vert = a.x.0 == b.x.0;
            let prefer_horiz = self.layer_prefer_horiz[layer_idx as usize];
            if (prefer_horiz && is_vert) || (!prefer_horiz && is_horiz) {
                dist *= 1.0 + self.query.params.layer_bias_factor.max(0.0);
            }
        }
        let mut cost = dist.round() as u64;
        if self.query.power_layer_mask[layer_idx as usize] {
            // ADR-0015 / #171: configurable +2.0x default soft length surcharge (3x total).
            let mult = 1.0 + self.query.params.power_layer_surcharge_factor.max(0.0);
            cost = ((cost as f64) * mult).round() as u64;
        }
        if prev_dir < 8 && prev_dir != next_dir {
            cost = cost.saturating_add(self.query.params.bend_cost_nm);
        }
        cost
    }

    fn seed_sources(&mut self) {
        let sources = self.query.sources;
        for src in sources {
            let key = (src.pos.x.0, src.pos.y.0, src.layer_idx);
            if self.scratch.best_g.contains_key(&key) {
                continue;
            }
            self.source_tags.insert(key, src.tag);
            let idx = self.scratch.nodes.len() as u32;
            self.scratch.best_g.insert(key, 0);
            self.scratch.nodes.push(SearchNode {
                pos: src.pos,
                layer_idx: src.layer_idx,
                parent: u32::MAX,
                g: 0,
                dir: 8,
            });
            let f = self.heuristic(src.pos, src.layer_idx);
            self.scratch.push_open(
                HeapItem {
                    f,
                    g: 0,
                    node_idx: idx,
                },
                self.counters,
            );
        }
    }

    fn run(&mut self) -> Result<AstarPath, AstarFailReason> {
        self.seed_sources();

        let mut local_pops = 0u64;
        let mut goal: Option<(u32, Option<usize>)> = None;

        while let Some(item) = self.scratch.open.pop() {
            let cur = self.scratch.nodes[item.node_idx as usize];
            let cur_key = (cur.pos.x.0, cur.pos.y.0, cur.layer_idx);
            if self
                .scratch
                .best_g
                .get(&cur_key)
                .copied()
                .unwrap_or(u64::MAX)
                < item.g
            {
                continue;
            }
            self.counters.pops += 1;
            local_pops += 1;
            if local_pops & 0x3FF == 0 && self.observer.is_some_and(RouteObserver::is_cancelled) {
                return Err(AstarFailReason::Cancelled);
            }

            if let Some(&target_idx) = self.scratch.target_set.get(&cur_key) {
                goal = Some((item.node_idx, Some(target_idx)));
                break;
            }
            if self
                .trunk_targets
                .iter()
                .any(|tr| tr.layer_idx == cur.layer_idx && tr.contains_point(cur.pos))
            {
                goal = Some((item.node_idx, None));
                break;
            }
            if local_pops >= self.query.params.max_pops {
                break;
            }

            self.scratch.candidates.clear();
            self.scratch.walkaround_points.clear();
            self.scratch.seen_walkaround.clear();

            // 1. Direct goal-directed 1- or 2-segment octilinear doglegs to targets.
            self.expand_direct_doglegs(item.node_idx, cur, local_pops);

            // 2. Lattice-aligned coarse/local open-space Steiner steps in 8 directions.
            let local_step = self.expand_steiner_steps(cur);

            // 3. Sparse obstacle-derived corridor escape rails.
            self.expand_escape_rails(cur, local_pops, local_step);

            // Evaluate all planar candidates with pre-query `best_g` pruning.
            self.evaluate_planar_candidates(item.node_idx, cur);

            // 4. Dynamic clearance-hugging walkaround corners.
            self.expand_walkaround_corners(item.node_idx, cur);

            // 5. Layer transitions (free same-net THT pad transition or legal Through-Via).
            self.expand_layer_transitions(item.node_idx, cur);
        }

        let Some((goal_idx, target_idx)) = goal else {
            return if local_pops >= self.query.params.max_pops {
                Err(AstarFailReason::PopCap)
            } else {
                Err(AstarFailReason::Exhausted)
            };
        };

        Ok(self.reconstruct_path(goal_idx, target_idx))
    }

    fn reconstruct_path(&self, mut cur_idx: u32, target_idx: Option<usize>) -> AstarPath {
        let total_cost_nm = self.scratch.nodes[cur_idx as usize].g;
        let mut chain: Vec<(Point, u8)> = Vec::new();
        while cur_idx != u32::MAX {
            let n = self.scratch.nodes[cur_idx as usize];
            chain.push((n.pos, n.layer_idx));
            cur_idx = n.parent;
        }
        chain.reverse();

        let source_tag = chain
            .first()
            .and_then(|&(p, l)| self.source_tags.get(&(p.x.0, p.y.0, l)).copied())
            .unwrap_or(0);
        let target_tag = target_idx.map_or(usize::MAX, |ti| self.query.targets[ti].tag);

        let mut vias = Vec::new();
        for pair in chain.windows(2) {
            let (p0, l0) = pair[0];
            let (_, l1) = pair[1];
            if l0 != l1
                && !should_suppress_via_at_tht(
                    self.board,
                    &self.tht_layers,
                    self.trunk_targets,
                    self.query.routable_layers,
                    p0,
                    l0,
                    l1,
                )
            {
                vias.push(p0);
            }
        }

        AstarPath {
            chain,
            source_tag,
            target_tag,
            vias,
            total_cost_nm,
        }
    }
}
