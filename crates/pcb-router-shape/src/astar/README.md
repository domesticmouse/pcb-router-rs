# `pcb-router-shape/src/astar`

## Overview

Submodules implementing the Hybrid C2 continuous strictly-octilinear A* search engine for `pcb-router-shape`, re-exported to callers through [`../astar.rs`](../astar.rs). Keeps public types and entry points in the façade [`../astar.rs`](../astar.rs) while separating dynamic legality/cost hooks, the main pop loop and path reconstruction, neighbor-expansion phases, and unit tests into focused Rust 2018+ submodules (zero `mod.rs`).

## Interface

- [`evaluator.rs:DynamicEval`](./evaluator.rs) (`pub`, re-exported via [`../astar.rs`](../astar.rs)) — `Allow { extra_cost_nm }` / `Block(Option<OctEnvelope>)` dynamic evaluation result.
- [`evaluator.rs:DynamicCostHook`](./evaluator.rs) (`pub`, re-exported via [`../astar.rs`](../astar.rs)) — pluggable dynamic segment/via legality and cost callback (`eval_segment`, `eval_via`).
- [`evaluator.rs:StrictDynamicEvaluator`](./evaluator.rs) (`pub`, re-exported via [`../astar.rs`](../astar.rs)) — strict zero-slack single-pass `DynamicCostHook` over `StaticIndex` + `DynamicSpatialIndex` returning inflated `OctEnvelope` blockers for walkaround.
- [`search.rs:AstarSearch`](./search.rs) (`pub(super)`) — private per-search state (`query`, `trunk_targets`, `scratch`, `dynamic_hook`, `counters`, `observer`, `tht_layers`, `layer_prefer_horiz`, `source_tags`), main pop loop (`run_search` / `run`), goal detection, heuristic/cost evaluation (`heuristic`, `min_dist_to_targets`, `segment_base_cost`), and path reconstruction (`reconstruct_path`).
- [`search.rs:can_improve`](./search.rs), [`search.rs:weighted_heuristic`](./search.rs), [`search.rs:should_suppress_via_at_tht`](./search.rs) (`pub(super)`) — shared `best_g` pruning, weighted heuristic rounding, and THT via-suppression helpers.
- [`expand.rs:AstarSearch`](./expand.rs) (`pub(super)` inherent methods) — 5 neighbor-expansion phases (`expand_direct_doglegs`, `expand_steiner_steps`, `expand_escape_rails`, `expand_walkaround_corners`, `expand_layer_transitions`) plus `evaluate_planar_candidates`.
- [`expand.rs:emit_steiner_candidates`](./expand.rs), [`expand.rs:push_envelope_walkaround`](./expand.rs), [`expand.rs:push_static_blocker_walkaround`](./expand.rs), [`expand.rs:via_in_pad_escape_points`](./expand.rs), [`expand.rs:dir_of`](./expand.rs), and trunk/dogleg predicates (`tht_covers_layer_pair`, `skip_direct_dogleg`, `allow_via_in_pad_escape`, `trunk_bbox_dist_if_applicable`, `trunk_heuristic_layer_penalty`, `is_cross_layer_non_routable_trunk`, `allow_cross_layer_dogleg_mid`, `steiner_step_for_dist`) (`pub(super)`).
- [`tests.rs`](./tests.rs) (`#[cfg(test)]`) — extracted unit-test suite covering tie-breaking, `AstarScratch` 64k soft shrink cap, `segment_base_cost`, Steiner lattice emission, `StrictDynamicEvaluator`, walkaround, THT/trunk transitions, and 1,024-pop cancellation polling.

## Invariants

- [`search.rs:AstarSearch::run`](./search.rs) polls `RouteObserver::is_cancelled()` every `1,024` pops (`local_pops & 0x3FF == 0`), skips stale heap entries where `best_g < item.g`, and preserves exact phase ordering (`expand_direct_doglegs` -> `expand_steiner_steps` -> `expand_escape_rails` -> `evaluate_planar_candidates` -> `expand_walkaround_corners` -> `expand_layer_transitions`).
- [`expand.rs:AstarSearch::expand_walkaround_corners`](./expand.rs) and [`expand.rs:AstarSearch::expand_layer_transitions`](./expand.rs) sort walkaround and via-in-pad escape points deterministically before evaluation and evaluate both octilinear walkaround doglegs so the strictly cheaper path wins via `can_improve`.
- [`evaluator.rs:StrictDynamicEvaluator::eval_via`](./evaluator.rs) always hard-blocks overlapping-span via drill overlap (including same-net vias) and foreign copper clearance violations.

## Side Effects

- Mutates caller-owned `AstarScratch`, `DynamicCostHook`, and `AstarCounters` in place; no filesystem, network, environment, global-state, or stdio I/O.

## Verification

- Run: `cargo test -p pcb-router-shape astar`
