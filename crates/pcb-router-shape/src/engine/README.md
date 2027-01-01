# `pcb-router-shape/src/engine`

## Overview

Submodules implementing the decoupled PathFinder rip-up-and-reroute loop, per-net Hybrid C2 connection routing, **Plane Trunk** ordering/entry synthesis, and unit tests for `pcb-router-shape`, fronted by [`../engine.rs`](../engine.rs). Keeps public router/config types (`ShapeConfig`, `ShapeRouter`), crate-internal `DEFAULT_MAX_ITERATIONS`, and `ShapeEngine` initialization, overlay emission, and canonicalization in the façade [`../engine.rs`](../engine.rs) using strictly Rust 2018+ submodules (zero `mod.rs`).

## Interface

- [`pathfinder.rs:NetRouteState`](./pathfinder.rs), [`pathfinder.rs:NetSnapshot`](./pathfinder.rs), [`pathfinder.rs:BestSnapshot`](./pathfinder.rs), [`pathfinder.rs:PathFinderOutcome`](./pathfinder.rs) (`pub(super)`) — per-net mutable route state, lexicographic `(conflict_count, unrouted_connections, total_wirelength_nm)` best-snapshot tracking, and PathFinder return summary.
- [`pathfinder.rs:ShapeEngine`](./pathfinder.rs) (`pub(super)` inherent methods) — `run_pathfinder`, `run_post_optimization`, `warm_start_net`, `rip_up_net`, `restore_net`, `restore_best_snapshot`, `subtract_locked_copper`, plus `STAGNATION_THRESHOLD`, `stagnation_neighbor_radius_nm`, `rotate_ripup_order`, `should_restore_backup`, `is_better_snapshot`, `total_route_heap_bytes`, `adaptive_pop_cap`, and `route_storage_bytes`.
- [`net_route.rs:NetRouteSession`](./net_route.rs) (`pub(super)`) — per-net routing accumulator and invariant search settings (`net`, `active_w`, `tree_vertices`, `tree_local_pads`, `tree_trunk_indices`, `tracks`, `vias`, `track_ids`, `via_ids`, `via_diam`, `via_drill`, `top_layer`, `bottom_layer`, `last_layer_idx`, `iteration`, `params`, `observer`).
- [`net_route.rs:ShapeEngine`](./net_route.rs) (`pub(super)` inherent methods) — `route_net_pathfinder`, `absorb_component_into_tree`, `connect_component_to_tree`, `connect_two_pad_escapes`, `connect_pad_to_tree`, `ensure_necked_fallback`, `filter_dynamically_clear_escapes`, `run_astar_pathfinder`, `run_astar_pathfinder_with_trunks`, `commit_path`, plus `all_escapes` and `escapes_to_endpoints`.
- [`trunks.rs:IndexedTrunkAccel`](./trunks.rs), [`trunks.rs:TrunkEntryConfig`](./trunks.rs) (`pub(super)`) — pre-indexed **Plane Trunk** polygon acceleration and sparse trunk entry-point configuration.
- [`trunks.rs`](./trunks.rs) helpers (`pub(super)`) — `build_net_prim_order`, `prim_mst_component_order`, `select_start_component`, `via_spans_layer_idx`, `is_plain_pad_components`, `cap_nearest_endpoints`, `segment_midpoint`, `synthesize_trunk_entry_points`, `closest_point_on_filled_perimeter`, `offset_point_inward_into_filled`, and `min_octilinear_to_points`.
- [`tests.rs`](./tests.rs) (`#[cfg(test)]`) — extracted unit-test suites (both top-level engine tests and `slice6_engine_tests`) covering config validation, PathFinder stagnation/rip-up/restore, seeded components and **Plane Trunk** entry synthesis, post-opt gating, cancellation polling, and observer events.

## Invariants

- [`pathfinder.rs:ShapeEngine::run_pathfinder`](./pathfinder.rs) preserves deterministic net ordering (`pcb_core::ordered_routable_nets`), lexicographic `(conflict_count, unrouted_connections, total_wirelength_nm)` best-snapshot selection, pop-cap regression rollback (`should_restore_backup`), stagnation escalation after `STAGNATION_THRESHOLD` (`3`) non-improving iterations, and cooperative cancellation polling via `pcb_core::observe::check_cancelled`.
- [`net_route.rs:ShapeEngine::connect_component_to_tree`](./net_route.rs), `connect_two_pad_escapes`, and `connect_pad_to_tree` enforce cross-layer width-first escape priority (attempting full-width escapes before lazily synthesizing necked fallbacks) and keep `NetRouteSession`'s `tracks`/`vias` 1-to-1 synchronized with `CoarseBinGrid` handles (`track_ids`/`via_ids`).
- [`trunks.rs:synthesize_trunk_entry_points`](./trunks.rs) deduplicates sorted candidate points deterministically, avoids zero-distance Via-in-Pad gravity wells on cross-layer trunks, and filters to statically legal Through-Via sites when `allow_same_layer_entry == false`.

## Side Effects

- Mutates `ShapeEngine`'s `CoarseBinGrid`, `SparseHistoryMap`, `AstarScratch`, `NetRouteState`, and performance/heap counters in place, starts `ElapsedTimer` spans for phase timing, and invokes optional `RouteObserver` callbacks; no filesystem, network, environment, global-state, or stdio I/O.

## Verification

- Run: `cargo test -p pcb-router-shape engine`
