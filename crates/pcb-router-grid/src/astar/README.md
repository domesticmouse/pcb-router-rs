# `pcb-router-grid/src/astar`

## Overview
Submodules for the `pcb-router-grid` PathFinder + reversed multi-source octilinear A* search engine: per-net MST component routing ([`net_route.rs`](./net_route.rs)), three-tier pad-entry resolution and seeded target stamping ([`entries.rs`](./entries.rs)), octilinear + via A* search ([`search.rs`](./search.rs)), and unit tests ([`tests.rs`](./tests.rs)). Coordinated from the façade [`../astar.rs`](../astar.rs) (`DIRS`, `HeapItem`, `LayerBbox`, `GridRunOutcome`, `ConflictGridView`, `collect_route_conflicts`, `build_initial_ripup_route`, `GridEngine::run`).

## Interface
- [`net_route.rs:NetSearchContext`](./net_route.rs), [`net_route.rs:GridEngine::route_net`](./net_route.rs), [`net_route.rs:GridEngine::route_net_components`](./net_route.rs), [`net_route.rs:GridEngine::stamp_tree_cell`](./net_route.rs), [`net_route.rs:prim_mst_component_order`](./net_route.rs), [`net_route.rs:merge_coaxial_via`](./net_route.rs) — Per-net search context struct, scoped per-net obstacle/antipad setup and rollback, Prim MST component ordering, coaxial via span merging, and multi-component net tree accumulation.
- [`entries.rs:Tier2ProbeParams`](./entries.rs), [`entries.rs:GridEngine::stamp_component_seeded_targets`](./entries.rs), [`entries.rs:GridEngine::resolve_component_entries`](./entries.rs), [`entries.rs:GridEngine::resolve_pad_entries_for_pad`](./entries.rs), [`entries.rs:GridEngine::collect_tier2_entries_on_layer`](./entries.rs), [`entries.rs:GridEngine::is_segment_blocked_by_foreign_pad`](./entries.rs), [`entries.rs:GridEngine::is_stub_clear`](./entries.rs) — Three-tier width-first pad-entry resolution with neckdown fallback, seeded track/via/Plane Trunk target stamping, and exact foreign-pad / keepout / fixed-copper segment clearance checks.
- [`search.rs:octile_dist_to_tree`](./search.rs), [`search.rs:GridEngine::astar_search_to_tree`](./search.rs), [`search.rs:GridEngine::evaluate_via_span`](./search.rs) — Admissible `O(nl)` octile heuristic over per-layer tree bounding boxes, reversed multi-source octilinear + via A* search with saturating `u32` cost arithmetic and 1,024-pop cancellation polling, and via-span legality/congestion/anti-pad evaluation.
- [`tests.rs`](./tests.rs) — `#[cfg(test)]` unit-test suite (including the `GridEngine::astar_search` test wrapper) covering via legality, deduplication, coaxial via merging, reversed A* seeding, cost saturation, cancellation polling, pad-entry neckdown tiers, unflashed THT barrels, edge-nearby guards, and best-iteration retention.

## Invariants
- [`net_route.rs:GridEngine::route_net`](./net_route.rs) Always pairs `pad_obstacles.begin_net` / `fixed_copper.begin_net` with `antipad_grid.rollback_temp_vias`, `fixed_copper.end_net`, and `pad_obstacles.end_net` across both `Ok` and `Err` paths; [`net_route.rs:merge_coaxial_via`](./net_route.rs) merges only overlapping coaxial spans (`existing_lo <= merged_hi && merged_lo <= existing_hi`) and cascades bridged spans cleanly.
- [`entries.rs:GridEngine::resolve_pad_entries_for_pad`](./entries.rs) Evaluates full `active_w` (Tier 1 on-pad/endcap, then Tier 2) across all routable flashed layers before stepping widest-first down `Board::neckdown_width_ladder`, keeping handoff cells full-`active_w`-legal and falling back to Tier 3 only when Pass 1 and Pass 2 emit zero entries.
- [`search.rs:GridEngine::astar_search_to_tree`](./search.rs) Polls `RouteObserver::is_cancelled` every 1,024 pops (`(self.pops & 0x3FF) == 0`), resets `seen_gen` on `cur_gen` wraparound (never `0`), uses saturating `u32` cost arithmetic, and gates lazy BVH segment verification behind `PAD_EDGE_NEARBY` / `FIXED_EDGE_NEARBY` bits in `static_flags`.

## Side Effects
- Mutates in-memory `GridEngine` search scratch buffers (`heap`, `g_score`, `parent`, `seen_gen`, `cur_gen`, `tree_gen`, `tree_epoch`, `pops`, `pushes`) and scoped per-net obstacle/antipad rollback buffers during `route_net`.

## Verification
- Run: `cargo test -p pcb-router-grid`
