# pcb-router-shape Source

## Overview

Core implementation of `pcb-router-shape`, a gridless shape-based continuous strictly-octilinear PCB router with PathFinder negotiated congestion, pour-aware cost penalties, and deterministic post-routing optimization. All 11 modules are `pub`; primary symbols are re-exported at the crate root (`[lib.rs]`), while `#[doc(hidden)] pub mod bench_support` and helper items (`engine::DEFAULT_MAX_ITERATIONS`, `post_opt::{make_track, make_through_via}`, and `rails::{emit_corridor_rail_hops, emit_pad_rail_hops}`) are accessed via their submodules.

## Interface

- **Router Entry Point & Config (`[lib.rs:engine]`)**:
  - `[engine.rs:ShapeRouter]`: Implements `pcb_core::Router` (`name() -> "shape-pathfinder"`) and `pcb_core::SeededRouter` (`route_seeded`); constructors `new`, `with_config`; public `config: ShapeConfig`.
  - `[engine.rs:ShapeConfig]` (aliased as `[engine.rs:ShapeRouterConfig]`): Full router configuration (`bin_size_nm`, `steiner_pitch`, `local_steiner_pitch`, `via_cost`, `bend_cost`, `layer_bias_factor`, `heuristic_weight`, `max_pops_per_connection`, `max_iterations`, `max_neckdown_length`, `allow_power_layer_tracks`, `power_layer_track_surcharge`, `pour_cross_cost_factor`, `antipad_web_cost`, `enable_via_minimization`, `enable_trace_spreading`, `emit_debug_overlay`, `emit_routing_graph_overlay`).
  - `[engine.rs:DEFAULT_MAX_ITERATIONS]`: `pub const DEFAULT_MAX_ITERATIONS: u32 = 40` (`pub` under `engine::`, not re-exported at crate root).
- **Hybrid C2 Continuous A* (`[lib.rs:astar]`)**:
  - `[astar.rs:run_hybrid_c2_astar]`, `[astar.rs:run_hybrid_c2_astar_with_trunks]`: Multi-source/multi-target strictly-octilinear A* search with optional polygon `TrunkTarget` goals.
  - `[astar.rs:DynamicCostHook]`, `[astar.rs:DynamicEval]`, `[astar.rs:StrictDynamicEvaluator]`: Dynamic copper legality/cost evaluation hook and strict zero-slack evaluator.
  - `[astar.rs:AstarScratch]`, `[astar.rs:ASTAR_SCRATCH_SOFT_SHRINK_CAP]` (`64_000`), `[astar.rs:StateKey]`, `[astar.rs:HeapItem]`, `[astar.rs:SearchNode]`, `[astar.rs:AstarEndpoint]`, `[astar.rs:AstarParams]`, `[astar.rs:TrunkTarget]`, `[astar.rs:AstarCounters]`, `[astar.rs:AstarFailReason]`, `[astar.rs:AstarPath]`, `[astar.rs:octilinear_dist_to_rect_nm]`.
- **PathFinder Congestion & History (`[lib.rs:congestion]`)**:
  - `[congestion.rs:PathFinderDynamicEvaluator]`: Implements `DynamicCostHook` with negotiated copper clearance costs, hard drill-overlap blocking, history lookup, and optional `PourPenalties`.
  - `[congestion.rs:SparseHistoryMap]`, `[congestion.rs:history_cell_coord]`, `[congestion.rs:history_cell_rect]`, `[congestion.rs:history_increment_nm]`, `[congestion.rs:scale_present_cost]`, `[congestion.rs:track_track_overlap_span_nm]`, `[congestion.rs:track_via_overlap_span_nm]`.
  - `[congestion.rs:DynamicConflict]`, `[congestion.rs:ConflictReport]`, `[congestion.rs:detect_dynamic_conflicts]`, `[congestion.rs:find_stagnation_neighbor_nets]`.
  - Constants: `[congestion.rs:HISTORY_CELL_PITCH_NM]` (`500_000`), `[congestion.rs:CROSSING_BASE_NM]` (`1_000_000`), `[congestion.rs:VIA_CONFLICT_BASE_NM]` (`2_000_000`), `[congestion.rs:HISTORY_INC_BASE_NM]` (`500_000`), `[congestion.rs:HISTORY_INC_STEP_NM]` (`250_000`), `[congestion.rs:STAGNATION_NEIGHBOR_RADIUS_NM]` (`2_000_000`).
- **Spatial Indexing (`[lib.rs:spatial]`)**:
  - `[spatial.rs:StaticIndex]`, `[spatial.rs:LockedZoneEntry]`: Immutable per-layer R-tree index over pads, drills, keepouts, cutouts, locked tracks/vias/zones, board outline, and effective per-net clearances (`build`, `build_with_zones`, `effective_clearance_nm`, `heap_bytes`).
  - `[spatial.rs:DynamicSpatialIndex]`, `[spatial.rs:CoarseBinGrid]`, `[spatial.rs:DEFAULT_BIN_SIZE_NM]` (`3_000_000`), `[spatial.rs:DynTrack]`, `[spatial.rs:DynTrackId]`, `[spatial.rs:DynVia]`, `[spatial.rs:DynViaId]`: Mutable coarse bin-grid spatial index with LIFO slot recycling, generational query stamps, and history bitsets.
- **Static Narrowphase Legality (`[lib.rs:narrowphase]`)**:
  - `[narrowphase.rs:StaticBlocker]`, `[narrowphase.rs:NarrowphaseCounters]`.
  - `[narrowphase.rs:check_segment_static_counted]`, `[narrowphase.rs:check_segment_static]`, `[narrowphase.rs:is_segment_statically_legal]`, `[narrowphase.rs:check_via_static_counted]`, `[narrowphase.rs:check_via_static]`, `[narrowphase.rs:is_via_statically_legal]`, `[narrowphase.rs:has_same_net_tht_pad]`.
- **Geometry Inflation & Octilinear Primitives (`[lib.rs:inflation]`)**:
  - `[inflation.rs:DIRS8]`, `[inflation.rs:is_octilinear]`, `[inflation.rs:octilinear_distance_nm]`, `[inflation.rs:octilinear_doglegs]`.
  - `[inflation.rs:OctEnvelope]` (`from_pad`, `from_circle`, `from_rect`, `from_segment`, `from_convex_polygon`, `corners`, `unique_corners`, `bbox`, `contains_point`).
  - `[inflation.rs:OffsetSide]`, `[inflation.rs:polygon_signed_area_2x]`, `[inflation.rs:is_polygon_convex]`, `[inflation.rs:inflate_polygon_edges]`, `[inflation.rs:polygon_walkaround_vertices]`.
- **Pad Escapes & Escape Rails (`[lib.rs:escape]`, `[lib.rs:rails]`)**:
  - `[escape.rs:PadEscape]`, `[escape.rs:PadEscapeSet]`, `[escape.rs:compute_pad_escapes]`, `[escape.rs:compute_necked_fallback]`.
  - `[rails.rs:EscapeRails]`, `[rails.rs:LayerRails]`, `[rails.rs:emit_corridor_rail_hops]`, `[rails.rs:emit_pad_rail_hops]` (the `emit_*` functions are `pub` under `rails::`, not re-exported at crate root).
- **Pour Penalties (`[lib.rs:pour_penalties]`)**:
  - `[pour_penalties.rs:PourPenalties]` (`new`, `is_pour_cross_active`, `is_antipad_active`, `pour_cross_penalty_nm`, `antipad_web_penalty_nm`, `heap_bytes`), `[pour_penalties.rs:clip_segment_to_polygon]`, `[pour_penalties.rs:DEFAULT_POUR_CROSS_COST_FACTOR]` (`0.40`), `[pour_penalties.rs:DEFAULT_ANTIPAD_WEB_COST_NM]` (`375_000`).
- **Post-Routing Optimization (`[lib.rs:post_opt]`)**:
  - `[post_opt.rs:optimize_net]`, `[post_opt.rs:PostOptStats]`, `[post_opt.rs:PostOptConfig]`, `[post_opt.rs:NetRouteBundle]`, `[post_opt.rs:PostOptContext]`.
  - `[post_opt.rs:normalize_track_endpoints]`, `[post_opt.rs:are_collinear_same_direction]`, `[post_opt.rs:canonicalize_solution_with_verbatim]`, `[post_opt.rs:make_track]`, `[post_opt.rs:make_through_via]` (`make_track` and `make_through_via` are `pub` under `post_opt::`, not re-exported at crate root).
  - Constants: `[post_opt.rs:VIA_PROMOTION_ASTAR_MAX_POPS]` (`500`), `[post_opt.rs:TRACE_SPREAD_MAX_CAP_NM]` (`1_000_000`), `[post_opt.rs:TRACE_SPREAD_MIN_MOVE_NM]` (`10_000`).
- **Benchmark Harness (`[lib.rs:bench_support]`, `#[doc(hidden)]`)**:
  - `[bench_support.rs:ShapeKernelBench]`: Microbenchmark driver exposing `new`, `run_coarse_bin_grid_churn_and_query`, `run_narrowphase_segment_eval`, `run_astar_single_connection`, and `heap_bytes`.

## Invariants

- **Strict Validation & Layer Roles**: `[engine.rs:ShapeRouter::route_seeded]` validates `board.validate()?` and `seed.validate_layers(board)?` before constructing `ShapeEngine`. `[engine.rs:ShapeEngine::new]` never routes on `LayerRole::Jumper`, routes on `LayerRole::Power` only when `config.allow_power_layer_tracks || seed.allow_power_layer_tracks`, and always routes on `Signal`/`Mixed`.
- **Zero-Slack Static & Dynamic Legality**: `[narrowphase.rs:check_segment_static_counted]` and `[narrowphase.rs:check_via_static_counted]` enforce strict zero-slack checks (`actual < required`) in fixed short-circuit order: `check_segment_static_counted` checks (board margin, keepouts, pads, locked tracks, locked vias, locked zones), while `check_via_static_counted` checks (board margin, keepouts, drilled-pad drill overlap, pads, locked tracks, locked vias + overlapping-span drill overlap, locked zones). `[congestion.rs:PathFinderDynamicEvaluator::eval_via]` and `[astar.rs:StrictDynamicEvaluator::eval_via]` always hard-block overlapping-span via drill overlap (including same-net vias), while `PathFinderDynamicEvaluator` negotiates foreign copper clearance violations as `extra_cost_nm`.
- **Uninflated Copper Spatial Indices**: Both `[spatial.rs:StaticIndex::build_with_zones]` and `[spatial.rs:CoarseBinGrid]` store raw uninflated copper AABBs and expand query boxes at query time; `CoarseBinGrid::new` panics if `bin_size_nm <= 0`, and `insert_track`/`insert_via` panic if `layer_idx`/`hi_layer` is out of bounds. `CoarseBinGrid::query_tracks` and `query_vias` visit each live entity at most once per query using generational `u32` stamps.
- **Deterministic Ordering & Tie-Breaking**: `[astar.rs:HeapItem::cmp]` breaks ties by `(min f, max g, min node_idx)`; walkaround and via-in-pad escape points are deterministically sorted before evaluation; `[engine.rs:ordered_routable_nets]` sorts nets by `(half_perim, net.id)` and connects pads/components in deterministic Prim MST order (`[engine.rs:build_net_prim_order]`, `[engine.rs:prim_mst_component_order]`); `[engine.rs:ShapeEngine::run_pathfinder]` minimizes lexicographic `(conflict_count, unrouted_connections, total_wirelength_nm)` and preserves locked and verbatim seeded geometry via `[post_opt.rs:canonicalize_solution_with_verbatim]`.
- **Width-First Pad Escapes**: `[escape.rs:compute_pad_escapes]` tests full trace width first and only synthesizes necked stubs from `board.neckdown_width_ladder(net, pad)` on blocked layers when `max_neckdown_length > 0`; `[engine.rs:ShapeEngine::connect_component_to_tree]` and `connect_two_pad_escapes` always attempt full-width escapes before falling back to necked escapes.
- **History Bitset Synchronization**: `[congestion.rs:SparseHistoryMap::stamp_conflict_bbox]` increments each `(layer_idx, cx, cy)` cell at most once per iteration via `stamped_this_iter` and keeps `CoarseBinGrid`'s history bitset synchronized via `mark_rect_history` so `[congestion.rs:SparseHistoryMap::segment_history_cost]` and `via_history_cost` can safely short-circuit on unmarked bins.
- **Pour Priority Claiming & Antipad Cap**: `[pour_penalties.rs:PourPenalties::pour_cross_penalty_nm]` processes Signal/Mixed zones in `(Reverse(priority), zone_index)` order so higher-priority zones claim parametric `[t0, t1]` intervals first; `antipad_web_penalty_nm` evaluates only the highest-priority foreign Power-plane zone per layer and caps total penalty at `2 * antipad_web_cost_nm`.
- **Post-Optimization Legality & Anchor Preservation**: `[engine.rs:ShapeEngine::run_post_optimization]` skips nets with untouched `seeded_geometry` or remaining conflicts; `[post_opt.rs:optimize_net]` preserves `NetRouteBundle` 1-to-1 sync with `CoarseBinGrid`, never moves immutable anchors (`[post_opt.rs:compute_net_anchors]`), and gates all shortcuts, via-pair promotions, and trace spreads on strict legality (`[post_opt.rs:is_segment_fully_legal]`) and non-increasing pour penalty.
- **Benchmark Grid Restoration**: `[bench_support.rs:ShapeKernelBench::run_coarse_bin_grid_churn_and_query]` removes every inserted track and via in reverse (LIFO) order so the live copper set in `dyn_idx` is restored.

## Side Effects

- `[engine.rs:ShapeRouter::route_seeded]` reads the monotonic clock (`std::time::Instant::now`) to compute `RouteStats::elapsed_ms` and `ns/pop` metrics; no filesystem, network, environment, global-state, or stdio I/O occurs anywhere in `src/`.
- `[spatial.rs:CoarseBinGrid::query_tracks]` and `query_vias` mutate internal generational stamps (`cur_stamp`, `track_stamp`, `via_stamp`) during multi-bin queries, so callers pass `&mut CoarseBinGrid`.
- `[astar.rs:AstarScratch::clear_for_next_search]` clears all scratch buffers and soft-shrinks capacities to `ASTAR_SCRATCH_SOFT_SHRINK_CAP`; `[congestion.rs:SparseHistoryMap::stamp_conflict_bbox]` mutates `SparseHistoryMap` (and marks `CoarseBinGrid` history bitsets) in place; `[astar.rs:run_hybrid_c2_astar_with_trunks]`, `[congestion.rs:PathFinderDynamicEvaluator]`, `[narrowphase.rs:check_*_counted]`, `[escape.rs:compute_*]`, and `[post_opt.rs:optimize_net]` mutate caller-supplied scratch buffers, `CoarseBinGrid`, route bundles, and performance counters in place.

## Verification

- Run: `cargo test -p pcb-router-shape`
