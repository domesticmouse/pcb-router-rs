# pcb-microbench/benches

## Overview
Isolated Tier 3 Criterion microbenchmark suites measuring hot paths across DRC checking, grid routing, shape routing (end-to-end and kernel benchmarks), copper pour zone filling, and spatial geometry queries (`AabbTree` and `IndexedPolygon`).

## Interface
- [`drc.rs:bench_check_drc`](./drc.rs) — Criterion group `drc` ([`drc.rs:criterion_main`](./drc.rs)) benchmarking `check_drc_four_layer_crossbar` and `check_drc_four_layer_split_power_plane_poured` (`[[bench]] name = "drc"`, `harness = false`).
- [`grid_routing.rs:bench_grid_routing`](./grid_routing.rs) — Criterion group `grid_routing` ([`grid_routing.rs:criterion_main`](./grid_routing.rs)) benchmarking `parallel_bus` and `four_layer_crossbar` (`[[bench]] name = "grid_routing"`, `harness = false`).
- [`pour.rs:bench_fill_zones`](./pour.rs) — Criterion group `pour` benchmarking `fill_zones_single_layer_thermals` and `fill_zones_four_layer_split_power_plane` on `PourPipeline`'s deferred-net routed state (`[[bench]] name = "pour"`, `harness = false`).
- [`pour.rs:bench_pour_pipeline`](./pour.rs) — Criterion group `pour_pipeline` ([`pour.rs:criterion_main`](./pour.rs)) benchmarking `grid/single_layer_thermals`, `grid/four_layer_split_power_plane`, `shape/single_layer_thermals`, and `shape/four_layer_split_power_plane` end-to-end via `PourPipeline<GridRouter>` and `PourPipeline<ShapeRouter>`.
- [`shape_routing.rs:bench_shape_kernels`](./shape_routing.rs) — Criterion group `shape_kernels` benchmarking `coarse_bin_grid_churn_and_query`, `narrowphase_segment_eval`, and `astar_single_connection` for both `drum_sequencer` and `combined_unit`.
- [`shape_routing.rs:bench_shape_routing`](./shape_routing.rs) — Criterion group `shape_routing` ([`shape_routing.rs:criterion_main`](./shape_routing.rs)) benchmarking `parallel_bus` and `four_layer_crossbar` (`[[bench]] name = "shape_routing"`, `harness = false`).
- [`spatial_queries.rs:bench_aabb_tree`](./spatial_queries.rs) — Criterion group `aabb_tree` benchmarking `build_2000` and `query_2000_x250`.
- [`spatial_queries.rs:bench_indexed_polygon`](./spatial_queries.rs) — Criterion group `indexed_polygon` ([`spatial_queries.rs:criterion_main`](./spatial_queries.rs)) benchmarking `build_1024`, `contains_point_1024_x64`, and `query_edges_1024_x64` (`[[bench]] name = "spatial_queries"`, `harness = false`).

## Invariants
- [`drc.rs:bench_check_drc`](./drc.rs) — Builds the poured fixture via `PourPipeline::new(GridRouter::default())` and panics via `expect` if routing `four_layer_crossbar` or routing/pouring `four_layer_split_power_plane` fails.
- [`grid_routing.rs:bench_grid_routing`](./grid_routing.rs) — Disables debug overlay (`emit_debug_overlay: false`), caps Criterion `sample_size(20)`, and panics via `expect` if `parallel_bus` or `four_layer_crossbar` fails to route.
- [`pour.rs:bench_fill_zones`](./pour.rs) and [`pour.rs:bench_pour_pipeline`](./pour.rs) — Disable debug overlay (`emit_debug_overlay: false`), cap `pour_pipeline` Criterion `sample_size(20)`, and panic via `expect` if `PourPipeline` or `fill_zones` fails on `single_layer_pour_thermals` or `four_layer_split_power_plane`.
- [`shape_routing.rs:workspace_kicad_fixture`](./shape_routing.rs) — Requires `../../fixtures/kicad/<name>.kicad_pcb` relative to compile-time `CARGO_MANIFEST_DIR` to exist and load successfully, otherwise panics.
- [`shape_routing.rs:bench_shape_kernels`](./shape_routing.rs) — Panics via `expect` if `ShapeKernelBench::new` fails for `drum_sequencer` or `combined_unit`.
- [`shape_routing.rs:bench_shape_routing`](./shape_routing.rs) — Disables debug overlay (`emit_debug_overlay: false`), caps Criterion `sample_size(20)`, and panics via `expect` if `parallel_bus` or `four_layer_crossbar` fails to route.
- [`spatial_queries.rs:bench_aabb_tree`](./spatial_queries.rs) — Uses fixed synthetic geometry of `COLS = 50` by `ROWS = 40` (2,000 `AabbEntry` boxes) and 250 query windows (`step_by(4)` rows, `step_by(2)` cols).
- [`spatial_queries.rs:bench_indexed_polygon`](./spatial_queries.rs) — Uses a fixed 1,024-vertex circle polygon (`radius_mm = 40.0` centered at `(50.0, 50.0)`) with 64 grid query points and 64 perimeter edge windows.

## Side Effects
- [`shape_routing.rs:workspace_kicad_fixture`](./shape_routing.rs) — Reads KiCad PCB fixture files (`drum_sequencer.kicad_pcb`, `combined_unit.kicad_pcb`) from disk relative to `CARGO_MANIFEST_DIR` via `load_kicad_pcb_file`.
- [`drc.rs:criterion_main`](./drc.rs), [`grid_routing.rs:criterion_main`](./grid_routing.rs), [`pour.rs:criterion_main`](./pour.rs), [`shape_routing.rs:criterion_main`](./shape_routing.rs), and [`spatial_queries.rs:criterion_main`](./spatial_queries.rs) — Invoke the Criterion benchmark runner harness, writing console output and benchmark report artifacts under `target/criterion`.

## Verification
- Run: `cargo bench -p pcb-microbench --no-run`
