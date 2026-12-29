# crates

## Overview

Workspace crates for `pcb-router-rs`, organized into the core domain model, in-memory routing timeline, independent DRC verifier, KiCad I/O importer, SVG visualizer, copper-pour engine, grid and shape-based routing engines, TDD test harness, static evidence site generator, isolated Criterion microbenchmarks, and the excluded platform crates (`pcb-ui`, `pcb-ui-egui`, and `pcb-wasm`).

## Subdirectories & Boundaries

- `pcb-core`: [./pcb-core/README.md](./pcb-core/README.md) - Zero-dependency core PCB domain model (`Board`, `RoutingSolution`, `Router`/`SeededRouter` traits, `RouteObserver`/`RouteEvent`/`RoutePhase`), canonical copper stackup color palette (`color`: `stackup_layer_color`, `layer_color`, `LAYER_COLOR_*`), native/`wasm32` monotonic telemetry timer (`time`: `ElapsedTimer`, `duration_to_ms`, `register_wasm_clock`), exact `i64`/`i128` nanometer geometry, BVH spatial indices, distance/margin/overlap kernels, validation, and seeding helpers.
- `pcb-trace`: [./pcb-trace/README.md](./pcb-trace/README.md) - `std`-only in-memory indexed routing timeline (`TimelineStore`), owned `FrameSnapshot` seeking, per-zone pour deduplication, `EventMeta` label formatting, and `RecordingObserver`.
- `pcb-drc`: [./pcb-drc/README.md](./pcb-drc/README.md) - Independent continuous-geometry DRC checker, filled-zone validator, union-find electrical connectivity verifier, dead-copper detector, stitching-via classifier, and routing metrics calculator.
- `pcb-io`: [./pcb-io/README.md](./pcb-io/README.md) - KiCad 6–10 `.kicad_pcb` / `.kicad_pro` board and reference-routing importer with a zero-copy iterative S-expression parser.
- `pcb-svg`: [./pcb-svg/README.md](./pcb-svg/README.md) - Standalone dark-theme SVG renderer for boards, copper layers, filled zones, pads, vias, ratsnest links, debug overlays, and DRC violations (re-exporting the stackup layer color palette from `pcb-core`).
- `pcb-pour`: [./pcb-pour/README.md](./pcb-pour/README.md) - Exact-integer copper pour filler (`i_overlay`), dead-copper pruner, inner-plane SMD fanout, cross-layer pour stitching, 3-tier stranded-pad recovery, optional EMI stitching, and `PourPipeline` / `PostPourRouter` wrappers.
- `pcb-router-grid`: [./pcb-router-grid/README.md](./pcb-router-grid/README.md) - Multi-layer octilinear grid A* routing engine (`GridRouter`) with PathFinder negotiated congestion, Euclidean clearance halos, neckdown, and pour-aware penalties.
- `pcb-router-shape`: [./pcb-router-shape/README.md](./pcb-router-shape/README.md) - Gridless continuous strictly-octilinear routing engine (`ShapeRouter`) with Hybrid C2 A*, PathFinder negotiated congestion, uninflated R-tree/coarse-bin spatial indices, zero-slack narrowphase legality, escape rails, and post-routing optimization.
- `pcb-harness`: [./pcb-harness/README.md](./pcb-harness/README.md) - Reusable TDD scenario ladder (9 core + 6 pour scenarios), KiCad fixture runner and reference comparator, DRC assertions, and SVG/HTML gallery emitter.
- `pcb-bench`: [./pcb-bench/README.md](./pcb-bench/README.md) - Static evidence site generator CLI emitting `metrics.json`, Askama-rendered `index.html`, `.nojekyll`, and SVG comparisons for GitHub Pages.
- `pcb-microbench`: [./pcb-microbench/README.md](./pcb-microbench/README.md) - Non-publishable crate hosting isolated Tier 3 Criterion microbenchmarks for DRC, grid routing, shape routing/kernels, copper pours, and spatial queries.
- `pcb-ui` (excluded from workspace): [./pcb-ui/README.md](./pcb-ui/README.md) - Interactive GPUI-Kit macOS desktop PCB viewer and live scrubbable routing timeline (`cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`).
- `pcb-ui-egui` (excluded from workspace): [./pcb-ui-egui/README.md](./pcb-ui-egui/README.md) - Stock `eframe`/`egui` comparison macOS desktop PCB viewer and live scrubbable routing timeline (`cargo run --release --manifest-path crates/pcb-ui-egui/Cargo.toml`).
- `pcb-wasm` (excluded from workspace): [./pcb-wasm/README.md](./pcb-wasm/README.md) - WebAssembly (`wasm-bindgen`) Web Worker bridge providing KiCad board parsing, `earcutr` polygon triangulation, `serde`-free WebGL2 SDF/mesh binary encoding, and throttled live routing sessions for `web/`.
