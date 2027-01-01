# pcb-pour

## Overview
Exact-integer copper pour filler and pour-aware routing pipeline crate for `pcb-router-rs` ([`Cargo.toml`](./Cargo.toml)). Provides standalone zone filling (`fill_zones`, `fill_solution_zones`), public exact-integer geometry primitives (`geom`), and `Router` wrappers (`PourPipeline`, `PostPourRouter`) that integrate pre-route inner-plane fanout, cross-layer pour stitching, 3-tier stranded-pad recovery, and EMI stitching (default-on return-path vias and sparse-board stitching floor, plus opt-in via fence and periodic grid).

- **Features ([`Cargo.toml`](./Cargo.toml))**: `default = ["parallel"]`, `parallel = ["dep:rayon"]` (disabling `default-features` compiles cleanly for single-threaded / `wasm32` targets without Rayon).
- **Dependencies**: `pcb-core`, `i_overlay`, `rayon` (optional, behind `parallel`), `rustc-hash`, `serde`, `thiserror` (dev-dependencies: `pcb-drc`, `pcb-harness`, `pcb-io`, `pcb-router-grid`, `pcb-trace`, `proptest`, `serde_json`).

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Core `pcb-pour` crate implementation: exact-integer copper pour filling, geometry helpers, connectivity/dead-copper pruning, plane fanout, pour stitching, 3-tier connectivity recovery, EMI stitching, and pipeline wrappers.
- `tests`: [./tests/](./tests/) - Integration and property-based tests ([`geometry.rs`](./tests/geometry.rs), [`observe.rs`](./tests/observe.rs), [`pipeline.rs`](./tests/pipeline.rs), [`proptest_pour.rs`](./tests/proptest_pour.rs), [`scenarios.rs`](./tests/scenarios.rs)).
