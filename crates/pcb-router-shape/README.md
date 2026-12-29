# pcb-router-shape

## Overview

Gridless shape-based continuous strictly-octilinear PCB router crate (`pcb-router-shape`) with PathFinder negotiated congestion, pour-aware penalties, and deterministic post-routing optimization. Depends on `pcb-core` and `rustc-hash`, with `pcb-drc`, `pcb-harness`, `pcb-io`, `pcb-pour`, and `pcb-trace` as dev-dependencies ([`Cargo.toml`](./Cargo.toml)).

## Subdirectories & Boundaries

- `src`: [src/README.md](./src/README.md) - Core library implementation (`ShapeRouter`, `ShapeConfig`, Hybrid C2 A*, PathFinder congestion/history, static/dynamic spatial indices, narrowphase legality, octilinear inflation, pad escapes, escape rails, pour penalties, post-optimization, and hidden benchmark support).
- `examples`: [examples/README.md](./examples/README.md) - Profiling example binary ([`shape_profile.rs`](./examples/shape_profile.rs)) that runs `ShapeRouter` (or `pcb_pour::PourPipeline`) against KiCad PCB fixtures and reports phase timings, heap usage, routing stats, solution digest, and DRC metrics.
- `tests`: [./tests/](./tests/) - Integration tests covering harness benchmarks, observer streaming/cancellation, and Slices 3–6 ([`harness.rs`](./tests/harness.rs), [`observe.rs`](./tests/observe.rs), [`slice3_integration.rs`](./tests/slice3_integration.rs), [`slice4_integration.rs`](./tests/slice4_integration.rs), [`slice5_seeded_pour.rs`](./tests/slice5_seeded_pour.rs), [`slice6_post_opt.rs`](./tests/slice6_post_opt.rs)).
