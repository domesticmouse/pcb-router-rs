# pcb-router-shape

## Overview

Gridless shape-based continuous strictly-octilinear PCB router crate (`pcb-router-shape`) with PathFinder negotiated congestion, pour-aware penalties, and deterministic post-routing optimization. Depends on `pcb-core` and `rustc-hash`, with `pcb-drc`, `pcb-harness`, `pcb-io`, and `pcb-pour` as dev-dependencies (`[Cargo.toml]`).

## Subdirectories & Boundaries

- `src`: [src/README.md](./src/README.md) - Core library implementation (`ShapeRouter`, `ShapeConfig`, Hybrid C2 A*, PathFinder congestion/history, static/dynamic spatial indices, narrowphase legality, octilinear inflation, pad escapes, escape rails, pour penalties, post-optimization, and hidden benchmark support).
- `examples`: [examples/README.md](./examples/README.md) - Profiling example binary (`shape_profile`) that runs `ShapeRouter` (or `pcb_pour::PourPipeline`) against KiCad PCB fixtures and reports phase timings, heap usage, routing stats, and DRC metrics.
