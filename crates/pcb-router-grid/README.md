# pcb-router-grid

## Overview
Workspace crate providing `pcb-router-grid`, an octilinear multi-layer grid A* PCB router with PathFinder negotiated congestion, seeded fixed-copper/plane-trunk routing, per-net clearance/width rules, and copper-pour / anti-pad web penalties. Depends on `pcb-core` (with `pcb-harness` as a dev-dependency). Verification: `cargo test -p pcb-router-grid` (workspace: `cargo test`).

## Subdirectories & Boundaries
- `src`: [src/README.md](./src/README.md) - Public `GridConfig` / `GridRouter` (`Router` and `SeededRouter` implementations) and the crate-internal PathFinder grid A* engine (`grid`, `astar`, `obstacles`, `seed`, `pour_penalties`, `emit`).
