# pcb-router-grid

## Overview
Workspace crate providing `pcb-router-grid`, an octilinear multi-layer grid A* PCB router with PathFinder negotiated congestion, seeded fixed-copper/plane-trunk routing, per-net clearance/width rules, and copper-pour / anti-pad web penalties ([`Cargo.toml`](./Cargo.toml)). Depends on `pcb-core` (with `pcb-harness` and `pcb-trace` as dev-dependencies). Verification: `cargo test -p pcb-router-grid` (workspace: `cargo test`).

## Subdirectories & Boundaries
- `src`: [src/README.md](./src/README.md) - Public `GridConfig` / `GridRouter` (`Router` and `SeededRouter` implementations) and the crate-internal PathFinder grid A* engine (`grid`, `astar`, `obstacles`, `seed`, `pour_penalties`, `emit`).
- `tests`: [./tests/](./tests/) - Integration tests covering routing, seeded fixed-copper/plane-trunk behavior, observer streaming/cancellation, and benchmark harness suites ([`harness.rs`](./tests/harness.rs), [`observe.rs`](./tests/observe.rs), [`routing.rs`](./tests/routing.rs), [`seeded.rs`](./tests/seeded.rs)).
