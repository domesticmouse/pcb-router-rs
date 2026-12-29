# pcb-microbench

## Overview
Non-publishable workspace crate (`publish = false`) hosting isolated Tier 3 Criterion microbenchmarks for `pcb-router-rs` hot paths ([`Cargo.toml`](./Cargo.toml) package `pcb-microbench`).

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Empty library crate root ([`lib.rs`](./src/lib.rs)) required by Cargo to host the crate's benchmark targets.
- `benches`: [./benches/README.md](./benches/README.md) - Five Criterion benchmark targets ([`drc.rs`](./benches/drc.rs), [`grid_routing.rs`](./benches/grid_routing.rs), [`pour.rs`](./benches/pour.rs), [`shape_routing.rs`](./benches/shape_routing.rs), [`spatial_queries.rs`](./benches/spatial_queries.rs)) with `harness = false`.
