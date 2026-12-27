# pcb-microbench

## Overview
Non-publishable workspace crate (`publish = false`) hosting isolated Tier 3 Criterion microbenchmarks for `pcb-router-rs` hot paths (`Cargo.toml` package `pcb-microbench`).

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Empty library crate root required by Cargo to host the crate's benchmark targets.
- `benches`: [./benches/README.md](./benches/README.md) - Five Criterion benchmark targets (`drc`, `grid_routing`, `pour`, `shape_routing`, `spatial_queries`) with `harness = false`.
