# `pcb-core`

## Overview
Zero-dependency Rust library crate providing the core PCB domain model, canonical copper stackup layer color palette, exact integer nanometer geometry, static 2D BVH spatial indexing, distance/margin/overlap kernels, board validation, seeding helpers, opt-in routing observation and cooperative cancellation, native/`wasm32` monotonic telemetry timing, and pluggable `Router` / `SeededRouter` traits for the `pcb-router-rs` workspace.

## Subdirectories & Boundaries
- [`Cargo.toml`](./Cargo.toml) - Crate manifest (`pcb-core`, zero runtime dependencies; `proptest` dev-only).
- [`src`](./src/README.md) - Core library implementation: domain model (`board` -> [`board/`](./src/board/README.md), `ids`, `units`, `solution`), stackup layer color palette (`color`), shared electrical connectivity (`connectivity.rs`), pairwise legality (`legality.rs`), analytic polygonization (`polygonize.rs`), exact integer geometry (`geom`), spatial BVH (`spatial`), distance/margin/overlap facade (`distance` -> [`distance/`](./src/distance/README.md)), opt-in routing observation (`observe`), native/`wasm32` monotonic telemetry timer (`time`), seeding helpers (`seed`), and `Router` / `SeededRouter` traits (`router`).
- `tests/` - Integration and property-based geometry test suites: [`tests/distance.rs`](./tests/distance.rs) and [`tests/proptest_geometry.rs`](./tests/proptest_geometry.rs).
