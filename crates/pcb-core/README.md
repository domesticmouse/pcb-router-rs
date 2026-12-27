# `pcb-core`

## Overview
Zero-dependency Rust library crate providing the core PCB domain model, exact integer nanometer geometry, static 2D BVH spatial indexing, distance/margin/overlap kernels, board validation, seeding helpers, and pluggable `Router` / `SeededRouter` traits for the `pcb-router-rs` workspace.

## Subdirectories & Boundaries
- [`src`](./src/README.md) - Core library implementation: domain model (`board`, `ids`, `units`, `solution`), exact integer geometry (`geom`), spatial BVH (`spatial`), distance/margin/overlap facade (`distance` -> [`distance/`](./src/distance/README.md)), seeding helpers (`seed`), and `Router` / `SeededRouter` traits (`router`).
