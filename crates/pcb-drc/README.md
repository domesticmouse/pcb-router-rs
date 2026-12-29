# `pcb-drc`

## Overview
Independent Design Rule Check (DRC), electrical connectivity verification, dead-copper detection, stitching-via classification, and routing metrics crate for `pcb-router-rs`.

## Subdirectories & Boundaries
- [`Cargo.toml`](./Cargo.toml) - Crate manifest (`pcb-drc`, depending on `pcb-core` and `rustc-hash`).
- `src`: [./src/README.md](./src/README.md) - Core DRC engine (`check_drc`), geometric checks (`checks.rs`, `zones.rs`), per-net/zone spatial indexing (`spatial.rs`), and electrical connectivity / stitching-via analysis (`connectivity.rs`).
- `tests/` - Integration and geometric-oracle verification suite: [`tests/drc_and_oracle.rs`](./tests/drc_and_oracle.rs).
