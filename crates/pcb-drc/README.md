# `pcb-drc`

## Overview
Independent Design Rule Check (DRC), electrical connectivity verification, dead-copper detection, stitching-via classification, and routing metrics crate for `pcb-router-rs`.

## Subdirectories & Boundaries
- [`Cargo.toml`](./Cargo.toml) - Crate manifest (`pcb-drc`, depending on `pcb-core`, `rustc-hash`, and `i_overlay`; `proptest` dev-only).
- `src`: [./src/README.md](./src/README.md) - Core DRC engine (`check_drc`), geometric checks (`checks.rs`, `zones.rs`, [`zones/`](./src/zones/README.md)), per-net/zone spatial indexing (`spatial.rs`), and electrical connectivity / stitching-via analysis (`connectivity.rs`).
- `tests/` - Integration, geometric-oracle, and property-based verification suites: [`tests/drc_and_oracle.rs`](./tests/drc_and_oracle.rs), [`tests/proptest_drc.rs`](./tests/proptest_drc.rs), and shared helpers in `tests/common/`.
