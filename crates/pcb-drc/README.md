# `pcb-drc`

## Overview
Independent Design Rule Check (DRC), electrical connectivity verification, dead-copper detection, stitching-via classification, and routing metrics crate for `pcb-router-rs`.

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Core DRC engine (`check_drc`), geometric checks (`checks.rs`, `zones.rs`), per-net/zone spatial indexing (`spatial.rs`), and electrical connectivity / stitching-via analysis (`connectivity.rs`).
