# pcb-pour

## Overview
Exact-integer copper pour filler and pour-aware routing pipeline crate for `pcb-router-rs`. Provides standalone zone filling (`fill_zones`, `fill_solution_zones`), public exact-integer geometry primitives (`geom`), and `Router` wrappers (`PourPipeline`, `PostPourRouter`) that integrate pre-route inner-plane fanout, cross-layer pour stitching, 3-tier stranded-pad recovery, and optional EMI stitching.

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Core `pcb-pour` crate implementation: exact-integer copper pour filling, geometry helpers, connectivity/dead-copper pruning, plane fanout, pour stitching, 3-tier connectivity recovery, EMI stitching, and pipeline wrappers.
