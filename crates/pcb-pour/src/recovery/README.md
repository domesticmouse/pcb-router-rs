# `pcb-pour` Recovery Submodules (`crates/pcb-pour/src/recovery`)

## Overview
Sibling submodules backing [`recovery.rs`](../recovery.rs) for starved **Thermal Relief** recovery and the recovery unit test suite.

## Interface
- [`thermal.rs:count_thermal_relief_issues`](./thermal.rs) (`pub(crate)`, re-exported via [`recovery.rs`](../recovery.rs)): Counts partial spoke-resolution pads (`0 < resolved_spokes < required_spokes`) plus unstitched single-pad isolated thermal islands for a net.
- [`thermal.rs:thermal_spoke_corridors`](./thermal.rs) (`pub(super)`): Computes the 4 pad-aligned thermal-spoke corridor polygons for a pad and `ZoneOutline`.
- [`thermal.rs:recover_starved_thermals`](./thermal.rs) (`pub(crate)`, re-exported via [`recovery.rs`](../recovery.rs)): Targeted rip-up-and-reroute recovery for starved thermal pads, decomposed into `collect_thermal_corridors`, `find_corridor_blockers`, and `try_reroute_thermal_corridor` with `ThermalBaselines` regression guards.
- [`tests.rs`](./tests.rs) (`#[cfg(test)]`): Unit tests covering Tiers 1–3 connectivity recovery and starved thermal relief recovery.

## Invariants
- [`thermal.rs:recover_starved_thermals`](./thermal.rs): Never rips up `higher_priority_nets`, `locked_fanout_tracks`, or `locked_immutable_vias`, caps corridor blocker sets to `1..=4` foreign nets and outer rounds to `cur_starved.clamp(1, 4)`, triggers Phase C isolated-island stitching when rerouting exposes a stitchable island, and commits only when `after_starved < cur_starved` with zero connectivity or higher-priority starved-thermal regressions.

## Side Effects
- [`thermal.rs:recover_starved_thermals`](./thermal.rs): Mutates caller-supplied `rstate` (`tracks`, `vias`, `state`, `stats`) and invokes `inner.route_seeded_observed`, `rcx.pour.refill_for_changes`, and `crate::stitch::stitch_isolated_thermal_islands`. No external I/O or global state.

## Verification
- Run: `cargo test -p pcb-pour`
