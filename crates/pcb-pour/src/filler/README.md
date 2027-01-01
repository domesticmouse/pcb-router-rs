# `pcb-pour` Zone Filler Submodules (`crates/pcb-pour/src/filler`)

## Overview
Sibling submodules backing [`filler.rs`](../filler.rs) for **Thermal Relief** spoke resolution, pre-union isolated thermal island detection, and the zone-filler unit test suite.

## Interface
- [`thermals.rs:resolve_thermal_spokes`](./thermals.rs), [`thermals.rs:collect_isolated_thermal_islands`](./thermals.rs), [`thermals.rs:pad_spoke_tip_radii`](./thermals.rs) (`pub(super)`): Pre-clips `legal_region` and `main_pour` against the union of thermal spoke windows, opens clipped spokes for `min_thickness - 4 nm`, validates pad-core and outer-pour tip bridging (using `pad_spoke_tip_radii`), detects `StarvedThermalPad` and `IsolatedThermalIsland` diagnostics (`collect_isolated_thermal_islands`), and unions surviving spokes into `main_pour`.
- [`thermals.rs:ThermalGroupGeometry`](./thermals.rs), [`thermals.rs:ThermalSpokeOutcome`](./thermals.rs) (`pub(super)`): Parameter and return structs for thermal spoke resolution.
- [`tests.rs`](./tests.rs) (`#[cfg(test)]`): Comprehensive unit tests covering zone validation, priority merging, obstacle clearance subtraction, thermal reliefs, isolated thermal islands, and `PourContext`/`PourState` incremental refilling.

## Invariants
- [`thermals.rs:resolve_thermal_spokes`](./thermals.rs): Spoke opening uses `Nm(group.min_thickness.0.saturating_sub(4))` to absorb ±1 nm integer rounding on 45° spokes while severing pinched spokes; `collect_isolated_thermal_islands` runs strictly *before* `union_shapes(&main_pour, &valid_spoke_shapes)` and gates emission on `non_isolated_spokes < required_spokes` (mirroring KiCad 10's `starved_thermal` check).

## Verification
- Run: `cargo test -p pcb-pour`
