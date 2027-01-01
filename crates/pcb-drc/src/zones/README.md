# `pcb-drc` Filled-Zone Diagnostics (`crates/pcb-drc/src/zones`)

## Overview
Sibling submodules backing [`zones.rs`](../zones.rs) for specialized filled-copper-zone and full-copper DFM/EMC checks: full-copper `i_overlay` **Copper Sliver** detection, zero-dependency mid-gap **Starved Thermal Relief** verification, adjacent **Reference Plane** void / **Split Plane** crossing diagnostics, and the zone DRC unit test suite.

## Interface
- [`slivers.rs:check_copper_slivers`](./slivers.rs) (`pub(crate)`, re-exported via [`zones.rs`](../zones.rs)): Full-copper per-layer `i_overlay` union and KiCad 10-parity convex outward tip sliver check (`angle < 20.0°`, chord `> 0.08 mm`, vertex-skip `L_inf >= 0.0008 mm`).
- [`starved_thermals.rs:check_starved_thermals`](./starved_thermals.rs) (`pub(super)`): Mid-gap `PadOffsetRing` spoke-counting check emitting `ViolationKind::StarvedThermal` when `0 < resolved_spokes < required`.
- [`reference_planes.rs:check_reference_planes`](./reference_planes.rs) (`pub(super)`): Adjacent poured **Reference Plane** return-path check emitting `ViolationKind::ReferencePlaneVoid` (with via **Anti-Pad** exemption) and `ViolationKind::ReferencePlaneSplitCrossing` (via `SplitRunDsu` over connected signal segments).
- [`tests.rs`](./tests.rs) (`#[cfg(test)]`): Comprehensive unit tests covering zone clearances, keepouts, board-edge margins, copper slivers, starved thermals, and reference-plane diagnostics.

## Invariants
- [`slivers.rs:check_copper_slivers`](./slivers.rs): Unions all valid-layer copper (filled zones, tracks, pads, flashed vias, and **Copper Graphics**) with `ogc: true` and `min_output_area: 1` (excluding **Keyhole Seam** artifacts) and checks contours with `len() > 5`.
- [`starved_thermals.rs:check_starved_thermals`](./starved_thermals.rs): Resolves winning `ZoneOutline` precedence in `(Reverse(priority), zone_index)` order matching `pcb-pour`, exempts pads with a direct same-net track on the layer, and matches `kicad-cli 10.0.1` by flagging only partial connections (`0 < resolved < required`).
- [`reference_planes.rs:check_reference_planes`](./reference_planes.rs): Considers only `FilledZoneKind::Pour` coverage (excluding **Teardrops**), maps each layer to its nearest other poured layer (`|idx_a - idx_b|`, breaking ties by `LayerRole::Power` then below-layer), and requires contiguous covered runs `>= 2.0 mm` on each side of a **Split Plane** boundary.

## Side Effects
- [`slivers.rs:check_copper_slivers`](./slivers.rs), [`starved_thermals.rs:check_starved_thermals`](./starved_thermals.rs), [`reference_planes.rs:check_reference_planes`](./reference_planes.rs): Append `DrcViolation` entries to caller-supplied `violations: &mut Vec<DrcViolation>`. No external I/O or global state.

## Verification
- Run: `cargo test -p pcb-drc`
