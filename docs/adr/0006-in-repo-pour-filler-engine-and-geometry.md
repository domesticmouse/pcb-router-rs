# In-Repo Pour Filler Engine and Conservative Geometry

Copper pour filling lives in a dedicated `crates/pcb-pour` crate backed by `i_overlay`'s exact `i64` integer engine (`MathMode::Integer`), using outward-conservative circumscribed obstacle halos, inward-conservative board-edge insets, and morphological opening (`min_thickness`) applied before **Thermal Relief** spoke union. This keeps `pcb-core` dependency-free and guarantees that generated **Filled Copper Zones** pass `pcb-drc` by construction while exposing **Dead Copper** islands for downstream ground stitching.

## Considered Options

- **`clipper2-rust` (`2.0.4`, `#![forbid(unsafe_code)]`, `BSL-1.0`):** Offers KiCad Clipper2 parity and zero transitive `unsafe`, but computes offset normals/arcs in `f64` (requiring default IEEE-754 rounding) and carries a smaller ecosystem and `BSL-1.0` license. Retained as the documented fallback if transitive `#![forbid(unsafe_code)]` is ever mandated.
- **`i_overlay` (`9.5.0`, `MIT OR Apache-2.0`, exact `i64` + `MathMode::Integer`) in `crates/pcb-pour` (chosen):** Native `i64` coordinates (`±2^62 nm`) with deterministic integer offsetting (`IntOutlineOffset` in [`crates/pcb-pour/src/geom.rs`](../../crates/pcb-pour/src/geom.rs)), direct `FilledPolygon { outer, holes }` output, and workspace lints (`unsafe_code = "forbid"`) preserved across all workspace crates.
- **Inscribed polygonization for circular obstacles:** Standard inscribed N-gons place chords slightly inside the true clearance circle, causing generated **Filled Copper Zones** to fail `pcb-drc` exact-Euclidean clearance checks. Circumscribed halos (`1 / cos(π/n)` + rounding margin) guarantee `actual >= required` by construction.
- **Post-spoke morphological opening:** Eroding and dilating by `min_thickness / 2` *after* unioning **Thermal Relief** spokes can degrade or detach spokes whose width equals `min_thickness`. Running morphological opening on the main pour *before* spoke union keeps spokes crisp while still pruning thin copper slivers.

## Consequences

- `crates/pcb-pour` ([`lib.rs`](../../crates/pcb-pour/src/lib.rs), [`filler.rs`](../../crates/pcb-pour/src/filler.rs), [`geom.rs`](../../crates/pcb-pour/src/geom.rs), [`connectivity.rs`](../../crates/pcb-pour/src/connectivity.rs)) validates all expanded coordinates against `±2^62 nm` upfront, returning `Result<PourResult, PourError>`, and extracts polygons with `ogc: true` and `min_output_area: 1`.
- Equal-priority same-net **Zone Outlines** merge only when all pour rule fields match (`MergeKey` in [`crates/pcb-pour/src/filler.rs`](../../crates/pcb-pour/src/filler.rs): `clearance`, `pad_connection`, `min_thickness`, `thermal_gap`, `thermal_bridge_width`, and `island_removal`); otherwise each fill group emits its own `FilledZone` with `clearance: Some(zone.clearance)` so `pcb-drc` never checks a tighter-clearance zone against a looser clearance and distinct pour rules never bleed across merged zones.
- `PourResult` exposes `dead_copper: Vec<DeadCopperIsland>` (both pruned and retained unconnected islands) so downstream 2-layer ground-stitching passes can target disconnected islands directly without re-running connectivity analysis.
- See Wayfinder decision ticket [#111](https://github.com/domesticmouse/pcb-router-rs/issues/111) and [docs/research/rust-polygon-boolean-crates.md](../research/rust-polygon-boolean-crates.md).
