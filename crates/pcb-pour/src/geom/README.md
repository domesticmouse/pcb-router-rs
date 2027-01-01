# `pcb-pour/src/geom`

## Overview
Submodules for `pcb-pour`'s exact-integer (`i64`) geometry engine: boolean operations and AABB broadphase culling ([`boolean.rs`](./boolean.rs)), outward-conservative obstacle clearance halos ([`halo.rs`](./halo.rs)), integer offsetting / board substrate insets / morphological opening / thermal-relief spokes ([`offset.rs`](./offset.rs)), deterministic Polylabel interior-point search ([`polylabel.rs`](./polylabel.rs)), and unit tests ([`tests.rs`](./tests.rs)). Re-exported to callers through [`../geom.rs`](../geom.rs) with zero breaking path changes.

## Interface
- [`boolean.rs:union_contours`](./boolean.rs), [`boolean.rs:union_shapes`](./boolean.rs), [`boolean.rs:union_shapes_and_contours`](./boolean.rs), [`boolean.rs:intersect_shapes`](./boolean.rs), [`boolean.rs:difference_shapes`](./boolean.rs), [`boolean.rs:difference_with_contours`](./boolean.rs) (`pub fn`, re-exported in [`../geom.rs`](../geom.rs)) and [`boolean.rs:IntBbox`](./boolean.rs), [`boolean.rs:union_all_shapes`](./boolean.rs) (`pub(crate)`, re-exported in [`../geom.rs`](../geom.rs)) — Exact integer polygon boolean sweeps and conservative inclusive AABB culling.
- [`halo.rs:circumscribed_circle`](./halo.rs), [`halo.rs:circumscribed_capsule`](./halo.rs), [`halo.rs:circumscribed_pad_halo_shapes`](./halo.rs), [`halo.rs:circumscribed_pad_halo`](./halo.rs), [`halo.rs:circumscribed_pad_drill_halo`](./halo.rs), [`halo.rs:circumscribed_track_halo`](./halo.rs), [`halo.rs:circumscribed_via_halo`](./halo.rs) (`pub fn`, re-exported in [`../geom.rs`](../geom.rs)) and [`halo.rs:push_pad_halo`](./halo.rs) (`pub(crate)`, re-exported in [`../geom.rs`](../geom.rs)) — Outward-conservative CCW obstacle/clearance halo generators covering all `PadShape` variants, drill barrels, and arbitrary pad rotations.
- [`offset.rs:offset_shapes_outward_conservative`](./offset.rs), [`offset.rs:offset_shapes_inward_conservative`](./offset.rs), [`offset.rs:board_substrate_inset`](./offset.rs), [`offset.rs:board_substrate_inset_by`](./offset.rs), [`offset.rs:morphological_opening`](./offset.rs), [`offset.rs:thermal_spokes_for_pad`](./offset.rs) (`pub fn`, re-exported in [`../geom.rs`](../geom.rs)) and [`offset.rs:default_thermal_spoke_angle_rad`](./offset.rs) (`pub(crate)`, re-exported in [`../geom.rs`](../geom.rs)) — Deterministic `MathMode::Integer` polygon offsets, board-edge/cutout substrate insets, morphological opening, and pad-aligned 4-spoke thermal relief geometry.
- [`polylabel.rs:max_margin_interior_point`](./polylabel.rs) (`pub fn`, re-exported in [`../geom.rs`](../geom.rs)) — Deterministic Polylabel quadtree search over `IntShapes<i64>` backed by `pcb_core::spatial::IndexedFilledPolygon`.
- [`tests.rs`](./tests.rs) — `#[cfg(test)]` unit-test suite covering coordinate bounds, `i_overlay` conversions, boolean operations, halos, offsets, thermal spokes, and Polylabel edge cases.

## Invariants
- [`boolean.rs:intersect_shapes`](./boolean.rs), [`boolean.rs:difference_shapes`](./boolean.rs), [`boolean.rs:difference_with_contours`](./boolean.rs): Use exact inclusive `IntBbox` culling so untouched/disjoint shapes bypass the sweep while preserving bit-identical output geometry under `overlay_options()` (`ContourDirection::CounterClockwise`, `ogc: true`, `min_output_area: 1`, `FillRule::NonZero`).
- [`halo.rs:circumscribed_circle`](./halo.rs), [`offset.rs:offset_shapes_outward_conservative`](./offset.rs), [`offset.rs:offset_shapes_inward_conservative`](./offset.rs), [`offset.rs:morphological_opening`](./offset.rs): Use `CIRCLE_SIDES = 32` (`ceil(r / cos(pi / 32)) + 16 nm`) in `MathMode::Integer` so integer-rounded chords never undercut exact Euclidean clearances; `board_substrate_inset_by` uses saturating arithmetic; `morphological_opening` intersects the eroded-then-dilated result with the original shapes so the output stays strictly inside the input.
- [`offset.rs:thermal_spokes_for_pad`](./offset.rs): Incorporates `pad.shape ∪ drill` (`ceil_half_i64(drill)`) reach for flashed THT pads and floors spoke width by `min_thickness`.
- [`polylabel.rs:max_margin_interior_point`](./polylabel.rs): Uses `width.min(height).max(side / 16)` grid seeding, `4_000` discovery pops while `best_dist <= 0.0`, and `400` refinement pops with `50 µm` precision early-out once `best_dist > 0.0`.

## Side Effects
- None

## Verification
- Run: `cargo test -p pcb-pour`
