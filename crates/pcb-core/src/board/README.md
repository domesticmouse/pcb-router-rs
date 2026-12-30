# `pcb-core/src/board`

## Overview
Submodules for the `pcb-core` board domain model: copper stackup and entity types ([`types.rs`](./types.rs)), structural board validation and error reporting ([`validate.rs`](./validate.rs)), fluent programmatic board construction ([`builder.rs`](./builder.rs)), and unit tests ([`tests.rs`](./tests.rs)). Re-exported to callers through [`../board.rs`](../board.rs) with zero breaking path changes.

## Interface
- [`types.rs:LayerRole`](./types.rs), [`types.rs:Layer`](./types.rs) (`new`, `with_role`), [`types.rs:LayerSet`](./types.rs) (`contains`, `intersects`), [`types.rs:Net`](./types.rs) (`new`), [`types.rs:PadShape`](./types.rs) (`bbox`, `rotated_bbox`, `max_extent`, `min_extent`, `bounding_radius_nm`), [`types.rs:Pad`](./types.rs) (`is_smd`, `rotation_deg`, `rotation_rad`, `bbox`), [`types.rs:KeepoutRestrictions`](./types.rs) (`ALL`, `any`), [`types.rs:Keepout`](./types.rs), [`types.rs:PadConnection`](./types.rs), [`types.rs:IslandRemoval`](./types.rs), [`types.rs:ZoneOutline`](./types.rs) (`DEFAULT_CLEARANCE`, `DEFAULT_MIN_THICKNESS`, `DEFAULT_THERMAL_GAP`, `DEFAULT_THERMAL_BRIDGE_WIDTH`, `new`), [`types.rs:DesignRules`](./types.rs) (`effective_min_trace_width`, `effective_min_clearance`, `effective_min_via_diameter`, `effective_min_via_drill`, `effective_min_via_annular_ring`) — Board domain entities and DRC/routing rule structs.
- [`validate.rs:BoardValidationError`](./validate.rs) (`Display`, `std::error::Error`) and [`validate.rs:Board::validate`](./validate.rs) — Linear-time fail-fast structural validator and private validation helpers (`validate_layer_set`, `validate_polygon`, `validate_pad_shape`).
- [`builder.rs:BoardBuilder`](./builder.rs) (`new`, `outline_polygon`, `add_cutout`, `layers`, `custom_layers`, `rules`, `add_net`, `add_net_with_rules`, `add_pad`, `add_smd_circle_pad`, `add_smd_rect_pad`, `add_tht_pad`, `add_keepout`, `add_keepout_with_restrictions`, `add_polygon_keepout`, `add_polygon_keepout_with_restrictions`, `add_zone`, `add_zone_outline`, `build`) — Fluent builder for constructing synthetic or programmatic `Board` fixtures.
- [`tests.rs`](./tests.rs) — `#[cfg(test)]` unit-test suite covering board construction, rule resolution, neckdown width ladders, geometry helpers, and validation invariants.

## Invariants
- [`types.rs:PadShape::rotated_bbox`](./types.rs) Normalizes `rotation_mdeg` via `rem_euclid(360_000)` and preserves exact unrotated/swapped bounding boxes for cardinal rotations (`0`, `90_000`, `180_000`, `270_000` mdeg); [`types.rs:DesignRules::effective_min_via_annular_ring`](./types.rs) falls back to `(via_diameter - via_drill) / 2` clamped to `Nm::ZERO` when non-positive.
- [`validate.rs:Board::validate`](./validate.rs) Enforces `1..=255` unique strictly increasing `LayerId`s; positive outline enclosing `outline_polygon`; non-degenerate `outline_polygon`, `cutouts`, keepout polygons, and zone outlines; valid global/net/zone rules (`via_drill < via_diameter`, DRC floors bounded by routing targets, annular ring satisfied, inherited `rules.min_trace_width <= net.trace_width` when `net.min_trace_width` is `None`); unique `NetId`s/`PadId`s; valid net and non-empty layer references; pad positions inside `outline` bbox (per ADR-0001), valid `PadShape` (`RoundRect` `corner_radius <= min(width, height) / 2`), positive drill, and `rotation_mdeg` in `0..360_000`; and keepouts with `restrictions.any() == true`.
- [`builder.rs:BoardBuilder::add_pad`](./builder.rs) Assigns sequential 1-based `NetId`s/`PadId`s and normalizes `rotation_mdeg` via `rem_euclid(360_000)`; [`builder.rs:BoardBuilder::add_polygon_keepout_with_restrictions`](./builder.rs) omits keepouts with no bbox and clears `polygon` to `None` when axis-aligned within `1_000` nm.

## Side Effects
- None

## Verification
- Run: `cargo test -p pcb-core`
