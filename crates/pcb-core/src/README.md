# `pcb-core/src`

## Overview
Core PCB domain model, exact integer nanometer geometry, static 2D BVH spatial indexing, distance/margin/overlap query facade, board validation, seeding helpers, and pluggable routing trait definitions for the `pcb-core` crate. Has zero runtime dependencies (`proptest` is dev-only).

## Interface
- `[lib.rs:pub mod board, distance, geom, ids, router, seed, solution, spatial, units]` Crate root (`#![warn(missing_docs)]`) exposing all modules and re-exporting core types from `board`, `geom`, `ids`, `router`, `seed`, `solution`, and `units`.
- `[ids.rs:LayerId]`, `[ids.rs:NetId]`, `[ids.rs:PadId]` `Copy`/`Ord`/`Hash` identifier newtypes (`LayerId(u8)` with `TOP`/`BOTTOM`, `NetId(u32)`, `PadId(u32)`).
- `[units.rs:Nm]` `i64` nanometer unit with constants `ZERO`, `NM_PER_UM`, `NM_PER_MM`, `NM_PER_MIL`, constructors (`from_nm`, `from_um`, `from_mm`, `from_mils`), accessors (`as_nm`, `as_mm`, `abs`, `half`, `half_f64`), and arithmetic operators.
- `[geom.rs:Point]`, `[geom.rs:orient2d]`, `[geom.rs:Rect]`, `[geom.rs:Segment]`, `[geom.rs:Polygon]` Exact integer 2D geometry primitives with `i128` squared distance, orientation determinant, shoelace area, axis-aligned rectangle detection, and point-in-polygon tests.
- `[board.rs:Board]`, `[board.rs:BoardBuilder]`, `[board.rs:BoardValidationError]` Board aggregate, fluent builder, effective rule/neckdown/clearance resolvers (`effective_trace_width`, `effective_min_trace_width`, `neckdown_width_ladder`, `effective_clearance`), substrate containment (`contains_point`), and full structural validator (`Board::validate`).
- `[board.rs:LayerRole]`, `[board.rs:Layer]`, `[board.rs:LayerSet]`, `[board.rs:Net]`, `[board.rs:PadShape]`, `[board.rs:Pad]`, `[board.rs:KeepoutRestrictions]`, `[board.rs:Keepout]`, `[board.rs:PadConnection]`, `[board.rs:IslandRemoval]`, `[board.rs:ZoneOutline]`, `[board.rs:DesignRules]` Domain entities and DRC/routing rule structs.
- `[distance.rs:ClosestPoints]`, `[distance.rs:SignedMargin]` Shared witness structs (`ClosestPoints::midpoint` overflow-safe) plus `pub use` re-exports of all distance, margin, and overlap kernels from `./distance/README.md`.
- `[spatial.rs:AabbEntry]`, `[spatial.rs:AabbTree]`, `[spatial.rs:IndexedPolygon]`, `[spatial.rs:IndexedFilledPolygon]` Static 2D BVH (`AabbTree::build`, `query`, `query_while`) and indexed polygon/filled-polygon wrappers for fast edge queries and point containment.
- `[solution.rs:Track]`, `[solution.rs:Via]`, `[solution.rs:FilledZoneKind]`, `[solution.rs:FilledPolygon]`, `[solution.rs:FilledZone]`, `[solution.rs:RoutingSolution]`, `[solution.rs:DebugPrimitive]`, `[solution.rs:DebugLayer]`, `[solution.rs:DebugOverlay]`, `[solution.rs:PhaseTiming]`, `[solution.rs:RouteStats]` (including `RouteStats::phases`), `[solution.rs:RouteOutput]` Routed output, hole-aware copper pour polygons, structured phase telemetry, and SVG debug overlay data types.
- `[router.rs:Router]`, `[router.rs:SeededRouter]`, `[router.rs:RouteSeed]`, `[router.rs:PlaneTrunk]`, `[router.rs:RouteError]` Pluggable `Send + Sync` routing traits, incremental/seeded routing input (`RouteSeed::validate_layers`), and error enum (`From<BoardValidationError>`).
- `[seed.rs:CONTACT_EPS_NM]`, `[seed.rs:resolve_layer_index]`, `[seed.rs:resolve_via_span_indices]`, `[seed.rs:pad_contacts_filled_polygon]`, `[seed.rs:track_contacts_filled_polygon]`, `[seed.rs:via_contacts_filled_polygon]`, `[seed.rs:IndexedTrack]`, `[seed.rs:IndexedVia]`, `[seed.rs:IndexedPlaneTrunk]`, `[seed.rs:SeededComponent]`, `[seed.rs:build_net_components]`, `[seed.rs:penalized_pour_zone_flags]` Layer/via index resolution, copper-pour contact predicates, transitive seeded connected-component grouping, and pour-zone penalty heuristics.
- Subdirectory: [`distance`](./distance/README.md) — Euclidean distance, closest-point witness, signed board-margin, and keepout-overlap geometry kernels.

## Invariants
- `[units.rs:Nm::from_mm]` Rounds `f64` mm/mils inputs to nearest integer nanometer (`Nm::half` truncates toward zero).
- `[geom.rs:Rect::new]` Normalizes bounds so `min.x <= max.x` and `min.y <= max.y`; `[geom.rs:Rect::inset]` returns `None` if either axis inverts.
- `[geom.rs:orient2d]` Exact `i128` integer arithmetic is used for `orient2d`, `Point::distance_sq_i128`, `Polygon::twice_signed_area_i128`, and ray-casting containment (`Polygon::contains_point`, `Polygon::contains_point_strictly`); `[geom.rs:Polygon::new]` strips a single duplicated closing vertex; `[geom.rs:Polygon::is_degenerate]` is true when `< 3` vertices or zero shoelace area.
- `[board.rs:Board::validate]` Enforces `1..=255` unique strictly increasing `LayerId`s; positive outline enclosing `outline_polygon`; non-degenerate `outline_polygon`, `cutouts`, keepout polygons, and zone outlines; valid global/net/zone rules (`via_drill < via_diameter`, DRC floors bounded by routing targets, annular ring satisfied); unique `NetId`s/`PadId`s; valid net and non-empty layer references; pad positions inside `outline` bbox, valid `PadShape` (`RoundRect` `corner_radius <= min(width, height) / 2`), positive drill, and `rotation_mdeg` in `0..360_000`; and keepouts with `restrictions.any() == true`.
- `[board.rs:Board::contains_point]` A point is inside board substrate iff inside `outline`, inside `outline_polygon` (when `Some`), and outside every cutout.
- `[board.rs:BoardBuilder::add_pad]` Assigns sequential 1-based `NetId`s/`PadId`s and normalizes `rotation_mdeg` via `rem_euclid(360_000)`; `[board.rs:BoardBuilder::add_polygon_keepout_with_restrictions]` omits keepouts with no bbox and clears `polygon` to `None` when axis-aligned within `1_000` nm.
- `[spatial.rs:AabbTree::build]` Asserts `entries.len() <= u32::MAX as usize`; median splits (`LEAF_SIZE = 16`) bound depth to `<= 29` for a fixed 64-entry traversal stack; `[spatial.rs:IndexedPolygon::new]` builds a BVH only when `vertices.len() >= 64`; `[spatial.rs:IndexedFilledPolygon::new]` filters `holes` to valid rings (`h.is_valid()`) and evaluates `outer \ union(holes)`.
- `[solution.rs:Via::spans_layer]` Normalizes reversed `start_layer > end_layer` spans via `min`/`max` before comparisons; `[solution.rs:FilledPolygon::area_nm2]` uses saturating arithmetic to prevent underflow; `[solution.rs:DebugOverlay::push_layer]` drops empty layers.
- `[router.rs:Router]` Implementations must be `Send + Sync`; `[router.rs:RouteSeed::validate_layers]` verifies every `LayerId` in locked/existing tracks, vias, and `plane_trunks` exists in `board.layers`.
- `[seed.rs:build_net_components]` Emits only components containing at least one pad; `extra_tracks`/`extra_vias` unify connectivity without appearing in `fixed_*_indices`; pads with `zone_connect == Some(PadConnection::None)` do not unify with `PlaneTrunk`s.
- `[seed.rs:penalized_pour_zone_flags]` Returns a `Vec<bool>` aligned with `board.zones`: nets with a `LayerRole::Power` zone have no penalized zones; nets not covering all `Signal`/`Mixed` layers penalize all their `Signal`/`Mixed` zones; nets covering all `Signal`/`Mixed` layers penalize only zones on the single `Signal`/`Mixed` layer with fewest SMD pads (tie-breaking to `B.Cu`, then highest stackup index).

## Side Effects
- None

## Verification
- Run: `cargo test -p pcb-core`
