# `pcb-drc` Source (`crates/pcb-drc/src`)

## Overview
Independent geometric Design Rule Check (DRC) engine, electrical connectivity verifier, dead-copper island detector, stitching-via classifier, and routing metrics calculator. Operates on `pcb_core::Board` and `pcb_core::RoutingSolution` using per-layer spatial BVHs and O(1) per-net rule indexing without external I/O.

## Interface
- [`lib.rs:check_drc`](./lib.rs): `pub fn check_drc(board: &Board, solution: &RoutingSolution) -> DrcReport` — runs full geometric DRC, filled-zone checks, connectivity, dead-copper analysis, and metrics computation.
- [`lib.rs:DrcReport`](./lib.rs) (`is_clean`, `error_count`, `warning_count`): `pub struct` containing `violations: Vec<DrcViolation>`, `ratsnest: Vec<(NetId, Point, Point)>`, and `metrics: RouteMetrics`.
- [`lib.rs:DrcViolation`](./lib.rs), [`lib.rs:Severity`](./lib.rs) (`Error`, `Warning`), [`lib.rs:ViolationKind`](./lib.rs) (`Clearance`, `Keepout`, `BoardEdge`, `TrackWidthTooSmall`, `InvalidLayer`, `ViaInPad`, `ViaGeometry`, `DrillOverlap`, `UnconnectedNet`, `DeadCopperIsland`, `LayerRoleViolation`): `pub` diagnostic types.
- [`lib.rs:RouteMetrics`](./lib.rs) (`completion_ratio`): `pub struct` reporting wirelength, under-target and wide-net compliance, track/via/zone/dead-copper/warning/net counts.
- [`lib.rs:connectivity`](./lib.rs) / [`lib.rs:classify_stitching_vias`](./lib.rs): `pub mod connectivity` and re-export of `classify_stitching_vias`.
- [`connectivity.rs:NetConnectivity`](./connectivity.rs) (`is_connected`), [`connectivity.rs:check_connectivity`](./connectivity.rs), [`connectivity.rs:classify_stitching_vias`](./connectivity.rs): `pub` electrical connectivity and stitching-via classification APIs.
- [`lib.rs:DrcContext`](./lib.rs), [`lib.rs:LayerFeatureTrees`](./lib.rs), [`lib.rs:flush_sorted_violations`](./lib.rs), [`lib.rs:CLEARANCE_EPS_NM`](./lib.rs), [`lib.rs:ZONE_KEEPOUT_EPS_NM`](./lib.rs), [`lib.rs:INVALID_LAYER_SLOT`](./lib.rs): `pub(crate)` shared DRC context, tolerances, and deterministic violation-flushing helpers.
- [`checks.rs:check_tracks_vias_and_pads`](./checks.rs): `pub(crate)` track, via, and pad geometric DRC checks returning `LayerFeatureTrees`.
- [`spatial.rs:NetIndex`](./spatial.rs) (`new`, `slot`, `trace_width`, `target_trace_width`, `clearance`, `effective_clearance`, `excess_clearance`, `zone_clearance`, `zone_excess_clearance`), [`spatial.rs:IndexedZonePoly`](./spatial.rs): `pub(crate)` per-net rule index and pre-indexed filled-zone polygon wrapper.
- [`zones.rs:check_filled_zones`](./zones.rs): `pub(crate)` filled-zone DRC checks (layer validity, board-edge margin, keepouts, and clearances against tracks, pads, vias, and zones).
- [`connectivity.rs:DeadCopperIslandInfo`](./connectivity.rs), [`connectivity.rs:check_connectivity_and_dead_copper_with_index`](./connectivity.rs), [`connectivity.rs:classify_stitching_vias_with_index`](./connectivity.rs): `pub(crate)` indexed connectivity, dead-copper, and stitching-via helpers sharing pre-indexed zones.

## Invariants
- [`lib.rs:CLEARANCE_EPS_NM`](./lib.rs) / [`lib.rs:ZONE_KEEPOUT_EPS_NM`](./lib.rs) / [`connectivity.rs:CONTACT_EPS_NM`](./connectivity.rs): Clearance, board-edge, keepout, via-in-pad, and drill-overlap shortfalls below `1.0 nm` (`CLEARANCE_EPS_NM`) pass; filled-zone keepout penetration uses `10.0 nm` (`ZONE_KEEPOUT_EPS_NM`, ADR-0002); electrical contact predicates use `10.0 nm` (`CONTACT_EPS_NM`).
- [`lib.rs:DrcReport::is_clean`](./lib.rs) / [`lib.rs:RouteMetrics::completion_ratio`](./lib.rs): `is_clean()` is strictly `error_count() == 0` (warnings do not fail cleanliness); `completion_ratio()` returns `1.0` when `total_nets == 0`, else `routed_nets / total_nets`.
- [`lib.rs:flush_sorted_violations`](./lib.rs) / [`checks.rs:check_tracks_vias_and_pads`](./checks.rs) / [`zones.rs:check_filled_zones`](./zones.rs): Per-feature BVH query hits and keepout hits are sorted before flushing, and symmetric feature pairs are deduplicated (`j <= i`, `vj <= vi`, `flat_b <= flat_a`), guaranteeing deterministic violation ordering independent of BVH traversal order.
- [`spatial.rs:NetIndex::new`](./spatial.rs) / [`spatial.rs:NetIndex::excess_clearance`](./spatial.rs) / [`spatial.rs:NetIndex::zone_excess_clearance`](./spatial.rs): Uses O(1) `DenseOneBased` indexing iff `board.nets[i].id.0 == (i + 1) as u32` for all `i`, else falls back to sparse `FxHashMap` (first-wins on duplicates); all clearances are floored at `board.rules.effective_min_clearance()` and excess clearances are clamped `>= 0`.
- [`checks.rs:check_tracks_vias_and_pads`](./checks.rs): Tracks/vias on layers absent from `board.layers` emit `ViolationKind::InvalidLayer` and are excluded from geometric checks and BVHs; tracks must satisfy `width > 0` and `width >= net_index.trace_width(net)`; vias must satisfy diameter, drill, `drill < diameter`, annular ring, and blind/buried rules; tracks on `LayerRole::Power` without a matching pour/zone emit `Severity::Warning` (`LayerRoleViolation`).
- [`zones.rs:check_filled_zones`](./zones.rs): Requires parallel slice alignment across `zone_layer_slots`, `zone_poly_ranges`, and `solution.zones`; keepout restriction checks dispatch on `FilledZoneKind` (`Pour` -> `copper_pours`, `Teardrop` -> `tracks`).
- [`connectivity.rs:check_connectivity_and_dead_copper_with_index`](./connectivity.rs) / [`connectivity.rs:classify_dead_island_severity`](./connectivity.rs) / [`connectivity.rs:classify_stitching_vias_with_index`](./connectivity.rs): `NetConnectivity` is emitted only for nets with `>= 2` pads (`is_connected()` iff `missing_links.is_empty()`, with `component_count - 1` MST links when disconnected); dead-copper islands receive `Severity::Warning` only when permitted by a containing same-net, same-layer `board.zones` `IslandRemoval` rule, else `Severity::Error`; a via is classified as stitching iff its span is valid, it contacts no same-net pad or track on valid layers, and it contacts same-net `FilledZoneKind::Pour` zones on `>= 2` distinct valid layers.

## Side Effects
- [`checks.rs:check_tracks_vias_and_pads`](./checks.rs) / [`zones.rs:check_filled_zones`](./zones.rs): Appends `DrcViolation` entries to caller-supplied `violations: &mut Vec<DrcViolation>`.
- Public entry points ([`lib.rs:check_drc`](./lib.rs), [`connectivity.rs:check_connectivity`](./connectivity.rs), [`connectivity.rs:classify_stitching_vias`](./connectivity.rs)) have no external side effects (pure in-memory computation).

## Verification
- Run: `cargo test -p pcb-drc`
