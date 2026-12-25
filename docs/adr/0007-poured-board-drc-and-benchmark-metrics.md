# Poured-Board DRC Diagnostics and Benchmark Metrics

`pcb-drc` adds `Severity { Error, Warning }` to `DrcViolation` (keeping `DrcReport::is_clean()` as zero `Error`s), enforces hole-aware `FilledPolygon` checks (`outer \ union(holes)`) across connectivity, clearance, board-edge, and keepout rules, flags **Dead Copper** islands (multi-layer components with no path to a same-net pad) as `Error` or `Warning` per the overlapping `ZoneOutline`'s `IslandRemoval` policy, emits advisory `LayerRoleViolation` warnings for non-poured-net tracks on `LayerRole::Power` layers, and classifies **Stitching Vias** and poured-net wirelength geometrically in `RouteMetrics` rather than adding a role tag to `pcb_core::Via`.

## Considered Options

- **Error-only `DrcViolation` (status quo):** Forces advisory diagnostics — such as kept **Dead Copper** islands under `IslandRemoval::Never` / `MinArea` or tracks on advisory `LayerRole::Power` layers — to either fail `is_clean()` (breaking compatibility with valid KiCad reference boards) or live outside `DrcReport` where `pcb-bench` and CLI users miss them.
- **Unified `Severity { Error, Warning }` on `DrcViolation` (chosen):** Preserves all 9 existing `ViolationKind`s as `Error` and `is_clean()` as zero `Error`s, while surfacing `error_count()` and `warning_count()` in `pcb-drc`, `pcb-bench`, and optional `FixtureExpectation::max_drc_warnings`.
- **Adding `ViaKind { Signal, Stitching }` to `pcb_core::Via`:** Expands `pcb-core`'s minimal schema and cannot classify KiCad reference boards (`.kicad_pcb` has no stitching-via tag on `(via ...)`) without geometric inference anyway.
- **Geometric **Stitching Via** and poured-net classification in `pcb-drc` (chosen):** Classifies a via as a **Stitching Via** when it is on a poured net, touches no same-net track or pad on any layer, and forms **Electrical Contact** with same-net poured **Filled Copper Zones** on `≥ 2` distinct layers — evaluating in-repo routers and KiCad reference boards identically.
- **General polygon minimum-width / pinched-neck DRC check:** Deferred because `pcb-pour` already enforces `zone.min_thickness` by construction via morphological opening (ADR-0006), and KiCad reference boards contain acute polygon corners, **Thermal Relief** spokes, and **Keyhole Seams** that produce false positives under naive edge-width checks.

## Consequences

- `pcb-core`'s polygon indexing and distance helpers must support hole-aware `FilledPolygon` (`outer \ union(holes)`) for connectivity (against full pad copper and solid-flooded unflashed THT barrels, with `≥ 1` touching **Thermal Relief** spoke sufficient for **Electrical Contact**), clearances, board-edge/cutout margins, and `10 nm` eroded-interior keepout checks (ADR-0002), while retaining **Keyhole Seam** compatibility when `holes` is empty.
- `DeadCopperIsland` skips 0-pad nets, emits `Error` under `IslandRemoval::Always` or when `area < min_area_nm2` under `MinArea`, and emits `Warning` when an overlapping same-`(layer, net)` `ZoneOutline` permits keeping the island (`Never`, or `MinArea` with `area >= min_area_nm2`).
- `pcb-bench` keeps headline `total_wirelength_mm`, `via_count`, `wirelength_ratio`, and `via_delta` (no synthetic composite score) while adding `signal_wirelength_mm`, `poured_net_wirelength_mm`, `signal_via_count`, `stitching_via_count`, `zone_count`, `dead_copper_islands`, and `drc_warnings` across console, `metrics.json`, and `index.html`.
- See Wayfinder decision ticket [#112](https://github.com/domesticmouse/pcb-router-rs/issues/112).
