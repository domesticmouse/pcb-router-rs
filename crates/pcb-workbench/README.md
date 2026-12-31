# pcb-workbench

## Overview

Shared frontend-agnostic workbench logic for `pcb-router-rs` interactive viewers (`crates/pcb-ui` and `crates/pcb-tui`).

`pcb-workbench` is a Tier 3 root-workspace crate (`publish = false`, `unsafe_code = "forbid"`) with **zero external runtime dependencies** (depending only on workspace crates plus `tempfile` in `[dev-dependencies]`). It is excluded from `cargo-mutants` in [`.cargo/mutants.toml`](../../.cargo/mutants.toml) and verified on both Linux (`cargo test --workspace`) and macOS ([`.github/workflows/ui.yml`](../../.github/workflows/ui.yml)).

## Modules

- [`src/state.rs`](src/state.rs): Workbench state model (`EngineMode`, `ScrubMode` with compaction eviction shifting, `FixtureSelection` rollback tracking, `LayerVisibility`, `RunStatus`).
- [`src/camera.rs`](src/camera.rs): Pure-math 2D orthographic `Camera` (`f64` nanometer `+Y` up to screen `+Y` down, pan, cursor-anchored zoom, 5%-padded `fit_board`, visible `WorldAabb`) and `WorldAabb` culling.
- [`src/palette.rs`](src/palette.rs): Shared dark-theme RGB/alpha constants, status/banner colors, legibility clamping constants (`MIN_COPPER_CIRCLE_RADIUS_PX`, `MIN_COPPER_STROKE_PX`, `MIN_DRILL_RADIUS_PX`), `parse_hex_rgb`, `status_color_rgb`, and `drill_radius_px`.
- [`src/platform.rs`](src/platform.rs): Persistent background routing worker (`RunController`, `RunHandle`, `SHUTDOWN_WAIT_LIMIT`, thread `"pcb-router-worker"`, 1-slot superseding mailbox, `TimelineLimits::DESKTOP` default + `start_run_with_limits`), repository fixture discovery/loading helpers, and standalone local KiCad file loading (`load_kicad_file`, `LoadedBoard`) with automatic sibling `.kicad_pro` resolution and non-fatal warning propagation.
