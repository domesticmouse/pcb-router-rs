# pcb-workbench

## Overview

Shared frontend-agnostic workbench logic for `pcb-router-rs` interactive viewers (`crates/pcb-ui`, `crates/pcb-tui`, and `crates/pcb-wasm`).

`pcb-workbench` is a Tier 3 root-workspace crate (`publish = false`, `unsafe_code = "forbid"`) with **zero external runtime dependencies** (depending only on workspace crates plus `tempfile` in `[dev-dependencies]`). Its `default = ["native"]` feature gates `platform`, `session`, `pcb-harness`, `pcb-io`, and `pcb-pour/parallel` so `crates/pcb-wasm` can consume it on `wasm32` with `default-features = false`. It is excluded from `cargo-mutants` in [`.cargo/mutants.toml`](../../.cargo/mutants.toml) and verified on Linux (`cargo test --workspace`), macOS ([`.github/workflows/ui.yml`](../../.github/workflows/ui.yml)), TUI CI ([`.github/workflows/tui.yml`](../../.github/workflows/tui.yml)), and WASM CI ([`.github/workflows/web.yml`](../../.github/workflows/web.yml)).

## Modules

- [`src/lib.rs`](src/lib.rs): Crate root exporting `camera`, `palette`, `state`, and (`native`-gated) `platform` / `session`, plus shared helpers `reference_snapshot` and `route_observed`.
- [`src/state.rs`](src/state.rs): Workbench state model (`DEFAULT_FIXTURE_ID`, `EngineMode`, `ScrubMode` with compaction eviction shifting, `FixtureSelection` rollback tracking, `LayerVisibility`, `RunStatus`).
- [`src/camera.rs`](src/camera.rs): Pure-math 2D orthographic `Camera` (`f64` nanometer `+Y` up to screen `+Y` down, pan, cursor-anchored zoom, 5%-padded `fit_board`, visible `WorldAabb`), `WorldAabb` culling, and relative-mm conversion helpers (`nm_to_rel_mm`, `nm_len_to_mm`, `nm_half_to_mm`).
- [`src/palette.rs`](src/palette.rs): Shared dark-theme RGB/alpha constants, status/banner colors, legibility clamping constants (`MIN_COPPER_CIRCLE_RADIUS_PX`, `MIN_COPPER_STROKE_PX`, `MIN_DRILL_RADIUS_PX`), `parse_hex_rgb`, `status_color_rgb`, and `drill_radius_px`.
- [`src/platform.rs`](src/platform.rs) (`feature = "native"`): Persistent background routing worker (`RunController`, `RunHandle`, `SHUTDOWN_WAIT_LIMIT`, thread `"pcb-router-worker"`, 1-slot superseding mailbox, `TimelineLimits::DESKTOP` default + `start_run_with_limits`), non-blocking background board loader (`BoardLoader`, `BoardLoadRequest`, `BoardLoadCompletion`, `load_board_request`), repository fixture discovery/loading helpers, and standalone local KiCad file loading (`load_kicad_file`, `LoadedBoard`) with automatic sibling `.kicad_pro` resolution and non-fatal warning propagation.
- [`src/session.rs`](src/session.rs) (`feature = "native"`): Pure clock-injected `RoutingSession` (`SnapshotKey`, `ResolvedFrame`, `AttachOutcome`, `PollOutcome`, `poll_interval`) managing `(run_id, evicted_count, frame_index)` `Arc<FrameSnapshot>` memoization, rolling-window compaction eviction adjustments, two-flag `board_dirty`/`chrome_dirty` pacing, and adaptive polling intervals (`LOCAL_LIVE_POLL_INTERVAL`, `INLINE_LIVE_POLL_INTERVAL`, `PINNED_POLL_INTERVAL`).
