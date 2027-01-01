# pcb-ui

## Overview

Interactive GPU-accelerated desktop PCB viewer and live routing timeline built with `gpui-kit` (`gpui = "=0.3.0"`), targeting macOS in v1 ([`Cargo.toml`](./Cargo.toml)).

`crates/pcb-ui` is listed under `[workspace] exclude` in root [`Cargo.toml`](../../Cargo.toml) with its own committed [`Cargo.lock`](./Cargo.lock) so core Linux CI (`ubuntu-latest`) and `cargo-mutants` do not pull GUI dependencies. It is verified on `macos-latest` by [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml).

## Running

```bash
cargo run --release --manifest-path crates/pcb-ui/Cargo.toml
# Or open a local .kicad_pcb file directly (auto-loads sibling .kicad_pro)
cargo run --release --manifest-path crates/pcb-ui/Cargo.toml -- path/to/board.kicad_pcb
```

Override the KiCad fixtures directory (defaults to `fixtures/kicad/`) with `PCB_FIXTURES_DIR=/path/to/fixtures`.

## Architecture

- [`src/platform.rs`](src/platform.rs): Thin re-export of `pcb_workbench::platform` (`RunController`, `RunHandle`, `BoardLoader`, `BoardLoadRequest`, fixture discovery, and local `.kicad_pcb` loading).
- [`src/state.rs`](src/state.rs): Re-exports `pcb_workbench::state` (`EngineMode`, `ScrubMode`, `FixtureSelection`, `LayerVisibility`, `RunStatus`, `DEFAULT_FIXTURE_ID`) alongside GPUI-specific modifier-guarded `KeyShortcut` classification.
- [`src/canvas.rs`](src/canvas.rs): Re-exports `pcb_workbench::camera::Camera` and implements GPUI rendering via `StaticBoardCache`, `PourMeshCache` (`earcutr` triangulation keyed by `Arc::as_ptr` + `Weak<FilledZone>` ABA guard, bounded at `1_024` entries with dead-entry sweep and oldest-entry fallback plus `reset_for_run`), and isolated `BoardCanvas` GPUI `Entity` with `ContentMask` clipping, round-cap track parity (`paint_quad` capsules + `LineCap::Round` diagonals), un-clamped zoomed-out drill skipping (`drill_nm > 0` and radius `>= 0.5 px`), `pcb_core::layer_color` parity, and world-AABB culling.
- [`src/app.rs`](src/app.rs) & [`src/main.rs`](src/main.rs): 4 docked regions (top toolbar, left layer sidebar, center `BoardCanvas`, bottom timeline bar), optional positional CLI `.kicad_pcb` loading and `Cmd+O` native file picker (`OpenBoard`) backed by non-blocking `BoardLoader`, `pcb_workbench::session::RoutingSession` frame memoization and adaptive polling (16 ms live, 250 ms pinned/stopping, idle off), `pcb_trace::{format_phase, EventMeta::format_label}` event formatting, failed fixture-load dropdown rollback, slider-release refocus, and `alt`-guarded keyboard shortcuts (`Cmd+O` open, `F` fit, `Left`/`Right` step, `1`–`9` copper layers, `Cmd+Q` clean shutdown).

## Verification

```bash
cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check
cargo deny --manifest-path crates/pcb-ui/Cargo.toml check licenses
cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings
cargo test --manifest-path crates/pcb-ui/Cargo.toml -- --nocapture
```
