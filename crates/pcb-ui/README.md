# pcb-ui

## Overview

Interactive GPU-accelerated desktop PCB viewer and live routing timeline built with `gpui-kit` (`gpui = "=0.3.0"`), targeting macOS in v1 ([`Cargo.toml`](./Cargo.toml)).

`crates/pcb-ui` is listed under `[workspace] exclude` in root [`Cargo.toml`](../../Cargo.toml) with its own committed [`Cargo.lock`](./Cargo.lock) so core Linux CI (`ubuntu-latest`) and `cargo-mutants` do not pull GUI dependencies. It is verified on `macos-latest` by [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml).

## Running

```bash
cargo run --release --manifest-path crates/pcb-ui/Cargo.toml
```

Override the KiCad fixtures directory (defaults to `fixtures/kicad/`) with `PCB_FIXTURES_DIR=/path/to/fixtures`.

## Architecture

- [`src/platform.rs`](src/platform.rs): Concrete fixture loader delegating to `pcb_harness::{default_fixtures_dir, list_manifest_fixtures, load_fixture_board}` and `RunController` owning a single persistent background routing worker backed by an `Arc<(Mutex<MailboxState>, Condvar)>` 1-slot mailbox (`MailboxState` holds `pending: Option<RunRequest>` alongside `shutdown`, `worker_exited`, and `worker_busy` flags), worker-thread pour deduplication, `catch_unwind` panic recovery, cooperative cancellation, and bounded `<= 200 ms` shutdown.
- [`src/state.rs`](src/state.rs): Headless (`std` + workspace crates only, zero GPUI deps) state model (`EngineMode`, `ScrubMode`, `LayerVisibility`, `RunStatus`, and on-demand `EventMeta` label formatting).
- [`src/canvas.rs`](src/canvas.rs): `Camera` (`f64` nanometer `+Y` up to screen `+Y` down, cursor-anchored zoom, one-shot `fit_board` with 5% padding), `StaticBoardCache`, `PourMeshCache` (`earcutr` triangulation), and isolated `BoardCanvas` GPUI `Entity` with `ContentMask` clipping, `paint_quad` fast paths, `pcb_svg::layer_color` (re-exported from `pcb_core::color`) parity, and world-AABB culling.
- [`src/app.rs`](src/app.rs) & [`src/main.rs`](src/main.rs): 4 docked regions (top toolbar, left layer sidebar, center `BoardCanvas`, bottom timeline bar), keyboard shortcuts (`F` fit, `Left`/`Right` step, `1`–`9` copper layers, `Cmd+Q` clean shutdown), and 16 ms watermark polling active only while routing is in flight.

## Verification

```bash
cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check
cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings
cargo test --manifest-path crates/pcb-ui/Cargo.toml
```
