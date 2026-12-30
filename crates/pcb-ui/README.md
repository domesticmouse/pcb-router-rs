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

- [`src/platform.rs`](src/platform.rs): Concrete fixture loader delegating to `pcb_harness::{default_fixtures_dir, list_manifest_fixtures, load_fixture_board}` and `RunController` owning a single persistent background routing worker backed by an `Arc<(Mutex<MailboxState>, Condvar)>` 1-slot mailbox (`MailboxState` holds `pending: Option<RunRequest>` and `active` cancel/status control alongside `shutdown`, `shutdown_attempted`, `worker_exited`, and `worker_busy` flags), bounded `TimelineStore::with_limits(..., TimelineLimits::DESKTOP)` (`16_384` events), worker-thread pour deduplication, `catch_unwind` panic recovery, cooperative `Running -> Stopping` cancellation (preserving terminal statuses), `start_run -> Option<RunHandle>` rejecting post-shutdown runs, and single-wait bounded `<= 200 ms` shutdown.
- [`src/state.rs`](src/state.rs): Headless (`std` + workspace crates only, zero GPUI deps) state model (`EngineMode`, `ScrubMode` with compaction eviction shifting, `FixtureSelection` rollback tracking, `LayerVisibility`, `RunStatus`, and modifier-guarded `KeyShortcut` classification).
- [`src/canvas.rs`](src/canvas.rs): `Camera` (`f64` nanometer `+Y` up to screen `+Y` down, cursor-anchored zoom, one-shot `fit_board` with 5% padding), `StaticBoardCache`, `PourMeshCache` (`earcutr` triangulation keyed by `Arc::as_ptr` + `Weak<FilledZone>` ABA guard, bounded at `1_024` entries with dead-entry sweep and oldest-entry fallback plus `reset_for_run`), and isolated `BoardCanvas` GPUI `Entity` with `(run_id, evicted_count, frame_index)` snapshot memoization (never caching empty frames), `ContentMask` clipping, round-cap track parity (`paint_quad` capsules + `LineCap::Round` diagonals), un-clamped zoomed-out drill skipping (`drill_nm > 0` and radius `>= 0.5 px`), `pcb_core::layer_color` parity, and world-AABB culling.
- [`src/app.rs`](src/app.rs) & [`src/main.rs`](src/main.rs): 4 docked regions (top toolbar, left layer sidebar, center `BoardCanvas`, bottom timeline bar), `pcb_trace::{format_phase, EventMeta::format_label}` event formatting, failed fixture-load dropdown rollback, slider-release refocus and `alt`-guarded keyboard shortcuts (`F` fit, `Left`/`Right` step, `1`–`9` copper layers, `Cmd+Q` clean shutdown), and 16 ms watermark polling active only while routing is in flight.

## Verification

```bash
cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check
cargo deny --manifest-path crates/pcb-ui/Cargo.toml check licenses
cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings
cargo test --manifest-path crates/pcb-ui/Cargo.toml -- --nocapture
```
