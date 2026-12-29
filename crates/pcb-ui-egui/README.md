# pcb-ui-egui

## Overview

Interactive stock `eframe`/`egui` (`0.38.1`) comparison desktop PCB viewer and live routing timeline (`PCB Router Viewer (egui)`), targeting macOS on the `wgpu` Metal backend (`wgpu::Backends::METAL`). See [docs/designs/egui_comparison_ui.md](../../docs/designs/egui_comparison_ui.md) for the full comparison design.

`crates/pcb-ui-egui` is listed under `[workspace] exclude` in root [Cargo.toml](../../Cargo.toml) with its own committed [Cargo.lock](Cargo.lock), [deny.toml](deny.toml) (enforcing [ADR-0013](../../docs/adr/0013-workspace-dependency-policy.md)'s SPDX license allowlist), and embedded `Apache-2.0` fonts ([`Roboto-Regular.ttf`](assets/fonts/Roboto-Regular.ttf) and [`DroidSansMono.ttf`](assets/fonts/DroidSansMono.ttf), licensed under [assets/fonts/LICENSE](assets/fonts/LICENSE)) in place of `epaint_default_fonts`. It leaves [crates/pcb-ui](../pcb-ui/README.md) and all workspace library crates untouched so both desktop viewers can be evaluated side by side.

## Running

Run both desktop viewers side by side from the repository root (so the default `fixtures/kicad` directory resolves automatically):

```bash
# Baseline gpui-kit viewer ("PCB Router Viewer")
cargo run --release --manifest-path crates/pcb-ui/Cargo.toml

# Stock eframe/egui comparison viewer ("PCB Router Viewer (egui)")
cargo run --release --manifest-path crates/pcb-ui-egui/Cargo.toml
```

Override the KiCad fixtures directory (defaults to `fixtures/kicad`) with `PCB_FIXTURES_DIR=/path/to/fixtures`.

### Controls

- **Pan**: Primary-button drag or two-finger trackpad scroll over the board canvas.
- **Zoom**: Trackpad pinch, `Cmd`/`Ctrl`/`Alt` + scroll, or discrete mouse-wheel lines anchored at the cursor.
- **Shortcuts**: `F` fits the board to the viewport; `Left` / `Right` step timeline frames when routed; `1`–`9` toggle copper layers.

## Architecture

- [`src/state.rs`](src/state.rs): Zero-`egui` application state model (`EngineMode`, `ScrubMode`, `LayerVisibility` for copper layers and the 5 structural overlays, `RunStatus`, and event/phase label formatting).
- [`src/platform.rs`](src/platform.rs): Zero-`egui` fixture loader (`PCB_FIXTURES_DIR` / `pcb_harness`) and persistent background `RunController` (`pcb-ui-egui-worker`) with 1-slot request coalescing, worker-thread pour deduplication, `catch_unwind` panic capture, push wakeups via `on_update`, cooperative cancellation, and an idempotent bounded `<= 200 ms` macOS shutdown.
- [`src/scene.rs`](src/scene.rs): Zero-`egui` Tier 1 world-space caching (`StaticBoardCache` with pre-triangulated concave outline/cutout/keepout meshes, `PourMeshCache` via `earcutr`, `WorldAabb` culling) and `f64` nanometer `Camera` transforms.
- [`src/canvas.rs`](src/canvas.rs): Clipped `CentralPanel` PCB renderer projecting Tier 1 caches in exact z-order (`pcb_svg::layer_color` — re-exported from `pcb_core::color` — dark palette, feathered copper tracks/pads/vias, translucent `0x40` pour meshes) and canvas-scoped macOS pan/zoom gesture handling.
- [`src/app.rs`](src/app.rs): Stock `egui` shell (`egui::Panel::{top, left, bottom}` and `egui::CentralPanel`), embedded font setup, stationary fixed-width timeline bar, memoized `Arc<FrameSnapshot>` reads, and `Frame`-free `render_ui` seam with headless `egui::Context` tests verifying `0 Hz` self-scheduled idle repaints (`repaint_delay == Duration::MAX` when idle; `4 Hz` elapsed timer active only while routing) alongside worker push wakeups.
- [`src/main.rs`](src/main.rs): `eframe::run_native` bootstrap pinning `wgpu::Backends::METAL` on macOS, applying `egui::Theme::Dark` and `egui::Visuals::dark()`, disabling keyboard UI zoom and window persistence (`persist_window: false`), and wiring `RunController` push wakeups to `egui::Context::request_repaint()`.
- [`assets/fonts/`](assets/fonts/LICENSE): Embedded `Apache-2.0` proportional (`Roboto-Regular.ttf`) and monospace (`DroidSansMono.ttf`) font assets.
- [`deny.toml`](deny.toml): Self-contained `cargo-deny` license allowlist matching [ADR-0013](../../docs/adr/0013-workspace-dependency-policy.md).

## Verification

```bash
cargo deny --manifest-path crates/pcb-ui-egui/Cargo.toml check licenses
cargo fmt --manifest-path crates/pcb-ui-egui/Cargo.toml -- --check
cargo clippy --manifest-path crates/pcb-ui-egui/Cargo.toml --all-targets -- -D warnings
cargo test --manifest-path crates/pcb-ui-egui/Cargo.toml -- --nocapture
cargo build --release --manifest-path crates/pcb-ui-egui/Cargo.toml
```

## Post-Evaluation Cleanup

After hands-on macOS comparison, resolve the evaluation in a single PR (see Section 6 of [docs/designs/egui_comparison_ui.md](../../docs/designs/egui_comparison_ui.md)):

- **If `gpui-kit` wins:**
  1. Delete `crates/pcb-ui-egui/` and `.github/workflows/ui-egui.yml`.
  2. Remove `"crates/pcb-ui-egui"` from `[workspace] exclude` in root [Cargo.toml](../../Cargo.toml).
- **If `eframe`/`egui` wins:**
  1. Delete `crates/pcb-ui/` and rename `crates/pcb-ui-egui/` to `crates/pcb-ui/`, updating the package name, worker thread name, window title (`"PCB Router Viewer (egui)"` → `"PCB Router Viewer"`), and `Cargo.lock`.
  2. Remove `"crates/pcb-ui-egui"` from `[workspace] exclude` in root [Cargo.toml](../../Cargo.toml).
  3. Replace [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) with the `egui` job and full core-crate `paths:` triggers, and delete `.github/workflows/ui-egui.yml`.
  4. Update [README.md](../../README.md), [crates/README.md](../README.md), and [docs/adr/0013-workspace-dependency-policy.md](../../docs/adr/0013-workspace-dependency-policy.md).
