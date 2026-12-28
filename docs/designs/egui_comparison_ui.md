# Stock `eframe`/`egui` Comparison Desktop PCB Viewer (`pcb-ui-egui`)

*   **Author:** Brett Morgan
*   **Status:** Proposed
*   **Date:** 2026-12-28

--------------------------------------------------------------------------------

## Overview

`pcb-router-rs` ships an interactive desktop PCB viewer and live routing timeline in [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) built on `gpui-kit = "1"` (excluded from root [`Cargo.toml`](../../Cargo.toml)). That viewer lets developers pan and zoom across KiCad fixtures, toggle copper and structural layers, run `PourPipeline<GridRouter>` and `PourPipeline<ShapeRouter>` on a background worker, and scrub live routing timelines.

This design specifies a full-parity comparison desktop viewer in a standalone sibling crate (`crates/pcb-ui-egui`, also excluded from root [`Cargo.toml`](../../Cargo.toml)) built on stock `crates.io` `eframe`/`egui` (`default-features = false`, target-gated `wgpu` Metal backend on macOS, no disk persistence, embedded `Apache-2.0` proportional and monospace `.ttf` fonts, and built-in `TopBottomPanel`, `SidePanel`, and `CentralPanel` with `egui::Visuals::dark()`). The crate leaves [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) and all workspace library crates untouched so Brett Morgan can run both apps side by side on macOS, pick the toolkit with the preferred look and feel, and delete the losing crate in a single clean change.

## The Problem

Evaluating whether `gpui-kit` or immediate-mode `eframe`/`egui` is the better long-term desktop toolkit for `pcb-router-rs` cannot be answered from synthetic demos or stripped-down shells:

1.  **Toolkit feel depends on real PCB workloads.** Dense multi-layer boards such as `combined_unit` (312 nets, 564 footprints, 4 copper layers with `earcutr`-triangulated pours) expose concrete differences in typography crispness, dark-theme contrast, pan/zoom responsiveness, trackpad pinch/scroll physics, and timeline scrubbing behavior that small toy apps hide.
2.  **Comparing toolkits must not destabilize the existing viewer or core workspace.** Modifying [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml), leaking GUI dependencies into root [`Cargo.toml`](../../Cargo.toml) / `ubuntu-latest` CI / `cargo-mutants`, introducing git-forked dependencies, or breaking [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)'s SPDX license allowlist would create permanent maintenance drag for a temporary bake-off where one UI crate will be deleted.
3.  **Immediate-mode UI pitfalls can skew an unfair comparison.** Without explicit design guardrails for `eframe`/`egui`—specifically `OFL-1.1` font-crate exclusion (`epaint_default_fonts`), explicit macOS `wgpu` Metal backend activation, two-tier canvas caching with crisp anti-aliased geometry, `0 Hz` idle wakeups, fixed-width stationary timeline slots, and idempotent `<= 200 ms` `Cmd+Q` shutdown—avoidable implementation bugs would masquerade as toolkit flaws.

**Proposed solution:** Build `crates/pcb-ui-egui` as a self-contained excluded sibling crate that reuses the unmodified workspace libraries (`pcb-core`, `pcb-trace`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-harness`, `pcb-svg`), delivers full functional parity using stock `eframe`/`egui` panels and dark visuals, validates headlessly on GitHub CI in an isolated macOS workflow (including an automated Phase 0 ADR-0013 transitive SPDX gate), and defines atomic rollback and cutover steps once a winner is chosen.

## Goals

*   **Full functional parity with `crates/pcb-ui`:** Support all 10 repository KiCad fixtures via `PCB_FIXTURES_DIR` (defaulting to `sample_breakout` in read-only `KiCad Reference` mode), `PourPipeline<GridRouter>` and `PourPipeline<ShapeRouter>` live routing on a single 1-slot background worker with cooperative cancellation, per-layer copper and 5 structural overlay visibility toggles in `pcb-svg` dark colors, `f64`-nanometer cursor-anchored pan/zoom and fit-to-board, stationary fixed-width timeline scrubbing with hover tooltips, global shortcuts (`F`, `Left`/`Right`, `1`–`9`), and non-fatal inline error banners.
*   **Idiomatic stock `eframe`/`egui` presentation:** Use stock `crates.io` `eframe`/`egui` built-in panels (`TopBottomPanel`, `SidePanel`, `CentralPanel`) and `egui::Visuals::dark()` with no third-party docking or styling crates, giving the window a distinct macOS title (`"PCB Router Viewer (egui)"`, `1280×820`) for side-by-side comparison.
*   **Strict policy, safety, and zero-waiver license compliance:** Enforce `unsafe_code = "forbid"` plus the full workspace Clippy lint set, omit `epaint_default_fonts` (`OFL-1.1`) in favor of embedded `Apache-2.0` proportional and monospace `.ttf` fonts, omit `eframe`'s `persistence` feature (`option-ext`, `MPL-2.0`), and verify the entire resolved transitive dependency graph against [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md) in a deterministic Phase 0 SPDX gate before writing UI code.
*   **macOS runtime responsiveness and power hygiene:** Keep board rendering crisp and within the `16 ms` frame budget on `combined_unit` using a two-tier CPU cache (world-space `f64` caches plus screen-space cached feathered `Vec<egui::Shape>` and pour `Arc<epaint::Mesh>`), achieve provable `0 Hz` idle wakeups via coalesced worker push callbacks plus a `4 Hz` active-only elapsed timer, and exit cleanly within `<= 200 ms` on `Cmd+Q` and window close.
*   **Headless GitHub CI validation without workspace regressions:** Keep `crates/pcb-ui-egui` under `[workspace] exclude` in root [`Cargo.toml`](../../Cargo.toml) with its own committed `Cargo.lock` and validate formatting, `clippy --all-targets -- -D warnings`, unit tests (including headless `egui::Context` layout/quiescence tests and a `wgpu::Backends::METAL` assertion), and transitive SPDX licensing in a standalone, path-scoped macOS workflow (`.github/workflows/ui-egui.yml`).
*   **Zero edits to `crates/pcb-ui` and clean single-step deletion:** Leave [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml), [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml), and all workspace library crates unmodified so deleting either losing crate after hands-on evaluation is atomic and leaves no residue.

## Non-Goals

*   **Using `storytold/craft-libs` or any git-pinned/forked UI dependencies:** Rejected because its contract requires downstream `[patch.crates-io]` overrides (`storytold/egui`, `storytold/winit`, `vendor/wgpu-hal`) and permits non-ADR-0013 licenses.
*   **Third-party `egui` docking or theming crates (`egui_dock`, `egui_tiles`):** Out of scope; the comparison evaluates pure stock `eframe`/`egui` panels and visuals.
*   **On-disk window or layout persistence (`eframe` `persistence` feature):** Disabled to avoid `MPL-2.0` (`option-ext`) and stale cross-run layout state under `~/Library/Application Support/`.
*   **Extracting a shared `pcb-ui-core` library crate during the bake-off:** Deferred to avoid upfront refactoring of [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) before a toolkit winner is chosen.
*   **Custom `egui_wgpu::Callback` WGSL shaders in v1:** Deferred unless live profiling of two-tier `egui::Shape` + pour `Arc<epaint::Mesh>` caching breaches `16 ms/frame` on `combined_unit`.
*   **Features beyond `crates/pcb-ui` parity:** No net highlighting, DRC overlay, event-log drawer, timed animated replay, board editing, router parameter tuning, or OS file-picker dialogs.
*   **Linux, Windows, or `wasm32-unknown-unknown` build targets:** The comparison crate targets macOS desktop usability and `macos-latest` GitHub CI only.
*   **Long-term maintenance of both UI crates:** Only one UI crate will remain in the repository after hands-on evaluation.

## Open Questions

None. All blocking font-license, rendering-cache, wakeup, and shutdown decisions were resolved during brainstorming.

## Critical User Journeys (CUJs)

### CUJ 1: Interactive Board and Layer Exploration

*   **Given:** The user launches `pcb-ui-egui` on macOS from the repository workspace (opening `sample_breakout` in read-only `KiCad Reference` mode, falling back to the first alphabetically sorted fixture if absent) alongside or independent of `pcb-ui`, and selects a dense multi-layer fixture such as `combined_unit` or `drum_sequencer`.
*   **When:** The user drags with the primary button to pan, uses two-finger trackpad scroll to pan, pinches or uses modifier+scroll/mouse-wheel to zoom anchored at the cursor, presses `F` (or clicks Fit), and toggles copper layers (`1`–`9` or sidebar checkboxes) and structural overlays.
*   **Then:** The board renders inside a borderless dark `#0f172a` `CentralPanel` with crisp anti-aliased copper tracks, pads, vias, and translucent `earcutr`-triangulated pours in `pcb-svg` colors, updates within `16 ms/frame` without jittering at high zoom, responds cleanly to macOS gestures without triggering `egui` global UI scaling, and consumes `0 Hz` CPU/GPU wakeups once idle.

### CUJ 2: Live Routing Playback and Stationary Timeline Scrubbing

*   **Given:** A fixture is loaded and the user switches `EngineMode` to `GridRouter` or `ShapeRouter` (or clicks Run).
*   **When:** Routing executes on the persistent background worker, emitting plane fanout, PathFinder net events, `post_opt` updates, and copper pour refills; the user watches live updates across digit rollovers (`9 / 9` -> `1000 / 1000`), toggles `Live` off/on, drags the scrub slider or presses `<` / `>` / `Left` / `Right` while pinned, and hovers over a truncated event label.
*   **Then:** Live progress wakes the UI via coalesced worker pushes (and updates elapsed time at `4 Hz` during silent `i_overlay` pours), the scrub slider's left and right pixel endpoints never shift across label changes, digit rollovers, or `Live` <-> `Live ●` swaps, hovering a truncated label displays the full text in a tooltip without stealing shortcut focus, pinned scrubbing hits the Tier 2 canvas cache in `O(1)` during chrome ticks, and dragging back to the live edge (or clicking `Live`) resumes live follow-head mode.

### CUJ 3: Engine Switching, Error Recovery, and Bounded macOS Shutdown

*   **Given:** A heavy routing run (such as `combined_unit` under `GridRouter`) is actively executing on the background worker (or fixture loading encounters a missing/corrupt file).
*   **When:** The user switches modes to `ShapeRouter` or `KiCad Reference`, switches to another fixture, clicks Stop, or quits the application via `Cmd+Q` or the macOS window close button.
*   **Then:** Mode/fixture switches cancel the active run cooperatively at the next boundary and coalesce to only the latest request (preventing overlapping ~512 MiB routing heaps), non-fatal load/routing/panic errors display a dismissible inline error banner with remediation context, and `Cmd+Q` or window close triggers non-blocking cancellation and exits with status `0` within a single bounded `<= 200 ms` budget (never double-waiting `400 ms`).

### CUJ 4: Phase 0 Gate, Headless CI Verification, and Post-Evaluation Cleanup

*   **Given:** A PR adds `crates/pcb-ui-egui` (excluded in root [`Cargo.toml`](../../Cargo.toml)) and `.github/workflows/ui-egui.yml` without modifying [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) or workspace library crates.
*   **When:** GitHub Actions runs `.github/workflows/ui-egui.yml` on `macos-latest` and the author later completes hands-on comparison and chooses either `gpui-kit` or `eframe`/`egui`.
*   **Then:** CI passes `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings` (with `unsafe_code = "forbid"`), `cargo test` (including headless `egui::Context` checks for `0 Hz` idle `repaint_delay == Duration::MAX`, stationary timeline slider rects, shortcut mediation, and `wgpu::Backends::METAL`), and the automated ADR-0013 transitive SPDX check; afterward, deleting the losing crate removes all of its code, lockfile, workspace exclude entry, and workflow file cleanly in a single PR.

## Technical Plan (Architecture)

### 1. Workspace and Crate Boundaries

`crates/pcb-ui-egui` sits alongside untouched [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) under `[workspace] exclude` in root [`Cargo.toml`](../../Cargo.toml). All core observation, timeline, routing, pour, fixture-loading, and color-palette crates remain completely unmodified.

```text
Main Cargo Workspace (unmodified; ubuntu-latest CI + cargo-mutants)
+-------------------------------------------------------------------------+
|  pcb-core          pcb-trace          pcb-harness          pcb-svg      |
|  (RouteObserver,   (TimelineStore,    (manifest/fixture    (layer_color |
|   RouteEvent)       FrameSnapshot)     loader, no DRC)      palette)    |
|                                                                         |
|  pcb-router-grid   pcb-router-shape   pcb-pour                          |
|  (GridRouter)      (ShapeRouter)      (PourPipeline::route_observed)    |
+-----------------------------------+-------------------------------------+
                                    | path dependencies
Excluded Sibling GUI Crate (macos-latest CI in ui-egui.yml; own Cargo.lock)
+-----------------------------------v-------------------------------------+
|  crates/pcb-ui-egui (crates.io eframe/egui, wgpu Metal, earcutr)        |
|   +- assets/fonts/  embedded Apache-2.0 proportional + monospace TTFs   |
|   +- src/state.rs   zero-egui state (EngineMode, ScrubMode, Visibility) |
|   +- src/platform.rs zero-egui worker + coalesced wake + <=200ms quit   |
|   +- src/scene.rs   zero-egui f64 Camera, WorldAabb, Static/Pour caches |
|   +- src/fonts.rs   shared install_fonts(ctx) for runtime + CI tests    |
|   +- src/canvas.rs  Tier 2 feathered Shape + pour Mesh cache & gestures |
|   +- src/app.rs     Frame-free render_ui(ctx), stock panels, shortcuts  |
|   +- src/main.rs    eframe::run_native bootstrap + Metal/quit wiring    |
+-------------------------------------------------------------------------+
```

Because excluded crates cannot inherit `[workspace.lints]` or root `[profile.*]`, `crates/pcb-ui-egui/Cargo.toml` duplicates:
*   `[lints.rust] unsafe_code = "forbid"` and all 11 `[lints.clippy]` rules from root [`Cargo.toml`](../../Cargo.toml).
*   `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`) and `[profile.dev.package."*"] opt-level = 3` from [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml) so `wgpu`, `earcutr`, `i_overlay`, and routing dependencies run at full speed during local `cargo run` evaluation.

### 2. Dependencies, Fonts, and Phase 0 SPDX Preflight Gate

*   **Minimal `eframe` / `egui` features:** Depend on stock `crates.io` `eframe` and `egui` with `default-features = false` and explicit minimal features (`wgpu`, plus `clipboard` only if its transitive graph passes ADR 0013). Explicitly omit `default_fonts` (drops `epaint_default_fonts` under `OFL-1.1` / `Ubuntu-font-1.0`), `persistence` (drops `directories` -> `option-ext` under `MPL-2.0`), `glow`, `x11`, and `wayland`.
*   **Explicit macOS `wgpu` Metal activation:** Disabling `eframe` default features strips `wgpu`'s backend feature flags, which compiles cleanly and passes headless tests while panicking at runtime on macOS. Add a target-gated dependency in `crates/pcb-ui-egui/Cargo.toml`:
    ```toml
    [target.'cfg(target_os = "macos")'.dependencies]
    wgpu = { version = "<exact minor matched to eframe>", default-features = false, features = ["metal"] }
    ```
    Verify zero duplicate `wgpu` major/minor trees via `cargo tree -d`, pin `WgpuConfiguration` to `wgpu::Backends::METAL` in `main.rs`, and assert `wgpu::Instance::enabled_backend_features().contains(wgpu::Backends::METAL)` in `cargo test` so CI catches backend misconfiguration without a display server.
*   **Embedded `Apache-2.0` fonts (`src/fonts.rs`):** Vendor two `Apache-2.0` single-face `.ttf` files (Roboto Regular + Roboto Mono Regular, verifying glyph coverage for `●` and `·`) under `crates/pcb-ui-egui/assets/fonts/` and register them via `include_bytes!` in a single `pub fn install_fonts(ctx: &egui::Context)` helper called during `eframe` creation and inside every headless `egui::Context` test fixture (followed by one warm-up `ctx.run(...)` pass so font metrics settle).
*   **Deterministic Phase 0 SPDX Gate:** Before authoring UI modules, resolve `crates/pcb-ui-egui/Cargo.lock` for a bare `Cargo.toml` shell and run a small deterministic license-audit script (`scripts/check_spdx_licenses.py`) over `cargo metadata --manifest-path crates/pcb-ui-egui/Cargo.toml --format-version 1`. The checker parses compound SPDX `OR`/`AND` expressions against the 10-license allowlist in [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md), fails explicitly on `license: null` (`license_file`-only crates), and prints `<crate> <version>`, raw SPDX expression, and `cargo tree -i <crate>` guidance on any violation. If `wgpu`'s Metal-only transitive graph pulls an unavoidable forbidden crate, evaluate `glow` as a fallback or stop the experiment before writing application code.

### 3. Two-Tier PCB Rendering Architecture (`src/scene.rs` + `src/canvas.rs`)

Immediate-mode `egui` runs `App::update()` across the whole window on every tick, `epaint::Mesh` stores screen-space `f32` vertices without a GPU transform matrix or CPU alpha-feathering, and hardware MSAA blurs `egui`'s font atlas. To match [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs)'s visual clarity, `f64` nanometer precision, and `ScrubMode::Pinned` performance on `combined_unit` (312 nets, 564 footprints, 4 layers), rendering splits into two cache tiers:

```text
Board + FrameSnapshot (Arc<RwLock<TimelineStore>>)
        │
        ▼  rebuilt only on fixture load / run_id / pour_revision
┌──────────────────────────────────────────────────────────────────────┐
│ Tier 1 — World-Space Cache (src/scene.rs, zero egui deps, i64/f64)   │
│  • StaticBoardCache: outline, cutouts, keepouts, pads, layer_order   │
│  • PourMeshCache: earcutr triangles + WorldAabb per (run, rev, zone) │
│  • Camera: f64 pan subtraction (+Y up nm -> +Y down screen px)       │
└───────────────────────────────┬──────────────────────────────────────┘
                                │ on camera / frame / visibility / rect change:
                                │ WorldAabb cull + f64 -> f32 projection
                                ▼
┌──────────────────────────────────────────────────────────────────────┐
│ Tier 2 — Screen-Space Render Cache (src/canvas.rs)                   │
│  Key: (run_id, frame_index, visibility, camera_bits,                 │
│        canvas_rect_bits, pixels_per_point_bits)                      │
│  • Feathered Vec<egui::Shape>: outline, cutouts, keepouts, tracks,   │
│    pads (rect/rotated/oval/roundrect + drills), vias (crisp AA)      │
│  • Batched Vec<Arc<epaint::Mesh>>: translucent 0x40 copper pours     │
│    projected directly from Tier 1 earcutr indices                    │
└───────────────────────────────┬──────────────────────────────────────┘
                                │ chrome-only ticks (Pinned / 4 Hz / hover):
                                │ O(1) cache hit, zero CPU re-projection
                                ▼
                   CentralPanel Painter (clipped to canvas_rect)
```

*   **Draw order and color parity:** Match [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs) exactly: `#0f172a` canvas backdrop, `#0d2219` substrate fill + `#facc15` outline (`1.5 px`) & cutouts (`1.3 px`), bottom-to-top translucent copper pours (`pcb_svg::layer_color` at alpha `0x40`), keepouts (`#f97316` at `0x38` fill, `#fb923c` `1.0 px` stroke), bottom-to-top copper tracks (`0xe6`, minimum `1.0 px` width clamp), pads (`0xeb`, SMD in layer color, THT in `#d4a017`, drills `#0f172a`), and vias (`#e2e8f0` outer ring, `#0f172a` drill).
*   **Opt-in diagnostics (`PCB_UI_STATS=1`):** When `PCB_UI_STATS=1` is set in the environment, record rolling Tier 2 build latency (µs), cache hits vs. rebuilds, and repaint count in a compact non-intrusive debug readout (zero overhead when unset) so frame-time regressions on `combined_unit` can be diagnosed objectively during hands-on evaluation.

### 4. Coalesced Push Wakeups (`0 Hz` Idle) and Idempotent `<= 200 ms` Shutdown (`src/platform.rs`)

`src/state.rs` and `src/platform.rs` copy the zero-GPUI logic and unit tests from [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) and [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs) verbatim, with two targeted additions in `src/platform.rs`:

1.  **Coalesced worker push wakeups (zero `egui` imports in `platform.rs`):**
    *   `RunController::with_wake(wake: Arc<dyn Fn() + Send + Sync>)` attaches an optional wake callback (backed by a cloned `egui::Context::request_repaint()` in the app and an atomic counter in unit tests) paired with a shared `repaint_pending: Arc<AtomicBool>`.
    *   When `WorkerObserver::on_event` appends an event or when the worker marks a terminal status (`Finished`, `Cancelled`, `Error`), it triggers `wake()` only when `repaint_pending.swap(true, Ordering::SeqCst)` transitions `false -> true` (coalescing high-frequency PathFinder bursts so AppKit's event queue is never flooded).
    *   At the top of `EguiPcbViewerApp::render_ui`, the UI clears `repaint_pending.store(false, Ordering::SeqCst)` *before* reading `handle.event_count()` and `handle.status()`, guaranteeing no concurrent worker write can be lost.
    *   While `status.is_active()`, `render_ui` schedules `ctx.request_repaint_after(Duration::from_millis(250))` (`4 Hz`) solely to update the elapsed-time display during silent `i_overlay` pour passes. When `!status.is_active()`, `render_ui` issues zero repaint requests so `winit` sleeps at `0 Hz` (`ControlFlow::Wait`), verified in headless CI tests via `full_output.viewport_output[&ViewportId::ROOT].repaint_delay == Duration::MAX`.
2.  **Idempotent `<= 200 ms` macOS shutdown:**
    *   In `EguiPcbViewerApp::update`, checking `ctx.input(|i| i.viewport().close_requested())` fires non-blocking `controller.cancel_active()` immediately so an active router begins unwinding before window teardown.
    *   `RunController::shutdown(timeout)` guards waiting with `shutdown_attempted: AtomicBool` (`swap(true, Ordering::AcqRel)`). If `eframe::App::on_exit` already ran the single `200 ms` wait (`SHUTDOWN_WAIT_LIMIT`), subsequent calls from post-`run_native` cleanup or `RunController::drop` return immediately without a second `200 ms` sleep (eliminating the `400 ms` double-wait hazard). If the worker is still inside synchronous `i_overlay` at the `200 ms` deadline, the thread detaches cleanly and exits with the process.
    *   `NativeOptions::persist_window` is explicitly set to `false` so teardown performs zero disk I/O.

### 5. Stock `egui` Panel Layout, Stationary Timeline Bar, and Input Arbitration (`src/app.rs` + `src/main.rs`)

```text
+---------------------------------------------------------------------------------------------------+
| TopBottomPanel::top — Toolbar                                                                     |
|  [Fixture ComboBox 200px] [KiCad Ref | GridRouter | ShapeRouter] [Run/Stop] [Fit (F)]  ● Status   |
+---------------------------------------------------------------------------------------------------+
| (Optional inline dismissible error banner when error_banner.is_some())                            |
+----------------------+----------------------------------------------------------------------------+
| SidePanel::left      | CentralPanel (egui::Frame::NONE.fill(#0f172a))                             |
| (220px, non-closing) |                                                                            |
|  COPPER LAYERS       |   Board Viewport (Canvas)                                                  |
|   [■] F.Cu [1]       |   • Left-drag pan, two-finger scroll pan                                   |
|   [■] In1.Cu [2]     |   • Trackpad pinch + Cmd/Ctrl/Alt+scroll + wheel-line cursor zoom          |
|   ...                |   • Clip rect strictly bounded to CentralPanel                             |
|  OVERLAYS            |                                                                            |
|   [x] Outline/Cutout |                                                                            |
|   [x] Pads / Vias    |                                                                            |
|   [x] Keepouts/Pours |                                                                            |
+----------------------+----------------------------------------------------------------------------+
| TopBottomPanel::bottom (44px) — Stationary Fixed-Width Timeline Bar                               |
|  [<] [>] [==== Slider (show_value=false, min 120px) ====] [Live ● 72px] [104px mono] [320px trunc]|
+---------------------------------------------------------------------------------------------------+
```

*   **Fixed-width toolbar and stationary timeline bar:**
    *   Lock the fixture `egui::ComboBox` to `.width(200.0)` so switching between `sample_breakout` and `drum_sequencer_riser` does not shift the mode buttons (`selectable_value` segmented strip).
    *   In routed modes (`GridRouter`, `ShapeRouter`), replicate [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md)'s slot constants (`TIMELINE_SLIDER_MIN_WIDTH = 120.0`, `TIMELINE_LIVE_BTN_WIDTH = 72.0`, `TIMELINE_COUNTER_WIDTH = 104.0`, `TIMELINE_EVENT_LABEL_WIDTH = 320.0`): disable `egui::Slider`'s inline numeric `DragValue` via `.show_value(false)`, reserve fixed-width right-hand boxes (`Live`/`Live ●` button, right-aligned `RichText::monospace` counter, fixed clipped truncated `event_label` with `.on_hover_text(full_label)`), and assign `ui.spacing_mut().slider_width = (available_width - fixed_slots_width).max(TIMELINE_SLIDER_MIN_WIDTH)`. In `KiCadReference` mode, display the same read-only hint copy as `crates/pcb-ui`.
*   **macOS gesture parity and shortcut arbitration:**
    *   Disable `egui`'s default global UI scaling (`ctx.options_mut(|o| o.zoom_with_keyboard = false)`) so `Cmd+`/`Cmd-`/`Cmd+0` never distort chrome.
    *   Gate all pan/zoom input strictly on the canvas `Response` (`Sense::click_and_drag()` + hover check): left-drag pans via `response.drag_delta()`; when hovered, `input.zoom_delta()` applies cursor-anchored trackpad pinch / `Cmd`/`Ctrl`+scroll zoom, discrete wheel lines (`MouseWheelUnit::Line`) zoom anchored at cursor, and unmodified `MouseWheelUnit::Point` two-finger scroll pans via `Camera::pan_by_px`.
    *   Process global shortcuts (`F`, `Left`/`Right`, `1`–`9`) centrally in `render_ui` whenever `!ctx.wants_keyboard_input()` and no `ComboBox` popup is open. To prevent `Left`/`Right` from double-stepping when the timeline `Slider` was last dragged, call `slider_response.surrender_focus()` once drag finishes (or consume arrow keys before the slider renders), matching [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs)'s root focus behavior.
*   **Headless testing seam (`render_ui`):** Keep all UI layout, state transitions, shortcut handling, and Tier 2 scene building inside `pub fn render_ui(&mut self, ctx: &egui::Context)` with zero dependency on `eframe::Frame`. `eframe::App::update(&mut self, ctx, _frame)` simply forwards `close_requested()` cancellation and calls `self.render_ui(ctx)`.

### 6. Headless CI Validation and Post-Evaluation Cutover

*   **Standalone macOS workflow (`.github/workflows/ui-egui.yml`):** Mirror [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) on `macos-latest` with isolated concurrency (`ui-egui-${{ github.ref }}`) and cache (`Swatinem/rust-cache@v2` with `workspaces: crates/pcb-ui-egui`), path-scoped during the bake-off to `crates/pcb-ui-egui/**`, `scripts/check_spdx_licenses.py`, `.github/workflows/ui-egui.yml`, and `workflow_dispatch` (and kept out of branch protection). Execute:
    1.  `python3 scripts/check_spdx_licenses.py crates/pcb-ui-egui/Cargo.toml` (ADR-0013 transitive SPDX gate).
    2.  `cargo fmt --manifest-path crates/pcb-ui-egui/Cargo.toml -- --check`.
    3.  `cargo clippy --manifest-path crates/pcb-ui-egui/Cargo.toml --all-targets -- -D warnings`.
    4.  `cargo test --manifest-path crates/pcb-ui-egui/Cargo.toml -- --nocapture` (covering `state`, `platform`, `scene`, `wgpu::Backends::METAL`, and multi-frame headless `egui::Context` tests for `0 Hz` idle quiescence, stationary timeline slider rects, and shortcut dispatch).
*   **Rollback vs. Cutover:**
    *   *If `gpui-kit` wins:* delete `crates/pcb-ui-egui/`, `scripts/check_spdx_licenses.py`, and `.github/workflows/ui-egui.yml`, and remove `"crates/pcb-ui-egui"` from root [`Cargo.toml`](../../Cargo.toml).
    *   *If `eframe`/`egui` wins:* in one PR, delete `crates/pcb-ui/`, rename `crates/pcb-ui-egui/` to `crates/pcb-ui/` (updating package name, worker thread name, and `Cargo.lock`), replace `.github/workflows/ui.yml` with the `egui` job and full core-crate `paths:` triggers (removing `.github/workflows/ui-egui.yml`), and update [`README.md`](../../README.md), [`crates/README.md`](../../crates/README.md), and [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md).

## Alternatives Considered

### Alternative A: `storytold/craft-libs` (`craft-ui-shell`, `craft-ui-panels`, `craft-ui-canvas`, `craft-ui-widgets`)

*   **Pros**: Ships an integrated creative-app shell, dockable panel system, canvas framing helpers, and Material 3 / Aphrody dark theming on top of `egui`.
*   **Cons**: Not published on `crates.io`; its upstream workspace contract requires downstream apps to add `[patch.crates-io]` overrides pointing `egui` and `winit` to matching commit revisions of custom forks (`storytold/egui`, `storytold/winit`, plus local `vendor/wgpu-hal` patches in some workspaces). Its `deny.toml` also permits `BSL-1.0` alongside crate-level `MPL-2.0` exceptions, conflicting with [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md).
*   **Reason for Rejection**: Rejected by author: taking git-fork `[patch.crates-io]` maintenance dependencies and non-ADR-0013 transitive licenses crossed the stop-gate for this evaluation, prompting the pivot to stock `crates.io` `eframe`/`egui`.

### Alternative B: Third-Party `egui` Docking and Styling Crates (`egui_dock`, `egui_tiles`)

*   **Pros**: Adds drag-and-drop split panes, floating tabs, and custom panel layouts closer to IDE or creative-suite chrome.
*   **Cons**: Expands the transitive dependency and SPDX audit surface, introduces irrecoverable panel-closing and dock-serialization edge cases, and evaluates a composite ecosystem rather than stock `eframe`/`egui`.
*   **Reason for Rejection**: Rejected by author: Brett chose pure stock `eframe`/`egui` built-in panels (`TopBottomPanel`, `SidePanel`, `CentralPanel`) and dark visuals to keep the comparison clean and minimal.

### Alternative C: Keeping `eframe` `default_fonts` (`OFL-1.1` Amendment) or Loading macOS System Fonts at Runtime

*   **Pros**: Keeping `default_fonts` requires zero custom font code and tests stock `egui` fonts out of the box; loading macOS system fonts (`/System/Library/Fonts/SFNS.ttf` + `SFNSMono.ttf` / `Menlo`) avoids committing font binaries and uses native macOS San Francisco typography.
*   **Cons**: `epaint_default_fonts` carries `OFL-1.1` (and `Ubuntu-font-1.0` on earlier releases), requiring an upfront amendment to [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md) before knowing whether `egui` wins; loading macOS system fonts couples startup and headless CI tests to macOS filesystem paths, `.ttc` face indexing, and variable-font stroke-weight quirks in `egui`.
*   **Reason for Rejection**: Rejected by author: omitting `default_fonts` and embedding two `Apache-2.0` single-face `.ttf` files inside `crates/pcb-ui-egui` avoids upfront policy waivers, keeps headless CI metrics deterministic, and deletes cleanly with the crate if `gpui-kit` wins.

### Alternative D: Pure `epaint::Mesh` Batching for All Board Primitives (With Optional Overscan Pan)

*   **Pros**: Minimizes `epaint::Tessellator` work on large primitive counts and avoids world re-projection during short pans inside an overscan margin.
*   **Cons**: Raw `epaint::Mesh` triangles receive no CPU alpha-feathering, causing jagged edges on 45-degree diagonal tracks, circular vias, and round pads relative to `crates/pcb-ui` (while enabling hardware MSAA blurs `egui`'s font atlas). Also requires writing manual vertex/index triangulation for round track caps, circles, ovals, and rounded rectangles.
*   **Reason for Rejection**: Rejected by author: two-tier caching with feathered `Vec<egui::Shape>` for tracks, pads, and vias plus `Arc<epaint::Mesh>` strictly for translucent `0x40` pours preserves crisp edge quality without custom triangulation.

### Alternative E: Custom `egui_wgpu::Callback` Metal/WGSL Shader Pass From Day One

*   **Pros**: Enables GPU-side pan/zoom matrix transforms with dedicated copper MSAA or SDF anti-aliasing independent of `egui`'s font pass, keeping 120 Hz pan/zoom sub-millisecond on very large boards.
*   **Cons**: Adds WGSL shaders, vertex buffer lifecycle code, and tight coupling to `wgpu`'s breaking-release API for a throwaway comparison crate, and cannot exercise board drawing inside headless `egui::Context` CI tests.
*   **Reason for Rejection**: Rejected by author: reserved strictly as a future escalation if two-tier `egui::Shape` + pour `Arc<epaint::Mesh>` caching fails to hold `<= 16 ms/frame` on `combined_unit`.

### Alternative F: Active-Only `60 Hz` UI Polling (`request_repaint_after(16ms)`) With or Without Terminal Wake

*   **Pros**: Mirrors [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs) closely and removes the `repaint_pending: Arc<AtomicBool>` coalescer invariant.
*   **Cons**: Submits full immediate-mode `egui` frames at `60 Hz` during multi-second silent `i_overlay` pour passes when zero events arrive; without a worker wake hook, macOS window occlusion can also delay terminal status updates until pointer input returns.
*   **Reason for Rejection**: Rejected by author: coalesced worker push wakeups plus a `4 Hz` active-only elapsed timer eliminate silent-pass spinning while keeping `platform.rs` free of `egui` imports.

### Alternative G: Extracting a Shared Headless Crate (`crates/pcb-ui-core`) Upfront

*   **Pros**: Eliminates ~1,500 lines of duplicated state, worker, and world-space geometry code across `crates/pcb-ui` and `crates/pcb-ui-egui`.
*   **Cons**: Requires refactoring [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) before knowing which toolkit survives and leaves an extra excluded crate boundary to unwind or maintain after deleting the loser.
*   **Reason for Rejection**: Rejected by author: keeping `crates/pcb-ui` untouched and duplicating pure modules verbatim under a feature freeze keeps deletion of either losing crate atomic.

### Alternative H: Minimal Vertical-Slice Prototype Instead of Full Parity

*   **Pros**: Lower initial implementation effort if `egui` is discarded quickly.
*   **Cons**: Incomplete shells hide the exact interactions where `egui` and `gpui-kit` diverge—dense poured boards, stationary timeline scrubbing across digit rollovers, shortcut focus mediation, and cooperative cancellation.
*   **Reason for Rejection**: Rejected by author: Brett explicitly chose full functional parity so both toolkits can be judged under complete real workflows.

### Alternative I: `eframe` `glow` (OpenGL) Backend Instead of `wgpu` (Metal)

*   **Pros**: Smaller transitive dependency tree and faster cold compile than `wgpu`.
*   **Cons**: Apple deprecated OpenGL on macOS; Metal via `wgpu` is the supported modern macOS graphics stack and matches `gpui-kit`'s native Metal baseline.
*   **Reason for Rejection**: Deferred as fallback only: use `wgpu` Metal by default unless its transitive dependency graph hits an unavoidable ADR-0013 license blocker in Phase 0.

--------------------------------------------------------------------------------

## Non-Functional Requirements

*   **Performance & Latency:**
    *   Board pan, zoom, and layer toggle frame time `<= 16 ms` on `combined_unit` (312 nets, 564 footprints, 4 layers).
    *   Chrome-only repaints while `ScrubMode::Pinned` (4 Hz elapsed ticks, toolbar hovers, tooltips) must hit the Tier 2 scene cache in `O(1)` with zero world-to-screen re-projection.
    *   `TimelineStore::frame_at` seek latency `< 100 µs` (inherited from `pcb-trace`).
    *   Idle wakeup rate strictly `0 Hz` (`repaint_delay == Duration::MAX` in headless tests) whenever `!status.is_active()`.
    *   macOS quit latency (`Cmd+Q` and window close button) `<= 200 ms` wall-clock via idempotent `RunController::shutdown(SHUTDOWN_WAIT_LIMIT)` with zero disk I/O (`persist_window: false`).
*   **Safety, Licensing & Policy Compliance:**
    *   `[lints.rust] unsafe_code = "forbid"` plus all 11 workspace Clippy lints enforced with `-D warnings` across all targets.
    *   100% of direct and transitive dependencies in `crates/pcb-ui-egui/Cargo.lock` must pass [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)'s 10-license SPDX allowlist (zero `OFL-1.1`, `Ubuntu-font-1.0`, `MPL-2.0`, `BSL-1.0`, or `license: null` crates).
    *   Embedded fonts in `crates/pcb-ui-egui/assets/fonts/` must be pure `Apache-2.0` `.ttf` files with attribution preserved in `crates/pcb-ui-egui/assets/fonts/LICENSE`.
*   **Rollout, Isolation & Rollback:**
    *   `crates/pcb-ui-egui` stays excluded from root [`Cargo.toml`](../../Cargo.toml), adding zero dependencies or build time to `ubuntu-latest` CI ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)) or `cargo-mutants` ([`.github/workflows/mutants.yml`](../../.github/workflows/mutants.yml)).
    *   Standalone `.github/workflows/ui-egui.yml` uses its own concurrency group (`ui-egui-${{ github.ref }}`) and `rust-cache` workspace key, path-scoped during the bake-off and excluded from branch protection.
    *   Rollback (if `gpui-kit` wins) is a single commit deleting `crates/pcb-ui-egui/`, `scripts/check_spdx_licenses.py`, `.github/workflows/ui-egui.yml`, and the `"crates/pcb-ui-egui"` entry in root [`Cargo.toml`](../../Cargo.toml).

--------------------------------------------------------------------------------

### Additional Resources

*   [`docs/designs/gpui_kit_ui.md`](gpui_kit_ui.md) — Baseline `gpui-kit` desktop viewer design and workspace observation architecture.
*   [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md) — Fixed-width stationary timeline bar layout contract and slot width budgets.
*   [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md) — Workspace dependency tiers, SPDX license allowlist, `unsafe_code` rules, and excluded GUI crate boundary.
*   [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml) and [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) — Existing GPUI crate lints, dev profile, and macOS CI baseline.

### Future Improvements

*   **Custom `egui_wgpu::Callback` GPU viewport pass:** If `egui` wins and future boards exceed `combined_unit` density enough to push Tier 2 CPU projection past `16 ms`, migrate board rendering to a GPU uniform-transformed `wgpu` pass.
*   **Shared `crates/pcb-ui-core` extraction:** Only if a second UI frontend (such as a browser WASM target) is ever maintained concurrently with the winning desktop UI.
*   **Cross-platform / WASM support:** `eframe` natively supports Linux, Windows, and `wasm32-unknown-unknown` if cross-platform desktop or browser hosting becomes a priority after `egui` is selected.

--------------------------------------------------------------------------------

## Detailed Implementation Plan

Implementation proceeds in order: **Phase 0 Dependency & License Gate** (Items 1–3, stopping immediately if an unavoidable ADR-0013 violation surfaces), followed by **Headless Core & Font Assets** (Items 4–8), **Two-Tier Canvas & Stock `egui` Shell** (Items 9–11), and **Documentation & CI** (Items 12–13). No files inside [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml), [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml), or workspace library crates are modified.

### Target Files to Create/Modify

#### 1. [`Cargo.toml`](../../Cargo.toml) (Modify)

*   **Type / Scope:** Root Cargo workspace configuration.
*   **Rationale:** Keep `crates/pcb-ui-egui` isolated from root `Cargo.lock`, `ubuntu-latest` CI ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)), and `cargo-mutants` ([`.github/workflows/mutants.yml`](../../.github/workflows/mutants.yml)).
*   **Proposed Changes:** Update `exclude = ["crates/pcb-ui"]` to `exclude = ["crates/pcb-ui", "crates/pcb-ui-egui"]`. No other edits to root `Cargo.toml`.

#### 2. `scripts/check_spdx_licenses.py` (Create)

*   **Type / Scope:** Zero-dependency Python 3 SPDX license audit script (Phase 0 gate + CI step).
*   **Rationale:** Automate [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)'s 10-license SPDX allowlist across `eframe`/`wgpu`'s large transitive graph without adding a `cargo-deny` binary requirement.
*   **Proposed Changes:**
    *   Accept a `Cargo.toml` manifest path as CLI argument and invoke `cargo metadata --manifest-path <path> --format-version 1`.
    *   Parse compound SPDX expressions supporting parentheses, `OR`, `AND`, and `WITH` exceptions against the exact ADR-0013 allowlist: `{Apache-2.0, MIT, BSD-2-Clause, BSD-3-Clause, ISC, Zlib, Unicode-3.0, Unlicense, CC0-1.0, Apache-2.0 WITH LLVM-exception}`.
    *   Reject any resolved third-party package with `license: null` (`license_file`-only) or a non-passing expression, printing `<crate> <version>`, raw SPDX expression, and `cargo tree --manifest-path <path> -i <crate>` guidance before exiting non-zero.

#### 3. `crates/pcb-ui-egui/Cargo.toml` and `crates/pcb-ui-egui/Cargo.lock` (Create)

*   **Type / Scope:** Standalone excluded crate manifest and committed lockfile (Phase 0 gate).
*   **Rationale:** Pin stock `crates.io` `eframe`/`egui` with minimal ADR-0013-clean features, explicit macOS `wgpu` Metal backend activation, and full lint/dev-profile parity with [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml).
*   **Proposed Changes:**
    *   Declare `[package]` `name = "pcb-ui-egui"`, `version = "0.1.0"`, `edition = "2024"`, `license = "Apache-2.0"`, `publish = false`.
    *   Dependencies: `eframe` (`default-features = false`, `features = ["wgpu"]`), `egui` (`default-features = false`), `earcutr = "0.4"`, and path dependencies on `pcb-core`, `pcb-harness`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-svg`, `pcb-trace` (plus `tempfile = "3"` under `[dev-dependencies]`).
    *   Target-gated `[target.'cfg(target_os = "macos")'.dependencies]`: `wgpu = { version = "<exact minor matched to eframe>", default-features = false, features = ["metal"] }`.
    *   Duplicate `[lints.rust]` (`unsafe_code = "forbid"`), all 11 `[lints.clippy]` rules from root [`Cargo.toml`](../../Cargo.toml), and `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`) + `[profile.dev.package."*"] opt-level = 3` from [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml).
    *   **Phase 0 stop-gate:** Before creating UI modules, resolve `crates/pcb-ui-egui/Cargo.lock`, run `python3 scripts/check_spdx_licenses.py crates/pcb-ui-egui/Cargo.toml`, and verify `cargo tree --manifest-path crates/pcb-ui-egui/Cargo.toml -d` shows only a single `wgpu` major/minor version. If `wgpu`'s transitive tree fails ADR 0013, stop and evaluate `glow` or end the experiment.

#### 4. `crates/pcb-ui-egui/assets/fonts/Roboto-Regular.ttf`, `RobotoMono-Regular.ttf`, and `LICENSE` (Create)

*   **Type / Scope:** Embedded `Apache-2.0` UI font assets and license file.
*   **Rationale:** Supply deterministic proportional and monospace fonts without pulling `epaint_default_fonts` (`OFL-1.1` / `Ubuntu-font-1.0`).
*   **Proposed Changes:** Add single-face `Apache-2.0` `.ttf` files for proportional UI chrome and monospace timeline digits (verifying glyph coverage for `●` U+25CF and `·` U+00B7, or including an `Apache-2.0` fallback font if either glyph is absent), accompanied by the verbatim `Apache-2.0` `LICENSE` notice.

#### 5. `crates/pcb-ui-egui/src/fonts.rs` (Create)

*   **Type / Scope:** Shared font registration helper and unit tests.
*   **Rationale:** Guarantee identical font families and glyph metrics between macOS runtime startup and headless `egui::Context` CI tests.
*   **Proposed Changes:**
    *   Expose `pub fn install_fonts(ctx: &egui::Context)` building `egui::FontDefinitions::empty()`, embedding the `assets/fonts/*.ttf` bytes via `include_bytes!`, and binding them to `FontFamily::Proportional` and `FontFamily::Monospace`.
    *   Add unit tests running a warm-up `egui::Context::run` pass after `install_fonts` and asserting positive glyph advance widths for ASCII digits (`0`–`9`), `●`, and `·` in the respective families.

#### 6. `crates/pcb-ui-egui/src/state.rs` (Create)

*   **Type / Scope:** Headless application state model (`std` + workspace crates only; zero `egui` deps) and unit tests.
*   **Rationale:** Maintain exact behavioral parity for `EngineMode`, `ScrubMode`, `LayerVisibility`, `RunStatus`, `format_phase`, and `format_event_label` without modifying [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs).
*   **Proposed Changes:** Copy [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) and its full unit test suite verbatim.

#### 7. `crates/pcb-ui-egui/src/platform.rs` (Create)

*   **Type / Scope:** Headless fixture loader and persistent background routing worker (`std` + workspace crates only; zero `egui` deps) and unit tests.
*   **Rationale:** Preserve 1-slot mailbox coalescing, `PourPipeline` wrapping, worker pour deduplication, `catch_unwind` panic capture, and `PCB_FIXTURES_DIR` support while adding coalesced push wakeups and idempotent `<= 200 ms` shutdown.
*   **Proposed Changes:**
    *   Copy [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs) and its unit tests (renaming worker thread to `"pcb-ui-egui-worker"`).
    *   Add `pub fn with_wake(wake: Arc<dyn Fn() + Send + Sync>) -> Self` alongside `RunController::new()`, storing `repaint_pending: Arc<AtomicBool>` and `wake: Option<Arc<dyn Fn() + Send + Sync>>`, plus `pub fn clear_repaint_pending(&self)`.
    *   In `WorkerObserver::on_event` and terminal `mark_terminal` transitions, invoke `wake()` only when `repaint_pending.swap(true, Ordering::SeqCst) == false`.
    *   Add `shutdown_attempted: AtomicBool` to `RunController` so `shutdown(timeout)` waits at most once across `on_exit`, post-`run_native`, and `Drop` (eliminating the `400 ms` double-wait).
    *   Include actionable remediation copy mentioning `PCB_FIXTURES_DIR` when fixture discovery fails.
    *   Add unit tests verifying: (a) burst events fire `wake` once until `clear_repaint_pending()`, (b) terminal status always fires `wake`, and (c) a second `shutdown(200ms)` after an initial timeout returns immediately (`< 10 ms`).

#### 8. `crates/pcb-ui-egui/src/scene.rs` (Create)

*   **Type / Scope:** Headless world-space geometry, `f64` camera math, and Tier 1 caches (`std` + `pcb-core`/`pcb-svg`/`earcutr`; zero `egui` deps) and unit tests.
*   **Rationale:** Isolate `f64` nanometer precision and `earcutr` pour triangulation from `egui` types so all camera, culling, and triangulation invariants test cleanly without a UI context.
*   **Proposed Changes:**
    *   Extract `WorldAabb`, `Camera` (`world_to_local_px(p) -> (f32, f32)`, `local_px_to_world`, `zoom_at_local_px`, `pan_by_px`, `fit_board`, `visible_world_aabb`, and bit-exact cache key helper `cache_bits() -> (u64, u64, u64)`), `parse_hex_rgb`, `StaticBoardCache`, `PourMeshCache`, `track_aabb`, and `via_aabb` from [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs) together with all existing geometry/camera/triangulation unit tests.

#### 9. `crates/pcb-ui-egui/src/canvas.rs` (Create)

*   **Type / Scope:** Tier 2 screen-space `egui` canvas renderer, macOS gesture handler, opt-in diagnostics, and unit tests.
*   **Rationale:** Deliver crisp anti-aliased PCB rendering within `16 ms/frame` on `combined_unit` with `O(1)` chrome-only repaint cache hits and macOS pan/zoom gesture parity.
*   **Proposed Changes:**
    *   Define `BoardCanvasState`, `RenderCacheKey { run_id, frame_index, visibility, camera_bits, rect_bits, ppp_bits }`, `CachedScene { shapes: Vec<egui::Shape>, pour_meshes: Vec<Arc<epaint::Mesh>> }`, and `CanvasStats { rebuilds, hits, last_build_us }` (displayed only when `PCB_UI_STATS=1`).
    *   Implement `show_canvas(&mut self, ui: &mut egui::Ui, board_snapshot: Option<(&StaticBoardCache, &FrameSnapshot, u64)>, vis: &LayerVisibility)`:
        *   Allocate full `CentralPanel` rect with `Sense::click_and_drag()` and clip painter to `canvas_rect`.
        *   Resolve pending one-shot `fit_board` once `canvas_rect` has non-zero dimensions.
        *   Handle canvas-scoped macOS input: primary drag pan (`response.drag_delta()`), hovered `input.zoom_delta()` (pinch & `Cmd`/`Ctrl`+scroll anchored at pointer), hovered `MouseWheelUnit::Line` zoom anchored at pointer, and unmodified `MouseWheelUnit::Point` two-finger scroll pan.
        *   On Tier 2 key hit, submit cloned `shapes` and `Arc<epaint::Mesh>` pours in `O(1)`. On miss, cull by `WorldAabb`, project in `f64` to screen `egui::Pos2`, emit feathered `egui::Shape` primitives for outline/cutouts/keepouts/tracks/pads/vias (preserving rotated/oval/roundrect pads and `1.0 px` minimum track width), and build batched `Arc<epaint::Mesh>` buffers directly from Tier 1 `earcutr` triangle indices for translucent `0x40` pours.
    *   Add unit tests verifying Tier 2 cache hit on identical render key (`rebuilds == 1`, `hits >= 1`) and cache invalidation when camera, visibility, or `frame_index` changes.

#### 10. `crates/pcb-ui-egui/src/app.rs` (Create)

*   **Type / Scope:** Stock `egui` application shell, `Frame`-free `render_ui` seam, `eframe::App` implementation, and multi-frame headless `egui::Context` tests.
*   **Rationale:** Implement full UI parity using stock `TopBottomPanel`, `SidePanel`, and `CentralPanel` while exposing a deterministic headless test seam.
*   **Proposed Changes:**
    *   Define `EguiPcbViewerApp` owning `Arc<RunController>`, fixture list, `selected_fixture_id`, `board`, `reference`, `EngineMode`, `LayerVisibility`, `ScrubMode`, `active_run`, `static_store`, `error_banner`, `BoardCanvasState`, and layout-telemetry hooks (recording last timeline slider `Rect` for headless tests).
    *   Implement `pub fn render_ui(&mut self, ctx: &egui::Context)`:
        *   Clear `controller.clear_repaint_pending()` *before* reading `handle.event_count()` and `handle.status()`.
        *   Poll active-run state transitions (attaching terminal errors to `error_banner`) and schedule `ctx.request_repaint_after(Duration::from_millis(250))` strictly while `status.is_active()` (zero requests when idle).
        *   Dispatch global shortcuts (`F`, `Left`/`Right`, `1`–`9`) when `!ctx.wants_keyboard_input()` and no `ComboBox` popup is open; call `slider_response.surrender_focus()` on drag end so `Left`/`Right` never double-step.
        *   Render `TopBottomPanel::top` toolbar (fixed `200px` fixture `ComboBox`, `EngineMode` selectable strip, Run/Stop, `Fit (F)`, status dot + summary) and conditional dismissible inline error banner.
        *   Render `SidePanel::left` (`220px`, non-closable) with copper layer checkboxes + `pcb_svg::layer_color` swatches + `[1]`–`[9]` hints and 5 structural overlay checkboxes.
        *   Render `TopBottomPanel::bottom` (`44px`) matching [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md): `<`, `>`, `Slider::new(...).show_value(false)` with computed `slider_width = (available_width - FIXED_SLOTS_WIDTH).max(120.0)`, fixed `72px` `Live`/`Live ●` toggle, fixed `104px` right-aligned `RichText::monospace` counter, and fixed `320px` clipped truncated `event_label` with `.on_hover_text(full_label)`.
        *   Render `CentralPanel::default().frame(egui::Frame::NONE.fill(Color32::from_rgb(0x0f, 0x17, 0x2a)))` delegating to `canvas.show_canvas(...)`.
    *   Implement `eframe::App`: `update` checks `ctx.input(|i| i.viewport().close_requested())` -> `controller.cancel_active()` and calls `self.render_ui(ctx)`; `on_exit` invokes `controller.shutdown(SHUTDOWN_WAIT_LIMIT)`.
    *   Add multi-frame headless `egui::Context::run` unit tests (initializing via `fonts::install_fonts` + warm-up frame):
        *   Assert `full_output.viewport_output[&ViewportId::ROOT].repaint_delay == Duration::MAX` in `KiCadReference`, `Finished`, `Cancelled`, and `Error` states (`0 Hz` idle).
        *   Assert `repaint_delay <= Duration::from_millis(250)` while `Running`.
        *   Assert identical timeline slider `Rect` left and right X coordinates across `"1 / 1"` -> `"99999 / 99999"`, `"Live"` <-> `"Live ●"`, and short vs. long event labels at `1280×820`.
        *   Assert single-step `Left`/`Right`, `F`, and `1`–`9` shortcuts without double-stepping after slider interaction.
        *   Assert panic-free frame rendering on `sample_breakout`.

#### 11. `crates/pcb-ui-egui/src/main.rs` (Create)

*   **Type / Scope:** macOS desktop entry point and `wgpu` Metal backend test.
*   **Rationale:** Wire `eframe::run_native` cleanly with Metal backend pinning, embedded fonts, dark visuals, disabled global UI zoom, disabled window persistence, and idempotent `<= 200 ms` exit.
*   **Proposed Changes:**
    *   Configure `eframe::NativeOptions`: `viewport` title `"PCB Router Viewer (egui)"` + `inner_size([1280.0, 820.0])`, `persist_window: false`, `renderer: eframe::Renderer::Wgpu`, and `WgpuConfiguration` pinned to `wgpu::Backends::METAL` on macOS.
    *   In the creation callback: call `fonts::install_fonts(&cc.egui_ctx)`, apply `cc.egui_ctx.set_visuals(egui::Visuals::dark())`, set `cc.egui_ctx.options_mut(|o| o.zoom_with_keyboard = false)`, construct `Arc::new(RunController::with_wake(...))` wrapping a cloned `egui::Context::request_repaint()`, and return `EguiPcbViewerApp::new(...)`.
    *   Ensure idempotent `controller.shutdown(SHUTDOWN_WAIT_LIMIT)` runs on exit after `eframe::run_native` returns.
    *   Add `#[cfg(target_os = "macos")] #[test]` asserting `wgpu::Instance::enabled_backend_features().contains(wgpu::Backends::METAL)`.

#### 12. `crates/pcb-ui-egui/README.md` (Create)

*   **Type / Scope:** Crate documentation.
*   **Rationale:** Document side-by-side macOS launch commands (`pcb-ui` vs. `pcb-ui-egui`), `PCB_FIXTURES_DIR`, `PCB_UI_STATS=1`, and `--manifest-path` local verification commands (matching [`crates/pcb-ui/README.md`](../../crates/pcb-ui/README.md)).
*   **Proposed Changes:** Add concise Overview, Running (side-by-side commands), Architecture, Verification, and Post-Evaluation Cleanup instructions.

#### 13. `.github/workflows/ui-egui.yml` (Create)

*   **Type / Scope:** Standalone macOS GitHub Actions workflow.
*   **Rationale:** Validate formatting, lints, headless tests, and ADR-0013 SPDX licensing on `macos-latest` without touching [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) or doubling CI cost on unrelated core-crate PRs.
*   **Proposed Changes:**
    *   Trigger on `push`/`pull_request` to `main` with `paths:` scoped to `crates/pcb-ui-egui/**`, `scripts/check_spdx_licenses.py`, `.github/workflows/ui-egui.yml`, plus `workflow_dispatch`.
    *   Use concurrency group `ui-egui-${{ github.ref }}` and `Swatinem/rust-cache@v2` with `workspaces: crates/pcb-ui-egui`.
    *   Run on `macos-latest` with `dtolnay/rust-toolchain@stable` (`clippy`, `rustfmt`):
        1.  `python3 scripts/check_spdx_licenses.py crates/pcb-ui-egui/Cargo.toml`
        2.  `cargo fmt --manifest-path crates/pcb-ui-egui/Cargo.toml -- --check`
        3.  `cargo clippy --manifest-path crates/pcb-ui-egui/Cargo.toml --all-targets -- -D warnings`
        4.  `cargo test --manifest-path crates/pcb-ui-egui/Cargo.toml -- --nocapture`

### Verification Plan

*   **Phase 0 License & Dependency Gate:**
    *   `python3 scripts/check_spdx_licenses.py crates/pcb-ui-egui/Cargo.toml` (0 violations; 0 `license: null` crates).
    *   `cargo tree --manifest-path crates/pcb-ui-egui/Cargo.toml -d` (confirm single `wgpu` version; no `epaint_default_fonts`, no `option-ext`).
*   **Compilation/Build & Workspace Isolation:**
    *   `cargo build --manifest-path crates/pcb-ui-egui/Cargo.toml` and `cargo build --release --manifest-path crates/pcb-ui-egui/Cargo.toml`.
    *   `cargo test --workspace` and `cargo clippy --workspace --all-targets -- -D warnings` (confirm zero regressions to root workspace).
    *   `git diff crates/pcb-ui .github/workflows/ui.yml` is empty.
*   **Static Analysis & Formatting:**
    *   `cargo fmt --manifest-path crates/pcb-ui-egui/Cargo.toml -- --check`
    *   `cargo clippy --manifest-path crates/pcb-ui-egui/Cargo.toml --all-targets -- -D warnings` (verifying `unsafe_code = "forbid"` + all 11 Clippy lints).
*   **Automated Unit & Headless UI Tests:**
    *   `cargo test --manifest-path crates/pcb-ui-egui/Cargo.toml -- --nocapture` covering:
        *   `fonts.rs`: embedded `Apache-2.0` font registration and `0`–`9` / `●` / `·` glyph metrics.
        *   `state.rs`, `platform.rs`, `scene.rs`: full parity suites + wake-coalescing + idempotent shutdown timeout tests.
        *   `canvas.rs`: Tier 2 cache hit on identical render key and invalidation on camera/frame/visibility changes.
        *   `app.rs`: multi-frame headless `egui::Context` tests for `0 Hz` idle (`repaint_delay == Duration::MAX`), active `4 Hz` timer, stationary timeline slider endpoints across digit rollovers / `Live` toggle / long labels, and non-double-stepping shortcuts.
        *   `main.rs`: `wgpu::Instance::enabled_backend_features().contains(wgpu::Backends::METAL)`.
*   **Manual macOS Side-by-Side Verification (CUJ 1–3):**
    *   Launch both `cargo run --release --manifest-path crates/pcb-ui/Cargo.toml` and `PCB_UI_STATS=1 cargo run --release --manifest-path crates/pcb-ui-egui/Cargo.toml`.
    *   Verify `sample_breakout` and `combined_unit` (312 nets, 564 footprints, 4 layers): crisp diagonal tracks/vias/pours, `<= 16 ms` pan/zoom build latency, trackpad pinch and two-finger pan feel, `O(1)` Tier 2 cache hits while `ScrubMode::Pinned`, stationary timeline bar and hover tooltips, `0%` idle CPU after animations settle, and `<= 200 ms` exit on both `Cmd+Q` and window close mid-`combined_unit` run.

--------------------------------------------------------------------------------

*Drafted with EGM*
