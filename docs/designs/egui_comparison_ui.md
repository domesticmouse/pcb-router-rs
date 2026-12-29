# Stock `eframe`/`egui` Comparison Desktop PCB Viewer (`pcb-ui-egui`)

*   **Author:** Brett Morgan
*   **Status:** Implemented
*   **Date:** 2026-12-28

--------------------------------------------------------------------------------

## Overview

`pcb-router-rs` ships an interactive desktop PCB viewer and live routing timeline in [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) built on `gpui-kit = "1"` (excluded from root [`Cargo.toml`](../../Cargo.toml)). That viewer lets developers pan and zoom across KiCad fixtures, toggle copper and structural layers, run `PourPipeline<GridRouter>` and `PourPipeline<ShapeRouter>` on a background worker, and scrub live routing timelines.

This design specifies a full-parity comparison desktop viewer in a standalone sibling crate (`crates/pcb-ui-egui`, also excluded from root [`Cargo.toml`](../../Cargo.toml)) built on stock `crates.io` `eframe`/`egui` with built-in panels, `egui::Visuals::dark()`, a macOS `wgpu` Metal backend, and embedded `Apache-2.0` fonts. The crate leaves [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) and all workspace library crates unmodified so the author can run both apps side by side on macOS, choose the toolkit with the preferred look and feel, and delete the losing crate in a single PR.

## The Problem

Evaluating whether `gpui-kit` or immediate-mode `eframe`/`egui` is the better long-term desktop toolkit for `pcb-router-rs` cannot be answered from synthetic demos or stripped-down shells:

1.  **Toolkit feel depends on real PCB workloads.** Dense multi-layer boards such as `combined_unit` (312 nets, 564 footprints, 4 copper layers with `earcutr`-triangulated pours) expose concrete differences in typography clarity, dark-theme contrast, pan/zoom responsiveness, trackpad pinch/scroll physics, and timeline scrubbing behavior that synthetic demos hide.
2.  **Comparing toolkits must not destabilize the existing viewer or core workspace.** Modifying [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml), leaking GUI dependencies into root [`Cargo.toml`](../../Cargo.toml) or `ubuntu-latest` CI, introducing git-forked dependencies, or breaking [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)'s SPDX license allowlist would create permanent maintenance drag for a temporary evaluation where one UI crate will be deleted.
3.  **Immediate-mode UI pitfalls can skew the comparison.** Without explicit guardrails for `eframe`/`egui`—omitting `OFL-1.1` default font crates, enabling macOS `wgpu` Metal explicitly, preserving `f64` world-space caching and anti-aliased geometry, achieving `0 Hz` self-scheduled idle repaints, keeping timeline controls stationary, and bounding `Cmd+Q` shutdown to `<= 200 ms`—avoidable implementation bugs would masquerade as toolkit flaws.

**Proposed solution:** Build `crates/pcb-ui-egui` as a self-contained excluded sibling crate that reuses the unmodified workspace libraries (`pcb-core`, `pcb-trace`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-harness`, `pcb-svg`) and delivers full functional parity with stock `eframe`/`egui` panels. Gate the crate on a Phase 0 ADR-0013 transitive license audit (`cargo-deny`), validate it headlessly in a standalone macOS GitHub Actions workflow, and define atomic rollback and cutover steps once a winner is chosen.

## Goals

*   **Full functional parity with `crates/pcb-ui`:** Support all 10 repository KiCad fixtures via `PCB_FIXTURES_DIR` (falling back to `pcb_harness::default_fixtures_dir()`, workspace `fixtures/kicad`, and defaulting to `sample_breakout` in read-only `KiCad Reference` mode), `PourPipeline<GridRouter>` and `PourPipeline<ShapeRouter>` live routing on a persistent 1-slot background worker with cooperative cancellation, per-layer copper toggles plus the 5 structural overlay toggles (`Outline`, `Pads`, `Vias`, `Keepouts`, `Pours`) in [`pcb_core::layer_color`](../../crates/pcb-core/src/color.rs) dark colors (re-exported by [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs)), `f64`-nanometer cursor-anchored pan/zoom and fit-to-board, stationary fixed-width timeline scrubbing with hover tooltips, global shortcuts (`F`, `Left`/`Right`, `1`–`9`), and non-fatal inline error banners.
*   **Stock `eframe`/`egui` layout and visuals:** Use stock `crates.io` `eframe`/`egui` built-in panels (`egui::Panel::top`, `egui::Panel::bottom`, `egui::Panel::left`, `CentralPanel`) and `egui::Visuals::dark()` with no third-party docking or styling crates, giving the window a distinct macOS title (`"PCB Router Viewer (egui)"`, `1280×820`) for side-by-side comparison.
*   **Strict policy, safety, and zero-waiver license compliance:** Enforce `unsafe_code = "forbid"` plus the full workspace Clippy lint set, omit `epaint_default_fonts` (`OFL-1.1`) in favor of verified `Apache-2.0` proportional and monospace `.ttf` fonts, omit `eframe`'s `persistence` (`MPL-2.0`) and `clipboard` features, and verify the entire resolved transitive dependency graph against [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md) using `cargo-deny` in a Phase 0 gate before writing UI code.
*   **macOS runtime responsiveness and power hygiene:** Keep board rendering anti-aliased and within `<= 16 ms/frame` on `combined_unit` using Tier 1 world-space caching (`StaticBoardCache` + `PourMeshCache` + `WorldAabb` culling, matching `crates/pcb-ui`), achieve verifiable `0 Hz` self-scheduled idle repaints (`repaint_delay == Duration::MAX`) via worker push wakeups plus a `4 Hz` active-only elapsed timer, and exit with status `0` within `<= 200 ms` on `Cmd+Q` and window close.
*   **Headless GitHub CI validation without workspace regressions:** Keep `crates/pcb-ui-egui` under `[workspace] exclude` in root [`Cargo.toml`](../../Cargo.toml) with its own committed `Cargo.lock` and validate formatting, `clippy --all-targets -- -D warnings`, unit tests (including headless `egui::Context` smoke/quiescence tests and a `wgpu::Backends::METAL` assertion), and `cargo-deny` license checks in a standalone, path-scoped macOS workflow (`.github/workflows/ui-egui.yml`).
*   **Zero edits to `crates/pcb-ui` and atomic deletion:** Leave [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml), [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml), and all workspace library crates unmodified so deleting either losing crate after hands-on evaluation is a single PR.

## Non-Goals

*   **Using `storytold/craft-libs` or any git-pinned/forked UI dependencies:** Excluded because its contract requires downstream `[patch.crates-io]` overrides (`storytold/egui`, `storytold/winit`, `vendor/wgpu-hal`) and permits non-ADR-0013 licenses.
*   **Third-party `egui` docking or theming crates (`egui_dock`, `egui_tiles`):** Out of scope; the comparison evaluates stock `eframe`/`egui` panels and visuals.
*   **On-disk window or layout persistence (`eframe` `persistence` feature):** Disabled to avoid `MPL-2.0` (`option-ext`) and stale cross-run layout state under `~/Library/Application Support/`.
*   **Extracting a shared `pcb-ui-core` library crate during the evaluation:** Deferred to avoid upfront refactoring of [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) before a toolkit winner is chosen.
*   **Tier 2 screen-space mesh caching, custom `egui_wgpu::Callback` WGSL shaders, or runtime perf HUDs in v1:** Deferred unless hands-on profiling of Tier 1 world-space caching breaches `16 ms/frame` on `combined_unit`.
*   **Features beyond `crates/pcb-ui` parity:** No net highlighting, DRC overlay, event-log drawer, timed animated replay, board editing, router parameter tuning, clipboard copy/paste, or OS file-picker dialogs.
*   **Linux, Windows, or `wasm32-unknown-unknown` build targets:** The comparison crate targets macOS desktop usability and `macos-latest` GitHub CI only.
*   **Long-term maintenance of both UI crates:** Only one UI crate will remain in the repository after hands-on evaluation.

## Open Questions

None. All blocking font-license, rendering, wakeup, and shutdown decisions are resolved below.

## Critical User Journeys (CUJs)

### CUJ 1: Interactive Board and Layer Exploration

*   **Given:** The user launches `pcb-ui-egui` on macOS from the repository workspace (opening `sample_breakout` in read-only `KiCad Reference` mode, falling back to the first alphabetically sorted fixture if absent) alongside or independent of `pcb-ui`, and selects a dense multi-layer fixture such as `combined_unit` or `drum_sequencer`.
*   **When:** The user drags with the primary button to pan, uses two-finger trackpad scroll to pan, pinches or uses modifier+scroll/mouse-wheel to zoom anchored at the cursor, presses `F` (or clicks Fit), and toggles copper layers (`1`–`9` or sidebar checkboxes) and the 5 structural overlays (`Outline`, `Pads`, `Vias`, `Keepouts`, `Pours`).
*   **Then:** The board renders inside a borderless dark `#0f172a` `CentralPanel` with anti-aliased copper tracks (`>= 1.0 px`), pads, vias, concave substrate/keepout fills, and translucent `earcutr`-triangulated pours in `pcb_core::layer_color` colors (re-exported by `pcb-svg`), updates within `16 ms/frame` without jittering at high zoom, handles macOS gestures without triggering `egui` global UI scaling, and schedules `0 Hz` idle repaints once animations settle.

### CUJ 2: Live Routing Playback and Stationary Timeline Scrubbing

*   **Given:** A fixture is loaded and the user switches `EngineMode` to `GridRouter` or `ShapeRouter` (or clicks Run).
*   **When:** Routing executes on the persistent background worker, emitting plane fanout, PathFinder net events, `post_opt` (post-routing trace optimization) updates, and copper pour refills; the user watches live updates across digit rollovers (`9 / 9` -> `1000 / 1000`), toggles `Live` off/on, drags the scrub slider or presses `<` / `>` / `Left` / `Right` while pinned, and hovers over a truncated event label.
*   **Then:** Live progress wakes the UI via worker push notifications (and updates elapsed time at `4 Hz` during silent `i_overlay` polygon-boolean pour passes), the scrub slider's left and right pixel endpoints never shift across label changes, digit rollovers, or `Live` <-> `Live •` swaps, hovering a truncated label displays the full text in a tooltip without stealing shortcut focus, pinned scrubbing reuses the memoized `FrameSnapshot` without re-locking `TimelineStore`, and dragging back to the live edge (or clicking `Live`) resumes live follow-head mode.

### CUJ 3: Engine Switching, Error Recovery, and Bounded macOS Shutdown

*   **Given:** A heavy routing run (such as `combined_unit` under `GridRouter`) is actively executing on the background worker (or fixture loading encounters a missing/corrupt file).
*   **When:** The user switches modes to `ShapeRouter` or `KiCad Reference`, switches to another fixture, clicks Stop, or quits the application via `Cmd+Q` or the macOS window close button.
*   **Then:** Mode/fixture switches cancel the active run cooperatively at the next boundary and coalesce to only the latest request (preventing overlapping ~512 MiB routing heaps), non-fatal load/routing/panic errors display a dismissible inline error banner naming `PCB_FIXTURES_DIR` when fixture discovery fails, and `Cmd+Q` or window close triggers cancellation and exits with status `0` within a single bounded `<= 200 ms` budget (never double-waiting `400 ms`).

### CUJ 4: Phase 0 Gate, Headless CI Verification, and Post-Evaluation Cleanup

*   **Given:** A PR adds `crates/pcb-ui-egui` (excluded in root [`Cargo.toml`](../../Cargo.toml)) and `.github/workflows/ui-egui.yml` without modifying [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) or workspace library crates.
*   **When:** GitHub Actions runs `.github/workflows/ui-egui.yml` on `macos-latest` and the author later completes hands-on comparison and chooses either `gpui-kit` or `eframe`/`egui`.
*   **Then:** CI passes `cargo deny check licenses`, `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings` (with `unsafe_code = "forbid"`), and `cargo test` (including headless `egui::Context` smoke/`0 Hz` idle quiescence checks and a `wgpu::Backends::METAL` assertion); afterward, deleting the losing crate removes all of its code, lockfile, `deny.toml`, workspace exclude entry, and workflow file in a single PR.

## Technical Plan (Architecture)

### 1. Workspace and Crate Boundaries

`crates/pcb-ui-egui` sits alongside untouched [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) under `[workspace] exclude` in root [`Cargo.toml`](../../Cargo.toml). All core observation, timeline, routing, pour, fixture-loading, and color-palette crates remain unmodified.

```text
Main Cargo Workspace (unmodified; ubuntu-latest CI + cargo-mutants)
+-------------------------------------------------------------------------+
|  pcb-core          pcb-trace          pcb-harness          pcb-svg      |
|  (RouteObserver,   (TimelineStore,    (manifest/fixture    (re-exports  |
|   RouteEvent,       FrameSnapshot)     loader, no DRC)      layer_color)|
|   layer_color)                                                          |
|                                                                         |
|  pcb-router-grid   pcb-router-shape   pcb-pour                          |
|  (GridRouter)      (ShapeRouter)      (PourPipeline::route_observed)    |
+-----------------------------------+-------------------------------------+
                                    | path dependencies
Excluded Sibling GUI Crate (macos-latest CI in ui-egui.yml; own Cargo.lock)
+-----------------------------------v-------------------------------------+
|  crates/pcb-ui-egui (crates.io eframe/egui, wgpu Metal, earcutr)        |
|   +- deny.toml      ADR-0013 license allowlist for cargo-deny           |
|   +- assets/fonts/  embedded Apache-2.0 proportional + monospace TTFs   |
|   +- src/state.rs   zero-egui state (EngineMode, ScrubMode, Visibility) |
|   +- src/platform.rs zero-egui worker + push wake + <=200ms shutdown    |
|   +- src/scene.rs   zero-egui f64 Camera, WorldAabb, Tier 1 caches      |
|   +- src/canvas.rs  z-ordered egui::Shape + pour Mesh render & gestures |
|   +- src/app.rs     Frame-free render_ui(ui), embedded fonts, panels    |
|   +- src/main.rs    eframe::run_native bootstrap + Metal/quit wiring    |
+-------------------------------------------------------------------------+
```

Because excluded crates cannot inherit `[workspace.lints]` or root `[profile.*]`, `crates/pcb-ui-egui/Cargo.toml` duplicates:

*   `[lints.rust] unsafe_code = "forbid"` and all 11 `[lints.clippy]` rules from root [`Cargo.toml`](../../Cargo.toml).
*   `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`) and `[profile.dev.package."*"] opt-level = 3` from [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml) so `wgpu`, `earcutr`, `i_overlay`, and routing dependencies run at full speed during local `cargo run` evaluation.

### 2. Dependencies, Fonts, and Phase 0 License Gate

*   **Minimal `eframe` / `egui` features:** Depend on stock `crates.io` `eframe` and `egui` with default features disabled and only `wgpu_no_default_features` enabled (pairing with an explicit macOS `wgpu` Metal dependency below). Explicitly omit `default_fonts` (drops `epaint_default_fonts` under `OFL-1.1` / `Ubuntu-font-1.0`), `persistence` (drops `directories` -> `option-ext` under `MPL-2.0`), `clipboard` (unused; no text input or copy/paste UI), `glow`, `x11`, and `wayland`.
*   **Explicit macOS `wgpu` Metal activation:** Disabling `eframe` default features strips `wgpu`'s backend feature flags, which compiles and passes headless tests while panicking at runtime on macOS. Add a macOS target-gated `wgpu` dependency matched to `eframe`'s `wgpu` minor version with only the `metal` feature enabled, verify zero duplicate `wgpu` trees via `cargo tree -d`, pin `WgpuConfiguration` to `wgpu::Backends::METAL` in `main.rs`, and assert Metal backend enablement in `cargo test`.
*   **Embedded `Apache-2.0` fonts:** Vendor two verified `Apache-2.0` single-face `.ttf` files under `crates/pcb-ui-egui/assets/fonts/` (`Roboto-Regular.ttf` from `googlefonts/roboto-2` tag `v2.138` for proportional UI text and symbols `•` / `·`, plus `DroidSansMono.ttf` from `google/fonts` `apache/droidsansmono/` for monospace timeline digits) and register them via a small helper in `src/app.rs` used by both runtime startup and headless `egui::Context` tests.
*   **Phase 0 `cargo-deny` license gate:** Before writing UI modules, commit a self-contained `crates/pcb-ui-egui/deny.toml` encoding [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)'s exact 10-license SPDX allowlist (rejecting `OFL-1.1`, `MPL-2.0`, `BSL-1.0`, and unlicensed crates), resolve `crates/pcb-ui-egui/Cargo.lock`, and run `cargo deny check licenses`. Using `cargo-deny` avoids maintaining a bespoke SPDX parser outside `crates/pcb-ui-egui/` and deletes atomically with the crate if `gpui-kit` wins. If `wgpu`'s Metal-only transitive graph hits an unavoidable ADR-0013 blocker, evaluate `glow` as a Phase 0 contingency or stop the experiment before writing application code.

### 3. Tier 1 PCB Rendering Architecture (`src/scene.rs` + `src/canvas.rs`)

To match [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs)'s visual parity, `f64` nanometer precision, and simplicity for a comparison crate, v1 uses the same Tier 1 world-space caching strategy without premature Tier 2 screen-space caching:

```text
Board + Memoized FrameSnapshot (Arc<FrameSnapshot> cached per (run_id, frame_index))
        |
        v  rebuilt only on fixture load / run_id / pour_revision
+----------------------------------------------------------------------+
| Tier 1 — World-Space Cache (src/scene.rs, zero egui deps, i64/f64)   |
|  • StaticBoardCache: outline, cutouts, keepouts (with earcutr tris   |
|    for concave fills), pads, layer_order                             |
|  • PourMeshCache: earcutr triangles + WorldAabb per (run, rev, zone) |
|  • Camera: f64 pan subtraction (+Y up nm -> +Y down screen px)       |
+-------------------------------+--------------------------------------+
                                | on paint: WorldAabb cull + f64->f32 projection
                                v
+----------------------------------------------------------------------+
| Z-Ordered Painter Submission (src/canvas.rs)                         |
|  1. #0f172a backdrop + #0d2219 substrate fill + #facc15 outline/cuts |
|  2. Translucent 0x40 copper pours (egui::Shape::Mesh from Tier 1)    |
|  3. Keepout fills (0x38, earcutr mesh for concave) + 1.0 px strokes  |
|  4. Bottom-to-top feathered copper tracks (0xe6, min 1.0 px width)   |
|  5. Pads (0xeb; SMD in layer color, THT #d4a017, drills #0f172a)     |
|  6. Vias (#e2e8f0 outer ring, #0f172a drill)                         |
+----------------------------------------------------------------------+
```

*   **Snapshot memoization:** `EguiPcbViewerApp` caches `(run_id, frame_index, Arc<FrameSnapshot>)` so pan, zoom, hover, and `4 Hz` elapsed-time repaints never re-lock `TimelineStore` or reconstruct `FrameSnapshot`.
*   **Draw order and anti-aliasing parity:** Tracks, pads, vias, and strokes render as feathered `egui::Shape` primitives (preserving CPU alpha-feathering without hardware MSAA font blur), while translucent `0x40` pours and concave outline/cutout/keepout fills render via `egui::Shape::Mesh(Arc<egui::epaint::Mesh>)` projected directly from Tier 1 `earcutr` triangles in exact z-order matching [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs).
*   **Measured escalation path:** If hands-on profiling on `combined_unit` breaches `16 ms/frame`, pre-tessellating feathered shapes into independently keyed `Arc<egui::epaint::Mesh>` buckets (and optionally overscan `Mesh::translate`) is documented in [Future Improvements](#future-improvements) rather than built speculatively in v1.

### 4. Push Wakeups (`0 Hz` Idle) and Single-Owner `<= 200 ms` Shutdown (`src/platform.rs`)

`src/state.rs` and `src/platform.rs` copy the zero-GPUI logic and unit tests from [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) and [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs) verbatim, with two targeted changes in `src/platform.rs`:

1.  **Worker push wakeups (zero `egui` imports in `platform.rs`):**
    *   `RunController` accepts an optional `on_update` callback (wired in `main.rs`'s `app_creator` closure directly to a cloned `egui::Context::request_repaint()`, which is already thread-safe and internally coalesced by `egui`/`eframe`).
    *   `WorkerObserver::on_event` and terminal status transitions (`Finished`, `Cancelled`, `Error`) invoke `on_update` so live progress and completion wake the UI immediately without polling.
    *   While `status.is_active()`, `render_ui` schedules a `4 Hz` (`250 ms`) repaint timer solely to update the elapsed-time display during silent `i_overlay` (synchronous polygon-boolean) pour passes. When `!status.is_active()`, `render_ui` schedules zero repaints so `egui` reports `repaint_delay == Duration::MAX` (`0 Hz` self-scheduled idle repaints).
2.  **Single-owner, idempotent `<= 200 ms` macOS shutdown:**
    *   `RunController` is constructed inside `eframe::run_native`'s `app_creator` (where `egui::Context` already exists) and owned solely by `EguiPcbViewerApp`—eliminating any construction-order conflict or post-`run_native` cleanup handle.
    *   `eframe::App::on_exit` is the guaranteed macOS `Cmd+Q` and window-close teardown path, invoking `RunController::shutdown(SHUTDOWN_WAIT_LIMIT)` (`200 ms`); `close_requested()` in `eframe::App::ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame)` (`eframe 0.38.1`) acts as an opportunistic early non-blocking `cancel_active()` trigger for window-close events.
    *   An atomic guard ensures `shutdown(timeout)` waits at most once across `on_exit` and `Drop` (eliminating any `400 ms` double-wait hazard) and immediately returns the current `worker_exited` state on repeat calls. If the worker is still inside synchronous `i_overlay` at the `200 ms` deadline, the thread is detached and terminated by OS process exit.
    *   Window persistence is explicitly disabled (`persist_window: false`) so teardown performs zero disk I/O.

### 5. Stock `egui` Panel Layout, Stationary Timeline Bar, and Input Arbitration (`src/app.rs` + `src/main.rs`)

```text
+---------------------------------------------------------------------------------------------------+
| egui::Panel::top — Toolbar                                                                        |
|  [Fixture ComboBox 200px] [KiCad Ref | GridRouter | ShapeRouter] [Run/Stop] [Fit (F)]  • Status   |
+---------------------------------------------------------------------------------------------------+
| (Optional inline dismissible error banner when error_banner.is_some())                            |
+----------------------+----------------------------------------------------------------------------+
| egui::Panel::left    | CentralPanel (borderless #0f172a fill)                                     |
| (220px, non-closing) |                                                                            |
|  COPPER LAYERS       |   Board Viewport (Canvas)                                                  |
|   [■] F.Cu [1]       |   • Left-drag pan, two-finger scroll pan                                   |
|   [■] In1.Cu [2]     |   • Trackpad pinch + Cmd/Ctrl/Alt+scroll + wheel-line cursor zoom          |
|   ...                |   • Clip rect strictly bounded to CentralPanel                             |
|  OVERLAYS (5 exact)  |                                                                            |
|   [x] Outline        |                                                                            |
|   [x] Pads           |                                                                            |
|   [x] Vias           |                                                                            |
|   [x] Keepouts       |                                                                            |
|   [x] Pours          |                                                                            |
+----------------------+----------------------------------------------------------------------------+
| egui::Panel::bottom (44px) — Stationary Fixed-Width Timeline Bar                                  |
|  [< 28px] [> 28px] [==== Slider (min 120px) ====] [Live • 72px] [104px mono] [320px trunc+tip]    |
+---------------------------------------------------------------------------------------------------+
```

*   **Fixed-width toolbar and stationary timeline bar:**
    *   Lock the fixture selector to `200 px` so switching between `sample_breakout` and `drum_sequencer_riser` never shifts the mode strip.
    *   In routed modes (`GridRouter`, `ShapeRouter`), replicate [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md)'s slot budgets (`<` and `>` step buttons at `28 px` each, slider minimum `120 px` with inline numeric readout disabled, `Live`/`Live •` button `72 px`, right-aligned monospace counter `104 px`, clipped truncated `event_label` `320 px` with full-text hover tooltip). In `KiCadReference` mode, display the same read-only hint copy as `crates/pcb-ui`.
*   **macOS gesture parity and shortcut arbitration:**
    *   Disable `egui`'s default keyboard UI zoom so `Cmd+`/`Cmd-`/`Cmd+0` never distort chrome.
    *   Gate pan/zoom strictly on the canvas region: primary-button drag pans; hovered trackpad pinch, `Cmd`/`Ctrl`/`Alt`+scroll, and discrete wheel lines zoom anchored at the cursor (with `zoom_delta` taking precedence over line scroll so modifier+wheel never double-zooms); unmodified two-finger point scroll pans.
    *   Dispatch global shortcuts (`F`, `Left`/`Right`, `1`–`9`) centrally whenever `!ctx.egui_wants_keyboard_input()`, no `ComboBox` popup is open, and `!modifiers.command && !modifiers.ctrl` (matching [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs)). Release slider focus on click/drag completion so `Left`/`Right` never double-step.
*   **Headless testing seam (`render_ui`):** Keep UI layout, state transitions, shortcut handling, and canvas painting inside a `Frame`-free `render_ui(&mut self, ui: &mut egui::Ui)` method so headless `egui::Context` tests can verify panic-free rendering and `0 Hz` idle quiescence without a display server or test-only production telemetry fields.

### 6. Headless CI Validation and Post-Evaluation Cutover

*   **Standalone macOS workflow (`.github/workflows/ui-egui.yml`):** Mirror [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) on `macos-latest` (including `permissions: contents: read` and `cancel-in-progress: ${{ github.event_name == 'pull_request' }}`) with isolated concurrency (`ui-egui-${{ github.ref }}`) and cache (`Swatinem/rust-cache@v2` with `workspaces: crates/pcb-ui-egui`), path-scoped during the evaluation to `crates/pcb-ui-egui/**`, `.github/workflows/ui-egui.yml`, and `workflow_dispatch` (kept out of branch protection). Core-crate `paths:` triggers are intentionally omitted during the short evaluation to avoid doubling macOS CI minutes on core PRs. Execute:
    1.  `cargo deny check licenses` against `crates/pcb-ui-egui/deny.toml` (ADR-0013 transitive SPDX gate).
    2.  `cargo fmt --manifest-path crates/pcb-ui-egui/Cargo.toml -- --check`.
    3.  `cargo clippy --manifest-path crates/pcb-ui-egui/Cargo.toml --all-targets -- -D warnings`.
    4.  `cargo test --manifest-path crates/pcb-ui-egui/Cargo.toml -- --nocapture` (covering `state`, `platform`, `scene`, `wgpu::Backends::METAL`, and headless `egui::Context` smoke + `0 Hz` idle quiescence tests).
*   **Rollback vs. Cutover:**
    *   *If `gpui-kit` wins:* delete `crates/pcb-ui-egui/` and `.github/workflows/ui-egui.yml`, and remove `"crates/pcb-ui-egui"` from root [`Cargo.toml`](../../Cargo.toml).
    *   *If `eframe`/`egui` wins:* in one PR, delete `crates/pcb-ui/`, rename `crates/pcb-ui-egui/` to `crates/pcb-ui/` (updating package name, worker thread name, window title `"PCB Router Viewer (egui)"` -> `"PCB Router Viewer"`, and `Cargo.lock`), remove `"crates/pcb-ui-egui"` from root [`Cargo.toml`](../../Cargo.toml), replace `.github/workflows/ui.yml` with the `egui` job and full core-crate `paths:` triggers (removing `.github/workflows/ui-egui.yml`), and update [`README.md`](../../README.md), [`crates/README.md`](../../crates/README.md), and [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md).

## Risks & Mitigations

*   **Phase 0 `wgpu` Metal SPDX blocker (`glow` fallback breaks Metal parity):** If `wgpu`'s Metal-only transitive graph pulls an unavoidable forbidden license, falling back to deprecated OpenGL (`glow`) would break Metal-vs-Metal parity with `gpui-kit`. *Mitigation:* Run `cargo deny check licenses` in Phase 0 before writing UI code; treat `glow` strictly as a Phase 0-only contingency (explicitly noting the backend asymmetry) or stop the experiment immediately.
*   **Dense-board frame budget (`> 16 ms/frame` on `combined_unit` or larger boards):** Tier 1 re-projects visible primitives on every camera and chrome-repaint frame. *Mitigation:* Verify `combined_unit` (312 nets, 564 footprints, 4 layers) manually in `--release`; if active pan/zoom or pinned chrome ticks breach `16 ms`, escalate to pre-tessellated `Arc<egui::epaint::Mesh>` caching (documented in [Future Improvements](#future-improvements)) rather than building it speculatively in v1.
*   **Transitive `unsafe` FFI and vendored font provenance:** `eframe`/`wgpu`/`winit`/`objc2` introduce transitive FFI `unsafe` code, and vendoring wrong font releases could introduce `OFL-1.1`. *Mitigation:* Enforce `unsafe_code = "forbid"` in `crates/pcb-ui-egui`, pin exact `Apache-2.0` upstream font releases with verbatim `LICENSE` files, and keep the crate isolated from root [`Cargo.toml`](../../Cargo.toml).
*   **Code drift between duplicated `crates/pcb-ui` and `crates/pcb-ui-egui`:** Copying `state.rs`, `platform.rs`, and world-space `scene.rs` creates drift risk if both crates remain long-term. *Mitigation:* Time-box the toolkit evaluation and freeze `crates/pcb-ui` features until one crate is deleted; note that core-crate API changes on `main` will not automatically trigger `ui-egui.yml` during the evaluation.
*   **Narrow-window timeline clipping (`< 756 px`):** Fixed-width timeline slots (`496 px` right-hand controls + `56 px` step buttons + `120 px` min slider + `84 px` padding/gaps = `756 px`) clip below `~756 px`, matching [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md). *Mitigation:* Treat `1280×820` as the evaluation baseline without designing a speculative narrow-window layout.
*   **Cold `macos-latest` CI latency:** First-run `wgpu` compilation on `macos-latest` adds several minutes of CI wall-clock time. *Mitigation:* Isolate `Swatinem/rust-cache@v2` to `crates/pcb-ui-egui`, path-scope `ui-egui.yml`, and keep it out of branch protection.

## Alternatives Considered

### Alternative A: `storytold/craft-libs` (`craft-ui-shell`, `craft-ui-panels`, `craft-ui-canvas`, `craft-ui-widgets`)

*   **Pros:** Ships an integrated creative-app shell, dockable panel system, canvas framing helpers, and Material 3 / Aphrody dark theming on top of `egui`.
*   **Cons:** Not published on `crates.io`; its upstream workspace contract requires downstream apps to add `[patch.crates-io]` overrides pointing `egui` and `winit` to custom forks (`storytold/egui`, `storytold/winit`, plus local `vendor/wgpu-hal` patches in some workspaces). Its `deny.toml` also permits `BSL-1.0` alongside crate-level `MPL-2.0` exceptions, conflicting with [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md).
*   **Reason for Rejection:** Maintaining git-fork `[patch.crates-io]` overrides and non-ADR-0013 transitive licenses violates the workspace dependency policy and adds disproportionate maintenance cost for a temporary evaluation crate.

### Alternative B: Third-Party `egui` Docking and Styling Crates (`egui_dock`, `egui_tiles`)

*   **Pros:** Adds drag-and-drop split panes, floating tabs, and custom panel layouts closer to IDE or creative-suite chrome.
*   **Cons:** Expands the transitive dependency and SPDX audit surface, introduces irrecoverable panel-closing and dock-serialization edge cases, and evaluates a composite ecosystem rather than stock `eframe`/`egui`.
*   **Reason for Rejection:** Built-in `TopBottomPanel`, `SidePanel`, and `CentralPanel` match `crates/pcb-ui`'s fixed 3-region layout with zero extra dependencies and keep the evaluation focused on stock `eframe`/`egui`.

### Alternative C: Keeping `eframe` `default_fonts` (`OFL-1.1` Amendment) or Loading macOS System Fonts at Runtime

*   **Pros:** Keeping `default_fonts` requires zero custom font code; loading macOS system fonts (`/System/Library/Fonts/SFNS.ttf` + `SFNSMono.ttf` / `Menlo`) avoids committing font binaries and uses native macOS typography.
*   **Cons:** `epaint_default_fonts` carries `OFL-1.1` (and `Ubuntu-font-1.0` on earlier releases), requiring an upfront amendment to [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md) before knowing whether `egui` wins; loading macOS system fonts couples startup and headless CI tests to macOS filesystem paths, `.ttc` face indexing, and variable-font stroke-weight quirks in `egui`.
*   **Reason for Rejection:** Omitting `default_fonts` and embedding two verified `Apache-2.0` single-face `.ttf` files avoids upfront policy waivers, keeps headless CI deterministic, and deletes with the crate if `gpui-kit` wins.

### Alternative D: Pure `epaint::Mesh` Batching for All Board Primitives (With Optional Overscan Pan)

*   **Pros:** Minimizes `epaint::Tessellator` work on large primitive counts and avoids world re-projection during short pans inside an overscan margin.
*   **Cons:** Raw `epaint::Mesh` triangles receive no CPU alpha-feathering, causing jagged edges on 45-degree diagonal tracks, circular vias, and round pads relative to `crates/pcb-ui` (while enabling hardware MSAA blurs `egui`'s font atlas). Also requires manual vertex/index triangulation for round track caps, circles, ovals, and rounded rectangles.
*   **Reason for Rejection:** Rendering tracks, pads, and vias as feathered `egui::Shape` primitives (and using `egui::Shape::Mesh` only for `earcutr`-triangulated pours and concave board/keepout polygons) preserves anti-aliased edge quality without custom primitive triangulation.

### Alternative E: Custom `egui_wgpu::Callback` Metal/WGSL Shader Pass From Day One

*   **Pros:** Enables GPU-side pan/zoom matrix transforms with dedicated copper MSAA or SDF anti-aliasing independent of `egui`'s font pass, keeping 120 Hz pan/zoom sub-millisecond on very large boards.
*   **Cons:** Adds WGSL shaders, vertex buffer lifecycle code, and tight coupling to `wgpu`'s breaking-release API for a temporary comparison crate, and cannot exercise board drawing inside headless `egui::Context` CI tests.
*   **Reason for Rejection:** Disproportionate complexity for v1; reserved as a future escalation only if Tier 1 and pre-tessellated `Arc<egui::epaint::Mesh>` caching fail to hold `<= 16 ms/frame` on `combined_unit`.

### Alternative F: Active-Only `60 Hz` UI Polling (`request_repaint_after(16ms)`) With or Without Terminal Wake

*   **Pros:** Mirrors [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs) closely and requires no callback hook in `platform.rs`.
*   **Cons:** Submits full immediate-mode `egui` frames at `60 Hz` during multi-second silent `i_overlay` pour passes when zero events arrive; without a worker wake hook, macOS window occlusion can delay terminal status updates until pointer input returns.
*   **Reason for Rejection:** Worker push wakeups wired to `ctx.request_repaint()` plus a `4 Hz` active-only elapsed timer eliminate silent-pass spinning while keeping `platform.rs` free of `egui` imports.

### Alternative G: Extracting a Shared Headless Crate (`crates/pcb-ui-core`) Upfront

*   **Pros:** Eliminates ~1,500 lines of duplicated state, worker, and world-space geometry code across `crates/pcb-ui` and `crates/pcb-ui-egui`.
*   **Cons:** Requires refactoring [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml) before knowing which toolkit survives and leaves an extra excluded crate boundary to unwind or maintain after deleting the loser.
*   **Reason for Rejection:** Keeping `crates/pcb-ui` unmodified and duplicating pure modules verbatim under a feature freeze keeps deletion of either losing crate atomic.

### Alternative H: Minimal Vertical-Slice Prototype Instead of Full Parity

*   **Pros:** Lower initial implementation effort if `egui` is discarded quickly.
*   **Cons:** Incomplete shells hide the exact interactions where `egui` and `gpui-kit` diverge—dense poured boards, stationary timeline scrubbing across digit rollovers, shortcut focus mediation, and cooperative cancellation.
*   **Reason for Rejection:** Full functional parity is required to evaluate both toolkits under identical real PCB routing workflows.

### Alternative I: `eframe` `glow` (OpenGL) Backend Instead of `wgpu` (Metal)

*   **Pros:** Smaller transitive dependency tree and faster cold compile than `wgpu`.
*   **Cons:** Apple deprecated OpenGL on macOS; Metal via `wgpu` is the supported modern macOS graphics stack and matches `gpui-kit`'s native Metal baseline.
*   **Reason for Rejection:** Deferred as a Phase 0-only fallback if `wgpu`'s Metal transitive dependency graph hits an unavoidable ADR-0013 license blocker.

## Non-Functional Requirements

*   **Performance & Latency:**
    *   Board pan, zoom, and layer toggle frame time `<= 16 ms` on `combined_unit` (312 nets, 564 footprints, 4 layers).
    *   Chrome-only repaints while `ScrubMode::Pinned` (`4 Hz` elapsed ticks, toolbar hovers, tooltips) reuse the memoized `Arc<FrameSnapshot>` without re-locking `TimelineStore`.
    *   `TimelineStore::frame_at` seek latency `< 100 µs` (inherited design target from [`docs/designs/gpui_kit_ui.md`](gpui_kit_ui.md) / `pcb-trace`).
    *   Self-scheduled idle repaint rate strictly `0 Hz` (`repaint_delay == Duration::MAX` in headless tests) whenever `!status.is_active()`.
    *   macOS quit latency (`Cmd+Q` and window close button) `<= 200 ms` wall-clock via idempotent `RunController::shutdown(SHUTDOWN_WAIT_LIMIT)` with zero disk I/O (`persist_window: false`).
*   **Safety, Licensing & Policy Compliance:**
    *   `[lints.rust] unsafe_code = "forbid"` plus all 11 workspace Clippy lints enforced with `-D warnings` across all targets.
    *   100% of direct and transitive dependencies in `crates/pcb-ui-egui/Cargo.lock` must pass [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)'s 10-license SPDX allowlist via `cargo-deny` (zero `OFL-1.1`, `Ubuntu-font-1.0`, `MPL-2.0`, `BSL-1.0`, or unlicensed crates).
    *   Embedded fonts in `crates/pcb-ui-egui/assets/fonts/` must be `Apache-2.0`-licensed `.ttf` files with attribution preserved in `crates/pcb-ui-egui/assets/fonts/LICENSE`.
*   **Rollout, Isolation & Rollback:**
    *   `crates/pcb-ui-egui` stays excluded from root [`Cargo.toml`](../../Cargo.toml), adding zero dependencies or build time to `ubuntu-latest` CI ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)). Because [`.github/workflows/mutants.yml`](../../.github/workflows/mutants.yml) watches `crates/**`, PRs touching `crates/pcb-ui-egui` still run the lightweight `mutants-pr-plan` job, which exits with 0 discovered mutants and schedules 0 mutation shards.
    *   Standalone `.github/workflows/ui-egui.yml` uses its own concurrency group (`ui-egui-${{ github.ref }}`) and `rust-cache` workspace key, path-scoped during the evaluation and excluded from branch protection.
    *   Rollback (if `gpui-kit` wins) is a single PR deleting `crates/pcb-ui-egui/` and `.github/workflows/ui-egui.yml`, and removing `"crates/pcb-ui-egui"` from root [`Cargo.toml`](../../Cargo.toml).

## Additional Resources

*   [`docs/designs/gpui_kit_ui.md`](gpui_kit_ui.md) — Baseline `gpui-kit` desktop viewer design and workspace observation architecture.
*   [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md) — Fixed-width stationary timeline bar layout contract and slot width budgets.
*   [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md) — Workspace dependency tiers, SPDX license allowlist, `unsafe_code` rules, and excluded GUI crate boundary.
*   [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml) and [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) — Existing GPUI crate lints, dev profile, and macOS CI baseline.

## Future Improvements

*   **Pre-tessellated `Arc<egui::epaint::Mesh>` caching & overscan pan:** If `egui` wins and hands-on profiling on `combined_unit` or larger boards exceeds `16 ms/frame`, pre-tessellate feathered `egui::Shape` primitives via `epaint::Tessellator` into independently keyed `Vec<Arc<egui::epaint::Mesh>>` buckets (static+pads, pours, dynamic routes) and optionally apply overscan-padded `Mesh::translate(delta_px)` on pure-pan frames before escalating to custom WGSL shaders.
*   **Custom `egui_wgpu::Callback` GPU viewport pass:** Only if pre-tessellated `Mesh` caching and overscan pan still breach `16 ms/frame` on very dense boards.
*   **Shared `crates/pcb-ui-core` extraction:** Only if a second UI frontend (such as a browser WASM target) is ever maintained concurrently with the winning desktop UI.
*   **Cross-platform / WASM support:** `eframe` natively supports Linux, Windows, and `wasm32-unknown-unknown` if cross-platform desktop or browser hosting becomes a priority if `egui` is selected.

--------------------------------------------------------------------------------

## Detailed Implementation Plan

Implementation proceeds in order: **Phase 0 Dependency & License Gate** (Items 1–3 + stub `src/main.rs`, stopping immediately if an unavoidable ADR-0013 violation surfaces), followed by **Phase 1 Headless Core & Font Assets** (Items 4–7 + Phase 1 `mod` declarations in `src/main.rs`, verified with `cargo test`), **Phase 2 Canvas & Stock `egui` Shell** (Items 8–10), and **Phase 3 Documentation & CI** (Items 11–12). No files inside [`crates/pcb-ui`](../../crates/pcb-ui/Cargo.toml), [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml), or workspace library crates are modified.

### Target Files to Create/Modify

#### 1. [`Cargo.toml`](../../Cargo.toml) (Modify)

*   **Type / Scope:** Root Cargo workspace configuration.
*   **Rationale:** Keep `crates/pcb-ui-egui` isolated from root `Cargo.lock` and `ubuntu-latest` CI ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)).
*   **Proposed Changes:** Update `exclude = ["crates/pcb-ui"]` to `exclude = ["crates/pcb-ui", "crates/pcb-ui-egui"]` (later extended with `"crates/pcb-wasm"`, so root [`Cargo.toml`](../../Cargo.toml) now sets `exclude = ["crates/pcb-ui", "crates/pcb-ui-egui", "crates/pcb-wasm"]`). No other edits to root `Cargo.toml`.

#### 2. [`crates/pcb-ui-egui/deny.toml`](../../crates/pcb-ui-egui/deny.toml) (Create)

*   **Type / Scope:** Self-contained `cargo-deny` license configuration (Phase 0 gate + CI step).
*   **Rationale:** Enforce [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)'s 10-license SPDX allowlist across the transitive dependency graph using standard `cargo-deny` (handling compound `OR`/`AND`/`WITH`/parentheses and legacy `/` expressions) with zero files outside `crates/pcb-ui-egui/`.
*   **Proposed Changes:**
    *   Configure `[licenses]` with `version = 2`, `allow = ["Apache-2.0", "MIT", "BSD-2-Clause", "BSD-3-Clause", "ISC", "Zlib", "Unicode-3.0", "Unlicense", "CC0-1.0", "Apache-2.0 WITH LLVM-exception"]`, and `unused-allowed-license = "allow"`.
    *   Reject all unlisted licenses (`OFL-1.1`, `Ubuntu-font-1.0`, `MPL-2.0`, `BSL-1.0`) and unlicensed (`license = null`) third-party crates by default.

#### 3. [`crates/pcb-ui-egui/Cargo.toml`](../../crates/pcb-ui-egui/Cargo.toml), `crates/pcb-ui-egui/Cargo.lock`, and Phase 0 stub [`crates/pcb-ui-egui/src/main.rs`](../../crates/pcb-ui-egui/src/main.rs) (Create)

*   **Type / Scope:** Standalone excluded crate manifest, committed lockfile, and initial buildable stub entry point (Phase 0 gate).
*   **Rationale:** Pin exact `crates.io` `eframe`/`egui`/`wgpu` versions with minimal ADR-0013-clean features, explicit macOS `wgpu` Metal activation, and full lint/dev-profile parity with [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml). A minimal stub `src/main.rs` (`fn main() {}`) makes Phase 0 `cargo metadata`/`cargo tree`/`cargo deny` and Phase 1 `cargo test` buildable before Item 10 replaces it.
*   **Proposed Changes:**
    *   Declare `[package]` `name = "pcb-ui-egui"`, `version = "0.1.0"`, `edition = "2024"`, `license = "Apache-2.0"`, `publish = false`.
    *   Dependencies: `eframe = { version = "0.38.1", default-features = false, features = ["wgpu_no_default_features"] }`, `egui = { version = "0.38.1", default-features = false }`, `earcutr = "0.4"`, and path dependencies on `pcb-core`, `pcb-harness`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-svg`, `pcb-trace` (plus `tempfile = "3"` under `[dev-dependencies]`). Omit `clipboard`, `default_fonts`, and `persistence`.
    *   Target-gated `[target.'cfg(target_os = "macos")'.dependencies]`: `wgpu = { version = "30", default-features = false, features = ["metal"] }`.
    *   Duplicate `[lints.rust]` (`unsafe_code = "forbid"`), all 11 `[lints.clippy]` rules from root [`Cargo.toml`](../../Cargo.toml), and `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`) + `[profile.dev.package."*"] opt-level = 3` from [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml).
    *   Create stub `crates/pcb-ui-egui/src/main.rs` (`fn main() {}`).
    *   **Phase 0 stop-gate:** Resolve `crates/pcb-ui-egui/Cargo.lock`, run `cargo deny --manifest-path crates/pcb-ui-egui/Cargo.toml check licenses`, and verify `cargo tree --manifest-path crates/pcb-ui-egui/Cargo.toml -d` shows a single `wgpu` major/minor version and zero `epaint_default_fonts` / `option-ext` crates. If `wgpu`'s transitive tree fails ADR-0013, stop and evaluate `glow` or end the experiment.

#### 4. `crates/pcb-ui-egui/assets/fonts/Roboto-Regular.ttf`, `DroidSansMono.ttf`, and `LICENSE` (Create)

*   **Type / Scope:** Embedded `Apache-2.0` UI font assets and license file.
*   **Rationale:** Supply deterministic proportional and monospace fonts without pulling `epaint_default_fonts` (`OFL-1.1` / `Ubuntu-font-1.0`).
*   **Proposed Changes:**
    *   Vendor `Roboto-Regular.ttf` from `googlefonts/roboto-2` release tag `v2.138` (`Apache-2.0`, covering Latin-1 `·` U+00B7 and bullet `•` U+2022).
    *   Vendor `DroidSansMono.ttf` from `google/fonts` `apache/droidsansmono/` (`Apache-2.0`, covering ASCII monospace timeline counter digits `0`–`9` and `/`).
    *   Commit the verbatim `Apache-2.0` `LICENSE` notice alongside the two `.ttf` files (no third fallback font file).

#### 5. [`crates/pcb-ui-egui/src/state.rs`](../../crates/pcb-ui-egui/src/state.rs) (Create)

*   **Type / Scope:** Headless application state model (`std` + workspace crates only; zero `egui` deps) and unit tests.
*   **Rationale:** Maintain exact behavioral parity for `EngineMode`, `ScrubMode`, `LayerVisibility` (copper layers plus the 5 structural overlays: `outline`, `pads`, `vias`, `keepouts`, `pours`), `RunStatus`, `format_phase`, and `format_event_label` without modifying [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs).
*   **Proposed Changes:** Copy [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) and its full unit test suite verbatim.

#### 6. [`crates/pcb-ui-egui/src/platform.rs`](../../crates/pcb-ui-egui/src/platform.rs) (Create)

*   **Type / Scope:** Headless fixture loader and persistent background routing worker (`std` + workspace crates only; zero `egui` deps) and unit tests.
*   **Rationale:** Preserve 1-slot mailbox coalescing, `PourPipeline` wrapping, worker pour deduplication (deduplicating unchanged `FilledZone` `Arc`s against `last_pours` on the worker thread before calling `TimelineStore::push_deduped_pours`), `catch_unwind` panic capture, and `PCB_FIXTURES_DIR` support (defaulting to `pcb_harness::default_fixtures_dir()`, workspace `fixtures/kicad`) while adding push wakeups and idempotent `<= 200 ms` shutdown.
*   **Proposed Changes:**
    *   Copy [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs) and its unit tests (renaming worker thread to `"pcb-ui-egui-worker"`).
    *   Add `pub fn with_on_update(on_update: Arc<dyn Fn() + Send + Sync>) -> Self` alongside `RunController::new()`, storing `on_update: Option<Arc<dyn Fn() + Send + Sync>>` (no `repaint_pending` coalescer in `platform.rs`; `egui::Context::request_repaint()` is already thread-safe and internally coalesced).
    *   Invoke `on_update()` in `WorkerObserver::on_event` and in `mark_terminal` on terminal status transitions.
    *   Add `shutdown_attempted: AtomicBool` to `RunController` so `shutdown(timeout) -> bool` waits at most once across `on_exit` and `Drop`, and on subsequent calls returns the current `guard.worker_exited` flag immediately without waiting.
    *   Include an error message naming `PCB_FIXTURES_DIR` when fixture discovery fails.
    *   Add unit tests verifying: (a) `on_update` fires on events and terminal status transitions, and (b) a second `shutdown(200ms)` after an initial timeout returns immediately (`< 10 ms`) with the current `worker_exited` boolean.

#### 7. [`crates/pcb-ui-egui/src/scene.rs`](../../crates/pcb-ui-egui/src/scene.rs) (Create)

*   **Type / Scope:** Headless world-space geometry, `f64` camera math, and Tier 1 caches (`std` + `pcb-core`/`pcb-svg`/`earcutr`; zero `egui` deps) and unit tests.
*   **Rationale:** Isolate `f64` nanometer precision and `earcutr` triangulation from `egui` types so all camera, culling, and triangulation invariants can be tested without a UI context.
*   **Proposed Changes:**
    *   Extract `WorldAabb`, `Camera` (keeping `pub fn world_to_local_px(&self, wx_nm: f64, wy_nm: f64) -> (f64, f64)` verbatim alongside `local_px_to_world`, `zoom_at_local_px`, `pan_by_px`, `fit_board`, `visible_world_aabb`), `parse_hex_rgb`, `StaticBoardCache`, `PourMeshCache`, `track_aabb`, and `via_aabb` from [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs) together with all existing geometry/camera/triangulation unit tests. Unlike [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs) (which skips `earcutr` when `holes.is_empty() && outer.vertices.len() <= 4` and stores `Vec<usize>` indices), `PourMeshCache` in [`crates/pcb-ui-egui/src/scene.rs`](../../crates/pcb-ui-egui/src/scene.rs) unconditionally runs `earcutr` on all `>= 3`-vertex pour polygons (handling 4-vertex concave darts) and stores `Vec<u32>` indices (`CachedPourPoly::Triangles { indices: Vec<u32>, .. }`, falling back to `DirectRing` only when triangulation yields no triangles).
    *   Promote extracted internals needed by `src/canvas.rs` (`StaticBoardCache` fields, `layer_color_rgb`, `CachedPolygon`, `CachedPad` and `is_visible`, `CachedKeepout`, `CachedKeepoutGeom`, `CachedPourPoly`, `CachedZoneMesh`, `PourMeshCache::get_or_build`, `track_aabb`, `via_aabb`) to `pub(crate)`.
    *   Add `CachedPolygon` (boundary `vertices`, `earcutr` `Vec<u32>` `indices`, and `aabb`) to pre-triangulate `board.outline_polygon`, `board.cutouts`, and `CachedKeepoutGeom::Polygon` via `earcutr` inside `StaticBoardCache` so `canvas.rs` can render concave fills as `egui::Shape::Mesh` without using `convex_polygon`.
    *   **Phase 1 checkpoint:** Add `mod platform; mod scene; mod state;` to stub `src/main.rs` and confirm `cargo test --manifest-path crates/pcb-ui-egui/Cargo.toml` passes.

#### 8. [`crates/pcb-ui-egui/src/canvas.rs`](../../crates/pcb-ui-egui/src/canvas.rs) (Create)

*   **Type / Scope:** Tier 1 screen-space `egui` canvas renderer, macOS gesture handler, and unit tests.
*   **Rationale:** Deliver anti-aliased PCB rendering within `16 ms/frame` on `combined_unit` with exact z-order and macOS pan/zoom gesture parity to [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs).
*   **Proposed Changes:**
    *   Define `BoardCanvasState` (holding `Camera`, `PourMeshCache`, and `pending_fit: bool`) and `pub(crate) struct CanvasFrame<'a> { pub run_id: u64, pub static_cache: &'a StaticBoardCache, pub snapshot: &'a FrameSnapshot }`.
    *   Add local projection helper `world_to_screen_pos(camera: &Camera, rect: egui::Rect, wx_nm: f64, wy_nm: f64) -> egui::Pos2` wrapping `Camera::world_to_local_px`.
    *   Implement `show_canvas(&mut self, ui: &mut egui::Ui, frame: Option<CanvasFrame<'_>>, vis: &LayerVisibility)`:
        *   Allocate full `CentralPanel` rect with `Sense::click_and_drag()` and clip painter to `canvas_rect`.
        *   Resolve pending one-shot `fit_board` once `canvas_rect` has non-zero dimensions.
        *   Handle canvas-scoped macOS input: primary drag pan (`response.drag_delta()`); when hovered, apply `input.zoom_delta()` (trackpad pinch & `Cmd`/`Ctrl`+scroll anchored at pointer) first—only falling back to `MouseWheelUnit::Line` (`1.1_f64.powf(delta_y as f64)`) or `Alt`+scroll zoom when `zoom_delta == 1.0` so modifier+wheel never double-zooms—and unmodified `MouseWheelUnit::Point` two-finger scroll pan via `Camera::pan_by_px`.
        *   Cull by `WorldAabb`, project in `f64` to screen `egui::Pos2`, and submit all layers in exact z-order into a single `Painter`: `#0d2219` substrate fill (`egui::Shape::Mesh(Arc<egui::epaint::Mesh>)` from Tier 1 `earcutr` triangles) + `#facc15` outline (`1.5 px`) & cutouts (`1.3 px`) -> bottom-to-top translucent `0x40` copper pours (`egui::Shape::Mesh(Arc<egui::epaint::Mesh>)` from `PourMeshCache`) -> keepouts (`0x38` fill via `egui::Shape::Mesh` for concave polygons + `#fb923c` `1.0 px` stroke) -> bottom-to-top feathered copper tracks (`0xe6`, `>= 1.0 px` width) -> pads (`0xeb`, SMD in layer color, THT `#d4a017`, drills `#0f172a`, preserving rotated/oval/roundrect shapes) -> vias (`#e2e8f0` ring, `#0f172a` drill).

#### 9. [`crates/pcb-ui-egui/src/app.rs`](../../crates/pcb-ui-egui/src/app.rs) (Create)

*   **Type / Scope:** Stock `egui` application shell, embedded font registration helper, `Frame`-free `render_ui` seam, `eframe::App` implementation, and headless `egui::Context` tests.
*   **Rationale:** Implement full UI parity using stock `egui::Panel::top`, `egui::Panel::bottom`, `egui::Panel::left`, and `CentralPanel` with a lightweight headless smoke/quiescence test seam and no test-only production telemetry fields.
*   **Proposed Changes:**
    *   Implement `pub(crate) fn install_fonts(ctx: &egui::Context)` inline in `src/app.rs` using `egui::FontDefinitions::empty()` + `include_bytes!("../assets/fonts/Roboto-Regular.ttf")` (`FontFamily::Proportional`, plus secondary fallback in `FontFamily::Monospace`) and `include_bytes!("../assets/fonts/DroidSansMono.ttf")` (`FontFamily::Monospace`).
    *   Define `EguiPcbViewerApp` owning `RunController` (sole owner), fixture list, `selected_fixture_id`, `board`, `reference` (`RoutingSolution` from fixture load), `static_cache: Option<StaticBoardCache>`, `static_store: Option<(u64, Arc<RwLock<TimelineStore>>)>` (holding the 1-frame `KiCadReference` snapshot and static `run_id`), `memoized_frame: Option<(u64, usize, Arc<FrameSnapshot>)>`, `memoized_event_label: Option<(u64, usize, String)>`, `EngineMode`, `LayerVisibility`, `ScrubMode`, `active_run`, `error_banner`, `BoardCanvasState`, and `last_seen_status: RunStatus`.
    *   Implement `pub fn render_ui(&mut self, ui: &mut egui::Ui)`:
        *   Poll active-run state transitions (attaching terminal errors to `error_banner`), refresh `memoized_frame` only when `(run_id, frame_index)` changes, and schedule `ctx.request_repaint_after(Duration::from_millis(250))` strictly while `status.is_active()` (zero requests when idle).
        *   Dispatch global shortcuts (`F`, `Left`/`Right`, `1`–`9`) when `!ctx.egui_wants_keyboard_input()`, no `ComboBox` popup is open, and `!modifiers.command && !modifiers.ctrl`; call `slider_response.surrender_focus()` on `clicked() || drag_stopped()` so `Left`/`Right` never double-step.
        *   Render `egui::Panel::top` toolbar (fixed `200 px` fixture `ComboBox`, `EngineMode` selectable strip, Run/Stop, `Fit (F)`, status dot + summary) and conditional dismissible inline error banner.
        *   Render `egui::Panel::left` (`220 px`, non-closable) with copper layer checkboxes + `pcb_svg::layer_color` swatches (re-exported from [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs)) + `[1]`–`[9]` hints and the 5 exact structural overlay checkboxes (`Outline`, `Pads`, `Vias`, `Keepouts`, `Pours`).
        *   Render `egui::Panel::bottom` (`44 px`) matching [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md): `<` (`28 px`), `>` (`28 px`), `Slider::new(...).show_value(false)` with `slider_width = (available_width - FIXED_SLOTS_WIDTH).max(120.0)` (where `FIXED_SLOTS_WIDTH = 28.0 + 28.0 + 72.0 + 104.0 + 320.0 + 5.0 * ui.spacing().item_spacing.x`), fixed `72 px` `Live`/`Live •` toggle, fixed `104 px` right-aligned `RichText::monospace` counter, and fixed `320 px` clipped truncated `event_label` with `.on_hover_text(full_label)`.
        *   Render `CentralPanel::default().frame(egui::Frame::NONE.fill(Color32::from_rgb(0x0f, 0x17, 0x2a)))` delegating to `canvas.show_canvas(...)`.
    *   Implement `eframe::App`: `ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame)` checks `ctx.input(|i| i.viewport().close_requested())` -> `controller.cancel_active()` and calls `self.render_ui(ui)`; `on_exit` invokes `controller.shutdown(SHUTDOWN_WAIT_LIMIT)` (guaranteed `Cmd+Q` + window-close path).
    *   Add headless `egui::Context` unit tests (initializing via `install_fonts`):
        *   Assert panic-free frame rendering on `sample_breakout`.
        *   Assert `full_output.viewport_output[&ViewportId::ROOT].repaint_delay == Duration::MAX` in `KiCadReference`, `Finished`, `Cancelled`, and `Error` states (`0 Hz` self-scheduled idle repaints), and `repaint_delay <= Duration::from_millis(250)` while `Running`.

#### 10. [`crates/pcb-ui-egui/src/main.rs`](../../crates/pcb-ui-egui/src/main.rs) (Modify — replace Phase 0 stub)

*   **Type / Scope:** macOS desktop entry point and `wgpu` Metal backend test.
*   **Rationale:** Configure `eframe::run_native` with Metal backend pinning, embedded fonts, dark visuals, disabled global UI zoom, disabled window persistence, and single-owner `RunController` inside `app_creator`.
*   **Proposed Changes:**
    *   Declare `mod app; mod canvas; mod platform; mod scene; mod state;`.
    *   Configure `eframe::NativeOptions`: `viewport` title `"PCB Router Viewer (egui)"` + `inner_size([1280.0, 820.0])`, `persist_window: false`, `renderer: eframe::Renderer::Wgpu`, and `WgpuConfiguration` pinned to `wgpu::Backends::METAL` on macOS.
    *   In `app_creator`: call `app::install_fonts(&cc.egui_ctx)`, apply `cc.egui_ctx.set_theme(egui::Theme::Dark)` and `cc.egui_ctx.set_visuals(egui::Visuals::dark())`, set `cc.egui_ctx.options_mut(|o| o.zoom_with_keyboard = false)`, clone `cc.egui_ctx` into `RunController::with_on_update(Arc::new(move || ctx.request_repaint()))`, and construct `EguiPcbViewerApp::new(controller)`.
    *   Add `#[cfg(target_os = "macos")] #[test]` asserting `wgpu::Instance::enabled_backend_features().contains(wgpu::Backends::METAL)`.

#### 11. [`crates/pcb-ui-egui/README.md`](../../crates/pcb-ui-egui/README.md) (Create)

*   **Type / Scope:** Crate documentation.
*   **Rationale:** Document side-by-side macOS launch commands (`pcb-ui` vs. `pcb-ui-egui`), `PCB_FIXTURES_DIR`, and `--manifest-path` local verification commands (matching [`crates/pcb-ui/README.md`](../../crates/pcb-ui/README.md)).
*   **Proposed Changes:** Add concise Overview, Running (side-by-side commands), Architecture, Verification, and Post-Evaluation Cleanup instructions.

#### 12. [`.github/workflows/ui-egui.yml`](../../.github/workflows/ui-egui.yml) (Create)

*   **Type / Scope:** Standalone macOS GitHub Actions workflow.
*   **Rationale:** Validate licensing, formatting, lints, and headless tests on `macos-latest` without touching [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) or doubling CI cost on unrelated core-crate PRs.
*   **Proposed Changes:**
    *   Trigger on `push`/`pull_request` to `main` with `paths:` scoped to `crates/pcb-ui-egui/**`, `.github/workflows/ui-egui.yml`, plus `workflow_dispatch`.
    *   Set `permissions: contents: read`, concurrency group `ui-egui-${{ github.ref }}` with `cancel-in-progress: ${{ github.event_name == 'pull_request' }}`, and `Swatinem/rust-cache@v2` with `workspaces: crates/pcb-ui-egui`.
    *   Run on `macos-latest` with `dtolnay/rust-toolchain@stable` (`clippy`, `rustfmt`) and `taiki-e/install-action@v2` (`tool: cargo-deny`):
        1.  `cargo deny --manifest-path crates/pcb-ui-egui/Cargo.toml check licenses`
        2.  `cargo fmt --manifest-path crates/pcb-ui-egui/Cargo.toml -- --check`
        3.  `cargo clippy --manifest-path crates/pcb-ui-egui/Cargo.toml --all-targets -- -D warnings`
        4.  `cargo test --manifest-path crates/pcb-ui-egui/Cargo.toml -- --nocapture`

### Verification Plan

*   **Phase 0 License & Dependency Gate:**
    *   `cargo deny --manifest-path crates/pcb-ui-egui/Cargo.toml check licenses` (0 violations; 0 unlicensed crates).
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
        *   `state.rs`, `platform.rs`, `scene.rs`: full parity suites + `on_update` wakeup + idempotent shutdown timeout tests.
        *   `app.rs`: headless `egui::Context` smoke render on `sample_breakout` and `0 Hz` self-scheduled idle quiescence (`repaint_delay == Duration::MAX` in `KiCadReference`, `Finished`, `Cancelled`, `Error`; `<= 250 ms` while `Running`).
        *   `main.rs`: `wgpu::Instance::enabled_backend_features().contains(wgpu::Backends::METAL)`.
*   **Manual macOS Side-by-Side Verification (CUJ 1–3):**
    *   From the repository root (so default `fixtures/kicad` resolves without `PCB_FIXTURES_DIR`), launch both `cargo run --release --manifest-path crates/pcb-ui/Cargo.toml` and `cargo run --release --manifest-path crates/pcb-ui-egui/Cargo.toml`.
    *   Verify `sample_breakout` and `combined_unit` (312 nets, 564 footprints, 4 layers): anti-aliased `>= 1.0 px` diagonal tracks, intact vias, concave substrate/keepout fills, `0x40` translucent pours, `<= 16 ms` pan/zoom frame cadence, pointer-anchored pinch and two-finger scroll pan without jumps, stationary timeline slider endpoints across digit rollovers / `Live` toggle / long labels with hover tooltips, `< 1%` idle CPU in Activity Monitor with `0` idle repaints after animations settle, and `<= 200 ms` exit on both `Cmd+Q` and window close mid-`combined_unit` run.

--------------------------------------------------------------------------------

*Drafted with EGM*
