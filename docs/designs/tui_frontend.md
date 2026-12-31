# Terminal PCB Workbench Frontend (`crates/pcb-tui` + `crates/pcb-workbench`)

## Overview

This specification defines an **additive interactive full-screen terminal PCB viewer and live scrubbable routing workbench** (`crates/pcb-tui`) powered by [`terminal-graphics/tgk`](https://github.com/terminal-graphics/tgk) alongside the native macOS desktop viewer ([`crates/pcb-ui/`](../../crates/pcb-ui/)) and the browser viewer ([`web/`](../../web/) + [`crates/pcb-wasm/`](../../crates/pcb-wasm/)). It targets v1 functional and visual parity with `crates/pcb-ui` / `web/` on repository KiCad fixtures — defaulting to `sample_breakout` — **plus** optional CLI loading of arbitrary local `.kicad_pcb` files (with automatic companion `.kicad_pro`), running natively on macOS and Linux terminals with Kitty Terminal Graphics Protocol (TGP) support locally, over SSH, and inside `tmux`.

All architectural decisions from [Map: Interactive terminal PCB workbench powered by tgk](https://github.com/domesticmouse/pcb-router-rs/issues/345) (#346–#352, #358–#359) are synthesized here into a single implementation-ready specification, accompanied by:

- [ADR-0013 (amended)](../adr/0013-workspace-dependency-policy.md) — Tier 3 zero-external-dep `crates/pcb-workbench` and root-excluded `crates/pcb-tui` dependency/license boundary
- [ADR-0023](../adr/0023-terminal-cpu-board-renderer.md) — pure-Rust CPU-only `vello_cpu 0.5.0` rendering architecture behind concrete 5-method `BoardRenderer`

Primary background research lives in [`docs/research/tgk-api-and-deps.md`](../research/tgk-api-and-deps.md) and [`docs/research/headless-pcb-renderers.md`](../research/headless-pcb-renderers.md); empirical `combined_unit` benchmark evidence lives on branch [`prototype/tui-cpu-renderer-bench`](https://github.com/domesticmouse/pcb-router-rs/tree/prototype/tui-cpu-renderer-bench) (commit `d6c1628`). Domain terms follow [`GLOSSARY.md`](../../GLOSSARY.md).

---

## The Problem

Contributors and engineers working over SSH on headless Linux servers, inside `tmux`, or directly from a terminal on macOS/Linux currently have no way to interactively inspect KiCad boards or watch live `GridRouter` / `ShapeRouter` runs without launching the macOS-only GPUI desktop app (`crates/pcb-ui`) or serving the browser frontend (`web/`). In addition, neither existing frontend supports opening an arbitrary local `.kicad_pcb` file directly from the command line.

---

## Goals

1. **v1 `pcb-ui` parity + local `.kicad_pcb` CLI loading:** Support fixture picking, `KiCad Reference` / `GridRouter` / `ShapeRouter` mode switching, `Run`/`Stop`, pan/zoom + `Fit`, per-layer and overlay toggles, and live scrubbable `pcb-trace` timelines, plus passing any local `.kicad_pcb` (with automatic sibling `.kicad_pro`) as a positional CLI argument.
2. **Uniform Kitty TGP experience locally, over SSH, and in `tmux`:** Run identically across Kitty, Ghostty, iTerm2 (Kitty TGP), SSH (`Inline` transport), cmux, and `tmux` (`allow-passthrough on`) with zero GPU/Mesa/Vulkan/EGL prerequisites and clean, non-garbling remediation diagnostics when a terminal lacks graphics support.
3. **Interactive CPU frame rates on `combined_unit`:** Sustain `< 16 ms` `p95` at `1920×1080` and `< 33 ms` `p95` at `2560×1440` on the repository's largest fixture (`combined_unit`: `33,395` tracks, `1,399` pads, `1,297` vias, `116` **Filled Copper Zone** polygons / `226,990` vertices) with exact 6-stage `pcb-ui` / [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md) fidelity and native `PadShape::Polygons` rendering.
4. **Clean code sharing & ADR-0013 isolation:** Extract pure-Rust, zero-external-dep `crates/pcb-workbench` into the root workspace (Tier 3, shared by `pcb-ui` and `pcb-tui`, excluded from `cargo-mutants`) while isolating `crates/pcb-tui` as a root-excluded crate (`unsafe_code = "forbid"`, own `Cargo.lock`, Unix-scoped `deny.toml` with zero license exceptions, zero `cc` build scripts).
5. **Deterministic headless verification & cross-platform CI:** Verify logic, 6-stage raster output, and real PTY terminal protocol compliance on both `ubuntu-latest` and `macos-latest` via `.github/workflows/tui.yml` with zero golden PNGs.

---

## Non-Goals (Out of Scope for v1)

- **Replacing `crates/pcb-ui` or `web/`:** `crates/pcb-tui` is an additive third frontend; both existing UIs remain intact, and `crates/pcb-wasm` is untouched.
- **One-shot inline scrollback rendering:** Non-interactive scrollback snapshots (`app.show_frame(...)`, e.g., `pcb-tui show board.kicad_pcb`) are deferred beyond v1.
- **Windows / ConPTY and non-Kitty graphics fallbacks:** Sixel, iTerm2-only inline images, and half-block/braille ANSI-art fallbacks are out of scope for v1 (unsupported terminals print clear remediation diagnostics instead).
- **Post-parity workbench extras:** DRC violation overlays/panel, net hover hit-testing/inspector tooltips, timed Play/Pause animated timeline replay, `.kicad_pcb`/SVG export, side-by-side router diffing, and router configuration knobs.
- **Pre-built release binary distribution:** GitHub Release tarballs, Homebrew formulas, and `cargo-dist` packaging are deferred beyond v1 (v1 supports source run and `cargo install --locked --path crates/pcb-tui`).

---

## Critical User Journeys (CUJs)

### CUJ 1: Local Board & Repository Fixture Inspection
An engineer runs `pcb-tui path/to/board.kicad_pcb` (or `cargo run --release --manifest-path crates/pcb-tui/Cargo.toml` inside the repo, defaulting to `sample_breakout`). `pcb-tui` parses the board (and sibling `.kicad_pro` if present) **before** entering raw TTY mode, probes Kitty TGP capabilities cleanly, fits the **Board Outline** with `5%` margin inside the unobstructed inner `board_rect`, and paints opaque dark-CAD `TextLayer` chrome around it. Any non-fatal KiCad load warnings (e.g., an unapplied sibling `.kicad_dru`) appear as a transient 4 s `App::notice` toast. The user pans (`h`/`j`/`k`/`l` or mouse drag), zooms (`+`/`-` or scroll wheel around cursor), refits (`f`/`0` or double-click), toggles copper layers (`1`–`9`) and overlays (`O`/`P`/`V`/`K`/`C`), opens the searchable Fixture Picker (`o`, with `(local) <filename>` pinned at the top), or toggles zen mode (`z`) and Help (`?`).

### CUJ 2: Live Routing, Timeline Scrubbing, & Two-Stage `Ctrl+C`
The user switches mode (`m`/`M`, toolbar click, or `-m grid`/`-m shape` at launch) and starts routing (`r`). `pcb_workbench::RunController` streams frames on its background `"pcb-router-worker"` thread while `pcb-tui` polls at `16 ms` locally (or `100 ms` over SSH `Inline`) in `FollowLive` mode. Pressing `Left`/`Right`, `[`/`]`, `Home`/`End`, or dragging the timeline scrubber pins `ScrubMode::Pinned` and suppresses unnecessary board repaints on background watermark ticks (`250 ms` chrome-only `TextLayer` refresh). Pressing `Ctrl+C` once cooperatively stops an active run; pressing `Ctrl+C` again when idle (or pressing `q`/`Ctrl+Q`) runs `cancel_active()` → `app.close()` → `shutdown(200 ms)` and restores the terminal cleanly.

### CUJ 3: SSH / `tmux` Usage & Unsupported-Terminal Diagnostics
An engineer connects over SSH into a stripped Linux box (zero GPU, zero Mesa/Vulkan) inside `tmux` with `allow-passthrough on`. `tgk` auto-selects `Inline` transport, wraps TGP sequences in DCS passthrough, and uses `Preference::Sharpness` + `100 ms` live-routing coalescence + anchor-hash motion copy (`a=c`). If `tmux` lacks `allow-passthrough`, or the terminal lacks Kitty TGP, or `stdout` is piped non-interactively, `pcb-tui` closes/skips alt-screen cleanly, writes exact actionable remediation (including `tmux set -g allow-passthrough on` or pointers to `pcb-ui`/`web/`) to `stderr`, and exits with code `3`. Running `pcb-tui --check-terminal` prints a plain key-value capability report to `stdout` without entering alt-screen (`exit 0` if ready, `3` otherwise).

---

## Technical Plan (Architecture)

```mermaid
flowchart LR
  subgraph Workspace["Root Workspace (Tier 3, 0 external runtime deps)"]
    WB["crates/pcb-workbench\nstate · camera · palette · platform\n(RunController + load_kicad_file)"]
  end

  subgraph Core["Root Workspace (Tiers 0–2)"]
    CORE["pcb-core · pcb-trace · pcb-io\npcb-pour · pcb-router-grid\npcb-router-shape · pcb-harness"]
  end

  subgraph Desktop["Excluded: crates/pcb-ui"]
    UI["GPUI-Kit Desktop App"]
  end

  subgraph TUI["Excluded: crates/pcb-tui (lib + bin)"]
    CLI["cli + diagnostics\n(clap v4, exit 0/1/2/3)"]
    WORK["workbench + session\n(Layout, HitMap, Keymap,\nSnapshot Cache, Clock Pacing)"]
    REND["BoardRenderer\n(vello_cpu 0.5.0 RGBA8,\n6-stage parity, FramePool)"]
    APP["app (thin tgk adapter)\nApp::next(deadline) · TextLayer\nApp::present · DEC 2026"]
  end

  WB --> CORE
  UI --> WB
  TUI --> WB
  CLI --> APP
  WORK <--> APP
  REND --> APP
```

### 1. Crate Topology, `crates/pcb-workbench` Extraction, & ADR-0013 Dependency Policy

Full dependency rationale lives in [ADR-0013](../adr/0013-workspace-dependency-policy.md).

1. **Shared root-workspace crate `crates/pcb-workbench` (Tier 3, pure Rust):**
   - Member of root `[workspace]` ([`Cargo.toml`](../../Cargo.toml)), `publish = false`, `edition = "2024"`, `[lints] workspace = true` (`unsafe_code = "forbid"`).
   - **Zero external runtime dependencies** — depends only on workspace path crates (`pcb-core`, `pcb-trace`, `pcb-io`, `pcb-harness`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`), plus `tempfile = { workspace = true }` in `[dev-dependencies]`. Adds zero crates to root [`Cargo.lock`](../../Cargo.lock).
   - Excluded from [`.cargo/mutants.toml`](../../.cargo/mutants.toml) (matching `pcb-harness`, `pcb-svg`, `pcb-bench`) so mutation testing stays scoped to the 7 core logic crates while `pcb-workbench`'s ~800 LOC of headless state, camera, and worker-concurrency tests run on Linux in [`.github/workflows/pages.yml`](../../.github/workflows/pages.yml) and on macOS via [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) (adding `crates/pcb-workbench/**` to `ui.yml`'s path filter).
   - **Four-module interface:**
     - `state`: `EngineMode`, `ScrubMode`, `LayerVisibility`, `RunStatus`, `FixtureSelection`.
     - `camera`: pure-math `Camera` (omitting GPUI `world_to_window`), `WorldAabb`, `MIN_ZOOM_PX_PER_NM`, `MAX_ZOOM_PX_PER_NM`.
     - `palette`: shared dark-theme RGB/alpha constants (`0x0f172a` backdrop/cutout/drill, `0x0d2219` **Board Substrate**, `0xfacc15` outline, `0xf97316`/`0x38` **Keepout** fill, `0xfb923c` **Keepout** stroke, `0xd4a017`/`0xeb` multi-layer pad, `0xe2e8f0` via outer, `0x40` **Filled Copper Zone** alpha, `0xe6` track alpha, `MIN_COPPER_CIRCLE_RADIUS_PX = 0.75`, `MIN_COPPER_STROKE_PX = 1.0`, `MIN_DRILL_RADIUS_PX = 0.5`) and `parse_hex_rgb`.
     - `platform` (worker + fixtures + file loader): `RunController`, `RunHandle`, `SHUTDOWN_WAIT_LIMIT = Duration::from_millis(200)` (persistent worker thread renamed `"pcb-router-worker"`, keeping `TimelineLimits::DESKTOP` default plus optional `start_run_with_limits`), fixture helpers (`resolve_fixtures_dir`, `fixtures_dir`, `list_fixtures_in`, `list_fixtures`, `load_fixture_in`, `load_fixture`), and `load_kicad_file(path: &Path) -> Result<LoadedBoard, String>` returning `LoadedBoard { board: Board, reference: RoutingSolution, warnings: Vec<String> }` (wrapping `pcb_io::load_kicad_pcb_file` and surfacing non-fatal warnings such as unapplied sibling `.kicad_dru`).
   - **Frontend-local boundaries:** `KeyShortcut`/`resolve_key_shortcut`, GPUI `world_to_window`, `StaticBoardCache`, `PourMeshCache`, and `BoardCanvas` stay in [`crates/pcb-ui/`](../../crates/pcb-ui/). [`crates/pcb-wasm/`](../../crates/pcb-wasm/) remains untouched.

2. **Root-excluded `crates/pcb-tui` (`lib` + `bin` `pcb-tui`):**
   - Added to root [`Cargo.toml`](../../Cargo.toml) `exclude` alongside `crates/pcb-ui` and `crates/pcb-wasm`, with its own committed `crates/pcb-tui/Cargo.lock`, `crates/pcb-tui/deny.toml`, `publish = false`, `edition = "2024"`, `[lints.rust] unsafe_code = "forbid"`, and the exact root `[lints.clippy]` set.
   - Exposes `src/lib.rs` (enabling unit, pixel-probe, and PTY integration tests against internal seams) and `src/main.rs` (binary `pcb-tui`).
   - **External runtime dependencies (strictly trimmed, zero `cc` build scripts, zero direct `rayon`, zero `earcutr`, zero `tgk-wgpu`):**
     - `tgk` with `default-features = false` (strictly disabling `ladybird`; prefer published crates.io release, falling back to a pinned git revision only if `v0.2.1` is unpublished when Slice 2 starts, isolated behind `src/app.rs`).
     - `vello_cpu = { version = "0.5.0", default-features = false, features = ["std", "u8_pipeline", "multithreading"] }`.
     - `thiserror = "2"`.
     - `clap = { version = "4", default-features = false, features = ["std", "help", "usage", "error-context", "derive", "env"] }`.
   - **External dev-dependencies:** `tgk-term` (`features = ["harness"]`), `tgk-protocol` (`features = ["model"]`), `tempfile = "3"`.
   - **`crates/pcb-tui/deny.toml`:** Exact 10 ADR-0013 permissive SPDX licenses (`Apache-2.0`, `MIT`, `BSD-2-Clause`, `BSD-3-Clause`, `ISC`, `Zlib`, `Unicode-3.0`, `Unlicense`, `CC0-1.0`, `Apache-2.0 WITH LLVM-exception`), **zero** license exceptions, `[graph] targets` scoped to `aarch64-apple-darwin`, `x86_64-apple-darwin`, `x86_64-unknown-linux-gnu`, and `aarch64-unknown-linux-gnu`.

### 2. Pure-Rust CPU `BoardRenderer` (`vello_cpu 0.5.0`) & 6-Stage Rendering Pipeline

Full rationale and benchmark evidence live in [ADR-0023](../adr/0023-terminal-cpu-board-renderer.md).

- **Concrete 5-method imperative seam (`crates/pcb-tui/src/renderer.rs`, no `trait`):**
  ```rust
  pub struct BoardRenderer { /* FramePool, RenderContext, Resources, cached board/pour BezPaths */ }

  impl BoardRenderer {
      pub fn new() -> Self;
      pub fn set_static_board(&mut self, board: Option<Arc<Board>>);
      pub fn set_frame(&mut self, frame: Option<Arc<FrameSnapshot>>);
      pub fn set_visibility(&mut self, visibility: LayerVisibility);
      pub fn set_camera(&mut self, camera: Camera);
      pub fn render(
          &mut self,
          surface_size: PixelSize,
          board_rect: PixelRect,
      ) -> Result<FrameHandle, RenderError>;
  }
  ```
  - `RenderError`: `InvalidSurface(PixelSize)` and `BoardRectOutOfBounds { rect: PixelRect, surface: PixelSize }`.
  - Uses `vello_cpu::RenderContext::new(bw, bh)` (default all-cores `MultiThreadedDispatcher`), `RenderMode::OptimizeSpeed` (`u8_pipeline`), and runtime SIMD (`Level::new()`), rendering zero-copy via `PixmapMut` directly into a leased `tgk::FrameBuffer`.
- **Board-center-relative `f32` mm scene prep & caching:** Shift `i64` nanometer coordinates relative to board center (`(coord_nm - origin_nm) * 1e-6` as `f32` mm) once on `set_static_board`; cache dynamic **Filled Copper Zone** `BezPath`s keyed by `FrameSnapshot::pour_revision`.
- **Exact 6-stage `pcb-ui` / ADR-0017 z-order & legibility clamps:**
  1. **Board Substrate & Cutouts:** `#0f172a` backdrop, `#0d2219` substrate via native `Fill::EvenOdd` (outer outline + interior cutouts), `#facc15` outline (`1.5 px`) and cutout (`1.3 px`) strokes.
  2. **Filled Copper Zones:** Per visible copper layer, `pcb_core::layer_color` composited seam-free via `push_opacity_layer(0x40 / 255.0)` using native `Fill::EvenOdd` (handling KiCad **Keyhole Seams** and anti-pads with zero `earcutr`).
  3. **Keepouts:** `#f97316` fill composited seam-free via `push_opacity_layer(0x38 / 255.0)` + `#fb923c` (`1.0 px`) stroke.
  4. **Tracks:** Per visible copper layer, `pcb_core::layer_color` round-cap strokes (clamped to `>= 1.0 px`) composited seam-free via `push_opacity_layer(0xe6 / 255.0)`.
  5. **Pads (SMD / THT / NPTH):** Per visible layer (multi-layer THT in `#d4a017` @ `0xeb`), supporting circles/ovals/rects/rotated roundrects (`>= 0.75 px` radius, `>= 1.0 px` rect side) and native `PadShape::Polygons` (wrapping `paths.len() > 1` in `push_opacity_layer(0xeb / 255.0)` with opaque `0xff` sub-paths for seam-free compositing), plus `#0f172a` drill holes culled when `< 0.5 px` radius (never clamped up).
  6. **Vias:** `#e2e8f0` outer annular ring (`>= 0.75 px` radius) + `#0f172a` drill hole (`< 0.5 px` cull).
- **Two-state `damage_mut()` contract:**
  - On first frame or whenever `surface_size` or `board_rect` changes (resize, sidebar/zen toggle, empty scene): clear full `surface_size` to `#0f172a` and stamp `damage_mut().set_rect(PixelRect::from_size(surface_size))`.
  - On steady-state frames: render strictly inside `board_rect` and stamp `damage_mut().set_rect(board_rect)`.

### 3. Terminal Workbench UX, Docked 4-Region Opaque-Band Layout, Modals, & Input Model

- **Single fullscreen surface + opaque `TextLayer` bands:** Open `DisplayMode::Fullscreen { chrome_rows: 0 }` with `SurfaceOptions::default().interactive(true)` and `ColorCorrection::Auto`. Compute `board_rect: PixelRect` from `app.cell_size()` and active chrome rows/columns so PCB pixels never overlap persistent chrome — guaranteeing identical appearance across Ghostty, Kitty, iTerm2, SSH, cmux, and `tmux` without Unicode-placeholder hole-cutting.
- **Fixed dark palette:** Always paint `TextLayer` chrome in the `pcb_workbench::palette` dark theme (`#0f172a` backdrop, `#1e293b` panel bg, `#334155` active pills/dividers, `#e2e8f0` primary text, `#94a3b8` muted text, `pcb-ui` status-dot/error colors, `pcb_core::layer_color` swatches) regardless of terminal light/dark scheme.
- **4 docked regions:**
  - **Top Toolbar (Row `0`, 1 row):** Left: clickable board/fixture name (opens Fixture Picker), `Ref` / `Grid` / `Shape` mode pills, `Run`/`Stop`, `Fit`. Right: status dot + `status · phase · elapsed · events` + `[?]`. Progressive elision as width narrows toward `40` cols: drop `[?]` text → `events` → `elapsed` → `phase` → `Fit`, keeping board name + active mode + `Run`/`Stop` + status dot/label longest.
  - **Error Banner (Row `1`, 1 row when active):** Opaque `#450a0a` / `#fecaca` banner, dismissible via `Esc` or click.
  - **Left Layer & Overlay Sidebar (`24` cols):** `COPPER LAYERS` (color swatch + `[x]`/`[ ]` + name + `[1]`–`[9]`; layers `>= 10` mouse-clickable without digit hint; mouse-wheel scrollable on short terminals) and `OVERLAYS` (`Outline/Cutouts [O]`, `Pads [P]`, `Vias [V]`, `Keepouts [K]`, `Copper Pours [C]`).
  - **Bottom Timeline Bar (Last row, 1 row):** Read-only notice in `KiCadReference`; in routed modes: `[<]` `[>]`, click+drag horizontal scrubber track, `[Live ●]`/`[Live]`, `frame / total`, and truncated `EventMeta` label.
- **Responsive collapse, zen mode, & minimum-size guard:**
  - Auto-hide sidebar when width `< 100` cols; manual toggle (`b`) docks if canvas keeps `>= 24` cols, otherwise opens as an opaque overlay drawer.
  - Zen mode (`z`) hides toolbar, sidebar, and timeline so `board_rect` fills 100% of the surface.
  - Below `40 × 10` cells, suspend `BoardRenderer::render` and show a centered opaque `"Terminal too small (min 40×10)"` notice, auto-recovering on resize.
- **Centered opaque modals:**
  - **Fixture Picker (`o` or toolbar board click):** Live substring filter, `Up`/`Down` + `Enter` to load, `Esc` or outside click to close. Pins `(local) <filename>` at top when launched with a local `.kicad_pcb` (showing only the local board with a note if no fixtures directory exists).
  - **Help Cheatsheet (`?` or `[?]` click):** Two-column keyboard + mouse reference, dismissed by `?`, `Esc`, or outside click.
  - Modals capture normal keys/clicks (`Ctrl+Q` still quits immediately); `tgk`'s `cells::restore` restores `tmux`/cmux placeholders on dismiss.
- **Conflict-free keyboard & mouse bindings:** Match `KeyKind::Press` (plus `KeyKind::Repeat` for pan/zoom/step) with `Modifiers::without_locks()`:
  - **Canvas:** `h`/`j`/`k`/`l` pan (`15%` of `board_rect`), `+`/`=` zoom in (`1.25×` center), `-` zoom out (`1/1.25×`), `f` / `0` Fit.
  - **Layers & Overlays:** `1`–`9` copper layers; `O` Outline/Cutouts, `P` Pads, `V` Vias, `K` Keepouts, `C` Copper Pours.
  - **Timeline:** `Left`/`Right` (`±1`), `[`/`]` or `Shift+Left`/`Shift+Right` (`±10`), `Home`/`End` first/last, `Space` toggle `FollowLive`/`Pinned`.
  - **Workbench & Lifecycle:** `o` Fixture Picker, `m`/`M` cycle mode forward/back, `r` Run/Restart (no-op in `KiCadReference`), `x` Stop, `b` sidebar, `z` zen, `?` Help, `Esc` close modal → dismiss error banner, `q`/`Ctrl+Q` immediate clean quit (`q` types into Picker filter), two-stage `Ctrl+C` (stops active run first; quits when idle or pressed again while stopping), plus native `tgk` `Ctrl+Z` suspend/resume and `F12` perf HUD.
  - **Mouse:** Left/Middle-drag canvas pan, scroll-wheel cursor-anchored zoom (`1.12×`/step), double-click canvas to Fit, full toolbar/sidebar/timeline hit-testing via `HitMap` + `ActiveDrag::{None, Pan { last_px }, Scrub}`, and `OSC 22` pointer shapes (`Grabbing` during pan, `Pointer` over clickable chrome, `Default` elsewhere).
- **Board switching:** Cancels any active run, rolls back to the committed board with an Error Banner on failure (`FixtureSelection::apply_load_result` parity), and on success resets `LayerVisibility::for_board`, refits `Camera`, emits transient 4 s `App::notice` for any load warnings, and starts routing if in a routed mode.

### 4. Flat `clap` v4 CLI, Local `.kicad_pcb` Loading, Capability Probing, & Diagnostics

- **CLI (`crates/pcb-tui/src/cli.rs`):**
  - Positional `[BOARD]` (`PathBuf` to local `.kicad_pcb`, works standalone without a fixtures directory) **mutually exclusive** with `-f`/`--fixture <ID>` (unknown fixture exits `1` with `--list-fixtures` hint).
  - `--fixtures-dir <DIR>` (env `PCB_FIXTURES_DIR`), `-m`/`--mode <MODE>` (default `reference`; accepts `reference`/`grid`/`shape` + `web/`/`pcb-bench` aliases `kicad-reference`/`grid-pathfinder`/`shape-pathfinder`; booting in `grid`/`shape` auto-starts routing), `--list-fixtures` (prints manifest fixtures to `stdout` and exits `0` without touching TTY), `--check-terminal`.
  - Default boot (no `[BOARD]`/`--fixture`): loads `sample_breakout` (falling back to first alphabetical fixture); exits `1` with a usage hint before entering alt-screen if no fixtures directory is found outside the repo.
- **Non-garbling startup sequence & exit codes (`crates/pcb-tui/src/diagnostics.rs`):**
  1. Parse CLI (`--help`/`--version`/`--list-fixtures` exit `0` with zero TTY I/O).
  2. Validate/load target board or fixture before raw TTY mode (failures exit `1` cleanly).
  3. For interactive runs, reject non-TTY `stdout` immediately (`exit 3`; allows `2>log` stderr redirection). `--check-terminal` allows piped `stdout` while probing `/dev/tty`.
  4. Probe via `App::open` (`tgk` built-in `500 ms` local / `2 s` SSH probe, off alt-screen) and inspect capabilities / `add_surface`.
  5. Always call `App::close()` before writing plain-text remediation to `stderr`: tailored messages for `NotATerminal`, `NoPassthrough` (exact `tmux set -g allow-passthrough on` command + outer-terminal note), `NoGraphics` (detected terminal + Kitty TGP requirement + supported terminals + `pcb-ui`/`web/` pointers), `NoCellSize`, and `NoRoom`.
  - **`--check-terminal`:** Prints plain key-value report (`Terminal`, `Graphics (Kitty TGP)`, `Transport`, `tmux`, `Cell size`, `Kitty keyboard`, `Mouse SGR-Pixels`, `Status` + remediation) to `stdout` without entering alt-screen (`exit 0` if graphics-ready, `3` otherwise).
  - **Exit codes:** `0` normal / graphics-ready; `1` board/runtime error; `2` CLI usage error (`clap`); `3` unsupported terminal or non-TTY.

### 5. Background Routing Worker, Snapshot Memoization, Frame Pacing, & SSH/tmux Bandwidth Strategy

- **Worker & snapshot memoization (`crates/pcb-tui/src/session.rs`):**
  - Consumes `pcb_workbench::RunController` directly (`TimelineLimits::DESKTOP` = 16,384 events, 1-slot superseding mailbox, `WorkerObserver::dedup_pours`, lock-free `event_count`/`evicted_count` atomics, `SHUTDOWN_WAIT_LIMIT = 200 ms`).
  - Memoizes `(run_id, evicted_count, frame_index) -> Arc<FrameSnapshot>` (never memoizing empty frame `0`) so pan/zoom/layer toggles never acquire `TimelineStore`'s `RwLock`, shifts `ScrubMode::Pinned` via `adjust_for_eviction(delta_evicted)` on compaction, and suppresses board repaints on watermark ticks while `Pinned` (repainting only on `FollowLive`, first event arrival, or compaction).
- **Two-flag dirty model & `App::next(deadline)` pacing:**
  - **Idle (`!status.is_active()`):** `deadline = None` → 0% idle CPU.
  - **Chrome-only (`chrome_dirty && !board_dirty`):** Mutate `app.text()` only (4 Hz elapsed ticks, `Pinned` counters, Picker typing, Help toggle, error dismiss) so `tgk` flushes `TextLayer` standalone with zero `vello_cpu` work and zero TGP upload.
  - **Board updates (`board_dirty`):** Coalesce via `app.request_redraw(surface)` and run `BoardRenderer::render` + `app.text()` + `app.present` inside `Event::Redraw`, shipping chrome and pixels atomically in a single `DEC 2026` synchronized frame. Leave `board_dirty` latched when hidden (`DEC 2033`) so hidden windows perform zero `vello_cpu` renders.
- **Transport-aware active polling & SSH/tmux bandwidth:**
  - `tgk::Options`: `max_fps = 60`, `Preference::Sharpness` (keeps 1:1 sharp 1 px copper tracks down to 10 fps on `Inline`/SSH before stepping to integer scales, sharpening after `120 ms` idle).
  - Clock-injected `next_deadline(now, is_inline)`:
    - Local (`SharedMemory` / `TempFile`) + `FollowLive`: `16 ms` (~60 Hz).
    - SSH / non-SHM `tmux` (`Inline`) + `FollowLive`: `100 ms` (10 Hz) + immediate flush when the run reaches `Finished`/`Cancelled`/`Error`.
    - Any transport + `Pinned` (or `Stopping` with no new frames): `250 ms` (4 Hz) chrome-only poll.
    - User pan, zoom, and scrub: always unthrottled (coalesced by `Event::Redraw` + `tgk` `DA1` flow control).
  - Rely strictly on `BoardRenderer`'s two-state `damage_mut()` + `tgk::Presenter` automatic diffing (local 256 px tiles; SSH 64 px anchor-hash motion copy `a=c` + partial PNG rect updates) with no custom dirty-bbox tracking and no extra tuning CLI flags.
- **Clean shutdown ordering:** On `q`, `Ctrl+Q`, second `Ctrl+C`, or `Exit::Signal`: `controller.cancel_active()` (non-blocking) → `app.close()` (immediate alt-screen/Termios restoration) → `controller.shutdown(SHUTDOWN_WAIT_LIMIT)` (bounded `200 ms` join).

### 6. Three-Tier Headless Test Suite & `.github/workflows/tui.yml` CI Workflow

- **Tier A — Fast pure-Rust unit tests (zero PTY, zero fixture I/O):** `cli`, `diagnostics`, `workbench` (layout, collapse, zen, `40×10` guard, hit-testing, keymap, drag capture, modals), and `session` (snapshot memoization, compaction, `Pinned` suppression, clock-injected `next_deadline`).
- **Tier B — Direct `BoardRenderer` semantic pixel-probe + FNV-1a diff tests (zero PTY, zero golden PNGs):**
  - **Synthetic invariant boards** (sub-ms in debug): **Board Substrate** + cutout, **Keyhole Seam** even-odd fill, **Keepout** `0x38` compositing, multi-polygon `PadShape::Polygons` seam-free `0xeb` compositing, `< 0.5 px` drill culling, `0.75 px`/`1.0 px` min clamps, `board_rect` clipping, and two-state `damage_mut()`.
  - **Real fixtures in default debug CI:** `sample_breakout` and `kick_drum` visual smoke tests (non-empty substrate/outline/copper/via pixels, pan/zoom/layer-toggle pixel diffs, routed-frame render). `combined_unit` is excluded from default debug CI (optional `#[ignore]` local `--release` smoke test).
- **Tier C — Headless `tgk-term/harness` + `tgk-protocol/model` PTY integration suite (`crates/pcb-tui/tests/`, one `Harness` call per `#[test]`):**
  1. Ghostty (`Inline` for `Model` rasterization): boot `sample_breakout`, `model.violations().is_empty()`, pixels inside `board_rect` + opaque chrome outside, `q` exits `0` + restored `Termios`.
  2. Interactive input & resize: layer `1`, sidebar `b`, zen `z`, Help `?`/`Esc`, resize `< 40×10` guard and recovery.
  3. Live routing, scrub, & two-stage `Ctrl+C`: `-m grid` on `sample_breakout`, live frames, `Left`/`Space` scrub, `Ctrl+C` stop → `Ctrl+C` quit + restored `Termios`.
  4. `tmux` passthrough (`Profile::tmux().passing_through_to(Profile::ghostty())`): Unicode placeholders, modal open/close placeholder restoration, zero violations.
  5. SSH (`Profile::ghostty().over_ssh()`): `Inline` transport auto-selection, zero violations, clean exit.
  6. Unsupported / blocked / non-TTY diagnostics (separate `#[test]`s): `Profile::no_graphics()`, `Profile::tmux()` (passthrough off), `--check-terminal` (`0` vs `3`), and piped non-TTY subprocess (`exit 3`, plain-text remediation, zero alt-screen, restored `Termios`).
  7. Signal exit (`SIGTERM`): clean exit + restored `Termios`.
- **Dedicated `.github/workflows/tui.yml`:**
  - Mirrors [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) and [`.github/workflows/web.yml`](../../.github/workflows/web.yml): `changes` path-filter job (`ubuntu-latest`, `timeout-minutes: 5`) → `pcb-tui-ci` matrix (`ubuntu-latest` + `macos-latest`) → `pcb-tui` aggregator gate job (`ubuntu-latest`, `if: always()`).
  - Triggers: `push` to `main`, `pull_request` to `main`, `workflow_dispatch`; path-filtered to `crates/pcb-tui/**`, `crates/pcb-workbench/**`, `crates/pcb-core/**`, `crates/pcb-trace/**`, `crates/pcb-pour/**`, `crates/pcb-router-*/**`, `crates/pcb-io/**`, `crates/pcb-svg/**`, `crates/pcb-drc/**`, `crates/pcb-harness/**`, `fixtures/kicad/**`, `Cargo.toml`, `Cargo.lock`, and `.github/workflows/tui.yml`.
  - Lean debug-only PR checks (using `dtolnay/rust-toolchain`, `Swatinem/rust-cache` on `workspaces: crates/pcb-tui`, `taiki-e/install-action` for `cargo-deny`):
    - `cargo fmt --manifest-path crates/pcb-tui/Cargo.toml -- --check`
    - `cargo clippy --locked --manifest-path crates/pcb-tui/Cargo.toml --all-targets -- -D warnings`
    - `cargo test --locked --manifest-path crates/pcb-tui/Cargo.toml -- --nocapture`
    - `cargo deny --locked --manifest-path crates/pcb-tui/Cargo.toml check licenses`

### 7. Runtime Packaging & User Invocation (macOS and Linux)

Pure-Rust CPU-only v1 (`vello_cpu 0.5.0`) requires zero GPU drivers, Vulkan/Mesa libraries, or external browser runtimes on macOS or Linux. Users build and run directly from source:

```bash
# Run from the repository root (defaults to sample_breakout)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml

# Open an arbitrary local KiCad board (auto-loads sibling .kicad_pro)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- path/to/board.kicad_pcb

# Check terminal Kitty TGP / tmux passthrough readiness
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- --check-terminal

# Optional local install onto $PATH
cargo install --locked --path crates/pcb-tui
pcb-tui path/to/board.kicad_pcb
```

When invoked outside the repository without a positional `[BOARD]`, pass `--fixtures-dir <DIR>` or set `PCB_FIXTURES_DIR`.

---

## Alternatives Considered

- **`tgk-wgpu` / `tgk::ladybird` rendering:** Rejected in favor of pure-Rust CPU `vello_cpu 0.5.0` ([ADR-0023](../adr/0023-terminal-cpu-board-renderer.md)). `tgk::ladybird` pulls an LGPL C++ browser host; `tgk-wgpu` adds 74 net-new crates, does synchronous GPU readback, and fails with `NoAdapter` on headless SSH servers without Mesa.
- **In-repo `TileSdfRenderer` (`rayon` `64×64`-tile analytic-SDF + scanline):** Passed the `combined_unit` gate at lower Peak RSS (`121–136 MiB`), but was 1.4–2.9× slower than `vello_cpu 0.5.0` (`2.85–6.14 ms` vs. `7.35–8.50 ms` `1080p` `p95`) and required `~2,049` LOC vs. `~866` LOC ([ADR-0023](../adr/0023-terminal-cpu-board-renderer.md)).
- **Duplicating `pcb-ui`'s `state.rs`/`platform.rs` into `crates/pcb-tui`:** Rejected in favor of zero-external-dep `crates/pcb-workbench` so worker concurrency, `Camera`, `LayerVisibility`, and palette constants have a single source of truth tested on Linux in `pages.yml`.
- **Transparent/floating chrome over the PCB image or `chrome_rows > 0`:** Rejected because `tmux`/cmux Unicode placeholders and Kitty/Ghostty z-ordering diverge when text overlays graphics; docked opaque `TextLayer` bands outside `board_rect` render identically everywhere.

---

## Risks & Mitigations

| Risk | Mitigation |
| :--- | :--- |
| Pre-1.0 `tgk` API churn (`v0.2.1`) | Isolate all `tgk` types/calls inside thin `crates/pcb-tui/src/app.rs` and `BoardRenderer`'s `FramePool` adapter; lock versions in `crates/pcb-tui/Cargo.lock`. |
| `vello_cpu 0.5.0` Peak RSS (`~506–539 MiB` on `combined_unit`) | Accepted for v1 to maximize client-side frame speed; small/medium boards use far less, and `vello_cpu` thread-count tuning (`RenderSettings { num_threads, .. }`) remains a one-line internal knob behind `BoardRenderer` if ever needed. |
| SSH bandwidth saturation during rapid live routing | `100 ms` (10 Hz) `Inline` polling + `Preference::Sharpness` + `tgk::Presenter` anchor-hash motion copy (`a=c`) + immediate terminal-status flush. |
| Terminal left in raw/alt-screen mode on error or signal | Validate CLI and load board before `App::open`; always call `App::close()` before writing `stderr` diagnostics; test `Termios` restoration on normal exit, `Ctrl+C`, `SIGTERM`, and unsupported terminals in Tier C PTY tests. |
| Drift between `pcb-ui` and `pcb-tui` state/camera/worker behavior | Extract `crates/pcb-workbench` as Slice 1 and gate both `pages.yml` (Linux) and `ui.yml` (macOS) on it before writing `crates/pcb-tui`. |

---

## Non-Functional Requirements

- **Performance (empirically verified on `combined_unit`, Apple M4, `--release`):** `vello_cpu 0.5.0` `p95` `2.85–6.14 ms` at `1920×1080` (`< 16 ms` gate) and `3.62–8.25 ms` at `2560×1440` (`< 33 ms` gate); `0%` idle CPU (`App::next(None)`).
- **Safety & Licensing:** `[lints.rust] unsafe_code = "forbid"` in both `crates/pcb-workbench` and `crates/pcb-tui`; zero `cc` build scripts; 10 ADR-0013 permissive SPDX licenses enforced with zero exceptions by `cargo deny --locked check licenses`.
- **Portability:** Full support on macOS (`aarch64`/`x86_64`) and Linux (`x86_64`/`aarch64`) terminals supporting Kitty TGP, locally, over SSH, and inside `tmux`, with zero GPU/Mesa runtime dependencies.
- **CI Budget:** Debug-only `tui.yml` on `ubuntu-latest` + `macos-latest` (synthetic boards + `sample_breakout`/`kick_drum`, excluding `combined_unit` from default debug tests).

---

## Detailed Implementation Plan (Tracer-Bullet Slices)

Each slice is vertically testable and leaves CI green (`pages.yml`, `ui.yml`, and `tui.yml`).

### Slice 1 — Extract `crates/pcb-workbench` & Migrate `crates/pcb-ui`
- **Scope:**
  - Create root-workspace Tier 3 crate `crates/pcb-workbench` (`Cargo.toml`, `README.md`, `src/lib.rs`, `src/state.rs`, `src/camera.rs`, `src/palette.rs`, `src/platform.rs`) with zero external runtime dependencies and `tempfile = { workspace = true }` in `[dev-dependencies]`.
  - Extract `EngineMode`, `ScrubMode`, `LayerVisibility`, `RunStatus`, `FixtureSelection`, pure-math `Camera`/`WorldAabb`, shared dark-theme palette/clamping constants, `RunController`/`RunHandle`/`SHUTDOWN_WAIT_LIMIT` (thread `"pcb-router-worker"`, optional `start_run_with_limits`), and fixture helpers from [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs), [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs), and [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs).
  - Add `load_kicad_file(path: &Path) -> Result<LoadedBoard, String>` returning `(board, reference, warnings)` (surfacing non-fatal KiCad load warnings).
  - Update root [`Cargo.toml`](../../Cargo.toml) (`members`), [`.cargo/mutants.toml`](../../.cargo/mutants.toml) (exclude `crates/pcb-workbench/**`), and [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) (add `crates/pcb-workbench/**` to path filter).
  - Migrate [`crates/pcb-ui/`](../../crates/pcb-ui/) to consume `pcb-workbench = { path = "../pcb-workbench" }` with zero behavioral change, keeping `KeyShortcut`, `world_to_window`, `StaticBoardCache`, `PourMeshCache`, and `BoardCanvas` in `pcb-ui`.
- **Unit Tests:** All migrated `state`, `camera`, `palette`, and `platform`/`RunController` concurrency/cancellation/mailbox/eviction tests plus `load_kicad_file` tests (valid `.kicad_pcb` + `.kicad_pro`, missing `.kicad_pro`, invalid path, non-fatal warning propagation).
- **Acceptance Gate:** `cargo test --workspace` and `cargo clippy --workspace --all-targets -- -D warnings` pass on Linux (`pages.yml`) with zero new crates in root `Cargo.lock`; `ui.yml` passes on `macos-latest` with zero behavioral regressions.

### Slice 2 — `crates/pcb-tui` Scaffold, CLI/Diagnostics, `BoardRenderer` (`vello_cpu`), & `tui.yml`
- **Scope:**
  - Scaffold root-excluded `crates/pcb-tui` (`Cargo.toml`, `Cargo.lock`, Unix-scoped `deny.toml`, `src/lib.rs`, `src/main.rs`) and add `"crates/pcb-tui"` to root [`Cargo.toml`](../../Cargo.toml) `exclude`.
  - Implement `src/cli.rs` (flat `clap` v4 parser: mutually exclusive `[BOARD]` vs. `-f`/`--fixture`, `--fixtures-dir`/`PCB_FIXTURES_DIR`, `-m`/`--mode` with `web/`/`pcb-bench` aliases, `--list-fixtures`, `--check-terminal`, `sample_breakout` default + outside-repo hint).
  - Implement `src/diagnostics.rs` (capability report formatter for `--check-terminal`, non-garbling remediation messages for `NotATerminal`/`NoPassthrough`/`NoGraphics`/`NoCellSize`/`NoRoom`, exit codes `0`/`1`/`2`/`3`).
  - Implement concrete 5-method `BoardRenderer` in `src/renderer.rs` using `vello_cpu 0.5.0` (`u8_pipeline`, `multithreading`, all-cores `RenderContext::new`), exact 6-stage `pcb-ui`/ADR-0017 fidelity, native `Fill::EvenOdd` **Keyhole Seams**, seam-free `push_opacity_layer` including multi-polygon `PadShape::Polygons`, `FrameSnapshot::pour_revision` caching, `tgk::FramePool` leasing, and two-state `damage_mut()`.
  - Add [`.github/workflows/tui.yml`](../../.github/workflows/tui.yml) (`changes` → `ubuntu-latest` + `macos-latest` matrix → `pcb-tui` aggregator gate running `fmt`, `--locked` `clippy`/`test`, and `--locked` `cargo deny check licenses`).
- **Unit & Pixel-Probe Tests:**
  - Tier A: `cli` parsing/aliases/mutual-exclusion/default resolution; `diagnostics` exit codes and remediation text.
  - Tier B: Synthetic 6-stage invariant boards (**Board Substrate** + cutout, **Keyhole Seam** even-odd fill, **Keepout** opacity, multi-polygon `PadShape::Polygons` seam-free `0xeb`, `< 0.5 px` drill cull, `0.75 px`/`1.0 px` clamps, `board_rect` clipping, two-state `damage_mut()`) plus `sample_breakout` and `kick_drum` semantic pixel-probe + FNV-1a diff tests.
- **Acceptance Gate:** `tui.yml` passes cleanly on both `ubuntu-latest` and `macos-latest` (`fmt`, `clippy`, `test`, `cargo deny check licenses`).

### Slice 3 — Static Full-Screen Interactive Viewer (`tgk` Adapter + 4-Region `TextLayer` Chrome + Modals + Input)
- **Scope:**
  - Implement `src/workbench.rs`: `WorkbenchState`, responsive 4-region `Layout` (`board_rect` from `cell_size`, `< 100`-col sidebar auto-collapse, `b` docked/drawer toggle, `z` zen mode, `40×10` min-size guard, progressive toolbar elision), `HitMap`, `ActiveDrag::{None, Pan { last_px }, Scrub}`, `OSC 22` cursor hints, `ModalState` (searchable Fixture Picker with pinned `(local) <filename>` + two-column Help), `ErrorBanner`, conflict-free keymap (`Press` + `Repeat` for pan/zoom/step, `Modifiers::without_locks()`), `paint_chrome`, and `WorkbenchEffects`.
  - Implement thin `tgk` adapter in `src/app.rs` (`DisplayMode::Fullscreen { chrome_rows: 0 }`, `SurfaceOptions::default().interactive(true)`, `Preference::Sharpness`, `max_fps = 60`, `ColorCorrection::Auto`, pull-loop `App::present`, `App::notice` for 4 s KiCad load warnings, non-garbling `App::close()` before error output) and wire `src/main.rs` end-to-end for static viewing, board switching, `--list-fixtures`, and `--check-terminal`.
- **Unit & PTY Tests:**
  - Tier A: Comprehensive `workbench` tests (responsive breakpoints, `< 100` collapse, `b` docked vs. drawer, `z` zen, `40×10` guard, progressive toolbar elision, Fixture Picker filter/pinning/rollback, Help modal capture, keymap/mouse drag capture, `OSC 22` cursor shapes).
  - Tier C (`crates/pcb-tui/tests/`): Ghostty static render (`sample_breakout` + zero `Model` violations + `q` exit `0` + restored `Termios`), interactive input/resize/`40×10` recovery, and unsupported/blocked/non-TTY/`--check-terminal` diagnostic scenarios.
- **Acceptance Gate:** Users can launch `pcb-tui` on any fixture or local `.kicad_pcb`, pan/zoom/toggle layers/switch boards smoothly in Kitty/Ghostty/iTerm2, and all Tier A/B/C tests pass on `ubuntu-latest` and `macos-latest`.

### Slice 4 — Live Routing, Timeline Scrubbing, SSH/tmux Pacing, Shutdown, & Repo Docs
- **Scope:**
  - Implement pure clock-injected `src/session.rs`: `(run_id, evicted_count, frame_index)` `Arc<FrameSnapshot>` memoization (never memoizing frame `0`), `board_dirty`/`chrome_dirty` state machine, `Pinned` repaint suppression, compaction `adjust_for_eviction`, and transport-aware `next_deadline(now, is_inline)` (`None` idle, `16 ms` local `FollowLive`, `100 ms` `Inline` `FollowLive` + immediate terminal flush, `250 ms` `Pinned`).
  - Wire `pcb_workbench::RunController` into `src/app.rs`: `Event::Redraw` coalescing (`DEC 2026` sync frames, zero hidden-window renders on `DEC 2033`), standalone `TextLayer` flush for chrome-only ticks, two-stage `Ctrl+C`, and clean shutdown (`cancel_active()` → `app.close()` → `shutdown(200 ms)`).
  - Update [`README.md`](../../README.md), [`crates/README.md`](../../crates/README.md), and add `crates/pcb-tui/README.md` with source-run, `cargo install --locked --path crates/pcb-tui`, `--check-terminal`, and keymap documentation.
- **Unit & PTY Tests:**
  - Tier A: `session` unit tests covering snapshot memoization, `Pinned` suppression, compaction eviction, `board_dirty`/`chrome_dirty` transitions, and clock-injected `16 ms`/`100 ms`/`250 ms`/`None` deadlines.
  - Tier C (`crates/pcb-tui/tests/`): Live routing + scrub + two-stage `Ctrl+C` (`-m grid` on `sample_breakout`), `tmux` passthrough + modal placeholder restoration (`Profile::tmux().passing_through_to(Profile::ghostty())`), SSH (`Profile::ghostty().over_ssh()`), and `SIGTERM` clean shutdown.
- **Acceptance Gate:** Full v1 feature parity with `crates/pcb-ui` + local `.kicad_pcb` CLI loading; all 7 Tier C PTY scenarios, Tier A/B tests, `fmt`, `clippy`, and `cargo deny check licenses` pass on both `ubuntu-latest` and `macos-latest` in `tui.yml`.

### Target Files by Slice

#### Slice 1
- `Modify` [`Cargo.toml`](../../Cargo.toml)
- `Modify` [`.cargo/mutants.toml`](../../.cargo/mutants.toml)
- `Modify` [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml)
- `Create` `crates/pcb-workbench/Cargo.toml`
- `Create` `crates/pcb-workbench/README.md`
- `Create` `crates/pcb-workbench/src/lib.rs`
- `Create` `crates/pcb-workbench/src/state.rs`
- `Create` `crates/pcb-workbench/src/camera.rs`
- `Create` `crates/pcb-workbench/src/palette.rs`
- `Create` `crates/pcb-workbench/src/platform.rs`
- `Modify` [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml)
- `Modify` [`crates/pcb-ui/Cargo.lock`](../../crates/pcb-ui/Cargo.lock)
- `Modify` [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs)
- `Modify` [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs)
- `Modify` [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs)
- `Modify` [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs)

#### Slice 2
- `Modify` [`Cargo.toml`](../../Cargo.toml)
- `Create` `crates/pcb-tui/Cargo.toml`
- `Create` `crates/pcb-tui/Cargo.lock`
- `Create` `crates/pcb-tui/deny.toml`
- `Create` `crates/pcb-tui/src/lib.rs`
- `Create` `crates/pcb-tui/src/main.rs`
- `Create` `crates/pcb-tui/src/cli.rs`
- `Create` `crates/pcb-tui/src/diagnostics.rs`
- `Create` `crates/pcb-tui/src/renderer.rs`
- `Create` `.github/workflows/tui.yml`

#### Slice 3
- `Create` `crates/pcb-tui/src/workbench.rs`
- `Create` `crates/pcb-tui/src/app.rs`
- `Modify` `crates/pcb-tui/src/lib.rs`
- `Modify` `crates/pcb-tui/src/main.rs`
- `Create` `crates/pcb-tui/tests/pty_static.rs`
- `Create` `crates/pcb-tui/tests/pty_diagnostics.rs`

#### Slice 4
- `Create` `crates/pcb-tui/src/session.rs`
- `Modify` `crates/pcb-tui/src/app.rs`
- `Modify` `crates/pcb-tui/src/lib.rs`
- `Create` `crates/pcb-tui/tests/pty_live_and_remote.rs`
- `Create` `crates/pcb-tui/README.md`
- `Modify` [`README.md`](../../README.md)
- `Modify` [`crates/README.md`](../../crates/README.md)

---

## Future Improvements (Post-v1)

- One-shot inline scrollback snapshot command (`pcb-tui show board.kicad_pcb` via `app.show_frame(...)`).
- DRC violation overlay/panel, net hover hit-testing/inspector tooltips, and timed Play/Pause timeline replay.
- Pre-built GitHub Release binaries / Homebrew formula for macOS and Linux.
- Optional `vello_cpu` thread-count cap (`RenderSettings { num_threads, .. }`) if low-RAM remote SSH hosts need reduced Peak RSS on `combined_unit`-scale boards.
