# Research: `tgk` (v0.2.1) Crate APIs, Backends, Input/Text Model, SSH/tmux Behavior, and ADR-0013 Audit

**Date:** 2026-12-31
**Issue:** [#346](https://github.com/domesticmouse/pcb-router-rs/issues/346)
**Question:** What are the exact primary-source capabilities, APIs, operational constraints, and dependency characteristics of [`terminal-graphics/tgk`](https://github.com/terminal-graphics/tgk) (`v0.2.1`, commit `b168b52e978c8c9f6e742cce1b8dd46ccac16c37`, identical to `main` as of `2026-12-31`) relevant to building an interactive terminal PCB workbench in `pcb-router-rs`?

**Primary sources audited:**
- Repository policy & workspace baseline: [`Cargo.toml`](../../Cargo.toml), [`Cargo.lock`](../../Cargo.lock), [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md), [`crates/pcb-wasm/deny.toml`](../../crates/pcb-wasm/deny.toml)
- `terminal-graphics/tgk` (`v0.2.1` / `b168b52`):
  - Workspace metadata & CI/release: `Cargo.toml`, `Cargo.lock`, `deny.toml`, `rust-toolchain.toml`, `.github/workflows/ci.yml`, `.github/workflows/release.yml`, `xtask/src/ci.rs`, `README.md`, `docs/compatibility.md`, `docs/wgpu.md`, `docs/building-the-host.md`, `docs/troubleshooting.md`, `docs/releasing.md`
  - `tgk` crate: `crates/tgk/Cargo.toml`, `crates/tgk/src/lib.rs`, `crates/tgk/src/app/{mod.rs,options.rs,surface.rs,router.rs,picture.rs}`, `crates/tgk/src/app/chrome/{mod.rs,cells.rs,toolbar.rs}`, `crates/tgk/src/pixel_source.rs`, `crates/tgk/src/transport.rs`, `crates/tgk/src/shm.rs`, `crates/tgk/src/presenter/{mod.rs,motion.rs,scale.rs,link.rs,quality.rs}`, `crates/tgk/examples/live_pixels.rs`, `crates/tgk/tests/{app.rs,common/mod.rs}`
  - `tgk-core` crate: `crates/tgk-core/Cargo.toml`, `crates/tgk-core/src/{lib.rs,frame.rs,pixel.rs,geometry.rs,region.rs,renderer.rs,input.rs}`
  - `tgk-term` crate: `crates/tgk-term/Cargo.toml`, `crates/tgk-term/src/{lib.rs,terminal.rs,capabilities.rs,probe.rs,tty.rs,mode.rs,event.rs,mouse.rs,input.rs,restore.rs,signal.rs}`, `crates/tgk-term/src/harness/{mod.rs,profile.rs}`
  - `tgk-protocol` crate: `crates/tgk-protocol/Cargo.toml`, `crates/tgk-protocol/src/{lib.rs,sequence.rs}`, `crates/tgk-protocol/src/model/mod.rs`
  - `tgk-wgpu` crate: `crates/tgk-wgpu/Cargo.toml`, `crates/tgk-wgpu/src/lib.rs`, `crates/tgk-wgpu/examples/hello_gpu.rs`
  - `tgk-ladybird` crate: `crates/tgk-ladybird/Cargo.toml`, `crates/tgk-ladybird/src/{lib.rs,discovery.rs,ring.rs}`
- GitHub API metadata for `terminal-graphics/tgk` (tags, releases, GitHub Actions release runs `52809125019` and `52328637733`).

---

## Executive Summary

**`tgk` (`default-features = false`) is remarkably lean, clean, and well-engineered for a native Unix (macOS + Linux) Kitty-graphics terminal PCB workbench — while `tgk-wgpu` and `tgk::ladybird` carry heavy operational/dependency footprints that are unnecessary for 2D PCB rendering.**

Key findings at a glance:

1. **Lean core runtime (`tgk` with `default-features = false`):** Pulls only **10 active external crates** on Linux/macOS (**only 5 net-new** beyond `pcb-router-rs`'s existing root `Cargo.lock`: `adler2`, `miniz_oxide`, `signal-hook`, `signal-hook-registry`, `unicode-width`), **zero proc-macros**, **zero `syn`**, **zero `cc`**, **zero duplicate major versions**, and 100% ADR-0013-compliant permissive licenses (`MIT` / `Apache-2.0` / `Zlib` / `BSD-*`). Caller crates keep `#![forbid(unsafe_code)]` unconditionally.
2. **Pull-based single-threaded `App` loop fits a PCB workbench cleanly — use `renderer: None` + `App::present`:** `App::next(deadline)` owns terminal I/O, pacing (`Event::Redraw`), input routing (`Event::Input`), resize (`Event::Resized`), and frame-synced text (`App::text()`). **Critical pitfall:** attaching `PixelSource` swallows `InputEvent` in a no-op `Renderer::input` instead of delivering `Event::Input`, so an interactive CPU/GPU PCB workbench should mount an unattached surface (`renderer = None`) and push frames via `App::present` (or implement `Renderer` directly).
3. **`TextLayer` + `DisplayMode::Fullscreen { chrome_rows: 0 }` supports a crisp toolbar, sidebar, and timeline bar — with a key tmux/cmux constraint:** `TextLayer` ships atomically with pixel frames inside a single `DEC 2026` synchronized update. On native Kitty/Ghostty/iTerm2/Rex/Herdr, `Fullscreen` sits at `z = BEHIND_TEXT` so both opaque panels (`bg: Some(...)`) and transparent overlays (`bg: None`) layer over pixels. Inside `tmux` (`allow-passthrough on`) and `cmux`, graphics use Unicode placeholders (`U+10EEEE`), so **any `TextLayer` cell over pixels cuts a hole in the image** (restored when erased, up to column 296). Designing the top toolbar, layer sidebar, and bottom timeline bar as **opaque non-overlapping edge bands** (and keeping the board camera inside the remaining inner pixel sub-rect) renders identically on Ghostty, kitty, iTerm2, SSH, cmux, and tmux.
4. **Skip `tgk-wgpu` and `tgk::ladybird` for v1 (use direct CPU `FrameBuffer` rendering):**
   - `tgk-wgpu` adds **86 active Linux/macOS external crates** (74 net-new), introduces duplicate major versions (`rustc-hash 1.1` vs root `2.1`, `hashbrown 0.16` + `0.17`, `syn 2` + `syn 3`), pulls `pkg-config` + proc-macros, fails with `GpuError::NoAdapter` on headless Linux SSH boxes lacking Mesa `lavapipe`/`llvmpipe`, and performs a **full-frame synchronous GPU→CPU readback** on every frame even when `set_damage` is used.
   - `tgk::ladybird` requires an external C++ `tgk-ladybird-host` binary + bundled Ladybird runtime (~16 GB / ~20 min build from source, shipping **LGPL** third-party libraries). Always set `default-features = false` on `tgk`.
5. **First-class headless CI testability (`ubuntu-latest`):** `tgk-term` (`features = ["harness"]`) provides a real POSIX PTY + in-process scripted terminal emulator (`Profile::ghostty()`, `kitty()`, `iterm2()`, `cmux()`, `tmux().passing_through_to(...)`, `no_graphics()`, `.over_ssh()`, plus simulated `Link` bandwidth/latency), and `tgk-protocol` (`features = ["model"]`) provides an in-memory reference terminal that validates protocol hygiene and rasterizes output pixels/text without a real TTY or GPU.
6. **Platform, maturity, and crates.io caveats:**
   - **Unix-only** (macOS + Linux; no Windows support).
   - **Very new pre-1.0 project** (single maintainer `@tjunnone`, `v0.2.0` released `2026-12-28`, `v0.2.1` tagged `2026-12-30` with a draft GitHub release). Live crates.io publication of `0.2.1` could not be probed directly from this sandbox (`crates.io` DNS blocked) and must be verified before pinning registry versions.

---

## 1. Crate Architecture & API Surface

`terminal-graphics/tgk` (`v0.2.1`, `edition = "2024"`, `rust-version = "1.100"`, `license = "MIT"`) is a Cargo workspace (`resolver = "3"`) containing six library crates plus the `tg` CLI (`publish = false`):

| Crate | Purpose | Runtime Deps (Non-`tgk`) | `unsafe` Posture |
| :--- | :--- | :--- | :--- |
| **`tgk-core`** | Geometry (`PixelSize`, `PixelRect`, `CellSize`, `GridSize`, `CellRect`), `Rgba8`, `ColorScheme`, `PixelFormat`, `AlphaMode`, `FrameBuffer`/`FrameView`/`FrameHandle`/`FramePool`/`Recycle`, `Region`/`RegionScratch`, `InputEvent` types, `Renderer` trait, UI models | **0** (zero runtime deps) | `#![forbid(unsafe_code)]` |
| **`tgk-protocol`** | Terminal Graphics Protocol builders (`kitty`), reply parsers (`reply`), Unicode placeholders (`placeholder`), escape-sequence tokenizer (`parser`), control sequences (`sequence`), optional test `model` feature | **0** (zero runtime deps) | `#![forbid(unsafe_code)]` |
| **`tgk-term`** | POSIX TTY discovery/raw mode, startup capability probe, mode undo stack, panic/signal restoration, input decoder, buffered writer thread, optional PTY test `harness` feature | `rustix`, `signal-hook` | `#![forbid(unsafe_code)]` |
| **`tgk`** | High-level `App` runtime, `Options`, `DisplayMode`, `SurfaceOptions`, `TextLayer`, built-in chrome, `Presenter` (tile diffing, motion copy, adaptive resolution, SSH link pacing), `Transport` staging (SHM/file/inline), `PixelSource`, re-exports `tgk-core`, `tgk-protocol` (`tgk::protocol`), `tgk-term` (`tgk::term`), and optionally `tgk-ladybird` (`tgk::ladybird`, **on by default**) | `miniz_oxide`, `rustix`, `unicode-width` (+ `tgk-core`, `tgk-protocol`, `tgk-term`, optional `tgk-ladybird`) | `#![deny(unsafe_code)]` — 1 module (`src/shm.rs`, 3 `unsafe` blocks for `mmap`/`from_raw_parts_mut`/`munmap`) |
| **`tgk-wgpu`** | Headless `Gpu` + `GpuCanvas` / `GpuFrame` wrapper around `wgpu 31.0.1` (`metal`, `vulkan`, `gles`) with synchronous readback into `tgk` | `wgpu 31.0.1` (+ `tgk` with `default-features = false`) | `#![forbid(unsafe_code)]` |
| **`tgk-ladybird`** | IPC client + SHM frame ring for external C++ `tgk-ladybird-host` browser/image decoder process | `rustix` (+ `tgk-core`) | `#![deny(unsafe_code)]` — 1 module (`src/ring.rs`, SHM `mmap` + `copy_nonoverlapping` + `unsafe impl Send`) |

*Sources: `Cargo.toml:1-46`, `crates/*/Cargo.toml`, `crates/*/src/lib.rs`.*

### 1.1 Event Loop Ownership & `App` Lifecycle

- **`App` is single-threaded** and owns `Terminal`, all `Surface` instances, `Chrome`/`TextLayer`, `Router`, and the `mpsc::Receiver<EngineEvent>` (`crates/tgk/src/app/mod.rs:348-396`). Three background threads managed by `tgk-term` (`tgk-input`, `tgk-writer`, `tgk-signals`) plus any renderer threads send events into a single bounded `mpsc::sync_channel(1024)`.
- **Startup (`App::open(options: Options) -> Result<App, AppError>`):**
  - Opens the TTY in raw mode, runs the startup capability probe (`Terminal::open`), and — if graphics are supported — sends a silent `Delete` to abort any truncated chunked upload left by a prior crashed process (`app/mod.rs:440-518`).
  - Does **not** enter the alternate screen during `App::open`; callers can inspect `app.capabilities()`, `app.grid()`, `app.cell_size()`, `app.transport()`, and `app.stdout_is_terminal()` before mounting any surface (`app/mod.rs:532-578`).
- **Pull-based loop (`App::next(&mut self, deadline: Option<Instant>) -> Result<Step, AppError>`):**
  - Drives frame presentation (`pump`), fence timeouts, HUD/notice timers, redraw pacing (`offer_redraws`), input routing, and chrome updates, draining up to `256` queued channel events per turn so frame coalescing always picks the newest frame (`app/mod.rs:62,1459-1503`).
  - Returns `Step::Event(Event)`, `Step::Timeout`, or `Step::Exit(Exit::{Quit, Signal(Signal), InputEnded})` (`app/mod.rs:125-181`).
  - Passing `deadline = Some(next_tick)` lets an application integrate background routing progress polling (e.g., draining a `pcb_core::observe::RouteObserver` channel or advancing playback ticks at 4–60 Hz) cleanly without spawning an extra wake thread!
- **Shutdown (`App::close(self)` and `Drop for App`):**
  - Stops all attached renderers, deletes `Fullscreen`/`Region` images (or consolidates `Inline` images into scrollback), flushes in-flight fences up to `Options::flush_timeout` (default `2 s`), drains the outbox, and restores terminal modes + termios via `Terminal::close` (`app/mod.rs:2656-2693,2810-2816`).

### 1.2 `DisplayMode` & `SurfaceOptions`

`App::add_surface(&mut self, mode: DisplayMode, options: SurfaceOptions, renderer: Option<Box<dyn Renderer>>) -> Result<SurfaceId, AppError>` supports four display modes (`app/surface.rs:16-48`, `app/mod.rs:590-648`):

| Mode | Alt Screen? | Auto-Resizes on Terminal Resize? | Default `z_index` | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `DisplayMode::Fullscreen { chrome_rows }` | **Yes** (`enter_alternate_screen()`) | **Yes** (fills grid minus top toolbar row and bottom `chrome_rows`) | `BEHIND_TEXT` (`i32::MIN / 2 - 1`) | Automatically enables `HiddenCursor`, `Mode::KEYBOARD`, `InBandResize`, `FocusReports`, `VisibilityReports`. |
| `DisplayMode::Region(CellRect)` | **No** (stays on whichever screen buffer is active; no public `enter_alternate_screen` method exists!) | Clamps existing `CellRect` to grid only; **no `resize_surface(id, CellRect)` method exists** | `0` (use `.behind_text()` for `BEHIND_TEXT`) | Changing the region rect on resize requires `remove_surface` + `add_surface`. |
| `DisplayMode::Inline { cols, rows }` | No (main screen) | Re-anchors on reflow via cursor query | `0` | Scrolls if needed to reserve rows; leaves final image in scrollback on exit. |
| `DisplayMode::Embedded { cols, rows }` | No | Fixed cells (rows capped at `297` due to placeholder diacritic limit) | `0` | Virtual placement driven by caller printing `app.placeholder_text(id)`. Open-loop paced (`20 MB/s`). |

`SurfaceOptions` (`app/surface.rs:63-122`):
- `live: bool` (default `true`; `SurfaceOptions::still()` sets `false`, disabling dynamic resolution).
- `z_index: Option<i32>` (`.z_index(i32)` or `.behind_text()`).
- `interactive: bool` (default `false`; `.interactive(true)` enables mouse/paste/keyboard modes via `enter_interactive_modes()` and auto-focuses the first interactive surface).

### 1.3 Frame Buffers, Damage, and Rendering Patterns

`tgk-core` frame types (`tgk-core/src/frame.rs`, `pixel.rs`, `region.rs`):
- `PixelFormat`: `Bgra8` (4 Bpp), `Rgba8` (4 Bpp, TGP `f=32`), `Rgb8` (3 Bpp, TGP `f=24`).
- `AlphaMode`: `Premultiplied` or `Straight` (TGP requires straight alpha; `tgk` converts premultiplied/BGRA via `tgk_core::kernel` during encoding).
- `FrameBuffer`: tightly packed owned `Vec<u8>` with `new`, `from_pixels`, `reset` (reuses capacity), `pixels_mut`, `row_mut`, `damage_mut() -> &mut Region`, and `view() -> FrameView<'_>`.
- `Region` & `RegionScratch`: Y-X banded non-overlapping rectangle set (`set_rect`, `set_rects`, `add`, `union`, `intersection`, `difference`, `clip`, `simplify`). Zero-allocation steady-state via `FramePool::new(cap)` → `pool.take()` / `pool.lease(buffer) -> FrameHandle` (`Drop` recycles the `FrameBuffer` back into the pool via `Arc<dyn Recycle>`).

**Two submission patterns — and a subtle interaction trap:**

1. **Main-thread paced pull (`renderer = None` + `App::present`, used by `tgk-wgpu` and `hello_gpu.rs`):**
   - Call `app.request_redraw(surface)?`.
   - On `Step::Event(Event::Redraw(surface))` (paced to `Options::max_fps`, coalesced, automatically paused while window is hidden, and auto-fired on resize):
     - Query `app.surface_size(surface)` (`PixelSize`), render into a pooled `FrameBuffer`, mark `buffer.damage_mut().set_rect(...)` (or dirty sub-rects), optionally update `app.text()`, and call `app.present(surface, pool.lease(buffer))?`.
   - Interactive input on this surface arrives directly in `App::next` as **`Event::Input(surface, InputEvent)`** (`app/mod.rs:2162-2169`).
2. **Background-thread push (`renderer = Some(Box<dyn Renderer>)`, e.g., `PixelSource` in `live_pixels.rs`):**
   - `Renderer` trait (`tgk-core/src/renderer.rs:25-88`, object-safe `Send`): `start(Viewport, EventSink)`, `set_viewport(Viewport)`, `input(InputEvent)`, `set_activity(Activity)`, `request_full_frame()`, `command(Command)` (default `Unsupported`), `stop()`.
   - `PixelSource::new() -> (PixelSource, PixelSender)` lets a worker thread query `sender.viewport()` and push `sender.send(FrameHandle)`.
   - **Important gotcha:** `PixelSource::input(&mut self, _event: InputEvent)` is a no-op returning `Ok(())` (`pixel_source.rs:144-146`). Because `App::deliver` forwards surface input to `surface.renderer.input(...)` whenever `surface.renderer.is_some()` (`app/mod.rs:2162-2169`), **an interactive surface backed by `PixelSource` silently drops all `Event::Input` events!** For an interactive PCB workbench, use **`renderer = None` + `App::present`** (and run the PCB router on a normal `std::thread` communicating via `std::sync::mpsc`, just like `crates/pcb-ui`!).

### 1.4 `tgk-wgpu` API (`crates/tgk-wgpu/src/lib.rs`)

- Exports `FORMAT = wgpu::TextureFormat::Rgba8UnormSrgb` (textures also permit `Rgba8Unorm` views for direct sRGB output), `Gpu`, `GpuCanvas`, `GpuFrame`, `GpuError`, and re-exports `pub use wgpu;` (`31.0.1`).
- `Gpu::new()`: creates a headless `wgpu::Instance::new_without_display_handle_from_env()`, honors `WGPU_BACKEND` / `WGPU_POWER_PREF` / `WGPU_ADAPTER_NAME`, requests a `LowPower` hardware adapter first, falls back to `force_fallback_adapter: true`, and requests all adapter limits with zero optional features (`tgk-wgpu/src/lib.rs:110-134`).
- `GpuCanvas::new(&mut app, &device, &queue, mode, options)` calls `app.add_surface(mode, options, None)` and maintains a single `Target` (`Texture` + `TextureView` + 256-byte row-aligned `MAP_READ` staging `Buffer`) plus a 2-frame `FramePool` (`POOLED_FRAMES = 2`) and configurable `AlphaMode` (default `Premultiplied`, changeable via `set_alpha`).
- Per-frame cycle (`examples/hello_gpu.rs:95-133`):
  1. `let mut frame = canvas.frame(&app)?;` (recreates GPU texture + staging buffer automatically when `app.surface_size` changes).
  2. Optional `frame.set_damage(rects)` (clips rects to frame bounds; reduces `tgk` CPU diffing/upload only).
  3. Record render passes into `&frame.view`.
  4. `canvas.present(&mut app, frame, [encoder.finish()])?;` — appends `copy_texture_to_buffer`, submits, calls `slice.map_async(Read)` + **blocking** `device.poll(PollType::Wait)`, copies rows stripping 256-byte stride padding into a pooled `FrameBuffer`, and calls `app.present`.

---

## 2. Text Overlay & UI Primitives

### 2.1 `TextLayer` & `TextStyle` (`crates/tgk/src/app/chrome/cells.rs`)

Obtained via `app.text() -> &mut TextLayer`. It maintains a 2D cell grid matching `app.grid()` that auto-resizes on terminal resize (preserving existing in-bounds cells; `cells.rs:190-203,406-411`).

**Public `TextLayer` methods (`cells.rs:413-476`):**
- `size(&self) -> GridSize`
- `clear(&mut self)` — resets all cells to transparent (`None`)
- `print(&mut self, col: u16, row: u16, text: &str, style: TextStyle) -> u16` — clips at row end, returns columns written
- `print_within(&mut self, col: u16, row: u16, cols: u16, text: &str, style: TextStyle) -> u16`
- `fill(&mut self, rect: CellRect, ch: char, style: TextStyle)` — fills rectangle (`' '` + explicit `bg` paints an opaque panel)
- `erase(&mut self, rect: CellRect)` — clears cells back to transparent (splitting wide chars cleanly at edges)
- `TextLayer::width_of(text: &str) -> u16` and `TextLayer::truncate(text: &str, cols: u16) -> String` (appends `…`)

**Styling (`TextStyle`, `cells.rs:23-107`; `TextAttributes`, `tgk-protocol/src/sequence.rs:202-260`):**
- 24-bit truecolor `fg: Option<Rgba8>` and `bg: Option<Rgba8>` (emits `SGR 38;2;r;g;b` / `48;2;r;g;b`; `alpha` channel is ignored by terminal text).
- Attributes: `BOLD`, `DIM`, `ITALIC`, `UNDERLINE`, `REVERSE`, `STRIKETHROUGH` (chainable via `.bold()`, `.dim()`, `.italic()`, `.underline()`, `.reverse()`, `.strikethrough()`).
- Unicode safety: custom grapheme cluster splitter (`clusters`) + `unicode-width` with measurements tuned to Ghostty 1.4 / kitty 0.51 / iTerm2 3.7.10; control characters sanitized to `?`.

### 2.2 Frame Synchronization & Z-Order

- **Incremental ANSI diffing:** `Chrome::write` composites built-in chrome (toolbar, status row, HUD, notices, dialogs, menus) on top of `TextLayer`, diffs `shown` vs `next`, and emits minimal cursor-move + SGR sequences (`app/chrome/mod.rs:615-652`).
- **Frame-locked presentation:** When `app.text()` is mutated before `app.present(...)`, `App::submit_frame` marks the surface with `carries_chrome` and waits up to `CHROME_WAIT = 50 ms` so `App::pump` wraps both `self.chrome.write(&mut batch)` and `surface.presenter.present(&mut batch, now)` inside a **single `DEC 2026` synchronized update** (`CSI ? 2026 h` … `CSI ? 2026 l`; `app/mod.rs:89,1050-1058,1615-1650`). If only `TextLayer` changes (e.g., cursor hover highlight or elapsed timer tick without board re-render), `write_chrome()` flushes those cells standalone with zero pixel encoding or GPU work (`app/mod.rs:1415-1429,1698-1700`).
- **Built-in chrome widgets (`app/mod.rs:1228-1298`):**
  - `set_status(&str)`, `notice(&str)` (4 s transient toast), `prompt(label, text) -> bool` (inline single-line editor in the bottom `chrome_rows` row returning `Event::Prompt(Option<String>)`), `set_hud(bool)` (`F12` FPS/transport/scale bar).
  - `set_toolbar(Option<&Toolbar>)` is specifically a 1-row **browser** toolbar (Back, Forward, Reload/Stop, editable URL field) rasterized onto internal `SurfaceId(0)` (`app/chrome/toolbar.rs:28-55`) — not a generic CAD toolbar.
  - Modal `Dialog` and popup `Menu` overlays exist in `Chrome`, but in `v0.2.1` they are only opened in response to `RendererEvent::Dialog` / `RendererEvent::Menu` (`app/mod.rs:2245-2258`), not via direct `App::open_dialog` / `App::open_menu` methods.

### 2.3 Suitability for a PCB Workbench (Toolbar, Layer Sidebar, Timeline Bar)

**Yes — `TextLayer` can cleanly render a top toolbar, left/right layer sidebar, and bottom timeline bar around/over the PCB pixel canvas, with one crucial architectural rule for tmux/cmux compatibility:**

- **How native terminals vs. tmux/cmux differ:**
  - On **Ghostty 1.4, kitty, iTerm2, Rex, Herdr** (direct placement), `DisplayMode::Fullscreen` places pixels at `z = BEHIND_TEXT` (`-1_073_741_825`), strictly behind cell backgrounds (`BACKGROUNDS = i32::MIN / 2`). Cells with `bg: None` let pixels show right through; cells with `bg: Some(color)` draw an opaque panel over the pixels (`docs/wgpu.md:50-65`, `app/mod.rs:73-78`).
  - Inside **tmux** (`Placeholders::All`) and **cmux** (`Placeholders::BelowBackgrounds`), `tgk` renders graphics using **Unicode placeholder cells (`U+10EEEE`)** in the text grid (`app/mod.rs:464-470`). Writing *any* `TextLayer` cell over a placeholder cell replaces the placeholder glyph and **cuts a cell-sized hole in the image** (`docs/wgpu.md:185`). When cleared via `erase`/`clear`, `cells::restore` automatically restores the placeholder cells (up to column `296` because Kitty placeholder column diacritics max out at `MAX_DIACRITIC_VALUE = 296`; `cells.rs:724-770`).
- **Recommended PCB workbench layout pattern:**
  - Use a single **`DisplayMode::Fullscreen { chrome_rows: 0 }`** surface with `SurfaceOptions::default().interactive(true)` (automatically enters alt-screen, hides cursor, enables Kitty keyboard + in-band resize + focus/visibility reports, and auto-resizes on terminal resize).
  - Divide the terminal grid into **non-overlapping docked cell regions** (e.g., Row `0` = top toolbar, Columns `0..24` = left layer/overlay sidebar, Last row = bottom timeline/scrubber bar, remaining inner rectangle = PCB board viewport), and paint the toolbar/sidebar/timeline with **opaque `TextStyle::bg(panel_bg)`** cells in `TextLayer`.
  - Use `app.cell_size()` (`CellSize { width_px, height_px }`) to compute the exact pixel rectangle of the inner board viewport `(col * width_px, row * height_px)` so the PCB renderer draws the board cleanly inside the unobstructed canvas region (avoiding any hole-cutting artifacts in tmux/cmux while retaining full pixel-accurate hit-testing for both the board and the `TextLayer` panels!).
  - Reserve `bg: None` transparent overlays over copper for optional HUD badges only when `app.capabilities().tmux.is_none() && app.capabilities().draws_below_cell_backgrounds()`, or use opaque `bg: Some(...)` floating tooltips/inspectors (which work in tmux/cmux too because `cells::restore` repairs placeholders when the tooltip moves or closes).

---

## 3. Input & Resize Routing

### 3.1 Keyboard Input, Shortcuts, and Signals

- **Protocol negotiation (`tgk-term/src/mode.rs:45-50`, `input.rs:1-12`):**
  - On terminals supporting the Kitty keyboard protocol (`capabilities.keyboard.is_some()`), `tgk` pushes `Mode::KEYBOARD` = `DISAMBIGUATE | REPORT_EVENTS | REPORT_ALL_KEYS | REPORT_TEXT` (flags `1 | 2 | 8 | 16`).
  - Falls back automatically to legacy UTF-8 / C0 / `ESC`-prefixed `Alt+key` / `SS3` decoding, with a configurable `escape_timeout` (default `50 ms`, `tgk-term/src/terminal.rs:47,65`) to disambiguate bare `Esc` from `Alt+key` / `CSI` prefixes.
- **`KeyEvent` model (`tgk-core/src/input.rs:78-484`):**
  - `key: Key` (`Char(char)` unshifted — covers digits `'0'..'9'`, letters `'a'..'z'`, symbols — `Escape`, `Enter`, `Tab`, `Backspace`, `Insert`, `Delete`, `Left`/`Right`/`Up`/`Down`, `PageUp`/`PageDown`, `Home`/`End`, `F(1..=35)`, `Keypad(...)`, `Media(...)`, `Modifier(...)`, `Unidentified`).
  - `modifiers: Modifiers` bitmask (`SHIFT`, `ALT`, `CTRL`, `SUPER`, `HYPER`, `META`, `CAPS_LOCK`, `NUM_LOCK`; `without_locks()` helper for shortcut matching).
  - `kind: KeyKind::{Press, Repeat, Release}` — terminals without `REPORT_EVENTS` get a synthesized `Release` immediately after `Press` (`router.rs:447-451`), so handle actions on `Press` (and `Repeat` where appropriate).
  - `text: Option<String>`, `shifted: Option<char>`, `base: Option<char>` (physical US QWERTY key for layout-independent shortcuts).
- **Shortcuts & `Ctrl+C` (`app/options.rs:209-270`, `app/mod.rs:1939-1976,2110-2123`):**
  - Default `Shortcuts::default()`: `Ctrl+Q` → `Exit::Quit`; `Ctrl+C` → copies focused renderer selection or falls back to `Exit::Quit` (always quits when `renderer = None`); `F12` → toggles performance HUD; `Ctrl+Z` → suspends process via `SIGTSTP` and redraws on `SIGCONT`.
  - Customizable via `Options::shortcuts(...)`: use `Shortcuts::application` to force specific chords to arrive as `Event::Key` even while an interactive surface is focused, or `Shortcuts::none()` to handle all keys (including `Ctrl+C` and `F12`) in application code.
- **OS signals (`tgk-term/src/signal.rs`, `event.rs:56-102`):**
  - In raw mode, `Ctrl+C` is delivered as a normal key event (`Key::Char('c')` + `Modifiers::CTRL`), NOT `SIGINT`.
  - External `SIGTERM`, `SIGHUP`, `SIGINT`, `SIGQUIT` arrive as `Step::Exit(Exit::Signal(Signal))` on first delivery; a second termination signal triggers immediate emergency restoration (`restore::restore()`) and re-raises the OS default handler (`signal.rs:76-87`).

### 3.2 Mouse Input (Click, Drag, Wheel, Pixel vs. Cell Coordinates)

- **Modes enabled (`app/mod.rs:777-783`, `tgk-term/src/mode.rs:17-20,57-63`):**
  - Automatically enabled when `Options::mouse(true)` (default) and any surface has `interactive(true)`: `DEC 1003` (all-motion tracking) + `DEC 1006` (SGR) + `DEC 1016` (SGR-Pixels when supported), plus `OSC 22` pointer shapes (`App::set_pointer_shape(id, PointerShape)` — automatically translated to X11 cursor names on iTerm2; `capabilities.rs:426-449`).
- **Surface-local device-pixel routing (`app/router.rs:204-428`):**
  - For interactive unattached surfaces (`renderer = None`), events arrive as `Event::Input(surface_id, InputEvent::Pointer(PointerEvent))` or `InputEvent::Wheel(WheelEvent)`:
    - `PointerEvent`: `kind: PointerKind::{Press(MouseButton), Release(MouseButton), Move, Leave}`, `position: PixelPoint` (relative to surface top-left in **device pixels**), `buttons: Buttons` (`Left`, `Middle`, `Right`, `Back`, `Forward`), `modifiers: Modifiers`, `clicks: u32` (built-in multi-click detector: `500 ms` interval, `4.0` CSS px radius).
    - **Drag capture & clamping:** Pressing a button captures the drag to the originating surface and clamps out-of-bounds motion coordinates to the surface edges (`router.rs:243-257,331-347`). Lost releases (e.g., released outside the terminal window) are synthesized automatically when a subsequent `Move(None)` arrives (`router.rs:281-286`).
    - **Wheel acceleration:** `WheelEvent { position: PixelPoint, delta_x: i32, delta_y: i32, modifiers }` steps by 1 cell (`cell.width_px` / `cell.height_px`), ramping from 1× to 2× (`8/8` to `16/8`) during rapid bursts (`< 40 ms`; `router.rs:18-20,376-427`).
  - **Coordinate fallbacks & HiDPI normalization:**
    - On terminals without `DEC 1016` SGR-Pixels (notably **inside `tmux`**, which only advertises `DEC 1006` cell SGR — see `harness/profile.rs:145-155`), `tgk` receives `MousePosition::Cell { col, row }` and maps each event to the **pixel center** of that cell `(col * width_px + width_px / 2, row * height_px + height_px / 2)` (`router.rs:484-493`).
    - On **iTerm2** (which reports SGR-Pixels in 1-based points rather than Retina pixels), `Decoder` multiplies coordinates by `capabilities.mouse_point_scale()` (`OSC 1337 ; ReportCellSize`) so callers always receive true device pixels (`capabilities.rs:413-417`, `input.rs:106-116`).
  - Mouse events outside all interactive surfaces arrive as `Event::Mouse(MouseEvent)` (with raw `MousePosition::{Cell, Pixel}`).

### 3.3 Focus, Visibility, and Resize Geometry

- **Focus (`DEC 1004`):** Emits `Event::Focus(bool)`. On focus loss (`false`), `App` automatically synthesizes release events for all held keys and mouse buttons (`app/mod.rs:1900-1908`).
- **Visibility (`DEC 2033`):** Handled internally (`self.window.visible`); pauses `Event::Redraw` and frame presentation while the terminal window is hidden (`app/mod.rs:1607,1743,1909-1912`).
- **Resize & cell-pixel geometry (`app/mod.rs:2355-2398,2427-2507`, `signal.rs:66-72`):**
  - Prefers **in-band resize (`DEC 2048`)** when supported (suppressing duplicate `SIGWINCH` via `ActiveModes::in_band_resize`), falling back to `SIGWINCH` + `TIOCGWINSZ`.
  - Updates `self.grid` and `self.cell` (using `TIOCGWINSZ` on iTerm2 where `CSI 16 t` reports points, and re-querying `CSI 16 t` / `OSC 1337 ; ReportCellSize` on resize to catch font-size or monitor-DPI changes).
  - Resizes `TextLayer`, re-lays out `Fullscreen` surfaces, queues an automatic `Event::Redraw(surface)` for unattached surfaces whose pixel size changed, and delivers `Event::Resized(GridSize)`.

---

## 4. SSH, tmux, and Unsupported-Terminal Behavior

### 4.1 Startup Capability Probing (`crates/tgk-term/src/probe.rs`)

`Terminal::open` sends a single batched query stream fenced by `DA1` (`CSI c`), with a default timeout of **`500 ms` locally** or **`2 s` over SSH** (detected via `SSH_CONNECTION`, `SSH_CLIENT`, or `SSH_TTY`; `terminal.rs:26-31,222-226`). The probe tests:
1. Kitty keyboard protocol (`query` → `push ALL` → `query` → `pop`).
2. Graphics transports: inline (`t=d`), plus real 1-pixel POSIX SHM (`/tgk<pid><rand>`, `<= 30` bytes for macOS's 31-byte `shm_open` limit) and private temp/regular files (`...tty-graphics-protocol...`) as a **ground-truth locality test** (remote SSH terminals fail to open local SHM/files, proving remoteness even without `SSH_*` env vars; `probe.rs:3-6,280-337`, `capabilities.rs:172-174`).
3. Feature queries (`a=q,e=...`) and live 1×2 undisplayed image probes for PNG (`f=100`), partial in-place edits (`a=f,r=1`), PNG edits (`a=f,r=1,f=100`), and frame-to-frame copies (`a=c`), followed by silent cleanup deletes (`probe.rs:190-244`).
4. 7 `DECRQM` modes (`1016`, `2026`, `2048`, `2031`, `2033`, `1004`, `2004`), `CSI 16 t` (cell px), `CSI 14 t` (text-area px), `OSC 1337 ; ReportCellSize` (iTerm2 points/scale), `OSC 10`/`11` (fg/bg), `XTVERSION`, `CSI ? 996 n` (color scheme), and `DECXCPR`.
5. **tmux second-stage probe:** If `XTVERSION` identifies `tmux` (or `TMUX` is set and direct graphics received no reply), `probe::run` sends a second batch wrapped in `DCS tmux; ... ST` (`Framing::Tmux`) fenced by a wrapped `DA1` to discover the **outer terminal's** identity, graphics transports, and partial-update capabilities (`probe.rs:94-104,247-254,409-414`).

### 4.2 Exact Error Variants on Unsupported Terminals, Non-TTY, and tmux

| Condition | Where It Fails | Exact Error Type & Diagnostic Message |
| :--- | :--- | :--- |
| Piped stdin/stdout and no controlling `/dev/tty` (non-TTY) | `App::open` | `AppError::Terminal(OpenError::Tty(TtyError::NotATerminal))` (`"no interactive terminal found (no controlling tty, and stdin/stdout are not a terminal)"`) |
| Second `App::open` in same process | `App::open` | `AppError::Terminal(OpenError::AlreadyOpen)` |
| Unsupported terminal (Apple Terminal, Alacritty, xterm, GNU Screen, Zellij without Kitty passthrough) | `App::add_surface` / `show_frame` (`App::open` succeeds!) | `AppError::NoGraphics` (`"this terminal lacks Terminal Graphics Protocol support (run \`tg doctor\` to diagnose)"`) |
| Inside `tmux` with `allow-passthrough off` | `App::add_surface` / `show_frame` | `AppError::NoPassthrough` (`"tmux is blocking graphics passthrough; enable it with \`tmux set -g allow-passthrough on\`"`) |
| Terminal reports no cell pixel dimensions | `App::add_surface` | `AppError::NoCellSize` |
| Terminal too small for requested `DisplayMode` | `App::add_surface` | `AppError::NoRoom(DisplayMode)` |

*Sources: `app/mod.rs:186-270,596-619`, `tgk-term/src/terminal.rs:88-109`, `tgk-term/src/tty.rs:37-59,71-93`, `docs/troubleshooting.md:7-32`.*

Because `App::open` succeeds on unsupported terminals, a `pcb-router-rs` TUI binary can inspect `app.capabilities()` (or catch `AppError::NoGraphics` / `AppError::NoPassthrough` / `AppError::Terminal(OpenError::Tty(TtyError::NotATerminal))`) and exit cleanly with an actionable diagnostic (or fall back to a non-graphics mode if ever desired).

### 4.3 Transports, Tile Diffing, Motion Copy, and Adaptive Resolution over SSH & tmux

- **Transport auto-selection (`transport.rs:31-72`, `app/mod.rs:572-578`):** `SharedMemory` (`t=s`) → `TempFile` (`t=t`) → `Inline` (`t=d`). Locally, SHM eliminates base64 encoding; over SSH, SHM/TempFile probes fail so `Inline` is selected automatically.
- **Local tile diffing (`presenter/mod.rs:9-18,74-76`, `app/options.rs:377-393`):** On `SharedMemory` / `TempFile` (`Transport::can_tile() == true`), `Presenter` diffs against a shadow buffer and switches from `Strategy::Single` to `Strategy::Tiled` (~256 px cell-aligned tiles) after 2 consecutive low-damage frames (`<= 40%` dirty tiles by default), uploading only dirty tiles inside a `DEC 2026` synchronized update.
- **Inline / SSH pipeline (`presenter/link.rs`, `motion.rs`, `quality.rs`):**
  - **Motion copy:** Anchor-hash voting (`64 px` patches, block-verified against exact pixels) detects translated regions (ideal for PCB canvas panning!) and emits up to `4` in-terminal `a=c` copy commands when the terminal supports `updates.copies` (Ghostty 1.4, kitty; works inside tmux too when the outer terminal supports copies!).
  - **Partial edits & anti-tearing:** Remaining dirty rects (up to `4`) are encoded as compact PNGs (auto-selecting a 256-color palette when smaller, or parallel `miniz_oxide` zlib level 2 for raw payloads >= 4 KiB), uploaded into hidden frame 2 (`a=f`), and composited atomically onto displayed frame 1 (`a=c`). On terminals without partial edits (iTerm2, cmux), `tgk` uses small overlay images or alternating image IDs so chunked uploads never flash blank.
  - **Pipelined flow control:** `DA1` fences measure RTT and link throughput, keeping up to `MAX_IN_FLIGHT = 32` frames pipelined over high-latency SSH links without stalling or piling up stale frames.
  - **Adaptive resolution & refinement:** Over `Inline`, detail drops only during sustained motion below `20 fps` (`Preference::Smoothness`) or `10 fps` (`Preference::Sharpness`): color precision drops first (`Exact` → `Near`), then whole-number divisors (`1/2`, `1/3`, `1/4` — never fractional scales over SSH, because fractional scaling blurs sharp lines and *increases* PNG size!). Once motion stops (`120 ms` idle), `tgk` sharpens back to exact 1:1 pixels in bounded `50 ms` slices. Locally, dynamic resolution uses the 6-rung ladder `[1.0, 0.85, 0.7, 0.5, 0.35, 0.25]`.
- **Ghostty/macOS Display P3 correction (`app/options.rs:45-79`):** Local Ghostty on macOS interprets image RGB as Display P3 while text uses sRGB; `ColorCorrection::Auto` converts sRGB → Display P3 automatically (disabled over SSH and on Herdr).

### 4.4 Terminal Restoration Guarantees (Drop, Panic, Signals)

`tgk-term` provides **defense-in-depth restoration** across all trappable exit paths (`tgk-term/src/terminal.rs:444-474`, `restore.rs:35-131`, `signal.rs:64-90`):
- **Normal exit (`App::close` / `Drop`):** Deletes non-scrollback images, emits reverse mode-undo sequences (`reset_mode(1016)` before `1006` for kitty, `pop_keyboard_flags`, `1049l`, `25h`, `OSC 22` cursor reset) + `CSI 5 n` drain fence, waits up to `close_timeout` (`500 ms`), and restores original `Termios`.
- **Panics:** `Terminal::open` installs a chained `std::panic::set_hook` (`restore::arm`) backed by a pre-duplicated tty fd, saved `Termios`, and a pre-allocated 512-byte undo buffer prefixed with `CAN + ST + CSI ? 2026 l` (aborts any half-written escape sequence and closes sync updates). Restoration runs **without heap allocations**, abandons the writer thread with a `100 ms` grace period, uses a bounded `10 ms` `try_lock` to prevent deadlock, writes the undo buffer, and calls `tcsetattr(Now)`. Subsequent `Drop` sees `restore::restored() == true` and avoids re-touching the terminal.
- **Signals:** First `SIGTERM`/`SIGHUP`/`SIGINT`/`SIGQUIT` exits cleanly through `App::next`; a second signal runs `restore::restore()` and invokes the default OS handler.
- **Non-trappable caveat:** `SIGKILL` (`kill -9`) cannot restore the terminal or delete images (stale images are cleaned by `tg clear` or the next `App::open`'s startup delete).

---

## 5. `tgk-wgpu` and `tgk::ladybird` Operational Footprint

### 5.1 `tgk-wgpu` Operational Profile

- **Backends compiled (`Cargo.toml:38-44`):** `wgpu 31.0.1` with `default-features = false`, features `["std", "wgsl", "metal", "vulkan", "gles"]`:
  - **macOS:** Metal (`objc2-metal`, `objc2-quartz-core`, `objc2-core-graphics`, `objc2-foundation`). Works out of the box on macOS.
  - **Linux:** Vulkan (`ash` + `gpu-allocator` via `libloading`) and OpenGL ES (`glow` + `khronos-egl` + `wayland-sys` via `pkg-config`/`dlib`).
- **Headless Linux without a GPU:** `Gpu::new()` automatically tries `force_fallback_adapter: true` (`tgk-wgpu/src/lib.rs:119-122`). This succeeds **only** if a software Vulkan ICD (Mesa `lavapipe` / `mesa-vulkan-drivers`) or Mesa EGL/GLES (`llvmpipe`, via `WGPU_BACKEND=gl`) is installed on the host. On minimal headless Linux servers or containers without Mesa/Vulkan drivers, `Gpu::new()` returns **`Err(GpuError::NoAdapter)`** (`tgk-wgpu/src/lib.rs:497-505`, `docs/wgpu.md:183`).
- **Readback cost:** Every `GpuCanvas::present` performs a **full-frame synchronous** `copy_texture_to_buffer` + `map_async(Read)` + blocking `device.poll(PollType::Wait)` + row-by-row copy stripping 256-byte row alignment padding (`tgk-wgpu/src/lib.rs:286-349`). At Retina fullscreen (`3024×1890`), each frame transfers ~`22.9 MB` GPU→CPU (cheap on Apple Silicon unified memory, noticeable latency/bandwidth on discrete PCIe GPUs or software `lavapipe`). Calling `frame.set_damage(...)` skips *neither* full-texture GPU rendering nor full-texture readback (`docs/wgpu.md:127-134`).
- **Zero-GPU CPU rasterization alternative:** `tgk` itself (`default-features = false`) requires **no GPU, no Vulkan/EGL/Mesa libraries, and no `wgpu`**. A pure-Rust CPU rasterizer writing directly into a pooled `FrameBuffer` (`PixelFormat::Rgba8`, `AlphaMode::Premultiplied` or `Straight`) works identically on every local macOS/Linux machine and every minimal headless SSH Linux server, and can rasterize dirty tiles/sub-rects directly without full-frame readback.

### 5.2 `tgk::ladybird` Operational Profile

- **Build & runtime requirements (`docs/building-the-host.md`, `crates/tgk-ladybird/src/discovery.rs`):**
  - `tgk-ladybird` is only a thin Rust IPC client (`rustix` + `tgk-core`); all rendering happens in an external C++ helper executable **`tgk-ladybird-host`** linked against the exact Ladybird commit pinned in `hosts/ladybird/LADYBIRD_REVISION`, alongside Ladybird's sandboxed multi-process browser runtime (`WebContent`, `RequestServer`, `ImageDecoder`, resources, shared libraries).
  - Building from source requires Xcode/CMake/Ninja/Python 3 (macOS) or an Ubuntu 24.04 Docker container (Linux), **~16 GB free disk space**, and **~20 minutes**.
  - At runtime, `tgk_ladybird::locate` searches: (1) explicit path, (2) `TGK_LADYBIRD_HOST`, (3) `../libexec/tgk/runtime` bundled beside the binary, (4) an installed `tg` on `PATH`. If absent, startup fails with `LadybirdError::NotFound`.
  - **License caveat for redistribution:** While the `tgk-ladybird` Rust crate is `MIT`, the bundled Ladybird C++ runtime ships **LGPL-licensed third-party libraries** (requiring source archive distribution — see `tgk-ladybird-runtime-…-sources.tar` in `docs/releasing.md:10`).
- **Recommendation:** Always disable the default `ladybird` feature (`tgk = { version = "...", default-features = false }`) in `pcb-router-rs`.

---

## 6. ADR-0013 Dependency & Compliance Audit

Evaluated directly against [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md) and `terminal-graphics/tgk`'s `Cargo.toml`, `Cargo.lock`, and `deny.toml` (`v0.2.1`).

### 6.1 Exact Transitive Runtime Dependency Closures (Linux/macOS Targets)

Computed by traversing runtime `[dependencies]` from each crate's `Cargo.toml` against `tgk/Cargo.lock` (excluding `tgk`'s benchmark-only `[dev-dependencies]` like `divan`) and comparing against `pcb-router-rs`'s root [`Cargo.lock`](../../Cargo.lock):

| Configuration | `tgk*` Crates | Active Linux/macOS External Crates | Net-New vs `pcb-router-rs` Root `Cargo.lock` | Proc-Macros / `syn` | `cc` / `pkg-config` | Duplicate Major Versions Introduced |
| :--- | :---: | :---: | :---: | :--- | :--- | :--- |
| **`tgk` (`default-features = false`)** | 4 (`tgk`, `tgk-core`, `tgk-protocol`, `tgk-term`) | **10** | **5** (`adler2 2.0.1`, `miniz_oxide 0.9.1`, `signal-hook 0.4.6`, `signal-hook-registry 1.4.8`, `unicode-width 0.2.3`) | **None** (0 proc-macros, no `syn`) | **None** (0 `cc`, 0 `pkg-config`, 0 `build.rs` in `tgk*`) | **None** (`bitflags 2.13`, `errno 0.3`, `libc 0.2`, `linux-raw-sys 0.12`, `rustix 1.1` already match root `Cargo.lock`) |
| **`tgk` (default, with `ladybird`)** | 5 (+ `tgk-ladybird`) | **10** (same Rust deps; adds C++ external host runtime) | **5** Rust (+ external C++/LGPL host binary) | **None** | **None** in Cargo (external C++ build for host) | **None** in Cargo |
| **`tgk-wgpu` (`wgpu 31.0.1` + `tgk` no-default)** | 5 (+ `tgk-wgpu`) | **86** (+ 46 Windows/WASM/Android-only entries in `Cargo.lock`) | **74** | **Yes:** `bytemuck_derive`, `zerocopy-derive`, `thiserror-impl`, `macro_rules_attribute-proc_macro`, `document-features`; pulls **`syn 2.0.119` AND `syn 3.0.10`** | 0 `cc`; **`pkg-config 0.3.34`** (for Linux `wayland-sys` & `khronos-egl`) | **Yes (3 conflicts):** `rustc-hash 1.1.0` (vs root `2.1.5`), `hashbrown 0.16.1` + `0.17.2` (`gpu-allocator` vs `naga`/`indexmap`), `syn 2.0.119` + `3.0.10` (`zerocopy-derive` vs `bytemuck_derive`/`thiserror-impl`) |

**Complete active Linux/macOS external runtime dependency list for `tgk` (`default-features = false`):**
1. `adler2 2.0.1` *(new)* — Adler-32 checksums for `miniz_oxide`
2. `bitflags 2.13.2` *(already in root `Cargo.lock` at `2.13.2`)* — flags for `rustix`
3. `errno 0.3.15` *(already in root `Cargo.lock` at `0.3.15`)* — error codes for `rustix` / `signal-hook`
4. `libc 0.2.191` *(already in root `Cargo.lock` at `0.2.192`)* — OS bindings for macOS `rustix` & `signal-hook`
5. `linux-raw-sys 0.12.1` *(already in root `Cargo.lock` at `0.12.1`)* — Linux syscall defs for `rustix`
6. `miniz_oxide 0.9.1` *(new)* — pure-Rust zlib compression (`default-features = false, features = ["with-alloc"]`)
7. `rustix 1.1.6` *(already in root `Cargo.lock` at `1.1.7`)* — safe POSIX syscalls (`std`, `event`, `fs`, `mm`, `pipe`, `process`, `shm`, `stdio`, `termios`; `+ pty` only under dev-dep `tgk-term/harness`)
8. `signal-hook 0.4.6` *(new)* — safe OS signal iterator (`default-features = false, features = ["iterator"]`)
9. `signal-hook-registry 1.4.8` *(new)* — signal handler registry for `signal-hook`
10. `unicode-width 0.2.3` *(new)* — cell column widths in `TextLayer` (`default-features = false`)

*(Two additional target-gated entries — `windows-link` and `windows-sys` — appear in `Cargo.lock` via `rustix` metadata and already exist in `pcb-router-rs`'s root `Cargo.lock`, though `tgk` itself is Unix-only.)*

### 6.2 License, `unsafe`, MSRV, Edition, and Tier Placement Verdict

- **SPDX License Compliance — PASS:** `tgk` is `MIT`, and `tgk`'s own `deny.toml` (`lines 19-29`, enforced in CI via `cargo deny --locked check`) allows only `["Apache-2.0", "BSD-2-Clause", "BSD-3-Clause", "ISC", "MIT", "Unicode-3.0", "Zlib"]` — a strict subset of ADR-0013's allowlist (`Apache-2.0`, `MIT`, `BSD-2-Clause`, `BSD-3-Clause`, `ISC`, `Zlib`, `Unicode-3.0`, `Unlicense`, `CC0-1.0`, `Apache-2.0 WITH LLVM-exception`). Zero copyleft or non-OSI crates exist in either `tgk` or `tgk-wgpu`.
- **`unsafe` Compliance — PASS:**
  - Caller crates keep `[workspace.lints.rust] unsafe_code = "forbid"` unconditionally (zero proc-macros in `tgk`; `tgk-wgpu` uses `#![forbid(unsafe_code)]` and exposes no unsafe macros).
  - Inside `tgk`, `tgk-core`, `tgk-protocol`, `tgk-term`, and `tgk-wgpu` all enforce `#![forbid(unsafe_code)]`. Only `crates/tgk/src/shm.rs` (3 blocks for POSIX `mmap`/`from_raw_parts_mut`/`munmap`, guarded by `multiple_unsafe_ops_per_block = "deny"` and `undocumented_unsafe_blocks = "deny"`) uses `unsafe` — aligned with ADR-0013's rule permitting audited OS-FFI `unsafe` in Tier 2/3 or excluded leaf crates.
- **MSRV & Edition — PASS:** `tgk` targets `edition = "2024"` and `rust-version = "1.100"` (`rust-toolchain.toml` pins `1.100.1`), matching `pcb-router-rs` (`edition = "2024"`, toolchain `rustc 1.100.0`).
- **ADR-0013 Crate-Tier Placement:**
  - **`tgk` (`default-features = false`):** Cleanly compliant either as a **Tier 3 leaf binary crate** in the root workspace (only 5 tiny new pure-Rust/POSIX crates, zero proc-macros, zero `syn`, zero `cc`, zero duplicate versions, zero impact on `cargo-mutants` of Tiers 0–2) **or** as an **excluded standalone frontend crate** (`crates/pcb-tui/`, mirroring `crates/pcb-ui` and `crates/pcb-wasm`) if we also want to isolate pre-1.0 churn and Unix-only compilation from root `Cargo.lock`.
  - **`tgk-wgpu`:** **NOT compliant with root workspace Tiers 0–2 or `pcb-bench`** (pulls 86 crates, `syn 2.x` + `syn 3.x`, `rustc-hash 1.1` vs root `2.1`, `hashbrown 0.16` + `0.17`, `pkg-config`). If `tgk-wgpu` were ever adopted, ADR-0013 would **require** confining it to an excluded standalone crate with its own `Cargo.lock` and `deny.toml` (`cargo deny check licenses`).

### 6.3 Crates.io Publish & Project Maturity Status

- **Release timeline (verified via GitHub API & git log):**
  - `v0.2.0` was published on GitHub Releases on `2026-12-28T20:07:03Z` (single contributor `@tjunnone`).
  - Commit `137f363` (`2026-12-30`, `"Prepare tgk library crates for crates.io"`) and `b168b52` (`"Bump version to 0.2.1"`) were tagged `v0.2.1` on `2026-12-30T18:05:21Z`. GitHub Actions Release run `52809125019` succeeded and created a **draft** GitHub Release (still draft as of `2026-12-31T04:34Z`).
  - `docs/releasing.md:27-33` specifies that `cargo publish --workspace --locked` is run manually by the maintainer *after* publishing the GitHub Release; `xtask/src/ci.rs:55-64` already validates `cargo publish --workspace --dry-run --locked` on every commit.
  - **Verification caveat:** Outbound DNS to `crates.io` and `index.crates.io` is blocked in this sandbox, and `v0.2.1` was tagged `< 11` hours before this audit (not yet indexed by search engines). **Before adding `tgk = "0.2.1"` to a `Cargo.toml`, confirm live crates.io availability** (e.g., `cargo info tgk` / `https://crates.io/crates/tgk`) — or, if `0.2.1` is still in draft, pin a git revision or wait for the `0.2.1` publish.
  - **Bus-factor / API stability:** At `v0.2.1` with a single maintainer, breaking `0.2 → 0.3` changes are likely. Isolating `tgk` calls behind a thin presentation/input adapter module protects `pcb-router-rs` workbench state and rasterization logic from upstream churn.

---

## 7. Headless Testability (`ubuntu-latest` CI Without Kitty/Ghostty)

`tgk` was specifically designed for headless CI testing — its own GitHub Actions workflow (`.github/workflows/ci.yml` → `cargo xtask ci`) runs the full `tgk`, `tgk-term`, `tgk-protocol`, and `tgk-wgpu` test suites on **`ubuntu-latest`** and **`macos-latest`** with **no real terminal emulator** and **no Ladybird host**.

Three headless testing layers are directly available to downstream crates:

| Layer | Feature Flag / Crate | What It Enables in `ubuntu-latest` CI | Caveats |
| :--- | :--- | :--- | :--- |
| **1. Pure unit tests (no PTY)** | `tgk` (`default-features = false`), `tgk-core`, `tgk-term::input::Decoder` | Test board CPU rasterizer into `FrameBuffer`, damage `Region` computation, cell/pixel hit-testing, layout math, and ANSI/Kitty input sequence decoding via `Decoder::feed` with zero TTY or subprocesses. | Cannot construct `App` directly without a PTY (`App::open` opens a TTY). |
| **2. Scripted PTY harness (full `App` end-to-end)** | `[dev-dependencies]` `tgk-term = { ..., features = ["harness"] }` (re-exported as `tgk::term::harness`) | `Harness::new(Profile::ghostty() \| kitty() \| kitty_0_45() \| iterm2() \| cmux() \| tmux() \| tmux().passing_through_to(...) \| no_graphics())` + `.size(cols, rows)` + `.over_ssh()` + `.link(Link { bytes_per_second, latency })`. Allocates a real Linux/macOS PTY (`rustix/pty`), runs your `App` closure or binary in a detached session, injects raw keys/mouse via `Session::send`, resizes via `Session::resize`, sends POSIX signals via `Session::signal`, captures all raw escape output (`Outcome::output`), and verifies restored `Termios` (`Outcome::termios`). | Re-executes the `libtest` binary with `--exact --nocapture --test-threads=1`; **at most one `Harness` call per `#[test]` function** (enforced via thread-local `USED`; `harness/mod.rs:174-182`). Runs cleanly under `cargo test` on Linux/macOS. |
| **3. Reference terminal model (pixel + protocol verification)** | `[dev-dependencies]` `tgk-protocol = { ..., features = ["model"] }` (re-exported as `tgk::protocol::model`) | Feed `Outcome::output` from `Harness` into `Model::with_media(geometry, media)` (with an `InMemory` or zlib/PNG `Media` impl like `crates/tgk/tests/common/mod.rs`). Verifies zero Kitty Graphics Protocol violations (`model.violations()`), handles tmux passthrough, Unicode placeholders, and `DEC 2026` sync updates, and calls **`model.rasterize(area)`** to assert exact rendered pixels! | Supports inline/in-memory media out of the box; for `SharedMemory` tests, force `Options::default().transport(Some(Transport::Inline))` or `Profile::over_ssh()` when feeding captured bytes into `Model` (as `crates/tgk/tests/app.rs` does). |

**`tgk-wgpu` in `ubuntu-latest` CI:** Unless `mesa-vulkan-drivers` (Lavapipe) or Mesa EGL (`llvmpipe`) is installed on the runner, `Gpu::new()` returns `GpuError::NoAdapter` (even `tgk-wgpu`'s own unit test early-returns on `NoAdapter`; `tgk-wgpu/src/lib.rs:498-505`). By contrast, a CPU rasterizer over `tgk` (`default-features = false`) runs 100% deterministic pixel-verified `Harness` + `Model` integration tests on stock `ubuntu-latest` with zero GPU packages.
