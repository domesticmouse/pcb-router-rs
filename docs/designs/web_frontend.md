# Web-Technology PCB Workbench Frontend (`web/` + `crates/pcb-wasm`)

## Overview

This specification defines a standalone, 100% client-side, GitHub Pages–deployable web workbench for `pcb-router-rs` backed by a Rust/WASM Dedicated Web Worker. It achieves v1 functional and visual parity with the native desktop viewer ([`crates/pcb-ui/`](../../crates/pcb-ui/)) on repository KiCad fixtures — defaulting to `kick_drum` — while integrating directly with [`pcb-bench`](../../crates/pcb-bench/templates/dashboard.html) via `?fixture=...&mode=...` deep links at `/viewer/`.

All nine architectural decisions from [Map: Web-technology frontend with WASM background router worker](https://github.com/domesticmouse/pcb-router-rs/issues/218) (#219–#227) are synthesized here into a single implementation-ready specification, accompanied by:

- [ADR-0013 (amended)](../adr/0013-workspace-dependency-policy.md) — excluded-crate boundary for `crates/pcb-wasm/`
- [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md) — `web/` stack (Svelte 5 runes-only, TypeScript, Vite 8, plain modern CSS, `pnpm`) and JS dependency/license policy
- [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md) — WebGL2-only v1 renderer behind `BoardRenderer` and worker-side `earcutr` triangulation

Primary background research lives in [`docs/research/web-frontend-wasm-worker.md`](../research/web-frontend-wasm-worker.md). Domain terms follow [`GLOSSARY.md`](../../GLOSSARY.md).

---

## The Problem

`pcb-router-rs` currently publishes static SVG routing reports via `pcb-bench` on GitHub Pages (`.github/workflows/pages.yml`) and provides interactive pan/zoom/timeline exploration only via native desktop binaries (`crates/pcb-ui`, `crates/pcb-ui-egui`) that require a local Rust toolchain and native GPU build. Contributors and reviewers reading benchmark reports cannot click into a fixture to inspect copper layers, scrub routing events, or compare `KiCad Reference`, `GridRouter`, and `ShapeRouter` interactively in the browser.

---

## Goals

1. **Zero-backend static deployment:** Ship a 100% client-side static bundle deployed automatically alongside `pcb-bench` reports at `/viewer/` on GitHub Pages ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)), requiring zero backend servers and zero custom HTTP headers (`COOP`/`COEP` never required).
2. **`pcb-ui` v1 parity on desktop browsers:** Match [`crates/pcb-ui/`](../../crates/pcb-ui/)'s 4-region dark CAD workbench, 6-stage z-order visual fidelity, `pcb_svg::layer_color` palette, `KiCad Reference` / `GridRouter` / `ShapeRouter` modes, live routing progress, and post-run timeline scrubbing across modern desktop Chrome, Firefox, and Safari.
3. **Sub-millisecond interactive rendering on real boards:** Sustain 60 Hz pan, 6-order zoom, layer toggles, and timeline scrubbing even on the largest fixture (`combined_unit`: `33,395` tracks, `1,399` pads, `1,297` vias, `226,990` **Filled Copper Zone** vertices) at `2×` HiDPI with zero main-thread triangulation jank.
4. **Clean workspace & dependency isolation:** Keep root workspace crates `unsafe_code = "forbid"` with zero `wasm-bindgen` / `js-sys` / `web-time` dependencies in root [`Cargo.lock`](../../Cargo.lock), keep the repo root free of Node/JS files, and leave `crates/pcb-ui` and `crates/pcb-ui-egui` untouched.
5. **Deep-linked benchmark integration:** Link directly from `pcb-bench` report headers, fixture rows, and per-engine cards into `./viewer/?fixture=<id>&mode=<mode>`.
6. **Automated CI & browser verification:** Gate every relevant PR with core `wasm32-unknown-unknown` compilation checks, `pcb-wasm` lint/test/license checks, `web/` typecheck/lint/format/license/Vitest checks, and headless Playwright Chromium WebGL2 smoke tests.

---

## Non-Goals (Out of Scope for v1)

- **Local `.kicad_pcb`/`.kicad_pro` file loading:** Drag-and-drop, `<input type="file">`, and File System Access API (`showOpenFilePicker`); v1 routes repository fixtures only.
- **Phase 3 web-native extras beyond `pcb-ui` parity:** On-demand `pcb-drc` violation panel/markers, net hover hit-testing/highlighting/tooltips, timed Play/Pause animated replay, `pcb-svg` export button, side-by-side router diffing, and router config controls.
- **Desktop packaging & native backend abstraction:** Tauri v2 / Electron packaging, native filesystem watching, or a dual native/WASM `RouterBackend`.
- **Embeddable `<pcb-viewer>` custom element:** Inline interactive viewers inside `pcb-bench` report pages.
- **Mobile / touchscreen support:** Responsive phone/tablet layouts, touch gesture UX, and mobile Safari WASM32 heap tuning.
- **Rust-to-DOM or native-UI-to-WASM compilation:** Deploying `crates/pcb-ui` (`gpui_platform_web`), `crates/pcb-ui-egui` (`eframe` WASM), or Leptos/Dioxus.
- **Multithreaded WASM pools:** `wasm-bindgen-rayon`, nightly `-Z build-std`, or mandatory `COOP`/`COEP` / `coi-serviceworker` hacks.
- **Removal of `sample_breakout`:** Tracked separately; the web frontend defaults to `kick_drum`.

---

## Critical User Journeys (CUJs)

### CUJ 1: Interactive Board and Layer Exploration
A user opens `/viewer/`. The workbench fetches `fixtures/manifest.json`, selects `kick_drum` in `KiCad Reference` mode, fetches and parses `kick_drum.kicad_pcb` in the WASM worker, fits the **Board Outline** with `5%` padding, and renders all 6 `pcb-ui` visual stages in WebGL2. The user pans (left/middle-drag), cursor-zooms (scroll wheel / trackpad pinch), presses `F` to refit, and toggles copper layers (`1`–`9` or checkboxes) and overlays (`Outline / Cutouts`, `Pads`, `Vias`, `Keepouts`, `Copper Pours`) at 60 Hz without re-uploading GPU buffers.

### CUJ 2: Live Routing Playback, Hard-Cancel, and Timeline Scrubbing
A user switches to `GridRouter` or `ShapeRouter` (or clicks `Run`). The status badge transitions `Loading` → `Running` with a 4 Hz elapsed timer, active `RoutePhase`, and event count, while the worker streams throttled (`33 ms` / ~30 Hz) frames plus immediate `PhaseStarted` / `PoursUpdated` updates.
- Clicking `Live` mid-run freezes the canvas while the run continues in the background; when `runComplete` arrives, full `<` / `>` / slider scrubbing unlocks without overwriting a paused frame.
- Clicking `Stop` mid-run hard-terminates the worker immediately, freezes the canvas on the last rendered frame (pan/zoom and layer toggles stay interactive), transitions to `Cancelled` (scrubbing disabled), and eagerly respawns a clean unloaded worker so the next `Run` or fixture switch recovers cleanly.

### CUJ 3: Benchmark Deep Links and Fixture Switching
A user clicks an `Open in Viewer` link on a `pcb-bench` fixture card (`./viewer/?fixture=drum_sequencer_riser&mode=shape-pathfinder`). The viewer resolves the alias (`shape-pathfinder` → `shape`), loads `drum_sequencer_riser`, immediately starts `ShapeRouter`, and syncs the URL via `history.replaceState`. Switching fixtures resets `LayerVisibility` to all-on, refits `Camera`, clears any error banner, and preserves the active mode; an invalid `?fixture=bad` falls back to `kick_drum` with a dismissible notice.

---

## Technical Plan (Architecture)

```mermaid
flowchart LR
  subgraph MainThread["Main Thread (web/ — Svelte 5 + TypeScript)"]
    UI["Svelte 5 Chrome\n(.svelte + .svelte.ts runes)"]
    VC["ViewportController\n(Pointer/Wheel/Shortcuts)"]
    WC["WorkerController\n(workerGen/runId/AbortController)"]
    GL["WebGL2BoardRenderer\n(3 Shaders + 4x MSAA FBO)"]
  end

  subgraph Worker["Dedicated Web Worker (router.worker.ts)"]
    JSW["postMessage Bridge\n(Transferable[] zero-copy)"]
    WASM["crates/pcb-wasm (cdylib)\nWasmSession + TimelineStore\n+ earcutr + Binary Encoder"]
  end

  subgraph Static["Static Assets (/viewer/fixtures/)"]
    FIX["manifest.json\n*.kicad_pcb / *.kicad_pro"]
  end

  UI <--> WC
  VC --> GL
  WC -- "fetch()" --> FIX
  WC <== "WorkerRequest / WorkerResponse\n(Float32Array / Uint32Array)" ==> JSW
  JSW <--> WASM
  WC --> GL
```

### 1. Core Workspace WASM Enablement & `crates/pcb-wasm` Boundary

Full dependency policy rationale lives in [ADR-0013](../adr/0013-workspace-dependency-policy.md).

1. **Zero-dep telemetry clock shim (`crates/pcb-core/src/time.rs`):**
   - Add `pcb_core::time::ElapsedTimer` with `pub fn start() -> Self`, `pub fn elapsed(&self) -> Duration`, and `pub fn elapsed_ms(&self) -> f64`, plus `pub fn duration_to_ms(d: Duration) -> f64`.
   - Under `#[cfg(target_arch = "wasm32")]`, `ElapsedTimer` compiles to a zero-sized type returning `Duration::ZERO` (keeping Tier 0–2 crates and root [`Cargo.lock`](../../Cargo.lock) free of `wasm-bindgen`, `js-sys`, and `web-time`).
   - Omit `Default` on `ElapsedTimer` and add a fast native unit test so `cargo-mutants` catches mutations cleanly without a `.cargo/mutants.toml` exclusion.
   - Replace all 21 `std::time::Instant::now()` telemetry sites and deduplicate the 3 `duration_to_ms` helpers across `pcb-router-grid`, `pcb-router-shape`, and `pcb-pour`. Leave `pcb-io::load_kicad_pcb_file` untouched (compiles on `wasm32`; WASM calls `parse_kicad_pcb_str`).
2. **`rayon` feature gating in [`crates/pcb-pour/Cargo.toml`](../../crates/pcb-pour/Cargo.toml):**
   - Add `default = ["parallel"]` and `parallel = ["dep:rayon"]` (`rayon = { workspace = true, optional = true }`).
   - `#[cfg(feature = "parallel")]`-gate `use_caller_rayon_pool`, the 4 `par_iter()` branches in [`crates/pcb-pour/src/filler.rs`](../../crates/pcb-pour/src/filler.rs) and [`crates/pcb-pour/src/connectivity.rs`](../../crates/pcb-pour/src/connectivity.rs), and the Rayon pool unit test in [`crates/pcb-pour/src/lib.rs`](../../crates/pcb-pour/src/lib.rs), adding a `#[cfg(not(feature = "parallel"))]` serial-fallback unit test.
3. **Excluded `crates/pcb-wasm/` crate:**
   - Add `"crates/pcb-wasm"` to root `[workspace] exclude` in [`Cargo.toml`](../../Cargo.toml) alongside `crates/pcb-ui` and `crates/pcb-ui-egui`, with its own `Cargo.toml`, committed `Cargo.lock`, `deny.toml` (matching [`crates/pcb-ui-egui/deny.toml`](../../crates/pcb-ui-egui/deny.toml)), and `crate-type = ["cdylib", "rlib"]`.
   - Enforce `[lints.rust] unsafe_code = "deny"`, the root `[lints.clippy]` table, module-level `#![forbid(unsafe_code)]` on every internal module (`session.rs`, `encode.rs`, `triangulate.rs`, `format.rs`), and a scoped lint override strictly on the thin `#[wasm_bindgen]` FFI boundary module (`lib.rs`) — zero hand-written `unsafe` permitted.
   - **Dependencies:**
     - Workspace path deps: `pcb-core`, `pcb-io`, `pcb-pour` (`default-features = false`), `pcb-router-grid`, `pcb-router-shape`, `pcb-trace`, and `pcb-svg` (for single-source-of-truth `layer_color`).
     - External runtime deps: strictly `wasm-bindgen`, `js-sys`, and `earcutr` (no `web-sys`, `console_error_panic_hook`, `serde`, `serde_json`, or `serde-wasm-bindgen`).
   - **WASM wall-clock & panic hook:**
     - ~15-line `#[cfg]` clock helper calling `WorkerGlobalScope.performance.now()` via `#[wasm_bindgen]` on `wasm32` and `std::time::Instant` on native tests, measuring total and per-phase durations around `route_seeded_observed` and `RouteEvent::PhaseStarted`.
     - ~10-line `std::panic::set_hook` installed once on init that logs to `console.error` and forwards the formatted panic message to a JS hook (`__pcbWasmSetLastPanic`) before `panic = "abort"` traps.
   - **Cargo profiles:** `[profile.dev.package."*"] opt-level = 3` and `[profile.release] opt-level = 3, lto = "thin"`.

### 2. Web Worker Lifecycle, Cancellation, & WASM32 Memory Reclamation

1. **Single-worker invariant & generation fencing:**
   - `WorkerController` synchronously calls `worker.terminate()` on any existing worker *before* constructing `new Worker(...)` (and on `dispose()`), ensuring at most one WASM linear-memory heap ever exists.
   - Each `Worker` instance binds its `onmessage`/`onerror`/`onmessageerror` handlers to a closure-captured monotonic `workerGen`. Every run-scoped command/response carries a monotonic `runId`. Every fixture switch, mode switch, `Run`, or `Stop` aborts any in-flight fixture `fetch()` via `AbortController`.
   - A 1-slot `pendingIntent` coalesces rapid user actions while a fresh worker boots (`init(wasmUrl)` → `ready`), executing only the latest intent once `ready` arrives.
2. **Hard-cancel only (`worker.terminate()`):**
   - v1 uses `worker.terminate()` + eager clean-worker respawn everywhere (no `SharedArrayBuffer` dual codepath; `RouteObserver::is_cancelled()` remains intact in [`crates/pcb-core/src/observe.rs`](../../crates/pcb-core/src/observe.rs)).
   - On `Stop`, the canvas freezes on the **last rendered frame** (whether in `FollowLive` or `Pinned` mode); pan/zoom and layer/overlay toggles remain interactive using main-thread cached buffers. Status transitions immediately to `Cancelled` and timeline scrubbing is disabled (`TimelineStore` lives strictly in WASM).
3. **Hybrid WASM32 linear-memory reclamation:**
   - Never terminate on normal run completion (`TimelineStore` stays live for scrubbing).
   - **Always terminate & respawn** on: (a) switching to a different fixture, (b) `Stop`, and (c) any fatal worker trap/OOM/crash.
   - **Reuse the warm worker** on same-board `Run` or mode switches **unless** the worker's reported `wasmMemoryBytes` (`memory.buffer.byteLength`, emitted on `ready`, `boardLoaded`, and `runComplete`) exceeds **`256 MiB` (`268_435_456` bytes)**, in which case recycle before starting the next run or mode switch.
4. **Lazy per-fixture `fetch()` & post-termination re-hydration:**
   - `WorkerController` retains only the currently committed fixture's `{ fixtureId, pcbText, proText }` strings (replaced only after a new fixture parses cleanly).
   - After `Stop` or fatal crash, eagerly respawn a fresh **clean (unloaded)** worker (`init(wasmUrl)` only, ~2–5 MiB). Re-send `loadBoard(pcbText, proText)` lazily on the next `Run` or switch to `KiCad Reference` whenever `workerLoadedFixtureId !== activeFixtureId`, preserving `Camera` and `LayerVisibility`.
5. **`RunStatus` state machine & 4 Hz elapsed clock:**
   - `RunStatus = Idle | Loading | Running | Finished | Cancelled | Error(message)`.
   - `Loading` (amber `#fbbf24`): fetching fixture, booting WASM, or parsing/re-hydrating `.kicad_pcb`.
   - `Running` (sky `#38bdf8`): displays active `RoutePhase`, event count, and a `0.1 s` elapsed timer ticked at 4 Hz from main-thread `performance.now()`. **No automatic wall-clock timeout.**
   - `Finished` (green `#4ade80`): freezes elapsed display to worker `elapsedMs`; timeline scrubbing unlocked.
   - `Cancelled` (slate `#94a3b8`): freezes canvas, elapsed display, and timeline on `Stop`. Switching to `KiCad Reference` while `Running` terminates the run, enters `Idle`, and displays reference copper.
   - `Error(message)` (red `#f87171`): opens collapsible error banner and freezes elapsed display.
6. **Two-tier error & panic/OOM recovery:**
   - **Non-fatal (`fatal: false`):** Expected `Result::Err` (`parse_kicad_pcb_str`, `RouteError`) returns cleanly without trapping WASM; keep worker alive and transition to `Error(message)`.
   - **Fatal (`fatal: true`, `worker.onerror`, `onmessageerror`, or failed `init`):** `router.worker.ts` catches WASM traps/OOM in `try / catch`, classifies OOM (`RangeError` / allocation abort) vs. `lastPanicMessage`, and emits `{ type: 'error', fatal: true, kind, message }`. `WorkerController` always terminates the poisoned worker, transitions to `Error(message)` (preserving any already-rendered board/frame), and eagerly respawns a clean unloaded worker.

### 3. `WasmSession`, `TimelineStore`, & Binary Worker-to-UI Wire Protocol

1. **Transport & handshake (`web/src/worker/`):**
   - Plain TypeScript discriminated-union `postMessage` (`WorkerRequest` / `WorkerResponse`), zero RPC libraries (no `Comlink`).
   - `router.worker.ts` registers `self.onmessage` synchronously at module evaluation time, runs `await init(wasmUrl)`, and posts `{ type: 'ready', wasmMemoryBytes }`.
2. **`WasmSession` ownership (`crates/pcb-wasm/src/session.rs`):**
   - Holds `board: Option<Board>`, `reference: Option<RoutingSolution>`, `timeline: Option<TimelineStore>`, `origin_nm: (i64, i64)`, `active_run_id: u32`, per-run `pour_mesh_cache` (indexed by `pour_revision`, cleared on new run / board load), and lazy `reference_pours_cache: Option<EncodedPours>`.
   - `loadBoard(pcbText, proText)` parses `(Board, RoutingSolution)` via `pcb_io::parse_kicad_pcb_str` and returns **only** `StaticBoardScene` (skipping reference pour triangulation so lazy re-hydration before `Run` never wastes work).
   - `loadReference(runId)` constructs `TimelineStore::from_static_solution(...)`, lazily triangulates and caches reference pours, and emits `frameData`.
   - `getFrame(runId, frameIndex, knownPourRevision)` omits pour buffers when `snapshot.pour_revision === knownPourRevision`, emits `pours: null` when `pour_revision === 0 && knownPourRevision !== 0`, and emits triangulated `pours` otherwise.
3. **Binary schemas (board-center-relative `f32` mm, `(coord_nm - origin_nm) * 1e-6`):**
   - **Universal `32 B` (`8 × f32`) SDF instance layout:**
     - `CAPSULE (0)`: `[x0, y0, x1, y1, halfWidthMm, 0, 0, 0]` (tracks, **Board Outline**, cutout, and **Keepout** strokes with screen-space `u_min_width_px`).
     - `CIRCLE (1)`: `[cx, cy, radiusMm, 0, 0, 1, 0, 0]` (circular pads, drills, **Through-Vias**).
     - `ROUNDRECT (2)`: `[cx, cy, halfW, halfH, cornerRadiusMm, cosTheta, 2, sinTheta]` (`Rect` `r = 0`, `RoundRect` `r = corner_radius`, `Oval` `r = min(halfW, halfH)`).
   - **`StaticBoardScene`:**
     - Metadata: `boardName`, `originNm: [number, number]` (`f64`), `outlineNm: { minX, minY, maxX, maxY }` (`f64`), `layers: Array<{ id, name, role, color }>` (`color` from `pcb_svg::layer_color`).
     - Indexed `POLY` buffers (`Float32Array` `(x, y)` + `Uint32Array` `gl.UNSIGNED_INT` indices): `substrate`, `cutouts`, flat `keepoutFills`.
     - Instanced `SDF` buffer + contiguous `(offset, count)` ranges: `outlineStrokes`, `cutoutStrokes`, flat `keepoutStrokes`, `smdPadsByLayer`, `thtPads` (`LayerSet::All` THT/NPTH), `multiLayerPads` (per `LayerSet::Some` bucket), `padDrills`.
   - **`DynamicFrameScene`:**
     - `frameIndex`, `pourRevision`, `tracksBuffer: Float32Array` + `trackRanges: Array<{ layerId, offset, count }>`, `viasBuffer: Float32Array` + flat `outerRange` & `drillRange`, and tri-state `pours?: { vertices: Float32Array; indices: Uint32Array; ranges: Array<{ layerId, indexOffset, indexCount }> } | null`.
   - **Zero-copy handoff & thin FFI handles:** `crates/pcb-wasm` returns thin `#[wasm_bindgen]` handle structs (`EncodedStaticBoard`, `EncodedFrame`) with `js_sys::Float32Array` / `js_sys::Uint32Array` getters that copy each slice once out of `WebAssembly.Memory`; `router.worker.ts` immediately `.free()`s each handle and lists every `.buffer` in `postMessage(msg, transferables)`.
4. **Live streaming, `EventMeta`, & `runComplete`:**
   - `start_run(..., on_progress: &js_sys::Function)` throttles `progress` pushes inside `RouteObserver::on_event` to at most once every **`33 ms` (~30 Hz)** — or immediately on `PhaseStarted` / `PoursUpdated` — carrying `{ runId, totalEvents, activePhase, elapsedMs, eventMeta, frame }`.
   - `EventMeta` (`{ index, phase, iteration, kind, label }`) formats `label` directly in `crates/pcb-wasm` (matching [`pcb_ui::state::format_event_label`](../../crates/pcb-ui/src/state.rs)).
   - Because synchronous `pipeline.route_observed(...)` occupies the worker thread, toggling `Live` off mid-run causes `WorkerController` to ignore incoming `frame` payloads (freezing the canvas while still updating `totalEvents`/status). Full historical `getFrame(idx)` scrubbing unlocks when `runComplete` arrives.
   - `runComplete` always bundles the final `DynamicFrameScene` (`pourRevision`-diffed), `totalEvents`, worker `elapsedMs`, `wasmMemoryBytes`, and final `EventMeta`. `WorkerController` swaps the rendered canvas frame **only** when `ScrubMode === FollowLive`.
   - **Error message shape:** `{ type: 'error', runId?: number, fatal: boolean, kind: 'init' | 'parse' | 'route' | 'oom' | 'panic' | 'internal', message: string }`.

### 4. WebGL2 Board Renderer & `BoardRenderer` Interface

Full rationale and empirical benchmark data (`prototype/renderer-bench`, commit `45b60e6`) live in [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md).

- **Imperative 7-method interface (`web/src/renderer/types.ts`):** `setStaticBoard`, `setFrame`, `setVisibility`, `setCamera`, `resize`, `render`, `dispose` — strictly outside Svelte reactive proxies, driven by a `requestAnimationFrame` dirty flag.
- **`Camera` (`web/src/renderer/camera.ts`):** `f64` nanometer orthographic projection (`panXNm`, `panYNm`, `zoomPxPerNm` clamped to `[1e-8, 1e-2] px/nm`, `+Y` up world → `+Y` down screen, `5%` per-side `fitBoard` = `1.10×` span, `visibleWorldAabb()` kept for parity/unit tests). Subtracts `originNm` in `f64` on CPU before uploading `u_pan` / `u_zoom` uniforms.
- **6-stage `pcb-ui` z-order:**
  1. **Board Substrate** (`#0d2219`), interior cutouts (`#0f172a`), **Board Outline** & cutout strokes (`#facc15`, `1.5 px` / `1.3 px`).
  2. **Filled Copper Zones** (bottom-to-top by copper layer, `pcb_svg::layer_color`, alpha `0x40`, per-layer `4×` MSAA FBO premultiplied composite).
  3. **Keepouts** (`#f97316` alpha `0x38` fill, `#fb923c` `1.0 px` stroke).
  4. Round-capped tracks (bottom-to-top by copper layer, `pcb_svg::layer_color`, alpha `0xe6`, `1.0 px` min width, per-layer `4×` MSAA FBO premultiplied composite).
  5. Pads — **Surface-Mount Pads (SMD)** in layer color, **Through-Hole Pads (THT)** / **Non-Plated Through-Holes (NPTH)** in `#d4a017` (alpha `0xeb`), drills in `#0f172a`.
  6. **Through-Vias** (`#e2e8f0` outer ring, `#0f172a` drill).
- **HiDPI, clipping, & context-loss recovery:** Native `window.devicePixelRatio` clamped to `gl.MAX_TEXTURE_SIZE`; `antialias: true`; GPU-side clipping (no per-primitive CPU AABB filtering during pan/zoom). Retain references to active `StaticBoardScene` and `DynamicFrameScene` typed arrays so `webglcontextrestored` rebuilds shaders, FBOs, and VBOs with zero worker round-trips. If WebGL2 cannot initialize, render a centered diagnostic panel in the canvas region.

### 5. Svelte 5 Workbench UX, `ViewportController`, & `pcb-bench` Deep Links

Framework, styling, and JS dependency rationale live in [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md).

1. **4-region full-viewport desktop shell (`height: 100dvh; overflow: hidden`):**
   - **Top Toolbar (`role="toolbar"`):**
     - Left: alphabetical native `<select>` fixture picker (from `fixtures/manifest.json`, defaulting to `kick_drum`), 3-way segmented mode switch (`KiCad Reference` | `GridRouter` | `ShapeRouter`), `Run` / `Stop` button (`Stop` danger button while `Running` or `Loading` a routed run; `Run` disabled in `KiCad Reference`, while initial fixture is `Loading`, or when no board is loaded), and `Fit (F)` outline button.
     - Right: live status badge (`8 px` dot + ` · `-joined summary with `tabular-nums`: `{status} · {phase} · {elapsed:.1}s · {event_count} events` in routed modes).
   - **Collapsible Error Banner:** `#450a0a` background, `#991b1b` border, `#fecaca` text, right-aligned `Dismiss` button; auto-clears on fixture switch, mode switch, or `Run`.
   - **Middle Row (`flex: 1; min-height: 0`):**
     - Left Sidebar (`220 px`): `COPPER LAYERS` (stackup order, `10 px` `layer_color` swatch, `{layer.name} [{idx + 1}]` for `idx < 9`, default all-on) and `OVERLAYS` in exact `pcb-ui` order/labels (`Outline / Cutouts`, `Pads`, `Vias`, `Keepouts`, `Copper Pours`, default all-on).
     - Clipped Canvas (`flex: 1; min-width: 0; overflow: hidden`, backdrop `#0f172a`): `ResizeObserver` calls `renderer.resize(cssWidth, cssHeight, dpr)` preserving camera center/zoom.
   - **Bottom Timeline Bar (`44 px` fixed height, stationary widths):**
     - `KiCad Reference`: `"KiCad Reference (read-only) — switch to GridRouter or ShapeRouter to record a live routing timeline"`.
     - Routed modes: `<`, `>`, `<input type="range">` (`flex: 1; min-width: 120px`), `Live ●` / `Live` (`72 px`), right-aligned monospace counter (`104 px`, `0 / 0` or `{frame + 1} / {total}`), and truncated `EventMeta.label` (`flex: 0 1 320px; min-width: 120px; text-overflow: ellipsis`) with native `title` hover tooltip.
     - Disabled controls in `Loading` (`0 / 0`, `"Loading fixture..."`) and `Cancelled` (frozen `frame / total`, `"Run cancelled — click Run to start a new timeline"`).
2. **Fixture & mode transitions:**
   - Switching fixtures resets `LayerVisibility` to all-on, fits `Camera`, clears error banner, and **keeps the active mode** (immediately running if in `GridRouter` or `ShapeRouter`).
   - Switching to `KiCad Reference` cancels any active run and displays reference copper while preserving `Camera` and `LayerVisibility`.
3. **`ViewportController` & keyboard shortcuts:**
   - Left/middle-drag pans (`pointerdown` + `setPointerCapture`, `grab` / `grabbing`), scroll wheel + trackpad pinch (`wheel` with `ctrlKey`) cursor-anchored zoom (`preventDefault()`, `deltaMode`-normalized), `touch-action: none`, `overscroll-behavior: none`.
   - Global shortcuts: `F` (Fit), `Left`/`Right` (timeline step), `1`–`9` (copper layers `0..=8`), `Escape` (dismiss error banner). Ignored when `metaKey || ctrlKey || altKey`, `event.isComposing`, or focus is in text input / `<select>` / `[contenteditable]`; `Left`/`Right` also ignored when `<input type="range">` has focus.
4. **`/viewer/` deep-link contract & `pcb-bench` links:**
   - Query params: `?fixture=<id>&mode=<reference|grid|shape>`, case-insensitively accepting `pcb-bench` aliases (`kicad-reference` → `reference`, `grid-pathfinder` → `grid`, `shape-pathfinder` → `shape`).
   - Fallbacks: missing `fixture` → `kick_drum` (or first alphabetical fixture if absent); invalid `?fixture=<bad>` → `kick_drum` + dismissible notice in error banner; missing/invalid `mode` → `reference`; failed `manifest.json` load → error banner + disabled `Run` / `<select>` (`"No fixtures"`).
   - Routed deep links auto-run on load; user fixture/mode changes sync via `history.replaceState` omitting default `&mode=reference`.
   - [`crates/pcb-bench/templates/dashboard.html`](../../crates/pcb-bench/templates/dashboard.html) emits same-tab relative `./viewer/` links in: (1) top header (`Interactive Viewer` → `./viewer/`), (2) **KiCad Fixtures** rows (`./viewer/?fixture=<id>`), and (3) per-engine fixture cards (`Open in Viewer` → `./viewer/?fixture=<id>&mode=<mode>`). No viewer links on synthetic scenarios.

### 6. Build Pipeline, CI (`.github/workflows/web.yml`), & GitHub Pages (`.github/workflows/pages.yml`)

1. **WASM + Vite build (`web/scripts/build-wasm.sh` & `web/vite.config.ts`):**
   - Explicit 3-step pipeline: `cargo build --manifest-path crates/pcb-wasm/Cargo.toml --target wasm32-unknown-unknown`, lockfile-pinned `wasm-bindgen --target web --out-dir web/src/wasm-pkg`, and release-only `wasm-opt -O3 --enable-bulk-memory --enable-nontrapping-float-to-int --enable-sign-ext --enable-mutable-globals --enable-reference-types` (no `wasm-pack`).
   - `build-wasm.sh` supports `--dev`, `--release`, and `--no-opt`, failing fast with exact install commands on missing or lockfile-mismatched `wasm-bindgen` / missing `wasm-opt`. `pnpm dev` auto-runs `pnpm wasm:dev` only if `web/src/wasm-pkg/` is absent.
   - Gitignore `web/src/wasm-pkg/`, `/crates/pcb-wasm/target`, `web/node_modules/`, and `web/dist/`.
   - Inline ~40-line dependency-free Vite plugin streams `../fixtures/kicad/{manifest.json,*.kicad_pcb,*.kicad_pro}` in dev (filtering `README.md`, rejecting path traversal) and copies them to `web/dist/fixtures/` on build.
   - `vite.config.ts` sets `base: './'` and `worker: { format: 'es' }`; runtime fetches use `new URL('fixtures/<file>', document.baseURI)` so `web/dist/` works identically at `/pcb-router-rs/viewer/`, `_site/viewer/`, `vite preview`, and `vite dev`.
2. **Shared composite action (`.github/actions/build-web/action.yml`) & `.github/workflows/web.yml`:**
   - Single sequential `ubuntu-latest` job triggered on `push`/`pull_request` to `main` (path-filtered to `web/**`, `crates/pcb-wasm/**`, `fixtures/kicad/**`, the 8 core crates `pcb-wasm` depends on, root `Cargo.toml`/`Cargo.lock`, `.github/actions/build-web/**`, `.github/workflows/web.yml`) and `workflow_dispatch`.
   - Steps: (1) Phase 0 `cargo check --target wasm32-unknown-unknown` across all 8 core crates (`pcb-pour --no-default-features`), (2) `crates/pcb-wasm` `cargo fmt --check`, native & `wasm32` `cargo clippy -- -D warnings`, native `cargo test -- --nocapture`, `cargo deny check licenses`, (3) `.github/actions/build-web/action.yml` (`wasm:release` + `pnpm build:web`), (4) `svelte-check`, `tsc --noEmit`, ESLint 9, Prettier `--check`, `web/scripts/check-licenses.mjs`, Vitest (`pnpm test`), bundle sanity check, (5) Playwright Chromium smoke suite (`pnpm test:e2e`), (6) `$GITHUB_STEP_SUMMARY` raw/gzip `.wasm` + JS size report and `web-dist` artifact (`retention-days: 30`).
3. **[`.github/workflows/pages.yml`](../../.github/workflows/pages.yml) integration:**
   - Keep `build` 100% pure Rust (zero Node/WASM slowdown on PRs).
   - Add parallel `build-web` (`github.event_name != 'pull_request'`) running `.github/actions/build-web/action.yml` and uploading `web-dist`.
   - Add fail-closed `assemble-pages` (`needs: [build, build-web]`, `github.event_name != 'pull_request'`) merging `routing-evidence-site` into `_site/` and `web-dist` into `_site/viewer/` before `deploy`.

### 7. Automated Testing & CI Budget

1. **Unit tests:**
   - `crates/pcb-wasm`: native `cargo test` (`rlib`) covering `WasmSession` transitions, `earcutr` triangulation, `f32` mm binary encoding & draw ranges, `pour_revision` caching, `TimelineStore` queries, and `EventMeta.label` formatting. No `wasm-bindgen-test`.
   - `web/src/**/*.test.ts`: colocated **Vitest** (`node` environment, zero DOM emulator) covering `Camera`, binary buffer decoder, `WorkerController` (`workerGen`/`runId`/`AbortController`/1-slot `pendingIntent`/256 MiB recycle/4 Hz ticker), URL query/alias parsing, and `LayerVisibility` helpers.
2. **Playwright WebGL2 smoke suite (`web/e2e/smoke.spec.ts`):**
   - **Chromium only** with ANGLE/SwiftShader software WebGL2 (`--use-gl=angle --use-angle=swiftshader --enable-unsafe-swiftshader`), serving `web/dist/` strictly at `/viewer/` (404 at `/`) via zero-dep `web/e2e/serve-dist.mjs`.
   - **Zero-backdoor WebGL2 assertions (no golden PNGs, no prod test flags):** assert zero `console.error`, `pageerror`, and `gl.getError()`; inspect pixels via `canvas.screenshot()` + ~30-line Node `zlib` PNG probe; capture `WebGL2RenderingContext` via test-only `page.addInitScript()` wrapper around `HTMLCanvasElement.prototype.getContext`.
   - **6-scenario matrix:** (1) `kick_drum` default boot + color probe, (2) `drum_sequencer_riser` deep-link/alias auto-route + invalid-fixture fallback banner, (3) timeline scrubbing (`<`/`>`/slider), (4) layer checkbox & `1` shortcut toggles, (5) `kick_drum` mid-run `Stop` hard-cancel + recovery on `drum_sequencer_riser`, (6) `WEBGL_lose_context` lose/restore self-healing.
   - **CI caching & budget:** Cache `~/.cache/ms-playwright` keyed on `runner.os` + Playwright version in `web/pnpm-lock.yaml`; `retries: process.env.CI ? 1 : 0`; `trace: 'retain-on-failure'` + screenshot uploaded to `web-e2e-artifacts` (`retention-days: 7`) on failure only. Target ~30–45 s Playwright / ~3–4 min total warm-cache runtime.

---

## Alternatives Considered

- **Core/excluded crate & Rust dependency choices:** See [ADR-0013](../adr/0013-workspace-dependency-policy.md).
- **Web framework, CSS, & JS dependency choices:** See [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md).
- **WebGL2 vs. Canvas 2D / WebGPU & triangulation placement:** See [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md).
- **Cooperative `SharedArrayBuffer` cancellation vs. hard `worker.terminate()`:** Rejected SAB in v1 because GitHub Pages does not allow custom `COOP`/`COEP` headers without service-worker hacks, and maintaining dual cooperative + hard-cancel paths doubles race-condition surface.
- **`Comlink` RPC vs. plain discriminated-union `postMessage`:** Rejected `Comlink` to keep zero non-Svelte runtime dependencies, explicit `Transferable[]` control, and straightforward `33 ms` streaming pushes.
- **`wasm-pack` vs. explicit `cargo` + `wasm-bindgen` + `wasm-opt`:** Rejected `wasm-pack` (deprecated/unmaintained upstream) in favor of lockfile-pinned `wasm-bindgen-cli` and explicit `wasm-opt -O3` feature flags.
- **Committed visual-regression golden PNGs vs. pixel-probe smoke tests:** Rejected golden PNGs to avoid SwiftShader driver churn across Chromium updates while still verifying real WebGL2 rendering, color presence, and pixel changes.

---

## Risks & Mitigations

| Risk | Mitigation |
| --- | --- |
| **WASM32 linear memory growth across repeated runs on large boards** | Hybrid reclamation: always terminate/respawn on fixture switch, `Stop`, or fatal error, and recycle warm workers whenever `wasmMemoryBytes > 256 MiB`. |
| **Stale `postMessage` frames flashing after `Stop` or rapid fixture switches** | Synchronous single-worker termination + closure-captured `workerGen` + monotonic `runId` + `AbortController` + 1-slot `pendingIntent`. |
| **`wasm-bindgen` crate vs. CLI version drift** | `web/scripts/build-wasm.sh` and CI derive the exact `wasm-bindgen-cli` version directly from `crates/pcb-wasm/Cargo.lock` and fail fast on mismatch. |
| **Broken web build publishing a partial GitHub Pages site** | `assemble-pages` in `.github/workflows/pages.yml` depends on both `build` and `build-web` (fail-closed) before `deploy`. |
| **SwiftShader WebGL2 flakiness or slow CI runs** | Lockfile-keyed `~/.cache/ms-playwright`, `retries: 1` in CI, `drum_sequencer_riser` for fast complete runs, and failure-only trace/screenshot artifacts. |
| **WebGL2 context loss on GPU sleep / tab switch** | `WebGL2BoardRenderer` retains active `StaticBoardScene` / `DynamicFrameScene` typed arrays and rebuilds shaders/FBOs/VBOs on `webglcontextrestored` (verified in E2E scenario 6). |

---

## Non-Functional Requirements

- **Interactive frame time:** `< 16.67 ms` (60 Hz; empirical WebGL2 `< 0.3 ms`) for pan, 6-order zoom, layer toggle, and timeline scrub on `combined_unit` at `2×` HiDPI.
- **Zero main-thread triangulation stall:** `0 ms` JS triangulation (`earcutr` runs exclusively inside the Web Worker).
- **CI runtime budget:** Warm-cache `.github/workflows/web.yml` completes in `~3–4 min` (`~30–45 s` Playwright smoke suite); `.github/workflows/pages.yml` PR builds remain 100% pure Rust with zero added latency.
- **License & `unsafe` hygiene:** Zero `unsafe` in root workspace crates; zero hand-written `unsafe` in `crates/pcb-wasm`; permissive `Apache-2.0`-compatible SPDX allowlist enforced automatically on both Rust (`cargo-deny`) and JS (`check-licenses.mjs`).

---

## Detailed Implementation Plan (Tracer-Bullet Slices)

Each slice is vertically testable and leaves CI green, ready to be turned into implementation tickets via `/to-tickets`.

### Slice 0 — Core Workspace WASM Enablement & `pcb-wasm` Skeleton (Phase 0 Gate)
- **Scope:**
  - Add `crates/pcb-core/src/time.rs` (`ElapsedTimer` + `duration_to_ms` + native unit test) and migrate all 21 `Instant::now()` sites + 3 `duration_to_ms` helpers across `pcb-router-grid`, `pcb-router-shape`, and `pcb-pour`.
  - Gate `rayon` behind `default = ["parallel"]` / `parallel = ["dep:rayon"]` in `crates/pcb-pour` with serial-fallback unit test.
  - Add excluded `crates/pcb-wasm/` skeleton (`Cargo.toml`, `Cargo.lock`, `deny.toml`, `src/lib.rs` with panic hook & `performance.now()` clock) and add `"crates/pcb-wasm"` to root `Cargo.toml` `exclude` + `.gitignore` entries.
  - Add initial `.github/workflows/web.yml` running Phase 0 `cargo check --target wasm32-unknown-unknown` across all 8 core crates (`pcb-pour --no-default-features`) plus `pcb-wasm` `fmt`, native/WASM `clippy`, native `cargo test`, and `cargo deny check licenses`.
- **Acceptance Gate:** Root workspace `cargo test` + `cargo clippy --all-targets -- -D warnings` pass unchanged; `web.yml` Phase 0 WASM & `pcb-wasm` gates pass on `ubuntu-latest`.

### Slice 1 — Tracer Bullet: Static `kick_drum` Board in WebGL2
- **Scope:**
  - Implement `WasmSession::load_board`, `load_reference`, `earcutr` triangulation (`triangulate.rs`), binary `StaticBoardScene`/`DynamicFrameScene` encoding (`encode.rs`), thin `#[wasm_bindgen]` handle structs, and comprehensive native `cargo test` suite in `crates/pcb-wasm`.
  - Scaffold `web/` (`package.json`, `pnpm-lock.yaml`, `tsconfig.json`, `svelte.config.js`, `vite.config.ts` with inline fixture plugin + `base: './'` + `worker: { format: 'es' }`, ESLint 9, Prettier, `web/scripts/build-wasm.sh`, `web/scripts/check-licenses.mjs`) and `.github/actions/build-web/action.yml`.
  - Implement `router.worker.ts` + `WorkerController` (`ready` handshake, `loadBoard`/`loadReference`, `Transferable[]`), `Camera`, 3-shader `WebGL2BoardRenderer` (`POLY` / `SDF` / `BLIT` + `4×` MSAA FBO + `webglcontextlost`/`restored`), `ViewportController` (pan/zoom/Fit), minimal Svelte 5 app rendering `kick_drum` in `KiCad Reference`, and Vitest unit tests (`Camera`, binary decoder, controller).
  - Extend `.github/workflows/web.yml` with `.github/actions/build-web/action.yml`, `svelte-check`, `tsc --noEmit`, ESLint, Prettier, `check-licenses.mjs`, `pnpm test`, bundle-size summary, and `web-dist` artifact.
- **Acceptance Gate:** `kick_drum` renders at 60 Hz in WebGL2 with full 6-stage `pcb-ui` fidelity in `vite dev` and `vite preview`; all Rust + TS checks and Vitest tests pass in `web.yml`.

### Slice 2 — Live Routing, Hard-Cancel, Memory Reclamation, & Full Workbench UX
- **Scope:**
  - Implement `WasmSession::start_run` (with `33 ms` throttled `on_progress` + immediate `PhaseStarted`/`PoursUpdated`), `get_frame` (`pour_revision` cache + tri-state pours), and WASM `EventMeta.label` formatting (`format.rs`) + native tests.
  - Complete `WorkerController` lifecycle: hard-cancel `worker.terminate()` + eager clean-worker respawn, lazy `loadBoard` re-hydration, `256 MiB` warm-worker recycle, `workerGen`/`runId`/`AbortController`/1-slot `pendingIntent`, two-tier error/OOM/panic recovery, and 4 Hz elapsed ticker + Vitest race/lifecycle tests.
  - Complete the 4-region dark CAD Svelte 5 workbench: top toolbar (alphabetical `<select>`, 3-way mode switch, `Run`/`Stop`, `Fit (F)`, status badge), collapsible auto-clearing error banner, `220 px` layer/overlay sidebar (`1`–`9`), `44 px` stationary timeline bar (`<`/`>`, slider, `Live ●`, frame counter, `EventMeta.label` with `title`, `Loading`/`Cancelled` states), and modifier/focus-guarded keyboard shortcuts.
- **Acceptance Gate:** Live `GridRouter` and `ShapeRouter` runs stream smoothly, `Stop` hard-cancels instantaneously and recovers cleanly, timeline scrubbing works post-run, and all `pcb-ui` v1 parity controls work with zero console errors.

### Slice 3 — `/viewer/` Deep Links, `pcb-bench` Links, & GitHub Pages Deployment
- **Scope:**
  - Implement URL query parsing (`?fixture=<id>&mode=<reference|grid|shape>` + `pcb-bench` slug aliases, invalid-fixture fallback + dismissible notice, auto-run on routed modes, `history.replaceState` sync) + Vitest unit tests.
  - Update [`crates/pcb-bench/templates/dashboard.html`](../../crates/pcb-bench/templates/dashboard.html) with same-tab relative `./viewer/` links in the top header, KiCad Fixtures rows, and per-engine fixture cards.
  - Update [`.github/workflows/pages.yml`](../../.github/workflows/pages.yml) with `main`/`workflow_dispatch`-only parallel `build-web` and fail-closed `assemble-pages` merging `web-dist` into `_site/viewer/` before `deploy`.
- **Acceptance Gate:** `pcb-bench` report links open `/viewer/` with the exact fixture and mode; `pages.yml` keeps PR `build` 100% pure Rust and publishes `/viewer/` alongside benchmark reports on `main`.

### Slice 4 — Playwright WebGL2 Smoke Suite & Full CI Integration
- **Scope:**
  - Add `web/playwright.config.ts`, `web/e2e/serve-dist.mjs` (strict `/viewer/` mount, 404 at `/`), zero-dep Node `zlib` PNG pixel-probe helper, and 6-scenario `web/e2e/smoke.spec.ts` (default `kick_drum` boot, `drum_sequencer_riser` deep-link/alias/route + invalid-fixture fallback, timeline scrubbing, layer/shortcut toggles, `kick_drum` hard-cancel `Stop` + recovery, `WEBGL_lose_context` self-healing).
  - Wire Playwright Chromium caching (`~/.cache/ms-playwright`), `pnpm test:e2e`, `retries: 1`, and failure-only `web-e2e-artifacts` upload into `.github/workflows/web.yml`.
- **Acceptance Gate:** All 6 Playwright WebGL2 smoke scenarios pass in CI on `ubuntu-latest` within the ~30–45 s Playwright / ~3–4 min total warm-cache budget.

### Target Files to Create / Modify

- **Core workspace:** `Cargo.toml`, `.gitignore`, `crates/pcb-core/src/{lib.rs,time.rs}`, `crates/pcb-pour/{Cargo.toml,src/{lib.rs,filler.rs,connectivity.rs}}`, `crates/pcb-router-grid/src/*.rs`, `crates/pcb-router-shape/src/*.rs`, `crates/pcb-bench/templates/dashboard.html`.
- **Excluded WASM crate:** `crates/pcb-wasm/{Cargo.toml,Cargo.lock,deny.toml,src/{lib.rs,session.rs,encode.rs,triangulate.rs,format.rs}}`.
- **Web frontend:** `web/{package.json,pnpm-lock.yaml,tsconfig.json,svelte.config.js,vite.config.ts,eslint.config.js,.prettierrc,playwright.config.ts,index.html}`, `web/scripts/{build-wasm.sh,check-licenses.mjs}`, `web/src/{main.ts,App.svelte,styles/tokens.css,state/*.svelte.ts,worker/*,renderer/*,url/*,components/*.svelte}`, `web/e2e/{serve-dist.mjs,png-probe.mjs,smoke.spec.ts}`.
- **CI / Pages:** `.github/actions/build-web/action.yml`, `.github/workflows/web.yml`, `.github/workflows/pages.yml`.

---

## Future Improvements (Post-v1)

- On-demand `pcb-drc` panel with clickable violation markers and camera jump-to-violation.
- Net hover hit-testing, highlighting, and status/tooltip inspector.
- Timed Play/Pause animated timeline replay and `pcb-svg` export button.
- Local `.kicad_pcb`/`.kicad_pro` drag-and-drop / File System Access API loading.
- Optional progressive-enhancement `SharedArrayBuffer` cooperative cancellation if hosting ever adds `COOP`/`COEP` headers.
