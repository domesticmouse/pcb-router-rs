# Web-Technology PCB Workbench Frontend (`web/` + `crates/pcb-wasm`)

## Overview

This specification defines a standalone, client-side, GitHub Pages–deployable web workbench for `pcb-router-rs` backed by a Rust/WASM Dedicated Web Worker. It targets v1 functional and visual parity with the native desktop viewer ([`crates/pcb-ui/`](../../crates/pcb-ui/)) on repository KiCad fixtures — defaulting to `kick_drum` — while integrating directly with [`pcb-bench`](../../crates/pcb-bench/templates/dashboard.html) via `?fixture=...&mode=...` deep links at `/viewer/`.

All nine architectural decisions from [Map: Web-technology frontend with WASM background router worker](https://github.com/domesticmouse/pcb-router-rs/issues/218) (#219–#227) are synthesized here into a single specification, accompanied by:

- [ADR-0013 (amended)](../adr/0013-workspace-dependency-policy.md) — excluded-crate boundary for `crates/pcb-wasm/`
- [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md) — `web/` stack (Svelte 5 runes-only, TypeScript, Vite 8, plain modern CSS, `pnpm`) and JS dependency/license policy
- [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md) — WebGL2-only v1 renderer behind `BoardRenderer` and worker-side `earcutr` triangulation

Primary background research lives in [`docs/research/web-frontend-wasm-worker.md`](../research/web-frontend-wasm-worker.md). Domain terms follow [`GLOSSARY.md`](../../GLOSSARY.md).

---

## The Problem

`pcb-router-rs` currently publishes static SVG routing reports via `pcb-bench` on GitHub Pages ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)) and provides interactive pan/zoom/timeline exploration only via native desktop binaries ([`crates/pcb-ui/`](../../crates/pcb-ui/), [`crates/pcb-ui-egui/`](../../crates/pcb-ui-egui/)) that require a local Rust toolchain and native GPU build. Contributors and reviewers reading benchmark reports cannot click into a fixture to inspect copper layers, scrub routing events, or compare `KiCad Reference`, `GridRouter`, and `ShapeRouter` interactively in the browser.

---

## Goals

1. **Zero-backend static deployment:** Ship a client-side static bundle deployed automatically alongside `pcb-bench` reports at `/viewer/` on GitHub Pages ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)), requiring no custom HTTP headers (`COOP`/`COEP` not required).
2. **`pcb-ui` v1 parity on desktop browsers:** Match [`crates/pcb-ui/`](../../crates/pcb-ui/)'s 4-region dark CAD workbench, 6-stage z-order visual fidelity, `pcb_core::layer_color` palette, `KiCad Reference` / `GridRouter` / `ShapeRouter` modes, live routing progress, and post-run timeline scrubbing across modern desktop Chrome, Firefox, and Safari.
3. **60 Hz (`< 16.67 ms`) interactive rendering on repository fixtures:** Sustain 60 Hz pan, 6-order zoom, layer toggles, and timeline scrubbing even on the largest fixture (`combined_unit`: `33,395` tracks, `1,399` pads, `1,297` vias, `226,990` **Filled Copper Zone** vertices) at `2×` HiDPI with zero main-thread triangulation stall.
4. **Workspace & dependency isolation:** Keep root workspace crates `unsafe_code = "forbid"` with zero `wasm-bindgen` / `js-sys` / `web-time` dependencies in root [`Cargo.lock`](../../Cargo.lock), keep the repo root free of Node/JS files, and leave `crates/pcb-ui` and `crates/pcb-ui-egui` untouched.
5. **Deep-linked benchmark integration:** Link directly from `pcb-bench` report headers, fixture rows, and per-engine cards into `./viewer/?fixture=<id>&mode=<mode>`.
6. **Automated CI & browser verification:** Gate every relevant PR with core `wasm32-unknown-unknown` compilation checks, `pcb-wasm` lint/test/license checks, `web/` typecheck/lint/format/license/Vitest checks, and headless Playwright Chromium WebGL2 smoke tests.

---

## Non-Goals (Out of Scope for v1)

- **Local `.kicad_pcb`/`.kicad_pro` file loading:** Drag-and-drop, `<input type="file">`, and File System Access API (`showOpenFilePicker`); v1 routes repository fixtures only.
- **Post-v1 web-native extras beyond `pcb-ui` parity:** On-demand `pcb-drc` violation panel/markers, net hover hit-testing/highlighting/tooltips, timed Play/Pause animated replay, `pcb-svg` export button, side-by-side router diffing, and router config controls.
- **Desktop packaging & native backend abstraction:** Tauri v2 / Electron packaging, native filesystem watching, or a dual native/WASM `RouterBackend`.
- **Embeddable `<pcb-viewer>` custom element:** Inline interactive viewers inside `pcb-bench` report pages.
- **Mobile / touchscreen support:** Responsive phone/tablet layouts, touch gesture UX, and mobile Safari WASM32 heap tuning.
- **Rust-to-DOM or native-UI-to-WASM compilation:** Deploying `crates/pcb-ui` (`gpui_platform_web`), `crates/pcb-ui-egui` (`eframe` WASM), or Leptos/Dioxus.
- **Multithreaded WASM pools:** `wasm-bindgen-rayon`, nightly `-Z build-std`, or mandatory `COOP`/`COEP` / `coi-serviceworker` shims.
- **Removal of `sample_breakout`:** Removal of the legacy `sample_breakout` fixture is tracked separately; the web frontend defaults to `kick_drum`.

---

## Critical User Journeys (CUJs)

### CUJ 1: Interactive Board and Layer Exploration
A user opens `/viewer/`. The workbench fetches `fixtures/index.json`, selects `kick_drum` in `KiCad Reference` mode, fetches and parses `kick_drum.kicad_pcb` (and `kick_drum.kicad_pro` if present) in the WASM worker, fits the **Board Outline** with `5%` padding, and renders all 6 `pcb-ui` visual stages in WebGL2. The user pans (left/middle-drag), cursor-zooms (scroll wheel / trackpad pinch), presses `F` to refit, and toggles copper layers (`1`–`9` or checkboxes) and overlays (`Outline / Cutouts`, `Pads`, `Vias`, `Keepouts`, `Copper Pours`) at 60 Hz without re-uploading GPU buffers.

### CUJ 2: Live Routing Playback, Hard-Cancel, and Timeline Scrubbing
A user switches to `GridRouter` or `ShapeRouter` (or clicks `Run`). The status badge transitions `Loading` → `Running` with a 4 Hz elapsed timer, active `RoutePhase`, and event count, while the worker streams throttled (`33 ms` / ~30 Hz) frames plus immediate `PhaseStarted` / `PoursUpdated` updates.

- Clicking `Live` mid-run switches `ScrubMode` from `FollowLive` to `Pinned`, freezing the canvas while the run continues in the background; when `runComplete` arrives, full `<` / `>` / slider scrubbing unlocks without overwriting a pinned frame.
- Clicking `Stop` mid-run hard-terminates the worker immediately, freezes the canvas on the last rendered frame (pan/zoom and layer toggles stay interactive), transitions to `Cancelled` (scrubbing disabled), and eagerly respawns an unloaded worker so the next `Run` or fixture switch re-hydrates the board and starts without stale frames.

### CUJ 3: Benchmark Deep Links and Fixture Switching
A user clicks an `Open in Viewer` link on a `pcb-bench` fixture card (`./viewer/?fixture=drum_sequencer_riser&mode=shape-pathfinder`). The viewer validates the fixture ID against `fixtures/index.json`, resolves the alias (`shape-pathfinder` → `shape`), loads `drum_sequencer_riser`, immediately starts `ShapeRouter`, and syncs the URL via `history.replaceState`. Switching fixtures resets `LayerVisibility` to all-on, refits `Camera`, clears any error banner, and preserves the active mode; an invalid `?fixture=bad` falls back to `kick_drum` with a dismissible notice.

---

## Technical Plan (Architecture)

```mermaid
flowchart LR
  subgraph MainThread["Main Thread (web/ — Svelte 5 + TypeScript)"]
    UI["Svelte 5 Chrome\n(.svelte + .svelte.ts runes)"]
    VC["ViewportController\n(Pointer/Wheel/Shortcuts)"]
    WC["WorkerController\n(workerGen/runId/AbortController)"]
    GL["WebGL2BoardRenderer\n(POLY/SDF/BLIT + 4x MSAA FBO)"]
  end

  subgraph Worker["Dedicated Web Worker (router.worker.ts)"]
    JSW["postMessage Bridge\n(Transferable[] zero-copy)"]
    WASM["crates/pcb-wasm (cdylib)\nWasmSession + pcb_trace::TimelineStore\n+ earcutr + Binary Encoder"]
  end

  subgraph Static["Static Assets (/viewer/fixtures/)"]
    FIX["index.json\n*.kicad_pcb / *.kicad_pro"]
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

1. **Zero-dep injectable telemetry clock ([`crates/pcb-core/src/time.rs`](../../crates/pcb-core/src/time.rs)):**
   - Add `pcb_core::time::ElapsedTimer` with `pub fn start() -> Self`, `pub fn elapsed(&self) -> Duration`, and `pub fn elapsed_ms(&self) -> f64`, plus `pub fn duration_to_ms(d: Duration) -> f64`.
   - On native targets, `ElapsedTimer` wraps `std::time::Instant`. Under `#[cfg(target_arch = "wasm32")]`, store an injectable clock callback in `std::sync::OnceLock<fn() -> f64>` with `pub fn register_wasm_clock(f: fn() -> f64)` (falling back to `Duration::ZERO` if unregistered). This keeps core workspace crates (`pcb-core` through router/pour crates) and root [`Cargo.lock`](../../Cargo.lock) free of `wasm-bindgen`, `js-sys`, `web-time`, and `unsafe`, while letting all 21 internal timers and `pcb-wasm` share one accurate `performance.now()` wall clock.
   - Replace all 21 `std::time::Instant::now()` telemetry sites and deduplicate the 3 `duration_to_ms` helpers across `pcb-router-grid`, `pcb-router-shape`, and `pcb-pour`. Leave `pcb-io::load_kicad_pcb_file` untouched (compiles on `wasm32`; WASM calls `parse_kicad_pcb_str`).
2. **`rayon` feature gating in [`crates/pcb-pour/Cargo.toml`](../../crates/pcb-pour/Cargo.toml):**
   - Add `default = ["parallel"]` and `parallel = ["dep:rayon"]` (`rayon = { workspace = true, optional = true }`), and `#[cfg(feature = "parallel")]`-gate Rayon parallelism across [`crates/pcb-pour/src/lib.rs`](../../crates/pcb-pour/src/lib.rs) (`par_map`, `par_filter_map`, `par_try_map`) so `--no-default-features` compiles and runs serially with zero warnings.
3. **Shared `layer_color` in `pcb-core` and `EventMeta` formatting in `pcb-trace`:**
   - Move `layer_color` and `stackup_layer_color` from [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs) into [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs) (re-exported by [`crates/pcb-core/src/lib.rs`](../../crates/pcb-core/src/lib.rs) and [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs) for backwards compatibility), so `crates/pcb-wasm` does not pull `pcb-svg` or transitive `pcb-drc`.
   - Add `format_phase` and `EventMeta::format_label(&self, board: Option<&Board>)` to [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs) (matching [`pcb_ui::state::format_event_label`](../../crates/pcb-ui/src/state.rs)) as a single source of truth, eliminating a third copy in `crates/pcb-wasm` while leaving `crates/pcb-ui` and `crates/pcb-ui-egui` untouched in v1.
4. **Excluded `crates/pcb-wasm/` crate:**
   - Add `"crates/pcb-wasm"` to root `[workspace] exclude` in [`Cargo.toml`](../../Cargo.toml) alongside `crates/pcb-ui` and `crates/pcb-ui-egui`, with its own [`crates/pcb-wasm/Cargo.toml`](../../crates/pcb-wasm/Cargo.toml), committed [`crates/pcb-wasm/Cargo.lock`](../../crates/pcb-wasm/Cargo.lock), [`crates/pcb-wasm/deny.toml`](../../crates/pcb-wasm/deny.toml) (matching [`crates/pcb-ui-egui/deny.toml`](../../crates/pcb-ui-egui/deny.toml)), and `crate-type = ["cdylib", "rlib"]`.
   - Enforce `[lints.rust] unsafe_code = "deny"` in [`crates/pcb-wasm/Cargo.toml`](../../crates/pcb-wasm/Cargo.toml), the root `[lints.clippy]` table, and module-level `#![forbid(unsafe_code)]` on every internal module ([`session.rs`](../../crates/pcb-wasm/src/session.rs), [`encode.rs`](../../crates/pcb-wasm/src/encode.rs), [`runtime.rs`](../../crates/pcb-wasm/src/runtime.rs), [`triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs)); [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs) uses the crate-level `unsafe_code = "deny"` directly without any `#[allow(unsafe_code)]` or `#[expect(unsafe_code)]` attribute — zero hand-written `unsafe` permitted.
   - **Dependencies:**
     - 6 core workspace path deps: `pcb-core`, `pcb-io`, `pcb-pour` (`default-features = false`), `pcb-router-grid`, `pcb-router-shape`, and `pcb-trace`.
     - External runtime deps: strictly `wasm-bindgen`, `js-sys`, and `earcutr` (no `web-sys`, `console_error_panic_hook`, `serde`, `serde_json`, or `serde-wasm-bindgen`).
   - **WASM wall-clock & panic hook:**
     - On `wasm32` init, register `WorkerGlobalScope.performance.now()` with `pcb_core::time::register_wasm_clock` (so `PourPipeline::route_observed` and `WasmSession` share one clock) and install a `std::panic::set_hook` (gated behind `#[cfg(target_arch = "wasm32")]` so native `cargo test` links without WASM externs) that formats via [`crates/pcb-wasm/src/runtime.rs`](../../crates/pcb-wasm/src/runtime.rs) (`format_panic_hook_info`, `format_panic_message`, `LAST_PANIC_GLOBAL_KEY = "__pcbLastPanicMessage"`), logs to `console.error`, and records the formatted panic message in worker JS state before `panic = "abort"` traps.
   - **Cargo profiles:** `[profile.dev.package."*"] opt-level = 3` and `[profile.release] opt-level = 3, lto = "thin"`.

### 2. Web Worker Lifecycle, Cancellation, & WASM32 Memory Reclamation

1. **Single-worker invariant & generation fencing:**
   - `WorkerController` synchronously calls `worker.terminate()` on any existing worker *before* constructing `new Worker(...)` (and on `dispose()`), ensuring at most one WASM linear-memory heap ever exists.
   - Each `Worker` instance binds its `onmessage`/`onerror`/`onmessageerror` handlers to a closure-captured monotonic `workerGen`. Every run-scoped command/response carries a monotonic `runId`. Every fixture switch, mode switch, `Run`, or `Stop` aborts any in-flight fixture `fetch()` via `AbortController`.
   - A 1-slot `pendingIntent` coalesces rapid user actions while a fresh worker boots (`init(wasmUrl)` → `ready`), executing only the latest intent once `ready` arrives.
2. **Hard-cancel only (`worker.terminate()`):**
   - v1 uses `worker.terminate()` + eager unloaded-worker respawn everywhere (no `SharedArrayBuffer` dual codepath; `RouteObserver::is_cancelled()` remains intact in [`crates/pcb-core/src/observe.rs`](../../crates/pcb-core/src/observe.rs)).
   - On `Stop`, the canvas freezes on the **last rendered frame** (whether in `FollowLive` or `Pinned` `ScrubMode`); pan/zoom and layer/overlay toggles remain interactive using main-thread cached buffers. Status transitions immediately to `Cancelled` and timeline scrubbing is disabled (`pcb_trace::TimelineStore` lives strictly inside WASM).
3. **Deterministic WASM32 linear-memory reclamation:**
   - Never terminate on normal run completion (`TimelineStore` stays live for post-run scrubbing).
   - **Always terminate & respawn** on: (a) switching to a different fixture, (b) `Stop`, (c) any fatal worker trap/OOM/crash, and (d) starting a new routed `Run` if a previous routed run has executed on the current worker (ensuring every routed run starts with a fresh WASM32 heap while keeping `KiCad Reference` and initial first-run warm).
4. **Lazy per-fixture `fetch()` & post-termination re-hydration:**
   - `WorkerController` retains only the currently committed fixture's `{ fixtureId, pcbText, proText }` strings (`proText: string | null`, replaced only after a new fixture parses without error).
   - After `Stop` or fatal crash, eagerly respawn a fresh unloaded worker (`init(wasmUrl)` only). Re-send `loadBoard(pcbText, proText)` lazily on the next `Run` or switch to `KiCad Reference` whenever `workerLoadedFixtureId !== activeFixtureId`, preserving `Camera` and `LayerVisibility`.
5. **`RunStatus` state machine & 4 Hz elapsed clock:**
   - Plain string union `export type RunStatus = 'Idle' | 'Loading' | 'Running' | 'Finished' | 'Cancelled' | 'Error'` in [`web/src/worker/protocol.ts`](../../web/src/worker/protocol.ts), with error text stored separately on `WorkbenchState.errorMessage: string | null` in [`web/src/state/workbench.svelte.ts`](../../web/src/state/workbench.svelte.ts).
   - `Loading` (amber `#fbbf24`): fetching fixture, booting WASM, or parsing/re-hydrating `.kicad_pcb`.
   - `Running` (sky `#38bdf8`): displays active `RoutePhase`, event count, and a `0.1 s` elapsed timer ticked at 4 Hz from main-thread `performance.now()`. **No automatic wall-clock timeout.**
   - `Finished` (green `#4ade80`): freezes elapsed display to worker `elapsedMs`; timeline scrubbing unlocked.
   - `Cancelled` (slate `#94a3b8`): freezes canvas, elapsed display, and timeline on `Stop`. Switching to `KiCad Reference` while `Running` terminates the run, enters `Idle`, and displays reference copper.
   - `Error` (red `#f87171`): sets `WorkbenchState.errorMessage` to open the collapsible error banner and freezes elapsed display.
6. **Two-tier error & panic/OOM recovery ([`web/src/worker/classify.ts`](../../web/src/worker/classify.ts)):**
   - **Non-fatal (`fatal: false`):** Expected `Result::Err` (`parse_kicad_pcb_str`, `RouteError`) returns without trapping WASM; keep worker alive and transition to `Error` (recording the error text on `errorMessage`).
   - **Fatal (`fatal: true`, `worker.onerror`, `onmessageerror`, or failed `init`):** [`router.worker.ts`](../../web/src/worker/router.worker.ts) catches WASM traps/OOM in `try / catch` and delegates to `classifyWorkerError` in [`web/src/worker/classify.ts`](../../web/src/worker/classify.ts). On `wasm32` with `panic = "abort"`, Rust allocator OOM (`handle_alloc_error`) executes `unreachable` without invoking `std::panic::set_hook`, throwing `WebAssembly.RuntimeError` with empty `lastPanicMessage`. Therefore classify both JS `RangeError` and `WebAssembly.RuntimeError` with empty `lastPanicMessage` as `kind: 'oom'` (probable OOM / WASM allocation abort), and `WebAssembly.RuntimeError` with non-empty `lastPanicMessage` as `kind: 'panic'`. [`WorkerController`](../../web/src/worker/controller.ts) always terminates the poisoned worker, transitions to `Error` with the classified message (preserving any already-rendered board/frame), and eagerly respawns an unloaded worker.

### 3. `WasmSession`, `TimelineStore`, & Binary Worker-to-UI Wire Protocol

1. **Transport & handshake ([`web/src/worker/protocol.ts`](../../web/src/worker/protocol.ts), [`web/src/worker/router.worker.ts`](../../web/src/worker/router.worker.ts), [`web/src/worker/controller.ts`](../../web/src/worker/controller.ts)):**
   - Plain TypeScript discriminated-union `postMessage` (`WorkerRequest` / `WorkerResponse`), zero RPC libraries (no `Comlink`).
   - `router.worker.ts` registers `self.onmessage` synchronously at module evaluation time, runs `await init(wasmUrl)`, and posts `{ type: 'ready' }`.
   - Exact worker message unions:
     - `WorkerRequest`:
       - `{ type: 'init'; wasmUrl: string }`
       - `{ type: 'loadBoard'; requestId: number; pcbText: string; proText: string | null }`
       - `{ type: 'loadReference'; runId: number }`
       - `{ type: 'startRun'; runId: number; mode: 'grid' | 'shape' }`
       - `{ type: 'getFrame'; runId: number; frameIndex: number; knownPourRevision?: number }`
     - `WorkerResponse`:
       - `{ type: 'ready' }`
       - `{ type: 'boardLoaded'; requestId: number; scene: StaticBoardScene }`
       - `{ type: 'progress'; runId: number; totalEvents: number; activePhase: string; elapsedMs: number; eventMeta: EventMeta; frame: DynamicFrameScene }`
       - `{ type: 'runComplete'; runId: number; totalEvents: number; elapsedMs: number; eventMeta: EventMeta; frame: DynamicFrameScene }`
       - `{ type: 'frameData'; runId: number; eventMeta: EventMeta; frame: DynamicFrameScene }`
       - `{ type: 'error'; requestId?: number; runId?: number; fatal: boolean; kind: 'init' | 'parse' | 'route' | 'oom' | 'panic' | 'internal'; message: string }`
2. **`WasmSession` ownership ([`crates/pcb-wasm/src/session.rs`](../../crates/pcb-wasm/src/session.rs), [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs)):**
   - Holds `board: Option<Board>`, `reference: Option<RoutingSolution>`, `timeline: Option<pcb_trace::TimelineStore>`, `origin_nm: (i64, i64)`, and `active_run_id: u32`. No pour mesh caches are retained in `WasmSession` (avoiding mid-run memory multiplication and pinned reference meshes).
   - `#[wasm_bindgen]` methods on `WasmSession`:
     - `new() -> WasmSession`
     - `load_board(&mut self, pcb_text: &str, pro_text: Option<String>) -> Result<EncodedStaticBoard, JsValue>` — calls `pcb_io::parse_kicad_pcb_str(pcb_text, pro_text.as_deref(), &KicadLoadOptions::default())` (applying optional KiCad 6–10 `.kicad_pro` design rules and netclasses) and returns **only** `EncodedStaticBoard` (skipping reference pour triangulation so lazy re-hydration before `Run` never wastes work).
     - `load_reference(&mut self, run_id: u32) -> Result<EncodedFrame, JsValue>` — constructs `pcb_trace::TimelineStore::from_static_solution(...)` and encodes frame 0 (triangulating reference pours on demand).
     - `start_run(&mut self, run_id: u32, mode: &str, on_progress: &js_sys::Function) -> Result<EncodedRunResult, JsValue>` — executes `PourPipeline::route_observed` (`GridRouter` or `ShapeRouter`) and returns the completed run's summary metadata plus final frame in an `EncodedRunResult` handle.
     - `get_frame(&self, run_id: u32, frame_index: u32, known_pour_revision: Option<u32>) -> Result<EncodedFrame, JsValue>` — omits pour buffers when `Some(snapshot.pour_revision) == known_pour_revision`, emits `pours: null` when `snapshot.pours` is empty, and triangulates pours on demand otherwise (adjacent scrubbed frames share `pour_revision` and skip triangulation).
3. **`serde`-free FFI metadata crossing & binary schemas (board-center-relative `f32` mm, `(coord_nm - origin_nm) * 1e-6`):**
   - Each thin `#[wasm_bindgen]` handle in [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs) — `EncodedStaticBoard` (`meta_json()`, `poly_vertices()`, `poly_indices()`, `sdf_instances()`), `EncodedFrame` (`meta_json()`, `event_meta_json()`, `tracks_buffer()`, `vias_buffer()`, `pour_vertices()`, `pour_indices()`), and `EncodedRunResult` (`run_meta_json()`, `meta_json()`, `tracks_buffer()`, `vias_buffer()`, `pour_vertices()`, `pour_indices()`) — formats JSON metadata with a minimal escaping helper in [`crates/pcb-wasm/src/encode.rs`](../../crates/pcb-wasm/src/encode.rs) (fully testable in native `cargo test` with zero `serde` deps) and copies each typed-array slice (`js_sys::Float32Array` / `js_sys::Uint32Array`) once out of `WebAssembly.Memory`. [`router.worker.ts`](../../web/src/worker/router.worker.ts) parses metadata once via `JSON.parse()`, immediately calls `.free()` on the handle, and transfers every `.buffer` in `postMessage(msg, transferables)`.
   - **Universal `32 B` (`8 × f32`) SDF instance layout (shape discriminant at index 6 for all variants):**
     - `CAPSULE (0)`: `[x0, y0, x1, y1, halfWidthMm, 0, 0, 0]` (tracks, **Board Outline**, cutout, and **Keepout** strokes with screen-space `u_min_width_px`).
     - `CIRCLE (1)`: `[cx, cy, radiusMm, 0, 0, 0, 1, 0]` (circular pads, drills, **Through-Vias**).
     - `ROUNDRECT (2)`: `[cx, cy, halfW, halfH, cornerRadiusMm, cosTheta, 2, sinTheta]` (`Rect` `r = 0`, `RoundRect` `r = corner_radius`, `Oval` `r = min(halfW, halfH)`).
   - **`StaticBoardScene`:**
     - Metadata (from `meta_json`): `boardName`, `originNm: [number, number]` (`f64`), `outlineNm: { minX, minY, maxX, maxY }` (`f64`), `layers: Array<{ id, name, role, color }>` (`color` from `pcb_core::layer_color`), plus buffer range descriptors.
     - Indexed `POLY` buffers (`Float32Array` `(x, y)` + `Uint32Array` `gl.UNSIGNED_INT` indices): `substrate`, `cutouts`, non-layer-bucketed `keepoutFills`.
     - Instanced `SDF` buffer + contiguous `(offset, count)` ranges: `outlineStrokes`, `cutoutStrokes`, non-layer-bucketed `keepoutStrokes`, `smdPadsByLayer`, `thtPads` (`LayerSet::All` THT/NPTH), `multiLayerPads` (bucketed by `LayerSet::Some(layerIds)`), `padDrills`.
   - **`DynamicFrameScene`:**
     - `frameIndex`, `pourRevision`, `tracksBuffer: Float32Array` + `trackRanges: Array<{ layerId, offset, count }>`, `viasBuffer: Float32Array` + non-layer-bucketed `outerRange` & `drillRange`, and tri-state `pours?: { vertices: Float32Array; indices: Uint32Array; ranges: Array<{ layerId, indexOffset, indexCount }> } | null`.
4. **Live streaming, `ScrubMode`, `EventMeta`, & `runComplete`:**
   - `start_run` throttles `on_progress(progressMetaJson, encodedFrame)` pushes inside `RouteObserver::on_event` to at most once every **`33 ms` (~30 Hz)** — or immediately on `PhaseStarted` / `PoursUpdated`.
   - `EventMeta` (`{ index, phase, iteration, kind, label }`) formats `label` via `pcb_trace::EventMeta::format_label`.
   - `ScrubMode = 'FollowLive' | 'Pinned'`. Runs start in `FollowLive`. Clicking `Live` while `FollowLive` switches to `Pinned` (ignoring incoming `progress` frames while still updating `totalEvents`/status); clicking `Live` while `Pinned` switches back to `FollowLive` and jumps to the latest frame. Post-run, pressing `<`/`>` or dragging the timeline slider switches to `Pinned` (calling `getFrame`) unless dragged to the last frame while clicking `Live`.
   - `runComplete` always bundles the final `DynamicFrameScene` (`pourRevision`-diffed), `totalEvents`, worker `elapsedMs`, and final `EventMeta`. `WorkerController` swaps the rendered canvas frame **only** when `ScrubMode === 'FollowLive'`.

### 4. WebGL2 Board Renderer & `BoardRenderer` Interface

Full rationale and empirical benchmark data (`prototype/renderer-bench`, commit `45b60e6`) live in [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md).

- **Imperative 7-method interface ([`web/src/renderer/types.ts`](../../web/src/renderer/types.ts)):** `setStaticBoard`, `setFrame`, `setVisibility`, `setCamera`, `resize`, `render`, `dispose` — strictly outside Svelte reactive proxies, driven by a `requestAnimationFrame` dirty flag.
- **3-shader + `4×` MSAA FBO architecture ([`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts), [`web/src/renderer/webgl2.ts`](../../web/src/renderer/webgl2.ts)):** `POLY` renders indexed 2D triangle meshes (substrate, cutouts, keepout fills, triangulated copper pours); `SDF` renders instanced `32 B` signed-distance primitives (`CAPSULE`, `CIRCLE`, `ROUNDRECT`) with analytic anti-aliasing and minimum screen-space stroke width; `BLIT` resolves and premultiplied-alpha-composites a `4×` MSAA offscreen FBO (`renderIntoMsaaAndBlit`) onto the default framebuffer for per-layer pours, keepout fills, and per-layer tracks so overlapping primitives do not double-blend.
- **`LayerVisibility` ([`web/src/renderer/types.ts`](../../web/src/renderer/types.ts)):** `{ layers: Record<number, boolean>; outline: boolean; pads: boolean; vias: boolean; keepouts: boolean; pours: boolean }`.
- **`Camera` ([`web/src/renderer/camera.ts`](../../web/src/renderer/camera.ts)):** `f64` nanometer orthographic projection (`panXNm`, `panYNm`, `zoomPxPerNm` clamped to `[1e-8, 1e-2] px/nm`, `+Y` up world → `+Y` down screen, `5%` per-side `fitBoard` = `1.10×` span). Subtracts `originNm` in `f64` on CPU before uploading `u_pan` / `u_zoom` uniforms.
- **6-stage `pcb-ui` z-order:**
  1. **Board Substrate** (`#0d2219`), interior cutouts (`#0f172a`), **Board Outline** & cutout strokes (`#facc15`, `1.5 px` / `1.3 px`).
  2. **Filled Copper Zones** (bottom-to-top by copper layer, `pcb_core::layer_color`, alpha `0x40`, per-layer `4×` MSAA FBO premultiplied composite).
  3. **Keepouts** (`#f97316` alpha `0x38` fill routed through `renderIntoMsaaAndBlit` `4×` MSAA FBO premultiplied composite to prevent double-blending overlapping keepouts, plus `#fb923c` `1.0 px` stroke).
  4. Round-capped tracks (bottom-to-top by copper layer, `pcb_core::layer_color`, alpha `0xe6`, `1.0 px` min width, per-layer `4×` MSAA FBO premultiplied composite).
  5. Pads (drawn when `visibility.pads` is true) — **Surface-Mount Pads (SMD)** in layer color (when that layer is visible), **Through-Hole Pads (THT)** / **Non-Plated Through-Holes (NPTH)** in `#d4a017` (alpha `0xeb`), `multiLayerPads` (`LayerSet::Some`) in `#d4a017` (alpha `0xeb`, drawn when at least one copper layer in the bucket's `LayerSet` is visible), drills in `#0f172a`.
  6. **Through-Vias** (`#e2e8f0` outer ring, `#0f172a` drill).
- **HiDPI, clipping, & context-loss recovery:** Native `window.devicePixelRatio` clamped to `gl.MAX_TEXTURE_SIZE`; `antialias: true`; GPU-side clipping (no per-primitive CPU AABB filtering during pan/zoom). Retain references to active `StaticBoardScene` and `DynamicFrameScene` typed arrays so `webglcontextrestored` rebuilds shaders, FBOs, and VBOs with zero worker round-trips. If WebGL2 cannot initialize, render a centered diagnostic panel in the canvas region.

### 5. Svelte 5 Workbench UX, `ViewportController`, & `pcb-bench` Deep Links

Framework, styling, and JS dependency rationale live in [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md).

1. **4-region full-viewport desktop shell (`height: 100dvh; overflow: hidden`), matching `pcb-ui` dark CAD tokens:**
   - **Top Toolbar ([`web/src/components/Toolbar.svelte`](../../web/src/components/Toolbar.svelte), `role="toolbar"`):**
     - Left: `<span class="brand">pcb-router-rs</span>` brand label, alphabetical native `<select>` fixture picker (from `fixtures/index.json`, defaulting to `kick_drum`), 3-way segmented mode switch (`KiCad Reference` | `GridRouter` | `ShapeRouter`), `Run` / `Stop` button (`Stop` danger button exclusively while `RunStatus === 'Running'`; `Run` disabled in `KiCad Reference`, while `RunStatus === 'Loading'`, or when no board is loaded), and `Fit (F)` outline button.
     - Right: live status badge (status dot + ` · `-joined summary with `tabular-nums`: `{status} · {phase} · {elapsed:.1}s · {event_count} events` in routed modes).
   - **Collapsible Error Banner ([`web/src/components/ErrorBanner.svelte`](../../web/src/components/ErrorBanner.svelte)):** Right-aligned `Dismiss` button; auto-clears on fixture switch, mode switch, or `Run`; text-only interpolation (never `{@html}`).
   - **Middle Row (`flex: 1; min-height: 0`):**
     - Left Sidebar ([`web/src/components/LayerSidebar.svelte`](../../web/src/components/LayerSidebar.svelte), `220 px`): `COPPER LAYERS` (stackup order, `layer_color` swatch, `{layer.name} [{idx + 1}]` for `idx < 9`, default all-on) and `OVERLAYS` in exact `pcb-ui` order/labels (`Outline / Cutouts`, `Pads`, `Vias`, `Keepouts`, `Copper Pours`, default all-on).
     - Clipped Canvas ([`web/src/components/BoardCanvas.svelte`](../../web/src/components/BoardCanvas.svelte), `flex: 1; min-width: 0; overflow: hidden`, backdrop `#0f172a`): `ResizeObserver` calls `renderer.resize(cssWidth, cssHeight, dpr)` preserving camera center/zoom.
   - **Bottom Timeline Bar ([`web/src/components/TimelineBar.svelte`](../../web/src/components/TimelineBar.svelte), `44 px` fixed height, stationary widths):**
     - `KiCad Reference`: read-only hint prompting the user to switch to `GridRouter` or `ShapeRouter`.
     - Routed modes: `<`, `>`, `<input type="range">` (`flex: 1`), `Live ●` / `Live`, right-aligned monospace counter (`0 / 0` or `{frame + 1} / {total}`), and truncated `EventMeta.label` with native `title` hover tooltip.
     - Disabled controls: all scrubbing controls (`<`, `>`, slider) are disabled in `Loading`, `Running` (worker is occupied; only `Live` stays active to toggle `FollowLive` / `Pinned`), and `Cancelled` (frozen `frame / total`). Full scrubbing unlocks on `Finished`.
2. **Fixture & mode transitions:**
   - Switching fixtures resets `LayerVisibility` to all-on, fits `Camera`, clears error banner, and **keeps the active mode** (immediately running if in `GridRouter` or `ShapeRouter`).
   - Switching to `KiCad Reference` cancels any active run and displays reference copper while preserving `Camera` and `LayerVisibility`.
3. **`ViewportController` ([`web/src/renderer/viewport.ts`](../../web/src/renderer/viewport.ts)) & keyboard shortcuts ([`web/src/state/shortcuts.ts`](../../web/src/state/shortcuts.ts)):**
   - Left/middle-drag pans (`pointerdown` + `setPointerCapture`, `grab` / `grabbing`), scroll wheel + trackpad pinch (`wheel` with `ctrlKey`) cursor-anchored zoom (`preventDefault()`, `deltaMode`-normalized), `touch-action: none`, `overscroll-behavior: none`.
   - Global shortcuts (`classifyShortcut`, `dispatchGlobalShortcut` in [`web/src/state/shortcuts.ts`](../../web/src/state/shortcuts.ts)): `F` (Fit), `Left`/`Right` (timeline step; disabled while `RunStatus !== 'Finished'`), `1`–`9` (copper layers `0..=8`), `Escape` (dismiss error banner). Ignored when `metaKey || ctrlKey || altKey`, `event.isComposing`, or focus is in text input / `<select>` / `[contenteditable]`; `Left`/`Right` also ignored when `<input type="range">` has focus.
4. **`/viewer/` deep-link contract & `pcb-bench` links:**
   - Query params: `?fixture=<id>&mode=<reference|grid|shape>`, case-insensitively accepting `pcb-bench` aliases (`kicad-reference` → `reference`, `grid-pathfinder` → `grid`, `shape-pathfinder` → `shape`).
   - Fallbacks: missing `fixture` → `kick_drum` (or first alphabetical fixture if absent); invalid `?fixture=<bad>` (not in `fixtures/index.json` allowlist) → `kick_drum` + dismissible text-escaped notice in error banner; missing/invalid `mode` → `reference`; failed `index.json` load → error banner + disabled `Run` / `<select>` (`"No fixtures"`).
   - Routed deep links auto-run on load; user fixture/mode changes sync via `history.replaceState` omitting default `&mode=reference`.
   - [`crates/pcb-bench/templates/dashboard.html`](../../crates/pcb-bench/templates/dashboard.html) emits same-tab relative `./viewer/` links in: (1) top header (`Interactive Viewer` → `./viewer/`), (2) **KiCad Fixtures** rows (`./viewer/?fixture=<id>`), and (3) per-engine fixture cards (`Open in Viewer` → `./viewer/?fixture=<id>&mode=<mode>`). No viewer links on synthetic scenarios (programmatically generated non-KiCad benchmark boards).

### 6. Build Pipeline, CI ([`.github/workflows/web.yml`](../../.github/workflows/web.yml)), & GitHub Pages ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml))

1. **WASM + Vite build ([`web/scripts/build-wasm.sh`](../../web/scripts/build-wasm.sh) & [`web/vite.config.ts`](../../web/vite.config.ts)):**
   - Explicit 3-step pipeline: `cargo build --manifest-path crates/pcb-wasm/Cargo.toml --target wasm32-unknown-unknown`, lockfile-pinned `wasm-bindgen --target web --out-dir web/src/wasm-pkg`, and release-only `wasm-opt -O3` with bulk-memory/nontrapping-float/sign-ext/mutable-globals/reference-types enabled (no `wasm-pack`).
   - `build-wasm.sh` supports `--dev`, `--release`, and `--no-opt`, failing fast with exact install commands on missing or lockfile-mismatched `wasm-bindgen` / missing `wasm-opt`. `pnpm dev` auto-runs `pnpm wasm:dev` only if `web/src/wasm-pkg/` is absent.
   - Gitignore `web/src/wasm-pkg/`, `/crates/pcb-wasm/target`, `web/node_modules/`, `web/dist/`, `web/test-results/`, and `web/playwright-report/` in [`.gitignore`](../../.gitignore).
   - Inline dependency-free Vite plugin reads `../fixtures/kicad/manifest.json` keys and `fs.existsSync` for sibling `.kicad_pro` files to emit `fixtures/index.json` (`Array<{ id: string; hasPro: boolean }>`, sorted alphabetically), streams `*.kicad_pcb` / `*.kicad_pro` in dev (filtering `README.md`, rejecting path traversal), and copies them plus `index.json` to `web/dist/fixtures/` on build.
   - `vite.config.ts` sets `base: './'` and `worker: { format: 'es' }`; runtime fetches use `new URL('fixtures/<file>', document.baseURI)` so `web/dist/` works identically at `/pcb-router-rs/viewer/`, `_site/viewer/`, `vite preview`, and `vite dev`.
2. **Shared composite action ([`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml)) & [`.github/workflows/web.yml`](../../.github/workflows/web.yml):**
   - Single sequential `ubuntu-latest` job triggered on `push`/`pull_request` to `main` (path-filtered to `web/**`, `crates/pcb-wasm/**`, `fixtures/kicad/**`, the 6 core crates `pcb-wasm` depends on — `pcb-core`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-trace` — root `Cargo.toml`/`Cargo.lock`, `.github/actions/build-web/**`, `.github/workflows/web.yml`) and `workflow_dispatch`.
   - Steps: (1) `cargo check --target wasm32-unknown-unknown` across all 6 core crates (`pcb-pour --no-default-features`), (2) `crates/pcb-wasm` `cargo fmt --check`, native & `wasm32` `cargo clippy -- -D warnings`, native `cargo test -- --nocapture`, `cargo deny check licenses`, (3) [`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml) (`wasm:release` + `pnpm build:web`), (4) `svelte-check`, `tsc --noEmit`, ESLint 9, Prettier `--check`, [`web/scripts/check-licenses.mjs`](../../web/scripts/check-licenses.mjs) (parsing `pnpm licenses list --prod --json` and `pnpm licenses list --json` against the [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md) SPDX allowlist and narrow dev-only exceptions), Vitest (`pnpm test`), bundle sanity check, (5) Playwright Chromium smoke suite (`pnpm test:e2e`), (6) `$GITHUB_STEP_SUMMARY` raw/gzip `.wasm` + JS size report and `web-dist` artifact upload.
3. **[`.github/workflows/pages.yml`](../../.github/workflows/pages.yml) integration:**
   - Keep `build` Rust-only (no Node or WASM steps on PRs), removing `actions/configure-pages@v5` and `actions/upload-pages-artifact@v3` from `build`.
   - Add parallel `build-web` (`if: github.event_name != 'pull_request'`) running [`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml) and uploading `web-dist`.
   - Add fail-closed `assemble-pages` (`needs: [build, build-web]`, `if: github.event_name != 'pull_request'`) downloading `routing-evidence-site` into `_site/` and `web-dist` into `_site/viewer/`, then running `actions/configure-pages@v5` and `actions/upload-pages-artifact@v3`. Update `deploy` to `needs: assemble-pages`.

### 7. Automated Testing & CI Budget

1. **Unit tests:**
   - `crates/pcb-wasm`: native `cargo test` (`rlib`) covering `WasmSession` transitions, `earcutr` triangulation, `f32` mm binary encoding & draw ranges, `meta_json()` escaping, panic formatting ([`runtime.rs`](../../crates/pcb-wasm/src/runtime.rs)), on-demand `pour_revision` diffing, and `TimelineStore` queries. No `wasm-bindgen-test`.
   - `web/src/**/*.test.ts`: colocated **Vitest** (`node` environment, zero DOM emulator) covering `Camera` ([`camera.test.ts`](../../web/src/renderer/camera.test.ts)), binary buffer decoder ([`decode.test.ts`](../../web/src/renderer/decode.test.ts)), `WorkerController` ([`controller.test.ts`](../../web/src/worker/controller.test.ts)), worker error/OOM classification ([`classify.test.ts`](../../web/src/worker/classify.test.ts)), global shortcut dispatch ([`shortcuts.test.ts`](../../web/src/state/shortcuts.test.ts)), URL query/alias parsing ([`query.test.ts`](../../web/src/url/query.test.ts)), and `LayerVisibility` helpers ([`visibility.test.ts`](../../web/src/state/visibility.test.ts)).
2. **Playwright WebGL2 smoke suite ([`web/e2e/smoke.spec.ts`](../../web/e2e/smoke.spec.ts)):**
   - **Chromium only** with ANGLE/SwiftShader software WebGL2, serving `web/dist/` strictly at `/viewer/` (404 at `/`) via zero-dep [`web/e2e/serve-dist.mjs`](../../web/e2e/serve-dist.mjs).
   - **Zero-backdoor WebGL2 assertions (no golden PNGs, no prod test flags):** assert zero `console.error`, `pageerror`, and `gl.getError()`; wrap `HTMLCanvasElement.prototype.getContext` in a test-only `page.addInitScript()` that captures the `WebGL2RenderingContext` and injects `preserveDrawingBuffer: true` so tests inspect rendered pixels directly via `gl.readPixels` inside `page.evaluate()` (no custom PNG decoder needed).
   - **6-scenario matrix:** (1) `kick_drum` default boot + color probe, (2) `drum_sequencer_riser` deep-link/alias auto-route + invalid-fixture fallback banner, (3) timeline scrubbing (`<`/`>`/slider), (4) layer checkbox & `1` shortcut toggles, (5) `kick_drum` mid-run `Stop` hard-cancel + recovery on `drum_sequencer_riser`, (6) `WEBGL_lose_context` context-loss recovery.
   - **CI caching & budget:** Cache `~/.cache/ms-playwright` keyed on `runner.os` + Playwright version in `web/pnpm-lock.yaml`; `retries: process.env.CI ? 1 : 0`; failure-only trace + screenshot upload (`web-e2e-artifacts`). Target ~30–45 s Playwright / ~3–4 min total warm-cache runtime.

---

## Alternatives Considered

- **Core/excluded crate & Rust dependency choices ([ADR-0013](../adr/0013-workspace-dependency-policy.md)):** Rejected pulling `wasm-bindgen` / `web-time` into root workspace crates or adding `pcb-wasm` as a workspace member, because that would contaminate root `Cargo.lock` and relax `unsafe_code = "forbid"`.
- **Web framework, CSS, & JS dependency choices ([ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md)):** Rejected React/Tailwind/Leptos/Dioxus and heavy UI libraries in favor of Svelte 5 (runes-only) + plain CSS + zero non-Svelte runtime deps to minimize bundle size and JS supply-chain surface.
- **WebGL2 vs. Canvas 2D / WebGPU & triangulation placement ([ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md)):** Rejected Canvas 2D (misses 60 Hz on `combined_unit` at `2×` HiDPI) and WebGPU-first (narrower browser stability) in favor of WebGL2 + worker-side `earcutr` triangulation.
- **Cooperative `SharedArrayBuffer` cancellation vs. hard `worker.terminate()`:** Rejected SAB in v1 because GitHub Pages does not allow custom `COOP`/`COEP` headers without service-worker header workarounds, and maintaining dual cooperative + hard-cancel paths doubles race-condition surface.
- **`Comlink` RPC vs. plain discriminated-union `postMessage`:** Rejected `Comlink` to keep zero non-Svelte runtime dependencies, explicit `Transferable[]` control, and direct `33 ms` streaming pushes.
- **`wasm-pack` vs. explicit `cargo` + `wasm-bindgen` + `wasm-opt`:** Rejected `wasm-pack` in favor of explicit lockfile-pinned `wasm-bindgen-cli` version enforcement, explicit `wasm-opt -O3` feature flags, and zero wrapper indirection in CI.
- **Committed visual-regression golden PNGs vs. `gl.readPixels` smoke tests:** Rejected golden PNGs to avoid SwiftShader driver churn across Chromium updates while still verifying real WebGL2 rendering, color presence, and pixel changes.

---

## Risks & Mitigations

| Risk | Mitigation |
| --- | --- |
| **WASM32 linear memory growth across repeated runs or large single runs (`combined_unit`)** | Unconditionally terminate/respawn the worker on fixture switch, `Stop`, fatal error, and before any subsequent routed `Run`; drop all WASM pour caches (triangulate on demand on `pour_revision` change). Document single-run scalability limit: `combined_unit` (`GridRouter` native budget `512 MiB` / `600 s`) can exceed 10 minutes and approach browser/4 GiB WASM32 heap ceilings on lower-RAM desktops; OOM traps surface via `kind: 'oom'` and auto-respawn a fresh worker. |
| **Untrusted URL query parameters, DOM XSS, dev path traversal, & JS supply chain** | Strictly allowlist `?fixture=<id>` against `fixtures/index.json` keys before any `fetch()` or `history.replaceState` call; forbid Svelte `{@html}` so reflected invalid `?fixture=` notices are always text-escaped; reject path traversal in the Vite dev fixture middleware; enforce `pnpm-lock.yaml` + `check-licenses.mjs` in CI. |
| **Stale `postMessage` frames flashing after `Stop` or rapid fixture switches** | Synchronous single-worker termination + closure-captured `workerGen` + monotonic `runId` + `AbortController` + 1-slot `pendingIntent`. |
| **`wasm-bindgen` crate vs. CLI version drift** | `web/scripts/build-wasm.sh` and CI derive the exact `wasm-bindgen-cli` version directly from `crates/pcb-wasm/Cargo.lock` and fail fast on mismatch. |
| **Broken web build publishing a partial GitHub Pages site** | `assemble-pages` in [`.github/workflows/pages.yml`](../../.github/workflows/pages.yml) depends on both `build` and `build-web` (fail-closed) before `deploy`. |
| **SwiftShader WebGL2 flakiness or slow CI runs** | Lockfile-keyed `~/.cache/ms-playwright`, `retries: 1` in CI, `drum_sequencer_riser` for fast complete runs, and failure-only trace/screenshot artifacts. |
| **WebGL2 context loss on GPU sleep / tab switch** | `WebGL2BoardRenderer` retains active `StaticBoardScene` / `DynamicFrameScene` typed arrays and rebuilds shaders/FBOs/VBOs on `webglcontextrestored` (verified in E2E scenario 6). |

---

## Non-Functional Requirements

- **Interactive frame time:** `< 16.67 ms` (60 Hz) for pan, 6-order zoom, layer toggle, and timeline scrub on `combined_unit` at `2×` HiDPI (standalone `prototype/renderer-bench` WebGL2 GPU draw measured `< 0.3 ms` in [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md)).
- **Zero main-thread triangulation stall:** `0 ms` JS triangulation (`earcutr` runs exclusively inside the Web Worker).
- **CI runtime budget:** Warm-cache `.github/workflows/web.yml` is budgeted at `~3–4 min` (`~30–45 s` Playwright smoke suite); `.github/workflows/pages.yml` PR builds remain Rust-only with zero added latency.
- **License & `unsafe` hygiene:** Zero `unsafe` in root workspace crates; zero hand-written `unsafe` in [`crates/pcb-wasm`](../../crates/pcb-wasm/); permissive `Apache-2.0`-compatible SPDX allowlist enforced automatically on both Rust (`cargo-deny` via [`crates/pcb-wasm/deny.toml`](../../crates/pcb-wasm/deny.toml)) and JS ([`web/scripts/check-licenses.mjs`](../../web/scripts/check-licenses.mjs)). In `web/`, production runtime `dependencies` (verified strictly via `--prod`) remain strictly permissive `Apache-2.0`-compatible, while `devDependencies` permit the narrow build/CLI-only [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md) exceptions: `BlueOak-1.0.0`, `lightningcss` / `lightningcss-*` (`MPL-2.0`, transitive from Vite 8), and `argparse` (`Python-2.0`, transitive from ESLint 9).

---

## Detailed Implementation Plan (Tracer-Bullet Slices)

Each slice is vertically testable and leaves CI green.

### Slice 0 — Core Workspace WASM Enablement & `pcb-wasm` Skeleton
- **Scope:**
  - Add [`crates/pcb-core/src/time.rs`](../../crates/pcb-core/src/time.rs) (`ElapsedTimer` with native `Instant` + `wasm32` `OnceLock<fn() -> f64>` `register_wasm_clock` + `duration_to_ms`) and migrate all 21 `Instant::now()` sites + 3 `duration_to_ms` helpers across [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs), [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs), and [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs).
  - Move `layer_color` / `stackup_layer_color` into [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs) and re-export from [`crates/pcb-core/src/lib.rs`](../../crates/pcb-core/src/lib.rs) and [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs).
  - Gate `rayon` behind `default = ["parallel"]` / `parallel = ["dep:rayon"]` in `crates/pcb-pour` ([`Cargo.toml`](../../crates/pcb-pour/Cargo.toml), [`src/lib.rs`](../../crates/pcb-pour/src/lib.rs), [`src/filler.rs`](../../crates/pcb-pour/src/filler.rs), [`src/connectivity.rs`](../../crates/pcb-pour/src/connectivity.rs)), gating `use_caller_rayon_pool()` and `should_parallelize()` strictly under `#[cfg(feature = "parallel")]` (with no non-parallel stubs) and centralizing serial/parallel dispatch in `par_map`, `par_filter_map`, and `par_try_map` so `--no-default-features` compiles with zero warnings.
  - Add excluded `crates/pcb-wasm/` skeleton ([`Cargo.toml`](../../crates/pcb-wasm/Cargo.toml), [`Cargo.lock`](../../crates/pcb-wasm/Cargo.lock), [`deny.toml`](../../crates/pcb-wasm/deny.toml), [`src/runtime.rs`](../../crates/pcb-wasm/src/runtime.rs) with `LAST_PANIC_GLOBAL_KEY = "__pcbLastPanicMessage"`, `format_panic_message`, `format_panic_hook_info`, and [`src/lib.rs`](../../crates/pcb-wasm/src/lib.rs) with `#[cfg(target_arch = "wasm32")]`-gated panic hook and `performance.now()` registration) and add `"crates/pcb-wasm"` to root [`Cargo.toml`](../../Cargo.toml) `exclude` + [`.gitignore`](../../.gitignore) entries.
  - Add initial [`.github/workflows/web.yml`](../../.github/workflows/web.yml) running `cargo check --target wasm32-unknown-unknown` across all 6 core crates (`pcb-core`, `pcb-io`, `pcb-pour --no-default-features`, `pcb-router-grid`, `pcb-router-shape`, `pcb-trace`) plus `pcb-wasm` `fmt`, native/WASM `clippy`, native `cargo test`, and `cargo deny check licenses`.
- **Unit Tests:** `ElapsedTimer` monotonicity and `duration_to_ms` precision; `pcb-pour` serial vs. parallel fill/connectivity equivalence under `--no-default-features`; `layer_color` parity via `pcb-core` and `pcb-svg` re-export.
- **Acceptance Gate:** Root workspace `cargo test` + `cargo clippy --all-targets -- -D warnings` pass unchanged; `web.yml` WASM and `pcb-wasm` gates pass on `ubuntu-latest`.

### Slice 1 — Tracer Bullet: Static `kick_drum` Board in WebGL2
- **Scope:**
  - Implement `WasmSession::load_board`, `load_reference`, `earcutr` triangulation ([`crates/pcb-wasm/src/triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs)), binary `StaticBoardScene`/`DynamicFrameScene` + `meta_json()` encoding ([`crates/pcb-wasm/src/encode.rs`](../../crates/pcb-wasm/src/encode.rs)), and thin `#[wasm_bindgen]` handle structs in [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs).
  - Scaffold `web/` ([`package.json`](../../web/package.json), [`pnpm-lock.yaml`](../../web/pnpm-lock.yaml), [`tsconfig.json`](../../web/tsconfig.json), [`svelte.config.js`](../../web/svelte.config.js), [`vite.config.ts`](../../web/vite.config.ts) with inline fixture plugin emitting `fixtures/index.json` + `base: './'` + `worker: { format: 'es' }`, ESLint 9, Prettier + [`web/.prettierignore`](../../web/.prettierignore), [`web/scripts/build-wasm.sh`](../../web/scripts/build-wasm.sh), [`web/scripts/check-licenses.mjs`](../../web/scripts/check-licenses.mjs)) and [`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml).
  - Implement [`router.worker.ts`](../../web/src/worker/router.worker.ts) + [`WorkerController`](../../web/src/worker/controller.ts) (`ready` handshake, `loadBoard`/`loadReference`, `Transferable[]`), [`Camera`](../../web/src/renderer/camera.ts), 3-shader [`WebGL2BoardRenderer`](../../web/src/renderer/webgl2.ts) (`POLY` / `SDF` / `BLIT` + `4×` MSAA FBO + `webglcontextlost`/`restored`), [`ViewportController`](../../web/src/renderer/viewport.ts) (pan/zoom/Fit), and minimal Svelte 5 app rendering `kick_drum` in `KiCad Reference`.
  - Extend [`.github/workflows/web.yml`](../../.github/workflows/web.yml) with [`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml), `svelte-check`, `tsc --noEmit`, ESLint, Prettier, [`check-licenses.mjs`](../../web/scripts/check-licenses.mjs), `pnpm test`, bundle-size summary, and `web-dist` artifact.
- **Unit Tests:**
  - Rust (`crates/pcb-wasm`): `earcutr` polygon-with-holes winding & cutout triangulation; empty-board encoding; `CAPSULE`/`CIRCLE`/`ROUNDRECT` 8-float SDF slot packing (tag at index 6); `meta_json()` string escaping for quotes/backslashes/control chars; `load_board` with `pro_text: None` vs. `Some(...)`.
  - Vitest (`web/src/`): `Camera` zoom clamping `[1e-8, 1e-2]`, 5% `fitBoard`, and cursor-anchored zoom; binary decoder range validation; `WorkerController` initial `ready` → `loadBoard` → `loadReference` sequence.
- **Acceptance Gate:** `kick_drum` renders at 60 Hz in WebGL2 with 6-stage `pcb-ui` fidelity in `vite dev` and `vite preview`; all Rust + TS checks and Vitest tests pass in `web.yml`.

### Slice 2 — Live Routing, Hard-Cancel, Memory Reclamation, & Full Workbench UX
- **Scope:**
  - Add `format_phase` and `EventMeta::format_label` to [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs).
  - Implement `WasmSession::start_run` (`33 ms` throttled `on_progress` + immediate `PhaseStarted`/`PoursUpdated`, returning `EncodedRunResult`) and `get_frame` (`known_pour_revision: Option<u32>`; on-demand pour triangulation when `Some(snapshot.pour_revision) != known_pour_revision`) in [`crates/pcb-wasm/src/session.rs`](../../crates/pcb-wasm/src/session.rs) and [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs).
  - Complete [`WorkerController`](../../web/src/worker/controller.ts) lifecycle: hard-cancel `worker.terminate()` + eager unloaded-worker respawn, lazy `loadBoard` re-hydration, unconditional recycle before a subsequent routed `Run`, `workerGen`/`runId`/`AbortController`/1-slot `pendingIntent`, two-tier error + `WebAssembly.RuntimeError`/`RangeError` OOM classification ([`web/src/worker/classify.ts`](../../web/src/worker/classify.ts)), and 4 Hz elapsed ticker.
  - Complete the 4-region dark CAD Svelte 5 workbench: top toolbar ([`Toolbar.svelte`](../../web/src/components/Toolbar.svelte): brand prefix, alphabetical `<select>`, 3-way mode switch, `Run`/`Stop` where `Stop` appears exclusively in `Running`, `Fit (F)`, status badge), collapsible text-escaped auto-clearing error banner ([`ErrorBanner.svelte`](../../web/src/components/ErrorBanner.svelte)), `220 px` layer/overlay sidebar ([`LayerSidebar.svelte`](../../web/src/components/LayerSidebar.svelte), `1`–`9`), `44 px` stationary timeline bar ([`TimelineBar.svelte`](../../web/src/components/TimelineBar.svelte): `<`/`>`, slider disabled in `Loading`/`Running`/`Cancelled`, `Live ●`, frame counter, `EventMeta.label` with `title`), and modifier/focus-guarded keyboard shortcuts ([`web/src/state/shortcuts.ts`](../../web/src/state/shortcuts.ts)).
- **Unit Tests:**
  - Rust (`pcb-trace` & `pcb-wasm`): `format_label` parity cases across all `EventKind` variants; `get_frame` `pour_revision` skip vs. re-triangulate vs. `0`-reset; `start_run` progress throttling and immediate `PhaseStarted`/`PoursUpdated` flush.
  - Vitest (`web/src/`): stale `workerGen`/`runId` frame drops; `AbortController` abort on rapid fixture switch; 1-slot `pendingIntent` coalescing during worker boot; unconditional recycle on second routed `Run`; `Pinned` `ScrubMode` preserving canvas frame on `runComplete`; `WebAssembly.RuntimeError` (empty vs. non-empty `lastPanicMessage`) and `RangeError` error classification; `LayerVisibility` toggle helpers including `multiLayerPads` any-layer-visible rule.
- **Acceptance Gate:** Live `GridRouter` and `ShapeRouter` runs deliver `33 ms` (~30 Hz) progress updates plus immediate `PhaseStarted`/`PoursUpdated` frames without blocking UI input; `Stop` invokes `worker.terminate()`, freezes the canvas on the last rendered frame, transitions to `Cancelled`, respawns an unloaded worker, and completes a subsequent `Run` or fixture switch with zero stale frames or console errors; post-run `<`/`>`/slider scrubbing updates rendered frames in `Finished`.

### Slice 3 — `/viewer/` Deep Links, `pcb-bench` Links, & GitHub Pages Deployment
- **Scope:**
  - Implement URL query parsing in [`web/src/url/query.ts`](../../web/src/url/query.ts) (`?fixture=<id>&mode=<reference|grid|shape>` + `pcb-bench` slug aliases, strict allowlist validation against `fixtures/index.json`, invalid-fixture fallback + dismissible text-escaped notice, auto-run on routed modes, `history.replaceState` sync).
  - Update [`crates/pcb-bench/templates/dashboard.html`](../../crates/pcb-bench/templates/dashboard.html) with same-tab relative `./viewer/` links in the top header, KiCad Fixtures rows, and per-engine fixture cards (omitting links on synthetic scenarios), and add HTML rendering assertions in [`crates/pcb-bench/src/dashboard.rs`](../../crates/pcb-bench/src/dashboard.rs).
  - Update [`.github/workflows/pages.yml`](../../.github/workflows/pages.yml): remove `actions/configure-pages@v5` and `actions/upload-pages-artifact@v3` from `build`, add parallel `build-web` (`if: github.event_name != 'pull_request'`), add fail-closed `assemble-pages` (`needs: [build, build-web]`, `if: github.event_name != 'pull_request'`) merging `routing-evidence-site` into `_site/` and `web-dist` into `_site/viewer/` before configuring/uploading Pages, and update `deploy` to `needs: assemble-pages`.
- **Unit Tests:** Vitest URL parser/alias/allowlist/fallback/`replaceState` cases ([`web/src/url/query.test.ts`](../../web/src/url/query.test.ts)); [`crates/pcb-bench/src/dashboard.rs`](../../crates/pcb-bench/src/dashboard.rs) tests asserting all 3 `./viewer/` link locations and confirming synthetic scenario sections emit no `./viewer/` links.
- **Acceptance Gate:** `pcb-bench` report links open `/viewer/` with the exact fixture and mode; `pages.yml` keeps the PR `build` job Rust-only (no Node or WASM steps) and publishes `/viewer/` alongside benchmark reports on non-PR runs.

### Slice 4 — Playwright WebGL2 Smoke Suite & Full CI Integration
- **Scope:**
  - Add [`web/playwright.config.ts`](../../web/playwright.config.ts), [`web/e2e/serve-dist.mjs`](../../web/e2e/serve-dist.mjs) (strict `/viewer/` mount, 404 at `/`), and 6-scenario [`web/e2e/smoke.spec.ts`](../../web/e2e/smoke.spec.ts) using `page.addInitScript()` `getContext` wrapping (`preserveDrawingBuffer: true`) + `gl.readPixels` (default `kick_drum` boot, `drum_sequencer_riser` deep-link/alias/route + invalid-fixture fallback, timeline scrubbing, layer/shortcut toggles, `kick_drum` hard-cancel `Stop` + recovery, `WEBGL_lose_context` context-loss recovery), plus `web/test-results/` and `web/playwright-report/` in [`.gitignore`](../../.gitignore).
  - Wire Playwright Chromium caching (`~/.cache/ms-playwright`), `pnpm test:e2e`, `retries: 1`, and failure-only `web-e2e-artifacts` upload into [`.github/workflows/web.yml`](../../.github/workflows/web.yml).
- **Acceptance Gate:** All 6 Playwright WebGL2 smoke scenarios pass in CI on `ubuntu-latest` within the ~30–45 s Playwright / ~3–4 min total warm-cache budget with zero `console.error`, `pageerror`, or `gl.getError()`.

### Target Files by Slice

#### Slice 0
- `Modify` [`Cargo.toml`](../../Cargo.toml)
- `Modify` [`.gitignore`](../../.gitignore)
- `Create` [`crates/pcb-core/src/time.rs`](../../crates/pcb-core/src/time.rs)
- `Create` [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs)
- `Modify` [`crates/pcb-core/src/lib.rs`](../../crates/pcb-core/src/lib.rs)
- `Modify` [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs)
- `Modify` [`crates/pcb-pour/Cargo.toml`](../../crates/pcb-pour/Cargo.toml)
- `Modify` [`crates/pcb-pour/src/lib.rs`](../../crates/pcb-pour/src/lib.rs)
- `Modify` [`crates/pcb-pour/src/filler.rs`](../../crates/pcb-pour/src/filler.rs)
- `Modify` [`crates/pcb-pour/src/connectivity.rs`](../../crates/pcb-pour/src/connectivity.rs)
- `Modify` [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs)
- `Modify` [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs)
- `Modify` [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs)
- `Modify` [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs)
- `Create` [`crates/pcb-wasm/Cargo.toml`](../../crates/pcb-wasm/Cargo.toml)
- `Create` [`crates/pcb-wasm/Cargo.lock`](../../crates/pcb-wasm/Cargo.lock)
- `Create` [`crates/pcb-wasm/deny.toml`](../../crates/pcb-wasm/deny.toml)
- `Create` [`crates/pcb-wasm/src/runtime.rs`](../../crates/pcb-wasm/src/runtime.rs)
- `Create` [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs)
- `Create` [`.github/workflows/web.yml`](../../.github/workflows/web.yml)

#### Slice 1
- `Create` [`crates/pcb-wasm/src/session.rs`](../../crates/pcb-wasm/src/session.rs)
- `Create` [`crates/pcb-wasm/src/encode.rs`](../../crates/pcb-wasm/src/encode.rs)
- `Create` [`crates/pcb-wasm/src/triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs)
- `Modify` [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs)
- `Create` [`web/package.json`](../../web/package.json)
- `Create` [`web/pnpm-lock.yaml`](../../web/pnpm-lock.yaml)
- `Create` [`web/tsconfig.json`](../../web/tsconfig.json)
- `Create` [`web/svelte.config.js`](../../web/svelte.config.js)
- `Create` [`web/vite.config.ts`](../../web/vite.config.ts)
- `Create` [`web/eslint.config.js`](../../web/eslint.config.js)
- `Create` [`web/.prettierrc`](../../web/.prettierrc)
- `Create` [`web/.prettierignore`](../../web/.prettierignore)
- `Create` [`web/index.html`](../../web/index.html)
- `Create` [`web/scripts/build-wasm.sh`](../../web/scripts/build-wasm.sh)
- `Create` [`web/scripts/check-licenses.mjs`](../../web/scripts/check-licenses.mjs)
- `Create` [`web/src/main.ts`](../../web/src/main.ts)
- `Create` [`web/src/App.svelte`](../../web/src/App.svelte)
- `Create` [`web/src/styles/tokens.css`](../../web/src/styles/tokens.css)
- `Create` [`web/src/worker/protocol.ts`](../../web/src/worker/protocol.ts)
- `Create` [`web/src/worker/router.worker.ts`](../../web/src/worker/router.worker.ts)
- `Create` [`web/src/worker/controller.ts`](../../web/src/worker/controller.ts)
- `Create` [`web/src/worker/controller.test.ts`](../../web/src/worker/controller.test.ts)
- `Create` [`web/src/renderer/types.ts`](../../web/src/renderer/types.ts)
- `Create` [`web/src/renderer/camera.ts`](../../web/src/renderer/camera.ts)
- `Create` [`web/src/renderer/camera.test.ts`](../../web/src/renderer/camera.test.ts)
- `Create` [`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts)
- `Create` [`web/src/renderer/webgl2.ts`](../../web/src/renderer/webgl2.ts)
- `Create` [`web/src/renderer/viewport.ts`](../../web/src/renderer/viewport.ts)
- `Create` [`web/src/renderer/decode.ts`](../../web/src/renderer/decode.ts)
- `Create` [`web/src/renderer/decode.test.ts`](../../web/src/renderer/decode.test.ts)
- `Create` [`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml)
- `Modify` [`.github/workflows/web.yml`](../../.github/workflows/web.yml)

#### Slice 2
- `Modify` [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs)
- `Modify` [`crates/pcb-wasm/src/session.rs`](../../crates/pcb-wasm/src/session.rs)
- `Modify` [`crates/pcb-wasm/src/encode.rs`](../../crates/pcb-wasm/src/encode.rs)
- `Create` [`web/src/worker/classify.ts`](../../web/src/worker/classify.ts)
- `Create` [`web/src/worker/classify.test.ts`](../../web/src/worker/classify.test.ts)
- `Modify` [`web/src/worker/router.worker.ts`](../../web/src/worker/router.worker.ts)
- `Modify` [`web/src/worker/controller.ts`](../../web/src/worker/controller.ts)
- `Modify` [`web/src/worker/controller.test.ts`](../../web/src/worker/controller.test.ts)
- `Create` [`web/src/state/workbench.svelte.ts`](../../web/src/state/workbench.svelte.ts)
- `Create` [`web/src/state/visibility.ts`](../../web/src/state/visibility.ts)
- `Create` [`web/src/state/visibility.test.ts`](../../web/src/state/visibility.test.ts)
- `Create` [`web/src/state/shortcuts.ts`](../../web/src/state/shortcuts.ts)
- `Create` [`web/src/state/shortcuts.test.ts`](../../web/src/state/shortcuts.test.ts)
- `Create` [`web/src/components/Toolbar.svelte`](../../web/src/components/Toolbar.svelte)
- `Create` [`web/src/components/ErrorBanner.svelte`](../../web/src/components/ErrorBanner.svelte)
- `Create` [`web/src/components/LayerSidebar.svelte`](../../web/src/components/LayerSidebar.svelte)
- `Create` [`web/src/components/BoardCanvas.svelte`](../../web/src/components/BoardCanvas.svelte)
- `Create` [`web/src/components/TimelineBar.svelte`](../../web/src/components/TimelineBar.svelte)
- `Modify` [`web/src/App.svelte`](../../web/src/App.svelte)

#### Slice 3
- `Create` [`web/src/url/query.ts`](../../web/src/url/query.ts)
- `Create` [`web/src/url/query.test.ts`](../../web/src/url/query.test.ts)
- `Modify` [`web/src/state/workbench.svelte.ts`](../../web/src/state/workbench.svelte.ts)
- `Modify` [`crates/pcb-bench/templates/dashboard.html`](../../crates/pcb-bench/templates/dashboard.html)
- `Modify` [`crates/pcb-bench/src/dashboard.rs`](../../crates/pcb-bench/src/dashboard.rs)
- `Modify` [`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)

#### Slice 4
- `Modify` [`.gitignore`](../../.gitignore)
- `Create` [`web/playwright.config.ts`](../../web/playwright.config.ts)
- `Create` [`web/e2e/serve-dist.mjs`](../../web/e2e/serve-dist.mjs)
- `Create` [`web/e2e/smoke.spec.ts`](../../web/e2e/smoke.spec.ts)
- `Modify` [`.github/workflows/web.yml`](../../.github/workflows/web.yml)

---

## Future Improvements (Post-v1)

- On-demand `pcb-drc` panel with clickable violation markers and camera jump-to-violation.
- Net hover hit-testing, highlighting, and status/tooltip inspector.
- Timed Play/Pause animated timeline replay and `pcb-svg` export button.
- Local `.kicad_pcb`/`.kicad_pro` drag-and-drop / File System Access API loading.
- Cooperative cancellation via `SharedArrayBuffer` if hosting supports `COOP`/`COEP` headers.
