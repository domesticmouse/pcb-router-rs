# Research: Web Tech Frontend with a WASM Background Router Worker

**Date:** 2026-12-28
**Question:** Can `pcb-router-rs` support a web-technology frontend like `pcb-ui`, backed by a WebAssembly build of the routing engine running in a background Web Worker — and what are the concrete architectural options?

**Primary sources audited:**
- Repository architecture & dependency policy: [`Cargo.toml`](../../Cargo.toml), [`Cargo.lock`](../../Cargo.lock), [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md), [`.github/workflows/pages.yml`](../../.github/workflows/pages.yml), [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml)
- Existing desktop UIs & designs: [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml), [`crates/pcb-ui/README.md`](../../crates/pcb-ui/README.md), [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs), [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs), [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs), [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs), [`crates/pcb-ui-egui/Cargo.toml`](../../crates/pcb-ui-egui/Cargo.toml), [`crates/pcb-ui-egui/README.md`](../../crates/pcb-ui-egui/README.md), [`crates/pcb-ui-egui/src/scene.rs`](../../crates/pcb-ui-egui/src/scene.rs), [`crates/pcb-ui-egui/src/canvas.rs`](../../crates/pcb-ui-egui/src/canvas.rs), [`docs/designs/gpui_kit_ui.md`](../designs/gpui_kit_ui.md), [`docs/designs/egui_comparison_ui.md`](../designs/egui_comparison_ui.md), [`.agents/skills/gpui-kit/references/wasm-web.md`](../../.agents/skills/gpui-kit/references/wasm-web.md)
- Core & engine crates: [`crates/pcb-core/src/lib.rs`](../../crates/pcb-core/src/lib.rs), [`crates/pcb-core/src/board.rs`](../../crates/pcb-core/src/board.rs), [`crates/pcb-core/src/solution.rs`](../../crates/pcb-core/src/solution.rs), [`crates/pcb-core/src/observe.rs`](../../crates/pcb-core/src/observe.rs), [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs), [`crates/pcb-drc/src/lib.rs`](../../crates/pcb-drc/src/lib.rs), [`crates/pcb-io/src/lib.rs`](../../crates/pcb-io/src/lib.rs), [`crates/pcb-io/src/kicad.rs`](../../crates/pcb-io/src/kicad.rs), [`crates/pcb-pour/src/lib.rs`](../../crates/pcb-pour/src/lib.rs), [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs), [`crates/pcb-pour/src/recovery.rs`](../../crates/pcb-pour/src/recovery.rs), [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs), [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs), [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs), [`crates/pcb-harness/src/lib.rs`](../../crates/pcb-harness/src/lib.rs), [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json), [`docs/research/kicad-filled-zones.md`](kicad-filled-zones.md)
- Upstream Rust/WASM crates & tools: [wasm-bindgen/wasm-bindgen](https://github.com/wasm-bindgen/wasm-bindgen) (`0.2.131`, `crates/macro-support/src/codegen.rs`), [wasm-bindgen/wasm-pack](https://github.com/wasm-bindgen/wasm-pack) (`v0.15.2`), [github.com/rustwasm](https://github.com/rustwasm) (archived `2025-08-25`), [RReverser/wasm-bindgen-rayon](https://github.com/RReverser/wasm-bindgen-rayon) (`1.3.0`), [RReverser/serde-wasm-bindgen](https://github.com/RReverser/serde-wasm-bindgen) (`0.6.5`), [daxpedda/web-time](https://github.com/daxpedda/web-time) (`v1.1.0`), [rayon-rs/rayon](https://github.com/rayon-rs/rayon) (`rayon-core/src/registry.rs`), [iShape-Rust/iOverlay](https://github.com/iShape-Rust/iOverlay) (`iOverlay/Cargo.toml`), [Rust Release Notes](https://doc.rust-lang.org/releases.html) (`1.100.0` / `1.101.0`)
- Browser specs, bundlers, renderers & UI frameworks: [MDN COOP](https://developer.mozilla.org/en-US/docs/Web/HTTP/Reference/Headers/Cross-Origin-Opener-Policy) / [MDN COEP](https://developer.mozilla.org/en-US/docs/Web/HTTP/Reference/Headers/Cross-Origin-Embedder-Policy) / [MDN OffscreenCanvas](https://developer.mozilla.org/en-US/docs/Web/API/OffscreenCanvas) / [MDN showOpenFilePicker](https://developer.mozilla.org/en-US/docs/Web/API/Window/showOpenFilePicker) / [MDN WebGPU API](https://developer.mozilla.org/en-US/docs/Web/API/WebGPU_API), [vitejs/vite](https://github.com/vitejs/vite) (`v8.4.6`, `docs/guide/features.md`), [GoogleChromeLabs/comlink](https://github.com/GoogleChromeLabs/comlink) (`v4.4.2`), [gzuidhof/coi-serviceworker](https://github.com/gzuidhof/coi-serviceworker), [theacodes/kicanvas](https://github.com/theacodes/kicanvas) (`package.json`, `src/graphics/webgl/renderer.ts`, `src/graphics/webgl/vector.ts`), [pixijs/pixijs](https://github.com/pixijs/pixijs) (`v8.24.0`), [mapbox/earcut](https://github.com/mapbox/earcut) (`v3.3.0`), [sveltejs/svelte](https://github.com/sveltejs/svelte) (`5.63.0`), [facebook/react](https://github.com/facebook/react) (`v19.3.1`), [lit/lit](https://github.com/lit/lit), [emilk/egui](https://github.com/emilk/egui) (`0.38.1`, `crates/eframe/Cargo.toml`), [leptos-rs/leptos](https://github.com/leptos-rs/leptos) (`v0.8.23`), [DioxusLabs/dioxus](https://github.com/DioxusLabs/dioxus) (`v0.7.12`), [tauri-apps/tauri](https://github.com/tauri-apps/tauri)

---

## Executive Summary

**Yes — this codebase is unusually well-positioned for a web-tech frontend backed by a Rust/WASM background Web Worker.** Nearly all heavy architectural prerequisites are already in place: `pcb-core` has zero runtime dependencies, `pcb-io` already exposes a string-based KiCad parser (`parse_kicad_pcb_str`), `pcb-core::observe::RouteObserver` + `pcb-trace::TimelineStore` already decouple incremental event streaming and cooperative cancellation from the UI, and `pcb-pour` already falls back to serial execution when no caller Rayon pool is active.

Only **one hard runtime blocker** exists in the workspace crates today: `std::time::Instant::now()` is called in 21 places across `pcb-router-grid`, `pcb-router-shape`, and `pcb-pour`, which **panics at runtime on `wasm32-unknown-unknown`**. Crucially, every single call is telemetry-only (`RouteStats::elapsed_ms`, `PhaseTiming::elapsed_ms`, `ns/pop`) with zero algorithmic wall-clock timeouts, making a small `#[cfg(target_arch = "wasm32")]` clock shim trivial and Tier-1 policy compliant.

### High-Level Recommendations

1. **Worker execution: Start with a single-threaded Dedicated Web Worker (`wasm32-unknown-unknown` + `wasm-bindgen --target web`), NOT `wasm-bindgen-rayon`.**
   - **Why:** Neither `pcb-router-grid` nor `pcb-router-shape` uses `rayon` at all; only `pcb-pour` uses `rayon` (and only when a caller installs a multi-threaded pool). Adding `wasm-bindgen-rayon` buys zero signal-routing speedup while forcing a pinned nightly Rust toolchain (`-Z build-std`), `SharedArrayBuffer`, and `COOP`/`COEP` headers that GitHub Pages cannot natively serve.
   - **Cancellation:** `worker.terminate()` + fast worker respawn gives immediate, leak-free cancellation on every static host (including GitHub Pages). If mid-run cooperative cancellation without respawning is desired on hosts that support `COOP`/`COEP` (e.g., Cloudflare Pages or localhost Vite dev), a 4-byte `SharedArrayBuffer` `Int32Array` flag polled by `RouteObserver::is_cancelled()` unlocks cooperative cancellation without nightly Rust.
2. **State & wire protocol: Keep `TimelineStore` inside the Worker's WASM linear memory and transfer compact binary TypedArrays (`ArrayBuffer` transferables) for geometry.**
   - `pcb-core` intentionally has no `serde` dependency ([ADR-0013](../adr/0013-workspace-dependency-policy.md)), and real boards carry up to `226,990` copper pour vertices (`combined_unit`). Packing tracks, vias, pads, and pour rings into flat `Float32Array`/`Float64Array`/`Uint32Array` buffers inside a thin excluded `crates/pcb-wasm` crate avoids adding `serde` to `pcb-core`, eliminates JS GC churn, and keeps memory well within browser tab limits.
   - The worker pushes throttled watermark/status updates (`16–33 ms`) and sends `FrameSnapshot` binary payloads on demand (caching pours by `pour_revision` so unchanged 227k-vertex pours are never re-transferred).
3. **Board renderer: Choose between Canvas 2D + `Path2D` (fastest to build) or a tiny custom WebGL2 instanced renderer modeled on KiCanvas (best large-board zoom/pan fidelity).**
   - **Canvas 2D + `Path2D`** natively renders `FilledPolygon { outer, holes }` via `ctx.fill(path, "evenodd")` without triangulation and reaches `pcb-ui` visual parity quickly; caching pours and static board layers keeps all 10 fixtures interactive.
   - **Custom WebGL2 (KiCanvas pattern)** uses just two shader pairs (capsule polylines + `earcut`-triangulated polygons) for locked 60–120 fps pan/zoom on `combined_unit` across 100% of desktop/mobile browsers (whereas WebGPU is still not Baseline as of late 2026 due to Linux/Firefox gaps).
   - Avoid **inline SVG** as the live interactive canvas (DOM overhead chokes on `combined_unit`'s ~20k tracks + 227k pour vertices), though `pcb-svg` compiles to WASM as a free "Export SVG" feature.
4. **Web UI shell: TypeScript + Vite 8 + either Svelte 5 (leanest reactivity for 60 Hz scrubber/canvas apps), React 19 (richest IDE/table ecosystem), or Vanilla TS + Web Components / Lit (lowest JS dependency footprint, embeddable inside `pcb-bench`).**
   - Put the Rust/WASM bridge in `crates/pcb-wasm/` under root `[workspace] exclude` (matching `crates/pcb-ui` and `crates/pcb-ui-egui`) so `#[wasm_bindgen]`'s generated `unsafe extern "C-unwind"` glue never collides with `[workspace.lints.rust] unsafe_code = "forbid"` or Linux `cargo-mutants` sweeps, and put the frontend in `web/`.
5. **Hosting:** Pure client-side static site — deploys directly alongside `pcb-bench` on the repository's existing GitHub Pages workflow ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)) with zero backend server, loading bundled fixtures via `fetch()` plus arbitrary local `.kicad_pcb`/`.kicad_pro` files via Drag-and-Drop / `<input type="file">`.

### Architecture Decision Matrix (At a Glance)

| Layer | Best Pragmatic Default ("Fastest to `pcb-ui` Parity") | Best High-Scale CAD Stack | Lowest-Dependency / Embeddable Stack |
| :--- | :--- | :--- | :--- |
| **WASM Worker** | Single-threaded Dedicated Worker (`wasm-bindgen --target web`) | Single-threaded Dedicated Worker (+ optional 4-byte SAB cancel flag on COOP/COEP hosts) | Single-threaded Dedicated Worker (`wasm-bindgen --target web`) |
| **Build Tooling** | `cargo build --target wasm32-unknown-unknown` + `wasm-bindgen-cli` + `wasm-opt` + Vite 8 | Same (or `wasm-bindgen/wasm-pack v0.15.2`) + Vite 8 | Same + Vite 8 (or `esbuild`) |
| **Worker Protocol** | Typed discriminated-union messages + Transferable `ArrayBuffer` geometry; `TimelineStore` in worker | Same (+ optional `Comlink` for RPC calls) | Typed discriminated-union messages + Transferable `ArrayBuffer` |
| **Board Renderer** | HTML5 Canvas 2D (`Path2D` + `evenodd` pours + `f64` camera) + HTML HUD overlay | Custom WebGL2 (KiCanvas 2-shader pattern + `earcutr` in WASM) + HTML/SVG overlay | Canvas 2D (`Path2D`) or Custom WebGL2 (KiCanvas pattern) |
| **Frontend Shell** | TypeScript + **Svelte 5** + Vite 8 | TypeScript + **React 19** (+ Dockview / TanStack Table) + Vite 8 | Vanilla TypeScript + **Web Components / Lit 3** + Vite 8 |
| **Hosting** | GitHub Pages (static, zero headers required) | Cloudflare Pages (static + COOP/COEP) or GitHub Pages | GitHub Pages (can embed directly into `pcb-bench` HTML reports) |

---

## 1. Codebase Audit: `pcb-ui` Feature Baseline & Workspace WASM Readiness

### 1.1 What `pcb-ui` (and `pcb-ui-egui`) Actually Do Today

Both [`crates/pcb-ui`](../../crates/pcb-ui/README.md) (`gpui-kit`) and [`crates/pcb-ui-egui`](../../crates/pcb-ui-egui/README.md) (`eframe`/`egui`) implement the exact same v1 interactive feature set documented in [`docs/designs/gpui_kit_ui.md`](../designs/gpui_kit_ui.md) and [`docs/designs/egui_comparison_ui.md`](../designs/egui_comparison_ui.md). A web frontend achieving full `pcb-ui` parity must cover:

| Area | Implemented v1 Feature Set in `pcb-ui` / `pcb-ui-egui` | Source References |
| :--- | :--- | :--- |
| **Layout (4 docked regions)** | Top toolbar, collapsible error banner, `220 px` left layer sidebar, center clipped `BoardCanvas`, fixed-height `44 px` bottom timeline bar (stationary widths prevent layout jitter while scrubbing). | [`crates/pcb-ui/src/app.rs:483-918`](../../crates/pcb-ui/src/app.rs) |
| **Board & engine controls** | Searchable fixture picker (all 10 boards in [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json), defaulting to `sample_breakout`), 3-way segmented mode switch (`KiCad Reference`, `GridRouter`, `ShapeRouter` — both routers wrapped in `PourPipeline`), `Run` / `Stop` button, `Fit (F)` button, and live status badge (`Idle` / `Stopping...` / `Running` / `Finished` / `Cancelled` / `Error`, active `RoutePhase`, `0.1 s` elapsed timer at 4 Hz, event count). | [`crates/pcb-ui/src/state.rs:10-56,188-233`](../../crates/pcb-ui/src/state.rs), [`crates/pcb-ui/src/app.rs:483-608`](../../crates/pcb-ui/src/app.rs) |
| **Layer & overlay toggles** | Per-copper-layer checkboxes with `pcb_svg::layer_color` swatches (`#ef4444` top, `#3b82f6` bottom, `["#eab308", "#a855f7", "#14b8a6", "#ec4899"]` inner) and `1`–`9` hotkeys, plus 5 structural toggles: `Outline / Cutouts`, `Pads`, `Vias`, `Keepouts`, `Copper Pours`. | [`crates/pcb-ui/src/state.rs:124-184`](../../crates/pcb-ui/src/state.rs), [`crates/pcb-ui/src/app.rs:610-731`](../../crates/pcb-ui/src/app.rs), [`crates/pcb-svg/src/lib.rs:63-98`](../../crates/pcb-svg/src/lib.rs) |
| **2D PCB canvas & z-order** | `f64` nanometer orthographic `Camera` (`+Y` up → screen `+Y` down; zoom clamped to `[1e-8, 1e-2] px/nm`; cursor-anchored zoom; drag/scroll pan; `5%` padded `fit_board`; world-AABB culling). Exact 6-stage z-order: (1) substrate/cutouts/outline, (2) translucent `0x40` pours bottom-to-top, (3) `0x38` keepouts, (4) `0xe6` round-cap tracks bottom-to-top, (5) `0xeb` SMD/THT pads (`Circle`, `Rect`, `Oval`, `RoundRect`, rotated `rotation_mdeg`) + drills, (6) vias (`#e2e8f0` outer, `#0f172a` drill). | [`crates/pcb-ui/src/canvas.rs:22-200,809-1080`](../../crates/pcb-ui/src/canvas.rs), [`crates/pcb-ui-egui/src/canvas.rs:245-523`](../../crates/pcb-ui-egui/src/canvas.rs) |
| **Live timeline & scrubbing** | `TimelineStore` indexed recording (`PhaseStarted`, `IterationStarted`, `NetRouted`, `NetRippedUp`, `LockedCopperAdded`, `PoursUpdated` with worker-side `Arc<FilledZone>` dedup); `<` / `>` step buttons, slider scrubbing, `Live ●` follow-head toggle (`ScrubMode::FollowLive` vs `Pinned(usize)`), `frame / total` monospace counter, on-demand `EventMeta` label + tooltip, keyboard shortcuts (`F`, `Left`, `Right`, `1`–`9`). | [`crates/pcb-trace/src/lib.rs:28-250`](../../crates/pcb-trace/src/lib.rs), [`crates/pcb-ui/src/state.rs:60-120,236-250`](../../crates/pcb-ui/src/state.rs), [`crates/pcb-ui/src/app.rs:733-844`](../../crates/pcb-ui/src/app.rs) |
| **Background execution** | Single persistent worker with 1-slot coalescing mailbox (so at most one routing heap exists in memory), `catch_unwind` panic capture, cooperative cancellation on fixture/mode switch or Stop, and `0 Hz` idle repainting when not routing. | [`crates/pcb-ui/src/platform.rs:149-511`](../../crates/pcb-ui/src/platform.rs) |

**Features explicitly deferred from `pcb-ui` v1** ([`docs/designs/gpui_kit_ui.md:34-42,276-282`](../designs/gpui_kit_ui.md)) that a web frontend can naturally add once v1 parity is met:
- External `.kicad_pcb` + `.kicad_pro` file loading (Drag-and-Drop / file picker).
- On-demand `pcb-drc` execution (not currently linked into `pcb-ui`), clickable DRC violation markers/table, and unrouted ratsnest lines.
- Timed animated Play/Pause timeline replay with configurable playback speed.
- Hover hit-testing, net highlighting, and net/track inspector tooltips.
- Side-by-side comparison (e.g., `GridRouter` vs `ShapeRouter` vs `KiCad Reference` split/diff view) and router config parameter controls.

### 1.2 What `pcb-ui` and `pcb-ui-egui` Already Support on WASM

Before choosing a web-tech frontend, it is worth comparing against compiling the existing Rust UI crates to WASM:
- **`crates/pcb-ui` (`gpui-kit 1.0.0` / `gpui_platform_web`):** Upstream `gpui-kit` supports `wasm32-unknown-unknown` via `gpui_platform_web` + `gpui_renderer_wgpu` (WebGPU / WebGL2), documented in [`.agents/skills/gpui-kit/references/wasm-web.md`](../../.agents/skills/gpui-kit/references/wasm-web.md). However, default features pull `web-threads` (nightly `-Z build-std` + `COOP`/`COEP`), single-threaded mode requires disabling default features and **still cannot block the main thread with a multi-second routing run** (you would still need a separate Web Worker WASM module for routing!), fonts must be embedded into the binary (otherwise `cosmic-text` panics on frame 1), and the empirical `--release` bundle baseline is **`~28 MB` raw (`~7.6 MB` gzip / `~5.6 MB` brotli)** before adding `pcb-*` crates or fonts.
- **`crates/pcb-ui-egui` (`eframe 0.38.1`):** `eframe` natively targets `wasm32-unknown-unknown` with either `glow` (WebGL2) or `wgpu` (WebGPU/WebGL2) ([`emilk/egui` `crates/eframe/Cargo.toml`](https://github.com/emilk/egui/blob/main/crates/eframe/Cargo.toml)), producing smaller binaries than `gpui-kit` (typically a few MB compressed) and already bundling `Apache-2.0` fonts in [`crates/pcb-ui-egui/assets/fonts/`](../../crates/pcb-ui-egui/assets/fonts/LICENSE). Like `gpui-kit`, however, running routing off the UI thread still requires splitting routing into a separate Web Worker WASM module, and the entire UI renders into a single `<canvas>` without native browser DOM, CSS, DevTools inspection, native text selection, or standard web accessibility/components.

### 1.3 Workspace `wasm32-unknown-unknown` Readiness Audit

Local toolchain check (`rustc 1.100.0`, `cargo 1.100.0`) shows only `x86_64-unknown-linux-gnu` installed in this environment, so this readiness audit is based on direct source and `Cargo.toml`/`Cargo.lock` inspection across every workspace crate:

| Crate | ADR-0013 Tier | Runtime External Deps | `wasm32-unknown-unknown` Status | Concrete Blockers / Notes |
| :--- | :---: | :--- | :--- | :--- |
| [`pcb-core`](../../crates/pcb-core/Cargo.toml) | Tier 0 | **None** (`std` only) | **Ready** | Zero external deps, zero `Instant`/`fs`/`thread`. Note: intentionally has no `serde` derive (see §1.4). |
| [`pcb-trace`](../../crates/pcb-trace/Cargo.toml) | Tier 1 | None (`pcb-core` only) | **Ready** | Pure in-memory `HashMap`/`Vec`/`Arc` timeline store. (`std::collections::HashMap` uses a non-panicking seed on `wasm32-unknown-unknown`.) |
| [`pcb-drc`](../../crates/pcb-drc/Cargo.toml) | Tier 1 | `rustc-hash` | **Ready** | Pure geometric checks & spatial AABB trees; zero `Instant`, `fs`, or threads. |
| [`pcb-svg`](../../crates/pcb-svg/Cargo.toml) | Tier 1 | None (`pcb-core`, `pcb-drc`) | **Ready** | Pure `String` SVG emitter + `layer_color` palette; usable in WASM for instant SVG export. |
| [`pcb-io`](../../crates/pcb-io/Cargo.toml) | Tier 2 | `serde`, `serde_json`, `thiserror`, `winnow` | **Ready (for string API)** | `parse_kicad_pcb_str(pcb_src, kicad_pro_json, options)` ([`crates/pcb-io/src/kicad.rs:246`](../../crates/pcb-io/src/kicad.rs)) is 100% filesystem-free. `load_kicad_pcb_file` (`std::fs`) compiles on `wasm32-unknown-unknown` (returning `Err(Unsupported)` if called) and is simply unused in WASM. |
| [`pcb-router-grid`](../../crates/pcb-router-grid/Cargo.toml) | Tier 1 | **None** (`pcb-core` only) | **Blocked by `Instant::now()`** | 5 `std::time::Instant::now()` calls ([`lib.rs:116,122`](../../crates/pcb-router-grid/src/lib.rs), [`astar.rs:395,596,615`](../../crates/pcb-router-grid/src/astar.rs)) — **100% telemetry-only**. Single-threaded (no `rayon`). |
| [`pcb-router-shape`](../../crates/pcb-router-shape/Cargo.toml) | Tier 1 | `rustc-hash` | **Blocked by `Instant::now()`** | 5 `std::time::Instant::now()` calls ([`engine.rs:268,273,282,717,1113`](../../crates/pcb-router-shape/src/engine.rs)) — **100% telemetry-only**. Single-threaded (no `rayon`). |
| [`pcb-pour`](../../crates/pcb-pour/Cargo.toml) | Tier 2 | `i_overlay`, `rayon`, `rustc-hash`, `serde`, `thiserror` | **Blocked by `Instant::now()`** | 11 `std::time::Instant::now()` calls ([`pipeline.rs:394,410,453,477,499,725,887,890,899,911,980`](../../crates/pcb-pour/src/pipeline.rs)) — **100% telemetry-only**. `i_overlay 9.5.0` is `no_std + alloc` with `default = []` (no `rayon`). `pcb-pour`'s own `rayon` calls are already bypassed outside a caller pool (see §1.4). |
| [`pcb-harness`](../../crates/pcb-harness/Cargo.toml) | Tier 2 | `rayon`, `serde`, `serde_json` | **Not needed in WASM** | Uses `std::fs`, `std::env`, `Instant`, and `rayon::ThreadPoolBuilder` for CLI/test suites; a web app fetches fixture text directly and calls `pcb_io::parse_kicad_pcb_str`. |

### 1.4 Five Specific Codebase Friction Points & Clean Fixes

1. **`std::time::Instant::now()` (21 telemetry sites across 3 crates):**
   - On `wasm32-unknown-unknown`, Rust's `std::time::Instant::now()` compiles but **panics unconditionally at runtime** (`time not implemented on this platform`).
   - Because all 21 sites only populate `RouteStats::elapsed_ms`, `PhaseTiming::elapsed_ms`, and `ns/pop` (no algorithmic timeouts or deadlines exist in `pcb-router-grid`, `pcb-router-shape`, or `pcb-pour`), there are two clean options:
     - **Option A — Tiny zero-dependency `Instant` wrapper in `pcb-core` (or per-crate helper) returning `Duration::ZERO` on `wasm32`:** Preserves [ADR-0013](../adr/0013-workspace-dependency-policy.md)'s strict Tier 0/1 zero-dependency policy (no `wasm-bindgen`/`js-sys` pulled into `pcb-core`, `pcb-router-grid`, or `pcb-router-shape`). The Web Worker measures overall and per-phase wall-clock timing in JS via `performance.now()`.
     - **Option B — `web-time` (`v1.1.0`, `Apache-2.0`, [daxpedda/web-time](https://github.com/daxpedda/web-time)) behind `[target.'cfg(target_arch = "wasm32")'.dependencies]`:** Populates accurate sub-millisecond `RouteStats::elapsed_ms` / `PhaseTiming` inside WASM via `performance.now()`, with zero impact on native builds. Note that `web-time` pulls `wasm-bindgen` + `js-sys` *only* on `wasm32` targets, so enabling it in `pcb-router-grid` / `pcb-router-shape` would warrant a minor ADR-0013 note confirming target-gated WASM clock deps are exempt from native Tier 1 rules (or keeping `RouteStats` timing zeroed on WASM via Option A and measuring phase durations in `crates/pcb-wasm`'s `RouteObserver` via `web-time`!). Measuring phase durations inside `crates/pcb-wasm`'s `RouteObserver` gives real phase timings on WASM **with zero new deps in any Tier 0/1/2 workspace crate**.

2. **`rayon` in `pcb-pour`:**
   - `pcb-pour` (`crates/pcb-pour/Cargo.toml:12`) depends on `rayon = "1"` (`1.12.0` in `Cargo.lock`).
   - Crucially, `pcb-pour` **already guards every `par_iter()`** behind `should_parallelize(work_items)` → `use_caller_rayon_pool()` ([`crates/pcb-pour/src/lib.rs:103-112`](../../crates/pcb-pour/src/lib.rs)), which checks `rayon::current_thread_index().is_some() && rayon::current_num_threads() > 1`. Outside a multi-threaded caller pool, `current_thread_index()` returns `None` without ever initializing Rayon's global thread pool, so `pcb-pour` runs strictly serially.
   - Upstream `rayon-core` ([`rayon-rs/rayon` `rayon-core/src/registry.rs:214-224`](https://github.com/rayon-rs/rayon/blob/main/rayon-core/src/registry.rs)) also compiles on `wasm32-unknown-unknown` and falls back to a 1-thread current-thread pool if thread spawning returns `io::ErrorKind::Unsupported`.
   - Even better: optionally gating `rayon` behind a default-enabled Cargo feature `parallel = ["dep:rayon"]` in `pcb-pour` allows `crates/pcb-wasm` to disable `parallel` (`default-features = false`), eliminating `rayon`, `rayon-core`, and `crossbeam-deque` from the `.wasm` binary completely for smaller bundle size and faster compile times.

3. **`[workspace.lints.rust] unsafe_code = "forbid"` vs. `#[wasm_bindgen]`:**
   - Root [`Cargo.toml:40`](../../Cargo.toml) enforces `unsafe_code = "forbid"` across all workspace members, and [ADR-0013](../adr/0013-workspace-dependency-policy.md) forbids external proc-macros from emitting `unsafe` into workspace crate code.
   - Inspecting [`wasm-bindgen/wasm-bindgen` `crates/macro-support/src/codegen.rs`](https://github.com/wasm-bindgen/wasm-bindgen/blob/main/crates/macro-support/src/codegen.rs) (lines 572, 816, 889, 947, 1494, 4320) confirms that `#[wasm_bindgen]` expands directly into `pub unsafe extern "C-unwind" fn` shims inside the annotated crate (and Rust 2024 requires `unsafe extern "C"` blocks for JS imports). Under `unsafe_code = "forbid"`, that fails to compile because `forbid` cannot be overridden.
   - **Clean solution (already established in this repo):** Place the thin WASM bridge in `crates/pcb-wasm/` under root `[workspace] exclude = ["crates/pcb-ui", "crates/pcb-ui-egui", "crates/pcb-wasm"]` with its own committed `Cargo.lock`. Every core workspace crate (`pcb-core` through `pcb-pour`) stays `unsafe_code = "forbid"` with zero `wasm-bindgen` dependencies, while `crates/pcb-wasm` keeps all business logic safe and confines `#[wasm_bindgen]` FFI exports to a tiny `src/lib.rs` wrapper (using `unsafe_code = "deny"` with scoped `#[allow(unsafe_code)]` only on the macro-annotated FFI shim module, or auditing zero hand-written `unsafe`).

4. **Serialization boundary (`pcb-core` has no `serde`):**
   - Because `pcb-core` is Tier 0 (strictly zero runtime deps per [ADR-0013](../adr/0013-workspace-dependency-policy.md)), `Board`, `RoutingSolution`, `Track`, `Via`, `FilledZone`, and `RouteEvent` do not implement `serde::Serialize`.
   - This turns out to be a **blessing in disguise** for a WASM bridge: as analyzed in §2.4, passing large PCB geometry via JSON or `serde-wasm-bindgen` is slow and GC-heavy anyway. Writing a small (~150-line) flat typed-array encoder in `crates/pcb-wasm` reads `pcb_core` structs directly into contiguous `Float32Array`/`Float64Array`/`Uint32Array` buffers without touching `pcb-core` or maintaining duplicate `#[derive(Serialize)]` geometry structs.

5. **Memory footprint vs. WASM32 limits:**
   - WebAssembly (`wasm32-unknown-unknown`) uses 32-bit linear memory with a **4 GiB hard ceiling** (and practical browser tab stability limits of ~1–2 GiB on Safari/mobile and ~2–4 GiB on desktop Chrome/Firefox).
   - From [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json) and [`docs/designs/gpui_kit_ui.md:261`](../designs/gpui_kit_ui.md):
     - Largest fixture `combined_unit` (`13 MiB` `.kicad_pcb`, 4 layers, 564 footprints, 312 nets, `226,990` reference pour vertices): `GridRouter` budget is `max_heap_mib: 512`, `ShapeRouter` budget is `max_heap_mib: 96`, and `TimelineStore` budget is `< 64 MiB`.
     - Second largest `drum_sequencer` (`7.6 MiB` `.kicad_pcb`, 2 layers, 264 footprints, 188 nets, `146,127` pour vertices): `ShapeRouter` budget is `max_heap_mib: 64`.
   - **Implication:** `ShapeRouter` runs on every fixture in `< 200 MiB` total linear memory; `GridRouter` on `combined_unit` peaks around `~600–700 MiB` (safe on desktop browsers, tight on mobile Safari). Because WASM32 linear memory **never shrinks back to the OS** once grown until the Web Worker is terminated, terminating/respawning the worker on fixture switch (or hard Cancel) also doubles as a reliable way to reclaim `combined_unit`'s peak heap!

---

## 2. WASM + Web Worker Execution Options

### 2.1 Execution Model: Single-Threaded Worker vs. Multithreaded Rayon Pool

| Dimension | Option 2A: Single-Threaded Dedicated Web Worker | Option 2B: Multithreaded Worker Pool (`wasm-bindgen-rayon`) |
| :--- | :--- | :--- |
| **Rust Toolchain** | **Stable Rust** (`rustc 1.100+`, `wasm32-unknown-unknown`) | **Pinned Nightly Rust** + `rust-src` + `-Z build-std=panic_abort,std` ([`wasm-bindgen-rayon` README](https://github.com/RReverser/wasm-bindgen-rayon/blob/main/README.md)) |
| **Compiler / Linker Flags** | Standard `--release` (optional `simd128` if desired) | `-C target-feature=+atomics,+bulk-memory -C link-arg=--shared-memory -C link-arg=--import-memory -C link-arg=--max-memory=...` + TLS exports |
| **Required HTTP Headers** | **None** — works on any static host, `file://`/localhost, iframes, and **GitHub Pages** | **`Cross-Origin-Opener-Policy: same-origin`** + **`Cross-Origin-Embedder-Policy: require-corp` (or `credentialless`)** ([MDN COOP](https://developer.mozilla.org/en-US/docs/Web/HTTP/Reference/Headers/Cross-Origin-Opener-Policy), [MDN COEP](https://developer.mozilla.org/en-US/docs/Web/HTTP/Reference/Headers/Cross-Origin-Embedder-Policy)) |
| **GitHub Pages Compatibility** | **Native (zero workarounds)** | **No native custom headers.** Requires [`coi-serviceworker`](https://github.com/gzuidhof/coi-serviceworker) hack (forces reload on first visit, breaks in private/restricted SW contexts, unmaintained since Dec 2023) or switching to Cloudflare Pages / Netlify. |
| **Actual Speedup for `pcb-router-rs`** | Baseline (`1×` single-core WASM, typically `~0.6–0.9×` native single-core speed on modern V8/SpiderMonkey/JSC). | **Zero speedup on `GridRouter` and `ShapeRouter`** (neither uses `rayon`!). Speedup applies **only** to `pcb-pour` (2–4 layers in `filler.rs` + per-net dead-copper pruning in `connectivity.rs`), and only if the worker creates a Rayon pool. |
| **Cancellation** | **Hard cancel:** `worker.terminate()` + respawn (`~10–30 ms`, reclaims full WASM linear memory, works everywhere).<br>**Cooperative cancel (optional):** 4-byte `SharedArrayBuffer` `Int32Array` flag checked in `RouteObserver::is_cancelled()` (only if COOP/COEP headers are present). | Cooperative cancel via `AtomicBool` in shared WASM memory (cannot safely `terminate()` one worker without tearing down the entire pool). |

**Verdict:** **Option 2A (Single-Threaded Dedicated Web Worker)** is the clear winner. Neither routing engine is parallelized across threads today, so `wasm-bindgen-rayon` adds nightly toolchain fragility, `build-std` CI overhead, and COOP/COEP hosting friction for almost no wall-clock gain. Notice a subtle middle ground: if you host on Cloudflare Pages (or set `COOP`/`COEP` headers in Vite dev server), you can still run **stable single-threaded WASM** while passing a single 4-byte `SharedArrayBuffer` from JS to the worker so `RouteObserver::is_cancelled()` checks `Atomics.load(cancelBuf, 0) !== 0` — giving instant cooperative cancellation without nightly Rust or `wasm-bindgen-rayon`! And on hosts without `window.crossOriginIsolated`, the UI automatically falls back to `worker.terminate()` + respawn.

> **Important browser concurrency caveat:** Inside a single-threaded Dedicated Web Worker, a synchronous call into WASM (`pipeline.route_observed(...)`) occupies the worker's JS event loop until it returns. That means `self.onmessage` **cannot fire** while routing is running! Therefore:
> - Outbound streaming (`postMessage` from inside `RouteObserver::on_event` via a JS callback) **works immediately and delivers live progress to the main thread** even while the worker is busy in Rust.
> - Inbound `cancel` messages **will sit queued** until routing finishes unless you cancel via either (a) `worker.terminate()` from the main thread (always works, immediate) or (b) a `SharedArrayBuffer` `Int32Array` flag read via `Atomics.load` inside `RouteObserver::is_cancelled()` (immediate, cooperative, requires `crossOriginIsolated`).
> - An alternative without SAB or `terminate()` is **chunked/cooperative yielding** (returning to JS every N nets via `setTimeout(0)`), but that would require refactoring `GridRouter`/`ShapeRouter`/`PourPipeline` into resumable state machines — unnecessary complexity when `worker.terminate()` + fast board re-parse (or SAB flag) works with the existing synchronous `SeededRouter::route_seeded_observed` trait untouched.

### 2.2 Build & Bundling Tooling (Current 2026 Status)

The Rust/WASM build ecosystem underwent a notable stewardship transition in 2025–2026:
- **Stewardship status of `wasm-pack`:** GitHub archived the legacy [`rustwasm`](https://github.com/rustwasm) organization on `2025-08-25` (including `rustwasm/wasm-pack-template`). However, `wasm-pack` itself was **not** abandoned — after community maintenance (`drager/wasm-pack`), it moved under the active [`wasm-bindgen`](https://github.com/wasm-bindgen) organization at [**`wasm-bindgen/wasm-pack`**](https://github.com/wasm-bindgen/wasm-pack), which released **`v0.15.2` on `2026-12-16`**. Meanwhile, [**`wasm-bindgen/wasm-bindgen`**](https://github.com/wasm-bindgen/wasm-bindgen) is actively maintained at **`0.2.131` (`2026-12-24`)**.
- **Option T1 — Direct `cargo build` + `wasm-bindgen-cli` + `wasm-opt` (Recommended for CI clarity):**
  ```bash
  cargo build --manifest-path crates/pcb-wasm/Cargo.toml \
    --target wasm32-unknown-unknown --release
  wasm-bindgen --target web --out-dir web/src/wasm-pkg \
    crates/pcb-wasm/target/wasm32-unknown-unknown/release/pcb_wasm.wasm
  wasm-opt -O3 web/src/wasm-pkg/pcb_wasm_bg.wasm -o web/src/wasm-pkg/pcb_wasm_bg.wasm
  ```
  - **Pros:** Zero wrapper magic; matches the exact flow already verified in [`.agents/skills/gpui-kit/references/wasm-web.md:94-103`](../../.agents/skills/gpui-kit/references/wasm-web.md); guarantees `wasm-bindgen-cli` matches `crates/pcb-wasm/Cargo.lock` explicitly; works seamlessly with Vite 8.
  - **Cons:** 3 commands in a `scripts/build-wasm.sh` or `package.json` script instead of 1.
- **Option T2 — `wasm-pack build --target web --release` (`wasm-bindgen/wasm-pack v0.15.2`):**
  - **Pros:** Single command that auto-downloads matching `wasm-bindgen-cli` and `wasm-opt` and emits `package.json` + `.d.ts` bindings.
  - **Cons:** Adds a CLI dependency whose auto-download behavior can surprise air-gapped or strictly pinned CI pipelines.
- **Vite 8 (`v8.4.6`) Worker & WASM Integration:**
  - Vite 8 natively supports both standard module workers (`new Worker(new URL('./router.worker.ts', import.meta.url), { type: 'module' })`) and direct WebAssembly ES Module imports (`import { ... } from './mod.wasm'`) per [`vitejs/vite` `docs/guide/features.md`](https://github.com/vitejs/vite/blob/main/docs/guide/features.md) (meaning `Menci/vite-plugin-wasm` is no longer needed in Vite 8!).
  - **Critical Worker + Top-Level `await` Pitfall:** Direct `.wasm` ESM imports (and `wasm-bindgen --target bundler`) use top-level `await`. As documented in [`Menci/vite-plugin-wasm#76`](https://github.com/Menci/vite-plugin-wasm/issues/76), top-level `await` inside a Web Worker delays registering `self.onmessage`, causing early messages sent right after `new Worker(...)` to be silently dropped. Using **`wasm-bindgen --target web`** with an explicit `import init from '../wasm-pkg/pcb_wasm.js'; import wasmUrl from '../wasm-pkg/pcb_wasm_bg.wasm?url';` inside the worker lets you register `self.onmessage` synchronously (or emit a `{ type: 'ready' }` handshake after `await init(wasmUrl)`) and works identically in Vite dev and production builds with zero Vite WASM plugins.

### 2.3 Where `TimelineStore` Lives & Worker-to-UI Streaming Architecture

A key design choice is whether `pcb_trace::TimelineStore` lives in the Worker (WASM) or gets mirrored into JavaScript on the main thread:

```text
┌─────────────────── Main Thread (Web UI) ────────────────────┐
│  App Shell (Svelte / React / Lit) + BoardCanvas (2D/WebGL2) │
│  • Holds: BoardRenderData (static pads/outline/keepouts),   │
│           ActiveFrameBuffers (current frame tracks/vias),   │
│           PourGeometryCache (keyed by pour_revision),       │
│           ScrubMode, LayerVisibility, EventMeta cache       │
└───────────────┬─────────────────────────────▲───────────────┘
   Commands     │ postMessage                 │ postMessage + Transferable ArrayBuffers
   (loadBoard,  │ (+ optional 4B SAB cancel)  │ (boardLoaded, tick/watermark, frameData,
    startRun,   │                             │  runComplete, drcReport, svgExport)
    getFrame,   │                             │
    runDrc)     ▼                             │
┌───────────────┴── Dedicated Web Worker (WASM) ──────────────┐
│  crates/pcb-wasm (pcb-core, pcb-io, pcb-pour, pcb-router-*, │
│                   pcb-trace, pcb-drc, pcb-svg)              │
│  • Owns: Board, Reference RoutingSolution, TimelineStore    │
│  • RouteObserver::on_event:                                 │
│      1. Dedup pours (Arc<FilledZone>), push to TimelineStore│
│      2. Every >=16–33ms (or on phase/pour change):          │
│         pack latest status/meta (+ active frame if live)    │
│         into flat TypedArrays and postMessage(..., [bufs])  │
│  • getFrame(idx): TimelineStore::frame_at(idx) (<100 µs)    │
│      → packs tracks/vias (and pours ONLY if rev changed)    │
└─────────────────────────────────────────────────────────────┘
```

Keeping `TimelineStore` inside WASM linear memory in the Worker has three huge wins:
1. **Zero duplicate history in JS heap:** `TimelineStore`'s per-net `Arc<NetCopper>` and per-zone `Arc<FilledZone>` sharing (`< 64 MiB` on `combined_unit`) works unmodified.
2. **Throttled live updates:** Even if a router emits 500 `NetRouted` events per second, the worker only transfers a frame snapshot to the UI at `30–60 Hz` (or when `FollowLive` is active), matching `pcb-ui`'s watermark model (`crates/pcb-ui/src/app.rs:30,329-341`).
3. **Pour revision caching:** `FrameSnapshot::pour_revision` ([`crates/pcb-trace/src/lib.rs:69`](../../crates/pcb-trace/src/lib.rs)) only increments on `PoursUpdated`. The UI tracks `lastPourRevision` and the worker omits the `226,990`-vertex pour buffers on every track-only frame, sending pours only when `pour_revision` changes!

### 2.4 Wire Serialization & RPC Options

| Option | Mechanism | Bandwidth / CPU on `combined_unit` | Best Fit |
| :--- | :--- | :--- | :--- |
| **Option P1: JSON / `serde-wasm-bindgen` (`0.6.5`)** | `serde_json::to_string` or `serde-wasm-bindgen` JS objects over `postMessage` | **Poor for geometry, fine for metadata.** Serializing `19,642` tracks + `226,990` pour vertices as JS objects allocates hundreds of thousands of heap objects, stalls GC on the main thread, and forces adding `serde` DTOs for every `pcb-core` type. | Small control messages (`RunStatus`, `EventMeta`, layer list, net names, `DrcReport` diagnostics). |
| **Option P2: Compact Binary + Transferable `ArrayBuffer` (Recommended)** | Pack geometry into flat TypedArrays in `crates/pcb-wasm`, transfer ownership zero-copy via `postMessage(msg, [buf])` | **Excellent.** Exact footprint on `combined_unit`: `19,642` tracks × 6 `f32`/`u32` (relative to board origin in `mm` or `f64` nm) ≈ **`470 KB`**; `226,990` pour vertices × 2 `f32` ≈ **`1.8 MB`** — zero-copy transferred in `< 0.1 ms` with zero JS object GC! Directly feeds WebGL2 `gl.bufferData` or Canvas 2D loops. | **All board geometry** (pads, keepouts, tracks, vias, pour rings / earcut meshes). Also avoids adding `serde` to `pcb-core`. |
| **Option P3: `SharedArrayBuffer` Ring Buffer + `Atomics`** | Lock-free ring buffer in shared memory + atomic cancel flag | Zero-copy streaming without `postMessage`, plus sub-millisecond cooperative cancel. | Overkill for a full event ring buffer (adds COOP/COEP dependency & complex memory management); **only the 4-byte `Int32Array` cancel flag** is worth considering as an optional progressive enhancement when `crossOriginIsolated === true`. |

**Typed RPC Ergonomics:**
- **Plain TypeScript discriminated unions** (`WorkerRequest` / `WorkerResponse` + typed wrapper class): Zero runtime dependencies, explicit control over `Transferable[]` lists and streaming event subscriptions, trivial to debug in DevTools.
- **[`Comlink`](https://github.com/GoogleChromeLabs/comlink) (`v4.4.2`, `Apache-2.0`, ~1.1 KB gzipped):** Turns worker methods into `async` RPC calls via JS `Proxy`, supporting `Comlink.transfer(val, [buf])` and `Comlink.proxy(callback)`. Convenient if you expose many request/response endpoints (`loadBoard`, `getFrame`, `runDrc`, `exportSvg`), though slightly less transparent for high-frequency streaming callbacks than a 60-line typed `postMessage` dispatcher.

---

## 3. Board Canvas / 2D PCB Rendering Options

### 3.1 Real-World Geometry Budget in `pcb-router-rs`

Any renderer must smoothly pan, zoom (`[1e-8, 1e-2] px/nm` — 6 orders of magnitude!), toggle layers, and scrub frames across all 10 fixtures ([`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json), [`docs/research/kicad-filled-zones.md:40-56`](kicad-filled-zones.md)):
- **Small/Medium (`sample_breakout`, `drum_sequencer_riser`, `envelope_follower`, `kick_drum`):** 10–99 footprints, 11–52 nets, `4`–`23,675` pour vertices.
- **Large (`drum_sequencer`):** 2 layers, 264 footprints, 188 nets, `146,127` pour vertices (single `B.Cu` polygon reaches **`65,983` vertices**!), plus `1,075` teardrop zones.
- **Stress test (`combined_unit`):** 4 copper layers, 564 footprints, 312 nets, **`19,642` tracks**, `1,500+` pads, hundreds of vias, **`226,990` pour vertices** across `116` filled polygons (max single polygon **`54,471` vertices**).
- **Geometric subtleties:**
  - `FilledPolygon { outer, holes }` ([`crates/pcb-core/src/solution.rs:98-103`](../../crates/pcb-core/src/solution.rs)) uses explicit hole rings for in-repo pours and KiCad Keyhole Seams for reference pours.
  - `PadShape` has 4 variants (`Circle`, `Rect`, `Oval`, `RoundRect`) with arbitrary `rotation_mdeg` (`1/1000°`) plus optional drill holes.
  - Exact nanometer coordinates (`i64`) can be large if unnormalized; `f64` subtraction from camera origin before `f32` GPU upload (or board-origin-relative `mm` in `f32`, which preserves `< 0.03 µm` precision across a `300 mm` board) avoids jitter at high zoom.

### 3.2 Rendering Stack Comparison

| Option | Technology | Pour Holes Handling | `combined_unit` Pan/Zoom Performance | Implementation Complexity | Browser Support (Dec 2026) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **3A: HTML5 Canvas 2D + `Path2D`** | `CanvasRenderingContext2D` (+ optional `OffscreenCanvas` in worker) | **Native!** Add outer + hole subpaths to `Path2D` and call `ctx.fill(path, "evenodd")` — **zero triangulation needed**. | Good with caching (`Path2D` per pour zone + world-AABB culling + offscreen layer cache during pan/zoom gestures); raw uncached redraw of 20k tracks + 227k pour vertices can hit `15–40 ms` on high-DPR displays. | **Low** (~300–500 LOC TS) | **100%** (Baseline; `OffscreenCanvas` Baseline since Mar 2023 per [MDN](https://developer.mozilla.org/en-US/docs/Web/API/OffscreenCanvas/OffscreenCanvas)) |
| **3B: Custom Lightweight WebGL2 (KiCanvas Pattern)** | Raw `WebGL2RenderingContext` + 2–3 shaders + `earcutr` (in WASM) or [`mapbox/earcut`](https://github.com/mapbox/earcut) (`v3.3.0`) | Triangulate `outer + holes` once per `pour_revision` (reusing `earcutr` logic already proven in `pcb-ui`/`pcb-ui-egui`!). | **Locked 60–120 fps** even at full `combined_unit` scale & arbitrary zoom; per-layer FBOs eliminate same-layer alpha double-blending cleanly. | **Medium** (~700–1,200 LOC TS + ~150 LOC GLSL) | **~98%+** (Ubiquitous desktop & mobile) |
| **3C: PixiJS v8 (`v8.24.0`, MIT)** | WebGPU + WebGL2 + Canvas2D abstraction ([`pixijs/pixijs`](https://github.com/pixijs/pixijs)) | `Graphics` (`cut()` holes) or pre-triangulated `MeshGeometry`. | High if using custom `MeshGeometry` / batched buffers; slower if creating 20k individual `Graphics` scene-graph nodes. Adds ~150–250 KB JS bundle. | **Medium-Low** (higher initial convenience, more library API surface) | **~99%** (Auto-fallback WebGPU → WebGL2 → Canvas) |
| **3D: Raw WebGPU** | W3C WebGPU API + WGSL shaders | Pre-triangulated vertex/index buffers or compute tessellation. | **Locked 120+ fps** with instanced capsules & compute culling. | **High** (~1,000+ LOC TS + WGSL) | **Not yet Baseline (~88.5%)** — Chrome 113+, Safari 26 (Sep 2025), Firefox 141 Win / 147 Apple Silicon (Jan 2026), but still missing Firefox Linux/Intel Mac/Android & non-Gen12 Linux Chrome ([MDN WebGPU](https://developer.mozilla.org/en-US/docs/Web/API/WebGPU_API)). |
| **3E: Inline SVG (reusing `pcb-svg`)** | `pcb_svg::render_board_svg` injected into DOM | Already implemented (`fill-rule="evenodd"` in [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs)) | **Fails interactively on large boards:** `combined_unit` generates 20k+ DOM elements and 227k path vertices; DOM parse + style/layout stalls scrubbing & zoom. | **Trivial** (already built) | **100%** (Keep as an **Export SVG** feature, not the live viewport!) |
| **3F: Hybrid (Recommended)** | **3A (Canvas 2D) or 3B (WebGL2)** for copper/board + lightweight **HTML/SVG overlay** for HUD, rulers, DRC markers, hover tooltips | Handled by Canvas 2D / WebGL2 layer | **Best of both worlds:** crisp GPU/Canvas copper rendering + sharp DOM text, accessible clickable DRC callouts, and zero-cost hover highlights. | **Low–Medium** | **100%** |

### 3.3 Real-World Precedent: How KiCanvas (`theacodes/kicanvas`) Renders KiCad PCBs

Inspecting [`theacodes/kicanvas`](https://github.com/theacodes/kicanvas) directly confirms what works in production for browser-based KiCad board viewers:
- **Dual renderer abstraction (`src/graphics/`):** Ships both `WebGL2Renderer` (`src/graphics/webgl/renderer.ts`) and `Canvas2DRenderer` (`src/graphics/canvas2d.ts`) behind a shared `Renderer` interface.
- **Minimal shader surface (`src/graphics/webgl/`):** Renders an entire KiCad PCB with **only two shader pairs** (`polygon.{vert,frag}.glsl` + `polyline.{vert,frag}.glsl`) and a write-once `PrimitiveSet` tessellator (`src/graphics/webgl/vector.ts`) that converts polylines and circles into GPU quads and triangulates filled zones with `earcut`.
- **Per-layer compositing:** Draws each copper layer to its own layer target with depth testing so overlapping tracks, pads, and pours on the *same* layer render at uniform opacity without dark alpha-overlap seams, then composites layers in z-order.
- **Takeaway for `pcb-router-rs`:** You can start with **Canvas 2D + `Path2D`** (getting a working viewer in days with zero shaders and native `evenodd` pour holes) behind a clean `BoardRenderer` TypeScript interface, and swap in a **KiCanvas-style 2-shader WebGL2 backend** later if `combined_unit` pan/zoom profiling warrants it — reusing the exact same binary `ArrayBuffer` worker protocol (adding optional `earcutr` triangulation in `crates/pcb-wasm` only when the WebGL2 backend is active).

---

## 4. Web Tech Frontend Shell / Framework Options

The UI chrome around the canvas is compact and well-defined (toolbar, layer sidebar, timeline bar, optional DRC/metrics drawer, file dropzone), with one specific performance requirement: **high-frequency live progress updates (`30–60 Hz` event counts, slider position, hover coordinates) must not trigger unnecessary DOM thrashing or canvas re-creation.**

### 4.1 Web Framework Comparison

| Option | Latest Version / License (Dec 2026) | Reactivity & Bundle Footprint | Canvas / Worker Ergonomics | Ecosystem for CAD/IDE Chrome | Fit for `pcb-router-rs` |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **4A: TypeScript + Svelte 5 + Vite 8** | `svelte@5.63.0` (`MIT`), `vite@8.4.6` (`MIT`) | Fine-grained runes (`$state`, `$derived`); ~3–5 KB runtime, no VDOM diffing. | **Superb:** imperative canvas & worker instances live cleanly in plain TS modules or `$effect` hooks with zero React ref/closure/dependency-array friction. | Good (Bits UI, Melt UI, Tailwind, PaneForge; smaller than React's). | **Best balance** of speed, tiny bundle, clean code, and zero-overhead 60 Hz scrubber updates. |
| **4B: TypeScript + React 19 + Vite 8** | `react@19.3.1` (`MIT`), `vite@8.4.6` (`MIT`) | VDOM (+ React Compiler auto-memoization); ~42 KB runtime. | Good once you isolate high-frequency canvas state outside React state (e.g., imperative canvas controller + Zustand/external store for toolbar/scrubber). | **Unmatched:** Dockview / Allotment split panes, Radix UI / shadcn/ui, TanStack Table (great for DRC/net/metrics tables), widest familiarity. | **Best choice** if you plan to grow into a multi-pane IDE (dockable DRC tables, side-by-side router diffing, parameter panels). |
| **4C: Vanilla TypeScript + Web Components / Lit 3 + Vite 8** | `lit` (`BSD-3-Clause`) or zero-dep custom elements (KiCanvas style) | Minimal (~5 KB for Lit; `0 KB` for KiCanvas-style custom elements). | Direct DOM + imperative canvas ownership; zero framework abstractions between pointer events and canvas. | Smallest off-the-shelf widget ecosystem (you build your own splitters/dropdowns/sliders). | **Best match** for `pcb-router-rs`'s low-dependency culture — and naturally packages as an embeddable `<pcb-viewer>` custom element (e.g. inside `pcb-bench` HTML pages!). |
| **4D: TypeScript + SolidJS + Vite 8** | `@solidjs/web@2.0.6` (`MIT`) | Fine-grained signals, JSX syntax, no VDOM, tiny runtime. | Excellent imperative canvas integration with JSX ergonomics. | Smaller ecosystem than React/Svelte. | Strong alternative to Svelte 5 if you prefer JSX over `.svelte` single-file components. |

### 4.2 Contrast: Web-Tech Frontend vs. Rust-Compiled Web UIs

| Approach | Examples | Pros | Trade-offs vs. TypeScript Web Shell + WASM Worker |
| :--- | :--- | :--- | :--- |
| **TypeScript Web Shell + Rust WASM Worker** | Svelte 5 / React 19 / Lit + `crates/pcb-wasm` | Native DOM/CSS/accessibility/DevTools; sub-second Vite HMR; ~1–2 MB compressed router-only `.wasm` (no GUI/font/wgpu runtime inside WASM); clean worker isolation; rich web component/table ecosystem; works in 100% of browsers (Canvas 2D / WebGL2). | Introduces a `web/` TypeScript/Node toolchain alongside Cargo and a small binary wire protocol between JS and Rust. |
| **Canvas-Rendered Rust GUI on WASM** | Existing [`crates/pcb-ui`](../../crates/pcb-ui/README.md) (`gpui-kit`) or [`crates/pcb-ui-egui`](../../crates/pcb-ui-egui/README.md) (`eframe`) | 100% Rust, shares `state.rs` / `scene.rs` / `canvas.rs` with native macOS desktop app. | **Large WASM binaries** (`gpui-kit`: `~28 MB` raw / `~5.6 MB` brotli baseline + embedded fonts); **still requires a separate Web Worker WASM binary** for non-blocking routing; non-DOM canvas chrome lacks native text selection, browser DevTools inspection, and CSS layout polish; `gpui_platform_web` relies on WebGPU/WebGL2 `wgpu` shader startup. |
| **Rust-to-DOM WASM Frameworks** | [`Leptos`](https://github.com/leptos-rs/leptos) (`v0.8.23`, `MIT`), [`Dioxus`](https://github.com/DioxusLabs/dioxus) (`v0.7.12`, `Apache-2.0`) | Single language (Rust), compiles UI to real HTML DOM. | Still requires JS/Worker boundary + `web-sys` boilerplate for Canvas 2D / WebGL2 rendering; slower Rust compile-refresh loop than Vite HMR; heavier WASM UI bundle; smaller UI widget ecosystem than React/Svelte. |

---

## 5. Hosting, File I/O, Packaging & Repository Integration

### 5.1 Static Hosting (Zero Backend Required)

Because KiCad parsing (`pcb-io`), routing (`pcb-router-grid`, `pcb-router-shape`), copper pouring (`pcb-pour`), DRC (`pcb-drc`), and SVG generation (`pcb-svg`) all run 100% client-side inside the WASM Web Worker, the entire app is a **pure static bundle**:
- **GitHub Pages (zero new infra):** [`.github/workflows/pages.yml`](../../.github/workflows/pages.yml) already builds and publishes `pcb-bench` to GitHub Pages. A single-threaded WASM worker needs **no custom HTTP headers**, so the interactive viewer can live at `/viewer/` right alongside the static benchmark reports (and even accept `?fixture=combined_unit` deep links directly from benchmark rows!).
- **Cloudflare Pages / Netlify (if `SharedArrayBuffer` cooperative cancellation is wanted):** Supports a `_headers` file setting `Cross-Origin-Opener-Policy: same-origin` and `Cross-Origin-Embedder-Policy: credentialless` (or `require-corp`) cleanly without service-worker hacks.
- **Local development:** `vite dev` serves both the frontend and `fixtures/kicad/` locally with optional `COOP`/`COEP` headers in `vite.config.ts`.

### 5.2 Board & Fixture Loading Options

1. **Bundled / On-Demand Static Fixtures:** Copy or symlink `fixtures/kicad/*.kicad_pcb`, `*.kicad_pro`, and `manifest.json` into the static build's `public/fixtures/` directory and fetch on demand when selected. Total size of all 10 fixtures is `33 MiB` uncompressed (`combined_unit.kicad_pcb` is `13 MiB` raw, ~`2–3 MiB` gzipped/brotli over HTTPS), so lazy per-fixture `fetch()` keeps initial page load instant.
2. **Arbitrary Local `.kicad_pcb` / `.kicad_pro` Files (Universal):** Standard `<input type="file" accept=".kicad_pcb,.kicad_pro" multiple>` + window Drag-and-Drop (`DataTransfer.files`) works in 100% of browsers (Chrome, Firefox, Safari) with zero security-prompt friction. Users can drop a `.kicad_pcb` (and optionally its sibling `.kicad_pro`), read `await file.text()`, and pass both strings straight to `pcb_io::parse_kicad_pcb_str`.
3. **File System Access API (Optional Progressive Enhancement):** `window.showOpenFilePicker()` and `window.showDirectoryPicker()` let users open a KiCad project folder once and re-read on edit, but per [MDN (`2026-09-11`)](https://developer.mozilla.org/en-US/docs/Web/API/Window/showOpenFilePicker) they remain **Chromium-only (not Baseline — unsupported in Firefox and Safari)**. Feature-detect `'showOpenFilePicker' in window` as an enhancement rather than a requirement.

### 5.3 Optional Future Desktop Packaging (Shared Frontend)

If native multi-core Rayon, local filesystem watching (live reload on KiCad `Ctrl+S`), or `> 2 GiB` heaps for massive boards become desirable later, the same `web/` frontend can be packaged with **[Tauri v2](https://github.com/tauri-apps/tauri)** (`Apache-2.0`/`MIT`, native OS WebView + native Rust backend) or Electron:
- Define a narrow TypeScript `RouterBackend` interface (`loadKicad(pcb, pro)`, `startRoute(mode)`, `cancel()`, `getFrame(idx)`, `runDrc()`, `exportSvg()`).
- In the browser, `WasmWorkerBackend` talks to the Dedicated Web Worker (`crates/pcb-wasm`).
- In Tauri v2, `TauriNativeBackend` calls native Rust commands directly against `pcb-core`/`pcb-router-*`/`pcb-pour` with full native OS threads and direct filesystem access — zero duplicate UI code.

### 5.4 Recommended Repository Layout & CI Hygiene

Following [ADR-0013](../adr/0013-workspace-dependency-policy.md) and the precedent of `crates/pcb-ui` and `crates/pcb-ui-egui`:

```text
pcb-router-rs/
├── Cargo.toml                 # exclude = ["crates/pcb-ui", "crates/pcb-ui-egui", "crates/pcb-wasm"]
├── crates/
│   ├── pcb-core/ ... pcb-pour/# unchanged Tier 0–2 crates (only tiny cfg(wasm32) Instant shim
│   │                          # + optional `parallel` feature on pcb-pour)
│   └── pcb-wasm/              # Excluded thin cdylib bridge (own Cargo.toml + Cargo.lock + deny.toml)
│       ├── Cargo.toml         # depends on pcb-core, pcb-io, pcb-pour, pcb-router-*, pcb-trace,
│       │                      # pcb-drc, pcb-svg, wasm-bindgen, js-sys (+ optional earcutr)
│       └── src/
│           ├── lib.rs         # #[wasm_bindgen] entrypoints & Worker session handle
│           └── encode.rs      # flat TypedArray binary packers for Board & FrameSnapshot
├── web/                       # Standalone Vite 8 + TypeScript frontend (own package.json)
│   ├── src/
│   │   ├── worker/            # router.worker.ts + typed WorkerProtocol
│   │   ├── renderer/          # BoardRenderer interface (Canvas2D v1, optional WebGL2 v2)
│   │   └── ui/                # Svelte 5 / React 19 / Lit shell (Toolbar, Sidebar, Timeline)
│   └── vite.config.ts
└── .github/workflows/
    └── web.yml                # rustup target add wasm32-unknown-unknown + wasm-bindgen + vite build
```

This layout preserves **100% of existing core invariants**:
- Zero `wasm-bindgen` / `js-sys` dependencies enter root `Cargo.lock` or `cargo-mutants` sweeps.
- All workspace crates retain `[workspace.lints.rust] unsafe_code = "forbid"`.
- Core Linux CI (`cargo test --workspace`) stays unaffected, while a dedicated `web.yml` (and optional `pages.yml` deploy job) verifies the WASM build on `ubuntu-latest` — notably **without needing macOS CI runners**, unlike `crates/pcb-ui` and `crates/pcb-ui-egui`!

---

## 6. Concrete Implementation Roadmap (If Adopted)

1. **Phase 0 — Core WASM Enablement (tiny PR in workspace):**
   - Add a `#[cfg(target_arch = "wasm32")]` clock shim for the 21 telemetry `Instant::now()` calls across `pcb-router-grid`, `pcb-router-shape`, and `pcb-pour` (keeping zero new Tier 0/1 deps).
   - Gate `rayon` in `crates/pcb-pour/Cargo.toml` behind a default-on `parallel` feature (`default = ["parallel"]`) so WASM builds omit `rayon`/`crossbeam`.
   - Verify `cargo check --target wasm32-unknown-unknown` across `pcb-core`, `pcb-trace`, `pcb-drc`, `pcb-io`, `pcb-svg`, `pcb-router-grid`, `pcb-router-shape`, and `pcb-pour --no-default-features`.
2. **Phase 1 — Excluded `crates/pcb-wasm` Worker Bridge:**
   - Create `crates/pcb-wasm` (`crate-type = ["cdylib"]`) wrapping `parse_kicad_pcb_str`, `PourPipeline<GridRouter>`, `PourPipeline<ShapeRouter>`, `TimelineStore`, `pcb_drc::check_drc`, and `pcb_svg::render_board_svg`.
   - Implement flat binary TypedArray encoders (`encode.rs`) for `Board` static geometry and `FrameSnapshot` (tracks, vias, and `pour_revision`-gated pours).
   - Wire `RouteObserver` to push throttled status/watermark callbacks to JS and optionally check a 4-byte `SharedArrayBuffer` cancel flag when `crossOriginIsolated`.
3. **Phase 2 — Web Frontend MVP (`pcb-ui` Parity):**
   - Scaffold `web/` with Vite 8 + TypeScript + chosen UI shell (Svelte 5, React 19, or Lit/Web Components).
   - Build `router.worker.ts` (`wasm-bindgen --target web` + Transferable `ArrayBuffer` protocol + `worker.terminate()` fallback cancel).
   - Build `Canvas2DBoardRenderer` (`Path2D` + `evenodd` pours + `f64` `Camera` + exact 6-step z-order matching `pcb-ui`), plus Toolbar, Layer Sidebar (`1`–`9`), Timeline Bar (`Left`/`Right`/`Live`), and fixture/file drop loading.
4. **Phase 3 — Web-Native Upgrades Beyond `pcb-ui` v1:**
   - Optional WebGL2 `BoardRenderer` backend (KiCanvas 2-shader pattern + `earcutr` in WASM) if profiling shows Canvas 2D frame drops on `combined_unit`.
   - On-demand `pcb-drc` panel with clickable violation markers on the HTML/SVG overlay, net hover inspection/highlighting, Play/Pause animated replay, and one-click `pcb-svg` download.
   - Publish `/viewer/` alongside `pcb-bench` via `.github/workflows/pages.yml`.
