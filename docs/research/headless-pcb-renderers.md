# Research: Pure-Rust CPU 2D Rasterizers and Headless `wgpu` Options for Terminal PCB Rendering under ADR-0013

**Date:** 2026-12-31
**Ticket:** [#347](https://github.com/domesticmouse/pcb-router-rs/issues/347) (`wayfinder:research`)
**Map:** [#345](https://github.com/domesticmouse/pcb-router-rs/issues/345) (Interactive terminal PCB workbench powered by `tgk`)

**Primary sources audited:**
- Workspace policy, ADRs, & existing renderers: [`Cargo.toml`](../../Cargo.toml), [`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md), [`docs/adr/0017-webgl2-board-renderer-and-worker-triangulation.md`](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md), [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs), [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs), [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml), [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs), [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs), [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs), [`crates/pcb-wasm/Cargo.toml`](../../crates/pcb-wasm/Cargo.toml), [`crates/pcb-wasm/deny.toml`](../../crates/pcb-wasm/deny.toml), [`crates/pcb-wasm/src/triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs), [`crates/pcb-wasm/src/encode.rs`](../../crates/pcb-wasm/src/encode.rs), [`crates/pcb-wasm/src/session.rs`](../../crates/pcb-wasm/src/session.rs), [`web/src/renderer/types.ts`](../../web/src/renderer/types.ts), [`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts), [`web/src/renderer/webgl2.ts`](../../web/src/renderer/webgl2.ts), [`docs/research/web-frontend-wasm-worker.md`](./web-frontend-wasm-worker.md)
- `terminal-graphics/tgk` (`v0.2.1`): [terminal-graphics/tgk](https://github.com/terminal-graphics/tgk) (`Cargo.toml`, `Cargo.lock`, `deny.toml`, `docs/wgpu.md`, `docs/compatibility.md`, `crates/tgk/Cargo.toml`, `crates/tgk-core/src/frame.rs`, `crates/tgk-core/src/pixel.rs`, `crates/tgk-wgpu/Cargo.toml`, `crates/tgk-wgpu/src/lib.rs`, `crates/tgk-wgpu/examples/hello_gpu.rs`)
- `wgpu` (`v31.0.1`): [gfx-rs/wgpu](https://github.com/gfx-rs/wgpu/tree/v31.0.1) (`wgpu-types/src/instance.rs`, `wgpu-types/src/backend.rs`, `wgpu-core/src/instance.rs`, `wgpu-hal/src/vulkan/instance.rs`, `wgpu-hal/src/vulkan/adapter.rs`, `wgpu-hal/src/gles/egl.rs`, `wgpu-hal/src/gles/adapter.rs`)
- `vello_cpu` / `vello_common` (`v0.5.0`, Vello tag `v0.12.1`): [linebender/vello](https://github.com/linebender/vello/tree/v0.12.1) (`Cargo.toml`, `Cargo.lock`, `vello_cpu/Cargo.toml`, `vello_cpu/README.md`, `vello_cpu/src/lib.rs`, `vello_cpu/src/render.rs`, `vello_cpu/src/dispatch/multi_threaded.rs`, `vello_common/Cargo.toml`, `vello_common/src/lib.rs`, `vello_common/src/pixmap.rs`) and [linebender/fearless_simd](https://github.com/linebender/fearless_simd) (`fearless_simd/Cargo.toml`, `fearless_simd_macros/Cargo.toml`)
- `tiny-skia` (`v0.12.0`): [linebender/tiny-skia](https://github.com/linebender/tiny-skia) (`Cargo.toml`, `README.md`, `path/Cargo.toml`, `src/lib.rs`, `src/pixmap.rs`, `src/painter.rs`, `src/wide/mod.rs`)
- `zeno` (`v0.3.3`): [dfrg/zeno](https://github.com/dfrg/zeno) (`Cargo.toml`, `src/lib.rs`)
- `raqote` (`v0.8.5`) & `sw-composite` (`v0.7.16`): [jrmuizel/raqote](https://github.com/jrmuizel/raqote) (`Cargo.toml`, `src/lib.rs`, `src/draw_target.rs`), [jrmuizel/sw-composite](https://github.com/jrmuizel/sw-composite) (`Cargo.toml`)
- `earcutr` (`v0.4` in repo; `v0.5.0` upstream): [frewsxcv/earcutr](https://github.com/frewsxcv/earcutr) (`Cargo.toml`)

---

## Executive Summary

Rendering `pcb-router-rs` boards into [`terminal-graphics/tgk`](https://github.com/terminal-graphics/tgk) (`RGBA8` `FrameBuffer` or `tgk-wgpu`) at full 6-stage `pcb-ui` / [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md) fidelity — across both local developer laptops (macOS / Linux) and headless Linux SSH servers — under [ADR-0013](../adr/0013-workspace-dependency-policy.md) produces five decisive findings:

1. **`tgk-wgpu` (`wgpu 31.0.1`) runs genuinely headless without X11/Wayland, but CANNOT be the sole backend if SSH servers lack Mesa/Vulkan ICDs:**
   - `tgk_wgpu::Gpu::new()` initializes `wgpu::Instance` with `InstanceDescriptor::new_without_display_handle_from_env()` (`display: None`), creating offscreen `Rgba8UnormSrgb` textures (with an `Rgba8Unorm` view explicitly enabled for sRGB-space blending) and copying pixels back via a `MAP_READ` staging buffer.
   - However, on headless Linux servers without a physical GPU, `wgpu 31` requires either a Vulkan software ICD (`mesa-vulkan-drivers` / Lavapipe, classified as `DeviceType::Cpu`) or Mesa EGL (`EGL_MESA_platform_surfaceless` + `llvmpipe`). On stripped Linux SSH servers/containers lacking both, `Gpu::new()` fails with `GpuError::NoAdapter`. Even when Lavapipe/`llvmpipe` *is* present, software-emulating Vulkan/GLES shaders + `4×` MSAA offscreen resolves + synchronous full-frame `read_back` (`device.poll(PollType::Wait)`) is slower and heavier (69 additional external crates) than direct pure-Rust CPU rendering into `tgk::FrameBuffer`.
2. **Two pure-Rust CPU rendering approaches dominate the landscape — and should be benchmarked head-to-head on `combined_unit`:**
   - **Purpose-built pure-Rust tile/bin analytic-SDF + scanline-polygon rasterizer (`#![forbid(unsafe_code)]`, `rayon` tile parallelism, zero new rasterizer deps):** Every primitive in `pcb-ui` / ADR-0017 is either a polygon (substrate, cutouts, keepouts, **Filled Copper Zones**) or an analytic SDF (`CAPSULE`, `CIRCLE`, `ROUNDRECT` — reusing the exact math of [`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts)). Using `64×64` pixel tiles with a `4 KiB` L1-resident `u8` per-layer coverage buffer eliminates alpha seams on `0x40` pours, `0x38` keepouts, and `0xe6` tracks with **zero full-screen scratch allocation**, **zero path-stroker tessellation** for `33,395` tracks, **zero `earcutr` triangulation** if using direct even-odd active-edge scanlines (handling KiCad **Keyhole Seams** natively), and **zero extra crate dependencies** beyond `rayon`.
   - **`vello_cpu` `0.5.0` (`Apache-2.0 OR MIT`, Rust edition 2024, MSRV `1.89`, `#![forbid(unsafe_code)]`):** The strongest off-the-shelf pure-Rust CPU 2D crate. Supports zero-copy rendering into `tgk::FrameBuffer::pixels_mut()` (`PixmapMut::new`), native `push_layer(Layer { opacity, .. })` for seam-free layer compositing, native `Fill::EvenOdd` (zero `earcutr`), runtime SIMD dispatch (`fearless_simd`: NEON / SSE4.2 / AVX2 / AVX-512), and built-in `rayon` multithreading (`u8_pipeline` + `multithreading`). Trade-offs: pre-1.0 API churn, ~40–52 transitive runtime crates (3 proc macros including `fearless_simd_macros` on `syn 2.x`), and general Bézier path stroking overhead across `33,395` tracks that must be measured on `combined_unit`.
3. **Why the other CPU crates fall short:**
   - **`tiny-skia` `0.12.0` (`BSD-3-Clause`):** Exceptionally lean (5 direct runtime deps, zero proc-macros, zero `cc`, zero-copy `PixmapMut::from_bytes`), but **single-threaded only**, lacks runtime x86 AVX2 dispatch (SSE2 baseline unless compiled with `-C target-cpu=haswell`), has no `push_layer` (requires a full-screen scratch `Pixmap` + `draw_pixmap` blit per semi-transparent layer), and expands every track stroke into a CPU path outline — high risk of exceeding 60 Hz on `combined_unit` at HiDPI terminal resolutions.
   - **`zeno` `0.3.3` (`Apache-2.0 OR MIT`, `#![forbid(unsafe_code)]`, 0 runtime deps):** Single-channel 8-bit alpha mask rasterizer only — no RGBA compositor, no layer blending, single-threaded. Requires writing the entire compositor anyway while keeping general path-stroking overhead.
   - **`raqote` `0.8.5` (`BSD-3-Clause`, edition 2018):** Effectively dormant (last release Sep 2024), single-threaded, slower than `tiny-skia` and `vello_cpu`, uses `sw-composite` (`unsafe`) and native-endian `u32` `0xAARRGGBB` (`BGRA8` on little-endian).
4. **Recommended architecture: Thin `BoardRenderer` trait + shared scene encoder (`pcb-tui` excluded crate per ADR-0013):**
   - Put a thin imperative `BoardRenderer` trait (mirroring [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md)) in `crates/pcb-tui` (excluded from root `[workspace]` with its own `Cargo.lock` and `deny.toml`).
   - **Prefer a single CPU backend in v1** if an empirical `wayfinder:prototype` benchmark on `combined_unit` confirms sub-`16 ms` (`60 fps` local) / sub-`33 ms` (`30 fps` SSH) frame times at `1920×1080`–`2560×1440`. Keep `tgk-wgpu` as an opt-in Cargo-feature backend (`--features wgpu`, only selecting **hardware** adapters and bypassing software Lavapipe/`llvmpipe`) if local 4K terminals prove to need `< 2 ms` GPU rasterization.
5. **High existing code reuse:** `pcb-core` (`layer_color`, exact `i64` nm `Board`), `pcb-trace` (`FrameSnapshot`, `pour_revision`, `TimelineStore`), `crates/pcb-ui/src/state.rs` (zero GPUI deps!), `crates/pcb-ui/src/platform.rs` (zero GPUI deps!), `crates/pcb-ui/src/canvas.rs` (`Camera`, `WorldAabb`), and `crates/pcb-wasm/src/{triangulate,encode}.rs` (zero `wasm-bindgen` deps!) can be reused directly or extracted into a small shared crate with minimal churn.

---

## 1. Visual & Performance Requirements (6-Stage `pcb-ui` / ADR-0017 Pipeline)

Any terminal PCB renderer must reproduce the exact 6-stage painter's order, color/alpha palette, and sub-pixel legibility rules established in [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L952-L1255) and [`web/src/renderer/webgl2.ts`](../../web/src/renderer/webgl2.ts#L23-L39):

| Stage | Geometry | Color & Alpha (`sRGB` premultiplied compositing) | Special Fidelity Requirements |
| :---: | :--- | :--- | :--- |
| **0** | Canvas Backdrop | `#0f172a`, `α = 1.0` | Full viewport clear. |
| **1** | **Board Substrate**, Outline & Interior Cutouts | Substrate `#0d2219` (`α = 1.0`), Cutouts `#0f172a` (`α = 1.0`), Outline stroke `#facc15` (`1.5 px` min), Cutout stroke `#facc15` (`1.3 px` min) | Arbitrary polygon outline + interior cutout rings. |
| **2** | **Filled Copper Zones** (bottom-to-top by stackup layer) | `pcb_core::layer_color` @ `α = 0x40 / 255` (`~25.1%`) | Outer + hole rings and KiCad **Keyhole Seams** (`evenodd` or `earcutr`). **Zero alpha seams** between overlapping polygons or adjacent triangles on the same layer. |
| **3** | **Keepouts** | Fill `#f97316` @ `α = 0x38 / 255` (`~22.0%`), Stroke `#fb923c` (`1.0 px` min) | Overlapping keepout fills must composite at uniform `0x38` opacity (no double-blended seams). |
| **4** | **Copper Tracks** (bottom-to-top by stackup layer) | `pcb_core::layer_color` @ `α = 0xe6 / 255` (`~90.2%`) | **Round caps** (`LineCap::Round` / analytic `CAPSULE`), minimum `1.0 px` visible width. Same-layer track overlaps/junctions must composite at uniform `0xe6` opacity (zero dark joint blobs). |
| **5** | **Pads & Pad Drills** (SMD by layer, THT/NPTH, multi-layer) | SMD: layer color @ `α = 0xeb / 255`; THT/`LayerSet::Some`: `#d4a017` @ `0xeb`; Drills: `#0f172a` (`α = 1.0`) | Shapes: `Circle`, `Rect`, `Oval`, `RoundRect` (rotated by `rotation_mdeg`), `Polygons`; drills (`Circle`, `Oval`) culled when radius `< 0.5 px` (never clamped up); copper circles clamped to `≥ 0.75 px` radius (`1.0 px` min rect side). |
| **6** | **Through-Vias** | Outer ring `#e2e8f0` (`α = 1.0`, `≥ 0.75 px` radius), Drill `#0f172a` (`α = 1.0`, culled `< 0.5 px` radius) | Drawn on top of all copper layers and pads. |

**Target scale (`combined_unit` fixture, per [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md) and [`docs/research/web-frontend-wasm-worker.md`](./web-frontend-wasm-worker.md)):**
- `4` copper layers, `564` footprints, `312` nets
- `33,395` tracks (routed/reference), `1,399` pads, `1,297` vias
- `116` **Filled Copper Zone** polygons totaling `226,990` vertices (largest single **Keyhole Seam** polygon: `41,861–54,471` vertices)
- **Target output buffer (`tgk`):** `tgk::FrameBuffer` with `PixelFormat::Rgba8` (or `Bgra8`) and `AlphaMode::Premultiplied`, leased from a `tgk::FramePool` (`crates/tgk-core/src/frame.rs`, `crates/tgk-core/src/pixel.rs`). Typical full-screen terminal pixel dimensions range from `1280×720` (`3.7 MiB`) to `2560×1440` (`14.7 MiB`) on HiDPI macOS/Linux terminals.
- **ADR-0013 constraints ([`docs/adr/0013-workspace-dependency-policy.md`](../adr/0013-workspace-dependency-policy.md)):**
  - `crates/pcb-tui` will be an **excluded frontend crate** (alongside `crates/pcb-ui` and `crates/pcb-wasm`) with its own `Cargo.toml`, `Cargo.lock`, and `deny.toml` (`cargo deny check licenses`), keeping GUI/graphics dependencies completely out of root `Cargo.lock` and `cargo-mutants`.
  - Permissive SPDX allowlist only: `Apache-2.0`, `MIT`, `BSD-2-Clause`, `BSD-3-Clause`, `ISC`, `Zlib`, `Unicode-3.0`, `Unlicense`, `CC0-1.0`, `Apache-2.0 WITH LLVM-exception`.
  - Authored workspace/frontend Rust code keeps `unsafe_code = "forbid"`. Avoid C/C++ `cc` build scripts and unnecessary proc-macro / `syn` bloat.

---

## 2. Area 1: Pure-Rust CPU 2D Rasterizers vs. Purpose-Built Tile SDF + Scanline Rasterizer

### 2.1 Candidate Comparison Matrix

All versions, licenses, feature flags, and `unsafe` counts were verified directly from upstream `Cargo.toml` and source repositories on `2026-12-31`.

| Candidate | Latest Version (Date) | SPDX License (ADR-0013) | Edition / MSRV | Runtime Deps (Trimmed) | `cc` Build Scripts | Internal `unsafe` | Output Format vs. `tgk` | Multi-threading | SIMD Dispatch | Seam-Free Layer Opacity | Pour Holes / Keyhole Seams |
| :--- | :--- | :---: | :--- | :--- | :---: | :--- | :--- | :---: | :--- | :--- | :--- |
| **Purpose-built Tile SDF + Scanline** | In-repo (~450–700 LOC) | `Apache-2.0` (OK) | `2024` / repo | **0–1** (`rayon`; optional `earcutr`) | **No** | **None (`forbid`)** | Direct `RGBA8` Premul (`FrameBuffer::pixels_mut`) | **Yes** (`rayon` per tile) | Auto-vec (optional explicit) | **Native** (`4 KiB` L1 tile `u8` mask) | **Native `evenodd` scanline** (0 triangulation) or `earcutr` |
| **`vello_cpu`** (+ `vello_common`) | `0.5.0` (Dec 2026) | `Apache-2.0 OR MIT` (OK) | `2024` / `1.89` | ~40 crates (no `png`/`text`; 3 proc-macros) | **No** | **None (`forbid`)** in `vello_cpu` & `vello_common` (SIMD in `fearless_simd`) | Direct `RGBA8` Premul (`PixmapMut::new`) | **Yes** (`multithreading` via `rayon`) | **Runtime** (`fearless_simd`: SSE4.2 / AVX2 / AVX-512 / NEON) | **Native** (`push_layer` opacity) | **Native `Fill::EvenOdd`** (0 triangulation) |
| **`tiny-skia`** (+ `tiny-skia-path`) | `0.12.0` (Feb 2026) | `BSD-3-Clause` (OK) | `2021` / stable | **5 direct** (`arrayvec`, `bytemuck`, `cfg-if`, `log`, `strict-num`; 0 proc-macros) | **No** | Yes (11 files: SIMD intrinsics + `bytemuck::Pod`) | Direct `RGBA8` Premul (`PixmapMut::from_bytes`) | **No** (single-threaded) | **Compile-time only** (SSE2 default on x86_64; NEON on AArch64) | **Manual** (reusable full-screen scratch `Pixmap` + `draw_pixmap`) | **Native `FillRule::EvenOdd`** (0 triangulation) |
| **`zeno`** | `0.3.3` (Oct 2026) | `Apache-2.0 OR MIT` (OK) | `2021` / `1.63` | **0** (with `std`) | **No** | **None (`forbid`)** | **Alpha mask only (`u8`)** — no RGBA output | **No** (single-threaded) | Scalar | **None** (must build RGBA compositor) | Native `Fill::EvenOdd` |
| **`raqote`** (+ `sw-composite`) | `0.8.5` (Sep 2024) | `BSD-3-Clause` (OK) | `2018` / — | 5 direct (`euclid`, `lyon_geom`, `typed-arena`, `sw-composite`; no `text`/`png`) | **No** | Yes (`rasterizer.rs`, `draw_target.rs`, `sw-composite`) | `Vec<u32>` `0xAARRGGBB` (`BGRA8` on LE) | **No** (single-threaded) | Limited (`sw-composite`) | Native (`push_layer`) | Native `Winding::EvenOdd` |

---

### 2.2 Deep Dive on Each Candidate

#### A. Purpose-Built Pure-Rust Tile/Bin Analytic-SDF + Scanline-Polygon Rasterizer
- **Architecture:** Partition the viewport into fixed `64×64` pixel tiles (`(W+63)/64 × (H+63)/64` — e.g. `30×17 = 510` tiles at `1920×1080`). Bin all visible primitives (`CAPSULE`, `CIRCLE`, `ROUNDRECT`, and polygon edges or `earcutr` triangles) into tile lists in a single linear pass over the encoded scene (or per-row/per-tile AABB bounds), then shade tiles in parallel with `rayon` (`par_chunks_mut` over horizontal tile-row bands of `tgk::FrameBuffer::pixels_mut()`, strictly `#![forbid(unsafe_code)]`).
- **6-Stage API Fit:**
  - **Stages 1, 2, 3 (Polygons — substrate, cutouts, pours, keepouts):** Two viable sub-options:
    1. *Direct even-odd active-edge scanline fill per tile (`4×` or `8×` vertical sub-row AA):* Streams `FilledPolygon` outer + hole rings (and KiCad **Keyhole Seams**) directly in world/screen coordinates with **zero `earcutr` triangulation cost** (eliminating the `~20–50 ms` Rust / `337.5 ms` JS `earcut` stall on `combined_unit`'s `226,990` pour vertices when pours update) and **zero interior triangle-seam artifacts**. Edge-clipping to tile strips keeps per-tile edge lists tiny; analytic horizontal area coverage + 4–8 sub-scanlines gives smooth diagonal AA comparable to `4×` MSAA.
    2. *`earcutr`-triangulated indexed meshes (`4×` MSAA or edge-function coverage):* Reuses [`crates/pcb-wasm/src/triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs) verbatim and shares the exact `POLY` vertex/index buffers with `tgk-wgpu`. However, standard barycentric rasterization without shared-edge top-left rules + `4×` subpixel coverage can leak background through interior edges if blended per-triangle — solving it cleanly still requires accumulating a per-tile `u8` (or `4-bit` subpixel mask) coverage buffer before compositing at layer alpha.
  - **Stages 1, 3, 4, 5, 6 (Strokes, tracks, pads, drills, vias):** Evaluates the **exact same analytic SDF formulas** as [`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts#L130-L141):
    - `CAPSULE` (all `33,395` tracks + outline/cutout/keepout strokes): `dist = length(vec2(max(|lx| - half_len, 0.0), ly)) - half_w`
    - `CIRCLE` (circular pads, circular drills, `1,297` vias): `dist = length(local) - r`
    - `ROUNDRECT` (rect/oval/roundrect pads, oval drills): `q = |local| - (half_ext - r); dist = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r`
    - Coverage: `cov = clamp(0.5 - dist / px_mm, 0.0, 1.0)` (or cubic `smoothstep`).
    - **Key advantage over every general 2D path library:** Zero Bézier flattening, zero CPU stroke-outline expansion (a round-capped track is 1 `32 B` struct, not a 24-vertex stroked polygon!), exact `0.5 px` drill culling, exact `1.0 px` minimum track/pad width clamping, and sub-pixel-accurate circular caps at every zoom level.
  - **Seam-free per-layer opacity (`0x40` pours, `0x38` keepouts, `0xe6` tracks):** Each Rayon worker reuses a single stack/thread-local `[u8; 64 * 64]` (**`4 KiB`**) coverage buffer per tile. Within a tile, all tracks or pours on layer `L` accumulate `tile_cov[i] = tile_cov[i].max(prim_cov)` (or even-odd analytic coverage for polygons), and once the layer finishes for that tile, one tight scalar/auto-vectorized loop premultiplied-blends `rgb * (layer_alpha * tile_cov[i])` onto the tile's `RGBA8` pixels. This avoids allocating an `8–15 MiB` full-screen scratch buffer and keeps the entire compositing working set inside **L1d cache** (`32–64 KiB` per core).
- **Performance & Memory Scaling on `combined_unit`:**
  - *Geometry memory:* Identical to ADR-0017's compact scene (`~3–5 MiB` for `33,395` tracks × `32 B` = `1.07 MiB`, `226,990` pour vertices × `8 B` = `1.82 MiB`, pads + vias < `0.2 MiB`).
  - *Tile binning cost:* Scanning `33,395` track AABBs + `~227k` clipped polygon edges takes ~`1–3 ms` (parallelizable across chunks or pre-culled with a flat spatial grid / board-space quadtree for deep zoom).
  - *Tile shading cost:* At `1920×1080` (`~2.07M` pixels across `510` tiles), zoomed out to fit the board, most tracks span only `1–2` tiles and `2–20` pixels each. Across `4–8` CPU cores via `rayon`, per-pixel SDF evaluation + scanline fill is memory-light and typically runs in **~`3–12 ms`** (well inside 60 Hz locally and 30–60 Hz over SSH).
  - *Tile-level damage:* Comparing or hashing per-tile primitive lists (or tracking dirty AABBs) integrates directly with `tgk`'s `FrameBuffer::damage_mut()` so static pan-free timeline updates only re-encode changed tiles.
- **ADR-0013 & Maintenance Trade-offs:**
  - **Pros:** `#![forbid(unsafe_code)]`, zero new external dependencies (uses `rayon`, already in root `[workspace.dependencies]`), zero proc-macros, zero `cc`, exact algorithmic parity with [`shaders.ts`](../../web/src/renderer/shaders.ts), and `PadShape::Polygons` can be rendered natively without bounding-box approximation.
  - **Cons:** ~`450–700 LOC` of custom rasterizer code owned in-repo (requiring pixel-accuracy unit tests for even-odd polygon edge cases, thin horizontal/vertical lines, rotated round-rects, and layer compositing).

#### B. `vello_cpu` `0.5.0` (+ `vello_common` `0.5.0`)
- **Primary source verification:** [linebender/vello](https://github.com/linebender/vello/tree/v0.12.1) (`vello_cpu/Cargo.toml`, `vello_cpu/src/lib.rs`, `vello_cpu/src/render.rs`, `vello_common/Cargo.toml`, `vello_common/src/pixmap.rs`).
- **Safety & ADR-0013 compliance:**
  - Both `vello_cpu/src/lib.rs:149` and `vello_common/src/lib.rs:47` enforce `#![forbid(unsafe_code)]`! All SIMD intrinsics are isolated inside Linebender's `fearless_simd` (`Apache-2.0 OR MIT`).
  - License: `Apache-2.0 OR MIT` (passes ADR-0013 allowlist). Zero `cc` build scripts anywhere in `vello_cpu`'s dependency tree.
  - Feature trimming: `vello_cpu = { version = "0.5.0", default-features = false, features = ["std", "u8_pipeline", "multithreading"] }` drops `png`, `text` (`glifo` / `skrifa`), and `f32_pipeline`, bringing the transitive crate count to ~`40` crates (down from `74` with all workspace features).
  - Proc-macro note: pulls `bytemuck_derive`, `thiserror-impl`, and `fearless_simd_macros` (`syn 2.x`). Because `crates/pcb-tui` is an excluded frontend crate with its own `Cargo.lock` (like `crates/pcb-wasm` and `crates/pcb-ui`), `syn 2.x` does **not** leak into root `Cargo.lock` or `cargo-mutants`.
- **6-Stage API Fit:**
  - **Zero-copy `tgk::FrameBuffer` target:** `vello_common::pixmap::PixmapMut::new(width: u16, height: u16, buf: &mut [u8])` (`vello_common/src/pixmap.rs:56`) renders premultiplied `RGBA8` directly into `FrameBuffer::pixels_mut()` (dimensions up to `65,535 × 65,535`).
  - **Seam-free layer compositing:** `RenderContext::push_layer(Layer { opacity, .. }, Affine::IDENTITY)` / `pop_layer()` (`vello_cpu/src/render.rs:387-424`) natively composites all geometry on a copper layer (Stage 2 pours @ `0x40`, Stage 3 keepouts @ `0x38`, Stage 4 tracks @ `0xe6`) at uniform opacity without manually managing scratch pixmaps!
  - **Polygons & Keyhole Seams:** Native `peniko::Fill::EvenOdd` handles `FilledPolygon` outer + hole rings and KiCad **Keyhole Seams** directly with zero `earcutr` triangulation.
  - **Antialiasing & Performance:** Sparse-strip tiled architecture (`4×4` wide tiles), runtime SIMD detection (`Level::try_detect()` covering SSE4.2, AVX2, AVX-512, NEON), fast `u8_pipeline`, and built-in `MultiThreadedDispatcher` (`vello_cpu/src/dispatch/multi_threaded.rs`, defaulting to `min(available_parallelism - 1, 8)` worker threads via `rayon`).
- **Risks & Unknowns for `combined_unit`:**
  - `vello_cpu` is a general vector-path renderer: stroking `33,395` individual tracks via `RenderContext::stroke` with `kurbo::Cap::Round` runs `kurbo`'s general path stroker (converting every segment + round caps into cubic Béziers, then flattening to line segments, then tiling into sparse strips) on every camera pan/zoom unless tracks are either batched into a single `BezPath` per layer or cached in world space and transformed via `Affine`. (Note: transforming a cached world-space stroked path breaks `1.0 px` minimum-width clamping when zoomed far out, so strokes with screen-space clamping must either be rebuilt per zoom change or drawn as capsules.)
  - API stability: `vello_cpu`'s own README notes active pre-1.0 development (`0.0.1` May 2025 → `0.5.0` Dec 2026) and notes room for further optimization on x86 and multithreaded workloads.

#### C. `tiny-skia` `0.12.0` (+ `tiny-skia-path` `0.12.0`)
- **Primary source verification:** [linebender/tiny-skia](https://github.com/linebender/tiny-skia) (`Cargo.toml`, `path/Cargo.toml`, `README.md`, `src/pixmap.rs`, `src/painter.rs`, `src/wide/mod.rs`).
- **Safety & ADR-0013 compliance:**
  - License: `BSD-3-Clause` (passes ADR-0013 allowlist).
  - Ultra-lean dependency graph: with `default-features = false, features = ["std", "simd"]` (dropping `png-format`), `tiny-skia` has **only 5 direct external dependencies** (`arrayvec`, `bytemuck`, `cfg-if`, `log`, `strict-num` via `tiny-skia-path`), **zero proc-macros**, and **zero `cc` build scripts**. Compiles in `< 5 s`.
  - `unsafe` posture: `unsafe` appears in 11 files (`src/wide/*.rs` SIMD intrinsics, `src/math.rs`, `src/color.rs`, `src/pixmap.rs` `bytemuck::Pod`); per `README.md`, all pixel indexing is bounds-checked.
- **6-Stage API Fit:**
  - **Zero-copy `tgk::FrameBuffer` target:** `PixmapMut::from_bytes(buffer.pixels_mut(), w, h)` (`src/pixmap.rs:467`) matches `tgk`'s `PixelFormat::Rgba8` + `AlphaMode::Premultiplied` byte-for-byte.
  - **Polygons & Keyhole Seams:** Native `FillRule::EvenOdd` (`src/painter.rs:23`) renders `FilledPolygon` + holes + **Keyhole Seams** with zero `earcutr` triangulation.
  - **No `push_layer` / global alpha:** Per `README.md` ("No global alpha"), seam-free per-layer opacity (`0x40` pours, `0x38` keepouts, `0xe6` tracks) requires allocating one reusable full-viewport scratch `Pixmap`, clearing it per layer, painting at `alpha = 1.0`, and blitting via `draw_pixmap(0, 0, scratch.as_ref(), &PixmapPaint { opacity, .. }, Transform::identity(), None)`.
- **Performance Bottlenecks on `combined_unit`:**
  - **Strictly single-threaded:** No built-in tile parallelism (and `PixmapMut` is not split-tile-aware without manual clipped sub-regions).
  - **No runtime x86 SIMD dispatch:** Per `README.md`, `tiny-skia` compiles to baseline SSE2 on portable x86_64 binaries unless built with `-C target-cpu=haswell` (AVX2). AArch64 uses NEON automatically.
  - **CPU path stroking cost:** `stroke_path` runs `PathStroker` (`tiny-skia-path`) to expand every track into a filled Bézier contour on the CPU before Skia analytic scan-conversion. Combined with single-threaded rasterization of `226,990` pour vertices + `33,395` tracks + multiple full-screen scratch-pixmap blits, `tiny-skia` mirrors the single-threaded Canvas 2D profile that hit `19.3–34.2 ms` (`max 39.5 ms`) on `combined_unit` in [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md).

#### D. `zeno` `0.3.3`
- **Primary source verification:** [dfrg/zeno](https://github.com/dfrg/zeno) (`Cargo.toml`, `src/lib.rs`).
- **Assessment:** `Apache-2.0 OR MIT`, `#![forbid(unsafe_code)]` (added Aug 2026), **zero runtime dependencies** with `std`, active maintenance (Oct 2026), and high-quality 256-level AA with `Fill::EvenOdd` and `Cap::Round`.
- **Why not recommended as primary PCB renderer:** `zeno` **only rasterizes paths into 8-bit alpha coverage masks** (`Mask::render_into(&mut [u8], ..)`) — it provides no RGBA framebuffer, no color blending, no layer compositor, and no multithreading. Using `zeno` still requires writing our own parallel RGBA compositor while incurring general SVG path-flattening and stroking overhead on `33,395` tracks. A purpose-built SDF + scanline rasterizer avoids path stroking altogether for similar integration effort.

#### E. `raqote` `0.8.5`
- **Primary source verification:** [jrmuizel/raqote](https://github.com/jrmuizel/raqote) (`Cargo.toml`, `src/lib.rs`, `src/draw_target.rs`), [jrmuizel/sw-composite](https://github.com/jrmuizel/sw-composite) (`Cargo.toml`).
- **Assessment:** `BSD-3-Clause`, Rust edition `2018`, last crates.io release `0.8.5` on `2024-09-11` (only 1 commit since, Feb 2025). Supports `push_layer(opacity)`, `Winding::EvenOdd`, and `LineCap::Round`, and outputs `Vec<u32>` packed as `0xAARRGGBB` (`BGRA8` byte order on little-endian, compatible with `tgk`'s `PixelFormat::Bgra8`).
- **Why eliminated:** Effectively dormant (fails ADR-0013's active-maintenance bar), single-threaded, benchmarked slower than `tiny-skia` and `vello_cpu`, and relies on `unsafe` in `raqote` + `sw-composite` without offering any advantage over `vello_cpu` or `tiny-skia`.

---

## 3. Area 2: Headless / Software `wgpu 31` (`tgk-wgpu`) on Linux SSH Servers

### 3.1 How `tgk-wgpu` Initializes `wgpu 31.0.1` (Primary Source Walkthrough)

Inspecting `terminal-graphics/tgk` (`Cargo.toml`, `crates/tgk-wgpu/Cargo.toml`, `crates/tgk-wgpu/src/lib.rs`, `docs/wgpu.md`):

1. **Compiled backends:** `tgk` configures `wgpu = { version = "31.0.1", default-features = false, features = ["std", "wgsl", "metal", "vulkan", "gles"] }` (`Cargo.toml:34-41`). On macOS it uses Metal; on Linux it enables both **Vulkan** and **OpenGL ES**.
2. **Headless instance creation — zero X11/Wayland required:**
   `Gpu::new()` (`crates/tgk-wgpu/src/lib.rs:101-125`) calls:
   ```rust
   let instance = wgpu::Instance::new(
       wgpu::InstanceDescriptor::new_without_display_handle_from_env()
   );
   ```
   In `wgpu-types/src/instance.rs:69-91` (`v31.0.1`), `new_without_display_handle_from_env()` sets `display: None` and `backends: Backends::all().with_env()` (`WGPU_BACKEND` override). Because `tgk-wgpu` never calls `instance.create_surface(...)` and only renders into offscreen `wgpu::Texture`s, **neither X11 nor Wayland is required**.
3. **Adapter selection and `force_fallback_adapter`:**
   `Gpu::new()` tries three steps in order:
   1. `wgpu::util::initialize_adapter_from_env(&instance, None)` (honors `WGPU_ADAPTER_NAME`).
   2. `instance.request_adapter(&RequestAdapterOptions { power_preference: LowPower, force_fallback_adapter: false, .. })`.
   3. `instance.request_adapter(&RequestAdapterOptions { power_preference: LowPower, force_fallback_adapter: true, .. })`.

   **Verified nuance in `wgpu-core/src/instance.rs:472-565` (`v31.0.1`):**
   - `force_fallback_adapter: false` does **not** exclude `DeviceType::Cpu` adapters — it sorts adapters by `get_order` (`IntegratedGpu = 1`, `DiscreteGpu = 2`, `Other = 3`, `VirtualGpu = 4`, `Cpu = 5`). Thus, on a GPU-less Linux server that has Lavapipe or `llvmpipe`, step 2 already returns the `DeviceType::Cpu` adapter automatically.
   - `force_fallback_adapter: true` explicitly retains only `exposed.info.device_type == DeviceType::Cpu` (matching Vulkan `VK_PHYSICAL_DEVICE_TYPE_CPU` in `wgpu-hal/src/vulkan/adapter.rs:2492` and GLES renderer strings `["mesa offscreen", "swiftshader", "llvmpipe"]` in `wgpu-hal/src/gles/adapter.rs:144-154`).
4. **Render target format & sRGB parity:**
   `Target::new` (`crates/tgk-wgpu/src/lib.rs:284-303`) allocates a single-sample (`sample_count: 1`) `Rgba8UnormSrgb` texture with `view_formats: &[wgpu::TextureFormat::Rgba8Unorm]` and usage `RENDER_ATTACHMENT | COPY_SRC | COPY_DST | TEXTURE_BINDING`. Per `docs/wgpu.md`, callers can create an `Rgba8Unorm` view of `frame.texture` to blend directly in sRGB space — matching `pcb-ui` and WebGL2's premultiplied sRGB alpha compositing without linear-light gamma darkening!
5. **Synchronous GPU-to-CPU readback (`GpuCanvas::read_back`):**
   `crates/tgk-wgpu/src/lib.rs:212-275`:
   - Allocates a `MAP_READ | COPY_DST` staging buffer with `stride = (width * 4).next_multiple_of(256)` (`COPY_BYTES_PER_ROW_ALIGNMENT`).
   - Encodes `copy_texture_to_buffer` for the **entire** texture (even when `frame.set_damage(...)` is set — `docs/wgpu.md` explicitly notes *"GPU rendering and readback still cover the whole texture"*).
   - Submits caller commands + readback copy, calls `slice.map_async(Read)`, and **synchronously blocks** on `self.device.poll(wgpu::PollType::Wait { submission_index, timeout: None })`.
   - Copies mapped rows into a pooled `tgk::FrameBuffer` (`POOLED_FRAMES = 2`) and returns `FrameHandle`.

### 3.2 Linux Headless SSH Server Behavior Matrix

| Headless Linux Host Configuration | What `wgpu 31` / `tgk-wgpu::Gpu::new()` Does | Expected Render + Readback Characteristics | Failure Modes / Operational Risks |
| :--- | :--- | :--- | :--- |
| **1. Physical GPU + Vulkan driver** (e.g., `/dev/dri/renderD128` accessible to SSH user + `libvulkan.so.1` + vendor ICD) | `ash::Entry::load()` (`wgpu-hal/src/vulkan/instance.rs:828`) opens `libvulkan.so.1` headless (`display: None`), enumerates discrete/integrated GPU. | `< 1 ms` GPU draw for `combined_unit` (matching WebGL2's `0.01–0.20 ms`) + ~`0.5–2 ms` synchronous PCIe/UMA readback for `1920×1080` (`~8.3 MiB`). | SSH user must belong to `render`/`video` group if DRM permissions restrict `/dev/dri/renderD*`. |
| **2. No GPU + Mesa Vulkan Lavapipe** (`libvulkan1` + `mesa-vulkan-drivers` providing `lvp_icd.*.json`) | Vulkan enumerates Lavapipe (`VK_PHYSICAL_DEVICE_TYPE_CPU` → `DeviceType::Cpu`). Runs fully headless without X11/Wayland. | CPU-emulated Vulkan shaders + `4×` MSAA offscreen resolves + full-frame staging-buffer copy (`8–15 MiB`) + row-stride unpadding. High CPU/memory overhead vs. direct CPU rasterization. | Requires `mesa-vulkan-drivers` package installed on the remote server. |
| **3. No GPU, no Vulkan ICD, Mesa EGL installed** (`libegl1` + `libgl1-mesa-dri`; e.g., this Ubuntu 24.04 devbox has `libvulkan.so.1` with *no* `/usr/share/vulkan/icd.d/`, plus `libEGL_mesa.so.0` + `libGLESv2.so.2`) | Vulkan enumerates 0 physical devices; `wgpu-hal` GLES backend (`wgpu-hal/src/gles/egl.rs:895-916`) sees `display: None` + `EGL_MESA_platform_surfaceless`, creates a surfaceless EGL 1.5 display (`EGL_PLATFORM_SURFACELESS_MESA`), and opens `llvmpipe` (`DeviceType::Cpu`). | Software OpenGL ES 3.x rasterization via `llvmpipe` + synchronous `glReadPixels`/staging copy. Slower than Lavapipe and much heavier than native Rust CPU rendering. | `wgpu-hal/src/gles/egl.rs:902` calls `egl1_5.expect("Failed to get EGL 1.5 for surfaceless")` if `EGL_MESA_platform_surfaceless` is advertised without EGL 1.5; older/non-Mesa EGL without `EGL_MESA_platform_surfaceless` falls back to `EGL_DEFAULT_DISPLAY`, which fails without a display server. |
| **4. Minimal headless SSH server / CI container** (neither Vulkan ICD nor Mesa EGL installed) | Vulkan and GLES both yield zero adapters. `Gpu::new()` returns **`Err(GpuError::NoAdapter(RequestAdapterError::NotFound { .. }))`** (confirmed by `tgk-wgpu/src/lib.rs:365-372`). | **Cannot render at all.** | Complete startup failure unless the application falls back to a CPU renderer. |

### 3.3 ADR-0013 Dependency Footprint of `tgk` vs. `tgk-wgpu`

Verified directly from `terminal-graphics/tgk`'s `Cargo.toml`, `crates/tgk/Cargo.toml`, `deny.toml`, and `Cargo.lock`:
- **`tgk` (`default-features = false`, dropping `ladybird`):** Pulls only **10 external runtime crates** (`rustix`, `bitflags`, `errno`, `libc`, `linux-raw-sys`, `signal-hook`, `signal-hook-registry`, `miniz_oxide`, `adler2`, `unicode-width`). Zero proc-macros, zero `cc`, 100% ADR-0013 license-compatible.
- **`tgk-wgpu` (`wgpu 31.0.1`):** Adds **69 external crates** (`wgpu`, `wgpu-core`, `wgpu-hal`, `naga`, `spirv`, `ash`, `glow`, `khronos-egl`, `gpu-allocator`, `wayland-sys`, `objc2-*`, `parking_lot`, etc.), including 5 proc-macro crates (`bytemuck_derive`, `thiserror-impl`, `zerocopy-derive`, `document-features`, `macro_rules_attribute-proc_macro`) and `pkg-config` (build-time discovery for `wayland-sys`). Notably:
  - **License compliance:** `tgk/deny.toml` already enforces the **exact subset** of ADR-0013's SPDX allowlist (`Apache-2.0`, `BSD-2-Clause`, `BSD-3-Clause`, `ISC`, `MIT`, `Unicode-3.0`, `Zlib`), so `tgk-wgpu` passes ADR-0013's license policy cleanly.
  - **Native `cc` build scripts:** **Zero** (`cc` is not in `tgk`'s `Cargo.lock`).
  - **`tgk-wgpu` safety:** `#![forbid(unsafe_code)]` in `tgk-wgpu/src/lib.rs:50` (underlying `wgpu-hal`/`ash`/`objc2` contain expected GPU FFI `unsafe`).
  - **Cost:** Significantly longer cold compile times, larger binary size, and a known upstream duplicate-version exception in `tgk/deny.toml` (`hashbrown@0.16.1` via `gpu-allocator` alongside `0.17` via `indexmap`/`naga`).

---

## 4. Area 3: Hybrid / Pluggable `BoardRenderer` Seam Analysis

Mirroring [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md)'s imperative `BoardRenderer` boundary in `crates/pcb-tui`, we can define a thin Rust trait decoupled from the TUI event loop, `App::text()` chrome, and background routing worker:

```rust
pub trait BoardRenderer {
    fn set_static_board(&mut self, scene: Option<Arc<StaticBoardScene>>);
    fn set_frame(&mut self, frame: Option<Arc<DynamicFrameScene>>);
    fn set_visibility(&mut self, visibility: LayerVisibility);
    fn set_camera(&mut self, camera: Camera);
    /// Render the current scene at `size` and return a leased `tgk::FrameHandle`
    /// (with damage rects set) ready for `app.present(surface, handle)`.
    fn render(&mut self, size: PixelSize) -> Result<FrameHandle, RenderError>;
}
```

*(For a `tgk-wgpu` implementation, `WgpuBoardRenderer` owns `Gpu` + `Target` + `FramePool` directly — or wraps `tgk_wgpu::GpuCanvas`'s 60-line `Target`/`read_back` pattern — so both CPU and GPU backends share the exact same `render(&mut self, size) -> Result<FrameHandle, RenderError>` return contract and `app.present(surface, handle)` call site!)*

### 4.1 Architecture Trade-Off Comparison

| Architecture Option | SSH / Headless Reliability | Local macOS / Linux GPU Speed | Transitive Crate Weight (`pcb-tui`) | Implementation & Parity Maintenance |
| :--- | :--- | :--- | :--- | :--- |
| **Option A: `tgk-wgpu`-only** | **Fails** (`NoAdapter`) on stripped Linux SSH servers; relies on Mesa Lavapipe/`llvmpipe` when no GPU is present. | Excellent (`< 2 ms` render + UMA readback on Metal / discrete Vulkan). | Heavy (+69 crates from `wgpu 31` + `naga`). | Low-Medium (~200 LOC WGSL ported 1:1 from `shaders.ts` + ~500 LOC `wgpu` setup). |
| **Option B: Pure-Rust CPU-only behind `BoardRenderer`** (Purpose-built Tile SDF+Scanline or `vello_cpu`) | **100% universal** — zero OS GPU/Vulkan/EGL/Mesa dependencies anywhere (local, SSH, Docker, CI). | Strong (`~3–15 ms` estimated on 4–8 cores at `1080p`; **must verify empirically on `combined_unit`**). | **Minimal** (`0` extra crates for purpose-built beyond `rayon`; ~`40` for `vello_cpu`). | **Single backend** to test & maintain; zero GPU/CPU pixel-divergence surface. |
| **Option C: Hybrid behind `BoardRenderer`** (`CpuBoardRenderer` default/fallback + feature-gated `WgpuBoardRenderer`) | **100% universal** — auto-selects hardware `tgk-wgpu` (`IntegratedGpu`/`DiscreteGpu`/`VirtualGpu`) when present, **explicitly skips `DeviceType::Cpu`** (Lavapipe/`llvmpipe`), and falls back to `CpuBoardRenderer` on headless SSH hosts or `--backend cpu`. | Best of both worlds locally (`< 2 ms` Metal/Vulkan) and remotely (fast pure-Rust CPU without Mesa). | Optional: default build can keep `wgpu` off (or opt-in feature `wgpu`). | **Highest** (~2× renderer code + dual golden-image parity tests, the exact reason ADR-0017 rejected dual WebGL2 + Canvas 2D in v1). |

### 4.2 Shared Geometry Prep Across Backends

Whether `pcb-tui` ships Option B (CPU-only in v1) or Option C (Hybrid), **both backends share 100% of scene preparation**:
- **Coordinate frame:** Board-center-relative `f32` mm (`(coord_nm - origin_nm) * 1e-6`), giving `~3.8 nm` precision at `±50 mm` from center while `Camera` retains `f64` nanometers (`[1e-8, 1e-2]` px/nm).
- **Universal `32 B` (`8 × f32`) SDF instances:** `CAPSULE`, `CIRCLE`, `ROUNDRECT` buffers grouped by layer/range (`StaticBoardData` + `DynamicFrameData`) feed both a `wgpu` instanced vertex buffer and a CPU tile-binned SDF rasterizer directly without re-encoding!
- **Dirty flags / revisions:** Static board encoded once on fixture load; dynamic tracks/vias updated on `(run_id, evicted_count, frame_index)` change; **Filled Copper Zones** updated only when `FrameSnapshot::pour_revision` changes (tri-state `Unchanged` / `Cleared` / `Updated`).
- **One deliberate divergence to keep clean:** If the CPU rasterizer uses direct **even-odd scanline fill** (purpose-built or `vello_cpu`), it consumes raw `FilledPolygon` rings (board-center-relative `f32` mm) with **zero `earcutr` triangulation**, whereas `wgpu` consumes `earcutr`-triangulated indexed meshes on `pour_revision` changes. Storing raw `f32` mm polygon rings in `SceneData` and running `earcutr` lazily inside `WgpuBoardRenderer` (only when the GPU backend is active) gives each backend its optimal representation with zero wasted work!

### 4.3 Recommendation for Wayfinder Sequencing

1. **Adopt the pluggable `BoardRenderer` trait in `crates/pcb-tui`**, keeping `tgk` with `default-features = false` (no `ladybird`).
2. **Run a small `wayfinder:prototype` benchmark on `combined_unit`** comparing the two strongest CPU candidates directly into a `1920×1080` and `2560×1440` `RGBA8` `FrameBuffer`:
   - **Candidate 1:** Purpose-built pure-Rust `64×64` tile analytic-SDF + even-odd scanline polygon rasterizer (`rayon`, `#![forbid(unsafe_code)]`).
   - **Candidate 2:** `vello_cpu` `0.5.0` (`default-features = false, features = ["std", "u8_pipeline", "multithreading"]`).
   - *(Optional baseline: `tiny-skia` `0.12.0` if desired to confirm single-threaded scaling limits.)*
3. **Decision gate from the benchmark:**
   - If a CPU backend hits **`< 16 ms` (`p95`) at `1920×1080` on `combined_unit`** (remembering that over SSH, `tgk`'s `docs/compatibility.md` caps full-window inline updates around `20–40 fps` anyway, and locally shared-memory `tgk` holds `60 fps`), **ship CPU-only in v1** (Option B) — matching ADR-0017's single-backend discipline, guaranteeing 100% headless SSH reliability with zero Mesa/Vulkan dependencies, and keeping `crates/pcb-tui`'s build fast and tiny.
   - Only add `tgk-wgpu` as a second backend (Option C, gated behind a Cargo feature) if local HiDPI (`2560×1440`+) pan/zoom on `combined_unit` cannot stay interactive on CPU.

---

## 5. Area 4: Existing Geometry, Color, State, and Shader Reuse in `pcb-router-rs`

### 5.1 Module-by-Module Reuse Inventory

| Source Crate & File | Concrete Reusable Types / Functions | External Deps Coupled? | Reuse Strategy for `pcb-tui` |
| :--- | :--- | :--- | :--- |
| [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs) | `layer_color`, `stackup_layer_color`, `LAYER_COLOR_TOP` (`#ef4444`), `LAYER_COLOR_BOTTOM` (`#3b82f6`), `LAYER_COLOR_INNER` (`#eab308`, `#a855f7`, `#14b8a6`, `#ec4899`), `LAYER_COLOR_UNKNOWN` (`#94a3b8`) | **None** (Tier 0) | **Direct reuse.** Add a tiny RGB hex parser (or `u32`/`[u8; 3]` helper) in `pcb-tui` / shared crate. |
| [`crates/pcb-core/src/`](../../crates/pcb-core/src/) | `Board`, `Rect`, `Point`, `Nm(i64)`, `Polygon`, `FilledPolygon`, `FilledZone`, `Track`, `Via`, `Pad`, `PadShape`, `DrillShape`, `LayerId`, `LayerSet`, `LayerRole` | **None** (Tier 0) | **Direct reuse.** Exact `i64` nm coordinates preserved for `Camera` and AABB culling. |
| [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs) | `TimelineStore`, `TimelineLimits::DESKTOP`, `FrameSnapshot` (`nets`, `locked`, `pours`, `pour_revision`), `NetCopper`, `EventMeta`, `EventKind`, `format_phase` | **None** (`std` + `pcb-core`, Tier 1) | **Direct reuse.** Zero-copy `Arc<NetCopper>` / `Arc<FilledZone>` sharing and `pour_revision` change detection. |
| [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) (506 LOC) | `EngineMode`, `ScrubMode`, `FixtureSelection`, `LayerVisibility`, `RunStatus`, `KeyShortcut`, `resolve_key_shortcut` | **Zero GPUI deps!** (`std` + `pcb-core` only) | **Extract or share directly.** Already explicitly architected as *"Headless application state model (`std` + workspace crates only; zero GPUI deps)"*. |
| [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs) | `resolve_fixtures_dir`, `list_fixtures_in`, `load_fixture_in`, persistent background routing worker (`PourPipeline<GridRouter>` / `PourPipeline<ShapeRouter>`, cooperative cancel, `TimelineStore` watermark polling) | **Zero GPUI deps!** (`std` + workspace crates only) | **Extract or share directly.** Extend with CLI `.kicad_pcb` + companion `.kicad_pro` loading (`pcb_io::load_kicad_pcb` / `KicadLoadOptions`). |
| [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L23-L250) | `Camera` (`f64` nm, `MIN_ZOOM_PX_PER_NM = 1e-8`, `MAX_ZOOM_PX_PER_NM = 1e-2`, `FIT_PADDING_FACTOR = 1.10`, `world_to_local_px`, `local_px_to_world`, `pan_by_px`, `zoom_at_local_px`, `fit_board`, `visible_world_aabb`), `WorldAabb`, `parse_hex_rgb`, `MIN_COPPER_CIRCLE_RADIUS_PX = 0.75`, `MIN_DRILL_RADIUS_PX = 0.5` | Only `Camera::world_to_window` touches `gpui_kit` | **Extract pure `Camera` + `WorldAabb`** (identical math also mirrored in [`web/src/renderer/camera.ts`](../../web/src/renderer/camera.ts)). |
| [`crates/pcb-wasm/src/triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs) (377 LOC) | `nm_to_rel_mm`, `nm_len_to_mm`, `nm_half_to_mm`, `triangulate_polygon`, `triangulate_filled_polygon`, `triangulate_rect` (`#![forbid(unsafe_code)]`) | **Zero `wasm-bindgen` deps!** (`pcb-core` + `earcutr` only) | **Direct reuse** if any backend uses `earcutr` (`tgk-wgpu` or triangle-based CPU). Already handles holes, **Keyhole Seams**, and `u32` overflow validation. |
| [`crates/pcb-wasm/src/encode.rs`](../../crates/pcb-wasm/src/encode.rs) (1,686 LOC) | `StaticBoardData`, `DynamicFrameData`, `PourPayload`, `LayerMeta`, `IndexRange`, `InstanceRange`, `PadDrillRanges`, `SDF_INSTANCE_STRIDE = 8`, `push_capsule`, `push_circle`, `push_roundrect`, `push_pad_shape`, `encode_static_board`, `encode_dynamic_frame` (`#![forbid(unsafe_code)]`) | **Zero `wasm-bindgen` deps!** (`pcb-core` + `pcb-trace` + `earcutr` only) | **High-value shared encoder candidate** (e.g., extracting pure-Rust geometry encoding into a shared helper crate consumed by both `pcb-wasm` and `pcb-tui`, keeping JSON serialization in `pcb-wasm`). *Note:* `encode.rs:260-276` currently approximates `PadShape::Polygons` as rotated bounding rects; routing `PadShape::Polygons` into the polygon mesh/ring bucket yields exact parity with [`pcb-ui/src/canvas.rs:1192-1196`](../../crates/pcb-ui/src/canvas.rs#L1192-L1196) for both web and TUI! |
| [`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts) & [`webgl2.ts`](../../web/src/renderer/webgl2.ts) | 3-shader pipeline (`POLY`, `SDF`, `BLIT`), exact palette constants (`#0f172a`, `#0d2219`, `#facc15`, `#f97316`/`0x38`, `#fb923c`, `#d4a017`/`0xeb`, `#e2e8f0`, pours `0x40`, tracks `0xe6`, SMD pads `0xeb`) | TypeScript / GLSL ES 3.00 | **Direct 1:1 blueprint** for WGSL (`tgk-wgpu`) and analytic SDF math in CPU rasterizer. |

### 5.2 Direct GLSL (`shaders.ts`) → WGSL (`tgk-wgpu`) Translation Assessment

Should `tgk-wgpu` be adopted (either in v1 hybrid or v2), [`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts) (183 LOC of GLSL ES 3.00) translates **almost mechanically** to ~200 LOC of WGSL with three minor WebGPU improvements:

1. **Vertex & Instance Attributes (`POLY` and `SDF`):** Identical 2-float `POLY` vertices (`VertexFormat::Float32x2`) + `IndexFormat::Uint32` indices, and identical `32 B` (`2 × Float32x4`) `SDF` instance buffers (`VertexStepMode::Instance`) with a 4-vertex `TriangleStrip` quad. Unlike WebGL2 (which had to rebind `vertexAttribPointer` offsets for non-zero base instances in [`webgl2.ts:837-843`](../../web/src/renderer/webgl2.ts#L837-L843)), `wgpu::RenderPass::draw(0..4, range.offset..(range.offset + range.count))` natively supports `first_instance`!
2. **NDC & Texture-Coordinate Parity:** In `POLY` and `SDF`, NDC Y-flip (`1.0 - (ly / viewport_px.y) * 2.0`) is identical between OpenGL and WebGPU (`+Y` up in clip space). In `BLIT`, WebGPU texture UV `(0, 0)` is top-left (vs. bottom-left in OpenGL), so `v_uv = vec2(pos.x * 0.5 + 0.5, 0.5 - pos.y * 0.5)` replaces `pos * 0.5 + 0.5` (`shaders.ts:161`).
3. **Cleaner `4×` MSAA Offscreen Compositing:** Instead of WebGL2's separate `msaaFbo` + `gl.blitFramebuffer` → `resolveFbo` (`webgl2.ts:865-887`), `wgpu` resolves a reusable `4×` MSAA `Rgba8Unorm` texture directly into a single-sample `Rgba8Unorm` resolve texture via `RenderPassColorAttachment { view: &msaa_view, resolve_target: Some(&resolve_view), .. }` in a single render pass, followed by the `BLIT` fullscreen triangle onto an **`Rgba8Unorm` view** of `tgk_wgpu::GpuFrame::texture` (`BlendState::PREMULTIPLIED_ALPHA_BLENDING`).

---

## 6. Summary of Open Questions for Prototype / Decision Tickets

1. **Empirical `combined_unit` CPU benchmark (`wayfinder:prototype`):** Measure wall-clock frame time (`p50`/`p95`, pan, zoom, and timeline scrub) and peak RSS at `1920×1080` and `2560×1440` (`RGBA8` `FrameBuffer`) for:
   - Purpose-built `64×64` tile analytic-SDF + even-odd scanline polygon rasterizer (`rayon`, `#![forbid(unsafe_code)]`)
   - `vello_cpu` `0.5.0` (`u8_pipeline` + `multithreading`)
   - *(Optional)* `tgk-wgpu` on local hardware Metal/Vulkan vs. software `llvmpipe`/Lavapipe to quantify readback overhead.
2. **Code-sharing boundary:** Decide whether to extract a lightweight pure-Rust internal crate (e.g., `crates/pcb-view` or `crates/pcb-scene`) for `state.rs`, `Camera`, `platform.rs` worker, and `encode.rs` so `pcb-ui`, `pcb-wasm`, and `pcb-tui` avoid three-way drift (while honoring ADR-0013's crate-tier rules so `earcutr` or GUI deps never enter root core/mutated crates).
