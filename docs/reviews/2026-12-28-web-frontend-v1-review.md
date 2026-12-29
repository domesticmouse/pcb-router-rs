# Web Frontend v1 Implementation Review — 2026-12-28

- **Commits reviewed:** `f016e88..ae1baf5` (PR #237 `feat/web-frontend-v1`, 15 commits, 73 files changed, +13,525 / -175 lines)
- **Originating map & tickets:** #218 (decisions #219–#228, implementation slices #230–#236)
- **Authoritative specs:** [web_frontend.md](../designs/web_frontend.md), [ADR-0013](../adr/0013-workspace-dependency-policy.md), [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md), [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md)
- **Method:** Two-axis code review (**Standards** and **Spec** evaluated independently in parallel)

---

## Standards

**Sources checked:** [AGENTS.md](../../AGENTS.md), [GLOSSARY.md](../../GLOSSARY.md), [domain.md](../agents/domain.md), [ADR-0013](../adr/0013-workspace-dependency-policy.md), [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md), [ADR-0017](../adr/0017-webgl2-board-renderer-and-worker-triangulation.md), workspace & crate manifests ([Cargo.toml](../../Cargo.toml), [crates/pcb-wasm/Cargo.toml](../../crates/pcb-wasm/Cargo.toml), [crates/pcb-wasm/deny.toml](../../crates/pcb-wasm/deny.toml)), and the Fowler *Refactoring* ch. 3 smell baseline. Tooling-enforced checks (`rustfmt`, `clippy -D warnings`, `cargo deny check licenses`, `svelte-check`, `tsc --noEmit`, `eslint`, `prettier`, `web/scripts/check-licenses.mjs`) were skipped.

### Passing Highlights

- **ADR-0013 (Workspace Dependency Policy & Crate Tiers):** `pcb-core` stays strictly zero-dep (`color.rs` and `time.rs` are `std`-only); `pcb-pour` gates `rayon` behind default feature `parallel`; `crates/pcb-wasm` is excluded in root [Cargo.toml](../../Cargo.toml#L16), carries a standalone `Cargo.lock` (no `rayon`, `web-sys`, `console_error_panic_hook`, or `serde-wasm-bindgen`), enforces `unsafe_code = "deny"` with `#![forbid(unsafe_code)]` on all 4 internal modules (`encode.rs`, `runtime.rs`, `session.rs`, `triangulate.rs`), zero hand-written `unsafe`, and enforces `deny.toml` in [web.yml](../../.github/workflows/web.yml#L90).
- **ADR-0016 (Web Stack & JS Dependency Policy):** All Node/JS configs stay strictly under `web/`; runtime `dependencies` contains only `svelte`; Svelte 5 runes-only (`compilerOptions.runes: true`); imperative objects (`WebGL2BoardRenderer`, `ViewportController`, `Camera`, `WorkerController`, geometry `TypedArray`s) live strictly outside Svelte `$state` proxies; [check-licenses.mjs](../../web/scripts/check-licenses.mjs) enforces runtime licenses strictly via `--prod` before dev-only exceptions.
- **ADR-0017 (WebGL2 Renderer & Worker Triangulation):** Imperative `BoardRenderer` exposes the exact 7-method seam; `WebGL2UnavailableError` renders a diagnostic panel with no Canvas 2D fallback; `Camera` stays in `f64` nm (`[1e-8, 1e-2]`, 5% fit); GPU buffers use board-center-relative `f32` mm; 6-stage z-order + `min(4, MAX_SAMPLES)` MSAA offscreen FBO compositing + retained typed arrays for `webglcontextrestored` recovery; `Session` retains no pour mesh cache.
- **GLOSSARY.md override:** Sidebar overlay labels (`Outline / Cutouts`, `Copper Pours`) are explicitly mandated by [web_frontend.md](../designs/web_frontend.md#L212) for `pcb-ui` parity.

### (a) Hard Violations (Documented Standards)

1. **Missing relative Markdown source links in updated ADR** — [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md#L17)
   - **Standard:** [AGENTS.md](../../AGENTS.md#L13) — *"When authoring or updating ADRs and design docs (`docs/adr/`, `docs/designs/`), link directly to the implementing source files with relative Markdown links so drift checks stay fast and cheap."*
   - **Hunk:**
     ```markdown
     verified automatically in `.github/workflows/web.yml` by `web/scripts/check-licenses.mjs`.
     ```
   - **Fix:** Link both newly implemented files with relative Markdown links (`../../.github/workflows/web.yml` and `../../web/scripts/check-licenses.mjs`).

### (b) Judgement Calls (Fowler Smell Baseline)

#### Duplicated Code

1. **Dead verbatim duplicate: `createDefaultVisibility` vs `createVisibility`** — [types.ts](../../web/src/renderer/types.ts#L111-L124) vs [visibility.ts](../../web/src/state/visibility.ts#L24-L37)
   - Character-for-character identical; `createDefaultVisibility` has zero call sites anywhere in `web/` and can be deleted.

2. **Dead, slightly divergent duplicate: `selectDefaultFixture` vs `pickDefaultFixture` (+ repeated `DEFAULT_FIXTURE_ID`)** — [controller.ts](../../web/src/worker/controller.ts#L82), [L113-L117](../../web/src/worker/controller.ts#L113-L117) vs [query.ts](../../web/src/url/query.ts#L3), [L40-L45](../../web/src/url/query.ts#L40-L45) (plus `'kick_drum'` literal in [workbench.svelte.ts](../../web/src/state/workbench.svelte.ts#L21))
   - `selectDefaultFixture` has zero call sites and already diverges in fallback ordering (`entries[0]` vs lexicographically smallest `id`). Delete `selectDefaultFixture` and share `DEFAULT_FIXTURE_ID` from one place.

3. **3× duplicated `pinnedMissedPourUpdate` frame-patching & 2× duplicated `latestFrame` tracking** — [controller.ts](../../web/src/worker/controller.ts#L233-L238), [L781-L795](../../web/src/worker/controller.ts#L781-L795), [L819-L834](../../web/src/worker/controller.ts#L819-L834)
   - Both `progress` and `runComplete` duplicate the `latestFrame`/`latestEventMeta`/`latestPours`/`pinnedMissedPourUpdate` update block, and the conditional pour-patching block is repeated 3×. Extract `recordIncomingFrame(frame, meta)` and `emitLiveFrame(frame)` helpers.

4. **Duplicated frame-handle extraction and 5× error-posting blocks** — [router.worker.ts](../../web/src/worker/router.worker.ts#L149-L177) vs [L243-L272](../../web/src/worker/router.worker.ts#L243-L272), plus `classifyWorkerError` + `post({ type: 'error', ... })` at [L95-L101](../../web/src/worker/router.worker.ts#L95-L101), [L137-L144](../../web/src/worker/router.worker.ts#L137-L144), [L168-L175](../../web/src/worker/router.worker.ts#L168-L175), [L231-L238](../../web/src/worker/router.worker.ts#L231-L238), and [L262-L269](../../web/src/worker/router.worker.ts#L262-L269)
   - Extract `postFrameFromHandle(runId, handle)` and `postError(err, defaultKind, ids)` helpers to ensure consistent `handle.free()` and panic-message clearing.

5. **4× duplicated fallback `EventMeta` literal** — [session.rs](../../crates/pcb-wasm/src/session.rs#L128-L134), [L244-L250](../../crates/pcb-wasm/src/session.rs#L244-L250), [L335-L341](../../crates/pcb-wasm/src/session.rs#L335-L341), [L391-L397](../../crates/pcb-wasm/src/session.rs#L391-L397)
   - Extract a small `fn fallback_event_meta(index: usize) -> EventMeta` helper.

6. **Duplicated polygon-or-rect fill+stroke encoding** — [encode.rs](../../crates/pcb-wasm/src/encode.rs#L343-L366) (Board Substrate) vs [L404-L418](../../crates/pcb-wasm/src/encode.rs#L404-L418) (Keepouts)
   - Extract `encode_poly_or_rect(...)` for the shared `>= 3`-vertex polygon vs bounding-rect fallback triangulation + ring stroke pattern.

7. **Duplicated `DynamicFrameData` FFI getters** — [`EncodedFrame`](../../crates/pcb-wasm/src/lib.rs#L126-L164) vs [`EncodedRunResult`](../../crates/pcb-wasm/src/lib.rs#L173-L209)
   - Five getters (`meta_json`, `tracks_buffer`, `vias_buffer`, `pour_vertices`, `pour_indices`) repeat identical `PourPayload` match arms across both `#[wasm_bindgen]` structs. Delegate to helper methods on `DynamicFrameData` or expose `take_frame() -> EncodedFrame`.

8. **Duplicated `wasm-bindgen` lockfile `awk` parser** — [action.yml](../../.github/actions/build-web/action.yml#L29-L36) and [build-wasm.sh](../../web/scripts/build-wasm.sh#L42-L49)
   - Identical 8-line `awk` script parses `crates/pcb-wasm/Cargo.lock` in both files; a `--print-wbg-version` flag on `build-wasm.sh` (or a shared helper) keeps one source of truth.

#### Data Clumps

9. **Repeated camera uniform parameters & VAO-to-VBO reverse lookup** — [`WebGL2BoardRenderer`](../../web/src/renderer/webgl2.ts#L377-L564) and [`drawSdfRange`](../../web/src/renderer/webgl2.ts#L831-L860)
   - `(panXMm, panYMm, zoomPxPerMm[, pxMm])` travels across all 13 draw calls in `render()`, and `drawSdfRange` reverse-looks up `instVbo` by `vao === ...` identity checks. Bundle a per-frame `FrameTransform` object and pair `{ vao, vbo }` into a small `SdfBufferBinding`.

10. **5-argument positional `setTelemetry(...)` clump** — [`setTelemetry`](../../web/src/worker/controller.ts#L562-L583) (~12 call sites, e.g. [L222-L228](../../web/src/worker/controller.ts#L222-L228), [L251-L257](../../web/src/worker/controller.ts#L251-L257), [L279-L285](../../web/src/worker/controller.ts#L279-L285), [L383-L389](../../web/src/worker/controller.ts#L383-L389), [L540-L546](../../web/src/worker/controller.ts#L540-L546), [L657](../../web/src/worker/controller.ts#L657), [L896-L902](../../web/src/worker/controller.ts#L896-L902))
    - Many call sites pass 4–5 unchanged `this.*` fields back just to re-emit or change `status`. A `notifyTelemetry()` / `patchTelemetry(partial)` helper removes the repetition.

#### Primitive Obsession

11. **Magic `u32::MAX` / `0xffff_ffff` sentinel for optional `known_pour_revision`** — [lib.rs](../../crates/pcb-wasm/src/lib.rs#L283-L293), [encode.rs](../../crates/pcb-wasm/src/encode.rs#L656), [controller.ts](../../web/src/worker/controller.ts#L14), [L301](../../web/src/worker/controller.ts#L301)
    - `wasm-bindgen` natively supports `Option<u32>` (`number | undefined` in JS/TS); the `u32::MAX` sentinel also collides with `u32::try_from(snapshot.pour_revision).unwrap_or(u32::MAX)` in [encode.rs](../../crates/pcb-wasm/src/encode.rs#L656).

12. **Stringly-typed `mode: &str` with redundant validation + `unreachable!`** — [session.rs](../../crates/pcb-wasm/src/session.rs#L272), [L290](../../crates/pcb-wasm/src/session.rs#L290), [L301-L325](../../crates/pcb-wasm/src/session.rs#L301-L325)
    - Parse into an internal `enum RouteMode { Grid, Shape }` before constructing `TimelineStore` to eliminate redundant string checks and `unreachable!`.

#### Speculative Generality / Dead Code

13. **Unused CSS custom property `--status-ready`** — [tokens.css](../../web/src/styles/tokens.css#L19)
    - `RunStatus` has no `'Ready'` variant and nothing in `web/` references `--status-ready`.

#### Divergent Change & Minor Doc/Terminology Lag

14. **Mixed HTTP catalog helpers & minor doc/glossary lag:**
    - [`fetchFixtureIndex`](../../web/src/worker/controller.ts#L87-L111) and `selectDefaultFixture` handle HTTP fixture catalog concerns inside `worker/controller.ts` rather than a fixture/URL module.
    - [check-licenses.mjs](../../web/scripts/check-licenses.mjs#L5-L6) top comment still mentions only `BlueOak-1.0.0`, omitting the `lightningcss` (`MPL-2.0`) and `argparse` (`Python-2.0`) dev-only exceptions at [L39-L47](../../web/scripts/check-licenses.mjs#L39-L47).
    - Docstrings in [lib.rs](../../crates/pcb-wasm/src/lib.rs#L147) (also L156, L194, L202) and [encode.rs](../../crates/pcb-wasm/src/encode.rs#L322) say `"copper pour"` / `"copper pours"` where [GLOSSARY.md](../../GLOSSARY.md#L95-L97) prefers **Filled Copper Zones**.

---

## Spec

### Compliant Areas

- **Core WASM & `pcb-wasm` boundary (§1, ADR-0013):** `pcb_core::time::ElapsedTimer` + `register_wasm_clock` + `duration_to_ms` ([time.rs](../../crates/pcb-core/src/time.rs)), all 21 `Instant::now()` sites & 3 `duration_to_ms` helpers migrated across `pcb-router-grid`, `pcb-router-shape`, `pcb-pour`; `pcb-pour` `parallel` feature gating; `layer_color`/`stackup_layer_color` moved to `pcb-core` and re-exported by `pcb-svg`; `format_phase` & `EventMeta::format_label` added to `pcb-trace`; `crates/pcb-wasm` excluded with standalone `Cargo.lock`, `deny.toml`, zero hand-written `unsafe`, and untouched root `Cargo.lock`, `crates/pcb-ui`, and `crates/pcb-ui-egui`.
- **Triangulation, binary wire protocol & `TimelineStore` (§3):** Worker-side `earcutr`, board-center-relative `f32` mm coordinates, `8 × f32` SDF layout (tag at index 6), `serde`-free `meta_json()` escaping, `Transferable[]` zero-copy posting, tri-state `pour_revision` diffing, 33 ms progress throttle with immediate `PhaseStarted`/`PoursUpdated` flush, and exact `WorkerRequest`/`WorkerResponse` unions in [protocol.ts](../../web/src/worker/protocol.ts).
- **WebGL2 `BoardRenderer` & `ViewportController` (§4, ADR-0017):** 7-method imperative `BoardRenderer`, `POLY`/`SDF`/`BLIT` 3-shader pipeline with `min(4, MAX_SAMPLES)` MSAA FBO premultiplied compositing, 6-stage `pcb-ui` z-order & colors/alphas, `f64` nm `Camera` (`[1e-8, 1e-2]`, 5% `fitBoard`), retained typed-array `webglcontextlost`/`webglcontextrestored` recovery, WebGL2-unavailable diagnostic panel.
- **Workbench UX, deep links & `pcb-bench` (§5):** 4-region `100dvh` dark CAD shell, Svelte 5 runes-only, strict TypeScript, 4 Hz elapsed ticker, `220 px` layer/overlay sidebar, `44 px` stationary timeline bar, modifier/focus-guarded global shortcuts, `?fixture=`/`?mode=` allowlist + `pcb-bench` alias resolution + `replaceState` sync, and all 3 `./viewer/` link sites in [dashboard.html](../../crates/pcb-bench/templates/dashboard.html) (zero on synthetic scenarios).
- **Build, CI, Pages & E2E (§6–§7):** `build-wasm.sh` 3-step pipeline, Vite inline fixture plugin (`base: './'`, `worker: { format: 'es' }`, traversal rejection), [action.yml](../../.github/actions/build-web/action.yml), [web.yml](../../.github/workflows/web.yml), [pages.yml](../../.github/workflows/pages.yml) (Rust-only PR `build`, parallel `build-web`, fail-closed `assemble-pages` → `deploy`), and 6-scenario `gl.readPixels` Playwright suite with strict `/viewer/` mount.

### (a) Missing or Partial Requirements

None (**0 findings**).

### (b) Unasked-for Behaviour (Scope Creep)

1. **Unilateral relaxation of ADR-0016 license policy to permit `MPL-2.0` (`lightningcss`) and `Python-2.0` (`argparse`) in `devDependencies`**
   - **Spec (at `f016e88`):** [ADR-0016](../adr/0016-web-frontend-stack-and-js-dependency-policy.md#L17) required permissive `Apache-2.0`-compatible SPDX licenses across both `dependencies` and `devDependencies` (allowing only `BlueOak-1.0.0` as a dev-only exception) and explicitly forbade copyleft including `MPL-2.0`; [web_frontend.md](../designs/web_frontend.md#L290) similarly specifies an *"Apache-2.0-compatible SPDX allowlist"*.
   - **Implementation:** Commit `5d594e6` amended ADR-0016 inline and added [`isDevOnlyPackageException`](../../web/scripts/check-licenses.mjs#L39-L47) allowing `lightningcss`/`lightningcss-*` (`MPL-2.0`, transitive from Vite 8) and `argparse` (`Python-2.0`, transitive from ESLint 9) in `devDependencies` (excluded from production via the `--prod` check at [L132-L151](../../web/scripts/check-licenses.mjs#L132-L151)). Practically necessary for Vite 8 + ESLint 9, but worth explicit human sign-off and syncing [web_frontend.md](../designs/web_frontend.md#L290).

2. **Operational `.cargo/mutants.toml` exclusion for `register_wasm_clock`**
   - **Spec:** Slice 0 Target Files ([web_frontend.md](../designs/web_frontend.md#L343-L362)) did not list `.cargo/mutants.toml`.
   - **Implementation:** [.cargo/mutants.toml](../../.cargo/mutants.toml#L32-L33) excludes `register_wasm_clock` (`#[cfg(target_arch = "wasm32")]` in [time.rs](../../crates/pcb-core/src/time.rs#L23-L26)) from native `cargo-mutants` sweeps. Low-risk and operationally justified.

### (c) Wrong / Buggy / Mismatched Implementations

1. **[HIGH] Mode switching during `Loading` desynchronizes UI/URL from `WorkerController` and can leak a live routed run under `KiCad Reference`**
   - **Spec:**
     - [web_frontend.md](../designs/web_frontend.md#L118-L119): *"Every fixture switch, mode switch, `Run`, or `Stop` aborts any in-flight fixture `fetch()` via `AbortController`. A 1-slot `pendingIntent` coalesces rapid user actions while a fresh worker boots (`init(wasmUrl)` → `ready`), executing only the latest intent once `ready` arrives."*
     - [web_frontend.md](../designs/web_frontend.md#L125): *"Always terminate & respawn on: (a) switching to a different fixture"*
     - [web_frontend.md](../designs/web_frontend.md#L134): *"Switching to `KiCad Reference` while `Running` terminates the run, enters `Idle`, and displays reference copper."*
   - **Implementation:** [Toolbar.svelte](../../web/src/components/Toolbar.svelte#L49) and [L107](../../web/src/components/Toolbar.svelte#L107) keep the 3-way mode buttons enabled as soon as `fixtures.length > 0`, even while `status === 'Loading'`, exposing three broken paths across [App.svelte](../../web/src/App.svelte#L51-L67) and [controller.ts](../../web/src/worker/controller.ts#L452-L521), [L758-L775](../../web/src/worker/controller.ts#L758-L775):
     1. **Initial load (`committedFixture === null`) → click `GridRouter` or `ShapeRouter`:** `App.svelte` mutates `workbench.mode` and rewrites the URL to `?mode=grid`, while [`startRun`](../../web/src/worker/controller.ts#L452-L454) silently returns because `!this.committedFixture`. The initial reference load completes and displays reference copper while the toolbar and URL claim `GridRouter`.
     2. **Initial routed deep-link load (`committedFixture === null`, `inFlightLoad !== null`) → click `KiCad Reference`:** [`switchToReference`](../../web/src/worker/controller.ts#L499-L502) sets `Idle` and returns without clearing `inFlightLoad`, advancing `activeRequestId`, or terminating the worker. When `boardLoaded` arrives, [L769-L773](../../web/src/worker/controller.ts#L769-L773) still executes `load.afterLoad` (`dispatchStartRun`), launching a live routed run while `workbench.mode === 'reference'`.
     3. **In-flight fixture switch A → B (`committedFixture === A`, `inFlightLoad` parsing B) → click `GridRouter`:** `App.svelte` snaps `selectedFixtureId` back to A, and [`startRun`](../../web/src/worker/controller.ts#L467) does not terminate the worker already parsing B, enqueuing `loadBoard(A)` behind `loadBoard(B)` on the same worker heap (violating §2.3(a)).

2. **[LOW-MEDIUM] Rapid post-run `<` / `>` / `ArrowLeft` / `ArrowRight` stepping drops repeated steps while a `getFrame` round-trip is in flight**
   - **Spec:** [web_frontend.md](../designs/web_frontend.md#L216), [L223](../designs/web_frontend.md#L223) — smooth post-run stepping via `<`, `>`, and `Left`/`Right`.
   - **Implementation:** [`handleStepTimeline`](../../web/src/App.svelte#L102-L110) computes `workbench.currentFrameIndex + delta` from the last *rendered* index, which [`WorkerController`](../../web/src/worker/controller.ts#L267-L309) only updates when `frameData` arrives. Rapid presses while a `getFrame` (especially across a `pour_revision` boundary triggering `earcutr` re-triangulation) is in flight repeatedly request the same `nextIndex` instead of advancing.

3. **[LOW] Pinning `ScrubMode` before the first `progress` frame causes `runComplete` to mismatch `eventMeta` vs `currentFrameIndex` (and strands a 1-event run on `Live`)**
   - **Spec:** [web_frontend.md](../designs/web_frontend.md#L182-L183) — *"clicking `Live` while `Pinned` switches back to `FollowLive` and jumps to the latest frame... `WorkerController` swaps the rendered canvas frame only when `ScrubMode === 'FollowLive'`."*
   - **Implementation:** In [controller.ts](../../web/src/worker/controller.ts#L843-L849), if pinned before any `progress` frame arrives (`eventMeta === null`, `currentFrameIndex === 0`), `runComplete` sets `this.eventMeta ?? msg.eventMeta`, showing the final event's label/phase while the timeline stays at `1 / N` and the canvas hasn't rendered frame 0; if `totalEvents === 1`, clicking `Live` ([L221](../../web/src/worker/controller.ts#L221)) sees `0 !== 0` as false and never fetches frame 0.

#### Intentional Minor Deviations (Non-Bugs)

- **Failed `init` skips eager respawn** ([controller.ts](../../web/src/worker/controller.ts#L889-L893)): [web_frontend.md](../designs/web_frontend.md#L138) says fatal errors including failed `init` eagerly respawn; skipping eager respawn for `msg.kind === 'init'` avoids an infinite broken-WASM respawn loop while recovering lazily on the next user action.
- **`WasmSession::start_run` returns `EncodedRunResult`** ([lib.rs](../../crates/pcb-wasm/src/lib.rs#L262-L279)): [web_frontend.md](../designs/web_frontend.md#L165) sketches `Result<EncodedFrame, JsValue>`; `EncodedRunResult` carries `run_meta_json()` (`totalEvents`, `elapsedMs`, `eventMeta`) required for `runComplete` in §3.1 ([L156](../designs/web_frontend.md#L156)).

---

## Summary

- **Standards:** 15 findings (1 doc-only hard violation, 14 judgement calls) — worst: 3× duplicated `pinnedMissedPourUpdate` / `latestFrame` handling and dead drifting duplicates centered on [controller.ts](../../web/src/worker/controller.ts#L233-L238).
- **Spec:** 5 findings (0 missing, 2 scope additions, 3 bugs/mismatches) — worst: mode switching during `Loading` in [Toolbar.svelte](../../web/src/components/Toolbar.svelte#L49) / [App.svelte](../../web/src/App.svelte#L51-L67) / [controller.ts](../../web/src/worker/controller.ts#L452-L521) can desync UI/URL, leak a live routed run under `KiCad Reference`, or reuse a worker heap across two fixtures.
