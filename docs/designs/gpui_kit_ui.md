# Interactive GPUI-Kit PCB Viewer and Routing Timeline

*   **Author:** Brett Morgan
*   **Status:** Proposed
*   **Date:** 2026-12-28

--------------------------------------------------------------------------------

## Overview

`pcb-router-rs` currently inspects boards and routing runs through static dark-theme SVGs (`pcb-svg`) and a static HTML comparison site (`pcb-bench`). That output is useful for automated regression tracking and GitHub Pages publishing, but it only shows the final routed state as a flat image.

This design introduces a native desktop viewer built with `gpui-kit` (targeting macOS in v1, while isolating filesystem I/O and background threads so a future `wasm32-unknown-unknown` browser build remains viable). The application loads the repository's existing KiCad fixtures, lets the user switch between `GridRouter` and `ShapeRouter` (running through `PourPipeline` to match `pcb-bench`), interactively pan and zoom across the board, toggle individual copper and structural layers on and off, and scrub backward and forward through an in-memory recording of the live routing run using a video-like time slider.

## The Problem

When developing, comparing, or debugging PCB routing engines in `pcb-router-rs`, static SVGs break down in two places:

1. **Dense board inspection is clumsy.** Real fixtures such as `drum_sequencer` (188 nets) and `combined_unit` (312 nets, 564 footprints, 4 copper layers) pack overlapping tracks, vias, pads, keepouts, and copper pours into a single image. Without interactive pan, zoom, and per-layer visibility toggles, it is slow to inspect a specific region or separate signal layers from inner planes and pours.
2. **Routing behavior over time is invisible.** `Router::route` and `SeededRouter::route_seeded` are black-box synchronous calls that return only the final `RouteOutput`. Developers cannot see which nets routed cleanly on pass 1, which nets triggered PathFinder rip-up-and-reroute cycles, how `post_opt` reshaped geometry, or how `PourPipeline` stages (plane fanout, copper fill, dead-copper pruning, stitching vias, and stranded-pad recovery) altered the board.

Solving both problems requires two connected pieces: an opt-in, low-overhead observation seam in the routing libraries that records net-level and pour-stage events in memory, and an interactive GPU-accelerated desktop viewer that renders those events on a scrubbable timeline without breaking Linux CI or slowing down the core workspace.

## Goals

*   **Interactive board navigation:** Smoothly pan and zoom across any of the 10 repository KiCad fixtures (from 11-net `drum_sequencer_riser` up to 312-net, 4-layer `combined_unit`) and fit the board to the viewport on demand.
*   **Layer visibility control:** Toggle individual copper layers (`F.Cu`, inner layers, `B.Cu`) and structural overlays (board outline/cutouts, pads, keepouts, filled copper pours, vias) on and off independently, using `pcb-svg`'s dark-theme layer color palette for visual parity.
*   **Engine switching with pour parity:** Run either `PourPipeline<GridRouter>` or `PourPipeline<ShapeRouter>` on the selected fixture from the UI, matching `pcb-bench` behavior on both poured and non-poured boards.
*   **Live, scrubbable routing timeline:** Record net-level route/rip-up deltas, `post_opt` updates, and `PourPipeline` stages strictly in memory (no trace files written to disk) and scrub backward or forward to any step via a video-like time slider with live follow-head mode.
*   **Responsive execution and cancellation:** Run routing on a background thread so the UI stays responsive, and cancel in-flight runs promptly when the user switches fixtures, switches routing engines, or closes the window.
*   **Zero regression to core workspace and Linux CI:** Keep `pcb-core` free of runtime dependencies, keep `Router::route` and `SeededRouter::route_seeded` unchanged with zero allocation overhead when unobserved, keep `crates/pcb-ui` under `[workspace] exclude` so `ubuntu-latest` CI and `cargo-mutants` remain fast, and validate `crates/pcb-ui` in a dedicated `macos-latest` GitHub Actions job.
*   **WASM-ready boundaries:** Keep fixture loading and background execution behind thin interfaces so the UI state, timeline store, and canvas renderer can later target `gpui_platform_web` without a rewrite.

## Non-Goals

*   **Trace file persistence:** Writing routing histories to disk or loading saved trace files from CLI runs.
*   **Low-level A* frontier capture:** Recording individual A* node pops, open-set expansions, or per-cell cost maps.
*   **Board editing:** Moving components, pads, keepouts, tracks, or vias in the UI.
*   **Router parameter tuning:** Exposing internal router configuration knobs (such as congestion weights, grid pitch, or iteration limits) in the UI.
*   **Arbitrary file loading:** OS file-picker dialogs or loading external `.kicad_pcb` files outside `fixtures/kicad/` in v1.
*   **Browser WASM build in v1:** Shipping or deploying the `wasm32-unknown-unknown` target (and refactoring `Instant::now()` across `pcb-router-*` / `pcb-pour` for WASM) is deferred to a follow-up effort.

## Open Questions

None. (Both initial questions—`TimelineStore` placement in `crates/pcb-trace` and including read-only `KiCad Reference` in the engine selector—were resolved with the author before drafting the Technical Plan.)

## Critical User Journeys (CUJs)

### CUJ 1: Interactive Board and Layer Exploration

*   **Given**: The user launches `pcb-ui` on macOS from the repository workspace and selects a multi-layer fixture (for example, `combined_unit` or `drum_sequencer`).
*   **When**: The user drags to pan, scrolls to zoom into a dense component cluster, and toggles individual copper layers and filled copper pours on and off in the layer panel.
*   **Then**: The viewport updates interactively without freezing, hidden layers and pours disappear immediately while remaining layers stay visible in `pcb-svg` colors, and pressing fit-to-board resets the camera to frame the full board outline.

### CUJ 2: Live Routing Playback and Timeline Scrubbing

*   **Given**: A fixture is loaded and the user starts a run with either `GridRouter` or `ShapeRouter`.
*   **When**: Routing executes in the background, emitting plane fanout, net-level route/rip-up events, `post_opt` updates, and copper pour stages; the user watches the live progress, then drags the time slider backward to an earlier PathFinder iteration and forward again.
*   **Then**: While following live, the canvas updates smoothly as new events arrive without saturating the UI thread. Once the user drags the slider, follow-head mode pauses and the canvas immediately displays the exact tracks, vias, and pours present at that timeline index; dragging back to the live edge (or clicking "Live") resumes following live progress.

### CUJ 3: Engine Flipping and Prompt Cancellation

*   **Given**: A long routing run (such as `combined_unit`) is actively executing on a background thread under `GridRouter`.
*   **When**: The user switches the engine selector to `ShapeRouter`, switches to a different fixture, or quits the application (`Cmd+Q` or closing the last window).
*   **Then**: The active observer returns a cancellation signal at the next net or stage boundary, the background router exits cleanly with `RouteError::Cancelled` without leaking CPU or memory, and the new run starts cleanly (or the application terminates cleanly).

## Technical Plan (Architecture)

### 1. Workspace and Crate Boundaries

The design splits into two layers: pure-Rust, platform-independent observation and timeline indexing inside the main Cargo workspace (tested on `ubuntu-latest` CI and `cargo-mutants`), and the `gpui-kit` desktop application in `crates/pcb-ui` under `[workspace] exclude` (with its own `Cargo.lock`, tested on a dedicated `macos-latest` GitHub Actions job).

```text
Main Cargo Workspace (ubuntu-latest CI + cargo-mutants)
┌─────────────────────────────────────────────────────────────────────────┐
│  pcb-core (std-only, zero runtime deps)                                 │
│   └─ observe: RouteObserver, RouteEvent, RoutePhase, RouteError::Cancelled
│   └─ router:  SeededRouter::route_seeded_observed(...)                  │
│         ▲                 ▲                 ▲                 ▲         │
│         │                 │                 │                 │         │
│   pcb-trace        pcb-router-grid   pcb-router-shape     pcb-pour      │
│   (TimelineStore,   (per-net emit     (PathFinder +       (PourPipeline │
│    FrameView,        when observed)    post_opt events)    stage events)│
│    ScrubMode)                                                           │
│                                                                         │
│   pcb-io (parse_kicad_pcb_str)      pcb-svg (LAYER_COLOR_* palette)     │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ path dependencies
Excluded GUI Crate (macos-latest CI, own Cargo.lock)
┌───────────────────────────────┴─────────────────────────────────────────┐
│  crates/pcb-ui (gpui-kit = "1", gpui = "=0.3.0")                        │
│   ├─ platform/   FixtureProvider (std::fs), RunController (std::thread) │
│   ├─ state/      AppState, LayerVisibility, ScrubMode, RunSession       │
│   ├─ canvas/     Camera (Nm +Y up -> px +Y down), SceneCache, Renderer  │
│   └─ views/      Toolbar, LayerSidebar, BoardCanvas, TimelineBar        │
└─────────────────────────────────────────────────────────────────────────┘
```

### 2. Observation Seam in `pcb-core`

To keep `pcb-core` dependency-free and avoid breaking `pcb-bench`, harness tests, or future PyO3 bindings, observation is strictly opt-in and additive:

*   **Cancellation variant:** Add `RouteError::Cancelled` to `pcb_core::RouteError`.
*   **Event types (`pcb_core::observe`):**
    *   `RoutePhase`: `PlaneFanout`, `SignalRouting`, `PostOpt`, `PourFill`, `PourStitch`, `StrandedRecovery`, `FinalPour`.
    *   `RouteEvent`:
        *   `PhaseStarted { phase: RoutePhase }`
        *   `IterationStarted { iteration: u32, conflicting_nets: usize, unrouted_nets: usize }`
        *   `NetRouted { net: NetId, tracks: Vec<Track>, vias: Vec<Via> }`
        *   `NetRippedUp { net: NetId }`
        *   `LockedCopperAdded { tracks: Vec<Track>, vias: Vec<Via> }` (for plane fanout stubs, stitching vias, and recovery stubs that are not owned by a single reroutable net pass)
        *   `PoursUpdated { zones: Vec<FilledZone> }`
        *   `Finished { stats: RouteStats }`
    *   `RouteObserver` trait:
        ```rust
        pub trait RouteObserver {
            fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()>;
        }
        ```
        Returning `ControlFlow::Break(())` requests prompt cooperative cancellation.
*   **Additive trait method on `SeededRouter`:**
    ```rust
    fn route_seeded_observed(
        &self,
        board: &Board,
        seed: &RouteSeed,
        observer: Option<&mut dyn RouteObserver>,
    ) -> Result<RouteOutput, RouteError> {
        let _ = observer;
        self.route_seeded(board, seed)
    }
    ```
    Existing `Router::route` and `SeededRouter::route_seeded` implementations delegate to `route_seeded_observed(..., None)`. When `observer` is `None`, engines skip all event construction and allocation.

### 3. Engine and Pour Pipeline Instrumentation

*   **`pcb-router-grid`:** Inside the PathFinder loop, check `if let Some(obs) = observer.as_deref_mut()` only at iteration boundaries, net rip-ups, and net completions. On net completion, call the existing `GridEngine::emit_net_geometry(&route, &mut tmp_solution)` to emit real `Track` and `Via` structs for that single net. If `obs.on_event(...)` returns `ControlFlow::Break(())`, unwind immediately with `Err(RouteError::Cancelled)`.
*   **`pcb-router-shape`:** Emit `IterationStarted`, `NetRippedUp`, and `NetRouted` at the same PathFinder boundaries by converting that net's `DynTrack` / `DynVia` to `Track` / `Via`. During `post_opt`, emit `PhaseStarted { phase: RoutePhase::PostOpt }` followed by updated `NetRouted` events for nets whose geometry changed so the final timeline frame matches `RouteOutput` exactly.
*   **`pcb-pour` (`PourPipeline<R>`):** Add `PourPipeline::route_observed(&self, board: &Board, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` (with `Router::route` delegating to `None`). Emit `PhaseStarted`, `LockedCopperAdded` (plane fanout, stitching vias, recovery tracks/vias), and `PoursUpdated` after each pour pass, forwarding `observer` into `self.inner.route_seeded_observed(...)` and short-circuiting immediately on `RouteError::Cancelled`.

### 4. In-Memory Indexed Timeline (`crates/pcb-trace`)

`crates/pcb-trace` is a small, `std`-only workspace crate depending only on `pcb-core`. It stores routing history in memory without duplicating untouched nets on each step:

*   **Data model (`TimelineStore`):**
    *   `events: Vec<EventMeta>` — lightweight per-step metadata (`phase`, `iteration`, `net`, short human-readable label such as `"Iter 4: Route net 17"` or `"PourFill"`).
    *   `net_revisions: Vec<Vec<(usize, Option<Arc<NetCopper>>)>>` — indexed by dense net index (`0..board.nets.len()`), storing `(event_idx, Some(Arc { tracks, vias }))` on `NetRouted` and `(event_idx, None)` on `NetRippedUp`.
    *   `locked_copper_revisions: Vec<(usize, Arc<NetCopper>)>` — cumulative locked tracks/vias from plane fanout, stitching, and recovery.
    *   `pour_revisions: Vec<(usize, Arc<[FilledZone]>)>` — snapshots of filled zones at each `PoursUpdated` stage (typically 2–4 snapshots per run).
*   **Complexity:**
    *   Appending an event is `O(1)` amortized and copies only the single modified net (~10–25 MB total even for 10k events on `combined_unit`).
    *   Seeking to any `event_idx` (forward or backward) runs `partition_point(|&(idx, _)| idx <= event_idx)` once per net (`<= 312` binary searches, taking `< 5 µs`) and returns a borrowed/ref-counted `FrameSnapshot` containing the exact `Arc<NetCopper>` slices, locked copper, and `Arc<[FilledZone]>` active at `event_idx`.
*   **Static Reference Mode:** `TimelineStore::from_static_solution(board, &solution, label)` populates a 1-frame store from `LoadedKicadBoard.reference` so the canvas renderer treats `KiCad Reference`, `GridRouter`, and `ShapeRouter` identically.
*   **Scrubber state (`ScrubMode`):** `ScrubMode::FollowLive` (tracks `store.len().saturating_sub(1)` as new events arrive) vs. `ScrubMode::Pinned(usize)` (freezes the viewed frame when the user drags the slider or steps backward; dragging to the end or clicking "Live" returns to `FollowLive`).

### 5. Desktop UI and Canvas Architecture (`crates/pcb-ui`)

#### Platform Isolation (WASM-Ready Seams)
*   **`FixtureProvider` trait:** Lists available fixtures from `fixtures/kicad/manifest.json` and returns `(pcb_text, Option<pro_text>)` strings to pass into `pcb_io::parse_kicad_pcb_str`. On native desktop, `FsFixtureProvider` reads from disk (locating `fixtures/kicad/` relative to workspace root or `PCB_FIXTURES_DIR`). A future WASM target can supply an embedded or HTTP-fetched provider without touching UI or canvas code.
*   **`RunController`:** Wraps background routing execution on native desktop using `std::thread::spawn`, an `Arc<AtomicBool>` cancellation flag, and a `std::sync::mpsc::Sender<WorkerMessage>` channel. The worker's `RouteObserver` checks the `AtomicBool` on every event (returning `ControlFlow::Break(())` when cancelled) and sends `RouteEvent` batches to the channel. Switching fixtures, switching engines, or closing the app sets the flag and drops the previous handle so the old worker exits at the next net or stage boundary.
*   **UI event coalescing:** A GPUI background timer polls/drains the `mpsc` receiver at ~30–60 Hz, appends batches into `TimelineStore`, and calls `cx.notify()` once per tick rather than once per net event.

#### Window Bootstrap, Layout, and Controls
*   Depend on `gpui-kit = "1"` alone (no direct `gpui` dependency).
*   Bootstrap with `.with_assets(gpui_kit::assets::Assets)`, `gpui_kit::init(cx)`, `Theme::change(ThemeMode::Dark, None, cx)`, and `gpui_kit::open_window(...)`.
*   Wire macOS clean shutdown (`Cmd+Q` action + `cx.on_window_closed` quitting when `cx.windows().is_empty()`), cancelling any active worker thread before exit.
*   **Layout:**
    *   **Top toolbar:** Fixture dropdown (`manifest.json` entries), Mode selector (`KiCad Reference` | `GridRouter` | `ShapeRouter`), Run/Stop button, Fit-to-Board (`F`) button, and compact run status (phase, elapsed time, event count).
    *   **Left sidebar:** Per-layer visibility checkboxes for each `LayerId` in `board.layers` (colored via `pcb_svg::layer_color`) plus structural toggles (Outline/Cutouts, Pads, Vias, Keepouts, Copper Pours).
    *   **Center viewport:** Full-bleed interactive 2D `canvas(...)` panel.
    *   **Bottom timeline bar:** Disabled/hidden-controls banner in `KiCad Reference` mode; in routed modes, shows Play/Pause playback toggle (steps through recorded frames at configurable rate), Step Back/Forward buttons (or Left/Right arrow keys), horizontal scrub slider (`0..len`), "Live" follow-head toggle, and current step description (`EventMeta`).

#### 2D Board Canvas and Performance Strategy
*   **Coordinate system (`Camera`):** `pcb-core` uses exact `i64` nanometers with mathematical `+Y` up; GPUI window coordinates use `Pixels` (`f32`) with `+Y` down. `Camera` maps `(x_nm, y_nm)` via `f64` subtraction from `(pan_x_nm, pan_y_nm)` before multiplying by `zoom_px_per_nm` and negating Y so large nanometer values never lose `f32` precision.
*   **Input handling (macOS):**
    *   Drag with primary mouse button pans the camera.
    *   `PinchEvent` (`.on_pinch`) zooms smoothly around `event.position`.
    *   `ScrollEvent` (`.on_scroll`) treats `ScrollDelta::Lines` as zoom around cursor and `ScrollDelta::Pixels` as pan (or zoom when `Cmd`/`Ctrl`/`Alt` is held).
    *   Keyboard shortcuts (`F` fit board, `Space` play/pause, `Left`/`Right` step timeline, `1`–`9` toggle copper layers) are attached to the root element holding `.track_focus(&self.focus_handle)`.
    *   Any floating HUD overlays call `.occlude()` and stop mouse/scroll/pinch propagation.
    *   Frame-1 fit-to-board seeds `Camera` from `window.viewport_size()` so the initial frame is never blank or `0x0`.
*   **Scene caching and rendering (`Rc<SceneCache>`):**
    *   Split `SceneCache` into `StaticBoardCache` (precomputed world-space AABBs and tessellated outline/pad/keepout primitives, rebuilt only on fixture change) and `DynamicFrameCache` (keyed by `(run_id, event_idx, layer_mask)`).
    *   Clone `Rc<SceneCache>` and `Copy` camera snapshot into the `canvas` paint closure to avoid `cx` borrow conflicts.
    *   Use `paint_quad` (zero tessellation) for orthogonal tracks (0°/90°) and axis-aligned rectangular SMD pads.
    *   Use `PathBuilder` only for 45° diagonal tracks, rotated/oval/roundrect pads, round vias/drills, board outlines/cutouts, and filled copper pours.
    *   Cull every primitive against the camera's visible world-space AABB before projecting or building paths.
    *   Verify GPUI `PathBuilder` hole-winding rules for `FilledPolygon { outer, holes }` in an early prototype test; if `PathBuilder` does not support even-odd multi-hole fills directly, triangulate/bridge holes in `DynamicFrameCache` using a pure-Rust earcut/polygon-bridge pass cached per pour revision.

### 6. CI Integration

*   **Existing Linux CI (`.github/workflows/pages.yml`):** Unchanged for `ubuntu-latest` — `crates/pcb-trace` is automatically included in `cargo test --workspace`, `cargo clippy --workspace`, and `cargo fmt --all -- --check`, while `crates/pcb-ui` is excluded by root `[workspace] exclude`.
*   **New macOS UI CI job (`.github/workflows/ui.yml`):** Runs on `macos-latest` on pushes/PRs to `main` touching `crates/pcb-ui/**`, `crates/pcb-core/**`, `crates/pcb-trace/**`, `crates/pcb-pour/**`, `crates/pcb-router-*/**`, `crates/pcb-io/**`, or `crates/pcb-svg/**`. Runs `cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check`, `cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings`, and `cargo test --manifest-path crates/pcb-ui/Cargo.toml`.
*   **Mutation testing (`.cargo/mutants.toml`):** Add `pcb-trace` to the tested package list so timeline indexing logic is covered alongside the other core crates.

## Alternatives Considered

### Alternative A: Make `crates/pcb-ui` a Default Workspace Member with Linux GUI CI

*   **Pros:** Single `Cargo.lock`, shared `target/` directory, and `cargo run -p pcb-ui` from the repository root without `--manifest-path`.
*   **Cons:** Pulls `gpui`, `wgpu`, `cosmic-text`, `resvg`, and platform graphics dependencies into root `Cargo.lock` and `Swatinem/rust-cache`; breaks `ubuntu-latest` CI unless Linux GUI libraries are installed; slows down every core PR build; and contaminates `cargo-mutants` sweeps.
*   **Reason for Rejection:** Rejected during review — the build-time and CI maintenance cost on `ubuntu-latest` is unjustified when `gpui-kit` targets macOS and `wasm32-unknown-unknown`.

### Alternative B: Include `crates/pcb-ui` in Workspace `members` with `default-members` and CI `--exclude`

*   **Pros:** Single `Cargo.lock` and single `target/` directory (no duplicate compilation of core crates), with shared `[workspace.dependencies]`.
*   **Cons:** Bloats root `Cargo.lock` and IDE workspace metadata with hundreds of GUI crates; every `--workspace` command in CI or local scripts must explicitly pass `--exclude pcb-ui`; and workspace `unsafe_code = "forbid"` will conflict with Rust 2024 `unsafe extern "C"` when a future WASM `wasm_bindgen` shim is added.
*   **Reason for Rejection:** Rejected by author: preferred `[workspace] exclude` paired with a dedicated `macos-latest` GitHub Actions CI job so the core workspace stays clean while the UI remains CI-verified.

### Alternative C: Place `TimelineStore` Inside `pcb-core` or Inside `crates/pcb-ui`

*   **Pros:** Putting `TimelineStore` in `pcb-core` avoids adding a new crate; putting it in `crates/pcb-ui` avoids touching the main workspace at all.
*   **Cons:** Placing replay indexing inside `pcb-core` expands a deliberately minimal FFI-ready core crate with viewer-oriented state; placing it inside excluded `crates/pcb-ui` removes it from `ubuntu-latest` CI, `cargo-mutants`, and reuse by other workspace crates.
*   **Reason for Rejection:** Rejected by author: selected a dedicated `std`-only workspace crate (`crates/pcb-trace`) to keep `pcb-core` minimal while keeping timeline logic CI- and mutation-tested.

### Alternative D: Write Routing Trace Files to Disk from CLI Runs

*   **Pros:** Decouples routing execution from the UI completely; allows sharing recorded runs or replaying headless CI runs offline.
*   **Cons:** Requires designing, versioning, and maintaining a serialized trace schema and file format (plus gigabyte-scale disk artifacts if large runs are saved).
*   **Reason for Rejection:** Rejected by author: v1 only needs live in-memory scrubbing, avoiding trace file format maintenance.

### Alternative E: Capture Low-Level A* Search Node Expansions

*   **Pros:** Exposes exact search wavefronts and per-cell heuristic decisions inside a single net's pathfinding call.
*   **Cons:** Full KiCad fixtures execute millions of A* pops, which would exhaust RAM or degrade routing speed unless heavily sampled or restricted to one net, and would couple the observer directly to router-internal search representations.
*   **Reason for Rejection:** Rejected by author: net-level route/rip-up and pour-stage events are sufficient to start simple and fit comfortably in memory.

### Alternative F: Store Full `RoutingSolution` Snapshots Per Event or Pure Sequential Deltas

*   **Pros:** Full snapshots make seeking `O(1)`; pure sequential deltas use minimal memory.
*   **Cons:** Full snapshots on `combined_unit` (~10k events across 312 nets) consume gigabytes of RAM; pure sequential deltas make backward slider scrubbing `O(N)`.
*   **Reason for Rejection:** Rejected in favor of per-net revision lists (`TimelineStore`), which store only the single mutated net per event (~10–25 MB) while seeking in either direction in `< 5 µs`.

### Alternative G: Modify Existing `Router::route` / `SeededRouter::route_seeded` Signatures

*   **Pros:** One unified entry point on `Router` / `SeededRouter` instead of an extra `route_seeded_observed` method.
*   **Cons:** Breaks all existing callers (`pcb-bench`, `pcb-harness`, tests, and future PyO3 bindings) with no benefit when unobserved.
*   **Reason for Rejection:** Rejected — an additive `route_seeded_observed` default method preserves full backward compatibility with zero overhead when `observer` is `None`.

### Alternative H: Run Bare Routers Without `PourPipeline` or Omit `KiCad Reference` Mode

*   **Pros:** Slightly simpler execution path without pour stage events or a static 1-frame reference mode.
*   **Cons:** Running bare routers on poured fixtures (`sample_breakout`, `combined_unit`) does not match `pcb-bench` and omits plane fanout, copper fill, stitching, and stranded-pad recovery; omitting `KiCad Reference` prevents quick visual comparison against the fixture's existing routed copper.
*   **Reason for Rejection:** Rejected by author: wrapping both engines in `PourPipeline` and including read-only `KiCad Reference` mode delivers accurate visuals and direct baseline comparison at low complexity.

--------------------------------------------------------------------------------

## Non-Functional Requirements

*   **Zero Unobserved Overhead:** Calling `Router::route` or `SeededRouter::route_seeded` (with `observer: None`) must perform zero heap allocations for event recording and must not regress `pcb-bench` or `pcb-microbench` timings.
*   **Memory Budget:** In-memory timeline storage for `combined_unit` (312 nets, up to 40 PathFinder iterations, plus pour stages) must stay within tens of megabytes (target `< 64 MiB` for `TimelineStore`) by storing only per-net `Arc<NetCopper>` deltas.
*   **Scrubbing & Viewport Responsiveness:** Random-access timeline seek (`TimelineStore::frame_at`) must complete in `< 100 µs` on `combined_unit`; UI event ingestion must coalesce at 30–60 Hz so fast bursts do not stall GPUI repaints; pan/zoom must stay interactive on dense multi-layer boards via `paint_quad` and world-AABB culling.
*   **Cancellation Latency:** Switching fixtures, switching engines, or quitting the app must cancel an active background run at the next net or pour-stage boundary (typically `< 1 s`) and release worker memory cleanly.
*   **Safety & Workspace Invariants:** All workspace crates (`pcb-core`, `pcb-trace`, `pcb-router-*`, `pcb-pour`) and native `crates/pcb-ui` must maintain `unsafe_code = "forbid"` and pass `cargo clippy --all-targets -- -D warnings`.
*   **Backward Compatibility:** No breaking changes to existing public APIs in `pcb-core`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, or `pcb-svg`.

--------------------------------------------------------------------------------

### Additional Resources

*   Workspace overview and global invariants: [`README.md`](../../README.md)
*   Routing traits and seed contracts: [`crates/pcb-core/src/router.rs`](../../crates/pcb-core/src/router.rs)
*   KiCad fixture manifest and timing/memory budgets: [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json)
*   `pcb-svg` layer color palette: [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs)
*   `gpui-kit` reference guide: [`.agents/skills/gpui-kit/SKILL.md`](../../.agents/skills/gpui-kit/SKILL.md) and [`custom-canvas.md`](../../.agents/skills/gpui-kit/references/custom-canvas.md)

### Future Improvements

*   **WebAssembly / Browser deployment (`gpui_platform_web`):** Replace `Instant::now()` in `pcb-router-*` / `pcb-pour` with a WASM-safe clock abstraction, add an embedded/HTTP `FixtureProvider`, and publish an interactive browser viewer alongside `pcb-bench` on GitHub Pages.
*   **DRC violation and ratsnest overlays:** Run `pcb-drc` on the final frame (or on demand) and render clickable DRC violation markers and unrouted ratsnest lines on the canvas.
*   **Net highlighting and hover inspection:** Hit-test tracks, vias, and pads under the cursor to highlight a single net and display its name, layer, width, and rip-up count.
*   **External `.kicad_pcb` file loading:** Add a native file-open dialog (and browser drag-and-drop in WASM) to inspect arbitrary user boards beyond `fixtures/kicad/`.

--------------------------------------------------------------------------------

## Detailed Implementation Plan

### Target Files to Create/Modify

#### 1. `Cargo.toml` (Modify)

*   **Type / Scope**: Workspace Manifest
*   **Proposed Changes**: Add `"crates/pcb-trace"` to `[workspace] members`, add `exclude = ["crates/pcb-ui"]` under `[workspace]` so `ubuntu-latest` CI and `cargo-mutants` ignore the GUI crate, and add `pcb-trace = { path = "crates/pcb-trace" }` if needed by workspace tools.

#### 2. `crates/pcb-core/src/observe.rs` (Create)

*   **Type / Scope**: Core Observation Seam (`std`-only, `#![warn(missing_docs)]`)
*   **Proposed Changes**: Define `RoutePhase` (`PlaneFanout`, `SignalRouting`, `PostOpt`, `PourFill`, `PourStitch`, `StrandedRecovery`, `FinalPour`), `RouteEvent` (`PhaseStarted`, `IterationStarted`, `NetRouted`, `NetRippedUp`, `LockedCopperAdded`, `PoursUpdated`, `Finished`), and `RouteObserver` (`fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()>`). Add unit tests verifying `RouteObserver` cancellation flow and enum ergonomics.

#### 3. `crates/pcb-core/src/router.rs` (Modify)

*   **Type / Scope**: Core Router Trait & Error Contract
*   **Proposed Changes**: Add `RouteError::Cancelled` with `Display` formatting (`"routing cancelled"`). Add default method `SeededRouter::route_seeded_observed(&self, board: &Board, seed: &RouteSeed, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` delegating to `self.route_seeded(board, seed)`. Add unit tests covering `RouteError::Cancelled` display and default delegation.

#### 4. `crates/pcb-core/src/lib.rs` (Modify)

*   **Type / Scope**: Core Crate Root Exports
*   **Proposed Changes**: Expose `pub mod observe;` and re-export `RouteEvent`, `RouteObserver`, and `RoutePhase` at crate root alongside `RouteError`, `Router`, and `SeededRouter`.

#### 5. `crates/pcb-trace/Cargo.toml` (Create)

*   **Type / Scope**: New Lightweight Workspace Crate Manifest
*   **Proposed Changes**: Declare `pcb-trace` (`edition.workspace = true`, `license.workspace = true`, `[lints] workspace = true`) depending only on `pcb-core = { path = "../pcb-core" }`. Zero external runtime dependencies.

#### 6. `crates/pcb-trace/src/lib.rs` (Create)

*   **Type / Scope**: Indexed In-Memory Routing Timeline (`std`-only, `#![warn(missing_docs)]`)
*   **Proposed Changes**: Implement `NetCopper { tracks: Vec<Track>, vias: Vec<Via> }`, `EventMeta { index: usize, phase: RoutePhase, iteration: Option<u32>, net: Option<NetId>, label: String }`, `ScrubMode` (`FollowLive` | `Pinned(usize)`), `FrameSnapshot`, and `TimelineStore` (per-net sorted revision lists `Vec<(usize, Option<Arc<NetCopper>>)>`, cumulative `locked_copper_revisions`, and `pour_revisions`). Provide `TimelineStore::new(board)`, `TimelineStore::from_static_solution(board, solution, label)`, `TimelineStore::push(&mut self, event: RouteEvent)`, `TimelineStore::frame_at(&self, index: usize) -> FrameSnapshot`, `TimelineStore::len()`, and a `RecordingObserver` adapter implementing `pcb_core::RouteObserver`. Include thorough unit tests covering forward/backward seek, rip-up clearing, pour updates, locked copper accumulation, static reference construction, and `ScrubMode` transitions.

#### 7. `crates/pcb-router-grid/src/lib.rs` and `crates/pcb-router-grid/src/grid.rs` (Modify)

*   **Type / Scope**: Grid Router Observation Support
*   **Proposed Changes**: Implement `SeededRouter::route_seeded_observed` on `GridRouter` and have `route_seeded` delegate to it with `None`. Thread `observer: Option<&mut dyn RouteObserver>` into `GridEngine`'s PathFinder loop. Only when `observer.is_some()`, emit `PhaseStarted(SignalRouting)`, `IterationStarted`, `NetRippedUp`, and `NetRouted` (invoking existing `GridEngine::emit_net_geometry` into a temporary per-net `RoutingSolution`), plus `Finished`. Check `ControlFlow::Break(())` at each emission point and return `Err(RouteError::Cancelled)`. Add integration tests verifying observed output equals unobserved output and verifying mid-run cancellation returns `RouteError::Cancelled`.

#### 8. `crates/pcb-router-shape/src/engine.rs` (Modify)

*   **Type / Scope**: Shape Router Observation Support
*   **Proposed Changes**: Implement `SeededRouter::route_seeded_observed` on `ShapeRouter` and delegate `route_seeded` to it with `None`. Emit `PhaseStarted(SignalRouting)`, `IterationStarted`, `NetRippedUp`, and `NetRouted` during PathFinder, and `PhaseStarted(PostOpt)` plus updated `NetRouted` events for nets modified by `post_opt`, followed by `Finished`. Check `ControlFlow::Break(())` at net/iteration/post-opt boundaries and return `Err(RouteError::Cancelled)`. Add integration tests verifying final-frame equivalence with `RouteOutput` and cooperative cancellation.

#### 9. `crates/pcb-pour/src/pipeline.rs` (Modify)

*   **Type / Scope**: Pour Pipeline Observation & Cancellation Forwarding
*   **Proposed Changes**: Add `PourPipeline::route_observed(&self, board: &Board, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` (with `Router::route` delegating to `None`). Forward `observer` into `self.inner.route_seeded_observed(...)` and emit `PhaseStarted`, `LockedCopperAdded` (plane fanout, stitching vias, stranded-pad recovery), and `PoursUpdated` after each pour fill pass. Check `ControlFlow::Break(())` between pipeline stages and propagate `RouteError::Cancelled`. Add integration tests on poured scenarios verifying timeline stages match final `RouteOutput` and verifying stage-boundary cancellation.

#### 10. `crates/pcb-ui/Cargo.toml` (Create)

*   **Type / Scope**: Standalone Excluded GUI Crate Manifest
*   **Proposed Changes**: Standalone `package` (`pcb-ui`, Rust 2024, `unsafe_code = "forbid"`, Clippy lints matching workspace). Depend on `gpui-kit = "1"`, `serde = { version = "1", features = ["derive"] }`, `serde_json = "1"`, and local path crates `pcb-core`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-svg`, `pcb-trace`. Include `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`) and `[profile.dev.package]` `opt-level = 3` for `gpui`, `gpui_platform`, `gpui_platform_apple`, `gpui_sum_tree`, `taffy`, `resvg`, `ttf-parser`, `ropey`, `i_overlay`, and `winnow`.

#### 11. `crates/pcb-ui/src/platform.rs` (Create)

*   **Type / Scope**: WASM-Ready Platform Abstraction Boundary
*   **Proposed Changes**: Define `FixtureEntry` and `FixtureProvider` trait (`list_fixtures`, `load_fixture_sources -> (pcb_text, Option<pro_text>)`) with native `FsFixtureProvider` reading `fixtures/kicad/manifest.json` (respecting `PCB_FIXTURES_DIR` or workspace-relative path) and parsing via `pcb_io::parse_kicad_pcb_str`. Define `RunHandle` / `RunController` spawning `PourPipeline<GridRouter>` or `PourPipeline<ShapeRouter>` on a background `std::thread`, bridging `RouteEvent`s via `std::sync::mpsc` and cooperative cancellation via `Arc<AtomicBool>`. Include unit tests for `FsFixtureProvider` discovery and cancellation flag signaling (avoiding `use gpui_kit::*;` to prevent `#[test]` shadowing).

#### 12. `crates/pcb-ui/src/state.rs` (Create)

*   **Type / Scope**: Headless Application State Model
*   **Proposed Changes**: Define `EngineMode` (`KiCadReference`, `GridRouter`, `ShapeRouter`), `LayerVisibility` (per-`LayerId` toggles + `outline`, `pads`, `vias`, `keepouts`, `pours`), `PlaybackState` (`playing`, `speed_events_per_sec`, `ScrubMode`), and `RunStatus` (`Idle`, `Running`, `Finished`, `Cancelled`, `Error(String)`). Keep pure Rust with unit tests covering mode transitions, layer toggles, and follow-live/pinned scrubber transitions.

#### 13. `crates/pcb-ui/src/canvas.rs` (Create)

*   **Type / Scope**: 2D Board Camera, Scene Cache, and GPUI Canvas Renderer
*   **Proposed Changes**: Implement `Camera` (`f64` nanometer-to-pixel projection with `+Y` up to screen `+Y` down flip, cursor-anchored zoom, and `fit_board` using `window.viewport_size()` on frame 1). Implement `Rc<SceneCache>` splitting `StaticBoardCache` (outline, cutouts, pads, keepouts, precomputed world AABBs) from `DynamicFrameCache` (keyed by `(run_id, event_idx, layer_mask)`). Render orthogonal tracks and rectangular SMD pads with `paint_quad`, and 45° tracks, rotated/oval/roundrect pads, vias/drills, arcs, and filled zones with `PathBuilder` (including world-AABB viewport culling, `pcb_svg::layer_color` color parsing, and multi-hole `FilledPolygon` triangulation/bridging if GPUI `PathBuilder` requires it). Wire macOS drag-pan, `.on_pinch`, `.on_scroll`, and unit tests for `Camera` projection/unprojection and AABB culling.

#### 14. `crates/pcb-ui/src/app.rs` and `crates/pcb-ui/src/main.rs` (Create)

*   **Type / Scope**: GPUI-Kit Application Shell, Views, and Entrypoint
*   **Proposed Changes**: Bootstrap `gpui_kit::platform::application().with_assets(gpui_kit::assets::Assets)`, `gpui_kit::init(cx)`, `Theme::change(ThemeMode::Dark, None, cx)`, `gpui_kit::open_window(...)`, and macOS clean shutdown (`Cmd+Q` action + `cx.on_window_closed` cancelling any active worker thread). Compose the top toolbar (fixture selector, `EngineMode` toggle, Run/Stop, Fit-to-Board, status badge), left layer-visibility sidebar (colored with `pcb_svg::layer_color`), central interactive `BoardCanvas` (with `.track_focus` keyboard shortcuts: `F`, `Space`, `Left`/`Right`, `1`–`9`), and bottom timeline scrubber bar (Play/Pause, Step Back/Forward, scrub slider, Live follow-head button, current `EventMeta` label, disabled gracefully in `KiCadReference` mode). Coalesce worker `mpsc` events on a 30–60 Hz GPUI timer. Ensure floating HUD controls call `.occlude()` and stop propagation.

#### 15. `.github/workflows/ui.yml` (Create)

*   **Type / Scope**: macOS CI Workflow for `crates/pcb-ui`
*   **Proposed Changes**: Add a dedicated `macos-latest` GitHub Actions workflow triggered on pushes/PRs to `main` touching `crates/pcb-ui/**`, `crates/pcb-core/**`, `crates/pcb-trace/**`, `crates/pcb-pour/**`, `crates/pcb-router-*/**`, `crates/pcb-io/**`, or `crates/pcb-svg/**`. Cache Cargo artifacts (`Swatinem/rust-cache@v2` with `workspaces: crates/pcb-ui`), and run `cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check`, `cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings`, and `cargo test --manifest-path crates/pcb-ui/Cargo.toml`.

#### 16. `.cargo/mutants.toml`, `README.md`, `crates/README.md`, `crates/pcb-trace/README.md`, and `crates/pcb-ui/README.md` (Modify / Create)

*   **Type / Scope**: Mutation-Testing Comment & Documentation Updates
*   **Proposed Changes**: Update the header comment in `.cargo/mutants.toml` to note `pcb-trace` is covered alongside the 6 core logic crates. Update `README.md` and `crates/README.md` to document `pcb-trace` (workspace member) and `pcb-ui` (excluded macOS desktop viewer, run command `cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`). Create concise `crates/pcb-trace/README.md` and `crates/pcb-ui/README.md` following the workspace documentation layout.

### Verification Plan

*   **Main Workspace Build & Tests (Linux & macOS):**
    *   `cargo fmt --all -- --check`
    *   `cargo clippy --workspace --all-targets -- -D warnings`
    *   `cargo test --workspace` (including new `pcb-core::observe`, `pcb-trace`, observed-vs-unobserved parity, and cancellation tests in `pcb-router-grid`, `pcb-router-shape`, and `pcb-pour`).
*   **Mutation Testing (Core + Timeline):**
    *   `cargo mutants --package pcb-trace` (and `cargo mutants --in-diff git.diff` for touched core/router/pour files).
*   **Unobserved Performance Parity:**
    *   Run `cargo bench -p pcb-microbench` (or `pcb-bench` on `envelope_follower` and `drum_sequencer`) before and after observer instrumentation to verify zero regression when `observer` is `None`.
*   **UI Crate Build, Lint & Unit Tests (macOS local + `.github/workflows/ui.yml`):**
    *   `cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check`
    *   `cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings`
    *   `cargo test --manifest-path crates/pcb-ui/Cargo.toml`
*   **Manual Interactive Verification (macOS desktop):**
    *   Launch `cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`.
    *   Verify CUJ 1 on `sample_breakout` and `combined_unit` (frame-1 fit, drag pan, trackpad pinch/scroll zoom, layer & pour toggles matching `pcb-svg` colors, `KiCad Reference` view).
    *   Verify CUJ 2 on `envelope_follower` and `drum_sequencer` under both `GridRouter` and `ShapeRouter` (live follow-head updates, dragging slider backward to inspect rip-ups, forward through `post_opt` and pour stages, returning to Live).
    *   Verify CUJ 3 by starting `combined_unit` on `GridRouter`, switching mid-run to `ShapeRouter` and then closing with `Cmd+Q`, confirming prompt cancellation and clean process exit.

--------------------------------------------------------------------------------

*Drafted with EGM*
