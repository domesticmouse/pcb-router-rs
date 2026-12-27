# Interactive GPUI-Kit PCB Viewer and Routing Timeline

*   **Author:** Brett Morgan
*   **Status:** Proposed
*   **Date:** 2026-12-28

--------------------------------------------------------------------------------

## Overview

`pcb-router-rs` currently inspects boards and routing runs through static dark-theme SVGs (`pcb-svg`) and a static HTML comparison site (`pcb-bench`). That output is useful for automated regression tracking and GitHub Pages publishing, but it only shows the final routed state as a flat image.

This design introduces a native desktop viewer built with `gpui-kit`, targeting macOS in v1 while isolating filesystem I/O and background worker execution inside `platform.rs` so a future `wasm32-unknown-unknown` browser build remains viable. The application loads the repository's existing KiCad fixtures, lets the user switch between read-only `KiCad Reference` copper, `GridRouter` (grid-based A* PathFinder), and `ShapeRouter` (shape-based PathFinder with post-routing geometry optimization `post_opt`), with both routers wrapped in `PourPipeline` to match `pcb-bench`. Users can pan and zoom across the board, toggle individual copper and structural layers on and off, and scrub backward and forward through an in-memory recording of the live routing run via a timeline slider.

## The Problem

When developing, comparing, or debugging PCB routing engines in `pcb-router-rs`, static SVGs break down in two places:

1. **Dense board inspection lacks interactivity.** Real fixtures such as `drum_sequencer` (188 nets) and `combined_unit` (312 nets, 564 footprints, 4 copper layers) pack overlapping tracks, vias, pads, keepouts, and copper pours into a single image. Without interactive pan, zoom, and per-layer visibility toggles, it is slow to inspect a specific region or separate signal layers from inner planes and pours.
2. **Routing behavior over time is invisible.** `Router::route` and `SeededRouter::route_seeded` (the trait that accepts pre-existing copper and locked obstacles via `RouteSeed`, used by `PourPipeline` to hand off plane fanout before signal routing) are black-box synchronous calls that return only the final `RouteOutput`. Developers cannot see which nets routed without conflicts on pass 1, which nets triggered PathFinder rip-up-and-reroute cycles, how `ShapeRouter`'s `post_opt` (post-routing wire-shortening and via-reduction pass) reshaped geometry, or how `PourPipeline` stages (plane fanout, copper fill, dead-copper pruning, stitching vias, and stranded-pad recovery) altered the board.

Solving both problems requires two components: an opt-in, zero-unobserved-overhead observation seam in the routing libraries that records net-level and pour-stage events in memory, and an interactive GPU-accelerated desktop viewer that renders those events on a scrubbable timeline without regressing Linux CI or core workspace build times.

## Goals

*   **Interactive board navigation:** Pan and zoom interactively across all 10 repository KiCad fixtures (from 11-net `drum_sequencer_riser` to 312-net, 4-layer `combined_unit`) and fit the board to the viewport on demand.
*   **Layer visibility control:** Toggle individual copper layers (`F.Cu`, inner layers, `B.Cu`) and structural overlays (board outline/cutouts, pads, keepouts, filled copper pours, vias) on and off independently, using `pcb-svg`'s dark-theme layer color palette for visual parity.
*   **Mode switching with pour parity:** Switch between read-only `KiCad Reference` copper (`LoadedKicadBoard.reference`, the fixture's pre-existing routed copper), `PourPipeline<GridRouter>`, and `PourPipeline<ShapeRouter>` on the selected fixture from the UI, matching `pcb-bench` behavior on both poured and non-poured boards.
*   **Live, scrubbable routing timeline:** Record net-level route/rip-up deltas, `post_opt` updates, and `PourPipeline` stages in memory and scrub backward or forward to any step via a timeline slider with live follow-head mode.
*   **Responsive execution and cancellation:** Run routing on a single persistent background worker thread so the UI stays responsive, and cancel in-flight runs at the next net, `post_opt`, or pour-stage boundary when the user switches fixtures, switches modes, or closes the window.
*   **Zero regression to core workspace and Linux CI:** Keep `pcb-core` free of runtime dependencies, keep `Router::route` and `SeededRouter::route_seeded` unchanged with zero allocation overhead when unobserved, keep `crates/pcb-ui` under `[workspace] exclude` so `ubuntu-latest` CI and `cargo-mutants` do not compile GUI dependencies, and validate `crates/pcb-ui` in a dedicated `macos-latest` GitHub Actions job.
*   **Isolated platform module:** Keep native filesystem loading and worker-thread execution inside `crates/pcb-ui/src/platform.rs` so the UI state, timeline store, and canvas renderer stay decoupled from native OS calls.

## Non-Goals

*   **Trace file persistence:** Writing routing histories to disk or loading saved trace files from CLI runs.
*   **Low-level A* frontier capture:** Recording individual A* node pops, open-set expansions, or per-cell cost maps.
*   **Board editing:** Moving components, pads, keepouts, tracks, or vias in the UI.
*   **Router parameter tuning:** Exposing internal router configuration knobs (such as congestion weights, grid pitch, or iteration limits) in the UI.
*   **Arbitrary file loading:** OS file-picker dialogs or loading external `.kicad_pcb` files outside `fixtures/kicad/` in v1.
*   **Browser WASM build in v1:** Shipping or deploying the `wasm32-unknown-unknown` target (and refactoring `Instant::now()` across `pcb-router-*` / `pcb-pour` for WASM) is deferred to a follow-up effort.

## Open Questions

None.

## Critical User Journeys (CUJs)

### CUJ 1: Interactive Board and Layer Exploration

*   **Given:** The user launches `pcb-ui` on macOS from the repository workspace (opening the first sorted fixture in read-only `KiCad Reference` mode) and selects a multi-layer fixture (for example, `combined_unit` or `drum_sequencer`).
*   **When:** The user drags to pan, scrolls or pinches to zoom into a dense component cluster, and toggles individual copper layers and filled copper pours on and off in the layer panel.
*   **Then:** The viewport updates within the frame budget without clipping bleed over toolbar/sidebar chrome, hidden layers and pours disappear immediately while remaining layers stay visible in `pcb-svg` colors, and pressing fit-to-board resets the camera to frame the full board outline within the canvas bounds.

### CUJ 2: Live Routing Playback and Timeline Scrubbing

*   **Given:** A fixture is loaded and the user switches the mode selector to `GridRouter` or `ShapeRouter` (or clicks Run).
*   **When:** Routing executes on the background worker, emitting plane fanout, net-level route/rip-up events, `post_opt` updates, and copper pour stages; the user watches live progress, then drags the time slider backward to an earlier PathFinder iteration and forward again.
*   **Then:** While following live, the canvas updates at the 30–60 Hz watermark check cadence as new events arrive without blocking the UI thread. Once the user drags the slider, follow-head mode pauses and the canvas displays the exact tracks, vias, and pours present at that timeline index; dragging back to the live edge (or clicking "Live") resumes following live progress.

### CUJ 3: Engine Flipping and Cooperative Cancellation

*   **Given:** A long routing run (such as `combined_unit`) is actively executing on the background worker under `GridRouter`.
*   **When:** The user switches the mode selector to `ShapeRouter` (or `KiCad Reference`), switches to a different fixture, or quits the application (`Cmd+Q` or closing the last window).
*   **Then:** The active observer returns `ControlFlow::Break(())` at the next net, `post_opt`, or pour-stage boundary, the background router returns `Err(RouteError::Cancelled)` and drops its routing heap before the worker starts the latest requested run (or the application exits with status `0` and no orphaned worker threads).

## Technical Plan (Architecture)

### 1. Workspace and Crate Boundaries

The design splits into two layers: pure-Rust, platform-independent observation and timeline indexing inside the main Cargo workspace (tested on `ubuntu-latest` CI and `cargo-mutants`), and the `gpui-kit` desktop application in `crates/pcb-ui` under `[workspace] exclude` (with its own committed `Cargo.lock`, tested on a dedicated `macos-latest` GitHub Actions job).

```text
Main Cargo Workspace (ubuntu-latest CI + cargo-mutants)
┌─────────────────────────────────────────────────────────────────────────┐
│  pcb-core (std-only, zero runtime deps)                                 │
│   └─ observe: RouteObserver, RouteEvent, RoutePhase                     │
│   └─ router:  RouteError::Cancelled, route_seeded_observed(...)         │
│         ▲                 ▲                 ▲                 ▲         │
│         │                 │                 │                 │         │
│   pcb-trace        pcb-router-grid   pcb-router-shape     pcb-pour      │
│   (TimelineStore,   (per-net emit     (PathFinder +       (PourPipeline │
│    FrameSnapshot)    when observed)    post_opt events)    stage events)│
│                                                                         │
│   pcb-harness (manifest/fixture loader)  pcb-svg (layer_color palette)  │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ path dependencies
Excluded GUI Crate (macos-latest CI, own Cargo.lock)
┌───────────────────────────────┴─────────────────────────────────────────┐
│  crates/pcb-ui (gpui-kit = "1"; transitive gpui = "=0.3.0")             │
│   ├─ platform.rs  fixture loader (via pcb-harness), persistent worker   │
│   ├─ state.rs     AppState, LayerVisibility, ScrubMode, RunStatus       │
│   ├─ canvas.rs    Camera (Nm +Y up -> px +Y down), StaticBoardCache,    │
│   │               PourMeshCache (earcutr), GPUI canvas renderer         │
│   └─ app.rs       Toolbar, LayerSidebar, BoardCanvas, TimelineBar       │
└─────────────────────────────────────────────────────────────────────────┘
```

### 2. Observation Seam in `pcb-core`

To keep `pcb-core` dependency-free and avoid breaking `pcb-bench`, `pcb-harness` (the repository's scenario/DRC test harness), or future PyO3 bindings, observation is opt-in and additive:

*   **Cancellation variant:** Add `RouteError::Cancelled` to `pcb_core::RouteError`.
*   **Event types (`pcb_core::observe`):**
    *   `RoutePhase` (`#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]`): `PlaneFanout`, `SignalRouting`, `PostOpt`, `PourFill`, `PourStitch`, `StrandedRecovery`, `FinalPour`.
    *   `RouteEvent` (`#[derive(Clone, Debug)]`):
        *   `PhaseStarted { phase: RoutePhase }`
        *   `IterationStarted { iteration: u32, conflicting_nets: usize, unrouted_nets: usize }`
        *   `NetRouted { net: NetId, tracks: Vec<Track>, vias: Vec<Via> }`
        *   `NetRippedUp { net: NetId }`
        *   `LockedCopperAdded { tracks: Vec<Track>, vias: Vec<Via> }` (strictly for immutable copper: Stage 0 plane fanout stubs, stitching vias, and Tier 1 recovery dog-bone stubs)
        *   `PoursUpdated { zones: Vec<FilledZone> }` (each `FilledZone` contains one or more `FilledPolygon { outer, holes }`)
        *   `Finished { stats: RouteStats }` (emitted only by the top-level runner—`PourPipeline::route_observed` or the `pcb-ui` worker—never inside `SeededRouter::route_seeded_observed`)
    *   `RouteObserver` trait:
        ```rust
        pub trait RouteObserver {
            fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()>;
        }
        ```
        Returning `ControlFlow::Break(())` requests cooperative cancellation.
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
    The trait seam lives on `SeededRouter` (rather than `Router`) because `PourPipeline<R>` runs Stage 0 plane fanout, passes that locked copper into the inner engine via `RouteSeed`, and delegates signal routing to `self.inner.route_seeded_observed(...)`. Existing `Router::route` and `SeededRouter::route_seeded` implementations delegate to `route_seeded_observed(..., None)`. When `observer` is `None`, engines skip all event construction and allocation.

### 3. Engine and Pour Pipeline Instrumentation

*   **`pcb-router-grid` (`crates/pcb-router-grid/src/astar.rs`):** Inside `GridEngine::run`'s PathFinder loop, branch on `if let Some(obs) = observer.as_deref_mut()` only at iteration starts, net rip-ups, and net completions. When `observer.is_some()`:
    *   Emit `NetRouted` verbatim for any warm-started `NetRoute.seeded_geometry` routes (`astar.rs:371, 490–495`), excluding `seed.locked_*` copper so Stage 0 fanout is not double-counted.
    *   At each iteration start, run an `O(nets)` scan to compute `conflicting_nets` and `unrouted_nets` for `IterationStarted` (skipped completely when `observer.is_none()`).
    *   On net completion, call `GridEngine::emit_net_geometry(&route, &mut tmp_solution)` strictly under `observer.is_some()` to emit `Track` and `Via` structs for that net.
    *   If `obs.on_event(...)` returns `ControlFlow::Break(())`, return `Err(RouteError::Cancelled)` immediately. Do not emit `RouteEvent::Finished` from `route_seeded_observed`.
*   **`pcb-router-shape` (`crates/pcb-router-shape/src/engine.rs`):** Emit `IterationStarted`, `NetRippedUp`, and `NetRouted` at PathFinder boundaries by cloning `NetRouteState.tracks` and `NetRouteState.vias` directly (excluding `seed.locked_*`). Also emit `NetRouted` / `NetRippedUp` at each copper-mutating step outside normal routing so every timeline frame and the final frame match `RouteOutput` exactly:
    1. Pop-cap regression rollback (`should_restore_backup` at `engine.rs:790–810`),
    2. Post-PathFinder `best_snap` restoration (`engine.rs:895–906`, diffed per net against last emitted state),
    3. `PhaseStarted(PostOpt)` followed by updated `NetRouted` events for nets modified by `optimize_net` and `canonicalize_solution_with_verbatim` (`engine.rs:943`), checking cancellation between `post_opt` passes. Do not emit `RouteEvent::Finished` from `route_seeded_observed`.
*   **`pcb-pour` (`crates/pcb-pour/src/pipeline.rs` and `crates/pcb-pour/src/recovery.rs`):** Add `PourPipeline::route_observed(&self, board: &Board, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` (with `Router::route` delegating to `None`).
    *   When `board.zones.is_empty()`, short-circuit to `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)` (not `self.inner.route(board)`) and emit `RouteEvent::Finished { stats }` on `Ok`.
    *   Emit `PhaseStarted`, `LockedCopperAdded` (strictly for immutable Stage 0 plane fanout, stitching vias, Tier 1 dog-bone stubs, and optional Stage 3b `run_emi_stitching`), and `PoursUpdated` after each pour fill pass.
    *   Forward `observer` into Stage 1 `self.inner.route_seeded_observed(...)`.
    *   For Stage 3 (`recover_tier2_pour_aware` and `recover_tier3_bounded_ripup` in `recovery.rs`), pass a cancellation-only observer wrapper into `inner.route_seeded_observed` so `Err(RouteError::Cancelled)` propagates out of `recovery.rs` instead of being swallowed, without emitting events for discarded speculative candidates. After each committed Tier 2/3 recovery step in `pipeline.rs`, diff `tracks`/`vias` per `NetId` against the prior state and emit `NetRippedUp` / `NetRouted` for modified signal nets.
    *   Emit `RouteEvent::Finished { stats }` once when `PourPipeline::route_observed` completes.

### 4. In-Memory Indexed Timeline (`crates/pcb-trace`)

`crates/pcb-trace` is a `std`-only workspace crate depending only on `pcb-core`. It stores routing history in memory without duplicating untouched nets on each step:

*   **Data model (`TimelineStore`):**
    *   `net_slots: HashMap<NetId, usize>` — built from `board.nets` in `TimelineStore::new(board)` so non-contiguous or 1-based `NetId`s map safely to dense `0..board.nets.len()` slots (events referencing an unknown `NetId` are ignored).
    *   `events: Vec<EventMeta>` — lightweight `Copy` per-step metadata (`index: usize`, `phase: RoutePhase`, `iteration: Option<u32>`, `net: Option<NetId>`, `kind: EventKind`), avoiding per-event `String` heap allocations; `pcb-ui` formats the display label on demand for the active frame.
    *   `net_revisions: Vec<Vec<(usize, Option<Arc<NetCopper>>)>>` — indexed by dense net slot, storing `(event_idx, Some(Arc { tracks, vias }))` on `NetRouted` and `(event_idx, None)` on `NetRippedUp`.
    *   `locked_copper_revisions: Vec<(usize, Arc<NetCopper>)>` — append-only delta chunks for `LockedCopperAdded` (collected in order on seek; typically 2–5 chunks per run).
    *   `pour_revisions: Vec<(usize, Vec<Arc<FilledZone>>)>` — per-layer/per-zone deduplicated pour snapshots; on `PoursUpdated`, unchanged zones reuse the previous `Arc<FilledZone>` so 10–30+ incremental refills do not duplicate unchanged multi-hole copper geometry.
*   **Public API & edge cases:**
    *   `TimelineStore::new(board)`, `TimelineStore::from_static_solution(board, solution, phase)` (1-frame store for `LoadedKicadBoard.reference` so `KiCad Reference`, `GridRouter`, and `ShapeRouter` share one rendering path), `push(&mut self, event: RouteEvent)`, `len(&self) -> usize`, `is_empty(&self) -> bool`, `event_meta(&self, index: usize) -> Option<EventMeta>`, and `frame_at(&self, index: usize) -> FrameSnapshot`.
    *   `FrameSnapshot` is owned and `'static` (`nets: Vec<Arc<NetCopper>>`, `locked: Vec<Arc<NetCopper>>`, `pours: Vec<Arc<FilledZone>>`, `pour_revision: usize`). When `events.is_empty()`, `frame_at` returns an empty `FrameSnapshot`; when `index >= events.len()`, `index` clamps to `events.len() - 1`.
    *   `RecordingObserver<'a>` wraps `&'a mut TimelineStore` and implements `pcb_core::RouteObserver`.
*   **Estimated complexity:**
    *   Appending an event is `O(1)` amortized and copies only the single modified net (estimated `10–25 MiB` for 10k events on `combined_unit`, within the `64 MiB` NFR budget).
    *   Seeking to any `event_idx` (forward or backward) runs `partition_point(|&(idx, _)| idx <= event_idx)` once per net (`<= 312` binary searches; estimated `< 5 µs`, targeting `< 100 µs` in the NFR).

### 5. Desktop UI and Canvas Architecture (`crates/pcb-ui`)

#### Platform Module (`crates/pcb-ui/src/platform.rs`)
*   **Fixture discovery & loading:** Reuse `pcb-harness`'s existing `fixtures/kicad/manifest.json` parser, `PCB_FIXTURES_DIR` lookup, per-fixture `KicadLoadOptions` overrides (`DesignRulesOverride`, `NetRuleOverride`, `ignore_nets`), and sibling `.kicad_pro` project-file loading via a `pub` helper in `crates/pcb-harness/src/fixtures.rs` that skips `pcb_drc::check_drc` on UI load. Keep `platform.rs` as concrete structs and functions (no single-implementation `FixtureProvider` trait).
*   **Single persistent background worker:** Spawn one persistent worker thread reading from a 1-slot `Mutex<Option<RunRequest>>` + `Condvar` mailbox. Switching fixtures, switching modes, or closing the app sets the active `Arc<AtomicBool>` cancel flag and overwrites the 1-slot mailbox (or signals shutdown on quit). The worker finishes cancelling the old run and drops its heap before starting only the latest requested job, preventing overlapping `combined_unit` heaps (~512 MiB each) in RAM.
*   **Shared `TimelineStore` ingestion:** Each run creates a fresh `Arc<RwLock<TimelineStore>>` paired with an `AtomicUsize` event-count watermark and `Arc<Mutex<RunStatus>>`. The worker's `RouteObserver` checks the `AtomicBool` cancel flag, acquires the write lock to push each `RouteEvent` directly into `TimelineStore` (no `mpsc` queue or double-buffering), and bumps the watermark. On the GPUI UI thread, a `cx.spawn` loop using `cx.background_executor().timer(Duration::from_millis(16))` polls the atomic watermark and calls `cx.notify()` only when the watermark or `RunStatus` changes (skipping canvas repaints while `ScrubMode::Pinned` and updating only the slider upper bound). Never hold the `TimelineStore` lock across `cx.notify()`.

#### Window Bootstrap, Layout, State, and Controls
*   Depend on `gpui-kit = "1"` alone (no direct `gpui` dependency; `gpui = "=0.3.0"` is transitive).
*   Bootstrap with `.with_assets(gpui_kit::assets::Assets)`, `gpui_kit::init(cx)`, `Theme::change(ThemeMode::Dark, None, cx)`, and `gpui_kit::open_window(...)`.
*   Wire macOS clean shutdown (`Cmd+Q` action + `cx.on_window_closed` quitting when `cx.windows().is_empty()`), setting the cancel flag and waking the persistent worker's shutdown `Condvar` before exit.
*   **Initial state & auto-run:** Launch with the first alphabetically sorted fixture loaded in `EngineMode::KiCadReference` so frame 1 renders immediately without starting a router. Switching `EngineMode` to `GridRouter` or `ShapeRouter` (or switching fixtures while in a routed mode) automatically cancels any active run (showing `"Stopping..."` briefly) and starts the new run; clicking Stop cancels and transitions to `RunStatus::Cancelled`.
*   **Error UX:** Missing `manifest.json`, `.kicad_pcb` parse failures, and non-cancellation `RouteError`s (`InvalidBoard`, `RoutingFailed`, `Unsupported`) display a non-fatal inline error banner in the toolbar/canvas area without panicking or closing the window.
*   **Layout (4 docked regions, no floating HUD overlays):**
    *   **Top toolbar:** Fixture `Select`/dropdown (`manifest.json` entries sorted by ID), `EngineMode` segmented buttons (`KiCad Reference` | `GridRouter` | `ShapeRouter`), Run/Stop button, Fit-to-Board (`F`) button, and compact run status badge (`Idle` / `Stopping...` / `Running` / `Finished` / `Cancelled` / `Error`, phase, elapsed time, event count).
    *   **Left sidebar:** Per-layer `Checkbox` visibility toggles for each `LayerId` in `board.layers` (colored via existing `pcb_svg::layer_color(board, layer)`) plus 5 structural overlay checkboxes (Outline/Cutouts, Pads, Vias, Keepouts, Copper Pours).
    *   **Center viewport:** Full-bleed interactive 2D `canvas(...)` panel.
    *   **Bottom timeline bar:** Static-mode banner (timeline controls hidden) in `KiCad Reference` mode; in routed modes, shows Play/Pause toggle (fixed constant playback step rate of 30 events/sec), Step Back/Forward buttons (or Left/Right arrow keys), horizontal scrub `Slider` (`0..len`), "Live" follow-head toggle (`ScrubMode::FollowLive` vs. `ScrubMode::Pinned(usize)` in `state.rs`), and the active frame's formatted `EventMeta` label.

#### 2D Board Canvas and Performance Strategy
*   **Coordinate system (`Camera`):** `pcb-core` uses exact `i64` nanometers with mathematical `+Y` up; GPUI window coordinates use `Pixels` (`f32`) with `+Y` down. `Camera` stores `pan_x_nm: f64`, `pan_y_nm: f64`, and `zoom_px_per_nm: f64` (clamped to `[1e-8, 1e-2]`), subtracting `(pan_x_nm, pan_y_nm)` in `f64` before multiplying by `zoom_px_per_nm` and negating Y so large nanometer values never lose `f32` precision. `fit_board` adds a 5% viewport margin and runs via a one-shot `pending_fit: bool` flag on the first non-zero canvas `prepaint` bounds (avoiding `window.viewport_size()` overestimation from docked chrome).
*   **Clipping and input handling (macOS):**
    *   Wrap canvas painting in `window.with_content_mask(Some(ContentMask { bounds }))` so zoomed-in tracks and pours never bleed over docked toolbar/sidebar/timeline chrome.
    *   Drag with primary mouse button pans the camera; `PinchEvent` (`.on_pinch`) zooms around `event.position`; `ScrollEvent` (`.on_scroll`) treats `ScrollDelta::Lines` as cursor-anchored zoom and `ScrollDelta::Pixels` as pan (or zoom when `Cmd`/`Ctrl`/`Alt` is held).
    *   Keyboard shortcuts (`F` fit board, `Space` play/pause, `Left`/`Right` step timeline, `1`–`9` toggle copper layers) attach to the root element holding `.track_focus(&self.focus_handle)`.
*   **Scene caching, draw order, and rendering:**
    *   Cache only two structures: `StaticBoardCache` (precomputed world-space AABBs and static outline, cutout, pad, and keepout geometry, rebuilt only on fixture load) and `PourMeshCache` (keyed by `(run_id, Arc<FilledZone> pointer / pour_revision_idx)`, storing `earcutr`-triangulated world-space triangles for any `FilledPolygon` with `!holes.is_empty()`). No `DynamicFrameCache` or per-frame layer bucketing is needed; `paint` reads the current `FrameSnapshot` under a `< 5 µs` read lock and filters layers/overlays and world-space AABBs inline.
    *   Clone `Rc<StaticBoardCache>`, `Rc<RefCell<PourMeshCache>>`, `FrameSnapshot`, and `Copy` camera snapshot into the `canvas` paint closure to avoid `cx` borrow conflicts.
    *   Draw z-order: (1) board outline & cutouts, (2) filled copper pours (hole-free polygons via `PathBuilder::fill()`, hole-bearing polygons via cached `earcutr` triangles), (3) keepouts, (4) tracks ordered by layer, (5) pads (SMD in layer color, THT pads in `#d4a017`), (6) vias/drills rendered uniformly (`#e2e8f0` outer / `#0f172a` drill, without `pcb-drc` stitching classification).
    *   Use `paint_quad` (zero tessellation) for orthogonal tracks (0°/90°) and axis-aligned rectangular SMD pads, and `PathBuilder` for 45° diagonal tracks, rotated/oval/roundrect pads, round vias/drills, board outlines/cutouts, and filled copper pours.

### 6. CI Integration

*   **Existing Linux CI (`.github/workflows/pages.yml`):** Unchanged for `ubuntu-latest` — `crates/pcb-trace` is automatically included in `cargo test --workspace`, `cargo clippy --workspace`, and `cargo fmt --all -- --check`, while `crates/pcb-ui` is excluded by root `[workspace] exclude`.
*   **New macOS UI CI job (`.github/workflows/ui.yml`):** Runs on `macos-latest` (`permissions: { contents: read }`, `dtolnay/rust-toolchain@stable` with `components: rustfmt, clippy`) on pushes/PRs to `main` touching `crates/pcb-ui/**`, `crates/pcb-core/**`, `crates/pcb-trace/**`, `crates/pcb-pour/**`, `crates/pcb-router-*/**`, `crates/pcb-io/**`, `crates/pcb-svg/**`, or `crates/pcb-harness/**`. Runs `cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check`, `cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings`, and `cargo test --manifest-path crates/pcb-ui/Cargo.toml`.
*   **Mutation testing (`.cargo/mutants.toml` & `.github/workflows/mutants.yml`):** `.cargo/mutants.toml` uses `exclude_globs` (no explicit package list), so adding `crates/pcb-trace` to `[workspace] members` includes it in `cargo-mutants` automatically; update the header comment in `.cargo/mutants.toml` and the `"all 6 scoped crates"` description in `.github/workflows/mutants.yml:18` to reflect 7 crates.

## Alternatives Considered

### Alternative A: Make `crates/pcb-ui` a Default Workspace Member with Linux GUI CI

*   **Pros:** Single `Cargo.lock`, shared `target/` directory, and `cargo run -p pcb-ui` from the repository root without `--manifest-path`.
*   **Cons:** Pulls `gpui`, `wgpu`, `cosmic-text`, `resvg`, and platform graphics dependencies into root `Cargo.lock` and `Swatinem/rust-cache`; breaks `ubuntu-latest` CI unless Linux GUI libraries are installed; slows down every core PR build; and expands workspace dependency build scope during `cargo-mutants` sweeps.
*   **Reason for Rejection:** The build-time and CI maintenance cost on `ubuntu-latest` is unjustified when `gpui-kit` targets macOS and `wasm32-unknown-unknown`.

### Alternative B: Include `crates/pcb-ui` in Workspace `members` with `default-members` and CI `--exclude`

*   **Pros:** Single `Cargo.lock` and single `target/` directory (no duplicate compilation of core crates), with shared `[workspace.dependencies]`.
*   **Cons:** Expands root `Cargo.lock` and IDE workspace metadata with hundreds of GUI crates; every `--workspace` command in CI or local scripts must explicitly pass `--exclude pcb-ui`; and workspace `unsafe_code = "forbid"` conflicts with Rust 2024 `unsafe extern "C"` when a future WASM `wasm_bindgen` shim is added.
*   **Reason for Rejection:** `[workspace] exclude` paired with a dedicated `macos-latest` GitHub Actions CI job keeps the core workspace free of GUI dependencies while keeping the UI CI-verified.

### Alternative C: Place `TimelineStore` Inside `pcb-core` or Inside `crates/pcb-ui`

*   **Pros:** Putting `TimelineStore` in `pcb-core` avoids adding a new crate; putting it in `crates/pcb-ui` avoids touching the main workspace at all.
*   **Cons:** Placing replay indexing inside `pcb-core` expands a deliberately minimal FFI-ready core crate with viewer-oriented state; placing it inside excluded `crates/pcb-ui` removes it from `ubuntu-latest` CI, `cargo-mutants`, and reuse by other workspace crates.
*   **Reason for Rejection:** A dedicated `std`-only workspace crate (`crates/pcb-trace`) keeps `pcb-core` minimal while keeping timeline logic CI- and mutation-tested.

### Alternative D: Write Routing Trace Files to Disk from CLI Runs

*   **Pros:** Decouples routing execution from the UI completely; allows sharing recorded runs or replaying headless CI runs offline.
*   **Cons:** Requires designing, versioning, and maintaining a serialized trace schema and file format (plus gigabyte-scale disk artifacts if large runs are saved).
*   **Reason for Rejection:** v1 only requires live in-memory scrubbing, avoiding trace file format maintenance.

### Alternative E: Capture Low-Level A* Search Node Expansions

*   **Pros:** Exposes exact search wavefronts and per-cell heuristic decisions inside a single net's pathfinding call.
*   **Cons:** Full KiCad fixtures execute millions of A* pops, which would exceed the `64 MiB` memory budget or degrade routing speed unless heavily sampled or restricted to one net, and would couple the observer directly to router-internal search representations.
*   **Reason for Rejection:** Net-level route/rip-up and pour-stage events meet v1 debugging goals within the `64 MiB` memory budget.

### Alternative F: Store Full `RoutingSolution` Snapshots Per Event or Pure Sequential Deltas

*   **Pros:** Full snapshots make seeking `O(1)`; pure sequential deltas use minimal memory.
*   **Cons:** Full snapshots on `combined_unit` (~10k events across 312 nets) consume gigabytes of RAM; pure sequential deltas make backward slider scrubbing `O(N)`.
*   **Reason for Rejection:** Per-net revision lists (`TimelineStore`) store only the single mutated net per event (estimated `10–25 MiB` on `combined_unit`) while supporting bidirectional seeks in `O(nets * log(revisions_per_net))` (targeting `< 100 µs`).

### Alternative G: Modify Existing `Router::route` / `SeededRouter::route_seeded` Signatures

*   **Pros:** One unified entry point on `Router` / `SeededRouter` instead of an extra `route_seeded_observed` method.
*   **Cons:** Breaks all existing callers (`pcb-bench`, `pcb-harness`, tests, and future PyO3 bindings) with no benefit when unobserved.
*   **Reason for Rejection:** An additive `route_seeded_observed` default method preserves existing call sites with zero overhead when `observer` is `None`.

### Alternative H: Run Bare Routers Without `PourPipeline` or Omit `KiCad Reference` Mode

*   **Pros:** Slightly simpler execution path without pour stage events or a static 1-frame reference mode.
*   **Cons:** Running bare routers on poured fixtures (`sample_breakout`, `combined_unit`) does not match `pcb-bench` and omits plane fanout, copper fill, stitching, and stranded-pad recovery; omitting `KiCad Reference` prevents quick visual comparison against the fixture's existing routed copper.
*   **Reason for Rejection:** Wrapping both engines in `PourPipeline` and including read-only `KiCad Reference` mode matches `pcb-bench` output and enables direct baseline comparison with minimal added complexity.

## Risks & Mitigations

| Risk | Impact | Mitigation |
| :--- | :--- | :--- |
| **Fixture load, parse, or router failure** (missing `manifest.json`, invalid `.kicad_pcb`, worker panic, or non-cancellation `RouteError`) | Blank screen or UI crash when launching outside repo root or hitting an unsupported board. | Catch load/parse/`RouteError` failures and render a non-fatal inline error banner in the toolbar/canvas; recover from worker panics via `catch_unwind` and transition `RunStatus::Error`. |
| **Local-only security posture** (`PCB_FIXTURES_DIR` env var and local `.kicad_pcb` parsing) | Untrusted external inputs could cause excessive allocation if exposed to arbitrary files. | Restrict v1 to repository fixtures (no external file picker) and rely on `pcb-core`'s `unsafe_code = "forbid"` + `Board::validate()`. |
| **Timeline & pour memory growth** (10–30+ `refill_for_changes` updates or pathological PathFinder rip-ups on `combined_unit`) | Heap usage exceeds the `64 MiB` `TimelineStore` target. | Store per-net `Arc<NetCopper>` deltas and deduplicate unchanged pour layers via `Arc<FilledZone>`; test memory footprint on `combined_unit`. |
| **Cancellation latency & worker RAM accumulation** (long single-net A* or synchronous `i_overlay` pour pass; rapid engine flipping) | Cancellation delayed until boundary; detached threads could multiply `combined_unit`'s ~512 MiB heap. | Single persistent worker with 1-slot mailbox ensures old worker drops its heap before starting the next run; propagate `RouteError::Cancelled` inside `pcb-pour/src/recovery.rs`. |
| **Excluded-crate `Cargo.lock` & `gpui` pin drift** (`crates/pcb-ui` excluded from root workspace and pinned to transitive `gpui = "=0.3.0"`) | Core API changes could break `pcb-ui` unnoticed on Linux CI. | Commit `crates/pcb-ui/Cargo.lock` and run `.github/workflows/ui.yml` on `macos-latest` for every PR touching core, router, pour, io, svg, harness, or UI crates. |

## Non-Functional Requirements

*   **Zero Unobserved Overhead:** Calling `Router::route` or `SeededRouter::route_seeded` (with `observer: None`) must perform zero heap allocations for event recording and show no statistically significant regression in `pcb-microbench` (the Criterion microbenchmark crate) timings.
*   **Memory Budget:** In-memory timeline storage for `combined_unit` (312 nets, up to 40 PathFinder iterations, plus pour stages) must stay under `64 MiB` for `TimelineStore` via per-net `Arc<NetCopper>` deltas and per-layer `Arc<FilledZone>` deduplication.
*   **Scrubbing & Viewport Responsiveness:** Random-access timeline seek (`TimelineStore::frame_at`) must complete in `< 100 µs` on `combined_unit`; UI watermark polling runs at 30–60 Hz so fast bursts do not stall GPUI repaints; pan/zoom repaints on dense multi-layer boards such as `combined_unit` must remain under `16 ms` per frame via `paint_quad`, `PourMeshCache`, and world-AABB culling.
*   **Cancellation Behavior:** Switching fixtures, switching modes, or quitting the app must cancel an active background run at the next net, `post_opt`, or pour-stage boundary (including inside `pcb-pour/src/recovery.rs`) and drop the worker's routing state so its memory is reclaimed before any new run starts (or exit with status `0` on quit).
*   **Safety & Workspace Invariants:** All workspace crates (`pcb-core`, `pcb-trace`, `pcb-router-*`, `pcb-pour`) and native `crates/pcb-ui` must maintain `unsafe_code = "forbid"` and pass `cargo clippy --all-targets -- -D warnings`.
*   **Backward Compatibility:** Preserve all existing function and trait signatures in `pcb-core`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-svg`, and `pcb-harness`. Adding `RouteError::Cancelled` to the exhaustive `pcb_core::RouteError` enum is additive for trait signatures and requires updating exhaustive `match` arms (or marking `RouteError` `#[non_exhaustive]`).

### Additional Resources

*   Workspace overview and global invariants: [`README.md`](../../README.md)
*   Routing traits and seed contracts: [`crates/pcb-core/src/router.rs`](../../crates/pcb-core/src/router.rs)
*   KiCad fixture manifest and timing/memory budgets: [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json)
*   `pcb-svg` layer color palette: [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs)
*   `gpui-kit` reference guide: [`.agents/skills/gpui-kit/SKILL.md`](../../.agents/skills/gpui-kit/SKILL.md) and [`custom-canvas.md`](../../.agents/skills/gpui-kit/references/custom-canvas.md)

### Future Improvements

*   **WebAssembly / Browser deployment (`gpui_platform_web`):** Replace `Instant::now()` in `pcb-router-*` / `pcb-pour` with a WASM-safe clock abstraction, add an async HTTP/embedded fixture loader and Web Worker/chunked runner in `platform.rs`, and publish an interactive browser viewer alongside `pcb-bench` on GitHub Pages.
*   **DRC violation and ratsnest overlays:** Run `pcb-drc` (the design-rule-check crate) on the final frame (or on demand) and render clickable DRC violation markers and unrouted ratsnest lines on the canvas.
*   **Net highlighting and hover inspection:** Hit-test tracks, vias, and pads under the cursor to highlight a single net and display its name, layer, width, and rip-up count.
*   **External `.kicad_pcb` file loading:** Add a native file-open dialog (and browser drag-and-drop in WASM) to inspect arbitrary user boards beyond `fixtures/kicad/`.

--------------------------------------------------------------------------------

## Detailed Implementation Plan

Implementation is partitioned into two buildable, testable phases aligned with the Linux workspace CI and macOS UI CI boundaries.

### Phase 1: Main Workspace Observation Seam, Timeline Crate & Engine Instrumentation

#### 1. `Cargo.toml` (Modify)

*   **Type / Scope:** Workspace Manifest
*   **Proposed Changes:** Add `"crates/pcb-trace"` to `[workspace] members` and add `exclude = ["crates/pcb-ui"]` under `[workspace]` so `ubuntu-latest` CI and `cargo-mutants` ignore the GUI crate. (Do not add `pcb-trace` to `[workspace.dependencies]`, as no other workspace member depends on it.)

#### 2. `crates/pcb-core/src/observe.rs` (Create)

*   **Type / Scope:** Core Observation Seam (`std`-only, `#![warn(missing_docs)]`)
*   **Proposed Changes:** Define `RoutePhase` (`#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]`: `PlaneFanout`, `SignalRouting`, `PostOpt`, `PourFill`, `PourStitch`, `StrandedRecovery`, `FinalPour`), `RouteEvent` (`#[derive(Clone, Debug)]`: `PhaseStarted`, `IterationStarted`, `NetRouted`, `NetRippedUp`, `LockedCopperAdded`, `PoursUpdated`, `Finished`), and `RouteObserver` (`fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()>`). Add unit tests verifying `RouteObserver` cancellation flow and `RoutePhase`/`RouteEvent` trait implementations (`Clone`, `Debug`, `PartialEq`).

#### 3. `crates/pcb-core/src/router.rs` and `crates/pcb-core/src/lib.rs` (Modify)

*   **Type / Scope:** Core Router Trait, Error Contract & Crate Root Exports
*   **Proposed Changes:** Add `RouteError::Cancelled` with `Display` formatting (`"routing cancelled"`), updating any exhaustive `match` arms in workspace crates. Add default method `SeededRouter::route_seeded_observed(&self, board: &Board, seed: &RouteSeed, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` delegating to `self.route_seeded(board, seed)`. Expose `pub mod observe;` and re-export `RouteEvent`, `RouteObserver`, and `RoutePhase` at crate root in `lib.rs`. Add unit tests covering `RouteError::Cancelled` display and default delegation.

#### 4. `crates/pcb-trace/Cargo.toml` and `crates/pcb-trace/src/lib.rs` (Create)

*   **Type / Scope:** Workspace Crate Manifest & Indexed In-Memory Routing Timeline (`std`-only, `#![warn(missing_docs)]`)
*   **Proposed Changes:**
    *   `Cargo.toml`: Declare `pcb-trace` with `version.workspace = true`, `edition.workspace = true`, `license.workspace = true`, `repository.workspace = true`, `description`, `[lints] workspace = true`, and sole dependency `pcb-core = { path = "../pcb-core" }`.
    *   `src/lib.rs`: Implement `NetCopper { tracks: Vec<Track>, vias: Vec<Via> }`, `EventKind`, `Copy` `EventMeta { index, phase, iteration, net, kind }`, owned `'static` `FrameSnapshot { nets: Vec<Arc<NetCopper>>, locked: Vec<Arc<NetCopper>>, pours: Vec<Arc<FilledZone>>, pour_revision: usize }`, `TimelineStore` (`HashMap<NetId, usize>` slot map ignoring unknown `NetId`s, per-net sorted `Vec<(usize, Option<Arc<NetCopper>>)>`, delta `Vec<(usize, Arc<NetCopper>)>` locked-copper chunks, and per-zone deduplicated `Vec<(usize, Vec<Arc<FilledZone>>)>` pour revisions), and `RecordingObserver<'a>(&'a mut TimelineStore)`. Provide `new(board)`, `from_static_solution(board, solution, phase)`, `push`, `frame_at` (empty snapshot when empty; clamped when out of bounds), `event_meta`, `len`, and `is_empty`. Include unit tests covering all edge cases.

#### 5. `crates/pcb-router-grid/src/lib.rs`, `crates/pcb-router-grid/src/astar.rs` (Modify), and `crates/pcb-router-grid/tests/observe.rs` (Create)

*   **Type / Scope:** Grid Router Observation Support & Integration Tests
*   **Proposed Changes:** Implement `SeededRouter::route_seeded_observed` on `GridRouter` (delegating `route_seeded` to `None`). Thread `observer: Option<&mut dyn RouteObserver>` into `GridEngine::run` in `astar.rs`. Strictly when `observer.is_some()`: emit `PhaseStarted(SignalRouting)`, verbatim `NetRouted` for warm-started `seeded_geometry` (excluding `seed.locked_*`), `IterationStarted` (via an `O(nets)` pre-iteration conflict/unrouted scan), `NetRippedUp`, and `NetRouted` (invoking `GridEngine::emit_net_geometry` into a temporary `RoutingSolution`). Do not emit `Finished`. Return `Err(RouteError::Cancelled)` immediately on `ControlFlow::Break(())`. Add `tests/observe.rs` verifying observed-vs-unobserved parity, final-frame equivalence with `RouteOutput`, and mid-run cancellation.

#### 6. `crates/pcb-router-shape/src/engine.rs` (Modify) and `crates/pcb-router-shape/tests/observe.rs` (Create)

*   **Type / Scope:** Shape Router Observation Support & Integration Tests
*   **Proposed Changes:** Implement `SeededRouter::route_seeded_observed` on `ShapeRouter` (delegating `route_seeded` to `None`). Clone `NetRouteState.tracks` and `NetRouteState.vias` directly (excluding `seed.locked_*`) to emit `PhaseStarted(SignalRouting)`, `IterationStarted`, `NetRippedUp`, and `NetRouted` during PathFinder. Emit `NetRouted` / `NetRippedUp` at pop-cap regression rollback (`should_restore_backup`), post-PathFinder `best_snap` restoration (diffed per net), and `PhaseStarted(PostOpt)` + `optimize_net` / `canonicalize_solution_with_verbatim` changes, checking cancellation between `post_opt` passes. Do not emit `Finished`. Add `tests/observe.rs` verifying final-frame equivalence with `RouteOutput` and cooperative cancellation.

#### 7. `crates/pcb-pour/src/pipeline.rs`, `crates/pcb-pour/src/recovery.rs` (Modify), and `crates/pcb-pour/tests/observe.rs` (Create)

*   **Type / Scope:** Pour Pipeline Observation, Recovery Cancellation & Integration Tests
*   **Proposed Changes:** Add `PourPipeline::route_observed(&self, board: &Board, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` (delegating `Router::route` to `None`). Dispatch `board.zones.is_empty()` to `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)` followed by `Finished`. Emit `PhaseStarted`, `LockedCopperAdded` (Stage 0 fanout, stitching vias, Tier 1 stubs, and Stage 3b `run_emi_stitching` when enabled), and `PoursUpdated` after each pour pass. Forward `observer` into Stage 1 `route_seeded_observed`. Thread a cancellation-only observer wrapper into `recover_tier2_pour_aware` and `recover_tier3_bounded_ripup` in `recovery.rs` so `Err(RouteError::Cancelled)` propagates instead of being swallowed; after each committed Tier 2/3 recovery step in `pipeline.rs`, diff `tracks`/`vias` per `NetId` and emit `NetRippedUp` / `NetRouted` for changed nets. Emit `Finished { stats }` once at top-level completion. Add `tests/observe.rs` covering non-poured short-circuit, poured final-frame equality with `RouteOutput`, and cancellation during both signal routing and recovery/pour stages.

#### 8. `crates/pcb-harness/src/fixtures.rs`, `.cargo/mutants.toml`, and `.github/workflows/mutants.yml` (Modify)

*   **Type / Scope:** Shared Fixture Manifest Helper & Mutation-Testing Metadata
*   **Proposed Changes:** Expose a `pub` helper in `crates/pcb-harness/src/fixtures.rs` to list `manifest.json` fixture entries and load `(Board, RoutingSolution)` with per-fixture `KicadLoadOptions` and sibling `.kicad_pro` files without running `pcb_drc::check_drc`. Update the header comment in `.cargo/mutants.toml` and line 18 of `.github/workflows/mutants.yml` (`"all 6 scoped crates"` → `"all 7 scoped crates"`) to reflect `pcb-trace` being covered automatically under `exclude_globs`.

*   **Phase 1 Verification Checkpoint:**
    *   `cargo fmt --all -- --check`
    *   `cargo clippy --workspace --all-targets -- -D warnings`
    *   `cargo test --workspace`
    *   `cargo mutants --package pcb-trace`
    *   `cargo bench -p pcb-microbench` (compare before/after Criterion results when `observer` is `None` to confirm no statistically significant regression; optionally cross-check end-to-end wall times with `pcb-bench` on `envelope_follower` and `drum_sequencer`).

---

### Phase 2: Excluded Desktop Viewer (`crates/pcb-ui`), macOS CI & Documentation

#### 9. `.gitignore` (Modify) and `crates/pcb-ui/Cargo.toml`, `crates/pcb-ui/Cargo.lock` (Create)

*   **Type / Scope:** Git Ignore & Standalone Excluded GUI Crate Manifest/Lockfile
*   **Proposed Changes:** Add `/crates/pcb-ui/target` to root `.gitignore`. Create standalone `crates/pcb-ui/Cargo.toml` (`pcb-ui`, Rust 2024, `unsafe_code = "forbid"`, Clippy lints matching workspace) depending on `gpui-kit = "1"`, `earcutr = "0.4"`, and local path crates `pcb-core`, `pcb-harness`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-svg`, and `pcb-trace`. Set `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`) and `[profile.dev.package."*"] opt-level = 3` matching root `Cargo.toml`. Generate and commit `crates/pcb-ui/Cargo.lock`.

#### 10. `crates/pcb-ui/src/platform.rs` (Create)

*   **Type / Scope:** Platform Abstraction Module (Fixture Loading & Persistent Background Worker)
*   **Proposed Changes:** Implement concrete fixture listing/loading functions delegating to `pcb_harness::fixtures` (respecting `PCB_FIXTURES_DIR` and `manifest.json` `KicadLoadOptions`, returning sorted `FixtureEntry` items). Implement `RunController` owning a single persistent worker thread reading from a 1-slot `Mutex<Option<RunRequest>>` + `Condvar` mailbox, writing `RouteEvent`s directly into `Arc<RwLock<TimelineStore>>` (with `catch_unwind` panic recovery and `AtomicUsize` watermark), and handling cancellation via `Arc<AtomicBool>` plus clean shutdown on exit. Include unit tests for fixture discovery (`PCB_FIXTURES_DIR` override and missing-manifest error) and cancellation/mailbox coalescing (avoiding `use gpui_kit::*;` because `gpui-kit` re-exports a `test` macro that shadows `#[test]`).

#### 11. `crates/pcb-ui/src/state.rs` (Create)

*   **Type / Scope:** Headless Application State Model (`std` + workspace crates only, independent of GPUI types)
*   **Proposed Changes:** Define `EngineMode` (`KiCadReference`, `GridRouter`, `ShapeRouter`), `ScrubMode` (`FollowLive` | `Pinned(usize)`), `LayerVisibility` (per-`LayerId` toggles + `outline`, `pads`, `vias`, `keepouts`, `pours`), `PlaybackState` (`playing: bool`, fixed constant `30` events/sec step rate, `scrub: ScrubMode`), `RunStatus` (`Idle`, `Stopping`, `Running`, `Finished`, `Cancelled`, `Error(String)`), and on-demand `EventMeta` label formatting. Include unit tests covering mode transitions, layer toggles, label formatting, and `FollowLive` ↔ `Pinned` transitions.

#### 12. `crates/pcb-ui/src/canvas.rs` (Create)

*   **Type / Scope:** 2D Board Camera, Scene/Pour Caches & GPUI Canvas Renderer
*   **Proposed Changes:** Implement `Camera` (`pan_x_nm: f64`, `pan_y_nm: f64`, `zoom_px_per_nm: f64` clamped to `[1e-8, 1e-2]`, `+Y` up to screen `+Y` down flip, cursor-anchored zoom, and `fit_board` with 5% padding triggered by one-shot `pending_fit` on first non-zero `prepaint` bounds). Implement `Rc<StaticBoardCache>` (outline, cutouts, pads, keepouts, precomputed world AABBs) and `PourMeshCache` (keyed by `(run_id, Arc<FilledZone> pointer / pour_revision_idx)`, triangulating hole-bearing `FilledPolygon`s once via `earcutr`). Clip canvas painting with `window.with_content_mask(Some(ContentMask { bounds }))`. Render orthogonal tracks and axis-aligned rectangular SMD pads via `paint_quad`, and 45° tracks, rotated/oval/roundrect pads, vias/drills, and filled zones via `PathBuilder`, filtering layers/overlays and world AABBs inline in z-order (outline/cutouts → pours → keepouts → tracks → pads with THT `#d4a017` → uniform vias `#e2e8f0`/`#0f172a`) using `pcb_svg::layer_color`. Wire macOS drag-pan, `.on_pinch`, `.on_scroll`, and unit tests for `Camera` projection/unprojection, degenerate `0x0` `fit_board`, cursor-anchored zoom invariant, and AABB culling.

#### 13. `crates/pcb-ui/src/app.rs` and `crates/pcb-ui/src/main.rs` (Create)

*   **Type / Scope:** GPUI-Kit Application Shell, Views & Entrypoint
*   **Proposed Changes:** Bootstrap `gpui_kit::platform::application().with_assets(gpui_kit::assets::Assets)`, `gpui_kit::init(cx)`, `Theme::change(ThemeMode::Dark, None, cx)`, `gpui_kit::open_window(...)`, and macOS shutdown (`Cmd+Q` action + `cx.on_window_closed` signalling worker shutdown). Initialize on the first sorted fixture in `KiCadReference` mode; auto-start runs when switching to `GridRouter`/`ShapeRouter` or switching fixtures while in a routed mode; surface load/parse/`RouteError` failures in a non-fatal inline error banner. Compose the 4 docked regions: top toolbar (fixture `Select`, `EngineMode` segmented buttons, Run/Stop, Fit-to-Board, status badge), left layer sidebar (`Checkbox`es colored via `pcb_svg::layer_color`), center `BoardCanvas` (`.track_focus` shortcuts `F`, `Space`, `Left`/`Right`, `1`–`9`), and bottom timeline bar (Play/Pause, Step Back/Forward, `Slider`, Live toggle, active `EventMeta` label; hidden with static-mode banner in `KiCadReference` mode). Poll the `TimelineStore` watermark in a `cx.spawn` + `cx.background_executor().timer(Duration::from_millis(16))` loop without holding the `RwLock` across `cx.notify()`.

#### 14. `.github/workflows/ui.yml` (Create), `README.md`, `crates/README.md` (Modify), `crates/pcb-trace/README.md`, `crates/pcb-ui/README.md` (Create)

*   **Type / Scope:** macOS CI Workflow & Documentation Updates
*   **Proposed Changes:** Add `.github/workflows/ui.yml` on `macos-latest` (`permissions: { contents: read }`, `dtolnay/rust-toolchain@stable` with `components: rustfmt, clippy`, `Swatinem/rust-cache@v2` with `workspaces: crates/pcb-ui`) triggered on pushes/PRs to `main` touching `crates/pcb-ui/**`, `crates/pcb-core/**`, `crates/pcb-trace/**`, `crates/pcb-pour/**`, `crates/pcb-router-*/**`, `crates/pcb-io/**`, `crates/pcb-svg/**`, or `crates/pcb-harness/**`, running `fmt`, `clippy --all-targets -- -D warnings`, and `test`. Update `README.md` and `crates/README.md` to document `pcb-trace` and `pcb-ui` (`cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`), and create `crates/pcb-trace/README.md` and `crates/pcb-ui/README.md`.

*   **Phase 2 Verification Checkpoint:**
    *   `cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check`
    *   `cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings`
    *   `cargo test --manifest-path crates/pcb-ui/Cargo.toml`

---

### Verification Plan

#### Automated Edge-Case Test Checklist
*   **`pcb-trace`:** empty store `frame_at(0)`, out-of-bounds `frame_at(usize::MAX)`, 1-based/non-contiguous `NetId`s and unknown `NetId` ignoring, rip-up clearing and re-routing the same net, delta `LockedCopperAdded` accumulation, per-zone `Arc<FilledZone>` deduplication across multiple `PoursUpdated` snapshots, and `from_static_solution`.
*   **`pcb-router-grid` / `pcb-router-shape` / `pcb-pour` (`tests/observe.rs`):** observed-vs-unobserved output parity, final-frame equality with `RouteOutput.solution` (including warm-started `seeded_geometry`, `ShapeRouter` rollback/`best_snap`/`post_opt`, and `PourPipeline` Tier 2/3 recovery), `PourPipeline::route_observed` on non-poured boards (`board.zones.is_empty()`), and cooperative cancellation during signal routing and recovery/pour stages returning `Err(RouteError::Cancelled)`.
*   **`pcb-ui`:** `Camera::fit_board` on degenerate `0x0` viewport, cursor-anchored zoom invariant (`screen_to_world(cursor)` unchanged before/after zoom), world-AABB culling, `PCB_FIXTURES_DIR` override and missing-manifest error handling, persistent worker mailbox coalescing/cancellation, and `state.rs` `FollowLive` ↔ `Pinned` transitions.

#### Manual Interactive Verification (macOS desktop)
*   Launch `cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`.
*   Verify CUJ 1 on `sample_breakout` and `combined_unit` (frame-1 fit inside docked chrome with no clipping bleed, drag pan, trackpad pinch/scroll zoom, layer & pour toggles matching `pcb-svg` colors, `KiCad Reference` view).
*   Verify CUJ 2 on `envelope_follower` and `drum_sequencer` under both `GridRouter` and `ShapeRouter` (live follow-head updates, dragging slider backward to inspect rip-ups, forward through `post_opt` and pour stages, returning to Live).
*   Verify CUJ 3 by starting `combined_unit` on `GridRouter`, switching mid-run to `ShapeRouter`, and then closing with `Cmd+Q`, confirming cancellation at the next boundary and process exit with status `0`.
