# Interactive GPUI-Kit PCB Viewer and Routing Timeline

*   **Author:** Brett Morgan
*   **Status:** Complete
*   **Date:** 2026-12-28

--------------------------------------------------------------------------------

## Overview

`pcb-router-rs` currently inspects boards and routing runs through static dark-theme SVGs (`pcb-svg`) and a static HTML comparison site (`pcb-bench`). That output is useful for automated regression tracking and GitHub Pages publishing, but it only shows the final routed state as a flat image.

This design introduces a native desktop viewer built with `gpui-kit`, targeting macOS in v1 while isolating filesystem I/O and background worker execution inside `platform.rs` so a future `wasm32-unknown-unknown` browser build remains viable. The application loads the repository's existing KiCad fixtures, lets the user switch between read-only `KiCad Reference` copper, `GridRouter` (grid-based A* PathFinder), and `ShapeRouter` (shape-based PathFinder with post-routing geometry optimization `post_opt`), with both routers wrapped in `PourPipeline` to match `pcb-bench`. Users can pan and zoom across the board, toggle individual copper and structural layers, and scrub backward and forward through an in-memory recording of the live routing run via a timeline slider.

## The Problem

When developing, comparing, or debugging PCB routing engines in `pcb-router-rs`, static SVGs break down in two places:

1. **Dense board inspection lacks interactivity.** Real fixtures such as `drum_sequencer` (188 nets) and `combined_unit` (312 nets, 564 footprints, 4 copper layers) pack overlapping tracks, vias, pads, keepouts, and copper pours into a single image. Without interactive pan, zoom, and per-layer visibility toggles, it is slow to inspect a specific region or separate signal layers from inner planes and pours.
2. **Routing behavior over time is invisible.** `Router::route` and `SeededRouter::route_seeded` (the `SeededRouter` method that accepts pre-existing mutable warm-start copper and immutable locked obstacles via `RouteSeed`, used by `PourPipeline` to hand off plane fanout before signal routing) are black-box synchronous calls that return only the final `RouteOutput`. Developers cannot see which nets routed without conflicts on pass 1, which nets triggered PathFinder rip-up-and-reroute cycles, how `ShapeRouter`'s `post_opt` (post-routing wire-shortening and via-reduction pass) reshaped geometry, or how `PourPipeline` stages (plane fanout, signal routing, copper fill with dead-copper pruning, stitching vias, and stranded-pad recovery) altered the board.

Solving both problems requires two components: an opt-in observation seam with zero allocation overhead when unobserved that records net-level and pour-stage events in memory, and an interactive GPU-accelerated desktop viewer that renders those events on a scrubbable timeline without regressing Linux CI or core workspace build times.

## Goals

*   **Interactive board navigation:** Pan and zoom across all 10 repository KiCad fixtures (from 11-net `drum_sequencer_riser` to 312-net, 4-layer `combined_unit`) and fit the board to the viewport on demand.
*   **Layer visibility control:** Toggle individual copper layers (`F.Cu`, inner layers, `B.Cu`) and structural overlays (board outline/cutouts, pads, keepouts, filled copper pours, vias) independently, using the dark-theme layer color palette in [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs) (re-exported by [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs)) for visual parity.
*   **Mode switching with pour parity:** Switch between read-only `KiCad Reference` copper (`LoadedKicadBoard.reference`, the fixture's pre-existing routed copper), `PourPipeline<GridRouter>`, and `PourPipeline<ShapeRouter>` on the selected fixture from the UI, matching `pcb-bench` behavior on both poured and non-poured boards.
*   **Live, scrubbable routing timeline:** Record net-level route/rip-up deltas, `post_opt` updates, and `PourPipeline` stages in memory and scrub backward or forward to any step via a timeline slider with live follow-head mode and single-step controls.
*   **Responsive execution and cancellation:** Run routing on a single persistent background worker thread so the UI stays responsive, and cancel in-flight runs at the next net, `post_opt`, or pour-stage boundary when the user switches fixtures, switches modes, or closes the window.
*   **Zero regression to core workspace and Linux CI:** Keep `pcb-core` free of runtime dependencies, keep `Router::route` and `SeededRouter::route_seeded` unchanged with zero allocation overhead when unobserved, keep `crates/pcb-ui` under `[workspace] exclude` so `ubuntu-latest` CI and `cargo-mutants` do not compile GUI dependencies, and validate `crates/pcb-ui` in a dedicated `macos-latest` GitHub Actions job.
*   **Isolated platform module:** Keep native filesystem loading and worker-thread execution inside `crates/pcb-ui/src/platform.rs` so the UI state, timeline store, and canvas renderer stay decoupled from native OS calls.

## Non-Goals

*   **Trace file persistence:** Writing routing histories to disk or loading saved trace files from CLI runs.
*   **Low-level A* frontier capture:** Recording individual A* node pops, open-set expansions, or per-cell cost maps.
*   **Timed animated replay:** Auto-playing recorded timelines at a fixed playback rate (deferred to Future Improvements; v1 covers live follow-head, slider scrubbing, and step buttons).
*   **Board editing:** Moving components, pads, keepouts, tracks, or vias in the UI.
*   **Router parameter tuning:** Exposing internal router configuration knobs (such as congestion weights, grid pitch, or iteration limits) in the UI.
*   **Arbitrary file loading:** OS file-picker dialogs or loading external `.kicad_pcb` files outside `fixtures/kicad/` in v1.
*   **Browser WASM build in v1:** Shipping or deploying the `wasm32-unknown-unknown` target (and refactoring `Instant::now()` across `pcb-router-*` / `pcb-pour` for WASM) was deferred out of v1. *(Superseded: [`crates/pcb-core/src/time.rs`](../../crates/pcb-core/src/time.rs) (`ElapsedTimer`) has since replaced `Instant::now()` across those crates, and a standalone WASM/WebGL2 browser viewer in [`crates/pcb-wasm/`](../../crates/pcb-wasm/Cargo.toml) + [`web/`](../../web/package.json) is now implemented; see [`docs/designs/web_frontend.md`](web_frontend.md).)*

## Open Questions

None.

## Critical User Journeys (CUJs)

### CUJ 1: Interactive Board and Layer Exploration

*   **Given:** The user launches `pcb-ui` on macOS from the repository workspace (opening `sample_breakout` in read-only `KiCad Reference` mode, falling back to the first alphabetically sorted fixture if absent) and selects a multi-layer fixture (for example, `combined_unit` or `drum_sequencer`).
*   **When:** The user drags to pan, scrolls or pinches to zoom into a dense component cluster, and toggles individual copper layers and filled copper pours in the layer panel.
*   **Then:** The viewport updates within the 16 ms frame budget without painting past the canvas bounds over toolbar or sidebar chrome, hidden layers and pours disappear immediately while remaining layers stay visible in `pcb_core::layer_color` colors (re-exported by `pcb-svg`), and pressing fit-to-board resets the camera to frame the full board outline within the canvas bounds.

### CUJ 2: Live Routing Playback and Timeline Scrubbing

*   **Given:** A fixture is loaded and the user switches the mode selector to `GridRouter` or `ShapeRouter` (or clicks Run).
*   **When:** Routing executes on the background worker, emitting plane fanout, net-level route/rip-up events, `post_opt` updates, and copper pour stages; the user watches live progress, then drags the time slider backward to an earlier PathFinder iteration and forward again.
*   **Then:** While following live, the canvas updates at the 30–60 Hz watermark check cadence as new events arrive without blocking the UI thread. Once the user drags the slider or steps backward, follow-head mode pauses and the canvas displays the exact tracks, vias, and pours present at that timeline index; dragging back to the live edge (or clicking "Live") resumes following live progress.

### CUJ 3: Engine Flipping and Cooperative Cancellation

*   **Given:** A long routing run (such as `combined_unit`) is actively executing on the background worker under `GridRouter`.
*   **When:** The user switches the mode selector to `ShapeRouter` (or `KiCad Reference`), switches to a different fixture, or quits the application (`Cmd+Q` or closing the last window).
*   **Then:** The active observer signals cancellation at the next net, `post_opt`, or pour-stage boundary, the background router returns `Err(RouteError::Cancelled)` and drops its routing heap before the worker starts the latest requested run (or the application exits with status `0` within a short bounded shutdown window).

## Technical Plan (Architecture)

### 1. Workspace and Crate Boundaries

The design splits into two layers: pure-Rust, platform-independent observation and timeline indexing inside the main Cargo workspace (tested on `ubuntu-latest` CI and `cargo-mutants`), and the `gpui-kit` desktop application in `crates/pcb-ui` under `[workspace] exclude` (with its own committed `Cargo.lock`, tested on a dedicated `macos-latest` GitHub Actions job).

```text
Main Cargo Workspace (ubuntu-latest CI + cargo-mutants)
┌─────────────────────────────────────────────────────────────────────────┐
│  pcb-core (std-only, zero runtime deps)                                 │
│   └─ observe: RouteObserver, RouteEvent, RoutePhase                     │
│   └─ router:  RouteError::Cancelled, route_seeded_observed(...)         │
│   └─ color:   layer_color / stackup_layer_color palette                 │
│         ▲                 ▲                 ▲                 ▲         │
│         │                 │                 │                 │         │
│   pcb-trace        pcb-router-grid   pcb-router-shape     pcb-pour      │
│   (TimelineStore,   (per-net emit     (PathFinder +       (PourPipeline │
│    FrameSnapshot)    when observed)    post_opt events)    stage events)│
│                                                                         │
│   pcb-harness (manifest/fixture loader)  pcb-svg (re-exports palette)   │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ path dependencies
Excluded GUI Crate (macos-latest CI, own Cargo.lock)
┌───────────────────────────────┴─────────────────────────────────────────┐
│  crates/pcb-ui (gpui-kit = "1"; transitive gpui = "=0.3.0")             │
│   ├─ platform.rs  fixture loader (via pcb-harness), persistent worker   │
│   ├─ state.rs     AppState, LayerVisibility, ScrubMode, RunStatus       │
│   ├─ canvas.rs    Camera (Nm +Y up -> px +Y down), StaticBoardCache,    │
│   │               PourMeshCache (earcutr), BoardCanvas Entity           │
│   └─ app.rs       Root view, Toolbar, LayerSidebar, TimelineBar         │
└─────────────────────────────────────────────────────────────────────────┘
```

### 2. Observation Seam in `pcb-core`

To keep `pcb-core` dependency-free, preserve existing callers (`pcb-bench`, `pcb-harness`—the scenario and design-rule-check (`DRC`) test harness—and tests), and keep the trait surface minimal for future PyO3 bindings, observation is opt-in and additive:

*   **Cancellation variant:** Add `RouteError::Cancelled` to `pcb_core::RouteError`.
*   **Event types (`pcb_core::observe`):**
    *   `RoutePhase` (`#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]`): `PlaneFanout`, `SignalRouting`, `PostOpt`, `PourFill`, `PourStitch`, `StrandedRecovery`.
    *   `RouteEvent` (`#[derive(Clone, Debug, PartialEq)]`):
        *   `PhaseStarted { phase: RoutePhase }`
        *   `IterationStarted { iteration: u32, conflicting_nets: usize, unrouted_nets: usize }`
        *   `NetRouted { net: NetId, tracks: Vec<Track>, vias: Vec<Via> }`
        *   `NetRippedUp { net: NetId }`
        *   `LockedCopperAdded { tracks: Vec<Track>, vias: Vec<Via> }` (strictly for immutable copper: plane fanout stubs, stitching vias, and Tier 1 recovery dog-bone stubs)
        *   `PoursUpdated { zones: Vec<FilledZone> }` (each `FilledZone` contains one or more `FilledPolygon { outer, holes }`)
        *   Completion is represented by the synchronous `Result<RouteOutput, RouteError>` return value rather than a `Finished` event, avoiding duplicate or mid-run completion signals when `PourPipeline` invokes an inner router multiple times.
    *   `RouteObserver` trait:
        ```rust
        pub trait RouteObserver {
            fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()>;
            fn wants_events(&self) -> bool { true }
            fn is_cancelled(&self) -> bool { false }
        }
        ```
        Decoupling `wants_events()` and `is_cancelled()` from `on_event()` lets speculative sub-calls (such as `PourPipeline` recovery attempts) poll cancellation without paying for event construction or geometry cloning.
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
    The trait seam lives on `SeededRouter` (rather than `Router`) because `PourPipeline<R>` runs pre-routing plane fanout, passes that immutable copper into the inner engine via `RouteSeed`, and delegates signal routing to `self.inner.route_seeded_observed(...)`. Existing `Router::route` and `SeededRouter::route_seeded` implementations delegate to `route_seeded_observed(..., None)`. When `observer` is `None`, engines skip all event construction and allocation.

### 3. Engine and Pour Pipeline Instrumentation

*   **`pcb-router-grid`:** Inside the PathFinder loop, check `is_cancelled()` at net/iteration boundaries and construct `RouteEvent`s only when `obs.wants_events()` is true. Emit warm-started mutable seed routes verbatim (excluding immutable `seed.locked_*` copper so fanout is never double-counted), compute board-wide conflict/unrouted counts at iteration starts only when emitting events, and emit per-net tracks and vias on net completion. Return `Err(RouteError::Cancelled)` immediately on cancellation.
*   **`pcb-router-shape`:** Check `is_cancelled()` at net, iteration, and `post_opt` boundaries, and emit `RouteEvent`s only when `obs.wants_events()` is true by cloning each net's `Track`/`Via` vectors directly (excluding `seed.locked_*`). To keep each timeline frame aligned with the copper state at that step and ensure the final frame matches `RouteOutput` exactly, emit per-net updates whenever the engine rolls back a regressed net, restores its best PathFinder snapshot, or applies `post_opt` and final canonicalization (excluding immutable locked copper from the diff).
*   **`pcb-pour` (`PourPipeline<R>`):** Add `PourPipeline::route_observed(&self, board: &Board, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` (with `Router::route` delegating to `None`).
    *   `PourPipeline` executes in stages: Stage 0 (plane fanout), Stage 1 (inner signal routing), Stage 2 (initial `i_overlay` polygon-boolean copper fill and stitching vias), Stage 3 (stranded-pad recovery: Tier 1 immutable dog-bone stubs, Tier 2 pour-aware rerouting, Tier 3 bounded rip-up of blocking nets—each refilling dirty pour layers), and optional Stage 3b (EMI stitching).
    *   When `board.zones.is_empty()`, branch on `observer`: call `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)` when `observer.is_some()` so non-poured fixtures still emit events and honor cancellation, and call `self.inner.route(board)` directly when `observer.is_none()`.
    *   Emit `LockedCopperAdded` strictly for immutable copper (Stage 0 fanout, stitching vias, Tier 1 stubs, and Stage 3b EMI stitching), and `PoursUpdated` after each pour fill pass.
    *   Forward `observer` into Stage 1 signal routing. For Stage 3 Tier 2/3 speculative recovery attempts, pass a cancellation-only observer wrapper (`wants_events() == false`) so `Err(RouteError::Cancelled)` propagates out of crate-internal recovery helpers without emitting events for discarded candidates or running wasted geometry clones. After each committed Tier 2/3 step, diff non-locked copper per `NetId` and emit `NetRippedUp` / `NetRouted` so no locked copper is double-counted and the final timeline frame matches `RouteOutput`.

### 4. In-Memory Indexed Timeline (`crates/pcb-trace`)

`crates/pcb-trace` is a `std`-only workspace crate depending only on `pcb-core`, reused by both `crates/pcb-ui` and the workspace `tests/observe.rs` integration test suites. It indexes routing history in memory without duplicating untouched nets on each step:

*   **Data model (`TimelineStore`):**
    *   `net_slots: HashMap<NetId, usize>` — maps non-contiguous or 1-based `NetId`s from `board.nets` to dense slots (events with unknown `NetId`s are ignored).
    *   `events: Vec<EventMeta>` — lightweight `Copy` per-step metadata (`index`, `phase`, `iteration`, `net`, `kind`), avoiding per-event `String` heap allocations; [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs) also provides on-demand `format_phase(RoutePhase)` and `EventMeta::format_label(&self, board: Option<&Board>) -> String` formatting helpers (while [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) retains its own separate `format_phase` and `format_event_label`).
    *   `net_revisions: Vec<Vec<(usize, Option<Arc<NetCopper>>)>>` — per-net revision lists storing `(event_idx, Some(Arc<NetCopper>))` on `NetRouted` and `(event_idx, None)` on `NetRippedUp`.
    *   `locked_copper_revisions: Vec<(usize, Arc<NetCopper>)>` — append-only delta chunks for `LockedCopperAdded` (typically 2–5 chunks per run).
    *   `pour_revisions: Vec<(usize, Vec<Arc<FilledZone>>)>` — per-zone deduplicated pour snapshots; unchanged zones reuse the previous `Arc<FilledZone>` across incremental refills.
*   **Static reference mode:** `TimelineStore::from_static_solution(board, solution, phase)` populates a 1-frame store from `LoadedKicadBoard.reference` (placing any unnetted or unknown-`NetId` reference copper into `locked_copper_revisions` so no reference copper is dropped).
*   **Complexity and resource estimates:**
    *   Appending an event is `O(1)` amortized and copies only the single modified net (estimated `10–25 MiB` for 10k events on `combined_unit`, within the `64 MiB` NFR budget).
    *   Seeking to any `event_idx` (forward or backward) runs one binary search per net (`<= 312` searches; estimated `< 5 µs`, targeting `< 100 µs` in the NFR) and returns an owned `'static` `FrameSnapshot`.

### 5. Desktop UI and Canvas Architecture (`crates/pcb-ui`)

#### Platform Module (`crates/pcb-ui/src/platform.rs`)

*   **Fixture discovery & loading:** Reuse `pcb-harness`'s `fixtures/kicad/manifest.json` parser, `PCB_FIXTURES_DIR` override (defaulting to `fixtures/kicad/` relative to the repository root), per-fixture `KicadLoadOptions` overrides (`DesignRulesOverride`, `NetRuleOverride`, `ignore_nets`), and sibling `.kicad_pro` project-file loading via a `pub` helper in `pcb-harness` that skips `pcb_drc::check_drc` on UI load. Keep `platform.rs` as concrete structs and functions (no single-implementation `FixtureProvider` trait).
*   **Single persistent background worker:** Spawn one persistent worker thread reading from a 1-slot `Mutex<Option<RunRequest>>` + `Condvar` mailbox. Each request carries a monotonically increasing `run_id: u64`. Switching fixtures, switching modes, or closing the app sets the active `Arc<AtomicBool>` cancel flag and overwrites the 1-slot mailbox (or signals shutdown on quit). The worker finishes cancelling the previous run and drops its heap before starting only the latest requested job, preventing overlapping `combined_unit` heaps (~512 MiB each) in RAM.
*   **Shared `TimelineStore` ingestion:** Each run creates a fresh `Arc<RwLock<TimelineStore>>` paired with an `AtomicUsize` event-count watermark and `Arc<Mutex<RunStatus>>`. The worker's `RouteObserver` checks the cancel flag, deduplicates unchanged `FilledZone`s against its last-emitted pour vector before acquiring the write lock, pushes each event into `TimelineStore`, and bumps the watermark. On the GPUI UI thread, a coalescing poll task runs only while `RunStatus` is `Running` or `Stopping` (exiting on terminal states to avoid idle wakeups), checking the watermark at 60 Hz and updating elapsed time at 2–4 Hz during silent passes. Never hold the `TimelineStore` lock across `cx.notify()`.

#### Window Bootstrap, Layout, Entity Isolation, and Controls

*   Depend on `gpui-kit = "1"` alone (no direct `gpui` dependency; `gpui = "=0.3.0"` is transitive).
*   Bootstrap with `gpui-kit`'s dark theme and macOS clean shutdown (`Cmd+Q` + last-window-closed): set cancel/shutdown flags, wake the `Condvar`, wait at most `200 ms`, and call `cx.quit()` so shutdown never hangs mid-`i_overlay`.
*   **Initial state & auto-run:** Launch with `sample_breakout` (falling back to the first alphabetically sorted fixture if absent) in `EngineMode::KiCadReference` so frame 1 renders immediately without starting a heavy router run. Switching `EngineMode` to `GridRouter` or `ShapeRouter` (or switching fixtures while in a routed mode) automatically cancels any active run (showing `"Stopping..."` briefly) and starts the new run; clicking Stop cancels and transitions to `RunStatus::Cancelled`.
*   **Error UX:** Missing `manifest.json`, `.kicad_pcb` parse failures, worker panics (caught via `catch_unwind`), and non-cancellation `RouteError`s display a non-fatal inline error banner in the toolbar/canvas area.
*   **Entity isolation & layout (4 docked regions, no floating HUD overlays):**
    *   Isolate `BoardCanvas` as its own GPUI `Entity` separate from the root chrome (`Toolbar`, `LayerSidebar`, `TimelineBar`). While `ScrubMode::Pinned` is active, watermark updates notify only the timeline/toolbar chrome and never repaint `BoardCanvas`.
    *   **Top toolbar:** Fixture `Select`/dropdown, `EngineMode` segmented buttons (`KiCad Reference` | `GridRouter` | `ShapeRouter`), Run/Stop button, Fit-to-Board (`F`) button, and compact status badge (status, phase, elapsed time, event count).
    *   **Left sidebar:** Per-layer `Checkbox` visibility toggles colored via `pcb_svg::layer_color(board, layer)` (canonical palette in [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs), re-exported by [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs)) plus 5 structural overlay checkboxes (Outline/Cutouts, Pads, Vias, Keepouts, Copper Pours).
    *   **Center viewport:** `BoardCanvas` entity rendering the interactive 2D `canvas(...)`.
    *   **Bottom timeline bar:** Replaced by a static-mode banner in `KiCad Reference` mode; in routed modes, `render_timeline_bar` shows Step Back/Forward buttons (or Left/Right arrow keys), horizontal scrub `Slider` (`0..=total.saturating_sub(1)`), "Live" follow-head toggle (`ScrubMode::FollowLive` vs. `ScrubMode::Pinned(usize)` in `state.rs`), right-aligned monospace frame counter, and the active frame's truncated `EventMeta` label with a hover `Tooltip`, using fixed-width slot constants (`TIMELINE_SLIDER_MIN_WIDTH`, `TIMELINE_LIVE_BTN_WIDTH`, `TIMELINE_COUNTER_WIDTH`, `TIMELINE_EVENT_LABEL_WIDTH`; see [`docs/designs/fixed_width_timeline_bar.md`](fixed_width_timeline_bar.md)).

#### 2D Board Canvas and Performance Strategy

*   **Coordinate system & input:** `Camera` maps `pcb-core`'s `i64` nanometers (`+Y` up) to GPUI window pixels (`+Y` down) via `f64` subtraction from pan before scaling so large nanometer coordinates never lose `f32` precision. Fit-to-board runs via a one-shot `pending_fit` flag on the first non-zero canvas `prepaint` bounds. Canvas painting is clipped to canvas bounds (`window.with_content_mask`) so zoomed-in geometry never paints over docked chrome. Dragging with the primary mouse button pans; trackpad pinch and mouse-wheel scroll zoom around the cursor; keyboard shortcuts (`F`, `Left`/`Right`, `1`–`9`) attach to the root view element holding `.track_focus`.
*   **Scene caching, draw order, and rendering:**
    *   Memoize the active `(run_id, frame_index, Rc<FrameSnapshot>)` on `BoardCanvas` so pan, zoom, and layer-visibility repaints never acquire `TimelineStore`'s read lock (which is taken only when `run_id` or `frame_index` changes; estimated `< 5 µs`, `< 100 µs` NFR budget).
    *   Cache two geometry structures: `StaticBoardCache` (outline, cutouts, pads, keepouts, world AABBs; rebuilt on fixture load) and `PourMeshCache` (keyed by `(run_id, pour_revision, zone_idx)` and cleared on fixture switch or new `run_id`, triangulating all non-trivial `FilledPolygon`s—including KiCad reference keyhole-seam pours where `holes.is_empty()` but `outer.vertices.len() > 4`—once via `earcutr`).
    *   Draw z-order: board outline/cutouts → filled copper pours → keepouts → tracks by layer → pads (SMD in layer color, THT in `pcb-svg` gold) → vias/drills rendered uniformly without `pcb-drc` stitching-via classification. Use `paint_quad` for orthogonal tracks and axis-aligned rectangular SMD pads, and `PathBuilder` for diagonals, rotated/oval/roundrect pads, round vias/drills, outlines, and pours, culling every primitive against the visible world-space AABB.

### 6. CI Integration

*   **Existing Linux CI ([`.github/workflows/pages.yml`](../../.github/workflows/pages.yml)):** The Rust `build` job stayed unchanged for `ubuntu-latest` — `crates/pcb-trace` is included automatically in `cargo test --workspace`, `cargo clippy --workspace`, and `cargo fmt --all -- --check`, while `crates/pcb-ui` is excluded by root `[workspace] exclude`. *(Later restructured for the web frontend with `build-web`, `assemble-pages`, and `deploy`, and subsequently split into path-filtered `changes`, `test`, `evidence`, and `rust-ci` gate jobs; see [`docs/designs/web_frontend.md`](web_frontend.md).)*
*   **New macOS UI CI job (`.github/workflows/ui.yml`):** Runs on `macos-latest` on pushes/PRs to `main` touching `crates/pcb-ui/**`, `crates/pcb-core/**`, `crates/pcb-trace/**`, `crates/pcb-pour/**`, `crates/pcb-router-*/**`, `crates/pcb-io/**` (the KiCad I/O crate), `crates/pcb-svg/**`, `crates/pcb-drc/**`, `crates/pcb-harness/**`, or `.github/workflows/ui.yml`. Runs `fmt --check`, `clippy --all-targets -- -D warnings`, and `test` against `crates/pcb-ui/Cargo.toml`.
*   **Mutation testing (`.cargo/mutants.toml` & `.github/workflows/mutants.yml`):** `.cargo/mutants.toml` uses `exclude_globs`, so adding `crates/pcb-trace` to `[workspace] members` includes it automatically (not matched by `exclude_globs`); update the header comment and workflow description to reflect 7 scoped crates.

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
*   **Cons:** Placing replay indexing inside `pcb-core` expands a deliberately minimal FFI-ready core crate with viewer-oriented state; placing it inside excluded `crates/pcb-ui` removes it from `ubuntu-latest` CI, `cargo-mutants`, and reuse by workspace `tests/observe.rs` suites.
*   **Reason for Rejection:** A dedicated `std`-only workspace crate (`crates/pcb-trace`) keeps `pcb-core` minimal while keeping timeline logic CI-tested, mutation-tested, and shared by router/pour integration tests.

### Alternative D: Write Routing Trace Files to Disk from CLI Runs

*   **Pros:** Decouples routing execution from the UI; allows sharing recorded runs or replaying headless CI runs offline.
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
*   **Cons:** Breaks all existing callers (`pcb-bench`, `pcb-harness`, and tests) with no benefit when unobserved.
*   **Reason for Rejection:** An additive `route_seeded_observed` default method preserves existing call sites with zero overhead when `observer` is `None`.

### Alternative H: Run Bare Routers Without `PourPipeline` or Omit `KiCad Reference` Mode

*   **Pros:** Slightly simpler execution path without pour stage events or a static 1-frame reference mode.
*   **Cons:** Running bare routers on poured fixtures (`sample_breakout`, `combined_unit`) does not match `pcb-bench` and omits plane fanout, copper fill, stitching, and stranded-pad recovery; omitting `KiCad Reference` prevents quick visual comparison against the fixture's existing routed copper.
*   **Reason for Rejection:** Wrapping both engines in `PourPipeline` and including read-only `KiCad Reference` mode matches `pcb-bench` output and enables direct baseline comparison at the cost of a 1-frame static `TimelineStore` constructor and `PourPipeline` event forwarding.

## Risks & Mitigations

| Risk | Impact | Mitigation |
| :--- | :--- | :--- |
| **Fixture load, parse, or router failure** (missing `manifest.json`, invalid `.kicad_pcb`, worker panic, or non-cancellation `RouteError`) | Blank screen or UI crash when launching outside repo root or hitting an unsupported board. | Catch load/parse/`RouteError` failures and render a non-fatal inline error banner in the toolbar/canvas; recover from worker panics via `catch_unwind` and transition `RunStatus::Error`. |
| **Local `PCB_FIXTURES_DIR` override inputs** | Pointing `PCB_FIXTURES_DIR` at malformed or oversized local boards could trigger high allocation during import. | Scope v1 to repository fixtures (no external file picker) and rely on `pcb-core`'s `unsafe_code = "forbid"` + `Board::validate()`. |
| **Timeline & pour memory growth** (10–30+ incremental pour refills or pathological PathFinder rip-ups on `combined_unit`) | Heap usage exceeds the `64 MiB` `TimelineStore` target. | Store per-net `Arc<NetCopper>` deltas and deduplicate unchanged pour zones via `Arc<FilledZone>`; clear `PourMeshCache` on new `run_id` or fixture switch. |
| **Cancellation latency & worker RAM accumulation** (long single-net A* or synchronous `i_overlay` polygon-boolean pour pass; rapid engine flipping) | Cancellation delayed until boundary; detached threads could multiply `combined_unit`'s ~512 MiB heap. | Single persistent worker with 1-slot mailbox ensures the worker drops the previous run's heap before starting the next run; propagate `RouteError::Cancelled` inside `pcb-pour/src/recovery.rs`. |
| **Excluded-crate `Cargo.lock` & `gpui` pin drift** (`crates/pcb-ui` excluded from root workspace and pinned to transitive `gpui = "=0.3.0"`) | Core API changes could break `pcb-ui` unnoticed on Linux CI. | Commit `crates/pcb-ui/Cargo.lock` and run `.github/workflows/ui.yml` on `macos-latest` for every PR touching workspace or UI crates. |

## Non-Functional Requirements

*   **Zero Unobserved Overhead:** Calling `Router::route` or `SeededRouter::route_seeded` (with `observer: None`) must perform zero heap allocations for event recording and show no statistically significant regression in `pcb-microbench` (the Criterion microbenchmark crate) timings.
*   **Memory Budget:** In-memory timeline storage for `combined_unit` (312 nets, up to 40 PathFinder iterations, plus pour stages) must stay under `64 MiB` for `TimelineStore` via per-net `Arc<NetCopper>` deltas and per-zone `Arc<FilledZone>` deduplication.
*   **Scrubbing & Viewport Responsiveness:** Random-access timeline seek (`TimelineStore::frame_at`) must complete in `< 100 µs` on `combined_unit`; UI watermark polling runs at 60 Hz only while active; pan/zoom repaints on dense multi-layer boards such as `combined_unit` must remain under `16 ms` per frame via `FrameSnapshot` memoization, `paint_quad`, `PourMeshCache`, and world-AABB culling.
*   **Cancellation Behavior:** Switching fixtures, switching modes, or quitting the app must cancel an active background run at the next net, `post_opt`, or pour-stage boundary (including inside `pcb-pour/src/recovery.rs`) and drop the worker's routing state so its memory is reclaimed before any new run starts (or exit with status `0` within `<= 200 ms` on quit).
*   **Safety & Workspace Invariants:** All workspace crates (`pcb-core`, `pcb-trace`, `pcb-router-*`, `pcb-pour`) and native `crates/pcb-ui` must maintain `unsafe_code = "forbid"` and pass `cargo clippy --all-targets -- -D warnings`.
*   **Backward Compatibility:** Adding `RouteError::Cancelled` preserves all existing function and trait signatures in `pcb-core`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-svg`, and `pcb-harness`, but is a breaking change for exhaustive `match` arms on `pcb_core::RouteError` (no exhaustive `match` arms currently exist outside `crates/pcb-core/src/router.rs`).

## Additional Resources

*   Workspace overview and global invariants: [`README.md`](../../README.md)
*   Routing traits and seed contracts: [`crates/pcb-core/src/router.rs`](../../crates/pcb-core/src/router.rs)
*   Pour pipeline stages and stranded-pad recovery: [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs) and [`crates/pcb-pour/src/recovery.rs`](../../crates/pcb-pour/src/recovery.rs)
*   KiCad fixture manifest and timing/memory budgets: [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json)
*   Canonical copper layer color palette: [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs) (re-exported by [`crates/pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs))
*   `gpui-kit` reference guide: [`.agents/skills/gpui-kit/SKILL.md`](../../.agents/skills/gpui-kit/SKILL.md) and [`.agents/skills/gpui-kit/references/custom-canvas.md`](../../.agents/skills/gpui-kit/references/custom-canvas.md)

## Future Improvements

*   **WebAssembly / Browser deployment (`gpui_platform_web`):** *(Superseded: [`crates/pcb-core/src/time.rs`](../../crates/pcb-core/src/time.rs) (`ElapsedTimer`) replaced `Instant::now()` in `pcb-router-*` and `pcb-pour`, and a standalone WASM/WebGL2 browser viewer in [`crates/pcb-wasm/`](../../crates/pcb-wasm/Cargo.toml) + [`web/`](../../web/package.json) is now published alongside `pcb-bench` on GitHub Pages; see [`docs/designs/web_frontend.md`](web_frontend.md).)*
*   **Timed animated playback:** Add a Play/Pause control and configurable step rate to animate recorded runs forward automatically.
*   **DRC violation and ratsnest overlays:** Run `pcb-drc` (the design-rule-check crate) on the final frame (or on demand) and render clickable DRC violation markers and unrouted ratsnest lines on the canvas.
*   **Net highlighting and hover inspection:** Hit-test tracks, vias, and pads under the cursor to highlight a single net and display its name, layer, width, and rip-up count.
*   **External `.kicad_pcb` file loading:** Add a native file-open dialog (and browser drag-and-drop in WASM) to inspect arbitrary user boards beyond `fixtures/kicad/` (with input-size guards for untrusted external files).

--------------------------------------------------------------------------------

## Detailed Implementation Plan

Implementation is partitioned into two buildable, testable phases aligned with the Linux workspace CI and macOS UI CI boundaries.

### Phase 1: Main Workspace Observation Seam, Timeline Crate & Engine Instrumentation

#### 1. [`Cargo.toml`](../../Cargo.toml) (Modify)

*   **Type / Scope:** Workspace Manifest
*   **Proposed Changes:** Add `"crates/pcb-trace"` to `[workspace] members` and add `exclude = ["crates/pcb-ui"]` under `[workspace]` (later extended with `"crates/pcb-wasm"`, so root [`Cargo.toml`](../../Cargo.toml) now sets `exclude = ["crates/pcb-ui", "crates/pcb-wasm"]`) so `ubuntu-latest` CI and `cargo-mutants` ignore GUI/WASM crates. (Workspace test dev-dependencies in Items 5–7 and `crates/pcb-ui` reference `pcb-trace` via relative path `{ path = "../pcb-trace" }`.)

#### 2. [`crates/pcb-core/src/observe.rs`](../../crates/pcb-core/src/observe.rs) (Create)

*   **Type / Scope:** Core Observation Seam (`std`-only, `#![warn(missing_docs)]`)
*   **Proposed Changes:** Define `RoutePhase` (`#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]`: `PlaneFanout`, `SignalRouting`, `PostOpt`, `PourFill`, `PourStitch`, `StrandedRecovery`), `RouteEvent` (`#[derive(Clone, Debug, PartialEq)]`: `PhaseStarted`, `IterationStarted`, `NetRouted`, `NetRippedUp`, `LockedCopperAdded`, `PoursUpdated`), and `RouteObserver` (`fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()>`, `fn wants_events(&self) -> bool { true }`, `fn is_cancelled(&self) -> bool { false }`). Add unit tests verifying `RouteObserver` cancellation flow, `RoutePhase` trait implementations (`Copy`, `Clone`, `Debug`, `PartialEq`, `Eq`, `Hash`), and `RouteEvent` trait implementations (`Clone`, `Debug`, `PartialEq`).

#### 3. [`crates/pcb-core/src/router.rs`](../../crates/pcb-core/src/router.rs) and [`crates/pcb-core/src/lib.rs`](../../crates/pcb-core/src/lib.rs) (Modify)

*   **Type / Scope:** Core Router Trait, Error Contract & Crate Root Exports
*   **Proposed Changes:** Add `RouteError::Cancelled` with `Display` formatting (`"routing cancelled"`) in `router.rs` (no exhaustive `RouteError` `match` arms exist outside `crates/pcb-core/src/router.rs`). Add default method `SeededRouter::route_seeded_observed(&self, board: &Board, seed: &RouteSeed, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` delegating to `self.route_seeded(board, seed)`. Expose `pub mod observe;` and re-export `RouteEvent`, `RouteObserver`, and `RoutePhase` at crate root in `lib.rs`. Add unit tests covering `RouteError::Cancelled` display and default delegation.

#### 4. [`crates/pcb-trace/Cargo.toml`](../../crates/pcb-trace/Cargo.toml) and [`crates/pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs) (Create)

*   **Type / Scope:** Workspace Crate Manifest & Indexed In-Memory Routing Timeline (`std`-only, `#![warn(missing_docs)]`)
*   **Proposed Changes:**
    *   `Cargo.toml`: Declare `pcb-trace` with `version.workspace = true`, `edition.workspace = true`, `license.workspace = true`, `repository.workspace = true`, `description`, `[lints] workspace = true`, and sole dependency `pcb-core = { path = "../pcb-core" }`.
    *   `src/lib.rs`: Implement `NetCopper { tracks: Vec<Track>, vias: Vec<Via> }`, `EventKind` (`#[derive(Copy, Clone, Debug, PartialEq, Eq)]`: `PhaseStarted`, `IterationStarted`, `NetRouted`, `NetRippedUp`, `LockedCopperAdded`, `PoursUpdated`), `pub const fn format_phase(RoutePhase) -> &'static str`, `Copy` `EventMeta { index: usize, phase: RoutePhase, iteration: Option<u32>, net: Option<NetId>, kind: EventKind }` with `EventMeta::format_label(&self, board: Option<&Board>) -> String`, owned `'static` `FrameSnapshot { nets: Vec<Arc<NetCopper>>, locked: Vec<Arc<NetCopper>>, pours: Vec<Arc<FilledZone>>, pour_revision: usize }` (with `pour_revision` starting at `0` and incrementing by `1` on each `PoursUpdated`), `TimelineStore` (`HashMap<NetId, usize>` slot map ignoring unknown `NetId`s, per-net sorted `Vec<(usize, Option<Arc<NetCopper>>)>`, delta `Vec<(usize, Arc<NetCopper>)>` locked-copper chunks, and per-zone deduplicated `Vec<(usize, Vec<Arc<FilledZone>>)>` pour revisions), and `RecordingObserver<'a>(&'a mut TimelineStore)`. Provide `new(board)`, `from_static_solution(board, solution, phase)` (storing unnetted/unknown-`NetId` copper in `locked_copper_revisions`), `push`, `push_deduped_pours`, `frame_at` (empty snapshot when empty; clamped when out of bounds), `event_meta`, `len`, and `is_empty`. Include unit tests covering the `pcb-trace` edge cases listed in the Verification Plan below.

#### 5. [`crates/pcb-router-grid/Cargo.toml`](../../crates/pcb-router-grid/Cargo.toml), [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs) (Modify), and [`crates/pcb-router-grid/tests/observe.rs`](../../crates/pcb-router-grid/tests/observe.rs) (Create)

*   **Type / Scope:** Grid Router Observation Support & Integration Tests
*   **Proposed Changes:** Add `pcb-trace = { path = "../pcb-trace" }` under `[dev-dependencies]` in `crates/pcb-router-grid/Cargo.toml`. Implement `SeededRouter::route_seeded_observed` on `GridRouter` (delegating `route_seeded` to `None`). Thread `observer: Option<&mut dyn RouteObserver>` into `GridEngine::run` in `astar.rs`. Check `obs.is_cancelled()` at iteration/net boundaries and return `Err(RouteError::Cancelled)` immediately when cancelled. Only when `obs.wants_events()` is true: emit `PhaseStarted(SignalRouting)`, verbatim `NetRouted` for warm-started `seeded_geometry` (excluding `seed.locked_*`), `IterationStarted` (via an `O(nets)` pre-iteration conflict/unrouted scan), `NetRippedUp`, and `NetRouted` (invoking `GridEngine::emit_net_geometry` in [`crates/pcb-router-grid/src/emit.rs`](../../crates/pcb-router-grid/src/emit.rs) into a temporary `RoutingSolution`). Add `tests/observe.rs` using `pcb_trace::TimelineStore` and `RecordingObserver` to verify observed-vs-unobserved parity, final-frame multiset equivalence with `RouteOutput.solution`, and mid-run cancellation.

#### 6. [`crates/pcb-router-shape/Cargo.toml`](../../crates/pcb-router-shape/Cargo.toml), [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs) (Modify), and [`crates/pcb-router-shape/tests/observe.rs`](../../crates/pcb-router-shape/tests/observe.rs) (Create)

*   **Type / Scope:** Shape Router Observation Support & Integration Tests
*   **Proposed Changes:** Add `pcb-trace = { path = "../pcb-trace" }` under `[dev-dependencies]` in `crates/pcb-router-shape/Cargo.toml`. Implement `SeededRouter::route_seeded_observed` on `ShapeRouter` (delegating `route_seeded` to `None`). Check `obs.is_cancelled()` at net, iteration, and `post_opt` boundaries. Only when `obs.wants_events()` is true: clone `NetRouteState.tracks` and `NetRouteState.vias` directly (excluding `seed.locked_*`) to emit `PhaseStarted(SignalRouting)`, `IterationStarted`, `NetRippedUp`, and `NetRouted` during PathFinder; emit `NetRouted` / `NetRippedUp` at pop-cap regression rollback (`should_restore_backup`), post-PathFinder `best_snap` restoration (diffed per net), and `PhaseStarted(PostOpt)` + `optimize_net` / `canonicalize_solution_with_verbatim` (excluding `locked_tracks`/`locked_vias` from the diff). Add `tests/observe.rs` using `pcb_trace::TimelineStore` and `RecordingObserver` to verify final-frame multiset equivalence with `RouteOutput.solution` and cooperative cancellation.

#### 7. [`crates/pcb-pour/Cargo.toml`](../../crates/pcb-pour/Cargo.toml), [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs), [`crates/pcb-pour/src/recovery.rs`](../../crates/pcb-pour/src/recovery.rs) (Modify), and [`crates/pcb-pour/tests/observe.rs`](../../crates/pcb-pour/tests/observe.rs) (Create)

*   **Type / Scope:** Pour Pipeline Observation, Recovery Cancellation & Integration Tests
*   **Proposed Changes:** Add `pcb-trace = { path = "../pcb-trace" }` under `[dev-dependencies]` in `crates/pcb-pour/Cargo.toml`. Add `PourPipeline::route_observed(&self, board: &Board, observer: Option<&mut dyn RouteObserver>) -> Result<RouteOutput, RouteError>` (delegating `Router::route` to `None`). When `board.zones.is_empty()`, branch on `observer`: dispatch to `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)` when `observer.is_some()`, and call `self.inner.route(board)` directly when `observer.is_none()`. Emit `PhaseStarted`, `LockedCopperAdded` (Stage 0 fanout, stitching vias, Tier 1 stubs, and Stage 3b `run_emi_stitching` when enabled), and `PoursUpdated` after each pour pass. Forward `observer` into Stage 1 `route_seeded_observed`. Change the `pub(crate)` return type of `recover_tier2_pour_aware` and `recover_tier3_bounded_ripup` in `recovery.rs` from `Result<(), PourError>` to `Result<(), RouteError>` (converting internal `PourError` via `pour_err_to_route_err` inside `recovery.rs` so public `PourError` is untouched), and thread a cancellation-only observer wrapper (`wants_events() == false`) so `Err(RouteError::Cancelled)` propagates instead of being swallowed. After each committed Tier 2/3 recovery step in `pipeline.rs`, diff non-locked `tracks`/`vias` per `NetId` (excluding already-emitted `LockedCopperAdded` copper) and emit `NetRippedUp` / `NetRouted` for changed nets. Add `tests/observe.rs` using `pcb_trace::TimelineStore` and `RecordingObserver` covering non-poured short-circuit, poured final-frame multiset equality (`nets + locked + pours == RouteOutput.solution`), and cancellation during both signal routing and recovery/pour stages.

#### 8. [`crates/pcb-harness/src/fixtures.rs`](../../crates/pcb-harness/src/fixtures.rs), [`crates/pcb-harness/src/lib.rs`](../../crates/pcb-harness/src/lib.rs), [`.cargo/mutants.toml`](../../.cargo/mutants.toml), and [`.github/workflows/mutants.yml`](../../.github/workflows/mutants.yml) (Modify)

*   **Type / Scope:** Shared Fixture Manifest Helper & Mutation-Testing Metadata
*   **Proposed Changes:** Add and re-export (in `crates/pcb-harness/src/lib.rs`) `pub struct FixtureSummary { pub id: String, pub description: String }`, `pub fn list_manifest_fixtures(dir: &Path) -> Result<Vec<FixtureSummary>, String>` (strictly requiring `<dir>/manifest.json` to exist and returning `Err(...)` when absent, sorted alphabetically by `id`), and `pub fn load_fixture_board(dir: &Path, id: &str) -> Result<(Board, RoutingSolution), String>` (loading with per-fixture `KicadLoadOptions` and sibling `.kicad_pro` without running `pcb_drc::check_drc`). Update the header comment in `.cargo/mutants.toml` and line 18 of `.github/workflows/mutants.yml` (`"all 6 scoped crates"` → `"all 7 scoped crates"`) to reflect that `pcb-trace` is automatically included (not matched by `exclude_globs`).

*   **Phase 1 Verification Checkpoint:**
    *   `cargo fmt --all -- --check`
    *   `cargo clippy --workspace --all-targets -- -D warnings`
    *   `cargo test --workspace`
    *   `cargo mutants --package pcb-trace`
    *   `cargo bench -p pcb-microbench` (compare before/after Criterion results when `observer` is `None` to confirm no statistically significant regression; if microbench results are inconclusive, cross-check end-to-end wall times with `pcb-bench` on `envelope_follower` and `drum_sequencer`).

---

### Phase 2: Excluded Desktop Viewer (`crates/pcb-ui`), macOS CI & Documentation

#### 9. [`.gitignore`](../../.gitignore) (Modify) and [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml), `crates/pcb-ui/Cargo.lock` (Create)

*   **Type / Scope:** Git Ignore & Standalone Excluded GUI Crate Manifest/Lockfile
*   **Proposed Changes:** Add `/crates/pcb-ui/target` to root `.gitignore`. Create standalone `crates/pcb-ui/Cargo.toml` (`pcb-ui`, Rust 2024, `unsafe_code = "forbid"`, Clippy lints matching workspace) depending on `gpui-kit = "1"`, `earcutr = "0.4"`, and local path crates `pcb-core`, `pcb-harness`, `pcb-pour`, `pcb-router-grid`, `pcb-router-shape`, `pcb-svg`, and `pcb-trace` (no direct `pcb-io`, `serde`, or `serde_json`), plus `tempfile = "3"` under `[dev-dependencies]`. Set `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`, per `.agents/skills/gpui-kit/SKILL.md`) and `[profile.dev.package."*"] opt-level = 3` (matching root `Cargo.toml`). Generate and commit `crates/pcb-ui/Cargo.lock`.

#### 10. [`crates/pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs) (Create)

*   **Type / Scope:** Platform Abstraction Module (Fixture Loading & Persistent Background Worker)
*   **Proposed Changes:** Implement fixture listing/loading functions delegating to `pcb_harness::{default_fixtures_dir, list_manifest_fixtures, load_fixture_board}` (respecting `PCB_FIXTURES_DIR`, defaulting to `fixtures/kicad/`). Implement `RunController` owning a single persistent worker thread reading from a 1-slot `Mutex<Option<RunRequest>>` + `Condvar` mailbox (with monotonic `run_id: u64`), deduplicating unchanged `FilledZone`s on the worker thread before acquiring the `TimelineStore` write lock, pushing `RouteEvent`s into `Arc<RwLock<TimelineStore>>` (with `catch_unwind` panic recovery and `AtomicUsize` watermark), handling cancellation via `Arc<AtomicBool>`, and performing a bounded wait (`<= 200 ms`) on shutdown. Include unit tests for fixture discovery (`PCB_FIXTURES_DIR` override and missing-manifest error) and cancellation/mailbox coalescing (avoiding `use gpui_kit::*;` because `gpui-kit` re-exports a `test` macro that shadows `#[test]`).

#### 11. [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) (Create)

*   **Type / Scope:** Headless Application State Model (`std` + workspace crates only; no GPUI dependencies)
*   **Proposed Changes:** Define `EngineMode` (`KiCadReference`, `GridRouter`, `ShapeRouter`), `ScrubMode` (`FollowLive` | `Pinned(usize)`), `LayerVisibility` (per-`LayerId` toggles + `outline`, `pads`, `vias`, `keepouts`, `pours`), `RunStatus` (`Idle`, `Stopping`, `Running`, `Finished`, `Cancelled`, `Error(String)`), and on-demand `EventMeta` label formatting. Include unit tests covering mode transitions, layer toggles, label formatting, and `FollowLive` ↔ `Pinned` transitions.

#### 12. [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs) (Create)

*   **Type / Scope:** 2D Board Camera, Scene/Pour Caches & `BoardCanvas` GPUI Entity
*   **Proposed Changes:** Implement `Camera` (`pan_x_nm: f64`, `pan_y_nm: f64`, `zoom_px_per_nm: f64` clamped to `[1e-8, 1e-2]`, `+Y` up to screen `+Y` down flip, cursor-anchored zoom, and `fit_board` with 5% padding triggered via `Rc<RefCell<Camera>>` + `Rc<Cell<bool>>` (`pending_fit`) on first non-zero `prepaint` bounds). Implement `BoardCanvas` as its own GPUI `Entity` memoizing `(run_id, frame_index, Rc<FrameSnapshot>)`, holding `Rc<StaticBoardCache>` (outline, cutouts, pads, keepouts, precomputed world AABBs) and `Rc<RefCell<PourMeshCache>>` (keyed by `(run_id, pour_revision, zone_idx)`, cleared on fixture switch or new `run_id`, triangulating all `FilledPolygon`s where `!holes.is_empty() || outer.vertices.len() > 4` via `earcutr`). Clip canvas painting with `window.with_content_mask(Some(ContentMask { bounds }))`. Render orthogonal tracks and axis-aligned rectangular SMD pads via `paint_quad`, and 45° tracks, rotated/oval/roundrect pads, vias/drills, and filled zones via `PathBuilder`, filtering layers/overlays and world AABBs inline in z-order (outline/cutouts → pours → keepouts → tracks → pads with THT `#d4a017` → uniform vias `#e2e8f0`/`#0f172a`) using `pcb_svg::layer_color`. Wire macOS drag-pan, `.on_pinch`, and `.on_scroll`. Add unit tests for `Camera` projection/unprojection, degenerate `0x0` `fit_board`, cursor-anchored zoom invariant, and AABB culling.

#### 13. [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs) and [`crates/pcb-ui/src/main.rs`](../../crates/pcb-ui/src/main.rs) (Create)

*   **Type / Scope:** GPUI-Kit Application Shell, Views & Entrypoint
*   **Proposed Changes:** Bootstrap `gpui_kit::platform::application().with_assets(gpui_kit::assets::Assets)`, `gpui_kit::init(cx)`, `Theme::change(ThemeMode::Dark, None, cx)`, `gpui_kit::open_window(...)`, and macOS shutdown (`Cmd+Q` action + `cx.on_window_closed` signaling worker shutdown with `<= 200 ms` bounded wait before `cx.quit()`). Initialize on `sample_breakout` (fallback to first sorted fixture) in `KiCadReference` mode; auto-start runs when switching to `GridRouter`/`ShapeRouter` or switching fixtures while in a routed mode; surface load/parse/`RouteError` failures in a non-fatal inline error banner. Attach `.track_focus(&self.focus_handle)` and `.on_key_down` (`F`, `Left`/`Right`, `1`–`9`) to the root view element. Compose the 4 docked regions: top toolbar (fixture `Select`, `EngineMode` segmented buttons, Run/Stop, Fit-to-Board, status badge), left layer sidebar (`Checkbox`es colored via `pcb_svg::layer_color`, re-exported from [`crates/pcb-core/src/color.rs`](../../crates/pcb-core/src/color.rs)), center `BoardCanvas` `Entity`, and bottom timeline bar (Step Back/Forward, `Slider` over `0..=total.saturating_sub(1)`, fixed-width Live toggle / right-aligned monospace counter / truncated `EventMeta` label with hover `Tooltip` using `TIMELINE_SLIDER_MIN_WIDTH`, `TIMELINE_LIVE_BTN_WIDTH`, `TIMELINE_COUNTER_WIDTH`, and `TIMELINE_EVENT_LABEL_WIDTH`; replaced by a static-mode banner in `KiCadReference` mode). Spawn the `16 ms` watermark poll task via `cx.spawn_in(window, ...)` (`weak.update_in(cx, ...)` + `cx.background_executor().timer(Duration::from_millis(16))` so `SliderState` updates with `window`) only while `RunStatus` is `Running` or `Stopping` (exiting on terminal states, updating elapsed time at 2–4 Hz, notifying `BoardCanvas` only in `FollowLive` mode, and never holding the `RwLock` across `cx.notify()`).

#### 14. [`.github/workflows/ui.yml`](../../.github/workflows/ui.yml) (Create), [`README.md`](../../README.md), [`crates/README.md`](../../crates/README.md) (Modify), [`crates/pcb-trace/README.md`](../../crates/pcb-trace/README.md), [`crates/pcb-ui/README.md`](../../crates/pcb-ui/README.md) (Create)

*   **Type / Scope:** macOS CI Workflow & Documentation Updates
*   **Proposed Changes:** Add `.github/workflows/ui.yml` on `macos-latest` (`permissions: { contents: read }`, `dtolnay/rust-toolchain@stable` with `components: rustfmt, clippy`, `Swatinem/rust-cache@v2` with `workspaces: crates/pcb-ui`) triggered on pushes/PRs to `main` touching `crates/pcb-ui/**`, `crates/pcb-core/**`, `crates/pcb-trace/**`, `crates/pcb-pour/**`, `crates/pcb-router-*/**`, `crates/pcb-io/**`, `crates/pcb-svg/**`, `crates/pcb-drc/**`, `crates/pcb-harness/**`, or `.github/workflows/ui.yml`, running `fmt`, `clippy --all-targets -- -D warnings`, and `test`. Update `README.md` and `crates/README.md` to document `pcb-trace` and `pcb-ui` (`cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`), and create `crates/pcb-trace/README.md` and `crates/pcb-ui/README.md`.

*   **Phase 2 Verification Checkpoint:**
    *   `cargo fmt --manifest-path crates/pcb-ui/Cargo.toml -- --check`
    *   `cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings`
    *   `cargo test --manifest-path crates/pcb-ui/Cargo.toml`

---

### Verification Plan

#### Automated Edge-Case Test Checklist
*   **`pcb-trace`:** empty store `frame_at(0)`, out-of-bounds `frame_at(usize::MAX)`, 1-based/non-contiguous `NetId`s and unknown `NetId` ignoring, rip-up clearing and re-routing the same net, delta `LockedCopperAdded` accumulation, per-zone `Arc<FilledZone>` deduplication across multiple `PoursUpdated` snapshots, and `from_static_solution` preserving unnetted reference copper.
*   **`pcb-router-grid` / `pcb-router-shape` / `pcb-pour` (`tests/observe.rs`):** observed-vs-unobserved output parity, final-frame multiset equality (`nets + locked + pours == RouteOutput.solution`, including warm-started `seeded_geometry`, `ShapeRouter` rollback/`best_snap`/`post_opt`, and `PourPipeline` Tier 2/3 recovery without double-counted locked copper), `PourPipeline::route_observed` on non-poured boards (`board.zones.is_empty()`), and cooperative cancellation during signal routing and recovery/pour stages returning `Err(RouteError::Cancelled)`.
*   **`pcb-ui`:** `Camera::fit_board` on degenerate `0x0` viewport, cursor-anchored zoom invariant (`screen_to_world(cursor)` unchanged before/after zoom), world-AABB culling, `PCB_FIXTURES_DIR` override and missing-manifest error handling, persistent worker mailbox coalescing/cancellation, and `state.rs` `FollowLive` ↔ `Pinned` transitions.

#### Manual Interactive Verification (macOS desktop)
*   Launch `cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`.
*   Verify CUJ 1 on `sample_breakout` and `combined_unit` (frame-1 fit inside docked chrome with no paint bleed outside the canvas bounds, drag pan, trackpad pinch/scroll zoom, layer & pour toggles matching `pcb-svg` colors, `KiCad Reference` view).
*   Verify CUJ 2 on `envelope_follower` and `drum_sequencer` under both `GridRouter` and `ShapeRouter` (live follow-head updates, dragging slider backward to inspect rip-ups, forward through `post_opt` and pour stages, returning to Live).
*   Verify CUJ 3 by starting `combined_unit` on `GridRouter`, switching mid-run to `ShapeRouter`, and then closing with `Cmd+Q`, confirming cancellation at the next boundary and process exit with status `0`.
