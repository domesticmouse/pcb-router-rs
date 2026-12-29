# KiCad Fixture Wall-Clock Routing Speed Improvements

*   **Author:** Brett Morgan
*   **Status:** Complete (Milestone 0: #208, Milestone 1: #209)
*   **Date:** 2026-12-27

--------------------------------------------------------------------------------

## Overview

`pcb-router-rs` evaluates two routing engines (`ShapeRouter`, registered in `manifest.json` as `shape-pathfinder`, and `GridRouter`, registered as `grid-pathfinder`, wrapped in `PourPipeline` for boards with copper zones) against 10 real-world KiCad 6–10 fixtures in [`fixtures/kicad/`](../../fixtures/kicad/README.md) (8 multi-zone boards and 2 boards with no copper zones). All baseline timings below were captured with `--release` builds under `pcb-bench --no-scenarios --no-svg --serial` (`--jobs 1`, `emit_debug_overlay = true`, which renders diagnostic visualization layers such as congestion heatmaps and dead-copper outlines). Wall-clock solve times on the larger boards delay local iteration, CI evidence-site builds (GitHub Pages benchmark dashboards), and algorithm comparisons:

*   On `combined_unit` (4 layers, 1,399 pads, 312 nets, 4 zones), `ShapeRouter` + `PourPipeline` (`Shape+Pour`) takes `6,903 ms`, of which `4,156 ms` (60%) is spent in `pcb-pour` stage time with zero Tier 2/3 recovery passes.
*   On `drum_sequencer` (2 layers, 790 pads, 188 nets, 2 zones), `Shape+Pour` takes `4,778 ms`, of which `3,718 ms` (78%) is spent in `pcb-pour` stage time (including Tier 2/3 recovery).
*   On six of the eight multi-zone fixtures (`kick_drum`, `output_mixer_2`, `snare_drum`, `fm_drum`, `drum_sequencer`, `combined_unit`), `pcb-pour` accounts for 49% to 78% of `Shape+Pour` wall-clock time. On `envelope_follower` (`1,978 ms`), `ShapeRouter` accounts for 80% (`1,584 ms`) over 36 PathFinder iterations.
*   `GridRouter` + `PourPipeline` (`Grid+Pour`) takes `178,304 ms` on `combined_unit` and `54,127 ms` on `drum_sequencer` (11× to 26× slower than `Shape+Pour`).

This design covers two sequential milestones—**Milestone 0** (structured per-phase telemetry, baseline regression gating, Longest Processing Time (LPT) suite scheduling, and determinism verification) and **Milestone 1** (structural `pcb-pour` whole-sweep eliminations and single-crate caller-pool parallelism)—to reduce the measured `pcb-pour` stage time by `>= 2×` in aggregate under `-j 4` (and measurably under `--serial`) while producing the phase-level telemetry needed before deciding on `pcb-core`, `pcb-router-shape`, or `pcb-router-grid` hot-loop optimizations.

## The Problem

Two gaps block fast, safe performance work today:

1.  **Unattributed wall-clock time and loose regression gates:** `RouteStats` records only a single aggregate `elapsed_ms` across `PourPipeline`, `ShapeRouter`, and `GridRouter`, and `GridRouter` emits no search counters (`pops`, `pushes`, `ripups`, `ns/pop`). Meanwhile, [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json) enforces wide quality ceilings (such as `max_wirelength_ratio`—candidate wirelength divided by KiCad reference wirelength—up to `1.45`) that do not catch wirelength or via regressions against current baselines, and no automated test verifies that `RoutingSolution` remains identical across single-threaded (`1T`) and multi-threaded (`NT`) runs.
2.  **Redundant and serial copper-pour work (`pcb-pour`):** `PourPipeline` executes full-board `i_overlay` (integer polygon boolean) sweeps sequentially across independent copper layers, pours unused outer layers twice during Pipeline Stage 0 plane fanout, runs an unculled full-board `i_overlay` sweep in `stitch::legal_via_region` on every poured net and Tier 3 iteration before intersecting with candidate stitching overlaps, and re-runs full-board fills after stitching, Tier 1–3 recovery, and EMI mutations even when only same-net copper changed or only a subset of layers has foreign zones. Additionally, `fanout.rs`, `stitch.rs`, `recovery.rs`, and `emi.rs` duplicate DRC legality checks (with `stitch.rs`, `recovery.rs`, and `emi.rs` scanning pads and keepouts linearly), and `pcb-harness::map_suite` dispatches suite fixtures in manifest order so heavy boards (`combined_unit`, `drum_sequencer`) can finish late as tail stragglers.

## Goals

*   **Milestone 0 — Attribution, Regression Gate, LPT Pool, and Determinism:** Record structured per-phase wall-clock timings (`RouteStats::phases`) in `PourPipeline`, `PostPourRouter`, `ShapeRouter`, and `GridRouter` (plus `GridRouter` search counters and `pcb-pour` `i_overlay` fill counts in `notes`), persist `phases` in `pcb-bench`'s `metrics.json`, add a standalone baseline comparison gate, add a shared scoped thread-pool helper and pull-based Longest Processing Time (LPT) suite scheduler in `pcb-harness`, and enforce automated `1T == 4T` `RoutingSolution` determinism tests before any optimization lands.
*   **Milestone 1 — `pcb-pour` Whole-Sweep Reductions & Caller-Pool Parallelism:** Reduce aggregate `pcb-pour` stage wall-clock time (`pour.stage0_fanout + pour.stage2_initial_fill + pour.stage3_stitch_and_recovery + pour.stage3b_emi`) across the 8 multi-zone KiCad fixtures by `>= 2×` under `-j 4` (with `--serial` wins from eliminated sweeps) by skipping unused layers in Stage 0 fanout, adding an immutable `PourContext` + value-typed `PourState` with centralized `re_extract_only` / dirty-layer refills, scoping `stitch::legal_via_region` to candidate overlap regions, unifying static pad/keepout legality indices in `legality.rs`, and adding deterministic caller-pool `rayon` parallelism inside `pcb-pour`.
*   **Hard Invariant Preservation:** Maintain all DRC cleanliness, wirelength/via non-regression, determinism, thread-isolation, dependency, safety (`unsafe_code = "forbid"`), and memory-cap constraints defined in [Non-Functional Requirements](#non-functional-requirements).

## Non-Goals

*   Committing to `pcb-core`, `pcb-router-shape`, or `pcb-router-grid` hot-loop rewrites before Milestone 0 phase telemetry identifies their exact time shares (deferred; see [Future Improvements](#future-improvements) and [Alternative A](#alternative-a-including-pcb-core-pcb-router-shape-and-pcb-router-grid-hot-loop-rewrites-upfront)).
*   Eager static obstacle pre-subtraction (`(A \ S) \ D`) inside `PourContext` or custom mutable dynamic-copper bin grids (`DynamicCopperBins`) in `legality.rs` before Milestone 0 profiling justifies them (see [Alternative D](#alternative-d-mutable-poursession-eager-static-pre-subtraction-or-dynamiccopperbins)).
*   Trading DRC cleanliness, wirelength, via count, or dead-copper pruning accuracy for speed.
*   Adding `unsafe` code or runtime dependencies to `pcb-core`.
*   Replacing `i_overlay` with custom polygon boolean or offsetting kernels.
*   Spawning private `rayon` thread pools inside `Router::route` or `PourPipeline::route`, or adding `rayon` to `pcb-router-shape` or `pcb-router-grid` in Milestones 0–1.
*   Parallelizing order-dependent PathFinder net routing (deferred; see [Alternative E](#alternative-e-batch-parallel-pathfinder-net-routing-via-rayon)).
*   Reducing `CIRCLE_SIDES = 32` or adding a trig lookup table in `pcb-pour/src/geom.rs` (deferred; see [Alternative F](#alternative-f-reducing-circle_sides--32-or-adding-a-32-entry-trig-lut-in-pcb-poursrcgeomrs)).

## Open Questions

*   **Question 1 (`envelope_follower` 36-iteration tail):** Is `envelope_follower`'s `1,584 ms` runtime in `ShapeRouter` dominated by per-pop cost or by an oscillating rip-up loop driving 36 PathFinder iterations? Milestone 0 phase telemetry and targeted profiling will answer this before any PathFinder or `ShapeRouter` design is proposed.

## Critical User Journeys (CUJs)

### CUJ 1: Measuring and Comparing Routing Performance

*   **Given:** A developer running `--release` builds against [`fixtures/kicad/`](../../fixtures/kicad/README.md) via `cargo run --release -p pcb-bench -- --no-scenarios --no-svg --serial --strict` (for full-suite baseline capture with `emit_debug_overlay = true`) or `cargo run --release -p pcb-router-shape --example shape_profile -- <fixture> --pour` (for single-board phase inspection).
*   **When:** The developer captures a baseline `metrics.json` before a change, captures a candidate `metrics.json` after a change, and runs the standalone baseline comparator (plus `shape_profile --threads 1` vs. `--threads 4` for single-board scaling).
*   **Then:** `pcb-bench` persists structured per-phase wall-clock times (Pipeline Stage 0 fanout, Stage 1 signal routing + inner router phases, Stage 2 initial pour, Stage 3 stitch/recovery, and optional Stage 3b EMI), `estimated_heap_bytes`, and quality metrics in `metrics.json`; `--serial` runs on 1 thread; the comparator prints phase speedups and exits non-zero on any DRC violation/warning (on `expect_pass == true` fixtures), wirelength/via regression, or `manifest.json` heap-ceiling breach; and `shape_profile` prints per-phase timings alongside a deterministic `RoutingSolution` digest.

### CUJ 2: Running Full KiCad Suite Benchmarks with Parallelism

*   **Given:** CI or a local developer running `pcb-bench` with `-j N` (`N > 1`) or `-j 0` (auto-detect available logical cores; `pcb-bench` defaults to `-j 1` serial) across all 10 KiCad fixtures and both engines.
*   **When:** `pcb-harness::map_suite_lpt` dispatches heavier boards first via a pull-based worker pool inside a single scoped `rayon` pool, and `pcb-pour` reuses that active pool for intra-board layer fills and polygon indexing.
*   **Then:** Active worker threads never exceed the resolved worker count (`N`, or detected logical cores for `-j 0`), outer boards are never stolen onto an inner `pcb-pour` join stack, aggregate `pcb-pour` stage runtime across the 8 multi-zone fixtures drops by `>= 2×` under `-j 4`, per-board peak heap stays within `manifest.json` caps, and every fixture produces a bit-for-bit identical `RoutingSolution` to a `--serial` (`1T`) run.

### CUJ 3: Reusing `PourContext` and `PourState` Across Both Pour Wrappers

*   **Given:** `PourPipeline<R>` (for `SeededRouter`s with pre-route fanout and Tier 1–3 recovery) and `PostPourRouter<R>` (for plain `Router`s with post-route pour, stitching, and Tier 1 recovery).
*   **When:** Either wrapper fills, stitches, or recovers copper pours on a multi-zone board.
*   **Then:** Both wrappers execute through the same immutable `PourContext` and value-typed `PourState`, keeping dirty-layer refills, same-net `re_extract_only` skips, and static pad/keepout legality checks consistent without duplicating pour-orchestration logic.

## Technical Plan (Architecture)

### Existing `PourPipeline` Flow

On boards with no declared copper zones (`board.zones.is_empty()`, 2 of the 10 KiCad fixtures), [`PostPourRouter::route`](../../crates/pcb-pour/src/pipeline.rs) short-circuits directly to `self.inner.route(board)`, while [`PourPipeline::route`](../../crates/pcb-pour/src/pipeline.rs) delegates to `PourPipeline::route_observed(board, None)`, which branches on `observer`: calling `self.inner.route(board)` when `observer.is_none()` and `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)` when `observer.is_some()`. On boards with declared copper zones (`!board.zones.is_empty()`), `PourPipeline::route` runs four sequential pipeline stages (plus optional Stage 3b EMI stitching):

1.  **Pipeline Stage 0 (Plane Fanout):** [`run_plane_fanout`](../../crates/pcb-pour/src/fanout.rs) runs two pre-route candidate fills (Pass 1 over inner layers; Pass 2 over inner `LayerRole::Power` layers) to place locked fanout vias/stubs and extract inner-plane `PlaneTrunk` polygons passed as seeds to the signal router. Today, both passes fill and discard outer layers too.
2.  **Pipeline Stage 1 (Seeded Signal Routing):** `self.inner.route_seeded(board, &seed)` routes signal nets around locked fanout copper using the `PlaneTrunk` polygons and raw `board.zones` outlines, then drops its router engine heap upon returning.
3.  **Pipeline Stage 2 (Initial Copper Pour):** [`fill_zones`](../../crates/pcb-pour/src/filler.rs) runs a two-step fill: `fill_candidate_zones` insets the board outline and cutouts into `legal_substrate`, groups same-layer zones into priority-ordered `FillGroup`s (subtracting higher-priority filled zones from lower-priority zones on the same layer in cascading priority order), and computes per-layer `CandidateZone` polygons via `i_overlay`; [`extract_and_prune_dead_copper`](../../crates/pcb-pour/src/connectivity.rs) then builds `IndexedFilledPolygon`s and classifies live copper vs. dead-copper islands (`PourResult`).
4.  **Pipeline Stage 3 (Stitching, Recovery, & Stage 3b EMI):** For each poured net in descending priority order, [`stitch_net_pours`](../../crates/pcb-pour/src/stitch.rs) runs Phase A (spanning-forest vias unifying pad-bearing components) and Phase B (rescue vias in `live_opposite`—the union of live same-net copper on other layers overlapping a padless dead-copper island). If pad-bearing components remain disconnected (`NetComponentAnalysis`—a graph union-find over pads, tracks, vias, and poured islands), [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs) runs up to three escalation tiers: Tier 1 (off-grid dog-bone stubs/vias), Tier 2 (pour-aware fallback trace via `route_seeded`, adding only same-net copper), and Tier 3 (bounded targeted rip-up-and-reroute of blocking foreign nets, accepting a candidate only when it reduces total missing connections or improves wirelength at equal missing connections). Stage 3b (when enabled) adds optional EMI return-path, fence, and grid vias.

[`PostPourRouter::route`](../../crates/pcb-pour/src/pipeline.rs) skips Pipeline Stage 0 and Tier 2/3 recovery, running only Stage 1 (`inner.route`), Stage 2, stitching, Tier 1, and Stage 3b (when enabled).

### System Data Flow & Milestone Boundaries

```text
pcb-bench (-j 1 default / -j N / -j 0)  ──▶  pcb-harness::with_thread_pool + AtomicUsize LPT
                                                     │              [Milestone 0: scoped pool + LPT]
                                                     ▼
                                ┌──────────────────────────────────────────────┐
                                │   PourPipeline<R> / PostPourRouter<R>        │
                                │  [Milestone 1: lightweight PourContext +     │
                                │   value PourState + caller-pool rayon]       │
                                │                                              │
                                │  Pipeline Stage 0: fanout (inner layers only)│
                                │  Pipeline Stage 1: R::route_seeded()         │
                                │  Pipeline Stage 2: PourContext (metadata +   │
                                │     StaticLegalityIndex) ──▶ initial state   │
                                │  Pipeline Stage 3: overlap-scoped stitch /   │
                                │     centralized refill_for_changes /         │
                                │     Tier 1–3 recovery (in-place commit)      │
                                │  Pipeline Stage 3b: optional EMI stitching   │
                                └──────────────────────┬───────────────────────┘
                                                       │
                                                       ▼
                                ┌──────────────────────────────────────────────┐
                                │              pcb-core (std-only)             │
                                │  [Milestone 0: RouteStats::phases]           │
                                │  - PhaseTiming { name, elapsed_ms }          │
                                │  - AabbTree & IndexedFilledPolygon (reused)  │
                                └──────────────────────────────────────────────┘
```

### Concurrency Contract (Pull-Based LPT in `pcb-harness` + Caller-Pool-Only `rayon` in `pcb-pour`)

To keep `pcb-bench --serial` (and default `-j 1`) single-threaded, avoid initializing `rayon`'s global thread pool, prevent outer-board work-stealing during inner `pcb-pour` joins, and avoid thread-pool oversubscription under `-j N`:

*   **Shared scoped pool helper in `pcb-harness`:** [`crates/pcb-harness/src/lib.rs`](../../crates/pcb-harness/src/lib.rs) exposes `with_thread_pool`, which runs on the caller thread when `jobs == Some(1)` (or if pool construction fails) and inside a scoped `rayon::ThreadPool::install(...)` otherwise. `map_suite`, `map_suite_lpt`, `shape_profile --threads <N>`, and the determinism test all reuse this helper.
*   **Pull-based LPT suite scheduler in `pcb-harness`:** When `jobs == Some(1)` (or outside a scoped pool), `map_suite` and `map_suite_lpt` iterate sequentially with `.iter()` and never touch `rayon`. When parallel, `map_suite_lpt` spawns `min(num_threads, items.len())` worker tasks inside `rayon::scope`, each pulling the next descending-weight index from an `AtomicUsize` cursor and placing results in canonical manifest order. This guarantees true LPT launch order (`combined_unit` and `drum_sequencer` launch simultaneously on separate workers), prevents any worker waiting at an inner `pcb-pour` join from stealing an unstarted outer fixture onto its stack (eliminating board-level RSS stacking and spurious `max_elapsed_ms` budget failures), and still lets workers finishing their last fixture steal tail `pcb-pour` layer/polygon work. Because bounded inner-pour cross-stealing can still occur between active boards under `-j N`, `--serial` is the canonical mode for isolated per-phase timings.
*   **Single-crate intra-board `rayon` in `pcb-pour`:** Only `pcb-pour` adds `rayon` in Milestones 0–1, checking whether it is executing inside a multi-threaded caller pool before dispatching parallel work. Neither `pcb-router-shape` nor `pcb-router-grid` adds `rayon` in Milestones 0–1.
*   **Deterministic collection order:** Every parallel map in `pcb-pour` collects results in canonical order (board stackup layer order for fills; candidate polygon index order for `IndexedFilledPolygon` construction; first-seen `candidates` `zone_nets` order for dead-copper pruning).

### Milestone 0: Structured Phase Telemetry, Baseline Parity Gate, LPT Pool, and Determinism Verification

1.  **Structured Phase Telemetry ([`solution.rs`](../../crates/pcb-core/src/solution.rs), [`pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs), [`fanout.rs`](../../crates/pcb-pour/src/fanout.rs), [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs), [`engine.rs`](../../crates/pcb-router-shape/src/engine.rs), [`pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs)):**
    *   Add `PhaseTiming` and `phases: Vec<PhaseTiming>` (default empty) to `RouteStats` in `pcb-core` (`std`-only).
    *   Commit to one flat phase schema across all routers and wrappers:
        *   When `board.zones.is_empty()`, `PostPourRouter::route` delegates directly to `self.inner.route(board)`, and `PourPipeline::route_observed` delegates to `self.inner.route(board)` when `observer.is_none()` (including via `PourPipeline::route`) or `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)` when `observer.is_some()`, emitting the inner router's unprefixed phases (`shape.*` or `grid.*`). Both `ShapeRouter::route` and `GridRouter::route` delegate to `route_seeded`.
        *   On zoned boards, `PourPipeline::route` emits `pour.stage0_fanout`, `pour.stage1_route`, Pipeline Stage 1's inner router phases prefixed `inner.<phase>` (non-additive sub-spans breaking down `pour.stage1_route`), `pour.stage2_initial_fill`, `pour.stage3_stitch_and_recovery` (which absorbs any nested Tier 2/3 `route_seeded` calls), and `pour.stage3b_emi` (only when EMI stitching is enabled). It appends `fill_calls=<n> fanout_fill_calls=<m>` to the `pour-pipeline:` summary note, where `fill_calls` counts `i_overlay` fill passes (excluding `re_extract_only`) and `fanout_fill_calls` counts Stage 0 candidate fills.
        *   `PostPourRouter::route` emits the same phases except `pour.stage0_fanout`, and appends `fill_calls=<n>` to the `post-pour:` summary note.
        *   `ShapeRouter::route_seeded` emits `shape.init`, `shape.pathfinder`, `shape.post_opt`, and `shape.debug_overlay` (capturing total `elapsed_ms` after `shape.debug_overlay`).
        *   `GridRouter::route_seeded` emits `grid.init`, `grid.pathfinder`, `grid.emit`, and `grid.debug_overlay`, and records `pops`, `pushes`, `ripups`, and `ns_per_pop` (computed over `grid.pathfinder` time) in `RouteStats::notes`.
2.  **`metrics.json` Persistence & Standalone Baseline Comparator ([`main.rs`](../../crates/pcb-bench/src/main.rs), [`scripts/compare_bench_baseline.py`](../../scripts/compare_bench_baseline.py)):**
    *   Persist `phases` in `pcb-bench`'s `metrics.json` for both canonical scenarios and KiCad fixture results, keeping `pcb-bench` as a `Serialize`-only runner and static dashboard generator (`emit_debug_overlay = true`).
    *   Add a standalone Python comparison script ([`scripts/compare_bench_baseline.py`](../../scripts/compare_bench_baseline.py)) that compares candidate vs. locked baseline `metrics.json` files per `(fixture, engine)` pair, prints wall-clock and per-phase speedups, and exits non-zero on:
        *   Any `drc_violations > 0`, `drc_warnings > 0`, or `passed == false` on fixtures whose enclosing `kicad_fixtures[]` entry has `expect_pass == true` (`expect_pass == false` marks known hard/unroutable benchmark fixtures where DRC cleanliness is not yet expected).
        *   On **all** fixtures (regardless of `expect_pass`): `error is not None`, reduced `routed_nets`, non-empty `budget_violations` (enforcing `manifest.json` heap and time caps), via regression (`> baseline`, or `!=` under `--exact`), or wirelength regression (`> baseline + 0.001 mm`, or `abs(diff) > 1e-6` under `--exact` for exact equality of rounded JSON values).
3.  **Automated `1T == 4T` Determinism Test & Single-Board Profiling ([`crates/pcb-bench/tests/determinism.rs`](../../crates/pcb-bench/tests/determinism.rs), [`shape_profile.rs`](../../crates/pcb-router-shape/examples/shape_profile.rs)):**
    *   Add integration tests in [`crates/pcb-bench/tests/determinism.rs`](../../crates/pcb-bench/tests/determinism.rs) verifying exact `RoutingSolution` equality (`sol_1t_a == sol_1t_b == sol_4t`) via `pcb_harness::with_thread_pool` across both `PourPipeline<ShapeRouter>` and `PourPipeline<GridRouter>`. Because `RoutingSolution` holds only geometry (`tracks`, `vias`, `zones`) and excludes `RouteStats`, direct equality verifies exact determinism.
    *   Update `shape_profile.rs` to print `output.stats.phases`, a deterministic `RoutingSolution` digest, and accept `--threads <N>` via `pcb_harness::with_thread_pool`.

### Milestone 1: `pcb-pour` Whole-Sweep Eliminations, Lightweight `PourContext` + Value `PourState`, Unified Static Legality, and Caller-Pool Parallelism

1.  **Eliminate Unused Layer Pours in Pipeline Stage 0 ([`filler.rs`](../../crates/pcb-pour/src/filler.rs), [`fanout.rs`](../../crates/pcb-pour/src/fanout.rs)):**
    *   Add an internal layer-filtered fill entrypoint (`fill_candidate_zones_for_layers`) in `filler.rs` that retains upfront validation across all `board.zones` (`PourError` parity) and makes `fill_candidate_zones` delegate to it with `|_| true`.
    *   Update `run_plane_fanout` Pass 1 to fill only inner layers and Pass 2 to fill only inner `LayerRole::Power` layers.
2.  **Lightweight Immutable `PourContext` + Value-Typed `PourState` + Centralized `refill_for_changes` ([`filler.rs`](../../crates/pcb-pour/src/filler.rs), [`pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs), [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs), [`connectivity.rs`](../../crates/pcb-pour/src/connectivity.rs)):**
    *   **Lightweight Immutable `PourContext` (`Sync`):** Holds only compact board-invariant metadata and indices—`legal_substrate`, `via_substrate` (inward-inset board outline for stitching vias), `StaticLegalityIndex` (`pad_tree`, `ko_tree`, `NetClearanceLookup`, `max_board_clr`, `max_pad_extent`), and per-layer zone-net metadata—with **no** eager `static_legal_region` polygon pre-subtraction (avoiding the 2-sweep regression on single-fill boards). Because its footprint is small (tens of KiB), Stage 0 can also build `StaticLegalityIndex` and drop it before Stage 1, and Stage 2 builds `PourContext` once for both `PourPipeline` and `PostPourRouter`.
    *   **Value-Typed `PourState` (`candidates_by_layer` + `PourResult`):**
        *   Derive `Clone` on `CandidateZone` and pass `&[Vec<CandidateZone>]` directly to `extract_and_prune_dead_copper` (zero temporary flattening or cloning on `re_extract_only`).
        *   **Centralized `PourContext::refill_for_changes`:** Because `filler.rs` ignores same-net tracks and vias when carving copper clearances, *any* copper mutation on `(net M, layer L)` leaves `CandidateZone`s unchanged unless `L` carries a foreign `ZoneOutline` (`zone.net != M`). Centralizing this dirty-layer check inside `PourContext` automatically grants the zero-`i_overlay` `re_extract_only` fast path to stitching vias, Tier 1 dog-bone tracks/vias, Tier 2 fallback traces (`allow_ripup: false`, same-net only), Tier 3 internal stitch/Tier 1 steps, and same-net Stage 3b EMI across all six 2-layer GND-only fixtures. When foreign-zone layers are dirty, recompute only those layers (re-cascading priority order within each dirty layer) and clone untouched layers' candidates.
        *   **Tier 2/3 Recovery & Simultaneous Peak-Heap Accounting:** Keep `recover_tier1_dogbone` reading `&PourResult` (refilling in its callers), preserve Tier 2's (`after_missing < before_missing`) and Tier 3's (`total_missing < best_missing || (total_missing == best_missing && cand_wl + 1.0 < best_wirelength)`) exact acceptance predicates, drop Tier 3's redundant `best_tracks`/`best_vias`/`best_pour` copies by committing improved candidates directly into `*tracks`/`*vias`/`*state` (dropping rejected `cand_state` immediately), and report true simultaneous peak heap `max(stage1_router_peak, pour_live_bytes, max_tier2_3(pour_live_bytes + tier_router_peak))` in both `PourPipeline` and `PostPourRouter`. Share a single live-island `NetComponentAnalysis` locally between `missing_pad_connections` and `recover_tier1_dogbone` in `recovery.rs`.
3.  **Overlap-Scoped `stitch::legal_via_region`, Batch Union, & Unified Static Legality ([`crates/pcb-pour/src/legality.rs`](../../crates/pcb-pour/src/legality.rs), [`stitch.rs`](../../crates/pcb-pour/src/stitch.rs), [`geom.rs`](../../crates/pcb-pour/src/geom.rs), [`fanout.rs`](../../crates/pcb-pour/src/fanout.rs), [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs), [`emi.rs`](../../crates/pcb-pour/src/emi.rs)):**
    *   In `stitch_net_pours`, compute Phase A island overlaps and Phase B `live_opposite` (using a new `geom.rs::union_all_shapes` batch-union helper) *first*; skip `legal_via_region` entirely when empty, and otherwise compute `legal_via_region_for_area` strictly within the candidate overlap bounding boxes by querying `StaticLegalityIndex` and culling tracks/vias against the expanded overlap bbox (`circumscribed_radius(feature_half_r + req, CIRCLE_SIDES) + 1`).
    *   Add exact AABB pre-filtering to `geom.rs::difference_shapes` (matching `intersect_shapes` and `difference_with_contours`).
    *   Consolidate the four duplicated legality implementations (`fanout.rs`, `stitch.rs`, `recovery.rs`, and `emi.rs`) into [`crates/pcb-pour/src/legality.rs`](../../crates/pcb-pour/src/legality.rs), using immutable `StaticLegalityIndex` (`pad_tree`/`ko_tree` with conservative query-margin expansion `self_r + max_board_clr + extra_clearance_nm + LEGAL_SAFETY_EPS_NM` + `NetClearanceLookup`) and plain `&[Track]`/`&[Via]` slices (no `DynamicCopperBins`).
4.  **Caller-Pool Layer & Polygon-Indexing Parallelism ([`filler.rs`](../../crates/pcb-pour/src/filler.rs), [`connectivity.rs`](../../crates/pcb-pour/src/connectivity.rs)):**
    *   Parallelize `fill_layer_zones` across dirty/included `board.layers` under the caller-pool guard, collecting in stackup order.
    *   Parallelize `IndexedFilledPolygon::new` across candidate polygons inside `extract_and_prune_dead_copper` (accelerating even the six 1-poured-net GND fixtures) and parallelize per-net dead-copper pruning across `zone_nets`, collecting in deterministic first-seen `candidates` `zone_nets` order.

## Alternatives Considered

### Alternative A: Including `pcb-core`, `pcb-router-shape`, and `pcb-router-grid` Hot-Loop Rewrites Upfront

*   **Pros:** Targets `ShapeRouter` (`envelope_follower`, `combined_unit`) and `GridRouter` (`178.3 s` on `combined_unit`) in the same design document.
*   **Cons:** Commits to cross-crate rewrites across `pcb-core`, `pcb-router-shape`, and `pcb-router-grid`—including changing spatial-index traits, adding `rayon` to router crates, and expanding `pcb-core`'s public API—before Milestone 0 telemetry quantifies which sub-phases dominate. Several unprofiled optimizations also carry parity risks (such as floating-point rounding drift in rewritten box-distance math and per-net obstacle-mask mismatches in pre-rasterized plane trunks), and `Grid+Pour` remains an order of magnitude slower than unoptimized `Shape+Pour` (`6.9 s` on `combined_unit`).
*   **Reason for Rejection:** Rejected to keep Milestones 0–1 focused on measured bottlenecks (49%–78% `pcb-pour` stage time) and gate any `pcb-core`, `pcb-router-shape`, or `pcb-router-grid` optimizations behind Milestone 0 telemetry.

### Alternative B: Using `rayon`'s Global Thread Pool or Explicit `parallel: bool` Config Flags

*   **Pros:** Using `rayon`'s global pool would give standalone single-board callers automatic parallelism; per-router `parallel: bool` flags would allow toggling without thread-pool checks.
*   **Cons:** Relying on `rayon`'s global pool causes direct `router.route(board)` calls (tests, future bindings) to spawn unexpected background threads; separate `parallel: bool` config flags split concurrency control across two mechanisms (`--jobs` and per-engine configs) where a missed flag silently breaks `--serial`.
*   **Reason for Rejection:** Rejected because caller-pool-only execution inside `pcb-pour` paired with `pcb_harness::with_thread_pool` guarantees `--serial` (`-j 1`) stays single-threaded, never touches `rayon`'s global pool, and shares `pcb-bench -j N`'s scoped pool with zero nested pools.

### Alternative C: Diagnostic `notes`-Only Timing or Embedding `--compare-baseline` Inside `pcb-bench`

*   **Pros:** `notes`-only timing avoids adding `phases` to `RouteStats`; embedding `--compare-baseline` in `pcb-bench` keeps all benchmarking commands in one Rust binary.
*   **Cons:** Free-form `notes` parsing is brittle for phase-attribution tables; meanwhile, `crates/pcb-bench/src/main.rs` is a `Serialize`-only static GitHub Pages dashboard generator whose `--strict` flag already checks DRC cleanliness and `manifest.json` heap caps—embedding `Deserialize` diff logic duplicates `--strict` and couples regression comparison to borrowed presentation structs.
*   **Reason for Rejection:** Rejected in favor of structured `RouteStats::phases` (persisted in `metrics.json`) plus a small standalone comparison script ([`scripts/compare_bench_baseline.py`](../../scripts/compare_bench_baseline.py)).

### Alternative D: Mutable `PourSession`, Eager Static Pre-Subtraction, or `DynamicCopperBins`

*   **Pros:** A mutable `PourSession` with eager `(A \ S) \ D` pre-subtraction and a custom 2D `DynamicCopperBins` grid could theoretically reduce repeated static obstacle synthesis and linear track/via legality scans on boards with many refills.
*   **Cons:** `geom.rs::difference_with_contours` feeds all ~32,000 static pad-hole vertices of a full-board GND shape back into `i_overlay`, so eager `(A \ S) \ D` turns single-fill boards into 2 full `i_overlay` sweeps instead of 1 while increasing live Tier 2/3 heap. Meanwhile, `DynamicCopperBins` adds mutable state that must be isolated or rebuilt across Tier 3 speculative iterations without any profiling showing linear `&[Track]`/`&[Via]` legality scans are a hotspot.
*   **Reason for Rejection:** Rejected in favor of lightweight immutable `PourContext` + value-typed `PourState` + overlap-scoped `legal_via_region` + pure `StaticLegalityIndex`, deferring static polygon pre-subtraction and dynamic copper bins behind Milestone 0 telemetry.

### Alternative E: Batch-Parallel PathFinder Net Routing via `rayon`

*   **Pros:** Could parallelize Pipeline Stage 1 A* searches across spatially disjoint nets on multi-core machines.
*   **Cons:** PathFinder negotiated congestion is order-dependent; routing batches against a stale dynamic spatial index alters congestion feedback and risks iteration, via, or wirelength drift, while per-worker A* scratch buffers (~5–6 MiB each on `combined_unit`) threaten the `64 MiB` (`drum_sequencer`) and `96 MiB` (`combined_unit`) `ShapeRouter` heap caps.
*   **Reason for Rejection:** Deferred until after Milestones 0–1 and single-threaded router hot paths are profiled.

### Alternative F: Reducing `CIRCLE_SIDES = 32` or Adding a 32-Entry Trig LUT in `pcb-pour/src/geom.rs`

*   **Pros:** Halving `CIRCLE_SIDES` reduces `i_overlay` obstacle vertex count; a trig LUT avoids `sin`/`cos` calls during halo construction.
*   **Cons:** Halving `CIRCLE_SIDES` increases circumscribed radial over-approximation from `0.48%` to `1.96%` (~4 µm on 200 µm clearance), risking pinched pour necks, extra dead-copper islands, and broken `CIRCLE_SIDES == 32` tests. A hand-maintained trig LUT risks 1 nm integer rounding drift in `i_overlay` vertex coordinates for an unmeasured fraction of runtime.
*   **Reason for Rejection:** Deferred unless post-Milestone-1 profiles prove `i_overlay` vertex count or halo trig remains a primary bottleneck with verified zero DRC/island drift.

## Risks & Mitigations

*   **Overlap-Scoped `legal_via_region` Culling Parity:** Skipping obstacles outside candidate stitching overlap bounding boxes could drop a touching halo and alter `max_margin_interior_point` picks if the expansion margin omits feature radii or polygon rounding margins.
    *   *Mitigation:* Expand obstacle query bboxes conservatively using `circumscribed_radius(feature_half_r + req, CIRCLE_SIDES) + 1` (accounting for `ROUNDING_MARGIN_NM = 16`); gate Milestone 1 with unit tests verifying exact `legal_via_region` equivalence inside candidate overlaps against the legacy unculled implementation.
*   **Same-Net Copper `re_extract_only` Soundness (Vias and Tracks):** Skipping `i_overlay` fills when newly added or modified same-net copper (stitching vias, Tier 1 dog-bone tracks/vias, Tier 2 traces, or EMI vias) spans no layer with a foreign `ZoneOutline` assumes same-net tracks and vias never carve clearance cutouts from any zone.
    *   *Mitigation:* Rely on `filler.rs`'s existing invariant that same-net tracks and vias are skipped during obstacle subtraction, and trigger `re_extract_only` strictly when *every* mutated `(net, layer)` pair has zero foreign `ZoneOutline`s in `board.zones` (not just currently live copper); verify equivalence against full `fill_zones` in tests.
*   **Tier 2/3 Simultaneous Peak Heap & Nested-Pool RSS Under `-j N`:** During Tier 2/3 recovery (`drum_sequencer`, `<= 64 MiB` cap), `inner.route_seeded()` runs while `PourContext` and `PourState` remain live on the stack; under `-j N`, up to `N` boards run concurrently and parallel layer fills multiply transient `i_overlay` working memory by up to `min(N, layers)`.
    *   *Mitigation:* Keep `PourContext` lightweight (no static `IntShapes` cache), drop Tier 3's redundant `best_pour` copy by mutating committed state in place on improvement, report true simultaneous peak heap `max(stage1_router_peak, pour_live_bytes, max_tier2_3(pour_live_bytes + tier_router_peak))`, use the `AtomicUsize` pull cursor in `map_suite_lpt` so concurrent boards never exceed `N`, and verify peak RSS under `-j 4`.
*   **Parallel Determinism Drift (`1T` vs. `NT`):** Parallel iteration over layers, polygons, or nets could reorder output vectors (`zones`, `dead_copper`) or expose subtle ordering bugs.
    *   *Mitigation:* Collect all parallel maps in deterministic canonical order (stackup layer order, candidate polygon order, first-seen `candidates` `zone_nets` order) and enforce the automated `1T == 4T` `RoutingSolution` test from Milestone 0 onward.

## Non-Functional Requirements

*   **Performance & Measurement Discipline:** All `pcb-bench` baseline and candidate captures run in `--release` mode with `emit_debug_overlay = true` under `--serial` (canonical single-thread phase attribution) and `-j 4` (parallel suite scaling). Milestone 1 targets `>= 2×` speedup on aggregate `pcb-pour` stage time (`pour.stage0_fanout + pour.stage2_initial_fill + pour.stage3_stitch_and_recovery + pour.stage3b_emi`) across the 8 multi-zone KiCad fixtures under `-j 4`, with measurable `--serial` reductions from eliminated full-board sweeps.
*   **Memory Ceilings:** Every stage must remain within per-engine [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json) heap caps (`shape-pathfinder <= 96 MiB` on `combined_unit`, `<= 64 MiB` on `drum_sequencer`; `grid-pathfinder <= 512 MiB` on `combined_unit`). `PourContext` and `PourState` memory must be bounded, dropped on return from `route()`, and accounted for in `RouteStats::estimated_heap_bytes` including simultaneous Tier 2/3 residency.
*   **Determinism, Dependencies, & Safety:** Workspace `unsafe_code = "forbid"` and zero external runtime dependencies in `pcb-core` remain enforced. `RoutingSolution` must be bit-for-bit identical across repeated runs and across `1T` vs. `NT` (`N = 4` automated check). `Router` and `SeededRouter` remain stateless `Send + Sync`. `pcb-bench --serial` (and default `-j 1`) remains single-threaded, and `pcb-bench -j N` avoids thread-pool oversubscription.
*   **Rollout & Rollback:** Milestone 0 lands first as the measurement, regression-gate, LPT pool, and determinism foundation; Milestone 1 lands as a self-contained `pcb-pour` PR that can be reverted independently without affecting Milestone 0 telemetry or gates.

## Future Improvements

The following areas are deferred pending Milestone 0 phase timings and separate follow-up designs:

*   **`pcb-core` Geometry Kernels:** Squared-threshold clearance predicates (removing scalar `sqrt` from boolean clearance checks), scalar-only segment-to-box distance fast paths, and hole spatial indexing for polygons with many holes.
*   **`pcb-router-shape` Hot Paths & `envelope_follower` Audit:** Pour-crossing and antipad penalty fast paths, search-budget early exits, scratch-buffer reuse, post-optimization collinear merging if post-opt time is material, and diagnosing `envelope_follower`'s 36-iteration convergence loop once `shape.*` phase timings exist.
*   **`pcb-router-grid` Exact-Parity Caching:** Geometric plane-trunk interior cell caching, width-keyed static-flag caching, and cached pad base cells only if grid phase telemetry justifies them.
*   **`pcb-pour` Refill Micro-Optimizations:** Hole-partitioned static subtraction or dynamic copper spatial bins only if post-Milestone-1 profiles show repeated dynamic legality scans or static-hole sweeps remain dominant.

--------------------------------------------------------------------------------

## Detailed Implementation Plan

Work lands across two independently verifiable milestones: **Milestone 0** (telemetry, pull-based LPT pool helper, baseline comparator, and determinism tests) followed by **Milestone 1** (`pcb-pour` whole-sweep reductions, lightweight `PourContext` + value `PourState`, unified static legality, and caller-pool parallelism).

### Target Files to Create/Modify

#### Milestone 0 — Structured Phase Telemetry, Pull-Based LPT Pool Helper, Baseline Comparator, and Determinism Tests

##### 1. [`crates/pcb-core/src/solution.rs`](../../crates/pcb-core/src/solution.rs), [`crates/pcb-core/src/lib.rs`](../../crates/pcb-core/src/lib.rs), & [`crates/pcb-core/src/README.md`](../../crates/pcb-core/src/README.md) (Modify)
*   **Type / Scope:** Core telemetry types (`std`-only, `#![warn(missing_docs)]` compliant).
*   **Proposed Changes:**
    *   In `solution.rs`, add documented `#[derive(Clone, Debug, PartialEq)] pub struct PhaseTiming { pub name: String, pub elapsed_ms: f64 }` and documented `pub phases: Vec<PhaseTiming>` (default empty via `Default`) to `RouteStats`.
    *   In `lib.rs`, re-export `PhaseTiming` alongside `RouteStats`.
    *   In `crates/pcb-core/src/README.md`, document `PhaseTiming` and `RouteStats::phases`.
*   **Rationale:** Provides machine-readable per-phase wall-clock attribution across all engines and pour wrappers with zero runtime dependencies in `pcb-core`.

##### 2. [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs), [`crates/pcb-pour/src/fanout.rs`](../../crates/pcb-pour/src/fanout.rs), & [`crates/pcb-pour/src/recovery.rs`](../../crates/pcb-pour/src/recovery.rs) (Modify)
*   **Type / Scope:** Pour pipeline timing instrumentation and `i_overlay` fill-call accounting.
*   **Proposed Changes:**
    *   In `fanout.rs`, add `pub(crate) fill_calls: u32` (default `0`) to `PlaneFanoutOutput` and increment it on each `fill_candidate_zones` call.
    *   In `recovery.rs`, add `pub(crate) fill_calls: u32` to `RecoveryStats` and increment it on every `fill_zones` call inside `recover_tier2_pour_aware` and `recover_tier3_bounded_ripup`.
    *   In `pipeline.rs`, when `board.zones.is_empty()`, `PostPourRouter::route` delegates to `self.inner.route(board)` and `PourPipeline::route_observed` delegates to `self.inner.route(board)` when `observer.is_none()` (and `self.inner.route_seeded_observed(board, &RouteSeed::default(), observer)` when `observer.is_some()`), emitting unprefixed inner phases. On zoned boards, instrument `PourPipeline::route_observed` with [`pcb_core::time::ElapsedTimer::start()`](../../crates/pcb-core/src/time.rs) spans (migrated from `Instant::now()` across `pipeline.rs`, [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs), and [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs) alongside `duration_to_ms` in [`crates/pcb-core/src/time.rs`](../../crates/pcb-core/src/time.rs)) emitting flat `phases` in order: `pour.stage0_fanout`, `pour.stage1_route`, each Stage 1 `inner_out.stats.phases` entry prefixed `inner.<name>` (non-additive breakdown of `pour.stage1_route`), `pour.stage2_initial_fill`, `pour.stage3_stitch_and_recovery` (absorbing nested Tier 2/3 `route_seeded` time), and `pour.stage3b_emi` (emitted only when `self.config.emi.is_enabled()`). Append `fill_calls=<n> fanout_fill_calls=<m>` to the `pour-pipeline:` summary note (where `fill_calls` counts `i_overlay` fills only).
    *   Instrument `PostPourRouter::route` identically without `pour.stage0_fanout`, appending `fill_calls=<n>` to the `post-pour:` summary note.
    *   Populate `phases` in all exhaustive `RouteStats { ... }` literals in `pipeline.rs` (including the test `MockRouter`).
*   **Rationale:** Separates fanout, signal routing, initial fill, and stitching/recovery latency and fill counts so Milestone 1 changes are attributed to exact pipeline stages.

##### 3. [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs) & [`crates/pcb-router-shape/examples/shape_profile.rs`](../../crates/pcb-router-shape/examples/shape_profile.rs) (Modify)
*   **Type / Scope:** `ShapeRouter` phase instrumentation and single-board profiling CLI.
*   **Proposed Changes:**
    *   In `engine.rs`, add `pathfinder_ms: f64` and `post_opt_ms: f64` to `PathFinderOutcome` (setting `post_opt_ms = 0.0` on early returns and timing `run_post_optimization` + `canonicalize_solution_with_verbatim` under `post_opt_ms`). In `ShapeRouter::route_seeded` (to which `ShapeRouter::route` delegates), capture `shape.init`, `shape.pathfinder`, `shape.post_opt`, and `shape.debug_overlay` (`0.0` when `emit_debug_overlay == false`), and capture total `elapsed_ms` after `build_debug_overlay` so `elapsed_ms >= sum(phases)`.
    *   In `examples/shape_profile.rs`, print `output.stats.phases`, print a deterministic `RoutingSolution` digest (hashing tracks, vias, and zones so `1T` vs. `4T` runs can be visually compared), accept `--threads <N>` (default `1`, serial; `0` maps to `NonZeroUsize::new(0) == None` auto-parallelism matching `pcb-bench -j 0`), execute `route()` via `pcb_harness::with_thread_pool` (using existing `pcb-harness` dev-dependency with zero `Cargo.toml` edits), and document in stdout that `shape_profile` runs with `ShapeConfig::emit_debug_overlay = false` (unlike `pcb-bench`).
*   **Rationale:** Isolates `ShapeRouter` phase costs (including `envelope_follower`) and enables controlled `1T` vs. `NT` single-board profiling through the shared pool contract.

##### 4. [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/grid.rs`](../../crates/pcb-router-grid/src/grid.rs), & [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs) (Modify)
*   **Type / Scope:** `GridRouter` phase instrumentation and search counters.
*   **Proposed Changes:**
    *   Add `u64` search counters (`pops`, `pushes`, `ripups`) to `GridEngine` in `grid.rs`; in `astar.rs`, increment `pops` after skipping stale heap entries, `pushes` on every `self.heap.push`, and `ripups` when taking an existing route (`routes[ni].take()`).
    *   Return a structured `pub(crate) struct GridRunOutcome { solution, iterations, debug, pathfinder_ms, emit_ms, debug_overlay_ms, pops, pushes, ripups }` from `GridEngine::run()` (separating `build_debug_overlay` timing from `emit`), and update the three existing `eng.run()` test destructuring sites in `astar.rs`.
    *   In `lib.rs` (`GridRouter::route_seeded`, to which `GridRouter::route` delegates), emit `grid.init`, `grid.pathfinder`, `grid.emit`, and `grid.debug_overlay` in `RouteStats::phases`, and append a note formatted `pops={pops} pushes={pushes} ripups={ripups} ns_per_pop={ns_per_pop:.1}` (with `ns_per_pop = if pops == 0 { 0.0 } else { (pathfinder_ms * 1e6) / pops as f64 }`).
*   **Rationale:** Exposes `GridRouter` phase timings and search counters matching `ShapeRouter` telemetry before evaluating any grid-router optimization candidates.

##### 5. [`crates/pcb-harness/src/lib.rs`](../../crates/pcb-harness/src/lib.rs), [`crates/pcb-harness/src/fixtures.rs`](../../crates/pcb-harness/src/fixtures.rs), & [`crates/pcb-harness/src/README.md`](../../crates/pcb-harness/src/README.md) (Modify)
*   **Type / Scope:** Shared scoped thread-pool helper, pull-based LPT suite scheduling, and `RouteStats` literal updates.
*   **Proposed Changes:**
    *   In `crates/pcb-harness/src/lib.rs`, add `pub fn with_thread_pool<R: Send>(jobs: Option<NonZeroUsize>, f: impl FnOnce() -> R + Send) -> R`: runs `f()` directly on the caller thread when `jobs.map(NonZeroUsize::get) == Some(1)` or if `ThreadPoolBuilder::build()` returns `Err(_)`; otherwise installs `f` into the scoped pool (`num_threads = jobs.map_or(0, NonZeroUsize::get)`).
    *   In `map_suite`, check `jobs.map(NonZeroUsize::get) == Some(1)` before calling `with_thread_pool` and check `rayon::current_thread_index().is_some()` inside the closure so sequential fallback never invokes `par_iter()` on Rayon's global pool.
    *   Add `pub(crate) fn map_suite_lpt<T, U, W, F>(items: &[T], jobs: Option<NonZeroUsize>, weight: W, f: F) -> Vec<U>` where `T: Sync, U: Send, W: Fn(&T) -> usize, F: Fn(&T) -> U + Sync + Send`: when `jobs.map(NonZeroUsize::get) == Some(1)` (or `items.len() <= 1`), run `items.iter().map(f).collect()` on the caller thread; otherwise sort indices by descending `weight(&item)` (tie-broken by original index) and inside `with_thread_pool` (falling back to sequential `.iter()` if `rayon::current_thread_index().is_none()`), spawn `min(rayon::current_num_threads(), items.len())` worker tasks in `rayon::scope` pulling from an `AtomicUsize` cursor (`Ordering::Relaxed`) into per-worker `Vec<(usize, U)>`, then scatter outputs into canonical input index order.
    *   In `crates/pcb-harness/src/fixtures.rs` (`run_kicad_suite`), dispatch fixtures via `map_suite_lpt` weighted by `f.board.pads.len() * f.board.layers.len() * (1 + f.board.zones.len())`.
    *   Populate `phases: Vec::new()` in all exhaustive `RouteStats { ... }` literals in `crates/pcb-harness/src/lib.rs`.
    *   Document `with_thread_pool` and pull-based LPT ordering in `crates/pcb-harness/src/README.md`.
*   **Rationale:** Reduces tail-straggler latency in parallel suite runs, prevents outer-board stealing during inner `pcb-pour` joins, and provides one shared scoped pool entrypoint without adding `rayon` to `pcb-router-shape` or `pcb-bench`.

##### 6. [`crates/pcb-bench/src/main.rs`](../../crates/pcb-bench/src/main.rs), [`crates/pcb-bench/src/README.md`](../../crates/pcb-bench/src/README.md), [`crates/pcb-bench/tests/determinism.rs`](../../crates/pcb-bench/tests/determinism.rs) (Create), & [`scripts/compare_bench_baseline.py`](../../scripts/compare_bench_baseline.py) (Create)
*   **Type / Scope:** `metrics.json` phase serialization, standalone baseline regression gate, and automated `1T == 4T` determinism test.
*   **Proposed Changes:**
    *   In `crates/pcb-bench/src/main.rs`, add `#[derive(Serialize)] struct MetricsPhaseTiming<'a> { name: &'a str, elapsed_ms: f64 }` (rounded to 3 decimals via `round_decimals`), add `phases: Vec<MetricsPhaseTiming<'a>>` to both `MetricsScenarioOutcome` and `MetricsKicadResult`, and update the test `RouteStats` literal (`phases: Vec::new()`). Keep `pcb-bench` `Serialize`-only (`emit_debug_overlay = true`).
    *   Create `scripts/compare_bench_baseline.py` (Python 3 stdlib only) accepting `<baseline_metrics.json> <candidate_metrics.json> [--exact]`:
        *   Matches each candidate `(fixture_id, engine)` against baseline (reading `expect_pass` from the enclosing `kicad_fixtures[]` entry; ignoring extra baseline entries when candidate was filtered by `--fixture`/`--engine`; failing if a candidate pair is missing from baseline).
        *   For `expect_pass == true` fixtures, exits non-zero if `not cand["passed"]`, `drc_violations > 0`, or `drc_warnings > 0`.
        *   For **all** fixtures, exits non-zero if `cand["error"] is not None`, `routed_nets < base.routed_nets`, non-empty `budget_violations`, `vias > base.vias` (or `!=` under `--exact`), or `wirelength_mm > base.wirelength_mm + 0.001` (or `abs(diff) > 1e-6` under `--exact`).
        *   Prints a per-`(fixture, engine)` summary table showing baseline vs. candidate total `elapsed_ms`, aggregate and per-fixture `pcb-pour` stage speedup, and per-phase `elapsed_ms` deltas.
    *   Create `crates/pcb-bench/tests/determinism.rs` using `pcb_harness::with_thread_pool`:
        *   Default `cargo test` tests verify `sol_1t_a == sol_1t_b == sol_4t` on canonical scenarios `single_layer_pour_thermals` and `four_layer_split_power_plane` for both `PourPipeline<ShapeRouter>` and `PourPipeline<GridRouter>` (comparing `RouteOutput::solution` directly).
        *   `#[ignore]` tests verify `sol_1t == sol_4t` on KiCad fixtures `kick_drum`, `drum_sequencer`, and `combined_unit` under `PourPipeline<ShapeRouter>`.
    *   Update `crates/pcb-bench/src/README.md` to document `phases` in `metrics.json` and the `compare_bench_baseline.py` workflow.
*   **Rationale:** Locks automated DRC, non-regression, heap-cap, and `1T == 4T` determinism gates before Milestone 1 edits begin, without adding `serde::Deserialize` or baseline-diff logic to `pcb-bench`.

---

#### Milestone 1 — `pcb-pour` Whole-Sweep Eliminations, Lightweight `PourContext` + Value `PourState`, Unified Static Legality, and Caller-Pool Parallelism

##### 7. [`crates/pcb-pour/Cargo.toml`](../../crates/pcb-pour/Cargo.toml) & [`crates/pcb-pour/src/lib.rs`](../../crates/pcb-pour/src/lib.rs) (Modify)
*   **Type / Scope:** Single-crate `rayon` dependency and internal caller-pool guard.
*   **Proposed Changes:**
    *   In `crates/pcb-pour/Cargo.toml`, add `rayon = { workspace = true, optional = true }` to `[dependencies]` under `[features] default = ["parallel"]; parallel = ["dep:rayon"]` (matching existing inline-table style and enabling serial `--no-default-features` WASM builds).
    *   In `crates/pcb-pour/src/lib.rs`, declare `mod legality;`, gate `pub(crate) fn use_caller_rayon_pool() -> bool { rayon::current_thread_index().is_some() && rayon::current_num_threads() > 1 }` and `pub(crate) fn should_parallelize(work_items: usize) -> bool` under `#[cfg(feature = "parallel")]`, and wrap serial/parallel dispatch in `pub(crate) fn par_map`, `par_filter_map`, and `par_try_map`.
*   **Rationale:** Enables deterministic caller-pool parallelism inside `pcb-pour` without touching `rayon`'s global pool under `--serial` (`-j 1`).

##### 8. [`crates/pcb-pour/src/legality.rs`](../../crates/pcb-pour/src/legality.rs) (Create) & [`crates/pcb-pour/src/emi.rs`](../../crates/pcb-pour/src/emi.rs) (Modify)
*   **Type / Scope:** Unified immutable static legality index shared by `fanout.rs`, `stitch.rs`, `recovery.rs`, and `emi.rs`.
*   **Proposed Changes:**
    *   Promote `NetClearanceLookup` to `pub(crate)` (in `legality.rs` or `filler.rs`).
    *   Implement `pub(crate) struct StaticLegalityIndex` (`Sync`, immutable) owning `pad_tree: AabbTree`, `ko_tree: AabbTree`, `net_clearances: NetClearanceLookup`, `max_board_clr: i64`, and `max_pad_extent: i64`, with `StaticLegalityIndex::new(board: &Board) -> Self`, `pad_tree(&self) -> &AabbTree` (for `fanout.rs` `share_targets`), `ko_tree(&self) -> &AabbTree`, `net_clearances(&self) -> &NetClearanceLookup`, `max_pad_extent(&self) -> i64` (used by `stitch::legal_via_region_for_area`), and `heap_bytes(&self) -> usize`.
    *   Provide unified `is_via_legal(&self, board, net_id, pos, tracks, vias, extra_clearance_nm: i64) -> bool` (using `edge_clearance.max(extra_clearance_nm)` and conservative `pad_tree`/`ko_tree` query expansion `copper_r + self.max_board_clr + extra_clearance_nm.max(0) + LEGAL_SAFETY_EPS_NM` while scanning plain `&[Track]`/`&[Via]` slices) and `is_track_legal(&self, board, net_id, layer, start, end, width, tracks, vias) -> bool`.
    *   In `emi.rs`, update `run_emi_stitching` to accept `&StaticLegalityIndex` and delegate `is_emi_via_legal` to `legality.is_via_legal(..., config.extra_clearance_nm)`.
*   **Rationale:** Eliminates linear pad/keepout scans and consolidates all four copies of DRC legality checks with zero mutable rollback state.

##### 9. [`crates/pcb-pour/src/geom.rs`](../../crates/pcb-pour/src/geom.rs) (Modify)
*   **Type / Scope:** Exact polygon boolean AABB culling and multi-shape batch union.
*   **Proposed Changes:**
    *   Add exact AABB pre-filtering to `difference_shapes` (partitioning subject shapes whose bbox intersects any clip shape's bbox from disjoint shapes passed through untouched, matching `intersect_shapes` and `difference_with_contours`).
    *   Add `pub(crate) fn union_all_shapes(shapes: &[IntShapes<i64>]) -> IntShapes<i64>` feeding all outer and hole contours as `ShapeType::Subject` into one `OverlayRule::Subject` / `FillRule::NonZero` sweep.
    *   Keep `CIRCLE_SIDES = 32` and `f64::cos`/`sin` unchanged.
*   **Rationale:** Skips empty `i_overlay` boolean sweeps and enables single-sweep Phase B `live_opposite` unioning with zero rounding drift.

##### 10. [`crates/pcb-pour/src/filler.rs`](../../crates/pcb-pour/src/filler.rs) & [`crates/pcb-pour/src/fanout.rs`](../../crates/pcb-pour/src/fanout.rs) (Modify)
*   **Type / Scope:** Layer-filtered Stage 0 fanout fills, lightweight immutable `PourContext`, value-typed `PourState`, and parallel layer fills.
*   **Proposed Changes:**
    *   In `filler.rs`, add `pub(crate) fn fill_candidate_zones_for_layers(board: &Board, tracks: &[Track], vias: &[Via], include_layer: impl Fn(&pcb_core::Layer) -> bool + Sync) -> Result<Vec<CandidateZone>, PourError>` that validates all `board.zones` upfront (`PourError` parity) and fills only matching layers, executing layers via `par_try_map` (parallel when `feature = "parallel"` and `should_parallelize` is true) and collecting results in stackup order. Delegate `fill_candidate_zones` to `fill_candidate_zones_for_layers(..., |_| true)` so public `fill_zones` gains layer/polygon parallelism while serving as the uncached equivalence oracle.
    *   Define `pub(crate) struct PourContext` (`Sync`, immutable) holding `legal_substrate: IntShapes<i64>`, `via_substrate: IntShapes<i64>`, `legality: StaticLegalityIndex`, and `layer_zone_nets: Vec<FxHashSet<NetId>>` (indexed by stackup layer position), with:
        *   `PourContext::new(board: &Board) -> Result<Self, PourError>` (upfront zone validation + substrate insets + `StaticLegalityIndex`).
        *   `PourContext::fill_initial(&self, board, tracks, vias) -> Result<PourState, PourError>` (validates dynamic track/via coordinates, fills all zoned layers via `par_try_map`, and runs `extract_and_prune_dead_copper`).
        *   `PourContext::refill_for_changes(&self, board, prev: &PourState, dirty_layers: &[bool], tracks: &[Track], vias: &[Via]) -> Result<(PourState, bool), PourError>`: if `dirty_layers` has zero `true` entries, runs `extract_and_prune_dead_copper` directly on `&prev.candidates_by_layer` and returns `(next_state, false)` (did not run `i_overlay`); otherwise validates dynamic coordinates, recomputes only dirty layers via `par_try_map` (cascading priority order within each dirty layer), clones untouched layers' `Vec<CandidateZone>`, runs `extract_and_prune_dead_copper`, and returns `(next_state, true)`.
        *   `PourContext::dirty_layers_for_nets(&self, board, changed_net_layers: &[(NetId, LayerId)]) -> Vec<bool>` returning `true` for stackup index `li` iff `layer_zone_nets[li]` contains any `zone_net != changed_net`.
        *   `PourContext::dirty_layers_for_copper(&self, board, changed_tracks: &[Track], changed_vias: &[Via]) -> Vec<bool>` (convenience helper used by `pipeline.rs` and `recovery.rs` for stitch/Tier 1/EMI refills).
        *   `PourContext::heap_bytes(&self) -> usize` and `PourContext::live_heap_bytes(&self, state: &PourState) -> u64`.
    *   Define `pub(crate) struct PourState { pub(crate) candidates_by_layer: Vec<Vec<CandidateZone>>, pub(crate) result: PourResult }` with `heap_bytes(&self) -> usize`.
    *   In `fanout.rs`, update Pass 1 to call `fill_candidate_zones_for_layers(..., |l| is_inner(l.id))` and Pass 2 to call `fill_candidate_zones_for_layers(..., |l| is_inner(l.id) && l.role == LayerRole::Power)` (reusing the existing `is_inner` closure). Replace `is_via_legal_local` and `is_track_legal_local` with a stage-local `StaticLegalityIndex::new(board)` (using `legality.pad_tree()` for Priority 3 `share_targets`, dropped before Stage 1 begins).
*   **Rationale:** Skips unused outer-layer pours in Pass 1 and non-Power pours in Pass 2 of Pipeline Stage 0, centralizes same-net `re_extract_only` and dirty-layer refills without two-sweep static pre-subtraction overhead, and parallelizes independent copper layers deterministically.

##### 11. [`crates/pcb-pour/src/connectivity.rs`](../../crates/pcb-pour/src/connectivity.rs), [`crates/pcb-pour/src/stitch.rs`](../../crates/pcb-pour/src/stitch.rs), [`crates/pcb-pour/src/recovery.rs`](../../crates/pcb-pour/src/recovery.rs), [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs), & [`crates/pcb-pour/src/README.md`](../../crates/pcb-pour/src/README.md) (Modify)
*   **Type / Scope:** Borrowed dead-copper extraction with polygon/net parallelism, overlap-scoped `legal_via_region`, and `PourContext`/`PourState` integration across `PourPipeline`, `PostPourRouter`, `stitch.rs`, and `recovery.rs`.
*   **Proposed Changes:**
    *   In `connectivity.rs`, derive `Clone` on `CandidateZone` and change `extract_and_prune_dead_copper` to accept `candidates_by_layer: &[Vec<CandidateZone>]`. Use `par_map` / `par_filter_map` (parallel when `feature = "parallel"` and `should_parallelize` is true) to parallelize `IndexedFilledPolygon::new` across candidate polygons (preserving exact candidate/polygon order) and parallelize per-net dead-copper analysis across `zone_nets`, collecting results in deterministic first-seen `candidates` `zone_nets` order.
    *   In `stitch.rs`, compute Phase A island overlaps and Phase B `live_opposite` (via `geom::union_all_shapes`) *first*, skipping `legal_via_region` when empty and otherwise calling `legal_via_region_for_area(board, net_id, candidate_area, &ctx.via_substrate, &ctx.legality, tracks, vias)` which clips to `candidate_area ∩ via_substrate` and subtracts only obstacles intersecting the candidate bbox expanded by `circumscribed_radius(feature_half_r + req, CIRCLE_SIDES) + 1`. Delegate `is_via_legal` to `StaticLegalityIndex::is_via_legal(..., 0)` (updating `stitch.rs` unit tests).
    *   In `recovery.rs`:
        *   Keep `recover_tier1_dogbone` taking `&PourResult` and `&StaticLegalityIndex` (no `&PourContext`/`&mut PourState`, preserving existing empty-`board.zones` unit tests), and share one live-island `NetComponentAnalysis` locally between `missing_pad_connections` and `recover_tier1_dogbone`.
        *   Thread `&PourContext` and `&mut PourState` through `recover_tier2_pour_aware` and `recover_tier3_bounded_ripup`.
        *   In Tier 2 (`after_missing < before_missing`), compute `dirty_layers` for `net_id` across all layers carrying tracks/vias of `net_id` (triggering `re_extract_only` automatically when no foreign zone exists on those layers), evaluate into local `cand_state`, and commit `*state = cand_state` on improvement.
        *   In Tier 3 (`total_missing < best_missing || (total_missing == best_missing && cand_wl + 1.0 < best_wirelength)`), drop the redundant `best_tracks`/`best_vias`/`best_pour` copies by committing improved candidates directly into `*tracks`/`*vias`/`*state` (dropping rejected `cand_state` immediately). Compute `dirty_layers` from the union of layers touched by ripped-up and rerouted `(net, layer)` pairs (and use `ctx.refill_for_changes` for Tier 3's internal stitch and Tier 1 steps). Increment `rec_stats.fill_calls` only when `refill_for_changes` returns `did_fill == true`.
        *   Record simultaneous Tier 2/3 peak heap `pour_live_bytes + tier_router_peak` on `rec_stats.peak_heap_bytes`.
    *   In `pipeline.rs`:
        *   Update both `PourPipeline::route` and `PostPourRouter::route` to construct `PourContext` at Pipeline Stage 2 and maintain `PourState` across Stage 3 stitching, recovery, and Stage 3b EMI.
        *   Drive post-stitch, post-Tier-1 (over `tracks[tracks_before..]` / `vias[vias_before..]`), and post-EMI (over multi-net `vias[vias_before..]`) refills through `ctx.refill_for_changes`, incrementing `fill_calls` only when `did_fill == true`.
        *   Fold simultaneous pour residency (`ctx.heap_bytes() + state.heap_bytes()`) into `peak_heap_bytes` (`max(stage1_router_peak, pour_live_bytes, max_tier2_3(pour_live_bytes + tier_router_peak))`) in both `PourPipeline` and `PostPourRouter`, and update the `MockRouter` heap assertion in `stats_aggregation_and_debug_overlay_gating` to match.
    *   Update `crates/pcb-pour/src/README.md` to document `PourContext`, `PourState`, `legality.rs`, overlap-scoped `legal_via_region`, and caller-pool `rayon` execution.
*   **Rationale:** Eliminates redundant full-board `i_overlay` sweeps in stitching and recovery, accelerates 1-net GND boards via parallel polygon indexing, replaces committed state by value (avoiding in-place rollback), and includes simultaneous pour residency in `peak_heap_bytes`.

---

### Verification Plan

*   **Compilation & Dependency Hygiene:**
    *   `cargo build --workspace --release`
    *   `cargo tree -p pcb-core -e normal` (must report zero external runtime dependencies).
    *   Verify `rayon` is NOT added to `pcb-core`, `pcb-router-shape`, or `pcb-router-grid`.
*   **Static Analysis & Linting:**
    *   `cargo fmt --all -- --check`
    *   `cargo clippy --workspace --all-targets -- -D warnings` (preserving `unsafe_code = "forbid"` and `#![warn(missing_docs)]`).
*   **Unit, Equivalence, & Determinism Test Plan (`cargo test --workspace`):**
    *   *Milestone 0:*
        *   `RouteStats::phases` unit tests verifying exact flat phase names, no-zone short-circuit delegation, and ordering in `PourPipeline`, `PostPourRouter` (no `pour.stage0_fanout`), `ShapeRouter` (early returns + `elapsed_ms >= sum(phases)`), and `GridRouter` (including `pops == 0` formatting).
        *   `pcb-harness` unit tests for `with_thread_pool` and `map_suite_lpt` verifying `Some(1)` runs on the caller thread without touching Rayon's global pool and `Some(4)` preserves canonical output order despite reversed weights.
        *   `pcb-bench` unit test verifying `metrics.json` serializes `phases` for both canonical scenarios and KiCad fixture results.
        *   `scripts/compare_bench_baseline.py` CLI tests covering pass, wirelength regression (`> +0.001 mm`), via regression, DRC/passed failure on `expect_pass == true`, error/routed_nets/budget failure on `expect_pass == false`, subset filtering, missing baseline pair error, and `--exact` (`abs(diff) <= 1e-6`).
        *   `crates/pcb-bench/tests/determinism.rs`: `sol_1t_a == sol_1t_b == sol_4t` on `single_layer_pour_thermals` and `four_layer_split_power_plane` (default `cargo test`) and `kick_drum`, `drum_sequencer`, and `combined_unit` (`cargo test -p pcb-bench --release --test determinism -- --ignored`).
    *   *Milestone 1:*
        *   `PourContext::refill_for_changes` equivalence tests verifying `fill_initial`, dirty-layer refill, and `re_extract_only` match uncached `fill_zones` (`PourResult.zones` and `PourResult.dead_copper` identical) on single-layer zones, multi-priority same-layer cascading zones, 2-layer GND-only boards (same-net vias and Tier 1 tracks), and 4-layer mixed-zone split planes.
        *   Overlap-scoped `stitch::legal_via_region_for_area` equivalence test verifying exact agreement inside candidate overlaps against the unculled implementation.
        *   Tier 2/3 speculative rejection test verifying a rejected candidate leaves committed `PourState` unchanged and preserves Tier 3's `total_missing` + wirelength tie-breaking behavior.
        *   `legality.rs` parity tests verifying `StaticLegalityIndex` (`is_via_legal` with `extra_clearance_nm == 0` and `> 0`, plus `is_track_legal`) matches legacy linear legality checks across edge-clearance boundaries.
        *   `PourError` parity test verifying `fill_candidate_zones_for_layers` still rejects invalid zones on excluded layers.
*   **Mutation Testing:**
    *   `git diff main...HEAD > git.diff && cargo mutants --in-diff git.diff` on each milestone PR (per `.cargo/mutants.toml`).
*   **End-to-End Release Benchmarks & Baseline Gate:**
    *   Lock Milestone 0 poured and no-pour release baselines:
        *   `cargo run --release -p pcb-bench -- --no-scenarios --no-svg --serial --strict --out target/baseline`
        *   `cargo run --release -p pcb-bench -- --no-scenarios --no-svg --no-pour --serial --strict --out target/baseline-no-pour`
    *   After Milestone 1, run serial and parallel release suites and compare against locked baselines:
        *   `cargo run --release -p pcb-bench -- --no-scenarios --no-svg --serial --strict --out target/cand-m1-serial`
        *   `python3 scripts/compare_bench_baseline.py target/baseline/metrics.json target/cand-m1-serial/metrics.json`
        *   `cargo run --release -p pcb-bench -- --no-scenarios --no-svg -j 4 --strict --out target/cand-m1-j4`
        *   `python3 scripts/compare_bench_baseline.py target/baseline/metrics.json target/cand-m1-j4/metrics.json`
    *   Verify all gates pass:
        *   `drc_violations == 0`, `drc_warnings == 0`, and `passed == true` on all `expect_pass == true` fixtures.
        *   Zero wirelength (`<= baseline + 0.001 mm`), via (`<= baseline`), and `routed_nets` regressions across all fixtures.
        *   `estimated_heap_bytes` within `manifest.json` caps (`shape-pathfinder <= 96 MiB` on `combined_unit`, `<= 64 MiB` on `drum_sequencer`; `grid-pathfinder <= 512 MiB` on `combined_unit`).
        *   `>= 2×` speedup on aggregate `pcb-pour` stage wall-clock time (`pour.stage0_fanout + pour.stage2_initial_fill + pour.stage3_stitch_and_recovery + pour.stage3b_emi`) across the 8 multi-zone KiCad fixtures under `-j 4`, plus measurable `--serial` reduction.
        *   Single-board scaling check on `combined_unit` and `drum_sequencer`: `cargo run --release -p pcb-router-shape --example shape_profile -- combined_unit --pour --threads 1` vs. `--threads 4` (and `drum_sequencer`) confirms matching `RoutingSolution` digests and records `1T` vs. `4T` phase wall-clock timings.

---

## Completion Results

Both milestones landed cleanly (`#208` for Milestone 0, `#209` for Milestone 1) with `0` DRC violations/warnings across all 10 KiCad fixtures on both engines, `0` wirelength/via/net regressions, bit-identical `1T == 4T` determinism, peak heaps within `manifest.json` caps, and `0` missed mutants across both diffs:

*   **Full-suite wall-clock (`pcb-bench --no-scenarios --no-svg --strict`):** dropped from ~`39.6s` (M0 `--serial`) to `31.08s` (M1 `--serial`) and `11.22s` (M1 `-j 4`, ~3.5× faster end-to-end).
*   **Aggregate `pcb-pour` stage time (`--serial`, 10 fixtures):** `shape-pathfinder` `11,284.59 → 6,542.97 ms` (1.72×); `grid-pathfinder` `13,088.30 → 9,107.80 ms` (1.44×). Remaining `pour.stage3_stitch_and_recovery` time on `drum_sequencer` (`1,956.64 ms` shape / `4,400.78 ms` grid) is dominated by nested Tier 2/3 inner `route_seeded` calls.
*   **Single-board `shape_profile --pour` (`1T` vs. `4T`):**
    *   `combined_unit`: pour `4,239.17 ms` (M0) → `2,027.06 ms` (1T, 2.09×) → `1,317.53 ms` (4T, 3.22×); `fill_calls: 2 → 1`; digest `90b1caac902d4dcf`; peak heap `13.79 MiB` (cap `96 MiB`).
    *   `drum_sequencer`: pour `3,761.19 ms` (M0) → `2,421.57 ms` (1T, 1.55×) → `2,194.13 ms` (4T, 1.71×); `fill_calls: 5 → 2`; digest `f1c33e3044d87957`; peak heap `10.72 MiB` (cap `64 MiB`).
