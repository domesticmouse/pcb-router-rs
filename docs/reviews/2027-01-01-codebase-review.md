# Codebase Review — 2027-01-01

- **Commit reviewed:** `8f6802a` (`main`, post-PR #369 `feat(pcb-tui): implement pcb-workbench and pcb-tui v1`)
- **Scope:** Full repository (~175k LOC across 12 workspace crates, 3 excluded crates `pcb-ui`/`pcb-tui`/`pcb-wasm`, `web/`, CI workflows, `.githooks/`, and `scripts/`)

## Verification Baseline

- `cargo fmt --all -- --check` (workspace + `pcb-ui`, `pcb-tui`, `pcb-wasm`): clean
- Static hygiene (`crates/*/src` and `web/src`): zero hand-written `unsafe`, zero `#[allow(`, zero `TODO`/`FIXME`/`HACK`
- Note: Full `cargo test` / `cargo clippy` / `pnpm` suites were not re-executed during this static & architectural audit; findings below are grounded in direct source inspection.

## Overall Assessment & Strengths

This is a disciplined, well-engineered ~175k LOC multi-crate repository with strong safety and verification invariants:

- **Strict memory safety & lint discipline:** `unsafe_code = "forbid"` across all workspace crates (and `unsafe_code = "deny"` + per-module `#![forbid(unsafe_code)]` on all internal modules of `pcb-wasm`), zero `#[allow(...)]` suppressions (`allow_attributes = "warn"` enforced, using `#[expect(...)]` exclusively), and zero `TODO`/`FIXME`/`HACK` markers.
- **Clean core & domain model:** [`crates/pcb-core`](../../crates/pcb-core/Cargo.toml) has zero runtime dependencies, strong newtype IDs (`LayerId`, `NetId`, `PadId`), exact `i64`/`i128` topological predicates, and shared single-net connectivity (`pcb_core::connectivity::build_net_connectivity`) reused by both `pcb-drc` and `pcb-pour`.
- **Strong verification & CI culture:** ~2:1 test-to-production LOC across core crates (~71k test LOC / ~34.3k prod LOC), zero `#[ignore]` tests, 1T-vs-4T bit-exact determinism tests ([`determinism.rs`](../../crates/pcb-bench/tests/determinism.rs)), `cargo-mutants` configured in [`.cargo/mutants.toml`](../../.cargo/mutants.toml), `cargo-deny` license gates across all 3 excluded crates, and real WebGL2 Playwright E2E tests in [`.github/workflows/web.yml`](../../.github/workflows/web.yml).
- **Thoughtful frontend architecture:** [`crates/pcb-workbench`](../../crates/pcb-workbench/src/lib.rs) shares `Camera`, `palette`, `state`, and `RunController` (with bounded shutdown, panic catching, and lock-poison recovery) between `pcb-ui` and `pcb-tui`, while [`web/`](../../web/src/App.svelte) cleanly isolates Svelte 5 runes UI from imperative WebGL2/worker controllers with zero `{@html}`/`innerHTML` sinks.

---

## High-Priority Findings

### Routing Engines (`pcb-router-grid`, `pcb-router-shape`)

#### 1. `Ord`/`Eq` contract violation in `pcb-router-grid` A\* heap (`HeapItem`)
- **Location:** [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L33-L52)
- **Issue:** `HeapItem` derives `PartialEq, Eq` across all 4 fields `(f, g, idx, dir)`, but `Ord::cmp` only compares `(f, g, idx)`, omitting `dir`. Two items with identical `(f, g, idx)` and different `dir` compare `Ordering::Equal` while `a != b`, violating Rust's `Ord`/`Eq` invariant and making heap tie-breaking dependent on sift order.
- **Fix:** Append `.then_with(|| other.dir.cmp(&self.dir))` in `Ord::cmp`.

#### 2. Unnecessary full-board clone and spatial-index rebuild on converged `ShapeRouter` runs
- **Locations:** [`crates/pcb-router-shape/src/engine/pathfinder.rs`](../../crates/pcb-router-shape/src/engine/pathfinder.rs#L519-L534), [`pathfinder.rs`](../../crates/pcb-router-shape/src/engine/pathfinder.rs#L579-L592)
- **Issue:** Unlike `GridEngine::run` ([`astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L502-L519)), `ShapeEngine::run_pathfinder` unconditionally clones all nets into `BestSnapshot` *before* checking `if conflict_count == 0 { ... break; }`, and then unconditionally runs `rip_up_net` + `restore_net` on every net at lines 579–592—removing and reinserting every track/via in `DynamicSpatialIndex` even when the final iteration already is `best_snap`.
- **Fix:** Track `best_is_current: bool`; skip cloning when converging on the current state and skip the final rip-up/restore loop when `best_is_current` is `true`.

#### 3. Defensive `converged` condition in `GridEngine::run`
- **Location:** [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L479-L483)
- **Issue:** `if (self.congested_cells.is_empty() && self.congested_diag.is_empty()) || !any_rerouted { converged = true; break; }` sets `converged = true` even if `!any_rerouted` occurs while `congested_*` is non-empty, which would discard `best_routes`.
- **Fix:** Only set `converged = true` when `self.congested_cells.is_empty() && self.congested_diag.is_empty()`.

### Core, I/O & Copper Pour (`pcb-core`, `pcb-io`, `pcb-pour`)

#### 4. Localized unchecked `i64` arithmetic in `pcb-core` and `pcb-pour` halo helpers
- **Locations:** [`crates/pcb-core/src/distance/segment.rs`](../../crates/pcb-core/src/distance/segment.rs#L94-L103), [`crates/pcb-core/src/units.rs`](../../crates/pcb-core/src/units.rs#L40-L52), [`crates/pcb-core/src/geom.rs`](../../crates/pcb-core/src/geom.rs#L40), [`geom.rs`](../../crates/pcb-core/src/geom.rs#L117-L189), [`geom.rs`](../../crates/pcb-core/src/geom.rs#L416-L417), [`crates/pcb-pour/src/geom/halo.rs`](../../crates/pcb-pour/src/geom/halo.rs#L28-L175)
- **Issue:** `segments_intersect` uses exact `i128` `orient2d` predicates but subtracts coordinates in `i64` before casting to `f64` for the intersection point. `Nm::from_um`, `Point::manhattan_distance`, `Rect::width`/`height`/`expand`/`inset`, and `Polygon::is_axis_aligned_rect` use unchecked `i64` arithmetic (unlike `Rect::expand_saturating` and `Rect::center`). Public halo constructors in `pcb-pour/src/geom/halo.rs` use raw `(width + 1) / 2 + c` instead of `ceil_half_i64` and saturating ops.
- **Fix:** Widen to `i128`/`f64` before subtracting in `segments_intersect`; use `ceil_half_i64` and saturating arithmetic in `halo.rs` and `pcb-core` public geometry helpers.

#### 5. Silent `.kicad_pro` read failure fallback
- **Location:** [`crates/pcb-io/src/kicad.rs`](../../crates/pcb-io/src/kicad.rs#L312-L316)
- **Issue:** When a sibling `.kicad_pro` file exists on disk, `fs::read_to_string(&pro_path).ok()` silently swallows I/O or UTF-8 decode errors and falls back to `None` without emitting a `ParseWarning` or returning `Err`.
- **Fix:** Emit a `ParseWarning` or propagate `KicadError::Io` when an existing sibling `.kicad_pro` cannot be read.

#### 6. Unguarded non-positive `ReturnPathStitchConfig::max_distance_nm`
- **Location:** [`crates/pcb-pour/src/emi/return_path.rs`](../../crates/pcb-pour/src/emi/return_path.rs#L119)
- **Issue:** Unlike `emi.rs:267` (`pitch_nm <= 0`) and `emi/fence.rs:228` (`spacing_nm <= 0`), `return_path.rs` does not early-return on `max_distance_nm <= 0`, iterating all vias and tasks before failing distance checks.
- **Fix:** Early-return when `max_distance_nm <= 0`.

### Viewers, WASM & Tooling (`pcb-wasm`, `pcb-ui`, `web/`, `.githooks/`)

#### 7. Swallowed JS callback errors during `pcb-wasm` routing
- **Location:** [`crates/pcb-wasm/src/lib.rs`](../../crates/pcb-wasm/src/lib.rs#L292)
- **Issue:** `let _ = on_progress.call2(&JsValue::NULL, &meta_js, &frame_js);` silently ignores any JS exception thrown by the progress callback (e.g. frame decoding or `postMessage` failure) and continues routing.
- **Fix:** Inspect the `Result` of `on_progress.call2(...)` and abort the run via `ControlFlow::Break(())` (or propagate the error) on failure.

#### 8. Pre-commit hook and root README omit `crates/pcb-tui`
- **Locations:** [`.githooks/pre-commit`](../../.githooks/pre-commit#L19-L25), [`README.md`](../../README.md#L168-L174)
- **Issue:** Both the pre-commit formatting hook and its README description check `crates/pcb-ui/Cargo.toml` and `crates/pcb-wasm/Cargo.toml`, but omit the newly added excluded crate `crates/pcb-tui/Cargo.toml`.
- **Fix:** Add `crates/pcb-tui/Cargo.toml` to the loop and remediation message in `.githooks/pre-commit`, and update `README.md`.

---

## Medium-Priority Findings

### Architecture & Cross-Crate Duplication

- **DRC legality rules duplicated between `pcb-drc` and `pcb-pour`:** [`crates/pcb-pour/src/legality.rs`](../../crates/pcb-pour/src/legality.rs) (2,096 lines) re-implements track/via clearance, keepout, hole-to-copper, hole-to-hole, copper-graphic, and via-in-pad legality checks independently of [`crates/pcb-drc/src/checks.rs`](../../crates/pcb-drc/src/checks.rs) (2,142 lines). Similarly, analytic shape-to-`IntContour<i64>` polygonization and `±2^62 nm` safe-coord bounds are duplicated between [`crates/pcb-drc/src/zones.rs`](../../crates/pcb-drc/src/zones.rs#L621-L817) and [`crates/pcb-pour/src/geom/halo.rs`](../../crates/pcb-pour/src/geom/halo.rs#L17-L207). Extracting pure per-feature rule predicates / clearance resolvers into `pcb-core` (or a small shared crate) would eliminate drift risk.
- **`pcb-workbench` consolidation opportunities across `pcb-ui`, `pcb-tui`, and `pcb-wasm`:**
  - `pcb-wasm` cannot depend on `pcb-workbench` ([`crates/pcb-wasm/Cargo.toml`](../../crates/pcb-wasm/Cargo.toml#L14-L23)) because `pcb-workbench::platform` unconditionally pulls in `pcb-harness`, `pcb-pour` default (`rayon`) features, and `std::thread`. Gating `platform` behind a default `native` feature lets `pcb-wasm` reuse `pcb-workbench` (`default-features = false`), eliminating duplicated router dispatch ([`platform.rs`](../../crates/pcb-workbench/src/platform.rs#L470-L480) vs [`session.rs`](../../crates/pcb-wasm/src/session.rs#L305-L315)) and `nm_to_rel_mm` helpers ([`triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs#L8-L22) vs [`renderer.rs`](../../crates/pcb-tui/src/renderer.rs#L170-L183)).
  - `pcb-tui`'s clock-injected, lock-free `RoutingSession` ([`crates/pcb-tui/src/session.rs`](../../crates/pcb-tui/src/session.rs#L111-L383)) duplicates watermark polling and snapshot memoization implemented inline in `pcb-ui` ([`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs#L317-L382), [`canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L474-L504)). Moving `RoutingSession` into `pcb-workbench` gives `pcb-ui` lock-free polling and 250 ms `Pinned`/`Stopping` backoff for free.
  - `earcutr` polygon flattening is duplicated between [`crates/pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L189-L243) (raw `i64` subtraction) and [`crates/pcb-wasm/src/triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs#L58-L107) (overflow-safe `i128` subtraction).
- **Monolithic files and god-functions:**
  - Largest production functions: `check_tracks_vias_and_pads` (1,173 LOC, [`checks.rs`](../../crates/pcb-drc/src/checks.rs#L389)), `parse_kicad_pcb_str` (714 LOC, [`kicad.rs`](../../crates/pcb-io/src/kicad.rs#L343)), `render_svg` (601 LOC, [`pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs#L253)), `fill_layer_zones` (561 LOC, [`filler.rs`](../../crates/pcb-pour/src/filler.rs#L567)), `check_filled_zones` (522 LOC, [`zones.rs`](../../crates/pcb-drc/src/zones.rs#L85)), `Board::validate` (463 LOC, [`validate.rs`](../../crates/pcb-core/src/board/validate.rs#L391)), and `recover_starved_thermals` (404 LOC, [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs#L1024)).
  - Largest mixed prod + inline-test files: [`pcb-router-grid/src/grid.rs`](../../crates/pcb-router-grid/src/grid.rs) (5,251 LOC), [`pcb-drc/src/zones.rs`](../../crates/pcb-drc/src/zones.rs) (5,096 LOC), [`pcb-pour/src/filler.rs`](../../crates/pcb-pour/src/filler.rs) (4,193 LOC), [`pcb-router-shape/src/narrowphase.rs`](../../crates/pcb-router-shape/src/narrowphase.rs) (4,092 LOC), and [`pcb-router-grid/src/obstacles.rs`](../../crates/pcb-router-grid/src/obstacles.rs) (3,554 LOC). Extracting sibling `tests.rs` modules (as already done in `pcb-router-grid/src/astar/` and `pcb-pour/src/recovery/`) and introducing small parameter structs will also retire most `#[expect(clippy::too_many_arguments)]` sites.
- **Excluded-crate manifest drift:** Because `pcb-ui`, `pcb-tui`, and `pcb-wasm` are excluded from the root workspace ([`Cargo.toml`](../../Cargo.toml#L16)), `[lints.clippy]`, `[package]` metadata, `deny.toml`, and dependency versions (`earcutr`, `clap`, `thiserror`, `tempfile`) are duplicated across 4 manifests. [`crates/pcb-ui/Cargo.toml`](../../crates/pcb-ui/Cargo.toml#L33-L38) is missing `[profile.test]` (`opt-level = 2`) and `[profile.release]` (`lto = "thin"`) present in `pcb-tui` and `pcb-wasm`.
- **Router API & config consistency:**
  - [`crates/pcb-router-shape/src/lib.rs`](../../crates/pcb-router-shape/src/lib.rs#L18-L81) exports all 10 internal modules as `pub mod` and ~50 internal symbols at crate root, whereas [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs#L5-L10) keeps internals private.
  - `max_iterations == 0` runs 0 iterations in `GridEngine::run` ([`astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L355)) vs clamping to `1` in `ShapeEngine::run_pathfinder` ([`pathfinder.rs`](../../crates/pcb-router-shape/src/engine/pathfinder.rs#L360)).
  - Net ordering (`ordered_routable_nets` in [`trunks.rs`](../../crates/pcb-router-shape/src/engine/trunks.rs#L41-L64) using `i128` vs `net_bbox_perimeter` in [`grid.rs`](../../crates/pcb-router-grid/src/grid.rs#L2358-L2375) using `i64`) can be consolidated into `pcb-core`.

### Concurrency, UI & Web Correctness / Performance

- **Unthrottled polling & unnecessary `RwLock` read in `pcb-ui`:** [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs#L317-L379) polls at 16 ms even when `Pinned`/`Stopping` and acquires `handle.store.read()` on every watermark tick instead of reading the Acquire/Release atomics lock-free.
- **Synchronous `.kicad_pcb` parsing on UI/TUI main threads:** [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs#L190-L192) and [`crates/pcb-tui/src/app.rs`](../../crates/pcb-tui/src/app.rs#L463) parse fixture/local files synchronously on the UI event loop, stalling frame rendering on large boards.
- **WASM ↔ TS protocol validation gap:** [`web/src/renderer/decode.ts`](../../web/src/renderer/decode.ts#L39-L190) thoroughly validates binary typed-array ranges, but [`web/src/worker/router.worker.ts`](../../web/src/worker/router.worker.ts#L81) casts hand-formatted JSON from [`crates/pcb-wasm/src/encode.rs`](../../crates/pcb-wasm/src/encode.rs#L835-L1050) (`RawProgressMeta`, `RawRunCompleteMeta`, `EventMeta`) without runtime validation.
- **Oval drill subpixel culling mismatch in WebGL2:** [`web/src/renderer/shaders.ts`](../../web/src/renderer/shaders.ts#L69-L99) culls subpixel (`< 0.5 px`) drills for `CIRCLE` (`tag == 1`) but not `ROUNDRECT` (`tag == 2`, oval drills), and `maxCircleRadiusMm` ([`webgl2.ts`](../../web/src/renderer/webgl2.ts#L105-L115)) reads `halfW` rather than `min(halfW, halfH)`.
- **WebGL2 minor hot-path overhead:** `drawPolyRange`/`drawSdfRange` ([`webgl2.ts`](../../web/src/renderer/webgl2.ts#L785-L832)) re-upload invariant per-frame uniforms (`uPanMm`, `uZoomPxPerMm`, `uViewportPx`) on every draw call, and `uploadDynamicBuffers` ([`webgl2.ts`](../../web/src/renderer/webgl2.ts#L749-L762)) calls `gl.bufferData` (reallocating GPU buffers) on every 30 Hz progress frame rather than `bufferSubData` when capacity suffices.
- **Eager heap allocations in `pcb-drc` hot loops:** [`crates/pcb-drc/src/checks.rs`](../../crates/pcb-drc/src/checks.rs#L442) and [`checks.rs`](../../crates/pcb-drc/src/checks.rs#L558) eagerly `format!` track/via labels on every clean item instead of lazily inside violation branches.
- **Post-opt inner A\* cancellation:** [`crates/pcb-router-shape/src/post_opt/via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs#L551) invokes `run_hybrid_c2_astar` without forwarding `observer`, slightly delaying cooperative cancellation on nets with many via pairs.

---

## Low-Priority Findings & Polish

- **Type safety & error chains:**
  - [`crates/pcb-pour/src/config.rs`](../../crates/pcb-pour/src/config.rs#L43-L175) exposes distances/pitches as raw `i64` rather than `Nm` (solvable via an optional `serde` feature on `pcb-core`).
  - `KicadError::Io(String)` ([`kicad.rs`](../../crates/pcb-io/src/kicad.rs#L288)) and `KicadCliError::Io` ([`kicad_cli.rs`](../../crates/pcb-harness/src/kicad_cli.rs#L77)) stringify `std::io::Error`, discarding `Error::source()` and `io::ErrorKind`.
  - Replace `.expect()` in [`crates/pcb-bench/src/main.rs`](../../crates/pcb-bench/src/main.rs#L824) and [`dashboard.rs`](../../crates/pcb-bench/src/dashboard.rs#L589) with `anyhow::Context`, and add length/ID guards on positional outcome indexing in `render_dashboard_html`.
- **Minor hygiene & parity:**
  - [`crates/pcb-harness/src/lib.rs`](../../crates/pcb-harness/src/lib.rs) is the only core crate missing `#![warn(missing_docs)]`.
  - [`crates/pcb-pour/src/lib.rs`](../../crates/pcb-pour/src/lib.rs#L9) has a redundant `#![forbid(unsafe_code)]` already enforced by `[workspace.lints.rust]`.
  - Inline magic PathFinder constants in [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L89) / [`L391`](../../crates/pcb-router-grid/src/astar.rs#L391) and [`grid.rs`](../../crates/pcb-router-grid/src/grid.rs#L24) (`POWER_LAYER_TRACK_COST_ORTHO`) could be promoted to named constants / `GridConfig` fields matching `pcb-router-shape`.
  - [`crates/pcb-workbench/src/platform.rs`](../../crates/pcb-workbench/src/platform.rs#L383-L396): `WorkerObserver::dedup_pours` uses an $O(N^2)$ linear scan with full `FilledZone` structural equality on every `PoursUpdated` event.
  - Default fixture diverges across frontends (`sample_breakout` in `pcb-ui`/`pcb-tui` vs `kick_drum` in [`web/src/url/query.ts`](../../web/src/url/query.ts#L3)), and [`web/src/renderer/camera.ts`](../../web/src/renderer/camera.ts#L3-L5) still has stale comments referencing `crates/pcb-ui/src/canvas.rs`.
  - `pcb-ui` does not yet expose local `.kicad_pcb` file loading despite `pcb_workbench::platform::load_kicad_file` existing.
  - [`crates/pcb-bench/src/main.rs`](../../crates/pcb-bench/src/main.rs) (2,473 LOC) mixes CLI parsing, metadata, JSON schema, and orchestration; extracting `cli.rs` and `metrics.rs` would keep `main.rs` focused.

---

## Testing & Benchmark Gaps

- **Property-based testing:** `pcb-core`, `pcb-io`, and `pcb-pour` have `proptest` suites, while `pcb-drc` (BVH vs brute-force oracle & symmetry invariants) and `pcb-trace` (bounded rolling-window compaction vs unbounded store) do not.
- **Microbench balance:** [`crates/pcb-microbench/benches/pour.rs`](../../crates/pcb-microbench/benches/pour.rs) benchmarks `PourPipeline<GridRouter>` but not `PourPipeline<ShapeRouter>`.
- **Web unit tests:** `router.worker.ts`, `vite.config.ts` (`fixturesPlugin`), and the Svelte UI components currently rely solely on Playwright E2E coverage; adding a cross-language schema contract test for `encode.rs` ↔ `decode.ts`/`router.worker.ts` would catch JSON protocol drift in unit tests.

---

## Suggested Priority Order

1. **Quick correctness & hygiene PR:** Fix `HeapItem::cmp` (#1), `ShapeEngine` `best_is_current` skip (#2), `GridEngine` `converged` guard (#3), `pcb-wasm` `on_progress` error handling (#7), `pcb-drc` lazy label formatting, `return_path.rs` `<= 0` guard (#6), `.kicad_pro` read-error warning (#5), and add `pcb-tui` to [`.githooks/pre-commit`](../../.githooks/pre-commit) + [`README.md`](../../README.md) (#8).
2. **Workbench consolidation:** Move `RoutingSession` from `pcb-tui` into `pcb-workbench` so `pcb-ui` adopts lock-free polling/backoff, and gate `pcb-workbench::platform` behind a `native` feature so `pcb-wasm` can share it.
3. **Structural decomposition:** Extract shared DRC/pour legality predicates, split god-functions (`check_tracks_vias_and_pads`, `render_svg`, `parse_kicad_pcb_str`, `fill_layer_zones`), and move massive inline `#[cfg(test)]` suites into sibling `tests.rs` files.
4. **Verification expansion:** Add `proptest` suites for `pcb-drc` and `pcb-trace`, add `PourPipeline<ShapeRouter>` to `pcb-microbench`, and add runtime/contract validation for WASM JSON metadata in `web/`.
