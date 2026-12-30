# Codebase Review — 2026-12-29

- **Commit reviewed:** `5772e40` (`main`, post-PR #239)
- **Scope:** Full repository (~119.4k LOC across all 11 workspace crates, 3 excluded crates `pcb-ui`/`pcb-ui-egui`/`pcb-wasm`, `web/`, CI workflows, and scripts)
- **Remediation tracking:** Archival point-in-time snapshot; planning map in [#242](https://github.com/domesticmouse/pcb-router-rs/issues/242), implementation tracked in [#259](https://github.com/domesticmouse/pcb-router-rs/issues/259) (`Codebase Review Remediation (2026-12-29) — Implementation`).

## Verification Baseline

- `cargo fmt --all -- --check` (workspace + `pcb-ui`, `pcb-ui-egui`, `pcb-wasm`): clean
- `cargo clippy --all-targets --all-features -- -D warnings` (workspace + all 3 excluded crates) and `-W clippy::perf`: clean (0 warnings)
- Static hygiene (`crates/*/src` and `web/src`): zero hand-written `unsafe`, zero `#[allow(`, zero `TODO`/`FIXME`/`HACK`
- Rust unit tests (`--lib` / `--bins`): **465 passed, 0 failed** (365 workspace + 25 `pcb-bench` + 22 `pcb-wasm` + 19 `pcb-ui` + 34 `pcb-ui-egui`)
- `web/`: `eslint`, `prettier --check`, `check-licenses.mjs`, and `vitest` (**56 passed**) all clean (`svelte-check` requires regenerating gitignored `web/src/wasm-pkg/` via `pnpm --dir web run wasm:dev` after PR #239)

## Overall Assessment & Strengths

This is a disciplined, well-engineered ~120k LOC multi-crate repository:

- **Strict memory safety & dependency hygiene:** `unsafe_code = "forbid"` across all workspace crates (and `unsafe_code = "deny"` + per-module `#![forbid(unsafe_code)]` across all internal modules in `pcb-wasm`), clean four-tier crate boundaries ([ADR-0013](../adr/0013-workspace-dependency-policy.md)), zero `clippy::perf` warnings, and zero `#[allow(` suppressions.
- **Strong determinism & geometric rigor:** Exact `i64`/`i128` nanometer geometry, mathematically airtight BVH excess-clearance bounds in `pcb-drc`, caller-pool-only Rayon dispatch with sorted map iteration across `pcb-pour`, `pcb-io`, `pcb-router-grid`, and `pcb-router-shape`.
- **Clean frontend architecture:** Svelte 5 runes-only UI cleanly isolated from imperative WebGL2, camera, and worker objects in `web/`, with zero `{@html}`/`innerHTML` sinks and safe WASM handle cleanup.

---

## High-Severity Findings

### Core, DRC & I/O (`pcb-core`, `pcb-drc`, `pcb-io`)

#### 1. Unflashed **Through-Hole Pad (THT)** plated barrels are missed on inner layers in DRC clearance and connectivity
- **Locations:** [`checks.rs`](../../crates/pcb-drc/src/checks.rs#L324-L338), [`checks.rs`](../../crates/pcb-drc/src/checks.rs#L419-L460), [`checks.rs`](../../crates/pcb-drc/src/checks.rs#L581-L616), [`zones.rs`](../../crates/pcb-drc/src/zones.rs#L202-L246), [`connectivity.rs`](../../crates/pcb-drc/src/connectivity.rs#L83-L109)
- **Issue:** `pad_trees[l_idx]` only inserts pads when `pad.layers.contains(lid)`. For a THT pad flashed only on outer layers (e.g. `F&B.Cu` on a 4-layer board), inner-layer foreign tracks and **Filled Copper Zones** skip the plated barrel completely (passing DRC with 0 errors even on a dead short — visible in [`drc_and_oracle.rs`](../../crates/pcb-drc/tests/drc_and_oracle.rs#L582)), and **Blind/Buried Via** `Via <-> Pad` checks only **Drill Overlap** without copper-to-barrel clearance. Meanwhile `pad_touches_zone_poly` treats unflashed THT barrels as electrically active on all layers, contradicting `pad_touches_track`/`pad_touches_via`.
- **Fix:** Index `pad.drill.is_some()` pads into all `pad_trees[l_idx]` using the drill bbox on unflashed layers, check barrel-circle clearance (`drill.half_f64()`), and align `pad_touches_track`/`pad_touches_via` with `pad_touches_zone_poly`.

#### 2. Invalid-layer tracks and vias participate in connectivity and can falsely connect pads
- **Location:** [`connectivity.rs`](../../crates/pcb-drc/src/connectivity.rs#L373-L389)
- **Issue:** Unlike `solution.zones` ([L405](../../crates/pcb-drc/src/connectivity.rs#L405)) and `classify_stitching_vias_with_index` ([L772](../../crates/pcb-drc/src/connectivity.rs#L772)), `tracks_by_net` and `vias_by_net` are not filtered against `layer_ids`. Because `LayerSet::All.contains(LayerId(99))` returns `true`, a track on a non-existent layer can electrically join two THT pads, and a via with an invalid `end_layer` skips DRC checks yet still bridges all valid layers in connectivity.
- **Fix:** Filter `tracks_by_net` and `vias_by_net` by `layer_ids`.

#### 3. Unchecked `i64` overflow in `Point::distance_sq_i128` and polygon/board margin queries
- **Locations:** [`geom.rs`](../../crates/pcb-core/src/geom.rs#L42-L46), [`polygon.rs`](../../crates/pcb-core/src/distance/polygon.rs#L433), [`polygon.rs`](../../crates/pcb-core/src/distance/polygon.rs#L935), [`board.rs`](../../crates/pcb-core/src/distance/board.rs#L246-L252), [`board.rs`](../../crates/pcb-core/src/distance/board.rs#L324-L330)
- **Issue:** `distance_sq_i128` subtracts in `i64` before widening (`(self.x.0 - other.x.0) as i128`). In `polygon.rs` and `board.rs`, `eps.floor() as i64 + 1` and `margin.ceil() as i64 + 2` panic in debug or wrap to `i64::MIN` in release on `f64::INFINITY` or huge margins (turning `inset` into expansion).
- **Fix:** Widen operands before subtracting (`self.x.0 as i128 - other.x.0 as i128`); guard `MAX_SAFE_EXPAND_NM` with `saturating_add` and reuse `expand_rect_by_nm`.

#### 4. Non-copper `(filled_polygon (layer ...))` silently falls back to `F.Cu`
- **Location:** [`kicad.rs`](../../crates/pcb-io/src/kicad.rs#L518-L525)
- **Issue:** `.and_then(|name| layer_map.get(name).copied()).or_else(...)` treats an explicit non-copper layer (e.g. `"F.SilkS"`) identically to an omitted `(layer ...)` node, remapping non-copper fills onto the zone's first copper layer.
- **Fix:** Only fall back to `zone_layer_set` when `find_child_in(fp, "layer")` is `None`; skip unknown/non-copper explicit layers.

#### 5. Missing finiteness and post-quantization (`> 0 nm`) checks in KiCad importer
- **Locations:** [`sexpr.rs`](../../crates/pcb-io/src/sexpr.rs#L68-L70), [`elements.rs`](../../crates/pcb-io/src/kicad/elements.rs#L235), [`elements.rs`](../../crates/pcb-io/src/kicad/elements.rs#L539-L554), [`rules.rs`](../../crates/pcb-io/src/kicad/rules.rs#L300-L309)
- **Issue:** `SExpr::as_f64` accepts `"NaN"`/`"inf"`, bypassing `<= 0.0` guards and corrupting bounds; sub-nanometer positive mm values (`< 5e-7 mm`) quantize to `Nm(0)` and fail `Board::validate()`; `rules.via_drill = Nm((diam / 2).max(10_000))` breaks `via_drill < via_diameter` if `diam <= 10_000 nm`.
- **Fix:** Filter `v.is_finite()` in `SExpr::as_f64`, validate `> Nm::ZERO` after quantization, and cap fallback drill to `(diam / 2).max(1).min(diam - 1)`.

### Copper Pour Engine (`pcb-pour`)

#### 6. Clipped **Thermal Relief** spokes discard interior holes, flooding copper over enclosed obstacles
- **Location:** [`filler.rs`](../../crates/pcb-pour/src/filler.rs#L860-L874)
- **Issue:** `single.into_iter().next().and_then(|s| s.into_iter().next())` extracts only the outer contour `piece[0]`, silently dropping interior holes (`piece[1..]`) cut by foreign via **Anti-Pads**, small pads, **Keepouts**, or cutouts enclosed inside a wide spoke before unioning back into `main_pour`.
- **Fix:** Retain full `IntShape<i64>` pieces (outer + holes) and union via `union_shapes`.

#### 7. Tier 3 recovery can permanently disconnect previously-routed blocker nets
- **Locations:** [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs#L607), [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs#L784-L808)
- **Issue:** `best_missing` starts from `net_id` alone, but the commit gate checks `net_missing + blocker_missing < best_missing`. If `net_id` improves `2 -> 0` while a previously clean blocker breaks `0 -> 1`, `total_missing = 1 < 2` commits the regression and permanently strands the blocker. Conversely, if a blocker already had `1` missing link and `net_id` drops `1 -> 0`, a strict improvement is rejected. Neither Tier 2 nor Tier 3 checks for connectivity regressions on `higher_priority_nets` after dirty-layer refills.
- **Fix:** Record `before_blocker_missing` before rip-up, enforce `blocker_missing <= before_blocker_missing` (and zero regressions on `higher_priority_nets`) as a hard gate, and compare improvement on `net_missing`.

#### 8. `max_margin_interior_point_for_shape` returns `None` on thin perimeter rings and high-aspect strips
- **Location:** [`geom.rs`](../../crates/pcb-pour/src/geom.rs#L1181-L1278)
- **Issue:** Starting from a single bounding square with a hard `MAX_POPS = 400` cap exhausts all 400 pops on tied exterior cells for thin perimeter ground rings (e.g., `100×100 mm`, `0.5 mm` ring) before finding any interior point, causing `stitch.rs` Phase A/B to silently drop valid stitchable islands. Also omits the documented `50 µm` precision early-out.
- **Fix:** Seed a Polylabel grid sized `min(width, height).max(side / 16)`, add the `50 µm` precision early-out once `best_dist > 0.0`, and use a higher budget while `best_dist <= 0.0`.

#### 9. Phase A stitching aborts all remaining merges on one stale/blocked bridge site; `via_substrate` omits `LEGAL_SAFETY_EPS_NM`
- **Locations:** [`stitch.rs`](../../crates/pcb-pour/src/stitch.rs#L494-L627), [`filler.rs`](../../crates/pcb-pour/src/filler.rs#L247-L250), [`legality.rs`](../../crates/pcb-pour/src/legality.rs#L191-L195)
- **Issue:** `via_substrate` omits the `16 nm` `LEGAL_SAFETY_EPS_NM` enforced by `is_via_legal`, and all `BridgeEdge` coordinates are precomputed once. If placing one **Stitching Via** blocks a later precomputed site via **Drill Overlap**, Phase A retries the same stale coordinate, hits `any_placed == false`, and `break`s — abandoning all other mergeable components.
- **Fix:** Include `LEGAL_SAFETY_EPS_NM` in `via_substrate`; on `place_stitch_via == false`, recompute or discard the stale edge and continue instead of breaking.

### Routing Engines (`pcb-router-grid`, `pcb-router-shape`)

#### 10. `pcb-router-grid`: Orthogonal chord-sagitta & small-pad diagonal obstacle tunneling
- **Locations:** [`obstacles.rs`](../../crates/pcb-router-grid/src/obstacles.rs#L66-L79), [`seed.rs`](../../crates/pcb-router-grid/src/seed.rs#L504-L644), [`astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L1458-L1501)
- **Issue:** Orthogonal unit moves only check endpoint vertices, allowing an orthogonal segment's midpoint to dip inside a foreign pad/**Keepout**/cutout/fixed-copper clearance radius (e.g., 10–25 µm DRC violation at default `0.25 mm` pitch). Diagonal moves can also tunnel through small pads when `r_pad + half_t + clr <= pitch / sqrt(2)`.
- **Fix:** Account for orthogonal unit-edge clearance (exact BVH segment checks near obstacle AABBs or edge-blocked/sagitta-inflated grids).

#### 11. `pcb-router-grid`: `PlaneTrunk` target stamping ignores `track_override` and `fixed_override`
- **Location:** [`astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L975-L1006)
- **Issue:** Section 3 shadows `active_w` and passes `None` to `pad_obstacles.is_track_blocked` and `fixed_copper.is_track_blocked`, over-blocking narrow nets and under-blocking elevated-clearance nets (letting DRC-illegal trunk cells enter `tree_gen`).
- **Fix:** Forward `track_override` and `fixed_override` (matching sections 1–2 directly above it).

#### 12. `pcb-router-shape`: Stagnation recovery on `conflict_count == 0 && total_unrouted > 0` is dead code
- **Location:** [`engine.rs`](../../crates/pcb-router-shape/src/engine.rs#L1041-L1054)
- **Issue:** On `iter == 1`, line 1045 sets `stagnation_count = STAGNATION_THRESHOLD`, which is immediately overwritten by `stagnation_count = 0` at line 1051 because `best_progress_key` starts at `(usize::MAX, usize::MAX)`. Iteration 2 reruns with identical caps (`25k` pops, `h_weight = 1.15`) and breaks out without ever escalating.
- **Fix:** Update `best_progress_key` before checking `conflict_count == 0` (or `continue` after setting `stagnation_count`).

#### 13. `pcb-router-shape`: Uncommitted **Neckdown** stubs on `!first_ok` leave dangling mid-air tracks
- **Location:** [`engine.rs`](../../crates/pcb-router-shape/src/engine.rs#L1402-L1411)
- **Issue:** When pad 0 -> pad 1 fails, `state.pad_escapes[0].necked` handoff points are pushed into `tree_vertices` without committing their `e.stubs`. Subsequent pads connecting to that handoff emit a track terminating in open air disconnected from pad 0.
- **Fix:** Only push zero-stub `full_width` escapes on `!first_ok`, or track `PadEscape` ownership on `tree_vertices` so stubs commit when used.

#### 14. `pcb-router-shape`: `connect_component_to_tree` skips **Neckdown** when only `tree_local_pads` needs it; `allow_ripup == true` silently drops `< 2`-pad / pre-connected seed copper
- **Locations:** [`engine.rs`](../../crates/pcb-router-shape/src/engine.rs#L1636-L1648), [`engine.rs`](../../crates/pcb-router-shape/src/engine.rs#L739-L773), [`spatial.rs`](../../crates/pcb-router-shape/src/spatial.rs#L758-L790)
- **Issue:** Neckdown fallback only checks `comp.local_pads`, aborting if only `tree_local_pads` needs necking. Separately, when `seed.allow_ripup == true`, `StaticIndex` excludes `existing_tracks`/`existing_vias` for non-skipped nets, and `run_pathfinder` skips `< 2`-pad and already-connected nets before warm-start — dropping their copper from both collision checks and output.
- **Fix:** Run `ensure_necked_fallback` on both `comp.local_pads` and `tree_local_pads`; index or warm-start non-routable / pre-connected `existing_*` copper (matching `pcb-router-grid`).

#### 15. `pcb-router-shape`: `post_opt::via_touched_layers` ignores copper radius, deleting valid vias
- **Location:** [`post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs#L810-L848)
- **Issue:** Tests `<= 1.0 nm` **Centerline Distance** for routed tracks and pads instead of `<= width/2 + via_r + CONTACT_EPS_NM` / `<= via_r + CONTACT_EPS_NM` (and omits `e.tid.is_some()`), allowing step 2b to delete vias that rely on copper-overlap **Electrical Contact** (e.g., via-in-pad).
- **Fix:** Use copper contact radii and check `e.tid.is_some()`.

### Desktop UIs & Web Frontend (`pcb-ui`, `pcb-ui-egui`, `web/`)

#### 16. `pcb-ui`: Empty Frame 0 permanently memoized on routed run startup
- **Locations:** [`app.rs`](../../crates/pcb-ui/src/app.rs#L262-L274), [`canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L553-L609)
- **Issue:** `BoardCanvas::resolve_snapshot` caches `(run_id, 0, FrameSnapshot::default())` if rendered before event 0 arrives; when event 0 arrives, `set_frame(0)` early-returns because `self.frame_index == 0`, leaving frame 0 permanently blank (`pcb-ui-egui` avoids this via `if total == 0 { None }`).
- **Fix:** Do not cache empty snapshots when `store.is_empty()` (or track `Option<usize>` frame index / `event_count`).

#### 17. `web/` & `pcb-ui`: Zoomed-out drill minimum-radius clamping erases vias and swallows small THT pads
- **Locations:** [`webgl2.ts`](../../web/src/renderer/webgl2.ts#L452-L476), [`canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L673-L704), [`canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L1056-L1077)
- **Issue:** In `webgl2.ts`, `padDrills` clamps `minWidthPx = 1.5` while pads clamp to `1.0` (making zoomed-out drills wider than their pads), and via `drillRange` clamps to `1.5` equal to `outerRange` (completely erasing zoomed-out vias). `pcb-ui` has the same `max(0.75)` clamp on both copper and drills (plus omits `drill_nm > 0`).
- **Fix:** Match `pcb-ui-egui`: pass `minWidthPx = 0.0` (and skip drills when radius `< 0.5 px`), guard `drill_nm > 0`.

#### 18. `pcb-ui` & `pcb-ui-egui`: Failed fixture load desynchronizes UI selection and blocks retry
- **Locations:** [`pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs#L108-L115), [`pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs#L179-L222), [`pcb-ui-egui/src/app.rs`](../../crates/pcb-ui-egui/src/app.rs#L162-L201)
- **Issue:** `selected_fixture_id` is overwritten before `load_fixture` succeeds; on error, the canvas retains the old board while the dropdown shows the failed ID and blocks re-selecting it to retry.
- **Fix:** Update `selected_fixture_id` only after `load_fixture` succeeds (or roll it back on `Err`).

### Harness, Bench & CI

#### 19. Vacuous passes when fixtures directory is missing or empty
- **Locations:** [`fixtures.rs`](../../crates/pcb-harness/src/fixtures.rs#L398-L408), [`fixtures.rs`](../../crates/pcb-harness/src/fixtures.rs#L529-L542), [`fixtures.rs`](../../crates/pcb-harness/src/fixtures.rs#L823-L845), [`compare_bench_baseline.py`](../../scripts/compare_bench_baseline.py#L64-L97)
- **Issue:** `load_kicad_fixtures_filtered` returns `Ok(Vec::new())` when `!dir.exists()` and `filter_ids` is empty, causing `assert_kicad_fixtures`, `pcb-bench --strict`, and `compare_bench_baseline.py` to exit 0 vacuously on a typoed or empty `PCB_FIXTURES_DIR` (and `PCB_SVG_DIR=""` writes SVGs directly into the repo root).
- **Fix:** Ignore empty env vars, error on non-existent explicit paths, assert `!fixtures.is_empty()` in `assert_kicad_fixtures`, and fail `compare_bench_baseline.py` on empty `cand_order`.

#### 20. Per-engine `expect_pass` overrides dropped from `metrics.json`
- **Locations:** [`pcb-bench/src/main.rs`](../../crates/pcb-bench/src/main.rs#L527-L563), [`compare_bench_baseline.py`](../../scripts/compare_bench_baseline.py#L37-L43)
- **Issue:** `MetricsKicadResult` omits `expect_pass`, so `compare_bench_baseline.py` enforces fixture-level `expect_pass` for all engines even when `manifest.json` overrides `engines.<router>.expect_pass`.
- **Fix:** Emit `expect_pass` on `MetricsKicadResult` and prefer it in `compare_bench_baseline.py`.

#### 21. CI security & coverage gaps (`pages.yml` permissions, `ui-egui.yml` path triggers)
- **Locations:** [`pages.yml`](../../.github/workflows/pages.yml#L10-L13), [`ui-egui.yml`](../../.github/workflows/ui-egui.yml#L4-L14)
- **Issue:** `pages.yml` grants `pages: write` and `id-token: write` workflow-wide (exposing them to PR `build` and `build-web` jobs) instead of only on `deploy`. `ui-egui.yml` triggers solely on `crates/pcb-ui-egui/**`, missing breaking changes in all 7 workspace path dependencies (and neither UI workflow triggers on root `Cargo.toml`/`Cargo.lock`).
- **Fix:** Scope `pages: write`/`id-token: write` strictly to `deploy`; mirror `ui.yml`'s path triggers plus root `Cargo.toml`/`Cargo.lock` in `ui-egui.yml`.

---

## Medium-Severity Findings

### Correctness & Safety
- **Core / DRC / I/O:**
  - `Via` `InvalidLayer` always reports `start_layer` even when only `end_layer` is invalid ([`checks.rs`](../../crates/pcb-drc/src/checks.rs#L176-L191)).
  - `Board::validate()` allows `net.trace_width < rules.min_trace_width` when `net.min_trace_width` is `None`, creating a **Routing Target** < **DRC Floor** mismatch ([`board.rs`](../../crates/pcb-core/src/board.rs#L911-L947), [`L1160-L1180`](../../crates/pcb-core/src/board.rs#L1160-L1180)).
  - `seed::build_net_components` measures unflashed THT pads against full `pad.shape` (instead of `pad.drill`) for `Via`/`PlaneTrunk` and skips them for `Track` ([`seed.rs`](../../crates/pcb-core/src/seed.rs#L228-L259), [`L313-L327`](../../crates/pcb-core/src/seed.rs#L313-L327)).
  - `Rect::from_center_size` truncates odd widths by `0.5 nm`/side, creating a `0.5 nm` blind spot in `track_touches_zone_poly` which omits `.expand(Nm(1))` ([`connectivity.rs`](../../crates/pcb-drc/src/connectivity.rs#L200), [`L474`](../../crates/pcb-drc/src/connectivity.rs#L474)).
  - `tessellate_arc_mm` loses precision via absolute-coordinate `x² + y²` cancellation and caps steps at `64`/`72`, exceeding `0.001 mm` tolerance by `15×–47×` on `50 mm` arcs ([`geometry.rs`](../../crates/pcb-io/src/kicad/geometry.rs#L129-L131), [`L209-L239`](../../crates/pcb-io/src/kicad/geometry.rs#L209-L239)).
- **Copper Pour:**
  - Observer `EmittedLockedCopper` desyncs when Tier 1 tracks are ripped up in Tier 3, and Stage 0 **Plane Fanout** vias of blocker nets are unlocked while their stubs remain locked ([`pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs#L574-L591), [`recovery.rs`](../../crates/pcb-pour/src/recovery.rs#L629-L648)).
  - `run_plane_fanout` validates against stale `pre_candidates` (ignoring **Anti-Pads** of earlier foreign fanout vias when `zone.clearance > net_clr`) and shares unflashed THT pads ([`fanout.rs`](../../crates/pcb-pour/src/fanout.rs#L326-L332), [`L377-L389`](../../crates/pcb-pour/src/fanout.rs#L377-L389)).
  - EMI stitching ignores **Via Spans** / `PadConnection::None` in dedup, rejects reversed **Through-Vias** (`start = bottom`), leaves up to `~2 × spacing` **Via Fence** seam gaps, and does not guard foreign `Signal`/`Mixed` pours on Stage 3b refill ([`emi.rs`](../../crates/pcb-pour/src/emi.rs#L509-L530), [`L641`](../../crates/pcb-pour/src/emi.rs#L641), [`L1031-L1034`](../../crates/pcb-pour/src/emi.rs#L1031-L1034)).
  - Integer overflow / infinite-loop hazards on extreme config/public inputs: `i128::from(x.0.abs())` panics on `i64::MIN` ([`geom.rs`](../../crates/pcb-pour/src/geom.rs#L149-L180)), unchecked `+/-` in `build_fence_loops` / `board_substrate_inset_by` ([`emi.rs`](../../crates/pcb-pour/src/emi.rs#L945-L948)), and `while r <= max_radius` infinite loop on `i64::MAX` ([`recovery.rs`](../../crates/pcb-pour/src/recovery.rs#L294)).
  - Single-pass Phase B misses cascading **Dead Copper** rescues ([`stitch.rs`](../../crates/pcb-pour/src/stitch.rs#L641-L717)); Tier 1 only tries a THT pad's first routable layer and over-prunes elongated pads via `bounding_radius_nm()` ([`recovery.rs`](../../crates/pcb-pour/src/recovery.rs#L246-L286)).
- **Routing Engines:**
  - `post_opt::try_promote_one_via_pair` self-counts live vias in `antipad_web_penalty_nm`, inflating `old_cost` by `+0.75 mm` unconditionally ([`post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs#L1078-L1095)).
  - Partial-layer THT pads can disconnect cross-layer `TrunkTarget` transitions and `redundant_tht` via deletion ([`astar.rs`](../../crates/pcb-router-shape/src/astar.rs#L1237-L1268), [`post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs#L988-L994)).
  - Unchecked `u32` arithmetic in `pcb-router-grid` A\* heuristic / cost escalation ([`astar.rs`](../../crates/pcb-router-grid/src/astar.rs#L121-L123), [`L1517-L1524`](../../crates/pcb-router-grid/src/astar.rs#L1517-L1524)); under-stamped halos for ripupable seeded tracks wider than `active_w` ([`grid.rs`](../../crates/pcb-router-grid/src/grid.rs#L1431-L1438)).
  - Invalid `ShapeConfig` (`bin_size_nm <= 0`, tiny `bin_size_nm` OOM) or `steiner_pitch_nm <= 0` panics instead of returning `RouteError` ([`spatial.rs`](../../crates/pcb-router-shape/src/spatial.rs#L184-L199), [`astar.rs`](../../crates/pcb-router-shape/src/astar.rs#L945)).
  - Neither A\* inner pop loop polls cancellation; `GridRouter` omits `seed.validate_layers` and best-iteration retention ([`pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs#L112)).
- **Desktop UIs & Web:**
  - `stop_run` never transitions `RunStatus::Running -> Stopping`; `pcb-ui` can stall up to 3×200 ms on `Cmd+Q` (missing `shutdown_attempted`); `start_run` after `shutdown` hangs forever ([`pcb-ui/src/platform.rs`](../../crates/pcb-ui/src/platform.rs#L230-L333)).
  - `web/`: Mode buttons stay enabled after failed initial load (`committedFixture === null`), and `Finished`/`Error` → `KiCad Reference` skips `resetTelemetry('Loading')` ([`Toolbar.svelte`](../../web/src/components/Toolbar.svelte#L49), [`controller.ts`](../../web/src/worker/controller.ts#L558-L579)).
  - `web/` + `pcb-wasm`: `padDrills` ignores per-layer visibility for non-`All` pads ([`encode.rs`](../../crates/pcb-wasm/src/encode.rs#L446-L450)); `webgl2.ts` turns `MAX_SAMPLES === 0` into `1` (`GL_INVALID_VALUE`), skips `checkFramebufferStatus`, and leaks context-loss listeners if `initGlResources` throws ([`webgl2.ts`](../../web/src/renderer/webgl2.ts#L277-L280), [`L595`](../../web/src/renderer/webgl2.ts#L595)).
  - Track rendering artifacts: `pcb-ui` uses square caps on orthogonal vs butt caps on diagonal tracks ([`pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L779-L797)); `pcb-ui-egui` alpha-double-blends semi-transparent segment+cap joints ([`pcb-ui-egui/src/canvas.rs`](../../crates/pcb-ui-egui/src/canvas.rs#L651-L674)).
- **Harness, Bench, SVG & Microbench:**
  - `pcb-bench`: Mixes scenario-only totals with all-suite `peak_heap_bytes` in the same summary object/row ([`pcb-bench/src/main.rs`](../../crates/pcb-bench/src/main.rs#L217-L247)), drops synthetic-scenario `o.error` from `metrics.json`/HTML ([`dashboard.rs`](../../crates/pcb-bench/src/dashboard.rs#L408-L412)), discards SVG write failures leaving broken links ([`main.rs`](../../crates/pcb-bench/src/main.rs#L817-L819)), and `--strict` ignores DRC warnings on `pour_scenarios()` while `pages.yml` omits `--strict` ([`pages.yml`](../../.github/workflows/pages.yml#L47)).
  - `pcb-harness`: Manifest structs lack `#[serde(deny_unknown_fields)]` and parse `max_via_delta` as `f64` ([`fixtures.rs`](../../crates/pcb-harness/src/fixtures.rs#L857-L959)); shared `target/pcb-svg/` paths overwrite galleries and race under parallel test runs ([`pcb-harness/src/lib.rs`](../../crates/pcb-harness/src/lib.rs#L339-L342), [`L566-L571`](../../crates/pcb-harness/src/lib.rs#L566-L571)).
  - `pcb-svg`: Draws all pads above all tracks (so `B.Cu` pads paint over `F.Cu` tracks) and collides header text on narrow boards like `envelope_follower` ([`pcb-svg/src/lib.rs`](../../crates/pcb-svg/src/lib.rs#L158), [`L480-L615`](../../crates/pcb-svg/src/lib.rs#L480-L615)).
  - `pcb-microbench`: Poured benchmarks route with raw `GridRouter` + `fill_zones` instead of `PourPipeline`, measuring unrepresentative copper ([`drc.rs`](../../crates/pcb-microbench/benches/drc.rs#L24-L35), [`pour.rs`](../../crates/pcb-microbench/benches/pour.rs#L17-L27)).
  - CI/Supply chain: GitHub Actions use mutable tags instead of commit SHAs; `crates/pcb-ui` (largest lockfile in the repo at 216 KB) lacks `deny.toml` and `cargo-deny` in [`ui.yml`](../../.github/workflows/ui.yml#L40-L63).

### Performance & Memory
- **`pcb-router-grid` scaling:** A single narrower-than-default net forces `base_w` down and triggers `O(N² × route_cells)` annular restamping up to 3×/iteration across all other nets ([`grid.rs`](../../crates/pcb-router-grid/src/grid.rs#L509-L523), [`L1104-L1174`](../../crates/pcb-router-grid/src/grid.rs#L1104-L1174)); narrow nets also allocate fresh full-grid `Vec<bool>` masks per `route_net` ([`obstacles.rs`](../../crates/pcb-router-grid/src/obstacles.rs#L306), [`seed.rs`](../../crates/pcb-router-grid/src/seed.rs#L272-L277)).
- **`pcb-router-shape` hot loops:** `pour_cross_penalty_nm`/`clip_segment_to_polygon` allocate 3–4 `Vec`s per segment evaluation ([`pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs#L269-L279), [`L536-L599`](../../crates/pcb-router-shape/src/pour_penalties.rs#L536-L599)); multiple hot paths call `O(N_nets)` `board.effective_clearance` instead of `O(1)` `static_idx.effective_clearance_nm`; Prim MST is `O(n³)` ([`engine.rs`](../../crates/pcb-router-shape/src/engine.rs#L2277-L2364)) and `post_opt` has `O(E²)` passes ([`post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs#L535-L580), [`L1599-L1615`](../../crates/pcb-router-shape/src/post_opt.rs#L1599-L1615)).
- **`pcb-pour`:** `StaticLegalityIndex` and `emi.rs` linearly scan tracks/vias/pads ([`legality.rs`](../../crates/pcb-pour/src/legality.rs#L263-L298), [`emi.rs`](../../crates/pcb-pour/src/emi.rs#L509-L530)); `PourContext::refill_for_changes` deep-clones clean layers' `CandidateZone` polygons instead of `Arc` sharing ([`filler.rs`](../../crates/pcb-pour/src/filler.rs#L317-L327), [`L476-L485`](../../crates/pcb-pour/src/filler.rs#L476-L485)).
- **`pcb-drc`:** Track/via **Signed Board Margin** checks scan outline edges unindexed (`O((T+V) * E_outline)`) instead of sharing `zones.rs`'s `outline_indexed`, and `Zone <-> Zone` connectivity queries non-touching pairs twice (missing `if zj <= zi { return; }`) ([`checks.rs`](../../crates/pcb-drc/src/checks.rs#L118), [`connectivity.rs`](../../crates/pcb-drc/src/connectivity.rs#L595-L614)).
- **`pcb-trace` & desktop `PourMeshCache`:** `TimelineStore` has unbounded growth, drops `IterationStarted` conflict/unrouted counts, and bumps `pour_revision` even when all zones dedup identically ([`pcb-trace/src/lib.rs`](../../crates/pcb-trace/src/lib.rs#L223-L312)); desktop `PourMeshCache` keys on `(run_id, pour_revision, zone_idx)` rather than `Arc::as_ptr`, defeating worker dedup and growing `O(revisions × zones)` ([`pcb-ui/src/canvas.rs`](../../crates/pcb-ui/src/canvas.rs#L455-L485), [`pcb-ui-egui/src/scene.rs`](../../crates/pcb-ui-egui/src/scene.rs#L510-L542)).

### Architecture & Maintainability
- **Monolithic files & wide signatures:** `pcb-router-shape/src/engine.rs` (5,537 LOC; 16–20-arg internal helpers), `post_opt.rs` (5,142 LOC), `pcb-router-grid/src/astar.rs` (4,287 LOC), `pcb-router-shape/src/astar.rs` (4,167 LOC; 913-line `run_hybrid_c2_astar_with_trunks`), `pcb-core/src/board.rs` (3,419 LOC), and `pcb-pour/src/{emi,recovery,pipeline,fanout,stitch,geom}.rs` (2,000–3,170 LOC each) combine large production routines with 1,000–3,300-line inline test modules.
- **High-drift duplication:**
  - `indexed_polygon_*` vs `indexed_filled_polygon_*` (~375 LOC in [`polygon.rs`](../../crates/pcb-core/src/distance/polygon.rs#L416-L1075) & [`board.rs`](../../crates/pcb-core/src/distance/board.rs#L462-L940)) have already diverged in edge guards.
  - `pcb-pour/src/connectivity.rs` (~320 LOC) mirrors `pcb-drc/src/connectivity.rs`, and `UnionFind` is reimplemented 3× inside `pcb-pour`.
  - `pcb-ui` and `pcb-ui-egui` duplicate ~1,650 LOC (`state.rs`, `platform.rs`, `Camera`/`PourMeshCache`), both depend on `pcb-svg` (pulling in `pcb-drc`) solely for `pcb_core::layer_color`, both duplicate `pcb-trace`'s `format_phase`/`format_event_label`, both retain an unread `reference` field, and `pcb-ui-egui` fails to compile on non-macOS due to macOS-only `wgpu` backend features ([`pcb-ui-egui/Cargo.toml`](../../crates/pcb-ui-egui/Cargo.toml#L12-L23)).

---

## Low-Severity Findings & Polish

- **`pcb-io`:** Global `warnings.len() < 16` cap suppresses pad warnings ([`elements.rs`](../../crates/pcb-io/src/kicad/elements.rs#L618)); discarded `_net_name_map` + per-call `Vec<char>` in `glob_match` ([`rules.rs`](../../crates/pcb-io/src/kicad/rules.rs#L273), [`L599`](../../crates/pcb-io/src/kicad/rules.rs#L599)).
- **`pcb-pour`:** `make_through_via` emits `start == end` on 1-layer boards ([`stitch.rs`](../../crates/pcb-pour/src/stitch.rs#L41-L52)); thermal void ignores `drill > pad.shape` ([`filler.rs`](../../crates/pcb-pour/src/filler.rs#L753-L756)); `classify_poured_nets` ignores higher-priority shadowing zones ([`pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs#L308-L311)); `par_try_map` error selection is race-dependent ([`pcb-pour/src/lib.rs`](../../crates/pcb-pour/src/lib.rs#L150-L163)).
- **Routers:** Hardcoded neckdown stub lengths & layer-first escape order ([`escape.rs`](../../crates/pcb-router-shape/src/escape.rs#L98-L111)); walkaround dogleg early `break` ([`astar.rs`](../../crates/pcb-router-shape/src/astar.rs#L1193)); `GridRouter` clamps tighter netclasses up to `rules.clearance` and omits `history_diag` from debug overlay; `expand_rect_saturating` / `ceil_half_i64` / observer helpers / `prim_mst_component_order` duplicated across crates.
- **Desktop & Web:** `pcb-ui` traps keyboard focus on the timeline slider after scrubbing and omits `alt` guard ([`pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs#L118-L128), [`L435`](../../crates/pcb-ui/src/app.rs#L435)); `ViewportController` lacks multi-pointer guard, `.grabbing` cleanup in `dispose()`, and wheel exponent clamp ([`viewport.ts`](../../web/src/renderer/viewport.ts#L37-L86)); `triangulate.rs` should validate `u32` index bounds before pushing vertices ([`triangulate.rs`](../../crates/pcb-wasm/src/triangulate.rs#L73-L86)); `webgl2.ts` ignores extra layer IDs preserved by `encode.rs`.
- **Tooling & Docs:** `.githooks/pre-commit` skips excluded crates; `mutants.yml` runs on excluded-crate PRs; root [`README.md`](../../README.md#L9-L23) omits `crates/pcb-wasm`, `web/`, and Pages `./viewer/`; `pcb-bench` colors warning-only DRC lists red and lacks `SOURCE_DATE_EPOCH` / `--timestamp`.

---

## Suggested Priority Order

1. **DRC & Core soundness (High):** Unflashed THT barrel checks (#1), invalid-layer connectivity filter (#2), `i64` overflow fixes (#3), KiCad non-copper fill fallback & finiteness/quantization checks (#4–#5).
2. **Router & Pour correctness (High):** Thermal-spoke hole preservation (#6), Tier 3 blocker-regression gate (#7), Polylabel grid seeding + Phase A stale-edge handling (#8–#9), `ShapeRouter` dead stagnation recovery / uncommitted neckdown stubs / `post_opt` via radius / seed drop (#12–#15), and `GridRouter` `PlaneTrunk` override + chord-sagitta protection (#10–#11).
3. **CI, Harness & UI polish (High/Medium):** Scope `pages.yml` permissions & fix `ui-egui.yml` triggers (#21), fail closed on empty/missing fixtures + serialize per-engine `expect_pass` (#19–#20), fix zoomed-out drill clamping in `web/`/`pcb-ui` (#17), `pcb-ui` Frame 0 memoization (#16), and desktop fixture-load rollback (#18).
4. **Performance & Refactoring:** Fix `GridRouter` narrow-net annular restamping, `ShapeRouter` hot-loop `Vec`/clearance lookups, `PourMeshCache` `Arc::as_ptr` keying, and consolidate duplicated polygon/connectivity/UI modules.
