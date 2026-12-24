# Codebase Review — 2026-12-24

- **Commit reviewed:** `7fbee89` (`main`)
- **Scope:** Full workspace (~24.8k lines across 7 crates: `pcb-core`, `pcb-drc`, `pcb-io`, `pcb-router-grid`, `pcb-harness`, `pcb-svg`, `pcb-bench`)

## Verification Baseline

- `cargo fmt --all -- --check`: clean
- `cargo clippy --all-targets --all-features -- -D warnings`: clean
- `cargo test`: all 127+ unit/integration tests and 6 doc-tests pass (including all 9 canonical scenarios and all 10 real-world KiCad fixtures in [manifest.json](../../fixtures/kicad/manifest.json))

## Overall Assessment & Strengths

This is a disciplined, well-engineered Rust codebase:

- **Zero external dependencies** across the entire workspace, Rust 2024 edition, and `#![forbid(unsafe_code)]` via workspace lints in [Cargo.toml](../../Cargo.toml#L19-L23).
- **Strong geometric rigor**: canonical `i64` nanometer coordinates ([`Nm`](../../crates/pcb-core/src/units.rs#L21)), exact `i128` predicates ([`orient2d`](../../crates/pcb-core/src/geom.rs#L55-L61), [`twice_signed_area_i128`](../../crates/pcb-core/src/geom.rs#L266-L275)), unified Minkowski-sum pad distance primitives ([`PadCore`](../../crates/pcb-core/src/distance.rs#L222-L347)), and asymmetric BVH excess-clearance inflation in [spatial.rs](../../crates/pcb-drc/src/spatial.rs) / [pcb-drc/src/lib.rs](../../crates/pcb-drc/src/lib.rs).
- **High verification bar**: brute-force oracle-parity tests, blocking PR diff mutation testing ([mutants.yml](../../.github/workflows/mutants.yml)), a clear [GLOSSARY.md](../../GLOSSARY.md), and well-motivated ADRs ([ADR-0001](../adr/0001-validate-bounding-box-pad-containment.md), [ADR-0002](../adr/0002-filled-zone-keepout-overlap-tolerance.md)).

---

## Correctness Bugs & Risks

### 1. Missing `Zone <-> Zone` Electrical Contact in connectivity checking (High)

- **Location:** [`check_connectivity_with_index`](../../crates/pcb-drc/src/connectivity.rs#L346-L438)
- **Issue:** Union-find connects `Pad <-> {Pad, Track, Via, Zone}`, `Track <-> {Track, Via, Zone}`, and `Via <-> {Via, Zone}`, but never checks `Zone <-> Zone` on the same net and copper layer.
- **Impact:** Two pads on the same net connected only through two overlapping same-net **Filled Copper Zones** (for example, a teardrop polygon touching a ground pour, or two overlapping pours on the same layer) will be falsely reported as `UnconnectedNet`.
- **Fix:** Add a `Zone <-> Zone` pass over `zone_tree` (for `zj > zi` on matching `layer`, using `IndexedPolygon` containment and edge proximity within `CONTACT_EPS_NM`).

### 2. Diagonal X-crossings and 45° clearance under-protection in `pcb-router-grid` (High)

- **Location:** [`GridEngine::new`](../../crates/pcb-router-grid/src/lib.rs#L748-L758), [`build_disk_halo`](../../crates/pcb-router-grid/src/lib.rs#L1701-L1714)
- **Issue:** `build_disk_halo` tests grid point-to-point Euclidean distance `< required_nm`. Two 45° diagonal segments can pass closer to each other at their midpoints than at any grid lattice point:
  - When `max_trace_w + max_clr <= pitch` (e.g., `0.12 mm` trace + `0.12 mm` clearance on default `0.25 mm` pitch), `halo_tt` contains only `(0, 0)`. Two diagonal moves `(0,0)->(1,1)` and `(1,0)->(0,1)` share zero halo cells and physically cross/short.
  - Even when `req_tt > pitch`, parallel 45° tracks can violate **Edge-to-Edge Clearance**: e.g., at `pitch = 0.25 mm` and `req_tt = 0.55 mm`, `(2,1)` has distance `0.559 mm >= 0.55 mm` (excluded from `halo_tt`), allowing `(0,0)->(1,1)` and `(3,0)->(4,1)` whose actual **Centerline Distance** is `3 * 0.25 / sqrt(2) = 0.530 mm < 0.55 mm`.
- **Fix:** Account for diagonal segment midpoints (e.g., check orthogonal neighbor cells `s1`/`s2` against `occ_track` on diagonal moves as already done for static/pad obstacles, or inflate the track-to-track halo radius / stamp diagonal half-cells).

### 3. Panic on escaped non-ASCII characters in `parse_sexpr` (Medium)

- **Location:** [`parse_sexpr`](../../crates/pcb-io/src/sexpr.rs#L172-L202)
- **Issue:** In quoted strings, an unknown escape falls through to `other => s.push(other as char); i += 1;`. If a backslash precedes a multi-byte UTF-8 character (e.g. `"(a \"\\é\")"`), `i += 1` advances into the middle of a UTF-8 sequence, causing `&input[i..]` on line 198 to panic (`byte index is not a char boundary`).
- **Fix:** Decode the escaped character via `input[i..].chars().next()` and advance by `c.len_utf8()`.

### 4. Non-deterministic `RoutingSolution.zones` ordering in KiCad importer (Medium)

- **Location:** [`parse_kicad_pcb_str`](../../crates/pcb-io/src/kicad.rs#L404-L432)
- **Issue:** `fills_by_layer` is a `HashMap<LayerId, ...>`. Iterating it emits `FilledZone`s in randomized SipHash order whenever a KiCad zone fills multiple layers, causing `zone#N` labels in DRC violations and SVG layer paint order to vary across runs.
- **Fix:** Use `BTreeMap<LayerId, Vec<Vec<(f64, f64)>>>`.

### 5. Keepout restriction-type loss between KiCad and DRC (Medium)

- **Location:** [`parse_keepout_zone`](../../crates/pcb-io/src/kicad.rs#L744-L776), [`Keepout`](../../crates/pcb-core/src/board.rs#L183-L190)
- **Issue:** KiCad keepouts specify independent rules for `tracks`, `vias`, and `copperpour`:
  - Pour-only keepouts (`tracks allowed`, `vias allowed`, `copperpour not_allowed`) are silently dropped (`return None`).
  - Track-only or via-only keepouts are imported into a single-kind `Keepout` and then enforced against all three (tracks, vias, and **Filled Copper Zones**) in `pcb-drc`, which can cause false positives on real boards.
- **Fix:** Add restriction flags (`blocks_tracks`, `blocks_vias`, `blocks_pours`, defaulting to all `true`) to `Keepout` and respect them in `pcb-drc` and `pcb-router-grid`.

### 6. Layer color and `LayerId::BOTTOM` mismatch on >2-layer boards (Low)

- **Location:** [`LayerId`](../../crates/pcb-core/src/ids.rs#L7-L10), [`layer_color`](../../crates/pcb-svg/src/lib.rs#L39-L48), [`pcb-bench` legend](../../crates/pcb-bench/src/main.rs#L814-L819)
- **Issue:** [`BoardBuilder::layers(4)`](../../crates/pcb-core/src/board.rs#L967-L978) and [`parse_copper_layers`](../../crates/pcb-io/src/kicad.rs#L857-L875) assign stackup order `L0=F.Cu, L1=In1.Cu, L2=In2.Cu, L3=B.Cu`. However, `layer_color` comments and the `pcb-bench` HTML legend assume `L1=B.Cu` (blue) and `L3=In2.Cu` (purple), so 4-layer boards (`four_layer_crossbar`, `combined_unit`) render `In1.Cu` in `B.Cu` blue and `B.Cu` in `In2.Cu` purple. Similarly, `LayerId::BOTTOM = LayerId(1)` is misleading on >2-layer boards.
- **Fix:** Map colors by layer name/role (top = red, bottom = blue, inner layers = amber/purple/teal/pink) and document `LayerId::BOTTOM` as the 2-layer convention.

### 7. Smaller edge cases

- **`.kicad_pro` Default netclass clamping** ([`apply_kicad_pro_rules`](../../crates/pcb-io/src/kicad.rs#L1724-L1740)): Using `rules.trace_width.min(w)` works when `min_track_width` was explicitly set, but if only the `Default` netclass is present and specifies a value larger than `DesignRules::default()` (e.g., `0.30 mm > 0.25 mm`), it silently clamps down to `0.25 mm`.
- **Integer truncation before bounds check** ([`GridEngine::new`](../../crates/pcb-router-grid/src/lib.rs#L719-L734)): `((board.outline.width().0 / pitch) + 1) as u32` can silently truncate before the `total > 20_000_000` guard if given an extreme board/pitch ratio. Compute in `u128`/`checked_mul` before casting.
- **Unfiltered degenerate polygons in KiCad import** ([`parse_kicad_pcb_str`](../../crates/pcb-io/src/kicad.rs#L526-L553)): `keepouts` and `zones` do not check `twice_signed_area_i128() != 0` (unlike `Board::validate`), so a malformed `.kicad_pcb` with a collinear keepout or **Zone Outline** polygon can produce a `Board` that fails `board.validate()`.
- **THT drill vs pad diameter & 256-layer limit** ([`Board::validate`](../../crates/pcb-core/src/board.rs#L578-L582), [lines 727-734](../../crates/pcb-core/src/board.rs#L727-L734)): `validate()` enforces `pad.drill > 0` but not `drill <= shape_size`; also `layers.len() > u8::MAX as usize` rejects 256 layers even though `LayerId(u8)` has 256 distinct values (`0..=255`).
- **Fragile `cutout_slot` indexing** ([`indexed_zone_may_violate_board_edge`](../../crates/pcb-drc/src/lib.rs#L1254-L1263)): If `board.cutouts` contains an empty polygon after a valid one, `cutout_indexed.get(cutout_slot)` returns `None` and unnecessarily falls back to `true`. Pairing `cutout_indexed` 1:1 via `Vec<Option<...>>` or iterating `cutout_indexed` directly is cleaner.
- **Minor JSON strictness** ([`parse_number`](../../crates/pcb-io/src/json.rs#L230-L258), [`parse_string`](../../crates/pcb-io/src/json.rs#L186-L228)): Accepts trailing dot (`1.`), leading zeros (`00`), overflowing exponents (`1e9999` -> `f64::INFINITY`), and raw ASCII control characters `< 0x20` in strings.
- **Hardcoded `LayerId::TOP`** in [`NaiveStraightRouter::route`](../../crates/pcb-harness/src/lib.rs#L364) — should use `board.layers[0].id`.

---

## Architecture & Maintainability

1. **Eliminate ~135 lines of duplicated keepout-overlap geometry:**
   - [`indexed_zone_overlaps_keepout`](../../crates/pcb-drc/src/lib.rs#L1296-L1442) duplicates nearly the entire algorithm of [`polygon_overlaps_keepout_nm`](../../crates/pcb-core/src/distance.rs#L1377-L1528) just to swap in `za.indexed.query_edges_while` / `za.indexed.contains_point`, and when `may_overlap` is `true` it runs the unindexed full scan a second time.
   - Extracting a small trait or callback-parameterized helper (or moving `IndexedPolygon` / `AabbTree` into `pcb-core`) removes the drift risk and avoids double work on hits.
2. **Split large monolithic files:**
   - [pcb-drc/src/lib.rs](../../crates/pcb-drc/src/lib.rs) (4,807 lines), [pcb-router-grid/src/lib.rs](../../crates/pcb-router-grid/src/lib.rs) (3,904 lines), [pcb-core/src/distance.rs](../../crates/pcb-core/src/distance.rs) (3,074 lines), and [pcb-io/src/kicad.rs](../../crates/pcb-io/src/kicad.rs) (2,434 lines) combine production subsystems and large oracle/unit test suites in single files.
   - Splitting `pcb-router-grid` into `grid.rs`, `obstacles.rs`, `astar.rs`, `emit.rs` (and `pcb-drc` into `checks.rs`, `zones.rs`, plus moving oracle tests to `tests/`) will improve navigation, reviews, and incremental builds.
3. **Minor duplication & dead code:**
   - `escape_html` is duplicated in [pcb-harness/src/lib.rs](../../crates/pcb-harness/src/lib.rs#L264-L277) and [pcb-bench/src/main.rs](../../crates/pcb-bench/src/main.rs#L249-L262).
   - [`IndexedPolygon::query_edges`](../../crates/pcb-drc/src/spatial.rs#L414-L420) is unused and carries `#[allow(dead_code)]` (while the rest of the repo uses Rust 2024's `#[expect(...)]`); it can be removed.

---

## Performance & Router Quality Opportunities

1. **Hot-loop allocations & scaling in [`GridEngine`](../../crates/pcb-router-grid/src/lib.rs):**
   - [`astar_search`](../../crates/pcb-router-grid/src/lib.rs#L1304) allocates a fresh `BinaryHeap` on every search call instead of reusing one on `GridEngine` (like `g_score`/`parent`/`seen_gen`), and [`stamp_net`](../../crates/pcb-router-grid/src/lib.rs#L943-L944) allocates fresh `stamped_t`/`stamped_v` `Vec`s on every rip-up/reroute.
   - `targets.contains(...)` is called linearly on every neighbor expansion ([line 1345](../../crates/pcb-router-grid/src/lib.rs#L1345)) and `heuristic` loops over all `target_coords` on every push.
   - On large power/GND nets (e.g., `combined_unit`), passing all `tree_cells` as `sources` on every MST step pushes `O(P * K)` items into the heap.
2. **Global max rule inflation in `GridEngine`:**
   - [`GridEngine::new`](../../crates/pcb-router-grid/src/lib.rs#L736-L756) uses the maximum `trace_width` and `clearance` across *all* nets for `static_track_blocked` (board edge and keepouts) and for `halo_tt`/`halo_tv`/`halo_vv`. One wide power or high-voltage net restricts every fine signal net on the board.
3. **Off-grid pad stubs & target blocking bypass:**
   - [`emit_net_geometry`](../../crates/pcb-router-grid/src/lib.rs#L1570-L1593) emits straight stubs from the snapped grid cell to `pad.position` without clearance verification, and A\* bypasses `pad_obstacles`/`static_track_blocked` for `is_target` ([line 1347](../../crates/pcb-router-grid/src/lib.rs#L1347)). On fine-pitch off-grid footprints, snapping to a pad's nearest unblocked cell (or checking multiple covered pad cells) would avoid stub/target clearance failures.

---

## Visualization & Workspace Polish

- **SVG grid clipping** ([`render_svg`](../../crates/pcb-svg/src/lib.rs#L199-L232)): When `board.outline_polygon` is non-rectangular, the 1 mm reference grid draws across the full **Board Outline** bounding box and extends outside the **Board Substrate** (adding a `<clipPath>` for `outline_polygon` fixes this cleanly).
- **`show_pad_labels` doc mismatch** ([`SvgOptions`](../../crates/pcb-svg/src/lib.rs#L19-L20), [line 407](../../crates/pcb-svg/src/lib.rs#L407)): Documented as "automatically hidden on very dense boards unless forced", but the `bool` field provides no way to force labels when `board.pads.len() > 64` (an enum `Auto | Always | Never` would match the intent).
- **Optional stricter workspace lints:** Adding `clippy::perf = "warn"` (and eventually `missing_docs = "warn"` on `pcb-core`, `pcb-drc`, and `pcb-io`) to `[workspace.lints]` in [Cargo.toml](../../Cargo.toml) would lock in current quality as new router crates are added.

---

## Suggested Priority Order

1. Fix `Zone <-> Zone` connectivity in [connectivity.rs](../../crates/pcb-drc/src/connectivity.rs), diagonal crossing/clearance protection in [pcb-router-grid/src/lib.rs](../../crates/pcb-router-grid/src/lib.rs), UTF-8 escape handling in [sexpr.rs](../../crates/pcb-io/src/sexpr.rs), and `BTreeMap` determinism in [kicad.rs](../../crates/pcb-io/src/kicad.rs).
2. Model keepout restriction flags (`tracks`/`vias`/`copperpour`) on `Keepout` and align 4-layer SVG/legend colors.
3. Deduplicate `indexed_zone_overlaps_keepout` / `polygon_overlaps_keepout_nm` and reuse scratch buffers (`heap`, `stamped_t`/`stamped_v`) in `GridEngine`.
