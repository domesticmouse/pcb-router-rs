# Codebase Review — `pcb-router-rs`

## Overall Health

- **Build & verification:** `cargo clippy --workspace --all-targets --all-features --locked -- -D warnings` (and `-D clippy::perf`) passes cleanly with zero warnings, and all 27 tests across the workspace pass (including all 9 canonical scenarios and all 10 KiCad fixtures).
- **Strengths:** Clean 7-crate separation, zero third-party runtime dependencies, `unsafe_code = "forbid"`, exact integer nanometer (`Nm`) geometry with `i128` predicates (`orient2d`, ray casting), independent continuous-geometry DRC decoupled from the router, and a strong visual TDD + GitHub Pages evidence pipeline.

---

## High-Impact Findings (Performance & Scalability)

### 1. `O(N_nets × Grid)` memory and setup cost in `GridEngine::build_foreign_pad_masks`
- **Location:** `crates/pcb-router-grid/src/lib.rs` (lines 335–410, 507–511)
- **Issue:** `pad_masks` precomputes two full-grid `Vec<bool>` masks *per net*. On `combined_unit` (270×108 mm, 4 layers, 312 nets → ~1.87M cells), this allocates **~1.17 GB** of RAM and scans all pads for every net — the main reason `grid_router_evaluates_kicad_fixtures` took **87.9s** in debug mode.
- **Recommendation:** Build a single shared pad-obstacle grid once (e.g., reference-counted `pad_occ_track`/`pad_occ_via` or `(count, owner_net)`), and temporarily unstamp/restamp only the active net's pads around their small bounding boxes during `route_net`. That cuts memory by ~300× on `combined_unit` and setup from `O(N_nets × N_pads)` to `O(N_pads)`.

### 2. `O(|tree_cells|)` linear scan per A\* pop and duplicate entries in `tree_cells`
- **Location:** `crates/pcb-router-grid/src/lib.rs` (lines 686–690, 767, 858)
- **Issue:** `astar_search` checks `!sources.contains(&item.idx)` on every popped node, where `sources` is `tree_cells`. On high-fanout nets (e.g., `GND`), `tree_cells` grows to hundreds/thousands of entries (and accumulates duplicates because `tree_cells.push(id)` is never deduplicated).
- **Recommendation:** Since every source starts with `g = 0` and all step costs are strictly positive, replace `!sources.contains(&item.idx)` with an `O(1)` check (`item.g > 0`, or an epoch-stamped `source_gen` array).
- **Algorithmic note:** Blocking vias on *all* `tree_cells` also prevents placing a T-junction via on an already-routed track cell of a multi-pin net; if the intent is only to avoid via-in-SMD-pad, that is already enforced by `pad_via_mask`.

### 3. Linear `Board::net()` lookups and quadratic DRC loops
- **Location:** `crates/pcb-core/src/board.rs` (lines 271–273) & `crates/pcb-drc/src/lib.rs` (lines 301–535)
- **Issue:** `Board::net(id)` does an `O(N_nets)` linear scan and is called inside `effective_clearance` / `effective_trace_width` during DRC and SVG rendering. `check_drc` and `check_connectivity` also use AABB-pruned `O(N²)` pairwise loops.
- **Recommendation:** Index nets by `NetId` (or build a small lookup table at the start of `check_drc`) for `O(1)` lookups, and consider a sweep-and-prune on X or a uniform spatial grid for DRC/connectivity as boards and router counts grow.

---

## Correctness & Edge Cases

### 4. Duplicate off-grid pad entry stubs in `GridEngine::push_track_segment`
- **Location:** `crates/pcb-router-grid/src/lib.rs` (lines 1014–1031)
- **Issue:** Every time a segment endpoint lands on an off-grid pad's snapped cell, a stub track to `pad.position` is pushed. When multiple segments meet at that cell (bends or multi-pin branches), identical stub tracks are duplicated, inflating track count and wirelength.
- **Recommendation:** Deduplicate emitted `(pad.id, layer)` stubs per net (or emit them once per pad after segment generation).

### 5. DRC & connectivity coverage gaps
- **Same-net via-to-THT-pad drill overlap:** `crates/pcb-drc/src/lib.rs` (lines 415–440) checks same-net via-in-SMD-pad and same-net via-to-via drill overlap, but does not check whether a same-net via's drill overlaps a THT pad's drill.
- **Blind/buried via drill overlap:** `crates/pcb-drc/src/lib.rs` (lines 475–501) reports `ViaDrillOverlap` without checking whether the two vias share a Z layer span (`spans_layer`).
- **Filled copper zones (`solution.zones`):** Checked for electrical connectivity in `crates/pcb-drc/src/connectivity.rs` (lines 108–153), but not checked for clearance against foreign copper, keepouts, or board edges in `check_drc`.
- **Direct pad-to-pad contact:** `check_connectivity` does not union overlapping same-net pads (e.g., split thermal pads) unless a track, via, or zone touches both.

### 6. `Board::validate()` misses several structural invariants
- **Location:** `crates/pcb-core/src/board.rs` (lines 321–369)
- **Issue:** Checks `self.outline.contains_point(pad.position)` (bounding box only) rather than `self.contains_point(pad.position)` (which checks `outline_polygon` and `cutouts`), and does not reject duplicate `NetId`/`LayerId`/`PadId`, non-positive pad sizes, or invalid per-net overrides (`trace_width <= 0`, `clearance < 0`).

### 7. Unescaped HTML in `pcb-harness` & redundant SVG writes in `pcb-bench`
- **Location:** `crates/pcb-harness/src/lib.rs` (lines 228–288)
  - `build_gallery_html` interpolates `router_name`, `scenario_id`, and `description` without HTML escaping (unlike `pcb-bench`, which escapes all HTML).
- **Location:** `crates/pcb-bench/src/main.rs` (lines 1227–1229) & `crates/pcb-harness/src/fixtures.rs` (line 482)
  - `pcb-bench` writes every reference SVG upfront, and then `run_kicad_fixture` re-renders and rewrites the same reference SVG again for every registered engine (3× per fixture currently).

---

## Maintainability, Idioms & Testing

### 8. Duplicated geometry primitives across crates
- **Location:** `crates/pcb-router-grid/src/lib.rs` (lines 1085–1205) & `crates/pcb-drc/src/distance.rs`
- **Issue:** `pcb-router-grid` duplicates `point_to_rect_dist`, `point_to_seg_dist`, `point_to_polygon_dist`, `board_point_margin_nm`, and `pad_edge_dist` from `pcb-drc`.
- **Recommendation:** Move pure geometric distance primitives into `pcb-core::geom` so routers remain decoupled from `pcb-drc` without risking drift when adding new pad shapes or geometry rules.

### 9. Small Rust idiom, robustness, and CI cleanups
- **Unnecessary allocations/clones:**
  - `crates/pcb-core/src/geom.rs` (line 306): `for &(a, b) in &self.edges().collect::<Vec<_>>()` can be `for (a, b) in self.edges()`.
  - `crates/pcb-io/src/kicad.rs` (line 611): `keepouts: keepouts.clone()` can move `keepouts` directly and read `board.keepouts.len()` for `KicadMetadata`.
- **JSON parser limits:** `crates/pcb-io/src/json.rs` (lines 114–271) is recursive with no nesting depth limit (unlike the iterative `sexpr.rs` parser) and silently drops UTF-16 surrogate pairs in `\uXXXX` escapes.
- **Test coverage:** `pcb-router-grid` and `pcb-bench` have 0 unit tests (e.g., halo math, collinear merging, off-grid stub dedup, `format_utc_timestamp`, `escape_json`), and there are 0 doc-tests across the workspace.
- **Stale docs & CI polish:** `README.md` (lines 11, 35) still refers to "KiCad 6–9" after KiCad 10 support landed in `ecce199`. Consider adding `cargo fmt --check` to `.github/workflows/pages.yml` and preferring `#[expect(clippy::too_many_arguments)]` over `#[allow(...)]`.
