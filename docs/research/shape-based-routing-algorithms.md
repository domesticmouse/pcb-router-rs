# Research: Shape-Based PCB Routing Algorithms and Rust Spatial Crates

**Date:** 2026-12-26
**Ticket:** [#168](https://github.com/domesticmouse/pcb-router-rs/issues/168) (`wayfinder:research`)
**Map:** [#167](https://github.com/domesticmouse/pcb-router-rs/issues/167) (`pcb-router-shape`: gridless shape-based routing engine)

**Primary sources audited:**
- Workspace policy, domain language, & geometry: `Cargo.toml`, `GLOSSARY.md`, `README.md`, `fixtures/kicad/manifest.json`, `docs/adr/0003-design-rule-floors-and-keepout-restrictions.md`, `docs/adr/0012-pour-pipeline-boundary-and-visualization.md`, `docs/adr/0013-workspace-dependency-policy.md`, `docs/adr/0014-variable-width-routing-and-neckdown.md`, `crates/pcb-core/src/spatial.rs`, `crates/pcb-core/src/distance.rs`, `crates/pcb-core/src/router.rs`, `crates/pcb-drc/src/spatial.rs`, `crates/pcb-router-grid/src/lib.rs`, `crates/pcb-router-grid/src/grid.rs`
- FreeRouting upstream source (`freerouting/freerouting`, `master`): `IntOctagon.java` (1,909 LOC), `TileShape.java` (40 KB), `ShapeSearchTree.java` (1,899 LOC), `CompleteFreeSpaceExpansionRoom.java` (211 LOC), `ExpansionDoor.java` (232 LOC), `AutorouteEngine.java` (634 LOC), `BatchAutorouter.java` (30 KB)
- KiCad PNS router upstream source (`kicad/code/kicad`, `pcbnew/router/`): `PNS::NODE`, `PNS::SHOVE`, `PNS::WALKAROUND`, `PNS::OPTIMIZER`, `SHAPE_INDEX_LIST`
- Academic literature: Ousterhout (1984) *Corner Stitching* (IEEE TCAD), Margarino et al. (1987) *Tile-Expansion Router* (IEEE TCAD), Dion & Monier (1995) *Contour* (DAC), Lozano-Pérez & Wesley (1979) *Visibility Graph / Minkowski Configuration Space* (CACM), McMurchie & Ebeling (1995) *PathFinder: A Negotiation-Based Performance-Driven Router* (FPGA), Cong, Fang & Khoo (1998–2001) *Iroute / DUNE* implicit connection graph & multilevel gridless routing (DAC/ICCAD)
- Rust spatial/geometry crates (crates.io API & upstream GitHub source, queried `2026-12-26`):
  - `rstar` `0.14.0` ([georust/rstar](https://github.com/georust/rstar): `rstar/Cargo.toml`, `rstar/src/lib.rs`, `rstar/src/point.rs`, `rstar/src/aabb.rs`)
  - `spade` `2.15.1` ([Stoeoef/spade](https://github.com/Stoeoef/spade): `src/lib.rs`, `src/point.rs`)
  - `geo` `0.34.0` ([georust/geo](https://github.com/georust/geo))
  - `parry2d-f64` `0.31.1` ([dimforge/parry](https://github.com/dimforge/parry))
  - `static_aabb2d_index` `2.1.0` (crates.io API)
  - `i_overlay` `9.5.0` ([iShape-Rust/iOverlay](https://github.com/iShape-Rust/iOverlay))
  - `robust` `1.2.0` (crates.io API)

---

## Executive Summary

1. **Core Routing Architecture Recommendation — Hybrid Continuous Search + PathFinder (Deferring Recursive Push-and-Shove):**
   - **Avoid full FreeRouting-style recursive push-and-shove (`ShoveTraceAlgo`) in v1**, and **avoid explicit global visibility graphs with Minkowski polygon booleans**. Recursive shove introduces 10k+ LOC of brittle corner cases (non-rectangular cutouts, THT barrels, multi-width tracks, locked `RouteSeed` fanout stubs, shove oscillation), while explicit visibility graphs scale as $O(N^2)$ in obstacle vertices (`5,000–15,000+` vertices/layer on `combined_unit`) and require polygon boolean offsetting (`i_overlay`), conflicting with ADR-0012.
   - **Two viable, evidence-backed core architectures** fit `pcb-router-rs`'s 2L/4L Eurorack fixture profile and `SeededRouter` contract:
     - **Option 1 (Strongest practical fit for v1): Hybrid Implicit Non-Uniform / Obstacle-Derived Track Graph + Continuous A\* + PathFinder Negotiated Congestion** (Cong–Fang–Khoo *Iroute* / connection-graph family). Generates a sparse, continuous, non-uniform octilinear routing graph directly from pad centers, obstacle clearance boundaries, keepout/cutout edges, and coarse open-space Steiner waypoints; validates candidate moves lazily via exact `pcb_core::distance` primitives against a spatial index; resolves congestion via PathFinder negotiated congestion + rip-up-and-reroute; and adds post-route geometric relaxation/centering for DRC margin. Naturally handles variable trace widths (`0.25`/`0.5`/`0.8` mm) and stub-only **Neckdown** (ADR-0014) without duplicating per-clearance spatial trees.
     - **Option 2 (Strongest long-term FreeRouting-style alternative): Octilinear Tile-Expansion (`IntOctagon` Free-Space Rooms + `ExpansionDoor` Portals) + Rip-Up-and-Reroute / PathFinder (No Shove Initially).** Uses exact `i64` 8-halfplane `IntOctagon` free-space rooms and shared-edge portals to jump across large open corridors in $O(1)$ steps. Higher geometric implementation complexity (room splitting/re-triangulation on dynamic track insertion and per-clearance-class room invalidation for variable-width nets), but superior open-area traversal speed if large sparse boards dominate.
2. **Spatial Indexing & Rust Crate Recommendation — Pair `pcb_core::spatial::AabbTree` with a Small Zero-`unsafe` In-Repo Dynamic R-Tree (or `rstar` `0.14.0` Only if Tier 2 / Overflow-Guarded):**
   - **`pcb-core` already provides** a zero-dependency, `#![forbid(unsafe_code)]`, `i64`-native static flat 2D BVH (`pcb_core::spatial::AabbTree`) and exact continuous distance primitives (`pcb_core::distance::*`) shared with `pcb-drc`. Static obstacles (pads, keepouts, board outline/cutouts, `RouteSeed::locked_*`, `plane_trunks`) need **zero** external crates.
   - **Every surveyed external spatial/geometry crate has a concrete friction point under ADR-0012 / ADR-0013:**
     - `spade` `2.15.1`: **Disqualified for `i64`** (`SpadeNum` requires `Into<f64> + From<f32>`, float-only; reserve for future `pcb-router-topo`).
     - `geo` `0.34.0` & `parry2d-f64` `0.31.1`: **Disqualified** (float-only, heavy transitive graphs, proc-macros, and `geo` pulls `i_overlay`, violating ADR-0012 and ADR-0013 Tier 1).
     - `static_aabb2d_index` `2.1.0`: **Redundant** (static-only, already covered by `pcb_core::spatial::AabbTree`).
     - `i_overlay` `9.5.0`: **Excluded by ADR-0012** (keep `pcb-router-shape` decoupled from `pcb-pour` / `i_overlay` via `SeededRouter`).
     - `rstar` `0.14.0`: Best external dynamic R*-tree (`MIT OR Apache-2.0`, `#![forbid(unsafe_code)]` in `rstar` itself, `i64` supported via `RTreeNum`), **but** has two primary-source caveats: (a) `aabb.rs:194-229` uses unchecked `i64 * i64` for `area()` and `min_max_dist_2()`, which panics in debug/test builds on spans `> ~2.14 m` (`2.147e9 nm`), and (b) its unconditional dependencies `smallvec` and `heapless` contain internal `unsafe`, conflicting with ADR-0013 **Tier 1** ("zero `unsafe` in runtime dependencies") unless `pcb-router-shape` is explicitly placed in Tier 2 or an in-repo zero-`unsafe` dynamic R-tree (~300 LOC with `i128` area math) is used.

---

## 1. Repository Constraints and Fixture Profile

From `Cargo.toml`, `GLOSSARY.md`, `fixtures/kicad/manifest.json`, `crates/pcb-core/src/router.rs`, `crates/pcb-router-grid/src/lib.rs`, and ADRs 0003, 0012–0014:

| Dimension | Concrete Repository Profile |
| :--- | :--- |
| **Board scale & layer stack** | 10 KiCad fixtures + 9 canonical scenarios. Largest 4L: `combined_unit` (`270.0 × 108.0 mm`, 564 footprints, 312 nets, grid budget `600 s`). Largest 2L: `drum_sequencer` (`170.4 × 108.0 mm`, 264 footprints, 188 nets, grid budget `180 s`). Medium 2L boards (`fm_drum`, `hi_hat`, `kick_drum`, `output_mixer_2`, `snare_drum`, `envelope_follower`): `30–79 × 108 mm`, `83–163` footprints, `48–93` nets, `8–40 s` grid budgets. |
| **Grid baseline scaling bottleneck** | At default `0.25 mm` pitch (`GridConfig::default()`), `combined_unit` allocates `1081 × 433 × 4 ≈ 1.87M` grid cells per array (`static_flags`, `occ_track`, `occ_via`, `hist_*`, `g_score`, `parent`, etc.), forcing tens of megabytes of dense per-cell arrays and ~millions of A\* pops across open Eurorack panel space. Fine-pitch pads (`< 0.5 mm` pitch) also require off-grid contact stubs because `0.25 mm` grid quantization cannot land on arbitrary pad centers. |
| **Pad & obstacle geometry** | Orthogonal mixed SMD + THT pads (including rotated, oval, roundrect pads and NPTH drills), non-rectangular `Edge.Cuts` outlines with arcs and interior cutouts (**Signed Board Margin**), polygonal/rectangular **Keepouts** with independent `tracks` and `vias` disallow flags (ADR-0003). |
| **Variable trace widths & Neckdown** | Per-net **Routing Target** widths (`0.25` / `0.5` / `0.8` mm) from `.kicad_pro` netclasses and overrides; stub-only **Neckdown** down `Board::neckdown_width_ladder` bounded by **DRC Floor** (ADR-0014). |
| **Pour pipeline & `SeededRouter`** | Must implement `pcb_core::Router` and `pcb_core::SeededRouter` (`locked_tracks`, `locked_vias`, `existing_tracks`, `existing_vias`, `skip_nets`, `plane_trunks`, `allow_power_layer_tracks`, `allow_ripup`) while remaining decoupled from `pcb-pour` / `i_overlay` (ADR-0012). |
| **Output & correctness invariants** | Emits standard `pcb_core::RoutingSolution` (`Track` round-capped capsules + `Via` cylinders); deterministic output; `Send + Sync`; `[workspace.lints.rust] unsafe_code = "forbid"`; **0 DRC errors** against `pcb-drc` exact continuous geometry (`pcb_core::distance::*`). |

---

## 2. Production & Academic Gridless / Shape-Based Routing Architectures

### 2.1 Architecture A: FreeRouting Tile-Expansion (`IntOctagon` / `TileShape`) + Dynamic R-Tree + Push-and-Shove

- **Primary sources:**
  - `freerouting/freerouting`: `IntOctagon.java` (1,909 LOC), `TileShape.java`, `ShapeSearchTree.java` (1,899 LOC, extending `MinAreaTree`), `CompleteFreeSpaceExpansionRoom.java` (211 LOC), `ExpansionDoor.java` (232 LOC), `AutorouteEngine.java` (634 LOC), `BatchAutorouter.java` (30 KB).
  - Historical lineage: Ousterhout (1984) *Corner Stitching* (orthogonal rectangular tiles linked by 4 corner pointers); Margarino et al. (1987) *Tile-Expansion Router*; Dion & Monier (1995) *Contour*.
  - Push-and-shove comparison: KiCad `PNS::SHOVE` / `PNS::WALKAROUND` / `PNS::OPTIMIZER` over `SHAPE_INDEX_LIST` (`kicad/code/kicad`).
- **How it works:**
  1. **Obstacle inflation & spatial index:** Every board item (pad, track segment, via, keepout, board edge) is approximated by one or more convex `TileShape`s — specifically `IntOctagon` (8 integer half-planes: `leftX`, `rightX`, `bottomY`, `topY`, plus four ±45° diagonal intercepts) — inflated by half-width + clearance and stored in a dynamic `ShapeSearchTree` (`MinAreaTree`, an R-tree minimizing bounding-box area).
  2. **Lazy convex free-space room expansion:** During maze search for a net, `AutorouteEngine` grows maximal unobstructed convex `CompleteFreeSpaceExpansionRoom`s on demand by clipping a candidate `TileShape` against overlapping obstacles from `ShapeSearchTree`. Rooms are inserted into a secondary search tree (`autorouteSearchTree`) so adjacent rooms discover shared edges.
  3. **Portal graph (`ExpansionDoor`):** Two touching rooms share an `ExpansionDoor` (1D segment or 2D overlap), subdivided into `MazeSearchElement[] sectionArr` so A\* tracks directional cost across wide doorways. Cross-layer transitions use `DrillPageArray` (a 2D spatial grid of `ExpansionDrill` via candidates).
  4. **Path reconstruction + Shove/Rip-up:** After reaching the target room, a centerline octilinear polyline is pulled tight through the sequence of `ExpansionDoor` portals. When inserting the trace, `ShoveTraceAlgo` recursively pushes conflicting foreign traces aside; if shove fails, `BatchAutorouter` rips up blocking nets with escalating `ripup_costs` across passes.
- **Evaluation against `pcb-router-rs`:**
  - **Pros:** True gridless continuous coordinates; $O(1)$ traversal across large open Eurorack regions (drastically fewer nodes than `1.87M` grid cells); `IntOctagon` uses exact integer half-plane math (zero floating-point robustness bugs in room clipping); proven on real-world KiCad boards.
  - **Cons:**
    - **Extreme complexity in `ShoveTraceAlgo`:** Recursive push-and-shove (both in FreeRouting and KiCad `PNS::SHOVE`) is the single largest source of geometric edge-case bugs: shoving around non-rectangular cutouts, THT barrels, keepouts, mixed `0.25`/`0.8` mm widths, and `RouteSeed::locked_*` fanout stubs requires careful rollback and cycle detection.
    - **Per-clearance tree & room invalidation:** FreeRouting builds/maintains clearance-class-specific `ShapeSearchTree` views because obstacle shapes are pre-inflated. With variable net widths (`0.25`/`0.5`/`0.8` mm) and stub-only **Neckdown**, either multiple search trees must be maintained or room clipping must dynamically re-inflate obstacles per net.
    - **Over-approximation vs. exact `pcb-drc`:** `IntOctagon` over-approximates rotated rectangular/oval pads and circular capsules by up to `~8.2%` (`1 / cos(22.5°) - 1`), which can falsely block tight fine-pitch corridors unless exact `pcb_core::distance` fallback checks are layered on top.

### 2.2 Architecture B: Explicit Visibility-Graph / Minkowski-Inflated Obstacle Routing + PathFinder

- **Primary sources:** Lozano-Pérez & Wesley (1979) *An Algorithm for Planning Collision-Free Paths Among Polyhedral Obstacles* (CACM); Minkowski sum configuration-space planning; McMurchie & Ebeling (1995) *PathFinder*.
- **How it works:**
  1. Compute the Minkowski sum of every obstacle (pad, keepout, cutout, existing trace) with the active net's trace-radius + clearance disk/octagon, reducing the thick trace to a zero-width point.
  2. Union overlapping inflated obstacles into polygonal forbidden regions.
  3. Build a visibility graph connecting all reflex/convex obstacle vertices (plus source/target pins) whose connecting segments do not intersect any forbidden region.
  4. Run continuous A\* (optionally with PathFinder negotiated congestion over shared visibility edges/corridors).
- **Evaluation against `pcb-router-rs`:**
  - **Pros:** Mathematically optimal Euclidean shortest paths around arbitrary-angle polygons; clean theoretical reduction to point routing.
  - **Cons (disqualifying for primary engine):**
    - **$O(N^2)$ visibility-graph explosion:** On `combined_unit` (564 footprints ≈ 1,500–2,500 pads + keepouts + cutouts + thousands of routed track segments), obstacle vertices easily reach `N = 5,000–15,000+` per layer. Building or updating an explicit visibility graph (`O(N^2 log N)` build, `O(N^2)` edges) on every net insertion/rip-up is orders of magnitude slower and higher-memory than `pcb-router-grid`.
    - **Requires polygon boolean offsetting (`i_overlay`):** Computing exact Minkowski sums and unioning overlapping inflated obstacles per net width (`0.25`/`0.5`/`0.8` mm) requires a full integer polygon boolean engine, directly conflicting with ADR-0012's standing preference to keep `pcb-router-shape` decoupled from `i_overlay`.
    - **Poor PCB aesthetics & via placement:** Visibility-graph paths hug obstacle corners at exact DRC minimum clearance (zero margin, arbitrary non-45° angles unless restricted) and provide no natural open-space interior vertices for placing vias between layers.

### 2.3 Architecture C1 (Hybrid): Octilinear Tile-Expansion (`IntOctagon` Rooms + Portals) + PathFinder / Rip-Up-and-Reroute (No Shove Initially)

- **How it works:** Retains FreeRouting's `IntOctagon` maximal free-space room expansion (`CompleteFreeSpaceExpansionRoom`) and `ExpansionDoor` portal A\*, **but omits recursive `ShoveTraceAlgo`**. Instead, congestion is resolved using PathFinder-style rip-up-and-reroute (allowing controlled overlap through existing non-locked trace rooms at an escalating history + present congestion cost, then ripping up and rerouting conflicting nets until 0 conflicts), followed by a post-route geometry cleanup and trace-centering pass verified by `pcb_core::distance`.
- **Evaluation against `pcb-router-rs`:**
  - **Pros:** Eliminates the hardest ~50% of FreeRouting's complexity (recursive shove) while retaining its $O(1)$ open-corridor room-jumping advantage; exact `i64` `IntOctagon` arithmetic is zero-`unsafe` and deterministic; naturally supports off-grid pad centers and continuous via placement inside rooms.
  - **Cons:** Room construction and portal splitting (`CompleteFreeSpaceExpansionRoom` + `ExpansionDoor` sectioning + `DrillPageArray`) is still a substantial custom geometric subsystem (~3,000–5,000 LOC); handling PathFinder *overlapping* foreign traces inside free-space rooms requires either soft-obstacle rooms (rooms that record which foreign traces they overlap) or FreeRouting-style pure rip-up-and-reroute without negotiated overlap; variable trace widths still require per-width clearance inflation during room clipping.

### 2.4 Architecture C2 (Hybrid): Implicit Obstacle-Derived Connection Graph (Non-Uniform Continuous A\*) + PathFinder (No Shove Initially)

- **Primary sources:** Cong, Fang & Khoo (1998–2001) *Iroute* / *DUNE* (implicit connection graph / non-uniform gridless routing over obstacle-derived horizontal/vertical/45° tracks); McMurchie & Ebeling (1995) *PathFinder*.
- **How it works:**
  1. **Continuous obstacle database (single source of truth):** Store static obstacles (pads, keepouts, outline/cutouts, `RouteSeed::locked_*`, `plane_trunks`) in `pcb_core::spatial::AabbTree` (built once in `O(N log N)`), and dynamic routed tracks/vias in a per-layer dynamic R-tree (or spatial hash + AABB index). **No pre-inflated polygon unions and no per-clearance-class tree duplication.**
  2. **Implicit sparse non-uniform routing graph:** Instead of a uniform `0.25 mm` grid (`1.87M` cells on `combined_unit`), derive candidate coordinates / escape rails directly from geometry:
     - Exact pad centers and pad escape points (eliminating grid quantization and making off-grid pads first-class).
     - Obstacle clearance-boundary rails (tangent/offset lines at `obstacle_extent + half_width + clearance` around pads, keepouts, cutouts, and routed segments) plus coarse open-space Steiner rails (e.g., `1.0–2.0 mm` pitch only in empty areas, or adaptive subdivision when a ray hits an obstacle).
     - On-the-fly ray/segment casting: from any search vertex, A\* can leap directly along H/V/45° rays to the next obstacle clearance boundary, target projection, or via candidate, querying the spatial index in $O(\log N + k)$ and verifying exact legality with `pcb_core::distance`!
  3. **PathFinder negotiated congestion:** During A\*, crossing a non-locked foreign track/via is allowed with `base_cost + (hist_cost + present_cost)` (tracked per conflicting obstacle/segment ID rather than per grid cell!). Nets with remaining exact-geometry conflicts are ripped up and rerouted in deterministic order until 0 conflicts remain.
  4. **Post-route continuous cleanup & relaxation:** Collinear merging, jog/corner smoothing, via minimization, and local 1D trace centering/spreading (pushing tracks halfway between their left/right clearance neighbors using `pcb_core::distance` — giving 80% of push-and-shove's margin/centering benefit at ~10% of the complexity, with optional shove added in a future phase if needed).
- **Evaluation against `pcb-router-rs`:**
  - **Pros:**
    - **Zero DRC drift by construction:** Every candidate segment and via is checked directly against `pcb_core::distance` (the exact same continuous primitives `pcb-drc` uses), handling rotated/oval/roundrect pads, non-rectangular cutouts, and polygonal keepouts with **zero** octagonal over-approximation error.
    - **Native variable-width & Neckdown support:** Because the spatial index stores *un-inflated* raw geometry, querying for a `0.8 mm` power net vs. a `0.25 mm` signal net or a necked pad-entry stub simply passes `half_width + clearance` as the query AABB expansion radius!
    - **Tiny memory footprint & fast scaling:** Memory is $O(\text{pads} + \text{segments} + \text{vias})$ (hundreds of KB to a few MB on `combined_unit`, vs. tens of MB for `1.87M`-cell dense grids), and open-space leaps traverse 100 mm Eurorack runs in a handful of A\* expansions instead of 400 grid steps.
    - **Clean `SeededRouter` integration:** `locked_tracks`, `locked_vias`, and `plane_trunks` drop straight into the static `AabbTree`; `existing_tracks`/`existing_vias` drop into the dynamic index with `ripupable = seed.allow_ripup`.
    - **Moderate, staged implementation complexity:** Much simpler to build, test, and mutation-test (`cargo-mutants`) than `IntOctagon` room splitting or recursive `ShoveTraceAlgo`, while leaving a clean seam to add local shove or geometric relaxation later.
  - **Cons:**
    - **Escape-rail / waypoint completeness:** If a narrow diagonal or staggered channel between two pads doesn't align with an H/V/45° escape rail, naive static rails can miss a legal corridor unless the search dynamically injects local clearance-hugging detour vertices (similar to `PNS::WALKAROUND` / obstacle-boundary tangent steps) when a ray is blocked.
    - **Per-segment exact distance checks in A\* hot loop:** Calling `pcb_core::distance` on every A\* edge expansion is heavier per-pop than an `O(1)` grid array lookup; performance relies on keeping the graph sparse (10×–50× fewer pops than `pcb-router-grid`), cheap AABB pre-filtering, and caching segment clearance checks per iteration.

### 2.5 Architecture Comparison Matrix (Against `pcb-router-rs` Fixture Profile)

| Criterion | A: FreeRouting (Tile-Expansion + Shove) | B: Explicit Visibility Graph + Minkowski | C1: `IntOctagon` Tile-Expansion + PathFinder (No Shove) | C2: Implicit Connection Graph + Continuous A\* + PathFinder |
| :--- | :--- | :--- | :--- | :--- |
| **Large-board solve time (`combined_unit` 270×108mm, 4L, 312 nets)** | Fast open-space traversal; shove cascades can stall in dense 2L clusters | **Poor** ($O(N^2)$ graph rebuild per net/rip-up) | Fast open-space traversal; room rebuild cost on rip-up | Fast if graph stays sparse (10×–50× fewer pops than grid) + fast AABB pre-filter |
| **Memory footprint (`combined_unit`)** | Low–Medium (`O(rooms + items)`) | **Very High** ($O(N^2)$ edges) | Low–Medium (`O(rooms + items)`) | **Very Low** (`O(pads + segments + vias)`, ~1–5 MB) |
| **Exact `pcb-drc` legality (rotated/oval pads, arcs, cutouts)** | Approximate (`IntOctagon` ~8% over-approx; needs exact check) | Exact only if arc/capsule Minkowski sums are exact | Approximate (`IntOctagon`; needs exact fallback) | **Exact** (queries `pcb_core::distance` directly) |
| **Variable widths (`0.25`/`0.5`/`0.8` mm) & Neckdown (ADR-0014)** | Hard (per-clearance-class search trees / room invalidation) | Hard (re-inflate Minkowski sums per width) | Medium (re-clip rooms per width) | **Natural** (query-time AABB expansion by `w/2 + clr`) |
| **`SeededRouter` / ADR-0012 (`i_overlay`-free)** | Yes (custom `IntOctagon`) | **No** (needs polygon boolean engine) | Yes (custom `IntOctagon`) | **Yes** (reuses `pcb_core::spatial` + `distance`) |
| **Determinism & `Send + Sync`** | Achievable with sorted IDs | Achievable | Achievable with sorted room/door IDs | **Straightforward** (sorted obstacle IDs, integer coords) |
| **Implementation complexity & `cargo-mutants` surface** | **Very High** (~10k–20k LOC; recursive shove edge cases) | High (exact Minkowski + visibility maintenance) | **High** (~3k–5k LOC; room splitting & door sectioning) | **Moderate** (~1.5k–3k LOC; modular ray/walkaround + PathFinder) |

---

## 3. Candidate Rust Spatial & Geometry Crates

All versions, download counts, licenses, MSRVs, and dependency lists were queried directly from the crates.io API and upstream GitHub source on `2026-12-26`.

### 3.1 Candidate Comparison Matrix

| Crate | Version (Updated) | Downloads (Total / 90d) | License | MSRV | `i64` Support | Own `unsafe` | Transitive `unsafe` | Normal Dependencies | ADR-0013 Tier 1 Fit |
| :--- | :--- | ---: | :--- | :---: | :---: | :---: | :---: | :--- | :--- |
| **`pcb_core::spatial::AabbTree`** *(in-repo)* | workspace | — | `Apache-2.0` | `2024` | **Native `Nm(i64)`** | **None** (`forbid`) | **None** | *(zero)* | **Exact fit** (static BVH only) |
| **In-repo dynamic R-tree** *(custom ~300 LOC)* | workspace | — | `Apache-2.0` | `2024` | **Native `Nm(i64)`** (`i128` area) | **None** (`forbid`) | **None** | *(zero, or `rustc-hash`)* | **Exact fit** (dynamic + zero overflow) |
| **`rstar`** | `0.14.0` (2026-11-01) | 68.9M / 23.5M | `MIT OR Apache-2.0` | `1.90` | **Yes** *(overflow caveat!)* | **None** (`forbid`) | **Yes** (`smallvec`, `heapless`) | `heapless`, `num-traits`, `ordered-float`, `smallvec` | **Caveat** (transitive `unsafe` violates Tier 1; OK if Tier 2) |
| **`spade`** | `2.15.1` (2026-03-24) | 28.7M / 8.8M | `MIT OR Apache-2.0` | — | **No** (`f32`/`f64` only) | **None** (`forbid`) | **Yes** (`hashbrown`, `smallvec`) | `hashbrown`, `num-traits`, `robust`, `smallvec` | **No** (float-only; for `pcb-router-topo`) |
| **`static_aabb2d_index`** | `2.1.0` (2026-08-08) | 443k / 287k | `MIT OR Apache-2.0` | `1.86` | Yes (`IndexableNum`) | Opt-in feature | None (default) | `num-traits` | **Redundant** (static-only; `AabbTree` exists) |
| **`geo`** | `0.34.0` (2026-11-30) | 30.0M / 7.0M | `MIT OR Apache-2.0` | `1.90` | **No** (`f32`/`f64` algos) | Via deps | **Yes** (`i_overlay`, `rstar`, etc.) | 12+ crates incl. `i_overlay`, `rstar`, `thiserror` | **No** (violates ADR-0012 & Tier 1) |
| **`parry2d-f64`** | `0.31.1` (2026-09-18) | 1.06M / 293k | `Apache-2.0` | — | **No** (`f64` only) | Yes | **Yes** (`smallvec`, `arrayvec`, etc.) | 14+ crates incl. `glamx`, `simba`, `num-derive`, `thiserror` | **No** (float-only, proc-macros, duplicates `pcb-core`) |
| **`i_overlay`** | `9.5.0` (2026-12-24) | 16.6M / 7.8M | `MIT OR Apache-2.0` | `1.88` | **Native `i64`** (`i128` wide) | Yes (13 files) | Yes | `i_float`, `i_key_sort`, `i_shape`, `i_tree` | **Excluded** by ADR-0012 (`SeededRouter` boundary) |
| **`robust`** | `1.2.0` (2025-05-10) | 36.1M / 11.4M | `MIT OR Apache-2.0` | — | **No** (`f64` predicates) | None | None | *(zero)* | **Unnecessary** (`pcb_core::geom::orient2d` is exact `i128`) |

### 3.2 Deep-Dive Crate Findings

#### `rstar` (`0.14.0`) — Primary External Spatial Index Candidate
- **Source:** [georust/rstar](https://github.com/georust/rstar) (`rstar/src/lib.rs`, `rstar/src/point.rs`, `rstar/src/aabb.rs`).
- **Strengths:** Battle-tested, `#![forbid(unsafe_code)]`, `no_std`, supports dynamic `insert` / `remove`, `bulk_load` (OMT packing), `locate_in_envelope_intersecting`, and `nearest_neighbor_iter`. `RTreeNum` is implemented for `i64`.
- **Two verified primary-source caveats:**
  1. **`i64` arithmetic overflow hazard (`rstar/src/aabb.rs:194-229`):**
     - `AABB::area(&self)` computes `diag.fold(one, |acc, cur| max_inline(cur, zero) * acc)` using unchecked `*`.
     - `AABB::min_max_dist_2(&self, point)` computes `max = max * max; min = min * min;` using unchecked `*`.
     - On `combined_unit` (`270 × 108 mm = 2.7×10^8 × 1.08×10^8 nm`), `dx * dy = 2.916×10^16 < i64::MAX (9.22×10^18)` and `dx^2 + dy^2 = 8.46×10^16`, so current Eurorack fixtures do not overflow. However, any board or KiCad sheet coordinate span exceeding `~2.14 m` (`2.147×10^9 nm` for `min_max_dist_2`, `3.037×10^9 nm` for `area`) will **panic with integer overflow** in `cargo test` (`profile.test` keeps overflow checks enabled in `Cargo.toml:58`). Wrapping coordinates in an `i128` point (`[i128; 2]`) eliminates overflow at 2× AABB memory cost, or coordinates can be shifted/scaled to µm (`i64`) solely inside the R-tree envelope with exact `Nm` refinement.
  2. **ADR-0013 Tier 1 `unsafe` boundary:** ADR-0013 places router crates (`pcb-router-grid`) in **Tier 1** ("Zero proc-macros, zero heavy transitive graphs, and zero `unsafe` in runtime dependencies"). While `rstar` itself has `#![forbid(unsafe_code)]`, its unconditional normal dependencies `smallvec` and `heapless` contain internal `unsafe`. Adopting `rstar` therefore requires either (a) classifying `pcb-router-shape` as Tier 2 (like `pcb-pour`) with a narrow ADR-0013 exception, or (b) writing a clean ~300-line zero-`unsafe` dynamic R-tree / spatial-hash index in-repo using `i128` area/margin math (which also eliminates the `i64` overflow hazard and keeps zero external dependencies beyond `rustc-hash`).

#### `spade` (`2.15.1`) — Disqualified for `i64` Shape Routing (Reserve for `pcb-router-topo`)
- **Source:** [Stoeoef/spade](https://github.com/Stoeoef/spade) (`src/lib.rs`, `src/point.rs:12-20`).
- `pub trait SpadeNum: Num + PartialOrd + Into<f64> + From<f32> + Copy + Signed + core::fmt::Debug`. Because `i64` does not implement `Into<f64>` or `From<f32>`, `spade` is strictly `f32`/`f64` (backed by `robust` Shewchuk predicates). Excellent future fit for `pcb-router-topo` (CDT topological / rubber-band routing), not for `pcb-router-shape`.

#### `geo` (`0.34.0`) & `parry2d-f64` (`0.31.1`) — Disqualified
- Both operate exclusively in floating-point for geometric algorithms, bring large transitive dependency graphs (including proc-macros `thiserror` / `num-derive` and `i_overlay` in `geo`), violate ADR-0012 and ADR-0013 Tier 1, and duplicate exact `i64` distance/margin primitives already implemented and shared with `pcb-drc` in `crates/pcb-core/src/distance/`.

#### `pcb_core::spatial::AabbTree` + Custom Zero-`unsafe` Dynamic Spatial Index
- `crates/pcb-core/src/spatial.rs` already implements a static flat 2D BVH (`AabbTree`) and `IndexedPolygon` / `IndexedFilledPolygon` in safe Rust with zero dependencies, zero per-query heap allocations (fixed 64-entry stack), and native `Nm(i64)` `Rect`s.
- For a shape-based router, **static obstacles** (pads, keepouts, board outline/cutouts, `RouteSeed::locked_*`, `plane_trunks`) are immutable throughout a routing run and fit `AabbTree` with zero overhead.
- Only **dynamic routed segments and vias** (typically `1,000–6,000` items total across all layers on `combined_unit`) need incremental insert/remove during rip-up-and-reroute. At `N ≈ 500–2,000` dynamic items per layer, either:
  - A **2D uniform coarse spatial hash / bin grid** (e.g., `2–4 mm` bins → `~135 × 54 = 7,290` tiny `Vec<u32>` buckets per layer on `combined_unit`, `O(1)` insert/remove by segment AABB, zero `unsafe`, zero tree rebalancing, trivially deterministic), **or**
  - A **compact in-repo dynamic R-tree** (~300 LOC, flat `Vec<Node>` arena, `i128` area enlargement, zero `unsafe`, zero external deps)
  delivers sub-microsecond AABB queries while strictly obeying ADR-0013 Tier 1 and eliminating all `i64` overflow risks.

---

## 4. Concrete Trade-Offs & Recommendations for Map #167

To lock the core algorithm decision in Map [#167](https://github.com/domesticmouse/pcb-router-rs/issues/167) with minimal risk:

1. **Recommended Core Algorithm: Hybrid C2 (Implicit Obstacle-Derived Connection Graph + Continuous Octilinear A\* + PathFinder Negotiated Congestion)**, with **Hybrid C1 (`IntOctagon` Tile-Expansion + PathFinder, no shove)** as the runner-up if prototyping shows implicit escape-rail / walkaround detours struggle in dense 2L channels (`drum_sequencer`).
   - **Why C2 first:** It directly reuses `pcb_core::distance` (guaranteeing exact continuous DRC parity with `pcb-drc` on rotated/oval pads, cutouts, and keepouts), handles variable trace widths (`0.25`/`0.5`/`0.8` mm) and stub-only **Neckdown** (ADR-0014) natively at query time without per-width spatial trees, decouples cleanly from `i_overlay` (ADR-0012), and keeps memory at `O(items)` instead of `O(board_area / pitch^2)`.
   - **Defer recursive push-and-shove (`ShoveTraceAlgo`):** Use PathFinder negotiated congestion + rip-up-and-reroute for convergence, paired with a bounded post-route **trace-centering / geometric relaxation** pass for DRC margin. Recursive push-and-shove can be evaluated as a later optimization only if rip-up-and-reroute cannot reach 100% completion on `drum_sequencer` or `combined_unit`.
2. **Recommended Spatial Index Strategy:**
   - Use **`pcb_core::spatial::AabbTree`** for all static board geometry (pads, keepouts, cutouts, `RouteSeed::locked_*`, `plane_trunks`).
   - Use a **zero-`unsafe` in-repo dynamic spatial index** (coarse spatial bin grid or ~300-LOC flat-arena R-tree with `i128` area math) for dynamic per-layer routed tracks and vias, keeping `pcb-router-shape` strictly **ADR-0013 Tier 1** (`pcb-core` + `rustc-hash` only, zero external `unsafe`, zero `i64` overflow hazard, fast `cargo-mutants` builds).
   - If a full R*-tree with nearest-neighbor queries is later needed, `rstar` `0.14.0` is the sole viable external candidate — gated on an ADR-0013 Tier 2 classification (due to `smallvec`/`heapless` internal `unsafe`) and `i128` or scaled coordinates to prevent `aabb.rs` multiplication overflow.
3. **Suggested Next Validation Step (Prototype Ticket):** Before locking between C2 (implicit obstacle-derived connection graph + local walkaround) and C1 (`IntOctagon` tile-expansion), prototype the core continuous A\* + spatial query + walkaround/portal step on `drum_sequencer` (densest 2L fixture, 188 nets) and `combined_unit` (largest 4L fixture, 312 nets) to measure A\* pop count, per-pop `pcb_core::distance` cost, and memory vs. `pcb-router-grid`.
