# Research: Exact Integer Polygon Boolean and Offset Crates for PCB Pour Filling

**Date:** 2026-12-25
**Ticket:** [#109](https://github.com/domesticmouse/pcb-router-rs/issues/109) (`wayfinder:research`)
**Map:** [#107](https://github.com/domesticmouse/pcb-router-rs/issues/107) (Copper pours, ground stitching, and 4-layer plane/power handling)
**Blocks:** [#111](https://github.com/domesticmouse/pcb-router-rs/issues/111) (In-repo pour filler geometry, thermal reliefs, and island removal)

**Primary sources audited:**
- Workspace policy & geometry: `Cargo.toml`, `README.md`, `GLOSSARY.md`, `crates/pcb-core/src/units.rs`, `crates/pcb-core/src/geom.rs`, `crates/pcb-core/src/solution.rs`, `crates/pcb-drc/src/zones.rs`, `crates/pcb-svg/src/lib.rs`, `docs/research/kicad-filled-zones.md`
- `i_overlay` `9.5.0` & companion crates (`i_float` `5.1.0`, `i_shape` `5.0.0`, `i_triangle` `0.54.0`): [iShape-Rust/iOverlay](https://github.com/iShape-Rust/iOverlay) (`iOverlay/Cargo.toml`, `iOverlay/src/lib.rs`, `iOverlay/src/core/integer.rs`, `iOverlay/src/core/overlay.rs`, `iOverlay/src/core/extract.rs`, `iOverlay/src/mesh/int/mod.rs`, `iOverlay/src/mesh/int/style.rs`, `iOverlay/src/mesh/int/arc.rs`, `iOverlay/src/mesh/int/bounds.rs`, `iOverlay/src/mesh/int/outline/offset.rs`, `iOverlay/src/mesh/int/stroke/offset.rs`), [iShape-Rust/i_shape](https://github.com/iShape-Rust/i_shape) (`src/int/shape.rs`), and crates.io API
- `clipper2-rust` `2.0.4`: [larsbrubaker/clipper2-rust](https://github.com/larsbrubaker/clipper2-rust) (`Cargo.toml`, `README.md`, `src/lib.rs`, `src/core.rs`, `src/offset.rs`, `src/engine_public.rs`) and crates.io API
- `geo` `0.34.0`: [georust/geo](https://github.com/georust/geo) (`geo/Cargo.toml`, `geo/src/algorithm/bool_ops/mod.rs`, `geo/src/algorithm/bool_ops/i_overlay_integration.rs`, `geo/src/algorithm/buffer.rs`) and crates.io API
- `cavalier_contours` `0.9.0`: [jbuckmccready/cavalier_contours](https://github.com/jbuckmccready/cavalier_contours) (`cavalier_contours/Cargo.toml`, `cavalier_contours/src/lib.rs`) and crates.io API
- C++ FFI & legacy alternatives: `clipper2` `0.6.1` ([tirithen/clipper2](https://github.com/tirithen/clipper2), `Cargo.toml`), `clipper2c-sys` `0.2.1`, `geo-clipper` `0.9.0`, `geo-booleanop` `0.3.2` (crates.io API)

---

## Executive Summary

For an in-repo PCB copper pour filler operating on `pcb-core`'s canonical `Nm(i64)` nanometer coordinates under `[workspace.lints.rust] unsafe_code = "forbid"`, **two pure-Rust crates meet every geometric requirement** — exact `i64` integer coordinates, multi-polygon boolean operations with holes, and polygon offsetting/erosion — while every other surveyed alternative either drops to floating-point (`geo`, `cavalier_contours`, `geo-booleanop`) or requires C++ FFI (`clipper2` / `clipper2c-sys`, `geo-clipper`):

1. **Recommended primary choice: `i_overlay` `9.5.0`** (`MIT OR Apache-2.0`, Rust edition 2024, MSRV `1.88`, `16.45M` downloads).
   - **Native `i64` engine** (`OverlayInt` for `i16`/`i32`/`i64`), supporting coordinates in `[-2^62, 2^62 - 1]` (`±4.61 × 10^18 nm` ≈ `±4.61 million km`), eliminating the `i32` overflow hazard (`±1.07 m` in `Nm`).
   - **Deterministic integer offsetting & stroking** (`IntOutlineOffset` + `IntStrokeOffset` with `MathMode::Integer`): supports positive inflation (clearance halos), negative erosion (`min_thickness` / neck pruning and board-edge inset), open-polyline stroking (track clearance capsules with round/octilinear caps), and `Bevel`/`Miter`/`Round(ArcOptions)` joins.
   - Already approved in `README.md`'s Dependency Policy, powers `georust/geo`, and supports buffer reuse (`outline_into`, `stroke_into`) plus optional `rayon` multithreading (`allow_multithreading`).
   - **Trade-off:** Uses internal `unsafe` (`get_unchecked` / `transmute`) in 13 source files for hot-path indexing. This does **not** violate `pcb-router-rs`'s `[workspace.lints.rust] unsafe_code = "forbid"` (which governs workspace crates, not transitive dependencies).
2. **Strong runner-up / fallback: `clipper2-rust` `2.0.4`** (`BSL-1.0`, Rust edition 2021, MSRV `1.77`, `789k` downloads).
   - **Pure Rust with `#![forbid(unsafe_code)]`** at `src/lib.rs:1`, native `i64` (`MAX_COORD = 2^61 - 1` ≈ `±2.30 million km`), full `Clipper64` / `PolyTree64` / `ClipperOffset`, and path-for-path parity with KiCad's own Clipper2 C++ 3.0.0 engine across 14,911 test cases at `1.00×` median C++ speed.
   - **Trade-off:** `BSL-1.0` license (permissive and Apache-2.0 compatible, though outside the `MIT OR Apache-2.0` norm), younger crate with a smaller maintainer base, and `ClipperOffset` normal/arc math uses `f64` internally (requiring default IEEE-754 rounding mode) before rounding to `i64`.
3. **Hole-representation gap to resolve in #110/#111:** Neither `i_overlay` (`IntShapes<i64>` = outer CCW + hole CW rings) nor `clipper2-rust` (`PolyTree64`) emits KiCad-style **Keyhole Seams** natively, whereas `pcb-core::Polygon` is currently a single vertex ring (`vertices: Vec<Point>`). Integration requires either (a) extending `FilledZone` / `Polygon` to carry explicit `holes` (cleanest for DRC and SVG `<path fill-rule="evenodd">`) or (b) adding a small (~100-line) rightmost-vertex keyhole-seam bridge fracturer in the pour filler crate to emit single-ring `Polygon`s compatible with existing `pcb-core`, `pcb-drc`, and `pcb-svg`.

---

## 1. PCB Pour-Filling Requirements

From `Cargo.toml`, `README.md`, `GLOSSARY.md`, `crates/pcb-core/src/`, and `docs/research/kicad-filled-zones.md`, an in-repo pour filler must satisfy six concrete constraints:

| Requirement | Concrete Specification in `pcb-router-rs` |
| :--- | :--- |
| **Coordinate precision & range** | Canonical `Nm(i64)` (`1 mm = 1_000_000 nm`, `crates/pcb-core/src/units.rs:21`). A 300 mm board shifted by a KiCad sheet origin (e.g. `150–450 mm`) spans `4.5 × 10^8 nm`. In an `i32` engine limited to `±2^30` (`±1.07 m`), large boards/panels or clearance-expanded coordinates risk silent overflow. **`i64` support is required.** |
| **Boolean operations** | Multi-polygon `Union`, `Difference`, and `Intersection` with arbitrary holes: `(ZoneOutline ∩ Inset(BoardSubstrate)) \ Union(ForeignTrackHalos, ForeignPadHalos, ForeignViaHalos, Keepouts, HigherPriorityPours)`, plus unioning thermal-relief spokes. |
| **Offsetting & stroking** | (1) Outward inflation of foreign pads, vias, and keepouts by `effective_clearance`; (2) open-polyline stroking of foreign tracks (`width + 2 * clearance`, round or octilinear caps); (3) inward erosion of **Board Substrate** by `edge_clearance` and inward-then-outward morphological opening (`erode(min_thickness/2)` → `dilate(min_thickness/2)`) to prune narrow necks/slivers. |
| **Hole representation** | `pcb-core::Polygon` (`crates/pcb-core/src/geom.rs:206-208`) is currently a single ring `Vec<Point>`; KiCad imports use **Keyhole Seams** (`GLOSSARY.md`). The pour filler must cleanly map outer + hole rings either to an explicit hole-aware type or to Keyhole Seams. |
| **Safety & dependency hygiene** | `[workspace.lints.rust] unsafe_code = "forbid"` (`Cargo.toml:23`), `pcb-core` kept minimal (`README.md` Dependency Policy — pour geometry crate lives outside `pcb-core`), pure Rust strongly preferred for cross-platform CI and future PyO3 (`pcb-py`) wheels. |
| **Scale & performance** | Real fixtures reach `54,471–65,983` vertices per pour polygon (`combined_unit`, `drum_sequencer`, `docs/research/kicad-filled-zones.md:45`). Pour filling must run in milliseconds per layer so iterative route → pour → stitch workflows remain fast. |

---

## 2. Candidate Comparison Matrix

All version numbers, download counts, licenses, and MSRVs were queried directly from crates.io and upstream repositories on `2026-12-25`.

| Crate | Latest Version (Updated) | Downloads (Total / 90d) | License | MSRV | Pure Rust | Internal `unsafe` | Exact `i64` Engine | Safe Coord Range (in `Nm`) | Boolean Ops | Offset / Erosion / Stroke | Hole Output |
| :--- | :--- | ---: | :--- | :--- | :---: | :---: | :---: | :--- | :---: | :---: | :--- |
| **`i_overlay`** | `9.5.0` (2026-12-24) | 16.45M / 7.73M | `MIT OR Apache-2.0` | `1.88` | Yes | Yes (13 files) | **Yes** (`i16`/`i32`/`i64`) | `±4.61 × 10^18` (`±4.61M km`) | Yes | **Yes** (int & float) | `IntShapes<i64>` (outer + holes) |
| **`clipper2-rust`** | `2.0.4` (2026-12-17) | 789k / 717k | `BSL-1.0` | `1.77` | Yes | **None** (`forbid`) | **Yes** (`Point64`) | `±2.30 × 10^18` (`±2.30M km`) | Yes | **Yes** (`f64` normals → `i64`) | `Paths64` / `PolyTree64` |
| **`geo`** | `0.34.0` (2026-11-30) | 29.91M / 6.94M | `MIT OR Apache-2.0` | `1.90` | Yes | Via `i_overlay` | **No** (`f32`/`f64` only) | Float (`FloatOverlay`) | Yes (wraps `i_overlay`) | Yes (wraps `i_overlay`) | `MultiPolygon<f64>` |
| **`cavalier_contours`** | `0.9.0` (2026-08-20) | 303k / 234k | `MIT OR Apache-2.0` | `1.88` | Yes | **None** (`forbid`*) | **No** (`f32`/`f64` only) | Float (`FuzzyEq`) | Yes | Yes (arc/bulge) | `Shape` (CCW + CW) |
| **`clipper2`** (`clipper2c-sys`) | `0.6.1` / `0.2.1` (2026-11-12) | 443k / 53k (`-sys`) | `MIT OR Apache-2.0` | `1.85` | **No** (C++ FFI) | Yes (FFI) | Yes (C++ `int64_t`) | `±2.30 × 10^18` | Yes | Yes | `Paths` / `PolyTree` |
| **`geo-clipper`** | `0.9.0` (2025-02-08) | 1.28M / 357k | `ISC` | — | **No** (C++1 FFI) | Yes (FFI) | No (`f64` scaled) | Float-scaled | Yes | Yes | `MultiPolygon<f64>` |
| **`geo-booleanop`** | `0.3.2` (2020-06-27) | 155k / 32k | `MIT` | — | Yes | No | **No** (`f64` only) | Float | Yes | **No** | `MultiPolygon<f64>` |

*\* `cavalier_contours` sets `#![forbid(unsafe_code)]` in `src/lib.rs`, with an opt-in `unsafe_optimizations` Cargo feature forwarding to `static_aabb2d_index`.*

---

## 3. Deep-Dive Evaluation of Primary Candidates

### 3.1 `i_overlay` (`9.5.0`) + `i_float` (`5.1.0`) / `i_shape` (`5.0.0`)

- **Source:** [iShape-Rust/iOverlay](https://github.com/iShape-Rust/iOverlay) (Nail Sharipov). Companion crates `i_float` (`MIT`) and `i_shape` (`MIT`) are pulled automatically as dependencies of `i_overlay` (`iOverlay/Cargo.toml`).
- **Exact `i64` coordinate range (`iOverlay/src/core/integer.rs`):**
  - `OverlayInt` is sealed and implemented for `i16`, `i32`, and `i64`.
  - Every `x` and `y` coordinate across all inputs must stay within `-2^(N - 2)..=2^(N - 2) - 1`:
    - `i32`: `[-1_073_741_824, 1_073_741_823]` (`±1.07 m` in `Nm`) — **too tight** for multi-board panels or KiCad sheet coordinates with large clearance/keepout bounds.
    - `i64`: `[-4_611_686_018_427_387_904, 4_611_686_018_427_387_903]` (`±4.61 × 10^18 nm` ≈ `±4.61 million km`).
  - Intermediate products use `I::Wide` (`i128` for `i64`) so `2 * D^2 < 2^(2*N - 1)` never overflows, and intersection numerators use extended-width arithmetic.
  - Integer bounds are **not** checked automatically during boolean/mesh construction; callers can invoke `validate_outline(&style)` or `validate_stroke(&style)` (`iOverlay/src/mesh/int/outline/offset.rs`, `stroke/offset.rs`) to run a conservative pre-check returning `Result<(), IntOutlineError>`.
- **Boolean operations (`iOverlay/src/core/overlay.rs`):**
  - Supports `OverlayRule::{Subject, Clip, Intersect, Union, Difference, InverseDifference, Xor}` and `FillRule::{EvenOdd, NonZero, Positive, Negative}`.
  - `IntOverlayOptions<U>` includes:
    - `min_output_area: U` — built-in tiny-sliver area pruning during extraction!
    - `output_direction: ContourDirection` (default outer CCW, hole CW).
    - `preserve_input_collinear` / `preserve_output_collinear`.
    - `ogc: bool` — OGC-valid simple polygon extraction (splits pinch points cleanly).
  - Supports reusable `Overlay` and `FlatContoursBuffer` instances to amortize heap allocations across layers/nets.
- **Integer offsetting & stroking (`iOverlay/src/mesh/int/`):**
  - **Polygon offsetting (`IntOutlineOffset<I: OverlayInt>`):** Takes `IntOutlineStyle<I>` with independent `outer_offset: I` and `inner_offset: I` (or symmetric `.offset(I)`). Positive offsets expand outer boundaries and shrink holes; **negative offsets shrink outer boundaries and expand holes** — directly supporting board-edge inset (`-edge_clearance`) and morphological opening (`-min_thickness/2` followed by `+min_thickness/2`) for neck/sliver removal.
  - **Path stroking (`IntStrokeOffset<I: OverlayInt>`):** Takes `IntStrokeStyle<I>` with `width: I`, `start_cap` / `end_cap: IntLineCap<I>` (`Butt`, `Square`, `Round(ArcOptions)`, `Custom(Rc<[IntPoint<I>]>)`), and `join: IntLineJoin` (`Bevel`, `Miter(Angle)`, `Round(ArcOptions)`). Directly converts `pcb_core::Track` centerlines (or multi-segment chains) into exact clearance capsules (`width = track.width + 2 * clearance`) with `Round` caps or 45° octilinear caps (`ArcOptions::MAX_STEP` = 1/8 turn = 45°).
  - **Deterministic integer construction (`MathMode::Integer`):** Unlike `ClipperOffset`, `IntOutlineStyle` and `IntStrokeStyle` default to `MathMode::Integer` (`iOverlay/src/mesh/int/style.rs`), keeping both offset construction and boolean cleanup deterministic across platforms without floating-point rounding drift.
- **Hole representation (`i_shape/src/int/shape.rs`):**
  - `IntContour<T> = Vec<IntPoint<T>>`, `IntShape<T> = Vec<IntContour<T>>` (index `0` = outer CCW boundary, indices `1..` = CW hole boundaries), `IntShapes<T> = Vec<IntShape<T>>`. Also exposes `FlatShapeHierarchy` (`iOverlay/src/core/hierarchy.rs`).
- **`unsafe` audit & workspace policy:**
  - `i_overlay` uses internal `unsafe` in 13 files under `iOverlay/src/` (e.g. `extract.rs` uses `get_unchecked` and `core::mem::transmute` in inner graph-extraction loops).
  - Rust's `[workspace.lints.rust] unsafe_code = "forbid"` applies only to workspace crates, not external crates from crates.io, so depending on `i_overlay` in a pour-filler crate passes `cargo clippy` and `cargo test` without weakening workspace lints.
- **Performance & concurrency:**
  - `no_std` + `alloc` core; optional `allow_multithreading` Cargo feature enables `rayon` parallelism in sweep/sort stages for large polygon sets.
  - Note: `i_triangle` (`0.54.0`, `MIT OR Apache-2.0`) is available in the same ecosystem if triangulation is ever needed (e.g., for GPU/debug rendering or medial-axis/neck heuristics), though pour filling itself only needs `i_overlay`.

### 3.2 `clipper2-rust` (`2.0.4`)

- **Source:** [larsbrubaker/clipper2-rust](https://github.com/larsbrubaker/clipper2-rust) (Lars Brubaker / MatterHackers).
- **Pure Rust & zero `unsafe`:** Declares `#![forbid(unsafe_code)]` at `src/lib.rs:1` with only one core dependency (`num-traits`).
- **Exact `i64` coordinate range (`src/core.rs`):**
  - `Point64` / `Path64` / `Paths64` with `MAX_COORD = i64::MAX >> 2` (`2^61 - 1` ≈ `2.305 × 10^18 nm` ≈ `2.305 million km`).
- **Boolean operations & hole hierarchy (`src/engine_public.rs`):**
  - `Clipper64` supports `Union`, `Intersection`, `Difference`, `Xor` with `FillRule::{EvenOdd, NonZero, Positive, Negative}`, plus `RectClip64`, Minkowski sum/difference, and path simplification.
  - Outputs either flat `Paths64` or an arena-backed `PolyTree64` (`PolyPath64` with `parent: Option<usize>` and `children: Vec<usize>`), explicitly modeling nested outer/hole/island-in-hole hierarchies without stack recursion (tested to 3,000 nested rings on a 128 KiB stack).
- **Offsetting (`src/offset.rs`):**
  - `ClipperOffset` supports `JoinType::{Square, Bevel, Round, Miter}`, `EndType::{Polygon, Joined, Butt, Square, Round}`, positive and negative `delta: f64` (clamped to `MAX_DELTA = 2^61 - 256`), `miter_limit`, `arc_tolerance` (default `offset_radius * 0.002`), and `DeltaCallback64`.
  - **Precision caveat:** `ClipperOffset` computes unit normals and arc steps in `f64` (`get_unit_normal`, `hypot_xy`, `ellipse_point64`) and rounds back to `i64`; `src/lib.rs` documents that the crate requires the default IEEE-754 floating-point environment (round-to-nearest, ties-to-even).
- **KiCad parity & performance (`README.md`):**
  - Ports Clipper2 C++ 3.0.0 (upstream maintained by KiCad lead Seth Hillbrand, powering KiCad's `SHAPE_POLY_SET`), verified path-for-path on 14,911 C++ parity test cases (including 411 cases where it fixes an upstream small-triangle drop bug).
  - Benchmarks on Apple M4 Max across 16 workloads show a **median `1.00×` Rust/C++ runtime ratio** (`0.41×` on open-line offsetting to `1.12×` on `Polygons.txt`).
- **Trade-offs vs. `i_overlay`:**
  - `BSL-1.0` license (permissive and compatible with `Apache-2.0`, though distinct from `MIT OR Apache-2.0`).
  - Younger ecosystem presence (`789k` downloads vs. `i_overlay`'s `16.45M`) and smaller bus factor (one primary maintainer).
  - No `MathMode::Integer` purely integer offset construction (normals/arcs use `f64`), and no built-in `rayon` multithreading feature.

### 3.3 Why Other Alternatives Are Disfavored

- **`geo` (`0.34.0`):** Both `BooleanOps` (`geo/src/algorithm/bool_ops/i_overlay_integration.rs`) and `Buffer` (`geo/src/algorithm/buffer.rs`) are constrained to `BoolOpsNum: GeoFloat + FloatNumber` (`f32`/`f64` only) and simply wrap `i_overlay`'s float API (`FloatOverlay`, `OutlineOffset`, `StrokeOffset`). Using `geo` adds heavy GIS dependencies (`geographiclib-rs`, `geo-types`, `rstar`) while forfeiting `i_overlay`'s exact `i64` integer API.
- **`cavalier_contours` (`0.9.0`):** Pure Rust with `#![forbid(unsafe_code)]`, `MIT OR Apache-2.0`, and first-class arc/bulge polylines for parallel offsetting and booleans. However, it is strictly floating-point (`f32`/`f64` with `FuzzyEq` epsilons), which conflicts with `pcb-router-rs`'s exact `i64` nanometer geometry model and would require float conversion + arc tessellation on every round-trip to `pcb-core`.
- **`clipper2` (`0.6.1`) + `clipper2c-sys` (`0.2.1`) & `geo-clipper` (`0.9.0`):** C++ FFI wrappers (`clipper2c-sys` compiles C++ Clipper2; `geo-clipper` wraps legacy Clipper1 C++ with `f64` scaling). Both introduce C++ build toolchain requirements, FFI `unsafe` boundaries, and cross-compilation friction for `pcb-py` wheels — with no performance advantage over pure-Rust `clipper2-rust` (`1.00×` C++ speed) or `i_overlay`.
- **`geo-booleanop` (`0.3.2`):** Unmaintained since June 2020, `f64`-only Martinez-Rueda implementation, and provides no polygon offsetting.

---

## 4. Hole Representation & Integration with `pcb-core`

A critical architectural finding is the impedance mismatch between boolean engines and `pcb-core`'s current `Polygon` struct:

- **`pcb-core::Polygon`** (`crates/pcb-core/src/geom.rs:206-208`) stores a single vertex ring (`pub vertices: Vec<Point>`), and `FilledZone::polygons` (`crates/pcb-core/src/solution.rs:88`) is `Vec<Polygon>`.
- **KiCad `.kicad_pcb` imports** encode holes inside single-ring polygons via **Keyhole Seams** (`GLOSSARY.md`), which `Polygon::contains_point` (`geom.rs:293-336`), `pcb-drc` (`zones.rs`), and `pcb-svg` (`<polygon points="...">`) already handle cleanly (`docs/research/kicad-filled-zones.md:27`).
- **Both `i_overlay` and `clipper2-rust` emit explicit outer + holes** (`IntShapes<i64>` and `PolyTree64`), not Keyhole Seams.

Ticket [#110](https://github.com/domesticmouse/pcb-router-rs/issues/110) / [#111](https://github.com/domesticmouse/pcb-router-rs/issues/111) should choose between two clean bridging strategies:

| Option | Mechanism | Pros | Cons |
| :--- | :--- | :--- | :--- |
| **A. Explicit holes in `pcb-core`** | Add `holes: Vec<Polygon>` (or a `FilledPolygon { outer: Polygon, holes: Vec<Polygon> }`) to `FilledZone` while still accepting single-ring keyhole imports from KiCad. | Zero synthetic seam edges; cleaner SVG `<path fill-rule="evenodd">`; simpler DRC boundary distance (no opposing seam pairs to skip); direct 1:1 mapping from `IntShapes<i64>`. | Touches `pcb-core`, `pcb-drc` (`IndexedPolygon`), and `pcb-svg` rendering. |
| **B. Keyhole-seam fracturer in pour filler** | Keep `FilledZone::polygons: Vec<Polygon>` unchanged and convert each `IntShape<i64>` (`outer` + `holes`) to a single keyhole ring via standard rightmost-vertex horizontal bridge cuts (~80–120 lines of pure `i64`/`i128` code). | Zero schema changes to `pcb-core`, `pcb-drc`, or `pcb-svg`; matches KiCad's own `SHAPE_POLY_SET::Fracture()` output format. | Adds zero-width opposing seam edges that DRC/SVG must tolerate (though `pcb-drc` and `pcb-svg` already do). |

---

## 5. Recommendation

1. **Adopt `i_overlay` (`9.5.0`)** in a dedicated pour-filler crate (e.g., `crates/pcb-pour`, keeping `pcb-core` minimal per `README.md`'s Dependency Policy), using its **exact `i64` integer engine** (`Overlay<i64>`, `IntOutlineOffset<i64>`, `IntStrokeOffset<i64>`) with `MathMode::Integer`.
2. **Validate `i64` coordinate bounds** at the pour-filler entry point (`validate_outline` / `validate_stroke` or a board-bbox range assertion well inside `±2^62`), and never use `i_overlay`'s `i32` engine for nanometer coordinates.
3. **Keep `clipper2-rust` (`2.0.4`) as the documented fallback** if a future policy requires `#![forbid(unsafe_code)]` across transitive dependencies or bit-for-bit behavioral parity with KiCad's `ClipperOffset`.
4. **Decide hole representation (Option A vs. Option B above) in [#110](https://github.com/domesticmouse/pcb-router-rs/issues/110) / [#111](https://github.com/domesticmouse/pcb-router-rs/issues/111)** before implementing the pour filler.
