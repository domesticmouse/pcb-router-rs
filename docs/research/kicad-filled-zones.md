# Research: KiCad Fixture Filled-Zone Geometry and Clearance Audit

> **Status (historical snapshot):** Audited against commit `31f11db` on 2026-12-23. File paths and line numbers below reflect that commit (`crates/pcb-drc/src/distance.rs` has since moved to `crates/pcb-core/src/distance.rs` and `CODE_REVIEW.md` was removed). Its recommendations landed in [PR #51](https://github.com/domesticmouse/pcb-router-rs/pull/51) (polygon-edge spatial indexing), [PR #53](https://github.com/domesticmouse/pcb-router-rs/pull/53) (filled copper zone DRC, `arc_tolerance_mm = 0.001` default, `FilledZone::clearance`, and `edge_clearance_mm: 0.4` overrides in `fixtures/kicad/manifest.json`), and [ADR-0002](../adr/0002-filled-zone-keepout-overlap-tolerance.md).

**Ticket:** [#14](https://github.com/domesticmouse/pcb-router-rs/issues/14) (`wayfinder:research`)
**Map:** [#11](https://github.com/domesticmouse/pcb-router-rs/issues/11) (Code Review Remediation Plan — `CODE_REVIEW.md` #5c)
**Primary sources audited:**
- All 10 KiCad fixtures in `fixtures/kicad/*.kicad_pcb` (`manifest.json`, lines 1–48; 0 sibling `.kicad_pro` files present)
- `crates/pcb-io/src/kicad.rs` (zone/keepout parsing lines 234–245, 343–425, 520–584, 713–751; arc tessellation lines 156, 282–315, 1249–1338; rule resolution lines 1446–1686)
- `crates/pcb-core/src/solution.rs` (`FilledZone`, `RoutingSolution`, lines 43–60)
- `crates/pcb-core/src/board.rs` (`Keepout`, `ZoneOutline`, `DesignRules`, `Board::effective_clearance`, lines 179–223, 304–318)
- `crates/pcb-core/src/geom.rs` (`Polygon::contains_point`, lines 250–294)
- `crates/pcb-drc/src/lib.rs` (`CLEARANCE_EPS_NM`, `check_drc`, lines 13–15, 112–584)
- `crates/pcb-drc/src/connectivity.rs` (`pad_touches_zone_poly`, `track_touches_zone_poly`, `via_touches_zone_poly`, lines 108–153)
- `crates/pcb-drc/src/distance.rs` (`point_to_polygon_boundary_distance_nm`, `point_to_polygon_distance_nm`, `segment_to_polygon_distance_nm`, `segment_to_board_margin_nm`, lines 293–451)
- `crates/pcb-harness/src/fixtures.rs` (`ReferenceComparison::ref_drc_violations`, lines 51–99, 360)

---

## Executive Summary

Auditing all 10 parsed KiCad fixtures (`1,096` imported `FilledZone`s, `1,384` filled polygons, `545,381` loaded vertices) uncovered **four critical empirical hazards** that filled-copper-zone DRC (`CODE_REVIEW.md` #5c) must account for:

1. **Arc tessellation sagitta causes 15,725 false-positive track-to-zone clearance violations on 8/10 fixtures** under the default `arc_tolerance_mm = 0.01` mm (`crates/pcb-io/src/kicad.rs:156`). All straight `(segment ...)` tracks, pads, vias, and teardrops are 100% clean (`min >= 0.2005 mm`). Tightening `arc_tolerance_mm` to `0.001` mm drops all 15,725 violations to **0** (`arc_min >= 0.2001 mm`), at ~1.7× reference track segment count.
2. **KiCad pours stop flush at keepout boundaries (`d = 0.0000 mm`) with ±1 nm diagonal rounding jitter** on all 85 shared-layer keepouts across the 9 KiCad 10 fixtures. A closed-intersection check (`d == 0`) triggers **85 false positives**; even a zero-tolerance proper edge-crossing check triggers **77 false positives** (every circular 38-vertex jack footprint keepout, `1,286` scissors-crossings with max penetration depth **`1.28 nm`**). True interior overlap (> 2 nm) is **0** across all 10 fixtures.
3. **Unbundled `.kicad_pro` leaves `edge_clearance = 0.500 mm` default** (`crates/pcb-io/src/kicad.rs:1457, 1500–1527`), whereas `drum_sequencer` and `hi_hat` were filled in KiCad to **`0.4005 mm`** from `Edge.Cuts` (2 and 4 polygons `< 0.500 mm`, respectively; all 7 other KiCad 10 boards fill to `0.5005 mm`).
4. **KiCad 10 teardrop zones (`drum_sequencer` only) break a 1:1 `FilledZone` ↔ `ZoneOutline` mapping** (`2` `Board::zones` vs `1,077` `RoutingSolution::zones` = `2` pours + `1,075` teardrops with `(connect_pads yes (clearance 0))`), and **92 teardrop zones share `(net, layer)` with the GND pours**. Meanwhile, single copper-pour polygons reach **65,983 vertices** (`drum_sequencer`) and **54,471 vertices** (`combined_unit`), making naive `O(N_items × N_edges)` DRC loops prohibitively slow (~minutes per fixture without edge spatial indexing).

On the positive side, **`Polygon::contains_point` (`crates/pcb-core/src/geom.rs:252–294`) handles KiCad keyhole/bridge seams cleanly**: 0 false positives on all foreign pad/via centers inside keyhole voids, 100% consistent parity on exact and split seams, and 0 proper self-intersections across all 1,384 polygons.

---

## 1. Per-Fixture Zone, Polygon, and Vertex Counts

All 10 fixtures were loaded via `pcb_io::load_kicad_pcb_file` with `KicadLoadOptions::default()` (`arc_tolerance_mm = 0.01`) and cross-checked against raw `.kicad_pcb` S-expressions (`pcb_io::parse_sexpr`).

- **No sibling `.kicad_pro` files** exist in `fixtures/kicad/`. Because every fixture's minimum track width (`>= 0.25 mm`) and via size (`>= 0.60 / 0.30 mm`) meet or exceed `DesignRules::default()` (`crates/pcb-core/src/board.rs:212–223`), `resolve_design_rules` (`crates/pcb-io/src/kicad.rs:1447–1565`) selects **`RuleSource::Default`** on all 10 fixtures (`trace_width = 0.250 mm`, `clearance = 0.200 mm`, `via_diameter = 0.600 mm`, `via_drill = 0.300 mm`, `edge_clearance = 0.500 mm`).
- `push_dedup_mm` (`crates/pcb-io/src/kicad.rs:1278–1285`, threshold `1e-5 mm = 10 nm`) removes `141,208` near-duplicate vertices across all 10 fixtures (`686,589` raw → `545,381` loaded, −20.6%). Zero polygons fail `Polygon::is_valid` (`vertices.len() >= 3`).

| Fixture | KiCad Ver | Layers | `Board::zones` (`ZoneOutline`) | `Sol::zones` (`FilledZone`) | Pour / Teardrop `FilledZone`s | `filled_polygon`s (Pour / TD) | Raw Vertices | Loaded Vertices (Pour / TD) | Median Verts/Poly | Max Verts/Poly | Keepouts (Board / FP) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `EnvelopeFollower` | 20260206 (10) | 2 | 2 | 2 | 2 / 0 | 6 (6 / 0) | 16,795 | 12,765 (12,765 / 0) | 1,474 | 6,072 | 3 (0 / 3) |
| `combined_unit` | 20260206 (10) | 4 | 4 | 4 | 4 / 0 | 116 (116 / 0) | 288,407 | 226,990 (226,990 / 0) | 247 | 54,471 | 30 (1 / 29) |
| `drum_sequencer` | 20260206 (10) | 2 | 2 | 1,077 | 2 / 1,075 | 1,151 (45 / 1,106) | 176,588 | 146,127 (127,978 / 18,149) | 15 | 65,983 | 17 (1 / 16) |
| `drum_sequencer_riser` | 20260206 (10) | 2 | 2 | 2 | 2 / 0 | 2 (2 / 0) | 7,590 | 5,407 (5,407 / 0) | 2,969 | 2,969 | 1 (1 / 0) |
| `fm_drum` | 20260206 (10) | 2 | 2 | 2 | 2 / 0 | 27 (27 / 0) | 51,401 | 39,847 (39,847 / 0) | 134 | 23,230 | 6 (1 / 5) |
| `hi_hat` | 20260206 (10) | 2 | 2 | 2 | 2 / 0 | 29 (29 / 0) | 43,902 | 34,551 (34,551 / 0) | 304 | 13,263 | 6 (1 / 5) |
| `kick_drum` | 20260206 (10) | 2 | 2 | 2 | 2 / 0 | 16 (16 / 0) | 30,348 | 23,675 (23,675 / 0) | 247 | 12,434 | 5 (1 / 4) |
| `output_mixer_2` | 20260206 (10) | 2 | 2 | 2 | 2 / 0 | 22 (22 / 0) | 35,671 | 27,969 (27,969 / 0) | 82 | 15,249 | 11 (1 / 10) |
| `sample_breakout` | 20240108 (8) | 2 | 1 | 1 | 1 / 0 | 1 (1 / 0) | 4 | 4 (4 / 0) | 4 | 4 | 1 (1 / 0) |
| `snare_drum` | 20260206 (10) | 2 | 2 | 2 | 2 / 0 | 14 (14 / 0) | 35,883 | 28,046 (28,046 / 0) | 247 | 17,039 | 6 (1 / 5) |
| **Total** | — | — | **21** | **1,096** | **21 / 1,075** | **1,384 (278 / 1,106)** | **686,589** | **545,381 (527,232 / 18,149)** | — | **65,983** | **86 (9 / 77)** |

**Key structural facts:**
- Every single copper pour across all 10 fixtures is on net `GND`, with a 4-vertex rectangular outline (`outline_pts = 4`) and explicit `(connect_pads (clearance 0.2))`. There are **zero** multi-net copper pours on the same layer in the current 10 fixtures (the only foreign zone-to-zone pairs occur in `drum_sequencer` between `GND` pours and signal teardrops, or between two signal teardrops).
- **Scale & spatial indexing implication:** `combined_unit` has `226,990` polygon edges (max single polygon `54,471` edges) alongside `19,642` tracks, `1,500+` pads, and hundreds of vias; `drum_sequencer` has a single `B.Cu` polygon with **`65,983` edges**. Naive `O(N_items × N_edges)` scanning (like `segment_to_polygon_distance_nm` in `crates/pcb-drc/src/distance.rs:319–343`) stalls for minutes per fixture; an edge spatial index (e.g., 2D uniform grid or X-sorted interval sweep per polygon) reduces full-board zone checks to seconds in release mode.

---

## 2. Teardrop Zones, Missing Clearance Metadata, and Keyhole/Bridge Seam Polygons

### 2a. KiCad 10 Teardrop Zones vs Pad Teardrop Settings

- **Only 1 of 10 fixtures (`drum_sequencer`) contains generated KiCad 10 teardrop `(zone ...)` objects** (`1,075` zones, `1,106` `filled_polygon`s, `18,149` loaded vertices; e.g., `fixtures/kicad/drum_sequencer.kicad_pcb:136904–136936`).
- Although `fixtures/kicad/manifest.json` mentions `"teardrops"` for `combined_unit`, `fm_drum`, `hi_hat`, `kick_drum`, `output_mixer_2`, and `snare_drum`, those fixtures only contain pad-level `(teardrops ...)` configuration blocks (`368`, `88`, `67`, `83`, `110`, and `75` pads respectively; plus `30` in `drum_sequencer_riser` and `166` in `drum_sequencer`), **not** teardrop `(zone ...)` geometry (`zone_td = 0` on all 9 other fixtures).
- All `1,075` teardrop zones in `drum_sequencer` have identical zone attributes:
  - `(attr (teardrop (type padvia)))`
  - `(connect_pads yes (clearance 0))` — **explicit `0.0 mm` zone clearance**
  - `(min_thickness 0.0254)` (`1 mil`)
  - `(priority 30362)` (or similar high priority), `(fill yes (island_removal_mode 1))`
- **Importer behavior (`crates/pcb-io/src/kicad.rs:372–425`):**
  - `is_teardrop_zone(zone)` (`kicad.rs:713–717`) excludes teardrops from `Board::zones` (`ZoneOutline`) and `metadata.copper_zones_count` (`kicad.rs:373–398`).
  - However, lines `400–424` still emit every teardrop's `filled_polygon`s into `RoutingSolution::zones` (`FilledZone`), and `FilledZone` (`crates/pcb-core/src/solution.rs:45–50`) carries only `(net, layer, polygons)` — **no `is_teardrop` flag, no `clearance` field, and no link back to `ZoneOutline`**.

### 2b. `FilledZone`s Without Matching `Board::zones` Clearance Metadata

- Across all 10 fixtures, **all 21 copper-pour `FilledZone`s** have a unique `(net, layer)` match in `Board::zones` (`multi_outline = 0`, `diff_clr = 0`), and every one has explicit `(connect_pads (clearance 0.2))` (none rely on the `unwrap_or(0.2)` fallback at `kicad.rs:379`).
- In `drum_sequencer`, of the `1,075` teardrop `FilledZone`s:
  - **`983`** have **no matching `(net, layer)` in `Board::zones`** at all.
  - **`92`** are teardrops on `(GND, F.Cu)` or `(GND, B.Cu)` — they **collide on `(net, layer)`** with the 2 GND copper-pour `ZoneOutline`s! If DRC attempted to look up per-zone clearance by `(net, layer)` in `Board::zones`, those 92 teardrops would silently inherit the GND pour's `ZoneOutline::clearance` (`0.2 mm`) while the other 983 teardrops would fall back to `board.effective_clearance`. (In `drum_sequencer` both happen to be `0.2 mm`, but on boards where a GND pour specifies a larger clearance like `0.3–0.5 mm`, `(net, layer)` lookup would misapply the pour clearance to same-net teardrops.)

### 2c. Keepout Zone Metadata Audit

- All `86` keepouts across all 10 fixtures (`9` board-level + `77` footprint-level) have `tracks = not_allowed`, `vias = not_allowed`, and **`copperpour = not_allowed`**.
- None of the 10 fixtures have `copperpour`-only keepouts (which `parse_keepout_zone` at `crates/pcb-io/src/kicad.rs:728–734` would drop because it filters on `!(blocks_tracks || blocks_vias)`), nor `tracks/vias`-only keepouts with `copperpour allowed`.
- Note: `Keepout` (`crates/pcb-core/src/board.rs:181–188`) does not currently store per-item allow/disallow flags (`tracks`, `vias`, `pads`, `copperpour`), though all 86 keepouts in the current fixture set disallow both tracks/vias and copper pours.

### 2d. Keyhole / Bridge Seam Polygons

KiCad's `SHAPE_POLY_SET::Fracture()` converts copper-pour polygons with interior holes (voids around foreign pads, vias, tracks, and keepouts) into a single closed vertex ring by cutting **zero-width bridge seams** from the outer boundary (or an outer hole) through interior copper to each interior hole (e.g., `fixtures/kicad/EnvelopeFollower.kicad_pcb:25317` `(xy 0.5005 113.405515) (xy 25.2995 113.405515)` paired with its exact reverse at line `25330`).

| Fixture | Pour Polys | Polys w/ Dup Vertices | Dup Vertices | Polys w/ Exact Rev Edges `(a,b)/(b,a)` | Exact Rev Edge Pairs | Collinear Antiparallel Overlaps | Near-Seam Pairs (`<= 100 nm`) | Proper Self-Intersections |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `EnvelopeFollower` | 6 | 5 | 212 | 5 | 79 | 82 | 41 | 0 |
| `combined_unit` | 116 | 51 | 4,338 | 50 | 2,109 | 2,110 | 0 | 0 |
| `drum_sequencer` | 45 | 19 | 931 | 19 | 329 | 333 | 231 | 0 |
| `drum_sequencer_riser` | 2 | 2 | 130 | 2 | 55 | 55 | 0 | 0 |
| `fm_drum` | 27 | 8 | 421 | 8 | 156 | 156 | 91 | 0 |
| `hi_hat` | 29 | 14 | 292 | 14 | 101 | 101 | 80 | 0 |
| `kick_drum` | 16 | 8 | 320 | 8 | 122 | 122 | 57 | 0 |
| `output_mixer_2` | 22 | 8 | 365 | 7 | 150 | 150 | 38 | 0 |
| `sample_breakout` | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `snare_drum` | 14 | 7 | 329 | 6 | 113 | 113 | 87 | 0 |
| **Total (Pour)** | **278** | **122** | **7,338** | **119** | **3,214** | **3,222** | **625** | **0** |
| **Total (Teardrop)** | **1,106** | **0** | **0** | **0** | **0** | **0** | **0** | **0** |

**Key seam geometry observations:**
- **9 of 10 fixtures** (every real KiCad 10 board; `119 / 278 = 42.8%` of copper-pour polygons) contain keyhole/bridge seams (`3,214` exact reversed edge pairs). Only the synthetic 4-vertex `sample_breakout` pour and all `1,106` teardrop polygons have zero seams.
- **Split-bridge seams (8 pairs):** `3,222 - 3,214 = 8` collinear antiparallel seam pairs (3 in `EnvelopeFollower`, 1 in `combined_unit`, 4 in `drum_sequencer`) have an intermediate vertex on one side of the bridge (a T-junction along the zero-width cut).
- **1–2 nm adjacent antiparallel edges (`625` pairs, `d = 1.4–2.2 nm`):** Inspecting `fixtures/kicad/EnvelopeFollower.kicad_pcb:27073–27080` shows these occur where a horizontal bridge seam (e.g., `y = 22.950001`) meets a pad-cutout boundary rounded to `y = 22.950000` (1 nm quantization difference in KiCad's 6-decimal mm output).
- **Zero proper self-intersections** occur across all `1,384` loaded polygons.

---

## 3. Behavior of `Polygon::contains_point` on Keyhole Seams and Boundary Points

`Polygon::contains_point` (`crates/pcb-core/src/geom.rs:252–294`) runs a two-stage exact `i128` test over every closed edge `(a, b)`:
1. **Exact boundary check (`geom.rs:270–278`):** `cross == 0` within the edge's axis-aligned bounding box → returns `true` immediately.
2. **Half-open even-odd `+X` ray cast (`geom.rs:280–292`):** `straddles = (ay > py) != (by > py)` with exact `i128` cross-multiplication (`(px - ax) * dy` vs `(py - ay) * (bx - ax)`) → toggles `inside` on each crossing.

### Empirical & Synthetic Verification Results

| Case | Result | Evidence / Mechanism |
|---|---|---|
| **Point on outer boundary, hole boundary, or exact seam edge/vertex** | Returns **`true`** | Exact `cross == 0` boundary check (`geom.rs:270–278`). Verified on `1,198 / 1,198` sampled seam midpoints and `1,198 / 1,198` seam vertices across the 9 KiCad 10 fixtures. |
| **Points `±100 nm` perpendicular to a seam bridge** | Both sides return **`true`** | Verified on `1,198 / 1,198` sampled seams (`both=1,198, one=0, neither=0`). Confirms KiCad keyhole bridges always traverse **interior copper**, never voids, so returning `true` on a seam point is physically exact. |
| **Horizontal `+X` ray crossing a seam bridge (horizontal, diagonal, or split T-vertex)** | **Exact parity preserved** | Horizontal seams have `ay == by == py` (`straddles == false`, 0 toggles). Non-horizontal seams have `(a, b)` and `(b, a)` straddling `py` identically (2 toggles = net 0). Split T-vertex seams toggle once on the long edge and once on whichever half-open sub-edge straddles `py` (2 toggles = net 0). Verified on synthetic horizontal, diagonal, and T-vertex keyhole tests (all 28/28 assertions passed). |
| **Foreign pad & via centers inside keyhole voids across all 10 fixtures** | **0 false positives** | Across all 10 fixtures, `foreign_pad_centers_inside = 0` and `foreign_via_centers_inside = 0` for every foreign pad/via on a shared layer with any filled zone polygon. |
| **Point strictly inside a 2 nm nudged slit** (synthetic `(7..10, 5.000000)` vs `(7..10, 5.000002)`) | Returns **`false`** | Geometrically consistent (a 2 nm open gap is exterior to the polygon ring), though a 1 nm gap has no integer `Nm` point strictly between its two edges. |

### Caveats for Distance / Clearance Functions Using Keyhole Polygons

1. **`point_to_polygon_distance_nm` and `segment_to_polygon_distance_nm` (`crates/pcb-drc/src/distance.rs:311–343`) are SAFE for exterior clearance queries:** They short-circuit to `0.0` via `poly.contains_point` before iterating `poly.edges()`, and for any point/segment strictly outside the copper (including inside a keyhole void), the hole boundary always lies between the query and any interior bridge seam, so interior seam edges cannot distort exterior clearance.
2. **Boundary-only distance (`point_to_polygon_boundary_distance_nm`, `distance.rs:294–308`) is NOT seam-safe for interior points:** Because `poly.edges()` includes interior bridge seams, calling `point_to_polygon_boundary_distance_nm` on a point *inside* a filled zone returns distance to the nearest **interior seam** (potentially `0 nm`), not to the true copper perimeter. Never use `point_to_polygon_boundary_distance_nm` to compute inward thickness or signed interior margin of a `FilledZone` without first filtering out reversed seam edge pairs.
3. **Closed boundary touch (`contains_point == true` on boundary):** Because `contains_point` returns `true` on boundary edges and `segment_to_segment_distance_nm` returns `0.0` for shared boundary edges, any keepout check that tests `polygon_to_keepout_distance_nm == 0` or `contains_point` will treat KiCad's flush keepout cutouts as violations (see Section 4c).

---

## 4. Measured Clearances Across All 10 Fixtures

### 4a. Zone Attributes in `.kicad_pcb` vs Active `Board::rules`

| Fixture | Active `Board::rules` (`RuleSource`) | Copper Pour `(connect_pads (clearance ...))` | Copper Pour `(min_thickness ...)` | `ZoneOutline` Min Edge Margin | Teardrop `(clearance)` / `(min_thickness)` |
|---|---|---|---|---:|---|
| `EnvelopeFollower` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | — |
| `combined_unit` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (4 zones) | `0.25` mm (F/B/In1), `0.2` mm (In2) | `0.4000` mm | — |
| `drum_sequencer` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | `0.0` mm / `0.0254` mm (1,075 zones) |
| `drum_sequencer_riser` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | — |
| `fm_drum` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | — |
| `hi_hat` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | — |
| `kick_drum` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | — |
| `output_mixer_2` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | — |
| `sample_breakout` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (1 zone) | none | `0.9952` mm | — |
| `snare_drum` | Default (`clr=0.200`, `edge=0.500`) | `0.2` mm (2 zones) | `0.2` mm | `0.4000` mm | — |

None of the `.kicad_pcb` `(setup ...)` blocks contain clearance, trace width, or copper-to-edge rules (in KiCad 6–10 those live in `.kicad_pro`, which is not bundled in `fixtures/kicad/`).

### 4b. Minimum Measured Clearances from Imported `FilledZone`s (mm)

All distances are edge-to-edge copper clearances in mm (`—` = no foreign item on a shared layer within 2 mm, or none on layer).

| Fixture | Pour vs Straight `(segment)` | Pour vs `(arc)` (`tol=0.010`) | Pour vs `(arc)` (`tol=0.001`) | Pour vs Foreign Net Pad | Pour vs NC Pad / NPTH | Pour vs Foreign Via | Zone vs Foreign Zone | Pour vs Keepout (`d` / max pen) | Pour vs `Edge.Cuts` (Track / Via min edge) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `EnvelopeFollower` | `0.2005` | — (0 arcs) | — | `0.2005` | `0.2005` / — | `0.2005` | — | `0.0000` / `0.60 nm` | **`0.5005`** (`0.8500` / `0.9500`) |
| `combined_unit` | `0.2005` | **`0.1934`** | `0.2001` | `0.2005` | `0.2005` / `0.2505` | `0.2005` | — | `0.0000` / `1.28 nm` | **`0.5005`** (`0.6250` / `0.9500`) |
| `drum_sequencer` | `0.2005` | **`0.1924`** | `0.2001` | `0.2005` | `0.2005` / `0.2505` | `0.2005` | `0.2016` (P–TD), `0.4506` (TD–TD) | `0.0000` / `1.25 nm` | **`0.4005`** (`0.6250` / `1.2000`) |
| `drum_sequencer_riser` | `0.2005` | **`0.1983`** | `0.2003` | `0.2005` | — / `0.2505` | `0.2005` | — | `0.0000` / `1.00 nm` | **`0.5005`** (`1.8750` / `1.7000`) |
| `fm_drum` | `0.2005` | **`0.1925`** | `0.2002` | `0.2005` | `0.2005` / — | `0.2005` | — | `0.0000` / `1.00 nm` | **`0.5005`** (`1.1250` / `1.7000`) |
| `hi_hat` | `0.2005` | **`0.1931`** | `0.2002` | `0.2005` | `0.2005` / — | `0.2005` | — | `0.0000` / `1.00 nm` | **`0.4005`** (`0.6250` / `0.9500`) |
| `kick_drum` | `0.2005` | **`0.1972`** | `0.2002` | `0.2005` | `0.2005` / — | `0.2005` | — | `0.0000` / `1.00 nm` | **`0.5005`** (`0.8500` / `0.9500`) |
| `output_mixer_2` | `0.2005` | **`0.1931`** | `0.2002` | `0.2005` | `0.2005` / — | `0.2005` | — | `0.0000` / `1.00 nm` | **`0.5005`** (`1.8500` / `1.7000`) |
| `sample_breakout` | `1.3750` | — (0 arcs) | — | — | — / — | `1.2000` | — | — (diff layer) | **`0.9952`** (`2.7802` / `5.7000`) |
| `snare_drum` | `0.2005` | **`0.1972`** | `0.2002` | `0.2005` | `0.2005` / — | `0.2005` | — | `0.0000` / `1.00 nm` | **`0.5005`** (`0.8500` / `0.9500`) |

In `drum_sequencer`, all `1,075` teardrop zones have generous clearances: min foreign track `0.3283 mm`, min foreign net pad `0.2500 mm`, min NC pad `0.4902 mm`, min foreign via `0.4221 mm`, min pour-to-teardrop `0.2016 mm`, min teardrop-to-teardrop `0.4506 mm`, min keepout `0.4051 mm`, and min board edge `1.2035 mm`.

### 4c. Root-Cause Breakdown of the Three Discrepancies

1. **Foreign tracks `< 0.200 mm` (`0.1924–0.1989 mm`): 100% caused by `tessellate_arc_mm` chord sagitta (`crates/pcb-io/src/kicad.rs:156, 1289–1338`).**
   - Every straight `(segment ...)` track across all 10 fixtures has `min >= 0.2005 mm` (KiCad's `0.200 mm` clearance + `0.5 µm` fill tolerance).
   - Every single one of the `15,725` sub-`0.200 mm` track clearances comes from tessellated `(arc ...)` tracks! At default `arc_tolerance_mm = 0.010` mm, chords cut inward by up to ~8 µm into the curved pour cutout.
   - Sweep on `drum_sequencer` and `combined_unit`:

     | `arc_tolerance_mm` | `drum_sequencer` Tracks (`arc` segs) | `drum_sequencer` `arc_min` | `drum_sequencer` Viols (`<0.200mm`) | `combined_unit` Tracks (`arc` segs) | `combined_unit` `arc_min` | `combined_unit` Viols (`<0.200mm`) |
     |---:|---:|---:|---:|---:|---:|---:|
     | `0.010` (default) | 9,390 (6,172) | `0.1924 mm` | 3,294 | 19,642 (13,329) | `0.1934 mm` | 6,507 |
     | `0.005` | 9,549 (6,331) | `0.1969 mm` | 3,316 | 19,779 (13,466) | `0.1971 mm` | 6,509 |
     | `0.002` | 13,188 (9,970) | `0.1995 mm` | 1,152 | 26,809 (20,496) | `0.1994 mm` | 2,011 |
     | `0.001` | 16,389 (13,171) | **`0.2001 mm`** | **0** | 33,395 (27,082) | **`0.2001 mm`** | **0** |

   - At `arc_tolerance_mm = 0.001` mm, **all 10 fixtures** drop to **0** track-to-zone clearance violations (`arc_min = 0.2001–0.2003 mm`), because the chord sagitta drops below KiCad's `+0.5 µm` zone clearance margin.

2. **Keepout boundary touch (`d = 0.0000 mm`) & ±1 nm circular-edge crossings:**
   - KiCad subtracts `(keepout (copperpour not_allowed))` directly from the filled pour with zero extra clearance, so all `85` shared-layer keepouts share exact boundary edges with the surrounding `GND` pour (`d = 0.0000 mm`, `0` keepout centroids inside copper).
   - For the `8` rectangular board-level keepouts, edges are axis-aligned and collinear with `0` proper edge crossings.
   - For all `77` circular 38-vertex footprint keepouts (3.5 mm jacks; e.g., `fixtures/kicad/EnvelopeFollower.kicad_pcb:778–811`), KiCad's 6-decimal mm serialization (`1 nm` resolution) and `Nm::from_mm(kx - min_x)` shift diagonal vertices by **±1 nm** (e.g., `combined_unit` `M_XS7_KEEPOUT_1`: pour edge `(245.495307, 55.286775)→(245.509507, 55.040526)` vs keepout edge `(245.495308, 55.286774)→(245.509507, 55.040525)`), producing `1,286` proper scissors-crossings whose maximum penetration depth across all 10 fixtures is **`1.28 nm`** (`max_vtx_in_ko = 1.25 nm`, `max_mid_in_ko = 1.00 nm`, `max_ko_vtx_in_poly = 1.28 nm`).

3. **Board-edge clearance `0.4005 mm` on `drum_sequencer` and `hi_hat`:**
   - All 9 KiCad 10 boards draw their `ZoneOutline` 0.4000 mm inside `Edge.Cuts`. Seven boards were filled in KiCad with a `0.5 mm` edge rule (`min = 0.5005 mm`), while `drum_sequencer` (e.g., `fixtures/kicad/drum_sequencer.kicad_pcb:166031–166032, 199190`) and `hi_hat` (e.g., `fixtures/kicad/hi_hat.kicad_pcb:68393, 75708`) were filled with a `0.4 mm` edge rule (`min = 0.4005 mm`).
   - Because `resolve_design_rules` (`crates/pcb-io/src/kicad.rs:1500–1527`) never infers `edge_clearance` from reference copper (and no `.kicad_pro` is present), `board.rules.edge_clearance` stays at `0.500 mm`. Existing tracks (`>= 0.6250 mm`) and vias (`>= 0.9500 mm`) clear `0.500 mm`, so only filled zones hit this gap.

---

## 5. Impact on `ref_drc_violations` Under Candidate Zone DRC Rules

Current baseline `check_drc(&board, &reference)` (`crates/pcb-harness/src/fixtures.rs:88, 360`) produces **`0` `ref_drc_violations` on 9 of 10 fixtures** and **`15` `ViaInPad` violations on `EnvelopeFollower`**.

Note: `expect_pass: true` in `fixtures/kicad/manifest.json` gates the *router's* `DrcReport`, not `ref_drc_violations`; `ref_drc_violations` is surfaced in `ReferenceComparison` (`crates/pcb-harness/src/fixtures.rs:58, 251`) and `pcb-bench` reports (`clean` vs `drc!`), while `crates/pcb-io/src/kicad.rs:1770` asserts `report.is_clean()` on the inline `SAMPLE_KICAD_8` reference (which stays at `0` under all rules below).

### New `ref_drc_violations` Added per Rule Variant (Counted per Violating `(polygon, item)` Pair)

| Fixture | Baseline `ref_drc` | Foreign Copper (`tol=0.010`, `eps=1nm`) | Foreign Copper (`tol=0.001` OR `eps>=8µm`) | Zone–Zone (`0.2mm`) | Keepout: Closed (`d=0`) | Keepout: Proper Crossing (`0nm`) | Keepout: Interior Overlap (`>5nm` / `>10nm`) | Board Edge (`0.5mm` default) | Board Edge (`<=0.4mm`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `EnvelopeFollower` | 15 (`ViaInPad`) | 0 | 0 | 0 | **+3** | **+3** | 0 | 0 | 0 |
| `combined_unit` | 0 | **+6,507** | 0 | 0 | **+30** | **+29** | 0 | 0 | 0 |
| `drum_sequencer` | 0 | **+3,294** | 0 | 0 | **+17** | **+16** | 0 | **+2** *(2 zones)* | 0 |
| `drum_sequencer_riser` | 0 | **+112** | 0 | 0 | **+1** | 0 | 0 | 0 | 0 |
| `fm_drum` | 0 | **+1,486** | 0 | 0 | **+6** | **+5** | 0 | 0 | 0 |
| `hi_hat` | 0 | **+1,589** | 0 | 0 | **+6** | **+5** | 0 | **+4** *(2 zones)* | 0 |
| `kick_drum` | 0 | **+816** | 0 | 0 | **+5** | **+4** | 0 | 0 | 0 |
| `output_mixer_2` | 0 | **+868** | 0 | 0 | **+11** | **+10** | 0 | 0 | 0 |
| `sample_breakout` | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `snare_drum` | 0 | **+1,053** | 0 | 0 | **+6** | **+5** | 0 | 0 | 0 |
| **Total New** | **15** | **+15,725** | **0** | **0** | **+85** | **+77** | **0** | **+6** *(4 zones)* | **0** |

*Foreign copper notes:*
- Using `board.effective_clearance` vs `max(board.effective_clearance, zone.clearance)` vs `zone.clearance` produces **identical** numbers on all 10 fixtures because all 21 copper pours have `zone.clearance == board.rules.clearance == 0.200 mm`, and all `1,075` teardrop zones in `drum_sequencer` clear foreign copper by `>= 0.2500 mm` (pads), `>= 0.3283 mm` (tracks), `>= 0.4221 mm` (vias), and `>= 0.2016 mm` (pours).
- All `15,725` foreign copper violations at `tol=0.010` are `POUR vs foreign (arc) track`: **0** come from straight segments, **0** from foreign net pads, **0** from unconnected copper pads, **0** from NPTH mounting holes (`min = 0.2505 mm`), **0** from foreign vias, and **0** from teardrops.

---

## Summary of Design Inputs for `CODE_REVIEW.md` #5c Decision Ticket

1. **Arc-chord vs zone clearance:** Either tighten `pcb-io`'s default `arc_tolerance_mm` from `0.01` mm to `0.001` mm (eliminates all 15,725 false positives cleanly at ~1.7× arc-segment count), keep native arcs in `RoutingSolution`, or account for `arc_tolerance_mm` in KiCad fixture loading.
2. **Zone-to-keepout semantics:** Filled zones must be checked for **strict interior overlap** with a small geometric tolerance (e.g., `>= 10 nm` penetration depth, matching `CONTACT_EPS_NM` in `crates/pcb-drc/src/connectivity.rs:9`), **not** closed boundary touch (`d == 0`) or zero-tolerance edge crossing, because KiCad pours legally terminate flush against keepout edges with ±1 nm diagonal rounding.
3. **Zone-to-board-edge semantics:** Checking filled zones against `board.rules.edge_clearance` (`0.500 mm` default) flags `drum_sequencer` (+2 polygons) and `hi_hat` (+4 polygons) at `0.4005 mm` unless `resolve_design_rules` infers `edge_clearance` from reference zones/copper, `.kicad_pro` files are bundled, or `manifest.json` supplies per-fixture `edge_clearance: 0.4` overrides.
4. **Teardrops & per-zone clearance metadata:** `FilledZone` currently lacks `clearance` and `is_teardrop` metadata; looking up clearance in `Board::zones` by `(net, layer)` is ambiguous on `drum_sequencer` (`92` GND teardrops share `(net, layer)` with the 2 GND pours, and `983` teardrops have no `ZoneOutline`).
5. **Performance:** Filled-zone DRC **requires** spatial indexing over polygon edges (not just polygon AABBs) to avoid multi-minute stalls on `combined_unit` (`54,471` edges/poly) and `drum_sequencer` (`65,983` edges/poly).
