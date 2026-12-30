# KiCad Perspective Codebase Review — 2026-12-30

- **Commit reviewed:** `60eef29` (`main`)
- **Perspective:** `/kicad` skill (KiCad 6–10 file-format fidelity, DRC/DFM/EMC parity, copper-pour semantics, and real-world KiCad project workflows)
- **Scope:** [`pcb-io`](../../crates/pcb-io), [`pcb-core`](../../crates/pcb-core), [`pcb-drc`](../../crates/pcb-drc), [`pcb-pour`](../../crates/pcb-pour), and [`fixtures/kicad/`](../../fixtures/kicad)

---

## Overall Assessment & Strengths

The KiCad modeling in `pcb-router-rs` is unusually thorough for a standalone autorouter:

- **KiCad 6–10 format coverage** ([`kicad.rs`](../../crates/pcb-io/src/kicad.rs), [`elements.rs`](../../crates/pcb-io/src/kicad/elements.rs), [`rules.rs`](../../crates/pcb-io/src/kicad/rules.rs)): Supports KiCad 10 name-based `(net "<name>")` alongside KiCad 6–9 integer net IDs, `.kicad_pro` multi-class priority/glob/array netclass resolution, asymmetric keepout defaults (`tracks`/`vias` disallowed by default, `copperpour` allowed), footprint-level keepouts in board coordinates, teardrop zones vs. pour zones, and `LayerRole` (`signal`/`power`/`mixed`/`jumper`).
- **Continuous nanometer DRC & connectivity** ([`checks.rs`](../../crates/pcb-drc/src/checks.rs), [`zones.rs`](../../crates/pcb-drc/src/zones.rs), [`connectivity.rs`](../../crates/pcb-drc/src/connectivity.rs)): Exact `i64` nm geometry, rotated `Oval`/`RoundRect` pads, unflashed **Through-Hole Pad (THT)** barrel clearance and solid-pour contact, hole-aware **Filled Copper Zones** (keyhole seams), and union-find **Dead Copper** classification matching KiCad's `island_removal_mode` (`0`/`1`/`2`).
- **Pour & EMI awareness** ([`filler.rs`](../../crates/pcb-pour/src/filler.rs), [`emi.rs`](../../crates/pcb-pour/src/emi.rs)): Priority-ordered zone cutouts, `min_thickness` morphological opening, **Thermal Reliefs**, and optional **Return-Path Vias**, **Via Fences**, and stitching grids that check foreign **Power Layer** **Anti-Pad** web thickness.

---

## High-Impact Gaps (KiCad Workflow & Correctness)

### 1. No `.kicad_pcb` Write-Back (or Specctra `.ses` Export)
- **Locations:** [`crates/pcb-io/src/lib.rs`](../../crates/pcb-io/src/lib.rs), [`crates/pcb-io/src/kicad.rs#L148-L173`](../../crates/pcb-io/src/kicad.rs#L148-L173), [`crates/pcb-io/src/kicad.rs#L506-L523`](../../crates/pcb-io/src/kicad.rs#L506-L523)
- **Issue:** `pcb-io` is import-only; there is no exporter to write routed `tracks`, `vias`, and `filled_zones` back into a `.kicad_pcb` (or Specctra `.ses`). This prevents closing the loop with `kicad-cli pcb drc --schematic-parity`, KiCad's own zone refiller, Gerber export, or `/kicad`'s `analyze_pcb.py` and `analyze_emc.py`.
- **Round-trip detail:** `KicadMetadata` records `original_origin_mm: (min_x, min_y)`, but `parse_kicad_pcb_str` flips Y via `max_y - ky` after potentially expanding `min_x`/`min_y`/`max_x`/`max_y` to contain out-of-outline pads. Storing the exact final `(min_x, max_y)` transform will prevent silent Y-offset drift once export is added.

### 2. Missing Hole-to-Hole and Hole-to-Copper Clearances (`min_hole_to_hole`, `min_hole_clearance`)
- **Locations:** [`fixtures/kicad/combined_unit.kicad_pro#L131-L132`](../../fixtures/kicad/combined_unit.kicad_pro#L131-L132), [`crates/pcb-io/src/kicad/rules.rs#L30-L45`](../../crates/pcb-io/src/kicad/rules.rs#L30-L45), [`crates/pcb-drc/src/checks.rs#L533-L561`](../../crates/pcb-drc/src/checks.rs#L533-L561)
- **Issue:** Every KiCad 10 `.kicad_pro` fixture specifies `"min_hole_clearance": 0.25` (`hole_clearance: "error"`) and `"min_hole_to_hole": 0.25` (`hole_to_hole: "warning"`). `KicadProRules` ignores both fields, and `pcb-drc` only checks `DrillOverlap` (0 mm separation between same-net drills) and standard copper-to-copper clearance (which may be tighter than `min_hole_clearance`, e.g., `0.20 mm` vs `0.25 mm`).
- **Impact:** A route that passes `pcb-drc` cleanly can still fail KiCad DRC (`hole_clearance` / `hole_to_hole`) and fab DFM checks (drill breakout or resin cracking between adjacent vias or mounting holes).

### 3. Named Netclasses Discard `via_diameter` and `via_drill`
- **Locations:** [`crates/pcb-io/src/kicad/rules.rs#L454-L491`](../../crates/pcb-io/src/kicad/rules.rs#L454-L491), [`crates/pcb-core/src/board/types.rs#L84-L96`](../../crates/pcb-core/src/board/types.rs#L84-L96)
- **Issue:** `via_diameter` and `via_drill` are parsed for every netclass in `.kicad_pro`, applied to `"Default"`, and discarded for all named classes (`ParsedNetClass` retains only `priority`, `track_width`, and `clearance`). `pcb_core::Net` has no per-net via sizing fields.
- **Impact:** Power/high-current netclasses (`Power`, `PowerInput`) that specify larger vias in KiCad for current capacity are routed with default signal vias.

### 4. Per-Pad and Per-Footprint Local `(clearance ...)` Overrides Silently Ignored
- **Locations:** [`crates/pcb-io/src/kicad.rs#L244-L249`](../../crates/pcb-io/src/kicad.rs#L244-L249), [`crates/pcb-io/src/kicad/elements.rs#L534-L660`](../../crates/pcb-io/src/kicad/elements.rs#L534-L660)
- **Issue:** `load_kicad_pcb_file` warns when a sibling `.kicad_dru` file exists, and `parse_raw_pad` warns on per-pad `thermal_gap` / `thermal_bridge_width` / `thermal_bridge_angle`, but per-pad and per-footprint `(clearance ...)` overrides (common on high-voltage pins, connectors, and fine-pitch footprints) are silently ignored.

---

## KiCad Geometry & Format Fidelity Edge Cases

1. **Oval / slotted drills over-inflated to a bounding circle** ([`elements.rs#L676-L686`](../../crates/pcb-io/src/kicad/elements.rs#L676-L686)): `parse_pad_drill_mm` collapses `(drill oval a b)` to a circle of diameter `a.max(b)`. Already exercised by 8 pads in [`envelope_follower.kicad_pcb`](../../fixtures/kicad/envelope_follower.kicad_pcb). For slotted pots, barrel jacks, and USB-C shield tabs, this inflates the narrow drill axis by up to 2×, falsely blocking routing channels and inner-layer pours.
2. **Pad copper `(offset ox oy)` not parsed** ([`elements.rs#L534-L674`](../../crates/pcb-io/src/kicad/elements.rs#L534-L674)): KiCad pads can offset copper geometry from the drill center via `(offset ox oy)`. `parse_raw_pad` assumes copper and drill are always concentric.
3. **Copper graphic primitives (`gr_*` / `fp_*` on `*.Cu`) not imported** ([`geometry.rs#L67-L202`](../../crates/pcb-io/src/kicad/geometry.rs#L67-L202)): `collect_graphic_edge_cuts` only inspects `Edge.Cuts`. Graphic copper shapes on `F.Cu`/`B.Cu`/`In*.Cu` (PCB antennas, copper logos, graphic fiducials, mechanical shields) are invisible to the router and DRC, risking shorts.
4. **KiCad 9/10 `padstack`, `remove_unused_layers`, and `microvia` semantics**:
   - `(remove_unused_layers yes)` on THT pads and vias is not modeled (inner-layer annular rings are always treated as flashed even when stripped in KiCad).
   - `(via micro ...)` and `.kicad_pro`'s `min_microvia_diameter` / `min_microvia_drill` are not separated from standard **Blind/Buried Vias**.
   - `PadShape::Custom` / `Trapezoid` are approximated as bounding rects (with a parse warning).

---

## DRC, DFM & EMC Gaps Relative to `/kicad`

1. **Starved thermal reliefs (`min_resolved_spokes`)** ([`combined_unit.kicad_pro#L105`](../../fixtures/kicad/combined_unit.kicad_pro#L105), [`#L135`](../../fixtures/kicad/combined_unit.kicad_pro#L135)): KiCad 10 `.kicad_pro` sets `"min_resolved_spokes": 2` with `"starved_thermal": "error"`. `pcb-drc` checks electrical connectivity (1 touching spoke passes), not whether a thermal pad resolved at least `min_resolved_spokes` spokes.
2. **Board-wide `allow_via_in_pad` vs. thermal pads & via tenting (`VP-001`)** ([`types.rs#L422`](../../crates/pcb-core/src/board/types.rs#L422)): `DesignRules::allow_via_in_pad` is a single global boolean, and `Via` does not track tenting/filling or pad role. In KiCad / `/kicad` (`VP-001`), vias inside QFN/DFN exposed thermal pads are normal/required, whereas untented vias in fine-pitch SMD signal pads wick solder and cause open joints.
3. **Differential pairs & length/skew matching**: `.kicad_pro` netclass fields (`diff_pair_width`, `diff_pair_gap`, `diff_pair_via_gap`, `tuning_pattern_settings`) are not modeled; differential pairs on USB, Ethernet, CAN, RS-485, or LVDS boards are routed as independent single-ended nets.
4. **Return-path discontinuity & dangling copper checks**: `pcb-pour` places **Return-Path Vias** around layer transitions and `pcb-drc` warns on non-poured tracks on `LayerRole::Power` layers, but `pcb-drc` does not yet detect signal tracks crossing a split/slot in an adjacent reference plane, dangling track stubs or vias (`track_dangling`, `via_dangling`), or copper slivers (`copper_sliver`).
5. **Flattened pad identity** ([`types.rs#L225-L246`](../../crates/pcb-core/src/board/types.rs#L225-L246)): `Pad` stores only a combined `name: String` (`"U1.1"`), without structured `footprint_ref` / `pad_number` or optional courtyard/silkscreen metadata. Splitting `refdes` + `pad_number` would simplify KiCad round-tripping, thermal-pad identification, and `/kicad` cross-referencing while keeping `pcb-core` geometry-focused.

---

## Prioritized Recommendations

1. **Add `min_hole_clearance` and `min_hole_to_hole` to `DesignRules`, `pcb-io`, and `pcb-drc`** — Small, self-contained change that closes a real KiCad DRC error gap present in all 9 KiCad 10 fixtures.
2. **Add `.kicad_pcb` write-back (or Specctra `.ses` export) in `pcb-io`** — Unlocks end-to-end validation with `kicad-cli pcb drc --schematic-parity` and `/kicad` analyzers on router output; store exact `(min_x, max_y)` in `KicadMetadata` for lossless coordinate inversion.
3. **Preserve per-netclass `via_diameter` / `via_drill` on `Net`** — Prevents power nets from silently inheriting small signal vias.
4. **Model slotted (`Oval`) drills accurately and warn on ignored pad/footprint `(clearance ...)` and copper graphics (`gr_*`/`fp_*` on `*.Cu`)** — Eliminates silent false clearances/shorts on real boards.
5. **Add `min_resolved_spokes` verification in `pcb-pour` / `pcb-drc`** — Brings **Thermal Relief** checking into parity with KiCad's `starved_thermal` DRC error.
