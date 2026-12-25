# Research: KiCad 6–10 Zone, Thermal Relief, and Layer-Type Semantics

**Ticket:** [#108](https://github.com/domesticmouse/pcb-router-rs/issues/108) (`wayfinder:research`)  
**Map:** [#107](https://github.com/domesticmouse/pcb-router-rs/issues/107) (Copper pours, ground stitching, and 4-layer plane/power handling)  
**Builds on:** [kicad-filled-zones.md](kicad-filled-zones.md) (which audited filled-polygon vertex counts, keyhole seams, keepout touch tolerance, and measured clearances across all 10 fixtures — not repeated here).

**Primary sources audited:**
- KiCad upstream source (`gitlab.com/kicad/code/kicad`, `master` / KiCad 10+):
  - `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp` (`parseNet` L304–353, `parseLayer` L2171–2228, `parseLayers` L2556–2640, footprint/pad/padstack overrides L6812–6822, L7833–7854, L8434–8455, `parseZONE` L9675–10105)
  - `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp` (`format( const ZONE* )`, `formatCopperOrGraphicalZone`, `formatRuleArea`, `formatZoneHeader` L3545–3838)
  - `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.h` (`SEXPR_BOARD_FILE_VERSION` timeline L73–231)
  - `pcbnew/zones.h` (`ZONE_CONNECTION` enum and defaults L26–59)
  - `pcbnew/zone_settings.h` (`ZONE_FILL_MODE`, `ZONE_BORDER_DISPLAY_STYLE`, `ISLAND_REMOVAL_MODE`, `CORNER_SMOOTHING`, `ZONE_SETTINGS` L41–225)
  - `pcbnew/zone_filler.cpp` (island removal L712–713, priority ordering & knockout L1093, L1719, L3151, L4847, L4897, thermal relief evaluation L2421–2496, `min_thickness` enforcement L3283–4712)
  - `pcbnew/drc/drc_engine.cpp` (`DRC_ENGINE::EvalZoneConnection` L1001–1032, local override precedence L1255–1315)
  - `pcbnew/board.h` (`LAYER_T` enum L242–249) and `pcbnew/board.cpp` (`LAYER::ParseType` L1067–1085)
  - `include/layer_ids.h` (`PCB_LAYER_ID` numbering L55–64, L1025–1028)
- KiCad official documentation:
  - [KiCad PCB Editor Documentation — Board Setup / Board Editor Layers](https://docs.kicad.org/) (`signal`, `power`, `mixed`, `jumper` layer types)
  - [KiCad Developer Documentation — S-Expression PCB File Format](https://dev-docs.kicad.org/en/file-formats/sexpr-pcb/)
- Local repository sources:
  - All 10 KiCad fixtures in `fixtures/kicad/*.kicad_pcb`
  - `crates/pcb-io/src/kicad.rs` (zone parsing L350–440, `ZoneOutline` construction L630–650)
  - `crates/pcb-io/src/kicad/elements.rs` (`parse_copper_layers` L177–230)
  - `crates/pcb-core/src/board.rs` (`Layer` L11–22, `ZoneOutline` L233–238)

---

## Executive Summary

1. **Copper pours (`zone`)** use `(connect_pads [yes|no|thru_hole_only] (clearance <mm>))` where **omitting the mode token means thermal relief** (`ZONE_CONNECTION::THERMAL`) and **`yes` means solid** (`ZONE_CONNECTION::FULL`), whereas **pad/footprint overrides** use integer `(zone_connect <0..3>)` (`0=NONE, 1=THERMAL, 2=FULL, 3=THT_THERMAL`, with `-1=INHERITED` omitted).
2. **Thermal relief parameters** (`thermal_gap`, `thermal_bridge_width`) live inside `(fill ...)` on the zone (defaults: `0.5 mm` each in `pcbnew/zones.h:26–27`), and can be overridden per-pad (and per-layer via KiCad 9+ padstacks) along with `(thermal_bridge_angle <deg>)`; pad local overrides win over custom DRC rules and zone settings, and `zone.min_thickness` acts as a lower bound on spoke width (`drc_engine.cpp:1296–1306`).
3. **Zone `priority`** defaults to `0` (omitted when `0`); **higher integer priority wins** — higher-priority zones knock out lower-priority zones on shared layers (both different-net with clearance and same-net without clearance), while equal-priority same-net zones merge (`zone_filler.cpp:1719, 3151, 4847`).
4. **Island removal** lives inside `(fill ...)` as `(island_removal_mode 0|1|2)` (`0=ALWAYS` default, `1=NEVER`, `2=AREA`) paired with `(island_area_min <mm²>)` when mode is `2`. Filled islands carry `(filled_polygon (layer "...") (island yes) ...)` in KiCad 10 (`>= 20250801`).
5. **Copper layer types** (`signal`, `power`, `mixed`, `jumper`) in `(layers ...)` are stored in `LAYER::m_type` (`LAYER_T`) as **stackup/UI metadata only** — KiCad's router, DRC, and `ZONE_FILLER` do not restrict tracks or change fill math based on `LT_POWER`. However, on real 4-layer boards like `combined_unit.kicad_pcb`, `In1.Cu` (`power`) is in practice a **dedicated 0-track GND plane** (1 continuous filled polygon), while `In2.Cu` (`signal`) carries 1,631 tracks + a solid-connect GND pour.
6. **Current `pcb-core` / `pcb-io` gaps:** `Layer` drops the KiCad layer type (`parse_copper_layers` uses it only to detect copper), `ZoneOutline` stores only `(net, layer, outline, clearance)` — dropping `priority`, `connect_pads` mode, `min_thickness`, `thermal_gap`, `thermal_bridge_width`, `island_removal_mode`, `island_area_min`, and pad-level `(zone_connect ...)` overrides (`23` THT GND pads across 7 of our 10 fixtures explicitly set `(zone_connect 2)` = solid!).

---

## 1. KiCad 6–10 `.kicad_pcb` Zone Semantics

A copper pour **Zone Outline** in KiCad 6–10 has the canonical S-expression form (`pcb_io_kicad_sexpr.cpp:3554–3721`):

```lisp
(zone
  (net "GND")                               ; KiCad 10 (>= 20251028); KiCad 6-9: (net 1) (net_name "GND")
  (layer "F.Cu")                            ; or (layers "F.Cu" "B.Cu") for multi-layer zones
  (uuid "...")                              ; KiCad 8+; KiCad 6-7: (tstamp ...)
  (name "GND_POUR")                         ; optional user name
  (hatch edge 0.5)                          ; outline display style: none | edge | full + pitch (mm)
  (priority 1)                              ; omitted when 0; higher integer = higher priority
  (connect_pads [yes | no | thru_hole_only] ; omitted = thermal relief (default)
    (clearance 0.2)                         ; mm; zone-local copper clearance
  )
  (min_thickness 0.25)                      ; mm; minimum copper web width (and spoke width floor)
  (filled_areas_thickness no)               ; KiCad 6-9 only; omitted in KiCad 10 (>= 20250210)
  (fill yes                                 ; "yes" omitted if zone is unfilled
    (mode hatch)                            ; omitted for solid polygon fill; "hatch" or "thieving" (11+)
    (thermal_gap 0.18)                      ; mm; air gap around thermal-relieved pads
    (thermal_bridge_width 0.2)              ; mm; spoke width for thermal reliefs
    (smoothing fillet)                      ; omitted for none; "chamfer" | "fillet"
    (radius 0.5)                            ; mm; chamfer distance or fillet radius
    (island_removal_mode 0)                 ; 0 = ALWAYS (default), 1 = NEVER, 2 = AREA
    (island_area_min 10)                    ; mm²; only emitted when island_removal_mode == 2
    ;; Only when (mode hatch):
    (hatch_thickness 0.5) (hatch_gap 0.5) (hatch_orientation 0)
    (hatch_smoothing_level 0) (hatch_smoothing_value 0.1)
    (hatch_border_algorithm min_thickness)  ; min_thickness | hatch_thickness
    (hatch_min_hole_area 0.3)
  )
  (polygon (pts (xy ...) ...))              ; Zone Outline boundary (may include (arc ...) in KiCad 6+)
  (filled_polygon (layer "F.Cu") [(island yes)] (pts (xy ...) ...)) ; 0..N Filled Copper Zones
)
```

### 1.1 Pad Connection Modes & Thermal Reliefs

KiCad separates the **zone-level token syntax** from the **pad/footprint override integer syntax**, both backed by `enum class ZONE_CONNECTION` (`pcbnew/zones.h:39–46`):

| `ZONE_CONNECTION` Enum | Integer (in `(zone_connect N)` on footprints/pads) | Token in `(zone (connect_pads ...))` | Semantics (`drc_engine.cpp:1010–1029`, `zone_filler.cpp:2421–2496`) |
|---|---:|---|---|
| `INHERITED` | `-1` *(omitted)* | *(n/a)* | Inherit from parent (pad → footprint → custom DRC rule → zone). |
| `NONE` | `0` | `no` | Do not connect same-net pads; clear them by `max(zone.clearance, physical_clearance)`. |
| `THERMAL` | `1` | *(omitted — default)* | Connect same-net pads with thermal relief spokes (`thermal_gap`, `thermal_bridge_width`). |
| `FULL` | `2` | `yes` | Solid copper flood directly over same-net pads (no thermal cutout). |
| `THT_THERMAL` | `3` | `thru_hole_only` | **Through-Hole Pads (THT)** (`PAD_ATTRIB::PTH`) get `THERMAL`; **Surface-Mount Pads (SMD)** and all other pads get `FULL` (solid). |

> **Pitfall avoided:** Secondary docs sometimes list `full` as a `(connect_pads ...)` token, but KiCad's parser (`pcb_io_kicad_sexpr_parser.cpp:9790–9820`) and serializer (`pcb_io_kicad_sexpr.cpp:3574–3596`) strictly accept `yes`, `no`, `thru_hole_only`, or omitted (for `THERMAL`).

**Thermal relief parameters & override precedence:**
- **Zone defaults** (`pcbnew/zones.h:26–30`, `pcb_io_kicad_sexpr_parser.cpp:9706–9721`):
  - `connect_pads`: `THERMAL`
  - `clearance`: `0.5 mm`
  - `min_thickness`: `0.25 mm` (min `0.025 mm`)
  - `thermal_gap`: `0.5 mm`
  - `thermal_bridge_width`: `0.5 mm`
- **Override precedence** (`pcbnew/drc/drc_engine.cpp:1255–1315`, `pcb_io_kicad_sexpr_parser.cpp:6812–6822, 7833–7854, 8434–8455`):
  1. **Pad local override** (per-pad in KiCad 6–8: `(zone_connect N)`, `(thermal_gap <mm>)`, `(thermal_bridge_width <mm>)`, `(thermal_bridge_angle <deg>)`; per-layer inside padstack in KiCad 9+): takes highest precedence over custom DRC rules and zone settings.
  2. **Footprint local override** (`(zone_connect N)` on `(footprint ...)`; note `pcb_io_kicad_sexpr_parser.cpp:6817–6822` parses legacy footprint `(thermal_width)`/`(thermal_gap)` and discards them).
  3. **Custom DRC rules** (`.kicad_dru`) → **Zone settings** (`connect_pads`, `thermal_gap`, `thermal_bridge_width`).
- **Spoke width floor (`drc_engine.cpp:1296–1306`, `zone_filler.cpp:3985, 4314`):** Thermal spoke width is clamped up to `zone.min_thickness` whenever `spoke_width < zone.min_thickness`.
- **Unflashed inner-layer pads (`zone_filler.cpp:2426–2427, 2474–2475`):** If a THT pad has unused inner-layer annular rings removed (`!pad->CanFlashLayer(layer)`), a `THERMAL` connection is downgraded to `NONE` on that layer.
- **Teardrop zones (`zone_filler.cpp:2464–2467`):** Always force `ZONE_CONNECTION::FULL` regardless of pad settings.

### 1.2 Priority, `min_thickness`, Island Removal, `hatch`, and `fill`

- **`priority` (`pcb_io_kicad_sexpr_parser.cpp:9707, 9785`; `pcb_io_kicad_sexpr.cpp:3564`; `zone_filler.cpp:1719, 3151, 4847, 4897`):**
  - Unsigned integer, default `0` (omitted in file when `0`).
  - **Higher integer = higher priority.** A zone with `other.priority > zone.priority` knocks out the lower-priority zone on overlapping layers (different-net zones knock out with clearance; same-net higher-priority zones knock out their outline directly without clearance so they don't double-fill). Same-net zones with **equal** priority merge.
  - KiCad 10 teardrop zones receive high synthetic priorities (e.g., `30000+` in `drum_sequencer.kicad_pcb`) so they aren't clipped by lower-priority pours.
- **`min_thickness` (`pcb_io_kicad_sexpr_parser.cpp:9822`; `zone_filler.cpp:3283–3357, 3864, 4702`):**
  - Minimum copper web thickness in mm (default `0.25 mm`). `ZONE_FILLER` deflates/inflates the raw fill by `min_thickness / 2` (morphological opening) to eliminate slivers narrower than `min_thickness`, and uses it as the floor for thermal spoke width.
- **`filled_areas_thickness` (`pcb_io_kicad_sexpr_parser.cpp:9703, 9827–9836`):**
  - Legacy v5 vs v6+ fill-strategy marker (`no` = modern polygon fill, not stroked boundary). Emitted as `(filled_areas_thickness no)` in KiCad 6–9; omitted by KiCad 10 (`>= 20250210`).
- **Island removal (`pcbnew/zone_settings.h:97–102`, `pcb_io_kicad_sexpr_parser.cpp:9710, 10066–10080`, `pcb_io_kicad_sexpr.cpp:3642–3650`, `zone_filler.cpp:712–713`):**
  - `(island_removal_mode 0)` = `ALWAYS` (**default** for copper pours: remove any filled polygon not in **Electrical Contact** with a pad, via, or track on the same net).
  - `(island_removal_mode 1)` = `NEVER` (keep all isolated copper islands; also used by teardrops).
  - `(island_removal_mode 2)` = `AREA` (remove isolated islands with area `< island_area_min`, where `(island_area_min <value>)` is in **mm²**, parsed as `parseBoardUnits(...) * IU_PER_MM` → `nm²`).
  - When an unremoved island is serialized, KiCad attaches `(island yes)` to `(filled_polygon (layer "...") (island yes) (pts ...))` (`pcb_io_kicad_sexpr.cpp:3707–3708`).
- **`hatch` vs `(fill (mode hatch) ...)`:**
  - Top-level **`(hatch none|edge|full <pitch_mm>)`** (`pcb_io_kicad_sexpr_parser.cpp:9767–9782`) is **purely visual** — it controls how the zone border outline is drawn in the PCB editor (`ZONE_BORDER_DISPLAY_STYLE`), with zero effect on copper geometry.
  - Inside **`(fill ...)`**, **`(mode hatch)`** enables a hatched-grid copper fill controlled by `hatch_thickness`, `hatch_gap`, `hatch_orientation` (degrees), `hatch_smoothing_level` (`0=none, 1=fillet, >=2=arc`), `hatch_smoothing_value` (ratio), `hatch_border_algorithm` (`min_thickness` | `hatch_thickness`), and `hatch_min_hole_area` (ratio), plus KiCad 10 per-layer `(property ... (hatch_position (xy ...)))`.
  - Corner smoothing inside `(fill ...)`: `(smoothing none|chamfer|fillet)` + `(radius <mm>)` (`pcb_io_kicad_sexpr_parser.cpp:10030–10063`).

---

## 2. Copper Layer Types in `(layers ...)`

In `.kicad_pcb`, the `(layers ...)` section lists copper layers first, followed by technical/user layers (`pcb_io_kicad_sexpr_parser.cpp:2171–2228, 2556–2625`):

```lisp
(layers
  (0 "F.Cu" signal)
  (4 "In1.Cu" power)
  (6 "In2.Cu" signal)
  (2 "B.Cu" signal)
  ...
)
```

Each entry has the syntax `(<layer_num> "<canonical_name>" <type> ["<user_name>" | hide])`.

`LAYER::ParseType` (`pcbnew/board.cpp:1067–1085`) and `enum LAYER_T` (`pcbnew/board.h:242–249`) define the four copper layer types:

| Token | Enum | Meaning in KiCad | Effect on KiCad DRC / `ZONE_FILLER` / Router |
|---|---|---|---|
| `signal` | `LT_SIGNAL` | General signal routing layer (default) | None — user/stackup metadata |
| `power` | `LT_POWER` | Power or ground plane layer | None — KiCad still allows tracks and zones on `power` layers (`docs.kicad.org` Board Setup docs; `zone_filler.cpp` never checks `GetLayerType` or `LT_POWER`) |
| `mixed` | `LT_MIXED` | Combined signal + power/ground layer | None — user/stackup metadata |
| `jumper` | `LT_JUMPER` | Jumper layer (typically single-layer boards) | None — user/stackup metadata |
| `user` / `auxiliary` / `front` / `back` | `LT_UNDEFINED` / `LT_AUX` / `LT_FRONT` / `LT_BACK` | Non-copper technical or user layers (`auxiliary`/`front`/`back` added in KiCad 9, `20240703`) | Terminates copper-layer list in `parseLayers()` |

**Important parser detail (`pcb_io_kicad_sexpr_parser.cpp:2589–2610`):** KiCad's own parser **ignores the numeric `<layer_num>`** in `(layers ...)` for copper layers and instead maps `cu[0] → F.Cu`, `cu[last] → B.Cu`, and inner layers by `LSET::NameToLayer(name)` (with fallback `(i + 1) * 2`). This is how KiCad 10 seamlessly reads both KiCad 6–9 files (`F.Cu=0, In1.Cu=1, In2.Cu=2, B.Cu=31`) and KiCad 10 files (`F.Cu=0, In1.Cu=4, In2.Cu=6, B.Cu=2`).

---

## 3. KiCad 6 → 10 Format Version Differences (Zones & Layers)

Verified from `SEXPR_BOARD_FILE_VERSION` in `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.h:97–231` and `pcb_io_kicad_sexpr_parser.cpp`:

| KiCad Release | File Version | Key Zone & Layer Changes |
|---|---|---|
| **KiCad 6.0** | `20211014` | Multilayer zones `(layers ...)` (`20200625`), zone `(name ...)`, `(island_removal_mode)` / `(island_area_min)`, advanced `(hatch_*)` fill settings (`20200807`), user layer names (`20200922`), arcs in zone polygons (`20210623`), `(filled_areas_thickness no)`, `(tstamp ...)`, copper IDs `0, 1..30, 31`. |
| **KiCad 7.0** | `20221018` | Thermal relief spoke angle override `(thermal_bridge_angle)` (`20211227`), end of v5 stroked-fill strategy (`20220211`), teardrop zones `(attr (teardrop (type padvia\|track_end)))` (`20220609`), via & pad zone-layer-connections (`20221018`). |
| **KiCad 8.0** | `20240108` | Pad/via teardrop parameters (`20230517`, explicit bools `20240108`), custom-pad spoke templates (`20230913`), `(uuid ...)` replaces `(tstamp ...)` (`20231231`). |
| **KiCad 9.0** | `20241229` | Nullable override properties (`20240201`), user layer types `auxiliary`/`front`/`back` (`20240703`), complex padstacks with per-layer `(zone_connect)` / `(thermal_gap)` / `(thermal_bridge_width)` / `(thermal_bridge_angle)` (`20240929`), placement rule areas (`20241009`), arbitrary user layers (`20241229`). |
| **KiCad 10.0** | `20260206` | Stopped writing `(filled_areas_thickness no)` (`20250210`); per-layer zone hatching offsets `(hatch_position (xy ...))` (`20250302`); `(filled_polygon ... (island yes\|no))` (`20250801`); **dropped numeric netcodes & `(net_name ...)` — zones write `(net "<name>")` directly** (`20251028`); **even copper layer IDs** `F.Cu=0, B.Cu=2, In1.Cu=4, In2.Cu=6, …` (`include/layer_ids.h:60–63`). |
| **KiCad 11-dev** | `>= 20260513` | Copper-thieving fill mode `(mode thieving)` + `(thieving ...)` (`20260513`); rule areas stop emitting irrelevant copper-zone fields. |

---

## 4. Audit of All 10 Fixtures in `fixtures/kicad/`

Every `.kicad_pcb` file in `fixtures/kicad/` was parsed directly from its raw S-expressions (9 KiCad 10.0 boards at version `20260206`, plus 1 KiCad 8.0 board at version `20240108`).

### 4.1 Per-Fixture Summary Table

| Fixture | KiCad Ver | Cu Layers (ID: Name [Type]) | Zones (Pour / TD / KO) | Nets Poured | Priority (Pour / TD) | `connect_pads` Mode & Clearance | `min_thickness` (mm) | Thermal Gap / Spoke (mm) | Island Removal (`mode` / `island` flags) | Pad `zone_connect` Overrides |
|---|---:|---|---:|---|---|---|---|---|---|---|
| `EnvelopeFollower` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 0 / 0 | `GND` (F, B) | `0` / — | Thermal (omitted), `0.2` mm | `0.20` | `0.25` / `0.30` | `0` (`ALWAYS`) / 0 | none |
| `combined_unit` | 10 (`20260206`) | 4: `0:F.Cu [signal]`, `4:In1.Cu [power]`, `6:In2.Cu [signal]`, `2:B.Cu [signal]` | 4 / 0 / 1 | `GND` (F, In1, In2, B) | `0` / — | F/In1/B: Thermal, `0.2` mm; **In2: `yes` (solid), `0.2` mm** | F/B: `0.25`; In1/In2: `0.20` | `0.18` / `0.20` | `0` (`ALWAYS`) / 0 | **8× THT `GND` → `2` (solid)** |
| `drum_sequencer` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 1,075 / 1 | `GND` (F, B) | `0` / `30000+` | Pour: Thermal, `0.2` mm; TD: `yes`, `0` mm | Pour: `0.20`; TD: `0.0254` | `0.18` / `0.20` (TD: omitted) | Pour: `0` (`ALWAYS`); TD: `1` (`NEVER`) / 0 | **5× THT `GND` → `2` (solid)** |
| `drum_sequencer_riser` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 0 / 1 | `GND` (F, B) | `0` / — | Thermal (omitted), `0.2` mm | `0.20` | `0.18` / `0.20` | `0` (`ALWAYS`) / 0 | **2× THT `GND` → `2` (solid)** |
| `fm_drum` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 0 / 1 | `GND` (F, B) | `0` / — | Thermal (omitted), `0.2` mm | `0.20` | `0.18` / `0.20` | `0` (`ALWAYS`) / 0 | **2× THT `GND` → `2` (solid)** |
| `hi_hat` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 0 / 1 | `GND` (F, B) | `0` / — | Thermal (omitted), `0.2` mm | `0.20` | `0.18` / `0.20` | `0` (`ALWAYS`) / 0 | **2× THT `GND` → `2` (solid)** |
| `kick_drum` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 0 / 1 | `GND` (F, B) | `0` / — | Thermal (omitted), `0.2` mm | `0.20` | `0.18` / `0.20` | `0` (`ALWAYS`) / 0 | **2× THT `GND` → `2` (solid)** |
| `output_mixer_2` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 0 / 1 | `GND` (F, B) | `0` / — | Thermal (omitted), `0.2` mm | `0.20` | `0.18` / `0.20` | `0` (`ALWAYS`) / 0 | none |
| `sample_breakout` | 8 (`20240108`) | 2: `0:F.Cu [signal]`, `31:B.Cu [signal]` | 1 / 0 / 1 | `GND` (B only) | `0` / — | Thermal (omitted), `0.2` mm | omitted (`0.25` def.) | omitted (`0.50` / `0.50` def.) | omitted (`0` def.) / 0 | none |
| `snare_drum` | 10 (`20260206`) | 2: `0:F.Cu [signal]`, `2:B.Cu [signal]` | 2 / 0 / 1 | `GND` (F, B) | `0` / — | Thermal (omitted), `0.2` mm | `0.20` | `0.18` / `0.20` | `0` (`ALWAYS`) / 0 | **2× THT `GND` → `2` (solid)** |

*Note:* Keepout counts in the table above are **board-level** `(zone (keepout ...))` blocks; footprint-level keepouts (77 circular jack keepouts across 8 boards) are audited in [kicad-filled-zones.md](kicad-filled-zones.md#1-per-fixture-zone-polygon-and-vertex-counts).

### 4.2 Features Present vs Absent Across Our 10 Fixtures

- **Present in fixtures:**
  - **2-layer dual-pour boards (8 of 10 fixtures):** Both `F.Cu` and `B.Cu` are `signal` layers with full-board `GND` copper pours (rectangular 4-vertex outlines, `priority 0`, `(hatch edge 0.5)`, `(connect_pads (clearance 0.2))` = thermal relief, `(island_removal_mode 0)` = `ALWAYS`, `min_thickness = 0.20 mm`, `thermal_gap = 0.18 mm` and `thermal_bridge_width = 0.20 mm` — except `EnvelopeFollower` at `0.25 / 0.30 mm`).
  - **4-layer `combined_unit.kicad_pcb`:**
    - `F.Cu` (`signal`): 2,108 tracks (185 nets) + `GND` pour (thermal, `min_thickness 0.25`, 26 filled polygons).
    - `In1.Cu` (`power`): **0 tracks (0 routed nets)** + `GND` pour (thermal, `min_thickness 0.20`, **1 single unbroken plane polygon** covering the board).
    - `In2.Cu` (`signal`): 1,631 tracks (114 nets, including power rails `PWR_PROT_POS`, `PWR_PROT_NEG`, `+12V_FM`, `+12V_SNARE`) + `GND` pour (**`(connect_pads yes (clearance 0.2))` = solid**, `min_thickness 0.20`, 16 filled polygons).
    - `B.Cu` (`signal`): 5,889 tracks (312 nets, including 318 `GND` segments) + `GND` pour (thermal, `min_thickness 0.25`, 73 filled polygons).
  - **Pad-level solid overrides (`(zone_connect 2)`):** 23 THT `GND` pads across 7 fixtures override the zone's thermal relief to solid fill.
  - **KiCad 10 vs KiCad 8 serialization:** 9 fixtures use KiCad 10 `(net "GND")`, `(uuid ...)`, even copper IDs (`0, 2, 4, 6`), and omit `(filled_areas_thickness no)`; `sample_breakout` uses KiCad 8 `(net 3) (net_name "GND")` and `B.Cu = 31`.
- **Absent in current 10 fixtures (but part of KiCad 6–10 spec):**
  - `mixed` and `jumper` copper layer types (only `signal` and `power` appear).
  - Multi-net pours on the same layer, non-zero copper-pour `priority` (only teardrops set `priority 30000+`), multi-layer `(layers ...)` copper zones (all 21 pours use single `(layer ...)`).
  - `connect_pads` modes `no` and `thru_hole_only`.
  - `island_removal_mode 2` (`AREA`) and `island_area_min`; `(filled_polygon ... (island yes))` (0 flagged islands).
  - `(fill (mode hatch) ...)`, corner `(smoothing chamfer|fillet)`, footprint-level `zone_connect`, and pad-level `thermal_gap` / `thermal_bridge_width` / `thermal_bridge_angle` overrides.

---

## 5. Implications for `pcb-core` and `pcb-io` (Tickets #110, #111)

1. **`Layer` (`crates/pcb-core/src/board.rs:11–22`, `crates/pcb-io/src/kicad/elements.rs:177–230`):** Currently discards the `(layers ...)` type token (`signal` / `power` / `mixed` / `jumper`). Retaining an explicit layer role on `Layer` lets the router identify dedicated `power` planes like `combined_unit`'s `In1.Cu` (where a full-board `GND` pour lives with 0 tracks) while still honoring KiCad's rule that layer types are advisory unless a routing policy chooses to reserve them.
2. **`ZoneOutline` (`crates/pcb-core/src/board.rs:233–238`, `crates/pcb-io/src/kicad.rs:372–400`):** Currently retains only `(net, layer, outline, clearance)`. To faithfully represent and fill KiCad 6–10 zones, it needs:
   - `priority: u32` (default `0`; higher wins),
   - `pad_connection` (`Thermal` | `Solid` | `ThruHoleOnly` | `None`; default `Thermal`),
   - `min_thickness: Nm` (default `0.25 mm`, also acts as thermal spoke floor),
   - `thermal_gap: Nm` and `thermal_bridge_width: Nm` (defaults `0.5 mm`),
   - `island_removal` (`Always` | `Never` | `MinArea(u128)` in `nm²`; default `Always`).
3. **`Pad` (`crates/pcb-core/src/board.rs`):** 23 THT `GND` pads across 7 fixtures carry `(zone_connect 2)` (`Solid`); parsing optional per-pad `zone_connect` (and optional `thermal_gap` / `thermal_bridge_width` overrides) is needed so thermal-relief generation matches KiCad on those pads.
4. **KiCad 6–10 compatibility in `pcb-io`:** `pcb-io` already handles both `(net <id>)` + `(net_name ...)` (KiCad 6–9) and `(net "<name>")` (KiCad 10) via `NetRegistry::resolve_expr`, and sorts copper layers by `(F.Cu, inner by id, B.Cu)` — which works for both KiCad 6–9 (`0, 1..30, 31`) and KiCad 10 (`0, 4, 6, ..., 2`).
