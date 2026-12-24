# Research: KiCad 6–10 Keepout Restriction Flags and `.kicad_pro` Rule Precedence

**Ticket:** [#65](https://github.com/domesticmouse/pcb-router-rs/issues/65) (`wayfinder:research`)
**Map:** [#64](https://github.com/domesticmouse/pcb-router-rs/issues/64) (Wayfinder: 2026-12-24 Codebase Review Architecture & Correctness)
**Blocks:** [#66](https://github.com/domesticmouse/pcb-router-rs/issues/66) (`Design keepout restriction model and .kicad_pro rule precedence`)

**Primary sources audited:**
- **Upstream KiCad source (`KiCad/kicad-source-mirror`):**
  - Branches verified: `6.0` (`2bc8c0ace5`), `7.0` (`8ad2755ae3`), `8.0` (`d7388e2a70`), `9.0` (`ce707d0a6c`), `10.0` (`d0f053dd52`), and `master` (`d86b1a33c4`).
  - Keepout parsing, formatting, and defaults: `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp` (KiCad 8–10; `pcbnew/plugins/kicad/pcb_parser.cpp` in KiCad 6–7), `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp`, `pcbnew/zone.h`, `pcbnew/zone.cpp`, `pcbnew/zone_settings.cpp`.
  - Keepout DRC & zone-fill enforcement: `pcbnew/drc/drc_engine.cpp`, `pcbnew/drc/drc_rule.h`, `pcbnew/drc/drc_test_provider_disallow.cpp`, `pcbnew/pcbexpr_functions.cpp`, `pcbnew/zone_filler.cpp`, `common/advanced_config.cpp`, `qa/tests/pcbnew/drc/test_drc_keepout_disallow.cpp`.
  - `.kicad_pro` rules & netclasses: `include/board_design_settings.h`, `pcbnew/board_design_settings.cpp`, `common/project/project_file.cpp`, `common/project/net_settings.cpp`, `common/netclass.cpp`, `pcbnew/dialogs/panel_setup_constraints.cpp`, `pcbnew/drc/drc_test_provider_{copper_clearance,track_width,via_diameter,hole_size,annular_width,edge_clearance}.cpp`.
- **Official KiCad documentation:**
  - PCB Editor User Manual (`docs.kicad.org/{6.0,7.0,8.0,9.0,10.0,master}/en/pcbnew/pcbnew.html` — *Board Setup → Constraints*, *Net Classes*, *Rule Areas*).
  - S-Expression Board File Format (`dev-docs.kicad.org/en/file-formats/sexpr-pcb/index.html`) and importer references (`dev-docs.kicad.org/en/import-formats/pcad/index.html`).
- **Local codebase audited (`main @ b299ecb`):**
  - `crates/pcb-core/src/board.rs` (`Keepout` lines 181–190, `DesignRules` lines 201–230)
  - `crates/pcb-io/src/kicad.rs` (`parse_keepout_zone` lines 744–776, `resolve_design_rules` lines 1473–1631, `apply_kicad_pro_rules` lines 1633–1771)
  - `crates/pcb-drc/src/lib.rs` (keepout checks lines 246–266, 323–348, 450–476, 943–966, 1296–1442)
  - `crates/pcb-router-grid/src/lib.rs` (keepout stamping lines 850–875)

---

## Executive Summary

Auditing KiCad 6.0 through 10.0 primary C++ source code and official documentation yields **five high-impact findings** that directly inform [#66](https://github.com/domesticmouse/pcb-router-rs/issues/66):

1. **Keepout schema is stable across KiCad 6–10 with exactly 5 sub-flags (`tracks`, `vias`, `pads`, `copperpour`, `footprints`), plus a KiCad 9–10 sibling `(placement ...)` block — and omitted sub-flags have *asymmetric* defaults.** Because `ZONE_SETTINGS()` initializes `tracks`/`vias`/`pads` to `not_allowed` and `copperpour`/`footprints` to `allowed`, while `case T_keepout:` resets only `pads` and `footprints` to `allowed`, omitting a sub-flag defaults to **`tracks = not_allowed`, `vias = not_allowed`, `pads = allowed`, `copperpour = allowed`, `footprints = allowed`** across all KiCad 6–10 versions.
2. **KiCad enforces each keepout flag independently — with three subtle DRC behaviors:**
   - **Filled Copper Zones** (`copperpour not_allowed`) are subtracted with **zero clearance** during fill and checked in DRC against the keepout outline **deflated by `DRCEpsilon` (`0.0005 mm = 500 nm`)** so flush pour borders do not false-positive (directly corroborating [ADR-0002](../adr/0002-filled-zone-keepout-overlap-tolerance.md)).
   - **Teardrop zones** are exempt from `copperpour` keepouts during fill and are mapped to **`tracks`** (`DRC_DISALLOW_TRACKS`) rather than `copperpour` (`DRC_DISALLOW_ZONES`) in DRC.
   - **Footprint-owned keepouts** never flag their own parent footprint (`footprints not_allowed`), and tracks/vias/pads collide with keepouts at **zero extra clearance** (never inflated by board clearance).
3. **`.kicad_pro` strictly separates hard DRC minimums (`board.design_settings.rules.min_*`) from netclass routing targets (`net_settings.classes[].track_width|via_diameter|via_drill`), EXCEPT for `clearance`:**
   - `net_settings.classes[].clearance` **IS** a DRC minimum (`CLEARANCE_CONSTRAINT.Min`), resolved as **`max(rules.min_clearance, nc(A).clearance, nc(B).clearance)`**.
   - `net_settings.classes[].{track_width, via_diameter, via_drill}` are **NOT** DRC minimums — KiCad puts them in `Opt` (routing target) while keeping `rules.{min_track_width, min_via_diameter, min_through_hole_diameter}` in `Min` (DRC floor).
4. **KiCad's out-of-the-box `.kicad_pro` defaults expose a severe clearance bug in `pcb-io`:** KiCad defaults `rules.min_clearance = 0.0` in **all** versions (6–10) and `rules.min_track_width = 0.0` in KiCad 7–9. Because `apply_kicad_pro_rules` (`crates/pcb-io/src/kicad.rs:1648-1653, 1724-1740`) accepts `min_clearance >= 0.0` and then takes `rules.clearance.min(default_nc.clearance)`, **every default KiCad `.kicad_pro` file silently zeroes `board.rules.clearance` to `0.0 mm`**! Conversely, when `min_*` is omitted or `0.0`, `rules.*.min(default_nc.*)` silently clamps larger `Default` netclass values down to `DesignRules::default()`.
5. **Named netclasses evolved from KiCad 6 (`classes[].nets`) to KiCad 7 (`netclass_patterns` + string `netclass_assignments`) to KiCad 8–10 (priority-ordered composite `netclass_assignments` arrays + `netclass_patterns`).** Meanwhile, `rules.allow_blind_buried_vias` existed only in KiCad 6.0 (removed in KiCad 7.0 in favor of custom `.kicad_dru` rules; `allow_blind_vias` / `allow_buried_vias` do not exist in KiCad 7–10 `board.design_settings.rules`).

---

## Part A: KiCad 6–10 Keepout Restriction Flags & DRC Semantics

### A1. Exact S-Expression Schema (KiCad 6.0–10.0)

In KiCad's `.kicad_pcb` serializer (`pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp:2958-2963` on `10.0`), every rule area (`GetIsRuleArea() == true`) emits a `(keepout ...)` block with all five sub-tokens unconditionally:

```lisp
(keepout
  (tracks allowed|not_allowed)
  (vias allowed|not_allowed)
  (pads allowed|not_allowed)
  (copperpour allowed|not_allowed)
  (footprints allowed|not_allowed))
```

| Version | Parser file & line (`case T_keepout:`) | Sub-flags inside `(keepout ...)` | Sibling `(placement ...)` token |
|---|---|---|---|
| **6.0** (`2bc8c0ace5`) | `pcbnew/plugins/kicad/pcb_parser.cpp:5245` | `tracks`, `vias`, `copperpour`, `pads`, `footprints` | No |
| **7.0** (`8ad2755ae3`) | `pcbnew/plugins/kicad/pcb_parser.cpp:5806` | `tracks`, `vias`, `copperpour`, `pads`, `footprints` | No |
| **8.0** (`d7388e2a70`) | `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp:5890` | `tracks`, `vias`, `copperpour`, `pads`, `footprints` | No |
| **9.0** (`ce707d0a6c`) | `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp:7061` | `tracks`, `vias`, `copperpour`, `pads`, `footprints` | **Yes** |
| **10.0** (`d0f053dd52`) | `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp:8370` | `tracks`, `vias`, `copperpour`, `pads`, `footprints` | **Yes** |
| **master** (`d86b1a33c4`) | `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp:10186` | `tracks`, `vias`, `copperpour`, `pads`, `footprints` | **Yes** |

**Key schema notes:**
- **No new sub-flags inside `(keepout ...)` were added in KiCad 8, 9, or 10.** Unknown sub-tokens inside `(keepout ...)` are a parse error (`Expecting( "tracks, vias or copperpour" )`, `pcb_io_kicad_sexpr_parser.cpp:8430-8431`).
- **KiCad 9–10 `(placement ...)` sibling block (`pcb_io_kicad_sexpr_parser.cpp:8314-8368`, formatter lines 2965–2986):** Added in KiCad 9.0 for multichannel / placement rule areas:
  ```lisp
  (placement (enabled yes|no) (sheetname "...") | (component_class "...") | (group "..."))
  ```
  Parsing `(placement ...)` sets `zone->SetIsRuleArea(true)` even if no `(keepout ...)` token is present. Such placement-only rule areas (or named rule areas used solely by custom `.kicad_dru` rules with all five keepout flags set to `allowed`) have `HasKeepoutParametersSet() == false` (`pcbnew/zone.h:708-711`) and do **not** generate any keepout DRC rule (`pcbnew/drc/drc_engine.cpp:122-148`).
- **Net code:** Rule areas never carry a net (`pcb_io_kicad_sexpr_parser.cpp:8692-8695` forces `NETINFO_LIST::UNCONNECTED` whenever `zone->GetIsRuleArea()` is true).
- **Internal method rename in KiCad 10:** `GetDoNotAllowCopperPour()` (KiCad 6–9) was renamed to `GetDoNotAllowZoneFills()` (KiCad 10), while the S-expression token remains `(copperpour ...)`.

### A2. Exact Defaults When Sub-Flags Are Omitted

Tracing object construction in `parseZONE()` (`pcb_io_kicad_sexpr_parser.cpp:8026`) → `ZONE::ZONE()` (`pcbnew/zone.cpp:88-91`) → `ZONE_SETTINGS::ZONE_SETTINGS()` (`pcbnew/zone_settings.cpp:84-90`) → `case T_keepout:` (`pcb_io_kicad_sexpr_parser.cpp:8370-8376`) across **all** branches `6.0`–`10.0` and `master`:

1. `ZONE_SETTINGS::ZONE_SETTINGS()` initializes:
   ```cpp
   SetIsRuleArea( false );
   SetDoNotAllowZoneFills( false );  // SetDoNotAllowCopperPour( false ) in 6.0-9.0
   SetDoNotAllowVias( true );
   SetDoNotAllowTracks( true );
   SetDoNotAllowPads( true );
   SetDoNotAllowFootprints( false );
   ```
2. On encountering `(keepout ...)`, the parser runs:
   ```cpp
   case T_keepout:
       zone->SetIsRuleArea( true );
       // Initialize these two because their tokens won't appear in older files:
       zone->SetDoNotAllowPads( false );
       zone->SetDoNotAllowFootprints( false );
   ```
   It does **not** reset `tracks`, `vias`, or `copperpour`.

Consequently, when a `(keepout ...)` block omits a sub-flag (e.g., pre-KiCad 6 boards or hand-authored/third-party `.kicad_pcb` files), KiCad's effective defaults are **asymmetric**:

| Sub-flag | `ZONE_SETTINGS` initial value | Reset in `case T_keepout:`? | Effective default if omitted inside `(keepout ...)` |
|---|---|---|---|
| `(tracks ...)` | `not_allowed` (`true`) | No | **`not_allowed`** (blocks tracks) |
| `(vias ...)` | `not_allowed` (`true`) | No | **`not_allowed`** (blocks vias) |
| `(pads ...)` | `not_allowed` (`true`) | **Yes → `false`** | **`allowed`** |
| `(copperpour ...)` | `allowed` (`false`) | No | **`allowed`** |
| `(footprints ...)` | `allowed` (`false`) | **Yes → `false`** | **`allowed`** |

*(Caveat: because `ZONE::ZONE` copies `board->GetDesignSettings().GetDefaultZoneSettings()`, in a fresh board load those equal `ZONE_SETTINGS()`; if a `(zone ...)` lives inside a footprint with no `(keepout ...)` token at all, `zone.cpp:85-86` sets `SetIsRuleArea(true)` and leaves `ZONE_SETTINGS` defaults intact, though KiCad's serializer always emits `(keepout ...)` for footprint zones.)*

### A3. KiCad DRC & Zone-Fill Semantics for Partial Keepouts

In `DRC_ENGINE::loadImplicitRules()` (`pcbnew/drc/drc_engine.cpp:588-666` on `10.0`), every board-level and footprint-level rule area where `isKeepoutZone(zone, true)` returns `true` (at least one of the 5 flags is `not_allowed`) synthesizes one implicit `DISALLOW_CONSTRAINT` rule:
- **Condition:** `A.intersectsKeepout('<zone-uuid>')` (`drc_engine.cpp:626-627`)
- **Layers:** `rule->m_LayerCondition = zone->GetLayerSet()` (`drc_engine.cpp:629`)
- **Bitmask (`drc_engine.cpp:631-650`):**
  - `GetDoNotAllowTracks()` → `DRC_DISALLOW_TRACKS`
  - `GetDoNotAllowVias()` → `DRC_DISALLOW_VIAS`
  - `GetDoNotAllowPads()` → `DRC_DISALLOW_PADS`
  - `GetDoNotAllowZoneFills()` → `DRC_DISALLOW_ZONES`
  - `GetDoNotAllowFootprints()` → `DRC_DISALLOW_FOOTPRINTS`

In `EvalRules()` (`drc_engine.cpp:1662-1760`), each item `a` is mapped to its own bitmask `mask`, and the rule is skipped whenever `(c->constraint.m_DisallowFlags & mask) == 0` or `!(c->layerTest & itemLayers).any()`. Every restriction flag is therefore **strictly independent**:

| Board Feature | Flag Required to Block | Exact KiCad DRC & Fill Semantics |
|---|---|---|
| **Tracks & Arcs** (`PCB_TRACE_T`, `PCB_ARC_T`) | `tracks not_allowed` | Checked via dedicated `antiTrackKeepouts` R-tree (`drc_test_provider_disallow.cpp:89-93, 213-227, 245-263`) using `keepout->Outline()->Collide(track->GetEffectiveShape(), 0)` (zero clearance inflation — regression-tested in `test_drc_keepout_disallow.cpp:184-221`). Tracks/arcs are skipped on the implicit `EvalRules` path (`drc_test_provider_disallow.cpp:280-281`) to avoid duplicate markers while still reporting every crossing. |
| **Vias** (`PCB_VIA_T`) | `vias not_allowed` | Checked via `EvalRules` (`intersectsKeepout`) on `via->GetEffectiveShape(layer)` across layers in `keepout.layers ∩ via.layers` (`pcbexpr_functions.cpp:840-886, 658-664`), against keepout outline deflated by `DRCEpsilon` (`500 nm`). **Version nuance:** In KiCad 6.0–9.0 (`drc_engine.cpp:947-957` in 6.0 through `1201-1211` in 9.0), `PCB_VIA_T` always set `DRC_DISALLOW_VIAS` (plus `DRC_DISALLOW_BB_VIAS` / `DRC_DISALLOW_MICRO_VIAS`), so `(vias not_allowed)` blocked **Through-Vias**, **Blind/Buried Vias**, and microvias alike. In KiCad 10.0 (`drc_rule.h:88-116`, `drc_engine.cpp:636-637, 1678-1690`), KiCad split `DRC_DISALLOW_THROUGH_VIAS`, `DRC_DISALLOW_BLIND_VIAS`, `DRC_DISALLOW_BURIED_VIAS`, `DRC_DISALLOW_MICRO_VIAS` and aliased `DRC_DISALLOW_VIAS = DRC_DISALLOW_THROUGH_VIAS`, leaving `(vias not_allowed)` matching only through-vias in 10.0. |
| **Pads** (`PCB_PAD_T`) | `pads not_allowed` | Checked via `EvalRules` (`intersectsKeepout`) on `pad->GetEffectiveShape(layer)` for every layer in `keepout.layers ∩ pad.layers` (`pcbexpr_functions.cpp:658-664`). Note that footprint self-exclusion (`drc_engine.cpp:1666`: `a == c->implicitKeepoutZone->GetParentFootprint()`) tests the footprint item itself; pads inside a footprint are normally kept outside the footprint's own `pads not_allowed` keepouts. |
| **Filled Copper Zones** (`PCB_ZONE_T`, non-teardrop) | `copperpour not_allowed` | **Zone filler (`pcbnew/zone_filler.cpp:2543-2552`):** Only rule areas with `GetDoNotAllowZoneFills() == true` are subtracted as holes from non-teardrop copper pours, with **0 extra clearance** (`TransformSmoothedOutlineToPolygon(aHoles, 0, ...)`).<br>**DRC (`drc_test_provider_disallow.cpp:84-166`, `pcbexpr_functions.cpp:523-558, 626-652`):** Unfilled zones (`!zone->IsFilled()`) are **ignored**. Filled zones are collided against the keepout outline **deflated by `GetDRCEpsilon()`** (`0.0005 mm = 500 nm`, `common/advanced_config.cpp:247`) so flush cutouts along the keepout boundary do not false-positive. |
| **Teardrop Zones** (`PCB_ZONE_T` with `IsTeardropArea()`) | **`tracks not_allowed`** (NOT `copperpour`!) | Exempt from keepout subtraction during zone fill (`zone_filler.cpp:2546`: `&& !aZone->IsTeardropArea()`). In DRC (`drc_engine.cpp:1706-1713`), KiCad explicitly maps teardrop zones to **`DRC_DISALLOW_TRACKS`**, not `DRC_DISALLOW_ZONES`. |
| **Footprints** (`PCB_FOOTPRINT_T`) | `footprints not_allowed` | Checked via courtyard polygons (`F_CrtYd` / `B_CrtYd`) when keepout touches front/back layers (`pcbexpr_functions.cpp:581-624`, `drc_engine.cpp:1732-1741`). A footprint's own child keepout **never** flags its parent footprint (`drc_engine.cpp:1666-1670`, `pcbexpr_functions.cpp:825`, `test_drc_keepout_disallow.cpp:124-168`). |

**Partial keepout examples in practice:**
- **Pour-only keepout (`copperpour not_allowed`, others `allowed`):** Used heavily for plane splits, antenna/inductor copper cutouts, and P-CAD/Altium `polyCutOut` imports (`dev-docs.kicad.org/en/import-formats/pcad/index.html`). Tracks, vias, and pads may freely cross the region; only non-teardrop **Filled Copper Zones** are excluded.
- **Via-only keepout (`vias not_allowed`, others `allowed`):** Tracks, pads, and copper pours pass freely; only vias on overlapping layers are disallowed.
- **Track-only keepout (`tracks not_allowed`, others `allowed`):** Vias, pads, and copper pours pass freely; only tracks/arcs (and teardrop zones) on overlapping layers are disallowed.

---

## Part B: `.kicad_pro` Design Rule Schema & Precedence (KiCad 6–10)

### B1. Architectural Split: Hard DRC Minimums vs. Default Routing Targets

KiCad's official documentation (*Board Setup → Constraints* & *Net Classes*, `docs.kicad.org/{6.0,9.0,master}/en/pcbnew/pcbnew.html`) and `DRC_ENGINE` (`pcbnew/drc/drc_engine.cpp:165-462, 1189-1215, 1856-2078`) enforce a clean two-layer architecture:

1. **`board.design_settings.rules` ("Board Setup → Constraints") = Hard Board-Wide DRC Minimums (Fabrication Floor):**
   - Synthesized as implicit `BOARD_SETUP_CONSTRAINT` rules setting `Min` (`drc_engine.cpp:172-254`):
     - `min_clearance` (`m_MinClearance`) — absolute floor on copper-to-copper **Edge-to-Edge Clearance**
     - `min_track_width` (`m_TrackMinWidth`) — hard minimum track width (`TRACK_WIDTH_CONSTRAINT.Min`)
     - `min_via_diameter` (`m_ViasMinSize`) — hard minimum non-microvia diameter (`VIA_DIAMETER_CONSTRAINT.Min`)
     - `min_through_hole_diameter` (`m_MinThroughDrill`) — hard minimum through-hole/via drill diameter (`HOLE_SIZE_CONSTRAINT.Min`)
     - `min_via_annular_width` (`m_ViasMinAnnularWidth`) — hard minimum via annular ring (`ANNULAR_WIDTH_CONSTRAINT.Min`)
     - `min_copper_edge_clearance` (`m_CopperEdgeClearance`) — hard minimum copper-to-`Edge.Cuts` clearance (`EDGE_CLEARANCE_CONSTRAINT.Min`; sentinel `-0.01` means legacy pre-6.0 edge-cut thickness mode, `board_design_settings.cpp:332-336`)
     - Additional board constraints: `min_connection`, `min_microvia_diameter`, `min_microvia_drill`, `min_hole_to_hole`, `min_hole_clearance`, `min_silk_clearance`, `min_groove_width` (KiCad 9+), `min_resolved_spokes` (KiCad 7+), `min_text_height`, `min_text_thickness`.
2. **`net_settings.classes` ("Board Setup → Net Classes", including `"Default"`) = Mixed Role!**
   - **`clearance` IS a DRC minimum (`Min`):** `drc_engine.cpp:286-288` emits `CLEARANCE_CONSTRAINT` with `SetMin(nc->GetClearance())`.
   - **`track_width`, `via_diameter`, `via_drill` (and `diff_pair_width`, `diff_pair_gap`, `microvia_drill`) are ONLY routing targets (`Opt`), NOT DRC minimums!**
     - Verified verbatim in `drc_engine.cpp:307-310` (`TRACK_WIDTH_CONSTRAINT`: `SetMin(bds.m_TrackMinWidth); SetOpt(nc->GetTrackWidth());`), lines `377-380` (`VIA_DIAMETER_CONSTRAINT`: `SetMin(bds.m_ViasMinSize); SetOpt(nc->GetViaDiameter());`), and lines `394-397` (`HOLE_SIZE_CONSTRAINT`: `SetMin(bds.m_MinThroughDrill); SetOpt(nc->GetViaDrill());`).
     - All three DRC test providers (`drc_test_provider_track_width.cpp:104-113`, `drc_test_provider_via_diameter.cpp:104-113`, `drc_test_provider_hole_size.cpp:217-226`) test **only** `HasMin() && actual < Min()` and `HasMax() && actual > Max()`. They **never** flag a violation against `Opt()`.
     - KiCad's interactive router uses `GetDefaultNetclass()` / the active net's effective netclass `track_width`, `via_diameter`, `via_drill` as default routing sizes (`board_design_settings.cpp:1506-1547`).
     - Official user manual (`docs.kicad.org/9.0/en/pcbnew/pcbnew.html`): *"These widths and sizes are considered the default, or optimal, sizes for that net class. They are not minimum or maximum values. Manually changing the track width or via size to a different value from that defined in the Net Classes section will not result in a DRC violation."*
     - *(Minor upstream quirk: `drc_engine.cpp:411-414` on `10.0` calls `SetMin(nc->GetuViaDiameter())` immediately after `SetMin(bds.m_MicroViasMinSize)` for microvias, whereas microvia drill at line `430` uses `SetOpt`.)*

### B2. Built-in Defaults When Keys Are Omitted Across KiCad 6.0–10.0

All numeric length values in `.kicad_pro` are in **millimeters** (`PARAM_SCALED<int>` with `pcbIUScale.MM_PER_IU` in `board_design_settings.cpp:269-336` and `getInPcbUnits` in `common/project/net_settings.cpp:44-51`).

#### `board.design_settings.rules` Defaults (`include/board_design_settings.h`, `pcbnew/board_design_settings.cpp`)

| JSON Key (`board.design_settings.rules.*`) | KiCad 6.0 | KiCad 7.0 | KiCad 8.0 | KiCad 9.0 | KiCad 10.0 | Role in KiCad DRC |
|---|---:|---:|---:|---:|---:|---|
| `min_clearance` | **`0.0`** | **`0.0`** | **`0.0`** | **`0.0`** | **`0.0`** | Hard copper clearance floor (`max`ed with netclass/local) |
| `min_track_width` | `0.2` | **`0.0`** | **`0.0`** | **`0.0`** | `0.2` | Hard min track width (`DRCE_TRACK_WIDTH`) |
| `min_via_diameter` | `0.4` | `0.5` | `0.5` | `0.5` | `0.5` | Hard min non-microvia diameter (`DRCE_VIA_DIAMETER`) |
| `min_through_hole_diameter` | `0.3` | `0.3` | `0.3` | `0.3` | `0.3` | Hard min pad/via drill (`DRCE_DRILL_OUT_OF_RANGE`) |
| `min_via_annular_width` | `0.05`* | `0.10`* | `0.10`* | `0.10`* | `0.10`* | Hard min annular ring (`DRCE_ANNULAR_WIDTH`) |
| `min_copper_edge_clearance` | `0.01` | `0.5` | `0.5` | `0.5` | `0.5` | Hard min copper-to-`Edge.Cuts` (`DRCE_EDGE_CLEARANCE`; `-0.01` = legacy) |
| `min_hole_clearance` | `0.25` | `0.25` | `0.25` | `0.25` | `0.25` | Hard min copper-to-drilled-hole (`HOLE_CLEARANCE_CONSTRAINT`) |
| `min_hole_to_hole` | `0.25` | `0.25` | `0.25` | `0.25` | `0.25` | Hard min drill-edge to drill-edge web (`HOLE_TO_HOLE_CONSTRAINT`) |
| `min_microvia_diameter` / `min_microvia_drill` | `0.2` / `0.1` | `0.2` / `0.1` | `0.2` / `0.1` | `0.2` / `0.1` | `0.2` / `0.1` | Hard min microvia diameter / drill |
| `allow_blind_buried_vias` / `allow_microvias` | `false` / `false` | **Removed** | **Removed** | **Removed** | **Removed** | KiCad 6.0 synthesized `DRC_DISALLOW_BB_VIAS` / `MICRO_VIAS` (`drc_engine.cpp:208-224` on `6.0`); KiCad 7–10 removed these keys (via-type disallowance uses `.kicad_dru` rules; `project_file.cpp:429-430` only migrates KiCad 5 `.pro` INI files). |

*\*`m_ViasMinAnnularWidth` initializes in the constructor (`board_design_settings.cpp:154`) to `(DEFAULT_VIASMINSIZE - DEFAULT_MINTHROUGHDRILL) / 2` (`0.05 mm` in 6.0; `0.10 mm` in 7–10), though `PARAM_SCALED` registration at line `282` passes `DEFAULT_VIASMINSIZE` as its parameter reset value.*

#### `net_settings.classes["Default"]` Defaults (`common/netclass.cpp:40-48`)

| JSON Key (`net_settings.classes[].*`) | KiCad 6.0 | KiCad 7.0–10.0 | Role in KiCad |
|---|---:|---:|---|
| `clearance` | `0.2` | `0.2` | **DRC minimum** (floor-clamped by `rules.min_clearance`) |
| `track_width` | `0.25` | `0.2` | **Routing target (`Opt`)**, not DRC minimum |
| `via_diameter` | `0.8` | `0.6` | **Routing target (`Opt`)**, not DRC minimum |
| `via_drill` | `0.4` | `0.3` | **Routing target (`Opt`)**, not DRC minimum |
| `microvia_diameter` / `microvia_drill` | `0.3` / `0.1` | `0.3` / `0.1` | Microvia routing target |
| `diff_pair_width` / `diff_pair_gap` / `diff_pair_via_gap` | `0.2` / `0.25` / `0.25` | `0.2` / `0.25` / `0.25` | Diff-pair routing targets (coupled gap may override netclass clearance down to `min_clearance`, `drc_engine.cpp:347-363, 2070-2075`) |

Named netclasses are constructed with `aInitWithDefaults = false` (`net_settings.cpp:133`), so any omitted or `null` JSON field stays unset (`std::nullopt`) and inherits from lower-priority constituent classes or `"Default"` (`net_settings.cpp:1093-1189`).

### B3. Zero Values, Omissions, and Conflict Resolution

1. **What `0.0` means in `board.design_settings.rules.min_*`:**
   - Every `min_*` field accepts `0.00` as its valid lower bound (`board_design_settings.cpp:271-330`, `panel_setup_constraints.cpp:128-135`).
   - Setting `min_* = 0.0` means **"no board-wide minimum floor enforced for this constraint"** (positive feature widths/drills/clearances never satisfy `actual < 0`).
   - Crucially, **`min_clearance = 0.0` is KiCad's default in every newly created `.kicad_pro` file**, and **`min_track_width = 0.0` was KiCad's default throughout KiCad 7.0–9.0**. A `0.0` value in `min_clearance` does **not** mean "0 mm clearance is allowed between nets"; it means "defer entirely to the netclass clearances (default `0.2 mm`)".
2. **Exact conflict resolution rules in KiCad DRC (`drc_engine.cpp`):**
   - **Copper-to-copper clearance** (without explicit `.kicad_dru` custom rules):
     - Netclass rules are sorted ascending by `Min()` (`drc_engine.cpp:450-455`) or evaluated via the fast path (`drc_engine.cpp:1857-1913`), so between copper items `A` and `B` the **larger** of their two effective netclass clearances wins.
     - Local clearances on pads, footprints, or **Zone Outlines** are then `max`-ed in (`drc_engine.cpp:1989-2041`).
     - Finally, KiCad clamps **upward** to `m_MinClearance` (`drc_engine.cpp:2054-2059`, and line `1193-1201` for local overrides):
       $$\text{effective\_clearance}(A, B) = \max\bigl(\text{rules.min\_clearance},\; \text{nc}(A).\text{clearance},\; \text{nc}(B).\text{clearance},\; \text{local}(A),\; \text{local}(B)\bigr)$$
     - Thus: if `min_clearance = 0.20 mm` and a netclass sets `clearance = 0.10 mm`, DRC enforces **`0.20 mm`**. If `min_clearance = 0.00 mm` (default) or `0.15 mm` and a netclass sets `clearance = 0.25 mm`, DRC enforces **`0.25 mm`**.
     - *(Note on explicit `.kicad_dru` custom rules: `drc_engine.cpp:1925-1926` returns early when an explicit non-implicit rule matches before reaching the post-loop `m_MinClearance` clamp at line 2054, whereas the user manual states no rule may go below Board Setup Constraints. For `.kicad_pro` alone — which contains only Board Setup Constraints + Net Classes — `max(min_clearance, nc.clearance)` is exact.)*
   - **Track width, via diameter, via drill:**
     - `rules.{min_track_width, min_via_diameter, min_through_hole_diameter}` are the **only** implicit DRC minimums (`Min`).
     - `net_settings.classes[].{track_width, via_diameter, via_drill}` populate **`Opt`** (routing targets) and never relax or tighten the DRC `Min`.
     - If a board has `min_track_width = 0.15 mm` and `Default.track_width = 0.25 mm`, both are consistent: routing defaults to `0.25 mm`, while DRC accepts neckdown tracks down to `0.15 mm`.
     - Conversely, if a user misconfigures `Default.track_width = 0.15 mm < min_track_width = 0.20 mm`, KiCad DRC flags a `0.15 mm` track against the `0.20 mm` floor; a DRC-clean router must therefore route at `>= max(min_track_width, target_width)`.
   - **Copper-to-board-edge clearance (`min_copper_edge_clearance`):**
     - Exists only in `board.design_settings.rules` (not in netclasses). `0.0` disables the edge clearance check; `-0.01` selects pre-6.0 legacy edge-cut thickness mode.
   - **Via annular ring (`min_via_annular_width`):**
     - Enforces `(via_diameter - via_drill) / 2 >= min_via_annular_width` independently of `min_via_diameter` and `min_through_hole_diameter` (`drc_test_provider_annular_width.cpp:319-333`).

### B4. Named Netclasses, `netclass_assignments`, and `netclass_patterns` Across KiCad 6–10

`common/project/net_settings.cpp` documents five schema versions (lines 40–41, 342–345, 385–498):

| Schema Version | KiCad Release | Assignment Representation in `.kicad_pro` (`net_settings`) |
|---|---|---|
| **v0–v2** | KiCad 6.0 | Per-class `classes[].nets` array of net names (and/or `netclass_assignments: { "Net": "Class" }`); single netclass per net. |
| **v3** | KiCad 7.0 (`migrateSchema2to3`, lines 414–444) | Migrates `classes[].nets` to `netclass_patterns: [{"pattern": "...", "netclass": "..."}]` (glob/bus patterns); `netclass_assignments` maps `"Net": "Class"` (single string). |
| **v4** | KiCad 8.0–9.0 (`migrateSchema3to4`, lines 447–483) | Adds integer `classes[].priority` (lower number = higher priority; `"Default"` = `INT_MAX`). Migrates `netclass_assignments` values from string to **array of strings** (`"Net": ["ClassA", "ClassB"]`), enabling composite netclasses. |
| **v5** | KiCad 10.0 (`migrateSchema4to5`, lines 486–498) | Adds `classes[].tuning_profile` string. |

**Effective netclass resolution (`NET_SETTINGS::GetEffectiveNetClass` & `makeEffectiveNetclass`, `net_settings.cpp:772-1190`):**
1. Collect **all** matching netclasses for `net_name` from **both** `netclass_assignments[net_name]` (exact lookup, lines 824–841) **and** every matching entry in `netclass_patterns` (literal or wildcard/bus match, lines 844–873).
2. If none match, return `"Default"` (lines 876–918).
3. Sort all matched netclasses by **ascending `priority`** (lower integer = higher priority; tie-break alphabetically by class name, lines 977–990).
4. Merge parameters from lowest priority to highest priority so the **highest-priority class specifying a non-null value for a field wins** (lines 993–1091).
5. Any parameter still unset after merging falls back to `"Default"` (`addMissingDefaults`, lines 1093–1189).

---

## Part C: Cross-Reference Against Current `pcb-router-rs` (`main @ b299ecb`)

### C1. Keepout Gaps (`crates/pcb-core`, `crates/pcb-io`, `crates/pcb-drc`, `crates/pcb-router-grid`)

1. **`Keepout` has no restriction flags (`crates/pcb-core/src/board.rs:183-190`):** Only stores `name`, `rect`, `polygon`, `layers`.
2. **`parse_keepout_zone` drops pour-only keepouts and inverts omitted-flag defaults (`crates/pcb-io/src/kicad.rs:744-776`):**
   - Lines 753–759 check only `tracks == Some("not_allowed")` and `vias == Some("not_allowed")` and return `None` if neither is true. This **silently drops** pour-only keepouts (`copperpour not_allowed`, `tracks/vias allowed`) and pad-only keepouts (`pads not_allowed`), and reverses KiCad's `not_allowed` default when `(tracks ...)` or `(vias ...)` is omitted.
   - Does not guard against KiCad 9–10 placement-only rule areas that lack `(keepout ...)` (harmless today because `find_child_in(zone, "keepout")?` returns `None`, which matches KiCad's `HasKeepoutParametersSet() == false`).
3. **Indiscriminate enforcement in DRC & router:**
   - `crates/pcb-drc/src/lib.rs` enforces every `Keepout` against tracks (lines 323–348), vias (lines 450–476), **and** filled copper zones (lines 943–966) — causing false positives on track-only, via-only, or pour-allowed keepouts.
   - `crates/pcb-drc/src/lib.rs` does not check pads against keepouts, nor does it distinguish teardrop `FilledZone`s (`tracks` flag in KiCad, exempt from `copperpour` keepouts).
   - `crates/pcb-router-grid/src/lib.rs:850-875` stamps every `Keepout` into both `static_track_blocked` and `static_via_blocked` regardless of `tracks` vs `vias` vs `copperpour` flags.

### C2. `.kicad_pro` Rule Precedence Bugs (`crates/pcb-io/src/kicad.rs:1633-1771`)

1. **CRITICAL — Default `min_clearance = 0.0` zeroes `board.rules.clearance` (`kicad.rs:1648-1653, 1729-1731`):**
   - `apply_kicad_pro_rules` sets `rules.clearance = Nm::from_mm(0.0)` when `rules.min_clearance` is `0.0` (KiCad's universal out-of-the-box default!), and then computes `rules.clearance = rules.clearance.min(default_nc.clearance)` → `0.0.min(0.2) = 0.0 mm`!
   - Per KiCad `drc_engine.cpp:2054-2059`, clearance precedence MUST be **`max(min_clearance, Default.clearance)`**, never `min`.
2. **Default netclass silently clamped down to `DesignRules::default()` (`kicad.rs:1724-1740`):**
   - Because `rules` starts initialized to `DesignRules::default()` (`0.25 / 0.20 / 0.60 / 0.30 mm`), if `.kicad_pro` omits `rules.min_track_width` (or sets it to KiCad 7–9's default `0.0`, which `v > 0.0` skips) while `Default` netclass specifies `track_width = 0.30 mm`, `rules.trace_width.min(0.30)` silently clamps it down to `0.25 mm`! Same for `via_diameter > 0.60 mm` and `via_drill > 0.30 mm`.
3. **Conflation of DRC minimums vs. routing targets (`DesignRules` in `crates/pcb-core/src/board.rs:203-216`):**
   - Today `DesignRules` has a single `trace_width`, `via_diameter`, `via_drill` used both as DRC minimums (`pcb-drc`) and router defaults (`pcb-router-grid`).
   - When `.kicad_pro` has `min_track_width = 0.15 mm` and `Default.track_width = 0.25 mm`:
     - Using `min(0.15, 0.25) = 0.15 mm` matches KiCad's DRC floor (so reference tracks at `0.15 mm` pass DRC), but causes `pcb-router-grid` to route at the fab minimum (`0.15 mm`) instead of the design's `Default` width (`0.25 mm`).
     - Using `max(0.15, 0.25) = 0.25 mm` matches KiCad's routing target, but causes `pcb-drc` to falsely reject valid necked-down reference tracks between `0.15 mm` and `0.25 mm`.
   - Ticket [#66](https://github.com/domesticmouse/pcb-router-rs/issues/66) must decide whether `DesignRules` keeps a single field per dimension (with explicit precedence between `min_*` and `Default`) or separates DRC minimums from preferred routing dimensions.
4. **Named netclass & via-policy gaps (`kicad.rs:1676-1690, 1747-1768`):**
   - `apply_kicad_pro_rules` only reads `netclass_assignments` (and only `arr.first()`), ignoring `netclass_patterns`, KiCad 6 `classes[].nets`, `priority`-ordered composite netclass merging, and `rules.min_clearance` floor clamping on named netclass clearances (`max(min_clearance, nc.clearance)`).
   - Named netclass `track_width` is stored in `Net::trace_width`, which `pcb-drc` enforces as a hard minimum (`TooNarrow`), whereas KiCad treats it as a routing target (`Opt`).
   - `kicad.rs:1683-1689` looks for `rules.allow_blind_vias` / `rules.allow_buried_vias` in `.kicad_pro`, which do not exist in KiCad 7–10 `board.design_settings.rules` (only KiCad 6.0 had `rules.allow_blind_buried_vias`).

---

## Summary of Design Inputs for Ticket #66

1. **Keepout restriction model (`Keepout` in `pcb-core`, `pcb-io`, `pcb-drc`, `pcb-router-grid`):**
   - Model per-feature restriction flags (`tracks`, `vias`, `copperpour`, and decide whether to include `pads` — `footprints` has no courtyard model in `pcb-core` today).
   - When parsing KiCad `(keepout ...)`, preserve KiCad's omitted-sub-flag defaults (`tracks=true`, `vias=true`, `pads=false`, `copperpour=false`, `footprints=false`), keep any zone where at least one modeled flag is `true` (do not drop pour-only keepouts!), and ignore keepouts whose modeled flags are all `false`.
   - Enforce each flag only against its matching feature in `pcb-drc` (tracks→`blocks_tracks`, vias→`blocks_vias`, filled pours→`blocks_pours`, pads→`blocks_pads` if modeled; decide whether teardrops follow KiCad's `tracks` mapping or remain exempt) and `pcb-router-grid` (`static_track_blocked`←`blocks_tracks`, `static_via_blocked`←`blocks_vias`, leaving pour-only keepouts passable to tracks/vias!).
   - Keep `Keepout` blocking all via spans overlapping `keepout.layers` (KiCad 6–9 semantics) rather than reproducing KiCad 10's `DRC_DISALLOW_VIAS = DRC_DISALLOW_THROUGH_VIAS` quirk.
2. **`.kicad_pro` rule precedence (`apply_kicad_pro_rules` and `DesignRules`):**
   - **Clearance:** Always resolve as `max(rules.min_clearance, Default.clearance)` (treating omitted `min_clearance` as `0.0` and omitted `Default.clearance` as `0.2 mm` when `.kicad_pro` is present, and clamping every named netclass clearance up to `min_clearance`). Never use `.min()` on clearance!
   - **Width / via diameter / via drill:** Decide in [#66](https://github.com/domesticmouse/pcb-router-rs/issues/66) between:
     - *(Option 1 — Split floor vs. target)* Separating `DesignRules` DRC minimums (`min_track_width`, `min_via_diameter`, `min_via_drill`) from routing targets (`Default` netclass `track_width`, `via_diameter`, `via_drill`, clamped `>= min_*`), matching KiCad faithfully; or
     - *(Option 2 — Single-value `DesignRules`)* Tracking explicit presence (`Option<Nm>`) instead of mutating over `DesignRules::default()`, and choosing a clear documented precedence between `rules.min_*` (> 0) and `Default` netclass without ever clamping against `DesignRules::default()`.
   - **Edge clearance & annular ring:** `rules.min_copper_edge_clearance` (`>= 0.0`, ignoring `-0.01` legacy sentinel) is authoritative when present; decide whether to enforce `min_via_annular_width` (or ensure `(via_diameter - via_drill)/2 >= min_via_annular_width`).
   - **Named netclasses:** Decide scope of `netclass_patterns` (glob/literal matching), composite multi-class `priority` merging, and whether `Net::trace_width` remains a DRC minimum or routing target.
