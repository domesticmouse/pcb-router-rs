# Research: KiCad 6–10 Per-Net Trace Width & Neckdown Rule Formats and Fixture Inventory

**Ticket:** [#151](https://github.com/domesticmouse/pcb-router-rs/issues/151) (`wayfinder:research`)
**Map:** [#150](https://github.com/domesticmouse/pcb-router-rs/issues/150) (Map: Variable-width trace routing — power traces, width sourcing, and neckdown)
**Builds on:** [`docs/research/kicad-keepouts-and-pro-rules.md`](kicad-keepouts-and-pro-rules.md) (KiCad 6–10 `.kicad_pro` floor vs. target precedence and netclass resolution)

**Primary sources audited:**
- **Upstream KiCad source (`KiCad/kicad-source-mirror`):**
  - Branches verified: `6.0` (`2bc8c0ace5`), `7.0` (`8ad2755ae3`), `8.0` (`d7388e2a70`), `9.0` (`ce707d0a6c`), `10.0` (`cb33f06c1a`), and `master` (`1ed62b5336`).
  - `.kicad_pro` netclasses & board design settings: `include/netclass.h`, `common/project/net_settings.cpp`, `pcbnew/board_design_settings.cpp`.
  - `.kicad_dru` custom rules parser, AST, DRC evaluation, and expression selectors: `pcbnew/drc/drc_rule_parser.cpp` (`7.0`, `8.0`, `9.0`, `10.0`), `pcbnew/drc/drc_rule.h`, `pcbnew/drc/drc_engine.cpp`, `pcbnew/drc/drc_test_provider_track_width.cpp`, `pcbnew/pcbexpr_functions.cpp`, `pcbnew/pcbexpr_evaluator.cpp`.
  - `.kicad_pcb` S-expression parser & serializer (legacy `(net_class ...)` and KiCad 6–10 omission): `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp` (`10.0`), `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp` (`10.0`), `pcbnew/plugins/kicad/pcb_parser.cpp` (`6.0`).
- **Official KiCad documentation:**
  - PCB Editor User Manual — *Custom Design Rules* (`docs.kicad.org/{7.0,8.0,9.0,10.0}/en/pcbnew/pcbnew.html`).
  - S-Expression Board File Format (`dev-docs.kicad.org/en/file-formats/sexpr-pcb/index.html`).
- **Local codebase & fixtures audited:**
  - `crates/pcb-io/src/kicad/rules.rs`
  - All 10 boards in `fixtures/kicad/*.kicad_pcb` and `fixtures/kicad/manifest.json`.

---

## Executive Summary

1. **`.kicad_pro` has no neckdown or pad-entry width fields; `crates/pcb-io/src/kicad/rules.rs` already parses every single-ended per-net trace-width mechanism in `.kicad_pro` (KiCad 6–9).** Neither `net_settings.classes[]` nor `board.design_settings.rules` defines neckdown, taper, or pad-entry width rules. The only unparsed width-related fields in `.kicad_pro` are differential-pair widths (`diff_pair_width`, out of scope for #150), schematic-only `wire_width`/`bus_width`, UI dropdown presets (`board.design_settings.track_widths`), and KiCad 10's schema-v5 `tuning_profile` (which synthesizes per-layer exact-width impedance rules).
2. **`.kicad_dru` custom rules are the sole KiCad mechanism for per-net `min`/`max` width enforcement and spatial neckdown.** Syntax is `(constraint track_width (min <v>) (opt <v>) (max <v>))` inside `(rule "<name>" (layer ...) (severity ...) (condition "<expr>") ...)` — unchanged across KiCad 7–10. KiCad has no dedicated neckdown constraint; neckdown is authored by placing a narrower `track_width` rule **later in the `.kicad_dru` file** (last matching rule wins; there is no `priority` keyword) gated by spatial/footprint selectors such as `A.intersectsCourtyard('U3')` or `A.intersectsArea('BGA')`.
3. **KiCad 6–10 `.kicad_pcb` files embed zero netclass metadata.** Legacy KiCad 5 `(net_class ...)` blocks are still parsed on load for backward compatibility, but KiCad 6–10 never write them (`pcb_io_kicad_sexpr.cpp:2654`). Without a sibling `.kicad_pro` or `.kicad_dru`, the only per-net width evidence in a standalone `.kicad_pcb` is the `(width <mm>)` on its routed `(segment ...)` and `(arc ...)` primitives.
4. **Fixture inventory across all 10 `fixtures/kicad/*.kicad_pcb` boards:**
   - **Zero** fixtures have sibling `.kicad_pro`/`.kicad_dru` files, legacy `(net_class ...)` blocks, or `(setup (trace_min ...))`. Nine are KiCad 10 (`version 20260206`); `sample_breakout` is KiCad 8 (`version 20240108`).
   - Board minimum trace width is **`0.25 mm`** on all 10 boards. Across 9 boards (`sample_breakout` has none), there are **62 wide-net instances** across 4 width tiers: **`0.30 mm`** (`EnvelopeFollower`, 6 nets), **`0.35 mm`** (`hi_hat` `GND`, 1 single segment), **`0.50 mm`** (8 Konstruct-8 boards, 27 power-rail nets), and **`0.80 mm`** (7 Konstruct-8 boards, 28 power-entry/protection nets).
   - **59 of 62 wide-net instances are 100% uniform width** (zero necked segments). Only 3 nets have multiple widths: `EnvelopeFollower` `+12V`/`-12V` (2 short `1.025 mm` `0.25 mm` axial stubs each on `SOIC-14` op-amp power pins) and `hi_hat` `GND` (1 `2.750 mm` `0.35 mm` via-to-via bridge).
5. **Pad geometry vs. wide trace widths across all 10 fixtures:** **Zero of 62 wide-net instances connect to a pad narrower than the net's trace width** (`min(pad_w, pad_h) > trace_width` everywhere: `0.60 mm` min pad on `0.30`/`0.50 mm` rails; `0.90 mm` min pad on `0.80 mm` rails). However, `0.50 mm` traces **cannot pass between adjacent `1.27 mm`-pitch SOIC pads** (`0.67 mm` edge gap) or `2.00 mm`-pitch radial cap pads (`0.40 mm` edge gap), and external fine-pitch boards (`TSSOP-0.65mm`, `QFN-0.5mm`, `0402`) routinely violate `trace_width <= pad_width`.

---

## Part A: KiCad 6–10 Per-Net Trace Width & Neckdown Rule Formats

### A1. `.kicad_pro`: Audit Against `crates/pcb-io/src/kicad/rules.rs`

`docs/research/kicad-keepouts-and-pro-rules.md` (Part B) already documents the `.kicad_pro` two-layer split (`board.design_settings.rules.min_*` as hard DRC floors vs. `net_settings.classes[].track_width` as routing target `Opt`) and netclass assignment schema evolution (KiCad 6 `classes[].nets` → KiCad 7 `netclass_patterns` + string `netclass_assignments` → KiCad 8–10 `priority`-ordered composite `netclass_assignments` arrays).

Auditing `include/netclass.h` (lines 134–293), `common/project/net_settings.cpp` (lines 79–175), and `pcbnew/board_design_settings.cpp` (lines 152–154, 277–279, 412–435, 1533–1547) on KiCad `10.0` (`cb33f06c1a`) confirms every width-related field in `.kicad_pro`:

| `.kicad_pro` JSON Path | KiCad C++ Field & Source | Parsed by `rules.rs`? | Role & Relevance to #150 |
|---|---|---|---|
| `board.design_settings.rules.min_track_width` | `m_TrackMinWidth` (`board_design_settings.cpp:277-279`) | **Yes** | Hard DRC minimum floor (`TRACK_WIDTH_CONSTRAINT.Min`, `drc_engine.cpp:175-177`). Default `0.2 mm` (KiCad 6, 10) or `0.0 mm` (KiCad 7–9). |
| `board.design_settings.track_widths` | `m_TrackWidthList` (`board_design_settings.cpp:412-435`) | No | Predefined track-width dropdown list for interactive manual routing (`GetCurrentTrackWidth()`, line 1546). **Not** a per-net rule or DRC constraint. |
| `net_settings.classes[].track_width` | `NETCLASS::m_TrackWidth` (`netclass.h:279`, `net_settings.cpp:101-102, 144-145`) | **Yes** | Per-netclass **Routing Target** (`TRACK_WIDTH_CONSTRAINT.Opt`, `drc_engine.cpp:307-310`). Never enforced as a DRC minimum. |
| `net_settings.classes[].diff_pair_width` | `NETCLASS::m_diffPairWidth` (`netclass.h:286`) | No | Differential-pair routing target (`drc_engine.cpp:324-326`). Out of scope for #150. |
| `net_settings.classes[].wire_width` / `bus_width` | `NETCLASS::m_wireWidth`, `m_busWidth` (`netclass.h:290-291`, `net_settings.cpp:92-93, 171-172`) | No | Schematic-editor-only wire/bus drawing widths (stored in schematic mils via `schIUScale`). Unused in PCB layout/DRC. |
| `net_settings.classes[].tuning_profile` | `NETCLASS::m_tuningProfile` (`net_settings.cpp:80, 138-139, 493-494`) | No | **KiCad 10 (schema v5) only.** References a named impedance/delay tuning profile (`DELAY_PROFILE_TRACK_PROPAGATION_ENTRY`). Synthesizes per-layer implicit `TRACK_WIDTH_CONSTRAINT` with `Min = max(m_TrackMinWidth, width)`, `Opt = width`, `Max = width` (`drc_engine.cpp:463-520`). |
| *(Any neckdown / pad-entry width field)* | **Does not exist** | N/A | Verified absent across `netclass.h`, `net_settings.cpp`, and `board_design_settings.cpp` in KiCad 6.0–10.0. |

**Takeaway:** `crates/pcb-io/src/kicad/rules.rs` already parses 100% of `.kicad_pro`'s single-ended per-net trace-width fields (including KiCad 6 `classes[].nets`, KiCad 7–10 `netclass_patterns`, and KiCad 8–10 `priority`-ordered composite `netclass_assignments`).

---

### A2. `.kicad_dru` Custom Design Rules Syntax (KiCad 7–10)

Custom design rules live in `<project>.kicad_dru` alongside `<project>.kicad_pcb` and `<project>.kicad_pro`.

#### Grammar (`pcbnew/drc/drc_rule_parser.cpp` on `7.0`, `8.0`, `9.0`, `10.0`)

```lisp
(version 1)

(rule "<rule-name>"
  (layer "<layer-or-group>")          ; optional, at most one per rule (e.g. "F.Cu", "outer", "inner")
  (severity error|warning|ignore)     ; optional
  (condition "<boolean-expression>")  ; optional; omitted = unconditional
  (constraint track_width
    (min <value-with-unit>)           ; optional
    (opt <value-with-unit>)           ; optional
    (max <value-with-unit>))          ; optional
)
```

Key verified parser & engine facts:
- **Version header:** `(version 1)` is mandatory as the first statement (`drc_rule_parser.cpp:187-218`). `DRC_RULE_FILE_VERSION` has remained `1` across KiCad 7–10.
- **`track_width` bounds (`drc_rule_parser.cpp:537, 727-783`):** Accepts any non-empty subset of `(min ...)`, `(opt ...)`, `(max ...)` with KiCad distance units (`mm`, `mil`, `in`, etc.).
- **DRC enforcement (`drc_test_provider_track_width.cpp:96-117`):** `DRC_TEST_PROVIDER_TRACK_WIDTH` evaluates `EvalRules(TRACK_WIDTH_CONSTRAINT, item, nullptr, item->GetLayer())` for every segment and arc, and flags `DRCE_TRACK_WIDTH` **only** when `HasMin() && actual < Min()` or `HasMax() && actual > Max()`. `Opt()` is never enforced as a DRC error.
- **Precedence — file order, NO `priority` keyword (`drc_rule_parser.cpp:328-375`, `drc_rule.h:119-145`, `drc_engine.cpp:172-520, 1068-1083, 1802-1847`):**
  - There is **no** `(priority ...)` token in `.kicad_dru` across KiCad 7–10.
  - Rules are evaluated in a fixed sequence:
    1. Implicit `BOARD_SETUP_CONSTRAINT` (`min_track_width`)
    2. Implicit `NET_CLASS` (`Min = m_TrackMinWidth`, `Opt = nc->GetTrackWidth()`)
    3. Implicit `TUNING_PROFILE` (KiCad 10 only: per-layer `Min = Opt = Max = width`)
    4. Explicit `.kicad_dru` custom rules in **top-to-bottom file order**.
  - Each matching rule calls `applyConstraint()` (`drc_engine.cpp:1068-1083`), which overwrites `Min`, `Opt`, and `Max` **independently** only for the bounds specified by that rule. Thus **the last matching rule in `.kicad_dru` wins** for each bound it specifies (and preserves earlier bounds it omits).
- **Version evolution (`drc_rule_parser.cpp` diff across `7.0`, `8.0`, `9.0`, `10.0`):**
  - `track_width` syntax and `min`/`opt`/`max` tokens are **identical** across KiCad 7.0, 8.0, 9.0, and 10.0.
  - KiCad 9.0 added `track_angle`, `track_segment_length`, `creepage`, `within_diff_pairs`.
  - KiCad 10.0 added top-level `(assign_component_class ...)`, split via disallowance (`through_via`, `blind_via`, `buried_via`), and solder mask/paste constraints.

#### Net, Netclass, and Neckdown / Pad-Entry Selectors (`pcbexpr_evaluator.cpp:600-645`, `pcbexpr_functions.cpp:1610-1648`)

| Selector / Function | Scope & Semantics | Notes |
|---|---|---|
| `A.NetName == '+12V'` | Exact net name match (`PCBEXPR_NETNAME_REF`, `pcbexpr_evaluator.cpp:618-625`) | Also supports wildcards in pattern operators (`==` with `*`/`?` in KiCad expr engine). |
| `A.hasNetclass('Power')` | True if `'Power'` is **any** constituent class in item `A`'s effective composite netclass (`pcbexpr_functions.cpp:1455-1500, 1645`) | **Recommended in KiCad 8–10** because composite netclasses have compound names like `'Default,Power'`. |
| `A.hasExactNetclass('Power')` | True only if the effective netclass matches `'Power'` exactly (`pcbexpr_functions.cpp:1646`) | Used by KiCad 10's implicit tuning profile rules. |
| `A.NetClass == 'Power'` | Compares item `A`'s effective netclass string (`PCBEXPR_NETCLASS_REF`, `pcbexpr_evaluator.cpp:600-608`) | Classic KiCad 6–7 syntax; brittle when KiCad 8+ composite netclasses assign multiple classes to one net. |
| `A.intersectsCourtyard('U3')` | True if track/item intersects footprint `U3`'s courtyard (`pcbexpr_functions.cpp:309-380, 1619`; front/back variants at lines 1620–1621) | Primary KiCad idiom for **component/BGA/IC neckdown**. Deprecated aliases: `insideCourtyard`, `insideFrontCourtyard`, `insideBackCourtyard` (lines 1616–1618). |
| `A.intersectsArea('area_name')` / `A.enclosedByArea('area_name')` | True if item intersects or is enclosed by a named rule area (`pcbexpr_functions.cpp:1624, 1626`) | Primary KiCad idiom for **regional neckdown**. Deprecated alias: `insideArea` (line 1623). |
| `A.memberOfFootprint('U*')` / `A.hasComponentClass('...')` | Footprint reference or KiCad 9–10 component-class selector (`pcbexpr_functions.cpp:1207-1250, 1635, 1647`) | Useful for targeting pads/elements of specific packages. |
| `A.Layer == 'F.Cu'` or `(layer outer)` | Layer filter (`pcbexpr_evaluator.cpp:485`, `drc_rule_parser.cpp:358-363`) | Scopes width constraints to outer vs. inner layers. |

#### Canonical KiCad `.kicad_dru` Power-Width + Neckdown Pattern

```lisp
(version 1)

(rule "Power rails width"
  (condition "A.hasNetclass('Power')")
  (constraint track_width (min 0.5mm) (opt 0.5mm)))

(rule "Fine-pitch IC neckdown"
  (condition "A.hasNetclass('Power') && A.intersectsCourtyard('U3')")
  (constraint track_width (min 0.25mm) (opt 0.25mm)))
```

Because `.kicad_dru` evaluates top-to-bottom and last-match-wins, tracks on `Power` nets must be `>= 0.5 mm` everywhere **except** where they intersect `U3`'s courtyard, where the second rule relaxes `min` (and `opt`) down to `0.25 mm`.

---

### A3. Legacy `.kicad_pcb` `(net_class ...)` Syntax (KiCad 5) and KiCad 6–10 Behavior

- **Legacy KiCad 5 `.kicad_pcb` syntax (`pcb_io_kicad_sexpr_parser.cpp:1215-1218, 3243-3330` on `10.0`; `pcb_parser.cpp:762-765, 2270` on `6.0`):**
  ```lisp
  (net_class <name> "<description>"
    (clearance <mm>)
    (trace_width <mm>)
    (via_dia <mm>)
    (via_drill <mm>)
    (uvia_dia <mm>)
    (uvia_drill <mm>)
    (diff_pair_width <mm>)
    (diff_pair_gap <mm>)
    (add_net <net_name>)
    ...
  )
  ```
  KiCad 6–10 still parse `(net_class ...)` when opening legacy KiCad 5 boards (setting `m_board->m_LegacyNetclassesLoaded = true` and registering each `(add_net ...)` via `SetNetclassPatternAssignment()`).
- **KiCad 6–10 `.kicad_pcb` embeds ZERO netclass metadata:** Searching `pcb_io_kicad_sexpr.cpp` (`10.0`) confirms the serializer **never** emits `(net_class ...)` or any per-net width/class tag on `(net <id> "<name>")`. Line 2654 explicitly documents this design: *"netclass value is not stored in the board file."*
- **Implication:** For standalone KiCad 6–10 `.kicad_pcb` files shipped without sibling `.kicad_pro` / `.kicad_dru` files (which includes **all 10** repository fixtures), the `.kicad_pcb` file carries per-net width information **only** implicitly on its existing `(segment ... (width <mm>))` and `(arc ... (width <mm>))` elements.

---

## Part B: Complete Fixture Inventory (`fixtures/kicad/*.kicad_pcb`)

### B1. Board-Level Overview (All 10 Fixtures)

None of the 10 fixtures has a sibling `.kicad_pro` or `.kicad_dru`, a legacy `(net_class ...)` block, or a `(setup (trace_min ...))` token. Every board's minimum copper width is **`0.25 mm`**.

| Fixture | KiCad Ver | Nets w/ Copper | Board Min Width | All Segment+Arc Widths (`mm: count`) | Wide Nets (`> 0.25 mm`) | Multi-Width Nets |
|---|---|---:|---:|---|---:|---:|
| `sample_breakout.kicad_pcb` | 8.0 (`20240108`) | 2 | `0.25 mm` | `0.25`: 7 | **0** | 0 |
| `EnvelopeFollower.kicad_pcb` | 10.0 (`20260206`) | 36 | `0.25 mm` | `0.25`: 410, `0.3`: 107 | **6** | **2** (`+12V`, `-12V`) |
| `drum_sequencer_riser.kicad_pcb` | 10.0 (`20260206`) | 10 | `0.25 mm` | `0.25`: 125, `0.5`: 28 | **1** | 0 |
| `kick_drum.kicad_pcb` | 10.0 (`20260206`) | 52 | `0.25 mm` | `0.25`: 1,013, `0.5`: 174, `0.8`: 40 | **6** | 0 |
| `output_mixer_2.kicad_pcb` | 10.0 (`20260206`) | 52 | `0.25 mm` | `0.25`: 1,001, `0.5`: 299, `0.8`: 35 | **8** | 0 |
| `snare_drum.kicad_pcb` | 10.0 (`20260206`) | 64 | `0.25 mm` | `0.25`: 1,315, `0.5`: 244, `0.8`: 40 | **6** | 0 |
| `hi_hat.kicad_pcb` | 10.0 (`20260206`) | 70 | `0.25 mm` | `0.25`: 2,076, `0.35`: 1, `0.5`: 357, `0.8`: 106 | **7** | **1** (`GND`) |
| `fm_drum.kicad_pcb` | 10.0 (`20260206`) | 93 | `0.25 mm` | `0.25`: 2,012, `0.5`: 245, `0.8`: 28 | **6** | 0 |
| `drum_sequencer.kicad_pcb` | 10.0 (`20260206`) | 188 | `0.25 mm` | `0.25`: 4,094, `0.5`: 612, `0.8`: 30 | **6** | 0 |
| `combined_unit.kicad_pcb` | 10.0 (`20260206`) | 312 | `0.25 mm` | `0.25`: 8,035, `0.5`: 1,263, `0.8`: 330 | **16** | 0 |
| **Total** | | **879** | **`0.25 mm`** | | **62** | **3** |

---

### B2. Per-Net Segment & Arc Width Breakdown (All 62 Wide-Net Instances)

Every net across all 10 fixtures with any segment or arc wider than the `0.25 mm` board minimum:

#### `EnvelopeFollower.kicad_pcb` (6 wide nets; 2 multi-width)
| Net | Segments (`mm: count`) | Arcs | Multi-Width? | Pads | Smallest Pad (`ref.pad`, lib, `W×H mm`) | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---:|---|---|
| `+12V` | `0.25`: 2, `0.3`: 43 | — | **Yes** | 10 | `D8.2` (`SOT-23`, `1.475×0.6`) | `U1.4` (`SOIC-14`) `p=1.27` / `D8.2` `g=0.515` |
| `-12V` | `0.25`: 2, `0.3`: 44 | — | **Yes** | 10 | `D8.1` (`SOT-23`, `1.475×0.6`) | `U1.11` (`SOIC-14`) `p=1.27` / `D8.1` `g=0.515` |
| `+12V_IN` | `0.3`: 8 | — | No | 3 | `D5.2` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.9` (`IDC 2×5`) `p=2.54` / `g=0.84` |
| `-12V_IN` | `0.3`: 6 | — | No | 3 | `D6.1` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.1` (`IDC 2×5`) `p=2.54` / `g=0.84` |
| `+12V_PROT` | `0.3`: 3 | — | No | 2 | `D5.1` (`D_SOD-123`, `0.9×1.2`) | `R26.1` (`R_1206`) `p=2.925` / `g=1.80` |
| `-12V_PROT` | `0.3`: 3 | — | No | 2 | `D6.2` (`D_SOD-123`, `0.9×1.2`) | `R27.1` (`R_1206`) `p=2.925` / `g=1.80` |

#### `combined_unit.kicad_pcb` (16 wide nets; all uniform)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Pads | Smallest Pad (`ref.pad`, lib, `W×H mm`) | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---|---|
| `+12V_FM` | `0.5`: 144 | `0.5`: 80 | 22 | `F_VT11.3` (`SOT-23`, `1.475×0.6`) | `F_U1.4` (`SOIC-14`) `p=1.27` / `C_PWR_F_P.1` (`CP_Radial`) `g=0.40` |
| `+12V_HHAT` | `0.5`: 143 | `0.5`: 77 | 22 | `H_VD7.2` (`SOT-23`, `1.475×0.6`) | `H_U1.4` (`SOIC-14`) `p=1.27` / `C_PWR_H_P.1` (`CP_Radial`) `g=0.40` |
| `+12V_HP` | `0.5`: 27 | `0.5`: 13 | 6 | `M_U3.8` (`SOIC-8`, `1.95×0.6`) | `M_U3.8` (`SOIC-8`) `p=1.27` / `C_PWR_HP_P.1` (`CP_Radial`) `g=0.40` |
| `+12V_KICK` | `0.5`: 110 | `0.5`: 54 | 18 | `K_VD3.2` (`SOT-23`, `1.475×0.6`) | `K_U1.4` (`SOIC-14`) `p=1.27` / `C_PWR_K_P.1` (`CP_Radial`) `g=0.40` |
| `+12V_MIX` | `0.5`: 45 | `0.5`: 23 | 9 | `M_VD_INS.2` (`SOT-23`, `1.475×0.6`) | `M_U1.4` (`SOIC-14`) `p=1.27` / `C_PWR_M_P.1` (`CP_Radial`) `g=0.40` |
| `+12V_SNARE` | `0.5`: 100 | `0.5`: 47 | 18 | `S_VD_TCV.2` (`SOT-23`, `1.475×0.6`) | `S_U2.4` (`SOIC-14`) `p=1.27` / `C_PWR_S_P.1` (`CP_Radial`) `g=0.40` |
| `-12V_FM` | `0.5`: 72 | `0.5`: 37 | 11 | `F_U1.11` (`SOIC-14`, `1.95×0.6`) | `F_U1.11` (`SOIC-14`) `p=1.27` / `C_PWR_F_N.2` (`CP_Radial`) `g=0.40` |
| `-12V_HHAT` | `0.5`: 38 | `0.5`: 19 | 6 | `H_U1.11` (`SOIC-14`, `1.95×0.6`) | `H_U1.11` (`SOIC-14`) `p=1.27` / `C_PWR_H_N.2` (`CP_Radial`) `g=0.40` |
| `-12V_HP` | `0.5`: 24 | `0.5`: 12 | 6 | `M_U3.4` (`SOIC-8`, `1.95×0.6`) | `M_U3.4` (`SOIC-8`) `p=1.27` / `C_PWR_HP_N.2` (`CP_Radial`) `g=0.40` |
| `-12V_KICK` | `0.5`: 37 | `0.5`: 19 | 6 | `K_U1.11` (`SOIC-14`, `1.95×0.6`) | `K_U1.11` (`SOIC-14`) `p=1.27` / `C_PWR_K_N.2` (`CP_Radial`) `g=0.40` |
| `-12V_MIX` | `0.5`: 33 | `0.5`: 15 | 9 | `M_VD_INS.1` (`SOT-23`, `1.475×0.6`) | `M_U1.11` (`SOIC-14`) `p=1.27` / `C_PWR_M_N.2` (`CP_Radial`) `g=0.40` |
| `-12V_SNARE` | `0.5`: 56 | `0.5`: 38 | 8 | `S_U2.11` (`SOIC-14`, `1.95×0.6`) | `S_U2.11` (`SOIC-14`) `p=1.27` / `C_PWR_S_N.2` (`CP_Radial`) `g=0.40` |
| `PWR_IN_NEG` | `0.8`: 6 | `0.8`: 1 | 3 | `J_PWR.1` (`IDC 2×5`, `1.7×1.7`) | `J_PWR.1` `p=2.54` / `g=0.84` |
| `PWR_IN_POS` | `0.8`: 6 | `0.8`: 1 | 3 | `J_PWR.9` (`IDC 2×5`, `1.7×1.7`) | `J_PWR.9` `p=2.54` / `g=0.84` |
| `PWR_PROT_NEG` | `0.8`: 97 | `0.8`: 60 | 10 | `C_ENT_N.1` (`C_0603`, `0.9×0.95`) | `C_ENT_N.1` `p=1.55` / `g=0.65` |
| `PWR_PROT_POS` | `0.8`: 98 | `0.8`: 61 | 10 | `C_ENT_P.1` (`C_0603`, `0.9×0.95`) | `C_ENT_P.1` `p=1.55` / `g=0.65` |

#### `drum_sequencer.kicad_pcb` (6 wide nets; all uniform)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Pads | Smallest Pad | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---|---|
| `+12V` | `0.5`: 337 | `0.5`: 180 | 49 | `VT27.3` (`SOT-23`, `1.475×0.6`) | `DD1.16` (`SOIC-16`) `p=1.27` / `C4.1` (`CP_Radial`) `g=0.40` |
| `-12V` | `0.5`: 63 | `0.5`: 32 | 12 | `DA2.11` (`SOIC-14`, `1.95×0.6`) | `DA2.11` (`SOIC-14`) `p=1.27` / `C5.2` (`CP_Radial`) `g=0.40` |
| `PWR_IN_NEG` | `0.8`: 6 | `0.8`: 1 | 3 | `VD5.1` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.1` `p=2.54` / `g=0.84` |
| `PWR_IN_POS` | `0.8`: 6 | — | 3 | `VD4.2` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.9` `p=2.54` / `g=0.84` |
| `PWR_PROT_NEG` | `0.8`: 3 | — | 2 | `VD5.2` (`D_SOD-123`, `0.9×1.2`) | `R20.1` (`R_1206`) `p=2.925` / `g=1.80` |
| `PWR_PROT_POS` | `0.8`: 9 | `0.8`: 5 | 2 | `VD4.1` (`D_SOD-123`, `0.9×1.2`) | `R19.1` (`R_1206`) `p=2.925` / `g=1.80` |

#### `drum_sequencer_riser.kicad_pcb` (1 wide net; uniform)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Pads | Smallest Pad | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---|---|
| `+12V` | `0.5`: 21 | `0.5`: 7 | 4 | `J_MX.1` (`PinHeader_1×12`, `1.7×1.7`) | `J_MX.1` `p=2.54` / `g=0.84` |

#### `fm_drum.kicad_pcb` (6 wide nets; all uniform)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Pads | Smallest Pad | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---|---|
| `+12V` | `0.5`: 117 | `0.5`: 56 | 22 | `VD_TCV.2` (`SOT-23`, `1.475×0.6`) | `U2.4` (`SOIC-14`) `p=1.27` / `C4.1` (`CP_Radial`) `g=0.40` |
| `-12V` | `0.5`: 50 | `0.5`: 22 | 11 | `U2.11` (`SOIC-14`, `1.95×0.6`) | `U2.11` (`SOIC-14`) `p=1.27` / `C5.2` (`CP_Radial`) `g=0.40` |
| `PWR_IN_NEG` | `0.8`: 8 | `0.8`: 1 | 3 | `VD9.1` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.1` `p=2.54` / `g=0.84` |
| `PWR_IN_POS` | `0.8`: 8 | `0.8`: 1 | 3 | `VD7.2` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.9` `p=2.54` / `g=0.84` |
| `PWR_PROT_NEG` | `0.8`: 4 | `0.8`: 1 | 2 | `VD9.2` (`D_SOD-123`, `0.9×1.2`) | `R35.1` (`R_1206`) `p=2.925` / `g=1.80` |
| `PWR_PROT_POS` | `0.8`: 4 | `0.8`: 1 | 2 | `VD7.1` (`D_SOD-123`, `0.9×1.2`) | `R34.1` (`R_1206`) `p=2.925` / `g=1.80` |

#### `hi_hat.kicad_pcb` (7 wide nets; 1 multi-width)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Multi-Width? | Pads | Smallest Pad | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---:|---|---|
| `+12V` | `0.5`: 183 | `0.5`: 101 | No | 23 | `VT6.3` (`SOT-23`, `1.475×0.6`) | `U1.4` (`SOIC-14`) `p=1.27` / `C12.1` (`CP_Radial`) `g=0.40` |
| `-12V` | `0.5`: 45 | `0.5`: 28 | No | 6 | `U1.11` (`SOIC-14`, `1.95×0.6`) | `U1.11` (`SOIC-14`) `p=1.27` / `C13.2` (`CP_Radial`) `g=0.40` |
| `GND` | `0.25`: 87, `0.35`: 1 | `0.25`: 4 | **Yes** | 65 | `VD4.2` (`D_SOD-323`, `0.6×0.45`) | `DD1.7` (`SOIC-14`) `p=1.27` / `C12.2` (`CP_Radial`) `g=0.40` |
| `PWR_IN_NEG` | `0.8`: 23 | `0.8`: 15 | No | 3 | `VD3.1` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.1` `p=2.54` / `g=0.84` |
| `PWR_IN_POS` | `0.8`: 31 | `0.8`: 23 | No | 3 | `VD2.2` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.9` `p=2.54` / `g=0.84` |
| `PWR_PROT_NEG` | `0.8`: 5 | `0.8`: 2 | No | 2 | `VD3.2` (`D_SOD-123`, `0.9×1.2`) | `R28.1` (`R_1206`) `p=2.925` / `g=1.80` |
| `PWR_PROT_POS` | `0.8`: 5 | `0.8`: 2 | No | 2 | `VD2.1` (`D_SOD-123`, `0.9×1.2`) | `R27.1` (`R_1206`) `p=2.925` / `g=1.80` |

#### `kick_drum.kicad_pcb` (6 wide nets; all uniform)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Pads | Smallest Pad | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---|---|
| `+12V` | `0.5`: 87 | `0.5`: 43 | 18 | `VT2.3` (`SOT-23`, `1.475×0.6`) | `U1.4` (`SOIC-14`) `p=1.27` / `C1.1` (`CP_Radial`) `g=0.40` |
| `-12V` | `0.5`: 28 | `0.5`: 16 | 6 | `U1.11` (`SOIC-14`, `1.95×0.6`) | `U1.11` (`SOIC-14`) `p=1.27` / `C2.2` (`CP_Radial`) `g=0.40` |
| `PWR_IN_NEG` | `0.8`: 7 | `0.8`: 1 | 3 | `VD2.1` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.1` `p=2.54` / `g=0.84` |
| `PWR_IN_POS` | `0.8`: 12 | `0.8`: 6 | 3 | `VD1.2` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.9` `p=2.54` / `g=0.84` |
| `PWR_PROT_NEG` | `0.8`: 5 | `0.8`: 2 | 2 | `VD2.2` (`D_SOD-123`, `0.9×1.2`) | `R15.1` (`R_1206`) `p=2.925` / `g=1.80` |
| `PWR_PROT_POS` | `0.8`: 5 | `0.8`: 2 | 2 | `VD1.1` (`D_SOD-123`, `0.9×1.2`) | `R14.1` (`R_1206`) `p=2.925` / `g=1.80` |

#### `output_mixer_2.kicad_pcb` (8 wide nets; all uniform)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Pads | Smallest Pad | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---|---|
| `+12V_HP` | `0.5`: 29 | `0.5`: 19 | 4 | `U3.8` (`SOIC-8`, `1.95×0.6`) | `U3.8` (`SOIC-8`) `p=1.27` / `C1B.1` (`CP_Radial`) `g=0.40` |
| `-12V_HP` | `0.5`: 31 | `0.5`: 21 | 4 | `U3.4` (`SOIC-8`, `1.95×0.6`) | `U3.4` (`SOIC-8`) `p=1.27` / `C2B.2` (`CP_Radial`) `g=0.40` |
| `+12V_MIX` | `0.5`: 70 | `0.5`: 39 | 9 | `VD_INS.2` (`SOT-23`, `1.475×0.6`) | `U2.4` (`SOIC-14`) `p=1.27` / `C1.1` (`CP_Radial`) `g=0.40` |
| `-12V_MIX` | `0.5`: 56 | `0.5`: 34 | 9 | `VD_INS.1` (`SOT-23`, `1.475×0.6`) | `U2.11` (`SOIC-14`) `p=1.27` / `C2.2` (`CP_Radial`) `g=0.40` |
| `PWR_IN_NEG` | `0.8`: 6 | — | 3 | `VD2.1` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.1` `p=2.54` / `g=0.84` |
| `PWR_IN_POS` | `0.8`: 10 | `0.8`: 4 | 3 | `VD1.2` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.9` `p=2.54` / `g=0.84` |
| `PWR_PROT_NEG` | `0.8`: 9 | `0.8`: 1 | 3 | `VD2.2` (`D_SOD-123`, `0.9×1.2`) | `R12.1` (`R_1206`) `p=2.925` / `g=1.80` |
| `PWR_PROT_POS` | `0.8`: 5 | — | 3 | `VD1.1` (`D_SOD-123`, `0.9×1.2`) | `R11.1` (`R_1206`) `p=2.925` / `g=1.80` |

#### `snare_drum.kicad_pcb` (6 wide nets; all uniform)
| Net | Segments (`mm: count`) | Arcs (`mm: count`) | Pads | Smallest Pad | Tightest Diff-Net Pitch / Edge Gap |
|---|---|---|---:|---|---|
| `+12V` | `0.5`: 108 | `0.5`: 54 | 19 | `VD6.2` (`SOT-23`, `1.475×0.6`) | `U2.4` (`SOIC-14`) `p=1.27` / `C6.1` (`CP_Radial`) `g=0.40` |
| `-12V` | `0.5`: 50 | `0.5`: 32 | 8 | `U2.11` (`SOIC-14`, `1.95×0.6`) | `U2.11` (`SOIC-14`) `p=1.27` / `C7.2` (`CP_Radial`) `g=0.40` |
| `PWR_IN_NEG` | `0.8`: 7 | `0.8`: 1 | 3 | `VD2.1` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.1` `p=2.54` / `g=0.84` |
| `PWR_IN_POS` | `0.8`: 12 | `0.8`: 6 | 3 | `VD1.2` (`D_SOD-123`, `0.9×1.2`) | `J_PWR.9` `p=2.54` / `g=0.84` |
| `PWR_PROT_NEG` | `0.8`: 5 | `0.8`: 2 | 2 | `VD2.2` (`D_SOD-123`, `0.9×1.2`) | `R10.1` (`R_1206`) `p=2.925` / `g=1.80` |
| `PWR_PROT_POS` | `0.8`: 5 | `0.8`: 2 | 2 | `VD1.1` (`D_SOD-123`, `0.9×1.2`) | `R9.1` (`R_1206`) `p=2.925` / `g=1.80` |

#### `sample_breakout.kicad_pcb`
- 0 wide nets (all 7 segments on 2 nets are `0.25 mm`).

---

### B3. Multi-Width Net Inspection (The Only 3 Cases Across All 10 Boards)

1. **`EnvelopeFollower.kicad_pcb` — `+12V` and `-12V`:**
   - Four `1.025 mm` `B.Cu` segments at `0.25 mm` width (all other 87 segments on `+12V`/`-12V` are `0.30 mm`):
     - `+12V`: `(12.525, 17.5) → (11.5, 17.5)` exiting `U1.4` (`SOIC-14`); `(12.525, 74.0) → (11.5, 74.0)` exiting `U2.4` (`SOIC-14`).
     - `-12V`: `(17.475, 17.5) → (18.5, 17.5)` exiting `U1.11` (`SOIC-14`); `(17.475, 74.0) → (18.5, 74.0)` exiting `U2.11` (`SOIC-14`).
   - All four are axial escape stubs on `0.60 mm`-wide `SOIC-14` pads where `0.30 mm` would also fit with `0.30 mm` margin; they are manual routing artifacts rather than clearance-forced neckdowns.
2. **`hi_hat.kicad_pcb` — `GND`:**
   - One `2.750 mm` `B.Cu` segment at `0.35 mm` width connecting two `GND` vias `(117.75, 70.25) → (120.5, 70.25)` (all other 91 `GND` segments/arcs are `0.25 mm`).

---

### B4. Pad Size & Pin-to-Pin Clearance Analysis for Wide Power Nets

| Power Width Tier | Connected Nets | Smallest Connected Pad (`min_dim`) | Margin (`pad - trace`) | Tightest Diff-Net Pitch / Gap | Can Uniform Trace Enter Axially? | Can Uniform Trace Pass *Between* Pins? |
|---|---:|---|---:|---|---|---|
| **`0.30 mm`** (`EnvelopeFollower`) | 6 | `SOT-23` (`1.475×0.60 mm`), `SOIC-14` (`1.95×0.60 mm`) | **`+0.30 mm`** | `SOIC-14`: `1.27 mm` pitch, `0.67 mm` gap; `SOT-23`: `0.515 mm` gap | **Yes** (`0.30 ≤ 0.60`; zero overhang) | No at `0.20 mm` clr (`0.30 + 0.40 = 0.70 > 0.67`) |
| **`0.50 mm`** (8 Konstruct-8 boards) | 27 | `SOT-23` (`1.475×0.60 mm`), `SOIC-8/14/16` (`1.95×0.60 mm`) | **`+0.10 mm`** | `SOIC`: `1.27 mm` pitch, `0.67 mm` gap; `CP_Radial_D5.0_P2.00`: `2.00 mm` pitch, `0.40 mm` gap | **Yes** (`0.50 ≤ 0.60`; axial clearance to neighbor `= 1.27 - 0.30 - 0.25 = 0.72 mm > 0.67 mm`) | **No** (`0.50 + 0.40 = 0.90 > 0.67 mm` SOIC gap and `> 0.40 mm` cap gap) |
| **`0.80 mm`** (7 Konstruct-8 boards) | 28 | `C_0603` (`0.90×0.95 mm`), `D_SOD-123` (`0.90×1.20 mm`) | **`+0.10 mm`** | `C_0603`: `1.55 mm` pitch, `0.65 mm` gap; `IDC 2×5`: `2.54 mm` pitch, `0.84 mm` gap | **Yes** (`0.80 ≤ 0.90`; zero overhang) | **No** (`0.80 + 0.40 = 1.20 > 0.84 mm`) |

**Key geometric findings:**
1. **No fixture pad is narrower than its connected power trace.** Every wide power net across all 10 fixtures can be entered at full uniform width (`0.30 / 0.50 / 0.80 mm`) axially from the pad without overhanging the pad's narrow dimension or violating pad-to-pad clearance.
2. **Grid-alignment & turn-clearance hazard on `0.50 mm` SOIC pads:** On a `1.27 mm`-pitch SOIC pad (`0.60 mm` wide), a `0.50 mm` trace has half-width `0.25 mm`. At `0.20 mm` clearance (`0.45 mm` center-to-neighbor-edge halo), the center of a `0.50 mm` trace must stay `≥ 0.75 mm` from the neighbor pad center (`1.27 - 0.30 - 0.45 = 0.52 mm` lateral budget, or `±0.26 mm` from exact pad center). On a coarse routing grid (e.g., `0.25 mm` pitch), an off-center snap or immediate 45°/90° turn before exiting the pad row can violate clearance even though the centered axial exit is legal.
3. **General boards beyond these 10 fixtures:** Fine-pitch packages (`TSSOP-0.65mm` with `0.35–0.40 mm` pads, `QFN-0.5mm` with `0.25–0.30 mm` pads, `0402` passives with `0.50–0.60 mm` pads) connected to `0.50–1.00 mm` power rails *do* violate `trace_width <= pad_width` and `trace_width/2 + clearance <= pitch - pad_width/2`, requiring local pad-entry neckdown down to `min_trace_width`.

---

## Part C: Design Inputs for Map #150

1. **Width sourcing priority:**
   - `.kicad_pro` (`net_settings` + `board.design_settings.rules`) is already parsed completely in `crates/pcb-io/src/kicad/rules.rs`.
   - `.kicad_dru` custom rules (optional sibling file) are the only upstream KiCad source for per-net `min`/`max` width bounds and spatial neckdown rules (`(constraint track_width ...)`).
   - Legacy KiCad 5 `(net_class ...)` in `.kicad_pcb` is simple to parse if legacy support is desired, though none of the 10 fixtures use it.
   - **Standalone KiCad 6–10 `.kicad_pcb` fixtures (all 10 repo fixtures):** Because KiCad 6–10 `.kicad_pcb` stores no netclass metadata, testing variable-width routing on the 10 fixtures requires either (a) inferring per-net `Routing Target` widths from observed reference copper (e.g., modal/median or max width per net when `> board_min_width` — note `hi_hat` `GND` has 91× `0.25 mm` vs. 1× `0.35 mm`, so modal/majority width avoids false positives!), (b) per-net width overrides in `manifest.json`, or (c) adding companion `.kicad_pro` files.
2. **Neckdown scope:**
   - All 62 wide-net instances in the 10 repo fixtures can be routed at **uniform per-net width** (with clean axial pad-entry / fine-enough grid alignment on `1.27 mm`-pitch SOICs), without requiring mid-net width transitions.
   - If the design adopts pad-entry neckdown (for fine-pitch `QFN`/`TSSOP`/`0402` boards or coarse-grid escape robustness), KiCad's model is clear: necked segments are legal down to `board.rules.effective_min_trace_width()` (`DRC Floor`), while the netclass width is only the `Routing Target` (`Opt`), never a hard DRC minimum unless explicitly constrained in `.kicad_dru`.
